/*
 * RP2350-Specific Peripheral Emulation
 *
 * Implements TICKS, POWMAN, QMI, OTP, BOOTRAM, TIMER1, GLITCH,
 * CORESIGHT, and ACCESSCTRL peripherals for RP2350 emulation.
 */

#include <string.h>
#include <stdio.h>
#include "rp2350_rv/rp2350_periph.h"
#include "rp2350_rv/rp2350_memmap.h"
#include "emulator.h"
#include "nvic.h"
#include "power.h"

static void powman_init(rp2350_powman_state_t *p);
static void otp_init(rp2350_otp_state_t *o);

/* ========================================================================
 * Initialization
 * ======================================================================== */

void rp2350_periph_init(rp2350_periph_state_t *state, int for_arm) {
    /* ARM: bx lr (0x4770) in Thumb. RISC-V: jalr x0, 0(ra) (0x00008067) */
    static const uint32_t bootram_stub_arm = 0x00004770u;
    static const uint32_t bootram_stub_rv  = 0x00008067u;
    const uint32_t bootram_xip_reentry_stub = for_arm ? bootram_stub_arm : bootram_stub_rv;

    memset(state, 0, sizeof(*state));

    /* TICKS: enable proc0/proc1/timer0 by default (1 tick per cycle) */
    state->ticks.ctrl[0] = 1;  /* PROC0 enabled */
    state->ticks.ctrl[1] = 1;  /* PROC1 enabled */
    state->ticks.ctrl[2] = 1;  /* TIMER0 enabled */
    state->ticks.ctrl[3] = 1;  /* TIMER1 enabled */
    state->ticks.ctrl[4] = 1;  /* WATCHDOG enabled */

    powman_init(&state->powman);

    /* QMI: default flash read command (03h, standard SPI) */
    state->qmi.m0_rcmd = 0x03000000;
    state->qmi.direct_csr = 0x01;  /* EN=1 */

    otp_init(&state->otp);

    /* BOOTRAM: cleared */
    memset(state->bootram, 0, BOOTRAM_SIZE);
    state->bootram_bootlock_stat = 0xFF;  /* All bootlocks start unclaimed. */
    /* The RP2350 SDK later copies BOOTRAM_BASE into a RAM buffer and calls it
     * to "re-enter XIP". In the emulator XIP stays accessible, so a simple
     * return stub is sufficient and avoids jumping into zero-filled RAM. */
    memcpy(state->bootram, &bootram_xip_reentry_stub, sizeof(bootram_xip_reentry_stub));

    /* Timer1: starts at 0 */
    state->timer1.time_us = 0;

    /* ACCESSCTRL: default all-access */
    memset(state->accessctrl_regs, 0xFF, sizeof(state->accessctrl_regs));
}

/* ========================================================================
 * Address Matching
 * ======================================================================== */

int rp2350_periph_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000u;  /* Strip atomic aliases */

    /* TICKS */
    if (base >= RP2350_TICKS_BASE && base < RP2350_TICKS_BASE + 0x100) return 1;
    /* POWMAN */
    if (base >= RP2350_POWMAN_BASE && base < RP2350_POWMAN_BASE + 0x100) return 1;
    /* QMI */
    if (base >= RP2350_QMI_BASE && base < RP2350_QMI_BASE + 0x100) return 1;
    /* OTP controller */
    if (base >= RP2350_OTP_BASE && base < RP2350_OTP_BASE + 0x100) return 1;
    /* OTP data */
    if (addr >= RP2350_OTP_DATA_BASE && addr < RP2350_OTP_DATA_BASE + OTP_DATA_SIZE) return 1;
    /* BOOTRAM scratch plus adjacent bootrom-owned registers */
    if (addr >= RP2350_BOOTRAM_BASE && addr < RP2350_BOOTRAM_BASE + BOOTRAM_REGS_END) return 1;
    /* TIMER1 */
    if (base >= RP2350_TIMER1_BASE && base < RP2350_TIMER1_BASE + 0x100) return 1;
    /* GLITCH */
    if (base >= RP2350_GLITCH_BASE && base < RP2350_GLITCH_BASE + 0x20) return 1;
    /* CORESIGHT */
    if (base >= RP2350_CORESIGHT_BASE && base < RP2350_CORESIGHT_BASE + 0x40) return 1;
    /* ACCESSCTRL */
    if (base >= RP2350_ACCESSCTRL_BASE && base < RP2350_ACCESSCTRL_BASE + 0x100) return 1;
    /* TIMER0 at RP2350 address (moved from 0x40054000 to 0x400B0000) */
    if (base >= RP2350_TIMER0_BASE && base < RP2350_TIMER0_BASE + 0x100) return 1;

    return 0;
}

/* ========================================================================
 * TICKS (0x40108000)
 * Each generator: CTRL at +0, CYCLES at +4, COUNT at +8, 12 bytes per
 * generator (RP2350 datasheet 8.5.2, tables 649-652).
 * ======================================================================== */

static uint32_t ticks_read(rp2350_ticks_state_t *t, uint32_t offset) {
    uint32_t gen = offset / 12;
    uint32_t reg = offset % 12;
    if (gen >= RP2350_TICKS_NUM_GENERATORS) return 0;
    uint32_t on = t->ctrl[gen] & 1u;
    if (reg == 0) return on | (on << 1); /* ENABLE, RUNNING */
    if (reg == 4) return t->cycles[gen];
    return 0; /* COUNT: the phase inside a tick is not modelled */
}

static void ticks_write(rp2350_ticks_state_t *t, uint32_t offset, uint32_t val) {
    uint32_t gen = offset / 12;
    uint32_t reg = offset % 12;
    if (gen >= RP2350_TICKS_NUM_GENERATORS) return;
    if (reg == 0) t->ctrl[gen] = val & 1u;
    else if (reg == 4) t->cycles[gen] = val & 0x1ffu;
    /* COUNT is read-only */
}

/* ========================================================================
 * POWMAN (0x40100000)
 *
 * Registers up to DBGCONFIG (0xAC) take 16 bits, and only with the password
 * 0x5AFE in the upper half of the write; SCRATCH, BOOT and the interrupt
 * registers are plain (RP2350 datasheet 6.4). The always-on timer counts
 * milliseconds of the LPOSC (32.768 kHz) or the XOSC (12 MHz) through a 16.16
 * divider (12.10). The domains go down and up as STATE asks (6.2.3), at once:
 * CHANGING is never seen. The voltage regulator, the brown-out detector, the
 * ticks from a GPIO and the start through the vector of BOOT0-3 have no model:
 * their registers read back.
 * ======================================================================== */

enum {
    PM_BADPASSWD = 0x00, PM_VREG_STS = 0x08, PM_STATE = 0x38,
    PM_LPOSC_KHZ = 0x50, PM_XOSC_KHZ = 0x58, PM_SET_TIME = 0x60,
    PM_READ_UPPER = 0x70, PM_READ_LOWER = 0x74, PM_ALARM_TIME = 0x78,
    PM_TIMER = 0x88, PM_PWRUP = 0x8C, PM_PWRUP_REQ = 0x9C, PM_LAST_PWRUP = 0xA0, PM_DBGCONFIG = 0xAC,
    PM_INTR = 0xE0, PM_INTE = 0xE4, PM_INTF = 0xE8, PM_INTS = 0xEC,
};
/* STATE: REQ 7:4 and CURRENT 3:0, a set bit is a domain that is off */
#define PM_SWCORE       (1u << 3)
#define PM_XIP          (1u << 2)
#define PM_SRAM         (1u << 1 | 1u << 0)
#define PM_REQ_IGNORED  (1u << 8)
#define PM_PWRUP_WHILE_WAITING (1u << 9)
#define PM_BAD_SW_REQ   (1u << 10)
#define PM_WAITING      (1u << 12)
/* PWRUP0-3 */
#define PM_PWRUP_ENABLE (1u << 6)
#define PM_PWRUP_HIGH   (1u << 7)
#define PM_PWRUP_EDGE   (1u << 8)
#define PM_PWRUP_STATUS (1u << 9)
#define PM_PWRUP_RAW    (1u << 10)
/* TIMER */
#define PM_RUN          (1u << 1)
#define PM_CLEAR        (1u << 2)
#define PM_ALARM_ENAB   (1u << 4)
#define PM_PWRUP_ON_ALARM (1u << 5)
#define PM_ALARM        (1u << 6)
#define PM_USE_LPOSC    (1u << 8)
#define PM_USE_XOSC     (1u << 9)
#define PM_USING_XOSC   (1u << 16)
#define PM_USING_LPOSC  (1u << 17)
#define PM_TIMER_RW     0x2033u  /* USE_GPIO_1HZ, PWRUP_ON_ALARM, ALARM_ENAB, RUN, NONSEC_WRITE */
#define PM_INT_TIMER    (1u << 1)

#define PM_REG(p, offset) ((p)->regs[(offset) / 4u])

static void powman_init(rp2350_powman_state_t *p) {
    static const struct { uint32_t offset, val; } reset[] = {
        { 0x04, 0x8050 }, { PM_VREG_STS, 0x10 }, { 0x0C, 0xB0 }, { 0x10, 0xB4 }, { 0x14, 0xB0 },
        { 0x1C, 0xB1 }, { 0x20, 0xB0 }, { 0x24, 0xB1 }, { 0x28, 0x203 },
        { POWMAN_CHIP_RESET, 1u << 16 /* HAD_POR */ }, { 0x34, 0x1011F0 }, { 0x3C, 0x40 },
        { 0x40, 0x2011 }, { 0x44, 0x3F }, { 0x48, 0x3F },
        { PM_LPOSC_KHZ, 32 }, { PM_LPOSC_KHZ + 4, 0xC49C }, { PM_XOSC_KHZ, 12000 },
    };
    memset(p, 0, sizeof(*p));
    for (unsigned i = 0; i < sizeof(reset) / sizeof(reset[0]); i++)
        PM_REG(p, reset[i].offset) = reset[i].val;
}

/* SET_TIME and ALARM_TIME: four registers of 16 bits, the upper ones first */
static uint64_t powman_time(const rp2350_powman_state_t *p, uint32_t offset) {
    uint64_t time = 0;
    for (uint32_t i = 0; i < 4; i++) time = time << 16 | PM_REG(p, offset + 4 * i);
    return time;
}

/* INTR: PWRUP_WHILE_WAITING 3, STATE_REQ_IGNORED 2, TIMER 1 */
static uint32_t powman_intr(const rp2350_powman_state_t *p) {
    uint32_t state = PM_REG(p, PM_STATE) >> 6 & (PM_REQ_IGNORED | PM_PWRUP_WHILE_WAITING) >> 6;
    return state | (PM_REG(p, PM_TIMER) & PM_ALARM ? PM_INT_TIMER : 0u);
}

static uint32_t powman_ints(const rp2350_powman_state_t *p) {
    return (powman_intr(p) | PM_REG(p, PM_INTF)) & PM_REG(p, PM_INTE);
}

/* CURRENT_PWRUP_REQ: the pins that asked for it, the alarm while it is up */
static uint32_t powman_requests(const rp2350_powman_state_t *p) {
    const uint32_t alarm = PM_ALARM | PM_ALARM_ENAB | PM_PWRUP_ON_ALARM;
    return PM_REG(p, PM_PWRUP_REQ) | ((PM_REG(p, PM_TIMER) & alarm) == alarm ? 1u << 6 : 0u);
}

/* "If there is a power up request while in STATE.WAITING, PWRUP_WHILE_WAITING
 * is set, which can also raise an interrupt" (6.2.3.1) */
static void powman_wait_ends(rp2350_powman_state_t *p) {
    uint32_t *state = &PM_REG(p, PM_STATE);
    if ((*state & PM_WAITING) && powman_requests(p))
        *state = (*state & ~PM_WAITING) | PM_PWRUP_WHILE_WAITING;
}

/* The alarm stays due while the time is not before it. */
static void powman_update(rp2350_powman_state_t *p) {
    const uint32_t on = PM_RUN | PM_ALARM_ENAB;
    if ((PM_REG(p, PM_TIMER) & on) == on && p->time_ms >= powman_time(p, PM_ALARM_TIME))
        PM_REG(p, PM_TIMER) |= PM_ALARM;
    powman_wait_ends(p);
    uint32_t ints = powman_ints(p);
    for (int c = 0; c < 2; c++) {
        nvic_set_line(c, RP2350_IRQ_POWMAN_IRQ_POW, (ints & ~PM_INT_TIMER) != 0);
        nvic_set_line(c, RP2350_IRQ_POWMAN_IRQ_TIMER, (ints & PM_INT_TIMER) != 0);
    }
}

/* The timer counts the source's kHz in 16.16 for each microsecond; a
 * millisecond is a thousand times the divider. */
static uint64_t powman_rate(const rp2350_powman_state_t *p) {
    return p->xosc ? 12000ull << 16 : 32ull << 16 | 0xC49Cu;
}

static uint64_t powman_ms(const rp2350_powman_state_t *p) {
    uint32_t khz = p->xosc ? PM_XOSC_KHZ : PM_LPOSC_KHZ;
    return ((uint64_t)PM_REG(p, khz) << 16 | PM_REG(p, khz + 4)) * 1000u;
}

/* The begun millisecond goes over to the other source (12.10.5.1, 12.10.5.3). */
static void powman_source(rp2350_powman_state_t *p, uint32_t xosc) {
    uint64_t ms = powman_ms(p);
    double part = ms ? (double)p->phase / (double)ms : 0.0;
    p->xosc = xosc;
    p->phase = (uint64_t)(part * (double)powman_ms(p));
}

/* The low power oscillator never stops; the crystal comes through clk_ref. */
static int powman_counts(const rp2350_powman_state_t *p) {
    return (PM_REG(p, PM_TIMER) & PM_RUN) && powman_ms(p) &&
           !(p->xosc && (power_stopped & POWER_AON));
}

int rp2350_alarm_is_due(const rp2350_periph_state_t *state) {
    const uint32_t due = PM_ALARM_ENAB | PM_ALARM;
    return (PM_REG(&state->powman, PM_TIMER) & due) == due;
}

uint64_t rp2350_alarm_us(const rp2350_periph_state_t *state) {
    const rp2350_powman_state_t *p = &state->powman;
    if (!(PM_REG(p, PM_TIMER) & PM_ALARM_ENAB) || !powman_counts(p)) return UINT64_MAX;
    uint64_t alarm = powman_time(p, PM_ALARM_TIME), left = alarm > p->time_ms ? alarm - p->time_ms : 0;
    if (left > UINT32_MAX) return UINT64_MAX; /* 49 days */
    uint64_t phase = left * powman_ms(p), rate = powman_rate(p);
    return phase > p->phase ? (phase - p->phase + rate - 1u) / rate : 0;
}

/* ---- The domains ---- */

/* SRAM0 is the banks 0-3, SRAM1 the banks 4-9 (6.2.1). What was in a memory that
 * goes off is lost. */
static void powman_lost(uint32_t domains) {
    if (!rp2350_sram_ptr) return;
    if (domains & 2u) memset(rp2350_sram_ptr, 0, 256u * 1024u);
    if (domains & 1u) memset(rp2350_sram_ptr + 256u * 1024u, 0, 264u * 1024u);
    if (domains & PM_SRAM) cpu_outside++;
}

/* A write to STATE.REQ (6.2.3.1). The memories follow at once; the switched core,
 * and the memories that go with it, wait for both processors to sleep. */
static void powman_ask(rp2350_powman_state_t *p, uint32_t req, uint32_t cleared) {
    uint32_t *state = &PM_REG(p, PM_STATE), now = *state & 0xFu;
    uint32_t flags = *state & (PM_REQ_IGNORED | PM_PWRUP_WHILE_WAITING) & ~cleared;
    if (req != now && powman_requests(p)) {
        *state = (*state & 0xFFu) | flags | PM_REQ_IGNORED;
        return;
    }
    if (((req & ~now) && (now & ~req)) || (req & (PM_SWCORE | PM_XIP)) == PM_XIP) {
        /* "It will then implement the power-up requests and ignore the power
         * down requests." */
        flags |= PM_BAD_SW_REQ;
        now &= req;
    } else if (req & PM_SWCORE) {
        flags |= PM_WAITING;
    } else {
        powman_lost(req & ~now);
        now = req;
    }
    *state = req << 4 | now | flags;
}

int rp2350_power_down_waits(const rp2350_periph_state_t *state) {
    return (PM_REG(&state->powman, PM_STATE) & PM_WAITING) != 0;
}

void rp2350_power_down(rp2350_periph_state_t *state) {
    rp2350_powman_state_t *p = &state->powman;
    uint32_t req = PM_REG(p, PM_STATE) >> 4 & 0xFu;
    powman_lost(req & ~PM_REG(p, PM_STATE));
    PM_REG(p, PM_STATE) = req << 4 | req;
    powman_source(p, 0); /* "reverts to TIMER.USING_LPOSC before the XOSC stops" (12.10.5.3) */
}

uint32_t rp2350_power_up_asked(const rp2350_periph_state_t *state) {
    return powman_requests(&state->powman);
}

uint64_t rp2350_power_up_us(const rp2350_periph_state_t *state) {
    return PM_REG(&state->powman, PM_TIMER) & PM_PWRUP_ON_ALARM ? rp2350_alarm_us(state) : UINT64_MAX;
}

/* The boot ROM switches the memories on that SEQ_CFG left off (5.2.2). */
void rp2350_power_up(rp2350_periph_state_t *state) {
    rp2350_powman_state_t *p = &state->powman;
    PM_REG(p, PM_LAST_PWRUP) = powman_requests(p);
    PM_REG(p, POWMAN_CHIP_RESET) = POWMAN_HAD_SWCORE_PD;
    PM_REG(p, PM_STATE) = 0;
    powman_update(p);
}

int rp2350_sram_domains_on(const rp2350_periph_state_t *state) {
    uint32_t off = PM_REG(&state->powman, PM_STATE);
    return !(off & 2u) + !(off & 1u);
}

/* PWRUP0-3 look at the pins with the clock of the always-on domain. "Both types
 * of event get latched into the current_pwrup_req register", an edge in STATUS
 * too. */
static void powman_look(rp2350_powman_state_t *p, uint64_t changed) {
    for (uint32_t i = 0; i < 4; i++) {
        uint32_t *reg = &PM_REG(p, PM_PWRUP + 4 * i), source = *reg & 0x3Fu;
        if (!(*reg & PM_PWRUP_ENABLE) || source >= 48u) continue;
        if ((p->pins >> source & 1u) != (*reg & PM_PWRUP_HIGH ? 1u : 0u)) continue;
        if (*reg & PM_PWRUP_EDGE) {
            if (!(changed >> source & 1u)) continue;
            *reg |= PM_PWRUP_STATUS;
        }
        PM_REG(p, PM_PWRUP_REQ) |= 2u << i;
        powman_update(p);
    }
}

void rp2350_pins_are(rp2350_periph_state_t *state, uint64_t pins) {
    uint64_t changed = pins ^ state->powman.pins;
    state->powman.pins = pins;
    if (changed) powman_look(&state->powman, changed);
}

/* A write to one of them: `next` is what it leaves there, `clears` the bits it
 * wrote as 1. */
static void powman_write_pwrup(rp2350_powman_state_t *p, uint32_t i, uint32_t next, uint32_t clears) {
    uint32_t *reg = &PM_REG(p, PM_PWRUP + 4 * i);
    *reg = (next & 0x1FFu) | (*reg & ~clears & PM_PWRUP_STATUS);
    if (!(*reg & PM_PWRUP_ENABLE)) PM_REG(p, PM_PWRUP_REQ) &= ~(2u << i);
    powman_look(p, 0);
}

static uint32_t powman_read_pwrup(const rp2350_powman_state_t *p, uint32_t val) {
    uint32_t source = val & 0x3Fu;
    return (val & PM_PWRUP_ENABLE) && source < 48u && (p->pins >> source & 1u) ? val | PM_PWRUP_RAW : val;
}

static void powman_tick(rp2350_powman_state_t *p, uint32_t us) {
    if (!powman_counts(p)) return;
    p->phase += us * powman_rate(p);
    uint64_t ms = powman_ms(p);
    if (p->phase < ms) return;
    p->time_ms += p->phase / ms;
    p->phase %= ms;
    powman_update(p);
}

static uint32_t powman_read(const rp2350_powman_state_t *p, uint32_t offset) {
    uint32_t val = PM_REG(p, offset);
    switch (offset) {
    case PM_READ_UPPER: return (uint32_t)(p->time_ms >> 32);
    case PM_READ_LOWER: return (uint32_t)p->time_ms;
    case PM_TIMER:
        return val & PM_RUN ? val | (p->xosc ? PM_USING_XOSC : PM_USING_LPOSC) : val;
    case PM_PWRUP: case PM_PWRUP + 4: case PM_PWRUP + 8: case PM_PWRUP + 12:
        return powman_read_pwrup(p, val);
    case PM_PWRUP_REQ: return powman_requests(p);
    case PM_INTR: return powman_intr(p);
    case PM_INTS: return powman_ints(p);
    default: return val;
    }
}

static void powman_write_timer(rp2350_powman_state_t *p, uint32_t next, int clear_alarm) {
    uint32_t cur = PM_REG(p, PM_TIMER);
    if (next & PM_CLEAR) p->time_ms = p->phase = 0;
    if (next & PM_USE_LPOSC) powman_source(p, 0);
    if (next & PM_USE_XOSC) powman_source(p, 1);
    if ((next & PM_RUN) && !(cur & PM_RUN)) {
        p->time_ms = powman_time(p, PM_SET_TIME);
        p->phase = 0;
    }
    PM_REG(p, PM_TIMER) = (next & PM_TIMER_RW) | (clear_alarm ? 0u : cur & PM_ALARM);
}

/* `alias`: the atomic access of the address, 0 or 0x1000 XOR, 0x2000 SET, 0x3000 CLR */
static void powman_write(rp2350_powman_state_t *p, uint32_t offset, uint32_t val, uint32_t alias) {
    uint32_t cur = PM_REG(p, offset);
    if (offset <= PM_DBGCONFIG) {
        if (val >> 16 != 0x5AFEu) {
            PM_REG(p, PM_BADPASSWD) = 1;
            return;
        }
        val &= 0xFFFFu;
    }
    uint32_t next = alias == 0x1000u ? cur ^ val : alias == 0x2000u ? cur | val
                  : alias == 0x3000u ? cur & ~val : val;
    switch (offset) {
    case PM_BADPASSWD:
        if (val & 1u) PM_REG(p, offset) = 0;
        return;
    case PM_VREG_STS: case PM_READ_UPPER: case PM_READ_LOWER: case PM_PWRUP_REQ: case PM_LAST_PWRUP:
    case PM_INTR: case PM_INTS:
        return;
    case PM_STATE:
        powman_ask(p, next >> 4 & 0xFu, alias == 0x2000u ? 0u : val);
        break;
    case PM_PWRUP: case PM_PWRUP + 4: case PM_PWRUP + 8: case PM_PWRUP + 12:
        powman_write_pwrup(p, (offset - PM_PWRUP) / 4u, next, alias == 0x2000u ? 0u : val);
        break;
    case PM_TIMER:
        powman_write_timer(p, next, (val & PM_ALARM) && alias != 0x2000u);
        break;
    case PM_INTE: case PM_INTF:
        PM_REG(p, offset) = next & 0xFu;
        break;
    default:
        if (offset >= PM_SET_TIME && offset < PM_READ_UPPER && (PM_REG(p, PM_TIMER) & PM_RUN))
            return;  /* "can only be written when the AON Timer is stopped" */
        PM_REG(p, offset) = offset <= PM_DBGCONFIG ? (cur & 0xFFFF0000u) | (next & 0xFFFFu) : next;
        break;
    }
    powman_update(p);
}

/* ========================================================================
 * QMI (0x400D0000)
 * ======================================================================== */

static uint32_t qmi_read(rp2350_qmi_state_t *q, uint32_t offset) {
    switch (offset) {
    case 0x00: return q->direct_csr | 0x00040000;  /* BUSY=0, EN=1 */
    case 0x04: return q->direct_tx;
    case 0x08: return q->direct_rx;
    case 0x0C: return q->m0_timing;
    case 0x10: return q->m0_rfmt;
    case 0x14: return q->m0_rcmd;
    case 0x18: return q->m0_wfmt;
    case 0x1C: return q->m0_wcmd;
    case 0x20: return q->m1_timing;
    case 0x24: return q->m1_rfmt;
    case 0x28: return q->m1_rcmd;
    case 0x2C: return q->m1_wfmt;
    case 0x30: return q->m1_wcmd;
    default:
        if (offset >= 0x34 && offset < 0x54)
            return q->atrans[(offset - 0x34) / 4];
        return 0;
    }
}

static void qmi_write(rp2350_qmi_state_t *q, uint32_t offset, uint32_t val) {
    switch (offset) {
    case 0x00: q->direct_csr = val; break;
    case 0x04: q->direct_tx = val; break;
    case 0x0C: q->m0_timing = val; break;
    case 0x10: q->m0_rfmt = val; break;
    case 0x14: q->m0_rcmd = val; break;
    case 0x18: q->m0_wfmt = val; break;
    case 0x1C: q->m0_wcmd = val; break;
    case 0x20: q->m1_timing = val; break;
    case 0x24: q->m1_rfmt = val; break;
    case 0x28: q->m1_rcmd = val; break;
    case 0x2C: q->m1_wfmt = val; break;
    case 0x30: q->m1_wcmd = val; break;
    default:
        if (offset >= 0x34 && offset < 0x54)
            q->atrans[(offset - 0x34) / 4] = val;
        break;
    }
}

/* ========================================================================
 * OTP (0x40120000 control, 0x40130000 data readout)
 *
 * The rows a chip leaves the factory with (RP2350 datasheet 13.10); the others
 * are blank and read 0. The chip id is the one of the bootrom's get_sys_info.
 * ======================================================================== */

static void otp_init(rp2350_otp_state_t *o) {
    static const uint16_t rows[] = {
        0x0001, 0x2350, 0x0001, 0x0000,                         /* CHIPID0-3 */
        0x5D1C, 0x83E7, 0x2A90, 0xF46B, 0x0C35, 0xB7D2, 0x619E, 0xE84F, /* RANDID0-7 */
    };
    memset(o, 0, sizeof(*o));
    memcpy(o->data, rows, sizeof(rows));
    o->data[0x010] = 11000;  /* ROSC_CALIB, kHz */
    o->data[0x011] = 32768;  /* LPOSC_CALIB, Hz */
    o->data[0x018] = 30;     /* NUM_GPIOS */
}

/* 0x40130000: two rows a word, corrected by their ECC; 0x40134000: one raw
 * row a word (its ECC bits read 0 here); 0x40138000 and 0x4013C000: the same
 * two, guarded (13.1). */
static uint32_t otp_data_read(const rp2350_otp_state_t *o, uint32_t offset) {
    uint32_t word = (offset & 0x3FFFu) / 4u;
    if (offset & 0x4000u) return o->data[word];
    if (word >= OTP_NUM_ROWS / 2) return 0;
    return o->data[2 * word] | (uint32_t)o->data[2 * word + 1] << 16;
}

static uint32_t otp_read(rp2350_otp_state_t *o, uint32_t addr) {
    if (addr >= RP2350_OTP_DATA_BASE) return otp_data_read(o, addr - RP2350_OTP_DATA_BASE);
    /* Controller registers */
    uint32_t offset = (addr - RP2350_OTP_BASE) & 0xFFF;
    if (offset / 4 < 32) return o->ctrl_regs[offset / 4];
    return 0;
}

static void otp_write(rp2350_otp_state_t *o, uint32_t addr, uint32_t val) {
    if (addr >= RP2350_OTP_DATA_BASE) return;  /* Data is read-only */
    uint32_t offset = (addr - RP2350_OTP_BASE) & 0xFFF;
    if (offset / 4 < 32) o->ctrl_regs[offset / 4] = val;
}

/* ========================================================================
 * BOOTRAM register bank (0x400E0000)
 * ======================================================================== */

static uint32_t bootram_read(rp2350_periph_state_t *state, uint32_t addr) {
    uint32_t offset = addr - RP2350_BOOTRAM_BASE;

    if (offset < BOOTRAM_SIZE) {
        uint32_t val = 0;
        memcpy(&val, &state->bootram[offset], 4);
        return val;
    }

    switch (offset) {
    case BOOTRAM_WRITE_ONCE_OFFSET:
        return state->bootram_write_once[0];
    case BOOTRAM_WRITE_ONCE_OFFSET + 4:
        return state->bootram_write_once[1];
    case BOOTRAM_BOOTLOCK_STAT_OFFSET:
        return state->bootram_bootlock_stat;
    default:
        if (offset >= BOOTRAM_BOOTLOCK0_OFFSET &&
            offset < BOOTRAM_BOOTLOCK0_OFFSET + BOOTRAM_BOOTLOCK_COUNT * 4) {
            uint32_t lock_num = (offset - BOOTRAM_BOOTLOCK0_OFFSET) / 4;
            uint32_t bit = 1u << lock_num;
            if (state->bootram_bootlock_stat & bit) {
                state->bootram_bootlock_stat &= ~bit;
                return bit;
            }
            return 0;
        }
        return 0;
    }
}

static void bootram_write(rp2350_periph_state_t *state, uint32_t addr, uint32_t val) {
    uint32_t offset = addr - RP2350_BOOTRAM_BASE;

    if (offset < BOOTRAM_SIZE) {
        memcpy(&state->bootram[offset], &val, 4);
        return;
    }

    switch (offset) {
    case BOOTRAM_WRITE_ONCE_OFFSET:
        state->bootram_write_once[0] |= val;
        break;
    case BOOTRAM_WRITE_ONCE_OFFSET + 4:
        state->bootram_write_once[1] |= val;
        break;
    case BOOTRAM_BOOTLOCK_STAT_OFFSET:
        state->bootram_bootlock_stat = val & 0xFF;
        break;
    default:
        if (offset >= BOOTRAM_BOOTLOCK0_OFFSET &&
            offset < BOOTRAM_BOOTLOCK0_OFFSET + BOOTRAM_BOOTLOCK_COUNT * 4) {
            uint32_t lock_num = (offset - BOOTRAM_BOOTLOCK0_OFFSET) / 4;
            state->bootram_bootlock_stat |= (1u << lock_num);
        }
        break;
    }
}

/* ========================================================================
 * TIMER1 (0x400B8000) — RP2350 register layout (LOCKED@0x34, SOURCE@0x38,
 * INTR@0x3C, INTE@0x40, INTF@0x44, INTS@0x48). Same shape as the shared
 * RP2040 timer but independent alarm state; fires TIMER1_IRQ_0..3
 * (NVIC 4..7) like silicon. The old copy of the RP2040 map (INTR@0x34
 * ...) swallowed the guest's INTE write at 0x40 as INTS (read-only)
 * and never armed the NVIC — alarm-pool IRQs never dispatched.
 * ======================================================================== */

static uint32_t timer1_read(rp2350_timer1_state_t *t, uint32_t offset) {
    switch (offset) {
    case 0x08: return (uint32_t)(t->time_us >> 32);  /* TIMEHR (latched on TIMELR read) */
    case 0x0C:
        t->latched_high = (uint32_t)(t->time_us >> 32);
        return (uint32_t)t->time_us;  /* TIMELR */
    case 0x10: return t->alarm[0];
    case 0x14: return t->alarm[1];
    case 0x18: return t->alarm[2];
    case 0x1C: return t->alarm[3];
    case 0x20: return t->armed;
    case 0x24: return (uint32_t)(t->time_us >> 32);  /* TIMERAWH */
    case 0x28: return (uint32_t)t->time_us;           /* TIMERAWL */
    case 0x30: return t->paused;
    case 0x34: return 0;  /* LOCKED (not modelled) */
    case 0x38: return 0;  /* SOURCE (not modelled) */
    case 0x3C: return t->intr;
    case 0x40: return t->inte;
    case 0x44: return t->intf;
    case 0x48: return (t->intr | t->intf) & t->inte;  /* INTS */
    default: return 0;
    }
}

static void timer1_write(rp2350_timer1_state_t *t, uint32_t offset, uint32_t val) {
    switch (offset) {
    case 0x00: t->time_us = (t->time_us & 0xFFFFFFFF) | ((uint64_t)val << 32); break;
    case 0x04: t->time_us = (t->time_us & 0xFFFFFFFF00000000ULL) | val; break;
    case 0x10: t->alarm[0] = val; t->armed |= 1; break;
    case 0x14: t->alarm[1] = val; t->armed |= 2; break;
    case 0x18: t->alarm[2] = val; t->armed |= 4; break;
    case 0x1C: t->alarm[3] = val; t->armed |= 8; break;
    case 0x20: t->armed &= ~val; break;  /* W1C */
    case 0x30: t->paused = val & 1; break;
    case 0x34: break;  /* LOCKED (not modelled) */
    case 0x38: break;  /* SOURCE (not modelled) */
    case 0x3C: t->intr &= ~val; break;   /* W1C */
    case 0x40: {  /* INTE: signal NVIC for newly-enabled pending bits */
        extern void nvic_signal_irq(uint32_t irq);
        t->inte = val & 0xF;
        uint32_t ints = (t->intr | t->intf) & t->inte;
        for (int i = 0; i < 4; i++)
            if (ints & (1u << i)) nvic_signal_irq(4u + (uint32_t)i);
        break;
    }
    case 0x44: {  /* INTF: signal NVIC for newly-forced pending bits */
        extern void nvic_signal_irq(uint32_t irq);
        t->intf = val & 0xF;
        uint32_t ints = (t->intr | t->intf) & t->inte;
        for (int i = 0; i < 4; i++)
            if (ints & (1u << i)) nvic_signal_irq(4u + (uint32_t)i);
        break;
    }
    default: break;
    }
}

void rp2350_timer1_tick(rp2350_periph_state_t *state, uint32_t us) {
    rp2350_timer1_state_t *t = &state->timer1;
    if (t->paused || us == 0 || (power_stopped & POWER_TIMER1)) return;
    /* Check alarms: ALARMn == TIMELR, as in timer_tick (timer.c) */
    uint32_t prev_lo = (uint32_t)t->time_us;
    t->time_us += us;
    for (int i = 0; i < 4; i++) {
        if ((t->armed & (1u << i)) && t->alarm[i] - prev_lo <= us) {
            extern void nvic_signal_irq(uint32_t irq);
            t->intr |= (1u << i);
            t->armed &= ~(1u << i);
            if ((t->intr | t->intf) & t->inte & (1u << i))
                nvic_signal_irq(4u + (uint32_t)i);  /* TIMER1_IRQ_i */
        }
    }
}

int rp2350_timer1_irq_line(int i) {
    const rp2350_periph_state_t *state = membus_rp2350_periph;
    if (!state) return 0;
    const rp2350_timer1_state_t *t = &state->timer1;
    return (int)((t->intr | t->intf) & t->inte) >> i & 1;
}

void rp2350_periph_tick(rp2350_periph_state_t *state, uint32_t us) {
    rp2350_timer1_tick(state, us);
    powman_tick(&state->powman, us);
}

uint32_t rp2350_timer1_next_wakeup_us(rp2350_periph_state_t *state) {
    rp2350_timer1_state_t *t;
    uint32_t now, best = 0xFFFFFFFF;
    int found, i;
    if (!state) return 1000;
    t = &state->timer1;
    if (t->paused) return 1000;
    now = (uint32_t)(t->time_us & 0xFFFFFFFF);
    found = 0;
    for (i = 0; i < 4; i++) {
        uint32_t dt;
        if (!(t->armed & (1u << i)))
            continue;
        found = 1;
        dt = t->alarm[i] - now;
        if (dt == 0)
            return 1;  /* due: the minimal step fires it */
        if (dt < best)
            best = dt;
    }
    if (!found)
        return 1000;  /* nothing armed: same idle chunk as TIMER0 */
    return best;
}

/* ========================================================================
 * Unified Read/Write Dispatch
 * ======================================================================== */

uint32_t rp2350_periph_read32(rp2350_periph_state_t *state, uint32_t addr) {
    uint32_t base = addr & ~0x3000u;

    /* TICKS */
    if (base >= RP2350_TICKS_BASE && base < RP2350_TICKS_BASE + 0x100)
        return ticks_read(&state->ticks, base - RP2350_TICKS_BASE);

    /* POWMAN */
    if (base >= RP2350_POWMAN_BASE && base < RP2350_POWMAN_BASE + 0x100)
        return powman_read(&state->powman, base - RP2350_POWMAN_BASE);

    /* QMI */
    if (base >= RP2350_QMI_BASE && base < RP2350_QMI_BASE + 0x100)
        return qmi_read(&state->qmi, base - RP2350_QMI_BASE);

    /* OTP controller + data */
    if (base >= RP2350_OTP_BASE && base < RP2350_OTP_BASE + 0x100)
        return otp_read(&state->otp, base);
    if (addr >= RP2350_OTP_DATA_BASE && addr < RP2350_OTP_DATA_BASE + OTP_DATA_SIZE)
        return otp_read(&state->otp, addr);

    /* BOOTRAM scratch plus adjacent bootrom registers */
    if (addr >= RP2350_BOOTRAM_BASE && addr < RP2350_BOOTRAM_BASE + BOOTRAM_REGS_END)
        return bootram_read(state, addr);

    /* TIMER1 */
    if (base >= RP2350_TIMER1_BASE && base < RP2350_TIMER1_BASE + 0x100)
        return timer1_read(&state->timer1, base - RP2350_TIMER1_BASE);

    /* TIMER0 at RP2350 address — redirect to RP2040 timer via offset translation.
     * RP2350 inserts LOCKED/SOURCE at +0x34/+0x38, shifting DBGPAUSE/PAUSE/
     * INTR/INTE/INTF/INTS by +8: subtract 8 for offsets >= +0x2C so guest
     * DBGPAUSE/PAUSE/INTR/INTE/INTF/INTS land on the shared model's
     * RP2040-map registers. Guest LOCKED/SOURCE (+0x34/+0x38) become
     * TIMER_LOCKED_RP2350/SOURCE_RP2350 sentinels (write-ignored; the
     * shared model never locks and always runs on clk_sys). This keeps
     * the shared timer model on ONE map — no alias cases inside
     * timer_read32/timer_write32. */
    if (base >= RP2350_TIMER0_BASE && base < RP2350_TIMER0_BASE + 0x100) {
        extern uint32_t timer_read32(uint32_t addr);
        uint32_t off = base - RP2350_TIMER0_BASE;
        if (off == 0x34u) return timer_read32(0x40054000u + 0x100u); /* LOCKED: RAZ */
        if (off == 0x38u) return timer_read32(0x40054000u + 0x104u); /* SOURCE: RAZ */
        if (off >= 0x2Cu) off -= 8u;
        return timer_read32(0x40054000 + off);
    }

    /* GLITCH */
    if (base >= RP2350_GLITCH_BASE && base < RP2350_GLITCH_BASE + 0x20) {
        uint32_t idx = (base - RP2350_GLITCH_BASE) / 4;
        return (idx < 8) ? state->glitch_regs[idx] : 0;
    }

    /* CORESIGHT */
    if (base >= RP2350_CORESIGHT_BASE && base < RP2350_CORESIGHT_BASE + 0x40) {
        uint32_t idx = (base - RP2350_CORESIGHT_BASE) / 4;
        return (idx < 16) ? state->coresight_regs[idx] : 0;
    }

    /* ACCESSCTRL */
    if (base >= 0x40160000 && base < 0x40160000 + 0x100) {
        uint32_t idx = (base - 0x40160000) / 4;
        return (idx < 64) ? state->accessctrl_regs[idx] : 0;
    }

    return 0;
}

void rp2350_periph_write32(rp2350_periph_state_t *state, uint32_t addr, uint32_t val) {
    /* RP2350 atomic aliases (+0x1000 XOR / +0x2000 SET / +0x3000 CLR):
     * the SDK uses hw_set_bits/hw_clear_bits for INTE/INTF/ARMED, so
     * strip the alias and apply RMW. INTR is W1C — route all aliases
     * as a direct W1C write (RMW would clear (cur|val) instead of val,
     * same rule as the shared RP2040 timer path in membus.c). */
    uint32_t alias = addr & 0x3000u;
    uint32_t base = addr & ~0x3000u;

    /* POWMAN looks for its password before the bits are combined. */
    if (base >= RP2350_POWMAN_BASE && base < RP2350_POWMAN_BASE + 0x100) {
        powman_write(&state->powman, base - RP2350_POWMAN_BASE, val, alias);
        return;
    }
    /* The rows of the OTP are read-only, and their addresses use the bits of
     * the aliases. */
    if (addr >= RP2350_OTP_DATA_BASE && addr < RP2350_OTP_DATA_BASE + OTP_DATA_SIZE) return;

    if (alias == 0x2000u) {  /* SET: cur | val */
        uint32_t cur = rp2350_periph_read32(state, base);
        /* INTR has no SET meaning; INTE/INTF/ARMED do. Guard INTR. */
        uint32_t off = base & 0xFFu;
        int is_t0 = (base >= RP2350_TIMER0_BASE && base < RP2350_TIMER0_BASE + 0x100);
        int is_t1 = (base >= RP2350_TIMER1_BASE && base < RP2350_TIMER1_BASE + 0x100);
        if (!((is_t0 || is_t1) && off == 0x3Cu))
            val = cur | val;
        base = addr & ~0x3000u;
        addr = base;
    } else if (alias == 0x3000u) {  /* CLR: cur & ~val */
        uint32_t cur = rp2350_periph_read32(state, base);
        uint32_t off = base & 0xFFu;
        int is_t0 = (base >= RP2350_TIMER0_BASE && base < RP2350_TIMER0_BASE + 0x100);
        int is_t1 = (base >= RP2350_TIMER1_BASE && base < RP2350_TIMER1_BASE + 0x100);
        if (!((is_t0 || is_t1) && off == 0x3Cu))
            val = cur & ~val;
        addr = base;
    } else if (alias == 0x1000u) {  /* XOR: cur ^ val */
        uint32_t cur = rp2350_periph_read32(state, base);
        val = cur ^ val;
        addr = base;
    }

    /* TICKS */
    if (base >= RP2350_TICKS_BASE && base < RP2350_TICKS_BASE + 0x100) {
        ticks_write(&state->ticks, base - RP2350_TICKS_BASE, val);
        return;
    }

    /* QMI */
    if (base >= RP2350_QMI_BASE && base < RP2350_QMI_BASE + 0x100) {
        qmi_write(&state->qmi, base - RP2350_QMI_BASE, val);
        return;
    }

    /* OTP */
    if (base >= RP2350_OTP_BASE && base < RP2350_OTP_BASE + 0x100) {
        otp_write(&state->otp, base, val);
        return;
    }

    /* BOOTRAM scratch plus adjacent bootrom registers */
    if (addr >= RP2350_BOOTRAM_BASE && addr < RP2350_BOOTRAM_BASE + BOOTRAM_REGS_END) {
        bootram_write(state, addr, val);
        return;
    }

    /* TIMER1 */
    if (base >= RP2350_TIMER1_BASE && base < RP2350_TIMER1_BASE + 0x100) {
        timer1_write(&state->timer1, base - RP2350_TIMER1_BASE, val);
        return;
    }

    /* TIMER0 at RP2350 address — redirect (same translation as the read
     * path above: LOCKED/SOURCE dropped, >= +0x2C shifted by -8). */
    if (base >= RP2350_TIMER0_BASE && base < RP2350_TIMER0_BASE + 0x100) {
        extern void timer_write32(uint32_t addr, uint32_t val);
        uint32_t off = base - RP2350_TIMER0_BASE;
        if (off == 0x34u || off == 0x38u) return; /* LOCKED/SOURCE: WI */
        if (off >= 0x2Cu) off -= 8u;
        timer_write32(0x40054000 + off, val);
        return;
    }

    /* GLITCH */
    if (base >= RP2350_GLITCH_BASE && base < RP2350_GLITCH_BASE + 0x20) {
        uint32_t idx = (base - RP2350_GLITCH_BASE) / 4;
        if (idx < 8) state->glitch_regs[idx] = val;
        return;
    }

    /* CORESIGHT */
    if (base >= RP2350_CORESIGHT_BASE && base < RP2350_CORESIGHT_BASE + 0x40) {
        uint32_t idx = (base - RP2350_CORESIGHT_BASE) / 4;
        if (idx < 16) state->coresight_regs[idx] = val;
        return;
    }

    /* ACCESSCTRL */
    if (base >= 0x40160000 && base < 0x40160000 + 0x100) {
        uint32_t idx = (base - 0x40160000) / 4;
        if (idx < 64) state->accessctrl_regs[idx] = val;
        return;
    }
}

uint8_t rp2350_periph_read8(rp2350_periph_state_t *state, uint32_t addr) {
    /* BOOTRAM byte access */
    if (addr >= RP2350_BOOTRAM_BASE && addr < RP2350_BOOTRAM_BASE + BOOTRAM_SIZE)
        return state->bootram[addr - RP2350_BOOTRAM_BASE];
    /* Fall back to 32-bit read */
    uint32_t aligned = addr & ~3u;
    uint32_t val = rp2350_periph_read32(state, aligned);
    return (uint8_t)(val >> ((addr & 3) * 8));
}

void rp2350_periph_write8(rp2350_periph_state_t *state, uint32_t addr, uint8_t val) {
    /* BOOTRAM byte access */
    if (addr >= RP2350_BOOTRAM_BASE && addr < RP2350_BOOTRAM_BASE + BOOTRAM_SIZE) {
        state->bootram[addr - RP2350_BOOTRAM_BASE] = val;
        return;
    }
    /* Other peripherals: read-modify-write */
    uint32_t aligned = addr & ~3u;
    uint32_t word = rp2350_periph_read32(state, aligned);
    uint32_t shift = (addr & 3) * 8;
    word = (word & ~(0xFFu << shift)) | ((uint32_t)val << shift);
    rp2350_periph_write32(state, aligned, word);
}
