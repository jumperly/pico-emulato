/*
 * RP2350-Specific Peripheral Emulation
 *
 * Peripherals that are new or different on RP2350 vs RP2040:
 *   - TICKS (0x40108000): Tick generators for watchdog/timer clocking
 *   - POWMAN (0x40100000): Power manager (AON domain)
 *   - QMI (0x400D0000): QSPI memory interface (replaces XIP SSI)
 *   - OTP (0x40120000/0x40130000): One-time programmable memory + data readout
 *   - BOOTRAM (0x400E0000): 256-byte boot scratch RAM
 *   - GLITCH (0x40158000): Glitch detector
 *   - CORESIGHT (0x40140000): CoreSight trace peripherals
 *   - ACCESSCTRL (0x40160000): Peripheral access control
 *   - TIMER1 (0x400B8000): Second hardware timer (instance of RP2040 timer)
 *   - PIO2 (0x50400000): Third PIO block
 *
 * These are handled in the RV memory bus and membus fallthrough for RP2350 mode.
 */

#ifndef RP2350_PERIPH_H
#define RP2350_PERIPH_H

#include <stdint.h>

/* ========================================================================
 * TICKS Peripheral (0x40108000)
 * Tick generators for proc0, proc1, timer0, timer1, watchdog and riscv
 * (RP2350 datasheet 8.5.2, table 649): CTRL (ENABLE bit 0, RUNNING bit 1),
 * CYCLES (clk_ref cycles per tick, bits 8:0) and COUNT (read-only), 12
 * bytes per generator. Each tick is clk_ref / CYCLES.
 * ======================================================================== */

#define RP2350_TICKS_NUM_GENERATORS  6
#define RP2350_TICK_PROC0     0
#define RP2350_TICK_PROC1     1
#define RP2350_TICK_WATCHDOG  4

typedef struct {
    uint32_t ctrl[RP2350_TICKS_NUM_GENERATORS];   /* CTRL.ENABLE */
    uint32_t cycles[RP2350_TICKS_NUM_GENERATORS]; /* CYCLES */
} rp2350_ticks_state_t;

/* ========================================================================
 * POWMAN (0x40100000)
 * Power manager — controls voltage regulators, power domains, AON timer.
 * ======================================================================== */

typedef struct {
    uint32_t regs[64];         /* by offset / 4 */
    uint64_t time_ms;          /* always-on timer */
    uint64_t phase;            /* towards its next millisecond */
    uint32_t xosc;             /* tick source: the crystal, else the LPOSC */
    uint64_t pins;             /* the levels PWRUP0-3 look at */
} rp2350_powman_state_t;

#define POWMAN_CHIP_RESET            0x2C
#define POWMAN_HAD_SWCORE_PD         (1u << 25)
#define POWMAN_HAD_WATCHDOG_RESET    (1u << 28)

/* ========================================================================
 * QMI (0x400D0000)
 * QSPI Memory Interface: the flash interface of the RP2350, where the RP2040
 * has its SSI.
 * ======================================================================== */

/* The datasheet names no depth. Both levels have three bits. */
#define QMI_FIFO_DEPTH  4u

typedef struct {
    uint32_t direct_csr;       /* the bits a program can write */
    uint32_t window[2][5];     /* TIMING, RFMT, RCMD, WFMT, WCMD of both memories */
    uint32_t atrans[8];        /* address translation */
    /* Direct mode */
    uint32_t tx_fifo[QMI_FIFO_DEPTH], rx_fifo[QMI_FIFO_DEPTH];
    uint8_t tx_head, tx_count, rx_head, rx_count;
    uint8_t shifting;          /* a frame is on the bus ... */
    uint32_t frame;            /* ... this one ... */
    uint64_t frame_end;        /* ... until this cycle of clk_sys */
    uint64_t quiet_at;         /* BUSY falls, half a clock after the last frame */
} rp2350_qmi_state_t;

/* ========================================================================
 * OTP (0x40120000 control, 0x40130000 data)
 * One-Time Programmable memory, 4096 rows: 16 bits of data and 8 of ECC each.
 * ======================================================================== */

#define OTP_NUM_ROWS  4096
#define OTP_DATA_SIZE 0x10000   /* two rows a word, one raw row a word, both again guarded */

typedef struct {
    uint16_t data[OTP_NUM_ROWS];  /* OTP data (16-bit per row) */
    uint32_t ctrl_regs[32];       /* OTP controller registers */
} rp2350_otp_state_t;

/* ========================================================================
 * BOOTRAM (0x400E0000)
 * 1KB boot scratch RAM plus adjacent bootrom-owned registers.
 * ======================================================================== */

#define BOOTRAM_SIZE                 0x400
#define BOOTRAM_WRITE_ONCE_OFFSET    0x800
#define BOOTRAM_BOOTLOCK_STAT_OFFSET 0x808
#define BOOTRAM_BOOTLOCK0_OFFSET     0x80C
#define BOOTRAM_BOOTLOCK_COUNT       8
#define BOOTRAM_REGS_END             0x82C

/* ========================================================================
 * TIMER1 (0x400B8000)
 * Second hardware timer — same register layout as RP2040 timer.
 * ======================================================================== */

typedef struct {
    uint64_t time_us;
    uint32_t alarm[4];
    uint32_t armed;
    uint32_t intr;
    uint32_t inte;
    uint32_t intf;
    uint32_t paused;
    uint32_t latched_high;     /* For atomic 64-bit reads */
} rp2350_timer1_state_t;

/* ========================================================================
 * Unified RP2350 Peripheral State
 * ======================================================================== */

typedef struct {
    rp2350_ticks_state_t ticks;
    rp2350_powman_state_t powman;
    rp2350_qmi_state_t qmi;
    rp2350_otp_state_t otp;
    rp2350_timer1_state_t timer1;
    uint8_t bootram[BOOTRAM_SIZE];
    uint32_t bootram_write_once[2];
    uint32_t bootram_bootlock_stat;
    uint32_t glitch_regs[8];      /* Glitch detector */
    uint32_t coresight_regs[16];  /* CoreSight trace */
    uint32_t accessctrl_regs[64]; /* Access control */
} rp2350_periph_state_t;

/* ========================================================================
 * API
 * ======================================================================== */

void rp2350_periph_init(rp2350_periph_state_t *state, int for_arm);

/* flash_select_xip_read_mode() of the boot ROM (datasheet 5.4.8.14) */
void rp2350_qmi_select_xip(rp2350_qmi_state_t *q, uint32_t mode, uint32_t clkdiv);
/* Bring the bus up to the present cycle. */
void rp2350_qmi_run(rp2350_qmi_state_t *q);

/* Returns 1 if addr is handled, 0 otherwise */
int rp2350_periph_match(uint32_t addr);

uint32_t rp2350_periph_read32(rp2350_periph_state_t *state, uint32_t addr);
void rp2350_periph_write32(rp2350_periph_state_t *state, uint32_t addr, uint32_t val);

uint8_t rp2350_periph_read8(rp2350_periph_state_t *state, uint32_t addr);
void rp2350_periph_write8(rp2350_periph_state_t *state, uint32_t addr, uint8_t val);

/* `us` microseconds went by: TIMER1 and the always-on timer of POWMAN. */
void rp2350_periph_tick(rp2350_periph_state_t *state, uint32_t us);

/* The alarm of the always-on timer: is it up, and the microseconds until it is
 * (UINT64_MAX: never). It ends DORMANT without an interrupt enabled. */
int rp2350_alarm_is_due(const rp2350_periph_state_t *state);
uint64_t rp2350_alarm_us(const rp2350_periph_state_t *state);

/* The power-down of the switched core (6.2.3): does a request of STATE wait for
 * the processors to sleep; the core and the memories of the request go off; the
 * sources that ask it up again, as bits of CURRENT_PWRUP_REQ; the microseconds
 * until the alarm does (UINT64_MAX: never); it is on again. */
int rp2350_power_down_waits(const rp2350_periph_state_t *state);
void rp2350_power_down(rp2350_periph_state_t *state);
uint32_t rp2350_power_up_asked(const rp2350_periph_state_t *state);
uint64_t rp2350_power_up_us(const rp2350_periph_state_t *state);
void rp2350_power_up(rp2350_periph_state_t *state);
int rp2350_sram_domains_on(const rp2350_periph_state_t *state);

/* What stands behind the input buffers of the pins, for PWRUP0-3 */
void rp2350_pins_are(rp2350_periph_state_t *state, uint64_t pins);

/* Timer1 tick (called from CLINT tick) */
void rp2350_timer1_tick(rp2350_periph_state_t *state, uint32_t us);

/* Level of TIMER1_IRQ_i. */
int rp2350_timer1_irq_line(int i);

/* Time until the next armed TIMER1 alarm fires, in microseconds.
 * Same contract as timer_next_wakeup_us (1 when already due, 1000 when
 * idle): WFI/WFE fast-forward takes the min so TIMER1-armed sleeps
 * (RP2350 SDK alarm pool) wake on time. Pure: no NVIC side effects. */
uint32_t rp2350_timer1_next_wakeup_us(rp2350_periph_state_t *state);

#endif /* RP2350_PERIPH_H */
