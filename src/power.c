#include <string.h>
#include "power.h"
#include "clocks.h"
#include "devtools.h"
#include "dma.h"
#include "emulator.h"
#include "gpio.h"
#include "nvic.h"
#include "pio.h"
#include "pwm.h"
#include "rp2350_rv/rp2350_periph.h"

int power_state;
int power_up_pending;
uint32_t power_stopped;
uint32_t power_osc_waits;

static int followed;
static uint32_t osc_disabled;   /* switched off in CTRL */
static uint32_t osc_dormant;    /* stand until an event */
static uint32_t osc_starting;
static uint64_t osc_ready[2];   /* the cycle from which each of them is stable */

static double use[USE_COUNT];
static uint64_t use_since, use_cores;

#define XOSC_MHZ 12u

/* ========================================================================
 * Gates
 *
 * The bit of EN0, with 32 added the one of EN1; the blocks that cannot do
 * without this clock; the current it takes, uA per MHz (RP2350 datasheet,
 * Table 1690 "Baseline power consumption", halved where a block has two
 * clocks). The RP2040 has no such table: the share of a block is taken as the
 * same.
 *
 * The tick of the RP2040, which counts clk_ref for its timer and its watchdog,
 * has no gate; the RP2350 has CLK_REF_TICKS.
 * ======================================================================== */

typedef struct {
    uint8_t gate;
    uint32_t stops;
    float current;
} gate_t;

static const gate_t gates_rp2040[] = {
    { 1, POWER_ADC, 0 },
    { 5, 0, 2.6f },                          /* DMA */
    { 6, 0, 3.0f }, { 7, 0, 3.6f },          /* I2C0, I2C1 */
    { 8, POWER_IO, 12.25f }, { 11, 0, 12.25f }, /* IO, pads */
    { 12, POWER_PIO(0), 0 }, { 13, POWER_PIO(1), 0 },
    { 17, POWER_PWM, 9.9f },
    { 21, POWER_RTC, 0 },
    { 23, 0, 2.0f },                         /* SIO */
    { 24, 0, 0.85f }, { 25, 0, 0.85f },      /* SPI0 */
    { 26, 0, 0.7f }, { 27, 0, 0.7f },        /* SPI1 */
    { 32 + 5, POWER_TIMER0, 0.8f },
    { 32 + 6, POWER_UART(0), 1.3f }, { 32 + 7, POWER_UART(0), 1.3f },
    { 32 + 8, POWER_UART(1), 1.8f }, { 32 + 9, POWER_UART(1), 1.8f },
    { 32 + 11, POWER_USB, 0 },
    { 32 + 12, 0, 1.1f },                    /* watchdog */
    { 32 + 13, 0, 37.6f },                   /* XIP */
};

static const gate_t gates_rp2350[] = {
    { 2, POWER_ADC, 0 },
    { 7, 0, 2.6f },                          /* DMA */
    { 11, 0, 3.0f }, { 12, 0, 3.6f },        /* I2C0, I2C1 */
    { 13, POWER_IO, 12.25f }, { 17, 0, 12.25f }, /* IO, pads */
    { 18, POWER_PIO(0), 0 }, { 19, POWER_PIO(1), 0 }, { 20, POWER_PIO(2), 0 },
    { 23, POWER_AON, 0 },
    { 25, POWER_PWM, 9.9f },
    { 30, 0, 0.1f },                         /* SHA-256 */
    { 31, 0, 2.0f },                         /* SIO */
    { 32, 0, 0.85f }, { 32 + 1, 0, 0.85f },  /* SPI0 */
    { 32 + 2, 0, 0.7f }, { 32 + 3, 0, 0.7f },  /* SPI1 */
    { 32 + 17, POWER_TIMER0 | POWER_TIMER1 | POWER_WATCHDOG | POWER_TICKS, 0 },
    { 32 + 19, POWER_TIMER0, 0.8f }, { 32 + 20, POWER_TIMER1, 0.6f },
    { 32 + 21, 0, 0.8f },                    /* TRNG */
    { 32 + 22, POWER_UART(0), 1.3f }, { 32 + 23, POWER_UART(0), 1.3f },
    { 32 + 24, POWER_UART(1), 1.8f }, { 32 + 25, POWER_UART(1), 1.8f },
    { 32 + 27, POWER_USB, 0 },
    { 32 + 28, POWER_WATCHDOG, 1.1f },
    { 32 + 29, 0, 37.6f },                   /* XIP */
};

static const gate_t *gates(unsigned *count) {
    if (membus_rp2350_mode) {
        *count = sizeof(gates_rp2350) / sizeof(gates_rp2350[0]);
        return gates_rp2350;
    }
    *count = sizeof(gates_rp2040) / sizeof(gates_rp2040[0]);
    return gates_rp2040;
}

static int gate_is_open(unsigned gate) {
    const uint32_t *en = power_state == POWER_SLEEP ? clocks_state.sleep_en : clocks_state.wake_en;
    return en[gate / 32u] >> (gate % 32u) & 1u;
}

/* What the open gates take of the current of all */
static double open_share(void) {
    unsigned count;
    const gate_t *g = gates(&count);
    float open = 0, all = 0;
    for (unsigned i = 0; i < count; i++) {
        all += g[i].current;
        if (gate_is_open(g[i].gate)) open += g[i].current;
    }
    return open / all;
}

/* ========================================================================
 * Sources of the clocks
 * ======================================================================== */

/* The ring oscillator has no exact frequency: nominal, RP2040 datasheet 2.17
 * and RP2350 datasheet 8.3. */
static double rosc_mhz(void) { return membus_rp2350_mode ? 11.0 : 6.5; }

int power_pll_is_on(const pll_state_t *pll) {
    return !(pll->pwr & (1u << 5 | 1u << 0)); /* VCOPD, PD */
}

static double pll_mhz(const pll_state_t *pll) {
    uint32_t refdiv = pll->cs & 0x3Fu, one = pll->prim >> 16 & 7u, two = pll->prim >> 12 & 7u;
    if (!power_pll_is_on(pll)) return 0;
    return (double)XOSC_MHZ * (pll->fbdiv & 0xFFFu) / ((refdiv ? refdiv : 1u) * (one ? one : 1u) * (two ? two : 1u));
}

/* CLK_x_DIV: 24.8 on the RP2040, 16.16 on the RP2350, INT 0 is the longest */
static double divided(double mhz, uint32_t div) {
    double by = div / (membus_rp2350_mode ? 65536.0 : 256.0);
    return mhz / (by < 1 ? 65536.0 : by);
}

/* The oscillator that drives clk_ref; 0 for a PLL, a pin and the low power
 * oscillator, which nothing here stops. */
static uint32_t ref_source(double *mhz) {
    uint32_t ctrl = clocks_state.clk_ctrl[CLK_REF], osc = 0;
    double from = 0;
    switch (ctrl & 3u) {
    case 0: osc = OSC_ROSC; from = rosc_mhz(); break;
    case 1: if (!(ctrl >> 5 & 3u)) from = pll_mhz(&clocks_state.pll_usb); break;
    case 2: osc = OSC_XOSC; from = XOSC_MHZ; break;
    default: if (membus_rp2350_mode) from = 0.032768; break;
    }
    *mhz = divided(from, clocks_state.clk_div[CLK_REF]);
    return osc;
}

/* The same for clk_sys, the clock of the processors */
static uint32_t sys_source(double *mhz) {
    uint32_t ctrl = clocks_state.clk_ctrl[CLK_SYS], osc = 0;
    double from = 0;
    if (!(ctrl & 1u)) osc = ref_source(&from);
    else switch (ctrl >> 5 & 7u) {
    case 0: from = pll_mhz(&clocks_state.pll_sys); break;
    case 1: from = pll_mhz(&clocks_state.pll_usb); break;
    case 2: osc = OSC_ROSC; from = rosc_mhz(); break;
    case 3: osc = OSC_XOSC; from = XOSC_MHZ; break;
    default: break;
    }
    *mhz = divided(from, clocks_state.clk_div[CLK_SYS]);
    return osc;
}

/* ========================================================================
 * Which clocks stand
 * ======================================================================== */

static uint32_t standing(void) {
    if (!followed) return 0;
    if (power_state >= POWER_DORMANT) return ~0u;
    uint32_t stands = 0;
    unsigned count;
    double mhz;
    const gate_t *g = gates(&count);
    for (unsigned i = 0; i < count; i++)
        if (!gate_is_open(g[i].gate)) stands |= g[i].stops;
    /* The generator of clk_usb, which stands between CLK_HSTX and CLK_ADC on
     * the RP2350 */
    if (!(clocks_state.clk_ctrl[membus_rp2350_mode ? CLK_USB + 1 : CLK_USB] & (1u << 11)))
        stands |= POWER_USB;
    /* The ticks and the always-on timer count clk_ref. */
    if (ref_source(&mhz) & (osc_disabled | osc_dormant | osc_starting))
        stands |= POWER_TIMER0 | POWER_TIMER1 | POWER_WATCHDOG | POWER_TICKS | POWER_AON;
    return stands;
}

void power_update(void) {
    const uint32_t pio = POWER_PIO(0) | POWER_PIO(1) | POWER_PIO(2);
    uint32_t next = standing(), changed = next ^ power_stopped;
    if (!changed) return;
    if (changed & pio) pio_settle();
    power_stopped = next;
    cpu_outside++;
    if (changed & ~next & POWER_IO) gpio_irq_line_up(CORE0); /* what the pins did meanwhile */
#ifdef __EMSCRIPTEN__
    /* The circuit sees where a PWM stands, and that it goes on. */
    if ((changed & POWER_PWM) && pwm_state.en) {
        extern void picoemu_bridge_pwm_changed(void);
        picoemu_bridge_pwm_changed();
    }
#endif
}

static rp2350_periph_state_t *always_on(void) {
    return membus_rp2350_mode ? (rp2350_periph_state_t *)membus_rp2350_periph : NULL;
}

void power_enter(int state) {
    if (!followed || state == power_state) return;
    power_settle();
    power_state = state;
    if (state == POWER_OFF) rp2350_power_down(always_on());
    power_update();
}

int power_can_shut(void) {
    if (power_state != POWER_RUN || !cores[CORE0].is_wfi || !always_on()) return 0;
    if (!cores[CORE1].is_halted && !cores[CORE1].is_wfi) return 0;
    return followed && rp2350_power_down_waits(always_on());
}

int power_can_sleep(void) {
    if (power_state != POWER_RUN || !cores[CORE0].is_wfi || dma_is_busy()) return 0;
    for (int c = 0; c < NUM_CORES; c++) {
        /* A parked core 1 waits in the boot ROM, in a deep sleep of its own. */
        if (!cores[c].is_halted && !nvic_sleeps_deep(c)) return 0;
    }
    return followed;
}

/* ========================================================================
 * Oscillators
 * ======================================================================== */

static uint64_t osc_start_cycles(uint32_t osc) {
    uint64_t cpus = timing_config.cycles_per_us ? timing_config.cycles_per_us : 1;
    if (osc == OSC_ROSC) return cpus; /* "~1us" (RP2040 datasheet 2.11.3) */
    /* STARTUP: DELAY 13:0 in 256 cycles of the crystal, X4 20 */
    uint64_t delay = (uint64_t)(clocks_state.xosc_startup & 0x3FFFu) << 8;
    if (clocks_state.xosc_startup & (1u << 20)) delay *= 4u;
    return delay * cpus / XOSC_MHZ;
}

static void osc_start(uint32_t which) {
    for (unsigned i = 0; i < 2; i++)
        if (which & (1u << i)) osc_ready[i] = global_cycle_count + osc_start_cycles(1u << i);
    osc_disabled &= ~which;
    osc_dormant &= ~which;
    osc_starting |= which;
    if (which & OSC_XOSC) clocks_state.xosc_dormant = OSC_DORMANT_WAKE;
    if (which & OSC_ROSC) clocks_state.rosc_dormant = OSC_DORMANT_WAKE;
    power_osc_waits = osc_dormant | osc_starting;
}

/* An oscillator stops; the chip with it if it drives the processors. */
static void osc_stop(uint32_t osc, uint32_t *how) {
    double mhz;
    *how |= osc;
    osc_starting &= ~osc;
    power_osc_waits = osc_dormant | osc_starting;
    if (sys_source(&mhz) == osc) power_enter(POWER_DORMANT);
    else power_update();
}

void power_osc_enable(int osc, uint32_t ctrl) {
    uint32_t enable = ctrl >> 12 & 0xFFFu;
    if (!followed) return;
    if (enable == 0xD1E) {
        if (!(osc_disabled & osc)) osc_stop(osc, &osc_disabled);
    } else if ((osc_disabled & osc) && (enable == 0xFAB || osc == OSC_ROSC)) {
        /* "An invalid setting will enable the oscillator": the ring oscillator */
        osc_start(osc);
        power_update();
    }
}

void power_osc_dormant(int osc, int stop) {
    if (!followed) return;
    if (stop) osc_stop(osc, &osc_dormant);
    else if (osc_dormant & osc) osc_start(osc);
}

int power_osc_is_on(int osc) { return !((osc_disabled | osc_dormant) & osc); }

int power_osc_is_stable(int osc) {
    return power_osc_is_on(osc) && (!(osc_starting & osc) || global_cycle_count >= osc_ready[osc >> 1]);
}

/* An event of a pin or, on the RP2350, the alarm of the always-on timer
 * starts the oscillators that DORMANT stopped, not those switched off. */
static void osc_look(void) {
    rp2350_periph_state_t *aon = always_on();
    if (osc_dormant && (gpio_wakes_dormant() || (aon && rp2350_alarm_is_due(aon)))) osc_start(osc_dormant);
}

void power_poll(void) {
    osc_look();
    for (unsigned i = 0; i < 2; i++)
        if (global_cycle_count >= osc_ready[i]) osc_starting &= ~(1u << i);
    power_osc_waits = osc_dormant | osc_starting;
    power_update();
}

uint64_t power_dormant(uint64_t cycles) {
    uint64_t cpus = timing_config.cycles_per_us ? timing_config.cycles_per_us : 1;
    uint32_t acc = timing_config.cycle_accumulator;
    rp2350_periph_state_t *aon = always_on();
    double mhz;
    uint32_t osc = sys_source(&mhz);
    int off = power_state == POWER_OFF, starts = 0;
    if (power_state < POWER_DORMANT || power_up_pending) return 0;
    if (off) {
        if ((power_up_pending = rp2350_power_up_asked(aon) != 0)) return 0;
    } else {
        osc_look();
        starts = (osc_starting & osc) != 0;
    }
    if (starts) {
        uint64_t ready = osc_ready[osc >> 1], left = ready > global_cycle_count ? ready - global_cycle_count : 0;
        if (left < cycles) cycles = left;
    } else if (aon && (off || osc_dormant)) {
        uint64_t us = off ? rp2350_power_up_us(aon) : rp2350_alarm_us(aon);
        if (us <= cycles / cpus && us * cpus - acc < cycles) cycles = us * cpus - acc;
    }
    uint64_t passed = acc + cycles;
    timing_config.cycle_accumulator = (uint32_t)(passed % cpus);
    if (aon) rp2350_periph_tick(aon, (uint32_t)(passed / cpus));
    global_cycle_count += cycles;
    if (off) power_up_pending = rp2350_power_up_asked(aon) != 0;
    if (starts && global_cycle_count >= osc_ready[osc >> 1]) {
        osc_starting &= ~osc;
        power_osc_waits = osc_dormant | osc_starting;
        power_enter(POWER_RUN);
    }
    return cycles;
}

/* ========================================================================
 * Use
 * ======================================================================== */

void power_settle(void) {
    uint64_t now = global_cycle_count, awake = cpu_awake_cycles();
    double cycles = now > use_since ? (double)(now - use_since) : 0;
    double busy = awake > use_cores ? (double)(awake - use_cores) : 0;
    use_since = now;
    use_cores = awake;
    if (!followed || !cycles) return;
    double us = cycles / (timing_config.cycles_per_us ? timing_config.cycles_per_us : 1);
    if (power_state == POWER_OFF) {
        use[USE_OFF] += us;
        use[USE_KEPT] += us * rp2350_sram_domains_on(always_on());
        return;
    }
    int sys = power_pll_is_on(&clocks_state.pll_sys), usb = power_pll_is_on(&clocks_state.pll_usb);
    if (sys) use[USE_PLL_SYS] += us;
    if (usb) use[USE_PLL_USB] += us;
    if (power_state == POWER_DORMANT) {
        use[USE_DORMANT] += us;
        return;
    }
    double mhz, open = open_share();
    sys_source(&mhz);
    use[USE_AWAKE] += us;
    use[sys || usb ? USE_PLL_TREE : USE_OSC_TREE] += us * mhz * open;
    use[USE_SHUT] += us * mhz * (1 - open);
    use[USE_CORES] += us * mhz * busy / cycles;
}

double picoemu_power_use(int what) {
    if (what < 0 || what >= USE_COUNT) return 0;
    if (!what) power_settle();
    double used = use[what];
    use[what] = 0;
    return used;
}

/* ========================================================================
 * Reset
 * ======================================================================== */

void power_reset(void) {
    power_state = POWER_RUN;
    power_up_pending = 0;
    osc_disabled = osc_dormant = osc_starting = power_osc_waits = 0;
    osc_ready[0] = osc_ready[1] = 0;
    power_update();
}

void power_set_followed(int on) {
    followed = on;
    memset(use, 0, sizeof(use));
    use_since = global_cycle_count;
    use_cores = cpu_awake_cycles();
    power_reset();
}
