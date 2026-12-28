#include <stdio.h>
#include <string.h>
#include "clocks.h"
#include "devtools.h"
#include "emulator.h"
#include "power.h"
#include "rp2350_rv/rp2350_periph.h"

extern void *membus_rp2350_periph;

/* Global clock-domain peripheral state */
clocks_state_t clocks_state;

/* Watchdog reboot flag - checked by main loop */
int watchdog_reboot_pending = 0;

static inline uint32_t resets_all_mask(void) {
    return membus_rp2350_mode ? RP2350_RESETS_ALL_MASK : RP2040_RESETS_ALL_MASK;
}

static inline uint32_t psm_all_mask(void) {
    return membus_rp2350_mode ? RP2350_PSM_ALL_MASK : RP2040_PSM_ALL_MASK;
}

static inline uint32_t psm_proc1_mask(void) {
    return membus_rp2350_mode ? RP2350_PSM_FRCE_OFF_PROC1_BITS : RP2040_PSM_FRCE_OFF_PROC1_BITS;
}

/* The clocks there are in EN0 and EN1 */
static uint32_t clock_enable_mask(int reg) {
    if (!reg) return 0xFFFFFFFFu;
    return membus_rp2350_mode ? 0x7FFFFFFFu : 0x7FFFu;
}

/* clk_peri of the RP2040 has no divider. */
uint32_t clocks_div_bits(int gen) {
    static const uint32_t bits[2][NUM_CLOCK_GENERATORS] = {
        { ~0u, ~0u, ~0u, ~0u, 0x300, ~0u, 0, 0x300, 0x300, ~0u },
        { ~0u, ~0u, ~0u, ~0u, 0xFF0000, ~0u, 0x30000, 0x30000, 0xF0000, 0xF0000 },
    };
    return bits[membus_rp2350_mode ? 1 : 0][gen];
}

static const pll_state_t pll_off = { .cs = 1, .pwr = 0x2D, .prim = 0x77000 };

/* Initialize all clock-domain peripherals */
void clocks_init(void) {
    clocks_reset();
}

/* Reset to power-on defaults */
void clocks_reset(void) {
    power_settle();
    memset(&clocks_state, 0, sizeof(clocks_state_t));

    /* RP2040 boots with all peripherals held in reset */
    clocks_state.reset = resets_all_mask();

    /* CLK_*_DIV resets to 1. INT is 31:8 on RP2040 and starts at bit 16 on
     * RP2350. A HAL that leaves a divider alone (embassy-rp, CLK_PERI)
     * counts on it: the baud rates follow clk_peri. */
    for (int i = 0; i < NUM_CLOCK_GENERATORS; i++) {
        clocks_state.clk_div[i] = (membus_rp2350_mode ? 1u << 16 : 1u << 8) & clocks_div_bits(i);
    }
    clocks_state.rosc_random = 0x3f04b16du;
    clocks_state.rosc_ctrl = 0xFABu << 12 | 0xAA0u; /* on, FREQ_RANGE LOW */
    clocks_state.rosc_div = 0xAA0u + 16u;
    clocks_state.rosc_phase = 1u << 3;
    if (membus_rp2350_mode) {
        /* From A3 on clk_sys takes the ring oscillator itself, of random drive
         * strength, and the boot ROM makes it four times as fast, clk_ref not
         * (RP2350 datasheet 8.3.1, C.2). */
        clocks_state.rosc_freqa = 1u << 7 | 1u << 3;
        clocks_state.rosc_div = 0xAA00u + 2u;
        clocks_state.clk_div[CLK_REF] = 4u << 16;
        clocks_state.clk_ctrl[CLK_SYS] = 2u << 5 | 1u;
    }
    for (int i = 0; i < 2; i++)
        clocks_state.wake_en[i] = clocks_state.sleep_en[i] = clock_enable_mask(i);
    clocks_state.xosc_dormant = clocks_state.rosc_dormant = OSC_DORMANT_WAKE;

    /* XOSC defaults */
    clocks_state.xosc_startup = 0x00C4; /* Default startup delay */

    clocks_state.pll_sys = clocks_state.pll_usb = pll_off;

    clocks_state.fc0[FC0_MAX_KHZ] = 0x1FFFFFF;
    clocks_state.fc0[FC0_DELAY] = 1;
    clocks_state.fc0[FC0_INTERVAL] = 8;

    /* Watchdog tick disabled at reset */
    clocks_state.wdog_tick = 0;

    /* PSM defaults: everything powered on, nothing watchdog-selected */
    clocks_state.psm_frce_on = 0;
    clocks_state.psm_frce_off = 0;
    clocks_state.psm_wdsel = 0;
    power_reset();
}

/* ========================================================================
 * RP2040 Atomic Register Aliases
 *
 * Each peripheral's 4KB register space is mirrored 4 times in a 16KB block:
 *   +0x0000: Normal read/write
 *   +0x1000: XOR (write XORs with current value)
 *   +0x2000: SET (write ORs bits into current value)
 *   +0x3000: CLR (write clears bits from current value)
 *
 * This function applies the alias operation to a register value.
 * ======================================================================== */
static uint32_t apply_alias_write(uint32_t current, uint32_t val, uint32_t alias) {
    switch (alias) {
        case 0: return val;              /* Normal write */
        case 1: return current ^ val;    /* XOR */
        case 2: return current | val;    /* SET */
        case 3: return current & ~val;   /* CLR */
        default: return val;
    }
}

/* ========================================================================
 * Resets Peripheral
 * ======================================================================== */

static uint32_t resets_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* RESET */
            return clocks_state.reset;
        case 0x04: /* WDSEL */
            return clocks_state.wdsel;
        case 0x08: /* RESET_DONE */
            /* A peripheral is "done" when NOT held in reset */
            return (~clocks_state.reset) & resets_all_mask();
        default:
            return 0;
    }
}

static void resets_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;
    uint32_t before = clocks_state.reset, pll = membus_rp2350_mode ? 1u << 14 : 1u << 12;
    switch (offset) {
        case 0x00: /* RESET */
            clocks_state.reset = apply_alias_write(before, val, alias) & resets_all_mask();
            /* PLL_SYS and PLL_USB, the bit after it */
            if (clocks_state.reset & ~before & pll) clocks_state.pll_sys = pll_off;
            if (clocks_state.reset & ~before & pll << 1) clocks_state.pll_usb = pll_off;
            break;
        case 0x04: /* WDSEL */
            clocks_state.wdsel = apply_alias_write(
                clocks_state.wdsel, val, alias) & resets_all_mask();
            break;
        default:
            break;
    }
}

/* ========================================================================
 * Clocks Peripheral
 * ======================================================================== */

/* WAKE_EN0/1, SLEEP_EN0/1, ENABLED0/1: 0-5, or -1 */
static int clock_enable_register(uint32_t offset) {
    uint32_t first = membus_rp2350_mode ? 0xACu : 0xA0u;
    return offset >= first && offset < first + 24u ? (int)(offset - first) / 4 : -1;
}

/* ------------------------------------------------------------------------
 * Frequency counter: the edges of FC0_SRC in 2^INTERVAL times 1000 / 1024 us,
 * as many cycles of clk_ref as FC0_REF_KHZ makes of them (RP2040 datasheet
 * 2.15.4, RP2350 8.1.4)
 * ------------------------------------------------------------------------ */

static int fc0_register(uint32_t offset) {
    uint32_t first = membus_rp2350_mode ? 0x8Cu : 0x80u;
    return offset >= first && offset <= first + 4u * FC0_RESULT ? (int)(offset - first) / 4 : -1;
}

static void fc0_start(void) {
    const uint32_t *set = clocks_state.fc0;
    double mhz = power_clock_mhz((int)set[FC0_SRC]), ref = power_clock_mhz(FROM_REF);
    clocks_state.fc0_result = 0;
    clocks_state.fc0_ready = UINT64_MAX;
    if (!(ref > 0)) return;
    double us = (double)((uint64_t)set[FC0_REF_KHZ] << set[FC0_INTERVAL]) / 1024 / ref;
    uint64_t edges = (uint64_t)(mhz * us + 1e-6);
    uint32_t khz = (uint32_t)(edges << (15u - set[FC0_INTERVAL]) >> 5);
    clocks_state.fc0_result = (uint32_t)(edges << (15u - set[FC0_INTERVAL])) & 0x3FFFFFFFu;
    clocks_state.fc0_status = FC0_DONE | (!(mhz > 0) ? FC0_FAIL | FC0_DIED
                                          : khz < set[FC0_MIN_KHZ] ? FC0_FAIL | FC0_SLOW
                                          : khz > set[FC0_MAX_KHZ] ? FC0_FAIL | FC0_FAST : FC0_PASS);
    clocks_state.fc0_ready = global_cycle_count + (uint64_t)(us * timing_config.cycles_per_us + 0.5);
}

static uint32_t fc0_read(int reg) {
    int runs = global_cycle_count < clocks_state.fc0_ready;
    if (reg == FC0_STATUS) return runs ? FC0_RUNNING : clocks_state.fc0_status;
    if (reg == FC0_RESULT) return runs ? 0 : clocks_state.fc0_result;
    return clocks_state.fc0[reg];
}

static void fc0_write(int reg, uint32_t val, uint32_t alias) {
    static const uint32_t bits[] = { 0xFFFFF, 0x1FFFFFF, 0x1FFFFFF, 7, 15, 0xFF };
    if (reg > FC0_SRC) return;
    clocks_state.fc0[reg] = apply_alias_write(clocks_state.fc0[reg], val, alias) & bits[reg];
    if (reg == FC0_SRC) fc0_start();
}

static uint32_t clocks_domain_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    int en = clock_enable_register(offset), counter = fc0_register(offset);
    if (counter >= 0) return fc0_read(counter);
    if (en >= 4) en -= power_state == POWER_SLEEP ? 2 : 4; /* ENABLED shows those in force */
    if (en >= 0) return en < 2 ? clocks_state.wake_en[en] : clocks_state.sleep_en[en - 2];

    /* Clock generator registers: 10 generators, stride 0x0C each */
    if (offset < NUM_CLOCK_GENERATORS * 0x0C) {
        uint32_t gen = offset / 0x0C;
        uint32_t reg = offset % 0x0C;
        switch (reg) {
            case CLK_CTRL_OFFSET:
                return clocks_state.clk_ctrl[gen] |
                       (membus_rp2350_mode && gen != CLK_REF && gen != CLK_SYS && power_generator_mhz((int)gen) > 0
                            ? CLK_CTRL_ENABLED : 0);
            case CLK_DIV_OFFSET:
                return clocks_state.clk_div[gen];
            case CLK_SELECTED_OFFSET:
                if (gen == CLK_REF) {
                    return 1u << (clocks_state.clk_ctrl[gen] & 0x3u);
                }
                if (gen == CLK_SYS) {
                    return 1u << (clocks_state.clk_ctrl[gen] & 0x1u);
                }
                /* "This slice does not have a glitchless mux ... so this
                 * register is hardwired to 0x1": the SDK polls the two that do. */
                return 1;
            default:
                return 0;
        }
    }

    return 0; /* CLK_SYS_RESUS among others: no resuscitation */
}

static void clocks_domain_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;
    int en = clock_enable_register(offset), counter = fc0_register(offset);
    if (counter >= 0) {
        fc0_write(counter, val, alias);
        return;
    }
    if (en >= 0) {
        if (en >= 4) return; /* ENABLED is read-only */
        uint32_t *reg = en < 2 ? &clocks_state.wake_en[en] : &clocks_state.sleep_en[en - 2];
        *reg = apply_alias_write(*reg, val, alias) & clock_enable_mask(en & 1);
        return;
    }

    /* Clock generator registers */
    if (offset < NUM_CLOCK_GENERATORS * 0x0C) {
        uint32_t gen = offset / 0x0C;
        uint32_t reg = offset % 0x0C;
        switch (reg) {
            case CLK_CTRL_OFFSET:
                clocks_state.clk_ctrl[gen] = apply_alias_write(
                    clocks_state.clk_ctrl[gen], val, alias) & ~CLK_CTRL_ENABLED;
                break;
            case CLK_DIV_OFFSET:
                clocks_state.clk_div[gen] = apply_alias_write(
                    clocks_state.clk_div[gen], val, alias) & clocks_div_bits((int)gen);
                break;
            default:
                break;
        }
    }
    /* Other writes silently accepted */
}

/* ========================================================================
 * XOSC
 * ======================================================================== */

/* "An invalid write will also select WAKE" */
static void osc_dormant_write(int osc, uint32_t *reg, uint32_t val, uint32_t alias) {
    int stop = apply_alias_write(*reg, val, alias) == OSC_DORMANT_KEY;
    *reg = stop ? OSC_DORMANT_KEY : OSC_DORMANT_WAKE;
    power_osc_dormant(osc, stop);
}

static uint32_t xosc_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* CTRL */
            return clocks_state.xosc_ctrl;
        case 0x04: /* STATUS: STABLE and ENABLED from the reset on */
            return (power_osc_is_stable(OSC_XOSC) ? XOSC_STATUS_STABLE : 0u) |
                   (power_osc_is_on(OSC_XOSC) ? XOSC_STATUS_ENABLED : 0u);
        case 0x08: /* DORMANT */
            return clocks_state.xosc_dormant;
        case 0x0C: /* STARTUP */
            return clocks_state.xosc_startup;
        case 0x1C: /* COUNT */
            return clocks_state.xosc_count;
        default:
            return 0;
    }
}

static void xosc_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* CTRL */
            clocks_state.xosc_ctrl = apply_alias_write(
                clocks_state.xosc_ctrl, val, alias);
            power_osc_enable(OSC_XOSC, clocks_state.xosc_ctrl);
            break;
        case 0x08: /* DORMANT */
            osc_dormant_write(OSC_XOSC, &clocks_state.xosc_dormant, val, alias);
            break;
        case 0x0C: /* STARTUP */
            clocks_state.xosc_startup = apply_alias_write(
                clocks_state.xosc_startup, val, alias);
            break;
        case 0x1C: /* COUNT */
            clocks_state.xosc_count = apply_alias_write(
                clocks_state.xosc_count, val, alias);
            break;
        default:
            break;
    }
}

/* ========================================================================
 * PLL (shared between PLL_SYS and PLL_USB)
 * ======================================================================== */

static uint32_t pll_read(pll_state_t *pll, uint32_t offset) {
    switch (offset) {
        case PLL_CS_OFFSET:
            /* It locks at once when it is switched on, to a crystal that runs. */
            return pll->cs | (power_pll_is_on(pll) && power_clock_mhz(FROM_XOSC) > 0 ? PLL_CS_LOCK : 0u);
        case PLL_PWR_OFFSET:
            return pll->pwr;
        case PLL_FBDIV_INT_OFFSET:
            return pll->fbdiv;
        case PLL_PRIM_OFFSET:
            return pll->prim;
        default:
            return 0;
    }
}

static void pll_write(pll_state_t *pll, uint32_t offset, uint32_t val,
                       uint32_t alias) {
    switch (offset) {
        case PLL_CS_OFFSET:
            pll->cs = apply_alias_write(pll->cs, val, alias);
            break;
        case PLL_PWR_OFFSET:
            pll->pwr = apply_alias_write(pll->pwr, val, alias);
            break;
        case PLL_FBDIV_INT_OFFSET:
            pll->fbdiv = apply_alias_write(pll->fbdiv, val, alias);
            break;
        case PLL_PRIM_OFFSET:
            pll->prim = apply_alias_write(pll->prim, val, alias);
            break;
        default:
            break;
    }
}

/* ========================================================================
 * Watchdog
 * ======================================================================== */

uint32_t watchdog_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* CTRL */
            /* RP2350 CTRL.TIME is the running count; RP2040 reports the
             * last LOAD value (see watchdog_advance). */
            return membus_rp2350_mode ?
                ((clocks_state.wdog_ctrl & ~0xffffffu) | clocks_state.wdog_remaining) :
                (clocks_state.wdog_ctrl | clocks_state.wdog_load);
        case 0x04: /* LOAD - write-only */
            return 0;
        case 0x08: /* REASON */
            return clocks_state.wdog_reason;
        case 0x2C: /* TICK */
            /* Return stored value with RUNNING bit set if ENABLE is set */
            if (clocks_state.wdog_tick & WATCHDOG_TICK_ENABLE) {
                return clocks_state.wdog_tick | WATCHDOG_TICK_RUNNING;
            }
            return clocks_state.wdog_tick;
        default:
            /* Scratch registers at offset 0x0C - 0x28 */
            if (offset >= 0x0C && offset <= 0x28 && (offset & 0x3) == 0) {
                uint32_t idx = (offset - 0x0C) / 4;
                if (idx < WATCHDOG_NUM_SCRATCH)
                    return clocks_state.wdog_scratch[idx];
            }
            return 0;
    }
}

void watchdog_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;
    switch (offset) {
        case 0x00: /* CTRL */ {
            uint32_t new_ctrl = apply_alias_write(
                clocks_state.wdog_ctrl, val, alias);
            clocks_state.wdog_ctrl = membus_rp2350_mode ? new_ctrl : (new_ctrl & 0x47000000u);
            /* Bit 31 = TRIGGER: request system reboot */
            if (new_ctrl & (1u << 31)) {
                clocks_state.wdog_reason = 2;
                watchdog_reboot_pending = 1;
            }
            break;
        }
        case 0x04: /* LOAD */
            clocks_state.wdog_load = val & 0xffffffu;
            clocks_state.wdog_remaining = clocks_state.wdog_load;
            break;
        case 0x2C: /* TICK */
            clocks_state.wdog_tick = apply_alias_write(
                clocks_state.wdog_tick, val, alias);
            break;
        default:
            /* Scratch registers */
            if (offset >= 0x0C && offset <= 0x28 && (offset & 0x3) == 0) {
                uint32_t idx = (offset - 0x0C) / 4;
                if (idx < WATCHDOG_NUM_SCRATCH) {
                    clocks_state.wdog_scratch[idx] = apply_alias_write(
                        clocks_state.wdog_scratch[idx], val, alias);
                }
            }
            break;
    }
}

void watchdog_reboot_in(uint32_t us) {
    if (!us) {
        clocks_state.wdog_reason = 2;
        watchdog_reboot_pending = 1;
        return;
    }
    rp2350_periph_state_t *p = (rp2350_periph_state_t *)membus_rp2350_periph;
    if (membus_rp2350_mode && p) {
        p->ticks.ctrl[RP2350_TICK_WATCHDOG] = 1;
        if (!p->ticks.cycles[RP2350_TICK_WATCHDOG]) p->ticks.cycles[RP2350_TICK_WATCHDOG] = 12;
    }
    clocks_state.wdog_load = clocks_state.wdog_remaining = us < 0xFFFFFFu ? us : 0xFFFFFFu;
    clocks_state.wdog_ctrl |= 1u << 30;
}

uint64_t clocks_ref_ticks(unsigned gen, uint64_t *phase, uint64_t sys_cycles,
                          uint32_t sys_mhz) {
    uint32_t divider;
    if (membus_rp2350_mode) {
        rp2350_periph_state_t *p = (rp2350_periph_state_t *)membus_rp2350_periph;
        if (!p || gen >= RP2350_TICKS_NUM_GENERATORS || !(p->ticks.ctrl[gen] & 1u))
            return 0;
        divider = p->ticks.cycles[gen] & 0x1ffu;
    } else {
        if (!(clocks_state.wdog_tick & WATCHDOG_TICK_ENABLE)) return 0;
        divider = clocks_state.wdog_tick & 0x1ffu;
    }
    if (!divider || !sys_mhz) return 0;
    uint64_t period = (uint64_t)divider * sys_mhz;
    *phase += sys_cycles * 12u;
    uint64_t ticks = *phase / period;
    *phase %= period;
    return ticks;
}

/* Product watchdog, nominal 12 MHz clk_ref. RP2040: the watchdog's own tick
 * generator, and the count drops by two per tick (RP2040-E1, which the SDK
 * compensates by loading twice the time); CTRL.TIME reports the last LOAD
 * value, not the internally decreasing count. RP2350: the TICKS block's
 * WATCHDOG generator, one count per tick (datasheet 12.9.2), CTRL.TIME is
 * the count. Debug pause and arbitrary clock-tree changes are outside this
 * model. */
void watchdog_advance(uint64_t sys_cycles, uint32_t sys_mhz) {
    if (watchdog_reboot_pending || !(clocks_state.wdog_ctrl & (1u << 30)) ||
        (power_stopped & POWER_WATCHDOG))
        return;
    uint64_t ticks = clocks_ref_ticks(RP2350_TICK_WATCHDOG, &clocks_state.wdog_ref_phase,
                                      sys_cycles, sys_mhz);
    if (!ticks) return;
    uint64_t counts = membus_rp2350_mode ? ticks : ticks * 2u;
    if (counts >= clocks_state.wdog_remaining) {
        clocks_state.wdog_remaining = 0;
        clocks_state.wdog_reason = 1;
        watchdog_reboot_pending = 1;
    } else clocks_state.wdog_remaining -= (uint32_t)counts;
}

/* ========================================================================
 * PSM (Power State Machine)
 * ======================================================================== */

uint32_t psm_read(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    uint32_t mask = psm_all_mask();

    switch (offset) {
        case PSM_FRCE_ON_OFFSET:
            return clocks_state.psm_frce_on;
        case PSM_FRCE_OFF_OFFSET:
            return clocks_state.psm_frce_off;
        case PSM_WDSEL_OFFSET:
            return clocks_state.psm_wdsel;
        case PSM_DONE_OFFSET:
            return (~clocks_state.psm_frce_off) & mask;
        default:
            return 0;
    }
}

void psm_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = addr & 0xFFF;
    uint32_t mask = psm_all_mask();
    uint32_t proc1_mask = psm_proc1_mask();
    uint32_t prev_proc1 = clocks_state.psm_frce_off & proc1_mask;

    switch (offset) {
        case PSM_FRCE_ON_OFFSET:
            clocks_state.psm_frce_on = apply_alias_write(
                clocks_state.psm_frce_on, val, alias) & mask;
            break;
        case PSM_FRCE_OFF_OFFSET:
            clocks_state.psm_frce_off = apply_alias_write(
                clocks_state.psm_frce_off, val, alias) & mask;
            if ((clocks_state.psm_frce_off & proc1_mask) != prev_proc1) {
                sio_set_core1_reset((clocks_state.psm_frce_off & proc1_mask) != 0);
            }
            break;
        case PSM_WDSEL_OFFSET:
            clocks_state.psm_wdsel = apply_alias_write(
                clocks_state.psm_wdsel, val, alias) & mask;
            break;
        default:
            break;
    }
}

/* ========================================================================
 * ROSC (Ring Oscillator) - 0x40060000
 * ======================================================================== */

/* The RP2350 has RANDOM, the seed of the drive strength randomiser, at 0x0C:
 * DORMANT and all registers after it sit one word higher than on RP2040
 * (RP2350 datasheet 8.3.7, RP2040 2.17.8). */
#define ROSC_REG_RANDOM 0x100u /* no such register on RP2040 */

static uint32_t rosc_register(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;
    if (!membus_rp2350_mode || offset < 0x0C) return offset;
    return offset == 0x0C ? ROSC_REG_RANDOM : offset - 4;
}

static uint32_t rosc_read(uint32_t addr) {
    uint32_t offset = rosc_register(addr);
    switch (offset) {
    case ROSC_REG_RANDOM: return clocks_state.rosc_random;
    case 0x00: return clocks_state.rosc_ctrl;
    case 0x04: return clocks_state.rosc_freqa;
    case 0x08: return clocks_state.rosc_freqb;
    case 0x0C: return clocks_state.rosc_dormant;
    case 0x10: return clocks_state.rosc_div;
    case 0x14: return clocks_state.rosc_phase;
    case 0x18: {
        /* STATUS: STABLE 31, BADWRITE 24, DIV_RUNNING 16, ENABLED 12 */
        return (power_osc_is_stable(OSC_ROSC) ? 1u << 31 | 1u << 16 : 0u) |
               (power_osc_is_on(OSC_ROSC) ? 1u << 12 : 0u);
    }
    case 0x1C: {
        /* RANDOMBIT: pseudo-random via LFSR */
        uint32_t s = clocks_state.rosc_random_state;
        if (s == 0) s = 0xDEADBEEF;
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        clocks_state.rosc_random_state = s;
        return s & 1;
    }
    case 0x20: return clocks_state.rosc_count;
    default: return 0;
    }
}

static void rosc_write(uint32_t addr, uint32_t val, uint32_t alias) {
    uint32_t offset = rosc_register(addr);
    switch (offset) {
    case ROSC_REG_RANDOM:
        clocks_state.rosc_random = apply_alias_write(clocks_state.rosc_random, val, alias);
        break;
    case 0x00:
        clocks_state.rosc_ctrl = apply_alias_write(clocks_state.rosc_ctrl, val, alias);
        power_osc_enable(OSC_ROSC, clocks_state.rosc_ctrl);
        break;
    case 0x04:
        clocks_state.rosc_freqa = apply_alias_write(clocks_state.rosc_freqa, val, alias);
        break;
    case 0x08:
        clocks_state.rosc_freqb = apply_alias_write(clocks_state.rosc_freqb, val, alias);
        break;
    case 0x0C:
        osc_dormant_write(OSC_ROSC, &clocks_state.rosc_dormant, val, alias);
        break;
    case 0x10:
        clocks_state.rosc_div = apply_alias_write(clocks_state.rosc_div, val, alias);
        break;
    case 0x14:
        clocks_state.rosc_phase = apply_alias_write(clocks_state.rosc_phase, val, alias);
        break;
    case 0x20:
        clocks_state.rosc_count = apply_alias_write(clocks_state.rosc_count, val, alias);
        break;
    default:
        break;
    }
}

/* ========================================================================
 * Top-level dispatch (called from membus.c)
 * ======================================================================== */

uint32_t clocks_read32(uint32_t addr) {
    /* Reads always return the canonical register value regardless of alias */
    uint32_t base_aligned = addr & ~0x3FFF;
    uint32_t reg_offset = addr & 0xFFF;
    (void)reg_offset; /* Used implicitly by sub-readers via addr masking */

    /* Map to canonical address for reading */
    uint32_t canonical = base_aligned | (addr & 0xFFF);

    /* RP2350 bases first when in RP2350 mode: 0x40010000 is PSM on RP2040
     * but CLOCKS on RP2350, and 0x40058000 is WATCHDOG on RP2040 but
     * PLL_USB on RP2350. Checking RP2040 first would misroute both. */
    if (membus_rp2350_mode) {
        if (base_aligned == RP2350_RESETS_BASE)
            return resets_read(canonical);
        if (base_aligned == RP2350_CLOCKS_BASE)
            return clocks_domain_read(canonical);
        if (base_aligned == RP2350_XOSC_BASE)
            return xosc_read(canonical);
        if (base_aligned == RP2350_PLL_SYS_BASE)
            return pll_read(&clocks_state.pll_sys, canonical & 0xFFF);
        if (base_aligned == RP2350_PLL_USB_BASE)
            return pll_read(&clocks_state.pll_usb, canonical & 0xFFF);
        if (base_aligned == RP2350_WATCHDOG_BASE)
            return watchdog_read(canonical);
        if (base_aligned == RP2350_PSM_BASE)
            return psm_read(canonical);
        if (base_aligned == RP2350_ROSC_BASE)
            return rosc_read(canonical);
    }

    /* RP2040 bases (and shared bases) */
    if (base_aligned == RESETS_BASE)
        return resets_read(canonical);
    if (base_aligned == CLOCKS_BASE)
        return clocks_domain_read(canonical);
    if (base_aligned == XOSC_BASE)
        return xosc_read(canonical);
    if (base_aligned == PLL_SYS_BASE)
        return pll_read(&clocks_state.pll_sys, canonical & 0xFFF);
    if (base_aligned == PLL_USB_BASE)
        return pll_read(&clocks_state.pll_usb, canonical & 0xFFF);
    if (base_aligned == WATCHDOG_BASE)
        return watchdog_read(canonical);
    if (base_aligned == PSM_BASE)
        return psm_read(canonical);
    if (base_aligned == ROSC_BASE)
        return rosc_read(canonical);

    return 0;
}

static void clocks_write(uint32_t addr, uint32_t val) {
    uint32_t base_aligned = addr & ~0x3FFF;
    uint32_t alias = (addr >> 12) & 0x3;
    uint32_t canonical = base_aligned | (addr & 0xFFF);

    /* RP2350 bases first when in RP2350 mode (see read path: 0x40010000
     * and 0x40058000 collide with RP2040 PSM/WATCHDOG). */
    if (membus_rp2350_mode && base_aligned == RP2350_RESETS_BASE)
        resets_write(canonical, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_CLOCKS_BASE)
        clocks_domain_write(canonical, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_XOSC_BASE)
        xosc_write(canonical, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_PLL_SYS_BASE)
        pll_write(&clocks_state.pll_sys, canonical & 0xFFF, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_PLL_USB_BASE)
        pll_write(&clocks_state.pll_usb, canonical & 0xFFF, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_WATCHDOG_BASE)
        watchdog_write(canonical, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_PSM_BASE)
        psm_write(canonical, val, alias);
    else if (membus_rp2350_mode && base_aligned == RP2350_ROSC_BASE)
        rosc_write(canonical, val, alias);
    /* RP2040 bases (and shared bases) */
    else if (base_aligned == RESETS_BASE)
        resets_write(canonical, val, alias);
    else if (base_aligned == CLOCKS_BASE)
        clocks_domain_write(canonical, val, alias);
    else if (base_aligned == XOSC_BASE)
        xosc_write(canonical, val, alias);
    else if (base_aligned == PLL_SYS_BASE)
        pll_write(&clocks_state.pll_sys, canonical & 0xFFF, val, alias);
    else if (base_aligned == PLL_USB_BASE)
        pll_write(&clocks_state.pll_usb, canonical & 0xFFF, val, alias);
    else if (base_aligned == WATCHDOG_BASE)
        watchdog_write(canonical, val, alias);
    else if (base_aligned == PSM_BASE)
        psm_write(canonical, val, alias);
    else if (base_aligned == ROSC_BASE)
        rosc_write(canonical, val, alias);
}

void clocks_write32(uint32_t addr, uint32_t val) {
    power_settle();
    clocks_write(addr, val);
    power_update();
}
