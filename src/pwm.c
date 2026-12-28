#include <string.h>
#include "pwm.h"
#include "nvic.h"
#include "dma.h"
#include "gpio.h"
#include "emulator.h"
#include "power.h"
#include "rp2350_rv/rp2350_memmap.h"

pwm_state_t pwm_state;
static uint32_t pwm_div_acc[PWM_NUM_SLICES];
static uint8_t pwm_down[PWM_NUM_SLICES];
/* CSR.DIVMODE: what the counter counts */
enum { DIV_FREE, DIV_LEVEL, DIV_RISE, DIV_FALL };
static uint8_t pwm_b_level[PWM_NUM_SLICES];
static uint32_t pwm_b_edges[PWM_NUM_SLICES]; /* edges since the last tick */

static void pwm_signal_irq(void);
static uint8_t pwm_read_b(int slice);

static void pwm_changed(void) {
#ifdef __EMSCRIPTEN__
    extern void picoemu_bridge_pwm_changed(void);
    picoemu_bridge_pwm_changed();
#endif
}

/* Slice count follows the chip: 8 on RP2040 (globals at 0xA0 block),
 * 12 on RP2350 (globals at 0xF0 block). The two layouts overlap at
 * 0xA0-0xEF (slices 8-11 vs legacy globals), so the active layout is
 * selected by membus_rp2350_mode — matching silicon. */
static inline int pwm_nslices(void) {
    return membus_rp2350_mode ? PWM_NUM_SLICES : PWM_NUM_SLICES_RP2040;
}

void pwm_init(void) {
    memset(&pwm_state, 0, sizeof(pwm_state));
    memset(pwm_div_acc, 0, sizeof(pwm_div_acc));
    memset(pwm_down, 0, sizeof(pwm_down));
    memset(pwm_b_level, 0, sizeof(pwm_b_level));
    memset(pwm_b_edges, 0, sizeof(pwm_b_edges));
    /* Default TOP = 0xFFFF for all slices */
    for (int i = 0; i < PWM_NUM_SLICES; i++) {
        pwm_state.slice[i].top = 0xFFFF;
        pwm_state.slice[i].div = 0x10;  /* Divider = 1.0 (integer 1, frac 0) */
    }
}

/* Sync every slice CSR_EN from the global EN mask (alias write). */
static void pwm_sync_csr_from_en(void) {
    int n = pwm_nslices();
    for (int i = 0; i < n; i++) {
        if (pwm_state.en & (1u << (uint32_t)i))
            pwm_state.slice[i].csr |= PWM_CSR_EN;
        else
            pwm_state.slice[i].csr &= ~PWM_CSR_EN;
    }
}

int pwm_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000;
    if (base >= PWM_BASE && base < PWM_BASE + PWM_BLOCK_SIZE)
        return 1;
    /* RP2350 moved PWM to 0x400A8000 (same layout + 4 slices + IRQ1 block).
     * Without this, RP2350-mode writes to 0x400A8xxx fall into the
     * unmapped hole (0x40050000 there is PLL_SYS). */
    if (membus_rp2350_mode && base >= RP2350_PWM_BASE &&
        base < RP2350_PWM_BASE + PWM_BLOCK_SIZE)
        return 1;
    return 0;
}

uint32_t pwm_read32(uint32_t offset) {
    /* Per-slice registers (0x14 per slice; 8 on RP2040, 12 on RP2350) */
    if (offset < (uint32_t)(pwm_nslices() * 0x14)) {
        int slice = offset / 0x14;
        int reg = offset % 0x14;
        pwm_slice_t *s = &pwm_state.slice[slice];

        switch (reg) {
        case PWM_CH_CSR: return s->csr;
        case PWM_CH_DIV: return s->div;
        case PWM_CH_CTR: return s->ctr;
        case PWM_CH_CC:  return s->cc;
        case PWM_CH_TOP: return s->top;
        default: return 0;
        }
    }

    /* RP2350 globals at 0xF0 block (always live: 0xF0 > any slice). */
    switch (offset) {
    case PWM_RP2350_EN:   return pwm_state.en;
    case PWM_RP2350_INTR: return pwm_state.intr;
    case PWM_RP2350_IRQ0_INTE: return pwm_state.inte;
    case PWM_RP2350_IRQ0_INTF: return pwm_state.intf;
    case PWM_RP2350_IRQ0_INTS: return (pwm_state.intr | pwm_state.intf) & pwm_state.inte;
    case PWM_RP2350_IRQ1_INTE: return pwm_state.inte1;
    case PWM_RP2350_IRQ1_INTF: return pwm_state.intf1;
    case PWM_RP2350_IRQ1_INTS: return (pwm_state.intr | pwm_state.intf1) & pwm_state.inte1;
    default: break;
    }

    /* Legacy RP2040 globals at 0xA0 block: only when the 0xA0-0xEF range
     * is not slices (RP2040 mode). Masks are 8-bit there. */
    if (!membus_rp2350_mode) {
        switch (offset) {
        case PWM_EN:   return pwm_state.en;
        case PWM_INTR: return pwm_state.intr;
        case PWM_INTE: return pwm_state.inte;
        case PWM_INTF: return pwm_state.intf;
        case PWM_INTS: return (pwm_state.intr | pwm_state.intf) & pwm_state.inte;
        default: return 0;
        }
    }
    return 0;
}

void pwm_write32(uint32_t offset, uint32_t val) {
    /* Per-slice registers */
    if (offset < (uint32_t)(pwm_nslices() * 0x14)) {
        int slice = offset / 0x14;
        int reg = offset % 0x14;
        pwm_slice_t *s = &pwm_state.slice[slice];

        switch (reg) {
        case PWM_CH_CSR:
            s->csr = val & 0xFF;
            pwm_b_edges[slice] = 0;
            pwm_b_level[slice] = pwm_read_b(slice);
            /* EN is one physical bit per slice, aliased by the global
             * EN register (datasheet): keep them in sync both ways. */
            if (s->csr & PWM_CSR_EN) pwm_state.en |= (1u << (uint32_t)slice);
            else pwm_state.en &= ~(1u << (uint32_t)slice);
            break;
        case PWM_CH_DIV: s->div = val & 0x0FFF; pwm_div_acc[slice] = 0; break;
        case PWM_CH_CTR: s->ctr = val & 0xFFFF; pwm_down[slice] = 0; break;
        case PWM_CH_CC:  s->cc  = val; break;
        case PWM_CH_TOP: s->top = val & 0xFFFF; break;
        default: break;
        }
        pwm_changed();
        return;
    }

    /* RP2350 globals (12-bit masks). */
    switch (offset) {
    case PWM_RP2350_EN:
        pwm_state.en = val & PWM_ALL_SLICES;
        pwm_sync_csr_from_en();
        break;
    case PWM_RP2350_INTR:
        /* Write-1-to-clear */
        pwm_state.intr &= ~(val & PWM_ALL_SLICES);
        break;
    case PWM_RP2350_IRQ0_INTE:
        pwm_state.inte = val & PWM_ALL_SLICES;
        break;
    case PWM_RP2350_IRQ0_INTF:
        pwm_state.intf = val & PWM_ALL_SLICES;
        break;
    case PWM_RP2350_IRQ1_INTE:
        pwm_state.inte1 = val & PWM_ALL_SLICES;
        break;
    case PWM_RP2350_IRQ1_INTF:
        pwm_state.intf1 = val & PWM_ALL_SLICES;
        break;
    default:
        break;
    }

    /* Legacy RP2040 globals (8-bit masks, RP2040 mode only). */
    if (!membus_rp2350_mode) {
        switch (offset) {
        case PWM_EN:
            pwm_state.en = val & 0xFF;
            pwm_sync_csr_from_en();
            break;
        case PWM_INTR:
            pwm_state.intr &= ~(val & 0xFF);
            break;
        case PWM_INTE:
            pwm_state.inte = val & 0xFF;
            break;
        case PWM_INTF:
            pwm_state.intf = val & 0xFF;
            break;
        default:
            break;
        }
    }

    pwm_signal_irq();
    pwm_changed();
}

/* PWM_IRQ_WRAP, and on RP2350 PWM_IRQ_WRAP_0 and PWM_IRQ_WRAP_1 */
int pwm_irq_line(int n) {
    return (n ? (pwm_state.intr | pwm_state.intf1) & pwm_state.inte1
              : (pwm_state.intr | pwm_state.intf) & pwm_state.inte) != 0;
}

static void pwm_signal_irq(void) {
    if (pwm_irq_line(0)) nvic_signal_rp2350_irq(IRQ_PWM_IRQ_WRAP);
    if (membus_rp2350_mode && pwm_irq_line(1)) nvic_signal_irq(RP2350_IRQ_PWM_IRQ_WRAP_1);
}

/* ========================================================================
 * The B pin as an input
 *
 * With DIVMODE 1-3 the divider counts system clocks while B is high, its
 * rising edges or its falling edges instead of all clocks (RP2040 datasheet
 * 4.5.2.5, RP2350 12.5.2.5). B of slice i is every pin 2i + 1 (modulo the
 * slices; on RP2350 the pins from 32 on belong to slices 8-11) with function
 * PWM; two pins of a slice are ORed.
 * ======================================================================== */

#define PWM_GPIO_FUNC 4u

static int pwm_mode(int slice) {
    return (int)(pwm_state.slice[slice].csr >> PWM_CSR_DIVMODE_SHIFT) & 3;
}

/* Slice whose B is `pin`, or -1 */
static int pwm_slice_of_b(unsigned pin) {
    if (!(pin & 1u) || pin >= (membus_rp2350_mode ? 48u : 30u)) return -1;
    if ((gpio_state.pins[pin].ctrl & 0x1Fu) != PWM_GPIO_FUNC) return -1;
    return pin < 32 ? (int)(pin >> 1) & 7 : 8 + ((int)(pin >> 1) & 3);
}

static uint8_t pwm_read_b(int slice) {
    for (unsigned pin = 1; pin < (membus_rp2350_mode ? 48u : 30u); pin += 2)
        if (pwm_slice_of_b(pin) == slice && gpio_input_level((uint8_t)pin)) return 1;
    return 0;
}

static void pwm_follow_b(int slice) {
    uint8_t level = pwm_read_b(slice);
    if (level == pwm_b_level[slice]) return;
    pwm_b_level[slice] = level;
    if ((pwm_state.slice[slice].csr & PWM_CSR_EN) &&
        pwm_mode(slice) == (level ? DIV_RISE : DIV_FALL))
        pwm_b_edges[slice]++;
}

void pwm_input_changed(uint8_t pin) {
    /* Without the clock nobody looks: the next count finds the level as it is then. */
    if (power_stopped & POWER_PWM) return;
    int slice = pwm_slice_of_b(pin);
    if (slice >= 0) pwm_follow_b(slice);
}

/* What the divider of a slice counts in `cycles` system clocks */
static uint64_t pwm_count(int slice, uint32_t cycles) {
    int mode = pwm_mode(slice);
    if (mode == DIV_FREE) return cycles;
    if (mode == DIV_LEVEL) return pwm_read_b(slice) ? cycles : 0;
    pwm_follow_b(slice);
    uint32_t edges = pwm_b_edges[slice];
    pwm_b_edges[slice] = 0;
    return edges;
}

/* An INT of 0 divides by 256 (RP2040 datasheet 4.5.2.1). */
static uint32_t pwm_divider(const pwm_slice_t *s) {
    uint32_t div = s->div & 0xFFFu;
    return div < 16 ? div + 256u * 16u : div;
}

uint32_t pwm_wrap_cycles(int slice) {
    if (slice < 0 || slice >= pwm_nslices()) return UINT32_MAX;
    const pwm_slice_t *s = &pwm_state.slice[slice];
    if (!(s->csr & PWM_CSR_EN) || pwm_mode(slice) != DIV_FREE) return UINT32_MAX;
    uint64_t left = (s->csr & PWM_CSR_PH_CORRECT) && s->top
        ? (pwm_down[slice] ? s->ctr : 2ull * s->top - s->ctr)
        : (s->ctr > s->top ? 0x10000ull : s->top + 1ull) - s->ctr;
    uint64_t sixteenths = left * pwm_divider(s) - pwm_div_acc[slice];
    uint64_t cycles = (sixteenths + 15u) / 16u;
    return cycles > UINT32_MAX ? UINT32_MAX : cycles ? (uint32_t)cycles : 1u;
}

uint32_t pwm_irq_cycles(void) {
    uint32_t left = UINT32_MAX;
    if (power_stopped & POWER_PWM) return left;
    uint32_t slices = (pwm_state.inte | (membus_rp2350_mode ? pwm_state.inte1 : 0u)) & ~pwm_state.intr;
    for (; slices; slices &= slices - 1) {
        uint32_t cycles = pwm_wrap_cycles(__builtin_ctz(slices));
        if (cycles < left) left = cycles;
    }
    return left;
}

/* Counter progression from shared system-clock cycles. Hardware
 * double-buffering of CC and TOP remains separate work. */
void pwm_tick(uint32_t cycles) {
    if (!cycles || !pwm_state.en || (power_stopped & POWER_PWM)) return;
    for (uint32_t on = pwm_state.en; on; on &= on - 1) {
        int i = __builtin_ctz(on);
        pwm_slice_t *s = &pwm_state.slice[i];
        uint32_t div = pwm_divider(s);
        uint64_t acc = (uint64_t)pwm_div_acc[i] + pwm_count(i, cycles) * 16;
        uint64_t ticks = acc / div;
        pwm_div_acc[i] = acc % div;
        if (!ticks) continue;
        uint64_t wraps;
        uint32_t top = s->top;
        if ((s->csr & PWM_CSR_PH_CORRECT) && top) {
            uint32_t period = top * 2;
            uint32_t ctr = s->ctr > top ? top : s->ctr;
            uint64_t phase = (pwm_down[i] ? period - ctr : ctr) + ticks;
            wraps = phase / period;
            phase %= period;
            pwm_down[i] = phase >= top;
            s->ctr = pwm_down[i] ? period - phase : phase;
        } else {
            /* A counter above TOP runs on to 0xFFFF first. */
            uint64_t next = (uint64_t)s->ctr + ticks, over = s->ctr > top ? 0x10000u : top + 1u;
            wraps = next < over ? 0 : 1 + (next - over) / (top + 1u);
            s->ctr = next < over ? next : (next - over) % (top + 1u);
        }
        if (!wraps) continue;
        pwm_state.intr |= 1u << i;
        dma_pwm_wraps((unsigned)i, wraps);
    }
    pwm_signal_irq();
}

/* JS tap: frequency/duty readback (see pwm.h). DIV is 8.4 fixed-point:
 * freq = sysclk / ((div_int + div_frac/16) * (TOP+1)). */
int picoemu_pwm_read(int slice, uint32_t *freq_hz, uint32_t *duty_a,
                     uint32_t *duty_b, int *enabled) {
    if (slice < 0 || slice >= PWM_NUM_SLICES) return -1;
    const pwm_slice_t *s = &pwm_state.slice[slice];
    uint32_t top = s->top;
    uint64_t sysclk = (uint64_t)timing_config.cycles_per_us * 1000000ull;
    uint64_t freq = (sysclk * 16ull) / ((uint64_t)pwm_divider(s) * (uint64_t)(top + 1u));
    uint32_t denom = top + 1u;
    uint32_t cca = s->cc & 0xFFFFu;
    uint32_t ccb = (s->cc >> 16) & 0xFFFFu;
    uint32_t da = denom ? (uint32_t)(((uint64_t)cca * 10000ull) / denom) : 0;
    uint32_t db = denom ? (uint32_t)(((uint64_t)ccb * 10000ull) / denom) : 0;
    if (da > 10000u) da = 10000u;
    if (db > 10000u) db = 10000u;
    /* Single physical enable bit per slice (CSR_EN aliased by the
     * global EN register): report the CSR bit. */
    int en = (s->csr & PWM_CSR_EN) ? 1 : 0;
    if (freq_hz) *freq_hz = (uint32_t)freq;
    if (duty_a) *duty_a = da;
    if (duty_b) *duty_b = db;
    if (enabled) *enabled = en;
    return 0;
}
