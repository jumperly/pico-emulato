#include <stdio.h>
#include <string.h>
#include "adc.h"
#include "emulator.h"
#include "nvic.h"
#include "power.h"

/* Global ADC state */
adc_state_t adc_state;
static int timed, converting;
static uint32_t remaining;
static uint64_t phase;
#define CONVERSION_TICKS (96u * 256u)

static void adc_cancel(void) {
    converting = 0;
    remaining = 0;
    phase = 0;
}

void adc_set_timed(int enabled) {
    timed = enabled;
    adc_cancel();
}

static unsigned fifo_threshold(void) {
    return (adc_state.fcs & ADC_FCS_THRESH_MASK) >> ADC_FCS_THRESH_SHIFT;
}

int adc_dreq(void) {
    return timed && (adc_state.fcs & (ADC_FCS_EN | ADC_FCS_DREQ_EN)) ==
        (ADC_FCS_EN | ADC_FCS_DREQ_EN) && adc_state.fifo_count >= fifo_threshold();
}

int adc_irq_line(void) {
    if (!timed) return 0;
    adc_state.intr = adc_state.fifo_count >= fifo_threshold();
    return ((adc_state.intr & adc_state.inte) | adc_state.intf) != 0;
}

void adc_refresh_irq(void) {
    if (adc_irq_line()) nvic_signal_rp2350_irq(IRQ_ADC_IRQ_FIFO);
}

static void adc_begin(void) {
    converting = 1;
    remaining = CONVERSION_TICKS;
}

uint64_t adc_quiet_cycles(uint32_t sys_mhz) {
    if (!timed || !remaining || !sys_mhz || (power_stopped & POWER_ADC)) return UINT64_MAX;
    uint64_t due = (uint64_t)remaining * sys_mhz;
    return due > phase ? (due - phase - 1u) / (48u * 256u) : 0;
}

void adc_rest(uint64_t cycles) {
    if (timed && remaining && !(power_stopped & POWER_ADC)) phase += cycles * 48u * 256u;
}

/* Keep the fractional divider in integer 1/256 ADC-clock ticks.
 * The first conversion takes 96 ADC clocks, subsequent starts are
 * separated by max(96, 1 + DIV.INT + DIV.FRAC/256). */
void adc_tick(uint32_t sys_mhz) {
    if (!timed || !remaining || !sys_mhz || (power_stopped & POWER_ADC)) return;
    phase += 48u * 256u;
    while (remaining && phase >= (uint64_t)remaining * sys_mhz) {
        phase -= (uint64_t)remaining * sys_mhz;
        if (converting) {
            adc_do_conversion();
            converting = 0;
            if (!(adc_state.cs & ADC_CS_START_MANY)) {
                adc_cancel();
                break;
            }
            uint32_t period = (adc_state.div & 0xffffffu) + 256u;
            remaining = period > CONVERSION_TICKS ? period - CONVERSION_TICKS : 0;
            if (!remaining) adc_begin();
        } else if (adc_state.cs & ADC_CS_START_MANY) {
            adc_begin();
        } else {
            adc_cancel();
        }
    }
}

/* Initialize ADC */
void adc_init(void) {
    adc_reset();
}

/* The board feeds the converter through a resistor: the host has to know at once
 * what the program switches on and how often it samples. */
static void adc_tell_host(uint32_t cs, uint32_t div) {
#ifdef __EMSCRIPTEN__
    extern void picoemu_bridge_pwm_changed(void);
    if (((cs ^ adc_state.cs) & (ADC_CS_EN | ADC_CS_TS_EN | ADC_CS_START_MANY)) ||
        ((adc_state.cs & ADC_CS_START_MANY) && div != adc_state.div))
        picoemu_bridge_pwm_changed();
#else
    (void)cs;
    (void)div;
#endif
}

/* Reset ADC to power-on defaults */
void adc_reset(void) {
    uint32_t cs = adc_state.cs, div = adc_state.div;
    memset(&adc_state, 0, sizeof(adc_state_t));
    adc_cancel();
    adc_tell_host(cs, div);

    /* Default channel values: 0 for GPIO channels */
    for (int i = 0; i < ADC_NUM_CHANNELS; i++) {
        adc_state.channel_values[i] = 0;
    }

    /*
     * Temperature sensor default: ~27C
     * RP2040 formula: T = 27 - (ADC_voltage - 0.706) / 0.001721
     * At 27C: voltage = 0.706V, ADC value = 0.706 / 3.3 * 4095 = ~876
     * Use 0x036C (876 decimal). Mirrored on both temp mux inputs
     * (4 = RP2040/A, 8 = RP2350B) so the sensor reads regardless of
     * which AINSEL the guest selects.
     */
    adc_state.channel_values[ADC_TEMP_CHANNEL] = 0x036C;
    adc_state.channel_values[ADC_TEMP_CHANNEL_RP2350B] = 0x036C;

    /* FIFO depth follows the chip: 4 on RP2040, 8 on RP2350. */
    adc_state.fifo_depth = membus_rp2350_mode ? ADC_FIFO_DEPTH
                                              : ADC_FIFO_DEPTH_RP2040;
}

/* Set a channel's analog value externally */
void adc_set_channel_value(uint8_t channel, uint16_t value) {
    if (channel < ADC_NUM_CHANNELS) {
        adc_state.channel_values[channel] = value & 0x0FFF; /* 12-bit */
    }
}

/* JS tap: per-channel voltage inject for analogRead cells. */
void picoemu_adc_set(int channel, int raw12) {
    if (channel < 0 || channel >= ADC_NUM_CHANNELS) return;
    if (raw12 < 0) raw12 = 0;
    if (raw12 > 0xFFF) raw12 = 0xFFF;
    adc_state.channel_values[(uint8_t)channel] = (uint16_t)raw12;
}

int picoemu_adc_get(int channel) {
    if (channel < 0 || channel >= ADC_NUM_CHANNELS) return -1;
    return (int)adc_state.channel_values[(uint8_t)channel];
}

/* ========================================================================
 * FIFO helpers
 * ======================================================================== */

static int adc_fifo_push(uint16_t val) {
    uint8_t depth = adc_state.fifo_depth ? adc_state.fifo_depth
                                          : ADC_FIFO_DEPTH_RP2040;
    if (adc_state.fifo_count >= depth) {
        adc_state.fifo_over = 1;
        return 0;  /* Full — sample dropped */
    }
    adc_state.fifo[adc_state.fifo_wr] = val;
    adc_state.fifo_wr = (adc_state.fifo_wr + 1) % ADC_FIFO_DEPTH;
    adc_state.fifo_count++;
    return 1;
}

static uint16_t adc_fifo_pop(void) {
    if (adc_state.fifo_count == 0) {
        adc_state.fifo_under = 1;
        return 0;
    }
    uint16_t val = adc_state.fifo[adc_state.fifo_rd];
    adc_state.fifo_rd = (adc_state.fifo_rd + 1) % ADC_FIFO_DEPTH;
    adc_state.fifo_count--;
    adc_refresh_irq();
    return val;
}

/* ========================================================================
 * Conversion engine
 * ======================================================================== */

/* Advance AINSEL to next channel in round-robin mask */
static void adc_rrobin_advance(void) {
    uint32_t rrobin = (adc_state.cs & ADC_CS_RROBIN_MASK) >> ADC_CS_RROBIN_SHIFT;
    if (rrobin == 0) return;  /* No round-robin */

    uint32_t ainsel = (adc_state.cs & ADC_CS_AINSEL_MASK) >> ADC_CS_AINSEL_SHIFT;

    /* Find next enabled channel after current */
    for (int i = 1; i <= ADC_NUM_CHANNELS; i++) {
        uint32_t next = (ainsel + i) % ADC_NUM_CHANNELS;
        if (rrobin & (1u << next)) {
            adc_state.cs = (adc_state.cs & ~ADC_CS_AINSEL_MASK) |
                           (next << ADC_CS_AINSEL_SHIFT);
            return;
        }
    }
}

/* Perform one ADC conversion */
void adc_do_conversion(void) {
    uint32_t ainsel = (adc_state.cs & ADC_CS_AINSEL_MASK) >> ADC_CS_AINSEL_SHIFT;
    uint16_t result = 0;

    if (ainsel < (timed ? ADC_NUM_CHANNELS_RP2040 : ADC_NUM_CHANNELS)) {
        result = adc_state.channel_values[ainsel] & 0x0FFF;
    }
    /* TS_EN feeds the diode of the temperature sensor: without it no voltage. */
    if (timed && ainsel == ADC_TEMP_CHANNEL && !(adc_state.cs & ADC_CS_TS_EN)) result = 0;
    adc_state.result = result;

    /* Push to FIFO if enabled */
    if (adc_state.fcs & ADC_FCS_EN) {
        uint16_t fifo_val = result;
        if (adc_state.fcs & ADC_FCS_SHIFT) {
            fifo_val = (result >> 4) & 0xFF;  /* Right-shift to 8 bits */
        }
        adc_fifo_push(fifo_val);
    }

    /* Update FIFO interrupt: FIFO level >= threshold.
     * Threshold lives at bits 27:24 on RP2350, 24-compatible values
     * written at 24 still work (kept in fcs verbatim and reported). */
    uint32_t thresh = (adc_state.fcs & ADC_FCS_THRESH_MASK) >> ADC_FCS_THRESH_SHIFT;
    if (thresh == 0)
        thresh = (adc_state.fcs & ADC_FCS_THRESH_MASK_RP2350) >> ADC_FCS_THRESH_SHIFT_RP2350;
    if (timed) {
        adc_refresh_irq();
    } else if (adc_state.fifo_count >= thresh && thresh > 0) {
        adc_state.intr |= 1;  /* FIFO interrupt */
        if (adc_state.inte & 1)
            nvic_signal_rp2350_irq(IRQ_ADC_IRQ_FIFO);
    }

    /* Advance round-robin */
    adc_rrobin_advance();
}

/* ========================================================================
 * Register read
 * ======================================================================== */

uint32_t adc_read32(uint32_t addr) {
    uint32_t offset = addr & 0xFFF;

    switch (offset) {
        case 0x00: /* CS */
            if (timed) return adc_state.cs |
                (((adc_state.cs & ADC_CS_EN) && !converting) ? ADC_CS_READY : 0);
            /* Always report READY when not actively converting */
            return (adc_state.cs & ~ADC_CS_READY) | ADC_CS_READY;

        case 0x04: { /* RESULT */
            if (timed) return adc_state.result;
            uint32_t ainsel = (adc_state.cs & ADC_CS_AINSEL_MASK)
                               >> ADC_CS_AINSEL_SHIFT;
            if (ainsel < ADC_NUM_CHANNELS) {
                return adc_state.channel_values[ainsel];
            }
            return 0;
        }

        case 0x08: { /* FCS — build from writable bits + computed status */
            uint32_t fcs = adc_state.fcs & (ADC_FCS_EN | ADC_FCS_SHIFT |
                                             ADC_FCS_ERR | ADC_FCS_DREQ_EN |
                                             ADC_FCS_THRESH_MASK |
                                             ADC_FCS_THRESH_MASK_RP2350);
            /* Read-only status bits */
            uint8_t depth = adc_state.fifo_depth ? adc_state.fifo_depth
                                                 : ADC_FIFO_DEPTH_RP2040;
            if (adc_state.fifo_count == 0) fcs |= ADC_FCS_EMPTY;
            if (adc_state.fifo_count >= depth) fcs |= ADC_FCS_FULL;
            if (adc_state.fifo_under) fcs |= ADC_FCS_UNDER;
            if (adc_state.fifo_over) fcs |= ADC_FCS_OVER;
            fcs |= ((uint32_t)adc_state.fifo_count << ADC_FCS_LEVEL_SHIFT) &
                   ADC_FCS_LEVEL_MASK;
            return fcs;
        }

        case 0x0C: { /* FIFO — pop from FIFO */
            if (adc_state.fifo_count > 0) {
                return adc_fifo_pop();
            }
            /* Empty FIFO: set underflow, return 0 */
            adc_state.fifo_under = 1;
            return 0;
        }

        case 0x10: /* DIV */
            return adc_state.div;

        case 0x14: /* INTR */
            return adc_state.intr;

        case 0x18: /* INTE */
            return adc_state.inte;

        case 0x1C: /* INTF */
            return timed ? adc_state.intf : 0;

        case 0x20: /* INTS */
            return (adc_state.intr & adc_state.inte) | (timed ? adc_state.intf : 0);

        default:
            return 0;
    }
}

/* ========================================================================
 * Register write
 * ======================================================================== */

void adc_write32(uint32_t addr, uint32_t val) {
    /* Decode atomic alias */
    uint32_t offset_full = addr - (addr & ~0x3FFF);
    uint32_t alias = (offset_full >> 12) & 0x3;
    uint32_t offset = addr & 0xFFF;
    uint32_t cs = adc_state.cs, div = adc_state.div;

    switch (offset) {
        case 0x00: { /* CS */
            uint32_t new_cs;
            switch (alias) {
                case 0: new_cs = val; break;
                case 1: new_cs = adc_state.cs ^ val; break;
                case 2: new_cs = adc_state.cs | val; break;
                case 3: new_cs = adc_state.cs & ~val; break;
                default: new_cs = val; break;
            }
            adc_state.cs = new_cs & (ADC_CS_EN | ADC_CS_TS_EN |
                                     ADC_CS_START_ONCE | ADC_CS_START_MANY |
                                     ADC_CS_AINSEL_MASK | ADC_CS_RROBIN_MASK);
            if (timed) {
                adc_state.cs &= ~( (8u << ADC_CS_AINSEL_SHIFT) | (0x1e0u << ADC_CS_RROBIN_SHIFT));
                if (!(adc_state.cs & ADC_CS_EN)) adc_cancel();
                else if (!remaining && (adc_state.cs & (ADC_CS_START_MANY | ADC_CS_START_ONCE))) adc_begin();
                else if (!converting && !(adc_state.cs & ADC_CS_START_MANY)) {
                    adc_cancel();
                    if (adc_state.cs & ADC_CS_START_ONCE) adc_begin();
                }
                adc_state.cs &= ~ADC_CS_START_ONCE;
            } else if (adc_state.cs & ADC_CS_START_ONCE) {
                adc_do_conversion();
                adc_state.cs &= ~ADC_CS_START_ONCE;
            }
            break;
        }

        case 0x08: { /* FCS */
            uint32_t new_fcs;
            switch (alias) {
                case 0: new_fcs = val; break;
                case 1: new_fcs = adc_state.fcs ^ val; break;
                case 2: new_fcs = adc_state.fcs | val; break;
                case 3: new_fcs = adc_state.fcs & ~val; break;
                default: new_fcs = val; break;
            }
            /* Writable config bits (both THRESH positions kept verbatim;
             * reads report exactly what was written). */
            adc_state.fcs = new_fcs & (ADC_FCS_EN | ADC_FCS_SHIFT |
                                       ADC_FCS_ERR | ADC_FCS_DREQ_EN |
                                       ADC_FCS_THRESH_MASK |
                                       ADC_FCS_THRESH_MASK_RP2350);
            /* UNDER and OVER are W1C */
            if (val & ADC_FCS_UNDER) adc_state.fifo_under = 0;
            if (val & ADC_FCS_OVER) adc_state.fifo_over = 0;
            if (timed) adc_state.fcs &= 0x0f00000fu;
            break;
        }

        case 0x10: /* DIV */
            switch (alias) {
                case 0: adc_state.div = val; break;
                case 1: adc_state.div ^= val; break;
                case 2: adc_state.div |= val; break;
                case 3: adc_state.div &= ~val; break;
            }
            if (timed) adc_state.div &= 0xffffffu;
            break;

        case 0x18: /* INTE */
            switch (alias) {
                case 0: adc_state.inte = val; break;
                case 1: adc_state.inte ^= val; break;
                case 2: adc_state.inte |= val; break;
                case 3: adc_state.inte &= ~val; break;
            }
            break;

        case 0x1C: /* INTF */
            if (timed) {
                switch (alias) {
                    case 0: adc_state.intf = val & 1u; break;
                    case 1: adc_state.intf ^= val & 1u; break;
                    case 2: adc_state.intf |= val & 1u; break;
                    case 3: adc_state.intf &= ~(val & 1u); break;
                }
            }
            break;

        default:
            break;
    }
    adc_tell_host(cs, div);
    adc_refresh_irq();
}
