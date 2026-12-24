#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include "gpio.h"
#include "pwm.h"
#include "emulator.h"
#include "nvic.h"
#include "devtools.h"
#include "i2c.h"
#include "i2c_bitbang.h"
#include "pio.h"

#ifdef __EMSCRIPTEN__
/* A host-side ring captures every SIO/PIO output or output-enable edge in
 * emulated-cycle order. Input stimulus is deliberately not emitted. */
extern void picoemu_bridge_gpio_changed(uint32_t old_out, uint32_t old_oe,
                                         uint32_t new_out, uint32_t new_oe);
#define PICOEMU_BRIDGE_GPIO(old_out, old_oe) \
    picoemu_bridge_gpio_changed((old_out), (old_oe), \
                                gpio_state.gpio_out, gpio_state.gpio_oe)
#else
#define PICOEMU_BRIDGE_GPIO(old_out, old_oe) ((void)0)
#endif

/* pico-eth (W5500-EVB-Pico) GPIO hook. w5500.c is always linked into
 * every target (native, tests, WASM), so declare the real functions
 * directly — no weak fallback (which would shadow the board when the
 * linker prefers the weak def over the w5500.c strong one). Cost when
 * the board is off: one integer flag test in w5500_board_gpio_write. */
void w5500_board_gpio_write(uint32_t pin, uint32_t value);
int w5500_board_enabled(void);
void w6300_board_gpio_write(uint32_t pin, uint32_t value);
int w6300_board_enabled(void);

/* Helper: trace GPIO changes via VCD when gpio_out is modified */
static inline void gpio_trace_changes(uint32_t old_val, uint32_t new_val) {
    if (__builtin_expect(!gpio_trace_enabled, 1)) return;
    uint32_t changed = old_val ^ new_val;
    while (changed) {
        int pin = __builtin_ctz(changed);
        gpio_trace_record((uint8_t)pin, (new_val >> pin) & 1);
        changed &= changed - 1;
    }
}

/* GPIO state */
gpio_state_t gpio_state;

/* Pins the emulator itself drives as inputs (W5500 INTn GPIO21,
 * CYW43 HOST_WAKE GPIO24, ...): guest OE/OUT writes must never be
 * allowed to overwrite the driven level. Without this, any guest that
 * configures the line as an output (e.g. Arduino gpio_init + INPUT
 * + attachInterrupt still leaves OE set on some paths, or a stale
 * OUT=0 mirrored into IN by gpio_sync_in_to_out) clobbers the
 * emulator-driven level: effective-pins goes to OUT and the OFFER
 * IRQ never reaches the guest (ioLibrary DHCP stalls after
 * DISCOVER). Driven pins keep their emulator level in gpio_in and
 * read from it regardless of OE. */
static uint32_t gpio_driven_mask = 0;

/* Pads whose input buffer is on; the others read 0. PADS.IE switches it, and
 * an isolated pad of the RP2350 keeps the setting it had when its ISO bit was
 * set: the input signal itself is not isolated (RP2350 datasheet 9.7). */
#define PADS_IE   (1u << 6)
#define PADS_ISO  (1u << 8)
static uint64_t gpio_input_on;

static void gpio_pad_changed(uint32_t pin) {
    uint32_t pad = gpio_state.pads[pin];
    if (membus_rp2350_mode && (pad & PADS_ISO)) return;
    uint64_t bit = 1ull << pin;
    gpio_input_on = pad & PADS_IE ? gpio_input_on | bit : gpio_input_on & ~bit;
}

/* Each core's IO_IRQ_BANK0 line as of the last check (gpio_check_irq). */
static uint8_t gpio_bank0_line[2];

void gpio_mark_driven(uint8_t pin) {
    if (pin < NUM_GPIO_PINS) gpio_driven_mask |= (1u << (uint32_t)pin);
}

void gpio_unmark_driven(uint8_t pin) {
    if (pin < NUM_GPIO_PINS) gpio_driven_mask &= ~(1u << (uint32_t)pin);
}

/* Force an input-latch level with no edge/IRQ side effects: models a
 * slave device pulling an open-drain line (bit-bang I2C ACK/data bits).
 * Unlike gpio_set_input_pin (board lines: fires GPIO IRQs), this is
 * silent — the guest samples the level, it does not interrupt on it.
 * Board-driven lines (driven_mask) win over slaves. */
void gpio_inject_level(uint8_t pin, uint8_t value) {
    if (pin >= 32) return;
    uint32_t mask = 1u << (uint32_t)pin;
    if (gpio_driven_mask & mask) return;
    if (value) gpio_state.gpio_in |= mask;
    else gpio_state.gpio_in &= ~mask;
}

/* Sync the IN latch to the OUT latch for pins becoming outputs (mask).
 * Real silicon: IN reads the driven pad for output pins. Without this, a
 * pin left high in IN by an earlier input phase shadows the new OUT level
 * through the OE-gated effective rule and bit-banged CS never asserts.
 * No INTR/edge side effects: direction changes are not transitions.
 * NOTE: gpio_reset() memsets state to 0, but the IN pull for undriven
 * pins must read HIGH (pull-up): the reset default below sets IN=1 for
 * all pins, and the attach path re-syncs CS/RST to their driven levels.
 * The earlier default (IN=0) is what wedged CS low after the first
 * OUT_SET: OE_SET synced IN:=OUT(0) over the pulled-high attach state.
 * Driven input pins are excluded (see gpio_driven_mask). */
static void gpio_sync_in_to_out(uint32_t mask) {
    uint32_t m = mask & ~gpio_driven_mask;
    gpio_state.gpio_in = (gpio_state.gpio_in & ~m) | (gpio_state.gpio_out & m);
}

/* Initialize GPIO subsystem */
void gpio_init(void) {
    gpio_reset();
}

/* Reset GPIO to power-on defaults */
void gpio_reset(void) {
    memset(&gpio_state, 0, sizeof(gpio_state_t));
    gpio_driven_mask = 0;
    gpio_bank0_line[0] = gpio_bank0_line[1] = 0;

    /* No function until firmware selects one: FUNCSEL is 0x1F (RP2040
     * datasheet 2.19.6.1, RP2350 9.11.1). The pad has its pull-down, 4 mA and
     * the Schmitt trigger; its input is on in the RP2040 (0x56) except for
     * the ADC pins of version B2 (0x16), off and the pad isolated in the
     * RP2350 (0x116; 9.3 "Pads ... reset state"). */
    gpio_input_on = 0;
    for (uint32_t i = 0; i < NUM_GPIO_PINS; i++) {
        gpio_state.pins[i].ctrl = GPIO_FUNC_NULL;
        gpio_state.pads[i] = membus_rp2350_mode ? 0x116u : i >= 26 && i < 30 ? 0x16u : 0x56u;
        gpio_pad_changed(i);
    }

    /* All pins start as inputs (OE=0) with pull-ups: undriven IN
     * reads HIGH (0x3E-style QSPI default, pads PUE=1). IN=0 here is
     * what wedged bit-banged CS: the attach OE_SET synced IN:=OUT(0)
     * over the idle-high state and every later OUT_SET reasserted
     * against a stale-low IN latch. */
    gpio_state.gpio_oe = 0x00000000;
    gpio_state.gpio_out = 0x00000000;
    gpio_state.gpio_in = 0xFFFFFFFF;
    gpio_state.voltage_select = 0x00000001;  /* L5: default 3V3 bank voltage */
}

/* INTR per pin: [3] EDGE_HIGH, [2] EDGE_LOW (latched, write 1 to clear),
 * [1] LEVEL_HIGH, [0] LEVEL_LOW (read-only, the current input level).
 * RP2040 datasheet 2.19.6.1 INTR0-3 (Table 287), RP2350 datasheet
 * 9.11.1 INTR0-5 (Table 790); "the level interrupts are not latched"
 * (RP2040 2.19.3, RP2350 9.5). */
#define GPIO_INTR_EDGE_BITS  0xCCCCCCCCu
#define GPIO_INTR_LEVEL_BITS 0x33333333u

/* Bit j of the low byte of `b` to bit 4j: one bit per INTR nibble. */
static inline uint32_t gpio_nibble_spread(uint32_t b) {
    uint32_t x = b & 0xFFu;
    x = (x | (x << 12)) & 0x000F000Fu;
    x = (x | (x << 6)) & 0x03030303u;
    x = (x | (x << 3)) & 0x11111111u;
    return x;
}

/* The level bits follow the current pin levels; the latched edge bits
 * stay. Recomputed on every check, so neither an edge acknowledge nor a
 * path that changes a level without an edge leaves them stale. The
 * RP2040 has GPIO 0-29: the INTR3 fields of 30 and 31 are reserved and
 * read 0 (RP2040 datasheet 2.19.6.1, INTR3). RP2350 mode keeps all 48
 * pins (the RP2350B; the emulator does not tell the A package apart). */
static void gpio_refresh_levels(void) {
    uint64_t pins = (uint64_t)gpio_effective_pins() |
                    ((uint64_t)((gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                                (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi)) << 32);
    uint64_t exist = (1ull << (membus_rp2350_mode ? NUM_GPIO_PINS : 30)) - 1u;
    for (int reg = 0; reg < 6; reg++) {
        uint32_t v = (uint32_t)(pins >> (reg * 8)) & 0xFFu;
        uint32_t present = gpio_nibble_spread((uint32_t)(exist >> (reg * 8))) * 0xFu;
        uint32_t level_bits = (gpio_nibble_spread(v) * GPIO_INTR_LEVEL_HIGH) |
                              (gpio_nibble_spread(~v) * GPIO_INTR_LEVEL_LOW);
        gpio_state.intr[reg] = ((gpio_state.intr[reg] & GPIO_INTR_EDGE_BITS) | level_bits)
                               & present;
    }
}

/* Refresh INTR and both cores' PROCx_INTS (all 6 banks); return the
 * cores whose IO_IRQ_BANK0 line is up (bit 0 core 0, bit 1 core 1).
 * Each core has its own line, the OR of its own PROCx_INTS (RP2040
 * datasheet 2.19.3, RP2350 9.5): an IRQ armed on core 1 does not pend
 * core 0. */
static int gpio_update_ints(void) {
    uint32_t active0 = 0, active1 = 0;
    gpio_refresh_levels();
    for (int i = 0; i < 6; i++) {
        gpio_state.proc0_ints[i] = (gpio_state.intr[i] | gpio_state.proc0_intf[i])
                                    & gpio_state.proc0_inte[i];
        gpio_state.proc1_ints[i] = (gpio_state.intr[i] | gpio_state.proc1_intf[i])
                                    & gpio_state.proc1_inte[i];
        active0 |= gpio_state.proc0_ints[i];
        active1 |= gpio_state.proc1_ints[i];
    }
    return (active0 ? 1 : 0) | (active1 ? 2 : 0);
}

/* The NVIC takes IO_IRQ_BANK0 as a level-sensitive interrupt: it pends
 * on a rising edge of the line, or while the line is up and the
 * interrupt is not active; a line that stays up while its handler runs
 * pends again only when the handler returns (gpio_irq_exception_return).
 * Cortex-M0+: ST PM0223 Rev 10 4.2.7 "Hardware and software control of
 * interrupts"; the M33 NVIC (RP2350) behaves the same. RP2350
 * IO_IRQ_BANK0 is NVIC 21, RP2040 is 13: nvic_rp2350_irq translates so
 * the pending bit lands where the RP2350 guest enabled it (Arduino M33
 * attachInterrupt arms ISER bit 21; firing 13 left the GPIO ISR
 * permanently pending-but-disabled and DHCP stalled after DISCOVER). */
static void gpio_check_irq(void) {
    int lines = gpio_update_ints();
    uint32_t irq = nvic_rp2350_irq(IRQ_IO_IRQ_BANK0);
    for (int c = 0; c < 2; c++) {
        int up = (lines >> c) & 1;
        if (up && !nvic_bit_test(nvic_states[c].pending, irq) &&
            (!gpio_bank0_line[c] || !nvic_bit_test(nvic_states[c].iabr, irq)))
            nvic_signal_irq_core(c, irq);
        gpio_bank0_line[c] = (uint8_t)up;
    }
}

/* Is `core`'s IO_IRQ_BANK0 line up? Checks (and signals) as any pin or
 * register change does. */
int gpio_irq_line_up(int core) {
    gpio_check_irq();
    return (core == 0 || core == 1) ? gpio_bank0_line[core] : 0;
}

/* `core` returns from exception `vector`. For a level-sensitive
 * interrupt the NVIC samples the line again and pends it while it is
 * still up (ST PM0223 Rev 10 4.2.7), so a handler that leaves the level
 * in place re-enters, whether or not it touched a GPIO register. */
void gpio_irq_exception_return(int core, uint32_t vector) {
    uint32_t irq = nvic_rp2350_irq(IRQ_IO_IRQ_BANK0);
    if (vector == 16u + irq && gpio_irq_line_up(core))
        nvic_signal_irq_core(core, irq);
}

/*
 * Detect GPIO edge/level events by comparing old and new pin values.
 * Sets INTR bits: per pin 4 bits = [edge_high, edge_low, level_high, level_low]
 * Level interrupts are continuously asserted while the pin is at that level.
 * Edge interrupts are latched (W1C) when a transition occurs.
 */
static void gpio_detect_events(uint32_t old_pins, uint32_t new_pins) {
    /* Level bits are not latched: gpio_check_irq recomputes them from the
     * current pins. Detect edges from changed pins (iterate only set bits,
     * safe for 0-31) */
    uint32_t changed = old_pins ^ new_pins;
    while (changed) {
        int pin = __builtin_ctz(changed);
        changed &= changed - 1;
        {
            int reg = pin / 8;
            int bit = pin % 8;
            uint32_t shift = (uint32_t)bit * 4u;
            int new_val = (int)((new_pins >> (uint32_t)pin) & 1u);
            if (new_val) {
                /* Rising edge */
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_HIGH << shift);
            } else {
                /* Falling edge */
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_LOW << shift);
            }
        }
    }

    gpio_check_irq();
}

/* Compute effective pin values (what SIO_GPIO_IN would return).
 * Canonical model: a pin reads from OUT iff its OE bit is set, else
 * from IN. OE is the output-enable — OUT without OE does not drive.
 * Firmware bit-bangs CSn/RSTn via gpio_put after gpio_set_dir(OUT),
 * exactly like real silicon; the pico-eth tests do the same.
 * EXCEPTION: emulator-driven input pins (gpio_driven_mask: W5500 INTn,
 * CYW43 HOST_WAKE) always read their driven IN level — guest OE/OUT
 * state must not clobber an external device's line (see above). */
uint32_t gpio_effective_pins(void) {
    return (gpio_state.gpio_out & gpio_state.gpio_oe & ~gpio_driven_mask) |
           (gpio_state.gpio_in & ~(gpio_state.gpio_oe & ~gpio_driven_mask));
}

/* GPIOx_STATUS: what goes to the pad and what comes from it. OUTTOPAD 9,
 * OETOPAD 13, INFROMPAD 17, and on RP2040 the same before the overrides,
 * OUTFROMPERI 8, OEFROMPERI 12, INTOPERI 19. The bits of the interrupt stay 0. */
static uint32_t gpio_status(uint32_t pin) {
    uint32_t bit = 1u << (pin & 31u);
    uint32_t out = ((pin < 32 ? gpio_state.gpio_out : gpio_state.gpio_out_hi) & bit) != 0;
    uint32_t oe = ((pin < 32 ? gpio_state.gpio_oe : gpio_state.gpio_oe_hi) & bit) != 0;
    uint32_t in = (uint32_t)gpio_input_level((uint8_t)pin);
    uint32_t status = out << 9 | oe << 13 | in << 17;
    return membus_rp2350_mode ? status : status | out << 8 | oe << 12 | in << 19;
}

/* Read from GPIO register space */
uint32_t gpio_read32(uint32_t addr) {
    /* SIO GPIO registers (fast access) */
    if (addr >= SIO_BASE_GPIO && addr < SIO_BASE_GPIO + 0x100) {
        switch (addr) {
            case SIO_GPIO_IN:
                /* Return RAW input values (gpio_in latch), NOT the
                 * OE-gated effective level. Real RP2040 SIO_GPIO_IN
                 * reflects the pad input buffer regardless of OE, so a
                 * pin with OE=1 + OUT=0 still reads the external level
                 * (e.g. W5500 INTn GPIO21: board drives IN=1 idle, guest
                 * sets OE=1 via gpio_init+gpio_set_dir(OUT) in the Arduino
                 * attach path — effective-pins would return OUT=0 forever
                 * and ioLibrary DHCP never sees the OFFER). */
                return gpio_state.gpio_in & (uint32_t)gpio_input_on;

            case SIO_GPIO_HI_IN:
                /* QSPI GPIO input: 6 pins (SCLK=0, SS=1, SD0-3=2-5) */
                /* Default: CS(SS) high, data lines high (pulled up) */
                return 0x3E;  /* bits 1-5 set: SS + SD0-3 high */

            case SIO_GPIO_OUT:
                return gpio_state.gpio_out;

            case SIO_GPIO_OE:
                return gpio_state.gpio_oe;

            default:
                /* RP2350 high GPIO (pins 32-47) at SIO+0x30-0x4C */
                if (addr >= SIO_BASE_GPIO + 0x30 && addr < SIO_BASE_GPIO + 0x50) {
                    uint32_t off = addr - (SIO_BASE_GPIO + 0x30);
                    if (off == 0x00) /* GPIO_HI_OUT */
                        return gpio_state.gpio_out_hi & 0xFFFFu;
                    if (off == 0x04) /* GPIO_HI_OE */
                        return gpio_state.gpio_oe_hi & 0xFFFFu;
                    if (off == 0x08) /* GPIO_HI_IN */
                        return ((gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                                (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi)) & 0xFFFFu;
                }
                return 0x00000000;
        }
    }

    /* IO_BANK0 interrupt registers. Layout differs per chip:
     *   RP2040: INTR0-3 @0xF0,  P0INTE @0x100, P0INTF @0x110, P0INTS @0x120,
     *           P1INTE @0x130, P1INTF @0x140, P1INTS @0x150 (4 regs each)
     *   RP2350: INTR0-5 @0x230, P0INTE @0x248, P0INTF @0x260, P0INTS @0x278,
     *           P1INTE @0x290, P1INTF @0x2A8, P1INTS @0x2C0 (6 regs each)
     * A hybrid map (6 regs at RP2040 addresses) matches neither chip and
     * silently misroutes guest IRQ setup (e.g. CYW43 HOST_WAKE on pin 24:
     * guest INTE3@0x10C landed in our INTE1 on RP2040, so RX IRQs died). */
    {
        /* Active IO_BANK0 base: RP2350 guests (Arduino M33, SDK) use
         * 0x40028000, RP2040 guests use 0x40014000 (see gpio.h). */
        uint32_t iobase = membus_rp2350_mode ? IO_BANK0_BASE_RP2350 : IO_BANK0_BASE;
        uint32_t base_addr = addr;
        if (addr >= iobase + REG_ALIAS_CLR_BITS && addr < iobase + REG_ALIAS_CLR_BITS + 0x400)
            base_addr -= REG_ALIAS_CLR_BITS;
        else if (addr >= iobase + REG_ALIAS_SET_BITS && addr < iobase + REG_ALIAS_SET_BITS + 0x400)
            base_addr -= REG_ALIAS_SET_BITS;
        else if (addr >= iobase + REG_ALIAS_XOR_BITS && addr < iobase + REG_ALIAS_XOR_BITS + 0x400)
            base_addr -= REG_ALIAS_XOR_BITS;

        uint32_t off = base_addr - iobase;
        int rp2350 = membus_rp2350_mode;
        /* (kind, index): 0=INTR 1=P0INTE 2=P0INTF 3=P0INTS 4=P1INTE 5=P1INTF 6=P1INTS */
        int kind = -1, idx = 0;
        if (!rp2350) {
            if (off >= 0xF0 && off < 0x100)       { kind = 0; idx = (off - 0xF0) / 4; }
            else if (off >= 0x100 && off < 0x110) { kind = 1; idx = (off - 0x100) / 4; }
            else if (off >= 0x110 && off < 0x120) { kind = 2; idx = (off - 0x110) / 4; }
            else if (off >= 0x120 && off < 0x130) { kind = 3; idx = (off - 0x120) / 4; }
            else if (off >= 0x130 && off < 0x140) { kind = 4; idx = (off - 0x130) / 4; }
            else if (off >= 0x140 && off < 0x150) { kind = 5; idx = (off - 0x140) / 4; }
            else if (off >= 0x150 && off < 0x160) { kind = 6; idx = (off - 0x150) / 4; }
        } else {
            if (off >= 0x230 && off < 0x248)      { kind = 0; idx = (off - 0x230) / 4; }
            else if (off >= 0x248 && off < 0x260) { kind = 1; idx = (off - 0x248) / 4; }
            else if (off >= 0x260 && off < 0x278) { kind = 2; idx = (off - 0x260) / 4; }
            else if (off >= 0x278 && off < 0x290) { kind = 3; idx = (off - 0x278) / 4; }
            else if (off >= 0x290 && off < 0x2A8) { kind = 4; idx = (off - 0x290) / 4; }
            else if (off >= 0x2A8 && off < 0x2C0) { kind = 5; idx = (off - 0x2A8) / 4; }
            else if (off >= 0x2C0 && off < 0x2D8) { kind = 6; idx = (off - 0x2C0) / 4; }
        }
        if (kind >= 0) {
            int nreg = rp2350 ? 6 : 4;
            if (idx >= 0 && idx < nreg) {
                /* INTR and INTS show the current levels (no NVIC signal). */
                if (kind == 0 || kind == 3 || kind == 6) gpio_update_ints();
                switch (kind) {
                case 0: return gpio_state.intr[idx];
                case 1: return gpio_state.proc0_inte[idx];
                case 2: return gpio_state.proc0_intf[idx];
                case 3: return gpio_state.proc0_ints[idx];
                case 4: return gpio_state.proc1_inte[idx];
                case 5: return gpio_state.proc1_intf[idx];
                case 6: return gpio_state.proc1_ints[idx];
                }
            }
            return 0;
        }
    }

    /* IO_BANK0 registers (per-pin configuration; RP2350 has 48 pins so
     * its config extends to 0x180, still below the IRQ block at 0x230) */
    {
        uint32_t iobase = membus_rp2350_mode ? IO_BANK0_BASE_RP2350 : IO_BANK0_BASE;
        if (addr >= iobase &&
            addr < iobase + (membus_rp2350_mode ? 0x180u : 0xF0u)) {
            uint32_t offset = addr - iobase;
            uint32_t pin = offset / 8;  /* Each pin has 8 bytes (STATUS + CTRL) */
            uint32_t reg = offset % 8;

            if (pin < NUM_GPIO_PINS) {
                if (reg == GPIO_STATUS_OFFSET) {
                    return gpio_status(pin);
                } else if (reg == GPIO_CTRL_OFFSET) {
                    return gpio_state.pins[pin].ctrl;
                }
            }
        }
    }

    /* PADS_BANK0 registers with alias support. Base moves on RP2350
     * (0x40038000, 48 pins) vs RP2040 (0x4001C000, 30 pins); match the
     * active base so RP2350 gpio_set_function writes land (membus
     * routes via gpio_bus_match with the same active base). */
    uint32_t pads_base = membus_rp2350_mode ? 0x40038000u : PADS_BANK0_BASE;
    uint32_t pads_size = membus_rp2350_mode ? 0xC0u : 0x80u;
    if ((addr >= pads_base && addr < pads_base + pads_size) ||
        (addr >= pads_base + REG_ALIAS_XOR_BITS && addr < pads_base + REG_ALIAS_XOR_BITS + pads_size) ||
        (addr >= pads_base + REG_ALIAS_SET_BITS && addr < pads_base + REG_ALIAS_SET_BITS + pads_size) ||
        (addr >= pads_base + REG_ALIAS_CLR_BITS && addr < pads_base + REG_ALIAS_CLR_BITS + pads_size)) {
        /* Strip alias offset to get base address */
        uint32_t base_addr = addr;

        if (addr >= pads_base + REG_ALIAS_CLR_BITS) {
            base_addr = addr - REG_ALIAS_CLR_BITS;
        } else if (addr >= pads_base + REG_ALIAS_SET_BITS) {
            base_addr = addr - REG_ALIAS_SET_BITS;
        } else if (addr >= pads_base + REG_ALIAS_XOR_BITS) {
            base_addr = addr - REG_ALIAS_XOR_BITS;
        }

        uint32_t offset = (base_addr - pads_base) / 4;
        
        if (offset > 0 && offset <= NUM_GPIO_PINS) {
            return gpio_state.pads[offset - 1];
        }
        if (offset == 0)
            return gpio_state.voltage_select;  /* L5: VOLTAGE_SELECT */
        /* Other pad registers */
        return 0x00000056;  /* Default pad config */
    }

    return 0x00000000;
}

/* Write to GPIO register space */
void gpio_write32(uint32_t addr, uint32_t val) {
    pio_touch();  /* the PIO shares the output latches */
    /* SIO GPIO registers (fast access with atomic operations) */
    if (addr >= SIO_BASE_GPIO && addr < SIO_BASE_GPIO + 0x100) {
        uint32_t old_pins = gpio_effective_pins();
        uint32_t old_out = gpio_state.gpio_out;
        uint32_t old_oe = gpio_state.gpio_oe;
        uint32_t old_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
        switch (addr) {
            case SIO_GPIO_OUT: {
                uint32_t old = gpio_state.gpio_out;
                gpio_state.gpio_out = val;
                gpio_trace_changes(old, val);
                /* Real silicon: IN follows the driven pad for output
                 * pins. Without this mirror, OUT_SET after OUT_CLR
                 * leaves IN stale-low and the OE-gated effective level
                 * never goes high again — bit-banged CS wedges low
                 * after its first assert (pico-eth VERSIONR reads
                 * 0xFF on M0+/M33; RV32 worked only because its SIO
                 * path bypassed this latch). Driven input pins are
                 * excluded (see gpio_driven_mask). */
                gpio_state.gpio_in = (gpio_state.gpio_in & ~(gpio_state.gpio_oe & ~gpio_driven_mask)) |
                                     (gpio_state.gpio_out & gpio_state.gpio_oe & ~gpio_driven_mask);
                break;
            }
            case SIO_GPIO_OUT_SET: {
                uint32_t old = gpio_state.gpio_out;
                gpio_state.gpio_out |= val;
                gpio_trace_changes(old, gpio_state.gpio_out);
                gpio_state.gpio_in |= (val & gpio_state.gpio_oe & ~gpio_driven_mask);
                break;
            }
            case SIO_GPIO_OUT_CLR: {
                uint32_t old = gpio_state.gpio_out;
                gpio_state.gpio_out &= ~val;
                gpio_trace_changes(old, gpio_state.gpio_out);
                gpio_state.gpio_in &= ~(val & gpio_state.gpio_oe & ~gpio_driven_mask);
                break;
            }
            case SIO_GPIO_OUT_XOR: {
                uint32_t old = gpio_state.gpio_out;
                gpio_state.gpio_out ^= val;
                gpio_trace_changes(old, gpio_state.gpio_out);
                gpio_state.gpio_in = (gpio_state.gpio_in & ~(gpio_state.gpio_oe & ~gpio_driven_mask)) |
                                     (gpio_state.gpio_out & gpio_state.gpio_oe & ~gpio_driven_mask);
                break;
            }

            case SIO_GPIO_OE:
                gpio_state.gpio_oe = val;
                /* Direct-OE write bypasses the atomic-SET sync: mirror the
                 * driven pad for newly-enabled outputs (same rule as
                 * gpio_sync_in_to_out). Without this, firmware that writes
                 * SIO_GPIO_OE directly (instead of OE_SET) leaves IN=0
                 * under a stale input latch and bit-banged CS wedges low
                 * on its first deassert (pico-eth RX len-hi read 0x00).
                 * Driven pins excluded. */
                gpio_state.gpio_in = (gpio_state.gpio_in & ~(gpio_state.gpio_oe & ~gpio_driven_mask)) |
                                     (gpio_state.gpio_out & gpio_state.gpio_oe & ~gpio_driven_mask);
                break;

            case SIO_GPIO_OE_SET:
                gpio_state.gpio_oe |= val;  /* Atomic set */
                gpio_sync_in_to_out(val);
                break;

            case SIO_GPIO_OE_CLR:
                gpio_state.gpio_oe &= ~val;  /* Atomic clear */
                break;

            case SIO_GPIO_OE_XOR:
                gpio_state.gpio_oe ^= val;  /* Atomic toggle */
                break;

            /* GPIO_IN is read-only, writes ignored */
            case SIO_GPIO_IN:
                break;
            default:
                /* RP2350 high pins 32-47 */
                if (addr >= SIO_BASE_GPIO + 0x30 && addr < SIO_BASE_GPIO + 0x50) {
                    uint32_t off = addr - (SIO_BASE_GPIO + 0x30);
                    uint32_t m = val & 0xFFFFu;
                    if (off == 0x00) gpio_state.gpio_out_hi = (gpio_state.gpio_out_hi & ~0xFFFFu) | m;
                    else if (off == 0x04) { /* HI_OUT_SET */
                        gpio_state.gpio_out_hi |= m;
                    } else if (off == 0x08) { /* HI_OUT_CLR */
                        gpio_state.gpio_out_hi &= ~m;
                    } else if (off == 0x0C) { /* HI_OUT_XOR */
                        gpio_state.gpio_out_hi ^= m;
                    } else if (off == 0x10) { /* HI_OE */
                        gpio_state.gpio_oe_hi = (gpio_state.gpio_oe_hi & ~0xFFFFu) | m;
                    } else if (off == 0x14) { /* HI_OE_SET */
                        gpio_state.gpio_oe_hi |= m;
                    } else if (off == 0x18) { /* HI_OE_CLR */
                        gpio_state.gpio_oe_hi &= ~m;
                    } else if (off == 0x1C) { /* HI_OE_XOR */
                        gpio_state.gpio_oe_hi ^= m;
                    }
                    /* edge detect for hi pins into intr[4..5] */
                    {
                        uint32_t new_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
                        uint32_t chg = old_hi ^ new_hi;
                        while (chg) {
                            int b = __builtin_ctz(chg);
                            chg &= chg - 1;
                            int pin = 32 + b;
                            int reg = pin / 8;
                            int bit = pin % 8;
                            uint32_t shift = (uint32_t)bit * 4u;
                            if ((new_hi >> (uint32_t)b) & 1u)
                                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_HIGH << shift);
                            else
                                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_LOW << shift);
                            /* recompute level bits for this bank */
                            gpio_state.intr[reg] &= ~((0x3u) << shift);
                            if ((new_hi >> (uint32_t)b) & 1u)
                                gpio_state.intr[reg] |= (GPIO_INTR_LEVEL_HIGH << shift);
                            else
                                gpio_state.intr[reg] |= (GPIO_INTR_LEVEL_LOW << shift);
                        }
                        if (old_hi != new_hi) gpio_check_irq();
                    }
                }
                break;
        }
        /* Open-drain release restore + bit-bang I2C slave bridge.
         * Real silicon with pulls-up returns a released line HIGH;
         * without this the IN latch keeps the last driven level and
         * soft-I2C masters (MicroPython scan) can neither see their
         * own STOP nor sample a slave ACK (and burn 50ms timeouts
         * polling a stuck-low clock). The restore is unconditional
         * silicon fidelity; only the slave observer is gated on
         * attached I2C devices, so a bare board keeps no extra ACKs. */
        {
            uint32_t released = old_oe & ~gpio_state.gpio_oe;
            if (released) {
                gpio_state.gpio_in |= (released & ~gpio_driven_mask);
            }
            i2c_bb_observe(old_pins, gpio_effective_pins());
        }
        /* Detect edge/level events from pin value changes */
        gpio_detect_events(old_pins, gpio_effective_pins());
        /* pico-eth CSn/RSTn watch: firmware bit-bangs these via OUT with
         * OE set (gpio_set_dir OUT + gpio_put), so the effective level
         * is the driven level. */
        if (w5500_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            w5500_board_gpio_write(17, (eff >> 17) & 1u);
            w5500_board_gpio_write(20, (eff >> 20) & 1u);
        }
        if (w6300_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            w6300_board_gpio_write(16, (eff >> 16) & 1u);
            w6300_board_gpio_write(22, (eff >> 22) & 1u);
        }
        PICOEMU_BRIDGE_GPIO(old_out, old_oe);
        return;
    }

    /* IO_BANK0 interrupt registers FIRST (C2 fix) */
    {
        /* Active IO_BANK0 base (see read path above). */
        uint32_t iobase = membus_rp2350_mode ? IO_BANK0_BASE_RP2350 : IO_BANK0_BASE;
        uint32_t irq_alias = REG_ALIAS_RW_BITS;
        uint32_t base_addr = addr;
        if (addr >= iobase + REG_ALIAS_CLR_BITS &&
            addr <  iobase + REG_ALIAS_CLR_BITS + 0x400) {
            irq_alias = REG_ALIAS_CLR_BITS;
            base_addr -= REG_ALIAS_CLR_BITS;
        } else if (addr >= iobase + REG_ALIAS_SET_BITS &&
                   addr <  iobase + REG_ALIAS_SET_BITS + 0x400) {
            irq_alias = REG_ALIAS_SET_BITS;
            base_addr -= REG_ALIAS_SET_BITS;
        } else if (addr >= iobase + REG_ALIAS_XOR_BITS &&
                   addr <  iobase + REG_ALIAS_XOR_BITS + 0x400) {
            irq_alias = REG_ALIAS_XOR_BITS;
            base_addr -= REG_ALIAS_XOR_BITS;
        }

        /* Same arch-aware map as the read path (see gpio_read32). */
        uint32_t off = base_addr - iobase;
        int rp2350 = membus_rp2350_mode;
        int kind = -1, idx = 0;
        if (!rp2350) {
            if (off >= 0xF0 && off < 0x100)       { kind = 0; idx = (off - 0xF0) / 4; }
            else if (off >= 0x100 && off < 0x110) { kind = 1; idx = (off - 0x100) / 4; }
            else if (off >= 0x110 && off < 0x120) { kind = 2; idx = (off - 0x110) / 4; }
            else if (off >= 0x120 && off < 0x130) { kind = 3; idx = (off - 0x120) / 4; }
            else if (off >= 0x130 && off < 0x140) { kind = 4; idx = (off - 0x130) / 4; }
            else if (off >= 0x140 && off < 0x150) { kind = 5; idx = (off - 0x140) / 4; }
            else if (off >= 0x150 && off < 0x160) { kind = 6; idx = (off - 0x150) / 4; }
        } else {
            if (off >= 0x230 && off < 0x248)      { kind = 0; idx = (off - 0x230) / 4; }
            else if (off >= 0x248 && off < 0x260) { kind = 1; idx = (off - 0x248) / 4; }
            else if (off >= 0x260 && off < 0x278) { kind = 2; idx = (off - 0x260) / 4; }
            else if (off >= 0x278 && off < 0x290) { kind = 3; idx = (off - 0x278) / 4; }
            else if (off >= 0x290 && off < 0x2A8) { kind = 4; idx = (off - 0x290) / 4; }
            else if (off >= 0x2A8 && off < 0x2C0) { kind = 5; idx = (off - 0x2A8) / 4; }
            else if (off >= 0x2C0 && off < 0x2D8) { kind = 6; idx = (off - 0x2C0) / 4; }
        }
        if (kind >= 0) {
            int nreg = rp2350 ? 6 : 4;
            uint32_t *reg_ptr = NULL;
            if (idx >= 0 && idx < nreg) {
                if (kind == 1 && idx == 3)
                    fprintf(stderr, "[GPIO-TRACE] INTE3 write 0x%08X (alias=%u pc=0x%08X)\n",
                            val, irq_alias, cpu.r[15]);
                switch (kind) {
                case 0: /* INTR - W1C regardless of alias; only the edge
                         * bits clear, the level bits are read-only */
                    gpio_state.intr[idx] &= ~(val & GPIO_INTR_EDGE_BITS);
                    break;
                case 1: reg_ptr = &gpio_state.proc0_inte[idx]; break;
                case 2: reg_ptr = &gpio_state.proc0_intf[idx]; break;
                case 4: reg_ptr = &gpio_state.proc1_inte[idx]; break;
                case 5: reg_ptr = &gpio_state.proc1_intf[idx]; break;
                default: break; /* INTS read-only */
                }
            }
            /* INTS is read-only */

            if (reg_ptr) {
                switch (irq_alias) {
                case REG_ALIAS_SET_BITS: *reg_ptr |= val;  break;
                case REG_ALIAS_CLR_BITS: *reg_ptr &= ~val; break;
                case REG_ALIAS_XOR_BITS: *reg_ptr ^= val;  break;
                default:                 *reg_ptr  = val;  break;
                }
            }
            gpio_check_irq();
            return;
        }
    }

    /* IO_BANK0 registers (per-pin configuration: RP2040 <0xF0 for 30
     * pins, RP2350 <0x180 for 48 pins — active base per chip). */
    {
        uint32_t iobase = membus_rp2350_mode ? IO_BANK0_BASE_RP2350 : IO_BANK0_BASE;
        uint32_t iosize = membus_rp2350_mode ? 0x180u : 0xF0u;
        /* Atomic aliases (XOR +0x1000, SET +0x2000, CLR +0x3000) reach GPIO_CTRL too: the SDK's
         * gpio_set_outover / oeover / inover / irqover use hw_write_masked (an XOR write). */
        uint32_t ctrl_alias = REG_ALIAS_RW_BITS;
        if (addr >= iobase + REG_ALIAS_CLR_BITS && addr < iobase + REG_ALIAS_CLR_BITS + iosize) {
            ctrl_alias = REG_ALIAS_CLR_BITS;
            addr -= REG_ALIAS_CLR_BITS;
        } else if (addr >= iobase + REG_ALIAS_SET_BITS &&
                   addr < iobase + REG_ALIAS_SET_BITS + iosize) {
            ctrl_alias = REG_ALIAS_SET_BITS;
            addr -= REG_ALIAS_SET_BITS;
        } else if (addr >= iobase + REG_ALIAS_XOR_BITS &&
                   addr < iobase + REG_ALIAS_XOR_BITS + iosize) {
            ctrl_alias = REG_ALIAS_XOR_BITS;
            addr -= REG_ALIAS_XOR_BITS;
        }
        if (addr >= iobase && addr < iobase + iosize) {
            uint32_t offset = addr - iobase;
            uint32_t pin = offset / 8;
            uint32_t reg = offset % 8;

            if (pin < NUM_GPIO_PINS) {
                if (reg == GPIO_STATUS_OFFSET) {
                    /* STATUS is read-only on hardware; ignore writes */
                    (void)val;
                } else if (reg == GPIO_CTRL_OFFSET) {
                    /* Store full CTRL (FUNCSEL + overrides) */
                    uint32_t *ctrl = &gpio_state.pins[pin].ctrl;
                    switch (ctrl_alias) {
                    case REG_ALIAS_SET_BITS: *ctrl |= val; break;
                    case REG_ALIAS_CLR_BITS: *ctrl &= ~val; break;
                    case REG_ALIAS_XOR_BITS: *ctrl ^= val; break;
                    default:                 *ctrl = val; break;
                    }
                    PICOEMU_BRIDGE_GPIO(gpio_state.gpio_out, gpio_state.gpio_oe);
#ifdef __EMSCRIPTEN__
                    extern void picoemu_bridge_pwm_changed(void);
                    picoemu_bridge_pwm_changed();
#endif
                }
            }
            return;
        }
    }

    /* ===== CRITICAL FIX: PADS_BANK0 with Alias Support (active base
     * per chip, same as the read path above) ===== */
    /* Handle all 4 alias regions: 0x0000, 0x1000, 0x2000, 0x3000 */
    uint32_t wpads_base = membus_rp2350_mode ? 0x40038000u : PADS_BANK0_BASE;
    uint32_t wpads_size = membus_rp2350_mode ? 0xC0u : 0x80u;
    if ((addr >= wpads_base && addr < wpads_base + wpads_size) ||
        (addr >= wpads_base + REG_ALIAS_XOR_BITS && addr < wpads_base + REG_ALIAS_XOR_BITS + wpads_size) ||
        (addr >= wpads_base + REG_ALIAS_SET_BITS && addr < wpads_base + REG_ALIAS_SET_BITS + wpads_size) ||
        (addr >= wpads_base + REG_ALIAS_CLR_BITS && addr < wpads_base + REG_ALIAS_CLR_BITS + wpads_size)) {
        /* Determine which alias region we're in */
        uint32_t alias_offset = REG_ALIAS_RW_BITS;  /* Default to normal access */
        uint32_t base_addr = addr;

        if (addr >= wpads_base + REG_ALIAS_CLR_BITS) {
            alias_offset = REG_ALIAS_CLR_BITS;  /* 0x3000 - CLEAR */
            base_addr = addr - REG_ALIAS_CLR_BITS;
        } else if (addr >= wpads_base + REG_ALIAS_SET_BITS) {
            alias_offset = REG_ALIAS_SET_BITS;  /* 0x2000 - SET */
            base_addr = addr - REG_ALIAS_SET_BITS;
        } else if (addr >= wpads_base + REG_ALIAS_XOR_BITS) {
            alias_offset = REG_ALIAS_XOR_BITS;  /* 0x1000 - XOR */
            base_addr = addr - REG_ALIAS_XOR_BITS;
        }

        uint32_t offset = (base_addr - wpads_base) / 4;
        
        if (offset > 0 && offset <= NUM_GPIO_PINS) {
            uint32_t pin_idx = offset - 1;
            
            /* Apply atomic operation based on alias */
            switch (alias_offset) {
                case REG_ALIAS_RW_BITS:  /* 0x0000 - Normal write */
                    gpio_state.pads[pin_idx] = val;
                    break;
                    
                case REG_ALIAS_XOR_BITS:  /* 0x1000 - XOR */
                    gpio_state.pads[pin_idx] ^= val;
                    break;
                    
                case REG_ALIAS_SET_BITS:  /* 0x2000 - SET */
                    gpio_state.pads[pin_idx] |= val;  /* Set bits where val=1 */
                    break;
                    
                case REG_ALIAS_CLR_BITS:  /* 0x3000 - CLEAR */
                    gpio_state.pads[pin_idx] &= ~val;  /* Clear bits where val=1 */
                    break;
            }
            gpio_pad_changed(pin_idx);
            PICOEMU_BRIDGE_GPIO(gpio_state.gpio_out, gpio_state.gpio_oe);
#ifdef __EMSCRIPTEN__
            extern void picoemu_bridge_pwm_changed(void);
            picoemu_bridge_pwm_changed();
#endif
        } else if (offset == 0) {
            /* L5: VOLTAGE_SELECT register (bit0 only) with alias ops */
            switch (alias_offset) {
                case REG_ALIAS_RW_BITS: gpio_state.voltage_select = val & 0x1; break;
                case REG_ALIAS_XOR_BITS: gpio_state.voltage_select ^= (val & 0x1); break;
                case REG_ALIAS_SET_BITS: gpio_state.voltage_select |= (val & 0x1); break;
                case REG_ALIAS_CLR_BITS: gpio_state.voltage_select &= ~(val & 0x1); break;
            }
        }
        return;
    }
}

/* Helper functions for GPIO pin operations */

void gpio_set_pin(uint8_t pin, uint8_t value) {
    if (pin >= NUM_GPIO_PINS) return;
    if (pin < 32) {
        uint32_t old_pins = gpio_effective_pins();
        uint32_t old_out = gpio_state.gpio_out;
        uint32_t old_oe = gpio_state.gpio_oe;
        uint32_t mask = 1u << (uint32_t)pin;
        if (value) {
            gpio_state.gpio_out |= mask;
        } else {
            gpio_state.gpio_out &= ~mask;
        }
        /* The input of a driven pad follows it, as after a SIO write. */
        if (gpio_state.gpio_oe & mask) gpio_sync_in_to_out(mask);
        gpio_detect_events(old_pins, gpio_effective_pins());
        PICOEMU_BRIDGE_GPIO(old_out, old_oe);
        /* pico-eth CSn/RSTn watch (PIO writes land here). */
        if ((pin == 17 || pin == 20) && w5500_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            w5500_board_gpio_write(17, (eff >> 17) & 1u);
            w5500_board_gpio_write(20, (eff >> 20) & 1u);
        }
        /* pico-w6300 CSn/RSTn watch (CSn=16/RSTn=22). */
        if ((pin == 16 || pin == 22) && w6300_board_enabled()) {
            uint32_t eff = gpio_effective_pins();
            w6300_board_gpio_write(16, (eff >> 16) & 1u);
            w6300_board_gpio_write(22, (eff >> 22) & 1u);
        }
    } else {
        uint32_t b = (uint32_t)pin - 32u;
        uint32_t mask = 1u << b;
        uint32_t old_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
        if (value) gpio_state.gpio_out_hi |= mask;
        else gpio_state.gpio_out_hi &= ~mask;
        uint32_t new_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
        /* reuse hi edge logic via direct intr update */
        uint32_t chg = old_hi ^ new_hi;
        while (chg) {
            int bb = __builtin_ctz(chg);
            chg &= chg - 1;
            int p = 32 + bb;
            int reg = p / 8;
            int bit = p % 8;
            uint32_t shift = (uint32_t)bit * 4u;
            if ((new_hi >> (uint32_t)bb) & 1u)
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_HIGH << shift);
            else
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_LOW << shift);
        }
        gpio_check_irq();
    }
}

uint8_t gpio_get_pin(uint8_t pin) {
    if (pin >= NUM_GPIO_PINS) return 0;
    if (pin < 32) {
        /* Emulator-driven input pins always read their driven level
         * (see gpio_driven_mask); guest OE/OUT must not shadow them. */
        if (gpio_driven_mask & (1u << (uint32_t)pin))
            return (uint8_t)((gpio_state.gpio_in >> (uint32_t)pin) & 1u);
        /* If pin is output, return output value (C4: use 1u) */
        if (gpio_state.gpio_oe & (1u << (uint32_t)pin)) {
            return (uint8_t)((gpio_state.gpio_out >> (uint32_t)pin) & 1u);
        }
        /* Otherwise return input value */
        return (uint8_t)((gpio_state.gpio_in >> (uint32_t)pin) & 1u);
    } else {
        uint32_t b = (uint32_t)pin - 32u;
        if (gpio_state.gpio_oe_hi & (1u << b)) {
            return (uint8_t)((gpio_state.gpio_out_hi >> b) & 1u);
        }
        return (uint8_t)((gpio_state.gpio_in_hi >> b) & 1u);
    }
}

/* What a peripheral reads from the pad: 0 while the input buffer is off. */
int gpio_input_level(uint8_t pin) {
    if (pin >= NUM_GPIO_PINS || !(gpio_input_on >> pin & 1u)) return 0;
    return pin < 32 ? (int)(gpio_state.gpio_in >> pin) & 1
                    : (int)(gpio_state.gpio_in_hi >> (pin - 32)) & 1;
}

/* GPIO32-47 as the SIO of the RP2350 reads them, in bits 15:0. */
uint32_t gpio_hi_in(void) {
    uint32_t hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                  (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
    return hi & (uint32_t)(gpio_input_on >> 32) & 0xFFFFu;
}

void gpio_set_input_pin(uint8_t pin, uint8_t value) {
    if (pin >= NUM_GPIO_PINS) return;
    if (pin < 32) {
        uint32_t old_pins = gpio_effective_pins();
        uint32_t mask = 1u << (uint32_t)pin;
        if (value) {
            gpio_state.gpio_in |= mask;
        } else {
            gpio_state.gpio_in &= ~mask;
        }
        gpio_detect_events(old_pins, gpio_effective_pins());
        /* Emulator-driven input change (e.g. CYW43 HOST_WAKE) must
         * signal NVIC like guest-driven changes do, or level/edge
         * IRQs (IO_BANK0) never fire. */
        gpio_check_irq();
        pwm_input_changed(pin);
    } else {
        uint32_t b = (uint32_t)pin - 32u;
        uint32_t mask = 1u << b;
        uint32_t old_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
        if (value) gpio_state.gpio_in_hi |= mask;
        else gpio_state.gpio_in_hi &= ~mask;
        uint32_t new_hi = (gpio_state.gpio_out_hi & gpio_state.gpio_oe_hi) |
                          (gpio_state.gpio_in_hi & ~gpio_state.gpio_oe_hi);
        uint32_t chg = old_hi ^ new_hi;
        while (chg) {
            int bb = __builtin_ctz(chg);
            chg &= chg - 1;
            int p = 32 + bb;
            int reg = p / 8;
            int bit = p % 8;
            uint32_t shift = (uint32_t)bit * 4u;
            if ((new_hi >> (uint32_t)bb) & 1u)
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_HIGH << shift);
            else
                gpio_state.intr[reg] |= (GPIO_INTR_EDGE_LOW << shift);
        }
        gpio_check_irq();
    }
}

void gpio_set_direction(uint8_t pin, uint8_t output) {
    if (pin >= NUM_GPIO_PINS) return;
    if (pin < 32) {
        uint32_t old_out = gpio_state.gpio_out;
        uint32_t old_oe = gpio_state.gpio_oe;
        uint32_t mask = 1u << (uint32_t)pin;
        if (output) {
            gpio_state.gpio_oe |= mask;
            gpio_sync_in_to_out(mask);
        } else {
            gpio_state.gpio_oe &= ~mask;
        }
        PICOEMU_BRIDGE_GPIO(old_out, old_oe);
    } else {
        uint32_t mask = 1u << ((uint32_t)pin - 32u);
        if (output) {
            gpio_state.gpio_oe_hi |= mask;
        } else {
            gpio_state.gpio_oe_hi &= ~mask;
        }
    }
}

void gpio_set_function(uint8_t pin, uint8_t func) {
    if (pin >= NUM_GPIO_PINS) return;

    gpio_state.pins[pin].ctrl = (gpio_state.pins[pin].ctrl & ~0x1F) | (func & 0x1F);
    PICOEMU_BRIDGE_GPIO(gpio_state.gpio_out, gpio_state.gpio_oe);
}
