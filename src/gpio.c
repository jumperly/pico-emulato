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
#include "power.h"
#include "rp2350_rv/rp2350_periph.h"

#ifdef __EMSCRIPTEN__
/* A host-side ring captures every SIO/PIO output or output-enable edge in
 * emulated-cycle order. Input stimulus is deliberately not emitted. */
extern void picoemu_bridge_gpio_changed(void);
#define PICOEMU_BRIDGE_GPIO() picoemu_bridge_gpio_changed()
#else
#define PICOEMU_BRIDGE_GPIO() ((void)0)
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
#define PADS_PDE  (1u << 2)
#define PADS_PUE  (1u << 3)
#define PADS_IE   (1u << 6)
#define PADS_OD   (1u << 7)
#define PADS_ISO  (1u << 8)
static uint64_t gpio_input_on;

/* Pads whose output is off, whatever wants to drive them (PADS.OD), and those
 * of the RP2350 that ISO keeps as they are. */
static uint64_t gpio_output_off, gpio_iso;

/* Pins with a level from outside (the host, a board, a slave on the line) and
 * that level; the others stand where the pull of their pad holds them. */
static uint64_t gpio_given, gpio_outside;

/* A host describes the circuit around the pins (gpio_set_wired). */
static int gpio_wired;

/* What the interrupt logic saw at its last check (gpio_refresh_levels). */
static uint64_t gpio_seen;

static int gpio_isolated;
void gpio_isolate(void) { gpio_isolated = 1; }

/* GPIOx_CTRL.FUNCSEL gives a pin to one peripheral, whose level and output
 * enable reach the pad. The SIO has the registers in gpio_state, and each block
 * of the PIO its own: "a 32-bit register for the output levels of each GPIO it
 * can drive, and another register for the output enables" (RP2040 datasheet
 * 3.5.6, RP2350 11.5.6), here with a bit for each GPIO of the chip. The others
 * have none here: with a circuit around the chip its host drives their pins
 * (gpio_set_wired), and on the bare core these, and those nobody has, are the
 * SIO's. */
static uint64_t gpio_by_sio, gpio_by_pio[PIO_NUM_BLOCKS];
static uint64_t gpio_pio_out[PIO_NUM_BLOCKS], gpio_pio_oe[PIO_NUM_BLOCKS];

static uint64_t gpio_signal(uint64_t sio, const uint64_t pio[PIO_NUM_BLOCKS]) {
    uint64_t pins = gpio_wired ? gpio_by_sio : ~(gpio_by_pio[0] | gpio_by_pio[1] | gpio_by_pio[2]);
    return (sio & pins) | (pio[0] & gpio_by_pio[0]) | (pio[1] & gpio_by_pio[1]) | (pio[2] & gpio_by_pio[2]);
}
static uint64_t gpio_signal_out(void) {
    return gpio_signal(gpio_state.gpio_out | (uint64_t)gpio_state.gpio_out_hi << 32, gpio_pio_out);
}
static uint64_t gpio_signal_oe(void) {
    return gpio_signal(gpio_state.gpio_oe | (uint64_t)gpio_state.gpio_oe_hi << 32, gpio_pio_oe);
}

/* GPIOx_CTRL stands between a pad and what uses it: OUTOVER, OEOVER, INOVER
 * and IRQOVER invert a signal (1) or hold it low (2) or high (3). One set of
 * masks for each of the four (RP2040 datasheet 2.19.6.1, RP2350 9.11.1). */
enum { OVER_OUT, OVER_OE, OVER_IN, OVER_IRQ, OVERRIDES };
static struct { uint64_t invert, low, high; } gpio_over[OVERRIDES];

static uint64_t gpio_override(uint64_t signal, int kind) {
    return ((signal ^ gpio_over[kind].invert) & ~gpio_over[kind].low) | gpio_over[kind].high;
}

static void gpio_read_ctrl(uint32_t pin) {
    static const uint8_t field[2][OVERRIDES] = { { 8, 12, 16, 28 }, { 12, 14, 16, 28 } };
    const uint64_t bit = 1ull << pin;
    const uint32_t function = gpio_state.pins[pin].ctrl & 0x1Fu;
    gpio_by_sio = function == GPIO_FUNC_SIO ? gpio_by_sio | bit : gpio_by_sio & ~bit;
    for (uint32_t b = 0; b < (membus_rp2350_mode ? PIO_NUM_BLOCKS : 2u); b++)
        gpio_by_pio[b] = function == GPIO_FUNC_PIO0 + b ? gpio_by_pio[b] | bit : gpio_by_pio[b] & ~bit;
    for (int kind = 0; kind < OVERRIDES; kind++) {
        uint32_t how = gpio_state.pins[pin].ctrl >> field[membus_rp2350_mode != 0][kind] & 3u;
        gpio_over[kind].invert = how == 1 ? gpio_over[kind].invert | bit : gpio_over[kind].invert & ~bit;
        gpio_over[kind].low = how == 2 ? gpio_over[kind].low | bit : gpio_over[kind].low & ~bit;
        gpio_over[kind].high = how == 3 ? gpio_over[kind].high | bit : gpio_over[kind].high & ~bit;
    }
}

/* What the chip puts on its pads, and the pads it drives. */
static uint64_t gpio_pad_out(void) { return gpio_override(gpio_signal_out(), OVER_OUT); }
static uint64_t gpio_pad_oe(void) {
    return gpio_override(gpio_signal_oe(), OVER_OE) & ~gpio_output_off & ~(uint64_t)gpio_driven_mask;
}

static void gpio_put_in(uint32_t pin, uint32_t level) {
    uint32_t *in = pin < 32 ? &gpio_state.gpio_in : &gpio_state.gpio_in_hi;
    uint32_t bit = 1u << (pin & 31u);
    *in = level ? *in | bit : *in & ~bit;
    cpu_outside++;
}

static void gpio_from_outside(uint32_t pin, uint32_t level) {
    uint64_t bit = 1ull << pin;
    gpio_given |= bit;
    gpio_outside = level ? gpio_outside | bit : gpio_outside & ~bit;
    gpio_put_in(pin, level);
}

/* The level of a pad that the chip does not drive: the one from outside, else
 * its pull. Without a pull the pad keeps its charge, as with both of them (the
 * bus keeper). On the bare core a free pin is high whatever its pull: the I2C
 * slaves attached there bring no pull-ups of a bus. */
static void gpio_undriven(uint32_t pin) {
    uint32_t pull = gpio_state.pads[pin] & (PADS_PUE | PADS_PDE);
    if (gpio_pad_oe() >> pin & 1u) return;
    if (gpio_given >> pin & 1u)
        gpio_put_in(pin, (uint32_t)(gpio_outside >> pin) & 1u);
    else if (!gpio_wired)
        gpio_put_in(pin, 1);
    else if (pull == PADS_PUE || pull == PADS_PDE)
        gpio_put_in(pin, pull == PADS_PUE);
}

/* The chip put `out` on its pads before and drove those in `oe`. The input of a
 * pad follows a new output: without that a pin left high by an earlier input
 * phase shadows the new level, and a bit-banged CS never asserts. A pad let go
 * returns to its pull or to the level from outside: without that a soft-I2C
 * master (the scan of MicroPython) sees neither its own STOP nor the ACK of a
 * slave. The same output once more changes nothing: a line that is held against
 * it stays held. */
static void gpio_outputs_changed(uint64_t out, uint64_t oe) {
    uint64_t to_out = gpio_pad_out(), to_oe = gpio_pad_oe();
    uint64_t follow = to_oe & (~oe | (out ^ to_out));
    gpio_state.gpio_in = (gpio_state.gpio_in & ~(uint32_t)follow) | (uint32_t)(to_out & follow);
    follow >>= 32;
    gpio_state.gpio_in_hi = (gpio_state.gpio_in_hi & ~(uint32_t)follow) | ((uint32_t)(to_out >> 32) & (uint32_t)follow);
    for (uint64_t let_go = oe & ~to_oe; let_go; let_go &= let_go - 1) gpio_undriven((uint32_t)__builtin_ctzll(let_go));
}

static void gpio_pad_changed(uint32_t pin) {
    const uint64_t bit = 1ull << pin, out = gpio_pad_out(), oe = gpio_pad_oe();
    uint32_t pad = gpio_state.pads[pin];
    gpio_iso = membus_rp2350_mode && (pad & PADS_ISO) ? gpio_iso | bit : gpio_iso & ~bit;
    if (gpio_iso & bit) return;
    gpio_input_on = pad & PADS_IE ? gpio_input_on | bit : gpio_input_on & ~bit;
    gpio_output_off = pad & PADS_OD ? gpio_output_off | bit : gpio_output_off & ~bit;
    gpio_outputs_changed(out, oe);
    gpio_undriven(pin);
}

/* Each core's IO_IRQ_BANK0 line as of the last check (gpio_check_irq). */
static uint8_t gpio_bank0_line[2];

void gpio_mark_driven(uint8_t pin) {
    if (pin < NUM_GPIO_PINS) gpio_driven_mask |= (1u << (uint32_t)pin);
}

void gpio_unmark_driven(uint8_t pin) {
    if (pin < NUM_GPIO_PINS) gpio_driven_mask &= ~(1u << (uint32_t)pin);
}

/* The levels of the pads, by the output where the chip drives one. */
static uint64_t gpio_pads(void) {
    uint64_t oe = gpio_pad_oe();
    return (gpio_pad_out() & oe) | ((gpio_state.gpio_in | (uint64_t)gpio_state.gpio_in_hi << 32) & ~oe);
}

/* What the SIO, the PIO and the peripherals read from them: behind the input
 * buffers, 0 while one is off, and INOVER. */
static uint64_t gpio_inputs(void) {
    uint64_t in = gpio_state.gpio_in | (uint64_t)gpio_state.gpio_in_hi << 32;
    return gpio_override(in & gpio_input_on, OVER_IN);
}

/* The RP2040 has GPIO 0-29; RP2350 mode keeps all 48 pins (the RP2350B; the
 * emulator does not tell the A package apart). */
static uint64_t gpio_exist(void) { return (1ull << (membus_rp2350_mode ? NUM_GPIO_PINS : 30)) - 1u; }

uint64_t gpio_input_levels(void) { return gpio_inputs() & gpio_exist(); }

/* What the interrupt logic takes from them: the same with IRQOVER. */
static uint64_t gpio_buffered(void) {
    return gpio_override(gpio_pads() & gpio_input_on, OVER_IRQ) & gpio_exist();
}

void gpio_set_wired(int wired) {
    gpio_wired = wired;
    for (uint32_t pin = 0; pin < NUM_GPIO_PINS; pin++) gpio_undriven(pin);
    gpio_seen = gpio_buffered();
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
    gpio_from_outside(pin, value);
    gpio_seen = (gpio_seen & ~(uint64_t)mask) | (gpio_buffered() & mask);
}

/* Initialize GPIO subsystem */
void gpio_init(void) {
    gpio_reset();
}

/* Reset GPIO to power-on defaults */
void gpio_reset(void) {
    const uint64_t input_on = gpio_input_on, output_off = gpio_output_off;
    const uint64_t given = gpio_given, outside = gpio_outside;
    const uint32_t in = gpio_effective_pins(), in_hi = gpio_state.gpio_in_hi;
    const int isolated = gpio_isolated;
    gpio_isolated = 0;
    memset(&gpio_state, 0, sizeof(gpio_state_t));
    memset(gpio_over, 0, sizeof(gpio_over));
    memset(gpio_by_pio, 0, sizeof(gpio_by_pio));
    gpio_by_sio = gpio_output_off = gpio_iso = 0;
    gpio_driven_mask = 0;
    gpio_given = gpio_outside = gpio_seen = 0;
    gpio_bank0_line[0] = gpio_bank0_line[1] = 0;

    /* No function until firmware selects one: FUNCSEL is 0x1F (RP2040
     * datasheet 2.19.6.1, RP2350 9.11.1). The pad has its pull-down, 4 mA and
     * the Schmitt trigger; its input is on in the RP2040 (0x56) except for
     * the ADC pins of version B2 (0x16), off and the pad isolated in the
     * RP2350 (0x116; 9.3 "Pads ... reset state"). All pins are inputs (OE is
     * 0) and stand at the pull-down (gpio_undriven). */
    gpio_input_on = 0;
    gpio_state.gpio_in = gpio_wired ? 0u : 0xFFFFFFFFu;
    for (uint32_t i = 0; i < NUM_GPIO_PINS; i++) {
        gpio_state.pins[i].ctrl = GPIO_FUNC_NULL;
        gpio_state.pads[i] = membus_rp2350_mode ? 0x116u : i >= 26 && i < 30 ? 0x16u : 0x56u;
        gpio_pad_changed(i);
    }
    if (isolated) {
        gpio_input_on = input_on;
        gpio_output_off = output_off;
        gpio_given = given;
        gpio_outside = outside;
        gpio_state.gpio_in = in;
        gpio_state.gpio_in_hi = in_hi;
    }
    gpio_seen = gpio_buffered();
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

/* The level bits follow what stands behind the input buffers, and a change
 * since the last check latches the bit of its edge, whatever made it: the
 * outside, an output, a pull or the buffer itself, which reads 0 while it is
 * off. The RP2040 has GPIO 0-29: the INTR3 fields of 30 and 31 are reserved
 * and read 0 (RP2040 datasheet 2.19.6.1, INTR3). None of it needs a clock: a
 * DORMANT chip hears the pins, and a sleep without CLK_SYS_IO too. */
static void gpio_refresh_levels(void) {
    uint64_t pins = gpio_buffered();
    if (membus_rp2350_mode && membus_rp2350_periph) rp2350_pins_are(membus_rp2350_periph, pins);
    uint64_t changed = pins ^ gpio_seen, exist = gpio_exist();
    gpio_seen = pins;
    for (int reg = 0; reg < 6; reg++) {
        uint32_t v = (uint32_t)(pins >> (reg * 8)) & 0xFFu;
        uint32_t c = (uint32_t)(changed >> (reg * 8)) & 0xFFu;
        uint32_t present = gpio_nibble_spread((uint32_t)(exist >> (reg * 8))) * 0xFu;
        uint32_t bits = (gpio_nibble_spread(v) * GPIO_INTR_LEVEL_HIGH) |
                        (gpio_nibble_spread(~v) * GPIO_INTR_LEVEL_LOW) |
                        (gpio_nibble_spread(c & v) * GPIO_INTR_EDGE_HIGH) |
                        (gpio_nibble_spread(c & ~v) * GPIO_INTR_EDGE_LOW);
        gpio_state.intr[reg] = ((gpio_state.intr[reg] & GPIO_INTR_EDGE_BITS) | bits) & present;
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

/* The groups of interrupt registers follow each other: from 0xF0 on with 4
 * registers each on RP2040, from 0x230 on with 6 each on RP2350. A hybrid map
 * (6 regs at RP2040 addresses) matches neither chip and silently misroutes
 * guest IRQ setup (e.g. CYW43 HOST_WAKE on pin 24: guest INTE3@0x10C landed in
 * our INTE1 on RP2040, so RX IRQs died). */
enum {
    GPIO_INTR, GPIO_PROC0_INTE, GPIO_PROC0_INTF, GPIO_PROC0_INTS,
    GPIO_PROC1_INTE, GPIO_PROC1_INTF, GPIO_PROC1_INTS,
    GPIO_DORMANT_INTE, GPIO_DORMANT_INTF, GPIO_DORMANT_INTS, GPIO_IRQ_GROUPS
};

static int gpio_irq_register(uint32_t off, int *idx) {
    uint32_t first = membus_rp2350_mode ? 0x230u : 0xF0u, regs = membus_rp2350_mode ? 6u : 4u;
    if (off < first || off >= first + GPIO_IRQ_GROUPS * regs * 4u) return -1;
    uint32_t reg = (off - first) / 4u;
    *idx = (int)(reg % regs);
    return (int)(reg / regs);
}

/* DORMANT_WAKE_INTS: events of the pins for a stopped oscillator, which no
 * processor hears of (RP2040 datasheet 2.11.5.3, RP2350 9.5) */
static uint32_t gpio_dormant_ints(int reg) {
    return (gpio_state.intr[reg] | gpio_state.dormant_intf[reg]) & gpio_state.dormant_inte[reg];
}

int gpio_wakes_dormant(void) {
    uint32_t active = 0;
    gpio_refresh_levels();
    for (int i = 0; i < 6; i++) active |= gpio_dormant_ints(i);
    return active != 0;
}

/* Compute effective pin values (what SIO_GPIO_IN would return).
 * Canonical model: a pin reads from OUT iff its OE bit is set, else
 * from IN. OE is the output-enable — OUT without OE does not drive.
 * Firmware bit-bangs CSn/RSTn via gpio_put after gpio_set_dir(OUT),
 * exactly like real silicon; the pico-eth tests do the same.
 * EXCEPTION: emulator-driven input pins (gpio_driven_mask: W5500 INTn,
 * CYW43 HOST_WAKE) always read their driven IN level — guest OE/OUT
 * state must not clobber an external device's line (see above). */
uint32_t gpio_effective_pins(void) { return (uint32_t)gpio_pads(); }

/* GPIOx_STATUS: what goes to the pad and what comes from it. OUTTOPAD 9,
 * OETOPAD 13, INFROMPAD 17, and on RP2040 the other side of the overrides,
 * OUTFROMPERI 8, OEFROMPERI 12, INTOPERI 19. The bits of the interrupt stay 0. */
static uint32_t gpio_status(uint32_t pin) {
    const uint64_t out = gpio_signal_out(), oe = gpio_signal_oe();
    uint32_t in = pin < 32 ? gpio_state.gpio_in >> pin : gpio_state.gpio_in_hi >> (pin - 32);
    in &= (uint32_t)(gpio_input_on >> pin) & 1u;
    uint32_t status = (uint32_t)(gpio_override(out, OVER_OUT) >> pin & 1u) << 9 |
                      (uint32_t)(gpio_override(oe, OVER_OE) >> pin & 1u) << 13 | in << 17;
    if (membus_rp2350_mode) return status;
    return status | (uint32_t)(out >> pin & 1u) << 8 | (uint32_t)(oe >> pin & 1u) << 12 |
           (uint32_t)gpio_input_level((uint8_t)pin) << 19;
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
                return (uint32_t)gpio_inputs();

            case SIO_GPIO_HI_IN:
                return membus_qspi_in();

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
                        return gpio_hi_in();
                }
                return 0x00000000;
        }
    }

    /* IO_BANK0 interrupt registers */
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

        int idx, kind = gpio_irq_register(base_addr - iobase, &idx);
        if (kind >= 0) {
            /* INTR and INTS show the current levels (no NVIC signal). */
            gpio_update_ints();
            switch (kind) {
            case GPIO_INTR:         return gpio_state.intr[idx];
            case GPIO_PROC0_INTE:   return gpio_state.proc0_inte[idx];
            case GPIO_PROC0_INTF:   return gpio_state.proc0_intf[idx];
            case GPIO_PROC0_INTS:   return gpio_state.proc0_ints[idx];
            case GPIO_PROC1_INTE:   return gpio_state.proc1_inte[idx];
            case GPIO_PROC1_INTF:   return gpio_state.proc1_intf[idx];
            case GPIO_PROC1_INTS:   return gpio_state.proc1_ints[idx];
            case GPIO_DORMANT_INTE: return gpio_state.dormant_inte[idx];
            case GPIO_DORMANT_INTF: return gpio_state.dormant_intf[idx];
            case GPIO_DORMANT_INTS: return gpio_dormant_ints(idx);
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
    uint32_t pads_size = membus_rp2350_mode ? 0xCCu : 0x80u;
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

/* pico-eth CSn/RSTn watch: firmware bit-bangs these via OUT with OE set
 * (gpio_set_dir OUT + gpio_put), so the effective level is the driven level.
 * pico-w6300 has them on GPIO 16 and 22. */
static void gpio_tell_boards(void) {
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
}

void gpio_pio_drives(int pio_num, uint64_t out, uint64_t oe) {
    const uint64_t pad_out = gpio_pad_out(), pad_oe = gpio_pad_oe();
    gpio_pio_out[pio_num] = out;
    gpio_pio_oe[pio_num] = oe;
    if (gpio_pad_out() == pad_out && gpio_pad_oe() == pad_oe) return;
    gpio_outputs_changed(pad_out, pad_oe);
    gpio_check_irq();
    PICOEMU_BRIDGE_GPIO();
    gpio_tell_boards();
}

void gpio_drivers(uint64_t *out, uint64_t *oe, uint64_t *isolated) {
    *out = gpio_pad_out();
    *oe = gpio_pad_oe();
    *isolated = gpio_iso;
}

/* Write to GPIO register space */
void gpio_write32(uint32_t addr, uint32_t val) {
    /* SIO GPIO registers (fast access with atomic operations) */
    if (addr >= SIO_BASE_GPIO && addr < SIO_BASE_GPIO + 0x100) {
        uint32_t old_pins = gpio_effective_pins();
        uint32_t old_out = gpio_state.gpio_out;
        const uint64_t pad_out = gpio_pad_out(), pad_oe = gpio_pad_oe();
        switch (addr) {
            case SIO_GPIO_OUT:
                gpio_state.gpio_out = val;
                break;

            case SIO_GPIO_OUT_SET:
                gpio_state.gpio_out |= val;
                break;

            case SIO_GPIO_OUT_CLR:
                gpio_state.gpio_out &= ~val;
                break;

            case SIO_GPIO_OUT_XOR:
                gpio_state.gpio_out ^= val;
                break;

            case SIO_GPIO_OE:
                gpio_state.gpio_oe = val;
                break;

            case SIO_GPIO_OE_SET:
                gpio_state.gpio_oe |= val;  /* Atomic set */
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
                }
                break;
        }
        gpio_trace_changes(old_out, gpio_state.gpio_out);
        gpio_outputs_changed(pad_out, pad_oe);
        /* The slave observer is gated on attached I2C devices, so a bare
         * board keeps no extra ACKs. */
        i2c_bb_observe(old_pins, gpio_effective_pins());
        gpio_check_irq();
        gpio_tell_boards();
        PICOEMU_BRIDGE_GPIO();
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

        int idx, kind = gpio_irq_register(base_addr - iobase, &idx);
        if (kind >= 0) {
            uint32_t *reg_ptr = NULL;
            if (kind == GPIO_PROC0_INTE && idx == 3)
                fprintf(stderr, "[GPIO-TRACE] INTE3 write 0x%08X (alias=%u pc=0x%08X)\n",
                        val, irq_alias, cpu.r[15]);
            switch (kind) {
            case GPIO_INTR: /* W1C regardless of alias; only the edge
                             * bits clear, the level bits are read-only */
                gpio_state.intr[idx] &= ~(val & GPIO_INTR_EDGE_BITS);
                break;
            case GPIO_PROC0_INTE:   reg_ptr = &gpio_state.proc0_inte[idx]; break;
            case GPIO_PROC0_INTF:   reg_ptr = &gpio_state.proc0_intf[idx]; break;
            case GPIO_PROC1_INTE:   reg_ptr = &gpio_state.proc1_inte[idx]; break;
            case GPIO_PROC1_INTF:   reg_ptr = &gpio_state.proc1_intf[idx]; break;
            case GPIO_DORMANT_INTE: reg_ptr = &gpio_state.dormant_inte[idx]; break;
            case GPIO_DORMANT_INTF: reg_ptr = &gpio_state.dormant_intf[idx]; break;
            default: break;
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
                    const uint32_t old_ctrl = *ctrl;
                    const uint64_t pad_out = gpio_pad_out(), pad_oe = gpio_pad_oe();
                    switch (ctrl_alias) {
                    case REG_ALIAS_SET_BITS: *ctrl |= val; break;
                    case REG_ALIAS_CLR_BITS: *ctrl &= ~val; break;
                    case REG_ALIAS_XOR_BITS: *ctrl ^= val; break;
                    default:                 *ctrl = val; break;
                    }
                    if (old_ctrl != *ctrl) {
                        gpio_read_ctrl(pin);
                        gpio_outputs_changed(pad_out, pad_oe);
                        gpio_check_irq();
                        if ((old_ctrl ^ *ctrl) & ~0x1Fu) pwm_input_changed((uint8_t)pin);
                    }
                    PICOEMU_BRIDGE_GPIO();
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
    uint32_t wpads_size = membus_rp2350_mode ? 0xCCu : 0x80u;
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
            gpio_check_irq();
            PICOEMU_BRIDGE_GPIO();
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

/* Helper functions for GPIO pin operations: the registers of the SIO */

void gpio_set_pin(uint8_t pin, uint8_t value) {
    if (pin >= NUM_GPIO_PINS) return;
    uint32_t *out = pin < 32 ? &gpio_state.gpio_out : &gpio_state.gpio_out_hi;
    uint32_t old = *out, bit = 1u << (pin & 31u), level = value ? old | bit : old & ~bit;
    if (level == old) return;
    const uint64_t pad_out = gpio_pad_out(), pad_oe = gpio_pad_oe();
    *out = level;
    gpio_outputs_changed(pad_out, pad_oe);
    gpio_check_irq();
    PICOEMU_BRIDGE_GPIO();
    gpio_tell_boards();
}

/* The level of the pad. */
uint8_t gpio_get_pin(uint8_t pin) {
    return pin < NUM_GPIO_PINS && (gpio_pads() >> pin & 1u);
}

/* What a peripheral or the PIO reads from the pad (gpio_inputs). */
int gpio_input_level(uint8_t pin) {
    return pin < NUM_GPIO_PINS && (gpio_inputs() >> pin & 1u);
}

/* GPIO32-47 as the SIO of the RP2350 reads them, in bits 15:0. */
uint32_t gpio_hi_in(void) {
    return (uint32_t)(gpio_inputs() >> 32) & 0xFFFFu;
}

/* A level from outside (a button, CYW43 HOST_WAKE) signals the NVIC like the
 * changes the guest makes itself. */
void gpio_set_input_pin(uint8_t pin, uint8_t value) {
    if (pin >= NUM_GPIO_PINS) return;
    gpio_from_outside(pin, value);
    gpio_check_irq();
    pwm_input_changed(pin);
}

void gpio_set_direction(uint8_t pin, uint8_t output) {
    if (pin >= NUM_GPIO_PINS) return;
    uint32_t *oe = pin < 32 ? &gpio_state.gpio_oe : &gpio_state.gpio_oe_hi;
    uint32_t old = *oe, bit = 1u << (pin & 31u), enabled = output ? old | bit : old & ~bit;
    if (enabled == old) return;
    const uint64_t pad_out = gpio_pad_out(), pad_oe = gpio_pad_oe();
    *oe = enabled;
    gpio_outputs_changed(pad_out, pad_oe);
    PICOEMU_BRIDGE_GPIO();
    gpio_check_irq();
}

void gpio_set_function(uint8_t pin, uint8_t func) {
    if (pin >= NUM_GPIO_PINS) return;

    const uint64_t pad_out = gpio_pad_out(), pad_oe = gpio_pad_oe();
    gpio_state.pins[pin].ctrl = (gpio_state.pins[pin].ctrl & ~0x1F) | (func & 0x1F);
    gpio_read_ctrl(pin);
    gpio_outputs_changed(pad_out, pad_oe);
    gpio_check_irq();
    PICOEMU_BRIDGE_GPIO();
}
