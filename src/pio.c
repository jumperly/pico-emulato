/*
 * RP2040 and RP2350 PIO (Programmable I/O) Emulation
 *
 * Full PIO implementation with instruction execution:
 * - 9 PIO instructions: JMP, WAIT, IN, OUT, PUSH, PULL, MOV, IRQ, SET, and the
 *   two moves between the RX FIFO storage and ISR / OSR of the RP2350
 * - Per-SM: ISR, OSR, X, Y scratch registers, shift counters
 * - 4-deep TX/RX FIFOs per state machine
 * - EXECCTRL wrap control, SHIFTCTRL autopush/autopull
 * - Output registers of each block, which gpio.c puts on the pins given to it
 * - Instruction memory is writable and readable
 * - Per-SM registers (CLKDIV, EXECCTRL, SHIFTCTRL, PINCTRL) are stored
 * - CTRL SM_ENABLE bits control which SMs are running
 */

#include <string.h>
#include <stdio.h>
#include "pio.h"
#include "gpio.h"
#include "cyw43.h"

/* L39: chip pin count lives in the membus (declared here to avoid pulling
 * in emulator.h, whose SIO fifo_push/pop clash with the PIO FIFO helpers) */
extern int membus_rp2350_mode;
extern uint64_t cpu_instruction_id(void);

pio_block_t pio_state[PIO_NUM_BLOCKS];

#include "nvic.h"
#include "power.h"

/* Forward declare FIFO helpers needed by pio_compute_intr */
static int fifo_full(pio_fifo_t *f);
static int fifo_empty(pio_fifo_t *f);

/*
 * Compute PIO INTR (raw interrupt status) from hardware state.
 * Bits [11:8]: SM3..SM0 IRQ flags (RP2350: [15:8], IRQ flags 7..0)
 * Bits [7:4]:  SM3..SM0 TX FIFO not full
 * Bits [3:0]:  SM3..SM0 RX FIFO not empty
 */
static uint32_t pio_compute_intr(pio_block_t *p) {
    uint32_t intr = 0;
    for (int sm = 0; sm < PIO_NUM_SM; sm++) {
        if (p->irq & (1u << sm))
            intr |= (1u << (8 + sm));
        if (!fifo_full(&p->sm[sm].tx_fifo))
            intr |= (1u << (4 + sm));
        if (!fifo_empty(&p->sm[sm].rx_fifo))
            intr |= (1u << sm);
    }
    /* RP2350 IRQ0_INTE / IRQ1_INTE expose all eight SM IRQ flags (RP2350
     * datasheet 11.1.1, changes from RP2040). */
    if (membus_rp2350_mode)
        intr |= ((p->irq >> 4) & 0xFu) << 12;
    return intr;
}

/* Writable bits of IRQ0/1_INTE and INTF: 12 on RP2040, 16 on RP2350. */
static uint32_t pio_int_mask(void) { return membus_rp2350_mode ? 0xFFFFu : 0xFFFu; }

/* RP2350 inserted RXF0_PUTGET0..RXF3_PUTGET3 (0x128-0x164) and GPIOBASE
 * (0x168) before the interrupt registers, which moved from 0x128-0x140 to
 * 0x16c-0x184 (RP2350 datasheet 11.7, list of PIO registers). Map them onto
 * the RP2040 offsets. */
static uint32_t pio_reg_offset(uint32_t offset) {
    return membus_rp2350_mode && offset > PIO_GPIOBASE ? offset - 0x44u : offset;
}

/* Check PIO interrupt conditions and signal NVIC */
int pio_irq_line(int pio_num, int n) {
    pio_block_t *p = &pio_state[pio_num];
    uint32_t intr = pio_compute_intr(p);
    return (n ? (intr & p->irq1_inte) | p->irq1_intf : (intr & p->irq0_inte) | p->irq0_intf) != 0;
}

static void pio_check_irq(int pio_num) {
    pio_block_t *p = &pio_state[pio_num];
    uint32_t intr = pio_compute_intr(p);
    if (pio_num == 2) {
        /* RP2350 PIO2_IRQ_0 / PIO2_IRQ_1 are IRQs 19 and 20 (RP2350
         * datasheet 3.2, interrupts table); they have no RP2040 number to
         * translate, and were raised as PIO1's before. */
        if ((intr & p->irq0_inte) | p->irq0_intf) nvic_signal_irq(19);
        if ((intr & p->irq1_inte) | p->irq1_intf) nvic_signal_irq(20);
        return;
    }
    if ((intr & p->irq0_inte) | p->irq0_intf)
        nvic_signal_rp2350_irq(pio_num == 0 ? IRQ_PIO0_IRQ_0 : IRQ_PIO1_IRQ_0);
    if ((intr & p->irq1_inte) | p->irq1_intf)
        nvic_signal_rp2350_irq(pio_num == 0 ? IRQ_PIO0_IRQ_1 : IRQ_PIO1_IRQ_1);
}

/* ========================================================================
 * FIFO Helpers
 * ======================================================================== */

static int fifo_push(pio_fifo_t *f, uint32_t val) {
    if (f->count >= f->capacity) return 0;
    f->data[f->wr] = val;
    f->wr = (f->wr + 1) & 7;
    f->count++;
    return 1;
}

static int fifo_pop(pio_fifo_t *f, uint32_t *val) {
    if (f->count == 0) return 0;
    *val = f->data[f->rd];
    f->rd = (f->rd + 1) & 7;
    f->count--;
    return 1;
}

static int fifo_empty(pio_fifo_t *f) { return f->count == 0; }
static int fifo_full(pio_fifo_t *f)  { return f->count >= f->capacity; }

/* Empties both. An RX FIFO with random access (FJOIN_RX_PUT, FJOIN_RX_GET) is
 * none any more: "full" and "empty" both show, and its words stay. */
static void sm_clear_fifos(pio_sm_t *s) {
    unsigned join = s->shiftctrl >> 30;
    int random = (s->shiftctrl & (PIO_SHIFTCTRL_FJOIN_RX_PUT | PIO_SHIFTCTRL_FJOIN_RX_GET)) != 0;
    s->tx_fifo.rd = s->tx_fifo.wr = s->tx_fifo.count = 0;
    s->rx_fifo.rd = s->rx_fifo.wr = s->rx_fifo.count = 0;
    s->tx_fifo.capacity = join == 0 ? 4 : join == 1 ? 8 : 0;
    s->rx_fifo.capacity = random ? 0 : join == 0 ? 4 : join == 2 ? 8 : 0;
}

/* DREQ n: PIO n / 8, TX FIFO of SM n % 4 for n % 8 < 4, else the RX FIFO;
 * RP2040 has PIO0 and PIO1 (0-15), RP2350 also PIO2 (16-23). */
int pio_dreq(unsigned request) {
    if (request >= (membus_rp2350_mode ? 24u : 16u)) return 0;
    int pio_num = (int)(request / 8), sm = (int)(request & 3);
    /* CYW43 intercept: the gSPI model is this SM's FIFO (as FSTAT reports
     * it): TX always accepts, RX has a word while the model serves one.
     * Paced DMA (the product bridge) waits on these DREQs. */
    if (cyw43.enabled && pio_num == cyw43.pio_num && sm == cyw43.pio_sm)
        return (request & 4) ? cyw43_pio_rx_ready() : 1;
    pio_sm_t *s = &pio_state[pio_num].sm[sm];
    return (request & 4) ? !fifo_empty(&s->rx_fifo) : !fifo_full(&s->tx_fifo);
}

/* ========================================================================
 * EXECCTRL / SHIFTCTRL field extraction helpers
 * ======================================================================== */

static uint8_t sm_wrap_bottom(pio_sm_t *s) {
    return (s->execctrl >> 7) & 0x1F;
}

static uint8_t sm_wrap_top(pio_sm_t *s) {
    return (s->execctrl >> 12) & 0x1F;
}

static int sm_out_shift_right(pio_sm_t *s) {
    return (s->shiftctrl >> 19) & 1;
}

static int sm_in_shift_right(pio_sm_t *s) {
    return (s->shiftctrl >> 18) & 1;
}

static int sm_autopull(pio_sm_t *s) {
    return (s->shiftctrl >> 17) & 1;
}

static int sm_autopush(pio_sm_t *s) {
    return (s->shiftctrl >> 16) & 1;
}

static uint8_t sm_pull_thresh(pio_sm_t *s) {
    uint8_t t = (s->shiftctrl >> 25) & 0x1F;
    return t == 0 ? 32 : t;
}

static uint8_t sm_push_thresh(pio_sm_t *s) {
    uint8_t t = (s->shiftctrl >> 20) & 0x1F;
    return t == 0 ? 32 : t;
}

/* PINCTRL field extraction */
static uint8_t sm_set_count(pio_sm_t *s) {
    return (s->pinctrl >> 26) & 0x07;
}

static uint8_t sm_set_base(pio_sm_t *s) {
    return (s->pinctrl >> 5) & 0x1F;
}

static uint8_t sm_out_count(pio_sm_t *s) {
    return (s->pinctrl >> 20) & 0x3F;
}

static uint8_t sm_out_base(pio_sm_t *s) {
    return (s->pinctrl >> 0) & 0x1F;
}

static uint8_t sm_in_base(const pio_sm_t *s) {
    return (s->pinctrl >> 15) & 0x1F;
}

/* ========================================================================
 * Cycles
 *
 * All state machines of all blocks work on what the last cycle left. What they
 * do to the pins and to the IRQ flags, their own or those of the block beside
 * them, counts from the next cycle on (RP2350 datasheet 11.1.1, 11.2.6 and
 * 11.2.7): `cycle` collects it, pio_commit brings it about. Between two cycles
 * its registers are those of the block and the rest is 0.
 * ======================================================================== */

typedef struct {
    uint32_t out, oe;         /* the output registers after this cycle */
    uint32_t side;            /* pins with a value from a side-set */
    uint32_t wrote;           /* state machines with an OUT, SET or MOV to pins */
    uint32_t raised, lowered; /* IRQ flags */
} pio_cycle_t;

static pio_cycle_t cycle[PIO_NUM_BLOCKS];

/* The FIFOs before the last instruction that a processor wrote to SMx_INSTR. A
 * load right behind that store comes too early to see what the instruction did.
 * The loop of pio_sm_drain_tx_fifo() in the pico-sdk is such a pair, and with
 * autopull it leaves an empty OSR only by the "out null, 32" that it runs once
 * more than there are words: without it pio/i2c of pico-examples would execute
 * a word of the OSR after each address that nobody answers. */
static struct {
    int pio_num; /* -1: none yet */
    uint32_t fstat, flevel;
    uint64_t by; /* the instruction of the processor */
} instr_store;

static int pio_blocks(void) { return membus_rp2350_mode ? PIO_NUM_BLOCKS : 2; }

/* The next or (-1) the previous block; the last one comes before the first. */
static int pio_beside(int b, int step) { return (b + step + pio_blocks()) % pio_blocks(); }

/* A block without a clock keeps its machines where they are. */
static int pio_stands(int b) { return (power_stopped & POWER_PIO(b)) != 0; }

/* Counts what a state machine may see besides itself: a register, a FIFO, an
 * IRQ flag, the pins a block drives, the levels at the inputs. */
static uint32_t pio_epoch = 1;

void pio_touch(void) {
    if (++pio_epoch == 0) pio_epoch = 1;
}

/* The levels at the inputs of the GPIOs as the machines see them in this cycle.
 * They stay as they are for the time without pio_step, which ends when they
 * change (pio_quiet_cycles). */
static uint64_t pio_levels;

static void pio_look(void) {
    uint64_t levels = gpio_input_levels();
    if (levels == pio_levels) return;
    pio_levels = levels;
    pio_touch();
}

/* The state machines with something to do in a cycle: those that are enabled,
 * that have an instruction of the system or that hold pins by OUT_STICKY. They
 * are counted when a register changes them; one that is done with its
 * instruction meanwhile does no harm. */
static uint32_t pio_awake[PIO_NUM_BLOCKS], pio_any_awake;

static void pio_wake(void) {
    pio_any_awake = 0;
    for (int b = 0; b < pio_blocks(); b++) {
        const pio_block_t *p = &pio_state[b];
        pio_awake[b] = p->ctrl;
        for (int sm = 0; sm < PIO_NUM_SM; sm++)
            if (p->sm[sm].exec_pending || p->sm[sm].held_mask) pio_awake[b] |= 1u << sm;
        pio_any_awake |= pio_awake[b];
    }
}

static void pio_drive(int b) {
    const pio_block_t *p = &pio_state[b];
    gpio_pio_drives(b, (uint64_t)p->out << p->gpio_base, (uint64_t)p->oe << p->gpio_base);
}

static void pio_commit(void) {
    int moved = 0;
    for (int b = 0; b < pio_blocks(); b++) {
        pio_block_t *p = &pio_state[b];
        pio_cycle_t *c = &cycle[b];
        if (c->raised | c->lowered) {
            /* "When a flag is both set and cleared on the same cycle, the set
             * takes precedence and the clear is ignored" (RP2350 datasheet
             * 11.2.8). */
            uint32_t irq = pio_stands(b) ? p->irq : (p->irq & ~c->lowered) | c->raised;
            if (irq != p->irq) pio_touch();
            p->irq = irq;
            c->raised = c->lowered = 0;
        }
        if (c->out != p->out || c->oe != p->oe) {
            /* A clock from a side-set goes before the data that change with it:
             * the circuit sees one pin after the other. */
            p->out = (p->out & ~c->side) | (c->out & c->side);
            p->oe = (p->oe & ~c->side) | (c->oe & c->side);
            if (c->side) pio_drive(b);
            p->out = c->out;
            p->oe = c->oe;
            pio_drive(b);
            moved = 1;
        }
        c->side = c->wrote = 0;
    }
    if (moved) {
        pio_levels = gpio_input_levels();
        pio_touch();
    }
    for (int b = 0; b < pio_blocks(); b++) {
        const pio_block_t *p = &pio_state[b];
        if ((p->irq0_inte | p->irq0_intf | p->irq1_inte | p->irq1_intf) && !pio_stands(b)) pio_check_irq(b);
    }
}

/* ========================================================================
 * Pins: a block numbers its 32 GPIOs from GPIOBASE, and a group of pins goes on
 * at 0 after 31 (RP2040 datasheet 3.5.6, RP2350 11.5.6)
 * ======================================================================== */

static uint32_t pins_up(uint32_t val, uint32_t base) { return base ? val << base | val >> (32u - base) : val; }
static uint32_t pins_down(uint32_t val, uint32_t base) { return base ? val >> base | val << (32u - base) : val; }
static uint32_t pins_mask(uint32_t base, uint32_t count) { return pins_up(count < 32 ? (1u << count) - 1u : ~0u, base); }

static uint32_t pio_inputs(int b) { return (uint32_t)(pio_levels >> pio_state[b].gpio_base); }

/* 1 when a write of `val` to these pins leaves them as they stand. */
static int pins_stand(int b, uint32_t base, uint32_t count, uint32_t val, int dirs) {
    uint32_t now = dirs ? pio_state[b].oe : pio_state[b].out;
    return !((now ^ pins_up(val, base)) & pins_mask(base, count));
}

/* The IN-mapped pins; IN_COUNT of the RP2350 hides those above it. */
static uint32_t sm_in_pins(int b, const pio_sm_t *s) {
    uint32_t count = membus_rp2350_mode ? s->shiftctrl & 0x1F : 0;
    return pins_down(pio_inputs(b), sm_in_base(s)) & (count ? (1u << count) - 1u : ~0u);
}

/* Machines are taken by their numbers and each writes its side-set last, so
 * what stands here in the end is the write with precedence (11.5.6.1). */
static void pins_write(int b, uint32_t mask, uint32_t value, int dirs, int side) {
    pio_cycle_t *c = &cycle[b];
    uint32_t *reg = dirs ? &c->oe : &c->out;
    *reg = (*reg & ~mask) | (value & mask);
    c->side = side ? c->side | mask : c->side & ~mask;
}

/* OUT, SET and MOV to pins. OUT_STICKY asserts the last one again in every
 * cycle (sm_hold). */
static void sm_write_pins(int b, int sm, pio_sm_t *s, uint32_t base, uint32_t count, uint32_t val, int dirs) {
    uint32_t mask = pins_mask(base, count), value = pins_up(val, base);
    pins_write(b, mask, value, dirs, 0);
    cycle[b].wrote |= 1u << sm;
    if (!(s->execctrl & PIO_EXECCTRL_OUT_STICKY)) return;
    s->held_mask = mask;
    s->held_value = value;
    s->held_dirs = (uint8_t)dirs;
}

/* With INLINE_OUT_EN a bit of the data of an OUT enables its write; one that is
 * not enabled ends what OUT_STICKY holds. */
static void sm_out_pins(int b, int sm, pio_sm_t *s, uint32_t data, int dirs) {
    if ((s->execctrl & PIO_EXECCTRL_INLINE_OUT_EN) && !(data >> ((s->execctrl >> 19) & 0x1F) & 1u)) s->held_mask = 0;
    else sm_write_pins(b, sm, s, sm_out_base(s), sm_out_count(s), data, dirs);
}

static void sm_hold(int b, int sm, const pio_sm_t *s) {
    if (s->held_mask && (s->execctrl & PIO_EXECCTRL_OUT_STICKY) && !(cycle[b].wrote >> sm & 1u))
        pins_write(b, s->held_mask, s->held_value, s->held_dirs, 0);
}

/* 1 while what OUT_STICKY asserts is not what stands on the pins. */
static int pio_holds_other_levels(int b) {
    const pio_block_t *p = &pio_state[b];
    uint32_t out = p->out, oe = p->oe;
    for (int sm = 0; sm < PIO_NUM_SM; sm++) {
        const pio_sm_t *s = &p->sm[sm];
        if (!s->held_mask || !(s->execctrl & PIO_EXECCTRL_OUT_STICKY)) continue;
        uint32_t *reg = s->held_dirs ? &oe : &out;
        *reg = (*reg & ~s->held_mask) | (s->held_value & s->held_mask);
    }
    return out != p->out || oe != p->oe;
}

/* The delay / side-set field of an instruction (bits [12:8]). Layout per
 * RP2040 datasheet: optional side-set (EXECCTRL.SIDE_EN): [4]=enable,
 * data=[3:4-N], delay=[3-N:0]; otherwise data=[4:5-N], delay=[4-N:0]. N clamps
 * to 5. Side-set writes `count` pins (or pindirs with SIDE_PINDIR) every
 * instruction that carries it; delay burns that many extra cycles afterwards. */
typedef struct { uint8_t delay, count, data; } sm_side_t;

static sm_side_t sm_side(const pio_sm_t *s, uint16_t instr) {
    int ss_count = (s->pinctrl >> 29) & 0x07;
    if (ss_count > 5) ss_count = 5;
    uint8_t ds = (instr >> 8) & 0x1F;
    sm_side_t side = { ds, 0, 0 };
    if (ss_count > 0) {
        side.delay = ds & ((1u << (5 - ss_count)) - 1);
        if (!((s->execctrl >> 30) & 1)) {
            side.count = (uint8_t)ss_count;
            side.data = (ds >> (5 - ss_count)) & ((1u << ss_count) - 1);
        } else if (ds & 0x10) {
            int n = ss_count - 1; /* SDK count includes optional enable bit */
            side.count = (uint8_t)n;
            side.data = (ds >> (4 - n)) & ((1u << n) - 1);
        }
    }
    return side;
}

static uint8_t sm_side_base(const pio_sm_t *s) { return (s->pinctrl >> 10) & 0x1F; }
static int sm_side_dirs(const pio_sm_t *s) { return (s->execctrl >> 29) & 1; }

/* ========================================================================
 * PIO Instruction Execution
 * ======================================================================== */

static void sm_advance_pc(pio_sm_t *s) {
    if (s->pc == sm_wrap_top(s))
        s->pc = sm_wrap_bottom(s);
    else
        s->pc = (s->pc + 1) & 0x1F;
}

/* The block and the number of the flag that an "irq" or a "wait irq" names: an
 * own one, with "rel" by the number of the state machine, or on the RP2350 one
 * of the previous or the next block. */
static uint32_t sm_irq_flag(int *b, int sm, uint8_t index) {
    if (membus_rp2350_mode && (index & 0x08)) *b = pio_beside(*b, index & 0x10 ? 1 : -1);
    else if (index & 0x10) return (index & 4u) | ((index + (uint32_t)sm) & 3u);
    return index & 7u;
}

/* The level a WAIT for a pin looks at: a GPIO, an IN-mapped pin or (RP2350) one
 * of the four from JMP_PIN on. */
static uint32_t sm_wait_level(int b, const pio_sm_t *s, uint8_t arg) {
    uint32_t pins, pin = arg & 0x1F;
    switch ((arg >> 5) & 3) {
    case 0: pins = pio_inputs(b); break;
    case 1: pins = sm_in_pins(b, s); break;
    default: pins = pio_inputs(b); pin = (((s->execctrl >> 24) & 0x1F) + (pin & 3u)) & 0x1F; break;
    }
    return pins >> pin & 1u;
}

/* MOV x, STATUS: all ones when a FIFO holds less than N words, or while an IRQ
 * flag of this, the previous or the next block is up (RP2350). */
static uint32_t sm_status(int b, const pio_sm_t *s) {
    uint32_t what = membus_rp2350_mode ? (s->execctrl >> 5) & 3u : (s->execctrl >> 4) & 1u;
    uint32_t n = s->execctrl & (membus_rp2350_mode ? 0x1Fu : 0xFu);
    int yes = 0;
    if (what == 0) yes = s->tx_fifo.count < n;
    else if (what == 1) yes = s->rx_fifo.count < n;
    else if (what == 2 && n < 24) yes = pio_state[n < 8 ? b : pio_beside(b, n < 16 ? -1 : 1)].irq >> (n & 7u) & 1u;
    return yes ? ~0u : 0u;
}

static uint32_t reversed(uint32_t v) {
    v = (v >> 1 & 0x55555555u) | (v & 0x55555555u) << 1;
    v = (v >> 2 & 0x33333333u) | (v & 0x33333333u) << 2;
    v = (v >> 4 & 0x0F0F0F0Fu) | (v & 0x0F0F0F0Fu) << 4;
    return v >> 24 | (v >> 8 & 0xFF00u) | (v & 0xFF00u) << 8 | v << 24;
}

/* OUT EXEC and MOV EXEC: "On the next cycle, the state machine remembers it must
 * execute from this latch rather than the instruction memory" (RP2350 datasheet
 * 11.5.7). */
static void sm_latch(pio_sm_t *s, uint32_t instr) {
    s->latch = (uint16_t)instr;
    s->latched = 1;
}

static int sm_is_exec(uint16_t instr) {
    unsigned op = instr >> 13, dest = (instr >> 5) & 7;
    return (op == PIO_OP_OUT && dest == 7) || (op == PIO_OP_MOV && dest == 4);
}

/* The next `bits` that leave the OSR */
static uint32_t sm_out_data(pio_sm_t *s, uint32_t bits) {
    if (!sm_out_shift_right(s)) return s->osr >> (32u - bits);
    return bits < 32 ? s->osr & ((1u << bits) - 1u) : s->osr;
}

/* What a MOV brings to its destination */
static uint32_t sm_mov_data(int b, const pio_sm_t *s, uint8_t arg) {
    uint32_t val = 0;
    switch (arg & 0x07) {
    case 0: val = sm_in_pins(b, s); break;  /* PINS */
    case 1: val = s->x; break;
    case 2: val = s->y; break;
    case 3: val = 0; break;                 /* NULL */
    case 5: val = sm_status(b, s); break;   /* STATUS */
    case 6: val = s->isr; break;
    case 7: val = s->osr; break;
    default: break;
    }
    switch ((arg >> 3) & 0x03) {
    case 1: return ~val;           /* Invert */
    case 2: return reversed(val);  /* Bit-reverse */
    default: return val;
    }
}

/* RP2350: the word of the RX FIFO storage that a MOV between it and ISR or OSR
 * names, by [1:0] or by Y */
static uint32_t *sm_entry(pio_sm_t *s, uint8_t arg) { return &s->rx_fifo.data[(arg & 0x08 ? arg : s->y) & 3u]; }

/* What `instr` does besides its side-set, to the state machine `s`: number `sm`
 * of block `b`, or a copy of it (sm_ahead). Sets `stalled` when it has to wait,
 * and else returns whether PC goes on to the next instruction. */
static int sm_operate(int b, int sm, pio_sm_t *s, uint16_t instr) {
    pio_block_t *p = &pio_state[b];
    uint8_t arg = instr & 0xFF;  /* Lower 8 bits */

    switch (instr >> 13) {

    /* ----------------------------------------------------------------
     * JMP: condition, address
     * [7:5] = condition, [4:0] = address
     * ---------------------------------------------------------------- */
    case PIO_OP_JMP: {
        int take = 0;
        switch (arg >> 5) {
        case 0: take = 1; break;                    /* always */
        case 1: take = (s->x == 0); break;          /* !X (X is zero) */
        case 2: take = (s->x != 0); s->x--; break;  /* X-- (post-decrement, jump if nonzero before) */
        case 3: take = (s->y == 0); break;          /* !Y */
        case 4: take = (s->y != 0); s->y--; break;  /* Y-- */
        case 5: take = (s->x != s->y); break;       /* X!=Y */
        case 6: take = pio_inputs(b) >> ((s->execctrl >> 24) & 0x1F) & 1u; break; /* PIN: JMP_PIN */
        case 7: take = (s->osr_count < sm_pull_thresh(s)); break; /* !OSRE (OSR not empty) */
        }
        if (!take) return 1;
        s->pc = arg & 0x1F;
        return 0;
    }

    /* ----------------------------------------------------------------
     * WAIT: polarity, source, index
     * [7] = polarity, [6:5] = source, [4:0] = index
     * ---------------------------------------------------------------- */
    case PIO_OP_WAIT: {
        uint32_t polarity = (arg >> 7) & 1, source = (arg >> 5) & 3;
        if (source == 2) {
            int whose = b;
            uint32_t flag = sm_irq_flag(&whose, sm, arg & 0x1F);
            if ((pio_state[whose].irq >> flag & 1u) != polarity) s->stalled = 1;
            else if (polarity) cycle[whose].lowered |= 1u << flag; /* taken */
        } else if (source == 3 && !membus_rp2350_mode) {
            /* reserved */
        } else if (sm_wait_level(b, s, arg) != polarity) {
            s->stalled = 1;
        }
        break;
    }

    /* ----------------------------------------------------------------
     * IN: source, bit_count
     * [7:5] = source, [4:0] = bit_count (0 means 32)
     * ---------------------------------------------------------------- */
    case PIO_OP_IN: {
        uint8_t bit_count = arg & 0x1F;
        if (bit_count == 0) bit_count = 32;

        /* A full RX FIFO stalls IN before committing the shift, so a
         * retry does not shift the same bits twice or lose a word. */
        if (sm_autopush(s) && s->isr_count + bit_count >= sm_push_thresh(s) && fifo_full(&s->rx_fifo)) {
            p->fdebug |= 1u << sm;
            s->stalled = 1;
            break;
        }
        uint32_t data = 0;
        switch (arg >> 5) {
        case 0: data = sm_in_pins(b, s); break;  /* PINS */
        case 1: data = s->x; break;              /* X */
        case 2: data = s->y; break;              /* Y */
        case 3: data = 0; break;                 /* NULL (zeros) */
        case 6: data = s->isr; break;            /* ISR */
        case 7: data = s->osr; break;            /* OSR */
        default: break;
        }

        /* Mask to bit_count bits */
        if (bit_count < 32) data &= (1u << bit_count) - 1;

        /* Shift into ISR */
        if (bit_count == 32) {
            s->isr = data;
        } else if (sm_in_shift_right(s)) {
            s->isr >>= bit_count;
            s->isr |= data << (32 - bit_count);
        } else {
            s->isr <<= bit_count;
            s->isr |= data;
        }
        s->isr_count += bit_count;
        if (s->isr_count > 32) s->isr_count = 32;

        /* Autopush check */
        if (sm_autopush(s) && s->isr_count >= sm_push_thresh(s)) {
            if (fifo_push(&s->rx_fifo, s->isr)) {
                s->isr = 0;
                s->isr_count = 0;
            }
        }
        break;
    }

    /* ----------------------------------------------------------------
     * OUT: destination, bit_count
     * [7:5] = destination, [4:0] = bit_count (0 means 32)
     * ---------------------------------------------------------------- */
    case PIO_OP_OUT: {
        uint8_t dest = arg >> 5;
        uint8_t bit_count = arg & 0x1F;
        if (bit_count == 0) bit_count = 32;

        /* An empty OSR gets its word at the end of this cycle (sm_refill): "it
         * cannot fill an empty OSR and OUT it on the same cycle" (RP2350
         * datasheet 11.5.4.2). */
        if (sm_autopull(s) && s->osr_count >= sm_pull_thresh(s)) {
            if (fifo_empty(&s->tx_fifo)) p->fdebug |= 1u << (24 + sm);
            s->stalled = 1;
            break;
        }

        uint32_t data = sm_out_data(s, bit_count);
        if (bit_count == 32) s->osr = 0;
        else if (sm_out_shift_right(s)) s->osr >>= bit_count;
        else s->osr <<= bit_count;
        s->osr_count = s->osr_count + bit_count > 32 ? 32 : s->osr_count + bit_count;

        /* Route data to destination */
        switch (dest) {
        case 0: sm_out_pins(b, sm, s, data, 0); break;  /* PINS */
        case 1: s->x = data; break;
        case 2: s->y = data; break;
        case 3: /* NULL (discard) */ break;
        case 4: sm_out_pins(b, sm, s, data, 1); break;  /* PINDIRS */
        case 5: s->pc = data & 0x1F; return 0;          /* PC */
        case 6: s->isr = data; s->isr_count = bit_count; break;
        case 7: sm_latch(s, data); break;               /* EXEC */
        }
        break;
    }

    /* ----------------------------------------------------------------
     * PUSH / PULL
     * [7] = 0 for PUSH, 1 for PULL
     * [6] = if_full/if_empty flag
     * [5] = block flag
     * RP2350, [4] = 1: the ISR to an entry of the RX FIFO storage ([7] = 0), or
     * an entry to the OSR; [3] = by [1:0], else by Y
     * ---------------------------------------------------------------- */
    case PIO_OP_PUSH_PULL: {
        int is_pull = (arg >> 7) & 1;
        int ife = (arg >> 6) & 1;   /* if_full (push) / if_empty (pull) */
        int block = (arg >> 5) & 1;

        if (membus_rp2350_mode && (arg & 0x10)) {
            uint32_t *entry = sm_entry(s, arg);
            if (!is_pull) {
                if (s->shiftctrl & PIO_SHIFTCTRL_FJOIN_RX_PUT) *entry = s->isr;
            } else if (s->shiftctrl & PIO_SHIFTCTRL_FJOIN_RX_GET) {
                s->osr = *entry;
                s->osr_count = 0;
            }
        } else if (is_pull) {
            /* PULL: TX FIFO → OSR. With autopull "any PULL instruction is a
             * no-op when the OSR is full" (RP2350 datasheet 11.4.7.2). */
            if ((ife || sm_autopull(s)) && s->osr_count < sm_pull_thresh(s)) {
                /* if_empty: only pull if OSR is empty (shift count reached threshold) */
                break;
            }
            uint32_t val;
            if (fifo_pop(&s->tx_fifo, &val)) {
                s->osr = val;
                s->osr_count = 0;
            } else if (block) {
                p->fdebug |= 1u << (24 + sm);
                s->stalled = 1;
            } else {
                /* Non-blocking: copy X to OSR */
                s->osr = s->x;
                s->osr_count = 0;
            }
        } else {
            /* PUSH: ISR → RX FIFO */
            if (ife && s->isr_count < sm_push_thresh(s)) {
                /* if_full: only push if ISR is full (reached threshold) */
                break;
            }
            /* A full FIFO: wait, or lose the word */
            if (!fifo_push(&s->rx_fifo, s->isr)) {
                p->fdebug |= 1u << sm;
                if (block) { s->stalled = 1; break; }
            }
            s->isr = 0;
            s->isr_count = 0;
        }
        break;
    }

    /* ----------------------------------------------------------------
     * MOV: destination, op, source
     * [7:5] = destination, [4:3] = operation, [2:0] = source
     * ---------------------------------------------------------------- */
    case PIO_OP_MOV: {
        uint32_t val = sm_mov_data(b, s, arg);

        /* Write destination */
        switch (arg >> 5) {
        case 0: sm_write_pins(b, sm, s, sm_out_base(s), sm_out_count(s), val, 0); break;  /* PINS */
        case 1: s->x = val; break;
        case 2: s->y = val; break;
        case 3: /* PINDIRS, RP2350 only */
            if (membus_rp2350_mode) sm_write_pins(b, sm, s, sm_out_base(s), sm_out_count(s), val, 1);
            break;
        case 4: sm_latch(s, val); break;        /* EXEC */
        case 5: s->pc = val & 0x1F; return 0;   /* PC */
        case 6: s->isr = val; s->isr_count = 0; break;
        case 7: s->osr = val; s->osr_count = 0; break;
        }
        break;
    }

    /* ----------------------------------------------------------------
     * IRQ: clear, wait, index
     * [7] = unused, [6] = clear, [5] = wait, [4:0] = index
     * ---------------------------------------------------------------- */
    case PIO_OP_IRQ: {
        int whose = b;
        uint32_t flag = 1u << sm_irq_flag(&whose, sm, arg & 0x1F);
        if (arg & 0x40) {
            cycle[whose].lowered |= flag;
        } else if (!(arg & 0x20)) {
            cycle[whose].raised |= flag;
        } else if (!s->irq_waiting) {
            /* Up in this cycle, and from the next one on until it is lowered */
            cycle[whose].raised |= flag;
            s->irq_waiting = 1;
            s->stalled = 1;
        } else if (pio_state[whose].irq & flag) {
            s->stalled = 1;
        } else {
            s->irq_waiting = 0;
        }
        break;
    }

    /* ----------------------------------------------------------------
     * SET: destination, data
     * [7:5] = destination, [4:0] = data (5-bit immediate)
     * ---------------------------------------------------------------- */
    case PIO_OP_SET: {
        uint32_t data = arg & 0x1F;
        switch (arg >> 5) {
        case 0: sm_write_pins(b, sm, s, sm_set_base(s), sm_set_count(s), data, 0); break;  /* PINS */
        case 1: s->x = data; break;
        case 2: s->y = data; break;
        case 4: sm_write_pins(b, sm, s, sm_set_base(s), sm_set_count(s), data, 1); break;  /* PINDIRS */
        default: break;
        }
        break;
    }

    } /* switch opcode */

    return !s->stalled;
}

/* "An autopull can therefore occur at any point between two OUTs, depending on
 * when the data arrives in the FIFO" (RP2350 datasheet 11.5.4.2): at the end of
 * every cycle of the state machine. */
static int sm_refill_is_due(pio_sm_t *s) {
    return sm_autopull(s) && s->osr_count >= sm_pull_thresh(s) && !fifo_empty(&s->tx_fifo);
}

static void sm_refill(pio_sm_t *s) {
    if (!sm_refill_is_due(s)) return;
    fifo_pop(&s->tx_fifo, &s->osr);
    s->osr_count = 0;
}

/* One cycle of a state machine with an instruction of its program, with one
 * that OUT EXEC or MOV EXEC left in the latch, or with one that the system wrote
 * to SMx_INSTR. */
typedef enum { FROM_PROGRAM, FROM_LATCH, FROM_SYSTEM } sm_source_t;

static void sm_run(int b, int sm, uint16_t instr, sm_source_t from) {
    pio_sm_t *s = &pio_state[b].sm[sm];
    const sm_side_t side = sm_side(s, instr);
    const uint8_t words = s->tx_fifo.count, waiting = s->irq_waiting;
    if (from == FROM_LATCH) s->latched = 0; /* it may leave another one there */
    s->stalled = 0;
    int next = sm_operate(b, sm, s, instr);
    sm_refill(s);
    sm_hold(b, sm, s);
    const uint32_t base = sm_side_base(s), side_mask = pins_mask(base, side.count), side_value = pins_up(side.data, base);
    if (side_mask) pins_write(b, side_mask, side_value, sm_side_dirs(s), 1);
    if (s->stalled) {
        /* The next cycles repeat this one until something outside changes,
         * unless it did more than wait: got a word into the OSR, raised the
         * flag of an "irq wait". */
        if (s->tx_fifo.count == words && s->irq_waiting == waiting) {
            s->settled = pio_epoch;
            s->again_mask = side_mask;
            s->again = side_value;
        }
        s->latched = from == FROM_LATCH; /* the system's instruction takes the latch */
        return;
    }
    if (from == FROM_SYSTEM) {
        /* "Delay cycles are ignored on instructions written to the INSTR
         * register", and PC stays unless they are jumps. */
        s->exec_pending = 0;
        return;
    }
    s->delay_count = sm_is_exec(instr) ? 0 : side.delay;
    if (next && from == FROM_PROGRAM) sm_advance_pc(s);
}

void pio_sm_exec(int pio_num, int sm_num, uint16_t instr) {
    pio_look();
    sm_run(pio_num, sm_num, instr, FROM_PROGRAM);
    pio_commit();
}

/* ========================================================================
 * Clock dividers "are free-running, so once started, their output (including
 * fractional jitter) is completely determined by the integer/fractional divisor
 * configured in SMx_CLKDIV" (RP2350 datasheet 11.7, CTRL). SM_ENABLE and
 * SM_RESTART do not touch them.
 * ======================================================================== */

/* The divider of a state machine in 1/256 of a system cycle (INT = 0 is
 * 65536). */
static uint32_t sm_clock_divisor(const pio_sm_t *s) {
    uint32_t clk_int = (s->clkdiv >> 16) & 0xFFFF;
    return ((clk_int ? clk_int : 65536u) << 8) | ((s->clkdiv >> 8) & 0xFF);
}

/* Takes the divider through `cycles` and returns the ticks among them. */
static uint64_t sm_clock(pio_sm_t *s, uint64_t cycles) {
    int64_t divisor = sm_clock_divisor(s), sum = s->clk_frac_acc + (int64_t)cycles * 256;
    int64_t ticks = sum > 0 ? sum / divisor : 0;
    s->clk_frac_acc = (int32_t)(sum - ticks * divisor);
    return (uint64_t)ticks;
}

/* CLKDIV_RESTART: "from an initial phase of 0", which is a tick in the next
 * cycle (figures 54 to 56). */
static void sm_clock_restart(const pio_block_t *p, pio_sm_t *s) {
    s->clk_frac_acc = (int32_t)sm_clock_divisor(s) - 1;
    s->clock_at = p->cycles;
}

/* The divider of a disabled machine up to now */
static void sm_clock_now(const pio_block_t *p, pio_sm_t *s) {
    sm_clock(s, p->cycles - s->clock_at);
    s->clock_at = p->cycles;
}

/* ========================================================================
 * Rest: time without pio_step
 *
 * A state machine held at its instruction (an empty or a full FIFO, a "wait"
 * whose condition is not met) repeats it on every tick of its clock with the
 * same result, until something outside it changes: a register of the block, a
 * FIFO, an IRQ flag, an output or an input pin. `pio_epoch` counts these
 * changes. A machine whose last repeat changed nothing has "settled".
 *
 * A running machine has ticks that nobody but itself notices as well: delay
 * cycles, "jmp x--" to itself, the count of a PWM program, a quadrature
 * decoder that finds its pins as they were, a level written to a pin that has
 * it. sm_ahead finds them before they come (`quiet` ticks), the rounds of a
 * loop at once.
 *
 * The run loop passes the time that is quiet for every machine
 * (pio_quiet_cycles) without pio_step: `pio_rest` counts the cycles the
 * machines and their clock dividers have to catch up.
 * ======================================================================== */

static uint64_t pio_rest_cycles;

void pio_rest(uint64_t cycles) { pio_rest_cycles += cycles; }

/* The state machine the CYW43 model took over as the gSPI bus of the chip. */
static int pio_is_gspi(int pio_num, int sm) {
    return cyw43.enabled && pio_num == cyw43.pio_num && sm == cyw43.pio_sm;
}

/* 1 when `instr`, with the machine as it stands, changes nothing but the
 * registers of the machine: number `sm` of block `b` or a copy of it. */
static int sm_is_private(int b, int sm, pio_sm_t *s, uint16_t instr) {
    const sm_side_t side = sm_side(s, instr);
    if (side.count && !pins_stand(b, sm_side_base(s), side.count, side.data, sm_side_dirs(s))) return 0;
    const unsigned dest = (instr >> 5) & 7, bits = instr & 0x1F ? instr & 0x1F : 32;
    const int sticky = (s->execctrl & PIO_EXECCTRL_OUT_STICKY) != 0;
    switch (instr >> 13) {
    case PIO_OP_JMP:
        return 1;
    case PIO_OP_WAIT: /* one that is over already, and takes no flag */
        if ((dest & 3) == 2) {
            int whose = b;
            uint32_t flag = sm_irq_flag(&whose, sm, instr & 0x1F);
            return !((instr >> 7 & 1u) | (pio_state[whose].irq >> flag & 1u));
        }
        return ((dest & 3) == 3 && !membus_rp2350_mode) || sm_wait_level(b, s, instr & 0xFF) == (instr >> 7 & 1u);
    case PIO_OP_IN:
        return !(sm_autopush(s) && s->isr_count + bits >= sm_push_thresh(s));
    case PIO_OP_OUT:
        if (dest == 7) return 0; /* EXEC */
        if (sm_autopull(s) && !(s->osr_count < sm_pull_thresh(s) &&
                                (s->osr_count + bits < sm_pull_thresh(s) || fifo_empty(&s->tx_fifo)))) return 0;
        if (dest != 0 && dest != 4) return 1;
        return !sticky && !(s->execctrl & PIO_EXECCTRL_INLINE_OUT_EN) &&
               pins_stand(b, sm_out_base(s), sm_out_count(s), sm_out_data(s, bits), dest == 4);
    case PIO_OP_PUSH_PULL:
        if (membus_rp2350_mode && (instr & 0x10)) return 1; /* registers of the RX FIFO */
        if (instr & 0x80) /* a PULL that is none, or takes X from an empty FIFO */
            return (((instr & 0x40) || sm_autopull(s)) && s->osr_count < sm_pull_thresh(s)) ||
                   (!(instr & 0x20) && fifo_empty(&s->tx_fifo));
        /* A PUSH that is none, or loses a word more to a full FIFO */
        return ((instr & 0x40) && s->isr_count < sm_push_thresh(s)) ||
               (!(instr & 0x20) && fifo_full(&s->rx_fifo) && (pio_state[b].fdebug >> sm & 1u));
    case PIO_OP_MOV:
        if (dest == 4) return 0; /* EXEC */
        if (dest != 0 && !(dest == 3 && membus_rp2350_mode)) return 1;
        return !sticky && pins_stand(b, sm_out_base(s), sm_out_count(s), sm_mov_data(b, s, instr & 0xFF), dest == 3);
    case PIO_OP_SET:
        if (dest != 0 && dest != 4) return 1;
        return !sticky && pins_stand(b, sm_set_base(s), sm_set_count(s), instr & 0x1F, dest == 4);
    default:
        return 0;
    }
}

/* 1 for an instruction that leaves the registers alone, or takes one from x or
 * y, and does the same whatever they are: what a loop that counts consists of. */
static int sm_only_counts(uint16_t instr) {
    unsigned op = instr >> 13, dest = (instr >> 5) & 7;
    return op == PIO_OP_JMP || op == PIO_OP_WAIT || (instr & 0xE0FFu) == 0xA042u /* nop */ ||
           (op == PIO_OP_SET && (dest == 0 || dest == 4));
}

/* Where a machine stands in its program */
typedef struct {
    uint32_t x, y, isr, osr, at; /* its registers in tick `at` */
    uint8_t pc, isr_count, osr_count, delay_count;
} sm_place_t;

static sm_place_t sm_place(const pio_sm_t *s, uint32_t at) {
    return (sm_place_t){ s->x, s->y, s->isr, s->osr, at, s->pc, s->isr_count, s->osr_count, s->delay_count };
}

static int sm_is_at(const pio_sm_t *s, const sm_place_t *place) {
    return s->pc == place->pc && s->x == place->x && s->y == place->y && s->isr == place->isr && s->osr == place->osr &&
           s->isr_count == place->isr_count && s->osr_count == place->osr_count && s->delay_count == place->delay_count;
}

/* Takes `s`, state machine `sm` of block `b` or a copy of it, through up to
 * `most` ticks in which it is on its own, and returns their number: when it is
 * less, the next tick is for pio_step (or worth another look). `known` ticks
 * have been looked at before.
 *
 * A machine that comes to a place where it has been goes round for ever. And a
 * loop that only counts, back at the same jump with x or y one less, takes the
 * same way again until the count meets 0, or the other register if the loop
 * compares them. */
static uint32_t sm_ahead(int b, int sm, pio_sm_t *s, uint32_t most, int known) {
    int look = 96, compares = 0, loop = -1; /* the round began with this jump */
    uint32_t t = 0, x = 0, y = 0, began = 0, turns = 0;
    sm_place_t place = { 0 }; /* of the last turn but 1, 2, 4, 8, ... */
    if (!known && (s->latched || sm_refill_is_due(s))) return 0;
    while (t < most) {
        if (s->delay_count) {
            uint32_t n = most - t < s->delay_count ? most - t : s->delay_count;
            s->delay_count = (uint8_t)(s->delay_count - n);
            t += n;
            continue;
        }
        int pc = s->pc;
        uint16_t instr = pio_state[b].instr_mem[pc] & 0xFFFF;
        if (!known && (!look-- || !sm_is_private(b, sm, s, instr))) break;
        if ((instr >> 13) == PIO_OP_PUSH_PULL && (instr & 0x90) == 0x10 && *sm_entry(s, instr & 0xFF) != s->isr)
            turns = 0; /* a new word in the RX FIFO storage: no place is as it was */
        s->delay_count = sm_side(s, instr).delay;
        if (sm_operate(b, sm, s, instr)) sm_advance_pc(s);
        t++;
        if (!sm_only_counts(instr)) loop = -1;
        if ((instr >> 13) == PIO_OP_JMP && ((instr >> 5) & 7) == 5) compares = 1; /* X!=Y */
        if (s->pc > pc) continue;
        if (turns && sm_is_at(s, &place)) {
            t += (most - t) / (t - place.at) * (t - place.at);
            turns = 0;
            continue;
        }
        int jump = pc << 5 | s->pc;
        if (loop == jump) {
            uint32_t left = (most - t) / (t - began);
            int by_x = x == s->x + 1u && y == s->y, by_y = y == s->y + 1u && x == s->x;
            if (by_x || by_y) {
                uint32_t *count = by_x ? &s->x : &s->y, other = by_x ? y : x, was = *count + 1u;
                uint32_t stop = compares && other <= was ? other : 0;
                if (!was || *count <= stop) left = 0;
                else if (*count - stop - 1u < left) left = *count - stop - 1u;
                *count -= left;
            } else if (x != s->x || y != s->y) left = 0;
            t += left * (t - began);
        }
        loop = jump;
        compares = 0;
        x = s->x;
        y = s->y;
        began = t;
        if (!(turns & (turns + 1u))) place = sm_place(s, t);
        turns++;
    }
    /* What it wrote to pins has them already. */
    cycle[b].side = cycle[b].wrote = 0;
    return t;
}

/* What the last look of pio_quiet_cycles found, counted from the last
 * pio_catch_up on: good in the same pio_epoch, 0 = in none. While the machines
 * keep busy the next looks are put off, for more and more steps. */
#define PIO_SHORT_REST 4u  /* quiet cycles that are quicker by steps */
#define PIO_LOOKS_OFF  15u
static uint64_t pio_quiet_left;
static uint32_t pio_quiet_epoch, pio_busy, pio_looks_off;

/* Before anything reads the machines or changes what they depend on. */
static void pio_catch_up(void) {
    uint64_t cycles = pio_rest_cycles;
    if (!cycles) return;
    pio_rest_cycles = 0;
    if (pio_quiet_left != UINT64_MAX) pio_quiet_left -= cycles;
    for (int b = 0; b < pio_blocks(); ++b) {
        pio_block_t *p = &pio_state[b];
        if (pio_stands(b)) continue;
        p->cycles += cycles;
        if (!p->ctrl) continue;
        for (int sm = 0; sm < PIO_NUM_SM; ++sm) {
            pio_sm_t *s = &p->sm[sm];
            if (!(p->ctrl & (1u << sm))) continue;
            uint32_t ticks = (uint32_t)sm_clock(s, cycles);
            if (!ticks || s->stalled || pio_is_gspi(b, sm)) continue;
            sm_ahead(b, sm, s, ticks, 1);
            s->quiet -= ticks;
        }
    }
}

void pio_settle(void) {
    pio_catch_up();
    pio_quiet_epoch = pio_looks_off = 0;
}

/* What the state machine runs next */
static uint16_t sm_instruction(int b, const pio_sm_t *s) {
    if (s->exec_pending) return (uint16_t)s->instr;
    return s->latched ? s->latch : (uint16_t)pio_state[b].instr_mem[s->pc];
}

/* 1 while nothing but a change from outside can move this state machine. Its
 * side-set repeats as well, and shows once a machine with precedence that wrote
 * to the same pin in the same cycle leaves it alone. */
static int sm_is_settled(const pio_sm_t *s) { return s->stalled && s->settled == pio_epoch; }
static int sm_is_waiting(int b, const pio_sm_t *s) {
    return sm_is_settled(s) && !(((sm_side_dirs(s) ? pio_state[b].oe : pio_state[b].out) ^ s->again) & s->again_mask);
}

/* The gSPI model serves the FIFOs of its state machine word by word, so the
 * program stays at its first "out" with nothing to shift. What follows its
 * read loop ("jmp y--") does run: cyw43-pio (Embassy) goes on with
 * "wait 1 pin, 0" and "irq 0", which wake the driver when the chip raises its
 * interrupt line, shared with the data pin. The pico-sdk program wraps right
 * after the loop. */
void pio_gspi_transfer_done(void) {
    pio_sm_t *s = &pio_state[cyw43.pio_num].sm[cyw43.pio_sm];
    int top = sm_wrap_top(s);
    pio_touch();
    for (int pc = top; pc >= sm_wrap_bottom(s); pc--) {
        if ((pio_state[cyw43.pio_num].instr_mem[pc] & 0xE0E0u) != 0x0080u) continue;
        if (pc != top) {
            s->pc = (uint8_t)(pc + 1);
            s->stalled = 0;
            s->delay_count = 0;
        }
        return;
    }
}

/* 1 while the gSPI state machine has nothing to do between transfers: it waits
 * for a word in TXF, or for the interrupt line of the chip. */
static int pio_gspi_is_parked(int pio_num, int sm) {
    if (!cyw43_pio_phase_is_idle()) return 0;
    pio_sm_t *s = &pio_state[pio_num].sm[sm];
    uint16_t instr = pio_state[pio_num].instr_mem[s->pc] & 0xFFFF;
    switch (instr >> 13) {
    case PIO_OP_OUT:
        return 1;
    case PIO_OP_WAIT:
        return ((instr >> 5) & 3) == 1 && sm_wait_level(pio_num, s, instr & 0xFF) != ((instr >> 7) & 1u);
    default:
        return 0;
    }
}

/* The cycles from now that state machine `sm` of block `b` leaves to others. */
static uint64_t sm_quiet_cycles(int b, int sm) {
    pio_sm_t *s = &pio_state[b].sm[sm];
    if (pio_is_gspi(b, sm)) return 0;
    if (s->quiet_epoch != pio_epoch) {
        pio_catch_up();
        s->quiet = 0;
        if (!s->stalled) {
            pio_sm_t next = *s;
            s->quiet = sm_ahead(b, sm, &next, 1u << 30, 0);
        }
        s->quiet_epoch = pio_epoch;
    }
    /* The tick after the quiet ones is due in the next cycle but `cycles`. */
    int64_t cycles = ((int64_t)(s->quiet + 1u) * sm_clock_divisor(s) - s->clk_frac_acc + 255) / 256 - 1;
    return (uint64_t)cycles - pio_rest_cycles;
}

static uint64_t pio_look_ahead(void) {
    uint64_t least = UINT64_MAX;
    for (int b = 0; b < pio_blocks(); ++b) {
        pio_block_t *p = &pio_state[b];
        if (!pio_awake[b] || pio_stands(b)) continue;
        if (pio_holds_other_levels(b)) return 0;
        uint32_t enabled = p->ctrl;
        /* An instruction of the system runs whether its machine is enabled or
         * not, and holds the program up while it waits. */
        for (int sm = 0; sm < PIO_NUM_SM; ++sm) {
            if (!p->sm[sm].exec_pending) continue;
            if (!sm_is_waiting(b, &p->sm[sm])) return 0;
            enabled &= ~(1u << sm);
        }
        if (!p->ctrl) continue;
        /* The CYW43 driver leaves its gSPI state machine enabled between
         * transfers (it is stopped only to set up the next one). The gSPI
         * model serves that machine's FIFOs itself (FSTAT, RXF, TXF,
         * pio_dreq), so with no transfer in flight the machine has no edge to
         * produce and must not hold the clock at one cycle a step: a sleeping
         * guest would run tens of times slower than real time. */
        int parked = cyw43.pio_sm >= 0 && pio_is_gspi(b, cyw43.pio_sm) && pio_gspi_is_parked(b, cyw43.pio_sm);
        if (parked) enabled &= ~(1u << cyw43.pio_sm);
        /* An interrupt line is a level: while an enabled source holds it up,
         * pio_step signals it again after the handler. */
        const uint32_t sources = p->irq0_inte | p->irq1_inte;
        if ((parked ? enabled : p->ctrl) && ((sources && (sources & pio_compute_intr(p))) || p->irq0_intf || p->irq1_intf))
            return 0;
        for (int sm = 0; sm < PIO_NUM_SM; ++sm) {
            if (!(enabled & (1u << sm)) || sm_is_waiting(b, &p->sm[sm])) continue;
            uint64_t cycles = sm_quiet_cycles(b, sm);
            if (cycles < least) least = cycles;
            if (!least) return 0;
        }
    }
    return least;
}

uint64_t pio_quiet_cycles(void) {
    if (!pio_any_awake) return UINT64_MAX;
    if (pio_looks_off) return 0;
    if (gpio_input_levels() != pio_levels) {
        pio_catch_up(); /* with the levels of that time */
        pio_look();
    }
    if (pio_quiet_epoch != pio_epoch) {
        uint64_t left = pio_look_ahead();
        if (left < PIO_SHORT_REST) {
            pio_busy = 2u * pio_busy + 1u < PIO_LOOKS_OFF ? 2u * pio_busy + 1u : PIO_LOOKS_OFF;
            pio_looks_off = pio_busy;
            return 0;
        }
        pio_busy = 0;
        pio_quiet_left = left == UINT64_MAX ? left : left + pio_rest_cycles;
        pio_quiet_epoch = pio_epoch;
    }
    return pio_quiet_left == UINT64_MAX ? UINT64_MAX : pio_quiet_left - pio_rest_cycles;
}

/* ========================================================================
 * PIO Step: one system cycle for all state machines
 * ======================================================================== */

static void sm_forced_step(int b, int sm) {
    pio_sm_t *s = &pio_state[b].sm[sm];
    s->quiet_epoch = 0;
    sm_run(b, sm, (uint16_t)s->instr, FROM_SYSTEM);
}

void pio_forced_step(void) {
    int any = 0;
    if (!pio_any_awake) return;
    for (int b = 0; b < pio_blocks(); ++b)
        for (int sm = 0; sm < PIO_NUM_SM; ++sm) {
            if (!pio_state[b].sm[sm].exec_pending || pio_stands(b)) continue;
            pio_catch_up();
            if (!any) pio_look();
            sm_forced_step(b, sm);
            any = 1;
        }
    if (!any) return;
    pio_commit();
    pio_quiet_epoch = 0;
}

void pio_step(void) {
    pio_catch_up();
    if (pio_any_awake) pio_look();
    if (pio_looks_off) pio_looks_off--;
    pio_quiet_epoch = 0;
    for (int b = 0; b < pio_blocks(); b++) {
        pio_block_t *p = &pio_state[b];
        if (pio_stands(b)) continue;
        p->cycles++;
        if (!pio_awake[b]) continue;
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            if (!(pio_awake[b] >> sm & 1u)) continue;
            pio_sm_t *s = &p->sm[sm];
            int tick = 0;
            if (p->ctrl & (1u << sm)) {
                /* Clock division: CLKDIV register is INT[31:16].FRAC[15:8] */
                int32_t divisor = (int32_t)sm_clock_divisor(s);
                s->clk_frac_acc += 256;  /* Add 1.0 in 16.8 fixed-point */
                tick = s->clk_frac_acc >= divisor;
                if (tick) s->clk_frac_acc -= divisor;
            }
            /* An instruction written to SMx_INSTR ignores the divider. */
            if (!tick && !s->exec_pending) {
                sm_hold(b, sm, s);
                continue;
            }
            if (sm_is_settled(s)) {
                /* It waits on, as in its last tick. */
                sm_hold(b, sm, s);
                if (s->again_mask) pins_write(b, s->again_mask, s->again, sm_side_dirs(s), 1);
                continue;
            }
            if (s->exec_pending) {
                sm_forced_step(b, sm);
                continue;
            }
            if (s->quiet) s->quiet--;
            else s->quiet_epoch = 0;
            if (s->delay_count) {
                /* Delay cycles from the previous instruction's delay/side-set
                 * field: burn a cycle without fetching. */
                s->delay_count--;
                sm_refill(s);
                sm_hold(b, sm, s);
            } else {
                sm_run(b, sm, sm_instruction(b, s), s->latched ? FROM_LATCH : FROM_PROGRAM);
            }
        }
    }
    pio_commit();
}

/* ========================================================================
 * Init
 * ======================================================================== */

void pio_init(void) {
    memset(pio_state, 0, sizeof(pio_state));
    memset(cycle, 0, sizeof(cycle));
    instr_store.pio_num = -1;
    pio_rest_cycles = 0;
    pio_quiet_epoch = pio_busy = pio_looks_off = 0;
    for (int b = 0; b < PIO_NUM_BLOCKS; b++) {
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            pio_sm_t *s = &pio_state[b].sm[sm];
            s->clkdiv = 1u << 16;                   /* INT=1, FRAC=0 (run every cycle) */
            s->execctrl = 31u << 12;                /* WRAP_TOP=31 */
            s->shiftctrl = (1u << 18) | (1u << 19); /* IN/OUT shift right, no autopush/autopull */
            s->pinctrl = 5u << 26;                  /* SET_COUNT=5 */
            s->osr_count = 32;
            sm_clear_fifos(s);
            sm_clock_restart(&pio_state[b], s);
        }
        pio_drive(b);
    }
    pio_wake();
    pio_look();
}

/* ========================================================================
 * Address Matching
 * ======================================================================== */

int pio_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000;  /* Strip atomic alias bits */
    if (base >= PIO0_BASE && base < PIO0_BASE + PIO_BLOCK_SIZE)
        return 0;
    if (base >= PIO1_BASE && base < PIO1_BASE + PIO_BLOCK_SIZE)
        return 1;
    if (membus_rp2350_mode && base >= PIO2_BASE && base < PIO2_BASE + PIO_BLOCK_SIZE)
        return 2;  /* PIO2: RP2350 only */
    return -1;
}

/* ========================================================================
 * Register Read
 * ======================================================================== */

/* RXFx_PUTGETy: a word of the RX FIFO storage for the system, which reads it
 * while only the state machine writes there (FJOIN_RX_PUT) and writes it while
 * only the state machine reads (FJOIN_RX_GET); else NULL. */
static uint32_t *pio_putget(pio_block_t *p, uint32_t offset, uint32_t mode) {
    uint32_t entry = (offset - PIO_RXF0_PUTGET0) / 4;
    if (!membus_rp2350_mode || offset < PIO_RXF0_PUTGET0 || offset >= PIO_GPIOBASE) return NULL;
    pio_sm_t *s = &p->sm[entry / 4];
    if ((s->shiftctrl & (PIO_SHIFTCTRL_FJOIN_RX_PUT | PIO_SHIFTCTRL_FJOIN_RX_GET)) != mode) return NULL;
    return &s->rx_fifo.data[entry & 3u];
}

static uint32_t pio_fstat(int pio_num) {
    pio_block_t *p = &pio_state[pio_num];
    /* Build FSTAT from actual FIFO state */
    uint32_t fstat = 0;
    for (int sm = 0; sm < PIO_NUM_SM; sm++) {
        /* CYW43 intercept: PIO0 SM0 reports virtual FIFO status */
        if (cyw43.enabled && pio_num == cyw43.pio_num && sm == cyw43.pio_sm) {
            /* TX always accepts (never full, always "empty" for writes) */
            fstat |= (1u << (PIO_FSTAT_TXEMPTY_SHIFT + sm));
            /* RX has data when in read phase */
            if (!cyw43_pio_rx_ready()) {
                fstat |= (1u << (PIO_FSTAT_RXEMPTY_SHIFT + sm));
            }
            continue;
        }
        /* W6300 PIO-QSPI bridge: TX never full (bytes always
         * accepted); RX non-empty while the parser sits in the DATA
         * phase of a READ frame (on-demand serve). */
        {
            extern int w6300_pio_rx_ready(int pio_num, int sm);
            extern int w6300_pio_is_armed(int pio_num, int sm);
            if (w6300_pio_is_armed(pio_num, sm)) {
                fstat |= (1u << (PIO_FSTAT_TXEMPTY_SHIFT + sm));
                if (!w6300_pio_rx_ready(pio_num, sm)) {
                    fstat |= (1u << (PIO_FSTAT_RXEMPTY_SHIFT + sm));
                }
                continue;
            }
        }
        if (fifo_full(&p->sm[sm].tx_fifo))
            fstat |= (1u << (PIO_FSTAT_TXFULL_SHIFT + sm));
        if (fifo_empty(&p->sm[sm].tx_fifo))
            fstat |= (1u << (PIO_FSTAT_TXEMPTY_SHIFT + sm));
        if (fifo_full(&p->sm[sm].rx_fifo))
            fstat |= (1u << (PIO_FSTAT_RXFULL_SHIFT + sm));
        if (fifo_empty(&p->sm[sm].rx_fifo))
            fstat |= (1u << (PIO_FSTAT_RXEMPTY_SHIFT + sm));
    }
    return fstat;
}

static uint32_t pio_flevel(int pio_num) {
    pio_block_t *p = &pio_state[pio_num];
    /* 4 bits per SM: [TX_level:RX_level], SM0 in lowest bits */
    uint32_t flevel = 0;
    for (int sm = 0; sm < PIO_NUM_SM; sm++) {
        uint32_t tx_lvl = p->sm[sm].tx_fifo.count & 0x0F;
        uint32_t rx_lvl = p->sm[sm].rx_fifo.count & 0x0F;
        /* W6300 bridge: on-demand RX availability (1 when the parser
         * sits in a READ DATA phase, else 0) on armed SMs */
        {
            extern int w6300_pio_rx_level(int pio_num, int sm);
            int q = w6300_pio_rx_level(pio_num, sm);
            if (q >= 0) rx_lvl = (uint32_t)(q & 0x0F);
        }
        flevel |= (tx_lvl << (sm * 8)) | (rx_lvl << (sm * 8 + 4));
    }
    return flevel;
}

static void pio_instr_stored(int pio_num) {
    instr_store.pio_num = pio_num;
    instr_store.by = cpu_instruction_id();
    instr_store.fstat = pio_fstat(pio_num);
    instr_store.flevel = pio_flevel(pio_num);
}

static int pio_is_behind_store(int pio_num) {
    return instr_store.pio_num == pio_num && cpu_instruction_id() == instr_store.by + 1u;
}

uint32_t pio_read32(int pio_num, uint32_t offset) {
    pio_block_t *p = &pio_state[pio_num];
    pio_catch_up();
    if (membus_rp2350_mode && offset >= PIO_RXF0_PUTGET0 && offset <= PIO_GPIOBASE) {
        const uint32_t *word = pio_putget(p, offset, PIO_SHIFTCTRL_FJOIN_RX_PUT);
        return offset == PIO_GPIOBASE ? p->gpio_base : word ? *word : 0;
    }
    offset = pio_reg_offset(offset);

    switch (offset) {
    case PIO_CTRL:
        return p->ctrl;

    case PIO_FSTAT:
        return pio_is_behind_store(pio_num) ? instr_store.fstat : pio_fstat(pio_num);

    case PIO_FDEBUG: {
        uint32_t fdebug_val = p->fdebug;
        /* TXSTALL of the gSPI machine: the model takes the words of its TX FIFO,
         * so the machine itself always stalls. The transfer is over (and a write
         * of the pico-sdk driver complete) when the model has all of them. */
        if (cyw43.enabled && pio_num == cyw43.pio_num && cyw43.pio_sm >= 0) {
            uint32_t stall = 1u << (24 + cyw43.pio_sm);
            fdebug_val = cyw43_pio_phase_is_idle() ? fdebug_val | stall : fdebug_val & ~stall;
        }
        /* W6300 PIO-QSPI bridge: TXSTALL always set on armed SMs (the
         * driver spins on it after each DMA program step). */
        {
            extern int w6300_pio_is_armed(int pio_num, int sm);
            for (int sm = 0; sm < PIO_NUM_SM; sm++)
                if (w6300_pio_is_armed(pio_num, sm))
                    fdebug_val |= (1u << (24 + sm));
        }
        return fdebug_val;
    }

    case PIO_FLEVEL:
        return pio_is_behind_store(pio_num) ? instr_store.flevel : pio_flevel(pio_num);

    /* TX FIFOs: write-only, reading returns 0 */
    case PIO_TXF0: case PIO_TXF1: case PIO_TXF2: case PIO_TXF3:
        return 0;

    /* RX FIFOs: pop from SM's RX FIFO */
    case PIO_RXF0: case PIO_RXF1: case PIO_RXF2: case PIO_RXF3: {
        int sm = (offset - PIO_RXF0) / 4;
        /* CYW43 WiFi intercept: PIO0 SM0 RX returns gSPI response */
        if (cyw43.enabled && pio_num == cyw43.pio_num && sm == cyw43.pio_sm) {
            return cyw43_pio_rx_read();
        }
        /* W6300 PIO-QSPI bridge: when the parser sits in the DATA phase
         * of a READ frame, serve one model byte per RXF read (on-demand,
         * addr++). NOTE: this must come before the hardware FIFO pop —
         * the driver's DMA pulls RXF for every response byte, and the HW
         * FIFO is always empty (the PIO program is not executed, only
         * snooped). Response bytes are model register values (full
         * 8-bit); the DMA bswap only matters for multi-byte words, and
         * the driver uses DMA_SIZE_8 here, so no byte-lane shifting. */
        {
            extern int w6300_pio_rx_ready(int pio_num, int sm);
            extern uint32_t w6300_pio_rx_read(int pio_num, int sm);
            if (w6300_pio_rx_ready(pio_num, sm))
                return w6300_pio_rx_read(pio_num, sm);
        }
        pio_touch();
        uint32_t val = 0;
        if (!fifo_pop(&p->sm[sm].rx_fifo, &val)) p->fdebug |= 1u << (8 + sm);
        return val;
    }

    case PIO_IRQ:
        return p->irq;

    case PIO_IRQ_FORCE:
        return p->irq_force;

    case PIO_INPUT_SYNC_BYPASS:
        return p->input_sync_bypass;

    /* "On RP2040 there are 30 GPIOs, so the two most significant bits are
     * hardwired to 0." */
    case PIO_DBG_PADOUT:
        return membus_rp2350_mode ? p->out : p->out & 0x3FFFFFFFu;

    case PIO_DBG_PADOE:
        return membus_rp2350_mode ? p->oe : p->oe & 0x3FFFFFFFu;

    /* VERSION 31:28, IMEM_SIZE 21:16, SM_COUNT 11:8, FIFO_DEPTH 5:0 */
    case PIO_DBG_CFGINFO:
        return (membus_rp2350_mode ? 1u << 28 : 0u) | (PIO_INSTR_MEM_SIZE << 16) | (PIO_NUM_SM << 8) | PIO_FIFO_DEPTH;

    /* Interrupt registers */
    case PIO_INTR:
        return pio_compute_intr(p);
    case PIO_IRQ0_INTE:
        return p->irq0_inte;
    case PIO_IRQ0_INTF:
        return p->irq0_intf;
    case PIO_IRQ0_INTS:
        return (pio_compute_intr(p) & p->irq0_inte) | p->irq0_intf;
    case PIO_IRQ1_INTE:
        return p->irq1_inte;
    case PIO_IRQ1_INTF:
        return p->irq1_intf;
    case PIO_IRQ1_INTS:
        return (pio_compute_intr(p) & p->irq1_inte) | p->irq1_intf;

    default:
        break;
    }

    /* Instruction memory: 0x048 - 0x0C4 (32 words) */
    if (offset >= PIO_INSTR_MEM0 && offset < PIO_INSTR_MEM0 + PIO_INSTR_MEM_SIZE * 4) {
        int idx = (offset - PIO_INSTR_MEM0) / 4;
        return p->instr_mem[idx];
    }

    /* Per-SM registers: SM0 at 0x0C8, stride 0x18, 4 SMs */
    if (offset >= PIO_SM0_CLKDIV && offset < PIO_SM0_CLKDIV + PIO_NUM_SM * PIO_SM_STRIDE) {
        int sm = (offset - PIO_SM0_CLKDIV) / PIO_SM_STRIDE;
        int reg = (offset - PIO_SM0_CLKDIV) % PIO_SM_STRIDE;
        pio_sm_t *s = &p->sm[sm];

        switch (reg) {
        case 0x00: return s->clkdiv;
        case 0x04: return (s->execctrl & 0x7fffffffu) | (s->exec_pending && s->stalled ? 0x80000000u : 0);
        case 0x08: return s->shiftctrl;
        case 0x0C: return s->pc;  /* ADDR = current PC */
        case 0x10: return p->instr_mem[s->pc] & 0xFFFFu;  /* INSTR: what PC points at */
        case 0x14: return s->pinctrl;
        default: return 0;
        }
    }

    return 0;
}

/* ========================================================================
 * Register Write
 * ======================================================================== */

/* SM_RESTART: "the following are cleared: input and output shift counters; the
 * contents of the input shift register; the delay counter; the waiting-on-IRQ
 * state; any stalled instruction written to SMx_INSTR or run by OUT/MOV EXEC;
 * any pin write left asserted due to OUT_STICKY." */
static void sm_restart(int pio_num, int sm) {
    pio_sm_t *s = &pio_state[pio_num].sm[sm];
    s->stalled = 0;
    s->isr = 0;
    s->isr_count = 0;
    s->osr_count = 32;
    s->exec_pending = 0;
    s->latched = 0;
    s->delay_count = 0;
    s->irq_waiting = 0;
    s->held_mask = 0;
    /* Notify CYW43 intercept of SM restart */
    if (pio_is_gspi(pio_num, sm))
        cyw43_pio_sm_restart();
    /* W6300 bridge parser restart (per-transaction reset): the driver calls
     * pio_sm_restart() at the start of EVERY transaction before pushing the new
     * frame's bytes, and pio_sm_clear_fifos() after. The armed flag is NOT
     * touched here (it is set by PINCTRL writes at open time and persists).
     * Parser state (phase/hdr/quad) and the setup_skip counter are reset -
     * matching the real SM restart semantics where stale X/Y/state does not
     * leak into the next transaction. (Reads need no queue handling: RXF
     * serves the model on-demand, so there is nothing to preserve or drop.) */
    {
        extern void w6300_pio_sm_restart(int pio_num, int sm);
        w6300_pio_sm_restart(pio_num, sm);
    }
}

/* What a write to CTRL does to the machines of a block, by masks: those that run
 * from now on, that restart, and whose clock dividers restart. */
static void pio_control(int pio_num, uint32_t enable, uint32_t restart, uint32_t clkdiv_restart) {
    pio_block_t *p = &pio_state[pio_num];
    const uint32_t was = p->ctrl;
    const uint32_t gspi = cyw43.pio_sm >= 0 && pio_is_gspi(pio_num, cyw43.pio_sm) ? 1u << cyw43.pio_sm : 0;
    for (int sm = 0; sm < PIO_NUM_SM; sm++) {
        if (enable & ~was & (1u << sm)) sm_clock_now(p, &p->sm[sm]);
        if (was & ~enable & (1u << sm)) p->sm[sm].clock_at = p->cycles;
    }
    p->ctrl = enable;
    if (was & ~enable & gspi) cyw43_pio_sm_stop();
    for (int sm = 0; sm < PIO_NUM_SM; sm++)
        if (restart & (1u << sm)) sm_restart(pio_num, sm);
    if (enable & ~was & gspi) cyw43_pio_sm_go(1);
    for (int sm = 0; sm < PIO_NUM_SM; sm++)
        if (clkdiv_restart & (1u << sm)) sm_clock_restart(p, &p->sm[sm]);
    pio_wake();
}

/* The same write for the block beside (RP2350): `sms` with the operations of
 * bits 26:24, of which "the disable takes precedence". */
static void pio_control_beside(int pio_num, int step, uint32_t sms, uint32_t val) {
    int b = pio_beside(pio_num, step);
    uint32_t enable = pio_state[b].ctrl;
    if (!sms || pio_stands(b)) return;
    if (val & PIO_CTRL_NEXTPREV_SM_ENABLE) enable |= sms;
    if (val & PIO_CTRL_NEXTPREV_SM_DISABLE) enable &= ~sms;
    pio_control(b, enable, 0, val & PIO_CTRL_NEXTPREV_CLKDIV_RESTART ? sms : 0);
}

void pio_write32(int pio_num, uint32_t offset, uint32_t val) {
    pio_block_t *p = &pio_state[pio_num];
    pio_catch_up();
    pio_touch();
    if (membus_rp2350_mode && offset >= PIO_RXF0_PUTGET0 && offset <= PIO_GPIOBASE) {
        uint32_t *word = pio_putget(p, offset, PIO_SHIFTCTRL_FJOIN_RX_GET);
        if (word) *word = val;
        if (offset == PIO_GPIOBASE) {
            p->gpio_base = val & 0x10u; /* "only bit 4 is writable" */
            pio_drive(pio_num);
        }
        return;
    }
    offset = pio_reg_offset(offset);

    switch (offset) {
    case PIO_CTRL:
        /* SM_ENABLE bits [3:0] are level state (SDK pio_sm_set_enabled
         * uses hw_set_bits/hw_clear_bits aliases, which OR/AND before
         * calling here - so a plain store of val&mask is correct). The others
         * are strobes and read 0. */
        pio_control(pio_num, val & PIO_CTRL_SM_ENABLE_MASK, (val & PIO_CTRL_SM_RESTART_MASK) >> 4,
                    (val & PIO_CTRL_CLKDIV_RESTART_MASK) >> 8);
        if (membus_rp2350_mode) {
            pio_control_beside(pio_num, -1, (val >> PIO_CTRL_PREV_PIO_MASK_SHIFT) & 0xFu, val);
            pio_control_beside(pio_num, 1, (val >> PIO_CTRL_NEXT_PIO_MASK_SHIFT) & 0xFu, val);
        }
        break;

    case PIO_FSTAT:
        break;  /* Read-only */

    case PIO_FDEBUG:
        p->fdebug &= ~val;  /* Write-1-to-clear */
        break;

    /* TX FIFOs: push into SM's TX FIFO */
    case PIO_TXF0: case PIO_TXF1: case PIO_TXF2: case PIO_TXF3: {
        int sm = (offset - PIO_TXF0) / 4;
        /* CYW43 WiFi intercept: PIO0 SM0 TX triggers gSPI processing */
        if (cyw43.enabled && pio_num == cyw43.pio_num && sm == cyw43.pio_sm) {
            cyw43_pio_tx_write(val);
            break;
        }
        /* W6300 PIO-QSPI bridge: snoop TXF pushes on the armed SM.
         * Declared in w6300.h; internally no-ops unless the pico-w6300
         * board is on and this SM's OUT base is 18. */
        {
            extern void w6300_pio_tx_write(int pio_num, int sm, uint32_t val);
            w6300_pio_tx_write(pio_num, sm, val);
        }
        if (!fifo_push(&p->sm[sm].tx_fifo, val)) p->fdebug |= 1u << (16 + sm);
        break;
    }

    case PIO_IRQ:
        p->irq &= ~(val & 0xFF);  /* Write-1-to-clear */
        break;

    case PIO_IRQ_FORCE:
        p->irq_force = val & 0xFF;
        p->irq |= val & 0xFF;
        break;

    case PIO_INPUT_SYNC_BYPASS:
        p->input_sync_bypass = val;
        break;

    case PIO_IRQ0_INTE:
        p->irq0_inte = val & pio_int_mask();
        break;
    case PIO_IRQ0_INTF:
        p->irq0_intf = val & pio_int_mask();
        break;
    case PIO_IRQ1_INTE:
        p->irq1_inte = val & pio_int_mask();
        break;
    case PIO_IRQ1_INTF:
        p->irq1_intf = val & pio_int_mask();
        break;

    default:
        break;
    }

    /* Instruction memory */
    if (offset >= PIO_INSTR_MEM0 && offset < PIO_INSTR_MEM0 + PIO_INSTR_MEM_SIZE * 4) {
        int idx = (offset - PIO_INSTR_MEM0) / 4;
        p->instr_mem[idx] = val & 0xFFFF;
        return;
    }

    /* Per-SM registers */
    if (offset >= PIO_SM0_CLKDIV && offset < PIO_SM0_CLKDIV + PIO_NUM_SM * PIO_SM_STRIDE) {
        int sm = (offset - PIO_SM0_CLKDIV) / PIO_SM_STRIDE;
        int reg = (offset - PIO_SM0_CLKDIV) % PIO_SM_STRIDE;
        pio_sm_t *s = &p->sm[sm];

        switch (reg) {
        case 0x00: {
            /* The divider counts down from its value and takes the next one at
             * the end of the period (RP2350 datasheet 11.5.5, figure 55). */
            if (!(p->ctrl & (1u << sm))) sm_clock_now(p, s);
            int32_t left = (int32_t)sm_clock_divisor(s) - s->clk_frac_acc;
            s->clkdiv = val;
            s->clk_frac_acc = (int32_t)sm_clock_divisor(s) - left;
            break;
        }
        case 0x04: s->execctrl = val; break;
        case 0x08: {
            /* "FIFOs are flushed when this bit is changed", and setting
             * FJOIN_RX_PUT or FJOIN_RX_GET "will clear the FJOIN_TX and
             * FJOIN_RX bits". */
            const uint32_t random = membus_rp2350_mode ? PIO_SHIFTCTRL_FJOIN_RX_PUT | PIO_SHIFTCTRL_FJOIN_RX_GET : 0;
            const int flush = ((s->shiftctrl ^ val) & (PIO_SHIFTCTRL_FJOIN | random)) != 0;
            if (!membus_rp2350_mode) val &= 0xFFFF0000u; /* the rest is reserved */
            s->shiftctrl = val & random ? val & ~PIO_SHIFTCTRL_FJOIN : val;
            if (flush) sm_clear_fifos(s);
            break;
        }
        case 0x0C: /* ADDR is read-only */ break;
        case 0x10:
            /* Writing SM_INSTR triggers forced execution.
             * W6300 bridge note: the QSPI driver loads X/Y bit-counts
             * via pio_sm_exec(pio_encode_out(...)) — OUT-to-X/Y with a
             * 32-bit count pops the TXF. Those setup words must NOT reach
             * the bridge parser, so consume them here: if the forced
             * instruction is OUT X/Y (32 bits), pop+discard one TXF word
             * instead of executing a shift that would drain real data. */
            s->instr = val & 0xFFFF;
            /* gSPI set-up: "out x, 32" and "out y, 32" take the bit counts the
             * driver put into TXF, and the jump into the program ends it. */
            if (pio_is_gspi(pio_num, sm)) {
                if ((val & 0xE0FFu) == 0x6020u && cyw43_pio_sm_out_xy(0)) break;
                if ((val & 0xE0FFu) == 0x6040u && cyw43_pio_sm_out_xy(1)) break;
                if (((val >> 13) & 0x07) == PIO_OP_JMP) cyw43_pio_sm_go(0);
            }
            if (((val >> 13) & 0x07) == PIO_OP_OUT) {
                uint8_t dest = (val >> 5) & 0x07;
                uint8_t bc = val & 0x1F;
                extern int w6300_pio_is_armed(int pio_num, int sm);
                if (w6300_pio_is_armed(pio_num, sm) && (dest == 1 || dest == 2) && (bc == 0)) {
                    uint32_t drop = 0;
                    /* Consume from the HW TX FIFO first (real SM-exec
                     * pio_sm_put ordering: TXF push, then OUT exec pops
                     * it into X/Y). The driver's bit-count setup words
                     * always arrive this way in the live path. */
                    if (!fifo_pop(&s->tx_fifo, &drop)) {
                        /* Bridge queue fallback (unit-test path that
                         * writes TXF directly without a bridge-arm): */
                        extern int w6300_pio_exec_out_drop(int pio_num, int sm);
                        (void)w6300_pio_exec_out_drop(pio_num, sm);
                    }
                    break;
                }
            }
            pio_instr_stored(pio_num);
            s->irq_waiting = 0;  /* a wait it is taken out of has ended */
            s->exec_pending = 1;
            pio_wake();
            break;
        case 0x14:
            s->pinctrl = val;
            /* Auto-detect CYW43 PIO/SM: SIDESET_BASE field (bits 14:10)
             * selects pin 29 (WL_CLK on Pico W). */
            if (cyw43.enabled) {
                uint8_t ss_base = (val >> 10) & 0x1F;
                if (ss_base == 29 && cyw43.pio_num < 0) {
                    cyw43.pio_num = pio_num;
                    cyw43.pio_sm = sm;
                    fprintf(stderr, "[CYW43] Auto-detected PIO%d SM%d for gSPI\n",
                            pio_num, sm);
                }
            }
            /* Notify W6300 PIO-QSPI bridge of OUT-base changes: arming
             * is OUT base == 18 (driver's sm_config_set_out_pins(...,18,4),
             * applied via pio_sm_set_config, not pio_sm_set_pindirs).
             * Declared in w6300.h; no-op unless the pico-w6300 board is on. */
            {
                extern void w6300_pio_pinctrl(int pio_num, int sm);
                w6300_pio_pinctrl(pio_num, sm);
            }
            break;
        default: break;
        }
    }

    pio_check_irq(pio_num);
}

/* ========================================================================
 * JS taps: PIO FIFO observe/inject + state readback (I2S-audio and other
 * PIO cells drive/consumed through these FIFOs; the runner owns the
 * component models, the engine is the electrical endpoint).
 * TX push feeds data TO a PIO program (e.g. I2S-out samples, WS2812
 * pixels); RX pop observes data FROM it (e.g. I2S-in samples).
 * Any out-param may be NULL. 0 ok, -1 bad index/full/empty.
 * ======================================================================== */
static pio_sm_t *pio_tap_sm(int block, int sm) {
    if (block < 0 || block >= PIO_NUM_BLOCKS) return NULL;
    if (sm < 0 || sm >= PIO_NUM_SM) return NULL;
    return &pio_state[block].sm[sm];
}

int picoemu_pio_tx_push(int block, int sm, uint32_t word) {
    pio_sm_t *s = pio_tap_sm(block, sm);
    if (!s) return -1;
    pio_catch_up();
    pio_touch();
    return fifo_push(&s->tx_fifo, word) ? 0 : -1;
}

int picoemu_pio_rx_pop(int block, int sm, uint32_t *word) {
    pio_sm_t *s = pio_tap_sm(block, sm);
    if (!s || !word) return -1;
    pio_catch_up();
    pio_touch();
    return fifo_pop(&s->rx_fifo, word) ? 0 : -1;
}

int picoemu_pio_state(int block, int sm, uint32_t *pc, uint32_t *txlevel,
                      uint32_t *rxlevel, int *stalled) {
    pio_sm_t *s = pio_tap_sm(block, sm);
    if (!s) return -1;
    pio_catch_up();
    if (pc) *pc = s->pc;
    if (txlevel) *txlevel = s->tx_fifo.count;
    if (rxlevel) *rxlevel = s->rx_fifo.count;
    if (stalled) *stalled = s->stalled ? 1 : 0;
    return 0;
}
