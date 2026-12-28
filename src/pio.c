/*
 * RP2040 PIO (Programmable I/O) Emulation
 *
 * Full PIO implementation with instruction execution:
 * - 9 PIO instructions: JMP, WAIT, IN, OUT, PUSH, PULL, MOV, IRQ, SET
 * - Per-SM: ISR, OSR, X, Y scratch registers, shift counters
 * - 4-deep TX/RX FIFOs per state machine
 * - EXECCTRL wrap control, SHIFTCTRL autopush/autopull
 * - GPIO pin interaction via gpio.h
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
 * the RP2040 offsets; PUTGET and GPIOBASE are not modelled (-1). */
static int pio_reg_offset(uint32_t offset) {
    if (!membus_rp2350_mode || offset < 0x128) return (int)offset;
    if (offset < 0x16c) return -1;
    return (int)offset - 0x44;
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

static void sm_clear_fifos(pio_sm_t *s) {
    memset(&s->tx_fifo, 0, sizeof(s->tx_fifo));
    memset(&s->rx_fifo, 0, sizeof(s->rx_fifo));
    unsigned join = s->shiftctrl >> 30;
    s->tx_fifo.capacity = join == 0 ? 4 : join == 1 ? 8 : 0;
    s->rx_fifo.capacity = join == 0 ? 4 : join == 2 ? 8 : 0;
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

static uint8_t sm_in_base(pio_sm_t *s) {
    return (s->pinctrl >> 15) & 0x1F;
}

/* ========================================================================
 * GPIO Pin Helpers (read/write N pins from base)
 * ======================================================================== */

/* The pin a "wait gpio" (source 0) or a "wait pin" (source 1) looks at. */
static uint8_t sm_wait_pin(pio_sm_t *s, uint8_t arg) {
    uint8_t index = arg & 0x1F;
    if ((arg >> 5) & 0x03) return (uint8_t)((sm_in_base(s) + index) % 30);
    return membus_rp2350_mode ? index : (uint8_t)(index % 30);
}

static uint32_t read_pins(uint8_t base, uint8_t count) {
    if (count == 0) return 0;
    /* L39: wrap at the active chip's pin count (30 RP2040, 48 RP2350) */
    uint32_t npins = membus_rp2350_mode ? NUM_GPIO_PINS : NUM_GPIO_PINS_RP2040;
    uint32_t val = 0;
    for (int i = 0; i < count && i < 32; i++) {
        uint8_t pin = (uint8_t)((base + i) % npins);
        if (gpio_input_level(pin))
            val |= (1u << i);
    }
    return val;
}

/* Whether the output latches (with `dirs` the output enables) of these pins
 * have these values already. */
static int pins_hold(uint8_t base, uint8_t count, uint32_t val, int dirs) {
    uint32_t npins = membus_rp2350_mode ? NUM_GPIO_PINS : NUM_GPIO_PINS_RP2040;
    uint64_t latch = dirs ? gpio_state.gpio_oe | (uint64_t)gpio_state.gpio_oe_hi << 32
                          : gpio_state.gpio_out | (uint64_t)gpio_state.gpio_out_hi << 32;
    for (int i = 0; i < count && i < 32; i++)
        if (((latch >> ((base + i) % npins)) ^ (val >> i)) & 1) return 0;
    return 1;
}

static void write_pins(uint8_t base, uint8_t count, uint32_t val) {
    uint32_t npins = membus_rp2350_mode ? NUM_GPIO_PINS : NUM_GPIO_PINS_RP2040;
    if (!pins_hold(base, count, val, 0)) pio_touch();
    for (int i = 0; i < count && i < 32; i++) {
        uint8_t pin = (uint8_t)((base + i) % npins);
        gpio_set_pin(pin, (val >> i) & 1);
    }
}

static void write_pindirs(uint8_t base, uint8_t count, uint32_t val) {
    uint32_t npins = membus_rp2350_mode ? NUM_GPIO_PINS : NUM_GPIO_PINS_RP2040;
    if (!pins_hold(base, count, val, 1)) pio_touch();
    for (int i = 0; i < count && i < 32; i++) {
        uint8_t pin = (uint8_t)((base + i) % npins);
        gpio_set_direction(pin, (val >> i) & 1);
    }
}

/* ========================================================================
 * PIO SM PC Advance (with wrap)
 * ======================================================================== */

static void sm_advance_pc(pio_sm_t *s) {
    if (s->pc == sm_wrap_top(s))
        s->pc = sm_wrap_bottom(s);
    else
        s->pc = (s->pc + 1) & 0x1F;
}

/* ========================================================================
 * PIO Instruction Execution
 * ======================================================================== */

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
            side.delay = ds & ((1u << (4 - n)) - 1);
        }
    }
    return side;
}

static uint8_t sm_side_base(const pio_sm_t *s) { return (s->pinctrl >> 10) & 0x1F; }
static int sm_side_dirs(const pio_sm_t *s) { return (s->execctrl >> 29) & 1; }

/* What `instr` does besides its side-set, to the state machine `s`: number
 * `sm_num` of the block, or a copy of it (sm_ahead). */
static void sm_operate(int pio_num, int sm_num, pio_sm_t *s, uint16_t instr) {
    pio_block_t *p = &pio_state[pio_num];
    uint8_t opcode = (instr >> 13) & 0x07;
    uint8_t arg = instr & 0xFF;  /* Lower 8 bits */

    switch (opcode) {

    /* ----------------------------------------------------------------
     * JMP: condition, address
     * [7:5] = condition, [4:0] = address
     * ---------------------------------------------------------------- */
    case PIO_OP_JMP: {
        uint8_t cond = (arg >> 5) & 0x07;
        uint8_t addr = arg & 0x1F;
        int take = 0;
        switch (cond) {
        case 0: take = 1; break;                    /* always */
        case 1: take = (s->x == 0); break;          /* !X (X is zero) */
        case 2: take = (s->x != 0); s->x--; break;  /* X-- (post-decrement, jump if nonzero before) */
        case 3: take = (s->y == 0); break;          /* !Y */
        case 4: take = (s->y != 0); s->y--; break;  /* Y-- */
        case 5: take = (s->x != s->y); break;       /* X!=Y */
        case 6: {
            /* PIN: jump on input pin */
            uint8_t jmp_pin = (s->execctrl >> 24) & 0x1F;
            take = gpio_input_level(jmp_pin) ? 1 : 0;
            break;
        }
        case 7: take = (s->osr_count < sm_pull_thresh(s)); break; /* !OSRE (OSR not empty) */
        }
        if (take) {
            s->pc = addr;
        } else {
            sm_advance_pc(s);
        }
        return;  /* PC already set */
    }

    /* ----------------------------------------------------------------
     * WAIT: polarity, source, index
     * [7] = polarity, [6:5] = source, [4:0] = index
     * ---------------------------------------------------------------- */
    case PIO_OP_WAIT: {
        uint8_t polarity = (arg >> 7) & 1;
        uint8_t source = (arg >> 5) & 0x03;
        uint8_t index = arg & 0x1F;
        int condition_met = 0;

        switch (source) {
        case 0: /* GPIO (absolute pin number) */
        case 1: /* PIN (relative to IN_BASE) */
            condition_met = (gpio_input_level(sm_wait_pin(s, arg)) == polarity);
            break;
        case 2: /* IRQ flag */
            index = (index & 0x10) ? ((index & 4) | ((index + sm_num) & 3)) : (index & 7);
            condition_met = ((p->irq >> index) & 1) == polarity;
            if (condition_met && polarity) {
                p->irq &= ~(1u << (index & 0x07));  /* Auto-clear on wait */
                pio_touch();
            }
            break;
        default:
            condition_met = 1;
            break;
        }

        if (!condition_met) {
            s->stalled = 1;
            return;  /* Don't advance PC */
        }
        break;
    }

    /* ----------------------------------------------------------------
     * IN: source, bit_count
     * [7:5] = source, [4:0] = bit_count (0 means 32)
     * ---------------------------------------------------------------- */
    case PIO_OP_IN: {
        uint8_t source = (arg >> 5) & 0x07;
        uint8_t bit_count = arg & 0x1F;
        if (bit_count == 0) bit_count = 32;

        /* A full RX FIFO stalls IN before committing the shift, so a
         * retry does not shift the same bits twice or lose a word. */
        if (sm_autopush(s) && s->isr_count + bit_count >= sm_push_thresh(s) && fifo_full(&s->rx_fifo)) {
            p->fdebug |= 1u << sm_num;
            s->stalled = 1;
            return;
        }
        uint32_t data = 0;
        switch (source) {
        case 0: data = read_pins(sm_in_base(s), bit_count); break;  /* PINS */
        case 1: data = s->x; break;           /* X */
        case 2: data = s->y; break;           /* Y */
        case 3: data = 0; break;              /* NULL (zeros) */
        case 6: data = s->isr; break;         /* ISR */
        case 7: data = s->osr; break;         /* OSR */
        default: data = 0; break;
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
        uint8_t dest = (arg >> 5) & 0x07;
        uint8_t bit_count = arg & 0x1F;
        if (bit_count == 0) bit_count = 32;

        /* Autopull check: refill OSR if empty */
        if (sm_autopull(s) && s->osr_count >= sm_pull_thresh(s)) {
            uint32_t val;
            if (fifo_pop(&s->tx_fifo, &val)) {
                s->osr = val;
                s->osr_count = 0;
            } else {
                p->fdebug |= 1u << (24 + sm_num);
                s->stalled = 1;
                return;
            }
        }

        /* Extract data from OSR */
        uint32_t data;
        if (sm_out_shift_right(s)) {
            data = s->osr;
            if (bit_count < 32) data &= (1u << bit_count) - 1;
            s->osr = bit_count == 32 ? 0 : s->osr >> bit_count;
        } else {
            data = s->osr >> (32 - bit_count);
            s->osr = bit_count == 32 ? 0 : s->osr << bit_count;
        }
        s->osr_count = s->osr_count + bit_count > 32 ? 32 : s->osr_count + bit_count;

        /* Route data to destination */
        switch (dest) {
        case 0: write_pins(sm_out_base(s), sm_out_count(s), data); break;  /* PINS */
        case 1: s->x = data; break;
        case 2: s->y = data; break;
        case 3: /* NULL (discard) */ break;
        case 4: write_pindirs(sm_out_base(s), sm_out_count(s), data); break;  /* PINDIRS */
        case 5: /* PC */
            s->pc = data & 0x1F;
            return;
        case 6: s->isr = data; s->isr_count = bit_count; break;
        case 7: /* EXEC: execute data as instruction */
            pio_sm_exec(pio_num, sm_num, (uint16_t)data);
            return;
        }
        break;
    }

    /* ----------------------------------------------------------------
     * PUSH / PULL
     * [7] = 0 for PUSH, 1 for PULL
     * [6] = if_full/if_empty flag
     * [5] = block flag
     * ---------------------------------------------------------------- */
    case PIO_OP_PUSH_PULL: {
        int is_pull = (arg >> 7) & 1;
        int ife = (arg >> 6) & 1;   /* if_full (push) / if_empty (pull) */
        int block = (arg >> 5) & 1;

        if (is_pull) {
            /* PULL: TX FIFO → OSR */
            if (ife && s->osr_count < sm_pull_thresh(s)) {
                /* if_empty: only pull if OSR is empty (shift count reached threshold) */
                break;
            }
            uint32_t val;
            if (fifo_pop(&s->tx_fifo, &val)) {
                s->osr = val;
                s->osr_count = 0;
            } else if (block) {
                p->fdebug |= 1u << (24 + sm_num);
                s->stalled = 1;
                return;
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
            if (fifo_push(&s->rx_fifo, s->isr)) {
                s->isr = 0;
                s->isr_count = 0;
            } else if (block) {
                p->fdebug |= 1u << sm_num;
                s->stalled = 1;
                return;
            }
            /* Non-blocking + full: data lost */
        }
        break;
    }

    /* ----------------------------------------------------------------
     * MOV: destination, op, source
     * [7:5] = destination, [4:3] = operation, [2:0] = source
     * ---------------------------------------------------------------- */
    case PIO_OP_MOV: {
        uint8_t dest = (arg >> 5) & 0x07;
        uint8_t op = (arg >> 3) & 0x03;
        uint8_t source = arg & 0x07;

        /* Read source */
        uint32_t val = 0;
        switch (source) {
        case 0: val = read_pins(sm_in_base(s), 32); break;  /* PINS */
        case 1: val = s->x; break;
        case 2: val = s->y; break;
        case 3: val = 0; break;              /* NULL */
        case 5: val = 0; break;  /* STATUS (FIFO level comparison, simplified) */
        case 6: val = s->isr; break;
        case 7: val = s->osr; break;
        default: val = 0; break;
        }

        /* Apply operation */
        switch (op) {
        case 0: /* None */ break;
        case 1: val = ~val; break;          /* Invert */
        case 2: {                           /* Bit-reverse */
            uint32_t r = 0;
            for (int i = 0; i < 32; i++)
                if (val & (1u << i)) r |= (1u << (31 - i));
            val = r;
            break;
        }
        default: break;
        }

        /* Write destination */
        switch (dest) {
        case 0: write_pins(sm_out_base(s), sm_out_count(s), val); break;  /* PINS */
        case 1: s->x = val; break;
        case 2: s->y = val; break;
        case 4: /* EXEC */
            pio_sm_exec(pio_num, sm_num, (uint16_t)val);
            return;
        case 5: s->pc = val & 0x1F; return;  /* PC */
        case 6: s->isr = val; s->isr_count = 0; break;
        case 7: s->osr = val; s->osr_count = 0; break;
        default: break;
        }
        break;
    }

    /* ----------------------------------------------------------------
     * IRQ: clear, wait, index
     * [7] = unused, [6] = clear, [5] = wait, [4:0] = index
     * ---------------------------------------------------------------- */
    case PIO_OP_IRQ: {
        int clr = (arg >> 6) & 1;
        int wait = (arg >> 5) & 1;
        uint8_t index = arg & 0x1F;

        /* Relative IRQ: bit 4 set means index = (irq_num + sm_num) % 4 */
        uint8_t irq_num = index & 0x07;
        if (index & 0x10) {
            irq_num = (index & 4) | (((index & 3) + sm_num) & 3);
        }

        uint32_t flags = p->irq;
        if (clr) {
            p->irq &= ~(1u << irq_num);
        } else if (wait) {
            if (!s->irq_waiting) {
                p->irq |= 1u << irq_num;
                s->irq_waiting = 1;
                pio_touch();
            }
            if (p->irq & (1u << irq_num)) { s->stalled = 1; return; }
            s->irq_waiting = 0;
        } else {
            p->irq |= 1u << irq_num;
        }
        if (p->irq != flags) pio_touch();
        break;
    }

    /* ----------------------------------------------------------------
     * SET: destination, data
     * [7:5] = destination, [4:0] = data (5-bit immediate)
     * ---------------------------------------------------------------- */
    case PIO_OP_SET: {
        uint8_t dest = (arg >> 5) & 0x07;
        uint32_t data = arg & 0x1F;

        switch (dest) {
        case 0: write_pins(sm_set_base(s), sm_set_count(s), data); break;    /* PINS */
        case 1: s->x = data; break;
        case 2: s->y = data; break;
        case 4: write_pindirs(sm_set_base(s), sm_set_count(s), data); break; /* PINDIRS */
        default: break;
        }
        break;
    }

    } /* switch opcode */

    /* Advance PC (unless already set by JMP/OUT PC/MOV PC) */
    sm_advance_pc(s);
}

void pio_sm_exec(int pio_num, int sm_num, uint16_t instr) {
    pio_sm_t *s = &pio_state[pio_num].sm[sm_num];
    sm_side_t side = sm_side(s, instr);
    if (sm_side_dirs(s)) write_pindirs(sm_side_base(s), side.count, side.data);
    else write_pins(sm_side_base(s), side.count, side.data);
    s->delay_count = side.delay;
    s->stalled = 0;
    sm_operate(pio_num, sm_num, s, instr);
}

/* ========================================================================
 * PIO Step: execute one cycle for all enabled SMs
 * ======================================================================== */

static void sm_forced_step(int b, int sm) {
    pio_sm_t *s = &pio_state[b].sm[sm];
    uint8_t pc = s->pc;
    s->quiet_epoch = 0;
    pio_sm_exec(b, sm, s->instr & 0xFFFF);
    s->exec_pending = s->stalled;
    unsigned opcode = s->instr >> 13, dest = (s->instr >> 5) & 7;
    if (opcode != PIO_OP_JMP && !((opcode == PIO_OP_OUT || opcode == PIO_OP_MOV) && dest == 5)) s->pc = pc;
}

/* ========================================================================
 * Rest: time without pio_step
 *
 * A state machine held at its instruction (an empty or a full FIFO, a "wait"
 * whose condition is not met) repeats it on every tick of its clock with the
 * same result, until something outside it changes: a register of the block, a
 * FIFO, an IRQ flag, an output or an input pin. `pio_epoch` counts these
 * changes except the input pins, which are read when asked. A machine whose
 * last repeat changed nothing has "settled".
 *
 * A running machine has ticks that nobody but itself notices as well: delay
 * cycles, "jmp x--" to itself, the count of a PWM program. sm_ahead finds them
 * before they come (`quiet` ticks), the rounds of a count at once.
 *
 * The run loop passes the time that is quiet for every machine
 * (pio_quiet_cycles) without pio_step: `pio_rest` counts the cycles the
 * machines and their clock dividers have to catch up.
 * ======================================================================== */

static uint32_t pio_epoch = 1;
static uint64_t pio_rest_cycles;

void pio_touch(void) {
    if (++pio_epoch == 0) pio_epoch = 1;
}

void pio_rest(uint64_t cycles) { pio_rest_cycles += cycles; }

/* The divider of a state machine in 1/256 of a system cycle (INT = 0 is
 * 65536). */
static uint32_t sm_clock_divisor(const pio_sm_t *s) {
    uint32_t clk_int = (s->clkdiv >> 16) & 0xFFFF;
    return ((clk_int ? clk_int : 65536u) << 8) | ((s->clkdiv >> 8) & 0xFF);
}

/* The state machine the CYW43 model took over as the gSPI bus of the chip. */
static int pio_is_gspi(int pio_num, int sm) {
    return cyw43.enabled && pio_num == cyw43.pio_num && sm == cyw43.pio_sm;
}

/* 1 when `instr`, with the machine as it stands, changes nothing but the
 * registers of the machine and looks at nothing outside it. */
static int sm_is_private(pio_sm_t *s, uint16_t instr) {
    sm_side_t side = sm_side(s, instr);
    if (!pins_hold(sm_side_base(s), side.count, side.data, sm_side_dirs(s))) return 0;
    unsigned dest = (instr >> 5) & 7, source = instr & 7, bits = instr & 0x1F ? instr & 0x1F : 32;
    switch (instr >> 13) {
    case PIO_OP_JMP:
        return dest != 6; /* PIN */
    case PIO_OP_IN:
        return dest != 0 && !(sm_autopush(s) && s->isr_count + bits >= sm_push_thresh(s));
    case PIO_OP_OUT:
        return dest != 0 && dest != 4 && dest != 7 && !(sm_autopull(s) && s->osr_count >= sm_pull_thresh(s));
    case PIO_OP_MOV:
        return dest != 0 && dest != 3 && dest != 4 && source != 0 && source != 5;
    case PIO_OP_SET:
        return dest == 1 || dest == 2;
    default:
        return 0;
    }
}

/* Takes `s`, state machine `sm` of block `b` or a copy of it, through up to
 * `most` ticks in which it is on its own, and returns their number: when it is
 * less, the next tick is for pio_step (or worth another look). `known` ticks
 * have been looked at before.
 *
 * A loop of jumps and "nop"s that comes back to the same jump back with x or y
 * one less takes the same way again until the count meets 0, or the other
 * register if the loop compares them; one that comes back with both unchanged
 * never ends. */
static uint32_t sm_ahead(int b, int sm, pio_sm_t *s, uint32_t most, int known) {
    int look = 64, compares = 0, loop = -1; /* the round began with this jump */
    uint32_t t = 0, x = 0, y = 0, began = 0;
    while (t < most) {
        if (s->delay_count) {
            uint32_t n = most - t < s->delay_count ? most - t : s->delay_count;
            s->delay_count = (uint8_t)(s->delay_count - n);
            t += n;
            continue;
        }
        int pc = s->pc;
        uint16_t instr = pio_state[b].instr_mem[pc] & 0xFFFF;
        if (!known && (!look-- || !sm_is_private(s, instr))) break;
        s->delay_count = sm_side(s, instr).delay;
        sm_operate(b, sm, s, instr);
        t++;
        if ((instr >> 13) != PIO_OP_JMP) {
            if ((instr & 0xE0FFu) != 0xA042u) loop = -1; /* not "nop" */
            continue;
        }
        if (((instr >> 5) & 7) == 5) compares = 1; /* X!=Y */
        if (s->pc > pc) continue;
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
    }
    return t;
}

/* A block without a clock keeps its machines where they are. */
static int pio_stands(int b) { return (power_stopped & POWER_PIO(b)) != 0; }

/* Before anything reads the machines or changes what they depend on. */
static void pio_catch_up(void) {
    if (!pio_rest_cycles) return;
    for (int b = 0; b < (membus_rp2350_mode ? PIO_NUM_BLOCKS : 2); ++b) {
        if (pio_stands(b)) continue;
        for (int sm = 0; sm < PIO_NUM_SM; ++sm) {
            pio_sm_t *s = &pio_state[b].sm[sm];
            if (!(pio_state[b].ctrl & (1u << sm))) continue;
            int64_t divisor = sm_clock_divisor(s);
            int64_t ticks = s->clk_frac_acc + (int64_t)pio_rest_cycles * 256;
            ticks = ticks > 0 ? ticks / divisor : 0;
            s->clk_frac_acc = (int32_t)(s->clk_frac_acc + (int64_t)pio_rest_cycles * 256 - ticks * divisor);
            if (!ticks || s->stalled || pio_is_gspi(b, sm)) continue;
            sm_ahead(b, sm, s, (uint32_t)ticks, 1);
            s->quiet -= (uint32_t)ticks;
        }
    }
    pio_rest_cycles = 0;
}

void pio_settle(void) { pio_catch_up(); }

/* 1 while nothing but a change from outside can move this state machine. */
static int sm_is_waiting(int b, int sm) {
    pio_sm_t *s = &pio_state[b].sm[sm];
    if (!s->stalled || s->settled != pio_epoch) return 0;
    uint16_t instr = pio_state[b].instr_mem[s->pc] & 0xFFFF;
    if ((instr >> 13) == PIO_OP_WAIT && !(instr & 0x40))
        return gpio_input_level(sm_wait_pin(s, instr & 0xFF)) != ((instr >> 7) & 1);
    return 1;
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
        return ((instr >> 5) & 3) == 1 &&
               gpio_input_level((uint8_t)((sm_in_base(s) + (instr & 0x1F)) % 30)) != ((instr >> 7) & 1);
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

uint64_t pio_quiet_cycles(void) {
    uint64_t least = UINT64_MAX;
    for (int b = 0; b < (membus_rp2350_mode ? PIO_NUM_BLOCKS : 2); ++b) {
        pio_block_t *p = &pio_state[b];
        if (pio_stands(b)) continue;
        uint32_t enabled = p->ctrl;
        if (p->sm[0].exec_pending | p->sm[1].exec_pending | p->sm[2].exec_pending | p->sm[3].exec_pending)
            return 0;
        if (!enabled) continue;
        /* The CYW43 driver leaves its gSPI state machine enabled between
         * transfers (it is stopped only to set up the next one). The gSPI
         * model serves that machine's FIFOs itself (FSTAT, RXF, TXF,
         * pio_dreq), so with no transfer in flight the machine has no edge to
         * produce and must not hold the clock at one cycle a step: a sleeping
         * guest would run tens of times slower than real time. */
        if (cyw43.pio_sm >= 0 && pio_is_gspi(b, cyw43.pio_sm) &&
            pio_gspi_is_parked(b, cyw43.pio_sm))
            enabled &= ~(1u << cyw43.pio_sm);
        /* An interrupt line is a level: while an enabled source holds it up,
         * pio_step signals it again after the handler. */
        if (enabled && (((p->irq0_inte | p->irq1_inte) & pio_compute_intr(p)) ||
                        p->irq0_intf || p->irq1_intf))
            return 0;
        for (int sm = 0; sm < PIO_NUM_SM; ++sm) {
            if (!(enabled & (1u << sm)) || sm_is_waiting(b, sm)) continue;
            uint64_t cycles = sm_quiet_cycles(b, sm);
            if (cycles < least) least = cycles;
            if (!least) return 0;
        }
    }
    return least;
}

void pio_forced_step(void) {
    for (int b = 0; b < (membus_rp2350_mode ? PIO_NUM_BLOCKS : 2); ++b)
        for (int sm = 0; sm < PIO_NUM_SM; ++sm)
            if (pio_state[b].sm[sm].exec_pending) sm_forced_step(b, sm);
}

void pio_step(void) {
    pio_catch_up();
    for (int b = 0; b < (membus_rp2350_mode ? PIO_NUM_BLOCKS : 2); b++) {
        pio_block_t *p = &pio_state[b];
        if (pio_stands(b)) continue;
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            pio_sm_t *s = &p->sm[sm];

            /* Check for forced execution (SM_INSTR write) — bypasses clock divider */
            if (s->exec_pending) {
                sm_forced_step(b, sm);
                continue;
            }
            if (!(p->ctrl & (1u << sm))) continue;  /* SM not enabled */

            /* Clock division: CLKDIV register is INT[31:16].FRAC[15:8] */
            int32_t divisor_fp = (int32_t)sm_clock_divisor(s);
            s->clk_frac_acc += 256;  /* Add 1.0 in 16.8 fixed-point */
            if (s->clk_frac_acc < divisor_fp) continue;  /* Not time to execute yet */
            s->clk_frac_acc -= divisor_fp;
            if (s->quiet) s->quiet--;
            else s->quiet_epoch = 0;

            /* Skip if stalled */
            if (s->stalled) {
                /* Re-execute same instruction to re-check condition */
                uint16_t instr = p->instr_mem[s->pc] & 0xFFFF;
                pio_sm_exec(b, sm, instr);
                /* An executed instruction (OUT EXEC, MOV EXEC) that stalls is
                 * fetched anew each time, so it never settles. */
                unsigned op = instr >> 13, dest = (instr >> 5) & 7;
                if (s->stalled && !(op == PIO_OP_OUT && dest == 7) && !(op == PIO_OP_MOV && dest == 4))
                    s->settled = pio_epoch;
                continue;
            }

            /* Delay cycles from the previous instruction's delay/side-set
             * field: burn a cycle without fetching. */
            if (s->delay_count > 0) {
                s->delay_count--;
                continue;
            }

            /* Fetch and execute from instruction memory */
            uint16_t instr = p->instr_mem[s->pc] & 0xFFFF;
            pio_sm_exec(b, sm, instr);
        }
        /* Check IRQs after stepping all SMs in this block */
        pio_check_irq(b);
    }
}

/* ========================================================================
 * Init
 * ======================================================================== */

void pio_init(void) {
    memset(pio_state, 0, sizeof(pio_state));
    pio_rest_cycles = 0;
    for (int b = 0; b < PIO_NUM_BLOCKS; b++) {
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            /* Default CLKDIV: INT=1, FRAC=0 (run every cycle) */
            pio_state[b].sm[sm].clkdiv = (1u << 16);
            /* Default EXECCTRL: WRAP_TOP=31, STATUS_SEL=0 */
            pio_state[b].sm[sm].execctrl = (31u << 12);  /* wrap_top=31 */
            /* Default SHIFTCTRL: PULL_THRESH=0, PUSH_THRESH=0, both autopush/pull off */
            pio_state[b].sm[sm].shiftctrl = (1u << 18) | (1u << 19);  /* IN/OUT shift right */
            pio_state[b].sm[sm].osr_count = 32;
            sm_clear_fifos(&pio_state[b].sm[sm]);
        }
    }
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

uint32_t pio_read32(int pio_num, uint32_t offset) {
    pio_block_t *p = &pio_state[pio_num];
    int mapped = pio_reg_offset(offset);
    if (mapped < 0) return 0;
    offset = (uint32_t)mapped;
    pio_catch_up();

    switch (offset) {
    case PIO_CTRL:
        return p->ctrl;

    case PIO_FSTAT: {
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

    case PIO_FLEVEL: {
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

    case PIO_DBG_PADOUT:
        return 0;

    case PIO_DBG_PADOE:
        return 0;

    case PIO_DBG_CFGINFO:
        return (PIO_FIFO_DEPTH << 16) | (PIO_INSTR_MEM_SIZE << 8) | (PIO_NUM_SM << 0);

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

void pio_write32(int pio_num, uint32_t offset, uint32_t val) {
    pio_block_t *p = &pio_state[pio_num];
    int mapped = pio_reg_offset(offset);
    if (mapped < 0) return;
    offset = (uint32_t)mapped;
    pio_catch_up();
    pio_touch();

    switch (offset) {
    case PIO_CTRL: {
        /* SM_ENABLE bits [3:0] are level state (SDK pio_sm_set_enabled
         * uses hw_set_bits/hw_clear_bits aliases, which OR/AND before
         * calling here — so a plain store of val&mask is correct). */
        uint32_t was = p->ctrl;
        p->ctrl = val & PIO_CTRL_SM_ENABLE_MASK;
        int gspi = cyw43.pio_sm >= 0 && pio_is_gspi(pio_num, cyw43.pio_sm);
        if (gspi && (was & ~p->ctrl & (1u << cyw43.pio_sm)))
            cyw43_pio_sm_stop();

        /* SM_RESTART [7:4]: reset SMs (strobe, self-clearing) */
        uint8_t restart = (val >> 4) & 0x0F;
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            if (restart & (1u << sm)) {
                pio_sm_t *s = &p->sm[sm];
                s->stalled = 0;
                s->isr = 0;
                s->isr_count = 0;
                s->osr_count = 32;
                s->exec_pending = 0;
                s->delay_count = 0;
                s->irq_waiting = 0;
                /* Notify CYW43 intercept of SM restart */
                if (pio_is_gspi(pio_num, sm))
                    cyw43_pio_sm_restart();
                /* W6300 bridge parser restart (per-transaction reset):
                 * the driver calls pio_sm_restart() at the start of
                 * EVERY transaction before pushing the new frame's
                 * bytes, and pio_sm_clear_fifos() after. The armed
                 * flag is NOT touched here (it is set by PINCTRL
                 * writes at open time and persists). Parser state
                 * (phase/hdr/quad) and the setup_skip counter are reset
                 * — matching the real SM restart semantics where stale
                 * X/Y/state does not leak into the next transaction.
                 * (Reads need no queue handling: RXF serves the model
                 * on-demand, so there is nothing to preserve or drop.) */
                {
                    extern void w6300_pio_sm_restart(int pio_num, int sm);
                    w6300_pio_sm_restart(pio_num, sm);
                }
            }
        }

        if (gspi && (p->ctrl & ~was & (1u << cyw43.pio_sm)))
            cyw43_pio_sm_go(1);

        /* CLKDIV_RESTART [11:8]: restart clock dividers (strobe, self-clearing) */
        uint8_t clkdiv_restart = (val >> 8) & 0x0F;
        for (int sm = 0; sm < PIO_NUM_SM; sm++) {
            if (clkdiv_restart & (1u << sm)) {
                p->sm[sm].clk_frac_acc = 0;
            }
        }
        break;
    }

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
            int32_t old = (int32_t)sm_clock_divisor(s), left = old - s->clk_frac_acc;
            s->clkdiv = val;
            s->clk_frac_acc = old == 256 && left <= 256 ? 0 : (int32_t)sm_clock_divisor(s) - left;
            break;
        }
        case 0x04: s->execctrl = val; break;
        case 0x08:
            if ((s->shiftctrl ^ val) & 0xc0000000u) {
                s->shiftctrl = val;
                sm_clear_fifos(s);
            } else s->shiftctrl = val;
            break;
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
            s->irq_waiting = 0;  /* a wait it is taken out of has ended */
            s->exec_pending = 1;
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
    pio_touch();
    return fifo_push(&s->tx_fifo, word) ? 0 : -1;
}

int picoemu_pio_rx_pop(int block, int sm, uint32_t *word) {
    pio_sm_t *s = pio_tap_sm(block, sm);
    if (!s || !word) return -1;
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
