/*
 * RP2040 / RP2350 DMA Controller Emulation
 *
 * The legacy native path runs synchronous transfers. The product bridge
 * (RP2040 and RP2350) opts into shared-clock DMA beats paced by the PIO
 * FIFO, ADC, SPI and UART DREQs.
 *
 * Supports:
 * - READ_ADDR / WRITE_ADDR with optional increment
 * - DATA_SIZE: byte, halfword, word
 * - TRANS_COUNT transfers per trigger
 * - CHAIN_TO: automatically triggers another channel on completion
 * - IRQ_QUIET: suppress interrupt on completion
 * - Global INTR/INTE/INTF/INTS interrupt registers
 * - All 4 alias register layouts per channel
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include "dma.h"
#include "emulator.h"
#include "nvic.h"
#include "pio.h"
#include "adc.h"
#include "spi.h"
#include "uart.h"
#include "devtools.h"

dma_state_t dma_state;
static int paced;
static unsigned next_channel;
static uint32_t busy_channels;
static unsigned channel_count(void) { return membus_rp2350_mode ? 16 : 12; }
void dma_set_paced(int enabled) { paced = enabled; }

/* ========================================================================
 * CTRL layout and DREQ numbering per chip
 *
 * RP2350 moved several CTRL fields (BSWAP 22->24, IRQ_QUIET 21->23,
 * INCR_WRITE 5->6, CHAIN_TO 14:11->16:13, ...) and added INCR_READ_REV (5)
 * and INCR_WRITE_REV (7); its DREQs number PIO0..PIO2 0-23, SPI and UART
 * 24-31 and the ADC 48 (RP2350 datasheet 12.6.10, CH0_CTRL_TRIG; RP2040:
 * PIO0, PIO1 0-15, SPI and UART 16-23, ADC 36). DREQ 63 is the permanent
 * request on both.
 * ======================================================================== */

typedef struct {
    uint32_t incr_write, incr_read_rev, incr_write_rev, ring_sel;
    uint32_t irq_quiet, bswap, busy;
    unsigned ring_shift, chain_shift, treq_shift;
    unsigned channels, dreq_pio_end, dreq_adc;
    uint32_t count_mask;   /* TRANS_COUNT: RP2350 has MODE in 31:28 */
} dma_layout_t;

static const dma_layout_t layout_rp2040 = {
    DMA_CTRL_INCR_WRITE, 0, 0, DMA_CTRL_RING_SEL,
    DMA_CTRL_IRQ_QUIET, DMA_CTRL_BSWAP, DMA_CTRL_BUSY,
    DMA_CTRL_RING_SIZE_SHIFT, DMA_CTRL_CHAIN_TO_SHIFT, DMA_CTRL_TREQ_SEL_SHIFT,
    12, 16, 36, 0xFFFFFFFFu,
};
static const dma_layout_t layout_rp2350 = {
    DMA_CTRL_RP2350_INCR_WRITE, 1u << 5, 1u << 7, DMA_CTRL_RP2350_RING_SEL,
    DMA_CTRL_RP2350_IRQ_QUIET, DMA_CTRL_RP2350_BSWAP, DMA_CTRL_RP2350_BUSY,
    DMA_CTRL_RP2350_RING_SIZE_SHIFT, DMA_CTRL_RP2350_CHAIN_TO_SHIFT,
    DMA_CTRL_RP2350_TREQ_SEL_SHIFT,
    16, 24, 48, 0x0FFFFFFFu,
};
static const dma_layout_t *layout(void) {
    return membus_rp2350_mode ? &layout_rp2350 : &layout_rp2040;
}

/* RP2350 TRANS_COUNT.MODE (datasheet 12.6.2.2.1). */
#define DMA_MODE_TRIGGER_SELF 0x1u
#define DMA_MODE_ENDLESS      0xFu
static unsigned count_mode(const dma_channel_t *c) {
    return membus_rp2350_mode ? c->trans_count >> 28 : 0;
}

/* Next address: the transfer size times -1, 0, 1 or 2 by INCR and INCR_REV
 * (RP2350 datasheet 12.6.2.1.1; RP2040 has no REV bits), and inside a ring
 * of 2^RING_SIZE bytes "only the lower n bits of the address will change". */
static uint32_t next_addr(uint32_t addr, int incr, int rev, uint32_t size,
                          uint32_t ring_mask) {
    int32_t mult = incr ? (rev ? -1 : 1) : (rev ? 2 : 0);
    uint32_t next = addr + (uint32_t)(mult * (int32_t)size);
    return (addr & ~ring_mask) | (next & ring_mask);
}

/* One bus transfer (read, optional byte swap, write) and the address
 * update. */
static void dma_beat(dma_channel_t *c, const dma_layout_t *l) {
    unsigned size = (c->ctrl & DMA_CTRL_DATA_SIZE_MASK) >> DMA_CTRL_DATA_SIZE_SHIFT;
    uint32_t step = 1u << (size > 2 ? 2 : size);
    uint32_t v = step == 1 ? mem_read8(c->read_addr)
               : step == 2 ? mem_read16(c->read_addr) : mem_read32(c->read_addr);
    if (c->ctrl & l->bswap) {
        if (step == 2) v = __builtin_bswap16((uint16_t)v);
        if (step == 4) v = __builtin_bswap32(v);
    }
    if (step == 1) mem_write8(c->write_addr, (uint8_t)v);
    else if (step == 2) mem_write16(c->write_addr, (uint16_t)v);
    else mem_write32(c->write_addr, v);
    unsigned ring = (c->ctrl >> l->ring_shift) & 15;
    uint32_t mask = ring ? (1u << ring) - 1 : 0xFFFFFFFFu;
    int ring_write = (c->ctrl & l->ring_sel) != 0;
    c->read_addr = next_addr(c->read_addr, (c->ctrl & DMA_CTRL_INCR_READ) != 0,
                             (c->ctrl & l->incr_read_rev) != 0, step,
                             ring_write ? 0xFFFFFFFFu : mask);
    c->write_addr = next_addr(c->write_addr, (c->ctrl & l->incr_write) != 0,
                              (c->ctrl & l->incr_write_rev) != 0, step,
                              ring_write ? mask : 0xFFFFFFFFu);
}

/* ========================================================================
 * SPI and UART requests
 *
 * Eight DREQs after those of the PIO, in the same order on both chips: SPI0
 * TX, SPI0 RX, SPI1 TX, SPI1 RX, UART0 TX, UART0 RX, UART1 TX, UART1 RX. The
 * TXDMAE and RXDMAE bits of the block's DMACR enable them. A frame written to
 * the data register leaves at once in these models, so for DMA the wire sets
 * the pace: the next frame is asked for when the previous one, at the bit
 * rate of the block, has gone.
 * ======================================================================== */

#define SERIAL_DREQS  8u
#define DMACR_RXDMAE  1u
#define DMACR_TXDMAE  2u

static uint64_t wire_free[SERIAL_DREQS / 2];  /* SPI0, SPI1, UART0, UART1 */

/* System cycles of one frame (clk_peri = clk_sys). */
static uint32_t frame_cycles(unsigned port) {
    if (port < 2) {
        const spi_state_t *s = &spi_state[port];
        uint32_t prescale = s->cpsr & 0xFEu;
        uint32_t bit = (prescale ? prescale : 2u) * (((s->cr0 >> 8) & 0xFFu) + 1u);
        return ((s->cr0 & 0xFu) + 1u) * bit;
    }
    const uart_state_t *u = &uart_state[port - 2];
    uint32_t lcr = u->lcr_h;
    uint32_t bits = 1u + 5u + ((lcr >> 5) & 3u) + ((lcr >> 1) & 1u) + 1u + ((lcr >> 3) & 1u);
    uint32_t cycles = bits * ((u->ibrd << 6) + u->fbrd) / 4u;  /* 16 clocks a bit, divisor x 64 */
    return cycles ? cycles : 1u;
}

/* A frame starts now. A request answered a cycle late moves no later frame. */
static void wire_take(unsigned port) {
    uint32_t frame = frame_cycles(port);
    if (global_cycle_count > wire_free[port] + frame) wire_free[port] = global_cycle_count;
    wire_free[port] += frame;
}

int dma_spi_busy(int n) { return global_cycle_count < wire_free[n & 1]; }

static uint32_t serial_dmacr(unsigned port) {
    return port < 2 ? spi_state[port].dmacr : uart_state[port - 2].dmacr;
}

static int serial_dreq(unsigned req) {
    unsigned port = req / 2;
    uint32_t dmacr = serial_dmacr(port);
    if (!(req & 1)) return (dmacr & DMACR_TXDMAE) && global_cycle_count >= wire_free[port];
    int count = port < 2 ? spi_state[port].rx_count : (int)uart_state[port - 2].rx_count;
    return (dmacr & DMACR_RXDMAE) && count > 0;
}

static int dreq_ready(unsigned req, const dma_layout_t *l) {
    if (req == 63) return 1;
    if (req < l->dreq_pio_end) return pio_dreq(req);
    if (req < l->dreq_pio_end + SERIAL_DREQS) return serial_dreq(req - l->dreq_pio_end);
    if (req == l->dreq_adc) return adc_dreq();
    return 0; /* I2C, PWM and pacing-timer DREQs stall */
}

static unsigned channel_treq(const dma_channel_t *c, const dma_layout_t *l) {
    return (c->ctrl >> l->treq_shift) & 63u;
}

int dma_has_work(void) {
    if (!busy_channels) return 0;
    const dma_layout_t *l = layout();
    for (uint32_t left = busy_channels; left; left &= left - 1) {
        const dma_channel_t *c = &dma_state.ch[__builtin_ctz(left)];
        if ((c->ctrl & DMA_CTRL_EN) && dreq_ready(channel_treq(c, l), l)) return 1;
    }
    return 0;
}

uint32_t dma_wait_cycles(void) {
    uint32_t wait = UINT32_MAX;
    if (!busy_channels) return wait;
    const dma_layout_t *l = layout();
    for (uint32_t left = busy_channels; left; left &= left - 1) {
        const dma_channel_t *c = &dma_state.ch[__builtin_ctz(left)];
        unsigned req = channel_treq(c, l) - l->dreq_pio_end;
        if (!(c->ctrl & DMA_CTRL_EN) || req >= SERIAL_DREQS || (req & 1)) continue;
        if (!(serial_dmacr(req / 2) & DMACR_TXDMAE)) continue;
        uint64_t free = wire_free[req / 2];
        uint64_t due = free > global_cycle_count ? free - global_cycle_count : 0;
        if (due < wait) wait = (uint32_t)due;
    }
    return wait;
}

/* ========================================================================
 * Initialization
 * ======================================================================== */

void dma_init(void) {
    memset(&dma_state, 0, sizeof(dma_state));
    memset(wire_free, 0, sizeof(wire_free));
    busy_channels = next_channel = 0;
    /* Default CHAIN_TO = self (no chaining) for each channel */
    int rp2350 = membus_rp2350_mode;
    for (int i = 0; i < DMA_NUM_CHANNELS; i++) {
        dma_state.ch[i].ctrl = (uint32_t)i <<
            (rp2350 ? DMA_CTRL_RP2350_CHAIN_TO_SHIFT : DMA_CTRL_CHAIN_TO_SHIFT);
    }
}

/* ========================================================================
 * Address Matching
 * ======================================================================== */

int dma_match(uint32_t addr) {
    uint32_t base = addr & ~0x3000;  /* Strip atomic alias bits */
    return (base >= DMA_BASE && base < DMA_BASE + DMA_BLOCK_SIZE) ? 1 : 0;
}

/* ========================================================================
 * DMA Transfer Engine
 *
 * Performs an immediate synchronous transfer for the given channel.
 * This is called when a trigger register is written.
 * ======================================================================== */

static void dma_do_transfer(int ch_idx) {
    dma_channel_t *c = &dma_state.ch[ch_idx];
    const dma_layout_t *l = layout();
    if (paced) {
        if ((unsigned)ch_idx >= l->channels || !(c->ctrl & DMA_CTRL_EN) ||
            (busy_channels & (1u << ch_idx))) return;
        c->trans_count = c->reload_count;
        if (!(c->trans_count & l->count_mask)) return;
        c->ctrl |= l->busy;
        busy_channels |= 1u << ch_idx;
        return;
    }

    if (!(c->ctrl & DMA_CTRL_EN))
        return;

    int rp2350 = membus_rp2350_mode;

    uint32_t count = c->trans_count & l->count_mask;
    if (count == 0)
        return;

    int data_size = (c->ctrl & DMA_CTRL_DATA_SIZE_MASK) >> DMA_CTRL_DATA_SIZE_SHIFT;    int incr_read  = (c->ctrl & DMA_CTRL_INCR_READ)  ? 1 : 0;
    int incr_write = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_INCR_WRITE
                                        : DMA_CTRL_INCR_WRITE)) ? 1 : 0;
    int bswap      = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_BSWAP
                                        : DMA_CTRL_BSWAP))      ? 1 : 0;
    { static int den = -1; if (den < 0) den = getenv("PICOEMU_CYW43_TRACE") ? 1 : 0;
      if (den) fprintf(stderr, "[DMA-TRACE] ch=%d count=%u ctrl=0x%08X size=%d r=%d w=%d swap=%d src=0x%08X dst=0x%08X\n",
                       ch_idx, count, c->ctrl, data_size, incr_read, incr_write, bswap, c->read_addr, c->write_addr); }
    { static int wtr = -1; if (wtr < 0) wtr = getenv("PICOEMU_W6300_TRACE") ? 1 : 0;
      if (wtr) {
          int p = pio_match(c->write_addr);
          int pr = pio_match(c->read_addr);
          if (p >= 0 || pr >= 0)
              fprintf(stderr, "[W6300-QSPI] DMA ch=%d count=%u size=%d r=%d w=%d src=0x%08X%s dst=0x%08X%s\n",
                      ch_idx, count, data_size, incr_read, incr_write,
                      c->read_addr, pr >= 0 ? " (PIO)" : "",
                      c->write_addr, p >= 0 ? " (PIO)" : "");
      } }

    for (uint32_t i = 0; i < count; i++)
        dma_beat(c, l);
    c->trans_count = 0;  /* Transfer complete */

    /* Set interrupt if not IRQ_QUIET */
    if (!(c->ctrl & (rp2350 ? DMA_CTRL_RP2350_IRQ_QUIET : DMA_CTRL_IRQ_QUIET))) {
        dma_state.intr |= (1u << ch_idx);
        /* Signal NVIC if enabled in INTE0 or INTE1 */
        if (dma_state.inte0 & (1u << ch_idx))
            nvic_signal_rp2350_irq(IRQ_DMA_IRQ_0);
        if (dma_state.inte1 & (1u << ch_idx))
            nvic_signal_rp2350_irq(IRQ_DMA_IRQ_1);
    }

    /* Chain: if CHAIN_TO != self, trigger the chained channel */
    int chain_to = (c->ctrl & (rp2350 ? DMA_CTRL_RP2350_CHAIN_TO_MASK
                                      : DMA_CTRL_CHAIN_TO_MASK)) >>
                   (rp2350 ? DMA_CTRL_RP2350_CHAIN_TO_SHIFT
                           : DMA_CTRL_CHAIN_TO_SHIFT);
    if (chain_to != ch_idx && chain_to < DMA_NUM_CHANNELS) {
        dma_do_transfer(chain_to);
    }
}

/* Product bridge: one granted bus beat per system tick. FIFO DREQ is a
 * level request, not permission to drain the whole block synchronously.
 * The DREQs of I2C, PWM and the pacing timers remain stalled until their
 * models expose them.
 * RP2350 TRANS_COUNT.MODE: TRIGGER_SELF re-triggers the channel after the
 * CHAIN_TO trigger, ENDLESS never decrements (datasheet 12.6.2.2.1). */
void dma_tick(void) {
    if (!busy_channels) return;
    const dma_layout_t *l = layout();
    for (unsigned i = 0; i < l->channels; ++i) {
        unsigned ch = (next_channel + i) % l->channels;
        dma_channel_t *c = &dma_state.ch[ch];
        if (!(busy_channels & (1u << ch)) || !(c->ctrl & DMA_CTRL_EN)) continue;
        unsigned treq = channel_treq(c, l), serial = treq - l->dreq_pio_end;
        if (!dreq_ready(treq, l)) continue;
        if (serial < SERIAL_DREQS && !(serial & 1)) wire_take(serial / 2);
        dma_beat(c, l);
        unsigned mode = count_mode(c);
        if (mode != DMA_MODE_ENDLESS) c->trans_count--;
        if (!(c->trans_count & l->count_mask)) {
            c->ctrl &= ~l->busy;
            busy_channels &= ~(1u << ch);
            if (!(c->ctrl & l->irq_quiet)) dma_state.intr |= 1u << ch;
            unsigned chain = (c->ctrl >> l->chain_shift) & 15;
            if (chain != ch && chain < l->channels) dma_do_transfer((int)chain);
            if (mode == DMA_MODE_TRIGGER_SELF) dma_do_transfer((int)ch);
        }
        next_channel = (ch + 1) % l->channels;
        break;
    }
}

static void dma_check_irq(void) {
    if ((dma_state.intr & dma_state.inte0) | dma_state.intf0) nvic_signal_rp2350_irq(IRQ_DMA_IRQ_0);
    if ((dma_state.intr & dma_state.inte1) | dma_state.intf1) nvic_signal_rp2350_irq(IRQ_DMA_IRQ_1);
}
void dma_refresh_irq(void) { dma_check_irq(); }
/* ========================================================================
 * Channel Register Access Helpers
 *
 * Each channel has 4 alias layouts (0x00-0x3F within the channel block).
 * All aliases access the same 4 fields (CTRL, READ_ADDR, WRITE_ADDR,
 * TRANS_COUNT) but in different orders. The last register in each alias
 * is the "trigger" register — writing it starts a transfer.
 *
 * Alias 0: READ_ADDR, WRITE_ADDR, TRANS_COUNT, CTRL_TRIG
 * Alias 1: CTRL, READ_ADDR, WRITE_ADDR, TRANS_COUNT_TRIG
 * Alias 2: CTRL, TRANS_COUNT, READ_ADDR, WRITE_ADDR_TRIG
 * Alias 3: CTRL, WRITE_ADDR, TRANS_COUNT, READ_ADDR_TRIG
 * ======================================================================== */

/* Map alias register offset (0x00-0x3F) to field + is_trigger */
enum dma_field { F_CTRL, F_READ, F_WRITE, F_COUNT };

static void ch_field_write(int ch, enum dma_field f, uint32_t val, int trigger) {
    dma_channel_t *c = &dma_state.ch[ch];
    switch (f) {
    case F_CTRL:
        /* Preserve read-only bits; handle W1C for error flags.
         * BUSY position is arch-dependent (RP2040:24, RP2350:26) —
         * using the wrong mask silently strips RP2350 BSWAP (bit 24). */
        {
            uint32_t w1c = val & (DMA_CTRL_WRITE_ERROR | DMA_CTRL_READ_ERROR);
            c->ctrl &= ~w1c;  /* Clear error flags that are written as 1 */
            /* Write all other writable bits */
            uint32_t busy = membus_rp2350_mode ? DMA_CTRL_RP2350_BUSY : DMA_CTRL_BUSY;
            uint32_t writable = ~(busy | DMA_CTRL_AHB_ERROR |
                                  DMA_CTRL_WRITE_ERROR | DMA_CTRL_READ_ERROR);
            c->ctrl = (c->ctrl & ~writable) | (val & writable);
        }
        break;
    case F_READ:  c->read_addr = val; break;
    case F_WRITE: c->write_addr = val; break;
    case F_COUNT:
        c->reload_count = val;
        if (!(paced && (busy_channels & (1u << ch)))) c->trans_count = val;
        break;
    }
    if (trigger) {
        if (paced && f != F_CTRL && !val) {
            if (c->ctrl & layout()->irq_quiet) dma_state.intr |= 1u << ch;
        } else dma_do_transfer(ch);
    }
}

static uint32_t ch_field_read(int ch, enum dma_field f) {
    dma_channel_t *c = &dma_state.ch[ch];
    switch (f) {
    case F_CTRL:  return c->ctrl;
    case F_READ:  return c->read_addr;
    case F_WRITE: return c->write_addr;
    case F_COUNT: return c->trans_count;
    }
    return 0;
}

/* Alias layout tables: [alias][reg_within_alias] -> field */
static const enum dma_field alias_layout[4][4] = {
    /* Alias 0 */ { F_READ,  F_WRITE, F_COUNT, F_CTRL  },
    /* Alias 1 */ { F_CTRL,  F_READ,  F_WRITE, F_COUNT },
    /* Alias 2 */ { F_CTRL,  F_COUNT, F_READ,  F_WRITE },
    /* Alias 3 */ { F_CTRL,  F_WRITE, F_COUNT, F_READ  },
};

/* RP2350 has four DMA IRQs, so its global registers after INTS1 sit 0x20
 * higher (TIMER0 0x440, MULTI_CHAN_TRIGGER 0x450, ..., CHAN_ABORT 0x464,
 * N_CHANNELS 0x468; RP2350 datasheet 12.6.10). Map them onto the RP2040
 * offsets; INTR2/3, INTE2/3, INTF2/3, INTS2/3 (0x420-0x43c) are not
 * modelled (-1). */
static int global_offset(uint32_t offset) {
    if (!membus_rp2350_mode || offset < 0x420) return (int)offset;
    if (offset < 0x440) return -1;
    return (int)offset - 0x20;
}

/* ========================================================================
 * Register Read
 * ======================================================================== */

uint32_t dma_read32(uint32_t offset) {
    /* Per-channel registers: 12 channels * 0x40 = 0x300 */
    if (offset < channel_count() * DMA_CH_STRIDE) {
        int ch = offset / DMA_CH_STRIDE;
        int reg = offset % DMA_CH_STRIDE;
        int alias = reg / 0x10;         /* 0-3 */
        int field_idx = (reg % 0x10) / 4;  /* 0-3 */
        return ch_field_read(ch, alias_layout[alias][field_idx]);
    }

    /* Global registers */
    int g = global_offset(offset);
    if (g < 0) return 0;
    switch ((uint32_t)g) {
    case DMA_INTR:  return dma_state.intr;
    case DMA_INTE0: return dma_state.inte0;
    case DMA_INTF0: return dma_state.intf0;
    case DMA_INTS0: return (dma_state.intr & dma_state.inte0) | dma_state.intf0;
    case DMA_INTE1: return dma_state.inte1;
    case DMA_INTF1: return dma_state.intf1;
    case DMA_INTS1: return (dma_state.intr & dma_state.inte1) | dma_state.intf1;
    case DMA_TIMER0: return dma_state.timer[0];
    case DMA_TIMER1: return dma_state.timer[1];
    case DMA_TIMER2: return dma_state.timer[2];
    case DMA_TIMER3: return dma_state.timer[3];
    case DMA_MULTI_CHAN_TRIGGER: return 0;  /* Write-only */
    case DMA_SNIFF_CTRL: return dma_state.sniff_ctrl;
    case DMA_SNIFF_DATA: return dma_state.sniff_data;
    case DMA_FIFO_LEVELS: return 0;  /* All FIFOs empty */
    case DMA_CHAN_ABORT: return 0;    /* Write-only */
    case DMA_N_CHANNELS: return channel_count();
    default: return 0;
    }
}

/* ========================================================================
 * Register Write
 * ======================================================================== */

void dma_write32(uint32_t offset, uint32_t val) {
    /* Per-channel registers */
    if (offset < channel_count() * DMA_CH_STRIDE) {
        int ch = offset / DMA_CH_STRIDE;
        int reg = offset % DMA_CH_STRIDE;
        int alias = reg / 0x10;
        int field_idx = (reg % 0x10) / 4;
        /* Last register in each alias block is the trigger */
        int is_trigger = (field_idx == 3);
        ch_field_write(ch, alias_layout[alias][field_idx], val, is_trigger);
        return;
    }

    /* Global registers */
    int g = global_offset(offset);
    switch (g < 0 ? 0xFFFFFFFFu : (uint32_t)g) {
    case DMA_INTR:
    case DMA_INTS0:
    case DMA_INTS1:
        /* Write-1-to-clear */
        dma_state.intr &= ~val;
        break;
    case DMA_INTE0:
        dma_state.inte0 = val & ((1u << channel_count()) - 1);
        break;
    case DMA_INTF0:
        dma_state.intf0 = val & ((1u << channel_count()) - 1);
        break;
    case DMA_INTE1:
        dma_state.inte1 = val & ((1u << channel_count()) - 1);
        break;
    case DMA_INTF1:
        dma_state.intf1 = val & ((1u << channel_count()) - 1);
        break;
    case DMA_TIMER0: dma_state.timer[0] = val; break;
    case DMA_TIMER1: dma_state.timer[1] = val; break;
    case DMA_TIMER2: dma_state.timer[2] = val; break;
    case DMA_TIMER3: dma_state.timer[3] = val; break;
    case DMA_MULTI_CHAN_TRIGGER:
        /* Trigger all channels indicated by set bits */
        for (int i = 0; i < channel_count(); i++) {
            if (val & (1u << i)) {
                dma_do_transfer(i);
            }
        }
        break;
    case DMA_SNIFF_CTRL:
        dma_state.sniff_ctrl = val;
        break;
    case DMA_SNIFF_DATA:
        dma_state.sniff_data = val;
        break;
    case DMA_CHAN_ABORT:
        /* Abort channels - for our synchronous model, transfers are already complete.
         * Just clear trans_count for indicated channels. */
        for (int i = 0; i < channel_count(); i++) {
            if (val & (1u << i)) {
                dma_state.ch[i].trans_count = 0;
                dma_state.ch[i].ctrl &= ~layout()->busy;
                busy_channels &= ~(1u << i);
            }
        }
        break;
    default:
        break;
    }
    if (paced) dma_check_irq();
}
