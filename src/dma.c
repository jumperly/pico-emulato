/*
 * RP2040 DMA Controller Emulation
 *
 * The legacy native path runs synchronous transfers. The product RP2040
 * bridge opts into shared-clock DMA beats and PIO FIFO DREQ backpressure.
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

dma_state_t dma_state;
static int paced;
static unsigned next_channel;
static uint32_t busy_channels;
static unsigned channel_count(void) { return membus_rp2350_mode ? 16 : 12; }
void dma_set_paced(int enabled) { paced = enabled; }
int dma_has_work(void) { return busy_channels != 0; }

/* ========================================================================
 * Initialization
 * ======================================================================== */

void dma_init(void) {
    memset(&dma_state, 0, sizeof(dma_state));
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
    if (paced && !membus_rp2350_mode) {
        if (ch_idx >= 12 || !(c->ctrl & DMA_CTRL_EN) || (busy_channels & (1u << ch_idx))) return;
        c->trans_count = c->reload_count;
        if (!c->trans_count) return;
        c->ctrl |= DMA_CTRL_BUSY;
        busy_channels |= 1u << ch_idx;
        return;
    }

    if (!(c->ctrl & DMA_CTRL_EN))
        return;

    /* RP2350 moved several CTRL fields (BSWAP 22->24, IRQ_QUIET 21->23,
     * INCR_WRITE 5->6, CHAIN_TO 14:11->16:13, ...). Decode by arch. */
    int rp2350 = membus_rp2350_mode;

    uint32_t count = c->trans_count;
    if (rp2350)
        count &= 0x0FFFFFFFu;  /* TRANS_COUNT is 28-bit + MODE[31:28] on RP2350 */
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

    uint32_t src = c->read_addr;
    uint32_t dst = c->write_addr;
    uint32_t step;


    switch (data_size) {
    case DMA_SIZE_BYTE:     step = 1; break;
    case DMA_SIZE_HALFWORD: step = 2; break;
    default:                step = 4; break;  /* DMA_SIZE_WORD */
    }

    for (uint32_t i = 0; i < count; i++) {
        switch (data_size) {
        case DMA_SIZE_BYTE: {
            uint8_t val = mem_read8(src);
            mem_write8(dst, val);
            break;
        }
        case DMA_SIZE_HALFWORD: {
            uint16_t val = mem_read16(src);
            if (bswap) val = (uint16_t)((val >> 8) | (val << 8));
            mem_write16(dst, val);
            break;
        }
        default: {  /* WORD */
            uint32_t val = mem_read32(src);
            if (bswap) val = ((val >> 24) & 0xFF) | ((val >> 8) & 0xFF00) |
                             ((val << 8) & 0xFF0000) | ((val << 24) & 0xFF000000);
            mem_write32(dst, val);
            break;
        }
        }

        if (incr_read)  src += step;
        if (incr_write) dst += step;
    }

    /* Update addresses to final positions */
    c->read_addr = src;
    c->write_addr = dst;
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

/* Product RP2040: one granted bus beat per system tick. FIFO DREQ is a
 * level request, not permission to drain the whole block synchronously.
 * Other peripheral DREQs remain stalled until their models expose them. */
void dma_tick(void) {
    if (!busy_channels) return;
    for (unsigned i = 0; i < 12; ++i) {
        unsigned ch = (next_channel + i) % 12;
        dma_channel_t *c = &dma_state.ch[ch];
        if (!(busy_channels & (1u << ch)) || !(c->ctrl & DMA_CTRL_EN)) continue;
        unsigned req = (c->ctrl >> DMA_CTRL_TREQ_SEL_SHIFT) & 63;
        if (!(req == 63 || (req < 16 && pio_dreq(req)) || (req == 36 && adc_dreq()))) continue;
        unsigned size = (c->ctrl >> DMA_CTRL_DATA_SIZE_SHIFT) & 3;
        unsigned step = 1u << (size > 2 ? 2 : size);
        uint32_t v = step == 1 ? mem_read8(c->read_addr) : step == 2 ? mem_read16(c->read_addr) : mem_read32(c->read_addr);
        if (c->ctrl & DMA_CTRL_BSWAP) {
            if (step == 2) v = __builtin_bswap16(v);
            if (step == 4) v = __builtin_bswap32(v);
        }
        if (step == 1) mem_write8(c->write_addr, v);
        else if (step == 2) mem_write16(c->write_addr, v);
        else mem_write32(c->write_addr, v);
        unsigned ring = (c->ctrl >> DMA_CTRL_RING_SIZE_SHIFT) & 15;
        uint32_t mask = ring ? (1u << ring) - 1 : 0xffffffffu;
        if (c->ctrl & DMA_CTRL_INCR_READ) {
            uint32_t m = (c->ctrl & DMA_CTRL_RING_SEL) ? 0xffffffffu : mask;
            c->read_addr = (c->read_addr & ~m) | ((c->read_addr + step) & m);
        }
        if (c->ctrl & DMA_CTRL_INCR_WRITE) {
            uint32_t m = (c->ctrl & DMA_CTRL_RING_SEL) ? mask : 0xffffffffu;
            c->write_addr = (c->write_addr & ~m) | ((c->write_addr + step) & m);
        }
        if (--c->trans_count == 0) {
            c->ctrl &= ~DMA_CTRL_BUSY;
            busy_channels &= ~(1u << ch);
            if (!(c->ctrl & DMA_CTRL_IRQ_QUIET)) dma_state.intr |= 1u << ch;
            unsigned chain = (c->ctrl >> DMA_CTRL_CHAIN_TO_SHIFT) & 15;
            if (chain != ch && chain < 12) dma_do_transfer(chain);
        }
        next_channel = (ch + 1) % 12;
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
        if (paced && !membus_rp2350_mode && f != F_CTRL && !val) {
            if (c->ctrl & DMA_CTRL_IRQ_QUIET) dma_state.intr |= 1u << ch;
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
    switch (offset) {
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
    switch (offset) {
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
                dma_state.ch[i].ctrl &= ~DMA_CTRL_BUSY;
                busy_channels &= ~(1u << i);
            }
        }
        break;
    default:
        break;
    }
    if (paced && !membus_rp2350_mode) dma_check_irq();
}
