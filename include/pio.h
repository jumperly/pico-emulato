/*
 * PIO (Programmable I/O): version 0 of the RP2040, two blocks, and version 1
 * of the RP2350, three blocks. Each has:
 * - 4 state machines (SM0-SM3)
 * - 32-word shared instruction memory
 * - Per-SM: CLKDIV, EXECCTRL, SHIFTCTRL, ADDR, INSTR, PINCTRL
 * - Per-SM: TX/RX FIFOs (4-deep each)
 * - Global: CTRL, FSTAT, FDEBUG, FLEVEL, IRQ, IRQ_FORCE
 * - registers of its own for the levels and directions of its pins
 *
 * The state machines run cycle by cycle as the data sheets have it. Not
 * modeled: the two cycles of the input synchronisers (INPUT_SYNC_BYPASS) and
 * the Secure / Non-secure split of the RP2350.
 */

#ifndef PIO_H
#define PIO_H

#include <stdint.h>

/* ========================================================================
 * PIO Base Addresses
 * ======================================================================== */

#define PIO0_BASE           0x50200000
#define PIO1_BASE           0x50300000
#define PIO2_BASE           0x50400000  /* RP2350 only */
#define PIO_BLOCK_SIZE      0x1000
#define PIO_NUM_BLOCKS      3  /* PIO0, PIO1, PIO2 (PIO2 is RP2350 only) */
#define PIO_NUM_SM           4
#define PIO_INSTR_MEM_SIZE  32

/* ========================================================================
 * Register Offsets (from PIO base)
 * ======================================================================== */

#define PIO_CTRL            0x000
#define PIO_FSTAT           0x004
#define PIO_FDEBUG          0x008
#define PIO_FLEVEL          0x00C
#define PIO_TXF0            0x010
#define PIO_TXF1            0x014
#define PIO_TXF2            0x018
#define PIO_TXF3            0x01C
#define PIO_RXF0            0x020
#define PIO_RXF1            0x024
#define PIO_RXF2            0x028
#define PIO_RXF3            0x02C
#define PIO_IRQ             0x030
#define PIO_IRQ_FORCE       0x034
#define PIO_INPUT_SYNC_BYPASS 0x038
#define PIO_DBG_PADOUT      0x03C
#define PIO_DBG_PADOE       0x040
#define PIO_DBG_CFGINFO     0x044
#define PIO_INSTR_MEM0      0x048  /* 32 words: 0x048-0x0C4 */

/* Per-SM register offsets (SM0 base = 0x0C8, stride = 0x18) */
#define PIO_SM0_CLKDIV      0x0C8
#define PIO_SM0_EXECCTRL     0x0CC
#define PIO_SM0_SHIFTCTRL    0x0D0
#define PIO_SM0_ADDR         0x0D4
#define PIO_SM0_INSTR        0x0D8
#define PIO_SM0_PINCTRL      0x0DC
#define PIO_SM_STRIDE        0x018  /* 6 registers * 4 bytes */

/* RP2350 only: the storage of the RX FIFOs, 4 words of each state machine, and
 * the GPIO of the chip that is GPIO 0 of the block */
#define PIO_RXF0_PUTGET0    0x128
#define PIO_GPIOBASE        0x168

/* Interrupt registers, on the RP2350 0x44 further up */
#define PIO_INTR            0x128
#define PIO_IRQ0_INTE       0x12C
#define PIO_IRQ0_INTF       0x130
#define PIO_IRQ0_INTS       0x134
#define PIO_IRQ1_INTE       0x138
#define PIO_IRQ1_INTF       0x13C
#define PIO_IRQ1_INTS       0x140

/* ========================================================================
 * CTRL bits
 * ======================================================================== */

#define PIO_CTRL_SM_ENABLE_MASK     0x0F
#define PIO_CTRL_SM_RESTART_MASK    (0x0F << 4)
#define PIO_CTRL_CLKDIV_RESTART_MASK (0x0F << 8)
/* RP2350: the same for machines of the blocks beside this one */
#define PIO_CTRL_PREV_PIO_MASK_SHIFT 16
#define PIO_CTRL_NEXT_PIO_MASK_SHIFT 20
#define PIO_CTRL_NEXTPREV_SM_ENABLE  (1u << 24)
#define PIO_CTRL_NEXTPREV_SM_DISABLE (1u << 25)
#define PIO_CTRL_NEXTPREV_CLKDIV_RESTART (1u << 26)

/* EXECCTRL and SHIFTCTRL bits */
#define PIO_EXECCTRL_OUT_STICKY     (1u << 17)
#define PIO_EXECCTRL_INLINE_OUT_EN  (1u << 18)
#define PIO_SHIFTCTRL_FJOIN_RX_GET  (1u << 14)  /* RP2350 */
#define PIO_SHIFTCTRL_FJOIN_RX_PUT  (1u << 15)  /* RP2350 */
#define PIO_SHIFTCTRL_FJOIN         (3u << 30)

/* ========================================================================
 * FSTAT bits (per-SM FIFO status, 4 bits each)
 * ======================================================================== */

#define PIO_FSTAT_TXFULL_SHIFT  16
#define PIO_FSTAT_TXEMPTY_SHIFT 24
#define PIO_FSTAT_RXFULL_SHIFT  0
#define PIO_FSTAT_RXEMPTY_SHIFT 8

/* ========================================================================
 * PIO Instruction Encoding
 * ======================================================================== */

/* Opcodes (bits [15:13]) */
#define PIO_OP_JMP   0
#define PIO_OP_WAIT  1
#define PIO_OP_IN    2
#define PIO_OP_OUT   3
#define PIO_OP_PUSH_PULL 4
#define PIO_OP_MOV   5
#define PIO_OP_IRQ   6
#define PIO_OP_SET   7

/* FIFO depth per SM */
#define PIO_FIFO_DEPTH  4

/* ========================================================================
 * Per-SM FIFO
 * ======================================================================== */

typedef struct {
    uint32_t data[8];
    uint8_t  rd;
    uint8_t  wr;
    uint8_t  count;
    uint8_t  capacity;
} pio_fifo_t;

/* ========================================================================
 * Per-SM State
 * ======================================================================== */

typedef struct {
    /* Configuration registers (written by CPU) */
    uint32_t clkdiv;
    uint32_t execctrl;
    uint32_t shiftctrl;
    uint32_t instr;         /* SM_INSTR register (force-exec) */
    uint32_t pinctrl;

    /* Runtime state (PIO execution engine) */
    uint32_t x;             /* Scratch register X */
    uint32_t y;             /* Scratch register Y */
    uint32_t isr;           /* Input shift register */
    uint32_t osr;           /* Output shift register */
    uint8_t  isr_count;     /* Bits shifted into ISR */
    uint8_t  osr_count;     /* Bits shifted out of OSR */
    uint8_t  pc;             /* Program counter (0-31) */
    uint8_t  stalled;        /* SM is stalled (waiting) */
    uint8_t  exec_pending;   /* Force-exec instruction pending */
    uint8_t  latched;        /* `latch` runs next: OUT EXEC or MOV EXEC left it there */
    uint16_t latch;
    uint8_t  delay_count;    /* Delay cycles remaining (delay/side-set field) */
    uint8_t  irq_waiting;
    uint8_t  held_dirs;      /* OUT_STICKY asserts `held_value` in every cycle: on levels or directions, ... */
    uint32_t held_mask;      /* ... on these pins of the block (0: nothing) */
    uint32_t held_value;
    uint32_t settled;        /* pio_epoch of the last retry that changed nothing ... */
    uint32_t again_mask;     /* ... but wrote this side-set once more */
    uint32_t again;
    uint32_t quiet;          /* Ticks ahead that change only this machine ... */
    uint32_t quiet_epoch;    /* ... as seen in this pio_epoch */

    /* FIFOs */
    pio_fifo_t tx_fifo;     /* TX: CPU writes, SM pulls */
    pio_fifo_t rx_fifo;     /* RX: SM pushes, CPU reads */

    /* Clock divider: 1/256 system cycles since the last tick, below 0 while a
     * period longer than the present one runs out. It runs free: that of a
     * disabled machine is as it was in cycle `clock_at` of the block. */
    int32_t clk_frac_acc;
    uint64_t clock_at;
} pio_sm_t;

/* ========================================================================
 * Per-PIO Block State
 * ======================================================================== */

typedef struct {
    uint32_t ctrl;
    uint32_t fdebug;
    uint32_t irq;
    uint32_t irq_force;
    uint32_t input_sync_bypass;
    uint32_t out, oe;       /* what the block drives, by its own pin numbers */
    uint32_t gpio_base;     /* GPIOBASE: 0 or 16 */
    uint64_t cycles;        /* system cycles of the block so far */

    /* Instruction memory */
    uint32_t instr_mem[PIO_INSTR_MEM_SIZE];

    /* State machines */
    pio_sm_t sm[PIO_NUM_SM];

    /* Interrupt registers */
    uint32_t irq0_inte;
    uint32_t irq0_intf;
    uint32_t irq1_inte;
    uint32_t irq1_intf;
} pio_block_t;

extern pio_block_t pio_state[PIO_NUM_BLOCKS];

/* ========================================================================
 * API
 * ======================================================================== */

void     pio_init(void);
int      pio_match(uint32_t addr);  /* Returns 0/1 for PIO block, -1 if not */
uint32_t pio_read32(int pio_num, uint32_t offset);
void     pio_write32(int pio_num, uint32_t offset, uint32_t val);

/* Step all enabled state machines in all PIO blocks (call from main loop) */
void     pio_step(void);
int      pio_dreq(unsigned request);
int      pio_irq_line(int pio_num, int n);  /* level of PIOx_IRQ_n */
void     pio_forced_step(void);
/* The cycles that may pass without pio_step: no state machine does anything
 * that shows outside it. UINT64_MAX: not before a register, a FIFO, an IRQ
 * flag or a pin changes. While the machines are busy it may say 0 for a few
 * cycles that are quiet: a look costs more than a step. */
uint64_t pio_quiet_cycles(void);
/* `cycles` of the system clock, no more than that, went by without pio_step. */
void     pio_rest(uint64_t cycles);
/* Accounts for those cycles now: before a block loses or gets its clock. */
void     pio_settle(void);
/* Something a waiting state machine may see has changed. */
void     pio_touch(void);
/* The CYW43 model has served the last word of a gSPI transfer. */
void     pio_gspi_transfer_done(void);

/* JS taps: FIFO observe/inject + state readback for PIO cells
 * (I2S audio, WS2812, sensors). Any out-param may be NULL.
 * Returns 0 ok, -1 on bad index (push: also full; pop: also empty). */
int picoemu_pio_tx_push(int block, int sm, uint32_t word);
int picoemu_pio_rx_pop(int block, int sm, uint32_t *word);
int picoemu_pio_state(int block, int sm, uint32_t *pc, uint32_t *txlevel,
                      uint32_t *rxlevel, int *stalled);

/* Runs one instruction on a state machine at once, as if its program had it. */
void     pio_sm_exec(int pio_num, int sm_num, uint16_t instr);

#endif /* PIO_H */
