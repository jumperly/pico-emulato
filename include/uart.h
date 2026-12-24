#ifndef UART_H
#define UART_H

#include <stdint.h>

/* RP2040 has two PL011 UARTs */
#define UART0_BASE      0x40034000
#define UART1_BASE      0x40038000
#define UART_BLOCK_SIZE 0x1000

/* RP2350 moved both UARTs (same PL011, same 4KB block + aliases) */
#ifndef RP2350_UART0_BASE
#define RP2350_UART0_BASE      0x40070000
#endif
#ifndef RP2350_UART1_BASE
#define RP2350_UART1_BASE      0x40078000
#endif

/* PL011 register offsets */
#define UART_DR         0x000   /* Data Register */
#define UART_RSR        0x004   /* Receive Status / Error Clear */
#define UART_FR         0x018   /* Flag Register */
#define UART_ILPR       0x020   /* IrDA Low-Power Counter (unused) */
#define UART_IBRD       0x024   /* Integer Baud Rate */
#define UART_FBRD       0x028   /* Fractional Baud Rate */
#define UART_LCR_H      0x02C   /* Line Control */
#define UART_CR         0x030   /* Control Register */
#define UART_IFLS       0x034   /* Interrupt FIFO Level Select */
#define UART_IMSC       0x038   /* Interrupt Mask Set/Clear */
#define UART_RIS        0x03C   /* Raw Interrupt Status */
#define UART_MIS        0x040   /* Masked Interrupt Status */
#define UART_ICR        0x044   /* Interrupt Clear Register */
#define UART_DMACR      0x048   /* DMA Control Register */
#define UART_PERIPHID0  0xFE0   /* Peripheral ID 0 */
#define UART_PERIPHID1  0xFE4
#define UART_PERIPHID2  0xFE8
#define UART_PERIPHID3  0xFEC
#define UART_PCELLID0   0xFF0   /* PrimeCell ID 0 */
#define UART_PCELLID1   0xFF4
#define UART_PCELLID2   0xFF8
#define UART_PCELLID3   0xFFC

/* Flag Register bits */
#define UART_FR_TXFE    (1u << 7)   /* TX FIFO empty */
#define UART_FR_RXFF    (1u << 6)   /* RX FIFO full */
#define UART_FR_TXFF    (1u << 5)   /* TX FIFO full */
#define UART_FR_RXFE    (1u << 4)   /* RX FIFO empty */
#define UART_FR_BUSY    (1u << 3)   /* UART busy */

/* Control Register bits */
#define UART_CR_UARTEN  (1u << 0)   /* UART enable */
#define UART_CR_TXE     (1u << 8)   /* TX enable */
#define UART_CR_RXE     (1u << 9)   /* RX enable */

/* Interrupt bits */
#define UART_INT_TX     (1u << 5)   /* TX interrupt */
#define UART_INT_RX     (1u << 4)   /* RX interrupt */
#define UART_INT_RT     (1u << 6)   /* RX timeout interrupt */
#define UART_INT_OE     (1u << 10)  /* overrun interrupt */

/* Line control */
#define UART_LCR_H_FEN  (1u << 4)   /* FIFOs on; off, each is one character deep */

/* The overrun flag, beside a received character and in UARTRSR */
#define UART_DR_OE      (1u << 11)
#define UART_RSR_OE     (1u << 3)

/* RX FIFO: 32 characters in both chips (RP2040 datasheet 4.2.2.4, RP2350
 * 12.1.2.4) */
#define UART_RX_FIFO_SIZE  32

/* Per-UART state */
typedef struct {
    uint32_t dr;        /* Last written data (for debug) */
    uint32_t rsr;       /* Receive status */
    uint32_t ibrd;      /* Integer baud rate divisor */
    uint32_t fbrd;      /* Fractional baud rate divisor */
    uint32_t lcr_h;     /* Line control */
    uint32_t cr;        /* Control register */
    uint32_t ifls;      /* Interrupt FIFO level select */
    uint32_t imsc;      /* Interrupt mask */
    uint32_t ris;       /* Raw interrupt status */
    uint32_t dmacr;     /* DMA control */
    int enabled;        /* Derived from CR.UARTEN */
    uint32_t tx_activity; /* Number of transmitted bytes since reset */

    /* RX FIFO: a character and UART_DR_OE */
    uint16_t rx_fifo[UART_RX_FIFO_SIZE];
    int rx_overrun;     /* A character was lost; told with the next one stored */
    uint32_t rx_head;   /* Next write position */
    uint32_t rx_tail;   /* Next read position */
    uint32_t rx_count;  /* Number of bytes in FIFO */
    uint32_t rx_rt_ctr; /* RX-timeout countdown (M26), cycles: reloaded on push, fired at 0 */
} uart_state_t;

extern uart_state_t uart_state[2];

/* Initialize both UARTs */
void uart_init(void);

/* Per-step timeout maintenance (M26 RX-timeout countdown). Call once per
 * emulated step alongside pio_step()/usb_step(). */
void uart_tick(void);
/* The same after `cycles` of the system clock. */
void uart_advance(uint32_t cycles);

/* Register access */
uint32_t uart_read32(int uart_num, uint32_t offset);
void uart_write32(int uart_num, uint32_t offset, uint32_t val);
/* Level of the controller's interrupt. */
int uart_irq_line(int uart_num);

/* Check if address is in UART space, returns 0 or 1 for uart_num, -1 if not */
int uart_match(uint32_t addr);

/* A character came in on the line. Returns 1, or 0 when the FIFO was full:
 * the character is lost and the overrun flags are up. */
int uart_rx_push(int uart_num, uint8_t data);
/* How many more the FIFO takes, for a sender that can wait. */
uint32_t uart_rx_room(int uart_num);

/* Returns non-zero once firmware has emitted UART TX traffic. */
int uart_stdio_active(int uart_num);

#endif /* UART_H */
