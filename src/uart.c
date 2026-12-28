#include <stdio.h>
#include <string.h>
#include "emulator.h"
#include "uart.h"
#include "nvic.h"
#include "power.h"
#include "netbridge.h"
#include "wire.h"
#include "usb.h"
#include "devtools.h"

/* Two UART instances */
uart_state_t uart_state[2];

static void uart_check_irq(int uart_num);

static void uart_reset_instance(uart_state_t *u) {
    memset(u, 0, sizeof(*u));
    u->ifls = 0x12;  /* Reset FIFO trigger levels */
    u->enabled = 0;
    u->tx_activity = 0;
}

void uart_init(void) {
    for (int i = 0; i < 2; i++) {
        uart_reset_instance(&uart_state[i]);
    }
}

int uart_match(uint32_t addr) {
    /* Strip atomic alias bits to get base peripheral address */
    uint32_t base = addr & ~0x3000;
    /* RP2350 bases first when in RP2350 mode (they differ from RP2040) */
    if (membus_rp2350_mode) {
        if (base >= RP2350_UART0_BASE && base < RP2350_UART0_BASE + UART_BLOCK_SIZE)
            return 0;
        if (base >= RP2350_UART1_BASE && base < RP2350_UART1_BASE + UART_BLOCK_SIZE)
            return 1;
        /* On the M33 bus the RP2040 bases are other blocks:
         * RP2040 UART1 (0x40038000) is the RP2350 PADS_BANK0. */
        if (membus_rp2350_arm) return -1;
    }
    if (base >= UART0_BASE && base < UART0_BASE + UART_BLOCK_SIZE)
        return 0;
    if (base >= UART1_BASE && base < UART1_BASE + UART_BLOCK_SIZE)
        return 1;
    return -1;
}

/* ========================================================================
 * RX FIFO helpers
 * ======================================================================== */

/* One character while the FIFOs are off (LCR_H.FEN) */
static uint32_t rx_depth(const uart_state_t *u) {
    return u->lcr_h & UART_LCR_H_FEN ? UART_RX_FIFO_SIZE : 1u;
}

/* The level of the receive interrupt: IFLS[5:3] in eighths of the FIFO */
static uint32_t rx_trigger_level(const uart_state_t *u) {
    static const uint8_t eighths[8] = { 1, 2, 4, 6, 7, 4, 4, 4 };
    if (!(u->lcr_h & UART_LCR_H_FEN)) return 1;
    return eighths[(u->ifls >> 3) & 0x7] * UART_RX_FIFO_SIZE / 8u;
}

uint32_t uart_rx_room(int uart_num) {
    const uart_state_t *u = &uart_state[uart_num & 1];
    uint32_t depth = rx_depth(u);
    return u->rx_count < depth ? depth - u->rx_count : 0;
}

/* RX-timeout (M26): 32 bit periods without a new character while the FIFO
 * holds data (RP2040 datasheet 4.2.6.4, UARTRTINTR). Reloaded on every RX
 * push. A bit is 16 clocks times the baud divisor; without one, 115200 baud
 * at 125 MHz. */
#define UART_RT_TIMEOUT_DEFAULT 32768u

static uint32_t uart_rt_timeout(const uart_state_t *u) {
    return u->ibrd ? 32u * 16u * ((u->ibrd << 6) + u->fbrd) / 64u : UART_RT_TIMEOUT_DEFAULT;
}

/* RX-timeout countdown for both UARTs. */
void uart_advance(uint32_t cycles) {
    for (int i = 0; i < 2; i++) {
        uart_state_t *u = &uart_state[i];
        if (u->rx_rt_ctr == 0 || (power_stopped & POWER_UART(i))) continue;
        u->rx_rt_ctr = u->rx_rt_ctr > cycles ? u->rx_rt_ctr - cycles : 0;
        if (u->rx_rt_ctr == 0 && u->rx_count > 0 && !(u->ris & UART_INT_RT)) {
            cpu_outside++;
            u->ris |= UART_INT_RT;
            uart_check_irq(i);
        }
    }
}

/* Per-step maintenance of the loops that run one cycle a step. */
void uart_tick(void) { uart_advance(1); }

/* Signal NVIC if any masked interrupt is active */
int uart_irq_line(int uart_num) { return (uart_state[uart_num].ris & uart_state[uart_num].imsc) != 0; }

static void uart_check_irq(int uart_num) {
    if (uart_irq_line(uart_num)) {
        nvic_signal_rp2350_irq(uart_num == 0 ? IRQ_UART0_IRQ : IRQ_UART1_IRQ);
    }
}

int uart_rx_push(int uart_num, uint8_t data) {
    if (uart_num < 0 || uart_num > 1) return 0;
    uart_state_t *u = &uart_state[uart_num];
    cpu_outside++;

    if (!uart_rx_room(uart_num)) {
        /* The character is lost. The flag rises at once, and beside the next
         * character that finds a place (RP2350 datasheet 12.1.3.2.4). */
        u->rx_overrun = 1;
        u->rsr |= UART_RSR_OE;
        u->ris |= UART_INT_OE;
        uart_check_irq(uart_num);
        return 0;
    }

    u->rx_fifo[u->rx_head] = (uint16_t)(data | (u->rx_overrun ? UART_DR_OE : 0u));
    u->rx_overrun = 0;
    u->rx_head = (u->rx_head + 1) % UART_RX_FIFO_SIZE;
    u->rx_count++;

    u->rx_rt_ctr = uart_rt_timeout(u);  /* M26: re-arm RX timeout */
    /* On reaching the level, not above it: cleared by hand, the interrupt
     * comes again only after the FIFO has been below the level. */
    if (u->rx_count == rx_trigger_level(u)) u->ris |= UART_INT_RX;
    uart_check_irq(uart_num);
    return 1;
}

int uart_stdio_active(int uart_num) {
    if (uart_num < 0 || uart_num > 1) {
        return 0;
    }

    return uart_state[uart_num].tx_activity > 0;
}

static uint32_t uart_rx_pop(uart_state_t *u) {
    if (u->rx_count == 0)
        return 0;

    uint32_t data = u->rx_fifo[u->rx_tail];
    u->rx_tail = (u->rx_tail + 1) % UART_RX_FIFO_SIZE;
    u->rx_count--;

    /* Clear RX interrupt if below trigger level */
    if (u->rx_count < rx_trigger_level(u)) {
        u->ris &= ~UART_INT_RX;
    }
    /* An empty FIFO has no time-out (12.1.6.4) */
    if (u->rx_count == 0) {
        u->rx_rt_ctr = 0;
        u->ris &= ~UART_INT_RT;
    }
    return data;
}

/* ========================================================================
 * Register Access
 * ======================================================================== */

uint32_t uart_read32(int uart_num, uint32_t offset) {
    uart_state_t *u = &uart_state[uart_num];

    switch (offset) {
    case UART_DR:
        /* Read pops from RX FIFO; DR[7:0] = data, DR[11:8] = error flags */
        return uart_rx_pop(u);

    case UART_RSR:
        return u->rsr;

    case UART_FR: {
        uint32_t fr = UART_FR_TXFE;  /* TX FIFO always empty (instant TX) */
        if (u->rx_count == 0)
            fr |= UART_FR_RXFE;
        if (!uart_rx_room(uart_num))
            fr |= UART_FR_RXFF;
        return fr;
    }

    case UART_IBRD:
        return u->ibrd;

    case UART_FBRD:
        return u->fbrd;

    case UART_LCR_H:
        return u->lcr_h;

    case UART_CR:
        return u->cr;

    case UART_IFLS:
        return u->ifls;

    case UART_IMSC:
        return u->imsc;

    case UART_RIS:
        return u->ris;

    case UART_MIS:
        return u->ris & u->imsc;

    case UART_DMACR:
        return u->dmacr;

    /* PL011 Peripheral/PrimeCell ID registers */
    case UART_PERIPHID0: return 0x11;
    case UART_PERIPHID1: return 0x10;
    case UART_PERIPHID2: return 0x34;
    case UART_PERIPHID3: return 0x00;
    case UART_PCELLID0:  return 0x0D;
    case UART_PCELLID1:  return 0xF0;
    case UART_PCELLID2:  return 0x05;
    case UART_PCELLID3:  return 0xB1;

    default:
        return 0;
    }
}

void uart_write32(int uart_num, uint32_t offset, uint32_t val) {
    uart_state_t *u = &uart_state[uart_num];

    switch (offset) {
    case UART_DR:
        u->dr = val;
        if (u->cr & UART_CR_TXE) {
            uint8_t ch = (uint8_t)(val & 0xFF);
            u->tx_activity++;
            /* Edge-style TX IRQ: a completed TX DR write re-arms the
             * transmit interrupt (real FIFOs deassert while full; ours
             * drains instantly, so level semantics would storm guests
             * like MicroPython that leave TXIM set with idle TX). */
            u->ris |= UART_INT_TX;
            uart_check_irq(uart_num);
            if (__builtin_expect(log_uart_enabled, 0))
                bus_log_uart(uart_num, 1, ch);
            if (__builtin_expect(expect_enabled, 0)) {
                char c = (char)ch;
                expect_append(&c, 1);
            }
            if (net_bridge_uart_active(uart_num)) {
                net_bridge_uart_tx(uart_num, ch);
            } else if (wire_uart_active(uart_num)) {
                wire_send_uart(uart_num, ch);
            } else {
                /* Always emit UART TX to stdout. -stdin selects the *input*
                 * target only; gating output on usb_cdc_stdout_enabled muted
                 * UART-shell firmwares (e.g. littleOS) entirely whenever
                 * -stdin was passed. USB CDC output has its own path. */
#ifdef __EMSCRIPTEN__
                extern void picoemu_bridge_serial_tx(int port, int c);
                picoemu_bridge_serial_tx(uart_num, ch);
#else
                putchar((char)ch);
#endif
                /* H11: batch flushes - only on newline or every 64 bytes */
                static int uart_flush_ctr = 0;
                if (ch == '\n' || (++uart_flush_ctr & 63) == 0) fflush(stdout);
            }
        }
        break;

    case UART_RSR:
        /* Write clears error flags */
        u->rsr = 0;
        break;

    case UART_IBRD:
        u->ibrd = val & 0xFFFF;
        break;

    case UART_FBRD:
        u->fbrd = val & 0x3F;
        break;

    case UART_LCR_H:
        if ((u->lcr_h & UART_LCR_H_FEN) && !(val & UART_LCR_H_FEN)) {
            /* Turning the FIFOs off flushes them */
            u->rx_head = u->rx_tail = u->rx_count = u->rx_rt_ctr = 0;
            u->ris &= ~(UART_INT_RX | UART_INT_RT);
        }
        u->lcr_h = val & 0xFF;
        break;

    case UART_CR:
        u->cr = val & 0xFFFF;
        u->enabled = (val & UART_CR_UARTEN) ? 1 : 0;
        if (u->enabled) {
            /* TX FIFO is always empty (instant TX), so assert TX interrupt */
            u->ris |= UART_INT_TX;
            uart_check_irq(uart_num);
        }
        break;

    case UART_IFLS:
        u->ifls = val & 0x3F;
        break;

    case UART_IMSC:
        u->imsc = val & 0x7FF;
        uart_check_irq(uart_num);  /* newly-unmasked pending IRQs must fire */
        break;

    case UART_ICR:
        /* Write-1-to-clear interrupt bits. TX clears sticky until the
         * next TX DR write (see edge-style note above). */
        u->ris &= ~(val & 0x7FF);
        uart_check_irq(uart_num);
        break;

    case UART_DMACR:
        u->dmacr = val & 0x07;
        break;

    default:
        break;
    }

    /* Check if any masked interrupt is now active */
    uart_check_irq(uart_num);
}
