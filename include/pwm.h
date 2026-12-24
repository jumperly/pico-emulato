#ifndef PWM_H
#define PWM_H

#include <stdint.h>

/* RP2040 PWM: 8 slices at 0x40050000, globals at 0xA0-0xB0.
 * RP2350 PWM: 12 slices at 0x400A8000, globals at 0xF0-0x10C
 * (EN 0xF0, INTR 0xF4, IRQ0_INTE/INTF/INTS 0xF8/FC/100,
 *  IRQ1_INTE/INTF/INTS 0x104/108/10C).
 * The model implements the full 12-slice RP2350 register file; on RP2040
 * the upper slices/IRQ1 alias are simply never addressed by guests. */
#define PWM_BASE        0x40050000
#define PWM_BLOCK_SIZE  0x1000
#define PWM_NUM_SLICES  12
#define PWM_NUM_SLICES_RP2040 8

/* Per-slice register offsets (each slice occupies 0x14 bytes) */
#define PWM_CH_CSR      0x00    /* Control and status */
#define PWM_CH_DIV      0x04    /* Clock divider (8.4 fixed point) */
#define PWM_CH_CTR      0x08    /* Counter */
#define PWM_CH_CC       0x0C    /* Compare values (A low, B high) */
#define PWM_CH_TOP      0x10    /* Wrap value */

/* Global PWM registers (RP2040 positions; RP2350 adds +0x50) */
#define PWM_EN          0xA0    /* Enable register (1 bit per slice) */
#define PWM_INTR        0xA4    /* Raw interrupt status */
#define PWM_INTE        0xA8    /* Interrupt enable (RP2040; IRQ0 on RP2350 at 0xF8) */
#define PWM_INTF        0xAC    /* Interrupt force */
#define PWM_INTS        0xB0    /* Interrupt status (after masking) */

/* RP2350 global registers */
#define PWM_RP2350_EN        0xF0
#define PWM_RP2350_INTR      0xF4
#define PWM_RP2350_IRQ0_INTE 0xF8
#define PWM_RP2350_IRQ0_INTF 0xFC
#define PWM_RP2350_IRQ0_INTS 0x100
#define PWM_RP2350_IRQ1_INTE 0x104
#define PWM_RP2350_IRQ1_INTF 0x108
#define PWM_RP2350_IRQ1_INTS 0x10C
/* Mask with all 12 slice bits */
#define PWM_ALL_SLICES  0xFFFu

/* CSR bits */
#define PWM_CSR_EN      (1u << 0)   /* Slice enable */
#define PWM_CSR_PH_CORRECT (1u << 1)
#define PWM_CSR_DIVMODE_SHIFT 4

/* Per-slice state */
typedef struct {
    uint32_t csr;   /* Control/status */
    uint32_t div;   /* Clock divider */
    uint32_t ctr;   /* Counter value */
    uint32_t cc;    /* Compare B (high 16) | Compare A (low 16) */
    uint32_t top;   /* Wrap value */
} pwm_slice_t;

typedef struct {
    pwm_slice_t slice[PWM_NUM_SLICES];
    uint32_t en;    /* Global enable bits (12 valid) */
    uint32_t intr;  /* Raw interrupts (12 valid) */
    uint32_t inte;  /* Interrupt enable, IRQ0 (RP2040 INTE alias) */
    uint32_t intf;  /* Interrupt force, IRQ0 */
    uint32_t inte1; /* Interrupt enable, IRQ1 (RP2350 only) */
    uint32_t intf1; /* Interrupt force, IRQ1 (RP2350 only) */
} pwm_state_t;

extern pwm_state_t pwm_state;

void pwm_init(void);
uint32_t pwm_read32(uint32_t offset);
void pwm_write32(uint32_t offset, uint32_t val);
void pwm_tick(uint32_t cycles);
/* System cycles to the next wrap of a slice that counts the system clock,
 * UINT32_MAX for one that stands or counts an input. */
uint32_t pwm_wrap_cycles(int slice);
/* The input level of `pin` may have changed: it can be the B of a slice. */
void pwm_input_changed(uint8_t pin);
/* Level of PWM_IRQ_WRAP_n (RP2040 has only 0). */
int pwm_irq_line(int n);
/* Cycles to the first wrap that requests an interrupt, UINT32_MAX without one */
uint32_t pwm_irq_cycles(void);
int pwm_match(uint32_t addr);

/* JS tap: frequency/duty readback for servo/LED/buzzer cells.
 * freq_hz: sysclk / (div * (TOP+1)); duty_a/b: 0-10000 (0.01% steps);
 * enabled: slice CSR_EN && global EN bit. Any out-param may be NULL.
 * Returns 0 on success, -1 for a bad slice. */
int picoemu_pwm_read(int slice, uint32_t *freq_hz, uint32_t *duty_a,
                     uint32_t *duty_b, int *enabled);

#endif /* PWM_H */
