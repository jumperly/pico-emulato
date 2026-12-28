#ifndef CLOCKS_H
#define CLOCKS_H

#include <stdint.h>

/* ========================================================================
 * RP2040 Clock-Domain Peripherals
 * Resets, Clocks, XOSC, PLL_SYS, PLL_USB, Watchdog
 * ======================================================================== */

/* Resets Peripheral (0x4000C000 on RP2040, 0x40020000 on RP2350) */
#define RESETS_BASE             0x4000C000
#define RESETS_RESET            (RESETS_BASE + 0x00)  /* Reset control */
#define RESETS_WDSEL            (RESETS_BASE + 0x04)  /* Watchdog select */
#define RESETS_RESET_DONE       (RESETS_BASE + 0x08)  /* Reset done status */

/* Reset bit coverage differs between RP2040 and RP2350. */
#define RP2040_RESETS_ALL_MASK  0x01FFFFFF
#define RP2350_RESETS_ALL_MASK  0x1FFFFFFF

/* Clocks Peripheral (0x40008000 on RP2040, 0x40010000 on RP2350) */
#define CLOCKS_BASE             0x40008000
#define NUM_CLOCK_GENERATORS    10  /* GPOUT0-3, REF, SYS, PERI, USB, ADC, RTC */

/* Clock generator indices */
#define CLK_GPOUT0              0
#define CLK_GPOUT1              1
#define CLK_GPOUT2              2
#define CLK_GPOUT3              3
#define CLK_REF                 4
#define CLK_SYS                 5
#define CLK_PERI                6
#define CLK_USB                 7
#define CLK_ADC                 8
#define CLK_RTC                 9
/* RP2350 */
#define RP2350_CLK_HSTX         7
#define RP2350_CLK_USB          8
#define RP2350_CLK_ADC          9

/* Per-clock register offsets (stride = 0x0C) */
#define CLK_CTRL_OFFSET         0x00
#define CLK_DIV_OFFSET          0x04
#define CLK_SELECTED_OFFSET     0x08
/* CTRL of all but clk_ref and clk_sys */
#define CLK_CTRL_KILL           (1u << 10)
#define CLK_CTRL_ENABLE         (1u << 11)
#define CLK_CTRL_DC50           (1u << 12) /* of clk_gpout0-3 */
#define CLK_CTRL_ENABLED        (1u << 28) /* RP2350, read-only */

/* Additional clocks registers */
#define CLK_SYS_RESUS_CTRL      (CLOCKS_BASE + 0x78)
#define CLK_SYS_RESUS_STATUS    (CLOCKS_BASE + 0x7C)

/* The registers of the frequency counter, in words from FC0_REF_KHZ, 0x80 on the
 * RP2040 and 0x8C on the RP2350 */
enum { FC0_REF_KHZ, FC0_MIN_KHZ, FC0_MAX_KHZ, FC0_DELAY, FC0_INTERVAL, FC0_SRC, FC0_STATUS, FC0_RESULT };
#define FC0_PASS                (1u << 0)
#define FC0_DONE                (1u << 4)
#define FC0_RUNNING             (1u << 8)
#define FC0_FAIL                (1u << 16)
#define FC0_SLOW                (1u << 20)
#define FC0_FAST                (1u << 24)
#define FC0_DIED                (1u << 28)

/* RP2350 clock-domain peripheral bases (different from RP2040).
 * These are also defined in rp2350_rv/rp2350_memmap.h; we redefine here
 * with guards to avoid conflicts when both headers are included. */
#ifndef RP2350_RESETS_BASE
#define RP2350_RESETS_BASE      0x40020000
#endif
#ifndef RP2350_CLOCKS_BASE
#define RP2350_CLOCKS_BASE      0x40010000
#endif
#ifndef RP2350_PSM_BASE
#define RP2350_PSM_BASE         0x40018000
#endif
#ifndef RP2350_XOSC_BASE
#define RP2350_XOSC_BASE        0x40048000
#endif
#ifndef RP2350_PLL_SYS_BASE
#define RP2350_PLL_SYS_BASE     0x40050000
#endif
#ifndef RP2350_PLL_USB_BASE
#define RP2350_PLL_USB_BASE     0x40058000
#endif
#ifndef RP2350_WATCHDOG_BASE
#define RP2350_WATCHDOG_BASE    0x400d8000
#endif
#ifndef RP2350_ROSC_BASE
#define RP2350_ROSC_BASE        0x400e8000
#endif

/* ROSC (0x40060000) - Ring Oscillator */
#define ROSC_BASE               0x40060000
#define ROSC_CTRL               (ROSC_BASE + 0x00)
#define ROSC_FREQA              (ROSC_BASE + 0x04)
#define ROSC_FREQB              (ROSC_BASE + 0x08)
#define ROSC_DORMANT            (ROSC_BASE + 0x0C)
#define ROSC_DIV                (ROSC_BASE + 0x10)
#define ROSC_PHASE              (ROSC_BASE + 0x14)
#define ROSC_STATUS             (ROSC_BASE + 0x18)
#define ROSC_RANDOMBIT          (ROSC_BASE + 0x1C)
#define ROSC_COUNT              (ROSC_BASE + 0x20)

/* XOSC (0x40024000) */
#define XOSC_BASE               0x40024000
#define XOSC_CTRL               (XOSC_BASE + 0x00)
#define XOSC_STATUS             (XOSC_BASE + 0x04)
#define XOSC_DORMANT            (XOSC_BASE + 0x08)
#define XOSC_STARTUP            (XOSC_BASE + 0x0C)
#define XOSC_COUNT              (XOSC_BASE + 0x1C)

/* XOSC STATUS bits */
#define XOSC_STATUS_STABLE      (1u << 31)
#define XOSC_STATUS_ENABLED     (1u << 12)

/* DORMANT of both oscillators: "coma" stops one, anything else reads "wake" */
#define OSC_DORMANT_KEY         0x636F6D61u
#define OSC_DORMANT_WAKE        0x77616B65u

/* PLL_SYS (0x40028000) and PLL_USB (0x4002C000) */
#define PLL_SYS_BASE            0x40028000
#define PLL_USB_BASE            0x4002C000

/* PLL register offsets */
#define PLL_CS_OFFSET           0x00
#define PLL_PWR_OFFSET          0x04
#define PLL_FBDIV_INT_OFFSET    0x08
#define PLL_PRIM_OFFSET         0x0C

/* PLL CS bits */
#define PLL_CS_LOCK             (1u << 31)

/* PLL PWR bits: what is powered down */
#define PLL_PWR_PD              (1u << 0)
#define PLL_PWR_POSTDIVPD       (1u << 3)
#define PLL_PWR_VCOPD           (1u << 5)

/* Watchdog (0x40058000) */
/* The bootrom's reboot(): the watchdog resets the chip in `us` microseconds. */
void watchdog_reboot_in(uint32_t us);

#define WATCHDOG_BASE           0x40058000
#define WATCHDOG_CTRL           (WATCHDOG_BASE + 0x00)
#define WATCHDOG_LOAD           (WATCHDOG_BASE + 0x04)
#define WATCHDOG_REASON         (WATCHDOG_BASE + 0x08)
#define WATCHDOG_SCRATCH0       (WATCHDOG_BASE + 0x0C)
#define WATCHDOG_SCRATCH1       (WATCHDOG_BASE + 0x10)
#define WATCHDOG_SCRATCH2       (WATCHDOG_BASE + 0x14)
#define WATCHDOG_SCRATCH3       (WATCHDOG_BASE + 0x18)
#define WATCHDOG_SCRATCH4       (WATCHDOG_BASE + 0x1C)
#define WATCHDOG_SCRATCH5       (WATCHDOG_BASE + 0x20)
#define WATCHDOG_SCRATCH6       (WATCHDOG_BASE + 0x24)
#define WATCHDOG_SCRATCH7       (WATCHDOG_BASE + 0x28)
#define WATCHDOG_TICK           (WATCHDOG_BASE + 0x2C)

/* Watchdog TICK bits */
#define WATCHDOG_TICK_RUNNING   (1u << 10)
#define WATCHDOG_TICK_ENABLE    (1u << 9)

/* Number of watchdog scratch registers */
#define WATCHDOG_NUM_SCRATCH    8

/* PSM - Power State Machine (0x40010000) */
#define PSM_BASE                0x40010000
#define PSM_FRCE_ON_OFFSET      0x00
#define PSM_FRCE_OFF_OFFSET     0x04
#define PSM_WDSEL_OFFSET        0x08
#define PSM_DONE_OFFSET         0x0C
#define RP2040_PSM_ALL_MASK             0x0001FFFF
#define RP2040_PSM_FRCE_OFF_PROC1_BITS  (1u << 16)
#define RP2350_PSM_ALL_MASK             0x01FFFFFF
#define RP2350_PSM_FRCE_OFF_PROC1_BITS  (1u << 24)

/* PLL state (shared between PLL_SYS and PLL_USB) */
typedef struct {
    uint32_t cs;
    uint32_t pwr;
    uint32_t fbdiv;
    uint32_t prim;
} pll_state_t;

/* Combined clock-domain peripheral state */
typedef struct {
    /* Resets */
    uint32_t reset;             /* Peripherals held in reset */
    uint32_t wdsel;             /* Watchdog select */

    /* Clocks */
    uint32_t clk_ctrl[NUM_CLOCK_GENERATORS];
    uint32_t clk_div[NUM_CLOCK_GENERATORS];
    uint32_t wake_en[2];        /* WAKE_EN0/1: the gates in RUN */
    uint32_t sleep_en[2];       /* SLEEP_EN0/1: the gates in SLEEP */

    /* Frequency counter */
    uint32_t fc0[FC0_SRC + 1];  /* what the program has set */
    uint32_t fc0_status;        /* STATUS and RESULT from the cycle fc0_ready on */
    uint32_t fc0_result;
    uint64_t fc0_ready;

    /* XOSC */
    uint32_t xosc_ctrl;
    uint32_t xosc_startup;
    uint32_t xosc_count;
    uint32_t xosc_dormant;

    /* PLLs */
    pll_state_t pll_sys;
    pll_state_t pll_usb;

    /* Watchdog */
    uint32_t wdog_ctrl;
    uint32_t wdog_load;
    uint32_t wdog_remaining;
    uint32_t wdog_reason;
    uint64_t wdog_ref_phase;
    uint32_t wdog_scratch[WATCHDOG_NUM_SCRATCH];
    uint32_t wdog_tick;

    /* PSM */
    uint32_t psm_frce_on;
    uint32_t psm_frce_off;
    uint32_t psm_wdsel;

    /* ROSC */
    uint32_t rosc_ctrl;
    uint32_t rosc_freqa;
    uint32_t rosc_freqb;
    uint32_t rosc_div;
    uint32_t rosc_phase;
    uint32_t rosc_count;
    uint32_t rosc_dormant;
    uint32_t rosc_random_state;  /* LFSR for RANDOMBIT */
    uint32_t rosc_random;        /* RANDOM (RP2350) */
} clocks_state_t;

/* Functions */
void clocks_init(void);
void clocks_reset(void);
/* The bits there are in CLK_x_DIV of the generator, 0 without a divider */
uint32_t clocks_div_bits(int gen);
uint32_t clocks_read32(uint32_t addr);
void clocks_write32(uint32_t addr, uint32_t val);
/* PSM direct access (shared by ARM bus and RV bus; RV must bypass the
 * shared-bus translation whose RP2040 PSM address collides with RP2350
 * CLOCKS). addr is canonical (offset = addr & 0xFFF). */
uint32_t psm_read(uint32_t addr);
void psm_write(uint32_t addr, uint32_t val, uint32_t alias);

/* Watchdog direct access (shared by ARM bus and RV bus; RV must bypass the
 * shared-bus translation whose RP2040 WATCHDOG address collides with RP2350
 * PLL_USB). addr is canonical (offset = addr & 0xFFF). */
uint32_t watchdog_read(uint32_t addr);
void watchdog_write(uint32_t addr, uint32_t val, uint32_t alias);
void watchdog_advance(uint64_t sys_cycles, uint32_t sys_mhz);

/* Reference ticks (nominal 12 MHz clk_ref divided by the generator's
 * CYCLES) elapsed in sys_cycles processor cycles at sys_mhz. RP2040 has one
 * generator, the watchdog's TICK register, which also feeds the timer and
 * the SysTick reference (gen is ignored); RP2350 has the TICKS block,
 * gen = RP2350_TICK_*. 0 while the generator is stopped. phase carries the
 * remainder between calls. */
uint64_t clocks_ref_ticks(unsigned gen, uint64_t *phase, uint64_t sys_cycles,
                          uint32_t sys_mhz);

extern clocks_state_t clocks_state;

/* Watchdog reboot flag - set when CTRL.TRIGGER is written */
extern int watchdog_reboot_pending;

#endif /* CLOCKS_H */
