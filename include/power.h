#ifndef POWER_H
#define POWER_H

#include <stdint.h>
#include "clocks.h"

/* ========================================================================
 * Sleep of the chip: which clocks run and what they cost
 *
 *   RUN      the blocks have the clocks of WAKE_EN0/1
 *   SLEEP    both processors sleep with SCR.SLEEPDEEP set and the DMA has
 *            nothing to do: the clocks of SLEEP_EN0/1, until an interrupt
 *   DORMANT  the oscillator that drives the processors stands, until an event
 *            of a pin (DORMANT_WAKE_INTE) or the alarm of the always-on timer
 *   OFF      RP2350: POWMAN has switched the core off (P1.x), until its alarm
 *            or a pin of PWRUP0-3; the program then starts anew
 *
 * An alarm of the RTC ends DORMANT on the RP2040 while clk_rtc has an oscillator
 * that still runs.
 *
 * RP2040 datasheet 2.11, RP2350 datasheet 6.2 and 6.5. A block without a clock
 * keeps its state. global_cycle_count is the time of the host: it goes on in
 * all of them. Not modelled: the gates of the DMA, SPI, I2C, SHA-256, TRNG and
 * HSTX while the chip is awake, the resuscitation of clk_sys.
 *
 * clk_sys taken from an oscillator that stands stops the processors as well:
 * the chip is DORMANT until the oscillator is stable, for good if nobody has
 * started it. After a reset the crystal is off.
 * ======================================================================== */

enum { POWER_RUN, POWER_SLEEP, POWER_DORMANT, POWER_OFF };
extern int power_state;

/* The blocks whose clock stands: their ticks look here. */
#define POWER_TIMER0   (1u << 0)
#define POWER_TIMER1   (1u << 1)         /* RP2350 */
#define POWER_WATCHDOG (1u << 2)
#define POWER_TICKS    (1u << 3)         /* the reference tick of the SysTicks */
#define POWER_AON      (1u << 4)         /* the always-on timer while it counts the crystal, RP2350 */
#define POWER_RTC      (1u << 5)         /* RP2040 */
#define POWER_PWM      (1u << 6)
#define POWER_ADC      (1u << 7)
#define POWER_USB      (1u << 8)
#define POWER_UART(n)  (1u << (9 + (n)))
#define POWER_PIO(n)   (1u << (11 + (n)))
extern uint32_t power_stopped;

/* A host that gives the program its time follows the clocks. The bare core
 * leaves them all on: its loop has nothing to do in a dormant chip. */
void power_set_followed(int on);
void power_reset(void);

/* The registers of the clocks: power_settle() before a change, for the use up
 * to it, power_update() after it. */
void power_settle(void);
void power_update(void);

/* CTRL, STATUS and DORMANT of an oscillator */
enum { OSC_XOSC = 1, OSC_ROSC = 2 };
void power_osc_enable(int osc, uint32_t ctrl);
void power_osc_dormant(int osc, int stop);
int power_osc_is_on(int osc);
int power_osc_is_stable(int osc);
int power_pll_is_on(const pll_state_t *pll);

/* What a clock comes from, by the numbers of FC0_SRC */
enum {
    FROM_PLL_SYS = 1, FROM_PLL_USB, FROM_ROSC, FROM_ROSC_PH, FROM_XOSC, FROM_GPIN0, FROM_GPIN1,
    FROM_REF, FROM_SYS, FROM_PERI, FROM_USB, FROM_ADC,
    FROM_RTC,       /* clk_rtc of the RP2040, clk_hstx of the RP2350 */
    FROM_LPOSC      /* RP2350 */
};
/* Its frequency now, MHz: 0 while it stands. The ring oscillator has its nominal
 * one by DIV and FREQ_RANGE, whatever FREQA and FREQB say; a clock on a pin has
 * none. */
double power_clock_mhz(int from);
/* The same of what a clock generator makes, by the number of its registers */
double power_generator_mhz(int gen);
/* And of the clock output n, clk_gpout0-3, with the part of its period that is high */
double power_gpout_mhz(int n, double *high);

/* 1 while both processors ask for SLEEP */
int power_can_sleep(void);
/* 1 while POWMAN is to switch the core off and both processors wait for it */
int power_can_shut(void);
void power_enter(int state);
/* DORMANT or OFF for up to `cycles` cycles of the host; returns those that
 * passed. DORMANT is over when power_state is POWER_RUN, OFF when
 * power_up_pending is set: the host then starts the chip. */
uint64_t power_dormant(uint64_t cycles);
extern int power_up_pending;
/* Oscillators that stand or start while the processors run from another one:
 * power_poll() looks for the event that ends it. */
extern uint32_t power_osc_waits;
void power_poll(void);

/* What the program spent since the last question (picoemu_power_use) */
enum {
    USE_AWAKE,    /* us in RUN and SLEEP */
    USE_DORMANT,  /* us in DORMANT */
    USE_PLL_SYS,  /* us with PLL_SYS on */
    USE_PLL_USB,  /* us with PLL_USB on */
    USE_PLL_TREE, /* MHz us of the open share of the clock tree while a PLL is on */
    USE_OSC_TREE, /* the same on an oscillator alone */
    USE_SHUT,     /* MHz us of the share that is shut */
    USE_CORES,    /* MHz us of the processors that do not sleep */
    USE_OFF,      /* us with the switched core powered down */
    USE_KEPT,     /* us of each of the two SRAM domains kept meanwhile */
    USE_COUNT
};
double picoemu_power_use(int what);

#endif /* POWER_H */
