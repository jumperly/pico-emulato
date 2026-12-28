#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <emscripten.h>
#include "emulator.h"
#include "gpio.h"
#include "timer.h"
#include "nvic.h"
#include "clocks.h"
#include "power.h"
#include "adc.h"
#include "rom.h"
#include "uart.h"
#include "spi.h"
#include "i2c.h"
#include "pwm.h"
#include "dma.h"
#include "pio.h"
#include "usb.h"
#include "rtc.h"
#include "storage.h"
#include "sdcard.h"
#include "emmc.h"
#include "w5500.h"
#include "w6300.h"
#include "vnet.h"
#include "sdd.h"
#include "devtools.h"
#include "gdb.h"
#include "netbridge.h"
#include "wire.h"
#include "cyw43.h"
#include "clocks.h"
#include "rp2350_rv/rv_cpu.h"
#include "rp2350_rv/rv_clint.h"
#include "rp2350_rv/rv_membus.h"
#include "rp2350_rv/rv_bootrom.h"
#include "rp2350_rv/rp2350_periph.h"
#include "rp2350_rv/rv_icache.h"
#include "rp2350_rv/rp2350_memmap.h"
#include "rp2350_rv/picobin.h"
#include "rp2350_arm/m33_cpu.h"

/* Jumperly: deterministic browser-worker host bridge. No threads, Node or
 * network services are required; all host callbacks are synchronous. */
extern uint64_t global_cycle_count;

typedef enum { ARCH_M0PLUS, ARCH_RV32, ARCH_M33 } arch_t;
static int current_arch = 1;

/* GPIO events carry the level and output-enable *after* each guest write.
 * One event can be timestamped at the instruction's start cycle; the
 * emulator's timing_tick increments the master timeline after execution. */
#define PICOEMU_GPIO_EVENT_CAP 8192u
typedef struct {
    uint32_t token;
    double cycle;
} picoemu_gpio_event_t;
static picoemu_gpio_event_t picoemu_gpio_events[PICOEMU_GPIO_EVENT_CAP];
static uint32_t picoemu_gpio_event_head = 0;
static uint32_t picoemu_gpio_event_tail = 0;
static uint32_t picoemu_gpio_event_overflows = 0;
static double picoemu_gpio_last_event_cycle = 0;
static uint64_t host_peripheral_cycle;
static int host_peripheral_tick;
static int host_buses = 0, servicing_bus = 0;
static unsigned host_next_core = 0;
static uint32_t host_retired_offset[2];
/* What restarted the chip from inside: 1 the watchdog, 2 POWMAN after a
 * power-down, whose pads keep what they had (picoemu_restart), 3 the watchdog
 * for a program that asked for the USB bootloader, which the host has to play */
enum { RESTART_WATCHDOG = 1, RESTART_POWER_UP = 2, RESTART_USB_BOOT = 3 };
static int host_watchdog_reset = 0;
int picoemu_bridge_take_watchdog_reset(void) {
    int reset = host_watchdog_reset;
    host_watchdog_reset = 0;
    return reset;
}
static int host_pwm_dirty = 1;
void picoemu_bridge_pwm_changed(void) { if (host_buses) host_pwm_dirty = 1; }
int picoemu_bridge_pwm_take_dirty(void) {
    int dirty = host_pwm_dirty;
    host_pwm_dirty = 0;
    return dirty;
}
static uint32_t host_pad_out = 0, host_pad_oe = 0;
/* A reset that takes the isolation latches of the pads with it */
static int host_pads_reset;

static void picoemu_gpio_event_clear(void) {
    picoemu_gpio_event_head = picoemu_gpio_event_tail = 0;
    picoemu_gpio_event_overflows = 0;
    picoemu_gpio_last_event_cycle = 0;
    host_pad_out = host_pad_oe = 0;
}

void picoemu_bridge_gpio_changed(void) {
    uint64_t out, oe, isolated;
    gpio_drivers(&out, &oe, &isolated);
    uint32_t new_out = (uint32_t)out, new_oe = (uint32_t)oe;
    if (host_buses) {
        /* RP2350 PADS ISO, set by a reset until the SDK configures the pad: it
         * keeps what it did when the bit was set (9.7), which is nothing after a
         * power-on. */
        uint32_t held = (uint32_t)isolated;
        new_oe = ((new_oe & ~held) | (host_pads_reset ? 0u : host_pad_oe & held)) & ((1u << 30) - 1u);
        new_out = ((new_out & ~held) | (host_pad_out & held)) & new_oe;
    }
    uint32_t changed = (host_pad_out ^ new_out) | (host_pad_oe ^ new_oe);
    host_pad_out = new_out;
    host_pad_oe = new_oe;
    while (changed) {
        uint32_t pin = (uint32_t)__builtin_ctz(changed);
        uint32_t next = (picoemu_gpio_event_head + 1u) % PICOEMU_GPIO_EVENT_CAP;
        changed &= changed - 1u;
        if (next == picoemu_gpio_event_tail) {
            picoemu_gpio_event_overflows++;
            continue;
        }
        uint32_t bit = 1u << pin;
        picoemu_gpio_events[picoemu_gpio_event_head].token =
            pin | ((new_out & bit) ? 32u : 0u) | ((new_oe & bit) ? 64u : 0u);
        picoemu_gpio_events[picoemu_gpio_event_head].cycle = (double)(host_peripheral_tick ? host_peripheral_cycle : global_cycle_count);
        picoemu_gpio_event_head = next;
    }
}

int picoemu_gpio_events_pending(void) {
    return (int)((picoemu_gpio_event_head + PICOEMU_GPIO_EVENT_CAP -
                  picoemu_gpio_event_tail) % PICOEMU_GPIO_EVENT_CAP);
}

int picoemu_gpio_event_pop(void) {
    if (picoemu_gpio_event_head == picoemu_gpio_event_tail) return -1;
    picoemu_gpio_event_t event = picoemu_gpio_events[picoemu_gpio_event_tail];
    picoemu_gpio_event_tail = (picoemu_gpio_event_tail + 1u) % PICOEMU_GPIO_EVENT_CAP;
    picoemu_gpio_last_event_cycle = event.cycle;
    return (int)event.token;
}

double picoemu_gpio_event_cycle(void) { return picoemu_gpio_last_event_cycle; }
uint32_t picoemu_gpio_event_drops(void) { return picoemu_gpio_event_overflows; }

/* JS callback signatures (all synchronous within the same DedicatedWorker):
 * i2c(bus, addr, op, value, cycle) where 0=START, 1=WRITE,
 * 2=READ, 3=STOP. WRITE returns 0 ACK / nonzero NACK;
 * READ returns 0..255. SPI returns MISO byte for each MOSI byte. */
EM_JS(int, picoemu_js_i2c, (int bus, int addr, int op, int value, double cycles), {
    var fn = Module['picoemuI2cCallback'];
    if (typeof fn !== 'function') return op === 2 ? 255 : (op === 1 ? 1 : 0);
    return fn(bus, addr, op, value, cycles) | 0;
});

EM_JS(int, picoemu_js_spi, (int bus, int mosi, double cycles), {
    var fn = Module['picoemuSpiCallback'];
    if (typeof fn !== 'function') return 255;
    return fn(bus, mosi, cycles) & 255;
});

/* Opt-in product bridge. Defer guest DATA_CMD / SSPDR until the host
 * circuit has reached this instruction's time. Legacy browser clients
 * retain the immediate, registered-device API. */
typedef struct { int kind, bus; uint32_t offset, value; } host_bus_op_t;
#define HOST_BUS_CAP 1024
static host_bus_op_t host_bus_ops[HOST_BUS_CAP];
static unsigned int host_bus_count = 0, host_bus_drops = 0;
void picoemu_bridge_deferred_buses(int enabled) {
    host_buses = enabled != 0;
    gpio_set_wired(host_buses);
    dma_set_paced(host_buses);
    adc_set_timed(host_buses);
    power_set_followed(host_buses && current_arch != ARCH_RV32);
    rom_usb_boot_restarts(host_buses && current_arch != ARCH_RV32);
    host_bus_count = host_bus_drops = 0;
    host_pad_out = host_pad_oe = 0;
    host_next_core = 0;
    host_pwm_dirty = 1;
}
int picoemu_bridge_dynamic_i2c(void) { return host_buses; }
int picoemu_bridge_i2c_transaction(int bus, int address, int op, int value) {
    return picoemu_js_i2c(bus, address, op, value, (double)global_cycle_count);
}
int picoemu_bridge_bus_defer(int kind, int bus, uint32_t offset, uint32_t value) {
    if (!host_buses || servicing_bus) return 0;
    if (host_bus_count == HOST_BUS_CAP) host_bus_drops++;
    else host_bus_ops[host_bus_count++] = (host_bus_op_t){kind, bus, offset, value};
    return 1;
}
int picoemu_bridge_bus_pending(void) { return (int)host_bus_count; }
unsigned int picoemu_bridge_bus_drops(void) { return host_bus_drops; }
void picoemu_bridge_bus_service(void) {
    servicing_bus = 1;
    for (unsigned int i = 0; i < host_bus_count; ++i) {
        host_bus_op_t op = host_bus_ops[i];
        if (op.kind == 0) i2c_write32(op.bus, op.offset, op.value);
        else spi_write32(op.bus, op.offset, op.value);
    }
    host_bus_count = 0;
    servicing_bus = 0;
}

typedef struct { uint8_t bus; uint8_t addr; } picoemu_host_i2c_ctx_t;
static picoemu_host_i2c_ctx_t picoemu_host_i2c_contexts[2][I2C_MAX_DEVICES];
static unsigned int picoemu_host_i2c_counts[2] = {0, 0};
static int picoemu_host_i2c_write(void *ctx, uint8_t data) {
    picoemu_host_i2c_ctx_t *c = (picoemu_host_i2c_ctx_t *)ctx;
    return picoemu_js_i2c(c->bus, c->addr, 1, data, (double)global_cycle_count);
}
static uint8_t picoemu_host_i2c_read(void *ctx) {
    picoemu_host_i2c_ctx_t *c = (picoemu_host_i2c_ctx_t *)ctx;
    return (uint8_t)picoemu_js_i2c(c->bus, c->addr, 2, 0,
                                   (double)global_cycle_count);
}
static void picoemu_host_i2c_start(void *ctx) {
    picoemu_host_i2c_ctx_t *c = (picoemu_host_i2c_ctx_t *)ctx;
    (void)picoemu_js_i2c(c->bus, c->addr, 0, 0, (double)global_cycle_count);
}
static void picoemu_host_i2c_stop(void *ctx) {
    picoemu_host_i2c_ctx_t *c = (picoemu_host_i2c_ctx_t *)ctx;
    (void)picoemu_js_i2c(c->bus, c->addr, 3, 0, (double)global_cycle_count);
}

/* Register a known 7-bit address; uses upstream's I2C device registry,
 * avoiding phantom ACKs for unconnected circuit components. */
int picoemu_bridge_i2c_attach(int bus, int address) {
    if (bus < 0 || bus > 1 || address < 0 || address > 0x7f) return 0;
    for (unsigned int i = 0; i < picoemu_host_i2c_counts[bus]; ++i)
        if (picoemu_host_i2c_contexts[bus][i].addr == address) return 1;
    unsigned int n = picoemu_host_i2c_counts[bus];
    if (n >= I2C_MAX_DEVICES) return 0;
    picoemu_host_i2c_ctx_t *ctx = &picoemu_host_i2c_contexts[bus][n];
    ctx->bus = (uint8_t)bus;
    ctx->addr = (uint8_t)address;
    if (i2c_attach_device(bus, (uint8_t)address,
                          picoemu_host_i2c_write, picoemu_host_i2c_read,
                          picoemu_host_i2c_start, picoemu_host_i2c_stop, ctx) != 0)
        return 0;
    picoemu_host_i2c_counts[bus]++;
    return 1;
}

/* Circuit topology can be replaced while the simulation is stopped. */
void picoemu_bridge_i2c_clear(void) {
    i2c_detach_all_devices();
    picoemu_host_i2c_counts[0] = picoemu_host_i2c_counts[1] = 0;
}

static void picoemu_bridge_i2c_restore_after_watchdog(void) {
    for (int bus = 0; bus < 2; ++bus)
        for (unsigned int i = 0; i < picoemu_host_i2c_counts[bus]; ++i) {
            picoemu_host_i2c_ctx_t *ctx = &picoemu_host_i2c_contexts[bus][i];
            i2c_attach_device(bus, ctx->addr,
                              picoemu_host_i2c_write, picoemu_host_i2c_read,
                              picoemu_host_i2c_start, picoemu_host_i2c_stop, ctx);
        }
}

static uint8_t picoemu_host_spi_transfer(void *ctx, uint8_t mosi) {
    int bus = (int)(intptr_t)ctx - 1;
    return (uint8_t)picoemu_js_spi(bus, mosi, (double)global_cycle_count);
}
int picoemu_bridge_spi_attach(int bus) {
    if (bus < 0 || bus > 1) return 0;
    spi_attach_device(bus, picoemu_host_spi_transfer, NULL,
                      (void *)(intptr_t)(bus + 1));
    return 1;
}

int picoemu_bridge_spi_detach(int bus) {
    if (bus < 0 || bus > 1) return 0;
    spi_attach_device(bus, NULL, NULL, NULL);
    return 1;
}

/* Cooperative corepool + net shims implemented in wasm_net.c */
extern int wasm_corepool_num_cores(void);
extern void wasm_corepool_set_num_cores(int n);
extern void corepool_set_step_quantum(int q);
extern int picoemu_net_pop_rx(uint8_t *out, int maxlen);
extern void picoemu_wire_push_rx(const uint8_t *data, int len);

/* UF2 block structure (copied from uf2.c) */
typedef struct {
    uint32_t magic_start0;
    uint32_t magic_start1;
    uint32_t flags;
    uint32_t target_addr;
    uint32_t payload_size;
    uint32_t block_no;
    uint32_t num_blocks;
    uint32_t file_size;
    uint8_t  data[476];
    uint32_t magic_end;
} __attribute__((packed)) uf2_block_t;

#define UF2_MAGIC_START0 0x0A324655
#define UF2_MAGIC_START1 0x9E5D5157
#define UF2_MAGIC_END    0x0AB16F30

static rv_cpu_state_t rv_cores[2];
static rv_membus_state_t rv_bus;
static rv_icache_t rv_icache;

/* WASM device instances (defined early for picoemu_step polling) */
static sdcard_t wasm_sdcard;
static int wasm_sdcard_on = 0;
static emmc_t wasm_emmc;
static int wasm_emmc_on = 0;
static w5500_t wasm_w5500;
static int wasm_w5500_on = 0;
static w6300_t wasm_w6300;
static int wasm_w6300_on = 0;
static int wasm_vnet_on = 0;

/* UART TX buffer: firmware → browser */
#define UART_TX_BUF_SIZE 4096
static uint16_t uart_tx_buf[UART_TX_BUF_SIZE];
static int uart_tx_head = 0;
static int uart_tx_tail = 0;
static uint32_t serial_drops = 0;

/* UART RX buffer: browser → firmware */
static uint8_t uart_rx_buf[256];
static int uart_rx_head = 0;
static int uart_rx_tail = 0;

static void reset_runtime_peripherals(void) {
    gpio_init();
    timer_init();
    nvic_init();
    rom_init();
    /* rom_init rebuilds the RP2040 ROM layout. An RP2350 ARM product
     * reset must keep the RP2350 table (lookup pointer at 0x16), or the
     * SDK's runtime_init_bootrom_reset jumps into the data table and the
     * remaining runtime initializers never run. The RP2350 peripheral
     * block (TIMER0/1, TICKS, QMI, POWMAN, OTP) returns to power-on too. */
    if (current_arch == ARCH_M33) {
        rom_patch_rp2350_arm();
        if (membus_rp2350_periph)
            rp2350_periph_init((rp2350_periph_state_t *)membus_rp2350_periph, 1);
    }
    uart_init();
    spi_init();
    i2c_init();
    pwm_init();
    dma_init();
    pio_init();
    clocks_init();
    adc_init();
    trng_init();
    sha256_init();
    hstx_init();
    usb_init();
    rtc_init();
    xip_reset();
    sio_reset();
}

/* The cycle at which picoemu_run() returns; picoemu_step() has none. */
static uint64_t host_run_end = UINT64_MAX;

/* A byte starts on the line of a UART: the circuit takes it from the end of the
 * run, so the run goes on for a tenth of a byte's time at 115200 baud at most.
 * Not to this very byte: a line of text goes into the FIFO at once. */
#define HOST_UART_US 10u
static void host_run_ends_soon(void) {
    if (host_run_end == UINT64_MAX) return;
    uint64_t end = global_cycle_count + HOST_UART_US * (uint64_t)timing_config.cycles_per_us;
    if (end >= host_run_end) return;
    host_run_end = end;
    if (cpu_wait_end > end) cpu_wait_end = end;
}

/* Override putchar to capture UART TX output from emulator */
void picoemu_bridge_serial_tx(int port, int c) {
    int next = (uart_tx_head + 1) % UART_TX_BUF_SIZE;
    if (next != uart_tx_tail) {
        uart_tx_buf[uart_tx_head] = (uint16_t)((port << 8) | (uint8_t)c);
        uart_tx_head = next;
    } else serial_drops++;
    if (port < 2) host_run_ends_soon();
}

int __attribute__((used)) putchar(int c) {
    picoemu_bridge_serial_tx(0, c);
    return c;
}

int picoemu_init(int arch) {
    global_cycle_count = 0;
    picoemu_bridge_deferred_buses(0);
    membus_set_bootsel(0);
    picoemu_gpio_event_clear();
    picoemu_host_i2c_counts[0] = picoemu_host_i2c_counts[1] = 0;
    current_arch = arch;
    /* The reset values of the peripherals below depend on the chip. */
    membus_rp2350_mode = arch != ARCH_M0PLUS;
    membus_rp2350_arm = arch == ARCH_M33;
    cpu_init();
    memset(cpu.flash, 0xFF, FLASH_SIZE_MAX);
    timing_set_clock_mhz(1);
    reset_runtime_peripherals();
    /* A fresh init drops all boards (loadFirmware calls init per file). */
    w5500_board_detach();
    w6300_board_detach();
    dual_core_init();

    memset(&rv_cores[0], 0, sizeof(rv_cpu_state_t));
    memset(&rv_cores[1], 0, sizeof(rv_cpu_state_t));

    if (arch == ARCH_RV32) {
        membus_rp2350_mode = 1;
        membus_rp2350_arm = 0;
        rv_membus_init(&rv_bus, cpu.flash, FLASH_SIZE_MAX, timing_config.cycles_per_us);
        rv_bootrom_init(rv_bus.rom, rv_bus.rom_size, RP2350_FLASH_BASE, RP2350_SRAM_END);
        rv_icache_init(&rv_icache);
        rv_cpu_init(&rv_cores[0], 0);
        rv_cpu_init(&rv_cores[1], 1);
        rv_cores[0].bus = &rv_bus;
        rv_cores[1].bus = &rv_bus;
        rv_cores[0].icache = &rv_icache;
        rv_cores[1].icache = &rv_icache;
        gdb_is_riscv = 1;
        gdb_rv_harts[0] = &rv_cores[0];
        gdb_rv_harts[1] = &rv_cores[1];
    } else {
        membus_rp2350_mode = (arch == ARCH_M33) ? 1 : 0;
        membus_rp2350_arm = membus_rp2350_mode;
        gdb_is_riscv = 0;
        /* M33 overlay (mirrors main.c): without the 520KB SRAM, RP2350
         * peripherals and ROM patch, RP2350 firmware dies instantly with
         * zero output (SP=0x20082000 is outside the default 264KB). */
        if (arch == ARCH_M33) {
            m33_init_overlay();
            rom_patch_rp2350_arm();
            static uint8_t wasm_m33_sram[520 * 1024];
            memset(wasm_m33_sram, 0, sizeof(wasm_m33_sram));
            rp2350_sram_ptr = wasm_m33_sram;
            mem_set_ram_ptr(wasm_m33_sram, 0x20000000, 520 * 1024);
            static rp2350_periph_state_t wasm_m33_periph;
            rp2350_periph_init(&wasm_m33_periph, 1);
            membus_rp2350_periph = &wasm_m33_periph;
        }
    }

    uart_tx_head = 0;
    uart_tx_tail = 0;
    serial_drops = 0;
    uart_rx_head = 0;
    uart_rx_tail = 0;

    return 1;
}

int picoemu_load_uf2(const uint8_t *data, int len) {
    FILE *f = fopen("/tmp/fw.uf2", "wb");
    if (!f) return 0;
    fwrite(data, 1, len, f);
    fclose(f);
    int ret = load_uf2("/tmp/fw.uf2");
    // load_uf2 sets detected_arch and flash; sync membus mode if RP2350
    if (loader_detected_arch() == FW_ARCH_RV32) {
        membus_rp2350_mode = 1;
        membus_rp2350_arm = 0;
    }
    return ret;
}

int picoemu_load_elf(const uint8_t *data, int len) {
    FILE *f = fopen("/tmp/fw.elf", "wb");
    if (!f) return 0;
    fwrite(data, 1, len, f);
    fclose(f);
    return load_elf("/tmp/fw.elf");
}

void picoemu_reset(void) {
    global_cycle_count = 0;
    host_retired_offset[0] = host_retired_offset[1] = 0;
    host_watchdog_reset = 0;
    watchdog_reboot_pending = 0;
    host_bus_count = host_bus_drops = 0;
    uart_tx_head = uart_tx_tail = 0;
    serial_drops = 0;
    timing_config.cycle_accumulator = 0;
    picoemu_gpio_event_clear();
    /* Observation rings are synchronous state: a reset clears pending
     * events without detaching devices (cross-cutting lockstep rule). */
    jsmirror_reset();
    spimirror_reset();
    if (current_arch == ARCH_RV32) {
        picobin_info_t pbi = picobin_scan(cpu.flash, 4096);
        if (pbi.found && pbi.entry_pc != 0) {
            rv_cpu_reset(&rv_cores[0], pbi.entry_pc);
            if (pbi.entry_sp != 0) rv_cores[0].x[2] = pbi.entry_sp;
        } else {
            rv_cpu_reset(&rv_cores[0], 0x00000000);
        }
        rv_cpu_reset(&rv_cores[1], 0x00000000);
        rv_cores[1].is_halted = 1;
        rv_cores[0].bus = &rv_bus;
        rv_cores[1].bus = &rv_bus;
        rv_cores[0].icache = &rv_icache;
        rv_cores[1].icache = &rv_icache;
    } else {
        cpu_reset_core(CORE0);
        cpu_reset_core(CORE1);
    }
}

/* Product reset releases peripheral state and FIFO/spinlocks as well as CPU
 * registers. Flash is deliberately not reloaded; a cold reset clears SRAM
 * deterministically. Legacy clients keep their existing reset ABI. */
void picoemu_bridge_reset(int cold) {
    if (cold) {
        memset(cpu.ram, 0, RAM_SIZE);
        if (current_arch == ARCH_M33 && rp2350_sram_ptr)
            memset(rp2350_sram_ptr, 0, 520 * 1024);
    }
    reset_runtime_peripherals();
    dual_core_init();
    picoemu_reset();
    /* Boot ROM parks Core1 in the FIFO launch protocol before jumping
     * to the flash application. SDK launch_core1 does not first reset it.
     * The RP2350 ARM boot ROM does the same (same 0, 0, 1, VTOR, SP, PC). */
    if (current_arch != ARCH_RV32)
        sio_set_core1_reset(0);
    rom_take_usb_boot();
    host_next_core = 0;
    host_pwm_dirty = 1;
}

void picoemu_set_clock(int freq_mhz) {
    power_settle();
    timing_set_clock_mhz((uint32_t)freq_mhz);
    /* RV CLINT latches its rate at init; keep it in sync so the clock
     * dropdown affects RV32 timer/mtime too (ARM paths read the global
     * cycles_per_us live). */
    rv_bus.clint.cycles_per_us =
        timing_config.cycles_per_us ? timing_config.cycles_per_us : 1;
}

/* Read one byte from UART TX buffer (firmware output). Returns -1 if empty. */
int picoemu_serial_pop(void) {
    if (uart_tx_tail != uart_tx_head) {
        int ch = uart_tx_buf[uart_tx_tail];
        uart_tx_tail = (uart_tx_tail + 1) % UART_TX_BUF_SIZE;
        return ch;
    }
    return -1;
}

uint32_t picoemu_serial_drops(void) { return serial_drops; }

int picoemu_read_uart(void) {
    int token = picoemu_serial_pop();
    return token < 0 ? -1 : token & 255;
}

/* Read up to max_len bytes from UART TX buffer. Returns bytes read. */
int picoemu_read_uart_bulk(uint8_t *dest, int max_len) {
    int count = 0;
    while (count < max_len && uart_tx_tail != uart_tx_head) {
        dest[count++] = (uint8_t)uart_tx_buf[uart_tx_tail];
        uart_tx_tail = (uart_tx_tail + 1) % UART_TX_BUF_SIZE;
    }
    return count;
}

/* Push a byte into UART RX FIFO (firmware input). */
void picoemu_write_uart(int ch) {
    int next = (uart_rx_head + 1) % 256;
    if (next != uart_rx_tail) {
        uart_rx_buf[uart_rx_head] = (uint8_t)ch;
        uart_rx_head = next;
    }
}

/* Targeted console input: UART0 / UART1 / USB CDC.
 * The legacy picoemu_write_uart() queues bytes and feed_uart_rx() routes
 * them (USB-when-enumerated else UART0 with CR->LF). These exports bypass
 * the queue and push straight at the selected port so the browser Send box
 * can address UART1 or USB explicitly. */
static int port_saw_cr[2] = {0, 0};

void picoemu_write_uart_port(int uart_num, int ch) {
    if (uart_num < 0 || uart_num > 1) return;
    uint8_t b = (uint8_t)ch;
    if (host_buses) {
        /* Without its clock a UART does not see the line. */
        if (!(power_stopped & POWER_UART(uart_num))) uart_rx_push(uart_num, b);
        return;
    }
    if (b == '\r') {
        uart_rx_push(uart_num, (uint8_t)'\n');
        port_saw_cr[uart_num] = 1;
    } else if (b == '\n') {
        if (port_saw_cr[uart_num]) { port_saw_cr[uart_num] = 0; return; }
        uart_rx_push(uart_num, b);
    } else {
        port_saw_cr[uart_num] = 0;
        uart_rx_push(uart_num, b);
    }
}

int picoemu_write_usb(int ch) {
    return usb_cdc_rx_push((uint8_t)ch);
}

/* Is the cable plugged into a host? */
void picoemu_usb_host(int connected) { usb_set_host(connected); }

/* The blocks whose clock stands, POWER_* */
uint32_t picoemu_clocks_stopped(void) { return power_stopped; }

/* A clock by its number of FC0_SRC, FROM_*: its frequency in MHz, 0 while it stands */
double picoemu_clock_mhz(int from) { return power_clock_mhz(from); }

/* The clock outputs, clk_gpout0-3: the frequency in MHz, 0 while the output
 * stands, or the part of the period that is high */
double picoemu_clock_output(int n, int part) {
    double high, mhz;
    if (n < CLK_GPOUT0 || n > CLK_GPOUT3) return 0;
    mhz = power_gpout_mhz(n, &high);
    return part ? high : mhz;
}

/* Port availability probes for the browser port dropdown. UART counts as
 * available once firmware enables it (UARTEN) or has emitted TX traffic;
 * USB counts once CDC is enumerated with both bulk endpoints found. */
int picoemu_uart_active(int uart_num) {
    if (uart_num < 0 || uart_num > 1) return 0;
    if (uart_state[uart_num].tx_activity > 0) return 1;
    if (uart_state[uart_num].cr & UART_CR_UARTEN) return 1;
    return 0;
}

int picoemu_usb_active(void) {
    return usb_cdc_stdio_active();
}

/* Called periodically by the step loop to feed UART RX from our buffer. */
static void feed_uart_rx(void) {
    /* Route like native stdin_pending_flush: USB CDC preferred when enumerated,
     * else UART0. USB gets raw bytes (MicroPython wants CR); UART normalizes
     * CR/CRLF to LF (littleOS shells). */
    static int wasm_saw_cr = 0;
    int usb_active = usb_cdc_stdio_active();
    while (uart_rx_tail != uart_rx_head && (usb_active || uart_rx_room(0))) {
        int ch = uart_rx_buf[uart_rx_tail];
        uart_rx_tail = (uart_rx_tail + 1) % 256;
        if (usb_active) {
            wasm_saw_cr = 0;
            if (!usb_cdc_rx_push((uint8_t)ch))
                uart_rx_push(0, (uint8_t)ch);
        } else if (ch == '\r') {
            uart_rx_push(0, (uint8_t)'\n');
            wasm_saw_cr = 1;
        } else if (ch == '\n') {
            if (wasm_saw_cr) { wasm_saw_cr = 0; continue; }
            uart_rx_push(0, (uint8_t)ch);
        } else {
            wasm_saw_cr = 0;
            uart_rx_push(0, (uint8_t)ch);
        }
    }
    /* Drain WebSocket net RX queue into guest console as well */
    {
        uint8_t tmp[256];
        int n = picoemu_net_pop_rx(tmp, sizeof(tmp));
        for (int i = 0; i < n; i++) {
            if (usb_cdc_stdio_active()) {
                if (!usb_cdc_rx_push((uint8_t)tmp[i]))
                    uart_rx_push(0, tmp[i]);
            } else {
                uart_rx_push(0, tmp[i]);
            }
        }
    }
}

int picoemu_get_gpio(int pin) {
    return gpio_get_pin((uint8_t)pin);
}

int picoemu_get_gpio_raw(int pin) {
    if (pin < 0 || pin >= 48) return 0;
    if (pin < 32) return (int)((gpio_state.gpio_out >> (uint32_t)pin) & 1u);
    return (int)((gpio_state.gpio_out_hi >> (uint32_t)(pin - 32)) & 1u);
}

uint32_t picoemu_get_gpio_out(void) {
    return gpio_state.gpio_out;
}

uint32_t picoemu_get_gpio_oe(void) {
    return gpio_state.gpio_oe;
}

void picoemu_set_gpio(int pin, int val) {
    gpio_set_pin((uint8_t)pin, (uint8_t)val);
}

void picoemu_set_gpio_input(int pin, int val) {
    if (pin >= 0 && pin < 30) gpio_set_input_pin((uint8_t)pin, val ? 1u : 0u);
}

/* The BOOTSEL button of the board, for a program that reads it */
void picoemu_set_bootsel(int pressed) { membus_set_bootsel(pressed); }

uint32_t picoemu_mem_read32(uint32_t addr) {
    if (current_arch == ARCH_RV32)
        return rv_mem_read32(&rv_bus, addr);
    return mem_read32(addr);
}

/* Additive host probes. The TS adapter can keep using the existing 32-bit
 * exports; the narrow forms expose real ARM LDRB/LDRH/STRB/STRH decode for
 * firmware regression tests and 8/16-bit device-register adapters. */
uint32_t picoemu_mem_read16(uint32_t addr) {
    if (current_arch == ARCH_RV32) return rv_mem_read16(&rv_bus, addr);
    return mem_read16(addr);
}
uint32_t picoemu_mem_read8(uint32_t addr) {
    if (current_arch == ARCH_RV32) return rv_mem_read8(&rv_bus, addr);
    return mem_read8(addr);
}
void picoemu_mem_write16(uint32_t addr, uint32_t val) {
    if (current_arch == ARCH_RV32) rv_mem_write16(&rv_bus, addr, (uint16_t)val);
    else mem_write16(addr, (uint16_t)val);
}
void picoemu_mem_write8(uint32_t addr, uint32_t val) {
    if (current_arch == ARCH_RV32) rv_mem_write8(&rv_bus, addr, (uint8_t)val);
    else mem_write8(addr, (uint8_t)val);
}

void picoemu_mem_write32(uint32_t addr, uint32_t val) {
    if (current_arch == ARCH_RV32) {
        rv_mem_write32(&rv_bus, addr, val);
        return;
    }
    mem_write32(addr, val);
}

/* A restart from inside the chip (the watchdog mirrors main.c
 * reboot_from_watchdog, minus CLI paths). The SRAM stays as it is. */
static void picoemu_restart(int cause) {
    power_settle(); /* before the memories that were off are on again */
    watchdog_reboot_pending = 0;
    int usb_boot = rom_take_usb_boot();
    uint32_t scratch[WATCHDOG_NUM_SCRATCH];
    memcpy(scratch, clocks_state.wdog_scratch, sizeof(scratch));
    uint32_t reason = clocks_state.wdog_reason;
    extern cpu_state_dual_t cores[2];
    /* The product bridge's watchdog accounting holds for the RP2350 ARM
     * cores too (same scratch, reason and host-visible reset). */
    if (host_buses) {
        host_retired_offset[0] += cores[0].step_count;
        host_retired_offset[1] += cores[1].step_count;
    }
    clocks_state.wdog_ctrl &= ~(1u << 31);
    /* POWMAN is always on: its timer, scratch and alarm outlive the reset. */
    rp2350_periph_state_t *periph = current_arch == ARCH_M33 ? membus_rp2350_periph : NULL;
    static rp2350_powman_state_t powman;
    if (periph) powman = periph->powman;
    if (cause == RESTART_POWER_UP) gpio_isolate();
    reset_runtime_peripherals();
    if (periph) {
        periph->powman = powman;
        if (cause == RESTART_POWER_UP) rp2350_power_up(periph);
        else periph->powman.regs[POWMAN_CHIP_RESET / 4] = POWMAN_HAD_WATCHDOG_RESET;
    }
    if (host_buses) {
        /* The scratch registers of the watchdog go down with the core. */
        if (cause == RESTART_WATCHDOG) {
            memcpy(clocks_state.wdog_scratch, scratch, sizeof(scratch));
            clocks_state.wdog_reason = reason;
        }
        host_bus_count = 0;
        host_next_core = 0;
        host_pwm_dirty = 1;
        host_watchdog_reset = usb_boot && cause == RESTART_WATCHDOG ? RESTART_USB_BOOT : cause;
        uart_rx_head = uart_rx_tail = 0;
        host_pads_reset = cause == RESTART_WATCHDOG;
        picoemu_bridge_gpio_changed();
        host_pads_reset = 0;
    }
    picoemu_bridge_i2c_restore_after_watchdog();
    w5500_board_reattach();  /* spi_init cleared slots; board keeps state */
    w6300_board_reattach();
    dual_core_init();
    if (current_arch == ARCH_RV32) {
        rv_cpu_reset(&rv_cores[0], 0x00000000);
        rv_cpu_reset(&rv_cores[1], 0x00000000);
        rv_cores[1].is_halted = 1;
    } else {
        cpu_reset_core(CORE0);
        if (wasm_corepool_num_cores() > 1) cpu_reset_core(CORE1);
        if (host_buses) sio_set_core1_reset(0);
    }
}

/* GDB stop state for UI polling (non-blocking RSP via picoemu_gdb_poll) */
static int wasm_gdb_enabled = 0;
static int wasm_gdb_hit = 0;
static int wasm_gdb_hit_core = 0;

int picoemu_gdb_enable(int on) {
    wasm_gdb_enabled = on ? 1 : 0;
    if (on) {
        picoemu_gdb_start();
        picoemu_gdb_notify_stop();
    } else {
        picoemu_gdb_stop();
        wasm_gdb_hit = 0;
    }
    return wasm_gdb_enabled;
}
int picoemu_gdb_is_hit(void) { return wasm_gdb_hit; }
int picoemu_gdb_hit_core(void) { return wasm_gdb_hit_core; }
void picoemu_gdb_break(void) {
    if (wasm_gdb_enabled && gdb.active) {
        /* Inject Ctrl-C like native 'pkt[0]==0x03' path */
        uint8_t c = 0x03;
        picoemu_gdb_push_rx(&c, 1);
    }
}
/* Called each picoemu_step while stopped: drain one RSP packet.
 * Returns 0=resume, 1=resume+single-step once, 2=stay stopped, -1=detached. */
static int picoemu_gdb_service_stopped(void) {
    int r = picoemu_gdb_poll();
    if (r == 0) { wasm_gdb_hit = 0; return 0; }
    if (r == 1) { wasm_gdb_hit = 0; return 1; }
    if (r == -1) { wasm_gdb_hit = 0; wasm_gdb_enabled = 0; return 0; }
    return 2;
}

/* PIO, ADC and DMA through `cycles` system cycles from `began` on. Those in
 * which none of them does anything that shows outside it pass at once. */
static void host_peripherals(uint64_t began, uint64_t cycles) {
    for (uint64_t c = 0; c < cycles;) {
        uint64_t quiet = dma_has_work() ? 0 : pio_quiet_cycles();
        if (quiet) {
            uint64_t conversion = adc_quiet_cycles(timing_config.cycles_per_us);
            if (conversion < quiet) quiet = conversion;
            if (cycles - c < quiet) quiet = cycles - c;
        }
        if (quiet) {
            pio_rest(quiet);
            adc_rest(quiet);
            c += quiet;
            continue;
        }
        cpu_outside++;
        host_peripheral_tick = 1;
        host_peripheral_cycle = began + ++c;
        pio_step();
        adc_tick(timing_config.cycles_per_us);
        dma_tick();
    }
    host_peripheral_tick = 0;
}

int picoemu_step(int n_instructions) {
    cpu_outside++; /* the host may have changed anything */
    if (host_bus_count) return 0;
    if (timing_config.cycles_per_us == 0)
        timing_set_clock_mhz(1);
    int ncores = wasm_corepool_num_cores();
    if (ncores < 1) ncores = 1;
    if (ncores > 2) ncores = 2;

    if (current_arch == ARCH_RV32) {
        int total = 0;
        uint32_t poll_ctr = 0;
        while (total < n_instructions) {
            /* If stopped on breakpoint, service RSP without advancing */
            if (wasm_gdb_hit) {
                int svc = picoemu_gdb_service_stopped();
                if (svc == 2) break; /* still stopped */
                if (svc == 1) {
                    /* single-step once then re-stop */
                    if (!rv_rom_intercept(&rv_cores[0])) rv_cpu_step(&rv_cores[0]);
                    total++;
                    wasm_gdb_hit = 1;
                    picoemu_gdb_notify_stop();
                    break;
                }
                /* svc==0 resumed */
            }
            /* GDB non-blocking stop check (breakpoints/watchpoints/step) */
            if (wasm_gdb_enabled && gdb.active && !wasm_gdb_hit) {
                if (gdb_should_stop(rv_cores[0].pc, 0)) {
                    wasm_gdb_hit = 1; wasm_gdb_hit_core = 0; gdb.stop_core = 0;
                    picoemu_gdb_notify_stop();
                    break;
                }
                if (wasm_corepool_num_cores() > 1 && !rv_cores[1].is_halted &&
                    gdb_should_stop(rv_cores[1].pc, 1)) {
                    wasm_gdb_hit = 1; wasm_gdb_hit_core = 1; gdb.stop_core = 1;
                    picoemu_gdb_notify_stop();
                    break;
                }
            }
            if (rv_cpu_is_halted(&rv_cores[0]))
                break;
            if (!rv_cores[0].is_wfi) {
                if (!rv_rom_intercept(&rv_cores[0])) {
                    rv_cpu_step(&rv_cores[0]);
                    total++;
                }
            } else {
                /* WFI: guest makes no progress but host-clocked pumps
                 * (BLE beacon, periodic RA) must stay alive. Throttled. */
                static uint32_t wfi_poll_ctr = 0;
                if ((++wfi_poll_ctr & 0x3FF) == 0) {
                    cyw43_bt_beacon_poll();
                    cyw43_bt_hci_poll();
                    cyw43_ndp_ra_poll();
                }
            }
            if (ncores > 1 && !rv_cores[1].is_halted && !rv_cores[1].is_wfi) {
                if (!rv_rom_intercept(&rv_cores[1]))
                    rv_cpu_step(&rv_cores[1]);
            }
            /* Advance PIO + USB like native cooperative loop */
            pio_step();
            usb_step();
            uart_tick();
            rv_clint_tick(&rv_bus.clint, 1);
            if (rv_bus.clint.cycle_accum == 0) {
                uint32_t t0 = timer_state.intr;
                uint32_t t1 = rv_bus.periph.timer1.intr;
                timer_tick(1);
                rp2350_periph_tick(&rv_bus.periph, 1);
                /* TIMER alarms have no CLINT line: bridge fresh edges so
                 * SDK alarm-pool sleep (TIMER + WFI) can wake the hart. */
                if ((timer_state.intr & ~t0) != 0)
                    rv_clint_timer_fired(&rv_bus.clint, 0);
                if ((rv_bus.periph.timer1.intr & ~t1) != 0)
                    rv_clint_timer_fired(&rv_bus.clint, 1);
            }
            rv_clint_check_interrupts(&rv_bus.clint, &rv_cores[0]);
            if (ncores > 1 && !rv_cores[1].is_halted)
                rv_clint_check_interrupts(&rv_bus.clint, &rv_cores[1]);
            if (ncores > 1 && rv_cores[1].is_halted) {
                uint32_t h1_entry, h1_sp, h1_arg;
                if (rv_membus_check_hart1_launch(&rv_bus, &h1_entry, &h1_sp, &h1_arg)) {
                    rv_cpu_reset(&rv_cores[1], h1_entry);
                    rv_cores[1].x[2] = h1_sp;
                    rv_cores[1].x[10] = h1_arg;
                }
            }
            if ((total & 0x3FF) == 0) {
                feed_uart_rx();
                net_bridge_poll();
                wire_poll();
                cyw43_tap_poll();
                if (wasm_vnet_on) vnet_poll();
                cyw43_bt_beacon_poll();
                cyw43_bt_hci_bridge_poll();  /* no-op in browser, keeps parity */
                cyw43_bt_hci_poll();
                cyw43_ndp_ra_poll();
                if (wasm_w5500_on) w5500_poll(&wasm_w5500);
                if (wasm_w6300_on) w6300_poll(&wasm_w6300);
                w5500_board_poll();  /* no-op unless pico-eth on */
                w6300_board_poll();  /* no-op unless pico-w6300 on */
                if (fault_count > 0) fault_check(rv_cores[0].cycle_count);
                if (script_enabled) script_poll((uint32_t)(rv_cores[0].cycle_count / (timing_config.cycles_per_us ? timing_config.cycles_per_us : 1)));
            }
            if (++poll_ctr >= 0xFFFFF) {
                poll_ctr = 0;
                if (wasm_sdcard_on) sdcard_flush(&wasm_sdcard);
                if (wasm_emmc_on) emmc_flush(&wasm_emmc);
            }
            if (watchdog_reboot_pending) picoemu_restart(RESTART_WATCHDOG);
            if (rv_cores[0].csr[CSR_MCAUSE] == MCAUSE_BREAKPOINT && rv_cores[0].x[10] == 0x20026)
                break;
            if (total >= n_instructions)
                break;
        }
        feed_uart_rx();
        return total;
    } else {
        int total = 0;
        uint32_t poll_ctr = 0;
        extern cpu_state_dual_t cores[2];
        while (total < n_instructions) {
            if (wasm_gdb_enabled) cpu_leave_live(); /* GDB looks at cores[] */
            if (wasm_gdb_hit) {
                int svc = picoemu_gdb_service_stopped();
                if (svc == 2) break;
                if (svc == 1) {
                    cpu_step_core((int)wasm_gdb_hit_core);
                    total++;
                    wasm_gdb_hit = 1;
                    picoemu_gdb_notify_stop();
                    break;
                }
            }
            if (wasm_gdb_enabled && gdb.active && !wasm_gdb_hit) {
                int stop = 0;
                for (int gc = 0; gc < ncores; gc++) {
                    if (!cores[gc].is_halted && gdb_should_stop(cores[gc].r[15], gc)) {
                        wasm_gdb_hit = 1; wasm_gdb_hit_core = gc; gdb.stop_core = gc;
                        picoemu_gdb_notify_stop();
                        stop = 1; break;
                    }
                }
                if (stop) break;
            }
            /* On a board only the cores stand in lockup: the clocks, the
             * peripherals and the watchdog go on until a reset. */
            if (!host_buses && cpu_is_halted_core(0) &&
                (ncores <= 1 || cpu_is_halted_core(1)))
                break;
            if (power_state >= POWER_DORMANT) {
                /* Nothing moves but the time of the host, up to what ends it. */
                power_dormant(host_run_end == UINT64_MAX ? timing_config.cycles_per_us
                                                         : host_run_end - global_cycle_count);
                if (power_up_pending) picoemu_restart(RESTART_POWER_UP);
                if (++total >= n_instructions || host_pwm_dirty || global_cycle_count >= host_run_end)
                    break;
                continue;
            }
            uint64_t before_cycles = global_cycle_count;
            /* WFI fast-forward (native dual_core_step mirror): when every
             * active core is asleep, jump guest time to the next timer
             * deadline instead of spinning. Skipped cycles count against
             * the budget so picoemu_step(n) keeps its contract. */
            extern cpu_state_dual_t cores[2];
            int c0sleep = cores[0].is_wfi || cpu_is_halted_core(0);
            int c1gone = (ncores <= 1 || cpu_is_halted_core(1) || cores[1].is_wfi);
            int asleep = c0sleep && c1gone;
            int next = asleep && power_can_shut() ? POWER_OFF
                     : asleep && power_can_sleep() ? POWER_SLEEP : POWER_RUN;
            if (next != POWER_RUN) {
                power_enter(next);
                if (host_pwm_dirty) break; /* the circuit sees the PWM stop first */
                if (next == POWER_OFF) continue;
            }
            if (asleep) {
                uint32_t chunk_us = timer_next_wakeup_us();
                /* TIMER1 (RP2350 SDK alarm-pool home) has its own
                 * deadline: without the min() the chunk overshoots
                 * TIMER1 alarms, and without the tick below the HW
                 * alarm never fires in-browser, so alarm-pool sleeps
                 * (MicroPython time.sleep) never wake via IRQ. */
                if (membus_rp2350_mode && membus_rp2350_periph) {
                    uint32_t t1 = rp2350_timer1_next_wakeup_us(
                        (rp2350_periph_state_t *)membus_rp2350_periph);
                    if (t1 < chunk_us) chunk_us = t1;
                }
                if (host_buses && chunk_us > 1) chunk_us = 1;
                if (chunk_us > 10000) chunk_us = 10000;
                if (chunk_us == 0) chunk_us = 1;
                uint32_t cpus = timing_config.cycles_per_us ?
                    timing_config.cycles_per_us : 1;
                uint32_t sleep_cycles = chunk_us * cpus;
                /* Not past the next microsecond, a PIO edge, a DMA transfer, a
                 * PWM interrupt or the time the host asked for. */
                if (host_buses) {
                    sleep_cycles = cpu_quiet_cycles(0);
                    if (host_run_end - global_cycle_count < sleep_cycles)
                        sleep_cycles = (uint32_t)(host_run_end - global_cycle_count);
                }
                for (int c = 0; c < ncores; c++)
                    if (!nvic_sleeps_deep(c)) systick_tick_for_core(c, sleep_cycles);
                uint32_t acc = timing_config.cycle_accumulator + sleep_cycles;
                chunk_us = acc / cpus;
                timing_config.cycle_accumulator = acc % cpus;
                if (chunk_us) {
                    timer_tick(chunk_us);
                    rtc_tick(chunk_us);
                }
                if (membus_rp2350_mode && membus_rp2350_periph) {
                    rp2350_periph_tick((rp2350_periph_state_t *)membus_rp2350_periph,
                                       chunk_us);
                }
                for (int c = 0; c < ncores; c++)
                    if (cores[c].is_wfi && nvic_wakes(c, 0)) cores[c].is_wfi = 0;
                /* Bounded spurious wakeup (native mirror): SDK WFE loops
                 * always re-check their condition, so waking core0 every
                 * ~5ms of fast-forwarded time is harmless and prevents
                 * eternal sleep when no IRQ was ever programmed. Not in the
                 * product: a sleep lasts as long as on the chip. */
                static uint32_t wasm_wfe_acc_us = 0;
                wasm_wfe_acc_us += chunk_us;
                if (!host_buses && wasm_wfe_acc_us >= 5000 && cores[0].is_wfi) {
                    wasm_wfe_acc_us = 0;
                    cores[0].is_wfi = 0;
                }
                total += host_buses ? 1 : sleep_cycles;
                global_cycle_count += sleep_cycles;
                pwm_tick(sleep_cycles);
            } else if (host_buses) {
                /* In the product the two cores must not execute a second
                 * instruction across an outstanding circuit GPIO/bus edge.
                 * Round-robin one runnable core per host step; shared time is
                 * still advanced by the clock owner in timing_tick. */
                unsigned c = host_next_core;
                if (c >= (unsigned)ncores || cores[c].is_wfi || cpu_is_halted_core(c))
                    c ^= 1u;
                if (c < (unsigned)ncores && !cores[c].is_wfi && !cpu_is_halted_core(c)) {
                    cpu_step_live((int)c);
                    host_next_core = c ^ 1u;
                }
                total++;
            } else {
                if (!cores[0].is_wfi && !cpu_is_halted_core(0)) cpu_step_core(0);
                total++;
                if (!host_bus_count && ncores > 1 && !cpu_is_halted_core(1) && !cores[1].is_wfi)
                    cpu_step_core(1);
            }
            if (host_buses) {
                /* PIO follows the shared system clock, not the number of
                 * runnable CPU cores. At most an instruction's worth of
                 * cycles elapses before returning to the circuit. */
                uint64_t cycles = global_cycle_count - before_cycles;
                watchdog_advance(cycles, timing_config.cycles_per_us);
                /* The pulses that pace a DMA channel come in the last cycle: a
                 * sleep ends with them. */
                uint64_t last = cycles && dma_is_busy();
                if (!cycles) pio_forced_step();
                host_peripherals(before_cycles, cycles - last);
                dma_pace(cycles);
                host_peripherals(before_cycles + cycles - last, last);
                dma_refresh_irq();
                adc_refresh_irq();
                /* Peripheral interrupts can become pending during a WFI
                 * advance, not just during timer_tick above. The time of a core
                 * that sleeps beside the other one has not been counted yet. */
                for (int c = 0; c < ncores; ++c)
                    if (cores[c].is_wfi && nvic_wakes(c, asleep ? 0 : (uint32_t)cycles)) cores[c].is_wfi = 0;
                uart_advance((uint32_t)cycles);
                if (power_osc_waits) power_poll();
                /* A core that wakes brings the clocks of WAKE_EN back. */
                if (power_state == POWER_SLEEP &&
                    !(cores[0].is_wfi && (cpu_is_halted_core(1) || cores[1].is_wfi)))
                    power_enter(POWER_RUN);
            } else {
                pio_step();
                uart_tick();
            }
            if (!(power_stopped & POWER_USB)) usb_step();
            if ((total & 0x3FF) == 0) {
                feed_uart_rx();
                net_bridge_poll();
                wire_poll();
                cyw43_tap_poll();
                if (wasm_vnet_on) vnet_poll();
                cyw43_bt_beacon_poll();
                cyw43_bt_hci_bridge_poll();  /* no-op in browser, keeps parity */
                cyw43_bt_hci_poll();
                cyw43_ndp_ra_poll();
                if (wasm_w5500_on) w5500_poll(&wasm_w5500);
                if (wasm_w6300_on) w6300_poll(&wasm_w6300);
                w5500_board_poll();  /* no-op unless pico-eth on */
                w6300_board_poll();  /* no-op unless pico-w6300 on */
                if (fault_count > 0) fault_check(global_cycle_count);
                if (script_enabled) {
                    uint32_t eus = timing_config.cycles_per_us ?
                        (uint32_t)(global_cycle_count / timing_config.cycles_per_us) : 0;
                    script_poll(eus);
                }
            }
            if (++poll_ctr >= 0xFFFFF) {
                poll_ctr = 0;
                if (wasm_sdcard_on) sdcard_flush(&wasm_sdcard);
                if (wasm_emmc_on) emmc_flush(&wasm_emmc);
            }
            if (watchdog_reboot_pending) {
                cpu_leave_live();
                picoemu_restart(RESTART_WATCHDOG);
            }
            if (host_bus_count || (host_buses && (picoemu_gpio_events_pending() || host_pwm_dirty)) || total >= n_instructions)
                break;
            if (host_buses && global_cycle_count >= host_run_end)
                break;
        }
        cpu_leave_live();
        feed_uart_rx();
        return total;
    }
}

/* The step of a host with a circuit: runs until `cycles` system cycles have
 * passed, `steps` steps are done or something happened that the circuit has to
 * see (an edge, a PWM register, a bus request, a reset, and 10 us after it a
 * byte of a UART). Returns the steps: an instruction of one core, or a sleep of
 * both of at most a microsecond. */
static int host_skips_waits = 1;
int picoemu_run(int cycles, int steps) {
    host_run_end = global_cycle_count + (uint64_t)(cycles > 0 ? cycles : 1);
    cpu_wait_end = host_skips_waits ? host_run_end : 0;
    int done = picoemu_step(steps);
    host_run_end = UINT64_MAX;
    cpu_wait_end = 0;
    return done;
}

/* 0 runs every instruction of a waiting loop, for a comparison. */
void picoemu_bridge_skip_waits(int on) { host_skips_waits = on != 0; }

int picoemu_is_halted(void) {
    if (current_arch == ARCH_RV32)
        return rv_cpu_is_halted(&rv_cores[0]);
    return cpu_is_halted_core(0);
}

int picoemu_core_halted(int core) {
    if (core < 0 || core > 1) return 1;
    if (current_arch == ARCH_RV32) return rv_cpu_is_halted(&rv_cores[core]);
    return cpu_is_halted_core(core);
}

/* Of a core in lockup: the frame of the fault that nobody handled (`what` 0, see
 * cpu_lockup_frame()), the FAULT_ it was (1) and its address (2). */
unsigned picoemu_core_lockup(int core, int what) {
    uint32_t address = 0;
    if (current_arch == ARCH_RV32) return 0;
    if (!what) return cpu_lockup_frame(core);
    int cause = cpu_lockup_cause(core, &address);
    return what == 1 ? (unsigned)cause : address;
}

void picoemu_get_core_state(int core, uint32_t *pc, uint32_t *sp) {
    if (current_arch == ARCH_RV32) {
        if (core == 0) { *pc = rv_cores[0].pc; *sp = rv_cores[0].x[2]; }
        else { *pc = rv_cores[1].pc; *sp = rv_cores[1].x[2]; }
    } else {
        extern cpu_state_dual_t cores[2];
        if (core == 0) { *pc = cores[0].r[15]; *sp = cores[0].r[13]; }
        else { *pc = cores[1].r[15]; *sp = cores[1].r[13]; }
    }
}

/* Sim-time stamp for the runner (multi-board lockstep edge stamps +
 * skew/pace accounting): total retired cycles on core 0. Exact as a
 * double below 2^53. Synchronous with picoemu_step. */
double picoemu_cycle_count(void) {
    extern uint64_t global_cycle_count;
    if (current_arch == ARCH_RV32)
        return (double)rv_cores[0].cycle_count;
    return (double)global_cycle_count;
}

uint32_t picoemu_instruction_count(int core) {
    if (core < 0 || core > 1) return 0;
    if (current_arch == ARCH_RV32) return rv_cores[core].step_count;
    extern cpu_state_dual_t cores[2];
    return cores[core].step_count + host_retired_offset[core];
}

uint8_t *picoemu_get_flash_ptr(void) {
    return cpu.flash;
}

uint8_t *picoemu_get_sram_ptr(void) {
    return rv_bus.sram;
}

/* USB comprehesion probe: (enum<<16)|ctrl_state, for diagnosing stalls */
uint32_t picoemu_usb_state32(void) {
    extern int usb_enum_state_dbg(void);
    extern int usb_ctrl_state_dbg(void);
    return ((uint32_t)(uint32_t)usb_enum_state_dbg() << 16) |
           (uint32_t)(uint32_t)usb_ctrl_state_dbg();
}

/* ============ Completed WASM controls (cores/JIT/debug/flash/SD/net) ============ */

void picoemu_set_cores(int n) {
    wasm_corepool_set_num_cores(n);
    if (n == 1) num_active_cores = 1;
    else if (n == 2) num_active_cores = 2;
}
int picoemu_get_cores(void) { return wasm_corepool_num_cores(); }
void picoemu_set_quantum(int q) { corepool_set_step_quantum(q); }
void picoemu_set_jit(int on) { jit_enable(on ? 1 : 0); }
void picoemu_set_debug(int on, int core) {
    extern cpu_state_dual_t cores[2];
    if (core < 0 || core > 1) {
        cores[0].debug_enabled = on ? 1 : 0;
        cores[1].debug_enabled = on ? 1 : 0;
        rv_cores[0].debug_enabled = on ? 1 : 0;
        rv_cores[1].debug_enabled = on ? 1 : 0;
    } else if (current_arch == ARCH_RV32) {
        rv_cores[core].debug_enabled = on ? 1 : 0;
    } else {
        cores[core].debug_enabled = on ? 1 : 0;
    }
}
void picoemu_set_semihosting(int on) { semihosting_enabled = on ? 1 : 0; }

/* Flash persistence via MEMFS (/flash.bin + /persist for IDBFS) */
int picoemu_flash_save(void) {
    FILE *f = fopen("/flash.bin", "wb");
    if (!f) return 0;
    size_t n = fwrite(cpu.flash, 1, FLASH_SIZE_MAX, f);
    fclose(f);
    EM_ASM({ try { if (typeof FS !== 'undefined' && FS.syncfs) FS.syncfs(function(){}); } catch(e) {} });
    return (int)n;
}
int picoemu_flash_load(void) {
    FILE *f = fopen("/flash.bin", "rb");
    if (!f) f = fopen("/persist/picoemu_flash.bin", "rb");
    if (!f) return 0;
    size_t n = fread(cpu.flash, 1, FLASH_SIZE_MAX, f);
    fclose(f);
    return (int)n;
}
int picoemu_flash_write(const uint8_t *data, int len, int offset) {
    if (!data || len <= 0) return 0;
    if (offset < 0) offset = 0;
    if ((uint32_t)offset >= FLASH_SIZE_MAX) return 0;
    if ((uint32_t)len > FLASH_SIZE_MAX - (uint32_t)offset) len = (int)(FLASH_SIZE_MAX - (uint32_t)offset);
    memcpy(cpu.flash + offset, data, (size_t)len);
    return len;
}

/* SD/eMMC images from JS buffers -> MEMFS -> native init + SPI attach */
int picoemu_sdcard_load(const uint8_t *data, int len, int spi_num) {
    if (!data || len <= 0) return -1;
    FILE *f = fopen("/sdcard.img", "wb");
    if (!f) return -1;
    fwrite(data, 1, (size_t)len, f);
    fclose(f);
    if (wasm_sdcard_on) { sdcard_flush(&wasm_sdcard); sdcard_cleanup(&wasm_sdcard); wasm_sdcard_on = 0; }
    size_t mb = ((size_t)len + (1024*1024-1)) / (1024*1024);
    if (mb < 1) mb = 1;
    if (sdcard_init(&wasm_sdcard, "/sdcard.img", mb * 1024 * 1024) < 0) return -1;
    spi_attach_device(spi_num, sdcard_spi_xfer, sdcard_spi_cs, &wasm_sdcard);
    wasm_sdcard_on = 1;
    return 0;
}
int picoemu_emmc_load(const uint8_t *data, int len, int spi_num) {
    if (!data || len <= 0) return -1;
    FILE *f = fopen("/emmc.img", "wb");
    if (!f) return -1;
    fwrite(data, 1, (size_t)len, f);
    fclose(f);
    if (wasm_emmc_on) { emmc_flush(&wasm_emmc); emmc_cleanup(&wasm_emmc); wasm_emmc_on = 0; }
    size_t mb = ((size_t)len + (1024*1024-1)) / (1024*1024);
    if (mb < 1) mb = 1;
    if (emmc_init(&wasm_emmc, "/emmc.img", mb * 1024 * 1024) < 0) return -1;
    spi_attach_device(spi_num, emmc_spi_xfer, emmc_spi_cs, &wasm_emmc);
    wasm_emmc_on = 1;
    return 0;
}

/* Virtual net + W5500 + SDD + pico-eth board */
int picoemu_net_enable(int live) {
    if (!wasm_vnet_on) { vnet_init(); wasm_vnet_on = 1; }
    if (live && !wasm_w5500_on) {
        w5500_init(&wasm_w5500);
        w5500_set_live(&wasm_w5500, 1);
        wasm_w5500_on = 1;
    }
    return 1;
}
/* Called by w5500_macraw_attach() (shared with native): the MACRAW path
 * brought vnet up itself, so mark the WASM flag — otherwise picoemu_step
 * skips vnet_poll() and gateway frames never arrive. */
void w5500_macraw_vnet_mark(void) {
    wasm_vnet_on = 1;
}
/* Same for the W6300 MACRAW path. */
void w6300_macraw_vnet_mark(void) {
    wasm_vnet_on = 1;
}
/* Single-gateway switch for the browser/Node UI (default ON). */
void picoemu_w5500_gw_enable(int on) {
    w5500_gw_enable_set(on);
}
/* pico-eth board (WIZnet W5500-EVB-Pico) for the browser/Node builds.
 * on=0 detaches; live=1 mirrors SEND to the WS proxy like -net-live. */
int picoemu_board_eth(int on, int live, int spi) {
    if (!on) { w5500_board_detach(); return 0; }
    if (spi < 0 || spi > 1) spi = 0;
    if (w5500_board_enabled()) {
        w5500_board_set_live(live);
        return 1;
    }
    w5500_board_attach(spi, live);
    return 1;
}
/* pico-w6300 board (WIZnet W6300-EVB-Pico): QSPI-single on the same
 * PL022 path; CSn=16/RSTn=22/INTn=15. */
int picoemu_board_eth6300(int on, int live, int spi) {
    if (!on) { w6300_board_detach(); return 0; }
    if (spi < 0 || spi > 1) spi = 0;
    if (w6300_board_enabled()) {
        w6300_board_set_live(live);
        return 1;
    }
    w6300_board_attach(spi, live);
    return 1;
}
/* W6300 live floating device + gateway switch (mirrors W5500 pair). */
int picoemu_net_enable6300(int live) {
    if (!wasm_vnet_on) { vnet_init(); wasm_vnet_on = 1; }
    if (live && !wasm_w6300_on) {
        w6300_init(&wasm_w6300);
        w6300_set_live(&wasm_w6300, 1);
        wasm_w6300_on = 1;
    }
    return 1;
}
void picoemu_w6300_gw_enable(int on) {
    w6300_gw_enable_set(on);
}
int picoemu_sdd_add(const char *arg) {
    if (!arg) return -1;
    sdd_init();
    int rc = sdd_create_from_arg((char*)arg);
    /* Boards are direct SPI attaches, not registry members: the
     * clean-slate detach wiped them. Put enabled boards back onto
     * empty slots only, so an explicit spimirror that claimed the
     * bus keeps it (same rule as the native CLI path). */
    if (w5500_board_enabled() &&
        spi_state[w5500_board_spi()].device.xfer == NULL)
        w5500_board_reattach();
    if (w6300_board_enabled() &&
        spi_state[w6300_board_spi()].device.xfer == NULL)
        w6300_board_reattach();
    return rc;
}
/* ETH mesh RX from BroadcastChannel/WebSocket proxy -> vnet */
static int eth_from_gateway = 0;  /* guard: don't mirror gateway frames back */
int picoemu_eth_push_rx(const uint8_t *data, int len) {
    if (!data || len < 14 || len > 1522) return -1;
    if (!wasm_vnet_on) { vnet_init(); wasm_vnet_on = 1; }
    eth_from_gateway = 1;
    vnet_tx_frame(-1, data, len);
    eth_from_gateway = 0;
    return 0;
}

/* WS gateway uplink: ring of guest-originated ETH frames for the browser
 * to forward (raw) to the Go gateway. Enabled via picoemu_eth_set_uplink. */
#define WS_UPLINK_N 32
#define WS_UPLINK_MTU 1522
static uint8_t ws_up_buf[WS_UPLINK_N][WS_UPLINK_MTU];
static int ws_up_len[WS_UPLINK_N];
static int ws_up_head = 0, ws_up_tail = 0, ws_up_on = 0;

static void ws_uplink_mirror(const uint8_t *frame, int len) {
    if (!ws_up_on || eth_from_gateway) return;
    if (!frame || len < 14 || len > WS_UPLINK_MTU) return;
    int n = (ws_up_head + 1) % WS_UPLINK_N;
    if (n == ws_up_tail) return;  /* full: drop oldest? no, drop newest */
    memcpy(ws_up_buf[ws_up_head], frame, (size_t)len);
    ws_up_len[ws_up_head] = len;
    ws_up_head = n;
}

void picoemu_eth_set_uplink(int on) {
    ws_up_on = on ? 1 : 0;
    if (on) {
        if (!wasm_vnet_on) { vnet_init(); wasm_vnet_on = 1; }
        vnet_ws_mirror = ws_uplink_mirror;
    } else {
        vnet_ws_mirror = NULL;
        ws_up_head = ws_up_tail = 0;
    }
}

/* CYW43 WiFi enable (mirrors native -wifi/-nodhcp): powers the gSPI
 * model and attaches its vnet port. nodhcp=1 disables the fake
 * DHCP/DNS/ARP/ICMP/NDP server so a WS gateway provides them. */
static int wifi_inited = 0;
static void wifi_ensure_init(void) {
    cyw43.enabled = 1;
    if (!wifi_inited) {
        wifi_inited = 1;
        cyw43_init();  /* pio_num=-1 for autodetect + default scan APs */
    }
    if (!wasm_vnet_on) { vnet_init(); wasm_vnet_on = 1; }
    cyw43_vnet_attach();
}
int picoemu_wifi_enable(int nodhcp) {
    if (nodhcp) cyw43_no_fake_dhcp = 1;
    wifi_ensure_init();
    return 1;
}

/* Board integration of the CYW43439 (cyw43.h, cyw43_host_*): a host that
 * models the board around the chip (Jumperly) drives WL_REG_ON and the
 * WL_GPIO inputs, reads the WL_GPIO outputs and owns the scan list. */
int picoemu_cyw43_host_mode(int scan_only) {
    wifi_ensure_init();
    cyw43_host_scan_only(scan_only);
    return 1;
}
void picoemu_cyw43_power(int on) { cyw43_host_power(on); }
void picoemu_cyw43_set_gpio_in(uint32_t bits) { cyw43_host_set_gpio_in(bits); }
uint32_t picoemu_cyw43_gpio_state(void) { return cyw43_host_gpio_state(); }
uint32_t picoemu_cyw43_probe(char *out, int max) { return cyw43_host_probe(out, max); }
int picoemu_cyw43_refusal(void) { return cyw43_host_refusal(); }
/* The access point around the board, the time of its air, and the Ethernet
 * frames of the station: the host is the network behind that access point. */
void picoemu_cyw43_set_mac(const uint8_t *mac) { cyw43_set_mac(mac); }
void picoemu_cyw43_set_ap(const char *ssid, int ssid_len, const char *key, int key_len,
                          const uint8_t *bssid, int channel, int rssi) {
    cyw43_host_set_ap(ssid, ssid_len, key, key_len, bssid, channel, rssi);
}
void picoemu_cyw43_around(const char *ssid, int ssid_len, const uint8_t *bssid, int channel,
                          int rssi, int secured) {
    cyw43_host_around(ssid, ssid_len, bssid, channel, rssi, secured);
}
void picoemu_cyw43_air(double now_us) { cyw43_host_air((uint64_t)now_us); }
int picoemu_cyw43_link(void) { return cyw43_host_link(); }
int picoemu_cyw43_eth_tx(uint8_t *out, int max) { return cyw43_host_eth_tx(out, max); }
int picoemu_cyw43_eth_rx(const uint8_t *frame, int len) { return cyw43_host_eth_rx(frame, len); }
/* The number of the board: the unique ID of its flash, the chip id of an RP2350 */
void picoemu_set_board_number(uint32_t number) { set_board_number(number); }

/* Drain one queued frame into out[], up to maxlen. Returns frame length,
 * 0 when empty, -1 when the frame doesn't fit (retry with bigger buffer). */
int picoemu_eth_pop_tx(uint8_t *out, int maxlen) {
    if (ws_up_head == ws_up_tail) return 0;
    int len = ws_up_len[ws_up_tail];
    if (!out || len > maxlen) return -1;
    memcpy(out, ws_up_buf[ws_up_tail], (size_t)len);
    ws_up_tail = (ws_up_tail + 1) % WS_UPLINK_N;
    return len;
}

/* BLE HCI uplink for browsers (mirrors --bt-hci without sockets):
 * enable JS H4 ring, drain guest->controller packets, inject replies. */
int picoemu_bt_hci_enable(int on) {
    wifi_ensure_init();
    cyw43_bt_hci_js_enable(on);
    return 1;
}
int picoemu_bt_hci_pop_tx(uint8_t *out, int maxlen) {
    return cyw43_bt_hci_js_pop(out, maxlen);
}
int picoemu_bt_hci_push_rx(const uint8_t *data, int len) {
    if (!data || len < 2 || len > 1088) return -1;
    cyw43_bt_hci_js_push(data, len);
    return 0;
}
/* W5500 proxy RX into live device(s). The pico-eth board owns its own
 * instance; when it is on, the proxy targets it (same 8-socket model). */
int picoemu_w5500_push_rx(int sock, const uint8_t *data, int len) {
    extern int picoemu_w5500_dev_push_rx(w5500_t *dev, int sock, const uint8_t *data, int len);
    if (w5500_board_enabled())
        return picoemu_w5500_dev_push_rx(w5500_board_dev(), sock, data, len);
    if (!wasm_w5500_on) return -1;
    return picoemu_w5500_dev_push_rx(&wasm_w5500, sock, data, len);
}
int picoemu_w5500_push_status(int sock, int code) {
    extern int picoemu_w5500_dev_push_status(w5500_t *dev, int sock, int code);
    if (w5500_board_enabled())
        return picoemu_w5500_dev_push_status(w5500_board_dev(), sock, code);
    if (!wasm_w5500_on) return -1;
    return picoemu_w5500_dev_push_status(&wasm_w5500, sock, code);
}
/* W6300 proxy RX into live device(s). The pico-w6300 board owns its own
 * instance; when it is on, the proxy targets it (same 8-socket model). */
int picoemu_w6300_push_rx(int sock, const uint8_t *data, int len) {
    extern int picoemu_w6300_dev_push_rx(w6300_t *dev, int sock, const uint8_t *data, int len);
    if (w6300_board_enabled())
        return picoemu_w6300_dev_push_rx(w6300_board_dev(), sock, data, len);
    if (!wasm_w6300_on) return -1;
    return picoemu_w6300_dev_push_rx(&wasm_w6300, sock, data, len);
}
int picoemu_w6300_push_status(int sock, int code) {
    extern int picoemu_w6300_dev_push_status(w6300_t *dev, int sock, int code);
    if (w6300_board_enabled())
        return picoemu_w6300_dev_push_status(w6300_board_dev(), sock, code);
    if (!wasm_w6300_on) return -1;
    return picoemu_w6300_dev_push_status(&wasm_w6300, sock, code);
}

/* Devtools: all 18 tools over MEMFS (tmp bins) + query hooks */
int picoemu_coverage_start(void) { coverage_init(); coverage_enabled = 1; return 1; }
int picoemu_coverage_dump(void) { coverage_dump("/coverage.bin"); coverage_report(); return 1; }
int picoemu_trace_start(void) { trace_init("/trace.bin"); return 1; }
void picoemu_trace_stop(void) { trace_cleanup(); }
int picoemu_hotspots_start(int n) { hotspots_init(); hotspots_enabled = 1; hotspots_top_n = n > 0 ? n : 20; return 1; }
int picoemu_hotspots_report(void) { hotspots_report(); return 1; }
int picoemu_profile_start(void) { profile_init(); profile_enabled = 1; return 1; }
int picoemu_profile_dump(void) { profile_dump("/profile.csv"); profile_report(); return 1; }
int picoemu_callgraph_start(void) { callgraph_init(); callgraph_enabled = 1; return 1; }
int picoemu_callgraph_dump(void) { callgraph_dump("/callgraph.dot"); return 1; }
int picoemu_gpiotrace_start(void) { gpio_trace_init("/gpio.vcd"); return 1; }
void picoemu_gpiotrace_stop(void) { gpio_trace_cleanup(); }
int picoemu_irqlat_start(void) { irq_latency_enabled = 1; return 1; }
int picoemu_irqlat_report(void) { irq_latency_report(); return 1; }
int picoemu_stackcheck_start(void) { stack_check_enabled = 1; return 1; }
int picoemu_stackcheck_report(void) { stack_check_report(); return 1; }
int picoemu_symbols_load(const char *path) { return symbols_load(path); }
int picoemu_watch_add(uint32_t addr, uint32_t len) { return watch_add(addr, len); }
int picoemu_fault_add(const char *spec) { return fault_add(spec); }
int picoemu_script_load(const uint8_t *data, int len) {
    if (!data || len <= 0) return -1;
    FILE *f = fopen("/script.txt", "wb");
    if (!f) return -1;
    fwrite(data, 1, (size_t)len, f);
    fclose(f);
    return script_init("/script.txt");
}
int picoemu_expect_start(const char *path) { expect_init(path); return 1; }
int picoemu_expect_check(void) { return expect_check(); }
int picoemu_heatmap_start(void) { mem_heatmap_init(); mem_heatmap_enabled = 1; return 1; }
int picoemu_heatmap_dump(void) { mem_heatmap_dump("/heatmap.csv"); return 1; }
void picoemu_set_buslog(int uart, int spi, int i2c) {
    log_uart_enabled = uart ? 1 : 0;
    log_spi_enabled = spi ? 1 : 0;
    log_i2c_enabled = i2c ? 1 : 0;
}

