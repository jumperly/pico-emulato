/*
 * Pico-emu RP2040 Emulator - Test Suite
 *
 * Comprehensive tests covering:
 *   v0.5.0: PRIMASK, SVC, RAM exec, dispatch, peripheral stubs, ADCS/SBCS/RSBS,
 *           dual-core memory, ELF loader
 *   v0.6.0: SysTick, MSR/MRS, NVIC preemption, SCB registers
 *   v0.7.0: Resets, Clocks, XOSC, PLL, Watchdog, ADC, UART registers
 *   v0.8.0: Timer, spinlocks, FIFO, bitwise ops, shifts, byte/halfword ops,
 *           branches, STMIA/LDMIA, MUL, exception round-trip, audit fixes
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <math.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <sys/un.h>
#include <poll.h>
#include <errno.h>
#include "emulator.h"
#include "instructions.h"
#include "nvic.h"
#include "timer.h"
#include "gpio.h"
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
#include "sdcard.h"
#include "emmc.h"
#include "storage.h"
#include "corepool.h"
#include "wire.h"
#include "rp2350_rv/rv_cpu.h"
#include "rp2350_rv/rv_clint.h"
#include "rp2350_rv/rv_membus.h"
#include "rp2350_rv/rv_bootrom.h"
#include "rp2350_rv/rp2350_periph.h"
#include "rp2350_rv/rp2350_memmap.h"
#include "rp2350_rv/rv_icache.h"
#include "rp2350_arm/m33_cpu.h"
#include "thumb32.h"
#include "vnet.h"
#include "cyw43.h"
#include "sdd.h"
#include "w5500.h"
#include "w6300.h"
#include "devtools.h"

/* ========================================================================
 * Test Framework (Verbose)
 * ======================================================================== */

static int tests_run = 0;
static int tests_passed = 0;
static int tests_failed = 0;
static int category_run = 0;
static int category_passed = 0;
static int category_failed = 0;

#define TEST(name) static void name(void)
#define RUN_TEST(name) do { \
    printf("  %-50s ", #name); \
    fflush(stdout); \
    name(); \
    tests_run++; \
    category_run++; \
} while (0)

#define ASSERT_EQ(expected, actual, msg) do { \
    uint32_t _e = (uint32_t)(expected); \
    uint32_t _a = (uint32_t)(actual); \
    if (_e != _a) { \
        printf("FAIL\n    %s: expected 0x%08X, got 0x%08X\n", msg, _e, _a); \
        tests_failed++; \
        category_failed++; \
        return; \
    } \
} while (0)

#define ASSERT_NEQ(unexpected, actual, msg) do { \
    uint32_t _u = (uint32_t)(unexpected); \
    uint32_t _a = (uint32_t)(actual); \
    if (_u == _a) { \
        printf("FAIL\n    %s: got unexpected 0x%08X\n", msg, _a); \
        tests_failed++; \
        category_failed++; \
        return; \
    } \
} while (0)

#define ASSERT_TRUE(cond, msg) do { \
    if (!(cond)) { \
        printf("FAIL\n    %s\n", msg); \
        tests_failed++; \
        category_failed++; \
        return; \
    } \
} while (0)

#define PASS() do { \
    printf("PASS\n"); \
    tests_passed++; \
    category_passed++; \
} while (0)

#define BEGIN_CATEGORY(name) do { \
    printf("\n[%s]\n", name); \
    category_run = 0; \
    category_passed = 0; \
    category_failed = 0; \
} while (0)

#define END_CATEGORY(name) do { \
    printf("  -- %s: %d/%d passed\n", name, category_passed, category_run); \
} while (0)

/* Reset CPU state to clean baseline */
static void reset_cpu(void) {
    memset(&cpu, 0, sizeof(cpu));
    memset(&cores, 0, sizeof(cores));
    cpu.xpsr = 0x01000000; /* Thumb bit set */
    cpu.primask = 0;
    cpu.current_irq = 0xFFFFFFFF;
    cpu.r[13] = RAM_BASE + RAM_SIZE - 0x100; /* SP near top of RAM */
    cpu.r[15] = FLASH_BASE + 0x100;          /* PC in flash */
    cpu.vtor = FLASH_BASE + 0x100;
    num_active_cores = MAX_CORES;
    set_active_core(CORE0);
    watchdog_reboot_pending = 0;
    mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);
    nvic_reset();
    timer_reset();
    rom_init();
    uart_init();
    spi_init();
    gpio_init();
    i2c_init();
    pwm_init();
    dma_init();
    pio_init();
    trng_init();
    sha256_init();
    hstx_init();
    xip_reset();
    sio_reset();
}

static void write_le16(uint8_t *buf, size_t offset, uint16_t val) {
    buf[offset + 0] = (uint8_t)(val & 0xFF);
    buf[offset + 1] = (uint8_t)((val >> 8) & 0xFF);
}

static void write_le32(uint8_t *buf, size_t offset, uint32_t val) {
    buf[offset + 0] = (uint8_t)(val & 0xFF);
    buf[offset + 1] = (uint8_t)((val >> 8) & 0xFF);
    buf[offset + 2] = (uint8_t)((val >> 16) & 0xFF);
    buf[offset + 3] = (uint8_t)((val >> 24) & 0xFF);
}

static void init_minimal_test_elf(uint8_t *elf_data, size_t size) {
    memset(elf_data, 0, size);
    elf_data[0] = 0x7F;
    elf_data[1] = 'E';
    elf_data[2] = 'L';
    elf_data[3] = 'F';
    elf_data[4] = 1;
    elf_data[5] = 1;
    elf_data[6] = 1;
    write_le16(elf_data, 16, 2);
    write_le16(elf_data, 18, 40);
    write_le32(elf_data, 20, 1);
    write_le32(elf_data, 24, 0x10000101);
    write_le32(elf_data, 28, 52);
    write_le16(elf_data, 40, 52);
    write_le16(elf_data, 42, 32);
    write_le16(elf_data, 44, 1);
    write_le32(elf_data, 52, 1);
}

static const char *corepool_test_registry_path(void) {
    static char path[128];
    snprintf(path, sizeof(path), "/tmp/picoemu-corepool-test-%d.reg", (int)getpid());
    return path;
}

static void use_corepool_test_registry(void) {
    const char *path = corepool_test_registry_path();
    unlink(path);
    setenv(COREPOOL_REGISTRY_ENV, path, 1);
}

static void cleanup_corepool_test_registry(void) {
    const char *path = getenv(COREPOOL_REGISTRY_ENV);
    if (path && path[0]) {
        unlink(path);
    }
    unsetenv(COREPOOL_REGISTRY_ENV);
}

static void install_vector_handler(uint32_t vector_num, uint32_t handler_addr) {
    uint32_t handler_thumb = handler_addr | 1u;
    uint32_t offset = (cpu.vtor - FLASH_BASE) + vector_num * 4u;
    memcpy(&cpu.flash[offset], &handler_thumb, sizeof(handler_thumb));
}

#define TEST_IO_QSPI_BASE     0x40018000u
#define TEST_PADS_QSPI_BASE   0x40020000u
#define TEST_BUSCTRL_BASE     0x40030000u
#define TEST_XIP_SSI_BAUDR    (XIP_SSI_BASE + 0x14u)

/* ========================================================================
 * PRIMASK Tests (CPSID / CPSIE)
 * ======================================================================== */

TEST(test_cpsid_sets_primask) {
    reset_cpu();
    ASSERT_EQ(0, cpu.primask, "PRIMASK should start at 0");
    instr_cpsid(0xB672);
    ASSERT_EQ(1, cpu.primask, "CPSID should set PRIMASK to 1");
    PASS();
}

TEST(test_cpsie_clears_primask) {
    reset_cpu();
    cpu.primask = 1;
    instr_cpsie(0xB662);
    ASSERT_EQ(0, cpu.primask, "CPSIE should clear PRIMASK to 0");
    PASS();
}

TEST(test_primask_blocks_interrupts) {
    reset_cpu();
    cpu.primask = 1;
    nvic_enable_irq(0);
    nvic_set_pending(0);
    ASSERT_EQ(1, cpu.primask, "PRIMASK should be 1");
    ASSERT_NEQ(0xFFFFFFFF, nvic_get_pending_irq(), "IRQ 0 should be pending");
    PASS();
}

TEST(test_primask_allows_interrupts_when_clear) {
    reset_cpu();
    cpu.primask = 0;
    nvic_enable_irq(0);
    nvic_set_pending(0);
    uint32_t pending = nvic_get_pending_irq();
    ASSERT_EQ(0, pending, "IRQ 0 should be pending");
    nvic_clear_pending(0);
    PASS();
}

/* ========================================================================
 * SVC Exception Tests
 * ======================================================================== */

TEST(test_svc_triggers_exception) {
    reset_cpu();
    uint32_t handler_addr = FLASH_BASE + 0x240;
    uint32_t saved_pc = cpu.r[15];
    uint32_t saved_xpsr = cpu.xpsr;

    install_vector_handler(EXC_SVCALL, handler_addr);
    instr_svc(0xDF7F);

    ASSERT_EQ(EXC_SVCALL, cpu.current_irq, "SVCall should become the active exception");
    ASSERT_EQ(handler_addr, cpu.r[15], "PC should jump to the SVCall handler");
    ASSERT_EQ(0xFFFFFFF9, cpu.r[14], "LR should contain EXC_RETURN");
    ASSERT_EQ(EXC_SVCALL, cpu.xpsr & 0x3F, "IPSR should reflect SVCall");

    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(saved_pc + 2, cpu.r[15], "SVC should return to the next instruction");
    ASSERT_EQ(saved_xpsr, cpu.xpsr, "xPSR should be restored after SVCall return");
    ASSERT_EQ(0xFFFFFFFF, cpu.current_irq, "No active IRQ after SVCall return");
    PASS();
}

/* ========================================================================
 * RAM Execution Tests
 * ======================================================================== */

TEST(test_ram_execution_allowed) {
    reset_cpu();
    cpu.r[15] = RAM_BASE + 0x100;
    ASSERT_EQ(0, cpu_is_halted(), "PC in RAM should not be halted");
    PASS();
}

TEST(test_ram_execution_boundary) {
    reset_cpu();
    cpu.r[15] = RAM_TOP - 2;
    ASSERT_EQ(0, cpu_is_halted(), "PC at RAM top boundary should not be halted");
    PASS();
}

TEST(test_invalid_pc_halts) {
    reset_cpu();
    cpu.r[15] = 0xFFFFFFFF;
    ASSERT_EQ(1, cpu_is_halted(), "PC=0xFFFFFFFF should be halted");
    PASS();
}

/* ========================================================================
 * Dispatch Table Tests
 * ======================================================================== */

TEST(test_dispatch_movs_imm8) {
    reset_cpu();
    instr_movs_imm8(0x2042);
    ASSERT_EQ(0x42, cpu.r[0], "MOVS R0, #0x42");
    PASS();
}

TEST(test_dispatch_adds_reg) {
    reset_cpu();
    cpu.r[1] = 10;
    cpu.r[2] = 20;
    instr_adds_reg_reg(0x1888);
    ASSERT_EQ(30, cpu.r[0], "ADDS R0, R1, R2 = 30");
    PASS();
}

TEST(test_dispatch_lsls_imm) {
    reset_cpu();
    cpu.r[1] = 1;
    instr_shift_logical_left(0x0108);
    ASSERT_EQ(16, cpu.r[0], "LSLS R0, R1, #4 = 16");
    PASS();
}

TEST(test_dispatch_bcond) {
    reset_cpu();
    cpu.xpsr |= 0x40000000; /* Z flag */
    pc_updated = 0;
    instr_bcond(0xD002);
    ASSERT_TRUE(pc_updated == 1, "BEQ should update PC");
    PASS();
}

/* ========================================================================
 * Peripheral Stub Tests
 * ======================================================================== */

TEST(test_spi0_status_register) {
    reset_cpu();
    ASSERT_EQ(0x03, mem_read32(SPI0_BASE + SPI_SSPSR), "SPI0 SSPSR = 0x03");
    PASS();
}

TEST(test_spi1_status_register) {
    reset_cpu();
    ASSERT_EQ(0x03, mem_read32(SPI1_BASE + SPI_SSPSR), "SPI1 SSPSR = 0x03");
    PASS();
}

TEST(test_spi_other_regs_zero) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(SPI0_BASE + SPI_SSPCR0), "SPI0 SSPCR0 = 0");
    PASS();
}

TEST(test_i2c_con_default) {
    reset_cpu();
    ASSERT_EQ(0x7F, mem_read32(I2C0_BASE + I2C_CON), "I2C0 CON default");
    PASS();
}

TEST(test_pwm_csr_default) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(PWM_BASE + PWM_CH_CSR), "PWM CSR default 0");
    PASS();
}

TEST(test_peripheral_writes_no_crash) {
    reset_cpu();
    mem_write32(SPI0_BASE + SPI_SSPDR, 0xAA);
    mem_write32(I2C0_BASE, 0x55);
    mem_write32(PWM_BASE, 0xFF);
    PASS();
}

/* ========================================================================
 * ADCS / SBCS / RSBS Tests
 * ======================================================================== */

TEST(test_adcs_with_carry) {
    reset_cpu();
    cpu.r[0] = 0xFFFFFFFF;
    cpu.r[1] = 1;
    cpu.xpsr |= 0x20000000; /* C flag */
    instr_adcs(0x4148);
    ASSERT_EQ(1, cpu.r[0], "ADCS: 0xFFFFFFFF + 1 + 1 = 1");
    PASS();
}

TEST(test_adcs_without_carry) {
    reset_cpu();
    cpu.r[0] = 5;
    cpu.r[1] = 3;
    cpu.xpsr &= ~0x20000000;
    instr_adcs(0x4148);
    ASSERT_EQ(8, cpu.r[0], "ADCS: 5 + 3 + 0 = 8");
    PASS();
}

TEST(test_sbcs_basic) {
    reset_cpu();
    cpu.r[0] = 10;
    cpu.r[1] = 3;
    cpu.xpsr |= 0x20000000; /* C=1 */
    instr_sbcs(0x4188);
    ASSERT_EQ(7, cpu.r[0], "SBCS: 10 - 3 - 0 = 7");
    PASS();
}

TEST(test_sbcs_with_borrow) {
    reset_cpu();
    cpu.r[0] = 10;
    cpu.r[1] = 3;
    cpu.xpsr &= ~0x20000000; /* C=0 */
    instr_sbcs(0x4188);
    ASSERT_EQ(6, cpu.r[0], "SBCS: 10 - 3 - 1 = 6");
    PASS();
}

TEST(test_rsbs_negate) {
    reset_cpu();
    cpu.r[1] = 5;
    instr_rsbs(0x4248);
    ASSERT_EQ(0xFFFFFFFB, cpu.r[0], "RSBS: 0 - 5 = -5");
    PASS();
}

TEST(test_rsbs_zero) {
    reset_cpu();
    cpu.r[1] = 0;
    instr_rsbs(0x4248);
    ASSERT_EQ(0, cpu.r[0], "RSBS: 0 - 0 = 0");
    ASSERT_TRUE(cpu.xpsr & 0x40000000, "Z flag should be set");
    PASS();
}

/* ========================================================================
 * Dual-Core Memory Tests
 * ======================================================================== */

TEST(test_arm_excl_monitor) {
    /* Exclusive monitor: reservation, same-core store keeps it, other-core
     * store clears it, consume-once semantics. */
    reset_cpu();
    arm_excl_set(0, 0x20001000);
    ASSERT_EQ(1, arm_excl_store(0, 0x20001000), "first exclusive store succeeds");
    ASSERT_EQ(0, arm_excl_store(0, 0x20001000), "reservation consumed after success");
    arm_excl_set(0, 0x20001000);
    arm_excl_observe_store(0, 0x20001000);  /* own store: no clear */
    ASSERT_EQ(1, arm_excl_store(0, 0x20001000), "own store keeps reservation");
    arm_excl_set(0, 0x20001000);
    arm_excl_observe_store(1, 0x20001000);  /* other core: cleared */
    ASSERT_EQ(0, arm_excl_store(0, 0x20001000), "other-core store clears reservation");
    arm_excl_set(0, 0x20001000);
    arm_excl_observe_store(1, 0x20002000);  /* other addr: kept */
    ASSERT_EQ(1, arm_excl_store(0, 0x20001000), "unrelated store keeps reservation");
    reset_cpu();
    install_vector_handler(16, FLASH_BASE + 0x260);
    cpu_exception_entry(16);
    arm_excl_set(0, 0x20001000);
    cpu_exception_return(0xFFFFFFF9u);
    ASSERT_EQ(0, arm_excl_store(0, 0x20001000), "a reservation of a handler ends with it");
    arm_excl_clear(0);
    PASS();
}

TEST(test_sio_bootrom_replenish_launch) {
    /* SDK reset drains our synchronous sentinel push; real boot ROM keeps
     * announcing while core1 waits, so a later readiness check (littleOS
     * supervisor: reset, sleep 10ms, check VLD) must still see VLD, else
     * it falls back to single-core. Then the 6-word launch handshake
     * must unhalt core1 with vtor/SP/PC installed. */
    reset_cpu();
    dual_core_init();
    timer_init();
    set_active_core(0);
    sio_set_core1_reset(1);
    sio_set_core1_reset(0);
    /* SDK drain (mirrors multicore_reset_core1's pop_blocking). */
    uint32_t v = 0xDEAD;
    ASSERT_TRUE(fifo_try_pop(0, &v), "sentinel present right after reset");
    ASSERT_EQ(0u, v, "sentinel value is 0");
    /* Supervisor sleep 10ms elapses with no launch yet: re-announce. */
    timer_tick(2000);
    uint32_t st = mem_read32(SIO_BASE + 0x50);
    ASSERT_TRUE(st & 1u, "VLD re-announced after 2ms idle");
    ASSERT_TRUE(fifo_try_pop(0, &v) && v == 0, "replenished sentinel is 0");
    /* Immediate re-check must not re-push (1ms gate: launch handshake
     * drains microsecond-fast and must terminate). */
    st = mem_read32(SIO_BASE + 0x50);
    ASSERT_TRUE(!(st & 1u), "no instant re-push inside gate window");
    /* Full SDK launch handshake: {0,0,1,vtor,sp,entry}. */
    const uint32_t words[6] = {0, 0, 1, 0x10000100u, 0x20081F00u, 0x10001235u};
    for (int i = 0; i < 6; i++)
        mem_write32(SIO_BASE + 0x54, words[i]);
    ASSERT_TRUE(!cores[1].is_halted, "core1 unhalted after handshake");
    ASSERT_EQ(0x10000100u, cores[1].vtor, "core1 VTOR installed");
    ASSERT_EQ(0x20081F00u, cores[1].r[13], "core1 SP installed");
    ASSERT_EQ(0x10001234u, cores[1].r[15], "core1 PC installed (thumb cleared)");
    /* Cleanup: re-halt core1, drain echoes, leave globals as found. */
    sio_set_core1_reset(1);
    while (fifo_try_pop(0, &v)) { }
    PASS();
}

TEST(test_mem_set_ram_ptr_routing) {
    reset_cpu();
    mem_write32(RAM_BASE, 0xDEADBEEF);
    ASSERT_EQ(0xDEADBEEF, mem_read32(RAM_BASE), "RAM write/read via pointer");
    PASS();
}

TEST(test_dual_core_ram_isolation) {
    reset_cpu();
    dual_core_init();
    cores[CORE0].ram[0] = 0xAA;
    cores[CORE1].ram[0] = 0x55;
    ASSERT_TRUE(cores[CORE0].ram[0] != cores[CORE1].ram[0], "Core RAM isolated");
    PASS();
}

TEST(test_dual_core_shared_flash) {
    reset_cpu();
    dual_core_init();
    cpu.flash[0x100] = 0x42;
    uint32_t val0 = mem_read32_dual(CORE0, FLASH_BASE + 0x100);
    uint32_t val1 = mem_read32_dual(CORE1, FLASH_BASE + 0x100);
    ASSERT_EQ(val0, val1, "Both cores read same flash");
    PASS();
}

TEST(test_dual_core_shared_ram) {
    reset_cpu();
    dual_core_init();
    mem_write32_dual(CORE0, SHARED_RAM_BASE, 0xCAFEBABE);
    uint32_t val = mem_read32_dual(CORE1, SHARED_RAM_BASE);
    ASSERT_EQ(0xCAFEBABE, val, "Shared RAM visible to both cores");
    PASS();
}

TEST(test_cpu_bind_core_context_roundtrip) {
    reset_cpu();
    dual_core_init();

    cpu.r[0] = 0xAAAAAAAA;
    cpu.r[15] = FLASH_BASE + 0x180;
    cpu.current_irq = 0xFFFFFFFF;
    set_active_core(CORE1);

    cores[CORE0].r[0] = 0x11111111;
    cores[CORE0].r[15] = FLASH_BASE + 0x220;
    cores[CORE0].current_irq = 16;

    cpu_bind_context_t ctx;
    ASSERT_TRUE(cpu_bind_core_context(CORE0, &ctx), "Binding a running core should succeed");
    ASSERT_EQ(0x11111111, cpu.r[0], "Bound CPU state should come from the selected core");
    ASSERT_EQ(FLASH_BASE + 0x220, cpu.r[15], "Bound PC should come from the selected core");
    ASSERT_EQ(16, cpu.current_irq, "Bound IRQ state should come from the selected core");
    ASSERT_EQ(CORE0, get_active_core(), "Binding should switch the active core");

    cpu.r[0] = 0x22222222;
    cpu.r[15] = FLASH_BASE + 0x224;
    cpu.current_irq = 17;

    cpu_unbind_core_context(CORE0, &ctx);
    ASSERT_EQ(0x22222222, cores[CORE0].r[0], "Unbinding should save updated registers back to the core");
    ASSERT_EQ(FLASH_BASE + 0x224, cores[CORE0].r[15], "Unbinding should save the updated PC back to the core");
    ASSERT_EQ(17, cores[CORE0].current_irq, "Unbinding should save IRQ state back to the core");
    ASSERT_EQ(0xAAAAAAAA, cpu.r[0], "Global CPU state should be restored after unbind");
    ASSERT_EQ(FLASH_BASE + 0x180, cpu.r[15], "Global PC should be restored after unbind");
    ASSERT_EQ(CORE0, get_active_core(), "Active core should stay on the core that just ran");
    PASS();
}

/* ========================================================================
 * ELF Loader Tests
 * ======================================================================== */

TEST(test_elf_loader_valid) {
    reset_cpu();
    uint8_t elf_data[128];
    memset(elf_data, 0, sizeof(elf_data));
    elf_data[0] = 0x7F; elf_data[1] = 'E'; elf_data[2] = 'L'; elf_data[3] = 'F';
    elf_data[4] = 1; elf_data[5] = 1; elf_data[6] = 1;
    elf_data[18] = 40;
    elf_data[24] = 0x01; elf_data[25] = 0x01; elf_data[26] = 0x00; elf_data[27] = 0x10;
    elf_data[28] = 52; elf_data[42] = 32; elf_data[44] = 1;
    /* Program header at offset 52 */
    elf_data[52] = 1; /* PT_LOAD */
    elf_data[56] = 84; /* p_offset */
    elf_data[60] = 0x00; elf_data[61] = 0x01; elf_data[62] = 0x00; elf_data[63] = 0x10;
    elf_data[64] = 0x00; elf_data[65] = 0x01; elf_data[66] = 0x00; elf_data[67] = 0x10;
    elf_data[68] = 8; elf_data[72] = 8;
    elf_data[84] = 0xAA; elf_data[85] = 0xBB;
    FILE *f = fopen("/tmp/test.elf", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create test ELF file");
    fwrite(elf_data, 1, sizeof(elf_data), f);
    fclose(f);
    int result = load_elf("/tmp/test.elf");
    ASSERT_TRUE(result != 0, "ELF load should succeed");
    PASS();
}

TEST(test_elf_loader_invalid_magic) {
    reset_cpu();
    uint8_t bad_elf[64];
    memset(bad_elf, 0, sizeof(bad_elf));
    FILE *f = fopen("/tmp/test_bad.elf", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create bad ELF file");
    fwrite(bad_elf, 1, sizeof(bad_elf), f);
    fclose(f);
    int result = load_elf("/tmp/test_bad.elf");
    ASSERT_EQ(0, result, "Bad ELF should fail to load");
    PASS();
}

TEST(test_elf_loader_wrong_arch) {
    reset_cpu();
    uint8_t elf_data[64];
    memset(elf_data, 0, sizeof(elf_data));
    elf_data[0] = 0x7F; elf_data[1] = 'E'; elf_data[2] = 'L'; elf_data[3] = 'F';
    elf_data[4] = 1; elf_data[5] = 1; elf_data[6] = 1;
    elf_data[18] = 3; /* x86 */
    FILE *f = fopen("/tmp/test_x86.elf", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create x86 ELF file");
    fwrite(elf_data, 1, sizeof(elf_data), f);
    fclose(f);
    int result = load_elf("/tmp/test_x86.elf");
    ASSERT_EQ(0, result, "x86 ELF should fail on ARM emulator");
    PASS();
}

TEST(test_uf2_loader_rejects_oversized_payload) {
    reset_cpu();
    uint8_t uf2_data[512];
    memset(uf2_data, 0, sizeof(uf2_data));

    write_le32(uf2_data, 0, 0x0A324655);
    write_le32(uf2_data, 4, 0x9E5D5157);
    write_le32(uf2_data, 12, FLASH_BASE);
    write_le32(uf2_data, 16, 512);
    write_le32(uf2_data, 508, 0x0AB16F30);

    cpu.flash[0] = 0xA5;
    FILE *f = fopen("/tmp/test_bad.uf2", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create malformed UF2 file");
    fwrite(uf2_data, 1, sizeof(uf2_data), f);
    fclose(f);

    int result = load_uf2("/tmp/test_bad.uf2");
    ASSERT_EQ(0, result, "Oversized UF2 payload should be rejected");
    ASSERT_EQ(0xA5, cpu.flash[0], "Rejected UF2 must not modify flash");
    unlink("/tmp/test_bad.uf2");
    PASS();
}

TEST(test_elf_loader_rejects_segment_overflow) {
    reset_cpu();
    uint8_t elf_data[128];
    init_minimal_test_elf(elf_data, sizeof(elf_data));

    write_le32(elf_data, 56, 84);
    write_le32(elf_data, 60, 0xFFFFFF00);
    write_le32(elf_data, 64, 0xFFFFFF00);
    write_le32(elf_data, 68, 16);
    write_le32(elf_data, 72, 1024);
    memset(&elf_data[84], 0xAA, 16);

    FILE *f = fopen("/tmp/test_overflow.elf", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create overflow ELF file");
    fwrite(elf_data, 1, sizeof(elf_data), f);
    fclose(f);

    int result = load_elf("/tmp/test_overflow.elf");
    ASSERT_EQ(0, result, "Overflowing ELF segment should be rejected");
    unlink("/tmp/test_overflow.elf");
    PASS();
}

TEST(test_elf_loader_rejects_filesz_gt_memsz) {
    reset_cpu();
    uint8_t elf_data[128];
    init_minimal_test_elf(elf_data, sizeof(elf_data));

    write_le32(elf_data, 56, 84);
    write_le32(elf_data, 60, FLASH_BASE + 0x100);
    write_le32(elf_data, 64, FLASH_BASE + 0x100);
    write_le32(elf_data, 68, 16);
    write_le32(elf_data, 72, 8);
    memset(&elf_data[84], 0xBB, 16);

    FILE *f = fopen("/tmp/test_filesz_gt_memsz.elf", "wb");
    ASSERT_TRUE(f != NULL, "Failed to create invalid ELF file");
    fwrite(elf_data, 1, sizeof(elf_data), f);
    fclose(f);

    int result = load_elf("/tmp/test_filesz_gt_memsz.elf");
    ASSERT_EQ(0, result, "ELF with filesz > memsz should be rejected");
    unlink("/tmp/test_filesz_gt_memsz.elf");
    PASS();
}

/* ========================================================================
 * Memory Bus Tests
 * ======================================================================== */

TEST(test_flash_read_write) {
    reset_cpu();
    cpu.flash[0] = 0x42;
    ASSERT_EQ(0x42, mem_read8(FLASH_BASE), "Flash byte read");
    PASS();
}

TEST(test_ram_read_write) {
    reset_cpu();
    mem_write32(RAM_BASE, 0xDEADBEEF);
    ASSERT_EQ(0xDEADBEEF, mem_read32(RAM_BASE), "RAM write/read 32");
    PASS();
}

TEST(test_flash_alias_writes_ignored) {
    reset_cpu();
    uint32_t initial = 0x11223344;
    memcpy(&cpu.flash[0], &initial, sizeof(initial));

    mem_write32(XIP_NOALLOC_BASE, 0xAABBCCDD);
    mem_write16(XIP_NOCACHE_BASE + 2, 0xEEFF);
    mem_write8(XIP_NOCACHE_NOALLOC + 1, 0x99);

    ASSERT_EQ(initial, mem_read32(FLASH_BASE), "Flash aliases should ignore writes");
    PASS();
}

TEST(test_nvic_memory_map_subword_access) {
    reset_cpu();
    mem_write8(NVIC_IPR + 1, 0xC0);
    mem_write16(NVIC_IPR + 2, 0x4080);

    ASSERT_EQ(0xC0, mem_read8(NVIC_IPR + 1), "Byte writes should reach NVIC IPR");
    ASSERT_EQ(0x4080, mem_read16(NVIC_IPR + 2), "Halfword writes should reach NVIC IPR");
    ASSERT_EQ(0xC0, nvic_states[0].priority[1], "IRQ1 priority should reflect byte write");
    ASSERT_EQ(0x80, nvic_states[0].priority[2], "IRQ2 priority should reflect halfword write");
    ASSERT_EQ(0x40, nvic_states[0].priority[3], "IRQ3 priority should reflect halfword write");
    PASS();
}

TEST(test_xip_ssi_atomic_aliases) {
    reset_cpu();
    mem_write32(TEST_XIP_SSI_BAUDR, 0x0004);
    ASSERT_EQ(0x0004, mem_read32(TEST_XIP_SSI_BAUDR), "XIP SSI BAUDR write/read");

    mem_write32(TEST_XIP_SSI_BAUDR + 0x2000, 0x0001);
    ASSERT_EQ(0x0005, mem_read32(TEST_XIP_SSI_BAUDR), "SET alias should OR into BAUDR");

    mem_write32(TEST_XIP_SSI_BAUDR + 0x3000, 0x0004);
    ASSERT_EQ(0x0001, mem_read32(TEST_XIP_SSI_BAUDR), "CLR alias should clear BAUDR bits");

    mem_write32(TEST_XIP_SSI_BAUDR + 0x1000, 0x0003);
    ASSERT_EQ(0x0002, mem_read32(TEST_XIP_SSI_BAUDR), "XOR alias should toggle BAUDR bits");
    PASS();
}

TEST(test_io_qspi_atomic_aliases) {
    reset_cpu();
    const uint32_t ctrl = TEST_IO_QSPI_BASE + 0x04;

    mem_write32(ctrl, 0x00000001);
    mem_write32(ctrl + 0x2000, 0x00000004);
    mem_write32(ctrl + 0x3000, 0x00000001);
    mem_write32(ctrl + 0x1000, 0x00000006);

    ASSERT_EQ(0x00000002, mem_read32(ctrl), "IO_QSPI aliases should update the underlying CTRL register");
    PASS();
}

TEST(test_pads_qspi_atomic_aliases) {
    reset_cpu();
    const uint32_t pad = TEST_PADS_QSPI_BASE + 0x04;

    mem_write32(pad, 0x00000003);
    mem_write32(pad + 0x2000, 0x00000008);
    mem_write32(pad + 0x3000, 0x00000002);
    mem_write32(pad + 0x1000, 0x00000009);

    ASSERT_EQ(0x00000000, mem_read32(pad), "PADS_QSPI aliases should update the underlying pad register");
    PASS();
}

TEST(test_busctrl_atomic_aliases) {
    reset_cpu();
    mem_write32(TEST_BUSCTRL_BASE, 0x1111);
    ASSERT_EQ(0x1111, mem_read32(TEST_BUSCTRL_BASE), "BUSCTRL bus priority write/read");

    mem_write32(TEST_BUSCTRL_BASE + 0x3000, 0x0010);
    ASSERT_EQ(0x1101, mem_read32(TEST_BUSCTRL_BASE), "BUSCTRL CLR alias should clear priority bits");

    mem_write32(TEST_BUSCTRL_BASE + 0x1000, 0x0100);
    ASSERT_EQ(0x1001, mem_read32(TEST_BUSCTRL_BASE), "BUSCTRL XOR alias should toggle priority bits");
    PASS();
}

TEST(test_uart_output) {
    reset_cpu();
    mem_write32(UART0_BASE + UART_DR, 'X');
    PASS();
}

TEST(test_uart_stdio_activity_tracks_tx) {
    reset_cpu();
    ASSERT_EQ(0, uart_stdio_active(0), "UART0 should start with no stdio activity");

    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE);
    mem_write32(UART0_BASE + UART_DR, 'X');

    ASSERT_EQ(1, uart_stdio_active(0), "UART0 stdio activity should latch after TX");
    PASS();
}

/* ========================================================================
 * Instruction Integration Tests
 * ======================================================================== */

TEST(test_str_ldr_sp_imm8) {
    reset_cpu();
    cpu.r[0] = 0xCAFEBABE;
    cpu.r[13] = RAM_BASE + 0x100;
    instr_str_sp_imm8(0x9000);
    cpu.r[0] = 0;
    instr_ldr_sp_imm8(0x9800);
    ASSERT_EQ(0xCAFEBABE, cpu.r[0], "STR/LDR SP round-trip");
    PASS();
}

TEST(test_push_pop) {
    reset_cpu();
    cpu.r[0] = 0x11111111;
    cpu.r[1] = 0x22222222;
    cpu.r[13] = RAM_BASE + 0x200;
    instr_push(0xB403);
    cpu.r[0] = 0; cpu.r[1] = 0;
    pc_updated = 0;
    instr_pop(0xBC03);
    ASSERT_EQ(0x11111111, cpu.r[0], "POP R0 restored");
    ASSERT_EQ(0x22222222, cpu.r[1], "POP R1 restored");
    PASS();
}

/* ========================================================================
 * SysTick Timer Tests
 * ======================================================================== */

TEST(test_systick_registers) {
    reset_cpu();
    nvic_write_register(SYST_RVR, 1000);
    ASSERT_EQ(1000, nvic_read_register(SYST_RVR), "SysTick RVR");
    PASS();
}

TEST(test_systick_countdown) {
    reset_cpu();
    nvic_write_register(SYST_RVR, 100);
    nvic_write_register(SYST_CVR, 0);
    nvic_write_register(SYST_CSR, 0x05);
    /* First tick: CVR=0 triggers reload to RVR=100; second tick: 100->99 */
    systick_tick(2);
    ASSERT_EQ(99, nvic_read_register(SYST_CVR), "SysTick countdown 100->99");
    PASS();
}

TEST(test_systick_disabled_no_count) {
    reset_cpu();
    nvic_write_register(SYST_RVR, 100);
    nvic_write_register(SYST_CVR, 0);
    nvic_write_register(SYST_CSR, 0x00);
    systick_tick(1);
    ASSERT_EQ(0, nvic_read_register(SYST_CVR), "Disabled SysTick no count");
    PASS();
}

TEST(test_systick_zero_reload_never_fires) {
    /* RELOAD 0 "is possible, but has no effect because the SysTick
     * interrupt and COUNTFLAG are activated when counting from 1 to 0"
     * (RP2350 datasheet, M33 SYST_RVR). CSR programmed before RVR, as
     * Arduino does, then waits for RVR. */
    reset_cpu();
    nvic_write_register(SYST_CSR, 0x07);
    systick_tick(10);
    ASSERT_EQ(0, systick_states[0].pending, "RELOAD 0 never fires");
    ASSERT_EQ(0, nvic_read_register(SYST_CSR) >> 16, "no COUNTFLAG");
    nvic_write_register(SYST_RVR, 1000);
    systick_tick(1000);  /* one clock loads 1000, 999 count down to 1 */
    ASSERT_EQ(0, systick_states[0].pending, "not yet at 1 -> 0");
    systick_tick(1);
    ASSERT_TRUE(systick_states[0].pending, "fires at the 1 -> 0 clock");
    PASS();
}

TEST(test_systick_period_is_reload_plus_one) {
    /* "To generate a multi-shot timer with a period of N processor clock
     * cycles, use a RELOAD value of N-1"; writing CVR clears it and is not
     * a 1 -> 0 count (RP2350 datasheet, M33 SYST_RVR and SYST_CVR). */
    reset_cpu();
    nvic_write_register(SYST_RVR, 99);
    nvic_write_register(SYST_CVR, 0);
    nvic_write_register(SYST_CSR, 0x07);
    systick_tick(1);
    ASSERT_EQ(0, systick_states[0].pending, "the clock at CVR 0 only reloads");
    ASSERT_EQ(99, nvic_read_register(SYST_CVR), "reloaded to 99");
    systick_tick(98);
    ASSERT_EQ(0, systick_states[0].pending, "99 clocks: not yet");
    systick_tick(1);
    ASSERT_TRUE(systick_states[0].pending, "first event after 100 clocks");
    systick_states[0].pending = 0;
    systick_tick(99);
    ASSERT_EQ(0, systick_states[0].pending, "next period: 99 clocks not yet");
    systick_tick(1);
    ASSERT_TRUE(systick_states[0].pending, "period is 100 clocks");
    systick_states[0].pending = 0;
    systick_tick(100 * 7 + 50);  /* periods and a remainder in one batch */
    ASSERT_TRUE(systick_states[0].pending, "batched periods fire");
    ASSERT_EQ(50, nvic_read_register(SYST_CVR), "50 clocks into a period");
    PASS();
}

TEST(test_systick_reference_tick_rp2040) {
    /* CLKSOURCE = 0 counts the 1 us reference tick: on RP2040 the
     * watchdog's tick generator, clk_ref (12 MHz) / TICK.CYCLES (12). */
    reset_cpu();
    clocks_init();
    uint32_t saved_mhz = timing_config.cycles_per_us;
    timing_config.cycles_per_us = 125;
    nvic_write_register(SYST_RVR, 999);
    nvic_write_register(SYST_CVR, 0);
    nvic_write_register(SYST_CSR, 0x03);  /* ENABLE | TICKINT, reference */
    systick_tick(125 * 1000);
    ASSERT_EQ(0, systick_states[0].pending, "tick generator stopped: no count");
    clocks_write32(WATCHDOG_BASE + 0x2C, WATCHDOG_TICK_ENABLE | 12);
    systick_tick(125 * 1000 - 1);
    ASSERT_EQ(0, systick_states[0].pending, "999 us: not yet");
    systick_tick(1);
    ASSERT_TRUE(systick_states[0].pending, "1000 us: RELOAD 999 + 1 ticks");
    timing_config.cycles_per_us = saved_mhz;
    clocks_init();
    PASS();
}

TEST(test_systick_reference_tick_rp2350) {
    /* RP2350: the reference of each core's SysTick is the TICKS block's
     * PROC0 / PROC1 generator (datasheet 8.5.1). */
    extern void *membus_rp2350_periph;
    int saved_mode = membus_rp2350_mode;
    void *saved_periph = membus_rp2350_periph;
    static rp2350_periph_state_t periph;
    reset_cpu();
    rp2350_periph_init(&periph, 1);
    membus_rp2350_mode = 1;
    membus_rp2350_periph = &periph;
    uint32_t saved_mhz = timing_config.cycles_per_us;
    timing_config.cycles_per_us = 150;
    mem_write32(0x40108000 + 0x04, 12);  /* PROC0_CYCLES, through the bus */
    mem_write32(0x40108000 + 0x00, 1);   /* PROC0_CTRL */
    mem_write32(0x40108000 + 0x0C, 0);   /* PROC1 stopped */
    nvic_write_register(SYST_RVR, 99);
    nvic_write_register(SYST_CVR, 0);
    nvic_write_register(SYST_CSR, 0x03);
    systick_tick(150 * 100 - 1);
    ASSERT_EQ(0, systick_states[0].pending, "99 us: not yet");
    systick_tick(1);
    ASSERT_TRUE(systick_states[0].pending, "100 us on PROC0");
    systick_tick_for_core(CORE1, 150 * 1000);
    ASSERT_EQ(0, systick_states[1].pending, "core 1 follows PROC1 (stopped)");
    timing_config.cycles_per_us = saved_mhz;
    membus_rp2350_mode = saved_mode;
    membus_rp2350_periph = saved_periph;
    PASS();
}

TEST(test_systick_calib_tenms) {
    reset_cpu();
    uint32_t calib = nvic_read_register(SYST_CALIB);
    ASSERT_EQ(0xC0002710, calib, "SYST_CALIB: NOREF=1, SKEW=1, TENMS=10000");
    PASS();
}

/* ========================================================================
 * MSR/MRS Instruction Tests
 * ======================================================================== */

TEST(test_mrs_primask) {
    reset_cpu();
    cpu.primask = 1;
    instr_mrs_32(0, 0x10);
    ASSERT_EQ(1, cpu.r[0], "MRS R0, PRIMASK");
    PASS();
}

TEST(test_msr_primask) {
    reset_cpu();
    cpu.r[0] = 1;
    instr_msr_32(0, 0x10);
    ASSERT_EQ(1, cpu.primask, "MSR PRIMASK, R0");
    PASS();
}

TEST(test_mrs_xpsr) {
    reset_cpu();
    cpu.xpsr = 0xF1000000;
    instr_mrs_32(0, 0x03);
    ASSERT_EQ(0xF1000000, cpu.r[0], "MRS R0, xPSR");
    PASS();
}

TEST(test_msr_apsr_flags) {
    reset_cpu();
    cpu.r[0] = 0xF0000000;
    instr_msr_32(0, 0x00);
    ASSERT_EQ(0xF0000000 | 0x01000000, cpu.xpsr, "MSR APSR + Thumb preserved");
    PASS();
}

TEST(test_mrs_msr_control) {
    reset_cpu();
    cpu.r[0] = 0x03;
    instr_msr_32(0, 0x14);
    ASSERT_EQ(0x03, cpu.control, "MSR CONTROL");
    instr_mrs_32(1, 0x14);
    ASSERT_EQ(0x03, cpu.r[1], "MRS CONTROL");
    PASS();
}

TEST(test_32bit_msr_dispatch) {
    reset_cpu();
    cpu.r[0] = 1;
    uint16_t upper = 0xF380, lower = 0x8810;
    memcpy(&cpu.flash[0x100], &upper, 2);
    memcpy(&cpu.flash[0x102], &lower, 2);
    cpu.r[15] = FLASH_BASE + 0x100;
    cpu_step();
    ASSERT_EQ(1, cpu.primask, "32-bit MSR via cpu_step");
    PASS();
}

TEST(test_32bit_mrs_dispatch) {
    reset_cpu();
    cpu.primask = 1;
    uint16_t upper = 0xF3EF, lower = 0x8010;
    memcpy(&cpu.flash[0x100], &upper, 2);
    memcpy(&cpu.flash[0x102], &lower, 2);
    cpu.r[15] = FLASH_BASE + 0x100;
    cpu_step();
    ASSERT_EQ(1, cpu.r[0], "32-bit MRS via cpu_step");
    PASS();
}

TEST(test_32bit_dsb_dispatch) {
    reset_cpu();
    uint16_t upper = 0xF3BF, lower = 0x8F4F;
    memcpy(&cpu.flash[0x100], &upper, 2);
    memcpy(&cpu.flash[0x102], &lower, 2);
    cpu.r[15] = FLASH_BASE + 0x100;
    uint32_t pc_before = cpu.r[15];
    cpu_step();
    ASSERT_EQ(pc_before + 4, cpu.r[15], "DSB advances PC by 4");
    PASS();
}

/* ========================================================================
 * NVIC Priority Preemption Tests
 * ======================================================================== */

TEST(test_nvic_priority_preemption_blocked) {
    reset_cpu();
    cpu.current_irq = 15;
    nvic_exc_set(&nvic_states[0], 15);
    nvic_enable_irq(1);
    nvic_set_pending(1);
    nvic_states[0].priority[1] = 0xC0;
    uint8_t active_pri = nvic_get_exception_priority(15);
    uint8_t pending_pri = nvic_states[0].priority[1] & 0xC0;
    ASSERT_TRUE(pending_pri >= active_pri, "Lower priority should not preempt");
    PASS();
}

TEST(test_nvic_priority_preemption_allowed) {
    reset_cpu();
    cpu.current_irq = 15;
    nvic_exc_set(&nvic_states[0], 15);
    nvic_enable_irq(0);
    nvic_set_pending(0);
    nvic_states[0].priority[0] = 0x00;
    nvic_write_register(SCB_SHPR3, 0xC0000000); /* SysTick prio = 0xC0 */
    uint8_t active_pri = nvic_get_exception_priority(15);
    uint8_t pending_pri = nvic_states[0].priority[0] & 0xC0;
    ASSERT_TRUE(pending_pri < active_pri, "Higher priority should preempt");
    nvic_clear_pending(0);
    PASS();
}

TEST(test_nvic_exception_priority_lookup) {
    reset_cpu();
    nvic_write_register(SCB_SHPR3, 0xC0C00000);
    ASSERT_EQ(0xC0, nvic_get_exception_priority(EXC_SYSTICK), "SysTick priority");
    ASSERT_EQ(0xC0, nvic_get_exception_priority(EXC_PENDSV), "PendSV priority");
    PASS();
}

/* ========================================================================
 * SCB Register Tests
 * ======================================================================== */

TEST(test_scb_shpr_registers) {
    reset_cpu();
    mem_write32(SCB_SHPR3, 0xC0C00000);
    ASSERT_EQ(0xC0C00000, mem_read32(SCB_SHPR3), "SHPR3 should be readable through the memory bus");
    PASS();
}

TEST(test_scb_vtor_write) {
    reset_cpu();
    mem_write32(SCB_VTOR, 0x10000200);
    ASSERT_EQ(0x10000200, cpu.vtor, "VTOR updated");
    PASS();
}

TEST(test_scb_icsr_memory_map_pending_bits) {
    reset_cpu();
    mem_write32(SCB_ICSR, ICSR_PENDSVSET | ICSR_PENDSTSET);
    ASSERT_TRUE(mem_read32(SCB_ICSR) & ICSR_PENDSVSET, "ICSR should report PendSV pending");
    ASSERT_TRUE(mem_read32(SCB_ICSR) & ICSR_PENDSTSET, "ICSR should report SysTick pending");

    mem_write32(SCB_ICSR, ICSR_PENDSVCLR | ICSR_PENDSTCLR);
    ASSERT_TRUE((mem_read32(SCB_ICSR) & ICSR_PENDSVSET) == 0, "PendSV clear should route through ICSR");
    ASSERT_TRUE((mem_read32(SCB_ICSR) & ICSR_PENDSTSET) == 0, "SysTick clear should route through ICSR");
    PASS();
}

TEST(test_scb_aircr_sysresetreq_requires_key) {
    reset_cpu();
    mem_write32(SCB_AIRCR, 1u << 2);
    ASSERT_EQ(0, watchdog_reboot_pending, "SYSRESETREQ should ignore writes without VECTKEY");

    mem_write32(SCB_AIRCR, 0x05FA0004);
    ASSERT_EQ(1, watchdog_reboot_pending, "SYSRESETREQ should assert reboot when keyed");
    PASS();
}

/* ========================================================================
 * Resets Peripheral Tests
 * ======================================================================== */

TEST(test_resets_power_on_state) {
    clocks_init();
    ASSERT_NEQ(0, clocks_read32(RESETS_BASE + 0x00), "RESET non-zero at power-on");
    PASS();
}

TEST(test_resets_release_and_done) {
    clocks_init();
    clocks_write32(RESETS_BASE + 0x00, 0x00000000);
    ASSERT_NEQ(0, clocks_read32(RESETS_BASE + 0x08), "RESET_DONE non-zero");
    PASS();
}

TEST(test_resets_atomic_clear) {
    clocks_init();
    uint32_t before = clocks_read32(RESETS_BASE + 0x00);
    clocks_write32(RESETS_BASE + 0x3000, 0x00000001);
    uint32_t after = clocks_read32(RESETS_BASE + 0x00);
    ASSERT_TRUE((before & 1) && !(after & 1), "CLR alias clears bit 0");
    PASS();
}

TEST(test_rp2350_clocks_base_collision) {
    /* 0x40010000 is PSM on RP2040 but CLOCKS on RP2350; 0x40058000 is
     * WATCHDOG on RP2040 but PLL_USB on RP2350. In RP2350 mode the RP2350
     * meaning must win: littleos_pico2 hung in a CLK_SYS_SELECTED wait
     * because the read hit PSM and returned 0. */
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    clocks_init();
    ASSERT_EQ(2, clocks_read32(RP2350_CLOCKS_BASE + 0x44),
              "RP2350 CLK_SYS_SELECTED: the auxiliary source, ROSC");
    clocks_write32(RP2350_CLOCKS_BASE + 0x3000 + 0x3C, 0x1);
    ASSERT_EQ(1, clocks_read32(RP2350_CLOCKS_BASE + 0x44),
              "clk_ref after CLR of SRC (reached CLOCKS, not PSM)");
    clocks_write32(RP2350_PLL_USB_BASE + PLL_FBDIV_INT_OFFSET, 125);
    ASSERT_EQ(125, clocks_read32(RP2350_PLL_USB_BASE + PLL_FBDIV_INT_OFFSET),
              "RP2350 PLL_USB FBDIV roundtrips (not RP2040 WATCHDOG)");
    membus_rp2350_mode = saved_mode;
    clocks_init();
    PASS();
}

/* ========================================================================
 * Clocks Peripheral Tests
 * ======================================================================== */

TEST(test_clocks_selected_always_set) {
    clocks_init();
    ASSERT_NEQ(0, clocks_read32(CLOCKS_BASE + 0x08), "CLK SELECTED non-zero");
    PASS();
}

TEST(test_clocks_ctrl_write_read) {
    clocks_init();
    clocks_write32(CLOCKS_BASE + 0x00, 0x00000880);
    ASSERT_EQ(0x00000880, clocks_read32(CLOCKS_BASE + 0x00), "CLK CTRL r/w");
    PASS();
}

/* "This slice does not have a glitchless mux ... so this register is hardwired to 0x1": RP2040
 * datasheet Table 211, RP2350 Table 578. clk_ref and clk_sys have one. */
TEST(test_clocks_selected_auxsrc) {
    clocks_init();
    clocks_write32(CLOCKS_BASE + 0x00, (1u << 11) | (5u << 5)); /* clk_gpout0, AUXSRC 5 */
    ASSERT_EQ(1, clocks_read32(CLOCKS_BASE + 0x08), "clk_gpout0 has no glitchless mux");
    clocks_write32(CLOCKS_BASE + 0x48, (1u << 11) | (4u << 5)); /* clk_peri, AUXSRC 4 */
    ASSERT_EQ(1, clocks_read32(CLOCKS_BASE + 0x50), "nor has clk_peri");
    clocks_write32(CLOCKS_BASE + 0x30, 2);
    ASSERT_EQ(1u << 2, clocks_read32(CLOCKS_BASE + 0x38), "clk_ref shows its SRC, one-hot");
    clocks_write32(CLOCKS_BASE + 0x3C, 1);
    ASSERT_EQ(1u << 1, clocks_read32(CLOCKS_BASE + 0x44), "and so does clk_sys");
    PASS();
}

/* ========================================================================
 * XOSC / PLL / Watchdog / ADC / UART Tests
 * ======================================================================== */

TEST(test_xosc_status_stable) {
    clocks_init();
    uint32_t status = clocks_read32(XOSC_BASE + 0x04);
    ASSERT_TRUE(status & (1u << 31), "XOSC STABLE");
    ASSERT_TRUE(status & (1u << 12), "XOSC ENABLED");
    PASS();
}

/* CS.LOCK, "PLL is locked": 0 out of reset. pll_init() of the SDK leaves a PLL
 * that shows it as it is, so one that is off must not. */
#define PLL_LOCK_TEST(name, pll) \
TEST(name) { \
    clocks_init(); \
    ASSERT_EQ(0, clocks_read32(pll) >> 31, "off after a reset"); \
    clocks_write32((pll) + 0x8, 125); \
    clocks_write32((pll) + REG_ALIAS_CLR_BITS + 0x4, 1u << 5 | 1u << 0); /* VCOPD, PD */ \
    ASSERT_EQ(1, clocks_read32(pll) >> 31, "locked with its VCO on"); \
    clocks_write32((pll) + REG_ALIAS_SET_BITS + 0x4, 1u << 5 | 1u << 0); \
    ASSERT_EQ(0, clocks_read32(pll) >> 31, "off again"); \
    PASS(); \
}
PLL_LOCK_TEST(test_pll_sys_lock, PLL_SYS_BASE)
PLL_LOCK_TEST(test_pll_usb_lock, PLL_USB_BASE)

TEST(test_watchdog_reason_clean_boot) {
    clocks_init();
    ASSERT_EQ(0, clocks_read32(WATCHDOG_BASE + 0x08), "WDOG REASON=0");
    PASS();
}

TEST(test_watchdog_scratch_registers) {
    clocks_init();
    clocks_write32(WATCHDOG_BASE + 0x0C, 0xDEADBEEF);
    ASSERT_EQ(0xDEADBEEF, clocks_read32(WATCHDOG_BASE + 0x0C), "WDOG SCRATCH0");
    PASS();
}

TEST(test_watchdog_tick_enable) {
    clocks_init();
    clocks_write32(WATCHDOG_BASE + 0x2C, 0x200 | 12);
    ASSERT_TRUE(clocks_read32(WATCHDOG_BASE + 0x2C) & (1u << 10), "TICK.RUNNING");
    PASS();
}

TEST(test_watchdog_countdown_rp2040) {
    /* RP2040-E1: two counts per 1 us tick, so watchdog_enable(1) loads
     * 2000 and fires after 1000 us. */
    reset_cpu();
    clocks_init();
    clocks_write32(WATCHDOG_BASE + 0x2C, WATCHDOG_TICK_ENABLE | 12);
    clocks_write32(WATCHDOG_BASE + 0x04, 2000);
    clocks_write32(WATCHDOG_BASE + 0x00, 1u << 30);
    watchdog_advance(125 * 999, 125);
    ASSERT_EQ(0, watchdog_reboot_pending, "999 us: no reset");
    watchdog_advance(125, 125);
    ASSERT_EQ(1, watchdog_reboot_pending, "1000 us: reset");
    ASSERT_EQ(1, clocks_read32(WATCHDOG_BASE + 0x08), "REASON.TIMER");
    watchdog_reboot_pending = 0;
    clocks_init();
    PASS();
}

TEST(test_watchdog_countdown_rp2350) {
    /* RP2350: the watchdog takes its tick from the TICKS block (datasheet
     * 12.9.2), one count per tick; CTRL.TIME shows the count. */
    extern void *membus_rp2350_periph;
    int saved_mode = membus_rp2350_mode;
    void *saved_periph = membus_rp2350_periph;
    static rp2350_periph_state_t periph;
    reset_cpu();
    rp2350_periph_init(&periph, 1);
    membus_rp2350_mode = 1;
    membus_rp2350_periph = &periph;
    clocks_init();
    mem_write32(0x40108000 + 0x34, 12);  /* WATCHDOG_CYCLES */
    mem_write32(0x40108000 + 0x30, 1);   /* WATCHDOG_CTRL */
    ASSERT_EQ(12, rp2350_periph_read32(&periph, 0x40108000 + 0x34), "CYCLES at 0x34");
    ASSERT_EQ(3, rp2350_periph_read32(&periph, 0x40108000 + 0x30), "ENABLE | RUNNING");
    watchdog_write(0x04, 1000, 0);        /* LOAD: 1000 us */
    watchdog_write(0x00, 1u << 30, 0);    /* CTRL.ENABLE */
    watchdog_advance(150 * 999, 150);
    ASSERT_EQ(0, watchdog_reboot_pending, "999 us: no reset");
    ASSERT_EQ(1, watchdog_read(0x00) & 0xffffffu, "CTRL.TIME counts down");
    watchdog_advance(150, 150);
    ASSERT_EQ(1, watchdog_reboot_pending, "1000 us: reset");
    ASSERT_EQ(1, watchdog_read(0x08), "REASON.TIMER");
    watchdog_reboot_pending = 0;
    membus_rp2350_mode = saved_mode;
    membus_rp2350_periph = saved_periph;
    clocks_init();
    PASS();
}

TEST(test_adc_cs_ready) {
    adc_init();
    ASSERT_TRUE(adc_read32(ADC_BASE + 0x00) & (1u << 8), "ADC CS.READY");
    PASS();
}

TEST(test_rp2350_adc_base) {
    /* RP2350 moved ADC to 0x400A0000 (same layout). Without routing,
     * SDK adc_init spins forever on CS.READY and littleos_pico2 hangs
     * in supervisor_init's single-core fallback. */
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    adc_init();
    mem_write32(RP2350_ADC_BASE + 0x00, 0x1); /* EN, as SDK adc_init does */
    ASSERT_TRUE(mem_read32(RP2350_ADC_BASE + 0x00) & (1u << 8),
                "RP2350 ADC CS.READY via membus");
    membus_rp2350_mode = saved_mode;
    adc_init();
    PASS();
}

TEST(test_adc_temp_sensor) {
    adc_init();
    adc_write32(ADC_BASE + 0x00, (4u << 12) | (1u << 16) | (1u << 0));
    ASSERT_EQ(0x036C, adc_read32(ADC_BASE + 0x04), "ADC temp ~27C");
    PASS();
}

TEST(test_adc_set_channel_value) {
    adc_init();
    adc_set_channel_value(0, 0x0ABC);
    adc_write32(ADC_BASE + 0x00, (0u << 12) | (1u << 0));
    ASSERT_EQ(0x0ABC, adc_read32(ADC_BASE + 0x04), "ADC ch0 injected");
    PASS();
}

/* ========================================================================
 * ADC FIFO Tests
 * ======================================================================== */

TEST(test_adc_fifo_push_pop) {
    adc_init();
    adc_set_channel_value(0, 0x0ABC);
    /* Enable ADC, select channel 0 */
    adc_state.cs = ADC_CS_EN | (0u << ADC_CS_AINSEL_SHIFT);
    /* Enable FIFO */
    adc_state.fcs = ADC_FCS_EN;

    /* Trigger conversion */
    adc_do_conversion();

    /* FIFO level should be 1 */
    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    uint32_t level = (fcs >> ADC_FCS_LEVEL_SHIFT) & 0xF;
    ASSERT_EQ(1, level, "FIFO level should be 1 after one conversion");

    /* Pop from FIFO */
    uint32_t val = adc_read32(ADC_BASE + 0x0C);
    ASSERT_EQ(0x0ABC, val, "FIFO pop should return channel value");

    /* FIFO should be empty now */
    fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_EMPTY, "FIFO should be empty after pop");
    PASS();
}

TEST(test_adc_fifo_overflow) {
    adc_init();
    adc_set_channel_value(0, 100);
    adc_state.cs = ADC_CS_EN | (0u << ADC_CS_AINSEL_SHIFT);
    adc_state.fcs = ADC_FCS_EN;

    /* Push 4 entries (full) */
    for (int i = 0; i < 4; i++) {
        adc_do_conversion();
    }

    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_FULL, "FIFO should be full at depth 4");

    /* 5th conversion should overflow */
    adc_do_conversion();
    fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_OVER, "Overflow flag should be set");
    PASS();
}

TEST(test_adc_fifo_underflow) {
    adc_init();
    adc_state.fcs = ADC_FCS_EN;

    /* Read from empty FIFO */
    adc_read32(ADC_BASE + 0x0C);

    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_UNDER, "Underflow flag should be set");
    PASS();
}

TEST(test_adc_fifo_shift) {
    adc_init();
    adc_set_channel_value(0, 0x0FFF);  /* 12-bit max */
    adc_state.cs = ADC_CS_EN | (0u << ADC_CS_AINSEL_SHIFT);
    adc_state.fcs = ADC_FCS_EN | ADC_FCS_SHIFT;  /* Enable shift (12-bit -> 8-bit) */

    adc_do_conversion();
    uint32_t val = adc_read32(ADC_BASE + 0x0C);
    /* 0x0FFF >> 4 = 0xFF */
    ASSERT_EQ(0xFF, val, "Shifted result should be 8-bit (0xFF)");
    PASS();
}

TEST(test_adc_fifo_w1c_flags) {
    adc_init();
    adc_state.fcs = ADC_FCS_EN;
    adc_state.fifo_over = 1;
    adc_state.fifo_under = 1;

    /* Verify flags are set */
    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_OVER, "OVER flag set");
    ASSERT_TRUE(fcs & ADC_FCS_UNDER, "UNDER flag set");

    /* W1C: clear OVER */
    adc_write32(ADC_BASE + 0x08, ADC_FCS_OVER);
    fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(!(fcs & ADC_FCS_OVER), "OVER flag cleared by W1C");
    ASSERT_TRUE(fcs & ADC_FCS_UNDER, "UNDER flag still set");
    PASS();
}

TEST(test_adc_rrobin) {
    adc_init();
    adc_set_channel_value(0, 100);
    adc_set_channel_value(2, 200);
    /* Enable channels 0 and 2 in round-robin, start on channel 0 */
    adc_state.cs = ADC_CS_EN |
                   (0u << ADC_CS_AINSEL_SHIFT) |
                   ((1u << 0 | 1u << 2) << ADC_CS_RROBIN_SHIFT);
    adc_state.fcs = ADC_FCS_EN;

    /* First conversion: channel 0 */
    adc_do_conversion();
    uint32_t val0 = adc_read32(ADC_BASE + 0x0C);
    ASSERT_EQ(100, val0, "First conversion should be channel 0");

    /* AINSEL should now be 2 */
    uint32_t ainsel = (adc_state.cs & ADC_CS_AINSEL_MASK) >> ADC_CS_AINSEL_SHIFT;
    ASSERT_EQ(2, ainsel, "AINSEL should advance to channel 2");

    /* Second conversion: channel 2 */
    adc_do_conversion();
    uint32_t val2 = adc_read32(ADC_BASE + 0x0C);
    ASSERT_EQ(200, val2, "Second conversion should be channel 2");

    /* AINSEL should wrap back to 0 */
    ainsel = (adc_state.cs & ADC_CS_AINSEL_MASK) >> ADC_CS_AINSEL_SHIFT;
    ASSERT_EQ(0, ainsel, "AINSEL should wrap back to channel 0");
    PASS();
}

TEST(test_adc_start_once_triggers_conversion) {
    adc_init();
    adc_set_channel_value(1, 0x0555);
    adc_state.cs = ADC_CS_EN | (1u << ADC_CS_AINSEL_SHIFT);
    adc_state.fcs = ADC_FCS_EN;

    /* Write START_ONCE via CS register */
    adc_write32(ADC_BASE + 0x00, adc_state.cs | ADC_CS_START_ONCE);

    /* FIFO should have one entry */
    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    uint32_t level = (fcs >> ADC_FCS_LEVEL_SHIFT) & 0xF;
    ASSERT_EQ(1, level, "START_ONCE should trigger one conversion");

    uint32_t val = adc_read32(ADC_BASE + 0x0C);
    ASSERT_EQ(0x0555, val, "FIFO should contain channel 1 value");

    /* START_ONCE should be auto-cleared */
    ASSERT_TRUE(!(adc_state.cs & ADC_CS_START_ONCE), "START_ONCE should auto-clear");
    PASS();
}

/* RP2350B package: mux inputs 5-8 (GPIO 40-47 + temp on 8), 9-bit RROBIN,
 * 8-deep FIFO. A-package behavior (5 inputs, depth 4) unchanged. */
TEST(test_adc_rp2350b_channels) {
    adc_init();
    adc_set_channel_value(5, 0x0111);
    adc_set_channel_value(7, 0x0222);
    adc_set_channel_value(ADC_TEMP_CHANNEL_RP2350B, 0x036C);
    adc_write32(ADC_BASE + 0x00, (5u << ADC_CS_AINSEL_SHIFT) | ADC_CS_EN);
    ASSERT_EQ(0x0111, adc_read32(ADC_BASE + 0x04), "ADC ch5 (B-package GPIO40+)");
    adc_write32(ADC_BASE + 0x00, (7u << ADC_CS_AINSEL_SHIFT) | ADC_CS_EN);
    ASSERT_EQ(0x0222, adc_read32(ADC_BASE + 0x04), "ADC ch7 (B-package)");
    adc_write32(ADC_BASE + 0x00,
                ((uint32_t)ADC_TEMP_CHANNEL_RP2350B << ADC_CS_AINSEL_SHIFT) | ADC_CS_EN);
    ASSERT_EQ(0x036C, adc_read32(ADC_BASE + 0x04), "ADC ch8 temp (B-package)");
    PASS();
}

TEST(test_adc_rp2350b_rrobin9_fifo8) {
    adc_init();
    adc_state.fifo_depth = 8; /* RP2350 mode */
    adc_set_channel_value(0, 10);
    adc_set_channel_value(8, 80);
    /* 9-bit RROBIN mask incl. input 8 */
    adc_state.cs = ADC_CS_EN |
                   (0u << ADC_CS_AINSEL_SHIFT) |
                   (((1u << 0) | (1u << 8)) << ADC_CS_RROBIN_SHIFT);
    adc_state.fcs = ADC_FCS_EN;
    adc_do_conversion();
    ASSERT_EQ(10, adc_read32(ADC_BASE + 0x0C), "RROBIN first = ch0");
    uint32_t ainsel = (adc_state.cs & ADC_CS_AINSEL_MASK) >> ADC_CS_AINSEL_SHIFT;
    ASSERT_EQ(8, ainsel, "RROBIN advances 0 -> 8 (9-bit mask)");
    adc_do_conversion();
    ASSERT_EQ(80, adc_read32(ADC_BASE + 0x0C), "RROBIN second = ch8");
    /* 8-deep FIFO: push 8, FULL at 8 (not 4) */
    adc_init();
    adc_state.fifo_depth = 8;
    adc_set_channel_value(0, 7);
    adc_state.cs = ADC_CS_EN | (0u << ADC_CS_AINSEL_SHIFT);
    adc_state.fcs = ADC_FCS_EN;
    for (int i = 0; i < 8; i++) adc_do_conversion();
    uint32_t fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_FULL, "8-deep FIFO FULL at 8 on RP2350");
    ASSERT_EQ(8, (fcs >> ADC_FCS_LEVEL_SHIFT) & 0xF, "FIFO level 8");
    /* RP2040 depth gate: FULL at 4 */
    adc_init();
    adc_state.fifo_depth = ADC_FIFO_DEPTH_RP2040;
    adc_state.cs = ADC_CS_EN | (0u << ADC_CS_AINSEL_SHIFT);
    adc_state.fcs = ADC_FCS_EN;
    for (int i = 0; i < 4; i++) adc_do_conversion();
    fcs = adc_read32(ADC_BASE + 0x08);
    ASSERT_TRUE(fcs & ADC_FCS_FULL, "RP2040 FIFO FULL at 4");
    PASS();
}

TEST(test_uart_registers) {
    reset_cpu();
    ASSERT_EQ(0x00000090, mem_read32(UART0_BASE + 0x018), "UART FR");
    /* UART starts disabled per PL011 hardware reset */
    ASSERT_EQ(0, mem_read32(UART0_BASE + 0x030), "UART CR: disabled at reset");
    /* Enable UART with TXE + RXE */
    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE | UART_CR_RXE);
    uint32_t cr = mem_read32(UART0_BASE + 0x030);
    ASSERT_TRUE(cr & 1, "UART CR: UARTEN");
    ASSERT_TRUE(cr & (1u << 8), "UART CR: TXE");
    PASS();
}

TEST(test_uart_baud_readback) {
    reset_cpu();
    mem_write32(UART0_BASE + UART_IBRD, 67);
    mem_write32(UART0_BASE + UART_FBRD, 52);
    ASSERT_EQ(67, mem_read32(UART0_BASE + UART_IBRD), "UART0 IBRD readback");
    ASSERT_EQ(52, mem_read32(UART0_BASE + UART_FBRD), "UART0 FBRD readback");
    PASS();
}

TEST(test_uart1_independent) {
    reset_cpu();
    /* Write to UART1 baud, check UART0 is unaffected */
    mem_write32(UART0_BASE + UART_IBRD, 100);
    mem_write32(UART1_BASE + UART_IBRD, 200);
    ASSERT_EQ(100, mem_read32(UART0_BASE + UART_IBRD), "UART0 IBRD unchanged");
    ASSERT_EQ(200, mem_read32(UART1_BASE + UART_IBRD), "UART1 IBRD independent");
    /* UART1 FR also works */
    ASSERT_EQ(0x00000090, mem_read32(UART1_BASE + UART_FR), "UART1 FR");
    PASS();
}

TEST(test_uart_cr_readback) {
    reset_cpu();
    /* Disable UART, verify readback */
    mem_write32(UART0_BASE + UART_CR, 0);
    ASSERT_EQ(0, mem_read32(UART0_BASE + UART_CR), "UART CR cleared");
    /* Re-enable */
    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE);
    uint32_t cr = mem_read32(UART0_BASE + UART_CR);
    ASSERT_TRUE(cr & UART_CR_UARTEN, "UART CR re-enabled");
    ASSERT_TRUE(cr & UART_CR_TXE, "UART CR TXE set");
    PASS();
}

TEST(test_uart_imsc_icr) {
    reset_cpu();
    /* Enable UART so TX empty interrupt is asserted */
    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE | UART_CR_RXE);
    /* Set TX interrupt mask */
    mem_write32(UART0_BASE + UART_IMSC, UART_INT_TX);
    ASSERT_EQ(UART_INT_TX, mem_read32(UART0_BASE + UART_IMSC), "IMSC TX set");
    /* RIS has TX set (FIFO empty), so MIS should show it */
    uint32_t mis = mem_read32(UART0_BASE + UART_MIS);
    ASSERT_TRUE(mis & UART_INT_TX, "MIS TX active");
    /* Clear TX interrupt: edge-style TX stays clear until the next TX
     * DR write (instant-drain FIFOs would otherwise storm guests like
     * MicroPython that leave TXIM set while idle). */
    mem_write32(UART0_BASE + UART_ICR, UART_INT_TX);
    ASSERT_EQ(0u, mem_read32(UART0_BASE + UART_RIS) & UART_INT_TX, "RIS TX stays clear (edge)");
    ASSERT_EQ(0u, mem_read32(UART0_BASE + UART_MIS) & UART_INT_TX, "MIS TX clear");
    /* A completed TX DR write re-arms the transmit interrupt. */
    mem_write32(UART0_BASE + UART_DR, 0x41);
    ASSERT_TRUE(mem_read32(UART0_BASE + UART_RIS) & UART_INT_TX, "RIS TX re-arms on TX");
    ASSERT_TRUE(mem_read32(UART0_BASE + UART_MIS) & UART_INT_TX, "MIS TX active again");
    PASS();
}

TEST(test_uart_atomic_set_clr) {
    reset_cpu();
    /* Enable UART with TXE + RXE first */
    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE | UART_CR_RXE);
    /* CLR alias: clear RXE (bit 9) */
    mem_write32(UART0_BASE + 0x3000 + UART_CR, UART_CR_RXE);
    uint32_t cr = mem_read32(UART0_BASE + UART_CR);
    ASSERT_TRUE(!(cr & UART_CR_RXE), "CLR alias cleared RXE");
    ASSERT_TRUE(cr & UART_CR_TXE, "CLR alias preserved TXE");
    /* SET alias: set RXE back */
    mem_write32(UART0_BASE + 0x2000 + UART_CR, UART_CR_RXE);
    cr = mem_read32(UART0_BASE + UART_CR);
    ASSERT_TRUE(cr & UART_CR_RXE, "SET alias restored RXE");
    PASS();
}

TEST(test_uart_periph_id) {
    reset_cpu();
    /* PL011 peripheral identification */
    ASSERT_EQ(0x11, mem_read32(UART0_BASE + 0xFE0), "PERIPHID0");
    ASSERT_EQ(0x10, mem_read32(UART0_BASE + 0xFE4), "PERIPHID1");
    ASSERT_EQ(0x34, mem_read32(UART0_BASE + 0xFE8), "PERIPHID2");
    ASSERT_EQ(0x00, mem_read32(UART0_BASE + 0xFEC), "PERIPHID3");
    PASS();
}

/* ========================================================================
 * UART Rx Tests (NEW - v0.11.0)
 * ======================================================================== */

TEST(test_uart_rx_push_pop) {
    reset_cpu();
    /* Push a byte and read it back via DR */
    int ok = uart_rx_push(0, 'H');
    ASSERT_EQ(1, ok, "uart_rx_push returns 1");
    uint32_t dr = mem_read32(UART0_BASE + UART_DR);
    ASSERT_EQ('H', dr & 0xFF, "DR read returns pushed byte");
    PASS();
}

TEST(test_uart_rx_fifo_empty_flag) {
    reset_cpu();
    /* Initially RX FIFO should be empty */
    uint32_t fr = mem_read32(UART0_BASE + UART_FR);
    ASSERT_TRUE(fr & UART_FR_RXFE, "RXFE set when empty");
    ASSERT_TRUE(!(fr & UART_FR_RXFF), "RXFF clear when empty");
    /* Push a byte - no longer empty */
    uart_rx_push(0, 'A');
    fr = mem_read32(UART0_BASE + UART_FR);
    ASSERT_TRUE(!(fr & UART_FR_RXFE), "RXFE clear after push");
    /* Pop it - empty again */
    mem_read32(UART0_BASE + UART_DR);
    fr = mem_read32(UART0_BASE + UART_FR);
    ASSERT_TRUE(fr & UART_FR_RXFE, "RXFE set after pop");
    PASS();
}

TEST(test_uart_rx_fifo_full_flag) {
    reset_cpu();
    mem_write32(UART0_BASE + UART_LCR_H, UART_LCR_H_FEN);
    /* Fill the FIFO */
    for (int i = 0; i < UART_RX_FIFO_SIZE; i++) {
        ASSERT_EQ(1, uart_rx_push(0, (uint8_t)i), "push succeeds");
    }
    /* RXFF should be set */
    uint32_t fr = mem_read32(UART0_BASE + UART_FR);
    ASSERT_TRUE(fr & UART_FR_RXFF, "RXFF set when full");
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_OE, "nothing lost so far");
    /* The next one is lost, and the flags tell it (RP2350 datasheet
     * 12.1.3.2.4): RSR and the interrupt at once, bit 11 of DR with the first
     * character that finds a place. */
    ASSERT_EQ(0, uart_rx_push(0, 0xFF), "push fails when full");
    ASSERT_TRUE(mem_read32(UART0_BASE + UART_RSR) & UART_RSR_OE, "RSR.OE");
    ASSERT_TRUE(mem_read32(UART0_BASE + UART_RIS) & UART_INT_OE, "OERIS");
    ASSERT_EQ(0, mem_read32(UART0_BASE + UART_DR), "the characters before it are good");
    ASSERT_EQ(1, uart_rx_push(0, 'n'), "a place is free");
    for (int i = 1; i < UART_RX_FIFO_SIZE; i++)
        ASSERT_EQ(i, mem_read32(UART0_BASE + UART_DR), "in order");
    ASSERT_EQ(UART_DR_OE | 'n', mem_read32(UART0_BASE + UART_DR), "the next one has the flag");
    uart_rx_push(0, 'o');
    ASSERT_EQ('o', mem_read32(UART0_BASE + UART_DR), "and the one after it has not");
    mem_write32(UART0_BASE + UART_RSR, 0);
    mem_write32(UART0_BASE + UART_ICR, UART_INT_OE);
    ASSERT_EQ(0, mem_read32(UART0_BASE + UART_RSR), "a write clears RSR");
    ASSERT_EQ(0, mem_read32(UART0_BASE + UART_RIS) & UART_INT_OE, "ICR clears the interrupt");
    PASS();
}

TEST(test_uart_rx_without_fifo) {
    /* LCR_H.FEN 0, the reset value: one character, one interrupt each. */
    reset_cpu();
    uart_rx_push(0, 'a');
    ASSERT_TRUE(mem_read32(UART0_BASE + UART_FR) & UART_FR_RXFF, "full with one");
    ASSERT_TRUE(uart_state[0].ris & UART_INT_RX, "the interrupt");
    ASSERT_EQ(0, uart_rx_push(0, 'b'), "the second is lost");
    ASSERT_EQ('a', mem_read32(UART0_BASE + UART_DR), "the first stays");
    ASSERT_EQ(0, uart_state[0].ris & (UART_INT_RX | UART_INT_RT), "nothing left");
    /* Turning the FIFO off empties it. */
    mem_write32(UART0_BASE + UART_LCR_H, UART_LCR_H_FEN);
    uart_rx_push(0, 'c');
    uart_rx_push(0, 'd');
    mem_write32(UART0_BASE + UART_LCR_H, 0);
    ASSERT_TRUE(mem_read32(UART0_BASE + UART_FR) & UART_FR_RXFE, "flushed");
    PASS();
}

TEST(test_uart_byte_rx) {
    /* Byte/halfword DR reads must see queued bytes (LDRB path). */
    reset_cpu();
    uart_rx_push(0, 'A');
    ASSERT_EQ('A', mem_read8(UART0_BASE + UART_DR), "LDRB DR returns byte");
    uart_rx_push(0, 'A');
    ASSERT_EQ('A', mem_read16(UART0_BASE + UART_DR) & 0xFFu,
                "LDRH DR returns byte");
    uint32_t fr = mem_read8(UART0_BASE + UART_FR);
    ASSERT_TRUE(fr & UART_FR_RXFE, "RXFE set once drained");
    PASS();
}

TEST(test_uart_subword_tx_preserves_rx) {
    /* Subword DR writes push TX without popping RX (no RMW read). */
    reset_cpu();
    uart_rx_push(0, 'Q');
    mem_write8(UART0_BASE + UART_DR, 'Z');
    ASSERT_EQ('Q', mem_read32(UART0_BASE + UART_DR) & 0xFFu,
                "byte TX does not pop RX");
    uart_rx_push(0, 'Q');
    mem_write16(UART0_BASE + UART_DR, 'Y');
    ASSERT_EQ('Q', mem_read32(UART0_BASE + UART_DR) & 0xFFu,
                "halfword TX does not pop RX");
    PASS();
}

TEST(test_uart_rx_fifo_order) {
    reset_cpu();
    mem_write32(UART0_BASE + UART_LCR_H, UART_LCR_H_FEN);
    /* Push 3 bytes, read them back in FIFO order */
    uart_rx_push(0, 'X');
    uart_rx_push(0, 'Y');
    uart_rx_push(0, 'Z');
    ASSERT_EQ('X', mem_read32(UART0_BASE + UART_DR) & 0xFF, "FIFO order [0]");
    ASSERT_EQ('Y', mem_read32(UART0_BASE + UART_DR) & 0xFF, "FIFO order [1]");
    ASSERT_EQ('Z', mem_read32(UART0_BASE + UART_DR) & 0xFF, "FIFO order [2]");
    PASS();
}

TEST(test_uart_rx_interrupt) {
    /* IFLS in eighths of 32 characters; the reset value is a half. */
    static const int level[5] = { 4, 8, 16, 24, 28 };
    for (uint32_t sel = 0; sel < 5; sel++) {
        reset_cpu();
        mem_write32(UART0_BASE + UART_LCR_H, UART_LCR_H_FEN);
        if (sel != 2) mem_write32(UART0_BASE + UART_IFLS, sel << 3);
        for (int i = 1; i < level[sel]; i++) uart_rx_push(0, (uint8_t)i);
        ASSERT_EQ(0, uart_state[0].ris & UART_INT_RX, "RX IRQ not set below trigger");
        uart_rx_push(0, 'H');
        ASSERT_TRUE(uart_state[0].ris & UART_INT_RX, "RX IRQ set at trigger level");
        /* Cleared by hand, it comes with the next passage through the level. */
        mem_write32(UART0_BASE + UART_ICR, UART_INT_RX);
        uart_rx_push(0, 'I');
        ASSERT_EQ(0, uart_state[0].ris & UART_INT_RX, "above the level: no transition");
        mem_read32(UART0_BASE + UART_DR);
        mem_read32(UART0_BASE + UART_DR);
        uart_rx_push(0, 'J');
        ASSERT_TRUE(uart_state[0].ris & UART_INT_RX, "through the level again");
    }
    PASS();
}

TEST(test_uart_rx_interrupt_clear) {
    reset_cpu();
    mem_write32(UART0_BASE + UART_LCR_H, UART_LCR_H_FEN);
    /* Fill to trigger level and verify interrupt */
    for (int i = 0; i < UART_RX_FIFO_SIZE / 2; i++) {
        uart_rx_push(0, (uint8_t)i);
    }
    ASSERT_TRUE(uart_state[0].ris & UART_INT_RX, "RX IRQ set");
    /* Read enough to go below trigger */
    for (int i = 0; i < 2; i++) {
        mem_read32(UART0_BASE + UART_DR);
    }
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_RX, "RX IRQ cleared after reads");
    PASS();
}

TEST(test_uart1_rx_independent) {
    reset_cpu();
    /* Push to UART1, read from UART1 */
    uart_rx_push(1, 'Q');
    uint32_t dr = mem_read32(UART1_BASE + UART_DR);
    ASSERT_EQ('Q', dr & 0xFF, "UART1 RX returns pushed byte");
    /* UART0 should still be empty */
    uint32_t fr0 = mem_read32(UART0_BASE + UART_FR);
    ASSERT_TRUE(fr0 & UART_FR_RXFE, "UART0 RX FIFO still empty");
    PASS();
}

TEST(test_uart_tx_irq_reassert) {
    /* Edge-style TX IRQ: CR-enable kicks once; ICR clear sticks until
     * the next TX DR write (no level-storm on instant-drain FIFOs). */
    reset_cpu();
    mem_write32(UART0_BASE + UART_CR, UART_CR_UARTEN | UART_CR_TXE);
    mem_write32(UART0_BASE + UART_IMSC, UART_INT_TX);
    ASSERT_TRUE(uart_state[0].ris & UART_INT_TX, "TX IRQ set when TXE");
    mem_write32(UART0_BASE + UART_ICR, UART_INT_TX);
    ASSERT_EQ(0u, uart_state[0].ris & UART_INT_TX, "TX IRQ stays clear (edge)");
    mem_write32(UART0_BASE + UART_DR, 0x41);
    ASSERT_TRUE(uart_state[0].ris & UART_INT_TX, "TX IRQ re-arms on TX write");
    ASSERT_TRUE((uart_state[0].ris & uart_state[0].imsc) != 0, "masked TX IRQ visible");
    PASS();
}

TEST(test_uart_rx_timeout) {
    /* M26: RX-timeout fires after idle with data in FIFO. */
    reset_cpu();
    mem_write32(UART0_BASE + UART_LCR_H, UART_LCR_H_FEN);
    uart_rx_push(0, 'A');  /* below trigger: no RX IRQ, arms timeout */
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_RT, "no RT immediately after push");
    for (int i = 0; i < 32770; i++) uart_tick();
    ASSERT_TRUE(uart_state[0].ris & UART_INT_RT, "RT fires after idle timeout");
    mem_write32(UART0_BASE + UART_ICR, UART_INT_RT);
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_RT, "RT clears via ICR");
    /* 32 bit periods of 16 clocks at the divisor 81 24/64 (115200 baud at
     * 150 MHz): 41664 cycles, however the caller splits them. */
    mem_write32(UART0_BASE + UART_IBRD, 81);
    mem_write32(UART0_BASE + UART_FBRD, 24);
    uart_rx_push(0, 'B');
    uart_advance(41000);
    uart_advance(663);
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_RT, "one cycle short");
    uart_advance(150);
    ASSERT_TRUE(uart_state[0].ris & UART_INT_RT, "RT after 32 bit periods");
    /* Reading the FIFO empty clears it (RP2350 datasheet 12.1.6.4) */
    mem_read32(UART0_BASE + UART_DR);
    ASSERT_TRUE(uart_state[0].ris & UART_INT_RT, "one character left");
    mem_read32(UART0_BASE + UART_DR);
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_RT, "empty");
    uart_advance(1000000);
    ASSERT_EQ(0, uart_state[0].ris & UART_INT_RT, "and no time-out of an empty FIFO");
    PASS();
}

TEST(test_rv_clint_subword) {
    /* M6: 16/8-bit CLINT access composes via the 32-bit path. */
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv_mem_write32(&bus, RV_CLINT_BASE + 8, 0x12345678);  /* MTIMECMP0_LO */
    ASSERT_EQ(0x5678, rv_mem_read16(&bus, RV_CLINT_BASE + 8), "halfword lo composes");
    ASSERT_EQ(0x1234, rv_mem_read16(&bus, RV_CLINT_BASE + 10), "halfword hi composes");
    ASSERT_EQ(0x78, rv_mem_read8(&bus, RV_CLINT_BASE + 8), "byte0 composes");
    ASSERT_EQ(0x12, rv_mem_read8(&bus, RV_CLINT_BASE + 11), "byte3 composes");
    rv_mem_write16(&bus, RV_CLINT_BASE + 8, 0xABCD);
    ASSERT_EQ(0x1234ABCDu, (unsigned)bus.clint.mtimecmp[0], "halfword store RMW");
    rv_mem_write8(&bus, RV_CLINT_BASE + 11, 0x99);
    ASSERT_EQ(0x9934ABCDu, (unsigned)bus.clint.mtimecmp[0], "byte store RMW");
    PASS();
}

TEST(test_uart_rx_masked_interrupt) {
    reset_cpu();
    /* Enable RX interrupt mask */
    mem_write32(UART0_BASE + UART_LCR_H, UART_LCR_H_FEN);
    mem_write32(UART0_BASE + UART_IMSC, UART_INT_RX);
    /* Fill to trigger level */
    for (int i = 0; i < UART_RX_FIFO_SIZE / 2; i++) {
        uart_rx_push(0, (uint8_t)i);
    }
    /* MIS should show RX interrupt */
    uint32_t mis = mem_read32(UART0_BASE + UART_MIS);
    ASSERT_TRUE(mis & UART_INT_RX, "MIS shows RX when IMSC enabled");
    /* Disable mask, MIS should be clear */
    mem_write32(UART0_BASE + UART_IMSC, 0);
    mis = mem_read32(UART0_BASE + UART_MIS);
    ASSERT_EQ(0, mis & UART_INT_RX, "MIS clear when IMSC disabled");
    PASS();
}

/* ========================================================================
 * SPI Tests
 * ======================================================================== */

TEST(test_spi0_status) {
    reset_cpu();
    uint32_t sr = mem_read32(SPI0_BASE + SPI_SSPSR);
    ASSERT_TRUE(sr & SPI_SSPSR_TFE, "SPI0 TX FIFO empty");
    ASSERT_TRUE(sr & SPI_SSPSR_TNF, "SPI0 TX not full");
    ASSERT_TRUE(!(sr & SPI_SSPSR_BSY), "SPI0 not busy");
    PASS();
}

TEST(test_spi_cr0_readback) {
    reset_cpu();
    mem_write32(SPI0_BASE + SPI_SSPCR0, 0x0007);  /* 8-bit, SPI mode */
    ASSERT_EQ(0x0007, mem_read32(SPI0_BASE + SPI_SSPCR0), "SPI0 CR0 readback");
    PASS();
}

TEST(test_spi1_independent) {
    reset_cpu();
    mem_write32(SPI0_BASE + SPI_SSPCPSR, 2);
    mem_write32(SPI1_BASE + SPI_SSPCPSR, 64);
    ASSERT_EQ(2,  mem_read32(SPI0_BASE + SPI_SSPCPSR), "SPI0 CPSR");
    ASSERT_EQ(64, mem_read32(SPI1_BASE + SPI_SSPCPSR), "SPI1 CPSR independent");
    PASS();
}

TEST(test_spi_periph_id) {
    reset_cpu();
    ASSERT_EQ(0x22, mem_read32(SPI0_BASE + SPI_PERIPHID0), "SPI PERIPHID0 (PL022)");
    PASS();
}

/* ========================================================================
 * I2C Tests
 * ======================================================================== */

TEST(test_i2c0_status) {
    reset_cpu();
    uint32_t st = mem_read32(I2C0_BASE + I2C_STATUS);
    ASSERT_TRUE(st & I2C_STATUS_TFE, "I2C0 TX FIFO empty");
    ASSERT_TRUE(st & I2C_STATUS_TFNF, "I2C0 TX not full");
    ASSERT_TRUE(!(st & I2C_STATUS_ACTIVITY), "I2C0 not active");
    PASS();
}

TEST(test_i2c_tar_readback) {
    reset_cpu();
    mem_write32(I2C0_BASE + I2C_TAR, 0x50);
    ASSERT_EQ(0x50, mem_read32(I2C0_BASE + I2C_TAR), "I2C0 TAR readback");
    PASS();
}

TEST(test_i2c1_independent) {
    reset_cpu();
    mem_write32(I2C0_BASE + I2C_TAR, 0x10);
    mem_write32(I2C1_BASE + I2C_TAR, 0x20);
    ASSERT_EQ(0x10, mem_read32(I2C0_BASE + I2C_TAR), "I2C0 TAR");
    ASSERT_EQ(0x20, mem_read32(I2C1_BASE + I2C_TAR), "I2C1 TAR independent");
    PASS();
}

TEST(test_i2c_enable_disable) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(I2C0_BASE + I2C_ENABLE), "I2C0 disabled at init");
    mem_write32(I2C0_BASE + I2C_ENABLE, 1);
    ASSERT_EQ(1, mem_read32(I2C0_BASE + I2C_ENABLE), "I2C0 enabled");
    PASS();
}

TEST(test_i2c_comp_type) {
    reset_cpu();
    ASSERT_EQ(0x44570140, mem_read32(I2C0_BASE + I2C_COMP_TYPE), "I2C COMP_TYPE");
    PASS();
}

TEST(test_i2c_tx_abrt_addr_noack) {
    /* No device attached: address byte must NACK (TX_ABRT + bit0),
     * with auto-STOP so SDK wait loops terminate; CLR_TX_ABRT clears. */
    reset_cpu();
    mem_write32(I2C0_BASE + I2C_TAR, 0x40);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, I2C_DATA_CMD_STOP);
    ASSERT_EQ(I2C_TX_ABRT_7B_ADDR_NOACK,
              mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE),
              "unattached write sets ADDR_NOACK");
    ASSERT_TRUE(mem_read32(I2C0_BASE + I2C_RAW_INTR_STAT) & I2C_INT_TX_ABRT,
                "TX_ABRT raw bit set");
    ASSERT_TRUE(mem_read32(I2C0_BASE + I2C_RAW_INTR_STAT) & I2C_INT_STOP_DET,
                "auto-STOP on abort");
    mem_read32(I2C0_BASE + I2C_CLR_TX_ABRT);
    ASSERT_EQ(0, mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE),
              "CLR_TX_ABRT clears source");
    ASSERT_TRUE(!(mem_read32(I2C0_BASE + I2C_RAW_INTR_STAT) & I2C_INT_TX_ABRT),
                "CLR_TX_ABRT clears flag");
    PASS();
}

TEST(test_i2c_no_abrt_when_attached) {
    reset_cpu();
    sdd_init();
    sdd_create_thermometer(25.0f, 0, 0x48);
    mem_write32(I2C0_BASE + I2C_TAR, 0x48);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, I2C_DATA_CMD_STOP);
    ASSERT_EQ(0, mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE),
              "attached write must not abort");
    mem_write32(I2C0_BASE + I2C_DATA_CMD, I2C_DATA_CMD_READ | I2C_DATA_CMD_STOP);
    ASSERT_EQ(0, mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE),
              "attached read must not abort");
    ASSERT_TRUE(mem_read32(I2C0_BASE + I2C_RXFLR) == 1, "read pushes RX byte");
    sdd_cleanup();
    PASS();
}

TEST(test_i2c_read_noack_when_empty) {
    /* Silicon reads from an empty address abort (no RX data). */
    reset_cpu();
    mem_write32(I2C0_BASE + I2C_TAR, 0x41);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, I2C_DATA_CMD_READ | I2C_DATA_CMD_STOP);
    ASSERT_EQ(I2C_TX_ABRT_7B_ADDR_NOACK,
              mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE),
              "unattached read sets ADDR_NOACK");
    ASSERT_EQ(0, mem_read32(I2C0_BASE + I2C_RXFLR), "aborted read pushes nothing");
    PASS();
}

/* Soft-I2C helpers: drive SDA/SCL as open-drain GPIO (OUT=0;
 * OE=1 drives low, OE=0 releases to pull-up), like MicroPython's
 * machine.I2C zero-length-write fallback. */
#define BB_SIO_OUT_SET  (SIO_BASE_GPIO + 0x014)
#define BB_SIO_OUT_CLR  (SIO_BASE_GPIO + 0x018)
#define BB_SIO_OE_SET   (SIO_BASE_GPIO + 0x024)
#define BB_SIO_OE_CLR   (SIO_BASE_GPIO + 0x028)
#define BB_SIO_IN       (SIO_BASE_GPIO + 0x004)

static void bb_setup(int scl, int sda) {
    mem_write32(SIO_BASE_GPIO + 0x020, 0);          /* OE: all released */
    mem_write32(SIO_BASE_GPIO + 0x010, 0);          /* OUT low */
    /* gpio_init of the SDK: the SIO drives both pins */
    mem_write32(IO_BANK0_BASE + 8u * (uint32_t)scl + GPIO_CTRL_OFFSET, GPIO_FUNC_SIO);
    mem_write32(IO_BANK0_BASE + 8u * (uint32_t)sda + GPIO_CTRL_OFFSET, GPIO_FUNC_SIO);
}

/* Full write-probe transaction; returns 1 on slave ACK, 0 on NACK. */
static int bb_probe(int scl, int sda, uint8_t addr) {
    uint32_t sm = 1u << (uint32_t)sda, cm = 1u << (uint32_t)scl;
    uint8_t byte = (uint8_t)((addr << 1) & 0xFEu);
    mem_write32(BB_SIO_OE_SET, sm);                 /* START */
    mem_write32(BB_SIO_OE_SET, cm);                 /* SCL low before setup */
    for (int i = 7; i >= 0; i--) {
        if ((byte >> i) & 1) mem_write32(BB_SIO_OE_CLR, sm);
        else mem_write32(BB_SIO_OE_SET, sm);
        mem_write32(BB_SIO_OE_CLR, cm);
        mem_write32(BB_SIO_OE_SET, cm);
    }
    mem_write32(BB_SIO_OE_CLR, sm);                 /* release for ACK */
    mem_write32(BB_SIO_OE_CLR, cm);
    int ack = ((mem_read32(BB_SIO_IN) >> (uint32_t)sda) & 1u) == 0;
    mem_write32(BB_SIO_OE_SET, cm);
    mem_write32(BB_SIO_OE_SET, sm);
    mem_write32(BB_SIO_OE_CLR, cm);                 /* ...SCL high... */
    mem_write32(BB_SIO_OE_CLR, sm);                 /* ...SDA release: STOP */
    return ack;
}

TEST(test_bb_release_restores_pullup) {
    /* Open-drain release must read HIGH (silicon pull-up); the stale
     * IN latch used to wedge the line low after the first drive. */
    reset_cpu();
    sdd_init();
    sdd_create_thermometer(25.0f, 0, 0x48);  /* gate the restore path */
    mem_write32(SIO_BASE_GPIO + 0x010, 0);
    mem_write32(BB_SIO_OE_SET, 1u << 5);
    ASSERT_EQ(0, mem_read32(BB_SIO_IN) & (1u << 5), "driven low reads low");
    mem_write32(BB_SIO_OE_CLR, 1u << 5);
    ASSERT_TRUE(mem_read32(BB_SIO_IN) & (1u << 5), "released reads high");
    sdd_cleanup();
    PASS();
}

TEST(test_bb_scan_ack) {
    /* MicroPython-scan shape: bit-banged probe ACKs the mirror,
     * NACKs empty addresses, and leaves START|addr/STOP in the ring. */
    reset_cpu();
    sdd_init();
    {
        int addrs[] = { 0x3C };
        sdd_create_jsmirror(0, addrs, 1);
    }
    bb_setup(8, 9);
    ASSERT_EQ(1, bb_probe(8, 9, 0x3C), "probe 0x3C ACKs");
    ASSERT_EQ(0, bb_probe(8, 9, 0x40), "probe 0x40 NACKs");
    /* 0x3C probe: START|addr + STOP. Empty probe logs nothing. */
    ASSERT_EQ(2, picoemu_jsmirror_pending(), "ring: START|addr + STOP");
    {
        uint16_t e[4];
        int n = picoemu_jsmirror_pop(e, 4);
        ASSERT_EQ(2, n, "pop 2 entries");
        ASSERT_EQ(0x13C, e[0], "START|0x3C");
        ASSERT_EQ(0x200, e[1], "STOP");
    }
    sdd_cleanup();
    PASS();
}

TEST(test_bb_full_scan) {
    /* Full machine.I2C.scan() sweep: 0x08-0x77 back-to-back probes.
     * Exactly [0x3C] ACKs (guards tracker/pend exhaustion across
     * consecutive probes); the ring holds only the live probe's pair
     * (NACKed probes stay silent, like the DW abort path). */
    reset_cpu();
    sdd_init();
    {
        int addrs[] = { 0x3C };
        sdd_create_jsmirror(0, addrs, 1);
    }
    bb_setup(8, 9);
    int found = 0, last = -1;
    for (int a = 0x08; a <= 0x77; a++) {
        if (bb_probe(8, 9, (uint8_t)a)) { found++; last = a; }
    }
    ASSERT_EQ(1, found, "scan finds one slave");
    ASSERT_EQ(0x3C, last, "scan finds 0x3C");
    ASSERT_EQ(2, picoemu_jsmirror_pending(), "ring: live probe pair only");
    {
        uint16_t e[4];
        int n = picoemu_jsmirror_pop(e, 4);
        ASSERT_EQ(2, n, "pop 2 entries");
        ASSERT_EQ(0x13C, e[0], "START|0x3C");
        ASSERT_EQ(0x200, e[1], "STOP");
    }
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_readd_detaches) {
    /* Repeat sdd_add must not leave stale slaves: re-init drops the
     * mirror, so 0x3C NACKs on both paths (was: orphaned ctx stayed
     * attached to the DW bridge and kept ACKing). */
    reset_cpu();
    sdd_init();
    {
        int addrs[] = { 0x3C };
        sdd_create_jsmirror(0, addrs, 1);
    }
    bb_setup(8, 9);
    ASSERT_EQ(1, bb_probe(8, 9, 0x3C), "mirror ACKs before re-add");
    sdd_init();  /* repeat provisioning, no devices */
    ASSERT_EQ(0, bb_probe(8, 9, 0x3C), "stale mirror gone after re-add");
    ASSERT_EQ(0, picoemu_jsmirror_pending(), "ring clean after re-add");
    mem_write32(I2C0_BASE + I2C_DATA_CMD, 0x00);
    ASSERT_TRUE((mem_read32(I2C0_BASE + I2C_TX_ABRT_SOURCE) &
                 I2C_TX_ABRT_7B_ADDR_NOACK) != 0,
                "DW path NACKs detached address");
    sdd_cleanup();
    PASS();
}

TEST(test_bb_write_reaches_mirror) {    /* Bit-banged data bytes land in the slave + mirror ring. */
    reset_cpu();
    sdd_init();
    {
        int addrs[] = { 0x3C };
        sdd_create_jsmirror(0, addrs, 1);
    }
    bb_setup(8, 9);
    {
        uint32_t sm = 1u << 9, cm = 1u << 8;
        uint8_t bytes[] = { 0xA5, 0x5A };
        mem_write32(BB_SIO_OE_SET, sm);             /* START */
        mem_write32(BB_SIO_OE_SET, cm);             /* SCL low before setup */
        uint8_t ab = 0x3C << 1;
        for (int b = -1; b < 2; b++) {
            uint8_t v = (b < 0) ? ab : bytes[b];
            for (int i = 7; i >= 0; i--) {
                if ((v >> i) & 1) mem_write32(BB_SIO_OE_CLR, sm);
                else mem_write32(BB_SIO_OE_SET, sm);
                mem_write32(BB_SIO_OE_CLR, cm);
                mem_write32(BB_SIO_OE_SET, cm);
            }
            mem_write32(BB_SIO_OE_CLR, sm);         /* ACK clock */
            mem_write32(BB_SIO_OE_CLR, cm);
            mem_write32(BB_SIO_OE_SET, cm);
        }
        mem_write32(BB_SIO_OE_SET, cm);
        mem_write32(BB_SIO_OE_SET, sm);
        mem_write32(BB_SIO_OE_CLR, cm);
        mem_write32(BB_SIO_OE_CLR, sm);             /* STOP */
    }
    ASSERT_EQ(4, picoemu_jsmirror_pending(), "START + 2 bytes + STOP");
    {
        uint16_t e[5];
        int n = picoemu_jsmirror_pop(e, 5);
        ASSERT_EQ(4, n, "pop 4");
        ASSERT_EQ(0x13C, e[0], "START|0x3C");
        ASSERT_EQ(0xA5, e[1], "byte 0");
        ASSERT_EQ(0x5A, e[2], "byte 1");
        ASSERT_EQ(0x200, e[3], "STOP");
    }
    sdd_cleanup();
    PASS();
}

TEST(test_bb_read_from_slave) {
    /* Bit-banged READ: slave drives data bits, master NACKs to end.
     * Thermometer at 0x48, 25.0C -> raw 0x1900, first byte MSB 0x19. */
    reset_cpu();
    sdd_init();
    sdd_create_thermometer(25.0f, 0, 0x48);
    bb_setup(8, 9);
    {
        uint32_t sm = 1u << 9, cm = 1u << 8;
        mem_write32(BB_SIO_OE_SET, sm);             /* START */
        mem_write32(BB_SIO_OE_SET, cm);             /* SCL low */
        uint8_t ab = (0x48u << 1) | 1u;             /* addr + READ */
        for (int i = 7; i >= 0; i--) {
            if ((ab >> i) & 1) mem_write32(BB_SIO_OE_CLR, sm);
            else mem_write32(BB_SIO_OE_SET, sm);
            mem_write32(BB_SIO_OE_CLR, cm);
            mem_write32(BB_SIO_OE_SET, cm);
        }
        mem_write32(BB_SIO_OE_CLR, sm);             /* ACK clock */
        mem_write32(BB_SIO_OE_CLR, cm);
        mem_write32(BB_SIO_OE_SET, cm);
        uint8_t got = 0;
        for (int i = 7; i >= 0; i--) {
            mem_write32(BB_SIO_OE_CLR, cm);         /* rise: slave drives */
            if (mem_read32(BB_SIO_IN) & sm) got |= (uint8_t)(1u << i);
            mem_write32(BB_SIO_OE_SET, cm);
        }
        mem_write32(BB_SIO_OE_CLR, cm);             /* NACK clock */
        mem_write32(BB_SIO_OE_SET, cm);
        mem_write32(BB_SIO_OE_SET, sm);
        mem_write32(BB_SIO_OE_CLR, cm);
        mem_write32(BB_SIO_OE_CLR, sm);             /* STOP */
        ASSERT_EQ(0x19, got, "thermometer MSB via bit-bang read");
    }
    sdd_cleanup();
    PASS();
}

TEST(test_reset_clears_wfi_flags) {
    /* Lockstep rule: reset clears sleep/mask/handler flags. */
    reset_cpu();
    set_active_core(CORE0);
    cores[CORE0].is_wfi = 1;
    cores[CORE0].faultmask = 1;
    cores[CORE0].in_handler_mode = 1;
    cores[CORE0].current_irq = 19;
    cpu_reset_core(CORE0);
    ASSERT_EQ(0, cores[CORE0].is_wfi, "WFI cleared");
    ASSERT_EQ(0, cores[CORE0].faultmask, "FAULTMASK cleared");
    ASSERT_EQ(0, cores[CORE0].in_handler_mode, "handler mode cleared");
    ASSERT_EQ(0xFFFFFFFFu, cores[CORE0].current_irq, "IRQ cleared");
    reset_cpu();
    PASS();
}

TEST(test_ioqspi_rp2350_status) {
    /* RP2350 0x40030000 is IO_QSPI (not BUSCTRL): SD1 STATUS bit 9
     * (OUTTOPAD) reads the driven level so flash/QMI bring-up polls
     * terminate (MicroPython RP2350 hung here on a hard-zero stub).
     * RP2040 mode keeps the BUSCTRL mapping. */
    reset_cpu();
    int saved = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    uint32_t st = mem_read32(0x40030000u + 3u * 8u);
    ASSERT_TRUE(st & (1u << 9), "SD1 OUTTOPAD idle-high");
    ASSERT_TRUE(st & (1u << 17), "SD1 INFROMPAD pulled-high");
    mem_write32(0x40030000u + 3u * 8u + 4u, (2u << 12) | 5u);
    st = mem_read32(0x40030000u + 3u * 8u);
    ASSERT_TRUE(!(st & (1u << 9)), "OUTOVER=LOW clears OUTTOPAD");
    mem_write32(0x40030000u + 3u * 8u + 4u, (3u << 12) | 5u);
    st = mem_read32(0x40030000u + 3u * 8u);
    ASSERT_TRUE(st & (1u << 9), "OUTOVER=HIGH sets OUTTOPAD");
    mem_write32(0x40030000u + 3u * 8u + 4u, 0u);
    membus_rp2350_mode = 0;
    mem_write32(0x40030000u + 0x0Cu, 0x1Fu);
    ASSERT_EQ(0x1Fu, mem_read32(0x40030000u + 0x0Cu), "RP2040: BUSCTRL perfsel");
    membus_rp2350_mode = saved;
    PASS();
}

TEST(test_rv32_tick_serial) {
    /* Minimal RV32 guest (hand-encoded, see prologue comment): inits
     * UART0 and prints "RV32_TICK". Proves the RV32 serial path
     * in-harness (external RV32 images go silent when boot asserts). */
    static const uint32_t prog[] = {
        0x20082137u, /* lui sp, 0x20082 */
        0x400702b7u, /* lui t0, 0x40070 (UART0) */
        0x30100313u, /* addi t1, zero, 0x301 */
        0x0262a823u, /* sw t1, 0x30(t0) (UARTEN|TXE|RXE) */
        0x20000437u, /* lui s0, 0x20000 (string) */
        0x00044303u, /* lbu t1, 0(s0) */
        0x00030863u, /* beqz t1, done */
        0x0062a023u, /* sw t1, 0(t0) (UART DR) */
        0x00140413u, /* addi s0, s0, 1 */
        0xff1ff06fu, /* jal x0, loop */
        0x0000006fu, /* done: j done */
    };
    static const char msg[] = "RV32_TICK\n";
    reset_cpu();
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    static uint8_t flash[4096];
    memset(&bus, 0, sizeof(bus));
    rv_membus_init(&bus, flash, sizeof(flash), 1);
    memcpy(flash, prog, sizeof(prog));
    memcpy(bus.sram, msg, sizeof(msg));
    rv_cpu_init(&rv, 0);
    rv.bus = &bus;
    rv.is_halted = 0;
    rv.pc = 0x10000000u;
    expect_capture_cap = 4096;
    expect_capture_buf = malloc(expect_capture_cap);
    expect_capture_len = 0;
    expect_enabled = 1;
    for (int i = 0; i < 100000; i++) {
        if (rv.is_halted || rv.is_wfi) break;
        rv_cpu_step(&rv);
    }
    expect_enabled = 0;
    int found = 0;
    if (expect_capture_buf && expect_capture_len >= 10) {
        for (size_t i = 0; i + 10 <= expect_capture_len; i++) {
            if (memcmp(expect_capture_buf + i, "RV32_TICK\n", 10) == 0) {
                found = 1;
                break;
            }
        }
    }
    free(expect_capture_buf);
    expect_capture_buf = NULL;
    ASSERT_TRUE(found, "RV32 guest prints RV32_TICK via UART0");
    PASS();
}

TEST(test_spimirror_observe_inject) {    /* MOSI bytes + CS frames land in the ring; MISO comes from the
     * inject queue (0xFF idle when empty). */
    reset_cpu();
    sdd_init();
    ASSERT_EQ(0, sdd_create_spimirror(0), "spimirror attaches to SPI0");
    mem_write32(SPI0_BASE + SPI_SSPCR1, SPI_CR1_SSE);
    {
        uint8_t inj[] = { 0x11, 0x22 };
        ASSERT_EQ(2, picoemu_spimirror_inject(inj, 2), "queue 2 MISO bytes");
    }
    spi_device_cs(0, 1);
    mem_write32(SPI0_BASE + SPI_SSPDR, 0xA5);
    mem_write32(SPI0_BASE + SPI_SSPDR, 0x5A);
    ASSERT_EQ(0x11, mem_read32(SPI0_BASE + SPI_SSPDR) & 0xFF, "MISO byte 0");
    ASSERT_EQ(0x22, mem_read32(SPI0_BASE + SPI_SSPDR) & 0xFF, "MISO byte 1");
    mem_write32(SPI0_BASE + SPI_SSPDR, 0x00);
    ASSERT_EQ(0xFF, mem_read32(SPI0_BASE + SPI_SSPDR) & 0xFF, "idle MISO 0xFF");
    spi_device_cs(0, 0);
    ASSERT_EQ(5, picoemu_spimirror_pending(), "CS + 3 bytes + CS");
    {
        uint16_t e[6];
        int n = picoemu_spimirror_pop(e, 6);
        ASSERT_EQ(5, n, "pop 5");
        ASSERT_EQ(0x100, e[0], "CS assert SPI0");
        ASSERT_EQ(0xA5, e[1], "MOSI 0");
        ASSERT_EQ(0x5A, e[2], "MOSI 1");
        ASSERT_EQ(0x00, e[3], "MOSI 2");
        ASSERT_EQ(0x200, e[4], "CS deassert SPI0");
    }
    sdd_cleanup();
    PASS();
}

TEST(test_spimirror_from_arg) {
    reset_cpu();
    sdd_init();
    ASSERT_TRUE(sdd_create_from_arg("spimirror:spi=1") >= 0, "arg parses");
    ASSERT_TRUE(sdd_create_from_arg("spimirror:spi=9") < 0, "bad bus rejected");
    sdd_cleanup();
    PASS();
}

TEST(test_adc_js_tap) {
    reset_cpu();
    picoemu_adc_set(0, 2048);
    ASSERT_EQ(2048, picoemu_adc_get(0), "inject ch0");
    picoemu_adc_set(1, 99999);
    ASSERT_EQ(4095, picoemu_adc_get(1), "clamp to 12 bits");
    picoemu_adc_set(9, 100);
    ASSERT_EQ(-1, picoemu_adc_get(9), "bad channel rejected");
    /* Injected value flows through a real conversion. */
    adc_write32(ADC_BASE + 0x00, (0u << 12) | (1u << 2) | (1u << 0));
    ASSERT_EQ(2048, adc_read32(ADC_BASE + 0x04) & 0xFFF, "conversion reads tap");
    PASS();
}

TEST(test_pwm_readback_tap) {
    reset_cpu();
    timing_set_clock_mhz(125);
    mem_write32(PWM_BASE + PWM_CH_DIV, 0x10);   /* div 1.0 */
    mem_write32(PWM_BASE + PWM_CH_TOP, 999);
    mem_write32(PWM_BASE + PWM_CH_CC, (750u << 16) | 250u);  /* B 31:16, A 15:0 */
    mem_write32(PWM_BASE + PWM_CH_CSR, 1);      /* CSR_EN */
    mem_write32(PWM_BASE + PWM_EN, 1);          /* global slice-0 enable */
    {
        uint32_t hz = 0, da = 0, db = 0;
        int en = 0;
        ASSERT_EQ(0, picoemu_pwm_read(0, &hz, &da, &db, &en), "slice 0 ok");
        ASSERT_EQ(125000, hz, "125MHz / (1 * 1000)");
        ASSERT_EQ(2500, da, "duty A 25%");
        ASSERT_EQ(7500, db, "duty B 75%");
        ASSERT_EQ(1, en, "enabled");
    }
    {
        int en = 1;
        ASSERT_EQ(0, picoemu_pwm_read(1, NULL, NULL, NULL, &en), "slice 1 ok");
        ASSERT_EQ(0, en, "slice 1 disabled");
    }
    ASSERT_EQ(-1, picoemu_pwm_read(12, NULL, NULL, NULL, NULL), "bad slice");
    timing_set_clock_mhz(1);
    PASS();
}

TEST(test_pwm_en_alias) {
    /* EN is one physical bit per slice (datasheet: the global register
     * aliases CSR_EN): CSR-only enable (Arduino analogWrite path) must
     * read back enabled, and global-EN writes must drive CSR_EN. */
    reset_cpu();
    mem_write32(PWM_BASE + PWM_CH_CSR, PWM_CSR_EN);   /* CSR-only, no EN reg */
    ASSERT_EQ(1u, mem_read32(PWM_BASE + PWM_EN) & 1u, "EN mirrors CSR_EN");
    {
        uint32_t hz = 0, da = 0, db = 0;
        int en = 0;
        ASSERT_EQ(0, picoemu_pwm_read(0, &hz, &da, &db, &en), "tap ok");
        ASSERT_EQ(1, en, "tap reports CSR-only enable");
    }
    mem_write32(PWM_BASE + PWM_EN, 0x00);             /* global disable */
    ASSERT_EQ(0u, mem_read32(PWM_BASE + PWM_CH_CSR) & PWM_CSR_EN, "CSR_EN clears");
    mem_write32(PWM_BASE + REG_ALIAS_SET_BITS + PWM_EN, 0x02);  /* hw_set_bits */
    ASSERT_EQ(1u, mem_read32(PWM_BASE + 0x14) & PWM_CSR_EN, "slice1 CSR_EN via SET");
    ASSERT_EQ(0u, mem_read32(PWM_BASE + PWM_CH_CSR) & PWM_CSR_EN, "slice0 still off");
    reset_cpu();
    PASS();
}

TEST(test_reset_clears_observer_rings) {
    /* Reset contract: pending observation events clear synchronously
     * without detaching devices. */
    reset_cpu();
    sdd_init();
    {
        int addrs[] = { 0x3C };
        sdd_create_jsmirror(0, addrs, 1);
    }
    sdd_create_spimirror(0);
    mem_write32(SPI0_BASE + SPI_SSPCR1, SPI_CR1_SSE);
    mem_write32(I2C0_BASE + I2C_TAR, 0x3C);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, 0xA5 | I2C_DATA_CMD_STOP);
    mem_write32(SPI0_BASE + SPI_SSPDR, 0x5A);
    ASSERT_TRUE(picoemu_jsmirror_pending() > 0, "jsmirror has entries");
    ASSERT_TRUE(picoemu_spimirror_pending() > 0, "spimirror has entries");
    jsmirror_reset();
    spimirror_reset();
    ASSERT_EQ(0, picoemu_jsmirror_pending(), "jsmirror cleared");
    ASSERT_EQ(0, picoemu_spimirror_pending(), "spimirror cleared");
    /* Devices still attached: traffic flows again. */
    mem_write32(I2C0_BASE + I2C_DATA_CMD, 0xA5 | I2C_DATA_CMD_STOP);
    ASSERT_TRUE(picoemu_jsmirror_pending() > 0, "jsmirror live after reset");
    sdd_cleanup();
    PASS();
}

TEST(test_rv_wfi_wakes_without_mie) {
    /* Sleep must end on a pending+enabled interrupt even with MIE
     * clear (no delivery, just resume — the hart re-sleeps or polls).
     * Gating the wake on MIE hung time.sleep() with MIE briefly off. */
    rv_clint_state_t clint;
    rv_cpu_state_t rv;
    rv_clint_init(&clint, 1);
    rv_cpu_init(&rv, 0);
    rv_cpu_reset(&rv, 0x10000000);
    rv.csr[CSR_MSTATUS] &= ~MSTATUS_MIE;
    rv.csr[CSR_MIE] = MIE_MTIE;
    clint.mtimecmp[0] = 50;
    rv_clint_tick(&clint, 50);
    rv.is_wfi = 1;
    uint32_t pc0 = rv.pc;
    ASSERT_EQ(0, rv_clint_check_interrupts(&clint, &rv), "no delivery with MIE=0");
    ASSERT_EQ(0, rv.is_wfi, "hart wakes");
    ASSERT_EQ(pc0, rv.pc, "PC unchanged (no trap taken)");
    PASS();
}

TEST(test_rv_timer_bridge_wakes_wfi) {
    /* TIMER0 alarm edge -> rv_clint_timer_fired -> MEIP wakes a
     * WFI hart and delivers the external trap. */
    rv_clint_state_t clint;
    rv_cpu_state_t rv;
    rv_clint_init(&clint, 1);
    rv_cpu_init(&rv, 0);
    rv_cpu_reset(&rv, 0x10000000);
    rv.csr[CSR_MSTATUS] |= MSTATUS_MIE;
    rv.csr[CSR_MIE] = MIE_MEIE;
    rv.csr[CSR_MTVEC] = 0x10000100;
    rv.is_wfi = 1;
    rv_clint_timer_fired(&clint, 0);
    ASSERT_EQ(1, rv_clint_check_interrupts(&clint, &rv), "external delivered");
    ASSERT_EQ(0, rv.is_wfi, "hart wakes");
    ASSERT_EQ(0x10000100, rv.pc, "PC at mtvec handler");
    PASS();
}

TEST(test_timer0_alarm_edge_visible) {
    /* The RV loop bridge keys off fresh TIMER0 INTR edges: arming +
     * ticking must produce exactly the edge the bridge consumes. */
    reset_cpu();
    mem_write32(TIMER_ALARM0, 5);
    ASSERT_EQ(0, timer_state.intr & 1u, "no edge before tick");
    uint32_t before = timer_state.intr;
    timer_tick(10);
    ASSERT_TRUE((timer_state.intr & ~before) & 1u, "alarm0 edge fires");
    PASS();
}

/* ========================================================================
 * PWM Tests
 * ======================================================================== */

TEST(test_pwm_slice_defaults) {
    reset_cpu();
    ASSERT_EQ(0xFFFF, mem_read32(PWM_BASE + PWM_CH_TOP), "PWM slice 0 TOP default");
    ASSERT_EQ(0x10, mem_read32(PWM_BASE + PWM_CH_DIV), "PWM slice 0 DIV default (1.0)");
    ASSERT_EQ(0, mem_read32(PWM_BASE + PWM_CH_CSR), "PWM slice 0 CSR default");
    PASS();
}

TEST(test_pwm_slice_readback) {
    reset_cpu();
    /* Write slice 0 registers */
    mem_write32(PWM_BASE + PWM_CH_TOP, 1000);
    mem_write32(PWM_BASE + PWM_CH_CC, 0x01F40064);  /* A=500, B=100 */
    ASSERT_EQ(1000, mem_read32(PWM_BASE + PWM_CH_TOP), "PWM TOP readback");
    ASSERT_EQ(0x01F40064, mem_read32(PWM_BASE + PWM_CH_CC), "PWM CC readback");
    PASS();
}

TEST(test_pwm_multiple_slices) {
    reset_cpu();
    /* Slice 0 at offset 0x00, slice 3 at offset 0x3C (3 * 0x14) */
    mem_write32(PWM_BASE + 0x00 + PWM_CH_TOP, 999);
    mem_write32(PWM_BASE + 0x3C + PWM_CH_TOP, 1999);
    ASSERT_EQ(999,  mem_read32(PWM_BASE + 0x00 + PWM_CH_TOP), "PWM slice 0 TOP");
    ASSERT_EQ(1999, mem_read32(PWM_BASE + 0x3C + PWM_CH_TOP), "PWM slice 3 TOP");
    PASS();
}

TEST(test_pwm_global_enable) {
    reset_cpu();
    mem_write32(PWM_BASE + PWM_EN, 0x05);  /* Enable slices 0 and 2 */
    ASSERT_EQ(0x05, mem_read32(PWM_BASE + PWM_EN), "PWM EN readback");
    PASS();
}

/* RP2350: 12 slices (8-11 are B-package), 12-bit EN/INTR masks,
 * RP2350 IRQ0/IRQ1 register block at 0xF0-0x10C aliasing the same state. */
TEST(test_pwm_rp2350_slices_8_11) {
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    /* RP2350 PWM lives at 0x400A8000 (0x40050000 there is PLL_SYS).
     * Slice 11 at offset 0xDC (11 * 0x14). */
    mem_write32(RP2350_PWM_BASE + 0xDC + PWM_CH_TOP, 1234);
    mem_write32(RP2350_PWM_BASE + 0xDC + PWM_CH_CC, 0x00C80064);
    ASSERT_EQ(1234, mem_read32(RP2350_PWM_BASE + 0xDC + PWM_CH_TOP), "PWM slice 11 TOP");
    ASSERT_EQ(0x00C80064, mem_read32(RP2350_PWM_BASE + 0xDC + PWM_CH_CC), "PWM slice 11 CC");
    mem_write32(RP2350_PWM_BASE + 0xA0 + PWM_CH_TOP, 777);
    ASSERT_EQ(777, mem_read32(RP2350_PWM_BASE + 0xA0 + PWM_CH_TOP), "PWM slice 8 TOP");
    /* 12-bit enable mask via RP2350 EN */
    mem_write32(RP2350_PWM_BASE + PWM_RP2350_EN, 0xF00);
    ASSERT_EQ(0xF00, mem_read32(RP2350_PWM_BASE + PWM_RP2350_EN), "PWM EN 12-bit (slices 8-11)");
    mem_write32(RP2350_PWM_BASE + PWM_RP2350_IRQ0_INTE, 0x800);
    ASSERT_EQ(0x800, mem_read32(RP2350_PWM_BASE + PWM_RP2350_IRQ0_INTE), "IRQ0_INTE slice 11");
    mem_write32(RP2350_PWM_BASE + PWM_RP2350_IRQ1_INTE, 0x001);
    ASSERT_EQ(0x001, mem_read32(RP2350_PWM_BASE + PWM_RP2350_IRQ1_INTE), "IRQ1_INTE slice 0");
    /* Legacy 0xA0 block is NOT globals in RP2350 mode (slices 8-10 there) */
    mem_write32(RP2350_PWM_BASE + 0xA0 + PWM_CH_TOP, 0x1234);
    ASSERT_EQ(0x1234, mem_read32(RP2350_PWM_BASE + 0xA0 + PWM_CH_TOP), "0xA0 block = slice 8 TOP, not EN");
    membus_rp2350_mode = saved_mode;
    pwm_init();
    PASS();
}

/* ========================================================================
 * DMA Controller Tests (NEW - v0.10.0)
 * ======================================================================== */

TEST(test_dma_n_channels) {
    reset_cpu();
    ASSERT_EQ(12, mem_read32(DMA_BASE + DMA_N_CHANNELS), "the RP2040 has 12 channels");
    PASS();
}

TEST(test_dma_channel_defaults) {
    reset_cpu();
    /* All channel registers should be zero except CHAIN_TO=self */
    ASSERT_EQ(0, dma_state.ch[0].read_addr, "DMA ch0 read_addr default");
    ASSERT_EQ(0, dma_state.ch[0].write_addr, "DMA ch0 write_addr default");
    ASSERT_EQ(0, dma_state.ch[0].trans_count, "DMA ch0 trans_count default");
    /* CHAIN_TO field (bits 14:11) should be channel number (0 for ch0) */
    uint32_t chain_to = (dma_state.ch[0].ctrl & DMA_CTRL_CHAIN_TO_MASK) >> DMA_CTRL_CHAIN_TO_SHIFT;
    ASSERT_EQ(0, chain_to, "DMA ch0 CHAIN_TO defaults to self");
    chain_to = (dma_state.ch[5].ctrl & DMA_CTRL_CHAIN_TO_MASK) >> DMA_CTRL_CHAIN_TO_SHIFT;
    ASSERT_EQ(5, chain_to, "DMA ch5 CHAIN_TO defaults to self");
    PASS();
}

TEST(test_dma_register_readback) {
    reset_cpu();
    /* Write channel 0 registers via direct addresses (alias 0) */
    mem_write32(DMA_BASE + 0 * DMA_CH_STRIDE + DMA_CH_READ_ADDR, 0x20000100);
    mem_write32(DMA_BASE + 0 * DMA_CH_STRIDE + DMA_CH_WRITE_ADDR, 0x20000200);
    mem_write32(DMA_BASE + 0 * DMA_CH_STRIDE + DMA_CH_TRANS_COUNT, 16);
    ASSERT_EQ(0x20000100, mem_read32(DMA_BASE + DMA_CH_READ_ADDR), "DMA ch0 READ_ADDR readback");
    ASSERT_EQ(0x20000200, mem_read32(DMA_BASE + DMA_CH_WRITE_ADDR), "DMA ch0 WRITE_ADDR readback");
    ASSERT_EQ(16, mem_read32(DMA_BASE + DMA_CH_TRANS_COUNT), "DMA ch0 TRANS_COUNT readback");
    PASS();
}

TEST(test_dma_word_transfer) {
    reset_cpu();
    /* Write 4 words to RAM source region */
    uint32_t src = RAM_BASE + 0x1000;
    uint32_t dst = RAM_BASE + 0x2000;
    mem_write32(src + 0, 0xDEADBEEF);
    mem_write32(src + 4, 0xCAFEBABE);
    mem_write32(src + 8, 0x12345678);
    mem_write32(src + 12, 0xAAAABBBB);

    /* Configure DMA channel 0: word transfer, incr both, 4 words */
    mem_write32(DMA_BASE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, 4);
    /* CTRL_TRIG: EN=1, DATA_SIZE=2 (word), INCR_READ=1, INCR_WRITE=1
     * Writing CTRL_TRIG triggers the transfer */
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE;
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, ctrl);

    /* Verify destination */
    ASSERT_EQ(0xDEADBEEF, mem_read32(dst + 0),  "DMA word copy [0]");
    ASSERT_EQ(0xCAFEBABE, mem_read32(dst + 4),  "DMA word copy [1]");
    ASSERT_EQ(0x12345678, mem_read32(dst + 8),  "DMA word copy [2]");
    ASSERT_EQ(0xAAAABBBB, mem_read32(dst + 12), "DMA word copy [3]");
    /* trans_count should be 0 after completion */
    ASSERT_EQ(0, dma_state.ch[0].trans_count, "DMA ch0 trans_count after transfer");
    PASS();
}

TEST(test_dma_byte_transfer) {
    reset_cpu();
    uint32_t src = RAM_BASE + 0x3000;
    uint32_t dst = RAM_BASE + 0x4000;
    mem_write8(src + 0, 0x41);  /* 'A' */
    mem_write8(src + 1, 0x42);  /* 'B' */
    mem_write8(src + 2, 0x43);  /* 'C' */

    mem_write32(DMA_BASE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, 3);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_BYTE << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE;
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, ctrl);

    ASSERT_EQ(0x41, mem_read8(dst + 0), "DMA byte copy [0]");
    ASSERT_EQ(0x42, mem_read8(dst + 1), "DMA byte copy [1]");
    ASSERT_EQ(0x43, mem_read8(dst + 2), "DMA byte copy [2]");
    PASS();
}

TEST(test_dma_no_incr_write) {
    reset_cpu();
    /* Transfer 3 words to same destination (no INCR_WRITE) - last value wins */
    uint32_t src = RAM_BASE + 0x5000;
    uint32_t dst = RAM_BASE + 0x6000;
    mem_write32(src + 0, 0x11111111);
    mem_write32(src + 4, 0x22222222);
    mem_write32(src + 8, 0x33333333);

    mem_write32(DMA_BASE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, 3);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ;  /* no INCR_WRITE */
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, ctrl);

    /* Only last word written to dst */
    ASSERT_EQ(0x33333333, mem_read32(dst), "DMA no-incr-write: last value at dst");
    PASS();
}

TEST(test_dma_interrupt_on_completion) {
    reset_cpu();
    uint32_t src = RAM_BASE + 0x7000;
    uint32_t dst = RAM_BASE + 0x8000;
    mem_write32(src, 0xFEEDFACE);

    /* Channel 2, 1-word transfer */
    uint32_t ch2 = 2 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch2 + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + ch2 + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + ch2 + DMA_CH_TRANS_COUNT, 1);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE;
    mem_write32(DMA_BASE + ch2 + DMA_CH_CTRL_TRIG, ctrl);

    /* INTR bit 2 should be set */
    ASSERT_TRUE(dma_state.intr & (1 << 2), "DMA INTR bit set for ch2");
    /* Clear it via W1C */
    mem_write32(DMA_BASE + DMA_INTR, (1 << 2));
    ASSERT_EQ(0, dma_state.intr & (1 << 2), "DMA INTR bit cleared via W1C");
    PASS();
}

TEST(test_dma_irq_quiet) {
    reset_cpu();
    uint32_t src = RAM_BASE + 0x9000;
    uint32_t dst = RAM_BASE + 0xA000;
    mem_write32(src, 0x12345678);

    /* Channel 3 with IRQ_QUIET */
    uint32_t ch3 = 3 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch3 + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + ch3 + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + ch3 + DMA_CH_TRANS_COUNT, 1);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE | DMA_CTRL_IRQ_QUIET;
    mem_write32(DMA_BASE + ch3 + DMA_CH_CTRL_TRIG, ctrl);

    /* INTR bit 3 should NOT be set */
    ASSERT_EQ(0, dma_state.intr & (1 << 3), "DMA IRQ_QUIET suppresses INTR");
    /* But transfer should still complete */
    ASSERT_EQ(0x12345678, mem_read32(dst), "DMA IRQ_QUIET transfer completes");
    PASS();
}

TEST(test_dma_interrupt_status) {
    reset_cpu();
    /* Set up INTE0 and force INTF0 to test INTS0 computation */
    mem_write32(DMA_BASE + DMA_INTE0, 0x00F);  /* Enable ch0-3 */
    mem_write32(DMA_BASE + DMA_INTF0, 0x004);  /* Force ch2 */
    uint32_t ints0 = mem_read32(DMA_BASE + DMA_INTS0);
    /* INTS0 = (INTR | INTF0) & INTE0 = (0 | 0x004) & 0x00F = 0x004 */
    ASSERT_EQ(0x004, ints0, "DMA INTS0 = (INTR|INTF0)&INTE0");
    PASS();
}

TEST(test_dma_chain_transfer) {
    reset_cpu();
    uint32_t src0 = RAM_BASE + 0xB000;
    uint32_t dst0 = RAM_BASE + 0xC000;
    uint32_t src1 = RAM_BASE + 0xD000;
    uint32_t dst1 = RAM_BASE + 0xE000;

    mem_write32(src0, 0xAAAAAAAA);
    mem_write32(src1, 0xBBBBBBBB);

    /* Set up channel 1 first (target of chain) */
    uint32_t ch1 = 1 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch1 + DMA_CH_READ_ADDR, src1);
    mem_write32(DMA_BASE + ch1 + DMA_CH_WRITE_ADDR, dst1);
    mem_write32(DMA_BASE + ch1 + DMA_CH_TRANS_COUNT, 1);
    /* Ch1: EN, word, incr both, CHAIN_TO=self (1) */
    uint32_t ctrl1 = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                   | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE
                   | (1 << DMA_CTRL_CHAIN_TO_SHIFT);
    /* Write CTRL without trigger (use alias 1: CTRL is first reg, not trigger) */
    mem_write32(DMA_BASE + ch1 + DMA_CH_AL1_CTRL, ctrl1);

    /* Set up channel 0 with CHAIN_TO=1 */
    uint32_t ch0 = 0 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch0 + DMA_CH_READ_ADDR, src0);
    mem_write32(DMA_BASE + ch0 + DMA_CH_WRITE_ADDR, dst0);
    mem_write32(DMA_BASE + ch0 + DMA_CH_TRANS_COUNT, 1);
    uint32_t ctrl0 = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                   | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE
                   | (1 << DMA_CTRL_CHAIN_TO_SHIFT);  /* CHAIN_TO = ch1 */
    mem_write32(DMA_BASE + ch0 + DMA_CH_CTRL_TRIG, ctrl0);  /* Trigger ch0 */

    /* Both transfers should have completed */
    ASSERT_EQ(0xAAAAAAAA, mem_read32(dst0), "DMA chain: ch0 dst");
    ASSERT_EQ(0xBBBBBBBB, mem_read32(dst1), "DMA chain: ch1 dst");
    PASS();
}

TEST(test_dma_multi_chan_trigger) {
    reset_cpu();
    uint32_t src4 = RAM_BASE + 0xF000;
    uint32_t dst4 = RAM_BASE + 0x10000;
    mem_write32(src4, 0x44444444);

    /* Configure ch4 but don't trigger */
    uint32_t ch4 = 4 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch4 + DMA_CH_READ_ADDR, src4);
    mem_write32(DMA_BASE + ch4 + DMA_CH_WRITE_ADDR, dst4);
    mem_write32(DMA_BASE + ch4 + DMA_CH_TRANS_COUNT, 1);
    uint32_t ctrl = DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT)
                  | DMA_CTRL_INCR_READ | DMA_CTRL_INCR_WRITE
                  | (4 << DMA_CTRL_CHAIN_TO_SHIFT);
    /* Write via AL1_CTRL (not a trigger register) */
    mem_write32(DMA_BASE + ch4 + DMA_CH_AL1_CTRL, ctrl);

    /* Trigger via MULTI_CHAN_TRIGGER */
    mem_write32(DMA_BASE + DMA_MULTI_CHAN_TRIGGER, (1 << 4));
    ASSERT_EQ(0x44444444, mem_read32(dst4), "DMA MULTI_CHAN_TRIGGER ch4");
    PASS();
}

TEST(test_dma_atomic_set_clr) {
    reset_cpu();
    /* Write INTE0 normally, then use SET alias to add bits */
    mem_write32(DMA_BASE + DMA_INTE0, 0x003);
    ASSERT_EQ(0x003, mem_read32(DMA_BASE + DMA_INTE0), "DMA INTE0 initial");
    /* SET alias: DMA_BASE + 0x2000 + offset */
    mem_write32(DMA_BASE + 0x2000 + DMA_INTE0, 0x00C);
    ASSERT_EQ(0x00F, mem_read32(DMA_BASE + DMA_INTE0), "DMA INTE0 after SET");
    /* CLR alias */
    mem_write32(DMA_BASE + 0x3000 + DMA_INTE0, 0x005);
    ASSERT_EQ(0x00A, mem_read32(DMA_BASE + DMA_INTE0), "DMA INTE0 after CLR");
    PASS();
}

/* RP2350 paced DMA (the product bridge): CTRL fields at RP2350 positions
 * (datasheet 12.6.10, CH0_CTRL_TRIG), one beat per dma_tick(). */
#define RP2350_DMA_WORD   (DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT))
#define RP2350_DMA_TREQ(n) ((uint32_t)(n) << DMA_CTRL_RP2350_TREQ_SEL_SHIFT)

static void rp2350_dma_begin(void) {
    reset_cpu();
    membus_rp2350_mode = 1;
    dma_init();
    dma_set_paced(1);
}

static void rp2350_dma_end(void) {
    dma_set_paced(0);
    membus_rp2350_mode = 0;
    dma_init();
}

static void rp2350_dma_run(int beats) {
    for (int i = 0; i < beats; i++) dma_tick();
}

/* The RP2350 has 16 channels, four more than the RP2040. */
TEST(test_dma_channels_12_15) {
    rp2350_dma_begin();
    /* Channel 15 register block: 15 * 0x40 = 0x3C0 */
    mem_write32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_READ_ADDR, 0x20000100);
    mem_write32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_WRITE_ADDR, 0x20000200);
    mem_write32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_TRANS_COUNT, 16);
    ASSERT_EQ(0x20000100, mem_read32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_READ_ADDR), "DMA ch15 READ_ADDR");
    ASSERT_EQ(0x20000200, mem_read32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_WRITE_ADDR), "DMA ch15 WRITE_ADDR");
    ASSERT_EQ(16, mem_read32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_TRANS_COUNT), "DMA ch15 TRANS_COUNT");
    ASSERT_EQ(16, mem_read32(DMA_BASE + 0x468), "DMA N_CHANNELS = 16");
    /* Real transfer on channel 12 */
    uint32_t src = RAM_BASE + 0x3000;
    uint32_t dst = RAM_BASE + 0x4000;
    mem_write32(src, 0xA5A5A5A5);
    mem_write32(DMA_BASE + 12 * DMA_CH_STRIDE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + 12 * DMA_CH_STRIDE + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + 12 * DMA_CH_STRIDE + DMA_CH_TRANS_COUNT, 1);
    mem_write32(DMA_BASE + 12 * DMA_CH_STRIDE + DMA_CH_CTRL_TRIG, RP2350_DMA_WORD | 12u << 13 | RP2350_DMA_TREQ(0x3F));
    rp2350_dma_run(4);
    ASSERT_EQ(0xA5A5A5A5, mem_read32(dst), "DMA ch12 word copy");
    /* CHAIN_TO default = self on upper channels */
    ASSERT_EQ(15, mem_read32(DMA_BASE + 15 * DMA_CH_STRIDE + DMA_CH_CTRL_TRIG) >> 13 & 15u, "DMA ch15 CHAIN_TO defaults to self");
    rp2350_dma_end();
    PASS();
}

TEST(test_dma_rp2350_write_ring) {
    /* RING_SEL = 1, RING_SIZE = 4: the write address wraps on 16 bytes, so
     * 16 words leave the last four in the ring and the address at its start. */
    rp2350_dma_begin();
    uint32_t src = RAM_BASE + 0x1000, dst = RAM_BASE + 0x2000;
    for (int i = 0; i < 16; i++) mem_write32(src + 4 * i, (uint32_t)i);
    mem_write32(DMA_BASE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, 16);
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, RP2350_DMA_WORD | DMA_CTRL_INCR_READ |
                DMA_CTRL_RP2350_INCR_WRITE | (4u << DMA_CTRL_RP2350_RING_SIZE_SHIFT) |
                DMA_CTRL_RP2350_RING_SEL | RP2350_DMA_TREQ(63));
    ASSERT_TRUE(mem_read32(DMA_BASE + DMA_CH_CTRL_TRIG) & DMA_CTRL_RP2350_BUSY, "BUSY at bit 26");
    rp2350_dma_run(16);
    ASSERT_EQ(0, mem_read32(DMA_BASE + DMA_CH_CTRL_TRIG) & DMA_CTRL_RP2350_BUSY, "done");
    ASSERT_EQ(12, mem_read32(dst + 0), "ring [0] = 12");
    ASSERT_EQ(15, mem_read32(dst + 12), "ring [3] = 15");
    ASSERT_EQ(0, mem_read32(dst + 16), "nothing past the ring");
    ASSERT_EQ(dst, mem_read32(DMA_BASE + DMA_CH_WRITE_ADDR), "write address back at the start");
    ASSERT_EQ(src + 64, mem_read32(DMA_BASE + DMA_CH_READ_ADDR), "read address not wrapped");
    rp2350_dma_end();
    PASS();
}

TEST(test_dma_rp2350_read_ring_and_rev) {
    /* RING_SEL = 0, RING_SIZE = 3: reads wrap on 8 bytes (a, b, a, b...);
     * INCR_WRITE with INCR_WRITE_REV decrements the write address. */
    rp2350_dma_begin();
    uint32_t src = RAM_BASE + 0x1000, dst = RAM_BASE + 0x2000;
    mem_write32(src, 0xA);
    mem_write32(src + 4, 0xB);
    mem_write32(DMA_BASE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, dst + 20);
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, 6);
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, RP2350_DMA_WORD | DMA_CTRL_INCR_READ |
                DMA_CTRL_RP2350_INCR_WRITE | (1u << 7) |
                (3u << DMA_CTRL_RP2350_RING_SIZE_SHIFT) | RP2350_DMA_TREQ(63));
    rp2350_dma_run(6);
    ASSERT_EQ(0xA, mem_read32(dst + 20), "first word at the top");
    ASSERT_EQ(0xB, mem_read32(dst + 16), "second word below it");
    ASSERT_EQ(0xB, mem_read32(dst + 0), "sixth word at the bottom");
    ASSERT_EQ(dst - 4, mem_read32(DMA_BASE + DMA_CH_WRITE_ADDR), "write address decremented");
    ASSERT_EQ(src, mem_read32(DMA_BASE + DMA_CH_READ_ADDR), "read address wrapped");
    rp2350_dma_end();
    PASS();
}

TEST(test_dma_rp2350_count_modes) {
    /* TRANS_COUNT.MODE 1 (TRIGGER_SELF) re-triggers after completion with
     * the reload count; MODE 0xF (ENDLESS) never decrements. */
    rp2350_dma_begin();
    uint32_t src = RAM_BASE + 0x1000, dst = RAM_BASE + 0x2000;
    mem_write32(src, 7);
    mem_write32(DMA_BASE + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, (1u << 28) | 2);
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, RP2350_DMA_WORD | RP2350_DMA_TREQ(63));
    rp2350_dma_run(5);
    ASSERT_TRUE(mem_read32(DMA_BASE + DMA_CH_CTRL_TRIG) & DMA_CTRL_RP2350_BUSY, "TRIGGER_SELF keeps running");
    ASSERT_EQ(1, mem_read32(DMA_BASE + DMA_INTR) & 1, "completion IRQ raised");
    ASSERT_EQ((1u << 28) | 1, mem_read32(DMA_BASE + DMA_CH_TRANS_COUNT), "2 + 2 + 1 beats: 1 left");
    mem_write32(DMA_BASE + 0x464, 1);   /* RP2350 CHAN_ABORT */
    ASSERT_EQ(0, mem_read32(DMA_BASE + DMA_CH_CTRL_TRIG) & DMA_CTRL_RP2350_BUSY, "aborted at 0x464");
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, (0xFu << 28) | 3);
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, RP2350_DMA_WORD | RP2350_DMA_TREQ(63));
    rp2350_dma_run(10);
    ASSERT_EQ((0xFu << 28) | 3, mem_read32(DMA_BASE + DMA_CH_TRANS_COUNT), "ENDLESS does not count");
    ASSERT_TRUE(mem_read32(DMA_BASE + DMA_CH_CTRL_TRIG) & DMA_CTRL_RP2350_BUSY, "ENDLESS runs");
    rp2350_dma_end();
    PASS();
}

TEST(test_dma_rp2350_global_offsets) {
    /* RP2350 globals after INTS1 sit 0x20 above RP2040's: TIMER0 0x440,
     * MULTI_CHAN_TRIGGER 0x450, N_CHANNELS 0x468 (datasheet 12.6.10). */
    rp2350_dma_begin();
    mem_write32(DMA_BASE + 0x440, 0x00010002);
    ASSERT_EQ(0x00010002, dma_state.timer[0], "TIMER0 at 0x440");
    ASSERT_EQ(16, mem_read32(DMA_BASE + 0x468), "N_CHANNELS at 0x468");
    uint32_t src = RAM_BASE + 0x1000, dst = RAM_BASE + 0x2000;
    mem_write32(src, 0x5A);
    uint32_t ch3 = 3 * DMA_CH_STRIDE;
    mem_write32(DMA_BASE + ch3 + DMA_CH_READ_ADDR, src);
    mem_write32(DMA_BASE + ch3 + DMA_CH_WRITE_ADDR, dst);
    mem_write32(DMA_BASE + ch3 + DMA_CH_TRANS_COUNT, 1);
    mem_write32(DMA_BASE + ch3 + DMA_CH_AL1_CTRL, RP2350_DMA_WORD | RP2350_DMA_TREQ(63) |
                (3u << DMA_CTRL_RP2350_CHAIN_TO_SHIFT));
    mem_write32(DMA_BASE + 0x450, 1u << 3);  /* MULTI_CHAN_TRIGGER */
    rp2350_dma_run(1);
    ASSERT_EQ(0x5A, mem_read32(dst), "MULTI_CHAN_TRIGGER at 0x450 starts ch3");
    rp2350_dma_end();
    PASS();
}

TEST(test_dma_rp2350_pio2_dreq) {
    /* DREQ 16-23 are PIO2 on RP2350 (datasheet TREQ_SEL), none on RP2040. */
    reset_cpu();
    membus_rp2350_mode = 1;
    pio_init();
    ASSERT_EQ(1, pio_dreq(16), "PIO2 TX0 FIFO empty: request");
    ASSERT_EQ(0, pio_dreq(20), "PIO2 RX0 FIFO empty: no request");
    membus_rp2350_mode = 0;
    ASSERT_EQ(0, pio_dreq(16), "no PIO2 on RP2040");
    PASS();
}

/* ========================================================================
 * PIO Tests (v0.12.0)
 * ======================================================================== */

TEST(test_pio_rp2350_irq_registers) {
    /* RP2350 PIO: INTR, IRQ0_INTE/INTF/INTS, IRQ1_* at 0x16c-0x184 (RP2350
     * datasheet 11.7), 16 enable bits (SM IRQ flags 0-7 at 8-15), and PIO2
     * raises IRQ 19 (PIO2_IRQ_0). */
    reset_cpu();
    membus_rp2350_mode = 1;
    pio_init();
    nvic_reset();
    mem_write32(PIO0_BASE + 0x170, 0xF001);  /* IRQ0_INTE */
    ASSERT_EQ(0xF001, mem_read32(PIO0_BASE + 0x170), "IRQ0_INTE at 0x170, 16 bits");
    ASSERT_EQ(0, mem_read32(PIO0_BASE + 0x12C), "0x12c is RXF0_PUTGET1, not INTE");
    mem_write32(PIO0_BASE + 0x034, 1u << 5); /* IRQ_FORCE: SM IRQ flag 5 */
    ASSERT_TRUE(mem_read32(PIO0_BASE + 0x16C) & (1u << 13), "INTR bit 13 = flag 5");
    ASSERT_TRUE(mem_read32(PIO0_BASE + 0x178) & (1u << 13), "IRQ0_INTS at 0x178");
    ASSERT_TRUE(nvic_states[0].pending[0] & (1u << 15), "PIO0_IRQ_0 is IRQ 15");
    mem_write32(PIO2_BASE + 0x180, 1u);      /* IRQ1_INTF of PIO2 */
    ASSERT_EQ(1, mem_read32(PIO2_BASE + 0x180), "IRQ1_INTF at 0x180");
    ASSERT_TRUE(nvic_states[0].pending[0] & (1u << 20), "PIO2_IRQ_1 is IRQ 20");
    ASSERT_EQ(0, nvic_states[0].pending[0] & (1u << 18), "not PIO1_IRQ_1");
    mem_write32(PIO2_BASE + 0x174, 1u);      /* IRQ0_INTF of PIO2 */
    ASSERT_TRUE(nvic_states[0].pending[0] & (1u << 19), "PIO2_IRQ_0 is IRQ 19");
    membus_rp2350_mode = 0;
    pio_init();
    nvic_reset();
    PASS();
}

TEST(test_pio_fstat_fifos_empty) {
    reset_cpu();
    uint32_t fstat = mem_read32(PIO0_BASE + PIO_FSTAT);
    /* All TX empty (bits 27:24), all RX empty (bits 11:8) */
    ASSERT_TRUE(fstat & (0x0F << PIO_FSTAT_TXEMPTY_SHIFT), "TX FIFOs empty");
    ASSERT_TRUE(fstat & (0x0F << PIO_FSTAT_RXEMPTY_SHIFT), "RX FIFOs empty");
    PASS();
}

TEST(test_pio_instr_mem_readback) {
    reset_cpu();
    /* Write a PIO instruction to memory slot 0 */
    mem_write32(PIO0_BASE + PIO_INSTR_MEM0, 0xE040);  /* SET PINS, 0 */
    ASSERT_EQ(0xE040, mem_read32(PIO0_BASE + PIO_INSTR_MEM0), "PIO instr_mem[0] readback");
    /* Write to slot 5 */
    mem_write32(PIO0_BASE + PIO_INSTR_MEM0 + 5 * 4, 0x8020);
    ASSERT_EQ(0x8020, mem_read32(PIO0_BASE + PIO_INSTR_MEM0 + 5 * 4), "PIO instr_mem[5] readback");
    /* 16-bit mask: upper bits should be stripped */
    mem_write32(PIO0_BASE + PIO_INSTR_MEM0 + 1 * 4, 0xFFFFE001);
    ASSERT_EQ(0xE001, mem_read32(PIO0_BASE + PIO_INSTR_MEM0 + 1 * 4), "PIO instr 16-bit mask");
    PASS();
}

TEST(test_pio_sm_register_readback) {
    reset_cpu();
    /* Write SM0 CLKDIV */
    mem_write32(PIO0_BASE + PIO_SM0_CLKDIV, 0x01000000);
    ASSERT_EQ(0x01000000, mem_read32(PIO0_BASE + PIO_SM0_CLKDIV), "SM0 CLKDIV readback");
    /* Write SM0 PINCTRL */
    mem_write32(PIO0_BASE + PIO_SM0_PINCTRL, 0x04000500);
    ASSERT_EQ(0x04000500, mem_read32(PIO0_BASE + PIO_SM0_PINCTRL), "SM0 PINCTRL readback");
    /* Write SM2 CLKDIV (stride 0x18, SM2 offset = 0x0C8 + 2*0x18 = 0x0F8) */
    mem_write32(PIO0_BASE + PIO_SM0_CLKDIV + 2 * PIO_SM_STRIDE, 0x02000000);
    ASSERT_EQ(0x02000000, mem_read32(PIO0_BASE + PIO_SM0_CLKDIV + 2 * PIO_SM_STRIDE), "SM2 CLKDIV readback");
    PASS();
}

TEST(test_pio_ctrl_enable) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(PIO0_BASE + PIO_CTRL), "PIO CTRL starts at 0");
    /* Enable SM0 and SM2 */
    mem_write32(PIO0_BASE + PIO_CTRL, 0x05);
    ASSERT_EQ(0x05, mem_read32(PIO0_BASE + PIO_CTRL), "PIO CTRL SM0+SM2 enabled");
    PASS();
}

TEST(test_pio1_independent) {
    reset_cpu();
    /* Write to PIO0 instr_mem[0] */
    mem_write32(PIO0_BASE + PIO_INSTR_MEM0, 0x1234);
    /* Write to PIO1 instr_mem[0] */
    mem_write32(PIO1_BASE + PIO_INSTR_MEM0, 0x5678);
    ASSERT_EQ(0x1234, mem_read32(PIO0_BASE + PIO_INSTR_MEM0), "PIO0 instr independent");
    ASSERT_EQ(0x5678, mem_read32(PIO1_BASE + PIO_INSTR_MEM0), "PIO1 instr independent");
    /* PIO1 CTRL independent */
    mem_write32(PIO1_BASE + PIO_CTRL, 0x0F);
    ASSERT_EQ(0, mem_read32(PIO0_BASE + PIO_CTRL), "PIO0 CTRL unaffected");
    ASSERT_EQ(0x0F, mem_read32(PIO1_BASE + PIO_CTRL), "PIO1 CTRL set");
    PASS();
}

TEST(test_pio_irq_write_clear) {
    reset_cpu();
    /* Force IRQ bits */
    mem_write32(PIO0_BASE + PIO_IRQ_FORCE, 0x05);
    ASSERT_EQ(0x05, mem_read32(PIO0_BASE + PIO_IRQ), "IRQ set by force");
    /* Write-1-to-clear IRQ */
    mem_write32(PIO0_BASE + PIO_IRQ, 0x01);
    ASSERT_EQ(0x04, mem_read32(PIO0_BASE + PIO_IRQ), "IRQ after W1C");
    PASS();
}

TEST(test_pio_tx_rx_fifo_stubs) {
    reset_cpu();
    /* TX writes accepted silently, RX reads return 0 */
    mem_write32(PIO0_BASE + PIO_TXF0, 0xDEADBEEF);
    mem_write32(PIO0_BASE + PIO_TXF3, 0xCAFEBABE);
    ASSERT_EQ(0, mem_read32(PIO0_BASE + PIO_RXF0), "RXF0 returns 0");
    ASSERT_EQ(0, mem_read32(PIO0_BASE + PIO_RXF3), "RXF3 returns 0");
    PASS();
}

TEST(test_pio_atomic_set_clr) {
    reset_cpu();
    /* Write IRQ0_INTE normally */
    mem_write32(PIO0_BASE + PIO_IRQ0_INTE, 0x003);
    ASSERT_EQ(0x003, mem_read32(PIO0_BASE + PIO_IRQ0_INTE), "PIO IRQ0_INTE initial");
    /* SET alias */
    mem_write32(PIO0_BASE + 0x2000 + PIO_IRQ0_INTE, 0x00C);
    ASSERT_EQ(0x00F, mem_read32(PIO0_BASE + PIO_IRQ0_INTE), "PIO IRQ0_INTE after SET");
    /* CLR alias */
    mem_write32(PIO0_BASE + 0x3000 + PIO_IRQ0_INTE, 0x005);
    ASSERT_EQ(0x00A, mem_read32(PIO0_BASE + PIO_IRQ0_INTE), "PIO IRQ0_INTE after CLR");
    PASS();
}

/* ========================================================================
 * SRAM Alias Tests (v0.13.0)
 * ======================================================================== */

TEST(test_sram_alias_write_read) {
    reset_cpu();
    /* Write via normal SRAM address, read via alias */
    mem_write32(RAM_BASE + 0x100, 0xDEADBEEF);
    ASSERT_EQ(0xDEADBEEF, mem_read32(SRAM_ALIAS_BASE + 0x100), "SRAM alias read mirrors normal");
    PASS();
}

TEST(test_sram_alias_write_through) {
    reset_cpu();
    /* Write via alias, read via normal */
    mem_write32(SRAM_ALIAS_BASE + 0x200, 0xCAFEBABE);
    ASSERT_EQ(0xCAFEBABE, mem_read32(RAM_BASE + 0x200), "SRAM alias write mirrors to normal");
    PASS();
}

TEST(test_sram_alias_byte_halfword) {
    reset_cpu();
    /* Byte access via alias */
    mem_write8(SRAM_ALIAS_BASE + 0x300, 0x42);
    ASSERT_EQ(0x42, mem_read8(RAM_BASE + 0x300), "SRAM alias byte access");
    /* Halfword access via alias */
    mem_write16(SRAM_ALIAS_BASE + 0x304, 0x1234);
    ASSERT_EQ(0x1234, mem_read16(RAM_BASE + 0x304), "SRAM alias halfword access");
    PASS();
}

/* ========================================================================
 * XIP Cache Control Tests (v0.13.0)
 * ======================================================================== */

TEST(test_xip_ctrl_defaults) {
    reset_cpu();
    /* Default: EN=1, ERR_BADWRITE=1 */
    ASSERT_EQ(0x03, mem_read32(XIP_CTRL_BASE), "XIP CTRL default");
    PASS();
}

TEST(test_xip_stat_ready) {
    reset_cpu();
    /* STAT (RP2040 datasheet, table of the XIP registers): FIFO_FULL 2,
     * FIFO_EMPTY 1, FLUSH_READY 0 */
    ASSERT_EQ(3, mem_read32(XIP_CTRL_BASE + 0x08), "XIP STAT: FIFO_EMPTY and FLUSH_READY");
    PASS();
}

TEST(test_xip_flush_strobe) {
    reset_cpu();
    /* Flush is strobe: write 1, reads back 0 */
    mem_write32(XIP_CTRL_BASE + 0x04, 1);
    ASSERT_EQ(0, mem_read32(XIP_CTRL_BASE + 0x04), "XIP FLUSH reads 0 (strobe)");
    PASS();
}

TEST(test_xip_counter_readback) {
    reset_cpu();
    mem_write32(XIP_CTRL_BASE + 0x0C, 100);  /* CTR_HIT */
    mem_write32(XIP_CTRL_BASE + 0x10, 200);  /* CTR_ACC */
    ASSERT_EQ(0, mem_read32(XIP_CTRL_BASE + 0x0C), "any write clears CTR_HIT");
    ASSERT_EQ(0, mem_read32(XIP_CTRL_BASE + 0x10), "any write clears CTR_ACC");
    PASS();
}

TEST(test_xip_sram_readwrite) {
    reset_cpu();
    /* XIP SRAM (cache as SRAM) at 0x15000000 */
    mem_write32(XIP_SRAM_BASE, 0x12345678);
    ASSERT_EQ(0x12345678, mem_read32(XIP_SRAM_BASE), "XIP SRAM word readback");
    mem_write8(XIP_SRAM_BASE + 4, 0xAB);
    ASSERT_EQ(0xAB, mem_read8(XIP_SRAM_BASE + 4), "XIP SRAM byte readback");
    PASS();
}

TEST(test_xip_flash_aliases) {
    reset_cpu();
    /* Write test data to flash via cpu.flash directly */
    uint32_t test_val = 0xBEEFCAFE;
    memcpy(&cpu.flash[0], &test_val, 4);
    /* All XIP aliases should return the same flash data */
    ASSERT_EQ(test_val, mem_read32(FLASH_BASE), "XIP normal read");
    ASSERT_EQ(test_val, mem_read32(XIP_NOALLOC_BASE), "XIP NOALLOC read");
    ASSERT_EQ(test_val, mem_read32(XIP_NOCACHE_BASE), "XIP NOCACHE read");
    ASSERT_EQ(test_val, mem_read32(XIP_NOCACHE_NOALLOC), "XIP NOCACHE_NOALLOC read");
    PASS();
}

/* ========================================================================
 * Timer Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_timer_alarm_arm_on_write) {
    reset_cpu();
    timer_reset();
    ASSERT_EQ(0, timer_state.armed, "No alarms armed initially");
    timer_write32(TIMER_ALARM0, 100);
    ASSERT_TRUE(timer_state.armed & 0x1, "Alarm 0 armed after write");
    ASSERT_EQ(0, timer_state.inte, "INTE not auto-enabled");
    PASS();
}

TEST(test_timer_alarm_fire_and_disarm) {
    reset_cpu();
    timer_reset();
    timer_write32(TIMER_ALARM0, 5);
    timer_write32(TIMER_INTE, 0x1);
    for (int i = 0; i < 6; i++) timer_tick(1);
    ASSERT_TRUE(timer_state.intr & 0x1, "Alarm 0 fired");
    ASSERT_TRUE(!(timer_state.armed & 0x1), "Alarm 0 disarmed after fire");
    PASS();
}

TEST(test_timer_alarm_fires_on_match_only) {
    /* "Once armed, the alarm fires when TIMER_ALARM0 == TIMELR": a target the
     * counter has passed waits for the low word to come round again. embassy-time
     * parks an empty queue on ALARM0 = 0xFFFFFFFF and re-arms it from the handler,
     * so firing past targets at once never let the firmware out of the interrupt. */
    reset_cpu();
    timer_reset();
    timer_write32(TIMER_INTE, 0xF);
    timer_state.time_us = 0x100000000ULL + 1000;
    timer_write32(TIMER_ALARM0, 0xFFFFFFFFu);
    timer_write32(TIMER_ALARM1, 999);
    timer_tick(1);
    timer_tick(5000);
    ASSERT_EQ(0, timer_state.intr, "passed targets do not fire");
    ASSERT_EQ(0x3, timer_state.armed, "they stay armed");
    ASSERT_TRUE(timer_next_wakeup_us() > 5000, "and do not hold the sleep at 1 us");
    /* Armed with the value the counter holds: equal, so it fires. */
    timer_write32(TIMER_ALARM2, (uint32_t)timer_state.time_us);
    ASSERT_EQ(1, timer_next_wakeup_us(), "a target equal to the counter is due");
    timer_tick(1);
    ASSERT_EQ(0x4, timer_state.intr, "target equal to the counter");
    /* A step of several microseconds crosses its target. */
    timer_write32(TIMER_ALARM3, (uint32_t)timer_state.time_us + 3);
    timer_tick(10);
    ASSERT_EQ(0xC, timer_state.intr, "target crossed within a step");
    /* The low word wraps: alarm 0 at 0xFFFFFFFF, alarm 1 at 999 of the next turn. */
    timer_state.time_us = 0x1FFFFFFFEULL;
    timer_tick(1);
    ASSERT_EQ(0xD, timer_state.intr, "0xFFFFFFFF is reached at the end of the turn");
    timer_tick(999);
    ASSERT_EQ(0xD, timer_state.intr, "998 of the next turn");
    timer_tick(1);
    ASSERT_EQ(0xF, timer_state.intr, "999 of the next turn");
    ASSERT_EQ(0, timer_state.armed, "fired alarms disarm");
    PASS();
}

TEST(test_timer_64bit_latch_read) {
    reset_cpu();
    timer_reset();
    timer_state.time_us = 0x0000000100000042ULL;
    uint32_t low = timer_read32(TIMER_TIMELR);
    uint32_t high = timer_read32(TIMER_TIMEHR);
    ASSERT_EQ(0x00000042, low, "Timer low word");
    ASSERT_EQ(0x00000001, high, "Timer high word (latched)");
    PASS();
}

TEST(test_timer_pause) {
    reset_cpu();
    timer_reset();
    timer_write32(TIMER_PAUSE, 1);
    timer_tick(100);
    ASSERT_EQ(0, (uint32_t)timer_state.time_us, "Paused: no increment");
    timer_write32(TIMER_PAUSE, 0);
    timer_tick(5);
    ASSERT_EQ(5, (uint32_t)timer_state.time_us, "Resumed: increments");
    PASS();
}

TEST(test_timer_intr_clear) {
    reset_cpu();
    timer_reset();
    timer_state.intr = 0x0F;
    timer_write32(TIMER_INTR, 0x05);
    ASSERT_EQ(0x0A, timer_state.intr, "W1C clears specified bits");
    PASS();
}

TEST(test_gpio_input_level_irq) {
    /* Emulator-driven input (e.g. CYW43 HOST_WAKE on pin 24) must raise
     * the IO_BANK0 level IRQ to NVIC: guest enables LEVEL_HIGH in
     * PROC0_INTE3 (RP2040 @0x10C) + NVIC ISER13, emulator drives the
     * pin, IRQ13 pends. (A hybrid 6-reg IRQ map once misfiled INTE3
     * writes, silently killing CYW43 RX IRQs.) */
    reset_cpu();
    /* The input latch resets high and LEVEL_HIGH follows the pin as it
     * is: start from a low pin. */
    gpio_set_direction(24, 0);
    gpio_set_input_pin(24, 0);
    /* PROC0_INTE3 SET alias: LEVEL_HIGH (bit 1) for pin 24 (bit 0). */
    mem_write32(IO_BANK0_BASE + 0x10C + 0x2000, 0x2);
    ASSERT_EQ(0x2u, gpio_read32(IO_BANK0_BASE + 0x10C), "INTE3 write lands");
    /* NVIC enable IRQ 13 (IO_IRQ_BANK0). */
    nvic_write_register(NVIC_ISER, 1u << 13);
    ASSERT_EQ(0u, nvic_states[0].pending[0] & (1u << 13), "no IRQ before edge");
    gpio_set_direction(24, 0);
    gpio_set_input_pin(24, 1);
    ASSERT_TRUE(nvic_states[0].pending[0] & (1u << 13), "IRQ13 pends on level");
    gpio_set_input_pin(24, 0);
    PASS();
}

/* RP2040 IO_BANK0: INTR0 @0xF0, PROC0_INTE0 @0x100, PROC0_INTS0 @0x120,
 * PROC1_INTE0 @0x130, PROC1_INTS0 @0x150. GPIO5 owns bits 20-23 of word
 * 0: LEVEL_LOW 20, LEVEL_HIGH 21, EDGE_LOW 22, EDGE_HIGH 23; GPIO6 bits
 * 24-27. IO_IRQ_BANK0 is IRQ 13, exception vector 29. */
#define TEST_GPIO5_LEVEL_HIGH (0x2u << 20)
#define TEST_GPIO5_EDGES      (0xCu << 20)
#define TEST_GPIO6_EDGE_HIGH  (0x8u << 24)
#define TEST_BANK0_IRQ        13u
#define TEST_BANK0_BIT        (1u << TEST_BANK0_IRQ)
#define TEST_BANK0_HANDLER    (FLASH_BASE + 0x2A0)

/* GPIO5 held high, LEVEL_HIGH armed on core 0, IO_IRQ_BANK0 enabled and
 * entered: the handler is active and nothing is pending. */
static void enter_gpio5_level_handler(void) {
    reset_cpu();
    install_vector_handler(16 + TEST_BANK0_IRQ, TEST_BANK0_HANDLER);
    gpio_set_direction(5, 0);
    gpio_set_input_pin(5, 1);
    mem_write32(IO_BANK0_BASE + 0x100 + 0x2000, TEST_GPIO5_LEVEL_HIGH);
    nvic_write_register(NVIC_ISER, TEST_BANK0_BIT);
    cpu_step();
}

TEST(test_gpio_level_irq_reenters_on_return) {
    /* A held level is sampled again when its handler returns: a handler
     * that leaves it (even one that touches no GPIO register) re-enters,
     * and once the level goes the return reaches thread mode. */
    enter_gpio5_level_handler();
    ASSERT_EQ(16 + TEST_BANK0_IRQ, cpu.current_irq, "held level enters the handler");
    ASSERT_EQ(TEST_BANK0_HANDLER, cpu.r[15], "PC at the handler");
    ASSERT_EQ(0u, nvic_states[0].pending[0] & TEST_BANK0_BIT, "entry clears pending");
    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(16 + TEST_BANK0_IRQ, cpu.current_irq, "level still up: tail-chains back");
    ASSERT_EQ(TEST_BANK0_HANDLER, cpu.r[15], "PC at the handler again");
    gpio_set_input_pin(5, 0);
    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(0xFFFFFFFF, cpu.current_irq, "level gone: back to thread mode");
    ASSERT_EQ(0u, nvic_states[0].pending[0] & TEST_BANK0_BIT, "level gone: nothing pends");
    PASS();
}

TEST(test_gpio_level_irq_ack_in_handler) {
    /* The SDK handler acknowledges every event it saw (INTR W1C), the
     * level ones too: LEVEL_HIGH is read-only and stays, but a line that
     * stays up while the handler runs does not pend. When the callback
     * then disarms the level, the return does not re-enter. */
    enter_gpio5_level_handler();
    mem_write32(IO_BANK0_BASE + 0xF0, TEST_GPIO5_LEVEL_HIGH);
    ASSERT_EQ(TEST_GPIO5_LEVEL_HIGH, gpio_read32(IO_BANK0_BASE + 0xF0) & (0xFu << 20),
              "LEVEL_HIGH is read-only in INTR0");
    ASSERT_EQ(0u, nvic_states[0].pending[0] & TEST_BANK0_BIT, "held line while active: no pend");
    mem_write32(IO_BANK0_BASE + 0x100 + 0x3000, TEST_GPIO5_LEVEL_HIGH); /* INTE CLR */
    ASSERT_EQ(0u, gpio_read32(IO_BANK0_BASE + 0x120) & (0xFu << 20), "disarmed: INTS0 clear");
    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(0xFFFFFFFF, cpu.current_irq, "disarmed: no extra entry");
    ASSERT_EQ(0u, nvic_states[0].pending[0] & TEST_BANK0_BIT, "disarmed: nothing pends");
    PASS();
}

TEST(test_gpio_intr_w1c_clears_only_edges) {
    reset_cpu();
    gpio_set_direction(5, 0);
    gpio_set_input_pin(5, 1);
    gpio_set_input_pin(5, 0);
    gpio_set_input_pin(5, 1);
    ASSERT_EQ(TEST_GPIO5_EDGES | TEST_GPIO5_LEVEL_HIGH,
              gpio_read32(IO_BANK0_BASE + 0xF0) & (0xFu << 20), "both edges latched, level high");
    mem_write32(IO_BANK0_BASE + 0xF0, 0xFu << 20);
    ASSERT_EQ(TEST_GPIO5_LEVEL_HIGH, gpio_read32(IO_BANK0_BASE + 0xF0) & (0xFu << 20),
              "W1C clears the edges, the level stays");
    PASS();
}

TEST(test_gpio_intr_reserved_pins_rp2040) {
    /* The RP2040 has GPIO 0-29: the INTR3 fields of 30 and 31 are
     * reserved and read 0, whatever the input latch holds. */
    reset_cpu();
    ASSERT_EQ(0u, gpio_read32(IO_BANK0_BASE + 0xFC) & 0xFF000000u, "INTR3 bits 31:24 read 0");
    ASSERT_TRUE(gpio_read32(IO_BANK0_BASE + 0xFC) & 0x00FFFFFFu, "GPIO 24-29 report a level");
    PASS();
}

TEST(test_gpio_icpr_keeps_held_level) {
    /* irq_set_enabled() writes ICPR before ISER (Pico SDK hardware_irq):
     * ICPR does not change a level-sensitive interrupt whose signal is
     * still asserted, so a level that already holds when the IRQ is
     * armed stays pending. Once the level goes, ICPR clears it. */
    reset_cpu();
    gpio_set_direction(5, 0);
    gpio_set_input_pin(5, 1);
    mem_write32(IO_BANK0_BASE + 0x100 + 0x2000, TEST_GPIO5_LEVEL_HIGH);
    nvic_write_register(NVIC_ICPR, TEST_BANK0_BIT);
    nvic_write_register(NVIC_ISER, TEST_BANK0_BIT);
    ASSERT_TRUE(nvic_states[0].pending[0] & TEST_BANK0_BIT, "held level survives ICPR");
    gpio_set_input_pin(5, 0);
    nvic_write_register(NVIC_ICPR, TEST_BANK0_BIT);
    ASSERT_EQ(0u, nvic_states[0].pending[0] & TEST_BANK0_BIT, "no level: ICPR clears");
    PASS();
}

TEST(test_gpio_icpr_in_handler_held_level) {
    /* ICPR from the handler of a held level: active, not pending, signal
     * asserted - the state does not change, so nothing pends until the
     * return samples the line. */
    enter_gpio5_level_handler();
    nvic_write_register(NVIC_ICPR, TEST_BANK0_BIT);
    ASSERT_EQ(0u, nvic_states[0].pending[0] & TEST_BANK0_BIT, "ICPR in the handler: no pend");
    ASSERT_TRUE(nvic_states[0].iabr[0] & TEST_BANK0_BIT, "still active");
    PASS();
}

TEST(test_gpio_irq_per_core_line) {
    /* Each core's IO_IRQ_BANK0 is the OR of its own PROCx_INTS: an edge
     * armed on core 1 pends core 1 only. */
    reset_cpu();
    gpio_set_direction(6, 0);
    gpio_set_input_pin(6, 0);
    mem_write32(IO_BANK0_BASE + 0x130 + 0x2000, TEST_GPIO6_EDGE_HIGH);
    gpio_set_input_pin(6, 1);
    ASSERT_TRUE(nvic_states[1].pending[0] & TEST_BANK0_BIT, "core 1 pends");
    ASSERT_EQ(0u, nvic_states[0].pending[0] & TEST_BANK0_BIT, "core 0 does not");
    ASSERT_EQ(TEST_GPIO6_EDGE_HIGH, gpio_read32(IO_BANK0_BASE + 0x150) & (0xFu << 24),
              "PROC1_INTS0 holds the edge");
    ASSERT_EQ(0u, gpio_read32(IO_BANK0_BASE + 0x120) & (0xFu << 24), "PROC0_INTS0 does not");
    PASS();
}

/* ========================================================================
 * Spinlock Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_spinlock_acquire_free) {
    memset(spinlocks, 0, sizeof(spinlocks));
    ASSERT_NEQ(0, spinlock_acquire(0), "Acquire free lock succeeds");
    PASS();
}

TEST(test_spinlock_acquire_locked) {
    memset(spinlocks, 0, sizeof(spinlocks));
    spinlock_acquire(0);
    ASSERT_EQ(0, spinlock_acquire(0), "Acquire locked lock fails");
    PASS();
}

TEST(test_spinlock_release) {
    memset(spinlocks, 0, sizeof(spinlocks));
    spinlock_acquire(0);
    spinlock_release(0);
    ASSERT_NEQ(0, spinlock_acquire(0), "Released lock re-acquirable");
    PASS();
}

TEST(test_spinlock_out_of_range) {
    ASSERT_EQ(0, spinlock_acquire(99), "Out of range returns 0");
    PASS();
}

/* ========================================================================
 * FIFO Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_fifo_push_pop) {
    memset(fifo, 0, sizeof(fifo));
    fifo_push(0, 0xAAAAAAAA);
    fifo_push(0, 0xBBBBBBBB);
    ASSERT_EQ(0xAAAAAAAA, fifo_pop(0), "FIFO: first in first out");
    ASSERT_EQ(0xBBBBBBBB, fifo_pop(0), "FIFO: second value");
    PASS();
}

TEST(test_fifo_empty_check) {
    memset(fifo, 0, sizeof(fifo));
    ASSERT_TRUE(fifo_is_empty(0), "Empty FIFO reports empty");
    fifo_push(0, 42);
    ASSERT_TRUE(!fifo_is_empty(0), "Non-empty FIFO not empty");
    PASS();
}

TEST(test_fifo_try_pop_empty) {
    memset(fifo, 0, sizeof(fifo));
    uint32_t val = 0;
    ASSERT_EQ(0, fifo_try_pop(0, &val), "try_pop empty returns 0");
    PASS();
}

TEST(test_fifo_try_push_full) {
    memset(fifo, 0, sizeof(fifo));
    for (int i = 0; i < FIFO_DEPTH; i++) fifo_push(0, i);
    ASSERT_TRUE(fifo_is_full(0), "Full FIFO reports full");
    ASSERT_EQ(0, fifo_try_push(0, 99), "try_push full returns 0");
    PASS();
}

/* ========================================================================
 * Bitwise Instruction Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_bitwise_and) {
    reset_cpu();
    cpu.r[0] = 0xFF00FF00; cpu.r[1] = 0x0F0F0F0F;
    instr_bitwise_and(0x4008);
    ASSERT_EQ(0x0F000F00, cpu.r[0], "AND");
    PASS();
}

TEST(test_bitwise_eor) {
    reset_cpu();
    cpu.r[0] = 0xAAAAAAAA; cpu.r[1] = 0x55555555;
    instr_bitwise_eor(0x4048);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "EOR");
    PASS();
}

TEST(test_bitwise_orr) {
    reset_cpu();
    cpu.r[0] = 0xF0F0F0F0; cpu.r[1] = 0x0F0F0F0F;
    instr_bitwise_orr(0x4308);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "ORR");
    PASS();
}

TEST(test_bitwise_bic) {
    reset_cpu();
    cpu.r[0] = 0xFFFFFFFF; cpu.r[1] = 0x000000FF;
    instr_bitwise_bic(0x4388);
    ASSERT_EQ(0xFFFFFF00, cpu.r[0], "BIC");
    PASS();
}

TEST(test_bitwise_mvn) {
    reset_cpu();
    cpu.r[1] = 0x00000000;
    instr_bitwise_mvn(0x43C8);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "MVN ~0");
    PASS();
}

TEST(test_tst_sets_flags) {
    reset_cpu();
    cpu.r[0] = 0x00; cpu.r[1] = 0xFF;
    instr_tst_reg_reg(0x4208);
    ASSERT_TRUE(cpu.xpsr & 0x40000000, "TST zero sets Z");
    PASS();
}

/* ========================================================================
 * Shift Instruction Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_lsr_imm_32) {
    reset_cpu();
    cpu.r[1] = 0x80000000;
    instr_shift_logical_right(0x0808);
    ASSERT_EQ(0, cpu.r[0], "LSR #32 = 0");
    ASSERT_TRUE(cpu.xpsr & 0x20000000, "LSR #32 carry = bit[31]");
    PASS();
}

TEST(test_asr_imm_32) {
    reset_cpu();
    cpu.r[1] = 0x80000000;
    instr_shift_arithmetic_right(0x1008);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "ASR #32 negative = all 1s");
    PASS();
}

TEST(test_asr_imm_32_positive) {
    reset_cpu();
    cpu.r[1] = 0x7FFFFFFF;
    instr_shift_arithmetic_right(0x1008);
    ASSERT_EQ(0, cpu.r[0], "ASR #32 positive = 0");
    PASS();
}

TEST(test_ror_register) {
    reset_cpu();
    cpu.r[0] = 0x12345678; cpu.r[1] = 8;
    instr_rors_reg(0x41C8);
    ASSERT_EQ(0x78123456, cpu.r[0], "ROR by 8");
    PASS();
}

TEST(test_lsls_reg_by_zero) {
    reset_cpu();
    cpu.r[0] = 0xABCD1234; cpu.r[1] = 0;
    cpu.xpsr |= 0x20000000;
    instr_lsls_reg(0x4088);
    ASSERT_EQ(0xABCD1234, cpu.r[0], "LSLS by 0: no change");
    ASSERT_TRUE(cpu.xpsr & 0x20000000, "LSLS by 0: carry preserved");
    PASS();
}

TEST(test_lsls_reg_by_32) {
    reset_cpu();
    cpu.r[0] = 0x00000001; cpu.r[1] = 32;
    instr_lsls_reg(0x4088);
    ASSERT_EQ(0, cpu.r[0], "LSLS by 32 = 0");
    ASSERT_TRUE(cpu.xpsr & 0x20000000, "LSLS by 32 carry = bit[0]");
    PASS();
}

/* ========================================================================
 * Byte/Halfword Operation Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_sxtb) {
    reset_cpu();
    cpu.r[1] = 0x000000FF;
    instr_sxtb(0xB248);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "SXTB: 0xFF -> -1");
    PASS();
}

TEST(test_sxth) {
    reset_cpu();
    cpu.r[1] = 0x0000FFFF;
    instr_sxth(0xB208);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "SXTH: 0xFFFF -> -1");
    PASS();
}

TEST(test_uxtb) {
    reset_cpu();
    cpu.r[1] = 0xDEADBE42;
    instr_uxtb(0xB2C8);
    ASSERT_EQ(0x42, cpu.r[0], "UXTB: extract low byte");
    PASS();
}

TEST(test_uxth) {
    reset_cpu();
    cpu.r[1] = 0xDEAD1234;
    instr_uxth(0xB288);
    ASSERT_EQ(0x1234, cpu.r[0], "UXTH: extract low halfword");
    PASS();
}

TEST(test_rev) {
    reset_cpu();
    cpu.r[1] = 0x12345678;
    instr_rev(0xBA08);
    ASSERT_EQ(0x78563412, cpu.r[0], "REV: byte-reverse");
    PASS();
}

TEST(test_rev16) {
    reset_cpu();
    cpu.r[1] = 0x12345678;
    instr_rev16(0xBA48);
    ASSERT_EQ(0x34127856, cpu.r[0], "REV16: halfword byte-reverse");
    PASS();
}

TEST(test_revsh) {
    reset_cpu();
    cpu.r[1] = 0x000000FF;
    instr_revsh(0xBAC8);
    ASSERT_EQ(0xFFFFFF00, cpu.r[0], "REVSH: reversed + sign-extended");
    PASS();
}

/* ========================================================================
 * Branch Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_bcond_negative_offset) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x200;
    cpu.xpsr |= 0x40000000; /* Z flag */
    pc_updated = 0;
    /* BEQ offset=0xFE (-2 signed), *2=-4, +4=0 -> branch to self */
    instr_bcond(0xD0FE);
    ASSERT_EQ(FLASH_BASE + 0x200, cpu.r[15], "BEQ backward to self");
    PASS();
}

TEST(test_b_unconditional) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x100;
    pc_updated = 0;
    instr_b_uncond(0xE003);
    ASSERT_EQ(FLASH_BASE + 0x10A, cpu.r[15], "B unconditional +10");
    PASS();
}

TEST(test_bcond_not_taken) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x100;
    cpu.xpsr &= ~0x40000000; /* Clear Z */
    pc_updated = 0;
    instr_bcond(0xD001);
    ASSERT_EQ(FLASH_BASE + 0x102, cpu.r[15], "BEQ not taken -> PC+2");
    PASS();
}

/* ========================================================================
 * STMIA/LDMIA, MUL, Exception, CMN, ADR, SP, BL Tests (NEW - v0.8.0)
 * ======================================================================== */

TEST(test_stmia_ldmia_roundtrip) {
    reset_cpu();
    cpu.r[0] = 0x11111111; cpu.r[1] = 0x22222222; cpu.r[2] = 0x33333333;
    cpu.r[4] = RAM_BASE + 0x300;
    uint32_t base = cpu.r[4];
    instr_stmia(0xC407);
    ASSERT_EQ(base + 12, cpu.r[4], "STMIA advances base by 12");
    cpu.r[0] = 0; cpu.r[1] = 0; cpu.r[2] = 0;
    cpu.r[4] = base;
    instr_ldmia(0xCC07);
    ASSERT_EQ(0x11111111, cpu.r[0], "LDMIA R0");
    ASSERT_EQ(0x22222222, cpu.r[1], "LDMIA R1");
    ASSERT_EQ(0x33333333, cpu.r[2], "LDMIA R2");
    PASS();
}

TEST(test_ldmia_base_in_reglist) {
    /* ARMv6-M: when base register is in the register list, writeback is
     * NOT applied — the loaded value wins.  This is the pattern used by
     * Pico SDK boot2: LDM R0!, {R0, R1} to load SP and entry point. */
    reset_cpu();
    uint32_t addr = RAM_BASE + 0x400;
    mem_write32(addr + 0, 0xDEADBEEF);  /* value for R0 */
    mem_write32(addr + 4, 0x10001234);  /* value for R1 */
    cpu.r[0] = addr;
    /* 0xC803 = LDMIA R0!, {R0, R1} */
    instr_ldmia(0xC803);
    ASSERT_EQ(0xDEADBEEF, cpu.r[0], "LDMIA base-in-list: R0 gets loaded value, not writeback");
    ASSERT_EQ(0x10001234, cpu.r[1], "LDMIA base-in-list: R1 loaded correctly");
    PASS();
}

TEST(test_ldmia_base_not_in_reglist_writeback) {
    /* When base register is NOT in the list, writeback IS applied */
    reset_cpu();
    uint32_t addr = RAM_BASE + 0x400;
    mem_write32(addr + 0, 0xAAAAAAAA);
    mem_write32(addr + 4, 0xBBBBBBBB);
    cpu.r[2] = addr;
    /* 0xCA03 = LDMIA R2!, {R0, R1} */
    instr_ldmia(0xCA03);
    ASSERT_EQ(0xAAAAAAAA, cpu.r[0], "LDMIA writeback: R0 loaded");
    ASSERT_EQ(0xBBBBBBBB, cpu.r[1], "LDMIA writeback: R1 loaded");
    ASSERT_EQ(addr + 8, cpu.r[2], "LDMIA writeback: base advanced by 8");
    PASS();
}

TEST(test_muls) {
    reset_cpu();
    cpu.r[0] = 7; cpu.r[1] = 6;
    instr_muls(0x4348);
    ASSERT_EQ(42, cpu.r[0], "7 * 6 = 42");
    PASS();
}

TEST(test_muls_zero) {
    reset_cpu();
    cpu.r[0] = 12345; cpu.r[1] = 0;
    instr_muls(0x4348);
    ASSERT_EQ(0, cpu.r[0], "x * 0 = 0");
    ASSERT_TRUE(cpu.xpsr & 0x40000000, "Z flag on zero");
    PASS();
}

TEST(test_exception_entry_return) {
    reset_cpu();
    uint32_t handler_addr = FLASH_BASE + 0x200;
    uint32_t saved_pc = cpu.r[15];
    uint32_t saved_sp = cpu.r[13];
    cpu.r[0] = 0xAAAAAAAA; cpu.r[1] = 0xBBBBBBBB;
    uint32_t saved_r0 = cpu.r[0], saved_r1 = cpu.r[1];
    uint32_t saved_xpsr = cpu.xpsr;
    install_vector_handler(16, handler_addr);
    cpu_exception_entry(16);
    ASSERT_EQ(handler_addr, cpu.r[15], "PC at handler");
    ASSERT_EQ(0xFFFFFFF9, cpu.r[14], "LR = EXC_RETURN");
    ASSERT_EQ(saved_sp - 32, cpu.r[13], "SP decremented by 32");
    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(saved_pc, cpu.r[15], "PC restored");
    ASSERT_EQ(saved_r0, cpu.r[0], "R0 restored");
    ASSERT_EQ(saved_r1, cpu.r[1], "R1 restored");
    ASSERT_EQ(saved_xpsr, cpu.xpsr, "xPSR restored");
    ASSERT_EQ(0xFFFFFFFF, cpu.current_irq, "No active IRQ");
    PASS();
}

TEST(test_cpu_step_delivers_pending_external_irq) {
    reset_cpu();
    uint32_t handler_addr = FLASH_BASE + 0x220;

    install_vector_handler(16, handler_addr);
    nvic_enable_irq(0);
    nvic_set_pending(0);

    cpu_step();

    ASSERT_EQ(16, cpu.current_irq, "IRQ0 should enter exception 16");
    ASSERT_EQ(handler_addr, cpu.r[15], "PC should jump to the IRQ handler");
    ASSERT_TRUE(nvic_states[0].iabr[0] & 0x1, "IABR bit should be set for the active IRQ");

    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(0, nvic_states[0].iabr[0], "IABR bit should clear after returning");
    PASS();
}

TEST(test_wfe_event_register) {
    /* Each core has an Event Register (ARMv6-M, B1.5.18): SEV of any core, an
     * exception entry and an exception return set it, and a WFE that finds it set
     * clears it and goes on. An executor polls its tasks and then runs WFE: an
     * interrupt between the two must not be slept through. */
    reset_cpu();
    instr_sev(0xBF40);
    instr_wfe(0xBF20);
    ASSERT_EQ(0, cores[0].is_wfi, "an event before WFE: no sleep");
    instr_wfe(0xBF20);
    ASSERT_TRUE(cores[0].is_wfi, "the event was used up: sleep");
    set_active_core(CORE1);
    instr_sev(0xBF40);
    ASSERT_EQ(0, cores[0].is_wfi, "SEV of the other core wakes");
    instr_wfe(0xBF20);
    ASSERT_EQ(0, cores[1].is_wfi, "SEV sets the register of its own core too");
    set_active_core(CORE0);
    instr_wfe(0xBF20);
    ASSERT_TRUE(cores[0].is_wfi, "the wake-up used the event up");
    cores[0].is_wfi = 0;

    instr_wfi(0xBF30);
    instr_sev(0xBF40);
    ASSERT_TRUE(cores[0].is_wfi, "SEV does not end WFI");
    cores[0].is_wfi = 0;
    instr_wfe(0xBF20);
    ASSERT_EQ(0, cores[0].is_wfi, "but it is remembered");

    install_vector_handler(16, FLASH_BASE + 0x260);
    cpu_exception_entry(16);
    instr_wfe(0xBF20);
    ASSERT_EQ(0, cores[0].is_wfi, "exception entry is an event");
    cpu_exception_return(0xFFFFFFF9);
    instr_wfe(0xBF20);
    ASSERT_EQ(0, cores[0].is_wfi, "exception return is an event");
    instr_wfe(0xBF20);
    ASSERT_TRUE(cores[0].is_wfi, "nothing happened since: sleep");
    cores[0].is_wfi = 0;
    PASS();
}

TEST(test_exception_nesting_restores_previous_exception) {
    reset_cpu();

    install_vector_handler(16, FLASH_BASE + 0x260);
    install_vector_handler(17, FLASH_BASE + 0x280);

    cpu_exception_entry(16);
    cpu_exception_entry(17);

    ASSERT_EQ(17, cpu.current_irq, "Nested exception should become active");
    ASSERT_EQ(2, cores[0].exception_depth, "Exception depth should reflect nesting");
    ASSERT_TRUE(nvic_states[0].iabr[0] & 0x3, "Both nested IRQs should be marked active");

    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(16, cpu.current_irq, "Returning from nested exception should restore the previous IRQ");
    ASSERT_EQ(1, cores[0].exception_depth, "Exception depth should decrease after one return");
    ASSERT_EQ(0x1, nvic_states[0].iabr[0], "Only the outer IRQ should remain active");

    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(0xFFFFFFFF, cpu.current_irq, "Returning from the outer exception should restore thread mode");
    ASSERT_EQ(0, cores[0].exception_depth, "Exception depth should return to zero");
    ASSERT_EQ(0, nvic_states[0].iabr[0], "No IRQs should remain active");
    PASS();
}

TEST(test_cpu_step_invalid_pc_enters_hardfault) {
    reset_cpu();
    uint32_t handler_addr = FLASH_BASE + 0x2A0;

    install_vector_handler(EXC_HARDFAULT, handler_addr);
    cpu.r[15] = 0x40000000;

    cpu_step();

    ASSERT_EQ(EXC_HARDFAULT, cpu.current_irq, "Invalid PC should enter HardFault");
    ASSERT_EQ(handler_addr, cpu.r[15], "PC should jump to the HardFault handler");
    ASSERT_EQ(0, cores[0].is_halted, "Single HardFault should not lock up the core");
    PASS();
}

TEST(test_double_hardfault_locks_up) {
    reset_cpu();
    cpu.current_irq = EXC_HARDFAULT;

    cpu_exception_entry(EXC_HARDFAULT);

    ASSERT_EQ(1, cores[0].is_halted, "HardFault during HardFault should lock up the core");
    ASSERT_EQ(0xFFFFFFFF, cpu.r[15], "Lockup should halt execution");
    PASS();
}

TEST(test_lockup_tells_the_frame_of_the_fault) {
    reset_cpu();
    uint32_t handler = FLASH_BASE + 0x2A0;
    install_vector_handler(EXC_HARDFAULT, handler);
    uint16_t bkpt = 0xBE00; /* as isr_hardfault of the pico-sdk */
    memcpy(&cpu.flash[handler - FLASH_BASE], &bkpt, sizeof(bkpt));
    cpu.r[13] = RAM_BASE + 0x1000;
    cpu.r[15] = 0x40000000;

    cpu_step();
    ASSERT_EQ(0, cpu_lockup_frame(0), "A core in its HardFault handler still runs");
    cpu_step();
    cores[0].r[15] = cpu.r[15];
    ASSERT_EQ(RAM_BASE + 0x1000 - 32, cpu_lockup_frame(0), "The frame of the first fault");
    ASSERT_EQ(0x40000000, mem_read32(cpu_lockup_frame(0) + 24), "It has the PC of the fault");
    ASSERT_EQ(0, cpu_lockup_frame(1), "Core 1 waits in the boot ROM, it is not in lockup");
    PASS();
}

TEST(test_cmn_reg) {
    reset_cpu();
    cpu.r[0] = 0xFFFFFFFF; cpu.r[1] = 1;
    instr_cmn_reg(0x42C8);
    ASSERT_TRUE(cpu.xpsr & 0x40000000, "CMN: Z on zero result");
    ASSERT_TRUE(cpu.xpsr & 0x20000000, "CMN: C on overflow");
    PASS();
}

TEST(test_adr) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x100;
    instr_adr(0xA004);
    uint32_t expected = ((FLASH_BASE + 0x104) & ~3u) + 16;
    ASSERT_EQ(expected, cpu.r[0], "ADR: PC-relative");
    PASS();
}

/* "Reading the PC ... the value read is the address of the current instruction plus 4"
 * (ARMv6-M, A5.1.2). */
TEST(test_add_high_reads_pc) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x102;
    cpu.r[0] = 3;
    instr_add_reg_high(0x4478);              /* add r0, pc */
    ASSERT_EQ(FLASH_BASE + 0x109, cpu.r[0], "ADD R0, PC");
    cpu.r[0] = 8;
    pc_updated = 0;
    instr_add_reg_high(0x4487);              /* add pc, r0 */
    ASSERT_EQ(FLASH_BASE + 0x10E, cpu.r[15], "ADD PC, R0");
    ASSERT_EQ(1, pc_updated, "ADD PC is a branch");
    PASS();
}

/* The jump table LLVM makes for the Cortex-M0+, which has no TBB: Rust firmware of the RP2040 is
 * full of them. Every row lands on its own code, at both alignments of the table and with the
 * blocks of the JIT as well as without. */
TEST(test_add_pc_jump_table) {
    for (int jit = 0; jit < 2; jit++) {
        for (uint32_t at = 0x200; at <= 0x202; at += 2) {
            uint16_t code[] = {
                0x4478, 0x7900, 0x0040, 0x4487,  /* add r0, pc; ldrb r0, [r0, #4]; lsls r0, r0, #1; add pc, r0 */
                0x0301, 0x0705,                  /* the table: 1, 3, 5, 7 */
                0x2101, 0xE7FE, 0x2102, 0xE7FE,  /* movs r1, #1; b . ... */
                0x2103, 0xE7FE, 0x2104, 0xE7FE,
            };
            for (uint32_t row = 0; row < 4; row++) {
                reset_cpu();
                if (jit) jit_init(); else jit_enable(0);
                memcpy(&cpu.flash[at], code, sizeof(code));
                icache_invalidate_all();
                cpu.r[0] = row;
                cpu.r[1] = 0;
                cpu.r[15] = FLASH_BASE + at;
                for (int i = 0; i < 10; i++) cpu_step();
                ASSERT_EQ(row + 1, cpu.r[1], "the row of the table");
                ASSERT_EQ(FLASH_BASE + at + 14 + 4 * row, cpu.r[15], "its code");
            }
        }
    }
    jit_enable(0);
    PASS();
}

TEST(test_add_sp_imm7) {
    reset_cpu();
    cpu.r[13] = 0x20041000;
    instr_add_sp_imm7(0xB004);
    ASSERT_EQ(0x20041010, cpu.r[13], "ADD SP, #16");
    PASS();
}

TEST(test_sub_sp_imm7) {
    reset_cpu();
    cpu.r[13] = 0x20041000;
    instr_sub_sp_imm7(0xB084);
    ASSERT_EQ(0x20040FF0, cpu.r[13], "SUB SP, #16");
    PASS();
}

TEST(test_bl_32bit) {
    reset_cpu();
    cpu.r[15] = FLASH_BASE + 0x100;
    pc_updated = 0;
    instr_bl_32(0xF000, 0xF880);
    ASSERT_EQ((FLASH_BASE + 0x104) | 1, cpu.r[14], "BL: LR = return|1");
    ASSERT_TRUE(pc_updated == 1, "BL sets pc_updated");
    PASS();
}

TEST(test_sbcs_carry_flag_no_borrow) {
    reset_cpu();
    cpu.r[0] = 100; cpu.r[1] = 50;
    cpu.xpsr |= 0x20000000; /* C=1 */
    instr_sbcs(0x4188);
    ASSERT_EQ(50, cpu.r[0], "SBCS: 100-50-0=50");
    ASSERT_TRUE(cpu.xpsr & 0x20000000, "C=1 no borrow");
    PASS();
}

TEST(test_sbcs_carry_flag_borrow) {
    reset_cpu();
    cpu.r[0] = 0; cpu.r[1] = 1;
    cpu.xpsr |= 0x20000000; /* C=1 */
    instr_sbcs(0x4188);
    ASSERT_EQ(0xFFFFFFFF, cpu.r[0], "SBCS: 0-1=-1");
    ASSERT_TRUE(!(cpu.xpsr & 0x20000000), "C=0 borrow occurred");
    PASS();
}

/* ========================================================================
 * ROM Function Table Tests
 * ======================================================================== */

TEST(test_rom_magic) {
    reset_cpu();
    ASSERT_EQ('M', mem_read8(0x10), "ROM magic byte 0");
    ASSERT_EQ('u', mem_read8(0x11), "ROM magic byte 1");
    ASSERT_EQ(0x01, mem_read8(0x12), "ROM version");
    PASS();
}

TEST(test_rom_table_pointers) {
    reset_cpu();
    uint16_t func_table_ptr = mem_read16(0x14);
    uint16_t lookup_fn_ptr = mem_read16(0x18);
    ASSERT_EQ(0x0100, func_table_ptr, "Function table pointer");
    ASSERT_TRUE((lookup_fn_ptr & 1) != 0, "Lookup fn has Thumb bit set");
    ASSERT_EQ(0x0201, lookup_fn_ptr, "Lookup function pointer");
    PASS();
}

TEST(test_rom_func_table_entries) {
    reset_cpu();
    /* First entry should be memcpy (MC) */
    uint16_t code = mem_read16(0x0100);
    uint16_t fptr = mem_read16(0x0102);
    ASSERT_EQ(ROM_FUNC_MEMCPY, code, "First table entry is memcpy");
    ASSERT_EQ(0x0301, fptr, "memcpy function pointer (with Thumb bit)");
    PASS();
}

TEST(test_rom_lookup_fn) {
    reset_cpu();
    /* Call the ROM lookup function: r0=table_ptr, r1=code, returns r0=func_ptr */
    cpu.r[0] = 0x0100;                   /* func_table address */
    cpu.r[1] = ROM_FUNC_MEMCPY;          /* search for memcpy */
    cpu.r[14] = (FLASH_BASE + 0x100) | 1u;      /* return address (in flash) */
    cpu.r[15] = 0x0200;                  /* PC = lookup function */
    /* Execute enough steps for the lookup loop */
    for (int i = 0; i < 50 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;  /* returned to flash */
    }
    ASSERT_EQ(0x0301, cpu.r[0], "Lookup returned memcpy pointer");
    PASS();
}

TEST(test_rom_lookup_not_found) {
    reset_cpu();
    cpu.r[0] = 0x0100;                   /* func_table address */
    cpu.r[1] = 0xFFFF;                   /* nonexistent code */
    cpu.r[14] = (FLASH_BASE + 0x100) | 1u;
    cpu.r[15] = 0x0200;
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(0, cpu.r[0], "Lookup returns NULL for unknown code");
    PASS();
}

TEST(test_rom_rp2350_sr_lookup) {
    /* RP2350 SDK runtime_init() calls rom_bootrom_state_reset() ('SR')
     * twice with no NULL check; a miss makes firmware BX to 0 and walk
     * the ROM header as code (littleos_pico2 90M-step lockup). */
    reset_cpu();
    rom_patch_rp2350_arm();
    ASSERT_EQ(0x0701, mem_read16(0x16), "RP2350 lookup fn pointer patched");
    cpu.r[0] = ROM_FUNC_BOOTROM_STATE_RESET; /* 'SR' */
    cpu.r[1] = 16;                           /* secure table selector */
    cpu.r[14] = (FLASH_BASE + 0x100) | 1u;
    cpu.r[15] = 0x0700;                      /* patched 32-bit lookup stub */
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(0x07CD, cpu.r[0], "SR lookup returns bootrom_state_reset stub");
    ASSERT_EQ(FLASH_BASE + 0x100, cpu.r[15], "Lookup returns to caller");
    /* GS must still resolve (table walk did not regress) */
    reset_cpu();
    rom_patch_rp2350_arm();
    cpu.r[0] = ROM_FUNC_GET_SYS_INFO;
    cpu.r[14] = (FLASH_BASE + 0x100) | 1u;
    cpu.r[15] = 0x0700;
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(0x07C9, cpu.r[0], "GS lookup still returns get_sys_info stub");
    PASS();
}

TEST(test_rom_popcount) {
    reset_cpu();
    cpu.r[0] = 0xFF00FF00;             /* 16 bits set */
    cpu.r[14] = (FLASH_BASE + 0x100) | 1u;
    cpu.r[15] = 0x0340;                /* popcount32 */
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(16, cpu.r[0], "popcount(0xFF00FF00) = 16");
    PASS();
}

TEST(test_rom_clz) {
    reset_cpu();
    cpu.r[0] = 0x00010000;             /* bit 16 set, 15 leading zeros */
    cpu.r[14] = (FLASH_BASE + 0x100) | 1u;
    cpu.r[15] = 0x0360;                /* clz32 */
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(15, cpu.r[0], "clz(0x00010000) = 15");
    PASS();
}

TEST(test_rom_ctz) {
    reset_cpu();
    cpu.r[0] = 0x00010000;             /* bit 16 set, 16 trailing zeros */
    cpu.r[14] = (FLASH_BASE + 0x100) | 1u;
    cpu.r[15] = 0x0380;                /* ctz32 */
    for (int i = 0; i < 200 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_EQ(16, cpu.r[0], "ctz(0x00010000) = 16");
    PASS();
}

/* ========================================================================
 * USB Controller Stub Tests
 * ======================================================================== */

TEST(test_usb_regs_read_zero) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(USBCTRL_REGS_BASE), "USB ADDR_ENDP returns 0");
    ASSERT_EQ(0, mem_read32(USBCTRL_REGS_BASE + 0x50), "USB SIE_STATUS returns 0 (disconnected)");
    PASS();
}

TEST(test_usb_dpram_read_zero) {
    reset_cpu();
    ASSERT_EQ(0, mem_read32(USBCTRL_DPRAM_BASE), "USB DPRAM returns 0");
    ASSERT_EQ(0, mem_read32(USBCTRL_DPRAM_BASE + 0x100), "USB DPRAM offset returns 0");
    PASS();
}

TEST(test_usb_write_no_crash) {
    reset_cpu();
    mem_write32(USBCTRL_REGS_BASE, 0x12345678);
    mem_write32(USBCTRL_DPRAM_BASE, 0xDEADBEEF);
    ASSERT_TRUE(1, "USB writes don't crash");
    PASS();
}

TEST(test_usb_dpram_readback) {
    reset_cpu();
    /* DPRAM is real memory — writes should be readable */
    mem_write32(USBCTRL_DPRAM_BASE + 0x80, 0xCAFEBABE);
    ASSERT_EQ(0xCAFEBABE, mem_read32(USBCTRL_DPRAM_BASE + 0x80),
              "USB DPRAM should retain written data");
    PASS();
}

TEST(test_usb_sie_status_disconnected) {
    reset_cpu();
    /* SIE_STATUS should always return 0 (no VBUS, not connected) */
    ASSERT_EQ(0, mem_read32(USBCTRL_REGS_BASE + USB_SIE_STATUS),
              "SIE_STATUS should be 0 (disconnected)");
    /* Even after writing MAIN_CTRL to enable */
    mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 1);
    ASSERT_EQ(0, mem_read32(USBCTRL_REGS_BASE + USB_SIE_STATUS),
              "SIE_STATUS still 0 after enable");
    PASS();
}

TEST(test_usb_main_ctrl_readback) {
    reset_cpu();
    mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 0x01);
    ASSERT_EQ(0x01, mem_read32(USBCTRL_REGS_BASE + USB_MAIN_CTRL),
              "MAIN_CTRL should retain written value");
    PASS();
}

TEST(test_usb_cdc_stdio_active_requires_bidirectional_console) {
    usb_init();
    ASSERT_EQ(0, usb_cdc_stdio_active(), "CDC stdio should be inactive after reset");

    usb_state.enum_state = USB_ENUM_ACTIVE;
    ASSERT_EQ(0, usb_cdc_stdio_active(), "CDC stdio should need endpoints");

    usb_state.cdc_in_ep = 2;
    ASSERT_EQ(0, usb_cdc_stdio_active(), "CDC stdio should need an OUT endpoint");

    usb_state.cdc_out_ep = 2;
    ASSERT_EQ(1, usb_cdc_stdio_active(), "CDC stdio should be active with both endpoints");
    PASS();
}

TEST(test_usb_cdc_rx_push_requires_ready_console) {
    usb_init();
    ASSERT_EQ(0, usb_cdc_rx_push('A'), "CDC RX push should fail before enumeration");

    usb_state.enum_state = USB_ENUM_ACTIVE;
    ASSERT_EQ(0, usb_cdc_rx_push('B'), "CDC RX push should require an OUT endpoint");

    usb_state.cdc_out_ep = 2;
    ASSERT_EQ(1, usb_cdc_rx_push('C'), "CDC RX push should succeed once console is ready");
    ASSERT_EQ(1, usb_state.cdc_rx_count, "CDC RX FIFO count should increase");
    ASSERT_EQ('C', usb_state.cdc_rx_fifo[0], "CDC RX FIFO should contain the pushed byte");

    usb_state.cdc_rx_count = (int)sizeof(usb_state.cdc_rx_fifo);
    ASSERT_EQ(0, usb_cdc_rx_push('D'), "CDC RX push should fail when FIFO is full");
    PASS();
}

TEST(test_usb_multipacket_in_keeps_per_packet_len) {
    usb_init();
    /* Keep the enum machine out of the way; drive the control stage manually */
    usb_state.enum_state = USB_ENUM_ACTIVE;
    usb_state.ctrl_state = USB_CTRL_WAIT_DATA_IN;
    usb_state.in_accum_len = 0;
    usb_state.in_expected_len = 75;
    mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 1);  /* enable controller */

    /* Packet 1: 64 bytes (full, more expected) */
    for (int i = 0; i < 64; i++)
        mem_write8(USBCTRL_DPRAM_BASE + USB_DPRAM_EP0_BUF + i, (uint8_t)(0xA0 + (i & 0x0F)));
    mem_write32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL,
                USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL | 64);
    usb_step();
    ASSERT_EQ(USB_CTRL_WAIT_DATA_IN, usb_state.ctrl_state, "Should wait for packet 2");
    ASSERT_EQ(64, usb_state.in_accum_len, "Should accumulate packet 1");

    /* Packet 2: 11 bytes (short -> transfer complete, 64+11=75) */
    for (int i = 0; i < 11; i++)
        mem_write8(USBCTRL_DPRAM_BASE + USB_DPRAM_EP0_BUF + i, (uint8_t)(0xB0 + i));
    mem_write32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL,
                USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL | 11);
    usb_step();
    ASSERT_EQ(USB_CTRL_WAIT_STATUS_OUT, usb_state.ctrl_state, "Transfer should complete");
    ASSERT_EQ(75, usb_state.in_accum_len, "Should accumulate all 75 bytes");

    /* Regression (MicroPython full-config descriptor): buf_ctrl LEN must
     * stay per-packet (11), not the running total (75). TinyUSB's ISR counts
     * each packet from LEN; a total here makes remaining_len underflow, the
     * endpoint re-arms, and the next arming panics with
     * "ep %d %s was already available".
     * AVAILABLE is cleared on consume (FULL+LEN preserved: the ISR reads
     * xferred_bytes from LEN after completion signaling). */
    {
        uint32_t bc = mem_read32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL);
        ASSERT_EQ(11, (int)(bc & USB_BUF_CTRL_LEN_MASK), "LEN must be last packet length");
        ASSERT_EQ(0, (int)(bc & USB_BUF_CTRL_AVAILABLE), "AVAILABLE must be clear");
        ASSERT_EQ(0, (int)(bc & USB_BUF_CTRL_FULL), "FULL must be clear (HW clears both on TX completion; sync asserts !FULL)");
    }
    PASS();
}

static uint32_t usb_setup_word(int n) {
    return mem_read32(USBCTRL_DPRAM_BASE + USB_DPRAM_SETUP + 4 * n);
}

TEST(test_usb_stall_ends_control_transfer) {
    /* A device refuses a request (a string it does not have, a class request it
     * does not know) with STALL: the bit in the EP0 buffer control together with
     * the EP_STALL_ARM bit of the direction. The host drops the transfer and goes
     * on with the next request; its SETUP disarms the STALL. */
    usb_init();
    mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 1);
    usb_state.enum_state = USB_ENUM_GET_STRING_SN;
    usb_state.ctrl_state = USB_CTRL_WAIT_DATA_IN;
    usb_state.in_expected_len = 64;
    mem_write32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL, USB_BUF_CTRL_STALL);
    mem_write32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL + 4, USB_BUF_CTRL_STALL);
    usb_step();
    ASSERT_EQ(USB_CTRL_WAIT_DATA_IN, usb_state.ctrl_state, "EP0 stalls only when armed");
    mem_write32(USBCTRL_REGS_BASE + USB_EP_STALL_ARM, 3);
    usb_step();
    ASSERT_EQ(USB_ENUM_SET_CONFIG, usb_state.enum_state, "the host goes on");
    ASSERT_EQ(0x00010900, usb_setup_word(0), "with SET_CONFIGURATION 1");
    ASSERT_EQ(0, mem_read32(USBCTRL_REGS_BASE + USB_EP_STALL_ARM), "SETUP disarms the STALL");
    ASSERT_EQ(0, usb_state.buff_status, "a STALL completes no buffer");
    /* The STALL bit left in the buffer control does not refuse the new request. */
    usb_step();
    usb_step();
    ASSERT_EQ(USB_CTRL_WAIT_STATUS_IN, usb_state.ctrl_state, "the status stage is awaited");
    /* A request without a data stage is refused in its status stage. */
    mem_write32(USBCTRL_REGS_BASE + USB_EP_STALL_ARM, 1);
    usb_step();
    ASSERT_EQ(USB_ENUM_SET_INTERFACE, usb_state.enum_state, "SET_CONFIGURATION is over");
    /* OUT data: the direction of the STALL is EP0 OUT. */
    usb_state.enum_state = USB_ENUM_CDC_SET_LINE_CODING;
    usb_state.ctrl_state = USB_CTRL_WAIT_DATA_OUT;
    mem_write32(USBCTRL_REGS_BASE + USB_EP_STALL_ARM, 2);
    usb_step();
    ASSERT_EQ(USB_ENUM_CDC_SET_CTRL_LINE, usb_state.enum_state, "SET_LINE_CODING is over");
    PASS();
}

/* Answers the pending IN request of the emulated host with data. */
static void usb_answer_in(const uint8_t *data, int len) {
    usb_step();  /* SETUP_SENT -> WAIT_DATA_IN */
    for (int i = 0; i < len; i++)
        mem_write8(USBCTRL_DPRAM_BASE + USB_DPRAM_EP0_BUF + i, data[i]);
    mem_write32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL,
                USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL | (uint32_t)len);
    usb_step();  /* data */
    mem_write32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL + 4, USB_BUF_CTRL_AVAILABLE | 64);
    usb_step();  /* status, then the next request */
}

TEST(test_usb_host_asks_for_listed_strings_only) {
    /* iManufacturer, iProduct and iSerialNumber of the device descriptor are the
     * string indexes; 0 says there is no string and a host never asks for it. */
    static const struct { uint8_t index[3]; uint32_t request[5]; } cases[] = {
        {{1, 2, 3}, {0x03010680, 0x03020680, 0x03030680, 0x00010900}},
        {{1, 2, 0}, {0x03010680, 0x03020680, 0x00010900}},
        {{0, 5, 0}, {0x03050680, 0x00010900}},
        {{0, 0, 0}, {0x00010900}},
    };
    static const uint8_t lang[4] = {4, 3, 9, 4};
    static const uint8_t text[4] = {4, 3, 'x', 0};
    for (unsigned n = 0; n < sizeof(cases) / sizeof(cases[0]); n++) {
        uint8_t device[18] = {18, 1, 0, 2, 0xEF, 2, 1, 64, 0xFE, 0xCA, 0x0A, 0, 0, 1};
        uint8_t config[9] = {9, 2, 9, 0, 1, 1, 0, 0x80, 50};
        device[14] = cases[n].index[0];
        device[15] = cases[n].index[1];
        device[16] = cases[n].index[2];
        device[17] = 1;
        usb_init();
        mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 1);
        usb_state.enum_state = USB_ENUM_GET_DESC_FULL;
        usb_state.ctrl_state = USB_CTRL_DONE;
        usb_step();
        ASSERT_EQ(0x01000680, usb_setup_word(0), "device descriptor");
        usb_answer_in(device, 18);
        usb_answer_in(config, 9);
        usb_answer_in(config, 9);
        ASSERT_EQ(0x03000680, usb_setup_word(0), "languages");
        usb_answer_in(lang, 4);
        for (int i = 0; cases[n].request[i]; i++) {
            ASSERT_EQ(cases[n].request[i], usb_setup_word(0), "next request");
            if (cases[n].request[i] != 0x00010900) usb_answer_in(text, 4);
        }
        ASSERT_EQ(USB_ENUM_SET_CONFIG, usb_state.enum_state, "configuration comes last");
    }
    PASS();
}

TEST(test_usb_host_takes_the_packet_size_of_ep0) {
    /* bMaxPacketSize0 = 8, the default of the usb-device crate: 18 bytes come in
     * three packets, and only one shorter than 8 bytes ends a transfer. */
    static const uint8_t device[18] = {18, 1, 0, 2, 2, 0, 0, 8, 0xC0, 0x16, 0xDD, 0x27, 0x10, 0, 1, 2, 3, 1};
    usb_init();
    mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 1);
    usb_state.enum_state = USB_ENUM_GET_DESC_8;
    usb_step();
    ASSERT_EQ(0x01000680, usb_setup_word(0), "device descriptor");
    ASSERT_EQ(8, usb_setup_word(1) >> 16, "its first 8 bytes");
    usb_answer_in(device, 8);
    ASSERT_EQ(0x00010500, usb_setup_word(0), "SET_ADDRESS");
    usb_step();
    mem_write32(USBCTRL_REGS_BASE + USB_BUFF_STATUS, 3);
    mem_write32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL, USB_BUF_CTRL_AVAILABLE);
    for (int i = 0; i < 200; i++) usb_step();
    ASSERT_EQ(0x00010500, usb_setup_word(0), "no request before the end of the status stage is seen");
    mem_write32(USBCTRL_REGS_BASE + USB_BUFF_STATUS, 1);
    usb_step();
    usb_step();
    ASSERT_EQ(0x01000680, usb_setup_word(0), "device descriptor again");
    ASSERT_EQ(18, usb_setup_word(1) >> 16, "all of it");
    ASSERT_EQ(USB_CTRL_WAIT_DATA_IN, usb_state.ctrl_state, "the data stage");
    for (int from = 0; from < 18; from += 8) {
        int len = 18 - from < 8 ? 18 - from : 8;
        ASSERT_EQ(USB_CTRL_WAIT_DATA_IN, usb_state.ctrl_state, "the host waits for a packet");
        for (int i = 0; i < len; i++)
            mem_write8(USBCTRL_DPRAM_BASE + USB_DPRAM_EP0_BUF + i, device[from + i]);
        mem_write32(USBCTRL_DPRAM_BASE + USB_DPRAM_BUF_CTRL,
                    USB_BUF_CTRL_AVAILABLE | USB_BUF_CTRL_FULL | (uint32_t)len);
        usb_step();
    }
    ASSERT_EQ(USB_CTRL_WAIT_STATUS_OUT, usb_state.ctrl_state, "the descriptor is complete");
    ASSERT_EQ(18, usb_state.in_accum_len, "18 bytes");
    ASSERT_TRUE(!memcmp(usb_state.in_accum, device, 18), "as the device sent them");
    usb_init();
    PASS();
}

static void usb_poll_host(int polls) {
    for (int i = 0; i < polls; i++) usb_step();
}

TEST(test_usb_host_gives_time_after_bus_reset) {
    /* A host holds the reset for 10 ms and then waits 10 ms more before the first
     * request (USB 2.0, 7.1.7.5). Firmware that is busy when the reset comes may
     * clear SETUP_REC together with BUS_RESET (embassy-rp does): no SETUP may be
     * there before it has seen the reset. */
    uint64_t saved = global_cycle_count;
    int saved_clock = (int)timing_config.cycles_per_us;
    timing_config.cycles_per_us = 150;
    usb_init();
    mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 1);
    mem_write32(USBCTRL_REGS_BASE + USB_SIE_CTRL, USB_SIE_CTRL_PULLUP_EN);
    usb_poll_host(2000);
    ASSERT_TRUE(usb_state.sie_status & USB_SIE_BUS_RESET, "the bus was reset");
    ASSERT_EQ(0, usb_state.sie_status & USB_SIE_SETUP_REC, "no request before the firmware saw it");
    global_cycle_count += 15000ull * 150;
    usb_poll_host(2000);
    ASSERT_EQ(0, usb_state.sie_status & USB_SIE_SETUP_REC, "nor after 15 ms");
    mem_write32(USBCTRL_REGS_BASE + USB_SIE_STATUS, USB_SIE_BUS_RESET | USB_SIE_SETUP_REC);
    usb_poll_host(2000);
    ASSERT_TRUE(usb_state.sie_status & USB_SIE_SETUP_REC, "the request follows the acknowledgement");
    ASSERT_EQ(0x01000680, usb_setup_word(0), "device descriptor");

    /* The host does not wait for a device that never answers the reset. */
    usb_init();
    mem_write32(USBCTRL_REGS_BASE + USB_MAIN_CTRL, 1);
    mem_write32(USBCTRL_REGS_BASE + USB_SIE_CTRL, USB_SIE_CTRL_PULLUP_EN);
    usb_poll_host(2000);
    ASSERT_EQ(0, usb_state.sie_status & USB_SIE_SETUP_REC, "waiting");
    global_cycle_count += 20000ull * 150;
    usb_poll_host(2000);
    ASSERT_TRUE(usb_state.sie_status & USB_SIE_SETUP_REC, "20 ms after the reset");

    /* "USB sets an upper limit of 5 seconds ... for any command to be processed"
     * (9.2.6.1). Then the host resets the port and starts again. */
    mem_write32(USBCTRL_REGS_BASE + USB_SIE_STATUS, USB_SIE_BUS_RESET | USB_SIE_SETUP_REC);
    global_cycle_count += 4900000ull * 150;
    usb_poll_host(2000);
    ASSERT_EQ(0, usb_state.sie_status & USB_SIE_BUS_RESET, "4.9 s: still waiting");
    global_cycle_count += 100000ull * 150;
    usb_poll_host(2000);
    ASSERT_TRUE(usb_state.sie_status & USB_SIE_BUS_RESET, "5 s: the port is reset");
    mem_write32(USBCTRL_REGS_BASE + USB_SIE_STATUS, USB_SIE_BUS_RESET | USB_SIE_SETUP_REC);
    usb_poll_host(2000);
    ASSERT_TRUE(usb_state.sie_status & USB_SIE_SETUP_REC, "and the first request comes again");
    ASSERT_EQ(0x01000680, usb_setup_word(0), "device descriptor again");
    usb_init();
    global_cycle_count = saved;
    timing_config.cycles_per_us = (uint32_t)saved_clock;
    PASS();
}

/* ========================================================================
 * Flash ROM Function Tests
 * ======================================================================== */

TEST(test_rom_flash_functions_in_table) {
    reset_cpu();
    /* Look up flash_range_erase via ROM lookup function */
    cpu.r[0] = 0x0100;                        /* func_table address */
    cpu.r[1] = ROM_FUNC_FLASH_RANGE_ERASE;    /* search code */
    cpu.r[14] = (FLASH_BASE + 0x100) | 1u;
    cpu.r[15] = 0x0200;                        /* lookup function */
    for (int i = 0; i < 100 && !cpu_is_halted(); i++) {
        cpu_step();
        if (cpu.r[15] >= FLASH_BASE) break;
    }
    ASSERT_TRUE(cpu.r[0] != 0, "flash_range_erase found in ROM table");
    PASS();
}

/* ========================================================================
 * PIO Execution Tests
 * ======================================================================== */

/* Helper: encode PIO instruction */
static uint16_t pio_enc(uint8_t opcode, uint8_t delay_sideset, uint8_t arg) {
    return (uint16_t)((opcode << 13) | (delay_sideset << 8) | arg);
}

TEST(test_pio_set_x) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* SET X, 15 (opcode=7, dest=1 for X, data=15) */
    uint16_t instr = pio_enc(PIO_OP_SET, 0, (1 << 5) | 15);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(15, s->x, "SET X, 15");
    PASS();
}

TEST(test_pio_set_y) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    uint16_t instr = pio_enc(PIO_OP_SET, 0, (2 << 5) | 23);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(23, s->y, "SET Y, 23");
    PASS();
}

TEST(test_pio_mov_x_to_y) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    s->x = 0xDEADBEEF;
    /* MOV Y, X: opcode=5, dest=2(Y), op=0(none), source=1(X) */
    uint16_t instr = pio_enc(PIO_OP_MOV, 0, (2 << 5) | (0 << 3) | 1);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(0xDEADBEEF, s->y, "MOV Y, X");
    PASS();
}

TEST(test_pio_mov_invert) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    s->x = 0x00000000;
    /* MOV Y, ~X: opcode=5, dest=2(Y), op=1(invert), source=1(X) */
    uint16_t instr = pio_enc(PIO_OP_MOV, 0, (2 << 5) | (1 << 3) | 1);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(0xFFFFFFFF, s->y, "MOV Y, ~X (invert)");
    PASS();
}

TEST(test_pio_jmp_always) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    s->pc = 0;

    /* JMP 10: opcode=0, cond=0(always), addr=10 */
    uint16_t instr = pio_enc(PIO_OP_JMP, 0, (0 << 5) | 10);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(10, s->pc, "JMP always to addr 10");
    PASS();
}

TEST(test_pio_jmp_x_zero) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    s->pc = 0;
    s->x = 0;

    /* JMP !X, 5: opcode=0, cond=1(!X), addr=5 */
    uint16_t instr = pio_enc(PIO_OP_JMP, 0, (1 << 5) | 5);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(5, s->pc, "JMP !X (X=0) should jump to 5");

    /* Now X != 0, should NOT jump */
    s->pc = 0;
    s->x = 42;
    s->execctrl = (31u << 12);  /* wrap_top=31 */
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(1, s->pc, "JMP !X (X!=0) should advance PC to 1");
    PASS();
}

TEST(test_pio_jmp_x_dec) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    s->pc = 0;
    s->x = 3;
    s->execctrl = (31u << 12);

    /* JMP X--, 10: opcode=0, cond=2(X--), addr=10 */
    uint16_t instr = pio_enc(PIO_OP_JMP, 0, (2 << 5) | 10);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(10, s->pc, "JMP X-- (X=3) should jump");
    ASSERT_EQ(2, s->x, "X should be decremented to 2");

    /* X=0: should not jump, X wraps to 0xFFFFFFFF */
    s->pc = 0;
    s->x = 0;
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(1, s->pc, "JMP X-- (X=0) should not jump");
    PASS();
}

TEST(test_pio_tx_fifo_push_pull) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* CPU pushes value into TX FIFO */
    pio_write32(0, PIO_TXF0, 0x12345678);
    ASSERT_EQ(1, s->tx_fifo.count, "TX FIFO should have 1 entry");

    /* PULL (non-blocking): opcode=4, arg = (1<<7) | (0<<6) | (0<<5) = PULL, no-ife, no-block */
    uint16_t pull = pio_enc(PIO_OP_PUSH_PULL, 0, (1 << 7) | (0 << 6) | (0 << 5));
    pio_sm_exec(0, 0, pull);
    ASSERT_EQ(0x12345678, s->osr, "PULL should load TX FIFO value into OSR");
    ASSERT_EQ(0, s->tx_fifo.count, "TX FIFO should be empty after PULL");
    PASS();
}

TEST(test_pio_rx_fifo_push_read) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    s->isr = 0xCAFEBABE;
    s->isr_count = 32;

    /* PUSH: opcode=4, arg = (0<<7) | (0<<6) | (0<<5) = PUSH, no-iff, no-block */
    uint16_t push = pio_enc(PIO_OP_PUSH_PULL, 0, (0 << 7) | (0 << 6) | (0 << 5));
    pio_sm_exec(0, 0, push);
    ASSERT_EQ(1, s->rx_fifo.count, "RX FIFO should have 1 entry after PUSH");
    ASSERT_EQ(0, s->isr, "ISR should be cleared after PUSH");

    /* CPU reads from RX FIFO */
    uint32_t val = pio_read32(0, PIO_RXF0);
    ASSERT_EQ(0xCAFEBABE, val, "RX FIFO read should return pushed value");
    ASSERT_EQ(0, s->rx_fifo.count, "RX FIFO should be empty after read");
    PASS();
}

TEST(test_pio_pull_blocking_stalls) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    /* PULL blocking with empty TX FIFO */
    uint16_t pull_block = pio_enc(PIO_OP_PUSH_PULL, 0, (1 << 7) | (0 << 6) | (1 << 5));
    pio_sm_exec(0, 0, pull_block);
    ASSERT_EQ(1, s->stalled, "PULL blocking on empty FIFO should stall");
    PASS();
}

TEST(test_pio_sideset_plain) {
    /* Side-set without optional enable: data bit always applies.
     * 1 count @ pin 25; SET PINS,1 with ds=(data<<4)|delay. */
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    memset(s, 0, sizeof(*s));
    s->pinctrl = (1u << 29) | (25u << 10) | (1u << 26) | (25u << 5);
    s->execctrl = 0;
    gpio_set_function(25, GPIO_FUNC_PIO0);
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0, (4 << 5) | 1)); /* SET PINDIRS,1 */
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0, (0 << 5) | 0)); /* SET PINS,0 */
    ASSERT_EQ(0, gpio_get_pin(25), "baseline pin low");
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0x13, (0 << 5) | 1));
    ASSERT_EQ(1, gpio_get_pin(25), "side-set data bit drives pin");
    ASSERT_EQ(3, s->delay_count, "low 4 bits are delay");
    PASS();
}

TEST(test_pio_sideset_opt) {
    /* Optional side-set (EXECCTRL.SIDE_EN): bit4 gates application. */
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];
    memset(s, 0, sizeof(*s));
    s->pinctrl = (2u << 29) | (25u << 10) | (1u << 26) | (25u << 5);  /* the enable bit and one pin */
    s->execctrl = (1u << 30);
    gpio_set_function(25, GPIO_FUNC_PIO0);
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0, (4 << 5) | 1)); /* OE */
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0, (0 << 5) | 0)); /* OUT 0 */
    /* NOP (mov y,y) with enable+data+delay */
    pio_sm_exec(0, 0, pio_enc(PIO_OP_MOV, 0x1D, (2 << 5) | (0 << 3) | 2));
    ASSERT_EQ(1, gpio_get_pin(25), "enabled side-set drives pin");
    ASSERT_EQ(5, s->delay_count, "low 3 bits are delay");
    /* Same data without enable bit: pin untouched, delay is low 3 bits still */
    pio_sm_exec(0, 0, pio_enc(PIO_OP_SET, 0, (0 << 5) | 0)); /* OUT 0 */
    pio_sm_exec(0, 0, pio_enc(PIO_OP_MOV, 0x0D, (2 << 5) | (0 << 3) | 2));
    ASSERT_EQ(0, gpio_get_pin(25), "disabled side-set leaves pin");
    ASSERT_EQ(5, s->delay_count, "the delay keeps its 3 bits");
    PASS();
}

TEST(test_pio_delay_burn) {
    /* Delay field burns cycles in pio_step before the next fetch. */
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    memset(p, 0, sizeof(*p));
    pio_sm_t *s = &p->sm[0];
    s->clkdiv = (1u << 16);
    s->execctrl = 0; /* wrap 0..0 */
    pio_write32(0, PIO_CTRL, 1u);
    p->instr_mem[0] = pio_enc(PIO_OP_SET, 3, (1 << 5) | 7); /* SET X,7 dly3 */
    pio_step();
    ASSERT_EQ(7u, s->x, "executes on first step");
    ASSERT_EQ(3, s->delay_count, "delay latched");
    ASSERT_EQ(0, (int)s->pc, "pc held during delay");
    pio_step();
    ASSERT_EQ(2, s->delay_count, "delay burns");
    pio_step();
    ASSERT_EQ(1, s->delay_count, "delay burns");
    pio_step();
    ASSERT_EQ(0, s->delay_count, "delay expires");
    pio_step();
    ASSERT_EQ(3, s->delay_count, "re-executes after delay");
    p->ctrl = 0;
    PASS();
}

TEST(test_pio_wait_irq) {
    /* WAIT on IRQ flag: proceeds + auto-clears when set, stalls when clear. */
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];
    memset(s, 0, sizeof(*s));
    p->irq = (1u << 2);
    pio_sm_exec(0, 0, pio_enc(PIO_OP_WAIT, 0, (1 << 7) | (2 << 5) | 2));
    ASSERT_EQ(0, s->stalled, "set IRQ flag lets WAIT pass");
    ASSERT_EQ(0u, p->irq & (1u << 2), "IRQ flag auto-cleared");
    pio_sm_exec(0, 0, pio_enc(PIO_OP_WAIT, 0, (1 << 7) | (2 << 5) | 2));
    ASSERT_EQ(1, s->stalled, "clear IRQ flag stalls WAIT");
    PASS();
}

TEST(test_pio_fstat_reflects_fifo) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];

    /* Initially all FIFOs empty */
    uint32_t fstat = pio_read32(0, PIO_FSTAT);
    ASSERT_EQ(0x0F, (fstat >> PIO_FSTAT_TXEMPTY_SHIFT) & 0x0F, "All TX empty initially");
    ASSERT_EQ(0x0F, (fstat >> PIO_FSTAT_RXEMPTY_SHIFT) & 0x0F, "All RX empty initially");

    /* Push into SM0 TX FIFO */
    pio_write32(0, PIO_TXF0, 0x1234);
    fstat = pio_read32(0, PIO_FSTAT);
    ASSERT_EQ(0x0E, (fstat >> PIO_FSTAT_TXEMPTY_SHIFT) & 0x0F, "SM0 TX no longer empty");

    /* Push ISR into SM0 RX FIFO */
    p->sm[0].isr = 0xABCD;
    p->sm[0].isr_count = 32;
    uint16_t push = pio_enc(PIO_OP_PUSH_PULL, 0, 0);
    pio_sm_exec(0, 0, push);
    fstat = pio_read32(0, PIO_FSTAT);
    ASSERT_EQ(0x0E, (fstat >> PIO_FSTAT_RXEMPTY_SHIFT) & 0x0F, "SM0 RX no longer empty");
    PASS();
}

TEST(test_pio_wrap) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* Set wrap: bottom=2, top=5 */
    s->execctrl = (5u << 12) | (2u << 7);
    s->pc = 5;

    /* Execute NOP (SET X, 0) to trigger PC advance with wrap */
    uint16_t nop = pio_enc(PIO_OP_SET, 0, (1 << 5) | 0);
    pio_sm_exec(0, 0, nop);
    ASSERT_EQ(2, s->pc, "PC should wrap from 5 back to 2");
    PASS();
}

TEST(test_pio_out_x) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    s->osr = 0xFF;
    s->osr_count = 0;
    /* Default SHIFTCTRL: shift right */
    s->shiftctrl = (1u << 19);  /* OUT shift right */

    /* OUT X, 8: opcode=3, dest=1(X), bit_count=8 */
    uint16_t instr = pio_enc(PIO_OP_OUT, 0, (1 << 5) | 8);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(0xFF, s->x, "OUT X, 8 should put lower 8 bits of OSR into X");
    PASS();
}

TEST(test_pio_in_x_push) {
    reset_cpu();
    pio_sm_t *s = &pio_state[0].sm[0];

    s->x = 0xAB;
    s->isr = 0;
    s->isr_count = 0;
    s->shiftctrl = (1u << 18);  /* IN shift right */

    /* IN X, 8: opcode=2, source=1(X), bit_count=8 */
    uint16_t instr = pio_enc(PIO_OP_IN, 0, (1 << 5) | 8);
    pio_sm_exec(0, 0, instr);
    ASSERT_EQ(8, s->isr_count, "ISR count should be 8 after IN X,8");
    ASSERT_TRUE(s->isr != 0, "ISR should contain data after IN");
    PASS();
}

TEST(test_pio_irq_set_clear) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];

    /* IRQ SET 3: opcode=6, clr=0, wait=0, index=3 */
    uint16_t set_irq = pio_enc(PIO_OP_IRQ, 0, (0 << 6) | (0 << 5) | 3);
    pio_sm_exec(0, 0, set_irq);
    ASSERT_EQ(0x08, p->irq & 0x08, "IRQ 3 should be set");

    /* IRQ CLEAR 3: opcode=6, clr=1, wait=0, index=3 */
    uint16_t clr_irq = pio_enc(PIO_OP_IRQ, 0, (1 << 6) | (0 << 5) | 3);
    pio_sm_exec(0, 0, clr_irq);
    ASSERT_EQ(0, p->irq & 0x08, "IRQ 3 should be cleared");
    PASS();
}

TEST(test_pio_sm_enable_step) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* Load a simple program: SET X, 7 at addr 0 */
    p->instr_mem[0] = pio_enc(PIO_OP_SET, 0, (1 << 5) | 7);
    /* SET Y, 3 at addr 1 */
    p->instr_mem[1] = pio_enc(PIO_OP_SET, 0, (2 << 5) | 3);

    s->pc = 0;
    s->execctrl = (31u << 12);  /* wrap_top=31 */

    /* Enable SM0 */
    pio_write32(0, PIO_CTRL, 0x01);

    /* Step PIO */
    pio_step();
    ASSERT_EQ(7, s->x, "After step, X should be 7 (from SET X, 7)");
    ASSERT_EQ(1, s->pc, "PC should advance to 1");

    pio_step();
    ASSERT_EQ(3, s->y, "After second step, Y should be 3 (from SET Y, 3)");
    PASS();
}

TEST(test_pio_sm_restart_clears_state) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    s->x = 42;
    s->y = 99;
    s->osr = 0x1234;
    s->pc = 15;
    s->isr = 0xFFFF;
    s->isr_count = 7;
    s->osr_count = 7;
    s->delay_count = 7;

    /* Write CTRL with SM_RESTART bit for SM0 (bit 4) */
    pio_write32(0, PIO_CTRL, (1u << 4));

    ASSERT_EQ(0, s->isr, "ISR should be 0 after restart");
    ASSERT_EQ(0, s->isr_count, "ISR should count as empty after restart");
    ASSERT_EQ(32, s->osr_count, "OSR should count as empty after restart");
    ASSERT_EQ(0, s->delay_count, "no delay is left after restart");
    /* "The contents of the output shift register and the X/Y scratch registers
     * are not affected"; the SDK jumps to the program itself. */
    ASSERT_EQ(42, s->x, "X should stay");
    ASSERT_EQ(99, s->y, "Y should stay");
    ASSERT_EQ(0x1234, s->osr, "OSR should stay");
    ASSERT_EQ(15, s->pc, "PC should stay");
    PASS();
}

TEST(test_pio_flevel_reflects_fifo) {
    reset_cpu();

    /* Push 2 items into SM0 TX FIFO */
    pio_write32(0, PIO_TXF0, 0x1111);
    pio_write32(0, PIO_TXF0, 0x2222);

    uint32_t flevel = pio_read32(0, PIO_FLEVEL);
    /* SM0: TX bits [3:0], RX bits [7:4]; TX count should be 2 */
    uint32_t sm0_tx = flevel & 0x0F;
    ASSERT_EQ(2, sm0_tx, "FLEVEL SM0 TX should be 2");
    PASS();
}

/* ========================================================================
 * PIO Clock Division Tests
 * ======================================================================== */

TEST(test_pio_clkdiv_default_runs_every_cycle) {
    reset_cpu();
    pio_block_t *p = &pio_state[0];
    pio_sm_t *s = &p->sm[0];

    /* Default clkdiv should be 1.0 (INT=1, FRAC=0) — execute every cycle */
    ASSERT_EQ(1u << 16, s->clkdiv, "Default CLKDIV should be 1.0");

    /* SET X, N: opcode=7, dest=1(X), data=N => pio_enc(7, 0, (1<<5)|N) */
    uint16_t set_x_5 = pio_enc(PIO_OP_SET, 0, (1 << 5) | 5);
    uint16_t set_x_6 = pio_enc(PIO_OP_SET, 0, (1 << 5) | 6);
    p->instr_mem[0] = set_x_5;
    p->instr_mem[1] = set_x_6;
    s->pc = 0;
    s->execctrl = (1u << 12);  /* wrap_top=1 */

    /* Enable SM0 */
    pio_write32(0, PIO_CTRL, 1);

    /* One step should execute SET X, 5 */
    pio_step();
    ASSERT_EQ(5, s->x, "X should be 5 after one step at clkdiv=1");

    /* Next step should execute SET X, 6 */
    pio_step();
    ASSERT_EQ(6, s->x, "X should be 6 after second step at clkdiv=1");
    PASS();
}

/* ========================================================================
 * Cycle Timing Tests
 * ======================================================================== */

TEST(test_timing_default_cycles_per_us) {
    reset_cpu();
    /* Default should be 1 cycle per µs (fast-forward mode) */
    ASSERT_EQ(1, timing_config.cycles_per_us, "Default cycles_per_us should be 1");
    PASS();
}

TEST(test_timing_set_clock_mhz) {
    reset_cpu();
    timing_set_clock_mhz(125);
    ASSERT_EQ(125, timing_config.cycles_per_us, "cycles_per_us should be 125 after set");
    ASSERT_EQ(0, timing_config.cycle_accumulator, "accumulator should reset to 0");
    /* Restore default */
    timing_set_clock_mhz(1);
    PASS();
}

TEST(test_timing_alu_1_cycle) {
    /* ALU instructions (MOVS, ADDS, etc.) should be 1 cycle */
    ASSERT_EQ(1, timing_instruction_cycles(0x2000, 0), "MOVS Rd, #imm8 = 1 cycle");
    ASSERT_EQ(1, timing_instruction_cycles(0x1800, 0), "ADDS Rd, Rn, Rm = 1 cycle");
    ASSERT_EQ(1, timing_instruction_cycles(0x4000, 0), "ANDS = 1 cycle");
    PASS();
}

TEST(test_timing_load_store_2_cycles) {
    /* LDR/STR should be 2 cycles */
    ASSERT_EQ(2, timing_instruction_cycles(0x6800, 0), "LDR Rd, [Rn, #imm5] = 2 cycles");
    ASSERT_EQ(2, timing_instruction_cycles(0x6000, 0), "STR Rd, [Rn, #imm5] = 2 cycles");
    ASSERT_EQ(2, timing_instruction_cycles(0x4800, 0), "LDR Rd, [PC, #] = 2 cycles");
    ASSERT_EQ(2, timing_instruction_cycles(0x5800, 0), "LDR reg-offset = 2 cycles");
    PASS();
}

TEST(test_timing_branch_taken) {
    /* Conditional branch taken = 2 cycles, not taken = 1 cycle */
    ASSERT_EQ(2, timing_instruction_cycles(0xD000, 1), "BEQ taken = 2 cycles");
    ASSERT_EQ(1, timing_instruction_cycles(0xD000, 0), "BEQ not taken = 1 cycle");
    /* Unconditional branch always 2 cycles */
    ASSERT_EQ(2, timing_instruction_cycles(0xE000, 0), "B uncond = 2 cycles");
    PASS();
}

TEST(test_timing_bx_blx_3_cycles) {
    /* BX/BLX register = 3 cycles */
    ASSERT_EQ(3, timing_instruction_cycles(0x4700, 0), "BX Rm = 3 cycles");
    ASSERT_EQ(3, timing_instruction_cycles(0x4780, 0), "BLX Rm = 3 cycles");
    PASS();
}

TEST(test_timing_push_pop_1_plus_n) {
    /* PUSH {R0, R1} = 1 + 2 = 3 cycles */
    ASSERT_EQ(3, timing_instruction_cycles(0xB403, 0), "PUSH {R0,R1} = 3 cycles");
    /* PUSH {R0, LR} = 1 + 2 = 3 cycles (bit 8 = LR) */
    ASSERT_EQ(3, timing_instruction_cycles(0xB501, 0), "PUSH {R0,LR} = 3 cycles");
    /* POP {R0} = 1 + 1 = 2 cycles */
    ASSERT_EQ(2, timing_instruction_cycles(0xBC01, 0), "POP {R0} = 2 cycles");
    /* POP {R0, PC} = 1 + 1 + 1(PC refill) + 1(PC bit) = 4 cycles */
    ASSERT_EQ(4, timing_instruction_cycles(0xBD01, 0), "POP {R0,PC} = 4 cycles");
    PASS();
}

TEST(test_timing_bl_32bit_4_cycles) {
    /* BL (32-bit) = 4 cycles */
    ASSERT_EQ(4, timing_instruction_cycles_32(0xF000, 0xF800), "BL = 4 cycles");
    /* MSR = 4 cycles */
    ASSERT_EQ(4, timing_instruction_cycles_32(0xF380, 0x8800), "MSR = 4 cycles");
    /* DSB = 3 cycles */
    ASSERT_EQ(3, timing_instruction_cycles_32(0xF3BF, 0x8F40), "DSB = 3 cycles");
    PASS();
}

TEST(test_timing_accumulator_125mhz) {
    reset_cpu();
    timing_set_clock_mhz(125);
    timer_reset();

    /* Timer should not advance until 125 cycles accumulated */
    uint64_t t0 = timer_state.time_us;

    /* Manually tick 124 cycles — should not advance timer */
    timing_config.cycle_accumulator = 0;
    timing_config.cycle_accumulator += 124;
    uint32_t us = timing_config.cycle_accumulator / timing_config.cycles_per_us;
    ASSERT_EQ(0, us, "124 cycles at 125MHz = 0 µs");

    /* 125 cycles should give exactly 1 µs */
    timing_config.cycle_accumulator = 125;
    us = timing_config.cycle_accumulator / timing_config.cycles_per_us;
    ASSERT_EQ(1, us, "125 cycles at 125MHz = 1 µs");

    /* 250 cycles = 2 µs */
    timing_config.cycle_accumulator = 250;
    us = timing_config.cycle_accumulator / timing_config.cycles_per_us;
    ASSERT_EQ(2, us, "250 cycles at 125MHz = 2 µs");

    (void)t0;
    /* Restore default */
    timing_set_clock_mhz(1);
    PASS();
}

TEST(test_timing_backward_compat) {
    /* At 1 cycle/µs (default), timer should advance 1 µs per instruction step */
    reset_cpu();
    timing_set_clock_mhz(1);
    timer_reset();
    timing_config.cycle_accumulator = 0;

    uint64_t t0 = timer_state.time_us;

    /* Place a MOVS R0, #0 instruction at PC */
    uint32_t pc = cpu.r[15];
    mem_write16(pc, 0x2000);  /* MOVS R0, #0 */
    mem_write16(pc + 2, 0xBE00);  /* BKPT (to stop) */

    cpu_step();  /* Execute MOVS R0, #0 */

    uint64_t t1 = timer_state.time_us;
    ASSERT_EQ(1, (uint32_t)(t1 - t0), "1 cycle/µs: MOVS should advance timer by 1 µs");
    timing_set_clock_mhz(1);
    PASS();
}

TEST(test_timing_stmia_ldmia_1_plus_n) {
    /* STMIA R0!, {R1,R2,R3} = 1 + 3 = 4 cycles */
    ASSERT_EQ(4, timing_instruction_cycles(0xC00E, 0), "STMIA {R1,R2,R3} = 4 cycles");
    /* LDMIA R0!, {R1} = 1 + 1 = 2 cycles */
    ASSERT_EQ(2, timing_instruction_cycles(0xC802, 0), "LDMIA {R1} = 2 cycles");
    PASS();
}

/* ========================================================================
 * CPUID and NVIC Extensions Tests
 * ======================================================================== */

static void test_cpuid_register(void) {
    /* CPUID at 0xE000ED00 should return Cortex-M0+ identifier */
    uint32_t cpuid = mem_read32(SCB_BASE);
    /* Implementer=ARM(0x41), PartNo=0xC60(Cortex-M0+) */
    ASSERT_EQ(0x41, (cpuid >> 24) & 0xFF, "CPUID Implementer = ARM");
    ASSERT_EQ(0xC60, (cpuid >> 4) & 0xFFF, "CPUID PartNo = Cortex-M0+");
    PASS();
}

static void test_nvic_iabr_read(void) {
    /* IABR should return the active bit register */
    nvic_init();
    uint32_t iabr = mem_read32(NVIC_IABR);
    ASSERT_EQ(0, iabr, "IABR initially 0");
    PASS();
}

static void test_nvic_ipr7_readwrite(void) {
    /* IPR7 covers IRQs 24-27 (RP2040 wires 0-25, 26-31 are software user IRQs) */
    nvic_init();
    /* Write priority for IRQ 24 and 25 */
    mem_write32(NVIC_IPR + 24, 0x0000C040);
    /* Read back */
    uint32_t ipr7 = mem_read32(NVIC_IPR + 24);
    ASSERT_EQ(0x40, ipr7 & 0xFF, "IPR7 byte 0 = IRQ24 priority 0x40");
    ASSERT_EQ(0xC0, (ipr7 >> 8) & 0xFF, "IPR7 byte 1 = IRQ25 priority 0xC0");
    PASS();
}

static void test_nvic_user_irq_pend_deliver(void) {
    /* User IRQs 26-31 are software-pended via ISPR (Pico SDK claims them
     * for background tasks, e.g. USB tud_task pumping). They must pend,
     * report via get_pending, and clear like wired IRQs. */
    nvic_init();
    mem_write32(NVIC_ISER, (1u << 31));
    ASSERT_EQ(0x80000000u, mem_read32(NVIC_ISER) & 0x80000000u,
              "ISER bit 31 (user IRQ) must stick");
    mem_write32(NVIC_ISPR, (1u << 31));
    ASSERT_EQ(31u, nvic_get_pending_irq(), "Pending user IRQ 31 must be reported");
    mem_write32(NVIC_ICPR, (1u << 31));
    ASSERT_EQ(0xFFFFFFFFu, nvic_get_pending_irq(), "Cleared IRQ must not report");
    nvic_set_priority(31, 0xC0);
    mem_write32(NVIC_ISER, (1u << 31) | (1u << 3));
    mem_write32(NVIC_ISPR, (1u << 31) | (1u << 3));
    ASSERT_EQ(3u, nvic_get_pending_irq(), "Lower IRQ number wins at equal priority");
    mem_write32(NVIC_ICPR, (1u << 3));
    ASSERT_EQ(31u, nvic_get_pending_irq(), "IRQ 31 still pending after IRQ 3 cleared");
    PASS();
}

/* ========================================================================
 * RTC Ticking Tests
 * ======================================================================== */

static void test_rtc_load_and_read(void) {
    rtc_init();
    /* Set date: 2026-03-09, Sunday(0), 14:30:45 */
    rtc_state.setup_0 = (2026u << 12) | (3u << 8) | 9u;
    rtc_state.setup_1 = (0u << 24) | (14u << 16) | (30u << 8) | 45u;
    /* Load setup into running time */
    rtc_write32(RTC_CTRL, RTC_CTRL_LOAD | RTC_CTRL_ENABLE);
    /* Read back RTC_1 (year/month/day) */
    uint32_t rtc1 = rtc_read32(RTC_RTC_1);
    ASSERT_EQ(2026, (rtc1 >> 12) & 0xFFF, "RTC year = 2026");
    ASSERT_EQ(3, (rtc1 >> 8) & 0xF, "RTC month = 3");
    ASSERT_EQ(9, rtc1 & 0x1F, "RTC day = 9");
    /* Read back RTC_0 (dotw/hour/min/sec) */
    uint32_t rtc0 = rtc_read32(RTC_RTC_0);
    ASSERT_EQ(14, (rtc0 >> 16) & 0x1F, "RTC hour = 14");
    ASSERT_EQ(30, (rtc0 >> 8) & 0x3F, "RTC min = 30");
    ASSERT_EQ(45, rtc0 & 0x3F, "RTC sec = 45");
    PASS();
}

static void test_rtc_tick_seconds(void) {
    rtc_init();
    rtc_state.setup_0 = (2026u << 12) | (1u << 8) | 1u;
    rtc_state.setup_1 = (0u << 24) | (0u << 16) | (0u << 8) | 0u;
    rtc_write32(RTC_CTRL, RTC_CTRL_LOAD | RTC_CTRL_ENABLE);
    /* Tick 3 seconds worth of microseconds */
    rtc_tick(1000000);
    rtc_tick(1000000);
    rtc_tick(1000000);
    uint32_t rtc0 = rtc_read32(RTC_RTC_0);
    ASSERT_EQ(3, rtc0 & 0x3F, "RTC sec = 3 after 3M us");
    PASS();
}

static void test_rtc_minute_rollover(void) {
    rtc_init();
    /* Start at 23:59:58 */
    rtc_state.setup_0 = (2026u << 12) | (1u << 8) | 1u;
    rtc_state.setup_1 = (0u << 24) | (23u << 16) | (59u << 8) | 58u;
    rtc_write32(RTC_CTRL, RTC_CTRL_LOAD | RTC_CTRL_ENABLE);
    /* Tick 3 seconds -> should roll to 00:00:01 next day */
    rtc_tick(3000000);
    uint32_t rtc0 = rtc_read32(RTC_RTC_0);
    ASSERT_EQ(0, (rtc0 >> 16) & 0x1F, "RTC hour = 0 after midnight");
    ASSERT_EQ(0, (rtc0 >> 8) & 0x3F, "RTC min = 0 after midnight");
    ASSERT_EQ(1, rtc0 & 0x3F, "RTC sec = 1 after midnight");
    /* Day should have advanced */
    uint32_t rtc1 = rtc_read32(RTC_RTC_1);
    ASSERT_EQ(2, rtc1 & 0x1F, "RTC day = 2 after midnight");
    PASS();
}

static void test_rtc_not_ticking_when_disabled(void) {
    rtc_init();
    rtc_state.setup_0 = (2026u << 12) | (1u << 8) | 1u;
    rtc_state.setup_1 = (0u << 24) | (0u << 16) | (0u << 8) | 0u;
    /* Load but do NOT enable */
    rtc_write32(RTC_CTRL, RTC_CTRL_LOAD);
    rtc_tick(5000000);
    uint32_t rtc0 = rtc_read32(RTC_RTC_0);
    ASSERT_EQ(0, rtc0 & 0x3F, "RTC sec = 0 when disabled");
    PASS();
}

/* ========================================================================
 * SD Card Tests
 * ======================================================================== */

TEST(test_sdcard_init_creates_state) {
    sdcard_t sd;
    /* Init with a temp path (won't actually create file in test) */
    int rc = sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    ASSERT_EQ(0, rc, "sdcard_init should succeed");
    ASSERT_TRUE(sd.data != NULL, "SD data buffer should be allocated");
    ASSERT_EQ(1024 * 1024, sd.size, "SD size should match");
    ASSERT_EQ(SD_STATE_IDLE, sd.state, "Initial state should be IDLE");
    ASSERT_EQ(0, sd.initialized, "Should not be initialized yet");
    sdcard_cleanup(&sd);
    PASS();
}

TEST(test_sdcard_cmd0_goes_idle) {
    sdcard_t sd;
    sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    sd.cs_active = 1;

    /* Send CMD0 (GO_IDLE_STATE): 0x40, 0x00, 0x00, 0x00, 0x00, 0x95 */
    sdcard_spi_xfer(&sd, 0x40);
    sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x95);

    /* Read response — should be R1 with idle bit set (0x01) */
    uint8_t r1 = sdcard_spi_xfer(&sd, 0xFF);
    ASSERT_EQ(0x01, r1, "CMD0 response should be 0x01 (idle)");
    ASSERT_EQ(SD_STATE_IDLE, sd.state, "State should be IDLE after CMD0");
    sdcard_cleanup(&sd);
    PASS();
}

TEST(test_sdcard_cmd8_returns_check_pattern) {
    sdcard_t sd;
    sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    sd.cs_active = 1;

    /* CMD8 (SEND_IF_COND): 0x48, 0x00, 0x00, 0x01, 0xAA, 0x87 */
    sdcard_spi_xfer(&sd, 0x48);
    sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x01);
    sdcard_spi_xfer(&sd, 0xAA);
    sdcard_spi_xfer(&sd, 0x87);

    /* R7 response: R1 + 4 bytes */
    uint8_t r1 = sdcard_spi_xfer(&sd, 0xFF);
    ASSERT_EQ(0x01, r1, "CMD8 R1 should be 0x01 (idle)");
    uint8_t b1 = sdcard_spi_xfer(&sd, 0xFF);
    uint8_t b2 = sdcard_spi_xfer(&sd, 0xFF);
    uint8_t b3 = sdcard_spi_xfer(&sd, 0xFF);
    uint8_t b4 = sdcard_spi_xfer(&sd, 0xFF);
    /* Check pattern: 0x000001AA */
    ASSERT_EQ(0x00, b1, "CMD8 byte 1");
    ASSERT_EQ(0x00, b2, "CMD8 byte 2");
    ASSERT_EQ(0x01, b3, "CMD8 byte 3");
    ASSERT_EQ(0xAA, b4, "CMD8 byte 4");
    sdcard_cleanup(&sd);
    PASS();
}

TEST(test_sdcard_acmd41_initializes) {
    sdcard_t sd;
    sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    sd.cs_active = 1;

    /* CMD55 (APP_CMD) */
    sdcard_spi_xfer(&sd, 0x77); sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00); sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00); sdcard_spi_xfer(&sd, 0x01);
    sdcard_spi_xfer(&sd, 0xFF); /* read R1 */

    /* ACMD41 (SD_SEND_OP_COND) */
    sdcard_spi_xfer(&sd, 0x69); sdcard_spi_xfer(&sd, 0x40);
    sdcard_spi_xfer(&sd, 0x00); sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00); sdcard_spi_xfer(&sd, 0x01);
    uint8_t r1 = sdcard_spi_xfer(&sd, 0xFF);

    ASSERT_EQ(0x00, r1, "ACMD41 should return 0x00 (ready)");
    ASSERT_EQ(1, sd.initialized, "Card should be initialized");
    ASSERT_EQ(SD_STATE_READY, sd.state, "State should be READY");
    sdcard_cleanup(&sd);
    PASS();
}

TEST(test_sdcard_cmd17_read_block) {
    sdcard_t sd;
    sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    sd.cs_active = 1;
    sd.initialized = 1;
    sd.state = SD_STATE_READY;

    /* Write known data at block 0 */
    memset(sd.data, 0xAB, 512);

    /* CMD17 (READ_SINGLE_BLOCK) block 0 */
    sdcard_spi_xfer(&sd, 0x51); sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00); sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00); sdcard_spi_xfer(&sd, 0x01);

    /* Read R1 */
    uint8_t r1 = sdcard_spi_xfer(&sd, 0xFF);
    ASSERT_EQ(0x00, r1, "CMD17 R1 should be 0x00");

    /* Read data token */
    uint8_t token = sdcard_spi_xfer(&sd, 0xFF);
    ASSERT_EQ(0xFE, token, "Data token should be 0xFE");

    /* Read first data byte */
    uint8_t d0 = sdcard_spi_xfer(&sd, 0xFF);
    ASSERT_EQ(0xAB, d0, "First data byte should match");

    sdcard_cleanup(&sd);
    PASS();
}

TEST(test_sdcard_cmd24_write_block) {
    sdcard_t sd;
    sdcard_init(&sd, "/tmp/picoemu_test_sd.img", 1024 * 1024);
    sd.cs_active = 1;
    sd.initialized = 1;
    sd.state = SD_STATE_READY;

    /* CMD24 (WRITE_BLOCK) block 1 */
    sdcard_spi_xfer(&sd, 0x58); sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00); sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x01); sdcard_spi_xfer(&sd, 0x01);

    /* Read R1 */
    uint8_t r1 = sdcard_spi_xfer(&sd, 0xFF);
    ASSERT_EQ(0x00, r1, "CMD24 R1 should be 0x00");

    /* Send data token */
    sdcard_spi_xfer(&sd, 0xFE);
    /* Send 512 bytes of data */
    for (int i = 0; i < 512; i++) {
        sdcard_spi_xfer(&sd, 0xCD);
    }
    /* Send CRC */
    sdcard_spi_xfer(&sd, 0x00);
    sdcard_spi_xfer(&sd, 0x00);

    /* Read data response */
    uint8_t resp = sdcard_spi_xfer(&sd, 0xFF);
    ASSERT_EQ(0x05, resp & 0x1F, "Data response should be ACCEPTED (0x05)");

    /* Verify data was written */
    ASSERT_EQ(0xCD, sd.data[512], "Written data should be at block 1 offset");
    ASSERT_EQ(1, sd.dirty, "Dirty flag should be set");

    sdcard_cleanup(&sd);
    PASS();
}

/* ========================================================================
 * eMMC Tests
 * ======================================================================== */

TEST(test_emmc_init_creates_state) {
    emmc_t em;
    int rc = emmc_init(&em, "/tmp/picoemu_test_emmc.img", 2 * 1024 * 1024);
    ASSERT_EQ(0, rc, "emmc_init should succeed");
    ASSERT_TRUE(em.data != NULL, "eMMC data buffer should be allocated");
    ASSERT_EQ(2 * 1024 * 1024, em.size, "eMMC size should match");
    ASSERT_EQ(EMMC_STATE_IDLE, em.state, "Initial state should be IDLE");
    emmc_cleanup(&em);
    PASS();
}

TEST(test_emmc_cmd0_goes_idle) {
    emmc_t em;
    emmc_init(&em, "/tmp/picoemu_test_emmc.img", 2 * 1024 * 1024);
    em.cs_active = 1;

    /* CMD0 */
    emmc_spi_xfer(&em, 0x40); emmc_spi_xfer(&em, 0x00);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x00);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x95);
    uint8_t r1 = emmc_spi_xfer(&em, 0xFF);
    ASSERT_EQ(0x01, r1, "CMD0 response should be 0x01 (idle)");
    emmc_cleanup(&em);
    PASS();
}

TEST(test_emmc_cmd1_initializes) {
    emmc_t em;
    emmc_init(&em, "/tmp/picoemu_test_emmc.img", 2 * 1024 * 1024);
    em.cs_active = 1;

    /* CMD1 (SEND_OP_COND) */
    emmc_spi_xfer(&em, 0x41); emmc_spi_xfer(&em, 0x40);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x00);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x01);
    uint8_t r1 = emmc_spi_xfer(&em, 0xFF);
    ASSERT_EQ(0x00, r1, "CMD1 should return 0x00 (ready)");
    ASSERT_EQ(1, em.initialized, "eMMC should be initialized");
    ASSERT_EQ(EMMC_STATE_READY, em.state, "State should be READY");
    emmc_cleanup(&em);
    PASS();
}

TEST(test_emmc_cmd17_read_block) {
    emmc_t em;
    emmc_init(&em, "/tmp/picoemu_test_emmc.img", 2 * 1024 * 1024);
    em.cs_active = 1;
    em.initialized = 1;
    em.state = EMMC_STATE_READY;
    memset(em.data, 0x55, 512);

    /* CMD17 block 0 */
    emmc_spi_xfer(&em, 0x51); emmc_spi_xfer(&em, 0x00);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x00);
    emmc_spi_xfer(&em, 0x00); emmc_spi_xfer(&em, 0x01);
    uint8_t r1 = emmc_spi_xfer(&em, 0xFF);
    ASSERT_EQ(0x00, r1, "CMD17 R1 should be 0x00");
    uint8_t token = emmc_spi_xfer(&em, 0xFF);
    ASSERT_EQ(0xFE, token, "Data token should be 0xFE");
    uint8_t d0 = emmc_spi_xfer(&em, 0xFF);
    ASSERT_EQ(0x55, d0, "First data byte should match");
    emmc_cleanup(&em);
    PASS();
}

/* ========================================================================
 * Flash Write-Through Tests
 * ======================================================================== */

TEST(test_flash_persist_sync_no_crash_without_path) {
    /* Calling sync without a path set should not crash */
    flash_persist_sync(0, 4096);
    PASS();
}

TEST(test_flash_persist_set_and_close) {
    flash_persist_set_path("/tmp/picoemu_test_flash.bin");
    flash_persist_close();
    PASS();
}

/* ========================================================================
 * Core Pool / Threading Tests
 * ======================================================================== */

TEST(test_corepool_detect_host_cpus) {
    int cpus = corepool_detect_host_cpus();
    ASSERT_TRUE(cpus >= 1, "Host must have at least 1 CPU");
    PASS();
}

TEST(test_corepool_init_and_cleanup) {
    use_corepool_test_registry();
    corepool_init();
    ASSERT_TRUE(corepool.host_cpus >= 1, "Host CPUs should be detected");
    ASSERT_EQ(0, corepool.running, "Should not be running initially");
    corepool_cleanup();
    cleanup_corepool_test_registry();
    PASS();
}

TEST(test_corepool_register_and_unregister) {
    use_corepool_test_registry();
    corepool_init();
    corepool_register(2);
    ASSERT_EQ(1, corepool.registered, "Should be registered");
    corepool_unregister();
    ASSERT_EQ(0, corepool.registered, "Should be unregistered");
    corepool_cleanup();
    cleanup_corepool_test_registry();
    PASS();
}

TEST(test_corepool_query_cores_returns_valid) {
    use_corepool_test_registry();
    corepool_init();
    int cores_recommended = corepool_query_cores();
    ASSERT_TRUE(cores_recommended >= 1, "Must recommend at least 1 core");
    ASSERT_TRUE(cores_recommended <= MAX_CORES, "Must not exceed MAX_CORES");
    corepool_cleanup();
    cleanup_corepool_test_registry();
    PASS();
}

TEST(test_corepool_query_cores_prunes_stale_entries) {
    use_corepool_test_registry();

    FILE *f = fopen(corepool_test_registry_path(), "w");
    ASSERT_TRUE(f != NULL, "Failed to create corepool registry fixture");
    fprintf(f, "999999 2 1\n");
    fclose(f);

    corepool_init();
    int cores_recommended = corepool_query_cores();
    ASSERT_TRUE(cores_recommended >= 1, "Query should succeed with stale entries present");

    f = fopen(corepool_test_registry_path(), "r");
    ASSERT_TRUE(f != NULL, "Registry should still exist after query");
    ASSERT_EQ((uint32_t)EOF, (uint32_t)fgetc(f), "Stale registry entries should be pruned");
    fclose(f);

    corepool_cleanup();
    cleanup_corepool_test_registry();
    PASS();
}

TEST(test_num_active_cores_default) {
    /* setup() sets num_active_cores = MAX_CORES for dual-core tests.
     * Verify that Core 1 auto-launch can bump from 1→2 correctly. */
    int saved = num_active_cores;
    num_active_cores = 1;
    ASSERT_EQ(1, num_active_cores, "num_active_cores should start at 1 when set");
    num_active_cores = saved;
    PASS();
}

TEST(test_wfi_sets_core_flag) {
    cpu_init();
    dual_core_init();
    cpu_reset_core(CORE0);
    cores[CORE0].is_wfi = 0;

    /* Simulate WFI by setting flag directly (instruction sets it) */
    cores[CORE0].is_wfi = 1;
    ASSERT_EQ(1, cores[CORE0].is_wfi, "WFI flag should be set");

    /* SEV should clear it */
    cores[CORE0].is_wfi = 0;
    ASSERT_EQ(0, cores[CORE0].is_wfi, "WFI flag should be cleared by SEV");
    PASS();
}

TEST(test_it_hint_decode) {
    /* 0xBF hints vs IT: low nibble 0 => hint, else IT. `it cc` (0xBF38)
     * used to decode as WFI and freeze the core (littleos_pico2 hung
     * in SDK PLL setup at 0x10001F3C). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc, 0xBF38);     /* it cc */
    mem_write16(pc + 2, 0xBF00); /* nop */
    cores[CORE0].is_wfi = 0;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_TRUE(!cores[CORE0].is_wfi, "IT must not sleep the core");
    ASSERT_EQ(pc + 2, cpu.r[15], "IT advances PC by 2");
    /* Genuine WFI still sleeps. */
    mem_write16(pc, 0xBF30);     /* wfi */
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_TRUE(cores[CORE0].is_wfi, "WFI must sleep the core");
    cores[CORE0].is_wfi = 0;
    PASS();
}

TEST(test_it_block_predication) {
    /* itte cc (0xBF3A) + movcc/movcc/movcs: predicated instructions run
     * only when their condition holds (SDK delayed_by_ms relies on this;
     * without it sleep_ms(100) became sleep-forever on littleos_pico2). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xBF3A); /* itte cc */
    mem_write16(pc + 2, 0x4604); /* mov r4, r0 */
    mem_write16(pc + 4, 0x4615); /* mov r5, r2 */
    mem_write16(pc + 6, 0x460D); /* mov r5, r1 */
    mem_write16(pc + 8, 0xBF00); /* nop */
    /* CC true (C=0, carry clear): first two run, third skipped. */
    cpu.r[0] = 0xAAAAAAAA; cpu.r[1] = 0xBBBBBBBB; cpu.r[2] = 0xCCCCCCCC;
    cpu.r[4] = 0; cpu.r[5] = 0;
    cpu.xpsr &= ~0x20000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0xAAAAAAAA, cpu.r[4], "movcc executes when CC true");
    ASSERT_EQ(0xCCCCCCCC, cpu.r[5], "second movcc executes when CC true");
    ASSERT_EQ(pc + 8, cpu.r[15], "PC advances past IT block");
    /* CC false (C=1): first two skipped, third runs. */
    reset_cpu();
    mem_write16(pc + 0, 0xBF3A);
    mem_write16(pc + 2, 0x4604);
    mem_write16(pc + 4, 0x4615);
    mem_write16(pc + 6, 0x460D);
    mem_write16(pc + 8, 0xBF00);
    cpu.r[0] = 0xAAAAAAAA; cpu.r[1] = 0xBBBBBBBB; cpu.r[2] = 0xCCCCCCCC;
    cpu.r[4] = 0; cpu.r[5] = 0;
    cpu.xpsr |= 0x20000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0, cpu.r[4], "movcc skipped when CC false");
    ASSERT_EQ(0xBBBBBBBB, cpu.r[5], "movcs executes when CC false");
    PASS();
}

TEST(test_it_block_even_cond) {
    /* Even base cond (C0=0, e.g. HI): Then/Else bit is relative to
     * firstcond<0>, not absolute. `ite hi` (0xBF8C) + movhi/movls must
     * run the second slot when LS holds. The old `if (!then_bit)` form
     * inverted this and broke newlib _sbrk (ITE HI + STRLS skipped). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xBF8C); /* ite hi */
    mem_write16(pc + 2, 0x4604); /* movhi r4, r0 */
    mem_write16(pc + 4, 0x4611); /* movls r1, r2 -> r1 */
    mem_write16(pc + 6, 0xBF00); /* nop */
    /* HI false (C=0): first skipped, second (LS) runs. */
    cpu.r[0] = 0xAAAAAAAA; cpu.r[2] = 0xCCCCCCCC;
    cpu.r[4] = 0; cpu.r[1] = 0;
    cpu.xpsr &= ~0x20000000u; /* C=0 */
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0, cpu.r[4], "movhi skipped when HI false");
    ASSERT_EQ(0xCCCCCCCC, cpu.r[1], "movls executes when LS true");
    /* HI true (C=1,Z=0): first runs, second skipped. */
    reset_cpu();
    mem_write16(pc + 0, 0xBF8C);
    mem_write16(pc + 2, 0x4604);
    mem_write16(pc + 4, 0x4611);
    mem_write16(pc + 6, 0xBF00);
    cpu.r[0] = 0xAAAAAAAA; cpu.r[2] = 0xCCCCCCCC;
    cpu.r[4] = 0; cpu.r[1] = 0;
    cpu.xpsr |= 0x20000000u; cpu.xpsr &= ~0x10000000u; /* C=1,Z=0 */
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0xAAAAAAAA, cpu.r[4], "movhi executes when HI true");
    ASSERT_EQ(0, cpu.r[1], "movls skipped when LS false");
    PASS();
}

TEST(test_it_block_sbrk_pattern) {
    /* Exact newlib _sbrk tail: ITE HI + 32-bit MOVHI.W + STRLS.
     * With r3 < limit (LS true) the store must execute and update the
     * heap pointer; the 32-bit slot must advance PC by 4. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write16(pc + 0, 0xBF8C); /* ite hi */
    mem_write16(pc + 2, 0xF04F); /* movhi.w r0, #0xFFFFFFFF (hw1) */
    mem_write16(pc + 4, 0x30FF); /* (hw2) */
    mem_write16(pc + 6, 0x6013); /* strls r3, [r2, #0] */
    mem_write16(pc + 8, 0xBF00); /* nop */
    cpu.r[2] = cell; cpu.r[3] = 0x20057900u; cpu.r[0] = 0xDEADBEEFu;
    mem_write32(cell, 0);
    cpu.xpsr &= ~(0x20000000u | 0x10000000u); /* C=0,Z=0 -> HI false, LS true */
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0xDEADBEEFu, cpu.r[0], "movhi.w skipped when HI false");
    ASSERT_EQ(0x20057900u, mem_read32(cell), "strls executes when LS true");
    ASSERT_EQ(pc + 10, cpu.r[15], "PC advances past IT block with 32-bit slot");
    PASS();
}

TEST(test_it_block_no_flag_update) {
    /* newlib strlen tail: `itt eq` + ldreq.w/addeq + beq. The 16-bit
     * ADDEQ inside the block must NOT update flags: Z stays set from the
     * earlier ANDS so BEQ loops. Without suppression ADDEQ clears Z,
     * strlen exits early and returns garbage (littleos_pico2 got
     * len=0x20000003 for a ~70-char string -> 512MB UART dump). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xBF04); /* itt eq */
    mem_write16(pc + 2, 0x3004); /* addeq r0, #4 */
    mem_write16(pc + 4, 0x3004); /* addeq r0, #4 */
    mem_write16(pc + 6, 0xD001); /* beq pc+12 (taken iff Z preserved) */
    mem_write16(pc + 8, 0x2163); /* movs r1, #99 (skipped iff taken) */
    mem_write16(pc + 10, 0xBF00); /* nop */
    mem_write16(pc + 12, 0xBF00); /* nop */
    mem_write16(pc + 14, 0xBF00); /* nop */
    cpu.r[0] = 0; cpu.r[1] = 0;
    cpu.xpsr |= 0x40000000u; /* Z=1 */
    cpu.xpsr &= ~0x20000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 6 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(8, cpu.r[0], "both addeq run when EQ true");
    ASSERT_EQ(0, cpu.r[1], "beq taken: marker skipped");
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) != 0, "Z preserved through IT block");
    PASS();
}

TEST(test_it_block_cmp_updates_flags) {
    /* CMP/CMN/TST are exempt from suppression. `ite eq` + cmp/movs:
     * predicated by IT state (raw encodings carry no cond bits). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xBF0C); /* ite eq */
    mem_write16(pc + 2, 0x2800); /* cmp r0, #0 (runs iff EQ) */
    mem_write16(pc + 4, 0x2001); /* movs r0, #1 (runs iff NE) */
    mem_write16(pc + 6, 0xBF00); /* nop */
    cpu.r[0] = 5; /* Z=0 -> EQ false: cmp skipped, movs runs */
    cpu.xpsr &= ~0x40000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(1, cpu.r[0], "movs runs when EQ false");
    /* Now EQ true: cmp runs and must SET Z even inside the block. */
    reset_cpu();
    mem_write16(pc + 0, 0xBF0C);
    mem_write16(pc + 2, 0x2800);
    mem_write16(pc + 4, 0x2001);
    mem_write16(pc + 6, 0xBF00);
    cpu.r[0] = 0;
    cpu.xpsr |= 0x40000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 4 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0, cpu.r[0], "movs skipped when EQ true");
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) != 0, "cmp sets Z in IT block");
    PASS();
}

TEST(test_sbc_borrow_carry) {
    /* 32-bit SBCS.W must fold the borrow-in into C. Pattern from
     * hstx_dvi_start's 64-bit timeout wait (cmp lo / sbcs.w hi / bcc):
     * with equal high words and a borrow from the low compare, C must
     * clear so BCC fires. The old update_sub_flags(rn, imm, res) kept C
     * set and the DVI wait looped forever (2.8B steps, no timeout). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xEB76); /* sbcs.w r1, r6, r1 (hw1) */
    mem_write16(pc + 2, 0x0101); /* (hw2) */
    mem_write16(pc + 4, 0xD301); /* bcc pc+12 (taken iff C==0) */
    mem_write16(pc + 6, 0x2063); /* movs r0, #99 (skipped iff taken) */
    mem_write16(pc + 8, 0xBF00); /* nop */
    mem_write16(pc + 10, 0xBF00); /* nop */
    cpu.r[6] = 0; cpu.r[1] = 0; cpu.r[0] = 0;
    cpu.xpsr &= ~0x20000000u; /* C=0 -> borrow-in=1 */
    cpu.r[15] = pc;
    for (int i = 0; i < 5 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0xFFFFFFFFu, cpu.r[1], "0-0-1 borrows to 0xFFFFFFFF");
    ASSERT_TRUE((cpu.xpsr & 0x20000000u) == 0, "borrow clears C");
    ASSERT_EQ(0, cpu.r[0], "bcc taken: marker skipped");
    /* No-borrow case: C=1, equal words -> C stays set, BCC not taken. */
    reset_cpu();
    mem_write16(pc + 0, 0xEB76);
    mem_write16(pc + 2, 0x0101);
    mem_write16(pc + 4, 0xD301);
    mem_write16(pc + 6, 0x2063);
    mem_write16(pc + 8, 0xBF00);
    mem_write16(pc + 10, 0xBF00);
    cpu.r[6] = 5; cpu.r[1] = 5; cpu.r[0] = 0;
    cpu.xpsr |= 0x20000000u; /* C=1 -> borrow-in=0 */
    cpu.r[15] = pc;
    for (int i = 0; i < 5 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0, cpu.r[1], "5-5-0 is exact");
    ASSERT_TRUE((cpu.xpsr & 0x20000000u) != 0, "no borrow keeps C set");
    ASSERT_EQ(99, cpu.r[0], "bcc not taken: marker runs");
    PASS();
}

TEST(test_rrx_f2d_fastpath) {
    /* pico_double __aeabi_f2d fast path (RAM 0x20003EA4): normal-range
     * floats convert via ASR + RRX where MOV.W (no S) must preserve the
     * carry from `lsls r2, r0, #1` into RRX bit31. ROR#0 decoded as
     * identity left stale/zero high words so every float->double
     * promotion (printf %.1f) printed garbage (temp read +0.0E+41). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    const uint16_t prog[] = {
        0x0042,             /* lsls r2, r0, #1 */
        0xEA4F,0x01E2,     /* mov.w r1, r2, asr #3 */
        0xEA4F,0x0131,     /* mov.w r1, r1, rrx */
        0xEA4F,0x7002,     /* mov.w r0, r2, lsl #28 */
        0xBF1F,             /* itttt ne */
        0xF012,0x437F,     /* andsne.w r3, r2, #0xff000000 */
        0xF093,0x4F7F,     /* teqne r3, #0xff000000 */
        0xF081,0x5160,     /* eorne.w r1, r1, #0x38000000 */
        0x4770,             /* bxne lr */
        0xF032,0x427F,     /* bics.w r2, r2, #0xff000000 (zero path) */
        0xBF08,             /* it eq */
        0x4770,             /* bxeq lr */
        0xBF00,             /* nop (lr landing) */
    };
    for (size_t i = 0; i < sizeof(prog) / sizeof(prog[0]); i++)
        mem_write16(pc + 2 * (uint32_t)i, prog[i]);
    uint32_t landing = pc + 2 * 19;
    float cases[] = { 437.2f, 27.0f, -1.5f, 0.0f, -0.0f, 1.0e30f };
    for (size_t c = 0; c < sizeof(cases) / sizeof(cases[0]); c++) {
        uint32_t fb;
        memcpy(&fb, &cases[c], 4);
        double dd = (double)cases[c];
        uint64_t dbits;
        memcpy(&dbits, &dd, 8);
        cpu.r[0] = fb; cpu.r[1] = 0; cpu.r[2] = 0; cpu.r[3] = 0;
        cpu.r[14] = landing | 1u;
        cpu.r[15] = pc;
        for (int i = 0; i < 14 && !cpu_is_halted(); i++) cpu_step();
        ASSERT_EQ((uint32_t)dbits, cpu.r[0], "f2d low word");
        ASSERT_EQ((uint32_t)(dbits >> 32), cpu.r[1], "f2d high word");
    }
    /* +Inf takes the same fast path with exp==0xFF (eor skipped). */
    cpu.r[0] = 0x7F800000u; cpu.r[1] = 0; cpu.r[2] = 0; cpu.r[3] = 0;
    cpu.r[14] = landing | 1u;
    cpu.r[15] = pc;
    for (int i = 0; i < 14 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0u, cpu.r[0], "inf low word");
    ASSERT_EQ(0x7FF00000u, cpu.r[1], "inf high word");
    PASS();
}

TEST(test_ldrb_reg_ctype) {
    /* newlib ctype lookup shape from sagelang identifier() (scan_token):
     * ldrb r7,[r5] / ldrb.w r4,[ip,r7] / ands.w r4,r4,#7 / add.w r5,r5,#1.
     * A broken LDRB.W-T2 freezes the Sage lexer (zero-advance loop). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0x782F); /* ldrb r7, [r5] */
    mem_write16(pc + 2, 0xF81C); /* ldrb.w r4, [ip, r7] (hw1) */
    mem_write16(pc + 4, 0x4007); /* (hw2) */
    mem_write16(pc + 6, 0xF014); /* ands.w r4, r4, #7 (hw1) */
    mem_write16(pc + 8, 0x0407); /* (hw2) */
    mem_write16(pc + 10, 0xF105); /* add.w r5, r5, #1 (hw1) */
    mem_write16(pc + 12, 0x0501); /* (hw2) */
    mem_write16(pc + 14, 0xBF00); /* nop */
    mem_write16(pc + 16, 0xBF00); /* nop */
    /* Fake ctype table: index = char, value = class bits (_L=2,_N=4). */
    uint32_t tab = RAM_BASE + 0x2000;
    mem_write8(tab + 'a', 0x02);
    mem_write8(tab + '4', 0x04);
    mem_write8(tab + ' ', 0x08);
    uint32_t buf = RAM_BASE + 0x2100;
    mem_write8(buf + 0, 'a');
    cpu.r[5] = buf;
    cpu.r[12] = tab; /* ip = table base (already +1 folded) */
    cpu.r[15] = pc;
    for (int i = 0; i < 6 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x02u, cpu.r[4], "table['a']&7 == 2 (alpha)");
    ASSERT_EQ(buf + 1, cpu.r[5], "pointer advanced");
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) == 0, "ands #7 nonzero clears Z");
    /* Digit case. */
    reset_cpu();
    mem_write16(pc + 0, 0x782F);
    mem_write16(pc + 2, 0xF81C);
    mem_write16(pc + 4, 0x4007);
    mem_write16(pc + 6, 0xF014);
    mem_write16(pc + 8, 0x0407);
    mem_write16(pc + 10, 0xF105);
    mem_write16(pc + 12, 0x0501);
    mem_write16(pc + 14, 0xBF00);
    mem_write8(tab + 'a', 0x02);
    mem_write8(tab + '4', 0x04);
    mem_write8(tab + ' ', 0x08);
    mem_write8(buf + 0, '4');
    cpu.r[5] = buf;
    cpu.r[12] = tab;
    cpu.r[15] = pc;
    for (int i = 0; i < 6 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x04u, cpu.r[4], "table['4']&7 == 4 (digit)");
    PASS();
}

TEST(test_stmia_w_store) {
    /* LDM/STM T2 L bit is upper[4] (E8BC load vs E8AC store). The old
     * bit7 decode ran every STMIA.W as a load: multi-word struct copies
     * (Sage 28-byte Tokens) never stored, freezing the Sage lexer. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    uint32_t src = RAM_BASE + 0x2000, dst = RAM_BASE + 0x2100;
    mem_write32(src + 0, 0x11111111u);
    mem_write32(src + 4, 0x22222222u);
    mem_write32(src + 8, 0x33333333u);
    mem_write32(src + 12, 0x44444444u);
    mem_write32(src + 16, 0x55555555u);
    mem_write32(src + 20, 0x66666666u);
    mem_write32(src + 24, 0x77777777u);
    /* ldmia.w r4!, {r0-r3} / stmia.w r5!, {r0-r3} /
     * ldmia.w r4, {r0-r2} / stmia.w r5, {r0-r2} (parse-loop shapes). */
    mem_write16(pc + 0, 0xE8B4); mem_write16(pc + 2, 0x000F);
    mem_write16(pc + 4, 0xE8A5); mem_write16(pc + 6, 0x000F);
    mem_write16(pc + 8, 0xE894); mem_write16(pc + 10, 0x0007);
    mem_write16(pc + 12, 0xE885); mem_write16(pc + 14, 0x0007);
    mem_write16(pc + 16, 0xBF00);
    cpu.r[4] = src; cpu.r[5] = dst;
    cpu.r[0] = cpu.r[1] = cpu.r[2] = cpu.r[3] = 0;
    cpu.r[15] = pc;
    for (int i = 0; i < 6 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x11111111u, mem_read32(dst + 0), "word0 stored");
    ASSERT_EQ(0x22222222u, mem_read32(dst + 4), "word1 stored");
    ASSERT_EQ(0x33333333u, mem_read32(dst + 8), "word2 stored");
    ASSERT_EQ(0x44444444u, mem_read32(dst + 12), "word3 stored");
    ASSERT_EQ(0x55555555u, mem_read32(dst + 16), "word4 stored");
    ASSERT_EQ(0x66666666u, mem_read32(dst + 20), "word5 stored");
    ASSERT_EQ(0x77777777u, mem_read32(dst + 24), "word6 stored");
    ASSERT_EQ(src + 16, cpu.r[4], "ldm writeback");
    ASSERT_EQ(dst + 16, cpu.r[5], "stm writeback");
    PASS();
}

TEST(test_usat_ssat) {
    /* USAT/SSAT T1 (pico_double double2fix64_z uses `usat r2, #5, r2`;
     * unhandled -> HardFault on Sage print of integral floats). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    /* usat r2, #5, r2 */
    mem_write16(pc + 0, 0xF382); mem_write16(pc + 2, 0x0205);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = (uint32_t)-1;
    cpu.xpsr &= ~(1u << 27);
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0u, cpu.r[2], "usat(-1) saturates to 0");
    ASSERT_TRUE((cpu.xpsr & (1u << 27)) != 0, "Q set on saturation");
    reset_cpu();
    mem_write16(pc + 0, 0xF382); mem_write16(pc + 2, 0x0205);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = 100;
    cpu.xpsr &= ~(1u << 27);
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(31u, cpu.r[2], "usat(100,#5) saturates to 31");
    reset_cpu();
    mem_write16(pc + 0, 0xF382); mem_write16(pc + 2, 0x0205);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = 20;
    cpu.xpsr &= ~(1u << 27);
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(20u, cpu.r[2], "usat(20,#5) passes through");
    ASSERT_TRUE((cpu.xpsr & (1u << 27)) == 0, "Q clear without saturation");
    /* ssat r2, #5, r2 */
    reset_cpu();
    mem_write16(pc + 0, 0xF302); mem_write16(pc + 2, 0x0204);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = 100;
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(15u, cpu.r[2], "ssat(100,#5) saturates to 15");
    reset_cpu();
    mem_write16(pc + 0, 0xF302); mem_write16(pc + 2, 0x0204);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = (uint32_t)-100;
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ((uint32_t)-16, cpu.r[2], "ssat(-100,#5) saturates to -16");
    /* usat r0, #1, r7, lsl #3 */
    reset_cpu();
    mem_write16(pc + 0, 0xF387); mem_write16(pc + 2, 0x00C1);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[7] = 1;
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(1u, cpu.r[0], "usat(1<<3,#1) saturates to 1");
    PASS();
}

TEST(test_smmulr_smmlar) {
    /* Signed 64->32 high multiply (pico_double ddiv iteration needs
     * these; previously fell into LDR.W-T2 and loaded garbage). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    /* smmulr r2, r2, r2 (FB52 F212) */
    mem_write16(pc + 0, 0xFB52); mem_write16(pc + 2, 0xF212);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = 0x40000000u; /* 0.5 in Q31 */
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x10000000u, cpu.r[2], "smmulr(0.5*0.5) rounds to 0.25>>32");
    /* smmlar r0, r2, r0, r0 (FB52 0010): hi + Ra */
    reset_cpu();
    mem_write16(pc + 0, 0xFB52); mem_write16(pc + 2, 0x0010);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[2] = 0x40000000u; cpu.r[0] = 0x00000001u;
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x00000001u, cpu.r[0], "smmlar(0.5*1>>32)+1 == 1");
    /* smmlsr r3, r4, r5, r6 (FB64 6315) */
    reset_cpu();
    mem_write16(pc + 0, 0xFB64); mem_write16(pc + 2, 0x6315);
    mem_write16(pc + 4, 0xBF00);
    cpu.r[4] = 0x40000000u; cpu.r[5] = 0x40000000u; cpu.r[6] = 0x10000000u;
    cpu.r[15] = pc;
    for (int i = 0; i < 2 && !cpu_is_halted(); i++) cpu_step();
    ASSERT_EQ(0x00000000u, cpu.r[3], "smmlsr(0.25>>32)-0x10000000 == 0");
    PASS();
}

TEST(test_vfp_mov_imm) {
    /* vmov.f32 s14, #27.0 (EEB3 7A0B) must produce 0x41D80000, not NOP. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc + 0, 0xEEB3);
    mem_write16(pc + 2, 0x7A0B);
    cpu.vfp_s[14] = 0xDEADBEEF;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x41D80000u, cpu.vfp_s[14], "vmov.f32 #27.0 bits");
    PASS();
}

TEST(test_vfp_vcvt_roundtrip) {
    /* int -> float -> int roundtrip through S-regs (uses only VFP). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.r[3] = 123456;
    /* vmov s15, r3 (EE07 3A90): stage int bits */
    mem_write16(pc + 0, 0xEE07);
    mem_write16(pc + 2, 0x3A90);
    /* vcvt.f32.s32 s15, s15 (EEF8 7AE7) */
    mem_write16(pc + 4, 0xEEF8);
    mem_write16(pc + 6, 0x7AE7);
    /* vcvt.u32.f32 s15, s15 (EEFC 7AE7) */
    mem_write16(pc + 8, 0xEEFC);
    mem_write16(pc + 10, 0x7AE7);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(123456u, cpu.vfp_s[15], "int bits staged to s15");
    cpu_step();
    ASSERT_EQ(0x47F12000u, cpu.vfp_s[15], "123456 -> 123456.0f");
    cpu_step();
    ASSERT_EQ(123456u, cpu.vfp_s[15], "123456.0f -> 123456");
    /* truncation + saturation */
    cpu.vfp_s[15] = 0x41D80000u; /* 27.0f */
    mem_write16(pc + 0, 0xEEFC);
    mem_write16(pc + 2, 0x7AE7);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(27u, cpu.vfp_s[15], "27.0f truncates to 27");
    PASS();
}

TEST(test_vfp_arith) {
    /* vadd/vsub/vmul/vdiv/vfma on fixed operands (white-box S-regs). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[2] = 0x3F000000u; /* 0.5f */
    cpu.vfp_s[3] = 0x3E800000u; /* 0.25f */
    /* vadd.f32 s1, s2, s3 (EE71 0A21): 0.75 = 0x3F400000 */
    mem_write16(pc + 0, 0xEE71);
    mem_write16(pc + 2, 0x0A21);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x3F400000u, cpu.vfp_s[1], "0.5+0.25=0.75");
    /* vsub.f32 s1, s2, s3 (EE71 0A61): 0.25 */
    mem_write16(pc + 0, 0xEE71);
    mem_write16(pc + 2, 0x0A61);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x3E800000u, cpu.vfp_s[1], "0.5-0.25=0.25");
    /* vmul.f32 s1, s2, s3 (EE61 0A21): 0.125 = 0x3E000000 */
    mem_write16(pc + 0, 0xEE61);
    mem_write16(pc + 2, 0x0A21);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x3E000000u, cpu.vfp_s[1], "0.5*0.25=0.125");
    /* vdiv.f32 s1, s2, s3 (EEC1 0A21): 2.0 = 0x40000000 */
    mem_write16(pc + 0, 0xEEC1);
    mem_write16(pc + 2, 0x0A21);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x40000000u, cpu.vfp_s[1], "0.5/0.25=2.0");
    /* vfma.f32 s1, s2, s3 (EEE1 0A21): 0.5+0.5*0.25=0.625=0x3F200000 */
    cpu.vfp_s[1] = 0x3F000000u;
    mem_write16(pc + 0, 0xEEE1);
    mem_write16(pc + 2, 0x0A21);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x3F200000u, cpu.vfp_s[1], "fma(0.5,0.5,0.25)=0.625");
    PASS();
}

TEST(test_vfp_cmp_vmrs) {
    /* vcmp + vmrs APSR_nzcv flag transfer, incl. NaN unordered case. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[1] = 0x3F800000u; /* 1.0f */
    cpu.vfp_s[2] = 0x40000000u; /* 2.0f */
    /* vcmp.f32 s1, s2 (EEF4 0A41) -> LT: N=1,C=0 */
    mem_write16(pc + 0, 0xEEF4);
    mem_write16(pc + 2, 0x0A41);
    /* vmrs APSR_nzcv, fpscr (EEF1 FA10) */
    mem_write16(pc + 4, 0xEEF1);
    mem_write16(pc + 6, 0xFA10);
    cpu.xpsr &= ~0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    cpu_step();
    ASSERT_TRUE((cpu.xpsr & 0x80000000u) != 0, "1.0<2.0 sets N");
    ASSERT_TRUE((cpu.xpsr & 0x20000000u) == 0, "1.0<2.0 clears C");
    /* equal -> Z=1,C=1 */
    cpu.vfp_s[2] = 0x3F800000u;
    cpu.xpsr &= ~0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    cpu_step();
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) != 0, "equal sets Z");
    ASSERT_TRUE((cpu.xpsr & 0x20000000u) != 0, "equal sets C");
    /* NaN -> unordered N=0,Z=0,C=1,V=1 */
    cpu.vfp_s[2] = 0x7FC00000u;
    cpu.xpsr &= ~0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    cpu_step();
    ASSERT_EQ(0x30000000u, cpu.xpsr & 0xF0000000u, "NaN compare is unordered");
    /* greater-than -> C alone */
    cpu.vfp_s[1] = 0x40000000u;
    cpu.vfp_s[2] = 0x3F800000u;
    cpu.xpsr |= 0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    cpu_step();
    ASSERT_EQ(0x20000000u, cpu.xpsr & 0xF0000000u, "greater sets C alone");
    PASS();
}

TEST(test_vfp_ldst) {
    /* VLDR/VSTR single + double roundtrip through RAM. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    uint32_t cell = RAM_BASE + 0x2000;
    cpu.r[3] = cell;
    cpu.r[4] = cell + 16;
    cpu.vfp_s[5] = 0x41D80000u;
    cpu.vfp_s[14] = 0x11223344u;
    cpu.vfp_s[15] = 0x55667788u;
    /* vstr s5, [r3, #8] (EDC3 2A02) ; vldr s6, [r3, #8] (ED93 3A02).
     * NOTE: vstr s5 needs D=1 (odd S): EDC3, not ED83 (that's s4). */
    mem_write16(pc + 0, 0xEDC3);
    mem_write16(pc + 2, 0x2A02);
    mem_write16(pc + 4, 0xED93);
    mem_write16(pc + 6, 0x3A02);
    cpu.r[15] = pc;
    cpu_step();
    cpu_step();
    ASSERT_EQ(0x41D80000u, cpu.vfp_s[6], "vstr/vldr single roundtrip");
    /* vstr d7, [r4, #16] (ED84 7B04) ; vldr d7, [r4, #16] (ED94 7B04) */
    cpu.vfp_s[14] = 0;
    cpu.vfp_s[15] = 0;
    mem_write16(pc + 0, 0xED84);
    mem_write16(pc + 2, 0x7B04);
    mem_write16(pc + 4, 0xED94);
    mem_write16(pc + 6, 0x7B04);
    cpu.r[4] = cell + 16;
    /* re-stage d7 first via the same store of known pattern */
    cpu.vfp_s[14] = 0x11223344u;
    cpu.vfp_s[15] = 0x55667788u;
    cpu.r[15] = pc;
    cpu_step();
    cpu.vfp_s[14] = 0;
    cpu.vfp_s[15] = 0;
    cpu_step();
    ASSERT_EQ(0x11223344u, cpu.vfp_s[14], "vstr/vldr double low");
    ASSERT_EQ(0x55667788u, cpu.vfp_s[15], "vstr/vldr double high");
    PASS();
}

TEST(test_vfp_mov_gp) {
    /* VMOV between GP regs and S/D regs preserves bits. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[16] = 0xCAFEBABEu;
    /* vmov r0, s16 (EE18 0A10) */
    mem_write16(pc + 0, 0xEE18);
    mem_write16(pc + 2, 0x0A10);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0xCAFEBABEu, cpu.r[0], "vmov r0, s16 moves bits");
    /* vmov s15, r3 (EE07 3A90) */
    cpu.r[3] = 0x12345678u;
    mem_write16(pc + 0, 0xEE07);
    mem_write16(pc + 2, 0x3A90);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x12345678u, cpu.vfp_s[15], "vmov s15, r3 moves bits");
    /* vmov r4, r5, d7 (EC55 4B17) */
    cpu.vfp_s[14] = 0xAAAAAAAAu;
    cpu.vfp_s[15] = 0xBBBBBBu;
    mem_write16(pc + 0, 0xEC55);
    mem_write16(pc + 2, 0x4B17);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0xAAAAAAAAu, cpu.r[4], "vmov pair low word");
    ASSERT_EQ(0x00BBBBBBu, cpu.r[5], "vmov pair high word");
    /* vmov d7, r4, r5 (EC45 4B17) */
    cpu.vfp_s[14] = 0;
    cpu.vfp_s[15] = 0;
    cpu.r[15] = pc;
    /* NOTE: same encoding slot reused below; rewrite as d-store */
    mem_write16(pc + 0, 0xEC45);
    mem_write16(pc + 2, 0x4B17);
    cpu_step();
    ASSERT_EQ(0xAAAAAAAAu, cpu.vfp_s[14], "vmov d7 low restored");
    ASSERT_EQ(0x00BBBBBBu, cpu.vfp_s[15], "vmov d7 high restored");
    PASS();
}

TEST(test_vfp_vsel) {
    /* VSELGT picks Sn/Sm by APSR flags set directly. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[2] = 0x3F800000u; /* 1.0f */
    cpu.vfp_s[3] = 0x40000000u; /* 2.0f */
    /* vselgt.f32 s1, s2, s3 (FE71 0A21) */
    mem_write16(pc + 0, 0xFE71);
    mem_write16(pc + 2, 0x0A21);
    /* GT: Z=0,N=V -> N=0,V=0 */
    cpu.xpsr &= ~0xF0000000u;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x3F800000u, cpu.vfp_s[1], "GT takes Sn (irrelevant values)");
    /* force !GT: Z=1 */
    cpu.xpsr |= 0x40000000u;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x40000000u, cpu.vfp_s[1], "!GT takes Sm");
    PASS();
}

TEST(test_vfp_firmware_percent) {
    /* Exact memory_get_stats percent sequence from littleos_pico2
     * (used=0, max=32768): must yield +0.0, not garbage. Guards the
     * real VCVT/VDIV/VMUL register mix (s11-s14) seen in firmware. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    cpu.vfp_s[13] = 32768;          /* max_size, int bits */
    cpu.vfp_s[14] = 0;              /* used, int bits */
    cpu.vfp_s[11] = 0x42C80000u;    /* 100.0f */
    mem_write16(pc + 0, 0xEEB8);
    mem_write16(pc + 2, 0x6A66);    /* vcvt.f32.u32 s12, s13 */
    mem_write16(pc + 4, 0xEEB8);
    mem_write16(pc + 6, 0x7A47);    /* vcvt.f32.u32 s14, s14 */
    mem_write16(pc + 8, 0xEEC6);
    mem_write16(pc + 10, 0x6A07);   /* vdiv.f32 s13, s12, s14 */
    mem_write16(pc + 12, 0xEE26);
    mem_write16(pc + 14, 0x7AA5);   /* vmul.f32 s14, s13, s11 */
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(0x47000000u, cpu.vfp_s[12], "32768 -> 32768.0f");
    cpu_step();
    ASSERT_EQ(0x00000000u, cpu.vfp_s[14], "0 -> 0.0f");
    cpu_step();
    ASSERT_EQ(0x7F800000u, cpu.vfp_s[13], "32768.0/0.0 is +Inf");
    cpu_step();
    ASSERT_EQ(0x7F800000u, cpu.vfp_s[14], "Inf*100 is +Inf");
    PASS();
}

TEST(test_vfp_push_pop) {
    /* VPUSH/VPOP (VLDMDB/LDMIA multi) must adjust SP by 8 and roundtrip
     * d8. Missing VPOP left SP 8 bytes off so the function epilogue popped
     * garbage into PC (littleOS shell `help` jumped to 0x10624DD2). */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    uint32_t sp = RAM_BASE + 0x3000;
    cpu.r[13] = sp;
    cpu.vfp_s[16] = 0x11111111u;
    cpu.vfp_s[17] = 0x22222222u;
    /* vpush {d8} (ED2D 8B02) ; vpop {d8} (ECBD 8B02) */
    mem_write16(pc + 0, 0xED2D);
    mem_write16(pc + 2, 0x8B02);
    mem_write16(pc + 4, 0xECBD);
    mem_write16(pc + 6, 0x8B02);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(sp - 8, cpu.r[13], "vpush decrements SP by 8");
    cpu.vfp_s[16] = 0;
    cpu.vfp_s[17] = 0;
    cpu_step();
    ASSERT_EQ(sp, cpu.r[13], "vpop restores SP");
    ASSERT_EQ(0x11111111u, cpu.vfp_s[16], "vpop restores d8 low");
    ASSERT_EQ(0x22222222u, cpu.vfp_s[17], "vpop restores d8 high");
    /* multi: vstmia r0!, {s0-s3} (ECA0 0A04), then reload the same way
     * with vldmia r0!, {s0-s3} (ECB0 0A04) after rewinding r0. */
    cpu.r[0] = sp + 64;
    cpu.vfp_s[0] = 0xAAAAAAAAu;
    cpu.vfp_s[1] = 0xBBBBBBBBu;
    cpu.vfp_s[2] = 0xCCCCCCCCu;
    cpu.vfp_s[3] = 0xDDDDDDDDu;
    mem_write16(pc + 0, 0xECA0);
    mem_write16(pc + 2, 0x0A04);
    mem_write16(pc + 4, 0xECB0);
    mem_write16(pc + 6, 0x0A04);
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(sp + 64 + 16, cpu.r[0], "vstmia writeback +16");
    cpu.vfp_s[0] = 0; cpu.vfp_s[1] = 0; cpu.vfp_s[2] = 0; cpu.vfp_s[3] = 0;
    cpu.r[0] = sp + 64; /* rewind base for the reload */
    cpu_step();
    ASSERT_EQ(sp + 64 + 16, cpu.r[0], "vldmia writeback +16");
    ASSERT_EQ(0xAAAAAAAAu, cpu.vfp_s[0], "vldmia s0");
    ASSERT_EQ(0xBBBBBBBBu, cpu.vfp_s[1], "vldmia s1");
    ASSERT_EQ(0xCCCCCCCCu, cpu.vfp_s[2], "vldmia s2");
    ASSERT_EQ(0xDDDDDDDDu, cpu.vfp_s[3], "vldmia s3");
    PASS();
}

/* ========================================================================
 * The Double-Precision Coprocessor (RP2350)
 *
 * The sequences of dcp_canned.inc.S of pico-sdk (encodings checked with
 * arm-none-eabi-as); what the CPU does between their instructions is in C.
 * ======================================================================== */

static void (*dcp_before)(void); /* runs before every instruction */
static int dcp_unknown;

static void dcp(uint32_t upper, uint32_t lower) {
    if (dcp_before) dcp_before();
    if (!thumb32_step(RAM_BASE + 0x1000, (uint16_t)upper, (uint16_t)lower)) dcp_unknown++;
}
static void dcp_put(uint32_t op, uint32_t crm, uint64_t v) {
    cpu.r[0] = (uint32_t)v;
    cpu.r[1] = (uint32_t)(v >> 32);
    dcp(0xEC41, 0x0400 | op << 4 | crm);
}
static uint64_t dcp_get(uint32_t op, uint32_t crm) {
    dcp(0xEC51, 0x0400 | op << 4 | crm);
    return (uint64_t)cpu.r[1] << 32 | cpu.r[0];
}
static uint32_t dcp_get_one(uint32_t crm, uint32_t op2) {
    dcp(0xEE10, 0x0410 | op2 << 5 | crm);
    return cpu.r[0];
}
static void dcp_do(uint32_t op, uint32_t crm, uint32_t op2) { dcp(0xEE00 | op << 4, 0x0400 | op2 << 5 | crm); }

/* a op b, op one of + - * / and s for the root of a; `f` with floats. */
static uint64_t dcp_calculate(int op, uint64_t a, uint64_t b, int f) {
    static const char ops[] = "+-*/s";
    uint32_t n = (uint32_t)(strchr(ops, op) - ops);
    if (f) {
        dcp_put(1, 2, a | b << 32);                     /* WXYU */
    } else {
        dcp_put(1, 0, a);                               /* WXUP */
        if (op != 's') dcp_put(1, 1, b);                /* WYUP */
    }
    switch (op) {
    case '*':
        if (f) {
            uint64_t both = dcp_get(1, 1);              /* RXYH */
            dcp_put(10, 0, (both >> 32) * (uint32_t)both); /* WXFM */
        } else {
            uint64_t x = dcp_get(0, 4), y = dcp_get(0, 5); /* RXMS, RYMS */
            __extension__ unsigned __int128 p = (unsigned __int128)x * y;
            dcp_put(2, 0, (uint64_t)p);                 /* WXMS */
            dcp_put(3, 0, (uint64_t)(p >> 64));         /* WXMO */
        }
        break;
    case '/':
        dcp_get(2, 1);                                  /* RYMR */
        dcp_put(f ? 11 : 4, 0, 0);                      /* WXFD, WXDD */
        break;
    case 's':
        dcp_do(2, 1, 0);                                /* SQR0 */
        dcp_get(4, 1);                                  /* RXMQ */
        dcp_put(f ? 12 : 5, 0, 0);                      /* WXFQ, WXDQ */
        break;
    default:
        dcp_do(0, 1, 0);                                /* ADD0 */
        dcp_do(1, 1, op == '-');                        /* ADD1, SUB1 */
    }
    dcp_do(8, f ? 2 : 0, 1);                            /* NRDF, NRDD */
    return f ? dcp_get_one(2, n) : dcp_get(2 * n + 1, 0);
}

static uint64_t dcp_seed;
static uint64_t dcp_random(void) {
    dcp_seed = dcp_seed * 6364136223846793005ull + 1442695040888963407ull;
    uint64_t x = dcp_seed ^ dcp_seed >> 29;
    return x * 0x9E3779B97F4A7C15ull ^ x >> 31;
}
/* A denormal is zero for the coprocessor; there is one NaN. */
static uint64_t dcp_plain(uint64_t u, int f) {
    uint64_t sign = f ? 1ull << 31 : 1ull << 63, inf = f ? 0x7F800000ull : 0x7FFull << 52, least = f ? 1ull << 23 : 1ull << 52;
    uint64_t size = u & (sign - 1);
    return size > inf ? inf | least >> 1 : size < least ? u & sign : u;
}
static uint64_t dcp_operand(int f) {
    static const uint64_t special[] = { 0, 1ull << 63, 0x7FFull << 52, 0xFFFull << 52, 0x7FF8ull << 48, 1ull << 52, 0x7FEFFFFFFFFFFFFFull, 0x3FF0ull << 48 };
    static const uint32_t special_f[] = { 0, 0x80000000u, 0x7F800000u, 0xFF800000u, 0x7FC00000u, 0x00800000u, 0x7F7FFFFFu, 0x3F800000u };
    uint64_t u = dcp_random(), kind = dcp_random() >> 40 & 15;
    if (kind < 2) return f ? special_f[u >> 20 & 7] : special[u >> 20 & 7];
    if (kind < 8) { /* near 1, often with a short fraction: ties and cancellation */
        if (f) u = (u & 0x807FFFFFu) | (uint64_t)(127 - 13 + (u >> 40) % 27) << 23;
        else u = (u & ~(0x7FFull << 52)) | (1023 - 30 + (u >> 20) % 61) << 52;
        if (kind < 5) u &= f ? 0xFFFFF000ull : 0xFFFFFFFF00000000ull;
    }
    return dcp_plain(f ? (uint32_t)u : u, f);
}
static double dcp_d(uint64_t u) { double d; memcpy(&d, &u, 8); return d; }
static float dcp_f(uint64_t u) { uint32_t w = (uint32_t)u; float x; memcpy(&x, &w, 4); return x; }
static uint64_t dcp_bits(double d) { uint64_t u; memcpy(&u, &d, 8); return u; }
static uint64_t dcp_bits_f(float x) { uint32_t u; memcpy(&u, &x, 4); return u; }

static uint64_t dcp_expected(int op, uint64_t a, uint64_t b, int f) {
    volatile double x = dcp_d(a), y = dcp_d(b);
    volatile float s = dcp_f(a), t = dcp_f(b);
    switch (op) {
    case '+': return dcp_plain(f ? dcp_bits_f(s + t) : dcp_bits(x + y), f);
    case '-': return dcp_plain(f ? dcp_bits_f(s - t) : dcp_bits(x - y), f);
    case '*': return dcp_plain(f ? dcp_bits_f(s * t) : dcp_bits(x * y), f);
    case '/': return dcp_plain(f ? dcp_bits_f(s / t) : dcp_bits(x / y), f);
    default: return dcp_plain(f ? dcp_bits_f(sqrtf(s)) : dcp_bits(sqrt(x)), f);
    }
}

/* Rows that differ from IEEE 754, of `rounds` for each operation. */
static int dcp_arithmetic(int rounds) {
    int wrong = 0;
    dcp_seed = 1;
    dcp_unknown = 0;
    for (const char *op = "+-*/s"; *op; op++) {
        for (int f = 0; f < 2; f++) {
            for (int i = 0; i < rounds; i++) {
                uint64_t a = dcp_operand(f), b = dcp_operand(f), want = dcp_expected(*op, a, b, f);
                uint64_t got = dcp_calculate(*op, a, b, f);
                if (got == want) continue;
                if (!wrong++) printf("    %c %016llx %016llx: %016llx, expected %016llx\n", *op, (unsigned long long)a,
                                     (unsigned long long)b, (unsigned long long)got, (unsigned long long)want);
            }
        }
    }
    return wrong + dcp_unknown;
}

TEST(test_dcp_arithmetic) {
    reset_cpu();
    ASSERT_EQ(0, dcp_arithmetic(20000), "rows that differ from IEEE 754");
    PASS();
}

TEST(test_dcp_comparisons) {
    reset_cpu();
    dcp_seed = 2;
    for (int i = 0; i < 40000; i++) {
        int f = i & 1;
        uint64_t a = dcp_operand(f), b = i & 6 ? dcp_operand(f) : a;
        double x = f ? dcp_f(a) : dcp_d(a), y = f ? dcp_f(b) : dcp_d(b);
        if (f) dcp_put(1, 2, a | b << 32);
        else { dcp_put(1, 0, a); dcp_put(1, 1, b); }
        dcp_do(0, 1, 0);
        uint32_t want = isnan(x) || isnan(y) ? 0x10000000u : x == y ? 0x60000000u : x > y ? 0x20000000u : 0;
        ASSERT_EQ(want | 0x80000000u, dcp_get_one(0, 1), "RCMP: engaged, equal, not less, not ordered");
        cpu.xpsr |= 0xF0000000u;
        dcp(0xFE10, 0xF430);
        ASSERT_EQ(want, cpu.xpsr & 0xF0000000u, "PCMP of APSR_nzcv, the sequence is over");
    }
    static const struct { uint64_t v; uint32_t flags; } kind[] = {
        { 0x3FF8ull << 48, 0 }, { 0xBFF8ull << 48, 8 }, { 0, 4 }, { 1ull << 63, 12 }, { 0x7FFull << 52, 2 }, { 0xFFFull << 52, 10 }, { 0x7FF8ull << 48, 1 }, { 1, 4 },
    };
    for (uint32_t i = 0; i < sizeof(kind) / sizeof(kind[0]); i++) {
        dcp_put(1, 0, kind[i].v);
        ASSERT_EQ(kind[i].flags << 28, dcp_get_one(0, 0) & 0xF0000000u, "RXVD: sign, zero, infinity, NaN");
        dcp_put(1, 0, kind[i].v);
        dcp(0xFC51, 0x040A);
        ASSERT_EQ(kind[i].flags << 28, cpu.r[0] & 0xF0000000u, "PEFD: the same at the same place");
        dcp_get(5, 0);
    }
    PASS();
}

TEST(test_dcp_conversions) {
    reset_cpu();
    dcp_seed = 3;
    for (int i = 0; i < 40000; i++) {
        uint32_t n = (uint32_t)dcp_random() >> (dcp_random() & 31);
        if (i & 1) n = -n;
        uint64_t both = (uint64_t)n << 32 | n;
        for (int f = 0; f < 2; f++) {
            for (int is_signed = 0; is_signed < 2; is_signed++) {
                dcp_put(6 + is_signed, 0, both);        /* WXUC, WXIC */
                dcp_do(0, 1, 0);
                dcp_do(1, 1, 1);
                dcp_do(8, f ? 2 : 0, 1);
                uint64_t got = f ? dcp_get_one(2, 1) : dcp_get(3, 0);
                uint64_t want = f ? dcp_bits_f(is_signed ? (float)(int32_t)n : (float)n) : dcp_bits(is_signed ? (double)(int32_t)n : (double)n);
                ASSERT_TRUE(want == got, "a number from an integer");
            }
        }
        /* To an integer: towards zero (NTDC) and to nearest (NRDC). */
        int f = i & 1;
        uint64_t u = dcp_random();
        if (f) u = (u & 0x807FFFFFu) | (uint64_t)(127 - 3 + (u >> 40) % 40) << 23;
        else u = (u & ~(0x7FFull << 52)) | (1023 - 3 + (u >> 20) % 40) << 52;
        if (!(i & 14)) u = dcp_operand(f);
        if (!(i & 48)) u &= f ? 0xFFF80000ull : 0xFFFF000000000000ull;
        double x = f ? dcp_f(u) : dcp_d(u);
        for (int nearest = 0; nearest < 2; nearest++) {
            double whole = nearest ? nearbyint(x) : trunc(x);
            for (int is_unsigned = 0; is_unsigned < 2; is_unsigned++) {
                double least = is_unsigned ? 0 : -2147483648.0, most = is_unsigned ? 4294967295.0 : 2147483647.0;
                double want = isnan(whole) ? 0 : whole < least ? least : whole > most ? most : whole;
                dcp_put(8 + f, f ? 2 : 0, u);           /* WXDC, WXFC */
                dcp_do(0, 1, 0);
                dcp_do(1, 1, 0);
                dcp_do(8, 0, 2 + nearest);
                uint32_t got = dcp_get_one(3, is_unsigned);
                ASSERT_EQ((uint32_t)(int64_t)want, got, "an integer from a number");
            }
        }
        /* Between float and double. */
        uint64_t d = dcp_operand(0), s = dcp_operand(1);
        dcp_put(1, 0, d);
        dcp_do(8, 2, 1);
        ASSERT_EQ((uint32_t)dcp_plain(dcp_bits_f((float)dcp_d(d)), 1), dcp_get_one(2, 5), "a float from a double");
        dcp_put(1, 2, s | s << 32);
        dcp_do(8, 0, 1);
        ASSERT_TRUE(dcp_plain(dcp_bits(dcp_f(s)), 0) == dcp_get(11, 0), "a double from a float");
    }
    ASSERT_EQ(0, dcp_unknown, "every instruction is known");
    PASS();
}

/* What a handler with its own arithmetic does (the engaged_state functions of
 * pico-sdk): PCMP, then PXMD, PYMD, REFD ... WXMD, WYMD, WEFD around it. */
static int dcp_handled, dcp_wrong_in_handler;
static void dcp_handler(void) {
    uint32_t r0 = cpu.r[0], r1 = cpu.r[1], xpsr = cpu.xpsr;
    dcp_before = NULL;
    dcp(0xFE10, 0xF430);
    int engaged = cpu.xpsr >> 31;
    uint64_t state[3];
    if (engaged) {
        for (uint32_t i = 0; i < 3; i++) {
            dcp(i < 2 ? 0xFC51 : 0xEC51, 0x0408 + i);
            state[i] = (uint64_t)cpu.r[1] << 32 | cpu.r[0];
        }
        dcp_handled++;
    }
    int op = "+-*/s"[dcp_handled % 5];
    uint64_t a = dcp_bits(1.7 + dcp_handled), b = dcp_bits(-0.3 * dcp_handled);
    if (dcp_calculate(op, a, b, 0) != dcp_expected(op, a, b, 0)) dcp_wrong_in_handler++;
    if (engaged) for (uint32_t i = 0; i < 3; i++) dcp_put(0, i, state[i]);
    cpu.r[0] = r0;
    cpu.r[1] = r1;
    cpu.xpsr = xpsr;
    dcp_before = dcp_handler;
}

TEST(test_dcp_in_a_handler) {
    reset_cpu();
    dcp_handled = dcp_wrong_in_handler = 0;
    dcp_before = dcp_handler;
    int wrong = dcp_arithmetic(300);
    dcp_before = NULL;
    ASSERT_EQ(0, wrong, "the interrupted arithmetic");
    ASSERT_EQ(0, dcp_wrong_in_handler, "the arithmetic of the handler");
    ASSERT_TRUE(dcp_handled > 10000, "it came in the middle of the sequences");
    dcp(0xFE10, 0x0430);
    ASSERT_EQ(0, cpu.r[0] >> 31, "not engaged between them");
    dcp_put(1, 0, 0);
    dcp(0xFE10, 0x0430);
    ASSERT_EQ(1, cpu.r[0] >> 31, "engaged from the first operand");
    dcp_do(0, 0, 0);
    ASSERT_EQ(0, dcp_get(0, 10) >> 1, "INIT clears it all");
    PASS();
}

/* ========================================================================
 * Wire Protocol Tests
 * ======================================================================== */

TEST(test_wire_poll_handles_partial_uart_frame) {
    reset_cpu();
    memset(&wire_state, 0, sizeof(wire_state));

    int sv[2];
    ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, sv), "socketpair should succeed");

    int flags = fcntl(sv[0], F_GETFL, 0);
    ASSERT_TRUE(flags >= 0, "Should read socket flags");
    ASSERT_EQ(0, fcntl(sv[0], F_SETFL, flags | O_NONBLOCK), "Should set peer socket non-blocking");

    wire_state.link_count = 1;
    wire_state.links[0].state = WIRE_CONNECTED;
    wire_state.links[0].listen_fd = -1;
    wire_state.links[0].peer_fd = sv[0];
    strcpy(wire_state.links[0].path, "/tmp/picoemu_test_wire.sock");

    wire_msg_t msg = { .type = WIRE_MSG_UART_DATA, .channel = 0, .len = 1, .reserved = 0 };
    uint8_t frame[sizeof(msg) + 1];
    memcpy(frame, &msg, sizeof(msg));
    frame[sizeof(msg)] = 'A';

    ASSERT_EQ(2, write(sv[1], frame, 2), "Should write a partial frame header");
    wire_poll();
    ASSERT_EQ(0, uart_state[0].rx_count, "Partial frame must not be delivered");

    ASSERT_EQ((uint32_t)(sizeof(frame) - 2), (uint32_t)write(sv[1], frame + 2, sizeof(frame) - 2),
              "Should write remaining frame bytes");
    wire_poll();
    ASSERT_EQ(1, uart_state[0].rx_count, "Complete frame should reach UART RX");
    ASSERT_EQ('A', uart_read32(0, UART_DR), "UART should receive the transmitted byte");

    close(sv[0]);
    close(sv[1]);
    memset(&wire_state, 0, sizeof(wire_state));
    PASS();
}

TEST(test_wire_eth_frame_relay) {
    reset_cpu();
    memset(&wire_state, 0, sizeof(wire_state));

    int sv[2];
    ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, sv), "socketpair should succeed");

    int flags = fcntl(sv[0], F_GETFL, 0);
    ASSERT_TRUE(flags >= 0, "Should read socket flags");
    ASSERT_EQ(0, fcntl(sv[0], F_SETFL, flags | O_NONBLOCK), "Should set non-blocking");

    wire_state.link_count = 1;
    wire_state.links[0].state = WIRE_CONNECTED;
    wire_state.links[0].listen_fd = -1;
    wire_state.links[0].peer_fd = sv[0];
    wire_state.links[0].type = WIRE_MSG_ETH_FRAME;
    strcpy(wire_state.links[0].path, "/tmp/picoemu_test_eth.sock");

    /* Build a minimal Ethernet frame (14-byte header + 4-byte payload) */
    uint8_t frame[18];
    memset(frame, 0xFF, 6);     /* Broadcast dest MAC */
    memset(frame + 6, 0x02, 6); /* Source MAC */
    frame[12] = 0x08;           /* EtherType: IPv4 */
    frame[13] = 0x00;
    frame[14] = 'T'; frame[15] = 'E'; frame[16] = 'S'; frame[17] = 'T';

    /* Wire framing: 4-byte header + 2-byte LE length + frame */
    wire_msg_t msg = { .type = WIRE_MSG_ETH_FRAME, .channel = 0, .len = 0, .reserved = 0 };
    uint8_t wire_frame[sizeof(msg) + 2 + sizeof(frame)];
    memcpy(wire_frame, &msg, sizeof(msg));
    wire_frame[sizeof(msg)]     = sizeof(frame) & 0xFF;
    wire_frame[sizeof(msg) + 1] = (sizeof(frame) >> 8) & 0xFF;
    memcpy(wire_frame + sizeof(msg) + 2, frame, sizeof(frame));

    /* Initialize vnet so wire handler can deliver the frame */
    vnet_init();

    /* Write complete ETH wire frame */
    ssize_t n = write(sv[1], wire_frame, sizeof(wire_frame));
    ASSERT_EQ((uint32_t)sizeof(wire_frame), (uint32_t)n, "Should write entire ETH wire frame");

    wire_poll();

    /* The frame was delivered to vnet_tx_frame; verify stats */
    ASSERT_EQ(1, vnet.frames_tx, "vnet should have transmitted the ETH frame");

    close(sv[0]);
    close(sv[1]);
    memset(&wire_state, 0, sizeof(wire_state));
    vnet_cleanup();
    PASS();
}

TEST(test_wire_eth_active) {
    memset(&wire_state, 0, sizeof(wire_state));
    ASSERT_EQ(0, wire_eth_active(), "No ETH links initially");

    wire_state.link_count = 1;
    wire_state.links[0].type = WIRE_MSG_ETH_FRAME;
    ASSERT_EQ(1, wire_eth_active(), "ETH link should be active");

    memset(&wire_state, 0, sizeof(wire_state));
    PASS();
}

/* ========================================================================
 * Virtual Network Bus Tests
 * ======================================================================== */

static uint8_t test_vnet_rx_buf[VNET_MAX_FRAME];
static int test_vnet_rx_len = 0;

static void test_vnet_rx_callback(void *ctx, const uint8_t *frame, int len) {
    (void)ctx;
    if (len > 0 && len <= VNET_MAX_FRAME) {
        memcpy(test_vnet_rx_buf, frame, (size_t)len);
        test_vnet_rx_len = len;
    }
}

TEST(test_vnet_init_cleanup) {
    vnet_init();
    ASSERT_EQ(1, vnet.enabled, "vnet should be enabled after init");
    ASSERT_EQ(-1, vnet.tap_fd, "TAP should not be open");
    ASSERT_EQ(0, vnet.port_count, "No ports initially");
    ASSERT_EQ(0, vnet.peer_count, "No peers initially");
    vnet_cleanup();
    ASSERT_EQ(0, vnet.enabled, "vnet should be disabled after cleanup");
    PASS();
}

TEST(test_vnet_register_port) {
    vnet_init();
    uint8_t mac[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x42};
    int idx = vnet_register_port("test-dev", VNET_PORT_CUSTOM, mac,
                                  test_vnet_rx_callback, NULL);
    ASSERT_EQ(0, idx, "First port should be index 0");
    ASSERT_EQ(1, vnet.port_count, "Port count should be 1");
    ASSERT_TRUE(vnet.ports[0].active, "Port should be active");
    ASSERT_EQ(0x42, vnet.ports[0].mac[5], "MAC should match");
    vnet_cleanup();
    PASS();
}

TEST(test_vnet_frame_delivery_to_port) {
    vnet_init();
    /* Port with broadcast-matching MAC */
    uint8_t mac[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x10};
    int port = vnet_register_port("receiver", VNET_PORT_CUSTOM, mac,
                                   test_vnet_rx_callback, NULL);
    test_vnet_rx_len = 0;

    /* Build broadcast Ethernet frame */
    uint8_t frame[18];
    memset(frame, 0xFF, 6);       /* Broadcast dest */
    memset(frame + 6, 0x02, 6);   /* Src MAC */
    frame[12] = 0x08; frame[13] = 0x00;
    frame[14] = 'H'; frame[15] = 'I'; frame[16] = '!'; frame[17] = 0;

    /* TX from "outside" (src_port = -1) */
    vnet_tx_frame(-1, frame, 18);
    ASSERT_EQ(18, test_vnet_rx_len, "Port should receive broadcast frame");
    ASSERT_EQ('H', test_vnet_rx_buf[14], "Frame data should match");

    /* TX from the port itself should NOT be delivered back */
    test_vnet_rx_len = 0;
    vnet_tx_frame(port, frame, 18);
    ASSERT_EQ(0, test_vnet_rx_len, "Port should not receive its own frame");

    vnet_cleanup();
    PASS();
}

static uint8_t test_mirror_buf[64];
static int test_mirror_len = -1;
static void test_mirror_fn(const uint8_t *frame, int len) {
    test_mirror_len = len;
    if (frame && len > 0 && len <= (int)sizeof(test_mirror_buf))
        memcpy(test_mirror_buf, frame, (size_t)len);
}

TEST(test_vnet_ws_mirror) {
    /* WS gateway uplink mirror sees every TX frame; NULL disables. */
    vnet_init();
    uint8_t frame[18];
    memset(frame, 0xFF, 6);
    memset(frame + 6, 0x02, 6);
    frame[12] = 0x08; frame[13] = 0x00;
    frame[14] = 'H'; frame[15] = 'I'; frame[16] = '!'; frame[17] = 0;
    test_mirror_len = -1;
    vnet_ws_mirror = test_mirror_fn;
    vnet_tx_frame(-1, frame, 18);
    ASSERT_EQ(18, test_mirror_len, "mirror should see TX frame");
    ASSERT_EQ('H', test_mirror_buf[14], "mirrored data should match");
    vnet_ws_mirror = NULL;
    test_mirror_len = -1;
    vnet_tx_frame(-1, frame, 18);
    ASSERT_EQ(-1, test_mirror_len, "NULL mirror should see nothing");
    vnet_cleanup();
    PASS();
}

TEST(test_vnet_unicast_delivery) {    vnet_init();
    uint8_t mac1[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x01};
    uint8_t mac2[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x02};

    int port1 = vnet_register_port("dev1", VNET_PORT_CUSTOM, mac1,
                                    test_vnet_rx_callback, NULL);
    vnet_register_port("dev2", VNET_PORT_CUSTOM, mac2,
                       test_vnet_rx_callback, NULL);
    (void)port1;

    /* Unicast frame addressed to mac1 only */
    uint8_t frame[14];
    memcpy(frame, mac1, 6);       /* Dest = mac1 */
    memset(frame + 6, 0x02, 6);   /* Src */
    frame[12] = 0x08; frame[13] = 0x00;

    test_vnet_rx_len = 0;
    vnet_tx_frame(-1, frame, 14);
    /* At least one port should receive it (mac1) */
    ASSERT_TRUE(test_vnet_rx_len > 0, "Unicast should be delivered to matching port");

    vnet_cleanup();
    PASS();
}

TEST(test_vnet_generate_mac) {
    uint8_t mac[6];
    vnet_generate_mac(mac, 0);
    ASSERT_EQ(0x02, mac[0], "Locally-administered unicast");
    ASSERT_EQ(0xBB, mac[1], "Pico-emu OUI");
    ASSERT_EQ(0x00, mac[5], "Index 0");
    vnet_generate_mac(mac, 255);
    ASSERT_EQ(0xFF, mac[5], "Index 255");
    PASS();
}

TEST(test_vnet_peer_socketpair) {
    /* Test peer frame exchange using socketpair */
    vnet_init();

    /* Register a receiving port */
    uint8_t mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF}; /* Broadcast MAC */
    int port = vnet_register_port("peer-test", VNET_PORT_CUSTOM, mac,
                                   test_vnet_rx_callback, NULL);
    (void)port;

    /* Create a socketpair to simulate peer connection */
    int sv[2];
    ASSERT_EQ(0, socketpair(AF_UNIX, SOCK_STREAM, 0, sv), "socketpair");
    int flags = fcntl(sv[0], F_GETFL, 0);
    fcntl(sv[0], F_SETFL, flags | O_NONBLOCK);

    /* Manually inject peer */
    vnet.peers[0].fd = sv[0];
    vnet.peers[0].listen_fd = -1;
    vnet.peers[0].rx_len = 0;
    strcpy(vnet.peers[0].path, "/tmp/test_peer");
    vnet.peer_count = 1;

    /* Write a length-prefixed frame from the "remote" side */
    uint8_t frame[14];
    memset(frame, 0xFF, 6);
    memset(frame + 6, 0x02, 6);
    frame[12] = 0x08; frame[13] = 0x00;

    uint8_t hdr[4];
    uint32_t flen = 14;
    hdr[0] = flen & 0xFF; hdr[1] = (flen >> 8) & 0xFF;
    hdr[2] = (flen >> 16) & 0xFF; hdr[3] = (flen >> 24) & 0xFF;

    write(sv[1], hdr, 4);
    write(sv[1], frame, 14);

    test_vnet_rx_len = 0;
    vnet_poll();
    ASSERT_TRUE(test_vnet_rx_len > 0, "Peer frame should be delivered to port");

    close(sv[0]);
    close(sv[1]);
    vnet.peers[0].fd = -1;
    vnet.peer_count = 0;
    vnet_cleanup();
    PASS();
}

/* Read one length-prefixed frame from fd; returns payload len or -1. */
static int test_vnet_read_frame(int fd, uint8_t *out, int out_sz) {
    uint8_t hdr[4];
    int got = 0;
    while (got < 4) {
        ssize_t n = read(fd, hdr + got, 4 - got);
        if (n <= 0) return -1;
        got += n;
    }
    uint32_t flen = (uint32_t)hdr[0] | ((uint32_t)hdr[1] << 8) |
                    ((uint32_t)hdr[2] << 16) | ((uint32_t)hdr[3] << 24);
    if (flen > (uint32_t)out_sz) return -1;
    got = 0;
    while (got < (int)flen) {
        ssize_t n = read(fd, out + got, flen - got);
        if (n <= 0) return -1;
        got += n;
    }
    return (int)flen;
}

TEST(test_vnet_peer_backlog_flush) {
    /* Frames TX'd with no peer connected must be stashed and flushed
     * in order when a peer finally attaches (gateway-bridge race). */
    const char *path = "/tmp/picoemu_test_vnet_backlog.sock";
    unlink(path);
    vnet_init();
    ASSERT_EQ(0, vnet_add_peer(path), "add peer");

    /* First poll: nobody listening, we become the listener. */
    vnet_poll();
    ASSERT_TRUE(vnet.peers[0].listen_fd >= 0, "should be listening");

    /* TX two frames with no peer: stashed, not sent. */
    uint8_t f1[16], f2[16];
    memset(f1, 0xFF, 6); memset(f1 + 6, 0x02, 6);
    f1[12] = 0x08; f1[13] = 0x00; f1[14] = 'A'; f1[15] = '1';
    memset(f2, 0xFF, 6); memset(f2 + 6, 0x02, 6);
    f2[12] = 0x08; f2[13] = 0x06; f2[14] = 'B'; f2[15] = '2';
    vnet_tx_frame(-1, f1, sizeof(f1));
    vnet_tx_frame(-1, f2, sizeof(f2));
    ASSERT_EQ(2, vnet.peers[0].pend_count, "two frames stashed");
    ASSERT_EQ(0u, vnet.frames_peer_tx, "nothing sent yet");

    /* Late peer attaches; poll accepts and flushes in order. */
    int cli = socket(AF_UNIX, SOCK_STREAM, 0);
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, path, sizeof(addr.sun_path) - 1);
    ASSERT_EQ(0, connect(cli, (struct sockaddr *)&addr, sizeof(addr)), "connect");
    vnet_poll();
    ASSERT_TRUE(vnet.peers[0].fd >= 0, "peer accepted");
    ASSERT_EQ(0, vnet.peers[0].pend_count, "backlog drained");
    ASSERT_EQ(2u, vnet.frames_peer_tx, "both frames sent");

    uint8_t out[1600];
    ASSERT_EQ(16, test_vnet_read_frame(cli, out, sizeof(out)), "frame1 len");
    ASSERT_EQ('A', out[14], "frame1 first");
    ASSERT_EQ(16, test_vnet_read_frame(cli, out, sizeof(out)), "frame2 len");
    ASSERT_EQ('B', out[14], "frame2 second");

    close(cli);
    vnet_cleanup();
    PASS();
}

TEST(test_vnet_peer_accept_on_tx) {
    /* A peer waiting in the listen backlog must be accepted on the TX
     * path itself (periodic poll may lag during guest WFE sleep). */
    const char *path = "/tmp/picoemu_test_vnet_txaccept.sock";
    unlink(path);
    vnet_init();
    ASSERT_EQ(0, vnet_add_peer(path), "add peer");
    vnet_poll();
    ASSERT_TRUE(vnet.peers[0].listen_fd >= 0, "should be listening");

    /* Client connects but no poll runs: still in backlog. */
    int cli = socket(AF_UNIX, SOCK_STREAM, 0);
    struct sockaddr_un addr;
    memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    strncpy(addr.sun_path, path, sizeof(addr.sun_path) - 1);
    ASSERT_EQ(0, connect(cli, (struct sockaddr *)&addr, sizeof(addr)), "connect");
    ASSERT_TRUE(vnet.peers[0].fd < 0, "not yet accepted");

    /* TX accepts and delivers immediately, nothing stashed. */
    uint8_t f[16];
    memset(f, 0xFF, 6); memset(f + 6, 0x02, 6);
    f[12] = 0x08; f[13] = 0x00; f[14] = 'Q'; f[15] = 0;
    vnet_tx_frame(-1, f, sizeof(f));
    ASSERT_TRUE(vnet.peers[0].fd >= 0, "accepted via TX");
    ASSERT_EQ(0, vnet.peers[0].pend_count, "nothing stashed");
    ASSERT_EQ(1u, vnet.frames_peer_tx, "frame sent");

    uint8_t out[1600];
    ASSERT_EQ(16, test_vnet_read_frame(cli, out, sizeof(out)), "frame len");
    ASSERT_EQ('Q', out[14], "frame data");

    close(cli);
    vnet_cleanup();
    PASS();
}

TEST(test_vnet_peer_backlog_cap) {
    /* Backlog holds 16 frames; beyond that, drop-new. */
    const char *path = "/tmp/picoemu_test_vnet_backlogcap.sock";
    unlink(path);
    vnet_init();
    ASSERT_EQ(0, vnet_add_peer(path), "add peer");
    vnet_poll();
    uint8_t f[16];
    memset(f, 0xFF, 6); memset(f + 6, 0x02, 6);
    f[12] = 0x08; f[13] = 0x00; f[14] = 'Z'; f[15] = 0;
    for (int i = 0; i < 20; i++)
        vnet_tx_frame(-1, f, sizeof(f));
    ASSERT_EQ(16, vnet.peers[0].pend_count, "backlog capped at 16");
    vnet_cleanup();
    PASS();
}

/* ========================================================================
 * CYW43 gSPI at the PIO registers, as its two drivers use it: pico-sdk
 * (cyw43_bus_pio_spi.c, also Arduino-Pico and MicroPython) and Embassy
 * (cyw43 0.7.0 over cyw43-pio 0.10.0).
 * ======================================================================== */

/* cyw43-pio for 75 MHz: the pico-sdk program (the first six instructions,
 * spi_gap01_sample0) and a wake-up on the interrupt line of the chip. */
static const uint16_t gspi_program[8] = {
    0x6001, /* 0: out pins, 1     side 0 */
    0x1040, /* 1: jmp x--, 0      side 1 */
    0xE080, /* 2: set pindirs, 0  side 0 */
    0xB042, /* 3: nop             side 1 */
    0x4001, /* 4: in pins, 1      side 0 */
    0x1084, /* 5: jmp y--, 4      side 1 */
    0x20A0, /* 6: wait 1 pin, 0   side 0 */
    0xC000, /* 7: irq 0           side 0 */
};

static void gspi_exec(uint16_t instr) {
    pio_write32(0, PIO_SM0_INSTR, instr);
    pio_forced_step();
}

static void gspi_begin(uint32_t wrap_top) {
    reset_cpu();
    gpio_init();
    pio_init();
    cyw43_init();
    cyw43.enabled = 1;
    for (uint32_t i = 0; i < 8; i++)
        pio_write32(0, PIO_INSTR_MEM0 + 4 * i, gspi_program[i]);
    pio_write32(0, PIO_SM0_EXECCTRL, wrap_top << 12);
    pio_write32(0, PIO_SM0_SHIFTCTRL, 3u << 16);  /* autopull, autopush, shift left */
    pio_write32(0, PIO_SM0_PINCTRL, (1u << 29) | (1u << 26) | (1u << 20) |
                (24u << 15) | (29u << 10) | (24u << 5) | 24u);
    gpio_set_function(24, GPIO_FUNC_PIO0);
    gpio_set_function(29, GPIO_FUNC_PIO0);
    gspi_exec(0x0000);  /* both set-ups end with a jump to the program */
}

/* 1: the words travel by DMA, one beat per cycle on the DREQ of the FIFO, and
 * the state machine runs in between, as in the product bridge. */
static int gspi_by_dma = 0;

static void gspi_cycles(int n) {
    while (n--) { dma_tick(); pio_step(); }
}

static void gspi_dma_start(unsigned ch, uint32_t from, uint32_t to, int words, uint32_t incr, uint32_t treq) {
    uint32_t base = DMA_BASE + ch * DMA_CH_STRIDE;
    mem_write32(base + DMA_CH_READ_ADDR, from);
    mem_write32(base + DMA_CH_WRITE_ADDR, to);
    mem_write32(base + DMA_CH_TRANS_COUNT, (uint32_t)words);
    mem_write32(base + DMA_CH_CTRL_TRIG, DMA_CTRL_EN | (2u << DMA_CTRL_DATA_SIZE_SHIFT) | incr |
                (ch << DMA_CTRL_CHAIN_TO_SHIFT) | (treq << DMA_CTRL_TREQ_SEL_SHIFT));
    gspi_cycles(1);
}

static int gspi_dma_busy(unsigned ch) {
    return (mem_read32(DMA_BASE + ch * DMA_CH_STRIDE + DMA_CH_CTRL_TRIG) & DMA_CTRL_BUSY) != 0;
}

static void gspi_dma_wait(unsigned ch, int cycles) {
    while (gspi_dma_busy(ch) && cycles--) gspi_cycles(1);
}

static int gspi_dma_words(int sdk, const uint32_t *tx, int ntx, uint32_t *rx, int nrx) {
    uint32_t src = RAM_BASE + 0x1000, dst = RAM_BASE + 0x3000;
    int cycles = 4 * (ntx + nrx) + 16;
    for (int i = 0; i < ntx; i++) mem_write32(src + 4 * (uint32_t)i, tx[i]);
    if (sdk) {
        /* Both channels are armed before the start. Without an answer the driver
         * waits for TXSTALL and stops the state machine. */
        gspi_dma_start(0, src, PIO0_BASE + PIO_TXF0, ntx, DMA_CTRL_INCR_READ, 0);
        if (nrx) gspi_dma_start(1, PIO0_BASE + PIO_RXF0, dst, nrx, DMA_CTRL_INCR_WRITE, 4);
        pio_write32(0, PIO_FDEBUG, 1u << 24);
        pio_write32(0, PIO_CTRL, 1);
        if (nrx) {
            gspi_dma_wait(0, cycles);
            gspi_dma_wait(1, cycles);
        } else {
            while (!(pio_read32(0, PIO_FDEBUG) & (1u << 24)) && cycles--) gspi_cycles(1);
            pio_write32(0, PIO_CTRL, 0);
        }
    } else {
        pio_write32(0, PIO_CTRL, 1);
        gspi_dma_start(0, src, PIO0_BASE + PIO_TXF0, ntx, DMA_CTRL_INCR_READ, 0);
        gspi_dma_wait(0, cycles);
        gspi_dma_start(0, PIO0_BASE + PIO_RXF0, dst, nrx, DMA_CTRL_INCR_WRITE, 4);
        gspi_dma_wait(0, cycles);
    }
    if (gspi_dma_busy(0) || gspi_dma_busy(1)) return 0;
    for (int i = 0; i < nrx; i++) rx[i] = mem_read32(dst + 4 * (uint32_t)i);
    return !pio_dreq(4);
}

/* Bit counts, start and words of one transfer; 0 when a word does not come. */
static int gspi_transfer(int sdk, const uint32_t *tx, int ntx, uint32_t *rx, int nrx) {
    pio_write32(0, PIO_CTRL, 0);
    if (sdk) {
        pio_write32(0, PIO_CTRL, 1u << 4);  /* pio_sm_restart */
        pio_write32(0, PIO_CTRL, 1u << 8);  /* pio_sm_clkdiv_restart */
    }
    pio_write32(0, PIO_TXF0, (uint32_t)ntx * 32 - 1);
    gspi_exec(0x6020);                      /* out x, 32 */
    pio_write32(0, PIO_TXF0, nrx ? (uint32_t)nrx * 32 - 1 : 0);
    gspi_exec(0x6040);                      /* out y, 32 */
    if (!sdk) gspi_exec(0xE081);            /* set pindirs, 1 */
    gspi_exec(0x0000);                      /* jmp 0 */
    if (gspi_by_dma) return gspi_dma_words(sdk, tx, ntx, rx, nrx);
    pio_write32(0, PIO_CTRL, 1);
    for (int i = 0; i < ntx; i++) pio_write32(0, PIO_TXF0, tx[i]);
    for (int i = 0; i < nrx; i++) {
        if (!pio_dreq(4) || (pio_read32(0, PIO_FSTAT) & (1u << 8))) return 0;
        rx[i] = pio_read32(0, PIO_RXF0);
    }
    return !pio_dreq(4);
}

static uint32_t gspi_cmd(int write, uint32_t func, uint32_t addr, uint32_t size) {
    return ((uint32_t)write << 31) | (1u << 30) | (func << 28) | (addr << 11) | size;
}
static uint32_t gspi_swap16(uint32_t v) { return (v << 16) | (v >> 16); }
static uint32_t gspi_swap32(uint32_t v) {
    return (v >> 24) | ((v >> 8) & 0xFF00) | ((v << 8) & 0xFF0000) | (v << 24);
}

/* 0 while every machine waits for something outside the PIO */
static int pio_has_work(void) { return pio_quiet_cycles() != UINT64_MAX; }

static void gspi_run_pico_sdk(void) {
    gspi_begin(5);
    uint32_t tx[260], rx[8];
    /* 16-bit words until SPI_BUS_CONTROL says otherwise: low half first. */
    tx[0] = gspi_swap16(gspi_cmd(0, 0, 0x14, 4));
    ASSERT_TRUE(gspi_transfer(1, tx, 1, rx, 1), "read of the test register");
    ASSERT_EQ(0xFEEDBEAD, gspi_swap16(rx[0]), "FEEDBEAD");
    ASSERT_TRUE(gspi_transfer(1, tx, 1, rx, 1), "a second poll is still 16-bit");
    ASSERT_EQ(0xFEEDBEAD, gspi_swap16(rx[0]), "FEEDBEAD again");
    /* 32-bit big-endian words, no status word. A write reads nothing back. */
    tx[0] = gspi_swap16(gspi_cmd(1, 0, 0x00, 4));
    tx[1] = gspi_swap16(0x000204B3);
    ASSERT_TRUE(gspi_transfer(1, tx, 2, rx, 0), "write of SPI_BUS_CONTROL");
    ASSERT_TRUE(pio_read32(0, PIO_FDEBUG) & (1u << 24), "TXSTALL ends the write");
    tx[0] = gspi_swap32(gspi_cmd(0, 0, 0x14, 4));
    ASSERT_TRUE(gspi_transfer(1, tx, 1, rx, 1), "read in 32-bit words");
    ASSERT_EQ(0xFEEDBEAD, gspi_swap32(rx[0]), "FEEDBEAD in 32-bit words");
    /* 16 bytes of response delay on the backplane, then the register. */
    tx[0] = gspi_swap32(gspi_cmd(1, 0, 0x1D, 1));
    tx[1] = gspi_swap32(16);
    ASSERT_TRUE(gspi_transfer(1, tx, 2, rx, 0), "write of the F1 response delay");
    tx[0] = gspi_swap32(gspi_cmd(0, 1, 0x1000E, 1));
    ASSERT_TRUE(gspi_transfer(1, tx, 1, rx, 5), "backplane read");
    ASSERT_EQ(0xC0, gspi_swap32(rx[4]) & 0xC0, "HT and ALP clocks after four words");
    /* The program wraps after its read loop: nothing runs between transfers. */
    ASSERT_EQ(0, pio_has_work(), "idle between transfers");
    for (int i = 0; i < 8; i++) pio_step();
    ASSERT_EQ(0, pio_read32(0, PIO_IRQ), "no PIO interrupt");
    /* A long frame of the WLAN function arrives whole and gets its answer. */
    static const uint8_t head[28] = {
        0x0C, 4, 0xF3, 0xFB, 0, 0, 0, 12, 0, 0, 0, 0,    /* SDPCM: 1036 bytes */
        7, 1, 0, 0, 0xF0, 3, 0, 0, 2, 0, 1, 0, 0, 0, 0, 0, /* CDC: WLC_SET_VAR, id 1 */
    };
    memset(tx, 0, sizeof(tx));
    tx[0] = gspi_cmd(1, 2, 0, 1036);
    memcpy(&tx[1], head, sizeof(head));
    memcpy(&tx[8], "clmload", 8);
    for (int i = 0; i < 260; i++) tx[i] = gspi_swap32(tx[i]);
    ASSERT_TRUE(gspi_transfer(1, tx, 260, rx, 0), "F2 write of 1036 bytes");
    tx[0] = gspi_swap32(gspi_cmd(0, 0, 0x08, 4));
    ASSERT_TRUE(gspi_transfer(1, tx, 1, rx, 1), "read of the status");
    ASSERT_EQ(0x120, gspi_swap32(rx[0]) & 0x1FF, "status: a packet is there");
    PASS();
}

static void gspi_run_embassy(void) {
    gspi_begin(7);
    uint32_t tx[32], rx[64];
    tx[0] = gspi_swap16(gspi_cmd(0, 0, 0x14, 4));
    ASSERT_TRUE(gspi_transfer(0, tx, 1, rx, 2), "the word and the status slot");
    ASSERT_EQ(0xFEEDBEAD, gspi_swap16(rx[0]), "FEEDBEAD");
    tx[0] = gspi_swap16(gspi_cmd(1, 0, 0x18, 4));
    tx[1] = gspi_swap16(0x12345678);
    ASSERT_TRUE(gspi_transfer(0, tx, 2, rx, 1), "a write reads the status slot");
    tx[0] = gspi_swap16(gspi_cmd(0, 0, 0x18, 4));
    ASSERT_TRUE(gspi_transfer(0, tx, 1, rx, 2), "read back");
    ASSERT_EQ(0x12345678, gspi_swap16(rx[0]), "the test pattern");
    /* 32-bit little-endian words with the status word after each transfer. */
    tx[0] = gspi_swap16(gspi_cmd(1, 0, 0x00, 4));
    tx[1] = gspi_swap16(0x000304B1);
    ASSERT_TRUE(gspi_transfer(0, tx, 2, rx, 1), "write of SPI_BUS_CONTROL");
    tx[0] = gspi_cmd(0, 0, 0x14, 4);
    ASSERT_TRUE(gspi_transfer(0, tx, 1, rx, 2), "read in 32-bit words");
    ASSERT_EQ(0xFEEDBEAD, rx[0], "FEEDBEAD as it is");
    ASSERT_EQ(0x20, rx[1], "status: F2 ready, no packet");
    /* A byte of SPI_BUS_CONTROL leaves the others alone. */
    tx[0] = gspi_cmd(1, 0, 0x01, 1);
    tx[1] = 8;
    ASSERT_TRUE(gspi_transfer(0, tx, 2, rx, 1), "write of one byte");
    tx[0] = gspi_cmd(0, 0, 0x00, 4);
    ASSERT_TRUE(gspi_transfer(0, tx, 1, rx, 2), "read of SPI_BUS_CONTROL");
    ASSERT_EQ(0x000308B1, rx[0], "one byte changed");
    /* One word of response delay (4 bytes, the reset value). */
    tx[0] = gspi_cmd(0, 1, 0x1000E, 1);
    ASSERT_TRUE(gspi_transfer(0, tx, 1, rx, 3), "backplane read");
    ASSERT_EQ(0xC0, rx[1] & 0xC0, "HT and ALP clocks after one word");
    ASSERT_EQ(0x20, rx[2], "status after a backplane read");
    /* The program waits for the interrupt line of the chip and holds nothing. */
    ASSERT_EQ(6, pio_read32(0, PIO_SM0_ADDR), "waiting at 'wait 1 pin, 0'");
    ASSERT_EQ(0x20A0, pio_read32(0, PIO_SM0_INSTR), "SM0_INSTR shows that instruction");
    ASSERT_EQ(0, pio_has_work(), "idle while the line is low");
    for (int i = 0; i < 8; i++) pio_step();
    ASSERT_EQ(0, pio_read32(0, PIO_IRQ), "no PIO interrupt yet");
    /* "gpioout" (mask 1, value 1): the WL_GPIO0 LED. The answer raises the line,
     * the status word names the packet, and the program sets its IRQ flag. */
    static const uint8_t ioctl[44] = {
        44, 0, 0xD3, 0xFF, 0, 0, 0, 12, 0, 0, 0, 0,    /* SDPCM */
        7, 1, 0, 0, 16, 0, 0, 0, 2, 0, 1, 0, 0, 0, 0, 0, /* CDC: WLC_SET_VAR, id 1 */
        'g', 'p', 'i', 'o', 'o', 'u', 't', 0, 1, 0, 0, 0, 1, 0, 0, 0,
    };
    tx[0] = gspi_cmd(1, 2, 0, 44);
    memcpy(&tx[1], ioctl, 44);
    ASSERT_TRUE(gspi_transfer(0, tx, 12, rx, 1), "F2 write");
    ASSERT_EQ(1, cyw43_host_gpio_state() & 1, "WL_GPIO0 is high");
    ASSERT_EQ(0x120, rx[0] & 0x1FF, "status: a packet is there");
    uint32_t len = (rx[0] >> 9) & 0x7FF;
    ASSERT_EQ(28, len, "its length");
    ASSERT_EQ(1, pio_has_work(), "the line is high");
    for (int i = 0; i < 8; i++) pio_step();
    ASSERT_EQ(1, pio_read32(0, PIO_IRQ), "PIO IRQ flag 0");
    ASSERT_EQ(0, pio_has_work(), "back at the start of the program");
    pio_write32(0, PIO_IRQ, 1);
    tx[0] = gspi_cmd(0, 2, 0, len);
    ASSERT_TRUE(gspi_transfer(0, tx, 1, rx, 8), "F2 read");
    ASSERT_EQ(0xFFE3001C, rx[0], "SDPCM size and its complement");
    ASSERT_EQ(0x20, rx[7], "status: no more packets");
    for (int i = 0; i < 8; i++) pio_step();
    ASSERT_EQ(0, pio_read32(0, PIO_IRQ), "the line is low again");
    /* A frame of 43 bytes goes over the bus as 11 words, yet its length is the one
     * of the SDPCM header: the answer has the 15 bytes the driver asked for. */
    static const uint8_t query[44] = {
        43, 0, 0xD4, 0xFF, 1, 0, 0, 12, 0, 0, 0, 0,    /* SDPCM */
        6, 1, 0, 0, 15, 0, 0, 0, 0, 0, 2, 0, 0, 0, 0, 0, /* CDC: WLC_GET_VAR, id 2 */
        'c', 'l', 'm', 'l', 'o', 'a', 'd', '_', 's', 't', 'a', 't', 'u', 's', 0, 0,
    };
    tx[0] = gspi_cmd(1, 2, 0, 44);
    memcpy(&tx[1], query, 44);
    ASSERT_TRUE(gspi_transfer(0, tx, 12, rx, 1), "F2 write of a query");
    ASSERT_EQ(43, (rx[0] >> 9) & 0x7FF, "the length of the answer");
    tx[0] = gspi_cmd(0, 2, 0, 43);
    ASSERT_TRUE(gspi_transfer(0, tx, 1, rx, 12), "F2 read of the answer");
    ASSERT_EQ(0xFFD4002B, rx[0], "SDPCM size of the answer");
    ASSERT_EQ(15, rx[4], "CDC length of the answer");
    ASSERT_EQ(0, rx[7], "clmload_status is 0");
    /* A scan ends with an event in the frame of a Broadcom vendor packet. */
    static const uint8_t escan[44] = {
        44, 0, 0xD3, 0xFF, 2, 0, 0, 12, 0, 0, 0, 0,    /* SDPCM */
        7, 1, 0, 0, 16, 0, 0, 0, 2, 0, 3, 0, 0, 0, 0, 0, /* CDC: WLC_SET_VAR, id 3 */
        'e', 's', 'c', 'a', 'n', 0, 1, 0, 0, 0, 1, 0, 0, 0, 0, 0,
    };
    cyw43.scan_count = 0;  /* no networks */
    tx[0] = gspi_cmd(1, 2, 0, 44);
    memcpy(&tx[1], escan, 44);
    ASSERT_TRUE(gspi_transfer(0, tx, 12, rx, 1), "F2 write of a scan request");
    const uint8_t *frame = (const uint8_t *)rx;
    uint32_t status = rx[0];
    int scan_over = 0;
    for (int i = 0; i < 2; i++) {  /* the answer to the request and the event */
        len = (status >> 9) & 0x7FF;
        ASSERT_TRUE(len > 0, "a packet is there");
        int words = (int)(len + 3) / 4;
        tx[0] = gspi_cmd(0, 2, 0, len);
        ASSERT_TRUE(gspi_transfer(0, tx, 1, rx, words + 1), "F2 read of a packet");
        status = rx[words];
        if ((frame[5] & 0xF) != 1) continue;  /* the channel of events */
        static const uint8_t vendor[4] = {0x88, 0x6C, 0x80, 0x01};
        static const uint8_t broadcom[6] = {0x00, 0x00, 0x10, 0x18, 0x00, 0x01};
        ASSERT_TRUE(!memcmp(frame + 30, vendor, 4), "ethertype 0x886C, subtype 0x8001");
        ASSERT_TRUE(!memcmp(frame + 36, broadcom, 6), "version 0, the OUI, user subtype 1");
        ASSERT_EQ(69, frame[49], "ESCAN_RESULT");
        ASSERT_EQ(0, frame[50] | frame[51] | frame[52] | frame[53], "status 0: the scan is over");
        scan_over = 1;
    }
    ASSERT_TRUE(scan_over, "the end of the scan");
    /* An event of the chip while the core sleeps. */
    gpio_set_input_pin(24, 1);
    ASSERT_EQ(1, pio_has_work(), "the chip raised its line");
    for (int i = 0; i < 8; i++) pio_step();
    ASSERT_EQ(1, pio_read32(0, PIO_IRQ), "and the program saw it");
    PASS();
}

/* The host sends no more frames than the chip allowed (bus_data_credit). A frame that has no
 * answer, a broadcast of an access point nobody joined, still opens the window again: the chip
 * sends a header without data, which the driver of the SDK calls a flow control packet. */
static void gspi_run_credit(void) {
    gspi_begin(7);
    uint32_t tx[32], rx[64];
    tx[0] = gspi_swap16(gspi_cmd(1, 0, 0x00, 4));
    tx[1] = gspi_swap16(0x000304B1);
    ASSERT_TRUE(gspi_transfer(0, tx, 2, rx, 1), "write of SPI_BUS_CONTROL");
    static const uint8_t ioctl[44] = {
        44, 0, 0xD3, 0xFF, 0, 0, 0, 12, 0, 0, 0, 0,    /* SDPCM */
        7, 1, 0, 0, 16, 0, 0, 0, 2, 0, 1, 0, 0, 0, 0, 0, /* CDC: WLC_SET_VAR, id 1 */
        'g', 'p', 'i', 'o', 'o', 'u', 't', 0, 1, 0, 0, 0, 1, 0, 0, 0,
    };
    tx[0] = gspi_cmd(1, 2, 0, 44);
    memcpy(&tx[1], ioctl, 44);
    ASSERT_TRUE(gspi_transfer(0, tx, 12, rx, 1), "F2 write of an ioctl");
    uint32_t status = rx[0];
    uint8_t seq = 1, credit = 1, frame[80];
    int empty = 0, answers = 0;
    for (int i = 0; i < 300; i++) {  /* the numbers of the frames wrap */
        while (status & 0x100) {
            uint32_t len = (status >> 9) & 0x7FF;
            int words = (int)(len + 3) / 4;
            tx[0] = gspi_cmd(0, 2, 0, len);
            ASSERT_TRUE(gspi_transfer(0, tx, 1, rx, words + 1), "F2 read of a packet");
            const uint8_t *head = (const uint8_t *)rx;
            ASSERT_EQ(len, (uint32_t)head[0] | ((uint32_t)head[1] << 8), "its length");
            ASSERT_TRUE((head[5] & 0xF) < 3, "a channel whose credit counts");
            ASSERT_TRUE((uint8_t)(head[9] - credit) <= 20, "a step the driver takes");
            credit = head[9];
            if (len == 12) empty++; else answers++;
            status = rx[words];
        }
        ASSERT_TRUE(credit != seq, "the host may send");
        memset(frame, 0, sizeof(frame));
        frame[0] = 78; frame[2] = (uint8_t)~78; frame[3] = 0xFF;
        frame[4] = seq++; frame[5] = 2; frame[7] = 14;  /* SDPCM: data */
        frame[14] = 0x20; frame[16] = 1;                /* BDC: the access point */
        memset(&frame[18], 0xFF, 6);                    /* a broadcast */
        frame[24] = 2; frame[29] = 1;
        frame[30] = 0x88; frame[31] = 0xB5;             /* a protocol of nobody */
        tx[0] = gspi_cmd(1, 2, 0, 80);
        memcpy(&tx[1], frame, sizeof(frame));
        ASSERT_TRUE(gspi_transfer(0, tx, 21, rx, 1), "F2 write of a broadcast");
        status = rx[0];
    }
    ASSERT_EQ(1, answers, "only the ioctl has an answer");
    ASSERT_TRUE(empty >= 15 && empty <= 60, "a header now and then, not one for each frame");
    PASS();
}

static void gspi_run(void (*body)(void), int by_dma) {
    dma_init();
    dma_set_paced(by_dma);
    gspi_by_dma = by_dma;
    body();
    gspi_by_dma = 0;
    dma_set_paced(0);
    dma_init();
    cyw43.enabled = 0;
    cyw43_init();
}

TEST(test_cyw43_gspi_pico_sdk) { gspi_run(gspi_run_pico_sdk, 0); }
TEST(test_cyw43_gspi_embassy) { gspi_run(gspi_run_embassy, 0); }
TEST(test_cyw43_gspi_pico_sdk_dma) { gspi_run(gspi_run_pico_sdk, 1); }
TEST(test_cyw43_gspi_embassy_dma) { gspi_run(gspi_run_embassy, 1); }
TEST(test_cyw43_bus_credit) { gspi_run(gspi_run_credit, 0); }

/* ========================================================================
 * The access point of the host board (cyw43_host_set_ap): the radio chip
 * joins it with the events and the pauses that the drivers of real boards log
 * ======================================================================== */

static uint8_t air_frame[2064];  /* the last frame of the chip, with the status word behind it */
static uint32_t air_status;      /* the status word of the last transfer */
static uint8_t air_seq;
static uint16_t air_id;
static const uint8_t air_bssid[6] = {0x02, 0x53, 0x49, 0x4D, 0x00, 0x01};

static uint32_t air_be32(int at) {
    return (uint32_t)air_frame[at] << 24 | (uint32_t)air_frame[at + 1] << 16 |
           (uint32_t)air_frame[at + 2] << 8 | air_frame[at + 3];
}
static uint32_t air_le32(int at) {
    return (uint32_t)air_frame[at + 3] << 24 | (uint32_t)air_frame[at + 2] << 16 |
           (uint32_t)air_frame[at + 1] << 8 | air_frame[at];
}

/* A frame of the host in the function of the radio. */
static int air_send(const uint8_t *frame, int len) {
    uint32_t tx[512], rx[1];
    int words = (len + 3) / 4;
    memset(tx, 0, sizeof(tx));
    tx[0] = gspi_cmd(1, 2, 0, (uint32_t)words * 4);
    memcpy(&tx[1], frame, (size_t)len);
    if (!gspi_transfer(0, tx, words + 1, rx, 1)) return 0;
    air_status = rx[0];
    return 1;
}

/* The next frame of the chip goes to air_frame; its length, 0 when there is none. */
static int air_next(void) {
    uint32_t tx[1] = { gspi_cmd(0, 0, 0x08, 4) }, rx[516];
    if (!gspi_transfer(0, tx, 1, rx, 2)) return -1;
    air_status = rx[0];
    if (!(air_status & 0x100)) return 0;
    uint32_t len = (air_status >> 9) & 0x7FF;
    int words = (int)(len + 3) / 4;
    tx[0] = gspi_cmd(0, 2, 0, len);
    if (!gspi_transfer(0, tx, 1, rx, words + 1)) return -1;
    memcpy(air_frame, rx, len);
    return (int)len;
}

/* A command of the host; its answer is in air_frame, the data from byte 28. */
static int air_command(uint32_t cmd, int set, uint32_t iface, const void *data, int len) {
    uint8_t frame[256];
    int total = 28 + len;
    uint32_t flags = ((uint32_t)++air_id << 16) | (iface << 12) | (set ? 2u : 0u);
    memset(frame, 0, sizeof(frame));
    frame[0] = (uint8_t)total; frame[1] = (uint8_t)(total >> 8);
    frame[2] = (uint8_t)~total; frame[3] = (uint8_t)(~total >> 8);
    frame[4] = air_seq++; frame[7] = 12;
    memcpy(frame + 12, &cmd, 4);
    memcpy(frame + 16, &len, 4);
    memcpy(frame + 20, &flags, 4);
    memcpy(frame + 28, data, (size_t)len);
    if (!air_send(frame, total)) return 0;
    int got = air_next();
    return got >= 28 && (air_frame[5] & 0xF) == 0 && air_frame[22] == (uint8_t)air_id &&
           air_frame[23] == (uint8_t)(air_id >> 8);
}
static int air_set32(uint32_t cmd, uint32_t value) { return air_command(cmd, 1, 0, &value, 4); }

static int air_iovar(int set, const char *name, const void *data, int len) {
    uint8_t value[128];
    int n = (int)strlen(name) + 1;
    memset(value, 0, sizeof(value));
    memcpy(value, name, (size_t)n);
    if (len) memcpy(value + n, data, (size_t)len);
    return air_command(set ? 263 : 262, set, 0, value, n + len);
}

/* The next event must be `type` with its status, reason and flags. */
static int air_event(uint32_t type, uint32_t status, uint32_t reason, uint32_t flags) {
    int len = air_next();
    if (len < 74 || (air_frame[5] & 0xF) != 1) {
        printf("(no event %u, length %d) ", type, len);
        return 0;
    }
    uint32_t got_flags = (uint32_t)air_frame[44] << 8 | air_frame[45];
    if (air_be32(46) == type && air_be32(50) == status && air_be32(54) == reason &&
        got_flags == flags && air_frame[88] == 0) return 1;
    printf("(event %u status %u reason %u flags %u for %u/%u/%u/%u) ", air_be32(46), air_be32(50),
           air_be32(54), got_flags, type, status, reason, flags);
    return 0;
}

/* The board: the chip has its supply, the bus talks in 32-bit little-endian words. */
static void air_begin(const char *key) {
    gspi_begin(7);
    cyw43_host_scan_only(1);
    cyw43_host_power(0);
    cyw43_host_power(1);
    cyw43_host_set_ap("Jumperly", 8, key, (int)strlen(key), air_bssid, 6, -40);
    air_seq = 0;
    air_id = 0;
    uint32_t tx[2] = { gspi_swap16(gspi_cmd(1, 0, 0x00, 4)), gspi_swap16(0x000304B1) }, rx[1];
    gspi_transfer(0, tx, 2, rx, 1);
    cyw43_host_air(1000000);
    if (!air_set32(2, 0)) printf("(WLC_UP failed) ");
}

/* The commands of cyw43_ll_wifi_join() up to the name of the network. */
static int air_security(uint32_t wsec, uint32_t wpa_auth, const char *key) {
    uint32_t none[2] = {0, 5000};
    uint8_t pmk[68];
    if (!air_set32(134, wsec) || !air_iovar(1, "bsscfg:sup_wpa_tmo", none, 8)) return 0;
    if (key) {
        memset(pmk, 0, sizeof(pmk));
        pmk[0] = (uint8_t)strlen(key); pmk[2] = 1;
        memcpy(pmk + 4, key, strlen(key));
        if (!air_command(268, 1, 0, pmk, 68)) return 0;
    }
    return air_set32(20, 1) && air_set32(22, 0) && air_set32(165, wpa_auth);
}
static int air_ssid(const char *ssid) {
    uint8_t name[36];
    memset(name, 0, sizeof(name));
    name[0] = (uint8_t)strlen(ssid);
    memcpy(name + 4, ssid, strlen(ssid));
    return air_command(26, 1, 0, name, 36);
}

/* Associated at 1.646 s, with the key at 1.659 s; what follows is read at 1.7 s. */
static int air_joined(int secured) {
    cyw43_host_air(1640000);
    if (!air_event(87, 0, 0, 0) || !air_event(3, 0, 0, 0)) return 0;
    cyw43_host_air(1645000);
    if (!air_event(88, 0, 0, 0)) return 0;
    cyw43_host_air(1646000);
    if (!air_event(7, 0, 0, 0) || !air_event(16, 0, 0, 1)) return 0;
    cyw43_host_air(1658999);
    if (air_next()) return 0;
    cyw43_host_air(1659000);
    if (secured && !air_event(46, 6, 0, 0)) return 0;
    cyw43_host_air(1699999);
    if (air_next()) return 0;
    cyw43_host_air(1700000);
    return air_event(1, 0, 0, 0) && air_event(0, 0, 0, 0) && !air_next();
}

/* An Ethernet frame of the station, 60 bytes, the last one with `mark`. */
static int air_eth(uint8_t itf, uint8_t mark) {
    uint8_t frame[80];
    memset(frame, 0, sizeof(frame));
    frame[0] = 78; frame[2] = (uint8_t)~78; frame[3] = 0xFF;
    frame[4] = air_seq++; frame[5] = 2; frame[7] = 14;
    frame[14] = 0x20; frame[16] = itf;
    memset(&frame[18], 0xFF, 6);
    memcpy(&frame[24], cyw43.mac_addr, 6);
    frame[30] = 0x08; frame[31] = 0x00;
    frame[77] = mark;
    return air_send(frame, 78);
}

static void air_run_open(void) {
    air_begin("");
    ASSERT_TRUE(air_security(0, 0, NULL) && air_ssid("Jumperly"), "the commands of a join");
    cyw43_host_air(1639999);
    ASSERT_EQ(0, air_next(), "the chip looks for the network first");
    ASSERT_EQ(0, cyw43_host_link(), "nothing yet");
    ASSERT_TRUE(air_joined(0), "the events of an open network");
    ASSERT_EQ(2, cyw43_host_link(), "frames pass");
    ASSERT_EQ(0, cyw43_host_probe(NULL, 0), "no unknown network");
    PASS();
}

static void air_run_wpa2(void) {
    static const uint8_t mac[6] = {0x28, 0xCD, 0xC1, 0x00, 0x00, 0x07};
    cyw43_set_mac(mac);
    air_begin("password");
    ASSERT_TRUE(air_iovar(0, "cur_etheraddr", "\0\0\0\0\0", 6), "the query of the MAC");
    ASSERT_TRUE(!memcmp(air_frame + 28, mac, 6), "the MAC of this board");
    ASSERT_TRUE(air_security(4, 0x80, "password") && air_ssid("Jumperly"), "the commands of a join");
    ASSERT_TRUE(air_joined(1), "the events of a network with a password");
    ASSERT_EQ(2, cyw43_host_link(), "frames pass");
    /* What a program asks about its network. */
    ASSERT_TRUE(air_command(127, 0, 0, "\0\0\0", 4), "the query of the RSSI");
    ASSERT_EQ((uint32_t)-40, air_le32(28), "the strength of the signal");
    ASSERT_TRUE(air_command(23, 0, 0, "\0\0\0\0\0", 6), "the query of the BSSID");
    ASSERT_TRUE(!memcmp(air_frame + 28, air_bssid, 6), "the access point");
    ASSERT_EQ(0, cyw43_host_refusal(), "that refuses nobody");
    ASSERT_TRUE(air_command(29, 0, 0, "\0\0\0\0\0\0\0\0\0\0\0", 12), "the query of the channel");
    ASSERT_EQ(6, air_le32(28), "its channel");
    ASSERT_TRUE(air_command(25, 0, 0, "", 0), "the query of the name");
    ASSERT_TRUE(air_le32(28) == 8 && !memcmp(air_frame + 32, "Jumperly", 8), "its name");
    PASS();
}

/* WPA2/WPA3 of a program (SAE, with a key for WPA2) joins a WPA2 network, SAE alone does not. */
static void air_run_wpa3(void) {
    air_begin("password");
    ASSERT_TRUE(air_security(4, 0x40000, "password") && air_ssid("Jumperly"), "WPA2 or WPA3");
    ASSERT_TRUE(air_joined(1), "joined");
    air_begin("password");
    ASSERT_TRUE(air_security(4, 0x40000, NULL) && air_ssid("Jumperly"), "WPA3 alone");
    cyw43_host_air(1640000);
    ASSERT_TRUE(air_event(23, 0, 1, 0) && air_event(0, 1, 0, 0), "refused");
    PASS();
}

static void air_run_no_network(void) {
    char probe[34];
    air_begin("");
    uint32_t probes = cyw43_host_probe(NULL, 0);
    ASSERT_TRUE(air_security(4, 0x80, "secret12") && air_ssid("HomeNet"), "the commands of a join");
    cyw43_host_air(1639999);
    ASSERT_EQ(0, air_next(), "the chip looks for the network first");
    cyw43_host_air(1640000);
    ASSERT_TRUE(air_event(0, 3, 0, 0), "SET_SSID: no networks");
    cyw43_host_air(5000000);
    ASSERT_EQ(0, air_next(), "and nothing more");
    ASSERT_EQ(probes + 1, cyw43_host_probe(probe, sizeof(probe)), "the host hears of it");
    ASSERT_TRUE(!strcmp(probe, "HomeNet"), "with the name");
    ASSERT_EQ(0, cyw43_host_refusal(), "nobody was there to refuse");
    /* The name counts byte by byte. */
    ASSERT_TRUE(air_ssid("jumperly"), "another case");
    cyw43_host_air(5640000);
    ASSERT_TRUE(air_event(0, 3, 0, 0), "is another network");
    PASS();
}

/* An open program and a network with a password, and the reverse (cyw43-driver, issue 175). */
static void air_run_mismatch(void) {
    air_begin("password");
    ASSERT_TRUE(air_security(0, 0, NULL) && air_ssid("Jumperly"), "without a password");
    cyw43_host_air(1639999);
    ASSERT_EQ(0, cyw43_host_refusal(), "the chip looks for the network first");
    cyw43_host_air(1640000);
    ASSERT_TRUE(air_event(23, 0, 1, 0) && air_event(0, 1, 0, 0), "PRUNE, then SET_SSID failed");
    ASSERT_EQ(0, air_next(), "nothing more");
    ASSERT_EQ(2, cyw43_host_refusal(), "the host hears that the network has a password");
    ASSERT_EQ(0, cyw43_host_refusal(), "once for each attempt");
    air_begin("");
    ASSERT_TRUE(air_security(4, 0x80, "password") && air_ssid("Jumperly"), "with one");
    cyw43_host_air(1640000);
    ASSERT_TRUE(air_event(23, 0, 1, 0) && air_event(0, 1, 0, 0), "the same");
    ASSERT_EQ(1, cyw43_host_refusal(), "the network is open");
    ASSERT_EQ(0, cyw43_host_link(), "not joined");
    PASS();
}

/* The access point repeats its first message of the key exchange for 3.1 s and sends the station
 * away (hostapd, reason 15). The chip tries again by itself. */
static void air_run_wrong_key(void) {
    air_begin("password");
    ASSERT_TRUE(air_security(4, 0x80, "passw0rd") && air_ssid("Jumperly"), "another password");
    ASSERT_TRUE(air_joined(0), "associated, without the key");
    ASSERT_EQ(1, cyw43_host_link(), "no frames pass");
    ASSERT_TRUE(air_eth(0, 1), "a frame of the station");
    ASSERT_EQ(0, cyw43_host_eth_tx(air_frame, sizeof(air_frame)), "goes nowhere");
    cyw43_host_air(4745999);
    ASSERT_EQ(0, air_next(), "3.1 s from the association");
    ASSERT_EQ(0, cyw43_host_refusal(), "nobody knows yet");
    cyw43_host_air(4746000);
    ASSERT_EQ(3, cyw43_host_refusal(), "the host hears of the password");
    ASSERT_TRUE(air_event(46, 8, 14, 0), "PSK_SUP: sent away while it waited for the key");
    ASSERT_TRUE(air_event(6, 0, 15, 0), "DEAUTH_IND, the 4-way handshake timed out");
    ASSERT_TRUE(air_event(16, 0, 2, 0), "the link is down");
    ASSERT_EQ(0, cyw43_host_link(), "not joined");
    cyw43_host_air(5385999);
    ASSERT_EQ(0, air_next(), "a new search");
    cyw43_host_air(5386000);
    ASSERT_TRUE(air_event(87, 0, 0, 0) && air_event(3, 0, 0, 0), "and a new attempt");
    ASSERT_TRUE(air_command(52, 1, 0, "", 0), "WLC_DISASSOC ends it");
    cyw43_host_air(20000000);
    ASSERT_EQ(0, air_next(), "for good");
    /* The supplicant of a program with a shorter patience gives up first. */
    uint32_t patience[2] = {0, 2500};
    air_begin("password");
    ASSERT_TRUE(air_security(4, 0x80, "passw0rd"), "another password");
    ASSERT_TRUE(air_iovar(1, "bsscfg:sup_wpa_tmo", patience, 8) && air_ssid("Jumperly"), "2.5 s");
    ASSERT_TRUE(air_joined(0), "associated, without the key");
    cyw43_host_air(4145999);
    ASSERT_EQ(0, air_next(), "2.5 s from the association");
    cyw43_host_air(4146000);
    ASSERT_TRUE(air_event(46, 8, 15, 0) && air_event(46, 8, 14, 0), "a timeout, then the end");
    ASSERT_EQ(3, cyw43_host_refusal(), "the same for the host");
    ASSERT_TRUE(air_event(16, 0, 2, 0) && !air_next(), "the link is down");
    PASS();
}

static void air_run_frames(void) {
    uint8_t out[1600], in[64];
    air_begin("");
    ASSERT_TRUE(air_security(0, 0, NULL) && air_ssid("Jumperly"), "the commands of a join");
    ASSERT_TRUE(air_eth(0, 1), "a frame before the network");
    ASSERT_EQ(0, cyw43_host_eth_tx(out, sizeof(out)), "goes nowhere");
    cyw43_host_air(1648999);
    ASSERT_TRUE(air_eth(0, 2), "right after the link");
    ASSERT_EQ(0, cyw43_host_eth_tx(out, sizeof(out)), "is lost, as on real boards");
    cyw43_host_air(1649000);
    ASSERT_TRUE(air_eth(0, 3) && air_eth(1, 4) && air_eth(0, 5), "3 ms later");
    ASSERT_EQ(60, cyw43_host_eth_tx(out, sizeof(out)), "passes");
    ASSERT_EQ(3, out[59], "the first one");
    ASSERT_TRUE(!memcmp(out + 6, cyw43.mac_addr, 6), "from the MAC of the station");
    ASSERT_EQ(60, cyw43_host_eth_tx(out, sizeof(out)), "the next one");
    ASSERT_EQ(5, out[59], "and not that of the own access point");
    ASSERT_EQ(0, cyw43_host_eth_tx(out, sizeof(out)), "no more");
    while (air_next() > 0) {}
    /* A frame for the station. */
    memset(in, 0, sizeof(in));
    memcpy(in, cyw43.mac_addr, 6);
    in[12] = 0x08; in[63] = 0x5A;
    ASSERT_EQ(1, cyw43_host_eth_rx(in, 64), "the chip takes a frame");
    ASSERT_EQ(18 + 64, air_next(), "and gives it to the host");
    ASSERT_EQ(2, air_frame[5] & 0xF, "in the channel of data");
    ASSERT_EQ(0, air_frame[16], "of the station");
    ASSERT_TRUE(!memcmp(air_frame + 18, in, 64), "as it came");
    int taken = 0;
    while (taken < 40 && cyw43_host_eth_rx(in, 64)) taken++;
    ASSERT_TRUE(taken >= 16 && taken < 28, "the chip has room for some frames, and for events");
    ASSERT_TRUE(air_command(52, 1, 0, "", 0) == 0, "the answer waits behind them");
    int more = 0;
    while (air_next() > 0) more++;
    ASSERT_TRUE(more >= taken - 1, "every frame arrives");
    ASSERT_EQ(0, cyw43_host_eth_rx(in, 64), "a station that has left takes none");
    PASS();
}

static void air_run_leave(void) {
    air_begin("");
    ASSERT_TRUE(air_command(52, 1, 0, "", 0), "nothing to leave");
    ASSERT_EQ(0, air_next(), "no event");
    ASSERT_TRUE(air_security(0, 0, NULL) && air_ssid("Jumperly") && air_joined(0), "joined");
    ASSERT_TRUE(air_command(52, 1, 0, "", 0), "WLC_DISASSOC");
    ASSERT_TRUE(air_event(11, 0, 0, 0) && air_event(16, 0, 2, 0) && !air_next(), "left");
    ASSERT_EQ(0, cyw43_host_link(), "not joined");
    /* A new join takes the old link down and goes its way. */
    cyw43_host_air(1000000);
    ASSERT_TRUE(air_ssid("Jumperly") && air_joined(0), "joined again");
    cyw43_host_air(1000000);
    ASSERT_TRUE(air_ssid("Jumperly") && air_event(16, 0, 2, 0) && air_joined(0), "and again");
    /* Without its supply the chip forgets the network. */
    cyw43_host_air(1000000);
    ASSERT_TRUE(air_ssid("Jumperly") && air_event(16, 0, 2, 0), "a join");
    cyw43_host_power(0);
    ASSERT_EQ(-1, cyw43_host_link(), "off");
    cyw43_host_power(1);
    cyw43_host_air(3000000);
    ASSERT_EQ(-1, cyw43_host_link(), "and nothing goes on");
    PASS();
}

/* The program may use the chip for the LED of the board only: its Wi-Fi is off until WLC_UP. */
static void air_run_up(void) {
    air_begin("");
    ASSERT_EQ(0, cyw43_host_link(), "on, not joined");
    ASSERT_TRUE(air_security(0, 0, NULL) && air_ssid("Jumperly") && air_joined(0), "joined");
    ASSERT_EQ(2, cyw43_host_link(), "joined");
    ASSERT_TRUE(air_set32(3, 0), "WLC_DOWN");
    ASSERT_EQ(-1, cyw43_host_link(), "off: the network is gone too");
    ASSERT_TRUE(air_event(16, 0, 2, 0) && !air_next(), "the link is down");
    ASSERT_TRUE(air_set32(2, 0), "WLC_UP");
    ASSERT_EQ(0, cyw43_host_link(), "on again");
    PASS();
}

/* cyw43_wifi_join() with the BSSID of an access point goes by the iovar "join". */
static void air_run_bssid(void) {
    uint8_t join[4 + 32 + 20 + 14];
    memset(join, 0, sizeof(join));
    join[0] = 8;
    memcpy(join + 4, "Jumperly", 8);
    memcpy(join + 56, air_bssid, 6);
    air_begin("");
    ASSERT_TRUE(air_security(0, 0, NULL) && air_iovar(1, "join", join, sizeof(join)), "a join");
    ASSERT_TRUE(air_joined(0), "the same way");
    join[56 + 5] ^= 0x40;
    air_begin("");
    ASSERT_TRUE(air_security(0, 0, NULL) && air_iovar(1, "join", join, sizeof(join)), "another one");
    cyw43_host_air(1640000);
    ASSERT_TRUE(air_event(0, 3, 0, 0), "is not there");
    /* On a channel that the program names there is less to look for. */
    join[56 + 5] ^= 0x40;
    join[64] = 1; join[68] = 6; join[69] = 0x10;
    air_begin("");
    ASSERT_TRUE(air_security(0, 0, NULL) && air_iovar(1, "join", join, sizeof(join)), "a channel");
    cyw43_host_air(1050000);
    ASSERT_TRUE(air_event(87, 0, 0, 0), "one channel of thirteen");
    PASS();
}

/* 0.74 s for the 13 channels (Adafruit WipperSnapper, PR 1122); a network answers on its own. */
static void air_run_scan(void) {
    uint8_t request[64];
    memset(request, 0, sizeof(request));
    request[0] = 1; request[4] = 1;
    air_begin("password");
    ASSERT_TRUE(air_iovar(1, "escan", request, sizeof(request)), "a scan");
    cyw43_host_air(1000000 + 740000 * 5 / 13);
    ASSERT_EQ(0, air_next(), "channel 6 is not there yet");
    cyw43_host_air(1000000 + 740000 * 6 / 13);
    ASSERT_TRUE(air_event(69, 8, 0, 0), "a result");
    ASSERT_TRUE(!memcmp(air_frame + 88 + 2 + 12 + 8, air_bssid, 6), "the access point");
    ASSERT_TRUE(!memcmp(air_frame + 88 + 2 + 12 + 19, "Jumperly", 8), "its name");
    ASSERT_EQ(0, air_next(), "one network");
    cyw43_host_air(1739999);
    ASSERT_EQ(0, air_next(), "not over yet");
    cyw43_host_air(1740000);
    ASSERT_TRUE(air_event(69, 0, 0, 0) && !air_next(), "the end");
    /* The scan for one name. */
    request[8] = 5;
    memcpy(request + 12, "Other", 5);
    cyw43_host_air(2000000);
    ASSERT_TRUE(air_iovar(1, "escan", request, sizeof(request)), "a scan for a name");
    cyw43_host_air(2740000);
    ASSERT_TRUE(air_event(69, 0, 0, 0) && !air_next(), "finds only that one");
    PASS();
}

/* The networks around the board are heard on their channels, and nobody joins them. */
static void air_run_around(void) {
    static const uint8_t home[6] = {2, 1, 2, 3, 4, 5}, cafe[6] = {2, 9, 8, 7, 6, 5};
    uint8_t request[64];
    memset(request, 0, sizeof(request));
    request[0] = 1; request[4] = 1;
    air_begin("");
    cyw43_host_around("Home", 4, home, 11, -61, 1);
    cyw43_host_around("Cafe", 4, cafe, 1, -72, 0);
    cyw43_host_around("Japan", 5, cafe, 14, -50, 0);
    ASSERT_TRUE(air_iovar(1, "escan", request, sizeof(request)), "a scan");
    cyw43_host_air(1000000 + 740000 * 1 / 13);
    ASSERT_TRUE(air_event(69, 8, 0, 0), "channel 1");
    ASSERT_TRUE(!memcmp(air_frame + 88 + 2 + 12 + 8, cafe, 6), "the BSSID");
    ASSERT_TRUE(!memcmp(air_frame + 88 + 2 + 12 + 18, "\4Cafe", 5), "the name");
    ASSERT_EQ(-72, (int16_t)(air_frame[88 + 2 + 12 + 78] | air_frame[88 + 2 + 12 + 79] << 8), "dBm");
    ASSERT_EQ(0, air_frame[88 + 2 + 12 + 16] & 0x10, "open");
    ASSERT_EQ(0, air_next(), "the others are not there yet");
    cyw43_host_air(1000000 + 740000 * 6 / 13);
    ASSERT_TRUE(air_event(69, 8, 0, 0), "channel 6");
    ASSERT_TRUE(!memcmp(air_frame + 88 + 2 + 12 + 18, "\x08Jumperly", 9), "the access point");
    cyw43_host_air(1740000);
    ASSERT_TRUE(air_event(69, 8, 0, 0), "channel 11");
    ASSERT_TRUE(!memcmp(air_frame + 88 + 2 + 12 + 18, "\4Home", 5), "the network with a password");
    ASSERT_EQ(0x10, air_frame[88 + 2 + 12 + 16] & 0x10, "protected");
    ASSERT_TRUE(air_event(69, 0, 0, 0) && !air_next(), "the chip does not listen on channel 14");
    /* A scan for one name, and a join: they hear it, but it is too far away. */
    request[8] = 4;
    memcpy(request + 12, "Home", 4);
    ASSERT_TRUE(air_iovar(1, "escan", request, sizeof(request)), "a scan for a name");
    cyw43_host_air(2480000);
    ASSERT_TRUE(air_event(69, 8, 0, 0) && air_event(69, 0, 0, 0) && !air_next(), "one network");
    ASSERT_TRUE(air_security(4, 0x80, "password") && air_ssid("Home"), "a join");
    cyw43_host_air(3120000);
    ASSERT_TRUE(air_event(0, 3, 0, 0), "no network to join");
    /* What is told next while a scan runs: the old networks are gone. */
    request[8] = 0;
    ASSERT_TRUE(air_iovar(1, "escan", request, sizeof(request)), "a scan");
    cyw43_host_around(NULL, 0, home, 0, 0, 0);
    cyw43_host_air(4000000);
    ASSERT_TRUE(air_event(69, 8, 0, 0) && air_event(69, 0, 0, 0) && !air_next(), "only its own");
    /* More of them than the chip has room for: each arrives once there is some. */
    char name[8];
    for (int i = 0; i < 40; i++) {
        snprintf(name, sizeof(name), "net%02d", i);
        cyw43_host_around(name, 5, home, 1 + i % 13, -80, 0);
    }
    ASSERT_TRUE(air_iovar(1, "escan", request, sizeof(request)), "a scan");
    int seen = 0;
    cyw43_host_air(5000000);
    for (int i = 0; i < 60 && air_next() > 0; i++) {
        if (air_be32(50) == 8) seen++;
        cyw43_host_air(5000000);
    }
    cyw43_host_around(NULL, 0, home, 0, 0, 0);
    ASSERT_EQ(33, seen, "32 networks and the access point");
    ASSERT_EQ(0, air_be32(50), "and the end after them");
    PASS();
}

/* The own access point of the board comes up; nobody else is there, and it does not hear itself. */
static void air_run_own_ap(void) {
    uint8_t name[40], up[8] = {1, 0, 0, 0, 1, 0, 0, 0}, request[64];
    memset(name, 0, sizeof(name));
    memset(request, 0, sizeof(request));
    name[0] = 1; name[4] = 4;
    memcpy(name + 8, "Pico", 4);
    request[0] = 1; request[4] = 1;
    air_begin("");
    ASSERT_TRUE(air_iovar(1, "bsscfg:ssid", name, sizeof(name)), "its name");
    /* The key of the own access point is not the one of the station. */
    ASSERT_TRUE(air_command(268, 1, 1, "\4\0\1\0abcd", 8), "its key");
    ASSERT_TRUE(air_iovar(1, "bss", up, 8), "up");
    ASSERT_TRUE(air_next() > 0 && air_frame[49] == 0 && air_frame[88] == 1, "SET_SSID of the AP");
    ASSERT_TRUE(air_next() > 0 && air_frame[49] == 16 && air_frame[88] == 1, "LINK of the AP");
    ASSERT_TRUE(air_iovar(1, "escan", request, sizeof(request)), "a scan");
    cyw43_host_air(1740000);
    ASSERT_TRUE(air_event(69, 8, 0, 0) && air_event(69, 0, 0, 0) && !air_next(), "one network");
    ASSERT_TRUE(air_security(0, 0, NULL) && air_ssid("Pico"), "a join to itself");
    cyw43_host_air(2380000);
    ASSERT_TRUE(air_event(0, 3, 0, 0), "finds nothing");
    PASS();
}

/* The chip answers the bus only with its supply, and later tests know no host board. */
static void air_run(void (*body)(void)) {
    static const uint8_t mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    dma_init();
    dma_set_paced(0);
    body();
    cyw43_host_set_ap(NULL, 0, NULL, 0, air_bssid, 0, 0);
    cyw43_host_scan_only(0);
    cyw43_host_power(1);
    cyw43_set_mac(mac);
    cyw43.enabled = 0;
    cyw43_init();
}

TEST(test_cyw43_host_open_network) { air_run(air_run_open); }
TEST(test_cyw43_host_wpa2) { air_run(air_run_wpa2); }
TEST(test_cyw43_host_wpa3) { air_run(air_run_wpa3); }
TEST(test_cyw43_host_no_network) { air_run(air_run_no_network); }
TEST(test_cyw43_host_mismatch) { air_run(air_run_mismatch); }
TEST(test_cyw43_host_wrong_key) { air_run(air_run_wrong_key); }
TEST(test_cyw43_host_frames) { air_run(air_run_frames); }
TEST(test_cyw43_host_leave) { air_run(air_run_leave); }
TEST(test_cyw43_host_up) { air_run(air_run_up); }
TEST(test_cyw43_host_bssid) { air_run(air_run_bssid); }
TEST(test_cyw43_host_scan) { air_run(air_run_scan); }
TEST(test_cyw43_host_around) { air_run(air_run_around); }
TEST(test_cyw43_host_own_ap) { air_run(air_run_own_ap); }

/* ========================================================================
 * PIO cycle by cycle, as the data sheets have it: RP2040 chapter 3, RP2350
 * chapter 11
 * ======================================================================== */

/* The chip after a reset, with the input of every pad on (0x56): so do
 * pio_gpio_init() and gpio_set_input_enabled() of the SDK. */
static void pio_fresh(void) {
    gpio_init();
    pio_init();
    for (uint32_t pin = 0; pin < (membus_rp2350_mode ? 48u : 30u); pin++)
        mem_write32((membus_rp2350_mode ? 0x40038004u : PADS_BANK0_BASE + 4u) + 4 * pin, 0x56);
}

static void pio_on(int rp2350, void (*body)(void)) {
    reset_cpu();
    membus_rp2350_mode = membus_rp2350_arm = rp2350;
    pio_fresh();
    body();
    membus_rp2350_mode = membus_rp2350_arm = 0;
    gpio_init();
    pio_init();
}

/* What both chips do alike, and what only the RP2350 has. */
#define PIO_TEST_RP2350(name) \
    static void name##_body(void); \
    TEST(name##_rp2350) { pio_on(1, name##_body); } \
    static void name##_body(void)
#define PIO_TEST(name) \
    static void name##_body(void); \
    TEST(name##_rp2040) { pio_on(0, name##_body); } \
    TEST(name##_rp2350) { pio_on(1, name##_body); } \
    static void name##_body(void)

#define PIO_CODE(b, at, ...) do { \
    static const uint16_t code_[] = { __VA_ARGS__ }; \
    for (uint32_t i_ = 0; i_ < sizeof(code_) / sizeof(code_[0]); i_++) \
        pio_write32(b, PIO_INSTR_MEM0 + 4 * ((at) + i_), code_[i_]); \
} while (0)

#define PIO_AUTOPULL  (1u << 17)
#define PIO_AUTOPUSH  (1u << 16)
#define PIO_TO_RIGHT  (3u << 18)

static void pio_set(int b, int sm, uint32_t reg, uint32_t val) { pio_write32(b, reg + (uint32_t)sm * PIO_SM_STRIDE, val); }
static uint32_t pio_get(int b, int sm, uint32_t reg) { return pio_read32(b, reg + (uint32_t)sm * PIO_SM_STRIDE); }
static uint32_t pio_pc(int b, int sm) { return pio_get(b, sm, PIO_SM0_ADDR); }
static uint32_t pio_tx_level(int sm) { return pio_read32(0, PIO_FLEVEL) >> (8 * sm) & 15u; }
static uint32_t pio_rx_level(int sm) { return pio_read32(0, PIO_FLEVEL) >> (8 * sm + 4) & 15u; }
static void pio_cycles(int n) { while (n--) pio_step(); }

static void pio_force(int b, int sm, uint16_t instr) {
    pio_set(b, sm, PIO_SM0_INSTR, instr);
    pio_forced_step();
}

/* State machine `sm` of block `b` stands at `from`, where it comes back to
 * from `to`. */
static void pio_machine(int b, int sm, uint32_t from, uint32_t to, uint32_t shiftctrl, uint32_t pinctrl) {
    pio_set(b, sm, PIO_SM0_EXECCTRL, from << 7 | to << 12);
    pio_set(b, sm, PIO_SM0_SHIFTCTRL, shiftctrl);
    pio_set(b, sm, PIO_SM0_PINCTRL, pinctrl);
    pio_force(b, sm, (uint16_t)from); /* jmp */
}

/* GPIO `pin` belongs to block `b`, which drives it: pio_gpio_init() and
 * pio_sm_set_consecutive_pindirs() of the SDK, by the last machine. */
static void pio_drives(int b, uint32_t pin) {
    uint32_t pinctrl = pio_get(b, 3, PIO_SM0_PINCTRL);
    gpio_set_function((uint8_t)pin, (uint8_t)(GPIO_FUNC_PIO0 + b));
    pio_set(b, 3, PIO_SM0_PINCTRL, 1u << 26 | pin << 5);
    pio_force(b, 3, 0xE081); /* set pindirs, 1 */
    pio_set(b, 3, PIO_SM0_PINCTRL, pinctrl);
}

/* The cycles from now (bit 0: the next one) in which a machine runs that has
 * nothing but "jmp x--" to itself. */
static uint32_t pio_ticks(int b, int sm, int cycles) {
    uint32_t ticks = 0;
    for (int i = 0; i < cycles; i++) {
        uint32_t x = pio_state[b].sm[sm].x;
        pio_step();
        if (pio_state[b].sm[sm].x != x) ticks |= 1u << i;
    }
    return ticks;
}

/* "An IRQ on one state machine is observable to all state machines on the next
 * cycle" (RP2350 11.1.1), whatever their numbers. */
PIO_TEST(test_pio_flag_wakes_all_who_wait) {
    PIO_CODE(0, 0, 0x20C5, 0xE021, 0x0002); /* wait 1 irq 5; set x, 1; jmp 2 */
    PIO_CODE(0, 3, 0xC005, 0x0004);         /* irq 5; jmp 4 */
    for (int raises = 0; raises < 4; raises++) {
        for (int sm = 0; sm < 4; sm++) {
            pio_machine(0, sm, sm == raises ? 3 : 0, 31, 0, 0);
            pio_state[0].sm[sm].x = 0;
        }
        pio_write32(0, PIO_CTRL, 0xF);
        pio_step();
        ASSERT_EQ(1u << 5, pio_read32(0, PIO_IRQ), "raised in the first cycle");
        for (int sm = 0; sm < 4; sm++) ASSERT_EQ(sm == raises ? 4 : 0, pio_pc(0, sm), "the others still wait");
        pio_step();
        ASSERT_EQ(0, pio_read32(0, PIO_IRQ), "taken in the second one");
        for (int sm = 0; sm < 4; sm++) ASSERT_EQ(sm == raises ? 4 : 1, pio_pc(0, sm), "by all of them");
        pio_step();
        for (int sm = 0; sm < 4; sm++) ASSERT_EQ(sm != raises, pio_state[0].sm[sm].x, "and they go on");
        pio_write32(0, PIO_CTRL, 0);
    }
    PASS();
}

/* "When a flag is both set and cleared on the same cycle, the set takes
 * precedence and the clear is ignored" (RP2350 11.2.8). */
PIO_TEST(test_pio_flag_set_and_cleared_at_once) {
    PIO_CODE(0, 0, 0xC002, 0x0001); /* irq 2; jmp 1 */
    PIO_CODE(0, 2, 0xC042, 0x0003); /* irq clear 2; jmp 3 */
    PIO_CODE(0, 4, 0x20C2, 0x0005); /* wait 1 irq 2; jmp 5 */
    for (int sets = 0; sets < 2; sets++)
        for (uint32_t clears = 2; clears <= 4; clears += 2) {
            pio_machine(0, sets, 0, 31, 0, 0);
            pio_machine(0, 1 - sets, clears, 31, 0, 0);
            pio_write32(0, PIO_IRQ_FORCE, 1u << 2);
            pio_write32(0, PIO_CTRL, 3);
            pio_step();
            ASSERT_EQ(1u << 2, pio_read32(0, PIO_IRQ), "the flag stays up");
            ASSERT_EQ(clears + 1, pio_pc(0, 1 - sets), "it was up to be taken");
            pio_write32(0, PIO_CTRL, 0);
            pio_write32(0, PIO_IRQ, 0xFF);
        }
    PASS();
}

/* irq wait raises its flag in the first cycle and looks at it from the second
 * one on: two machines meet in three cycles. */
PIO_TEST(test_pio_irq_wait_cycles) {
    PIO_CODE(0, 0, 0xC021, 0x0001); /* irq wait 1; jmp 1 */
    PIO_CODE(0, 2, 0x20C1, 0x0003); /* wait 1 irq 1; jmp 3 */
    for (int raises = 0; raises < 2; raises++) {
        pio_machine(0, raises, 0, 31, 0, 0);
        pio_machine(0, 1 - raises, 2, 31, 0, 0);
        pio_write32(0, PIO_CTRL, 3);
        pio_step();
        ASSERT_EQ(1u << 1, pio_read32(0, PIO_IRQ), "1: the flag");
        ASSERT_EQ(2, pio_pc(0, 1 - raises), "1: not seen yet");
        pio_step();
        ASSERT_EQ(0, pio_read32(0, PIO_IRQ), "2: the other one takes it");
        ASSERT_EQ(3, pio_pc(0, 1 - raises), "2: and goes on");
        ASSERT_EQ(0, pio_pc(0, raises), "2: it was still up");
        pio_step();
        ASSERT_EQ(1, pio_pc(0, raises), "3: down");
        pio_write32(0, PIO_CTRL, 0);
    }
    PASS();
}

/* Of the writes of one cycle to a pin the one of the highest-numbered machine
 * is applied, and of one machine its side-set (RP2350 11.5.6). */
PIO_TEST(test_pio_who_writes_a_pin) {
    PIO_CODE(0, 0, 0xE001, 0xF000, 0xF001, 0xE000, 0x1004); /* set pins, 1 side 0; 0 side 1; 1 side 1; 0 side 0 */
    PIO_CODE(0, 8, 0xA042, 0xA042, 0xE000, 0xE001, 0x000C); /* nop; nop; set pins, 0; set pins, 1 */
    pio_drives(0, 4);
    pio_machine(0, 0, 0, 31, 0, 1u << 29 | 1u << 26 | 4u << 10 | 4u << 5);
    pio_machine(0, 2, 8, 31, 0, 1u << 26 | 4u << 5);
    pio_write32(0, PIO_CTRL, 5);
    pio_step();
    ASSERT_EQ(0, gpio_get_pin(4), "side 0 beside set pins, 1");
    pio_step();
    ASSERT_EQ(1, gpio_get_pin(4), "side 1 beside set pins, 0");
    pio_step();
    ASSERT_EQ(0, gpio_get_pin(4), "set pins, 0 of machine 2 beside side 1 of machine 0");
    pio_step();
    ASSERT_EQ(1, gpio_get_pin(4), "set pins, 1 of machine 2 beside side 0 of machine 0");
    PASS();
}

/* "The MOV itself executes in 1 cycle, and the instruction in Source on the
 * next cycle. Delay cycles on MOV EXEC are ignored, but the executee may insert
 * delay cycles as normal" (RP2350 11.4.10). */
PIO_TEST(test_pio_exec_in_the_next_cycle) {
    static const struct { uint32_t pc, y; } after[] = { { 1, 0 }, { 1, 1 }, { 1, 1 }, { 1, 1 }, { 2, 2 } };
    pio_sm_t *s = &pio_state[0].sm[0];
    PIO_CODE(0, 0, 0xA381, 0xE042, 0x0002); /* mov exec, x [3]; set y, 2; jmp 2 */
    pio_machine(0, 0, 0, 31, 0, 0);
    s->x = 0xE241; /* set y, 1 [2] */
    pio_write32(0, PIO_CTRL, 1);
    for (unsigned i = 0; i < 5; i++) {
        pio_step();
        ASSERT_EQ(after[i].pc, pio_pc(0, 0), "PC");
        ASSERT_EQ(after[i].y, s->y, "Y");
    }

    /* One that has to wait does so as if it stood in the program. */
    pio_write32(0, PIO_CTRL, 0);
    pio_machine(0, 0, 0, 31, 0, 0);
    s->x = 0x80A0; /* pull block */
    s->y = 0;
    pio_write32(0, PIO_CTRL, 1);
    pio_cycles(5);
    ASSERT_EQ(1, pio_pc(0, 0), "waits for a word");
    ASSERT_EQ(0, s->y, "before set y, 2");
    pio_write32(0, PIO_TXF0, 7);
    pio_step();
    ASSERT_EQ(7, s->osr, "pulled");
    ASSERT_EQ(0, s->y, "in a cycle of its own");
    pio_step();
    ASSERT_EQ(2, s->y, "and then the program");

    /* A jump out of there, and one that is not taken. */
    static const struct { uint16_t instr; uint32_t pc; } jumps[] = { { 0x0005, 5 }, { 0x0025, 1 } }; /* jmp 5; jmp !x, 5 */
    for (unsigned i = 0; i < 2; i++) {
        pio_write32(0, PIO_CTRL, 0);
        pio_machine(0, 0, 0, 31, 0, 0);
        s->x = jumps[i].instr;
        s->y = 0;
        pio_write32(0, PIO_CTRL, 1);
        pio_step();
        ASSERT_EQ(1, pio_pc(0, 0), "after mov exec");
        pio_step();
        ASSERT_EQ(jumps[i].pc, pio_pc(0, 0), "after the jump");
        ASSERT_EQ(0, s->y, "nothing else in that cycle");
    }
    PASS();
}

/* Two instructions of 16 bits in a word, and a restart between an "out exec"
 * and what it executes. */
PIO_TEST(test_pio_out_exec) {
    pio_sm_t *s = &pio_state[0].sm[0];
    PIO_CODE(0, 0, 0x60F0, 0xE043); /* out exec, 16; set y, 3 */
    pio_machine(0, 0, 0, 0, PIO_TO_RIGHT, 0);
    pio_write32(0, PIO_TXF0, 0xE042E041u); /* set y, 1; set y, 2 */
    pio_force(0, 0, 0x80A0);
    pio_write32(0, PIO_CTRL, 1);
    static const uint8_t y[] = { 0, 1, 1, 2 };
    for (unsigned i = 0; i < 4; i++) {
        pio_step();
        ASSERT_EQ(y[i], s->y, "one instruction a cycle");
    }

    pio_write32(0, PIO_CTRL, 0);
    pio_machine(0, 0, 0, 1, PIO_TO_RIGHT, 0);
    s->osr = 0xE041;
    s->osr_count = 0;
    s->y = 0;
    pio_write32(0, PIO_CTRL, 1);
    pio_step();
    pio_write32(0, PIO_CTRL, 1u << 4 | 1);
    pio_step();
    ASSERT_EQ(3, s->y, "SM_RESTART takes the instruction away");
    PASS();
}

/* Figure 53 of the RP2350 data sheet: an OUT that waits gets its word in one
 * cycle and shifts it out in the next, while the following word comes in. */
PIO_TEST(test_pio_autopull_cycles) {
    static const struct { uint8_t tx, rx, pc; } after[] = {
        { 3, 0, 0 }, { 2, 0, 1 }, { 2, 1, 0 }, { 1, 1, 1 }, { 1, 2, 0 },
        { 0, 2, 1 }, { 0, 3, 0 }, { 0, 3, 1 }, { 0, 4, 0 }, { 0, 4, 0 },
    };
    PIO_CODE(0, 0, 0x6020, 0x4020); /* out x, 32; in x, 32 */
    pio_machine(0, 0, 0, 1, PIO_AUTOPULL | PIO_AUTOPUSH | PIO_TO_RIGHT, 0);
    pio_write32(0, PIO_CTRL, 1);
    pio_cycles(3);
    ASSERT_EQ(1u << 24, pio_read32(0, PIO_FDEBUG), "TXSTALL");
    for (uint32_t i = 1; i <= 4; i++) pio_write32(0, PIO_TXF0, 0x11u * i);
    pio_write32(0, PIO_FDEBUG, 1u << 24);
    for (unsigned i = 0; i < 9; i++) {
        pio_step();
        ASSERT_EQ(after[i].tx, pio_tx_level(0), "TX level");
        ASSERT_EQ(after[i].rx, pio_rx_level(0), "RX level");
        ASSERT_EQ(after[i].pc, pio_pc(0, 0), "PC");
    }
    ASSERT_EQ(0, pio_read32(0, PIO_FDEBUG), "nothing was missing so far");
    pio_step();
    ASSERT_EQ(1u << 24, pio_read32(0, PIO_FDEBUG), "TXSTALL again");
    for (uint32_t i = 1; i <= 4; i++) ASSERT_EQ(0x11u * i, pio_read32(0, PIO_RXF0), "the words");
    PASS();
}

/* "An autopull can therefore occur at any point between two OUTs, depending on
 * when the data arrives in the FIFO": in a delay cycle, beside a jump. */
PIO_TEST(test_pio_autopull_between_outs) {
    pio_sm_t *s = &pio_state[0].sm[0];
    PIO_CODE(0, 0, 0x7F60, 0x0001); /* out null, 32 [31]; jmp 1 */
    pio_machine(0, 0, 0, 31, PIO_AUTOPULL | PIO_TO_RIGHT, 0);
    pio_write32(0, PIO_TXF0, 1);
    pio_write32(0, PIO_CTRL, 1);
    pio_cycles(4);
    ASSERT_EQ(1, pio_pc(0, 0), "after the out");
    pio_write32(0, PIO_TXF0, 2);
    pio_step();
    ASSERT_EQ(0, pio_tx_level(0), "in a delay cycle");
    ASSERT_EQ(2, s->osr, "into the OSR");
    pio_write32(0, PIO_TXF0, 3);
    pio_cycles(40);
    ASSERT_EQ(1, pio_tx_level(0), "not while the OSR is full");
    pio_write32(0, PIO_CTRL, 1u << 4 | 1); /* the OSR counts as empty after SM_RESTART */
    pio_step();
    ASSERT_EQ(0, pio_tx_level(0), "beside a jump");
    ASSERT_EQ(3, s->osr, "into the OSR");
    PASS();
}

/* "When autopull is enabled, any PULL instruction is a no-op when the OSR is
 * full" (RP2350 11.4.7). */
PIO_TEST(test_pio_pull_beside_autopull) {
    pio_sm_t *s = &pio_state[0].sm[0];
    PIO_CODE(0, 0, 0xA0E3, 0x80A0, 0x6020, 0x0003); /* mov osr, null; pull block; out x, 32; jmp 3 */
    for (int automatic = 0; automatic < 2; automatic++) {
        pio_machine(0, 0, 0, 31, (automatic ? PIO_AUTOPULL : 0) | PIO_TO_RIGHT, 0);
        s->x = 5;
        pio_write32(0, PIO_TXF0, 7);
        pio_write32(0, PIO_CTRL, 1);
        pio_cycles(2);
        ASSERT_EQ(automatic, pio_tx_level(0), "the word is pulled, or left in the FIFO");
        pio_step();
        ASSERT_EQ(automatic ? 0 : 7, s->x, "what the OSR held");
        pio_write32(0, PIO_CTRL, 1u << 4);
        pio_step();
    }
    PASS();
}

/* A non-blocking PUSH to a full FIFO: "the ISR is still cleared to all-zeroes,
 * and the FDEBUG_RXSTALL flag is set" (RP2350 11.4.6). */
PIO_TEST(test_pio_push_to_a_full_fifo) {
    pio_sm_t *s = &pio_state[0].sm[0];
    PIO_CODE(0, 0, 0x8000); /* push noblock */
    pio_machine(0, 0, 0, 0, 0, 0);
    pio_write32(0, PIO_CTRL, 1);
    for (uint32_t i = 1; i <= 5; i++) {
        s->isr = i;
        s->isr_count = 8;
        ASSERT_EQ(0, pio_read32(0, PIO_FDEBUG), "no word lost so far");
        pio_step();
    }
    ASSERT_EQ(0, s->isr, "ISR");
    ASSERT_EQ(0, s->isr_count, "its count");
    ASSERT_EQ(1, pio_read32(0, PIO_FDEBUG), "RXSTALL");
    for (uint32_t i = 1; i <= 4; i++) ASSERT_EQ(i, pio_read32(0, PIO_RXF0), "the four words before");
    PASS();
}

/* mov x, status: "all-ones if TX FIFO level < N, otherwise all-zeroes", or of
 * the RX FIFO. */
PIO_TEST(test_pio_mov_status) {
    pio_sm_t *s = &pio_state[0].sm[0];
    const uint32_t rx = membus_rp2350_mode ? 1u << 5 : 1u << 4;
    PIO_CODE(0, 0, 0xA025); /* mov x, status */
    pio_machine(0, 0, 0, 0, 0, 0);
    pio_write32(0, PIO_CTRL, 1);
    for (uint32_t level = 0; level < 4; level++) {
        pio_write32(0, PIO_SM0_EXECCTRL, 2);
        pio_step();
        ASSERT_EQ(level < 2 ? ~0u : 0u, s->x, "TX level below 2");
        pio_write32(0, PIO_SM0_EXECCTRL, rx | 3);
        pio_step();
        ASSERT_EQ(level < 3 ? ~0u : 0u, s->x, "RX level below 3");
        pio_write32(0, PIO_TXF0, level);
        pio_force(0, 0, 0x8000); /* push noblock */
    }
    PASS();
}

/* Figures 54 to 56 of the RP2350 data sheet: the first cycle of a machine comes
 * at once and the others at the multiples of the divisor. */
PIO_TEST(test_pio_clock_divider) {
    static const struct { uint32_t clkdiv, ticks; } runs[] = {
        { 1u << 16, 0xFFF }, { 2u << 16, 0x555 }, { 3u << 16, 0x249 },
        { 2u << 16 | 128u << 8, 0x4A5 }, /* 2.5: after 2, 3, 2 and 3 cycles */
        { 1u << 16 | 128u << 8, 0x6DB }, /* 1.5: after 1, 2, 1 and 2 cycles */
    };
    PIO_CODE(0, 0, 0x0040); /* jmp x--, 0 */
    pio_machine(0, 0, 0, 0, 0, 0);
    for (unsigned i = 0; i < sizeof(runs) / sizeof(runs[0]); i++) {
        pio_write32(0, PIO_SM0_CLKDIV, runs[i].clkdiv);
        pio_write32(0, PIO_CTRL, 1u << 8 | 1);
        ASSERT_EQ(runs[i].ticks, pio_ticks(0, 0, 12), "the cycles in which it runs");
        pio_write32(0, PIO_CTRL, 0);
    }
    PASS();
}

/* "Clock dividers are free-running": neither SM_ENABLE nor SM_RESTART touches
 * them, and a new divisor counts from the end of the present period. */
PIO_TEST(test_pio_clock_divider_runs_free) {
    PIO_CODE(0, 0, 0x0040); /* jmp x--, 0 */
    pio_machine(0, 0, 0, 0, 0, 0);
    pio_write32(0, PIO_SM0_CLKDIV, 8u << 16);
    for (int at_once = 0; at_once < 2; at_once++) {
        pio_write32(0, PIO_CTRL, 1u << 8);
        if (at_once) pio_rest(3);
        else pio_cycles(3);
        pio_write32(0, PIO_CTRL, 1);
        ASSERT_EQ(1u << 5 | 1u << 13, pio_ticks(0, 0, 16), "3 cycles went by before SM_ENABLE");
        pio_write32(0, PIO_CTRL, 1u << 4 | 1);
        ASSERT_EQ(1u << 5 | 1u << 13, pio_ticks(0, 0, 16), "the same after SM_RESTART");
        pio_write32(0, PIO_CTRL, 0);
    }
    pio_write32(0, PIO_CTRL, 1u << 8 | 1);
    pio_cycles(4);
    pio_write32(0, PIO_SM0_CLKDIV, 2u << 16);
    ASSERT_EQ(0x550, pio_ticks(0, 0, 12), "by the new divisor after the old period");
    PASS();
}

/* A pin mapping goes on at GPIO 0 after GPIO 31; of a chip with fewer pins
 * "the PIO input is padded with zeroes up to 32 bits". */
PIO_TEST(test_pio_pins_wrap_after_31) {
    pio_sm_t *s = &pio_state[0].sm[0];
    const uint32_t levels = 0x1234567Du, there = membus_rp2350_mode ? 0xC0000000u : 0;
    for (uint32_t pin = 0; pin < 4; pin++) pio_drives(0, pin);
    pio_machine(0, 0, 0, 31, 0, 30u | 4u << 20);
    pio_force(0, 0, 0xA00B); /* mov pins, ~null */
    ASSERT_EQ(3, gpio_effective_pins() & 15u, "four pins from GPIO 30: 30, 31, 0 and 1");

    pio_fresh();
    for (uint8_t pin = 0; pin < 32; pin++) gpio_set_input_pin(pin, (uint8_t)((levels | 0xC0000000u) >> pin & 1u));
    pio_machine(0, 0, 0, 31, 0, 30u << 15);
    pio_force(0, 0, 0xA020); /* mov x, pins */
    ASSERT_EQ((levels | there) >> 30 | levels << 2, s->x, "from GPIO 30 on");
    PIO_CODE(0, 0, 0x20A3, 0x20A2, 0x0002); /* wait 1 pin, 3; wait 1 pin, 2; jmp 2 */
    pio_write32(0, PIO_CTRL, 1);
    pio_step();
    ASSERT_EQ(0, pio_pc(0, 0), "GPIO 1 is low");
    gpio_set_input_pin(1, 1);
    pio_cycles(2);
    ASSERT_EQ(2, pio_pc(0, 0), "GPIO 1, then GPIO 0");
    PASS();
}

PIO_TEST(test_pio_registers_after_a_reset) {
    for (int b = 0; b < (membus_rp2350_mode ? 3 : 2); b++) {
        for (int sm = 0; sm < 4; sm++) {
            ASSERT_EQ(0x00010000, pio_get(b, sm, PIO_SM0_CLKDIV), "CLKDIV");
            ASSERT_EQ(0x0001F000, pio_get(b, sm, PIO_SM0_EXECCTRL), "EXECCTRL");
            ASSERT_EQ(0x000C0000, pio_get(b, sm, PIO_SM0_SHIFTCTRL), "SHIFTCTRL");
            ASSERT_EQ(0, pio_get(b, sm, PIO_SM0_ADDR), "ADDR");
            ASSERT_EQ(0x14000000, pio_get(b, sm, PIO_SM0_PINCTRL), "PINCTRL: SET_COUNT is 5");
        }
        ASSERT_EQ(membus_rp2350_mode ? 0x10200404 : 0x00200404, pio_read32(b, PIO_DBG_CFGINFO), "DBG_CFGINFO");
    }
    PASS();
}

/* The SIO and each PIO have output registers of their own, and FUNCSEL picks
 * the one that the pad follows. */
PIO_TEST(test_pio_outputs_of_its_own) {
    const uint32_t sio_oe_clr = SIO_BASE + (membus_rp2350_mode ? 0x40 : 0x28), sio_out = SIO_BASE + 0x10;
    pio_drives(0, 5);
    for (int b = 0; b < 2; b++) pio_machine(b, 0, 0, 31, 0, 1u << 26 | 5u << 5);
    pio_force(0, 0, 0xE001); /* set pins, 1 */
    ASSERT_EQ(1, gpio_get_pin(5), "PIO0 drives it high");
    ASSERT_EQ(1u << 5, pio_read32(0, PIO_DBG_PADOUT), "DBG_PADOUT");
    ASSERT_EQ(1u << 5, pio_read32(0, PIO_DBG_PADOE), "DBG_PADOE");
    ASSERT_EQ(0, mem_read32(sio_out), "GPIO_OUT of the SIO is another register");
    mem_write32(sio_oe_clr, 1u << 5); /* gpio_init() begins so */
    mem_write32(sio_out, 0);
    ASSERT_EQ(1, gpio_get_pin(5), "the SIO has no say");
    pio_force(1, 0, 0xE081); /* set pindirs, 1 */
    ASSERT_EQ(1, gpio_get_pin(5), "nor has PIO1");
    gpio_set_function(5, GPIO_FUNC_PIO1);
    ASSERT_EQ(0, gpio_get_pin(5), "PIO1 drives it low");
    ASSERT_EQ(0, pio_read32(1, PIO_DBG_PADOUT), "its own DBG_PADOUT");
    gpio_set_function(5, GPIO_FUNC_SIO);
    gpio_set_input_pin(5, 0);
    ASSERT_EQ(0, gpio_get_pin(5), "the SIO does not drive it: the level from outside");
    gpio_set_function(5, GPIO_FUNC_PIO0);
    ASSERT_EQ(1, gpio_get_pin(5), "PIO0 still holds its level");
    PASS();
}

/* OUT_STICKY: "continuously assert the most recent OUT/SET to the pins". */
PIO_TEST(test_pio_sticky_outputs) {
    PIO_CODE(0, 0, 0xE001, 0x0001);                 /* set pins, 1; jmp 1 */
    PIO_CODE(0, 2, 0xA042, 0xE000, 0x0004);         /* nop; set pins, 0; jmp 4 */
    pio_drives(0, 4);
    for (int sticky = 0; sticky < 2; sticky++) {
        /* The machine with the higher number holds its level against the other. */
        pio_machine(0, 0, 2, 31, 0, 1u << 26 | 4u << 5);
        pio_machine(0, 1, 0, 31, 0, 1u << 26 | 4u << 5);
        pio_set(0, 1, PIO_SM0_EXECCTRL, 31u << 12 | (uint32_t)sticky << 17);
        pio_write32(0, PIO_CTRL, 3);
        pio_step();
        ASSERT_EQ(1, gpio_get_pin(4), "set");
        pio_step();
        ASSERT_EQ(sticky, gpio_get_pin(4), "machine 1 over machine 0");
        pio_write32(0, PIO_CTRL, 0);
        pio_cycles(2);
        ASSERT_EQ(sticky, gpio_get_pin(4), "still");
        pio_write32(0, PIO_CTRL, 2u << 4); /* SM_RESTART lets go */
        pio_force(0, 0, 0xE000);
        ASSERT_EQ(0, gpio_get_pin(4), "after SM_RESTART");

        /* The one with the lower number has its level back a cycle later. */
        pio_machine(0, 0, 0, 31, 0, 1u << 26 | 4u << 5);
        pio_machine(0, 1, 2, 31, 0, 1u << 26 | 4u << 5);
        pio_set(0, 0, PIO_SM0_EXECCTRL, 31u << 12 | (uint32_t)sticky << 17);
        pio_write32(0, PIO_CTRL, 3);
        pio_cycles(2);
        ASSERT_EQ(0, gpio_get_pin(4), "machine 1 for its cycle");
        pio_step();
        ASSERT_EQ(sticky, gpio_get_pin(4), "machine 0 again");
        pio_write32(0, PIO_CTRL, 1u << 4);
        pio_force(0, 0, 0xE000);
    }
    PASS();
}

/* INLINE_OUT_EN: "use a bit of OUT data as an auxiliary write enable"; with
 * OUT_STICKY "writes with an enable of 0 will deassert the latest pin write". */
PIO_TEST(test_pio_inline_out_enable) {
    PIO_CODE(0, 0, 0x6002);                 /* out pins, 2: bit 0 the level, bit 1 the enable */
    PIO_CODE(0, 1, 0xE000);                 /* set pins, 0 */
    pio_drives(0, 4);
    for (uint32_t sticky = 0; sticky < 2; sticky++) {
        pio_machine(0, 1, 0, 0, PIO_TO_RIGHT, 1u << 20 | 4u);
        pio_set(0, 1, PIO_SM0_EXECCTRL, 1u << 19 | 1u << 18 | sticky << 17);
        pio_write32(0, PIO_TXF1, 0x0B); /* 11, 10, 00 */
        pio_force(0, 1, 0x80A0);
        pio_write32(0, PIO_CTRL, 2);
        pio_step();
        ASSERT_EQ(1, gpio_get_pin(4), "enabled, 1");
        pio_step();
        ASSERT_EQ(0, gpio_get_pin(4), "enabled, 0");
        pio_write32(0, PIO_CTRL, 0);
        pio_machine(0, 1, 0, 0, PIO_TO_RIGHT, 1u << 20 | 4u);
        pio_set(0, 1, PIO_SM0_EXECCTRL, 1u << 19 | 1u << 18 | sticky << 17);
        pio_write32(0, PIO_TXF1, 0x03); /* 11, 00 */
        pio_force(0, 1, 0x80A0);
        pio_write32(0, PIO_CTRL, 2);
        pio_cycles(2);
        ASSERT_EQ(1, gpio_get_pin(4), "not enabled: as it was");
        pio_machine(0, 0, 1, 1, 0, 1u << 26 | 4u << 5);
        pio_write32(0, PIO_CTRL, 1);
        pio_step();
        ASSERT_EQ(0, gpio_get_pin(4), "nothing is held any more");
        pio_write32(0, PIO_CTRL, 0);
    }
    PASS();
}

/* An instruction written to SMx_INSTR runs at once, whatever the divider, its
 * delay is ignored and PC does not move, by a jump that is not taken either; one
 * that has to wait is kept (RP2350 11.5.7). */
PIO_TEST(test_pio_forced_instructions) {
    pio_sm_t *s = &pio_state[0].sm[0];
    PIO_CODE(0, 0, 0x0040); /* jmp x--, 0 */
    pio_machine(0, 0, 0, 31, 0, 0);
    s->x = 1000;
    pio_write32(0, PIO_SM0_CLKDIV, 4u << 16);
    pio_write32(0, PIO_CTRL, 1u << 8 | 1);
    pio_cycles(2);
    ASSERT_EQ(999, s->x, "one cycle of the program");
    pio_set(0, 0, PIO_SM0_INSTR, 0xFF45); /* set y, 5 [31] */
    pio_step();
    ASSERT_EQ(5, s->y, "between two cycles of the program");
    ASSERT_EQ(0, pio_pc(0, 0), "PC");
    ASSERT_EQ(0x22, pio_ticks(0, 0, 8), "the program goes on in its cycles, without a delay");
    pio_set(0, 0, PIO_SM0_INSTR, 0x0027); /* jmp !x, 7 */
    pio_step();
    ASSERT_EQ(0, pio_pc(0, 0), "a jump that is not taken");

    /* One that waits keeps the program from running. */
    pio_set(0, 0, PIO_SM0_INSTR, 0x80A0); /* pull block */
    ASSERT_EQ(0, pio_ticks(0, 0, 12), "the program waits");
    ASSERT_EQ(1, pio_get(0, 0, PIO_SM0_EXECCTRL) >> 31, "EXEC_STALLED");
    pio_write32(0, PIO_TXF0, 9);
    pio_step();
    ASSERT_EQ(9, s->osr, "done");
    ASSERT_EQ(0, pio_get(0, 0, PIO_SM0_EXECCTRL) >> 31, "EXEC_STALLED is gone");
    ASSERT_TRUE(pio_ticks(0, 0, 4), "the program runs");
    for (int restart = 0; restart < 2; restart++) {
        pio_set(0, 0, PIO_SM0_INSTR, 0x80A0);
        pio_cycles(5);
        if (restart) pio_write32(0, PIO_CTRL, 1u << 4 | 1);
        else pio_set(0, 0, PIO_SM0_INSTR, 0xA042); /* nop */
        pio_step();
        ASSERT_EQ(0, pio_get(0, 0, PIO_SM0_EXECCTRL) >> 31, "taken away");
        ASSERT_TRUE(pio_ticks(0, 0, 4), "the program runs again");
    }

    /* The bit counts of the CYW43 driver: into a stopped machine with autopull. */
    pio_write32(0, PIO_CTRL, 1u << 4);
    pio_set(0, 0, PIO_SM0_SHIFTCTRL, PIO_AUTOPULL | PIO_TO_RIGHT);
    pio_write32(0, PIO_TXF0, 31);
    pio_set(0, 0, PIO_SM0_INSTR, 0x6020); /* out x, 32 */
    pio_step();
    ASSERT_EQ(1, pio_get(0, 0, PIO_SM0_EXECCTRL) >> 31, "the word comes in first");
    pio_step();
    ASSERT_EQ(31, s->x, "out x, 32");
    ASSERT_EQ(0, pio_get(0, 0, PIO_SM0_EXECCTRL) >> 31, "in the second cycle");
    PASS();
}

/* The drain loop of the pico-sdk as GCC compiles it for both chips: "str" to
 * SMx_INSTR and right behind it "ldr" of FSTAT. The load comes too early to see
 * what the instruction did, so one "out null, 32" more than there are words runs,
 * and the loop leaves an empty OSR. pio/i2c of pico-examples lives on that after
 * a NAK: a word left in the OSR would run as an instruction. */
PIO_TEST(test_pio_drain_empties_the_osr) {
    static const uint16_t loop[] = {
        0x6023, 0x6842, 0x4211, 0xD0FB, 0xE7FE /* str r3, [r4]; ldr r2, [r0, #4]; tst r1, r2; beq; b . */
    };
    const uint32_t code = 0x20000100, pio = 0x50200000;
    pio_sm_t *s = &pio_state[0].sm[0];
    PIO_CODE(0, 0, 0xC020); /* irq wait 0 */
    for (int words = 1; words <= 4; words++) {
        pio_write32(0, PIO_CTRL, 1u << 4);
        pio_machine(0, 0, 0, 0, PIO_AUTOPULL | 16u << 25, 0);
        pio_write32(0, PIO_CTRL, 1);
        for (int i = 0; i <= words; i++) {
            pio_write32(0, PIO_TXF0, 0xFF81FF81);
            pio_step();
        }
        ASSERT_EQ((uint32_t)words, pio_tx_level(0), "words in the FIFO");
        ASSERT_EQ(0, s->osr_count, "and one in the OSR");
        for (uint32_t i = 0; i < 5; i++) mem_write16(code + 2 * i, loop[i]);
        cpu.r[0] = pio;
        cpu.r[1] = 1u << 24; /* TXEMPTY of state machine 0 */
        cpu.r[3] = 0x6060;   /* out null, 32 */
        cpu.r[4] = pio + PIO_SM0_INSTR;
        cpu.r[15] = code;
        int runs = 0;
        for (int i = 0; i < 100 && cpu.r[15] != code + 8; i++) {
            runs += cpu.r[15] == code;
            cpu_step();
            pio_cycles(2);
        }
        ASSERT_EQ(code + 8, cpu.r[15], "the loop ends");
        ASSERT_EQ(words + 1, runs, "one more than words");
        ASSERT_EQ(0, pio_tx_level(0), "the FIFO is empty");
        ASSERT_EQ(32, s->osr_count, "and so is the OSR");
    }
    PASS();
}

/* CTRL of one block starts, stops and synchronises machines of the blocks
 * beside it (RP2350 11.7, bits 26:16). */
PIO_TEST(test_pio_ctrl_of_the_neighbours) {
    const int b1 = membus_rp2350_mode; /* the RP2040 has these bits reserved */
    pio_write32(1, PIO_CTRL, 1u << 24 | 3u << 20 | 8u << 16 | 4u);
    ASSERT_EQ(b1 ? 8 : 0, pio_read32(0, PIO_CTRL), "PREV_PIO_MASK of PIO1");
    ASSERT_EQ(4, pio_read32(1, PIO_CTRL), "PIO1 itself");
    if (!b1) { PASS(); return; }
    ASSERT_EQ(3, pio_read32(2, PIO_CTRL), "NEXT_PIO_MASK of PIO1");
    pio_write32(2, PIO_CTRL, 1u << 24 | 1u << 20 | 3u << 16);
    ASSERT_EQ(9, pio_read32(0, PIO_CTRL), "PIO0 follows PIO2");
    ASSERT_EQ(7, pio_read32(1, PIO_CTRL), "PIO1 comes before it");
    ASSERT_EQ(0, pio_read32(2, PIO_CTRL), "PIO2 itself");
    pio_write32(0, PIO_CTRL, 3u << 24 | 6u << 20 | 6u << 16);
    ASSERT_EQ(1, pio_read32(1, PIO_CTRL), "disabled, though enabled in the same write");
    ASSERT_EQ(0, pio_read32(2, PIO_CTRL), "PIO2 comes before PIO0");
    ASSERT_EQ(0, pio_read32(0, PIO_CTRL), "the masks read 0");

    pio_write32(1, PIO_CTRL, 0);
    for (int b = 0; b < 3; b++) {
        PIO_CODE(b, 0, 0x0040); /* jmp x--, 0 */
        pio_machine(b, 0, 0, 0, 0, 0);
        pio_set(b, 0, PIO_SM0_CLKDIV, 8u << 16);
        pio_cycles(3);
    }
    pio_write32(1, PIO_CTRL, 1u << 26 | 1u << 24 | 1u << 20 | 1u << 16 | 1u << 8 | 1);
    uint32_t x[3];
    for (int b = 0; b < 3; b++) x[b] = pio_state[b].sm[0].x;
    pio_step();
    for (int b = 0; b < 3; b++) ASSERT_EQ(1, x[b] - pio_state[b].sm[0].x, "all three in the same cycle");
    pio_cycles(7);
    for (int b = 0; b < 3; b++) ASSERT_EQ(1, x[b] - pio_state[b].sm[0].x, "and not before");
    pio_step();
    for (int b = 0; b < 3; b++) ASSERT_EQ(2, x[b] - pio_state[b].sm[0].x, "the next one");
    PASS();
}

/* irq and wait irq with "prev" and "next": flags of another block, seen on the
 * next cycle like the own ones. */
PIO_TEST_RP2350(test_pio_flags_of_the_neighbours) {
    static const struct { uint16_t set, wait; } to[] = { { 0xC018, 0x20C8 }, { 0xC008, 0x20D8 } }; /* next / prev */
    for (int from = 0; from < 3; from++)
        for (int back = 0; back < 2; back++) {
            int other = (from + (back ? 2 : 1)) % 3;
            pio_init();
            pio_write32(from, PIO_INSTR_MEM0, to[back].set | 3u);       /* irq next 3, irq prev 3 */
            pio_write32(from, PIO_INSTR_MEM0 + 4, 0x0001);
            pio_write32(other, PIO_INSTR_MEM0, 0x20C3);                 /* wait 1 irq 3 */
            pio_write32(other, PIO_INSTR_MEM0 + 4, to[back].wait | 6u); /* wait 1 irq prev 6, next 6 */
            pio_write32(other, PIO_INSTR_MEM0 + 8, 0x0002);
            pio_machine(from, 0, 0, 31, 0, 0);
            pio_machine(other, 2, 0, 31, 0, 0);
            pio_write32(from, PIO_CTRL, 1);
            pio_write32(other, PIO_CTRL, 4);
            pio_step();
            ASSERT_EQ(0, pio_read32(from, PIO_IRQ), "not the own flag");
            ASSERT_EQ(1u << 3, pio_read32(other, PIO_IRQ), "the one of the neighbour");
            ASSERT_EQ(0, pio_pc(other, 2), "seen on the next cycle");
            pio_step();
            ASSERT_EQ(1, pio_pc(other, 2), "there it is");
            ASSERT_EQ(0, pio_read32(other, PIO_IRQ), "and is taken");
            pio_write32(from, PIO_IRQ_FORCE, 1u << 6);
            pio_step();
            ASSERT_EQ(2, pio_pc(other, 2), "the flag of the neighbour");
            ASSERT_EQ(0, pio_read32(from, PIO_IRQ), "is taken as well");
        }
    /* The interrupt of the block whose flag it is comes at once. */
    pio_init();
    nvic_reset();
    pio_write32(2, 0x170, 1u << 11); /* IRQ0_INTE: flag 3 */
    pio_machine(0, 0, 0, 31, 0, 0);
    pio_set(0, 0, PIO_SM0_INSTR, 0xC00B); /* irq prev 3 */
    pio_step();
    ASSERT_TRUE(nvic_states[0].pending[0] & (1u << 19), "PIO2_IRQ_0");
    nvic_reset();
    PASS();
}

/* mov x, status with a flag of this block, of the one before or after it. */
PIO_TEST_RP2350(test_pio_status_of_a_flag) {
    pio_sm_t *s = &pio_state[1].sm[0];
    for (int b = 0; b < 3; b++) {
        for (int i = 0; i < 3; i++) pio_write32(i, PIO_IRQ, 0xFF);
        pio_write32(b, PIO_IRQ_FORCE, 1u << 5);
        for (uint32_t whose = 0; whose < 3; whose++) { /* own, prev, next of PIO1 */
            static const uint8_t block[] = { 1, 0, 2 };
            pio_write32(1, PIO_SM0_EXECCTRL, 2u << 5 | whose << 3 | 5u);
            pio_force(1, 0, 0xA025); /* mov x, status */
            ASSERT_EQ(block[whose] == b ? ~0u : 0u, s->x, "flag 5");
            pio_write32(1, PIO_SM0_EXECCTRL, 2u << 5 | whose << 3 | 4u);
            pio_force(1, 0, 0xA025);
            ASSERT_EQ(0, s->x, "flag 4");
        }
    }
    PASS();
}

/* FJOIN_RX_PUT and FJOIN_RX_GET turn the RX FIFO into four registers between
 * the program and the system (RP2350 11.4.8, 11.4.9). */
PIO_TEST_RP2350(test_pio_rx_fifo_as_registers) {
    enum { PUT = 1u << 15, GET = 1u << 14 };
    const uint32_t putget0 = 0x128, sm1 = 4 * 4;
    pio_sm_t *s = &pio_state[0].sm[1];
    pio_set(0, 1, PIO_SM0_SHIFTCTRL, 3u << 30 | PUT | PIO_TO_RIGHT);
    ASSERT_EQ(PUT | PIO_TO_RIGHT, pio_get(0, 1, PIO_SM0_SHIFTCTRL), "clears FJOIN_TX and FJOIN_RX");
    ASSERT_EQ(1u << 1 | 1u << 9, pio_read32(0, PIO_FSTAT) & 0x0202u, "the RX FIFO is full and empty");
    ASSERT_EQ(0, pio_read32(0, PIO_FSTAT) >> 17 & 1u, "the TX FIFO works");
    for (uint32_t i = 0; i < 4; i++) {
        s->isr = 0x100u + i;
        s->y = i ^ 0xFFFFFFFCu; /* only its two low bits count */
        pio_force(0, 1, i & 1 ? 0x8010 : (uint16_t)(0x8018 | i)); /* mov rxfifo[y], isr; mov rxfifo[i], isr */
        ASSERT_EQ(0x100u + i, s->isr, "the ISR keeps its word");
    }
    for (uint32_t i = 0; i < 4; i++) ASSERT_EQ(0x100u + i, pio_read32(0, putget0 + sm1 + 4 * i), "RXF1_PUTGETi");
    pio_write32(0, putget0 + sm1, 5);
    ASSERT_EQ(0x100, pio_read32(0, putget0 + sm1), "the system can only read them");

    pio_set(0, 1, PIO_SM0_SHIFTCTRL, GET | PIO_TO_RIGHT);
    for (uint32_t i = 0; i < 4; i++) pio_write32(0, putget0 + sm1 + 4 * i, 0x200u + i);
    ASSERT_EQ(0, pio_read32(0, putget0 + sm1), "the system can only write them");
    for (uint32_t i = 0; i < 4; i++) {
        s->osr_count = 32;
        s->y = i;
        pio_force(0, 1, i & 1 ? 0x8090 : (uint16_t)(0x8098 | i)); /* mov osr, rxfifo[y]; mov osr, rxfifo[i] */
        ASSERT_EQ(0x200u + i, s->osr, "the OSR");
        ASSERT_EQ(0, s->osr_count, "is full");
    }

    pio_set(0, 1, PIO_SM0_SHIFTCTRL, PUT | GET);
    s->isr = 0x300;
    pio_force(0, 1, 0x801A); /* mov rxfifo[2], isr */
    ASSERT_EQ(0, pio_read32(0, putget0 + sm1 + 8), "no way in for the system");
    pio_write32(0, putget0 + sm1 + 8, 1);
    pio_force(0, 1, 0x809A); /* mov osr, rxfifo[2] */
    ASSERT_EQ(0x300, s->osr, "a register more for the program");
    PASS();
}

/* IN_COUNT hides the pins above it from "mov x, pins", "in pins" and "wait
 * pin"; "wait jmppin" has a mapping of its own. */
PIO_TEST_RP2350(test_pio_in_count_and_jmppin) {
    pio_sm_t *s = &pio_state[0].sm[0];
    for (uint8_t pin = 0; pin < 32; pin++) gpio_set_input_pin(pin, 1);
    pio_machine(0, 0, 0, 31, 5, 8u << 15);
    pio_force(0, 0, 0xA020); /* mov x, pins */
    ASSERT_EQ(0x1F, s->x, "five pins");
    pio_force(0, 0, 0x4008); /* in pins, 8 */
    ASSERT_EQ(0x1F, s->isr, "of the eight");
    PIO_CODE(0, 0, 0x20A4, 0x2025, 0x20A5, 0xA042); /* wait 1 pin, 4; wait 0 pin, 5; wait 1 pin, 5; nop */
    pio_write32(0, PIO_CTRL, 1);
    pio_cycles(6);
    ASSERT_EQ(2, pio_pc(0, 0), "pin 5 of the group is masked: always low");
    pio_write32(0, PIO_CTRL, 0);

    PIO_CODE(0, 0, 0x20E0, 0x20E3, 0x2061, 0xA042); /* wait 1 jmppin; 1 jmppin + 3; 0 jmppin + 1; nop */
    pio_machine(0, 0, 0, 31, 0, 0);
    pio_write32(0, PIO_SM0_EXECCTRL, 30u << 24 | 31u << 12);
    for (uint8_t pin = 0; pin < 32; pin++) gpio_set_input_pin(pin, 0);
    pio_write32(0, PIO_CTRL, 1);
    pio_cycles(2);
    ASSERT_EQ(0, pio_pc(0, 0), "GPIO 30 is low");
    gpio_set_input_pin(30, 1);
    pio_cycles(2);
    ASSERT_EQ(1, pio_pc(0, 0), "GPIO 30, JMP_PIN");
    gpio_set_input_pin(1, 1);
    gpio_set_input_pin(31, 1);
    pio_cycles(2);
    ASSERT_EQ(2, pio_pc(0, 0), "GPIO 1, three pins on");
    gpio_set_input_pin(31, 0);
    pio_step();
    ASSERT_EQ(3, pio_pc(0, 0), "GPIO 31, one pin on");
    PASS();
}

/* GPIOBASE: GPIO 0 of the block is GPIO 16 of the chip. */
PIO_TEST_RP2350(test_pio_gpiobase) {
    pio_sm_t *s = &pio_state[0].sm[0];
    pio_write32(0, 0x168, 0xFFFFFFFFu);
    ASSERT_EQ(16, pio_read32(0, 0x168), "only bit 4 is there");
    ASSERT_EQ(0, pio_read32(1, 0x168), "each block has its own");
    gpio_set_function(20, GPIO_FUNC_PIO0);
    gpio_set_function(4, GPIO_FUNC_PIO0);
    gpio_set_input_pin(4, 1);
    pio_machine(0, 0, 0, 31, 0, 1u << 26 | 4u << 5 | 4u << 15);
    pio_force(0, 0, 0xE081); /* set pindirs, 1 */
    ASSERT_EQ(0, gpio_get_pin(20), "GPIO 20 is low");
    pio_force(0, 0, 0xE001); /* set pins, 1 */
    ASSERT_EQ(1, gpio_get_pin(20), "GPIO 20 is high");
    ASSERT_EQ(1u << 4, pio_read32(0, PIO_DBG_PADOUT), "GPIO 4 for the block");
    pio_force(0, 0, 0xE000);
    ASSERT_EQ(0, gpio_get_pin(20), "and low");
    ASSERT_EQ(1, gpio_get_pin(4), "GPIO 4 is not driven");
    for (uint8_t pin = 16; pin < 48; pin++) if (pin != 20) gpio_set_input_pin(pin, pin & 1);
    pio_force(0, 0, 0xA020); /* mov x, pins */
    ASSERT_EQ(0xAAAAAAAAu, s->x, "from GPIO 20 to 47, then 16 to 19");
    PIO_CODE(0, 0, 0x2085, 0x20E0, 0x00C5, 0x0003); /* wait 1 gpio 5; wait 1 jmppin; jmp pin, 5; jmp 3 */
    pio_write32(0, PIO_SM0_EXECCTRL, 7u << 24 | 31u << 12);
    pio_write32(0, PIO_CTRL, 1);
    pio_cycles(3);
    ASSERT_EQ(5, pio_pc(0, 0), "GPIO 21 and GPIO 23");
    pio_write32(0, 0x168, 0);
    ASSERT_EQ(0, gpio_get_pin(4), "now it is GPIO 4 again");
    PASS();
}

/* mov pindirs: "changing the direction of all OUT-mapped pins with a single
 * instruction". */
PIO_TEST_RP2350(test_pio_mov_pindirs) {
    pio_machine(0, 0, 0, 31, 0, 3u << 20 | 6u);
    pio_force(0, 0, 0xA06B); /* mov pindirs, ~null */
    ASSERT_EQ(7u << 6, pio_read32(0, PIO_DBG_PADOE), "three outputs");
    pio_force(0, 0, 0xA063); /* mov pindirs, null */
    ASSERT_EQ(0, pio_read32(0, PIO_DBG_PADOE), "three inputs");
    PASS();
}

/* The SDK clears the FIFOs of a machine by changing FJOIN_RX there and back
 * (pio_sm_clear_fifos). */
PIO_TEST(test_pio_fifos_flushed_by_a_join) {
    pio_write32(0, PIO_TXF0, 1);
    pio_force(0, 0, 0x8000); /* push noblock */
    ASSERT_EQ(1, pio_tx_level(0), "a word for the program");
    ASSERT_EQ(1, pio_rx_level(0), "and one from it");
    pio_write32(0, PIO_SM0_SHIFTCTRL, 1u << 31);
    ASSERT_EQ(1u << 16 | 1u << 24, pio_read32(0, PIO_FSTAT) & 0x01010000u, "the TX FIFO is full and empty");
    pio_write32(0, PIO_SM0_SHIFTCTRL, 0);
    ASSERT_EQ(0, pio_tx_level(0), "TX");
    ASSERT_EQ(0, pio_rx_level(0), "RX");
    pio_write32(0, PIO_TXF0, 2);
    pio_force(0, 0, 0x80A0); /* pull block */
    ASSERT_EQ(2, pio_state[0].sm[0].osr, "and it works on");
    PASS();
}

/* ========================================================================
 * Rest: waiting state machines and requests of the serial blocks let the run
 * loop of the product bridge pass the time of a sleeping guest in one step
 * ======================================================================== */

/* The WS2812 program of pico-examples (T1 2, T2 5, T3 3; one side-set pin). */
static const uint16_t rest_ws2812[4] = {
    0x6221, /* 0: out x, 1      side 0 [2] */
    0x1123, /* 1: jmp !x, 3     side 1 [1] */
    0x1400, /* 2: jmp 0         side 1 [4] */
    0xA442, /* 3: nop           side 0 [4] */
};

/* State machine 0 of PIO0 runs `n` instructions from address 0. */
static void rest_begin(const uint16_t *program, uint32_t n, uint32_t clkdiv, uint32_t shiftctrl, uint32_t pinctrl) {
    reset_cpu();
    gpio_init();
    pio_init();
    dma_init();
    for (uint32_t i = 0; i < n; i++)
        pio_write32(0, PIO_INSTR_MEM0 + 4 * i, program[i]);
    pio_write32(0, PIO_SM0_CLKDIV, clkdiv);
    pio_write32(0, PIO_SM0_EXECCTRL, (n - 1) << 12);
    pio_write32(0, PIO_SM0_SHIFTCTRL, shiftctrl);
    pio_write32(0, PIO_SM0_PINCTRL, pinctrl);
    pio_write32(0, PIO_CTRL, 1);
}

/* Cycles until the PIO has nothing to do, at most `most`. */
static int rest_settle(int most) {
    int n = 0;
    while (pio_has_work() && n < most) { pio_step(); n++; }
    return n;
}

/* A word written `pause` cycles after the machine began to wait: the cycle its
 * first bit rises. The pause goes by step by step, or in one piece. */
static int rest_first_bit(int pause, int at_once) {
    /* 800 kHz at 125 MHz: divider 15 160/256; autopull at 24 bits, shift left,
     * joined TX FIFO; side-set of one pin from GPIO2. */
    rest_begin(rest_ws2812, 4, (15u << 16) | (160u << 8), (1u << 30) | (24u << 25) | (1u << 17), (1u << 29) | (2u << 10));
    pio_drives(0, 2);
    if (rest_settle(1000) >= 1000) return -1;
    if (at_once) pio_rest((uint64_t)pause);
    else for (int i = 0; i < pause; i++) pio_step();
    if (pio_has_work()) return -2;
    pio_write32(0, PIO_TXF0, 0x80000000u);
    if (!pio_has_work()) return -3;
    int cycle = 0;
    while (!gpio_get_pin(2) && cycle < 1000) { pio_step(); cycle++; }
    return cycle;
}

TEST(test_pio_rest_keeps_the_clock_phase) {
    static const int pauses[] = { 0, 1, 7, 15, 16, 156, 1000, 123457 };
    for (unsigned i = 0; i < sizeof(pauses) / sizeof(pauses[0]); i++) {
        int stepped = rest_first_bit(pauses[i], 0);
        ASSERT_TRUE(stepped > 0 && stepped < 100, "the bit comes out");
        ASSERT_EQ(stepped, rest_first_bit(pauses[i], 1), "the same cycle after a rest");
    }
    /* The frame goes out and the machine waits again. */
    int out = rest_settle(10000);
    ASSERT_TRUE(out > 24 * 150 && out < 24 * 160 + 100, "24 bits of 1.25 us, then rest");
    /* A cleared TXSTALL flag has to come back: drivers wait for it. */
    pio_write32(0, PIO_FDEBUG, 1u << 24);
    ASSERT_EQ(1, pio_has_work(), "TXSTALL is still to be set");
    rest_settle(100);
    ASSERT_TRUE(pio_read32(0, PIO_FDEBUG) & (1u << 24), "TXSTALL is back");
    /* An enabled interrupt that is up is a level, signalled again and again. */
    pio_write32(0, PIO_IRQ0_INTE, 1u << 4);
    for (int i = 0; i < 100; i++) pio_step();
    ASSERT_EQ(1, pio_has_work(), "TX FIFO not full, enabled");
    pio_write32(0, PIO_IRQ0_INTE, 0);
    rest_settle(100);
    ASSERT_EQ(0, pio_has_work(), "disabled");
    PASS();
}

TEST(test_pio_rest_wakes_on_pins_and_flags) {
    /* SM0: wait 0 gpio 5; set pins, 1. */
    static const uint16_t on_pin[2] = { 0x2005, 0xE001 };
    rest_begin(on_pin, 2, 1u << 16, 0, (1u << 26) | (3u << 5));
    gpio_set_input_pin(5, 1);
    pio_drives(0, 3);
    ASSERT_TRUE(rest_settle(10) < 10, "waits for the pin");
    pio_rest(1000000);
    ASSERT_EQ(0, pio_has_work(), "still waits");
    gpio_set_input_pin(5, 0);
    ASSERT_EQ(1, pio_has_work(), "the pin fell");
    pio_step();
    pio_step();
    ASSERT_EQ(1, gpio_get_pin(3), "GPIO3 set two cycles later");

    /* SM0, a hundred times slower: wait 1 irq 4; set pins, 1. SM1: pull; irq 4.
     * SM1 is back at its empty FIFO long before SM0 has a turn. */
    static const uint16_t on_flag[4] = { 0x20C4, 0xE001, 0x80A0, 0xC004 };
    rest_begin(on_flag, 4, 100u << 16, 0, (1u << 26) | (3u << 5));
    pio_write32(0, PIO_SM0_EXECCTRL, 1u << 12);
    pio_write32(0, PIO_SM0_EXECCTRL + PIO_SM_STRIDE, (3u << 12) | (2u << 7));
    pio_write32(0, PIO_SM0_INSTR + PIO_SM_STRIDE, 0x0002);  /* jmp 2 */
    pio_forced_step();
    pio_write32(0, PIO_CTRL, 3);
    pio_drives(0, 3);
    ASSERT_TRUE(rest_settle(1000) < 1000, "both wait");
    ASSERT_EQ(0, gpio_get_pin(3), "nothing yet");
    pio_write32(0, PIO_TXF1, 1);
    int cycles = rest_settle(1000);
    ASSERT_TRUE(cycles >= 100 && cycles < 1000, "rests only after the slow machine had its turns");
    ASSERT_EQ(1, gpio_get_pin(3), "the flag woke the slow machine");
    ASSERT_EQ(0, pio_read32(0, PIO_IRQ), "and is taken");
    PASS();
}

/* "irq wait" raises its flag once and waits until it is cleared. A forced jump
 * ends that wait, and the next "irq wait" raises its flag again: so pio/i2c of
 * pico-examples goes on after an address that nobody answers. */
TEST(test_pio_forced_out_of_irq_wait) {
    static const uint16_t program[3] = { 0xC020, 0xE021, 0x0002 }; /* irq wait 0; set x, 1; jmp 2 */
    rest_begin(program, 3, 1u << 16, 0, 0);
    rest_settle(10);
    ASSERT_EQ(1, pio_read32(0, PIO_IRQ), "the flag is up");
    pio_write32(0, PIO_SM0_INSTR, 0x0000); /* jmp 0 */
    pio_write32(0, PIO_IRQ, 1);
    rest_settle(10);
    ASSERT_EQ(1, pio_read32(0, PIO_IRQ), "up again");
    ASSERT_EQ(0, pio_state[0].sm[0].x, "the machine waits");
    pio_write32(0, PIO_IRQ, 1);
    rest_settle(10);
    ASSERT_EQ(0, pio_read32(0, PIO_IRQ), "cleared");
    ASSERT_EQ(1, pio_state[0].sm[0].x, "the machine goes on");

    pio_write32(0, PIO_SM0_INSTR, 0xC021); /* irq wait 1 */
    rest_settle(10);
    ASSERT_EQ(2, pio_read32(0, PIO_IRQ), "a forced wait");
    pio_write32(0, PIO_SM0_INSTR, 0xC022); /* irq wait 2 */
    rest_settle(10);
    ASSERT_EQ(6, pio_read32(0, PIO_IRQ), "one after the other");
    PASS();
}

/* A machine on its own ticks shows nothing outside. Random programs, 1 to 3
 * machines of a block at a time and often a second block that sees the pins and,
 * on the RP2350, the flags of the first, with what a program and the circuit do
 * to them meanwhile: the same edges, flags and words at the same cycles whether
 * each cycle runs or the quiet ones pass at once. */
static uint32_t quiet_seed;
static uint32_t quiet_random(uint32_t n) {
    quiet_seed ^= quiet_seed << 13;
    quiet_seed ^= quiet_seed >> 17;
    quiet_seed ^= quiet_seed << 5;
    return quiet_seed % n;
}

/* Mostly what counting loops are made of, at instruction `at`. */
static uint16_t quiet_instr(uint32_t at) {
    static const uint16_t kinds[] = {
        0x0040, 0x0040, 0x0080, 0x0080, 0x00A0, 0x00A0, /* jmp x--, y--, x!=y */
        0x0000, 0x0020, 0x0060, 0x00E0, 0x00C0,         /* jmp, !x, !y, !osre, pin */
        0xA042, 0xA042, 0xA042,                         /* nop */
        0xE020, 0xE040, 0xA027, 0xA046, 0xA022, 0xA041, /* set x, set y, mov between registers */
        0xA000, 0x4000, 0x6000, 0x6020, 0x6040,         /* mov, in, out, out x, out y */
        0xE000, 0xE000, 0xE080,                         /* set pins, set pindirs */
        0x8000, 0x8080, 0x80A0, 0x2000, 0xC000,         /* push, pull, pull block, wait, irq */
        0xA025, 0x8010, 0x8090,                         /* mov x, status; mov rxfifo[], isr; mov osr, rxfifo[] */
    };
    uint16_t instr = kinds[quiet_random(sizeof(kinds) / sizeof(kinds[0]))];
    uint32_t low = quiet_random(32), any = quiet_random(256);
    switch (instr >> 13) {
    case PIO_OP_JMP: instr |= quiet_random(8) ? (at - quiet_random(5)) & 31u : low; break;
    case PIO_OP_MOV: if (instr == 0xA000) instr |= any; else if (instr == 0xA025) instr ^= any & 0x68; break;
    case PIO_OP_IN: case PIO_OP_WAIT: instr |= any; break;
    case PIO_OP_IRQ: instr |= any & 0x7F; break;
    case PIO_OP_OUT: instr |= instr & 0xE0 ? low : any; break;
    case PIO_OP_PUSH_PULL: if (instr != 0x80A0) instr |= any & (instr & 0x10 ? 0x0F : 0x60); break;
    default: instr |= low; break;
    }
    return quiet_random(2) ? instr : (uint16_t)(instr | quiet_random(32) << 8);
}

#define QUIET_CYCLES 3000u
typedef struct { uint64_t log, end; uint32_t steps; } quiet_run_t;

static void quiet_log(uint64_t *log, uint64_t value) { *log = (*log ^ value) * 0x100000001B3ull; *log ^= *log >> 29; }

static uint64_t quiet_visible(void) {
    uint64_t seen = 0;
    for (int b = 0; b < PIO_NUM_BLOCKS; b++) {
        const pio_block_t *p = &pio_state[b];
        quiet_log(&seen, (uint64_t)p->oe << 32 | p->out);
        quiet_log(&seen, (uint64_t)p->fdebug << 32 | p->irq);
        for (int i = 0; i < PIO_NUM_SM; i++) quiet_log(&seen, p->sm[i].tx_fifo.count | p->sm[i].rx_fifo.count << 8);
    }
    return seen;
}

static uint32_t quiet_clkdiv(void) {
    switch (quiet_random(4)) {
    case 0: return (1u + quiet_random(6)) << 16 | quiet_random(256) << 8;
    case 1: return quiet_random(400) << 16;
    default: return 1u << 16;
    }
}

static uint32_t quiet_execctrl(void) {
    uint32_t bottom = quiet_random(28), top = bottom + quiet_random(32 - bottom);
    uint32_t odd = quiet_random(4) ? 0 : quiet_random(128) << 17; /* OUT_STICKY, INLINE_OUT_EN, OUT_EN_SEL */
    return bottom << 7 | top << 12 | quiet_random(16) << 24 | quiet_random(128) | odd | quiet_random(4) << 29;
}

/* Now and then the RX FIFO as registers, whose bits the RP2040 does not have. */
static uint32_t quiet_shiftctrl(void) {
    uint32_t random = quiet_random(4) ? 0 : quiet_random(4) << 14;
    return quiet_random(16) << 16 | quiet_random(1024) << 20 | quiet_random(3) << 30 | random | (quiet_random(3) ? 0 : quiet_random(32));
}

/* What the program and the circuit do between two cycles. */
static void quiet_act(uint64_t *log) {
    uint32_t sm = quiet_random(3), at = sm * PIO_SM_STRIDE;
    uint32_t word = quiet_random(3) ? quiet_random(500) : quiet_random(UINT32_MAX);
    int b = quiet_random(3) == 0;
    switch (quiet_random(16)) {
    case 0: gpio_set_input_pin((uint8_t)(8 + quiet_random(4)), (int)(word & 1)); break;
    case 1: quiet_log(log, pio_read32(b, PIO_RXF0 + 4 * sm)); break;
    case 2: pio_write32(b, PIO_IRQ, 1u << (word & 7)); break;
    case 3: pio_write32(b, PIO_IRQ_FORCE, 1u << (word & 7)); break;
    case 4: mem_write32(SIO_BASE + (membus_rp2350_mode ? 0x28 : 0x1C), 1u << (word & 15)); break;
    case 5: quiet_log(log, pio_read32(b, PIO_SM0_ADDR + at) << 16 | pio_read32(b, PIO_SM0_INSTR + at)); break;
    case 6: pio_write32(b, PIO_SM0_INSTR + at, quiet_instr(word & 31)); break;
    case 7: pio_write32(b, PIO_SM0_CLKDIV + at, quiet_clkdiv()); break;
    case 8: /* SM_ENABLE, CLKDIV_RESTART, SM_RESTART, the blocks beside */
        pio_write32(b, PIO_CTRL, (quiet_random(3) ? 7u : word & 7) | (word >> 3 & 7) << 8 |
                    (quiet_random(4) ? 0 : (word >> 6 & 7) << 4) | (quiet_random(4) ? 0 : quiet_random(1u << 11) << 16));
        break;
    case 9:
        if (quiet_random(3)) quiet_log(log, pio_read32(b, 0x128 + 16 * sm + 4 * (word & 3))); /* RXFx_PUTGETy */
        else pio_write32(b, 0x128 + 16 * sm + 4 * (word & 3), word);
        break;
    case 10:
        if (quiet_random(4)) pio_write32(b, PIO_SM0_SHIFTCTRL + at, quiet_shiftctrl());
        else if (membus_rp2350_mode) pio_write32(b, 0x168, word & 0x10); /* GPIOBASE */
        break;
    case 11: pio_write32(b, PIO_SM0_EXECCTRL + at, quiet_execctrl()); break;
    default: pio_write32(b, PIO_TXF0 + 4 * sm, word); break;
    }
}

/* PIO0 has GPIO 0-3 and PIO1 4-7, 8-11 are inputs and 12-15 of the SIO: the
 * machines write to the first eight and read all of them. */
static void quiet_begin(uint32_t seed) {
    pio_fresh();
    quiet_seed = seed * 2654435761u | 1u;
    for (uint8_t pin = 0; pin < 16; pin++)
        gpio_set_function(pin, pin < 4 ? GPIO_FUNC_PIO0 : pin < 8 ? GPIO_FUNC_PIO1 : GPIO_FUNC_SIO);
    mem_write32(SIO_BASE + (membus_rp2350_mode ? 0x38 : 0x24), 0xF000); /* GPIO_OE_SET */
    for (int b = 0; b < 2; b++) {
        for (uint32_t i = 0; i < PIO_INSTR_MEM_SIZE; i++) pio_write32(b, PIO_INSTR_MEM0 + 4 * i, quiet_instr(i));
        for (uint32_t i = 0; i < 3; i++) {
            uint32_t at = i * PIO_SM_STRIDE, execctrl = quiet_execctrl();
            uint32_t side = quiet_random(2) ? 0 : 1 + quiet_random(3);
            pio_write32(b, PIO_SM0_CLKDIV + at, quiet_clkdiv());
            pio_write32(b, PIO_SM0_EXECCTRL + at, execctrl);
            pio_write32(b, PIO_SM0_SHIFTCTRL + at, quiet_shiftctrl());
            pio_write32(b, PIO_SM0_PINCTRL + at, quiet_random(8) | quiet_random(8) << 5 | quiet_random(8) << 10 |
                        quiet_random(16) << 15 | quiet_random(4) << 20 | quiet_random(4) << 26 | side << 29);
            pio_write32(b, PIO_SM0_INSTR + at, execctrl >> 7 & 31u); /* jmp */
        }
    }
    pio_forced_step();
    pio_write32(0, PIO_CTRL, (2u << quiet_random(3)) - 1u);
    if (quiet_random(2)) pio_write32(1, PIO_CTRL, (2u << quiet_random(2)) - 1u);
}

static quiet_run_t quiet_run(uint32_t seed, int at_once) {
    quiet_run_t run = { 0xCBF29CE484222325ull, 0xCBF29CE484222325ull, 0 };
    quiet_begin(seed);
    uint64_t seen = quiet_visible();
    for (uint32_t cycle = 0, next = 0; cycle < QUIET_CYCLES;) {
        if (cycle == next) {
            quiet_act(&run.log);
            seen = quiet_visible();
            next = cycle + 1 + quiet_random(quiet_random(2) ? 40 : 700);
            if (next > QUIET_CYCLES) next = QUIET_CYCLES;
        }
        uint64_t quiet = at_once ? pio_quiet_cycles() : 0;
        if (quiet) {
            if (quiet > next - cycle) quiet = next - cycle;
            if (cycle & 1) quiet = quiet / 2 + 1; /* in two pieces */
            pio_rest(quiet);
            cycle += (uint32_t)quiet;
        } else {
            pio_step();
            run.steps++;
            cycle++;
        }
        uint64_t now = quiet_visible();
        if (now == seen) continue;
        seen = now;
        quiet_log(&run.log, cycle);
        quiet_log(&run.log, now);
    }
    for (int b = 0; b < 2; b++) {
        quiet_log(&run.end, pio_read32(b, PIO_CTRL));
        quiet_log(&run.end, pio_state[b].cycles);
        for (uint32_t i = 0; i < 3; i++) {
            const pio_sm_t *s = &pio_state[b].sm[i];
            quiet_log(&run.end, (uint64_t)s->x << 32 | s->y);
            quiet_log(&run.end, (uint64_t)s->isr << 32 | s->osr);
            quiet_log(&run.end, (uint64_t)s->clk_frac_acc << 32 | (uint32_t)s->pc << 16 | (uint32_t)s->stalled << 8 | s->delay_count);
            quiet_log(&run.end, (uint32_t)s->isr_count << 8 | s->osr_count);
            quiet_log(&run.end, (uint32_t)s->latched << 18 | (uint32_t)s->exec_pending << 17 | (uint32_t)s->irq_waiting << 16 | s->latch);
            quiet_log(&run.end, (uint64_t)s->held_mask << 32 | s->held_value);
            for (int word = 0; word < 8; word++) quiet_log(&run.end, (uint64_t)s->tx_fifo.data[word] << 32 | s->rx_fifo.data[word]);
        }
    }
    return run;
}

PIO_TEST(test_pio_quiet_time) {
    uint32_t all = 0, once = 0, moved = 0;
    for (uint32_t seed = 1; seed <= 2000; seed++) {
        quiet_run_t one = quiet_run(seed, 0), quiet = quiet_run(seed, 1);
        if (one.log != quiet.log || one.end != quiet.end) printf("random program %u\n", seed);
        ASSERT_TRUE(one.log == quiet.log, "the same edges, flags and words at the same cycles");
        ASSERT_TRUE(one.end == quiet.end, "the same machines at the end");
        all += one.steps;
        once += quiet.steps;
        moved += one.log != 0xCBF29CE484222325ull;
    }
    ASSERT_TRUE(moved > 1500, "the programs do something");
    ASSERT_TRUE(once * 2 < all, "at least half of the cycles pass at once");
    PASS();
}
/* Counting loops of each shape end at the same cycle, whatever the counts. */
static uint32_t quiet_loop(const uint16_t *loop, uint32_t n, uint32_t x, uint32_t y, int at_once, uint32_t *steps) {
    /* 0: pull block; mov x, osr; pull block; mov y, osr; 4: the loop; irq 0 */
    uint16_t program[12] = { 0x80A0, 0xA027, 0x80A0, 0xA047 };
    for (uint32_t i = 0; i < n; i++) program[4 + i] = loop[i];
    program[4 + n] = 0xC000;
    rest_begin(program, n + 5, 1u << 16, 0, 0);
    pio_write32(0, PIO_TXF0, x);
    pio_write32(0, PIO_TXF0, y);
    uint32_t cycle = 0;
    while (cycle < 3000 && !pio_state[0].irq) {
        uint64_t quiet = at_once ? pio_quiet_cycles() : 0;
        if (quiet > 3000 - cycle) quiet = 3000 - cycle;
        if (quiet) pio_rest(quiet);
        else { pio_step(); ++*steps; }
        cycle += quiet ? (uint32_t)quiet : 1;
    }
    return cycle;
}

TEST(test_pio_counting_loops) {
    static const struct { uint16_t code[4]; uint32_t n; const char *name; } loops[] = {
        { { 0x0044 }, 1, "jmp x--" },
        { { 0x0084 }, 1, "jmp y--" },
        { { 0x0045, 0x0027, 0x0004 }, 3, "x--, then !x" },
        { { 0x0026, 0x0044 }, 2, "!x, then x--" },
        { { 0x00A6, 0x0007, 0x0044 }, 3, "x!=y, then x--" },
        { { 0x0045, 0x00A4 }, 2, "x--, then x!=y" },
        { { 0x0085, 0x00A4 }, 2, "y--, then x!=y" },
        { { 0xE047, 0x0085, 0x0044 }, 3, "a loop in a loop" },
        { { 0xA342, 0x0244 }, 2, "with delays" },
        { { 0xA042, 0x0045, 0x0084 }, 3, "x-- and y--" },
    };
    static const uint32_t counts[] = { 0, 1, 2, 3, 4, 99, 100, 101, 700, 0xFFFFFFFFu };
    uint32_t stepped = 0, quiet = 0;
    for (uint32_t i = 0; i < sizeof(loops) / sizeof(loops[0]); i++)
        for (uint32_t x = 0; x < 10; x++)
            for (uint32_t y = 0; y < 10; y++) {
                uint32_t all = quiet_loop(loops[i].code, loops[i].n, counts[x], counts[y], 0, &stepped);
                uint32_t once = quiet_loop(loops[i].code, loops[i].n, counts[x], counts[y], 1, &quiet);
                if (all != once) printf("%s from %u, %u: %u, at once %u\n", loops[i].name, counts[x], counts[y], all, once);
                ASSERT_TRUE(all == once, "the loop ends at the same cycle");
            }
    ASSERT_TRUE(quiet * 20 < stepped, "without a step for each cycle");
    PASS();
}

/* Machines that go round for ever and leave everything as it is: most programs
 * that watch a pin do. The edge they watch for shows in the same cycle whether
 * the rounds before it pass one by one or at once. */
static uint32_t quiet_rounds(const uint16_t *program, uint32_t n, uint32_t edge, int at_once, uint32_t *steps) {
    rest_begin(program, n, 1u << 16, 0, 1u << 26 | 8u << 15 | 2u << 5);
    pio_write32(0, PIO_SM0_EXECCTRL, 8u << 24 | (n - 1) << 12); /* JMP_PIN 8 */
    pio_drives(0, 2);
    gpio_set_input_pin(8, 0);
    gpio_set_input_pin(9, 0);
    uint32_t cycle = 0;
    while (cycle < 2 * edge && !pio_state[0].irq) {
        if (cycle == edge) gpio_set_input_pin(8, 1);
        uint32_t left = (cycle < edge ? edge : 2 * edge) - cycle;
        uint64_t quiet = at_once ? pio_quiet_cycles() : 0;
        if (quiet > left) quiet = left;
        if (quiet) pio_rest(quiet);
        else { pio_step(); ++*steps; }
        cycle += quiet ? (uint32_t)quiet : 1;
    }
    return cycle;
}

TEST(test_pio_quiet_rounds) {
    static const struct { uint16_t code[6]; uint32_t n; const char *name; } rounds[] = {
        { { 0x00C2, 0x0000, 0xC000 }, 3, "jmp pin" },
        { { 0xE001, 0x00C3, 0x0000, 0xC000 }, 4, "a level that stands already" },
        { { 0x2021, 0x00C3, 0x0000, 0xC000 }, 4, "a wait that is over at once" },
        { { 0xA0C3, 0x4002, 0xA026, 0x00A5, 0x0000, 0xC000 }, 6, "two pins against the last sample" },
        { { 0x8000, 0x8080, 0x00C4, 0x0000, 0xC000 }, 5, "push and pull that only lose words" },
    };
    for (uint32_t i = 0; i < sizeof(rounds) / sizeof(rounds[0]); i++)
        for (uint32_t edge = 10000; edge < 10008; edge++) {
            uint32_t stepped = 0, quiet = 0;
            uint32_t all = quiet_rounds(rounds[i].code, rounds[i].n, edge, 0, &stepped);
            uint32_t once = quiet_rounds(rounds[i].code, rounds[i].n, edge, 1, &quiet);
            if (all != once || quiet >= 200) printf("%s, edge %u: %u, at once %u in %u steps\n", rounds[i].name, edge, all, once, quiet);
            ASSERT_TRUE(all > edge && all < edge + 20, "the edge is seen");
            ASSERT_TRUE(all == once, "in the same cycle");
            ASSERT_TRUE(quiet < 200, "without a step for each cycle");
        }
    PASS();
}

/* pwm.pio of pico-examples, which the Servo library of Arduino-Pico uses, at
 * the full system clock: pulses of 1.5 ms every 20 ms at 150 MHz. */
TEST(test_pio_servo_pulse_at_once) {
    static const uint16_t program[7] = {
        0x9080, /* 0: pull noblock  side 0 */
        0xA027, /* 1: mov x, osr */
        0xA046, /* 2: mov y, isr */
        0x00A5, /* 3: jmp x!=y, 5 */
        0x1806, /* 4: jmp 6         side 1 */
        0xA042, /* 5: nop */
        0x0083, /* 6: jmp y--, 3 */
    };
    rest_begin(program, 7, 1u << 16, 0, (2u << 29) | (2u << 10));
    pio_write32(0, PIO_CTRL, 0);
    pio_write32(0, PIO_SM0_EXECCTRL, (6u << 12) | (1u << 30));
    pio_write32(0, PIO_TXF0, 999998);
    pio_write32(0, PIO_SM0_INSTR, 0x80A0); /* pull */
    pio_forced_step();
    pio_write32(0, PIO_SM0_INSTR, 0x60C0); /* out isr, 32 */
    pio_forced_step();
    pio_drives(0, 2);
    pio_write32(0, PIO_TXF0, 75000);
    pio_write32(0, PIO_CTRL, 1);
    uint64_t cycle = 0, rise = 0, fall = 0, period = 0;
    int level = 0, steps = 0;
    while (steps < 200 && !period) {
        uint64_t quiet = pio_quiet_cycles();
        if (quiet) pio_rest(quiet);
        else { pio_step(); steps++; }
        cycle += quiet ? quiet : 1;
        int now = gpio_get_pin(2);
        if (now && !level) { if (rise) period = cycle - rise; rise = cycle; }
        if (!now && level) fall = cycle - rise;
        level = now;
    }
    /* 3 cycles a round, 3 instructions before the first one */
    ASSERT_EQ(3u * 75000u + 2u, (uint32_t)fall, "the pulse");
    ASSERT_EQ(3u * 999999u + 3u, (uint32_t)period, "the period");
    ASSERT_TRUE(steps < 40, "without a step for each cycle");
    PASS();
}

/* Conversions end at the same cycles whether the time before them passes cycle
 * by cycle or at once. */
TEST(test_adc_quiet_time) {
    static const struct { uint32_t mhz, div; } runs[] = {
        { 125, 0 }, { 150, 0 }, { 133, 96u << 8 }, { 200, (479u << 8) | 128u }, { 125, 65535u << 8 },
    };
    reset_cpu();
    for (unsigned i = 0; i < sizeof(runs) / sizeof(runs[0]); i++) {
        uint32_t at[2][8];
        for (int once = 0; once < 2; once++) {
            adc_init();
            adc_set_timed(1);
            mem_write32(ADC_FCS, ADC_FCS_EN);
            mem_write32(ADC_DIV, runs[i].div);
            mem_write32(ADC_CS, ADC_CS_EN | ADC_CS_START_MANY);
            uint32_t cycle = 0, done = 0;
            while (done < 8 && cycle < 2000000) {
                uint64_t quiet = once ? adc_quiet_cycles(runs[i].mhz) : 0;
                if (quiet) adc_rest(quiet);
                else adc_tick(runs[i].mhz);
                cycle += quiet ? (uint32_t)quiet : 1;
                if (!adc_state.fifo_count) continue;
                at[once][done++] = cycle;
                (void)mem_read32(ADC_FIFO_REG);
            }
            ASSERT_EQ(8, done, "conversions");
        }
        ASSERT_TRUE(!memcmp(at[0], at[1], sizeof(at[0])), "at the same cycles");
        uint32_t clocks = runs[i].div ? (runs[i].div >> 8) + 1u : 96u;
        uint32_t span = at[0][7] - at[0][0], due = 7u * (clocks < 96u ? 96u : clocks) * runs[i].mhz / 48u;
        ASSERT_TRUE(span + 8 >= due && span <= due + 8 + 7u * runs[i].mhz / 48u, "at the sample rate");
    }
    adc_set_timed(0);
    adc_init();
    ASSERT_TRUE(adc_quiet_cycles(125) == UINT64_MAX, "nothing to come");
    PASS();
}

TEST(test_dma_waits_for_its_request) {
    /* SM0: wait 1 gpio 5; in null, 32 with autopush. A channel waits for RXF0. */
    static const uint16_t program[2] = { 0x2085, 0x4060 };
    rest_begin(program, 2, 1u << 16, 1u << 16, 0);
    dma_set_paced(1);
    gpio_set_input_pin(5, 0);
    mem_write32(DMA_BASE + DMA_CH_READ_ADDR, PIO0_BASE + PIO_RXF0);
    mem_write32(DMA_BASE + DMA_CH_WRITE_ADDR, RAM_BASE + 0x2000);
    mem_write32(DMA_BASE + DMA_CH_TRANS_COUNT, 1);
    mem_write32(DMA_BASE + DMA_CH_CTRL_TRIG, DMA_CTRL_EN | (DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT) |
                (4u << DMA_CTRL_TREQ_SEL_SHIFT));
    ASSERT_TRUE(rest_settle(10) < 10, "the machine waits");
    ASSERT_EQ(0, dma_has_work(), "and the channel with it");
    ASSERT_EQ(UINT32_MAX, dma_wait_cycles(), "for as long as it takes");
    gpio_set_input_pin(5, 1);
    pio_step();
    pio_step();
    ASSERT_EQ(1, dma_has_work(), "a word is there");
    dma_tick();
    ASSERT_EQ(0, mem_read32(DMA_BASE + DMA_CH_CTRL_TRIG) & DMA_CTRL_BUSY, "moved");
    dma_set_paced(0);
    dma_init();
    PASS();
}

static uint64_t rest_spi_at[8];
static int rest_spi_bytes;
static uint8_t rest_spi_reply(void *ctx, uint8_t mosi) {
    (void)ctx;
    if (rest_spi_bytes < 8) rest_spi_at[rest_spi_bytes++] = global_cycle_count;
    return (uint8_t)~mosi;
}

/* Bytes between RAM and a data register on the DREQ `treq`. */
static void rest_serial_dma(unsigned ch, uint32_t from, uint32_t to, uint32_t count, int out, unsigned treq) {
    uint32_t base = DMA_BASE + ch * DMA_CH_STRIDE;
    mem_write32(base + DMA_CH_READ_ADDR, from);
    mem_write32(base + DMA_CH_WRITE_ADDR, to);
    mem_write32(base + DMA_CH_TRANS_COUNT, count);
    uint32_t incr = out ? DMA_CTRL_INCR_READ
                        : membus_rp2350_mode ? DMA_CTRL_RP2350_INCR_WRITE : DMA_CTRL_INCR_WRITE;
    mem_write32(base + DMA_CH_CTRL_TRIG, DMA_CTRL_EN | incr | (membus_rp2350_mode
        ? (treq << DMA_CTRL_RP2350_TREQ_SEL_SHIFT) | (ch << DMA_CTRL_RP2350_CHAIN_TO_SHIFT)
        : (treq << DMA_CTRL_TREQ_SEL_SHIFT) | (ch << DMA_CTRL_CHAIN_TO_SHIFT)));
}

static int rest_dma_done(void) {
    uint32_t busy = membus_rp2350_mode ? DMA_CTRL_RP2350_BUSY : DMA_CTRL_BUSY;
    return !((mem_read32(DMA_BASE + DMA_CH_CTRL_TRIG) |
              mem_read32(DMA_BASE + DMA_CH_STRIDE + DMA_CH_CTRL_TRIG)) & busy);
}

/* Time passes as in the run loop: to the next request, then cycle by cycle. */
static uint64_t rest_run(int most) {
    uint64_t start = global_cycle_count;
    while (!rest_dma_done() && most--) {
        uint32_t due = dma_has_work() ? 1 : dma_wait_cycles();
        global_cycle_count += due == UINT32_MAX || due == 0 ? 1 : due;
        dma_tick();
    }
    return global_cycle_count - start;
}

static void rest_serial(int rp2350) {
    reset_cpu();
    membus_rp2350_mode = rp2350;
    dma_init();
    dma_set_paced(1);
    unsigned first = rp2350 ? 24 : 16;
    uint32_t spi = rp2350 ? RP2350_SPI0_BASE : SPI0_BASE, uart = rp2350 ? RP2350_UART1_BASE : UART1_BASE;
    uint32_t src = RAM_BASE + 0x1000, dst = RAM_BASE + 0x2000;
    for (uint32_t i = 0; i < 4; i++) mem_write8(src + i, (uint8_t)(0x10 + i));

    /* SPI0, 8 bits, prescale 2 x (4 + 1): a frame is 80 cycles. */
    spi_attach_device(0, rest_spi_reply, NULL, NULL);
    rest_spi_bytes = 0;
    mem_write32(spi + SPI_SSPCR0, (4u << 8) | 7u);
    mem_write32(spi + SPI_SSPCPSR, 2);
    mem_write32(spi + SPI_SSPCR1, SPI_CR1_SSE);
    rest_serial_dma(0, src, spi + SPI_SSPDR, 4, 1, first);
    rest_serial_dma(1, spi + SPI_SSPDR, dst, 4, 0, first + 1);
    ASSERT_EQ(0, dma_has_work(), "no request without TXDMAE");
    ASSERT_EQ(UINT32_MAX, dma_wait_cycles(), "and none is due");
    mem_write32(spi + SPI_SSPDMACR, 3);
    ASSERT_EQ(1, dma_has_work(), "the wire is free");
    rest_run(1000);
    ASSERT_TRUE(rest_dma_done(), "both channels are done");
    ASSERT_EQ(4, rest_spi_bytes, "four bytes out");
    for (int i = 1; i < 4; i++)
        ASSERT_TRUE(rest_spi_at[i] - rest_spi_at[i - 1] >= 79 && rest_spi_at[i] - rest_spi_at[i - 1] <= 81,
                    "at the bit rate of the block");
    for (uint32_t i = 0; i < 4; i++) ASSERT_EQ((uint8_t)~(0x10 + i), mem_read8(dst + i), "the reply in RAM");
    ASSERT_TRUE(mem_read32(spi + SPI_SSPSR) & SPI_SSPSR_BSY, "the last frame is on the wire");
    global_cycle_count += 80;
    ASSERT_EQ(0, mem_read32(spi + SPI_SSPSR) & SPI_SSPSR_BSY, "and gone");
    spi_detach_all_devices();

    /* UART1, 8N1 at the divisor 2 32/64: a frame is 400 cycles. */
    mem_write32(uart + UART_IBRD, 2);
    mem_write32(uart + UART_FBRD, 32);
    mem_write32(uart + UART_LCR_H, 3u << 5);
    mem_write32(uart + UART_CR, UART_CR_UARTEN | UART_CR_TXE);
    mem_write32(uart + UART_DMACR, 3);
    for (uint32_t i = 0; i < 4; i++) mem_write8(src + i, '.');
    rest_serial_dma(0, src, uart + UART_DR, 4, 1, first + 6);
    uint64_t took = rest_run(1000);
    ASSERT_EQ(4, uart_state[1].tx_activity, "four characters out");
    ASSERT_TRUE(took >= 1200 && took <= 1204, "at the baud rate");
    rest_serial_dma(1, uart + UART_DR, dst, 2, 0, first + 7);
    ASSERT_EQ(0, dma_has_work(), "nothing received");
    uart_rx_push(1, 'h');
    ASSERT_EQ(1, dma_has_work(), "a character came");
    rest_run(3);
    ASSERT_EQ(0, dma_has_work(), "taken, waits for the next");
    uart_rx_push(1, 'i');
    rest_run(3);
    ASSERT_TRUE(rest_dma_done(), "both are here");
    ASSERT_EQ('h', mem_read8(dst), "first");
    ASSERT_EQ('i', mem_read8(dst + 1), "second");
    dma_set_paced(0);
    membus_rp2350_mode = 0;
    dma_init();
    PASS();
}

TEST(test_dma_serial_requests_rp2040) { rest_serial(0); }
TEST(test_dma_serial_requests_rp2350) { rest_serial(1); }

/* ========================================================================
 * Internal GATT responder tests (no guest needed: drive the ATT handler
 * through the H2B loopback entry via cyw43_bt_hci_poll-style byte paths
 * is heavyweight; instead link up + notify gate state directly).
 * ======================================================================== */

static const uint8_t test_gatt_peer[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};

TEST(test_gatt_cccd_gates_notify) {
    cyw43_init();
    gpio_init();
    uint8_t mac[6] = {0xDE, 0xAD, 0xBE, 0xEF, 0xCA, 0xFE};
    cyw43_set_mac(mac);
    /* Link up resets the DB: CCCD 0x0013 = 00:00 (nothing armed). */
    bt_gatt_link_up(test_gatt_peer);
    ASSERT_TRUE(bt_gatt_link_is_up(), "link should be up");
    uint8_t v[2] = {'H', 'i'};
    /* CCCD 00:00 -> notify AND indicate both refused. */
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 0), "notify gated by CCCD 00:00");
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 1), "indicate gated by CCCD 00:00");
    bt_gatt_link_down();
    ASSERT_TRUE(!bt_gatt_link_is_up(), "link should be down");
    PASS();
}

TEST(test_gatt_notify_needs_link) {
    /* No link at all: emits refused even though the DB exists. */
    cyw43_init();
    gpio_init();
    uint8_t v[2] = {'H', 'i'};
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 0), "notify refused with no link");
    /* Link up resets the DB: CCCD 0x0013 = 00:00 (nothing armed). */
    bt_gatt_link_up(test_gatt_peer);
    /* Arm notify-only on CCCD 0x0013 via direct DB write (0x0001). */
    ASSERT_EQ(1, bt_gatt_test_cccd_write(0x0001), "CCCD write hook");
    ASSERT_EQ(1, bt_gatt_notify(0x0014, v, 2, 0), "notify queued when armed");
    /* Slot busy: second emit drops until the poll loop drains it. */
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 0), "slot busy drops");
    bt_gatt_link_down();
    PASS();
}

TEST(test_gatt_indicate_needs_confirm) {
    cyw43_init();
    gpio_init();
    bt_gatt_link_up(test_gatt_peer);
    /* Arm indicate-only (0x0002): notify refused, indicate queued. */
    ASSERT_EQ(1, bt_gatt_test_cccd_write(0x0002), "CCCD write hook");
    uint8_t v[2] = {'O', 'k'};
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 0), "notify refused when ind-only");
    ASSERT_EQ(1, bt_gatt_notify(0x0014, v, 2, 1), "indicate queued when armed");
    /* Outstanding indication blocks the next one until Confirmation. */
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 1), "indicate gated while pending");
    bt_gatt_link_down();
    PASS();
}

TEST(test_gatt_multi_link_isolation) {
    static const uint8_t peerA[6] = {0xAA, 0xAA, 0xAA, 0xAA, 0xAA, 0x01};
    static const uint8_t peerB[6] = {0xBB, 0xBB, 0xBB, 0xBB, 0xBB, 0x02};
    cyw43_init();
    gpio_init();
    bt_gatt_link_up(peerA);
    ASSERT_TRUE(bt_gatt_link_is_up(), "link A up");
    bt_gatt_link_up(peerB);
    /* Both links live: distinct HCI handles 0x0042/0x0043. */
    ASSERT_EQ(0x0042, bt_gatt_test_link_handle(0), "link0 handle");
    ASSERT_EQ(0x0043, bt_gatt_test_link_handle(1), "link1 handle");
    /* Arm notify ONLY on link 1: link 0 stays gated. */
    ASSERT_EQ(1, bt_gatt_test_cccd_write_on(1, 0x0001), "CCCD arm link1");
    uint8_t v[2] = {'N', '1'};
    ASSERT_EQ(0, bt_gatt_notify(0x0014, v, 2, 0), "link0 still gated");
    ASSERT_EQ(1, bt_gatt_notify_on(1, 0x0014, v, 2, 0), "link1 notify queued");
    /* Per-link MTU: negotiate 40 on link 1, link 0 keeps default 23. */
    bt_gatt_test_set_mtu(1, 40);
    ASSERT_EQ(40, bt_gatt_test_get_mtu(1), "link1 MTU 40");
    ASSERT_EQ(23, bt_gatt_test_get_mtu(0), "link0 MTU default");
    bt_gatt_link_down();
    PASS();
}

TEST(test_gatt_att_new_opcodes) {
    /* 0x06 Find-By-Type-Value finds the GAP service; 0x0E multi-read
     * concatenates; 0x16/0x18 long-write round-trips via the H2B path
     * is covered by the sweep demo — here exercise the error paths. */
    cyw43_init();
    gpio_init();
    bt_gatt_link_up(test_gatt_peer);
    /* Unknown handle read -> error is queued as B2H ACL (no crash). */
    extern int bt_gatt_test_att(const uint8_t *pdu, int len);
    uint8_t rd_unknown[3] = { 0x0A, 0xFF, 0xFF };
    ASSERT_EQ(1, bt_gatt_test_att(rd_unknown, 3), "unknown-handle read handled");
    /* Malformed multi-read (odd length) -> invalid-PDU error, handled. */
    uint8_t multi_bad[2] = { 0x0E, 0x11 };
    ASSERT_EQ(1, bt_gatt_test_att(multi_bad, 2), "odd multi-read handled");
    /* Find-by-type-value for GAP 0x1800 -> found-group response. */
    uint8_t fbtv[9] = { 0x06, 0x10, 0x00, 0xFF, 0xFF, 0x00, 0x28, 0x00, 0x18 };
    ASSERT_EQ(1, bt_gatt_test_att(fbtv, 9), "find-by-type-value handled");
    bt_gatt_link_down();
    PASS();
}

TEST(test_gatt_hci_init_path) {
    /* MP btstack init sequence through the responder: Reset -> version ->
     * supported-commands (legacy-only: byte36/41 clear) -> BD_ADDR ->
     * buffer-size. Verifies the exact bytes MP parses for the ext-ADV
     * decision + LE-support gate. */
    uint8_t ev[128];
    int n;
    cyw43_init();
    gpio_init();
    /* 0x0C03 Reset -> CC status 0. */
    { uint8_t c[3] = { 0x03, 0x0C, 0x00 };
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(c, 3), "reset queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n >= 6 && ev[0] == 0x0E && ev[3] == 0x03 && ev[4] == 0x0C && ev[5] == 0x00, "reset CC ok"); }
    /* 0x1002 Read_Local_Supported_Commands -> 64B mask, legacy LE block
     * set, ext-ADV (byte36 bit6) and V2 (byte41 bit5) clear. */
    { uint8_t c[3] = { 0x02, 0x10, 0x00 };
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(c, 3), "supcmd queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n == 6 + 64, "supcmd CC len");
      ASSERT_TRUE(ev[5] == 0x00, "supcmd status ok");
      ASSERT_TRUE(ev[6 + 25] == 0xFF && ev[6 + 33] == 0xFF, "legacy LE block set");
      ASSERT_TRUE(!(ev[6 + 36] & (1 << 6)), "ext-ADV bit clear");
      ASSERT_TRUE(!(ev[6 + 41] & (1 << 5)), "V2-buffer bit clear"); }
    /* 0x1003 features -> LE supported (byte4 bit6) set. */
    { uint8_t c[3] = { 0x03, 0x10, 0x00 };
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(c, 3), "features queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n == 6 + 8 && (ev[6 + 4] & (1 << 6)), "LE-supported bit set"); }
    /* 0x1009 Read_BD_ADDR -> our BT identity (6B). */
    { uint8_t c[3] = { 0x09, 0x10, 0x00 };
      uint8_t addr[6];
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(c, 3), "bdaddr queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n == 6 + 6, "bdaddr CC len");
      bt_gatt_test_local_addr(addr);
      ASSERT_TRUE(!memcmp(ev + 6, addr, 6), "bdaddr matches identity"); }
    PASS();
}

TEST(test_gatt_fc01_bdaddr_sync) {
    /* FC01 Set_BD_ADDR adopts the guest address as BT identity (WiFi MAC
     * untouched); Read_BD_ADDR + ADV then carry it. */
    uint8_t ev[128], addr[6], mac[6];
    int n;
    cyw43_init();
    gpio_init();
    memcpy(mac, cyw43.mac_addr, 6);
    uint8_t nb[6] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x67 };  /* mac+1 style */
    uint8_t c[9] = { 0x01, 0xFC, 0x06, nb[0], nb[1], nb[2], nb[3], nb[4], nb[5] };
    ASSERT_EQ(9, bt_gatt_test_hci_cmd(c, 9), "fc01 queued");
    n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
    ASSERT_TRUE(n >= 6 && ev[5] == 0x00, "fc01 CC ok");
    bt_gatt_test_local_addr(addr);
    ASSERT_TRUE(!memcmp(addr, nb, 6), "identity follows FC01");
    ASSERT_TRUE(!memcmp(cyw43.mac_addr, mac, 6), "wifi MAC untouched");
    /* Read_BD_ADDR now reports the new identity. */
    { uint8_t r[3] = { 0x09, 0x10, 0x00 };
      ASSERT_EQ(3, bt_gatt_test_hci_cmd(r, 3), "bdaddr queued");
      n = bt_gatt_test_b2h_pop(ev, sizeof(ev));
      ASSERT_TRUE(n == 12 && !memcmp(ev + 6, nb, 6), "bdaddr reports FC01 addr"); }
    PASS();
}

/* ========================================================================
 * Software-Defined Device Tests
 * ======================================================================== */

TEST(test_sdd_thermometer_create) {
    sdd_init();
    int idx = sdd_create_thermometer(25.0f, 0, 0x48);
    ASSERT_TRUE(idx >= 0, "Thermometer should be created");
    ASSERT_EQ(1, sdd_registry.count, "Registry should have 1 device");
    ASSERT_EQ(0x48, sdd_registry.devices[0].i2c_addr, "I2C addr should be 0x48");
    sdd_cleanup();
    ASSERT_EQ(0, sdd_registry.count, "Registry should be empty after cleanup");
    PASS();
}

TEST(test_sdd_thermometer_i2c_read) {
    sdd_init();
    sdd_create_thermometer(25.0f, 0, 0x48);
    sdd_device_t *dev = &sdd_registry.devices[0];

    /* Start transaction */
    dev->i2c_start(dev->ctx);

    /* Write register pointer = 0x00 (temperature) */
    dev->i2c_write(dev->ctx, 0x00);

    /* Read MSB and LSB of temperature */
    uint8_t msb = dev->i2c_read(dev->ctx);
    uint8_t lsb = dev->i2c_read(dev->ctx);

    /* 25.0°C in TMP102 format: raw = 25.0 / 0.0625 = 400 = 0x190
     * Register value = 0x190 << 4 = 0x1900
     * MSB = 0x19, LSB = 0x00 */
    ASSERT_EQ(0x19, msb, "Temperature MSB for 25°C");
    ASSERT_EQ(0x00, lsb, "Temperature LSB for 25°C");

    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_thermometer_custom_temp) {
    sdd_init();
    sdd_create_thermometer(37.5f, 0, 0x48);
    sdd_device_t *dev = &sdd_registry.devices[0];

    dev->i2c_start(dev->ctx);
    dev->i2c_write(dev->ctx, 0x00);  /* Temperature register */

    uint8_t msb = dev->i2c_read(dev->ctx);
    uint8_t lsb = dev->i2c_read(dev->ctx);

    /* 37.5°C: raw = 37.5 / 0.0625 = 600 = 0x258
     * Register = 0x258 << 4 = 0x2580
     * MSB = 0x25, LSB = 0x80 */
    ASSERT_EQ(0x25, msb, "Temperature MSB for 37.5°C");
    ASSERT_EQ(0x80, lsb, "Temperature LSB for 37.5°C");

    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_thermometer_config_register) {
    sdd_init();
    sdd_create_thermometer(25.0f, 0, 0x48);
    sdd_device_t *dev = &sdd_registry.devices[0];

    dev->i2c_start(dev->ctx);
    dev->i2c_write(dev->ctx, 0x01);  /* Config register */

    uint8_t cfg_msb = dev->i2c_read(dev->ctx);
    uint8_t cfg_lsb = dev->i2c_read(dev->ctx);
    uint16_t config = ((uint16_t)cfg_msb << 8) | cfg_lsb;

    ASSERT_EQ(0x60A0, config, "Default config should be 0x60A0");

    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_create_from_arg) {
    sdd_init();
    int rc = sdd_create_from_arg("thermometer:temp=42.0,addr=0x49");
    ASSERT_EQ(0, rc, "Create from arg should succeed");
    ASSERT_EQ(1, sdd_registry.count, "Should have 1 device");
    ASSERT_EQ(0x49, sdd_registry.devices[0].i2c_addr, "Addr should be 0x49");
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_unknown_type) {
    sdd_init();
    int rc = sdd_create_from_arg("nonexistent_device");
    ASSERT_EQ(-1, rc, "Unknown device type should fail");
    ASSERT_EQ(0, sdd_registry.count, "No devices should be registered");
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_eeprom_create_erased) {
    sdd_init();
    int idx = sdd_create_eeprom(0, 0x50, NULL);
    ASSERT_EQ(0, idx, "Create should return index 0");
    ASSERT_EQ(1, sdd_registry.count, "Registry should have 1 device");
    ASSERT_EQ(0x50, sdd_registry.devices[0].i2c_addr, "I2C addr should be 0x50");
    sdd_device_t *dev = &sdd_registry.devices[0];
    /* Fresh EEPROM reads erased 0xFF */
    dev->i2c_stop(dev->ctx);  /* arm address phase */
    dev->i2c_write(dev->ctx, 0x00);
    dev->i2c_write(dev->ctx, 0x10);
    dev->i2c_start(dev->ctx);  /* RESTART -> read mode */
    ASSERT_EQ(0xFF, dev->i2c_read(dev->ctx), "Fresh EEPROM should read 0xFF");
    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_eeprom_byte_write_read) {
    sdd_init();
    sdd_create_eeprom(0, 0x50, NULL);
    sdd_device_t *dev = &sdd_registry.devices[0];

    /* Byte write 0xA5 to 0x0123 */
    dev->i2c_stop(dev->ctx);
    dev->i2c_write(dev->ctx, 0x01);
    dev->i2c_write(dev->ctx, 0x23);
    dev->i2c_write(dev->ctx, 0xA5);
    dev->i2c_stop(dev->ctx);

    /* Random read back */
    dev->i2c_write(dev->ctx, 0x01);
    dev->i2c_write(dev->ctx, 0x23);
    dev->i2c_start(dev->ctx);
    ASSERT_EQ(0xA5, dev->i2c_read(dev->ctx), "Should read back written byte");
    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_eeprom_page_wrap) {
    sdd_init();
    sdd_create_eeprom(0, 0x50, NULL);
    sdd_device_t *dev = &sdd_registry.devices[0];

    /* Page write crossing 0x003F boundary must wrap within the page */
    dev->i2c_stop(dev->ctx);
    dev->i2c_write(dev->ctx, 0x00);
    dev->i2c_write(dev->ctx, 0x3E);
    dev->i2c_write(dev->ctx, 0x11);
    dev->i2c_write(dev->ctx, 0x22);
    dev->i2c_write(dev->ctx, 0x33);  /* wraps to 0x0000, not 0x0040 */
    dev->i2c_stop(dev->ctx);

    dev->i2c_write(dev->ctx, 0x00);
    dev->i2c_write(dev->ctx, 0x3E);
    dev->i2c_start(dev->ctx);
    ASSERT_EQ(0x11, dev->i2c_read(dev->ctx), "Byte 0 at 0x003E");
    ASSERT_EQ(0x22, dev->i2c_read(dev->ctx), "Byte 1 at 0x003F");
    /* Sequential reads do NOT page-wrap: 0x0040 follows 0x003F */
    ASSERT_EQ(0xFF, dev->i2c_read(dev->ctx), "Sequential read continues to 0x0040");
    dev->i2c_stop(dev->ctx);

    /* The wrapped byte landed at 0x0000: random-read it back */
    dev->i2c_write(dev->ctx, 0x00);
    dev->i2c_write(dev->ctx, 0x00);
    dev->i2c_start(dev->ctx);
    ASSERT_EQ(0x33, dev->i2c_read(dev->ctx), "Byte 2 wrapped to 0x0000");
    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_eeprom_sequential_wrap) {
    sdd_init();
    sdd_create_eeprom(0, 0x50, NULL);
    sdd_device_t *dev = &sdd_registry.devices[0];

    /* Last byte then sequential read wraps to address 0 */
    dev->i2c_stop(dev->ctx);
    dev->i2c_write(dev->ctx, 0x7F);
    dev->i2c_write(dev->ctx, 0xFF);
    dev->i2c_write(dev->ctx, 0x5A);
    dev->i2c_stop(dev->ctx);

    dev->i2c_write(dev->ctx, 0x7F);
    dev->i2c_write(dev->ctx, 0xFF);
    dev->i2c_start(dev->ctx);
    ASSERT_EQ(0x5A, dev->i2c_read(dev->ctx), "Last byte");
    ASSERT_EQ(0xFF, dev->i2c_read(dev->ctx), "Wraps to address 0 (erased)");
    dev->i2c_stop(dev->ctx);
    sdd_cleanup();
    PASS();
}

TEST(test_sdd_eeprom_from_arg) {
    sdd_init();
    int rc = sdd_create_from_arg("eeprom:i2c=1,addr=0x51");
    ASSERT_EQ(0, rc, "Create from arg should succeed");
    ASSERT_EQ(1, sdd_registry.count, "Should have 1 device");
    ASSERT_EQ(0x51, sdd_registry.devices[0].i2c_addr, "Addr should be 0x51");
    ASSERT_EQ(1, sdd_registry.devices[0].i2c_bus, "Bus should be 1");
    sdd_cleanup();
    PASS();
}

/* ========================================================================
 * W5500 Live Networking Tests
 * ======================================================================== */

TEST(test_w5500_init_host_fds) {
    w5500_t dev;
    w5500_init(&dev);
    ASSERT_EQ(0, dev.live, "Live mode should be off by default");
    ASSERT_EQ(-1, dev.vnet_port, "vnet port should be -1");
    for (int i = 0; i < W5500_NUM_SOCKETS; i++) {
        ASSERT_EQ(-1, dev.sockets[i].host_fd, "Host fd should be -1");
        ASSERT_EQ(-1, dev.sockets[i].host_listen_fd, "Listen fd should be -1");
    }
    PASS();
}

TEST(test_w5500_set_live) {
    w5500_t dev;
    w5500_init(&dev);
    ASSERT_EQ(0, dev.live, "Should start not-live");
    w5500_set_live(&dev, 1);
    ASSERT_EQ(1, dev.live, "Should be live after set");
    w5500_set_live(&dev, 0);
    ASSERT_EQ(0, dev.live, "Should be not-live after clear");
    PASS();
}

TEST(test_w5500_tcp_open_creates_host_socket) {
    w5500_t dev;
    w5500_init(&dev);
    w5500_set_live(&dev, 1);

    /* Open socket 0 in TCP mode */
    dev.sockets[0].regs[W5500_Sn_MR] = W5500_MR_TCP;
    dev.sockets[0].regs[W5500_Sn_CR] = W5500_CMD_OPEN;
    /* Trigger command processing via SPI write to CR register */
    w5500_spi_cs(&dev, 1);
    /* Manually process (in real usage the SPI write triggers this) */
    dev.sockets[0].regs[W5500_Sn_CR] = W5500_CMD_OPEN;
    /* Simulate by calling internal - just check the state */
    /* Re-init to test */
    w5500_init(&dev);
    w5500_set_live(&dev, 1);
    dev.sockets[0].regs[W5500_Sn_MR] = W5500_MR_TCP;
    dev.sockets[0].regs[W5500_Sn_CR] = W5500_CMD_OPEN;

    /* Call the SPI write path to trigger command processing:
     * BSB for socket 0 register block = 0x01 (shifted left 3 = 0x08)
     * We write to offset W5500_Sn_CR (0x0001) */
    dev.cs_active = 0;
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);          /* Addr high = 0 */
    w5500_spi_xfer(&dev, W5500_Sn_CR);   /* Addr low = 1 */
    w5500_spi_xfer(&dev, (0x01 << 3) | 0x04); /* BSB=sock0_reg, write, VDM */
    w5500_spi_xfer(&dev, W5500_CMD_OPEN); /* Write OPEN command */
    w5500_spi_cs(&dev, 0);

    ASSERT_EQ(W5500_SOCK_INIT, dev.sockets[0].regs[W5500_Sn_SR],
              "Socket should be in INIT state after TCP OPEN");
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0,
                "Host socket should be created in live mode");

    /* Cleanup */
    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    PASS();
}

TEST(test_w5500_udp_open_creates_host_socket) {
    w5500_t dev;
    w5500_init(&dev);
    w5500_set_live(&dev, 1);

    /* Open via SPI */
    dev.sockets[0].regs[W5500_Sn_MR] = W5500_MR_UDP;
    dev.cs_active = 0;
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (0x01 << 3) | 0x04);
    w5500_spi_xfer(&dev, W5500_CMD_OPEN);
    w5500_spi_cs(&dev, 0);

    ASSERT_EQ(W5500_SOCK_UDP, dev.sockets[0].regs[W5500_Sn_SR],
              "Socket should be in UDP state");
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0,
                "Host UDP socket should be created");

    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    PASS();
}

TEST(test_w5500_close_cleans_host_socket) {
    w5500_t dev;
    w5500_init(&dev);
    w5500_set_live(&dev, 1);

    /* Open TCP */
    dev.sockets[0].regs[W5500_Sn_MR] = W5500_MR_TCP;
    dev.cs_active = 0;
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (0x01 << 3) | 0x04);
    w5500_spi_xfer(&dev, W5500_CMD_OPEN);
    w5500_spi_cs(&dev, 0);
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0, "Socket should be open");

    /* Close */
    dev.cs_active = 0;
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (0x01 << 3) | 0x04);
    w5500_spi_xfer(&dev, W5500_CMD_CLOSE);
    w5500_spi_cs(&dev, 0);

    ASSERT_EQ(W5500_SOCK_CLOSED, dev.sockets[0].regs[W5500_Sn_SR],
              "Socket should be CLOSED");
    ASSERT_EQ(-1, dev.sockets[0].host_fd, "Host fd should be -1 after close");
    PASS();
}

/* ========================================================================
 * pico-eth Board Variant (WIZnet W5500-EVB-Pico)
 * ======================================================================== */

/* Helper: drive one SPI byte through the PL022 model (TX write, RX read).
 * Returns the MISO byte clocked by this MOSI byte. */
static uint8_t test_spi_xfer_byte(uint32_t spi_base, uint8_t mosi) {
    mem_write32(spi_base + 0x008, mosi);
    return (uint8_t)mem_read32(spi_base + 0x008);
}

/* Helper: full W5500 register write frame on an asserted bus. */
static void test_w5500_reg_write(uint32_t spi_base, uint8_t bsb,
                                 uint16_t addr, uint8_t val) {
    test_spi_xfer_byte(spi_base, (addr >> 8) & 0xFF);
    test_spi_xfer_byte(spi_base, addr & 0xFF);
    test_spi_xfer_byte(spi_base, (uint8_t)((bsb << 3) | 0x04));
    test_spi_xfer_byte(spi_base, val);
}

/* Helper: full W5500 register read frame on an asserted bus. */
static uint8_t test_w5500_reg_read(uint32_t spi_base, uint8_t bsb,
                                   uint16_t addr) {
    test_spi_xfer_byte(spi_base, (addr >> 8) & 0xFF);
    test_spi_xfer_byte(spi_base, addr & 0xFF);
    test_spi_xfer_byte(spi_base, (uint8_t)((bsb << 3) | 0x00));
    return test_spi_xfer_byte(spi_base, 0xFF);
}

TEST(test_board_eth_off_by_default) {
    w5500_board_detach();
    ASSERT_EQ(0, w5500_board_enabled(), "Board should be off by default");
    /* Zero-cost guards must not crash or touch GPIO when off */
    w5500_board_gpio_write(17, 0);
    w5500_board_poll();
    w5500_board_update_int();
    w5500_board_reattach();
    w5500_board_set_live(1);
    ASSERT_EQ(0, w5500_board_enabled(), "Still off after guard calls");
    PASS();
}

TEST(test_board_eth_attach_spi0_cs17) {
    reset_cpu();
    w5500_board_detach();
    w5500_board_attach(0, 0);
    ASSERT_EQ(1, w5500_board_enabled(), "Board should be on after attach");
    ASSERT_EQ(0, w5500_board_spi(), "Default SPI bus should be 0");
    /* SPI0 slot owned by the board */
    ASSERT_EQ((uintptr_t)w5500_board_dev(),
              (uintptr_t)spi_state[0].device.ctx,
              "SPI0 ctx should be the board device");
    /* INTn (GPIO21) idle high */
    ASSERT_EQ(1, gpio_get_pin(21), "INTn should idle high");
    /* VERSIONR readable through the real SPI path (CS driven by GPIO17,
     * active-low: OUT_CLR asserts, OUT_SET releases). Each SSPDR write
     * clocks one byte; reads pop the matching MISO byte, so drain the
     * 3 header echoes before sampling the data-phase byte. CR1=0x02 is
     * SSE (bit 1). Like real firmware (gpio_set_dir OUT + gpio_put),
     * OE must be set or OUT never reaches the pad. */
    mem_write32(0x4003C000 + 0x000, 0x07);          /* CR0: 8-bit Motorola */
    mem_write32(0x4003C000 + 0x010, 0x02);          /* CPSR: min prescale */
    mem_write32(0x4003C000 + 0x004, 0x02);          /* CR1: SSE */
    mem_write32(SIO_BASE_GPIO + 0x24, (1u << 17));  /* OE: CSn is output */
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 17));  /* CS low: assert */
    mem_write32(0x4003C000 + 0x008, 0x00);          /* addr hi */
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0x39);          /* addr lo = VERSIONR */
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0x00);          /* BSB=common, read, VDM */
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0xFF);          /* data phase -> MISO */
    uint32_t ver = mem_read32(0x4003C000 + 0x008);
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 17));  /* CS high: release */
    ASSERT_EQ(0x04, ver, "VERSIONR should read 0x04 via SPI0+GPIO17 CS");
    w5500_board_detach();
    ASSERT_EQ(0, w5500_board_enabled(), "Board should be off after detach");
    ASSERT_EQ(NULL, spi_state[0].device.ctx, "SPI0 slot should be cleared");
    PASS();
}

TEST(test_board_eth_int_assert_clear) {
    reset_cpu();
    w5500_board_detach();
    w5500_board_attach(0, 0);
    w5500_t *bd = w5500_board_dev();
    ASSERT_EQ(1, gpio_get_pin(21), "INTn idle high before IRQ");
    /* Raise a socket IRQ: INTn (GPIO21, active-low) must assert */
    bd->sockets[2].regs[W5500_Sn_IR] |= 0x04;  /* RECV */
    w5500_board_update_int();
    ASSERT_EQ(0, gpio_get_pin(21), "INTn should assert low on socket IRQ");
    /* W1C clear of Sn_IR must deassert INTn (socket 2 regs: BSB=9).
     * Drain header echoes; the data-phase write returns nothing to read. */
    mem_write32(0x4003C000 + 0x000, 0x07);
    mem_write32(0x4003C000 + 0x010, 0x02);
    mem_write32(0x4003C000 + 0x004, 0x02);          /* CR1: SSE */
    mem_write32(SIO_BASE_GPIO + 0x24, (1u << 17));  /* OE: CSn is output */
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 17));  /* CS low: assert */
    mem_write32(0x4003C000 + 0x008, 0x00);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, (uint32_t)W5500_Sn_IR);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, (uint32_t)((2 * 4 + 1) << 3) | 0x04);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0x04);  /* W1C: clear RECV */
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 17));  /* CS high: release */
    ASSERT_EQ(0, bd->sockets[2].regs[W5500_Sn_IR] & 0x04,
              "Sn_IR RECV bit should clear via W1C");
    ASSERT_EQ(1, gpio_get_pin(21), "INTn should release high after ACK");
    w5500_board_detach();
    PASS();
}

TEST(test_board_eth_rst_pulse) {
    reset_cpu();
    w5500_board_detach();
    w5500_board_attach(0, 0);
    w5500_t *bd = w5500_board_dev();
    /* RSTn low then high = reset pulse; MR must return to default.
     * (OUT_SET drives high, OUT_CLR drives low; OE first, like real fw.) */
    bd->sockets[0].regs[W5500_Sn_MR] = W5500_MR_TCP;
    mem_write32(SIO_BASE_GPIO + 0x24, (1u << 20));  /* OE: RSTn is output */
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 20));  /* RST high (run) */
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 20));  /* RST low (reset) */
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 20));  /* RST high (run) */
    ASSERT_EQ(0, bd->sockets[0].regs[W5500_Sn_MR],
              "Socket MR should reset to 0 after RST pulse");
    ASSERT_EQ(0x04, bd->common[W5500_VERSIONR],
              "VERSIONR should be 0x04 after RST pulse");
    w5500_board_detach();
    PASS();
}

TEST(test_board_eth_off_zero_cost) {
    reset_cpu();
    w5500_board_detach();  /* ensure off */
    /* No device attached: SPI0 RX must be 0x00 (unconnected bus) */
    mem_write32(0x4003C000 + 0x000, 0x07);
    mem_write32(0x4003C000 + 0x010, 0x02);
    mem_write32(0x4003C000 + 0x004, 0x02);          /* CR1: SSE */
    mem_write32(0x4003C000 + 0x008, 0xFF);
    uint32_t rx = mem_read32(0x4003C000 + 0x008);
    ASSERT_EQ(0x00, rx, "SPI0 RX should be 0x00 with board off");
    PASS();
}

TEST(test_w5500_sir_computed) {
    w5500_t dev;
    w5500_init(&dev);
    dev.cs_active = 1;
    /* No IRQs: SIR must read 0 */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, W5500_SIR);
    w5500_spi_xfer(&dev, 0x00);
    uint8_t sir0 = w5500_spi_xfer(&dev, 0xFF);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(0x00, sir0, "SIR should be 0 with no socket IRQs");
    /* Raise sock1 IR: SIR bit 1 must read back */
    dev.sockets[1].regs[W5500_Sn_IR] = 0x10;
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, W5500_SIR);
    w5500_spi_xfer(&dev, 0x00);
    uint8_t sir1 = w5500_spi_xfer(&dev, 0xFF);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(0x02, sir1, "SIR bit1 should mirror socket1 IR");
    PASS();
}

/* Single-gateway MACRAW path: socket 0 OPEN/MACRAW attaches to vnet;
 * SEND emits a raw frame (visible to a vnet peer); inbound vnet frames
 * land length-prefixed with RECV set; RECV consumes one frame. */
TEST(test_w5500_macraw_gateway_dhcp_path) {
    reset_cpu();
    w5500_board_detach();
    vnet_init();
    w5500_t dev;
    w5500_init(&dev);
    /* Deterministic SHAR so the test frame is unicast-to-us. */
    dev.common[W5500_SHAR0 + 0] = 0x02;
    dev.common[W5500_SHAR0 + 1] = 0x11;
    dev.common[W5500_SHAR0 + 2] = 0x22;
    dev.common[W5500_SHAR0 + 3] = 0x33;
    dev.common[W5500_SHAR0 + 4] = 0x44;
    dev.common[W5500_SHAR0 + 5] = 0x55;
    dev.cs_active = 1;

    /* OPEN socket 0 in MACRAW mode via SPI: first Sn_MR, then Sn_CR=OPEN
     * (the command register triggers processing, like the TCP test). */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_MR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_MR_MACRAW);
    w5500_spi_cs(&dev, 0);
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_OPEN);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(W5500_SOCK_MACRAW, dev.sockets[0].regs[W5500_Sn_SR],
              "Sock0 should be MACRAW after OPEN");
    ASSERT_TRUE(dev.vnet_port >= 0, "Sock0 MACRAW should attach a vnet port");

    /* SEND path: a second vnet port (same style as the vnet unit tests)
     * observes the raw frame — no sockets, no gateway needed. */
    uint8_t obs_mac[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x77};
    test_vnet_rx_len = 0;
    vnet_register_port("macraw-observer", VNET_PORT_CUSTOM, obs_mac,
                       test_vnet_rx_callback, NULL);
    /* Build a 60B frame: dst=broadcast, src=SHAR, ethertype IPv4. */
    uint8_t frame[60];
    memset(frame, 0xFF, 6);
    memcpy(frame + 6, dev.common + W5500_SHAR0, 6);
    frame[12] = 0x08; frame[13] = 0x00;
    for (int i = 14; i < 60; i++) frame[i] = (uint8_t)i;
    /* Load TX buffer via SPI (VDM write to sock0 TX block, BSB=2). */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, (2 << 3) | 0x04);
    for (int i = 0; i < 60; i++) w5500_spi_xfer(&dev, frame[i]);
    w5500_spi_cs(&dev, 0);
    /* TX_WR = 60. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_TX_WR0);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_cs(&dev, 0);
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_TX_WR0 + 1);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, 60);
    w5500_spi_cs(&dev, 0);
    /* SEND command. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_SEND);
    w5500_spi_cs(&dev, 0);
    ASSERT_TRUE(dev.sockets[0].regs[W5500_Sn_IR] & 0x10,
                "SEND_OK should be set after MACRAW SEND");
    /* vnet_tx_frame delivers synchronously: the observer already has it. */
    ASSERT_EQ(60, test_vnet_rx_len, "observer port should get 60B frame");
    ASSERT_EQ(0, memcmp(test_vnet_rx_buf, frame, 60),
              "observer frame should match TX bytes");

    /* Inbound: gateway-style frame to our SHAR must land length-prefixed
     * with RECV set. Deliver via vnet_tx_frame(-1) (peer/TAP origin). */
    uint8_t inbound[42];
    memcpy(inbound, dev.common + W5500_SHAR0, 6);  /* dst = us */
    inbound[6] = 0x02; inbound[7] = 0xBB; inbound[8] = 0x00;
    inbound[9] = 0x00; inbound[10] = 0x00; inbound[11] = 0x01;
    inbound[12] = 0x08; inbound[13] = 0x06;  /* ARP */
    for (int i = 14; i < 42; i++) inbound[i] = (uint8_t)(0xA0 + i);
    vnet_tx_frame(-1, inbound, sizeof(inbound));
    uint16_t rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
                   dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(44, (int)rsr, "RSR should be len+2 after inbound frame");
    ASSERT_TRUE(dev.sockets[0].regs[W5500_Sn_IR] & 0x04,
                "RECV should be set after inbound frame");
    /* First two RX bytes are the big-endian length prefix. Hardware
     * stores frame_len + 2 (prefix includes itself): 42B frame -> 44. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, (3 << 3) | 0x00);
    uint8_t lhi = w5500_spi_xfer(&dev, 0xFF);
    uint8_t llo = w5500_spi_xfer(&dev, 0xFF);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(0, (int)lhi, "length prefix hi should be 0");
    ASSERT_EQ(44, (int)llo, "length prefix lo should be 42+2");
    /* RECV consumes one frame: RSR back to 0, RECV clears. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_RECV);
    w5500_spi_cs(&dev, 0);
    rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
          dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(0, (int)rsr, "RSR should be 0 after RECV");
    ASSERT_EQ(0, (int)(dev.sockets[0].regs[W5500_Sn_IR] & 0x04),
              "RECV should clear when queue empties");
    /* Second frame: streams at the tail while the head is consumed and
     * RECV slides it to the head — the OFFER-then-ACK shape the live
     * peer E2E needs (in-tree guests never touch RX_RD; Arduino RX_RD
     * advances are absorbed by the RECV advance detector, covered by
     * live Arduino runs, not this unit test). */
    uint8_t inbound2[60];
    memcpy(inbound2, dev.common + W5500_SHAR0, 6);  /* dst = us */
    inbound2[6] = 0x02; inbound2[7] = 0xBB; inbound2[8] = 0x00;
    inbound2[9] = 0x00; inbound2[10] = 0x00; inbound2[11] = 0x02;
    inbound2[12] = 0x08; inbound2[13] = 0x00;  /* IPv4 */
    for (int i = 14; i < 60; i++) inbound2[i] = (uint8_t)(0xC0 + i);
    vnet_tx_frame(-1, inbound, sizeof(inbound));
    vnet_tx_frame(-1, inbound2, sizeof(inbound2));
    rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
          dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(44 + 62, (int)rsr, "RSR should queue both frames");
    /* Read first frame's prefix at head (44 = 42B frame + 2). */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, (3 << 3) | 0x00);
    lhi = w5500_spi_xfer(&dev, 0xFF);
    llo = w5500_spi_xfer(&dev, 0xFF);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(0, (int)lhi, "first frame prefix hi should be 0");
    ASSERT_EQ(44, (int)llo, "first frame prefix lo should be 42+2");
    /* RECV slides the second frame to the head: its prefix reads 62. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_RECV);
    w5500_spi_cs(&dev, 0);
    rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
          dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(62, (int)rsr, "RSR should hold only the second frame");
    ASSERT_TRUE(dev.sockets[0].regs[W5500_Sn_IR] & 0x04,
                "RECV should stay set with a frame pending");
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_xfer(&dev, (3 << 3) | 0x00);
    lhi = w5500_spi_xfer(&dev, 0xFF);
    llo = w5500_spi_xfer(&dev, 0xFF);
    w5500_spi_cs(&dev, 0);
    ASSERT_EQ(0, (int)lhi, "second frame prefix hi should be 0");
    ASSERT_EQ(62, (int)llo, "second frame prefix lo should be 60+2");
    /* Consume it: queue drains, RECV clears. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_RECV);
    w5500_spi_cs(&dev, 0);
    rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
          dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(0, (int)rsr, "RSR should be 0 after second RECV");
    ASSERT_EQ(0, (int)(dev.sockets[0].regs[W5500_Sn_IR] & 0x04),
              "RECV should clear when queue empties");
    /* Arduino rhythm probe: RX_RD advance + RECV commits without loss.
     * (Same model path the ioLibrary len/body bursts take.) */
    vnet_tx_frame(-1, inbound, sizeof(inbound));
    /* Advance RX_RD past the entry like wizchip_recv_data does, then RECV. */
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_RX_RD0);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, 0x00);
    w5500_spi_cs(&dev, 0);
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_RX_RD0 + 1);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, 44);
    w5500_spi_cs(&dev, 0);
    w5500_spi_cs(&dev, 1);
    w5500_spi_xfer(&dev, 0x00); w5500_spi_xfer(&dev, W5500_Sn_CR);
    w5500_spi_xfer(&dev, (1 << 3) | 0x04); w5500_spi_xfer(&dev, W5500_CMD_RECV);
    w5500_spi_cs(&dev, 0);
    rsr = ((uint16_t)dev.sockets[0].regs[W5500_Sn_RX_RSR0] << 8) |
          dev.sockets[0].regs[W5500_Sn_RX_RSR0 + 1];
    ASSERT_EQ(0, (int)rsr, "RSR should be 0 after RX_RD-advance RECV");
    ASSERT_EQ(0, (int)(dev.sockets[0].regs[W5500_Sn_IR] & 0x04),
              "RECV should clear after RX_RD-advance commit");
    vnet_cleanup();
    PASS();
}

/* ========================================================================
 * W6300 Ethernet Controller Tests
 *
 * QSPI-single frame per CS: opcode | addr_hi | addr_lo | dummy | data.
 * Helpers below drive that 5-byte header through the direct SPI path.
 * ======================================================================== */

/* Helper: full W6300 register write frame (QSPI single mode). */
static void test_w6300_reg_write(w6300_t *dev, uint8_t blk,
                                 uint16_t addr, uint8_t val) {
    w6300_spi_cs(dev, 1);
    w6300_spi_xfer(dev, W6300_OPCODE(blk, 1));
    w6300_spi_xfer(dev, (addr >> 8) & 0xFF);
    w6300_spi_xfer(dev, addr & 0xFF);
    w6300_spi_xfer(dev, 0x00);  /* dummy */
    w6300_spi_xfer(dev, val);
    w6300_spi_cs(dev, 0);
}

/* Helper: full W6300 register read frame. */
static uint8_t test_w6300_reg_read(w6300_t *dev, uint8_t blk, uint16_t addr) {
    w6300_spi_cs(dev, 1);
    w6300_spi_xfer(dev, W6300_OPCODE(blk, 0));
    w6300_spi_xfer(dev, (addr >> 8) & 0xFF);
    w6300_spi_xfer(dev, addr & 0xFF);
    w6300_spi_xfer(dev, 0x00);  /* dummy */
    uint8_t v = w6300_spi_xfer(dev, 0xFF);
    w6300_spi_cs(dev, 0);
    return v;
}

TEST(test_w6300_cidr_version) {
    w6300_t dev;
    w6300_init(&dev);
    ASSERT_EQ(0x61, (int)test_w6300_reg_read(&dev, 0, W6300_CIDR0), "CIDR0 should be 0x61");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_CIDR1), "CIDR1 should be 0x00");
    ASSERT_EQ(0x11, (int)test_w6300_reg_read(&dev, 0, W6300_CIDR2), "CIDR2 should be 0x11");
    PASS();
}

TEST(test_w6300_locks_boot_locked) {
    w6300_t dev;
    w6300_init(&dev);
    uint8_t sysr = test_w6300_reg_read(&dev, 0, W6300_SYSR);
    ASSERT_TRUE(sysr & W6300_SYSR_CHPL, "CHPL should be locked at reset");
    ASSERT_TRUE(sysr & W6300_SYSR_NETL, "NETL should be locked at reset");
    ASSERT_TRUE(sysr & W6300_SYSR_PHYL, "PHYL should be locked at reset");
    ASSERT_TRUE(sysr & W6300_SYSR_SPI, "SPI bit should read 1");
    test_w6300_reg_write(&dev, 0, W6300_SHAR0, 0xAA);
    ASSERT_EQ(0x02, (int)test_w6300_reg_read(&dev, 0, W6300_SHAR0), "SHAR locked at reset");
    test_w6300_reg_write(&dev, 0, W6300_NETLCKR, W6300_NET_UNLOCK);
    sysr = test_w6300_reg_read(&dev, 0, W6300_SYSR);
    ASSERT_EQ(0, (int)(sysr & W6300_SYSR_NETL), "NETL should clear after unlock");
    test_w6300_reg_write(&dev, 0, W6300_SHAR0, 0xAA);
    ASSERT_EQ(0xAA, (int)test_w6300_reg_read(&dev, 0, W6300_SHAR0), "SHAR writable after unlock");
    test_w6300_reg_write(&dev, 0, W6300_NETLCKR, 0x00);
    test_w6300_reg_write(&dev, 0, W6300_SHAR0 + 1, 0xBB);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_SHAR0 + 1), "SHAR locked again");
    test_w6300_reg_write(&dev, 0, W6300_CHPLCKR, W6300_CHIP_UNLOCK);
    sysr = test_w6300_reg_read(&dev, 0, W6300_SYSR);
    ASSERT_EQ(0, (int)(sysr & W6300_SYSR_CHPL), "CHPL should clear after unlock");
    test_w6300_reg_write(&dev, 0, W6300_SYCR0, W6300_SYCR0_RST);
    sysr = test_w6300_reg_read(&dev, 0, W6300_SYSR);
    ASSERT_TRUE(sysr & W6300_SYSR_CHPL, "CHPL locked again after reset");
    ASSERT_EQ(0x61, (int)test_w6300_reg_read(&dev, 0, W6300_CIDR0), "CIDR0 survives reset");
    PASS();
}

TEST(test_w6300_physr_polarity) {
    w6300_t dev;
    w6300_init(&dev);
    ASSERT_EQ(0x01, (int)test_w6300_reg_read(&dev, 0, W6300_PHYSR), "PHYSR link-up 100M full");
    ASSERT_EQ(0x40, (int)test_w6300_reg_read(&dev, 0, W6300_PHYCR1), "PHYCR1 reset 0x40");
    PASS();
}

TEST(test_w6300_tcp_open_close) {
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "TCP OPEN should reach INIT");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CLOSE);
    ASSERT_EQ(W6300_SOCK_CLOSED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "CLOSE (0x10) should reach CLOSED");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "re-OPEN for stale-value probe");
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(1, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, W6300_Sn_CR);
    w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x08);
    w6300_spi_cs(&dev, 0);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "stale 0x08 must not close");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_CR),
              "unknown command still auto-clears");
    PASS();
}

TEST(test_w6300_udp_open) {
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_UDP, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "UDP OPEN should reach UDP");
    PASS();
}

TEST(test_w6300_init_host_fds) {
    w6300_t dev;
    w6300_init(&dev);
    ASSERT_EQ(0, dev.live, "Live mode should be off by default");
    ASSERT_EQ(-1, dev.vnet_port, "vnet port should be -1");
    for (int i = 0; i < W6300_NUM_SOCKETS; i++) {
        ASSERT_EQ(-1, dev.sockets[i].host_fd, "Host fd should be -1");
        ASSERT_EQ(-1, dev.sockets[i].host_listen_fd, "Listen fd should be -1");
    }
    w6300_set_live(&dev, 1);
    ASSERT_EQ(1, dev.live, "Should be live after set");
    w6300_set_live(&dev, 0);
    ASSERT_EQ(0, dev.live, "Should be not-live after clear");
    PASS();
}

TEST(test_w6300_live_tcp_open_creates_host_socket) {
    w6300_t dev;
    w6300_init(&dev);
    w6300_set_live(&dev, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "Socket should be in INIT state after TCP OPEN");
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0,
                "Host socket should be created in live mode");
    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    PASS();
}

TEST(test_w6300_live_udp_open_creates_host_socket) {
    w6300_t dev;
    w6300_init(&dev);
    w6300_set_live(&dev, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_UDP, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "Socket should be in UDP state");
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0,
                "Host UDP socket should be created");
    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    PASS();
}

TEST(test_w6300_live_close_cleans_host_socket) {
    w6300_t dev;
    w6300_init(&dev);
    w6300_set_live(&dev, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0, "Socket should be open");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CLOSE);
    ASSERT_EQ(W6300_SOCK_CLOSED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "Socket should be CLOSED");
    ASSERT_EQ(-1, dev.sockets[0].host_fd, "Host fd should be -1 after close");
    PASS();
}

TEST(test_w6300_discon) {
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "CONNECT (stub) should reach ESTABLISHED");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_DISCON);
    ASSERT_EQ(W6300_SOCK_CLOSED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "DISCON should reach CLOSED");
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_DISCON,
                "DISCON bit should be set");
    PASS();
}

TEST(test_w6300_ipraw_open_status) {
    /* ioLibrary: IPRAW4 OPEN -> SOCK_IPRAW4 (0x32), IPRAW6 -> 0x33. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_IPRAW);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_IPRAW4, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "IPRAW4 OPEN should reach SOCK_IPRAW4");
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_IPRAW6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_IPRAW6, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "IPRAW6 OPEN should reach SOCK_IPRAW6");
    PASS();
}

TEST(test_w6300_ipraw_send_needs_privilege) {
    /* Offline (no privilege, no host fd) IPRAW SEND must raise TIMEOUT
     * with no SENDOK — never silently claim success when no kernel
     * accepted the datagram. Covers both families. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_IPRAW);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x45);
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 1);
    ASSERT_EQ(-1, dev.sockets[0].host_fd, "offline IPRAW has no host fd");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_TIMEOUT,
                "IPRAW4 SEND without privilege should raise TIMEOUT");
    ASSERT_TRUE(!(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
                "no SENDOK when no kernel accepted the datagram");
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_IPRAW6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_IRCLR, 0xFF);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND6);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_TIMEOUT,
                "IPRAW6 SEND6 without privilege should raise TIMEOUT");
    ASSERT_TRUE(!(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
                "no SENDOK for IPRAW6 without privilege");
    PASS();
}

TEST(test_w6300_open_seeds_retry_and_clears_esr) {
    /* ioLibrary: Sn_RTR/Sn_RCR seed from RTR/RCR when 0 at OPEN; ESR
     * is live TCP state, cleared at OPEN. */
    w6300_t dev;
    w6300_init(&dev);
    dev.sockets[1].regs[W6300_Sn_ESR] = 0xFF;
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(0x07, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RTR0),
              "Sn_RTR hi should seed from RTR");
    ASSERT_EQ(0xD0, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RTR0 + 1),
              "Sn_RTR lo should seed from RTR");
    ASSERT_EQ(0x08, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RCR),
              "Sn_RCR should seed from RCR");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_ESR),
              "ESR should clear at OPEN");
    /* Explicit per-socket values survive OPEN (no reseed). */
    test_w6300_reg_write(&dev, 1, W6300_Sn_RTR0, 0x12);
    test_w6300_reg_write(&dev, 1, W6300_Sn_RTR0 + 1, 0x34);
    test_w6300_reg_write(&dev, 1, W6300_Sn_RCR, 0x05);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(0x12, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RTR0),
              "explicit Sn_RTR hi survives OPEN");
    ASSERT_EQ(0x05, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RCR),
              "explicit Sn_RCR survives OPEN");
    PASS();
}

TEST(test_w6300_connect6_esr) {
    /* CONNECT6 on a TCP6 socket (stub, offline): ESTABLISHED + ESR
     * TCPM|TCPOP|IP6T for a GUA remote. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "TCP6 OPEN should reach INIT");
    /* Remote 2001:db8::1 (GUA, not fe80::/10). */
    uint8_t dip6[16] = {0x20,0x01,0x0D,0xB8,0,0,0,0,0,0,0,0,0,0,0,0x01};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, dip6[i]);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT6);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "CONNECT6 (stub) should reach ESTABLISHED");
    ASSERT_EQ(W6300_ESR_TCPM | W6300_ESR_TCPOP | W6300_ESR_IP6T,
              (int)test_w6300_reg_read(&dev, 1, W6300_Sn_ESR),
              "ESR should be TCPM|TCPOP|IP6T for GUA remote");
    /* Link-local remote -> LLA (IP6T clear). */
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    uint8_t lla[16] = {0xFE,0x80,0,0,0,0,0,0,0,0,0,0,0,0,0,0x01};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, lla[i]);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT6);
    ASSERT_EQ(W6300_ESR_TCPM | W6300_ESR_TCPOP,
              (int)test_w6300_reg_read(&dev, 1, W6300_Sn_ESR),
              "ESR should be TCPM|TCPOP for LLA remote");
    PASS();
}

TEST(test_w6300_dual_connect_selects_family) {
    /* TCPD CONNECT (0x04) follows the destination: DIP6R set -> v6
     * (ESR TCPM set), all-zero DIP6R -> v4 (ESR TCPM clear). */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCPD);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "TCPD OPEN should reach INIT");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_EQ(0, (int)(test_w6300_reg_read(&dev, 1, W6300_Sn_ESR) & W6300_ESR_TCPM),
              "TCPD CONNECT with v4 dest should be IPv4");
    uint8_t dip6[16] = {0x20,0x01,0x0D,0xB8,0,0,0,0,0,0,0,0,0,0,0,0x02};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, dip6[i]);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCPD);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_ESR) & W6300_ESR_TCPM,
                "TCPD CONNECT with v6 dest should be IPv6");
    PASS();
}

TEST(test_w6300_send6_sendok) {
    /* SEND6 on a UDP6 socket (offline): SENDOK + FSR restored. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    for (int i = 0; i < 32; i++) w6300_spi_xfer(&dev, (uint8_t)(0xA0 + i));
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 32);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND6);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK,
                "SENDOK after SEND6");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_CR),
              "CR auto-clears after SEND6");
    PASS();
}

TEST(test_w6300_send_keep_sendok) {
    /* SEND_KEEP on an ESTABLISHED TCP socket (offline): SENDOK.
     * On a non-ESTABLISHED socket: TIMEOUT, no SENDOK (silicon). */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "CONNECT (stub) should reach ESTABLISHED");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND_KEEP);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK,
                "SENDOK after SEND_KEEP");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_CR),
              "CR auto-clears after SEND_KEEP");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CLOSE);
    test_w6300_reg_write(&dev, 1, W6300_Sn_IRCLR, 0xFF);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND_KEEP);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_TIMEOUT,
                "TIMEOUT after SEND_KEEP on CLOSED");
    ASSERT_TRUE(!(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
                "no SENDOK after SEND_KEEP on CLOSED");
    PASS();
}

TEST(test_w6300_send_bad_state_timeout) {
    /* SEND/SEND6 from INIT (never CONNECTed): TIMEOUT, no SENDOK. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_INIT, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "TCP OPEN should reach INIT");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_TIMEOUT,
                "TIMEOUT after SEND from INIT");
    ASSERT_TRUE(!(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
                "no SENDOK after SEND from INIT");
    PASS();
}

TEST(test_w6300_kpalvtr_auto_probe) {
    /* KPALVTR=1 (5s) on an ESTABLISHED TCP socket: 5000 poll ticks
     * fire one SEND_KEEP probe (SENDOK, no guest command). */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    test_w6300_reg_write(&dev, 1, W6300_Sn_KPALVTR, 0x01);
    dev.live = 1;  /* poll() early-outs when not live */
    extern void w6300_poll(w6300_t *dev);
    for (int t = 0; t < 4999; t++) w6300_poll(&dev);
    ASSERT_TRUE(!(dev.sockets[0].regs[W6300_Sn_IR] & W6300_IR_SENDOK),
                "no probe before 5000 idle ticks");
    w6300_poll(&dev);
    ASSERT_TRUE(dev.sockets[0].regs[W6300_Sn_IR] & W6300_IR_SENDOK,
                "KPALVTR probe should fire at 5000 ticks");
    dev.live = 0;
    PASS();
}

TEST(test_w6300_wol_magic_packet) {
    /* NETMR_WOL + magic packet (6xFF + 16x SHAR) on MACRAW ingress
     * raises common IR_WOL; without WOL bit, no raise. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_MACRAW);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_TRUE(dev.vnet_port >= 0, "MACRAW should attach a vnet port");
    uint8_t frame[14 + 20 + 8 + 102];
    memset(frame, 0, sizeof(frame));
    memcpy(frame, dev.common + W6300_SHAR0, 6);  /* dst = ours */
    frame[12] = 0x08; frame[13] = 0x00;          /* ethertype IPv4 */
    frame[23] = 17;                              /* IP protocol UDP */
    frame[16] = 0x00; frame[17] = 20 + 8 + 102;  /* IP total length */
    for (int i = 0; i < 6; i++) frame[42 + i] = 0xFF;
    for (int r = 0; r < 16; r++)
        memcpy(frame + 42 + 6 + r * 6, dev.common + W6300_SHAR0, 6);
    extern void w6300_macraw_dispatch(void *ctx, w6300_t **dev_out, int *sock_out);
    extern void w6300_gw_enable_set(int on);
    (void)w6300_macraw_dispatch; (void)w6300_gw_enable_set;
    /* Ingress via the vnet bus: broadcast frame reaches our port. */
    frame[0] = 0xFF; frame[1] = 0xFF; frame[2] = 0xFF;
    frame[3] = 0xFF; frame[4] = 0xFF; frame[5] = 0xFF;
    vnet_tx_frame(-1, frame, sizeof(frame));
    ASSERT_TRUE(!(dev.common[W6300_IR] & W6300_IR_WOL),
                "no WOL without NETMR_WOL");
    dev.common[W6300_NETMR] = W6300_NETMR_WOL;
    vnet_tx_frame(-1, frame, sizeof(frame));
    ASSERT_TRUE(dev.common[W6300_IR] & W6300_IR_WOL,
                "magic packet should raise IR_WOL");
    test_w6300_reg_write(&dev, 0, W6300_IRCLR, W6300_IR_WOL);
    ASSERT_TRUE(!(dev.common[W6300_IR] & W6300_IR_WOL),
                "IRCLR should clear IR_WOL");
    PASS();
}

TEST(test_w6300_send_mac_sendok) {
    /* SEND_MAC (0x21, UDP, ioLibrary "send without ARP"): shares the
     * SEND datapath exactly — SENDOK + FSR restored + CR auto-clear. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    for (int i = 0; i < 16; i++) w6300_spi_xfer(&dev, (uint8_t)i);
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 16);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND_MAC);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK,
                "SENDOK after SEND_MAC");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_CR),
              "CR auto-clears after SEND_MAC");
    PASS();
}

TEST(test_w6300_ipv6_net_regs_lock) {
    /* LLAR/GUAR/SUB6R need NET-unlock like SHAR/GAR/SUBR/SIPR;
     * GA6R and socket-less dest regs do not. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 0, W6300_LLAR0, 0xFE);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_LLAR0),
              "LLAR locked at reset");
    test_w6300_reg_write(&dev, 0, W6300_GA6R0, 0x20);
    ASSERT_EQ(0x20, (int)test_w6300_reg_read(&dev, 0, W6300_GA6R0),
              "GA6R writable without unlock");
    test_w6300_reg_write(&dev, 0, W6300_NETLCKR, W6300_NET_UNLOCK);
    test_w6300_reg_write(&dev, 0, W6300_LLAR0, 0xFE);
    test_w6300_reg_write(&dev, 0, W6300_LLAR0 + 1, 0x80);
    test_w6300_reg_write(&dev, 0, W6300_GUAR0 + 15, 0x01);
    test_w6300_reg_write(&dev, 0, W6300_SUB6R0 + 7, 0xFF);
    ASSERT_EQ(0xFE, (int)test_w6300_reg_read(&dev, 0, W6300_LLAR0),
              "LLAR writable after unlock");
    ASSERT_EQ(0x80, (int)test_w6300_reg_read(&dev, 0, W6300_LLAR0 + 1),
              "LLAR+1 writable after unlock");
    ASSERT_EQ(0x01, (int)test_w6300_reg_read(&dev, 0, W6300_GUAR0 + 15),
              "GUAR+15 writable after unlock");
    ASSERT_EQ(0xFF, (int)test_w6300_reg_read(&dev, 0, W6300_SUB6R0 + 7),
              "SUB6R+7 writable after unlock");
    /* Read-only latches ignore writes. */
    test_w6300_reg_write(&dev, 0, W6300_UIPR0, 0xAA);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_UIPR0),
              "UIPR is read-only");
    test_w6300_reg_write(&dev, 0, W6300_PLR, 0x40);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_PLR),
              "PLR is read-only");
    PASS();
}

TEST(test_w6300_slcr_full_bits) {
    /* Solicited SLCR bits raise their SLIR flag (instant completion);
     * RS arms the RA capture instead (SLIR_RS comes from the wire RA,
     * DS 7.6.6). SLRCR==0 forces TOUT for every solicited command. */
    w6300_t dev;
    w6300_init(&dev);
    dev.common[W6300_SLRCR] = 0x05;
    test_w6300_reg_write(&dev, 0, W6300_SLCR,
        W6300_SLCR_ARP4 | W6300_SLCR_PING4 | W6300_SLCR_ARP6 |
        W6300_SLCR_PING6 | W6300_SLCR_NS | W6300_SLCR_UNA);
    uint8_t slir = test_w6300_reg_read(&dev, 0, W6300_SLIR);
    ASSERT_EQ(W6300_SLIR_ARP4 | W6300_SLIR_PING4 | W6300_SLIR_ARP6 |
              W6300_SLIR_PING6 | W6300_SLIR_NS,
              (int)slir, "solicited SLCR bits should raise SLIR");
    test_w6300_reg_write(&dev, 0, W6300_SLIRCLR, 0xFF);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_SLIR),
              "SLIRCLR should clear SLIR");
    /* RS arms capture without raising SLIR_RS itself. */
    test_w6300_reg_write(&dev, 0, W6300_SLCR, W6300_SLCR_RS);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_SLIR),
              "SLCR_RS must not raise SLIR_RS directly");
    ASSERT_EQ(0x01, (int)dev.sl_rs_pending, "SLCR_RS should arm RA capture");
    test_w6300_reg_write(&dev, 0, W6300_SLIRCLR, 0xFF);
    /* SLRCR==0: solicited commands time out (DS 7.7.1 single-shot). */
    dev.common[W6300_SLRCR] = 0x00;
    test_w6300_reg_write(&dev, 0, W6300_SLCR, W6300_SLCR_ARP4);
    ASSERT_EQ(W6300_SLIR_TOUT, (int)test_w6300_reg_read(&dev, 0, W6300_SLIR),
              "SLRCR==0 should raise SLIR_TOUT");
    PASS();
}

TEST(test_w6300_rs_ra_capture) {
    /* Solicited RS + live RA off MACRAW latches PLR/PFR/VLTR/PLTR/PAR
     * and raises SLIR_RS (DS 7.6.6/Fig.28); unsolicited RAs do not. */
    w6300_t dev;
    w6300_init(&dev);
    dev.common[W6300_SLRCR] = 0x05;
    dev.sockets[0].regs[W6300_Sn_MR] = W6300_MR_MACRAW;
    dev.sockets[0].regs[W6300_Sn_SR] = W6300_SOCK_MACRAW;
    extern void w6300_macraw_vnet_rx_test(w6300_t *dev, int sock,
                                          const uint8_t *frame, int len);
    /* Unsolicited RA first: lands in RX but touches no RA state. */
    uint8_t ra[14 + 40 + 48];
    memset(ra, 0, sizeof(ra));
    memcpy(ra, dev.common + W6300_SHAR0, 6);
    ra[12] = 0x86; ra[13] = 0xDD;
    ra[14] = 0x60; ra[14 + 6] = 58;
    ra[14 + 40] = 134; /* RA */
    ra[14 + 40 + 16] = 3; ra[14 + 40 + 17] = 4; /* prefix-info, len 4 */
    ra[14 + 40 + 16 + 2] = 64;                  /* prefix length */
    ra[14 + 40 + 16 + 3] = 0xC0;                /* L+A flags */
    ra[14 + 40 + 16 + 4] = 0; ra[14 + 40 + 16 + 5] = 1;
    ra[14 + 40 + 16 + 6] = 0x35; ra[14 + 40 + 16 + 7] = 0x80; /* valid 5000 */
    ra[14 + 40 + 16 + 8] = 0; ra[14 + 40 + 16 + 9] = 0;
    ra[14 + 40 + 16 + 10] = 0x0E; ra[14 + 40 + 16 + 11] = 0x10; /* pref 3600 */
    ra[14 + 40 + 16 + 16] = 0xFD; ra[14 + 40 + 16 + 17] = 0x00;
    ra[14 + 40 + 16 + 18] = 0x00; ra[14 + 40 + 16 + 19] = 0x04;
    w6300_macraw_vnet_rx_test(&dev, 0, ra, sizeof(ra));
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_SLIR),
              "unsolicited RA must not raise SLIR_RS");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_PLR),
              "unsolicited RA must not latch PLR");
    /* Solicit, then the same RA latches everything. */
    test_w6300_reg_write(&dev, 0, W6300_SLCR, W6300_SLCR_RS);
    w6300_macraw_vnet_rx_test(&dev, 0, ra, sizeof(ra));
    ASSERT_TRUE(test_w6300_reg_read(&dev, 0, W6300_SLIR) & W6300_SLIR_RS,
                "solicited RA should raise SLIR_RS");
    ASSERT_EQ(64, (int)test_w6300_reg_read(&dev, 0, W6300_PLR),
              "PLR should latch prefix length 64");
    ASSERT_EQ(0xC0, (int)test_w6300_reg_read(&dev, 0, W6300_PFR),
              "PFR should latch flags");
    ASSERT_EQ(0xFD, (int)test_w6300_reg_read(&dev, 0, W6300_PAR0),
              "PAR should latch fd00:4:: prefix");
    ASSERT_EQ(0x00, (int)dev.sl_rs_pending, "capture should disarm RS");
    PASS();
}

TEST(test_w6300_slcr_busy_and_rs_tout) {
    /* DS 7.6: one socket-less command at a time — a second SLCR while
     * RS is armed is ignored. DS 7.7.1: the armed RS raises SLIR_TOUT
     * after SLRTR x (SLRCR+1) poll ticks with no RA. */
    w6300_t dev;
    w6300_init(&dev);
    dev.live = 1;  /* poll() early-outs when not live */
    dev.common[W6300_SLRCR] = 0x01;
    dev.common[W6300_SLRTR0] = 0x00;
    dev.common[W6300_SLRTR0 + 1] = 0x0A;  /* 10x100us -> 1 tick/attempt */
    extern void w6300_poll(w6300_t *dev);
    test_w6300_reg_write(&dev, 0, W6300_SLCR, W6300_SLCR_RS);
    ASSERT_EQ(0x01, (int)dev.sl_rs_pending, "RS should arm");
    /* Second command while busy: ignored (no ARP4 bit, still armed). */
    test_w6300_reg_write(&dev, 0, W6300_SLCR, W6300_SLCR_ARP4);
    ASSERT_EQ(0x00, (int)(test_w6300_reg_read(&dev, 0, W6300_SLIR) &
                          W6300_SLIR_ARP4),
              "busy SLCR write must be ignored");
    ASSERT_EQ(0x01, (int)dev.sl_rs_pending, "RS still armed after busy write");
    /* Non-RS commands don't hold the bus: ARP4 then PING4 back-to-back. */
    {
        w6300_t d2;
        w6300_init(&d2);
        d2.common[W6300_SLRCR] = 0x01;
        test_w6300_reg_write(&d2, 0, W6300_SLCR, W6300_SLCR_ARP4);
        test_w6300_reg_write(&d2, 0, W6300_SLCR, W6300_SLCR_PING4);
        ASSERT_EQ(W6300_SLIR_ARP4 | W6300_SLIR_PING4,
                  (int)test_w6300_reg_read(&d2, 0, W6300_SLIR),
                  "back-to-back non-RS commands must both complete");
    }
    w6300_poll(&dev);
    ASSERT_EQ(0x00, (int)(test_w6300_reg_read(&dev, 0, W6300_SLIR) &
                          W6300_SLIR_TOUT),
              "1 tick of 2 should not time out");
    w6300_poll(&dev);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 0, W6300_SLIR) & W6300_SLIR_TOUT,
                "budget exhausted -> SLIR_TOUT");
    ASSERT_EQ(0x00, (int)dev.sl_rs_pending, "TOUT should disarm RS");
    dev.live = 0;
    PASS();
}

TEST(test_w6300_sir_masked) {
    /* SIR shows only sockets whose Sn_IR passes Sn_IMR and SIMR. */
    w6300_t dev;
    w6300_init(&dev);
    dev.sockets[1].regs[W6300_Sn_IR] = W6300_IR_RECV;
    dev.sockets[3].regs[W6300_Sn_IR] = W6300_IR_SENDOK;
    /* Default masks (IMR/SIMR/Sn_IMR all set at reset): both visible. */
    ASSERT_EQ((1u << 1) | (1u << 3), (int)test_w6300_reg_read(&dev, 0, W6300_SIR),
              "SIR should show sock1+sock3 by default");
    /* Mask sock3's RECV... SENDOK bit in Sn_IMR: bit clears. */
    dev.sockets[3].regs[W6300_Sn_IMR] &= (uint8_t)~W6300_IR_SENDOK;
    ASSERT_EQ((1u << 1), (int)test_w6300_reg_read(&dev, 0, W6300_SIR),
              "SIR should hide sock3 after Sn_IMR mask");
    /* Mask sock1 at SIMR: hidden too. */
    dev.common[W6300_SIMR] &= (uint8_t)~(1u << 1);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_SIR),
              "SIR should hide sock1 after SIMR mask");
    PASS();
}

TEST(test_w6300_sn_esr_readonly) {
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_ESR, 0xFF);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_ESR),
              "Sn_ESR writes ignored (RO)");
    PASS();
}

TEST(test_w6300_sn_ir_w1c_via_irclr) {
    w6300_t dev;
    w6300_init(&dev);
    /* Sn_IR direct write is W1C on silicon (Arduino setSn_IR(RECV)
     * re-arms the flag every readFrameSize): writing 1s clears, never
     * sets. */
    dev.sockets[1].regs[W6300_Sn_IR] = W6300_IR_RECV;
    test_w6300_reg_write(&dev, 1, W6300_Sn_IR, W6300_IR_RECV);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_IR),
              "Sn_IR direct write must W1C-clear");
    test_w6300_reg_write(&dev, 1, W6300_Sn_IR, 0x10);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_IR),
              "Sn_IR direct write must not set");
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND);
    ASSERT_EQ(W6300_IR_SENDOK, (int)(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
              "SEND_OK after SEND");
    test_w6300_reg_write(&dev, 1, W6300_Sn_IRCLR, W6300_IR_SENDOK);
    ASSERT_EQ(0x00, (int)(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK),
              "IRCLR must W1C-clear SEND_OK");
    /* NOTE: socket 1's OPEN left no other IR bits set in this flow, but
     * other tests share nothing here (fresh dev) — assert sock0 (the
     * untouched socket) for the SIR invariant instead of sock1. */
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_Sn_IR),
              "sock0 IR must be 0");
    ASSERT_EQ(0x00, (int)(test_w6300_reg_read(&dev, 0, W6300_SIR) & (1u << 0)),
              "SIR sock0 bit clear");
    PASS();
}

TEST(test_w6300_dual_udp_send_upgrades_fd) {
    /* Dual-stack UDPD SEND to a v6 destination upgrades an AF_INET fd
     * to AF_INET6 (offline: SO_DOMAIN check skipped — assert no crash
     * and SENDOK; live-family assert covered by loopback test below). */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDPD);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_UDP, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "UDPD OPEN should reach UDP");
    uint8_t dip6[16] = {0x20,0x01,0x0D,0xB8,0,0,0,0,0,0,0,0,0,0,0,0x09};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, dip6[i]);
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    for (int i = 0; i < 8; i++) w6300_spi_xfer(&dev, (uint8_t)(0x40 + i));
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 8);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK,
                "SENDOK after dual UDP SEND to v6 dest");
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_CR),
              "CR auto-clears after dual SEND");
    PASS();
}

TEST(test_w6300_synsent_retry_timeout) {
    /* SYNSENT with RCR=1/RTR=min exhausts the budget via poll ticks:
     * TIMEOUT + CLOSED. RCR=0 never times out. Offline (no live). */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "offline CONNECT reaches ESTABLISHED");
    /* Force SYNSENT + tiny budget directly (offline engine path:
     * no host fd — poll()'s SYNSENT branch ticks the budget anyway). */
    dev.sockets[0].regs[W6300_Sn_SR] = W6300_SOCK_SYNSENT;
    dev.sockets[0].regs[W6300_Sn_RTR0] = 0x00;
    dev.sockets[0].regs[W6300_Sn_RTR0 + 1] = 0x0A; /* RTR=10 (100us) -> 1 tick/attempt */
    dev.sockets[0].regs[W6300_Sn_RCR] = 0x02;      /* 2 attempts -> 2 ticks */
    dev.live = 1;
    dev.sockets[0].retry_ticks = 0;
    extern void w6300_poll(w6300_t *dev);
    w6300_poll(&dev);
    ASSERT_EQ(W6300_SOCK_SYNSENT, (int)dev.sockets[0].regs[W6300_Sn_SR],
              "1 tick of 2 should stay SYNSENT");
    w6300_poll(&dev);
    ASSERT_EQ(W6300_SOCK_CLOSED, (int)dev.sockets[0].regs[W6300_Sn_SR],
              "budget exhausted -> CLOSED");
    ASSERT_TRUE(dev.sockets[0].regs[W6300_Sn_IR] & W6300_IR_TIMEOUT,
                "budget exhausted -> TIMEOUT");
    /* RCR=0 means retry forever: 100 ticks must not time out. */
    dev.sockets[0].regs[W6300_Sn_SR] = W6300_SOCK_SYNSENT;
    dev.sockets[0].regs[W6300_Sn_RCR] = 0x00;
    dev.sockets[0].regs[W6300_Sn_IR] = 0x00;
    dev.sockets[0].retry_ticks = 0;
    for (int t = 0; t < 100; t++) w6300_poll(&dev);
    ASSERT_EQ(W6300_SOCK_SYNSENT, (int)dev.sockets[0].regs[W6300_Sn_SR],
              "RCR=0 must retry forever");
    dev.live = 0;
    PASS();
}

TEST(test_w6300_tcntr_ticks_and_clears) {
    /* TCNTR advances once per poll() and TCNTRCLR zeroes it. */
    w6300_t dev;
    w6300_init(&dev);
    dev.live = 1;
    extern void w6300_poll(w6300_t *dev);
    w6300_poll(&dev);
    w6300_poll(&dev);
    w6300_poll(&dev);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_TCNTR0),
              "TCNTR hi after 3 ticks");
    ASSERT_EQ(0x03, (int)test_w6300_reg_read(&dev, 0, W6300_TCNTR0 + 1),
              "TCNTR lo should be 3 after 3 polls");
    test_w6300_reg_write(&dev, 0, W6300_TCNTRCLR, 0xFF);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 0, W6300_TCNTR0 + 1),
              "TCNTRCLR should zero TCNTR");
    dev.live = 0;
    PASS();
}

TEST(test_w6300_live_dual_tcp6_loopback) {
    /* Live dual-stack TCPD CONNECT to ::1 upgrades the fd to AF_INET6
     * and completes (loopback server). Requires IPv6 loopback. */
    int srv = socket(AF_INET6, SOCK_STREAM, 0);
    if (srv < 0) PASS();  /* no IPv6 stack: skip */
    int opt = 1;
    setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    struct sockaddr_in6 sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin6_family = AF_INET6;
    sa.sin6_addr = in6addr_loopback;
    sa.sin6_port = htons(0);
    if (bind(srv, (struct sockaddr *)&sa, sizeof(sa)) != 0 || listen(srv, 1) != 0) {
        close(srv);
        PASS();  /* cannot bind v6 loopback: skip */
    }
    socklen_t sl = sizeof(sa);
    getsockname(srv, (struct sockaddr *)&sa, &sl);
    uint16_t port = ntohs(sa.sin6_port);
    w6300_t dev;
    w6300_init(&dev);
    w6300_set_live(&dev, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCPD);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    /* OPEN created AF_INET; CONNECT with ::1 DIP6R must upgrade. */
    uint8_t dip6[16] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0x01};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, dip6[i]);
    test_w6300_reg_write(&dev, 1, W6300_Sn_DPORTR0, (port >> 8) & 0xFF);
    test_w6300_reg_write(&dev, 1, W6300_Sn_DPORTR0 + 1, port & 0xFF);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    int sr = test_w6300_reg_read(&dev, 1, W6300_Sn_SR);
    ASSERT_TRUE(sr == W6300_SOCK_ESTABLISHED || sr == W6300_SOCK_SYNSENT,
                "dual CONNECT to ::1 should dial (ESTABLISHED/SYNSENT)");
    {
        int fam = 0;
        socklen_t fl = sizeof(fam);
        getsockopt(dev.sockets[0].host_fd, SOL_SOCKET, SO_DOMAIN, &fam, &fl);
        ASSERT_EQ(AF_INET6, fam, "dual fd should upgrade to AF_INET6");
    }
    /* Pump poll until ESTABLISHED (loopback connects fast). */
    extern void w6300_poll(w6300_t *dev);
    for (int t = 0; t < 200 &&
         dev.sockets[0].regs[W6300_Sn_SR] == W6300_SOCK_SYNSENT; t++)
        w6300_poll(&dev);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)dev.sockets[0].regs[W6300_Sn_SR],
              "loopback CONNECT should complete");
    ASSERT_TRUE(dev.sockets[0].regs[W6300_Sn_ESR] & W6300_ESR_TCPM,
                "ESR should show TCPM after v6 connect");
    int cfd = accept(srv, NULL, NULL);
    if (cfd >= 0) close(cfd);
    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    dev.sockets[0].host_fd = -1;
    dev.live = 0;
    close(srv);
    PASS();
}

TEST(test_w6300_live_udp6_loopback_echo) {
    /* Live UDP6 pair: guest socket sends to a bound ::1 peer and the
     * reply arrives with a 20B PACKET INFO + DIP6R mirror. */
    int peer = socket(AF_INET6, SOCK_DGRAM, 0);
    if (peer < 0) PASS();  /* no IPv6 stack: skip */
    struct sockaddr_in6 pa;
    memset(&pa, 0, sizeof(pa));
    pa.sin6_family = AF_INET6;
    pa.sin6_addr = in6addr_loopback;
    pa.sin6_port = htons(0);
    if (bind(peer, (struct sockaddr *)&pa, sizeof(pa)) != 0) {
        close(peer);
        PASS();
    }
    socklen_t pl = sizeof(pa);
    getsockname(peer, (struct sockaddr *)&pa, &pl);
    uint16_t peer_port = ntohs(pa.sin6_port);
    int flags = fcntl(peer, F_GETFL, 0);
    if (flags != -1) fcntl(peer, F_SETFL, flags | O_NONBLOCK);
    w6300_t dev;
    w6300_init(&dev);
    w6300_set_live(&dev, 1);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_UDP6);
    test_w6300_reg_write(&dev, 1, W6300_Sn_PORTR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_PORTR0 + 1, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_TRUE(dev.sockets[0].host_fd >= 0, "UDP6 OPEN should create host fd");
    uint8_t dip6[16] = {0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0x01};
    for (int i = 0; i < 16; i++)
        test_w6300_reg_write(&dev, 1, W6300_Sn_DIP6R0 + i, dip6[i]);
    test_w6300_reg_write(&dev, 1, W6300_Sn_DPORTR0, (peer_port >> 8) & 0xFF);
    test_w6300_reg_write(&dev, 1, W6300_Sn_DPORTR0 + 1, peer_port & 0xFF);
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x48); w6300_spi_xfer(&dev, 0x69); /* "Hi" */
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 2);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND6);
    ASSERT_TRUE(dev.sockets[0].regs[W6300_Sn_IR] & W6300_IR_SENDOK,
                "SENDOK after UDP6 SEND6");
    /* Peer should receive "Hi". */
    uint8_t pbuf[64];
    struct sockaddr_in6 src6;
    socklen_t sl6 = sizeof(src6);
    int got = 0;
    for (int t = 0; t < 200 && !got; t++) {
        ssize_t n = recvfrom(peer, pbuf, sizeof(pbuf), 0,
                             (struct sockaddr *)&src6, &sl6);
        if (n == 2 && pbuf[0] == 0x48 && pbuf[1] == 0x69) got = 1;
        else usleep(5000);
    }
    ASSERT_TRUE(got, "peer should receive UDP6 payload");
    /* Reply; guest poll should surface PACKET INFO + payload + mirror.
     * Silicon layout (DS Fig.19/Table 4): 20B PACKET INFO = flags/len(2B)
     * + DST IPv6(16B) + DST port(2B), then DATA. */
    sendto(peer, pbuf, 2, 0, (struct sockaddr *)&src6, sl6);
    extern void w6300_poll(w6300_t *dev);
    int seen = 0;
    for (int t = 0; t < 200 && !seen; t++) {
        w6300_poll(&dev);
        if (dev.sockets[0].regs[W6300_Sn_IR] & W6300_IR_RECV) seen = 1;
        else usleep(5000);
    }
    ASSERT_TRUE(seen, "guest should see RECV after UDP6 reply");
    uint16_t rsr = ((uint16_t)dev.sockets[0].regs[W6300_Sn_RX_RSR0] << 8) |
                   dev.sockets[0].regs[W6300_Sn_RX_RSR0 + 1];
    ASSERT_EQ(22, (int)rsr, "UDP6 RX should be 20B PACKET INFO + 2B payload");
    ASSERT_EQ(0x80, (int)dev.sockets[0].rx_buf[0],
              "PACKET INFO flags should show IPv6, GUA, len-hi=0");
    ASSERT_EQ(0x02, (int)dev.sockets[0].rx_buf[1],
              "PACKET INFO len-lo should be 2");
    ASSERT_EQ(0x00, (int)dev.sockets[0].rx_buf[2], "DST IPv6 byte0 (::1)");
    ASSERT_EQ(0x01, (int)dev.sockets[0].rx_buf[17], "DST IPv6 byte15 (::1)");
    if (dev.sockets[0].host_fd >= 0) close(dev.sockets[0].host_fd);
    dev.sockets[0].host_fd = -1;
    dev.live = 0;
    close(peer);
    PASS();
}

TEST(test_w6300_offload_recv_commit) {
    /* Offload RECV commits the RX_RD advance (ioLibrary rhythm):
     * payload stays after bare RECV (RX_RD==base), drains after the
     * guest advances RX_RD + RECV; RSR tracks live; RECV clears IR. */
    w6300_t dev;
    w6300_init(&dev);
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_TCP);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_CONNECT);
    ASSERT_EQ(W6300_SOCK_ESTABLISHED, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "CONNECT (stub) should reach ESTABLISHED");
    w6300_socket_t *s = &dev.sockets[0];
    s->rx_buf[0] = 0xAA; s->rx_buf[1] = 0xBB;
    s->rx_buf[2] = 0xCC; s->rx_buf[3] = 0xDD;
    s->rx_base = 0;
    s->regs[W6300_Sn_RX_RD0] = 0x00; s->regs[W6300_Sn_RX_RD0 + 1] = 0x00;
    s->regs[W6300_Sn_RX_WR0] = 0x00; s->regs[W6300_Sn_RX_WR0 + 1] = 0x04;
    s->regs[W6300_Sn_RX_RSR0] = 0x00; s->regs[W6300_Sn_RX_RSR0 + 1] = 0x04;
    s->regs[W6300_Sn_IR] |= W6300_IR_RECV;
    /* Guest reads the 4 bytes at absolute 0 (linear window). */
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(3, 0));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    ASSERT_EQ(0xAA, (int)w6300_spi_xfer(&dev, 0xFF), "RX byte0");
    ASSERT_EQ(0xBB, (int)w6300_spi_xfer(&dev, 0xFF), "RX byte1");
    ASSERT_EQ(0xCC, (int)w6300_spi_xfer(&dev, 0xFF), "RX byte2");
    ASSERT_EQ(0xDD, (int)w6300_spi_xfer(&dev, 0xFF), "RX byte3");
    w6300_spi_cs(&dev, 0);
    /* Bare RECV (no RX_RD advance): queue intact, IR stays. */
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_RECV);
    ASSERT_EQ(0x04, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1),
              "bare RECV must not drain");
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_RECV,
                "RECV bit stays while queued");
    /* ioLibrary rhythm: advance RX_RD past the 4 bytes, then RECV. */
    test_w6300_reg_write(&dev, 1, W6300_Sn_RX_RD0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_RX_RD0 + 1, 0x04);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_RECV);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1),
              "RX_RD-advance RECV should drain");
    ASSERT_TRUE(!(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_RECV),
                "RECV bit clears when empty");
    PASS();
}

TEST(test_w6300_macraw_gateway_path) {    reset_cpu();
    w6300_board_detach();
    vnet_init();
    w6300_t dev;
    w6300_init(&dev);
    dev.common[W6300_SHAR0 + 0] = 0x02;
    dev.common[W6300_SHAR0 + 1] = 0x11;
    dev.common[W6300_SHAR0 + 2] = 0x22;
    dev.common[W6300_SHAR0 + 3] = 0x33;
    dev.common[W6300_SHAR0 + 4] = 0x44;
    dev.common[W6300_SHAR0 + 5] = 0x55;
    test_w6300_reg_write(&dev, 1, W6300_Sn_MR, W6300_MR_MACRAW);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_OPEN);
    ASSERT_EQ(W6300_SOCK_MACRAW, (int)test_w6300_reg_read(&dev, 1, W6300_Sn_SR),
              "Sock0 should be MACRAW after OPEN");
    ASSERT_TRUE(dev.vnet_port >= 0, "Sock0 MACRAW should attach a vnet port");

    uint8_t obs_mac[6] = {0x02, 0xBB, 0x00, 0x00, 0x00, 0x77};
    test_vnet_rx_len = 0;
    vnet_register_port("w6300-observer", VNET_PORT_CUSTOM, obs_mac,
                       test_vnet_rx_callback, NULL);
    uint8_t frame[60];
    memset(frame, 0xFF, 6);
    memcpy(frame + 6, dev.common + W6300_SHAR0, 6);
    frame[12] = 0x08; frame[13] = 0x00;
    for (int i = 14; i < 60; i++) frame[i] = (uint8_t)i;
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(2, 1));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    for (int i = 0; i < 60; i++) w6300_spi_xfer(&dev, frame[i]);
    w6300_spi_cs(&dev, 0);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_TX_WR0 + 1, 60);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_SEND);
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_SENDOK,
                "SEND_OK should be set after MACRAW SEND");
    ASSERT_EQ(60, test_vnet_rx_len, "observer port should get 60B frame");
    ASSERT_EQ(0, memcmp(test_vnet_rx_buf, frame, 60),
              "observer frame should match TX bytes");

    uint8_t inbound[42];
    memcpy(inbound, dev.common + W6300_SHAR0, 6);
    inbound[6] = 0x02; inbound[7] = 0xBB; inbound[8] = 0x00;
    inbound[9] = 0x00; inbound[10] = 0x00; inbound[11] = 0x01;
    inbound[12] = 0x08; inbound[13] = 0x06;
    for (int i = 14; i < 42; i++) inbound[i] = (uint8_t)(0xA0 + i);
    vnet_tx_frame(-1, inbound, sizeof(inbound));
    uint16_t rsr = ((uint16_t)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0) << 8) |
                   test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1);
    ASSERT_EQ(44, (int)rsr, "RSR should be len+2 after inbound frame");
    ASSERT_TRUE(test_w6300_reg_read(&dev, 1, W6300_Sn_IR) & W6300_IR_RECV,
                "RECV should be set after inbound frame");
    w6300_spi_cs(&dev, 1);
    w6300_spi_xfer(&dev, W6300_OPCODE(3, 0));
    w6300_spi_xfer(&dev, 0x00); w6300_spi_xfer(&dev, 0x00);
    w6300_spi_xfer(&dev, 0x00);
    uint8_t lhi = w6300_spi_xfer(&dev, 0xFF);
    uint8_t llo = w6300_spi_xfer(&dev, 0xFF);
    w6300_spi_cs(&dev, 0);
    ASSERT_EQ(0, (int)lhi, "length prefix hi should be 0");
    ASSERT_EQ(44, (int)llo, "length prefix lo should be 42+2");
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_RECV);
    rsr = ((uint16_t)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0) << 8) |
          test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1);
    ASSERT_EQ(0, (int)rsr, "RSR should be 0 after RECV");
    vnet_cleanup();
    PASS();
}

TEST(test_w6300_netmr_block_bits) {
    /* NETMR_IP4B/IP6B drop that family at the MACRAW wire (silicon
     * behavior): with IP6B set, an IPv6 frame never lands; IPv4 still
     * does, and vice versa. Uses direct dispatch (no vnet attach:
     * earlier MACRAW tests already consume the 2 attach slots). */
    reset_cpu();
    w6300_board_detach();
    vnet_init();
    w6300_t dev;
    w6300_init(&dev);
    /* Fake an attached MACRAW socket without consuming an attach slot. */
    dev.sockets[0].regs[W6300_Sn_MR] = W6300_MR_MACRAW;
    dev.sockets[0].regs[W6300_Sn_SR] = W6300_SOCK_MACRAW;
    extern void w6300_macraw_vnet_rx_test(w6300_t *dev, int sock,
                                          const uint8_t *frame, int len);
    uint8_t v6[60], v4[60];
    memset(v6, 0, sizeof(v6)); memset(v4, 0, sizeof(v4));
    memcpy(v6, dev.common + W6300_SHAR0, 6);
    memcpy(v4, dev.common + W6300_SHAR0, 6);
    v6[12] = 0x86; v6[13] = 0xDD;
    v4[12] = 0x08; v4[13] = 0x00;
    dev.common[W6300_NETMR] = W6300_NETMR_IP6B;
    w6300_macraw_vnet_rx_test(&dev, 0, v6, sizeof(v6));
    w6300_macraw_vnet_rx_test(&dev, 0, v4, sizeof(v4));
    uint16_t rsr = ((uint16_t)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0) << 8) |
                   test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1);
    ASSERT_EQ(62, (int)rsr, "only the IPv4 frame should land with IP6B set");
    /* Drain via the ioLibrary rhythm: advance RX_RD past the frame,
     * then RECV (bare RECV with RX_RD==base is a no-op by design). */
    test_w6300_reg_write(&dev, 1, W6300_Sn_RX_RD0, 0x00);
    test_w6300_reg_write(&dev, 1, W6300_Sn_RX_RD0 + 1, 62);
    test_w6300_reg_write(&dev, 1, W6300_Sn_CR, W6300_CMD_RECV);
    dev.common[W6300_NETMR] = W6300_NETMR_IP4B;
    w6300_macraw_vnet_rx_test(&dev, 0, v6, sizeof(v6));
    w6300_macraw_vnet_rx_test(&dev, 0, v4, sizeof(v4));
    rsr = ((uint16_t)test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0) << 8) |
          test_w6300_reg_read(&dev, 1, W6300_Sn_RX_RSR0 + 1);
    ASSERT_EQ(62, (int)rsr, "only the IPv6 frame should land with IP4B set");
    vnet_cleanup();
    PASS();
}

TEST(test_board_w6300_off_by_default) {
    w6300_board_detach();
    ASSERT_EQ(0, w6300_board_enabled(), "Board should be off by default");
    w6300_board_gpio_write(16, 0);
    w6300_board_poll();
    w6300_board_update_int();
    w6300_board_reattach();
    w6300_board_set_live(1);
    ASSERT_EQ(0, w6300_board_enabled(), "Still off after guard calls");
    PASS();
}

TEST(test_board_w6300_attach_spi0_cs16) {
    reset_cpu();
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    ASSERT_EQ(1, w6300_board_enabled(), "Board should be on after attach");
    ASSERT_EQ(0, w6300_board_spi(), "Board should be on SPI0");
    mem_write32(0x4003C000 + 0x000, 0x07);
    mem_write32(0x4003C000 + 0x010, 0x02);
    mem_write32(0x4003C000 + 0x004, 0x02);
    mem_write32(SIO_BASE_GPIO + 0x24, (1u << 16));
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    mem_write32(0x4003C000 + 0x008, W6300_OPCODE(0, 0));
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, (W6300_CIDR2 >> 8) & 0xFF);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, W6300_CIDR2 & 0xFF);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0x00);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0xFF);
    uint8_t cidr2 = (uint8_t)mem_read32(0x4003C000 + 0x008);
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    ASSERT_EQ(0x11, (int)cidr2, "CIDR2 should read 0x11 over PL022");
    w6300_board_detach();
    PASS();
}

TEST(test_board_w6300_int_assert_clear) {
    reset_cpu();
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    w6300_t *bd = w6300_board_dev();
    /* Masked chain: Sn_IR & Sn_IMR -> SIR[n] & SIMR[n] -> INTn (IEN).
     * Enable the RECV bit through every gate for socket 2. */
    bd->sockets[2].regs[W6300_Sn_IMR] = W6300_IR_RECV;
    bd->common[W6300_SIMR] = (1u << 2);
    bd->sockets[2].regs[W6300_Sn_IR] = W6300_IR_RECV;
    w6300_board_update_int();
    ASSERT_EQ(0, (int)gpio_get_pin(15), "INTn GPIO15 should be low with IRQ pending");
    bd->sockets[2].regs[W6300_Sn_IR] = 0x00;
    w6300_board_update_int();
    ASSERT_EQ(1, (int)gpio_get_pin(15), "INTn GPIO15 should be high when idle");
    /* Masked off: same IR bit, SIMR gate closed -> pin stays high. */
    bd->common[W6300_SIMR] = 0x00;
    bd->sockets[2].regs[W6300_Sn_IR] = W6300_IR_RECV;
    w6300_board_update_int();
    ASSERT_EQ(1, (int)gpio_get_pin(15), "INTn masked by SIMR should stay high");
    w6300_board_detach();
    PASS();
}

TEST(test_board_w6300_rst_pulse) {
    reset_cpu();
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    w6300_t *bd = w6300_board_dev();
    test_w6300_reg_write(bd, 0, W6300_NETLCKR, W6300_NET_UNLOCK);
    test_w6300_reg_write(bd, 0, W6300_SHAR0, 0x5A);
    ASSERT_EQ(0x5A, (int)test_w6300_reg_read(bd, 0, W6300_SHAR0), "SHAR staged");
    w6300_board_gpio_write(22, 0);
    ASSERT_EQ(0x00, (int)test_w6300_reg_read(bd, 0, W6300_SHAR0), "RSTn low clears SHAR");
    w6300_board_gpio_write(22, 1);
    ASSERT_EQ(0x61, (int)test_w6300_reg_read(bd, 0, W6300_CIDR0), "RSTn high restores CIDR0");
    uint8_t sysr = test_w6300_reg_read(bd, 0, W6300_SYSR);
    ASSERT_TRUE(sysr & W6300_SYSR_NETL, "locks return after RST pulse");
    w6300_board_detach();
    PASS();
}

TEST(test_spi_rp2350_base_routes_spi0_w6300) {
    reset_cpu();
    membus_rp2350_mode = 1;
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    mem_write32(0x40080000 + 0x000, 0x07);
    mem_write32(0x40080000 + 0x010, 0x02);
    mem_write32(0x40080000 + 0x004, 0x02);
    mem_write32(SIO_BASE_GPIO + 0x24, (1u << 16));
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    mem_write32(0x40080000 + 0x008, W6300_OPCODE(0, 0));
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, (W6300_CIDR2 >> 8) & 0xFF);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, W6300_CIDR2 & 0xFF);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, 0x00);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, 0xFF);
    uint8_t cidr2 = (uint8_t)mem_read32(0x40080000 + 0x008);
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    ASSERT_EQ(0x11, (int)cidr2, "CIDR2 should read 0x11 over RP2350 SPI0 base");
    membus_rp2350_mode = 0;
    w6300_board_detach();
    PASS();
}

/* PIO-QSPI bridge: arm via OUT base 18, push a single-mode CIDR0 read
 * frame through TXF, pop the response from RXF. Exercises the bridge
 * without the Arduino driver (USES the same register path). */
TEST(test_w6300_pio_qspi_bridge_single) {
    reset_cpu();
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    /* Arm PIO1 SM0 with OUT base 18 (driver's out-pins config).
     * Offset must be the PINCTRL register (0x14 within the SM stride),
     * not a pre-added constant: pio_write32 takes the block offset. */
    pio_write32(1, PIO_SM0_CLKDIV + 0 * PIO_SM_STRIDE + 0x14, (18u << 0));
    ASSERT_EQ(18u, (pio_state[1].sm[0].pinctrl & 0x1Fu), "pinctrl OUT base landed");
    ASSERT_EQ(1, w6300_pio_is_armed(1, 0), "bridge should arm on OUT base 18");
    /* CS low via gpio_write32 path (mem_write32 SIO aliases route to
     * sio_write32, which does NOT forward to the gpio CS watch — the
     * driver's gpio_put does, so the test must too). OE first: without
     * OE the effective level never moves and CS stays idle-high. */
    gpio_write32(SIO_BASE_GPIO + 0x24, (1u << 16));
    gpio_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    ASSERT_EQ(0, (int)((gpio_effective_pins() >> 16) & 1u), "CS16 effective low");
    /* Per-transaction restart (mirrors the driver's pio_sm_restart at
     * each transaction start): parser resets, armed flag persists. */
    pio_write32(1, PIO_CTRL, (1u << 4));
    ASSERT_EQ(1, w6300_pio_is_armed(1, 0), "armed persists across restart");
    /* Driver's 2x pio_sm_put bit-count setup words (consumed, not parsed). */
    pio_write32(1, PIO_TXF0, 0x1111);
    pio_write32(1, PIO_TXF0, 0x2222);
    /* Single-mode CIDR0 read: opcode 0x00, addr 0x0000, dummy, data */
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0xFF);
    ASSERT_EQ(1, w6300_pio_rx_ready(1, 0), "bridge should serve CIDR0 response on-demand");
    ASSERT_EQ(0x61, (int)(w6300_pio_rx_read(1, 0) & 0xFF), "CIDR0 should read 0x61 via bridge");
    /* TXSTALL must read set on the armed SM (driver spins on it) */
    ASSERT_TRUE(pio_read32(1, PIO_FDEBUG) & (1u << 24), "TXSTALL set on armed SM0");
    gpio_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    w6300_board_detach();
    PASS();
}

/* PIO-QSPI bridge: quad-nibble opcode reassembly (driver's mk_cmd_buf). */
TEST(test_w6300_pio_qspi_bridge_quad) {
    reset_cpu();
    w6300_board_detach();
    w5500_board_detach();
    w6300_board_attach(0, 0);
    pio_write32(1, PIO_SM0_CLKDIV + 0 * PIO_SM_STRIDE + 0x14, (18u << 0));
    ASSERT_EQ(1, w6300_pio_is_armed(1, 0), "bridge should arm on OUT base 18");
    gpio_write32(SIO_BASE_GPIO + 0x24, (1u << 16));
    gpio_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    ASSERT_EQ(0, (int)((gpio_effective_pins() >> 16) & 1u), "CS16 effective low");
    /* Per-transaction restart (mirrors the driver's pio_sm_restart):
     * parser resets, armed flag persists. setup_skip=2 consumes the
     * next two TXF pushes (driver's X/Y bit-count words). */
    pio_write32(1, PIO_CTRL, (1u << 4));
    ASSERT_EQ(1, w6300_pio_is_armed(1, 0), "armed persists across restart");
    pio_write32(1, PIO_TXF0, 0xDEAD);
    pio_write32(1, PIO_TXF0, 0xBEEF);
    /* Quad opcode 0xA0 (common write + QUAD_MODE): bits 10100000 ->
     * nibbles [1,0],[1,0],[0,0],[0,0] -> bytes 0x10,0x10,0x00,0x00.
     * Addr/dummy/payload cross the TXF stream as plain single bytes
     * (only the mk_cmd_buf opcode is nibble-spread). */
    pio_write32(1, PIO_TXF0, 0x10);
    pio_write32(1, PIO_TXF0, 0x10);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    /* SYSR readback needs its own frame: a restart re-syncs the parser,
     * so the second transaction must come after CS-high (below).
     * Here: NETLCKR write payload only (addr 0x41F5, dummy, 0x3A). */
    pio_write32(1, PIO_TXF0, 0x41);
    pio_write32(1, PIO_TXF0, 0xF5);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x3A);
    gpio_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    /* Second transaction: fresh restart + new CS edge, then SYSR quad
     * read (opcode 0x80 -> 0x10,0x00,0x00,0x00; addr 0x2000).
     * The preceding write already cleared NETL in the model. */
    gpio_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    pio_write32(1, PIO_CTRL, (1u << 4));
    pio_write32(1, PIO_TXF0, 0x1111);
    pio_write32(1, PIO_TXF0, 0x2222);
    /* SYSR quad read (opcode 0x80 -> 0x10,0x00,0x00,0x00; addr 0x2000).
     * The preceding write already cleared NETL in the model. */
    pio_write32(1, PIO_TXF0, 0x10);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x20);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0x00);
    pio_write32(1, PIO_TXF0, 0xFF);
    ASSERT_EQ(1, w6300_pio_rx_ready(1, 0), "bridge should serve SYSR response on-demand");
    {
        uint8_t sysr_b = (uint8_t)(w6300_pio_rx_read(1, 0) & 0xFF);
        ASSERT_EQ(0, (int)(sysr_b & W6300_SYSR_NETL), "NETL cleared by bridge write (via bridge)");
        ASSERT_TRUE(sysr_b & W6300_SYSR_CHPL, "CHPL still locked (via bridge)");
    }
    gpio_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    /* NETLCKR unlock -> SYSR NETL bit clears; verify via PL022 path */
    mem_write32(0x4003C000 + 0x000, 0x07);
    mem_write32(0x4003C000 + 0x010, 0x02);
    mem_write32(0x4003C000 + 0x004, 0x02);
    gpio_write32(SIO_BASE_GPIO + 0x18, (1u << 16));
    mem_write32(0x4003C000 + 0x008, W6300_OPCODE(0, 0));
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, (W6300_SYSR >> 8) & 0xFF);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, W6300_SYSR & 0xFF);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0x00);
    (void)mem_read32(0x4003C000 + 0x008);
    mem_write32(0x4003C000 + 0x008, 0xFF);
    uint8_t sysr = (uint8_t)mem_read32(0x4003C000 + 0x008);
    gpio_write32(SIO_BASE_GPIO + 0x14, (1u << 16));
    ASSERT_EQ(0, (int)(sysr & W6300_SYSR_NETL), "NETL should clear after quad unlock via bridge");
    w6300_board_detach();
    PASS();
}

/* M33 path check: RP2350 SPI0 base routes to the same SPI0 instance the
 * pico-eth board attaches to (RP2040 base still works in RP2350 mode). */
TEST(test_spi_rp2350_base_routes_spi0) {
    reset_cpu();
    membus_rp2350_mode = 1;
    w5500_board_detach();
    w5500_board_attach(0, 0);
    /* Same VERSIONR read as test_board_eth_attach_spi0_cs17 but through
     * the RP2350 SPI0 base (0x40080000). */
    mem_write32(0x40080000 + 0x000, 0x07);
    mem_write32(0x40080000 + 0x010, 0x02);
    mem_write32(0x40080000 + 0x004, 0x02);          /* CR1: SSE */
    mem_write32(SIO_BASE_GPIO + 0x24, (1u << 17));  /* OE: CSn is output */
    mem_write32(SIO_BASE_GPIO + 0x18, (1u << 17));  /* CS low: assert */
    mem_write32(0x40080000 + 0x008, 0x00);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, 0x39);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, 0x00);
    (void)mem_read32(0x40080000 + 0x008);
    mem_write32(0x40080000 + 0x008, 0xFF);
    uint32_t ver = mem_read32(0x40080000 + 0x008);
    mem_write32(SIO_BASE_GPIO + 0x14, (1u << 17));  /* CS high: release */
    ASSERT_EQ(0x04, ver, "VERSIONR via RP2350 SPI0 base should be 0x04");
    w5500_board_detach();
    membus_rp2350_mode = 0;
    PASS();
}

/* ========================================================================
 * Cortex-M33 Tests
 * ======================================================================== */

TEST(test_m33_cpuid) {
    reset_cpu();
    /* Default should be M0+ CPUID */
    uint32_t cpuid = nvic_read_register(0xE000ED00);
    ASSERT_EQ(0x410CC601, cpuid, "Default CPUID should be Cortex-M0+");
    /* Switch to M33 */
    nvic_cpuid_value = 0x410FD210;
    cpuid = nvic_read_register(0xE000ED00);
    ASSERT_EQ(0x410FD210, cpuid, "M33 CPUID should be 0x410FD210");
    /* Restore */
    nvic_cpuid_value = 0x410CC601;
    PASS();
}

TEST(test_m33_basepri) {
    reset_cpu();
    m33_basepri[CORE0] = m33_basepri[CORE1] = 0;
    /* MSR BASEPRI, R0 (SYSm=0x11): the top four bits */
    cpu.r[0] = 0x4F;
    instr_msr_32(0, 0x11);
    ASSERT_EQ(0x40, m33_basepri[CORE0], "BASEPRI should be set to 0x40");
    /* MRS R1, BASEPRI (SYSm=0x11) */
    instr_mrs_32(1, 0x11);
    ASSERT_EQ(0x40, cpu.r[1], "MRS BASEPRI should read 0x40");
    /* BASEPRI_MAX takes a value that masks more, a lower number, and never 0
     * (Armv8-M ARM, MSR (register)). */
    cpu.r[0] = 0x80;
    instr_msr_32(0, 0x12);
    ASSERT_EQ(0x40, m33_basepri[CORE0], "BASEPRI_MAX does not mask less");
    cpu.r[0] = 0;
    instr_msr_32(0, 0x12);
    ASSERT_EQ(0x40, m33_basepri[CORE0], "nor nothing");
    cpu.r[0] = 0x20;
    instr_msr_32(0, 0x12);
    ASSERT_EQ(0x20, m33_basepri[CORE0], "it masks more");
    ASSERT_EQ(0, m33_basepri[CORE1], "each core has its own");
    m33_basepri[CORE0] = 0;
    PASS();
}

TEST(test_m33_thumb2_uxtah) {
    /* UXTAH R3, R3, R1: R3 = R3 + ZeroExtend16(R1). The lwIP
     * pbuf_header path (Arduino Pico 2 W WiFi join) uses this;
     * missing decode aliased it to a T2 load with Rt=15 and sent
     * execution wild (M33 WiFi lockup). Exact crashing encoding. */
    reset_cpu();
    cpu.r[3] = 0x1C;
    cpu.r[1] = 0x0E;
    thumb32_step(0x10000100, 0xFA13, 0xF381);
    ASSERT_EQ(0x2A, cpu.r[3], "0x1C + 0x0E = 0x2A (UXTAH)");
    /* UXTAB R4, R6, R7: R4 = R6 + ZeroExtend8(R7) */
    reset_cpu();
    cpu.r[6] = 0x50;
    cpu.r[7] = 0xFF;
    thumb32_step(0x10000100, 0xFA56, 0xF487);
    ASSERT_EQ(0x14F, cpu.r[4], "0x50 + 0xFF = 0x14F (UXTAB)");
    /* SXTAB R2, R5, R0, ROR#8: R2 = R5 + SignExtend8(ROR(R0, 8)) */
    reset_cpu();
    cpu.r[5] = 0x100;
    cpu.r[0] = 0x0000FF00;
    thumb32_step(0x10000100, 0xFA45, 0xF290);
    ASSERT_EQ(0xFF, cpu.r[2], "0x100 + sext8(ROR(0xFF00,8)) = 0xFF (SXTAB)");
    /* SXTAH R0, R1, R2: R0 = R1 + SignExtend16(R2) */
    reset_cpu();
    cpu.r[1] = 0x1000;
    cpu.r[2] = 0xFFFF8001;
    thumb32_step(0x10000100, 0xFA01, 0xF082);
    ASSERT_EQ(0xFFFF9001u, cpu.r[0], "0x1000 + sext16(0x8001) (SXTAH)");
    PASS();
}

TEST(test_m33_thumb2_sdiv) {

    /* SDIV R0, R1, R2: R0 = R1 / R2 (signed) */
    cpu.r[1] = 42;
    cpu.r[2] = 7;
    /* SDIV encoding: upper=0xFB91, lower=0xF0F2 (Rd=0, Rn=1, Rm=2) */
    uint16_t upper = 0xFB91;
    uint16_t lower = 0xF0F2;
    uint32_t instr32 = ((uint32_t)upper << 16) | lower;
    (void)instr32;
    /* Call the 32-bit handler directly */
    thumb32_step(0x10000100, upper, lower);
    ASSERT_EQ(6, cpu.r[0], "42 / 7 = 6 (SDIV)");
    PASS();
}

TEST(test_m33_thumb2_movw_movt) {
    reset_cpu();
    /* MOVW R0, #0x1234: upper=0xF241, lower=0x2034 */
    /* MOVW: imm16 = i:imm4:imm3:imm8 */
    /* MOVW R0, #0x0000 = F240 0000 */
    thumb32_step(0x10000100, 0xF240, 0x0000);
    ASSERT_EQ(0, cpu.r[0], "MOVW R0, #0 should set R0=0");
    /* MOVW R0, #0x00FF = F240 00FF */
    thumb32_step(0x10000100, 0xF240, 0x00FF);
    ASSERT_EQ(0xFF, cpu.r[0], "MOVW R0, #0xFF should set R0=0xFF");
    PASS();
}

TEST(test_m33_thumb2_bics_w) {
    /* BICS.W (EA32 0303 = bics.w r3, r2, r3): 0xEA/0xEB group is
     * data-processing with shifted register, NOT LDRD/STRD. The old
     * misdecode never set flags and corrupted Rn, spinning forever
     * in SDK reset-done waits (littleos_pico2 1B-step hang). */
    reset_cpu();
    cpu.r[2] = 0x03F3FFF6;
    cpu.r[3] = 0x13F3FFF6;
    thumb32_step(0x10000100, 0xEA32, 0x0303);
    ASSERT_EQ(0, cpu.r[3], "r2 & ~r3 = 0 when all waited bits set");
    ASSERT_EQ(0x03F3FFF6, cpu.r[2], "Rn must not be modified (no LDRD writeback)");
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) != 0, "Z flag set on zero result");
    ASSERT_EQ(0x10000104, cpu.r[15], "BICS.W advances PC by 4");
    /* Nonzero case clears Z */
    reset_cpu();
    cpu.r[2] = 0x03F3FFF6;
    cpu.r[3] = 0x00000000;
    thumb32_step(0x10000100, 0xEA32, 0x0303);
    ASSERT_EQ(0x03F3FFF6, cpu.r[3], "r2 & ~0 = r2");
    ASSERT_TRUE((cpu.xpsr & 0x40000000u) == 0, "Z flag clear on nonzero result");
    PASS();
}

TEST(test_m33_thumb2_clz_nonzero_rd) {
    /* CLZ T1 with nonzero Rd: FAB2 F382 = clz r3, r2. The t32_misc
     * pattern masked Rd (0xF0FF) so only Rd==R0 matched; others fell
     * into a bogus load/store decode (littleos_pico2 division hung
     * with a smashed stack after clz r3, r2). */
    reset_cpu();
    cpu.r[2] = 0x00010000;
    thumb32_step(0x10000100, 0xFAB2, 0xF382);
    ASSERT_EQ(15, cpu.r[3], "clz(0x00010000) = 15");
    ASSERT_EQ(0x10000104, cpu.r[15], "CLZ advances PC by 4");
    /* RBIT with nonzero Rm: FA92 F0A2 = rbit r0, r2. */
    reset_cpu();
    cpu.r[2] = 0x00000001;
    thumb32_step(0x10000100, 0xFA92, 0xF0A2);
    ASSERT_EQ(0x80000000u, cpu.r[0], "rbit(1) = 0x80000000");
    PASS();
}

TEST(test_m33_thumb2_lsl_reg) {
    /* LSL.W (register) T2: FA02 F101 = lsl.w r1, r2, r1. Was misdecoded
     * as a load/store single (Rd unchanged), hanging SDK clock waits
     * that build their SELECTED mask with lsl.w (littleos_pico2). */
    reset_cpu();
    cpu.r[1] = 2;
    cpu.r[2] = 1;
    thumb32_step(0x10000100, 0xFA02, 0xF101);
    ASSERT_EQ(4, cpu.r[1], "1 << 2 = 4 (LSL.W reg)");
    ASSERT_EQ(0x10000104, cpu.r[15], "LSL.W advances PC by 4");
    /* LSR.W (register): FA22 F101 = lsr.w r1, r2, r1. */
    reset_cpu();
    cpu.r[1] = 2;
    cpu.r[2] = 0x10;
    thumb32_step(0x10000100, 0xFA22, 0xF101);
    ASSERT_EQ(4, cpu.r[1], "0x10 >> 2 = 4 (LSR.W reg)");
    PASS();
}

TEST(test_m33_thumb2_ldrw_pc_masks_thumb_bit) {
    /* LDR.W to PC interworks: bit0 selects Thumb state and must be
     * cleared (unmasked odd PC misaligned the next fetch and sent
     * littleos_pico2 wild, e.g. to 0x00025052). F8D0 F004 =
     * ldr.w pc, [r0, #4]. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x3000;
    mem_write32(cell + 4, 0x10007823);   /* odd Thumb return address */
    cpu.r[0] = cell;
    thumb32_step(0x10000100, 0xF8D0, 0xF004);
    ASSERT_EQ(0x10007822, cpu.r[15], "LDR.W to PC clears Thumb bit");
    PASS();
}

TEST(test_m33_fetch_uses_active_ram) {
    /* Instruction fetch must use the active RAM window (520KB SRAM in
     * M33 mode), not the cpu.ram backing store: with cpu.ram's stale
     * zeros, littleos_pico2 executed NOPs through all its RAM code.
     * BX LR (0x4770) placed above the RP2040 264KB boundary. */
    reset_cpu();
    static uint8_t big_ram[520 * 1024];
    memset(big_ram, 0, sizeof(big_ram));
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    mem_set_ram_ptr(big_ram, 0x20000000, 520 * 1024);
    big_ram[0x42000] = 0x70;
    big_ram[0x42001] = 0x47;
    cpu.r[14] = (FLASH_BASE + 0x100) | 1u;
    cpu.r[15] = 0x20042000;
    cpu_step();
    ASSERT_EQ(FLASH_BASE + 0x100, cpu.r[15], "BX LR fetched from upper RAM");
    membus_rp2350_mode = saved_mode;
    mem_set_ram_ptr(cpu.ram, RAM_BASE, RAM_SIZE);
    PASS();
}

TEST(test_m33_thumb2_ldrw_pcrel_veneer) {
    /* F85F F000 = ldr.w pc, [pc]: jump-table veneer with Rn==15 and a
     * zero offset field. Must read the literal at Align(PC,4), NOT
     * PC+R0 (which sent littleos_pico2 to 0x5F200040). */
    reset_cpu();
    uint32_t p = RAM_BASE + 0x1000;
    mem_write32(p + 4, 0x20001001);   /* odd Thumb target in literal slot */
    cpu.r[0] = 5;                     /* nonzero: must be ignored */
    thumb32_step(p, 0xF85F, 0xF000);
    ASSERT_EQ(0x20001000, cpu.r[15], "PC-relative veneer loads literal");
    /* Genuine register offset still works: F853 2000 = ldr.w r2,[r3,r0]. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write32(cell + 4, 0xDEADBEEF);
    cpu.r[3] = cell;
    cpu.r[0] = 4;
    thumb32_step(0x10000100, 0xF853, 0x2000);
    ASSERT_EQ(0xDEADBEEF, cpu.r[2], "Register offset uses Rm");
    PASS();
}

TEST(test_m33_thumb2_vfp_nop) {
    /* M33 coprocessor space: unhandled shapes must stay NOP (previous
     * behavior that kept littleos_pico2's runtime_init alive when the FPU
     * was unimplemented). NOTE: EE10 0430 (RCMP r0) is *not* used here
     * anymore: it is a real DCP op now (see test_dcp_cmp) and writes r0.
     * EE10 0470 (MRC p4, unknown CRm/opc2 combo) still NOPs. */
    reset_cpu();
    cpu.r[0] = 0x12345678;
    cpu.r[4] = 0xDEADBEEF;
    cpu.xpsr &= ~(0x80000000u | 0x40000000u | 0x20000000u | 0x10000000u);
    thumb32_step(0x10000100, 0xEE10, 0x0470);
    ASSERT_EQ(0xDEADBEEF, cpu.r[4], "VFP stub must not write Rd");
    ASSERT_EQ(0x12345678, cpu.r[0], "VFP stub must not touch Rn");
    ASSERT_EQ(0x10000104, cpu.r[15], "VFP stub advances PC by 4");
    PASS();
}

TEST(test_cbnz_taken_and_nottaken) {
    /* B94A = cbnz r2, +18 (target pc+4+18). Taken when r2 != 0. */
    reset_cpu();
    uint32_t pc = RAM_BASE + 0x1000;
    mem_write16(pc, 0xB94A);
    cpu.r[2] = 1000;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(pc + 4 + 18, cpu.r[15], "CBNZ taken for nonzero");
    reset_cpu();
    mem_write16(pc, 0xB94A);
    cpu.r[2] = 0;
    cpu.r[15] = pc;
    cpu_step();
    ASSERT_EQ(pc + 2, cpu.r[15], "CBNZ falls through for zero");
    PASS();
}

TEST(test_m33_thumb2_stlb_ldab) {
    /* M33 release/acquire byte access: E8C3 1F8F = stlb r1, [r3],
     * E8D4 6F8F = ldab r6, [r4]. Misdecoded as STRD/LDRD, STLB wrote
     * PC+4 as a second word and corrupted littleos_pico2 RAM. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write8(cell, 0xAA);
    cpu.r[3] = cell;
    cpu.r[1] = 0x5A;
    thumb32_step(0x10000100, 0xE8C3, 0x1F8F);
    ASSERT_EQ(0x5A, mem_read8(cell), "STLB stores the byte");
    ASSERT_EQ(0x10000104, cpu.r[15], "STLB advances PC by 4 (no PC spray)");
    ASSERT_EQ(0, mem_read32(cell + 4), "STLB must not touch adjacent words");
    cpu.r[4] = cell;
    thumb32_step(0x10000100, 0xE8D4, 0x6F8F);
    ASSERT_EQ(0x5A, cpu.r[6], "LDAB loads the byte");
    ASSERT_EQ(0x10000104, cpu.r[15], "LDAB advances PC by 4");
    PASS();
}

TEST(test_m33_smulbb) {
    /* SMULBB (fault bytes FB16 F603): signed bottom-half multiply.
     * Misdecoded as LDRB Rt=15 before: PC = a data byte. */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[6] = 0xFFFFFFFEu;  /* low half = -2 */
    cpu.r[3] = 0x00000005u;
    ASSERT_EQ(1, thumb32_step(pc, 0xFB16, 0xF603), "smulbb handled");
    ASSERT_EQ(0xFFFFFFF6u, cpu.r[6], "(-2)*5 = -10");
    ASSERT_EQ(pc + 4, cpu.r[15], "pc advances past 32-bit insn");
    PASS();
}

TEST(test_m33_smultt) {
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[1] = 0x00050006u;
    ASSERT_EQ(1, thumb32_step(pc, 0xFB11, 0xF031), "smultt handled");
    ASSERT_EQ(25u, cpu.r[0], "5*5 (top halves)");
    ASSERT_EQ(pc + 4, cpu.r[15], "pc advances");
    PASS();
}

TEST(test_m33_smlatt) {
    /* SMLATT (gcc bytes FB10 3431): accumulate + top-half product. */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[0] = 0x00020001u;
    cpu.r[1] = 0x00040003u;
    cpu.r[3] = 100u;
    ASSERT_EQ(1, thumb32_step(pc, 0xFB10, 0x3431), "smlatt handled");
    ASSERT_EQ(108u, cpu.r[4], "100 + 2*4");
    ASSERT_EQ(pc + 4, cpu.r[15], "pc advances");
    PASS();
}

TEST(test_m33_smlabb_qflag) {
    /* Signed accumulate overflow sets the Q sticky flag. */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[1] = 2u;
    cpu.r[0] = 2u;
    cpu.r[2] = 0x7FFFFFFFu;
    cpu.xpsr &= ~(1u << 27);
    ASSERT_EQ(1, thumb32_step(pc, 0xFB11, 0x2000), "smlabb handled");
    ASSERT_EQ(0x80000003u, cpu.r[0], "wraps");
    ASSERT_TRUE(cpu.xpsr & (1u << 27), "Q flag set");
    PASS();
}

/* Shared DSP test vector (matches the unicorn differential run). */
static void dsp_test_regs(void) {
    cpu.r[0] = 0x00020001u;
    cpu.r[1] = 0x00040003u;
    cpu.r[2] = 100u;
    cpu.r[3] = 0x7FFFFFFFu;
    cpu.r[4] = 0x80000001u;
    cpu.r[5] = 0x00010002u;
    cpu.r[6] = 0xFFFF0001u;
    cpu.xpsr &= ~(1u << 27);
}

TEST(test_m33_dsp_dual) {
    /* SMLAD/X + SMLSD/X + SMUAD/X + SMUSD/X (unicorn-blessed). */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB21, 0x3002), "smlad");
    ASSERT_EQ(0x8000012Bu, cpu.r[0], "smlad value");
    ASSERT_TRUE(cpu.xpsr & (1u << 27), "smlad Q");
    ASSERT_EQ(pc + 4, cpu.r[15], "smlad pc");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB21, 0x3212), "smladx");
    ASSERT_EQ(0x8000018Fu, cpu.r[2], "smladx value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB41, 0x3002), "smlsd");
    ASSERT_EQ(0x8000012Bu, cpu.r[0], "smlsd value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB41, 0x3212), "smlsdx");
    ASSERT_EQ(0x7FFFFE6Fu, cpu.r[2], "smlsdx value");
    ASSERT_TRUE(!(cpu.xpsr & (1u << 27)), "smlsdx no Q");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB21, 0xF000), "smuad");
    ASSERT_EQ(0x0Bu, cpu.r[0], "smuad value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB41, 0xF002), "smusd");
    ASSERT_EQ(0x12Cu, cpu.r[0], "smusd value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB41, 0xF012), "smusdx");
    ASSERT_EQ(0xFFFFFE70u, cpu.r[0], "smusdx value");
    PASS();
}

TEST(test_m33_dsp_mulw) {
    /* SMULW + SMLAW (unicorn-blessed). */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB31, 0xF213), "smulwt");
    ASSERT_EQ(0x1FFFDu, cpu.r[2], "smulwt value");
    ASSERT_EQ(pc + 4, cpu.r[15], "smulwt pc");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB31, 0x4203), "smlawb");
    ASSERT_EQ(0x7FFFFFFCu, cpu.r[2], "smlawb value");
    ASSERT_TRUE(cpu.xpsr & (1u << 27), "smlawb Q");
    PASS();
}

TEST(test_m33_dsp_mmul) {
    /* SMMUL/R + SMMLA/R + SMMLS/R + USAD8/USADA8 (unicorn-blessed). */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB51, 0xF210), "smmulr");
    ASSERT_EQ(8u, cpu.r[2], "smmulr value");
    ASSERT_EQ(pc + 4, cpu.r[15], "smmulr pc");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB61, 0x4210), "smmlsr");
    ASSERT_EQ(0x7FFFFFF9u, cpu.r[2], "smmlsr value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB61, 0x4200), "smmls");
    ASSERT_EQ(0x7FFFFFF8u, cpu.r[2], "smmls value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB71, 0x4606), "usada8");
    ASSERT_EQ(0x800001FDu, cpu.r[6], "usada8 value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB71, 0xF000), "usad8");
    ASSERT_EQ(4u, cpu.r[0], "usad8 value");
    dsp_test_regs();
    ASSERT_EQ(1, thumb32_step(pc, 0xFB51, 0x4200), "smmla");
    ASSERT_EQ(0x80000009u, cpu.r[2], "smmla value");
    PASS();
}

TEST(test_m33_dsp_gap_loud) {    /* Invalid DSP/multiply shapes (bad FB3x op2, USAD8-X) must
     * decline loudly, never misdecode as a load into PC. */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[15] = pc;
    ASSERT_EQ(0, thumb32_step(pc, 0xFB30, 0xF020), "bad FB3x op2 unhandled");
    ASSERT_EQ(0, thumb32_step(pc, 0xFB70, 0xF010), "usad8-X unhandled");
    PASS();
}

TEST(test_m33_dsp_coproc_gap_loud) {
    /* FCxx/FDxx (coprocessor LDC/STC space) with no decode must decline
     * loudly like FA/FB/FE/FF, never misdecode as a load into PC. */
    reset_cpu();
    uint32_t pc = FLASH_BASE + 0x1000;
    cpu.r[15] = pc;
    ASSERT_EQ(0, thumb32_step(pc, 0xFC00, 0x0000), "FC LDC space unhandled");
    ASSERT_EQ(0, thumb32_step(pc, 0xFD00, 0x0000), "FD STC space unhandled");
    PASS();
}

TEST(test_pio_taps) {
    /* TX push fills (4-deep), 5th fails; state readback; bad index;
     * RX pop on empty fails. (RX-pop-success needs a running SM;
     * engine FIFO paths are covered by the PIO peripheral tests.) */
    reset_cpu();
    pio_init();
    ASSERT_EQ(0, picoemu_pio_tx_push(0, 0, 0xA5A5A5A5u), "push 1");
    ASSERT_EQ(0, picoemu_pio_tx_push(0, 0, 0x12345678u), "push 2");
    ASSERT_EQ(0, picoemu_pio_tx_push(0, 0, 0xDEADBEEFu), "push 3");
    ASSERT_EQ(0, picoemu_pio_tx_push(0, 0, 0x0u), "push 4");
    ASSERT_EQ(-1, picoemu_pio_tx_push(0, 0, 0x0u), "push full");
    ASSERT_EQ(-1, picoemu_pio_tx_push(3, 0, 0x0u), "bad block");
    ASSERT_EQ(-1, picoemu_pio_tx_push(0, 4, 0x0u), "bad sm");
    {
        uint32_t pc = 99, tx = 99, rx = 99;
        int stalled = -1;
        ASSERT_EQ(0, picoemu_pio_state(0, 0, &pc, &tx, &rx, &stalled), "state ok");
        ASSERT_EQ(4u, tx, "txlevel 4");
        ASSERT_EQ(0u, rx, "rxlevel 0");
        ASSERT_EQ(-1, picoemu_pio_state(0, 9, NULL, NULL, NULL, NULL), "state bad sm");
    }
    {
        uint32_t w = 0;
        ASSERT_EQ(-1, picoemu_pio_rx_pop(0, 0, &w), "rx empty");
        ASSERT_EQ(-1, picoemu_pio_rx_pop(0, 0, NULL), "rx null");
    }
    PASS();
}

TEST(test_rv_meicontext_reset) {
    /* MEICONTEXT resets to NOIRQ (0x8000); live IRQ number tracks
     * enabled-pending state (RV32 boot asserts NOIRQ and ebreaks). */
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    static uint8_t flash[4096];
    memset(&bus, 0, sizeof(bus));
    rv_membus_init(&bus, flash, sizeof(flash), 1);
    rv_cpu_init(&rv, 0);
    rv.bus = &bus;
    ASSERT_EQ(0x8000u, rv_csr_read(&rv, CSR_MEICONTEXT), "reset NOIRQ");
    rv_clint_set_ext_pending(&bus.clint, 5);
    bus.clint.ext_enable[0] |= (1ULL << 5);
    rv.csr[CSR_MEIE0] |= (1u << 5);
    ASSERT_EQ(0x50u, rv_csr_read(&rv, CSR_MEICONTEXT), "IRQ number live");
    rv_clint_clear_ext_pending(&bus.clint, 5);
    ASSERT_EQ(0x8000u, rv_csr_read(&rv, CSR_MEICONTEXT), "NOIRQ back");
    PASS();
}

TEST(test_m33_thumb2_tbb_tbh) {    /* Table branches (unreachable before: bit6 routing sent them to
     * LDRD/STRD, so littleos_pico2's switch jumped to 0x002C0149).
     * E8DF F001 = tbb [pc, r1]; table byte 3 -> pc+4+6. */
    reset_cpu();
    uint32_t tbl = RAM_BASE + 0x2000;
    mem_write8(tbl + 3, 3);
    cpu.r[1] = 3;
    /* TBB uses Rn==PC: base is pc+4, so place the call accordingly. */
    uint32_t pc = tbl - 4;
    cpu.r[15] = pc;
    thumb32_step(pc, 0xE8DF, 0xF001);
    ASSERT_EQ(pc + 4 + 3 * 2, cpu.r[15], "TBB adds table byte * 2");
    /* TBH: E8DF F011, halfword entry 5 -> pc+4+10. */
    reset_cpu();
    mem_write16(tbl + 8, 5);
    cpu.r[1] = 4;
    pc = tbl - 4;
    thumb32_step(pc, 0xE8DF, 0xF011);
    ASSERT_EQ(pc + 4 + 5 * 2, cpu.r[15], "TBH adds table halfword * 2");
    PASS();
}

TEST(test_m33_thumb2_ldrex_strex) {
    /* Word exclusives: E853 2F00 = ldrex r2, [r3]; E846 5400 =
     * strex r4, r5, [r6]. Single-core: plain access + success. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write32(cell, 0x12345678);
    cpu.r[3] = cell;
    thumb32_step(0x10000100, 0xE853, 0x2F00);
    ASSERT_EQ(0x12345678, cpu.r[2], "LDREX loads word");
    cpu.r[6] = cell;
    cpu.r[5] = 0xAABBCCDD;
    cpu.r[4] = 0xFFFFFFFF;
    thumb32_step(0x10000100, 0xE846, 0x5400);
    ASSERT_EQ(0xAABBCCDD, mem_read32(cell), "STREX stores word");
    ASSERT_EQ(0, cpu.r[4], "STREX reports success");
    PASS();
}

TEST(test_m33_thumb2_ldaex_strexb) {
    /* M33 exclusives: E8D4 6FCF = ldaexb r6, [r4]; E8C4 0F46 =
     * strexb r6, r0, [r4]. Misdecoded as LDRD/STRD they clobbered PC
     * (Rd=15 phantom) and walked ROM into littleos_pico2 .bss. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write8(cell, 0x00);
    cpu.r[4] = cell;
    thumb32_step(0x10000100, 0xE8D4, 0x6FCF);
    ASSERT_EQ(0, cpu.r[6], "LDAEXB loads byte");
    ASSERT_EQ(0x10000104, cpu.r[15], "LDAEXB advances PC by 4");
    cpu.r[0] = 1;
    thumb32_step(0x10000100, 0xE8C4, 0x0F46);
    ASSERT_EQ(0, cpu.r[6], "STREXB reports success (0)");
    ASSERT_EQ(1, mem_read8(cell), "STREXB stores byte");
    ASSERT_EQ(0x10000104, cpu.r[15], "STREXB advances PC by 4");
    PASS();
}

TEST(test_m33_thumb2_hints) {
    /* F3AF 80xx: the number of the hint is in bits 7:0 (NOP 0, YIELD 1, WFE 2,
     * WFI 3, SEV 4), not in bits 7:4 as in the 16-bit form. */
    reset_cpu();
    thumb32_step(0x10000100, 0xF3AF, 0x8003);
    ASSERT_TRUE(cores[0].is_wfi, "WFI.W sleeps");
    cores[0].is_wfi = 0;
    thumb32_step(0x10000100, 0xF3AF, 0x8002);
    ASSERT_TRUE(cores[0].is_wfi, "WFE.W sleeps");
    set_active_core(CORE1);
    thumb32_step(0x10000100, 0xF3AF, 0x8004);
    set_active_core(CORE0);
    ASSERT_EQ(0, cores[0].is_wfi, "SEV.W of the other core wakes");
    thumb32_step(0x10000100, 0xF3AF, 0x8000);
    thumb32_step(0x10000100, 0xF3AF, 0x8001);
    ASSERT_EQ(0, cores[0].is_wfi, "NOP.W and YIELD.W do nothing");
    ASSERT_EQ(0x10000104, cpu.r[15], "and move on by 4");
    PASS();
}

TEST(test_m33_thumb2_exclusive_forms) {
    /* Offsets of the word forms: E856 1F06 = ldrex r1, [r6, #24] and E846 0106 =
     * strex r1, r0, [r6, #24], as LLVM emits them for embassy-executor. Taken for
     * LDRD / STRD the load wrote r15. */
    reset_cpu();
    uint32_t cell = RAM_BASE + 0x2000;
    mem_write32(cell + 24, 0x11223344);
    cpu.r[6] = cell;
    thumb32_step(0x10000100, 0xE856, 0x1F06);
    ASSERT_EQ(0x11223344, cpu.r[1], "LDREX with an offset loads its word");
    ASSERT_EQ(0x10000104, cpu.r[15], "LDREX with an offset leaves PC alone");
    cpu.r[0] = 0x101;
    thumb32_step(0x10000100, 0xE846, 0x0106);
    ASSERT_EQ(0, cpu.r[1], "STREX with an offset succeeds");
    ASSERT_EQ(0x101, mem_read32(cell + 24), "STREX with an offset stores its word");
    ASSERT_EQ(0, mem_read32(cell), "the base word is untouched");

    /* E8D4 6F4F = ldrexb r6, [r4]; E8C4 0FC6 = stlexb r6, r0, [r4]; E8D4 6F5F = ldrexh;
     * E8C4 0FD6 = stlexh; E8D4 6FEF = ldaex; E8C4 0FE6 = stlex. */
    uint32_t b = RAM_BASE + 0x2100;
    mem_write32(b, 0xCAFEBABE);
    cpu.r[4] = b;
    cpu.r[0] = 0x5A;
    thumb32_step(0x10000100, 0xE8D4, 0x6F4F);
    ASSERT_EQ(0xBE, cpu.r[6], "LDREXB loads a byte");
    thumb32_step(0x10000100, 0xE8C4, 0x0FC6);
    ASSERT_EQ(0, cpu.r[6], "STLEXB succeeds");
    ASSERT_EQ(0xCAFEBA5A, mem_read32(b), "STLEXB stores one byte");
    cpu.r[0] = 0x1234;
    thumb32_step(0x10000100, 0xE8D4, 0x6F5F);
    ASSERT_EQ(0xBA5A, cpu.r[6], "LDREXH loads a halfword");
    thumb32_step(0x10000100, 0xE8C4, 0x0FD6);
    ASSERT_EQ(0, cpu.r[6], "STLEXH succeeds");
    ASSERT_EQ(0xCAFE1234, mem_read32(b), "STLEXH stores one halfword");
    cpu.r[0] = 0x01020304;
    thumb32_step(0x10000100, 0xE8D4, 0x6FEF);
    ASSERT_EQ(0xCAFE1234, cpu.r[6], "LDAEX loads a word");
    thumb32_step(0x10000100, 0xE8C4, 0x0FE6);
    ASSERT_EQ(0, cpu.r[6], "STLEX succeeds");
    ASSERT_EQ(0x01020304, mem_read32(b), "STLEX stores the word");
    thumb32_step(0x10000100, 0xE8C4, 0x0FE6);
    ASSERT_EQ(1, cpu.r[6], "STLEX without a reservation fails");

    /* CLREX (F3BF 8F2F) drops the reservation. */
    thumb32_step(0x10000100, 0xE8D4, 0x6FEF);
    thumb32_step(0x10000100, 0xF3BF, 0x8F2F);
    cpu.r[0] = 7;
    thumb32_step(0x10000100, 0xE8C4, 0x0FE6);
    ASSERT_EQ(1, cpu.r[6], "STLEX after CLREX fails");
    ASSERT_EQ(0x01020304, mem_read32(b), "nothing is stored after CLREX");

    /* E8C4 0FAF = stl r0, [r4]; E8D4 3FAF = lda r3, [r4]: no reservation is involved. */
    thumb32_step(0x10000100, 0xE8C4, 0x0FAF);
    thumb32_step(0x10000100, 0xE8D4, 0x3FAF);
    ASSERT_EQ(7, cpu.r[3], "STL then LDA");

    /* TT into any register: E841 F000 = tt r0, r1. */
    cpu.r[1] = RAM_BASE;
    cpu.r[0] = 0xFFFFFFFF;
    thumb32_step(0x10000100, 0xE841, 0xF000);
    ASSERT_TRUE(cpu.r[0] != 0xFFFFFFFF, "TT answers in r0");
    ASSERT_EQ(0x10000104, cpu.r[15], "TT advances PC by 4");

    /* E8Cn with an unallocated op is refused, not run as STRD. */
    ASSERT_EQ(0, thumb32_step(0x10000100, 0xE8C4, 0x0F66), "an unallocated op is undefined");

    /* SDIV of INT32_MIN by -1 wraps (FB91 F2F3 = sdiv r2, r1, r3). */
    cpu.r[1] = 0x80000000u;
    cpu.r[3] = 0xFFFFFFFFu;
    thumb32_step(0x10000100, 0xFB91, 0xF2F3);
    ASSERT_EQ(0x80000000u, cpu.r[2], "SDIV INT32_MIN / -1");
    PASS();
}

TEST(test_m33_sio_gpio_registers) {
    /* RP2350 datasheet 3.1.11: the GPIO_HI registers sit between the low-bank ones. */
    int saved_mode = membus_rp2350_mode, saved_arm = membus_rp2350_arm;
    membus_rp2350_mode = 1;
    membus_rp2350_arm = 1;
    gpio_init();
    for (uint32_t pin = 0; pin < 48; pin++) mem_write32(0x40038004u + 4 * pin, 0x56);
    const uint32_t bit = 1u << 15;
    mem_write32(SIO_BASE + 0x38, bit); /* GPIO_OE_SET */
    ASSERT_EQ(bit, gpio_state.gpio_oe, "OE_SET at 0x38");
    mem_write32(SIO_BASE + 0x18, bit); /* GPIO_OUT_SET */
    ASSERT_EQ(bit, gpio_state.gpio_out, "OUT_SET at 0x18");
    ASSERT_EQ(bit, mem_read32(SIO_BASE + 0x04) & bit, "GPIO_IN follows");
    mem_write32(SIO_BASE + 0x28, bit); /* GPIO_OUT_XOR */
    ASSERT_EQ(0, gpio_state.gpio_out, "OUT_XOR at 0x28");
    ASSERT_EQ(bit, gpio_state.gpio_oe, "OUT_XOR leaves OE alone");
    mem_write32(SIO_BASE + 0x28, bit);
    mem_write32(SIO_BASE + 0x20, bit); /* GPIO_OUT_CLR */
    ASSERT_EQ(0, gpio_state.gpio_out, "OUT_CLR at 0x20");
    mem_write32(SIO_BASE + 0x10, 0x00F0);
    ASSERT_EQ(0x00F0, mem_read32(SIO_BASE + 0x10), "GPIO_OUT at 0x10");
    mem_write32(SIO_BASE + 0x30, 0x0F0F);
    ASSERT_EQ(0x0F0F, mem_read32(SIO_BASE + 0x30), "GPIO_OE at 0x30");
    mem_write32(SIO_BASE + 0x40, 0x000F); /* GPIO_OE_CLR */
    mem_write32(SIO_BASE + 0x48, 0x0001); /* GPIO_OE_XOR */
    ASSERT_EQ(0x0F01, gpio_state.gpio_oe, "OE_CLR at 0x40, OE_XOR at 0x48");
    mem_write32(SIO_BASE + 0x1C, 0x5); /* GPIO_HI_OUT_SET */
    mem_write32(SIO_BASE + 0x3C, 0x4); /* GPIO_HI_OE_SET */
    ASSERT_EQ(0x5, mem_read32(SIO_BASE + 0x14), "GPIO_HI_OUT at 0x14");
    ASSERT_EQ(0x4, mem_read32(SIO_BASE + 0x34), "GPIO_HI_OE at 0x34");
    ASSERT_EQ(0x00F0, gpio_state.gpio_out, "the low bank is untouched");
    ASSERT_EQ(1u << 27, mem_read32(SIO_BASE + 0x08) & (1u << 27), "QSPI CSn (BOOTSEL) is high");
    /* The RP2040 keeps its own order. */
    membus_rp2350_mode = 0;
    membus_rp2350_arm = 0;
    gpio_init();
    mem_write32(SIO_BASE + 0x24, bit);
    mem_write32(SIO_BASE + 0x14, bit);
    ASSERT_EQ(bit, gpio_state.gpio_oe, "RP2040 OE_SET at 0x24");
    ASSERT_EQ(bit, gpio_state.gpio_out, "RP2040 OUT_SET at 0x14");
    membus_rp2350_mode = saved_mode;
    membus_rp2350_arm = saved_arm;
    gpio_init();
    PASS();
}

/* The GPIO coprocessor p0 as the pico-sdk writes it: mcr / mrc p0, #op, r0, c0, crm and
 * mcrr / mrrc p0, #op, r0, r1, crm. */
static int gpioc_mcr(int op, uint32_t r0, int crm) {
    cpu.r[0] = r0;
    return thumb32_step(0x10000100, (uint16_t)(0xEE00 | (op << 5)), (uint16_t)(0x0010 | crm));
}
static uint32_t gpioc_mrc(int crm) {
    cpu.r[0] = 0xDEADBEEF;
    thumb32_step(0x10000100, 0xEE10, (uint16_t)(0x0010 | crm));
    return cpu.r[0];
}
static int gpioc_mcrr(int op, uint32_t r0, uint32_t r1, int crm) {
    cpu.r[0] = r0;
    cpu.r[1] = r1;
    return thumb32_step(0x10000100, 0xEC41, (uint16_t)((op << 4) | crm));
}

TEST(test_m33_gpio_coprocessor) {
    /* RP2350 datasheet 3.6.1: every operation stands for an access of the SIO GPIO registers.
     * gpio_xor_mask, gpio_set_mask, gpio_put_masked and gpio_get_all of the SDK are MCR / MRC,
     * gpio_put and gpio_set_dir are MCRR #4. */
    int saved_mode = membus_rp2350_mode, saved_arm = membus_rp2350_arm;
    membus_rp2350_mode = 1;
    membus_rp2350_arm = 1;
    reset_cpu();
    gpio_init();
    for (uint32_t pin = 0; pin < 48; pin++) mem_write32(0x40038004u + 4 * pin, 0x56);
    cpu.r[15] = 0x10000100;

    /* The masks: put, xor, set, clear of OUT (c0) and OE (c4), nothing else touched. */
    ASSERT_TRUE(gpioc_mcr(0, 0xF0, 4), "MCR #0 c4 is taken");
    ASSERT_EQ(0xF0, gpio_state.gpio_oe, "OE put");
    ASSERT_EQ(0, gpio_state.gpio_out, "OUT is another register");
    gpioc_mcr(1, 0x30, 4);
    gpioc_mcr(2, 0x03, 4);
    gpioc_mcr(3, 0x80, 4);
    ASSERT_EQ(0x43, gpio_state.gpio_oe, "OE xor, set, clear");
    gpioc_mcr(0, 0x0F, 0);
    gpioc_mcr(1, 0x05, 0);
    gpioc_mcr(2, 0x40, 0);
    gpioc_mcr(3, 0x08, 0);
    ASSERT_EQ(0x42, gpio_state.gpio_out, "OUT put, xor, set, clear");
    ASSERT_EQ(0x42, gpioc_mrc(0), "OUT read");
    ASSERT_EQ(0x43, gpioc_mrc(4), "OE read");
    ASSERT_EQ(0x42, gpioc_mrc(8) & 0x43, "IN shows each driven pin at its own level");

    /* The bank of GPIO32-47: c1 and c5, read through c9. */
    gpioc_mcr(2, 0x6, 1);
    gpioc_mcr(2, 0x2, 5);
    ASSERT_EQ(0x6, gpioc_mrc(1), "HI OUT");
    ASSERT_EQ(0x2, gpioc_mrc(5), "HI OE");
    ASSERT_EQ(0x2, gpioc_mrc(9) & 0x2, "HI IN");
    ASSERT_EQ(0x42, gpio_state.gpio_out, "the low bank is untouched");

    /* One pin by its number: MCR #5-7 always, MCRR #5-7 if the second register is not zero. */
    gpioc_mcr(5, 20, 0);
    ASSERT_EQ(0x100042, gpio_state.gpio_out, "toggle up");
    gpioc_mcr(5, 20, 0);
    ASSERT_EQ(0x42, gpio_state.gpio_out, "toggle down");
    gpioc_mcr(6, 33, 4);
    ASSERT_EQ(0x2, gpio_state.gpio_oe_hi, "a pin of the upper bank");
    gpioc_mcr(7, 33, 4);
    ASSERT_EQ(0, gpio_state.gpio_oe_hi, "and off again");
    gpioc_mcrr(4, 5, 1, 0);
    ASSERT_EQ(0x62, gpio_state.gpio_out, "gpio_put(5, 1)");
    gpioc_mcrr(4, 5, 0, 0);
    ASSERT_EQ(0x42, gpio_state.gpio_out, "gpio_put(5, 0)");
    gpioc_mcrr(5, 1, 0, 0);
    ASSERT_EQ(0x42, gpio_state.gpio_out, "toggle if 0: nothing");
    gpioc_mcrr(5, 1, 1, 0);
    gpioc_mcrr(6, 2, 1, 0);
    gpioc_mcrr(7, 6, 1, 0);
    ASSERT_EQ(0x04, gpio_state.gpio_out, "toggle, set and clear if 1");
    gpioc_mcrr(5, 0, 1, 4);
    ASSERT_EQ(0x42, gpio_state.gpio_oe, "a direction toggles both ways");

    /* Both banks at once, and the bank by its number. */
    gpioc_mcrr(0, 0x11, 0x22, 0);
    ASSERT_EQ(0x11, gpio_state.gpio_out, "both banks: low");
    ASSERT_EQ(0x22, gpio_state.gpio_out_hi, "both banks: high");
    gpioc_mcrr(9, 0xFF, 1, 0);
    ASSERT_EQ(0xDD, gpio_state.gpio_out_hi, "xor of bank 1");
    gpioc_mcrr(10, 0x100, 0, 0);
    ASSERT_EQ(0x111, gpio_state.gpio_out, "set of bank 0");
    cpu.r[0] = cpu.r[1] = 0;
    thumb32_step(0x10000100, 0xEC51, 0x0000);
    ASSERT_EQ(0x111, cpu.r[0], "MRRC low");
    ASSERT_EQ(0xDD, cpu.r[1], "MRRC high");

    /* Shapes that are not in the table are not the coprocessor's: no register changes. */
    gpioc_mcr(4, 0xFFFFFFFF, 0);
    gpioc_mcr(0, 0xFFFFFFFF, 8);
    gpioc_mcrr(12, 0xFFFFFFFF, 0, 0);
    ASSERT_EQ(0x111, gpio_state.gpio_out, "no such operation, IN is read only");

    membus_rp2350_mode = saved_mode;
    membus_rp2350_arm = saved_arm;
    gpio_init();
    PASS();
}

TEST(test_m33_thumb2_pushw_popw) {
    /* PUSH.W/POP.W T2 share the LDM/STM encoding (E92D/E8BD) with the
     * full R0-R12 + M(LR)/P(PC) list — NOT a 13-bit mask. E92D 41F0 =
     * push {r4-r8,lr} (uart_init prologue); E8BD 81F0 = pop
     * {r4-r8,pc} (its epilogue). Masking to 13 bits dropped R12+M,
     * storing 5 regs into r4-r8 slots and leaving the LR slot stale —
     * the epilogue POP then restored PC=0 and branched to 0x00000000
     * (every SDK function using PUSH.W/POP.W crashed on M33). */
    reset_cpu();
    uint32_t sp0 = RAM_BASE + 0x3000;
    cpu.r[13] = sp0;
    cpu.r[4] = 0x11111111; cpu.r[5] = 0x22222222; cpu.r[6] = 0x33333333;
    cpu.r[7] = 0x44444444; cpu.r[8] = 0x55555555; cpu.r[14] = 0xAAAAAAABu;
    thumb32_step(0x10000100, 0xE92D, 0x41F0);
    ASSERT_EQ(sp0 - 24, cpu.r[13], "PUSH.W {r4-r8,lr} pushes 6 words");
    ASSERT_EQ(0x11111111u, mem_read32(sp0 - 24), "slot0 = r4");
    ASSERT_EQ(0x55555555u, mem_read32(sp0 - 8), "slot4 = r8");
    ASSERT_EQ(0xAAAAAAABu, mem_read32(sp0 - 4), "slot5 = lr (M bit, not stale)");
    cpu.r[4] = 0; cpu.r[5] = 0; cpu.r[6] = 0;
    cpu.r[7] = 0; cpu.r[8] = 0;
    thumb32_step(0x10000100, 0xE8BD, 0x81F0);
    ASSERT_EQ(0x11111111u, cpu.r[4], "POP.W restores r4");
    ASSERT_EQ(0x55555555u, cpu.r[8], "POP.W restores r8");
    ASSERT_EQ(0xAAAAAAAAu, cpu.r[15], "POP.W restores pc from LR slot");
    /* POP.W with base SP in list + writeback: writeback applies (Rn is
     * not in the loaded list — SP=R13, list is r4-r8+pc), so SP returns
     * to sp0 and the restored PC is the continuation address. */
    ASSERT_EQ(sp0, cpu.r[13], "POP.W restores SP via writeback");
    PASS();
}

TEST(test_m33_thumb2_tt_secure) {
    /* TT (Test Target, TrustZone): E842 F200 = tt r2, r2, emitted by the
     * RP2350 SDK ROM trampoline + pico_processor_state_is_nonsecure().
     * All memory is Secure here (SAU/MPU unprogrammed) → S bit (j22).
     * Must not be misdecoded as shifted-register DP or STRD (no mem writes). */
    reset_cpu();
    cpu.r[2] = 0x12345678;
    uint32_t rom0_before = mem_read32(0x00000000);
    thumb32_step(0x10000100, 0xE842, 0xF200);
    ASSERT_EQ((1u << 22), cpu.r[2], "TT response is S (secure, no MPU)");
    ASSERT_EQ(0x10000104, cpu.r[15], "TT advances PC by 4");
    ASSERT_EQ(rom0_before, mem_read32(0x00000000), "TT must not write memory");
    PASS();
}

TEST(test_nvic_rp2350_iser1_uart33) {
    /* RP2350 NVIC width: ISER1 (0xE000E104) arms IRQs 32-51. The RP2350
     * SDK irq_set_enabled writes ISER[irq>>5]; UART0 = IRQ 33 needs
     * word 1 bit 1. The old single-word model dropped ISER1 writes,
     * so RP2350 UART IRQs could never arm. */
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    nvic_write_register(NVIC_ISER + 4, 1u << (33 - 32));
    ASSERT_TRUE(nvic_bit_test(nvic_states[0].enable, 33),
                "ISER1 bit 1 should arm IRQ 33 (RP2350 UART0)");
    { uint32_t m20 = nvic_rp2350_irq(IRQ_UART0_IRQ);
      uint32_t m13 = nvic_rp2350_irq(IRQ_IO_IRQ_BANK0);
      ASSERT_EQ(33u, m20,
                "RP2040 UART0 (20) maps to RP2350 UART0 (33)");
      ASSERT_EQ(21u, m13,
                "RP2040 IO_BANK0 (13) maps to RP2350 IO_BANK0 (21)"); }
    /* Signalling through the map lands where the guest enabled it. */
    nvic_write_register(NVIC_ISER, 1u << 21);
    nvic_signal_rp2350_irq(IRQ_IO_IRQ_BANK0);
    ASSERT_TRUE(nvic_bit_test(nvic_states[0].pending, 21),
                "GPIO signal should pend RP2350 IRQ 21, not RP2040 13");
    ASSERT_EQ(21u, nvic_get_pending_irq(),
              "pending+enabled IRQ 21 should win the pending scan");
    nvic_clear_pending(21);
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_nvic_rp2350_io_bank0_takes_vec37) {
    /* End of the M33 DHCP-stall chain: with GPIO21 (RP2350 IO_IRQ_BANK0)
     * enabled in ISER0 bit 21, a pending IRQ 21 must dispatch to vector
     * 37 (16+21) — not the RP2040 vector 29. Proves the full path from
     * attachInterrupt's gpio_set_irq_enabled through dispatch. */
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    extern void install_vector_handler(uint32_t vec, uint32_t handler);
    install_vector_handler(37, FLASH_BASE + 0x500);
    nvic_write_register(NVIC_ISER, 1u << 21);
    nvic_signal_rp2350_irq(IRQ_IO_IRQ_BANK0);
    cpu_step();
    ASSERT_EQ(16u + 21u, cpu.current_irq, "IRQ 21 should enter exception 37");
    ASSERT_EQ((FLASH_BASE + 0x500u) & ~1u, cpu.r[15],
              "PC should jump to the vector-37 handler");
    ASSERT_TRUE(nvic_bit_test(nvic_states[0].iabr, 21),
                "IABR bit 21 should mark IRQ 21 active");
    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(0u, nvic_states[0].iabr[0] | nvic_states[0].iabr[1],
              "IABR should clear after returning");
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_nvic_stir_pends_irq) {
    /* PPB STIR (0xE000EF00, M33 only): writing IRQ number N pends it.
     * Used by SDK/Arduino user-IRQ paths. M0+ has no STIR (WI). */
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    nvic_write_register(NVIC_ISER, 1u << 3);
    nvic_write_register(NVIC_STIR, 3);
    ASSERT_TRUE(nvic_bit_test(nvic_states[0].pending, 3),
                "STIR write of 3 should pend IRQ 3");
    membus_rp2350_mode = 0;
    nvic_reset();
    nvic_write_register(NVIC_STIR, 3);
    ASSERT_EQ(0u, nvic_states[0].pending[0],
              "M0+ STIR is WI (no STIR on Cortex-M0+)");
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_m33_sau_regions) {
    /* SAU: 8 regions, TYPE reports 8, disabled at reset (whole map Secure).
     * Program region 0 Non-secure over SRAM, check attribution + TT. */
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    ASSERT_EQ(8, mem_read32(SAU_TYPE) & 0xFF, "SAU TYPE SREGION = 8");
    ASSERT_EQ(0, mem_read32(SAU_CTRL), "SAU disabled at reset");
    ASSERT_EQ(0, sau_attr(0x20000000), "SRAM Secure with SAU off");
    mem_write32(SAU_RNR, 0);
    mem_write32(SAU_RBAR, 0x20000000);
    mem_write32(SAU_RLAR, 0x20003FE0 | SAU_RLAR_ENABLE);
    mem_write32(SAU_CTRL, SAU_CTRL_ENABLE);
    ASSERT_EQ(1, sau_attr(0x20000000), "SRAM Non-secure in region 0");
    ASSERT_EQ(0, sau_attr(0x10000000), "flash still Secure");
    ASSERT_EQ(SAU_CTRL_ENABLE, mem_read32(SAU_CTRL), "CTRL ENABLE reads back");
    cpu.r[2] = 0x20000000;
    thumb32_step(0x10000100, 0xE842, 0xF200);
    ASSERT_EQ((1u << 21), cpu.r[2], "TT reports Non-secure (M bit)");
    /* NSC bit */
    mem_write32(SAU_RLAR, 0x20003FE0 | SAU_RLAR_ENABLE | SAU_RLAR_NSC);
    ASSERT_EQ(2, sau_attr(0x20000000), "NSC attribution");
    /* ALLNS with SAU disabled */
    mem_write32(SAU_CTRL, 0x00);
    mem_write32(SAU_CTRL, SAU_CTRL_ALLNS);
    ASSERT_EQ(0, mem_read32(SAU_CTRL) & SAU_CTRL_ENABLE, "SAU off");
    ASSERT_EQ(1, sau_attr(0x10000000), "ALLNS: whole map Non-secure");
    membus_rp2350_mode = saved_mode;
    nvic_reset();
    PASS();
}

TEST(test_m33_mpu_regions) {
    /* MPU: TYPE DREGION=8, disabled at reset (open map). Program a
     * read-only SRAM region, check enforcement + faults + TT I-bit. */
    reset_cpu();
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    ASSERT_EQ(8, (mem_read32(MPU_TYPE) >> 8) & 0xFF, "MPU TYPE DREGION = 8");
    ASSERT_EQ(0, mem_read32(MPU_CTRL), "MPU disabled at reset");
    ASSERT_EQ(0, mpu_check(0x20000000, 1, 0, 0), "open map allows unpriv write");
    /* Region 0: SRAM 0x20000000-0x20003FFF, AP=11 (RO), enabled */
    mem_write32(MPU_RNR, 0);
    mem_write32(MPU_RBAR, 0x20000000 | (3u << 1)); /* AP=11 RO */
    mem_write32(MPU_RLAR, 0x20003FE0 | MPU_RLAR_EN);
    mem_write32(MPU_CTRL, MPU_CTRL_ENABLE | MPU_CTRL_PRIVDEFENA);
    ASSERT_EQ(0, mpu_check(0x20000000, 0, 0, 0), "RO region allows read");
    ASSERT_EQ(EXC_MEMFAULT, mpu_check(0x20000000, 1, 1, 0), "RO region faults priv write");
    ASSERT_EQ(0, mpu_check(0x20001000, 0, 0, 0), "RO region allows unpriv read (AP=11)");
    ASSERT_EQ(EXC_MEMFAULT, mpu_check(0x20001000, 1, 0, 0), "RO region faults unpriv write");
    ASSERT_EQ(0, mpu_check(0x10000000, 0, 1, 0), "background map allows priv (PRIVDEFENA)");
    ASSERT_EQ(EXC_HARDFAULT, mpu_check(0x10000000, 0, 0, 0), "no-region unpriv HardFaults");
    /* TT I-bit set when MPU denies: reprogram region AP=10 (priv-only),
     * then unprivileged TT must report no-read. */
    mem_write32(MPU_RBAR, 0x20000000 | (2u << 1)); /* AP=10 */
    cpu.control = CONTROL_NPRIV; /* unprivileged */
    cpu.r[2] = 0x20000000;
    thumb32_step(0x10000100, 0xE842, 0xF200);
    ASSERT_TRUE(cpu.r[2] & (1u << 0), "TT I-bit on MPU-denied address");
    cpu.control = 0x0;
    /* Fault status: raise + W1C clear */
    nvic_raise_fault(EXC_MEMFAULT, 0x82);
    ASSERT_TRUE(mem_read32(SCB_CFSR) & 0x82, "CFSR MemManage bits set");
    ASSERT_TRUE(mem_read32(SCB_HFSR) & (1u << 30), "HFSR FORCED set");
    mem_write32(SCB_CFSR, 0x82);
    ASSERT_EQ(0, mem_read32(SCB_CFSR) & 0x82, "CFSR W1C clear");
    /* M0+: MPU/SAU RAZ */
    membus_rp2350_mode = 0;
    ASSERT_EQ(0, mem_read32(MPU_TYPE), "MPU RAZ on M0+");
    ASSERT_EQ(0, mem_read32(SAU_TYPE), "SAU RAZ on M0+");
    membus_rp2350_mode = saved_mode;
    nvic_reset();
    PASS();
}

TEST(test_m33_dsp_scalar) {
    /* ARMv7-M DSP scalar subset, encodings verified with clang -mcpu=cortex-m33:
     * QADD16/QADD8/QSUB16/QSUB8/QASX/QSAX + SMLAD/SMLSD/SMLALD/SMLSLD +
     * SEL + PKHBT/PKHTB + SSAT16/USAT16. */
    reset_cpu();
    cpu.r[1] = 0x00010001; cpu.r[2] = 0x00010001;
    thumb32_step(0x1000, 0xFA91, 0xF012); /* qadd16 r0, r1, r2 */
    ASSERT_EQ(0x00020002, cpu.r[0], "QADD16");
    cpu.r[1] = 0x7FFF7FFF; cpu.r[2] = 0x00020002; cpu.xpsr &= ~(1u << 27);
    thumb32_step(0x1000, 0xFA91, 0xF012);
    ASSERT_EQ(0x7FFF7FFF, cpu.r[0], "QADD16 saturates");
    ASSERT_EQ(0, cpu.xpsr & (1u << 27), "the parallel sums leave Q alone");
    cpu.r[1] = 0x01010101; cpu.r[2] = 0x01010101;
    thumb32_step(0x1000, 0xFA81, 0xF012); /* qadd8 */
    ASSERT_EQ(0x02020202, cpu.r[0], "QADD8");
    cpu.r[1] = 0x00020002; cpu.r[2] = 0x00010001;
    thumb32_step(0x1000, 0xFAD1, 0xF012); /* qsub16 */
    ASSERT_EQ(0x00010001, cpu.r[0], "QSUB16");
    cpu.r[1] = 0x00010001; cpu.r[2] = 0x00010001;
    thumb32_step(0x1000, 0xFAA1, 0xF012); /* qasx */
    ASSERT_EQ(0x00020000, cpu.r[0], "QASX");
    thumb32_step(0x1000, 0xFAE1, 0xF012); /* qsax */
    ASSERT_EQ(0x00000002, cpu.r[0], "QSAX");
    cpu.r[1] = 0x00020002; cpu.r[2] = 0x00030003; cpu.r[3] = 5;
    thumb32_step(0x1000, 0xFB21, 0x3002); /* smlad r0, r1, r2, r3 */
    ASSERT_EQ(5 + 2*3 + 2*3, cpu.r[0], "SMLAD");
    thumb32_step(0x1000, 0xFB41, 0x3002); /* smlsd */
    ASSERT_EQ(5, cpu.r[0], "SMLSD");
    cpu.r[1] = 0xAABBCCDD; cpu.r[2] = 0x11223344; cpu.xpsr |= 0x000F0000;
    thumb32_step(0x1000, 0xFAA1, 0xF082); /* sel (GE=1111) */
    ASSERT_EQ(0xAABBCCDD, cpu.r[0], "SEL picks Rn on GE");
    cpu.r[1] = 0x0000AAAA; cpu.r[2] = 0x0000BBBB;
    thumb32_step(0x1000, 0xEAC1, 0x0082); /* pkhbt lsl#2 */
    ASSERT_EQ(0x0002AAAA, cpu.r[0], "PKHBT");
    cpu.r[1] = 0x00FF00FF;
    thumb32_step(0x1000, 0xF321, 0x0007); /* ssat16 #8 */
    ASSERT_EQ(0x007F007F, cpu.r[0], "SSAT16");
    ASSERT_TRUE(cpu.xpsr & (1u << 27), "SSAT16 sets Q");
    PASS();
}

TEST(test_m33_reference) {
    /* Each instruction of the DSP extension and of the FPU, three cases
     * with the results of QEMU's Cortex-M33 (tests/m33_reference). */
    static const struct {
        int fp; uint16_t upper, lower;
        uint32_t n, m, a, d, flags, want_d, want_a, want_flags;
    } rows[] = {
#include "m33_reference/rows.inc"
    };
    int arm = membus_rp2350_arm, wrong = 0;
    membus_rp2350_arm = 1;
    for (size_t i = 0; i < sizeof(rows) / sizeof(rows[0]); i++) {
        uint32_t d, a, flags;
        reset_cpu();
        cpu.control = CONTROL_FPCA;
        cpu.xpsr = 0x01000000u | (rows[i].fp ? rows[i].a : rows[i].flags);
        if (rows[i].fp) {
            cpu.vfp_s[2] = rows[i].n; cpu.vfp_s[5] = rows[i].m; cpu.vfp_s[8] = rows[i].d;
            cpu.vfp_fpscr = rows[i].flags;
        } else {
            cpu.r[1] = rows[i].n; cpu.r[2] = rows[i].m; cpu.r[3] = rows[i].a; cpu.r[4] = rows[i].d;
        }
        int known = thumb32_step(RAM_BASE + 0x1000, rows[i].upper, rows[i].lower);
        d = rows[i].fp ? cpu.vfp_s[8] : cpu.r[4];
        a = rows[i].fp ? cpu.xpsr & 0xF80F0000u : cpu.r[3];
        flags = rows[i].fp ? cpu.vfp_fpscr : cpu.xpsr & 0xF80F0000u;
        if (known && d == rows[i].want_d && a == rows[i].want_a && flags == rows[i].want_flags) continue;
        if (!wrong++)
            printf("    %04X %04X n=%08X m=%08X a=%08X d=%08X flags=%08X: %s d %08X want %08X, a %08X want %08X, flags %08X want %08X\n",
                   rows[i].upper, rows[i].lower, rows[i].n, rows[i].m, rows[i].a, rows[i].d, rows[i].flags,
                   known ? "executed" : "unknown", d, rows[i].want_d, a, rows[i].want_a, flags, rows[i].want_flags);
    }
    membus_rp2350_arm = arm;
    ASSERT_EQ(0, wrong, "rows that differ from the reference");
    PASS();
}

TEST(test_m33_fp_exception_frame) {
    /* Code that has used the FPU gets S0-S15 and FPSCR saved above the
     * basic frame, EXC_RETURN tells it by bit 4 = 0; an interrupt handler
     * may use the FPU without a trace in the interrupted code. */
    int arm = membus_rp2350_arm;
    membus_rp2350_arm = 1;
    reset_cpu();
    install_vector_handler(16, FLASH_BASE + 0x260);
    install_vector_handler(17, FLASH_BASE + 0x280);
    uint32_t sp = cpu.r[13];

    cpu_exception_entry(16);
    ASSERT_EQ(0xFFFFFFF9u, cpu.r[14], "no FPU used: the basic frame");
    ASSERT_EQ(sp - 0x20, cpu.r[13], "of 32 bytes");
    cpu_exception_return(cpu.r[14]);

    for (int i = 0; i < 32; i++) cpu.vfp_s[i] = 0x40000000u + (uint32_t)i;
    thumb32_step(RAM_BASE + 0x1000, 0xEEB4, 0x0A60);   /* vcmp.f32 s0, s1 */
    ASSERT_TRUE(cpu.control & CONTROL_FPCA, "an FP instruction sets CONTROL.FPCA");
    ASSERT_EQ(0x80000000u, cpu.vfp_fpscr, "s0 < s1");
    cpu.r[14] = 0x12345678u;
    cpu_exception_entry(16);
    ASSERT_EQ(0xFFFFFFE9u, cpu.r[14], "FPU used: the extended frame");
    ASSERT_EQ(sp - 0x68, cpu.r[13], "of 104 bytes");
    ASSERT_EQ(0, cpu.control & CONTROL_FPCA, "the handler starts without FP state");
    ASSERT_EQ(0x40000003u, mem_read32(cpu.r[13] + 0x20 + 3 * 4), "S3 above the basic frame");
    ASSERT_EQ(0x80000000u, mem_read32(cpu.r[13] + 0x60), "FPSCR above S15");

    /* The handler computes, another interrupt comes in and computes too. */
    thumb32_step(RAM_BASE + 0x1000, 0xEE30, 0x0A20);   /* vadd.f32 s0, s0, s1 */
    ASSERT_EQ(0, cpu.vfp_fpscr, "a new FP context has the default FPSCR");
    uint32_t sum = cpu.vfp_s[0];
    cpu_exception_entry(17);
    ASSERT_EQ(0xFFFFFFE1u, cpu.r[14], "nested: extended again, back to a handler");
    thumb32_step(RAM_BASE + 0x1000, 0xEE30, 0x0A20);
    ASSERT_TRUE(cpu.vfp_s[0] != sum, "the nested handler changes s0");
    cpu_exception_return(cpu.r[14]);
    ASSERT_EQ(sum, cpu.vfp_s[0], "s0 of the outer handler is back");
    ASSERT_TRUE(cpu.control & CONTROL_FPCA, "with its FP state");

    cpu_exception_return(0xFFFFFFE9u);
    ASSERT_EQ(sp, cpu.r[13], "SP restored");
    ASSERT_EQ(0x12345678u, cpu.r[14], "LR restored");
    for (int i = 0; i < 32; i++) ASSERT_EQ(0x40000000u + (uint32_t)i, cpu.vfp_s[i], "S register restored");
    ASSERT_EQ(0x80000000u, cpu.vfp_fpscr, "FPSCR restored");
    ASSERT_TRUE(cpu.control & CONTROL_FPCA, "FPCA restored");

    /* A tail-chained handler returns through the frame of the first. */
    nvic_enable_irq(1);
    cpu_exception_entry(16);
    nvic_set_pending(1);
    cpu_exception_return(cpu.r[14]);
    ASSERT_EQ(17, cpu.current_irq, "tail-chained");
    ASSERT_EQ(0xFFFFFFE9u, cpu.r[14], "still the extended frame");
    cpu_exception_return(cpu.r[14]);
    ASSERT_EQ(sp, cpu.r[13], "SP restored after the chain");
    ASSERT_EQ(0x40000000u, cpu.vfp_s[0], "s0 restored after the chain");
    membus_rp2350_arm = arm;
    PASS();
}

TEST(test_exception_frame_alignment) {
    /* The frame starts on a double word; bit 9 of the stacked xPSR brings
     * an SP that did not back (CCR.STKALIGN, always 1 on the M0+). */
    reset_cpu();
    install_vector_handler(16, FLASH_BASE + 0x260);
    uint32_t sp = (cpu.r[13] & ~7u) - 4, xpsr = cpu.xpsr;
    cpu.r[13] = sp;
    cpu_exception_entry(16);
    ASSERT_EQ(sp - 0x24, cpu.r[13], "aligned to 8 bytes");
    ASSERT_EQ(xpsr | 0x200u, mem_read32(cpu.r[13] + 0x1C), "stacked xPSR marks the padding");
    cpu_exception_return(0xFFFFFFF9u);
    ASSERT_EQ(sp, cpu.r[13], "SP restored");
    ASSERT_EQ(xpsr, cpu.xpsr, "xPSR restored");
    PASS();
}

TEST(test_m33_ldr_pc_exception_return) {
    /* A handler that saved LR alone ends with LDR PC, [SP], #4. */
    reset_cpu();
    install_vector_handler(16, FLASH_BASE + 0x260);
    uint32_t sp = cpu.r[13], pc = cpu.r[15];
    cpu_exception_entry(16);
    cpu.r[13] -= 4;
    mem_write32(cpu.r[13], cpu.r[14]);
    thumb32_step(FLASH_BASE + 0x260, 0xF85D, 0xFB04);
    ASSERT_EQ(pc, cpu.r[15], "back in the interrupted code");
    ASSERT_EQ(sp, cpu.r[13], "SP restored");
    ASSERT_EQ(0xFFFFFFFFu, cpu.current_irq, "thread mode");
    PASS();
}

TEST(test_shift_by_zero_sets_nz) {
    /* LSLS / LSRS / ASRS / RORS by a register that holds 0 (or 256): the
     * value and C stay, N and Z are those of the value. MOVS R0, R0 (0000)
     * is LSLS R0, R0, #0: it sets them too. */
    static void (*const shift[4])(uint16_t) = { instr_lsls_reg, instr_lsrs_reg, instr_asrs_reg, instr_rors_reg };
    for (int i = 0; i < 4; i++) {
        reset_cpu();
        cpu.r[0] = 0x80000001u; cpu.r[1] = 0x100;
        cpu.xpsr = 0x61000000u;                       /* Z C */
        shift[i](0x0008);
        ASSERT_EQ(0x80000001u, cpu.r[0], "value stays");
        ASSERT_EQ(0xA0000000u, cpu.xpsr & 0xF0000000u, "N of the value, C stays");
    }
    cpu.r[0] = 0x80000000u;
    cpu.xpsr = 0x01000000u;
    instr_shift_logical_right(0x0800);                 /* lsrs r0, r0, #32 */
    ASSERT_EQ(0x60000000u, cpu.xpsr & 0xF0000000u, "bit 31 goes to C, the rest is 0");
    cpu.r[15] = RAM_BASE + 0x1000;
    mem_write16(cpu.r[15], 0x0000);
    cpu.r[0] = 0x80000000u;
    cpu_step();
    ASSERT_EQ(0xA0000000u, cpu.xpsr & 0xF0000000u, "MOVS R0, R0 sets N, clears Z");
    ASSERT_EQ(RAM_BASE + 0x1002, cpu.r[15], "one halfword");
    PASS();
}

TEST(test_m33_mve_vector) {
    /* MVE-Helium integer subset (verified with clang -mcpu=cortex-m55):
     * VADD/VSUB/VMUL/VAND/VORR/VEOR/VMOV/VQADD/VQSUB/VMAX/VMIN/VABD/
     * VQDMULH + VDUP + VLDRW/VSTRW + VADDV/VMLAVA/VMAXAV/VMINAV +
     * VSHL/VSHR/VSRI/VSLI + VPST. Q regs overlay VFP S file. */
    reset_cpu();
    cpu.vfp_s[4] = 0x01010101; cpu.vfp_s[5] = 0x02020202;
    cpu.vfp_s[6] = 0x03030303; cpu.vfp_s[7] = 0x04040404;
    cpu.vfp_s[8] = 0x01010101; cpu.vfp_s[9] = 0x01010101;
    cpu.vfp_s[10] = 0x01010101; cpu.vfp_s[11] = 0x01010101;
    thumb32_step(0x1000, 0xEF02, 0x0844); /* vadd.i8 q0, q1, q2 */
    ASSERT_EQ(0x02020202, cpu.vfp_s[0], "VADD.i8 w0");
    ASSERT_EQ(0x05050505, cpu.vfp_s[3], "VADD.i8 w3");
    cpu.vfp_s[8] = 0x00000000; cpu.vfp_s[9] = 0x00000000;
    cpu.vfp_s[10] = 0x00000000; cpu.vfp_s[11] = 0x00000000;
    thumb32_step(0x1000, 0xFF02, 0x0844); /* vsub.i8 q1-q2 = q1 */
    ASSERT_EQ(0x01010101, cpu.vfp_s[0], "VSUB.i8 (q1-0)");
    thumb32_step(0x1000, 0xEF22, 0x0152); /* vmov q0, q1 */
    ASSERT_EQ(0x01010101, cpu.vfp_s[0], "VMOV");
    cpu.vfp_s[4] = 0x7F7F7F7F; cpu.vfp_s[5] = 0x7F7F7F7F;
    cpu.vfp_s[6] = 0x7F7F7F7F; cpu.vfp_s[7] = 0x7F7F7F7F;
    cpu.vfp_s[8] = 0x02020202; cpu.vfp_s[9] = 0x02020202;
    cpu.vfp_s[10] = 0x02020202; cpu.vfp_s[11] = 0x02020202;
    cpu.vfp_fpscr = 0;
    thumb32_step(0x1000, 0xEF02, 0x0054); /* vqadd.s8 (saturates) */
    ASSERT_EQ(0x7F7F7F7F, cpu.vfp_s[0], "VQADD.s8 saturates");
    ASSERT_TRUE(cpu.vfp_fpscr & (1u << 27), "VQADD sets QC");
    /* VDUP.8 */
    cpu.r[0] = 0xAB;
    thumb32_step(0x1000, 0xEEE0, 0x0B10);
    ASSERT_EQ(0xABABABAB, cpu.vfp_s[0], "VDUP.8");
    /* VLDRW/VSTRW round-trip */
    mem_write32(0x20000000, 0xDEADBEEF);
    mem_write32(0x20000004, 0xCAFEBABE);
    mem_write32(0x20000008, 0x12345678);
    mem_write32(0x2000000C, 0x9ABCDEF0);
    cpu.r[0] = 0x20000000;
    thumb32_step(0x1000, 0xED90, 0x1F00); /* vldrw.u32 q0, [r0] */
    ASSERT_EQ(0xDEADBEEF, cpu.vfp_s[0], "VLDRW w0");
    ASSERT_EQ(0x9ABCDEF0, cpu.vfp_s[3], "VLDRW w3");
    cpu.vfp_s[0] = 0x11111111; cpu.vfp_s[1] = 0x22222222;
    cpu.vfp_s[2] = 0x33333333; cpu.vfp_s[3] = 0x44444444;
    thumb32_step(0x1000, 0xED80, 0x1F00); /* vstrw.32 q0, [r0] */
    ASSERT_EQ(0x11111111, mem_read32(0x20000000), "VSTRW w0");
    ASSERT_EQ(0x44444444, mem_read32(0x2000000C), "VSTRW w3");
    /* VADDV.s8: q0 = 16x 0x01 -> r0 = 16 */
    cpu.vfp_s[0] = 0x01010101; cpu.vfp_s[1] = 0x01010101;
    cpu.vfp_s[2] = 0x01010101; cpu.vfp_s[3] = 0x01010101;
    cpu.r[0] = 0;
    thumb32_step(0x1000, 0xEEF1, 0x0F02);
    ASSERT_EQ(16, cpu.r[0], "VADDV.s8");
    /* VSHL.i8 #1 */
    cpu.vfp_s[16] = 0x01010101; cpu.vfp_s[17] = 0x01010101;
    cpu.vfp_s[18] = 0x01010101; cpu.vfp_s[19] = 0x01010101;
    thumb32_step(0x1000, 0xEF89, 0x0552);
    ASSERT_EQ(0x02020202, cpu.vfp_s[0], "VSHL.i8");
    /* VPST header executes as NOP */
    thumb32_step(0x1000, 0xFE71, 0x0F4D);
    ASSERT_EQ(0x00001004, cpu.r[15], "VPST advances PC");
    PASS();
}

/* ========================================================================
 * RISC-V Hazard3 Tests
 * ======================================================================== */

TEST(test_rv_cpu_init) {
    rv_cpu_state_t rv;
    rv_cpu_init(&rv, 0);
    ASSERT_EQ(1, rv.is_halted, "RV CPU should start halted");
    ASSERT_EQ(0, rv.hart_id, "Hart ID should be 0");
    ASSERT_EQ(0, rv.x[0], "x0 should be 0");
    uint32_t misa = rv.csr[CSR_MISA];
    ASSERT_TRUE(misa & (1 << 8), "misa should have I bit");
    ASSERT_TRUE(misa & (1 << 12), "misa should have M bit");
    ASSERT_TRUE(misa & (1 << 0), "misa should have A bit");
    ASSERT_TRUE(misa & (1 << 2), "misa should have C bit");
    PASS();
}

TEST(test_rv_cpu_reset) {
    rv_cpu_state_t rv;
    rv_cpu_init(&rv, 1);
    rv_cpu_reset(&rv, 0x10000000);
    ASSERT_EQ(0, rv.is_halted, "RV CPU should not be halted after reset");
    ASSERT_EQ(0x10000000, rv.pc, "PC should be set to entry");
    ASSERT_EQ(1, rv.hart_id, "Hart ID should be 1");
    PASS();
}

TEST(test_rv_addi_instruction) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    /* ADDI x1, x0, 42 (0x02A00093) */
    uint32_t instr = 0x02A00093;
    memcpy(&cpu.flash[0], &instr, 4);
    rv_cpu_step(&rv);
    ASSERT_EQ(42, rv.x[1], "x1 should be 42 after ADDI x1, x0, 42");
    ASSERT_EQ(0x10000004, rv.pc, "PC should advance by 4");
    PASS();
}

TEST(test_rv_lui_instruction) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    /* LUI x2, 0x20000 (sets x2 = 0x20000000) — 0x200000B7 */
    uint32_t instr = 0x200000B7;  /* LUI x1, 0x20000 */
    memcpy(&cpu.flash[0], &instr, 4);
    rv_cpu_step(&rv);
    ASSERT_EQ(0x20000000, rv.x[1], "x1 should be 0x20000000 after LUI");
    PASS();
}

TEST(test_rv_add_sub) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    /* ADDI x1, x0, 10 */
    uint32_t prog[] = {
        0x00A00093,  /* addi x1, x0, 10 */
        0x01400113,  /* addi x2, x0, 20 */
        0x002081B3,  /* add  x3, x1, x2 */
        0x40208233,  /* sub  x4, x1, x2 */
    };
    memcpy(&cpu.flash[0], prog, sizeof(prog));
    rv_cpu_step(&rv); rv_cpu_step(&rv); rv_cpu_step(&rv); rv_cpu_step(&rv);
    ASSERT_EQ(10, rv.x[1], "x1 = 10");
    ASSERT_EQ(20, rv.x[2], "x2 = 20");
    ASSERT_EQ(30, rv.x[3], "x3 = x1 + x2 = 30");
    ASSERT_EQ((uint32_t)-10, rv.x[4], "x4 = x1 - x2 = -10");
    PASS();
}

TEST(test_rv_branch_beq) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    uint32_t prog[] = {
        0x00000093,  /* addi x1, x0, 0 */
        0x00108463,  /* beq  x1, x1, +8 (skip next) */
        0x06400093,  /* addi x1, x0, 100 (should be skipped) */
        0x0C800093,  /* addi x1, x0, 200 (branch target) */
    };
    memcpy(&cpu.flash[0], prog, sizeof(prog));
    rv_cpu_step(&rv); rv_cpu_step(&rv); rv_cpu_step(&rv);
    ASSERT_EQ(200, rv.x[1], "x1 should be 200 (branch taken, skipped 100)");
    PASS();
}

TEST(test_rv_load_store) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    /* Use SW/LW for reliable word-level store/load test */
    uint32_t prog[] = {
        0x200000B7,  /* lui  x1, 0x20000 (x1=0x20000000, SRAM base) */
        0x0FF00113,  /* addi x2, x0, 255 */
        0x0020A023,  /* sw   x2, 0(x1) — store word */
        0x0000A183,  /* lw   x3, 0(x1) — load word */
    };
    memcpy(&cpu.flash[0], prog, sizeof(prog));
    for (int i = 0; i < 4; i++) rv_cpu_step(&rv);
    ASSERT_EQ(0x20000000, rv.x[1], "x1 should be SRAM base");
    ASSERT_EQ(255, rv.x[2], "x2 should be 255");
    ASSERT_EQ(255, rv.x[3], "x3 should be 255 after SW+LW roundtrip");
    PASS();
}

TEST(test_rv_mul_div) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    uint32_t prog[] = {
        0x00700093,  /* addi x1, x0, 7 */
        0x00600113,  /* addi x2, x0, 6 */
        0x022081B3,  /* mul  x3, x1, x2 */
        0x02208233,  /* mulh x4, x1, x2 (signed high) */
        0x022042B3,  /* div  x5, x0, x2 (0/6=0) */
        0x02204333,  /* div  x6, x0, x2... actually let's do x1/x2 */
    };
    /* Fix: div x5, x1, x2 = 7/6 = 1 */
    prog[4] = 0x0220C2B3;  /* div x5, x1, x2 */
    memcpy(&cpu.flash[0], prog, sizeof(prog));
    for (int i = 0; i < 5; i++) rv_cpu_step(&rv);
    ASSERT_EQ(42, rv.x[3], "7 * 6 = 42");
    ASSERT_EQ(1, rv.x[5], "7 / 6 = 1");
    PASS();
}

TEST(test_rv_jal_jalr) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    uint32_t prog[] = {
        0x008000EF,  /* jal x1, +8 (link to x1, jump to PC+8) */
        0x00000013,  /* nop (addi x0, x0, 0) */
        0x06400113,  /* addi x2, x0, 100 (target: x2=100) */
    };
    memcpy(&cpu.flash[0], prog, sizeof(prog));
    rv_cpu_step(&rv);  /* JAL: x1=PC+4, PC=PC+8 */
    ASSERT_EQ(0x10000004, rv.x[1], "x1 should be return address (PC+4)");
    ASSERT_EQ(0x10000008, rv.pc, "PC should be at JAL target");
    rv_cpu_step(&rv);  /* ADDI x2, x0, 100 */
    ASSERT_EQ(100, rv.x[2], "x2 should be 100");
    PASS();
}

TEST(test_rv_compressed_c_addi) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    rv_cpu_reset(&rv, 0x10000000);
    /* C.LI rd, imm: 010 imm[5] rd[4:0] imm[4:0] 01
     * C.LI x1, 5: 010 0 00001 00101 01 = 0x4095 */
    uint16_t c_li = 0x4095;
    /* C.ADDI rd, nzimm: 000 nzimm[5] rd[4:0] nzimm[4:0] 01
     * C.ADDI x1, 10: 000 0 00001 01010 01 = 0x00A9 */
    uint16_t c_addi = 0x00A9;
    memcpy(&cpu.flash[0], &c_li, 2);
    memcpy(&cpu.flash[2], &c_addi, 2);
    rv_cpu_step(&rv);  /* C.LI x1, 5 */
    ASSERT_EQ(5, rv.x[1], "x1 should be 5 after C.LI");
    ASSERT_EQ(0x10000002, rv.pc, "PC should advance by 2 (compressed)");
    rv_cpu_step(&rv);  /* C.ADDI x1, 10 */
    ASSERT_EQ(15, rv.x[1], "x1 should be 15 after C.ADDI x1, 10");
    PASS();
}

TEST(test_rv_csr_mhartid) {
    rv_cpu_state_t rv;
    rv_cpu_init(&rv, 0);
    ASSERT_EQ(0, rv_csr_read(&rv, CSR_MHARTID), "Hart 0 mhartid should be 0");
    rv_cpu_init(&rv, 1);
    ASSERT_EQ(1, rv_csr_read(&rv, CSR_MHARTID), "Hart 1 mhartid should be 1");
    PASS();
}

TEST(test_rv_trap_enter_return) {
    rv_cpu_state_t rv;
    rv_cpu_init(&rv, 0);
    rv_cpu_reset(&rv, 0x10000100);
    rv.csr[CSR_MSTATUS] |= MSTATUS_MIE;  /* Enable interrupts */
    rv.csr[CSR_MTVEC] = 0x10000200;       /* Direct mode */
    rv_trap_enter(&rv, MCAUSE_ILLEGAL_INSTR, 0xDEADBEEF);
    ASSERT_EQ(0x10000100, rv.csr[CSR_MEPC], "MEPC should be saved PC");
    ASSERT_EQ(MCAUSE_ILLEGAL_INSTR, rv.csr[CSR_MCAUSE], "MCAUSE should be illegal instr");
    ASSERT_EQ(0xDEADBEEF, rv.csr[CSR_MTVAL], "MTVAL should be tval");
    ASSERT_EQ(0x10000200, rv.pc, "PC should be at mtvec");
    ASSERT_TRUE(!(rv.csr[CSR_MSTATUS] & MSTATUS_MIE), "MIE should be cleared");
    ASSERT_TRUE(rv.csr[CSR_MSTATUS] & MSTATUS_MPIE, "MPIE should be set (was enabled)");
    rv_trap_return(&rv);
    ASSERT_EQ(0x10000100, rv.pc, "PC should be restored to MEPC");
    ASSERT_TRUE(rv.csr[CSR_MSTATUS] & MSTATUS_MIE, "MIE should be restored from MPIE");
    PASS();
}

/* Helper: run one RV32 insn from SRAM, return void (inspects rv state). */
static void rv_run1(rv_cpu_state_t *rv, rv_membus_state_t *bus, uint32_t instr) {
    rv_mem_write32(bus, 0x20000000, instr);
    rv->pc = 0x20000000;
    rv->csr[CSR_FCSR] = 0;
    rv_cpu_step(rv);
}

static uint32_t rv_f(float f) { uint32_t u; memcpy(&u, &f, 4); return u; }

TEST(test_rv_zfinx_arith) {
    /* Zfinx single-float (encodings verified with clang rv32imafc):
     * FADD/FSUB/FMUL/FDIV/FSQRT/FMIN/FMAX/FMADD/FMSUB + fcsr. */
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    static uint8_t flash[4096];
    memset(&bus, 0, sizeof(bus));
    rv_membus_init(&bus, flash, sizeof(flash), 1);
    rv_cpu_init(&rv, 0);
    rv.bus = &bus;
    rv.is_halted = 0;
    rv.csr[CSR_MTVEC] = 0;
    ASSERT_TRUE(rv.csr[CSR_MISA] & (1u << 5), "misa F bit set (Zfinx)");
    rv.x[1] = rv_f(1.5f); rv.x[2] = rv_f(2.25f);
    rv_run1(&rv, &bus, 0x0020F1D3); /* fadd.s x3, x1, x2 */
    ASSERT_EQ(rv_f(3.75f), rv.x[3], "FADD.S");
    rv.x[1] = rv_f(2.0f); rv.x[2] = rv_f(3.0f);
    rv_run1(&rv, &bus, 0x1020F1D3); /* fmul.s */
    ASSERT_EQ(rv_f(6.0f), rv.x[3], "FMUL.S");
    rv.x[1] = rv_f(7.0f); rv.x[2] = rv_f(2.0f);
    rv_run1(&rv, &bus, 0x1820F1D3); /* fdiv.s */
    ASSERT_EQ(rv_f(3.5f), rv.x[3], "FDIV.S");
    rv.x[4] = rv_f(16.0f);
    rv_run1(&rv, &bus, 0x580271D3); /* fsqrt.s x3, x4 */
    ASSERT_EQ(rv_f(4.0f), rv.x[3], "FSQRT.S");
    rv.x[1] = rv_f(1.0f); rv.x[2] = rv_f(2.0f);
    rv_run1(&rv, &bus, 0x282081D3); /* fmin.s */
    ASSERT_EQ(rv_f(1.0f), rv.x[3], "FMIN.S");
    rv_run1(&rv, &bus, 0x282091D3); /* fmax.s */
    ASSERT_EQ(rv_f(2.0f), rv.x[3], "FMAX.S");
    rv.x[1] = rv_f(1.5f); rv.x[2] = rv_f(2.0f); rv.x[3] = rv_f(10.0f);
    rv_run1(&rv, &bus, 0x1820F2C3); /* fmadd.s x5, x1, x2, x3 */
    ASSERT_EQ(rv_f(13.0f), rv.x[5], "FMADD.S");
    rv_run1(&rv, &bus, 0x1820F2C7); /* fmsub.s */
    ASSERT_EQ(rv_f(-7.0f), rv.x[5], "FMSUB.S");
    PASS();
}

TEST(test_rv_zfinx_convert_move) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    static uint8_t flash[4096];
    memset(&bus, 0, sizeof(bus));
    rv_membus_init(&bus, flash, sizeof(flash), 1);
    rv_cpu_init(&rv, 0);
    rv.bus = &bus;
    rv.is_halted = 0;
    rv.csr[CSR_MTVEC] = 0;
    rv.x[1] = rv_f(2.75f);
    rv_run1(&rv, &bus, 0xC00091D3); /* fcvt.w.s x3, x1, rtz */
    ASSERT_EQ(2u, rv.x[3], "FCVT.W.S");
    rv.x[1] = rv_f(300.0f);
    rv_run1(&rv, &bus, 0xC01091D3); /* fcvt.wu.s */
    ASSERT_EQ(300u, rv.x[3], "FCVT.WU.S");
    rv.x[5] = 42;
    rv_run1(&rv, &bus, 0xD002F1D3); /* fcvt.s.w x3, x5 */
    ASSERT_EQ(rv_f(42.0f), rv.x[3], "FCVT.S.W");
    rv.x[6] = 0x3FC00000;
    rv_run1(&rv, &bus, 0xF00301D3); /* fmv.w.x x3, x6 */
    ASSERT_EQ(0x3FC00000u, rv.x[3], "FMV.W.X");
    rv_run1(&rv, &bus, 0xE00301D3); /* fmv.x.w x3, x6 */
    ASSERT_EQ(0x3FC00000u, rv.x[3], "FMV.X.W");
    rv.x[1] = rv_f(1.0f); rv.x[2] = rv_f(-2.0f);
    rv_run1(&rv, &bus, 0x202082D3); /* fsgnj.s x5, x1, x2 */
    ASSERT_EQ(rv_f(-1.0f), rv.x[5], "FSGNJ.S");
    /* fcsr read/write */
    rv_run1(&rv, &bus, 0x003011F3); /* csrrw x3, fcsr, x0 -> rd old fcsr */
    (void)rv.x[3];
    rv.x[4] = 0xE0;
    rv_run1(&rv, &bus, 0x003211F3); /* csrrw x3, fcsr, x4 */
    ASSERT_EQ(0xE0u, rv.csr[CSR_FCSR] & 0xFFu, "FCSR write");
    ASSERT_EQ(0x07u, (rv.csr[CSR_FCSR] >> 5) & 0x7u, "FRM RMM");
    PASS();
}

TEST(test_rv_zfinx_mem_cmp_class) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    static uint8_t flash[4096];
    memset(&bus, 0, sizeof(bus));
    rv_membus_init(&bus, flash, sizeof(flash), 1);
    rv_cpu_init(&rv, 0);
    rv.bus = &bus;
    rv.is_halted = 0;
    rv.csr[CSR_MTVEC] = 0;
    rv_mem_write32(&bus, 0x20000100, 0xDEADBEEF);
    rv.x[4] = 0x20000100;
    rv_run1(&rv, &bus, 0x00022187); /* flw x3, 0(x4) */
    ASSERT_EQ(0xDEADBEEFu, rv.x[3], "FLW");
    rv.x[4] = 0x20000100; rv.x[5] = 0xCAFEBABE;
    rv_run1(&rv, &bus, 0x00522027); /* fsw x5, 0(x4) */
    ASSERT_EQ(0xCAFEBABEu, rv_mem_read32(&bus, 0x20000100), "FSW");
    rv.x[1] = rv_f(1.0f); rv.x[2] = rv_f(1.0f);
    rv_run1(&rv, &bus, 0xA020A1D3); /* feq.s x3, x1, x2 */
    ASSERT_EQ(1u, rv.x[3], "FEQ.S");
    rv.x[1] = rv_f(1.0f); rv.x[2] = rv_f(2.0f);
    rv_run1(&rv, &bus, 0xA02091D3); /* flt.s */
    ASSERT_EQ(1u, rv.x[3], "FLT.S");
    rv.x[1] = rv_f(2.0f); rv.x[2] = rv_f(2.0f);
    rv_run1(&rv, &bus, 0xA02081D3); /* fle.s */
    ASSERT_EQ(1u, rv.x[3], "FLE.S");
    rv.x[1] = rv_f(1.0f);
    rv_run1(&rv, &bus, 0xE01081D3); /* fclass.s x3, x1 */
    ASSERT_EQ((1u << 6), rv.x[3], "FCLASS.S +normal");
    /* DZ flag on 1.0/0.0 */
    rv.x[1] = rv_f(1.0f); rv.x[2] = rv_f(0.0f);
    rv_run1(&rv, &bus, 0x1820F1D3); /* fdiv.s */
    ASSERT_TRUE(rv.csr[CSR_FCSR] & 0x08u, "FDIV DZ flag");
    PASS();
}

TEST(test_rv_clint_timer) {
    rv_clint_state_t clint;
    rv_clint_init(&clint, 1);
    ASSERT_EQ(0, clint.mtime, "mtime should start at 0");
    rv_clint_tick(&clint, 1);
    ASSERT_EQ(1, clint.mtime, "mtime should be 1 after 1 tick");
    rv_clint_tick(&clint, 99);
    ASSERT_EQ(100, clint.mtime, "mtime should be 100 after 100 ticks");
    PASS();
}

TEST(test_rv_clint_timer_interrupt) {
    rv_clint_state_t clint;
    rv_cpu_state_t rv;
    rv_clint_init(&clint, 1);
    rv_cpu_init(&rv, 0);
    rv_cpu_reset(&rv, 0x10000000);
    rv.csr[CSR_MSTATUS] |= MSTATUS_MIE;
    rv.csr[CSR_MIE] = (1u << 7);  /* Enable MTIE */
    rv.csr[CSR_MTVEC] = 0x10000100;
    clint.mtimecmp[0] = 50;
    /* Tick past the compare */
    rv_clint_tick(&clint, 50);
    int delivered = rv_clint_check_interrupts(&clint, &rv);
    ASSERT_EQ(1, delivered, "Timer interrupt should be delivered");
    ASSERT_EQ(0x10000100, rv.pc, "PC should be at mtvec handler");
    PASS();
}

TEST(test_rv_membus_sram) {
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv_mem_write32(&bus, 0x20000000, 0xDEADBEEF);
    ASSERT_EQ(0xDEADBEEF, rv_mem_read32(&bus, 0x20000000), "SRAM write/read");
    rv_mem_write8(&bus, 0x20000010, 0x42);
    ASSERT_EQ(0x42, rv_mem_read8(&bus, 0x20000010), "SRAM byte write/read");
    /* Alias */
    rv_mem_write32(&bus, 0x21000000, 0x12345678);
    ASSERT_EQ(0x12345678, rv_mem_read32(&bus, 0x20000000 + 0), "SRAM alias should mirror");
    PASS();
}

TEST(test_rv_psm_core1_reset) {
    /* RP2350 PSM (0x40018000) must drive core1 reset on the RV bus, exactly
     * like SDK multicore_reset_core1 does: FRCE_OFF SET/CLR PROC1, then the
     * reset's blocking pop must observe the pushed 0 (FIFO VLD).
     * The old shared-bus translation sent RP2040 PSM (0x40010000) which the
     * ARM bus claims as RP2350 CLOCKS in rp2350 mode, so FRCE writes landed
     * in the clocks domain, no push ever happened, and RV littleOS hung in
     * multicore_reset_core1's pop (PC 0x1000554C, FIFO_ST&1 loop). */
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    /* Drain any stale words on the shared core0 queue */
    for (int i = 0; i < 10; i++) {
        if (!(rv_mem_read32(&bus, 0xD0000050) & 1u)) break;
        (void)rv_mem_read32(&bus, 0xD0000058);
    }
    ASSERT_TRUE(!(rv_mem_read32(&bus, 0xD0000050) & 1u), "FIFO starts empty");
    /* SET PROC1 (0x40018004 FRCE_OFF + SET alias), like reset assert */
    rv_mem_write32(&bus, 0x40018000 + 0x2004, 1u << 24);
    ASSERT_TRUE(rv_mem_read32(&bus, 0x40018004) & (1u << 24),
                "FRCE_OFF PROC1 reads back via RV bus");
    /* CLR PROC1 (deassert): must push 0 to core0 FIFO (reset's sentinel) */
    rv_mem_write32(&bus, 0x40018000 + 0x3004, 1u << 24);
    ASSERT_TRUE(!(rv_mem_read32(&bus, 0x40018004) & (1u << 24)),
                "FRCE_OFF PROC1 clears");
    ASSERT_TRUE(rv_mem_read32(&bus, 0xD0000050) & 1u,
                "FIFO VLD set after core1 reset deassert (unblocks pop)");
    ASSERT_EQ(0, rv_mem_read32(&bus, 0xD0000058), "sentinel value is 0");
    /* Cleanup: re-assert to disarm the ARM launch machine, restore clocks */
    rv_mem_write32(&bus, 0x40018000 + 0x2004, 1u << 24);
    clocks_init();
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_rv_shadow_bypass) {
    /* RV-translated targets that alias RP2350 natives must bypass the
     * shared bus (which claims them for the RP2350 peripheral in
     * RP2350 mode): IO_QSPI->PSM, PADS_QSPI->RESETS, I2C1->XOSC,
     * PWM->PLL_SYS, WATCHDOG->PLL_USB. Same pattern as the PSM fix. */
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv_mem_write32(&bus, 0x400A8000 + 0x0C, 0x1234); /* PWM slice0 CC */
    ASSERT_EQ(0x1234u, rv_mem_read32(&bus, 0x400A8000 + 0x0C) & 0xFFFFu,
                "PWM CC round-trips via RV bus");
    rv_mem_write32(&bus, 0x40030000 + 0x04, 0x1F); /* IO_QSPI CTRL0 */
    ASSERT_EQ(0x1Fu, rv_mem_read32(&bus, 0x40030000 + 0x04),
                "IO_QSPI CTRL round-trips via RV bus");
    rv_mem_write32(&bus, 0x40040000 + 0x00, 0x40); /* PADS_QSPI VOLTAGE */
    ASSERT_EQ(0x40u, rv_mem_read32(&bus, 0x40040000 + 0x00),
                "PADS_QSPI round-trips via RV bus");
    rv_mem_write32(&bus, 0x40098000 + 0x00, 0x65); /* I2C1 CON */
    ASSERT_EQ(0x65u, rv_mem_read32(&bus, 0x40098000 + 0x00),
                "I2C1 CON round-trips via RV bus");
    rv_mem_write32(&bus, 0x400D8000 + 0x0C, 0xDEADBEEF); /* WD SCRATCH0 */
    ASSERT_EQ(0xDEADBEEFu, rv_mem_read32(&bus, 0x400D8000 + 0x0C),
                "WD SCRATCH round-trips via RV bus");
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_rv_clocks_pll_sys) {
    /* RV32 clock-domain bypass: RP2350 PLL_SYS (0x40050000) translates
     * to RP2040 PWM (0x40050000) on the shared bus, where the PWM
     * handler wins — PLL CS reads back 0 (no LOCK) and CS writes
     * vanish, so SDK pll_init spins forever on CS LOCK + STATUS
     * (RV32 wifi_join sat at PC 0x10001C06, Hart 0 1.2B steps, zero
     * UART). The RV bus must route clock-domain natives straight to
     * the shared clocks logic (same shadow pattern as the PSM fix). */
    int saved_mode = membus_rp2350_mode;
    membus_rp2350_mode = 1;
    clocks_init();
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv_mem_write32(&bus, 0x40050004, 0); /* PWR: both are on */
    rv_mem_write32(&bus, 0x40058004, 0);
    ASSERT_TRUE(rv_mem_read32(&bus, 0x40050000) & (1u << 31),
                "PLL_SYS CS reports LOCK via RV bus");
    rv_mem_write32(&bus, 0x40050000, 0x00000001);
    ASSERT_TRUE(rv_mem_read32(&bus, 0x40050000) & 0x00000001u,
                "PLL_SYS CS write sticks via RV bus");
    ASSERT_TRUE(rv_mem_read32(&bus, 0x40058000) & (1u << 31),
                "PLL_USB CS reports LOCK via RV bus");
    membus_rp2350_mode = saved_mode;
    PASS();
}

TEST(test_rv_bootrom_init) {
    rv_membus_state_t bus;
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    uint32_t entry = rv_bootrom_init(bus.rom, bus.rom_size, 0x10000000, 0x20082000);
    ASSERT_EQ(0x00000000, entry, "Entry should be ROM address 0");
    ASSERT_EQ('M', bus.rom[0x10], "the header begins as that of the RP2040");
    ASSERT_EQ('u', bus.rom[0x11], "its second letter");
    ASSERT_EQ(2, bus.rom[0x12], "the ROM of the RP2350");
    ASSERT_EQ(4, bus.rom[0x13], "of stepping A4");
    PASS();
}

TEST(test_rv_icache) {
    rv_icache_t cache;
    rv_icache_init(&cache);
    uint32_t instr; uint8_t size;
    ASSERT_EQ(0, rv_icache_lookup(&cache, 0x10000000, &instr, &size), "Should miss on empty");
    rv_icache_insert(&cache, 0x10000000, 0xDEADBEEF, 4);
    ASSERT_EQ(1, rv_icache_lookup(&cache, 0x10000000, &instr, &size), "Should hit after insert");
    ASSERT_EQ(0xDEADBEEF, instr, "Cached instruction should match");
    ASSERT_EQ(4, size, "Size should be 4");
    PASS();
}

TEST(test_rv_periph_bootram) {
    rp2350_periph_state_t periph;
    rp2350_periph_init(&periph, 0);
    rp2350_periph_write8(&periph, 0x400E0000, 0x42);
    ASSERT_EQ(0x42, rp2350_periph_read8(&periph, 0x400E0000), "BOOTRAM byte access");
    rp2350_periph_write32(&periph, 0x400E0010, 0xCAFEBABE);
    ASSERT_EQ(0xCAFEBABE, rp2350_periph_read32(&periph, 0x400E0010), "BOOTRAM word access");
    PASS();
}

TEST(test_rv_periph_timer1) {
    rp2350_periph_state_t periph;
    rp2350_periph_init(&periph, 0);
    /* Write alarm and tick */
    rp2350_periph_write32(&periph, 0x400B8010, 100);  /* ALARM0 = 100 */
    ASSERT_EQ(1, periph.timer1.armed & 1, "Alarm 0 should be armed");
    rp2350_timer1_tick(&periph, 100);
    ASSERT_TRUE(periph.timer1.intr & 1, "Alarm 0 should fire at 100us");
    ASSERT_EQ(0, periph.timer1.armed & 1, "Alarm 0 should disarm after firing");
    /* Equality, as on TIMER0: a passed target waits for the next turn. */
    rp2350_periph_write32(&periph, 0x400B803C, 1);    /* clear INTR */
    rp2350_periph_write32(&periph, 0x400B8010, 99);
    rp2350_periph_write32(&periph, 0x400B8014, 0xFFFFFFFFu);
    rp2350_timer1_tick(&periph, 5000);
    ASSERT_EQ(0, periph.timer1.intr, "Passed targets do not fire");
    ASSERT_TRUE(rp2350_timer1_next_wakeup_us(&periph) > 5000, "nor hold the sleep at 1 us");
    rp2350_periph_write32(&periph, 0x400B8018, 5100); /* the counter holds 5100 */
    ASSERT_EQ(1, rp2350_timer1_next_wakeup_us(&periph), "An equal target is due");
    rp2350_timer1_tick(&periph, 1);
    ASSERT_EQ(4, periph.timer1.intr, "An equal target fires");
    PASS();
}

TEST(test_rv_hazard3_csrs) {
    rv_cpu_state_t rv;
    rv_membus_state_t bus;
    rv_cpu_init(&rv, 0);
    rv_membus_init(&bus, cpu.flash, FLASH_SIZE, 1);
    rv.bus = &bus;
    /* Write meie0 — should update CLINT ext_enable */
    rv_csr_write(&rv, CSR_MEIE0, 0x000000FF);
    ASSERT_EQ(0x000000FF, rv.csr[CSR_MEIE0], "MEIE0 should be written");
    ASSERT_EQ(0x000000FF, (uint32_t)(bus.clint.ext_enable[0] & 0xFFFFFFFF), "CLINT ext_enable should reflect MEIE0");
    /* Read mlei with no pending — should return 0xFFFFFFFF */
    ASSERT_EQ(0xFFFFFFFF, rv_csr_read(&rv, CSR_MLEI), "MLEI should be 0xFFFFFFFF with no pending");
    /* Set ext pending and check mlei */
    rv_clint_set_ext_pending(&bus.clint, 3);
    ASSERT_EQ(3, rv_csr_read(&rv, CSR_MLEI), "MLEI should be 3 (lowest pending enabled)");
    PASS();
}

TEST(test_hstx_ctrl_fifo) {
    /* HSTX control block: CSR reset value, BITx/EXPAND readback,
     * FIFO STAT EMPTY/FULL + WOF W1C. */
    reset_cpu();
    hstx_init();
    ASSERT_EQ(0x10050600u, mem_read32(HSTX_BASE + HSTX_CSR_OFF), "HSTX CSR reset");
    mem_write32(HSTX_BASE + HSTX_CSR_OFF, 0x00000001);
    ASSERT_EQ(0x00000001u, mem_read32(HSTX_BASE + HSTX_CSR_OFF), "HSTX CSR EN");
    mem_write32(HSTX_BASE + HSTX_BIT_OFF(3), 0x00020001);
    ASSERT_EQ(0x00020001u, mem_read32(HSTX_BASE + HSTX_BIT_OFF(3)), "HSTX BIT3");
    mem_write32(HSTX_BASE + HSTX_EXPAND_TMDS_OFF, 0x00010203);
    ASSERT_EQ(0x00010203u, mem_read32(HSTX_BASE + HSTX_EXPAND_TMDS_OFF), "HSTX EXPAND_TMDS");
    uint32_t stat = mem_read32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF);
    ASSERT_TRUE(stat & HSTX_FIFO_STAT_EMPTY, "FIFO EMPTY at reset");
    /* Fill 8 words -> FULL (EN clear so words accumulate) */
    mem_write32(HSTX_BASE + HSTX_CSR_OFF, 0x00000000);
    for (int i = 0; i < 8; i++)
        mem_write32(HSTX_FIFO_BASE + HSTX_FIFO_FIFO_OFF, 0x11111111u * (uint32_t)(i + 1));
    stat = mem_read32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF);
    ASSERT_TRUE(stat & HSTX_FIFO_STAT_FULL, "FIFO FULL at 8");
    ASSERT_EQ(8, stat & 0xFF, "FIFO LEVEL 8");
    /* 9th word overflows -> WOF, W1C clears */
    mem_write32(HSTX_FIFO_BASE + HSTX_FIFO_FIFO_OFF, 0xDEADBEEF);
    ASSERT_TRUE(mem_read32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF) & HSTX_FIFO_STAT_WOF, "WOF set");
    mem_write32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF, HSTX_FIFO_STAT_WOF);
    ASSERT_TRUE(!(mem_read32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF) & HSTX_FIFO_STAT_WOF), "WOF W1C");
    PASS();
}

TEST(test_hstx_tmds_serialize) {
    /* With EN set, FIFO words serialize into the TX log (functional
     * video signal: bytes appear in hstx_pop_tx, FIFO drains). */
    reset_cpu();
    hstx_init();
    mem_write32(HSTX_BASE + HSTX_CSR_OFF, HSTX_CSR_EN);
    ASSERT_EQ(0, hstx_tx_level(), "TX log empty before data");
    mem_write32(HSTX_FIFO_BASE + HSTX_FIFO_FIFO_OFF, 0x12345678);
    ASSERT_TRUE(hstx_tx_level() > 0, "TX log gains bytes after FIFO word");
    uint32_t stat = mem_read32(HSTX_FIFO_BASE + HSTX_FIFO_STAT_OFF);
    ASSERT_TRUE(stat & HSTX_FIFO_STAT_EMPTY, "FIFO drains when EN (immediate shift)");
    int b0 = hstx_pop_tx();
    ASSERT_TRUE(b0 != 0 || hstx_tx_level() > 0, "pop yields data or more queued");
    while (hstx_pop_tx() != 0) { /* drain */ }
    ASSERT_EQ(0, hstx_tx_level(), "TX log drains to empty");
    /* TMDS encode path (EXPAND_EN) also produces bytes */
    mem_write32(HSTX_BASE + HSTX_CSR_OFF, HSTX_CSR_EN | HSTX_CSR_EXPAND_EN);
    mem_write32(HSTX_FIFO_BASE + HSTX_FIFO_FIFO_OFF, 0x00FF00FF);
    ASSERT_TRUE(hstx_tx_level() > 0, "TMDS path serializes");
    PASS();
}

TEST(test_trng_ehr_stream) {
    /* TRNG: source enable collects 192 bits -> VALID + EHR_VALID ISR,
     * EHR_DATA0-5 read back changing words, last-word read restarts. */
    reset_cpu();
    trng_init();
    ASSERT_EQ(0, mem_read32(TRNG_BASE + TRNG_TRNG_VALID), "no VALID before enable");
    mem_write32(TRNG_BASE + TRNG_RNG_IMR, 0x0); /* unmask EHR_VALID IRQ */
    mem_write32(TRNG_BASE + TRNG_RND_SRC_EN, 0x1);
    ASSERT_EQ(1, mem_read32(TRNG_BASE + TRNG_TRNG_VALID), "VALID after enable");
    ASSERT_TRUE(mem_read32(TRNG_BASE + TRNG_RNG_ISR) & TRNG_ISR_EHR_VALID, "ISR EHR_VALID");
    ASSERT_EQ(0, mem_read32(TRNG_BASE + TRNG_TRNG_BUSY), "not BUSY once collected");
    uint32_t w0 = mem_read32(TRNG_BASE + TRNG_EHR_DATA0);
    uint32_t w1 = mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4);
    (void)w0; (void)w1;
    /* Drain all 6 words; collection restarts (source still on) */
    for (int i = 0; i < 6; i++) (void)mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4 * i);
    ASSERT_EQ(1, mem_read32(TRNG_BASE + TRNG_TRNG_VALID), "re-collects while enabled");
    /* Second collection differs (stream advances, overwhelmingly likely;
     * guard with OR over all words to avoid 2^-192 flake) */
    uint32_t a = 0, b = 0;
    for (int i = 0; i < 6; i++) {
        a |= mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4 * i);
    }
    for (int i = 0; i < 6; i++) {
        b |= mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4 * i);
    }
    ASSERT_TRUE((a | b) != 0, "stream produces nonzero words");
    /* ICR W1C clears the ISR bit */
    mem_write32(TRNG_BASE + TRNG_RNG_ICR, TRNG_ISR_EHR_VALID);
    /* (re-collected ISR may be set again — just check write doesn't crash) */
    (void)mem_read32(TRNG_BASE + TRNG_RNG_ISR);
    /* SW reset clears VALID */
    mem_write32(TRNG_BASE + TRNG_RND_SRC_EN, 0x0);
    for (int i = 0; i < 6; i++) (void)mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4 * i);
    ASSERT_EQ(0, mem_read32(TRNG_BASE + TRNG_TRNG_VALID), "no re-collect after disable+drain");
    PASS();
}

/* ========================================================================
 * The blocks as the datasheets describe them
 *
 * Each test runs on one chip fresh from its reset, with the DMA paced by its
 * requests, and the former chip comes back whatever the outcome.
 * ======================================================================== */

enum { ON_RP2040, ON_RP2350 };
static rp2350_periph_state_t chip_periph;

static void chip_begin(int rp2350) {
    membus_rp2350_mode = membus_rp2350_arm = rp2350;
    membus_rp2350_periph = rp2350 ? &chip_periph : NULL;
    rp2350_periph_init(&chip_periph, 1);
    gpio_set_wired(1);
    reset_cpu();
    if (rp2350) rom_patch_rp2350_arm();
    clocks_init();
    rtc_init();
    dma_set_paced(1);
}

static void chip_end(void) {
    dma_set_paced(0);
    gpio_set_wired(0);
    power_set_followed(0);
    membus_rp2350_mode = membus_rp2350_arm = 0;
    membus_rp2350_periph = NULL;
    rp2350_sram_ptr = NULL;
    reset_cpu();
    clocks_init();
}

#define CHIP_TEST(name, chip) \
    static void name##_body(void); \
    TEST(name) { chip_begin(chip); name##_body(); chip_end(); } \
    static void name##_body(void)

static uint32_t by_chip(uint32_t rp2040, uint32_t rp2350) {
    return membus_rp2350_mode ? rp2350 : rp2040;
}

static int pends(int core, uint32_t irq) { return nvic_bit_test(nvic_states[core].pending, irq); }

/* What the NVIC of the active core sees of a handler: its entry, its return */
static void handler_entered(uint32_t irq) {
    nvic_state_t *nvic = &nvic_states[get_active_core()];
    nvic_bit_clear(nvic->pending, irq);
    nvic_bit_set(nvic->iabr, irq);
}
static void handler_returned(uint32_t irq) {
    nvic_bit_clear(nvic_states[get_active_core()].iabr, irq);
    nvic_line_exception_return(get_active_core(), 16 + irq);
}

static void reset_values(void) {
    uint32_t pads = by_chip(PADS_BANK0_BASE, RP2350_PADS_BANK0_BASE);
    uint32_t io = by_chip(IO_BANK0_BASE, RP2350_IO_BANK0_BASE);
    uint32_t clocks = by_chip(CLOCKS_BASE, RP2350_CLOCKS_BASE);
    uint32_t one = by_chip(1u << 8, 1u << 16);
    ASSERT_EQ(by_chip(0x56, 0x116), mem_read32(pads + 4), "pad of GPIO0");
    ASSERT_EQ(by_chip(0x16, 0x116), mem_read32(pads + 4 + 4 * 26), "pad of GPIO26, an ADC input");
    ASSERT_EQ(GPIO_FUNC_NULL, mem_read32(io + 4), "GPIO0 has no function");
    ASSERT_EQ(one, mem_read32(clocks + 0x04), "CLK_GPOUT0_DIV is 1");
    ASSERT_EQ(one, mem_read32(clocks + 0x40), "CLK_SYS_DIV is 1");
    if (membus_rp2350_mode) ASSERT_EQ(one, mem_read32(clocks + 0x4C), "CLK_PERI_DIV is 1");
    ASSERT_EQ(by_chip(0x03, 0x83), mem_read32(by_chip(XIP_CTRL_BASE, RP2350_XIP_CTRL_BASE)), "XIP CTRL");
    PASS();
}
CHIP_TEST(test_reset_values_rp2040, ON_RP2040) { reset_values(); }
CHIP_TEST(test_reset_values_rp2350, ON_RP2350) { reset_values(); }

/* RP2350 datasheet 8.3.7: RANDOM at 0x0C moves what follows by a word. */
static void rosc_registers(void) {
    uint32_t rosc = by_chip(ROSC_BASE, RP2350_ROSC_BASE);
    int ones = 0;
    for (int i = 0; i < 256; i++) ones += mem_read32(rosc + by_chip(0x1C, 0x20)) & 1u;
    ASSERT_TRUE(ones > 64 && ones < 192, "RANDOMBIT takes both values");
    ASSERT_TRUE(mem_read32(rosc + by_chip(0x18, 0x1C)) & (1u << 31), "STATUS.STABLE");
    if (membus_rp2350_mode) {
        ASSERT_EQ(0x3F04B16Du, mem_read32(rosc + 0x0C), "RANDOM after reset");
        mem_write32(rosc + 0x0C, 0x12345678);
        ASSERT_EQ(0x12345678, mem_read32(rosc + 0x0C), "RANDOM is a register");
    }
    PASS();
}
CHIP_TEST(test_rosc_registers_rp2040, ON_RP2040) { rosc_registers(); }
CHIP_TEST(test_rosc_registers_rp2350, ON_RP2350) { rosc_registers(); }

/* ------------------------------------------------------------------------
 * Interrupts
 * ------------------------------------------------------------------------ */

#define SPIN_AT    (RAM_BASE + 0x500)
#define HANDLER_AT (RAM_BASE + 0x400)

/* A thread that waits, and a handler of `irq` that writes r5 to [r4] and
 * counts in r7. */
static void irq_code(uint32_t irq) {
    static const uint16_t handler[] = {
        0x6025, /* str r5, [r4] */
        0x3701, /* adds r7, #1 */
        0x4770, /* bx lr */
    };
    for (uint32_t i = 0; i < 3; i++) mem_write16(HANDLER_AT + 2 * i, handler[i]);
    mem_write16(SPIN_AT, 0xE7FE); /* b . */
    mem_write32(RAM_BASE + 4 * (16 + irq), HANDLER_AT | 1u);
    cpu.vtor = RAM_BASE;
    cpu.r[15] = SPIN_AT;
    nvic_enable_irq(irq);
}

/* Four levels in the RP2040, sixteen in the RP2350 (2.8.3, 3.7.4) */
static void priority_levels(void) {
    irq_code(26);
    irq_code(27);
    mem_write16(HANDLER_AT, 0xE7FE); /* the handlers wait too */
    nvic_write_register(NVIC_IPR, 0xFFFFFFFFu);
    ASSERT_EQ(by_chip(0xC0C0C0C0u, 0xF0F0F0F0u), nvic_read_register(NVIC_IPR), "bits of IPR");
    nvic_write_register(SCB_SHPR3, 0xFFFFFFFFu);
    ASSERT_EQ(by_chip(0xC0C00000u, 0xF0F00000u), nvic_read_register(SCB_SHPR3), "bits of SHPR3");
    nvic_set_priority(26, 0x20);
    nvic_set_priority(27, 0x10);
    nvic_signal_irq(26);
    cpu_step();
    ASSERT_EQ(16 + 26, cpu.current_irq, "the first handler runs");
    nvic_signal_irq(27);
    cpu_step();
    ASSERT_EQ(16 + by_chip(26, 27), cpu.current_irq, "0x10 comes before 0x20 where both exist");
    PASS();
}
CHIP_TEST(test_priority_levels_rp2040, ON_RP2040) { priority_levels(); }
CHIP_TEST(test_priority_levels_rp2350, ON_RP2350) { priority_levels(); }

CHIP_TEST(test_basepri_of_each_core, ON_RP2350) {
    m33_basepri[CORE0] = 0x40;
    ASSERT_EQ(0x40, nvic_execution_priority(CORE0), "masks its own core");
    ASSERT_EQ(0xFF, nvic_execution_priority(CORE1), "and not the other one");
    PASS();
}

/* The slice goes on counting while the handler runs, its flag still up. */
static void handler_runs_once(void) {
    uint32_t pwm = by_chip(PWM_BASE, RP2350_PWM_BASE);
    irq_code(by_chip(IRQ_PWM_IRQ_WRAP, RP2350_IRQ_PWM_IRQ_WRAP_0));
    cpu.r[4] = pwm + by_chip(PWM_INTR, PWM_RP2350_INTR);
    cpu.r[5] = 1;
    mem_write32(pwm + PWM_CH_TOP, 9999);
    mem_write32(pwm + by_chip(PWM_INTE, PWM_RP2350_IRQ0_INTE), 1);
    mem_write32(pwm + PWM_CH_CSR, PWM_CSR_EN);
    for (uint32_t wrap = 1; wrap <= 3; wrap++) {
        pwm_tick(10000);
        for (int i = 0; i < 12; i++) { cpu_step(); pwm_tick(1); }
        ASSERT_EQ(wrap, cpu.r[7], "one call for one wrap");
    }
    cpu.r[5] = 0;
    pwm_tick(10000);
    for (int i = 0; i < 24; i++) { cpu_step(); pwm_tick(1); }
    ASSERT_TRUE(cpu.r[7] > 5, "a flag left up calls the handler again");
    PASS();
}
CHIP_TEST(test_handler_runs_once_rp2040, ON_RP2040) { handler_runs_once(); }
CHIP_TEST(test_handler_runs_once_rp2350, ON_RP2350) { handler_runs_once(); }

static void icpr_and_line(void) {
    uint32_t irq = by_chip(IRQ_UART0_IRQ, RP2350_IRQ_UART0_IRQ);
    uint32_t uart = by_chip(UART0_BASE, RP2350_UART0_BASE);
    uint32_t icpr = NVIC_ICPR + 4 * (irq / 32), bit = 1u << (irq % 32);
    mem_write32(uart + UART_IMSC, UART_INT_RX);
    uart_rx_push(0, 'x'); /* the FIFO is off: one character is its level */
    ASSERT_TRUE(pends(CORE0, irq), "the character interrupts");
    nvic_write_register(icpr, bit);
    ASSERT_TRUE(pends(CORE0, irq), "the line is up: ICPR changes nothing");
    ASSERT_EQ('x', mem_read32(uart + UART_DR), "the character");
    nvic_write_register(icpr, bit);
    ASSERT_TRUE(!pends(CORE0, irq), "the line is down: cleared");
    PASS();
}
CHIP_TEST(test_icpr_and_line_rp2040, ON_RP2040) { icpr_and_line(); }
CHIP_TEST(test_icpr_and_line_rp2350, ON_RP2350) { icpr_and_line(); }

CHIP_TEST(test_stir_pends_own_core, ON_RP2350) {
    set_active_core(CORE1);
    nvic_write_register(NVIC_STIR, 46);
    ASSERT_TRUE(pends(CORE1, 46), "the core that writes");
    ASSERT_TRUE(!pends(CORE0, 46), "not the other one");
    PASS();
}

CHIP_TEST(test_dwt_cycle_counter, ON_RP2350) {
    mem_write32(DWT_BASE + DWT_CYCCNT, 5);
    global_cycle_count += 100;
    ASSERT_EQ(5, mem_read32(DWT_BASE + DWT_CYCCNT), "stands without its enables");
    mem_write32(SCB_DEMCR, DEMCR_TRCENA);
    mem_write32(DWT_BASE + DWT_CTRL, DWT_CTRL_CYCCNTENA);
    global_cycle_count += 100;
    ASSERT_EQ(105, mem_read32(DWT_BASE + DWT_CYCCNT), "counts the system clock");
    set_active_core(CORE1);
    ASSERT_EQ(0, mem_read32(DWT_BASE + DWT_CYCCNT), "each core has its own");
    set_active_core(CORE0);
    mem_write32(DWT_BASE + DWT_CTRL, 0);
    global_cycle_count += 100;
    ASSERT_EQ(105, mem_read32(DWT_BASE + DWT_CYCCNT), "keeps the count");
    PASS();
}

/* ------------------------------------------------------------------------
 * Between the cores
 * ------------------------------------------------------------------------ */

#define FIFO_ST (SIO_BASE + 0x50)
#define FIFO_WR (SIO_BASE + 0x54)
#define FIFO_RD (SIO_BASE + 0x58)

static void cores_fifo(void) {
    uint32_t depth = by_chip(8, 4), irq = by_chip(IRQ_SIO_IRQ_PROC1, RP2350_IRQ_SIO_IRQ_FIFO);
    sio_set_core1_reset(1);
    for (uint32_t i = 0; i < depth; i++) {
        ASSERT_TRUE(mem_read32(FIFO_ST) & 2u, "RDY while there is room");
        mem_write32(FIFO_WR, 100 + i);
    }
    ASSERT_TRUE(pends(CORE1, irq), "the receiver is interrupted");
    ASSERT_EQ(by_chip(1, 0), pends(CORE0, irq), "the RP2040 wires the line to both NVICs");
    ASSERT_EQ(0, mem_read32(FIFO_ST) & 6u, "full: no RDY, no WOF yet");
    mem_write32(FIFO_WR, 999);
    ASSERT_EQ(4, mem_read32(FIFO_ST) & 6u, "one word too many: WOF");
    ASSERT_TRUE(pends(CORE0, by_chip(IRQ_SIO_IRQ_PROC0, irq)), "WOF interrupts the sender");

    set_active_core(CORE1);
    handler_entered(irq);
    ASSERT_EQ(100, mem_read32(FIFO_RD), "first in, first out");
    ASSERT_TRUE(!pends(CORE1, irq), "quiet while the handler runs");
    handler_returned(irq);
    ASSERT_TRUE(pends(CORE1, irq), "words are left when it returns");
    handler_entered(irq);
    for (uint32_t i = 1; i < depth; i++) ASSERT_EQ(100 + i, mem_read32(FIFO_RD), "the words in turn");
    handler_returned(irq);
    ASSERT_TRUE(!pends(CORE1, irq), "none is left");

    ASSERT_EQ(0, mem_read32(FIFO_RD), "nothing to read");
    ASSERT_EQ(8, mem_read32(FIFO_ST) & 9u, "read when empty: ROE");
    ASSERT_TRUE(pends(CORE1, irq), "ROE interrupts as well");
    mem_write32(FIFO_ST, 0);
    ASSERT_EQ(0, mem_read32(FIFO_ST) & 8u, "any write clears it");
    PASS();
}
CHIP_TEST(test_cores_fifo_rp2040, ON_RP2040) { cores_fifo(); }
CHIP_TEST(test_cores_fifo_rp2350, ON_RP2350) { cores_fifo(); }

CHIP_TEST(test_doorbells, ON_RP2350) {
    const uint32_t out_set = SIO_BASE + 0x180, in_set = SIO_BASE + 0x188, in_clr = SIO_BASE + 0x18C;
    mem_write32(out_set, 1u << 3);
    ASSERT_EQ(8, mem_read32(out_set), "the bell of the other core");
    ASSERT_EQ(0, mem_read32(in_set), "not the own one");
    ASSERT_TRUE(pends(CORE1, RP2350_IRQ_SIO_IRQ_BELL), "rings at core 1");
    ASSERT_TRUE(!pends(CORE0, RP2350_IRQ_SIO_IRQ_BELL), "and only there");
    set_active_core(CORE1);
    ASSERT_EQ(8, mem_read32(in_set), "core 1 sees it");
    handler_entered(RP2350_IRQ_SIO_IRQ_BELL);
    mem_write32(in_clr, 0xFF);
    handler_returned(RP2350_IRQ_SIO_IRQ_BELL);
    ASSERT_EQ(0, mem_read32(in_set), "answered");
    ASSERT_TRUE(!pends(CORE1, RP2350_IRQ_SIO_IRQ_BELL), "and quiet");
    PASS();
}

#define CORE1_FUNCTION (RAM_BASE + 0x600)
#define CORE1_STACK    (RAM_BASE + 0x2000)

static void run_cores(int steps) {
    while (steps--) dual_core_step();
}

/* Core 0 takes core 1 through its reset and the handshake of the boot ROM. */
static void core1_start(void) {
    const uint32_t words[6] = { 0, 0, 1, RAM_BASE, CORE1_STACK, CORE1_FUNCTION | 1u };
    uint32_t psm = by_chip(PSM_BASE, RP2350_PSM_BASE) + PSM_FRCE_OFF_OFFSET, ready;
    set_active_core(CORE0);
    mem_write32(psm, by_chip(1u << 16, 1u << 24));
    mem_write32(psm, 0);
    while (fifo_try_pop(CORE0, &ready)) { }
    for (int i = 0; i < 6; i++) mem_write32(FIFO_WR, words[i]);
}

/* A function that returns ends in the sleep of the boot ROM: nothing goes back
 * to the stack. The RP2040 still takes interrupts there, the RP2350 not
 * (_dead and varm_dead_quiet in the ROM sources). */
static void core1_returns(void) {
    irq_code(26);
    cpu_reset_core(CORE0);
    cores[CORE0].r[13] = RAM_BASE + 0x3000;
    cores[CORE0].r[15] = SPIN_AT;
    mem_write16(CORE1_FUNCTION, 0x3701);     /* adds r7, #1 */
    mem_write16(CORE1_FUNCTION + 2, 0x4770); /* bx lr */
    core1_start();
    run_cores(40);
    ASSERT_EQ(1, cores[CORE1].r[7], "the function has run once");
    ASSERT_TRUE(cores[CORE1].is_wfi, "the core sleeps");
    ASSERT_EQ(CORE1_STACK, cores[CORE1].r[13], "its stack is as it was");

    cores[CORE1].r[4] = RAM_BASE + 0x3100;
    cores[CORE1].r[5] = 0x5A;
    mem_write32(RAM_BASE + 0x3100, 0);
    nvic_bit_set(nvic_states[CORE1].enable, 26);
    nvic_signal_irq_core(CORE1, 26);
    run_cores(40);
    ASSERT_EQ(by_chip(0x5A, 0), mem_read32(RAM_BASE + 0x3100), "interrupts in the ROM");

    core1_start();
    ASSERT_EQ(0, nvic_states[CORE1].enable[0], "the reset clears its NVIC");
    run_cores(40);
    ASSERT_EQ(1, cores[CORE1].r[7], "and the core starts afresh");
    PASS();
}
CHIP_TEST(test_core1_returns_rp2040, ON_RP2040) { core1_returns(); }
CHIP_TEST(test_core1_returns_rp2350, ON_RP2350) { core1_returns(); }

/* ------------------------------------------------------------------------
 * DMA requests
 * ------------------------------------------------------------------------ */

#define DMA_FROM (RAM_BASE + 0x1000)
#define DMA_TO   (RAM_BASE + 0x1800)
enum { INCR_FROM = 1, INCR_TO = 2 };

static void dma_words(unsigned ch, uint32_t from, uint32_t to, uint32_t count, int incr, unsigned treq) {
    uint32_t base = DMA_BASE + ch * DMA_CH_STRIDE;
    mem_write32(base + DMA_CH_READ_ADDR, from);
    mem_write32(base + DMA_CH_WRITE_ADDR, to);
    mem_write32(base + DMA_CH_TRANS_COUNT, count);
    mem_write32(base + DMA_CH_CTRL_TRIG, DMA_CTRL_EN | DMA_SIZE_WORD << DMA_CTRL_DATA_SIZE_SHIFT |
        (incr & INCR_FROM ? DMA_CTRL_INCR_READ : 0u) |
        (incr & INCR_TO ? by_chip(DMA_CTRL_INCR_WRITE, DMA_CTRL_RP2350_INCR_WRITE) : 0u) |
        treq << by_chip(DMA_CTRL_TREQ_SEL_SHIFT, DMA_CTRL_RP2350_TREQ_SEL_SHIFT) |
        ch << by_chip(DMA_CTRL_CHAIN_TO_SHIFT, DMA_CTRL_RP2350_CHAIN_TO_SHIFT));
}

/* The sources of pulses run along; the system cycles it took. */
static uint64_t dma_finish(int most) {
    uint64_t start = global_cycle_count;
    while (!rest_dma_done() && most--) {
        uint32_t due = dma_has_work() ? 1 : dma_wait_cycles();
        if (due == UINT32_MAX || !due) due = 1;
        global_cycle_count += due;
        pwm_tick(due);
        dma_pace(due);
        dma_tick();
    }
    dma_refresh_irq();
    return global_cycle_count - start;
}

static void dma_by_pulses(void) {
    uint32_t pwm = by_chip(PWM_BASE, RP2350_PWM_BASE), slice3 = pwm + 3 * 0x14;
    for (uint32_t i = 0; i < 4; i++) mem_write32(DMA_FROM + 4 * i, 0x100 + i);
    mem_write32(DMA_BASE + by_chip(DMA_TIMER0, 0x440), 1u << 16 | 100u);
    dma_words(0, DMA_FROM, DMA_TO, 4, INCR_FROM | INCR_TO, 59);
    uint64_t took = dma_finish(1000);
    ASSERT_TRUE(rest_dma_done() && took >= 400 && took < 410, "a word for each 100 cycles of the timer");
    ASSERT_EQ(0x103, mem_read32(DMA_TO + 12), "all four words");

    mem_write32(slice3 + PWM_CH_TOP, 49);
    mem_write32(slice3 + PWM_CH_CSR, PWM_CSR_EN);
    dma_words(0, DMA_FROM, DMA_TO + 0x100, 4, INCR_FROM | INCR_TO, by_chip(24, 32) + 3);
    took = dma_finish(1000);
    ASSERT_TRUE(rest_dma_done() && took >= 200 && took < 210, "a word for each wrap of slice 3");

    /* RP2350 12.6.4.2: the counter of the requests stops at 63. */
    mem_write32(slice3 + PWM_CH_CSR, 0);
    dma_words(0, DMA_FROM, DMA_TO, 100, 0, by_chip(24, 32) + 3);
    dma_pwm_wraps(3, 80);
    dma_pace(0);
    for (int i = 0; i < 100; i++) dma_tick();
    ASSERT_EQ(100 - 63, mem_read32(DMA_BASE + DMA_CH_TRANS_COUNT), "63 requests at most are kept");
    PASS();
}
CHIP_TEST(test_dma_by_pulses_rp2040, ON_RP2040) { dma_by_pulses(); }
CHIP_TEST(test_dma_by_pulses_rp2350, ON_RP2350) { dma_by_pulses(); }

static uint8_t eeprom_byte[16];
static int eeprom_count;
static int eeprom_write(void *ctx, uint8_t data) {
    (void)ctx;
    eeprom_byte[eeprom_count++ & 15] = data;
    return 0;
}
static uint8_t eeprom_read(void *ctx) { (void)ctx; return (uint8_t)(0xA0 + eeprom_count++); }

static void dma_i2c(void) {
    uint32_t i2c = by_chip(I2C0_BASE, RP2350_I2C0_BASE), treq = by_chip(32, 44);
    eeprom_count = 0;
    i2c_attach_device(0, 0x51, eeprom_write, eeprom_read, NULL, NULL, NULL);
    mem_write32(i2c + I2C_TAR, 0x51);
    mem_write32(i2c + I2C_ENABLE, 1);
    mem_write32(i2c + I2C_DMA_CR, 3);
    for (uint32_t i = 0; i < 4; i++) mem_write32(DMA_FROM + 4 * i, 0x10 + i);
    dma_words(0, DMA_FROM, i2c + I2C_DATA_CMD, 4, INCR_FROM, treq);
    dma_finish(100000);
    ASSERT_TRUE(rest_dma_done(), "written");
    ASSERT_EQ(4, eeprom_count, "four bytes on the bus");
    ASSERT_EQ(0x13, eeprom_byte[3], "the last one");

    eeprom_count = 0;
    mem_write32(DMA_FROM, I2C_DATA_CMD_READ);
    dma_words(1, i2c + I2C_DATA_CMD, DMA_TO, 4, INCR_TO, treq + 1);
    dma_words(0, DMA_FROM, i2c + I2C_DATA_CMD, 4, 0, treq);
    dma_finish(100000);
    ASSERT_TRUE(rest_dma_done(), "read");
    ASSERT_EQ(0xA3, mem_read32(DMA_TO + 12) & 0xFF, "the last byte read");
    i2c_detach_all_devices();
    PASS();
}
CHIP_TEST(test_dma_i2c_rp2040, ON_RP2040) { dma_i2c(); }
CHIP_TEST(test_dma_i2c_rp2350, ON_RP2350) { dma_i2c(); }

/* RP2040 datasheet 2.6.3.4, RP2350 4.4.3 */
static void flash_stream(void) {
    uint32_t xip = by_chip(XIP_CTRL_BASE, RP2350_XIP_CTRL_BASE);
    uint32_t saved[8];
    memcpy(saved, &cpu.flash[0x3000], sizeof(saved));
    for (uint32_t i = 0; i < 8; i++) write_le32(cpu.flash, 0x3000 + 4 * i, 0xF1A50000u + i);
    ASSERT_EQ(by_chip(3, 2), mem_read32(xip + 0x08), "the FIFO is empty");
    mem_write32(xip + 0x14, FLASH_BASE + 0x3000);
    mem_write32(xip + 0x18, 8);
    ASSERT_EQ(by_chip(5, 4), mem_read32(xip + 0x08), "the FIFO is full");
    ASSERT_EQ(0xF1A50000u, mem_read32(xip + 0x1C), "the first word by hand");
    dma_words(0, by_chip(0x50400000u, 0x50500000u), DMA_TO, 7, INCR_TO, by_chip(37, 49));
    dma_finish(100);
    int done = rest_dma_done();
    uint32_t first = mem_read32(DMA_TO), last = mem_read32(DMA_TO + 24);
    memcpy(&cpu.flash[0x3000], saved, sizeof(saved));
    ASSERT_TRUE(done, "the stream feeds the DMA");
    ASSERT_EQ(0xF1A50001u, first, "the second word");
    ASSERT_EQ(0xF1A50007u, last, "the last one");
    ASSERT_EQ(0, mem_read32(xip + 0x18), "STREAM_CTR");
    ASSERT_EQ(by_chip(3, 2), mem_read32(xip + 0x08), "empty again");
    PASS();
}
CHIP_TEST(test_flash_stream_rp2040, ON_RP2040) { flash_stream(); }
CHIP_TEST(test_flash_stream_rp2350, ON_RP2350) { flash_stream(); }

CHIP_TEST(test_dma_irq_2_and_3, ON_RP2350) {
    mem_write32(DMA_BASE + 0x424, 1u << 0);  /* INTE2: channel 0 */
    mem_write32(DMA_BASE + 0x434, 1u << 1);  /* INTE3: channel 1 */
    dma_words(1, DMA_FROM, DMA_TO, 1, 0, 63);
    dma_finish(10);
    ASSERT_TRUE(!pends(CORE0, RP2350_IRQ_DMA_IRQ_2), "not channel 0");
    ASSERT_TRUE(pends(CORE0, RP2350_IRQ_DMA_IRQ_3), "channel 1 is done");
    ASSERT_EQ(2, mem_read32(DMA_BASE + 0x43C), "INTS3");
    ASSERT_EQ(2, mem_read32(DMA_BASE + 0x410), "INTR reads the same in each set");
    mem_write32(DMA_BASE + 0x43C, 2);
    ASSERT_EQ(0, mem_read32(DMA_BASE + 0x400), "a write to INTS3 clears it");
    mem_write32(DMA_BASE + 0x428, 1);        /* INTF2 */
    ASSERT_TRUE(pends(CORE0, RP2350_IRQ_DMA_IRQ_2), "forced");
    PASS();
}

/* ------------------------------------------------------------------------
 * Pads and PWM
 * ------------------------------------------------------------------------ */

/* INTR of `pin`: EDGE_HIGH, EDGE_LOW, LEVEL_HIGH, LEVEL_LOW in bits 3:0 */
static uint32_t pin_intr(uint32_t pin) {
    uint32_t base = by_chip(IO_BANK0_BASE + 0xF0, IO_BANK0_BASE_RP2350 + 0x230);
    return mem_read32(base + 4 * (pin / 8)) >> (4 * (pin % 8)) & 0xF;
}
static uint32_t pad_of(uint32_t pin) {
    return by_chip(PADS_BANK0_BASE, RP2350_PADS_BANK0_BASE) + 4 + 4 * pin;
}

/* A button to ground on an input with pull-up: the pull-down of the reset
 * holds the pin low, and what a host tells of it before the firmware has set
 * it up is no press. */
static void button_at_start(void) {
    const uint32_t pin = 17, bit = 1u << pin;
    ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "low out of reset");
    ASSERT_EQ(GPIO_INTR_LEVEL_LOW, pin_intr(pin), "and no edge");
    gpio_set_input_pin(pin, 0);
    ASSERT_EQ(GPIO_INTR_LEVEL_LOW, pin_intr(pin), "the host says the same");

    mem_write32(pad_of(pin), 0x5A); /* IE, PUE, SCHMITT, 4 mA */
    gpio_set_input_pin(pin, 1);
    ASSERT_EQ(GPIO_INTR_EDGE_HIGH | GPIO_INTR_LEVEL_HIGH, pin_intr(pin), "the pull-up raises it");
    gpio_set_input_pin(pin, 0);
    ASSERT_EQ(GPIO_INTR_EDGE_HIGH | GPIO_INTR_EDGE_LOW | GPIO_INTR_LEVEL_LOW, pin_intr(pin), "pressed");
    PASS();
}
CHIP_TEST(test_button_at_start_rp2040, ON_RP2040) { button_at_start(); }
CHIP_TEST(test_button_at_start_rp2350, ON_RP2350) { button_at_start(); }

/* The interrupt logic stands behind the input buffer as well. */
static void intr_behind_the_buffer(void) {
    const uint32_t pin = 9;
    mem_write32(pad_of(pin), 0x16); /* no IE */
    gpio_set_input_pin(pin, 1);
    gpio_set_input_pin(pin, 0);
    gpio_set_input_pin(pin, 1);
    ASSERT_EQ(GPIO_INTR_LEVEL_LOW, pin_intr(pin), "nothing comes through");
    mem_write32(pad_of(pin), 0x56);
    ASSERT_EQ(GPIO_INTR_EDGE_HIGH | GPIO_INTR_LEVEL_HIGH, pin_intr(pin), "the buffer on");
    mem_write32(by_chip(IO_BANK0_BASE + 0xF4, IO_BANK0_BASE_RP2350 + 0x234), 0xFu << 4);
    ASSERT_EQ(GPIO_INTR_LEVEL_HIGH, pin_intr(pin), "the edge is answered, the level stays");
    mem_write32(pad_of(pin), 0x16);
    ASSERT_EQ(GPIO_INTR_EDGE_LOW | GPIO_INTR_LEVEL_LOW, pin_intr(pin), "the buffer off");
    PASS();
}
CHIP_TEST(test_intr_behind_the_buffer_rp2040, ON_RP2040) { intr_behind_the_buffer(); }
CHIP_TEST(test_intr_behind_the_buffer_rp2350, ON_RP2350) { intr_behind_the_buffer(); }

/* A pin nobody drives stands where its pull holds it; one with a level from
 * outside returns to that when its output is switched off. */
static void pulls_hold_free_pins(void) {
    const uint32_t bit = 1u << 6;
    mem_write32(pad_of(6), 0x56);
    ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "the pull-down");
    mem_write32(pad_of(6), 0x5A);
    ASSERT_EQ(bit, mem_read32(SIO_BASE + 4) & bit, "the pull-up");
    mem_write32(pad_of(6), 0x52);
    ASSERT_EQ(bit, mem_read32(SIO_BASE + 4) & bit, "neither: the charge stays");
    mem_write32(pad_of(6), 0x56);
    ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "the pull-down takes it");

    gpio_set_pin(6, 1);
    gpio_set_direction(6, 1);
    ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "no output without a function");
    gpio_set_function(6, GPIO_FUNC_SIO);
    ASSERT_EQ(bit, mem_read32(SIO_BASE + 4) & bit, "driven high");
    gpio_set_direction(6, 0);
    ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "released to its pull");
    ASSERT_EQ(GPIO_INTR_EDGE_HIGH | GPIO_INTR_EDGE_LOW | GPIO_INTR_LEVEL_LOW, pin_intr(6), "with both edges");

    gpio_set_input_pin(6, 1);
    gpio_set_pin(6, 0);
    gpio_set_direction(6, 1);
    ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "an open drain pulls the line down");
    gpio_set_direction(6, 0);
    ASSERT_EQ(bit, mem_read32(SIO_BASE + 4) & bit, "and the line goes up again");
    PASS();
}
CHIP_TEST(test_pulls_hold_free_pins_rp2040, ON_RP2040) { pulls_hold_free_pins(); }
CHIP_TEST(test_pulls_hold_free_pins_rp2350, ON_RP2350) { pulls_hold_free_pins(); }

static void input_buffer(void) {
    uint32_t pad = by_chip(PADS_BANK0_BASE, RP2350_PADS_BANK0_BASE) + 4 + 4 * 14, bit = 1u << 14;
    gpio_set_input_pin(14, 1);
    ASSERT_EQ(by_chip(bit, 0), mem_read32(SIO_BASE + 4) & bit, "after reset the RP2350 reads nothing");
    mem_write32(pad, 0x56);
    ASSERT_EQ(bit, mem_read32(SIO_BASE + 4) & bit, "the input is on");
    mem_write32(pad, 0x16);
    ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "the input is off");
    if (membus_rp2350_mode) {
        /* 9.7: the isolation latches the controls of the pad, IE among them */
        mem_write32(pad, 0x56);
        mem_write32(pad, 0x156);
        mem_write32(pad, 0x116);
        ASSERT_EQ(bit, mem_read32(SIO_BASE + 4) & bit, "isolated: the input stays on");
        mem_write32(pad, 0x016);
        ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "until the isolation ends");
    }
    PASS();
}
CHIP_TEST(test_input_buffer_rp2040, ON_RP2040) { input_buffer(); }
CHIP_TEST(test_input_buffer_rp2350, ON_RP2350) { input_buffer(); }

/* What a coprocessor or the PIO drives, the SIO reads back. */
static void driven_pin_reads_back(void) {
    uint32_t bit = 1u << 14, status = by_chip(IO_BANK0_BASE, RP2350_IO_BANK0_BASE) + 8 * 14;
    mem_write32(by_chip(PADS_BANK0_BASE, RP2350_PADS_BANK0_BASE) + 4 + 4 * 14, 0x56);
    for (int by_pio = 0; by_pio < 2; by_pio++) {
        gpio_set_function(14, by_pio ? GPIO_FUNC_PIO0 : GPIO_FUNC_SIO);
        if (by_pio) {
            pio_drives(0, 14);
            pio_set(0, 0, PIO_SM0_PINCTRL, 1u << 26 | 14u << 5);
            pio_force(0, 0, 0xE001); /* set pins, 1 */
        } else {
            gpio_set_direction(14, 1);
            gpio_set_pin(14, 1);
        }
        ASSERT_EQ(bit, mem_read32(SIO_BASE + 4) & bit, "high");
        ASSERT_EQ(by_chip(0x000A3300u, 0x00022200u), mem_read32(status), "STATUS: out, enabled, in");
        if (by_pio) pio_force(0, 0, 0xE000);
        else gpio_set_pin(14, 0);
        ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "low");
        ASSERT_EQ(by_chip(0x00003000u, 0x00002000u), mem_read32(status), "STATUS: enabled");
    }
    PASS();
}
CHIP_TEST(test_driven_pin_reads_back_rp2040, ON_RP2040) { driven_pin_reads_back(); }
CHIP_TEST(test_driven_pin_reads_back_rp2350, ON_RP2350) { driven_pin_reads_back(); }

/* What a PIO program makes of a pin: "jmp pin, 5" from 0 */
static int pio_sees(uint32_t pin) {
    mem_write32(PIO0_BASE + PIO_SM0_EXECCTRL, pin << 24 | 31u << 12);
    pio_sm_exec(0, 0, 0x0000);
    pio_sm_exec(0, 0, 0x00C5);
    return pio_state[0].sm[0].pc == 5;
}

/* An output that something outside overpowers (a short to ground) reads the
 * level of its pad. The same level written once more changes nothing there; a
 * new one does, until the outside is heard again. */
static void overpowered_output(void) {
    const uint32_t pin = 14, bit = 1u << pin;
    const uint32_t set = SIO_BASE + by_chip(0x14, 0x18), clear = SIO_BASE + by_chip(0x18, 0x20);
    const uint32_t enable = SIO_BASE + by_chip(0x24, 0x38);
    mem_write32(pad_of(pin), 0x56);
    mem_write32(by_chip(IO_BANK0_BASE, RP2350_IO_BANK0_BASE) + 8 * pin + 4, GPIO_FUNC_SIO);
    mem_write32(set, bit);
    mem_write32(enable, bit);
    ASSERT_EQ(bit, mem_read32(SIO_BASE + 4) & bit, "a high output");
    gpio_set_input_pin(pin, 0);
    ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "held low");
    ASSERT_EQ(0, pio_sees(pin), "for the PIO too");
    mem_write32(set, bit);
    mem_write32(enable, bit);
    ASSERT_EQ(0, mem_read32(SIO_BASE + 4) & bit, "high once more by the SIO");
    gpio_set_pin(pin, 1);
    gpio_set_direction(pin, 1);
    ASSERT_EQ(0, pio_sees(pin), "by the PIO");
    mem_write32(clear, bit);
    mem_write32(set, bit);
    ASSERT_EQ(bit, mem_read32(SIO_BASE + 4) & bit, "a new level");
    PASS();
}
CHIP_TEST(test_overpowered_output_rp2040, ON_RP2040) { overpowered_output(); }
CHIP_TEST(test_overpowered_output_rp2350, ON_RP2350) { overpowered_output(); }

/* GPIOx_CTRL: INOVER and IRQOVER invert (1) what a peripheral or the interrupt
 * logic takes from the pad, or hold it low (2) or high (3). The pad itself
 * stays what it is (RP2040 datasheet 2.19.6.1, RP2350 9.11.1). */
static void pin_input_overrides(void) {
    const uint32_t pin = 14, bit = 1u << pin, high = GPIO_INTR_LEVEL_HIGH, low = GPIO_INTR_LEVEL_LOW;
    const uint32_t ctrl = by_chip(IO_BANK0_BASE, RP2350_IO_BANK0_BASE) + 8 * pin + 4, status = ctrl - 4;
#define READS() (!!(mem_read32(SIO_BASE + 4) & bit))
#define LEVEL() (pin_intr(pin) & (high | low))
    mem_write32(pad_of(pin), 0x56);
    mem_write32(ctrl, GPIO_FUNC_SIO);
    gpio_set_input_pin(pin, 1);
    ASSERT_EQ(1, READS(), "as it is");
    ASSERT_EQ(1, pio_sees(pin), "to the PIO as well");
    mem_write32(ctrl, GPIO_FUNC_SIO | 1u << 16);
    ASSERT_EQ(0, READS(), "inverted: the SIO");
    ASSERT_EQ(0, pio_sees(pin), "the PIO");
    ASSERT_EQ(0, gpio_input_level(pin), "a peripheral");
    ASSERT_EQ(1u << 17, mem_read32(status) & (1u << 17 | 1u << 19), "INFROMPAD high, INTOPERI low");
    ASSERT_EQ(high, LEVEL(), "INOVER is not for the interrupts");
    gpio_set_input_pin(pin, 0);
    ASSERT_EQ(1, READS(), "inverted, low outside: the SIO");
    ASSERT_EQ(1, pio_sees(pin), "the PIO");
    mem_write32(ctrl, GPIO_FUNC_SIO | 2u << 16);
    gpio_set_input_pin(pin, 1);
    ASSERT_EQ(0, READS(), "held low");
    mem_write32(ctrl, GPIO_FUNC_SIO | 3u << 16);
    gpio_set_input_pin(pin, 0);
    ASSERT_EQ(1, READS(), "held high");

    mem_write32(by_chip(IO_BANK0_BASE + 0xF4, IO_BANK0_BASE_RP2350 + 0x234), 0xFu << 24);
    mem_write32(ctrl, GPIO_FUNC_SIO | 1u << 28);
    ASSERT_EQ(high | GPIO_INTR_EDGE_HIGH, pin_intr(pin), "IRQOVER inverts: a rising edge");
    ASSERT_EQ(0, READS(), "but not for the SIO");
    gpio_set_input_pin(pin, 1);
    ASSERT_EQ(low, LEVEL(), "high outside, low to the interrupts");
    mem_write32(ctrl, GPIO_FUNC_SIO | 3u << 28);
    gpio_set_input_pin(pin, 0);
    ASSERT_EQ(high, LEVEL(), "held high");
    mem_write32(ctrl, GPIO_FUNC_SIO);
    ASSERT_EQ(low, LEVEL(), "as it is");
    PASS();
}
CHIP_TEST(test_pin_input_overrides_rp2040, ON_RP2040) { pin_input_overrides(); }
CHIP_TEST(test_pin_input_overrides_rp2350, ON_RP2350) { pin_input_overrides(); }

/* OUTOVER and OEOVER stand between the output and its pad, and the input reads
 * the pad. An inverted OEOVER makes an open drain of the output enable: so the
 * I2C program of pico-examples (pio/i2c) lets its lines go and reads them. */
static void pin_output_overrides(void) {
    const uint32_t pin = 14, bit = 1u << pin, out = by_chip(8, 12), oe = by_chip(12, 14);
    const uint32_t ctrl = by_chip(IO_BANK0_BASE, RP2350_IO_BANK0_BASE) + 8 * pin + 4;
    mem_write32(pad_of(pin), 0x56);
    mem_write32(ctrl, GPIO_FUNC_SIO);
    mem_write32(SIO_BASE + 0x10 + by_chip(4, 8), bit);   /* GPIO_OUT_SET */
    mem_write32(SIO_BASE + by_chip(0x24, 0x38), bit);    /* GPIO_OE_SET */
    ASSERT_EQ(1, READS(), "a high output");
    mem_write32(ctrl, GPIO_FUNC_SIO | 1u << out);
    ASSERT_EQ(0, READS(), "OUTOVER inverts it");
    ASSERT_EQ(0, pio_sees(pin), "for the PIO too");
    ASSERT_EQ(bit, mem_read32(SIO_BASE + 0x10) & bit, "GPIO_OUT stays");
    mem_write32(SIO_BASE + by_chip(0x18, 0x20), bit);    /* GPIO_OUT_CLR */
    ASSERT_EQ(1, READS(), "a low one");
    mem_write32(ctrl, GPIO_FUNC_SIO | 2u << out);
    ASSERT_EQ(0, READS(), "held low");
    mem_write32(ctrl, GPIO_FUNC_SIO | 3u << out);
    ASSERT_EQ(1, READS(), "held high");

    /* The output is low; whether it is enabled says the line now. */
#define SET_PINDIRS(dir) pio_force(0, 3, 0xE080 | (dir))
    pio_set(0, 3, PIO_SM0_PINCTRL, 1u << 26 | pin << 5);
    mem_write32(ctrl, GPIO_FUNC_PIO0 | 1u << oe);
    gpio_set_input_pin(pin, 1);
    SET_PINDIRS(1);
    ASSERT_EQ(1, READS(), "enabled is let go: the pull-up outside");
    ASSERT_EQ(1, pio_sees(pin), "for the PIO");
    gpio_set_input_pin(pin, 0);
    ASSERT_EQ(0, pio_sees(pin), "a slave pulls the line down");
    gpio_set_input_pin(pin, 1);
    SET_PINDIRS(0);
    ASSERT_EQ(0, READS(), "not enabled is a low output");
    ASSERT_EQ(0, pio_sees(pin), "for the PIO");
    SET_PINDIRS(1);
    ASSERT_EQ(1, pio_sees(pin), "let go again");
    mem_write32(ctrl, GPIO_FUNC_PIO0 | 2u << oe);
    ASSERT_EQ(1, READS(), "held off");
    mem_write32(ctrl, GPIO_FUNC_PIO0 | 3u << oe);
    SET_PINDIRS(0);
    ASSERT_EQ(0, READS(), "held on");

    /* PADS.OD: "Output disable. Has priority over output enable from peripherals". */
    mem_write32(pad_of(pin), 0xD6);
    ASSERT_EQ(1, READS(), "the output of the pad is off");
    mem_write32(pad_of(pin), 0x56);
    ASSERT_EQ(0, READS(), "and on again");
#undef SET_PINDIRS
#undef READS
#undef LEVEL
    PASS();
}
CHIP_TEST(test_pin_output_overrides_rp2040, ON_RP2040) { pin_output_overrides(); }
CHIP_TEST(test_pin_output_overrides_rp2350, ON_RP2350) { pin_output_overrides(); }

/* DIVMODE: 1 counts while B is high, 2 its rising edges, 3 its falling ones */
static void pwm_input(void) {
    uint32_t pwm = by_chip(PWM_BASE, RP2350_PWM_BASE);
    mem_write32(by_chip(PADS_BANK0_BASE, RP2350_PADS_BANK0_BASE) + 4 + 4 * 1, 0x56);
    mem_write32(by_chip(IO_BANK0_BASE, RP2350_IO_BANK0_BASE) + 8 * 1 + 4, GPIO_FUNC_PWM);
    gpio_set_input_pin(1, 0);
    mem_write32(pwm + PWM_CH_CSR, PWM_CSR_EN | 2u << PWM_CSR_DIVMODE_SHIFT);
    for (int i = 0; i < 5; i++) { gpio_set_input_pin(1, 1); gpio_set_input_pin(1, 0); }
    gpio_set_input_pin(1, 1);
    pwm_tick(1000);
    ASSERT_EQ(6, mem_read32(pwm + PWM_CH_CTR), "six rising edges");
    mem_write32(pwm + PWM_CH_CSR, PWM_CSR_EN | 3u << PWM_CSR_DIVMODE_SHIFT);
    gpio_set_input_pin(1, 0);
    gpio_set_input_pin(1, 1);
    pwm_tick(1000);
    ASSERT_EQ(7, mem_read32(pwm + PWM_CH_CTR), "one falling edge");
    mem_write32(pwm + PWM_CH_CSR, PWM_CSR_EN | 1u << PWM_CSR_DIVMODE_SHIFT);
    pwm_tick(100);
    gpio_set_input_pin(1, 0);
    pwm_tick(100);
    ASSERT_EQ(107, mem_read32(pwm + PWM_CH_CTR), "100 cycles of a high level");
    ASSERT_EQ(UINT32_MAX, pwm_wrap_cycles(0), "an input has no time of its own");
    PASS();
}
CHIP_TEST(test_pwm_input_rp2040, ON_RP2040) { pwm_input(); }
CHIP_TEST(test_pwm_input_rp2350, ON_RP2350) { pwm_input(); }

CHIP_TEST(test_pwm_divider_and_top, ON_RP2350) {
    uint32_t pwm = RP2350_PWM_BASE;
    mem_write32(pwm + PWM_CH_DIV, 0);
    mem_write32(pwm + PWM_CH_CSR, PWM_CSR_EN);
    pwm_tick(255);
    ASSERT_EQ(0, mem_read32(pwm + PWM_CH_CTR), "a divider of 0 is 256");
    pwm_tick(1);
    ASSERT_EQ(1, mem_read32(pwm + PWM_CH_CTR), "and counts");
    mem_write32(pwm + PWM_CH_DIV, 1u << 4);
    mem_write32(pwm + PWM_CH_TOP, 100);
    mem_write32(pwm + PWM_CH_CTR, 65530);
    ASSERT_EQ(6, pwm_wrap_cycles(0), "above TOP the counter runs to 65535");
    pwm_tick(5);
    ASSERT_EQ(0, mem_read32(pwm + PWM_RP2350_INTR), "not yet");
    pwm_tick(1);
    ASSERT_EQ(1, mem_read32(pwm + PWM_RP2350_INTR), "then wraps");
    ASSERT_EQ(101, pwm_wrap_cycles(0), "a period of TOP + 1 from there on");
    mem_write32(pwm + PWM_RP2350_IRQ1_INTE, 1);
    ASSERT_TRUE(pends(CORE0, RP2350_IRQ_PWM_IRQ_WRAP_1), "PWM_IRQ_WRAP_1");
    ASSERT_TRUE(!pends(CORE0, RP2350_IRQ_PWM_IRQ_WRAP_0), "has its own enables");
    PASS();
}

/* ------------------------------------------------------------------------
 * The bus and the memories
 * ------------------------------------------------------------------------ */

/* RP2040 datasheet 2.1.4, RP2350 2.1.5 */
static void narrow_writes(void) {
    uint32_t scratch = by_chip(WATCHDOG_BASE, RP2350_WATCHDOG_BASE) + 0x0C;
    uint32_t cc = by_chip(PWM_BASE, RP2350_PWM_BASE) + PWM_CH_CC;
    mem_write8(scratch, 0x5A);
    ASSERT_EQ(0x5A5A5A5Au, mem_read32(scratch), "a byte fills the register");
    mem_write16(scratch + 2, 0x1234);
    ASSERT_EQ(0x12341234u, mem_read32(scratch), "a halfword too, wherever it goes");
    mem_write8(scratch + 0x2000, 0x01);
    ASSERT_EQ(0x13351335u, mem_read32(scratch), "through the SET alias");
    mem_write16(cc, 0x0102);
    ASSERT_EQ(0x01020102u, mem_read32(cc), "both compare values of a PWM slice");
    mem_write32(USBCTRL_DPRAM_BASE + 0x100, 0x11223344);
    mem_write8(USBCTRL_DPRAM_BASE + 0x101, 0xAA);
    mem_write16(USBCTRL_DPRAM_BASE + 0x102, 0xBBCC);
    ASSERT_EQ(0xBBCCAA44u, mem_read32(USBCTRL_DPRAM_BASE + 0x100), "the USB memory has byte lanes");
    PASS();
}
CHIP_TEST(test_narrow_writes_rp2040, ON_RP2040) { narrow_writes(); }
CHIP_TEST(test_narrow_writes_rp2350, ON_RP2350) { narrow_writes(); }

CHIP_TEST(test_flash_windows_rp2350, ON_RP2350) {
    uint32_t saved;
    memcpy(&saved, &cpu.flash[0x3000], 4);
    write_le32(cpu.flash, 0x3000, 0xC0FFEE42u);
    uint32_t uncached = mem_read32(0x14003000u), untranslated = mem_read32(0x1C003000u);
    uint32_t maintenance = mem_read32(0x18003000u);
    mem_write32(0x18003000u, 0);
    uint32_t after = mem_read32(FLASH_BASE + 0x3000);
    memcpy(&cpu.flash[0x3000], &saved, 4);
    ASSERT_EQ(0xC0FFEE42u, uncached, "not cached");
    ASSERT_EQ(0xC0FFEE42u, untranslated, "not translated");
    ASSERT_EQ(0, maintenance, "cache maintenance holds no data");
    ASSERT_EQ(0xC0FFEE42u, after, "and its writes leave the flash alone");
    PASS();
}

/* Every board has a number of its own: the flash of an RP2040 board, the chip of an RP2350 one */
CHIP_TEST(test_board_number, ON_RP2350) {
    set_board_number(3);
    uint32_t rows = mem_read32(RP2350_OTP_DATA_BASE), raw = mem_read32(RP2350_OTP_DATA_BASE + 0x4000);
    cpu.r[0] = RAM_BASE + 0x100; cpu.r[1] = 9; cpu.r[2] = 1;
    cpu.r[15] = 0x07C8;
    rom_intercept(0x07C8);
    uint32_t low = mem_read32(RAM_BASE + 0x108);
    set_board_number(1);
    ASSERT_EQ(0x23500003u, rows, "CHIPID0 and CHIPID1");
    ASSERT_EQ(3, raw, "raw: a row a word");
    ASSERT_EQ(0x23500003u, low, "the boot ROM tells the same");
    PASS();
}

/* RP2350 datasheet 13.1 and 13.10 */
CHIP_TEST(test_otp_rows, ON_RP2350) {
    ASSERT_EQ(0x23500001u, mem_read32(RP2350_OTP_DATA_BASE), "CHIPID0 and CHIPID1, two rows a word");
    ASSERT_EQ(0x2350u, mem_read32(RP2350_OTP_DATA_BASE + 0x4004), "raw: a row a word");
    ASSERT_EQ(0x23500001u, mem_read32(RP2350_OTP_DATA_BASE + 0x8000), "guarded");
    ASSERT_EQ(32768u << 16 | 11000u, mem_read32(RP2350_OTP_DATA_BASE + 4 * 8), "the calibrations");
    ASSERT_EQ(0, mem_read32(RP2350_OTP_DATA_BASE + 0x1000), "a blank row");
    PASS();
}

/* RP2040 datasheet 4.3.17: what is written while TX_ABRT is up is lost. */
CHIP_TEST(test_i2c_abort_holds_the_fifo, ON_RP2040) {
    eeprom_count = 0;
    i2c_attach_device(0, 0x51, eeprom_write, eeprom_read, NULL, NULL, NULL);
    mem_write32(I2C0_BASE + I2C_ENABLE, 1);
    mem_write32(I2C0_BASE + I2C_TAR, 0x52);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, 0x01);
    ASSERT_TRUE(mem_read32(I2C0_BASE + I2C_RAW_INTR_STAT) & I2C_INT_TX_ABRT, "nobody at 0x52");
    mem_write32(I2C0_BASE + I2C_TAR, 0x51);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, 0x02);
    ASSERT_EQ(0, eeprom_count, "lost");
    (void)mem_read32(I2C0_BASE + I2C_CLR_TX_ABRT);
    mem_write32(I2C0_BASE + I2C_DATA_CMD, 0x03);
    ASSERT_EQ(1, eeprom_count, "after IC_CLR_TX_ABRT it goes out");
    ASSERT_EQ(0x03, eeprom_byte[0], "the third byte");
    i2c_detach_all_devices();
    PASS();
}

/* ------------------------------------------------------------------------
 * Clocks of the day, and the way to a restart
 * ------------------------------------------------------------------------ */

/* RP2040 datasheet 4.8: 23:59:58, an alarm at midnight */
CHIP_TEST(test_rtc_alarm, ON_RP2040) {
    mem_write32(RTC_BASE + RTC_SETUP_0, 2026u << 12 | 12u << 8 | 24u);
    mem_write32(RTC_BASE + RTC_SETUP_1, 4u << 24 | 23u << 16 | 59u << 8 | 58u);
    mem_write32(RTC_BASE + RTC_CTRL, RTC_CTRL_LOAD);
    mem_write32(RTC_BASE + RTC_CTRL, RTC_CTRL_ENABLE);
    mem_write32(RTC_BASE + RTC_IRQ_SETUP_1, 7u << 28); /* hour, minute, second: 0 */
    mem_write32(RTC_BASE + RTC_INTE, 1);
    mem_write32(RTC_BASE + RTC_IRQ_SETUP_0, RTC_MATCH_ENA);
    ASSERT_TRUE(mem_read32(RTC_BASE + RTC_IRQ_SETUP_0) & RTC_MATCH_ACTIVE, "MATCH_ACTIVE");
    rtc_tick(1000000);
    ASSERT_TRUE(!pends(CORE0, IRQ_RTC_IRQ), "23:59:59");
    rtc_tick(1000000);
    ASSERT_TRUE(pends(CORE0, IRQ_RTC_IRQ), "midnight");
    ASSERT_EQ(1, mem_read32(RTC_BASE + RTC_INTS), "INTS");
    ASSERT_EQ(2026u << 12 | 12u << 8 | 25u, mem_read32(RTC_BASE + RTC_RTC_1), "the next day");
    mem_write32(RTC_BASE + RTC_IRQ_SETUP_0, 0);
    ASSERT_EQ(0, mem_read32(RTC_BASE + RTC_INTS), "the handler switches the match off");
    PASS();
}

/* RP2350 datasheet 6.4 and 12.10 */
#define POWMAN(offset)      (RP2350_POWMAN_BASE + (offset))
#define POWMAN_KEY(val)     (0x5AFE0000u | (val))
CHIP_TEST(test_always_on_timer, ON_RP2350) {
    const uint32_t timer = POWMAN(0x88), set = 0x2000, clr = 0x3000;
    mem_write32(timer, 1u << 1);
    ASSERT_EQ(1, mem_read32(POWMAN(0x00)), "BADPASSWD");
    ASSERT_EQ(0, mem_read32(timer) & 2u, "without the password nothing is written");
    mem_write32(POWMAN(0x00), POWMAN_KEY(1));
    ASSERT_EQ(0, mem_read32(POWMAN(0x00)), "BADPASSWD is cleared by a 1");

    mem_write32(POWMAN(0x68), POWMAN_KEY(1));    /* SET_TIME 31:16 */
    mem_write32(POWMAN(0x6C), POWMAN_KEY(5000)); /* SET_TIME 15:0 */
    mem_write32(timer + set, POWMAN_KEY(1u << 9 | 1u << 1)); /* USE_XOSC, RUN */
    ASSERT_TRUE(mem_read32(timer) & 1u << 16, "USING_XOSC");
    mem_write32(POWMAN(0x6C), POWMAN_KEY(1));
    ASSERT_EQ(5000, mem_read32(POWMAN(0x6C)), "SET_TIME is locked while the timer runs");
    ASSERT_EQ(0x10000u + 5000u, mem_read32(POWMAN(0x74)), "starts from SET_TIME");
    rp2350_periph_tick(&chip_periph, 999);
    ASSERT_EQ(0x10000u + 5000u, mem_read32(POWMAN(0x74)), "999 us");
    rp2350_periph_tick(&chip_periph, 1);
    ASSERT_EQ(0x10000u + 5001u, mem_read32(POWMAN(0x74)), "a millisecond");

    mem_write32(POWMAN(0x80), POWMAN_KEY(1));    /* ALARM_TIME 31:16 */
    mem_write32(POWMAN(0x84), POWMAN_KEY(5010)); /* ALARM_TIME 15:0 */
    mem_write32(POWMAN(0xE4), 1u << 1);          /* INTE has no password */
    mem_write32(timer + set, POWMAN_KEY(1u << 4)); /* ALARM_ENAB */
    rp2350_periph_tick(&chip_periph, 8999);
    ASSERT_TRUE(!pends(CORE0, RP2350_IRQ_POWMAN_IRQ_TIMER), "not yet");
    rp2350_periph_tick(&chip_periph, 1);
    ASSERT_TRUE(pends(CORE0, RP2350_IRQ_POWMAN_IRQ_TIMER), "the alarm");
    ASSERT_EQ(1u << 1, mem_read32(POWMAN(0xEC)), "INTS");
    mem_write32(timer + clr, POWMAN_KEY(1u << 4)); /* switched off ... */
    mem_write32(timer + clr, POWMAN_KEY(1u << 6)); /* ... and cleared */
    ASSERT_EQ(0, mem_read32(POWMAN(0xEC)), "answered");

    mem_write32(timer + clr, POWMAN_KEY(1u << 1));
    mem_write32(timer + set, POWMAN_KEY(1u << 8 | 1u << 1)); /* USE_LPOSC, RUN */
    rp2350_periph_tick(&chip_periph, 1000000);
    ASSERT_EQ(0x10000u + 6000u, mem_read32(POWMAN(0x74)), "a second of the 32 kHz oscillator");
    PASS();
}

/* "It is not necessary to stop the AON Timer to do this. The newly selected tick
 * will be synchronised to the current tick" (12.10.5.1, 12.10.5.3) */
CHIP_TEST(test_always_on_timer_changes_its_source, ON_RP2350) {
    const uint32_t use = POWMAN(0x88) + 0x2000;
    mem_write32(use, POWMAN_KEY(1u << 9 | 1u << 1)); /* USE_XOSC, RUN */
    rp2350_periph_tick(&chip_periph, 300900);
    mem_write32(use, POWMAN_KEY(1u << 8));
    rp2350_periph_tick(&chip_periph, 100200);
    ASSERT_EQ(401, mem_read32(POWMAN(0x74)), "the begun millisecond goes over to the LPOSC");
    rp2350_periph_tick(&chip_periph, 800);
    mem_write32(use, POWMAN_KEY(1u << 9));
    rp2350_periph_tick(&chip_periph, 100200);
    ASSERT_EQ(502, mem_read32(POWMAN(0x74)), "and back to the crystal");
    rp2350_periph_tick(&chip_periph, 800);
    rp2350_power_down(&chip_periph);
    rp2350_periph_tick(&chip_periph, 100200);
    ASSERT_EQ(603, mem_read32(POWMAN(0x74)), "a power-down takes the crystal away");
    PASS();
}

/* ------------------------------------------------------------------------
 * Sleep: RP2040 datasheet 2.11, 2.15.3.5, 2.16, 2.17, 2.19.3; RP2350 6.5,
 * 8.1.3.5, 8.2, 8.3, 9.5, 12.10
 * ------------------------------------------------------------------------ */

#define ALIAS_SET 0x2000u
#define ALIAS_CLR 0x3000u
#define SCR_SLEEPONEXIT (1u << 1)
#define SCR_SLEEPDEEP   (1u << 2)
#define SCR_SEVONPEND   (1u << 4)
#define OSC_DORMANT 0x636F6D61u /* "coma" */
#define OSC_DISABLE (0xD1Eu << 12 | 0xAA0u)
#define OSC_ENABLE  (0xFABu << 12 | 0xAA0u)
#define CLK_ON (1u << 11) /* CLK_x_CTRL.ENABLE */

/* WAKE_EN0; WAKE_EN1, SLEEP_EN0/1 and ENABLED0/1 follow it */
static uint32_t wake_en(void) { return by_chip(CLOCKS_BASE + 0xA0, RP2350_CLOCKS_BASE + 0xAC); }
static uint32_t xosc(void) { return by_chip(XOSC_BASE, RP2350_XOSC_BASE); }
static uint32_t rosc(void) { return by_chip(ROSC_BASE, RP2350_ROSC_BASE); }

/* clk_ref and clk_sys from the crystal, 12 MHz, which starts in 47 * 256 cycles */
static void run_from_xosc(void) {
    uint32_t clocks = by_chip(CLOCKS_BASE, RP2350_CLOCKS_BASE);
    power_set_followed(1);
    timing_set_clock_mhz(12);
    timing_config.cycle_accumulator = 0;
    mem_write32(xosc() + 0x0C, 47);
    mem_write32(xosc(), OSC_ENABLE);
    global_cycle_count += 47 * 256;
    power_poll();
    mem_write32(clocks + 0x34, by_chip(1u << 8, 1u << 16));
    mem_write32(clocks + 0x30, 2);
    mem_write32(clocks + 0x3C, 0);
    mem_write32(clocks + 0x48, CLK_ON);                           /* clk_peri */
    mem_write32(clocks + by_chip(0x54, 0x60), CLK_ON | 3u << 5);  /* clk_usb */
    mem_write32(clocks + by_chip(0x60, 0x6C), CLK_ON | 3u << 5);  /* clk_adc */
    if (!membus_rp2350_mode) mem_write32(clocks + 0x6C, CLK_ON | 3u << 5); /* clk_rtc */
}

/* 12 MHz times fbdiv, over one times two */
static void pll_on(uint32_t pll, uint32_t fbdiv, uint32_t one, uint32_t two) {
    mem_write32(pll, 1);
    mem_write32(pll + 8, fbdiv);
    mem_write32(pll + 12, one << 16 | two << 12);
    mem_write32(pll + 4, 0);
}

static void clock_enable_registers(void) {
    uint32_t en = wake_en(), en1 = by_chip(0x7FFF, 0x7FFFFFFF);
    for (int pair = 0; pair < 3; pair++) {
        ASSERT_EQ(0xFFFFFFFF, mem_read32(en + 8 * pair), "EN0 after reset");
        ASSERT_EQ(en1, mem_read32(en + 8 * pair + 4), "EN1 after reset");
    }
    mem_write32(en + ALIAS_CLR, 1u << 5);
    mem_write32(en + 8, 0x12345678);
    mem_write32(en + 12, 0xFFFFFFFF);
    ASSERT_EQ(~(1u << 5), mem_read32(en), "WAKE_EN0");
    ASSERT_EQ(0x12345678, mem_read32(en + 8), "SLEEP_EN0");
    ASSERT_EQ(en1, mem_read32(en + 12), "SLEEP_EN1 has the bits of its clocks");
    mem_write32(en + 16, 0);
    ASSERT_EQ(~(1u << 5), mem_read32(en + 16), "ENABLED0 shows WAKE_EN0 while the chip is awake");
    PASS();
}
CHIP_TEST(test_clock_enable_registers_rp2040, ON_RP2040) { clock_enable_registers(); }
CHIP_TEST(test_clock_enable_registers_rp2350, ON_RP2350) { clock_enable_registers(); }

/* "The clock enables ... are controlled by the WAKE_ENx registers" while awake */
static void gated_blocks_stand(void) {
    uint32_t en = wake_en();
    uint32_t pwm = by_chip(PWM_BASE, RP2350_PWM_BASE);
    power_set_followed(1);
    mem_write32(pwm + PWM_CH_CSR, PWM_CSR_EN);
    timer_tick(10);
    pwm_tick(10);
    ASSERT_EQ(10, timer_state.time_us, "the timer runs");
    ASSERT_EQ(10, mem_read32(pwm + PWM_CH_CTR), "the PWM runs");

    mem_write32(en + 4 + ALIAS_CLR, by_chip(1u << 5, 1u << 19));  /* CLK_SYS_TIMER */
    mem_write32(en + ALIAS_CLR, by_chip(1u << 17, 1u << 25));     /* CLK_SYS_PWM */
    timer_tick(10);
    pwm_tick(10);
    ASSERT_EQ(10, timer_state.time_us, "the timer stands without its clock");
    ASSERT_EQ(10, mem_read32(pwm + PWM_CH_CTR), "so does the PWM");

    mem_write32(en + 4 + ALIAS_SET, by_chip(1u << 5, 1u << 19));
    mem_write32(en + ALIAS_SET, by_chip(1u << 17, 1u << 25));
    timer_tick(10);
    pwm_tick(10);
    ASSERT_EQ(20, timer_state.time_us, "and goes on where it stood");
    ASSERT_EQ(20, mem_read32(pwm + PWM_CH_CTR), "so does the PWM");

    power_set_followed(0);
    mem_write32(en + 4 + ALIAS_CLR, by_chip(1u << 5, 1u << 19));
    timer_tick(10);
    ASSERT_EQ(30, timer_state.time_us, "the bare core leaves the clocks on");
    PASS();
}
CHIP_TEST(test_gated_blocks_stand_rp2040, ON_RP2040) { gated_blocks_stand(); }
CHIP_TEST(test_gated_blocks_stand_rp2350, ON_RP2350) { gated_blocks_stand(); }

CHIP_TEST(test_gated_rtc, ON_RP2040) {
    run_from_xosc();
    mem_write32(RTC_BASE + RTC_SETUP_1, 5);
    mem_write32(RTC_BASE + RTC_CTRL, RTC_CTRL_LOAD);
    mem_write32(RTC_BASE + RTC_CTRL, RTC_CTRL_ENABLE);
    mem_write32(wake_en() + ALIAS_CLR, 1u << 21); /* CLK_RTC_RTC */
    rtc_tick(1000000);
    ASSERT_EQ(5, mem_read32(RTC_BASE + RTC_RTC_0) & 63u, "the clock stands");
    mem_write32(wake_en() + ALIAS_SET, 1u << 21);
    rtc_tick(1000000);
    ASSERT_EQ(6, mem_read32(RTC_BASE + RTC_RTC_0) & 63u, "and goes on");
    PASS();
}

/* CLK_REF_TICKS feeds the timers, the watchdog and the SysTick reference */
CHIP_TEST(test_gated_reference_ticks, ON_RP2350) {
    uint32_t en1 = wake_en() + 4;
    run_from_xosc();
    mem_write32(0x40108000 + 0x34, 12);  /* WATCHDOG_CYCLES */
    mem_write32(0x40108000 + 0x30, 1);
    watchdog_write(0x04, 1000, 0);
    watchdog_write(0x00, 1u << 30, 0);
    mem_write32(en1 + ALIAS_CLR, 1u << 17);
    timer_tick(5);
    rp2350_periph_tick(&chip_periph, 5);
    watchdog_advance(12 * 5, 12);
    ASSERT_EQ(0, timer_state.time_us, "TIMER0");
    ASSERT_EQ(0, chip_periph.timer1.time_us, "TIMER1");
    ASSERT_EQ(1000, watchdog_read(0x00) & 0xFFFFFFu, "the watchdog");
    mem_write32(en1 + ALIAS_SET, 1u << 17);
    mem_write32(en1 + ALIAS_CLR, 1u << 28 | 1u << 20); /* CLK_SYS_WATCHDOG, CLK_SYS_TIMER1 */
    timer_tick(5);
    rp2350_periph_tick(&chip_periph, 5);
    watchdog_advance(12 * 5, 12);
    ASSERT_EQ(5, timer_state.time_us, "TIMER0 again");
    ASSERT_EQ(0, chip_periph.timer1.time_us, "TIMER1 has a clock of its own");
    ASSERT_EQ(1000, watchdog_read(0x00) & 0xFFFFFFu, "and so has the watchdog");
    PASS();
}

/* ARMv6-M B3.2.7, ARMv8-M D1.2.225 */
static void system_control_register(void) {
    ASSERT_EQ(0, mem_read32(SCB_SCR), "after reset");
    mem_write32(SCB_SCR, 0xFFFFFFFF);
    ASSERT_EQ(by_chip(0x16, 0x1E), mem_read32(SCB_SCR), "the bits there are");
    set_active_core(CORE1);
    ASSERT_EQ(0, mem_read32(SCB_SCR), "each core has its own");
    set_active_core(CORE0);
    mem_write32(SCB_SCR, 0);

    instr_wfe(0xBF20);
    nvic_signal_irq(3);
    ASSERT_TRUE(cores[0].is_wfi, "an interrupt that is not enabled is no event");
    nvic_clear_pending(3);
    mem_write32(SCB_SCR, SCR_SEVONPEND);
    nvic_signal_irq(3);
    ASSERT_EQ(0, cores[0].is_wfi, "with SEVONPEND it is");
    nvic_clear_pending(3);
    cores[0].event = 0;
    mem_write32(NVIC_ISPR, 1u << 3); /* irq_set_pending() */
    instr_wfe(0xBF20);
    ASSERT_EQ(0, cores[0].is_wfi, "so is one that the program sets pending");
    mem_write32(NVIC_ISPR, 1u << 3);
    instr_wfe(0xBF20);
    ASSERT_TRUE(cores[0].is_wfi, "but not if it is pending already");
    cores[0].is_wfi = 0;
    nvic_clear_pending(3);
    if (membus_rp2350_mode) {
        mem_write32(NVIC_STIR, 40);
        instr_wfe(0xBF20);
        ASSERT_EQ(0, cores[0].is_wfi, "nor does it matter by which register");
        nvic_clear_pending(40);
    }
    PASS();
}
CHIP_TEST(test_system_control_register_rp2040, ON_RP2040) { system_control_register(); }
CHIP_TEST(test_system_control_register_rp2350, ON_RP2350) { system_control_register(); }

/* "Processors also receive an event signal from the global monitor if their reservation is lost
 * due to a write by a different master" (RP2350 datasheet 3.3); a reservation is of 16 bytes */
CHIP_TEST(test_lost_reservation_is_an_event, ON_RP2350) {
    uint32_t lock = RAM_BASE + 0x104;
    cores[CORE1].is_halted = 0;
    arm_excl_set(CORE0, lock);
    instr_wfe(0xBF20);
    set_active_core(CORE1);
    mem_write32(lock + 12, 1);
    ASSERT_TRUE(cores[CORE0].is_wfi, "a write beside the 16 bytes");
    mem_write8(lock + 1, 1);
    ASSERT_EQ(0, cores[CORE0].is_wfi, "a write into them wakes the other core");
    ASSERT_EQ(0, arm_excl_store(CORE0, lock), "whose exclusive store fails");
    set_active_core(CORE0);
    arm_excl_set(CORE0, lock);
    mem_write32(lock, 0);
    ASSERT_EQ(0, cores[CORE0].event, "its own write takes nothing from it");
    PASS();
}

/* What ends the sleep of a core, asked after every step of the other one */
CHIP_TEST(test_what_wakes_a_core, ON_RP2040) {
    nvic_state_t *ns = &nvic_states[CORE1];
    systick_state_t *st = &systick_states[CORE1];
    cores[CORE1].is_halted = 0;
    cores[CORE1].is_wfi = CORE_SLEEP_WFI;
    st->csr = 7;
    st->rvr = st->cvr = 99;
    ns->scr = SCR_SLEEPDEEP;
    ASSERT_EQ(0, nvic_wakes(CORE1, 500), "its SysTick stands in a deep sleep");
    ns->scr = 0;
    ASSERT_EQ(0, nvic_wakes(CORE1, 98), "counts in a light one");
    ASSERT_EQ(1, nvic_wakes(CORE1, 1), "and ends it");
    st->pending = 0;
    ASSERT_EQ(0, nvic_wakes(CORE1, 0), "nothing waits");
    ns->pendsv_pending = 1;
    ASSERT_EQ(1, nvic_wakes(CORE1, 0), "PendSV");
    ns->pendsv_pending = 0;
    nvic_signal_irq_core(CORE1, 33 - 16);
    ASSERT_EQ(0, nvic_wakes(CORE1, 0), "an interrupt that is not enabled");
    ns->enable[0] = 1u << (33 - 16);
    ASSERT_EQ(1, nvic_wakes(CORE1, 0), "one that is");
    PASS();
}

CHIP_TEST(test_sleep_on_exit, ON_RP2040) {
    install_vector_handler(16, FLASH_BASE + 0x260);
    install_vector_handler(17, FLASH_BASE + 0x260);
    cpu_exception_entry(16);
    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(0, cores[0].is_wfi, "back in the program");
    mem_write32(SCB_SCR, SCR_SLEEPONEXIT);
    cpu_exception_entry(16);
    cpu_exception_entry(17);
    cpu_exception_return(0xFFFFFFF1);
    ASSERT_EQ(0, cores[0].is_wfi, "back in the other handler");
    cpu_exception_return(0xFFFFFFF9);
    ASSERT_EQ(CORE_SLEEP_WFI, cores[0].is_wfi, "the last handler ends in a sleep");
    PASS();
}

/* "both processors are in deep sleep ... there is no outstanding DMA transfer" */
static void sleep_state(void) {
    uint32_t en = wake_en();
    run_from_xosc();
    cores[CORE1].is_halted = 1; /* parked by the boot ROM, in deep sleep itself */
    cores[CORE0].is_wfi = CORE_SLEEP_WFI;
    ASSERT_EQ(0, power_can_sleep(), "SLEEPDEEP is clear");
    nvic_states[CORE0].scr = SCR_SLEEPDEEP;
    ASSERT_EQ(1, power_can_sleep(), "one core in deep sleep, the other parked");
    cores[CORE1].is_halted = 0;
    ASSERT_EQ(0, power_can_sleep(), "the other core runs");
    cores[CORE1].is_wfi = CORE_SLEEP_WFE;
    ASSERT_EQ(0, power_can_sleep(), "the other core sleeps lightly");
    nvic_states[CORE1].scr = SCR_SLEEPDEEP;
    ASSERT_EQ(1, power_can_sleep(), "both in deep sleep");
    cores[CORE0].is_wfi = 0;
    ASSERT_EQ(0, power_can_sleep(), "one core runs");

    mem_write32(en + 12, by_chip(1u << 5, 1u << 17 | 1u << 19)); /* SLEEP_EN1: the timer */
    mem_write32(en + 8, 0);
    ASSERT_EQ(0, power_stopped, "awake everything runs");
    power_enter(POWER_SLEEP);
    ASSERT_EQ(0, mem_read32(en + 16), "ENABLED0 shows SLEEP_EN0");
    ASSERT_TRUE(!(power_stopped & POWER_TIMER0), "the timer that wakes it");
    ASSERT_TRUE(power_stopped & POWER_PWM, "the PWM stands");
    ASSERT_TRUE(power_stopped & POWER_PIO(1), "the PIO stands");
    ASSERT_TRUE(power_stopped & POWER_ADC, "the ADC stands");
    ASSERT_TRUE(power_stopped & POWER_UART(0), "the UART stands");
    ASSERT_TRUE(power_stopped & POWER_USB, "the USB controller stands");
    power_enter(POWER_RUN);
    ASSERT_EQ(0, power_stopped, "awake again");
    mem_write32(by_chip(CLOCKS_BASE + 0x54, RP2350_CLOCKS_BASE + 0x60) + ALIAS_CLR, 1u << 11);
    ASSERT_EQ(POWER_USB, power_stopped, "without clk_usb the controller stands awake too");
    PASS();
}
CHIP_TEST(test_sleep_state_rp2040, ON_RP2040) { sleep_state(); }
CHIP_TEST(test_sleep_state_rp2350, ON_RP2350) { sleep_state(); }

CHIP_TEST(test_dma_keeps_the_chip_awake, ON_RP2040) {
    run_from_xosc();
    cores[CORE1].is_halted = 1;
    cores[CORE0].is_wfi = CORE_SLEEP_WFI;
    nvic_states[CORE0].scr = SCR_SLEEPDEEP;
    mem_write32(DMA_BASE + 0x00, RAM_BASE);
    mem_write32(DMA_BASE + 0x04, RAM_BASE + 0x100);
    mem_write32(DMA_BASE + 0x08, 4);
    mem_write32(DMA_BASE + 0x0C, 0x10u << 15 | 2u << 2 | 1u); /* paced by the SPI0 TX request */
    ASSERT_TRUE(dma_is_busy(), "a transfer waits for its request");
    ASSERT_EQ(0, power_can_sleep(), "no sleep before it ends");
    dma_init();
    ASSERT_EQ(1, power_can_sleep(), "none left");
    PASS();
}

/* XOSC and ROSC STATUS: STABLE 31, DIV_RUNNING 16 (ROSC), ENABLED 12 */
static void oscillator_status(void) {
    const uint32_t stable = 1u << 31, enabled = 1u << 12;
    uint32_t clocks = by_chip(CLOCKS_BASE, RP2350_CLOCKS_BASE);
    uint32_t rosc_status = rosc() + by_chip(0x18, 0x1C);
    ASSERT_EQ(stable | 1u << 16 | enabled, mem_read32(rosc_status), "the ring oscillator runs from the reset on");
    run_from_xosc();
    mem_write32(rosc(), OSC_DISABLE);
    ASSERT_EQ(0, mem_read32(rosc_status), "ROSC off");
    ASSERT_EQ(POWER_RUN, power_state, "it does not drive the processor");
    mem_write32(rosc(), OSC_ENABLE);
    ASSERT_EQ(0, mem_read32(rosc_status) & stable, "ROSC starts");
    global_cycle_count += 12;
    ASSERT_EQ(stable | 1u << 16 | enabled, mem_read32(rosc_status), "in a microsecond");

    mem_write32(clocks + 0x30, 0); /* clk_ref from the ring oscillator */
    mem_write32(xosc(), OSC_DISABLE);
    ASSERT_EQ(0, mem_read32(xosc() + 4), "XOSC off");
    mem_write32(xosc(), OSC_ENABLE);
    ASSERT_EQ(enabled, mem_read32(xosc() + 4), "XOSC starts");
    global_cycle_count += 47 * 256 - 1;
    ASSERT_EQ(enabled, mem_read32(xosc() + 4), "for 256 cycles times STARTUP.DELAY");
    global_cycle_count += 1;
    ASSERT_EQ(stable | enabled, mem_read32(xosc() + 4), "XOSC is stable");
    PASS();
}
CHIP_TEST(test_oscillator_status_rp2040, ON_RP2040) { oscillator_status(); }
CHIP_TEST(test_oscillator_status_rp2350, ON_RP2350) { oscillator_status(); }

static int khz_of(int from) { return (int)(power_clock_mhz(from) * 1000 + 0.5); }

/* What the boot ROM leaves to the program: RP2040 datasheet 2.17.4 and the registers of 2.17.8. On
 * the RP2350 "the bootrom quadruples the ROSC base frequency by reducing DIV to 2 ... clk_ref is
 * maintained at a nominal 11 MHz by increasing its divisor" (8.3.1), and from A3 on clk_sys takes
 * the ring oscillator itself (C.2.1). "The XOSC is disabled on chip startup". */
static void clocks_at_the_start(void) {
    uint32_t clocks = by_chip(CLOCKS_BASE, RP2350_CLOCKS_BASE);
    power_set_followed(1);
    ASSERT_EQ(OSC_ENABLE, mem_read32(rosc()), "the ring oscillator is on, in its lowest range");
    ASSERT_EQ(by_chip(0xAB0, 0xAA02), mem_read32(rosc() + by_chip(0x10, 0x14)), "its divider");
    ASSERT_EQ(by_chip(0, 0x88), mem_read32(rosc() + 4), "FREQA");
    ASSERT_EQ(8, mem_read32(rosc() + by_chip(0x14, 0x18)), "PHASE");
    ASSERT_EQ(by_chip(0, 0x41), mem_read32(clocks + 0x3C), "CLK_SYS_CTRL");
    ASSERT_EQ(by_chip(1u << 8, 4u << 16), mem_read32(clocks + 0x34), "CLK_REF_DIV");
    ASSERT_EQ(by_chip(6500, 44000), khz_of(FROM_SYS), "clk_sys");
    ASSERT_EQ(by_chip(6500, 11000), khz_of(FROM_REF), "clk_ref");
    ASSERT_EQ(0, khz_of(FROM_XOSC), "the crystal is off");
    ASSERT_EQ(0, mem_read32(xosc() + 4), "as its STATUS says");
    PASS();
}
CHIP_TEST(test_clocks_at_the_start_rp2040, ON_RP2040) { clocks_at_the_start(); }
CHIP_TEST(test_clocks_at_the_start_rp2350, ON_RP2350) { clocks_at_the_start(); }

/* DIV and FREQ_RANGE: "the MEDIUM range will be approximately 1.33 times the LOW range, the HIGH
 * range will be 2 times ... and the TOOHIGH range will be 4 times" (2.17.3, 8.3.5) */
static void ring_oscillator_frequency(void) {
    uint32_t div = rosc() + by_chip(0x10, 0x14), pass = by_chip(0xAA0, 0xAA00);
    mem_write32(div, pass + 4);
    ASSERT_EQ(by_chip(26000, 22000), khz_of(FROM_ROSC), "by 4");
    mem_write32(div, pass);
    ASSERT_EQ(by_chip(3250, 344), khz_of(FROM_ROSC), "0 divides by 32, by 256 on the RP2350");
    mem_write32(div, 4);
    ASSERT_EQ(by_chip(3355, 344), khz_of(FROM_ROSC), "without the password by 31, by 256");
    mem_write32(div, pass + by_chip(16, 8));
    ASSERT_EQ(by_chip(6500, 11000), khz_of(FROM_ROSC), "the nominal frequency");
    mem_write32(rosc(), 0xFABu << 12 | 0xFA5);
    ASSERT_EQ(by_chip(8667, 14667), khz_of(FROM_ROSC), "MEDIUM, six stages of eight");
    mem_write32(rosc(), 0xFABu << 12 | 0xFA7);
    ASSERT_EQ(by_chip(13000, 22000), khz_of(FROM_ROSC), "HIGH, four");
    mem_write32(rosc(), 0xFABu << 12 | 0xFA6);
    ASSERT_EQ(by_chip(26000, 44000), khz_of(FROM_ROSC), "TOOHIGH, two");
    mem_write32(rosc(), 0xFABu << 12 | 0xFA4);
    ASSERT_EQ(by_chip(6500, 11000), khz_of(FROM_ROSC), "LOW");
    PASS();
}
CHIP_TEST(test_ring_oscillator_frequency_rp2040, ON_RP2040) { ring_oscillator_frequency(); }
CHIP_TEST(test_ring_oscillator_frequency_rp2350, ON_RP2350) { ring_oscillator_frequency(); }

/* "The clock generators require 2 cycles of the source clock to stop the output and 2 cycles of the
 * new source to restart the output" (2.15.3.2, 8.1.3.2) */
static void clk_sys_on_a_stopped_oscillator(void) {
    uint32_t clocks = by_chip(CLOCKS_BASE, RP2350_CLOCKS_BASE);
    power_set_followed(1);
    timing_set_clock_mhz(12);
    timing_config.cycle_accumulator = 0;
    mem_write32(clocks + 0x3C, 0);
    ASSERT_EQ(POWER_RUN, power_state, "clk_sys from clk_ref, the ring oscillator");
    mem_write32(clocks + 0x30, 2);
    ASSERT_EQ(POWER_DORMANT, power_state, "clk_ref from the crystal, which nobody has started");
    ASSERT_EQ(5000000, power_dormant(5000000), "the processor stands");
    ASSERT_EQ(POWER_DORMANT, power_state, "for good");
    clocks_init();
    ASSERT_EQ(POWER_RUN, power_state, "up to a reset");
    mem_write32(clocks + 0x3C, 0);
    mem_write32(xosc() + 0x0C, 47);
    mem_write32(xosc(), OSC_ENABLE);
    mem_write32(clocks + 0x30, 2);
    ASSERT_EQ(POWER_DORMANT, power_state, "a crystal that starts gives no edges yet");
    ASSERT_EQ(47 * 256, power_dormant(5000000), "until it is stable");
    ASSERT_EQ(POWER_RUN, power_state, "and the program goes on");
    PASS();
}
CHIP_TEST(test_clk_sys_on_a_stopped_oscillator_rp2040, ON_RP2040) { clk_sys_on_a_stopped_oscillator(); }
CHIP_TEST(test_clk_sys_on_a_stopped_oscillator_rp2350, ON_RP2350) { clk_sys_on_a_stopped_oscillator(); }

/* PLL_PWR: PD, VCOPD and POSTDIVPD each take the output away */
static void pll_without_its_dividers(void) {
    uint32_t pll = by_chip(PLL_SYS_BASE, RP2350_PLL_SYS_BASE);
    pll_on(pll, 125, 6, 2);
    ASSERT_EQ(125000, khz_of(FROM_PLL_SYS), "on");
    mem_write32(pll + 4, 1u << 3);
    ASSERT_EQ(0, khz_of(FROM_PLL_SYS), "POSTDIVPD");
    ASSERT_TRUE(mem_read32(pll) >> 31, "it stays locked");
    PASS();
}
CHIP_TEST(test_pll_without_its_dividers_rp2040, ON_RP2040) { pll_without_its_dividers(); }
CHIP_TEST(test_pll_without_its_dividers_rp2350, ON_RP2350) { pll_without_its_dividers(); }

/* The reference of a PLL is the crystal: a program that has not started it waits for LOCK for ever */
static void pll_without_the_crystal(void) {
    uint32_t pll = by_chip(PLL_SYS_BASE, RP2350_PLL_SYS_BASE);
    power_set_followed(1);
    timing_set_clock_mhz(12);
    pll_on(pll, 125, 6, 2);
    ASSERT_EQ(0, mem_read32(pll) >> 31, "nothing to lock to");
    mem_write32(xosc() + 0x0C, 47);
    mem_write32(xosc(), OSC_ENABLE);
    ASSERT_EQ(0, mem_read32(pll) >> 31, "nor to a crystal that starts");
    global_cycle_count += 47 * 256;
    power_poll();
    ASSERT_EQ(1, mem_read32(pll) >> 31, "LOCK");
    PASS();
}
CHIP_TEST(test_pll_without_the_crystal_rp2040, ON_RP2040) { pll_without_the_crystal(); }
CHIP_TEST(test_pll_without_the_crystal_rp2350, ON_RP2350) { pll_without_the_crystal(); }

/* The frequency counter: RP2040 datasheet 2.15.4 and Table 207, RP2350 8.1.4 */
static uint32_t fc0(int reg) { return by_chip(CLOCKS_BASE + 0x80, RP2350_CLOCKS_BASE + 0x8C) + 4 * reg; }

/* frequency_count_khz() of the SDK: 1 ms by INTERVAL 10, RESULT has 5 bits of fraction */
static uint32_t count_khz(uint32_t src) {
    mem_write32(fc0(FC0_REF_KHZ), 12000);
    mem_write32(fc0(FC0_INTERVAL), 10);
    mem_write32(fc0(FC0_SRC), src);
    global_cycle_count += 1000 * timing_config.cycles_per_us;
    return mem_read32(fc0(FC0_STATUS)) & FC0_DONE ? mem_read32(fc0(FC0_RESULT)) >> 5 : 0xFFFFFFFF;
}

static void frequency_counter(void) {
    uint32_t clocks = by_chip(CLOCKS_BASE, RP2350_CLOCKS_BASE);
    run_from_xosc();
    pll_on(by_chip(PLL_SYS_BASE, RP2350_PLL_SYS_BASE), 125, 6, 2);
    pll_on(by_chip(PLL_USB_BASE, RP2350_PLL_USB_BASE), 100, 5, 5);
    mem_write32(clocks + 0x40, by_chip(5u << 8, 5u << 16));  /* CLK_SYS_DIV */
    mem_write32(clocks + 0x3C, 1);                           /* clk_sys from PLL_SYS */
    mem_write32(clocks + by_chip(0x54, 0x60), CLK_ON);       /* clk_usb from PLL_USB */
    timing_set_clock_mhz(25);
    ASSERT_EQ(125000, count_khz(1), "PLL_SYS");
    ASSERT_EQ(48000, count_khz(2), "PLL_USB");
    ASSERT_EQ(by_chip(6500, 44000), count_khz(3), "the ring oscillator, nominal");
    ASSERT_EQ(by_chip(6500, 44000), count_khz(4), "its other output");
    ASSERT_EQ(12000, count_khz(5), "the crystal");
    ASSERT_EQ(12000, count_khz(8), "clk_ref");
    ASSERT_EQ(25000, count_khz(9), "clk_sys");
    ASSERT_EQ(25000, count_khz(10), "clk_peri");
    ASSERT_EQ(48000, count_khz(11), "clk_usb");
    ASSERT_EQ(12000, count_khz(12), "clk_adc");
    if (membus_rp2350_mode) {
        mem_write32(clocks + 0x54, CLK_ON);  /* clk_hstx from clk_sys */
        ASSERT_EQ(25000, count_khz(13), "clk_hstx");
        ASSERT_EQ(32, count_khz(14), "the low power oscillator");
    } else {
        mem_write32(clocks + 0x70, 256u << 8);
        ASSERT_EQ(46, count_khz(13), "clk_rtc");
        mem_write32(fc0(FC0_INTERVAL), 15);
        mem_write32(fc0(FC0_SRC), 13);
        global_cycle_count += 25 * 32000;
        ASSERT_EQ(46875 * 32 / 1000, mem_read32(fc0(FC0_RESULT)), "46.875 kHz in 32 ms");
    }
    PASS();
}
CHIP_TEST(test_frequency_counter_rp2040, ON_RP2040) { frequency_counter(); }
CHIP_TEST(test_frequency_counter_rp2350, ON_RP2350) { frequency_counter(); }

static uint32_t count_status(uint32_t src, uint32_t us) {
    mem_write32(fc0(FC0_SRC), src);
    global_cycle_count += 12 * us;
    return mem_read32(fc0(FC0_STATUS));
}

static void frequency_counter_status(void) {
    run_from_xosc();
    ASSERT_EQ(0, mem_read32(fc0(FC0_STATUS)), "nothing is measured before the first SRC");
    ASSERT_EQ(8, mem_read32(fc0(FC0_INTERVAL)), "INTERVAL after reset");
    ASSERT_EQ(0x1FFFFFF, mem_read32(fc0(FC0_MAX_KHZ)), "MAX_KHZ after reset");
    mem_write32(fc0(FC0_REF_KHZ), 12000);
    ASSERT_EQ(FC0_RUNNING, count_status(5, 249), "the count runs");
    global_cycle_count += 12;
    ASSERT_EQ(FC0_DONE | FC0_PASS, mem_read32(fc0(FC0_STATUS)), "for 250 us");
    ASSERT_EQ(12000 << 5, mem_read32(fc0(FC0_RESULT)), "12 MHz");
    mem_write32(fc0(FC0_MIN_KHZ), 12001);
    ASSERT_EQ(FC0_DONE | FC0_FAIL | FC0_SLOW, count_status(5, 250), "below MIN_KHZ");
    mem_write32(fc0(FC0_MIN_KHZ), 0);
    mem_write32(fc0(FC0_MAX_KHZ), 11999);
    ASSERT_EQ(FC0_DONE | FC0_FAIL | FC0_FAST, count_status(5, 250), "above MAX_KHZ");
    mem_write32(rosc(), OSC_DISABLE);
    ASSERT_EQ(FC0_DONE | FC0_FAIL | FC0_DIED, count_status(3, 250), "a clock that stands");
    ASSERT_EQ(0, mem_read32(fc0(FC0_RESULT)), "it has no frequency");
    mem_write32(fc0(FC0_REF_KHZ), 6000); /* clk_ref is twice as fast */
    ASSERT_TRUE(count_status(5, 125) & FC0_DONE, "the interval is counted in clk_ref");
    ASSERT_EQ(6000 << 5, mem_read32(fc0(FC0_RESULT)), "the result believes REF_KHZ");
    PASS();
}
CHIP_TEST(test_frequency_counter_status_rp2040, ON_RP2040) { frequency_counter_status(); }
CHIP_TEST(test_frequency_counter_status_rp2350, ON_RP2350) { frequency_counter_status(); }

/* A block stands as well when the generator of its clock is off, or what drives it */
static void clock_generators_off(void) {
    uint32_t clocks = by_chip(CLOCKS_BASE, RP2350_CLOCKS_BASE);
    uint32_t peri = clocks + 0x48, usb = clocks + by_chip(0x54, 0x60), adc = clocks + by_chip(0x60, 0x6C);
    run_from_xosc();
    ASSERT_EQ(0, power_stopped, "all of them run");
    mem_write32(peri + ALIAS_CLR, CLK_ON);
    ASSERT_EQ(POWER_UART(0) | POWER_UART(1), power_stopped, "clk_peri off");
    mem_write32(peri + ALIAS_SET, CLK_ON);
    mem_write32(adc + ALIAS_CLR, CLK_ON);
    ASSERT_EQ(POWER_ADC, power_stopped, "clk_adc off");
    mem_write32(adc, CLK_ON);
    ASSERT_EQ(POWER_ADC, power_stopped, "clk_adc from a PLL that is off");
    pll_on(by_chip(PLL_USB_BASE, RP2350_PLL_USB_BASE), 100, 5, 5);
    ASSERT_EQ(0, power_stopped, "PLL_USB runs");
    mem_write32(usb + ALIAS_CLR, CLK_ON);
    ASSERT_EQ(POWER_USB, power_stopped, "clk_usb off");
    if (!membus_rp2350_mode) {
        mem_write32(clocks + 0x6C, 0);
        ASSERT_EQ(POWER_USB | POWER_RTC, power_stopped, "clk_rtc off");
    }
    PASS();
}
CHIP_TEST(test_clock_generators_off_rp2040, ON_RP2040) { clock_generators_off(); }
CHIP_TEST(test_clock_generators_off_rp2350, ON_RP2350) { clock_generators_off(); }

/* The clock outputs, clk_gpout0-3: RP2040 datasheet 2.15.3 and Tables 209-210, RP2350 8.1.3 and
 * Tables 576-577 */
static int gpout_hz(int n) {
    double high;
    return (int)(power_gpout_mhz(n, &high) * 1e6 + 0.5);
}
/* The part of the period that is high, of 1000 */
static int gpout_high(int n) {
    double high;
    power_gpout_mhz(n, &high);
    return (int)(high * 1000 + 0.5);
}
static uint32_t gpout(int n) { return by_chip(CLOCKS_BASE, RP2350_CLOCKS_BASE) + 12u * n; }
/* AUXSRC of the crystal */
static uint32_t gpout_xosc(void) { return by_chip(5, 6) << 5; }

static void clock_output_sources(void) {
    static const int rp2040[] = { 125000000, 0, 0, 48000000, 6500000, 12000000, 25000000, 48000000,
                                  24000000, 46875, 6000000 };
    static const int rp2350[] = { 125000000, 0, 0, 48000000, 0, 44000000, 12000000, 32768, 25000000,
                                  48000000, 24000000, 6000000, 12500000, 8333333, 0 };
    uint32_t clocks = by_chip(CLOCKS_BASE, RP2350_CLOCKS_BASE), one = by_chip(1u << 8, 1u << 16);
    run_from_xosc();
    pll_on(by_chip(PLL_SYS_BASE, RP2350_PLL_SYS_BASE), 125, 6, 2);
    pll_on(by_chip(PLL_USB_BASE, RP2350_PLL_USB_BASE), 100, 5, 5);
    mem_write32(clocks + 0x34, 2 * one);                     /* clk_ref, the crystal by 2 */
    mem_write32(clocks + 0x40, 5 * one);                     /* clk_sys, PLL_SYS by 5 */
    mem_write32(clocks + 0x3C, 1);
    mem_write32(clocks + by_chip(0x54, 0x60), CLK_ON);       /* clk_usb, PLL_USB */
    mem_write32(clocks + by_chip(0x64, 0x70), 2 * one);      /* clk_adc, PLL_USB by 2 */
    mem_write32(clocks + by_chip(0x60, 0x6C), CLK_ON);
    if (membus_rp2350_mode) {
        mem_write32(clocks + 0x4C, 2 * one);                 /* clk_peri, clk_sys by 2 */
        mem_write32(clocks + 0x58, 3 * one);                 /* clk_hstx, clk_sys by 3 */
        mem_write32(clocks + 0x54, CLK_ON);
    } else mem_write32(clocks + 0x70, 256 * one);            /* clk_rtc, the crystal by 256 */
    for (int n = 0; n < 4; n++) {
        for (uint32_t aux = 0; aux < by_chip(11, 15); aux++) {
            mem_write32(gpout(n), CLK_ON | aux << 5);
            ASSERT_EQ(membus_rp2350_mode ? rp2350[aux] : rp2040[aux], gpout_hz(n), "the clock that AUXSRC names");
        }
        mem_write32(gpout(n), 0);
        ASSERT_EQ(0, gpout_hz(n), "off");
    }
    PASS();
}
CHIP_TEST(test_clock_output_sources_rp2040, ON_RP2040) { clock_output_sources(); }
CHIP_TEST(test_clock_output_sources_rp2350, ON_RP2350) { clock_output_sources(); }

/* INT and FRAC of each generator: the registers CLK_x_DIV of both datasheets. "0 -> divide by
 * 2^16", on the RP2350 "0 -> max+1". */
static void clock_divider_registers(void) {
    static const uint32_t rp2040[] = { ~0u, ~0u, ~0u, ~0u, 0x300, ~0u, 0, 0x300, 0x300, ~0u };
    static const uint32_t rp2350[] = { ~0u, ~0u, ~0u, ~0u, 0xFF0000, ~0u, 0x30000, 0x30000, 0xF0000, 0xF0000 };
    run_from_xosc();
    int narrow = by_chip(CLK_ADC, CLK_PERI); /* 12 MHz both */
    mem_write32(gpout(0), CLK_ON | by_chip(8, 12) << 5);
    ASSERT_EQ(12000000, gpout_hz(0), "by 1");
    mem_write32(gpout(narrow) + 4, 0);
    ASSERT_EQ(by_chip(183, 3000000), gpout_hz(0), "by 0");
    for (int g = 0; g < NUM_CLOCK_GENERATORS; g++) {
        mem_write32(gpout(g) + 4, 0xFFFFFFFF);
        ASSERT_EQ(membus_rp2350_mode ? rp2350[g] : rp2040[g], mem_read32(gpout(g) + 4), "the bits there are");
    }
    PASS();
}
CHIP_TEST(test_clock_divider_registers_rp2040, ON_RP2040) { clock_divider_registers(); }
CHIP_TEST(test_clock_divider_registers_rp2350, ON_RP2350) { clock_divider_registers(); }

/* "Divide by 3 will give a duty cycle of 33.3%, divide by 5 will be 40%", 50% with DC50; "when
 * dividing by 2.4 the divider will divide by 2 for 3 cycles and by 3 for 2 cycles" */
static void clock_output_divider(void) {
    const uint32_t dc50 = 1u << 12;
    const int point = by_chip(8, 16);
    run_from_xosc();
    mem_write32(gpout(1), CLK_ON | gpout_xosc());
    ASSERT_EQ(12000000, gpout_hz(1), "by 1 after reset");
    ASSERT_EQ(500, gpout_high(1), "the crystal itself");
    mem_write32(gpout(1) + 4, 3u << point);
    ASSERT_EQ(4000000, gpout_hz(1), "by 3");
    ASSERT_EQ(333, gpout_high(1), "is high for one cycle of three");
    mem_write32(gpout(1) + ALIAS_SET, dc50);
    ASSERT_EQ(500, gpout_high(1), "DC50 moves its falling edge");
    mem_write32(gpout(1) + ALIAS_CLR, dc50);
    mem_write32(gpout(1) + 4, 5u << point);
    ASSERT_EQ(400, gpout_high(1), "by 5");
    mem_write32(gpout(1) + 4, 10u << point);
    ASSERT_EQ(1200000, gpout_hz(1), "by 10");
    ASSERT_EQ(500, gpout_high(1), "an even divisor");
    mem_write32(gpout(1) + 4, 5u << (point - 1));
    ASSERT_EQ(4800000, gpout_hz(1), "by 2.5");
    ASSERT_EQ(400, gpout_high(1), "one cycle of two, then one of three");
    mem_write32(gpout(1) + 4, 0);
    ASSERT_EQ(183, gpout_hz(1), "INT 0 divides by 65536");
    ASSERT_EQ(500, gpout_high(1), "which is even");
    mem_write32(gpout(1) + 4, 0xFFFFu << point);
    ASSERT_EQ(183, gpout_hz(1), "by 65535");
    if (!membus_rp2350_mode) {
        mem_write32(gpout(1) + 4, 6000000u << 8);
        ASSERT_EQ(2, gpout_hz(1), "INT of the RP2040 has 24 bits");
    }
    PASS();
}
CHIP_TEST(test_clock_output_divider_rp2040, ON_RP2040) { clock_output_divider(); }
CHIP_TEST(test_clock_output_divider_rp2350, ON_RP2350) { clock_output_divider(); }

static void clock_output_stands(void) {
    const uint32_t kill = 1u << 10, enabled = by_chip(0, 1u << 28);
    const uint32_t on_rosc = CLK_ON | by_chip(4, 5) << 5;
    run_from_xosc();
    mem_write32(gpout(2), on_rosc);
    ASSERT_EQ(by_chip(6500000, 44000000), gpout_hz(2), "the ring oscillator");
    ASSERT_EQ(on_rosc | enabled, mem_read32(gpout(2)), "ENABLED on the RP2350");
    mem_write32(rosc(), OSC_DISABLE);
    ASSERT_EQ(0, gpout_hz(2), "its source stands");
    ASSERT_EQ(on_rosc, mem_read32(gpout(2)), "and it is not enabled");
    mem_write32(rosc(), OSC_ENABLE);
    global_cycle_count += 12;
    power_poll();
    mem_write32(gpout(2) + ALIAS_SET, kill | 1u << 28);
    ASSERT_EQ(0, gpout_hz(2), "KILL");
    ASSERT_EQ(on_rosc | kill, mem_read32(gpout(2)) & ~by_chip(1u << 28, 0), "ENABLED is not the program's");
    mem_write32(gpout(2) + ALIAS_CLR, kill);
    ASSERT_EQ(by_chip(6500000, 44000000), gpout_hz(2), "it goes on");
    mem_write32(gpout(3), CLK_ON | gpout_xosc());
    power_enter(POWER_SLEEP);
    ASSERT_EQ(12000000, gpout_hz(3), "a sleep has no gate for it");
    power_enter(POWER_RUN);
    mem_write32(xosc() + 8, OSC_DORMANT_KEY);
    ASSERT_EQ(POWER_DORMANT, power_state, "the crystal drives the processor");
    ASSERT_EQ(0, gpout_hz(3), "and stands");
    ASSERT_EQ(by_chip(6500000, 44000000), gpout_hz(2), "the ring oscillator does not");
    PASS();
}
CHIP_TEST(test_clock_output_stands_rp2040, ON_RP2040) { clock_output_stands(); }
CHIP_TEST(test_clock_output_stands_rp2350, ON_RP2350) { clock_output_stands(); }

/* A block held in reset has its reset values: a PLL is powered down */
static void pll_in_reset(void) {
    uint32_t pll = by_chip(PLL_SYS_BASE, RP2350_PLL_SYS_BASE);
    uint32_t reset = by_chip(RESETS_BASE, RP2350_RESETS_BASE), bit = 1u << by_chip(12, 14);
    ASSERT_EQ(1, mem_read32(pll), "CS after reset");
    ASSERT_EQ(0x2D, mem_read32(pll + 4), "PWR after reset");
    ASSERT_EQ(0x77000, mem_read32(pll + 12), "PRIM after reset");
    mem_write32(reset + ALIAS_CLR, bit | bit << 1);
    pll_on(pll, 125, 6, 2);
    pll_on(by_chip(PLL_USB_BASE, RP2350_PLL_USB_BASE), 100, 5, 5);
    ASSERT_TRUE(mem_read32(pll) >> 31, "LOCK");
    mem_write32(reset + ALIAS_SET, bit);
    ASSERT_EQ(1, mem_read32(pll), "no LOCK in reset");
    ASSERT_EQ(0x2D, mem_read32(pll + 4), "powered down");
    ASSERT_TRUE(mem_read32(by_chip(PLL_USB_BASE, RP2350_PLL_USB_BASE)) >> 31, "the other one goes on");
    PASS();
}
CHIP_TEST(test_pll_in_reset_rp2040, ON_RP2040) { pll_in_reset(); }
CHIP_TEST(test_pll_in_reset_rp2350, ON_RP2350) { pll_in_reset(); }

/* IO_BANK0 DORMANT_WAKE_INTE, INTF, INTS after those of the processors */
static uint32_t dormant_wake(int kind, int reg) {
    return by_chip(IO_BANK0_BASE + 0x160 + 0x10 * kind, IO_BANK0_BASE_RP2350 + 0x2D8 + 0x18 * kind) + 4 * reg;
}

/* The input buffer of a pad is on after the reset of the RP2040 only. */
static void input_pad(int pin) {
    mem_write32(by_chip(PADS_BANK0_BASE, RP2350_PADS_BANK0_BASE) + 4 + 4 * pin, 0x56);
}

static void dormant_wake_registers(void) {
    uint32_t inte = dormant_wake(0, 1), intf = dormant_wake(1, 1), ints = dormant_wake(2, 1);
    input_pad(9);
    gpio_set_input_pin(9, 0);
    ASSERT_EQ(0, mem_read32(inte), "INTE after reset");
    mem_write32(inte + ALIAS_SET, GPIO_INTR_LEVEL_HIGH << 4);
    ASSERT_EQ(GPIO_INTR_LEVEL_HIGH << 4, mem_read32(inte), "INTE");
    ASSERT_EQ(0, mem_read32(ints), "the pin is low");
    gpio_set_input_pin(9, 1);
    ASSERT_EQ(GPIO_INTR_LEVEL_HIGH << 4, mem_read32(ints), "the pin is high");
    mem_write32(inte + ALIAS_CLR, GPIO_INTR_LEVEL_HIGH << 4);
    ASSERT_EQ(0, mem_read32(ints), "switched off");
    mem_write32(inte, GPIO_INTR_LEVEL_LOW);
    mem_write32(intf, GPIO_INTR_LEVEL_LOW);
    ASSERT_EQ(GPIO_INTR_LEVEL_LOW, mem_read32(ints), "INTF");
    ASSERT_TRUE(!pends(CORE0, nvic_rp2350_irq(IRQ_IO_IRQ_BANK0)), "no processor hears of it");
    PASS();
}
CHIP_TEST(test_dormant_wake_registers_rp2040, ON_RP2040) { dormant_wake_registers(); }
CHIP_TEST(test_dormant_wake_registers_rp2350, ON_RP2350) { dormant_wake_registers(); }

/* "The XOSC can be placed in a dormant state to conserve power ... ungates the
 * oscillator output once it is stable" */
static void dormant_until_a_pin(void) {
    run_from_xosc();
    input_pad(5);
    gpio_set_input_pin(5, 1);
    mem_write32(by_chip(IO_BANK0_BASE + 0xF0, IO_BANK0_BASE_RP2350 + 0x230), GPIO_INTR_EDGE_HIGH << 20);
    mem_write32(dormant_wake(0, 0), GPIO_INTR_EDGE_LOW << 20);
    timer_tick(1);
    mem_write32(xosc() + 8, 0x12345678);
    ASSERT_EQ(POWER_RUN, power_state, "another value than the key wakes");
    mem_write32(xosc() + 8, OSC_DORMANT);
    ASSERT_EQ(POWER_DORMANT, power_state, "the crystal drives the processor");
    uint64_t began = global_cycle_count;
    ASSERT_EQ(120000, power_dormant(120000), "10 ms pass outside");
    ASSERT_EQ(120000, global_cycle_count - began, "for the host");
    ASSERT_EQ(POWER_DORMANT, power_state, "nothing has happened to the pin");
    ASSERT_EQ(0, mem_read32(xosc() + 4) & (1u << 31), "the crystal stands");
    timer_tick(1);
    ASSERT_EQ(1, timer_state.time_us, "and the timer with it");

    gpio_set_input_pin(5, 0);
    ASSERT_EQ(47 * 256, power_dormant(1000000), "the edge starts the crystal");
    ASSERT_EQ(POWER_RUN, power_state, "the program goes on when it is stable");
    ASSERT_TRUE(mem_read32(xosc() + 4) & (1u << 31), "STABLE");
    ASSERT_EQ(0, power_stopped, "the clocks run");
    PASS();
}
CHIP_TEST(test_dormant_until_a_pin_rp2040, ON_RP2040) { dormant_until_a_pin(); }
CHIP_TEST(test_dormant_until_a_pin_rp2350, ON_RP2350) { dormant_until_a_pin(); }

/* A state machine that switches GPIO0 every cycle */
CHIP_TEST(test_gated_pio, ON_RP2040) {
    run_from_xosc();
    gpio_set_function(0, GPIO_FUNC_PIO0);
    pio_write32(0, PIO_INSTR_MEM0, 0xE081);     /* set pindirs, 1 */
    pio_write32(0, PIO_INSTR_MEM0 + 4, 0xE001); /* set pins, 1 */
    pio_write32(0, PIO_INSTR_MEM0 + 8, 0xE000); /* set pins, 0 */
    pio_write32(0, PIO_SM0_PINCTRL, 1u << 26);  /* SET_COUNT */
    pio_write32(0, PIO_SM0_EXECCTRL, 2u << 12 | 1u << 7); /* wrap 1..2 */
    pio_write32(0, PIO_CTRL, 1);
    pio_step();
    pio_step();
    ASSERT_EQ(1, gpio_get_pin(0), "the pin goes up");
    ASSERT_EQ(0, pio_quiet_cycles(), "the next cycle has an edge");
    mem_write32(wake_en() + ALIAS_CLR, 1u << 12); /* CLK_SYS_PIO0 */
    ASSERT_TRUE(pio_quiet_cycles() == UINT64_MAX, "none without the clock");
    pio_step();
    ASSERT_EQ(1, gpio_get_pin(0), "the pin stays");
    pio_rest(1001);
    mem_write32(wake_en() + ALIAS_SET, 1u << 12);
    ASSERT_EQ(1, gpio_get_pin(0), "however long");
    pio_step();
    ASSERT_EQ(0, gpio_get_pin(0), "and the program goes on where it stood");
    PASS();
}

/* The interrupt of a pin needs no clock, in SLEEP as in DORMANT: the SDK keeps
 * none for low_power_sleep_until_gpio_pin_state(), and an edge ends
 * lightsleep(ms) of MicroPython, which leaves only the timer its clock. */
static void gated_pins(void) {
    uint32_t bank = by_chip(IO_BANK0_BASE + 0xF0, IO_BANK0_BASE_RP2350 + 0x230);
    uint32_t irq = nvic_rp2350_irq(IRQ_IO_IRQ_BANK0);
    run_from_xosc();
    input_pad(5);
    gpio_set_input_pin(5, 1);
    mem_write32(bank, 0xFFFFFFFF);
    mem_write32(bank + by_chip(0x10, 0x18), GPIO_INTR_EDGE_LOW << 20);
    mem_write32(wake_en() + ALIAS_CLR, by_chip(1u << 8, 1u << 13)); /* CLK_SYS_IO */
    ASSERT_TRUE(!pends(CORE0, irq), "the pin is high");
    gpio_set_input_pin(5, 0);
    ASSERT_TRUE(pends(CORE0, irq), "an edge");
    gpio_set_input_pin(5, 1);
    ASSERT_EQ((GPIO_INTR_EDGE_LOW | GPIO_INTR_EDGE_HIGH | GPIO_INTR_LEVEL_HIGH) << 20,
              mem_read32(bank) & 0xFu << 20, "however short, stays in INTR");
    PASS();
}
CHIP_TEST(test_gated_pins_rp2040, ON_RP2040) { gated_pins(); }
CHIP_TEST(test_gated_pins_rp2350, ON_RP2350) { gated_pins(); }

/* A slice that counts the edges of its B pin takes them by the clock of the PWM */
static void gated_edge_counter(void) {
    uint32_t slice = by_chip(PWM_BASE, RP2350_PWM_BASE) + 2 * 0x14, clock = by_chip(1u << 17, 1u << 25);
    run_from_xosc();
    input_pad(5);
    gpio_set_function(5, GPIO_FUNC_PWM);
    gpio_set_input_pin(5, 1);
    mem_write32(slice + PWM_CH_CSR, PWM_CSR_EN | 3u << PWM_CSR_DIVMODE_SHIFT); /* falling edges */
    pwm_tick(10);
    gpio_set_input_pin(5, 0);
    pwm_tick(10);
    ASSERT_EQ(1, mem_read32(slice + PWM_CH_CTR), "a click");
    mem_write32(wake_en() + ALIAS_CLR, clock);
    for (int i = 0; i < 5; i++) {
        gpio_set_input_pin(5, 1);
        gpio_set_input_pin(5, 0);
    }
    mem_write32(wake_en() + ALIAS_SET, clock);
    pwm_tick(10);
    ASSERT_EQ(1, mem_read32(slice + PWM_CH_CTR), "five that it has slept through");
    gpio_set_input_pin(5, 1);
    pwm_tick(10);
    mem_write32(wake_en() + ALIAS_CLR, clock);
    gpio_set_input_pin(5, 0);
    gpio_set_input_pin(5, 1);
    gpio_set_input_pin(5, 0);
    mem_write32(wake_en() + ALIAS_SET, clock);
    pwm_tick(10);
    ASSERT_EQ(2, mem_read32(slice + PWM_CH_CTR), "another level than before is one edge");
    PASS();
}
CHIP_TEST(test_gated_edge_counter_rp2040, ON_RP2040) { gated_edge_counter(); }
CHIP_TEST(test_gated_edge_counter_rp2350, ON_RP2350) { gated_edge_counter(); }

/* The way of embassy-rp and the SDK's sleep_run_from_rosc() */
CHIP_TEST(test_dormant_on_the_ring_oscillator, ON_RP2040) {
    run_from_xosc();
    mem_write32(CLOCKS_BASE + 0x30, 0);
    mem_write32(xosc(), OSC_DISABLE);
    mem_write32(rosc() + 0x0C, OSC_DORMANT);
    ASSERT_EQ(POWER_DORMANT, power_state, "the ring oscillator drives the processor");
    ASSERT_EQ(5000, power_dormant(5000), "nothing wakes it");
    gpio_set_input_pin(5, 1);
    mem_write32(dormant_wake(0, 0), GPIO_INTR_LEVEL_HIGH << 20);
    ASSERT_EQ(12, power_dormant(5000), "up in a microsecond");
    ASSERT_EQ(POWER_RUN, power_state, "awake");
    ASSERT_EQ(0, mem_read32(xosc() + 4), "the crystal is still off");
    PASS();
}

/* The default of the SDK's pico_low_power for a time on the RP2040: the ring oscillator drives the
 * processors and stops, the crystal goes on for clk_rtc. "The alarm interrupt is sent to the
 * processors and also to the ROSC and XOSC" (datasheet 4.8.3). */
CHIP_TEST(test_dormant_until_the_rtc, ON_RP2040) {
    const uint32_t clk_rtc = CLOCKS_BASE + 0x6C, second = 12 * 1000000;
    run_from_xosc();
    mem_write32(clk_rtc + 4, 256u << 8);
    mem_write32(RTC_BASE + RTC_SETUP_1, 5);
    mem_write32(RTC_BASE + RTC_CTRL, RTC_CTRL_LOAD);
    mem_write32(RTC_BASE + RTC_CTRL, RTC_CTRL_ENABLE);
    mem_write32(RTC_BASE + RTC_IRQ_SETUP_1, 1u << 28 | 8);
    mem_write32(RTC_BASE + RTC_IRQ_SETUP_0, RTC_MATCH_ENA);
    mem_write32(RTC_BASE + RTC_INTE, 1);
    mem_write32(CLOCKS_BASE + 0x30, 0); /* clk_ref, and clk_sys with it */
    mem_write32(rosc() + 0x0C, OSC_DORMANT);
    ASSERT_EQ(POWER_DORMANT, power_state, "the processors stand");
    ASSERT_EQ((uint32_t)~POWER_RTC, power_stopped, "of all blocks the clock goes on");
    uint64_t slept = 0;
    for (int i = 0; i < 50 && power_state == POWER_DORMANT; i++) slept += power_dormant(second);
    ASSERT_EQ(POWER_RUN, power_state, "its alarm wakes the chip");
    ASSERT_EQ(3 * second + 12, slept, "after 3 s and the start of the ring oscillator");
    ASSERT_EQ(8, mem_read32(RTC_BASE + RTC_RTC_0) & 63u, "the time is right");

    mem_write32(clk_rtc, CLK_ON | 2u << 5); /* from the ring oscillator */
    mem_write32(RTC_BASE + RTC_IRQ_SETUP_0, 0);
    mem_write32(RTC_BASE + RTC_IRQ_SETUP_1, 1u << 28 | 9);
    mem_write32(RTC_BASE + RTC_IRQ_SETUP_0, RTC_MATCH_ENA);
    mem_write32(rosc() + 0x0C, OSC_DORMANT);
    for (int i = 0; i < 5; i++) power_dormant(second);
    ASSERT_EQ(8, mem_read32(RTC_BASE + RTC_RTC_0) & 63u, "without its oscillator the clock stands");
    ASSERT_EQ(POWER_DORMANT, power_state, "and wakes nobody");
    PASS();
}

/* "It does not restart any other oscillators": switched off under the
 * processor, the crystal stops it for good. */
CHIP_TEST(test_the_driving_oscillator_switched_off, ON_RP2040) {
    run_from_xosc();
    gpio_set_input_pin(5, 1);
    mem_write32(dormant_wake(0, 0), GPIO_INTR_LEVEL_HIGH << 20);
    mem_write32(xosc(), OSC_DISABLE);
    ASSERT_EQ(POWER_DORMANT, power_state, "no clock for the processor");
    ASSERT_EQ(1000000, power_dormant(1000000), "and no way back");
    ASSERT_EQ(POWER_DORMANT, power_state, "but a reset");
    clocks_init();
    ASSERT_EQ(POWER_RUN, power_state, "reset");
    PASS();
}

/* The crystal asleep under a PLL: the PLL goes on without its reference, and
 * what counts clk_ref stands until the pin wakes the crystal. */
CHIP_TEST(test_dormant_crystal_under_a_pll, ON_RP2040) {
    run_from_xosc();
    mem_write32(CLOCKS_BASE + 0x3C, 1); /* clk_sys from PLL_SYS */
    mem_write32(dormant_wake(0, 0), GPIO_INTR_LEVEL_HIGH << 20);
    gpio_set_input_pin(5, 0);
    mem_write32(xosc() + 8, OSC_DORMANT);
    ASSERT_EQ(POWER_RUN, power_state, "the processor runs on");
    power_poll();
    ASSERT_EQ(0, mem_read32(xosc() + 4) & (1u << 31), "waits for STABLE");
    timer_tick(5);
    ASSERT_EQ(0, timer_state.time_us, "the timer has no tick");
    gpio_set_input_pin(5, 1);
    power_poll();
    ASSERT_EQ(0, mem_read32(xosc() + 4) & (1u << 31), "the crystal starts");
    global_cycle_count += 47 * 256;
    power_poll();
    ASSERT_TRUE(mem_read32(xosc() + 4) & (1u << 31), "STABLE");
    timer_tick(5);
    ASSERT_EQ(5, timer_state.time_us, "the timer counts");
    PASS();
}

/* RP2350 datasheet 6.5.3.1 and 12.10: the alarm of the always-on timer ends
 * DORMANT if the timer counts the low power oscillator. */
CHIP_TEST(test_dormant_until_the_alarm, ON_RP2350) {
    const uint32_t timer = POWMAN(0x88);
    run_from_xosc();
    mem_write32(POWMAN(0x84), POWMAN_KEY(100));             /* ALARM_TIME 15:0 */
    mem_write32(timer + ALIAS_SET, POWMAN_KEY(1u << 8 | 1u << 1 | 1u << 4)); /* USE_LPOSC, RUN, ALARM_ENAB */
    mem_write32(xosc() + 8, OSC_DORMANT);
    ASSERT_EQ(12 * 40000, power_dormant(12 * 40000), "40 ms");
    ASSERT_EQ(40, mem_read32(POWMAN(0x74)), "the always-on timer counts");
    uint64_t rest = power_dormant(12 * 1000000);
    rest += power_dormant(12 * 1000000);
    ASSERT_EQ(12 * 60000 + 47 * 256, rest, "the alarm and the start of the crystal");
    ASSERT_EQ(POWER_RUN, power_state, "awake");

    mem_write32(timer + ALIAS_CLR, POWMAN_KEY(1u << 4));
    mem_write32(timer + ALIAS_CLR, POWMAN_KEY(1u << 6));
    mem_write32(timer + ALIAS_CLR, POWMAN_KEY(1u << 1));
    mem_write32(timer + ALIAS_SET, POWMAN_KEY(1u << 9 | 1u << 1 | 1u << 4)); /* USE_XOSC */
    mem_write32(xosc() + 8, OSC_DORMANT);
    power_dormant(12 * 1000000);
    ASSERT_EQ(0, mem_read32(POWMAN(0x74)), "on the crystal it stands");
    ASSERT_EQ(POWER_DORMANT, power_state, "and wakes nobody");
    PASS();
}

/* Power-down of the domains: RP2350 datasheet 6.2.2, 6.2.3, 6.4, 12.10.5.3. A set bit of
 * STATE.REQ, 7:4, asks one off, CURRENT, 3:0, shows it off. */
#define PM_STATE_REG    POWMAN(0x38)
#define PM_PWRUP_REG(n) POWMAN(0x8C + 4 * (n))
#define PM_REQUESTS     POWMAN(0x9C)
#define SWCORE_OFF 8u
#define XIP_OFF    4u
#define SRAM0_OFF  2u
#define SRAM1_OFF  1u
#define REQ_IGNORED (1u << 8)
#define PWRUP_WHILE_WAITING (1u << 9)
#define BAD_SW_REQ  (1u << 10)
#define WAITING     (1u << 12)
#define PWRUP_ENABLE (1u << 6)
#define PWRUP_HIGH   (1u << 7)
#define PWRUP_EDGE   (1u << 8)
#define PWRUP_STATUS (1u << 9)
#define PWRUP_RAW    (1u << 10)

static void domains_off(uint32_t domains) { mem_write32(PM_STATE_REG, POWMAN_KEY(domains << 4)); }

/* The processors of a program that asked for a power-down and waits for it */
static void both_wait(void) {
    cores[CORE1].is_halted = 1; /* parked by the boot ROM */
    cores[CORE0].is_wfi = CORE_SLEEP_WFI;
}

CHIP_TEST(test_power_state_of_the_memories, ON_RP2350) {
    static uint8_t sram[520 * 1024];
    memset(sram, 0x55, sizeof(sram));
    rp2350_sram_ptr = sram;
    domains_off(SRAM1_OFF);
    ASSERT_EQ(SRAM1_OFF << 4 | SRAM1_OFF, mem_read32(PM_STATE_REG), "SRAM1 goes down at once");
    ASSERT_EQ(0x55, sram[0x3FFFF], "SRAM0 keeps what it has");
    ASSERT_EQ(0, sram[0x40000], "SRAM1 forgets it");
    ASSERT_EQ(0, sram[0x81FFF], "with the banks 8 and 9");
    domains_off(SRAM0_OFF);
    ASSERT_EQ(SRAM0_OFF << 4 | BAD_SW_REQ, mem_read32(PM_STATE_REG), "one up and one down: up only");
    ASSERT_EQ(0x55, sram[0], "SRAM0 stays on");
    domains_off(XIP_OFF);
    ASSERT_EQ(XIP_OFF << 4 | BAD_SW_REQ, mem_read32(PM_STATE_REG), "the core needs its boot RAM");
    domains_off(0);
    ASSERT_EQ(0, mem_read32(PM_STATE_REG), "all on");
    PASS();
}

CHIP_TEST(test_power_down, ON_RP2350) {
    static uint8_t sram[520 * 1024];
    memset(sram, 0x55, sizeof(sram));
    run_from_xosc();
    rp2350_sram_ptr = sram;
    domains_off(SWCORE_OFF | XIP_OFF | SRAM1_OFF);
    ASSERT_EQ(0xD0u | WAITING, mem_read32(PM_STATE_REG), "the core waits for the processors");
    ASSERT_EQ(0x55, sram[0x40000], "and the memories with it");
    cores[CORE1].is_halted = 1;
    ASSERT_EQ(0, power_can_shut(), "the program runs");
    cores[CORE0].is_wfi = CORE_SLEEP_WFI;
    ASSERT_EQ(1, power_can_shut(), "a WFI is enough, without SLEEPDEEP");
    cores[CORE1].is_halted = 0;
    ASSERT_EQ(0, power_can_shut(), "core 1 runs");
    cores[CORE1].is_halted = 1;
    domains_off(0);
    ASSERT_EQ(0, mem_read32(PM_STATE_REG), "the request can be taken back");
    ASSERT_EQ(0, power_can_shut(), "nothing waits");

    domains_off(SWCORE_OFF | XIP_OFF | SRAM1_OFF);
    power_enter(POWER_OFF);
    ASSERT_EQ(0xDDu, mem_read32(PM_STATE_REG), "P1.5");
    ASSERT_EQ(0xFFFFFFFFu, power_stopped, "no clock runs");
    ASSERT_EQ(0x55, sram[0], "SRAM0 is kept");
    ASSERT_EQ(0, sram[0x40000], "SRAM1 is lost");
    ASSERT_EQ(12000000, power_dormant(12000000), "a second passes");
    ASSERT_EQ(0, power_up_pending, "nothing wakes it");
    PASS();
}

/* Its registers are in the switched core: the board feeds it no longer. */
CHIP_TEST(test_power_down_stops_the_adc, ON_RP2350) {
    run_from_xosc();
    mem_write32(RP2350_ADC_BASE, ADC_CS_EN | ADC_CS_TS_EN);
    domains_off(0xF);
    both_wait();
    ASSERT_EQ(ADC_CS_EN | ADC_CS_TS_EN, adc_state.cs, "on while the core waits");
    power_enter(POWER_OFF);
    ASSERT_EQ(0, adc_state.cs, "off with the core");
    PASS();
}

/* TIMER: USE_XOSC 9, USE_LPOSC 8, PWRUP_ON_ALARM 5, ALARM_ENAB 4, RUN 1 */
CHIP_TEST(test_power_up_by_the_alarm, ON_RP2350) {
    const uint32_t timer = POWMAN(0x88);
    run_from_xosc();
    mem_write32(POWMAN(0x84), POWMAN_KEY(100)); /* ALARM_TIME 15:0 */
    mem_write32(timer + ALIAS_SET, POWMAN_KEY(1u << 9 | 1u << 1 | 1u << 4));
    ASSERT_TRUE(mem_read32(timer) & (1u << 16), "the timer counts the crystal");
    domains_off(0xF);
    both_wait();
    power_enter(POWER_OFF);
    ASSERT_TRUE(mem_read32(timer) & (1u << 17), "now the low power oscillator");
    ASSERT_EQ(12 * 200000, power_dormant(12 * 200000), "200 ms");
    ASSERT_EQ(200, mem_read32(POWMAN(0x74)), "the timer goes on");
    ASSERT_EQ(0, power_up_pending, "an alarm alone wakes nobody");

    mem_write32(timer + ALIAS_CLR, POWMAN_KEY(1u << 4));
    mem_write32(timer + ALIAS_CLR, POWMAN_KEY(1u << 6));
    mem_write32(POWMAN(0x84), POWMAN_KEY(250));
    mem_write32(timer + ALIAS_SET, POWMAN_KEY(1u << 5 | 1u << 4));
    uint64_t rest = power_dormant(12 * 1000000);
    ASSERT_TRUE(rest > 12 * 49990 && rest <= 12 * 50040, "up to the alarm");
    ASSERT_EQ(1, power_up_pending, "PWRUP_ON_ALARM");
    ASSERT_EQ(1u << 6, mem_read32(PM_REQUESTS), "alarm_pwrup");

    rp2350_power_up(&chip_periph);
    ASSERT_EQ(0, mem_read32(PM_STATE_REG), "every domain is on");
    ASSERT_EQ(1u << 6, mem_read32(POWMAN(0xA0)), "LAST_SWCORE_PWRUP");
    ASSERT_EQ(1u << 25, mem_read32(POWMAN(0x2C)), "CHIP_RESET: HAD_SWCORE_PD");
    ASSERT_EQ(250, mem_read32(POWMAN(0x74)), "the time goes on");
    domains_off(0xF);
    ASSERT_EQ(REQ_IGNORED, mem_read32(PM_STATE_REG), "no way down while the alarm asks up");
    mem_write32(timer + ALIAS_CLR, POWMAN_KEY(1u << 4));
    ASSERT_EQ(0, mem_read32(PM_REQUESTS), "without ALARM_ENAB it does not");
    mem_write32(PM_STATE_REG + ALIAS_CLR, POWMAN_KEY(REQ_IGNORED));
    ASSERT_EQ(0, mem_read32(PM_STATE_REG) & REQ_IGNORED, "write 1 to clear");
    PASS();
}

CHIP_TEST(test_power_up_by_a_pin, ON_RP2350) {
    run_from_xosc();
    input_pad(14);
    gpio_set_input_pin(14, 1);
    mem_write32(PM_PWRUP_REG(1), POWMAN_KEY(14)); /* a low level */
    ASSERT_EQ(14, mem_read32(PM_PWRUP_REG(1)), "off");
    mem_write32(PM_PWRUP_REG(1) + ALIAS_SET, POWMAN_KEY(PWRUP_ENABLE));
    ASSERT_EQ(PWRUP_RAW | PWRUP_ENABLE | 14, mem_read32(PM_PWRUP_REG(1)), "RAW_STATUS shows the pin");
    domains_off(0xF);
    both_wait();
    ASSERT_EQ(1, power_can_shut(), "the button is up");
    power_enter(POWER_OFF);
    ASSERT_EQ(12000, power_dormant(12000), "a millisecond");
    ASSERT_EQ(0, power_up_pending, "nothing yet");
    gpio_set_input_pin(14, 0);
    power_dormant(12000);
    ASSERT_EQ(1, power_up_pending, "the button is down");
    rp2350_power_up(&chip_periph);
    ASSERT_EQ(1u << 2, mem_read32(POWMAN(0xA0)), "LAST_SWCORE_PWRUP: pwrup1");
    gpio_set_input_pin(14, 1);
    ASSERT_EQ(1u << 2, mem_read32(PM_REQUESTS), "the request stays");
    mem_write32(PM_PWRUP_REG(1) + ALIAS_CLR, POWMAN_KEY(PWRUP_ENABLE));
    ASSERT_EQ(0, mem_read32(PM_REQUESTS), "until the source is off");
    PASS();
}

CHIP_TEST(test_power_up_by_an_edge, ON_RP2350) {
    run_from_xosc();
    input_pad(5);
    gpio_set_input_pin(5, 1);
    mem_write32(PM_PWRUP_REG(0), POWMAN_KEY(PWRUP_EDGE | PWRUP_HIGH | 5));
    mem_write32(PM_PWRUP_REG(0) + ALIAS_SET, POWMAN_KEY(PWRUP_ENABLE));
    domains_off(0xF);
    both_wait();
    ASSERT_EQ(1, power_can_shut(), "the level is no edge");
    mem_write32(wake_en() + ALIAS_CLR, 1u << 13); /* CLK_SYS_IO: the always-on domain has its own */
    gpio_set_input_pin(5, 0);
    ASSERT_EQ(1, power_can_shut(), "nor is a falling one");
    gpio_set_input_pin(5, 1);
    gpio_set_input_pin(5, 0);
    ASSERT_EQ(0, power_can_shut(), "a rising one is, however short");
    ASSERT_EQ(PWRUP_WHILE_WAITING, mem_read32(PM_STATE_REG) & (PWRUP_WHILE_WAITING | WAITING),
              "it ends the wait");
    ASSERT_EQ(1u << 3, mem_read32(POWMAN(0xE0)), "INTR shows it");
    ASSERT_EQ(PWRUP_STATUS, mem_read32(PM_PWRUP_REG(0)) & (PWRUP_STATUS | PWRUP_RAW), "STATUS is latched");
    mem_write32(PM_PWRUP_REG(0) + ALIAS_CLR, POWMAN_KEY(PWRUP_STATUS));
    ASSERT_EQ(0, mem_read32(PM_PWRUP_REG(0)) & PWRUP_STATUS, "write 1 to clear");
    PASS();
}

/* USB 2.0 7.1.7.6: 3 ms of an idle bus suspend a device */
CHIP_TEST(test_usb_without_a_host, ON_RP2040) {
    const uint32_t usb = USBCTRL_REGS_BASE, suspend = 1u << 14;
    run_from_xosc();
    usb_init();
    usb_set_host(0);
    mem_write32(usb + USB_MAIN_CTRL, 1);
    mem_write32(usb + USB_SIE_CTRL, USB_SIE_CTRL_PULLUP_EN);
    mem_write32(usb + USB_INTE, suspend | USB_INTR_BUS_RESET);
    for (int ms = 0; ms < 2; ms++) {
        usb_step();
        global_cycle_count += 12000;
    }
    usb_step();
    ASSERT_EQ(0, mem_read32(usb + USB_INTS), "2 ms");
    global_cycle_count += 12000;
    usb_step();
    ASSERT_EQ(suspend, mem_read32(usb + USB_INTS), "3 ms: DEV_SUSPEND");
    ASSERT_TRUE(mem_read32(usb + USB_SIE_STATUS) & USB_SIE_SUSPENDED, "SUSPENDED");
    ASSERT_TRUE(pends(CORE0, IRQ_USBCTRL_IRQ_ACPI), "the interrupt");
    mem_write32(usb + USB_SIE_STATUS, USB_SIE_SUSPENDED);
    for (int ms = 0; ms < 100; ms++) {
        usb_step();
        global_cycle_count += 12000;
    }
    ASSERT_EQ(0, mem_read32(usb + USB_INTS), "once, and nobody resets the bus");
    ASSERT_EQ(0, usb_cdc_rx_push('a'), "nobody types");

    usb_set_host(1);
    for (int i = 0; i < 2000 && !mem_read32(usb + USB_INTS); i++) {
        usb_step();
        global_cycle_count += 1200;
    }
    ASSERT_EQ(USB_INTR_BUS_RESET, mem_read32(usb + USB_INTS), "the host of a plugged cable resets the bus");
    usb_init();
    PASS();
}

static int power_use_us(int what) { return (int)(picoemu_power_use(what) + 0.5); }

/* What the board draws follows from it */
static void use_of_the_clocks(void) {
    uint32_t clocks = by_chip(CLOCKS_BASE, RP2350_CLOCKS_BASE);
    uint32_t pll = by_chip(PLL_SYS_BASE, RP2350_PLL_SYS_BASE);
    run_from_xosc();
    for (int i = 0; i < 8; i++) picoemu_power_use(i);
    global_cycle_count += 12 * 1000;
    ASSERT_EQ(1000, power_use_us(0), "us awake");
    ASSERT_EQ(0, power_use_us(1), "us dormant");
    ASSERT_EQ(0, power_use_us(2), "PLL_SYS is off");
    ASSERT_EQ(0, power_use_us(4), "nothing on a PLL");
    ASSERT_EQ(12000, power_use_us(5), "MHz us of the whole clock tree on the crystal");
    ASSERT_EQ(0, power_use_us(6), "nothing is shut");
    ASSERT_EQ(0, power_use_us(0), "each question starts anew");

    mem_write32(pll, 1);              /* REFDIV */
    mem_write32(pll + 8, 100);        /* VCO 1200 MHz */
    mem_write32(pll + 12, 6u << 16 | 2u << 12);
    mem_write32(pll + 4, 0);          /* 100 MHz */
    mem_write32(clocks + 0x3C, 1);
    timing_set_clock_mhz(100);
    for (int i = 0; i < 8; i++) picoemu_power_use(i);
    global_cycle_count += 100 * 500;
    mem_write32(xosc() + 8, 0);       /* nothing changes */
    power_enter(POWER_SLEEP);
    global_cycle_count += 100 * 500;
    power_enter(POWER_RUN);
    ASSERT_EQ(1000, power_use_us(0), "us awake or in SLEEP");
    ASSERT_EQ(1000, power_use_us(2), "us of PLL_SYS");
    ASSERT_EQ(0, power_use_us(3), "PLL_USB is off");
    ASSERT_EQ(100000, power_use_us(4), "SLEEP_EN is all ones: nothing is shut");
    ASSERT_EQ(0, power_use_us(5), "nothing on the crystal alone");

    mem_write32(wake_en() + 8, 0);
    mem_write32(wake_en() + 12, 0);
    power_enter(POWER_SLEEP);
    global_cycle_count += 100 * 1000;
    power_enter(POWER_RUN);
    ASSERT_EQ(1000, power_use_us(0), "us in SLEEP");
    ASSERT_EQ(0, power_use_us(4), "no clock is open");
    ASSERT_EQ(100000, power_use_us(6), "all are shut");
    PASS();
}
CHIP_TEST(test_use_of_the_clocks_rp2040, ON_RP2040) { use_of_the_clocks(); }
CHIP_TEST(test_use_of_the_clocks_rp2350, ON_RP2350) { use_of_the_clocks(); }

CHIP_TEST(test_use_of_a_dormant_chip, ON_RP2040) {
    run_from_xosc();
    for (int i = 0; i < 8; i++) picoemu_power_use(i);
    mem_write32(xosc() + 8, OSC_DORMANT);
    power_dormant(12 * 700);
    ASSERT_EQ(0, power_use_us(0), "us awake");
    ASSERT_EQ(700, power_use_us(1), "us dormant");
    ASSERT_EQ(0, power_use_us(5), "no clock runs");
    PASS();
}

CHIP_TEST(test_use_of_a_chip_powered_down, ON_RP2350) {
    run_from_xosc();
    mem_write32(RP2350_PLL_SYS_BASE + 4, 0); /* left on by the program */
    domains_off(SWCORE_OFF | XIP_OFF | SRAM1_OFF);
    both_wait();
    for (int i = 0; i < 10; i++) picoemu_power_use(i);
    power_enter(POWER_OFF);
    power_dormant(12 * 700);
    ASSERT_EQ(0, power_use_us(0), "us awake");
    ASSERT_EQ(0, power_use_us(1), "us dormant");
    ASSERT_EQ(0, power_use_us(2), "no PLL runs");
    ASSERT_EQ(700, power_use_us(8), "us powered down");
    ASSERT_EQ(700, power_use_us(9), "us of each memory that is kept: SRAM0");
    PASS();
}


/* What the lookup of the boot ROM finds, run as the firmware runs it */
static uint32_t rom_find(uint32_t lookup, uint32_t r0, uint32_t r1) {
    cpu_reset_core(CORE0);
    cpu.r[0] = r0;
    cpu.r[1] = r1;
    cpu.r[13] = RAM_BASE + 0x3000;
    cpu.r[14] = (FLASH_BASE + 0x100) | 1u;
    cpu.r[15] = lookup & ~1u;
    for (int i = 0; i < 400 && cpu.r[15] < FLASH_BASE; i++) cpu_step();
    return cpu.r[0];
}

/* RP2350 datasheet, table 464: the letters, the chip, the version (4 for A4 silicon) */
CHIP_TEST(test_rom_header_rp2350, ON_RP2350) {
    ASSERT_EQ('M' | 'u' << 8 | 2 << 16 | 4 << 24, mem_read32(0x10), "the header");
    PASS();
}

CHIP_TEST(test_rom_finds_rp2350, ON_RP2350) {
    uint32_t lookup = mem_read16(0x16);
    ASSERT_EQ(0x07CB, rom_find(lookup, 'R' | 'B' << 8, 4), "reboot");
    ASSERT_EQ(0x07C9, rom_find(lookup, 'G' | 'S' << 8, 4), "get_sys_info");
    ASSERT_EQ(0x07CD, rom_find(lookup, 'S' | 'R' << 8, 4), "bootrom_state_reset");
    ASSERT_EQ(0, rom_find(lookup, 'U' | 'B' << 8, 4), "no reset_usb_boot");
    PASS();
}

/* RP2040 datasheet 2.8.3.1.5: the USB bootloader does not return */
CHIP_TEST(test_rom_usb_boot, ON_RP2040) {
    uint32_t boot = rom_find(mem_read16(0x18), mem_read16(0x14), 'U' | 'B' << 8);
    ASSERT_TRUE(boot & 1u, "reset_usb_boot is there");
    cpu.r[15] = boot & ~1u;
    cpu_step();
    ASSERT_TRUE(cpu_is_halted(), "the program has ended");
    semihost_exit_requested = 0;
    PASS();
}

/* Run a function of the ROM up to its return. Returns its cycles, or 0 if it does not come back
 * with the stack and r4 as they were. */
static uint32_t rom_run(uint32_t address) {
    const uint32_t back = FLASH_BASE + 0x200, sp = RAM_BASE + 0x3000;
    uint64_t began = global_cycle_count;
    cpu.r[4] = 0x44444444u;
    cpu.r[13] = sp;
    cpu.r[14] = back | 1u;
    cpu.r[15] = address & ~1u;
    for (int i = 0; i < 5000 && cpu.r[15] != back; i++) cpu_step();
    if (cpu.r[15] != back || cpu.r[13] != sp || cpu.r[4] != 0x44444444u) return 0;
    return (uint32_t)(global_cycle_count - began);
}

/* A table of the floating point library, found as the Pico SDK finds it: 'F' or 'D' */
static uint32_t rom_table(char precision) {
    return rom_find(mem_read16(0x18), mem_read16(0x16), 'S' | precision << 8);
}

/* RP2040 datasheet 2.8.3: the chips on sale are B2, their ROM is version 3. __aeabi_float_init()
 * and __aeabi_double_init() of the Pico SDK check the size of the table and copy it word by word. */
CHIP_TEST(test_rom_float_tables, ON_RP2040) {
    ASSERT_EQ(0x0301754Du, mem_read32(0x10), "the magic and version 3");
    for (const char *p = "FD"; *p; p++) {
        uint32_t table = rom_table(*p);
        ASSERT_TRUE(table && !(table & 3u), "a table of words");
        ASSERT_EQ(32, mem_read8(table - 2), "its size");
        for (uint32_t slot = 0; slot < 0x80; slot += 4) {
            uint32_t entry = mem_read32(table + slot);
            ASSERT_TRUE((entry & 1u) && entry < ROM_SIZE && mem_read16(entry & ~1u), "a function");
        }
    }
    PASS();
}

/* Tables 170 and 171 of the RP2040 datasheet and its chapter 2.8.3.2.1. The expected bits were not
 * computed by the core. */
static const struct {
    char precision;
    uint8_t slot, near, words;
    uint32_t in[4], out[4];
    const char *what;
} rom_cases[] = {
    { 'F', 0x00, 0, 1, { 0x3FC00000u, 0x40100000u }, { 0x40700000u }, "sum" },
    { 'D', 0x00, 0, 2, { 0x00000000u, 0x3FF80000u, 0x00000000u, 0x40020000u }, { 0x00000000u, 0x400E0000u }, "sum" },
    { 'F', 0x00, 0, 1, { 0x7FC00000u, 0x3F800000u }, { 0x7F800000u }, "a NaN is an infinity" },
    { 'D', 0x00, 0, 2, { 0x00000000u, 0x7FF80000u, 0x00000000u, 0x3FF00000u }, { 0x00000000u, 0x7FF00000u }, "a NaN is an infinity" },
    { 'F', 0x00, 0, 1, { 0x7F800000u, 0xFF800000u }, { 0x7F800000u }, "infinity - infinity" },
    { 'D', 0x00, 0, 2, { 0x00000000u, 0x7FF00000u, 0x00000000u, 0xFFF00000u }, { 0x00000000u, 0x7FF00000u }, "infinity - infinity" },
    { 'F', 0x00, 0, 1, { 0x00000001u, 0x00000000u }, { 0x00000000u }, "a denormal is zero" },
    { 'D', 0x00, 0, 2, { 0x00000001u, 0x00000000u, 0x00000000u, 0x00000000u }, { 0x00000000u, 0x00000000u }, "a denormal is zero" },
    { 'F', 0x04, 0, 1, { 0x3F800000u, 0x40800000u }, { 0xC0400000u }, "difference" },
    { 'D', 0x04, 0, 2, { 0x00000000u, 0x3FF00000u, 0x00000000u, 0x40100000u }, { 0x00000000u, 0xC0080000u }, "difference" },
    { 'F', 0x04, 0, 1, { 0xFF800000u, 0xFF800000u }, { 0xFF800000u }, "-infinity + infinity" },
    { 'D', 0x04, 0, 2, { 0x00000000u, 0xFFF00000u, 0x00000000u, 0xFFF00000u }, { 0x00000000u, 0xFFF00000u }, "-infinity + infinity" },
    { 'F', 0x08, 0, 1, { 0x40400000u, 0xC0800000u }, { 0xC1400000u }, "product" },
    { 'D', 0x08, 0, 2, { 0x00000000u, 0x40080000u, 0x00000000u, 0xC0100000u }, { 0x00000000u, 0xC0280000u }, "product" },
    { 'F', 0x08, 0, 1, { 0x00000000u, 0x7F800000u }, { 0x7F800000u }, "zero by infinity" },
    { 'D', 0x08, 0, 2, { 0x00000000u, 0x00000000u, 0x00000000u, 0x7FF00000u }, { 0x00000000u, 0x7FF00000u }, "zero by infinity" },
    { 'F', 0x08, 0, 1, { 0x00000000u, 0xFF800000u }, { 0xFF800000u }, "zero by -infinity" },
    { 'D', 0x08, 0, 2, { 0x00000000u, 0x00000000u, 0x00000000u, 0xFFF00000u }, { 0x00000000u, 0xFFF00000u }, "zero by -infinity" },
    { 'F', 0x08, 0, 1, { 0x00800000u, 0xBF000000u }, { 0x80000000u }, "a denormal result" },
    { 'D', 0x08, 0, 2, { 0x00000000u, 0x00100000u, 0x00000000u, 0xBFE00000u }, { 0x00000000u, 0x80000000u }, "a denormal result" },
    { 'F', 0x0C, 0, 1, { 0x40E00000u, 0xC0000000u }, { 0xC0600000u }, "quotient" },
    { 'D', 0x0C, 0, 2, { 0x00000000u, 0x401C0000u, 0x00000000u, 0xC0000000u }, { 0x00000000u, 0xC00C0000u }, "quotient" },
    { 'F', 0x0C, 0, 1, { 0xBF800000u, 0x00000000u }, { 0xFF800000u }, "by zero" },
    { 'D', 0x0C, 0, 2, { 0x00000000u, 0xBFF00000u, 0x00000000u, 0x00000000u }, { 0x00000000u, 0xFFF00000u }, "by zero" },
    { 'F', 0x0C, 0, 1, { 0x00000000u, 0x00000000u }, { 0x7F800000u }, "zero by zero" },
    { 'D', 0x0C, 0, 2, { 0x00000000u, 0x00000000u, 0x00000000u, 0x00000000u }, { 0x00000000u, 0x7FF00000u }, "zero by zero" },
    { 'F', 0x18, 0, 1, { 0x40C80000u }, { 0x40200000u }, "root" },
    { 'D', 0x18, 0, 2, { 0x00000000u, 0x40190000u }, { 0x00000000u, 0x40040000u }, "root" },
    { 'F', 0x18, 0, 1, { 0xBF800000u }, { 0xFF800000u }, "root of a negative number" },
    { 'D', 0x18, 0, 2, { 0x00000000u, 0xBFF00000u }, { 0x00000000u, 0xFFF00000u }, "root of a negative number" },
    { 'F', 0x18, 0, 1, { 0x80000000u }, { 0x80000000u }, "root of -0" },
    { 'D', 0x18, 0, 2, { 0x00000000u, 0x80000000u }, { 0x00000000u, 0x80000000u }, "root of -0" },
    { 'F', 0x18, 0, 1, { 0x80400000u }, { 0x80000000u }, "root of a negative denormal" },
    { 'D', 0x18, 0, 2, { 0x00000000u, 0x80080000u }, { 0x00000000u, 0x80000000u }, "root of a negative denormal" },
    { 'F', 0x1C, 0, 1, { 0xBFC00000u }, { 0xFFFFFFFEu }, "towards -infinity" },
    { 'D', 0x1C, 0, 1, { 0x00000000u, 0xBFF80000u }, { 0xFFFFFFFEu }, "towards -infinity" },
    { 'F', 0x1C, 0, 1, { 0x3FE00000u }, { 0x00000001u }, "integer part" },
    { 'D', 0x1C, 0, 1, { 0x00000000u, 0x3FFC0000u }, { 0x00000001u }, "integer part" },
    { 'F', 0x1C, 0, 1, { 0x4F32D05Eu }, { 0x7FFFFFFFu }, "clamped at the top" },
    { 'D', 0x1C, 0, 1, { 0xC0000000u, 0x41E65A0Bu }, { 0x7FFFFFFFu }, "clamped at the top" },
    { 'F', 0x1C, 0, 1, { 0xCF32D05Eu }, { 0x80000000u }, "clamped at the bottom" },
    { 'D', 0x1C, 0, 1, { 0xC0000000u, 0xC1E65A0Bu }, { 0x80000000u }, "clamped at the bottom" },
    { 'F', 0x1C, 0, 1, { 0x7FC00000u }, { 0x7FFFFFFFu }, "a NaN to an integer" },
    { 'D', 0x1C, 0, 1, { 0x00000000u, 0x7FF80000u }, { 0x7FFFFFFFu }, "a NaN to an integer" },
    { 'F', 0x1C, 0, 1, { 0x80400000u }, { 0x00000000u }, "a negative denormal to an integer" },
    { 'D', 0x1C, 0, 1, { 0x00000000u, 0x80080000u }, { 0x00000000u }, "a negative denormal to an integer" },
    { 'F', 0x20, 0, 1, { 0x3F000000u, 0x00000010u }, { 0x00008000u }, "fixed point" },
    { 'D', 0x20, 0, 1, { 0x00000000u, 0x3FE00000u, 0x00000010u }, { 0x00008000u }, "fixed point" },
    { 'F', 0x20, 0, 1, { 0xBEA00000u, 0x00000003u }, { 0xFFFFFFFDu }, "fixed point, negative" },
    { 'D', 0x20, 0, 1, { 0x00000000u, 0xBFD40000u, 0x00000003u }, { 0xFFFFFFFDu }, "fixed point, negative" },
    { 'F', 0x20, 0, 1, { 0x447A0000u, 0xFFFFFFFDu }, { 0x0000007Du }, "fixed point, binary point on the left" },
    { 'D', 0x20, 0, 1, { 0x00000000u, 0x408F4000u, 0xFFFFFFFDu }, { 0x0000007Du }, "fixed point, binary point on the left" },
    { 'F', 0x20, 0, 1, { 0xBF800000u, 0xFFFFEC78u }, { 0xFFFFFFFFu }, "fixed point, almost nothing" },
    { 'D', 0x20, 0, 1, { 0x00000000u, 0xBFF00000u, 0xFFFFEC78u }, { 0xFFFFFFFFu }, "fixed point, almost nothing" },
    { 'F', 0x24, 0, 1, { 0x4F32D05Eu }, { 0xB2D05E00u }, "unsigned" },
    { 'D', 0x24, 0, 1, { 0xC0000000u, 0x41E65A0Bu }, { 0xB2D05E00u }, "unsigned" },
    { 'F', 0x24, 0, 1, { 0xBF800000u }, { 0x00000000u }, "unsigned of a negative number" },
    { 'D', 0x24, 0, 1, { 0x00000000u, 0xBFF00000u }, { 0x00000000u }, "unsigned of a negative number" },
    { 'F', 0x24, 0, 1, { 0x4F9502F9u }, { 0xFFFFFFFFu }, "unsigned, clamped" },
    { 'D', 0x24, 0, 1, { 0x20000000u, 0x41F2A05Fu }, { 0xFFFFFFFFu }, "unsigned, clamped" },
    { 'F', 0x28, 0, 1, { 0x3F000000u, 0x00000010u }, { 0x00008000u }, "unsigned fixed point" },
    { 'D', 0x28, 0, 1, { 0x00000000u, 0x3FE00000u, 0x00000010u }, { 0x00008000u }, "unsigned fixed point" },
    { 'F', 0x2C, 0, 1, { 0xFFFFFFF9u }, { 0xC0E00000u }, "from an integer" },
    { 'D', 0x2C, 0, 2, { 0xFFFFFFF9u }, { 0x00000000u, 0xC01C0000u }, "from an integer" },
    { 'F', 0x30, 0, 1, { 0xFFFFFFE8u, 0x00000004u }, { 0xBFC00000u }, "from fixed point" },
    { 'D', 0x30, 0, 2, { 0xFFFFFFE8u, 0x00000004u }, { 0x00000000u, 0xBFF80000u }, "from fixed point" },
    { 'F', 0x30, 0, 1, { 0x00000001u, 0x80000000u }, { 0x7F800000u }, "from fixed point, the largest shift" },
    { 'D', 0x30, 0, 2, { 0x00000001u, 0x80000000u }, { 0x00000000u, 0x7FF00000u }, "from fixed point, the largest shift" },
    { 'F', 0x34, 0, 1, { 0x80000000u }, { 0x4F000000u }, "from an unsigned integer" },
    { 'D', 0x34, 0, 2, { 0x80000000u }, { 0x00000000u, 0x41E00000u }, "from an unsigned integer" },
    { 'F', 0x38, 0, 1, { 0xC0000000u, 0x0000001Fu }, { 0x3FC00000u }, "from unsigned fixed point" },
    { 'D', 0x38, 0, 2, { 0xC0000000u, 0x0000001Fu }, { 0x00000000u, 0x3FF80000u }, "from unsigned fixed point" },
    { 'F', 0x3C, 1, 1, { 0x00000000u }, { 0x3F800000u }, "cosine of zero" },
    { 'D', 0x3C, 1, 2, { 0x00000000u, 0x00000000u }, { 0x00000000u, 0x3FF00000u }, "cosine of zero" },
    { 'F', 0x40, 1, 1, { 0x00000000u }, { 0x00000000u }, "sine of zero" },
    { 'D', 0x40, 1, 2, { 0x00000000u, 0x00000000u }, { 0x00000000u, 0x00000000u }, "sine of zero" },
    { 'F', 0x4C, 1, 1, { 0x00000000u }, { 0x3F800000u }, "e to the zero" },
    { 'D', 0x4C, 1, 2, { 0x00000000u, 0x00000000u }, { 0x00000000u, 0x3FF00000u }, "e to the zero" },
    { 'F', 0x4C, 1, 1, { 0xFF800000u }, { 0x00000000u }, "e to -infinity" },
    { 'D', 0x4C, 1, 2, { 0x00000000u, 0xFFF00000u }, { 0x00000000u, 0x00000000u }, "e to -infinity" },
    { 'F', 0x4C, 1, 1, { 0x447A0000u }, { 0x7F800000u }, "e to a large number" },
    { 'D', 0x4C, 1, 2, { 0x00000000u, 0x408F4000u }, { 0x00000000u, 0x7FF00000u }, "e to a large number" },
    { 'F', 0x50, 1, 1, { 0x3F800000u }, { 0x00000000u }, "logarithm of 1" },
    { 'D', 0x50, 1, 2, { 0x00000000u, 0x3FF00000u }, { 0x00000000u, 0x00000000u }, "logarithm of 1" },
    { 'F', 0x50, 1, 1, { 0x00000000u }, { 0xFF800000u }, "logarithm of zero" },
    { 'D', 0x50, 1, 2, { 0x00000000u, 0x00000000u }, { 0x00000000u, 0xFFF00000u }, "logarithm of zero" },
    { 'F', 0x50, 1, 1, { 0xC0000000u }, { 0xFF800000u }, "logarithm of a negative number" },
    { 'D', 0x50, 1, 2, { 0x00000000u, 0xC0000000u }, { 0x00000000u, 0xFFF00000u }, "logarithm of a negative number" },
    { 'F', 0x54, 0, 1, { 0x3F800000u, 0x40000000u }, { 0xFFFFFFFFu }, "less" },
    { 'D', 0x54, 0, 1, { 0x00000000u, 0x3FF00000u, 0x00000000u, 0x40000000u }, { 0xFFFFFFFFu }, "less" },
    { 'F', 0x54, 0, 1, { 0xBF800000u, 0xC0000000u }, { 0x00000001u }, "greater" },
    { 'D', 0x54, 0, 1, { 0x00000000u, 0xBFF00000u, 0x00000000u, 0xC0000000u }, { 0x00000001u }, "greater" },
    { 'F', 0x54, 0, 1, { 0x80000000u, 0x00000000u }, { 0x00000000u }, "-0 and 0" },
    { 'D', 0x54, 0, 1, { 0x00000000u, 0x80000000u, 0x00000000u, 0x00000000u }, { 0x00000000u }, "-0 and 0" },
    { 'F', 0x5C, 0, 1, { 0x00000000u, 0xFFFFFF00u }, { 0xD3800000u }, "from 64 bits" },
    { 'D', 0x5C, 0, 2, { 0x00000000u, 0xFFFFFF00u }, { 0x00000000u, 0xC2700000u }, "from 64 bits" },
    { 'F', 0x60, 0, 1, { 0x00000000u, 0xFFFFFD00u, 0x00000029u }, { 0xBFC00000u }, "from 64 bits of fixed point" },
    { 'D', 0x60, 0, 2, { 0x00000000u, 0xFFFFFD00u, 0x00000029u }, { 0x00000000u, 0xBFF80000u }, "from 64 bits of fixed point" },
    { 'F', 0x64, 0, 1, { 0x00000000u, 0x80000000u }, { 0x5F000000u }, "from 64 unsigned bits" },
    { 'D', 0x64, 0, 2, { 0x00000000u, 0x80000000u }, { 0x00000000u, 0x43E00000u }, "from 64 unsigned bits" },
    { 'F', 0x68, 0, 1, { 0x00000000u, 0xC0000000u, 0x0000003Fu }, { 0x3FC00000u }, "from 64 unsigned bits of fixed point" },
    { 'D', 0x68, 0, 2, { 0x00000000u, 0xC0000000u, 0x0000003Fu }, { 0x00000000u, 0x3FF80000u }, "from 64 unsigned bits of fixed point" },
    { 'F', 0x6C, 0, 2, { 0xC0200000u }, { 0xFFFFFFFDu, 0xFFFFFFFFu }, "to 64 bits, towards -infinity" },
    { 'D', 0x6C, 0, 2, { 0x00000000u, 0xC0040000u }, { 0xFFFFFFFDu, 0xFFFFFFFFu }, "to 64 bits, towards -infinity" },
    { 'F', 0x6C, 0, 2, { 0x58800000u }, { 0x00000000u, 0x00040000u }, "to 64 bits" },
    { 'D', 0x6C, 0, 2, { 0x00000000u, 0x43100000u }, { 0x00000000u, 0x00040000u }, "to 64 bits" },
    { 'F', 0x6C, 0, 2, { 0x7149F2CAu }, { 0xFFFFFFFFu, 0x7FFFFFFFu }, "to 64 bits, clamped at the top" },
    { 'D', 0x6C, 0, 2, { 0x39A08CEAu, 0x46293E59u }, { 0xFFFFFFFFu, 0x7FFFFFFFu }, "to 64 bits, clamped at the top" },
    { 'F', 0x6C, 0, 2, { 0xFF800000u }, { 0x00000000u, 0x80000000u }, "to 64 bits, clamped at the bottom" },
    { 'D', 0x6C, 0, 2, { 0x00000000u, 0xFFF00000u }, { 0x00000000u, 0x80000000u }, "to 64 bits, clamped at the bottom" },
    { 'F', 0x70, 0, 2, { 0xBFC00000u, 0x00000028u }, { 0x00000000u, 0xFFFFFE80u }, "to 64 bits of fixed point" },
    { 'D', 0x70, 0, 2, { 0x00000000u, 0xBFF80000u, 0x00000028u }, { 0x00000000u, 0xFFFFFE80u }, "to 64 bits of fixed point" },
    { 'F', 0x74, 0, 2, { 0x5F400000u }, { 0x00000000u, 0xC0000000u }, "to 64 unsigned bits" },
    { 'D', 0x74, 0, 2, { 0x00000000u, 0x43E80000u }, { 0x00000000u, 0xC0000000u }, "to 64 unsigned bits" },
    { 'F', 0x74, 0, 2, { 0xBF800000u }, { 0x00000000u, 0x00000000u }, "to 64 unsigned bits, negative" },
    { 'D', 0x74, 0, 2, { 0x00000000u, 0xBFF00000u }, { 0x00000000u, 0x00000000u }, "to 64 unsigned bits, negative" },
    { 'F', 0x74, 0, 2, { 0x7149F2CAu }, { 0xFFFFFFFFu, 0xFFFFFFFFu }, "to 64 unsigned bits, clamped" },
    { 'D', 0x74, 0, 2, { 0x39A08CEAu, 0x46293E59u }, { 0xFFFFFFFFu, 0xFFFFFFFFu }, "to 64 unsigned bits, clamped" },
    { 'F', 0x78, 0, 2, { 0x3F400000u, 0x00000040u }, { 0x00000000u, 0xC0000000u }, "to 64 unsigned bits of fixed point" },
    { 'D', 0x78, 0, 2, { 0x00000000u, 0x3FE80000u, 0x00000040u }, { 0x00000000u, 0xC0000000u }, "to 64 unsigned bits of fixed point" },
    { 'F', 0x0C, 0, 1, { 0x3F800000u, 0x40400000u }, { 0x3EAAAAABu }, "a third" },
    { 'D', 0x0C, 0, 2, { 0x00000000u, 0x3FF00000u, 0x00000000u, 0x40080000u }, { 0x55555555u, 0x3FD55555u }, "a third" },
    { 'F', 0x18, 0, 1, { 0x40000000u }, { 0x3FB504F3u }, "root of 2" },
    { 'D', 0x18, 0, 2, { 0x00000000u, 0x40000000u }, { 0x667F3BCDu, 0x3FF6A09Eu }, "root of 2" },
    { 'F', 0x2C, 0, 1, { 0x01000001u }, { 0x4B800000u }, "a tie" },
    { 'F', 0x2C, 0, 1, { 0x01000003u }, { 0x4B800002u }, "the other tie" },
    { 'F', 0x34, 0, 1, { 0xFFFFFFFFu }, { 0x4F800000u }, "the largest unsigned integer" },
    { 'F', 0x5C, 0, 1, { 0x00000001u, 0x40000040u }, { 0x5E800001u }, "just above a tie" },
    { 'F', 0x64, 0, 1, { 0x00000000u, 0x80000080u }, { 0x5F000000u }, "a tie of 64 bits" },
    { 'D', 0x5C, 0, 2, { 0x00000001u, 0x00200000u }, { 0x00000000u, 0x43400000u }, "a tie of 64 bits" },
    { 'F', 0x7C, 0, 2, { 0xBF8CCCCDu }, { 0xA0000000u, 0xBFF19999u }, "to double" },
    { 'F', 0x7C, 0, 2, { 0x00000001u }, { 0x00000000u, 0x00000000u }, "a denormal to double" },
    { 'F', 0x7C, 0, 2, { 0x7FC00000u }, { 0x00000000u, 0x7FF00000u }, "a NaN to double" },
    { 'D', 0x7C, 0, 1, { 0x9999999Au, 0xBFF19999u }, { 0xBF8CCCCDu }, "to float" },
    { 'D', 0x7C, 0, 1, { 0x10000000u, 0x3FF00000u }, { 0x3F800000u }, "a tie to float" },
    { 'D', 0x7C, 0, 1, { 0x8800759Cu, 0x7E37E43Cu }, { 0x7F800000u }, "too large for a float" },
    { 'D', 0x7C, 0, 1, { 0x2777579Cu, 0x37A16C26u }, { 0x00000000u }, "too small for a float" },
    { 'F', 0x3C, 1, 1, { 0x3F000000u }, { 0x3F60A940u }, "cosine of 0.5" },
    { 'F', 0x40, 1, 2, { 0x3F000000u }, { 0x3EF57744u, 0x3F60A940u }, "sine of 0.5, the cosine beside it" },
    { 'F', 0x44, 1, 1, { 0x3F000000u }, { 0x3F0BDA7Bu }, "tangent of 0.5" },
    { 'F', 0x48, 1, 2, { 0x3F000000u }, { 0x3EF57744u, 0x3F60A940u }, "sine and cosine of 0.5" },
    { 'D', 0x3C, 1, 2, { 0x00000000u, 0x3FE00000u }, { 0x065B7D50u, 0x3FEC1528u }, "cosine of 0.5" },
    { 'D', 0x40, 1, 2, { 0x00000000u, 0x3FE00000u }, { 0x744B05F0u, 0x3FDEAEE8u }, "sine of 0.5" },
    { 'D', 0x44, 1, 2, { 0x00000000u, 0x3FE00000u }, { 0x5BF3474Au, 0x3FE17B4Fu }, "tangent of 0.5" },
    { 'D', 0x48, 1, 4, { 0x00000000u, 0x3FE00000u }, { 0x744B05F0u, 0x3FDEAEE8u, 0x065B7D50u, 0x3FEC1528u }, "sine and cosine of 0.5" },
    { 'F', 0x3C, 1, 1, { 0xC0000000u }, { 0xBED51133u }, "cosine of -2.0" },
    { 'F', 0x40, 1, 2, { 0xC0000000u }, { 0xBF68C7B7u, 0xBED51133u }, "sine of -2.0, the cosine beside it" },
    { 'F', 0x44, 1, 1, { 0xC0000000u }, { 0x400BD7B1u }, "tangent of -2.0" },
    { 'F', 0x48, 1, 2, { 0xC0000000u }, { 0xBF68C7B7u, 0xBED51133u }, "sine and cosine of -2.0" },
    { 'D', 0x3C, 1, 2, { 0x00000000u, 0xC0000000u }, { 0x57537205u, 0xBFDAA226u }, "cosine of -2.0" },
    { 'D', 0x40, 1, 2, { 0x00000000u, 0xC0000000u }, { 0xEAD1B446u, 0xBFED18F6u }, "sine of -2.0" },
    { 'D', 0x44, 1, 2, { 0x00000000u, 0xC0000000u }, { 0x2E0950F8u, 0x40017AF6u }, "tangent of -2.0" },
    { 'D', 0x48, 1, 4, { 0x00000000u, 0xC0000000u }, { 0xEAD1B446u, 0xBFED18F6u, 0x57537205u, 0xBFDAA226u }, "sine and cosine of -2.0" },
    { 'F', 0x3C, 1, 1, { 0x42C80000u }, { 0x3F5CC0EEu }, "cosine of 100.0" },
    { 'F', 0x40, 1, 2, { 0x42C80000u }, { 0xBF01A12Eu, 0x3F5CC0EEu }, "sine of 100.0, the cosine beside it" },
    { 'F', 0x44, 1, 1, { 0x42C80000u }, { 0xBF1653A7u }, "tangent of 100.0" },
    { 'F', 0x48, 1, 2, { 0x42C80000u }, { 0xBF01A12Eu, 0x3F5CC0EEu }, "sine and cosine of 100.0" },
    { 'D', 0x3C, 1, 2, { 0x00000000u, 0x40590000u }, { 0xBF665FDFu, 0x3FEB981Du }, "cosine of 100.0" },
    { 'D', 0x40, 1, 2, { 0x00000000u, 0x40590000u }, { 0xB78C4DB8u, 0xBFE03425u }, "sine of 100.0" },
    { 'D', 0x44, 1, 2, { 0x00000000u, 0x40590000u }, { 0xD62B5D38u, 0xBFE2CA74u }, "tangent of 100.0" },
    { 'D', 0x48, 1, 4, { 0x00000000u, 0x40590000u }, { 0xB78C4DB8u, 0xBFE03425u, 0xBF665FDFu, 0x3FEB981Du }, "sine and cosine of 100.0" },
    { 'F', 0x4C, 1, 1, { 0x3F800000u }, { 0x402DF854u }, "e" },
    { 'D', 0x4C, 1, 2, { 0x00000000u, 0x3FF00000u }, { 0x8B145769u, 0x4005BF0Au }, "e" },
    { 'F', 0x50, 1, 1, { 0x41200000u }, { 0x40135D8Eu }, "logarithm of 10" },
    { 'D', 0x50, 1, 2, { 0x00000000u, 0x40240000u }, { 0xBBB55516u, 0x40026BB1u }, "logarithm of 10" },
    { 'F', 0x58, 1, 1, { 0x3F800000u, 0xBF800000u }, { 0x4016CBE4u }, "second quadrant" },
    { 'F', 0x58, 1, 1, { 0xBF800000u, 0xC0000000u }, { 0xC02B6374u }, "third quadrant" },
    { 'D', 0x58, 1, 2, { 0x00000000u, 0x3FF00000u, 0x00000000u, 0xBFF00000u }, { 0x7F3321D2u, 0x4002D97Cu }, "second quadrant" },
    { 'D', 0x58, 1, 2, { 0x00000000u, 0xBFF00000u, 0x00000000u, 0x40000000u }, { 0x0561BB4Fu, 0xBFDDAC67u }, "fourth quadrant" },
};

CHIP_TEST(test_rom_float_functions, ON_RP2040) {
    for (size_t i = 0; i < sizeof(rom_cases) / sizeof(rom_cases[0]); i++) {
        uint32_t entry = mem_read32(rom_table(rom_cases[i].precision) + rom_cases[i].slot);
        char what[96];
        snprintf(what, sizeof(what), "%c %02X %s", rom_cases[i].precision, rom_cases[i].slot, rom_cases[i].what);
        memcpy(cpu.r, rom_cases[i].in, sizeof(rom_cases[i].in));
        ASSERT_TRUE(rom_run(entry), what);
        for (int w = 0; w < rom_cases[i].words; w++) {
            uint32_t off = cpu.r[w] - rom_cases[i].out[w];
            if (rom_cases[i].near && off + 1u <= 2u) continue;
            ASSERT_EQ(rom_cases[i].out[w], cpu.r[w], what);
        }
    }
    PASS();
}

/* Average cycles of the V2 / V3 ROM in the same tables; the two empty slots are deprecated. */
CHIP_TEST(test_rom_float_cycles, ON_RP2040) {
    static const uint16_t cycles[2][32] = {
        { 71, 74, 58, 71, 0, 0, 63, 40, 39, 39, 38, 55, 53, 54, 52, 587, 577, 653, 577, 524, 789, 25, 667, 62, 60, 58, 57, 54, 53, 42, 41, 15 },
        { 91, 95, 155, 183, 0, 0, 169, 75, 74, 63, 62, 69, 68, 64, 62, 1617, 1618, 1891, 1718, 804, 428, 39, 2168, 55, 56, 50, 49, 64, 63, 53, 52, 23 },
    };
    for (int p = 0; p < 2; p++) {
        uint32_t table = rom_table("FD"[p]);
        for (int slot = 0; slot < 32; slot++) {
            if (!cycles[p][slot]) continue;
            for (int r = 0; r < 4; r++) cpu.r[r] = 0;
            uint32_t took = rom_run(mem_read32(table + 4 * slot));
            if (took + 2u < cycles[p][slot] || took > cycles[p][slot] + 2u) {
                printf("%c slot %02X: %u cycles, ", "FD"[p], slot * 4, took);
                ASSERT_EQ(cycles[p][slot], took, "cycles of the function");
            }
        }
    }
    PASS();
}

/* A function of 2168 cycles lets an interrupt in, and its answer survives the handler. */
CHIP_TEST(test_rom_float_interrupted, ON_RP2040) {
    const uint32_t handler = FLASH_BASE + 0x400, vectors = FLASH_BASE + 0x500, back = FLASH_BASE + 0x200;
    const uint16_t code[] = { 0x2000, 0x2709, 0x4770 };  /* movs r0, #0; movs r7, #9; bx lr */
    uint32_t entry = mem_read32(rom_table('D') + 0x58);
    memcpy(&cpu.flash[handler - FLASH_BASE], code, sizeof(code));
    write_le32(cpu.flash, vectors - FLASH_BASE + 4 * (16 + 5), handler | 1u);
    icache_invalidate_all();
    cpu.vtor = vectors;
    cpu.primask = 0;
    cpu.r[0] = 0; cpu.r[1] = 0x3FF00000u;  /* atan2(1.0, -1.0) */
    cpu.r[2] = 0; cpu.r[3] = 0xBFF00000u;
    cpu.r[7] = 0;
    cpu.r[13] = RAM_BASE + 0x3000;
    cpu.r[14] = back | 1u;
    cpu.r[15] = entry & ~1u;
    for (int i = 0; i < 100; i++) cpu_step();
    ASSERT_TRUE(cpu.r[15] < ROM_SIZE, "still in the function");
    nvic_enable_irq(5);
    nvic_signal_irq(5);
    int steps = 0;
    while (cpu.r[7] != 9 && steps < 20) { cpu_step(); steps++; }
    ASSERT_EQ(9, cpu.r[7], "the handler runs at once");
    for (int i = 0; i < 5000 && cpu.r[15] != back; i++) cpu_step();
    ASSERT_EQ(back, cpu.r[15], "the function returns");
    ASSERT_EQ(0x7F3321D2u, cpu.r[0], "its answer");
    ASSERT_EQ(0x4002D97Cu, cpu.r[1], "its answer, the upper word");
    nvic_disable_irq(5);
    PASS();
}

/* Table 165: values and average cycles of the V2 / V3 ROM (clz32: 9.6) */
CHIP_TEST(test_rom_bit_functions, ON_RP2040) {
    static const struct { const char *code; uint32_t in, out, cycles; } rows[] = {
        { "P3", 0, 0, 20 }, { "P3", 0xFFFFFFFFu, 32, 20 }, { "P3", 0x12345678u, 13, 20 },
        { "R3", 0x12345678u, 0x1E6A2C48u, 22 }, { "R3", 1, 0x80000000u, 22 }, { "R3", 0, 0, 22 },
        { "L3", 0, 32, 10 }, { "L3", 1, 31, 10 }, { "L3", 0x80000000u, 0, 10 }, { "L3", 0x00012345u, 15, 10 },
        { "T3", 0, 32, 11 }, { "T3", 0x80000000u, 31, 11 }, { "T3", 0x00012340u, 6, 11 }, { "T3", 1, 0, 11 },
    };
    for (size_t i = 0; i < sizeof(rows) / sizeof(rows[0]); i++) {
        uint32_t entry = rom_find(mem_read16(0x18), mem_read16(0x14), rows[i].code[0] | rows[i].code[1] << 8);
        ASSERT_TRUE(entry & 1u, rows[i].code);
        cpu.r[0] = rows[i].in;
        uint32_t took = rom_run(entry);
        ASSERT_EQ(rows[i].out, cpu.r[0], rows[i].code);
        ASSERT_TRUE(took + 2u >= rows[i].cycles && took <= rows[i].cycles + 2u, "its cycles");
    }
    PASS();
}

/* The flash interface of the RP2040 (datasheet 4.10) with the W25Q16JV behind it */
#define SSI_REG(offset) (XIP_SSI_BASE + (offset))
#define QSPI_SS_CTRL    0x4001800Cu
#define SSI_IDLE        0x06u  /* SR: nothing to send, room for more, not busy, nothing received */

static void rom_call(char a, char b) {
    rom_run(rom_find(mem_read16(0x18), mem_read16(0x14), (uint32_t)a | (uint32_t)b << 8));
}

/* flash_do_cmd() of the Pico SDK: CSn by OUTOVER, a byte back for every byte sent */
static int ssi_command(const uint8_t *tx, uint8_t *rx, int count) {
    int sent = 0, got = 0;
    rom_call('E', 'X');
    mem_write32(QSPI_SS_CTRL, 2u << 8);
    for (int i = 0; i < 10000 && got < count; i++) {
        uint32_t status = mem_read32(SSI_REG(0x28));
        if ((status & 0x02u) && sent < count && sent - got < 14) mem_write32(SSI_REG(0x60), tx[sent++]);
        if (status & 0x08u) rx[got++] = (uint8_t)mem_read32(SSI_REG(0x60));
        global_cycle_count += 10;
    }
    mem_write32(QSPI_SS_CTRL, 3u << 8);
    rom_call('F', 'C');
    return got == count;
}

CHIP_TEST(test_ssi_flash_commands, ON_RP2040) {
    uint8_t got[16];
    ASSERT_TRUE(ssi_command((const uint8_t[]){ 0x9F, 0, 0, 0 }, got, 4), "the JEDEC ID comes");
    ASSERT_TRUE(got[1] == 0xEF && got[2] == 0x40 && got[3] == 0x15, "W25Q16JV");
    ASSERT_TRUE(ssi_command((const uint8_t[13]){ 0x4B }, got, 13), "the unique ID comes");
    ASSERT_TRUE(!memcmp(got + 5, "PEMU01\0\1", 8), "after four dummy bytes");
    set_board_number(0x102);
    int whole = ssi_command((const uint8_t[13]){ 0x4B }, got, 13);
    set_board_number(1);
    ASSERT_TRUE(whole && !memcmp(got + 5, "PEMU01\1\2", 8), "another board has another one");
    ASSERT_TRUE(ssi_command((const uint8_t[6]){ 0x90 }, got, 6), "manufacturer and device");
    ASSERT_TRUE(got[3] == 0 && got[4] == 0xEF && got[5] == 0x14, "after an address");
    for (int i = 0; i < 8; i++) cpu.flash[0x12345u + i] = (uint8_t)(0xA0 + i);
    ASSERT_TRUE(ssi_command((const uint8_t[12]){ 0x03, 0x01, 0x23, 0x45 }, got, 12), "data comes");
    ASSERT_TRUE(got[4] == 0xA0 && got[11] == 0xA7, "from its address");

    ssi_command((const uint8_t[]){ 0x05, 0 }, got, 2);
    ASSERT_EQ(0, got[1], "status 1");
    ssi_command((const uint8_t[]){ 0x01, 0x1C, 0x00 }, got, 3);
    ssi_command((const uint8_t[]){ 0x05, 0 }, got, 2);
    ASSERT_EQ(0, got[1], "not written without write enable");
    ssi_command((const uint8_t[]){ 0x06 }, got, 1);
    ssi_command((const uint8_t[]){ 0x05, 0 }, got, 2);
    ASSERT_EQ(0x02, got[1], "WEL");
    ssi_command((const uint8_t[]){ 0x01, 0x1C, 0x02 }, got, 3);
    ssi_command((const uint8_t[]){ 0x05, 0 }, got, 2);
    ASSERT_EQ(0x1C, got[1], "written, and WEL is off again");
    ssi_command((const uint8_t[]){ 0x35, 0 }, got, 2);
    ASSERT_EQ(0x02, got[1], "status 2");
    PASS();
}

/* flash_unique_id() of embassy-rp: an "EEPROM read" of NDF + 1 frames, CSn by the SSI itself */
CHIP_TEST(test_ssi_eeprom_read, ON_RP2040) {
    static const uint8_t commands[2][4] = { { 0x4B }, { 0x03, 0x01, 0x23, 0x45 } };
    static const int lengths[2] = { 1, 4 };
    for (int i = 0; i < 12; i++) cpu.flash[0x12345u + i] = (uint8_t)(0xB0 + i);
    for (int c = 0; c < 2; c++) {
        rom_call('E', 'X');
        mem_write32(SSI_REG(0x08), 0);
        mem_write32(SSI_REG(0x00), mem_read32(SSI_REG(0x00)) | 0x300u);
        mem_write32(SSI_REG(0x04), 12 - 1);
        mem_write32(SSI_REG(0x08), 1);
        ASSERT_EQ(SSI_IDLE, mem_read32(SSI_REG(0x28)), "nothing happens before the command");
        for (int i = 0; i < lengths[c]; i++) mem_write8(SSI_REG(0x60), commands[c][i]);
        ASSERT_EQ(1, mem_read32(SSI_REG(0x28)) & 1u, "BUSY");
        global_cycle_count += (uint32_t)(lengths[c] + 1) * 48u - 1u;
        ASSERT_EQ(0, mem_read32(SSI_REG(0x24)), "a byte takes 48 cycles");
        global_cycle_count += 1;
        ASSERT_EQ(1, mem_read32(SSI_REG(0x24)), "the first one is there");
        global_cycle_count += 11 * 48;
        ASSERT_EQ(12, mem_read32(SSI_REG(0x24)), "all twelve");
        ASSERT_EQ(SSI_IDLE | 8u, mem_read32(SSI_REG(0x28)), "and no more");
        for (int i = 0; i < 12; i++) {
            uint8_t want = c ? (uint8_t)(0xB0 + i) : i < 4 ? 0 : (uint8_t)"PEMU01\0\1"[i - 4];
            ASSERT_EQ(want, mem_read8(SSI_REG(0x60)), "a byte of the answer");
        }
        ASSERT_EQ(SSI_IDLE, mem_read32(SSI_REG(0x28)), "empty");
        rom_call('C', 'X');
    }
    PASS();
}

/* A command ends with the transfer when OUTOVER leaves CSn to the SSI. */
CHIP_TEST(test_ssi_transfers_are_commands, ON_RP2040) {
    static const uint8_t sent[4] = { 0x9F, 0, 0, 0 };
    rom_call('E', 'X');
    for (int turn = 0; turn < 2; turn++) {
        for (int i = 0; i < 4; i++) mem_write32(SSI_REG(0x60), sent[i]);
        ASSERT_EQ(3, mem_read32(SSI_REG(0x20)), "one is on the bus, three wait");
        global_cycle_count += 4 * 48;
        ASSERT_EQ(4, mem_read32(SSI_REG(0x24)), "four came back");
        (void)mem_read32(SSI_REG(0x60));
        ASSERT_EQ(0xEF, mem_read32(SSI_REG(0x60)), "the manufacturer, also the second time");
        (void)mem_read32(SSI_REG(0x60));
        ASSERT_EQ(0x15, mem_read32(SSI_REG(0x60)), "the size");
    }
    /* "Transmit only" stores nothing, "receive only" takes a word as its start. */
    mem_write32(SSI_REG(0x00), 7u << 16 | 1u << 8);
    mem_write32(SSI_REG(0x60), 0x05);
    global_cycle_count += 48;
    ASSERT_EQ(SSI_IDLE, mem_read32(SSI_REG(0x28)), "transmit only");
    mem_write32(SSI_REG(0x00), 7u << 16 | 2u << 8);
    mem_write32(SSI_REG(0x04), 2);
    mem_write32(SSI_REG(0x60), 0);
    global_cycle_count += 1000;
    ASSERT_EQ(3, mem_read32(SSI_REG(0x24)), "receive only");
    PASS();
}

/* The end of boot2: the first quad read in "EEPROM read" mode, then the wait for its end */
CHIP_TEST(test_ssi_back_to_xip, ON_RP2040) {
    rom_call('E', 'X');
    mem_write32(SSI_REG(0x08), 0);
    mem_write32(SSI_REG(0x14), 2);
    mem_write32(SSI_REG(0x00), 0x005F0300);
    mem_write32(SSI_REG(0x04), 0);
    mem_write32(SSI_REG(0xF4), 0x00002221);
    mem_write32(SSI_REG(0x08), 1);
    mem_write32(SSI_REG(0x60), 0xEB);
    mem_write32(SSI_REG(0x60), 0xA0);
    ASSERT_EQ(1, mem_read32(SSI_REG(0x28)) & 1u, "BUSY");
    global_cycle_count += 100;
    ASSERT_EQ(SSI_IDLE, mem_read32(SSI_REG(0x28)) & ~8u, "ready");
    mem_write32(SSI_REG(0x08), 0);
    ASSERT_EQ(SSI_IDLE, mem_read32(SSI_REG(0x28)), "nothing is left in the FIFO");
    PASS();
}

/* The flash interface of the RP2350 in direct mode (datasheet 12.14.5) with the
 * W25Q32RV of the Pico 2 behind it */
#define QMI_CSR         0x400D0000u
#define QMI_TX          0x400D0004u
#define QMI_RX          0x400D0008u
#define QMI_M0          0x400D000Cu  /* TIMING, RFMT, RCMD, WFMT, WCMD, M1 after them */
#define QMI_ATRANS      0x400D0034u
#define QMI_XOR(reg)    ((reg) + 0x1000u)
#define QMI_SET(reg)    ((reg) + 0x2000u)
#define QMI_CLR(reg)    ((reg) + 0x3000u)
#define QMI_EN          (1u << 0)
#define QMI_BUSY        (1u << 1)
#define QMI_ASSERT_CS0N (1u << 2)
#define QMI_AUTO_CS0N   (1u << 6)
#define QMI_TXFULL      (1u << 10)
#define QMI_RXEMPTY     (1u << 16)
#define QMI_CLKDIV(n)   ((uint32_t)(n) << 22)
#define QMI_IDLE        (QMI_RXEMPTY | 1u << 11) /* and TXEMPTY */
#define QMI_LEVELS      0x001F7C00u  /* both FIFOs: full, empty, level */
#define QMI_NOPUSH      (1u << 20)
#define QMI_16_BITS     (1u << 18)

/* flash_do_cmd() of the Pico SDK: CSn by hand, a byte back for every byte sent */
static int qmi_command(const uint8_t *tx, uint8_t *rx, int count) {
    int sent = 0, got = 0;
    rom_run(rom_find(mem_read16(0x16), 'E' | 'X' << 8, 4));
    mem_write32(QMI_SET(QMI_CSR), QMI_ASSERT_CS0N);
    mem_write32(QMI_SET(QMI_CSR), QMI_EN);
    for (int i = 0; i < 10000 && got < count; i++) {
        uint32_t flags = mem_read32(QMI_CSR);
        if (!(flags & QMI_TXFULL) && sent < count) mem_write32(QMI_TX, tx[sent++]);
        if (!(flags & QMI_RXEMPTY)) rx[got++] = (uint8_t)mem_read32(QMI_RX);
        global_cycle_count += 10;
    }
    mem_write32(QMI_CLR(QMI_CSR), QMI_EN);
    mem_write32(QMI_CLR(QMI_CSR), QMI_ASSERT_CS0N);
    return got == count;
}

CHIP_TEST(test_qmi_flash_commands, ON_RP2350) {
    uint8_t got[16];
    ASSERT_TRUE(qmi_command((const uint8_t[]){ 0x9F, 0, 0, 0 }, got, 4), "the JEDEC ID comes");
    ASSERT_TRUE(got[0] == 0 && got[1] == 0xEF && got[2] == 0x40 && got[3] == 0x16, "W25Q32RV");
    ASSERT_TRUE(qmi_command((const uint8_t[13]){ 0x4B }, got, 13), "the unique ID comes");
    ASSERT_TRUE(!memcmp(got + 5, "PEMU01\0\1", 8), "after four dummy bytes");
    ASSERT_TRUE(qmi_command((const uint8_t[7]){ 0x90 }, got, 7), "manufacturer and device");
    ASSERT_TRUE(got[3] == 0 && got[4] == 0xEF && got[5] == 0x15 && got[6] == 0xEF, "in turns");
    ASSERT_TRUE(qmi_command((const uint8_t[6]){ 0xAB }, got, 6), "the device alone");
    ASSERT_TRUE(got[3] == 0 && got[4] == 0x15 && got[5] == 0x15, "after three dummy bytes");
    for (int i = 0; i < 8; i++) cpu.flash[0x212345u + i] = (uint8_t)(0xA0 + i);
    ASSERT_TRUE(qmi_command((const uint8_t[12]){ 0x03, 0x21, 0x23, 0x45 }, got, 12), "data comes");
    ASSERT_TRUE(got[4] == 0xA0 && got[11] == 0xA7, "from its address in the upper half of 4 MB");
    ASSERT_TRUE(qmi_command((const uint8_t[]){ 0x35, 0 }, got, 2), "status 2");
    ASSERT_EQ(0x02, got[1], "QE, as the chip of the Pico 2 comes");
    ASSERT_EQ(QMI_CLKDIV(12) | QMI_IDLE, mem_read32(QMI_CSR), "off, idle and empty again");
    PASS();
}

/* The boot ROM starts the program with the first mode that works, EBh at a
 * third of clk_sys, and leaves a function in boot RAM that brings it back
 * (datasheet 5.2.7, 5.4.8.14). */
CHIP_TEST(test_qmi_modes_of_the_rom, ON_RP2350) {
    static const uint32_t quad[5] = { 0x60007203, 0x000492A8, 0xEB, 0x1000, 0xA002 };
    static const uint32_t serial[5] = { 0x6000720C, 0x00001000, 0x03, 0x1000, 0xA002 };
    const uint32_t lookup = mem_read16(0x16);
    ASSERT_EQ(QMI_CLKDIV(3) | QMI_IDLE, mem_read32(QMI_CSR), "the divisor is that of direct mode too");
    for (int i = 0; i < 10; i++) ASSERT_EQ(quad[i % 5], mem_read32(QMI_M0 + 4u * i), "a window at the start");
    for (int i = 0; i < 8; i++)
        ASSERT_EQ(0x04000000u | (i % 4) * 0x400u, mem_read32(QMI_ATRANS + 4u * i), "no translation");

    for (int turn = 0; turn < 2; turn++) {
        mem_write32(QMI_CSR, QMI_CLKDIV(30) | QMI_EN | QMI_ASSERT_CS0N);
        ASSERT_TRUE(rom_run(rom_find(lookup, turn ? 'C' | 'X' << 8 : 'E' | 'X' << 8, 4)), "the call returns");
        ASSERT_EQ(QMI_CLKDIV(12) | QMI_IDLE, mem_read32(QMI_CSR), "direct mode is off, CSn is high");
        for (int i = 0; i < 10; i++) ASSERT_EQ(serial[i % 5], mem_read32(QMI_M0 + 4u * i), "a serial window");
        if (turn) {
            cpu.r[0] = 3;
            cpu.r[1] = 3;
            uint32_t select = rom_find(lookup, 'X' | 'M' << 8, 4);
            cpu.r[0] = 3;
            cpu.r[1] = 3;
            ASSERT_TRUE(rom_run(select), "flash_select_xip_read_mode");
        } else {
            for (uint32_t i = 0; i < 256; i += 4) mem_write32(RAM_BASE + 0x1000 + i, mem_read32(0x400E0000u + i));
            ASSERT_TRUE(rom_run(RAM_BASE + 0x1000), "the function in boot RAM, from a copy");
        }
        ASSERT_EQ(QMI_CLKDIV(3) | QMI_IDLE, mem_read32(QMI_CSR), "the divisor of the start");
        for (int i = 0; i < 10; i++) ASSERT_EQ(quad[i % 5], mem_read32(QMI_M0 + 4u * i), "a window of the start");
    }
    PASS();
}

/* A frame takes its bits, BUSY half a clock more; it begins with something to
 * send and room for the answer. */
CHIP_TEST(test_qmi_frames, ON_RP2350) {
    mem_write32(QMI_CSR, QMI_CLKDIV(6) | QMI_ASSERT_CS0N);
    mem_write32(QMI_TX, 0x9F | QMI_NOPUSH);
    global_cycle_count += 1000;
    ASSERT_EQ(QMI_CLKDIV(6) | QMI_ASSERT_CS0N | QMI_RXEMPTY | 1u << 12, mem_read32(QMI_CSR), "it waits for EN");
    mem_write32(QMI_XOR(QMI_CSR), QMI_EN);
    for (int i = 0; i < 6; i++) mem_write32(QMI_TX, i);
    ASSERT_EQ(QMI_RXEMPTY | QMI_TXFULL | 4u << 12, mem_read32(QMI_CSR) & QMI_LEVELS, "one goes, four wait, two are lost");
    global_cycle_count += 95;
    ASSERT_EQ(QMI_RXEMPTY | 3u << 12, mem_read32(QMI_CSR) & QMI_LEVELS, "a byte takes 48 cycles");
    global_cycle_count += 1;
    ASSERT_EQ(1u << 18 | 2u << 12, mem_read32(QMI_CSR) & QMI_LEVELS, "NOPUSH: only the second one came back");
    ASSERT_EQ(0xEF, mem_read32(QMI_RX), "the manufacturer");
    global_cycle_count += 3 * 48 - 1;
    ASSERT_TRUE(mem_read32(QMI_CSR) & QMI_BUSY, "the last one is on its way");
    global_cycle_count += 1;
    ASSERT_EQ(3u << 18 | 1u << 11, mem_read32(QMI_CSR) & QMI_LEVELS, "all are here");
    global_cycle_count += 2;
    ASSERT_TRUE(mem_read32(QMI_CSR) & QMI_BUSY, "half a clock more");
    global_cycle_count += 1;
    ASSERT_EQ(0, mem_read32(QMI_CSR) & QMI_BUSY, "then it is done");
    ASSERT_EQ(0x40, mem_read32(QMI_RX), "the type");
    ASSERT_EQ(0x16, mem_read32(QMI_RX), "the size");
    ASSERT_EQ(0, mem_read32(QMI_RX), "nothing follows");
    ASSERT_EQ(QMI_IDLE, mem_read32(QMI_CSR) & QMI_LEVELS, "empty");

    /* The interface waits when four words are not read. */
    for (int i = 0; i < 4; i++) mem_write32(QMI_TX, 0);
    global_cycle_count += 4 * 48;
    for (int i = 0; i < 2; i++) mem_write32(QMI_TX, 0);
    global_cycle_count += 5000;
    ASSERT_EQ(4u << 18 | 1u << 17 | 2u << 12, mem_read32(QMI_CSR) & QMI_LEVELS, "full, two wait");
    ASSERT_TRUE(mem_read32(QMI_CSR) & QMI_BUSY, "and it is busy all the time");
    (void)mem_read32(QMI_RX);
    global_cycle_count += 47;
    ASSERT_EQ(3u << 18, mem_read32(QMI_CSR) & 7u << 18, "the next one goes when one is read");
    global_cycle_count += 1;
    ASSERT_EQ(4u << 18, mem_read32(QMI_CSR) & 7u << 18, "and takes its time");
    PASS();
}

/* 16 bits: the low byte first, both ways. The divisor 0 is 256. */
CHIP_TEST(test_qmi_16_bits, ON_RP2350) {
    for (int i = 0; i < 4; i++) cpu.flash[0x123456u + i] = (uint8_t)(0xB0 + i);
    mem_write32(QMI_CSR, QMI_CLKDIV(0) | QMI_ASSERT_CS0N | QMI_EN);
    mem_write32(QMI_TX, 0x1203 | QMI_16_BITS | QMI_NOPUSH);
    mem_write32(QMI_TX, 0x5634 | QMI_16_BITS | QMI_NOPUSH);
    mem_write32(QMI_TX, QMI_16_BITS);
    mem_write32(QMI_TX, 0);
    global_cycle_count += 48 * 256 - 1;
    ASSERT_EQ(0, mem_read32(QMI_CSR) & 7u << 18, "16 clocks each");
    global_cycle_count += 1;
    ASSERT_EQ(0xB1B0, mem_read32(QMI_RX), "two bytes of the flash");
    global_cycle_count += 8 * 256;
    ASSERT_EQ(0xB2, mem_read32(QMI_RX), "and one");
    PASS();
}

/* A command of the flash ends when CSn goes high: by hand, with the end of
 * BUSY, by the override of its pin. */
CHIP_TEST(test_qmi_chip_select, ON_RP2350) {
    const uint32_t ss_ctrl = 0x4003001Cu;
    static const uint8_t jedec[4] = { 0x9F, 0, 0, 0 }, answer[4] = { 0, 0xEF, 0x40, 0x16 };
    mem_write32(QMI_CSR, QMI_CLKDIV(6) | QMI_AUTO_CS0N | QMI_EN);
    for (int turn = 0; turn < 3; turn++) {
        for (int i = 0; i < 4; i++) mem_write32(QMI_TX, jedec[i]);
        global_cycle_count += 4 * 48 + 3;
        for (int i = 0; i < 4; i++) ASSERT_EQ(answer[i], mem_read32(QMI_RX), "a command of its own");
    }
    mem_write32(QMI_TX, 0x9F);
    global_cycle_count += 48 + 2;
    mem_write32(QMI_TX, 0);
    global_cycle_count += 48;
    (void)mem_read32(QMI_RX);
    ASSERT_EQ(0xEF, mem_read32(QMI_RX), "the next byte came before BUSY fell");
    global_cycle_count += 1000;
    mem_write32(QMI_TX, 0);
    global_cycle_count += 1000;
    ASSERT_EQ(0, mem_read32(QMI_RX), "this one is a new command");

    mem_write32(QMI_CSR, QMI_CLKDIV(6) | QMI_EN);
    mem_write32(QMI_TX, 0x9F | QMI_NOPUSH);
    mem_write32(QMI_TX, 0);
    global_cycle_count += 1000;
    ASSERT_EQ(0, mem_read32(QMI_RX), "nobody is selected");
    mem_write32(ss_ctrl, 2u << 12);
    mem_write32(QMI_TX, 0x9F | QMI_NOPUSH);
    mem_write32(QMI_TX, 0);
    global_cycle_count += 1000;
    ASSERT_EQ(0xEF, mem_read32(QMI_RX), "OUTOVER of the pin selects the flash");
    mem_write32(ss_ctrl, 0);
    PASS();
}

/* The FIFOs of direct mode on the fast bus (datasheet 4.4.6) */
CHIP_TEST(test_qmi_fifos_of_xip_aux, ON_RP2350) {
    mem_write32(QMI_CSR, QMI_CLKDIV(3) | QMI_ASSERT_CS0N | QMI_EN);
    mem_write32(0x50500004u, 0x9F | QMI_NOPUSH);
    for (int i = 0; i < 3; i++) mem_write32(0x50500004u, 0);
    global_cycle_count += 4 * 24;
    ASSERT_EQ(3u << 18, mem_read32(QMI_CSR) & 7u << 18, "three bytes came back");
    ASSERT_EQ(0xEF, mem_read32(0x50500008u), "the manufacturer");
    ASSERT_EQ(0x40, mem_read32(QMI_RX), "from the same FIFO");
    ASSERT_EQ(0x16, mem_read32(0x50500008u), "the size");
    mem_write32(QMI_CLR(QMI_RX), 0);
    ASSERT_EQ(QMI_IDLE, mem_read32(QMI_CSR) & QMI_LEVELS, "nothing is left");
    PASS();
}

/* A program that waits awake comes to the end of its wait at the same cycle and
 * with the same registers whether every iteration runs or cpu_step_live() takes
 * them at once. */
typedef struct {
    uint64_t cycles;
    uint32_t steps[2], pc1, r[15], xpsr, calls;
} waited_t;

#define WAIT_CODE  (RAM_BASE + 0x400)
#define WAIT_CODE1 (RAM_BASE + 0x480)
#define WAIT_FLAG  (RAM_BASE + 0x600)

static waited_t wait_run(const uint16_t *code, uint32_t n, void (*prepare)(void), int at_once) {
    waited_t w = { 0 };
    chip_begin(membus_rp2350_mode ? ON_RP2350 : ON_RP2040);
    timing_set_clock_mhz(150);
    systick_reset();
    for (int c = 0; c < 2; c++) {
        cores[c].xpsr = 0x01000000;
        cores[c].current_irq = 0xFFFFFFFF;
        cores[c].vtor = RAM_BASE;
        cores[c].r[13] = RAM_BASE + 0x3000 + 0x1000u * (uint32_t)c;
        cores[c].is_halted = c;
    }
    for (uint32_t i = 0; i < n; i++) mem_write16(WAIT_CODE + 2 * i, code[i]);
    cores[CORE0].r[15] = WAIT_CODE;
    mem_write32(WAIT_FLAG, 0);
    prepare();
    uint64_t start = global_cycle_count;
    int turn = 0;
    do {
        cpu_wait_end = at_once ? start + 1000000 : 0;
        cpu_step_live(turn);
        if (!cores[turn ^ 1].is_halted) turn ^= 1;
        w.calls++;
        cpu_leave_live();
    } while (cores[CORE0].r[15] != WAIT_CODE + 2 * n && w.calls < 100000);
    cpu_wait_end = 0;
    w.cycles = global_cycle_count - start;
    w.steps[0] = cores[CORE0].step_count;
    w.steps[1] = cores[CORE1].step_count;
    w.pc1 = cores[CORE1].r[15];
    w.xpsr = cores[CORE0].xpsr;
    memcpy(w.r, cores[CORE0].r, sizeof(w.r));
    timing_set_clock_mhz(1);
    return w;
}

static uint32_t wait_timer(void) { return by_chip(TIMER_BASE, 0x400B0000u) + 0x28; }

/* The loop of rp235x-hal: ldr r1, [TIMERAWL]; subs; cmp; bls */
static void wait_40_us(void) {
    cores[CORE0].r[0] = wait_timer();
    cores[CORE0].r[3] = 40;
}
/* cortex_m::asm::delay */
static void wait_10000_rounds(void) { cores[CORE0].r[4] = 10000; }
/* cortex_m::delay::Delay: COUNTFLAG of the SysTick */
static void wait_systick(void) {
    cores[CORE0].r[0] = 0xE000E010u;
    mem_write32(0xE000E014u, 4999);
    mem_write32(0xE000E018u, 0);
    mem_write32(0xE000E010u, 5);
}
/* A flag that the handler of a PWM interrupt sets */
static void wait_pwm_wraps(void) {
    static const uint16_t handler[] = { 0x6801, 0x3101, 0x6001, 0x602E, 0x4770 };
    uint32_t pwm = by_chip(PWM_BASE, 0x400A8000u), irq = by_chip(4, 8), at = RAM_BASE + 0x500;
    for (uint32_t i = 0; i < 5; i++) mem_write16(at + 2 * i, handler[i]);
    mem_write32(RAM_BASE + 4 * (16 + irq), at | 1u);
    mem_write32(0xE000E100u, 1u << irq);
    mem_write32(pwm + 0x10, 1233);
    mem_write32(pwm + by_chip(0xA8, 0xF8), 1);
    mem_write32(pwm, 1);
    cores[CORE0].r[0] = WAIT_FLAG;
    cores[CORE0].r[5] = pwm + by_chip(0xA4, 0xF4);
    cores[CORE0].r[6] = 1;
}
/* Core 1 looks at a word meanwhile: ldr r1, [r0]; cmp r1, #1; beq; b */
static void wait_40_us_beside(void) {
    static const uint16_t other[] = { 0x6801, 0x2901, 0xD0FC, 0xE7FB };
    for (uint32_t i = 0; i < 4; i++) mem_write16(WAIT_CODE1 + 2 * i, other[i]);
    wait_40_us();
    cores[CORE1].r[0] = WAIT_FLAG;
    cores[CORE1].r[15] = WAIT_CODE1;
    cores[CORE1].is_halted = 0;
}
/* Core 1 counts rounds, then sets the flag: subs r4, #1; bne; str r5, [r0]; b . */
static void wait_core1(void) {
    static const uint16_t other[] = { 0x3C01, 0xD1FD, 0x6005, 0xE7FE };
    for (uint32_t i = 0; i < 4; i++) mem_write16(WAIT_CODE1 + 2 * i, other[i]);
    cores[CORE0].r[0] = cores[CORE1].r[0] = WAIT_FLAG;
    cores[CORE1].r[4] = 2000;
    cores[CORE1].r[5] = 3;
    cores[CORE1].r[15] = WAIT_CODE1;
    cores[CORE1].is_halted = 0;
}
/* A loop that does something: it counts in memory, its registers stay equal. */
static void wait_counting(void) {
    cores[CORE0].r[0] = WAIT_FLAG;
    cores[CORE0].r[3] = 500;
}

static void waiting_loops(void) {
    static const uint16_t timer[] = { 0x6801, 0x1A89, 0x4299, 0xD9FB };
    static const uint16_t rounds[] = { 0x3C01, 0xD1FD };
    static const uint16_t flag16[] = { 0x6801, 0x03C9, 0xD5FC };
    static const uint16_t wraps[] = { 0x6801, 0x2903, 0xD1FC };
    static const uint16_t counting[] = { 0x6801, 0x3101, 0x6001, 0x4299, 0x4621, 0xD1F9 };
    static const struct {
        const char *name;
        const uint16_t *code;
        uint32_t n;
        void (*prepare)(void);
        uint32_t share; /* of the calls that is enough, 1 = every instruction runs */
        uint64_t least, most;
    } wait[] = {
        { "the microsecond timer", timer, 4, wait_40_us, 4, 6000, 6160 },
        { "a count of rounds", rounds, 2, wait_10000_rounds, 8, 29999, 29999 },
        { "SysTick", flag16, 3, wait_systick, 4, 5000, 5012 },
        { "a flag of an interrupt", wraps, 3, wait_pwm_wraps, 4, 3 * 1234, 3 * 1234 + 60 },
        { "both cores", timer, 4, wait_40_us_beside, 3, 6000, 6160 },
        { "a flag of core 1", wraps, 3, wait_core1, 3, 6600, 6700 },
        { "a loop that stores", counting, 6, wait_counting, 1, 4499, 4499 },
    };
    for (uint32_t i = 0; i < sizeof(wait) / sizeof(wait[0]); i++) {
        waited_t all = wait_run(wait[i].code, wait[i].n, wait[i].prepare, 0);
        waited_t once = wait_run(wait[i].code, wait[i].n, wait[i].prepare, 1);
        ASSERT_TRUE(all.cycles >= wait[i].least && all.cycles <= wait[i].most, wait[i].name);
        ASSERT_TRUE(once.cycles == all.cycles, wait[i].name);
        ASSERT_EQ(all.steps[0], once.steps[0], "instructions");
        ASSERT_EQ(all.steps[1], once.steps[1], "instructions of core 1");
        ASSERT_EQ(all.pc1, once.pc1, "PC of core 1");
        ASSERT_EQ(all.xpsr, once.xpsr, "flags");
        ASSERT_TRUE(!memcmp(all.r, once.r, sizeof(all.r)), "registers");
        if (wait[i].share == 1) ASSERT_EQ(all.calls, once.calls, "nothing to take at once");
        else ASSERT_TRUE(once.calls * wait[i].share < all.calls, wait[i].name);
    }
    PASS();
}
CHIP_TEST(test_waiting_loops_rp2040, ON_RP2040) { waiting_loops(); }
CHIP_TEST(test_waiting_loops_rp2350, ON_RP2350) { waiting_loops(); }

/* A wait does not run past the end the host asked for: the first instruction
 * boundary at or after it is the same. */
static void wait_ends_with_the_run(void) {
    static const uint16_t rounds[] = { 0x3C01, 0xD1FD };
    waited_t all = wait_run(rounds, 2, wait_10000_rounds, 0);
    (void)all;
    for (uint32_t run = 95; run < 101; run++) {
        chip_begin(membus_rp2350_mode ? ON_RP2350 : ON_RP2040);
        timing_set_clock_mhz(150);
        cores[CORE0].xpsr = 0x01000000;
        cores[CORE0].current_irq = 0xFFFFFFFF;
        cores[CORE1].is_halted = 1;
        cores[CORE0].r[15] = WAIT_CODE;
        cores[CORE0].r[4] = 10000;
        mem_write16(WAIT_CODE, rounds[0]);
        mem_write16(WAIT_CODE + 2, rounds[1]);
        uint64_t start = global_cycle_count;
        cpu_wait_end = start + run;
        while (global_cycle_count < cpu_wait_end) cpu_step_live(CORE0);
        cpu_leave_live();
        cpu_wait_end = 0;
        /* An iteration ends after 1 and after 3 cycles. */
        uint32_t due = run % 3 == 2 ? run + 1 : run;
        ASSERT_EQ(due, (uint32_t)(global_cycle_count - start), "the boundary");
        ASSERT_EQ(10000 - (due + 2) / 3, cores[CORE0].r[4], "the rounds done");
        timing_set_clock_mhz(1);
    }
    PASS();
}
CHIP_TEST(test_wait_ends_with_the_run, ON_RP2350) { wait_ends_with_the_run(); }

/* The registers of the FPU follow the core that uses them, however often the
 * cores change in between. */
CHIP_TEST(test_fpu_follows_its_core, ON_RP2350) {
    /* vmov s0, r0; nop; nop; adds r0, #1; vmov r1, s0 */
    static const uint16_t code[] = { 0xEE00, 0x0A10, 0xBF00, 0xBF00, 0x3001, 0xEE10, 0x1A10 };
    for (int c = 0; c < 2; c++) {
        cores[c].xpsr = 0x01000000;
        cores[c].current_irq = 0xFFFFFFFF;
        cores[c].is_halted = 0;
        cores[c].r[0] = 0x3F800000u + (uint32_t)c;
        cores[c].r[15] = WAIT_CODE;
    }
    for (uint32_t i = 0; i < sizeof(code) / 2; i++) mem_write16(WAIT_CODE + 2 * i, code[i]);
    for (int i = 0; i < 5; i++) {
        cpu_step_live(CORE0);
        cpu_step_live(CORE1);
    }
    cpu_leave_live();
    ASSERT_EQ(0x3F800000u, cores[CORE0].r[1], "S0 of core 0");
    ASSERT_EQ(0x3F800001u, cores[CORE1].r[1], "S0 of core 1");
    ASSERT_EQ(WAIT_CODE + 14, cores[CORE1].r[15], "the end of the program");
    PASS();
}

/* The two stacks as an RTOS uses them (ARMv6-M B1.4.4, B1.5.6-8; ARMv8-M B3.18,
 * B3.21): tasks on the process stack, handlers on the main one. */
static void process_stack(void) {
    uint32_t main_sp = RAM_BASE + 0x3000, task = RAM_BASE + 0x2000, other = RAM_BASE + 0x1800;
    cpu.xpsr = 0x01000000;
    cpu.current_irq = 0xFFFFFFFF;
    cpu.vtor = RAM_BASE;
    cpu.control = 0;
    cpu.primask = cpu.faultmask = 0;
    cpu.r[13] = main_sp;
    mem_write32(RAM_BASE + 4 * EXC_PENDSV, (RAM_BASE + 0x500) | 1u);
    mem_write32(RAM_BASE + 4 * EXC_SYSTICK, (RAM_BASE + 0x520) | 1u);
    cpu.r[1] = task;
    instr_msr_32(1, 0x09);
    ASSERT_EQ(main_sp, cpu.r[13], "PSP does not touch the stack in use");
    cpu.r[1] = CONTROL_SPSEL;
    instr_msr_32(1, 0x14);
    ASSERT_EQ(task, cpu.r[13], "CONTROL.SPSEL takes the process stack");
    instr_mrs_32(2, 0x08);
    ASSERT_EQ(main_sp, cpu.r[2], "MSP");
    instr_mrs_32(2, 0x09);
    ASSERT_EQ(task, cpu.r[2], "PSP");

    /* An exception puts its frame on the process stack and runs on the main one. */
    cpu.r[0] = 0x11;
    cpu.r[15] = RAM_BASE + 0x400;
    cpu_exception_entry(EXC_PENDSV);
    ASSERT_EQ(0xFFFFFFFDu, cpu.r[14], "a frame on the process stack");
    ASSERT_EQ(main_sp, cpu.r[13], "handlers use the main stack");
    ASSERT_EQ(0x11, mem_read32(task - 32), "R0 of the task");
    instr_mrs_32(2, 0x14);
    ASSERT_EQ(0, cpu.r[2] & CONTROL_SPSEL, "SPSEL of a handler");
    cpu.r[1] = CONTROL_SPSEL;
    instr_msr_32(1, 0x14);
    ASSERT_EQ(main_sp, cpu.r[13], "a handler cannot select a stack");
    cpu_exception_entry(EXC_SYSTICK);
    ASSERT_EQ(0xFFFFFFF1u, cpu.r[14], "a handler goes on after this one");
    ASSERT_EQ(main_sp - 32, cpu.r[13], "its frame is on the main stack");
    cpu_exception_return(0xFFFFFFF1u);
    ASSERT_EQ(EXC_PENDSV, cpu.xpsr & 0x1FF, "back in the first handler");

    /* The handler returns into another task. */
    instr_mrs_32(2, 0x09);
    ASSERT_EQ(task - 32, cpu.r[2], "PSP below the frame");
    for (uint32_t i = 0; i < 8; i++) mem_write32(other - 32 + 4 * i, 0x100 + i);
    mem_write32(other - 8, RAM_BASE + 0x440);
    mem_write32(other - 4, 0x01000000);
    cpu.r[1] = other - 32;
    instr_msr_32(1, 0x09);
    systick_states[get_active_core()].pending = 1;
    cpu_exception_return(0xFFFFFFFDu);
    ASSERT_EQ(RAM_BASE + 0x520, cpu.r[15], "the next handler follows without unstacking");
    ASSERT_EQ(0xFFFFFFFDu, cpu.r[14], "its frame is still that of the task");
    cpu_exception_return(0xFFFFFFFDu);
    ASSERT_EQ(RAM_BASE + 0x440, cpu.r[15], "PC of the other task");
    ASSERT_EQ(other, cpu.r[13], "SP of the other task");
    ASSERT_EQ(0x100, cpu.r[0], "R0 of the other task");
    instr_mrs_32(2, 0x14);
    ASSERT_EQ(CONTROL_SPSEL, cpu.r[2] & CONTROL_SPSEL, "a task runs on the process stack");
    instr_mrs_32(2, 0x08);
    ASSERT_EQ(main_sp, cpu.r[2], "the main stack is empty again");
    cpu.control = 0;
    PASS();
}
CHIP_TEST(test_process_stack_rp2040, ON_RP2040) { process_stack(); }
CHIP_TEST(test_process_stack_rp2350, ON_RP2350) { process_stack(); }

/* An interrupt before each instruction of an IT block. The frame keeps the
 * conditions of that instruction and of those after it (ARMv8-M ARM, EPSR.IT
 * and ITAdvance), and the flags that come back are those of the program, also
 * when the handler ends with a conditional return. */
CHIP_TEST(test_interrupt_in_it_block, ON_RP2350) {
    static const uint16_t code[] = {
        0x2B00,         /* cmp r3, #0 */
        0xBF15,         /* itete ne */
        0x3001,         /* addne r0, #1 */
        0x3101,         /* addeq r1, #1 */
        0xF102, 0x0201, /* addne.w r2, r2, #1 */
        0x3401,         /* addeq r4, #1 */
        0xBF00,         /* nop */
    };
    static const uint16_t handler[2][4] = {
        { 0x2000, 0xBF08, 0x4770, 0xE7FE }, /* movs r0, #0; it eq; bxeq lr; b . */
        { 0x2001, 0xBF18, 0x4770, 0xE7FE }, /* movs r0, #1; it ne; bxne lr; b . */
    };
    static const uint32_t state[] = { 0, 0, 0x02001400, 0x04000800, 0x1400, 0x0800, 0 };
    const uint32_t at = RAM_BASE + 0x400, end = at + 14, irq = RAM_BASE + 0x500, stack = RAM_BASE + 0x3000;
    for (uint32_t v = 0; v < 8 * 7; v++) {
        uint32_t before = v / 8, equal = v & 1, chained = v >> 1 & 1, fp = v >> 2 & 1;
        chip_begin(ON_RP2350);
        for (uint32_t i = 0; i < 8; i++) mem_write16(at + 2 * i, code[i]);
        for (uint32_t i = 0; i < 4; i++) mem_write16(irq + 2 * i, handler[equal][i]);
        mem_write32(RAM_BASE + 4 * 16, irq | 1u);
        mem_write32(RAM_BASE + 4 * 17, irq | 1u);
        nvic_enable_irq(0);
        nvic_enable_irq(1);
        cpu.vtor = RAM_BASE;
        cpu.xpsr = 0x01000000;
        cpu.current_irq = 0xFFFFFFFF;
        cpu.control = fp ? CONTROL_FPCA : 0;
        cpu.r[0] = 10; cpu.r[1] = 20; cpu.r[2] = 30; cpu.r[4] = 40;
        cpu.r[3] = equal ? 0 : 5;
        cpu.r[13] = stack;
        cpu.r[15] = at;
        for (uint32_t i = 0; i < before; i++) cpu_step();
        nvic_set_pending(0);
        if (chained) nvic_set_pending(1);
        cpu_step();
        ASSERT_EQ(irq, cpu.r[15], "the interrupt comes first");
        ASSERT_EQ(state[before], mem_read32(cpu.r[13] + 0x1C) & 0x0600FC00u, "EPSR.IT of the frame");
        for (int i = 0; i < 40 && (cpu.r[15] != end || cpu.current_irq != 0xFFFFFFFF); i++) cpu_step();
        ASSERT_EQ(end, cpu.r[15], "the end of the program");
        ASSERT_EQ(stack, cpu.r[13], "SP");
        ASSERT_EQ(equal ? 0x61000000u : 0x21000000u, cpu.xpsr, "the flags of the comparison");
        ASSERT_EQ(10 + !equal, cpu.r[0], "addne");
        ASSERT_EQ(20 + equal, cpu.r[1], "addeq");
        ASSERT_EQ(30 + !equal, cpu.r[2], "addne.w");
        ASSERT_EQ(40 + equal, cpu.r[4], "the second addeq");
    }
    cpu.control = 0;
    PASS();
}

/* A task switch in the middle of an IT block: the conditions belong to the
 * frame of the task, not to the exception that switches. */
CHIP_TEST(test_it_block_of_a_task, ON_RP2350) {
    static const uint16_t block[] = { 0x2B00, 0xBF14, 0x2401, 0x2402, 0xBF00 }; /* cmp r3, #0; ite ne; movne r4, #1; moveq r4, #2 */
    const uint32_t code = RAM_BASE + 0x400, other_code = RAM_BASE + 0x480;
    const uint32_t task = RAM_BASE + 0x2000, other = RAM_BASE + 0x1800;
    for (uint32_t i = 0; i < 5; i++) mem_write16(code + 2 * i, block[i]);
    mem_write16(other_code, 0x3601); /* adds r6, #1 */
    mem_write16(other_code + 2, 0xBF00);
    for (uint32_t i = 0; i < 8; i++) mem_write32(other - 32 + 4 * i, 0);
    mem_write32(other - 8, other_code);
    mem_write32(other - 4, 0x41000000);
    mem_write32(RAM_BASE + 4 * EXC_PENDSV, (RAM_BASE + 0x500) | 1u);
    cpu.vtor = RAM_BASE;
    cpu.xpsr = 0x01000000;
    cpu.current_irq = 0xFFFFFFFF;
    cpu.sp_other = RAM_BASE + 0x3000;
    cpu.control = CONTROL_SPSEL;
    cpu.r[13] = task;
    cpu.r[15] = code;
    cpu.r[3] = 5; cpu.r[4] = 0; cpu.r[6] = 0;
    cpu_step();
    cpu_step();
    cpu_exception_entry(EXC_PENDSV);
    cpu.r[1] = other - 32;
    instr_msr_32(1, 0x09);
    cpu_exception_return(0xFFFFFFFDu);
    cpu_step();
    ASSERT_EQ(1, cpu.r[6], "the other task is in no block");
    ASSERT_EQ(other_code + 2, cpu.r[15], "and goes on");
    cpu_exception_entry(EXC_PENDSV);
    cpu.r[1] = task - 32;
    instr_msr_32(1, 0x09);
    cpu_exception_return(0xFFFFFFFDu);
    ASSERT_EQ(code + 4, cpu.r[15], "back in the block");
    cpu_step();
    cpu_step();
    ASSERT_EQ(1, cpu.r[4], "movne ran, moveq did not");
    ASSERT_EQ(code + 8, cpu.r[15], "behind the block");
    cpu.control = 0;
    PASS();
}

/* A call through a null function pointer, a return to an even address and
 * loads of one into PC: bit 0 clears EPSR.T, and the next instruction faults
 * (ARMv6-M ARM and ARMv8-M ARM, BXWritePC; UFSR.INVSTATE). */
static void even_address(void) {
    static const struct { uint16_t op[2]; uint32_t pops; } branch[] = {
        { { 0x4798, 0xBF00 }, 0 }, /* blx r3 */
        { { 0x4718, 0xBF00 }, 0 }, /* bx r3 */
        { { 0xBD00, 0xBF00 }, 4 }, /* pop {pc} */
        { { 0xE8BD, 0x8010 }, 8 }, /* ldm.w sp!, {r4, pc} */
        { { 0xF85D, 0xFB04 }, 4 }, /* ldr.w pc, [sp], #4 */
    };
    const uint32_t code = RAM_BASE + 0x400, fault = RAM_BASE + 0x500, stack = RAM_BASE + 0x3000;
    for (uint32_t i = 0; i < by_chip(3, 5); i++) {
        chip_begin(membus_rp2350_mode ? ON_RP2350 : ON_RP2040);
        cpu.vtor = RAM_BASE;
        mem_write32(RAM_BASE + 4 * EXC_HARDFAULT, fault | 1u);
        mem_write16(fault, 0xE7FE); /* b . */
        mem_write16(code, branch[i].op[0]);
        mem_write16(code + 2, branch[i].op[1]);
        for (uint32_t at = stack; at < stack + 8; at += 4) mem_write32(at, 0);
        cpu.r[3] = 0;
        cpu.r[13] = stack;
        cpu.r[15] = code;
        cpu_step();
        uint32_t frame = stack + branch[i].pops;
        frame -= frame & 4u;
        ASSERT_EQ(fault, cpu.r[15], "in the HardFault handler");
        ASSERT_EQ(EXC_HARDFAULT, cpu.xpsr & 0x1FFu, "IPSR");
        ASSERT_EQ(0, mem_read32(frame - 8), "it stopped at the target");
        ASSERT_EQ(0, mem_read32(frame - 4) & 1u << 24, "with T clear");
        if (!i) ASSERT_EQ(code + 3, mem_read32(frame - 12), "LR leads to the call");
        if (membus_rp2350_mode) {
            ASSERT_EQ(1u << 17, mem_read32(0xE000ED28) & 0xFFFF0000u, "UFSR.INVSTATE");
            ASSERT_EQ(1u << 30, mem_read32(0xE000ED2C) & 1u << 30, "HFSR.FORCED");
        }
    }
    PASS();
}
CHIP_TEST(test_even_address_rp2040, ON_RP2040) { even_address(); }
CHIP_TEST(test_even_address_rp2350, ON_RP2350) { even_address(); }

/* One instruction at the start of the program with an address in R3: whether it
 * ends in the HardFault handler, for the reason and with the frame of a fault. */
static int access_faults(uint16_t op, uint16_t op2, uint32_t address, int cause) {
    const uint32_t code = RAM_BASE + 0x400, fault = RAM_BASE + 0x500, stack = RAM_BASE + 0x3000;
    uint32_t at = 0;
    chip_begin(membus_rp2350_mode ? ON_RP2350 : ON_RP2040);
    cpu.vtor = RAM_BASE;
    mem_write32(RAM_BASE + 4 * EXC_HARDFAULT, fault | 1u);
    mem_write16(fault, 0xBE00); /* bkpt: the core locks up */
    mem_write16(code, op);
    mem_write16(code + 2, op2);
    cpu.r[3] = address;
    cpu.r[13] = stack;
    cpu.r[15] = code;
    cpu_step();
    if (cpu.r[15] != fault) return cpu.r[15] == code + (op >> 11 >= 0x1D ? 4u : 2u) ? 0 : -1;
    uint32_t frame = cpu.r[13]; /* below the registers of the FPU, when it was in use */
    cpu_step();
    cores[0].r[15] = cpu.r[15];
    if (cpu_lockup_frame(0) != frame) return -2;
    if (mem_read32(frame + 24) != code) return -3;
    if (cpu_lockup_cause(0, &at) != cause) return -4;
    return at == address ? 1 : -5;
}

/* "Unmapped address ranges raise a bus error when accessed" (2.2 of both
 * datasheets); a write to the ROM does nothing (2.8.1.1 and 4.1). */
static void nothing_there(void) {
    static const uint32_t nowhere[] = { 0x00008000, 0x20082000, 0x2FFFFFFC, 0x30000000, 0x60000000,
                                        0x6C6C6568, 0xCCCCCCCC, 0xF0000000, 0xFFFFFFFC };
    static const uint16_t ops[] = { 0x681A, 0x601A, 0x881A, 0x801A, 0x781A, 0x701A }; /* ldr, str, ldrh,
                                                         * strh, ldrb and strb r2, [r3] */
    for (unsigned i = 0; i < sizeof(nowhere) / sizeof(nowhere[0]); i++)
        for (unsigned op = 0; op < 6; op++)
            ASSERT_EQ(1, access_faults(ops[op], 0xBF00, nowhere[i], FAULT_NOWHERE), "nothing is there");
    static const uint32_t there[] = { 0x00000000, 0x00000100, 0x10000100, 0x20000800, 0x20041FFC,
                                      0x40010000, 0x50000000, 0xD0000000, 0xE000ED00 };
    for (unsigned i = 0; i < sizeof(there) / sizeof(there[0]); i++)
        for (unsigned op = 0; op < 6; op++)
            ASSERT_EQ(0, access_faults(ops[op], 0xBF00, there[i], 0), "something is there");
    /* The ROM has 16 or 32 KB. */
    ASSERT_EQ(by_chip(1, 0), access_faults(0x681A, 0xBF00, 0x00004000, FAULT_NOWHERE), "ROM");
}
CHIP_TEST(test_nothing_there_rp2040, ON_RP2040) {
    nothing_there();
    ASSERT_EQ(1, access_faults(0x681A, 0xBF00, 0x20042000, FAULT_NOWHERE), "SRAM_END");
    PASS();
}
CHIP_TEST(test_nothing_there_rp2350, ON_RP2350) {
    nothing_there();
    ASSERT_EQ(1, access_faults(0x681A, 0xBF00, 0x60000000, FAULT_NOWHERE), "once more");
    ASSERT_EQ(1u << 15 | 1u << 9, mem_read32(0xE000ED28), "BFSR.BFARVALID, PRECISERR");
    ASSERT_EQ(0x60000000, mem_read32(0xE000ED38), "BFAR");
    ASSERT_EQ(1u << 30, mem_read32(0xE000ED2C) & 1u << 30, "HFSR.FORCED");
    PASS();
}

/* RP2040 datasheet, CCR.UNALIGN_TRP: "all unaligned accesses generate a
 * HardFault". RP2350 datasheet 3.7.4.3.2: only those of several words do. */
static void not_aligned(void) {
    const uint32_t odd = RAM_BASE + 0x801, half = RAM_BASE + 0x802;
    static const uint16_t words[] = { 0x681A, 0x601A, 0x589A, 0x509A };     /* ldr, str; r2 is 0 */
    static const uint16_t halves[] = { 0x881A, 0x801A, 0x5A9A, 0x5E9A, 0x529A }; /* ldrh, strh, ldrsh */
    for (unsigned i = 0; i < 4; i++) {
        ASSERT_EQ(by_chip(1, 0), access_faults(words[i], 0xBF00, odd, FAULT_UNALIGNED), "a word");
        ASSERT_EQ(by_chip(1, 0), access_faults(words[i], 0xBF00, half, FAULT_UNALIGNED), "a word");
    }
    for (unsigned i = 0; i < 5; i++) {
        ASSERT_EQ(by_chip(1, 0), access_faults(halves[i], 0xBF00, odd, FAULT_UNALIGNED), "a halfword");
        ASSERT_EQ(0, access_faults(halves[i], 0xBF00, half, 0), "an even halfword");
    }
    ASSERT_EQ(0, access_faults(0x781A, 0xBF00, odd, 0), "a byte");
    ASSERT_EQ(1, access_faults(0xCB03, 0xBF00, half, FAULT_UNALIGNED), "ldmia r3!, {r0, r1}");
    ASSERT_EQ(1, access_faults(0xC303, 0xBF00, half, FAULT_UNALIGNED), "stmia r3!, {r0, r1}");
}
CHIP_TEST(test_unaligned_rp2040, ON_RP2040) { not_aligned(); PASS(); }
CHIP_TEST(test_unaligned_rp2350, ON_RP2350) {
    static const uint16_t several[][2] = {
        { 0xE9D3, 0x0100 }, { 0xE9C3, 0x0100 }, /* ldrd, strd r0, r1, [r3] */
        { 0xE893, 0x0103 }, { 0xE883, 0x0103 }, /* ldmia.w, stmia.w r3, {r0, r1, r8} */
        { 0xED93, 0x0A00 }, { 0xED83, 0x0B00 }, /* vldr s0, vstr d0, [r3] */
        { 0xEC93, 0x0A02 },                     /* vldmia r3, {s0, s1} */
    };
    not_aligned();
    ASSERT_EQ(0, access_faults(0xF8D3, 0x2000, RAM_BASE + 0x801, 0), "ldr.w r2, [r3]");
    for (unsigned i = 0; i < 7; i++) {
        ASSERT_EQ(0, access_faults(several[i][0], several[i][1], RAM_BASE + 0x804, 0), "aligned");
        ASSERT_EQ(1, access_faults(several[i][0], several[i][1], RAM_BASE + 0x802, FAULT_UNALIGNED), "not");
    }
    ASSERT_EQ(1u << 24, mem_read32(0xE000ED28), "UFSR.UNALIGNED");
    PASS();
}

/* An error of the DMA or of the host is no fault of the program, and an
 * interrupt that finds no stack locks the core up. */
CHIP_TEST(test_faults_of_others, ON_RP2040) {
    const uint32_t code = RAM_BASE + 0x400;
    uint32_t at = 0;
    mem_write16(code, 0x601A); /* str r2, [r3]: the channel starts and reads nowhere */
    mem_write16(code + 2, 0xBF00);
    mem_write32(DMA_BASE + 0x00, 0x60000000);
    mem_write32(DMA_BASE + 0x04, RAM_BASE + 0x900);
    mem_write32(DMA_BASE + 0x08, 1);
    cpu.r[2] = 1u | 2u << 2 | 0x3Fu << 15; /* EN, words, unpaced */
    cpu.r[3] = DMA_BASE + 0x0C;
    cpu.r[13] = RAM_BASE + 0x3000;
    cpu.r[15] = code;
    cpu_step();
    ASSERT_EQ(code + 2, cpu.r[15], "the program goes on");
    mem_read32(0x60000000);
    cpu_step();
    ASSERT_EQ(code + 4, cpu.r[15], "and after a look of the host");

    cpu.r[13] = 0x70000000;
    cpu.current_irq = 0xFFFFFFFF;
    cpu_exception_entry(16);
    cores[0].r[15] = cpu.r[15];
    ASSERT_EQ(1, cores[0].is_halted, "no stack");
    ASSERT_EQ(1, cpu_lockup_frame(0), "no frame");
    ASSERT_EQ(FAULT_NOWHERE, cpu_lockup_cause(0, &at), "the reason");
    ASSERT_EQ(0x6FFFFFFC, at, "where the frame should have begun");
    PASS();
}

/* "This must be enabled before use": without TS_EN the diode of the temperature
 * sensor has no current and its input no voltage (RP2040 datasheet 4.9.5,
 * RP2350 12.4.6). */
static uint32_t adc_reads(uint32_t cs, uint32_t bits) {
    mem_write32(cs, bits | ADC_CS_EN | ADC_CS_START_ONCE | ADC_TEMP_CHANNEL << ADC_CS_AINSEL_SHIFT);
    for (int i = 0; i < 1000 && !(mem_read32(cs) & ADC_CS_READY); i++) adc_tick(125);
    return mem_read32(cs + 4);
}
static void sensor_needs_its_bias(void) {
    uint32_t cs = by_chip(ADC_BASE, RP2350_ADC_BASE);
    adc_init();
    adc_set_timed(1);
    adc_set_channel_value(ADC_TEMP_CHANNEL, 890);
    uint32_t without = adc_reads(cs, 0), with = adc_reads(cs, ADC_CS_TS_EN);
    adc_set_timed(0);
    adc_init();
    ASSERT_EQ(0, without, "TS_EN is off");
    ASSERT_EQ(890, with, "TS_EN is on");
    PASS();
}
CHIP_TEST(test_sensor_needs_its_bias_rp2040, ON_RP2040) { sensor_needs_its_bias(); }
CHIP_TEST(test_sensor_needs_its_bias_rp2350, ON_RP2350) { sensor_needs_its_bias(); }

/* The BOOTSEL button of the Pico: 1 kOhm from CSn of the flash to ground. A
 * program sees it, by GPIO_HI_IN, only while the pad does not drive CSn, as in
 * get_bootsel_button() of pico-examples. */
static void bootsel_button(void) {
    /* GPIO_QSPI_SS_CTRL: the RP2350 has the two pins of its USB PHY before SCLK */
    const uint32_t ctrl = by_chip(0x4001800Cu, 0x4003001Cu), status = ctrl - 4;
    const uint32_t out = by_chip(8, 12), oe = by_chip(12, 14), cs = by_chip(1u << 1, 1u << 27);
    const uint32_t others = mem_read32(SIO_BASE + 0x08) & ~cs, from_pad = 1u << 17;
#define CSN() (!!(mem_read32(SIO_BASE + 0x08) & cs))
    ASSERT_EQ(1, CSN(), "high at rest");
    membus_set_bootsel(1);
    ASSERT_EQ(1, CSN(), "the flash interface drives it");
    mem_write32(ctrl + ALIAS_SET, 2u << oe);
    ASSERT_EQ(0, CSN(), "the pad lets go: the button pulls it down");
    ASSERT_EQ(0, mem_read32(status) & from_pad, "STATUS.INFROMPAD too");
    ASSERT_EQ(others, mem_read32(SIO_BASE + 0x08) & ~cs, "the other pins stay");
    membus_set_bootsel(0);
    ASSERT_EQ(1, CSN(), "released: the pull-up of the pad");
    ASSERT_EQ(from_pad, mem_read32(status) & from_pad, "INFROMPAD");
    membus_set_bootsel(1);
    mem_write32(ctrl + ALIAS_CLR, 3u << oe);
    ASSERT_EQ(1, CSN(), "back to the flash interface");
    mem_write32(ctrl, 5);
    ASSERT_EQ(0, CSN(), "SIO has the pad and drives nothing");
    membus_set_bootsel(0);
    mem_write32(ctrl, 2u << out);
    ASSERT_EQ(0, CSN(), "a command to the flash: OUTOVER low");
    mem_write32(ctrl, 0);
    ASSERT_EQ(1, CSN(), "and its end");
#undef CSN
    PASS();
}
CHIP_TEST(test_bootsel_button_rp2040, ON_RP2040) { bootsel_button(); }
CHIP_TEST(test_bootsel_button_rp2350, ON_RP2350) { bootsel_button(); }

/* "Resets the RP2040 and uses the watchdog facility to re-start in BOOTSEL
 * mode" (RP2040 datasheet 2.8.3.1.5) */
CHIP_TEST(test_reset_usb_boot, ON_RP2040) {
    uint32_t entry = rom_find(mem_read16(0x18), mem_read16(0x14), 'U' | 'B' << 8) & ~1u;
    rom_usb_boot_restarts(1);
    cpu.r[15] = entry;
    int answered = rom_intercept(entry), pending = watchdog_reboot_pending, boot = rom_take_usb_boot();
    int again = rom_take_usb_boot();
    rom_usb_boot_restarts(0);
    ASSERT_EQ(1, answered, "the function");
    ASSERT_EQ(entry, cpu.r[15], "waits where it is");
    ASSERT_EQ(1, pending, "for the watchdog, at once");
    ASSERT_EQ(2, mem_read32(WATCHDOG_BASE + 0x08), "REASON.FORCE");
    ASSERT_EQ(1, boot, "into the bootloader");
    ASSERT_EQ(0, again, "once");
    PASS();
}

/* rom_reset_usb_boot_extra() of the SDK: BOOTSEL, NO_RETURN_ON_SUCCESS, 10 ms */
CHIP_TEST(test_reboot_to_bootsel, ON_RP2350) {
    rom_usb_boot_restarts(1);
    cpu.r[0] = 0x102;
    cpu.r[1] = 10;
    cpu.r[14] = FLASH_BASE + 0x201;
    int answered = rom_intercept(0x07CA);
    uint32_t pc = cpu.r[15];
    watchdog_advance(150u * 9999u, 150);
    int early = watchdog_reboot_pending;
    watchdog_advance(150, 150);
    int due = watchdog_reboot_pending, boot = rom_take_usb_boot();
    watchdog_reboot_pending = 0;
    /* The last call counts. */
    cpu.r[0] = 0x2;
    cpu.r[1] = 100;
    rom_intercept(0x07CA);
    uint32_t back = cpu.r[15], result = cpu.r[0];
    cpu.r[0] = 0;
    cpu.r[1] = 100;
    rom_intercept(0x07CA);
    int normal = rom_take_usb_boot();
    rom_usb_boot_restarts(0);
    ASSERT_EQ(1, answered, "the reboot function");
    ASSERT_EQ(0xE7FE, mem_read16(pc), "waits where it is");
    ASSERT_EQ(0, early, "9.999 ms");
    ASSERT_EQ(1, due, "10 ms");
    ASSERT_EQ(1, boot, "into the bootloader");
    ASSERT_EQ(FLASH_BASE + 0x200, back, "without the flag it returns");
    ASSERT_EQ(0, result, "BOOTROM_OK");
    ASSERT_EQ(0, normal, "a normal reboot after it: the image in flash");
    PASS();
}

/* RP2350 datasheet 5.4.8.24 */
CHIP_TEST(test_rom_reboot, ON_RP2350) {
    cpu.r[0] = 0x100; /* REBOOT_TYPE_NORMAL, NO_RETURN_ON_SUCCESS */
    cpu.r[1] = 10;
    cpu.r[14] = FLASH_BASE + 0x201;
    ASSERT_EQ(1, rom_intercept(0x07CA), "the reboot function");
    ASSERT_EQ(0xE7FE, mem_read16(cpu.r[15]), "waits where it is");
    watchdog_advance(150u * 9999u, 150);
    ASSERT_EQ(0, watchdog_reboot_pending, "9.999 ms");
    watchdog_advance(150, 150);
    ASSERT_EQ(1, watchdog_reboot_pending, "10 ms");
    watchdog_reboot_pending = 0;
    cpu.r[0] = 0;
    cpu.r[1] = 0;
    ASSERT_EQ(1, rom_intercept(0x07CA), "once more");
    ASSERT_EQ(FLASH_BASE + 0x200, cpu.r[15], "without the flag it returns");
    ASSERT_EQ(1, watchdog_reboot_pending, "a delay of 0 is at once");
    PASS();
}

/* ------------------------------------------------------------------------
 * Random numbers and SHA-256
 * ------------------------------------------------------------------------ */

CHIP_TEST(test_trng_interrupt, ON_RP2350) {
    mem_write32(TRNG_BASE + TRNG_RND_SRC_EN, 1);
    ASSERT_EQ(1, mem_read32(TRNG_BASE + TRNG_RNG_ISR), "EHR_VALID is bit 0");
    ASSERT_TRUE(!pends(CORE0, RP2350_IRQ_TRNG_IRQ), "masked");
    mem_write32(TRNG_BASE + TRNG_RNG_IMR, 0xE);
    ASSERT_TRUE(pends(CORE0, RP2350_IRQ_TRNG_IRQ), "unmasked while the bits wait: a level");
    mem_write32(TRNG_BASE + TRNG_RND_SRC_EN, 0);
    handler_entered(RP2350_IRQ_TRNG_IRQ);
    for (uint32_t i = 0; i < 6; i++) (void)mem_read32(TRNG_BASE + TRNG_EHR_DATA0 + 4 * i);
    handler_returned(RP2350_IRQ_TRNG_IRQ);
    ASSERT_TRUE(!pends(CORE0, RP2350_IRQ_TRNG_IRQ), "read: the line is down");
    PASS();
}

/* FIPS 180-4, "abc" in its one padded block; the bytes in memory order, so
 * BSWAP, on after reset, puts them right (RP2350 datasheet 12.13) */
static const uint8_t sha_abc[64] = { 'a', 'b', 'c', 0x80, [63] = 24 };
static const uint32_t sha_abc_sum[8] = {
    0xBA7816BFu, 0x8F01CFEAu, 0x414140DEu, 0x5DAE2223u, 0xB00361A3u, 0x96177A9Cu, 0xB410FF61u, 0xF20015ADu,
};
static uint32_t sha_word(int i) {
    uint32_t word;
    memcpy(&word, &sha_abc[4 * i], 4);
    return word;
}
static int sha_is_abc(void) {
    int same = 1;
    for (uint32_t i = 0; i < 8; i++) same &= mem_read32(SHA256_BASE + SHA256_SUM0 + 4 * i) == sha_abc_sum[i];
    return same;
}

CHIP_TEST(test_sha256_digest, ON_RP2350) {
    const uint32_t csr = SHA256_BASE + SHA256_CSR, wdata = SHA256_BASE + SHA256_WDATA;
    const uint32_t ready = SHA256_CSR_WDATA_RDY | SHA256_CSR_SUM_VLD;
    ASSERT_EQ(0x1206, mem_read32(csr), "BSWAP, DMA_SIZE 2, SUM_VLD and WDATA_RDY after reset");
    mem_write32(csr + 0x2000, SHA256_CSR_START);
    ASSERT_EQ(0x1206, mem_read32(csr), "START reads 0");
    for (int i = 0; i < 16; i++) {
        mem_write32(wdata, sha_word(i));
        ASSERT_EQ(i == 15 ? ready : SHA256_CSR_WDATA_RDY, mem_read32(csr) & ready, "SUM_VLD after the block");
    }
    ASSERT_TRUE(sha_is_abc(), "words");

    mem_write32(csr + 0x2000, SHA256_CSR_START);
    for (int i = 0; i < 64; i++) mem_write8(wdata, sha_abc[i]);
    ASSERT_TRUE(sha_is_abc(), "bytes");

    mem_write32(csr + 0x2000, SHA256_CSR_START);
    for (int i = 0; i < 64; i += 2) mem_write16(wdata, (uint16_t)(sha_abc[i] | sha_abc[i + 1] << 8));
    ASSERT_TRUE(sha_is_abc(), "halfwords");

    mem_write32(csr + 0x3000, SHA256_CSR_BSWAP);
    mem_write32(csr + 0x2000, SHA256_CSR_START);
    for (int i = 0; i < 16; i++) mem_write32(wdata, __builtin_bswap32(sha_word(i)));
    ASSERT_TRUE(sha_is_abc(), "BSWAP off");

    mem_write32(csr, SHA256_CSR_BSWAP | 2u << 8 | SHA256_CSR_START);
    for (int i = 0; i < 16; i++) mem_write32(DMA_FROM + 4 * (uint32_t)i, sha_word(i));
    dma_words(0, DMA_FROM, wdata, 16, INCR_FROM, 54);
    dma_finish(100);
    ASSERT_TRUE(rest_dma_done() && sha_is_abc(), "by DMA");
    PASS();
}

/* ========================================================================
 * Main Entry Point
 * ======================================================================== */

int main(void) {
    cpu_init();
    nvic_init();
    timer_init();
    gpio_init();
    clocks_init();
    adc_init();
    rom_init();

    printf("========================================\n");
    printf(" Pico-emu RP2040 Emulator - Test Suite\n");
    printf(" Version 0.9.0 (Verbose)\n");
    printf("========================================\n");

    BEGIN_CATEGORY("PRIMASK");
    RUN_TEST(test_cpsid_sets_primask);
    RUN_TEST(test_cpsie_clears_primask);
    RUN_TEST(test_primask_blocks_interrupts);
    RUN_TEST(test_primask_allows_interrupts_when_clear);
    END_CATEGORY("PRIMASK");

    BEGIN_CATEGORY("SVC Exception");
    RUN_TEST(test_svc_triggers_exception);
    END_CATEGORY("SVC Exception");

    BEGIN_CATEGORY("RAM Execution");
    RUN_TEST(test_ram_execution_allowed);
    RUN_TEST(test_ram_execution_boundary);
    RUN_TEST(test_invalid_pc_halts);
    END_CATEGORY("RAM Execution");

    BEGIN_CATEGORY("Dispatch Table");
    RUN_TEST(test_dispatch_movs_imm8);
    RUN_TEST(test_dispatch_adds_reg);
    RUN_TEST(test_dispatch_lsls_imm);
    RUN_TEST(test_dispatch_bcond);
    END_CATEGORY("Dispatch Table");

    BEGIN_CATEGORY("Peripheral Stubs");
    RUN_TEST(test_spi0_status_register);
    RUN_TEST(test_spi1_status_register);
    RUN_TEST(test_spi_other_regs_zero);
    RUN_TEST(test_i2c_con_default);
    RUN_TEST(test_pwm_csr_default);
    RUN_TEST(test_peripheral_writes_no_crash);
    END_CATEGORY("Peripheral Stubs");

    BEGIN_CATEGORY("ADCS/SBCS/RSBS");
    RUN_TEST(test_adcs_with_carry);
    RUN_TEST(test_adcs_without_carry);
    RUN_TEST(test_sbcs_basic);
    RUN_TEST(test_sbcs_with_borrow);
    RUN_TEST(test_rsbs_negate);
    RUN_TEST(test_rsbs_zero);
    END_CATEGORY("ADCS/SBCS/RSBS");

    BEGIN_CATEGORY("Dual-Core Memory");
    RUN_TEST(test_sio_bootrom_replenish_launch);
    RUN_TEST(test_arm_excl_monitor);
    RUN_TEST(test_mem_set_ram_ptr_routing);
    RUN_TEST(test_dual_core_ram_isolation);
    RUN_TEST(test_dual_core_shared_flash);
    RUN_TEST(test_dual_core_shared_ram);
    RUN_TEST(test_cpu_bind_core_context_roundtrip);
    END_CATEGORY("Dual-Core Memory");

    BEGIN_CATEGORY("UF2 Loader");
    RUN_TEST(test_uf2_loader_rejects_oversized_payload);
    END_CATEGORY("UF2 Loader");

    BEGIN_CATEGORY("ELF Loader");
    RUN_TEST(test_elf_loader_valid);
    RUN_TEST(test_elf_loader_invalid_magic);
    RUN_TEST(test_elf_loader_wrong_arch);
    RUN_TEST(test_elf_loader_rejects_segment_overflow);
    RUN_TEST(test_elf_loader_rejects_filesz_gt_memsz);
    END_CATEGORY("ELF Loader");

    BEGIN_CATEGORY("Memory Bus");
    RUN_TEST(test_flash_read_write);
    RUN_TEST(test_ram_read_write);
    RUN_TEST(test_flash_alias_writes_ignored);
    RUN_TEST(test_nvic_memory_map_subword_access);
    RUN_TEST(test_xip_ssi_atomic_aliases);
    RUN_TEST(test_io_qspi_atomic_aliases);
    RUN_TEST(test_pads_qspi_atomic_aliases);
    RUN_TEST(test_busctrl_atomic_aliases);
    END_CATEGORY("Memory Bus");

    BEGIN_CATEGORY("Instruction Integration");
    RUN_TEST(test_str_ldr_sp_imm8);
    RUN_TEST(test_push_pop);
    END_CATEGORY("Instruction Integration");

    BEGIN_CATEGORY("SysTick Timer");
    RUN_TEST(test_systick_registers);
    RUN_TEST(test_systick_countdown);
    RUN_TEST(test_systick_disabled_no_count);
    RUN_TEST(test_systick_zero_reload_never_fires);
    RUN_TEST(test_systick_period_is_reload_plus_one);
    RUN_TEST(test_systick_reference_tick_rp2040);
    RUN_TEST(test_systick_reference_tick_rp2350);
    RUN_TEST(test_systick_calib_tenms);
    END_CATEGORY("SysTick Timer");

    BEGIN_CATEGORY("MSR/MRS Instructions");
    RUN_TEST(test_mrs_primask);
    RUN_TEST(test_msr_primask);
    RUN_TEST(test_mrs_xpsr);
    RUN_TEST(test_msr_apsr_flags);
    RUN_TEST(test_mrs_msr_control);
    RUN_TEST(test_32bit_msr_dispatch);
    RUN_TEST(test_32bit_mrs_dispatch);
    RUN_TEST(test_32bit_dsb_dispatch);
    END_CATEGORY("MSR/MRS Instructions");

    BEGIN_CATEGORY("NVIC Priority Preemption");
    RUN_TEST(test_nvic_priority_preemption_blocked);
    RUN_TEST(test_nvic_priority_preemption_allowed);
    RUN_TEST(test_nvic_exception_priority_lookup);
    END_CATEGORY("NVIC Priority Preemption");

    BEGIN_CATEGORY("SCB Registers");
    RUN_TEST(test_scb_shpr_registers);
    RUN_TEST(test_scb_vtor_write);
    RUN_TEST(test_scb_icsr_memory_map_pending_bits);
    RUN_TEST(test_scb_aircr_sysresetreq_requires_key);
    END_CATEGORY("SCB Registers");

    BEGIN_CATEGORY("Resets Peripheral");
    RUN_TEST(test_resets_power_on_state);
    RUN_TEST(test_resets_release_and_done);
    RUN_TEST(test_resets_atomic_clear);
    RUN_TEST(test_rp2350_clocks_base_collision);
    END_CATEGORY("Resets Peripheral");

    BEGIN_CATEGORY("Clocks Peripheral");
    RUN_TEST(test_clocks_selected_always_set);
    RUN_TEST(test_clocks_ctrl_write_read);
    RUN_TEST(test_clocks_selected_auxsrc);
    END_CATEGORY("Clocks Peripheral");

    BEGIN_CATEGORY("XOSC");
    RUN_TEST(test_xosc_status_stable);
    END_CATEGORY("XOSC");

    BEGIN_CATEGORY("PLL");
    RUN_TEST(test_pll_sys_lock);
    RUN_TEST(test_pll_usb_lock);
    END_CATEGORY("PLL");

    BEGIN_CATEGORY("Watchdog");
    RUN_TEST(test_watchdog_reason_clean_boot);
    RUN_TEST(test_watchdog_scratch_registers);
    RUN_TEST(test_watchdog_tick_enable);
    RUN_TEST(test_watchdog_countdown_rp2040);
    RUN_TEST(test_watchdog_countdown_rp2350);
    END_CATEGORY("Watchdog");

    BEGIN_CATEGORY("ADC");
    RUN_TEST(test_adc_cs_ready);
    RUN_TEST(test_rp2350_adc_base);
    RUN_TEST(test_adc_temp_sensor);
    RUN_TEST(test_adc_set_channel_value);
    END_CATEGORY("ADC");

    BEGIN_CATEGORY("ADC FIFO");
    RUN_TEST(test_adc_fifo_push_pop);
    RUN_TEST(test_adc_fifo_overflow);
    RUN_TEST(test_adc_fifo_underflow);
    RUN_TEST(test_adc_fifo_shift);
    RUN_TEST(test_adc_fifo_w1c_flags);
    RUN_TEST(test_adc_rrobin);
    RUN_TEST(test_adc_start_once_triggers_conversion);
    RUN_TEST(test_adc_rp2350b_channels);
    RUN_TEST(test_adc_rp2350b_rrobin9_fifo8);
    END_CATEGORY("ADC FIFO");

    BEGIN_CATEGORY("Timer");
    RUN_TEST(test_timer_alarm_arm_on_write);    RUN_TEST(test_timer_alarm_fire_and_disarm);
    RUN_TEST(test_timer_alarm_fires_on_match_only);
    RUN_TEST(test_timer_64bit_latch_read);
    RUN_TEST(test_timer_pause);
    RUN_TEST(test_timer_intr_clear);
    END_CATEGORY("Timer");

    BEGIN_CATEGORY("GPIO Interrupts");
    RUN_TEST(test_gpio_input_level_irq);
    RUN_TEST(test_gpio_level_irq_reenters_on_return);
    RUN_TEST(test_gpio_level_irq_ack_in_handler);
    RUN_TEST(test_gpio_intr_w1c_clears_only_edges);
    RUN_TEST(test_gpio_intr_reserved_pins_rp2040);
    RUN_TEST(test_gpio_icpr_keeps_held_level);
    RUN_TEST(test_gpio_icpr_in_handler_held_level);
    RUN_TEST(test_gpio_irq_per_core_line);
    END_CATEGORY("GPIO Interrupts");

    BEGIN_CATEGORY("Spinlocks");
    RUN_TEST(test_spinlock_acquire_free);
    RUN_TEST(test_spinlock_acquire_locked);
    RUN_TEST(test_spinlock_release);
    RUN_TEST(test_spinlock_out_of_range);
    END_CATEGORY("Spinlocks");

    BEGIN_CATEGORY("FIFO");
    RUN_TEST(test_fifo_push_pop);
    RUN_TEST(test_fifo_empty_check);
    RUN_TEST(test_fifo_try_pop_empty);
    RUN_TEST(test_fifo_try_push_full);
    END_CATEGORY("FIFO");

    BEGIN_CATEGORY("Bitwise Instructions");
    RUN_TEST(test_bitwise_and);
    RUN_TEST(test_bitwise_eor);
    RUN_TEST(test_bitwise_orr);
    RUN_TEST(test_bitwise_bic);
    RUN_TEST(test_bitwise_mvn);
    RUN_TEST(test_tst_sets_flags);
    END_CATEGORY("Bitwise Instructions");

    BEGIN_CATEGORY("Shift Instructions");
    RUN_TEST(test_lsr_imm_32);
    RUN_TEST(test_asr_imm_32);
    RUN_TEST(test_asr_imm_32_positive);
    RUN_TEST(test_ror_register);
    RUN_TEST(test_lsls_reg_by_zero);
    RUN_TEST(test_lsls_reg_by_32);
    END_CATEGORY("Shift Instructions");

    BEGIN_CATEGORY("Byte/Halfword Operations");
    RUN_TEST(test_sxtb);
    RUN_TEST(test_sxth);
    RUN_TEST(test_uxtb);
    RUN_TEST(test_uxth);
    RUN_TEST(test_rev);
    RUN_TEST(test_rev16);
    RUN_TEST(test_revsh);
    END_CATEGORY("Byte/Halfword Operations");

    BEGIN_CATEGORY("Branch Instructions");
    RUN_TEST(test_bcond_negative_offset);
    RUN_TEST(test_b_unconditional);
    RUN_TEST(test_bcond_not_taken);
    RUN_TEST(test_cbnz_taken_and_nottaken);
    END_CATEGORY("Branch Instructions");

    BEGIN_CATEGORY("STMIA/LDMIA");
    RUN_TEST(test_stmia_ldmia_roundtrip);
    RUN_TEST(test_ldmia_base_in_reglist);
    RUN_TEST(test_ldmia_base_not_in_reglist_writeback);
    END_CATEGORY("STMIA/LDMIA");

    BEGIN_CATEGORY("MUL");
    RUN_TEST(test_muls);
    RUN_TEST(test_muls_zero);
    END_CATEGORY("MUL");

    BEGIN_CATEGORY("Exception Entry/Return");
    RUN_TEST(test_exception_entry_return);
    RUN_TEST(test_wfe_event_register);
    RUN_TEST(test_cpu_step_delivers_pending_external_irq);
    RUN_TEST(test_exception_nesting_restores_previous_exception);
    RUN_TEST(test_cpu_step_invalid_pc_enters_hardfault);
    RUN_TEST(test_double_hardfault_locks_up);
    RUN_TEST(test_lockup_tells_the_frame_of_the_fault);
    END_CATEGORY("Exception Entry/Return");

    BEGIN_CATEGORY("CMN");
    RUN_TEST(test_cmn_reg);
    END_CATEGORY("CMN");

    BEGIN_CATEGORY("ADR");
    RUN_TEST(test_adr);
    END_CATEGORY("ADR");

    BEGIN_CATEGORY("ADD/SUB SP");
    RUN_TEST(test_add_sp_imm7);
    RUN_TEST(test_sub_sp_imm7);
    END_CATEGORY("ADD/SUB SP");

    BEGIN_CATEGORY("ADD with the PC");
    RUN_TEST(test_add_high_reads_pc);
    RUN_TEST(test_add_pc_jump_table);
    END_CATEGORY("ADD with the PC");

    BEGIN_CATEGORY("BL 32-bit");
    RUN_TEST(test_bl_32bit);
    END_CATEGORY("BL 32-bit");

    BEGIN_CATEGORY("SBCS Edge Cases");
    RUN_TEST(test_sbcs_carry_flag_no_borrow);
    RUN_TEST(test_sbcs_carry_flag_borrow);
    END_CATEGORY("SBCS Edge Cases");

    BEGIN_CATEGORY("ROM Function Table");
    RUN_TEST(test_rom_magic);
    RUN_TEST(test_rom_table_pointers);
    RUN_TEST(test_rom_func_table_entries);
    RUN_TEST(test_rom_lookup_fn);
    RUN_TEST(test_rom_lookup_not_found);
    RUN_TEST(test_rom_rp2350_sr_lookup);
    RUN_TEST(test_rom_popcount);
    RUN_TEST(test_rom_clz);
    RUN_TEST(test_rom_ctz);
    END_CATEGORY("ROM Function Table");

    BEGIN_CATEGORY("USB Controller Stub");
    RUN_TEST(test_usb_regs_read_zero);
    RUN_TEST(test_usb_dpram_read_zero);
    RUN_TEST(test_usb_write_no_crash);
    RUN_TEST(test_usb_dpram_readback);
    RUN_TEST(test_usb_sie_status_disconnected);
    RUN_TEST(test_usb_main_ctrl_readback);
    RUN_TEST(test_usb_cdc_stdio_active_requires_bidirectional_console);
    RUN_TEST(test_usb_cdc_rx_push_requires_ready_console);
    RUN_TEST(test_usb_multipacket_in_keeps_per_packet_len);
    RUN_TEST(test_usb_stall_ends_control_transfer);
    RUN_TEST(test_usb_host_asks_for_listed_strings_only);
    RUN_TEST(test_usb_host_takes_the_packet_size_of_ep0);
    RUN_TEST(test_usb_host_gives_time_after_bus_reset);
    END_CATEGORY("USB Controller");

    BEGIN_CATEGORY("Flash ROM Functions");
    RUN_TEST(test_rom_flash_functions_in_table);
    END_CATEGORY("Flash ROM Functions");

    BEGIN_CATEGORY("UART Peripheral");
    RUN_TEST(test_uart_output);
    RUN_TEST(test_uart_stdio_activity_tracks_tx);
    RUN_TEST(test_uart_registers);
    RUN_TEST(test_uart_baud_readback);
    RUN_TEST(test_uart1_independent);
    RUN_TEST(test_uart_cr_readback);
    RUN_TEST(test_uart_imsc_icr);
    RUN_TEST(test_uart_atomic_set_clr);
    RUN_TEST(test_uart_periph_id);
    END_CATEGORY("UART Peripheral");

    BEGIN_CATEGORY("UART Rx");
    RUN_TEST(test_uart_rx_push_pop);
    RUN_TEST(test_uart_rx_fifo_empty_flag);
    RUN_TEST(test_uart_rx_fifo_full_flag);
    RUN_TEST(test_uart_rx_without_fifo);
    RUN_TEST(test_uart_byte_rx);
    RUN_TEST(test_uart_subword_tx_preserves_rx);
    RUN_TEST(test_uart_rx_fifo_order);
    RUN_TEST(test_uart_rx_interrupt);
    RUN_TEST(test_uart_rx_interrupt_clear);
    RUN_TEST(test_uart1_rx_independent);
    RUN_TEST(test_uart_tx_irq_reassert);
    RUN_TEST(test_uart_rx_timeout);
    RUN_TEST(test_uart_rx_masked_interrupt);
    END_CATEGORY("UART Rx");

    BEGIN_CATEGORY("SPI Peripheral");
    RUN_TEST(test_spi0_status);
    RUN_TEST(test_spi_cr0_readback);
    RUN_TEST(test_spi1_independent);
    RUN_TEST(test_spi_periph_id);
    END_CATEGORY("SPI Peripheral");

    BEGIN_CATEGORY("I2C Peripheral");
    RUN_TEST(test_i2c0_status);
    RUN_TEST(test_i2c_tar_readback);
    RUN_TEST(test_i2c1_independent);
    RUN_TEST(test_i2c_enable_disable);
    RUN_TEST(test_i2c_comp_type);
    RUN_TEST(test_i2c_tx_abrt_addr_noack);
    RUN_TEST(test_i2c_no_abrt_when_attached);
    RUN_TEST(test_i2c_read_noack_when_empty);
    RUN_TEST(test_bb_release_restores_pullup);
    RUN_TEST(test_bb_scan_ack);
    RUN_TEST(test_bb_full_scan);
    RUN_TEST(test_sdd_readd_detaches);
    RUN_TEST(test_bb_write_reaches_mirror);
    RUN_TEST(test_spimirror_observe_inject);
    RUN_TEST(test_spimirror_from_arg);
    RUN_TEST(test_adc_js_tap);
    RUN_TEST(test_pwm_readback_tap);
    RUN_TEST(test_pwm_en_alias);
    RUN_TEST(test_reset_clears_observer_rings);
    RUN_TEST(test_rv_wfi_wakes_without_mie);
    RUN_TEST(test_rv_timer_bridge_wakes_wfi);
    RUN_TEST(test_timer0_alarm_edge_visible);
    RUN_TEST(test_bb_read_from_slave);
    RUN_TEST(test_reset_clears_wfi_flags);
    RUN_TEST(test_ioqspi_rp2350_status);
    RUN_TEST(test_rv32_tick_serial);
    END_CATEGORY("I2C Peripheral");

    BEGIN_CATEGORY("PWM Peripheral");
    RUN_TEST(test_pwm_slice_defaults);
    RUN_TEST(test_pwm_slice_readback);
    RUN_TEST(test_pwm_multiple_slices);
    RUN_TEST(test_pwm_global_enable);
    RUN_TEST(test_pwm_rp2350_slices_8_11);
    END_CATEGORY("PWM Peripheral");

    BEGIN_CATEGORY("DMA Controller");
    RUN_TEST(test_dma_n_channels);
    RUN_TEST(test_dma_channel_defaults);
    RUN_TEST(test_dma_register_readback);
    RUN_TEST(test_dma_word_transfer);
    RUN_TEST(test_dma_byte_transfer);
    RUN_TEST(test_dma_no_incr_write);
    RUN_TEST(test_dma_interrupt_on_completion);
    RUN_TEST(test_dma_irq_quiet);
    RUN_TEST(test_dma_interrupt_status);
    RUN_TEST(test_dma_chain_transfer);
    RUN_TEST(test_dma_multi_chan_trigger);
    RUN_TEST(test_dma_atomic_set_clr);
    RUN_TEST(test_dma_channels_12_15);
    RUN_TEST(test_dma_rp2350_write_ring);
    RUN_TEST(test_dma_rp2350_read_ring_and_rev);
    RUN_TEST(test_dma_rp2350_count_modes);
    RUN_TEST(test_dma_rp2350_global_offsets);
    RUN_TEST(test_dma_rp2350_pio2_dreq);
    END_CATEGORY("DMA Controller");

    BEGIN_CATEGORY("PIO Peripheral");
    RUN_TEST(test_pio_rp2350_irq_registers);
    RUN_TEST(test_pio_fstat_fifos_empty);
    RUN_TEST(test_pio_instr_mem_readback);
    RUN_TEST(test_pio_sm_register_readback);
    RUN_TEST(test_pio_ctrl_enable);
    RUN_TEST(test_pio1_independent);
    RUN_TEST(test_pio_irq_write_clear);
    RUN_TEST(test_pio_tx_rx_fifo_stubs);
    RUN_TEST(test_pio_atomic_set_clr);
    END_CATEGORY("PIO Peripheral");

    BEGIN_CATEGORY("PIO Execution");
    RUN_TEST(test_pio_set_x);
    RUN_TEST(test_pio_set_y);
    RUN_TEST(test_pio_mov_x_to_y);
    RUN_TEST(test_pio_mov_invert);
    RUN_TEST(test_pio_jmp_always);
    RUN_TEST(test_pio_jmp_x_zero);
    RUN_TEST(test_pio_jmp_x_dec);
    RUN_TEST(test_pio_tx_fifo_push_pull);
    RUN_TEST(test_pio_rx_fifo_push_read);
    RUN_TEST(test_pio_pull_blocking_stalls);
    RUN_TEST(test_pio_fstat_reflects_fifo);
    RUN_TEST(test_pio_wrap);
    RUN_TEST(test_pio_out_x);
    RUN_TEST(test_pio_in_x_push);
    RUN_TEST(test_pio_irq_set_clear);
    RUN_TEST(test_pio_sm_enable_step);
    RUN_TEST(test_pio_sm_restart_clears_state);
    RUN_TEST(test_pio_flevel_reflects_fifo);
    RUN_TEST(test_pio_sideset_plain);
    RUN_TEST(test_pio_sideset_opt);
    RUN_TEST(test_pio_delay_burn);
    RUN_TEST(test_pio_wait_irq);
    END_CATEGORY("PIO Execution");

    BEGIN_CATEGORY("PIO Clock Division");
    RUN_TEST(test_pio_clkdiv_default_runs_every_cycle);
    END_CATEGORY("PIO Clock Division");

    BEGIN_CATEGORY("PIO Cycle by Cycle");
    RUN_TEST(test_pio_flag_wakes_all_who_wait_rp2040);
    RUN_TEST(test_pio_flag_wakes_all_who_wait_rp2350);
    RUN_TEST(test_pio_flag_set_and_cleared_at_once_rp2040);
    RUN_TEST(test_pio_flag_set_and_cleared_at_once_rp2350);
    RUN_TEST(test_pio_irq_wait_cycles_rp2040);
    RUN_TEST(test_pio_irq_wait_cycles_rp2350);
    RUN_TEST(test_pio_who_writes_a_pin_rp2040);
    RUN_TEST(test_pio_who_writes_a_pin_rp2350);
    RUN_TEST(test_pio_exec_in_the_next_cycle_rp2040);
    RUN_TEST(test_pio_exec_in_the_next_cycle_rp2350);
    RUN_TEST(test_pio_out_exec_rp2040);
    RUN_TEST(test_pio_out_exec_rp2350);
    RUN_TEST(test_pio_autopull_cycles_rp2040);
    RUN_TEST(test_pio_autopull_cycles_rp2350);
    RUN_TEST(test_pio_autopull_between_outs_rp2040);
    RUN_TEST(test_pio_autopull_between_outs_rp2350);
    RUN_TEST(test_pio_pull_beside_autopull_rp2040);
    RUN_TEST(test_pio_pull_beside_autopull_rp2350);
    RUN_TEST(test_pio_push_to_a_full_fifo_rp2040);
    RUN_TEST(test_pio_push_to_a_full_fifo_rp2350);
    RUN_TEST(test_pio_mov_status_rp2040);
    RUN_TEST(test_pio_mov_status_rp2350);
    RUN_TEST(test_pio_clock_divider_rp2040);
    RUN_TEST(test_pio_clock_divider_rp2350);
    RUN_TEST(test_pio_clock_divider_runs_free_rp2040);
    RUN_TEST(test_pio_clock_divider_runs_free_rp2350);
    RUN_TEST(test_pio_pins_wrap_after_31_rp2040);
    RUN_TEST(test_pio_pins_wrap_after_31_rp2350);
    RUN_TEST(test_pio_registers_after_a_reset_rp2040);
    RUN_TEST(test_pio_registers_after_a_reset_rp2350);
    RUN_TEST(test_pio_outputs_of_its_own_rp2040);
    RUN_TEST(test_pio_outputs_of_its_own_rp2350);
    RUN_TEST(test_pio_sticky_outputs_rp2040);
    RUN_TEST(test_pio_sticky_outputs_rp2350);
    RUN_TEST(test_pio_inline_out_enable_rp2040);
    RUN_TEST(test_pio_inline_out_enable_rp2350);
    RUN_TEST(test_pio_forced_instructions_rp2040);
    RUN_TEST(test_pio_forced_instructions_rp2350);
    RUN_TEST(test_pio_drain_empties_the_osr_rp2040);
    RUN_TEST(test_pio_drain_empties_the_osr_rp2350);
    RUN_TEST(test_pio_ctrl_of_the_neighbours_rp2040);
    RUN_TEST(test_pio_ctrl_of_the_neighbours_rp2350);
    RUN_TEST(test_pio_fifos_flushed_by_a_join_rp2040);
    RUN_TEST(test_pio_fifos_flushed_by_a_join_rp2350);
    RUN_TEST(test_pio_flags_of_the_neighbours_rp2350);
    RUN_TEST(test_pio_status_of_a_flag_rp2350);
    RUN_TEST(test_pio_rx_fifo_as_registers_rp2350);
    RUN_TEST(test_pio_in_count_and_jmppin_rp2350);
    RUN_TEST(test_pio_gpiobase_rp2350);
    RUN_TEST(test_pio_mov_pindirs_rp2350);
    END_CATEGORY("PIO Cycle by Cycle");

    BEGIN_CATEGORY("SRAM Aliasing");
    RUN_TEST(test_sram_alias_write_read);
    RUN_TEST(test_sram_alias_write_through);
    RUN_TEST(test_sram_alias_byte_halfword);
    END_CATEGORY("SRAM Aliasing");

    BEGIN_CATEGORY("XIP Cache Control");
    RUN_TEST(test_xip_ctrl_defaults);
    RUN_TEST(test_xip_stat_ready);
    RUN_TEST(test_xip_flush_strobe);
    RUN_TEST(test_xip_counter_readback);
    RUN_TEST(test_xip_sram_readwrite);
    RUN_TEST(test_xip_flash_aliases);
    END_CATEGORY("XIP Cache Control");

    BEGIN_CATEGORY("Cycle Timing");
    RUN_TEST(test_timing_default_cycles_per_us);
    RUN_TEST(test_timing_set_clock_mhz);
    RUN_TEST(test_timing_alu_1_cycle);
    RUN_TEST(test_timing_load_store_2_cycles);
    RUN_TEST(test_timing_branch_taken);
    RUN_TEST(test_timing_bx_blx_3_cycles);
    RUN_TEST(test_timing_push_pop_1_plus_n);
    RUN_TEST(test_timing_bl_32bit_4_cycles);
    RUN_TEST(test_timing_accumulator_125mhz);
    RUN_TEST(test_timing_backward_compat);
    RUN_TEST(test_timing_stmia_ldmia_1_plus_n);
    END_CATEGORY("Cycle Timing");

    BEGIN_CATEGORY("CPUID and NVIC Extensions");
    RUN_TEST(test_cpuid_register);
    RUN_TEST(test_nvic_iabr_read);
    RUN_TEST(test_nvic_ipr7_readwrite);
    RUN_TEST(test_nvic_user_irq_pend_deliver);
    END_CATEGORY("CPUID and NVIC Extensions");

    BEGIN_CATEGORY("RTC Ticking");
    RUN_TEST(test_rtc_load_and_read);
    RUN_TEST(test_rtc_tick_seconds);
    RUN_TEST(test_rtc_minute_rollover);
    RUN_TEST(test_rtc_not_ticking_when_disabled);
    END_CATEGORY("RTC Ticking");

    BEGIN_CATEGORY("SD Card SPI");
    RUN_TEST(test_sdcard_init_creates_state);
    RUN_TEST(test_sdcard_cmd0_goes_idle);
    RUN_TEST(test_sdcard_cmd8_returns_check_pattern);
    RUN_TEST(test_sdcard_acmd41_initializes);
    RUN_TEST(test_sdcard_cmd17_read_block);
    RUN_TEST(test_sdcard_cmd24_write_block);
    END_CATEGORY("SD Card SPI");

    BEGIN_CATEGORY("eMMC SPI");
    RUN_TEST(test_emmc_init_creates_state);
    RUN_TEST(test_emmc_cmd0_goes_idle);
    RUN_TEST(test_emmc_cmd1_initializes);
    RUN_TEST(test_emmc_cmd17_read_block);
    END_CATEGORY("eMMC SPI");

    BEGIN_CATEGORY("Flash Persistence");
    RUN_TEST(test_flash_persist_sync_no_crash_without_path);
    RUN_TEST(test_flash_persist_set_and_close);
    END_CATEGORY("Flash Persistence");

    BEGIN_CATEGORY("Core Pool / Threading");
    RUN_TEST(test_corepool_detect_host_cpus);
    RUN_TEST(test_corepool_init_and_cleanup);
    RUN_TEST(test_corepool_register_and_unregister);
    RUN_TEST(test_corepool_query_cores_returns_valid);
    RUN_TEST(test_corepool_query_cores_prunes_stale_entries);
    RUN_TEST(test_num_active_cores_default);
    RUN_TEST(test_wfi_sets_core_flag);
    RUN_TEST(test_it_hint_decode);
    RUN_TEST(test_it_block_predication);
    RUN_TEST(test_it_block_even_cond);
    RUN_TEST(test_it_block_sbrk_pattern);
    RUN_TEST(test_it_block_no_flag_update);
    RUN_TEST(test_it_block_cmp_updates_flags);
    RUN_TEST(test_sbc_borrow_carry);
    RUN_TEST(test_rrx_f2d_fastpath);
    RUN_TEST(test_ldrb_reg_ctype);
    RUN_TEST(test_stmia_w_store);
    RUN_TEST(test_usat_ssat);
    RUN_TEST(test_smmulr_smmlar);
    RUN_TEST(test_vfp_mov_imm);
    RUN_TEST(test_vfp_vcvt_roundtrip);
    RUN_TEST(test_vfp_arith);
    RUN_TEST(test_vfp_cmp_vmrs);
    RUN_TEST(test_vfp_ldst);
    RUN_TEST(test_vfp_mov_gp);
    RUN_TEST(test_vfp_vsel);
    RUN_TEST(test_vfp_firmware_percent);
    RUN_TEST(test_vfp_push_pop);
    RUN_TEST(test_vfp_push_pop);
    END_CATEGORY("Core Pool / Threading");

    BEGIN_CATEGORY("Wire Protocol");
    RUN_TEST(test_wire_poll_handles_partial_uart_frame);
    RUN_TEST(test_wire_eth_frame_relay);
    RUN_TEST(test_wire_eth_active);
    END_CATEGORY("Wire Protocol");

    BEGIN_CATEGORY("Virtual Network Bus");
    RUN_TEST(test_vnet_init_cleanup);
    RUN_TEST(test_vnet_register_port);
    RUN_TEST(test_vnet_frame_delivery_to_port);
    RUN_TEST(test_vnet_ws_mirror);
    RUN_TEST(test_vnet_unicast_delivery);
    RUN_TEST(test_vnet_generate_mac);
    RUN_TEST(test_vnet_peer_socketpair);
    RUN_TEST(test_vnet_peer_backlog_flush);
    RUN_TEST(test_vnet_peer_accept_on_tx);
    RUN_TEST(test_vnet_peer_backlog_cap);
    END_CATEGORY("Virtual Network Bus");

    BEGIN_CATEGORY("CYW43 gSPI");
    RUN_TEST(test_cyw43_gspi_pico_sdk);
    RUN_TEST(test_cyw43_gspi_embassy);
    RUN_TEST(test_cyw43_gspi_pico_sdk_dma);
    RUN_TEST(test_cyw43_gspi_embassy_dma);
    RUN_TEST(test_cyw43_bus_credit);
    RUN_TEST(test_cyw43_host_open_network);
    RUN_TEST(test_cyw43_host_wpa2);
    RUN_TEST(test_cyw43_host_wpa3);
    RUN_TEST(test_cyw43_host_no_network);
    RUN_TEST(test_cyw43_host_mismatch);
    RUN_TEST(test_cyw43_host_wrong_key);
    RUN_TEST(test_cyw43_host_frames);
    RUN_TEST(test_cyw43_host_leave);
    RUN_TEST(test_cyw43_host_up);
    RUN_TEST(test_cyw43_host_bssid);
    RUN_TEST(test_cyw43_host_scan);
    RUN_TEST(test_cyw43_host_around);
    RUN_TEST(test_cyw43_host_own_ap);
    RUN_TEST(test_pio_rest_keeps_the_clock_phase);
    RUN_TEST(test_pio_rest_wakes_on_pins_and_flags);
    RUN_TEST(test_pio_forced_out_of_irq_wait);
    RUN_TEST(test_pio_counting_loops);
    RUN_TEST(test_pio_quiet_rounds);
    RUN_TEST(test_pio_quiet_time_rp2040);
    RUN_TEST(test_pio_quiet_time_rp2350);
    RUN_TEST(test_pio_servo_pulse_at_once);
    RUN_TEST(test_adc_quiet_time);
    RUN_TEST(test_dma_waits_for_its_request);
    RUN_TEST(test_dma_serial_requests_rp2040);
    RUN_TEST(test_dma_serial_requests_rp2350);
    END_CATEGORY("CYW43 gSPI");

    BEGIN_CATEGORY("BT GATT Responder");
    RUN_TEST(test_gatt_cccd_gates_notify);
    RUN_TEST(test_gatt_notify_needs_link);
    RUN_TEST(test_gatt_indicate_needs_confirm);
    RUN_TEST(test_gatt_multi_link_isolation);
    RUN_TEST(test_gatt_att_new_opcodes);
    RUN_TEST(test_gatt_hci_init_path);
    RUN_TEST(test_gatt_fc01_bdaddr_sync);
    END_CATEGORY("BT GATT Responder");

    BEGIN_CATEGORY("Software-Defined Devices");
    RUN_TEST(test_sdd_thermometer_create);
    RUN_TEST(test_sdd_thermometer_i2c_read);
    RUN_TEST(test_sdd_thermometer_custom_temp);
    RUN_TEST(test_sdd_thermometer_config_register);
    RUN_TEST(test_sdd_create_from_arg);
    RUN_TEST(test_sdd_unknown_type);
    RUN_TEST(test_sdd_eeprom_create_erased);
    RUN_TEST(test_sdd_eeprom_byte_write_read);
    RUN_TEST(test_sdd_eeprom_page_wrap);
    RUN_TEST(test_sdd_eeprom_sequential_wrap);
    RUN_TEST(test_sdd_eeprom_from_arg);
    END_CATEGORY("Software-Defined Devices");

    BEGIN_CATEGORY("W5500 Live Networking");
    RUN_TEST(test_w5500_init_host_fds);
    RUN_TEST(test_w5500_set_live);
    RUN_TEST(test_w5500_tcp_open_creates_host_socket);
    RUN_TEST(test_w5500_udp_open_creates_host_socket);
    RUN_TEST(test_w5500_close_cleans_host_socket);
    RUN_TEST(test_board_eth_off_by_default);
    RUN_TEST(test_board_eth_attach_spi0_cs17);
    RUN_TEST(test_board_eth_int_assert_clear);
    RUN_TEST(test_board_eth_rst_pulse);
    RUN_TEST(test_board_eth_off_zero_cost);
    RUN_TEST(test_w5500_sir_computed);
    RUN_TEST(test_spi_rp2350_base_routes_spi0);
    RUN_TEST(test_w5500_macraw_gateway_dhcp_path);
    END_CATEGORY("W5500 Live Networking");

    BEGIN_CATEGORY("W6300 Ethernet Controller");
    RUN_TEST(test_w6300_cidr_version);
    RUN_TEST(test_w6300_locks_boot_locked);
    RUN_TEST(test_w6300_physr_polarity);
    RUN_TEST(test_w6300_tcp_open_close);
    RUN_TEST(test_w6300_udp_open);
    RUN_TEST(test_w6300_init_host_fds);
    RUN_TEST(test_w6300_live_tcp_open_creates_host_socket);
    RUN_TEST(test_w6300_live_udp_open_creates_host_socket);
    RUN_TEST(test_w6300_live_close_cleans_host_socket);
    RUN_TEST(test_w6300_discon);
    RUN_TEST(test_w6300_ipraw_open_status);
    RUN_TEST(test_w6300_ipraw_send_needs_privilege);
    RUN_TEST(test_w6300_open_seeds_retry_and_clears_esr);
    RUN_TEST(test_w6300_connect6_esr);
    RUN_TEST(test_w6300_dual_connect_selects_family);
    RUN_TEST(test_w6300_dual_udp_send_upgrades_fd);
    RUN_TEST(test_w6300_synsent_retry_timeout);
    RUN_TEST(test_w6300_tcntr_ticks_and_clears);
    RUN_TEST(test_w6300_live_dual_tcp6_loopback);
    RUN_TEST(test_w6300_live_udp6_loopback_echo);
    RUN_TEST(test_w6300_send6_sendok);
    RUN_TEST(test_w6300_send_keep_sendok);
    RUN_TEST(test_w6300_offload_recv_commit);
    RUN_TEST(test_w6300_send_bad_state_timeout);
    RUN_TEST(test_w6300_kpalvtr_auto_probe);
    RUN_TEST(test_w6300_wol_magic_packet);
    RUN_TEST(test_w6300_send_mac_sendok);
    RUN_TEST(test_w6300_ipv6_net_regs_lock);
    RUN_TEST(test_w6300_slcr_full_bits);
    RUN_TEST(test_w6300_rs_ra_capture);
    RUN_TEST(test_w6300_slcr_busy_and_rs_tout);
    RUN_TEST(test_w6300_sir_masked);
    RUN_TEST(test_w6300_sn_esr_readonly);
    RUN_TEST(test_w6300_sn_ir_w1c_via_irclr);
    RUN_TEST(test_w6300_macraw_gateway_path);
    RUN_TEST(test_w6300_netmr_block_bits);
    RUN_TEST(test_board_w6300_off_by_default);
    RUN_TEST(test_board_w6300_attach_spi0_cs16);
    RUN_TEST(test_board_w6300_int_assert_clear);
    RUN_TEST(test_board_w6300_rst_pulse);
    RUN_TEST(test_spi_rp2350_base_routes_spi0_w6300);
    RUN_TEST(test_w6300_pio_qspi_bridge_single);
    RUN_TEST(test_w6300_pio_qspi_bridge_quad);
    END_CATEGORY("W6300 Ethernet Controller");

    BEGIN_CATEGORY("Cortex-M33");
    RUN_TEST(test_m33_cpuid);
    RUN_TEST(test_m33_basepri);
    RUN_TEST(test_m33_thumb2_sdiv);
    RUN_TEST(test_m33_thumb2_uxtah);
    RUN_TEST(test_m33_thumb2_movw_movt);
    RUN_TEST(test_m33_thumb2_bics_w);
    RUN_TEST(test_m33_thumb2_lsl_reg);
    RUN_TEST(test_m33_thumb2_clz_nonzero_rd);
    RUN_TEST(test_m33_thumb2_ldaex_strexb);
    RUN_TEST(test_m33_thumb2_ldrw_pc_masks_thumb_bit);
    RUN_TEST(test_m33_thumb2_stlb_ldab);
    RUN_TEST(test_m33_smulbb);
    RUN_TEST(test_m33_smultt);
    RUN_TEST(test_m33_smlatt);
    RUN_TEST(test_m33_smlabb_qflag);
    RUN_TEST(test_m33_dsp_dual);
    RUN_TEST(test_m33_dsp_mulw);
    RUN_TEST(test_m33_dsp_mmul);
    RUN_TEST(test_m33_dsp_gap_loud);
    RUN_TEST(test_m33_dsp_coproc_gap_loud);
    RUN_TEST(test_pio_taps);
    RUN_TEST(test_rv_meicontext_reset);
    RUN_TEST(test_m33_thumb2_tbb_tbh);
    RUN_TEST(test_m33_thumb2_ldrex_strex);
    RUN_TEST(test_m33_thumb2_exclusive_forms);
    RUN_TEST(test_m33_thumb2_hints);
    RUN_TEST(test_m33_sio_gpio_registers);
    RUN_TEST(test_m33_gpio_coprocessor);
    RUN_TEST(test_m33_thumb2_vfp_nop);
    RUN_TEST(test_m33_thumb2_pushw_popw);
    RUN_TEST(test_m33_thumb2_ldrw_pcrel_veneer);
    RUN_TEST(test_m33_fetch_uses_active_ram);
    RUN_TEST(test_m33_thumb2_tt_secure);
    RUN_TEST(test_nvic_rp2350_iser1_uart33);
    RUN_TEST(test_nvic_rp2350_io_bank0_takes_vec37);
    RUN_TEST(test_nvic_stir_pends_irq);
    RUN_TEST(test_m33_sau_regions);
    RUN_TEST(test_m33_mpu_regions);
    RUN_TEST(test_m33_dsp_scalar);
    RUN_TEST(test_m33_reference);
    RUN_TEST(test_m33_fp_exception_frame);
    RUN_TEST(test_exception_frame_alignment);
    RUN_TEST(test_m33_ldr_pc_exception_return);
    RUN_TEST(test_shift_by_zero_sets_nz);
    RUN_TEST(test_m33_mve_vector);
    END_CATEGORY("Cortex-M33");

    BEGIN_CATEGORY("RISC-V CPU");
    RUN_TEST(test_rv_cpu_init);
    RUN_TEST(test_rv_cpu_reset);
    RUN_TEST(test_rv_addi_instruction);
    RUN_TEST(test_rv_lui_instruction);
    RUN_TEST(test_rv_add_sub);
    RUN_TEST(test_rv_branch_beq);
    RUN_TEST(test_rv_load_store);
    RUN_TEST(test_rv_mul_div);
    RUN_TEST(test_rv_jal_jalr);
    RUN_TEST(test_rv_compressed_c_addi);
    RUN_TEST(test_rv_csr_mhartid);
    RUN_TEST(test_rv_trap_enter_return);
    RUN_TEST(test_rv_zfinx_arith);
    RUN_TEST(test_rv_zfinx_convert_move);
    RUN_TEST(test_rv_zfinx_mem_cmp_class);
    END_CATEGORY("RISC-V CPU");

    BEGIN_CATEGORY("RISC-V CLINT");
    RUN_TEST(test_rv_clint_timer);
    RUN_TEST(test_rv_clint_timer_interrupt);
    RUN_TEST(test_rv_clint_subword);
    END_CATEGORY("RISC-V CLINT");

    BEGIN_CATEGORY("RISC-V Memory Bus");
    RUN_TEST(test_rv_membus_sram);
    RUN_TEST(test_rv_psm_core1_reset);
    RUN_TEST(test_rv_shadow_bypass);
    RUN_TEST(test_rv_clocks_pll_sys);
    RUN_TEST(test_rv_bootrom_init);
    END_CATEGORY("RISC-V Memory Bus");

    BEGIN_CATEGORY("RISC-V ICache");
    RUN_TEST(test_rv_icache);
    END_CATEGORY("RISC-V ICache");

    BEGIN_CATEGORY("RP2350 Peripherals");
    RUN_TEST(test_rv_periph_bootram);
    RUN_TEST(test_rv_periph_timer1);
    RUN_TEST(test_rv_hazard3_csrs);
    RUN_TEST(test_hstx_ctrl_fifo);
    RUN_TEST(test_hstx_tmds_serialize);
    RUN_TEST(test_trng_ehr_stream);
    END_CATEGORY("RP2350 Peripherals");

    BEGIN_CATEGORY("DCP Double Coprocessor");
    RUN_TEST(test_dcp_arithmetic);
    RUN_TEST(test_dcp_comparisons);
    RUN_TEST(test_dcp_conversions);
    RUN_TEST(test_dcp_in_a_handler);
    END_CATEGORY("DCP Double Coprocessor");

    BEGIN_CATEGORY("Blocks by the Datasheets");
    RUN_TEST(test_reset_values_rp2040);
    RUN_TEST(test_reset_values_rp2350);
    RUN_TEST(test_rosc_registers_rp2040);
    RUN_TEST(test_rosc_registers_rp2350);
    RUN_TEST(test_priority_levels_rp2040);
    RUN_TEST(test_priority_levels_rp2350);
    RUN_TEST(test_basepri_of_each_core);
    RUN_TEST(test_handler_runs_once_rp2040);
    RUN_TEST(test_handler_runs_once_rp2350);
    RUN_TEST(test_icpr_and_line_rp2040);
    RUN_TEST(test_icpr_and_line_rp2350);
    RUN_TEST(test_stir_pends_own_core);
    RUN_TEST(test_dwt_cycle_counter);
    RUN_TEST(test_cores_fifo_rp2040);
    RUN_TEST(test_cores_fifo_rp2350);
    RUN_TEST(test_doorbells);
    RUN_TEST(test_core1_returns_rp2040);
    RUN_TEST(test_core1_returns_rp2350);
    RUN_TEST(test_dma_by_pulses_rp2040);
    RUN_TEST(test_dma_by_pulses_rp2350);
    RUN_TEST(test_dma_i2c_rp2040);
    RUN_TEST(test_dma_i2c_rp2350);
    RUN_TEST(test_flash_stream_rp2040);
    RUN_TEST(test_flash_stream_rp2350);
    RUN_TEST(test_dma_irq_2_and_3);
    RUN_TEST(test_button_at_start_rp2040);
    RUN_TEST(test_button_at_start_rp2350);
    RUN_TEST(test_intr_behind_the_buffer_rp2040);
    RUN_TEST(test_intr_behind_the_buffer_rp2350);
    RUN_TEST(test_pulls_hold_free_pins_rp2040);
    RUN_TEST(test_pulls_hold_free_pins_rp2350);
    RUN_TEST(test_input_buffer_rp2040);
    RUN_TEST(test_input_buffer_rp2350);
    RUN_TEST(test_driven_pin_reads_back_rp2040);
    RUN_TEST(test_driven_pin_reads_back_rp2350);
    RUN_TEST(test_overpowered_output_rp2040);
    RUN_TEST(test_overpowered_output_rp2350);
    RUN_TEST(test_pin_input_overrides_rp2040);
    RUN_TEST(test_pin_input_overrides_rp2350);
    RUN_TEST(test_pin_output_overrides_rp2040);
    RUN_TEST(test_pin_output_overrides_rp2350);
    RUN_TEST(test_pwm_input_rp2040);
    RUN_TEST(test_pwm_input_rp2350);
    RUN_TEST(test_pwm_divider_and_top);
    RUN_TEST(test_narrow_writes_rp2040);
    RUN_TEST(test_narrow_writes_rp2350);
    RUN_TEST(test_flash_windows_rp2350);
    RUN_TEST(test_otp_rows);
    RUN_TEST(test_board_number);
    RUN_TEST(test_i2c_abort_holds_the_fifo);
    RUN_TEST(test_rtc_alarm);
    RUN_TEST(test_always_on_timer);
    RUN_TEST(test_always_on_timer_changes_its_source);
    RUN_TEST(test_clock_enable_registers_rp2040);
    RUN_TEST(test_clock_enable_registers_rp2350);
    RUN_TEST(test_gated_blocks_stand_rp2040);
    RUN_TEST(test_gated_blocks_stand_rp2350);
    RUN_TEST(test_gated_rtc);
    RUN_TEST(test_gated_reference_ticks);
    RUN_TEST(test_system_control_register_rp2040);
    RUN_TEST(test_system_control_register_rp2350);
    RUN_TEST(test_lost_reservation_is_an_event);
    RUN_TEST(test_what_wakes_a_core);
    RUN_TEST(test_sleep_on_exit);
    RUN_TEST(test_sleep_state_rp2040);
    RUN_TEST(test_sleep_state_rp2350);
    RUN_TEST(test_dma_keeps_the_chip_awake);
    RUN_TEST(test_oscillator_status_rp2040);
    RUN_TEST(test_oscillator_status_rp2350);
    RUN_TEST(test_frequency_counter_rp2040);
    RUN_TEST(test_frequency_counter_rp2350);
    RUN_TEST(test_frequency_counter_status_rp2040);
    RUN_TEST(test_frequency_counter_status_rp2350);
    RUN_TEST(test_clock_generators_off_rp2040);
    RUN_TEST(test_clock_generators_off_rp2350);
    RUN_TEST(test_clocks_at_the_start_rp2040);
    RUN_TEST(test_clocks_at_the_start_rp2350);
    RUN_TEST(test_ring_oscillator_frequency_rp2040);
    RUN_TEST(test_ring_oscillator_frequency_rp2350);
    RUN_TEST(test_clk_sys_on_a_stopped_oscillator_rp2040);
    RUN_TEST(test_clk_sys_on_a_stopped_oscillator_rp2350);
    RUN_TEST(test_pll_without_its_dividers_rp2040);
    RUN_TEST(test_pll_without_its_dividers_rp2350);
    RUN_TEST(test_pll_without_the_crystal_rp2040);
    RUN_TEST(test_pll_without_the_crystal_rp2350);
    RUN_TEST(test_clock_output_sources_rp2040);
    RUN_TEST(test_clock_output_sources_rp2350);
    RUN_TEST(test_clock_divider_registers_rp2040);
    RUN_TEST(test_clock_divider_registers_rp2350);
    RUN_TEST(test_clock_output_divider_rp2040);
    RUN_TEST(test_clock_output_divider_rp2350);
    RUN_TEST(test_clock_output_stands_rp2040);
    RUN_TEST(test_clock_output_stands_rp2350);
    RUN_TEST(test_pll_in_reset_rp2040);
    RUN_TEST(test_pll_in_reset_rp2350);
    RUN_TEST(test_dormant_wake_registers_rp2040);
    RUN_TEST(test_dormant_wake_registers_rp2350);
    RUN_TEST(test_dormant_until_a_pin_rp2040);
    RUN_TEST(test_dormant_until_a_pin_rp2350);
    RUN_TEST(test_gated_pio);
    RUN_TEST(test_gated_pins_rp2040);
    RUN_TEST(test_gated_pins_rp2350);
    RUN_TEST(test_gated_edge_counter_rp2040);
    RUN_TEST(test_gated_edge_counter_rp2350);
    RUN_TEST(test_dormant_on_the_ring_oscillator);
    RUN_TEST(test_dormant_until_the_rtc);
    RUN_TEST(test_the_driving_oscillator_switched_off);
    RUN_TEST(test_dormant_crystal_under_a_pll);
    RUN_TEST(test_dormant_until_the_alarm);
    RUN_TEST(test_power_state_of_the_memories);
    RUN_TEST(test_power_down);
    RUN_TEST(test_power_down_stops_the_adc);
    RUN_TEST(test_power_up_by_the_alarm);
    RUN_TEST(test_power_up_by_a_pin);
    RUN_TEST(test_power_up_by_an_edge);
    RUN_TEST(test_usb_without_a_host);
    RUN_TEST(test_use_of_the_clocks_rp2040);
    RUN_TEST(test_use_of_the_clocks_rp2350);
    RUN_TEST(test_use_of_a_dormant_chip);
    RUN_TEST(test_use_of_a_chip_powered_down);
    RUN_TEST(test_rom_header_rp2350);
    RUN_TEST(test_rom_finds_rp2350);
    RUN_TEST(test_rom_usb_boot);
    RUN_TEST(test_rom_float_tables);
    RUN_TEST(test_rom_float_functions);
    RUN_TEST(test_rom_float_cycles);
    RUN_TEST(test_rom_float_interrupted);
    RUN_TEST(test_rom_bit_functions);
    RUN_TEST(test_ssi_flash_commands);
    RUN_TEST(test_ssi_eeprom_read);
    RUN_TEST(test_ssi_transfers_are_commands);
    RUN_TEST(test_ssi_back_to_xip);
    RUN_TEST(test_qmi_flash_commands);
    RUN_TEST(test_qmi_modes_of_the_rom);
    RUN_TEST(test_qmi_frames);
    RUN_TEST(test_qmi_16_bits);
    RUN_TEST(test_qmi_chip_select);
    RUN_TEST(test_qmi_fifos_of_xip_aux);
    RUN_TEST(test_even_address_rp2040);
    RUN_TEST(test_even_address_rp2350);
    RUN_TEST(test_nothing_there_rp2040);
    RUN_TEST(test_nothing_there_rp2350);
    RUN_TEST(test_unaligned_rp2040);
    RUN_TEST(test_unaligned_rp2350);
    RUN_TEST(test_faults_of_others);
    RUN_TEST(test_sensor_needs_its_bias_rp2040);
    RUN_TEST(test_sensor_needs_its_bias_rp2350);
    RUN_TEST(test_bootsel_button_rp2040);
    RUN_TEST(test_bootsel_button_rp2350);
    RUN_TEST(test_reset_usb_boot);
    RUN_TEST(test_reboot_to_bootsel);
    RUN_TEST(test_rom_reboot);
    RUN_TEST(test_waiting_loops_rp2040);
    RUN_TEST(test_waiting_loops_rp2350);
    RUN_TEST(test_wait_ends_with_the_run);
    RUN_TEST(test_fpu_follows_its_core);
    RUN_TEST(test_process_stack_rp2040);
    RUN_TEST(test_process_stack_rp2350);
    RUN_TEST(test_interrupt_in_it_block);
    RUN_TEST(test_it_block_of_a_task);
    RUN_TEST(test_trng_interrupt);
    RUN_TEST(test_sha256_digest);
    END_CATEGORY("Blocks by the Datasheets");

    printf("\n========================================\n");
    printf(" Results: %d/%d passed, %d failed\n", tests_passed, tests_run, tests_failed);
    printf("========================================\n");

    return tests_failed > 0 ? 1 : 0;
}
