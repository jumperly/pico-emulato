#ifndef ROM_H
#define ROM_H

#include <stdint.h>

/* ROM is mapped at 0x00000000, 16KB (matches real RP2040 bootrom size) */
#define ROM_BASE    0x00000000
#define ROM_SIZE    0x4000

/* ROM layout offsets */
#define ROM_MAGIC_OFFSET    0x10    /* 'M', 'u', version */
#define ROM_FUNC_TABLE_PTR  0x14    /* 16-bit pointer to function table */
#define ROM_DATA_TABLE_PTR  0x16    /* 16-bit pointer to data table */
#define ROM_LOOKUP_FN_PTR   0x18    /* 16-bit pointer to lookup function */

/* ROM table code macro (matches SDK) */
#define ROM_TABLE_CODE(c1, c2) ((c1) | ((c2) << 8))

/* Known ROM function codes */
#define ROM_FUNC_MEMCPY     ROM_TABLE_CODE('M', 'C')
#define ROM_FUNC_MEMCPY44   ROM_TABLE_CODE('C', '4')
#define ROM_FUNC_MEMSET     ROM_TABLE_CODE('M', 'S')
#define ROM_FUNC_MEMSET4    ROM_TABLE_CODE('S', '4')
#define ROM_FUNC_POPCOUNT32 ROM_TABLE_CODE('P', '3')
#define ROM_FUNC_CLZ32      ROM_TABLE_CODE('L', '3')
#define ROM_FUNC_CTZ32      ROM_TABLE_CODE('T', '3')
#define ROM_FUNC_REVERSE32  ROM_TABLE_CODE('R', '3')

/* Flash ROM function codes */
#define ROM_FUNC_CONNECT_INTERNAL_FLASH ROM_TABLE_CODE('I', 'F')
#define ROM_FUNC_FLASH_EXIT_XIP         ROM_TABLE_CODE('E', 'X')
#define ROM_FUNC_FLASH_RANGE_ERASE      ROM_TABLE_CODE('R', 'E')
#define ROM_FUNC_FLASH_RANGE_PROGRAM    ROM_TABLE_CODE('R', 'P')
#define ROM_FUNC_FLASH_FLUSH_CACHE      ROM_TABLE_CODE('F', 'C')
#define ROM_FUNC_FLASH_ENTER_CMD_XIP    ROM_TABLE_CODE('C', 'X')

/* RP2040 only: restart into the USB bootloader (datasheet 2.8.3.1.5) */
#define ROM_FUNC_RESET_USB_BOOT         ROM_TABLE_CODE('U', 'B')

/* RP2350-only ROM function codes (RP2350 datasheet § bootrom) */
#define ROM_FUNC_GET_SYS_INFO           ROM_TABLE_CODE('G', 'S')
#define ROM_FUNC_REBOOT                 ROM_TABLE_CODE('R', 'B')
/* bootrom_state_reset(flags): resets bootrom global/per-core state
 * (permissions, callbacks). No secure state exists in emulation → no-op. */
#define ROM_FUNC_BOOTROM_STATE_RESET    ROM_TABLE_CODE('S', 'R')
#define ROM_FUNC_FLASH_SELECT_XIP       ROM_TABLE_CODE('X', 'M')

/* ROM data table codes */
#define ROM_DATA_SOFT_FLOAT  ROM_TABLE_CODE('S', 'F')
#define ROM_DATA_SOFT_DOUBLE ROM_TABLE_CODE('S', 'D')

/* The functions which rom_intercept() answers for, at their first instruction */
#define ROM_POPCOUNT32       0x0340
#define ROM_CLZ32            0x0360
#define ROM_CTZ32            0x0380
#define ROM_REVERSE32        0x03A0

/* The floating point library: a table of 32 functions for each precision, the
 * functions themselves ROM_FUNCTION_SIZE bytes apart in the order of the table */
#define ROM_FLOAT_TABLE      0x0400
#define ROM_DOUBLE_TABLE     0x0500
#define ROM_FLOAT_FUNCTIONS  0x0800
#define ROM_DOUBLE_FUNCTIONS 0x0A00
#define ROM_FUNCTION_SIZE    16u
#define ROM_FP_COUNT         32u

/* Offsets in both tables (RP2040 datasheet, tables 170 and 171) */
enum {
    ROM_FP_ADD = 0x00, ROM_FP_SUB = 0x04, ROM_FP_MUL = 0x08, ROM_FP_DIV = 0x0C,
    /* 0x10 and 0x14 are deprecated */
    ROM_FP_SQRT = 0x18,
    ROM_FP_TO_INT = 0x1C, ROM_FP_TO_FIX = 0x20, ROM_FP_TO_UINT = 0x24, ROM_FP_TO_UFIX = 0x28,
    ROM_FP_FROM_INT = 0x2C, ROM_FP_FROM_FIX = 0x30, ROM_FP_FROM_UINT = 0x34, ROM_FP_FROM_UFIX = 0x38,
    ROM_FP_COS = 0x3C, ROM_FP_SIN = 0x40, ROM_FP_TAN = 0x44, ROM_FP_SINCOS = 0x48,
    ROM_FP_EXP = 0x4C, ROM_FP_LN = 0x50, ROM_FP_CMP = 0x54, ROM_FP_ATAN2 = 0x58,
    ROM_FP_FROM_INT64 = 0x5C, ROM_FP_FROM_FIX64 = 0x60,
    ROM_FP_FROM_UINT64 = 0x64, ROM_FP_FROM_UFIX64 = 0x68,
    ROM_FP_TO_INT64 = 0x6C, ROM_FP_TO_FIX64 = 0x70, ROM_FP_TO_UINT64 = 0x74, ROM_FP_TO_UFIX64 = 0x78,
    ROM_FP_TO_OTHER = 0x7C  /* the other precision */
};

/* Where core 1 goes when its entry point returns: the bootroms of both chips
 * sleep there until the core is reset, the RP2350 with interrupts off
 * (_dead and varm_dead_quiet after core1_launch in their sources). */
#define ROM_CORE1_HANG_RP2350        0x0230
#define ROM_CORE1_HANG               0x0232

/* ROM flash function stub addresses */
#define ROM_FLASH_EXIT_XIP_ADDR      0x03B4
#define ROM_FLASH_RANGE_ERASE_ADDR   0x03B8
#define ROM_FLASH_RANGE_PROGRAM_ADDR 0x03BC
#define ROM_FLASH_FLUSH_CACHE_ADDR   0x03C0
#define ROM_FLASH_ENTER_CMD_XIP_ADDR 0x03C4
#define ROM_FLASH_SELECT_XIP_ADDR    0x07D0  /* RP2350 only */

/* ROM image buffer */
extern uint8_t rom_image[ROM_SIZE];

/* Initialize ROM image with function table and Thumb code stubs */
void rom_init(void);

/* Read from ROM (used by membus) */
uint32_t rom_read32(uint32_t addr);
uint16_t rom_read16(uint32_t addr);
uint8_t  rom_read8(uint32_t addr);

/* ROM function interception: returns 1 if PC was intercepted */
int rom_intercept(uint32_t pc);

/* Patch ROM for RP2350 ARM/M33 mode (call after rom_init in M33 path) */
void rom_patch_rp2350_arm(void);

/* A program asks for the USB bootloader (reset_usb_boot, reboot): on, the chip
 * restarts by its watchdog and the host learns why; off, the emulation ends. */
void rom_usb_boot_restarts(int on);
int rom_take_usb_boot(void);

#endif /* ROM_H */
