#include <string.h>
#include <stdio.h>
#include <math.h>
#include <float.h>
#include "rom.h"
#include "emulator.h"
#include "storage.h"
#include "fuse_mount.h"
#include "devtools.h"
#include "clocks.h"

/* ROM image buffer */
uint8_t rom_image[ROM_SIZE];

/*
 * ROM Layout:
 *   0x0010: Magic ('M', 'u', 0x01)
 *   0x0014: 16-bit pointer to function table (0x0100)
 *   0x0016: 16-bit pointer to data table (0x0180)
 *   0x0018: 16-bit pointer to lookup function (0x0201, Thumb bit set)
 *   0x0100: Function table entries [16-bit code, 16-bit func_ptr] ...
 *   0x0180: Data table entries [16-bit code, 16-bit data_ptr] ...
 *   0x0200: Lookup function (Thumb code)
 *   0x0230: End of core 1 (Thumb code)
 *   0x0238: reset_usb_boot
 *   0x0300: memcpy (Thumb code)
 *   0x0320: memset (Thumb code)
 *   0x0340: popcount32
 *   0x0360: clz32
 *   0x0380: ctz32
 *   0x03A0: reverse32
 *   0x03B0: Flash function stubs
 *   0x0400: soft_float_table, its size in words at 0x03FE
 *   0x0500: soft_double_table, its size in words at 0x04FE
 *   0x0800: the functions of soft_float_table
 *   0x0A00: the functions of soft_double_table
 */

/* Helper: write a 16-bit value at a ROM offset (little-endian) */
static void rom_write16(uint32_t offset, uint16_t val) {
    rom_image[offset]     = val & 0xFF;
    rom_image[offset + 1] = (val >> 8) & 0xFF;
}

/* Place Thumb code for the table lookup function at ROM offset 0x0200.
 *
 * rom_table_lookup(uint16_t *table, uint32_t code):
 *   r0 = table pointer, r1 = code to find
 *   Returns function pointer in r0 (or 0 if not found)
 *
 * 0x0200: ldrh r2, [r0, #0]     ; Load entry code
 * 0x0202: cmp  r2, #0           ; End of table?
 * 0x0204: beq  not_found        ; -> 0x0212
 * 0x0206: cmp  r2, r1           ; Match?
 * 0x0208: beq  found            ; -> 0x020E
 * 0x020A: adds r0, #4           ; Next entry
 * 0x020C: b    loop             ; -> 0x0200
 * found:
 * 0x020E: ldrh r0, [r0, #2]     ; Load function pointer
 * 0x0210: bx   lr
 * not_found:
 * 0x0212: movs r0, #0
 * 0x0214: bx   lr
 */
static void rom_place_lookup_fn(void) {
    rom_write16(0x0200, 0x8802);  /* ldrh r2, [r0, #0] */
    rom_write16(0x0202, 0x2A00);  /* cmp r2, #0 */
    rom_write16(0x0204, 0xD005);  /* beq +5 -> 0x0212 */
    rom_write16(0x0206, 0x428A);  /* cmp r2, r1 */
    rom_write16(0x0208, 0xD001);  /* beq +1 -> 0x020E */
    rom_write16(0x020A, 0x3004);  /* adds r0, #4 */
    rom_write16(0x020C, 0xE7F8);  /* b -8 -> 0x0200 */
    rom_write16(0x020E, 0x8840);  /* ldrh r0, [r0, #2] */
    rom_write16(0x0210, 0x4770);  /* bx lr */
    rom_write16(0x0212, 0x2000);  /* movs r0, #0 */
    rom_write16(0x0214, 0x4770);  /* bx lr */
    rom_write16(ROM_CORE1_HANG_RP2350, 0xB672);  /* cpsid i */
    rom_write16(ROM_CORE1_HANG, 0xBF30);         /* wfi */
    rom_write16(ROM_CORE1_HANG + 2, 0xE7FD);     /* b -2 -> the wfi */
}

/* reset_usb_boot at 0x0238, which does not return (rom_intercept). */
#define ROM_RESET_USB_BOOT 0x0238

static void rom_place_usb_boot(void) {
    rom_write16(ROM_RESET_USB_BOOT, 0xE7FE);  /* b . */
}

static int usb_boot_restarts, usb_boot_asked;

void rom_usb_boot_restarts(int on) {
    usb_boot_restarts = on;
    usb_boot_asked = 0;
}

int rom_take_usb_boot(void) {
    int asked = usb_boot_asked;
    usb_boot_asked = 0;
    return asked;
}

/* The chip restarts into the USB bootloader, which waits for a new program:
 * without a host that follows it the running one ends here. */
static void rom_enter_usb_boot(void) {
    semihost_exit_requested = 1;
    semihost_exit_code = 0;
    cpu.r[15] = 0xFFFFFFFF;
}

/* memcpy at 0x0300: r0=dst, r1=src, r2=count (bytes). Returns r0=dst. */
static void rom_place_memcpy(void) {
    rom_write16(0x0300, 0xB510);  /* push {r4, lr} */
    rom_write16(0x0302, 0x0003);  /* lsls r3, r0, #0 (movs r3, r0) */
    rom_write16(0x0304, 0x2A00);  /* cmp r2, #0 */
    rom_write16(0x0306, 0xDD05);  /* ble +5 -> 0x0314 */
    rom_write16(0x0308, 0x780C);  /* ldrb r4, [r1, #0] */
    rom_write16(0x030A, 0x701C);  /* strb r4, [r3, #0] */
    rom_write16(0x030C, 0x3301);  /* adds r3, #1 */
    rom_write16(0x030E, 0x3101);  /* adds r1, #1 */
    rom_write16(0x0310, 0x3A01);  /* subs r2, #1 */
    rom_write16(0x0312, 0xDCF9);  /* bgt -7 -> 0x0308 */
    rom_write16(0x0314, 0xBD10);  /* pop {r4, pc} */
}

/* memset at 0x0320: r0=dst, r1=value, r2=count (bytes). Returns r0=dst. */
static void rom_place_memset(void) {
    rom_write16(0x0320, 0x0003);  /* lsls r3, r0, #0 (movs r3, r0) */
    rom_write16(0x0322, 0x2A00);  /* cmp r2, #0 */
    rom_write16(0x0324, 0xDD03);  /* ble +3 -> 0x032E */
    rom_write16(0x0326, 0x7019);  /* strb r1, [r3, #0] */
    rom_write16(0x0328, 0x3301);  /* adds r3, #1 */
    rom_write16(0x032A, 0x3A01);  /* subs r2, #1 */
    rom_write16(0x032C, 0xDCFB);  /* bgt -5 -> 0x0326 */
    rom_write16(0x032E, 0x4770);  /* bx lr */
}

/* A function that rom_intercept() answers for at its first instruction. The rest
 * of it takes the time of the chip, `cycles` from the first instruction to the
 * return, and lets interrupts in like any other code. */
static void rom_place_function(uint32_t at, uint32_t cycles) {
    rom_write16(at, 0xBF00);                              /* nop: the answer, 4 cycles (cpu_step) */
    if (cycles < 15) {
        for (uint32_t n = 6; n < cycles; n++) rom_write16(at += 2, 0xBF00);  /* nop */
        rom_write16(at + 2, 0x4770);                      /* bx lr */
        return;
    }
    rom_write16(at + 2, 0xB510);                          /* push {r4, lr} */
    rom_write16(at + 4, 0x4C01);                          /* ldr r4, [pc, #4] */
    rom_write16(at + 6, 0x3C01);                          /* subs r4, #1 */
    rom_write16(at + 8, 0xD1FD);                          /* bne -> subs */
    rom_write16(at + 10, 0xBD10);                         /* pop {r4, pc} */
    rom_write16(at + 12, (uint16_t)((cycles - 11) / 3));  /* 3 cycles each, 12 without them */
}

/* Average cycles of the V2 / V3 ROM (datasheet table 165) */
static void rom_place_bit_functions(void) {
    rom_place_function(ROM_POPCOUNT32, 20);
    rom_place_function(ROM_REVERSE32, 22);
    rom_place_function(ROM_CLZ32, 10);
    rom_place_function(ROM_CTZ32, 11);
}

/* Flash function stubs: 'bx lr'. rom_intercept() erases and programs
 * cpu.flash[] and leaves the flash interface as the functions of the chip do;
 * connect_internal_flash has nothing to do. */
static void rom_place_flash_stubs(void) {
    for (uint32_t addr = 0x03B0; addr <= 0x03C4; addr += 4) {
        rom_write16(addr, 0x4770);  /* bx lr */
    }
}

/* The tables that the Pico SDK copies word by word at the start, and their
 * functions with the average cycles of the V2 / V3 ROM (datasheet tables 170 and
 * 171). The two deprecated functions return at once. */
static void rom_place_float_double_tables(void) {
    static const uint16_t cycles[2][ROM_FP_COUNT] = {
        { 71, 74, 58, 71, 0, 0, 63, 40, 39, 39, 38, 55, 53, 54, 52, 587, 577, 653, 577, 524, 789, 25, 667,
          62, 60, 58, 57, 54, 53, 42, 41, 15 },
        { 91, 95, 155, 183, 0, 0, 169, 75, 74, 63, 62, 69, 68, 64, 62, 1617, 1618, 1891, 1718, 804, 428, 39,
          2168, 55, 56, 50, 49, 64, 63, 53, 52, 23 },
    };
    static const uint32_t tables[2] = { ROM_FLOAT_TABLE, ROM_DOUBLE_TABLE };
    static const uint32_t functions[2] = { ROM_FLOAT_FUNCTIONS, ROM_DOUBLE_FUNCTIONS };

    for (int p = 0; p < 2; p++) {
        rom_image[tables[p] - 2] = ROM_FP_COUNT;
        for (uint32_t i = 0; i < ROM_FP_COUNT; i++) {
            uint32_t at = functions[p] + i * ROM_FUNCTION_SIZE;
            rom_write16(tables[p] + i * 4, (uint16_t)(at | 1u));  /* Thumb bit; the upper half is 0 */
            rom_place_function(at, cycles[p][i]);
        }
    }
}

/* Build the function table at 0x0100.
 * Each entry: [16-bit code][16-bit func_ptr with Thumb bit] */
static void rom_build_func_table(void) {
    uint32_t off = 0x0100;

    rom_write16(off, ROM_FUNC_MEMCPY);    rom_write16(off + 2, 0x0301); off += 4;
    rom_write16(off, ROM_FUNC_MEMCPY44);  rom_write16(off + 2, 0x0301); off += 4;
    rom_write16(off, ROM_FUNC_MEMSET);    rom_write16(off + 2, 0x0321); off += 4;
    rom_write16(off, ROM_FUNC_MEMSET4);   rom_write16(off + 2, 0x0321); off += 4;
    rom_write16(off, ROM_FUNC_POPCOUNT32); rom_write16(off + 2, 0x0341); off += 4;
    rom_write16(off, ROM_FUNC_CLZ32);     rom_write16(off + 2, 0x0361); off += 4;
    rom_write16(off, ROM_FUNC_CTZ32);     rom_write16(off + 2, 0x0381); off += 4;
    rom_write16(off, ROM_FUNC_REVERSE32); rom_write16(off + 2, 0x03A1); off += 4;
    rom_write16(off, ROM_FUNC_CONNECT_INTERNAL_FLASH); rom_write16(off + 2, 0x03B1); off += 4;
    rom_write16(off, ROM_FUNC_FLASH_EXIT_XIP);         rom_write16(off + 2, 0x03B5); off += 4;
    rom_write16(off, ROM_FUNC_FLASH_RANGE_ERASE);      rom_write16(off + 2, 0x03B9); off += 4;
    rom_write16(off, ROM_FUNC_FLASH_RANGE_PROGRAM);    rom_write16(off + 2, 0x03BD); off += 4;
    rom_write16(off, ROM_FUNC_FLASH_FLUSH_CACHE);      rom_write16(off + 2, 0x03C1); off += 4;
    rom_write16(off, ROM_FUNC_FLASH_ENTER_CMD_XIP);    rom_write16(off + 2, 0x03C5); off += 4;
    rom_write16(off, ROM_FUNC_RESET_USB_BOOT); rom_write16(off + 2, ROM_RESET_USB_BOOT | 1); off += 4;
    /* End marker */
    rom_write16(off, 0x0000);             rom_write16(off + 2, 0x0000);
}

/* Build data table at 0x0180 with soft_float and soft_double entries */
static void rom_build_data_table(void) {
    uint32_t off = 0x0180;

    rom_write16(off, ROM_DATA_SOFT_FLOAT);  rom_write16(off + 2, ROM_FLOAT_TABLE); off += 4;
    rom_write16(off, ROM_DATA_SOFT_DOUBLE); rom_write16(off + 2, ROM_DOUBLE_TABLE); off += 4;
    /* End marker */
    rom_write16(off, 0x0000);               rom_write16(off + 2, 0x0000);
}

/* Initialize ROM image */
void rom_init(void) {
    memset(rom_image, 0, ROM_SIZE);

    /* 'M', 'u', 1, then the version of the ROM: 3, as in the chips on sale
     * (B2, which CHIP_ID tells). A program takes the functions that version 1
     * does not have only when it reads 2 or more, and with 1 the Pico SDK calls
     * the insides of that ROM by their addresses. */
    rom_image[0x10] = 'M';
    rom_image[0x11] = 'u';
    rom_image[0x12] = 0x01;
    rom_image[0x13] = 0x03;

    /* Pointers at 0x14/0x16/0x18 */
    rom_write16(ROM_FUNC_TABLE_PTR, 0x0100);
    rom_write16(ROM_DATA_TABLE_PTR, 0x0180);
    rom_write16(ROM_LOOKUP_FN_PTR,  0x0201);

    /* Build tables */
    rom_build_func_table();
    rom_build_data_table();

    /* Place Thumb code stubs */
    rom_place_lookup_fn();
    rom_place_usb_boot();
    rom_place_memcpy();
    rom_place_memset();
    rom_place_bit_functions();
    rom_place_flash_stubs();
    rom_place_float_double_tables();

    fprintf(stderr, "[ROM] Initialized function table with 15 entries + float/double tables\n");
}

/* ========================================================================
 * ROM Function Interception
 *
 * Called from cpu_step before executing an instruction at a ROM address.
 * Handles: bit and float/double functions (native C), flash erase/program.
 * Returns 1 if intercepted (caller should skip normal execution).
 * ======================================================================== */

/* ========================================================================
 * Floating Point Library (RP2040 datasheet 2.8.3.2)
 *
 * IEEE formats, rounding to the nearest value; "input denormals are treated as
 * zero, input NaNs are treated as infinities, output denormals are flushed to
 * zero, and output NaNs are rendered as infinities". The datasheet does not give
 * the sign of such an infinity: here it is that of the first operand of a sum,
 * and the product of the signs for a product or a quotient. Both precisions are
 * computed in double: the double result of a basic operation on two floats
 * rounds to the same float as the exact one.
 * ======================================================================== */

/* An argument in r`reg`, or in r`reg` and the next register */
static double fp_argument(int reg, int is_double) {
    if (is_double) {
        const uint64_t infinity = 0x7FF0000000000000ull;
        uint64_t bits = (uint64_t)cpu.r[reg + 1] << 32 | cpu.r[reg];
        double v;
        if ((bits & infinity) == 0 || (bits & infinity) == infinity) bits &= 0xFFF0000000000000ull;
        memcpy(&v, &bits, sizeof(v));
        return v;
    }
    const uint32_t infinity = 0x7F800000u;
    uint32_t bits = cpu.r[reg];
    float v;
    if ((bits & infinity) == 0 || (bits & infinity) == infinity) bits &= 0xFF800000u;
    memcpy(&v, &bits, sizeof(v));
    return v;
}

/* The answer in the same registers; an infinity in place of a NaN has the sign of `sign`. */
static void fp_answer(int reg, double v, double sign, int is_double) {
    if (isnan(v)) v = copysign(INFINITY, sign);
    if (is_double) {
        if (fabs(v) < DBL_MIN) v = copysign(0.0, v);
        uint64_t bits;
        memcpy(&bits, &v, sizeof(bits));
        cpu.r[reg] = (uint32_t)bits;
        cpu.r[reg + 1] = (uint32_t)(bits >> 32);
        return;
    }
    float f = (float)v;
    if (fabsf(f) < FLT_MIN) f = copysignf(0.0f, f);
    memcpy(&cpu.r[reg], &f, sizeof(f));
}

/* v * 2^n as an integer of `width` bits, rounded towards minus infinity and clamped */
static uint64_t fp_to_integer(double v, int32_t n, int width, int is_signed) {
    double x = floor(ldexp(v, n)), top = ldexp(1.0, width - is_signed);
    if (v < 0.0 && x == 0.0) x = -1.0;  /* too small for a double */
    if (x >= top) return UINT64_MAX >> (64 - width + is_signed);
    if (x < (is_signed ? -top : 0.0)) return is_signed ? 1ull << (width - 1) : 0;
    return is_signed ? (uint64_t)(int64_t)x : (uint64_t)x;
}

/* v / 2^n */
static double fp_from_fixed(double v, int32_t n) {
    return ldexp(v, n < -5000 ? 5000 : -n);
}

/* The function at `offset` of the table of its precision */
static int rom_float_function(uint32_t offset, int is_double) {
    const int second = is_double ? 2 : 1;  /* the register of the second argument */
    const double a = fp_argument(0, is_double), b = fp_argument(second, is_double);
    const double product = copysign(1.0, a) * copysign(1.0, b);
    const int32_t n = (int32_t)cpu.r[second];
    const uint32_t low = cpu.r[0];
    const uint64_t wide = (uint64_t)cpu.r[1] << 32 | low;
    const int32_t wide_n = (int32_t)cpu.r[2];

    switch (offset) {
    case ROM_FP_ADD: fp_answer(0, a + b, a, is_double); return 1;
    case ROM_FP_SUB: fp_answer(0, a - b, a, is_double); return 1;
    case ROM_FP_MUL: fp_answer(0, a * b, product, is_double); return 1;
    case ROM_FP_DIV: fp_answer(0, a / b, product, is_double); return 1;
    case ROM_FP_SQRT: fp_answer(0, a < 0.0 ? -INFINITY : sqrt(a), a, is_double); return 1;

    case ROM_FP_TO_INT: cpu.r[0] = (uint32_t)fp_to_integer(a, 0, 32, 1); return 1;
    case ROM_FP_TO_FIX: cpu.r[0] = (uint32_t)fp_to_integer(a, n, 32, 1); return 1;
    case ROM_FP_TO_UINT: cpu.r[0] = (uint32_t)fp_to_integer(a, 0, 32, 0); return 1;
    case ROM_FP_TO_UFIX: cpu.r[0] = (uint32_t)fp_to_integer(a, n, 32, 0); return 1;

    case ROM_FP_FROM_INT: fp_answer(0, (int32_t)low, 0.0, is_double); return 1;
    case ROM_FP_FROM_FIX: fp_answer(0, fp_from_fixed((int32_t)low, (int32_t)cpu.r[1]), 0.0, is_double); return 1;
    case ROM_FP_FROM_UINT: fp_answer(0, low, 0.0, is_double); return 1;
    case ROM_FP_FROM_UFIX: fp_answer(0, fp_from_fixed(low, (int32_t)cpu.r[1]), 0.0, is_double); return 1;

    /* The angle is an exact one in any range; that of the chip ends at 128, 1024 in double. */
    case ROM_FP_COS: fp_answer(0, cos(a), 0.0, is_double); return 1;
    case ROM_FP_SIN:     /* sincosf() of the Pico SDK takes the cosine from r1 after _fsin */
    case ROM_FP_SINCOS:
        fp_answer(0, sin(a), 0.0, is_double);
        fp_answer(second, cos(a), 0.0, is_double);
        return 1;
    case ROM_FP_TAN: fp_answer(0, tan(a), 0.0, is_double); return 1;
    case ROM_FP_EXP: fp_answer(0, exp(a), 0.0, is_double); return 1;
    case ROM_FP_LN: fp_answer(0, a <= 0.0 ? -INFINITY : log(a), 0.0, is_double); return 1;
    case ROM_FP_CMP: cpu.r[0] = a < b ? UINT32_MAX : a > b; return 1;
    case ROM_FP_ATAN2: fp_answer(0, atan2(a, b), 0.0, is_double); return 1;

    /* From 64 bits straight to a float: two roundings would be one too many. */
    case ROM_FP_FROM_INT64:
    case ROM_FP_FROM_FIX64:
        fp_answer(0, fp_from_fixed(is_double ? (double)(int64_t)wide : (double)(float)(int64_t)wide,
                                   offset == ROM_FP_FROM_FIX64 ? wide_n : 0), 0.0, is_double);
        return 1;
    case ROM_FP_FROM_UINT64:
    case ROM_FP_FROM_UFIX64:
        fp_answer(0, fp_from_fixed(is_double ? (double)wide : (double)(float)wide,
                                   offset == ROM_FP_FROM_UFIX64 ? wide_n : 0), 0.0, is_double);
        return 1;

    case ROM_FP_TO_INT64:
    case ROM_FP_TO_FIX64:
    case ROM_FP_TO_UINT64:
    case ROM_FP_TO_UFIX64: {
        const int is_signed = offset <= ROM_FP_TO_FIX64;
        const int is_fixed = offset == ROM_FP_TO_FIX64 || offset == ROM_FP_TO_UFIX64;
        uint64_t bits = fp_to_integer(a, is_fixed ? n : 0, 64, is_signed);
        cpu.r[0] = (uint32_t)bits;
        cpu.r[1] = (uint32_t)(bits >> 32);
        return 1;
    }
    case ROM_FP_TO_OTHER: fp_answer(0, a, a, !is_double); return 1;
    default: return 0;
    }
}

/* The functions of rom_place_function() */
static int rom_function(uint32_t pc) {
    uint32_t v = cpu.r[0];

    if (pc >= ROM_FLOAT_FUNCTIONS && pc < ROM_DOUBLE_FUNCTIONS + ROM_FP_COUNT * ROM_FUNCTION_SIZE) {
        const int is_double = pc >= ROM_DOUBLE_FUNCTIONS;
        const uint32_t at = pc - (is_double ? ROM_DOUBLE_FUNCTIONS : ROM_FLOAT_FUNCTIONS);
        return at % ROM_FUNCTION_SIZE == 0 && rom_float_function(at / ROM_FUNCTION_SIZE * 4u, is_double);
    }
    switch (pc) {
    case ROM_POPCOUNT32: cpu.r[0] = (uint32_t)__builtin_popcount(v); return 1;
    case ROM_CLZ32: cpu.r[0] = v ? (uint32_t)__builtin_clz(v) : 32u; return 1;
    case ROM_CTZ32: cpu.r[0] = v ? (uint32_t)__builtin_ctz(v) : 32u; return 1;
    case ROM_REVERSE32:
        v = (v >> 1 & 0x55555555u) | (v & 0x55555555u) << 1;
        v = (v >> 2 & 0x33333333u) | (v & 0x33333333u) << 2;
        v = (v >> 4 & 0x0F0F0F0Fu) | (v & 0x0F0F0F0Fu) << 4;
        cpu.r[0] = __builtin_bswap32(v);
        return 1;
    default: return 0;
    }
}

static void rom_intercept_flash(uint32_t pc) {
    /* RP2040 XIP is backed by the SC0915's 2 MiB NOR, not the
     * maximum allocation reserved for RP2350. */
    const uint32_t limit = membus_rp2350_mode ? FLASH_SIZE_MAX : FLASH_SIZE_2MB;
    if (pc == ROM_FLASH_RANGE_ERASE_ADDR) {
        uint32_t offs = cpu.r[0];
        uint32_t count = cpu.r[1];
        if (offs < limit && count <= limit - offs &&
            !(offs & 4095u) && !(count & 4095u)) {
            pthread_mutex_lock(&fuse_flash_mutex);
            memset(&cpu.flash[offs], 0xFF, count);
            flash_persist_sync(offs, count);
            pthread_mutex_unlock(&fuse_flash_mutex);
        }
    }

    if (pc == ROM_FLASH_RANGE_PROGRAM_ADDR) {
        uint32_t offs = cpu.r[0];
        uint32_t src = cpu.r[1];
        uint32_t count = cpu.r[2];
        if (offs < limit && count <= limit - offs &&
            !(offs & 255u) && !(count & 255u)) {
            pthread_mutex_lock(&fuse_flash_mutex);
            for (uint32_t i = 0; i < count; i++) {
                /* NOR programming can only clear bits; erase restores ones. */
                cpu.flash[offs + i] &= mem_read8(src + i);
            }
            flash_persist_sync(offs, count);
            pthread_mutex_unlock(&fuse_flash_mutex);
        }
    }
}

int rom_intercept(uint32_t pc) {
    if (rom_function(pc)) {
        cpu.r[15] += 2;  /* on to the time it takes */
        cpu.step_count++;
        return 1;
    }

    /* Flash function interception; the BX LR executes normally */
    if (pc == ROM_FLASH_RANGE_ERASE_ADDR || pc == ROM_FLASH_RANGE_PROGRAM_ADDR) {
        rom_intercept_flash(pc);
        return 0;
    }
    /* What the functions leave in the flash interface */
    if (membus_rp2350_mode) {
        if (pc == ROM_FLASH_EXIT_XIP_ADDR || pc == ROM_FLASH_ENTER_CMD_XIP_ADDR) xip_qmi_select(0, 12);
        if (pc == ROM_FLASH_SELECT_XIP_ADDR) xip_qmi_select(cpu.r[0], cpu.r[1]);
    } else {
        if (pc == ROM_FLASH_EXIT_XIP_ADDR) xip_ssi_serial_mode();
        if (pc == ROM_FLASH_FLUSH_CACHE_ADDR) xip_ssi_release_chip_select();
        if (pc == ROM_FLASH_ENTER_CMD_XIP_ADDR) xip_ssi_command_xip();
    }

    /* RP2350 get_sys_info ('GS') stub at 0x07C8 (new) / 0x0750 (legacy) */
    if (membus_rp2350_mode && (pc == 0x07C8 || pc == 0x0750)) {
        /* r0 = out_addr, r1 = out_words, r2 = flags.
         * Honor the flag mask like silicon: only the requested groups
         * are written (word 0 echoes the request flags). The old stub
         * always wrote all 18 words, so a 9-word CHIP_INFO caller
         * (pico_get_unique_board_id) overran its stack buffer and the
         * derived MAC/board-ID came out as garbage (M33 DHCP DISCOVER
         * chaddr 02:01:23:52:00:01 never matched the OFFER path). */
        uint32_t out_addr = cpu.r[0];
        uint32_t out_words = cpu.r[1];
        uint32_t flags = cpu.r[2];
        uint32_t buf[16];
        uint32_t count = 0;
        buf[count++] = flags;
        if (flags & 0x0001u) {  /* SYS_INFO_CHIP_INFO */
            buf[count++] = 0x00000000; /* package */
            buf[count++] = 0x23500000u | (board_number & 0xFFFFu); /* device_id_lo */
            buf[count++] = 0x00000001; /* device_id_hi */
        }
        if (flags & 0x0002u) buf[count++] = 0x00000B08; /* CRITICAL */
        if (flags & 0x0004u) buf[count++] = 0x01000200; /* CPU_INFO */
        if (flags & 0x0008u) buf[count++] = 0x0000A204; /* FLASH_DEV_INFO */
        if (flags & 0x0010u) {  /* BOOT_RANDOM */
            buf[count++] = 0x2350C0DE;
            buf[count++] = 0x12345678;
            buf[count++] = 0x89ABCDEF;
            buf[count++] = 0x0BADF00D;
        }
        if (flags & 0x0020u) {  /* NONCE */
            buf[count++] = 0x10203040;
            buf[count++] = 0x50607080;
        }
        if (flags & 0x0040u) {  /* BOOT_INFO */
            buf[count++] = 0x00000000;
            buf[count++] = 0x00000000;
            buf[count++] = 0x00000000;
            buf[count++] = 0x00000000;
        }
        /* Cap writes to caller's buffer size to avoid stack corruption */
        if (count > out_words) count = out_words;
        for (uint32_t i = 0; i < count; i++) {
            mem_write32(out_addr + i * 4, buf[i]);
        }
        cpu.r[0] = count; /* return word count */
        cpu.r[15] = cpu.r[14] & ~1u; /* BX LR */
        cpu.step_count++;
        return 1;
    }

    /* RP2350 reboot ('RB') stub at 0x07CA (new) / 0x0752 (legacy): r0 the
     * flags with the type in bits 3:0, r1 the delay in milliseconds
     * (datasheet 5.4.8.24, picoboot_constants.h). */
    if (membus_rp2350_mode && (pc == 0x07CA || pc == 0x0752)) {
        uint32_t type = cpu.r[0] & 0xFu;
        int bootsel = type == 2u && usb_boot_restarts;
        if (type == 0u || type == 4u || bootsel) {  /* 0, 4: the image in flash, after an update or not */
            uint32_t ms = cpu.r[1] < 16777u ? cpu.r[1] : 16777u;
            int no_return = (cpu.r[0] & 0x100u) != 0;
            usb_boot_asked = bootsel;
            watchdog_reboot_in(ms * 1000u);
            cpu.r[0] = 0;
            cpu.r[15] = no_return ? 0x07CEu : cpu.r[14] & ~1u;
            cpu.step_count++;
            return 1;
        }
        /* BOOTSEL and a program in RAM: the running one ends here. */
        rom_enter_usb_boot();
        return 1;
    }

    if (!membus_rp2350_mode && pc == ROM_RESET_USB_BOOT) {
        if (usb_boot_restarts) {
            usb_boot_asked = 1;
            watchdog_reboot_in(0);
        } else rom_enter_usb_boot();
        return 1;
    }

    return 0;
}

/* ========================================================================
 * RP2350 ARM ROM Patch
 *
 * In RP2350/M33 mode, the ROM must use RP2350 format (datasheet table 464):
 * - Header at 0x10: 'M','u',0x02 and the version, 4 for A4 silicon (the RP2040
 *   has 'M','u',0x01 and 3 for B2)
 * - 32-bit pointers at 0x14/0x18/0x1C (vs 16-bit)
 * - 32-bit function table entries (vs 16-bit)
 * - RP2350-specific function codes: get_sys_info ('GS'), reboot ('RB'), and no
 *   memory, bit and float functions: the ROM of the RP2350 has none (5.4.8)
 *
 * Called from M33 init path after rom_init().
 * ======================================================================== */
void rom_patch_rp2350_arm(void) {
    rom_image[0x10] = 'M';
    rom_image[0x11] = 'u';
    rom_image[0x12] = 2;
    rom_image[0x13] = 4;

    /* RP2350 ROM header pointers:
     * 0x14-0x15: 16-bit func table pointer → keep 0x0100 (16-bit entry table
     *            used by rom_data_lookup and direct table walks)
     * 0x16-0x17: 16-bit lookup fn address → 0x0701 (bx target for rom_func_lookup)
     * 0x18-0x19: 16-bit data table pointer → keep 0x0180 */
    rom_image[0x14] = 0x00;
    rom_image[0x15] = 0x01;
    rom_image[0x16] = 0x01;
    rom_image[0x17] = 0x07;
    rom_image[0x18] = 0x80;
    rom_image[0x19] = 0x01;
    rom_image[0x1A] = 0x00;
    rom_image[0x1B] = 0x00;
    rom_image[0x1C] = 0x00;
    rom_image[0x1D] = 0x00;
    rom_image[0x1E] = 0x00;
    rom_image[0x1F] = 0x00;

    /* Place 32-bit entry lookup at 0x0700. r0=requested code, r1=ignored.
     * Uses PC-relative load to get table base from literal at 0x0720. */
    rom_write16(0x0700, 0xB430); /* push {r4, r5} */
    rom_write16(0x0702, 0x4C07); /* ldr r4, [pc, #28]  ; -> 0x0720 */
    rom_write16(0x0704, 0x6825); /* ldr r5, [r4, #0]   ; entry code */
    rom_write16(0x0706, 0x2D00); /* cmp r5, #0 */
    rom_write16(0x0708, 0xD007); /* beq 0x071A          ; not found */
    rom_write16(0x070A, 0x42A8); /* cmp r0, r5          ; match? */
    rom_write16(0x070C, 0xD102); /* bne 0x0714          ; next */
    rom_write16(0x070E, 0x6860); /* ldr r0, [r4, #4]    ; func ptr */
    rom_write16(0x0710, 0xBC30); /* pop {r4, r5} */
    rom_write16(0x0712, 0x4770); /* bx lr */
    rom_write16(0x0714, 0x3408); /* adds r4, #8         ; next entry */
    rom_write16(0x0716, 0xE7F5); /* b 0x0704            ; loop */
    rom_write16(0x0718, 0xBF00); /* nop */
    rom_write16(0x071A, 0x2000); /* movs r0, #0         ; not found */
    rom_write16(0x071C, 0xBC30); /* pop {r4, r5} */
    rom_write16(0x071E, 0x4770); /* bx lr */

    /* Literal: table base at 0x0740 */
    rom_write16(0x0720, 0x0740);
    rom_write16(0x0722, 0x0000);

    /* Place RP2350 function table at 0x0740: entries [code(4)][addr(4)] */
    #define RP2350_ADD_FUNC(off, code, addr) do { \
        rom_write16((off),     (uint16_t)(code)); \
        rom_write16((off)+2,   0x0000);           \
        rom_write16((off)+4,   (uint16_t)(addr)); \
        rom_write16((off)+6,   0x0000);           \
    } while(0)

    uint32_t t = 0x0740;
    RP2350_ADD_FUNC(t, ROM_FUNC_CONNECT_INTERNAL_FLASH, 0x03B1); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_EXIT_XIP,         0x03B5); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_RANGE_ERASE,      0x03B9); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_RANGE_PROGRAM,    0x03BD); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_FLUSH_CACHE,      0x03C1); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_ENTER_CMD_XIP,    0x03C5); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_FLASH_SELECT_XIP, ROM_FLASH_SELECT_XIP_ADDR | 1); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_GET_SYS_INFO,        0x07C9); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_REBOOT,              0x07CB); t += 8;
    RP2350_ADD_FUNC(t, ROM_FUNC_BOOTROM_STATE_RESET, 0x07CD); t += 8;
    /* End marker */
    rom_write16(t,     0x0000); rom_write16(t+2, 0x0000);
    rom_write16(t+4,   0x0000); rom_write16(t+6, 0x0000);
    #undef RP2350_ADD_FUNC

    /* Place stub functions outside table range (C8: was 0x0750/0x0752 inside table) */
    rom_write16(0x07C8, 0x4770);  /* bx lr - get_sys_info */
    rom_write16(0x07CA, 0x4770);  /* bx lr - reboot */
    rom_write16(0x07CC, 0x4770);  /* bx lr - bootrom_state_reset (no-op: no secure state) */
    rom_write16(0x07CE, 0xE7FE);  /* b . - reboot waits for the watchdog */
    rom_write16(ROM_FLASH_SELECT_XIP_ADDR, 0x4770);  /* bx lr - flash_select_xip_read_mode */
}

/* Read from ROM */
uint32_t rom_read32(uint32_t addr) {
    uint32_t off = addr & (ROM_SIZE - 1);
    if (off + 3 >= ROM_SIZE) return 0;
    return rom_image[off] |
           ((uint32_t)rom_image[off + 1] << 8) |
           ((uint32_t)rom_image[off + 2] << 16) |
           ((uint32_t)rom_image[off + 3] << 24);
}

uint16_t rom_read16(uint32_t addr) {
    uint32_t off = addr & (ROM_SIZE - 1);
    if (off + 1 < ROM_SIZE) {
        return rom_image[off] | ((uint16_t)rom_image[off + 1] << 8);
    }
    return 0;
}

uint8_t rom_read8(uint32_t addr) {
    uint32_t off = addr & (ROM_SIZE - 1);
    if (off < ROM_SIZE) {
        return rom_image[off];
    }
    return 0;
}
