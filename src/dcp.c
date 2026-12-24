/* The double-precision coprocessor of the RP2350, p4 (datasheet 3.6.2).
 *
 * It computes with two unpacked numbers, X and Y: a mantissa whose leading one
 * is bit 62, an exponent and the flags sign, zero, infinity and NaN. Every
 * operation is a fixed sequence of instructions (dcp_canned.inc.S of
 * pico-sdk): write the operands; add them, or take the mantissas into the CPU
 * and write back their product, quotient or root; normalise and round; read the
 * packed result. A denormal is zero, on the way in and on the way out.
 *
 * X, Y and the status word are all of the state. The engaged flag in it is set
 * from the first instruction of a sequence until its result is read: the
 * functions of pico-sdk save and restore the registers when they find it set,
 * so that a handler may compute in the middle of a sequence. The writes of the
 * restored mantissas set it too: a second handler may come between them and
 * the write of the status word.
 *
 * The tables behind the first approximations of 1/Y and 1/sqrt(X) are not
 * published. The exact quotient and root stand where the CPU writes back its
 * own, which is what the full sequences give; the short ones (dcp_*_fast_m) may
 * differ from the hardware in the last bit.
 */

#include <math.h>
#include <stdint.h>
#include "emulator.h"
#include "thumb32.h"

#define FLAG_N 0x80000000u
#define FLAG_Z 0x40000000u
#define FLAG_C 0x20000000u
#define FLAG_V 0x10000000u

enum { IS_NAN = 1, IS_INF = 2, IS_ZERO = 4, SIGN = 8 }; /* V C Z N of RXVD */

typedef struct {
    uint64_t m;  /* Q62 */
    int e;       /* with the bias of a double */
    uint32_t f;
} num_t;

/* dcp_ef as REFD reads it: xe in bits 13:0, the status in 22:14, xf in 31:28;
 * ye and yf at the same places of the high word. The order is ours. */
#define EXPONENT    0x00003FFFull
#define SHIFT_AT    14                       /* the alignment that ADD0 has found, 6 bits */
#define GREATER     (1ull << 20)             /* |X| > |Y| */
#define EQUAL       (1ull << 21)
#define ENGAGED     (1ull << 22)
#define OF_X        (EXPONENT | 0xF0000000ull)

#define BIAS        1023
#define WHOLE       (1ull << 52 | 1ull << 32) /* Y of a conversion: its sum with an integer shows it in the low bits */

static num_t get(uint64_t m, uint32_t ef) {
    return (num_t){ m, (int32_t)(ef << 18) >> 18, ef >> 28 };
}
static num_t get_x(void) { return get(cpu.dcp_x, (uint32_t)cpu.dcp_ef); }
static num_t get_y(void) { return get(cpu.dcp_y, (uint32_t)(cpu.dcp_ef >> 32)); }

static void put_x(num_t n) {
    cpu.dcp_x = n.m;
    cpu.dcp_ef = (cpu.dcp_ef & ~OF_X) | ((uint32_t)n.e & EXPONENT) | (uint64_t)n.f << 28;
}
static void put_y(num_t n) {
    cpu.dcp_y = n.m;
    cpu.dcp_ef = (cpu.dcp_ef & ~(OF_X << 32)) | ((uint32_t)n.e & EXPONENT) << 32 | (uint64_t)n.f << 60;
}

static num_t of_double(uint64_t u) {
    uint64_t fraction = u << 12 >> 2;
    num_t n = { 0, (int)(u >> 52 & 0x7FFu), u >> 63 ? SIGN : 0 };
    if (!n.e) n.f |= IS_ZERO;
    else n.m = 1ull << 62 | fraction;
    if (n.e == 0x7FF) n.f |= fraction ? IS_NAN : IS_INF;
    return n;
}

static num_t of_float(uint32_t u) {
    uint64_t e = u >> 23 & 0xFFu;
    if (e) e = e == 0xFF ? 0x7FF : e + BIAS - 127;
    return of_double((uint64_t)(u >> 31) << 63 | e << 52 | (uint64_t)(u & 0x7FFFFFu) << 29);
}

static uint64_t to_double(num_t n) {
    uint64_t sign = (uint64_t)(n.f & SIGN) << 60;
    if (n.f & IS_NAN) return 0x7FFull << 52 | 1ull << 51;
    if (n.f & IS_INF || (n.e >= 0x7FF && !(n.f & IS_ZERO))) return sign | 0x7FFull << 52;
    if (n.f & IS_ZERO || !n.m || n.e <= 0) return sign;
    return sign | (uint64_t)n.e << 52 | (n.m >> 10 & ((1ull << 52) - 1));
}

static uint32_t to_float(num_t n) {
    uint32_t sign = (n.f & SIGN) << 28;
    int e = n.e - BIAS + 127;
    if (n.f & IS_NAN) return 0x7FC00000u;
    if (n.f & IS_INF || (e >= 0xFF && !(n.f & IS_ZERO))) return sign | 0x7F800000u;
    if (n.f & IS_ZERO || !n.m || e <= 0) return sign;
    return sign | (uint32_t)e << 23 | (uint32_t)(n.m >> 39 & 0x7FFFFFu);
}

/* ADD0 */
static void compare(void) {
    num_t x = get_x(), y = get_y();
    int greater = x.e != y.e ? x.e > y.e : x.m > y.m, apart = x.e > y.e ? x.e - y.e : y.e - x.e;
    cpu.dcp_ef &= ~(0x3Full << SHIFT_AT | GREATER | EQUAL);
    cpu.dcp_ef |= (uint64_t)(apart > 63 ? 63 : apart) << SHIFT_AT;
    if (x.e == y.e && x.m == y.m) cpu.dcp_ef |= EQUAL;
    else if (greater) cpu.dcp_ef |= GREATER;
}

/* ADD1, SUB1. Bit 0 keeps that something was shifted out below it. */
static void add(int subtract) {
    num_t x = get_x(), y = get_y();
    int y_leads = !(cpu.dcp_ef & (GREATER | EQUAL));
    uint32_t shift = cpu.dcp_ef >> SHIFT_AT & 0x3Fu;
    uint64_t much = y_leads ? y.m : x.m, little = y_leads ? x.m : y.m;
    little = little >> shift | ((little & ((1ull << shift) - 1)) != 0);
    x.m = ((x.f ^ y.f) & SIGN) == (subtract ? SIGN : 0u) ? much + little : much - little;
    if (y_leads) x.e = y.e;
    put_x(x);
}

/* The leading one goes to bit 62, then the bits below `unit` are rounded:
 * towards zero, away from it or to nearest, ties to even. */
enum { TO_NEAREST, DOWN, UP };
static void normalise(num_t *x) {
    if (!x->m) return;
    int up = __builtin_clzll(x->m) - 1;
    if (up < 0) x->m = x->m >> 1 | (x->m & 1);
    else x->m <<= up;
    x->e -= up;
}
static void round_at(num_t *x, int unit_at, int way) {
    if (unit_at <= 0 || unit_at > 62) return;
    uint64_t unit = 1ull << unit_at, rest = x->m & (unit - 1);
    x->m -= rest;
    if (way == TO_NEAREST ? rest + ((x->m & unit) != 0) > unit >> 1 : way == UP && rest) x->m += unit;
    if (x->m >> 63) { x->m >>= 1; x->e++; }
}

/* WXMO, WXFM; WXDD, WXFD; WXDQ, WXFQ: the mantissa the CPU has made. */
static void product(uint64_t m) {
    num_t x = get_x(), y = get_y();
    put_x((num_t){ m, x.e + y.e - BIAS + 2, x.f ^ (y.f & SIGN) });
}
static void quotient(void) {
    num_t x = get_x(), y = get_y();
    if (x.m && y.m) x.m = (uint64_t)((double)(x.m >> 10) / (double)(y.m >> 10) * 0x1p62);
    put_x((num_t){ x.m, x.e - y.e + BIAS, x.f ^ (y.f & SIGN) });
}
static void root(void) { cpu.dcp_x = (uint64_t)(sqrt((double)cpu.dcp_x * 0x1p-62) * 0x1p62); }
static void prepare_root(void) { /* SQR0 */
    num_t x = get_x();
    int odd = (x.e - BIAS) & 1;
    x.m <<= odd;
    x.e = (x.e - BIAS - odd) / 2 + BIAS;
    put_x(x);
}

/* X as the result of an operation, with its sign and its special values. */
enum { SUM, DIFFERENCE, PRODUCT, QUOTIENT, ROOT, NUMBER };
static num_t result(uint32_t op) {
    num_t x = get_x(), y = get_y();
    uint32_t any = x.f | y.f, both = x.f & y.f, kind;
    uint32_t sign = x.f & SIGN, other = (y.f ^ (op == DIFFERENCE ? SIGN : 0u)) & SIGN;
    switch (op) {
    case SUM:
    case DIFFERENCE:
        kind = any & IS_NAN || (both & IS_INF && sign != other) ? IS_NAN : any & IS_INF ? IS_INF : x.m ? 0 : IS_ZERO;
        if (kind == IS_ZERO) sign &= other;
        else if (kind ? !(x.f & IS_INF) : !(cpu.dcp_ef & (GREATER | EQUAL))) sign = other;
        break;
    case PRODUCT:
        kind = any & IS_NAN || (any & IS_INF && any & IS_ZERO) ? IS_NAN : any & (IS_INF | IS_ZERO);
        break;
    case QUOTIENT:
        kind = any & IS_NAN || both & (IS_INF | IS_ZERO) ? IS_NAN
             : x.f & IS_INF || y.f & IS_ZERO ? IS_INF : any & (IS_INF | IS_ZERO) ? IS_ZERO : 0;
        break;
    case ROOT:
        kind = x.f & IS_NAN || (sign && !(x.f & IS_ZERO)) ? IS_NAN : x.f & (IS_INF | IS_ZERO);
        break;
    default:
        kind = x.f & ~SIGN;
    }
    x.f = kind | sign;
    return x;
}

/* RDIC, RDUC: X holds an operand plus WHOLE. Out of range gives the nearest
 * integer there is. */
static uint32_t to_integer(int64_t least, int64_t most) {
    num_t x = get_x();
    int down = BIAS + 62 - x.e;
    int64_t v = 0;
    if (x.f & IS_INF || (!(x.f & (IS_NAN | IS_ZERO)) && down < 0)) {
        v = x.f & SIGN ? least : most;
    } else if (!(x.f & (IS_NAN | IS_ZERO))) {
        v = down > 63 ? 0 : (int64_t)(x.m >> down);
        if (x.f & SIGN && cpu.dcp_ef & GREATER) v = -v;
        v -= (int64_t)WHOLE;
    }
    return (uint32_t)(v < least ? least : v > most ? most : v);
}

/* RCMP, PCMP: N engaged, Z equal, C not less, V not ordered. */
static uint32_t flags(void) {
    num_t x = get_x(), y = get_y();
    uint32_t engaged = cpu.dcp_ef & ENGAGED ? FLAG_N : 0;
    if ((x.f | y.f) & IS_NAN) return engaged | FLAG_V;
    if (x.f & y.f & IS_ZERO || (cpu.dcp_ef & EQUAL && !((x.f ^ y.f) & SIGN))) return engaged | FLAG_Z | FLAG_C;
    int less = (x.f ^ y.f) & SIGN ? (x.f & SIGN) != 0 : !(cpu.dcp_ef & GREATER) == !(x.f & SIGN);
    return engaged | (less ? 0 : FLAG_C);
}

static uint32_t reciprocal(uint32_t y) { /* Q30 to Q32 */
    uint64_t r = y ? (1ull << 62) / y : UINT32_MAX;
    return r > UINT32_MAX ? UINT32_MAX : (uint32_t)r;
}
static uint32_t reciprocal_root(uint32_t x) {
    double r = x ? 0x1p47 / sqrt(x) : 0x1p32;
    return r >= 0x1p32 ? UINT32_MAX : (uint32_t)r;
}

static int write_pair(uint32_t op, uint32_t crm, uint32_t lo, uint32_t hi) {
    uint64_t v = (uint64_t)hi << 32 | lo;
    switch (op << 4 | crm) {
    case 0x00: cpu.dcp_x = v; break;                                        /* WXMD */
    case 0x01: cpu.dcp_y = v; break;                                        /* WYMD */
    case 0x02: cpu.dcp_ef = v; return 1;                                    /* WEFD */
    case 0x10: put_x(of_double(v)); break;                                  /* WXUP */
    case 0x11: put_y(of_double(v)); break;                                  /* WYUP */
    case 0x12: put_x(of_float(lo)); put_y(of_float(hi)); break;             /* WXYU */
    case 0x20: cpu.dcp_x = v != 0; break;                                   /* WXMS */
    case 0x30: product(v | (cpu.dcp_x & 1)); break;                         /* WXMO */
    case 0x40: case 0xB0: quotient(); break;                                /* WXDD, WXFD */
    case 0x50: case 0xC0: root(); break;                                    /* WXDQ, WXFQ */
    case 0x60: put_x((num_t){ (WHOLE + lo) << 10, BIAS + 52, 0 }); break;   /* WXUC */
    case 0x70: put_x((num_t){ (WHOLE + (uint64_t)(int64_t)(int32_t)lo) << 10, BIAS + 52, 0 }); break; /* WXIC */
    case 0x80: put_x(of_double(v)); break;                                  /* WXDC */
    case 0x92: put_x(of_float(lo)); break;                                  /* WXFC */
    case 0xA0: product(v); break;                                           /* WXFM */
    default: return 0;
    }
    if (op >= 6 && op <= 9) put_y((num_t){ WHOLE << 10, BIAS + 52, 0 });
    cpu.dcp_ef |= ENGAGED;
    return 1;
}

static int operate(uint32_t op, uint32_t crm, uint32_t op2) {
    num_t x = get_x();
    switch (op << 8 | crm << 4 | op2) {
    case 0x000: cpu.dcp_x = cpu.dcp_y = cpu.dcp_ef = 0; return 1;           /* INIT */
    case 0x010: compare(); break;                                           /* ADD0 */
    case 0x110: add(0); break;                                              /* ADD1 */
    case 0x111: add(1); break;                                              /* SUB1 */
    case 0x210: prepare_root(); break;                                      /* SQR0 */
    default:
        if (op != 8) return 0;
        normalise(&x);
        switch (crm << 4 | op2) {
        case 0x20: break;                                                   /* NORM */
        case 0x21: round_at(&x, 39, TO_NEAREST); break;                     /* NRDF */
        case 0x01: round_at(&x, 10, TO_NEAREST); break;                     /* NRDD */
        case 0x02: round_at(&x, BIAS + 62 - x.e, x.f & SIGN ? UP : DOWN); break; /* NTDC: of the operand towards zero */
        case 0x03: round_at(&x, BIAS + 62 - x.e, TO_NEAREST); break;        /* NRDC */
        default: return 0;
        }
        put_x(x);
    }
    cpu.dcp_ef |= ENGAGED;
    return 1;
}

/* A read ends the sequence, one with `peek` or of a mantissa does not. */
static int read_pair(uint32_t op, uint32_t crm, int peek, uint64_t *v) {
    uint32_t xh = (uint32_t)(cpu.dcp_x >> 32), yh = (uint32_t)(cpu.dcp_y >> 32);
    int last = 0;
    switch (crm) {
    case 0:                                                                 /* RDDA S M D Q G */
        if (!(op & 1) || op > 11) return 0;
        *v = to_double(result(op >> 1));
        last = 1;
        break;
    case 1:
        if (op == 1) *v = (uint64_t)yh << 32 | xh;                          /* RXYH */
        else if (op == 2) *v = (uint64_t)yh << 32 | reciprocal(yh);         /* RYMR */
        else if (op == 4) *v = (uint64_t)xh << 32 | reciprocal_root(xh);    /* RXMQ */
        else return 0;
        break;
    case 4: *v = cpu.dcp_x >> op; break;                                    /* RXMS */
    case 5: *v = cpu.dcp_y >> op; break;                                    /* RYMS */
    case 8: case 9: case 10:                                                /* RXMD, RYMD, REFD */
        if (op) return 0;
        *v = crm == 8 ? cpu.dcp_x : crm == 9 ? cpu.dcp_y : cpu.dcp_ef;
        if (crm == 9 && !peek) cpu.dcp_ef &= ~ENGAGED;
        return 1;
    default: return 0;
    }
    if (!peek) cpu.dcp_ef = last ? cpu.dcp_ef & ~ENGAGED : cpu.dcp_ef | ENGAGED;
    return 1;
}

static int read_one(uint32_t crm, uint32_t op2, int peek, uint32_t *v) {
    switch (crm << 4 | op2) {
    case 0x00: *v = get_x().f << 28 | 1u; break;                            /* RXVD: xf and the version */
    case 0x01: *v = flags(); break;                                         /* RCMP */
    case 0x30: *v = to_integer(INT32_MIN, INT32_MAX); break;                /* RDIC */
    case 0x31: *v = to_integer(0, UINT32_MAX); break;                       /* RDUC */
    default:
        if (crm != 2 || op2 > 5) return 0;
        *v = to_float(result(op2));                                         /* RDFA S M D Q G */
    }
    if (!peek) cpu.dcp_ef &= ~ENGAGED;
    return 1;
}

/* An instruction of p4: MCRR, CDP, MRRC, MRC and the peeks MRRC2, MRC2.
 * Returns 0 when it is none. */
int dcp_step(uint16_t upper, uint16_t lower) {
    if ((lower & 0x0F00) != 0x0400) return 0;
    uint32_t crm = lower & 0xFu, rt = lower >> 12, rt2 = upper & 0xFu, op = lower >> 4 & 0xFu;
    int peek = (upper & 0x1000) != 0;
    switch (upper & 0xEFF0) {
    case 0xEC40:
        return !peek && write_pair(op, crm, cpu.r[rt], cpu.r[rt2]);
    case 0xEC50: {
        uint64_t v;
        if (!read_pair(op, crm, peek, &v)) return 0;
        if (rt != 15) cpu.r[rt] = (uint32_t)v;
        if (rt2 != 15) cpu.r[rt2] = (uint32_t)(v >> 32);
        return 1;
    }
    default: break;
    }
    if ((upper & 0xEF0F) != 0xEE00) return 0;
    uint32_t op1 = upper >> 4 & 0xFu, op2 = op >> 1;
    if (!(lower & 0x10)) return !peek && !rt && operate(op1, crm, op2);
    uint32_t v;
    if (op1 != 1 || !read_one(crm, op2, peek, &v)) return 0;
    if (rt == 15) cpu.xpsr = (cpu.xpsr & ~0xF0000000u) | (v & 0xF0000000u);
    else cpu.r[rt] = v;
    return 1;
}
