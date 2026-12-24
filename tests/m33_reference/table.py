# python3 table.py tests | rows : a small table of the reference for the native tests of the emulator.
# "tests" writes tests.bin (the records of driver.c), "rows" turns ref.bin into C rows.
# Integer rows: Rn r1, Rm r2, Ra / RdLo r3, Rd / RdHi r4, flags APSR. FP rows: Sn s2, Sm s5, a APSR,
# Sd s8, flags FPSCR without the cumulative exception flags.
import random
import struct
import subprocess
import re
import sys

R = random.Random(33)


def F(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


# fmt: off
INT = [
    0, 1, 0x7FFF, 0x8000, 0x7FFFFFFF, 0x80000000, 0xFFFFFFFF, 0x80008000, 0x7FFF8000, 0x01FF80FE,
    0x12345678, 0xDEADBEEF, 0x00FF00FF,
]
# fmt: on
# fmt: off
FLT = [F(x) for x in (
    0.0, -0.0, 1.0, 1.5, -2.5, 0.1, 3.14159274, -100.5, 65535.5, 1e10, -1e30, 1e-10, 0.49999997,
)] + [
    0x7F800000, 0xFF800000, 0x7FC12345, 0xFF812345, 1, 0x7F7FFFFF, 0x3C007C00,
]
# fmt: on
I, V = [], []


def reg(u, l):
    return I.append((u, l))


for op in (0, 1, 2, 4, 5, 6):
    for k in range(8):
        if k & 3 != 3:
            reg(0xFA80 | op << 4 | 1, 0xF402 | k << 4)
for k in range(4):
    reg(0xFA81, 0xF482 | k << 4)
    reg(0xFA92, 0xF482 | k << 4)
reg(0xFAA1, 0xF482)
reg(0xFAB2, 0xF482)
for op in range(6):
    reg(0xFA00 | op << 4 | 1, 0xF492)
    reg(0xFA0F | op << 4, 0xF4A2)
for op in range(8):
    reg(0xFA00 | op << 4 | 1, 0xF402)
for op, n in ((0, 2), (1, 4), (2, 2), (3, 2), (4, 2), (5, 2), (6, 2), (7, 1)):
    for k in range(n):
        reg(0xFB00 | op << 4 | 1, 0x3402 | k << 4)
        if op != 6 and (op or not k):
            reg(0xFB00 | op << 4 | 1, 0xF402 | k << 4)
for op, l in (
    (0, 0),
    (2, 0),
    (4, 0),
    (4, 8),
    (4, 9),
    (4, 10),
    (4, 11),
    (4, 12),
    (4, 13),
    (5, 12),
    (5, 13),
    (6, 0),
    (6, 6),
):
    reg(0xFB80 | op << 4 | 1, 0x3402 | l << 4)
reg(0xFB91, 0xF4F2)
reg(0xFBB1, 0xF4F2)
for l in (0x5442, 0x0402, 0x5462, 0x0422):
    reg(0xEAC1, l)
for u, l in (
    (0xF321, 0x0407),
    (0xF3A1, 0x0409),
    (0xF301, 0x1487),
    (0xF321, 0x1487),
    (0xF381, 0x1487),
    (0xF3A1, 0x1487),
    (0xF011, 0x04FF),
    (0xF011, 0x4400),
    (0xF031, 0x24FF),
    (0xF051, 0x04FF),
):
    reg(u, l)


def fp(u, l):
    return V.append((u, l))


D, N, M = 0x4000, 1, 0x20 | 2  # s8, s2, s5
for op in range(8):
    if op & 3 == 3 and op & 4:
        continue
    for k in (0, 0x40):
        if op == 4 and k:
            continue
        fp(0xEE00 | (op & 4) << 5 | (op & 3) << 4 | N, D | 0xA00 | k | M)
for o in range(14):
    for k in (0x40, 0xC0):
        if o == 9 or (o == 7 and k == 0xC0):
            continue
        fp(
            0xEEB0 | o,
            (
                D | 0xA00 | k | (M if o != 5 else 0)
                if o < 8 or o in (8, 12, 13)
                else D | 0xA00 | k | (0x24 if k == 0xC0 else 0x02)
            ),
        )
for o in (14, 15):
    fp(0xEEB0 | o, D | 0xA40 | 0x02)
    fp(0xEEB0 | o, D | 0xAC0 | 0x24)
for u in (0xFE01, 0xFE11, 0xFE21, 0xFE31):
    fp(u, D | 0xA00 | M)
fp(0xFE81, D | 0xA00 | M)
fp(0xFE81, D | 0xA40 | M)
for r in range(4):
    fp(0xFEB8 | r, D | 0xA40 | M)
    fp(0xFEBC | r, D | 0xA40 | M)
    fp(0xFEBC | r, D | 0xAC0 | M)
ROWS = [(0, u, l, k) for u, l in I for k in range(3)] + [
    (1, u, l, k) for u, l in V for k in range(3)
]
if sys.argv[1] == "tests":
    out = open("tests.bin", "wb")
    for f, u, l, k in ROWS:
        r = [0] * 13
        s = [0] * 32
        apsr = R.getrandbits(5) << 27 | R.getrandbits(4) << 16
        fps = 0
        r[1], r[2], r[3], r[4] = (
            R.choice(INT) if R.random() < 0.7 else R.getrandbits(32) for _ in range(4)
        )
        if (u & 0xFF80, l & 0xF0F0) == (0xFA00, 0xF000):
            r[2] = R.choice([0, 1, 31, 32, 33, 0x108])
        s[2], s[5], s[8] = (
            R.choice(FLT) if R.random() < 0.7 else F(R.uniform(-1e4, 1e4)) for _ in range(3)
        )
        if f and k == 0:
            s[2], s[5], s[8] = F(1.5), F(-2.75), F(100.25)
        if f and u & 0xFFBE in (0xEEB6,):
            fps = R.getrandbits(2) << 22
        out.write(
            struct.pack(
                "<4H2I32I2I13II64I",
                u,
                l,
                0xBF00,
                0xBF00,
                15 | 1 << 8 | 4 << 12,
                0,
                *s,
                apsr,
                fps,
                *r,
                0,
                *([0] * 64),
            )
        )
    print(len(ROWS), "rows")
else:
    open("c.bin", "wb").write(b"".join(struct.pack("<2H", u, l) for _, u, l, _ in ROWS))
    dis = subprocess.run(
        [
            "arm-none-eabi-objdump",
            "-D",
            "-b",
            "binary",
            "-m",
            "arm",
            "-M",
            "force-thumb,reg-names-raw",
            "-EL",
            "c.bin",
        ],
        capture_output=True,
        text=True,
    ).stdout
    text = {
        int(m.group(1), 16): " ".join(m.group(2).split())
        for m in re.finditer(r"^\s*([0-9a-f]+):\t[0-9a-f ]+\t([^@;\n]*)", dis, re.M)
    }
    T, A = open("tests.bin", "rb").read(), open("ref.bin", "rb").read()
    old = None
    for i, (f, u, l, k) in enumerate(ROWS):
        t, a = struct.unpack_from("<116I", T, 464 * i), struct.unpack_from("<112I", A, 448 * i)
        assert a[0] == 0, (hex(u), hex(l), text[4 * i])
        if text[4 * i] != old:
            old = text[4 * i]
            print(f"    /* {old} */")
        # n, m, a, d, flags, then d, a and the flags after it
        if f:
            row = (
                t[4 + 2],
                t[4 + 5],
                t[36],
                t[4 + 8],
                t[37],
                a[1 + 8],
                a[33] & 0xF80F0000,
                a[34] & 0xFFFFFF60,
            )
        else:
            row = (
                t[38 + 1],
                t[38 + 2],
                t[38 + 3],
                t[38 + 4],
                t[36],
                a[35 + 4],
                a[35 + 3],
                a[33] & 0xF80F0000,
            )
        print(f"    {{ {f}, 0x{u:04X}, 0x{l:04X}, " + ", ".join(f"0x{v:08X}" for v in row) + " },")
