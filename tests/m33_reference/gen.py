# python3 gen.py <seed> <per class> [classes]: random instructions of the M33 with random operands,
# tests.bin and tests.txt (their disassembly) in the current folder. See README.md.
import random
import struct
import subprocess
import sys
import re

seed, per = int(sys.argv[1]), int(sys.argv[2])
only = set(sys.argv[3].split(",")) if len(sys.argv) > 3 else None
R = random.Random(seed)
# fmt: off
INTS = [
    0, 1, 2, 3, 4, 5, 7, 8, 9, 15, 16, 17, 24, 30, 31, 32, 33, 40, 63, 64, 65, 127, 128, 200, 255,
    256, 0x7FFF, 0x8000, 0x8001, 0xFFFF, 0x10000, 0x7FFFFFFF, 0x7FFFFFFE, 0x80000000, 0x80000001,
    0xFFFFFFFF, 0xFFFFFFFE, 0xFFFFFF80, 0xFFFF8000, 0x55555555, 0xAAAAAAAA, 0x12345678, 0x00FF00FF,
    0x80008000, 0x7FFF7FFF, 0x7FFF8000, 0x01010101, 0xDEADBEEF, 0x3FFFFFFF, 0x40000000, 0xC0000000,
    1000000, 0xFFF0BDC0,
]
# fmt: on


def f2b(x):
    return struct.unpack("<I", struct.pack("<f", x))[0]


# fmt: off
FL = [f2b(x) for x in (
    0.0, -0.0, 1.0, -1.0, 0.5, -0.5, 1.5, 2.5, -2.5, 3.5, 0.25, 0.1, 1 / 3, 3.14159274, 2.71828,
    10.0, 100.5, -100.5, 1e10, -1e10, 1e-10, 1e30, 1e38, -3e38, 2147483648.0, -2147483648.0,
    2147483520.0, 4294967296.0, 4294967040.0, 65535.5, -32768.5, 32767.5, 0.49999997, -0.49999997,
    8388607.5, 16777216.0, 255.0, 4096.0, 0.000805664,
)] + [
    0x7F800000, 0xFF800000, 0x7FC00000, 0xFFC00000, 0x7FC12345, 0xFFD54321, 0x7F812345, 0xFFA00001,
    1, 0x80000001, 0x007FFFFF, 0x00800000, 0x7F7FFFFF, 0x3C003C00, 0x7C00FC00, 0x7E017D01,
    0x00010400, 0x33333333,
]
# fmt: on


def rint():
    return R.choice(INTS) if R.random() < 0.6 else R.getrandbits(32)


def rflt():
    return (
        R.choice(FL)
        if R.random() < 0.7
        else (R.getrandbits(32) if R.random() < 0.5 else f2b(R.uniform(-1e5, 1e5)))
    )


g = R.getrandbits
C = []  # (class, halfwords, base register, index register, instructions)


def add(cls, hw, base=15, index=None, steps=1):
    C.append((cls, list(hw), base, index, steps))


def r12():
    return R.randrange(13)


def classes():
    for _ in range(per):
        if want("dpmod"):
            add(
                "dpmod",
                (
                    0xF000 | g(1) << 10 | g(4) << 5 | g(1) << 4 | r12(),
                    g(3) << 12 | r12() << 8 | g(8),
                ),
            )
        if want("dpplain"):
            add(
                "dpplain", (0xF200 | g(1) << 10 | g(5) << 4 | r12(), g(3) << 12 | r12() << 8 | g(8))
            )
        if want("dpshift"):
            add(
                "dpshift",
                (
                    0xEA00 | g(4) << 5 | g(1) << 4 | r12(),
                    g(3) << 12 | r12() << 8 | g(4) << 4 | r12(),
                ),
            )
        if want("dpreg"):
            add(
                "dpreg",
                (
                    0xFA00 | g(4) << 4 | R.choice([r12(), r12(), 15]),
                    0xF000 | r12() << 8 | g(4) << 4 | r12(),
                ),
            )
        if want("mul"):
            add(
                "mul",
                (
                    0xFB00 | g(3) << 4 | r12(),
                    R.choice([r12(), r12(), 15]) << 12 | r12() << 8 | g(4) << 4 | r12(),
                ),
            )
        if want("mull"):
            add(
                "mull",
                (
                    0xFB80 | g(3) << 4 | r12(),
                    R.choice([r12(), r12(), 15]) << 12
                    | r12() << 8
                    | R.choice([0, 15, g(4)]) << 4
                    | r12(),
                ),
            )
        if want("mode"):
            add("mode", (0xF380 | g(4) << 4 | r12(), g(3) << 12 | r12() << 8 | g(8)))
    for _ in range(per * 3):
        if want("vfp"):
            add("vfp", (0xEE00 | g(8), g(4) << 12 | 0xA00 | g(3) << 5 | g(4)))
        if want("vfpother"):
            add("vfpother", (0xEEB0 | g(1) << 6 | g(4), g(4) << 12 | 0xA00 | g(3) << 5 | g(4)))
        if want("vfpfe"):
            add("vfpfe", (0xFE00 | g(8), g(4) << 12 | 0xA00 | g(3) << 5 | g(4)))
    for _ in range(per):
        if want("vmov"):
            add("vmov", (0xEE00 | g(1) << 4 | g(4), r12() << 12 | 0xA10 | g(1) << 7))
            add("vmov", (0xEE00 | g(2) << 4 | g(4), r12() << 12 | 0xB10 | g(1) << 7))
            add(
                "vmov",
                (0xEC40 | g(1) << 4 | r12(), r12() << 12 | 0xA10 | g(1) << 8 | g(1) << 5 | g(4)),
            )
            add("vmov", (0xEEE1 | g(1) << 4, r12() << 12 | 0xA10))
        if want("mem"):
            b = r12()
            i = r12()
            s = g(1)
            sz = R.randrange(3)
            L = g(1)
            add("mem", (0xF880 | s << 8 | sz << 5 | L << 4 | b, r12() << 12 | R.randrange(0x7D)), b)
            add(
                "mem",
                (
                    0xF800 | s << 8 | sz << 5 | L << 4 | b,
                    r12() << 12 | 0x800 | R.choice([4, 2, 1, 3, 5, 6, 7]) << 8 | R.randrange(0x7D),
                ),
                b,
            )
            add("mem", (0xF800 | s << 8 | sz << 5 | L << 4 | b, r12() << 12 | g(2) << 4 | i), b, i)
            P, W = R.choice([(1, 0), (1, 1), (0, 1)])
            add(
                "mem",
                (
                    0xE840 | P << 8 | g(1) << 7 | W << 5 | g(1) << 4 | b,
                    r12() << 12 | r12() << 8 | R.randrange(0x1F),
                ),
                b,
            )
            lst = g(13) & ~(1 << b)
            if bin(lst).count("1") >= 2:
                add("mem", (0xE800 | R.choice([0x80, 0x100]) | g(1) << 5 | g(1) << 4 | b, lst), b)
            sz = g(1)
            U = g(1)
            add(
                "mem",
                (
                    0xED00 | U << 7 | (0 if sz else g(1) << 6) | g(1) << 4 | b,
                    g(4) << 12 | 0xA00 | sz << 8 | R.randrange(0x1E),
                ),
                b,
            )
            n = R.randrange(1, 9)
            vd = R.randrange(0, 16 - n)
            for p, u, w in [R.choice([(0, 1, 0), (0, 1, 1), (1, 0, 1)])]:
                add(
                    "mem",
                    (0xEC00 | p << 8 | u << 7 | w << 5 | g(1) << 4 | b, vd << 12 | 0xB00 | 2 * n),
                    b,
                )
                n = R.randrange(1, 14)
                s0 = R.randrange(0, 32 - n)
                add(
                    "mem",
                    (
                        0xEC00 | p << 8 | u << 7 | (s0 & 1) << 6 | w << 5 | g(1) << 4 | b,
                        (s0 >> 1) << 12 | 0xA00 | n,
                    ),
                    b,
                )
        if want("mem16"):
            op = R.randrange(0x5000, 0x9000)
            b = (op >> 3) & 7
            add("mem16", (op,), b, (op >> 6) & 7 if op < 0x6000 else None)
            b = g(3)
            lst = g(8) & ~(1 << b)
            if lst:
                add("mem16", (0xC000 | g(1) << 11 | b << 8 | lst,), b)
    if want("op16"):
        for op in (
            list(range(0, 0x4700)) + list(range(0xB200, 0xB300)) + list(range(0xBA00, 0xBB00))
        ):
            add("op16", (op,))
    if want("it"):
        for _ in range(per * 3):
            add("it", (0xBF08 | R.randrange(14) << 4, R.randrange(0, 0x4700)), steps=2)
        for _ in range(per * 3):
            n = R.choice([2, 3])
            mask = (g(n - 1) << 1 | 1) << (4 - n)
            add(
                "it",
                [0xBF00 | R.randrange(14) << 4 | mask] + [R.randrange(0, 0x4700) for _ in range(n)],
                steps=n + 1,
            )
        for _ in range(per):
            add(
                "it",
                (
                    0xBF08 | R.randrange(14) << 4,
                    0xEA00 | g(4) << 5 | g(1) << 4 | r12(),
                    g(3) << 12 | r12() << 8 | g(4) << 4 | r12(),
                ),
                steps=2,
            )
            add(
                "it",
                (
                    0xBF08 | R.randrange(14) << 4,
                    0xEE00 | R.choice([0, 1, 2, 3, 8, 9, 10]) << 4 | g(4),
                    g(4) << 12 | 0xA00 | g(3) << 5 | g(4),
                ),
                steps=2,
            )


def want(c):
    return only is None or c in only


classes()
blob = b"".join(struct.pack("<4H", *(c[1] + [0xBF00] * (4 - len(c[1])))) for c in C)
open("c.bin", "wb").write(blob)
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
lines = {}
for l in dis.splitlines():
    m = re.match(r"\s*([0-9a-f]+):\t([0-9a-f ]+)\t(.*)", l)
    if m:
        lines[int(m.group(1), 16)] = (
            len(m.group(2).replace(" ", "")) // 2,
            m.group(3).strip(),
        )
bad = re.compile(r"\b(sp|lr|pc|r13|r14|r15)\b|undefined|UNPREDICTABLE|<|\?|;")
# Branches, system instructions, exclusives and coprocessors: they have their own tests.
drop = re.compile(
    r"^("
    r"b|bl|blx|bx|bxns|blxns|cbn?z|bkpt|hlt|udf|svc|cps\w*|msr|mrs\w*|wf[ie]|sevl?|yield|"
    r"dsb|isb|dmb|clrex|tt\w*|sg|cdp2?|mcrr?2?|mrrc?2?|ldc\w*|stc\w*|ldrexd?|strex\w*|"
    r"lda\w*|stl\w*|it\w*|dbg|esb|psb|tsb|pss\w*|ssbb|csdb|nop|\.\w+|b[a-z]{2}(\.[nw])?|"
    r"vscclrm|vlstm|vlldm|dl\w*|wl\w*|le\w*"
    r")(\.[nw])?$"
)
out, txt, kept = open("tests.bin", "wb"), open("tests.txt", "w"), 0
for i, (cls, hw, base, index, steps) in enumerate(C):
    at = 8 * i
    texts = []
    ok = True
    nbytes = len(hw) * 2
    pos = 0
    while pos < nbytes:
        l = lines.get(at + pos)
        if not l:
            ok = False
            break
        texts.append(l[1].split("@")[0].strip())
        pos += l[0]
    if not ok or pos != nbytes or len(texts) != steps or not all(texts):
        continue
    ins = texts[-1]
    mnem = ins.split()[0]
    checked = texts[1:] if cls == "it" else texts
    if any(
        bad.search(t) or (drop.match(t.split()[0]) and t.split()[0] not in ("bic", "bfi", "bfc"))
        for t in checked
    ):
        continue
    if cls in ("mem", "mem16"):
        regs = re.findall(r"\br(\d+)\b", ins.split("[")[0] if "[" in ins else ins.split("{")[-1])
        if str(base) in regs or index == base:
            continue
        if mnem.startswith("ldrd") and len(regs) > 1 and regs[0] == regs[1]:
            continue
        if "[" not in ins and "{" not in ins:
            continue
    r = [rint() for _ in range(13)]
    if index is not None:
        r[index] = R.randrange(16)
    if base < 13:
        r[base] = 0
    s = [rflt() for _ in range(32)]
    apsr = g(5) << 27 | g(4) << 16
    fps = g(4) << 28
    if re.match(r"vrint|vcvtr", mnem):
        fps |= g(2) << 22
    mem = [R.getrandbits(32) for _ in range(64)]
    hw4 = hw + [0xBF00] * (4 - len(hw))
    out.write(
        struct.pack("<4H", *hw4)
        + struct.pack("<2I", base | steps << 8 | nbytes << 12, 0)
        + struct.pack("<32I", *s)
        + struct.pack("<2I", apsr, fps)
        + struct.pack("<13I", *r)
        + struct.pack("<I", 0)
        + struct.pack("<64I", *mem)
    )
    txt.write(f"{cls}\t{' '.join('%04x' % h for h in hw)}\t{' ; '.join(texts)}\n")
    kept += 1
print(len(C), "candidates", kept, "tests")
