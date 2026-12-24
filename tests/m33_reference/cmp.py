# python3 cmp.py [examples per instruction]: ref.bin (QEMU) against ours.bin. See README.md.
import collections
import re
import struct
import sys

ex = int(sys.argv[1]) if len(sys.argv) > 1 else 2
T = open("tests.bin", "rb").read()
A = open("ref.bin", "rb").read()
B = open("ours.bin", "rb").read()
names = open("tests.txt").read().splitlines()
SR, SO = 4 * (2 + 2 + 32 + 2 + 13 + 1 + 64), 4 * (1 + 32 + 2 + 13 + 64)
n = len(names)
assert len(T) == n * SR, (len(T), n * SR)
print("records", n, "reference", len(A) / SO, "ours", len(B) / SO)
bad, tot, undef = collections.defaultdict(list), collections.Counter(), collections.Counter()
for i in range(min(n, len(A) // SO, len(B) // SO)):
    cls, op, text = names[i].split("\t", 2)
    ins = text.split(" ; ")[-1]
    m = cls + " " + ins.split()[0]
    a = struct.unpack("<112I", A[i * SO : (i + 1) * SO])
    b = struct.unpack("<112I", B[i * SO : (i + 1) * SO])
    t = struct.unpack("<116I", T[i * SR : (i + 1) * SR])
    if a[0]:
        undef[m] += 1
        continue
    tot[m] += 1
    d = []
    if b[0]:
        d.append("FAULT")
    for k in range(32):
        if a[1 + k] != b[1 + k]:
            d.append(f"s{k} {a[1+k]:08x} not {b[1+k]:08x}")
    if (a[33] ^ b[33]) & 0xF80F0000:
        d.append(f"apsr {a[33] & 0xF80F0000:08x} not {b[33] & 0xF80F0000:08x}")
    # The cumulative exception flags are not modelled.
    fm = 0xFFFFFFFF if "vmsr" in ins else 0xFFFFFF60
    if (a[34] ^ b[34]) & fm:
        d.append(f"fpscr {a[34] & fm:08x} not {b[34] & fm:08x}")
    for k in range(13):
        if a[35 + k] != b[35 + k]:
            d.append(f"r{k} {a[35+k]:08x} not {b[35+k]:08x}")
    for k in range(64):
        if a[48 + k] != b[48 + k]:
            d.append(f"mem{k-32} {a[48+k]:08x} not {b[48+k]:08x}")
    if d:
        bad[m].append((op, text, d, t))
print("undefined in the reference:", dict(undef.most_common(12)))
print(
    "OK mnemonics",
    sum(1 for m in tot if m not in bad),
    "WRONG",
    len(bad),
    "wrong tests",
    sum(map(len, bad.values())),
    "of",
    sum(tot.values()),
)
for m, l in sorted(bad.items(), key=lambda x: -len(x[1])):
    print(f"{m}: {len(l)} of {tot[m]}")
    for op, text, d, t in l[:ex]:
        regs = sorted(set(int(x) for x in re.findall(r"\br(\d+)\b", text)) - {13, 14, 15})
        ss = sorted(set(int(x) for x in re.findall(r"\bs(\d+)\b", text)))
        print(
            f"    {op}  {text}  in: "
            + " ".join(
                [f"r{k}={t[38+k]:08x}" for k in regs] + [f"s{k}={t[4+k]:08x}" for k in ss[:5]]
            )
            + f" apsr={t[36]:08x}"
            + "  want "
            + "; ".join(d[:4])
        )
