# The M33 model against QEMU

The Thumb-2 instructions of the Cortex-M33 (RP2350), its DSP extension and its single precision FPU
are checked against another model of the same core: QEMU's board `mps2-an505`.

- `run.sh <build folder> <seed> <per class> [classes]` makes that many random words of every class,
  keeps those that are instructions, runs them one by one with random operands on both and prints every
  difference: registers, S registers, flags, 256 bytes of memory. Classes, separated by commas:
  `dpmod`, `dpplain`, `dpshift`, `dpreg`, `mul`, `mull`, `mode` (integer), `vfp`, `vfpother`, `vfpfe`,
  `vmov` (floating point), `mem`, `mem16` (loads and stores), `op16` (16-bit data processing), `it`
  (conditional blocks). Without classes it takes them all. Example: `run.sh build 7 4000 vfp,mul`.
- `run.sh <build folder> table` writes `rows.inc` again: three cases of each of the 186 instructions
  of the DSP extension and of the FPU, with the results of QEMU. `test_m33_reference` of
  `tests/test_suite.c` runs these rows, QEMU is not needed for it.

Needed: `qemu-system-arm`, `arm-none-eabi-gcc` with binutils, Python 3 and the objects of the native
tests (`cmake --build build --target picoemu_tests`). Results are left in `$WORK`, a new temporary
folder by default.

The run of 2026-12-24 (QEMU 7.2, three seeds, 180,760 instructions of about 1,000 kinds) left only
shapes the architecture does not define: `VCVT` with more fraction bits than the size, `VMOV` of S31
and a register after it, `USAT16` with reserved bits, `SMMLS` without Ra. Known and left out of the
comparison: the
cumulative exception flags of the FPSCR are not kept, and arithmetic always rounds to nearest without
flushing denormals (FZ, DN, AHP and the rounding mode count only where the instruction says so).
Branches, SP and PC operands, system registers, exclusives and the RP2350 coprocessors have their own
tests.
