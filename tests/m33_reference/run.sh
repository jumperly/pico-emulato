#!/bin/sh
# run.sh <build folder of the native tests> <seed> <per class> [classes]
# Random instructions on QEMU and on this emulator, then the differences. See README.md.
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"
BUILD="$(cd "$1" && pwd)"; shift
WORK="${WORK:-$(mktemp -d)}"
ARM="arm-none-eabi-gcc -mcpu=cortex-m33 -mthumb"
cd "$WORK"
$ARM -mfloat-abi=soft -O2 -ffreestanding -c "$HERE/driver.c" -o driver.o
$ARM -mfloat-abi=softfp -mfpu=fpv5-sp-d16 -c "$HERE/run.S" -o run.o
$ARM -nostdlib -nostartfiles -T "$HERE/link.ld" driver.o run.o -o driver.elf
cc -O2 -I"$HERE/../../include" "$HERE/native.c" \
  $(find "$BUILD/CMakeFiles/picoemu_tests.dir" -name '*.o' ! -name 'test_suite*') -o native -lm -lpthread
qemu() {
  rm -f ref.bin
  timeout 600 qemu-system-arm -M mps2-an505 -nographic -monitor none -serial none \
    -semihosting-config enable=on,target=native -kernel driver.elf
}
if [ "$1" = table ]; then
  python3 "$HERE/table.py" tests && qemu && python3 "$HERE/table.py" rows > "$HERE/rows.inc"
  exit
fi
python3 "$HERE/gen.py" "$@"
qemu
./native tests.bin ours.bin 2> native.log
python3 "$HERE/cmp.py" 2
