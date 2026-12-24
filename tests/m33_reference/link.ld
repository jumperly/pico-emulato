ENTRY(main)
SECTIONS {
  . = 0x10000000;
  .all : { KEEP(*(.vec)) *(.text*) *(.rodata*) *(.data*) *(.bss*) *(COMMON) }
  _stack = 0x10040000;
}
