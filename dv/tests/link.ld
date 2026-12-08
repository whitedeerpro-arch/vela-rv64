OUTPUT_ARCH("riscv")
ENTRY(_start)
SECTIONS {
  . = 0x80000000;
  .text.init : { *(.text.init) }
  .text      : { *(.text .text.*) }
  .rodata    : { *(.rodata .rodata.*) }
  . = ALIGN(16);
  .data      : { *(.data .data.*) }
  . = ALIGN(16);
  .bss       : { *(.bss .bss.* COMMON) }
  . = ALIGN(16);
  _stack_top = 0x80080000;
}
