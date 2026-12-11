/* v1.5 app: 0x08004000 up to the bootloader trailer page (0x0803F800). Bank 2 is the store (nvstore.cpp).
 * The last 16 bytes of SRAM are RAM_KEEP (bootloader magics). */
MEMORY {
  FLASH (rx) : ORIGIN = 0x08004000, LENGTH = 0x3B800
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 144K - 16
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  .init_array : { __init_array_start = .; KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array)) __init_array_end = .; } > FLASH
  _sidata = LOADADDR(.data);
  .data : { _sdata = .; *(.ramfunc*) *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
  _heap_start = .;
}
