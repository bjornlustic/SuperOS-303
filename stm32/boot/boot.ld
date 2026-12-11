/* v1.5 SysEx bootloader: 16 KB at the reset vector. Only the vectors and Reset_Handler run from flash; everything
 * else is copied to SRAM so bank-1 erase and program never stall the CPU. The last 16 bytes of SRAM survive a
 * reset (RAM magics, regs.h RAM_KEEP). */
MEMORY {
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 16K
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 144K - 16
  KEEP (rwx) : ORIGIN = 0x20000000 + 144K - 16, LENGTH = 16
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
  .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
  .flashtext : { *(.flashtext*) . = ALIGN(4); } > FLASH
  _sidata = LOADADDR(.data);
  .data : { _sdata = .; *(.text*) *(.rodata*) *(.data*) . = ALIGN(4); _edata = .; } > RAM AT > FLASH
  .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } > RAM
  .keep (NOLOAD) : { *(.keep*) } > KEEP
}
