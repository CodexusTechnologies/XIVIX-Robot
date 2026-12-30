/* STM32F446RE: 384K application flash (sector 7 holds calibration), 128K RAM */
ENTRY(Reset_Handler)
_estack = 0x20020000;
MEMORY { FLASH (rx): ORIGIN = 0x08000000, LENGTH = 384K  RAM (xrw): ORIGIN = 0x20000000, LENGTH = 128K }
SECTIONS {
  .isr_vector : { . = ALIGN(4); KEEP(*(.isr_vector)) . = ALIGN(4); } >FLASH
  .text : { *(.text*) *(.rodata*) KEEP(*(.init)) KEEP(*(.fini)) *(.eh_frame*) . = ALIGN(4); _etext = .; } >FLASH
  .ARM.exidx : { *(.ARM.exidx*) } >FLASH
  .init_array : { PROVIDE_HIDDEN(__preinit_array_start = .); KEEP(*(.preinit_array*)) PROVIDE_HIDDEN(__preinit_array_end = .); PROVIDE_HIDDEN(__init_array_start = .); KEEP(*(.init_array*)) PROVIDE_HIDDEN(__init_array_end = .); PROVIDE_HIDDEN(__fini_array_start = .); KEEP(*(.fini_array*)) PROVIDE_HIDDEN(__fini_array_end = .); } >FLASH
  _sidata = LOADADDR(.data);
  .data : { . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .; } >RAM AT> FLASH
  .bss : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } >RAM
  ._stack : { . = ALIGN(8); PROVIDE(end = .); . = . + 0x800; } >RAM
}
