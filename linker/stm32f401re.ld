ENTRY(Reset_Handler)
MEMORY {
    FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 512K
    RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 96K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS {
    .isr_vector : { KEEP(*(.isr_vector)) } > FLASH
    .text : { *(.text*) *(.rodata*) . = ALIGN(4); } > FLASH
    .ARM.extab : { *(.ARM.extab*) } > FLASH
    .ARM.exidx : { *(.ARM.exidx*) } > FLASH
    _sidata = LOADADDR(.data);
    .data : {
        . = ALIGN(4); _sdata = .; *(.data*) . = ALIGN(4); _edata = .;
    } > RAM AT > FLASH
    .bss (NOLOAD) : {
        . = ALIGN(8); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(8); _ebss = .;
    } > RAM
    .noinit (NOLOAD) : {
        *(.noinit .noinit.*) . = ALIGN(8); _eretained = .;
    } > RAM
    __mcu_reset_stack_bytes = 2048;
    __mcu_flash_bytes = LENGTH(FLASH);
    __mcu_image_bytes = LOADADDR(.data) + SIZEOF(.data) - ORIGIN(FLASH);
    __mcu_ram_bytes = LENGTH(RAM);
    __mcu_ram_reserved = _eretained - ORIGIN(RAM) + __mcu_reset_stack_bytes;
    ASSERT(_eretained <= _estack - __mcu_reset_stack_bytes, "RAM overflow: reserve 2 KiB reset stack")
    /DISCARD/ : { *(.note.GNU-stack) *(.comment) }
}
