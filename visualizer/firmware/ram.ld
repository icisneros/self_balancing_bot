ENTRY(start)
SECTIONS {
    . = 0x20000000;
    .text : { *(.text.start) *(.text*) }
    .rodata : { *(.rodata*) }
    .bss (NOLOAD) : {
        . = ALIGN(4);
        __bss_start__ = .;
        *(.bss*) *(COMMON)
        . = ALIGN(4);
        __bss_end__ = .;
    }
    ASSERT(__bss_end__ <= 0x20008000, "Image overlaps OpenSDA boot flags")
}
