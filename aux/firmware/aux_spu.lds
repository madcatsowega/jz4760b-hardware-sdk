ENTRY(_start)

MEMORY
{
    /* Low 32 KB of TCSM1 for firmware + .bss + stack; upper 16 KB (0xF4008000) is Slot 1! */
    TCSM1 (rwx) : ORIGIN = 0xF4000000, LENGTH = 32K
}

SECTIONS
{
    .text : {
        *(.text.entry)
        *(.text .text.*)
    } > TCSM1

    .rodata : ALIGN(4) {
        *(.rodata .rodata.*)
    } > TCSM1

    .data : ALIGN(4) {
        *(.data .data.*)
    } > TCSM1

    .bss (NOLOAD) : ALIGN(4) {
        __bss_start = .;
        *(.bss .bss.* COMMON)
        __bss_end = .;
    } > TCSM1

    _stack_top = ORIGIN(TCSM1) + LENGTH(TCSM1) - 16;

    /DISCARD/ : {
        *(.reginfo)
        *(.MIPS.abiflags)
        *(.comment)
        *(.note.*)
        *(.eh_frame)
    }
}
