ENTRY(_start)

MEMORY
{
    /* Low 18 KB of 32 KB TCSM1 for Eldrith unified lighting/fluid/audio firmware + stack.
     * Upper 14 KB (0xF4004800..0xF4007FFF) is the DMAGP1 strip arena. */
    TCSM1 (rwx) : ORIGIN = 0xF4000000, LENGTH = 18K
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
