ENTRY(_start)

MEMORY
{
    /* Low 16 KB of 32 KB TCSM1 for system-wide AUX audio firmware + .bss + stack;
     * Upper 16 KB (0xF4004000..0xF4007FFF) holds mix_lr (8KB) + out_pcm (4KB) + in_pcm (4KB). */
    TCSM1 (rwx) : ORIGIN = 0xF4000000, LENGTH = 16K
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
