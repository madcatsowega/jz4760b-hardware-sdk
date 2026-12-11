ENTRY(_start)

MEMORY
{
    /* Low 21,248 B (0x5300) of 32 KB TCSM1 for unified S-DSP + S-PPU firmware;
     * Upper 11,520 B (0xF4005300..0xF4007FFF) is the dedicated DMAGP1 PPU Arena!
     * TCSM0 (0x132B0000, 16 KB) holds 2 x 5632 B S-DSP slots + persistent 128-slot TileCache tags/HI. */
    TCSM1 (rwx) : ORIGIN = 0xF4000000, LENGTH = 0x5300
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

    /* Stack lives at top of 12 KB zero-wait SRAM (0x132D2480..0x132D2FF0 = ~2.9 KB free),
     * completely isolated from low TCSM1 code and upper TCSM1 DMAGP1 Arena! */
    _stack_top = 0x132D2FF0;

    /DISCARD/ : {
        *(.reginfo)
        *(.MIPS.abiflags)
        *(.comment)
        *(.note.*)
        *(.eh_frame)
    }
}
