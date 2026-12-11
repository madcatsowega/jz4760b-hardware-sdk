ENTRY(_start)

MEMORY
{
    /* Low 21 KB of 32 KB TCSM1 for unified SPU+MDEC+GPU firmware + stack;
     * Upper 11 KB (0xF4005400..0xF4007FFF) is the dedicated DMAGP1 GPU arena:
     *   5120 B strip (320x8, 512x5, 640x4 = 0 wasted bytes!) + 4096 B 2-way tcache + 2048 B CLUT/DL/state.
     * Slot 0 (TCSM0, 0x132B0000, 16 KB) is dedicated to SPU/MDEC (zero overlap!). */
    TCSM1 (rwx) : ORIGIN = 0xF4000000, LENGTH = 21K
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
