	.section .text.entry, "ax"
	.set noreorder
	.globl _start
_start:
	/* Initialize stack pointer to top of 48 KB TCSM1 */
	la	$sp, _stack_top

	/* Enable Ingenic MXU SIMD (S32I2M xr16, 1) */
	li	$v0, 1
	.word	0x7002042f

	/* Zero .bss */
	la	$t0, __bss_start
	la	$t1, __bss_end
1:
	beq	$t0, $t1, 2f
	nop
	sw	$zero, 0($t0)
	b	1b
	addiu	$t0, $t0, 4
2:
	/* Enter C main */
	jal	aux_main
	nop

	/* Spin forever if aux_main returns */
3:
	b	3b
	nop
