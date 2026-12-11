#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <string.h>
#include <sys/time.h>
#include "libjzaux.h"

/* Minimal bare-metal AUX firmware (loaded at 0xF4000000 = TCSM1+0x0000):
 * Reads params from TCSM0+0x0000:
 *   [0] src_phys (DDR2 source, 2048B stride)
 *   [1] dst_phys (DDR2 dest, 2048B stride)
 *   [2] row_bytes (e.g. 1024 for 512px RGB555)
 *   [3] total_bytes (e.g. 16384 for 512x16)
 *   [4] go (Main CPU sets 1; AUX sets 2 when done)
 *   [5] magic (AUX writes 0xD1A0BEEF when ready)
 *
 * When go == 1:
 *   1. DMAGP1 2D-pull: DDR2(src_phys, strd=2048) -> TCSM1+0x3000 (strd=row_bytes)
 *   2. AUX CPU XORs every word in TCSM1+0x3000..+total_bytes with 0x5A5A5A5A
 *   3. DMAGP1 2D-push: TCSM1+0x3000 (strd=row_bytes) -> DDR2(dst_phys, strd=2048)
 *   4. Sets go = 2 and waits for next job.
 */
static const uint32_t aux_dma_fw[] = {
	/* 0x00: setup base regs:
	 *   s0 = 0x132B0000 (TCSM0)
	 *   s1 = 0x13220000 (DMAGP1)
	 *   s2 = 0x132C7F00 (desc in TCSM1)
	 *   s3 = 0xF4003000 (strip VA in TCSM1)
	 *   s4 = 0x132C3000 (strip PA in TCSM1)
	 */
	0x3C10132BU, /* lui  s0, 0x132B */
	0x3C111322U, /* lui  s1, 0x1322 */
	0x3C12132CU, /* lui  s2, 0x132C */
	0x36527F00U, /* ori  s2, s2, 0x7F00 */
	0x3C13F400U, /* lui  s3, 0xF400 */
	0x36733000U, /* ori  s3, s3, 0x3000 */
	0x3C14132CU, /* lui  s4, 0x132C */
	0x36943000U, /* ori  s4, s4, 0x3000 */
	/* write magic 0xD1A0BEEF to TCSM0[5] (+0x14) */
	0x3C08D1A0U, /* lui  t0, 0xD1A0 */
	0x3508BEEFU, /* ori  t0, t0, 0xBEEF */
	0xAE080014U, /* sw   t0, 0x14(s0) */

	/* wait_go (idx 11): */
	0x8E080010U, /* lw   t0, 0x10(s0) */
	0x34090001U, /* ori  t1, zero, 1 */
	0x1509FFFDU, /* bne  t0, t1, wait_go (-3) */
	0x00000000U, /* nop */

	/* load params: t0=src, t1=dst, t2=row_bytes, t3=total_bytes */
	0x8E080000U, /* lw   t0, 0x00(s0) */
	0x8E090004U, /* lw   t1, 0x04(s0) */
	0x8E0A0008U, /* lw   t2, 0x08(s0) */
	0x8E0B000CU, /* lw   t3, 0x0C(s0) */

	/* Step 1: DMAGP1 pull DDR2(t0, strd=2048) -> TCSM1(s4, strd=t2) */
	0x3C0C0800U, /* lui  t4, 0x0800 (2048 << 16) */
	0x018A6025U, /* or   t4, t4, t2 (GP_STRD(2048, 0, row_bytes)) */
	0x000A6C00U, /* sll  t5, t2, 16 */
	0x3C0E8000U, /* lui  t6, 0x8000 (TAG=1) */
	0x01AE6825U, /* or   t5, t5, t6 */
	0x01AB6825U, /* or   t5, t5, t3 (GP_UNIT(1, row_bytes, total_bytes)) */

	0xAE480000U, /* sw   t0, 0x00(s2) TSA = src_phys */
	0xAE540004U, /* sw   s4, 0x04(s2) TDA = TCSM1+0x3000 */
	0xAE4C0008U, /* sw   t4, 0x08(s2) STRD */
	0xAE4D000CU, /* sw   t5, 0x0C(s2) UNIT */
	0xAE320000U, /* sw   s2, 0x00(s1) GP1_DHA */
	0x340F0001U, /* ori  t7, zero, 1 */
	0xAE2F0004U, /* sw   t7, 0x04(s1) GP1_DCS = 1 */
	0x8E2F0000U, /* lw   t7, 0x00(s1) barrier */
	/* poll_pull (idx 33): */
	0x8E2F0004U, /* lw   t7, 0x04(s1) */
	0x31EF0004U, /* andi t7, t7, 4 */
	0x11E0FFFDU, /* beq  t7, zero, poll_pull (-3) */
	0x00000000U, /* nop */

	/* Step 2: XOR every word in s3..s3+t3 with 0x5A5A5A5A */
	0x02607025U, /* move t6, s3 (ptr) */
	0x026B7821U, /* addu t7, s3, t3 (end) */
	0x3C0C5A5AU, /* lui  t4, 0x5A5A */
	0x358C5A5AU, /* ori  t4, t4, 0x5A5A */
	/* xor_loop (idx 41): */
	0x8DC80000U, /* lw   t0, 0(t6) */
	0x010C4026U, /* xor  t0, t0, t4 */
	0xADC80000U, /* sw   t0, 0(t6) */
	0x25CE0004U, /* addiu t6, t6, 4 */
	0x15CFFFFBU, /* bne  t6, t7, xor_loop (-5) */
	0x00000000U, /* nop */

	/* Step 3: DMAGP1 push TCSM1(s4, strd=t2) -> DDR2(t1, strd=2048) */
	0x000A6400U, /* sll  t4, t2, 16 (row_bytes << 16) */
	0x358C0800U, /* ori  t4, t4, 0x0800 (GP_STRD(row_bytes, 0, 2048)) */
	0xAE540000U, /* sw   s4, 0x00(s2) TSA = TCSM1+0x3000 */
	0xAE490004U, /* sw   t1, 0x04(s2) TDA = dst_phys */
	0xAE4C0008U, /* sw   t4, 0x08(s2) STRD */
	0xAE4D000CU, /* sw   t5, 0x0C(s2) UNIT (reused!) */
	0xAE320000U, /* sw   s2, 0x00(s1) GP1_DHA */
	0x340F0001U, /* ori  t7, zero, 1 */
	0xAE2F0004U, /* sw   t7, 0x04(s1) GP1_DCS = 1 */
	0x8E2F0000U, /* lw   t7, 0x00(s1) barrier */
	/* poll_push (idx 57): */
	0x8E2F0004U, /* lw   t7, 0x04(s1) */
	0x31EF0004U, /* andi t7, t7, 4 */
	0x11E0FFFDU, /* beq  t7, zero, poll_push (-3) */
	0x00000000U, /* nop */

	/* Done: TCSM0[4] = 2, jump back to wait_go (idx 11, target = 11 - 63 - 1 = -53 = 0xFFCB) */
	0x34080002U, /* ori  t0, zero, 2 */
	0xAE080010U, /* sw   t0, 0x10(s0) */
	0x1000FFCAU, /* b    wait_go (idx 63 -> target 11: 11 - 64 = -53 = 0xFFCB? wait: 64 + (-53) = 11; 63+1 = 64 -> offset = 11-64 = -53 = 0xFFCB!) */
	0x00000000U, /* nop */
};

static long long now_us(void)
{
	struct timeval tv;
	gettimeofday(&tv, NULL);
	return (long long)tv.tv_sec * 1000000LL + tv.tv_usec;
}

int main(void)
{
	jz_aux_ctx_t *ctx = jz_aux_open();
	if (!ctx) {
		perror("jz_aux_open");
		return 1;
	}
	printf("Opened /dev/jz_aux: CCLK=%uMHz HCLK=%uMHz TCSM0=%uKB TCSM1=%uKB SRAM=%uKB\n",
	       ctx->info.cclk_mhz, ctx->info.hclk_mhz,
	       ctx->info.tcsm0_size >> 10, ctx->info.tcsm1_size >> 10,
	       ctx->info.sram_size >> 10);

	/* Allocate 2 MB CACHED contiguous DDR2 buffer (1 MB PS1 VRAM + 1 MB display list) */
	jz_aux_dma_buf_t dma;
	if (jz_aux_dma_alloc(ctx, 2 * 1024 * 1024, JZ_AUX_DMA_CACHED, &dma) < 0) {
		perror("jz_aux_dma_alloc(2MB)");
		jz_aux_close(ctx);
		return 1;
	}
	printf("Allocated 2MB CACHED DMA buf: virt=%p phys=0x%08x size=%u slot=%u\n",
	       dma.virt, dma.phys, dma.size, dma.slot);

	/* Fix branch offset at idx 63 just in case */
	uint32_t fw[sizeof(aux_dma_fw) / 4];
	memcpy(fw, aux_dma_fw, sizeof(fw));
	fw[63] = 0x10000000U | (uint16_t)(11 - 64);

	if (jz_aux_load(ctx, fw, sizeof(fw), 1, 1) < 0) {
		perror("jz_aux_load");
		jz_aux_dma_free(ctx, &dma);
		jz_aux_close(ctx);
		return 1;
	}

	volatile uint32_t *t0 = (volatile uint32_t *)ctx->tcsm0;
	int to = 1000000;
	while (t0[5] != 0xD1A0BEEFU && --to > 0) {}
	if (t0[5] != 0xD1A0BEEFU) {
		printf("FAIL: AUX did not boot (magic=0x%08x)\n", t0[5]);
		jz_aux_dma_free(ctx, &dma);
		jz_aux_close(ctx);
		return 1;
	}
	printf("AUX booted cleanly! magic=0x%08x\n", t0[5]);

	/* Fill 512x16 PS1 VRAM strip (stride 2048B = 512 u32s) at offset 0 */
	uint32_t *vram = (uint32_t *)dma.virt;
	uint32_t dst_off_bytes = 0x40000U; /* 256 KB offset */
	uint32_t dst_off_words = dst_off_bytes >> 2;
	for (int y = 0; y < 16; y++) {
		for (int x = 0; x < 256; x++) {
			vram[y * 512 + x] = 0x12340000U | ((uint32_t)y << 8) | (uint32_t)x;
			vram[dst_off_words + y * 512 + x] = 0xDEADBEEFU;
		}
	}

	/* Flush Main CPU L1 D-cache -> DDR2 for source strip */
	long long t_sync1 = now_us();
	if (jz_aux_dma_sync(ctx, &dma, 0, 16 * 2048, JZ_AUX_SYNC_TO_DEV) < 0) {
		perror("jz_aux_dma_sync TO_DEV");
		return 1;
	}
	long long t_sync2 = now_us();

	/* Run 50 iterations of AUX: 2D-pull 512x16 -> XOR 16KB on AUX -> 2D-push 512x16 */
	t0[0] = dma.phys;
	t0[1] = dma.phys + dst_off_bytes;
	t0[2] = 1024;  /* 512 px * 2B */
	t0[3] = 16384; /* 16 rows * 1024B */

	long long t_run0 = now_us();
	for (int r = 0; r < 50; r++) {
		t0[4] = 1;
		to = 5000000;
		while (t0[4] != 2 && --to > 0) {}
		if (t0[4] != 2) {
			printf("FAIL: AUX timeout on iter %d (go=%u)\n", r, t0[4]);
			jz_aux_dma_free(ctx, &dma);
			jz_aux_close(ctx);
			return 1;
		}
	}
	long long t_run1 = now_us();

	/* Invalidate Main CPU L1 D-cache <- DDR2 for destination strip */
	long long t_inv0 = now_us();
	if (jz_aux_dma_sync(ctx, &dma, dst_off_bytes, 16 * 2048, JZ_AUX_SYNC_TO_CPU) < 0) {
		perror("jz_aux_dma_sync TO_CPU");
		return 1;
	}
	long long t_inv1 = now_us();

	int errs = 0;
	for (int y = 0; y < 16; y++) {
		for (int x = 0; x < 256; x++) {
			uint32_t exp = (0x12340000U | ((uint32_t)y << 8) | (uint32_t)x) ^ 0x5A5A5A5AU;
			uint32_t got = vram[dst_off_words + y * 512 + x];
			if (got != exp) {
				if (errs < 5)
					printf("MISMATCH y=%d x=%d: exp=0x%08x got=0x%08x\n", y, x, exp, got);
				errs++;
			}
		}
	}

	printf("RESULT: errs=%d/4096 | sync_to_dev=%lldus | 50x(pull+XOR+push)=%lldus (%.1fus/strip) | sync_to_cpu=%lldus\n",
	       errs, t_sync2 - t_sync1, t_run1 - t_run0, (double)(t_run1 - t_run0) / 50.0, t_inv1 - t_inv0);

	jz_aux_dma_free(ctx, &dma);
	jz_aux_close(ctx);
	return errs ? 1 : 0;
}
