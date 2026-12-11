#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/ktime.h>
#include <asm/jzsoc.h>

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Sean Baker");
MODULE_DESCRIPTION("JZ4760B VPUTLB (0x13240000) + DMAGP0/1/2 DDR2<->TCSM 2D-DMA + AUX-triggered silicon verification");

#define DMAGP0_PHYS_BASE 0x13210000UL
#define DMAGP1_PHYS_BASE 0x13220000UL
#define DMAGP2_PHYS_BASE 0x13230000UL
#define VPUTLB_PHYS_BASE 0x13240000UL
#define AUX_PHYS_BASE    0x132A0000UL
#define TCSM0_PHYS_BASE  0x132B0000UL
#define TCSM1_PHYS_BASE  0x132C0000UL

#define REG_AUX_CTRL         0x00
#define AUX_CTRL_NMI_RESETS  (1U << 2)
#define AUX_CTRL_NMI         (1U << 1)
#define AUX_CTRL_SW_RESET    (1U << 0)

#define GP_DHA   0x00
#define GP_DCS   0x04
#define GP_GAT   0x08

#define GP_FRM_NML 0U
#define GP_FRM_1K  1U
#define GP_FRM_2K  2U
#define GP_FRM_4K  3U

#define GP_STRD(TST, FRM, TDT) \
	((0U << 30) | (((u32)(TST) & 0x3FFFU) << 16) | (((u32)(FRM) & 0x3U) << 14) | ((u32)(TDT) & 0x3FFFU))
#define GP_UNIT(TAG, TRN, NUM) \
	((((u32)(TAG) & 0x1U) << 31) | (((u32)(TRN) & 0x7FFFU) << 16) | ((u32)(NUM) & 0xFFFFU))

/* JZ4760B VPUTLB entry at 0x13240000 + entry*4 */
#define PSIZE_32M 3U
#define VPUTLB_VAL(valid, psize, vtag, ptag) \
	((((u32)(valid) & 1U) << 0) | (((u32)(psize) & 3U) << 1) | (1U << 6) | \
	 (((u32)(ptag) & 0x3FFU) << 12) | (((u32)(vtag) & 0x3FFU) << 22))

static int gp_run(void __iomem *gp, void __iomem *desc_virt, u32 desc_phys,
                  u32 tsa, u32 tda, u32 strd, u32 unit,
                  u32 *out_dcs, s64 *out_us)
{
	int timeout = 500000;
	ktime_t t0, t1;
	u32 dcs = readl(gp + GP_DCS);

	if (!(dcs & 0x4U)) {
		*out_dcs = dcs;
		*out_us = -1;
		return -2; /* Refuse to touch non-idle engine */
	}

	writel(tsa,  desc_virt + 0x00);
	writel(tda,  desc_virt + 0x04);
	writel(strd, desc_virt + 0x08);
	writel(unit, desc_virt + 0x0C);
	wmb();

	writel(desc_phys, gp + GP_DHA);
	wmb();
	t0 = ktime_get();
	writel(0x1U, gp + GP_DCS);
	wmb();

	/* Small read barrier to avoid sampling stale ENDF on the very first cycle */
	(void)readl(gp + GP_DHA);

	while (timeout-- > 0) {
		dcs = readl(gp + GP_DCS);
		if (dcs & 0x4U)
			break;
	}
	t1 = ktime_get();
	*out_dcs = readl(gp + GP_DCS);
	*out_us  = ktime_to_us(ktime_sub(t1, t0));
	return (timeout > 0) ? 0 : -1;
}

static void bench_2d_strip(const char *tag, void __iomem *gp,
                           void __iomem *tcsm1, u32 *buf_virt, dma_addr_t buf_phys,
                           u32 row_bytes, u32 rows, u32 frm_opt)
{
	u32 total_bytes = row_bytes * rows;
	u32 row_words = row_bytes >> 2;
	u32 total_words = total_bytes >> 2;
	u32 dcs = 0;
	s64 us = 0, us_in = 0, us_out = 0;
	int r, i, j, errs_in = 0, errs_out = 0, rc_in = 0, rc_out = 0;

	/* Fill source PS1 VRAM layout (2048B stride) in DDR2 */
	for (i = 0; i < (int)rows; i++)
		for (j = 0; j < (int)row_words; j++)
			buf_virt[i * 512 + j] = 0x2D000000U | ((u32)i << 12) | (u32)j;
	/* Clear TCSM1 strip buffer (+0x3000..+0x7000 = 16KB) and DDR2 dst (+32768) */
	for (i = 0; i < (int)total_words; i++)
		writel(0xDEADBEEFU, tcsm1 + 0x3000 + i * 4);
	for (i = 0; i < (int)rows; i++)
		for (j = 0; j < (int)row_words; j++)
			buf_virt[8192 + i * 512 + j] = 0x44444444U;
	wmb();

	/* 2D Pull: DDR2 (strd=2048) -> TCSM1+0x3000 (strd=row_bytes) x 50 */
	for (r = 0; r < 50; r++) {
		rc_in = gp_run(gp, tcsm1 + 0x7F00, TCSM1_PHYS_BASE + 0x7F00,
		               (u32)buf_phys, TCSM1_PHYS_BASE + 0x3000,
		               GP_STRD(2048, frm_opt, row_bytes),
		               GP_UNIT(1, row_bytes, total_bytes), &dcs, &us);
		if (rc_in != 0) break;
		us_in += us;
	}
	for (i = 0; i < (int)rows; i++)
		for (j = 0; j < (int)row_words; j++)
			if (readl(tcsm1 + 0x3000 + (i * row_words + j) * 4) != (0x2D000000U | ((u32)i << 12) | (u32)j))
				errs_in++;

	/* 2D Push: TCSM1+0x3000 (strd=row_bytes) -> DDR2+32768 (strd=2048) x 50 */
	for (r = 0; r < 50; r++) {
		rc_out = gp_run(gp, tcsm1 + 0x7F40, TCSM1_PHYS_BASE + 0x7F40,
		                TCSM1_PHYS_BASE + 0x3000, (u32)buf_phys + 32768,
		                GP_STRD(row_bytes, frm_opt, 2048),
		                GP_UNIT(1, row_bytes, total_bytes), &dcs, &us);
		if (rc_out != 0) break;
		us_out += us;
	}
	for (i = 0; i < (int)rows; i++)
		for (j = 0; j < (int)row_words; j++)
			if (buf_virt[8192 + i * 512 + j] != (0x2D000000U | ((u32)i << 12) | (u32)j))
				errs_out++;

	printk(KERN_INFO "[dmagp] 2D %s (frm=%u, %uB x50): pull=%lldus(rc=%d,e=%d) push=%lldus(rc=%d,e=%d)\n",
	       tag, frm_opt, total_bytes, (long long)us_in, rc_in, errs_in,
	       (long long)us_out, rc_out, errs_out);
}

static int __init dmagp0_probe_init(void)
{
	void __iomem *gp0 = NULL, *gp1 = NULL, *gp2 = NULL, *vputlb = NULL;
	void __iomem *aux_base = NULL, *tcsm0 = NULL, *tcsm1 = NULL;
	u32 *buf_virt = NULL;
	dma_addr_t buf_phys = 0;
	u32 orig_clkgr0, orig_clkgr1, orig_lcr;
	u32 mask_clkgr1 = CLKGR1_AUX | CLKGR1_OSD | CLKGR1_AHB1 | CLKGR1_CABAC |
	                  CLKGR1_SRAM | CLKGR1_DCT | CLKGR1_ME | CLKGR1_DBLK |
	                  CLKGR1_MC | CLKGR1_BDMA;
	u32 dcs = 0;
	s64 us = 0;
	int i, rc, errs, timeout;
	int gp0_ddr_ok = 0, gp1_ddr_ok = 0, gp2_ddr_ok = 0;

	orig_clkgr0 = REG_CPM_CLKGR0;
	orig_clkgr1 = REG_CPM_CLKGR1;
	orig_lcr    = REG_CPM_LCR;

	buf_virt = dma_alloc_coherent(NULL, 65536, &buf_phys, GFP_KERNEL);
	if (!buf_virt)
		return -ENOMEM;

	/* Ungate AHB0 MDMA + full AHB1/VPU clocks and power up AHB1 */
	REG_CPM_CLKGR0 &= ~CLKGR0_MDMA;
	REG_CPM_CLKGR1 &= ~mask_clkgr1;
	udelay(10);
	if (orig_lcr & LCR_PDAHB1) {
		REG_CPM_LCR &= ~LCR_PDAHB1;
		timeout = 10000;
		while ((REG_CPM_LCR & LCR_PDAHB1S) && --timeout > 0)
			udelay(1);
	}

	gp0      = ioremap_nocache(DMAGP0_PHYS_BASE, 0x40);
	gp1      = ioremap_nocache(DMAGP1_PHYS_BASE, 0x40);
	gp2      = ioremap_nocache(DMAGP2_PHYS_BASE, 0x40);
	vputlb   = ioremap_nocache(VPUTLB_PHYS_BASE, 0x40);
	aux_base = ioremap_nocache(AUX_PHYS_BASE, 0x20);
	tcsm0    = ioremap_nocache(TCSM0_PHYS_BASE, 0x4000);
	tcsm1    = ioremap_nocache(TCSM1_PHYS_BASE, 0x8000);
	if (!gp0 || !gp1 || !gp2 || !vputlb || !aux_base || !tcsm0 || !tcsm1)
		goto cleanup;

	writel(AUX_CTRL_SW_RESET, aux_base + REG_AUX_CTRL);
	udelay(10);

	printk(KERN_INFO "[dmagp] INIT: buf_phys=%08x GP0_DCS=%08x GP1_DCS=%08x GP2_DCS=%08x TLB0..3=%08x,%08x,%08x,%08x\n",
	       (u32)buf_phys, readl(gp0 + GP_DCS), readl(gp1 + GP_DCS), readl(gp2 + GP_DCS),
	       readl(vputlb + 0), readl(vputlb + 4), readl(vputlb + 8), readl(vputlb + 12));

	/* Initialize JZ4760B VPUTLB (0x13240000): 8 x 32MB identity map covering 0x00000000..0x0FFFFFFF */
	for (i = 0; i < 8; i++) {
		u32 tag = ((u32)i * 0x02000000U) >> 22;
		writel(VPUTLB_VAL(1, PSIZE_32M, tag, tag), vputlb + i * 4);
	}
	wmb();
	printk(KERN_INFO "[dmagp] VPUTLB SET: TLB0..3=%08x,%08x,%08x,%08x\n",
	       readl(vputlb + 0), readl(vputlb + 4), readl(vputlb + 8), readl(vputlb + 12));

	/* Prepare distinct patterns */
	for (i = 0; i < 4096; i++) {
		buf_virt[i] = 0x5A000000U | (u32)i;
		buf_virt[4096 + i] = 0x44444444U;
	}
	for (i = 0; i < 64; i++) {
		writel(0xCAFE0000U | (u32)i, tcsm0 + 0x1000 + i * 4);
		writel(0x11111111U, tcsm1 + 0x1000 + i * 4);
		writel(0x22222222U, tcsm1 + 0x2000 + i * 4);
	}
	wmb();

	/* T1: GP0 TCSM0->TCSM1 baseline */
	rc = gp_run(gp0, tcsm1 + 0x7F00, TCSM1_PHYS_BASE + 0x7F00,
	            TCSM0_PHYS_BASE + 0x1000, TCSM1_PHYS_BASE + 0x1000,
	            GP_STRD(256, 0, 256), GP_UNIT(1, 256, 256), &dcs, &us);
	errs = 0;
	for (i = 0; i < 64; i++)
		if (readl(tcsm1 + 0x1000 + i * 4) != (0xCAFE0000U | (u32)i)) errs++;
	printk(KERN_INFO "[dmagp] T1 GP0(TCSM0->TCSM1): rc=%d dcs=%08x us=%lld errs=%d w0=%08x\n",
	       rc, dcs, (long long)us, errs, readl(tcsm1 + 0x1000));

	/* T2: GP0 DDR2->TCSM1 and TCSM1->DDR2 */
	rc = gp_run(gp0, tcsm1 + 0x7F00, TCSM1_PHYS_BASE + 0x7F00,
	            (u32)buf_phys, TCSM1_PHYS_BASE + 0x2000,
	            GP_STRD(256, 0, 256), GP_UNIT(1, 256, 256), &dcs, &us);
	errs = 0;
	for (i = 0; i < 64; i++)
		if (readl(tcsm1 + 0x2000 + i * 4) != (0x5A000000U | (u32)i)) errs++;
	printk(KERN_INFO "[dmagp] T2a GP0(DDR2->TCSM1): rc=%d dcs=%08x us=%lld errs=%d w0=%08x w63=%08x\n",
	       rc, dcs, (long long)us, errs, readl(tcsm1 + 0x2000), readl(tcsm1 + 0x2000 + 252));
	if (rc == 0 && errs == 0) gp0_ddr_ok = 1;

	rc = gp_run(gp0, tcsm1 + 0x7F40, TCSM1_PHYS_BASE + 0x7F40,
	            TCSM1_PHYS_BASE + 0x1000, (u32)buf_phys + 16384,
	            GP_STRD(256, 0, 256), GP_UNIT(1, 256, 256), &dcs, &us);
	errs = 0;
	for (i = 0; i < 64; i++)
		if (buf_virt[4096 + i] != (0xCAFE0000U | (u32)i)) errs++;
	printk(KERN_INFO "[dmagp] T2b GP0(TCSM1->DDR2): rc=%d dcs=%08x us=%lld errs=%d w0=%08x w63=%08x\n",
	       rc, dcs, (long long)us, errs, buf_virt[4096], buf_virt[4096 + 63]);
	if (rc != 0 || errs != 0) gp0_ddr_ok = 0;

	/* T3: GP1 DDR2->TCSM1 and TCSM1->DDR2 */
	for (i = 0; i < 64; i++) {
		writel(0x22222222U, tcsm1 + 0x2000 + i * 4);
		buf_virt[4096 + i] = 0x44444444U;
	}
	wmb();
	rc = gp_run(gp1, tcsm1 + 0x7F80, TCSM1_PHYS_BASE + 0x7F80,
	            (u32)buf_phys, TCSM1_PHYS_BASE + 0x2000,
	            GP_STRD(256, 0, 256), GP_UNIT(1, 256, 256), &dcs, &us);
	errs = 0;
	for (i = 0; i < 64; i++)
		if (readl(tcsm1 + 0x2000 + i * 4) != (0x5A000000U | (u32)i)) errs++;
	printk(KERN_INFO "[dmagp] T3a GP1(DDR2->TCSM1): rc=%d dcs=%08x us=%lld errs=%d w0=%08x w63=%08x\n",
	       rc, dcs, (long long)us, errs, readl(tcsm1 + 0x2000), readl(tcsm1 + 0x2000 + 252));
	if (rc == 0 && errs == 0) gp1_ddr_ok = 1;

	rc = gp_run(gp1, tcsm1 + 0x7F80, TCSM1_PHYS_BASE + 0x7F80,
	            TCSM1_PHYS_BASE + 0x1000, (u32)buf_phys + 16384,
	            GP_STRD(256, 0, 256), GP_UNIT(1, 256, 256), &dcs, &us);
	errs = 0;
	for (i = 0; i < 64; i++)
		if (buf_virt[4096 + i] != (0xCAFE0000U | (u32)i)) errs++;
	printk(KERN_INFO "[dmagp] T3b GP1(TCSM1->DDR2): rc=%d dcs=%08x us=%lld errs=%d w0=%08x w63=%08x\n",
	       rc, dcs, (long long)us, errs, buf_virt[4096], buf_virt[4096 + 63]);
	if (rc != 0 || errs != 0) gp1_ddr_ok = 0;

	/* T4: GP2 DDR2->TCSM1 and TCSM1->DDR2 */
	for (i = 0; i < 64; i++) {
		writel(0x22222222U, tcsm1 + 0x2000 + i * 4);
		buf_virt[4096 + i] = 0x44444444U;
	}
	wmb();
	rc = gp_run(gp2, tcsm1 + 0x7FC0, TCSM1_PHYS_BASE + 0x7FC0,
	            (u32)buf_phys, TCSM1_PHYS_BASE + 0x2000,
	            GP_STRD(256, 0, 256), GP_UNIT(1, 256, 256), &dcs, &us);
	errs = 0;
	for (i = 0; i < 64; i++)
		if (readl(tcsm1 + 0x2000 + i * 4) != (0x5A000000U | (u32)i)) errs++;
	printk(KERN_INFO "[dmagp] T4a GP2(DDR2->TCSM1): rc=%d dcs=%08x us=%lld errs=%d w0=%08x w63=%08x\n",
	       rc, dcs, (long long)us, errs, readl(tcsm1 + 0x2000), readl(tcsm1 + 0x2000 + 252));
	if (rc == 0 && errs == 0) gp2_ddr_ok = 1;

	rc = gp_run(gp2, tcsm1 + 0x7FC0, TCSM1_PHYS_BASE + 0x7FC0,
	            TCSM1_PHYS_BASE + 0x1000, (u32)buf_phys + 16384,
	            GP_STRD(256, 0, 256), GP_UNIT(1, 256, 256), &dcs, &us);
	errs = 0;
	for (i = 0; i < 64; i++)
		if (buf_virt[4096 + i] != (0xCAFE0000U | (u32)i)) errs++;
	printk(KERN_INFO "[dmagp] T4b GP2(TCSM1->DDR2): rc=%d dcs=%08x us=%lld errs=%d w0=%08x w63=%08x\n",
	       rc, dcs, (long long)us, errs, buf_virt[4096], buf_virt[4096 + 63]);
	if (rc != 0 || errs != 0) gp2_ddr_ok = 0;

	/* T5: 2D Strided PS1 VRAM Strip Benchmarks on whichever GP passed DDR2! */
	if (gp0_ddr_ok || gp1_ddr_ok || gp2_ddr_ok) {
		void __iomem *gpx = gp1_ddr_ok ? gp1 : (gp0_ddr_ok ? gp0 : gp2);
		u32 gpx_phys = gp1_ddr_ok ? DMAGP1_PHYS_BASE : (gp0_ddr_ok ? DMAGP0_PHYS_BASE : DMAGP2_PHYS_BASE);
		const char *gpx_name = gp1_ddr_ok ? "GP1" : (gp0_ddr_ok ? "GP0" : "GP2");
		printk(KERN_INFO "[dmagp] DDR2 UNLOCKED! Running 2D PS1 VRAM bench on %s (%08x)\n", gpx_name, gpx_phys);

		bench_2d_strip("320x16_NML", gpx, tcsm1, buf_virt, buf_phys, 640, 16, GP_FRM_NML);
		bench_2d_strip("320x16_2K ", gpx, tcsm1, buf_virt, buf_phys, 640, 16, GP_FRM_2K);
		bench_2d_strip("512x16_NML", gpx, tcsm1, buf_virt, buf_phys, 1024, 16, GP_FRM_NML);
		bench_2d_strip("512x16_2K ", gpx, tcsm1, buf_virt, buf_phys, 1024, 16, GP_FRM_2K);

		/* T6: AUX Core directly triggers GPx DDR2 -> TCSM1 transfer! */
		/* Descriptor at TCSM1+0x7F00: DDR2(buf_phys) -> TCSM1+0x2000, 256B */
		for (i = 0; i < 64; i++) {
			buf_virt[i] = 0xA0B00000U | (u32)i;
			writel(0x77777777U, tcsm1 + 0x2000 + i * 4);
		}
		writel((u32)buf_phys,          tcsm1 + 0x7F00);
		writel(TCSM1_PHYS_BASE+0x2000, tcsm1 + 0x7F04);
		writel(GP_STRD(256, 0, 256),   tcsm1 + 0x7F08);
		writel(GP_UNIT(1, 256, 256),   tcsm1 + 0x7F0C);
		writel(0, tcsm0 + 0x0000);
		writel(0, tcsm0 + 0x0004);
		{
			/* MIPS32 little-endian AUX stub at TCSM1+0x0000 (0x132C0000):
			 *   t0 = gpx_phys (lui t0, gpx_phys>>16)
			 *   t1 = 0x132C7F00 (desc_phys)
			 *   sw t1, 0(t0)       # GP_DHA = desc_phys
			 *   ori t2, zero, 1
			 *   sw t2, 4(t0)       # GP_DCS = 1 (start)
			 *   lw t3, 0(t0)       # read barrier
			 * poll:
			 *   lw t3, 4(t0)       # read GP_DCS
			 *   andi t4, t3, 4
			 *   beq t4, zero, poll
			 *   nop
			 *   lui t5, 0x132B     # TCSM0
			 *   lui t6, 0xA0B1
			 *   ori t6, t6, 0xC2D3
			 *   sw t6, 0(t5)       # TCSM0[0] = 0xA0B1C2D3
			 *   sw t3, 4(t5)       # TCSM0[4] = final GP_DCS
			 * halt:
			 *   b halt
			 *   nop
			 */
			u32 gpx_hi = (gpx_phys >> 16) & 0xFFFFU;
			u32 code[] = {
				0x3C080000U | gpx_hi,  /* lui  t0, gpx_hi        */
				0x3C09132CU,           /* lui  t1, 0x132C        */
				0x35297F00U,           /* ori  t1, t1, 0x7F00    */
				0xAD090000U,           /* sw   t1, 0(t0)         */
				0x340A0001U,           /* ori  t2, zero, 1       */
				0xAD0A0004U,           /* sw   t2, 4(t0)         */
				0x8D0B0000U,           /* lw   t3, 0(t0)         */
				/* poll (index 7): */
				0x8D0B0004U,           /* lw   t3, 4(t0)         */
				0x316C0004U,           /* andi t4, t3, 4         */
				0x1180FFFDU,           /* beq  t4, zero, -3 (idx7)*/
				0x00000000U,           /* nop                    */
				0x3C0D132BU,           /* lui  t5, 0x132B        */
				0x3C0EA0B1U,           /* lui  t6, 0xA0B1        */
				0x35CEC2D3U,           /* ori  t6, t6, 0xC2D3    */
				0xADAE0000U,           /* sw   t6, 0(t5)         */
				0xADAB0004U,           /* sw   t3, 4(t5)         */
				/* halt: */
				0x1000FFFFU,           /* b    halt              */
				0x00000000U,           /* nop                    */
			};
			for (i = 0; i < (int)(sizeof(code) / sizeof(code[0])); i++)
				writel(code[i], tcsm1 + i * 4);
			wmb();
			writel(AUX_CTRL_NMI_RESETS | AUX_CTRL_NMI, aux_base + REG_AUX_CTRL);
			timeout = 20000;
			while (readl(tcsm0 + 0x0000) != 0xA0B1C2D3U && --timeout > 0)
				udelay(1);
			writel(AUX_CTRL_SW_RESET, aux_base + REG_AUX_CTRL);
			udelay(10);

			errs = 0;
			for (i = 0; i < 64; i++)
				if (readl(tcsm1 + 0x2000 + i * 4) != (0xA0B00000U | (u32)i)) errs++;
			printk(KERN_INFO "[dmagp] T6 AUX->%s(DDR2->TCSM1): sig=%08x dcs=%08x to=%d errs=%d w0=%08x w63=%08x\n",
			       gpx_name, readl(tcsm0 + 0x0000), readl(tcsm0 + 0x0004),
			       timeout, errs, readl(tcsm1 + 0x2000), readl(tcsm1 + 0x2000 + 252));
		}
	}

cleanup:
	if (vputlb) {
		for (i = 0; i < 8; i++)
			writel(0, vputlb + i * 4);
		wmb();
		iounmap(vputlb);
	}
	if (aux_base) {
		writel(AUX_CTRL_SW_RESET, aux_base + REG_AUX_CTRL);
		udelay(10);
		iounmap(aux_base);
	}
	if (tcsm1) iounmap(tcsm1);
	if (tcsm0) iounmap(tcsm0);
	if (gp2)   iounmap(gp2);
	if (gp1)   iounmap(gp1);
	if (gp0)   iounmap(gp0);
	if (orig_lcr & LCR_PDAHB1)
		REG_CPM_LCR |= LCR_PDAHB1;
	REG_CPM_CLKGR1 |= (orig_clkgr1 & mask_clkgr1);
	REG_CPM_CLKGR0 |= (orig_clkgr0 & CLKGR0_MDMA);
	if (buf_virt)
		dma_free_coherent(NULL, 65536, buf_virt, buf_phys);
	return 0;
}

static void __exit dmagp0_probe_exit(void) {}
module_init(dmagp0_probe_init);
module_exit(dmagp0_probe_exit);
