#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <asm/jzsoc.h>

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("JZ4760B AUX SRAM (0x132D0000), DRAM window, and DMAGP0 probe");

#define HARB1_PHYS_BASE  0x13200000UL
#define DMAGP0_PHYS_BASE 0x13210000UL
#define AUX_PHYS_BASE    0x132A0000UL
#define TCSM0_PHYS_BASE  0x132B0000UL
#define TCSM1_PHYS_BASE  0x132C0000UL
#define SRAM_PHYS_BASE   0x132D0000UL

#define REG_AUX_CTRL         0x00
#define AUX_CTRL_NMI_RESETS  (1U << 2)
#define AUX_CTRL_NMI         (1U << 1)
#define AUX_CTRL_SW_RESET    (1U << 0)

/*
 * Probe from AUX @ 0xF4000000:
 *  - Write "SR0P" to 0x132D0000 (SRAM)
 *  - Try DRAM @ (0x20000000 | phys) -> write "DR20", read +4 -> TCSM1[0x108]
 *  - Try DRAM @ (0x00000000 | phys) with ALL AHB1/VPU clocks ungated -> write "DR00", read +4 -> TCSM1[0x10C]
 *  - Read AUX_MSG_ACK / CORE_MSG / DMAGP0 regs
 */
static const u32 aux_probe2_code[] = {
	0x3C08F400U, /* lui $t0, 0xF400 */
	/* SRAM @ 0x132D0000 */
	0x3C0B132DU, /* lui $t3, 0x132D */
	0x3C095352U, /* lui $t1, 0x5352 */
	0x35293050U, /* ori $t1, $t1, 0x3050 ("SR0P") */
	0xAD690000U, /* sw  $t1, 0($t3) */
	/* DRAM @ 0x20000000 | phys */
	0x8D0E0120U, /* lw  $t6, 0x120($t0) */
	0x3C0F2000U, /* lui $t7, 0x2000 */
	0x01CF7825U, /* or  $t7, $t6, $t7 */
	0x3C094452U, /* lui $t1, 0x4452 */
	0x35293230U, /* ori $t1, $t1, 0x3230 ("DR20") */
	0xADE90000U, /* sw  $t1, 0($t7) */
	0x8DE90004U, /* lw  $t1, 4($t7) */
	0xAD090108U, /* sw  $t1, 0x108($t0) */
	/* DRAM @ 0x00000000 | phys */
	0x3C094452U, /* lui $t1, 0x4452 */
	0x35293030U, /* ori $t1, $t1, 0x3030 ("DR00") */
	0xADC90008U, /* sw  $t1, 8($t6) */
	0x8DC9000CU, /* lw  $t1, 12($t6) */
	0xAD09010CU, /* sw  $t1, 0x10C($t0) */
	/* Done magic "AUX4" + loop */
	0x3C094155U,
	0x35295834U,
	0xAD090100U,
	0x1000FFFFU, /* b self */
	0x00000000U,
};

static int __init aux_probe_init(void)
{
	void __iomem *harb1 = NULL, *gp0 = NULL, *aux_base = NULL, *tcsm1 = NULL, *sram = NULL;
	u32 *dma_virt = NULL;
	dma_addr_t dma_phys = 0;
	u32 orig_clkgr1, orig_lcr, mask_clkgr1;
	int i, timeout;

	orig_clkgr1 = REG_CPM_CLKGR1;
	orig_lcr    = REG_CPM_LCR;

	dma_virt = dma_alloc_coherent(NULL, 4096, &dma_phys, GFP_KERNEL);
	if (!dma_virt) return -ENOMEM;
	dma_virt[0] = 0;
	dma_virt[1] = 0x11223344U;
	dma_virt[2] = 0;
	dma_virt[3] = 0x55667788U;

	/* Ungate full VPU/AHB1 block like tcsm.c */
	mask_clkgr1 = CLKGR1_AUX | CLKGR1_OSD | CLKGR1_AHB1 | CLKGR1_CABAC |
	              CLKGR1_SRAM | CLKGR1_DCT | CLKGR1_DBLK | CLKGR1_MC | CLKGR1_BDMA;
	REG_CPM_CLKGR1 &= ~mask_clkgr1;
	udelay(10);
	if (orig_lcr & LCR_PDAHB1) {
		REG_CPM_LCR &= ~LCR_PDAHB1;
		timeout = 10000;
		while ((REG_CPM_LCR & LCR_PDAHB1S) && --timeout > 0)
			udelay(1);
	}

	harb1    = ioremap_nocache(HARB1_PHYS_BASE, 0x100);
	gp0      = ioremap_nocache(DMAGP0_PHYS_BASE, 0x100);
	aux_base = ioremap_nocache(AUX_PHYS_BASE, 0x20);
	tcsm1    = ioremap_nocache(TCSM1_PHYS_BASE, 0xC000);
	sram     = ioremap_nocache(SRAM_PHYS_BASE, 0x8000);
	if (!harb1 || !gp0 || !aux_base || !tcsm1 || !sram) goto cleanup;

	writel(AUX_CTRL_SW_RESET, aux_base + REG_AUX_CTRL);
	udelay(20);

	/* Test SRAM size (0x132D0000 + 0, + 0x3FFC, + 0x6FFC) */
	writel(0x11111111U, sram + 0x0000);
	writel(0x22222222U, sram + 0x3FFC);
	writel(0x33333333U, sram + 0x6FFC);
	printk(KERN_INFO "[aux_probe] SRAM@132D: [0]=0x%08x [16K-4]=0x%08x [28K-4]=0x%08x\n",
	       readl(sram + 0x0000), readl(sram + 0x3FFC), readl(sram + 0x6FFC));
	printk(KERN_INFO "[aux_probe] HARB1[0..C]=0x%08x 0x%08x 0x%08x 0x%08x GP0[0..C]=0x%08x 0x%08x 0x%08x 0x%08x\n",
	       readl(harb1 + 0), readl(harb1 + 4), readl(harb1 + 8), readl(harb1 + 12),
	       readl(gp0 + 0), readl(gp0 + 4), readl(gp0 + 8), readl(gp0 + 12));

	writel(0, sram + 0x0000);
	for (i = 0; i < ARRAY_SIZE(aux_probe2_code); i++)
		writel(aux_probe2_code[i], tcsm1 + i * 4);
	writel(0, tcsm1 + 0x100);
	writel(0, tcsm1 + 0x108);
	writel(0, tcsm1 + 0x10C);
	writel((u32)dma_phys, tcsm1 + 0x120);

	writel(AUX_CTRL_NMI_RESETS | AUX_CTRL_NMI, aux_base + REG_AUX_CTRL);
	msleep(20);
	writel(AUX_CTRL_SW_RESET, aux_base + REG_AUX_CTRL);
	udelay(20);

	printk(KERN_INFO "[aux_probe] AUX4=%08x SRAM_AUX=%08x DR20_wr=%08x DR20_rd=%08x DR00_wr=%08x DR00_rd=%08x\n",
	       readl(tcsm1 + 0x100), readl(sram + 0x0000),
	       dma_virt[0], readl(tcsm1 + 0x108),
	       dma_virt[2], readl(tcsm1 + 0x10C));

cleanup:
	if (sram)     iounmap(sram);
	if (tcsm1)    iounmap(tcsm1);
	if (aux_base) iounmap(aux_base);
	if (gp0)      iounmap(gp0);
	if (harb1)    iounmap(harb1);
	if (orig_lcr & LCR_PDAHB1)
		REG_CPM_LCR |= LCR_PDAHB1;
	REG_CPM_CLKGR1 |= (orig_clkgr1 & mask_clkgr1);
	if (dma_virt)
		dma_free_coherent(NULL, 4096, dma_virt, dma_phys);
	return 0;
}

static void __exit aux_probe_exit(void) {}
module_init(aux_probe_init);
module_exit(aux_probe_exit);
