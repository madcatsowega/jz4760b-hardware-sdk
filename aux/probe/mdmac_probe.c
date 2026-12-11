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
MODULE_DESCRIPTION("JZ4760B MDMAC (0x13030000) DDR2<->TCSM0 burst & AUX reachability probe");

#define AUX_PHYS_BASE    0x132A0000UL
#define TCSM0_PHYS_BASE  0x132B0000UL
#define TCSM1_PHYS_BASE  0x132C0000UL
#define MDMAC_PHYS_BASE  0x13030000UL

#define REG_AUX_CTRL         0x00
#define AUX_CTRL_NMI_RESETS  (1U << 2)
#define AUX_CTRL_NMI         (1U << 1)
#define AUX_CTRL_SW_RESET    (1U << 0)

/* Tiny AUX program at 0xF4000000:
 * Reads MDMAC_DMACR (0x13030300) -> writes result to TCSM1[0x104],
 * writes "MDM1" to TCSM1[0x100], spins. */
static const u32 aux_mdmac_probe_code[] = {
	0x3C08F400U, /* lui $t0, 0xF400 */
	0x3C0A1303U, /* lui $t2, 0x1303 */
	0x8D4B0300U, /* lw  $t3, 0x300($t2)  (MDMAC_DMACR) */
	0xAD0B0104U, /* sw  $t3, 0x104($t0) */
	0x3C094D44U, /* lui $t1, 0x4D44 */
	0x35294D31U, /* ori $t1, $t1, 0x4D31 ("MDM1") */
	0xAD090100U, /* sw  $t1, 0x100($t0) */
	0x1000FFFFU, /* b self */
	0x00000000U,
};

static int mdmac_copy_sync(void __iomem *mdma, u32 src_phys, u32 dst_phys, u32 bytes)
{
	int timeout = 500000;

	/* Reset channel 0 */
	writel(0, mdma + 0x10); /* DCCSR(0) = 0 */
	writel(src_phys, mdma + 0x00); /* DSAR(0) */
	writel(dst_phys, mdma + 0x04); /* DTAR(0) */
	writel(bytes >> 5, mdma + 0x08); /* DTCR(0): count of 32-byte units */
	writel(DMAC_DRSR_RS_AUTO, mdma + 0x0c); /* DRSR(0) = AUTO */
	/* SAI | DAI | SWDH_32 | DWDH_32 | DS_32BYTE */
	writel(DMAC_DCMD_SAI | DMAC_DCMD_DAI |
	       DMAC_DCMD_SWDH_32 | DMAC_DCMD_DWDH_32 |
	       DMAC_DCMD_DS_32BYTE, mdma + 0x14); /* DCMD(0) */
	wmb();
	/* NDES (no descriptor) | EN */
	writel(DMAC_DCCSR_NDES | DMAC_DCCSR_EN, mdma + 0x10);

	while (!(readl(mdma + 0x10) & (DMAC_DCCSR_TT | DMAC_DCCSR_AR | DMAC_DCCSR_HLT))) {
		if (--timeout <= 0)
			return -1;
	}
	return (int)readl(mdma + 0x10);
}

static int __init mdmac_probe_init(void)
{
	void __iomem *aux_base = NULL, *tcsm0 = NULL, *tcsm1 = NULL, *mdma = NULL;
	u32 *buf_virt = NULL;
	dma_addr_t buf_phys = 0;
	u32 orig_clkgr0, orig_clkgr1, orig_lcr;
	u32 aux_mask = CLKGR1_AUX | CLKGR1_AHB1 | CLKGR1_SRAM;
	int i, st, errs = 0, timeout;
	ktime_t t0, t1;
	s64 us_in = 0, us_out = 0;

	orig_clkgr0 = REG_CPM_CLKGR0;
	orig_clkgr1 = REG_CPM_CLKGR1;
	orig_lcr    = REG_CPM_LCR;

	buf_virt = dma_alloc_coherent(NULL, 65536, &buf_phys, GFP_KERNEL);
	if (!buf_virt)
		return -ENOMEM;

	/* Ungate MDMAC + AUX/AHB1/SRAM */
	REG_CPM_CLKGR0 &= ~CLKGR0_MDMA;
	REG_CPM_CLKGR1 &= ~aux_mask;
	udelay(10);
	if (orig_lcr & LCR_PDAHB1) {
		REG_CPM_LCR &= ~LCR_PDAHB1;
		timeout = 10000;
		while ((REG_CPM_LCR & LCR_PDAHB1S) && --timeout > 0)
			udelay(1);
	}

	aux_base = ioremap_nocache(AUX_PHYS_BASE, 0x20);
	tcsm0    = ioremap_nocache(TCSM0_PHYS_BASE, 0x4000);
	tcsm1    = ioremap_nocache(TCSM1_PHYS_BASE, 0x8000);
	mdma     = ioremap_nocache(MDMAC_PHYS_BASE, 0x400);
	if (!aux_base || !tcsm0 || !tcsm1 || !mdma)
		goto cleanup;

	writel(AUX_CTRL_SW_RESET, aux_base + REG_AUX_CTRL);
	udelay(10);

	/* Enable MDMAC globally + channel 0 clock */
	writel(0x07, mdma + 0x310); /* DMACKE: enable ch 0..2 clocks */
	writel(DMAC_DMACR_DMAE, mdma + 0x300); /* DMACR: DMAE */
	wmb();

	/* Fill 16 KB pattern in DDR2, zero TCSM0 */
	for (i = 0; i < 4096; i++) {
		buf_virt[i] = 0xA5000000U | (u32)i;
		buf_virt[4096 + i] = 0;
		writel(0, tcsm0 + i * 4);
	}
	wmb();

	/* Test 1A: DDR2 -> TCSM0 (16 KB, 32-byte bursts) */
	t0 = ktime_get();
	st = mdmac_copy_sync(mdma, (u32)buf_phys, TCSM0_PHYS_BASE, 16384);
	t1 = ktime_get();
	us_in = ktime_to_us(ktime_sub(t1, t0));
	for (i = 0; i < 4096; i++) {
		if (readl(tcsm0 + i * 4) != (0xA5000000U | (u32)i))
			errs++;
	}

	/* Test 1B: TCSM0 -> DDR2+16KB (16 KB, 32-byte bursts) */
	t0 = ktime_get();
	st = mdmac_copy_sync(mdma, TCSM0_PHYS_BASE, (u32)buf_phys + 16384, 16384);
	t1 = ktime_get();
	us_out = ktime_to_us(ktime_sub(t1, t0));
	for (i = 0; i < 4096; i++) {
		if (buf_virt[4096 + i] != (0xA5000000U | (u32)i))
			errs++;
	}

	printk(KERN_INFO "[mdmac_probe] 16KB DDR2<->TCSM0: st=0x%08x errs=%d in=%lldus out=%lldus DMACR=0x%08x\n",
	       st, errs, (long long)us_in, (long long)us_out, readl(mdma + 0x300));

	/* Test 2: Can AUX read MDMAC_DMACR at 0x13030300? */
	for (i = 0; i < ARRAY_SIZE(aux_mdmac_probe_code); i++)
		writel(aux_mdmac_probe_code[i], tcsm1 + i * 4);
	writel(0, tcsm1 + 0x100);
	writel(0xDEADBEEFU, tcsm1 + 0x104);
	wmb();
	writel(AUX_CTRL_NMI_RESETS | AUX_CTRL_NMI, aux_base + REG_AUX_CTRL);
	msleep(10);
	writel(AUX_CTRL_SW_RESET, aux_base + REG_AUX_CTRL);
	udelay(10);

	printk(KERN_INFO "[mdmac_probe] AUX->MDMAC: magic=0x%08x aux_read_DMACR=0x%08x (expected 0x%08x)\n",
	       readl(tcsm1 + 0x100), readl(tcsm1 + 0x104), readl(mdma + 0x300));

cleanup:
	if (mdma) {
		writel(0, mdma + 0x10);
		writel(0, mdma + 0x300);
		iounmap(mdma);
	}
	if (tcsm1)    iounmap(tcsm1);
	if (tcsm0)    iounmap(tcsm0);
	if (aux_base) iounmap(aux_base);
	if (orig_lcr & LCR_PDAHB1)
		REG_CPM_LCR |= LCR_PDAHB1;
	REG_CPM_CLKGR1 |= (orig_clkgr1 & aux_mask);
	REG_CPM_CLKGR0 |= (orig_clkgr0 & CLKGR0_MDMA);
	if (buf_virt)
		dma_free_coherent(NULL, 65536, buf_virt, buf_phys);
	return 0;
}

static void __exit mdmac_probe_exit(void) {}

module_init(mdmac_probe_init);
module_exit(mdmac_probe_exit);
