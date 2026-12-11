#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <asm/jzsoc.h>

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("JZ4760B Vivante GC200 live silicon probe");

#define GC200_PHYS_BASE  0x13040000UL
#define GC200_MMIO_SIZE  0x40000UL
#define GPU_CLK_MAX      250000000U

static int __init gc200_probe_init(void)
{
	void __iomem *base;
	unsigned int pll_clk, gpu_clk = 0, div, gpucdr_val = 0;
	int use_pll1 = 1;
	u32 clk_ctrl, idle, ident, feat, model, rev, date, rtime, mf0, mf1, mf2, mf3;

	pll_clk = cpm_get_pllout1();
	if (pll_clk == 0) {
		pll_clk = cpm_get_pllout();
		if ((INREG32(CPM_CPCCR) & CPCCR_PCS) == 0)
			pll_clk /= 2;
		use_pll1 = 0;
	}

	for (div = 1; div <= ((GPUCDR_GPUDIV_MASK >> GPUCDR_GPUDIV_LSB) + 1); div++) {
		gpu_clk = pll_clk / div;
		if (gpu_clk < GPU_CLK_MAX)
			break;
	}

	cpm_stop_clock(CGM_GPU);
	gpucdr_val = (div - 1);
	if (use_pll1)
		gpucdr_val |= (1U << 31);
	REG_CPM_GPUCDR = gpucdr_val;
	cpm_start_clock(CGM_GPU);
	udelay(1000);

	printk(KERN_INFO "[gc200_probe] Enabled GPU clock: PLL%d=%u MHz, div=%u -> GPU_CLK=%u MHz (GPUCDR=0x%08x)\n",
	       use_pll1, pll_clk / 1000000, div, gpu_clk / 1000000, REG_CPM_GPUCDR);

	base = ioremap_nocache(GC200_PHYS_BASE, GC200_MMIO_SIZE);
	if (!base) {
		printk(KERN_ERR "[gc200_probe] ioremap_nocache failed!\n");
		cpm_stop_clock(CGM_GPU);
		return -ENOMEM;
	}

	/* Ensure GPU is not isolated (bit 12 = 0) and full clock scale */
	clk_ctrl = readl(base + 0x0000);
	idle     = readl(base + 0x0004);
	ident    = readl(base + 0x0018);
	feat     = readl(base + 0x001C);
	model    = readl(base + 0x0020);
	rev      = readl(base + 0x0024);
	date     = readl(base + 0x0028);
	rtime    = readl(base + 0x002C);
	mf0      = readl(base + 0x0034);
	mf1      = readl(base + 0x0074);
	mf2      = readl(base + 0x0088);
	mf3      = readl(base + 0x008C);

	printk(KERN_INFO "[gc200_probe] AQHiClockControl = 0x%08x\n", clk_ctrl);
	printk(KERN_INFO "[gc200_probe] AQHiIdle         = 0x%08x\n", idle);
	printk(KERN_INFO "[gc200_probe] ChipIdentity     = 0x%08x\n", ident);
	printk(KERN_INFO "[gc200_probe] ChipModel        = 0x%08x\n", model);
	printk(KERN_INFO "[gc200_probe] ChipRevision     = 0x%08x\n", rev);
	printk(KERN_INFO "[gc200_probe] ChipDate/Time    = 0x%08x / 0x%08x\n", date, rtime);
	printk(KERN_INFO "[gc200_probe] ChipFeatures     = 0x%08x\n", feat);
	printk(KERN_INFO "[gc200_probe] MinorFeatures0..3= 0x%08x 0x%08x 0x%08x 0x%08x\n",
	       mf0, mf1, mf2, mf3);

	iounmap(base);
	/* Gate clock back OFF immediately so zero extra battery is used */
	cpm_stop_clock(CGM_GPU);
	printk(KERN_INFO "[gc200_probe] Probe complete; GPU clock gated back OFF.\n");
	return 0;
}

static void __exit gc200_probe_exit(void)
{
	printk(KERN_INFO "[gc200_probe] Unloaded.\n");
}

module_init(gc200_probe_init);
module_exit(gc200_probe_exit);
