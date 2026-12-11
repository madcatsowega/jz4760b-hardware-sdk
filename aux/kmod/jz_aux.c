#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/io.h>
#include <linux/uaccess.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/pagemap.h>
#include <linux/delay.h>
#include <linux/proc_fs.h>
#include <linux/timer.h>
#include <linux/spinlock.h>
#include <asm/atomic.h>
#include <linux/mutex.h>
#include <linux/dma-mapping.h>
#include <asm/jzsoc.h>
#include <asm/pgtable.h>

#include "jz_aux_uapi.h"

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Sean Baker");
MODULE_DESCRIPTION("Ingenic JZ4760B 330MHz AUX/VPU XBurst Coprocessor + VPUTLB/DMAGP1 DDR2 DMA Driver (/dev/jz_aux)");

#define REG_AUX_CTRL         0x00
#define REG_AUX_MSG_ACK      0x10
#define REG_AUX_MSG          0x14
#define REG_CORE_MSG_ACK     0x18
#define REG_CORE_MSG         0x1C

#define AUX_CTRL_SLEEP       (1U << 31)
#define AUX_CTRL_MSG_IRQ_EN  (1U << 3)
#define AUX_CTRL_NMI_RESETS  (1U << 2)
#define AUX_CTRL_NMI         (1U << 1)
#define AUX_CTRL_SW_RESET    (1U << 0)

#define GP_DCS_OFST          0x04
#define GP_DCS_ENDF          0x04U

/* JZ4760B VPUTLB (0x13240000): 8 x 32 MB identity entries covering 0x00000000..0x0FFFFFFF.
 * Bit 6 on entry 0 is the global VPUTLB enable bit (empirically verified on silicon). */
#define VPUTLB_PSIZE_32M     3U
#define VPUTLB_ENTRY(valid, psize, vtag, ptag) \
	((((u32)(valid) & 1U) << 0) | (((u32)(psize) & 3U) << 1) | (1U << 6) | \
	 (((u32)(ptag) & 0x3FFU) << 12) | (((u32)(vtag) & 0x3FFU) << 22))

#define AUX_CLKGR0_MASK (CLKGR0_MDMA)
#define AUX_CLKGR1_MASK (CLKGR1_AUX | CLKGR1_OSD | CLKGR1_AHB1 | CLKGR1_CABAC | \
                         CLKGR1_SRAM | CLKGR1_DCT | CLKGR1_ME | CLKGR1_DBLK | \
                         CLKGR1_MC | CLKGR1_BDMA)

struct jz_aux_dma_slot {
	int in_use;
	u32 flags;
	u32 order;
	u32 alloc_size;
	unsigned long kaddr;     /* KSEG0 cached virtual address (for dma_cache_* & free_pages) */
	void *coherent_vaddr;    /* KSEG1 uncached address (only when JZ_AUX_DMA_UNCACHED) */
	dma_addr_t phys_addr;    /* DDR2 physical address (< 0x10000000) */
};

struct jz_aux_dev {
	void __iomem *ctrl;
	void __iomem *tcsm0;
	void __iomem *tcsm1;
	void __iomem *sram;
	void __iomem *gp1;
	void __iomem *vputlb;
	struct jz_aux_info info;
	struct mutex lock;
	struct file *owner;
	struct file *bg_owner;
	int powered;
	u32 saved_clkgr0;
	u32 saved_clkgr1;
	u32 saved_lcr;

	struct jz_aux_dma_slot dma_slots[JZ_AUX_MAX_DMA_BUFS];
	struct jz_aux_dma_slot bg_dma;

	/* Pinned read-only userspace pages for zero-copy DMAGP1 scatter-gather */
	struct page **pinned_pages;
	u32           pinned_npages;

	struct timer_list stat_timer;
	spinlock_t stat_lock;
	u64 sample_total;
	u64 sample_busy;
	u32 last_jobs;
	u32 last_magic;
};

static struct jz_aux_dev g_aux;

static void jz_aux_dma_free_ptr_locked(struct jz_aux_dma_slot *ds)
{
	if (!ds->in_use)
		return;

	if (ds->flags & JZ_AUX_DMA_UNCACHED) {
		if (ds->coherent_vaddr)
			dma_free_coherent(NULL, ds->alloc_size, ds->coherent_vaddr, ds->phys_addr);
	} else {
		if (ds->kaddr)
			free_pages(ds->kaddr, ds->order);
	}
	memset(ds, 0, sizeof(*ds));
}

static void jz_aux_dma_free_slot_locked(u32 slot)
{
	if (slot == JZ_AUX_MAX_DMA_BUFS) {
		jz_aux_dma_free_ptr_locked(&g_aux.bg_dma);
		return;
	}
	if (slot >= JZ_AUX_MAX_DMA_BUFS)
		return;
	jz_aux_dma_free_ptr_locked(&g_aux.dma_slots[slot]);
}

static void jz_aux_unpin_pages_locked(void)
{
	u32 i;
	if (!g_aux.pinned_pages)
		return;
	for (i = 0; i < g_aux.pinned_npages; i++) {
		if (g_aux.pinned_pages[i])
			page_cache_release(g_aux.pinned_pages[i]);
	}
	vfree(g_aux.pinned_pages);
	g_aux.pinned_pages  = NULL;
	g_aux.pinned_npages = 0;
}

static int jz_aux_pin_pages_locked(struct jz_aux_pin_pages *req)
{
	u32 npages, i, chunk;
	int got;
	struct page **pages;
	u32 *tmp_phys;

	if ((req->user_vaddr & (PAGE_SIZE - 1U)) != 0 ||
	    req->size_bytes == 0 ||
	    (req->size_bytes & (PAGE_SIZE - 1U)) != 0 ||
	    req->size_bytes > (96U * 1024U * 1024U))
		return -EINVAL;

	npages = req->size_bytes >> PAGE_SHIFT;
	jz_aux_unpin_pages_locked();

	pages = vmalloc((unsigned long)npages * sizeof(struct page *));
	if (!pages)
		return -ENOMEM;

	tmp_phys = kmalloc(1024U * sizeof(u32), GFP_KERNEL);
	if (!tmp_phys) {
		vfree(pages);
		return -ENOMEM;
	}

	down_read(&current->mm->mmap_sem);
	got = get_user_pages(current, current->mm,
	                     (unsigned long)req->user_vaddr, (int)npages,
	                     0 /* read-only */, 0 /* no force */, pages, NULL);
	up_read(&current->mm->mmap_sem);

	if (got != (int)npages) {
		if (got > 0) {
			for (i = 0; i < (u32)got; i++)
				page_cache_release(pages[i]);
		}
		kfree(tmp_phys);
		vfree(pages);
		return (got < 0) ? got : -EFAULT;
	}

	/* Verify all pages are within VPUTLB's 256 MB window, flush L1 D$ to DDR2,
	 * and copy physical page addresses out to userspace in 1024-entry chunks. */
	for (i = 0; i < npages; ) {
		chunk = npages - i;
		if (chunk > 1024U)
			chunk = 1024U;
		{
			u32 j;
			for (j = 0; j < chunk; j++) {
				struct page *pg = pages[i + j];
				u32 pa = (u32)page_to_phys(pg);
				if (pa + PAGE_SIZE > 0x10000000U) {
					u32 k;
					for (k = 0; k < npages; k++)
						page_cache_release(pages[k]);
					kfree(tmp_phys);
					vfree(pages);
					return -ENOMEM;
				}
				dma_cache_wback((unsigned long)page_address(pg), PAGE_SIZE);
				tmp_phys[j] = pa;
			}
		}
		if (copy_to_user((void __user *)(uintptr_t)(req->phys_list_ptr + i * sizeof(u32)),
		                 tmp_phys, chunk * sizeof(u32))) {
			u32 k;
			for (k = 0; k < npages; k++)
				page_cache_release(pages[k]);
			kfree(tmp_phys);
			vfree(pages);
			return -EFAULT;
		}
		i += chunk;
	}

	kfree(tmp_phys);
	g_aux.pinned_pages  = pages;
	g_aux.pinned_npages = npages;
	req->n_pages        = npages;
	return 0;
}

static void jz_aux_dma_free_all_locked(void)
{
	u32 i;
	for (i = 0; i < JZ_AUX_MAX_DMA_BUFS; i++)
		jz_aux_dma_free_slot_locked(i);
}

static void jz_aux_stat_timer_fn(unsigned long data)
{
	unsigned long flags;
	u32 magic, sub, done, jobs;

	spin_lock_irqsave(&g_aux.stat_lock, flags);
	if (g_aux.powered) {
		magic = readl(g_aux.sram + 0x00);
		sub   = readl(g_aux.sram + 0x04);
		done  = readl(g_aux.sram + 0x08);
		jobs  = readl(g_aux.sram + 0x0C);
		g_aux.sample_total++;
		if (magic != 0U && magic != 0xFFFFFFFFU && sub != done)
			g_aux.sample_busy++;
		g_aux.last_magic = magic;
		g_aux.last_jobs  = jobs;
		mod_timer(&g_aux.stat_timer, jiffies + 1);
	}
	spin_unlock_irqrestore(&g_aux.stat_lock, flags);
}

static int jz_aux_proc_read(char *page, char **start, off_t off,
                            int count, int *eof, void *data)
{
	unsigned long flags;
	u64 busy, total;
	u32 jobs, magic, mhz;
	int active, len;

	spin_lock_irqsave(&g_aux.stat_lock, flags);
	active = g_aux.powered ? 1 : 0;
	busy   = g_aux.sample_busy;
	total  = g_aux.sample_total;
	jobs   = g_aux.last_jobs;
	magic  = g_aux.last_magic;
	spin_unlock_irqrestore(&g_aux.stat_lock, flags);

	mhz = active ? (cpm_get_clock(CGU_HCLK) / 1000000U) : 0U;
	len = snprintf(page, PAGE_SIZE,
	               "active=%d busy=%llu total=%llu jobs=%u mhz=%u magic=0x%08x\n",
	               active, (unsigned long long)busy, (unsigned long long)total,
	               jobs, mhz, magic);
	*eof = 1;
	return len;
}

static void jz_aux_power_on(void)
{
	int i, timeout;

	if (g_aux.powered)
		return;

	g_aux.saved_clkgr0 = REG_CPM_CLKGR0;
	g_aux.saved_clkgr1 = REG_CPM_CLKGR1;
	g_aux.saved_lcr    = REG_CPM_LCR;

	REG_CPM_CLKGR0 &= ~AUX_CLKGR0_MASK;
	REG_CPM_CLKGR1 &= ~AUX_CLKGR1_MASK;
	udelay(10);

	if (g_aux.saved_lcr & LCR_PDAHB1) {
		REG_CPM_LCR &= ~LCR_PDAHB1;
		timeout = 10000;
		while ((REG_CPM_LCR & LCR_PDAHB1S) && --timeout > 0)
			udelay(1);
	}

	/* Hold AUX cleanly halted in reset */
	writel(AUX_CTRL_SW_RESET, g_aux.ctrl + REG_AUX_CTRL);
	udelay(10);

	/* Program JZ4760B VPUTLB (0x13240000): 8 x 32 MB identity map for DMAGP1 DDR2 access */
	for (i = 0; i < 8; i++) {
		u32 tag = ((u32)i * 0x02000000U) >> 22;
		writel(VPUTLB_ENTRY(1, VPUTLB_PSIZE_32M, tag, tag), g_aux.vputlb + i * 4);
	}
	wmb();

	g_aux.powered = 1;
}

static void jz_aux_power_off(void)
{
	int i, timeout;

	if (!g_aux.powered)
		return;

	/* Hold AUX in reset first so it cannot start any new DMAGP1 transfers */
	writel(AUX_CTRL_SW_RESET, g_aux.ctrl + REG_AUX_CTRL);
	udelay(10);

	/* Wait briefly for any in-flight DMAGP1 transfer to finish before cutting clocks */
	timeout = 10000;
	while (!(readl(g_aux.gp1 + GP_DCS_OFST) & GP_DCS_ENDF) && --timeout > 0)
		udelay(1);

	/* Clear VPUTLB entries cleanly */
	for (i = 0; i < 8; i++)
		writel(0, g_aux.vputlb + i * 4);
	wmb();

	if (g_aux.saved_lcr & LCR_PDAHB1)
		REG_CPM_LCR |= LCR_PDAHB1;
	REG_CPM_CLKGR1 |= (g_aux.saved_clkgr1 & AUX_CLKGR1_MASK);
	REG_CPM_CLKGR0 |= (g_aux.saved_clkgr0 & AUX_CLKGR0_MASK);

	g_aux.powered = 0;
}

static int jz_aux_open(struct inode *inode, struct file *filp)
{
	unsigned long flags;
	int is_bg = (filp->f_flags & O_NONBLOCK) ? 1 : 0;

	mutex_lock(&g_aux.lock);
	if (g_aux.owner != NULL) {
		/* Allow foreground opener to cleanly preempt a yieldable O_NONBLOCK background owner */
		if (is_bg || g_aux.owner != g_aux.bg_owner) {
			mutex_unlock(&g_aux.lock);
			return -EBUSY;
		}
		/* Halt AUX and wait for any in-flight DMAGP1 transfer to finish before handoff */
		writel(AUX_CTRL_SW_RESET, g_aux.ctrl + REG_AUX_CTRL);
		udelay(10);
		{
			int timeout = 10000;
			while (!(readl(g_aux.gp1 + GP_DCS_OFST) & GP_DCS_ENDF) && --timeout > 0)
				udelay(1);
		}
		g_aux.owner = filp;
		g_aux.bg_owner = NULL;
		spin_lock_irqsave(&g_aux.stat_lock, flags);
		g_aux.last_magic = 0;
		g_aux.last_jobs  = 0;
		spin_unlock_irqrestore(&g_aux.stat_lock, flags);
		mutex_unlock(&g_aux.lock);
		return 0;
	}

	g_aux.owner = filp;
	g_aux.bg_owner = is_bg ? filp : NULL;
	jz_aux_power_on();
	spin_lock_irqsave(&g_aux.stat_lock, flags);
	g_aux.last_magic = 0;
	g_aux.last_jobs  = 0;
	mod_timer(&g_aux.stat_timer, jiffies + 1);
	spin_unlock_irqrestore(&g_aux.stat_lock, flags);
	mutex_unlock(&g_aux.lock);
	return 0;
}

static int jz_aux_release(struct inode *inode, struct file *filp)
{
	unsigned long flags;
	int is_bg = (filp->f_flags & O_NONBLOCK) ? 1 : 0;

	mutex_lock(&g_aux.lock);
	if (is_bg) {
		if (g_aux.owner == filp) {
			int timeout = 10000;
			writel(AUX_CTRL_SW_RESET, g_aux.ctrl + REG_AUX_CTRL);
			udelay(10);
			while (!(readl(g_aux.gp1 + GP_DCS_OFST) & GP_DCS_ENDF) && --timeout > 0)
				udelay(1);
		}
		jz_aux_dma_free_ptr_locked(&g_aux.bg_dma);
	}

	if (g_aux.owner == filp) {
		spin_lock_irqsave(&g_aux.stat_lock, flags);
		g_aux.powered = 0;
		spin_unlock_irqrestore(&g_aux.stat_lock, flags);
		del_timer_sync(&g_aux.stat_timer);
		/* Re-set powered=1 briefly so jz_aux_power_off() cuts reset/DMAGP1/clocks cleanly */
		g_aux.powered = 1;
		jz_aux_power_off();
		if (!is_bg) {
			jz_aux_unpin_pages_locked();
			jz_aux_dma_free_all_locked();
		}
		g_aux.owner = NULL;
		g_aux.bg_owner = NULL;
	}
	mutex_unlock(&g_aux.lock);
	return 0;
}

static int jz_aux_load_fw(struct jz_aux_load_req *req)
{
	u32 *kbuf;
	u32 nwords, i;

	if (req->fw_size == 0 || req->fw_size > JZ_AUX_TCSM1_SIZE)
		return -EINVAL;

	kbuf = kmalloc((req->fw_size + 3U) & ~3U, GFP_KERNEL);
	if (!kbuf)
		return -ENOMEM;

	/* Zero last partial word */
	kbuf[((req->fw_size + 3U) >> 2) - 1] = 0;
	if (copy_from_user(kbuf, (const void __user *)(uintptr_t)req->fw_ptr, req->fw_size)) {
		kfree(kbuf);
		return -EFAULT;
	}

	/* Hold AUX in reset while writing firmware into TCSM1 */
	writel(AUX_CTRL_SW_RESET, g_aux.ctrl + REG_AUX_CTRL);
	udelay(10);

	nwords = (req->fw_size + 3U) >> 2;
	for (i = 0; i < nwords; i++)
		writel(kbuf[i], g_aux.tcsm1 + i * 4);
	kfree(kbuf);

	if (req->clear_tcsm0) {
		for (i = 0; i < (JZ_AUX_TCSM0_SIZE >> 2); i++)
			writel(0, g_aux.tcsm0 + i * 4);
	}

	/* Memory barrier before releasing AUX */
	wmb();

	if (req->auto_start) {
		writel(AUX_CTRL_NMI_RESETS | AUX_CTRL_NMI, g_aux.ctrl + REG_AUX_CTRL);
	}
	return 0;
}

static int jz_aux_dma_alloc_locked(struct jz_aux_dma_alloc *req, int is_bg)
{
	u32 slot, order, alloc_size;
	struct jz_aux_dma_slot *ds;

	if (req->size == 0 || req->size > (4U * 1024U * 1024U))
		return -EINVAL;

	if (is_bg) {
		if (g_aux.bg_dma.in_use)
			return -ENOSPC;
		slot = JZ_AUX_MAX_DMA_BUFS;
		ds = &g_aux.bg_dma;
	} else {
		for (slot = 0; slot < JZ_AUX_MAX_DMA_BUFS; slot++) {
			if (!g_aux.dma_slots[slot].in_use)
				break;
		}
		if (slot >= JZ_AUX_MAX_DMA_BUFS)
			return -ENOSPC;
		ds = &g_aux.dma_slots[slot];
	}

	order = get_order(req->size);
	if (order >= MAX_ORDER)
		return -ENOMEM;
	alloc_size = PAGE_SIZE << order;

	memset(ds, 0, sizeof(*ds));

	if (req->flags & JZ_AUX_DMA_UNCACHED) {
		ds->coherent_vaddr = dma_alloc_coherent(NULL, alloc_size, &ds->phys_addr, GFP_KERNEL);
		if (!ds->coherent_vaddr)
			return -ENOMEM;
		memset(ds->coherent_vaddr, 0, alloc_size);
		ds->kaddr = 0;
	} else {
		ds->kaddr = __get_free_pages(GFP_KERNEL | __GFP_ZERO, order);
		if (!ds->kaddr)
			return -ENOMEM;
		ds->phys_addr = (dma_addr_t)virt_to_phys((void *)ds->kaddr);
		/* Ensure zeroed pages are flushed to DDR2 before any DMAGP1 read */
		dma_cache_wback_inv(ds->kaddr, alloc_size);
	}

	/* VPUTLB maps 0x00000000..0x0FFFFFFF (256 MB) */
	if ((u32)ds->phys_addr + alloc_size > 0x10000000U) {
		ds->in_use = 1;
		ds->flags = req->flags;
		ds->order = order;
		ds->alloc_size = alloc_size;
		jz_aux_dma_free_slot_locked(slot);
		return -ENOMEM;
	}

	ds->in_use     = 1;
	ds->flags      = req->flags;
	ds->order      = order;
	ds->alloc_size = alloc_size;

	req->slot        = slot;
	req->phys_addr   = (u32)ds->phys_addr;
	req->alloc_size  = alloc_size;
	req->mmap_offset = JZ_AUX_MMAP_DMA(slot);
	return 0;
}

static int jz_aux_dma_sync_locked(const struct jz_aux_dma_sync *req)
{
	struct jz_aux_dma_slot *ds;
	u32 off, sz;

	if (req->slot == JZ_AUX_MAX_DMA_BUFS)
		ds = &g_aux.bg_dma;
	else if (req->slot < JZ_AUX_MAX_DMA_BUFS)
		ds = &g_aux.dma_slots[req->slot];
	else
		return -EINVAL;
	if (!ds->in_use)
		return -EINVAL;
	if (ds->flags & JZ_AUX_DMA_UNCACHED)
		return 0; /* Coherent/uncached: no L1 cache sync needed */

	off = req->offset;
	sz  = req->size ? req->size : (ds->alloc_size - off);
	if (off >= ds->alloc_size || sz > ds->alloc_size - off)
		return -EINVAL;

	switch (req->dir) {
	case JZ_AUX_SYNC_TO_DEV:
		dma_cache_wback(ds->kaddr + off, sz);
		break;
	case JZ_AUX_SYNC_TO_CPU:
		dma_cache_inv(ds->kaddr + off, sz);
		break;
	case JZ_AUX_SYNC_BOTH:
		dma_cache_wback_inv(ds->kaddr + off, sz);
		break;
	default:
		return -EINVAL;
	}
	return 0;
}

static long jz_aux_unlocked_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	int ret = 0;
	int is_bg = (filp->f_flags & O_NONBLOCK) ? 1 : 0;

	mutex_lock(&g_aux.lock);
	if (g_aux.owner != filp) {
		mutex_unlock(&g_aux.lock);
		return -EBUSY;
	}
	switch (cmd) {
	case JZ_AUX_IOC_INFO: {
		struct jz_aux_info info = g_aux.info;
		info.hclk_mhz = cpm_get_clock(CGU_HCLK) / 1000000U;
		info.cclk_mhz = cpm_get_clock(CGU_CCLK) / 1000000U;
		if (copy_to_user((void __user *)arg, &info, sizeof(info)))
			ret = -EFAULT;
		break;
	}
	case JZ_AUX_IOC_LOAD: {
		struct jz_aux_load_req req;
		if (copy_from_user(&req, (const void __user *)arg, sizeof(req))) {
			ret = -EFAULT;
			break;
		}
		ret = jz_aux_load_fw(&req);
		break;
	}
	case JZ_AUX_IOC_START:
		wmb();
		writel(AUX_CTRL_NMI_RESETS | AUX_CTRL_NMI, g_aux.ctrl + REG_AUX_CTRL);
		break;
	case JZ_AUX_IOC_STOP:
		writel(AUX_CTRL_SW_RESET, g_aux.ctrl + REG_AUX_CTRL);
		udelay(10);
		break;
	case JZ_AUX_IOC_STATUS: {
		struct jz_aux_status st;
		st.ctrl     = readl(g_aux.ctrl + REG_AUX_CTRL);
		st.aux_msg  = readl(g_aux.ctrl + REG_AUX_MSG);
		st.core_msg = readl(g_aux.ctrl + REG_CORE_MSG);
		if (copy_to_user((void __user *)arg, &st, sizeof(st)))
			ret = -EFAULT;
		break;
	}
	case JZ_AUX_IOC_DMA_ALLOC: {
		struct jz_aux_dma_alloc req;
		if (copy_from_user(&req, (const void __user *)arg, sizeof(req))) {
			ret = -EFAULT;
			break;
		}
		ret = jz_aux_dma_alloc_locked(&req, is_bg);
		if (ret == 0 && copy_to_user((void __user *)arg, &req, sizeof(req))) {
			jz_aux_dma_free_slot_locked(req.slot);
			ret = -EFAULT;
		}
		break;
	}
	case JZ_AUX_IOC_DMA_FREE: {
		u32 slot;
		if (copy_from_user(&slot, (const void __user *)arg, sizeof(slot))) {
			ret = -EFAULT;
			break;
		}
		if (is_bg) {
			if (slot != JZ_AUX_MAX_DMA_BUFS) { ret = -EINVAL; break; }
		} else if (slot >= JZ_AUX_MAX_DMA_BUFS) {
			ret = -EINVAL;
			break;
		}
		jz_aux_dma_free_slot_locked(slot);
		break;
	}
	case JZ_AUX_IOC_DMA_SYNC: {
		struct jz_aux_dma_sync req;
		if (copy_from_user(&req, (const void __user *)arg, sizeof(req))) {
			ret = -EFAULT;
			break;
		}
		ret = jz_aux_dma_sync_locked(&req);
		break;
	}
	case JZ_AUX_IOC_PIN_PAGES: {
		struct jz_aux_pin_pages req;
		if (copy_from_user(&req, (const void __user *)arg, sizeof(req))) {
			ret = -EFAULT;
			break;
		}
		ret = jz_aux_pin_pages_locked(&req);
		if (ret == 0 && copy_to_user((void __user *)arg, &req, sizeof(req))) {
			jz_aux_unpin_pages_locked();
			ret = -EFAULT;
		}
		break;
	}
	case JZ_AUX_IOC_UNPIN_PAGES:
		jz_aux_unpin_pages_locked();
		break;
	default:
		ret = -ENOTTY;
		break;
	}
	mutex_unlock(&g_aux.lock);
	return ret;
}

static int jz_aux_mmap(struct file *filp, struct vm_area_struct *vma)
{
	unsigned long off  = vma->vm_pgoff << PAGE_SHIFT;
	unsigned long size = vma->vm_end - vma->vm_start;
	unsigned long phys = 0;
	unsigned long max_len = 0;
	int uncached = 1;

	if (off >= JZ_AUX_MMAP_DMA_BASE) {
		unsigned long rel = off - JZ_AUX_MMAP_DMA_BASE;
		u32 slot = (u32)(rel / JZ_AUX_MMAP_DMA_STRIDE);
		unsigned long slot_off = rel % JZ_AUX_MMAP_DMA_STRIDE;
		struct jz_aux_dma_slot *ds;

		if (slot > JZ_AUX_MAX_DMA_BUFS || slot_off != 0)
			return -EINVAL;
		mutex_lock(&g_aux.lock);
		ds = (slot == JZ_AUX_MAX_DMA_BUFS) ? &g_aux.bg_dma : &g_aux.dma_slots[slot];
		if (!ds->in_use || size == 0 || size > ds->alloc_size) {
			mutex_unlock(&g_aux.lock);
			return -EINVAL;
		}
		phys = (unsigned long)ds->phys_addr;
		uncached = (ds->flags & JZ_AUX_DMA_UNCACHED) ? 1 : 0;
		mutex_unlock(&g_aux.lock);

		if (uncached)
			vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
		vma->vm_flags |= VM_IO | VM_RESERVED;
		return remap_pfn_range(vma, vma->vm_start, phys >> PAGE_SHIFT, size, vma->vm_page_prot);
	}

	if (off == JZ_AUX_MMAP_TCSM0) {
		phys = JZ_AUX_PHYS_TCSM0;
		max_len = JZ_AUX_TCSM0_SIZE;
	} else if (off == JZ_AUX_MMAP_TCSM1) {
		phys = JZ_AUX_PHYS_TCSM1;
		max_len = JZ_AUX_TCSM1_SIZE;
	} else if (off == JZ_AUX_MMAP_SRAM) {
		phys = JZ_AUX_PHYS_SRAM;
		max_len = g_aux.info.sram_size ? g_aux.info.sram_size : 0x4000U;
	} else if (off == JZ_AUX_MMAP_CTRL) {
		phys = JZ_AUX_PHYS_CTRL;
		max_len = PAGE_SIZE;
	} else {
		return -EINVAL;
	}

	if (size == 0 || size > max_len)
		return -EINVAL;

	vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);
	vma->vm_flags |= VM_IO | VM_RESERVED;

	return remap_pfn_range(vma, vma->vm_start, phys >> PAGE_SHIFT, size, vma->vm_page_prot);
}

static const struct file_operations jz_aux_fops = {
	.owner          = THIS_MODULE,
	.open           = jz_aux_open,
	.release        = jz_aux_release,
	.unlocked_ioctl = jz_aux_unlocked_ioctl,
	.mmap           = jz_aux_mmap,
};

static struct miscdevice jz_aux_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name  = "jz_aux",
	.fops  = &jz_aux_fops,
};

static int __init jz_aux_init(void)
{
	int ret, pg;
	u32 bmp = 0, contig = 0;

	memset(&g_aux, 0, sizeof(g_aux));
	mutex_init(&g_aux.lock);
	spin_lock_init(&g_aux.stat_lock);
	setup_timer(&g_aux.stat_timer, jz_aux_stat_timer_fn, 0);
	g_aux.owner = NULL;
	g_aux.bg_owner = NULL;

	g_aux.ctrl   = ioremap_nocache(JZ_AUX_PHYS_CTRL, 0x20);
	g_aux.tcsm0  = ioremap_nocache(JZ_AUX_PHYS_TCSM0, JZ_AUX_TCSM0_SIZE);
	g_aux.tcsm1  = ioremap_nocache(JZ_AUX_PHYS_TCSM1, JZ_AUX_TCSM1_SIZE);
	g_aux.sram   = ioremap_nocache(JZ_AUX_PHYS_SRAM, 0x8000);
	g_aux.gp1    = ioremap_nocache(JZ_AUX_PHYS_GP1, 0x40);
	g_aux.vputlb = ioremap_nocache(JZ_AUX_PHYS_VPUTLB, 0x40);
	if (!g_aux.ctrl || !g_aux.tcsm0 || !g_aux.tcsm1 || !g_aux.sram || !g_aux.gp1 || !g_aux.vputlb) {
		ret = -ENOMEM;
		goto err_unmap;
	}

	/* Probe TCSM/SRAM once at init, then power back OFF (0 mW) */
	jz_aux_power_on();
	for (pg = 0; pg < 8; pg++) {
		u32 pat = 0xA5005A00U | (u32)pg;
		writel(pat, g_aux.sram + pg * 4096);
		if (readl(g_aux.sram + pg * 4096) == pat)
			bmp |= (1U << pg);
	}
	for (pg = 0; pg < 8; pg++) {
		if (bmp & (1U << pg))
			contig += 4096;
		else
			break;
	}
	jz_aux_power_off();

	g_aux.info.hclk_mhz    = cpm_get_clock(CGU_HCLK) / 1000000U;
	g_aux.info.cclk_mhz    = cpm_get_clock(CGU_CCLK) / 1000000U;
	g_aux.info.tcsm0_size  = JZ_AUX_TCSM0_SIZE;
	g_aux.info.tcsm1_size  = JZ_AUX_TCSM1_SIZE;
	g_aux.info.sram_size   = contig;
	g_aux.info.sram_bitmap = bmp;

	ret = misc_register(&jz_aux_miscdev);
	if (ret)
		goto err_unmap;

	create_proc_read_entry("jz_aux_stat", 0444, NULL, jz_aux_proc_read, NULL);

	printk(KERN_INFO "[jz_aux] JZ4760B AUX+MXU+VPUTLB/DMAGP1 ready at /dev/jz_aux (TCSM0=16KB, TCSM1=32KB, SRAM=%uKB bmp=0x%02x)\n",
	       contig >> 10, bmp);
	return 0;

err_unmap:
	if (g_aux.vputlb) iounmap(g_aux.vputlb);
	if (g_aux.gp1)    iounmap(g_aux.gp1);
	if (g_aux.sram)   iounmap(g_aux.sram);
	if (g_aux.tcsm1)  iounmap(g_aux.tcsm1);
	if (g_aux.tcsm0)  iounmap(g_aux.tcsm0);
	if (g_aux.ctrl)   iounmap(g_aux.ctrl);
	return ret;
}

static void __exit jz_aux_exit(void)
{
	remove_proc_entry("jz_aux_stat", NULL);
	del_timer_sync(&g_aux.stat_timer);
	misc_deregister(&jz_aux_miscdev);
	jz_aux_power_off();
	jz_aux_unpin_pages_locked();
	jz_aux_dma_free_ptr_locked(&g_aux.bg_dma);
	jz_aux_dma_free_all_locked();
	if (g_aux.vputlb) iounmap(g_aux.vputlb);
	if (g_aux.gp1)    iounmap(g_aux.gp1);
	if (g_aux.sram)   iounmap(g_aux.sram);
	if (g_aux.tcsm1)  iounmap(g_aux.tcsm1);
	if (g_aux.tcsm0)  iounmap(g_aux.tcsm0);
	if (g_aux.ctrl)   iounmap(g_aux.ctrl);
	printk(KERN_INFO "[jz_aux] Unloaded.\n");
}

module_init(jz_aux_init);
module_exit(jz_aux_exit);
