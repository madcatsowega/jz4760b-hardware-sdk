/*
 * RetroFW JZ4760B Vivante GC200 2D GPU Kernel Driver (/dev/gc200)
 *
 * Production-grade, lightweight driver for Ingenic JZ4760/JZ4760B GC200:
 *  - Dynamic CPM clock gating (197 MHz while open, 0 mW OFF when idle)
 *  - Vivante Hardware 4 KB MMU (64 MB GPU VA space, order-0 alloc_page() ->
 *    ZERO contiguous-memory fragmentation failures on 128 MB Linux 2.6.31!)
 *  - Direct physical pass-through (< 0x80000000) for zero-copy /dev/fb0 DMA
 *  - Cached userspace mmap + explicit MIPS32 D-cache sync ioctl
 *  - IRQ-driven Vivante FE command submission with automatic PE2D + MMU flush
 *  - Per-FD resource tracking (zero leaks even on SIGKILL)
 */

#include <linux/module.h>
#include <linux/kernel.h>
#include <linux/init.h>
#include <linux/fs.h>
#include <linux/miscdevice.h>
#include <linux/mm.h>
#include <linux/slab.h>
#include <linux/vmalloc.h>
#include <linux/list.h>
#include <linux/mutex.h>
#include <linux/completion.h>
#include <linux/interrupt.h>
#include <linux/uaccess.h>
#include <linux/io.h>
#include <linux/delay.h>
#include <linux/sched.h>
#include <linux/bitmap.h>
#include <linux/proc_fs.h>
#include <linux/ktime.h>
#include <linux/spinlock.h>
#include <asm/div64.h>
#include <asm/jzsoc.h>
#include <asm/io.h>

#include "../include/gc200_uapi.h"

MODULE_LICENSE("GPL");
MODULE_AUTHOR("RetroFW+");
MODULE_DESCRIPTION("Ingenic JZ4760B Vivante GC200 2D GPU driver with Hardware MMU (/dev/gc200)");

#define GC200_PHYS_BASE   0x13040000UL
#define GC200_MMIO_SIZE   0x40000UL
#ifndef IRQ_GPU
#define IRQ_GPU           6
#endif
#define GPU_CLK_MAX       250000000U

#define REG_HI_CLK_CTRL   0x0000
#define REG_HI_IDLE       0x0004
#define REG_INTR_ACK      0x0010
#define REG_INTR_ENBL     0x0014
#define REG_CHIP_FEATURES 0x001C
#define REG_CHIP_MODEL    0x0020
#define REG_CHIP_REV      0x0024
#define REG_MINOR_FEAT0   0x0034

#define REG_MMU_FE_PT     0x0400
#define REG_MMU_TX_PT     0x0404
#define REG_MMU_PE_PT     0x0408
#define REG_MMU_PEZ_PT    0x040C
#define REG_MMU_RA_PT     0x0410

#define REG_FE_CMD_ADDR   0x0654
#define REG_FE_CMD_CTRL   0x0658

/* 32 KB uncached DMA command buffer (8192 x uint32_t words) */
#define CMD_BUF_BYTES     32768U
#define CMD_BUF_WORDS     (CMD_BUF_BYTES / 4U)

/* 64 KB flat Vivante MMU v1 page table -> 16384 x 4 KB pages = 64 MB GPU VA */
#define MMU_ENTRIES       16384U
#define MMU_TABLE_BYTES   (MMU_ENTRIES * 4U)

struct gc200_buf {
	struct list_head node;
	uint32_t handle;
	struct page **pages;
	uint32_t nr_pages;
	uint32_t mmu_slot;
	uint32_t gpu_addr; /* 0x80000000 | (mmu_slot << 12) */
	uint32_t size;
	uint32_t flags;
	int      pages_vmalloc;
};

struct gc200_file_ctx {
	struct list_head bufs;
	struct mutex lock;
};

struct gc200_dev {
	void __iomem *mmio;

	void *cmd_kaddr;
	u32  *cmd_virt;
	unsigned long cmd_phys;

	void *mmu_kaddr;
	u32  *mmu_virt;
	unsigned long mmu_phys;
	unsigned long *mmu_bitmap;
	int mmu_dirty;

	struct mutex hw_lock;
	struct completion cmd_done;
	int open_count;
	int clk_enabled;
	uint32_t next_handle;

	spinlock_t stat_lock;
	u64 busy_ns;
	u64 submits;
	ktime_t submit_start;
	int hw_busy;

	struct gc200_info info;
};

static struct gc200_dev g_dev;

static void gc200_program_mmu(void)
{
	u32 pt = (u32)g_dev.mmu_phys;
	writel(pt, g_dev.mmio + REG_MMU_FE_PT);
	writel(pt, g_dev.mmio + REG_MMU_TX_PT);
	writel(pt, g_dev.mmio + REG_MMU_PE_PT);
	writel(pt, g_dev.mmio + REG_MMU_PEZ_PT);
	writel(pt, g_dev.mmio + REG_MMU_RA_PT);
	g_dev.mmu_dirty = 1;
}

static void gc200_clk_on(void)
{
	unsigned int pll_clk, gpu_clk = 0, div, gpucdr_val = 0;
	int use_pll1 = 1;

	if (g_dev.clk_enabled)
		return;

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
	udelay(200);

	writel(0x00000100U, g_dev.mmio + REG_HI_CLK_CTRL);
	(void)readl(g_dev.mmio + REG_INTR_ACK);
	writel(~0U, g_dev.mmio + REG_INTR_ENBL);
	gc200_program_mmu();

	g_dev.info.clock_mhz = gpu_clk / 1000000U;
	g_dev.clk_enabled = 1;
}

static void gc200_clk_off(void)
{
	if (!g_dev.clk_enabled)
		return;

	writel(0U, g_dev.mmio + REG_INTR_ENBL);
	cpm_stop_clock(CGM_GPU);
	g_dev.clk_enabled = 0;
}

static void gc200_soft_reset(void)
{
	u32 val;

	val = readl(g_dev.mmio + REG_HI_CLK_CTRL);
	writel(val | (1U << 12), g_dev.mmio + REG_HI_CLK_CTRL);
	udelay(50);
	writel(val | (1U << 12) | (1U << 13), g_dev.mmio + REG_HI_CLK_CTRL);
	udelay(100);
	writel(val | (1U << 12), g_dev.mmio + REG_HI_CLK_CTRL);
	udelay(50);
	writel(0x00000100U, g_dev.mmio + REG_HI_CLK_CTRL);
	udelay(50);
	(void)readl(g_dev.mmio + REG_INTR_ACK);
	writel(~0U, g_dev.mmio + REG_INTR_ENBL);
	gc200_program_mmu();
}

static void gc200_stat_finish_locked(void)
{
	if (g_dev.hw_busy) {
		s64 delta = ktime_to_ns(ktime_sub(ktime_get(), g_dev.submit_start));
		if (delta > 0)
			g_dev.busy_ns += (u64)delta;
		g_dev.submits++;
		g_dev.hw_busy = 0;
	}
}

static irqreturn_t gc200_irq_handler(int irq, void *dev_id)
{
	u32 status;
	unsigned long flags;

	if (!g_dev.clk_enabled)
		return IRQ_NONE;

	status = readl(g_dev.mmio + REG_INTR_ACK);
	if (!status)
		return IRQ_NONE;

	if (status & (1U << 31))
		printk(KERN_ERR "[gc200] AXI bus error (intr=0x%08x)\n", status);

	spin_lock_irqsave(&g_dev.stat_lock, flags);
	gc200_stat_finish_locked();
	spin_unlock_irqrestore(&g_dev.stat_lock, flags);

	complete(&g_dev.cmd_done);
	return IRQ_HANDLED;
}

/* Must hold g_dev.hw_lock */
static int gc200_mmu_alloc_slots(uint32_t nr_pages, uint32_t *out_slot)
{
	uint32_t run = 0, start = 1; /* skip slot 0 so gpu_addr != 0x80000000 */
	uint32_t i;

	for (i = 1; i < MMU_ENTRIES; ++i) {
		if (!test_bit(i, g_dev.mmu_bitmap)) {
			if (run == 0)
				start = i;
			run++;
			if (run == nr_pages) {
				uint32_t k;
				for (k = 0; k < nr_pages; ++k)
					set_bit(start + k, g_dev.mmu_bitmap);
				*out_slot = start;
				return 0;
			}
		} else {
			run = 0;
		}
	}
	return -ENOSPC;
}

static void gc200_mmu_free_slots(uint32_t slot, uint32_t nr_pages)
{
	uint32_t i;
	for (i = 0; i < nr_pages; ++i) {
		g_dev.mmu_virt[slot + i] = 0;
		clear_bit(slot + i, g_dev.mmu_bitmap);
	}
	wmb();
	g_dev.mmu_dirty = 1;
}

static struct gc200_buf *gc200_find_buf(struct gc200_file_ctx *ctx, uint32_t handle)
{
	struct gc200_buf *b;
	list_for_each_entry(b, &ctx->bufs, node) {
		if (b->handle == handle)
			return b;
	}
	return NULL;
}

static void gc200_free_buf(struct gc200_buf *b)
{
	uint32_t i;

	if (b->mmu_slot) {
		mutex_lock(&g_dev.hw_lock);
		gc200_mmu_free_slots(b->mmu_slot, b->nr_pages);
		mutex_unlock(&g_dev.hw_lock);
	}
	if (b->pages) {
		for (i = 0; i < b->nr_pages; ++i) {
			if (b->pages[i])
				put_page(b->pages[i]);
		}
		if (b->pages_vmalloc)
			vfree(b->pages);
		else
			kfree(b->pages);
	}
	kfree(b);
}

static int gc200_open(struct inode *inode, struct file *filp)
{
	struct gc200_file_ctx *ctx;

	ctx = kzalloc(sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	INIT_LIST_HEAD(&ctx->bufs);
	mutex_init(&ctx->lock);
	filp->private_data = ctx;

	mutex_lock(&g_dev.hw_lock);
	if (g_dev.open_count == 0)
		gc200_clk_on();
	g_dev.open_count++;
	mutex_unlock(&g_dev.hw_lock);

	return 0;
}

static int gc200_release(struct inode *inode, struct file *filp)
{
	struct gc200_file_ctx *ctx = filp->private_data;
	struct gc200_buf *b, *tmp;

	if (ctx) {
		mutex_lock(&ctx->lock);
		list_for_each_entry_safe(b, tmp, &ctx->bufs, node) {
			list_del(&b->node);
			gc200_free_buf(b);
		}
		mutex_unlock(&ctx->lock);
		kfree(ctx);
		filp->private_data = NULL;
	}

	mutex_lock(&g_dev.hw_lock);
	if (g_dev.open_count > 0) {
		g_dev.open_count--;
		if (g_dev.open_count == 0)
			gc200_clk_off();
	}
	mutex_unlock(&g_dev.hw_lock);

	return 0;
}

static int gc200_mmap(struct file *filp, struct vm_area_struct *vma)
{
	struct gc200_file_ctx *ctx = filp->private_data;
	struct gc200_buf *b, *found = NULL;
	unsigned long req_slot = vma->vm_pgoff;
	unsigned long req_size = vma->vm_end - vma->vm_start;
	unsigned long addr;
	uint32_t i, map_pages;
	int ret = 0;

	mutex_lock(&ctx->lock);
	list_for_each_entry(b, &ctx->bufs, node) {
		if (b->mmu_slot == req_slot && req_size <= b->size) {
			found = b;
			break;
		}
	}

	if (!found) {
		mutex_unlock(&ctx->lock);
		return -EINVAL;
	}

	if (found->flags & 1U)
		vma->vm_page_prot = pgprot_noncached(vma->vm_page_prot);

	vma->vm_flags |= VM_RESERVED | VM_DONTEXPAND;

	map_pages = req_size >> PAGE_SHIFT;
	addr = vma->vm_start;
	for (i = 0; i < map_pages; ++i) {
		ret = vm_insert_page(vma, addr, found->pages[i]);
		if (ret)
			break;
		addr += PAGE_SIZE;
	}
	mutex_unlock(&ctx->lock);
	return ret;
}

static int gc200_do_submit(const struct gc200_submit_req *req)
{
	u32 *cmd = g_dev.cmd_virt;
	uint32_t pos = 0;
	uint32_t user_words = req->num_words;
	unsigned long timeout_jiffies;
	long rem;

	if (user_words == 0 || user_words > GC200_MAX_CMD_WORDS)
		return -EINVAL;

	/* Flush MMU TLB if page table changed since last submit */
	if (g_dev.mmu_dirty) {
		cmd[pos++] = 0x08010E04U; /* LOAD_STATE(VIVS_GL_FLUSH_MMU, 1) */
		cmd[pos++] = 0x0000001FU; /* FEMMU | PEMMU | all */
		g_dev.mmu_dirty = 0;
	}

	/* Select 2D pipe at start of batch */
	cmd[pos++] = 0x08010E00U; /* LOAD_STATE(VIVS_GL_PIPE_SELECT, 1) */
	cmd[pos++] = 0x00000001U; /* PIPE_2D */

	if (copy_from_user(&cmd[pos], (const void __user *)(uintptr_t)req->cmd_ptr,
	                   user_words * 4U))
		return -EFAULT;
	pos += user_words;

	if (pos & 1U)
		cmd[pos++] = 0x18000000U; /* NOP */

	/* Flush PE2D color cache -> DRAM */
	cmd[pos++] = 0x08010E03U; /* LOAD_STATE(VIVS_GL_FLUSH_CACHE, 1) */
	cmd[pos++] = 0x0000000AU; /* COLOR | PE2D */

	/* Semaphore + Stall: FE waits until PE2D writes hit DRAM */
	cmd[pos++] = 0x08010E02U; /* LOAD_STATE(VIVS_GL_SEMAPHORE_TOKEN, 1) */
	cmd[pos++] = 0x00000701U; /* FROM=FE(1), TO=PE(7) */
	cmd[pos++] = 0x48000000U; /* STALL */
	cmd[pos++] = 0x00000701U; /* FROM=FE(1), TO=PE(7) */

	/* Signal Event 0 from PE -> IRQ_GPU bit 0 */
	cmd[pos++] = 0x08010E01U; /* LOAD_STATE(VIVS_GL_EVENT, 1) */
	cmd[pos++] = 0x00000040U; /* FROM_PE | EVENT_ID(0) */

	/* END */
	cmd[pos++] = 0x10000000U;
	cmd[pos++] = 0x00000000U;

	wmb();

	INIT_COMPLETION(g_dev.cmd_done);
	(void)readl(g_dev.mmio + REG_INTR_ACK);
	writel(~0U, g_dev.mmio + REG_INTR_ENBL);
	writel((u32)g_dev.cmd_phys, g_dev.mmio + REG_FE_CMD_ADDR);
	wmb();
	{
		unsigned long flags;
		spin_lock_irqsave(&g_dev.stat_lock, flags);
		g_dev.submit_start = ktime_get();
		g_dev.hw_busy = 1;
		spin_unlock_irqrestore(&g_dev.stat_lock, flags);
	}
	writel((1U << 16) | (((pos * 4U + 7U) >> 3) & 0xFFFFU),
	       g_dev.mmio + REG_FE_CMD_CTRL);

	timeout_jiffies = msecs_to_jiffies(req->timeout_ms ? req->timeout_ms : 500U);
	if (timeout_jiffies < 2)
		timeout_jiffies = 2;

	rem = wait_for_completion_timeout(&g_dev.cmd_done, timeout_jiffies);
	if (rem == 0) {
		u32 idle = readl(g_dev.mmio + REG_HI_IDLE);
		u32 intr = readl(g_dev.mmio + REG_INTR_ACK);
		unsigned long flags;
		spin_lock_irqsave(&g_dev.stat_lock, flags);
		gc200_stat_finish_locked();
		spin_unlock_irqrestore(&g_dev.stat_lock, flags);
		if ((idle & 0x00000003U) == 0x00000003U && (intr & 1U))
			return 0;
		printk(KERN_ERR "[gc200] Command timeout! words=%u idle=0x%08x intr=0x%08x\n",
		       pos, idle, intr);
		gc200_soft_reset();
		return -ETIMEDOUT;
	}

	return 0;
}

static long gc200_unlocked_ioctl(struct file *filp, unsigned int cmd, unsigned long arg)
{
	struct gc200_file_ctx *ctx = filp->private_data;
	void __user *uarg = (void __user *)arg;

	switch (cmd) {
	case GC200_IOC_INFO:
		if (copy_to_user(uarg, &g_dev.info, sizeof(g_dev.info)))
			return -EFAULT;
		return 0;

	case GC200_IOC_ALLOC: {
		struct gc200_alloc_req req;
		struct gc200_buf *b;
		uint32_t alloc_sz, nr_pages, i;
		int ret;

		if (copy_from_user(&req, uarg, sizeof(req)))
			return -EFAULT;
		if (req.size == 0 || req.size > (16U << 20))
			return -EINVAL;

		alloc_sz = PAGE_ALIGN(req.size);
		nr_pages = alloc_sz >> PAGE_SHIFT;

		b = kzalloc(sizeof(*b), GFP_KERNEL);
		if (!b)
			return -ENOMEM;

		if (nr_pages <= 1024U) {
			b->pages = kzalloc(nr_pages * sizeof(struct page *), GFP_KERNEL);
			b->pages_vmalloc = 0;
		} else {
			b->pages = vmalloc(nr_pages * sizeof(struct page *));
			b->pages_vmalloc = 1;
			if (b->pages)
				memset(b->pages, 0, nr_pages * sizeof(struct page *));
		}
		if (!b->pages) {
			kfree(b);
			return -ENOMEM;
		}
		b->nr_pages = nr_pages;
		b->size     = alloc_sz;
		b->flags    = req.flags;

		for (i = 0; i < nr_pages; ++i) {
			b->pages[i] = alloc_page(GFP_KERNEL | __GFP_ZERO);
			if (!b->pages[i]) {
				gc200_free_buf(b);
				return -ENOMEM;
			}
			dma_cache_wback_inv((unsigned long)page_address(b->pages[i]), PAGE_SIZE);
		}

		mutex_lock(&g_dev.hw_lock);
		ret = gc200_mmu_alloc_slots(nr_pages, &b->mmu_slot);
		if (ret == 0) {
			for (i = 0; i < nr_pages; ++i)
				g_dev.mmu_virt[b->mmu_slot + i] = (u32)page_to_phys(b->pages[i]);
			wmb();
			g_dev.mmu_dirty = 1;
			b->handle   = ++g_dev.next_handle;
			b->gpu_addr = 0x80000000U | (b->mmu_slot << PAGE_SHIFT);
		}
		mutex_unlock(&g_dev.hw_lock);

		if (ret) {
			gc200_free_buf(b);
			return ret;
		}

		mutex_lock(&ctx->lock);
		list_add_tail(&b->node, &ctx->bufs);
		mutex_unlock(&ctx->lock);

		req.handle     = b->handle;
		req.phys_addr  = b->gpu_addr;
		req.alloc_size = b->size;
		if (copy_to_user(uarg, &req, sizeof(req)))
			return -EFAULT;
		return 0;
	}

	case GC200_IOC_FREE: {
		struct gc200_free_req req;
		struct gc200_buf *b;

		if (copy_from_user(&req, uarg, sizeof(req)))
			return -EFAULT;

		mutex_lock(&ctx->lock);
		b = gc200_find_buf(ctx, req.handle);
		if (b)
			list_del(&b->node);
		mutex_unlock(&ctx->lock);

		if (!b)
			return -ENOENT;
		gc200_free_buf(b);
		return 0;
	}

	case GC200_IOC_SYNC: {
		struct gc200_sync_req req;
		struct gc200_buf *b;
		uint32_t first_pg, end_pg, len, i;

		if (copy_from_user(&req, uarg, sizeof(req)))
			return -EFAULT;

		mutex_lock(&ctx->lock);
		b = gc200_find_buf(ctx, req.handle);
		if (!b) {
			mutex_unlock(&ctx->lock);
			return -ENOENT;
		}
		if (req.offset >= b->size) {
			mutex_unlock(&ctx->lock);
			return -EINVAL;
		}
		len = req.size ? req.size : (b->size - req.offset);
		if (req.offset + len > b->size)
			len = b->size - req.offset;

		if (!(b->flags & 1U)) {
			first_pg = req.offset >> PAGE_SHIFT;
			end_pg   = (req.offset + len + PAGE_SIZE - 1) >> PAGE_SHIFT;
			if (end_pg > b->nr_pages)
				end_pg = b->nr_pages;
			for (i = first_pg; i < end_pg; ++i) {
				unsigned long ka = (unsigned long)page_address(b->pages[i]);
				if (req.direction == GC200_SYNC_TO_DEVICE)
					dma_cache_wback(ka, PAGE_SIZE);
				else
					dma_cache_wback_inv(ka, PAGE_SIZE);
			}
		}
		mutex_unlock(&ctx->lock);
		return 0;
	}

	case GC200_IOC_SUBMIT: {
		struct gc200_submit_req req;
		int ret;

		if (copy_from_user(&req, uarg, sizeof(req)))
			return -EFAULT;

		mutex_lock(&g_dev.hw_lock);
		ret = gc200_do_submit(&req);
		mutex_unlock(&g_dev.hw_lock);
		return ret;
	}

	default:
		return -ENOTTY;
	}
}

static const struct file_operations gc200_fops = {
	.owner          = THIS_MODULE,
	.open           = gc200_open,
	.release        = gc200_release,
	.mmap           = gc200_mmap,
	.unlocked_ioctl = gc200_unlocked_ioctl,
};

static struct miscdevice gc200_miscdev = {
	.minor = MISC_DYNAMIC_MINOR,
	.name  = "gc200",
	.fops  = &gc200_fops,
};

static int gc200_proc_read(char *page, char **start, off_t off,
                           int count, int *eof, void *data)
{
	unsigned long flags;
	u64 ns, subs;
	int active;
	u32 mhz;
	int len;

	spin_lock_irqsave(&g_dev.stat_lock, flags);
	ns = g_dev.busy_ns;
	if (g_dev.hw_busy) {
		s64 inflight = ktime_to_ns(ktime_sub(ktime_get(), g_dev.submit_start));
		if (inflight > 0)
			ns += (u64)inflight;
	}
	subs = g_dev.submits;
	spin_unlock_irqrestore(&g_dev.stat_lock, flags);

	active = g_dev.clk_enabled ? 1 : 0;
	mhz = active ? g_dev.info.clock_mhz : 0U;
	do_div(ns, 1000U); /* ns -> us */

	len = snprintf(page, PAGE_SIZE, "active=%d busy_us=%llu submits=%llu mhz=%u\n",
	               active, (unsigned long long)ns, (unsigned long long)subs, mhz);
	*eof = 1;
	return len;
}

static int __init gc200_init(void)
{
	int ret;

	memset(&g_dev, 0, sizeof(g_dev));
	mutex_init(&g_dev.hw_lock);
	spin_lock_init(&g_dev.stat_lock);
	init_completion(&g_dev.cmd_done);

	g_dev.mmio = ioremap_nocache(GC200_PHYS_BASE, GC200_MMIO_SIZE);
	if (!g_dev.mmio)
		return -ENOMEM;

	g_dev.cmd_kaddr = alloc_pages_exact(CMD_BUF_BYTES, GFP_KERNEL | __GFP_ZERO);
	if (!g_dev.cmd_kaddr) {
		iounmap(g_dev.mmio);
		return -ENOMEM;
	}
	dma_cache_wback_inv((unsigned long)g_dev.cmd_kaddr, CMD_BUF_BYTES);
	g_dev.cmd_phys = virt_to_phys(g_dev.cmd_kaddr);
	g_dev.cmd_virt = (u32 *)CKSEG1ADDR((unsigned long)g_dev.cmd_kaddr);

	g_dev.mmu_kaddr = alloc_pages_exact(MMU_TABLE_BYTES, GFP_KERNEL | __GFP_ZERO);
	if (!g_dev.mmu_kaddr) {
		free_pages_exact(g_dev.cmd_kaddr, CMD_BUF_BYTES);
		iounmap(g_dev.mmio);
		return -ENOMEM;
	}
	dma_cache_wback_inv((unsigned long)g_dev.mmu_kaddr, MMU_TABLE_BYTES);
	g_dev.mmu_phys = virt_to_phys(g_dev.mmu_kaddr);
	g_dev.mmu_virt = (u32 *)CKSEG1ADDR((unsigned long)g_dev.mmu_kaddr);

	g_dev.mmu_bitmap = kzalloc(BITS_TO_LONGS(MMU_ENTRIES) * sizeof(unsigned long), GFP_KERNEL);
	if (!g_dev.mmu_bitmap) {
		free_pages_exact(g_dev.mmu_kaddr, MMU_TABLE_BYTES);
		free_pages_exact(g_dev.cmd_kaddr, CMD_BUF_BYTES);
		iounmap(g_dev.mmio);
		return -ENOMEM;
	}
	set_bit(0, g_dev.mmu_bitmap); /* reserve slot 0 */

	/* Probe hardware identity once, then gate clock OFF until opened */
	gc200_clk_on();
	g_dev.info.model           = readl(g_dev.mmio + REG_CHIP_MODEL);
	g_dev.info.revision        = readl(g_dev.mmio + REG_CHIP_REV);
	g_dev.info.features        = readl(g_dev.mmio + REG_CHIP_FEATURES);
	g_dev.info.minor_features0 = readl(g_dev.mmio + REG_MINOR_FEAT0);
	gc200_clk_off();

	if (g_dev.info.model != 0x0200U) {
		printk(KERN_ERR "[gc200] Unexpected GPU model 0x%08x\n", g_dev.info.model);
		ret = -ENODEV;
		goto err_free;
	}

	ret = request_irq(IRQ_GPU, gc200_irq_handler, IRQF_DISABLED, "gc200", &g_dev);
	if (ret) {
		printk(KERN_ERR "[gc200] request_irq(%d) failed: %d\n", IRQ_GPU, ret);
		goto err_free;
	}

	ret = misc_register(&gc200_miscdev);
	if (ret) {
		free_irq(IRQ_GPU, &g_dev);
		goto err_free;
	}

	create_proc_read_entry("gc200_stat", 0444, NULL, gc200_proc_read, NULL);

	printk(KERN_INFO "[gc200] Vivante GC%x rev 0x%04x (%u MHz, PE2.0=%d, 64MB HW-MMU) ready at /dev/gc200\n",
	       g_dev.info.model, g_dev.info.revision, g_dev.info.clock_mhz,
	       (g_dev.info.minor_features0 & (1U << 9)) ? 1 : 0);
	return 0;

err_free:
	kfree(g_dev.mmu_bitmap);
	free_pages_exact(g_dev.mmu_kaddr, MMU_TABLE_BYTES);
	free_pages_exact(g_dev.cmd_kaddr, CMD_BUF_BYTES);
	iounmap(g_dev.mmio);
	return ret;
}

static void __exit gc200_exit(void)
{
	remove_proc_entry("gc200_stat", NULL);
	misc_deregister(&gc200_miscdev);
	free_irq(IRQ_GPU, &g_dev);
	gc200_clk_off();
	kfree(g_dev.mmu_bitmap);
	free_pages_exact(g_dev.mmu_kaddr, MMU_TABLE_BYTES);
	free_pages_exact(g_dev.cmd_kaddr, CMD_BUF_BYTES);
	iounmap(g_dev.mmio);
	printk(KERN_INFO "[gc200] Unloaded.\n");
}

module_init(gc200_init);
module_exit(gc200_exit);
