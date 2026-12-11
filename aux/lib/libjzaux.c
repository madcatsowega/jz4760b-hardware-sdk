#include "libjzaux.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>

jz_aux_ctx_t *jz_aux_open(void)
{
	int fd = open(JZ_AUX_DEV_PATH, O_RDWR);
	if (fd < 0 && access("/media/RETROFW/lib/jz_aux.ko", R_OK) == 0) {
		if (system("insmod /media/RETROFW/lib/jz_aux.ko 2>/dev/null") == 0) {
			usleep(200000);
			fd = open(JZ_AUX_DEV_PATH, O_RDWR);
		}
	}
	if (fd < 0)
		return NULL;

	jz_aux_ctx_t *ctx = (jz_aux_ctx_t *)calloc(1, sizeof(*ctx));
	if (!ctx) {
		close(fd);
		return NULL;
	}
	ctx->fd = fd;

	if (ioctl(fd, JZ_AUX_IOC_INFO, &ctx->info) < 0) {
		close(fd);
		free(ctx);
		return NULL;
	}

	void *t0 = mmap(NULL, JZ_AUX_TCSM0_SIZE, PROT_READ | PROT_WRITE,
	                MAP_SHARED, fd, JZ_AUX_MMAP_TCSM0);
	if (t0 == MAP_FAILED) {
		close(fd);
		free(ctx);
		return NULL;
	}
	ctx->tcsm0 = t0;

	if (ctx->info.sram_size >= 4096) {
		void *sr = mmap(NULL, ctx->info.sram_size, PROT_READ | PROT_WRITE,
		                MAP_SHARED, fd, JZ_AUX_MMAP_SRAM);
		if (sr != MAP_FAILED) {
			ctx->sram = sr;
			ctx->sram_mapped_size = ctx->info.sram_size;
		}
	}

	return ctx;
}

void jz_aux_close(jz_aux_ctx_t *ctx)
{
	if (!ctx)
		return;
	if (ctx->fd >= 0)
		ioctl(ctx->fd, JZ_AUX_IOC_STOP, 0);
	if (ctx->sram && ctx->sram_mapped_size)
		munmap((void *)ctx->sram, ctx->sram_mapped_size);
	if (ctx->tcsm1)
		munmap((void *)ctx->tcsm1, JZ_AUX_TCSM1_SIZE);
	if (ctx->tcsm0)
		munmap((void *)ctx->tcsm0, JZ_AUX_TCSM0_SIZE);
	if (ctx->fd >= 0)
		close(ctx->fd);
	free(ctx);
}

int jz_aux_load(jz_aux_ctx_t *ctx, const void *fw_data, size_t fw_size,
                int clear_tcsm0, int auto_start)
{
	if (!ctx || !fw_data || fw_size == 0 || fw_size > JZ_AUX_TCSM1_SIZE)
		return -1;

	struct jz_aux_load_req req;
	req.fw_ptr      = (uint32_t)(uintptr_t)fw_data;
	req.fw_size     = (uint32_t)fw_size;
	req.clear_tcsm0 = clear_tcsm0 ? 1U : 0U;
	req.auto_start  = auto_start ? 1U : 0U;
	return ioctl(ctx->fd, JZ_AUX_IOC_LOAD, &req);
}

int jz_aux_load_file(jz_aux_ctx_t *ctx, const char *path,
                     int clear_tcsm0, int auto_start)
{
	FILE *fp = fopen(path, "rb");
	if (!fp)
		return -1;
	fseek(fp, 0, SEEK_END);
	long sz = ftell(fp);
	fseek(fp, 0, SEEK_SET);
	if (sz <= 0 || (size_t)sz > JZ_AUX_TCSM1_SIZE) {
		fclose(fp);
		return -1;
	}
	void *buf = malloc((size_t)sz);
	if (!buf) {
		fclose(fp);
		return -1;
	}
	if (fread(buf, 1, (size_t)sz, fp) != (size_t)sz) {
		free(buf);
		fclose(fp);
		return -1;
	}
	fclose(fp);
	int rc = jz_aux_load(ctx, buf, (size_t)sz, clear_tcsm0, auto_start);
	free(buf);
	return rc;
}

int jz_aux_start(jz_aux_ctx_t *ctx)
{
	return ctx ? ioctl(ctx->fd, JZ_AUX_IOC_START, 0) : -1;
}

int jz_aux_stop(jz_aux_ctx_t *ctx)
{
	return ctx ? ioctl(ctx->fd, JZ_AUX_IOC_STOP, 0) : -1;
}

int jz_aux_status(jz_aux_ctx_t *ctx, struct jz_aux_status *st)
{
	return (ctx && st) ? ioctl(ctx->fd, JZ_AUX_IOC_STATUS, st) : -1;
}

volatile void *jz_aux_map_tcsm1(jz_aux_ctx_t *ctx)
{
	if (!ctx || ctx->fd < 0)
		return NULL;
	if (ctx->tcsm1)
		return ctx->tcsm1;
	void *t1 = mmap(NULL, JZ_AUX_TCSM1_SIZE, PROT_READ | PROT_WRITE,
	                MAP_SHARED, ctx->fd, JZ_AUX_MMAP_TCSM1);
	if (t1 == MAP_FAILED)
		return NULL;
	ctx->tcsm1 = t1;
	return ctx->tcsm1;
}

int jz_aux_dma_alloc(jz_aux_ctx_t *ctx, size_t size, uint32_t flags, jz_aux_dma_buf_t *out)
{
	if (!ctx || ctx->fd < 0 || !out || size == 0)
		return -1;
	memset(out, 0, sizeof(*out));

	struct jz_aux_dma_alloc req;
	memset(&req, 0, sizeof(req));
	req.size  = (uint32_t)size;
	req.flags = flags;
	if (ioctl(ctx->fd, JZ_AUX_IOC_DMA_ALLOC, &req) < 0)
		return -1;

	void *ptr = mmap(NULL, req.alloc_size, PROT_READ | PROT_WRITE,
	                 MAP_SHARED, ctx->fd, (off_t)req.mmap_offset);
	if (ptr == MAP_FAILED) {
		ioctl(ctx->fd, JZ_AUX_IOC_DMA_FREE, &req.slot);
		return -1;
	}

	out->virt  = ptr;
	out->phys  = req.phys_addr;
	out->size  = req.alloc_size;
	out->slot  = req.slot;
	out->flags = flags;
	return 0;
}

void jz_aux_dma_free(jz_aux_ctx_t *ctx, jz_aux_dma_buf_t *buf)
{
	if (!buf)
		return;
	if (buf->virt && buf->size)
		munmap(buf->virt, buf->size);
	if (ctx && ctx->fd >= 0 && buf->size) {
		uint32_t slot = buf->slot;
		ioctl(ctx->fd, JZ_AUX_IOC_DMA_FREE, &slot);
	}
	memset(buf, 0, sizeof(*buf));
}

int jz_aux_dma_sync(jz_aux_ctx_t *ctx, const jz_aux_dma_buf_t *buf,
                    uint32_t offset, uint32_t size, uint32_t dir)
{
	if (!ctx || ctx->fd < 0 || !buf || !buf->size)
		return -1;
	if (buf->flags & JZ_AUX_DMA_UNCACHED)
		return 0;

	struct jz_aux_dma_sync req;
	req.slot   = buf->slot;
	req.offset = offset;
	req.size   = size;
	req.dir    = dir;
	return ioctl(ctx->fd, JZ_AUX_IOC_DMA_SYNC, &req);
}

int jz_aux_pin_pages(jz_aux_ctx_t *ctx, const void *user_ptr, size_t size_bytes,
                     uint32_t *phys_list)
{
	if (!ctx || ctx->fd < 0 || !user_ptr || !phys_list || size_bytes == 0)
		return -1;

	struct jz_aux_pin_pages req;
	memset(&req, 0, sizeof(req));
	req.user_vaddr    = (uint32_t)(uintptr_t)user_ptr;
	req.size_bytes    = (uint32_t)size_bytes;
	req.phys_list_ptr = (uint32_t)(uintptr_t)phys_list;
	if (ioctl(ctx->fd, JZ_AUX_IOC_PIN_PAGES, &req) < 0)
		return -1;
	return (int)req.n_pages;
}

void jz_aux_unpin_pages(jz_aux_ctx_t *ctx)
{
	if (ctx && ctx->fd >= 0)
		ioctl(ctx->fd, JZ_AUX_IOC_UNPIN_PAGES, 0);
}
