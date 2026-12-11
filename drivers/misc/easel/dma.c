// SPDX-License-Identifier: GPL-2.0-only
/* Easel uses the legacy viewport-based DesignWare endpoint DMA engine. */
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>

#include "mailbox.h"

#define DMA_CHANNEL		1
#define DMA_COMPLETE		BIT(DMA_CHANNEL)
#define DMA_ABORTED		BIT(16 + DMA_CHANNEL)
#define DMA_VIEWPORT		0xa6c
#define DMA_CH_CTL		0xa70
#define DMA_CH_SIZE		0xa78
#define DMA_CH_SRC_LO		0xa7c
#define DMA_CH_SRC_HI		0xa80
#define DMA_CH_DST_LO		0xa84
#define DMA_CH_DST_HI		0xa88

struct easel_dma_regs {
	u16 enable;
	u16 start;
	u16 status;
	u16 mask;
	u16 clear;
};

static const struct easel_dma_regs dma_read = { 0x99c, 0x9a0, 0xa10, 0xa18, 0xa1c };
static const struct easel_dma_regs dma_write = { 0x97c, 0x980, 0x9bc, 0x9c4, 0x9c8 };

/* Caller serializes access to the shared channel viewport. */
int easel_dma_block(struct pci_dev *pci, dma_addr_t host, u32 easel,
			   u32 size, bool upload)
{
	const struct easel_dma_regs *r = upload ? &dma_read : &dma_write;
	u64 src = upload ? host : easel;
	u64 dst = upload ? easel : host;
	u32 status = 0;
	int err, ret;

	if (pci_write_config_dword(pci, r->enable, 1) ||
	    pci_write_config_dword(pci, r->mask, 0) ||
	    pci_write_config_dword(pci, r->clear, DMA_COMPLETE | DMA_ABORTED) ||
	    pci_write_config_dword(pci, DMA_VIEWPORT, DMA_CHANNEL | (upload ? BIT(31) : 0)) ||
	    pci_write_config_dword(pci, DMA_CH_CTL, BIT(26) | BIT(3)) ||
	    pci_write_config_dword(pci, DMA_CH_SIZE, size) ||
	    pci_write_config_dword(pci, DMA_CH_SRC_LO, lower_32_bits(src)) ||
	    pci_write_config_dword(pci, DMA_CH_SRC_HI, upper_32_bits(src)) ||
	    pci_write_config_dword(pci, DMA_CH_DST_LO, lower_32_bits(dst)) ||
	    pci_write_config_dword(pci, DMA_CH_DST_HI, upper_32_bits(dst)) ||
	    pci_write_config_dword(pci, r->start, DMA_CHANNEL))
		return -EIO;

	ret = read_poll_timeout(pci_read_config_dword, err,
				err || (status & (DMA_COMPLETE | DMA_ABORTED)), 25, 100000,
				false, pci, r->status, &status);
	if (ret || err || (status & DMA_ABORTED)) {
		pci_write_config_dword(pci, r->start, BIT(31) | DMA_CHANNEL);
		pci_write_config_dword(pci, r->enable, 0);
		pci_clear_master(pci);
		pci_wait_for_pending_transaction(pci);
		dev_err(&pci->dev, "DMA %s at %#x failed, status %#x\n",
			upload ? "upload" : "readback", easel, status);
		return ret ?: -EIO;
	}
	return pci_write_config_dword(pci, r->clear, DMA_COMPLETE) ? -EIO : 0;
}

int easel_dma_upload(struct pci_dev *pci, u32 target, const u8 *data, size_t len,
		     void *bounce, dma_addr_t dma)
{
	size_t n;
	int ret;

	while (len) {
		n = min_t(size_t, len, EASEL_DMA_CHUNK);
		memcpy(bounce, data, n);
		dma_wmb();
		ret = easel_dma_block(pci, dma, target, n, true);
		if (ret)
			return ret;
		/* Invalidate our expected bytes before checking the reverse transfer. */
		memset(bounce, ~data[0], n);
		dma_wmb();
		ret = easel_dma_block(pci, dma, target, n, false);
		if (ret)
			return ret;
		dma_rmb();
		if (memcmp(bounce, data, n))
			return -EBADMSG;
		data += n;
		target += n;
		len -= n;
		cond_resched();
	}
	return 0;
}
