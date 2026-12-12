/* SPDX-License-Identifier: GPL-2.0-only */
#ifndef _EASEL_MAILBOX_H
#define _EASEL_MAILBOX_H

#include <linux/pci.h>
#include <linux/sizes.h>

int easel_dma_block(struct pci_dev *pci, dma_addr_t host, u32 easel, u32 size, bool upload);

#define EASEL_DMA_CHUNK SZ_256K

struct easel_mailbox;

int easel_select_ddr_window(struct pci_dev *pci, u32 base);
int easel_dma_upload(struct pci_dev *pci, u32 target, const u8 *data, size_t len,
		     void *bounce, dma_addr_t dma);
struct easel_mailbox *easel_mailbox_prepare(struct device *dev, void __iomem *io);
int easel_mailbox_connect(struct easel_mailbox *mb, void __iomem *ddr, u32 ring);

#endif
