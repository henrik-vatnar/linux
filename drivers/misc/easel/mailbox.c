// SPDX-License-Identifier: GPL-2.0-only
/*
 * AP side of the wahoo command channel. Each side produces in the other's
 * memory. Offsets and message layout follow google-easel-comm-shared.h.
 */
#include <linux/compat.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/sizes.h>
#include <linux/vmalloc.h>
#include <linux/uaccess.h>
#include <linux/miscdevice.h>

#include "mailbox.h"
#include "frontend.h"
#include "google-easel-comm-private.h"
#include "mnh-sm.h"

#define EASEL_CHANNEL_SIZE	(100 * SZ_1K)
#define EASEL_OUTBOUND_BASE	0x80000000
#define EASEL_CLUSTER		0xc0000
#define EASEL_SW_INT		(EASEL_CLUSTER + 0)
#define EASEL_SW_INT_ENABLE	(EASEL_CLUSTER + 4)
#define EASEL_MSI_REASON	(EASEL_CLUSTER + 0x8c)
#define EASEL_MSI_MSG		1
#define EASEL_MSI_CRASH		3
#define EASEL_MSI_WRAP		5

struct easel_mailbox {
	struct pci_dev *pci;
	void __iomem *io;
	struct device *dev;
	bool connected;
	bool crashed;
	void __iomem *remote;
	void *local;
	dma_addr_t dma;
	void __iomem *bar4;
	struct mutex transfer;
};

static struct easel_mailbox *client;
static atomic_t manager_active = ATOMIC_INIT(0);

static irqreturn_t easel_doorbell(int irq, void *data)
{
	struct easel_mailbox *mb = data;

	switch (readl(mb->io + EASEL_MSI_REASON)) {
	case EASEL_MSI_WRAP:
		if (READ_ONCE(mb->connected))
			easelcomm_cmd_channel_wrap_handler();
		break;
	case EASEL_MSI_CRASH:
		WRITE_ONCE(mb->crashed, true);
		atomic_set(&manager_active, 0);
		dev_err(mb->dev, "firmware reported a crash\n");
		break;
	case EASEL_MSI_MSG:
		if (READ_ONCE(mb->connected))
			easelcomm_cmd_channel_data_handler();
		break;
	}
	return IRQ_HANDLED;
}

static void easel_release_msi(void *data)
{
	pci_free_irq_vectors(data);
}

struct easel_mailbox *easel_mailbox_prepare(struct device *dev, void __iomem *io)
{
	struct pci_dev *pci = to_pci_dev(dev->parent);
	struct easel_mailbox *mb;
	int ret;

	mb = devm_kzalloc(dev, sizeof(*mb), GFP_KERNEL);
	if (!mb)
		return ERR_PTR(-ENOMEM);
	mb->pci = pci;
	mb->io = io;
	mb->dev = dev;
	mutex_init(&mb->transfer);
	ret = dma_set_mask_and_coherent(&pci->dev, DMA_BIT_MASK(32));
	if (ret)
		return ERR_PTR(ret);
	ret = pci_alloc_irq_vectors(pci, 1, 1, PCI_IRQ_MSI);
	if (ret < 0)
		return ERR_PTR(dev_err_probe(dev, ret, "cannot enable MSI\n"));
	ret = devm_add_action_or_reset(dev, easel_release_msi, pci);
	if (ret)
		return ERR_PTR(ret);
	ret = devm_request_threaded_irq(dev, pci_irq_vector(pci, 0), NULL,
					easel_doorbell, IRQF_ONESHOT, "easel", mb);
	return ret ? ERR_PTR(ret) : mb;
}

static int easel_route_channel(struct pci_dev *pci, dma_addr_t target)
{
	u32 ctrl;

	if (pci_write_config_dword(pci, 0x900, 1) ||
	    pci_write_config_dword(pci, 0x90c, EASEL_OUTBOUND_BASE) ||
	    pci_write_config_dword(pci, 0x910, 0) ||
	    pci_write_config_dword(pci, 0x914, EASEL_OUTBOUND_BASE + EASEL_CHANNEL_SIZE - 1) ||
	    pci_write_config_dword(pci, 0x918, lower_32_bits(target)) ||
	    pci_write_config_dword(pci, 0x91c, upper_32_bits(target)) ||
	    pci_write_config_dword(pci, 0x904, 0) ||
	    pci_write_config_dword(pci, 0x908, BIT(31) | BIT(27)) ||
	    pci_read_config_dword(pci, 0x908, &ctrl) || ctrl != (BIT(31) | BIT(27)))
		return -EIO;
	return 0;
}

/* The stock packet layer supports one AP link. The probe calls it only
 * after the firmware has posted a ring within the BAR4 window.
 */
int easelcomm_hw_ap_setup_cmdchans(void)
{
	return easel_route_channel(client->pci, client->dma);
}

int easelcomm_hw_remote_write(void *data, size_t len, u64 off)
{
	if (len > EASEL_CHANNEL_SIZE || off > EASEL_CHANNEL_SIZE - len)
		return -EINVAL;
	memcpy_toio(client->remote + off, data, len);
	return 0;
}

static int easel_notify(u32 bit)
{
	void __iomem *io = client->io;

	readl(client->remote);
	writel(readl(io + EASEL_SW_INT_ENABLE) | bit, io + EASEL_SW_INT_ENABLE);
	writel(BIT(31) | bit, io + EASEL_SW_INT);
	return 0;
}

int easelcomm_hw_send_data_interrupt(void)
{
	return easel_notify(BIT(1));
}

int easelcomm_hw_send_wrap_interrupt(void)
{
	return easel_notify(BIT(3));
}

struct wire_extent {
	__le64 address;
	__le64 size;
};

struct user_transfer {
	struct device *dev;
	void __user *user;
	void *cpu;
	dma_addr_t dma;
	size_t size;
};

void easelcomm_hw_destroy_scatterlist(void *data)
{
	struct user_transfer *x = data;

	if (x->cpu)
		dma_free_coherent(x->dev, x->size, x->cpu, x->dma);
	kfree(x);
}

void *easelcomm_hw_build_scatterlist(struct easelcomm_kbuf_desc *desc,
				     u32 *size, void **context,
				     enum easelcomm_dma_direction dir)
{
	struct wire_extent *wire;
	struct user_transfer *x;

	if (desc->buf_type != EASELCOMM_DMA_BUFFER_USER || !desc->buf_size ||
	    desc->buf_size > SZ_32M)
		return NULL;
	x = kzalloc(sizeof(*x), GFP_KERNEL);
	if (!x)
		return NULL;
	x->dev = &client->pci->dev;
	x->size = desc->buf_size;
	x->user = desc->buf;
	x->cpu = dma_alloc_coherent(x->dev, x->size, &x->dma, GFP_KERNEL);
	if (!x->cpu)
		goto fail;
	if (dir == EASELCOMM_DMA_DIR_TO_SERVER &&
	    copy_from_user(x->cpu, x->user, x->size))
		goto fail;
	wire = vzalloc(2 * sizeof(*wire));
	if (!wire)
		goto fail;
	wire[0].address = cpu_to_le64(x->dma);
	wire[0].size = cpu_to_le64(x->size);
	dma_wmb();
	*context = x;
	*size = 2 * sizeof(*wire);
	return wire;
fail:
	easelcomm_hw_destroy_scatterlist(x);
	return NULL;
}

int easel_finish_receive(void *context)
{
	struct user_transfer *x = context;

	dma_rmb();
	return copy_to_user(x->user, x->cpu, x->size) ? -EFAULT : 0;
}

int easelcomm_hw_verify_scatterlist(struct easelcomm_dma_xfer_info *info)
{
	const struct wire_extent *wire = info->sg_local;
	const struct user_transfer *x = info->sg_local_localdata;

	return !wire || !x || info->sg_local_size != 2 * sizeof(*wire) ||
		le64_to_cpu(wire[0].address) != x->dma ||
		le64_to_cpu(wire[0].size) != x->size || wire[1].address || wire[1].size;
}

u64 easelcomm_hw_scatterlist_sblk_addr(void *wire)
{
	return le64_to_cpu(((struct wire_extent *)wire)->address);
}

static bool easel_ddr_range(u64 addr, u32 size)
{
	return addr >= 0x40000000 && addr < 0x80000000 && size <= 0x80000000 - addr;
}

int easelcomm_hw_ap_dma_sblk_transfer(u64 host, u64 local, u32 size, bool upload)
{
	int ret;

	if (!easel_ddr_range(local, size))
		return -ERANGE;
	mutex_lock(&client->transfer);
	ret = easel_dma_block(client->pci, host, local, size, upload);
	mutex_unlock(&client->transfer);
	return ret;
}

/* Firmware uses DesignWare list descriptors when the remote image spans
 * several extents. Validate each descriptor against this request before
 * transferring it, including the AP-side IOVA and the endpoint DDR bounds.
 */
struct dma_descriptor {
	__le32 flags, size;
	__le64 source, destination;
};

int easel_transfer_list(void *context, u64 addr, bool upload)
{
	struct user_transfer *x = context;
	struct dma_descriptor *entry;
	dma_addr_t scratch;
	size_t pos = 0;
	u32 count = 0;
	int ret = -EPROTO;

	entry = dma_alloc_coherent(x->dev, sizeof(*entry), &scratch, GFP_KERNEL);
	if (!entry)
		return -ENOMEM;
	mutex_lock(&client->transfer);
	while (pos < x->size && count++ < 2 * DIV_ROUND_UP(x->size, PAGE_SIZE) + 16) {
		u64 host, local;
		u32 flags, len;

		if (!IS_ALIGNED(addr, 4) || !easel_ddr_range(addr, sizeof(*entry)))
			break;
		ret = easel_dma_block(client->pci, scratch, addr, sizeof(*entry), false);
		if (ret)
			break;
		dma_rmb();
		ret = -EPROTO;
		flags = le32_to_cpu(entry->flags);
		if (flags & BIT(2)) {
			addr = le64_to_cpu(entry->source);
			continue;
		}
		host = le64_to_cpu(upload ? entry->source : entry->destination);
		local = le64_to_cpu(upload ? entry->destination : entry->source);
		len = le32_to_cpu(entry->size);
		if (!len || len > x->size - pos || host != x->dma + pos ||
		    !easel_ddr_range(local, len))
			break;
		ret = easel_dma_block(client->pci, host, local, len, upload);
		if (ret)
			break;
		pos += len;
		addr += sizeof(*entry);
	}
	mutex_unlock(&client->transfer);
	dma_free_coherent(x->dev, sizeof(*entry), entry, scratch);
	return pos == x->size ? 0 : (ret ?: -EPROTO);
}

static long easel_state_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	const char version[FW_VER_SIZE] = "20181102.5108589.002.000";

	if (!atomic_read(&manager_active))
		return -ENODEV;
	switch (cmd) {
	case MNH_SM_IOC_GET_STATE:
	case _IOR(MNH_SM_IOC_MAGIC, 1, __u32):
		return put_user(MNH_STATE_ACTIVE, (int __user *)arg);
	case MNH_SM_IOC_GET_FW_VER:
		return copy_to_user((void __user *)arg, version, sizeof(version)) ? -EFAULT : 0;
	case MNH_SM_IOC_WAIT_FOR_POWER:
		return 0;
	case MNH_SM_IOC_WAIT_FOR_STATE:
	case MNH_SM_IOC_SET_STATE:
		return arg == MNH_STATE_ACTIVE ? 0 : -EOPNOTSUPP;
	default:
		return -ENOTTY;
	}
}

static ssize_t boot_trace_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%x\n", readl(client->io + 0x302c));
}
static DEVICE_ATTR_RO(boot_trace);

static ssize_t error_event_show(struct device *dev, struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(client->crashed));
}
static DEVICE_ATTR_RO(error_event);

static struct attribute *state_attrs[] = {
	&dev_attr_boot_trace.attr, &dev_attr_error_event.attr, NULL,
};
ATTRIBUTE_GROUPS(state);

static const struct file_operations manager_ops = {
	.owner = THIS_MODULE,
	.unlocked_ioctl = easel_state_ioctl,
	.compat_ioctl = easel_state_ioctl,
};

static struct miscdevice manager = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "mnh_sm",
	.mode = 0600,
	.fops = &manager_ops,
	.groups = state_groups,
};

static void easel_detach(void *data)
{
	struct easel_mailbox *mb = data;

	atomic_set(&manager_active, 0);
	misc_deregister(&manager);
	WRITE_ONCE(mb->connected, false);
	synchronize_irq(pci_irq_vector(mb->pci, 0));
	easelcomm_pcie_hotplug_out();
	easelcomm_exit();
	pci_clear_master(mb->pci);
	pci_wait_for_pending_transaction(mb->pci);
	pci_write_config_dword(mb->pci, 0x900, 1);
	pci_write_config_dword(mb->pci, 0x908, 0);
	dma_free_coherent(&mb->pci->dev, EASEL_CHANNEL_SIZE, mb->local, mb->dma);
	pci_iounmap(mb->pci, mb->bar4);
	pci_release_region(mb->pci, 4);
	client = NULL;
}

int easel_mailbox_connect(struct easel_mailbox *mb, void __iomem *ddr, u32 ring)
{
	u32 off = ring % SZ_4M;
	int ret;

	if (client || off > SZ_4M - EASEL_CHANNEL_SIZE)
		return -EINVAL;
	ret = easel_select_ddr_window(mb->pci, ring - off);
	if (ret)
		return ret;
	mb->bar4 = ddr;
	mb->remote = ddr + off;
	if (readq(mb->remote))
		return -EBUSY;
	mb->local = dma_alloc_coherent(&mb->pci->dev, EASEL_CHANNEL_SIZE, &mb->dma, GFP_KERNEL);
	if (!mb->local)
		return -ENOMEM;
	client = mb;
	ret = easelcomm_start();
	if (ret)
		goto free;
	ret = easelcomm_init_pcie_ready(mb->local);
	if (ret)
		goto stop;
	WRITE_ONCE(mb->connected, true);
	ret = easelcomm_client_remote_cmdchan_ready_handler();
	if (!ret)
		ret = misc_register(&manager);
	if (!ret) {
		ret = devm_add_action(mb->dev, easel_detach, mb);
		if (!ret) {
			atomic_set(&manager_active, !READ_ONCE(mb->crashed));
			return 0;
		}
		misc_deregister(&manager);
	}
	WRITE_ONCE(mb->connected, false);
	synchronize_irq(pci_irq_vector(mb->pci, 0));
	easelcomm_pcie_hotplug_out();
stop:
	easelcomm_exit();
free:
	pci_clear_master(mb->pci);
	pci_wait_for_pending_transaction(mb->pci);
	dma_free_coherent(&mb->pci->dev, EASEL_CHANNEL_SIZE, mb->local, mb->dma);
	client = NULL;
	return ret;
}
