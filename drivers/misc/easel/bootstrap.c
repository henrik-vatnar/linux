// SPDX-License-Identifier: GPL-2.0-only
/*
 * Pixel 2 Easel firmware bootstrap. Register sequence and timings from
 * Intel's wahoo mnh-ddr.c, mnh-clk.c and mnh-sm.c (ddfd598aee10).
 *
 * BAR2 remains mapped to the peripheral space by the MIPI bridge.
 * BAR4 is a separate 4 MiB window onto Easel DDR for the command channel.
 * The endpoint DMA engine uploads and reads back each firmware component.
 */
#include <crypto/sha2.h>
#include <linux/auxiliary_bus.h>
#include <linux/bitfield.h>
#include <linux/dma-mapping.h>
#include <linux/firmware.h>
#include <linux/hex.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/regulator/bcm15602-easel.h>
#include <linux/sizes.h>
#include <linux/unaligned.h>

#include "mailbox.h"

#define SCU			0x3000
#define SCU_POWER_MODE		(SCU + 0x24)
#define SCU_BOOT_ARGS		(SCU + 0x28)
#define SCU_BOOT_TRACE		(SCU + 0x2c)
#define SCU_CLK_DIV		(SCU + 0x80)
#define SCU_CLK_CTL		(SCU + 0x84)
#define SCU_LP_CFG		(SCU + 0xa8)
#define SCU_LP_STS		(SCU + 0xac)
#define SCU_PLL_KEY		(SCU + 0xb4)
#define SCU_DDR_PLL		(SCU + 0xd8)
#define SCU_DDR_PLL_STS		(SCU + 0xdc)
#define SCU_FSP(n)		(SCU + 0xf0 + 4 * (n))
#define CTL(n)			(0x8000 + 4 * (n))
#define PI(n)			(0x9000 + 4 * (n))
#define PHY(n)			(0xa000 + 4 * (n))
#define PCIE_GP(n)		(0xc0080 + 4 * (n))

#define PLL_FREEZE		BIT(16)
#define PLL_POWERDOWN		(BIT(6) | BIT(5))
#define DDR_INIT_DONE		BIT(4)
#define PHY_MULTICAST		BIT(8)
#define PHY_FREQ_INDEX		GENMASK(17, 16)

struct phy_override {
	u16 index;
	u32 value;
};

#include "easel-ddr-settings.h"

static void update(void __iomem *addr, u32 mask, u32 val)
{
	writel((readl(addr) & ~mask) | (val & mask), addr);
}

static int start_ddr_pll(void __iomem *io, bool clear_bypass)
{
	u32 val;
	int ret;

	update(io + SCU_DDR_PLL, PLL_FREEZE, PLL_FREEZE);
	update(io + SCU_DDR_PLL, PLL_POWERDOWN | (clear_bypass ? BIT(0) : 0), 0);
	update(io + SCU_DDR_PLL, PLL_FREEZE, 0);
	ret = readl_poll_timeout(io + SCU_DDR_PLL_STS, val, val & BIT(0), 1, 1000);
	return ret;
}

static void write_settings(void __iomem *regs, const u32 *settings, size_t n)
{
	size_t i;

	for (i = 0; i < n; i++)
		if (settings[i])
			writel(settings[i], regs + 4 * i);
}

static void set_phy_freq(void __iomem *io, u32 index,
			 const struct phy_override *settings, size_t n)
{
	size_t i;

	update(io + PHY(1025), PHY_MULTICAST | PHY_FREQ_INDEX,
	       FIELD_PREP(PHY_FREQ_INDEX, index));
	for (i = 0; i < n; i++)
		writel(settings[i].value, io + PHY(settings[i].index));
}

static int train_ddr(struct device *dev, void __iomem *io)
{
	u32 val;
	int ret, i;

	ret = bcm15602_easel_release_ddr_pads();
	if (ret)
		return dev_err_probe(dev, ret, "failed to release DDR pads\n");
	writel(0x4cd9, io + SCU_PLL_KEY);
	ret = start_ddr_pll(io, false);
	if (ret) {
		writel(0, io + SCU_PLL_KEY);
		return dev_err_probe(dev, ret, "DDR PLL failed to lock\n");
	}
	for (i = 0; i < ARRAY_SIZE(fsp_settings); i++)
		writel(fsp_settings[i], io + SCU_FSP(i));
	update(io + SCU_CLK_DIV, GENMASK(19, 8), fsp_settings[0] >> 8);
	update(io + SCU_CLK_CTL, BIT(0), fsp_settings[0] >> 28);
	update(io + SCU_LP_CFG, BIT(31), 0);
	writel(0, io + SCU_PLL_KEY);

	val = readl(io + CTL(0));
	if (!val || val == U32_MAX || (val & BIT(0)))
		return dev_err_probe(dev, -EIO, "expected idle DDR controller, got %#x\n", val);
	write_settings(io + CTL(0), ctl_settings, ARRAY_SIZE(ctl_settings));
	update(io + CTL(164), 0xff, 0xd0);
	write_settings(io + PI(0), pi_settings, ARRAY_SIZE(pi_settings));
	update(io + PHY(1025), PHY_FREQ_INDEX | PHY_MULTICAST, PHY_MULTICAST);
	write_settings(io + PHY(0), phy_settings, ARRAY_SIZE(phy_settings));
	set_phy_freq(io, 1, phy_set_a, ARRAY_SIZE(phy_set_a));
	set_phy_freq(io, 2, phy_set_b, ARRAY_SIZE(phy_set_b));

	update(io + PI(0), BIT(0), BIT(0));
	update(io + CTL(0), BIT(0), BIT(0));
	ret = readl_poll_timeout(io + CTL(227), val, val & DDR_INIT_DONE, 100, 45000);
	if (ret)
		return dev_err_probe(dev, ret,
				     "DDR status %#x, PI IRQ %#x, training WR/RD/CA %#x/%#x/%#x, clocks %#x/%#x FSP0 %#x\n",
				     val, readl(io + PI(172)), readl(io + PI(76)),
				     readl(io + PI(96)), readl(io + PI(118)),
				     readl(io + SCU_CLK_CTL), readl(io + SCU_CLK_DIV),
				     readl(io + SCU_FSP(0)));
	writel(0xf, io + CTL(230));
	writel(U32_MAX, io + CTL(229));
	update(io + CTL(165), 0x01010100, 0x01010100);
	update(io + CTL(166), BIT(0), BIT(0));
	update(io + CTL(124), 0xff00, 0xff00);
	update(io + CTL(122), 0x70f0f, 0x40f04);

	/* Switch to the trained high frequency operating point (FSP3). */
	update(io + SCU_CLK_CTL, BIT(0), BIT(0));
	writel(0x4cd9, io + SCU_PLL_KEY);
	ret = start_ddr_pll(io, true);
	writel(0, io + SCU_PLL_KEY);
	if (ret)
		return ret;
	update(io + SCU_LP_CFG, BIT(31) | GENMASK(9, 8) | GENMASK(7, 0), 0x38a);
	update(io + SCU_LP_CFG, BIT(15), BIT(15));
	ret = readl_poll_timeout(io + SCU_LP_STS, val, val & BIT(1), 1, 10000);
	if (ret || (val & BIT(0)) || FIELD_GET(GENMASK(18, 16), val) != 3)
		return dev_err_probe(dev, ret ?: -EIO, "DDR frequency switch, status %#x\n", val);
	writel(BIT(1), io + SCU_LP_STS);
	writel(0xf, io + CTL(230));
	writel(U32_MAX, io + CTL(229));
	dev_info(dev, "LPDDR4 trained at FSP3\n");
	return 0;
}

/* Known-good vendor image set; verify all four before changing hardware. */
static const struct {
	const char *name;
	const char *sha256;
	u32 dst;
	u32 max_size;
} parts[] = {
	{ "easel/fip.bin", "e1e8c2fcea2a04b91d1921219207a21150bd3bdc9c89681bed4919c0cce59845",
	  0x40000000, SZ_512K },
	{ "easel/Image", "727b932a61c6fa90325803d65a2eb3d8cca2b2c5dc9a4a8e3b6b8f98edc60ea0",
	  0x40080000, SZ_8M },
	{ "easel/mnh.dtb", "7f60ed535bc8bf3b7e53b758f092345de3f806ccbf8a21d0e261d18fd6292b3b",
	  0x40880000, SZ_64K },
	{ "easel/ramdisk.img", "d334d38f902186a3d52e635ca0dccca3aced4239a154785e3a2e2cf287d42bd0",
	  0x40890000, SZ_64M },
};

static int get_parts(struct device *dev, const struct firmware **fw)
{
	u8 digest[SHA256_DIGEST_SIZE], expected[SHA256_DIGEST_SIZE];
	size_t i;
	int ret;

	for (i = 0; i < ARRAY_SIZE(parts); i++) {
		ret = request_firmware_direct(&fw[i], parts[i].name, dev);
		if (ret)
			return ret;
		if (!fw[i]->size || fw[i]->size > parts[i].max_size)
			return -EFBIG;
		sha256(fw[i]->data, fw[i]->size, digest);
		if (hex2bin(expected, parts[i].sha256, sizeof(expected)) ||
		    memcmp(digest, expected, sizeof(digest)))
			return dev_err_probe(dev, -EKEYREJECTED, "unrecognized %s\n", parts[i].name);
	}
	return 0;
}

/* iATU inbound region 0 matches BAR4; region 1 for BAR2 is untouched. */
int easel_select_ddr_window(struct pci_dev *pci, u32 base)
{
	u32 ctrl;

	if (pci_write_config_dword(pci, 0x900, BIT(31)) ||
	    pci_write_config_dword(pci, 0x918, base) ||
	    pci_write_config_dword(pci, 0x91c, 0) ||
	    pci_write_config_dword(pci, 0x904, 0) ||
	    pci_write_config_dword(pci, 0x908, 0xc0000400) ||
	    pci_read_config_dword(pci, 0x908, &ctrl) || ctrl != 0xc0000400)
		return -EIO;
	return 0;
}

static int start_firmware(struct device *dev, void __iomem *io,
			  const struct firmware **fw)
{
	struct pci_dev *pci = to_pci_dev(dev->parent);
	void __iomem *ddr;
	struct easel_mailbox *mb;
	size_t off, len, i;
	u32 sbl, ring;
	dma_addr_t dma;
	void *bounce;
	int ret;

	if (fw[0]->size < 0x30 || pci_resource_len(pci, 4) != SZ_4M)
		return -EINVAL;
	off = get_unaligned_le32(fw[0]->data + 0x20);
	sbl = get_unaligned_le32(fw[0]->data + 0x28);
	if (!sbl || off > fw[0]->size || sbl > fw[0]->size - off)
		return -EINVAL;
	if (readl(io + PCIE_GP(0)) || readl(io + PCIE_GP(1)))
		return dev_err_probe(dev, -EBUSY, "expected cold boot mailbox\n");
	ret = pci_request_region(pci, 4, "easel-firmware");
	if (ret)
		return ret;
	ddr = pci_iomap(pci, 4, 0);
	if (!ddr) {
		ret = -ENOMEM;
		goto release_region;
	}
	mb = easel_mailbox_prepare(dev, io);
	if (IS_ERR(mb)) {
		ret = PTR_ERR(mb);
		goto unmap;
	}
	ret = train_ddr(dev, io);
	if (ret)
		goto unmap;
	bounce = dma_alloc_coherent(&pci->dev, EASEL_DMA_CHUNK, &dma, GFP_KERNEL);
	if (!bounce) {
		ret = -ENOMEM;
		goto unmap;
	}
	for (i = 0; i < ARRAY_SIZE(parts); i++) {
		len = i ? fw[i]->size : sbl;
		ret = easel_dma_upload(pci, parts[i].dst, fw[i]->data + (i ? 0 : off),
				       len, bounce, dma);
		if (ret) {
			dev_err(dev, "DDR upload/readback of %s failed: %d\n", parts[i].name, ret);
			break;
		}
	}
	dma_free_coherent(&pci->dev, EASEL_DMA_CHUNK, bounce, dma);
	if (ret)
		goto unmap;
	writel(parts[0].dst, io + PCIE_GP(4));
	writel(0x00101000, io + PCIE_GP(5));
	writel(sbl, io + PCIE_GP(6));
	writel(parts[1].dst, io + PCIE_GP(7));
	writel(parts[2].dst, io + PCIE_GP(3));
	writel(0, io + SCU_BOOT_ARGS);
	writel(1, io + SCU_POWER_MODE);
	writel(1, io + PCIE_GP(0));
	ret = readl_poll_timeout(io + PCIE_GP(1), ring, ring, 1000, 5000000);
	if (!ret && (ring < 0x40000000 || ring >= 0x80000000 || !IS_ALIGNED(ring, 4)))
		ret = -EPROTO;
	dev_info(dev, "firmware trace %#x, command ring %#x, bootstrap %d\n",
		 readl(io + SCU_BOOT_TRACE), ring, ret);
	if (!ret)
		ret = easel_mailbox_connect(mb, ddr, ring);
	if (!ret)
		return 0; /* transport owns BAR4 until shutdown */
unmap:
	pci_iounmap(pci, ddr);
release_region:
	pci_release_region(pci, 4);
	return ret;
}

static int easel_fw_probe(struct auxiliary_device *adev,
			  const struct auxiliary_device_id *id)
{
	const struct firmware *fw[ARRAY_SIZE(parts)] = {};
	struct device *dev = &adev->dev;
	int i, ret;

	ret = get_parts(dev, fw);
	if (!ret)
		ret = start_firmware(dev, dev_get_platdata(dev), fw);
	for (i = 0; i < ARRAY_SIZE(fw); i++)
		release_firmware(fw[i]);
	return ret;
}

static const struct auxiliary_device_id easel_fw_ids[] = {
	{ .name = "easel_mipi.firmware" },
	{}
};
MODULE_DEVICE_TABLE(auxiliary, easel_fw_ids);

static struct auxiliary_driver easel_fw_driver = {
	.probe = easel_fw_probe,
	.id_table = easel_fw_ids,
};
module_auxiliary_driver(easel_fw_driver);

MODULE_FIRMWARE("easel/fip.bin");
MODULE_FIRMWARE("easel/Image");
MODULE_FIRMWARE("easel/mnh.dtb");
MODULE_FIRMWARE("easel/ramdisk.img");
MODULE_DESCRIPTION("Pixel 2 Visual Core firmware bootstrap");
MODULE_LICENSE("GPL");
