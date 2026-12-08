// SPDX-License-Identifier: GPL-2.0
/*
 * ON Semiconductor LC898123F40 optical image stabilisation controller.
 *
 * Google Pixel 2 XL (taimen) rear camera module, 8-bit address 0x7C on CCI
 * master 0, beside the LC898214XD AF actuator (0xE4) and the IMX362 (0x34).
 * The part is a Cortex-M0 that boots its firmware from on-chip flash and
 * reads the gyro itself; the host only issues "high level commands": 16-bit
 * register addresses carrying 32-bit big-endian values.
 *
 * Everything here is what the vendor stack sends, taken from two places:
 *
 *  - libois_lc898123f40.so, whose ois_driver_open_lib() returns the driver
 *    parameters at .data+0: i2c_addr 0x7C, then 15 register-setting blocks
 *    of { u32 count; struct reg_settings_ois_t[800] } (0x4b04 bytes each) in
 *    the order libmmcamera2_sensor_modules.so names them ("ENABLE OIS,
 *    DISABLE OIS, MOVIE MODE, STILL MODE, CENTERING ON, CENTERING OFF, PAN
 *    TILT, ..."). The init block is empty -- nothing is downloaded. Enable
 *    is: poll 0xF100 == 0; 0xF012 = 1; poll 0xF100 == 0; 0xF01C = 1.
 *    Disable is 0xF012 = 0, movie mode 0xF013 = 2, still mode 0xF013 = 3.
 *
 *  - fw_update.c in the wahoo kernel: the firmware version is the low byte
 *    of RAM 0x8000 (0x19 is the last release; the kernel reflashed anything
 *    older), 0xF100 reads 0 once a command has completed, and writing a flash
 *    word index to 0xF01B then reading 0xF01B back returns that word of the
 *    module's calibration area, which starts at word 0x1A00.
 *
 * On taimen the controller reports firmware 0x19 and takes these commands
 * (0xF012 reads back 1, 0xF100 returns to 0). The 0xE001 shift readout does
 * not show whether stabilisation is working: on a phone at rest it is
 * noise either way, and under the haptic motor's 155 Hz it swings by the
 * same +-190 counts with stabilisation on or off.
 *
 * Stabilisation is switched on in still mode whenever the part is powered,
 * which is what the vendor HAL does whenever the rear camera opens. The
 * part is powered through runtime PM: on walleye the image sensor names it
 * (google,ois) and makes it a runtime-PM consumer, so the sensor wakes it
 * for each stream and its rails (which the part needs besides its own two)
 * come up first; idle, everything is off. The calibration area is
 * exposed as an nvmem device, one 32-bit word per four bytes, little-endian
 * -- the byte order of the vendor's calibration blob, so the field offsets
 * of libmmcamera_onsemi_lc898123f40xc_eeprom.so apply to it unchanged.
 *
 * NOT ported: the firmware reflash (F40_FlashDownload), and the gyro/hall
 * sample stream (0xE001) the vendor feeds its EIS.
 */

#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#define LC898123F40_REG_FW_VERSION	0x8000
#define LC898123F40_REG_OIS_ENABLE	0xf012
#define LC898123F40_REG_MODE		0xf013
#define LC898123F40_REG_SSC_ENABLE	0xf01c
#define LC898123F40_REG_CAL_READ	0xf01b
#define LC898123F40_REG_STATUS		0xf100

#define LC898123F40_MODE_STILL		3
#define LC898123F40_CAL_BASE		0x1a00
/* the vendor reads 0xb4c bytes; round up to whole words */
#define LC898123F40_CAL_WORDS		0x2d4

static const char * const lc898123f40_supply_names[] = {
	"vdd",		/* 1.8 V logic */
	"vdrv",		/* 2.8 V OIS coil driver */
};

struct lc898123f40 {
	struct regmap *regmap;
	struct mutex lock;	/* serialises command + readback pairs */
	struct regulator_bulk_data supplies[ARRAY_SIZE(lc898123f40_supply_names)];
};

static const struct regmap_config lc898123f40_regmap_config = {
	.reg_bits = 16,
	.val_bits = 32,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.cache_type = REGCACHE_NONE,
};

static int lc898123f40_wait_ready(struct lc898123f40 *ois)
{
	unsigned int val;

	return regmap_read_poll_timeout(ois->regmap, LC898123F40_REG_STATUS,
					val, !val, 10000, 500000);
}

/* write @val to @reg once the previous command has completed */
static int lc898123f40_command(struct lc898123f40 *ois, unsigned int reg,
			       unsigned int val)
{
	int ret;

	ret = lc898123f40_wait_ready(ois);
	if (ret)
		return ret;

	return regmap_write(ois->regmap, reg, val);
}

static int lc898123f40_enable(struct lc898123f40 *ois)
{
	int ret;

	mutex_lock(&ois->lock);
	ret = lc898123f40_command(ois, LC898123F40_REG_OIS_ENABLE, 1);
	if (!ret)
		ret = lc898123f40_command(ois, LC898123F40_REG_SSC_ENABLE, 1);
	if (!ret)
		ret = lc898123f40_command(ois, LC898123F40_REG_MODE,
					  LC898123F40_MODE_STILL);
	mutex_unlock(&ois->lock);

	return ret;
}

static int lc898123f40_cal_read(void *priv, unsigned int offset, void *val,
				size_t bytes)
{
	struct lc898123f40 *ois = priv;
	struct device *dev = regmap_get_device(ois->regmap);
	unsigned int word;
	u8 buf[4];
	int ret = 0;

	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return ret;

	mutex_lock(&ois->lock);
	while (bytes) {
		unsigned int skip = offset % 4, n = min_t(size_t, bytes, 4 - skip);

		ret = regmap_write(ois->regmap, LC898123F40_REG_CAL_READ,
				   LC898123F40_CAL_BASE + offset / 4);
		if (!ret)
			ret = regmap_read(ois->regmap, LC898123F40_REG_CAL_READ,
					  &word);
		if (ret)
			break;

		put_unaligned_le32(word, buf);
		memcpy(val, buf + skip, n);
		val += n;
		offset += n;
		bytes -= n;
	}
	mutex_unlock(&ois->lock);
	pm_runtime_put(dev);

	return ret;
}

static int lc898123f40_runtime_suspend(struct device *dev)
{
	struct lc898123f40 *ois = dev_get_drvdata(dev);

	return regulator_bulk_disable(ARRAY_SIZE(ois->supplies), ois->supplies);
}

/*
 * The firmware boots from flash; a command completes once it is up. Until
 * then the part does not even ACK, and it stays silent unless the image
 * sensor's rails are up too -- which the runtime-PM link to the sensor
 * guarantees before this runs. Errors during the wait are part of the
 * wait (the first CCI transfer after the rails rise can time out).
 */
static int lc898123f40_runtime_resume(struct device *dev)
{
	struct lc898123f40 *ois = dev_get_drvdata(dev);
	int ret, err;

	ret = regulator_bulk_enable(ARRAY_SIZE(ois->supplies), ois->supplies);
	if (ret)
		return ret;

	ret = read_poll_timeout(lc898123f40_wait_ready, err, !err, 10000,
				300000, false, ois);
	if (!ret)
		ret = lc898123f40_enable(ois);
	if (ret) {
		dev_dbg(dev, "controller not answering (%d/%d)\n", ret, err);
		regulator_bulk_disable(ARRAY_SIZE(ois->supplies), ois->supplies);
		return -ENODEV;
	}

	return 0;
}

static int lc898123f40_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct nvmem_config nvmem = {
		.name = dev_name(dev),
		.dev = dev,
		.owner = THIS_MODULE,
		.read_only = true,
		.size = LC898123F40_CAL_WORDS * 4,
		.reg_read = lc898123f40_cal_read,
	};
	struct lc898123f40 *ois;
	unsigned int fw, i;
	int ret;

	ois = devm_kzalloc(dev, sizeof(*ois), GFP_KERNEL);
	if (!ois)
		return -ENOMEM;

	mutex_init(&ois->lock);
	i2c_set_clientdata(client, ois);

	for (i = 0; i < ARRAY_SIZE(ois->supplies); i++)
		ois->supplies[i].supply = lc898123f40_supply_names[i];
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(ois->supplies),
				      ois->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	ois->regmap = devm_regmap_init_i2c(client, &lc898123f40_regmap_config);
	if (IS_ERR(ois->regmap))
		return PTR_ERR(ois->regmap);

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	/*
	 * Waking the part also wakes the image sensor that links to it. Until
	 * that sensor has probed and made the link, the part cannot answer:
	 * defer -- the sensor binding reruns deferred probes.
	 */
	ret = pm_runtime_resume_and_get(dev);
	if (ret)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "controller not answering (%d)\n", ret);

	ret = regmap_read(ois->regmap, LC898123F40_REG_FW_VERSION, &fw);
	pm_runtime_put(dev);
	if (ret)
		return ret;
	/* a blank RAM word means the firmware did not boot */
	if (!fw)
		return dev_err_probe(dev, -ENODEV, "no firmware running\n");

	nvmem.priv = ois;
	ret = PTR_ERR_OR_ZERO(devm_nvmem_register(dev, &nvmem));
	if (ret)
		return dev_err_probe(dev, ret, "failed to register nvmem\n");

	dev_info(dev, "firmware 0x%02x (id 0x%08x), stabilisation while streaming\n",
		 fw & 0xff, fw);

	return 0;
}

static const struct dev_pm_ops lc898123f40_pm_ops = {
	SET_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend, pm_runtime_force_resume)
	SET_RUNTIME_PM_OPS(lc898123f40_runtime_suspend,
			   lc898123f40_runtime_resume, NULL)
};

static const struct i2c_device_id lc898123f40_id[] = {
	{ "lc898123f40" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, lc898123f40_id);

static const struct of_device_id lc898123f40_of_match[] = {
	{ .compatible = "onnn,lc898123f40" },
	{ }
};
MODULE_DEVICE_TABLE(of, lc898123f40_of_match);

static struct i2c_driver lc898123f40_driver = {
	.driver = {
		.name = "lc898123f40",
		.of_match_table = lc898123f40_of_match,
		.pm = pm_ptr(&lc898123f40_pm_ops),
	},
	.probe = lc898123f40_probe,
	.id_table = lc898123f40_id,
};
module_i2c_driver(lc898123f40_driver);

MODULE_DESCRIPTION("ON Semiconductor LC898123F40 OIS controller");
MODULE_LICENSE("GPL");
