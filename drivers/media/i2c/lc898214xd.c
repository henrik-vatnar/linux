// SPDX-License-Identifier: GPL-2.0
/*
 * ON Semiconductor LC898214XD closed-loop VCM lens driver.
 *
 * Google Pixel 2 XL (taimen) rear camera AF actuator, addr 0xE4 (8-bit) on
 * CCI master 0. The part self-initialises from its internal EEPROM on
 * standby release (0xE0 = 0x01); the host then only writes a 16-bit target
 * to 0xA0/0xA1 and the internal servo drives the coil.
 *
 * The target word is not the DAC code: the code is 12 bits wide and sits in
 * bits [15:4]. The vendor stack encodes this as a MSM_ACTUATOR_WRITE_DAC
 * entry with data_shift = 4 over a data_size of 12 bits -- see
 * msm_actuator_bivcm_handle_i2c_ops() in the wahoo kernel
 * (drivers/media/platform/msm/camera_v2/sensor/actuator/msm_actuator.c),
 * fed from the reg_tbl in libactuator_lc898214xd.so (.data+0x9c:
 * reg_write_type = MSM_ACTUATOR_WRITE_DAC, hw_mask = 0, reg_addr = 0x00a0,
 * hw_shift = 0, data_shift = 4; .data+0x94: data_size = 12).
 *
 * Confirmed on the hardware: with a code of 3810 (0x0ee2) written straight
 * into 0xA0/0xA1, the register reads back 0x0ee0 -- the low nibble is not
 * part of the code. Writing the code unshifted therefore only ever drove
 * 4095/65535 of the servo's span, which is why a full sweep of
 * V4L2_CID_FOCUS_ABSOLUTE moved the lens so little that the focus metric
 * stayed flat (87/89/96/107 for codes 400/1600/2800/3800).
 *
 * NOT ported, deliberately: lc898214xd_fw_setting_{kt,largan}[] from the
 * vendor's fw_update.c. Those are not a runtime init table -- they are a
 * one-shot reprogramming of the module's internal EEPROM, issued on the
 * part's second i2c address 0xE6, gated on a version check
 * (0x2F == 0x78 && 0x42 == 0x02 && 0x54 == 0x1B && 0x4C == 0x8B/0x8C),
 * bracketed by an unlock (0x9C = 0xAF, 0x9D = 0x80) and a per-write
 * completion poll on 0xED. The KT-vs-Largan discriminator is not readable
 * from this part at all: it comes from the LC898123F40 OIS EEPROM on i2c
 * 0x7C (RamWrite32A(0xF01B, 0x1A03) then RamRead32A(0xF01B)), which mainline
 * does not drive. Burning a calibration EEPROM from a mainline driver, with
 * the module vendor guessed, is not something this driver will do.
 *
 * The vendor's actual per-use init table is only two entries -- write
 * 0xE0 = 0x01, then poll 0xE0 until it reads 0 -- from the init_settings
 * array in libactuator_lc898214xd.so at .data+0x15c (count 2, followed by
 * two struct reg_settings_t: {0xE0, BYTE_ADDR, 0x01, BYTE_DATA, MSM_ACT_WRITE,
 * 10} and {0xE0, BYTE_ADDR, 0x00, BYTE_DATA, MSM_ACT_POLL, 10}).
 */

#include <linux/bitops.h>
#include <linux/debugfs.h>
#include <linux/i2c.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/seq_file.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>
#include <media/v4l2-subdev.h>

#define LC898214XD_REG_STANDBY		0xe0	/* write 1: release, reads 0 when ready */
#define LC898214XD_REG_TARGET		0xa0	/* 16-bit, MSB in 0xa0, LSB in 0xa1 */
#define LC898214XD_REG_POS_MSB		0x3c
#define LC898214XD_REG_POS_LSB		0x3d

#define LC898214XD_STANDBY_POLL_US	1000
#define LC898214XD_STANDBY_TIMEOUT_US	10000

/* The 12-bit code occupies bits [15:4] of the 16-bit target/position word. */
#define LC898214XD_CODE_SHIFT		4

/*
 * The code is SIGNED 12-bit, and the mechanism only spans a few hundred counts
 * either side of zero -- not the full 0..4095 an unsigned reading suggests.
 *
 * Measured on a Pixel 2 XL 2026-08-21 by commanding a position and reading the
 * hall sensor back (0x3C/0x3D, exposed as debugfs "position"). Inside the range
 * the servo tracks exactly; outside it, it slams into the stop:
 *
 *   commanded   324   240   160    80     0   -80  -160  -257 | 1800  2600  3300
 *   hall        327   252   163    81    -9   -84  -171  -257 | 1458  3569  3610
 *
 * 2600 unsigned is -1496 signed, which is past the mechanical limit, so the
 * servo parks at the stop (hall -527). Treating the code as unsigned therefore
 * made most of the advertised range meaningless, and an autofocus scan across
 * 0..4095 spent the bulk of its sweep writing wrapped negative codes -- which
 * is why the focus metric stayed flat and AF always ended near the far stop.
 *
 * The vendor's own af_tuning region params say the same thing once read as
 * signed: infinity 0x144 = +324, macro 0x0eff = -257 (libactuator_lc898214xd.so
 * .data, and .data+0x1808 for initial_code).
 *
 * Those two af_tuning fields do NOT bound the mechanism, and taking them as
 * the range made close focus impossible. Measured 2026-09-16 by commanding
 * the target register directly (bringup/camera/vcm-poke.py) and reading the
 * hall sensor back:
 *
 *   commanded  268   324   500   700   900  1112  1400
 *   hall       267   333   503   702   899  1110  1335
 *
 * The servo tracks to within a few counts all the way to 1112 -- which is
 * exactly this module's OTP macro code -- and only lags approaching 1400 as
 * it reaches the mechanical stop. So the travel runs from roughly -257 to
 * about +1335, and af_tuning's "infinity 324 / macro -257" describes a narrow
 * slice on the FAR side of it.
 *
 * What that cost, measured with the same sweep and all of exposure, scene
 * stability and actuator readback held (bringup/camera/af-sweep.py): a
 * subject at 0.222 m focuses sharply at hall ~530, a 13x sharpness peak. The
 * old range topped out at +324, so no subject nearer than roughly 0.6 m could
 * be focused at all -- a sweep at 0.155 m stayed flat to within 5% with no
 * peak anywhere, and subjects at 0.47 m and 0.57 m both pinned against the
 * end stop.
 *
 * V4L2_CID_FOCUS_ABSOLUTE is unsigned and, by convention, increases towards
 * near focus. So expose 0..1369 mapping onto hall -257..+1112, which finally
 * puts this control the way round V4L2 specifies.
 *
 * The bounds below are the span this part was verified to track, not a
 * calibration: where infinity and macro actually fall within it is a property
 * of the individual module (its OTP says 268 and 1112 here), and belongs in
 * userspace tuning data rather than in this driver. libcamera's dioptre-to-
 * code map is where that lives, and it has to be updated whenever this range
 * changes.
 *
 * Known follow-up: a blind contrast scan now spends its first ~38% of travel
 * beyond infinity, where nothing changes. Seeding the scan from the module's
 * calibration (or from the laser rangefinder) is the fix for that; shrinking
 * this range to suit one module is not.
 */
#define LC898214XD_CODE_FAR		(-257)
#define LC898214XD_CODE_NEAR		1112
#define LC898214XD_POS_MIN		0
#define LC898214XD_POS_MAX		(LC898214XD_CODE_NEAR - LC898214XD_CODE_FAR)

/* Park at the far end: a frame focused past infinity beats one at macro. */
#define LC898214XD_POS_DEFAULT		LC898214XD_POS_MIN

struct lc898214xd {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct i2c_client *client;
	struct dentry *debugfs;
	bool awake;
};

static struct lc898214xd *to_lc898214xd(struct v4l2_subdev *sd)
{
	return container_of(sd, struct lc898214xd, sd);
}

/*
 * Releasing standby restarts the part's EEPROM-to-RAM load, so it must not be
 * repeated on every position write. The actuator has no supply of its own in
 * DT -- its coil rail (cam0_vaf) is switched by the image sensor's power
 * sequence -- so the driver cannot observe a power cycle directly.
 *
 * Bracket it with the events that are observable instead, subdev
 * open (libcamera opens the lens subdev once per camera session, which is
 * also when the sensor is powered up) and system resume. If a power cycle
 * happens inside a session the servo is left uninitialised until the next
 * open; giving the lens node its own vaf-supply and runtime PM is the real
 * fix, and needs a DT change.
 */
static int lc898214xd_wake(struct lc898214xd *lens)
{
	int val, ret;

	if (lens->awake)
		return 0;

	ret = i2c_smbus_write_byte_data(lens->client, LC898214XD_REG_STANDBY, 1);
	if (ret < 0)
		return ret;

	ret = read_poll_timeout(i2c_smbus_read_byte_data, val, val <= 0,
				LC898214XD_STANDBY_POLL_US,
				LC898214XD_STANDBY_TIMEOUT_US, false,
				lens->client, LC898214XD_REG_STANDBY);
	if (ret)
		return ret;
	if (val < 0)
		return val;

	lens->awake = true;

	return 0;
}

static int lc898214xd_set_pos(struct lc898214xd *lens, u16 pos)
{
	s16 code;
	int ret;

	ret = lc898214xd_wake(lens);
	if (ret)
		return ret;

	/* 0 = far, POS_MAX = near; the hardware code runs the same way. */
	code = LC898214XD_CODE_FAR + pos;

	return i2c_smbus_write_word_swapped(lens->client, LC898214XD_REG_TARGET,
					    (u16)(code << LC898214XD_CODE_SHIFT));
}

static int lc898214xd_s_ctrl(struct v4l2_ctrl *ctrl)
{
	struct lc898214xd *lens =
		container_of(ctrl->handler, struct lc898214xd, ctrls);

	if (ctrl->id == V4L2_CID_FOCUS_ABSOLUTE)
		return lc898214xd_set_pos(lens, ctrl->val);

	return -EINVAL;
}

static const struct v4l2_ctrl_ops lc898214xd_ctrl_ops = {
	.s_ctrl = lc898214xd_s_ctrl,
};

static int lc898214xd_open(struct v4l2_subdev *sd, struct v4l2_subdev_fh *fh)
{
	to_lc898214xd(sd)->awake = false;

	return 0;
}

static const struct v4l2_subdev_internal_ops lc898214xd_internal_ops = {
	.open = lc898214xd_open,
};

static const struct v4l2_subdev_ops lc898214xd_subdev_ops = { };

/*
 * The hall sensor's current reading, in the same units as
 * V4L2_CID_FOCUS_ABSOLUTE. This is the only way to tell "the coil moved"
 * from "the target register accepted the write", which register readback
 * alone does not answer. debugfs rather than a control because V4L2 has no
 * standard control for a measured lens position and a driver-private ID
 * would be new uapi for what is a bring-up measurement.
 */
static int lc898214xd_position_show(struct seq_file *s, void *data)
{
	struct v4l2_subdev *sd = dev_get_drvdata(s->private);
	struct lc898214xd *lens = to_lc898214xd(sd);
	int msb, lsb;

	msb = i2c_smbus_read_byte_data(lens->client, LC898214XD_REG_POS_MSB);
	if (msb < 0)
		return msb;

	lsb = i2c_smbus_read_byte_data(lens->client, LC898214XD_REG_POS_LSB);
	if (lsb < 0)
		return lsb;

	/*
	 * The code is signed 12 bits, so sign extend it. Printed unsigned, the
	 * whole negative half of the travel read back as 4019/3933/3828 rather
	 * than -77/-163/-268, which makes the one instrument that proves the
	 * coil moved unreadable exactly where the lens is near its macro stop.
	 */
	seq_printf(s, "%d\n",
		   sign_extend32(((msb << 8) | lsb) >> LC898214XD_CODE_SHIFT, 11));

	return 0;
}

static int lc898214xd_probe(struct i2c_client *client)
{
	struct lc898214xd *lens;
	int ret;

	lens = devm_kzalloc(&client->dev, sizeof(*lens), GFP_KERNEL);
	if (!lens)
		return -ENOMEM;

	lens->client = client;

	v4l2_i2c_subdev_init(&lens->sd, client, &lc898214xd_subdev_ops);
	lens->sd.internal_ops = &lc898214xd_internal_ops;
	lens->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	lens->sd.entity.function = MEDIA_ENT_F_LENS;

	v4l2_ctrl_handler_init(&lens->ctrls, 1);
	v4l2_ctrl_new_std(&lens->ctrls, &lc898214xd_ctrl_ops,
			  V4L2_CID_FOCUS_ABSOLUTE,
			  LC898214XD_POS_MIN, LC898214XD_POS_MAX, 1,
			  LC898214XD_POS_DEFAULT);
	if (lens->ctrls.error) {
		ret = lens->ctrls.error;
		goto err_free_ctrls;
	}
	lens->sd.ctrl_handler = &lens->ctrls;

	ret = media_entity_pads_init(&lens->sd.entity, 0, NULL);
	if (ret < 0)
		goto err_free_ctrls;

	ret = v4l2_async_register_subdev(&lens->sd);
	if (ret < 0)
		goto err_clean_entity;

	lens->debugfs = debugfs_create_dir(dev_name(&client->dev), NULL);
	debugfs_create_devm_seqfile(&client->dev, "position", lens->debugfs,
				    lc898214xd_position_show);

	return 0;

err_clean_entity:
	media_entity_cleanup(&lens->sd.entity);
err_free_ctrls:
	v4l2_ctrl_handler_free(&lens->ctrls);

	return ret;
}

static void lc898214xd_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct lc898214xd *lens = to_lc898214xd(sd);

	debugfs_remove_recursive(lens->debugfs);
	v4l2_async_unregister_subdev(&lens->sd);
	media_entity_cleanup(&lens->sd.entity);
	v4l2_ctrl_handler_free(&lens->ctrls);
}

static int lc898214xd_resume(struct device *dev)
{
	struct v4l2_subdev *sd = dev_get_drvdata(dev);

	to_lc898214xd(sd)->awake = false;

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(lc898214xd_pm_ops, NULL, lc898214xd_resume);

static const struct of_device_id lc898214xd_of_table[] = {
	{ .compatible = "onnn,lc898214xd" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, lc898214xd_of_table);

static struct i2c_driver lc898214xd_i2c_driver = {
	.driver = {
		.name = "lc898214xd",
		.of_match_table = lc898214xd_of_table,
		.pm = pm_sleep_ptr(&lc898214xd_pm_ops),
	},
	.probe = lc898214xd_probe,
	.remove = lc898214xd_remove,
};
module_i2c_driver(lc898214xd_i2c_driver);

MODULE_AUTHOR("Giuseppe Maggio <jertlok@proton.me>");
MODULE_DESCRIPTION("LC898214XD closed-loop VCM lens driver");
MODULE_LICENSE("GPL");
