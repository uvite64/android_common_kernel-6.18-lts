// SPDX-License-Identifier: GPL-2.0-only
/*
 * FourSemi FS1599 I2C-controlled analog speaker amplifier driver
 *
 * Copyright (c) 2026 sysretq0 <sysretq0@proton.me>
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <sound/soc.h>

#define FS1599_REG_DEVID		0x01
#define FS1599_REG_REV			0x02
#define FS1599_REG_STATUS		0x0e
#define FS1599_REG_SYSCTRL		0x10
#define FS1599_REG_AMPCTRL		0x11
#define FS1599_REG_ACCESS		0x1f
#define FS1599_REG_BSTCTRL		0xc0

#define FS1599_DEVID_MASK		0x00ff
#define FS1599_DEVID_FS1599		0x0021

#define FS1599_SYSCTRL_PWDN		BIT(0)
#define FS1599_SYSCTRL_I2CR		BIT(1)

#define FS1599_AMPCTRL_ENABLE		0x00c0
#define FS1599_ACCESS_UNLOCK_OTP	0xca91
#define FS1599_ACCESS_UNLOCK_REG	0x0091
#define FS1599_ACCESS_LOCK		0x0000

#define FS1599_RESET_RETRIES		5
#define FS1599_DEFAULT_PULSES		2

struct fs1599_bf_reg {
	u8 reg;
	u16 mask;
	u16 val;
};

struct fs1599_priv {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock; /* serializes power and init sequences */
	struct gpio_desc *enable;
	u32 pulses;
	bool initialized;
};

/*
 * The amplifier output stage is gated by a one-wire enable pin: N short
 * low pulses from high select the operating mode, as the vendor machine
 * driver does (2 us low, 2 us high, then held high). I2C stays usable
 * while the pin is low, so the register setup is redone after enabling.
 */
static void fs1599_pin_enable(struct fs1599_priv *fs)
{
	unsigned long flags;
	u32 i;

	gpiod_set_value(fs->enable, 0);
	usleep_range(500, 600);

	local_irq_save(flags);
	for (i = 0; i < fs->pulses; i++) {
		gpiod_set_value(fs->enable, 0);
		udelay(2);
		gpiod_set_value(fs->enable, 1);
		udelay(2);
	}
	local_irq_restore(flags);

	msleep(40);
	fs->initialized = false;
}

/*
 * Default Class-K boost and analog front-end register sequence for FS1599
 * (standard 8-ohm speaker profile).
 */
static const struct fs1599_bf_reg fs1599_init_seq[] = {
	{ 0x3e, 0xffff, 0x8500 },
	{ 0x3f, 0xffff, 0x9100 },
	{ 0x58, 0xffff, 0x8250 },
	{ 0x59, 0xffff, 0x884f },
	{ 0x5a, 0xffff, 0x80cd },
	{ 0x5b, 0xffff, 0x2108 },
	{ 0x1f, 0xffff, FS1599_ACCESS_UNLOCK_OTP },
	{ 0xd7, 0xffff, 0x0420 },
	{ 0x1f, 0xffff, FS1599_ACCESS_LOCK },
	{ 0xbc, 0x7fff, 0x113e },
	/* Normal playback scene */
	{ 0x28, 0xc000, 0x0000 },
	{ 0x21, 0xffff, 0x0513 },
	{ 0x22, 0x0700, 0x0000 },
	{ 0x23, 0xffff, 0x0010 },
	{ 0x18, 0xffff, 0x000c },
	{ 0x3f, 0x8000, 0x0000 },
	{ 0xbc, 0x8000, 0x0000 },
	{ 0x1f, 0xffff, FS1599_ACCESS_UNLOCK_OTP },
	{ 0x58, 0xffff, 0x8250 },
	{ 0x59, 0xffff, 0x084f },
	{ 0x19, 0x001f, 0x000b },
	{ 0x5a, 0xffff, 0x80ba },
	{ 0x5b, 0xffff, 0x2108 },
	{ 0x1f, 0xffff, FS1599_ACCESS_LOCK },
};

static const struct regmap_config fs1599_regmap_config = {
	.reg_bits = 8,
	.val_bits = 16,
	.val_format_endian = REGMAP_ENDIAN_BIG,
	.max_register = 0xff,
	.cache_type = REGCACHE_NONE,
};

static int fs1599_hw_init(struct fs1599_priv *fs)
{
	unsigned int val = 0;
	int i, ret;

	for (i = 0; i < FS1599_RESET_RETRIES; i++) {
		/*
		 * I2C soft-reset resets the slave interface immediately and may
		 * legitimately NACK the final byte.
		 */
		regmap_write(fs->regmap, FS1599_REG_SYSCTRL,
			     FS1599_SYSCTRL_I2CR);
		regmap_read(fs->regmap, FS1599_REG_SYSCTRL, &val);
		usleep_range(15000, 16000);

		ret = regmap_write(fs->regmap, FS1599_REG_SYSCTRL,
				   FS1599_SYSCTRL_PWDN);
		if (ret)
			continue;

		ret = regmap_read(fs->regmap, FS1599_REG_STATUS, &val);
		if (!ret && (val == 0x0003 || val == 0x0300))
			break;
	}

	if (i == FS1599_RESET_RETRIES) {
		dev_err(fs->dev, "soft reset timed out (status=0x%04x)\n", val);
		return -ETIMEDOUT;
	}

	ret = regmap_write(fs->regmap, FS1599_REG_ACCESS,
			   FS1599_ACCESS_UNLOCK_REG);
	if (ret)
		return ret;

	for (i = 0; i < ARRAY_SIZE(fs1599_init_seq); i++) {
		const struct fs1599_bf_reg *e = &fs1599_init_seq[i];

		if (e->mask == 0xffff)
			ret = regmap_write(fs->regmap, e->reg, e->val);
		else
			ret = regmap_update_bits(fs->regmap, e->reg,
						 e->mask, e->val);
		if (ret)
			return ret;
	}

	ret = regmap_write(fs->regmap, FS1599_REG_ACCESS, FS1599_ACCESS_LOCK);
	if (!ret)
		fs->initialized = true;

	return ret;
}

static int fs1599_start_up(struct fs1599_priv *fs)
{
	int ret;

	if (fs->enable)
		fs1599_pin_enable(fs);

	if (!fs->initialized) {
		ret = fs1599_hw_init(fs);
		if (ret)
			return ret;
	}

	ret = regmap_write(fs->regmap, FS1599_REG_ACCESS,
			   FS1599_ACCESS_UNLOCK_OTP);
	if (ret)
		return ret;

	ret = regmap_write(fs->regmap, FS1599_REG_BSTCTRL, 0x0010);
	if (ret)
		goto out_lock;

	ret = regmap_write(fs->regmap, FS1599_REG_SYSCTRL, 0x0000);
	if (ret)
		goto out_lock;

	ret = regmap_write(fs->regmap, FS1599_REG_AMPCTRL,
			   FS1599_AMPCTRL_ENABLE);
	if (ret)
		goto out_lock;

	usleep_range(10000, 11000);

	ret = regmap_write(fs->regmap, FS1599_REG_BSTCTRL, 0x0000);

out_lock:
	regmap_write(fs->regmap, FS1599_REG_ACCESS, FS1599_ACCESS_LOCK);
	return ret;
}

static int fs1599_shut_down(struct fs1599_priv *fs)
{
	int ret;

	ret = regmap_write(fs->regmap, FS1599_REG_AMPCTRL, 0x0000);
	if (ret)
		return ret;

	usleep_range(20000, 21000);

	ret = regmap_write(fs->regmap, FS1599_REG_SYSCTRL,
			   FS1599_SYSCTRL_PWDN);

	if (fs->enable) {
		gpiod_set_value(fs->enable, 0);
		usleep_range(5000, 5500);
	}

	return ret;
}

static int fs1599_drv_event(struct snd_soc_dapm_widget *w,
			    struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *comp = snd_soc_dapm_to_component(w->dapm);
	struct fs1599_priv *fs = snd_soc_component_get_drvdata(comp);
	int ret = 0;

	scoped_guard(mutex, &fs->lock) {
		switch (event) {
		case SND_SOC_DAPM_POST_PMU:
			ret = fs1599_start_up(fs);
			break;
		case SND_SOC_DAPM_PRE_PMD:
			ret = fs1599_shut_down(fs);
			break;
		default:
			break;
		}
	}

	if (ret)
		dev_err(fs->dev, "power event %d failed: %d\n", event, ret);

	return ret;
}

static const struct snd_soc_dapm_widget fs1599_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("IN"),
	SND_SOC_DAPM_OUT_DRV_E("DRV", SND_SOC_NOPM, 0, 0, NULL, 0,
			       fs1599_drv_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("OUT"),
};

static const struct snd_soc_dapm_route fs1599_dapm_routes[] = {
	{ "DRV", NULL, "IN" },
	{ "OUT", NULL, "DRV" },
};

/*
 * Hardware protection note (Advan X1 / FS1599):
 *
 * Stock snd-soc-fs1599.ko performs per-unit Re25 (voice-coil DC resistance)
 * and F0 (bass resonance) calibration with the MediaTek SCP DSP via Audio
 * IPI (fsm_cal_spkr_zmimp / fsm_set_re25_data / fsm_stub_pre/post_f0) and a
 * closed-source FourSemi fs1599.fsm preset. Neither the SCP audio task nor
 * the measurement path exists upstream, so this driver can only apply the
 * static 8-ohm Class-K profile. To avoid overdriving a lower-Re or
 * resonance-shifted voice coil, MT6366 LINEOUT drive is capped at -200 mB
 * ("Lineout Volume" 8 instead of 10) in tools/ucm2/.../HiFi.conf. See
 * docs/audio-speaker-protection.md. Revisit when SCP audio is ported.
 */
static const struct snd_soc_component_driver fs1599_component_driver = {
	.dapm_widgets = fs1599_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(fs1599_dapm_widgets),
	.dapm_routes = fs1599_dapm_routes,
	.num_dapm_routes = ARRAY_SIZE(fs1599_dapm_routes),
};

static int fs1599_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct fs1599_priv *fs;
	unsigned int devid = 0, rev = 0;
	int ret;

	fs = devm_kzalloc(dev, sizeof(*fs), GFP_KERNEL);
	if (!fs)
		return -ENOMEM;

	fs->dev = dev;
	ret = devm_mutex_init(dev, &fs->lock);
	if (ret)
		return ret;
	i2c_set_clientdata(i2c, fs);

	fs->enable = devm_gpiod_get_optional(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(fs->enable))
		return dev_err_probe(dev, PTR_ERR(fs->enable),
				     "failed to get enable GPIO\n");

	fs->pulses = FS1599_DEFAULT_PULSES;
	device_property_read_u32(dev, "foursemi,mode-pulses", &fs->pulses);

	fs->regmap = devm_regmap_init_i2c(i2c, &fs1599_regmap_config);
	if (IS_ERR(fs->regmap))
		return dev_err_probe(dev, PTR_ERR(fs->regmap),
				     "failed to init regmap\n");

	ret = regmap_read(fs->regmap, FS1599_REG_DEVID, &devid);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read device ID\n");

	if ((devid & FS1599_DEVID_MASK) != FS1599_DEVID_FS1599)
		return dev_err_probe(dev, -ENODEV,
				     "unexpected device ID 0x%04x\n", devid);

	regmap_read(fs->regmap, FS1599_REG_REV, &rev);
	dev_info(dev, "FourSemi FS1599 detected (id=0x%04x rev=0x%04x)\n",
		 devid, rev);

	return devm_snd_soc_register_component(dev, &fs1599_component_driver,
					       NULL, 0);
}

static void fs1599_i2c_shutdown(struct i2c_client *i2c)
{
	struct fs1599_priv *fs = i2c_get_clientdata(i2c);

	guard(mutex)(&fs->lock);
	if (fs->initialized)
		fs1599_shut_down(fs);
}

static const struct of_device_id fs1599_of_match[] = {
	{ .compatible = "foursemi,fs1599" },
	{ }
};
MODULE_DEVICE_TABLE(of, fs1599_of_match);

static const struct i2c_device_id fs1599_i2c_id[] = {
	{ "fs1599" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, fs1599_i2c_id);

static struct i2c_driver fs1599_i2c_driver = {
	.driver = {
		.name = "fs1599",
		.of_match_table = fs1599_of_match,
	},
	.probe = fs1599_i2c_probe,
	.shutdown = fs1599_i2c_shutdown,
	.id_table = fs1599_i2c_id,
};
module_i2c_driver(fs1599_i2c_driver);

MODULE_AUTHOR("sysretq0 <sysretq0@proton.me>");
MODULE_DESCRIPTION("FourSemi FS1599 analog speaker amplifier driver");
MODULE_LICENSE("GPL");
