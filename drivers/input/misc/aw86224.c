// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2025-2026
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/leds.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/workqueue.h>

#define AW86224_REG_ID			0x00
#define AW86224_REG_SRST		0x00
#define AW86224_ID_VAL			0x00
#define AW86224_SOFTRST			0xaa

#define AW86224_REG_SYSINT		0x02
#define AW86224_SYSINT_UVLI		BIT(5)
#define AW86224_SYSINT_FF_AEI		BIT(4)
#define AW86224_SYSINT_FF_AFI		BIT(3)
#define AW86224_SYSINT_OCDI		BIT(2)
#define AW86224_SYSINT_OTI		BIT(1)
#define AW86224_SYSINT_DONEI		BIT(0)

#define AW86224_REG_SYSINTM		0x03
#define AW86224_SYSINTM_MASK		GENMASK(5, 0)
#define AW86224_SYSINTM_FF_AEM		BIT(4)
#define AW86224_SYSINTM_FF_AFM		BIT(3)
#define AW86224_SYSINTM_DONEM		BIT(0)

#define AW86224_REG_PLAYCFG2		0x07
#define AW86224_GAIN_MIN		0x18
#define AW86224_GAIN_MAX		0x80

#define AW86224_REG_PLAYCFG3		0x08
#define AW86224_PLAYCFG3_AUTO_BRK_MASK	BIT(2)
#define AW86224_PLAYCFG3_PLAY_MODE_MASK	GENMASK(1, 0)
#define AW86224_PLAY_MODE_RAM		0
#define AW86224_PLAY_MODE_RTP		1
#define AW86224_PLAY_MODE_CONT		2

#define AW86224_REG_PLAYCFG4		0x09
#define AW86224_PLAYCFG4_STOP		BIT(1)
#define AW86224_PLAYCFG4_GO		BIT(0)

#define AW86224_REG_WAVCFG1		0x0a
#define AW86224_REG_WAVCFG2		0x0b
#define AW86224_REG_WAVCFG9		0x12
#define AW86224_WAVCFG9_SEQ1LOOP_MASK	GENMASK(7, 4)
#define AW86224_WAVCFG9_SEQ1LOOP_INF	0x0f

#define AW86224_REG_CONTCFG5		0x1c
#define AW86224_CONTCFG5_BRK_GAIN_MASK	GENMASK(3, 0)
#define AW86224_CONTCFG5_BRK_GAIN_DEF	0x08

#define AW86224_REG_CONTCFG10		0x21
#define AW86224_CONTCFG10_BRK_TIME_DEF	0x09

#define AW86224_REG_CONTCFG13		0x24
#define AW86224_CONTCFG13_BEMF_MASK	GENMASK(7, 4)
#define AW86224_CONTCFG13_TSET_MASK	GENMASK(3, 0)

#define AW86224_REG_BASEADDRH		0x2d
#define AW86224_BASEADDRH_MISC_BITS	(BIT(5) | BIT(4))
#define AW86224_BASEADDRH_ADDR_MASK	GENMASK(3, 0)
#define AW86224_REG_BASEADDRL		0x2e

#define AW86224_REG_ANACFG4		0x3a
#define AW86224_ANACFG4_MASK		GENMASK(4, 3)

#define AW86224_REG_GLBRD5		0x3f
#define AW86224_GLBRD5_STATE_MASK	GENMASK(3, 0)
#define AW86224_GLBRD5_STATE_STANDBY	0

#define AW86224_REG_RAMADDRH		0x40
#define AW86224_REG_RAMADDRL		0x41
#define AW86224_REG_RAMDATA		0x42

#define AW86224_REG_SYSCTRL1		0x43
#define AW86224_SYSCTRL1_VBAT_MODE_MASK	BIT(7)
#define AW86224_SYSCTRL1_EN_RAMINIT	BIT(3)

#define AW86224_REG_SYSCTRL2		0x44
#define AW86224_SYSCTRL2_STANDBY_MASK	BIT(6)
#define AW86224_SYSCTRL2_WAVDAT_MASK	GENMASK(1, 0)
#define AW86224_SYSCTRL2_WAVDAT_12K	0x02

#define AW86224_REG_SINE_ARRAY0		0x45

#define AW86224_REG_SYSCTRL7		0x49
#define AW86224_SYSCTRL7_GAIN_BYPASS	BIT(6)
#define AW86224_SYSCTRL7_INT_MODE_MASK	BIT(5)
#define AW86224_SYSCTRL7_INT_EDGE_MASK	BIT(4)
#define AW86224_SYSCTRL7_D2S_GAIN_MASK	GENMASK(2, 0)
#define AW86224_SYSCTRL7_D2S_GAIN_DEF	0x07

#define AW86224_REG_PWMCFG2		0x4c
#define AW86224_REG_PWMCFG4		0x4e
#define AW86224_PWMCFG_PRCT_EN		BIT(7)

#define AW86224_REG_DETCFG1		0x51
#define AW86224_DETCFG1_PRCT_DISABLE	BIT(3)

#define AW86224_REG_DETCFG2		0x52
#define AW86224_DETCFG2_OFFSET_CALI	BIT(0)

#define AW86224_REG_ANACFG8		0x58
#define AW86224_ANACFG8_TRTF_CTRL	BIT(6)

#define AW86224_REG_EFRD9		0x64
#define AW86224_EFRD9_CHIP_MASK		(BIT(6) | BIT(0))
#define AW86224_EFRD9_AW86214		0
#define AW86224_EFRD9_AW86224		BIT(0)

#define AW86224_REG_ANACFG14		0x77
#define AW86224_ANACFG14_MASK		GENMASK(7, 6)

#define AW86224_RAM_BASE_ADDR		0x0800
#define AW86224_BASEADDRH_VAL		(AW86224_RAM_BASE_ADDR >> 8)
#define AW86224_BASEADDRL_VAL		(AW86224_RAM_BASE_ADDR & 0xff)

#define AW86224_DEFAULT_DURATION_MS	50
#define AW86224_MAX_DURATION_MS		15000

struct aw86224_sram_header {
	u8 version;
	__be16 start_address;
	__be16 end_address;
} __packed;

struct aw86224_data {
	struct device *dev;
	struct i2c_client *client;
	struct regmap *regmap;
	struct gpio_desc *reset_gpio;
	struct input_dev *input_dev;
#if IS_ENABLED(CONFIG_LEDS_CLASS)
	struct led_classdev led_cdev;
#endif
	struct hrtimer stop_timer;
	struct work_struct play_work;
	struct mutex lock;
	spinlock_t level_lock;
	unsigned int duration_ms;
	u16 target_level;
	u8 current_gain;
	bool running;
};

static const struct regmap_config aw86224_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.cache_type = REGCACHE_NONE,
	.max_register = 0x80,
};

/* One 235 Hz sine cycle at 12 kHz SRAM sample rate, signed 8-bit */
static const u8 aw86224_waveform[] = {
	0x00, 0x0f, 0x1e, 0x2d, 0x3c, 0x49, 0x55, 0x60, 0x69, 0x71, 0x77, 0x7c,
	0x7e, 0x7e, 0x7d, 0x7a, 0x75, 0x6e, 0x65, 0x5b, 0x4f, 0x43, 0x35, 0x26,
	0x17, 0x08, 0xf9, 0xea, 0xdb, 0xcc, 0xbe, 0xb1, 0xa6, 0x9c, 0x93, 0x8c,
	0x87, 0x83, 0x82, 0x82, 0x84, 0x88, 0x8e, 0x96, 0x9f, 0xaa, 0xb6, 0xc4,
	0xd2, 0xe1, 0xf0,
};

static const struct aw86224_sram_header aw86224_sram_hdr = {
	.version = 0x01,
	.start_address = cpu_to_be16(AW86224_RAM_BASE_ADDR +
				     sizeof(struct aw86224_sram_header)),
	.end_address = cpu_to_be16(AW86224_RAM_BASE_ADDR +
				   sizeof(struct aw86224_sram_header) +
				   ARRAY_SIZE(aw86224_waveform) - 1),
};

static int aw86224_wait_standby(struct aw86224_data *haptics)
{
	unsigned int val;

	return regmap_read_poll_timeout(haptics->regmap, AW86224_REG_GLBRD5,
					val,
					FIELD_GET(AW86224_GLBRD5_STATE_MASK, val) ==
						AW86224_GLBRD5_STATE_STANDBY,
					2000, 100000);
}

static int aw86224_force_standby(struct aw86224_data *haptics)
{
	int err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL2,
				 AW86224_SYSCTRL2_STANDBY_MASK,
				 AW86224_SYSCTRL2_STANDBY_MASK);
	if (err)
		return err;

	return regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL2,
				  AW86224_SYSCTRL2_STANDBY_MASK, 0);
}

static int aw86224_stop(struct aw86224_data *haptics)
{
	int err;

	err = regmap_write(haptics->regmap, AW86224_REG_PLAYCFG4,
			   AW86224_PLAYCFG4_STOP);
	if (err)
		return err;

	err = aw86224_wait_standby(haptics);
	if (err) {
		dev_warn(haptics->dev, "Standby timeout, forcing standby\n");
		return aw86224_force_standby(haptics);
	}

	return 0;
}

static u8 aw86224_level_to_gain(u16 level)
{
	u32 gain;

	gain = DIV_ROUND_CLOSEST((u32)level * AW86224_GAIN_MAX, U16_MAX);
	return clamp_t(u32, gain, AW86224_GAIN_MIN, AW86224_GAIN_MAX);
}

static int aw86224_play_ram_loop(struct aw86224_data *haptics, u8 gain)
{
	int err;

	err = aw86224_stop(haptics);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_PLAYCFG3,
				 AW86224_PLAYCFG3_PLAY_MODE_MASK,
				 FIELD_PREP(AW86224_PLAYCFG3_PLAY_MODE_MASK,
					    AW86224_PLAY_MODE_RAM));
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW86224_REG_WAVCFG1, 1);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW86224_REG_WAVCFG2, 0);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_WAVCFG9,
				 AW86224_WAVCFG9_SEQ1LOOP_MASK,
				 FIELD_PREP(AW86224_WAVCFG9_SEQ1LOOP_MASK,
					    AW86224_WAVCFG9_SEQ1LOOP_INF));
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW86224_REG_PLAYCFG2, gain);
	if (err)
		return err;

	return regmap_write(haptics->regmap, AW86224_REG_PLAYCFG4,
			    AW86224_PLAYCFG4_GO);
}

static void aw86224_play_work(struct work_struct *work)
{
	struct aw86224_data *haptics =
		container_of(work, struct aw86224_data, play_work);
	unsigned long flags;
	u16 level;
	u8 gain;
	int err = 0;

	spin_lock_irqsave(&haptics->level_lock, flags);
	level = haptics->target_level;
	spin_unlock_irqrestore(&haptics->level_lock, flags);

	mutex_lock(&haptics->lock);
	if (!level) {
		if (haptics->running) {
			err = aw86224_stop(haptics);
			if (!err) {
				haptics->running = false;
				haptics->current_gain = 0;
			}
		}
		goto out_unlock;
	}

	gain = aw86224_level_to_gain(level);
	if (!haptics->running) {
		err = aw86224_play_ram_loop(haptics, gain);
		if (!err) {
			haptics->running = true;
			haptics->current_gain = gain;
		}
	} else if (gain != haptics->current_gain) {
		err = regmap_write(haptics->regmap, AW86224_REG_PLAYCFG2, gain);
		if (!err)
			haptics->current_gain = gain;
	}

out_unlock:
	mutex_unlock(&haptics->lock);
	if (err)
		dev_err(haptics->dev, "Playback update failed: %d\n", err);
}

static void aw86224_schedule_level(struct aw86224_data *haptics, u16 level)
{
	unsigned long flags;

	spin_lock_irqsave(&haptics->level_lock, flags);
	haptics->target_level = level;
	spin_unlock_irqrestore(&haptics->level_lock, flags);

	schedule_work(&haptics->play_work);
}

static enum hrtimer_restart aw86224_stop_timer_fn(struct hrtimer *timer)
{
	struct aw86224_data *haptics =
		container_of(timer, struct aw86224_data, stop_timer);

	aw86224_schedule_level(haptics, 0);
	return HRTIMER_NORESTART;
}

static int aw86224_haptics_play(struct input_dev *dev, void *data,
				struct ff_effect *effect)
{
	struct aw86224_data *haptics = input_get_drvdata(dev);
	u16 level;

	level = effect->u.rumble.strong_magnitude;
	if (!level)
		level = effect->u.rumble.weak_magnitude;

	hrtimer_try_to_cancel(&haptics->stop_timer);
	aw86224_schedule_level(haptics, level);
	return 0;
}

static int aw86224_halt_playback(struct aw86224_data *haptics)
{
	unsigned long flags;
	int err;

	hrtimer_cancel(&haptics->stop_timer);

	spin_lock_irqsave(&haptics->level_lock, flags);
	haptics->target_level = 0;
	spin_unlock_irqrestore(&haptics->level_lock, flags);

	cancel_work_sync(&haptics->play_work);

	mutex_lock(&haptics->lock);
	err = aw86224_stop(haptics);
	haptics->running = false;
	haptics->current_gain = 0;
	mutex_unlock(&haptics->lock);

	return err;
}

#if IS_ENABLED(CONFIG_LEDS_CLASS)
static void aw86224_led_brightness_set(struct led_classdev *cdev,
				       enum led_brightness brightness)
{
	struct aw86224_data *haptics =
		container_of(cdev, struct aw86224_data, led_cdev);

	hrtimer_try_to_cancel(&haptics->stop_timer);
	aw86224_schedule_level(haptics, brightness == LED_OFF ? 0 : U16_MAX);
}

static ssize_t duration_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct aw86224_data *haptics =
		container_of(cdev, struct aw86224_data, led_cdev);
	unsigned long flags;
	unsigned int duration;

	spin_lock_irqsave(&haptics->level_lock, flags);
	duration = haptics->duration_ms;
	spin_unlock_irqrestore(&haptics->level_lock, flags);

	return sysfs_emit(buf, "%u\n", duration);
}

static ssize_t duration_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct aw86224_data *haptics =
		container_of(cdev, struct aw86224_data, led_cdev);
	unsigned long flags;
	u32 val;
	int err;

	err = kstrtou32(buf, 10, &val);
	if (err)
		return err;

	val = min_t(u32, val, AW86224_MAX_DURATION_MS);

	spin_lock_irqsave(&haptics->level_lock, flags);
	haptics->duration_ms = val;
	spin_unlock_irqrestore(&haptics->level_lock, flags);

	return count;
}

static ssize_t activate_show(struct device *dev, struct device_attribute *attr,
			     char *buf)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct aw86224_data *haptics =
		container_of(cdev, struct aw86224_data, led_cdev);

	return sysfs_emit(buf, "%u\n", READ_ONCE(haptics->running) ? 1 : 0);
}

static ssize_t activate_store(struct device *dev, struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct led_classdev *cdev = dev_get_drvdata(dev);
	struct aw86224_data *haptics =
		container_of(cdev, struct aw86224_data, led_cdev);
	unsigned long flags;
	unsigned int duration;
	u32 val;
	int err;

	err = kstrtou32(buf, 10, &val);
	if (err)
		return err;

	hrtimer_cancel(&haptics->stop_timer);
	if (!val) {
		aw86224_schedule_level(haptics, 0);
		return count;
	}

	spin_lock_irqsave(&haptics->level_lock, flags);
	duration = haptics->duration_ms;
	spin_unlock_irqrestore(&haptics->level_lock, flags);

	if (!duration)
		return count;

	aw86224_schedule_level(haptics, U16_MAX);
	hrtimer_start(&haptics->stop_timer, ms_to_ktime(duration),
		      HRTIMER_MODE_REL);

	return count;
}

static DEVICE_ATTR_RW(duration);
static DEVICE_ATTR_RW(activate);

static struct attribute *aw86224_led_attrs[] = {
	&dev_attr_duration.attr,
	&dev_attr_activate.attr,
	NULL,
};
ATTRIBUTE_GROUPS(aw86224_led);
#endif

static void aw86224_close(struct input_dev *input)
{
	struct aw86224_data *haptics = input_get_drvdata(input);
	int err;

	err = aw86224_halt_playback(haptics);
	if (err)
		dev_err(haptics->dev, "Failed to stop on close: %d\n", err);
}

static void aw86224_hw_reset(struct aw86224_data *haptics)
{
	if (!haptics->reset_gpio)
		return;

	gpiod_set_value_cansleep(haptics->reset_gpio, 1);
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(haptics->reset_gpio, 0);
	usleep_range(8000, 8500);
}

static int aw86224_detect(struct aw86224_data *haptics)
{
	unsigned int val;
	int err;

	err = regmap_read(haptics->regmap, AW86224_REG_ID, &val);
	if (err)
		return dev_err_probe(haptics->dev, err,
				     "Failed to read chip ID\n");

	if (val != AW86224_ID_VAL)
		return dev_err_probe(haptics->dev, -ENODEV,
				     "Unexpected chip ID: 0x%02x\n", val);

	err = regmap_read(haptics->regmap, AW86224_REG_EFRD9, &val);
	if (err)
		return dev_err_probe(haptics->dev, err,
				     "Failed to read chip variant\n");

	if ((val & AW86224_EFRD9_CHIP_MASK) != AW86224_EFRD9_AW86224 &&
	    (val & AW86224_EFRD9_CHIP_MASK) != AW86224_EFRD9_AW86214)
		return dev_err_probe(haptics->dev, -ENODEV,
				     "Unsupported AW8622x variant: 0x%02x\n",
				     val);

	return 0;
}

static int aw86224_irq_setup(struct aw86224_data *haptics)
{
	unsigned int val;
	int err;

	/* Clear latched interrupts before configuring edge mode */
	err = regmap_read(haptics->regmap, AW86224_REG_SYSINT, &val);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL7,
				 AW86224_SYSCTRL7_INT_MODE_MASK |
					 AW86224_SYSCTRL7_INT_EDGE_MASK,
				 AW86224_SYSCTRL7_INT_EDGE_MASK);
	if (err)
		return err;

	return regmap_update_bits(haptics->regmap, AW86224_REG_SYSINTM,
				  AW86224_SYSINTM_MASK,
				  AW86224_SYSINTM_FF_AEM |
					  AW86224_SYSINTM_FF_AFM |
					  AW86224_SYSINTM_DONEM);
}

static int aw86224_haptic_init(struct aw86224_data *haptics)
{
	static const u8 sine_array[4] = { 0x05, 0xb2, 0xff, 0xef };
	unsigned int val;
	int err;

	err = aw86224_stop(haptics);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_ANACFG8,
				 AW86224_ANACFG8_TRTF_CTRL,
				 AW86224_ANACFG8_TRTF_CTRL);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL7,
				 AW86224_SYSCTRL7_GAIN_BYPASS,
				 AW86224_SYSCTRL7_GAIN_BYPASS);
	if (err)
		return err;

	err = regmap_bulk_write(haptics->regmap, AW86224_REG_SINE_ARRAY0,
				sine_array, ARRAY_SIZE(sine_array));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL7,
				 AW86224_SYSCTRL7_D2S_GAIN_MASK,
				 FIELD_PREP(AW86224_SYSCTRL7_D2S_GAIN_MASK,
					    AW86224_SYSCTRL7_D2S_GAIN_DEF));
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW86224_REG_CONTCFG13,
			   FIELD_PREP(AW86224_CONTCFG13_BEMF_MASK, 0x02) |
				   FIELD_PREP(AW86224_CONTCFG13_TSET_MASK, 0x06));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_BASEADDRH,
				 AW86224_BASEADDRH_MISC_BITS,
				 AW86224_BASEADDRH_MISC_BITS);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_PLAYCFG3,
				 AW86224_PLAYCFG3_AUTO_BRK_MASK,
				 AW86224_PLAYCFG3_AUTO_BRK_MASK);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_ANACFG4,
				 AW86224_ANACFG4_MASK,
				 FIELD_PREP(AW86224_ANACFG4_MASK, 0x02));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_ANACFG14,
				 AW86224_ANACFG14_MASK,
				 FIELD_PREP(AW86224_ANACFG14_MASK, 0x03));
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW86224_REG_CONTCFG10,
			   AW86224_CONTCFG10_BRK_TIME_DEF);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_CONTCFG5,
				 AW86224_CONTCFG5_BRK_GAIN_MASK,
				 FIELD_PREP(AW86224_CONTCFG5_BRK_GAIN_MASK,
					    AW86224_CONTCFG5_BRK_GAIN_DEF));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL2,
				 AW86224_SYSCTRL2_WAVDAT_MASK,
				 FIELD_PREP(AW86224_SYSCTRL2_WAVDAT_MASK,
					    AW86224_SYSCTRL2_WAVDAT_12K));
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_DETCFG1,
				 AW86224_DETCFG1_PRCT_DISABLE, 0);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_PWMCFG2,
				 AW86224_PWMCFG_PRCT_EN, AW86224_PWMCFG_PRCT_EN);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_PWMCFG4,
				 AW86224_PWMCFG_PRCT_EN, AW86224_PWMCFG_PRCT_EN);
	if (err)
		return err;

	/* Zero-offset calibration requires EN_RAMINIT */
	err = regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL1,
				 AW86224_SYSCTRL1_EN_RAMINIT,
				 AW86224_SYSCTRL1_EN_RAMINIT);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_DETCFG2,
				 AW86224_DETCFG2_OFFSET_CALI,
				 AW86224_DETCFG2_OFFSET_CALI);
	if (err)
		return err;

	err = regmap_read_poll_timeout(haptics->regmap, AW86224_REG_DETCFG2,
				       val, !(val & AW86224_DETCFG2_OFFSET_CALI),
				       1000, 100000);
	if (err)
		dev_warn(haptics->dev, "Offset calibration timeout: %d\n", err);

	err = regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL1,
				 AW86224_SYSCTRL1_EN_RAMINIT, 0);
	if (err)
		return err;

	return regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL1,
				  AW86224_SYSCTRL1_VBAT_MODE_MASK,
				  AW86224_SYSCTRL1_VBAT_MODE_MASK);
}

static int aw86224_ram_init(struct aw86224_data *haptics)
{
	int err;

	err = aw86224_wait_standby(haptics);
	if (err)
		return err;

	err = regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL1,
				 AW86224_SYSCTRL1_EN_RAMINIT,
				 AW86224_SYSCTRL1_EN_RAMINIT);
	if (err)
		return err;

	/* Preserve upper control bits in BASEADDRH */
	err = regmap_update_bits(haptics->regmap, AW86224_REG_BASEADDRH,
				 AW86224_BASEADDRH_ADDR_MASK,
				 AW86224_BASEADDRH_VAL);
	if (err)
		goto out_disable;

	err = regmap_write(haptics->regmap, AW86224_REG_BASEADDRL,
			   AW86224_BASEADDRL_VAL);
	if (err)
		goto out_disable;

	err = regmap_write(haptics->regmap, AW86224_REG_RAMADDRH,
			   AW86224_BASEADDRH_VAL);
	if (err)
		goto out_disable;

	err = regmap_write(haptics->regmap, AW86224_REG_RAMADDRL,
			   AW86224_BASEADDRL_VAL);
	if (err)
		goto out_disable;

	err = regmap_noinc_write(haptics->regmap, AW86224_REG_RAMDATA,
				 &aw86224_sram_hdr, sizeof(aw86224_sram_hdr));
	if (err)
		goto out_disable;

	err = regmap_noinc_write(haptics->regmap, AW86224_REG_RAMDATA,
				 aw86224_waveform, ARRAY_SIZE(aw86224_waveform));

out_disable:
	regmap_update_bits(haptics->regmap, AW86224_REG_SYSCTRL1,
			   AW86224_SYSCTRL1_EN_RAMINIT, 0);
	return err;
}

static irqreturn_t aw86224_irq(int irq, void *data)
{
	struct aw86224_data *haptics = data;
	unsigned int val;
	int err;

	err = regmap_read(haptics->regmap, AW86224_REG_SYSINT, &val);
	if (err) {
		dev_err(haptics->dev, "Failed to read SYSINT: %d\n", err);
		return IRQ_NONE;
	}

	if (val & AW86224_SYSINT_UVLI)
		dev_err(haptics->dev, "Under-voltage lockout interrupt\n");
	if (val & AW86224_SYSINT_OCDI)
		dev_err(haptics->dev, "Over-current interrupt\n");
	if (val & AW86224_SYSINT_OTI)
		dev_err(haptics->dev, "Over-temperature interrupt\n");
	if (val & AW86224_SYSINT_DONEI)
		dev_dbg(haptics->dev, "Playback done interrupt\n");

	return IRQ_HANDLED;
}

static void aw86224_cancel_and_stop(void *data)
{
	aw86224_halt_playback(data);
}

static int aw86224_probe(struct i2c_client *client)
{
	struct aw86224_data *haptics;
	int err;

	haptics = devm_kzalloc(&client->dev, sizeof(*haptics), GFP_KERNEL);
	if (!haptics)
		return -ENOMEM;

	haptics->dev = &client->dev;
	haptics->client = client;
	mutex_init(&haptics->lock);
	spin_lock_init(&haptics->level_lock);
	haptics->duration_ms = AW86224_DEFAULT_DURATION_MS;
	hrtimer_setup(&haptics->stop_timer, aw86224_stop_timer_fn,
		      CLOCK_MONOTONIC, HRTIMER_MODE_REL);
	INIT_WORK(&haptics->play_work, aw86224_play_work);
	i2c_set_clientdata(client, haptics);

	haptics->regmap = devm_regmap_init_i2c(client, &aw86224_regmap_config);
	if (IS_ERR(haptics->regmap))
		return dev_err_probe(haptics->dev, PTR_ERR(haptics->regmap),
				     "Failed to initialize regmap\n");

	haptics->reset_gpio = devm_gpiod_get_optional(haptics->dev, "reset",
						      GPIOD_OUT_HIGH);
	if (IS_ERR(haptics->reset_gpio))
		return dev_err_probe(haptics->dev, PTR_ERR(haptics->reset_gpio),
				     "Failed to get reset GPIO\n");

	aw86224_hw_reset(haptics);

	err = aw86224_detect(haptics);
	if (err)
		return err;

	err = regmap_write(haptics->regmap, AW86224_REG_SRST, AW86224_SOFTRST);
	if (err)
		return dev_err_probe(haptics->dev, err,
				     "Failed software reset\n");

	usleep_range(2000, 2500);

	err = aw86224_irq_setup(haptics);
	if (err)
		return dev_err_probe(haptics->dev, err,
				     "Failed to configure interrupts\n");

	if (client->irq > 0) {
		err = devm_request_threaded_irq(haptics->dev, client->irq, NULL,
						aw86224_irq, IRQF_ONESHOT,
						"aw86224", haptics);
		if (err)
			return dev_err_probe(haptics->dev, err,
					     "Failed to request IRQ\n");
	}

	err = aw86224_haptic_init(haptics);
	if (err)
		return dev_err_probe(haptics->dev, err,
				     "Haptic init failed\n");

	err = aw86224_ram_init(haptics);
	if (err)
		return dev_err_probe(haptics->dev, err,
				     "SRAM waveform init failed\n");

	err = devm_add_action_or_reset(haptics->dev, aw86224_cancel_and_stop,
				       haptics);
	if (err)
		return err;

	haptics->input_dev = devm_input_allocate_device(haptics->dev);
	if (!haptics->input_dev)
		return -ENOMEM;

	haptics->input_dev->name = "aw86224-haptics";
	haptics->input_dev->close = aw86224_close;
	input_set_drvdata(haptics->input_dev, haptics);
	input_set_capability(haptics->input_dev, EV_FF, FF_RUMBLE);

	err = input_ff_create_memless(haptics->input_dev, NULL,
				      aw86224_haptics_play);
	if (err)
		return dev_err_probe(haptics->dev, err,
				     "Failed to create FF device\n");

	err = input_register_device(haptics->input_dev);
	if (err)
		return dev_err_probe(haptics->dev, err,
				     "Failed to register input device\n");

#if IS_ENABLED(CONFIG_LEDS_CLASS)
	haptics->led_cdev.name = "vibrator_single";
	haptics->led_cdev.brightness_set = aw86224_led_brightness_set;
	haptics->led_cdev.groups = aw86224_led_groups;

	err = devm_led_classdev_register(haptics->dev, &haptics->led_cdev);
	if (err)
		return dev_err_probe(haptics->dev, err,
				     "Failed to register vibrator LED\n");
#endif

	return 0;
}

static int aw86224_suspend(struct device *dev)
{
	struct aw86224_data *haptics = dev_get_drvdata(dev);
	int err;

	err = aw86224_halt_playback(haptics);
	if (haptics->client->irq > 0)
		disable_irq(haptics->client->irq);

	return err;
}

static int aw86224_resume(struct device *dev)
{
	struct aw86224_data *haptics = dev_get_drvdata(dev);

	if (haptics->client->irq > 0)
		enable_irq(haptics->client->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(aw86224_pm_ops, aw86224_suspend, aw86224_resume);

static const struct of_device_id aw86224_of_match[] = {
	{ .compatible = "awinic,aw86224" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, aw86224_of_match);

static struct i2c_driver aw86224_driver = {
	.driver = {
		.name = "aw86224-haptics",
		.of_match_table = aw86224_of_match,
		.pm = pm_sleep_ptr(&aw86224_pm_ops),
	},
	.probe = aw86224_probe,
};
module_i2c_driver(aw86224_driver);

MODULE_DESCRIPTION("Awinic AW86224 LRA Haptic Driver");
MODULE_LICENSE("GPL");
