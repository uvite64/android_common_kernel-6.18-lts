// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6358/MT6366 PMIC fuel gauge driver
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/power_supply.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

#define MT6358_FGADC_CON1		0x0d0a
#define MT6358_FG_LATCHDATA_ST		BIT(15)
#define MT6358_FG_SW_CLEAR		BIT(3)
#define MT6358_FG_SW_READ_PRE		BIT(0)

#define MT6358_FGADC_CAR_CON0		0x0d14
#define MT6358_FGADC_CAR_CON1		0x0d16
#define MT6358_FGADC_IAVG_CON0		0x0d30
#define MT6358_FGADC_IAVG_CON1		0x0d32
#define MT6358_FG_IAVG_VLD		BIT(15)
#define MT6358_FG_IAVG_HIGH_MASK	GENMASK(11, 0)
#define MT6358_FGADC_CUR_CON0		0x0d8a

#define MT6358_BATON_ANA_MON0		0x0e0a
#define MT6358_AD_BATON_UNDET		BIT(1)

/* FGADC LSBs normalized to 10 mOhm (10000 uOhm) reference shunt */
#define MT6358_DEFAULT_SHUNT_UOHM	10000
#define MT6358_FG_CURR_LSB_UA_UOHM	3814700LL
#define MT6358_FG_IAVG_LSB_UA_UOHM	1907350LL
#define MT6358_FG_CAR_LSB_UAH_UOHM	1085070LL

#define MT6358_FG_LATCH_POLL_US		50
#define MT6358_FG_LATCH_TIMEOUT_US	10000

#define MT6358_POLL_INTERVAL_MS		30000
#define MT6358_SETTLE_DELAY_MS		200
#define MT6358_CURR_HYST_UA		50000
#define MT6358_AMBIENT_TEMP_DEGC	25

struct mt6358_gauge {
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *vbat_chan;
	struct power_supply *psy;
	struct power_supply *charger;
	struct thermal_zone_device *tz;
	struct delayed_work poll_work;
	struct mutex fg_lock;
	struct mutex soc_lock;
	u32 shunt_uohm;
	bool soc_initialized;
	int base_charge_uah;
	int base_car_uah;
	int last_charge_uah;
	int last_status;
	int last_cap;
};

static int mt6358_gauge_read_vbat_uv(struct mt6358_gauge *fg, int *vbat_uv)
{
	return iio_read_channel_processed_scale(fg->vbat_chan, vbat_uv, 1000);
}

static void mt6358_gauge_fg_unlatch(struct mt6358_gauge *fg)
{
	unsigned int val;

	regmap_update_bits(fg->regmap, MT6358_FGADC_CON1,
			   MT6358_FG_SW_CLEAR | MT6358_FG_SW_READ_PRE,
			   MT6358_FG_SW_CLEAR);
	regmap_read_poll_timeout(fg->regmap, MT6358_FGADC_CON1, val,
				 !(val & MT6358_FG_LATCHDATA_ST),
				 MT6358_FG_LATCH_POLL_US,
				 MT6358_FG_LATCH_TIMEOUT_US);
	regmap_update_bits(fg->regmap, MT6358_FGADC_CON1,
			   MT6358_FG_SW_CLEAR, 0);
}

static int mt6358_gauge_fg_latch(struct mt6358_gauge *fg)
{
	unsigned int val;
	int ret;

	ret = regmap_update_bits(fg->regmap, MT6358_FGADC_CON1,
				 MT6358_FG_SW_READ_PRE, MT6358_FG_SW_READ_PRE);
	if (ret)
		return ret;

	ret = regmap_read_poll_timeout(fg->regmap, MT6358_FGADC_CON1, val,
				       val & MT6358_FG_LATCHDATA_ST,
				       MT6358_FG_LATCH_POLL_US,
				       MT6358_FG_LATCH_TIMEOUT_US);
	if (ret)
		mt6358_gauge_fg_unlatch(fg);

	return ret;
}

static int mt6358_gauge_read_fg_sample(struct mt6358_gauge *fg, int *curr_ua,
				       int *iavg_ua, int *car_uah)
{
	unsigned int cur_reg = 0, iavg_lo = 0, iavg_hi = 0;
	unsigned int car_lo = 0, car_hi = 0;
	int cur_inst = 0;
	int ret;

	guard(mutex)(&fg->fg_lock);

	ret = mt6358_gauge_fg_latch(fg);
	if (ret)
		return ret;

	if (curr_ua || iavg_ua) {
		ret = regmap_read(fg->regmap, MT6358_FGADC_CUR_CON0, &cur_reg);
		if (ret)
			goto out_unlatch;
		cur_inst = div_s64((s64)(s16)cur_reg * MT6358_FG_CURR_LSB_UA_UOHM,
				   fg->shunt_uohm);
		if (curr_ua)
			*curr_ua = cur_inst;
	}

	if (iavg_ua) {
		ret = regmap_read(fg->regmap, MT6358_FGADC_IAVG_CON1, &iavg_hi);
		if (ret)
			goto out_unlatch;
		if (iavg_hi & MT6358_FG_IAVG_VLD) {
			u32 raw_iavg;

			ret = regmap_read(fg->regmap, MT6358_FGADC_IAVG_CON0,
					  &iavg_lo);
			if (ret)
				goto out_unlatch;
			raw_iavg = (FIELD_GET(MT6358_FG_IAVG_HIGH_MASK, iavg_hi) << 16) |
				   iavg_lo;
			*iavg_ua = div_s64((s64)sign_extend32(raw_iavg, 27) *
					   MT6358_FG_IAVG_LSB_UA_UOHM,
					   fg->shunt_uohm);
		} else {
			*iavg_ua = cur_inst;
		}
	}

	if (car_uah) {
		u32 raw_car;

		ret = regmap_read(fg->regmap, MT6358_FGADC_CAR_CON0, &car_lo);
		if (ret)
			goto out_unlatch;
		ret = regmap_read(fg->regmap, MT6358_FGADC_CAR_CON1, &car_hi);
		if (ret)
			goto out_unlatch;

		raw_car = (car_hi << 16) | car_lo;
		*car_uah = div_s64((s64)sign_extend32(raw_car >> 11, 20) *
				   MT6358_FG_CAR_LSB_UAH_UOHM,
				   fg->shunt_uohm);
	}

out_unlatch:
	mt6358_gauge_fg_unlatch(fg);
	return ret;
}

static int mt6358_gauge_read_present(struct mt6358_gauge *fg, int *present)
{
	unsigned int val;
	int ret;

	ret = regmap_read(fg->regmap, MT6358_BATON_ANA_MON0, &val);
	if (ret)
		return ret;

	*present = !(val & MT6358_AD_BATON_UNDET);
	return 0;
}

static int mt6358_gauge_read_temp_mc(struct mt6358_gauge *fg, int *temp_mc)
{
	if (!fg->tz) {
		struct thermal_zone_device *tz;

		tz = thermal_zone_get_zone_by_name("battery-thermal");
		if (IS_ERR(tz))
			return PTR_ERR(tz);
		fg->tz = tz;
	}

	return thermal_zone_get_temp(fg->tz, temp_mc);
}

static int mt6358_gauge_get_status(struct mt6358_gauge *fg, int vbat_uv,
				   int curr_ua)
{
	struct power_supply_battery_info *info = fg->psy->battery_info;
	union power_supply_propval val;
	int supplied, full_uv;

	if (fg->charger &&
	    !power_supply_get_property(fg->charger, POWER_SUPPLY_PROP_STATUS, &val) &&
	    val.intval != POWER_SUPPLY_STATUS_UNKNOWN)
		return val.intval;

	supplied = power_supply_am_i_supplied(fg->psy);
	if (supplied > 0) {
		if (curr_ua > MT6358_CURR_HYST_UA)
			return POWER_SUPPLY_STATUS_CHARGING;
		full_uv = (info && info->constant_charge_voltage_max_uv > 0) ?
			  info->constant_charge_voltage_max_uv - 38000 : 4450000;
		if (vbat_uv >= full_uv)
			return POWER_SUPPLY_STATUS_FULL;
		return POWER_SUPPLY_STATUS_NOT_CHARGING;
	}

	return POWER_SUPPLY_STATUS_DISCHARGING;
}

static int mt6358_gauge_compute_ocv_uv(struct mt6358_gauge *fg, int vbat_uv,
				       int curr_ua)
{
	struct power_supply_battery_info *info = fg->psy->battery_info;
	int r_int_uohm = 0;

	if (info && info->factory_internal_resistance_uohm > 0)
		r_int_uohm = info->factory_internal_resistance_uohm;

	return vbat_uv - div_s64((s64)curr_ua * r_int_uohm, 1000000);
}

static int mt6358_gauge_get_capacity(struct mt6358_gauge *fg, int status,
				     int ocv_uv, int temp_degc)
{
	struct power_supply_battery_info *info = fg->psy->battery_info;
	int cap;

	if (status == POWER_SUPPLY_STATUS_FULL)
		return 100;

	if (!info || !info->ocv_table[0])
		return -ENODATA;

	cap = power_supply_batinfo_ocv2cap(info, ocv_uv, temp_degc);
	if (cap < 0)
		return cap;

	return clamp(cap, 0, 100);
}

static int mt6358_gauge_get_health(struct mt6358_gauge *fg)
{
	struct power_supply_battery_info *info = fg->psy->battery_info;
	int vbat_uv, temp_mc;
	int max_uv = 0, min_uv = 0;

	if (!mt6358_gauge_read_vbat_uv(fg, &vbat_uv)) {
		if (info) {
			max_uv = info->voltage_max_design_uv > 0 ?
				 info->voltage_max_design_uv :
				 info->constant_charge_voltage_max_uv;
			min_uv = info->voltage_min_design_uv;
		}
		if (max_uv > 0 && vbat_uv > max_uv + 100000)
			return POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		if (min_uv > 0 && vbat_uv < min_uv)
			return POWER_SUPPLY_HEALTH_DEAD;
	}

	if (!mt6358_gauge_read_temp_mc(fg, &temp_mc)) {
		int max_temp_mc = (info && info->temp_max < INT_MAX) ?
				  info->temp_max * 1000 : 60000;
		int min_temp_mc = (info && info->temp_min > INT_MIN) ?
				  info->temp_min * 1000 : 0;

		if (temp_mc >= max_temp_mc)
			return POWER_SUPPLY_HEALTH_OVERHEAT;
		if (temp_mc <= min_temp_mc)
			return POWER_SUPPLY_HEALTH_COLD;
	}

	return POWER_SUPPLY_HEALTH_GOOD;
}

static int mt6358_gauge_sample_state(struct mt6358_gauge *fg, int *status,
				     int *cap)
{
	struct power_supply_battery_info *info = fg->psy->battery_info;
	int vbat_uv, iavg_ua = 0, car_uah = 0, temp_mc;
	int temp_degc = MT6358_AMBIENT_TEMP_DEGC;
	int ocv_uv, ocv_cap, cc_cap, full_uah = 0, ret, fg_ret;
	s64 est_uah;

	ret = mt6358_gauge_read_vbat_uv(fg, &vbat_uv);
	if (ret)
		return ret;

	fg_ret = mt6358_gauge_read_fg_sample(fg, NULL, &iavg_ua, &car_uah);

	if (!mt6358_gauge_read_temp_mc(fg, &temp_mc))
		temp_degc = temp_mc / 1000;

	*status = mt6358_gauge_get_status(fg, vbat_uv, iavg_ua);
	ocv_uv = mt6358_gauge_compute_ocv_uv(fg, vbat_uv, iavg_ua);
	ocv_cap = mt6358_gauge_get_capacity(fg, *status, ocv_uv, temp_degc);
	if (ocv_cap < 0)
		return ocv_cap;

	if (info && info->charge_full_design_uah > 0)
		full_uah = info->charge_full_design_uah;

	guard(mutex)(&fg->soc_lock);

	if (fg_ret || !full_uah) {
		*cap = ocv_cap;
		return 0;
	}

	if (!fg->soc_initialized) {
		fg->base_charge_uah = div_s64((s64)ocv_cap * full_uah, 100);
		fg->base_car_uah = car_uah;
		fg->last_charge_uah = fg->base_charge_uah;
		fg->soc_initialized = true;
		*cap = ocv_cap;
		return 0;
	}

	if (*status == POWER_SUPPLY_STATUS_FULL) {
		fg->base_charge_uah = full_uah;
		fg->base_car_uah = car_uah;
		fg->last_charge_uah = full_uah;
		*cap = 100;
		return 0;
	}

	if (*status == POWER_SUPPLY_STATUS_DISCHARGING &&
	    info->voltage_min_design_uv > 0 &&
	    vbat_uv <= info->voltage_min_design_uv) {
		fg->base_charge_uah = 0;
		fg->base_car_uah = car_uah;
		fg->last_charge_uah = 0;
		*cap = 0;
		return 0;
	}

	est_uah = clamp_t(s64,
			  (s64)fg->base_charge_uah +
			  ((s64)car_uah - fg->base_car_uah),
			  0, full_uah);
	cc_cap = div_s64(est_uah * 100 + full_uah / 2, full_uah);

	if (fg->last_cap >= 0) {
		if (*status == POWER_SUPPLY_STATUS_CHARGING &&
		    cc_cap < fg->last_cap)
			cc_cap = fg->last_cap;
		else if (*status == POWER_SUPPLY_STATUS_DISCHARGING &&
			 cc_cap > fg->last_cap)
			cc_cap = fg->last_cap;
	}

	fg->last_charge_uah = (int)est_uah;
	*cap = clamp(cc_cap, 0, 100);
	return 0;
}

static void mt6358_gauge_poll_work(struct work_struct *work)
{
	struct mt6358_gauge *fg = container_of(work, struct mt6358_gauge,
					       poll_work.work);
	int status, cap;

	if (!mt6358_gauge_sample_state(fg, &status, &cap)) {
		if (status != fg->last_status || cap != fg->last_cap) {
			fg->last_status = status;
			fg->last_cap = cap;
			power_supply_changed(fg->psy);
		}
	}

	queue_delayed_work(system_percpu_wq, &fg->poll_work,
			   msecs_to_jiffies(MT6358_POLL_INTERVAL_MS));
}

static void mt6358_gauge_external_power_changed(struct power_supply *psy)
{
	struct mt6358_gauge *fg = power_supply_get_drvdata(psy);

	mod_delayed_work(system_percpu_wq, &fg->poll_work,
			 msecs_to_jiffies(MT6358_SETTLE_DELAY_MS));
}

static int mt6358_gauge_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct mt6358_gauge *fg = power_supply_get_drvdata(psy);
	int vbat_uv, curr_ua = 0, iavg_ua = 0, car_uah = 0, temp_mc;
	int status, ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_STATUS:
		ret = mt6358_gauge_read_vbat_uv(fg, &vbat_uv);
		if (ret)
			return ret;
		mt6358_gauge_read_fg_sample(fg, &curr_ua, NULL, NULL);
		val->intval = mt6358_gauge_get_status(fg, vbat_uv, curr_ua);
		return 0;
	case POWER_SUPPLY_PROP_PRESENT:
		return mt6358_gauge_read_present(fg, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		val->intval = mt6358_gauge_get_health(fg);
		return 0;
	case POWER_SUPPLY_PROP_VOLTAGE_NOW:
		return mt6358_gauge_read_vbat_uv(fg, &val->intval);
	case POWER_SUPPLY_PROP_VOLTAGE_OCV:
		ret = mt6358_gauge_read_vbat_uv(fg, &vbat_uv);
		if (ret)
			return ret;
		mt6358_gauge_read_fg_sample(fg, NULL, &iavg_ua, NULL);
		val->intval = mt6358_gauge_compute_ocv_uv(fg, vbat_uv, iavg_ua);
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_NOW:
		ret = mt6358_gauge_read_fg_sample(fg, &curr_ua, NULL, NULL);
		if (ret)
			return ret;
		val->intval = curr_ua;
		return 0;
	case POWER_SUPPLY_PROP_CURRENT_AVG:
		ret = mt6358_gauge_read_fg_sample(fg, NULL, &iavg_ua, NULL);
		if (ret)
			return ret;
		val->intval = iavg_ua;
		return 0;
	case POWER_SUPPLY_PROP_CHARGE_COUNTER:
		ret = mt6358_gauge_read_fg_sample(fg, NULL, NULL, &car_uah);
		if (ret)
			return ret;
		val->intval = car_uah;
		return 0;
	case POWER_SUPPLY_PROP_CAPACITY:
		ret = mt6358_gauge_sample_state(fg, &status, &val->intval);
		return ret;
	case POWER_SUPPLY_PROP_TEMP:
		ret = mt6358_gauge_read_temp_mc(fg, &temp_mc);
		if (ret)
			return ret;
		val->intval = temp_mc / 100;
		return 0;
	case POWER_SUPPLY_PROP_TECHNOLOGY:
		val->intval = POWER_SUPPLY_TECHNOLOGY_LION;
		return 0;
	case POWER_SUPPLY_PROP_SCOPE:
		val->intval = POWER_SUPPLY_SCOPE_SYSTEM;
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property mt6358_gauge_properties[] = {
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_VOLTAGE_NOW,
	POWER_SUPPLY_PROP_VOLTAGE_OCV,
	POWER_SUPPLY_PROP_CURRENT_NOW,
	POWER_SUPPLY_PROP_CURRENT_AVG,
	POWER_SUPPLY_PROP_CHARGE_COUNTER,
	POWER_SUPPLY_PROP_CAPACITY,
	POWER_SUPPLY_PROP_TEMP,
	POWER_SUPPLY_PROP_TECHNOLOGY,
	POWER_SUPPLY_PROP_SCOPE,
};

static const struct power_supply_desc mt6358_gauge_psy_desc = {
	.name = "mt6358-gauge",
	.type = POWER_SUPPLY_TYPE_BATTERY,
	.properties = mt6358_gauge_properties,
	.num_properties = ARRAY_SIZE(mt6358_gauge_properties),
	.get_property = mt6358_gauge_get_property,
	.external_power_changed = mt6358_gauge_external_power_changed,
	.no_thermal = true,
};

static void mt6358_gauge_disable_work(void *data)
{
	disable_delayed_work_sync(data);
}

static int mt6358_gauge_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct power_supply_config psy_cfg = {};
	struct mt6358_gauge *fg;
	int ret;

	fg = devm_kzalloc(dev, sizeof(*fg), GFP_KERNEL);
	if (!fg)
		return -ENOMEM;

	fg->dev = dev;
	fg->last_status = POWER_SUPPLY_STATUS_UNKNOWN;
	fg->last_cap = -1;

	fg->regmap = dev_get_regmap(dev->parent, NULL);
	if (!fg->regmap) {
		struct mt6397_chip *chip = dev_get_drvdata(dev->parent);

		if (chip)
			fg->regmap = chip->regmap;
	}
	if (!fg->regmap)
		return dev_err_probe(dev, -ENODEV, "failed to get parent regmap\n");

	fg->vbat_chan = devm_iio_channel_get(dev, "vbat");
	if (IS_ERR(fg->vbat_chan))
		return dev_err_probe(dev, PTR_ERR(fg->vbat_chan),
				     "failed to get vbat iio channel\n");

	fg->shunt_uohm = MT6358_DEFAULT_SHUNT_UOHM;
	device_property_read_u32(dev, "shunt-resistor-micro-ohms",
				 &fg->shunt_uohm);
	if (!fg->shunt_uohm)
		return dev_err_probe(dev, -EINVAL,
				     "invalid shunt-resistor-micro-ohms\n");

	ret = devm_mutex_init(dev, &fg->fg_lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &fg->soc_lock);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&fg->poll_work, mt6358_gauge_poll_work);

	psy_cfg.drv_data = fg;
	psy_cfg.fwnode = dev_fwnode(dev);

	fg->psy = devm_power_supply_register(dev, &mt6358_gauge_psy_desc,
					     &psy_cfg);
	if (IS_ERR(fg->psy))
		return dev_err_probe(dev, PTR_ERR(fg->psy),
				     "failed to register power supply\n");

	fg->charger = devm_power_supply_get_by_reference(dev, "power-supplies");
	if (IS_ERR(fg->charger))
		fg->charger = NULL;

	ret = devm_add_action_or_reset(dev, mt6358_gauge_disable_work,
				       &fg->poll_work);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, fg);

	queue_delayed_work(system_percpu_wq, &fg->poll_work, 0);

	return 0;
}

static int mt6358_gauge_suspend(struct device *dev)
{
	struct mt6358_gauge *fg = dev_get_drvdata(dev);

	cancel_delayed_work_sync(&fg->poll_work);
	return 0;
}

static int mt6358_gauge_resume(struct device *dev)
{
	struct mt6358_gauge *fg = dev_get_drvdata(dev);

	mod_delayed_work(system_percpu_wq, &fg->poll_work, 0);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6358_gauge_pm_ops,
				mt6358_gauge_suspend,
				mt6358_gauge_resume);

static const struct of_device_id mt6358_gauge_of_match[] = {
	{ .compatible = "mediatek,mt6366-gauge" },
	{ .compatible = "mediatek,mt6358-gauge" },
	{ }
};
MODULE_DEVICE_TABLE(of, mt6358_gauge_of_match);

static struct platform_driver mt6358_gauge_driver = {
	.probe = mt6358_gauge_probe,
	.driver = {
		.name = "mt6358-gauge",
		.of_match_table = mt6358_gauge_of_match,
		.pm = pm_sleep_ptr(&mt6358_gauge_pm_ops),
	},
};
module_platform_driver(mt6358_gauge_driver);

MODULE_DESCRIPTION("MediaTek MT6358/MT6366 PMIC fuel gauge driver");
MODULE_LICENSE("GPL");
