// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/bits.h>
#include <linux/iio/consumer.h>
#include <linux/math64.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>
#include <linux/thermal.h>

#include "../thermal_hwmon.h"

struct pmic_temp_sensor_desc {
	const char *iio_chan_name;
	int cali_factor;
	int default_o_vts;
};

struct pmic_temp_cali {
	int degc_cali;
	int adc_cali_en;
	int o_slope;
	int o_slope_sign;
	int id;
	int *o_vts;
};

struct pmic_temp_chip_data {
	const char *nvmem_cell_name;
	const struct pmic_temp_sensor_desc *sensors;
	unsigned int sensor_num;
	int pullup_volt;
	int (*parse_cali)(struct device *dev, const u16 *buf, size_t len,
			  struct pmic_temp_cali *cali);
};

struct pmic_temp_info;

struct pmic_temp_sensor {
	struct pmic_temp_info *info;
	struct iio_channel *iio_chan;
	int id;
	int slope1;
	int slope2;
	int intercept;
};

struct pmic_temp_info {
	struct device *dev;
	const struct pmic_temp_chip_data *chip;
	struct pmic_temp_sensor *sensors;
};

static int pmic_temp_get_temp(struct thermal_zone_device *tz, int *temp)
{
	struct pmic_temp_sensor *sensor = thermal_zone_device_priv(tz);
	struct pmic_temp_info *info = sensor->info;
	int raw, volt_mv, ret;

	ret = iio_read_channel_raw(sensor->iio_chan, &raw);
	if (ret < 0)
		return ret;

	/* Convert 12-bit AUXADC raw reading to millivolts */
	volt_mv = div_s64((s64)raw * info->chip->pullup_volt, 4096);
	*temp = sensor->intercept +
		div_s64((s64)sensor->slope1 * volt_mv, sensor->slope2);

	return 0;
}

static const struct thermal_zone_device_ops pmic_temp_ops = {
	.get_temp = pmic_temp_get_temp,
};

static void pmic_temp_compute_params(struct pmic_temp_info *info,
				     const struct pmic_temp_cali *cali)
{
	const struct pmic_temp_chip_data *chip = info->chip;
	unsigned int i;

	for (i = 0; i < chip->sensor_num; i++) {
		struct pmic_temp_sensor *sensor = &info->sensors[i];
		int factor = chip->sensors[i].cali_factor;
		int vbe_t;

		sensor->slope1 = 100 * 1000 * 10;
		if (cali->o_slope_sign == 0)
			sensor->slope2 = -(factor + cali->o_slope * 10);
		else
			sensor->slope2 = -(factor - cali->o_slope * 10);

		vbe_t = -div_s64((s64)cali->o_vts[i] * chip->pullup_volt, 4096) * 1000;
		sensor->intercept = div_s64((s64)vbe_t * 1000, sensor->slope2) +
				    cali->degc_cali * 500;
	}
}

static int mt6359_parse_cali(struct device *dev, const u16 *buf, size_t len,
			     struct pmic_temp_cali *cali)
{
	unsigned int i;

	if (len != 10)
		return -EINVAL;

	cali->adc_cali_en = (buf[0] & BIT(14)) >> 14;
	if (!cali->adc_cali_en)
		return 0;

	for (i = 0; i < 4; i++)
		cali->o_vts[i] = buf[i + 1] & GENMASK(12, 0);

	cali->degc_cali = (buf[0] & GENMASK(13, 8)) >> 8;
	cali->o_slope_sign = (buf[0] & BIT(7)) >> 7;
	cali->o_slope = (buf[0] & GENMASK(6, 1)) >> 1;
	cali->id = buf[0] & BIT(0);

	if (!cali->id)
		cali->o_slope = 0;

	if (cali->degc_cali < 38 || cali->degc_cali > 60)
		cali->degc_cali = 50;

	return 0;
}

static int mt6363_parse_cali(struct device *dev, const u16 *buf, size_t len,
			     struct pmic_temp_cali *cali)
{
	if (len != 8)
		return -EINVAL;

	cali->adc_cali_en = (buf[0] & BIT(6)) >> 6;
	if (!cali->adc_cali_en)
		return 0;

	cali->o_vts[0] = ((buf[0] & GENMASK(15, 8)) >> 8) |
			 ((buf[1] & GENMASK(4, 0)) << 8);
	cali->o_vts[1] = ((buf[1] & GENMASK(15, 8)) >> 8) |
			 (((buf[1] & GENMASK(7, 5)) >> 5) << 8) |
			 (((buf[2] & GENMASK(14, 13)) >> 13) << 11);
	cali->o_vts[2] = buf[2] & GENMASK(12, 0);
	cali->o_vts[3] = buf[3] & GENMASK(12, 0);

	cali->degc_cali = buf[0] & GENMASK(5, 0);
	if (cali->degc_cali < 38 || cali->degc_cali > 60)
		cali->degc_cali = 53;

	return 0;
}

static int mt6366_parse_cali(struct device *dev, const u16 *buf, size_t len,
			     struct pmic_temp_cali *cali)
{
	if (len != 12)
		return -EINVAL;

	cali->adc_cali_en = (buf[0] & BIT(8)) >> 8;
	if (!cali->adc_cali_en)
		return 0;

	cali->o_vts[0] = buf[1] & GENMASK(12, 0);
	cali->o_vts[1] = buf[4] & GENMASK(12, 0);
	cali->o_vts[2] = buf[5] & GENMASK(12, 0);
	cali->o_vts[3] = (buf[3] & GENMASK(15, 5)) >> 5;

	cali->degc_cali = buf[0] & GENMASK(5, 0);
	cali->o_slope_sign = (buf[2] & BIT(8)) >> 8;
	cali->o_slope = buf[2] & GENMASK(5, 0);
	cali->id = (buf[3] & BIT(4)) >> 4;

	if (!cali->id)
		cali->o_slope = 0;

	if (cali->degc_cali < 38 || cali->degc_cali > 60)
		cali->degc_cali = 53;

	return 0;
}

static int pmic_temp_read_cali(struct device *dev, struct pmic_temp_info *info,
			       struct pmic_temp_cali *cali)
{
	const struct pmic_temp_chip_data *chip = info->chip;
	struct nvmem_cell *cell;
	size_t len = 0;
	u16 *buf;
	int ret;

	cell = nvmem_cell_get(dev, chip->nvmem_cell_name);
	if (IS_ERR(cell))
		return dev_err_probe(dev, PTR_ERR(cell),
				     "failed to get nvmem cell %s\n",
				     chip->nvmem_cell_name);

	buf = nvmem_cell_read(cell, &len);
	nvmem_cell_put(cell);
	if (IS_ERR(buf))
		return PTR_ERR(buf);

	ret = chip->parse_cali(dev, buf, len, cali);
	kfree(buf);

	return ret;
}

static int pmic_temp_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	const struct pmic_temp_chip_data *chip;
	struct pmic_temp_info *info;
	struct pmic_temp_cali cali = { .degc_cali = 50 };
	unsigned int i;
	int ret;

	chip = device_get_match_data(dev);
	if (!chip)
		return -ENODEV;

	info = devm_kzalloc(dev, sizeof(*info), GFP_KERNEL);
	if (!info)
		return -ENOMEM;

	info->dev = dev;
	info->chip = chip;
	info->sensors = devm_kcalloc(dev, chip->sensor_num,
				     sizeof(*info->sensors), GFP_KERNEL);
	if (!info->sensors)
		return -ENOMEM;

	cali.o_vts = devm_kcalloc(dev, chip->sensor_num,
				  sizeof(*cali.o_vts), GFP_KERNEL);
	if (!cali.o_vts)
		return -ENOMEM;

	for (i = 0; i < chip->sensor_num; i++) {
		struct pmic_temp_sensor *sensor = &info->sensors[i];

		sensor->info = info;
		sensor->id = i;
		cali.o_vts[i] = chip->sensors[i].default_o_vts;

		sensor->iio_chan = devm_iio_channel_get(dev,
							chip->sensors[i].iio_chan_name);
		if (IS_ERR(sensor->iio_chan))
			return dev_err_probe(dev, PTR_ERR(sensor->iio_chan),
					     "failed to get iio channel %s\n",
					     chip->sensors[i].iio_chan_name);
	}

	ret = pmic_temp_read_cali(dev, info, &cali);
	if (ret)
		return ret;

	pmic_temp_compute_params(info, &cali);
	devm_kfree(dev, cali.o_vts);

	platform_set_drvdata(pdev, info);

	for (i = 0; i < chip->sensor_num; i++) {
		struct thermal_zone_device *tz;

		tz = devm_thermal_of_zone_register(dev, i, &info->sensors[i],
						   &pmic_temp_ops);
		if (IS_ERR(tz)) {
			if (PTR_ERR(tz) == -ENODEV)
				continue;
			return dev_err_probe(dev, PTR_ERR(tz),
					     "failed to register thermal zone %u\n", i);
		}

		devm_thermal_add_hwmon_sysfs(dev, tz);
	}

	return 0;
}

static const struct pmic_temp_sensor_desc mt6359_sensors[] = {
	{ .iio_chan_name = "pmic_chip_temp", .cali_factor = 1681, .default_o_vts = 1600 },
	{ .iio_chan_name = "pmic_buck1_temp", .cali_factor = 1863, .default_o_vts = 1600 },
	{ .iio_chan_name = "pmic_buck2_temp", .cali_factor = 1863, .default_o_vts = 1600 },
	{ .iio_chan_name = "pmic_buck3_temp", .cali_factor = 1863, .default_o_vts = 1600 },
};

static const struct pmic_temp_sensor_desc mt6363_sensors[] = {
	{ .iio_chan_name = "pmic6363_ts1", .cali_factor = 1863, .default_o_vts = 1600 },
	{ .iio_chan_name = "pmic6363_ts2", .cali_factor = 1863, .default_o_vts = 1600 },
	{ .iio_chan_name = "pmic6363_ts3", .cali_factor = 1863, .default_o_vts = 1600 },
	{ .iio_chan_name = "pmic6363_ts4", .cali_factor = 1863, .default_o_vts = 1600 },
};

static const struct pmic_temp_sensor_desc mt6366_sensors[] = {
	{ .iio_chan_name = "pmic6366_ts1", .cali_factor = 1681, .default_o_vts = 1600 },
	{ .iio_chan_name = "pmic6366_ts2", .cali_factor = 1863, .default_o_vts = 1600 },
	{ .iio_chan_name = "pmic6366_ts3", .cali_factor = 1863, .default_o_vts = 1600 },
	{ .iio_chan_name = "pmic6366_ts4", .cali_factor = 1863, .default_o_vts = 1600 },
};

static const struct pmic_temp_chip_data mt6359_chip_data = {
	.nvmem_cell_name = "e_data1",
	.sensors = mt6359_sensors,
	.sensor_num = ARRAY_SIZE(mt6359_sensors),
	.pullup_volt = 1800,
	.parse_cali = mt6359_parse_cali,
};

static const struct pmic_temp_chip_data mt6363_chip_data = {
	.nvmem_cell_name = "mt6363_e_data",
	.sensors = mt6363_sensors,
	.sensor_num = ARRAY_SIZE(mt6363_sensors),
	.pullup_volt = 1840,
	.parse_cali = mt6363_parse_cali,
};

static const struct pmic_temp_chip_data mt6366_chip_data = {
	.nvmem_cell_name = "mt6366_e_data",
	.sensors = mt6366_sensors,
	.sensor_num = ARRAY_SIZE(mt6366_sensors),
	.pullup_volt = 1800,
	.parse_cali = mt6366_parse_cali,
};

static const struct of_device_id pmic_temp_of_match[] = {
	{ .compatible = "mediatek,mt6359-pmic-temp", .data = &mt6359_chip_data },
	{ .compatible = "mediatek,mt6363-pmic-temp", .data = &mt6363_chip_data },
	{ .compatible = "mediatek,mt6366-pmic-temp", .data = &mt6366_chip_data },
	{ }
};
MODULE_DEVICE_TABLE(of, pmic_temp_of_match);

static struct platform_driver pmic_temp_driver = {
	.probe = pmic_temp_probe,
	.driver = {
		.name = "mtk-pmic-temp",
		.of_match_table = pmic_temp_of_match,
	},
};
module_platform_driver(pmic_temp_driver);

MODULE_AUTHOR("Henry Huang <henry.huang@mediatek.com>");
MODULE_DESCRIPTION("MediaTek PMIC temperature sensor driver");
MODULE_LICENSE("GPL");
