// SPDX-License-Identifier: GPL-2.0-only
/*
 * SouthChip SC8548 charge pump OTG pass-through regulator driver
 */

#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <linux/regulator/driver.h>
#include <linux/regulator/of_regulator.h>

#define SC8548_REG_OTG_CTRL	0x3b
#define SC8548_OTG_EN		BIT(2)

static const struct regmap_config sc8548_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = 0x40,
};

static const struct regulator_ops sc8548_otg_ops = {
	.enable = regulator_enable_regmap,
	.disable = regulator_disable_regmap,
	.is_enabled = regulator_is_enabled_regmap,
};

static const struct regulator_desc sc8548_otg_desc = {
	.name = "sc8548-otg-vbus",
	.supply_name = "vin",
	.ops = &sc8548_otg_ops,
	.type = REGULATOR_VOLTAGE,
	.owner = THIS_MODULE,
	.enable_reg = SC8548_REG_OTG_CTRL,
	.enable_mask = SC8548_OTG_EN,
	.enable_val = SC8548_OTG_EN,
	.disable_val = 0,
	.fixed_uV = 5000000,
	.n_voltages = 1,
};

static int sc8548_regulator_probe(struct i2c_client *client)
{
	struct regulator_config config = {};
	struct regulator_dev *rdev;
	struct regmap *regmap;

	regmap = devm_regmap_init_i2c(client, &sc8548_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(&client->dev, PTR_ERR(regmap),
				     "failed to init regmap\n");

	config.dev = &client->dev;
	config.of_node = client->dev.of_node;
	config.init_data = of_get_regulator_init_data(&client->dev,
						      client->dev.of_node,
						      &sc8548_otg_desc);
	config.regmap = regmap;

	rdev = devm_regulator_register(&client->dev, &sc8548_otg_desc, &config);
	if (IS_ERR(rdev))
		return dev_err_probe(&client->dev, PTR_ERR(rdev),
				     "failed to register OTG regulator\n");

	return 0;
}

static const struct of_device_id sc8548_regulator_of_match[] = {
	{ .compatible = "southchip,sc8548" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, sc8548_regulator_of_match);

static struct i2c_driver sc8548_regulator_driver = {
	.driver = {
		.name = "sc8548-regulator",
		.of_match_table = sc8548_regulator_of_match,
	},
	.probe = sc8548_regulator_probe,
};
module_i2c_driver(sc8548_regulator_driver);

MODULE_DESCRIPTION("SouthChip SC8548 OTG pass-through regulator");
MODULE_LICENSE("GPL");
