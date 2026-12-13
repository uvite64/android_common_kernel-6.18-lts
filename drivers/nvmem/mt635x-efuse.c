// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (c) 2020 MediaTek Inc.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-provider.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define EFUSE_V0_TOP_CKPDN_CON0		0x10c
#define EFUSE_V0_TOP_CKHWEN_CON0	0x12a
#define EFUSE_V0_OTP_CON0		0x390
#define EFUSE_V0_OTP_CON8		0x3a0
#define EFUSE_V0_OTP_CON11		0x3a6
#define EFUSE_V0_OTP_CON12		0x3a8
#define EFUSE_V0_OTP_CON13		0x3aa

#define EFUSE_V1_TOP_CKPDN_CON0		0x10c
#define EFUSE_V1_TOP_CKHWEN_CON0	0x12a
#define EFUSE_V1_OTP_CON0		0x38a
#define EFUSE_V1_OTP_CON8		0x39a
#define EFUSE_V1_OTP_CON11		0x3a0
#define EFUSE_V1_OTP_CON12		0x3a2
#define EFUSE_V1_OTP_CON13		0x3a4

#define EFUSE_V2_TOP_CKPDN_CON1		0x10f
#define EFUSE_V2_TOP_CKHWEN_CON0	0x121
#define EFUSE_V2_OTP_CLK_CON0		0x38a
#define EFUSE_V2_OTP_CON0		0x38b
#define EFUSE_V2_OTP_CON8		0x395
#define EFUSE_V2_OTP_CON11		0x398
#define EFUSE_V2_OTP_CON12_L		0x399
#define EFUSE_V2_OTP_CON13		0x39b

#define EFUSE_V3_TOP_CKPDN_CON1		0x10f
#define EFUSE_V3_TOP_CKHWEN_CON0	0x121
#define EFUSE_V3_OTP_CON0		0x38a
#define EFUSE_V3_OTP_CON10		0x394
#define EFUSE_V3_OTP_CON13		0x397
#define EFUSE_V3_OTP_CON14		0x398
#define EFUSE_V3_OTP_CON16		0x39a

#define EFUSE_V4_TOP_CKPDN_CON1		0x10f
#define EFUSE_V4_TOP_CKHWEN_CON0	0x126
#define EFUSE_V4_OTP_CLK_CON0		0x38a
#define EFUSE_V4_OTP_IF_CON0		0x38b
#define EFUSE_V4_OTP_CON0		0x396
#define EFUSE_V4_OTP_CON1		0x397
#define EFUSE_V4_OTP_CON8		0x39e
#define EFUSE_V4_OTP_CON11		0x3a1

#define RG_EFUSE_CK_PDN_HWEN_MASK	BIT(2)
#define RG_EFUSE_CK_PDN_MASK		BIT(4)
#define RG_OTP_RD_BUSY_MASK		BIT(0)
#define RG_OTP_OSC_CK_EN_MASK		0x3

#define SET_OFFSET			0x1
#define CLR_OFFSET			0x2

#define EFUSE_POLL_TIMEOUT_US		30000
#define EFUSE_TRIG_DELAY_US		40
#define EFUSE_POLL_DELAY_US		50
#define EFUSE_READ_DELAY_US		30

struct efuse_reg {
	unsigned int ck_pdn;
	unsigned int ck_pdn_mask;
	unsigned int ck_pdn_hwen;
	unsigned int ck_pdn_hwen_mask;
	unsigned int otp_osc_ck_en;
	unsigned int otp_pa;
	unsigned int otp_rd_trig;
	unsigned int otp_rd_sw;
	unsigned int otp_rd_mode;
	unsigned int otp_dout_sw;
	unsigned int otp_rd_busy;
};

static const struct efuse_reg reg_v0 = {
	.ck_pdn = EFUSE_V0_TOP_CKPDN_CON0,
	.ck_pdn_hwen = EFUSE_V0_TOP_CKHWEN_CON0,
	.otp_pa = EFUSE_V0_OTP_CON0,
	.otp_rd_trig = EFUSE_V0_OTP_CON8,
	.otp_rd_sw = EFUSE_V0_OTP_CON11,
	.otp_dout_sw = EFUSE_V0_OTP_CON12,
	.otp_rd_busy = EFUSE_V0_OTP_CON13,
};

static const struct efuse_reg reg_v1 = {
	.ck_pdn = EFUSE_V1_TOP_CKPDN_CON0,
	.ck_pdn_mask = RG_EFUSE_CK_PDN_MASK,
	.ck_pdn_hwen = EFUSE_V1_TOP_CKHWEN_CON0,
	.ck_pdn_hwen_mask = RG_EFUSE_CK_PDN_HWEN_MASK,
	.otp_pa = EFUSE_V1_OTP_CON0,
	.otp_rd_trig = EFUSE_V1_OTP_CON8,
	.otp_rd_sw = EFUSE_V1_OTP_CON11,
	.otp_dout_sw = EFUSE_V1_OTP_CON12,
	.otp_rd_busy = EFUSE_V1_OTP_CON13,
};

static const struct efuse_reg reg_v2 = {
	.ck_pdn = EFUSE_V2_TOP_CKPDN_CON1,
	.ck_pdn_mask = RG_EFUSE_CK_PDN_MASK,
	.ck_pdn_hwen = EFUSE_V2_TOP_CKHWEN_CON0,
	.ck_pdn_hwen_mask = RG_EFUSE_CK_PDN_HWEN_MASK,
	.otp_osc_ck_en = EFUSE_V2_OTP_CLK_CON0,
	.otp_pa = EFUSE_V2_OTP_CON0,
	.otp_rd_trig = EFUSE_V2_OTP_CON8,
	.otp_rd_sw = EFUSE_V2_OTP_CON11,
	.otp_dout_sw = EFUSE_V2_OTP_CON12_L,
	.otp_rd_busy = EFUSE_V2_OTP_CON13,
};

static const struct efuse_reg reg_v3 = {
	.ck_pdn = EFUSE_V3_TOP_CKPDN_CON1,
	.ck_pdn_mask = RG_EFUSE_CK_PDN_MASK,
	.ck_pdn_hwen = EFUSE_V3_TOP_CKHWEN_CON0,
	.ck_pdn_hwen_mask = BIT(0),
	.otp_pa = EFUSE_V3_OTP_CON0,
	.otp_rd_trig = EFUSE_V3_OTP_CON10,
	.otp_rd_sw = EFUSE_V3_OTP_CON13,
	.otp_dout_sw = EFUSE_V3_OTP_CON14,
	.otp_rd_busy = EFUSE_V3_OTP_CON16,
};

static const struct efuse_reg reg_v4 = {
	.ck_pdn = EFUSE_V4_TOP_CKPDN_CON1,
	.ck_pdn_mask = RG_EFUSE_CK_PDN_MASK,
	.ck_pdn_hwen = EFUSE_V4_TOP_CKHWEN_CON0,
	.ck_pdn_hwen_mask = RG_EFUSE_CK_PDN_HWEN_MASK,
	.otp_pa = EFUSE_V4_OTP_IF_CON0,
	.otp_rd_trig = EFUSE_V4_OTP_CON1,
	.otp_rd_mode = EFUSE_V4_OTP_CON0,
	.otp_dout_sw = EFUSE_V4_OTP_CON8,
	.otp_rd_busy = EFUSE_V4_OTP_CON11,
};

struct efuse_chip_data {
	unsigned int reg_num;
	unsigned int ctrl_reg_width;
	const struct efuse_reg *reg;
	unsigned int key_reg_num;
	unsigned int key_reg_val;
	unsigned int efuse_reg_width;
	unsigned int efuse_reg_read_width;
};

struct mt635x_efuse {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock;
	const struct efuse_chip_data *data;
	unsigned int trig_sta;
};

static int mt635x_efuse_poll_busy(struct mt635x_efuse *efuse)
{
	unsigned int val = 0;
	int ret;

	udelay(EFUSE_POLL_DELAY_US);
	ret = regmap_read_poll_timeout(efuse->regmap,
				       efuse->data->reg->otp_rd_busy,
				       val, !(val & RG_OTP_RD_BUSY_MASK),
				       EFUSE_POLL_DELAY_US,
				       EFUSE_POLL_TIMEOUT_US);
	if (ret)
		dev_err(efuse->dev, "timeout waiting for efuse ready\n");

	return ret;
}

static int mt635x_efuse_read(void *context, unsigned int offset,
			     void *_val, size_t bytes)
{
	struct mt635x_efuse *efuse = context;
	const struct efuse_chip_data *data = efuse->data;
	const struct efuse_reg *reg = data->reg;
	unsigned int offset_end = offset + bytes / data->efuse_reg_read_width;
	unsigned int buf = 0;
	__le16 key_val;
	u16 *val = _val;
	int ret;

	mutex_lock(&efuse->lock);

	if (data->key_reg_num) {
		key_val = cpu_to_le16(data->key_reg_val);
		regmap_bulk_write(efuse->regmap, data->key_reg_num, &key_val, 2);
	}

	ret = regmap_write(efuse->regmap,
			   reg->ck_pdn_hwen + data->ctrl_reg_width * CLR_OFFSET,
			   reg->ck_pdn_hwen_mask);
	if (ret)
		goto unlock_efuse;

	ret = regmap_write(efuse->regmap,
			   reg->ck_pdn + data->ctrl_reg_width * CLR_OFFSET,
			   reg->ck_pdn_mask);
	if (ret)
		goto disable_efuse;

	if (reg->otp_osc_ck_en) {
		ret = regmap_write(efuse->regmap, reg->otp_osc_ck_en,
				   RG_OTP_OSC_CK_EN_MASK);
		if (ret)
			goto disable_efuse;
	}

	if (reg->otp_rd_mode)
		ret = regmap_write(efuse->regmap, reg->otp_rd_mode, 2);
	else
		ret = regmap_write(efuse->regmap, reg->otp_rd_sw, 1);
	if (ret)
		goto disable_efuse;

	while (offset < offset_end) {
		ret = regmap_write(efuse->regmap, reg->otp_pa, offset);
		if (ret)
			goto disable_efuse;

		efuse->trig_sta = efuse->trig_sta ? 0 : 1;
		udelay(EFUSE_TRIG_DELAY_US);
		ret = regmap_write(efuse->regmap, reg->otp_rd_trig,
				   efuse->trig_sta);
		if (ret) {
			efuse->trig_sta = efuse->trig_sta ? 0 : 1;
			goto disable_efuse;
		}

		ret = mt635x_efuse_poll_busy(efuse);
		if (ret)
			goto disable_efuse;

		udelay(EFUSE_READ_DELAY_US);
		if (data->ctrl_reg_width == data->efuse_reg_width) {
			ret = regmap_read(efuse->regmap, reg->otp_dout_sw, &buf);
		} else {
			__le16 raw = 0;

			ret = regmap_bulk_read(efuse->regmap, reg->otp_dout_sw,
					       &raw, data->efuse_reg_width);
			buf = le16_to_cpu(raw);
		}
		if (ret)
			goto disable_efuse;

		dev_dbg(efuse->dev, "EFUSE[0x%x]=0x%x\n", offset, buf);
		*val++ = (u16)buf;
		offset += data->efuse_reg_width / data->efuse_reg_read_width;
	}

disable_efuse:
	if (reg->otp_rd_mode)
		regmap_write(efuse->regmap, reg->otp_rd_mode, 0);
	else
		regmap_write(efuse->regmap, reg->otp_rd_sw, 0);

	regmap_write(efuse->regmap,
		     reg->ck_pdn_hwen + data->ctrl_reg_width * SET_OFFSET,
		     reg->ck_pdn_hwen_mask);
	regmap_write(efuse->regmap,
		     reg->ck_pdn + data->ctrl_reg_width * SET_OFFSET,
		     reg->ck_pdn_mask);
	if (reg->otp_osc_ck_en)
		regmap_write(efuse->regmap, reg->otp_osc_ck_en, 0);

unlock_efuse:
	if (data->key_reg_num) {
		key_val = 0;
		regmap_bulk_write(efuse->regmap, data->key_reg_num, &key_val, 2);
	}

	mutex_unlock(&efuse->lock);
	return ret;
}

static int mt635x_efuse_probe(struct platform_device *pdev)
{
	struct nvmem_config econfig = { };
	struct nvmem_device *nvmem;
	struct mt635x_efuse *efuse;
	struct mt6397_chip *chip;
	int ret;

	efuse = devm_kzalloc(&pdev->dev, sizeof(*efuse), GFP_KERNEL);
	if (!efuse)
		return -ENOMEM;

	efuse->regmap = dev_get_regmap(pdev->dev.parent, NULL);
	if (!efuse->regmap) {
		chip = dev_get_drvdata(pdev->dev.parent);
		if (!chip || !chip->regmap)
			return dev_err_probe(&pdev->dev, -ENODEV,
					     "failed to get efuse regmap\n");
		efuse->regmap = chip->regmap;
	}

	efuse->data = device_get_match_data(&pdev->dev);
	if (!efuse->data)
		return -ENODEV;

	ret = regmap_read(efuse->regmap, efuse->data->reg->otp_rd_trig,
			  &efuse->trig_sta);
	if (ret)
		return ret;

	ret = devm_mutex_init(&pdev->dev, &efuse->lock);
	if (ret)
		return ret;

	efuse->dev = &pdev->dev;
	platform_set_drvdata(pdev, efuse);

	econfig.stride = efuse->data->efuse_reg_width / efuse->data->efuse_reg_read_width;
	econfig.word_size = efuse->data->efuse_reg_width;
	econfig.read_only = true;
	econfig.name = dev_name(&pdev->dev);
	econfig.id = NVMEM_DEVID_NONE;
	econfig.size = efuse->data->reg_num * efuse->data->efuse_reg_width;
	econfig.reg_read = mt635x_efuse_read;
	econfig.priv = efuse;
	econfig.dev = &pdev->dev;
	econfig.add_legacy_fixed_of_cells = true;

	nvmem = devm_nvmem_register(&pdev->dev, &econfig);
	if (IS_ERR(nvmem))
		return dev_err_probe(&pdev->dev, PTR_ERR(nvmem),
				     "failed to register nvmem\n");

	return 0;
}

static const struct efuse_chip_data mt6357_efuse_data = {
	.reg_num = 128,
	.ctrl_reg_width = 0x2,
	.reg = &reg_v0,
	.efuse_reg_width = 0x2,
	.efuse_reg_read_width = 0x1,
};

static const struct efuse_chip_data mt6359p_efuse_data = {
	.reg_num = 128,
	.ctrl_reg_width = 0x2,
	.reg = &reg_v1,
	.efuse_reg_width = 0x2,
	.efuse_reg_read_width = 0x1,
};

static const struct efuse_chip_data mt6363_efuse_data = {
	.reg_num = 128,
	.ctrl_reg_width = 0x1,
	.reg = &reg_v2,
	.efuse_reg_width = 0x2,
	.efuse_reg_read_width = 0x1,
};

static const struct efuse_chip_data mt6368_efuse_data = {
	.reg_num = 128,
	.ctrl_reg_width = 0x1,
	.reg = &reg_v2,
	.key_reg_num = 0x39e,
	.key_reg_val = 0x9c97,
	.efuse_reg_width = 0x2,
	.efuse_reg_read_width = 0x1,
};

static const struct efuse_chip_data mt6377_efuse_data = {
	.reg_num = 128,
	.ctrl_reg_width = 0x1,
	.reg = &reg_v3,
	.efuse_reg_width = 0x2,
	.efuse_reg_read_width = 0x1,
};

static const struct efuse_chip_data mt6661_efuse_data = {
	.reg_num = 128,
	.ctrl_reg_width = 0x1,
	.reg = &reg_v4,
	.efuse_reg_width = 0x2,
	.efuse_reg_read_width = 0x2,
};

static const struct of_device_id mt635x_efuse_of_match[] = {
	{ .compatible = "mediatek,mt6357-efuse", .data = &mt6357_efuse_data },
	{ .compatible = "mediatek,mt6358-efuse", .data = &mt6359p_efuse_data },
	{ .compatible = "mediatek,mt6359p-efuse", .data = &mt6359p_efuse_data },
	{ .compatible = "mediatek,mt6363-efuse", .data = &mt6363_efuse_data },
	{ .compatible = "mediatek,mt6368-efuse", .data = &mt6368_efuse_data },
	{ .compatible = "mediatek,mt6373-efuse", .data = &mt6363_efuse_data },
	{ .compatible = "mediatek,mt6377-efuse", .data = &mt6377_efuse_data },
	{ .compatible = "mediatek,mt6661-3-efuse", .data = &mt6661_efuse_data },
	{ .compatible = "mediatek,mt6661-4-efuse", .data = &mt6661_efuse_data },
	{ .compatible = "mediatek,mt6661-5-efuse", .data = &mt6661_efuse_data },
	{ .compatible = "mediatek,mt6661-6-efuse", .data = &mt6661_efuse_data },
	{ }
};
MODULE_DEVICE_TABLE(of, mt635x_efuse_of_match);

static struct platform_driver mt635x_efuse_driver = {
	.probe = mt635x_efuse_probe,
	.driver = {
		.name = "mt635x-efuse",
		.of_match_table = mt635x_efuse_of_match,
	},
};
module_platform_driver(mt635x_efuse_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Jeter Chen <Jeter.Chen@mediatek.com>");
MODULE_DESCRIPTION("MediaTek MT635x PMIC eFuse driver");
