// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Owen Chen <owen.chen@mediatek.com>
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <dt-bindings/clock/mt6789-clk.h>

#include "clk-gate.h"
#include "clk-mtk.h"

static const struct mtk_gate_regs imp_iic_wrap_cg_regs = {
	.set_ofs = 0xe08,
	.clr_ofs = 0xe04,
	.sta_ofs = 0xe00,
};

#define GATE_IMP_IIC_WRAP(_id, _name, _parent, _shift)			\
	GATE_MTK_FLAGS(_id, _name, _parent, &imp_iic_wrap_cg_regs,	\
		       _shift, &mtk_clk_gate_ops_setclr,		\
		       CLK_OPS_PARENT_ENABLE)

static const struct mtk_gate impc_clks[] = {
	GATE_IMP_IIC_WRAP(CLK_IMPC_AP_CLOCK_I2C3, "impc_ap_clock_i2c3", "i2c_pseudo_ck", 0),
	GATE_IMP_IIC_WRAP(CLK_IMPC_AP_CLOCK_I2C5, "impc_ap_clock_i2c5", "i2c_pseudo_ck", 1),
	GATE_IMP_IIC_WRAP(CLK_IMPC_AP_CLOCK_I2C6, "impc_ap_clock_i2c6", "i2c_pseudo_ck", 2),
};

static const struct mtk_gate impen_clks[] = {
	GATE_IMP_IIC_WRAP(CLK_IMPEN_AP_CLOCK_I2C2, "impen_ap_clock_i2c2", "i2c_pseudo_ck", 0),
	GATE_IMP_IIC_WRAP(CLK_IMPEN_AP_CLOCK_I2C4, "impen_ap_clock_i2c4", "i2c_pseudo_ck", 1),
	GATE_IMP_IIC_WRAP(CLK_IMPEN_AP_CLOCK_I2C8, "impen_ap_clock_i2c8", "i2c_pseudo_ck", 2),
	GATE_IMP_IIC_WRAP(CLK_IMPEN_AP_CLOCK_I2C9, "impen_ap_clock_i2c9", "i2c_pseudo_ck", 3),
};

static const struct mtk_gate impn_clks[] = {
	GATE_IMP_IIC_WRAP(CLK_IMPN_AP_CLOCK_I2C7, "impn_ap_clock_i2c7", "i2c_pseudo_ck", 0),
};

static const struct mtk_gate impw_clks[] = {
	GATE_IMP_IIC_WRAP(CLK_IMPW_AP_CLOCK_I2C0, "impw_ap_clock_i2c0", "i2c_pseudo_ck", 0),
	GATE_IMP_IIC_WRAP(CLK_IMPW_AP_CLOCK_I2C1, "impw_ap_clock_i2c1", "i2c_pseudo_ck", 1),
};

static const struct mtk_clk_desc impc_desc = {
	.clks = impc_clks,
	.num_clks = ARRAY_SIZE(impc_clks),
};

static const struct mtk_clk_desc impen_desc = {
	.clks = impen_clks,
	.num_clks = ARRAY_SIZE(impen_clks),
};

static const struct mtk_clk_desc impn_desc = {
	.clks = impn_clks,
	.num_clks = ARRAY_SIZE(impn_clks),
};

static const struct mtk_clk_desc impw_desc = {
	.clks = impw_clks,
	.num_clks = ARRAY_SIZE(impw_clks),
};

static const struct of_device_id of_match_clk_mt6789_imp_iic_wrap[] = {
	{ .compatible = "mediatek,mt6789-imp_iic_wrap_c", .data = &impc_desc },
	{ .compatible = "mediatek,mt6789-imp_iic_wrap_en", .data = &impen_desc },
	{ .compatible = "mediatek,mt6789-imp_iic_wrap_n", .data = &impn_desc },
	{ .compatible = "mediatek,mt6789-imp_iic_wrap_w", .data = &impw_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6789_imp_iic_wrap);

static struct platform_driver clk_mt6789_imp_iic_wrap_drv = {
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
	.driver = {
		.name = "clk-mt6789-imp_iic_wrap",
		.of_match_table = of_match_clk_mt6789_imp_iic_wrap,
	},
};
module_platform_driver(clk_mt6789_imp_iic_wrap_drv);

MODULE_DESCRIPTION("MediaTek MT6789 imp_iic_wrap clocks driver");
MODULE_LICENSE("GPL");
