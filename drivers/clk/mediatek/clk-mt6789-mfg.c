// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Owen Chen <owen.chen@mediatek.com>
 */

#include <dt-bindings/clock/mt6789-clk.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/io.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/overflow.h>
#include <linux/platform_device.h>

#define MFG_CG_SET			0x04
#define MFG_CG_CLR			0x08
#define  MFG_CG_BG3D			BIT(0)
#define MFG_ASYNC_CON			0x20
#define  MFG_ASYNC_CON_CG		GENMASK(25, 22)
#define MFG_ASYNC_CON_1			0x24
#define  MFG_ASYNC_CON_1_FAXI_EN	BIT(0)
#define MFG_GLOBAL_CON			0xb0
#define  MFG_GLOBAL_CON_FREE_RUN	GENMASK(10, 8)
#define  MFG_GLOBAL_CON_PWR_CG_FREE_RUN	BIT(19)
#define MFG_QCHANNEL_CON		0xb4
#define  MFG_QCHANNEL_EN		BIT(4)
#define MFG_I2M_PROTECTOR_CFG_00	0xf60
#define  MFG_I2M_GPM_EN			BIT(0)

struct mt6789_mfg_clk {
	struct clk_hw hw;
	void __iomem *base;
};

static void mt6789_mfg_rmw(void __iomem *reg, u32 clr, u32 set)
{
	writel((readl(reg) & ~clr) | set, reg);
}

static int mt6789_mfg_bg3d_enable(struct clk_hw *hw)
{
	struct mt6789_mfg_clk *mfg = container_of(hw, struct mt6789_mfg_clk, hw);
	void __iomem *base = mfg->base;

	writel(MFG_CG_BG3D, base + MFG_CG_CLR);

	mt6789_mfg_rmw(base + MFG_ASYNC_CON, 0, MFG_ASYNC_CON_CG);
	mt6789_mfg_rmw(base + MFG_GLOBAL_CON, MFG_GLOBAL_CON_FREE_RUN,
		       MFG_GLOBAL_CON_PWR_CG_FREE_RUN);
	mt6789_mfg_rmw(base + MFG_QCHANNEL_CON, 0, MFG_QCHANNEL_EN);
	mt6789_mfg_rmw(base + MFG_ASYNC_CON_1, 0, MFG_ASYNC_CON_1_FAXI_EN);
	mt6789_mfg_rmw(base + MFG_I2M_PROTECTOR_CFG_00, 0, MFG_I2M_GPM_EN);

	return 0;
}

static void mt6789_mfg_bg3d_disable(struct clk_hw *hw)
{
	struct mt6789_mfg_clk *mfg = container_of(hw, struct mt6789_mfg_clk, hw);

	writel(MFG_CG_BG3D, mfg->base + MFG_CG_SET);
}

/* Omit is_enabled(): MFGCFG registers are only readable while MFG1 is powered */
static const struct clk_ops mt6789_mfg_bg3d_ops = {
	.enable = mt6789_mfg_bg3d_enable,
	.disable = mt6789_mfg_bg3d_disable,
};

static int clk_mt6789_mfg_probe(struct platform_device *pdev)
{
	static const struct clk_parent_data parent = { .name = "mfg_pll_ck" };
	struct clk_init_data init = {
		.name = "mfgcfg_bg3d",
		.ops = &mt6789_mfg_bg3d_ops,
		.parent_data = &parent,
		.num_parents = 1,
		.flags = CLK_SET_RATE_PARENT,
	};
	struct device *dev = &pdev->dev;
	struct clk_hw_onecell_data *clk_data;
	struct mt6789_mfg_clk *mfg;
	int ret;

	mfg = devm_kzalloc(dev, sizeof(*mfg), GFP_KERNEL);
	if (!mfg)
		return -ENOMEM;

	mfg->base = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(mfg->base))
		return PTR_ERR(mfg->base);

	mfg->hw.init = &init;
	ret = devm_clk_hw_register(dev, &mfg->hw);
	if (ret)
		return ret;

	clk_data = devm_kzalloc(dev, struct_size(clk_data, hws, CLK_MFGCFG_NR_CLK),
				GFP_KERNEL);
	if (!clk_data)
		return -ENOMEM;

	clk_data->num = CLK_MFGCFG_NR_CLK;
	clk_data->hws[CLK_MFGCFG_BG3D] = &mfg->hw;

	return devm_of_clk_add_hw_provider(dev, of_clk_hw_onecell_get, clk_data);
}

static const struct of_device_id of_match_clk_mt6789_mfg[] = {
	{ .compatible = "mediatek,mt6789-mfgcfg" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6789_mfg);

static struct platform_driver clk_mt6789_mfg_drv = {
	.probe = clk_mt6789_mfg_probe,
	.driver = {
		.name = "clk-mt6789-mfg",
		.of_match_table = of_match_clk_mt6789_mfg,
	},
};
module_platform_driver(clk_mt6789_mfg_drv);

MODULE_DESCRIPTION("MediaTek MT6789 mfgcfg clocks driver");
MODULE_LICENSE("GPL");
