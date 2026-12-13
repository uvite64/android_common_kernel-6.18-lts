// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Owen Chen <owen.chen@mediatek.com>
 */

#include <linux/clk-provider.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <dt-bindings/clock/mt6789-clk.h>

#include "clk-mtk.h"
#include "clk-pll.h"

#define AP_PLL_CON3		0x00c
#define APLL1_TUNER_CON0	0x040
#define APLL2_TUNER_CON0	0x044
#define ARMPLL_LL_CON0		0x208
#define ARMPLL_LL_CON1		0x20c
#define ARMPLL_LL_CON3		0x214
#define ARMPLL_BL0_CON0		0x218
#define ARMPLL_BL0_CON1		0x21c
#define ARMPLL_BL0_CON3		0x224
#define CCIPLL_CON0		0x258
#define CCIPLL_CON1		0x25c
#define CCIPLL_CON3		0x264
#define MFGPLL_CON0		0x268
#define MFGPLL_CON1		0x26c
#define MFGPLL_CON3		0x274
#define UNIVPLL_CON0		0x308
#define UNIVPLL_CON1		0x30c
#define UNIVPLL_CON3		0x314
#define APLL1_CON0		0x318
#define APLL1_CON1		0x31c
#define APLL1_CON2		0x320
#define APLL1_CON4		0x328
#define APLL2_CON0		0x32c
#define APLL2_CON1		0x330
#define APLL2_CON2		0x334
#define APLL2_CON4		0x33c
#define MAINPLL_CON0		0x340
#define MAINPLL_CON1		0x344
#define MAINPLL_CON3		0x34c
#define MSDCPLL_CON0		0x350
#define MSDCPLL_CON1		0x354
#define MSDCPLL_CON3		0x35c
#define MMPLL_CON0		0x360
#define MMPLL_CON1		0x364
#define MMPLL_CON3		0x36c
#define TVDPLL_CON0		0x380
#define TVDPLL_CON1		0x384
#define TVDPLL_CON3		0x38c
#define MPLL_CON0		0x390
#define MPLL_CON1		0x394
#define MPLL_CON3		0x39c
#define NPUPLL_CON0		0x3b4
#define NPUPLL_CON1		0x3b8
#define NPUPLL_CON3		0x3c0
#define USBPLL_CON0		0x3c4
#define USBPLL_CON2		0x3cc

#define MT6789_PLL_FMAX		(3800UL * MHZ)
#define MT6789_PLL_FMIN		(1500UL * MHZ)
#define MT6789_INTEGER_BITS	8

#define PLL_B(_id, _name, _reg, _en_reg, _en_mask, _pll_en_bit,		\
	      _pwr_reg, _flags, _rst_bar_mask, _pd_reg, _pd_shift,	\
	      _tuner_reg, _tuner_en_reg, _tuner_en_bit,			\
	      _pcw_reg, _pcw_shift, _pcwbits, _div_table) {		\
		.id = _id,						\
		.name = _name,						\
		.reg = _reg,						\
		.en_reg = _en_reg,					\
		.en_mask = _en_mask,					\
		.pll_en_bit = _pll_en_bit,				\
		.pwr_reg = _pwr_reg,					\
		.flags = _flags,					\
		.rst_bar_mask = _rst_bar_mask,				\
		.fmax = MT6789_PLL_FMAX,				\
		.fmin = MT6789_PLL_FMIN,				\
		.pd_reg = _pd_reg,					\
		.pd_shift = _pd_shift,					\
		.tuner_reg = _tuner_reg,				\
		.tuner_en_reg = _tuner_en_reg,				\
		.tuner_en_bit = _tuner_en_bit,				\
		.pcw_reg = _pcw_reg,					\
		.pcw_shift = _pcw_shift,				\
		.pcwbits = _pcwbits,					\
		.pcwibits = MT6789_INTEGER_BITS,			\
		.div_table = _div_table,				\
	}

#define PLL(_id, _name, _reg, _en_reg, _en_mask, _pll_en_bit,		\
	    _pwr_reg, _flags, _rst_bar_mask, _pd_reg, _pd_shift,	\
	    _tuner_reg, _tuner_en_reg, _tuner_en_bit,			\
	    _pcw_reg, _pcw_shift, _pcwbits)				\
	PLL_B(_id, _name, _reg, _en_reg, _en_mask, _pll_en_bit,		\
	      _pwr_reg, _flags, _rst_bar_mask, _pd_reg, _pd_shift,	\
	      _tuner_reg, _tuner_en_reg, _tuner_en_bit,			\
	      _pcw_reg, _pcw_shift, _pcwbits, NULL)

static const struct mtk_pll_div_table mfgpll_div_table[] = {
	{ .div = 0, .freq = 1900000000 },
	{ .div = 1, .freq = 1069000000 },
	{ .div = 2, .freq = 954000000 },
	{ .div = 3, .freq = 389000000 },
	{ .div = 4, .freq = 1 },
	{ /* sentinel */ }
};

static const struct mtk_pll_data plls[] = {
	PLL(CLK_APMIXED_ARMPLL_LL, "armpll_ll", ARMPLL_LL_CON0,
	    ARMPLL_LL_CON0, 0, 0, ARMPLL_LL_CON3, PLL_AO, BIT(0),
	    ARMPLL_LL_CON1, 24, 0, 0, 0, ARMPLL_LL_CON1, 0, 22),
	PLL(CLK_APMIXED_ARMPLL_BL0, "armpll_bl0", ARMPLL_BL0_CON0,
	    ARMPLL_BL0_CON0, 0, 0, ARMPLL_BL0_CON3, PLL_AO, BIT(0),
	    ARMPLL_BL0_CON1, 24, 0, 0, 0, ARMPLL_BL0_CON1, 0, 22),
	PLL(CLK_APMIXED_CCIPLL, "ccipll", CCIPLL_CON0,
	    CCIPLL_CON0, 0, 0, CCIPLL_CON3, PLL_AO, BIT(0),
	    CCIPLL_CON1, 24, 0, 0, 0, CCIPLL_CON1, 0, 22),
	PLL(CLK_APMIXED_MPLL, "mpll", MPLL_CON0,
	    MPLL_CON0, 0, 0, MPLL_CON3, PLL_AO, BIT(0),
	    MPLL_CON1, 24, 0, 0, 0, MPLL_CON1, 0, 22),
	PLL(CLK_APMIXED_MAINPLL, "mainpll", MAINPLL_CON0,
	    MAINPLL_CON0, 0xff000000, 0, MAINPLL_CON3, HAVE_RST_BAR | PLL_AO,
	    BIT(23), MAINPLL_CON1, 24, 0, 0, 0, MAINPLL_CON1, 0, 22),
	PLL(CLK_APMIXED_UNIVPLL, "univpll", UNIVPLL_CON0,
	    UNIVPLL_CON0, 0xff000000, 0, UNIVPLL_CON3, HAVE_RST_BAR,
	    BIT(23), UNIVPLL_CON1, 24, 0, 0, 0, UNIVPLL_CON1, 0, 22),
	PLL(CLK_APMIXED_MSDCPLL, "msdcpll", MSDCPLL_CON0,
	    MSDCPLL_CON0, 0, 0, MSDCPLL_CON3, 0, BIT(0),
	    MSDCPLL_CON1, 24, 0, 0, 0, MSDCPLL_CON1, 0, 22),
	PLL(CLK_APMIXED_MMPLL, "mmpll", MMPLL_CON0,
	    MMPLL_CON0, 0xff000000, 0, MMPLL_CON3, HAVE_RST_BAR,
	    BIT(23), MMPLL_CON1, 24, 0, 0, 0, MMPLL_CON1, 0, 22),
	PLL(CLK_APMIXED_NPUPLL, "npupll", NPUPLL_CON0,
	    NPUPLL_CON0, 0xff000000, 0, NPUPLL_CON3, 0, BIT(0),
	    NPUPLL_CON1, 24, 0, 0, 0, NPUPLL_CON1, 0, 22),
	PLL_B(CLK_APMIXED_MFGPLL, "mfgpll", MFGPLL_CON0,
	      MFGPLL_CON0, 0, 0, MFGPLL_CON3, 0, BIT(0),
	      MFGPLL_CON1, 24, 0, 0, 0, MFGPLL_CON1, 0, 22, mfgpll_div_table),
	PLL(CLK_APMIXED_TVDPLL, "tvdpll", TVDPLL_CON0,
	    TVDPLL_CON0, 0, 0, TVDPLL_CON3, 0, BIT(0),
	    TVDPLL_CON1, 24, 0, 0, 0, TVDPLL_CON1, 0, 22),
	PLL(CLK_APMIXED_APLL1, "apll1", APLL1_CON0,
	    APLL1_CON0, 0, 0, APLL1_CON4, 0, BIT(0),
	    APLL1_CON1, 24, APLL1_TUNER_CON0, AP_PLL_CON3, 0,
	    APLL1_CON2, 0, 32),
	PLL(CLK_APMIXED_APLL2, "apll2", APLL2_CON0,
	    APLL2_CON0, 0, 0, APLL2_CON4, 0, BIT(0),
	    APLL2_CON1, 24, APLL2_TUNER_CON0, AP_PLL_CON3, 5,
	    APLL2_CON2, 0, 32),
	PLL(CLK_APMIXED_USBPLL, "usbpll", USBPLL_CON0,
	    USBPLL_CON2, 0, 2, USBPLL_CON2, HAVE_RST_BAR, BIT(23),
	    USBPLL_CON0, 24, 0, 0, 0, USBPLL_CON0, 0, 22),
};

static int clk_mt6789_apmixed_probe(struct platform_device *pdev)
{
	struct clk_hw_onecell_data *clk_data;
	struct device_node *node = pdev->dev.of_node;
	int r;

	clk_data = mtk_alloc_clk_data(CLK_APMIXED_NR_CLK);
	if (!clk_data)
		return -ENOMEM;

	r = mtk_clk_register_plls(&pdev->dev, plls, ARRAY_SIZE(plls), clk_data);
	if (r)
		goto free_apmixed_data;

	r = of_clk_add_hw_provider(node, of_clk_hw_onecell_get, clk_data);
	if (r)
		goto unregister_plls;

	platform_set_drvdata(pdev, clk_data);

	return 0;

unregister_plls:
	mtk_clk_unregister_plls(plls, ARRAY_SIZE(plls), clk_data);
free_apmixed_data:
	mtk_free_clk_data(clk_data);
	return r;
}

static void clk_mt6789_apmixed_remove(struct platform_device *pdev)
{
	struct device_node *node = pdev->dev.of_node;
	struct clk_hw_onecell_data *clk_data = platform_get_drvdata(pdev);

	of_clk_del_provider(node);
	mtk_clk_unregister_plls(plls, ARRAY_SIZE(plls), clk_data);
	mtk_free_clk_data(clk_data);
}

static const struct of_device_id of_match_clk_mt6789_apmixed[] = {
	{ .compatible = "mediatek,mt6789-apmixedsys" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6789_apmixed);

static struct platform_driver clk_mt6789_apmixed_drv = {
	.probe = clk_mt6789_apmixed_probe,
	.remove = clk_mt6789_apmixed_remove,
	.driver = {
		.name = "clk-mt6789-apmixed",
		.of_match_table = of_match_clk_mt6789_apmixed,
	},
};
module_platform_driver(clk_mt6789_apmixed_drv);

MODULE_DESCRIPTION("MediaTek MT6789 apmixedsys clocks driver");
MODULE_LICENSE("GPL");
