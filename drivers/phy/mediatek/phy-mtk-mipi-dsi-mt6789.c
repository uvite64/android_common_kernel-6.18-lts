// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6789 MIPI TX D-PHY
 *
 * The register map is the MT8183 one, but the power sequence is not: the
 * values and order below are those of mtk_mipi_tx_pll_prepare_mt6789() and
 * mtk_mipi_tx_pll_unprepare_mt6789() in the stock itel RS4 mediatek-drm.ko.
 */

#include <linux/array_size.h>
#include <linux/bits.h>
#include <linux/phy/phy-mtk-mipi-dsi.h>

#include "phy-mtk-io.h"
#include "phy-mtk-mipi-dsi.h"

#define MIPITX_LANE_CON		0x000c
#define  MIPITX_LANE_CON_ON		0x3fff0080
#define  MIPITX_LANE_CON_BG_ON		0x3fff0180
#define  MIPITX_LANE_CON_OFF		0x3fff0100
#define MIPITX_PRESERVED	0x0014
#define MIPITX_PLL_PWR		0x0028
#define  AD_DSI_PLL_SDM_PWR_ON		BIT(0)
#define  AD_DSI_PLL_SDM_ISO_EN		BIT(1)
#define MIPITX_PLL_CON0		0x002c
#define MIPITX_PLL_CON1		0x0030
#define  RG_DSI_PLL_EN			BIT(4)
#define  RG_DSI_PLL_POSDIV		GENMASK(10, 8)
#define MIPITX_PLL_CON4		0x003c
#define  MIPITX_PLL_CON4_INIT		0x00ff12e0
#define MIPITX_SW_CTRL_CON4	0x0060
#define  MIPITX_SW_ANA_CK_EN		BIT(0)
#define MIPITX_CK_CKMODE_EN	0x0328
#define  DSI_CK_CKMODE_EN		BIT(0)

/* Per lane: SW_CTL_EN, then LPTX_PRE_OE 4 bytes later and its pair at +0x24 */
#define DSI_SW_CTL_EN		BIT(0)
#define DSI_SW_LPTX_PRE_OE	BIT(0)
#define LANE_PRE_OE(sw_ctl)	((sw_ctl) + 0x04)
#define LANE_PRE_OE_C(sw_ctl)	((sw_ctl) + 0x24)

static const u16 mt6789_lane_sw_ctl[] = {
	0x0144,	/* D2 */
	0x0244,	/* D0 */
	0x0344,	/* CK */
	0x0444,	/* D1 */
	0x0544,	/* D3 */
};

static void mt6789_lanes_isolate(void __iomem *base, bool isolate)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(mt6789_lane_sw_ctl); i++) {
		if (isolate)
			mtk_phy_set_bits(base + mt6789_lane_sw_ctl[i], DSI_SW_CTL_EN);
		else
			mtk_phy_clear_bits(base + mt6789_lane_sw_ctl[i], DSI_SW_CTL_EN);
	}
}

static void mt6789_lanes_pre_oe(void __iomem *base, bool enable)
{
	int i;

	for (i = 0; i < ARRAY_SIZE(mt6789_lane_sw_ctl); i++) {
		u32 reg = mt6789_lane_sw_ctl[i];

		if (enable) {
			mtk_phy_set_bits(base + LANE_PRE_OE(reg), DSI_SW_LPTX_PRE_OE);
			mtk_phy_set_bits(base + LANE_PRE_OE_C(reg), DSI_SW_LPTX_PRE_OE);
		} else {
			mtk_phy_clear_bits(base + LANE_PRE_OE(reg), DSI_SW_LPTX_PRE_OE);
			mtk_phy_clear_bits(base + LANE_PRE_OE_C(reg), DSI_SW_LPTX_PRE_OE);
		}
	}
}

static bool mt6789_lanes_isolated(void __iomem *base)
{
	return readl(base + mt6789_lane_sw_ctl[1]) & DSI_SW_CTL_EN;
}

static int mtk_mipi_tx_pll_prepare_mt6789(struct clk_hw *hw)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = mipi_tx->regs;
	unsigned int txdiv, posdiv;
	u64 pcw;

	/*
	 * LK leaves the PLL running for its boot logo. Reprogramming it under
	 * a live panel drops the link, so keep it, like the stock driver does
	 * ("mipitx already on").
	 */
	if (readl(base + MIPITX_PLL_CON1) & RG_DSI_PLL_EN) {
		dev_dbg(mipi_tx->dev, "PLL already on, keeping the LK setup\n");
		return 0;
	}

	if (mipi_tx->data_rate >= 2000000000) {
		txdiv = 1;
		posdiv = 0;
	} else if (mipi_tx->data_rate >= 1000000000) {
		txdiv = 2;
		posdiv = 1;
	} else if (mipi_tx->data_rate >= 500000000) {
		txdiv = 4;
		posdiv = 2;
	} else if (mipi_tx->data_rate > 250000000) {
		txdiv = 8;
		posdiv = 3;
	} else if (mipi_tx->data_rate >= 125000000) {
		txdiv = 16;
		posdiv = 4;
	} else {
		return -EINVAL;
	}

	writel(0, base + MIPITX_PRESERVED);
	writel(MIPITX_PLL_CON4_INIT, base + MIPITX_PLL_CON4);
	writel(MIPITX_LANE_CON_BG_ON, base + MIPITX_LANE_CON);
	usleep_range(500, 600);
	writel(MIPITX_LANE_CON_ON, base + MIPITX_LANE_CON);

	/* Lanes stay isolated until mtk_dsi takes them in ULPS exit */
	mt6789_lanes_isolate(base, true);

	mtk_phy_set_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_PWR_ON);
	usleep_range(30, 100);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_ISO_EN);

	pcw = div_u64(((u64)mipi_tx->data_rate * txdiv) << 24, 26000000);
	writel(pcw, base + MIPITX_PLL_CON0);
	mtk_phy_update_field(base + MIPITX_PLL_CON1, RG_DSI_PLL_POSDIV, posdiv);
	mtk_phy_set_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
	usleep_range(50, 100);

	mtk_phy_set_bits(base + MIPITX_SW_CTRL_CON4, MIPITX_SW_ANA_CK_EN);

	return 0;
}

static void mtk_mipi_tx_pll_unprepare_mt6789(struct clk_hw *hw)
{
	struct mtk_mipi_tx *mipi_tx = mtk_mipi_tx_from_clk_hw(hw);
	void __iomem *base = mipi_tx->regs;

	mtk_phy_clear_bits(base + MIPITX_PLL_CON1, RG_DSI_PLL_EN);
	mtk_phy_clear_bits(base + MIPITX_SW_CTRL_CON4, MIPITX_SW_ANA_CK_EN);

	mtk_phy_set_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_ISO_EN);
	mtk_phy_clear_bits(base + MIPITX_PLL_PWR, AD_DSI_PLL_SDM_PWR_ON);

	writel(MIPITX_LANE_CON_BG_ON, base + MIPITX_LANE_CON);
	writel(MIPITX_LANE_CON_OFF, base + MIPITX_LANE_CON);
}

static int mtk_mipi_tx_pll_determine_rate_mt6789(struct clk_hw *hw,
						 struct clk_rate_request *req)
{
	req->rate = clamp_val(req->rate, 125000000, 2500000000UL);

	return 0;
}

static const struct clk_ops mtk_mipi_tx_pll_ops_mt6789 = {
	.prepare = mtk_mipi_tx_pll_prepare_mt6789,
	.unprepare = mtk_mipi_tx_pll_unprepare_mt6789,
	.determine_rate = mtk_mipi_tx_pll_determine_rate_mt6789,
	.set_rate = mtk_mipi_tx_pll_set_rate,
	.recalc_rate = mtk_mipi_tx_pll_recalc_rate,
};

static void mtk_mipi_tx_power_on_signal_mt6789(struct phy *phy)
{
	struct mtk_mipi_tx *mipi_tx = phy_get_drvdata(phy);

	/*
	 * Only the clock lane mode here. Lanes released now would leave the
	 * DSI TX state machine stuck on the first command after a cold start;
	 * mtk_dsi hands them over through set_mode during ULPS exit.
	 */
	mtk_phy_set_bits(mipi_tx->regs + MIPITX_CK_CKMODE_EN, DSI_CK_CKMODE_EN);
}

static void mtk_mipi_tx_power_off_signal_mt6789(struct phy *phy)
{
	struct mtk_mipi_tx *mipi_tx = phy_get_drvdata(phy);

	mt6789_lanes_pre_oe(mipi_tx->regs, false);
	mt6789_lanes_isolate(mipi_tx->regs, true);
}

static int mtk_mipi_tx_set_mode_mt6789(struct phy *phy, enum phy_mode mode,
				       int submode)
{
	struct mtk_mipi_tx *mipi_tx = phy_get_drvdata(phy);
	void __iomem *base = mipi_tx->regs;

	if (mode != PHY_MODE_MIPI_DPHY)
		return -EINVAL;

	switch (submode) {
	case MTK_MIPI_DPHY_SUBMODE_LPTX_PRE_OE:
		/* Lanes LK handed over live already carry its PRE_OE setup */
		if (mt6789_lanes_isolated(base))
			mt6789_lanes_pre_oe(base, true);
		break;
	case MTK_MIPI_DPHY_SUBMODE_LANES_TO_DSI:
		mt6789_lanes_isolate(base, false);
		break;
	case MTK_MIPI_DPHY_SUBMODE_LANES_ISOLATE:
		mtk_mipi_tx_power_off_signal_mt6789(phy);
		break;
	default:
		break;
	}

	return 0;
}

const struct mtk_mipitx_data mt6789_mipitx_data = {
	.mipi_tx_clk_ops = &mtk_mipi_tx_pll_ops_mt6789,
	.mipi_tx_enable_signal = mtk_mipi_tx_power_on_signal_mt6789,
	.mipi_tx_disable_signal = mtk_mipi_tx_power_off_signal_mt6789,
	.mipi_tx_set_mode = mtk_mipi_tx_set_mode_mt6789,
};
