/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MIPI TX D-PHY submodes, passed by mtk_dsi with
 * phy_set_mode_ext(phy, PHY_MODE_MIPI_DPHY, submode) around ULPS exit and
 * entry on PHYs that keep their lanes isolated while powered down.
 */

#ifndef __PHY_MTK_MIPI_DSI_H
#define __PHY_MTK_MIPI_DSI_H

enum mtk_mipi_dphy_submode {
	/* Normal operation, nothing to sequence */
	MTK_MIPI_DPHY_SUBMODE_NONE,
	/* Before ULPS exit: drive LP on the isolated lanes */
	MTK_MIPI_DPHY_SUBMODE_LPTX_PRE_OE,
	/* Right before SLEEPOUT_START: hand the lanes to the DSI controller */
	MTK_MIPI_DPHY_SUBMODE_LANES_TO_DSI,
	/* After ULPS entry: take the lanes back and isolate them */
	MTK_MIPI_DPHY_SUBMODE_LANES_ISOLATE,
};

#endif
