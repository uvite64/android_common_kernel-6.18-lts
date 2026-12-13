/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Copyright (c) 2022 MediaTek Inc.
 * Author: Owen Chen <owen.chen@mediatek.com>
 */

#ifndef __SOC_MEDIATEK_MT6789_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6789_PM_DOMAINS_H

#include "mtk-pm-domains.h"
#include <dt-bindings/power/mt6789-power.h>

#define MT6789_TOP_AXI_PROT_EN_MD		BIT(7)
#define MT6789_TOP_AXI_PROT_EN_INFRA_VDNR_MD	(BIT(0) | BIT(10) | BIT(15))
#define MT6789_TOP_AXI_PROT_EN_CONN		(BIT(13) | BIT(18))
#define MT6789_TOP_AXI_PROT_EN_CONN_2ND		BIT(14)
#define MT6789_TOP_AXI_PROT_EN_1_CONN		BIT(10)
#define MT6789_TOP_AXI_PROT_EN_1_MFG1		BIT(21)
#define MT6789_TOP_AXI_PROT_EN_2_MFG1		(BIT(5) | BIT(6))
#define MT6789_TOP_AXI_PROT_EN_MFG1		(BIT(21) | BIT(22))
#define MT6789_TOP_AXI_PROT_EN_2_MFG1_2ND	BIT(7)
#define MT6789_TOP_AXI_PROT_EN_MM_2_ISP		BIT(8)
#define MT6789_TOP_AXI_PROT_EN_MM_2_ISP_2ND	BIT(9)
#define MT6789_TOP_AXI_PROT_EN_MM_IPE		BIT(16)
#define MT6789_TOP_AXI_PROT_EN_MM_IPE_2ND	BIT(17)
#define MT6789_TOP_AXI_PROT_EN_MM_VDEC		BIT(24)
#define MT6789_TOP_AXI_PROT_EN_MM_VDEC_2ND	BIT(25)
#define MT6789_TOP_AXI_PROT_EN_MM_VENC		BIT(26)
#define MT6789_TOP_AXI_PROT_EN_MM_VENC_2ND	BIT(27)
#define MT6789_TOP_AXI_PROT_EN_MM_DISP		(BIT(10) | BIT(12))
#define MT6789_TOP_AXI_PROT_EN_DISP		(BIT(6) | BIT(23))
#define MT6789_TOP_AXI_PROT_EN_2_AUDIO		BIT(4)
#define MT6789_TOP_AXI_PROT_EN_MM_CAM		(BIT(0) | BIT(2))
#define MT6789_TOP_AXI_PROT_EN_MM_CAM_2ND	(BIT(1) | BIT(3))

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6789[] = {
	BUS_PROT_BLOCK_INFRA
};

static const struct scpsys_domain_data scpsys_domain_data_mt6789[] = {
	[MT6789_POWER_DOMAIN_MD] = {
		.name = "md",
		.sta_mask = BIT(0),
		.ctl_offs = 0x300,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.ext_buck_iso_offs = 0x398,
		.ext_buck_iso_mask = 0x3,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MD,
					0x02a0, 0x02a4, 0x0228),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_INFRA_VDNR_MD,
					0x0b84, 0x0b88, 0x0b90),
		},
		.caps = MTK_SCPD_MODEM_PWRSEQ | MTK_SCPD_EXT_BUCK_ISO |
			MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = BIT(1),
		.ctl_offs = 0x304,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_CONN,
					0x02a0, 0x02a4, 0x0228),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_CONN_2ND,
					0x02a0, 0x02a4, 0x0228),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_1_CONN,
					0x02a8, 0x02ac, 0x0258),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_MFG0] = {
		.name = "mfg0",
		.sta_mask = BIT(2),
		.ctl_offs = 0x308,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF | MTK_SCPD_DOMAIN_SUPPLY,
	},
	[MT6789_POWER_DOMAIN_MFG1] = {
		.name = "mfg1",
		.sta_mask = BIT(3),
		.ctl_offs = 0x30c,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_1_MFG1,
					0x02a8, 0x02ac, 0x0258),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_2_MFG1,
					0x0714, 0x0718, 0x0724),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MFG1,
					0x02a0, 0x02a4, 0x0228),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_2_MFG1_2ND,
					0x0714, 0x0718, 0x0724),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_MFG2] = {
		.name = "mfg2",
		.sta_mask = BIT(4),
		.ctl_offs = 0x310,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_MFG3] = {
		.name = "mfg3",
		.sta_mask = BIT(5),
		.ctl_offs = 0x314,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6789_POWER_DOMAIN_ISP] = {
		.name = "isp",
		.sta_mask = BIT(13),
		.ctl_offs = 0x334,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_2_ISP,
					0x0dcc, 0x0dd0, 0x0dd8),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_2_ISP_2ND,
					0x0dcc, 0x0dd0, 0x0dd8),
		},
	},
	[MT6789_POWER_DOMAIN_IPE] = {
		.name = "ipe",
		.sta_mask = BIT(15),
		.ctl_offs = 0x33c,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_IPE,
					0x02d4, 0x02d8, 0x02ec),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_IPE_2ND,
					0x02d4, 0x02d8, 0x02ec),
		},
	},
	[MT6789_POWER_DOMAIN_VDEC] = {
		.name = "vdec",
		.sta_mask = BIT(16),
		.ctl_offs = 0x340,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_VDEC,
					0x02d4, 0x02d8, 0x02ec),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_VDEC_2ND,
					0x02d4, 0x02d8, 0x02ec),
		},
	},
	[MT6789_POWER_DOMAIN_VENC] = {
		.name = "venc",
		.sta_mask = BIT(18),
		.ctl_offs = 0x348,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_VENC,
					0x02d4, 0x02d8, 0x02ec),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_VENC_2ND,
					0x02d4, 0x02d8, 0x02ec),
		},
	},
	[MT6789_POWER_DOMAIN_DISP] = {
		.name = "disp",
		.sta_mask = BIT(21),
		.ctl_offs = 0x354,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_DISP,
					0x02d4, 0x02d8, 0x02ec),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_DISP,
					0x02a0, 0x02a4, 0x0228),
		},
	},
	[MT6789_POWER_DOMAIN_AUDIO] = {
		.name = "audio",
		.sta_mask = BIT(22),
		.ctl_offs = 0x358,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_2_AUDIO,
					0x0714, 0x0718, 0x0724),
		},
	},
	[MT6789_POWER_DOMAIN_CAM] = {
		.name = "cam",
		.sta_mask = BIT(23),
		.ctl_offs = 0x35c,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_CAM,
					0x02d4, 0x02d8, 0x02ec),
			BUS_PROT_WR_IGN(INFRA, MT6789_TOP_AXI_PROT_EN_MM_CAM_2ND,
					0x02d4, 0x02d8, 0x02ec),
		},
	},
	[MT6789_POWER_DOMAIN_CAM_RAWA] = {
		.name = "cam_rawa",
		.sta_mask = BIT(24),
		.ctl_offs = 0x360,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
	},
	[MT6789_POWER_DOMAIN_CAM_RAWB] = {
		.name = "cam_rawb",
		.sta_mask = BIT(25),
		.ctl_offs = 0x364,
		.pwr_sta_offs = 0x16c,
		.pwr_sta2nd_offs = 0x170,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
	},
};

static const struct scpsys_soc_data mt6789_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6789,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6789),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6789,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6789),
};

#endif /* __SOC_MEDIATEK_MT6789_PM_DOMAINS_H */
