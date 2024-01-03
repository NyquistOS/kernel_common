/* SPDX-License-Identifier: GPL-2.0-only */

#ifndef __SOC_MEDIATEK_MT6765_PM_DOMAINS_H
#define __SOC_MEDIATEK_MT6765_PM_DOMAINS_H

#include "mtk-pm-domains.h"
#include <dt-bindings/power/mt6765-power.h>

/*
 * MT6765 power domain support
 */

#define MT6765_PWR_STATUS			0x0180
#define MT6765_PWR_STATUS_2ND			0x0184

#define MT6765_TOP_AXI_PROT_EN_CONN		BIT(13)
#define MT6765_TOP_AXI_PROT_EN_CONN_2		BIT(14)
#define MT6765_TOP_AXI_PROT_EN_DISP		GENMASK(11, 10)
#define MT6765_TOP_AXI_PROT_EN_DISP_2		GENMASK(2, 1)
#define MT6765_TOP_AXI_PROT_EN_MFG		BIT(25)
#define MT6765_TOP_AXI_PROT_EN_MFG_2		GENMASK(22, 21)
#define MT6765_TOP_AXI_PROT_EN_CAM		BIT(20)
#define MT6765_TOP_AXI_PROT_EN_1_CONN		BIT(18)
#define MT6765_TOP_AXI_PROT_EN_1_CONN_2		BIT(21)
#define MT6765_TOP_AXI_PROT_EN_1_DISP		GENMASK(20, 19)
#define MT6765_TOP_AXI_PROT_EN_1_DISP_2		GENMASK(17, 16)
#define MT6765_TOP_AXI_PROT_EN_1_ISP		BIT(20)
#define MT6765_TOP_AXI_PROT_EN_1_CAM		BIT(19)
#define MT6765_SMI_COMMON_SMI_CLAMP_ISP		BIT(2)
#define MT6765_SMI_COMMON_SMI_CLAMP_CAM		BIT(3)

static enum scpsys_bus_prot_block scpsys_bus_prot_blocks_mt6765[] = {
	BUS_PROT_BLOCK_INFRA, BUS_PROT_BLOCK_SMI
};

static const struct scpsys_domain_data scpsys_domain_data_mt6765[] = {
	[MT6765_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = PWR_STATUS_CONN,
		.ctl_offs = 0x032c,
		.pwr_sta_offs = MT6765_PWR_STATUS,
		.pwr_sta2nd_offs = MT6765_PWR_STATUS_2ND,
		.sram_pdn_bits = 0,
		.sram_pdn_ack_bits = 0,
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_CONN,
					MT8183_TOP_AXI_PROT_EN_SET,
					MT8183_TOP_AXI_PROT_EN_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_1_CONN,
					MT8183_TOP_AXI_PROT_EN_1_SET,
					MT8183_TOP_AXI_PROT_EN_1_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1_1),
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_CONN_2,
					MT8183_TOP_AXI_PROT_EN_SET,
					MT8183_TOP_AXI_PROT_EN_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_1_CONN_2,
					MT8183_TOP_AXI_PROT_EN_1_SET,
					MT8183_TOP_AXI_PROT_EN_1_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1_1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6765_POWER_DOMAIN_MM] = {
		.name = "mm",
		.sta_mask = PWR_STATUS_DISP,
		.ctl_offs = 0x030c,
		.pwr_sta_offs = MT6765_PWR_STATUS,
		.pwr_sta2nd_offs = MT6765_PWR_STATUS_2ND,
		.sram_pdn_bits = GENMASK(8, 8),
		.sram_pdn_ack_bits = GENMASK(12, 12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_1_DISP,
					MT8183_TOP_AXI_PROT_EN_1_SET,
					MT8183_TOP_AXI_PROT_EN_1_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1_1),
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_1_DISP_2,
					MT8183_TOP_AXI_PROT_EN_1_SET,
					MT8183_TOP_AXI_PROT_EN_1_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1_1),
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_DISP,
					MT8183_TOP_AXI_PROT_EN_SET,
					MT8183_TOP_AXI_PROT_EN_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_DISP_2,
					MT8183_TOP_AXI_PROT_EN_SET,
					MT8183_TOP_AXI_PROT_EN_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1),
		},
	},
	[MT6765_POWER_DOMAIN_MFG_ASYNC] = {
		.name = "mfg_async",
		.sta_mask = PWR_STATUS_MFG_ASYNC,
		.ctl_offs = 0x0334,
		.pwr_sta_offs = MT6765_PWR_STATUS,
		.pwr_sta2nd_offs = MT6765_PWR_STATUS_2ND,
		.sram_pdn_bits = 0,
		.sram_pdn_ack_bits = 0,
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6765_POWER_DOMAIN_ISP] = {
		.name = "isp",
		.sta_mask = PWR_STATUS_ISP,
		.ctl_offs = 0x0308,
		.pwr_sta_offs = MT6765_PWR_STATUS,
		.pwr_sta2nd_offs = MT6765_PWR_STATUS_2ND,
		.sram_pdn_bits = GENMASK(8, 8),
		.sram_pdn_ack_bits = GENMASK(12, 12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_1_ISP,
					MT8183_TOP_AXI_PROT_EN_1_SET,
					MT8183_TOP_AXI_PROT_EN_1_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1_1),
			BUS_PROT_WR_IGN(SMI,
					MT6765_SMI_COMMON_SMI_CLAMP_ISP,
					MT8183_SMI_COMMON_CLAMP_EN_SET,
					MT8183_SMI_COMMON_CLAMP_EN_CLR,
					MT8183_SMI_COMMON_CLAMP_EN),
		},
	},
	[MT6765_POWER_DOMAIN_MFG] = {
		.name = "mfg",
		.sta_mask = PWR_STATUS_MFG,
		.ctl_offs = 0x0338,
		.pwr_sta_offs = MT6765_PWR_STATUS,
		.pwr_sta2nd_offs = MT6765_PWR_STATUS_2ND,
		.sram_pdn_bits = GENMASK(8, 8),
		.sram_pdn_ack_bits = GENMASK(12, 12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_MFG,
					MT8183_TOP_AXI_PROT_EN_SET,
					MT8183_TOP_AXI_PROT_EN_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_MFG_2,
					MT8183_TOP_AXI_PROT_EN_SET,
					MT8183_TOP_AXI_PROT_EN_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1),
		},
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6765_POWER_DOMAIN_MFG_CORE0] = {
		.name = "mfg_core0",
		.sta_mask = BIT(7),
		.ctl_offs = 0x034c,
		.pwr_sta_offs = MT6765_PWR_STATUS,
		.pwr_sta2nd_offs = MT6765_PWR_STATUS_2ND,
		.sram_pdn_bits = GENMASK(8, 8),
		.sram_pdn_ack_bits = GENMASK(12, 12),
		.caps = MTK_SCPD_KEEP_DEFAULT_OFF,
	},
	[MT6765_POWER_DOMAIN_CAM] = {
		.name = "cam",
		.sta_mask = BIT(25),
		.ctl_offs = 0x0344,
		.pwr_sta_offs = MT6765_PWR_STATUS,
		.pwr_sta2nd_offs = MT6765_PWR_STATUS_2ND,
		.sram_pdn_bits = GENMASK(9, 8),
		.sram_pdn_ack_bits = GENMASK(13, 12),
		.bp_cfg = {
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_1_CAM,
					MT8183_TOP_AXI_PROT_EN_1_SET,
					MT8183_TOP_AXI_PROT_EN_1_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1_1),
			BUS_PROT_WR_IGN(INFRA,
					MT6765_TOP_AXI_PROT_EN_CAM,
					MT8183_TOP_AXI_PROT_EN_SET,
					MT8183_TOP_AXI_PROT_EN_CLR,
					MT8183_TOP_AXI_PROT_EN_STA1),
			BUS_PROT_WR_IGN(SMI,
					MT6765_SMI_COMMON_SMI_CLAMP_CAM,
					MT8183_SMI_COMMON_CLAMP_EN_SET,
					MT8183_SMI_COMMON_CLAMP_EN_CLR,
					MT8183_SMI_COMMON_CLAMP_EN),
		},
	},
	[MT6765_POWER_DOMAIN_VCODEC] = {
		.name = "vcodec",
		.sta_mask = BIT(26),
		.ctl_offs = 0x0300,
		.pwr_sta_offs = MT6765_PWR_STATUS,
		.pwr_sta2nd_offs = MT6765_PWR_STATUS_2ND,
		.sram_pdn_bits = GENMASK(8, 8),
		.sram_pdn_ack_bits = GENMASK(12, 12),
	},
};

static const struct scpsys_soc_data mt6765_scpsys_data = {
	.domains_data = scpsys_domain_data_mt6765,
	.num_domains = ARRAY_SIZE(scpsys_domain_data_mt6765),
	.bus_prot_blocks = scpsys_bus_prot_blocks_mt6765,
	.num_bus_prot_blocks = ARRAY_SIZE(scpsys_bus_prot_blocks_mt6765),
};

#endif /* __SOC_MEDIATEK_MT6765_PM_DOMAINS_H */
