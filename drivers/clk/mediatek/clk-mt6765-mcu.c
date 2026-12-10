// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek MT6765 MCUCFG clocks
 */

#include <linux/clk-provider.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>

#include <dt-bindings/clock/mt6765-clk.h>

#include "clk-mtk.h"

static const char * const mcu_mp0_parents[] = {
	"clk26m",
	"armpll_l",
	"mainpll",
	"univpll"
};

static const char * const mcu_mp1_parents[] = {
	"clk26m",
	"armpll",
	"mainpll",
	"univpll"
};

static const char * const mcu_bus_parents[] = {
	"clk26m",
	"ccipll",
	"mainpll",
	"univpll"
};

/*
 * Only the clock source is switched, by the CPU and CCI frequency drivers.
 * The divider in bits 21:17 of the same registers is left as the boot
 * firmware set it.
 */
static struct mtk_composite mcu_muxes[] = {
	MUX(CLK_MCU_MP0_SEL, "mcu_mp0_sel", mcu_mp0_parents, 0x7a0, 9, 2),
	MUX(CLK_MCU_MP1_SEL, "mcu_mp1_sel", mcu_mp1_parents, 0x7a4, 9, 2),
	MUX(CLK_MCU_BUS_SEL, "mcu_bus_sel", mcu_bus_parents, 0x7c0, 9, 2),
};

static const struct mtk_clk_desc mcu_desc = {
	.composite_clks = mcu_muxes,
	.num_composite_clks = ARRAY_SIZE(mcu_muxes),
};

static const struct of_device_id of_match_clk_mt6765_mcu[] = {
	{ .compatible = "mediatek,mt6765-mcucfg", .data = &mcu_desc },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, of_match_clk_mt6765_mcu);

static struct platform_driver clk_mt6765_mcu_drv = {
	.driver = {
		.name = "clk-mt6765-mcu",
		.of_match_table = of_match_clk_mt6765_mcu,
	},
	.probe = mtk_clk_simple_probe,
	.remove = mtk_clk_simple_remove,
};
module_platform_driver(clk_mt6765_mcu_drv);

MODULE_DESCRIPTION("MediaTek MT6765 MCUCFG clocks driver");
MODULE_LICENSE("GPL");
