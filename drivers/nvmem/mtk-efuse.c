// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (c) 2015 MediaTek Inc.
 * Author: Andrew-CT Chen <andrew-ct.chen@mediatek.com>
 */

#include <linux/bits.h>
#include <linux/device.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/io.h>
#include <linux/nvmem-provider.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/unaligned.h>

#include <dt-bindings/nvmem/mediatek,mt6765-efuse.h>

#define MT6765_FAB_INFO2		0x7a8
#define MT6765_FAB_INFO2_LY		BIT(1)
#define MT6765_CPU_SEGMENT		0x7e0

struct mtk_efuse_pdata {
	void (*fixup_dt_cell_info)(struct nvmem_device *nvmem,
				   struct nvmem_cell_info *cell);
};

struct mtk_efuse_priv {
	void __iomem *base;
};

static int mtk_reg_read(void *context,
			unsigned int reg, void *_val, size_t bytes)
{
	struct mtk_efuse_priv *priv = context;
	void __iomem *addr = priv->base + reg;
	u8 *val = _val;
	int i;

	for (i = 0; i < bytes; i++, val++)
		*val = readb(addr + i);

	return 0;
}

static int mtk_efuse_gpu_speedbin_pp(void *context, const char *id, int index,
				     unsigned int offset, void *data, size_t bytes)
{
	u8 *val = data;

	if (val[0] < 8)
		val[0] = BIT(val[0]);

	return 0;
}

static void mtk_efuse_fixup_dt_cell_info(struct nvmem_device *nvmem,
					 struct nvmem_cell_info *cell)
{
	size_t sz = strlen(cell->name);

	/*
	 * On some SoCs, the GPU speedbin is not read as bitmask but as
	 * a number with range [0-7] (max 3 bits): post process to use
	 * it in OPP tables to describe supported-hw.
	 */
	if (cell->nbits <= 3 &&
	    strncmp(cell->name, "gpu-speedbin", min(sz, strlen("gpu-speedbin"))) == 0)
		cell->read_post_process = mtk_efuse_gpu_speedbin_pp;
}

static unsigned int mt6765_cpu_segment(u8 segment)
{
	switch (segment) {
	case 0x00:
		return MT6765_CPU_SEG_NONE;
	case 0x01:
	case 0x07:
	case 0x08:
	case 0x09:
	case 0x0f:
	case 0x19:
		return MT6765_CPU_SEG_MT6762;
	case 0x02:
	case 0x05:
		return MT6765_CPU_SEG_MT6765T;
	case 0x03:
	case 0x04:
		return MT6765_CPU_SEG_MT6765;
	case 0x14:
		return MT6765_CPU_SEG_MT6765R;
	case 0x20:
		return MT6765_CPU_SEG_MT6762D;
	case 0x24:
		return MT6765_CPU_SEG_MT6765X;
	default:
		return MT6765_CPU_SEG_OTHER;
	}
}

/*
 * The bin comes from two fuses, FAB_INFO2 and the segment word after it. The
 * fixup below widens the raw read of the cell to span both, so the bin is
 * decoded from the buffer the nvmem core reads through mtk_reg_read().
 */
static int mt6765_efuse_cpu_speedbin_pp(void *context, const char *id,
					int index, unsigned int offset,
					void *data, size_t bytes)
{
	u8 *buf = data;
	unsigned int segment;
	bool ly;

	if (offset != MT6765_FAB_INFO2 ||
	    bytes != MT6765_CPU_SEGMENT + sizeof(u32) - MT6765_FAB_INFO2)
		return -EINVAL;

	/* The segment is the low byte of its word */
	segment = mt6765_cpu_segment(buf[MT6765_CPU_SEGMENT - MT6765_FAB_INFO2]);
	ly = get_unaligned_le32(buf) & MT6765_FAB_INFO2_LY;

	put_unaligned_le32(MT6765_CPU_BIN(segment, ly), buf);

	return 0;
}

static unsigned int mt6765_gpu_segment(u8 segment)
{
	switch (segment) {
	case 0x08:
	case 0x0f:
		return MT6765_GPU_SEG_MT6762M;
	case 0x01:
	case 0x07:
	case 0x09:
		return MT6765_GPU_SEG_MT6762;
	case 0x02:
	case 0x05:
		return MT6765_GPU_SEG_MT6765T;
	case 0x20:
		return MT6765_GPU_SEG_MT6762D;
	default:
		return MT6765_GPU_SEG_MT6765;
	}
}

static int mt6765_efuse_gpu_speedbin_pp(void *context, const char *id,
					int index, unsigned int offset,
					void *data, size_t bytes)
{
	u8 *buf = data;

	if (offset != MT6765_CPU_SEGMENT || bytes != sizeof(u32))
		return -EINVAL;

	/* The segment is the low byte of its word */
	put_unaligned_le32(BIT(mt6765_gpu_segment(buf[0])), buf);

	return 0;
}

static void mt6765_efuse_fixup_dt_cell_info(struct nvmem_device *nvmem,
					    struct nvmem_cell_info *cell)
{
	if (cell->nbits || cell->offset != MT6765_CPU_SEGMENT ||
	    cell->bytes != sizeof(u32))
		return;

	if (!strcmp(cell->name, "cpu-speedbin")) {
		cell->offset = MT6765_FAB_INFO2;
		cell->raw_len = MT6765_CPU_SEGMENT + sizeof(u32) -
				MT6765_FAB_INFO2;
		cell->read_post_process = mt6765_efuse_cpu_speedbin_pp;
	} else if (!strcmp(cell->name, "gpu-speedbin")) {
		cell->read_post_process = mt6765_efuse_gpu_speedbin_pp;
	}
}

static int mtk_efuse_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct resource *res;
	struct nvmem_device *nvmem;
	struct nvmem_config econfig = {};
	struct mtk_efuse_priv *priv;
	const struct mtk_efuse_pdata *pdata;
	struct platform_device *socinfo;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->base = devm_platform_get_and_ioremap_resource(pdev, 0, &res);
	if (IS_ERR(priv->base))
		return PTR_ERR(priv->base);

	pdata = device_get_match_data(dev);
	econfig.add_legacy_fixed_of_cells = true;
	econfig.stride = 1;
	econfig.word_size = 1;
	econfig.reg_read = mtk_reg_read;
	econfig.size = resource_size(res);
	econfig.priv = priv;
	econfig.dev = dev;
	econfig.fixup_dt_cell_info = pdata->fixup_dt_cell_info;
	nvmem = devm_nvmem_register(dev, &econfig);
	if (IS_ERR(nvmem))
		return PTR_ERR(nvmem);

	socinfo = platform_device_register_data(&pdev->dev, "mtk-socinfo",
						PLATFORM_DEVID_AUTO, NULL, 0);
	if (IS_ERR(socinfo))
		dev_info(dev, "MediaTek SoC Information will be unavailable\n");

	platform_set_drvdata(pdev, socinfo);
	return 0;
}

static const struct mtk_efuse_pdata mtk_mt6765_efuse_pdata = {
	.fixup_dt_cell_info = mt6765_efuse_fixup_dt_cell_info,
};

static const struct mtk_efuse_pdata mtk_mt8186_efuse_pdata = {
	.fixup_dt_cell_info = mtk_efuse_fixup_dt_cell_info,
};

static const struct mtk_efuse_pdata mtk_efuse_pdata = {
};

static const struct of_device_id mtk_efuse_of_match[] = {
	{ .compatible = "mediatek,mt6765-efuse", .data = &mtk_mt6765_efuse_pdata },
	{ .compatible = "mediatek,mt8173-efuse", .data = &mtk_efuse_pdata },
	{ .compatible = "mediatek,mt8186-efuse", .data = &mtk_mt8186_efuse_pdata },
	{ .compatible = "mediatek,efuse", .data = &mtk_efuse_pdata },
	{/* sentinel */},
};
MODULE_DEVICE_TABLE(of, mtk_efuse_of_match);

static void mtk_efuse_remove(struct platform_device *pdev)
{
	struct platform_device *socinfo = platform_get_drvdata(pdev);

	if (!IS_ERR_OR_NULL(socinfo))
		platform_device_unregister(socinfo);
}

static struct platform_driver mtk_efuse_driver = {
	.probe = mtk_efuse_probe,
	.remove = mtk_efuse_remove,
	.driver = {
		.name = "mediatek,efuse",
		.of_match_table = mtk_efuse_of_match,
	},
};

static int __init mtk_efuse_init(void)
{
	int ret;

	ret = platform_driver_register(&mtk_efuse_driver);
	if (ret) {
		pr_err("Failed to register efuse driver\n");
		return ret;
	}

	return 0;
}

static void __exit mtk_efuse_exit(void)
{
	return platform_driver_unregister(&mtk_efuse_driver);
}

subsys_initcall(mtk_efuse_init);
module_exit(mtk_efuse_exit);

MODULE_AUTHOR("Andrew-CT Chen <andrew-ct.chen@mediatek.com>");
MODULE_DESCRIPTION("Mediatek EFUSE driver");
MODULE_LICENSE("GPL v2");
