/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6765 audio front end driver: shared definitions
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 */

#ifndef _MT6765_AFE_COMMON_H_
#define _MT6765_AFE_COMMON_H_

#include <linux/mutex.h>
#include <sound/soc.h>

#include "../common/mtk-base-afe.h"

enum {
	/* front ends: the memory interfaces */
	MT6765_MEMIF_DL1,
	MT6765_MEMIF_DL2,
	MT6765_MEMIF_VUL,
	MT6765_MEMIF_AWB,
	MT6765_MEMIF_NUM,
	/* back ends */
	MT6765_DAI_ADDA = MT6765_MEMIF_NUM,
	MT6765_DAI_I2S_1,
	MT6765_DAI_I2S_3,
	MT6765_DAI_NUM,
};

/* IRQ7 belongs to the SCP; IRQ0..6 are the AP's to hand out */
enum {
	MT6765_IRQ_0,
	MT6765_IRQ_1,
	MT6765_IRQ_2,
	MT6765_IRQ_3,
	MT6765_IRQ_4,
	MT6765_IRQ_5,
	MT6765_IRQ_6,
	MT6765_IRQ_NUM,
};

/* AFE_DAC_CON1 and I2S rate codes */
enum {
	MT6765_AFE_RATE_8K = 0,
	MT6765_AFE_RATE_11K = 1,
	MT6765_AFE_RATE_12K = 2,
	MT6765_AFE_RATE_16K = 4,
	MT6765_AFE_RATE_22K = 5,
	MT6765_AFE_RATE_24K = 6,
	MT6765_AFE_RATE_32K = 8,
	MT6765_AFE_RATE_44K = 9,
	MT6765_AFE_RATE_48K = 10,
	MT6765_AFE_RATE_88K = 11,
	MT6765_AFE_RATE_96K = 12,
	MT6765_AFE_RATE_176K = 13,
	MT6765_AFE_RATE_192K = 14,
};

/* "UL HPF" items */
enum {
	MT6765_UL_HPF_OFF,
	MT6765_UL_HPF_5HZ,
	MT6765_UL_HPF_10HZ,
	MT6765_UL_HPF_25HZ,
	MT6765_UL_HPF_35HZ,
	MT6765_UL_HPF_50HZ,
	MT6765_UL_HPF_75HZ,
	MT6765_UL_HPF_NUM,
};

struct mt6765_afe_private {
	struct clk **clk;
	int irq;

	/* probe reads the register defaults with the clocks on, unmapped */
	bool pm_runtime_bypass_reg_ctl;

	/*
	 * The one audio PLL serves both rate families, so every stream through
	 * the I2S engines runs at one rate, and every capture from the ADDA
	 * uplink at one rate. stream_rate[] holds the rate of each front end
	 * between hw_params and hw_free.
	 */
	struct mutex rate_lock;
	unsigned int stream_rate[MT6765_MEMIF_NUM];
	unsigned long apll_rate;
	bool apll_on;

	unsigned int ul_hpf;
};

unsigned int mt6765_rate_transform(struct device *dev, unsigned int rate);
bool mt6765_afe_rate_busy(struct mtk_base_afe *afe, bool playback,
			  unsigned int rate);

int mt6765_dai_adda_register(struct mtk_base_afe *afe);
int mt6765_dai_i2s_register(struct mtk_base_afe *afe);

#endif
