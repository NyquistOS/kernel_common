/* SPDX-License-Identifier: GPL-2.0 */
/*
 * MediaTek MT6765 audio front end registers
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 *
 * Only the blocks this driver programs: the memory interfaces DL1, DL2,
 * VUL and AWB with their interrupts, the interconnect outputs they and the
 * I2S1/I2S3 engines use, the I2S engines, the ADDA uplink and the clock
 * generator for the I2S engines (the HD engen). The layout matches the
 * MT8183 AFE register for register.
 */

#ifndef _MT6765_REG_H_
#define _MT6765_REG_H_

#include <linux/bits.h>

#define AUDIO_TOP_CON0			0x0000
#define AUDIO_TOP_CON1			0x0004
#define AUDIO_TOP_CON3			0x000c
#define AFE_DAC_CON0			0x0010
#define AFE_DAC_CON1			0x0014
#define AFE_I2S_CON			0x0018
#define AFE_DAIBT_CON0			0x001c
#define AFE_CONN0			0x0020
#define AFE_CONN1			0x0024
#define AFE_CONN3			0x002c
#define AFE_CONN4			0x0030
#define AFE_I2S_CON1			0x0034
#define AFE_I2S_CON2			0x0038
#define AFE_DL1_BASE			0x0040
#define AFE_DL1_CUR			0x0044
#define AFE_DL1_END			0x0048
#define AFE_I2S_CON3			0x004c
#define AFE_DL2_BASE			0x0050
#define AFE_DL2_CUR			0x0054
#define AFE_DL2_END			0x0058
#define AFE_CONN5			0x005c
#define AFE_CONN_24BIT			0x006c
#define AFE_AWB_BASE			0x0070
#define AFE_AWB_END			0x0078
#define AFE_AWB_CUR			0x007c
#define AFE_VUL_BASE			0x0080
#define AFE_VUL_END			0x0088
#define AFE_VUL_CUR			0x008c
#define AFE_DAI_END			0x0098
#define AFE_DAI_CUR			0x009c
#define AFE_CONN6			0x00bc
#define AFE_MEMIF_MSB			0x00cc
#define AFE_MEMIF_MON0			0x00d0
#define AFE_MEMIF_MON9			0x00f4
#define AFE_ADDA_UL_SRC_CON0		0x0114
#define AFE_ADDA_UL_SRC_CON1		0x0118
#define AFE_ADDA_TOP_CON0		0x0120
#define AFE_ADDA_UL_DL_CON0		0x0124
#define AFE_ADDA_SRC_DEBUG_MON0		0x0130
#define AFE_ADDA_SRC_DEBUG_MON1		0x0134
#define AFE_ADDA_UL_SRC_MON0		0x0148
#define AFE_ADDA_UL_SRC_MON1		0x014c
#define AFE_BUS_MON0			0x0244
#define AFE_MRGIF_MON0			0x0270
#define AFE_I2S_MON			0x027c
#define AFE_ADDA_IIR_COEF_02_01		0x0290
#define AFE_ADDA_IIR_COEF_04_03		0x0294
#define AFE_ADDA_IIR_COEF_06_05		0x0298
#define AFE_ADDA_IIR_COEF_08_07		0x029c
#define AFE_ADDA_IIR_COEF_10_09		0x02a0
#define AFE_DAC_CON2			0x02e0
#define AFE_IRQ_MCU_CON1		0x02e4
#define AFE_IRQ_MCU_CON2		0x02e8
#define AFE_DAC_MON			0x02ec
#define AFE_VUL2_END			0x02f4
#define AFE_VUL2_CUR			0x02f8
#define AFE_IRQ_MCU_CNT0		0x0300
#define AFE_IRQ_MCU_CNT6		0x0304
#define AFE_IRQ_MCU_EN1			0x030c
#define AFE_IRQ0_MCU_CNT_MON		0x0310
#define AFE_IRQ6_MCU_CNT_MON		0x0314
#define AFE_IRQ3_MCU_CNT_MON		0x0398
#define AFE_IRQ4_MCU_CNT_MON		0x039c
#define AFE_IRQ_MCU_CON0		0x03a0
#define AFE_IRQ_MCU_STATUS		0x03a4
#define AFE_IRQ_MCU_CLR			0x03a8
#define AFE_IRQ_MCU_CNT1		0x03ac
#define AFE_IRQ_MCU_CNT2		0x03b0
#define AFE_IRQ_MCU_EN			0x03b4
#define AFE_IRQ_MCU_MON2		0x03b8
#define AFE_IRQ_MCU_CNT5		0x03bc
#define AFE_IRQ1_MCU_CNT_MON		0x03c0
#define AFE_IRQ2_MCU_CNT_MON		0x03c4
#define AFE_IRQ5_MCU_CNT_MON		0x03cc
#define AFE_IRQ_MCU_CNT7		0x03dc
#define AFE_IRQ_MCU_CNT3		0x03e4
#define AFE_IRQ_MCU_CNT4		0x03e8
#define AFE_APLL1_TUNER_CFG		0x03f0
#define AFE_MEMIF_HD_MODE		0x03f8
#define AFE_MEMIF_HDALIGN		0x03fc
#define AFE_GAIN1_CUR			0x0424
#define AFE_GAIN2_CUR			0x043c
#define AFE_CONN9			0x0440
#define AFE_CONN10			0x0444
#define AFE_CONN28			0x04bc
#define AFE_CONN29			0x04c0
#define AFE_CONN_24BIT_1		0x0994
#define AFE_AWB2_END			0x0bd4
#define AFE_AWB2_CUR			0x0bd8
#define AFE_HD_ENGEN_ENABLE		0x0dd0
#define AFE_ADDA_MTKAIF_CFG0		0x0e00
#define AFE_ADDA_MTKAIF_RX_CFG0		0x0e20
#define AFE_ADDA_MTKAIF_MON0		0x0e34
#define AFE_ADDA_MTKAIF_MON1		0x0e38
#define AFE_AUD_PAD_TOP			0x0e40

#define AFE_MAX_REGISTER		AFE_AUD_PAD_TOP

/* AUDIO_TOP_CON0 */
#define AUDIO_TOP_DCM_EN		BIT(29)

/* AFE_DAC_CON0: memory interface enables */
#define AFE_ON_SFT			0
#define DL1_ON_SFT			1
#define DL2_ON_SFT			2
#define VUL_ON_SFT			3
#define AWB_ON_SFT			6

/* AFE_DAC_CON1: memory interface rates and mono flags */
#define DL1_MODE_SFT			0
#define DL2_MODE_SFT			4
#define AWB_MODE_SFT			12
#define VUL_MODE_SFT			16
#define MEMIF_MODE_MASK			0xf
#define DL1_DATA_SFT			21
#define DL2_DATA_SFT			22
#define AWB_DATA_SFT			24
#define VUL_DATA_SFT			27

/* AFE_DAC_MON */
#define AFE_ON_RETM			BIT(0)

/* AFE_MEMIF_MSB */
#define CPU_HD_ALIGN			BIT(28)

/* AFE_MEMIF_HD_MODE (two bits) and AFE_MEMIF_HDALIGN (one bit) */
#define DL1_HD_SFT			0
#define DL2_HD_SFT			4
#define AWB_HD_SFT			8
#define VUL_HD_SFT			10
#define DL1_HD_ALIGN_SFT		0
#define DL2_HD_ALIGN_SFT		2
#define AWB_HD_ALIGN_SFT		4
#define VUL_HD_ALIGN_SFT		5

/* AFE_IRQ_MCU_CON0: IRQn on at bit n; AFE_IRQ_MCU_CLR: IRQn clear at bit n */
#define IRQ_MCU_MODE_MASK		0xf
#define IRQ_MCU_CNT_MASK		0x3ffff
#define AFE_IRQ_STATUS_BITS		0x1fff

/* AFE_I2S_CON1 and AFE_I2S_CON3 */
#define I2S_EN_SFT			0
#define I2S_WLEN			BIT(1)
#define I2S_FMT_I2S			BIT(3)
#define I2S_OUT_MODE			GENMASK(11, 8)
#define I2S_HD_EN			BIT(12)
#define I2S1_SEL_O03_O04		BIT(16)

/* AFE_HD_ENGEN_ENABLE: the engen of the 44.1 kHz and of the 48 kHz family */
#define AFE_22M_ON			BIT(0)
#define AFE_24M_ON			BIT(1)

/* AFE_APLL1_TUNER_CFG */
#define APLL1_TUNER_EN			BIT(0)
#define APLL1_TUNER_CFG_MASK		0xfff7

/* AFE_ADDA_UL_SRC_CON0 */
#define UL_VOICE_MODE			GENMASK(19, 17)
#define UL_IIR_ON			BIT(10)
#define UL_IIR_MODE			GENMASK(9, 7)
#define UL_SRC_ON_SFT			0

/* AFE_ADDA_UL_DL_CON0 */
#define ADDA_AFE_ON_SFT			0

/* AFE_ADDA_TOP_CON0 */
#define ADDA_TEST_PATH			BIT(0)

/* AFE_ADDA_MTKAIF_RX_CFG0 */
#define MTKAIF_RXIF_DATA_MODE_DMIC	BIT(0)

/* AFE_AUD_PAD_TOP: the MTKAIF receive pads, and their FIFO at bit 0 */
#define AUD_PAD_TOP_CFG			0x30
#define RG_RX_FIFO_ON_SFT		0

#endif
