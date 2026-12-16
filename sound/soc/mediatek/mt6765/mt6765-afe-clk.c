// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6765 audio front end clocks
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 *
 * The AFE runs from 26 MHz (audio_sel) on the infra audio bus
 * (aud_intbus_sel), behind two infra gates: its bus clock and the 26 MHz
 * one, which the binding names after the MTKAIF but which the whole AFE
 * needs. Its I2S engines take their bit clocks from the HD engen, APLL1 / 8,
 * as 26 MHz divides to no multiple of 64 fs. APLL1 is the
 * only audio PLL: 180.6336 MHz for the 44.1 kHz rate family and 196.608 MHz
 * for the 48 kHz one, so an engen of 22.5792 or 24.576 MHz. The AFE keeps
 * the two families in separate clock domains, each with its engen enable
 * (AFE_22M_ON, AFE_24M_ON): the engines of a family run only while its own
 * is on. The AFE's APLL tuner follows the PLL, configured for the family in
 * use.
 */

#include <linux/clk.h>
#include <linux/regmap.h>

#include "mt6765-afe-clk.h"
#include "mt6765-afe-common.h"
#include "mt6765-reg.h"

enum {
	CLK_AFE,
	CLK_22M,
	CLK_APLL_TUNER,
	CLK_I2S1_BCLK,
	CLK_I2S2_BCLK,
	CLK_I2S3_BCLK,
	CLK_I2S4_BCLK,
	CLK_INFRA_AUDIO,
	CLK_INFRA_AUDIO_26M,
	CLK_MUX_AUDIO,
	CLK_MUX_AUDIO_INTBUS,
	CLK_TOP_SYSPLL1_D4,
	CLK_MUX_AUD_1,
	CLK_TOP_APLL1,
	CLK_MUX_AUD_ENGEN1,
	CLK_TOP_APLL1_D8,
	CLK_CLK26M,
	CLK_NUM
};

static const char *const aud_clks[CLK_NUM] = {
	[CLK_AFE] = "aud_afe_clk",
	[CLK_22M] = "aud_22m_clk",
	[CLK_APLL_TUNER] = "aud_apll_tuner_clk",
	[CLK_I2S1_BCLK] = "aud_i2s1_bclk_clk",
	[CLK_I2S2_BCLK] = "aud_i2s2_bclk_clk",
	[CLK_I2S3_BCLK] = "aud_i2s3_bclk_clk",
	[CLK_I2S4_BCLK] = "aud_i2s4_bclk_clk",
	[CLK_INFRA_AUDIO] = "aud_infra_clk",
	[CLK_INFRA_AUDIO_26M] = "mtkaif_26m_clk",
	[CLK_MUX_AUDIO] = "top_mux_audio",
	[CLK_MUX_AUDIO_INTBUS] = "top_mux_aud_intbus",
	[CLK_TOP_SYSPLL1_D4] = "top_syspll1_d4",
	[CLK_MUX_AUD_1] = "top_mux_aud_1",
	[CLK_TOP_APLL1] = "top_apll1_ck",
	[CLK_MUX_AUD_ENGEN1] = "top_mux_aud_engen1",
	[CLK_TOP_APLL1_D8] = "top_apll1_d8",
	[CLK_CLK26M] = "top_clk26m_clk",
};

/* The gates in AUDIO_TOP_CON0/1, in the order they are enabled */
static const int afe_gates[] = {
	CLK_AFE,
	CLK_I2S1_BCLK,
	CLK_I2S2_BCLK,
	CLK_I2S3_BCLK,
	CLK_I2S4_BCLK,
};

#define APLL1_RATE_44K		180633600UL
#define APLL1_RATE_48K		196608000UL

/* AFE_APLL1_TUNER_CFG for each family */
#define APLL1_TUNER_CFG_44K	0x832
#define APLL1_TUNER_CFG_48K	0x634

int mt6765_init_clock(struct mtk_base_afe *afe)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	int i;

	afe_priv->clk = devm_kcalloc(afe->dev, CLK_NUM, sizeof(*afe_priv->clk),
				     GFP_KERNEL);
	if (!afe_priv->clk)
		return -ENOMEM;

	for (i = 0; i < CLK_NUM; i++) {
		afe_priv->clk[i] = devm_clk_get(afe->dev, aud_clks[i]);
		if (IS_ERR(afe_priv->clk[i]))
			return dev_err_probe(afe->dev, PTR_ERR(afe_priv->clk[i]),
					     "failed to get clock %s\n",
					     aud_clks[i]);
	}

	return 0;
}

static int mt6765_mux_enable(struct mtk_base_afe *afe, int mux, int parent)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = clk_prepare_enable(afe_priv->clk[mux]);
	if (ret) {
		dev_err(afe->dev, "failed to enable %s: %d\n", aud_clks[mux],
			ret);
		return ret;
	}

	ret = clk_set_parent(afe_priv->clk[mux], afe_priv->clk[parent]);
	if (ret) {
		dev_err(afe->dev, "failed to set %s to %s: %d\n",
			aud_clks[mux], aud_clks[parent], ret);
		clk_disable_unprepare(afe_priv->clk[mux]);
		return ret;
	}

	return 0;
}

/* Park a mux on 26 MHz before gating it, so that it drops its PLL */
static void mt6765_mux_disable(struct mtk_base_afe *afe, int mux)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = clk_set_parent(afe_priv->clk[mux], afe_priv->clk[CLK_CLK26M]);
	if (ret)
		dev_err(afe->dev, "failed to set %s to %s: %d\n",
			aud_clks[mux], aud_clks[CLK_CLK26M], ret);
	clk_disable_unprepare(afe_priv->clk[mux]);
}

/*
 * The bus side: what the CPU needs to reach the AFE registers, and the infra
 * 26 MHz gate. The registers answer without the latter, but the AFE does not
 * run: a memory interface fills its FIFO and stalls, and no I2S engine sends
 * a bit clock.
 */
int mt6765_afe_enable_bus(struct mtk_base_afe *afe)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = clk_prepare_enable(afe_priv->clk[CLK_INFRA_AUDIO]);
	if (ret) {
		dev_err(afe->dev, "failed to enable %s: %d\n",
			aud_clks[CLK_INFRA_AUDIO], ret);
		return ret;
	}

	ret = clk_prepare_enable(afe_priv->clk[CLK_INFRA_AUDIO_26M]);
	if (ret) {
		dev_err(afe->dev, "failed to enable %s: %d\n",
			aud_clks[CLK_INFRA_AUDIO_26M], ret);
		goto err_infra;
	}

	ret = mt6765_mux_enable(afe, CLK_MUX_AUDIO, CLK_CLK26M);
	if (ret)
		goto err_infra_26m;

	ret = mt6765_mux_enable(afe, CLK_MUX_AUDIO_INTBUS, CLK_TOP_SYSPLL1_D4);
	if (ret)
		goto err_audio;

	return 0;

err_audio:
	clk_disable_unprepare(afe_priv->clk[CLK_MUX_AUDIO]);
err_infra_26m:
	clk_disable_unprepare(afe_priv->clk[CLK_INFRA_AUDIO_26M]);
err_infra:
	clk_disable_unprepare(afe_priv->clk[CLK_INFRA_AUDIO]);
	return ret;
}

void mt6765_afe_disable_bus(struct mtk_base_afe *afe)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;

	mt6765_mux_disable(afe, CLK_MUX_AUDIO_INTBUS);
	clk_disable_unprepare(afe_priv->clk[CLK_MUX_AUDIO]);
	clk_disable_unprepare(afe_priv->clk[CLK_INFRA_AUDIO_26M]);
	clk_disable_unprepare(afe_priv->clk[CLK_INFRA_AUDIO]);
}

/*
 * The gates in AUDIO_TOP_CON0/1. They are bits of the AFE's own register
 * block, written through the regmap the AFE shares with the audsys clock
 * driver, so they are switched while that regmap still reaches the
 * hardware.
 */
int mt6765_afe_enable_gates(struct mtk_base_afe *afe)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(afe_gates); i++) {
		ret = clk_prepare_enable(afe_priv->clk[afe_gates[i]]);
		if (ret) {
			dev_err(afe->dev, "failed to enable %s: %d\n",
				aud_clks[afe_gates[i]], ret);
			goto err;
		}
	}

	return 0;

err:
	while (i--)
		clk_disable_unprepare(afe_priv->clk[afe_gates[i]]);
	return ret;
}

void mt6765_afe_disable_gates(struct mtk_base_afe *afe)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	int i;

	for (i = ARRAY_SIZE(afe_gates) - 1; i >= 0; i--)
		clk_disable_unprepare(afe_priv->clk[afe_gates[i]]);
}

static unsigned long mt6765_apll_rate_for(unsigned int rate)
{
	return rate % 11025 ? APLL1_RATE_48K : APLL1_RATE_44K;
}

static unsigned int mt6765_apll_tuner_cfg(unsigned long apll_rate)
{
	return apll_rate == APLL1_RATE_44K ? APLL1_TUNER_CFG_44K :
					     APLL1_TUNER_CFG_48K;
}

static unsigned int mt6765_apll_engen_on(unsigned long apll_rate)
{
	return apll_rate == APLL1_RATE_44K ? AFE_22M_ON : AFE_24M_ON;
}

/* The tuner and the engen of the family APLL1 runs at */
static void mt6765_apll_engen_start(struct mtk_base_afe *afe)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;

	regmap_update_bits(afe->regmap, AFE_APLL1_TUNER_CFG,
			   APLL1_TUNER_CFG_MASK,
			   mt6765_apll_tuner_cfg(afe_priv->apll_rate));
	regmap_set_bits(afe->regmap, AFE_APLL1_TUNER_CFG, APLL1_TUNER_EN);
	regmap_update_bits(afe->regmap, AFE_HD_ENGEN_ENABLE,
			   AFE_22M_ON | AFE_24M_ON,
			   mt6765_apll_engen_on(afe_priv->apll_rate));
}

static void mt6765_apll_engen_stop(struct mtk_base_afe *afe)
{
	regmap_clear_bits(afe->regmap, AFE_HD_ENGEN_ENABLE,
			  AFE_22M_ON | AFE_24M_ON);
	regmap_clear_bits(afe->regmap, AFE_APLL1_TUNER_CFG, APLL1_TUNER_EN);
}

/*
 * Run APLL1 for the family of @rate. Called with stream rates held under
 * rate_lock, which keeps out a stream of the other family.
 */
int mt6765_apll_set_rate(struct mtk_base_afe *afe, unsigned int rate)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	unsigned long apll_rate = mt6765_apll_rate_for(rate);
	int ret;

	if (apll_rate == afe_priv->apll_rate)
		return 0;

	/* The engen is still running for a stream that has just stopped */
	if (afe_priv->apll_on)
		mt6765_apll_engen_stop(afe);

	ret = clk_set_rate(afe_priv->clk[CLK_TOP_APLL1], apll_rate);
	if (ret) {
		dev_err(afe->dev, "failed to set APLL1 to %lu Hz: %d\n",
			apll_rate, ret);
		afe_priv->apll_rate = 0;
		return ret;
	}
	afe_priv->apll_rate = apll_rate;

	if (afe_priv->apll_on)
		mt6765_apll_engen_start(afe);

	return 0;
}

/* APLL1 and the HD engen, for the I2S engines */
int mt6765_apll_enable(struct mtk_base_afe *afe)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = mt6765_mux_enable(afe, CLK_MUX_AUD_1, CLK_TOP_APLL1);
	if (ret)
		return ret;

	ret = mt6765_mux_enable(afe, CLK_MUX_AUD_ENGEN1, CLK_TOP_APLL1_D8);
	if (ret)
		goto err_aud_1;

	ret = clk_prepare_enable(afe_priv->clk[CLK_22M]);
	if (ret) {
		dev_err(afe->dev, "failed to enable %s: %d\n",
			aud_clks[CLK_22M], ret);
		goto err_engen1;
	}

	ret = clk_prepare_enable(afe_priv->clk[CLK_APLL_TUNER]);
	if (ret) {
		dev_err(afe->dev, "failed to enable %s: %d\n",
			aud_clks[CLK_APLL_TUNER], ret);
		goto err_22m;
	}

	mt6765_apll_engen_start(afe);
	afe_priv->apll_on = true;

	return 0;

err_22m:
	clk_disable_unprepare(afe_priv->clk[CLK_22M]);
err_engen1:
	mt6765_mux_disable(afe, CLK_MUX_AUD_ENGEN1);
err_aud_1:
	mt6765_mux_disable(afe, CLK_MUX_AUD_1);
	return ret;
}

void mt6765_apll_disable(struct mtk_base_afe *afe)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;

	afe_priv->apll_on = false;
	mt6765_apll_engen_stop(afe);
	clk_disable_unprepare(afe_priv->clk[CLK_APLL_TUNER]);
	clk_disable_unprepare(afe_priv->clk[CLK_22M]);
	mt6765_mux_disable(afe, CLK_MUX_AUD_ENGEN1);
	mt6765_mux_disable(afe, CLK_MUX_AUD_1);
}
