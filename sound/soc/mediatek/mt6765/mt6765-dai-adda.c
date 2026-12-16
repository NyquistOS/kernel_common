// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6765 audio front end: ADDA uplink
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 *
 * The PMIC's ADCs send their samples over MTKAIF, protocol 1, which needs
 * no phase calibration at the uplink rates of 8 to 48 kHz. The uplink runs
 * them through a DC-removal IIR, "UL HPF": programmable coefficients for a
 * 35 Hz corner (the default), five fixed corners, or off. The corners are
 * the ones at 48 kHz and scale with the uplink rate.
 */

#include <linux/bitfield.h>
#include <linux/delay.h>
#include <linux/regmap.h>
#include <sound/pcm_params.h>

#include "../common/mtk-dai-adda-common.h"
#include "mt6765-afe-common.h"
#include "mt6765-reg.h"

/* AFE_ADDA_MTKAIF_CFG0: protocol 1 */
#define MTKAIF_PROTOCOL_1	0x0

static const char *const mt6765_ul_hpf_texts[MT6765_UL_HPF_NUM] = {
	[MT6765_UL_HPF_OFF] = "Off",
	[MT6765_UL_HPF_5HZ] = "5Hz",
	[MT6765_UL_HPF_10HZ] = "10Hz",
	[MT6765_UL_HPF_25HZ] = "25Hz",
	[MT6765_UL_HPF_35HZ] = "35Hz",
	[MT6765_UL_HPF_50HZ] = "50Hz",
	[MT6765_UL_HPF_75HZ] = "75Hz",
};

/* UL_IIR_MODE for each filter: 0 is the programmable one */
static const unsigned int mt6765_ul_hpf_mode[MT6765_UL_HPF_NUM] = {
	[MT6765_UL_HPF_5HZ] = 1,
	[MT6765_UL_HPF_10HZ] = 2,
	[MT6765_UL_HPF_25HZ] = 3,
	[MT6765_UL_HPF_35HZ] = 0,
	[MT6765_UL_HPF_50HZ] = 4,
	[MT6765_UL_HPF_75HZ] = 5,
};

/* The programmable filter's coefficients: 35 Hz at 48 kHz */
static const unsigned int mt6765_ul_iir_35hz[] = {
	0x00000000,	/* AFE_ADDA_IIR_COEF_02_01 */
	0x00003fb8,	/* AFE_ADDA_IIR_COEF_04_03 */
	0x3fb80000,	/* AFE_ADDA_IIR_COEF_06_05 */
	0x3fb80000,	/* AFE_ADDA_IIR_COEF_08_07 */
	0x0000c048,	/* AFE_ADDA_IIR_COEF_10_09 */
};

static void mt6765_ul_hpf_apply(struct mtk_base_afe *afe, unsigned int hpf)
{
	unsigned int val = 0;
	int i;

	if (hpf != MT6765_UL_HPF_OFF) {
		if (hpf == MT6765_UL_HPF_35HZ)
			for (i = 0; i < ARRAY_SIZE(mt6765_ul_iir_35hz); i++)
				regmap_write(afe->regmap,
					     AFE_ADDA_IIR_COEF_02_01 + 4 * i,
					     mt6765_ul_iir_35hz[i]);

		val = UL_IIR_ON |
		      FIELD_PREP(UL_IIR_MODE, mt6765_ul_hpf_mode[hpf]);
	}

	regmap_update_bits(afe->regmap, AFE_ADDA_UL_SRC_CON0,
			   UL_IIR_ON | UL_IIR_MODE, val);
}

static int mt6765_ul_hpf_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_soc_kcontrol_component(kcontrol);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mt6765_afe_private *afe_priv = afe->platform_priv;

	ucontrol->value.enumerated.item[0] = afe_priv->ul_hpf;

	return 0;
}

/* A change reaches a running uplink at once */
static int mt6765_ul_hpf_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct snd_soc_component *cmpnt = snd_soc_kcontrol_component(kcontrol);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	unsigned int hpf = ucontrol->value.enumerated.item[0];

	if (hpf >= MT6765_UL_HPF_NUM)
		return -EINVAL;
	if (hpf == afe_priv->ul_hpf)
		return 0;

	afe_priv->ul_hpf = hpf;
	mt6765_ul_hpf_apply(afe, hpf);

	return 1;
}

static SOC_ENUM_SINGLE_EXT_DECL(mt6765_ul_hpf_enum, mt6765_ul_hpf_texts);

static const struct snd_kcontrol_new mtk_adda_controls[] = {
	SOC_ENUM_EXT("UL HPF", mt6765_ul_hpf_enum,
		     mt6765_ul_hpf_get, mt6765_ul_hpf_put),
};

enum {
	SUPPLY_SEQ_ADDA_AFE_ON,
	SUPPLY_SEQ_ADDA_AUD_PAD_TOP,
	SUPPLY_SEQ_ADDA_UL_ON,
};

/*
 * The receive FIFO starts empty with each stream: set the pads up with it
 * off, then the supply turns it on, and off again when the uplink stops.
 */
static int mtk_adda_pad_top_event(struct snd_soc_dapm_widget *w,
				  struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *cmpnt = snd_soc_dapm_to_component(w->dapm);
	struct mtk_base_afe *afe = snd_soc_component_get_drvdata(cmpnt);

	if (event == SND_SOC_DAPM_PRE_PMU)
		regmap_write(afe->regmap, AFE_AUD_PAD_TOP, AUD_PAD_TOP_CFG);

	return 0;
}

static int mtk_adda_ul_event(struct snd_soc_dapm_widget *w,
			     struct snd_kcontrol *kcontrol, int event)
{
	/* let the uplink finish a frame at 8 kHz before the ADDA stops */
	if (event == SND_SOC_DAPM_POST_PMD)
		usleep_range(125, 135);

	return 0;
}

static const struct snd_soc_dapm_widget mtk_dai_adda_widgets[] = {
	SND_SOC_DAPM_SUPPLY_S("ADDA Enable", SUPPLY_SEQ_ADDA_AFE_ON,
			      AFE_ADDA_UL_DL_CON0, ADDA_AFE_ON_SFT, 0,
			      NULL, 0),
	SND_SOC_DAPM_SUPPLY_S("AUD_PAD_TOP", SUPPLY_SEQ_ADDA_AUD_PAD_TOP,
			      AFE_AUD_PAD_TOP, RG_RX_FIFO_ON_SFT, 0,
			      mtk_adda_pad_top_event, SND_SOC_DAPM_PRE_PMU),
	SND_SOC_DAPM_SUPPLY_S("ADDA Capture Enable", SUPPLY_SEQ_ADDA_UL_ON,
			      AFE_ADDA_UL_SRC_CON0, UL_SRC_ON_SFT, 0,
			      mtk_adda_ul_event, SND_SOC_DAPM_POST_PMD),

	SND_SOC_DAPM_CLOCK_SUPPLY("aud_adc_clk"),
	SND_SOC_DAPM_CLOCK_SUPPLY("mtkaif_26m_clk"),
};

static const struct snd_soc_dapm_route mtk_dai_adda_routes[] = {
	{"ADDA Capture", NULL, "ADDA Enable"},
	{"ADDA Capture", NULL, "AUD_PAD_TOP"},
	{"ADDA Capture", NULL, "ADDA Capture Enable"},
	{"ADDA Capture", NULL, "mtkaif_26m_clk"},
	{"ADDA Capture", NULL, "aud_adc_clk"},
};

static int mtk_dai_adda_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params,
				  struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	unsigned int rate = params_rate(params);

	if (mt6765_afe_rate_busy(afe, false, rate)) {
		dev_dbg(afe->dev, "%s: %u Hz busy\n", dai->name, rate);
		return -EBUSY;
	}

	regmap_write(afe->regmap, AFE_ADDA_MTKAIF_CFG0, MTKAIF_PROTOCOL_1);

	/* the internal ADCs, as analog microphones */
	regmap_clear_bits(afe->regmap, AFE_ADDA_TOP_CON0, ADDA_TEST_PATH);
	regmap_clear_bits(afe->regmap, AFE_ADDA_MTKAIF_RX_CFG0,
			  MTKAIF_RXIF_DATA_MODE_DMIC);

	regmap_update_bits(afe->regmap, AFE_ADDA_UL_SRC_CON0, UL_VOICE_MODE,
			   FIELD_PREP(UL_VOICE_MODE,
				      mtk_adda_ul_rate_transform(afe, rate)));
	mt6765_ul_hpf_apply(afe, afe_priv->ul_hpf);

	return 0;
}

static const struct snd_soc_dai_ops mtk_dai_adda_ops = {
	.hw_params = mtk_dai_adda_hw_params,
};

#define MTK_ADDA_CAPTURE_RATES (SNDRV_PCM_RATE_8000 | \
				SNDRV_PCM_RATE_16000 | \
				SNDRV_PCM_RATE_32000 | \
				SNDRV_PCM_RATE_48000)

#define MTK_ADDA_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | \
			  SNDRV_PCM_FMTBIT_S24_LE | \
			  SNDRV_PCM_FMTBIT_S32_LE)

static struct snd_soc_dai_driver mtk_dai_adda_driver[] = {
	{
		.name = "ADDA",
		.id = MT6765_DAI_ADDA,
		.capture = {
			.stream_name = "ADDA Capture",
			.channels_min = 1,
			.channels_max = 2,
			.rates = MTK_ADDA_CAPTURE_RATES,
			.formats = MTK_ADDA_FORMATS,
		},
		.ops = &mtk_dai_adda_ops,
	},
};

int mt6765_dai_adda_register(struct mtk_base_afe *afe)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	struct mtk_base_afe_dai *dai;

	dai = devm_kzalloc(afe->dev, sizeof(*dai), GFP_KERNEL);
	if (!dai)
		return -ENOMEM;

	list_add(&dai->list, &afe->sub_dais);

	afe_priv->ul_hpf = MT6765_UL_HPF_35HZ;

	dai->dai_drivers = mtk_dai_adda_driver;
	dai->num_dai_drivers = ARRAY_SIZE(mtk_dai_adda_driver);
	dai->controls = mtk_adda_controls;
	dai->num_controls = ARRAY_SIZE(mtk_adda_controls);
	dai->dapm_widgets = mtk_dai_adda_widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(mtk_dai_adda_widgets);
	dai->dapm_routes = mtk_dai_adda_routes;
	dai->num_dapm_routes = ARRAY_SIZE(mtk_dai_adda_routes);

	return 0;
}
