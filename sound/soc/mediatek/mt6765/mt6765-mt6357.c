// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6765 sound card with the MT6357 PMIC codec
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 *
 * Front ends: DL1 and DL2 for playback, VUL and AWB for capture. Back ends:
 * the ADDA uplink from the MT6357 ADCs and the I2S1 and I2S3 outputs. The
 * device tree gives the codecs of each back end in use, the routing and the
 * auxiliary devices, such as an audio switch between a codec and a jack.
 * With the PMIC's jack detector (mediatek,accdet), the card has a headset
 * jack, which enables the headphone and headset mic pins and reports the
 * headset's buttons.
 */

#include <linux/input.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/jack.h>
#include <sound/soc.h>

#include "../common/mtk-soc-card.h"
#include "../common/mtk-soundcard-driver.h"

enum {
	MT6765_JACK_HEADSET,
	MT6765_JACK_NUM,
};

enum {
	DAI_LINK_DL1_FE,
	DAI_LINK_DL2_FE,
	DAI_LINK_VUL_FE,
	DAI_LINK_AWB_FE,
	DAI_LINK_ADDA_BE,
	DAI_LINK_I2S1_BE,
	DAI_LINK_I2S3_BE,
	DAI_LINK_NUM,
};

SND_SOC_DAILINK_DEFS(dl1_fe,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(dl2_fe,
		     DAILINK_COMP_ARRAY(COMP_CPU("DL2")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(vul_fe,
		     DAILINK_COMP_ARRAY(COMP_CPU("UL1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(awb_fe,
		     DAILINK_COMP_ARRAY(COMP_CPU("UL2")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(adda_be,
		     DAILINK_COMP_ARRAY(COMP_CPU("ADDA")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(i2s1_be,
		     DAILINK_COMP_ARRAY(COMP_CPU("I2S1")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(i2s3_be,
		     DAILINK_COMP_ARRAY(COMP_CPU("I2S3")),
		     DAILINK_COMP_ARRAY(COMP_DUMMY()),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_jack_pin mt6765_headset_jack_pins[] = {
	{
		.pin = "Headphone",
		.mask = SND_JACK_HEADPHONE,
	},
	{
		.pin = "Headset Mic",
		.mask = SND_JACK_MICROPHONE,
	},
};

/* The headset jack, on the link of the codec its microphone records through */
static int mt6765_mt6357_adda_init(struct snd_soc_pcm_runtime *rtd)
{
	struct mtk_soc_card_data *soc_card_data =
		snd_soc_card_get_drvdata(rtd->card);
	struct snd_soc_jack *jack =
		&soc_card_data->card_data->jacks[MT6765_JACK_HEADSET];
	int ret;

	if (!soc_card_data->accdet)
		return 0;

	ret = snd_soc_card_jack_new_pins(rtd->card, "Headset Jack",
					 SND_JACK_HEADSET | SND_JACK_BTN_0 |
					 SND_JACK_BTN_1 | SND_JACK_BTN_2 |
					 SND_JACK_BTN_3,
					 jack, mt6765_headset_jack_pins,
					 ARRAY_SIZE(mt6765_headset_jack_pins));
	if (ret)
		return dev_err_probe(rtd->dev, ret,
				     "failed to create the headset jack\n");

	/* the buttons of a headset, as Android expects them */
	snd_jack_set_key(jack->jack, SND_JACK_BTN_0, KEY_PLAYPAUSE);
	snd_jack_set_key(jack->jack, SND_JACK_BTN_1, KEY_VOICECOMMAND);
	snd_jack_set_key(jack->jack, SND_JACK_BTN_2, KEY_VOLUMEUP);
	snd_jack_set_key(jack->jack, SND_JACK_BTN_3, KEY_VOLUMEDOWN);

	ret = snd_soc_component_set_jack(soc_card_data->accdet, jack, NULL);
	if (ret)
		return dev_err_probe(rtd->dev, ret,
				     "failed to start jack detection\n");

	return 0;
}

static void mt6765_mt6357_adda_exit(struct snd_soc_pcm_runtime *rtd)
{
	struct mtk_soc_card_data *soc_card_data =
		snd_soc_card_get_drvdata(rtd->card);

	if (soc_card_data->accdet)
		snd_soc_component_set_jack(soc_card_data->accdet, NULL, NULL);
}

#define MT6765_FE_LINK(_id, _name, _stream, _comp, _dir)		\
	[DAI_LINK_##_id] = {						\
		.name = _name,						\
		.stream_name = _stream,					\
		.id = DAI_LINK_##_id,					\
		.trigger = {						\
			SND_SOC_DPCM_TRIGGER_POST,			\
			SND_SOC_DPCM_TRIGGER_POST			\
		},							\
		.dynamic = 1,						\
		._dir = 1,						\
		.dpcm_merged_rate = 1,					\
		.dpcm_merged_format = 1,				\
		.dpcm_merged_chan = 1,					\
		SND_SOC_DAILINK_REG(_comp),				\
	}

#define MT6765_I2S_BE_LINK(_id, _name, _comp)				\
	[DAI_LINK_##_id] = {						\
		.name = _name,						\
		.no_pcm = 1,						\
		.id = DAI_LINK_##_id,					\
		.playback_only = 1,					\
		.dai_fmt = SND_SOC_DAIFMT_I2S |				\
			   SND_SOC_DAIFMT_NB_NF |			\
			   SND_SOC_DAIFMT_CBC_CFC,			\
		.ignore_suspend = 1,					\
		SND_SOC_DAILINK_REG(_comp),				\
	}

static struct snd_soc_dai_link mt6765_mt6357_dai_links[] = {
	/* the stream names are those MediaTek's other cards give */
	MT6765_FE_LINK(DL1_FE, "DL1_FE", "MultiMedia1_PLayback", dl1_fe,
		       playback_only),
	MT6765_FE_LINK(DL2_FE, "DL2_FE", "MultiMedia2_PLayback", dl2_fe,
		       playback_only),
	MT6765_FE_LINK(VUL_FE, "VUL_FE", "MultiMedia1_Capture", vul_fe,
		       capture_only),
	MT6765_FE_LINK(AWB_FE, "AWB_FE", "MultiMedia2_Capture", awb_fe,
		       capture_only),
	[DAI_LINK_ADDA_BE] = {
		.name = "ADDA_BE",
		.no_pcm = 1,
		.id = DAI_LINK_ADDA_BE,
		.capture_only = 1,
		.ignore_suspend = 1,
		.init = mt6765_mt6357_adda_init,
		.exit = mt6765_mt6357_adda_exit,
		SND_SOC_DAILINK_REG(adda_be),
	},
	MT6765_I2S_BE_LINK(I2S1_BE, "I2S1_BE", i2s1_be),
	MT6765_I2S_BE_LINK(I2S3_BE, "I2S3_BE", i2s3_be),
};

static const struct snd_soc_dapm_widget mt6765_mt6357_widgets[] = {
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
	SND_SOC_DAPM_MIC("Internal Mic", NULL),
	/* the MT6357 interface's pins, muxed to it while the uplink runs */
	SND_SOC_DAPM_PINCTRL("MTKAIF Pins", "mtkaif_on", "default"),
};

static const struct snd_soc_dapm_route mt6765_mt6357_routes[] = {
	{"ADDA Capture", NULL, "MTKAIF Pins"},
};

static const struct snd_kcontrol_new mt6765_mt6357_controls[] = {
	SOC_DAPM_PIN_SWITCH("Headphone"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
	SOC_DAPM_PIN_SWITCH("Internal Mic"),
};

static struct snd_soc_card mt6765_mt6357_card = {
	.name = "mt6765-mt6357",
	.owner = THIS_MODULE,
	.dai_link = mt6765_mt6357_dai_links,
	.num_links = ARRAY_SIZE(mt6765_mt6357_dai_links),
	.dapm_widgets = mt6765_mt6357_widgets,
	.num_dapm_widgets = ARRAY_SIZE(mt6765_mt6357_widgets),
	.dapm_routes = mt6765_mt6357_routes,
	.num_dapm_routes = ARRAY_SIZE(mt6765_mt6357_routes),
	.controls = mt6765_mt6357_controls,
	.num_controls = ARRAY_SIZE(mt6765_mt6357_controls),
};

static int mt6765_mt6357_soc_probe(struct mtk_soc_card_data *soc_card_data,
				   bool legacy)
{
	struct snd_soc_card *card = soc_card_data->card_data->card;

	/* the card is described by the device tree only */
	if (legacy)
		return dev_err_probe(card->dev, -EINVAL,
				     "audio-routing missing\n");

	return snd_soc_of_parse_aux_devs(card, "mediatek,aux-devs");
}

static const struct mtk_soundcard_pdata mt6765_mt6357_pdata = {
	.card_name = "mt6765-mt6357",
	.card_data = &(struct mtk_platform_card_data) {
		.card = &mt6765_mt6357_card,
		.num_jacks = MT6765_JACK_NUM,
	},
	.soc_probe = mt6765_mt6357_soc_probe,
};

static const struct of_device_id mt6765_mt6357_dt_match[] = {
	{ .compatible = "mediatek,mt6765-mt6357-sound", .data = &mt6765_mt6357_pdata },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6765_mt6357_dt_match);

static struct platform_driver mt6765_mt6357_driver = {
	.driver = {
		.name = "mt6765-mt6357",
		.of_match_table = mt6765_mt6357_dt_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = mtk_soundcard_common_probe,
};
module_platform_driver(mt6765_mt6357_driver);

MODULE_DESCRIPTION("MediaTek MT6765 sound card with the MT6357 codec");
MODULE_AUTHOR("Iscle <albertiscle9@gmail.com>");
MODULE_LICENSE("GPL");
