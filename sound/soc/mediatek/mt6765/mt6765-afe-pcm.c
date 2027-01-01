// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6765 audio front end: platform driver
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 *
 * Front ends: the memory interfaces DL1 and DL2 (playback) and VUL and AWB
 * (capture), each with an interrupt of its own. Back ends: the I2S1 and
 * I2S3 output engines and the ADDA uplink from the PMIC's ADCs.
 *
 * The AFE registers live in the audsys syscon at 0x11220000, which also
 * holds the AUDIO_TOP_CON gates the audsys clock driver serves; the AFE is
 * its child and shares its regmap.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/interrupt.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/regmap.h>
#include <linux/reset.h>
#include <linux/slab.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "../common/mtk-afe-fe-dai.h"
#include "../common/mtk-afe-platform-driver.h"
#include "mt6765-afe-clk.h"
#include "mt6765-afe-common.h"
#include "mt6765-interconnection.h"
#include "mt6765-reg.h"

unsigned int mt6765_rate_transform(struct device *dev, unsigned int rate)
{
	switch (rate) {
	case 8000:
		return MT6765_AFE_RATE_8K;
	case 11025:
		return MT6765_AFE_RATE_11K;
	case 12000:
		return MT6765_AFE_RATE_12K;
	case 16000:
		return MT6765_AFE_RATE_16K;
	case 22050:
		return MT6765_AFE_RATE_22K;
	case 24000:
		return MT6765_AFE_RATE_24K;
	case 32000:
		return MT6765_AFE_RATE_32K;
	case 44100:
		return MT6765_AFE_RATE_44K;
	case 48000:
		return MT6765_AFE_RATE_48K;
	case 88200:
		return MT6765_AFE_RATE_88K;
	case 96000:
		return MT6765_AFE_RATE_96K;
	case 176400:
		return MT6765_AFE_RATE_176K;
	case 192000:
		return MT6765_AFE_RATE_192K;
	default:
		/* the DAIs advertise only the rates above */
		dev_err(dev, "unsupported rate %u\n", rate);
		return MT6765_AFE_RATE_48K;
	}
}

static const struct snd_pcm_hardware mt6765_afe_hardware = {
	.info = SNDRV_PCM_INFO_MMAP |
		SNDRV_PCM_INFO_INTERLEAVED |
		SNDRV_PCM_INFO_MMAP_VALID,
	.formats = SNDRV_PCM_FMTBIT_S16_LE |
		   SNDRV_PCM_FMTBIT_S24_LE |
		   SNDRV_PCM_FMTBIT_S32_LE,
	.period_bytes_min = 256,
	.period_bytes_max = 4 * 48 * 1024,
	.periods_min = 2,
	.periods_max = 256,
	.buffer_bytes_max = 8 * 48 * 1024,
	.fifo_size = 0,
};

static struct mtk_base_afe *mt6765_afe_of_substream(struct snd_pcm_substream *substream)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_component *component =
		snd_soc_rtdcom_lookup(rtd, AFE_PCM_NAME);

	return snd_soc_component_get_drvdata(component);
}

static int mt6765_memif_fs(struct snd_pcm_substream *substream,
			   unsigned int rate)
{
	return mt6765_rate_transform(mt6765_afe_of_substream(substream)->dev,
				     rate);
}

static int mt6765_irq_fs(struct snd_pcm_substream *substream,
			 unsigned int rate)
{
	return mt6765_rate_transform(mt6765_afe_of_substream(substream)->dev,
				     rate);
}

static bool mt6765_memif_is_playback(int id)
{
	return id == MT6765_MEMIF_DL1 || id == MT6765_MEMIF_DL2;
}

/*
 * Whether a front end of @playback's direction other than @except holds a
 * rate other than @rate. Playback front ends share the I2S engines, capture
 * ones the ADDA uplink, and neither converts rates. Called with rate_lock
 * held.
 */
static bool mt6765_rate_taken(struct mt6765_afe_private *afe_priv,
			      bool playback, int except, unsigned int rate)
{
	int i;

	for (i = 0; i < MT6765_MEMIF_NUM; i++) {
		if (i == except || mt6765_memif_is_playback(i) != playback)
			continue;
		if (afe_priv->stream_rate[i] && afe_priv->stream_rate[i] != rate)
			return true;
	}

	return false;
}

/*
 * For a back end: whether a stream of @playback's direction already runs at
 * another rate. A front end records its rate after its back ends are set up,
 * so a rate held is another stream's.
 */
bool mt6765_afe_rate_busy(struct mtk_base_afe *afe, bool playback,
			  unsigned int rate)
{
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	bool busy;

	mutex_lock(&afe_priv->rate_lock);
	busy = mt6765_rate_taken(afe_priv, playback, -1, rate);
	mutex_unlock(&afe_priv->rate_lock);

	return busy;
}

static int mt6765_fe_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	unsigned int rate = params_rate(params);
	int id = dai->id;
	int ret;

	mutex_lock(&afe_priv->rate_lock);
	if (mt6765_rate_taken(afe_priv, mt6765_memif_is_playback(id), id,
			      rate)) {
		mutex_unlock(&afe_priv->rate_lock);
		dev_dbg(afe->dev, "%s: %u Hz busy\n", dai->name, rate);
		return -EBUSY;
	}
	afe_priv->stream_rate[id] = rate;
	mutex_unlock(&afe_priv->rate_lock);

	ret = mtk_afe_fe_hw_params(substream, params, dai);
	if (ret) {
		mutex_lock(&afe_priv->rate_lock);
		afe_priv->stream_rate[id] = 0;
		mutex_unlock(&afe_priv->rate_lock);
	}

	return ret;
}

static int mt6765_fe_hw_free(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct mtk_base_afe *afe = snd_soc_dai_get_drvdata(dai);
	struct mt6765_afe_private *afe_priv = afe->platform_priv;

	mutex_lock(&afe_priv->rate_lock);
	afe_priv->stream_rate[dai->id] = 0;
	mutex_unlock(&afe_priv->rate_lock);

	return mtk_afe_fe_hw_free(substream, dai);
}

static const struct snd_soc_dai_ops mt6765_fe_ops = {
	.startup	= mtk_afe_fe_startup,
	.shutdown	= mtk_afe_fe_shutdown,
	.hw_params	= mt6765_fe_hw_params,
	.hw_free	= mt6765_fe_hw_free,
	.prepare	= mtk_afe_fe_prepare,
	.trigger	= mtk_afe_fe_trigger,
};

#define MT6765_PCM_RATES (SNDRV_PCM_RATE_8000 | SNDRV_PCM_RATE_11025 | \
			  SNDRV_PCM_RATE_12000 | SNDRV_PCM_RATE_16000 | \
			  SNDRV_PCM_RATE_22050 | SNDRV_PCM_RATE_24000 | \
			  SNDRV_PCM_RATE_32000 | SNDRV_PCM_RATE_44100 | \
			  SNDRV_PCM_RATE_48000 | SNDRV_PCM_RATE_88200 | \
			  SNDRV_PCM_RATE_96000 | SNDRV_PCM_RATE_176400 | \
			  SNDRV_PCM_RATE_192000)

#define MT6765_PCM_FORMATS (SNDRV_PCM_FMTBIT_S16_LE | \
			    SNDRV_PCM_FMTBIT_S24_LE | \
			    SNDRV_PCM_FMTBIT_S32_LE)

#define MT6765_FE_DAI(_name, _id, _dir)				\
	{							\
		.name = #_name,					\
		.id = MT6765_MEMIF_##_id,			\
		._dir = {					\
			.stream_name = #_name,			\
			.channels_min = 1,			\
			.channels_max = 2,			\
			.rates = MT6765_PCM_RATES,		\
			.formats = MT6765_PCM_FORMATS,		\
			/* the interconnect carries 24 bits */	\
			.sig_bits = 24,				\
		},						\
		.ops = &mt6765_fe_ops,				\
	}

static struct snd_soc_dai_driver mt6765_memif_dai_driver[] = {
	MT6765_FE_DAI(DL1, DL1, playback),
	MT6765_FE_DAI(DL2, DL2, playback),
	MT6765_FE_DAI(UL1, VUL, capture),
	MT6765_FE_DAI(UL2, AWB, capture),
};

/* Capture: the ADDA uplink into VUL (O09/O10) and AWB (O05/O06) */
static const struct snd_kcontrol_new memif_ul1_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH1", AFE_CONN9,
				    I_ADDA_UL_CH1, 1, 0),
};

static const struct snd_kcontrol_new memif_ul1_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH2", AFE_CONN10,
				    I_ADDA_UL_CH2, 1, 0),
};

static const struct snd_kcontrol_new memif_ul2_ch1_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH1", AFE_CONN5,
				    I_ADDA_UL_CH1, 1, 0),
};

static const struct snd_kcontrol_new memif_ul2_ch2_mix[] = {
	SOC_DAPM_SINGLE_AUTODISABLE("ADDA_UL_CH2", AFE_CONN6,
				    I_ADDA_UL_CH2, 1, 0),
};

static const struct snd_soc_dapm_widget mt6765_memif_widgets[] = {
	SND_SOC_DAPM_MIXER("UL1_CH1", SND_SOC_NOPM, 0, 0,
			   memif_ul1_ch1_mix, ARRAY_SIZE(memif_ul1_ch1_mix)),
	SND_SOC_DAPM_MIXER("UL1_CH2", SND_SOC_NOPM, 0, 0,
			   memif_ul1_ch2_mix, ARRAY_SIZE(memif_ul1_ch2_mix)),
	SND_SOC_DAPM_MIXER("UL2_CH1", SND_SOC_NOPM, 0, 0,
			   memif_ul2_ch1_mix, ARRAY_SIZE(memif_ul2_ch1_mix)),
	SND_SOC_DAPM_MIXER("UL2_CH2", SND_SOC_NOPM, 0, 0,
			   memif_ul2_ch2_mix, ARRAY_SIZE(memif_ul2_ch2_mix)),
};

static const struct snd_soc_dapm_route mt6765_memif_routes[] = {
	{"UL1", NULL, "UL1_CH1"},
	{"UL1", NULL, "UL1_CH2"},
	{"UL1_CH1", "ADDA_UL_CH1", "ADDA Capture"},
	{"UL1_CH2", "ADDA_UL_CH2", "ADDA Capture"},

	{"UL2", NULL, "UL2_CH1"},
	{"UL2", NULL, "UL2_CH2"},
	{"UL2_CH1", "ADDA_UL_CH1", "ADDA Capture"},
	{"UL2_CH2", "ADDA_UL_CH2", "ADDA Capture"},
};

#define MT6765_MEMIF(_id, _base, _cur, _end, _en, _mode, _mono, _hd, _align) \
	[MT6765_MEMIF_##_id] = {				\
		.name = #_id,					\
		.id = MT6765_MEMIF_##_id,			\
		.reg_ofs_base = (_base),			\
		.reg_ofs_cur = (_cur),				\
		.reg_ofs_end = (_end),				\
		.fs_reg = AFE_DAC_CON1,				\
		.fs_shift = (_mode),				\
		.fs_maskbit = MEMIF_MODE_MASK,			\
		.mono_reg = AFE_DAC_CON1,			\
		.mono_shift = (_mono),				\
		.enable_reg = AFE_DAC_CON0,			\
		.enable_shift = (_en),				\
		.hd_reg = AFE_MEMIF_HD_MODE,			\
		.hd_shift = (_hd),				\
		.hd_align_reg = AFE_MEMIF_HDALIGN,		\
		.hd_align_mshift = (_align),			\
		.agent_disable_reg = -1,			\
		.agent_disable_shift = -1,			\
		.msb_reg = -1,					\
		.msb_shift = -1,				\
	}

/*
 * DRAM addresses are 32 bits wide here (the DMA mask says so), which leaves
 * the *_MSB address registers alone.
 */
static const struct mtk_base_memif_data memif_data[MT6765_MEMIF_NUM] = {
	MT6765_MEMIF(DL1, AFE_DL1_BASE, AFE_DL1_CUR, AFE_DL1_END, DL1_ON_SFT,
		     DL1_MODE_SFT, DL1_DATA_SFT, DL1_HD_SFT, DL1_HD_ALIGN_SFT),
	MT6765_MEMIF(DL2, AFE_DL2_BASE, AFE_DL2_CUR, AFE_DL2_END, DL2_ON_SFT,
		     DL2_MODE_SFT, DL2_DATA_SFT, DL2_HD_SFT, DL2_HD_ALIGN_SFT),
	MT6765_MEMIF(VUL, AFE_VUL_BASE, AFE_VUL_CUR, AFE_VUL_END, VUL_ON_SFT,
		     VUL_MODE_SFT, VUL_DATA_SFT, VUL_HD_SFT, VUL_HD_ALIGN_SFT),
	MT6765_MEMIF(AWB, AFE_AWB_BASE, AFE_AWB_CUR, AFE_AWB_END, AWB_ON_SFT,
		     AWB_MODE_SFT, AWB_DATA_SFT, AWB_HD_SFT, AWB_HD_ALIGN_SFT),
};

#define MT6765_AFE_IRQ(_id, _cnt_reg)				\
	[MT6765_IRQ_##_id] = {					\
		.id = MT6765_IRQ_##_id,				\
		.irq_cnt_reg = (_cnt_reg),			\
		.irq_cnt_shift = 0,				\
		.irq_cnt_maskbit = IRQ_MCU_CNT_MASK,		\
		.irq_fs_reg = AFE_IRQ_MCU_CON1,			\
		.irq_fs_shift = 4 * (_id),			\
		.irq_fs_maskbit = IRQ_MCU_MODE_MASK,		\
		.irq_en_reg = AFE_IRQ_MCU_CON0,			\
		.irq_en_shift = (_id),				\
		.irq_clr_reg = AFE_IRQ_MCU_CLR,			\
		.irq_clr_shift = (_id),				\
	}

static const struct mtk_base_irq_data irq_data[MT6765_IRQ_NUM] = {
	MT6765_AFE_IRQ(0, AFE_IRQ_MCU_CNT0),
	MT6765_AFE_IRQ(1, AFE_IRQ_MCU_CNT1),
	MT6765_AFE_IRQ(2, AFE_IRQ_MCU_CNT2),
	MT6765_AFE_IRQ(3, AFE_IRQ_MCU_CNT3),
	MT6765_AFE_IRQ(4, AFE_IRQ_MCU_CNT4),
	MT6765_AFE_IRQ(5, AFE_IRQ_MCU_CNT5),
	MT6765_AFE_IRQ(6, AFE_IRQ_MCU_CNT6),
};

/* The AP's share of the AFE interrupts: IRQ0..6 */
#define MT6765_IRQ_MCU_EN_AP	GENMASK(MT6765_IRQ_NUM - 1, 0)

static bool mt6765_is_volatile_reg(struct device *dev, unsigned int reg)
{
	/*
	 * Registers the hardware changes, and the AUDIO_TOP_CON gates of the
	 * audsys clock driver, which must reach the hardware when written.
	 */
	switch (reg) {
	case AUDIO_TOP_CON0:
	case AUDIO_TOP_CON1:
	case AUDIO_TOP_CON3:
	case AFE_DL1_CUR:
	case AFE_DL2_CUR:
	case AFE_AWB_CUR:
	case AFE_VUL_CUR:
	case AFE_DAI_CUR:
	case AFE_MEMIF_MON0 ... AFE_MEMIF_MON9:
	case AFE_ADDA_SRC_DEBUG_MON0 ... AFE_ADDA_SRC_DEBUG_MON1:
	case AFE_ADDA_UL_SRC_MON0 ... AFE_ADDA_UL_SRC_MON1:
	case AFE_BUS_MON0:
	case AFE_MRGIF_MON0 ... AFE_I2S_MON:
	case AFE_DAC_MON:
	case AFE_VUL2_CUR:
	case AFE_IRQ0_MCU_CNT_MON ... AFE_IRQ6_MCU_CNT_MON:
	case AFE_IRQ3_MCU_CNT_MON ... AFE_IRQ4_MCU_CNT_MON:
	case AFE_IRQ_MCU_STATUS ... AFE_IRQ_MCU_CLR:
	case AFE_IRQ_MCU_MON2:
	case AFE_IRQ1_MCU_CNT_MON ... AFE_IRQ5_MCU_CNT_MON:
	case AFE_GAIN1_CUR:
	case AFE_GAIN2_CUR:
	case AFE_AWB2_CUR:
	case AFE_ADDA_MTKAIF_MON0 ... AFE_ADDA_MTKAIF_MON1:
		return true;
	default:
		return false;
	}
}

static const struct regmap_config mt6765_afe_regmap_config = {
	.reg_bits = 32,
	.reg_stride = 4,
	.val_bits = 32,

	.volatile_reg = mt6765_is_volatile_reg,

	.max_register = AFE_MAX_REGISTER,

	.cache_type = REGCACHE_FLAT,
};

/*
 * Seed the shared audsys map from reset values while the AFE clocks are on.
 * Read only the registers owned by the cache. In particular, leave live
 * counters, interrupt status and clock gates out of the reset image.
 */
static int mt6765_afe_init_cache(struct mtk_base_afe *afe)
{
	struct regmap_config config = mt6765_afe_regmap_config;
	struct reg_default *defaults __free(kfree) = NULL;
	unsigned int reg, count = 0;
	int ret;

	defaults = kcalloc(config.max_register / config.reg_stride + 1,
			   sizeof(*defaults), GFP_KERNEL);
	if (!defaults)
		return -ENOMEM;

	for (reg = 0; reg <= config.max_register; reg += config.reg_stride) {
		if (config.volatile_reg(afe->dev, reg))
			continue;

		ret = regmap_read_bypassed(afe->regmap, reg, &defaults[count].def);
		if (ret)
			return ret;
		defaults[count++].reg = reg;
	}

	/* regmap copies the defaults into its own storage. */
	config.reg_defaults = defaults;
	config.num_reg_defaults = count;
	return regmap_reinit_cache(afe->regmap, &config);
}

static irqreturn_t mt6765_afe_irq_handler(int irq, void *dev_id)
{
	struct mtk_base_afe *afe = dev_id;
	unsigned int status, mcu_en, status_mcu;
	int i, ret;

	ret = regmap_read(afe->regmap, AFE_IRQ_MCU_EN, &mcu_en);
	if (!ret)
		ret = regmap_read(afe->regmap, AFE_IRQ_MCU_STATUS, &status);
	if (ret) {
		dev_err_ratelimited(afe->dev, "failed to read IRQ status: %d\n",
				    ret);
		return IRQ_NONE;
	}

	status_mcu = status & mcu_en & AFE_IRQ_STATUS_BITS;
	if (!status_mcu)
		return IRQ_NONE;

	for (i = 0; i < MT6765_MEMIF_NUM; i++) {
		struct mtk_base_afe_memif *memif = &afe->memif[i];
		struct snd_pcm_substream *substream = memif->substream;

		if (!substream || memif->irq_usage < 0)
			continue;

		if (status_mcu &
		    BIT(afe->irqs[memif->irq_usage].irq_data->irq_en_shift))
			snd_pcm_period_elapsed(substream);
	}

	regmap_write(afe->regmap, AFE_IRQ_MCU_CLR, status_mcu);

	return IRQ_HANDLED;
}

static int mt6765_afe_runtime_suspend(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	unsigned int value;
	int ret;

	if (afe_priv->pm_runtime_bypass_reg_ctl)
		goto gates;

	/* Drain the handler before its volatile status register goes offline. */
	disable_irq(afe_priv->irq);

	regmap_clear_bits(afe->regmap, AFE_DAC_CON0, BIT(AFE_ON_SFT));

	ret = regmap_read_poll_timeout(afe->regmap, AFE_DAC_MON, value,
				       !(value & AFE_ON_RETM), 20,
				       1 * USEC_PER_SEC);
	if (ret)
		dev_warn(dev, "AFE did not stop: %d\n", ret);

	/* drop what the stop left pending, twice as the status may latch late */
	regmap_write(afe->regmap, AFE_IRQ_MCU_CLR, AFE_IRQ_STATUS_BITS);
	regmap_write(afe->regmap, AFE_IRQ_MCU_CLR, AFE_IRQ_STATUS_BITS);

gates:
	/*
	 * The gates are written through the regmap: switch them off before it
	 * goes cache only, and the bus after it has.
	 */
	mt6765_afe_disable_gates(afe);

	if (!afe_priv->pm_runtime_bypass_reg_ctl) {
		regcache_cache_only(afe->regmap, true);
		regcache_mark_dirty(afe->regmap);
	}

	mt6765_afe_disable_bus(afe);

	return 0;
}

static int mt6765_afe_runtime_resume(struct device *dev)
{
	struct mtk_base_afe *afe = dev_get_drvdata(dev);
	struct mt6765_afe_private *afe_priv = afe->platform_priv;
	int ret;

	ret = mt6765_afe_enable_bus(afe);
	if (ret)
		return ret;

	if (!afe_priv->pm_runtime_bypass_reg_ctl)
		regcache_cache_only(afe->regmap, false);

	ret = mt6765_afe_enable_gates(afe);
	if (ret)
		goto err_bus;

	if (afe_priv->pm_runtime_bypass_reg_ctl)
		return 0;

	ret = regcache_sync(afe->regmap);
	if (ret) {
		dev_err(dev, "failed to restore registers: %d\n", ret);
		goto err_gates;
	}

	regmap_set_bits(afe->regmap, AUDIO_TOP_CON0, AUDIO_TOP_DCM_EN);

	/* 32-bit samples from the CPU as 8 bits of padding and 24 of data */
	regmap_clear_bits(afe->regmap, AFE_MEMIF_MSB, CPU_HD_ALIGN);

	/* all interconnect outputs carry 24 bits */
	regmap_write(afe->regmap, AFE_CONN_24BIT, 0xffffffff);
	regmap_write(afe->regmap, AFE_CONN_24BIT_1, 0xffffffff);

	regmap_set_bits(afe->regmap, AFE_IRQ_MCU_EN, MT6765_IRQ_MCU_EN_AP);

	regmap_set_bits(afe->regmap, AFE_DAC_CON0, BIT(AFE_ON_SFT));
	enable_irq(afe_priv->irq);

	return 0;

err_gates:
	mt6765_afe_disable_gates(afe);
err_bus:
	regcache_cache_only(afe->regmap, true);
	regcache_mark_dirty(afe->regmap);
	mt6765_afe_disable_bus(afe);
	return ret;
}

/*
 * Runs once the components are gone (devres releases in reverse): stop
 * runtime PM and power down if a user left the AFE on.
 */
static void mt6765_afe_pm_off(void *data)
{
	struct device *dev = data;

	pm_runtime_disable(dev);
	if (!pm_runtime_status_suspended(dev))
		mt6765_afe_runtime_suspend(dev);
}

static int mt6765_dai_memif_register(struct mtk_base_afe *afe)
{
	struct mtk_base_afe_dai *dai;

	dai = devm_kzalloc(afe->dev, sizeof(*dai), GFP_KERNEL);
	if (!dai)
		return -ENOMEM;

	list_add(&dai->list, &afe->sub_dais);

	dai->dai_drivers = mt6765_memif_dai_driver;
	dai->num_dai_drivers = ARRAY_SIZE(mt6765_memif_dai_driver);
	dai->dapm_widgets = mt6765_memif_widgets;
	dai->num_dapm_widgets = ARRAY_SIZE(mt6765_memif_widgets);
	dai->dapm_routes = mt6765_memif_routes;
	dai->num_dapm_routes = ARRAY_SIZE(mt6765_memif_routes);

	return 0;
}

typedef int (*dai_register_cb)(struct mtk_base_afe *afe);
static const dai_register_cb dai_register_cbs[] = {
	mt6765_dai_adda_register,
	mt6765_dai_i2s_register,
	mt6765_dai_memif_register,
};

static const struct snd_soc_component_driver mt6765_afe_pcm_dai_component = {
	.name = "mt6765-afe-pcm-dai",
#ifdef CONFIG_DEBUG_FS
	.debugfs_prefix = "dai",
#endif
};

static int mt6765_afe_pcm_dev_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6765_afe_private *afe_priv;
	struct reset_control *rstc;
	struct mtk_base_afe *afe;
	int i, irq, ret;
	bool pending;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	afe = devm_kzalloc(dev, sizeof(*afe), GFP_KERNEL);
	if (!afe)
		return -ENOMEM;
	platform_set_drvdata(pdev, afe);
	afe->dev = dev;

	afe_priv = devm_kzalloc(dev, sizeof(*afe_priv), GFP_KERNEL);
	if (!afe_priv)
		return -ENOMEM;
	afe->platform_priv = afe_priv;

	ret = devm_mutex_init(dev, &afe_priv->rate_lock);
	if (ret)
		return ret;

	ret = of_reserved_mem_device_init(dev);
	if (ret) {
		dev_dbg(dev, "no reserved memory, preallocating buffers\n");
		afe->preallocate_buffers = true;
	}

	ret = mt6765_init_clock(afe);
	if (ret)
		return ret;

	afe->regmap = syscon_node_to_regmap(dev->parent->of_node);
	if (IS_ERR(afe->regmap))
		return dev_err_probe(dev, PTR_ERR(afe->regmap),
				     "failed to get the audsys regmap\n");

	ret = regmap_attach_dev(dev, afe->regmap, &mt6765_afe_regmap_config);
	if (ret)
		return dev_err_probe(dev, ret, "failed to attach the regmap\n");

	rstc = devm_reset_control_get_exclusive(dev, "audiosys");
	if (IS_ERR(rstc))
		return dev_err_probe(dev, PTR_ERR(rstc),
				     "failed to get the audiosys reset\n");

	ret = reset_control_reset(rstc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to reset audiosys\n");

	afe->memif_size = MT6765_MEMIF_NUM;
	afe->memif = devm_kcalloc(dev, afe->memif_size, sizeof(*afe->memif),
				  GFP_KERNEL);
	if (!afe->memif)
		return -ENOMEM;

	for (i = 0; i < afe->memif_size; i++) {
		afe->memif[i].data = &memif_data[i];
		afe->memif[i].irq_usage = -1;
	}

	mutex_init(&afe->irq_alloc_lock);

	afe->irqs_size = MT6765_IRQ_NUM;
	afe->irqs = devm_kcalloc(dev, afe->irqs_size, sizeof(*afe->irqs),
				 GFP_KERNEL);
	if (!afe->irqs)
		return -ENOMEM;

	for (i = 0; i < afe->irqs_size; i++)
		afe->irqs[i].irq_data = &irq_data[i];

	irq = platform_get_irq(pdev, 0);
	if (irq < 0)
		return irq;

	ret = devm_request_irq(dev, irq, mt6765_afe_irq_handler,
			       IRQF_NO_AUTOEN, "asys-isr", afe);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the IRQ\n");

	afe_priv->irq = irq;

	/*
	 * No stream exists after reset. Discard any pending interrupt saved
	 * by the distributor before the active-low input was configured.
	 */
	ret = irq_get_irqchip_state(irq, IRQCHIP_STATE_PENDING, &pending);
	if (ret)
		return dev_err_probe(dev, ret, "failed to query audio IRQ\n");
	if (pending) {
		ret = irq_set_irqchip_state(irq, IRQCHIP_STATE_PENDING, false);
		if (ret)
			return dev_err_probe(dev, ret, "failed to clear audio IRQ\n");
		dev_info(dev, "cleared pending audio IRQ after reset\n");
	}

	pm_runtime_enable(dev);
	ret = devm_add_action_or_reset(dev, mt6765_afe_pm_off, dev);
	if (ret)
		return ret;

	/* read the register defaults from the hardware, clocks on */
	afe_priv->pm_runtime_bypass_reg_ctl = true;
	ret = pm_runtime_resume_and_get(dev);
	if (ret) {
		afe_priv->pm_runtime_bypass_reg_ctl = false;
		return dev_err_probe(dev, ret, "failed to power up\n");
	}

	ret = mt6765_afe_init_cache(afe);

	pm_runtime_put_sync(dev);
	afe_priv->pm_runtime_bypass_reg_ctl = false;

	if (ret)
		return dev_err_probe(dev, ret, "failed to set up the register cache\n");

	regcache_cache_only(afe->regmap, true);
	regcache_mark_dirty(afe->regmap);

	INIT_LIST_HEAD(&afe->sub_dais);

	for (i = 0; i < ARRAY_SIZE(dai_register_cbs); i++) {
		ret = dai_register_cbs[i](afe);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to register DAIs %d\n", i);
	}

	ret = mtk_afe_combine_sub_dai(afe);
	if (ret)
		return dev_err_probe(dev, ret, "failed to combine the DAIs\n");

	afe->mtk_afe_hardware = &mt6765_afe_hardware;
	afe->memif_fs = mt6765_memif_fs;
	afe->irq_fs = mt6765_irq_fs;

	afe->runtime_resume = mt6765_afe_runtime_resume;
	afe->runtime_suspend = mt6765_afe_runtime_suspend;

	ret = devm_snd_soc_register_component(dev, &mtk_afe_pcm_platform,
					      NULL, 0);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to register the platform\n");

	ret = devm_snd_soc_register_component(dev,
					      &mt6765_afe_pcm_dai_component,
					      afe->dai_drivers,
					      afe->num_dai_drivers);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the DAIs\n");

	return 0;
}

static const struct of_device_id mt6765_afe_pcm_dt_match[] = {
	{ .compatible = "mediatek,mt6765-afe-pcm" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6765_afe_pcm_dt_match);

static const struct dev_pm_ops mt6765_afe_pm_ops = {
	RUNTIME_PM_OPS(mt6765_afe_runtime_suspend,
		       mt6765_afe_runtime_resume, NULL)
};

static struct platform_driver mt6765_afe_pcm_driver = {
	.driver = {
		.name = "mt6765-afe-pcm",
		.of_match_table = mt6765_afe_pcm_dt_match,
		.pm = pm_ptr(&mt6765_afe_pm_ops),
	},
	.probe = mt6765_afe_pcm_dev_probe,
};
module_platform_driver(mt6765_afe_pcm_driver);

MODULE_DESCRIPTION("MediaTek MT6765 ALSA SoC audio front end driver");
MODULE_AUTHOR("Iscle <albertiscle9@gmail.com>");
MODULE_LICENSE("GPL");
