// SPDX-License-Identifier: GPL-2.0-only
/*
 * es9018k2m.c -- ESS ES9018K2M SABRE32 Reference DAC ASoC codec driver
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 *
 * The ES9018K2M is a stereo 32-bit DAC controlled over I2C. Its ADDR pin
 * gives it one of two addresses, so a bus carries at most two of them; a
 * pair used in dual mono, each chip playing one channel on both of its
 * outputs, is described by one device tree node listing both addresses and
 * is driven as one component. The chips take PCM over I2S as clock
 * consumers and run from their own oscillator on XI: the DPLL and ASRC
 * (the "jitter eliminator") lock onto the incoming frame clock.
 *
 * All register references are to the ES9018K2M datasheet, revision 3.7
 * (April 22, 2021). Settings shared by all channels are written to every
 * chip; the per-channel controls are named after the channel in dual mono
 * ("Left ...", "Right ...") and are stereo controls on a single stereo
 * chip.
 *
 * Board programming, not user controls:
 *  - input fixed to I2S (reg 1 input_select = I2S, auto_input_select off),
 *    since the driver only supports the serial interface;
 *  - word length (reg 1 i2s_length) and DPLL lock edges (reg 10 stop_div)
 *    follow the stream: stop_div is 0 (16384 edges) above 96 kHz, as the
 *    register 10 description requires;
 *  - channel mapping (reg 11 ch1_sel/ch2_sel) from "ess,mono-channel";
 *  - soft start (reg 14 soft_start): outputs held at ground while the chip
 *    is programmed, ramped to AVCC/2 before the driver reports the DAC up,
 *    and ramped back to ground before RESETB and the supplies drop
 *    (Standby Mode, p. 7; Recommended Power-up Sequence, p. 27).
 *
 * Controls (shared unless noted; defaults are the datasheet's):
 *
 *  Digital Playback Volume    per channel, 0..255: -127.5..0 dB in 0.5 dB
 *                             steps (regs 15/16). Default 0 dB. The stream
 *                             volume of the audio HAL.
 *  Digital Playback Switch    per channel, soft mute through the volume
 *                             ramp (reg 7 mute). Default on (unmuted).
 *  Balance Playback Volume    stereo, 0..255: -127.5..0 dB in 0.5 dB steps,
 *                             added to the stream volume of the channel
 *                             (the attenuators clamp at -127.5 dB).
 *                             Default 0 dB.
 *  Master Trim Volume         0..0x7fffffff, linear amplitude, 0x7fffffff =
 *                             0 dBFS (regs 17-20, "Master Trim" p. 6).
 *                             Default 0 dB.
 *  FIR Filter Shape           Fast Roll-off, Slow Roll-off, Minimum Phase
 *                             (reg 7 filter_shape), Custom (regs 26-30,
 *                             "Programmable FIR filter" p. 8; allowed once
 *                             both coefficient stages are loaded).
 *                             Default Fast Roll-off.
 *  Custom Filter Stage 1 Coefficients
 *                             128 signed 24-bit coefficients of the first
 *                             interpolation stage. Default all 0.
 *  Custom Filter Stage 2 Coefficients
 *                             14 signed 24-bit coefficients, the first half
 *                             of the symmetric second stage. Default all 0.
 *  Custom Filter Stage 2 Symmetry
 *                             Sine (27 taps) or Cosine (28 taps), reg 30
 *                             even_stage2_coeff. Default Sine.
 *  IIR Bandwidth              1.0757 fs, 1.1338 fs, 1.3605 fs, 1.5873 fs
 *                             (reg 7 iir_bw), Bypass (reg 21 bypass_iir).
 *                             Default 1.0757 fs.
 *  De-emphasis                Off, 32 kHz, 44.1 kHz, 48 kHz (reg 6
 *                             deemph_bypass, deemph_sel). Default Off.
 *  DPLL I2S Bandwidth         0..15, 0 = off, 1 lowest .. 15 highest
 *                             (reg 12 dpll_bw_i2s). Default 5.
 *  DPLL DSD Bandwidth         0..15 (reg 12 dpll_bw_dsd). Default 10. Only
 *                             used with DSD input, which this driver does
 *                             not select.
 *  DPLL Lock Speed            0..15: the DPLL locks after 16384 / (n + 1)
 *                             frame clock edges (reg 10 stop_div). Used up
 *                             to 96 kHz; above, the chip needs 16384 edges.
 *                             Default 5 (2730 edges).
 *  Mute On Unlock Switch      soft mute while the DPLL is unlocked (reg 14
 *                             mute_on_lock). Default on, so that no
 *                             unlocked output reaches the jack at stream
 *                             start; the datasheet's reset value is off.
 *  Ground On Unlock Switch    ramp the outputs to ground while unlocked
 *                             (reg 14 soft_start_on_lock). Default off.
 *  THD Compensation Switch    output = in + C2 * in^2 + C3 * in^3 (reg 13
 *                             bypass_thd, inverted). Default off. The
 *                             coefficients need system-level tuning; with
 *                             C2 = C3 = 0 the compensation is the identity.
 *  THD Compensation C2        -32768..32767, second-harmonic coefficient
 *                             (regs 22/23). Default 0.
 *  THD Compensation C3        -32768..32767, third-harmonic coefficient
 *                             (regs 24/25). Default 0.
 *  Automute Time              0..255, 0 = off; automute after
 *                             2096896 / (n * 64 * fs) s of input below the
 *                             automute level (reg 4). Default 0.
 *  Automute Level             0..127: -127..0 dBFS in 1 dB steps (reg 5
 *                             automute_level, stored inverted). Default
 *                             -104 dBFS.
 *  Automute Ramp Switch       ramp the outputs to -inf dB on automute
 *                             (reg 5 automute_loopback). Default off.
 *  Volume Ramp Rate           0..7: volume and mute ramp at
 *                             0.0078125 * fs * 2^(n - 2) dB/s (reg 6
 *                             vol_rate = 7 - n). Default 5.
 *  Soft Start Time            0..20: output ramp of
 *                             4096 * 2^(n + 1) / f(XI) s (reg 14
 *                             soft_start_time). Default 10.
 *  Polarity Invert Switch     swap DAC and DACB of every channel (reg 11
 *                             ch1/ch2_analog_swap). Default off.
 *  Oscillator Bias            Full, 3/4, 1/2, 1/4 (reg 0 osc_drv). Default
 *                             Full, which the datasheet recommends.
 *  DPLL Lock                  per channel, read-only: the jitter
 *                             eliminator is locked (reg 64 lock_status).
 *  Sample Rate                read-only, Hz: frame rate measured by the
 *                             DPLL (regs 66-69), once f(XI) is known; 0
 *                             otherwise.
 *
 * The chips are powered through DAPM: on when the playback stream reaches
 * an enabled output, off when it no longer does. When a stream closes, the
 * power-down waits for the power-down delay of its DAI link (the link's
 * pmdown_time attribute in sysfs), so that a stream following within it
 * finds the chips up and programmed. The stream soft-mutes them from
 * hw_params to prepare and again before it stops, and the register settings
 * above survive power cycles in the register caches.
 *
 * f(XI) comes from the "clocks" property; without it the driver measures
 * it from the DPLL ratio once a stream of known rate has locked. The DAI
 * offers frame rates below f(XI) / 192, and at most 384 kHz with an
 * external DVDD or 192 kHz on the internal regulator. Until f(XI) is
 * known, it offers 192 kHz at most.
 */

#include <linux/bitfield.h>
#include <linux/bitmap.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/tlv.h>

/* Register map */
#define ES9018K2M_SYSTEM_SETTING	0
#define ES9018K2M_INPUT_CONFIG		1
#define ES9018K2M_AUTOMUTE_TIME		4
#define ES9018K2M_AUTOMUTE_LEVEL	5
#define ES9018K2M_DEEMPHASIS		6
#define ES9018K2M_GENERAL_SETTING	7
#define ES9018K2M_GPIO_CONFIG		8
#define ES9018K2M_MASTER_MODE		10
#define ES9018K2M_CHANNEL_MAP		11
#define ES9018K2M_DPLL			12
#define ES9018K2M_THD_COMP		13
#define ES9018K2M_SOFT_START		14
#define ES9018K2M_VOLUME1		15
#define ES9018K2M_VOLUME2		16
#define ES9018K2M_MASTER_TRIM0		17	/* LSB, up to 20 */
#define ES9018K2M_INPUT_SELECT		21
#define ES9018K2M_THD_C2_LSB		22
#define ES9018K2M_THD_C2_MSB		23
#define ES9018K2M_THD_C3_LSB		24
#define ES9018K2M_THD_C3_MSB		25
#define ES9018K2M_PROG_ADDR		26
#define ES9018K2M_PROG_COEFF0		27	/* LSB, up to 29 */
#define ES9018K2M_PROG_CONTROL		30
#define ES9018K2M_CHIP_STATUS		64
#define ES9018K2M_GPIO_STATUS		65
#define ES9018K2M_DPLL_NUM0		66	/* LSB, up to 69 */
#define ES9018K2M_MAX_REGISTER		93

/* Register 0 */
#define ES9018K2M_OSC_DRV		GENMASK(7, 4)
#define ES9018K2M_SOFT_RESET		BIT(0)
/* Register 1 */
#define ES9018K2M_I2S_LENGTH		GENMASK(7, 6)
#define ES9018K2M_I2S_LENGTH_16		0
#define ES9018K2M_I2S_LENGTH_24		1
#define ES9018K2M_I2S_LENGTH_32		2
#define ES9018K2M_I2S_MODE		GENMASK(5, 4)
#define ES9018K2M_AUTO_INPUT_SELECT	GENMASK(3, 2)
#define ES9018K2M_INPUT_SEL		GENMASK(1, 0)
/* Register 5 */
#define ES9018K2M_AUTOMUTE_LOOPBACK	BIT(7)
/* Register 6 */
#define ES9018K2M_DEEMPH_BYPASS		BIT(6)
#define ES9018K2M_DEEMPH_SEL		GENMASK(5, 4)
#define ES9018K2M_VOL_RATE		GENMASK(2, 0)
/* Register 7 */
#define ES9018K2M_FILTER_SHAPE		GENMASK(6, 5)
#define ES9018K2M_IIR_BW		GENMASK(3, 2)
#define ES9018K2M_MUTE			GENMASK(1, 0)
/* Register 10 */
#define ES9018K2M_STOP_DIV		GENMASK(3, 0)
/* Register 11 */
#define ES9018K2M_ANALOG_SWAP		GENMASK(3, 2)
#define ES9018K2M_CH_SEL		GENMASK(1, 0)
#define ES9018K2M_CH_SEL_MONO_LEFT	0x0
#define ES9018K2M_CH_SEL_STEREO		0x2
#define ES9018K2M_CH_SEL_MONO_RIGHT	0x3
/* Register 12 */
#define ES9018K2M_DPLL_BW_I2S		GENMASK(7, 4)
#define ES9018K2M_DPLL_BW_DSD		GENMASK(3, 0)
/* Register 13 */
#define ES9018K2M_BYPASS_THD		BIT(6)
/* Register 14 */
#define ES9018K2M_SOFT_START_EN		BIT(7)
#define ES9018K2M_SOFT_START_ON_LOCK	BIT(6)
#define ES9018K2M_MUTE_ON_LOCK		BIT(5)
#define ES9018K2M_SOFT_START_TIME	GENMASK(4, 0)
#define ES9018K2M_SOFT_START_TIME_MAX	20
/* Register 21 */
#define ES9018K2M_BYPASS_IIR		BIT(2)
/* Register 26 */
#define ES9018K2M_PROG_STAGE2		BIT(7)
/* Register 30 */
#define ES9018K2M_EVEN_STAGE2		BIT(2)
#define ES9018K2M_PROG_WE		BIT(1)
#define ES9018K2M_PROG_EN		BIT(0)
/* Register 64 */
#define ES9018K2M_CHIP_ID		GENMASK(4, 2)
#define ES9018K2M_CHIP_ID_ES9018K2M	4
#define ES9018K2M_LOCK_STATUS		BIT(0)

#define ES9018K2M_MAX_CHIPS		2
#define ES9018K2M_ATTEN_MAX		255
#define ES9018K2M_STAGE1_COEFFS		128
#define ES9018K2M_STAGE2_RAM		16
#define ES9018K2M_STAGE2_COEFFS		14
#define ES9018K2M_COEFF_MIN		(-(1 << 23))
#define ES9018K2M_COEFF_MAX		((1 << 23) - 1)
#define ES9018K2M_FILTER_CUSTOM		3

/*
 * f(XI) assumed until it is known: the MCLK of the datasheet's
 * characterisation conditions (Analog Performance, p. 29).
 */
#define ES9018K2M_XI_ASSUMED_HZ		27000000UL
/* MCLK must exceed 192 * FSR in PCM normal mode (System Clock, p. 7). */
#define ES9018K2M_MCLK_PER_FS		192
/*
 * The internal DVDD regulator limits XI to 50 MHz and FSR to 192 kHz; an
 * external DVDD supply raises them to 100 MHz (p. 29, note 2) and 384 kHz.
 */
#define ES9018K2M_XI_MAX_HZ		100000000UL
#define ES9018K2M_XI_MAX_INT_DVDD_HZ	50000000UL
#define ES9018K2M_MAX_RATE		384000U
#define ES9018K2M_MAX_RATE_INT_DVDD	192000U
/* highest FSR offered while f(XI) is unknown */
#define ES9018K2M_MAX_RATE_XI_UNKNOWN	192000U
/* Above 96 kHz, stop_div must be 0 (register 10). */
#define ES9018K2M_FAST_LOCK_MAX_RATE	96000

enum es9018k2m_channel {
	ES9018K2M_LEFT,
	ES9018K2M_RIGHT,
	ES9018K2M_STEREO,
};

struct es9018k2m_chip {
	struct regmap *regmap;
	enum es9018k2m_channel channel;
};

struct es9018k2m_priv {
	struct device *dev;
	struct es9018k2m_chip chip[ES9018K2M_MAX_CHIPS];
	unsigned int num_chips;

	struct regulator *vcca;
	struct regulator *avcc;
	struct regulator *dvcc;
	struct regulator *dvdd;		/* optional external core supply */
	struct gpio_descs *reset;	/* RESETB, one shared or one per chip */
	struct clk *xi;			/* optional */

	struct mutex lock;		/* everything below */
	bool powered;
	unsigned long xi_rate;		/* Hz, 0 if unknown */
	unsigned int rate;		/* stream frame rate, 0 if unknown */
	unsigned int bclk_ratio;	/* bit clocks per frame, 0 if unset */
	unsigned int volume[2];		/* control values, 255 = 0 dB */
	unsigned int balance[2];
	bool muted[2];
	bool stream_muted;
	unsigned int lock_speed;
	unsigned int filter;
	bool stage2_cosine;
	bool stage_loaded[2];
	s32 stage1[ES9018K2M_STAGE1_COEFFS];
	s32 stage2[ES9018K2M_STAGE2_COEFFS];

	struct delayed_work xi_work;
	unsigned int xi_tries;
};

/* Reset values, register descriptions p. 12-24 */
static const struct reg_default es9018k2m_reg_defaults[] = {
	{  0, 0x00 }, {  1, 0x8c }, {  2, 0x18 }, {  3, 0x10 },
	{  4, 0x00 }, {  5, 0x68 }, {  6, 0x4a }, {  7, 0x80 },
	{  8, 0x10 }, {  9, 0x22 }, { 10, 0x05 }, { 11, 0x02 },
	{ 12, 0x5a }, { 13, 0x40 }, { 14, 0x8a }, { 15, 0x00 },
	{ 16, 0x00 }, { 17, 0xff }, { 18, 0xff }, { 19, 0xff },
	{ 20, 0x7f }, { 21, 0x00 }, { 22, 0x00 }, { 23, 0x00 },
	{ 24, 0x00 }, { 25, 0x00 },
};

static bool es9018k2m_writeable_reg(struct device *dev, unsigned int reg)
{
	return reg <= ES9018K2M_PROG_CONTROL;
}

static bool es9018k2m_readable_reg(struct device *dev, unsigned int reg)
{
	return reg <= ES9018K2M_PROG_CONTROL ||
	       (reg >= ES9018K2M_CHIP_STATUS && reg <= ES9018K2M_MAX_REGISTER);
}

static bool es9018k2m_volatile_reg(struct device *dev, unsigned int reg)
{
	/*
	 * soft_reset self-clears; the filter RAM port (26-30) is a write
	 * sequence the driver replays, not state; 64 and up are status.
	 */
	return reg == ES9018K2M_SYSTEM_SETTING ? false :
	       reg >= ES9018K2M_PROG_ADDR;
}

static const struct regmap_config es9018k2m_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = ES9018K2M_MAX_REGISTER,
	.reg_defaults = es9018k2m_reg_defaults,
	.num_reg_defaults = ARRAY_SIZE(es9018k2m_reg_defaults),
	.writeable_reg = es9018k2m_writeable_reg,
	.readable_reg = es9018k2m_readable_reg,
	.volatile_reg = es9018k2m_volatile_reg,
	.cache_type = REGCACHE_MAPLE,
};

static struct es9018k2m_priv *es9018k2m_kctl_priv(struct snd_kcontrol *kcontrol)
{
	return snd_soc_component_get_drvdata(snd_soc_kcontrol_component(kcontrol));
}

/* Register helpers: shared settings live in every chip's cache. */

static int es9018k2m_update_all(struct es9018k2m_priv *priv, unsigned int reg,
				unsigned int mask, unsigned int val,
				bool *changed)
{
	unsigned int i;
	bool change;
	int ret;

	for (i = 0; i < priv->num_chips; i++) {
		ret = regmap_update_bits_check(priv->chip[i].regmap, reg, mask,
					       val, &change);
		if (ret < 0)
			return ret;
		if (changed && change)
			*changed = true;
	}

	return 0;
}

static unsigned int es9018k2m_read_cached(struct es9018k2m_priv *priv,
					  unsigned int reg)
{
	unsigned int val = 0;

	/* every chip holds the same value for shared registers */
	regmap_read(priv->chip[0].regmap, reg, &val);
	return val;
}

static unsigned long es9018k2m_xi_rate(struct es9018k2m_priv *priv)
{
	return priv->xi_rate ?: ES9018K2M_XI_ASSUMED_HZ;
}

/* Duration of the soft start ramp, register 14. */
static unsigned int es9018k2m_soft_start_us(struct es9018k2m_priv *priv)
{
	unsigned int t = FIELD_GET(ES9018K2M_SOFT_START_TIME,
				   es9018k2m_read_cached(priv,
							 ES9018K2M_SOFT_START));
	u64 cycles = 4096ULL << (min(t, ES9018K2M_SOFT_START_TIME_MAX) + 1);

	return div64_ul(cycles * USEC_PER_SEC, es9018k2m_xi_rate(priv)) + 1;
}

/* Time the volume ramp takes from 0 dB to -inf, register 6. */
static unsigned int es9018k2m_mute_ramp_us(struct es9018k2m_priv *priv)
{
	unsigned int code = FIELD_GET(ES9018K2M_VOL_RATE,
				      es9018k2m_read_cached(priv,
							    ES9018K2M_DEEMPHASIS));
	unsigned int fs = priv->rate ?: 44100;
	/* 0.0078125 * fs * 2^(5 - code) dB/s, 255 half-dB steps */
	u64 us = 255ULL * USEC_PER_SEC * 128 * (1 << code);

	return div64_ul(us, 2ULL * fs * 32) + 1;
}

/* Volume and mute */

static unsigned int es9018k2m_atten(struct es9018k2m_priv *priv,
				    unsigned int ch)
{
	unsigned int atten = (ES9018K2M_ATTEN_MAX - priv->volume[ch]) +
			     (ES9018K2M_ATTEN_MAX - priv->balance[ch]);

	return min(atten, (unsigned int)ES9018K2M_ATTEN_MAX);
}

static int es9018k2m_apply_volume(struct es9018k2m_priv *priv, bool *changed)
{
	unsigned int i, v1, v2;
	bool change;
	int ret;

	for (i = 0; i < priv->num_chips; i++) {
		struct es9018k2m_chip *chip = &priv->chip[i];

		if (chip->channel == ES9018K2M_STEREO) {
			v1 = es9018k2m_atten(priv, ES9018K2M_LEFT);
			v2 = es9018k2m_atten(priv, ES9018K2M_RIGHT);
		} else {
			v1 = v2 = es9018k2m_atten(priv, chip->channel);
		}

		ret = regmap_update_bits_check(chip->regmap, ES9018K2M_VOLUME1,
					       0xff, v1, &change);
		if (ret < 0)
			return ret;
		if (changed && change)
			*changed = true;
		ret = regmap_update_bits_check(chip->regmap, ES9018K2M_VOLUME2,
					       0xff, v2, &change);
		if (ret < 0)
			return ret;
		if (changed && change)
			*changed = true;
	}

	return 0;
}

static int es9018k2m_apply_mute(struct es9018k2m_priv *priv)
{
	unsigned int i, bits;
	int ret;

	for (i = 0; i < priv->num_chips; i++) {
		struct es9018k2m_chip *chip = &priv->chip[i];

		if (priv->stream_muted)
			bits = ES9018K2M_MUTE;
		else if (chip->channel == ES9018K2M_STEREO)
			bits = priv->muted[ES9018K2M_LEFT] |
			       priv->muted[ES9018K2M_RIGHT] << 1;
		else
			bits = priv->muted[chip->channel] ? ES9018K2M_MUTE : 0;

		ret = regmap_update_bits(chip->regmap,
					 ES9018K2M_GENERAL_SETTING,
					 ES9018K2M_MUTE, bits);
		if (ret < 0)
			return ret;
	}

	return 0;
}

static int es9018k2m_apply_lock_speed(struct es9018k2m_priv *priv,
				      bool *changed)
{
	unsigned int stop_div = priv->lock_speed;

	if (priv->rate > ES9018K2M_FAST_LOCK_MAX_RATE)
		stop_div = 0;

	return es9018k2m_update_all(priv, ES9018K2M_MASTER_MODE,
				    ES9018K2M_STOP_DIV,
				    FIELD_PREP(ES9018K2M_STOP_DIV, stop_div),
				    changed);
}

/* Programmable FIR filter, registers 26-30 */

static int es9018k2m_write_coeff(struct regmap *regmap, unsigned int addr,
				 s32 coeff)
{
	u32 c = (u32)coeff;
	int ret;

	ret = regmap_write(regmap, ES9018K2M_PROG_ADDR, addr);
	if (!ret)
		ret = regmap_write(regmap, ES9018K2M_PROG_COEFF0, c & 0xff);
	if (!ret)
		ret = regmap_write(regmap, ES9018K2M_PROG_COEFF0 + 1,
				   (c >> 8) & 0xff);
	if (!ret)
		ret = regmap_write(regmap, ES9018K2M_PROG_COEFF0 + 2,
				   (c >> 16) & 0xff);
	if (!ret)
		ret = regmap_write(regmap, ES9018K2M_PROG_CONTROL,
				   ES9018K2M_PROG_WE);
	return ret;
}

/*
 * Selects the oversampling filter on powered chips: the built-in shape of
 * register 7, or the custom coefficients, which the chips lose in reset
 * and which are loaded again here.
 */
static int es9018k2m_load_filter(struct es9018k2m_priv *priv)
{
	unsigned int i, j, control = 0;
	int ret;

	if (priv->filter != ES9018K2M_FILTER_CUSTOM) {
		for (i = 0; i < priv->num_chips; i++) {
			ret = regmap_write(priv->chip[i].regmap,
					   ES9018K2M_PROG_CONTROL, 0);
			if (ret < 0)
				return ret;
		}
		return 0;
	}

	if (priv->stage2_cosine)
		control |= ES9018K2M_EVEN_STAGE2;

	for (i = 0; i < priv->num_chips; i++) {
		struct regmap *regmap = priv->chip[i].regmap;

		for (j = 0; j < ES9018K2M_STAGE1_COEFFS; j++) {
			ret = es9018k2m_write_coeff(regmap, j, priv->stage1[j]);
			if (ret < 0)
				return ret;
		}
		/* stage 2 RAM: 14 coefficients, then two zeros */
		for (j = 0; j < ES9018K2M_STAGE2_RAM; j++) {
			s32 c = j < ES9018K2M_STAGE2_COEFFS ?
				priv->stage2[j] : 0;

			ret = es9018k2m_write_coeff(regmap,
						    ES9018K2M_PROG_STAGE2 | j,
						    c);
			if (ret < 0)
				return ret;
		}
		ret = regmap_write(regmap, ES9018K2M_PROG_CONTROL, control);
		if (ret < 0)
			return ret;
		ret = regmap_write(regmap, ES9018K2M_PROG_CONTROL,
				   control | ES9018K2M_PROG_EN);
		if (ret < 0)
			return ret;
	}

	return 0;
}

/*
 * Changes the oversampling filter while the chips may be playing. Writing
 * the coefficient RAM bypasses the filter, so the outputs are soft-muted
 * around it.
 */
static int es9018k2m_reload_filter(struct es9018k2m_priv *priv)
{
	bool was_muted = priv->stream_muted;
	int ret, ret2;

	if (!priv->powered)
		return 0;

	priv->stream_muted = true;
	ret = es9018k2m_apply_mute(priv);
	if (ret < 0)
		goto out;
	fsleep(es9018k2m_mute_ramp_us(priv));

	ret = es9018k2m_load_filter(priv);
out:
	priv->stream_muted = was_muted;
	ret2 = es9018k2m_apply_mute(priv);
	return ret ?: ret2;
}

/* Power sequencing */

static void es9018k2m_set_reset(struct es9018k2m_priv *priv, bool asserted)
{
	DECLARE_BITMAP(values, ES9018K2M_MAX_CHIPS);

	if (!priv->reset)
		return;

	if (asserted)
		bitmap_fill(values, priv->reset->ndescs);
	else
		bitmap_zero(values, priv->reset->ndescs);

	gpiod_set_array_value_cansleep(priv->reset->ndescs, priv->reset->desc,
				       priv->reset->info, values);
}

static int es9018k2m_supplies_on(struct es9018k2m_priv *priv)
{
	int ret;

	/*
	 * Recommended Power-up Sequence, p. 27: DVCC with or after VCCA and
	 * AVCC, an external DVDD with or after DVCC.
	 */
	ret = regulator_enable(priv->vcca);
	if (ret < 0)
		return ret;
	ret = regulator_enable(priv->avcc);
	if (ret < 0)
		goto err_vcca;
	ret = regulator_enable(priv->dvcc);
	if (ret < 0)
		goto err_avcc;
	if (priv->dvdd) {
		ret = regulator_enable(priv->dvdd);
		if (ret < 0)
			goto err_dvcc;
	}
	ret = clk_prepare_enable(priv->xi);
	if (ret < 0)
		goto err_dvdd;

	/* RESETB stays asserted at least 1 ms after supplies and XI settle */
	usleep_range(1000, 1500);
	es9018k2m_set_reset(priv, false);

	return 0;

err_dvdd:
	if (priv->dvdd)
		regulator_disable(priv->dvdd);
err_dvcc:
	regulator_disable(priv->dvcc);
err_avcc:
	regulator_disable(priv->avcc);
err_vcca:
	regulator_disable(priv->vcca);
	return ret;
}

static void es9018k2m_supplies_off(struct es9018k2m_priv *priv)
{
	es9018k2m_set_reset(priv, true);
	clk_disable_unprepare(priv->xi);
	if (priv->dvdd)
		regulator_disable(priv->dvdd);
	regulator_disable(priv->dvcc);
	regulator_disable(priv->avcc);
	regulator_disable(priv->vcca);
}

/*
 * The datasheet gives no time from RESETB rising to the first I2C access:
 * poll the chip ID instead of guessing a delay.
 */
static int es9018k2m_wait_ready(struct es9018k2m_priv *priv,
				struct es9018k2m_chip *chip)
{
	unsigned int status, tries;
	int ret = -ENODEV;

	for (tries = 0; tries < 20; tries++) {
		ret = regmap_read(chip->regmap, ES9018K2M_CHIP_STATUS, &status);
		if (!ret) {
			if (FIELD_GET(ES9018K2M_CHIP_ID, status) ==
			    ES9018K2M_CHIP_ID_ES9018K2M)
				return 0;
			ret = -ENODEV;
		}
		usleep_range(500, 1000);
	}

	return ret;
}

/* Writes register 14 without touching the cache, which keeps soft_start. */
static int es9018k2m_set_soft_start(struct es9018k2m_priv *priv, bool on)
{
	unsigned int i, val;
	int ret = 0;

	val = es9018k2m_read_cached(priv, ES9018K2M_SOFT_START);
	if (!on)
		val &= ~ES9018K2M_SOFT_START_EN;

	for (i = 0; i < priv->num_chips && !ret; i++) {
		regcache_cache_bypass(priv->chip[i].regmap, true);
		ret = regmap_write(priv->chip[i].regmap, ES9018K2M_SOFT_START,
				   val);
		regcache_cache_bypass(priv->chip[i].regmap, false);
	}

	return ret;
}

static void es9018k2m_cache_only(struct es9018k2m_priv *priv)
{
	unsigned int i;

	for (i = 0; i < priv->num_chips; i++) {
		regcache_cache_only(priv->chip[i].regmap, true);
		regcache_mark_dirty(priv->chip[i].regmap);
	}
}

static int es9018k2m_power_on(struct es9018k2m_priv *priv)
{
	unsigned int i;
	int ret;

	ret = es9018k2m_supplies_on(priv);
	if (ret < 0)
		return ret;

	for (i = 0; i < priv->num_chips; i++) {
		struct regmap *regmap = priv->chip[i].regmap;

		regcache_cache_only(regmap, false);
		ret = es9018k2m_wait_ready(priv, &priv->chip[i]);
		if (ret < 0)
			goto err;

		/* without RESETB the registers may hold an older setup */
		if (!priv->reset) {
			regcache_cache_bypass(regmap, true);
			ret = regmap_write(regmap, ES9018K2M_SYSTEM_SETTING,
					   ES9018K2M_SOFT_RESET);
			if (!ret)
				ret = regmap_write(regmap,
						   ES9018K2M_SYSTEM_SETTING, 0);
			regcache_cache_bypass(regmap, false);
			if (ret < 0)
				goto err;
			ret = es9018k2m_wait_ready(priv, &priv->chip[i]);
			if (ret < 0)
				goto err;
		}
	}

	/* hold the outputs at ground while the chips are programmed */
	ret = es9018k2m_set_soft_start(priv, false);
	if (ret < 0)
		goto err;

	for (i = 0; i < priv->num_chips; i++) {
		struct regmap *regmap = priv->chip[i].regmap;

		ret = regcache_sync_region(regmap, 0, ES9018K2M_SOFT_START - 1);
		if (!ret)
			ret = regcache_sync_region(regmap,
						   ES9018K2M_SOFT_START + 1,
						   ES9018K2M_THD_C3_MSB);
		if (ret < 0)
			goto err;
	}

	ret = es9018k2m_load_filter(priv);
	if (ret < 0)
		goto err;

	/* ramp the outputs to AVCC/2 and let the ramp finish */
	ret = es9018k2m_set_soft_start(priv, true);
	if (ret < 0)
		goto err;
	fsleep(es9018k2m_soft_start_us(priv));

	return 0;

err:
	es9018k2m_cache_only(priv);
	es9018k2m_supplies_off(priv);
	return ret;
}

static void es9018k2m_power_off(struct es9018k2m_priv *priv)
{
	/* Standby Mode, p. 7: ramp the outputs to ground, then RESETB low */
	if (!es9018k2m_set_soft_start(priv, false))
		fsleep(es9018k2m_soft_start_us(priv));

	es9018k2m_cache_only(priv);
	es9018k2m_supplies_off(priv);
}

static int es9018k2m_set_power(struct es9018k2m_priv *priv, bool on)
{
	int ret = 0;

	if (on == priv->powered)
		return 0;

	if (on) {
		ret = es9018k2m_power_on(priv);
		if (ret < 0)
			return ret;
	} else {
		cancel_delayed_work(&priv->xi_work);
		es9018k2m_power_off(priv);
	}

	priv->powered = on;
	return 0;
}

/* f(XI) from the DPLL: FSR = DPLL_NUM * f(XI) / 2^32 (register 69-66) */

static int es9018k2m_read_dpll_num(struct es9018k2m_chip *chip, u32 *num)
{
	unsigned int i, val, status;
	int ret;

	ret = regmap_read(chip->regmap, ES9018K2M_CHIP_STATUS, &status);
	if (ret < 0)
		return ret;
	if (!(status & ES9018K2M_LOCK_STATUS))
		return -EAGAIN;

	/* latched on the LSB read: read LSB to MSB */
	*num = 0;
	for (i = 0; i < 4; i++) {
		ret = regmap_read(chip->regmap, ES9018K2M_DPLL_NUM0 + i, &val);
		if (ret < 0)
			return ret;
		*num |= val << (8 * i);
	}

	return *num ? 0 : -EAGAIN;
}

static void es9018k2m_xi_work(struct work_struct *work)
{
	struct es9018k2m_priv *priv =
		container_of(work, struct es9018k2m_priv, xi_work.work);
	unsigned long xi;
	u32 num;
	int ret;

	mutex_lock(&priv->lock);
	if (!priv->rate || priv->xi_rate)
		goto out;

	/* the chips power up once the stream reaches an output */
	ret = priv->powered ? es9018k2m_read_dpll_num(&priv->chip[0], &num) :
			      -EAGAIN;
	if (ret == -EAGAIN && ++priv->xi_tries < 10) {
		schedule_delayed_work(&priv->xi_work, msecs_to_jiffies(500));
		goto out;
	}
	if (ret < 0)
		goto out;

	xi = div_u64((u64)priv->rate << 32, num);
	/* the chip needs 192 * fs and supports up to 100 MHz (p. 29, note 2) */
	if (xi < (unsigned long)priv->rate * ES9018K2M_MCLK_PER_FS ||
	    xi > 110000000) {
		dev_warn(priv->dev, "implausible XI of %lu Hz at %u Hz\n",
			 xi, priv->rate);
		goto out;
	}

	priv->xi_rate = xi;
	dev_info(priv->dev, "XI measured at %lu Hz\n", xi);
out:
	mutex_unlock(&priv->lock);
}

/* Controls */

/* Single register field, shared: SOC_SINGLE_EXT private value. */
static int es9018k2m_field_get(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	unsigned int mask = (1 << fls(mc->max)) - 1;
	unsigned int val;

	mutex_lock(&priv->lock);
	val = (es9018k2m_read_cached(priv, mc->reg) >> mc->shift) & mask;
	mutex_unlock(&priv->lock);

	ucontrol->value.integer.value[0] = mc->invert ? mc->max - val : val;
	return 0;
}

static int es9018k2m_field_put(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	struct soc_mixer_control *mc =
		(struct soc_mixer_control *)kcontrol->private_value;
	unsigned int mask = (1 << fls(mc->max)) - 1;
	long val = ucontrol->value.integer.value[0];
	bool changed = false;
	int ret;

	if (val < 0 || val > mc->max)
		return -EINVAL;
	if (mc->invert)
		val = mc->max - val;

	mutex_lock(&priv->lock);
	ret = es9018k2m_update_all(priv, mc->reg, mask << mc->shift,
				   val << mc->shift, &changed);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

/* Single register field enum, shared, with optional value table. */
static int es9018k2m_enum_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	struct soc_enum *e = (struct soc_enum *)kcontrol->private_value;
	unsigned int val;

	mutex_lock(&priv->lock);
	val = (es9018k2m_read_cached(priv, e->reg) >> e->shift_l) & e->mask;
	mutex_unlock(&priv->lock);

	ucontrol->value.enumerated.item[0] = snd_soc_enum_val_to_item(e, val);
	return 0;
}

static int es9018k2m_enum_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	struct soc_enum *e = (struct soc_enum *)kcontrol->private_value;
	unsigned int item = ucontrol->value.enumerated.item[0];
	bool changed = false;
	int ret;

	if (item >= e->items)
		return -EINVAL;

	mutex_lock(&priv->lock);
	ret = es9018k2m_update_all(priv, e->reg, e->mask << e->shift_l,
				   snd_soc_enum_item_to_val(e, item) << e->shift_l,
				   &changed);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

#define ES9018K2M_SINGLE(xname, reg, shift, max, invert) \
	SOC_SINGLE_EXT(xname, reg, shift, max, invert, \
		       es9018k2m_field_get, es9018k2m_field_put)

#define ES9018K2M_SINGLE_TLV(xname, reg, shift, max, invert, tlv) \
	SOC_SINGLE_EXT_TLV(xname, reg, shift, max, invert, \
			   es9018k2m_field_get, es9018k2m_field_put, tlv)

#define ES9018K2M_ENUM(xname, xenum) \
	SOC_ENUM_EXT(xname, xenum, es9018k2m_enum_get, es9018k2m_enum_put)

/* Per channel volume, balance and mute: private value = first | count << 8 */
#define ES9018K2M_CH_FIRST(pv)	((pv) & 0xff)
#define ES9018K2M_CH_COUNT(pv)	(((pv) >> 8) & 0xff)

static int es9018k2m_atten_info(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = ES9018K2M_CH_COUNT(kcontrol->private_value);
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = ES9018K2M_ATTEN_MAX;
	return 0;
}

static int es9018k2m_volume_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int first = ES9018K2M_CH_FIRST(kcontrol->private_value);
	unsigned int i, count = ES9018K2M_CH_COUNT(kcontrol->private_value);

	mutex_lock(&priv->lock);
	for (i = 0; i < count; i++)
		ucontrol->value.integer.value[i] = priv->volume[first + i];
	mutex_unlock(&priv->lock);

	return 0;
}

static int es9018k2m_volume_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int first = ES9018K2M_CH_FIRST(kcontrol->private_value);
	unsigned int i, count = ES9018K2M_CH_COUNT(kcontrol->private_value);
	bool changed = false;
	int ret;

	for (i = 0; i < count; i++)
		if (ucontrol->value.integer.value[i] < 0 ||
		    ucontrol->value.integer.value[i] > ES9018K2M_ATTEN_MAX)
			return -EINVAL;

	mutex_lock(&priv->lock);
	for (i = 0; i < count; i++) {
		if (priv->volume[first + i] != ucontrol->value.integer.value[i])
			changed = true;
		priv->volume[first + i] = ucontrol->value.integer.value[i];
	}
	ret = es9018k2m_apply_volume(priv, NULL);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

static int es9018k2m_balance_get(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->balance[ES9018K2M_LEFT];
	ucontrol->value.integer.value[1] = priv->balance[ES9018K2M_RIGHT];
	mutex_unlock(&priv->lock);

	return 0;
}

static int es9018k2m_balance_put(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	bool changed = false;
	unsigned int ch;
	int ret;

	for (ch = 0; ch < 2; ch++)
		if (ucontrol->value.integer.value[ch] < 0 ||
		    ucontrol->value.integer.value[ch] > ES9018K2M_ATTEN_MAX)
			return -EINVAL;

	mutex_lock(&priv->lock);
	for (ch = 0; ch < 2; ch++) {
		if (priv->balance[ch] != ucontrol->value.integer.value[ch])
			changed = true;
		priv->balance[ch] = ucontrol->value.integer.value[ch];
	}
	ret = es9018k2m_apply_volume(priv, NULL);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

static int es9018k2m_mute_info(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_BOOLEAN;
	uinfo->count = ES9018K2M_CH_COUNT(kcontrol->private_value);
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 1;
	return 0;
}

static int es9018k2m_mute_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int first = ES9018K2M_CH_FIRST(kcontrol->private_value);
	unsigned int i, count = ES9018K2M_CH_COUNT(kcontrol->private_value);

	mutex_lock(&priv->lock);
	for (i = 0; i < count; i++)
		ucontrol->value.integer.value[i] = !priv->muted[first + i];
	mutex_unlock(&priv->lock);

	return 0;
}

static int es9018k2m_mute_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int first = ES9018K2M_CH_FIRST(kcontrol->private_value);
	unsigned int i, count = ES9018K2M_CH_COUNT(kcontrol->private_value);
	bool changed = false;
	int ret;

	mutex_lock(&priv->lock);
	for (i = 0; i < count; i++) {
		bool muted = !ucontrol->value.integer.value[i];

		if (priv->muted[first + i] != muted)
			changed = true;
		priv->muted[first + i] = muted;
	}
	ret = es9018k2m_apply_mute(priv);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

/* Read-only DPLL lock of a chip: private value = chip index */
static int es9018k2m_lock_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	struct es9018k2m_chip *chip = &priv->chip[kcontrol->private_value];
	unsigned int status = 0;

	mutex_lock(&priv->lock);
	if (priv->powered &&
	    regmap_read(chip->regmap, ES9018K2M_CHIP_STATUS, &status) < 0)
		status = 0;
	mutex_unlock(&priv->lock);

	ucontrol->value.integer.value[0] = !!(status & ES9018K2M_LOCK_STATUS);
	return 0;
}

static int es9018k2m_rate_info(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = INT_MAX;
	return 0;
}

static int es9018k2m_rate_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	u32 num;

	ucontrol->value.integer.value[0] = 0;

	mutex_lock(&priv->lock);
	if (priv->powered && priv->xi_rate &&
	    !es9018k2m_read_dpll_num(&priv->chip[0], &num))
		/* FSR = DPLL_NUM * f(XI) / 2^32, rounded */
		ucontrol->value.integer.value[0] =
			((u64)num * priv->xi_rate + BIT_ULL(31)) >> 32;
	mutex_unlock(&priv->lock);

	return 0;
}

static int es9018k2m_trim_info(struct snd_kcontrol *kcontrol,
			       struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = 0;
	uinfo->value.integer.max = 0x7fffffff;
	return 0;
}

static int es9018k2m_trim_get(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	u32 trim = 0;
	unsigned int i;

	mutex_lock(&priv->lock);
	for (i = 0; i < 4; i++)
		trim |= es9018k2m_read_cached(priv,
					      ES9018K2M_MASTER_TRIM0 + i) << (8 * i);
	mutex_unlock(&priv->lock);

	ucontrol->value.integer.value[0] = trim;
	return 0;
}

static int es9018k2m_trim_put(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	long trim = ucontrol->value.integer.value[0];
	bool changed = false;
	unsigned int i;
	int ret = 0;

	if (trim < 0 || trim > 0x7fffffff)
		return -EINVAL;

	mutex_lock(&priv->lock);
	/* LSB first: the value is only complete once the MSB lands */
	for (i = 0; i < 4 && !ret; i++)
		ret = es9018k2m_update_all(priv, ES9018K2M_MASTER_TRIM0 + i,
					   0xff, (trim >> (8 * i)) & 0xff,
					   &changed);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

/* THD compensation coefficient: private value = LSB register */
static int es9018k2m_thd_info(struct snd_kcontrol *kcontrol,
			      struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = 1;
	uinfo->value.integer.min = S16_MIN;
	uinfo->value.integer.max = S16_MAX;
	return 0;
}

static int es9018k2m_thd_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int reg = kcontrol->private_value;
	u16 c;

	mutex_lock(&priv->lock);
	c = es9018k2m_read_cached(priv, reg) |
	    es9018k2m_read_cached(priv, reg + 1) << 8;
	mutex_unlock(&priv->lock);

	ucontrol->value.integer.value[0] = (s16)c;
	return 0;
}

static int es9018k2m_thd_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int reg = kcontrol->private_value;
	long val = ucontrol->value.integer.value[0];
	bool changed = false;
	u16 c;
	int ret;

	if (val < S16_MIN || val > S16_MAX)
		return -EINVAL;
	c = (u16)val;

	mutex_lock(&priv->lock);
	ret = es9018k2m_update_all(priv, reg, 0xff, c & 0xff, &changed);
	if (!ret)
		ret = es9018k2m_update_all(priv, reg + 1, 0xff, c >> 8,
					   &changed);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

static int es9018k2m_lock_speed_get(struct snd_kcontrol *kcontrol,
				    struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);

	mutex_lock(&priv->lock);
	ucontrol->value.integer.value[0] = priv->lock_speed;
	mutex_unlock(&priv->lock);

	return 0;
}

static int es9018k2m_lock_speed_put(struct snd_kcontrol *kcontrol,
				    struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	long val = ucontrol->value.integer.value[0];
	bool changed;
	int ret;

	if (val < 0 || val > 15)
		return -EINVAL;

	mutex_lock(&priv->lock);
	changed = priv->lock_speed != val;
	priv->lock_speed = val;
	ret = es9018k2m_apply_lock_speed(priv, NULL);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

static const char * const es9018k2m_filter_texts[] = {
	"Fast Roll-off", "Slow Roll-off", "Minimum Phase", "Custom",
};

static SOC_ENUM_SINGLE_EXT_DECL(es9018k2m_filter_enum, es9018k2m_filter_texts);

static int es9018k2m_filter_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);

	mutex_lock(&priv->lock);
	ucontrol->value.enumerated.item[0] = priv->filter;
	mutex_unlock(&priv->lock);

	return 0;
}

static int es9018k2m_filter_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int item = ucontrol->value.enumerated.item[0];
	bool was_custom;
	int ret = 0;

	if (item >= ARRAY_SIZE(es9018k2m_filter_texts))
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (item == priv->filter)
		goto out;

	/* the custom filter RAM holds nothing until it is loaded */
	if (item == ES9018K2M_FILTER_CUSTOM &&
	    !(priv->stage_loaded[0] && priv->stage_loaded[1])) {
		ret = -EINVAL;
		goto out;
	}

	was_custom = priv->filter == ES9018K2M_FILTER_CUSTOM;
	if (item != ES9018K2M_FILTER_CUSTOM) {
		ret = es9018k2m_update_all(priv, ES9018K2M_GENERAL_SETTING,
					   ES9018K2M_FILTER_SHAPE,
					   FIELD_PREP(ES9018K2M_FILTER_SHAPE,
						      item), NULL);
		if (ret < 0)
			goto out;
	}

	priv->filter = item;
	if (was_custom || item == ES9018K2M_FILTER_CUSTOM)
		ret = es9018k2m_reload_filter(priv);
	if (!ret)
		ret = 1;
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int es9018k2m_coeffs_info(struct snd_kcontrol *kcontrol,
				 struct snd_ctl_elem_info *uinfo)
{
	uinfo->type = SNDRV_CTL_ELEM_TYPE_INTEGER;
	uinfo->count = kcontrol->private_value ? ES9018K2M_STAGE2_COEFFS :
						 ES9018K2M_STAGE1_COEFFS;
	uinfo->value.integer.min = ES9018K2M_COEFF_MIN;
	uinfo->value.integer.max = ES9018K2M_COEFF_MAX;
	return 0;
}

static int es9018k2m_coeffs_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	bool stage2 = kcontrol->private_value;
	unsigned int i, count = stage2 ? ES9018K2M_STAGE2_COEFFS :
					 ES9018K2M_STAGE1_COEFFS;
	s32 *coeffs = stage2 ? priv->stage2 : priv->stage1;

	mutex_lock(&priv->lock);
	for (i = 0; i < count; i++)
		ucontrol->value.integer.value[i] = coeffs[i];
	mutex_unlock(&priv->lock);

	return 0;
}

static int es9018k2m_coeffs_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	bool stage2 = kcontrol->private_value;
	unsigned int i, count = stage2 ? ES9018K2M_STAGE2_COEFFS :
					 ES9018K2M_STAGE1_COEFFS;
	s32 *coeffs = stage2 ? priv->stage2 : priv->stage1;
	bool changed = false;
	int ret = 0;

	for (i = 0; i < count; i++)
		if (ucontrol->value.integer.value[i] < ES9018K2M_COEFF_MIN ||
		    ucontrol->value.integer.value[i] > ES9018K2M_COEFF_MAX)
			return -EINVAL;

	mutex_lock(&priv->lock);
	for (i = 0; i < count; i++) {
		if (coeffs[i] != ucontrol->value.integer.value[i])
			changed = true;
		coeffs[i] = ucontrol->value.integer.value[i];
	}
	priv->stage_loaded[stage2] = true;
	if (changed && priv->filter == ES9018K2M_FILTER_CUSTOM)
		ret = es9018k2m_reload_filter(priv);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

static const char * const es9018k2m_symmetry_texts[] = {
	"Sine (27 Taps)", "Cosine (28 Taps)",
};

static SOC_ENUM_SINGLE_EXT_DECL(es9018k2m_symmetry_enum,
				es9018k2m_symmetry_texts);

static int es9018k2m_symmetry_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);

	mutex_lock(&priv->lock);
	ucontrol->value.enumerated.item[0] = priv->stage2_cosine;
	mutex_unlock(&priv->lock);

	return 0;
}

static int es9018k2m_symmetry_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int item = ucontrol->value.enumerated.item[0];
	int ret = 0;

	if (item >= ARRAY_SIZE(es9018k2m_symmetry_texts))
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (priv->stage2_cosine != item) {
		priv->stage2_cosine = item;
		if (priv->filter == ES9018K2M_FILTER_CUSTOM)
			ret = es9018k2m_reload_filter(priv);
		if (!ret)
			ret = 1;
	}
	mutex_unlock(&priv->lock);

	return ret;
}

static const char * const es9018k2m_iir_texts[] = {
	"1.0757 fs", "1.1338 fs", "1.3605 fs", "1.5873 fs", "Bypass",
};

static SOC_ENUM_SINGLE_EXT_DECL(es9018k2m_iir_enum, es9018k2m_iir_texts);

static int es9018k2m_iir_get(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int item;

	mutex_lock(&priv->lock);
	if (es9018k2m_read_cached(priv, ES9018K2M_INPUT_SELECT) &
	    ES9018K2M_BYPASS_IIR)
		item = ARRAY_SIZE(es9018k2m_iir_texts) - 1;
	else
		item = FIELD_GET(ES9018K2M_IIR_BW,
				 es9018k2m_read_cached(priv,
						       ES9018K2M_GENERAL_SETTING));
	mutex_unlock(&priv->lock);

	ucontrol->value.enumerated.item[0] = item;
	return 0;
}

static int es9018k2m_iir_put(struct snd_kcontrol *kcontrol,
			     struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int item = ucontrol->value.enumerated.item[0];
	bool bypass = item == ARRAY_SIZE(es9018k2m_iir_texts) - 1;
	bool changed = false;
	int ret = 0;

	if (item >= ARRAY_SIZE(es9018k2m_iir_texts))
		return -EINVAL;

	mutex_lock(&priv->lock);
	if (!bypass)
		ret = es9018k2m_update_all(priv, ES9018K2M_GENERAL_SETTING,
					   ES9018K2M_IIR_BW,
					   FIELD_PREP(ES9018K2M_IIR_BW, item),
					   &changed);
	if (!ret)
		ret = es9018k2m_update_all(priv, ES9018K2M_INPUT_SELECT,
					   ES9018K2M_BYPASS_IIR,
					   bypass ? ES9018K2M_BYPASS_IIR : 0,
					   &changed);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

static const char * const es9018k2m_deemph_texts[] = {
	"Off", "32 kHz", "44.1 kHz", "48 kHz",
};

static SOC_ENUM_SINGLE_EXT_DECL(es9018k2m_deemph_enum, es9018k2m_deemph_texts);

static int es9018k2m_deemph_get(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int val;

	mutex_lock(&priv->lock);
	val = es9018k2m_read_cached(priv, ES9018K2M_DEEMPHASIS);
	mutex_unlock(&priv->lock);

	if (val & ES9018K2M_DEEMPH_BYPASS)
		ucontrol->value.enumerated.item[0] = 0;
	else
		ucontrol->value.enumerated.item[0] =
			FIELD_GET(ES9018K2M_DEEMPH_SEL, val) + 1;
	return 0;
}

static int es9018k2m_deemph_put(struct snd_kcontrol *kcontrol,
				struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int item = ucontrol->value.enumerated.item[0];
	unsigned int val;
	bool changed = false;
	int ret;

	if (item >= ARRAY_SIZE(es9018k2m_deemph_texts))
		return -EINVAL;

	if (item)
		val = FIELD_PREP(ES9018K2M_DEEMPH_SEL, item - 1);
	else
		val = ES9018K2M_DEEMPH_BYPASS;

	mutex_lock(&priv->lock);
	ret = es9018k2m_update_all(priv, ES9018K2M_DEEMPHASIS,
				   ES9018K2M_DEEMPH_BYPASS |
				   ES9018K2M_DEEMPH_SEL, val, &changed);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

static int es9018k2m_polarity_get(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	unsigned int val;

	mutex_lock(&priv->lock);
	val = es9018k2m_read_cached(priv, ES9018K2M_CHANNEL_MAP);
	mutex_unlock(&priv->lock);

	ucontrol->value.integer.value[0] = !!(val & ES9018K2M_ANALOG_SWAP);
	return 0;
}

static int es9018k2m_polarity_put(struct snd_kcontrol *kcontrol,
				  struct snd_ctl_elem_value *ucontrol)
{
	struct es9018k2m_priv *priv = es9018k2m_kctl_priv(kcontrol);
	bool changed = false;
	int ret;

	mutex_lock(&priv->lock);
	ret = es9018k2m_update_all(priv, ES9018K2M_CHANNEL_MAP,
				   ES9018K2M_ANALOG_SWAP,
				   ucontrol->value.integer.value[0] ?
				   ES9018K2M_ANALOG_SWAP : 0, &changed);
	mutex_unlock(&priv->lock);

	return ret < 0 ? ret : changed;
}

static const char * const es9018k2m_osc_texts[] = {
	"Full", "3/4", "1/2", "1/4",
};

static const unsigned int es9018k2m_osc_values[] = {
	0x0, 0x8, 0xc, 0xe,
};

static SOC_VALUE_ENUM_SINGLE_DECL(es9018k2m_osc_enum, ES9018K2M_SYSTEM_SETTING,
				  4, 0xf, es9018k2m_osc_texts,
				  es9018k2m_osc_values);

/* -127.5 dB to 0 dB in 0.5 dB steps */
static const DECLARE_TLV_DB_SCALE(es9018k2m_atten_tlv, -12750, 50, 0);
/* -127 dB to 0 dB in 1 dB steps */
static const DECLARE_TLV_DB_SCALE(es9018k2m_automute_tlv, -12700, 100, 0);
/* linear amplitude, 0x7fffffff = 0 dB */
static const DECLARE_TLV_DB_LINEAR(es9018k2m_trim_tlv, TLV_DB_GAIN_MUTE, 0);

#define ES9018K2M_CTL(xname, xinfo, xget, xput, xpv) { \
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname, \
	.info = xinfo, .get = xget, .put = xput, .private_value = xpv }

#define ES9018K2M_CTL_TLV(xname, xinfo, xget, xput, xpv, xtlv) { \
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname, \
	.access = SNDRV_CTL_ELEM_ACCESS_TLV_READ | \
		  SNDRV_CTL_ELEM_ACCESS_READWRITE, \
	.tlv.p = xtlv, .info = xinfo, .get = xget, .put = xput, \
	.private_value = xpv }

#define ES9018K2M_CTL_RO(xname, xinfo, xget, xpv) { \
	.iface = SNDRV_CTL_ELEM_IFACE_MIXER, .name = xname, \
	.access = SNDRV_CTL_ELEM_ACCESS_READ | \
		  SNDRV_CTL_ELEM_ACCESS_VOLATILE, \
	.info = xinfo, .get = xget, .private_value = xpv }

static const struct snd_kcontrol_new es9018k2m_controls[] = {
	ES9018K2M_CTL_TLV("Balance Playback Volume", es9018k2m_atten_info,
			  es9018k2m_balance_get, es9018k2m_balance_put,
			  ES9018K2M_LEFT | 2 << 8, es9018k2m_atten_tlv),
	ES9018K2M_CTL_TLV("Master Trim Volume", es9018k2m_trim_info,
			  es9018k2m_trim_get, es9018k2m_trim_put, 0,
			  es9018k2m_trim_tlv),
	ES9018K2M_CTL("Custom Filter Stage 1 Coefficients",
		      es9018k2m_coeffs_info, es9018k2m_coeffs_get,
		      es9018k2m_coeffs_put, 0),
	ES9018K2M_CTL("Custom Filter Stage 2 Coefficients",
		      es9018k2m_coeffs_info, es9018k2m_coeffs_get,
		      es9018k2m_coeffs_put, 1),
	SOC_ENUM_EXT("Custom Filter Stage 2 Symmetry", es9018k2m_symmetry_enum,
		     es9018k2m_symmetry_get, es9018k2m_symmetry_put),
	SOC_ENUM_EXT("FIR Filter Shape", es9018k2m_filter_enum,
		     es9018k2m_filter_get, es9018k2m_filter_put),
	SOC_ENUM_EXT("IIR Bandwidth", es9018k2m_iir_enum,
		     es9018k2m_iir_get, es9018k2m_iir_put),
	SOC_ENUM_EXT("De-emphasis", es9018k2m_deemph_enum,
		     es9018k2m_deemph_get, es9018k2m_deemph_put),
	ES9018K2M_SINGLE("DPLL I2S Bandwidth", ES9018K2M_DPLL, 4, 15, 0),
	ES9018K2M_SINGLE("DPLL DSD Bandwidth", ES9018K2M_DPLL, 0, 15, 0),
	SOC_SINGLE_EXT("DPLL Lock Speed", SND_SOC_NOPM, 0, 15, 0,
		       es9018k2m_lock_speed_get, es9018k2m_lock_speed_put),
	ES9018K2M_SINGLE("Mute On Unlock Switch", ES9018K2M_SOFT_START, 5, 1, 0),
	ES9018K2M_SINGLE("Ground On Unlock Switch", ES9018K2M_SOFT_START,
			 6, 1, 0),
	ES9018K2M_SINGLE("THD Compensation Switch", ES9018K2M_THD_COMP,
			 6, 1, 1),
	ES9018K2M_CTL("THD Compensation C2", es9018k2m_thd_info,
		      es9018k2m_thd_get, es9018k2m_thd_put,
		      ES9018K2M_THD_C2_LSB),
	ES9018K2M_CTL("THD Compensation C3", es9018k2m_thd_info,
		      es9018k2m_thd_get, es9018k2m_thd_put,
		      ES9018K2M_THD_C3_LSB),
	ES9018K2M_SINGLE("Automute Time", ES9018K2M_AUTOMUTE_TIME, 0, 255, 0),
	ES9018K2M_SINGLE_TLV("Automute Level", ES9018K2M_AUTOMUTE_LEVEL,
			     0, 127, 1, es9018k2m_automute_tlv),
	ES9018K2M_SINGLE("Automute Ramp Switch", ES9018K2M_AUTOMUTE_LEVEL,
			 7, 1, 0),
	ES9018K2M_SINGLE("Volume Ramp Rate", ES9018K2M_DEEMPHASIS, 0, 7, 1),
	ES9018K2M_SINGLE("Soft Start Time", ES9018K2M_SOFT_START, 0,
			 ES9018K2M_SOFT_START_TIME_MAX, 0),
	SOC_SINGLE_BOOL_EXT("Polarity Invert Switch", 0,
			    es9018k2m_polarity_get, es9018k2m_polarity_put),
	ES9018K2M_ENUM("Oscillator Bias", es9018k2m_osc_enum),
	ES9018K2M_CTL_RO("Sample Rate", es9018k2m_rate_info,
			 es9018k2m_rate_get, 0),
};

static const char * const es9018k2m_channel_names[] = {
	[ES9018K2M_LEFT] = "Left",
	[ES9018K2M_RIGHT] = "Right",
};

/* The values of ess,mono-channel */
static const char * const es9018k2m_channel_dt_names[] = {
	[ES9018K2M_LEFT] = "left",
	[ES9018K2M_RIGHT] = "right",
};

/*
 * Per-channel controls: one per channel in dual mono, named after the
 * channel; stereo controls on a stereo chip.
 */
static int es9018k2m_add_channel_controls(struct snd_soc_component *component)
{
	struct es9018k2m_priv *priv = snd_soc_component_get_drvdata(component);
	struct device *dev = component->dev;
	struct snd_kcontrol_new kctl[3];
	unsigned int i;
	int ret;

	for (i = 0; i < priv->num_chips; i++) {
		struct es9018k2m_chip *chip = &priv->chip[i];
		unsigned long pv;
		const char *pfx;

		if (chip->channel == ES9018K2M_STEREO) {
			pv = ES9018K2M_LEFT | 2 << 8;
			pfx = "";
		} else {
			pv = chip->channel | 1 << 8;
			pfx = devm_kasprintf(dev, GFP_KERNEL, "%s ",
					     es9018k2m_channel_names[chip->channel]);
			if (!pfx)
				return -ENOMEM;
		}

		kctl[0] = (struct snd_kcontrol_new)ES9018K2M_CTL_TLV(
			devm_kasprintf(dev, GFP_KERNEL,
				       "%sDigital Playback Volume", pfx),
			es9018k2m_atten_info, es9018k2m_volume_get,
			es9018k2m_volume_put, pv, es9018k2m_atten_tlv);
		kctl[1] = (struct snd_kcontrol_new)ES9018K2M_CTL(
			devm_kasprintf(dev, GFP_KERNEL,
				       "%sDigital Playback Switch", pfx),
			es9018k2m_mute_info, es9018k2m_mute_get,
			es9018k2m_mute_put, pv);
		kctl[2] = (struct snd_kcontrol_new)ES9018K2M_CTL_RO(
			devm_kasprintf(dev, GFP_KERNEL, "%sDPLL Lock", pfx),
			snd_soc_info_bool_ext, es9018k2m_lock_get, i);

		if (!kctl[0].name || !kctl[1].name || !kctl[2].name)
			return -ENOMEM;

		ret = snd_soc_add_component_controls(component, kctl,
						     ARRAY_SIZE(kctl));
		if (ret < 0)
			return ret;
	}

	return 0;
}

/* DAI, for designs that put the DAC on a DAI link */

/*
 * Highest FSR the chips take: below f(XI) / 192, within the limit of the
 * DVDD supply. While f(XI) is unknown (no "clocks" and nothing measured
 * yet), stay at 192 kHz; higher rates need both a fast enough XI and an
 * external DVDD, and are only offered once f(XI) shows they work.
 */
static unsigned int es9018k2m_max_rate(struct es9018k2m_priv *priv)
{
	unsigned int max = priv->dvdd ? ES9018K2M_MAX_RATE :
					ES9018K2M_MAX_RATE_INT_DVDD;

	if (!priv->xi_rate)
		return min(max, ES9018K2M_MAX_RATE_XI_UNKNOWN);

	return min_t(unsigned long, max,
		     (priv->xi_rate - 1) / ES9018K2M_MCLK_PER_FS);
}

static int es9018k2m_startup(struct snd_pcm_substream *substream,
			     struct snd_soc_dai *dai)
{
	struct es9018k2m_priv *priv =
		snd_soc_component_get_drvdata(dai->component);
	unsigned int max_rate;

	mutex_lock(&priv->lock);
	max_rate = es9018k2m_max_rate(priv);
	mutex_unlock(&priv->lock);

	return snd_pcm_hw_constraint_minmax(substream->runtime,
					    SNDRV_PCM_HW_PARAM_RATE, 8000,
					    max_rate);
}

static int es9018k2m_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params,
			       struct snd_soc_dai *dai)
{
	struct es9018k2m_priv *priv =
		snd_soc_component_get_drvdata(dai->component);
	unsigned int slot, length;
	int ret;

	mutex_lock(&priv->lock);

	/*
	 * i2s_length is the slot width: the chip expects
	 * DATA_CLK = 2 * i2s_length * FSR (register 1).
	 */
	slot = priv->bclk_ratio ? priv->bclk_ratio / 2 :
				  params_physical_width(params);
	switch (slot) {
	case 16:
		length = ES9018K2M_I2S_LENGTH_16;
		break;
	case 24:
		length = ES9018K2M_I2S_LENGTH_24;
		break;
	case 32:
		length = ES9018K2M_I2S_LENGTH_32;
		break;
	default:
		ret = -EINVAL;
		goto out;
	}

	priv->rate = params_rate(params);
	ret = es9018k2m_update_all(priv, ES9018K2M_INPUT_CONFIG,
				   ES9018K2M_I2S_LENGTH,
				   FIELD_PREP(ES9018K2M_I2S_LENGTH, length),
				   NULL);
	if (!ret)
		ret = es9018k2m_apply_lock_speed(priv, NULL);
	if (!ret && !priv->xi_rate) {
		/* measure f(XI) once the DPLL has locked to this stream */
		priv->xi_tries = 0;
		mod_delayed_work(system_wq, &priv->xi_work,
				 msecs_to_jiffies(500));
	}
out:
	mutex_unlock(&priv->lock);
	return ret;
}

static int es9018k2m_set_bclk_ratio(struct snd_soc_dai *dai,
				    unsigned int ratio)
{
	struct es9018k2m_priv *priv =
		snd_soc_component_get_drvdata(dai->component);

	if (ratio != 32 && ratio != 48 && ratio != 64)
		return -EINVAL;

	mutex_lock(&priv->lock);
	priv->bclk_ratio = ratio;
	mutex_unlock(&priv->lock);

	return 0;
}

static int es9018k2m_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S ||
	    (fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;

	return 0;
}

static int es9018k2m_mute_stream(struct snd_soc_dai *dai, int mute,
				 int direction)
{
	struct es9018k2m_priv *priv =
		snd_soc_component_get_drvdata(dai->component);
	int ret;

	mutex_lock(&priv->lock);
	priv->stream_muted = mute;
	ret = es9018k2m_apply_mute(priv);
	mutex_unlock(&priv->lock);

	return ret;
}

static const struct snd_soc_dai_ops es9018k2m_dai_ops = {
	.startup = es9018k2m_startup,
	.hw_params = es9018k2m_hw_params,
	.set_fmt = es9018k2m_set_fmt,
	.set_bclk_ratio = es9018k2m_set_bclk_ratio,
	.mute_stream = es9018k2m_mute_stream,
	.no_capture_mute = 1,
};

static struct snd_soc_dai_driver es9018k2m_dai = {
	.name = "es9018k2m-hifi",
	.playback = {
		.stream_name = "Playback",
		.channels_min = 2,
		.channels_max = 2,
		/* below f(XI) / 192, see es9018k2m_max_rate() */
		.rates = SNDRV_PCM_RATE_CONTINUOUS,
		.rate_min = 8000,
		.rate_max = 384000,
		.formats = SNDRV_PCM_FMTBIT_S16_LE | SNDRV_PCM_FMTBIT_S24_LE |
			   SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &es9018k2m_dai_ops,
};

/* Component */

static int es9018k2m_component_probe(struct snd_soc_component *component)
{
	return es9018k2m_add_channel_controls(component);
}

static void es9018k2m_component_remove(struct snd_soc_component *component)
{
	struct es9018k2m_priv *priv = snd_soc_component_get_drvdata(component);

	mutex_lock(&priv->lock);
	es9018k2m_set_power(priv, false);
	mutex_unlock(&priv->lock);
	cancel_delayed_work_sync(&priv->xi_work);
}

static int es9018k2m_dac_event(struct snd_soc_dapm_widget *w,
			       struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct es9018k2m_priv *priv = snd_soc_component_get_drvdata(component);
	int ret;

	mutex_lock(&priv->lock);
	ret = es9018k2m_set_power(priv, SND_SOC_DAPM_EVENT_ON(event));
	mutex_unlock(&priv->lock);

	if (ret < 0)
		dev_err(priv->dev, "failed to power up: %d\n", ret);
	return ret;
}

static const struct snd_soc_dapm_widget es9018k2m_dapm_widgets[] = {
	SND_SOC_DAPM_DAC_E("DAC", "Playback", SND_SOC_NOPM, 0, 0,
			   es9018k2m_dac_event,
			   SND_SOC_DAPM_PRE_PMU | SND_SOC_DAPM_POST_PMD),
	SND_SOC_DAPM_OUTPUT("OUT"),
};

static const struct snd_soc_dapm_route es9018k2m_dapm_routes[] = {
	{ "OUT", NULL, "DAC" },
};

static const struct snd_soc_component_driver es9018k2m_component_driver = {
	.probe			= es9018k2m_component_probe,
	.remove			= es9018k2m_component_remove,
	.controls		= es9018k2m_controls,
	.num_controls		= ARRAY_SIZE(es9018k2m_controls),
	.dapm_widgets		= es9018k2m_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(es9018k2m_dapm_widgets),
	.dapm_routes		= es9018k2m_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(es9018k2m_dapm_routes),
	.endianness		= 1,
	/* power down after the DAI link's pmdown_time, not at stream close */
	.use_pmdown_time	= 1,
};

/* Probe */

static int es9018k2m_parse_chips(struct i2c_client *i2c,
				 struct es9018k2m_priv *priv)
{
	struct device *dev = &i2c->dev;
	const char *channels[ES9018K2M_MAX_CHIPS];
	u32 regs[ES9018K2M_MAX_CHIPS];
	unsigned int i;
	int n, ret;

	n = device_property_count_u32(dev, "reg");
	if (n < 1 || n > ES9018K2M_MAX_CHIPS)
		return dev_err_probe(dev, -EINVAL, "expected 1 or 2 addresses\n");
	priv->num_chips = n;

	ret = device_property_read_u32_array(dev, "reg", regs, n);
	if (ret < 0)
		return ret;

	ret = device_property_read_string_array(dev, "ess,mono-channel",
						channels, n);
	if (ret == -EINVAL && n == 1) {
		priv->chip[0].channel = ES9018K2M_STEREO;
	} else if (ret != n) {
		return dev_err_probe(dev, ret < 0 ? ret : -EINVAL,
				     "need one ess,mono-channel per address\n");
	} else {
		for (i = 0; i < n; i++) {
			ret = match_string(es9018k2m_channel_dt_names,
					   ARRAY_SIZE(es9018k2m_channel_dt_names),
					   channels[i]);
			if (ret < 0)
				return dev_err_probe(dev, ret,
						     "invalid channel '%s'\n",
						     channels[i]);
			priv->chip[i].channel = ret;
		}
		if (n == 2 && priv->chip[0].channel == priv->chip[1].channel)
			return dev_err_probe(dev, -EINVAL,
					     "both chips on one channel\n");
	}

	for (i = 0; i < n; i++) {
		struct i2c_client *client = i2c;

		if (i) {
			client = devm_i2c_new_dummy_device(dev, i2c->adapter,
							   regs[i]);
			if (IS_ERR(client))
				return dev_err_probe(dev, PTR_ERR(client),
						     "no client at 0x%02x\n",
						     regs[i]);
		}

		priv->chip[i].regmap =
			devm_regmap_init_i2c(client, &es9018k2m_regmap_config);
		if (IS_ERR(priv->chip[i].regmap))
			return dev_err_probe(dev, PTR_ERR(priv->chip[i].regmap),
					     "failed to init regmap\n");
	}

	return 0;
}

/* Board programming, held in the register caches until power-up. */
static int es9018k2m_init_cache(struct es9018k2m_priv *priv)
{
	unsigned int i, map;
	int ret;

	for (i = 0; i < priv->num_chips; i++) {
		struct es9018k2m_chip *chip = &priv->chip[i];

		switch (chip->channel) {
		case ES9018K2M_LEFT:
			map = ES9018K2M_CH_SEL_MONO_LEFT;
			break;
		case ES9018K2M_RIGHT:
			map = ES9018K2M_CH_SEL_MONO_RIGHT;
			break;
		default:
			map = ES9018K2M_CH_SEL_STEREO;
			break;
		}

		ret = regmap_update_bits(chip->regmap, ES9018K2M_CHANNEL_MAP,
					 ES9018K2M_CH_SEL, map);
		if (ret < 0)
			return ret;
	}

	/* I2S input only, 32-bit until a stream says otherwise */
	ret = es9018k2m_update_all(priv, ES9018K2M_INPUT_CONFIG,
				   ES9018K2M_I2S_LENGTH | ES9018K2M_I2S_MODE |
				   ES9018K2M_AUTO_INPUT_SELECT |
				   ES9018K2M_INPUT_SEL,
				   FIELD_PREP(ES9018K2M_I2S_LENGTH,
					      ES9018K2M_I2S_LENGTH_32), NULL);
	if (ret < 0)
		return ret;

	ret = es9018k2m_update_all(priv, ES9018K2M_SOFT_START,
				   ES9018K2M_MUTE_ON_LOCK,
				   ES9018K2M_MUTE_ON_LOCK, NULL);
	if (ret < 0)
		return ret;

	ret = es9018k2m_apply_volume(priv, NULL);
	if (ret < 0)
		return ret;

	return es9018k2m_apply_mute(priv);
}

static int es9018k2m_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct es9018k2m_priv *priv;
	unsigned long xi_max;
	unsigned int i;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	mutex_init(&priv->lock);
	INIT_DELAYED_WORK(&priv->xi_work, es9018k2m_xi_work);
	priv->volume[0] = priv->volume[1] = ES9018K2M_ATTEN_MAX;
	priv->balance[0] = priv->balance[1] = ES9018K2M_ATTEN_MAX;
	priv->stream_muted = true;
	priv->lock_speed = FIELD_GET(ES9018K2M_STOP_DIV, 0x05);

	ret = es9018k2m_parse_chips(i2c, priv);
	if (ret < 0)
		return ret;

	priv->vcca = devm_regulator_get(dev, "vcca");
	if (IS_ERR(priv->vcca))
		return dev_err_probe(dev, PTR_ERR(priv->vcca), "no vcca\n");
	priv->avcc = devm_regulator_get(dev, "avcc");
	if (IS_ERR(priv->avcc))
		return dev_err_probe(dev, PTR_ERR(priv->avcc), "no avcc\n");
	priv->dvcc = devm_regulator_get(dev, "dvcc");
	if (IS_ERR(priv->dvcc))
		return dev_err_probe(dev, PTR_ERR(priv->dvcc), "no dvcc\n");
	priv->dvdd = devm_regulator_get_optional(dev, "dvdd");
	if (IS_ERR(priv->dvdd)) {
		if (PTR_ERR(priv->dvdd) != -ENODEV)
			return dev_err_probe(dev, PTR_ERR(priv->dvdd),
					     "no dvdd\n");
		priv->dvdd = NULL;
	}

	priv->xi = devm_clk_get_optional(dev, NULL);
	if (IS_ERR(priv->xi))
		return dev_err_probe(dev, PTR_ERR(priv->xi), "no XI clock\n");
	priv->xi_rate = clk_get_rate(priv->xi);
	xi_max = priv->dvdd ? ES9018K2M_XI_MAX_HZ : ES9018K2M_XI_MAX_INT_DVDD_HZ;
	if (priv->xi_rate > xi_max)
		dev_warn(dev, "XI of %lu Hz is above the chips' %lu Hz limit\n",
			 priv->xi_rate, xi_max);

	/* reset asserted: the chips stay in standby until powered */
	priv->reset = devm_gpiod_get_array_optional(dev, "reset",
						    GPIOD_OUT_HIGH);
	if (IS_ERR(priv->reset))
		return dev_err_probe(dev, PTR_ERR(priv->reset),
				     "failed to get reset gpios\n");
	if (priv->reset && priv->reset->ndescs != 1 &&
	    priv->reset->ndescs != priv->num_chips)
		return dev_err_probe(dev, -EINVAL,
				     "need one reset gpio, or one per chip\n");

	i2c_set_clientdata(i2c, priv);

	/* check that every chip answers with its ID, then back to standby */
	ret = es9018k2m_supplies_on(priv);
	if (ret < 0)
		return dev_err_probe(dev, ret, "failed to power up\n");
	for (i = 0; i < priv->num_chips && !ret; i++)
		ret = es9018k2m_wait_ready(priv, &priv->chip[i]);
	es9018k2m_supplies_off(priv);
	if (ret < 0)
		return dev_err_probe(dev, ret, "chip %u not found\n", i - 1);

	es9018k2m_cache_only(priv);
	ret = es9018k2m_init_cache(priv);
	if (ret < 0)
		return ret;

	return devm_snd_soc_register_component(dev,
					       &es9018k2m_component_driver,
					       &es9018k2m_dai, 1);
}

static const struct of_device_id es9018k2m_of_match[] = {
	{ .compatible = "ess,es9018k2m" },
	{ }
};
MODULE_DEVICE_TABLE(of, es9018k2m_of_match);

static const struct i2c_device_id es9018k2m_i2c_id[] = {
	{ "es9018k2m" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, es9018k2m_i2c_id);

static struct i2c_driver es9018k2m_i2c_driver = {
	.driver = {
		.name = "es9018k2m",
		.of_match_table = es9018k2m_of_match,
	},
	.probe = es9018k2m_i2c_probe,
	.id_table = es9018k2m_i2c_id,
};
module_i2c_driver(es9018k2m_i2c_driver);

MODULE_DESCRIPTION("ESS ES9018K2M DAC codec driver");
MODULE_AUTHOR("Iscle <albertiscle9@gmail.com>");
MODULE_LICENSE("GPL");
