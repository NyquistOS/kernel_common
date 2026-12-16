// SPDX-License-Identifier: GPL-2.0
/*
 * MediaTek MT6357 accessory detection (ACCDET)
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 *
 * Two blocks of the PMIC find out what is in the headset jack. A plug
 * comparator, EINT0, watches the jack's detect contact against 2.4 V,
 * debounces it in hardware and latches an interrupt whose polarity is
 * programmed: an insertion while the jack is empty, a removal while it is
 * not. EINT0 only follows the jack once it has been armed from forced
 * initial values ("no plug"), at init and after every removal; otherwise
 * its inputs stay stuck at "plug in" and it never fires.
 *
 * With a plug in, the ACCDET block drives MICBIAS1 onto the microphone
 * contact through an enable of its own and compares the contact with two
 * thresholds. It latches an interrupt on every debounced change of the
 * result, "AB": open (nothing loads the bias), mic (a headset microphone
 * does) or short (the contact is grounded: a three-pole plug, or a headset
 * button pressed). The voltage of a pressed button, read through the
 * PMIC's AUXADC, tells which button it is. Six seconds after an insertion
 * that showed no microphone, the ACCDET block is turned off again: it would
 * only burn MICBIAS1 into the grounded contact.
 *
 * Boards may put a switch on the two sleeve contacts, for headsets of
 * either pinout (CTIA, OMTP). A plug that grounds the microphone contact is
 * then measured with the switch both ways before it counts as a headphone.
 *
 * Both blocks run from the PMIC's 32 kHz clock and keep working through
 * system suspend, where their interrupts wake the system.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/iio/consumer.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mfd/mt6357/registers.h>
#include <linux/mfd/mt6397/core.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/nvmem-consumer.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pm_wakeup.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>
#include <sound/jack.h>
#include <sound/soc.h>

#include "mt6357-accdet.h"

/*
 * ACCDET timing, in periods of its 32768 Hz clock. The comparators run for
 * the whole of every period (on-time = period); the registers take both
 * minus one.
 */
#define MT6357_ACCDET_PWM_WIDTH		0x500
#define MT6357_ACCDET_PWM_THRESH	0x500
#define MT6357_ACCDET_RISE_DELAY	0x1f0
/* how long AB must hold before it is latched */
#define MT6357_ACCDET_DEB_SHORT		0x800	/* 62.5 ms: a plug */
#define MT6357_ACCDET_DEB_SHORT_BUTTON	0x400	/* 31.3 ms: a button press */
#define MT6357_ACCDET_DEB_MIC		0x800	/* 62.5 ms */
#define MT6357_ACCDET_DEB_OPEN		0x20	/* 1 ms */
#define MT6357_ACCDET_DEB_OPEN_HEADSET	0x3c0	/* 29.3 ms: rides over glitches */
/* settling time of the contact before the AUXADC samples it: 2.1 ms */
#define MT6357_ACCDET_DEB_AUXADC	0x44

/* EINT0 debounce codes */
#define MT6357_ACCDET_EINT0_DEB_INSERT	0xe	/* 256 ms */
#define MT6357_ACCDET_EINT0_DEB_REMOVE	0x1	/* 0.12 ms */

/*
 * The EINT0 comparator's own duty cycle. Only the bits set here are ever
 * changed from their reset values.
 */
#define MT6357_ACCDET_EINT0_PWM_CFG \
	(FIELD_PREP(MT6357_ACCDET_EINT0_PWM_THRESH_MASK, 0x6) | \
	 FIELD_PREP(MT6357_ACCDET_EINT0_PWM_WIDTH_MASK, 0x2))

/* AB, the debounced state of the two comparators on the microphone contact */
#define MT6357_ACCDET_AB_SHORT		0x0
#define MT6357_ACCDET_AB_MIC		0x1
#define MT6357_ACCDET_AB_OPEN		0x3

/* mic modes: how the microphone contact is wired to the comparators */
#define MT6357_ACCDET_MODE_PULLLOW	(MT6357_ACCDET_MICBIAS0_PULLLOW | \
					 MT6357_ACCDET_MICBIAS1_PULLLOW | \
					 MT6357_ACCDET_VIN1_PULLLOW | \
					 MT6357_ACCDET_EINT_CONFIG_ACCDET)
#define MT6357_ACCDET_MODE_ACC		MT6357_ACCDET_MODE_PULLLOW
#define MT6357_ACCDET_MODE_DCC		(MT6357_ACCDET_MODE_PULLLOW | \
					 MT6357_ACCDET_SEL)
/* the analog bits set at init: the mode, and a 2.4 V, 2 MOhm comparator */
#define MT6357_ACCDET_ANA_MASK		(MT6357_ACCDET_MODE_DCC | \
					 MT6357_ACCDET_EINT_VTH_2V0 | \
					 MT6357_ACCDET_EINT_PULLUP_500K)

/*
 * The plug comparator also watches the microphone contact (every mic mode
 * sets EINT_CONFIG_ACCDET): MICBIAS1 must pull the contact above its
 * threshold for a removal to be seen.
 */
#define MT6357_ACCDET_EINT_VTH_UV	2400000U
#define MT6357_ACCDET_MICBIAS1_DEFAULT_UV 1700000U

#define MT6357_ACCDET_NUM_BUTTONS	4
#define MT6357_ACCDET_BTN_MASK		(SND_JACK_BTN_0 | SND_JACK_BTN_1 | \
					 SND_JACK_BTN_2 | SND_JACK_BTN_3)
#define MT6357_ACCDET_JACK_MASK		(SND_JACK_HEADSET | \
					 MT6357_ACCDET_BTN_MASK)

#define MT6357_ACCDET_ACK_POLL_US	50
#define MT6357_ACCDET_ACK_TIMEOUT_US	1000
/* a removal grounds the microphone contact too: wait for EINT0 first */
#define MT6357_ACCDET_BTN_CONFIRM_MS	10
#define MT6357_ACCDET_DETECT_OFF_MS	6000
/* EINT0's insertion debounce, and a margin */
#define MT6357_ACCDET_SETTLE_MS		500
#define MT6357_ACCDET_WAKE_MS		500
/* rounds of latched interrupts handled in one go */
#define MT6357_ACCDET_MAX_ROUNDS	8

enum mt6357_accdet_state {
	/* nothing on the microphone contact, or not identified yet */
	MT6357_ACCDET_UNKNOWN,
	/* a headset microphone on the contact */
	MT6357_ACCDET_MIC,
	/* the contact grounded: a headphone, or a headset button held */
	MT6357_ACCDET_SHORT,
};

struct mt6357_accdet {
	struct device *dev;
	struct regmap *regmap;
	struct iio_channel *adc;
	struct gpio_desc *swap_gpio;
	int irq;
	int eint0_irq;
	bool wake_armed;

	unsigned int mic_mode;
	u32 btn_uv[MT6357_ACCDET_NUM_BUTTONS];
	unsigned int num_btns;
	int adc_offset_uv;
	u32 swap_mic_uv;
	u32 swap_settle_us;

	struct delayed_work btn_work;
	struct delayed_work detect_off_work;
	struct delayed_work resync_work;

	/* serialises the hardware sequences and guards the state below */
	struct mutex lock;
	struct snd_soc_jack *jack;
	bool plugged;
	bool detecting;
	bool swapped;
	enum mt6357_accdet_state state;
	int jack_status;
	int btn_status;
	/* a press seen, waiting for MT6357_ACCDET_BTN_CONFIRM_MS */
	int btn_pending;
};

static void mt6357_accdet_report(struct mt6357_accdet *priv)
{
	lockdep_assert_held(&priv->lock);

	if (priv->jack)
		snd_soc_jack_report(priv->jack,
				    priv->jack_status | priv->btn_status,
				    MT6357_ACCDET_JACK_MASK);
}

/* Acknowledge a latched interrupt: hold its clear bit until it drops */
static void mt6357_accdet_ack(struct mt6357_accdet *priv,
			      unsigned int irq_bit, unsigned int clr_bit)
{
	unsigned int val;
	int ret;

	regmap_set_bits(priv->regmap, MT6357_ACCDET_CON12, clr_bit);
	ret = regmap_read_poll_timeout(priv->regmap, MT6357_ACCDET_CON12, val,
				       !(val & irq_bit),
				       MT6357_ACCDET_ACK_POLL_US,
				       MT6357_ACCDET_ACK_TIMEOUT_US);
	regmap_clear_bits(priv->regmap, MT6357_ACCDET_CON12, clr_bit);
	if (ret)
		dev_warn(priv->dev, "interrupt %#x does not clear\n", irq_bit);
}

/* The microphone contact's voltage, offset-corrected */
static int mt6357_accdet_read_uv(struct mt6357_accdet *priv, int *uv)
{
	int ret;

	ret = iio_read_channel_processed_scale(priv->adc, uv, 1000);
	if (ret < 0)
		return ret;

	*uv = max(*uv - priv->adc_offset_uv, 0);

	return 0;
}

static void mt6357_accdet_set_eint0_debounce(struct mt6357_accdet *priv,
					     unsigned int code)
{
	regmap_update_bits(priv->regmap, MT6357_ACCDET_CON15,
			   MT6357_ACCDET_EINT0_DEBOUNCE_MASK,
			   FIELD_PREP(MT6357_ACCDET_EINT0_DEBOUNCE_MASK, code));
}

/* Point EINT0 at the jack's next transition: a removal if a plug is in */
static void mt6357_accdet_set_eint0_polarity(struct mt6357_accdet *priv,
					     bool in)
{
	regmap_assign_bits(priv->regmap, MT6357_ACCDET_CON12,
			   MT6357_ACCDET_EINT0_IRQ_POLARITY, !in);
}

/* Restart EINT0 from "no plug" and arm it for an insertion */
static void mt6357_accdet_eint0_arm(struct mt6357_accdet *priv)
{
	struct regmap *map = priv->regmap;
	unsigned int val;

	mt6357_accdet_set_eint0_debounce(priv, MT6357_ACCDET_EINT0_DEB_INSERT);

	regmap_update_bits(map, MT6357_ACCDET_CON11,
			   MT6357_ACCDET_EINT0_IVAL_CUR_IN |
			   MT6357_ACCDET_EINT0_IVAL_SAM_IN |
			   MT6357_ACCDET_EINT0_IVAL_MEM_IN |
			   MT6357_ACCDET_EINT0_IVAL_SEL,
			   MT6357_ACCDET_EINT0_IVAL_SEL);
	regmap_set_bits(map, MT6357_ACCDET_CON1, MT6357_ACCDET_EINT0_SEQ_INIT);

	mt6357_accdet_set_eint0_polarity(priv, false);
	/* set along with every arming by MediaTek's firmware */
	regmap_set_bits(map, MT6357_AUDENC_ANA_CON6, MT6357_ACCDET_EINT_SPARE);

	/* the sequencer loads the initial values on its 32 kHz clock */
	usleep_range(2000, 3000);
	if (!regmap_read(map, MT6357_ACCDET_CON18, &val) &&
	    (val & (MT6357_ACCDET_EINT0_CUR_IN | MT6357_ACCDET_EINT0_SAM_IN |
		    MT6357_ACCDET_EINT0_MEM_IN)))
		dev_warn(priv->dev, "EINT0 did not take its initial values\n");

	regmap_clear_bits(map, MT6357_ACCDET_CON1, MT6357_ACCDET_EINT0_SEQ_INIT);
}

/* Power MICBIAS1 onto the microphone contact and start comparing it */
static void mt6357_accdet_start(struct mt6357_accdet *priv)
{
	struct regmap *map = priv->regmap;

	/* restart the state machine from its initial state */
	regmap_set_bits(map, MT6357_ACCDET_CON1, MT6357_ACCDET_SEQ_INIT);
	usleep_range(2000, 3000);
	regmap_clear_bits(map, MT6357_ACCDET_CON1, MT6357_ACCDET_SEQ_INIT);
	usleep_range(1000, 1500);

	regmap_write(map, MT6357_ACCDET_CON6, MT6357_ACCDET_DEB_SHORT);
	regmap_write(map, MT6357_ACCDET_CON7, MT6357_ACCDET_DEB_MIC);
	regmap_write(map, MT6357_ACCDET_CON9, MT6357_ACCDET_DEB_OPEN);
	regmap_write(map, MT6357_ACCDET_CON10, MT6357_ACCDET_DEB_AUXADC);

	/* comparators, thresholds and bias stay on between PWM periods */
	regmap_set_bits(map, MT6357_ACCDET_CON2,
			MT6357_ACCDET_CMP_PWM_IDLE | MT6357_ACCDET_VTH_PWM_IDLE |
			MT6357_ACCDET_MBIAS_PWM_IDLE |
			MT6357_ACCDET_EINT0_PWM_IDLE);
	regmap_set_bits(map, MT6357_ACCDET_CON2,
			MT6357_ACCDET_CMP_PWM_EN | MT6357_ACCDET_VTH_PWM_EN |
			MT6357_ACCDET_MBIAS_PWM_EN);
	regmap_set_bits(map, MT6357_ACCDET_CON1, MT6357_ACCDET_EN);

	priv->detecting = true;
}

static void mt6357_accdet_stop(struct mt6357_accdet *priv)
{
	struct regmap *map = priv->regmap;

	regmap_clear_bits(map, MT6357_ACCDET_CON2,
			  MT6357_ACCDET_CMP_PWM_IDLE |
			  MT6357_ACCDET_VTH_PWM_IDLE |
			  MT6357_ACCDET_MBIAS_PWM_IDLE);
	mt6357_accdet_ack(priv, MT6357_ACCDET_IRQ, MT6357_ACCDET_IRQ_CLR);

	regmap_write(map, MT6357_ACCDET_CON6, MT6357_ACCDET_DEB_SHORT);
	regmap_write(map, MT6357_ACCDET_CON9, MT6357_ACCDET_DEB_OPEN);

	regmap_clear_bits(map, MT6357_ACCDET_CON1, MT6357_ACCDET_EN);
	regmap_clear_bits(map, MT6357_ACCDET_CON2,
			  MT6357_ACCDET_CMP_PWM_EN | MT6357_ACCDET_VTH_PWM_EN |
			  MT6357_ACCDET_MBIAS_PWM_EN);

	priv->detecting = false;
}

static void mt6357_accdet_plug_in(struct mt6357_accdet *priv)
{
	priv->plugged = true;
	priv->state = MT6357_ACCDET_UNKNOWN;

	mt6357_accdet_set_eint0_debounce(priv, MT6357_ACCDET_EINT0_DEB_REMOVE);
	mt6357_accdet_start(priv);

	/* stay up to the end of the grace period of a headphone's bias */
	mod_delayed_work(system_power_efficient_wq, &priv->detect_off_work,
			 msecs_to_jiffies(MT6357_ACCDET_DETECT_OFF_MS));
	pm_wakeup_event(priv->dev, MT6357_ACCDET_DETECT_OFF_MS +
			MT6357_ACCDET_WAKE_MS);
}

static void mt6357_accdet_plug_out(struct mt6357_accdet *priv)
{
	priv->plugged = false;
	cancel_delayed_work(&priv->detect_off_work);
	cancel_delayed_work(&priv->btn_work);
	priv->btn_pending = 0;

	mt6357_accdet_stop(priv);

	priv->state = MT6357_ACCDET_UNKNOWN;
	priv->jack_status = 0;
	priv->btn_status = 0;
	mt6357_accdet_report(priv);

	/* the next plug starts from the switch's rest position */
	if (priv->swap_gpio) {
		gpiod_set_value_cansleep(priv->swap_gpio, 0);
		priv->swapped = false;
	}

	mt6357_accdet_eint0_arm(priv);
}

/* Follow EINT0's debounced view of the jack */
static void mt6357_accdet_eint0_event(struct mt6357_accdet *priv, bool ack)
{
	unsigned int val;
	bool in;
	int ret;

	ret = regmap_read(priv->regmap, MT6357_ACCDET_CON18, &val);
	if (ret) {
		if (ack)
			mt6357_accdet_ack(priv, MT6357_ACCDET_EINT0_IRQ,
					  MT6357_ACCDET_EINT0_IRQ_CLR);
		return;
	}
	in = val & MT6357_ACCDET_EINT0_MEM_IN;

	/* re-armed for the next transition before the acknowledgement */
	mt6357_accdet_set_eint0_polarity(priv, in);
	if (ack)
		mt6357_accdet_ack(priv, MT6357_ACCDET_EINT0_IRQ,
				  MT6357_ACCDET_EINT0_IRQ_CLR);

	if (in == priv->plugged)
		return;

	if (in)
		mt6357_accdet_plug_in(priv);
	else
		mt6357_accdet_plug_out(priv);
}

/*
 * Look for a microphone with the mic/ground switch in its other position,
 * then back in this one. Leaves the switch where a microphone was found.
 */
static bool mt6357_accdet_find_mic(struct mt6357_accdet *priv)
{
	const bool pos[] = { !priv->swapped, priv->swapped };
	unsigned int i;
	int uv;

	if (!priv->swap_gpio)
		return false;

	for (i = 0; i < ARRAY_SIZE(pos); i++) {
		if (gpiod_set_value_cansleep(priv->swap_gpio, pos[i]))
			continue;
		priv->swapped = pos[i];
		fsleep(priv->swap_settle_us);

		if (!mt6357_accdet_read_uv(priv, &uv) &&
		    uv >= priv->swap_mic_uv)
			return true;
	}

	return false;
}

static void mt6357_accdet_headset(struct mt6357_accdet *priv)
{
	priv->state = MT6357_ACCDET_MIC;
	priv->jack_status = SND_JACK_HEADSET;

	/* a press is shorter than a plug, and the contact may glitch open */
	regmap_write(priv->regmap, MT6357_ACCDET_CON6,
		     MT6357_ACCDET_DEB_SHORT_BUTTON);
	regmap_write(priv->regmap, MT6357_ACCDET_CON9,
		     MT6357_ACCDET_DEB_OPEN_HEADSET);

	/* the detection now serves the buttons: keep it on */
	cancel_delayed_work(&priv->detect_off_work);
}

static void mt6357_accdet_button_down(struct mt6357_accdet *priv)
{
	unsigned int i;
	int ret, uv;

	ret = mt6357_accdet_read_uv(priv, &uv);
	if (ret) {
		dev_warn_ratelimited(priv->dev,
				     "cannot read the button voltage: %d\n",
				     ret);
		return;
	}

	for (i = 0; i < priv->num_btns; i++) {
		if (uv < priv->btn_uv[i]) {
			priv->btn_pending = SND_JACK_BTN_0 >> i;
			mod_delayed_work(system_power_efficient_wq,
					 &priv->btn_work,
					 msecs_to_jiffies(MT6357_ACCDET_BTN_CONFIRM_MS));
			return;
		}
	}
}

/*
 * The microphone contact left the grounded state. Back to "mic", it was a
 * press for sure, even one too short to have been confirmed yet.
 */
static void mt6357_accdet_button_up(struct mt6357_accdet *priv, bool pressed)
{
	cancel_delayed_work(&priv->btn_work);

	if (pressed && priv->btn_pending) {
		priv->btn_status = priv->btn_pending;
		mt6357_accdet_report(priv);
	}

	priv->btn_pending = 0;
	priv->btn_status = 0;
}

/* Follow AB, the state of the microphone contact */
static void mt6357_accdet_ab_event(struct mt6357_accdet *priv)
{
	unsigned int val, ab;

	if (regmap_read(priv->regmap, MT6357_ACCDET_CON14, &val))
		return;
	ab = FIELD_GET(MT6357_ACCDET_MEM_IN_MASK, val);

	switch (priv->state) {
	case MT6357_ACCDET_UNKNOWN:
		if (ab == MT6357_ACCDET_AB_MIC) {
			mt6357_accdet_headset(priv);
		} else if (ab == MT6357_ACCDET_AB_SHORT) {
			if (mt6357_accdet_find_mic(priv)) {
				mt6357_accdet_headset(priv);
			} else {
				priv->state = MT6357_ACCDET_SHORT;
				priv->jack_status = SND_JACK_HEADPHONE;
			}
		}
		break;
	case MT6357_ACCDET_MIC:
		if (ab == MT6357_ACCDET_AB_SHORT) {
			priv->state = MT6357_ACCDET_SHORT;
			mt6357_accdet_button_down(priv);
		} else if (ab == MT6357_ACCDET_AB_OPEN) {
			priv->state = MT6357_ACCDET_UNKNOWN;
		}
		break;
	case MT6357_ACCDET_SHORT:
		if (ab == MT6357_ACCDET_AB_MIC) {
			/* a button released, or a slow insertion completed */
			mt6357_accdet_button_up(priv, true);
			mt6357_accdet_headset(priv);
		} else if (ab == MT6357_ACCDET_AB_OPEN) {
			mt6357_accdet_button_up(priv, false);
			priv->state = MT6357_ACCDET_UNKNOWN;
		}
		break;
	}

	mt6357_accdet_report(priv);
}

/* Handle the latched interrupts, EINT0 first: a removal trumps the rest */
static bool mt6357_accdet_process(struct mt6357_accdet *priv)
{
	bool handled = false;
	unsigned int val;
	int i;

	lockdep_assert_held(&priv->lock);

	for (i = 0; i < MT6357_ACCDET_MAX_ROUNDS; i++) {
		if (regmap_read(priv->regmap, MT6357_ACCDET_CON12, &val))
			break;

		if (val & MT6357_ACCDET_EINT0_IRQ) {
			mt6357_accdet_eint0_event(priv, true);
		} else if (val & MT6357_ACCDET_IRQ) {
			mt6357_accdet_ack(priv, MT6357_ACCDET_IRQ,
					  MT6357_ACCDET_IRQ_CLR);
			if (priv->detecting)
				mt6357_accdet_ab_event(priv);
		} else {
			break;
		}

		handled = true;
	}

	return handled;
}

static irqreturn_t mt6357_accdet_irq(int irq, void *data)
{
	struct mt6357_accdet *priv = data;
	bool handled;

	mutex_lock(&priv->lock);
	handled = mt6357_accdet_process(priv);
	mutex_unlock(&priv->lock);

	if (handled)
		pm_wakeup_event(priv->dev, MT6357_ACCDET_WAKE_MS);

	return IRQ_RETVAL(handled);
}

static void mt6357_accdet_btn_work(struct work_struct *work)
{
	struct mt6357_accdet *priv = container_of(to_delayed_work(work),
						  struct mt6357_accdet,
						  btn_work);
	unsigned int val;

	mutex_lock(&priv->lock);
	if (priv->btn_pending) {
		/* EINT0 has fired meanwhile: a removal, not a press */
		if (!regmap_read(priv->regmap, MT6357_ACCDET_CON12, &val) &&
		    !(val & MT6357_ACCDET_EINT0_IRQ)) {
			priv->btn_status = priv->btn_pending;
			mt6357_accdet_report(priv);
		}
		priv->btn_pending = 0;
	}
	mutex_unlock(&priv->lock);
}

static void mt6357_accdet_detect_off_work(struct work_struct *work)
{
	struct mt6357_accdet *priv = container_of(to_delayed_work(work),
						  struct mt6357_accdet,
						  detect_off_work);

	mutex_lock(&priv->lock);
	/* nothing to do if a later insertion has rescheduled it */
	if (!delayed_work_pending(&priv->detect_off_work) &&
	    priv->plugged && priv->detecting &&
	    !(priv->jack_status & SND_JACK_MICROPHONE))
		mt6357_accdet_stop(priv);
	mutex_unlock(&priv->lock);
}

/*
 * Catch up with the hardware: interrupts latched while they could not be
 * delivered, and a jack state EINT0 has settled on without firing.
 */
static void mt6357_accdet_resync_work(struct work_struct *work)
{
	struct mt6357_accdet *priv = container_of(to_delayed_work(work),
						  struct mt6357_accdet,
						  resync_work);

	mutex_lock(&priv->lock);
	mt6357_accdet_process(priv);
	mt6357_accdet_eint0_event(priv, false);
	mutex_unlock(&priv->lock);
}

static void mt6357_accdet_hw_init(struct mt6357_accdet *priv)
{
	struct regmap *map = priv->regmap;

	regmap_clear_bits(map, MT6357_AUD_TOP_CKPDN_CON0, MT6357_ACCDET_CK_PDN);
	regmap_set_bits(map, MT6357_AUD_TOP_RST_CON0, MT6357_ACCDET_RST);
	regmap_clear_bits(map, MT6357_AUD_TOP_RST_CON0, MT6357_ACCDET_RST);

	regmap_write(map, MT6357_ACCDET_CON3, MT6357_ACCDET_PWM_WIDTH - 1);
	regmap_write(map, MT6357_ACCDET_CON4, MT6357_ACCDET_PWM_THRESH - 1);
	regmap_write(map, MT6357_ACCDET_CON5, MT6357_ACCDET_FALL_DELAY |
		     FIELD_PREP(MT6357_ACCDET_RISE_DELAY_MASK,
				MT6357_ACCDET_RISE_DELAY));

	regmap_update_bits(map, MT6357_AUDENC_ANA_CON10, MT6357_ACCDET_ANA_MASK,
			   priv->mic_mode);
	regmap_set_bits(map, MT6357_AUDENC_ANA_CON6,
			MT6357_ACCDET_FSTDSCHRG_IMPR_EN |
			MT6357_ACCDET_FSTDSCHRG_ANALOG_DIR_EN);

	regmap_set_bits(map, MT6357_ACCDET_CON15, MT6357_ACCDET_EINT0_PWM_CFG);
	regmap_set_bits(map, MT6357_ACCDET_CON2,
			MT6357_ACCDET_EINT0_PWM_EN | MT6357_ACCDET_EINT0_PWM_IDLE);
	regmap_set_bits(map, MT6357_ACCDET_CON1, MT6357_ACCDET_EINT0_EN);

	/* sequenced by software, with the digital fast discharge */
	regmap_update_bits(map, MT6357_ACCDET_CON24,
			   MT6357_ACCDET_HWMODE_SEL | MT6357_ACCDET_FAST_DISCHARGE,
			   MT6357_ACCDET_FAST_DISCHARGE);

	mt6357_accdet_eint0_arm(priv);
}

static void mt6357_accdet_teardown(void *data)
{
	struct mt6357_accdet *priv = data;

	/* in this order: each may queue the next */
	cancel_delayed_work_sync(&priv->resync_work);
	cancel_delayed_work_sync(&priv->btn_work);
	cancel_delayed_work_sync(&priv->detect_off_work);

	mutex_lock(&priv->lock);
	mt6357_accdet_stop(priv);
	regmap_clear_bits(priv->regmap, MT6357_ACCDET_CON1,
			  MT6357_ACCDET_EINT0_EN);
	regmap_clear_bits(priv->regmap, MT6357_ACCDET_CON2,
			  MT6357_ACCDET_EINT0_PWM_EN |
			  MT6357_ACCDET_EINT0_PWM_IDLE);
	mutex_unlock(&priv->lock);
}

static int mt6357_accdet_set_jack(struct snd_soc_component *component,
				  struct snd_soc_jack *jack, void *data)
{
	struct mt6357_accdet *priv = snd_soc_component_get_drvdata(component);

	mutex_lock(&priv->lock);
	priv->jack = jack;
	mt6357_accdet_report(priv);
	mutex_unlock(&priv->lock);

	return 0;
}

static void mt6357_accdet_component_remove(struct snd_soc_component *component)
{
	struct mt6357_accdet *priv = snd_soc_component_get_drvdata(component);

	mutex_lock(&priv->lock);
	priv->jack = NULL;
	mutex_unlock(&priv->lock);
}

static const struct snd_soc_component_driver mt6357_accdet_component = {
	.name = "mt6357-accdet",
	.remove = mt6357_accdet_component_remove,
	.set_jack = mt6357_accdet_set_jack,
};

static int mt6357_accdet_parse_dt(struct mt6357_accdet *priv)
{
	struct device *dev = priv->dev;
	u32 mode = 2, micbias_uv = MT6357_ACCDET_MICBIAS1_DEFAULT_UV;
	int i, n, ret;

	device_property_read_u32(dev, "mediatek,mic-mode", &mode);
	switch (mode) {
	case 1:
		priv->mic_mode = MT6357_ACCDET_MODE_ACC;
		break;
	case 2:
		priv->mic_mode = MT6357_ACCDET_MODE_DCC;
		break;
	default:
		return dev_err_probe(dev, -EINVAL,
				     "unsupported mic mode %u\n", mode);
	}

	/* MICBIAS1's voltage is the PMIC's, set by its codec */
	device_property_read_u32(dev->parent, "mediatek,micbias1-microvolt",
				 &micbias_uv);
	if (micbias_uv <= MT6357_ACCDET_EINT_VTH_UV)
		return dev_err_probe(dev, -EINVAL,
				     "MICBIAS1 at %u uV would hide removals from the %u uV plug comparator\n",
				     micbias_uv, MT6357_ACCDET_EINT_VTH_UV);

	n = device_property_count_u32(dev, "mediatek,button-thresholds-microvolt");
	if (n > MT6357_ACCDET_NUM_BUTTONS)
		return dev_err_probe(dev, -EINVAL, "more than %d buttons\n",
				     MT6357_ACCDET_NUM_BUTTONS);
	if (n > 0) {
		ret = device_property_read_u32_array(dev,
				"mediatek,button-thresholds-microvolt",
				priv->btn_uv, n);
		if (ret)
			return dev_err_probe(dev, ret,
					     "cannot read the button thresholds\n");

		for (i = 1; i < n; i++)
			if (priv->btn_uv[i] < priv->btn_uv[i - 1])
				return dev_err_probe(dev, -EINVAL,
						     "button thresholds go down\n");
		priv->num_btns = n;
	} else if (n != -EINVAL) {
		return dev_err_probe(dev, n ? n : -EINVAL,
				     "bad button thresholds\n");
	}

	/* rest position: the pinout the jack is wired for */
	priv->swap_gpio = devm_gpiod_get_optional(dev, "mic-gnd-swap",
						  GPIOD_OUT_LOW);
	if (IS_ERR(priv->swap_gpio))
		return dev_err_probe(dev, PTR_ERR(priv->swap_gpio),
				     "cannot get the mic/ground switch\n");
	if (priv->swap_gpio) {
		ret = device_property_read_u32(dev,
				"mediatek,mic-gnd-swap-threshold-microvolt",
				&priv->swap_mic_uv);
		if (!ret)
			ret = device_property_read_u32(dev,
					"mediatek,mic-gnd-swap-settle-us",
					&priv->swap_settle_us);
		if (ret)
			return dev_err_probe(dev, ret,
					     "the mic/ground switch needs a threshold and a settle time\n");
	}

	return 0;
}

/* The AUXADC offset of the channel, in the PMIC's eFuse if described */
static int mt6357_accdet_read_offset(struct mt6357_accdet *priv)
{
	u8 val;
	int ret;

	ret = nvmem_cell_read_u8(priv->dev, "auxadc-offset", &val);
	if (ret == -ENOENT || ret == -EOPNOTSUPP)
		return 0;
	if (ret)
		return dev_err_probe(priv->dev, ret,
				     "cannot read the AUXADC offset\n");

	/* two's complement, in half millivolts */
	priv->adc_offset_uv = (s8)val * 500;

	return 0;
}

static int mt6357_accdet_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct mt6397_chip *pmic = dev_get_drvdata(dev->parent);
	struct mt6357_accdet *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->regmap = pmic->regmap;
	platform_set_drvdata(pdev, priv);

	ret = devm_mutex_init(dev, &priv->lock);
	if (ret)
		return ret;

	INIT_DELAYED_WORK(&priv->btn_work, mt6357_accdet_btn_work);
	INIT_DELAYED_WORK(&priv->detect_off_work, mt6357_accdet_detect_off_work);
	INIT_DELAYED_WORK(&priv->resync_work, mt6357_accdet_resync_work);

	ret = mt6357_accdet_parse_dt(priv);
	if (ret)
		return ret;

	ret = devm_regulator_get_enable(dev, "vaud28");
	if (ret)
		return dev_err_probe(dev, ret, "cannot enable vaud28\n");

	priv->adc = devm_iio_channel_get(dev, NULL);
	if (IS_ERR(priv->adc))
		return dev_err_probe(dev, PTR_ERR(priv->adc),
				     "cannot get the AUXADC channel\n");

	ret = mt6357_accdet_read_offset(priv);
	if (ret)
		return ret;

	priv->irq = platform_get_irq_byname(pdev, "accdet_irq");
	if (priv->irq < 0)
		return priv->irq;

	priv->eint0_irq = platform_get_irq_byname(pdev, "accdet_eint0");
	if (priv->eint0_irq < 0)
		return priv->eint0_irq;

	mutex_lock(&priv->lock);
	mt6357_accdet_hw_init(priv);
	mutex_unlock(&priv->lock);

	/* after the interrupts are freed, which may queue the works */
	ret = devm_add_action_or_reset(dev, mt6357_accdet_teardown, priv);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, priv->irq, NULL,
					mt6357_accdet_irq, IRQF_ONESHOT,
					"mt6357-accdet", priv);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request the IRQ\n");

	ret = devm_request_threaded_irq(dev, priv->eint0_irq, NULL,
					mt6357_accdet_irq, IRQF_ONESHOT,
					"mt6357-accdet-eint0", priv);
	if (ret)
		return dev_err_probe(dev, ret, "cannot request the EINT0 IRQ\n");

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return dev_err_probe(dev, ret, "cannot set up wakeup\n");

	ret = devm_snd_soc_register_component(dev, &mt6357_accdet_component,
					      NULL, 0);
	if (ret)
		return dev_err_probe(dev, ret, "cannot register the component\n");

	/* a plug in at boot: EINT0 fires once its debounce is over */
	mod_delayed_work(system_power_efficient_wq, &priv->resync_work,
			 msecs_to_jiffies(MT6357_ACCDET_SETTLE_MS));

	return 0;
}

static int mt6357_accdet_suspend(struct device *dev)
{
	struct mt6357_accdet *priv = dev_get_drvdata(dev);

	priv->wake_armed = device_may_wakeup(dev);
	if (priv->wake_armed) {
		enable_irq_wake(priv->eint0_irq);
		enable_irq_wake(priv->irq);
	}

	return 0;
}

static int mt6357_accdet_resume(struct device *dev)
{
	struct mt6357_accdet *priv = dev_get_drvdata(dev);

	if (priv->wake_armed) {
		disable_irq_wake(priv->irq);
		disable_irq_wake(priv->eint0_irq);
	}

	/* the interrupts were off without wakeup: catch up */
	mod_delayed_work(system_power_efficient_wq, &priv->resync_work, 0);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(mt6357_accdet_pm_ops, mt6357_accdet_suspend,
				mt6357_accdet_resume);

static const struct of_device_id mt6357_accdet_of_match[] = {
	{ .compatible = "mediatek,mt6357-accdet" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, mt6357_accdet_of_match);

static struct platform_driver mt6357_accdet_driver = {
	.driver = {
		.name = "mt6357-accdet",
		.of_match_table = mt6357_accdet_of_match,
		.pm = pm_sleep_ptr(&mt6357_accdet_pm_ops),
	},
	.probe = mt6357_accdet_probe,
};
module_platform_driver(mt6357_accdet_driver);

MODULE_DESCRIPTION("MediaTek MT6357 accessory detection driver");
MODULE_AUTHOR("Iscle <albertiscle9@gmail.com>");
MODULE_LICENSE("GPL");
