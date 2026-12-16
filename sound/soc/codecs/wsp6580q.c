// SPDX-License-Identifier: GPL-2.0-only
/*
 * wsp6580q.c -- Will Semiconductor WSP6580Q audio switch driver
 *
 * Copyright (C) 2026 Iscle <albertiscle9@gmail.com>
 *
 * The WSP6580Q is a dual SPDT audio switch with click and pop suppression:
 * SEL connects the commons L/R to port 1 (L1/R1, SEL low) or to port 2
 * (L2/R2, SEL high), and MUTE high opens both. Closing a path ramps it in
 * through the soft-start capacitor on CAP (165 ms turn-on, 160 ms
 * mute-to-on with 0.1 uF); opening it takes 3 us (WSP6580Q datasheet rev
 * 1.7, AC Electrical Characteristics).
 *
 * The switch sits between an audio source and an output, here a DAC and a
 * headphone jack, and is a DAPM output driver: it closes after the source
 * is powered up and opens before the source powers down. Given a jack, it
 * also opens the moment the jack reports an unplug, before DAPM reacts,
 * and closes again on the next plug only while DAPM has the path powered.
 *
 * The source is connected by asserting the "sel" GPIOs (one shared line,
 * or one per part on boards that switch each channel with its own part);
 * the GPIO flags give the polarity. If the board also wires MUTE, the
 * "mute" GPIO switches the path and SEL stays on the source.
 */

#include <linux/bitmap.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <sound/jack.h>
#include <sound/soc.h>
#include <sound/soc-jack.h>

#define WSP6580Q_MAX_SEL		2
/* Turn-on and mute-to-on times with CAP = 0.1 uF, maxima rounded up */
#define WSP6580Q_TON_MS			165
#define WSP6580Q_MUTE_TO_ON_MS		160
/* Turn-off and on-to-mute times */
#define WSP6580Q_TOFF_US		3
#define WSP6580Q_JACK_OUTPUTS		(SND_JACK_HEADPHONE | SND_JACK_LINEOUT)

struct wsp6580q_priv {
	struct device *dev;
	struct gpio_descs *sel;
	struct gpio_desc *mute;

	struct mutex lock;		/* state below */
	bool powered;			/* DAPM has the path on */
	bool present;			/* an output is plugged in */
	bool connected;
	struct snd_soc_jack *jack;
	struct notifier_block jack_nb;
};

static void wsp6580q_set_sel(struct wsp6580q_priv *priv, bool asserted)
{
	DECLARE_BITMAP(values, WSP6580Q_MAX_SEL);

	if (asserted)
		bitmap_fill(values, priv->sel->ndescs);
	else
		bitmap_zero(values, priv->sel->ndescs);

	gpiod_set_array_value_cansleep(priv->sel->ndescs, priv->sel->desc,
				       priv->sel->info, values);
}

static void wsp6580q_connect(struct wsp6580q_priv *priv, bool connect)
{
	if (connect == priv->connected)
		return;

	if (priv->mute)
		gpiod_set_value_cansleep(priv->mute, !connect);
	else
		wsp6580q_set_sel(priv, connect);
	priv->connected = connect;

	if (connect)
		msleep(priv->mute ? WSP6580Q_MUTE_TO_ON_MS : WSP6580Q_TON_MS);
	else
		udelay(WSP6580Q_TOFF_US);
}

/* Called with priv->lock held */
static void wsp6580q_update(struct wsp6580q_priv *priv)
{
	wsp6580q_connect(priv, priv->powered && priv->present);
}

static int wsp6580q_jack_notify(struct notifier_block *nb,
				unsigned long status, void *data)
{
	struct wsp6580q_priv *priv =
		container_of(nb, struct wsp6580q_priv, jack_nb);

	mutex_lock(&priv->lock);
	priv->present = status & WSP6580Q_JACK_OUTPUTS;
	wsp6580q_update(priv);
	mutex_unlock(&priv->lock);

	return NOTIFY_OK;
}

static int wsp6580q_set_jack(struct snd_soc_component *component,
			     struct snd_soc_jack *jack, void *data)
{
	struct wsp6580q_priv *priv = snd_soc_component_get_drvdata(component);

	if (priv->jack)
		snd_soc_jack_notifier_unregister(priv->jack, &priv->jack_nb);

	mutex_lock(&priv->lock);
	priv->jack = jack;
	priv->present = !jack || (jack->status & WSP6580Q_JACK_OUTPUTS);
	wsp6580q_update(priv);
	mutex_unlock(&priv->lock);

	if (jack)
		snd_soc_jack_notifier_register(jack, &priv->jack_nb);

	return 0;
}

static int wsp6580q_switch_event(struct snd_soc_dapm_widget *w,
				 struct snd_kcontrol *kcontrol, int event)
{
	struct snd_soc_component *component =
		snd_soc_dapm_to_component(w->dapm);
	struct wsp6580q_priv *priv = snd_soc_component_get_drvdata(component);

	mutex_lock(&priv->lock);
	priv->powered = SND_SOC_DAPM_EVENT_ON(event);
	wsp6580q_update(priv);
	mutex_unlock(&priv->lock);

	return 0;
}

static const struct snd_soc_dapm_widget wsp6580q_dapm_widgets[] = {
	SND_SOC_DAPM_INPUT("IN"),
	SND_SOC_DAPM_OUT_DRV_E("Switch", SND_SOC_NOPM, 0, 0, NULL, 0,
			       wsp6580q_switch_event,
			       SND_SOC_DAPM_POST_PMU | SND_SOC_DAPM_PRE_PMD),
	SND_SOC_DAPM_OUTPUT("OUT"),
};

static const struct snd_soc_dapm_route wsp6580q_dapm_routes[] = {
	{ "Switch", NULL, "IN" },
	{ "OUT", NULL, "Switch" },
};

static void wsp6580q_component_remove(struct snd_soc_component *component)
{
	struct wsp6580q_priv *priv = snd_soc_component_get_drvdata(component);

	wsp6580q_set_jack(component, NULL, NULL);

	mutex_lock(&priv->lock);
	priv->powered = false;
	wsp6580q_update(priv);
	mutex_unlock(&priv->lock);
}

static const struct snd_soc_component_driver wsp6580q_component_driver = {
	.remove			= wsp6580q_component_remove,
	.set_jack		= wsp6580q_set_jack,
	.dapm_widgets		= wsp6580q_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(wsp6580q_dapm_widgets),
	.dapm_routes		= wsp6580q_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(wsp6580q_dapm_routes),
};

static int wsp6580q_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct wsp6580q_priv *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = dev;
	priv->present = true;
	priv->jack_nb.notifier_call = wsp6580q_jack_notify;
	mutex_init(&priv->lock);

	ret = devm_regulator_get_enable_optional(dev, "vcc");
	if (ret < 0 && ret != -ENODEV)
		return dev_err_probe(dev, ret, "failed to enable vcc\n");

	/* open: muted if MUTE is wired, else the source deselected */
	priv->mute = devm_gpiod_get_optional(dev, "mute", GPIOD_OUT_HIGH);
	if (IS_ERR(priv->mute))
		return dev_err_probe(dev, PTR_ERR(priv->mute),
				     "failed to get mute gpio\n");

	priv->sel = devm_gpiod_get_array(dev, "sel",
					 priv->mute ? GPIOD_OUT_HIGH :
						      GPIOD_OUT_LOW);
	if (IS_ERR(priv->sel))
		return dev_err_probe(dev, PTR_ERR(priv->sel),
				     "failed to get sel gpios\n");
	if (priv->sel->ndescs > WSP6580Q_MAX_SEL)
		return dev_err_probe(dev, -EINVAL, "too many sel gpios\n");

	platform_set_drvdata(pdev, priv);

	return devm_snd_soc_register_component(dev, &wsp6580q_component_driver,
					       NULL, 0);
}

static const struct of_device_id wsp6580q_of_match[] = {
	{ .compatible = "willsemi,wsp6580q" },
	{ }
};
MODULE_DEVICE_TABLE(of, wsp6580q_of_match);

static struct platform_driver wsp6580q_driver = {
	.driver = {
		.name = "wsp6580q",
		.of_match_table = wsp6580q_of_match,
	},
	.probe = wsp6580q_probe,
};
module_platform_driver(wsp6580q_driver);

MODULE_DESCRIPTION("Will Semiconductor WSP6580Q audio switch driver");
MODULE_AUTHOR("Iscle <albertiscle9@gmail.com>");
MODULE_LICENSE("GPL");
