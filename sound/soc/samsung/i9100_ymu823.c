// SPDX-License-Identifier: GPL-2.0-only
// Sound card of the Samsung Galaxy S II (GT-I9100): Exynos4210 I2S0 with a
// Yamaha YMU823 (MC-1N2) codec
//
// Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
//
// The codec is the bit and frame clock provider.  The phone has a mono
// speaker on the codec's left speaker output, an earpiece, a headphone
// jack, and microphones on MIC1 (main), MIC2 (headset) and MIC3 (second).
//
// The card comes up with a usable route (playback to the speaker, capture
// from the main microphone) and moves playback between the speaker and the
// headphones by itself when the jack detection GPIO changes, so that user
// space does not have to know the codec's controls to get sound.

#include <linux/gpio/consumer.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/slab.h>
#include <sound/control.h>
#include <sound/jack.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

struct i9100_audio {
	struct snd_soc_card card;
	struct snd_soc_dai_link dai_link;
	struct snd_soc_dai_link_component cpu;
	struct snd_soc_dai_link_component codec;
	struct snd_soc_dai_link_component platform;
	struct snd_soc_jack jack;
	struct snd_soc_jack_gpio jack_gpio;
};

struct i9100_audio_default {
	const char *name;
	int value;
};

/*
 * Initial codec settings.  Enumerated controls take the item number.
 * Volumes not listed here keep the codec driver's defaults.
 */
static const struct i9100_audio_default i9100_audio_defaults[] = {
	/* Port 0 -> digital mixer -> DAC */
	{ "Digital Mixer Port 0 Switch", 1 },
	{ "DAC Source", 3 },			/* Mixer */
	/* The speaker gets both channels; the headphones are stereo */
	{ "Speaker Left DAC", 1 },		/* Mono */
	{ "Speaker Left Mixer DAC Switch", 1 },
	{ "Headphone Left Mixer DAC Switch", 1 },
	{ "Headphone Right Mixer DAC Switch", 1 },
	/* Main microphone on both ADC channels -> port 0 */
	{ "Capture Source", 1 },		/* ADC */
	{ "ADC Left Mixer Mic 1 Switch", 1 },
	{ "ADC Right Mixer Mic 1 Switch", 1 },
	{ "Mic 1 Capture Volume", 2 },		/* +25 dB */
	{ "Mic 2 Capture Volume", 2 },
	{ "ADC Capture Volume", 26 },		/* +10.5 dB */
};

static int i9100_audio_set_control(struct snd_soc_card *card,
				   const struct i9100_audio_default *def)
{
	struct snd_ctl_elem_value *value;
	struct snd_ctl_elem_info *info;
	struct snd_kcontrol *kctl;
	unsigned int i;
	int ret;

	kctl = snd_soc_card_get_kcontrol(card, def->name);
	if (!kctl) {
		dev_warn(card->dev, "control '%s' not found\n", def->name);
		return -ENOENT;
	}

	info = kzalloc(sizeof(*info), GFP_KERNEL);
	value = kzalloc(sizeof(*value), GFP_KERNEL);
	if (!info || !value) {
		ret = -ENOMEM;
		goto out;
	}

	ret = kctl->info(kctl, info);
	if (ret < 0)
		goto out;

	for (i = 0; i < info->count; i++) {
		if (info->type == SNDRV_CTL_ELEM_TYPE_ENUMERATED)
			value->value.enumerated.item[i] = def->value;
		else
			value->value.integer.value[i] = def->value;
	}

	ret = kctl->put(kctl, value);
	if (ret > 0)
		snd_ctl_notify(card->snd_card, SNDRV_CTL_EVENT_MASK_VALUE,
			       &kctl->id);
	if (ret < 0)
		dev_warn(card->dev, "failed to set control '%s': %d\n",
			 def->name, ret);

out:
	kfree(value);
	kfree(info);

	return ret < 0 ? ret : 0;
}

static const struct snd_kcontrol_new i9100_audio_controls[] = {
	SOC_DAPM_PIN_SWITCH("Headphones"),
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Earpiece"),
	SOC_DAPM_PIN_SWITCH("Main Mic"),
	SOC_DAPM_PIN_SWITCH("Sub Mic"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
};

static const struct snd_soc_dapm_widget i9100_audio_widgets[] = {
	SND_SOC_DAPM_HP("Headphones", NULL),
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_SPK("Earpiece", NULL),
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_MIC("Sub Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
};

static const struct snd_soc_dapm_route i9100_audio_routes[] = {
	{ "Headphones", NULL, "HPL" },
	{ "Headphones", NULL, "HPR" },
	{ "Speaker", NULL, "SPL" },
	{ "Earpiece", NULL, "RCV" },
	{ "MIC1", NULL, "Main Mic" },
	{ "MIC2", NULL, "Headset Mic" },
	{ "MIC3", NULL, "Sub Mic" },
};

/* With headphones plugged in the speaker goes quiet */
static struct snd_soc_jack_pin i9100_audio_jack_pins[] = {
	{
		.pin = "Headphones",
		.mask = SND_JACK_HEADPHONE,
	},
	{
		.pin = "Speaker",
		.mask = SND_JACK_HEADPHONE,
		.invert = 1,
	},
};

/* Called once all controls exist, including those of the DAPM widgets */
static void i9100_audio_fixup_controls(struct snd_soc_card *card)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(i9100_audio_defaults); i++)
		i9100_audio_set_control(card, &i9100_audio_defaults[i]);
}

static int i9100_audio_late_probe(struct snd_soc_card *card)
{
	struct i9100_audio *priv = snd_soc_card_get_drvdata(card);
	int ret;

	if (!of_property_present(card->dev->of_node, "headset-detect-gpios"))
		return 0;

	ret = snd_soc_card_jack_new_pins(card, "Headphones", SND_JACK_HEADPHONE,
					 &priv->jack, i9100_audio_jack_pins,
					 ARRAY_SIZE(i9100_audio_jack_pins));
	if (ret)
		return dev_err_probe(card->dev, ret,
				     "failed to create the jack\n");

	/*
	 * Only the insertion is detected.  Telling a headset from plain
	 * headphones needs the SoC's ADC and is not done yet, so a headset
	 * microphone is not switched to automatically.
	 */
	priv->jack_gpio.name = "headset-detect";
	priv->jack_gpio.gpiod_dev = card->dev;
	priv->jack_gpio.report = SND_JACK_HEADPHONE;
	priv->jack_gpio.debounce_time = 200;

	/* The GPIO and its interrupt are released together with the card */
	ret = snd_soc_jack_add_gpios(&priv->jack, 1, &priv->jack_gpio);
	if (ret)
		return dev_err_probe(card->dev, ret,
				     "failed to set up the jack detection GPIO\n");

	return 0;
}

/* Drops the DAI node references taken by snd_soc_of_get_dlc() */
static void i9100_audio_put_dai_nodes(void *data)
{
	struct snd_soc_dai_link *link = data;

	of_node_put(link->cpus->of_node);
	of_node_put(link->codecs->of_node);
}

static int i9100_audio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *cpu, *codec;
	struct snd_soc_dai_link *link;
	struct snd_soc_card *card;
	struct i9100_audio *priv;
	int ret;

	/*
	 * Card and DAI link live in the per-device data: probe fills them in,
	 * and a deferred or repeated probe must start from a clean state.
	 */
	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	link = &priv->dai_link;
	link->name = "HiFi";
	link->stream_name = "HiFi";
	link->dai_fmt = SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
			SND_SOC_DAIFMT_CBP_CFP;
	link->cpus = &priv->cpu;
	link->num_cpus = 1;
	link->codecs = &priv->codec;
	link->num_codecs = 1;
	link->platforms = &priv->platform;
	link->num_platforms = 1;

	card = &priv->card;
	card->dev = dev;
	card->owner = THIS_MODULE;
	card->name = "GT-I9100";
	card->dai_link = link;
	card->num_links = 1;
	card->controls = i9100_audio_controls;
	card->num_controls = ARRAY_SIZE(i9100_audio_controls);
	card->dapm_widgets = i9100_audio_widgets;
	card->num_dapm_widgets = ARRAY_SIZE(i9100_audio_widgets);
	card->dapm_routes = i9100_audio_routes;
	card->num_dapm_routes = ARRAY_SIZE(i9100_audio_routes);
	card->late_probe = i9100_audio_late_probe;
	card->fixup_controls = i9100_audio_fixup_controls;
	snd_soc_card_set_drvdata(card, priv);

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse the model\n");

	cpu = of_get_child_by_name(dev->of_node, "cpu");
	codec = of_get_child_by_name(dev->of_node, "codec");
	if (!cpu || !codec) {
		ret = dev_err_probe(dev, -EINVAL,
				    "missing 'cpu' or 'codec' node\n");
		goto put_nodes;
	}

	ret = snd_soc_of_get_dlc(cpu, NULL, link->cpus, 0);
	if (ret) {
		dev_err_probe(dev, ret, "failed to get the CPU DAI\n");
		goto put_nodes;
	}
	link->platforms->of_node = link->cpus->of_node;

	ret = snd_soc_of_get_dlc(codec, NULL, link->codecs, 0);
	if (ret) {
		dev_err_probe(dev, ret, "failed to get the codec DAI\n");
		of_node_put(link->cpus->of_node);
		goto put_nodes;
	}

	of_node_put(cpu);
	of_node_put(codec);

	/*
	 * Added before the card is registered, so that devres runs it only
	 * after the card has been unregistered.
	 */
	ret = devm_add_action_or_reset(dev, i9100_audio_put_dai_nodes, link);
	if (ret)
		return ret;

	ret = devm_snd_soc_register_card(dev, card);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register the card\n");

	return 0;

put_nodes:
	of_node_put(cpu);
	of_node_put(codec);

	return ret;
}

static const struct of_device_id i9100_audio_of_match[] = {
	{ .compatible = "samsung,i9100-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, i9100_audio_of_match);

static struct platform_driver i9100_audio_driver = {
	.driver = {
		.name = "i9100-audio",
		.of_match_table = i9100_audio_of_match,
		.pm = &snd_soc_pm_ops,
	},
	.probe = i9100_audio_probe,
};
module_platform_driver(i9100_audio_driver);

MODULE_DESCRIPTION("ASoC machine driver for the Samsung Galaxy S II (GT-I9100)");
MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_LICENSE("GPL");
