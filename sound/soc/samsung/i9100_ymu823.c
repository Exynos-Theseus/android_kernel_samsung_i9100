// SPDX-License-Identifier: GPL-2.0-only
// Sound card of the Samsung Galaxy S II (GT-I9100): Exynos4210 I2S0 with a
// Yamaha YMU823 (MC-1N2) codec
//
// Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
//
// The codec is the bit and frame clock provider.  The phone has a mono
// speaker, an earpiece, a headphone jack and three microphones, each with a
// bias supply on the board; how they connect to the codec comes from the
// device tree.  While a plug is in the jack, the speaker is switched off.

#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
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
	bool jack_gpio_added;
};

static const struct snd_kcontrol_new i9100_audio_controls[] = {
	SOC_DAPM_PIN_SWITCH("Headphone"),
	SOC_DAPM_PIN_SWITCH("Speaker"),
	SOC_DAPM_PIN_SWITCH("Earpiece"),
	SOC_DAPM_PIN_SWITCH("Main Mic"),
	SOC_DAPM_PIN_SWITCH("Sub Mic"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
};

static const struct snd_soc_dapm_widget i9100_audio_widgets[] = {
	SND_SOC_DAPM_HP("Headphone", NULL),
	SND_SOC_DAPM_SPK("Speaker", NULL),
	SND_SOC_DAPM_SPK("Earpiece", NULL),
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_REGULATOR_SUPPLY("mic-bias", 0, 0),
	SND_SOC_DAPM_MIC("Sub Mic", NULL),
	SND_SOC_DAPM_REGULATOR_SUPPLY("submic-bias", 0, 0),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
	SND_SOC_DAPM_REGULATOR_SUPPLY("headset-mic-bias", 0, 0),
};

/* The microphones and their bias supplies; audio-routing adds the rest */
static const struct snd_soc_dapm_route i9100_audio_routes[] = {
	{ "Main Mic", NULL, "mic-bias" },
	{ "Sub Mic", NULL, "submic-bias" },
	{ "Headset Mic", NULL, "headset-mic-bias" },
};

/*
 * With a plug in the jack the speaker goes quiet.  As with other boards that
 * do this, the jack also gets a "Speaker Jack" control, which follows the
 * plug without the inversion.
 */
static struct snd_soc_jack_pin i9100_audio_jack_pins[] = {
	{
		.pin = "Headphone",
		.mask = SND_JACK_HEADPHONE,
	},
	{
		.pin = "Speaker",
		.mask = SND_JACK_HEADPHONE,
		.invert = 1,
	},
};

static int i9100_audio_late_probe(struct snd_soc_card *card)
{
	struct i9100_audio *priv = snd_soc_card_get_drvdata(card);
	int ret;

	if (!of_property_present(card->dev->of_node, "headset-detect-gpios"))
		return 0;

	ret = snd_soc_card_jack_new_pins(card, "Headphone Jack",
					 SND_JACK_HEADPHONE, &priv->jack,
					 i9100_audio_jack_pins,
					 ARRAY_SIZE(i9100_audio_jack_pins));
	if (ret)
		return dev_err_probe(card->dev, ret,
				     "failed to create the jack\n");

	/*
	 * Only the insertion is detected.  Telling a headset from plain
	 * headphones needs the SoC's ADC and is not done yet.
	 */
	priv->jack_gpio.name = "headset-detect";
	priv->jack_gpio.gpiod_dev = card->dev;
	priv->jack_gpio.report = SND_JACK_HEADPHONE;
	priv->jack_gpio.debounce_time = 200;

	ret = snd_soc_jack_add_gpios(&priv->jack, 1, &priv->jack_gpio);
	if (ret)
		return dev_err_probe(card->dev, ret,
				     "failed to set up the jack detection GPIO\n");
	priv->jack_gpio_added = true;

	return 0;
}

/*
 * The card is taken apart and put together again when one of its components
 * goes away and comes back, while the card device stays bound.  Release the
 * jack GPIO here, so that late_probe() can request it again.
 */
static int i9100_audio_card_remove(struct snd_soc_card *card)
{
	struct i9100_audio *priv = snd_soc_card_get_drvdata(card);

	if (priv->jack_gpio_added) {
		snd_soc_jack_free_gpios(&priv->jack, 1, &priv->jack_gpio);
		priv->jack_gpio_added = false;
	}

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
	card->dai_link = link;
	card->num_links = 1;
	card->controls = i9100_audio_controls;
	card->num_controls = ARRAY_SIZE(i9100_audio_controls);
	card->dapm_widgets = i9100_audio_widgets;
	card->num_dapm_widgets = ARRAY_SIZE(i9100_audio_widgets);
	card->dapm_routes = i9100_audio_routes;
	card->num_dapm_routes = ARRAY_SIZE(i9100_audio_routes);
	card->late_probe = i9100_audio_late_probe;
	card->remove = i9100_audio_card_remove;
	/* Codec pins that audio-routing does not mention are not connected */
	card->fully_routed = true;
	snd_soc_card_set_drvdata(card, priv);

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret)
		return dev_err_probe(dev, ret, "failed to parse the model\n");

	ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to parse the audio routing\n");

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
