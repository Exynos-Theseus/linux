// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sound card of the Samsung Galaxy S7 edge (SM-G935F, hero2lte)
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * Exynos 8890 I2S0 <-> CS47L91 AIF1 (the codec provides the clocks) and
 * CS47L91 AIF4 -> MAX98506 speaker amplifier (codec to codec). The codec runs
 * from MCLK1, the 26 MHz CLKOUT of the SoC, through FLL1.
 *
 * Not handled: the modem (AIF2), Bluetooth (AIF3), the second clock domain
 * the vendor kernel uses for the amplifier (so only the 48 kHz family of
 * sample rates is accepted), jack detection and the DSP firmwares.
 */

#include <linux/mfd/madera/core.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>
#include <sound/soc-dapm.h>

#include "i2s.h"
#include "../codecs/madera.h"

#define HERO_MCLK1_RATE		26000000
/* SYSCLK the vendor kernel uses for the 48 kHz family of sample rates */
#define HERO_SYSCLK_RATE	98304000

enum {
	HERO_DAI_AIF1,
	HERO_DAI_AMP,
};

struct hero_audio_priv {
	struct snd_soc_component *codec;
};

/*
 * Bring-up aid: register the card without the link to the SoC, so that the
 * codec and the amplifier can be used on their own (tone generator to
 * speaker, microphone to earpiece) while the audio subsystem of the SoC is
 * not available.
 */
static bool no_i2s;
module_param(no_i2s, bool, 0444);
MODULE_PARM_DESC(no_i2s, "Leave out the link to the SoC I2S controller");

static int hero_start_sysclk(struct snd_soc_card *card)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *codec = priv->codec;
	int ret;

	ret = snd_soc_component_set_pll(codec, MADERA_FLL1_REFCLK,
					MADERA_FLL_SRC_MCLK1,
					HERO_MCLK1_RATE, HERO_SYSCLK_RATE);
	if (ret < 0) {
		dev_err(card->dev, "Failed to start FLL1: %d\n", ret);
		return ret;
	}

	ret = snd_soc_component_set_sysclk(codec, MADERA_CLK_SYSCLK_1,
					   MADERA_CLK_SRC_FLL1,
					   HERO_SYSCLK_RATE, SND_SOC_CLOCK_IN);
	if (ret < 0) {
		dev_err(card->dev, "Failed to set SYSCLK: %d\n", ret);
		return ret;
	}

	return 0;
}

static int hero_stop_sysclk(struct snd_soc_card *card)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_component *codec = priv->codec;
	int ret;

	ret = snd_soc_component_set_sysclk(codec, MADERA_CLK_SYSCLK_1,
					   MADERA_CLK_SRC_FLL1, 0, 0);
	if (ret < 0) {
		dev_err(card->dev, "Failed to clear SYSCLK: %d\n", ret);
		return ret;
	}

	ret = snd_soc_component_set_pll(codec, MADERA_FLL1_REFCLK,
					MADERA_FLL_SRC_NONE, 0, 0);
	if (ret < 0) {
		dev_err(card->dev, "Failed to stop FLL1: %d\n", ret);
		return ret;
	}

	return 0;
}

static int hero_aif1_hw_params(struct snd_pcm_substream *substream,
			       struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd = snd_soc_substream_to_rtd(substream);
	struct snd_soc_dai *cpu_dai = snd_soc_rtd_to_cpu(rtd, 0);
	int ret;

	switch (params_rate(params)) {
	case 8000:
	case 16000:
	case 32000:
	case 48000:
	case 96000:
	case 192000:
		break;
	default:
		dev_err(rtd->card->dev, "Unsupported sample rate: %u\n",
			params_rate(params));
		return -EINVAL;
	}

	ret = hero_start_sysclk(rtd->card);
	if (ret < 0)
		return ret;

	/* The codec drives BCLK and LRCLK; CDCLK is not used as an output */
	ret = snd_soc_dai_set_sysclk(cpu_dai, SAMSUNG_I2S_CDCLK, 0,
				     SND_SOC_CLOCK_IN);
	if (ret < 0)
		return ret;

	return snd_soc_dai_set_sysclk(cpu_dai, SAMSUNG_I2S_OPCLK, 0,
				      SAMSUNG_I2S_OPCLK_PCLK);
}

static const struct snd_soc_ops hero_aif1_ops = {
	.hw_params = hero_aif1_hw_params,
};

static int hero_set_bias_level(struct snd_soc_card *card,
			       struct snd_soc_dapm_context *dapm,
			       enum snd_soc_bias_level level)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);

	if (!priv->codec || snd_soc_dapm_to_dev(dapm) != priv->codec->dev)
		return 0;

	switch (level) {
	case SND_SOC_BIAS_STANDBY:
		if (snd_soc_dapm_get_bias_level(dapm) == SND_SOC_BIAS_OFF)
			return hero_start_sysclk(card);
		break;
	case SND_SOC_BIAS_OFF:
		return hero_stop_sysclk(card);
	default:
		break;
	}

	return 0;
}

static int hero_late_probe(struct snd_soc_card *card)
{
	struct hero_audio_priv *priv = snd_soc_card_get_drvdata(card);
	struct snd_soc_pcm_runtime *rtd;

	/*
	 * The amplifier link is always the last one; AIF4 of the codec is its
	 * CPU side.
	 */
	rtd = snd_soc_get_pcm_runtime(card,
				      &card->dai_link[card->num_links - 1]);
	priv->codec = snd_soc_rtd_to_cpu(rtd, 0)->component;

	return 0;
}

static const struct snd_kcontrol_new hero_controls[] = {
	SOC_DAPM_PIN_SWITCH("HP"),
	SOC_DAPM_PIN_SWITCH("SPK"),
	SOC_DAPM_PIN_SWITCH("RCV"),
	SOC_DAPM_PIN_SWITCH("Main Mic"),
	SOC_DAPM_PIN_SWITCH("Sub Mic"),
	SOC_DAPM_PIN_SWITCH("Headset Mic"),
};

static const struct snd_soc_dapm_widget hero_dapm_widgets[] = {
	SND_SOC_DAPM_HP("HP", NULL),
	SND_SOC_DAPM_SPK("SPK", NULL),
	SND_SOC_DAPM_SPK("RCV", NULL),
	SND_SOC_DAPM_MIC("Main Mic", NULL),
	SND_SOC_DAPM_MIC("Sub Mic", NULL),
	SND_SOC_DAPM_MIC("Headset Mic", NULL),
};

/* The amplifier link always runs at the parameters the vendor kernel uses */
static const struct snd_soc_pcm_stream hero_amp_params = {
	.formats	= SNDRV_PCM_FMTBIT_S16_LE,
	.rate_min	= 48000,
	.rate_max	= 48000,
	.channels_min	= 2,
	.channels_max	= 2,
};

SND_SOC_DAILINK_DEFS(aif1,
		     DAILINK_COMP_ARRAY(COMP_CPU(SAMSUNG_I2S_DAI)),
		     DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "cs47l90-aif1")),
		     DAILINK_COMP_ARRAY(COMP_EMPTY()));

SND_SOC_DAILINK_DEFS(amp,
		     DAILINK_COMP_ARRAY(COMP_CPU("cs47l90-aif4")),
		     DAILINK_COMP_ARRAY(COMP_CODEC(NULL, "max98506-aif1")));

static struct snd_soc_dai_link hero_dai_links[] = {
	[HERO_DAI_AIF1] = {
		.name		= "CS47L91 AIF1",
		.stream_name	= "HiFi",
		.ops		= &hero_aif1_ops,
		.dai_fmt	= SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
				  SND_SOC_DAIFMT_CBP_CFP,
		SND_SOC_DAILINK_REG(aif1),
	},
	[HERO_DAI_AMP] = {
		.name		= "Speaker Amplifier",
		.stream_name	= "Speaker",
		.dai_fmt	= SND_SOC_DAIFMT_I2S | SND_SOC_DAIFMT_NB_NF |
				  SND_SOC_DAIFMT_CBC_CFC,
		.c2c_params	= &hero_amp_params,
		.num_c2c_params	= 1,
		.playback_only	= 1,
		.ignore_suspend	= 1,
		SND_SOC_DAILINK_REG(amp),
	},
};

static struct snd_soc_card hero_card = {
	.owner			= THIS_MODULE,

	.dai_link		= hero_dai_links,
	.num_links		= ARRAY_SIZE(hero_dai_links),
	.controls		= hero_controls,
	.num_controls		= ARRAY_SIZE(hero_controls),
	.dapm_widgets		= hero_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(hero_dapm_widgets),

	.late_probe		= hero_late_probe,
	.set_bias_level		= hero_set_bias_level,
};

static int hero_audio_probe(struct platform_device *pdev)
{
	struct device_node *cpu_node, *codec_node, *amp_node;
	struct device *dev = &pdev->dev;
	struct snd_soc_card *card = &hero_card;
	struct snd_soc_dai_link *link;
	struct hero_audio_priv *priv;
	int ret;

	priv = devm_kzalloc(dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	snd_soc_card_set_drvdata(card, priv);
	card->dev = dev;

	ret = snd_soc_of_parse_card_name(card, "model");
	if (ret < 0)
		return dev_err_probe(dev, ret, "Card name is not specified\n");

	ret = snd_soc_of_parse_audio_routing(card, "audio-routing");
	if (ret < 0)
		return dev_err_probe(dev, ret, "Invalid audio routing\n");

	cpu_node = of_parse_phandle(dev->of_node, "i2s-controller", 0);
	codec_node = of_parse_phandle(dev->of_node, "audio-codec", 0);
	amp_node = of_parse_phandle(dev->of_node, "audio-amplifier", 0);
	if (!cpu_node || !codec_node || !amp_node) {
		ret = dev_err_probe(dev, -EINVAL,
				    "i2s-controller, audio-codec or audio-amplifier missing\n");
		goto put_nodes;
	}

	link = &hero_dai_links[HERO_DAI_AIF1];
	link->cpus->of_node = cpu_node;
	link->platforms->of_node = cpu_node;
	link->codecs->of_node = codec_node;

	link = &hero_dai_links[HERO_DAI_AMP];
	link->cpus->of_node = codec_node;
	link->codecs->of_node = amp_node;

	if (no_i2s) {
		card->dai_link = link;
		card->num_links = 1;
	}

	ret = devm_snd_soc_register_card(dev, card);
	if (ret < 0)
		dev_err_probe(dev, ret, "Failed to register the card\n");

put_nodes:
	of_node_put(amp_node);
	of_node_put(codec_node);
	of_node_put(cpu_node);

	return ret;
}

static const struct of_device_id hero_audio_of_match[] = {
	{ .compatible = "samsung,hero2lte-audio" },
	{ }
};
MODULE_DEVICE_TABLE(of, hero_audio_of_match);

static struct platform_driver hero_audio_driver = {
	.driver = {
		.name		= "hero-audio",
		.pm		= &snd_soc_pm_ops,
		.of_match_table	= hero_audio_of_match,
	},
	.probe = hero_audio_probe,
};
module_platform_driver(hero_audio_driver);

MODULE_DESCRIPTION("ASoC sound card of the Samsung Galaxy S7 edge");
MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_LICENSE("GPL");
