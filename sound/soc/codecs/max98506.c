// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX98506 boosted class D speaker amplifier
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * The register layout is close to the MAX98925 one. There is no public
 * datasheet; the configuration below is the one the Samsung Galaxy S7 edge
 * (SM-G935F) uses: one amplifier, clock consumer on I2S, both
 * channels summed, clocked from BCLK. The V/I sense ADC, which only serves the
 * speaker protection algorithm of the vendor, stays off.
 *
 * Limits kept on purpose: the boost converter always runs at its lowest output
 * voltage (6.5 V) and the speaker gain cannot exceed the vendor value.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/i2c.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/regmap.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

#include "max98506.h"

struct max98506_priv {
	struct regmap *regmap;
	unsigned int version;
};

static bool max98506_volatile_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case MAX98506_LIVE_STATUS0 ... MAX98506_FLAG2:
	case MAX98506_VERSION:
		return true;
	default:
		return false;
	}
}

static bool max98506_readable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case MAX98506_LIVE_STATUS0 ... MAX98506_IRQ_ENABLE2:
	case MAX98506_DAI_CLK_MODE1 ... MAX98506_DAI_CLK_MODE2:
	case MAX98506_DAI_CLK_DIV_N_LSBS ... MAX98506_DAI_INT_CFG:
	case MAX98506_DOUT_CFG_FLAG ... MAX98506_ALC_ATTEN_RLS:
	case MAX98506_ALC_CONFIGURATION ... MAX98506_GLOBAL_ENABLE:
	case MAX98506_BOOST_LIMITER:
	case MAX98506_VERSION:
		return true;
	default:
		return false;
	}
}

/* Only the registers this driver programs; everything else stays untouched. */
static bool max98506_writeable_reg(struct device *dev, unsigned int reg)
{
	switch (reg) {
	case MAX98506_DAI_CLK_MODE1:
	case MAX98506_DAI_CLK_MODE2:
	case MAX98506_DAI_CLK_DIV_N_LSBS:
	case MAX98506_FORMAT:
	case MAX98506_TDM_SLOT_SELECT:
	case MAX98506_DOUT_CFG_VMON:
	case MAX98506_DOUT_CFG_IMON:
	case MAX98506_DOUT_HIZ_CFG1 ... MAX98506_DOUT_HIZ_CFG4:
	case MAX98506_FILTERS:
	case MAX98506_GAIN:
	case MAX98506_GAIN_RAMPING:
	case MAX98506_SPK_AMP:
	case MAX98506_ALC_CONFIGURATION:
	case MAX98506_BOOST_CONVERTER:
	case MAX98506_BLOCK_ENABLE:
	case MAX98506_CONFIGURATION:
	case MAX98506_GLOBAL_ENABLE:
	case MAX98506_BOOST_LIMITER:
		return true;
	default:
		return false;
	}
}

/*
 * There are no register defaults on purpose: nothing resets the amplifier
 * before this driver, so the cache is filled from the chip on first use.
 */
static const struct regmap_config max98506_regmap = {
	.reg_bits		= 8,
	.val_bits		= 8,
	.max_register		= MAX98506_VERSION,
	.volatile_reg		= max98506_volatile_reg,
	.readable_reg		= max98506_readable_reg,
	.writeable_reg		= max98506_writeable_reg,
	.cache_type		= REGCACHE_MAPLE,
};

/* Fixed part of the configuration, in the order the vendor kernel writes it. */
static const struct reg_sequence max98506_init_seq[] = {
	{ MAX98506_GLOBAL_ENABLE,	0x00 },
	{ MAX98506_FORMAT,		MAX98506_DAI_DLY },
	{ MAX98506_TDM_SLOT_SELECT,	0xc0 },
	{ MAX98506_DOUT_HIZ_CFG1,	0xff },
	{ MAX98506_DOUT_HIZ_CFG2,	0xff },
	{ MAX98506_DOUT_HIZ_CFG3,	0xff },
	{ MAX98506_FILTERS,		0xd9 },
	{ MAX98506_DOUT_HIZ_CFG4,	0xf0 },
	{ MAX98506_SPK_AMP,		0x00 },
	{ MAX98506_ALC_CONFIGURATION,	0x12 },
	{ MAX98506_BOOST_LIMITER,	0xf8 },
	{ MAX98506_DAI_CLK_DIV_N_LSBS,	0x00 },
};

static const struct snd_kcontrol_new max98506_controls[] = {
	SOC_SINGLE_RANGE("Speaker Volume", MAX98506_GAIN, 0,
			 0, MAX98506_SPK_GAIN_MAX, 0),
};

static const struct snd_soc_dapm_widget max98506_dapm_widgets[] = {
	SND_SOC_DAPM_AIF_IN("DAI IN", "HiFi Playback", 0, SND_SOC_NOPM, 0, 0),
	SND_SOC_DAPM_OUTPUT("BE_OUT"),
};

static const struct snd_soc_dapm_route max98506_dapm_routes[] = {
	{ "BE_OUT", NULL, "DAI IN" },
};

static const struct {
	unsigned int rate;
	unsigned int sr;
} max98506_rates[] = {
	{  8000, 0 },
	{ 11025, 1 },
	{ 12000, 2 },
	{ 16000, 3 },
	{ 22050, 4 },
	{ 24000, 5 },
	{ 32000, 6 },
	{ 44100, 7 },
	{ 48000, 8 },
};

static int max98506_dai_set_fmt(struct snd_soc_dai *dai, unsigned int fmt)
{
	struct max98506_priv *max98506 = snd_soc_dai_get_drvdata(dai);
	unsigned int invert = 0;

	if ((fmt & SND_SOC_DAIFMT_CLOCK_PROVIDER_MASK) != SND_SOC_DAIFMT_CBC_CFC)
		return -EINVAL;

	if ((fmt & SND_SOC_DAIFMT_FORMAT_MASK) != SND_SOC_DAIFMT_I2S)
		return -EINVAL;

	switch (fmt & SND_SOC_DAIFMT_INV_MASK) {
	case SND_SOC_DAIFMT_NB_NF:
		break;
	case SND_SOC_DAIFMT_NB_IF:
		invert = MAX98506_DAI_WCI;
		break;
	case SND_SOC_DAIFMT_IB_NF:
		invert = MAX98506_DAI_BCI;
		break;
	case SND_SOC_DAIFMT_IB_IF:
		invert = MAX98506_DAI_BCI | MAX98506_DAI_WCI;
		break;
	default:
		return -EINVAL;
	}

	return regmap_update_bits(max98506->regmap, MAX98506_FORMAT,
				  MAX98506_DAI_BCI | MAX98506_DAI_WCI, invert);
}

static int max98506_dai_hw_params(struct snd_pcm_substream *substream,
				  struct snd_pcm_hw_params *params,
				  struct snd_soc_dai *dai)
{
	struct max98506_priv *max98506 = snd_soc_dai_get_drvdata(dai);
	unsigned int rate = params_rate(params);
	unsigned int chansz, bsel, sr, i;
	int ret;

	switch (params_width(params)) {
	case 16:
		chansz = MAX98506_DAI_CHANSZ_16;
		bsel = MAX98506_DAI_BSEL_32;
		break;
	case 24:
		chansz = MAX98506_DAI_CHANSZ_24;
		bsel = MAX98506_DAI_BSEL_48;
		break;
	case 32:
		chansz = MAX98506_DAI_CHANSZ_32;
		bsel = MAX98506_DAI_BSEL_64;
		break;
	default:
		return -EINVAL;
	}

	/* The BCLK to LRCLK ratio is only known for two channels */
	if (params_channels(params) != 2)
		return -EINVAL;

	for (i = 0; i < ARRAY_SIZE(max98506_rates); i++)
		if (max98506_rates[i].rate == rate)
			break;
	if (i == ARRAY_SIZE(max98506_rates))
		return -EINVAL;
	sr = max98506_rates[i].sr;

	ret = regmap_update_bits(max98506->regmap, MAX98506_FORMAT,
				 MAX98506_DAI_CHANSZ_MASK,
				 FIELD_PREP(MAX98506_DAI_CHANSZ_MASK, chansz));
	if (ret)
		return ret;

	ret = regmap_update_bits(max98506->regmap, MAX98506_DAI_CLK_MODE2,
				 MAX98506_DAI_SR_MASK | MAX98506_DAI_BSEL_MASK,
				 FIELD_PREP(MAX98506_DAI_SR_MASK, sr) |
				 FIELD_PREP(MAX98506_DAI_BSEL_MASK, bsel));
	if (ret)
		return ret;

	ret = regmap_update_bits(max98506->regmap, MAX98506_DAI_CLK_MODE1,
				 MAX98506_MDLL_MULT_MASK,
				 MAX98506_MDLL_MULT_MCLKX8);
	if (ret)
		return ret;

	/* The boost converter follows the sample rate family */
	return regmap_update_bits(max98506->regmap, MAX98506_BOOST_CONVERTER,
				  MAX98506_BST_SYNC,
				  rate % 11025 ? 0 : MAX98506_BST_SYNC);
}

/* Power-up sequence of the vendor kernel for a single amplifier */
static int max98506_enable(struct max98506_priv *max98506)
{
	struct regmap *regmap = max98506->regmap;
	int ret;

	ret = regmap_update_bits(regmap, MAX98506_BLOCK_ENABLE,
				 MAX98506_SPK_EN, 0);
	if (ret)
		return ret;

	/* Zero-crossing detection is always on except on the 0x80 revision */
	ret = regmap_update_bits(regmap, MAX98506_GAIN_RAMPING,
				 MAX98506_SPK_ZCD_EN,
				 max98506->version == MAX98506_VERSION2 ?
				 0 : MAX98506_SPK_ZCD_EN);
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, MAX98506_SPK_AMP,
				 MAX98506_SPK_MODE, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, MAX98506_BLOCK_ENABLE,
				 MAX98506_SPK_EN, MAX98506_SPK_EN);
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, MAX98506_BLOCK_ENABLE,
				 MAX98506_BST_EN, MAX98506_BST_EN);
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, MAX98506_BLOCK_ENABLE,
				 MAX98506_ADC_VIMON_EN_MASK, 0);
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, MAX98506_CONFIGURATION,
				 MAX98506_BST_VOUT_MASK,
				 FIELD_PREP(MAX98506_BST_VOUT_MASK,
					    MAX98506_BST_VOUT_6V5));
	if (ret)
		return ret;

	return regmap_write(regmap, MAX98506_GLOBAL_ENABLE, MAX98506_EN);
}

static int max98506_dai_mute_stream(struct snd_soc_dai *dai, int mute,
				    int direction)
{
	struct max98506_priv *max98506 = snd_soc_dai_get_drvdata(dai);

	if (mute)
		return regmap_update_bits(max98506->regmap,
					  MAX98506_GLOBAL_ENABLE,
					  MAX98506_EN, 0);

	return max98506_enable(max98506);
}

static const struct snd_soc_dai_ops max98506_dai_ops = {
	.set_fmt		= max98506_dai_set_fmt,
	.hw_params		= max98506_dai_hw_params,
	.mute_stream		= max98506_dai_mute_stream,
	.no_capture_mute	= 1,
};

static struct snd_soc_dai_driver max98506_dai = {
	.name = "max98506-aif1",
	.playback = {
		.stream_name	= "HiFi Playback",
		.channels_min	= 2,
		.channels_max	= 2,
		.rates		= SNDRV_PCM_RATE_8000_48000,
		.formats	= SNDRV_PCM_FMTBIT_S16_LE |
				  SNDRV_PCM_FMTBIT_S24_LE |
				  SNDRV_PCM_FMTBIT_S32_LE,
	},
	.ops = &max98506_dai_ops,
};

static int max98506_component_probe(struct snd_soc_component *component)
{
	struct max98506_priv *max98506 = snd_soc_component_get_drvdata(component);
	struct regmap *regmap = max98506->regmap;
	int ret;

	ret = regmap_multi_reg_write(regmap, max98506_init_seq,
				     ARRAY_SIZE(max98506_init_seq));
	if (ret)
		return ret;

	/* Both channels of the interface, summed and halved */
	ret = regmap_write(regmap, MAX98506_GAIN,
			   FIELD_PREP(MAX98506_DAC_IN_SEL_MASK,
				      MAX98506_DAC_IN_SEL_DIV2_SUMMED) |
			   MAX98506_SPK_GAIN_DEFAULT);
	if (ret)
		return ret;

	/* Sense ADC off, speaker path on (the output stays off: EN is 0) */
	ret = regmap_write(regmap, MAX98506_BLOCK_ENABLE, MAX98506_SPK_EN);
	if (ret)
		return ret;

	ret = regmap_write(regmap, MAX98506_CONFIGURATION,
			   FIELD_PREP(MAX98506_BST_VOUT_MASK,
				      MAX98506_BST_VOUT_6V5));
	if (ret)
		return ret;

	/* Clock consumer, clocked from BCLK */
	ret = regmap_update_bits(regmap, MAX98506_DAI_CLK_MODE1,
				 MAX98506_DAI_CLK_SOURCE_BCLK,
				 MAX98506_DAI_CLK_SOURCE_BCLK);
	if (ret)
		return ret;

	ret = regmap_update_bits(regmap, MAX98506_DAI_CLK_MODE2,
				 MAX98506_DAI_MAS | MAX98506_DAI_BSEL_MASK,
				 MAX98506_DAI_BSEL_32);
	if (ret)
		return ret;

	/* Slots of the sense data on DOUT; nothing is sent while the ADC is off */
	ret = regmap_write(regmap, MAX98506_DOUT_CFG_VMON,
			   MAX98506_DAI_MON_EN | MAX98506_DAI_MON_SLOT_02_03);
	if (ret)
		return ret;

	return regmap_write(regmap, MAX98506_DOUT_CFG_IMON,
			    MAX98506_DAI_MON_EN | MAX98506_DAI_MON_SLOT_00_01);
}

static void max98506_component_remove(struct snd_soc_component *component)
{
	struct max98506_priv *max98506 = snd_soc_component_get_drvdata(component);

	regmap_write(max98506->regmap, MAX98506_GLOBAL_ENABLE, 0x00);
}

static const struct snd_soc_component_driver max98506_component = {
	.probe			= max98506_component_probe,
	.remove			= max98506_component_remove,
	.controls		= max98506_controls,
	.num_controls		= ARRAY_SIZE(max98506_controls),
	.dapm_widgets		= max98506_dapm_widgets,
	.num_dapm_widgets	= ARRAY_SIZE(max98506_dapm_widgets),
	.dapm_routes		= max98506_dapm_routes,
	.num_dapm_routes	= ARRAY_SIZE(max98506_dapm_routes),
	.endianness		= 1,
};

static int max98506_i2c_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct max98506_priv *max98506;
	int ret;

	max98506 = devm_kzalloc(dev, sizeof(*max98506), GFP_KERNEL);
	if (!max98506)
		return -ENOMEM;

	i2c_set_clientdata(i2c, max98506);

	max98506->regmap = devm_regmap_init_i2c(i2c, &max98506_regmap);
	if (IS_ERR(max98506->regmap))
		return dev_err_probe(dev, PTR_ERR(max98506->regmap),
				     "failed to allocate the regmap\n");

	ret = regmap_read(max98506->regmap, MAX98506_VERSION,
			  &max98506->version);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the revision\n");

	switch (max98506->version) {
	case MAX98506_VERSION0:
	case MAX98506_VERSION1:
	case MAX98506_VERSION2:
		break;
	default:
		return dev_err_probe(dev, -ENODEV, "unknown revision 0x%02x\n",
				     max98506->version);
	}

	dev_info(dev, "revision 0x%02x\n", max98506->version);

	return devm_snd_soc_register_component(dev, &max98506_component,
					       &max98506_dai, 1);
}

static const struct i2c_device_id max98506_i2c_id[] = {
	{ "max98506" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, max98506_i2c_id);

static const struct of_device_id max98506_of_match[] = {
	{ .compatible = "maxim,max98506" },
	{ }
};
MODULE_DEVICE_TABLE(of, max98506_of_match);

static struct i2c_driver max98506_i2c_driver = {
	.driver = {
		.name		= "max98506",
		.of_match_table	= max98506_of_match,
	},
	.probe		= max98506_i2c_probe,
	.id_table	= max98506_i2c_id,
};
module_i2c_driver(max98506_i2c_driver);

MODULE_DESCRIPTION("ALSA SoC MAX98506 speaker amplifier driver");
MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_LICENSE("GPL");
