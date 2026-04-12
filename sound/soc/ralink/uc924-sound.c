// SPDX-License-Identifier: GPL-2.0
/*
 * Htek UC924 ASoC Machine Driver
 */

#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/of.h>
#include <sound/core.h>
#include <sound/pcm.h>
#include <sound/pcm_params.h>
#include <sound/soc.h>

struct uc924_priv {
	struct device *dev;
};

static const struct snd_soc_dapm_widget uc924_dapm_widgets[] = {
	SND_SOC_DAPM_MIC("Earphone Microphone", NULL),
	SND_SOC_DAPM_HP("Earphone Headphone",   NULL),
	SND_SOC_DAPM_SPK("Internal Speaker",    NULL),
};

static const struct snd_soc_dapm_route uc924_dapm_routes[] = {
	{ "Earphone Headphone", NULL, "HPL" },
	{ "Earphone Headphone", NULL, "HPR" },
	{ "Internal Speaker",   NULL, "SPK" },
	{ "Earphone Microphone", NULL, "MICBIAS" },
	{ "MIC1LM",              NULL, "Earphone Microphone" },
};

static int uc924_hw_params(struct snd_pcm_substream *substream,
			   struct snd_pcm_hw_params *params)
{
	struct snd_soc_pcm_runtime *rtd      = substream->private_data;
	struct snd_soc_dai         *codec_dai = snd_soc_rtd_to_codec(rtd, 0);
	unsigned int                mclk     = params_rate(params) * 256;
	int ret;

	ret = snd_soc_dai_set_sysclk(codec_dai, 1, mclk, SND_SOC_CLOCK_IN);
	if (ret && ret != -ENOTSUPP) {
		dev_err(rtd->card->dev,
			"codec set_sysclk(%u) failed: %d\n", mclk, ret);
		return ret;
	}

	return 0;
}

static const struct snd_soc_ops uc924_ops = {
	.hw_params = uc924_hw_params,
};

SND_SOC_DAILINK_DEFS(uc924_link,
	DAILINK_COMP_ARRAY(COMP_EMPTY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()),
	DAILINK_COMP_ARRAY(COMP_EMPTY()));

static struct snd_soc_dai_link uc924_dai_link = {
	.name        = "htek-uc924-dai-link",
	.stream_name = "UC924 PCM",
	.dai_fmt     = SND_SOC_DAIFMT_DSP_B | SND_SOC_DAIFMT_CBC_CFC,
	.ops         = &uc924_ops,
	.cpus        = uc924_link_cpus,
	.num_cpus    = ARRAY_SIZE(uc924_link_cpus),
	.codecs      = uc924_link_codecs,
	.num_codecs  = ARRAY_SIZE(uc924_link_codecs),
	.platforms   = uc924_link_platforms,
	.num_platforms = ARRAY_SIZE(uc924_link_platforms),
};

static struct snd_soc_card uc924_card = {
	.name             = "Htek UC924",
	.owner            = THIS_MODULE,
	.dai_link         = &uc924_dai_link,
	.num_links        = 1,
	.dapm_widgets     = uc924_dapm_widgets,
	.num_dapm_widgets = ARRAY_SIZE(uc924_dapm_widgets),
	.dapm_routes      = uc924_dapm_routes,
	.num_dapm_routes  = ARRAY_SIZE(uc924_dapm_routes),
};

static int uc924_get_dlc_from_child(struct device *dev,
				    struct device_node *np,
				    const char *child_name,
				    struct snd_soc_dai_link_component *dlc)
{
	struct device_node *child;
	int ret;

	child = of_get_child_by_name(np, child_name);
	if (!child) {
		dev_err(dev, "Missing '%s' child node\n", child_name);
		return -ENODEV;
	}

	ret = snd_soc_of_get_dlc(child, NULL, dlc, 0);
	of_node_put(child);
	if (ret)
		dev_err(dev, "Failed to get DLC for '%s': %d\n",
			child_name, ret);

	return ret;
}

static int uc924_probe(struct platform_device *pdev)
{
	struct device_node *np = pdev->dev.of_node;
	struct uc924_priv  *priv;
	int ret;

	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	priv->dev = &pdev->dev;

	ret = uc924_get_dlc_from_child(&pdev->dev, np, "cpu",
				       &uc924_link_cpus[0]);
	if (ret)
		return ret;

	ret = uc924_get_dlc_from_child(&pdev->dev, np, "codec",
				       &uc924_link_codecs[0]);
	if (ret) {
		of_node_put(uc924_link_cpus[0].of_node);
		return ret;
	}
	
	uc924_link_platforms[0].of_node = uc924_link_cpus[0].of_node;
	
	// leaking of_node references?

	uc924_card.dev = &pdev->dev;
	snd_soc_card_set_drvdata(&uc924_card, priv);

	ret = devm_snd_soc_register_card(&pdev->dev, &uc924_card);
	of_node_put(uc924_link_cpus[0].of_node);
	of_node_put(uc924_link_codecs[0].of_node);
	if (ret) {
		dev_err(&pdev->dev, "snd_soc_register_card failed: %d\n", ret);
		return ret;
	}

	return 0;
}

static const struct of_device_id uc924_of_match[] = {
	{ .compatible = "htek,uc924-sound" },
	{ }
};
MODULE_DEVICE_TABLE(of, uc924_of_match);

static struct platform_driver uc924_driver = {
	.driver = {
		.name           = "htek-uc924-sound",
		.of_match_table = uc924_of_match,
	},
	.probe = uc924_probe,
};
module_platform_driver(uc924_driver);

MODULE_AUTHOR("Ondřej Jirman <megi@xff.cz>");
MODULE_DESCRIPTION("Htek UC924 ASoC Machine Driver");
MODULE_LICENSE("GPL v2");