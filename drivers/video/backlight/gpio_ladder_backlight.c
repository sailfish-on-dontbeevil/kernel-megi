// SPDX-License-Identifier: GPL-2.0-only
/*
 * Binary weighted GPIO ladder backlight
 *
 * Copyright (c) 2026 Ondřej Jirman <megi@xff.cz>
 */

#include <linux/backlight.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/init.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/slab.h>

struct gpio_ladder_backlight {
	struct gpio_descs *gpios;
};

static int gpio_ladder_update_status(struct backlight_device *bl)
{
	struct gpio_ladder_backlight *gbl = bl_get_data(bl);
	unsigned int brightness = backlight_get_brightness(bl);
	unsigned int num_gpios = gbl->gpios->ndescs;
	DECLARE_BITMAP(values, 16);
	unsigned int i;

	bitmap_zero(values, num_gpios);
	/*
	 * First GPIO is MSB (highest weight).
	 * Encode brightness into binary across GPIO array.
	 */
	for (i = 0; i < num_gpios; i++) {
		unsigned int bit = num_gpios - i - 1;

		if (!!(brightness & BIT(bit)))
			bitmap_set(values, i, 1);
	}

	return gpiod_set_array_value_cansleep(num_gpios,
				       gbl->gpios->desc,
				       NULL,
				       values);
}

static const struct backlight_ops gpio_ladder_ops = {
	.options         = BL_CORE_SUSPENDRESUME,
	.update_status   = gpio_ladder_update_status,
};

static int gpio_ladder_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct backlight_properties props;
	struct backlight_device *bl;
	struct gpio_ladder_backlight *gbl;
	u32 value;
	int ret;

	gbl = devm_kzalloc(dev, sizeof(*gbl), GFP_KERNEL);
	if (!gbl)
		return -ENOMEM;

	gbl->gpios = devm_gpiod_get_array(dev, "control", GPIOD_OUT_LOW);
	if (IS_ERR(gbl->gpios))
		return dev_err_probe(dev, PTR_ERR(gbl->gpios),
				     "Failed to get control-gpios\n");

	if (gbl->gpios->ndescs == 0 || gbl->gpios->ndescs > 16)
		return dev_err_probe(dev, -EINVAL,
				     "Failed to get control-gpios, we need 1 to 16 gpios\n");

	memset(&props, 0, sizeof(props));
	props.type = BACKLIGHT_RAW;
	/*
	 * N GPIOs -> 2^N - 1 brightness levels
	 */
	props.max_brightness = (1U << gbl->gpios->ndescs) - 1;

	bl = devm_backlight_device_register(dev, dev_name(dev),
					    dev, gbl,
					    &gpio_ladder_ops, &props);
	if (IS_ERR(bl))
		return PTR_ERR(bl);

	ret = of_property_read_u32(dev->of_node, "default-brightness-level", &value);
	if (ret < 0)
		return ret;

	bl->props.brightness = value;

	ret = backlight_update_status(bl);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, bl);
	return 0;
}

static const struct of_device_id gpio_ladder_of_match[] = {
	{ .compatible = "gpio-ladder-backlight" },
	{ }
};
MODULE_DEVICE_TABLE(of, gpio_ladder_of_match);

static struct platform_driver gpio_ladder_driver = {
	.driver = {
		.name           = "gpio-ladder-backlight",
		.of_match_table = gpio_ladder_of_match,
	},
	.probe = gpio_ladder_probe,
};

module_platform_driver(gpio_ladder_driver);

MODULE_AUTHOR("Ondřej Jirman <megi@xff.cz>");
MODULE_DESCRIPTION("Binary weighted GPIO ladder Backlight Driver");
MODULE_LICENSE("GPL");
