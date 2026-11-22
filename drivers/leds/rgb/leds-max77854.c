// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77854 RGB LED driver
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * The LED block of the MAX77854 has four current sinks. Each one has an 8 bit
 * current setting and a mode (off, on, blinking); the blink and ramp times are
 * shared by all four. The sinks are exposed as the colours of one multicolour
 * LED.
 *
 * How much current one step of the current setting is has not been
 * established, so the limit of every colour is given in the device tree as
 * the highest register value to use, and the driver scales to it.
 */

#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/led-class-multicolor.h>
#include <linux/leds.h>
#include <linux/math.h>
#include <linux/mfd/max77854.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/regmap.h>

#define MAX77854_LED_REG_BRT(led)	(MAX77854_PMIC_REG_LED0BRT + (led))

/* FIELD_PREP() for a mask that is not a compile-time constant */
static inline unsigned int field_prep(unsigned int mask, unsigned int val)
{
	return (val << __ffs(mask)) & mask;
}

struct max77854_led {
	struct led_classdev_mc mc;
	struct regmap *regmap;
	/* Serializes the updates of the LED registers and of @blinking. */
	struct mutex lock;
	/* Mask of the LEDEN fields of the sinks in use. */
	unsigned int leden_mask;
	/* Highest current setting of each colour, in the order of the colours. */
	u8 limit[MAX77854_LED_NUM];
	bool blinking;
};

/* Time a blinking LED is on for each setting of LEDBLNK, in milliseconds. */
static const u16 max77854_led_on_ms[] = {
	100, 200, 300, 400, 500, 750, 1000, 1250,
	1500, 1750, 2000, 2250, 2500, 2750, 3000, 3250,
};

/* Time a blinking LED is off for each setting of LEDBLNK, in milliseconds. */
static const u16 max77854_led_off_ms[] = {
	0, 500, 1000, 1500, 2000, 2500, 3000, 3500,
	4000, 4500, 5000, 6000, 7000, 8000, 10000, 12000,
};

/* The setting with the longest time that is not longer than the wanted one. */
static unsigned int max77854_led_time_code(const u16 *table, unsigned long ms)
{
	unsigned int code;

	for (code = 15; code > 0; code--)
		if (ms >= table[code])
			break;

	return code;
}

static unsigned int max77854_led_on_code(unsigned long ms)
{
	return max77854_led_time_code(max77854_led_on_ms, ms);
}

static unsigned int max77854_led_off_code(unsigned long ms)
{
	unsigned int code = max77854_led_time_code(max77854_led_off_ms, ms);

	/* Setting 0 means no off time at all. */
	if (ms && !code)
		code = 1;

	return code;
}

/*
 * The current setting for a brightness of 0 to 255 of a colour whose highest
 * setting is @limit. Anything but 0 lights the LED.
 */
static unsigned int max77854_led_level(unsigned int brightness, unsigned int limit)
{
	brightness = min(brightness, LED_FULL);

	return DIV_ROUND_UP(brightness * limit, LED_FULL);
}

/* Bring the sinks in line with the brightness of the colours. */
static int max77854_led_update(struct max77854_led *led)
{
	unsigned int mode = led->blinking ? MAX77854_LED_MODE_BLINK : MAX77854_LED_MODE_ON;
	unsigned int leden = 0;
	int ret;

	for (unsigned int i = 0; i < led->mc.num_colors; i++) {
		struct mc_subled *subled = &led->mc.subled_info[i];
		unsigned int level;

		level = max77854_led_level(subled->brightness, led->limit[i]);
		if (!level)
			continue;

		ret = regmap_write(led->regmap, MAX77854_LED_REG_BRT(subled->channel), level);
		if (ret)
			return ret;

		leden |= field_prep(MAX77854_LEDEN_MODE(subled->channel), mode);
	}

	return regmap_update_bits(led->regmap, MAX77854_PMIC_REG_LEDEN, led->leden_mask, leden);
}

static int max77854_led_brightness_set(struct led_classdev *cdev, enum led_brightness brightness)
{
	struct led_classdev_mc *mc = lcdev_to_mccdev(cdev);
	struct max77854_led *led = container_of(mc, struct max77854_led, mc);

	guard(mutex)(&led->lock);

	led_mc_calc_color_components(mc, brightness);
	if (!brightness)
		led->blinking = false;

	return max77854_led_update(led);
}

static int max77854_led_blink_set(struct led_classdev *cdev, unsigned long *delay_on,
				  unsigned long *delay_off)
{
	struct led_classdev_mc *mc = lcdev_to_mccdev(cdev);
	struct max77854_led *led = container_of(mc, struct max77854_led, mc);
	unsigned int on, off;
	int ret;

	if (!*delay_on && !*delay_off) {
		*delay_on = 500;
		*delay_off = 500;
	}

	on = max77854_led_on_code(*delay_on);
	off = max77854_led_off_code(*delay_off);

	guard(mutex)(&led->lock);

	ret = regmap_write(led->regmap, MAX77854_PMIC_REG_LEDBLNK,
			   FIELD_PREP(MAX77854_LEDBLNK_ON, on) |
			   FIELD_PREP(MAX77854_LEDBLNK_OFF, off));
	if (ret)
		return ret;

	/* An LED that is off blinks with its full brightness. */
	led_mc_calc_color_components(mc, cdev->brightness ?: cdev->max_brightness);
	led->blinking = true;

	ret = max77854_led_update(led);
	if (ret)
		return ret;

	*delay_on = max77854_led_on_ms[on];
	*delay_off = max77854_led_off_ms[off];

	return 0;
}

static const struct regmap_range max77854_led_ranges[] = {
	regmap_reg_range(MAX77854_PMIC_REG_LEDEN, MAX77854_PMIC_REG_LED3BRT),
	regmap_reg_range(MAX77854_PMIC_REG_LEDRMP, MAX77854_PMIC_REG_LEDRMP),
	regmap_reg_range(MAX77854_PMIC_REG_LEDBLNK, MAX77854_PMIC_REG_LEDBLNK),
};

static const struct regmap_access_table max77854_led_table = {
	.yes_ranges = max77854_led_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77854_led_ranges),
};

/*
 * The LED block shares the I2C address of the top level block. This register
 * map reaches the LED registers and nothing else.
 */
static const struct regmap_config max77854_led_regmap_config = {
	.name = "led",
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77854_PMIC_REG_LEDBLNK,
	.rd_table = &max77854_led_table,
	.wr_table = &max77854_led_table,
};

static void max77854_led_regmap_exit(void *regmap)
{
	regmap_exit(regmap);
}

static int max77854_led_parse(struct device *dev, struct max77854_led *led,
			      struct fwnode_handle *multi)
{
	struct mc_subled *subled;
	unsigned int count = 0;

	subled = devm_kcalloc(dev, MAX77854_LED_NUM, sizeof(*subled), GFP_KERNEL);
	if (!subled)
		return -ENOMEM;

	fwnode_for_each_available_child_node_scoped(multi, child) {
		u32 reg, color, limit;
		int ret;

		ret = fwnode_property_read_u32(child, "reg", &reg);
		if (ret || reg >= MAX77854_LED_NUM ||
		    (led->leden_mask & MAX77854_LEDEN_MODE(reg)))
			return dev_err_probe(dev, -EINVAL, "%pfw: invalid reg\n", child);

		ret = fwnode_property_read_u32(child, "color", &color);
		if (ret)
			return dev_err_probe(dev, ret, "%pfw: no color\n", child);

		/* Without a limit the LED would be allowed the full current. */
		ret = fwnode_property_read_u32(child, "max-brightness", &limit);
		if (ret || !limit || limit > LED_FULL)
			return dev_err_probe(dev, -EINVAL, "%pfw: invalid max-brightness\n",
					     child);

		subled[count].channel = reg;
		subled[count].color_index = color;
		led->limit[count] = limit;
		led->leden_mask |= MAX77854_LEDEN_MODE(reg);
		count++;
	}

	if (!count)
		return dev_err_probe(dev, -EINVAL, "No LED described\n");

	led->mc.subled_info = subled;
	led->mc.num_colors = count;

	return 0;
}

static int max77854_led_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct led_init_data init_data = {};
	struct max77854_led *led;
	int ret;

	struct fwnode_handle *multi __free(fwnode_handle) =
		device_get_named_child_node(dev, "multi-led");
	if (!multi)
		return dev_err_probe(dev, -ENODEV, "No multi-led node\n");

	led = devm_kzalloc(dev, sizeof(*led), GFP_KERNEL);
	if (!led)
		return -ENOMEM;

	ret = devm_mutex_init(dev, &led->lock);
	if (ret)
		return ret;

	/* Not devm_regmap_init_i2c(): that would tie the map to the parent. */
	led->regmap = regmap_init_i2c(to_i2c_client(dev->parent), &max77854_led_regmap_config);
	if (IS_ERR(led->regmap))
		return dev_err_probe(dev, PTR_ERR(led->regmap),
				     "Failed to set up the register map\n");

	ret = devm_add_action_or_reset(dev, max77854_led_regmap_exit, led->regmap);
	if (ret)
		return ret;

	ret = max77854_led_parse(dev, led, multi);
	if (ret)
		return ret;

	/* Start from a known state: the LEDs in use off, no ramp. */
	ret = regmap_update_bits(led->regmap, MAX77854_PMIC_REG_LEDEN, led->leden_mask, 0);
	if (!ret)
		ret = regmap_write(led->regmap, MAX77854_PMIC_REG_LEDRMP, 0);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to switch the LEDs off\n");

	led->mc.led_cdev.max_brightness = LED_FULL;
	led->mc.led_cdev.brightness_set_blocking = max77854_led_brightness_set;
	led->mc.led_cdev.blink_set = max77854_led_blink_set;

	platform_set_drvdata(pdev, led);

	init_data.fwnode = multi;
	ret = devm_led_classdev_multicolor_register_ext(dev, &led->mc, &init_data);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register the LED\n");

	return 0;
}

/* The chip stays powered when the system is off, and so would a lit LED. */
static void max77854_led_shutdown(struct platform_device *pdev)
{
	struct max77854_led *led = platform_get_drvdata(pdev);

	guard(mutex)(&led->lock);

	regmap_update_bits(led->regmap, MAX77854_PMIC_REG_LEDEN, led->leden_mask, 0);
}

static const struct of_device_id max77854_led_of_match[] = {
	{ .compatible = "maxim,max77854-rgb" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77854_led_of_match);

static struct platform_driver max77854_led_driver = {
	.driver = {
		.name = "max77854-rgb",
		.of_match_table = max77854_led_of_match,
	},
	.probe = max77854_led_probe,
	.shutdown = max77854_led_shutdown,
};
module_platform_driver(max77854_led_driver);

MODULE_DESCRIPTION("Maxim MAX77854 RGB LED driver");
MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_LICENSE("GPL");
