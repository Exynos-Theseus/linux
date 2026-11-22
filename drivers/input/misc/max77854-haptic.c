// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77854 haptic motor driver
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * The motor driver of the MAX77854 drives a linear resonant actuator from a
 * PWM signal of the SoC: the motor is driven at the PWM frequency divided by
 * 128, and the duty cycle sets the strength. A duty cycle of one half is no
 * drive at all. How far the duty cycle may go above that depends on the motor
 * and is given in the device tree.
 */

#include <linux/bitfield.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/math64.h>
#include <linux/mfd/max77854.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/pwm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/workqueue.h>

#define MAX77854_HAPTIC_MAX_MAGNITUDE	0xffff

struct max77854_haptic {
	struct device *dev;
	struct regmap *regmap;
	struct input_dev *input;
	struct pwm_device *pwm;
	struct regulator *supply;
	struct work_struct work;
	/* Serializes the work, the closing of the input device and suspend. */
	struct mutex lock;
	/* Longest high time of the PWM signal, in nanoseconds. */
	u64 max_duty;
	/* Written by the force feedback core in atomic context. */
	unsigned int magnitude;
	bool running;
};

/* The duty cycle for a magnitude: half the period for none, @max_duty for all. */
static u64 max77854_haptic_duty(u64 period, u64 max_duty, unsigned int magnitude)
{
	u64 idle = period / 2;

	if (magnitude > MAX77854_HAPTIC_MAX_MAGNITUDE)
		magnitude = MAX77854_HAPTIC_MAX_MAGNITUDE;

	return idle + div_u64((max_duty - idle) * magnitude, MAX77854_HAPTIC_MAX_MAGNITUDE);
}

static void max77854_haptic_stop(struct max77854_haptic *haptic)
{
	struct pwm_state state;
	int ret;

	if (!haptic->running)
		return;

	ret = regmap_clear_bits(haptic->regmap, MAX77854_PMIC_REG_MCONFIG, MAX77854_MCONFIG_MEN);
	if (ret)
		dev_err(haptic->dev, "Failed to switch the motor driver off: %d\n", ret);

	pwm_init_state(haptic->pwm, &state);
	state.duty_cycle = state.period / 2;
	state.enabled = false;
	ret = pwm_apply_might_sleep(haptic->pwm, &state);
	if (ret)
		dev_err(haptic->dev, "Failed to stop the PWM signal: %d\n", ret);

	haptic->running = false;
}

static void max77854_haptic_start(struct max77854_haptic *haptic, unsigned int magnitude)
{
	struct pwm_state state;
	int ret;

	pwm_init_state(haptic->pwm, &state);
	state.duty_cycle = max77854_haptic_duty(state.period, haptic->max_duty, magnitude);
	state.enabled = true;
	ret = pwm_apply_might_sleep(haptic->pwm, &state);
	if (ret) {
		dev_err(haptic->dev, "Failed to set the PWM signal: %d\n", ret);
		return;
	}

	if (haptic->running)
		return;

	ret = regmap_set_bits(haptic->regmap, MAX77854_PMIC_REG_MCONFIG, MAX77854_MCONFIG_MEN);
	if (ret) {
		dev_err(haptic->dev, "Failed to switch the motor driver on: %d\n", ret);
		pwm_disable(haptic->pwm);
		return;
	}

	haptic->running = true;
}

static void max77854_haptic_work(struct work_struct *work)
{
	struct max77854_haptic *haptic = container_of(work, struct max77854_haptic, work);
	unsigned int magnitude = READ_ONCE(haptic->magnitude);

	guard(mutex)(&haptic->lock);

	if (magnitude)
		max77854_haptic_start(haptic, magnitude);
	else
		max77854_haptic_stop(haptic);
}

static int max77854_haptic_play(struct input_dev *input, void *data, struct ff_effect *effect)
{
	struct max77854_haptic *haptic = input_get_drvdata(input);
	unsigned int magnitude;

	magnitude = effect->u.rumble.strong_magnitude;
	if (!magnitude)
		magnitude = effect->u.rumble.weak_magnitude;

	WRITE_ONCE(haptic->magnitude, magnitude);
	schedule_work(&haptic->work);

	return 0;
}

static int max77854_haptic_open(struct input_dev *input)
{
	struct max77854_haptic *haptic = input_get_drvdata(input);
	int ret;

	ret = regulator_enable(haptic->supply);
	if (ret) {
		dev_err(haptic->dev, "Failed to enable the motor supply: %d\n", ret);
		return ret;
	}

	/* The time the vendor driver waits between the supply and the bias. */
	usleep_range(6000, 7000);

	/*
	 * The bias is switched on and then left alone: nothing tells whether
	 * another block of the chip depends on it.
	 */
	ret = regmap_set_bits(haptic->regmap, MAX77854_PMIC_REG_MAINCTRL1,
			      MAX77854_MAINCTRL1_BIASEN);
	if (ret)
		goto err_disable;

	ret = regmap_update_bits(haptic->regmap, MAX77854_PMIC_REG_MCONFIG,
				 MAX77854_MCONFIG_MODE_LRA | MAX77854_MCONFIG_MEN |
				 MAX77854_MCONFIG_PDIV,
				 MAX77854_MCONFIG_MODE_LRA |
				 FIELD_PREP(MAX77854_MCONFIG_PDIV, MAX77854_MCONFIG_PDIV_128));
	if (ret)
		goto err_disable;

	return 0;

err_disable:
	dev_err(haptic->dev, "Failed to set up the motor driver: %d\n", ret);
	regulator_disable(haptic->supply);

	return ret;
}

static void max77854_haptic_close(struct input_dev *input)
{
	struct max77854_haptic *haptic = input_get_drvdata(input);

	cancel_work_sync(&haptic->work);

	scoped_guard(mutex, &haptic->lock)
		max77854_haptic_stop(haptic);

	regulator_disable(haptic->supply);
}

static const struct regmap_range max77854_haptic_ranges[] = {
	regmap_reg_range(MAX77854_PMIC_REG_MAINCTRL1, MAX77854_PMIC_REG_MAINCTRL1),
	regmap_reg_range(MAX77854_PMIC_REG_MCONFIG, MAX77854_PMIC_REG_MCONFIG),
};

static const struct regmap_access_table max77854_haptic_table = {
	.yes_ranges = max77854_haptic_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77854_haptic_ranges),
};

/*
 * The motor driver shares the I2C address of the top level block. This
 * register map reaches the two registers it needs and nothing else.
 */
static const struct regmap_config max77854_haptic_regmap_config = {
	.name = "haptic",
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77854_PMIC_REG_MCONFIG,
	.rd_table = &max77854_haptic_table,
	.wr_table = &max77854_haptic_table,
};

static void max77854_haptic_regmap_exit(void *regmap)
{
	regmap_exit(regmap);
}

static int max77854_haptic_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct max77854_haptic *haptic;
	struct pwm_args args;
	u32 max_duty;
	int ret;

	haptic = devm_kzalloc(dev, sizeof(*haptic), GFP_KERNEL);
	if (!haptic)
		return -ENOMEM;

	haptic->dev = dev;
	INIT_WORK(&haptic->work, max77854_haptic_work);

	ret = devm_mutex_init(dev, &haptic->lock);
	if (ret)
		return ret;

	/* Not devm_regmap_init_i2c(): that would tie the map to the parent. */
	haptic->regmap = regmap_init_i2c(to_i2c_client(dev->parent),
					 &max77854_haptic_regmap_config);
	if (IS_ERR(haptic->regmap))
		return dev_err_probe(dev, PTR_ERR(haptic->regmap),
				     "Failed to set up the register map\n");

	ret = devm_add_action_or_reset(dev, max77854_haptic_regmap_exit, haptic->regmap);
	if (ret)
		return ret;

	haptic->pwm = devm_pwm_get(dev, NULL);
	if (IS_ERR(haptic->pwm))
		return dev_err_probe(dev, PTR_ERR(haptic->pwm), "Failed to get the PWM\n");

	haptic->supply = devm_regulator_get(dev, "haptic");
	if (IS_ERR(haptic->supply))
		return dev_err_probe(dev, PTR_ERR(haptic->supply),
				     "Failed to get the motor supply\n");

	/* Without a limit the motor would be allowed the full drive. */
	ret = device_property_read_u32(dev, "maxim,max-duty-cycle-ns", &max_duty);
	if (ret)
		return dev_err_probe(dev, ret, "No maxim,max-duty-cycle-ns\n");

	pwm_get_args(haptic->pwm, &args);
	if (!args.period || max_duty < args.period / 2 || max_duty > args.period)
		return dev_err_probe(dev, -EINVAL,
				     "A highest duty cycle of %u ns does not fit a period of %llu ns\n",
				     max_duty, args.period);

	haptic->max_duty = max_duty;

	haptic->input = devm_input_allocate_device(dev);
	if (!haptic->input)
		return -ENOMEM;

	haptic->input->name = "max77854-haptic";
	haptic->input->id.bustype = BUS_I2C;
	haptic->input->open = max77854_haptic_open;
	haptic->input->close = max77854_haptic_close;
	input_set_drvdata(haptic->input, haptic);
	input_set_capability(haptic->input, EV_FF, FF_RUMBLE);

	ret = input_ff_create_memless(haptic->input, NULL, max77854_haptic_play);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to set up force feedback\n");

	platform_set_drvdata(pdev, haptic);

	ret = input_register_device(haptic->input);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register the input device\n");

	return 0;
}

/* The chip stays powered when the system is off. */
static void max77854_haptic_shutdown(struct platform_device *pdev)
{
	struct max77854_haptic *haptic = platform_get_drvdata(pdev);

	cancel_work_sync(&haptic->work);

	guard(mutex)(&haptic->lock);

	max77854_haptic_stop(haptic);
}

static int max77854_haptic_suspend(struct device *dev)
{
	struct max77854_haptic *haptic = dev_get_drvdata(dev);

	cancel_work_sync(&haptic->work);

	guard(mutex)(&haptic->lock);

	max77854_haptic_stop(haptic);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(max77854_haptic_pm_ops, max77854_haptic_suspend, NULL);

static const struct of_device_id max77854_haptic_of_match[] = {
	{ .compatible = "maxim,max77854-haptic" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77854_haptic_of_match);

static struct platform_driver max77854_haptic_driver = {
	.driver = {
		.name = "max77854-haptic",
		.of_match_table = max77854_haptic_of_match,
		.pm = pm_sleep_ptr(&max77854_haptic_pm_ops),
	},
	.probe = max77854_haptic_probe,
	.shutdown = max77854_haptic_shutdown,
};
module_platform_driver(max77854_haptic_driver);

MODULE_DESCRIPTION("Maxim MAX77854 haptic motor driver");
MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_LICENSE("GPL");
