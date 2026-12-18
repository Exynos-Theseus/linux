// SPDX-License-Identifier: GPL-2.0-only
/*
 * ABOV MC96FT16xx touch key controller driver
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * A microcontroller with the firmware Samsung uses for the two capacitive
 * keys below the display of its phones. It also switches the backlight of
 * the keys.
 *
 * For 45 ms after power up the boot loader of the controller accepts the
 * command that starts a firmware update. This driver waits 150 ms before it
 * talks to the controller, and the only thing it ever writes is the backlight
 * command.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/interrupt.h>
#include <linux/leds.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>

/* Read: the key events. Write: the backlight command. */
#define ABOV_REG_KEYS			0x00
#define ABOV_CMD_LED_ON			0x10
#define ABOV_CMD_LED_OFF		0x20
#define ABOV_REG_FW_VERSION		0x01
#define ABOV_REG_MODEL			0x14

/* Two bits per key: 0 is no change, an even value press, an odd one release */
#define ABOV_KEY_EVENT_BITS		2
#define ABOV_KEY_EVENT_MASK		0x3
#define ABOV_KEY_EVENT_RELEASE		BIT(0)

#define ABOV_NUM_KEYS			2

#define ABOV_POWER_ON_DELAY_MS		150
#define ABOV_LED_DELAY_MS		20

struct abov_tk {
	struct i2c_client *client;
	struct input_dev *input;
	struct led_classdev led;
	struct regulator *vdd;
	/* Serializes the transfers and protects led_on and powered */
	struct mutex lock;
	u32 keycodes[ABOV_NUM_KEYS];
	bool led_on;
	bool powered;
};

/*
 * The controller wants the register address and the read as two transfers
 * with a stop in between.
 */
static int abov_tk_read(struct abov_tk *tk, u8 reg, u8 *val)
{
	int ret;

	guard(mutex)(&tk->lock);

	ret = i2c_master_send(tk->client, &reg, sizeof(reg));
	if (ret < 0)
		return ret;
	if (ret != sizeof(reg))
		return -EIO;

	ret = i2c_master_recv(tk->client, val, sizeof(*val));
	if (ret < 0)
		return ret;

	return ret == sizeof(*val) ? 0 : -EIO;
}

static int abov_tk_write_led(struct abov_tk *tk, bool on)
{
	const u8 buf[] = { ABOV_REG_KEYS,
			   on ? ABOV_CMD_LED_ON : ABOV_CMD_LED_OFF };
	int ret;

	lockdep_assert_held(&tk->lock);

	ret = i2c_master_send(tk->client, buf, sizeof(buf));
	if (ret < 0)
		return ret;
	if (ret != sizeof(buf))
		return -EIO;

	msleep(ABOV_LED_DELAY_MS);

	return 0;
}

static int abov_tk_led_set(struct led_classdev *led,
			   enum led_brightness brightness)
{
	struct abov_tk *tk = container_of(led, struct abov_tk, led);

	guard(mutex)(&tk->lock);

	tk->led_on = brightness != LED_OFF;

	/* Without power the backlight is off; resume restores the state */
	if (!tk->powered)
		return 0;

	return abov_tk_write_led(tk, tk->led_on);
}

static irqreturn_t abov_tk_irq_handler(int irq, void *data)
{
	struct abov_tk *tk = data;
	struct device *dev = &tk->client->dev;
	unsigned int i, event;
	u8 status;
	int ret;

	ret = abov_tk_read(tk, ABOV_REG_KEYS, &status);
	if (ret) {
		dev_err_ratelimited(dev, "failed to read the key events: %d\n",
				    ret);
		return IRQ_HANDLED;
	}

	for (i = 0; i < ABOV_NUM_KEYS; i++) {
		event = (status >> (i * ABOV_KEY_EVENT_BITS)) &
			ABOV_KEY_EVENT_MASK;
		if (!event)
			continue;

		input_event(tk->input, EV_MSC, MSC_SCAN, i);
		input_report_key(tk->input, tk->keycodes[i],
				 !(event & ABOV_KEY_EVENT_RELEASE));
	}

	input_sync(tk->input);

	return IRQ_HANDLED;
}

static int abov_tk_power_on(struct abov_tk *tk)
{
	int ret;

	ret = regulator_enable(tk->vdd);
	if (ret)
		return ret;

	/* Not before the boot loader of the controller has given up */
	msleep(ABOV_POWER_ON_DELAY_MS);

	return 0;
}

static void abov_tk_power_off(void *data)
{
	struct abov_tk *tk = data;

	/* a failed resume left it off already */
	if (tk->powered)
		regulator_disable(tk->vdd);
}

static int abov_tk_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct input_dev *input;
	struct abov_tk *tk;
	u8 version, model, status;
	unsigned int i;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	tk = devm_kzalloc(dev, sizeof(*tk), GFP_KERNEL);
	if (!tk)
		return -ENOMEM;

	tk->client = client;
	i2c_set_clientdata(client, tk);

	ret = devm_mutex_init(dev, &tk->lock);
	if (ret)
		return ret;

	tk->keycodes[0] = KEY_APPSELECT;
	tk->keycodes[1] = KEY_BACK;
	if (device_property_present(dev, "linux,keycodes")) {
		ret = device_property_read_u32_array(dev, "linux,keycodes",
						     tk->keycodes,
						     ABOV_NUM_KEYS);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to read linux,keycodes\n");
	}

	tk->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(tk->vdd))
		return dev_err_probe(dev, PTR_ERR(tk->vdd),
				     "failed to get the vdd supply\n");

	ret = abov_tk_power_on(tk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to power up\n");
	tk->powered = true;

	ret = devm_add_action_or_reset(dev, abov_tk_power_off, tk);
	if (ret)
		return ret;

	ret = abov_tk_read(tk, ABOV_REG_FW_VERSION, &version);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to read the firmware version\n");

	ret = abov_tk_read(tk, ABOV_REG_MODEL, &model);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the model\n");

	dev_info(dev, "firmware version %#04x, model %#04x\n", version, model);

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	tk->input = input;
	input->name = "ABOV MC96FT16xx touch keys";
	input->id.bustype = BUS_I2C;
	input->keycode = tk->keycodes;
	input->keycodemax = ABOV_NUM_KEYS;
	input->keycodesize = sizeof(tk->keycodes[0]);

	input_set_capability(input, EV_MSC, MSC_SCAN);
	for (i = 0; i < ABOV_NUM_KEYS; i++)
		input_set_capability(input, EV_KEY, tk->keycodes[i]);

	ret = input_register_device(input);
	if (ret)
		return ret;

	ret = devm_request_threaded_irq(dev, client->irq, NULL,
					abov_tk_irq_handler, IRQF_ONESHOT,
					dev_name(dev), tk);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the IRQ\n");

	/*
	 * The interrupt is edge triggered: if a key was touched before this
	 * point, the edge is gone. Read the events to make the controller
	 * release the line.
	 */
	ret = abov_tk_read(tk, ABOV_REG_KEYS, &status);
	if (ret)
		dev_warn(dev, "failed to read the key events: %d\n", ret);

	tk->led.name = "abov-touchkey::" LED_FUNCTION_KBD_BACKLIGHT;
	tk->led.max_brightness = LED_ON;
	tk->led.brightness_set_blocking = abov_tk_led_set;

	return devm_led_classdev_register(dev, &tk->led);
}

static int abov_tk_suspend(struct device *dev)
{
	struct abov_tk *tk = dev_get_drvdata(dev);
	unsigned int i;

	/* after a failed resume the IRQ is disabled and the supply off */
	scoped_guard(mutex, &tk->lock) {
		if (!tk->powered)
			return 0;
	}

	disable_irq(tk->client->irq);

	scoped_guard(mutex, &tk->lock) {
		tk->powered = false;
		regulator_disable(tk->vdd);
	}

	for (i = 0; i < ABOV_NUM_KEYS; i++)
		input_report_key(tk->input, tk->keycodes[i], 0);
	input_sync(tk->input);

	return 0;
}

static int abov_tk_resume(struct device *dev)
{
	struct abov_tk *tk = dev_get_drvdata(dev);
	int ret;

	scoped_guard(mutex, &tk->lock) {
		/*
		 * Keep the IRQ disabled and the keys off, but do not fail the
		 * system resume: the next resume tries again.
		 */
		ret = abov_tk_power_on(tk);
		if (ret) {
			dev_err(dev, "failed to power on: %d\n", ret);
			return 0;
		}

		tk->powered = true;
		if (tk->led_on) {
			ret = abov_tk_write_led(tk, true);
			if (ret)
				dev_warn(dev, "failed to restore the backlight: %d\n",
					 ret);
		}
	}

	enable_irq(tk->client->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(abov_tk_pm_ops, abov_tk_suspend,
				abov_tk_resume);

static const struct of_device_id abov_tk_of_match[] = {
	{ .compatible = "abov,mc96ft16xx" },
	{ }
};
MODULE_DEVICE_TABLE(of, abov_tk_of_match);

static const struct i2c_device_id abov_tk_id[] = {
	{ .name = "mc96ft16xx" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, abov_tk_id);

static struct i2c_driver abov_tk_driver = {
	.driver = {
		.name = "abov-mc96ft16xx",
		.of_match_table = abov_tk_of_match,
		.pm = pm_sleep_ptr(&abov_tk_pm_ops),
	},
	.probe = abov_tk_probe,
	.id_table = abov_tk_id,
};
module_i2c_driver(abov_tk_driver);

MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_DESCRIPTION("ABOV MC96FT16xx touch key controller driver");
MODULE_LICENSE("GPL");
