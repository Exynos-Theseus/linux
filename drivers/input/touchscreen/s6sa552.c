// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S6SA552 touchscreen controller driver
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * An older relative of the S6SY761: the commands have other numbers and the
 * coordinate events another layout, so it does not fit s6sy761.c.
 *
 * Several command bytes of this controller mean something else when they are
 * followed by data, including writes to its flash. This driver only sends the
 * commands defined below, in the form given there. It does not load or update
 * firmware, does not calibrate and does not write the non-volatile memory.
 */

#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/jiffies.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>

/* Commands without parameters */
#define S6SA552_CMD_SENSE_ON		0x40
/* Command with one parameter byte: the functions to enable */
#define S6SA552_CMD_SET_TOUCH_FUNCTION	0x63
#define S6SA552_TOUCH_FUNCTION_TOUCH	BIT(0)
/* Commands followed by a read */
#define S6SA552_CMD_BOOT_STATUS		0x55
#define S6SA552_BOOT_STATUS_APPLICATION	0x20
#define S6SA552_CMD_READ_ONE_EVENT	0x71
#define S6SA552_CMD_IMAGE_VERSION	0xa5
#define S6SA552_IMAGE_VERSION_LEN	4

/* Events */
#define S6SA552_EVENT_SIZE		8
#define S6SA552_EVENT_TYPE_SHIFT	6
#define S6SA552_EVENT_TYPE_STATUS	0
#define S6SA552_EVENT_TYPE_COORDINATE	1

/* Status events: byte 0 is the kind, byte 1 the code */
#define S6SA552_STATUS_ACK		0x01
#define S6SA552_STATUS_ERROR		0x02
#define S6SA552_ACK_BOOT_COMPLETE	0x0c
#define S6SA552_BOOT_BY_WATCHDOG	0x20	/* byte 2 of boot complete */
#define S6SA552_ERROR_QUEUE_FULL	0x29

/* Coordinate events */
#define S6SA552_COORD_ACTION_MASK	GENMASK(2, 0)	/* byte 0 */
#define S6SA552_COORD_ACTION_PRESS	1
#define S6SA552_COORD_ACTION_MOVE	2
#define S6SA552_COORD_ACTION_RELEASE	3
#define S6SA552_COORD_TYPE_MASK		GENMASK(5, 3)	/* byte 0 */
#define S6SA552_COORD_TYPE_NORMAL	0
#define S6SA552_COORD_TYPE_GLOVE	3
#define S6SA552_COORD_TYPE_PALM		6
#define S6SA552_COORD_ID_MASK		GENMASK(3, 0)	/* byte 1, from 1 */

#define S6SA552_MAX_FINGERS		10

/* The controller wants a stop and a pause between a command and its read */
#define S6SA552_READ_DELAY_US		100

#define S6SA552_BOOT_DELAY_MS		60
#define S6SA552_BOOT_POLLS		101
#define S6SA552_BOOT_POLL_MS		20
/*
 * Supplies off for at least this long before the next power up, and how often
 * to try a start: an open right after a close sometimes found the controller
 * not answering on the bus (-ENXIO) and touch stayed dead until a reboot.
 */
#define S6SA552_POWER_OFF_MS		100
#define S6SA552_START_TRIES		3
/* Bound for one interrupt; the line stays low while events are left */
#define S6SA552_MAX_EVENTS_PER_IRQ	128

struct s6sa552 {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct regulator *vdd;
	struct regulator *avdd;
	unsigned long off_jiffies;
	bool running;		/* powered, sensing, IRQ enabled */
};

static int s6sa552_command(struct s6sa552 *ts, u8 cmd)
{
	int ret;

	ret = i2c_master_send(ts->client, &cmd, sizeof(cmd));
	if (ret < 0)
		return ret;

	return ret == sizeof(cmd) ? 0 : -EIO;
}

static int s6sa552_command_param(struct s6sa552 *ts, u8 cmd, u8 param)
{
	u8 buf[2] = { cmd, param };
	int ret;

	ret = i2c_master_send(ts->client, buf, sizeof(buf));
	if (ret < 0)
		return ret;

	return ret == sizeof(buf) ? 0 : -EIO;
}

static int s6sa552_read(struct s6sa552 *ts, u8 cmd, u8 *data, unsigned int len)
{
	int ret;

	ret = s6sa552_command(ts, cmd);
	if (ret)
		return ret;

	usleep_range(S6SA552_READ_DELAY_US, 2 * S6SA552_READ_DELAY_US);

	ret = i2c_master_recv(ts->client, data, len);
	if (ret < 0)
		return ret;

	return ret == len ? 0 : -EIO;
}

static int s6sa552_regulators_on(struct s6sa552 *ts)
{
	unsigned long ready = ts->off_jiffies +
			      msecs_to_jiffies(S6SA552_POWER_OFF_MS);
	unsigned long now = jiffies;
	int ret;

	if (ts->off_jiffies && time_before(now, ready))
		msleep(jiffies_to_msecs(ready - now) + 1);

	ret = regulator_enable(ts->vdd);
	if (ret)
		return ret;

	ret = regulator_enable(ts->avdd);
	if (ret) {
		regulator_disable(ts->vdd);
		return ret;
	}

	usleep_range(5000, 6000);

	return 0;
}

static void s6sa552_regulators_off(struct s6sa552 *ts)
{
	regulator_disable(ts->vdd);
	regulator_disable(ts->avdd);
	ts->off_jiffies = jiffies;
}

/*
 * The controller reports the end of its start-up in the event queue. Not
 * finding the report is not an error: it is only there after a power up.
 */
static int s6sa552_wait_boot(struct s6sa552 *ts)
{
	u8 event[S6SA552_EVENT_SIZE];
	unsigned int polls;
	int ret;

	msleep(S6SA552_BOOT_DELAY_MS);

	for (polls = 0; polls < S6SA552_BOOT_POLLS; polls++) {
		ret = s6sa552_read(ts, S6SA552_CMD_READ_ONE_EVENT, event,
				   sizeof(event));
		if (ret)
			return ret;

		if (event[0] == S6SA552_STATUS_ACK &&
		    event[1] == S6SA552_ACK_BOOT_COMPLETE)
			return 0;

		msleep(S6SA552_BOOT_POLL_MS);
	}

	dev_dbg(&ts->client->dev, "no boot complete event\n");

	return 0;
}

static int s6sa552_power_on(struct s6sa552 *ts)
{
	int ret;

	ret = s6sa552_regulators_on(ts);
	if (ret)
		return ret;

	ret = s6sa552_wait_boot(ts);
	if (ret)
		s6sa552_regulators_off(ts);

	return ret;
}

static void s6sa552_release_all(struct s6sa552 *ts)
{
	input_mt_drop_unused(ts->input);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static void s6sa552_report_coordinate(struct s6sa552 *ts, const u8 *event)
{
	struct input_dev *input = ts->input;
	unsigned int action = event[0] & S6SA552_COORD_ACTION_MASK;
	unsigned int type = (event[0] & S6SA552_COORD_TYPE_MASK) >> 3;
	unsigned int id = event[1] & S6SA552_COORD_ID_MASK;
	unsigned int x, y;

	if (id < 1 || id > S6SA552_MAX_FINGERS)
		return;

	if (type != S6SA552_COORD_TYPE_NORMAL &&
	    type != S6SA552_COORD_TYPE_GLOVE &&
	    type != S6SA552_COORD_TYPE_PALM)
		return;

	input_mt_slot(input, id - 1);

	switch (action) {
	case S6SA552_COORD_ACTION_RELEASE:
		input_mt_report_slot_inactive(input);
		break;
	case S6SA552_COORD_ACTION_PRESS:
	case S6SA552_COORD_ACTION_MOVE:
		x = event[2] << 4 | event[4] >> 4;
		y = event[3] << 4 | (event[4] & 0x0f);

		input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
		touchscreen_report_pos(input, &ts->prop, x, y, true);
		input_report_abs(input, ABS_MT_TOUCH_MAJOR, event[6]);
		input_report_abs(input, ABS_MT_TOUCH_MINOR, event[7]);
		break;
	default:
		break;
	}
}

/* Returns true when the touches of the current frame have to be dropped */
static bool s6sa552_handle_status(struct s6sa552 *ts, const u8 *event)
{
	struct device *dev = &ts->client->dev;
	int ret;

	if (!event[0])
		return false;

	if (event[0] == S6SA552_STATUS_ACK &&
	    event[1] == S6SA552_ACK_BOOT_COMPLETE) {
		if (event[2] != S6SA552_BOOT_BY_WATCHDOG)
			return false;

		/* The controller restarted itself and stopped sensing */
		dev_warn(dev, "controller reset by its watchdog\n");
		ret = s6sa552_command(ts, S6SA552_CMD_SENSE_ON);
		if (ret)
			dev_err(dev, "failed to switch sensing on: %d\n", ret);
		return true;
	}

	if (event[0] == S6SA552_STATUS_ERROR) {
		dev_warn_ratelimited(dev, "error event %*ph\n",
				     S6SA552_EVENT_SIZE, event);
		return event[1] == S6SA552_ERROR_QUEUE_FULL;
	}

	dev_dbg(dev, "status event %*ph\n", S6SA552_EVENT_SIZE, event);

	return false;
}

static irqreturn_t s6sa552_irq_handler(int irq, void *data)
{
	struct s6sa552 *ts = data;
	struct device *dev = &ts->client->dev;
	u8 event[S6SA552_EVENT_SIZE];
	unsigned int i, type;
	bool drop = false;
	int ret;

	/* Read until the queue is empty: a status event ends the reading */
	for (i = 0; i < S6SA552_MAX_EVENTS_PER_IRQ; i++) {
		ret = s6sa552_read(ts, S6SA552_CMD_READ_ONE_EVENT, event,
				   sizeof(event));
		if (ret) {
			dev_err_ratelimited(dev, "failed to read an event: %d\n",
					    ret);
			break;
		}

		type = event[0] >> S6SA552_EVENT_TYPE_SHIFT;
		if (type == S6SA552_EVENT_TYPE_STATUS) {
			drop = s6sa552_handle_status(ts, event);
			break;
		}

		if (type == S6SA552_EVENT_TYPE_COORDINATE)
			s6sa552_report_coordinate(ts, event);
		else
			dev_dbg(dev, "event %*ph\n", S6SA552_EVENT_SIZE, event);
	}

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	if (drop)
		s6sa552_release_all(ts);

	return IRQ_HANDLED;
}

static int s6sa552_try_start(struct s6sa552 *ts)
{
	int ret;

	ret = s6sa552_power_on(ts);
	if (ret)
		return ret;

	ret = s6sa552_command_param(ts, S6SA552_CMD_SET_TOUCH_FUNCTION,
				    S6SA552_TOUCH_FUNCTION_TOUCH);
	if (!ret)
		ret = s6sa552_command(ts, S6SA552_CMD_SENSE_ON);
	if (ret)
		s6sa552_regulators_off(ts);

	return ret;
}

static int s6sa552_start(struct s6sa552 *ts)
{
	struct device *dev = &ts->client->dev;
	unsigned int try;
	int ret;

	for (try = 1; try <= S6SA552_START_TRIES; try++) {
		ret = s6sa552_try_start(ts);
		if (!ret)
			break;
		dev_warn(dev, "start %u of %u failed: %d\n", try,
			 S6SA552_START_TRIES, ret);
	}
	if (ret) {
		dev_err(dev, "the controller does not start: %d\n", ret);
		return ret;
	}

	enable_irq(ts->client->irq);
	ts->running = true;

	return 0;
}

/*
 * A failed start leaves the controller off and the IRQ disabled while the
 * input device stays open, so only undo what a successful start did: a
 * second disable_irq() would leave the IRQ off after the next start, and
 * the supplies would be disabled once too often.
 */
static void s6sa552_stop(struct s6sa552 *ts)
{
	if (!ts->running)
		return;

	disable_irq(ts->client->irq);
	s6sa552_regulators_off(ts);
	s6sa552_release_all(ts);
	ts->running = false;
}

static int s6sa552_input_open(struct input_dev *input)
{
	return s6sa552_start(input_get_drvdata(input));
}

static void s6sa552_input_close(struct input_dev *input)
{
	s6sa552_stop(input_get_drvdata(input));
}

/* Power the controller once to see that it is there and runs its firmware */
static int s6sa552_identify(struct s6sa552 *ts)
{
	struct device *dev = &ts->client->dev;
	u8 version[S6SA552_IMAGE_VERSION_LEN];
	u8 status;
	int ret;

	/*
	 * The supplies may be on since the boot loader. Cycle them, so that
	 * the controller starts from a known state.
	 */
	ret = s6sa552_regulators_on(ts);
	if (ret)
		return ret;
	s6sa552_regulators_off(ts);
	msleep(20);

	ret = s6sa552_power_on(ts);
	if (ret)
		return ret;

	ret = s6sa552_read(ts, S6SA552_CMD_BOOT_STATUS, &status,
			   sizeof(status));
	if (ret)
		goto out;

	if (status != S6SA552_BOOT_STATUS_APPLICATION) {
		dev_err(dev, "not running its firmware, boot status %#04x\n",
			status);
		ret = -ENODEV;
		goto out;
	}

	ret = s6sa552_read(ts, S6SA552_CMD_IMAGE_VERSION, version,
			   sizeof(version));
	if (ret)
		goto out;

	dev_info(dev, "firmware image version %*ph\n", (int)sizeof(version),
		 version);

out:
	s6sa552_regulators_off(ts);

	return ret;
}

static int s6sa552_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct input_dev *input;
	struct s6sa552 *ts;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	i2c_set_clientdata(client, ts);

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd),
				     "failed to get the vdd supply\n");

	ts->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ts->avdd))
		return dev_err_probe(dev, PTR_ERR(ts->avdd),
				     "failed to get the avdd supply\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	ts->input = input;
	input->name = "Samsung S6SA552 touchscreen";
	input->id.bustype = BUS_I2C;
	input->open = s6sa552_input_open;
	input->close = s6sa552_input_close;
	input_set_drvdata(input, ts);

	input_set_capability(input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_Y);
	touchscreen_parse_properties(input, true, &ts->prop);
	if (!ts->prop.max_x || !ts->prop.max_y)
		return dev_err_probe(dev, -EINVAL,
				     "touchscreen-size-x and touchscreen-size-y are required\n");

	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);

	ret = input_mt_init_slots(input, S6SA552_MAX_FINGERS, INPUT_MT_DIRECT);
	if (ret)
		return ret;

	/*
	 * Another controller may be fitted instead and then uses the same
	 * interrupt line: take the line only once this one has answered.
	 */
	ret = s6sa552_identify(ts);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to identify the controller\n");

	/*
	 * The interrupt is level triggered and the line is low while the
	 * controller has no power, so it is only enabled while the controller
	 * runs.
	 */
	ret = devm_request_threaded_irq(dev, client->irq, NULL,
					s6sa552_irq_handler,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the IRQ\n");

	return input_register_device(input);
}

static int s6sa552_suspend(struct device *dev)
{
	struct s6sa552 *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);

	if (input_device_enabled(ts->input))
		s6sa552_stop(ts);

	return 0;
}

static int s6sa552_resume(struct device *dev)
{
	struct s6sa552 *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);

	/*
	 * A controller that does not start must not fail the system resume;
	 * the next resume tries again.
	 */
	if (input_device_enabled(ts->input) && !ts->running)
		s6sa552_start(ts);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(s6sa552_pm_ops, s6sa552_suspend,
				s6sa552_resume);

static const struct of_device_id s6sa552_of_match[] = {
	{ .compatible = "samsung,s6sa552" },
	{ }
};
MODULE_DEVICE_TABLE(of, s6sa552_of_match);

static const struct i2c_device_id s6sa552_id[] = {
	{ .name = "s6sa552" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, s6sa552_id);

static struct i2c_driver s6sa552_driver = {
	.driver = {
		.name = "s6sa552",
		.of_match_table = s6sa552_of_match,
		.pm = pm_sleep_ptr(&s6sa552_pm_ops),
	},
	.probe = s6sa552_probe,
	.id_table = s6sa552_id,
};
module_i2c_driver(s6sa552_driver);

MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_DESCRIPTION("Samsung S6SA552 touchscreen controller driver");
MODULE_LICENSE("GPL");
