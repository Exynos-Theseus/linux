// SPDX-License-Identifier: GPL-2.0-only
/*
 * STMicroelectronics FTS7AD56 (FingerTip S) touchscreen controller driver
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * A FingerTip S controller of a later generation than the one handled by
 * stmfts.c. The touch events have the same layout, but the reset, the
 * interrupt output enable, the event counter and the chip identification are
 * registers behind the 0xb6 command instead of single byte commands.
 *
 * The controller runs the firmware and the tuning data stored in its flash.
 * This driver does not load or update firmware and sends none of the commands
 * that write the flash or that run the auto tuning.
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/input.h>
#include <linux/input/mt.h>
#include <linux/input/touchscreen.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

/* Single byte commands */
#define FTS7_CMD_READ_ONE_EVENT		0x85
#define FTS7_CMD_READ_ALL_EVENTS	0x86
#define FTS7_CMD_SLEEP_IN		0x90
#define FTS7_CMD_SENSE_ON		0x93
#define FTS7_CMD_FLUSH_EVENTS		0xa1
#define FTS7_CMD_RELEASE_INFO		0xaa

/* Register access: command, address (big endian), then the value to write */
#define FTS7_CMD_REG			0xb6
#define FTS7_REG_CHIP_ID		0x0004
#define FTS7_REG_EVENT_COUNT		0x0023
#define FTS7_REG_SYSTEM_RESET		0x0028
#define FTS7_SYSTEM_RESET		0x80
#define FTS7_REG_INT			0x002c
#define FTS7_INT_ENABLE			0x48
#define FTS7_INT_DISABLE		0x08

/* A register read returns a dummy byte before the data */
#define FTS7_CHIP_ID_LEN		7
#define FTS7_CHIP_ID			0x3670
#define FTS7_EVENT_COUNT_LEN		2

/* Events */
#define FTS7_EVENT_SIZE			8
#define FTS7_EVENT_FIFO_DEPTH		32
#define FTS7_EV_TOUCH_MASK		0x0f
#define FTS7_EV_TOUCH_ENTER		0x03
#define FTS7_EV_TOUCH_LEAVE		0x04
#define FTS7_EV_TOUCH_MOTION		0x05
#define FTS7_EV_ERROR			0x0f
#define FTS7_EV_CONTROLLER_READY	0x10
#define FTS7_EV_INTERNAL_RELEASE_INFO	0x19
#define FTS7_EV_EXTERNAL_RELEASE_INFO	0x1a

/* Error event: the configuration area of the flash is not valid */
#define FTS7_ERROR_CONFIG		0x03

#define FTS7_MAX_FINGERS		10

/* Polls of the event queue while waiting for an answer */
#define FTS7_READY_POLLS		12
#define FTS7_READY_POLL_MS		20
#define FTS7_READY_MAX_ERRORS		33
#define FTS7_INFO_POLLS			12
#define FTS7_POWER_ON_ATTEMPTS		4

struct fts7 {
	struct i2c_client *client;
	struct input_dev *input;
	struct touchscreen_properties prop;
	struct regulator *avdd;
	struct regulator *vdd;
	u8 events[FTS7_EVENT_SIZE * FTS7_EVENT_FIFO_DEPTH];
};

static int fts7_command(struct fts7 *ts, u8 cmd)
{
	int ret;

	ret = i2c_master_send(ts->client, &cmd, sizeof(cmd));
	if (ret < 0)
		return ret;

	return ret == sizeof(cmd) ? 0 : -EIO;
}

static int fts7_write_reg(struct fts7 *ts, u16 reg, u8 val)
{
	u8 buf[4] = { FTS7_CMD_REG, reg >> 8, reg & 0xff, val };
	int ret;

	ret = i2c_master_send(ts->client, buf, sizeof(buf));
	if (ret < 0)
		return ret;

	return ret == sizeof(buf) ? 0 : -EIO;
}

static int fts7_read(struct fts7 *ts, const u8 *cmd, unsigned int cmd_len,
		     u8 *data, unsigned int len)
{
	struct i2c_msg msgs[] = {
		{
			.addr = ts->client->addr,
			.len = cmd_len,
			.buf = (u8 *)cmd,
		}, {
			.addr = ts->client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = data,
		},
	};
	int ret;

	ret = i2c_transfer(ts->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret < 0)
		return ret;

	return ret == ARRAY_SIZE(msgs) ? 0 : -EIO;
}

/* The first byte stored in @data is the dummy byte */
static int fts7_read_reg(struct fts7 *ts, u16 reg, u8 *data, unsigned int len)
{
	const u8 cmd[] = { FTS7_CMD_REG, reg >> 8, reg & 0xff };

	return fts7_read(ts, cmd, sizeof(cmd), data, len);
}

static int fts7_read_one_event(struct fts7 *ts, u8 *event)
{
	const u8 cmd = FTS7_CMD_READ_ONE_EVENT;

	return fts7_read(ts, &cmd, sizeof(cmd), event, FTS7_EVENT_SIZE);
}

static int fts7_regulators_on(struct fts7 *ts)
{
	int ret;

	ret = regulator_enable(ts->avdd);
	if (ret)
		return ret;

	ret = regulator_enable(ts->vdd);
	if (ret) {
		regulator_disable(ts->avdd);
		return ret;
	}

	usleep_range(5000, 6000);

	return 0;
}

static void fts7_regulators_off(struct fts7 *ts)
{
	regulator_disable(ts->vdd);
	regulator_disable(ts->avdd);
}

/* The controller reports the end of its start-up in the event queue */
static int fts7_wait_ready(struct fts7 *ts)
{
	struct device *dev = &ts->client->dev;
	u8 event[FTS7_EVENT_SIZE];
	unsigned int polls = 0;
	unsigned int errors = 0;
	int ret;

	while (polls < FTS7_READY_POLLS) {
		ret = fts7_read_one_event(ts, event);
		if (!ret && event[0] == FTS7_EV_CONTROLLER_READY)
			return 0;

		if (!ret && event[0] == FTS7_EV_ERROR) {
			if (event[1] == FTS7_ERROR_CONFIG &&
			    (event[2] == 0x01 || event[2] == 0x02)) {
				dev_err(dev, "configuration error %#04x\n",
					event[2]);
				return -EIO;
			}

			if (++errors > FTS7_READY_MAX_ERRORS)
				return -EIO;

			/* More events follow, read them without waiting */
			continue;
		}

		polls++;
		msleep(FTS7_READY_POLL_MS);
	}

	return -ETIMEDOUT;
}

/* Switch the supplies on, reset the controller and wait until it is ready */
static int fts7_power_on(struct fts7 *ts)
{
	unsigned int attempt;
	int ret;

	for (attempt = 0; attempt < FTS7_POWER_ON_ATTEMPTS; attempt++) {
		ret = fts7_regulators_on(ts);
		if (ret)
			return ret;

		ret = fts7_write_reg(ts, FTS7_REG_SYSTEM_RESET,
				     FTS7_SYSTEM_RESET);
		if (!ret) {
			usleep_range(10000, 11000);
			ret = fts7_wait_ready(ts);
			if (!ret)
				return 0;
		}

		fts7_regulators_off(ts);
		msleep(20);
	}

	return ret;
}

/* Called with the interrupt disabled */
static void fts7_power_off(struct fts7 *ts)
{
	struct device *dev = &ts->client->dev;
	int ret;

	ret = fts7_write_reg(ts, FTS7_REG_INT, FTS7_INT_DISABLE);
	if (!ret)
		ret = fts7_command(ts, FTS7_CMD_FLUSH_EVENTS);
	if (!ret)
		ret = fts7_command(ts, FTS7_CMD_SLEEP_IN);
	if (ret)
		dev_warn(dev, "failed to put the controller to sleep: %d\n",
			 ret);

	fts7_regulators_off(ts);
}

static int fts7_check_chip_id(struct fts7 *ts)
{
	struct device *dev = &ts->client->dev;
	u8 id[FTS7_CHIP_ID_LEN];
	int ret;

	ret = fts7_read_reg(ts, FTS7_REG_CHIP_ID, id, sizeof(id));
	if (ret)
		return ret;

	if (get_unaligned_be16(&id[1]) != FTS7_CHIP_ID) {
		dev_err(dev, "unsupported chip ID %*ph\n",
			(int)sizeof(id) - 1, &id[1]);
		return -ENODEV;
	}

	return 0;
}

/* Only for the log: the versions of what is stored in the flash */
static void fts7_log_release_info(struct fts7 *ts)
{
	struct device *dev = &ts->client->dev;
	u8 event[FTS7_EVENT_SIZE];
	unsigned int polls;
	int ret;

	ret = fts7_command(ts, FTS7_CMD_RELEASE_INFO);
	if (ret)
		goto err;

	for (polls = 0; polls < FTS7_INFO_POLLS; polls++) {
		ret = fts7_read_one_event(ts, event);
		if (ret)
			goto err;

		if (event[0] == FTS7_EV_INTERNAL_RELEASE_INFO) {
			dev_info(dev, "product %#04x, firmware %#06x, config %#06x\n",
				 event[2], get_unaligned_be16(&event[3]),
				 get_unaligned_le16(&event[5]));
		} else if (event[0] == FTS7_EV_EXTERNAL_RELEASE_INFO) {
			dev_info(dev, "release %#06x\n",
				 get_unaligned_be16(&event[1]));
			return;
		}
	}

	ret = -ETIMEDOUT;
err:
	dev_warn(dev, "failed to read the release information: %d\n", ret);
}

static void fts7_report_event(struct fts7 *ts, const u8 *event)
{
	struct device *dev = &ts->client->dev;
	struct input_dev *input = ts->input;
	unsigned int type = event[0] & FTS7_EV_TOUCH_MASK;
	unsigned int slot = event[0] >> 4;
	unsigned int x, y;

	if (type != FTS7_EV_TOUCH_ENTER && type != FTS7_EV_TOUCH_MOTION &&
	    type != FTS7_EV_TOUCH_LEAVE) {
		if (event[0] == FTS7_EV_ERROR)
			dev_warn_ratelimited(dev, "error event %*ph\n",
					     FTS7_EVENT_SIZE, event);
		else
			dev_dbg(dev, "event %*ph\n", FTS7_EVENT_SIZE, event);
		return;
	}

	if (slot >= FTS7_MAX_FINGERS)
		return;

	input_mt_slot(input, slot);

	if (type == FTS7_EV_TOUCH_LEAVE) {
		input_mt_report_slot_inactive(input);
		return;
	}

	x = event[1] | (event[2] & 0x0f) << 8;
	y = event[2] >> 4 | event[3] << 4;

	input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
	touchscreen_report_pos(input, &ts->prop, x, y, true);
	input_report_abs(input, ABS_MT_TOUCH_MAJOR, max(event[4], event[5]));
	input_report_abs(input, ABS_MT_TOUCH_MINOR, min(event[4], event[5]));
}

static irqreturn_t fts7_irq_handler(int irq, void *data)
{
	const u8 cmd = FTS7_CMD_READ_ALL_EVENTS;
	struct fts7 *ts = data;
	struct device *dev = &ts->client->dev;
	u8 count[FTS7_EVENT_COUNT_LEN];
	unsigned int i, n;
	int ret;

	ret = fts7_read_reg(ts, FTS7_REG_EVENT_COUNT, count, sizeof(count));
	if (ret) {
		dev_err_ratelimited(dev, "failed to read the event count: %d\n",
				    ret);
		return IRQ_HANDLED;
	}

	n = min(count[1] / 2, FTS7_EVENT_FIFO_DEPTH);
	if (!n)
		return IRQ_HANDLED;

	ret = fts7_read(ts, &cmd, sizeof(cmd), ts->events, n * FTS7_EVENT_SIZE);
	if (ret) {
		dev_err_ratelimited(dev, "failed to read the events: %d\n",
				    ret);
		return IRQ_HANDLED;
	}

	for (i = 0; i < n; i++)
		fts7_report_event(ts, &ts->events[i * FTS7_EVENT_SIZE]);

	input_mt_sync_frame(ts->input);
	input_sync(ts->input);

	return IRQ_HANDLED;
}

static int fts7_start(struct fts7 *ts)
{
	int ret;

	ret = fts7_power_on(ts);
	if (ret)
		return ret;

	ret = fts7_command(ts, FTS7_CMD_FLUSH_EVENTS);
	if (ret)
		goto err_power_off;

	usleep_range(10000, 11000);

	ret = fts7_command(ts, FTS7_CMD_SENSE_ON);
	if (ret)
		goto err_power_off;

	msleep(50);

	ret = fts7_write_reg(ts, FTS7_REG_INT, FTS7_INT_ENABLE);
	if (ret)
		goto err_power_off;

	enable_irq(ts->client->irq);

	return 0;

err_power_off:
	fts7_power_off(ts);
	return ret;
}

static void fts7_stop(struct fts7 *ts)
{
	disable_irq(ts->client->irq);
	fts7_power_off(ts);

	input_mt_drop_unused(ts->input);
	input_mt_sync_frame(ts->input);
	input_sync(ts->input);
}

static int fts7_input_open(struct input_dev *input)
{
	return fts7_start(input_get_drvdata(input));
}

static void fts7_input_close(struct input_dev *input)
{
	fts7_stop(input_get_drvdata(input));
}

/* Power the controller once to see that it is there and what it runs */
static int fts7_identify(struct fts7 *ts)
{
	int ret;

	ret = fts7_power_on(ts);
	if (ret)
		return ret;

	ret = fts7_check_chip_id(ts);
	if (!ret)
		fts7_log_release_info(ts);

	fts7_power_off(ts);

	return ret;
}

static int fts7_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct input_dev *input;
	struct fts7 *ts;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -ENODEV;

	ts = devm_kzalloc(dev, sizeof(*ts), GFP_KERNEL);
	if (!ts)
		return -ENOMEM;

	ts->client = client;
	i2c_set_clientdata(client, ts);

	ts->avdd = devm_regulator_get(dev, "avdd");
	if (IS_ERR(ts->avdd))
		return dev_err_probe(dev, PTR_ERR(ts->avdd),
				     "failed to get the avdd supply\n");

	ts->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(ts->vdd))
		return dev_err_probe(dev, PTR_ERR(ts->vdd),
				     "failed to get the vdd supply\n");

	input = devm_input_allocate_device(dev);
	if (!input)
		return -ENOMEM;

	ts->input = input;
	input->name = "STMicroelectronics FTS7AD56 touchscreen";
	input->id.bustype = BUS_I2C;
	input->open = fts7_input_open;
	input->close = fts7_input_close;
	input_set_drvdata(input, ts);

	input_set_capability(input, EV_ABS, ABS_MT_POSITION_X);
	input_set_capability(input, EV_ABS, ABS_MT_POSITION_Y);
	touchscreen_parse_properties(input, true, &ts->prop);
	if (!ts->prop.max_x || !ts->prop.max_y)
		return dev_err_probe(dev, -EINVAL,
				     "touchscreen-size-x and touchscreen-size-y are required\n");

	input_set_abs_params(input, ABS_MT_TOUCH_MAJOR, 0, 255, 0, 0);
	input_set_abs_params(input, ABS_MT_TOUCH_MINOR, 0, 255, 0, 0);

	ret = input_mt_init_slots(input, FTS7_MAX_FINGERS, INPUT_MT_DIRECT);
	if (ret)
		return ret;

	/*
	 * Another controller may be fitted instead and then uses the same
	 * interrupt line: take the line only once this one has answered.
	 */
	ret = fts7_identify(ts);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to identify the controller\n");

	/*
	 * The interrupt is level triggered and the line is low while the
	 * controller has no power, so it is only enabled while the controller
	 * runs.
	 */
	ret = devm_request_threaded_irq(dev, client->irq, NULL,
					fts7_irq_handler,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					dev_name(dev), ts);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the IRQ\n");

	return input_register_device(input);
}

static int fts7_suspend(struct device *dev)
{
	struct fts7 *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);

	if (input_device_enabled(ts->input))
		fts7_stop(ts);

	return 0;
}

static int fts7_resume(struct device *dev)
{
	struct fts7 *ts = dev_get_drvdata(dev);

	guard(mutex)(&ts->input->mutex);

	if (input_device_enabled(ts->input))
		return fts7_start(ts);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(fts7_pm_ops, fts7_suspend, fts7_resume);

static const struct of_device_id fts7_of_match[] = {
	{ .compatible = "st,fts7ad56" },
	{ }
};
MODULE_DEVICE_TABLE(of, fts7_of_match);

static const struct i2c_device_id fts7_id[] = {
	{ .name = "fts7ad56" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, fts7_id);

static struct i2c_driver fts7_driver = {
	.driver = {
		.name = "stmfts7",
		.of_match_table = fts7_of_match,
		.pm = pm_sleep_ptr(&fts7_pm_ops),
	},
	.probe = fts7_probe,
	.id_table = fts7_id,
};
module_i2c_driver(fts7_driver);

MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_DESCRIPTION("STMicroelectronics FTS7AD56 touchscreen controller driver");
MODULE_LICENSE("GPL");
