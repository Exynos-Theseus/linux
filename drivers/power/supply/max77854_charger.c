// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77854 charger: status reporting
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * This driver reports what the charger is doing and how the boot loader left
 * it configured. It never writes to the chip: the register map refuses every
 * write, the charger interrupts are left alone (using them would need a write
 * to the interrupt mask) and the watchdog of the charger is not serviced.
 */

#include <linux/bitfield.h>
#include <linux/devm-helpers.h>
#include <linux/i2c.h>
#include <linux/mfd/max77854.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/power_supply.h>
#include <linux/regmap.h>
#include <linux/string.h>
#include <linux/string_choices.h>
#include <linux/workqueue.h>

#define MAX77854_CHG_POLL_INTERVAL	(5 * HZ)

struct max77854_charger {
	struct device *dev;
	struct regmap *regmap;
	struct power_supply *psy;
	struct delayed_work poll;
	/* INT_OK, DETAILS_00 and DETAILS_01 as last seen by the poll */
	u8 seen[3];
};

/*
 * The interrupt register is left out: reading it clears the pending
 * interrupts, which belong to whoever enables them.
 */
static bool max77854_chg_readable_reg(struct device *dev, unsigned int reg)
{
	return reg >= MAX77854_CHG_REG_INT_MASK && reg <= MAX77854_CHG_REG_CNFG_14;
}

static bool max77854_chg_writeable_reg(struct device *dev, unsigned int reg)
{
	return false;
}

static const struct regmap_config max77854_chg_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77854_CHG_REG_CNFG_14,
	.readable_reg = max77854_chg_readable_reg,
	.writeable_reg = max77854_chg_writeable_reg,
};

static int max77854_chg_online(struct max77854_charger *chg, int *val)
{
	unsigned int ok;
	int ret;

	ret = regmap_read(chg->regmap, MAX77854_CHG_REG_INT_OK, &ok);
	if (ret)
		return ret;

	*val = !!(ok & (MAX77854_CHG_INT_CHGIN | MAX77854_CHG_INT_WCIN));

	return 0;
}

static int max77854_chg_present(struct max77854_charger *chg, int *val)
{
	unsigned int ok, dtls;
	int ret;

	ret = regmap_read(chg->regmap, MAX77854_CHG_REG_INT_OK, &ok);
	if (ret)
		return ret;

	ret = regmap_read(chg->regmap, MAX77854_CHG_REG_DETAILS_00, &dtls);
	if (ret)
		return ret;

	*val = (ok & MAX77854_CHG_INT_BATP) ||
	       !(dtls & MAX77854_CHG_DETAILS_00_BATP_DTLS);

	return 0;
}

static int max77854_chg_status(struct max77854_charger *chg, int *val)
{
	unsigned int dtls;
	int ret;

	ret = regmap_read(chg->regmap, MAX77854_CHG_REG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77854_CHG_DETAILS_01_CHG_DTLS, dtls)) {
	case MAX77854_CHG_DTLS_PREQUAL:
	case MAX77854_CHG_DTLS_FAST_CC:
	case MAX77854_CHG_DTLS_FAST_CV:
		*val = POWER_SUPPLY_STATUS_CHARGING;
		break;
	case MAX77854_CHG_DTLS_TOP_OFF:
	case MAX77854_CHG_DTLS_DONE:
		*val = POWER_SUPPLY_STATUS_FULL;
		break;
	case 0x5 ... 0x7:
		*val = POWER_SUPPLY_STATUS_NOT_CHARGING;
		break;
	case MAX77854_CHG_DTLS_OFF:
	case 0xa ... 0xb:
		*val = POWER_SUPPLY_STATUS_DISCHARGING;
		break;
	default:
		*val = POWER_SUPPLY_STATUS_UNKNOWN;
		break;
	}

	return 0;
}

static int max77854_chg_charge_type(struct max77854_charger *chg, int *val)
{
	unsigned int dtls;
	int ret;

	ret = regmap_read(chg->regmap, MAX77854_CHG_REG_DETAILS_01, &dtls);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77854_CHG_DETAILS_01_CHG_DTLS, dtls)) {
	case MAX77854_CHG_DTLS_PREQUAL:
		*val = POWER_SUPPLY_CHARGE_TYPE_TRICKLE;
		break;
	case MAX77854_CHG_DTLS_FAST_CC:
	case MAX77854_CHG_DTLS_FAST_CV:
		*val = POWER_SUPPLY_CHARGE_TYPE_FAST;
		break;
	default:
		*val = POWER_SUPPLY_CHARGE_TYPE_NONE;
		break;
	}

	return 0;
}

static int max77854_chg_health(struct max77854_charger *chg, int *val)
{
	unsigned int dtls0, dtls1;
	int ret;

	ret = regmap_read(chg->regmap, MAX77854_CHG_REG_DETAILS_00, &dtls0);
	if (ret)
		return ret;

	ret = regmap_read(chg->regmap, MAX77854_CHG_REG_DETAILS_01, &dtls1);
	if (ret)
		return ret;

	switch (FIELD_GET(MAX77854_CHG_DETAILS_01_BAT_DTLS, dtls1)) {
	case MAX77854_BAT_DTLS_NO_BATTERY:
		*val = POWER_SUPPLY_HEALTH_NO_BATTERY;
		return 0;
	case MAX77854_BAT_DTLS_DEAD:
		*val = POWER_SUPPLY_HEALTH_DEAD;
		return 0;
	case MAX77854_BAT_DTLS_OVERVOLTAGE:
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
		return 0;
	case MAX77854_BAT_DTLS_PREQUAL:
	case MAX77854_BAT_DTLS_GOOD:
	case MAX77854_BAT_DTLS_LOW_VOLTAGE:
		break;
	default:
		*val = POWER_SUPPLY_HEALTH_UNKNOWN;
		return 0;
	}

	/* The battery is fine: an input above its limit is the one thing left */
	if (FIELD_GET(MAX77854_CHG_DETAILS_00_CHGIN_DTLS, dtls0) ==
	    MAX77854_CHG_IN_DTLS_OVLO)
		*val = POWER_SUPPLY_HEALTH_OVERVOLTAGE;
	else
		*val = POWER_SUPPLY_HEALTH_GOOD;

	return 0;
}

/* Fast charge current in uA: 50 mA per step, never less than 100 mA */
static int max77854_chg_cc_ua(unsigned int cnfg02)
{
	unsigned int code = FIELD_GET(MAX77854_CHG_CNFG_02_CC, cnfg02);

	return code <= 2 ? 100000 : code * 50000;
}

/* Charge termination voltage in uV: 4.05 V plus 12.5 mV per step */
static int max77854_chg_cv_uv(unsigned int cnfg04)
{
	return 4050000 + FIELD_GET(MAX77854_CHG_CNFG_04_CV_PRM, cnfg04) * 12500;
}

/*
 * CHGIN input current limit in uA: three steps per 100 mA, 100 mA up to
 * code 3 and 4 A from code 0x78 on.
 */
static int max77854_chg_chgin_ilim_ua(unsigned int cnfg09)
{
	static const unsigned int third[] = { 0, 33000, 67000 };
	unsigned int code = FIELD_GET(MAX77854_CHG_CNFG_09_CHGIN_ILIM, cnfg09);

	if (code <= 3)
		return 100000;
	if (code >= 0x78)
		return 4000000;

	return code / 3 * 100000 + third[code % 3];
}

static int max77854_chg_get_property(struct power_supply *psy,
				     enum power_supply_property psp,
				     union power_supply_propval *val)
{
	struct max77854_charger *chg = power_supply_get_drvdata(psy);
	unsigned int reg;
	int ret;

	switch (psp) {
	case POWER_SUPPLY_PROP_ONLINE:
		return max77854_chg_online(chg, &val->intval);
	case POWER_SUPPLY_PROP_PRESENT:
		return max77854_chg_present(chg, &val->intval);
	case POWER_SUPPLY_PROP_STATUS:
		return max77854_chg_status(chg, &val->intval);
	case POWER_SUPPLY_PROP_CHARGE_TYPE:
		return max77854_chg_charge_type(chg, &val->intval);
	case POWER_SUPPLY_PROP_HEALTH:
		return max77854_chg_health(chg, &val->intval);
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT:
		ret = regmap_read(chg->regmap, MAX77854_CHG_REG_CNFG_02, &reg);
		if (ret)
			return ret;
		val->intval = max77854_chg_cc_ua(reg);
		return 0;
	case POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE:
		ret = regmap_read(chg->regmap, MAX77854_CHG_REG_CNFG_04, &reg);
		if (ret)
			return ret;
		val->intval = max77854_chg_cv_uv(reg);
		return 0;
	case POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT:
		ret = regmap_read(chg->regmap, MAX77854_CHG_REG_CNFG_09, &reg);
		if (ret)
			return ret;
		val->intval = max77854_chg_chgin_ilim_ua(reg);
		return 0;
	case POWER_SUPPLY_PROP_MODEL_NAME:
		val->strval = "MAX77854";
		return 0;
	case POWER_SUPPLY_PROP_MANUFACTURER:
		val->strval = "Maxim Integrated";
		return 0;
	default:
		return -EINVAL;
	}
}

static const enum power_supply_property max77854_chg_props[] = {
	POWER_SUPPLY_PROP_ONLINE,
	POWER_SUPPLY_PROP_PRESENT,
	POWER_SUPPLY_PROP_STATUS,
	POWER_SUPPLY_PROP_CHARGE_TYPE,
	POWER_SUPPLY_PROP_HEALTH,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_CURRENT,
	POWER_SUPPLY_PROP_CONSTANT_CHARGE_VOLTAGE,
	POWER_SUPPLY_PROP_INPUT_CURRENT_LIMIT,
	POWER_SUPPLY_PROP_MODEL_NAME,
	POWER_SUPPLY_PROP_MANUFACTURER,
};

static const struct power_supply_desc max77854_chg_desc = {
	.name = "max77854-charger",
	.type = POWER_SUPPLY_TYPE_USB,
	.properties = max77854_chg_props,
	.num_properties = ARRAY_SIZE(max77854_chg_props),
	.get_property = max77854_chg_get_property,
};

/* Without interrupts, changes are found by looking */
static void max77854_chg_poll(struct work_struct *work)
{
	struct max77854_charger *chg =
		container_of(work, struct max77854_charger, poll.work);
	u8 now[ARRAY_SIZE(chg->seen)];
	int ret;

	ret = regmap_bulk_read(chg->regmap, MAX77854_CHG_REG_INT_OK, now,
			       ARRAY_SIZE(now));
	if (!ret && memcmp(now, chg->seen, sizeof(now))) {
		memcpy(chg->seen, now, sizeof(now));
		power_supply_changed(chg->psy);
	}

	schedule_delayed_work(&chg->poll, MAX77854_CHG_POLL_INTERVAL);
}

static int max77854_chg_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct power_supply_config psy_cfg = {};
	struct max77854_charger *chg;
	unsigned int cnfg00;
	int ret;

	chg = devm_kzalloc(dev, sizeof(*chg), GFP_KERNEL);
	if (!chg)
		return -ENOMEM;

	chg->dev = dev;

	chg->regmap = devm_regmap_init_i2c(i2c, &max77854_chg_regmap_config);
	if (IS_ERR(chg->regmap))
		return dev_err_probe(dev, PTR_ERR(chg->regmap),
				     "Failed to set up the register map\n");

	ret = regmap_read(chg->regmap, MAX77854_CHG_REG_CNFG_00, &cnfg00);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read the charger mode\n");

	ret = regmap_bulk_read(chg->regmap, MAX77854_CHG_REG_INT_OK, chg->seen,
			       ARRAY_SIZE(chg->seen));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read the charger state\n");

	dev_info(dev, "mode 0x%lx, watchdog %s\n",
		 FIELD_GET(MAX77854_CHG_CNFG_00_MODE, cnfg00),
		 str_enabled_disabled(cnfg00 & MAX77854_CHG_CNFG_00_WDTEN));
	if (cnfg00 & MAX77854_CHG_CNFG_00_WDTEN)
		dev_warn(dev, "the charger watchdog is running and is not serviced\n");

	psy_cfg.drv_data = chg;
	psy_cfg.fwnode = dev_fwnode(dev);

	chg->psy = devm_power_supply_register(dev, &max77854_chg_desc, &psy_cfg);
	if (IS_ERR(chg->psy))
		return dev_err_probe(dev, PTR_ERR(chg->psy),
				     "Failed to register the power supply\n");

	ret = devm_delayed_work_autocancel(dev, &chg->poll, max77854_chg_poll);
	if (ret)
		return ret;

	schedule_delayed_work(&chg->poll, MAX77854_CHG_POLL_INTERVAL);

	return 0;
}

static const struct of_device_id max77854_chg_of_match[] = {
	{ .compatible = "maxim,max77854-charger" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77854_chg_of_match);

static struct i2c_driver max77854_chg_driver = {
	.driver = {
		.name = "max77854-charger",
		.of_match_table = max77854_chg_of_match,
	},
	.probe = max77854_chg_probe,
};
module_i2c_driver(max77854_chg_driver);

MODULE_DESCRIPTION("Maxim MAX77854 charger status driver");
MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_LICENSE("GPL");
