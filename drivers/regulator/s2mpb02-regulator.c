// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung S2MPB02 regulator driver
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * The S2MPB02 is a sub-PMIC found next to the camera of Samsung phones. It has
 * 18 LDOs, two buck converters and one buck-boost converter, as well as LED
 * drivers that this driver does not touch.
 *
 * Every output has an on/off control and a linear voltage selector, nothing
 * else is used. The selector ranges below are the full register fields; no
 * datasheet is public, so how much of the upper end a given output can really
 * deliver is not known. Boards are expected to give constraints.
 */

#include <linux/array_size.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/mfd/samsung/core.h>
#include <linux/mfd/samsung/s2mpb02.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/regulator/driver.h>

/* LDO1 to LDO5 count in 12.5 mV steps, LDO6 to LDO18 in 25 mV steps */
#define S2MPB02_LDO_MIN_UV		600000
#define S2MPB02_LDO_STEP1_UV		12500
#define S2MPB02_LDO_STEP2_UV		25000

#define S2MPB02_BUCK_MIN_UV		400000
#define S2MPB02_BUCK_STEP_UV		6250

#define S2MPB02_BUCKBOOST_MIN_UV	2600000
#define S2MPB02_BUCKBOOST_STEP_UV	12500

/* in uV/us, for every output */
#define S2MPB02_RAMP_DELAY		12000

/* in us */
#define S2MPB02_LDO_ENABLE_TIME		180
#define S2MPB02_BUCK_ENABLE_TIME	100
#define S2MPB02_BUCKBOOST_ENABLE_TIME	210

/*
 * The enable field of the converters is two bits wide. The generic helpers
 * set and clear both, and report the output as enabled when either is set.
 */
static const struct regulator_ops s2mpb02_regulator_ops = {
	.list_voltage		= regulator_list_voltage_linear,
	.map_voltage		= regulator_map_voltage_linear,
	.is_enabled		= regulator_is_enabled_regmap,
	.enable			= regulator_enable_regmap,
	.disable		= regulator_disable_regmap,
	.get_voltage_sel	= regulator_get_voltage_sel_regmap,
	.set_voltage_sel	= regulator_set_voltage_sel_regmap,
	.set_voltage_time_sel	= regulator_set_voltage_time_sel,
};

#define S2MPB02_LDO(num, step) {					\
	.name		= "ldo" #num,					\
	.of_match	= "ldo" #num,					\
	.regulators_node = "regulators",				\
	.id		= S2MPB02_LDO##num,				\
	.ops		= &s2mpb02_regulator_ops,			\
	.type		= REGULATOR_VOLTAGE,				\
	.owner		= THIS_MODULE,					\
	.min_uV		= S2MPB02_LDO_MIN_UV,				\
	.uV_step	= step,						\
	.n_voltages	= S2MPB02_LDO_N_VOLTAGES,			\
	.vsel_reg	= S2MPB02_REG_LCTRL(num),			\
	.vsel_mask	= S2MPB02_LDO_VSEL_MASK,			\
	.enable_reg	= S2MPB02_REG_LCTRL(num),			\
	.enable_mask	= S2MPB02_LDO_ENABLE_MASK,			\
	.enable_time	= S2MPB02_LDO_ENABLE_TIME,			\
	.ramp_delay	= S2MPB02_RAMP_DELAY,				\
}

#define S2MPB02_CONVERTER(_name, _id, min, step, ctrl, time) {		\
	.name		= _name,					\
	.of_match	= _name,					\
	.regulators_node = "regulators",				\
	.id		= _id,						\
	.ops		= &s2mpb02_regulator_ops,			\
	.type		= REGULATOR_VOLTAGE,				\
	.owner		= THIS_MODULE,					\
	.min_uV		= min,						\
	.uV_step	= step,						\
	.n_voltages	= S2MPB02_BUCK_N_VOLTAGES,			\
	.vsel_reg	= S2MPB02_REG_##ctrl##CTRL2,			\
	.vsel_mask	= S2MPB02_BUCK_VSEL_MASK,			\
	.enable_reg	= S2MPB02_REG_##ctrl##CTRL1,			\
	.enable_mask	= S2MPB02_BUCK_ENABLE_MASK,			\
	.enable_time	= time,						\
	.ramp_delay	= S2MPB02_RAMP_DELAY,				\
}

static const struct regulator_desc s2mpb02_regulators[] = {
	S2MPB02_LDO(1, S2MPB02_LDO_STEP1_UV),
	S2MPB02_LDO(2, S2MPB02_LDO_STEP1_UV),
	S2MPB02_LDO(3, S2MPB02_LDO_STEP1_UV),
	S2MPB02_LDO(4, S2MPB02_LDO_STEP1_UV),
	S2MPB02_LDO(5, S2MPB02_LDO_STEP1_UV),
	S2MPB02_LDO(6, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(7, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(8, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(9, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(10, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(11, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(12, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(13, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(14, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(15, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(16, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(17, S2MPB02_LDO_STEP2_UV),
	S2MPB02_LDO(18, S2MPB02_LDO_STEP2_UV),
	S2MPB02_CONVERTER("buck1", S2MPB02_BUCK1, S2MPB02_BUCK_MIN_UV,
			  S2MPB02_BUCK_STEP_UV, B1, S2MPB02_BUCK_ENABLE_TIME),
	S2MPB02_CONVERTER("buck2", S2MPB02_BUCK2, S2MPB02_BUCK_MIN_UV,
			  S2MPB02_BUCK_STEP_UV, B2, S2MPB02_BUCK_ENABLE_TIME),
	S2MPB02_CONVERTER("buckboost", S2MPB02_BUCKBOOST,
			  S2MPB02_BUCKBOOST_MIN_UV, S2MPB02_BUCKBOOST_STEP_UV,
			  BB, S2MPB02_BUCKBOOST_ENABLE_TIME),
};

static int s2mpb02_regulator_probe(struct platform_device *pdev)
{
	struct sec_pmic_dev *iodev = dev_get_drvdata(pdev->dev.parent);
	struct regulator_config config = { };
	struct regulator_dev *rdev;
	unsigned int i;

	BUILD_BUG_ON(ARRAY_SIZE(s2mpb02_regulators) != S2MPB02_REGULATOR_MAX);

	/* the regulators are described in the node of the PMIC itself */
	device_set_of_node_from_dev(&pdev->dev, pdev->dev.parent);

	config.dev = &pdev->dev;
	config.regmap = iodev->regmap_pmic;

	for (i = 0; i < ARRAY_SIZE(s2mpb02_regulators); i++) {
		rdev = devm_regulator_register(&pdev->dev,
					       &s2mpb02_regulators[i], &config);
		if (IS_ERR(rdev))
			return dev_err_probe(&pdev->dev, PTR_ERR(rdev),
					     "failed to register %s\n",
					     s2mpb02_regulators[i].name);
	}

	return 0;
}

static const struct platform_device_id s2mpb02_regulator_id[] = {
	{ .name = "s2mpb02-regulator" },
	{ }
};
MODULE_DEVICE_TABLE(platform, s2mpb02_regulator_id);

static struct platform_driver s2mpb02_regulator_driver = {
	.driver = {
		.name = "s2mpb02-regulator",
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = s2mpb02_regulator_probe,
	.id_table = s2mpb02_regulator_id,
};
module_platform_driver(s2mpb02_regulator_driver);

MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_DESCRIPTION("Samsung S2MPB02 regulator driver");
MODULE_LICENSE("GPL");
