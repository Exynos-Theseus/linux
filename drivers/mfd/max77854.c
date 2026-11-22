// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77854 companion PMIC core driver
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * The MUIC, the fuel gauge and the charger of this chip answer on I2C addresses
 * of their own and are separate I2C devices. What they share with the top level
 * block is the interrupt line: INTSRC tells which block raised it. This driver
 * owns the top level block and distributes the interrupt.
 *
 * The haptic motor driver and the RGB LED driver have their registers at the
 * address of the top level block and are sub-devices of it.
 */

#include <linux/bitfield.h>
#include <linux/device.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mfd/core.h>
#include <linux/mfd/max77854.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pm.h>
#include <linux/regmap.h>

static const struct regmap_range max77854_readable_ranges[] = {
	regmap_reg_range(MAX77854_PMIC_REG_PMICID1, MAX77854_PMIC_REG_MAINCTRL1),
	regmap_reg_range(MAX77854_PMIC_REG_MCONFIG, MAX77854_PMIC_REG_MCONFIG),
	regmap_reg_range(MAX77854_PMIC_REG_INTSRC, MAX77854_PMIC_REG_SYSTEM_INT),
	regmap_reg_range(MAX77854_PMIC_REG_SYSTEM_INT_MASK,
			 MAX77854_PMIC_REG_SYSTEM_INT_MASK),
	regmap_reg_range(MAX77854_PMIC_REG_TOPSYS_STAT, MAX77854_PMIC_REG_TOPSYS_STAT),
	regmap_reg_range(MAX77854_PMIC_REG_LEDEN, MAX77854_PMIC_REG_LED3BRT),
	regmap_reg_range(MAX77854_PMIC_REG_LEDRMP, MAX77854_PMIC_REG_LEDRMP),
	regmap_reg_range(MAX77854_PMIC_REG_LEDBLNK, MAX77854_PMIC_REG_LEDBLNK),
	regmap_reg_range(MAX77854_PMIC_REG_SAFEOUT_CTRL, MAX77854_PMIC_REG_SAFEOUT_CTRL),
};

/*
 * Only what this driver needs is writable. The haptic and LED drivers have
 * register maps of their own, limited to their registers. Nothing writes the
 * SAFEOUT register.
 */
static const struct regmap_range max77854_writable_ranges[] = {
	regmap_reg_range(MAX77854_PMIC_REG_INTSRC_MASK, MAX77854_PMIC_REG_INTSRC_MASK),
};

/* An interrupt register: not to be read by anything but an interrupt handler. */
static const struct regmap_range max77854_precious_ranges[] = {
	regmap_reg_range(MAX77854_PMIC_REG_SYSTEM_INT, MAX77854_PMIC_REG_SYSTEM_INT),
};

static const struct regmap_access_table max77854_readable_table = {
	.yes_ranges = max77854_readable_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77854_readable_ranges),
};

static const struct regmap_access_table max77854_writable_table = {
	.yes_ranges = max77854_writable_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77854_writable_ranges),
};

static const struct regmap_access_table max77854_precious_table = {
	.yes_ranges = max77854_precious_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77854_precious_ranges),
};

static const struct regmap_config max77854_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77854_PMIC_REG_SAFEOUT_CTRL,
	.rd_table = &max77854_readable_table,
	.wr_table = &max77854_writable_table,
	.precious_table = &max77854_precious_table,
};

/* The index of each entry is the interrupt specifier used in the device tree. */
static const struct regmap_irq max77854_irqs[] = {
	[MAX77854_IRQ_CHG] = { .mask = MAX77854_INTSRC_CHG, },
	[MAX77854_IRQ_TOP] = { .mask = MAX77854_INTSRC_TOP, },
	[MAX77854_IRQ_FG] = { .mask = MAX77854_INTSRC_FG, },
	[MAX77854_IRQ_MUIC] = { .mask = MAX77854_INTSRC_MUIC, },
};

/*
 * INTSRC is a summary: a bit stays set until the block behind it has had its
 * own interrupt registers read, so there is nothing to acknowledge here.
 */
static const struct regmap_irq_chip max77854_irq_chip = {
	.name = "max77854",
	.status_base = MAX77854_PMIC_REG_INTSRC,
	.mask_base = MAX77854_PMIC_REG_INTSRC_MASK,
	.num_regs = 1,
	.irqs = max77854_irqs,
	.num_irqs = ARRAY_SIZE(max77854_irqs),
};

static const struct mfd_cell max77854_cells[] = {
	MFD_CELL_OF("max77854-haptic", NULL, NULL, 0, 0, "maxim,max77854-haptic"),
	MFD_CELL_OF("max77854-rgb", NULL, NULL, 0, 0, "maxim,max77854-rgb"),
};

static int max77854_probe(struct i2c_client *i2c)
{
	struct device *dev = &i2c->dev;
	struct regmap_irq_chip_data *irq_data;
	struct regmap *regmap;
	unsigned int id, rev;
	int ret;

	regmap = devm_regmap_init_i2c(i2c, &max77854_regmap_config);
	if (IS_ERR(regmap))
		return dev_err_probe(dev, PTR_ERR(regmap), "Failed to set up the register map\n");

	ret = regmap_read(regmap, MAX77854_PMIC_REG_PMICID1, &id);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read the chip ID\n");

	ret = regmap_read(regmap, MAX77854_PMIC_REG_PMICREV, &rev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read the chip revision\n");

	dev_info(dev, "ID 0x%02x, version %lu, revision %lu\n", id,
		 FIELD_GET(MAX77854_PMICREV_VERSION, rev),
		 FIELD_GET(MAX77854_PMICREV_REVISION, rev));

	/*
	 * All four sources start out masked. A source is unmasked when the driver
	 * of its block requests the interrupt.
	 */
	ret = devm_regmap_add_irq_chip(dev, regmap, i2c->irq, IRQF_ONESHOT, 0,
				       &max77854_irq_chip, &irq_data);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add the interrupt controller\n");

	ret = devm_mfd_add_devices(dev, PLATFORM_DEVID_NONE, max77854_cells,
				   ARRAY_SIZE(max77854_cells), NULL, 0, NULL);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to add the sub-devices\n");

	return 0;
}

/*
 * The interrupt thread talks to the chip over I2C, which is not available
 * until the bus has resumed. A wakeup interrupt is kept pending by the
 * interrupt core and runs once the interrupt is enabled again.
 */
static int max77854_suspend(struct device *dev)
{
	disable_irq(to_i2c_client(dev)->irq);

	return 0;
}

static int max77854_resume(struct device *dev)
{
	enable_irq(to_i2c_client(dev)->irq);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(max77854_pm_ops, max77854_suspend, max77854_resume);

static const struct of_device_id max77854_of_match[] = {
	{ .compatible = "maxim,max77854" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77854_of_match);

static struct i2c_driver max77854_driver = {
	.driver = {
		.name = "max77854",
		.of_match_table = max77854_of_match,
		.pm = pm_sleep_ptr(&max77854_pm_ops),
	},
	.probe = max77854_probe,
};
module_i2c_driver(max77854_driver);

MODULE_DESCRIPTION("Maxim MAX77854 companion PMIC core driver");
MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_LICENSE("GPL");
