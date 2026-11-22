// SPDX-License-Identifier: GPL-2.0-only
/*
 * Maxim MAX77854 MUIC (micro-USB interface controller) extcon driver
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * The MUIC measures the resistor on the ID pin, detects the charger type on
 * the data lines and switches the data lines of the connector to the USB
 * controller or to a UART of the application processor.
 *
 * Not handled: MHL, docks, USB host accessories identified by an ID resistor,
 * the modem paths and high voltage charging. The charger is not touched, so
 * nothing supplies VBUS to an attached USB device.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/extcon-provider.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mfd/max77854.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/regmap.h>

/* Resistor codes reported in STATUS1.ADC */
#define MAX77854_MUIC_ADC_GND			0x00
#define MAX77854_MUIC_ADC_40K2			0x10
#define MAX77854_MUIC_ADC_200K			0x17
#define MAX77854_MUIC_ADC_JIG_USB_OFF		0x18	/* 255 kOhm */
#define MAX77854_MUIC_ADC_JIG_USB_ON		0x19	/* 301 kOhm */
#define MAX77854_MUIC_ADC_DESKDOCK		0x1a	/* 365 kOhm */
#define MAX77854_MUIC_ADC_JIG_UART_OFF		0x1c	/* 523 kOhm */
#define MAX77854_MUIC_ADC_JIG_UART_ON		0x1d	/* 619 kOhm */
#define MAX77854_MUIC_ADC_OPEN			0x1f

/* Charger types reported in STATUS2.CHGTYP */
#define MAX77854_MUIC_CHGTYP_NONE		0
#define MAX77854_MUIC_CHGTYP_SDP		1
#define MAX77854_MUIC_CHGTYP_CDP		2
#define MAX77854_MUIC_CHGTYP_DCP		3
#define MAX77854_MUIC_CHGTYP_500MA		4
#define MAX77854_MUIC_CHGTYP_1A			5
#define MAX77854_MUIC_CHGTYP_SPECIAL		6

/* CONTROL1 is always written as a whole, with NOBCCOMP set */
#define MAX77854_MUIC_PATH_OPEN						\
	(FIELD_PREP_CONST(MAX77854_MUIC_CONTROL1_COMN1SW, MAX77854_MUIC_SW_OPEN) | \
	 FIELD_PREP_CONST(MAX77854_MUIC_CONTROL1_COMP2SW, MAX77854_MUIC_SW_OPEN) | \
	 MAX77854_MUIC_CONTROL1_NOBCCOMP)
#define MAX77854_MUIC_PATH_USB						\
	(FIELD_PREP_CONST(MAX77854_MUIC_CONTROL1_COMN1SW, MAX77854_MUIC_SW_USB) | \
	 FIELD_PREP_CONST(MAX77854_MUIC_CONTROL1_COMP2SW, MAX77854_MUIC_SW_USB) | \
	 MAX77854_MUIC_CONTROL1_NOBCCOMP)
#define MAX77854_MUIC_PATH_UART						\
	(FIELD_PREP_CONST(MAX77854_MUIC_CONTROL1_COMN1SW, MAX77854_MUIC_SW_UART) | \
	 FIELD_PREP_CONST(MAX77854_MUIC_CONTROL1_COMP2SW, MAX77854_MUIC_SW_UART) | \
	 MAX77854_MUIC_CONTROL1_NOBCCOMP)
/* Switches open and under control of the chip, for the time the system is off */
#define MAX77854_MUIC_PATH_POWER_OFF	0x00

/* One-shot ADC, automatic factory and USB detection, 25 ms ADC debounce */
#define MAX77854_MUIC_CONTROL4_INIT					\
	(FIELD_PREP_CONST(MAX77854_MUIC_CONTROL4_ADCMODE,		\
			  MAX77854_MUIC_ADCMODE_ONE_SHOT) |		\
	 MAX77854_MUIC_CONTROL4_FCTAUTO |				\
	 MAX77854_MUIC_CONTROL4_USBAUTO |				\
	 FIELD_PREP_CONST(MAX77854_MUIC_CONTROL4_ADCDBSET,		\
			  MAX77854_MUIC_ADCDBSET_25MS))

#define MAX77854_MUIC_INTMASK1_USED					\
	(MAX77854_MUIC_INT1_ADC | MAX77854_MUIC_INT1_ADCERR |		\
	 MAX77854_MUIC_INT1_ADC1K)
#define MAX77854_MUIC_INTMASK2_USED					\
	(MAX77854_MUIC_INT2_CHGTYP | MAX77854_MUIC_INT2_VBVOLT)

enum max77854_muic_cable {
	MAX77854_MUIC_CABLE_NONE,
	MAX77854_MUIC_CABLE_SDP,
	MAX77854_MUIC_CABLE_CDP,
	MAX77854_MUIC_CABLE_DCP,
	MAX77854_MUIC_CABLE_HOST,
	MAX77854_MUIC_CABLE_JIG_USB,
	MAX77854_MUIC_CABLE_JIG_UART,
	/* VBUS is present but what supplies it is not recognised or not supported */
	MAX77854_MUIC_CABLE_VBUS_ONLY,
	MAX77854_MUIC_CABLE_NUM,

	/* Charger detection is running: no decision yet */
	MAX77854_MUIC_CABLE_PENDING = MAX77854_MUIC_CABLE_NUM,
	/* Nothing has been applied to the chip yet */
	MAX77854_MUIC_CABLE_UNSET,
};

static const unsigned int max77854_muic_extcon_cables[] = {
	EXTCON_USB,
	EXTCON_USB_HOST,
	EXTCON_CHG_USB_SDP,
	EXTCON_CHG_USB_DCP,
	EXTCON_CHG_USB_CDP,
	EXTCON_JIG,
	EXTCON_NONE,
};

struct max77854_muic_state {
	const char *name;
	u8 path;
	bool chgdet;
	/* Zero terminated, at most two connectors per cable */
	unsigned int extcon[3];
};

static const struct max77854_muic_state max77854_muic_states[MAX77854_MUIC_CABLE_NUM] = {
	[MAX77854_MUIC_CABLE_NONE] = {
		.name = "none",
		.path = MAX77854_MUIC_PATH_OPEN,
		.chgdet = true,
	},
	[MAX77854_MUIC_CABLE_SDP] = {
		.name = "USB",
		.path = MAX77854_MUIC_PATH_USB,
		.chgdet = true,
		.extcon = { EXTCON_USB, EXTCON_CHG_USB_SDP },
	},
	[MAX77854_MUIC_CABLE_CDP] = {
		.name = "USB charging downstream port",
		.path = MAX77854_MUIC_PATH_USB,
		.chgdet = true,
		.extcon = { EXTCON_USB, EXTCON_CHG_USB_CDP },
	},
	[MAX77854_MUIC_CABLE_DCP] = {
		.name = "charger",
		.path = MAX77854_MUIC_PATH_OPEN,
		.chgdet = true,
		.extcon = { EXTCON_CHG_USB_DCP },
	},
	[MAX77854_MUIC_CABLE_HOST] = {
		.name = "USB host adapter",
		.path = MAX77854_MUIC_PATH_USB,
		/* A device on the data lines must not be probed as a charger */
		.chgdet = false,
		.extcon = { EXTCON_USB_HOST },
	},
	[MAX77854_MUIC_CABLE_JIG_USB] = {
		.name = "USB jig",
		.path = MAX77854_MUIC_PATH_USB,
		.chgdet = true,
		.extcon = { EXTCON_JIG, EXTCON_USB },
	},
	[MAX77854_MUIC_CABLE_JIG_UART] = {
		.name = "UART jig",
		.path = MAX77854_MUIC_PATH_UART,
		.chgdet = true,
		.extcon = { EXTCON_JIG },
	},
	[MAX77854_MUIC_CABLE_VBUS_ONLY] = {
		.name = "unknown with VBUS",
		.path = MAX77854_MUIC_PATH_OPEN,
		.chgdet = true,
	},
};

struct max77854_muic {
	struct device *dev;
	struct regmap *regmap;
	struct extcon_dev *edev;
	/* Serialises detection and the register writes that follow from it */
	struct mutex lock;
	enum max77854_muic_cable cable;
};

static enum max77854_muic_cable
max77854_muic_charger_cable(unsigned int adc, unsigned int chgtyp)
{
	switch (chgtyp) {
	case MAX77854_MUIC_CHGTYP_SDP:
		if (adc == MAX77854_MUIC_ADC_40K2)
			break;
		return MAX77854_MUIC_CABLE_SDP;
	case MAX77854_MUIC_CHGTYP_CDP:
		if (adc == MAX77854_MUIC_ADC_40K2)
			break;
		return MAX77854_MUIC_CABLE_CDP;
	case MAX77854_MUIC_CHGTYP_DCP:
		return MAX77854_MUIC_CABLE_DCP;
	case MAX77854_MUIC_CHGTYP_500MA:
	case MAX77854_MUIC_CHGTYP_1A:
	case MAX77854_MUIC_CHGTYP_SPECIAL:
		/* Only accepted with nothing on the ID pin */
		if (adc != MAX77854_MUIC_ADC_OPEN)
			break;
		return MAX77854_MUIC_CABLE_DCP;
	default:
		break;
	}

	return MAX77854_MUIC_CABLE_VBUS_ONLY;
}

/* What is attached, from the STATUS1 and STATUS2 registers alone */
static enum max77854_muic_cable
max77854_muic_decode(unsigned int status1, unsigned int status2)
{
	unsigned int adc = FIELD_GET(MAX77854_MUIC_STATUS1_ADC, status1);
	unsigned int chgtyp = FIELD_GET(MAX77854_MUIC_STATUS2_CHGTYP, status2);
	bool vbus = status2 & MAX77854_MUIC_STATUS2_VBVOLT;

	if (vbus && (status2 & MAX77854_MUIC_STATUS2_CHGDETRUN) &&
	    adc != MAX77854_MUIC_ADC_DESKDOCK)
		return MAX77854_MUIC_CABLE_PENDING;

	/* A 1 kOhm resistor announces MHL, which is not supported */
	if (status1 & MAX77854_MUIC_STATUS1_ADC1K)
		goto unsupported;

	switch (adc) {
	case MAX77854_MUIC_ADC_GND:
		return MAX77854_MUIC_CABLE_HOST;
	case MAX77854_MUIC_ADC_JIG_UART_OFF:
	case MAX77854_MUIC_ADC_JIG_UART_ON:
		return MAX77854_MUIC_CABLE_JIG_UART;
	case MAX77854_MUIC_ADC_JIG_USB_OFF:
	case MAX77854_MUIC_ADC_JIG_USB_ON:
		return vbus ? MAX77854_MUIC_CABLE_JIG_USB : MAX77854_MUIC_CABLE_NONE;
	case MAX77854_MUIC_ADC_OPEN:
	case MAX77854_MUIC_ADC_200K:
	case MAX77854_MUIC_ADC_40K2:
		if (!vbus || chgtyp == MAX77854_MUIC_CHGTYP_NONE)
			return MAX77854_MUIC_CABLE_NONE;
		/* No data contact within the detection time: taken as a USB port */
		if (status2 & MAX77854_MUIC_STATUS2_DCDTMR)
			return MAX77854_MUIC_CABLE_SDP;
		return max77854_muic_charger_cable(adc, chgtyp);
	default:
		break;
	}

unsupported:
	return vbus ? MAX77854_MUIC_CABLE_VBUS_ONLY : MAX77854_MUIC_CABLE_NONE;
}

static bool max77854_muic_state_has(const struct max77854_muic_state *state,
				    unsigned int id)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(state->extcon) && state->extcon[i]; i++)
		if (state->extcon[i] == id)
			return true;

	return false;
}

static int max77854_muic_apply(struct max77854_muic *muic,
			       enum max77854_muic_cable cable)
{
	const struct max77854_muic_state *state = &max77854_muic_states[cable];
	unsigned int i;
	int ret;

	/* Charger detection is switched off before the data lines are connected */
	if (!state->chgdet) {
		ret = regmap_clear_bits(muic->regmap, MAX77854_MUIC_REG_CDETCTRL1,
					MAX77854_MUIC_CDETCTRL1_CHGDETEN);
		if (ret)
			return ret;
	}

	ret = regmap_write(muic->regmap, MAX77854_MUIC_REG_CONTROL1, state->path);
	if (ret)
		return ret;

	if (state->chgdet) {
		ret = regmap_set_bits(muic->regmap, MAX77854_MUIC_REG_CDETCTRL1,
				      MAX77854_MUIC_CDETCTRL1_CHGDETEN);
		if (ret)
			return ret;
	}

	muic->cable = cable;

	for (i = 0; max77854_muic_extcon_cables[i] != EXTCON_NONE; i++) {
		unsigned int id = max77854_muic_extcon_cables[i];

		extcon_set_state_sync(muic->edev, id,
				      max77854_muic_state_has(state, id));
	}

	dev_dbg(muic->dev, "attached: %s\n", state->name);

	return 0;
}

static int max77854_muic_detect(struct max77854_muic *muic)
{
	enum max77854_muic_cable cable;
	u8 status[2];
	int ret;

	ret = regmap_bulk_read(muic->regmap, MAX77854_MUIC_REG_STATUS1, status,
			       ARRAY_SIZE(status));
	if (ret)
		return ret;

	cable = max77854_muic_decode(status[0], status[1]);

	dev_dbg(muic->dev, "STATUS1 0x%02x STATUS2 0x%02x\n", status[0], status[1]);

	if (cable == MAX77854_MUIC_CABLE_PENDING || cable == muic->cable)
		return 0;

	return max77854_muic_apply(muic, cable);
}

static irqreturn_t max77854_muic_irq(int irq, void *data)
{
	struct max77854_muic *muic = data;
	u8 pending[3];
	int ret;

	guard(mutex)(&muic->lock);

	/* Reading the three interrupt registers releases the interrupt */
	ret = regmap_bulk_read(muic->regmap, MAX77854_MUIC_REG_INT1, pending,
			       ARRAY_SIZE(pending));
	if (ret) {
		dev_err_ratelimited(muic->dev, "Failed to read the interrupts: %d\n", ret);
		return IRQ_NONE;
	}

	ret = max77854_muic_detect(muic);
	if (ret)
		dev_err_ratelimited(muic->dev, "Cable detection failed: %d\n", ret);

	return IRQ_HANDLED;
}

static int max77854_muic_mask_all(struct max77854_muic *muic)
{
	static const u8 none[3];

	return regmap_bulk_write(muic->regmap, MAX77854_MUIC_REG_INTMASK1, none,
				 ARRAY_SIZE(none));
}

static void max77854_muic_quiesce(void *data)
{
	max77854_muic_mask_all(data);
}

static const struct regmap_range max77854_muic_readable_ranges[] = {
	regmap_reg_range(MAX77854_MUIC_REG_ID, MAX77854_MUIC_REG_CONTROL3),
	regmap_reg_range(MAX77854_MUIC_REG_CONTROL4, MAX77854_MUIC_REG_HVRXBYTE1),
};

/* Everything this driver writes, and nothing else */
static const struct regmap_range max77854_muic_writable_ranges[] = {
	regmap_reg_range(MAX77854_MUIC_REG_INTMASK1, MAX77854_MUIC_REG_CDETCTRL1),
	regmap_reg_range(MAX77854_MUIC_REG_CONTROL1, MAX77854_MUIC_REG_CONTROL1),
	regmap_reg_range(MAX77854_MUIC_REG_CONTROL4, MAX77854_MUIC_REG_CONTROL4),
};

/* Reading an interrupt register clears it */
static const struct regmap_range max77854_muic_precious_ranges[] = {
	regmap_reg_range(MAX77854_MUIC_REG_INT1, MAX77854_MUIC_REG_INT3),
};

static const struct regmap_access_table max77854_muic_readable_table = {
	.yes_ranges = max77854_muic_readable_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77854_muic_readable_ranges),
};

static const struct regmap_access_table max77854_muic_writable_table = {
	.yes_ranges = max77854_muic_writable_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77854_muic_writable_ranges),
};

static const struct regmap_access_table max77854_muic_precious_table = {
	.yes_ranges = max77854_muic_precious_ranges,
	.n_yes_ranges = ARRAY_SIZE(max77854_muic_precious_ranges),
};

static const struct regmap_config max77854_muic_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = MAX77854_MUIC_REG_HVRXBYTE1,
	.rd_table = &max77854_muic_readable_table,
	.wr_table = &max77854_muic_writable_table,
	.precious_table = &max77854_muic_precious_table,
};

static int max77854_muic_probe(struct i2c_client *i2c)
{
	static const u8 used[3] = {
		MAX77854_MUIC_INTMASK1_USED,
		MAX77854_MUIC_INTMASK2_USED,
	};
	struct device *dev = &i2c->dev;
	struct max77854_muic *muic;
	unsigned int id;
	u8 pending[3];
	int ret;

	muic = devm_kzalloc(dev, sizeof(*muic), GFP_KERNEL);
	if (!muic)
		return -ENOMEM;

	muic->dev = dev;
	muic->cable = MAX77854_MUIC_CABLE_UNSET;
	i2c_set_clientdata(i2c, muic);

	ret = devm_mutex_init(dev, &muic->lock);
	if (ret)
		return ret;

	muic->regmap = devm_regmap_init_i2c(i2c, &max77854_muic_regmap_config);
	if (IS_ERR(muic->regmap))
		return dev_err_probe(dev, PTR_ERR(muic->regmap),
				     "Failed to set up the register map\n");

	ret = regmap_read(muic->regmap, MAX77854_MUIC_REG_ID, &id);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read the ID\n");

	dev_info(dev, "vendor %lu, revision %lu\n",
		 FIELD_GET(MAX77854_MUIC_ID_VENDOR, id),
		 FIELD_GET(MAX77854_MUIC_ID_CHIP_REV, id));

	/* Start from a quiet chip: nothing enabled, nothing left pending */
	ret = max77854_muic_mask_all(muic);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to mask the interrupts\n");

	ret = regmap_bulk_read(muic->regmap, MAX77854_MUIC_REG_INT1, pending,
			       ARRAY_SIZE(pending));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to clear the interrupts\n");

	ret = regmap_write(muic->regmap, MAX77854_MUIC_REG_CONTROL4,
			   MAX77854_MUIC_CONTROL4_INIT);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to configure the ADC\n");

	muic->edev = devm_extcon_dev_allocate(dev, max77854_muic_extcon_cables);
	if (IS_ERR(muic->edev))
		return PTR_ERR(muic->edev);

	ret = devm_extcon_dev_register(dev, muic->edev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register the extcon device\n");

	ret = devm_request_threaded_irq(dev, i2c->irq, NULL, max77854_muic_irq,
					IRQF_ONESHOT, dev_name(dev), muic);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to request the interrupt\n");

	ret = devm_add_action_or_reset(dev, max77854_muic_quiesce, muic);
	if (ret)
		return ret;

	guard(mutex)(&muic->lock);

	ret = regmap_bulk_write(muic->regmap, MAX77854_MUIC_REG_INTMASK1, used,
				ARRAY_SIZE(used));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to enable the interrupts\n");

	/* Whatever is attached now does not raise an interrupt any more */
	ret = max77854_muic_detect(muic);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to detect the cable\n");

	return 0;
}

static void max77854_muic_shutdown(struct i2c_client *i2c)
{
	struct max77854_muic *muic = i2c_get_clientdata(i2c);

	disable_irq(i2c->irq);

	guard(mutex)(&muic->lock);

	/*
	 * Hand the switches back to the chip so that a charger plugged in while
	 * the system is off is detected without software.
	 */
	regmap_write(muic->regmap, MAX77854_MUIC_REG_CONTROL1,
		     MAX77854_MUIC_PATH_POWER_OFF);
}

static const struct of_device_id max77854_muic_of_match[] = {
	{ .compatible = "maxim,max77854-muic" },
	{ }
};
MODULE_DEVICE_TABLE(of, max77854_muic_of_match);

static struct i2c_driver max77854_muic_driver = {
	.driver = {
		.name = "max77854-muic",
		.of_match_table = max77854_muic_of_match,
	},
	.probe = max77854_muic_probe,
	.shutdown = max77854_muic_shutdown,
};
module_i2c_driver(max77854_muic_driver);

MODULE_DESCRIPTION("Maxim MAX77854 MUIC extcon driver");
MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_LICENSE("GPL");
