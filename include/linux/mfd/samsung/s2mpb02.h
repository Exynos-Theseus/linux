/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Samsung S2MPB02 sub-PMIC: register map and regulator numbering
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#ifndef __LINUX_MFD_S2MPB02_H
#define __LINUX_MFD_S2MPB02_H

#include <linux/bits.h>

#define S2MPB02_REG_ID			0x00
#define S2MPB02_REG_INT1		0x01
#define S2MPB02_REG_INT1M		0x02
#define S2MPB02_REG_ST1			0x03
#define S2MPB02_REG_CTRL		0x04
/* 0x05 to 0x0a: not used by any known driver */
#define S2MPB02_REG_B1CTRL1		0x0b
#define S2MPB02_REG_B1CTRL2		0x0c
#define S2MPB02_REG_B2CTRL1		0x0d
#define S2MPB02_REG_B2CTRL2		0x0e
#define S2MPB02_REG_BBCTRL1		0x0f
#define S2MPB02_REG_BBCTRL2		0x10
#define S2MPB02_REG_BUCK_RAMP		0x11
/* 0x12 to 0x1d: flash, torch and infrared LED drivers and their boost */
#define S2MPB02_REG_L1CTRL		0x1e
/* one control register for each of LDO1 to LDO18, in order */
#define S2MPB02_REG_LCTRL(num)		(S2MPB02_REG_L1CTRL + (num) - 1)
#define S2MPB02_REG_L18CTRL		0x2f
#define S2MPB02_REG_LDODSCH1		0x30
#define S2MPB02_REG_LDODSCH2		0x31
#define S2MPB02_REG_LDODSCH3		0x32

/* BxCTRL1, BBCTRL1: any of the two bits set means that the output is on */
#define S2MPB02_BUCK_ENABLE_MASK	GENMASK(7, 6)
/* BxCTRL2, BBCTRL2: the whole register is the voltage selector */
#define S2MPB02_BUCK_VSEL_MASK		GENMASK(7, 0)
#define S2MPB02_BUCK_N_VOLTAGES		(S2MPB02_BUCK_VSEL_MASK + 1)

/* LxCTRL */
#define S2MPB02_LDO_ENABLE_MASK		BIT(7)
#define S2MPB02_LDO_VSEL_MASK		GENMASK(6, 0)
#define S2MPB02_LDO_N_VOLTAGES		(S2MPB02_LDO_VSEL_MASK + 1)

enum s2mpb02_regulators {
	S2MPB02_LDO1,
	S2MPB02_LDO2,
	S2MPB02_LDO3,
	S2MPB02_LDO4,
	S2MPB02_LDO5,
	S2MPB02_LDO6,
	S2MPB02_LDO7,
	S2MPB02_LDO8,
	S2MPB02_LDO9,
	S2MPB02_LDO10,
	S2MPB02_LDO11,
	S2MPB02_LDO12,
	S2MPB02_LDO13,
	S2MPB02_LDO14,
	S2MPB02_LDO15,
	S2MPB02_LDO16,
	S2MPB02_LDO17,
	S2MPB02_LDO18,
	S2MPB02_BUCK1,
	S2MPB02_BUCK2,
	S2MPB02_BUCKBOOST,
	S2MPB02_REGULATOR_MAX,
};

#endif /* __LINUX_MFD_S2MPB02_H */
