// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 8890 GPU operating point voltages
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * The voltage the Mali-T880 of the Exynos 8890 needs at a clock rate is set
 * per chip. The secure firmware gives access to fuses that hold the table
 * version and, for the G3D block, a voltage group, a correction of the group
 * and two small offsets (SSA). The vendor kernel computes the voltage of
 * vdd_g3d from the tables of the boot loader (ECT) as
 *
 *	V = table[version][rate][group + correction] + SSA1,
 *	at least 575 mV + 25 mV * SSA0
 *
 * where SSA1 is 0, 25, 37.5 or 62.5 mV, and adds 25 mV while the GPU is below
 * 15 C. It also sets a second supply, vdd_extra, to the voltage of the GPU
 * SRAM (G3DM) of the rate; this driver does not change that supply, and
 * refuses rates whose G3DM voltage is above the one the supply has.
 *
 * The operating points of the GPU are in a table of the device tree that has
 * no voltages and that the GPU node does not reference. Before the GPU driver
 * binds, this driver adds the voltages of this chip to the operating points
 * (target, and the cold voltage as the upper limit) and makes the table the
 * one of the GPU. Without this driver, or when the fuses, the supplies, the
 * temperature or a rate are not as expected, the GPU keeps no operating
 * points and the rate and voltage the boot loader left.
 *
 * While the temperature of the GPU cannot be read or is below 15 C, the GPU is
 * limited to its lowest rate; below 15 C its voltage is also kept at least at
 * the cold voltage of that rate.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_qos.h>
#include <linux/regulator/consumer.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

/* Read a secure SFR through the Samsung secure monitor (SMC_CMD_REG, -101) */
#define EXYNOS_SMC_CMD_REG		0xffffff9b
#define EXYNOS_SMC_REG_SFR_R(addr)	(0xc0000000 | ((addr) >> 2))

/* Fused ASV information */
#define EXYNOS8890_ASV_INFO		0x101e9000
#define EXYNOS8890_ASV_WORDS		5
#define EXYNOS8890_ASV_G3D_GROUP	GENMASK(3, 0)	/* word 1 */
#define EXYNOS8890_ASV_G3D_MOD		GENMASK(7, 4)
#define EXYNOS8890_ASV_G3D_SSA10	GENMASK(9, 8)
#define EXYNOS8890_ASV_G3D_SSA11	GENMASK(11, 10)
#define EXYNOS8890_ASV_G3D_SSA0		GENMASK(15, 12)
#define EXYNOS8890_ASV_TABLE_VER	GENMASK(6, 0)	/* word 3 */
#define EXYNOS8890_ASV_FUSED		BIT(7)
#define EXYNOS8890_ASV_G3DM_VTHR1	GENMASK(9, 8)	/* word 4 */
#define EXYNOS8890_ASV_G3DM_VTHR2	GENMASK(11, 10)

#define EXYNOS8890_NR_GROUPS		16
#define EXYNOS8890_MIN_TABLE_VER	3
#define EXYNOS8890_MAX_TABLE_VER	10
#define EXYNOS8890_VOLT_STEP		6250
#define EXYNOS8890_SSA0_BASE		575000
#define EXYNOS8890_SSA0_STEP		25000
#define EXYNOS8890_G3D_SUBGRP		7	/* ECT level index */
#define EXYNOS8890_G3DM_VTHR_BASE	750000
#define EXYNOS8890_G3DM_VTHR_STEP	50000
#define EXYNOS8890_G3D_COLD_OFFSET	25000
#define EXYNOS8890_G3D_COLD_TEMP	15000	/* mC */
#define EXYNOS8890_G3D_MONITOR_MS	1000

#define G3D_NR_LEVELS			5

/* The G3D voltage tables: version 3, 4 and 5, 6, 7, and 8 to 10 */
enum {
	G3D_TABLE_V3,
	G3D_TABLE_V4,
	G3D_TABLE_V6,
	G3D_TABLE_V7,
	G3D_TABLE_V8,
	G3D_NR_TABLES,
};

static const u8 g3d_table_of_ver[EXYNOS8890_MAX_TABLE_VER + 1] = {
	[3] = G3D_TABLE_V3,
	[4] = G3D_TABLE_V4,
	[5] = G3D_TABLE_V4,
	[6] = G3D_TABLE_V6,
	[7] = G3D_TABLE_V7,
	[8] = G3D_TABLE_V8,
	[9] = G3D_TABLE_V8,
	[10] = G3D_TABLE_V8,
};

/* The G3DM (GPU SRAM) voltage tables: versions 3 to 5, 6, 7, and 8 to 10 */
enum {
	G3DM_TABLE_V3,
	G3DM_TABLE_V6,
	G3DM_TABLE_V7,
	G3DM_TABLE_V8,
	G3DM_NR_TABLES,
};

static const u8 g3dm_table_of_ver[EXYNOS8890_MAX_TABLE_VER + 1] = {
	[3] = G3DM_TABLE_V3,
	[4] = G3DM_TABLE_V3,
	[5] = G3DM_TABLE_V3,
	[6] = G3DM_TABLE_V6,
	[7] = G3DM_TABLE_V7,
	[8] = G3DM_TABLE_V8,
	[9] = G3DM_TABLE_V8,
	[10] = G3DM_TABLE_V8,
};

/* SSA1 offsets: SSA10 for the levels below the subgroup index, SSA11 + 4 above */
static const u32 g3d_ssa1_uv[8] = {
	0, 25000, 37500, 62500, 0, 25000, 37500, 62500,
};

/**
 * struct g3d_level - an operating point of the vendor GPU driver
 * @khz: GPU clock rate
 * @ect: index of the level in the tables of the boot loader
 */
struct g3d_level {
	u32 khz;
	u8 ect;
};

/*
 * The rates of the vendor GPU driver from 260 to 650 MHz that the ECT lists
 * and whose rate is a whole kHz (419 MHz is 419.25 MHz), and their voltages
 * per table, rate and group in 6.25 mV steps. The vendor kernel does not set
 * the G3DM voltage at 260 MHz (0: the level is not enabled).
 */
static const struct g3d_level g3d_levels[G3D_NR_LEVELS] = {
	{ 650000,  3 },
	{ 546000,  6 },
	{ 419250,  8 },
	{ 338000,  9 },
	{ 260000, 10 },
};

static const u8 g3d_volt[G3D_NR_TABLES][G3D_NR_LEVELS][EXYNOS8890_NR_GROUPS] = {
	[G3D_TABLE_V3] = {
		{ 127, 126, 125, 124, 123, 122, 121, 120, 119, 118, 117, 116, 115, 114, 113, 112 },
		{ 118, 117, 116, 115, 114, 113, 112, 111, 110, 109, 108, 107, 106, 105, 104, 103 },
		{ 111, 110, 109, 108, 107, 106, 105, 104, 103, 102, 101, 100, 100, 100, 100, 100 },
		{ 107, 106, 105, 104, 103, 102, 101, 100, 100, 100, 100, 100, 100, 100, 100, 100 },
		{ 103, 102, 101, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100, 100 },
	},
	[G3D_TABLE_V4] = {
		{ 127, 126, 125, 124, 123, 122, 121, 120, 119, 118, 117, 116, 115, 114, 113, 112 },
		{ 118, 117, 116, 115, 114, 113, 112, 111, 110, 109, 108, 107, 106, 105, 104, 103 },
		{ 111, 110, 109, 108, 107, 106, 105, 104, 103, 102, 101, 100,  99,  98,  97,  96 },
		{ 107, 106, 105, 104, 103, 102, 101, 100,  99,  98,  97,  96,  96,  96,  96,  96 },
		{ 103, 102, 101, 100,  99,  98,  97,  96,  96,  96,  96,  96,  96,  96,  96,  96 },
	},
	[G3D_TABLE_V6] = {
		{ 131, 129, 127, 125, 123, 121, 119, 118, 117, 116, 115, 114, 113, 112, 111, 110 },
		{ 117, 116, 115, 114, 113, 112, 111, 110, 109, 108, 107, 106, 105, 104, 103, 102 },
		{ 109, 108, 107, 106, 105, 104, 103, 102, 101, 100,  99,  98,  97,  96,  96,  96 },
		{ 104, 103, 102, 101, 100,  99,  98,  97,  96,  96,  96,  96,  96,  96,  96,  96 },
		{ 102, 101, 100,  99,  98,  97,  96,  96,  96,  96,  96,  96,  96,  96,  96,  96 },
	},
	[G3D_TABLE_V7] = {
		{ 130, 129, 127, 125, 123, 121, 119, 117, 117, 116, 115, 114, 113, 112, 111, 110 },
		{ 123, 122, 120, 118, 116, 114, 112, 110, 109, 108, 107, 106, 105, 104, 103, 102 },
		{ 115, 114, 112, 110, 108, 107, 105, 103, 101, 100,  99,  98,  97,  96,  96,  96 },
		{ 110, 109, 107, 106, 104, 102, 100,  99,  97,  96,  96,  96,  96,  96,  96,  96 },
		{ 106, 105, 103, 101,  99,  97,  96,  96,  96,  96,  96,  96,  96,  96,  96,  96 },
	},
	[G3D_TABLE_V8] = {
		{ 128, 127, 125, 123, 121, 119, 117, 115, 115, 114, 113, 112, 111, 110, 109, 108 },
		{ 123, 122, 120, 118, 116, 114, 112, 110, 109, 108, 107, 106, 105, 104, 103, 102 },
		{ 115, 114, 112, 110, 108, 107, 105, 103, 101, 100,  99,  98,  97,  96,  96,  96 },
		{ 110, 109, 107, 106, 104, 102, 100,  99,  97,  96,  96,  96,  96,  96,  96,  96 },
		{ 106, 105, 103, 101,  99,  97,  96,  96,  96,  96,  96,  96,  96,  96,  96,  96 },
	},
};

static const u8 g3dm_volt[G3DM_NR_TABLES][G3D_NR_LEVELS][EXYNOS8890_NR_GROUPS] = {
	[G3DM_TABLE_V3] = {
		{ 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136 },
		{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
		{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
		{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
		{   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0 },
	},
	[G3DM_TABLE_V6] = {
		{ 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136 },
		{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
		{ 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112 },
		{ 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112, 112 },
		{   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0 },
	},
	[G3DM_TABLE_V7] = {
		{ 140, 140, 138, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136, 136 },
		{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
		{ 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120 },
		{ 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120 },
		{   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0 },
	},
	[G3DM_TABLE_V8] = {
		{ 135, 135, 133, 131, 131, 129, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
		{ 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128 },
		{ 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120 },
		{ 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120, 120 },
		{   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0,   0 },
	},
};

static bool enable = true;
module_param(enable, bool, 0444);
MODULE_PARM_DESC(enable, "Give the GPU its operating points (0: only log the voltages)");

/**
 * struct g3d_asv - the state of the driver
 * @dev: our device
 * @gpu: the GPU device
 * @vdd: vdd_g3d, for the constraints
 * @floor: a second consumer of vdd_g3d while the GPU is cold
 * @tz: the thermal zone of the GPU
 * @qos: the rate limit while the GPU is cold or its temperature is unknown
 * @monitor: reads the temperature every second
 * @cs: the operating point voltages and the table of the GPU
 * @table_ver: fused table version
 * @group: G3D voltage group after the fused correction
 * @ssa10: fused SSA10 of the G3D block
 * @ssa11: fused SSA11 of the G3D block
 * @ssa0: fused SSA0 of the G3D block
 * @vthr1: fused G3DM threshold 1
 * @vthr2: fused G3DM threshold 2
 * @min_khz: lowest operating point
 * @min_uv: voltage of the lowest operating point
 * @cold: the GPU is below 15 C
 * @limited: the GPU is held at its lowest rate
 */
struct g3d_asv {
	struct device *dev;
	struct device *gpu;
	struct regulator *vdd;
	struct regulator *floor;
	struct thermal_zone_device *tz;
	struct dev_pm_qos_request qos;
	struct delayed_work monitor;
	struct of_changeset cs;
	unsigned int table_ver;
	unsigned int group;
	unsigned int ssa10, ssa11, ssa0;
	unsigned int vthr1, vthr2;
	u32 min_khz;
	u32 min_uv;
	bool cold;
	bool limited;
};

static int g3d_asv_read(struct device *dev, u32 *words)
{
	struct arm_smccc_res res;
	int i;

	for (i = 0; i < EXYNOS8890_ASV_WORDS; i++) {
		arm_smccc_smc(EXYNOS_SMC_CMD_REG,
			      EXYNOS_SMC_REG_SFR_R(EXYNOS8890_ASV_INFO + 4 * i),
			      0, 0, 0, 0, 0, 0, &res);
		if (res.a0) {
			dev_err(dev, "failed to read ASV word %d: %ld\n", i,
				(long)res.a0);
			return -EIO;
		}
		words[i] = res.a2;
	}

	return 0;
}

static int g3d_asv_parse(struct g3d_asv *asv, const u32 *w)
{
	int group;

	asv->table_ver = FIELD_GET(EXYNOS8890_ASV_TABLE_VER, w[3]);
	group = FIELD_GET(EXYNOS8890_ASV_G3D_GROUP, w[1]) +
		sign_extend32(FIELD_GET(EXYNOS8890_ASV_G3D_MOD, w[1]), 3);
	asv->ssa10 = FIELD_GET(EXYNOS8890_ASV_G3D_SSA10, w[1]);
	asv->ssa11 = FIELD_GET(EXYNOS8890_ASV_G3D_SSA11, w[1]);
	asv->ssa0 = FIELD_GET(EXYNOS8890_ASV_G3D_SSA0, w[1]);
	asv->vthr1 = FIELD_GET(EXYNOS8890_ASV_G3DM_VTHR1, w[4]);
	asv->vthr2 = FIELD_GET(EXYNOS8890_ASV_G3DM_VTHR2, w[4]);

	dev_info(asv->dev,
		 "ASV: %08x %08x %08x %08x %08x: table %u%s, G3D group %lu%+d, SSA1 %u/%u, SSA0 %u, G3DM thresholds %u/%u\n",
		 w[0], w[1], w[2], w[3], w[4], asv->table_ver,
		 (w[3] & EXYNOS8890_ASV_FUSED) ? "" : " (not fused)",
		 FIELD_GET(EXYNOS8890_ASV_G3D_GROUP, w[1]),
		 sign_extend32(FIELD_GET(EXYNOS8890_ASV_G3D_MOD, w[1]), 3),
		 asv->ssa10, asv->ssa11, asv->ssa0, asv->vthr1, asv->vthr2);

	/* The vendor kernel assumes table 3 for chips without fused groups. */
	if (!(w[3] & EXYNOS8890_ASV_FUSED))
		return dev_err_probe(asv->dev, -ENODEV,
				     "the voltage groups are not fused\n");
	if (asv->table_ver < EXYNOS8890_MIN_TABLE_VER ||
	    asv->table_ver > EXYNOS8890_MAX_TABLE_VER)
		return dev_err_probe(asv->dev, -ENODEV,
				     "unknown ASV table %u\n", asv->table_ver);
	if (group < 0 || group >= EXYNOS8890_NR_GROUPS)
		return dev_err_probe(asv->dev, -ENODEV,
				     "invalid G3D group %d\n", group);
	asv->group = group;

	return 0;
}

static int g3d_level_of(unsigned long hz)
{
	unsigned int i;

	if (hz % 1000)
		return -EINVAL;

	for (i = 0; i < G3D_NR_LEVELS; i++)
		if (g3d_levels[i].khz == hz / 1000)
			return i;

	return -EINVAL;
}

/* The vendor vdd_g3d voltage of a level for this chip */
static u32 g3d_asv_uv(const struct g3d_asv *asv, unsigned int i)
{
	unsigned int t = g3d_table_of_ver[asv->table_ver];
	u32 uv;

	uv = g3d_volt[t][i][asv->group] * EXYNOS8890_VOLT_STEP;
	if (g3d_levels[i].ect < EXYNOS8890_G3D_SUBGRP)
		uv += g3d_ssa1_uv[asv->ssa10];
	else
		uv += g3d_ssa1_uv[asv->ssa11 + 4];

	return max(uv, EXYNOS8890_SSA0_BASE + asv->ssa0 * EXYNOS8890_SSA0_STEP);
}

/* The vendor G3DM voltage of a level for this chip, 0 if it sets none */
static u32 g3dm_asv_uv(const struct g3d_asv *asv, unsigned int i)
{
	unsigned int t = g3dm_table_of_ver[asv->table_ver];
	u32 uv;

	uv = g3dm_volt[t][i][asv->group] * EXYNOS8890_VOLT_STEP;
	if (!uv)
		return 0;

	/* The vendor kernel has no G3DM subgroup: always SSA10. */
	uv += g3d_ssa1_uv[asv->ssa10];
	uv = max(uv, EXYNOS8890_G3DM_VTHR_BASE +
		     asv->vthr1 * EXYNOS8890_G3DM_VTHR_STEP);
	uv = max(uv, EXYNOS8890_G3DM_VTHR_BASE +
		     asv->vthr2 * EXYNOS8890_G3DM_VTHR_STEP);

	return uv;
}

static void g3d_asv_log_table(const struct g3d_asv *asv)
{
	unsigned int i;

	for (i = 0; i < G3D_NR_LEVELS; i++) {
		u32 uvm = g3dm_asv_uv(asv, i);

		if (uvm)
			dev_info(asv->dev, "vendor voltage of %u kHz: %u uV, G3DM %u uV\n",
				 g3d_levels[i].khz, g3d_asv_uv(asv, i), uvm);
		else
			dev_info(asv->dev, "vendor voltage of %u kHz: %u uV, G3DM not set\n",
				 g3d_levels[i].khz, g3d_asv_uv(asv, i));
	}
}

static bool g3d_asv_supported(struct regulator *reg, u32 uv)
{
	return regulator_is_supported_voltage(reg, uv, uv) > 0;
}

/*
 * Check every operating point of the table and add its voltages to the
 * changeset: the target, the target as the lower limit, and the cold
 * voltage as the upper limit. Every operating point must be usable: the
 * cooling maps of the thermal zone count the rates of the GPU.
 */
static int g3d_asv_prepare(struct g3d_asv *asv, struct device_node *table,
			   u32 g3dm_uv, unsigned long boot_hz)
{
	struct device *dev = asv->dev;
	unsigned int n = 0;
	int ret;

	asv->min_khz = U32_MAX;

	for_each_child_of_node_scoped(table, np) {
		u32 uv, uvm, v[3];
		u64 hz;
		int i;

		if (!of_device_is_available(np))
			return dev_err_probe(dev, -EINVAL, "%pOF is disabled\n", np);
		if (of_property_present(np, "opp-microvolt"))
			return dev_err_probe(dev, -EINVAL,
					     "%pOF already has voltages\n", np);

		ret = of_property_read_u64(np, "opp-hz", &hz);
		if (ret)
			return dev_err_probe(dev, ret, "%pOF: no opp-hz\n", np);

		i = g3d_level_of(hz);
		if (i < 0)
			return dev_err_probe(dev, -EINVAL,
					     "%llu Hz is no vendor GPU rate\n", hz);

		uv = g3d_asv_uv(asv, i);
		if (!g3d_asv_supported(asv->vdd, uv) ||
		    !g3d_asv_supported(asv->vdd, uv + EXYNOS8890_G3D_COLD_OFFSET))
			return dev_err_probe(dev, -EINVAL,
					     "%u kHz needs %u uV\n",
					     g3d_levels[i].khz, uv);

		uvm = g3dm_asv_uv(asv, i);
		if (uvm > g3dm_uv)
			return dev_err_probe(dev, -EINVAL,
					     "%u kHz needs G3DM %u uV, vdd_extra is at %u uV\n",
					     g3d_levels[i].khz, uvm, g3dm_uv);

		v[0] = uv;
		v[1] = uv;
		v[2] = uv + EXYNOS8890_G3D_COLD_OFFSET;
		ret = of_changeset_add_prop_u32_array(&asv->cs, np,
						      "opp-microvolt", v, 3);
		if (ret)
			return ret;

		if (g3d_levels[i].khz < asv->min_khz) {
			asv->min_khz = g3d_levels[i].khz;
			asv->min_uv = uv;
		}
		n++;

		dev_info(dev, "%u kHz at %u uV (cold %u uV)\n",
			 g3d_levels[i].khz, uv, uv + EXYNOS8890_G3D_COLD_OFFSET);
	}

	if (!n)
		return dev_err_probe(dev, -ENODEV, "no operating points\n");

	/*
	 * Without the GPU driver the GPU stays at the boot rate, and the cold
	 * voltage below is the one of the lowest rate.
	 */
	if (boot_hz != (unsigned long)asv->min_khz * 1000)
		return dev_err_probe(dev, -EINVAL,
				     "the GPU runs at %lu Hz, not at its lowest operating point\n",
				     boot_hz);

	return 0;
}

/* Hold vdd_g3d at the cold voltage of the lowest rate, or let it go */
static int g3d_asv_set_floor(struct g3d_asv *asv, bool on)
{
	u32 cold = asv->min_uv + EXYNOS8890_G3D_COLD_OFFSET;
	int ret;

	if (on) {
		if (asv->floor)
			return 0;
		asv->floor = regulator_get(asv->dev, "vdd-g3d");
		if (IS_ERR(asv->floor)) {
			ret = PTR_ERR(asv->floor);
			asv->floor = NULL;
			return ret;
		}
		ret = regulator_set_voltage(asv->floor, cold, cold);
		if (ret) {
			regulator_put(asv->floor);
			asv->floor = NULL;
		}
		return ret;
	}

	if (!asv->floor)
		return 0;

	/*
	 * The GPU is at its lowest rate: bring the supply back to the voltage
	 * of that rate, then drop the request (regulator_put() keeps the
	 * voltage).
	 */
	ret = regulator_set_voltage(asv->floor, asv->min_uv, cold);
	if (ret)
		return ret;
	regulator_put(asv->floor);
	asv->floor = NULL;

	return 0;
}

/* Apply the state of the temperature: limit first, then the floor */
static void g3d_asv_apply(struct g3d_asv *asv, bool temp_ok, bool cold)
{
	bool limit = !temp_ok || cold;
	int ret;

	if (limit && !asv->limited) {
		ret = dev_pm_qos_update_request(&asv->qos, asv->min_khz);
		if (ret < 0)
			dev_err(asv->dev, "cannot limit the GPU: %d\n", ret);
		else
			asv->limited = true;
	}

	if (temp_ok && cold != asv->cold) {
		/* Only raise the floor once the GPU is held at its lowest rate. */
		ret = (cold && !asv->limited) ? -EBUSY :
		      g3d_asv_set_floor(asv, cold);
		if (ret)
			dev_err(asv->dev, "cannot %s the cold voltage: %d\n",
				cold ? "set" : "release", ret);
		else
			asv->cold = cold;
	}

	if (!limit && asv->limited && !asv->cold) {
		ret = dev_pm_qos_update_request(&asv->qos,
						PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE);
		if (ret < 0)
			dev_err(asv->dev, "cannot release the GPU limit: %d\n", ret);
		else
			asv->limited = false;
	}
}

static void g3d_asv_monitor(struct work_struct *work)
{
	struct g3d_asv *asv = container_of(to_delayed_work(work),
					   struct g3d_asv, monitor);
	bool was_limited = asv->limited, was_cold = asv->cold;
	bool temp_ok, cold;
	int ret, temp;

	ret = thermal_zone_get_temp(asv->tz, &temp);
	temp_ok = !ret;
	/* Keep the cold state as it is while the temperature is unknown. */
	cold = temp_ok ? temp < EXYNOS8890_G3D_COLD_TEMP : asv->cold;

	g3d_asv_apply(asv, temp_ok, cold);

	if (asv->limited != was_limited || asv->cold != was_cold) {
		if (temp_ok)
			dev_info(asv->dev, "%d mC: %s%s\n", temp,
				 asv->limited ? "lowest rate only" : "all rates",
				 asv->cold ? ", cold voltage" : "");
		else
			dev_err(asv->dev, "cannot read the temperature (%d): lowest rate only\n",
				ret);
	}

	queue_delayed_work(system_freezable_power_efficient_wq, &asv->monitor,
			   msecs_to_jiffies(EXYNOS8890_G3D_MONITOR_MS));
}

static int g3d_asv_get_gpu(struct g3d_asv *asv, struct device_node **gpu_np,
			   struct device_node **table)
{
	struct device_node *np = asv->dev->of_node;
	struct platform_device *pdev;

	*gpu_np = of_parse_phandle(np, "samsung,gpu", 0);
	if (!*gpu_np)
		return dev_err_probe(asv->dev, -EINVAL, "no samsung,gpu\n");

	*table = of_parse_phandle(np, "samsung,opp-table", 0);
	if (!*table || !of_device_is_compatible(*table, "operating-points-v2")) {
		of_node_put(*table);
		of_node_put(*gpu_np);
		return dev_err_probe(asv->dev, -EINVAL, "no samsung,opp-table\n");
	}

	pdev = of_find_device_by_node(*gpu_np);
	if (!pdev) {
		of_node_put(*table);
		of_node_put(*gpu_np);
		return -EPROBE_DEFER;
	}
	asv->gpu = &pdev->dev;

	return 0;
}

static int g3d_asv_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *gpu_np, *table;
	u32 words[EXYNOS8890_ASV_WORDS];
	unsigned long boot_hz;
	struct regulator *vddm;
	struct g3d_asv *asv;
	struct clk *clk;
	int ret, temp, g3dm_uv;

	asv = devm_kzalloc(dev, sizeof(*asv), GFP_KERNEL);
	if (!asv)
		return -ENOMEM;
	asv->dev = dev;

	ret = g3d_asv_read(dev, words);
	if (ret)
		return ret;
	ret = g3d_asv_parse(asv, words);
	if (ret)
		return ret;
	g3d_asv_log_table(asv);

	asv->vdd = devm_regulator_get(dev, "vdd-g3d");
	if (IS_ERR(asv->vdd))
		return dev_err_probe(dev, PTR_ERR(asv->vdd), "no vdd-g3d\n");
	vddm = devm_regulator_get(dev, "vdd-g3dm");
	if (IS_ERR(vddm))
		return dev_err_probe(dev, PTR_ERR(vddm), "no vdd-g3dm\n");
	g3dm_uv = regulator_get_voltage(vddm);
	if (g3dm_uv < 0)
		return dev_err_probe(dev, g3dm_uv, "cannot read vdd-g3dm\n");

	/* No rate above the boot rate without the temperature of the GPU. */
	asv->tz = thermal_zone_get_zone_by_name("g3d-thermal");
	if (IS_ERR(asv->tz))
		return dev_err_probe(dev, -EPROBE_DEFER, "waiting for g3d-thermal\n");
	ret = thermal_zone_get_temp(asv->tz, &temp);
	if (ret)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for the temperature: %d\n", ret);

	ret = g3d_asv_get_gpu(asv, &gpu_np, &table);
	if (ret)
		return ret;

	dev_info(dev, "%d mC, vdd_g3d %d uV, vdd_extra %d uV\n", temp,
		 regulator_get_voltage(asv->vdd), g3dm_uv);

	if (!enable) {
		dev_info(dev, "disabled: the GPU keeps the rate and voltage of the boot loader\n");
		ret = 0;
		goto out_put;
	}

	clk = of_clk_get(gpu_np, 0);
	if (IS_ERR(clk)) {
		ret = dev_err_probe(dev, PTR_ERR(clk), "no GPU clock\n");
		goto out_put;
	}
	boot_hz = clk_get_rate(clk);
	clk_put(clk);

	of_changeset_init(&asv->cs);

	device_lock(asv->gpu);

	if (device_is_bound(asv->gpu) ||
	    of_property_present(gpu_np, "operating-points-v2")) {
		ret = dev_err_probe(dev, -EBUSY,
				    "the GPU is already bound or has operating points\n");
		goto out_unlock;
	}

	ret = g3d_asv_prepare(asv, table, g3dm_uv, boot_hz);
	if (ret)
		goto out_unlock;
	ret = of_changeset_add_prop_u32(&asv->cs, gpu_np, "operating-points-v2",
					table->phandle);
	if (ret)
		goto out_unlock;

	/* The limit and the cold voltage hold before the GPU driver can bind. */
	asv->cold = false;
	asv->limited = false;
	ret = dev_pm_qos_add_request(asv->gpu, &asv->qos,
				     DEV_PM_QOS_MAX_FREQUENCY,
				     PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE);
	if (ret < 0)
		goto out_unlock;
	g3d_asv_apply(asv, true, temp < EXYNOS8890_G3D_COLD_TEMP);
	if (temp < EXYNOS8890_G3D_COLD_TEMP && !asv->cold) {
		ret = -EIO;
		goto out_qos;
	}

	ret = of_changeset_apply(&asv->cs);
	if (ret)
		goto out_floor;

	device_unlock(asv->gpu);

	dev_info(dev, "GPU operating points from %u kHz, %d mC%s\n",
		 asv->min_khz, temp, asv->cold ? ": cold, lowest rate only" : "");

	INIT_DEFERRABLE_WORK(&asv->monitor, g3d_asv_monitor);
	queue_delayed_work(system_freezable_power_efficient_wq, &asv->monitor,
			   msecs_to_jiffies(EXYNOS8890_G3D_MONITOR_MS));

	of_node_put(table);
	of_node_put(gpu_np);
	return 0;

out_floor:
	g3d_asv_set_floor(asv, false);
out_qos:
	dev_pm_qos_remove_request(&asv->qos);
out_unlock:
	device_unlock(asv->gpu);
	of_changeset_destroy(&asv->cs);
out_put:
	put_device(asv->gpu);
	of_node_put(table);
	of_node_put(gpu_np);
	return ret;
}

static const struct of_device_id g3d_asv_of_match[] = {
	{ .compatible = "samsung,exynos8890-g3d-asv" },
	{ }
};

static struct platform_driver g3d_asv_driver = {
	.driver = {
		.name = "exynos8890-g3d-asv",
		.of_match_table = g3d_asv_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = g3d_asv_probe,
};
builtin_platform_driver(g3d_asv_driver);
