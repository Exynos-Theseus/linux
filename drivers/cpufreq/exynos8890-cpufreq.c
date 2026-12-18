// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 8890 CPU frequency scaling
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * The Exynos 8890 has a cluster of four Cortex-A53 cores (APOLLO) and a
 * cluster of four Samsung Mongoose M1 cores (MNGS), each with its own PLL
 * and supply. The voltage of each operating point is set per chip: the
 * secure firmware gives access to fuses that hold the table version and,
 * per cluster, the voltage group, a correction of the group and two
 * small offsets (SSA). This driver computes the voltages the way the vendor
 * kernel does from the tables of the boot loader (ECT):
 *
 *	V = table[version][rate][group + correction] + margin + SSA1,
 *	at least 575 mV + 25 mV * SSA0
 *
 * where the margin is 25 mV for the Mongoose cluster and 0 for the Cortex-A53
 * cluster, and SSA1 is 0, 25, 37.5 or 62.5 mV. Below 15 C the vendor kernel
 * adds 25 mV to both clusters; so does this driver, from the temperature of
 * the two clusters, which it reads every second. It refuses to start
 * without the two thermal zones, and limits both clusters to their boot
 * rate when a temperature cannot be read.
 *
 * The operating points of the device tree give the rates; their voltages
 * are replaced before cpufreq starts. A cluster does not start when the
 * table of this chip does not enable one of its rates, or when the voltage of
 * one, plus the cold offset, is not allowed by the constraints of the supply.
 *
 * The voltage is raised before and lowered after the rate change, as the
 * vendor kernel does, waiting twice the ramp time after raising it; the SRAM
 * settings of the cluster follow the voltage of the supply
 * (exynos8890-mngs-sysreg), and the CPU clock keeps the cluster clocked while
 * its PLL relocks. Every voltage and rate is read back;
 * after a mismatch the cluster only goes down to its boot rate.
 */

#include <linux/arm-smccc.h>
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpufreq.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/minmax.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/thermal.h>
#include <linux/workqueue.h>

/* Read a secure SFR through the Samsung secure monitor (SMC_CMD_REG, -101) */
#define EXYNOS_SMC_CMD_REG		0xffffff9b
#define EXYNOS_SMC_REG_SFR_R(addr)	(0xc0000000 | ((addr) >> 2))

/* Fused ASV information */
#define EXYNOS8890_ASV_INFO		0x101e9000
#define EXYNOS8890_ASV_WORDS		5
#define EXYNOS8890_ASV_GROUP		GENMASK(3, 0)
#define EXYNOS8890_ASV_MOD		GENMASK(7, 4)
#define EXYNOS8890_ASV_SSA10		GENMASK(9, 8)
#define EXYNOS8890_ASV_SSA11		GENMASK(11, 10)
#define EXYNOS8890_ASV_SSA0		GENMASK(15, 12)
#define EXYNOS8890_ASV_MNGS_SHIFT	0	/* word 0 */
#define EXYNOS8890_ASV_APOLLO_SHIFT	16	/* word 0 */
#define EXYNOS8890_ASV_TABLE_VER	GENMASK(6, 0)	/* word 3 */
#define EXYNOS8890_ASV_FUSED		BIT(7)		/* word 3 */

#define EXYNOS8890_NR_GROUPS		16
#define EXYNOS8890_MIN_TABLE_VER	3
#define EXYNOS8890_MAX_TABLE_VER	10
#define EXYNOS8890_VOLT_STEP		6250
#define EXYNOS8890_SSA0_BASE		575000
#define EXYNOS8890_SSA0_STEP		25000
#define EXYNOS8890_COLD_OFFSET		25000
#define EXYNOS8890_COLD_TEMP		15000	/* mC */
#define EXYNOS8890_MONITOR_MS		1000
#define EXYNOS8890_LATENCY_NS		500000

#define APOLLO_NR_LEVELS		12
#define MNGS_NR_LEVELS			16

/* The voltage tables: version 3, versions 4 and 5, 6, and versions 7 to 10 */
enum {
	EXYNOS8890_TABLE_V3,
	EXYNOS8890_TABLE_V4,
	EXYNOS8890_TABLE_V6,
	EXYNOS8890_TABLE_V7,
	EXYNOS8890_NR_TABLES,
};

static const u8 exynos8890_table_of_ver[EXYNOS8890_MAX_TABLE_VER + 1] = {
	[3] = EXYNOS8890_TABLE_V3,
	[4] = EXYNOS8890_TABLE_V4,
	[5] = EXYNOS8890_TABLE_V4,
	[6] = EXYNOS8890_TABLE_V6,
	[7] = EXYNOS8890_TABLE_V7,
	[8] = EXYNOS8890_TABLE_V7,
	[9] = EXYNOS8890_TABLE_V7,
	[10] = EXYNOS8890_TABLE_V7,
};

/* SSA1 offsets: SSA10 for the levels below the subgroup index, SSA11 + 4 above */
static const u32 exynos8890_ssa1_uv[8] = {
	0, 25000, 37500, 62500, 0, 25000, 37500, 62500,
};

/**
 * struct exynos8890_level - an operating point of the vendor table
 * @khz: CPU clock rate
 * @ect: index of the level in the tables of the boot loader
 */
struct exynos8890_level {
	u32 khz;
	u8 ect;
};

/*
 * The vendor operating points from 442 to 1586 MHz of the Cortex-A53 cluster
 * (ECT levels 4 to 15), and their voltages per table, rate and group in
 * 6.25 mV steps.
 */
static const struct exynos8890_level apollo_levels[APOLLO_NR_LEVELS] = {
	{ 1586000,  4 },
	{ 1482000,  5 },
	{ 1378000,  6 },
	{ 1274000,  7 },
	{ 1170000,  8 },
	{ 1066000,  9 },
	{  962000, 10 },
	{  858000, 11 },
	{  754000, 12 },
	{  650000, 13 },
	{  546000, 14 },
	{  442000, 15 },
};

static const u8
apollo_volt[EXYNOS8890_NR_TABLES][APOLLO_NR_LEVELS][EXYNOS8890_NR_GROUPS] = {
	[EXYNOS8890_TABLE_V3] = {
		{ 188, 186, 184, 182, 180, 178, 176, 174, 172, 170, 168, 166, 164, 162, 160, 158 },
		{ 178, 176, 174, 172, 170, 168, 166, 164, 162, 160, 158, 156, 154, 152, 150, 148 },
		{ 168, 166, 164, 162, 160, 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138 },
		{ 160, 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130 },
		{ 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130, 128, 126, 124, 122 },
		{ 144, 142, 140, 138, 136, 134, 132, 130, 128, 126, 124, 122, 120, 118, 116, 114 },
		{ 138, 136, 134, 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108 },
		{ 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 102 },
		{ 127, 125, 123, 121, 119, 117, 115, 113, 111, 109, 107, 105, 103, 101,  99,  97 },
		{ 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 102, 100,  98,  96,  96,  96 },
		{ 117, 115, 113, 111, 109, 107, 105, 103, 101,  99,  97,  96,  96,  96,  96,  96 },
		{ 112, 110, 108, 106, 104, 102, 100,  98,  96,  96,  96,  96,  96,  96,  96,  96 },
	},
	[EXYNOS8890_TABLE_V4] = {
		{ 184, 182, 180, 178, 176, 174, 172, 170, 168, 166, 164, 162, 160, 158, 156, 154 },
		{ 176, 174, 172, 170, 168, 166, 164, 162, 160, 158, 156, 154, 152, 150, 148, 146 },
		{ 168, 166, 164, 162, 160, 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138 },
		{ 160, 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130 },
		{ 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130, 128, 126, 124, 122 },
		{ 144, 142, 140, 138, 136, 134, 132, 130, 128, 126, 124, 122, 120, 118, 116, 114 },
		{ 138, 136, 134, 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108 },
		{ 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 102 },
		{ 127, 125, 123, 121, 119, 117, 115, 113, 111, 109, 107, 105, 103, 101,  99,  97 },
		{ 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 102, 100,  98,  96,  96,  96 },
		{ 117, 115, 113, 111, 109, 107, 105, 103, 101,  99,  97,  96,  96,  96,  96,  96 },
		{ 112, 110, 108, 106, 104, 102, 100,  98,  96,  96,  96,  96,  96,  96,  96,  96 },
	},
	[EXYNOS8890_TABLE_V6] = {
		{ 184, 182, 180, 178, 176, 174, 172, 170, 168, 166, 164, 162, 160, 158, 156, 154 },
		{ 176, 174, 172, 170, 168, 166, 164, 162, 160, 158, 156, 154, 152, 150, 148, 146 },
		{ 168, 166, 164, 162, 160, 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138 },
		{ 160, 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130 },
		{ 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130, 128, 126, 124, 122 },
		{ 144, 142, 140, 138, 136, 134, 132, 130, 128, 126, 124, 122, 120, 118, 116, 114 },
		{ 138, 136, 134, 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108 },
		{ 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 102 },
		{ 127, 125, 123, 121, 119, 117, 115, 113, 111, 109, 107, 105, 103, 101,  99,  97 },
		{ 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 102, 100,  98,  96,  96,  96 },
		{ 117, 115, 113, 111, 109, 107, 105, 103, 101,  99,  97,  96,  96,  96,  96,  96 },
		{ 112, 110, 108, 106, 104, 102, 100,  98,  96,  96,  96,  96,  96,  96,  96,  96 },
	},
	[EXYNOS8890_TABLE_V7] = {
		{ 181, 180, 177, 174, 171, 168, 165, 162, 159, 156, 153, 150, 147, 144, 141, 139 },
		{ 173, 171, 169, 166, 163, 160, 158, 155, 152, 149, 147, 144, 141, 138, 135, 133 },
		{ 166, 164, 161, 159, 156, 153, 151, 148, 145, 143, 140, 137, 135, 132, 129, 127 },
		{ 158, 157, 154, 152, 149, 147, 144, 142, 139, 137, 134, 132, 129, 127, 124, 122 },
		{ 151, 149, 147, 144, 142, 139, 137, 134, 132, 129, 127, 124, 122, 119, 117, 114 },
		{ 144, 142, 140, 138, 135, 133, 131, 128, 126, 123, 121, 119, 116, 114, 112, 109 },
		{ 137, 136, 134, 132, 129, 127, 125, 123, 120, 118, 116, 114, 112, 109, 107, 105 },
		{ 132, 131, 129, 126, 124, 122, 120, 117, 115, 113, 111, 108, 106, 104, 102, 100 },
		{ 127, 125, 123, 121, 119, 117, 114, 112, 110, 108, 106, 103, 101,  99,  97,  96 },
		{ 121, 120, 118, 116, 114, 112, 109, 107, 105, 103, 101,  99,  97,  96,  96,  96 },
		{ 116, 115, 113, 111, 108, 107, 104, 102, 100,  98,  96,  96,  96,  96,  96,  96 },
		{ 110, 109, 107, 105, 103, 101,  99,  97,  96,  96,  96,  96,  96,  96,  96,  96 },
	},
};

/*
 * The vendor operating points from 728 to 2288 MHz of the Mongoose cluster
 * (ECT levels 7 to 22), and their voltages, likewise.
 */
static const struct exynos8890_level mngs_levels[MNGS_NR_LEVELS] = {
	{ 2288000,  7 },
	{ 2184000,  8 },
	{ 2080000,  9 },
	{ 1976000, 10 },
	{ 1872000, 11 },
	{ 1768000, 12 },
	{ 1664000, 13 },
	{ 1560000, 14 },
	{ 1456000, 15 },
	{ 1352000, 16 },
	{ 1248000, 17 },
	{ 1144000, 18 },
	{ 1040000, 19 },
	{  936000, 20 },
	{  832000, 21 },
	{  728000, 22 },
};

static const u8
mngs_volt[EXYNOS8890_NR_TABLES][MNGS_NR_LEVELS][EXYNOS8890_NR_GROUPS] = {
	[EXYNOS8890_TABLE_V3] = {
		{ 171, 169, 167, 165, 163, 161, 159, 157, 155, 153, 151, 149, 147, 145, 143, 141 },
		{ 166, 164, 162, 160, 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138, 136 },
		{ 162, 160, 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132 },
		{ 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130, 128 },
		{ 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130, 128, 126, 124 },
		{ 149, 147, 145, 143, 141, 139, 137, 135, 133, 131, 129, 127, 125, 123, 121, 119 },
		{ 145, 143, 141, 139, 137, 135, 133, 131, 129, 127, 125, 123, 121, 119, 117, 115 },
		{ 141, 139, 137, 135, 133, 131, 129, 127, 125, 123, 121, 119, 117, 115, 113, 111 },
		{ 138, 136, 134, 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108 },
		{ 135, 133, 131, 129, 127, 125, 123, 121, 119, 117, 115, 113, 111, 109, 107, 105 },
		{ 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 104 },
		{ 129, 127, 125, 123, 121, 119, 117, 115, 113, 111, 109, 107, 105, 104, 104, 104 },
		{ 126, 124, 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 104, 104, 104, 104 },
		{ 123, 121, 119, 117, 115, 113, 111, 109, 107, 105, 104, 104, 104, 104, 104, 104 },
		{ 120, 118, 116, 114, 112, 110, 108, 106, 104, 104, 104, 104, 104, 104, 104, 104 },
		{ 118, 116, 114, 112, 110, 108, 106, 104, 104, 104, 104, 104, 104, 104, 104, 104 },
	},
	[EXYNOS8890_TABLE_V4] = {
		{ 173, 171, 169, 167, 165, 163, 161, 159, 157, 155, 153, 151, 149, 147, 145, 143 },
		{ 167, 165, 163, 161, 159, 157, 155, 153, 151, 149, 147, 145, 143, 141, 139, 137 },
		{ 162, 160, 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132 },
		{ 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130, 128 },
		{ 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130, 128, 126, 124 },
		{ 149, 147, 145, 143, 141, 139, 137, 135, 133, 131, 129, 127, 125, 123, 121, 119 },
		{ 145, 143, 141, 139, 137, 135, 133, 131, 129, 127, 125, 123, 121, 119, 117, 115 },
		{ 141, 139, 137, 135, 133, 131, 129, 127, 125, 123, 121, 119, 117, 115, 113, 111 },
		{ 138, 136, 134, 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108 },
		{ 135, 133, 131, 129, 127, 125, 123, 121, 119, 117, 115, 113, 111, 109, 107, 105 },
		{ 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 104 },
		{ 129, 127, 125, 123, 121, 119, 117, 115, 113, 111, 109, 107, 105, 104, 104, 104 },
		{ 126, 124, 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 104, 104, 104, 104 },
		{ 123, 121, 119, 117, 115, 113, 111, 109, 107, 105, 104, 104, 104, 104, 104, 104 },
		{ 120, 118, 116, 114, 112, 110, 108, 106, 104, 104, 104, 104, 104, 104, 104, 104 },
		{ 118, 116, 114, 112, 110, 108, 106, 104, 104, 104, 104, 104, 104, 104, 104, 104 },
	},
	[EXYNOS8890_TABLE_V6] = {
		{ 173, 171, 169, 167, 165, 163, 161, 159, 157, 155, 153, 151, 149, 147, 145, 143 },
		{ 167, 165, 163, 161, 159, 157, 155, 153, 151, 149, 147, 145, 143, 141, 139, 137 },
		{ 162, 160, 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132 },
		{ 158, 156, 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130, 128 },
		{ 154, 152, 150, 148, 146, 144, 142, 140, 138, 136, 134, 132, 130, 128, 126, 124 },
		{ 149, 147, 145, 143, 141, 139, 137, 135, 133, 131, 129, 127, 125, 123, 121, 119 },
		{ 145, 143, 141, 139, 137, 135, 133, 131, 129, 127, 125, 123, 121, 119, 117, 115 },
		{ 141, 139, 137, 135, 133, 131, 129, 127, 125, 123, 121, 119, 117, 115, 113, 111 },
		{ 138, 136, 134, 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108 },
		{ 135, 133, 131, 129, 127, 125, 123, 121, 119, 117, 115, 113, 111, 109, 107, 105 },
		{ 132, 130, 128, 126, 124, 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 104 },
		{ 129, 127, 125, 123, 121, 119, 117, 115, 113, 111, 109, 107, 105, 104, 104, 104 },
		{ 126, 124, 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 104, 104, 104, 104 },
		{ 123, 121, 119, 117, 115, 113, 111, 109, 107, 105, 104, 104, 104, 104, 104, 104 },
		{ 120, 118, 116, 114, 112, 110, 108, 106, 104, 104, 104, 104, 104, 104, 104, 104 },
		{ 118, 116, 114, 112, 110, 108, 106, 104, 104, 104, 104, 104, 104, 104, 104, 104 },
	},
	[EXYNOS8890_TABLE_V7] = {
		{ 177, 175, 173, 172, 171, 168, 166, 163, 160, 158, 155, 152, 150, 147, 144, 141 },
		{ 171, 169, 167, 166, 166, 163, 160, 158, 155, 153, 150, 148, 145, 143, 140, 137 },
		{ 167, 165, 163, 162, 161, 159, 156, 154, 151, 149, 146, 144, 141, 138, 136, 133 },
		{ 162, 161, 158, 158, 157, 155, 152, 150, 147, 145, 142, 140, 137, 135, 132, 130 },
		{ 158, 156, 154, 153, 153, 150, 148, 145, 143, 141, 138, 136, 134, 131, 129, 126 },
		{ 153, 152, 150, 149, 148, 146, 143, 141, 139, 136, 134, 131, 129, 127, 125, 123 },
		{ 149, 148, 145, 145, 144, 142, 139, 137, 134, 132, 129, 127, 125, 122, 120, 118 },
		{ 143, 142, 140, 139, 138, 136, 134, 131, 129, 127, 124, 122, 120, 118, 116, 114 },
		{ 139, 137, 135, 135, 134, 132, 129, 127, 125, 123, 121, 118, 116, 114, 112, 110 },
		{ 135, 133, 131, 131, 130, 128, 126, 123, 121, 119, 117, 115, 113, 111, 109, 107 },
		{ 130, 129, 127, 127, 126, 124, 122, 120, 118, 115, 113, 111, 109, 107, 105, 104 },
		{ 127, 126, 124, 123, 122, 120, 118, 116, 114, 112, 110, 108, 106, 104, 104, 104 },
		{ 123, 122, 120, 119, 119, 116, 114, 112, 111, 108, 106, 104, 104, 104, 104, 104 },
		{ 119, 118, 116, 116, 115, 113, 111, 109, 107, 104, 104, 104, 104, 104, 104, 104 },
		{ 116, 114, 113, 112, 111, 109, 107, 105, 104, 104, 104, 104, 104, 104, 104, 104 },
		{ 111, 110, 108, 108, 107, 105, 104, 104, 104, 104, 104, 104, 104, 104, 104, 104 },
	},
};

/**
 * struct exynos8890_cluster_desc - the vendor data of a cluster
 * @name: name of the cluster
 * @cpu_compat: compatible of its CPU nodes
 * @zone: name of the thermal zone of the cluster
 * @sysreg_compat: compatible of the system registers whose SRAM settings
 *	follow the voltage of the cluster
 * @asv_shift: position of the ASV fields of the cluster in fuse word 0
 * @margin_uv: margin the vendor kernel adds to every voltage
 * @subgrp: first ECT level that takes SSA11 instead of SSA10
 * @max_khz: highest rate each table version enables
 * @levels: operating points
 * @volt: voltages per table, operating point and group, in 6.25 mV steps
 * @nr_levels: number of elements in @levels
 */
struct exynos8890_cluster_desc {
	const char *name;
	const char *cpu_compat;
	const char *zone;
	const char *sysreg_compat;
	unsigned int asv_shift;
	u32 margin_uv;
	u8 subgrp;
	u32 max_khz[EXYNOS8890_MAX_TABLE_VER + 1];
	const struct exynos8890_level *levels;
	const u8 *volt;
	unsigned int nr_levels;
};

static const struct exynos8890_cluster_desc exynos8890_clusters[] = {
	{
		.name = "APOLLO",
		.cpu_compat = "arm,cortex-a53",
		.zone = "apollo-thermal",
		.sysreg_compat = "samsung,exynos8890-apollo-sysreg",
		.asv_shift = EXYNOS8890_ASV_APOLLO_SHIFT,
		.margin_uv = 0,
		.subgrp = 10,
		/* table version 9 enables fewer levels */
		.max_khz = { [3 ... 8] = 1586000, [9] = 1482000, [10] = 1586000 },
		.levels = apollo_levels,
		.volt = &apollo_volt[0][0][0],
		.nr_levels = APOLLO_NR_LEVELS,
	}, {
		.name = "MNGS",
		.cpu_compat = "samsung,mongoose-m1",
		.zone = "mngs-thermal",
		.sysreg_compat = "samsung,exynos8890-mngs-sysreg",
		.asv_shift = EXYNOS8890_ASV_MNGS_SHIFT,
		.margin_uv = 25000,
		.subgrp = 4,
		.max_khz = { [3 ... 8] = 2704000, [9] = 1976000, [10] = 2704000 },
		.levels = mngs_levels,
		.volt = &mngs_volt[0][0][0],
		.nr_levels = MNGS_NR_LEVELS,
	},
};

/**
 * struct exynos8890_cluster - the state of a cluster
 * @desc: vendor data of the cluster
 * @lock: serializes rate and voltage changes of the cluster
 * @cpu_dev: device of the first CPU of the policy
 * @clk: CPU clock of the cluster
 * @reg: supply of the cluster
 * @tz: thermal zone of the cluster
 * @policy: the cpufreq policy while it exists
 * @qos: limit to the boot rate when a temperature cannot be read
 * @group: voltage group after the fused correction
 * @ssa10: fused SSA10
 * @ssa11: fused SSA11
 * @ssa0: fused SSA0
 * @boot_khz: rate of the cluster when cpufreq first started
 * @cur_uv: voltage of the current operating point, without the cold offset
 * @failed: a voltage or a rate did not take
 */
struct exynos8890_cluster {
	const struct exynos8890_cluster_desc *desc;
	struct mutex lock;	/* rate and voltage changes */
	struct device *cpu_dev;
	struct clk *clk;
	struct regulator *reg;
	struct thermal_zone_device *tz;
	struct cpufreq_policy *policy;
	struct freq_qos_request qos;
	unsigned int group;
	unsigned int ssa10, ssa11, ssa0;
	unsigned int boot_khz;
	u32 cur_uv;
	bool failed;
};

static struct exynos8890_cpufreq {
	struct device *dev;
	struct exynos8890_cluster cluster[ARRAY_SIZE(exynos8890_clusters)];
	unsigned int table_ver;
	struct delayed_work monitor;
	bool cold;
	bool temp_ok;
} *exynos8890_cpufreq;

static int exynos8890_read_asv(struct device *dev, u32 *words)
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

static int exynos8890_parse_asv(struct exynos8890_cpufreq *cf, const u32 *w)
{
	unsigned int i;

	cf->table_ver = FIELD_GET(EXYNOS8890_ASV_TABLE_VER, w[3]);
	dev_info(cf->dev, "ASV: %08x %08x %08x %08x %08x: table %u%s\n",
		 w[0], w[1], w[2], w[3], w[4], cf->table_ver,
		 (w[3] & EXYNOS8890_ASV_FUSED) ? "" : " (not fused)");

	/* The vendor kernel assumes table 3 for chips without fused groups. */
	if (!(w[3] & EXYNOS8890_ASV_FUSED))
		return dev_err_probe(cf->dev, -ENODEV,
				     "the voltage groups are not fused\n");
	if (cf->table_ver < EXYNOS8890_MIN_TABLE_VER ||
	    cf->table_ver > EXYNOS8890_MAX_TABLE_VER)
		return dev_err_probe(cf->dev, -ENODEV,
				     "unknown ASV table %u\n", cf->table_ver);

	for (i = 0; i < ARRAY_SIZE(cf->cluster); i++) {
		struct exynos8890_cluster *cl = &cf->cluster[i];
		u32 f = w[0] >> cl->desc->asv_shift;
		int group;

		group = FIELD_GET(EXYNOS8890_ASV_GROUP, f) +
			sign_extend32(FIELD_GET(EXYNOS8890_ASV_MOD, f), 3);
		cl->ssa10 = FIELD_GET(EXYNOS8890_ASV_SSA10, f);
		cl->ssa11 = FIELD_GET(EXYNOS8890_ASV_SSA11, f);
		cl->ssa0 = FIELD_GET(EXYNOS8890_ASV_SSA0, f);

		dev_info(cf->dev, "%s: group %lu%+d, SSA1 %u/%u, SSA0 %u\n",
			 cl->desc->name, FIELD_GET(EXYNOS8890_ASV_GROUP, f),
			 sign_extend32(FIELD_GET(EXYNOS8890_ASV_MOD, f), 3),
			 cl->ssa10, cl->ssa11, cl->ssa0);

		if (group < 0 || group >= EXYNOS8890_NR_GROUPS)
			return dev_err_probe(cf->dev, -ENODEV,
					     "%s: invalid group %d\n",
					     cl->desc->name, group);
		cl->group = group;
	}

	return 0;
}

/* The vendor voltage of an operating point of this chip, 0 if it has none */
static u32 exynos8890_asv_uv(struct exynos8890_cpufreq *cf,
			     struct exynos8890_cluster *cl, unsigned long khz)
{
	const struct exynos8890_cluster_desc *desc = cl->desc;
	unsigned int table = exynos8890_table_of_ver[cf->table_ver];
	const struct exynos8890_level *lv;
	unsigned int i;
	u32 uv;

	if (khz > desc->max_khz[cf->table_ver])
		return 0;

	for (i = 0; i < desc->nr_levels; i++)
		if (desc->levels[i].khz == khz)
			break;
	if (i == desc->nr_levels)
		return 0;
	lv = &desc->levels[i];

	uv = desc->volt[(table * desc->nr_levels + i) * EXYNOS8890_NR_GROUPS +
			cl->group] * EXYNOS8890_VOLT_STEP;
	uv += desc->margin_uv;
	if (lv->ect < desc->subgrp)
		uv += exynos8890_ssa1_uv[cl->ssa10];
	else
		uv += exynos8890_ssa1_uv[cl->ssa11 + 4];

	return max(uv, EXYNOS8890_SSA0_BASE + cl->ssa0 * EXYNOS8890_SSA0_STEP);
}

/* Called with cl->lock held */
static int exynos8890_set_voltage(struct exynos8890_cluster *cl, u32 uv)
{
	int old_uv, ret;

	if (READ_ONCE(exynos8890_cpufreq->cold))
		uv += EXYNOS8890_COLD_OFFSET;

	old_uv = regulator_get_voltage(cl->reg);
	if (old_uv < 0)
		return old_uv;

	ret = regulator_set_voltage(cl->reg, uv, uv);
	if (ret)
		return ret;

	/*
	 * The vendor PMIC driver waits twice the ramp time of the supply after
	 * raising it; the regulator core has waited it once.
	 */
	if (uv > old_uv) {
		ret = regulator_set_voltage_time(cl->reg, old_uv, uv);
		if (ret > 0)
			fsleep(ret);
	}

	ret = regulator_get_voltage(cl->reg);
	if (ret != uv) {
		dev_err(cl->cpu_dev, "%s: supply at %d uV, not %u uV\n",
			cl->desc->name, ret, uv);
		return ret < 0 ? ret : -EIO;
	}

	return 0;
}

/* Called with cl->lock held */
static int exynos8890_set_rate(struct exynos8890_cluster *cl,
			       unsigned long khz)
{
	unsigned long rate;
	int ret;

	ret = clk_set_rate(cl->clk, khz * 1000);
	if (ret)
		return ret;

	rate = clk_get_rate(cl->clk);
	if (rate != khz * 1000) {
		dev_err(cl->cpu_dev, "%s: clock at %lu Hz, not %lu kHz\n",
			cl->desc->name, rate, khz);
		return -EIO;
	}

	return 0;
}

static int exynos8890_target_index(struct cpufreq_policy *policy,
				   unsigned int index)
{
	struct exynos8890_cluster *cl = policy->driver_data;
	unsigned long new_khz = policy->freq_table[index].frequency;
	unsigned long old_khz;
	struct dev_pm_opp *opp;
	u32 uv;
	int ret;

	opp = dev_pm_opp_find_freq_exact(cl->cpu_dev, new_khz * 1000, true);
	if (IS_ERR(opp))
		return PTR_ERR(opp);
	uv = dev_pm_opp_get_voltage(opp);
	dev_pm_opp_put(opp);

	guard(mutex)(&cl->lock);

	if (cl->failed && new_khz > cl->boot_khz)
		return -EIO;

	/*
	 * Order the steps by the rate the cluster really runs at. After a
	 * failed transition policy->cur still holds the old rate while the
	 * clock may already be at the new one, with the voltage lowered for
	 * it; going by policy->cur could then raise the rate before the
	 * voltage.
	 */
	old_khz = clk_get_rate(cl->clk) / 1000;

	if (new_khz > old_khz) {
		ret = exynos8890_set_voltage(cl, uv);
		if (!ret) {
			cl->cur_uv = max(cl->cur_uv, uv);
			ret = exynos8890_set_rate(cl, new_khz);
		}
	} else {
		ret = exynos8890_set_rate(cl, new_khz);
		if (!ret)
			ret = exynos8890_set_voltage(cl, uv);
	}

	if (ret) {
		cl->failed = true;
		dev_err(cl->cpu_dev, "%s: %lu -> %lu kHz failed: %d\n",
			cl->desc->name, old_khz, new_khz, ret);
		return ret;
	}

	cl->cur_uv = uv;
	return 0;
}

static unsigned int exynos8890_get(unsigned int cpu)
{
	struct cpufreq_policy *policy = cpufreq_cpu_get_raw(cpu);
	struct exynos8890_cluster *cl;

	if (!policy)
		return 0;
	cl = policy->driver_data;

	return clk_get_rate(cl->clk) / 1000;
}

static struct exynos8890_cluster *exynos8890_cluster_of(struct device *cpu_dev)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(exynos8890_clusters); i++)
		if (of_device_is_compatible(cpu_dev->of_node,
					    exynos8890_clusters[i].cpu_compat))
			return &exynos8890_cpufreq->cluster[i];

	return NULL;
}

/*
 * Replace the voltages of the device tree with the ones of this chip. Every
 * operating point must be usable: the cooling maps of the thermal zones count
 * the rates of the cluster.
 */
static int exynos8890_init_opps(struct exynos8890_cluster *cl)
{
	struct exynos8890_cpufreq *cf = exynos8890_cpufreq;
	struct device *dev = cl->cpu_dev;
	unsigned long hz = 0;
	int ret;

	for (;; hz++) {
		struct dev_pm_opp *opp;
		u32 uv;

		opp = dev_pm_opp_find_freq_ceil(dev, &hz);
		if (IS_ERR(opp))
			break;
		dev_pm_opp_put(opp);

		uv = (hz % 1000) ? 0 : exynos8890_asv_uv(cf, cl, hz / 1000);
		if (!uv)
			return dev_err_probe(dev, -EINVAL,
					     "%s: %lu Hz is no rate of table %u\n",
					     cl->desc->name, hz, cf->table_ver);

		if (!regulator_is_supported_voltage(cl->reg, uv, uv) ||
		    !regulator_is_supported_voltage(cl->reg,
						    uv + EXYNOS8890_COLD_OFFSET,
						    uv + EXYNOS8890_COLD_OFFSET))
			return dev_err_probe(dev, -EINVAL,
					     "%s: %lu kHz needs %u uV\n",
					     cl->desc->name, hz / 1000, uv);

		ret = dev_pm_opp_adjust_voltage(dev, hz, uv, uv, uv);
		if (ret)
			return ret;

		dev_info(cf->dev, "%s: %lu kHz at %u uV\n", cl->desc->name,
			 hz / 1000, uv);
	}

	return hz ? 0 : -ENODEV;
}

static int exynos8890_cpufreq_init(struct cpufreq_policy *policy)
{
	struct cpufreq_frequency_table *table;
	struct exynos8890_cluster *cl;
	struct device *cpu_dev;
	struct dev_pm_opp *opp;
	unsigned long cur_khz;
	int ret;

	cpu_dev = get_cpu_device(policy->cpu);
	if (!cpu_dev)
		return -ENODEV;

	cl = exynos8890_cluster_of(cpu_dev);
	if (!cl)
		return -ENODEV;

	guard(mutex)(&cl->lock);

	ret = dev_pm_opp_of_get_sharing_cpus(cpu_dev, policy->cpus);
	if (ret)
		return ret;

	cl->cpu_dev = cpu_dev;
	cl->clk = clk_get(cpu_dev, NULL);
	if (IS_ERR(cl->clk))
		return PTR_ERR(cl->clk);

	cl->reg = regulator_get(cpu_dev, "cpu");
	if (IS_ERR(cl->reg)) {
		ret = PTR_ERR(cl->reg);
		goto err_clk;
	}

	ret = dev_pm_opp_of_cpumask_add_table(policy->cpus);
	if (ret)
		goto err_reg;

	ret = exynos8890_init_opps(cl);
	if (ret)
		goto err_opp;

	ret = dev_pm_opp_init_cpufreq_table(cpu_dev, &table);
	if (ret)
		goto err_opp;

	/* Start from the current rate, at this chip's voltage. */
	cur_khz = clk_get_rate(cl->clk) / 1000;
	if (!cl->boot_khz)
		cl->boot_khz = cur_khz;
	opp = dev_pm_opp_find_freq_exact(cpu_dev, cur_khz * 1000, true);
	if (IS_ERR(opp)) {
		dev_err(cpu_dev, "%s: %lu kHz is no operating point\n",
			cl->desc->name, cur_khz);
		ret = PTR_ERR(opp);
		goto err_table;
	}
	cl->cur_uv = dev_pm_opp_get_voltage(opp);
	dev_pm_opp_put(opp);

	ret = exynos8890_set_voltage(cl, cl->cur_uv);
	if (ret)
		goto err_table;

	policy->driver_data = cl;
	policy->freq_table = table;
	policy->cpuinfo.transition_latency = EXYNOS8890_LATENCY_NS;
	cl->policy = policy;

	ret = freq_qos_add_request(&policy->constraints, &cl->qos, FREQ_QOS_MAX,
				   exynos8890_cpufreq->temp_ok ?
				   FREQ_QOS_MAX_DEFAULT_VALUE : cl->boot_khz);
	if (ret < 0)
		goto err_policy;

	dev_info(cpu_dev, "%s: %lu kHz at %u uV\n", cl->desc->name, cur_khz,
		 cl->cur_uv);

	return 0;

err_policy:
	cl->policy = NULL;
err_table:
	dev_pm_opp_free_cpufreq_table(cpu_dev, &table);
err_opp:
	dev_pm_opp_of_cpumask_remove_table(policy->cpus);
err_reg:
	regulator_put(cl->reg);
err_clk:
	clk_put(cl->clk);
	return ret;
}

static void exynos8890_cpufreq_exit(struct cpufreq_policy *policy)
{
	struct exynos8890_cluster *cl = policy->driver_data;

	guard(mutex)(&cl->lock);

	freq_qos_remove_request(&cl->qos);
	cl->policy = NULL;
	dev_pm_opp_free_cpufreq_table(cl->cpu_dev, &policy->freq_table);
	dev_pm_opp_of_cpumask_remove_table(policy->related_cpus);
	regulator_put(cl->reg);
	clk_put(cl->clk);
}

static struct cpufreq_driver exynos8890_cpufreq_driver = {
	.name		= "exynos8890",
	.flags		= CPUFREQ_NEED_INITIAL_FREQ_CHECK |
			  CPUFREQ_IS_COOLING_DEV,
	.verify		= cpufreq_generic_frequency_table_verify,
	.target_index	= exynos8890_target_index,
	.get		= exynos8890_get,
	.init		= exynos8890_cpufreq_init,
	.exit		= exynos8890_cpufreq_exit,
};

/* Read the temperature of both clusters: the cold offset and the limits */
static int exynos8890_read_temps(struct exynos8890_cpufreq *cf, int *max_temp)
{
	unsigned int i;
	int ret, temp;

	*max_temp = INT_MIN;
	for (i = 0; i < ARRAY_SIZE(cf->cluster); i++) {
		ret = thermal_zone_get_temp(cf->cluster[i].tz, &temp);
		if (ret)
			return ret;
		*max_temp = max(*max_temp, temp);
	}

	return 0;
}

static void exynos8890_monitor(struct work_struct *work)
{
	struct exynos8890_cpufreq *cf =
		container_of(to_delayed_work(work), struct exynos8890_cpufreq,
			     monitor);
	bool temp_ok, cold, limit_changed, cold_changed;
	unsigned int i;
	int ret, temp;

	ret = exynos8890_read_temps(cf, &temp);
	temp_ok = !ret;
	/* Keep the cold offset as it is while the temperature is unknown. */
	cold = temp_ok ? temp < EXYNOS8890_COLD_TEMP : cf->cold;
	limit_changed = temp_ok != cf->temp_ok;
	cold_changed = cold != cf->cold;

	if (limit_changed && temp_ok)
		dev_info(cf->dev, "temperature readable again: %d mC\n", temp);
	else if (limit_changed)
		dev_err(cf->dev, "cannot read the temperature (%d): boot rates only\n",
			ret);
	if (cold_changed)
		dev_info(cf->dev, "%d mC: %s\n", temp,
			 cold ? "cold, +25 mV" : "no longer cold");

	/* exynos8890_set_voltage() of both clusters takes the new state */
	WRITE_ONCE(cf->cold, cold);
	cf->temp_ok = temp_ok;

	for (i = 0; i < ARRAY_SIZE(cf->cluster); i++) {
		struct exynos8890_cluster *cl = &cf->cluster[i];

		guard(mutex)(&cl->lock);

		if (!cl->policy)
			continue;

		if (limit_changed)
			freq_qos_update_request(&cl->qos, temp_ok ?
						FREQ_QOS_MAX_DEFAULT_VALUE :
						cl->boot_khz);

		if (cold_changed && exynos8890_set_voltage(cl, cl->cur_uv))
			cl->failed = true;
	}

	queue_delayed_work(system_freezable_power_efficient_wq, &cf->monitor,
			   msecs_to_jiffies(EXYNOS8890_MONITOR_MS));
}

/* The vendor voltages of this chip for every rate of the vendor range */
static void exynos8890_log_table(struct exynos8890_cpufreq *cf)
{
	unsigned int i, j;

	for (i = 0; i < ARRAY_SIZE(cf->cluster); i++) {
		struct exynos8890_cluster *cl = &cf->cluster[i];
		const struct exynos8890_cluster_desc *desc = cl->desc;

		for (j = 0; j < desc->nr_levels; j++) {
			u32 khz = desc->levels[j].khz;
			u32 uv = exynos8890_asv_uv(cf, cl, khz);

			if (uv)
				dev_info(cf->dev, "%s: vendor voltage of %u kHz: %u uV\n",
					 desc->name, khz, uv);
			else
				dev_info(cf->dev, "%s: %u kHz not enabled by table %u\n",
					 desc->name, khz, cf->table_ver);
		}
	}
}

static int exynos8890_wait_for_sysreg(struct device *dev, const char *compat)
{
	struct platform_device *pdev;
	struct device_node *np;
	bool bound;

	np = of_find_compatible_node(NULL, NULL, compat);
	if (!np)
		return dev_err_probe(dev, -ENODEV, "no %s\n", compat);

	pdev = of_find_device_by_node(np);
	of_node_put(np);
	if (!pdev)
		return -EPROBE_DEFER;

	bound = device_is_bound(&pdev->dev);
	put_device(&pdev->dev);

	return bound ? 0 : -EPROBE_DEFER;
}

static int exynos8890_cpufreq_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos8890_cpufreq *cf;
	u32 asv[EXYNOS8890_ASV_WORDS];
	unsigned int i;
	int ret, temp;

	cf = devm_kzalloc(dev, sizeof(*cf), GFP_KERNEL);
	if (!cf)
		return -ENOMEM;
	cf->dev = dev;

	for (i = 0; i < ARRAY_SIZE(cf->cluster); i++) {
		struct exynos8890_cluster *cl = &cf->cluster[i];

		cl->desc = &exynos8890_clusters[i];
		ret = devm_mutex_init(dev, &cl->lock);
		if (ret)
			return ret;
	}

	ret = exynos8890_read_asv(dev, asv);
	if (ret)
		return ret;
	ret = exynos8890_parse_asv(cf, asv);
	if (ret)
		return ret;
	exynos8890_log_table(cf);

	/*
	 * No rate above the boot rate without the temperature of both clusters,
	 * and no voltage change before the SRAM settings follow the supply.
	 */
	for (i = 0; i < ARRAY_SIZE(cf->cluster); i++) {
		struct exynos8890_cluster *cl = &cf->cluster[i];

		cl->tz = thermal_zone_get_zone_by_name(cl->desc->zone);
		if (IS_ERR(cl->tz))
			return dev_err_probe(dev, -EPROBE_DEFER,
					     "waiting for %s\n", cl->desc->zone);

		ret = exynos8890_wait_for_sysreg(dev, cl->desc->sysreg_compat);
		if (ret)
			return dev_err_probe(dev, ret, "waiting for %s\n",
					     cl->desc->sysreg_compat);
	}

	ret = exynos8890_read_temps(cf, &temp);
	if (ret)
		return dev_err_probe(dev, -EPROBE_DEFER,
				     "waiting for the temperature: %d\n", ret);
	cf->cold = temp < EXYNOS8890_COLD_TEMP;
	cf->temp_ok = true;
	dev_info(dev, "%d mC%s\n", temp, cf->cold ? ": cold, +25 mV" : "");

	INIT_DEFERRABLE_WORK(&cf->monitor, exynos8890_monitor);
	exynos8890_cpufreq = cf;

	ret = cpufreq_register_driver(&exynos8890_cpufreq_driver);
	if (ret) {
		exynos8890_cpufreq = NULL;
		return dev_err_probe(dev, ret, "failed to register\n");
	}

	queue_delayed_work(system_freezable_power_efficient_wq, &cf->monitor,
			   msecs_to_jiffies(EXYNOS8890_MONITOR_MS));

	return 0;
}

static struct platform_driver exynos8890_cpufreq_platdrv = {
	.driver = {
		.name = "exynos8890-cpufreq",
		.suppress_bind_attrs = true,
	},
	.probe = exynos8890_cpufreq_probe,
};

static int __init exynos8890_cpufreq_register(void)
{
	struct platform_device *pdev;
	struct device_node *np;
	bool has_opps;
	int ret;

	if (!of_machine_is_compatible("samsung,exynos8890"))
		return -ENODEV;

	/* Only device trees with operating points enable frequency scaling. */
	np = of_cpu_device_node_get(0);
	has_opps = np && of_property_present(np, "operating-points-v2");
	of_node_put(np);
	if (!has_opps)
		return -ENODEV;

	ret = platform_driver_register(&exynos8890_cpufreq_platdrv);
	if (ret)
		return ret;

	pdev = platform_device_register_simple("exynos8890-cpufreq", -1,
					       NULL, 0);
	if (IS_ERR(pdev)) {
		platform_driver_unregister(&exynos8890_cpufreq_platdrv);
		return PTR_ERR(pdev);
	}

	return 0;
}
device_initcall(exynos8890_cpufreq_register);
