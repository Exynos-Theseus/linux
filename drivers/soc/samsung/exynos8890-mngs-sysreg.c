// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 8890 MNGS cluster system registers: SRAM setup
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * Two registers of SYSREG_MNGS set up the SRAMs of the cluster of the four
 * Samsung Mongoose M1 cores: MNGS_EMA_CON, the extra margin adjustment of the
 * SRAM timing, and MNGS_ASSIST_CON, the SRAM assist control. Their values
 * depend on the voltage the cluster runs at. The vendor kernel writes both,
 * MNGS_EMA_CON first, around every voltage change of the cluster.
 *
 * This driver writes the two values the device tree gives, in that order,
 * from a CPU hotplug callback that runs on a Mongoose core as it comes
 * online, so the cluster is powered whenever the block is accessed. It does
 * not write when the registers already hold the values. It touches no other
 * register, and changes no clock rate and no voltage.
 */

#include <linux/clk.h>
#include <linux/cpuhotplug.h>
#include <linux/init.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/percpu.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>

#include <asm/cpu.h>
#include <asm/cputype.h>

#define MNGS_EMA_CON		0x0314
#define MNGS_ASSIST_CON		0x1040

struct exynos8890_mngs_sysreg {
	struct device *dev;
	struct regmap *regmap;
	struct mutex lock;	/* one CPU at a time: read, write, read back */
	u32 ema_con;
	u32 assist_con;
};

static struct exynos8890_mngs_sysreg *mngs_sysreg;

static int exynos8890_mngs_sysreg_cpu_online(unsigned int cpu)
{
	struct exynos8890_mngs_sysreg *ms = mngs_sysreg;
	u32 ema, assist, new_ema, new_assist;
	int ret;

	if ((per_cpu(cpu_data, cpu).reg_midr & MIDR_CPU_MODEL_MASK) !=
	    MIDR_SAMSUNG_MONGOOSE_M1)
		return 0;

	guard(mutex)(&ms->lock);

	ret = regmap_read(ms->regmap, MNGS_EMA_CON, &ema);
	if (!ret)
		ret = regmap_read(ms->regmap, MNGS_ASSIST_CON, &assist);
	if (ret)
		return ret;

	dev_info(ms->dev, "CPU%u: MNGS_EMA_CON 0x%08x, MNGS_ASSIST_CON 0x%08x\n",
		 cpu, ema, assist);

	if (ema == ms->ema_con && assist == ms->assist_con)
		return 0;

	ret = regmap_write(ms->regmap, MNGS_EMA_CON, ms->ema_con);
	if (!ret)
		ret = regmap_write(ms->regmap, MNGS_ASSIST_CON, ms->assist_con);
	if (!ret)
		ret = regmap_read(ms->regmap, MNGS_EMA_CON, &new_ema);
	if (!ret)
		ret = regmap_read(ms->regmap, MNGS_ASSIST_CON, &new_assist);
	if (ret)
		return ret;

	dev_info(ms->dev, "MNGS_EMA_CON: 0x%08x -> 0x%08x\n", ema, new_ema);
	dev_info(ms->dev, "MNGS_ASSIST_CON: 0x%08x -> 0x%08x\n", assist,
		 new_assist);

	if (new_ema != ms->ema_con || new_assist != ms->assist_con) {
		dev_err(ms->dev, "CPU%u: SRAM setup did not take (0x%08x, 0x%08x)\n",
			cpu, ms->ema_con, ms->assist_con);
		return -EIO;
	}

	return 0;
}

static int exynos8890_mngs_sysreg_read_value(struct device *dev,
					     const char *name, u32 *val)
{
	int ret;

	ret = of_property_count_u32_elems(dev->of_node, name);
	if (ret != 1)
		return dev_err_probe(dev, ret < 0 ? ret : -EINVAL,
				     "%s must be one 32-bit value\n", name);

	return of_property_read_u32(dev->of_node, name, val);
}

static int exynos8890_mngs_sysreg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos8890_mngs_sysreg *ms;
	struct clk *clk;
	int ret;

	/* Without the values there is nothing to set up. */
	if (!of_property_present(dev->of_node, "samsung,ema-con") &&
	    !of_property_present(dev->of_node, "samsung,assist-con"))
		return -ENODEV;

	if (mngs_sysreg)
		return dev_err_probe(dev, -EBUSY, "the cluster is set up already\n");

	ms = devm_kzalloc(dev, sizeof(*ms), GFP_KERNEL);
	if (!ms)
		return -ENOMEM;
	ms->dev = dev;

	ret = exynos8890_mngs_sysreg_read_value(dev, "samsung,ema-con",
						&ms->ema_con);
	if (ret)
		return ret;
	ret = exynos8890_mngs_sysreg_read_value(dev, "samsung,assist-con",
						&ms->assist_con);
	if (ret)
		return ret;

	/* The bus clock stays on for the accesses from the hotplug callback. */
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to enable the bus clock\n");

	ms->regmap = syscon_node_to_regmap(dev->of_node);
	if (IS_ERR(ms->regmap))
		return dev_err_probe(dev, PTR_ERR(ms->regmap),
				     "failed to get the regmap\n");

	ret = devm_mutex_init(dev, &ms->lock);
	if (ret)
		return ret;

	/*
	 * The callback runs on every CPU that is online now and on every CPU
	 * that comes online later, on that CPU, before the scheduler gives it
	 * work. A failure on a CPU coming online keeps that CPU offline.
	 */
	mngs_sysreg = ms;
	ret = cpuhp_setup_state(CPUHP_AP_ONLINE_DYN,
				"soc/exynos8890-mngs-sysreg:online",
				exynos8890_mngs_sysreg_cpu_online, NULL);
	if (ret < 0) {
		mngs_sysreg = NULL;
		return dev_err_probe(dev, ret,
				     "failed to set up the cluster SRAMs\n");
	}

	return 0;
}

static const struct of_device_id exynos8890_mngs_sysreg_of_match[] = {
	{ .compatible = "samsung,exynos8890-mngs-sysreg" },
	{ }
};

static struct platform_driver exynos8890_mngs_sysreg_driver = {
	.driver = {
		.name = "exynos8890-mngs-sysreg",
		.of_match_table = exynos8890_mngs_sysreg_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = exynos8890_mngs_sysreg_probe,
};

/*
 * The Mongoose cores come up in smp_init(), before any initcall, and run with
 * the setup the boot loader left until this driver binds. Register it before
 * the devices are created (arch_initcall_sync), so that it binds as soon as
 * CMU_MNGS provides the bus clock.
 */
static int __init exynos8890_mngs_sysreg_init(void)
{
	return platform_driver_register(&exynos8890_mngs_sysreg_driver);
}
arch_initcall(exynos8890_mngs_sysreg_init);
