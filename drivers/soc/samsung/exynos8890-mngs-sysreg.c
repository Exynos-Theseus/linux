// SPDX-License-Identifier: GPL-2.0-only
/*
 * Exynos 8890 CPU cluster system registers: SRAM setup
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * The system register block of each CPU cluster of the Exynos 8890 sets up
 * the SRAMs of the cluster. In SYSREG_MNGS, the block of the cluster of the
 * four Samsung Mongoose M1 cores, these are MNGS_EMA_CON, the extra margin
 * adjustment of the SRAM timing, and MNGS_ASSIST_CON, the SRAM assist
 * control. Their values depend on the voltage the cluster runs at, and the
 * vendor kernel writes both, MNGS_EMA_CON first, after raising and before
 * lowering the voltage of the cluster. In SYSREG_APOLLO, the block of the
 * Cortex-A53 cluster, APOLLO_EMA_CON takes one value at every voltage.
 *
 * With a fixed setting, this driver writes the values the device tree gives.
 * With a supply and a table of settings, it follows the voltage of the
 * supply: it writes the setting for a higher voltage once the supply has
 * reached it, and the setting for a lower voltage before the supply is
 * lowered; a lowering is refused when the setting cannot be written.
 *
 * The registers are written only while a core of the cluster is online, so
 * that the cluster is powered whenever the block is accessed, and again by
 * a CPU hotplug callback on each core of the cluster as it comes online,
 * before the scheduler gives it work. Nothing is written when the registers
 * already hold the values. No other register is touched, and no clock rate
 * and no voltage is changed.
 */

#include <linux/clk.h>
#include <linux/cpu.h>
#include <linux/cpuhotplug.h>
#include <linux/init.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/percpu.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#include <asm/cpu.h>
#include <asm/cputype.h>

#define MNGS_EMA_CON		0x0314
#define MNGS_ASSIST_CON		0x1040
#define APOLLO_EMA_CON		0x0320

#define SYSREG_NO_REG		U32_MAX

struct exynos8890_sysreg_variant {
	const char *ema_name;
	const char *assist_name;
	u32 midr_model;
	u32 ema_reg;
	u32 assist_reg;
};

struct exynos8890_sram_setting {
	u32 min_uV;
	u32 ema_con;
	u32 assist_con;
};

struct exynos8890_sysreg {
	struct device *dev;
	struct regmap *regmap;
	const struct exynos8890_sysreg_variant *variant;
	struct hlist_node node;
	struct notifier_block nb;
	struct mutex lock;	/* the cached voltage and the register writes */
	const struct exynos8890_sram_setting *settings;
	unsigned int num_settings;
	unsigned long uV;	/* voltage of the supply, if there is one */
};

static enum cpuhp_state exynos8890_sysreg_hp_state;

static bool exynos8890_sysreg_cpu_in_cluster(struct exynos8890_sysreg *sr,
					     unsigned int cpu)
{
	return (per_cpu(cpu_data, cpu).reg_midr & MIDR_CPU_MODEL_MASK) ==
	       sr->variant->midr_model;
}

static bool exynos8890_sysreg_cluster_online(struct exynos8890_sysreg *sr)
{
	unsigned int cpu;

	for_each_online_cpu(cpu)
		if (exynos8890_sysreg_cpu_in_cluster(sr, cpu))
			return true;

	return false;
}

static const struct exynos8890_sram_setting *
exynos8890_sysreg_setting(struct exynos8890_sysreg *sr, unsigned long uV)
{
	unsigned int i;

	/* The table is sorted by falling voltage and ends with 0 V. */
	for (i = 0; i < sr->num_settings; i++)
		if (uV >= sr->settings[i].min_uV)
			break;

	return &sr->settings[i];
}

/* Called with sr->lock held, while a core of the cluster is online. */
static int exynos8890_sysreg_write(struct exynos8890_sysreg *sr,
				   const struct exynos8890_sram_setting *s,
				   u32 *old_ema, u32 *old_assist)
{
	const struct exynos8890_sysreg_variant *v = sr->variant;
	u32 ema, assist = 0;
	int ret;

	ret = regmap_read(sr->regmap, v->ema_reg, &ema);
	if (!ret && v->assist_reg != SYSREG_NO_REG)
		ret = regmap_read(sr->regmap, v->assist_reg, &assist);
	if (ret)
		return ret;

	if (old_ema)
		*old_ema = ema;
	if (old_assist)
		*old_assist = assist;

	if (ema == s->ema_con && assist == s->assist_con)
		return 0;

	ret = regmap_write(sr->regmap, v->ema_reg, s->ema_con);
	if (!ret && v->assist_reg != SYSREG_NO_REG)
		ret = regmap_write(sr->regmap, v->assist_reg, s->assist_con);
	if (!ret)
		ret = regmap_read(sr->regmap, v->ema_reg, &ema);
	if (!ret && v->assist_reg != SYSREG_NO_REG)
		ret = regmap_read(sr->regmap, v->assist_reg, &assist);
	if (ret)
		return ret;

	if (ema != s->ema_con || assist != s->assist_con)
		return -EIO;

	return 1;
}

static int exynos8890_sysreg_cpu_online(unsigned int cpu,
					struct hlist_node *node)
{
	struct exynos8890_sysreg *sr =
		hlist_entry_safe(node, struct exynos8890_sysreg, node);
	const struct exynos8890_sysreg_variant *v = sr->variant;
	const struct exynos8890_sram_setting *s;
	u32 ema = 0, assist = 0;
	unsigned long uV;
	int ret;

	if (!exynos8890_sysreg_cpu_in_cluster(sr, cpu))
		return 0;

	scoped_guard(mutex, &sr->lock) {
		uV = sr->uV;
		s = exynos8890_sysreg_setting(sr, uV);
		ret = exynos8890_sysreg_write(sr, s, &ema, &assist);
	}

	if (v->assist_name)
		dev_info(sr->dev, "CPU%u: %s 0x%08x, %s 0x%08x\n", cpu,
			 v->ema_name, ema, v->assist_name, assist);
	else
		dev_info(sr->dev, "CPU%u: %s 0x%08x\n", cpu, v->ema_name, ema);

	if (ret < 0) {
		dev_err(sr->dev, "CPU%u: SRAM setup did not take (0x%08x, 0x%08x)\n",
			cpu, s->ema_con, s->assist_con);
		return ret;
	}

	if (ret > 0) {
		dev_info(sr->dev, "%s: 0x%08x -> 0x%08x\n", v->ema_name, ema,
			 s->ema_con);
		if (v->assist_name)
			dev_info(sr->dev, "%s: 0x%08x -> 0x%08x\n",
				 v->assist_name, assist, s->assist_con);
	}

	if (sr->num_settings > 1)
		dev_info(sr->dev, "CPU%u: SRAM setting for %lu uV\n", cpu, uV);

	return 0;
}

static int exynos8890_sysreg_set_voltage(struct exynos8890_sysreg *sr,
					 unsigned long uV)
{
	const struct exynos8890_sram_setting *setting;
	int ret = 0;

	setting = exynos8890_sysreg_setting(sr, uV);
	scoped_guard(mutex, &sr->lock) {
		sr->uV = uV;
		/*
		 * With no core of the cluster online the block is left alone;
		 * the hotplug callback writes the setting for this voltage.
		 */
		if (exynos8890_sysreg_cluster_online(sr))
			ret = exynos8890_sysreg_write(sr, setting, NULL, NULL);
	}

	if (ret < 0)
		dev_err(sr->dev, "failed to set up the SRAMs for %lu uV: %d\n",
			uV, ret);
	else if (ret > 0)
		dev_dbg(sr->dev, "SRAM setting for %lu uV\n", uV);

	return ret < 0 ? ret : 0;
}

static int exynos8890_sysreg_vdd_notify(struct notifier_block *nb,
					unsigned long event, void *data)
{
	struct exynos8890_sysreg *sr =
		container_of(nb, struct exynos8890_sysreg, nb);
	struct pre_voltage_change_data *pre;
	int ret;

	switch (event) {
	case REGULATOR_EVENT_PRE_VOLTAGE_CHANGE:
		/* Before a lowering: the setting for the lower voltage. */
		pre = data;
		if (pre->min_uV >= pre->old_uV)
			return NOTIFY_OK;
		ret = exynos8890_sysreg_set_voltage(sr, pre->min_uV);
		return ret ? notifier_from_errno(ret) : NOTIFY_OK;
	case REGULATOR_EVENT_VOLTAGE_CHANGE:
	case REGULATOR_EVENT_ABORT_VOLTAGE_CHANGE:
		/* After a change, or back to the old voltage. */
		exynos8890_sysreg_set_voltage(sr, (unsigned long)data);
		return NOTIFY_OK;
	default:
		return NOTIFY_DONE;
	}
}

static int exynos8890_sysreg_read_fixed(struct exynos8890_sysreg *sr,
					struct exynos8890_sram_setting *s)
{
	const struct exynos8890_sysreg_variant *v = sr->variant;
	struct device *dev = sr->dev;
	int ret;

	ret = of_property_read_u32(dev->of_node, "samsung,ema-con",
				   &s->ema_con);
	if (ret)
		return dev_err_probe(dev, ret, "invalid samsung,ema-con\n");

	if (v->assist_reg == SYSREG_NO_REG)
		return 0;

	ret = of_property_read_u32(dev->of_node, "samsung,assist-con",
				   &s->assist_con);
	if (ret)
		return dev_err_probe(dev, ret, "invalid samsung,assist-con\n");

	return 0;
}

static int exynos8890_sysreg_read_table(struct exynos8890_sysreg *sr)
{
	struct exynos8890_sram_setting *settings;
	struct device *dev = sr->dev;
	int n, i, ret;

	n = of_property_count_u32_elems(dev->of_node, "samsung,sram-settings");
	if (n <= 0 || n % 3)
		return dev_err_probe(dev, -EINVAL,
				     "invalid samsung,sram-settings\n");
	n /= 3;

	settings = devm_kcalloc(dev, n, sizeof(*settings), GFP_KERNEL);
	if (!settings)
		return -ENOMEM;

	ret = of_property_read_u32_array(dev->of_node, "samsung,sram-settings",
					 (u32 *)settings, n * 3);
	if (ret)
		return ret;

	for (i = 0; i < n; i++) {
		if ((i && settings[i].min_uV >= settings[i - 1].min_uV) ||
		    (i == n - 1 && settings[i].min_uV))
			return dev_err_probe(dev, -EINVAL,
					     "samsung,sram-settings must fall to 0 V\n");
	}

	sr->settings = settings;
	sr->num_settings = n;

	return 0;
}

static int exynos8890_sysreg_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos8890_sram_setting *fixed;
	struct regulator *vdd = NULL;
	struct exynos8890_sysreg *sr;
	struct clk *clk;
	int ret;

	sr = devm_kzalloc(dev, sizeof(*sr), GFP_KERNEL);
	if (!sr)
		return -ENOMEM;
	sr->dev = dev;
	sr->variant = of_device_get_match_data(dev);
	ret = devm_mutex_init(dev, &sr->lock);
	if (ret)
		return ret;

	if (of_property_present(dev->of_node, "samsung,sram-settings")) {
		if (sr->variant->assist_reg == SYSREG_NO_REG)
			return dev_err_probe(dev, -EINVAL,
					     "no voltage dependent setting\n");
		ret = exynos8890_sysreg_read_table(sr);
		if (ret)
			return ret;

		vdd = devm_regulator_get(dev, "vdd");
		if (IS_ERR(vdd))
			return dev_err_probe(dev, PTR_ERR(vdd),
					     "failed to get the supply\n");

		ret = regulator_get_voltage(vdd);
		if (ret < 0)
			return dev_err_probe(dev, ret,
					     "failed to read the supply\n");
		sr->uV = ret;
	} else if (of_property_present(dev->of_node, "samsung,ema-con")) {
		fixed = devm_kzalloc(dev, sizeof(*fixed), GFP_KERNEL);
		if (!fixed)
			return -ENOMEM;
		ret = exynos8890_sysreg_read_fixed(sr, fixed);
		if (ret)
			return ret;
		sr->settings = fixed;
		sr->num_settings = 1;
	} else {
		/* Without the values there is nothing to set up. */
		return -ENODEV;
	}

	/* The bus clock stays on for the accesses from the hotplug callback. */
	clk = devm_clk_get_enabled(dev, NULL);
	if (IS_ERR(clk))
		return dev_err_probe(dev, PTR_ERR(clk),
				     "failed to enable the bus clock\n");

	sr->regmap = syscon_node_to_regmap(dev->of_node);
	if (IS_ERR(sr->regmap))
		return dev_err_probe(dev, PTR_ERR(sr->regmap),
				     "failed to get the regmap\n");

	/*
	 * Follow the supply from now on. Nothing changes its voltage before
	 * this driver is bound: the cpufreq driver of the cluster waits for
	 * it.
	 */
	if (vdd) {
		sr->nb.notifier_call = exynos8890_sysreg_vdd_notify;
		ret = devm_regulator_register_notifier(vdd, &sr->nb);
		if (ret)
			return dev_err_probe(dev, ret,
					     "failed to follow the supply\n");
	}

	/*
	 * The callback runs on every CPU of the cluster that is online now and
	 * on every one that comes online later, on that CPU, before the
	 * scheduler gives it work. A failure on a CPU coming online keeps that
	 * CPU offline.
	 */
	ret = cpuhp_state_add_instance(exynos8890_sysreg_hp_state, &sr->node);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to set up the cluster SRAMs\n");

	return 0;
}

static const struct exynos8890_sysreg_variant exynos8890_mngs_sysreg = {
	.ema_name = "MNGS_EMA_CON",
	.assist_name = "MNGS_ASSIST_CON",
	.midr_model = MIDR_SAMSUNG_MONGOOSE_M1,
	.ema_reg = MNGS_EMA_CON,
	.assist_reg = MNGS_ASSIST_CON,
};

static const struct exynos8890_sysreg_variant exynos8890_apollo_sysreg = {
	.ema_name = "APOLLO_EMA_CON",
	.midr_model = MIDR_CORTEX_A53,
	.ema_reg = APOLLO_EMA_CON,
	.assist_reg = SYSREG_NO_REG,
};

static const struct of_device_id exynos8890_sysreg_of_match[] = {
	{
		.compatible = "samsung,exynos8890-mngs-sysreg",
		.data = &exynos8890_mngs_sysreg,
	}, {
		.compatible = "samsung,exynos8890-apollo-sysreg",
		.data = &exynos8890_apollo_sysreg,
	},
	{ }
};

static struct platform_driver exynos8890_sysreg_driver = {
	.driver = {
		.name = "exynos8890-mngs-sysreg",
		.of_match_table = exynos8890_sysreg_of_match,
		.suppress_bind_attrs = true,
	},
	.probe = exynos8890_sysreg_probe,
};

/*
 * The Mongoose cores come up in smp_init(), before any initcall, and run with
 * the setup the boot loader left until this driver binds. Register it before
 * the devices are created (arch_initcall_sync), so that it binds as soon as
 * the CMU provides the bus clock and the PMIC the supply.
 */
static int __init exynos8890_sysreg_init(void)
{
	int ret;

	ret = cpuhp_setup_state_multi(CPUHP_AP_ONLINE_DYN,
				      "soc/exynos8890-sysreg:online",
				      exynos8890_sysreg_cpu_online, NULL);
	if (ret < 0)
		return ret;
	exynos8890_sysreg_hp_state = ret;

	return platform_driver_register(&exynos8890_sysreg_driver);
}
arch_initcall(exynos8890_sysreg_init);
