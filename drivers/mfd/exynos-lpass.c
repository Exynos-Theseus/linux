// SPDX-License-Identifier: GPL-2.0-only
/*
 * Copyright (C) 2015 - 2016 Samsung Electronics Co., Ltd.
 *
 * Authors: Inha Song <ideal.song@samsung.com>
 *          Sylwester Nawrocki <s.nawrocki@samsung.com>
 *
 * Samsung Exynos SoC series Low Power Audio Subsystem driver.
 *
 * This module provides regmap for the Top SFR region and instantiates
 * devices for IP blocks like DMAC, I2S, UART.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/property.h>
#include <linux/regmap.h>
#include <linux/soc/samsung/exynos-regs-pmu.h>
#include <linux/types.h>

/* LPASS Top register definitions */
#define SFR_LPASS_CORE_SW_RESET		0x08
#define  LPASS_SB_SW_RESET		BIT(11)
#define  LPASS_UART_SW_RESET		BIT(10)
#define  LPASS_PCM_SW_RESET		BIT(9)
#define  LPASS_I2S_SW_RESET		BIT(8)
#define  EXYNOS8890_LPASS_I2S_SW_RESET	BIT(7)
#define  LPASS_WDT1_SW_RESET		BIT(4)
#define  LPASS_WDT0_SW_RESET		BIT(3)
#define  LPASS_TIMER_SW_RESET		BIT(2)
#define  LPASS_MEM_SW_RESET		BIT(1)
#define  LPASS_DMA_SW_RESET		BIT(0)

#define SFR_LPASS_INTR_CA5_MASK		0x48
#define SFR_LPASS_INTR_CPU_MASK		0x58
#define  LPASS_INTR_APM			BIT(9)
#define  LPASS_INTR_MIF			BIT(8)
#define  LPASS_INTR_TIMER		BIT(7)
#define  LPASS_INTR_DMA			BIT(6)
#define  LPASS_INTR_GPIO		BIT(5)
#define  LPASS_INTR_I2S			BIT(4)
#define  LPASS_INTR_PCM			BIT(3)
#define  LPASS_INTR_SLIMBUS		BIT(2)
#define  LPASS_INTR_UART		BIT(1)
#define  LPASS_INTR_SFR			BIT(0)

/* System MMU of the audio subsystem */
#define SYSMMU_CTRL			0x000
#define  SYSMMU_CTRL_DISABLE		0x0
#define SYSMMU_SIZE			0x10

/**
 * struct exynos_lpass_variant - SoC specific part of the LPASS Top block
 * @ca5_intr_mask: interrupt sources routed to the audio CPU (CA5)
 * @cpu_intr_mask: interrupt sources routed to the application processor
 * @sw_resets: bits of CORE_SW_RESET to toggle on enable, in this order
 * @num_sw_resets: number of entries in @sw_resets
 * @sysmmu_offset: distance from the Top block to the System MMU that has to
 *		   be put into bypass, 0 if there is nothing to do
 */
struct exynos_lpass_variant {
	unsigned int ca5_intr_mask;
	unsigned int cpu_intr_mask;
	const unsigned int *sw_resets;
	unsigned int num_sw_resets;
	unsigned int sysmmu_offset;
};

struct exynos_lpass {
	/* pointer to the LPASS TOP regmap */
	struct regmap *top;
	struct clk *sfr0_clk;
	const struct exynos_lpass_variant *variant;
	/* System MMU in front of the bus masters, NULL if there is none */
	void __iomem *sysmmu;
	struct clk *smmu_aclk;
	struct clk *smmu_pclk;
	struct device *dev;
};

static const unsigned int exynos5433_lpass_sw_resets[] = {
	LPASS_I2S_SW_RESET,
	LPASS_DMA_SW_RESET,
	LPASS_MEM_SW_RESET,
	LPASS_UART_SW_RESET,
};

static const struct exynos_lpass_variant exynos5433_lpass_variant = {
	.ca5_intr_mask	= LPASS_INTR_SFR | LPASS_INTR_DMA | LPASS_INTR_I2S,
	.cpu_intr_mask	= LPASS_INTR_SFR | LPASS_INTR_DMA | LPASS_INTR_I2S |
			  LPASS_INTR_UART,
	.sw_resets	= exynos5433_lpass_sw_resets,
	.num_sw_resets	= ARRAY_SIZE(exynos5433_lpass_sw_resets),
};

/*
 * Exynos 8890: the I2S reset moved to bit 7 (PCM is bit 8).  Only the
 * interrupt sources that have a user are unmasked, the audio CPU is not used.
 */
static const unsigned int exynos8890_lpass_sw_resets[] = {
	LPASS_MEM_SW_RESET,
	EXYNOS8890_LPASS_I2S_SW_RESET,
	LPASS_DMA_SW_RESET,
};

static const struct exynos_lpass_variant exynos8890_lpass_variant = {
	.ca5_intr_mask	= LPASS_INTR_SFR,
	.cpu_intr_mask	= LPASS_INTR_SFR | LPASS_INTR_DMA | LPASS_INTR_I2S,
	.sw_resets	= exynos8890_lpass_sw_resets,
	.num_sw_resets	= ARRAY_SIZE(exynos8890_lpass_sw_resets),
	.sysmmu_offset	= 0xe0000,
};

/*
 * The System MMU between the bus masters of the audio subsystem (the PL330)
 * and the memory is not in bypass when the kernel starts: its control
 * register reads 0x3 on the Galaxy S7 edge. Nothing here builds page tables
 * for it, so switch it off, which lets the transactions pass untranslated.
 * This is repeated on every enable, after the resets: the register cannot be
 * expected to keep its value across a power cycle of the audio domain.
 */
static int exynos_lpass_sysmmu_bypass(struct exynos_lpass *lpass)
{
	u32 ctrl;

	if (!lpass->sysmmu)
		return 0;

	ctrl = readl(lpass->sysmmu + SYSMMU_CTRL);
	if (ctrl == SYSMMU_CTRL_DISABLE)
		return 0;

	writel(SYSMMU_CTRL_DISABLE, lpass->sysmmu + SYSMMU_CTRL);
	if (readl(lpass->sysmmu + SYSMMU_CTRL) != SYSMMU_CTRL_DISABLE) {
		dev_err(lpass->dev, "System MMU does not go into bypass\n");
		return -EIO;
	}

	dev_info(lpass->dev, "System MMU put into bypass (control was %#x)\n",
		 ctrl);

	return 0;
}

static void exynos_lpass_core_sw_reset(struct exynos_lpass *lpass, int mask)
{
	unsigned int val = 0;

	regmap_read(lpass->top, SFR_LPASS_CORE_SW_RESET, &val);

	val &= ~mask;
	regmap_write(lpass->top, SFR_LPASS_CORE_SW_RESET, val);

	usleep_range(100, 150);

	val |= mask;
	regmap_write(lpass->top, SFR_LPASS_CORE_SW_RESET, val);
}

static void exynos_lpass_disable(struct exynos_lpass *lpass)
{
	/* Mask any unmasked IP interrupt sources */
	regmap_write(lpass->top, SFR_LPASS_INTR_CPU_MASK, 0);
	regmap_write(lpass->top, SFR_LPASS_INTR_CA5_MASK, 0);

	clk_disable_unprepare(lpass->smmu_aclk);
	clk_disable_unprepare(lpass->smmu_pclk);
	clk_disable_unprepare(lpass->sfr0_clk);
}

static int exynos_lpass_enable(struct exynos_lpass *lpass)
{
	const struct exynos_lpass_variant *variant = lpass->variant;
	unsigned int i;
	int ret;

	clk_prepare_enable(lpass->sfr0_clk);
	clk_prepare_enable(lpass->smmu_pclk);
	clk_prepare_enable(lpass->smmu_aclk);

	/* Unmask the interrupt sources in use */
	regmap_write(lpass->top, SFR_LPASS_INTR_CA5_MASK,
		     variant->ca5_intr_mask);

	regmap_write(lpass->top, SFR_LPASS_INTR_CPU_MASK,
		     variant->cpu_intr_mask);

	for (i = 0; i < variant->num_sw_resets; i++)
		exynos_lpass_core_sw_reset(lpass, variant->sw_resets[i]);

	ret = exynos_lpass_sysmmu_bypass(lpass);
	if (ret)
		exynos_lpass_disable(lpass);

	return ret;
}

static const struct regmap_config exynos_lpass_reg_conf = {
	.reg_bits	= 32,
	.reg_stride	= 4,
	.val_bits	= 32,
	.max_register	= 0xfc,
};

static void exynos_lpass_disable_lpass(void *data)
{
	struct platform_device *pdev = data;
	struct exynos_lpass *lpass = platform_get_drvdata(pdev);

	pm_runtime_disable(&pdev->dev);
	if (!pm_runtime_status_suspended(&pdev->dev))
		exynos_lpass_disable(lpass);
}

static int exynos_lpass_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos_lpass *lpass;
	void __iomem *base_top;
	int ret;

	lpass = devm_kzalloc(dev, sizeof(*lpass), GFP_KERNEL);
	if (!lpass)
		return -ENOMEM;

	lpass->variant = device_get_match_data(dev);
	if (!lpass->variant)
		return -ENODEV;

	base_top = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(base_top))
		return PTR_ERR(base_top);

	lpass->sfr0_clk = devm_clk_get(dev, "sfr0_ctrl");
	if (IS_ERR(lpass->sfr0_clk))
		return PTR_ERR(lpass->sfr0_clk);

	lpass->dev = dev;

	if (lpass->variant->sysmmu_offset) {
		struct resource *res;

		lpass->smmu_aclk = devm_clk_get_optional(dev, "smmu_aclk");
		if (IS_ERR(lpass->smmu_aclk))
			return PTR_ERR(lpass->smmu_aclk);

		lpass->smmu_pclk = devm_clk_get_optional(dev, "smmu_pclk");
		if (IS_ERR(lpass->smmu_pclk))
			return PTR_ERR(lpass->smmu_pclk);

		/*
		 * The System MMU sits at a fixed distance from the Top block,
		 * which is used when the device tree does not list its register
		 * block as the third region.
		 */
		res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
		if (res) {
			lpass->sysmmu = devm_ioremap_resource(dev, res);
			if (IS_ERR(lpass->sysmmu))
				return PTR_ERR(lpass->sysmmu);
		} else {
			res = platform_get_resource(pdev, IORESOURCE_MEM, 0);
			lpass->sysmmu = devm_ioremap(dev, res->start +
						     lpass->variant->sysmmu_offset,
						     SYSMMU_SIZE);
			if (!lpass->sysmmu)
				return -ENOMEM;
		}
	}

	lpass->top = devm_regmap_init_mmio(dev, base_top,
					   &exynos_lpass_reg_conf);
	if (IS_ERR(lpass->top)) {
		dev_err(dev, "LPASS top regmap initialization failed\n");
		return PTR_ERR(lpass->top);
	}

	platform_set_drvdata(pdev, lpass);
	pm_runtime_set_active(dev);
	pm_runtime_enable(dev);

	ret = exynos_lpass_enable(lpass);
	if (ret) {
		pm_runtime_disable(dev);
		pm_runtime_set_suspended(dev);
		return ret;
	}

	ret = devm_add_action_or_reset(dev, exynos_lpass_disable_lpass, pdev);
	if (ret)
		return ret;

	return devm_of_platform_populate(dev);
}

static int __maybe_unused exynos_lpass_suspend(struct device *dev)
{
	struct exynos_lpass *lpass = dev_get_drvdata(dev);

	exynos_lpass_disable(lpass);

	return 0;
}

static int __maybe_unused exynos_lpass_resume(struct device *dev)
{
	struct exynos_lpass *lpass = dev_get_drvdata(dev);

	return exynos_lpass_enable(lpass);
}

static const struct dev_pm_ops lpass_pm_ops = {
	SET_RUNTIME_PM_OPS(exynos_lpass_suspend, exynos_lpass_resume, NULL)
	SET_LATE_SYSTEM_SLEEP_PM_OPS(pm_runtime_force_suspend,
				     pm_runtime_force_resume)
};

static const struct of_device_id exynos_lpass_of_match[] = {
	{
		.compatible = "samsung,exynos5433-lpass",
		.data = &exynos5433_lpass_variant,
	}, {
		.compatible = "samsung,exynos8890-lpass",
		.data = &exynos8890_lpass_variant,
	},
	{ },
};
MODULE_DEVICE_TABLE(of, exynos_lpass_of_match);

static struct platform_driver exynos_lpass_driver = {
	.driver	= {
		.name		= "exynos-lpass",
		.pm		= &lpass_pm_ops,
		.of_match_table	= exynos_lpass_of_match,
	},
	.probe	= exynos_lpass_probe,
};
module_platform_driver(exynos_lpass_driver);

MODULE_DESCRIPTION("Samsung Low Power Audio Subsystem driver");
MODULE_LICENSE("GPL v2");
