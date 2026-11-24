// SPDX-License-Identifier: GPL-2.0
/*
 * PCIe host controller driver for the Samsung Exynos 8890
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * The root complex is a Synopsys DesignWare core with a Samsung wrapper
 * ("ELBI" registers), a Samsung PHY (analog block plus a PCS block) and one
 * isolation bit in the PMU. The PHY is programmed from this driver because
 * its bring-up interleaves PHY, PCS and ELBI reset writes.
 *
 * Gen1, one lane, INTx only. No ASPM L1 substates, no system sleep support.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/mfd/syscon.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/pci.h>
#include <linux/pinctrl/consumer.h>
#include <linux/platform_device.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>

#include "pcie-designware.h"

/* ELBI: Samsung wrapper around the DesignWare core */
#define ELBI_IRQ_PULSE			0x000
#define ELBI_IRQ_PULSE_INTA		BIT(0)
#define ELBI_IRQ_PULSE_INTB		BIT(2)
#define ELBI_IRQ_PULSE_INTC		BIT(4)
#define ELBI_IRQ_PULSE_INTD		BIT(6)
#define ELBI_IRQ_PULSE_LINK_DOWN	BIT(30)
#define ELBI_IRQ_LEVEL			0x004
#define ELBI_IRQ_SPECIAL		0x008
#define ELBI_IRQ_EN_PULSE		0x00c
#define ELBI_IRQ_EN_LEVEL		0x010
#define ELBI_IRQ_EN_SPECIAL		0x014
#define ELBI_SW_WAKE			0x018
#define ELBI_SW_WAKE_BUS_EN		BIT(1)
#define ELBI_APP_LTSSM_ENABLE		0x02c
#define ELBI_L1_BUG_FIX_ENABLE		0x038
#define ELBI_RDLH_LINKUP		0x074
#define ELBI_RDLH_LINKUP_LTSSM		GENMASK(4, 0)
#define ELBI_LTSSM_L0_FIRST		0x0d
#define ELBI_LTSSM_L0_LAST		0x14
#define ELBI_APP_REQ_EXIT_L1_MODE	0x0f4
#define ELBI_EXIT_L1_MODE_HW		BIT(0)
#define ELBI_L1_REQ_NAK_CONTROL_MASTER	BIT(4)
#define ELBI_LINKDOWN_RST_CTRL_SEL	0x1b8
#define ELBI_LINKDOWN_RST_MANUAL	BIT(1)
#define ELBI_SOFT_CORE_RESET		0x1d0
#define ELBI_STATE_HISTORY_CHECK	0x274
#define ELBI_HISTORY_BUFFER_ENABLE	BIT(0)
#define ELBI_PCS_GLOBAL_RESET		0x288
#define ELBI_PHY_PCS_PMA_RESET		0x28c
#define ELBI_MAC_CMN_RESET		0x290
#define ELBI_QCH_SEL			0x2c8
#define ELBI_QCH_SEL_CLOCK_GATING	GENMASK(1, 0)
#define ELBI_QCH_SEL_CLOCK_NOT_GATING	0x3

/* PHY: 8-bit registers, one per 32-bit word */
#define PHY_REG(n)			((n) * 4)
#define PHY_CMN_FIRST			0x00
#define PHY_CMN_POWER			0x15
#define PHY_CMN_POWER_DOWN		GENMASK(6, 3)
#define PHY_TRSV_FIRST			0x30
#define PHY_TRSV_POWER0			0x4e
#define PHY_TRSV_POWER0_DOWN		0xff
#define PHY_TRSV_POWER1			0x4f
#define PHY_TRSV_POWER1_DOWN		0x3f
#define PHY_TRSV_TX_AMPLITUDE		0x5c
#define PHY_TRSV_TX_AMPLITUDE_VAL	0x14

/* PCS */
#define PCS_L1SS_TIMEOUT		0x00c
#define PCS_L1SS_TIMEOUT_PRGM		BIT(4)
#define PCS_RX_ELECIDLE			0x0ec
#define PCS_RX_ELECIDLE_IGNORE		BIT(3)
#define PCS_TX_LATENCY			0x0f8
#define PCS_TX_LATENCY_VAL		0x70

/* The slice of the FSYS1 system register block that belongs to one port */
#define SYSREG_CTRL0			0x0
#define SYSREG_CTRL0_BIT1		BIT(1)
#define SYSREG_CTRL1			0xc
#define SYSREG_CTRL1_BIT1		BIT(1)
#define SYSREG_CTRL1_FIELD_3_2		GENMASK(3, 2)
#define SYSREG_CTRL1_FIELD_7_4		GENMASK(7, 4)

/* PMU: PHY isolation, one register per port */
#define PMU_PCIE_PHY_CONTROL_EN		BIT(0)

/* DesignWare port logic: frequency of the auxiliary clock, in MHz */
#define DBI_AUX_CLK_FREQ		0xb40
#define DBI_AUX_CLK_FREQ_26MHZ		26

/* 26 MHz reference clock, 2.5 GT/s */
static const u8 exynos8890_pcie_phy_cmn[] = {
	0x01, 0x0f, 0xa6, 0x31, 0x90, 0x62, 0x20, 0x00, 0x00, 0xa7, 0x0a,
	0x37, 0x20, 0x08, 0xef, 0xfc, 0x96, 0x14, 0x00, 0x10, 0x60, 0x01,
	0x00, 0x00, 0x04, 0x10,
};

static const u8 exynos8890_pcie_phy_trsv[] = {
	0x31, 0xf4, 0xf4, 0x80, 0x25, 0x40, 0xd8, 0x03, 0x35, 0x55, 0x4c,
	0xc3, 0x10, 0x54, 0x70, 0xc5, 0x00, 0x2f, 0x38, 0xa4, 0x00, 0x3b,
	0x30, 0x9a, 0x64, 0x00, 0x1f, 0x83, 0x1b, 0x01, 0xe0, 0x00, 0x00,
	0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x1d, 0x00,
};

static const char * const exynos8890_pcie_bus_clks[] = {
	"pclk", "dbi", "slv", "mstr", "ahb2axi", "pcs", "phy",
};

/* Outputs of the PHY and the muxes in the CMU that select them */
static const char * const exynos8890_pcie_phy_clks[] = {
	"ref", "tx", "rx",
};

#define EXYNOS8890_PCIE_NUM_BUS_CLKS	ARRAY_SIZE(exynos8890_pcie_bus_clks)
#define EXYNOS8890_PCIE_NUM_PHY_CLKS	ARRAY_SIZE(exynos8890_pcie_phy_clks)

struct exynos8890_pcie {
	struct dw_pcie pci;
	void __iomem *phy_base;
	void __iomem *pcs_base;
	void __iomem *sysreg_base;
	struct regmap *pmu;
	unsigned int pmu_offset;
	struct gpio_desc *perst;
	struct regulator *vpcie;
	struct clk_bulk_data bus_clks[EXYNOS8890_PCIE_NUM_BUS_CLKS];
	struct clk *phy_mux[EXYNOS8890_PCIE_NUM_PHY_CLKS];
	struct clk *phy_src[EXYNOS8890_PCIE_NUM_PHY_CLKS];
	struct clk *osc;
	int irq;
};

#define to_exynos8890_pcie(x)	dev_get_drvdata((x)->dev)

static void exynos8890_pcie_elbi_update(struct exynos8890_pcie *ep, u32 reg,
					u32 clear, u32 set)
{
	void __iomem *addr = ep->pci.elbi_base + reg;

	writel((readl(addr) & ~clear) | set, addr);
}

static void exynos8890_pcie_phy_writeb(struct exynos8890_pcie *ep,
				       unsigned int reg, u8 val)
{
	writel(val, ep->phy_base + PHY_REG(reg));
}

/* Each reset is written 1, 0, 1 with at least 10 us in between */
static void exynos8890_pcie_pulse_reset(struct exynos8890_pcie *ep, u32 reg)
{
	void __iomem *addr = ep->pci.elbi_base + reg;

	writel(1, addr);
	fsleep(10);
	writel(0, addr);
	fsleep(10);
	writel(1, addr);
	fsleep(10);
}

static void exynos8890_pcie_phy_power(struct exynos8890_pcie *ep, bool on)
{
	void __iomem *addr = ep->phy_base + PHY_REG(PHY_CMN_POWER);
	u32 val = readl(addr);

	if (on) {
		writel(val & ~PHY_CMN_POWER_DOWN, addr);
		exynos8890_pcie_phy_writeb(ep, PHY_TRSV_POWER0, 0);
		exynos8890_pcie_phy_writeb(ep, PHY_TRSV_POWER1, 0);
	} else {
		writel(val | PHY_CMN_POWER_DOWN, addr);
		exynos8890_pcie_phy_writeb(ep, PHY_TRSV_POWER0,
					   PHY_TRSV_POWER0_DOWN);
		exynos8890_pcie_phy_writeb(ep, PHY_TRSV_POWER1,
					   PHY_TRSV_POWER1_DOWN);
	}
}

static void exynos8890_pcie_phy_config(struct exynos8890_pcie *ep)
{
	unsigned int i;
	u32 val;

	val = readl(ep->sysreg_base + SYSREG_CTRL0);
	writel(val & ~SYSREG_CTRL0_BIT1, ep->sysreg_base + SYSREG_CTRL0);

	val = readl(ep->sysreg_base + SYSREG_CTRL1);
	val &= ~(SYSREG_CTRL1_FIELD_7_4 | SYSREG_CTRL1_FIELD_3_2 |
		 SYSREG_CTRL1_BIT1);
	val |= FIELD_PREP(SYSREG_CTRL1_FIELD_3_2, 0x3);
	writel(val, ep->sysreg_base + SYSREG_CTRL1);

	exynos8890_pcie_pulse_reset(ep, ELBI_PCS_GLOBAL_RESET);

	for (i = 0; i < ARRAY_SIZE(exynos8890_pcie_phy_cmn); i++)
		exynos8890_pcie_phy_writeb(ep, PHY_CMN_FIRST + i,
					   exynos8890_pcie_phy_cmn[i]);

	for (i = 0; i < ARRAY_SIZE(exynos8890_pcie_phy_trsv); i++)
		exynos8890_pcie_phy_writeb(ep, PHY_TRSV_FIRST + i,
					   exynos8890_pcie_phy_trsv[i]);

	exynos8890_pcie_phy_writeb(ep, PHY_TRSV_TX_AMPLITUDE,
				   PHY_TRSV_TX_AMPLITUDE_VAL);

	writel(PCS_TX_LATENCY_VAL, ep->pcs_base + PCS_TX_LATENCY);

	val = readl(ep->pcs_base + PCS_L1SS_TIMEOUT);
	writel(val | PCS_L1SS_TIMEOUT_PRGM, ep->pcs_base + PCS_L1SS_TIMEOUT);

	exynos8890_pcie_pulse_reset(ep, ELBI_MAC_CMN_RESET);
	exynos8890_pcie_pulse_reset(ep, ELBI_PHY_PCS_PMA_RESET);
}

/*
 * The CMU muxes run from the oscillator while the PHY is down and from the
 * PHY outputs once the PHY has been configured.
 */
static int exynos8890_pcie_phy_clk_select(struct exynos8890_pcie *ep, bool phy)
{
	unsigned int i;
	int ret;

	for (i = 0; i < EXYNOS8890_PCIE_NUM_PHY_CLKS; i++) {
		ret = clk_set_parent(ep->phy_mux[i],
				     phy ? ep->phy_src[i] : ep->osc);
		if (ret) {
			dev_err(ep->pci.dev, "failed to switch the %s clock: %d\n",
				exynos8890_pcie_phy_clks[i], ret);
			return ret;
		}
	}

	return 0;
}

static void exynos8890_pcie_rx_elecidle_ignore(struct exynos8890_pcie *ep,
					       bool ignore)
{
	void __iomem *addr = ep->pcs_base + PCS_RX_ELECIDLE;
	u32 val = readl(addr);

	if (ignore)
		val |= PCS_RX_ELECIDLE_IGNORE;
	else
		val &= ~PCS_RX_ELECIDLE_IGNORE;
	writel(val, addr);
}

static irqreturn_t exynos8890_pcie_irq_handler(int irq, void *arg)
{
	struct exynos8890_pcie *ep = arg;
	void __iomem *elbi = ep->pci.elbi_base;
	u32 val;

	val = readl(elbi + ELBI_IRQ_PULSE);
	writel(val, elbi + ELBI_IRQ_PULSE);
	if (val & ELBI_IRQ_PULSE_LINK_DOWN)
		dev_err_ratelimited(ep->pci.dev, "link down, LTSSM %#x\n",
				    readl(elbi + ELBI_RDLH_LINKUP));

	val = readl(elbi + ELBI_IRQ_LEVEL);
	writel(val, elbi + ELBI_IRQ_LEVEL);

	val = readl(elbi + ELBI_IRQ_SPECIAL);
	writel(val, elbi + ELBI_IRQ_SPECIAL);

	return IRQ_HANDLED;
}

static void exynos8890_pcie_power_off(struct exynos8890_pcie *ep)
{
	struct dw_pcie *pci = &ep->pci;
	void __iomem *elbi = pci->elbi_base;

	free_irq(ep->irq, ep);

	exynos8890_pcie_elbi_update(ep, ELBI_IRQ_EN_PULSE,
				    ELBI_IRQ_PULSE_LINK_DOWN, 0);
	exynos8890_pcie_elbi_update(ep, ELBI_STATE_HISTORY_CHECK,
				    ELBI_HISTORY_BUFFER_ENABLE, 0);

	gpiod_set_value_cansleep(ep->perst, 1);
	writel(0, elbi + ELBI_APP_LTSSM_ENABLE);

	exynos8890_pcie_phy_power(ep, false);
	exynos8890_pcie_phy_clk_select(ep, false);
	regmap_update_bits(ep->pmu, ep->pmu_offset, PMU_PCIE_PHY_CONTROL_EN, 0);
	clk_bulk_disable_unprepare(EXYNOS8890_PCIE_NUM_BUS_CLKS, ep->bus_clks);

	pinctrl_pm_select_sleep_state(pci->dev);
	regulator_disable(ep->vpcie);
}

static int exynos8890_pcie_host_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos8890_pcie *ep = to_exynos8890_pcie(pci);
	void __iomem *elbi = pci->elbi_base;
	struct device *dev = pci->dev;
	int ret;

	/* Power for the device; the regulator carries the power-up delay */
	ret = regulator_enable(ep->vpcie);
	if (ret)
		return ret;

	pinctrl_pm_select_default_state(dev);

	ret = clk_bulk_prepare_enable(EXYNOS8890_PCIE_NUM_BUS_CLKS,
				      ep->bus_clks);
	if (ret)
		goto err_regulator;

	ret = request_irq(ep->irq, exynos8890_pcie_irq_handler, IRQF_SHARED,
			  "exynos8890-pcie", ep);
	if (ret) {
		dev_err(dev, "failed to request the interrupt: %d\n", ret);
		goto err_clk;
	}

	writel(ELBI_IRQ_PULSE_INTA | ELBI_IRQ_PULSE_INTB |
	       ELBI_IRQ_PULSE_INTC | ELBI_IRQ_PULSE_INTD,
	       elbi + ELBI_IRQ_EN_PULSE);
	writel(0, elbi + ELBI_IRQ_EN_LEVEL);
	writel(0, elbi + ELBI_IRQ_EN_SPECIAL);

	regmap_update_bits(ep->pmu, ep->pmu_offset, PMU_PCIE_PHY_CONTROL_EN,
			   PMU_PCIE_PHY_CONTROL_EN);
	exynos8890_pcie_phy_power(ep, true);

	exynos8890_pcie_elbi_update(ep, ELBI_STATE_HISTORY_CHECK, 0,
				    ELBI_HISTORY_BUFFER_ENABLE);

	/* Keep the DBI usable while the receiver sees electrical idle */
	exynos8890_pcie_rx_elecidle_ignore(ep, true);

	writel(0, elbi + ELBI_SOFT_CORE_RESET);
	fsleep(20);
	writel(1, elbi + ELBI_SOFT_CORE_RESET);

	gpiod_set_value_cansleep(ep->perst, 0);
	usleep_range(18000, 20000);

	exynos8890_pcie_elbi_update(ep, ELBI_APP_REQ_EXIT_L1_MODE, 0,
				    ELBI_EXIT_L1_MODE_HW |
				    ELBI_L1_REQ_NAK_CONTROL_MASTER);
	writel(ELBI_LINKDOWN_RST_MANUAL, elbi + ELBI_LINKDOWN_RST_CTRL_SEL);
	exynos8890_pcie_elbi_update(ep, ELBI_QCH_SEL, ELBI_QCH_SEL_CLOCK_GATING,
				    ELBI_QCH_SEL_CLOCK_NOT_GATING);

	exynos8890_pcie_phy_config(ep);
	ret = exynos8890_pcie_phy_clk_select(ep, true);
	if (ret)
		goto err_power_off;

	exynos8890_pcie_elbi_update(ep, ELBI_SW_WAKE, ELBI_SW_WAKE_BUS_EN, 0);
	writel(1, elbi + ELBI_L1_BUG_FIX_ENABLE);

	return 0;

err_power_off:
	exynos8890_pcie_power_off(ep);
	return ret;
err_clk:
	clk_bulk_disable_unprepare(EXYNOS8890_PCIE_NUM_BUS_CLKS, ep->bus_clks);
err_regulator:
	pinctrl_pm_select_sleep_state(dev);
	regulator_disable(ep->vpcie);
	return ret;
}

static void exynos8890_pcie_host_deinit(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);

	/* The last state of the link, for a link that never came up */
	dev_dbg(pci->dev, "LTSSM %#x at power-off\n",
		readl(pci->elbi_base + ELBI_RDLH_LINKUP));

	exynos8890_pcie_power_off(to_exynos8890_pcie(pci));
}

static bool exynos8890_pcie_link_up(struct dw_pcie *pci)
{
	u32 ltssm = FIELD_GET(ELBI_RDLH_LINKUP_LTSSM,
			      readl(pci->elbi_base + ELBI_RDLH_LINKUP));

	return ltssm >= ELBI_LTSSM_L0_FIRST && ltssm <= ELBI_LTSSM_L0_LAST;
}

/* INTx only: do not set up the MSI controller of the DesignWare core */
static int exynos8890_pcie_msi_init(struct dw_pcie_rp *pp)
{
	return 0;
}

static void exynos8890_pcie_host_post_init(struct dw_pcie_rp *pp)
{
	struct dw_pcie *pci = to_dw_pcie_from_pp(pp);
	struct exynos8890_pcie *ep = to_exynos8890_pcie(pci);
	void __iomem *elbi = pci->elbi_base;

	if (!exynos8890_pcie_link_up(pci))
		return;

	writel(readl(elbi + ELBI_IRQ_PULSE), elbi + ELBI_IRQ_PULSE);
	exynos8890_pcie_elbi_update(ep, ELBI_IRQ_EN_PULSE, 0,
				    ELBI_IRQ_PULSE_LINK_DOWN);
}

static const struct dw_pcie_host_ops exynos8890_pcie_host_ops = {
	.init = exynos8890_pcie_host_init,
	.deinit = exynos8890_pcie_host_deinit,
	.msi_init = exynos8890_pcie_msi_init,
	.post_init = exynos8890_pcie_host_post_init,
};

static int exynos8890_pcie_start_link(struct dw_pcie *pci)
{
	struct exynos8890_pcie *ep = to_exynos8890_pcie(pci);

	dw_pcie_writel_dbi(pci, DBI_AUX_CLK_FREQ, DBI_AUX_CLK_FREQ_26MHZ);

	exynos8890_pcie_rx_elecidle_ignore(ep, false);
	writel(1, pci->elbi_base + ELBI_APP_LTSSM_ENABLE);

	return 0;
}

static const struct dw_pcie_ops exynos8890_pcie_dw_ops = {
	.link_up = exynos8890_pcie_link_up,
	.start_link = exynos8890_pcie_start_link,
};

static int exynos8890_pcie_get_clocks(struct exynos8890_pcie *ep)
{
	struct device *dev = ep->pci.dev;
	char name[16];
	unsigned int i;
	int ret;

	for (i = 0; i < EXYNOS8890_PCIE_NUM_BUS_CLKS; i++)
		ep->bus_clks[i].id = exynos8890_pcie_bus_clks[i];
	ret = devm_clk_bulk_get(dev, EXYNOS8890_PCIE_NUM_BUS_CLKS,
				ep->bus_clks);
	if (ret)
		return ret;

	for (i = 0; i < EXYNOS8890_PCIE_NUM_PHY_CLKS; i++) {
		ep->phy_mux[i] = devm_clk_get(dev, exynos8890_pcie_phy_clks[i]);
		if (IS_ERR(ep->phy_mux[i]))
			return PTR_ERR(ep->phy_mux[i]);

		snprintf(name, sizeof(name), "%s-src",
			 exynos8890_pcie_phy_clks[i]);
		ep->phy_src[i] = devm_clk_get(dev, name);
		if (IS_ERR(ep->phy_src[i]))
			return PTR_ERR(ep->phy_src[i]);
	}

	ep->osc = devm_clk_get(dev, "osc");

	return PTR_ERR_OR_ZERO(ep->osc);
}

static int exynos8890_pcie_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct exynos8890_pcie *ep;
	int ret;

	ep = devm_kzalloc(dev, sizeof(*ep), GFP_KERNEL);
	if (!ep)
		return -ENOMEM;

	ep->pci.dev = dev;
	ep->pci.ops = &exynos8890_pcie_dw_ops;
	ep->pci.pp.ops = &exynos8890_pcie_host_ops;

	ep->phy_base = devm_platform_ioremap_resource_byname(pdev, "phy");
	if (IS_ERR(ep->phy_base))
		return PTR_ERR(ep->phy_base);

	ep->pcs_base = devm_platform_ioremap_resource_byname(pdev, "pcs");
	if (IS_ERR(ep->pcs_base))
		return PTR_ERR(ep->pcs_base);

	ep->sysreg_base = devm_platform_ioremap_resource_byname(pdev, "sysreg");
	if (IS_ERR(ep->sysreg_base))
		return PTR_ERR(ep->sysreg_base);

	ep->pmu = syscon_regmap_lookup_by_phandle_args(dev->of_node,
						       "samsung,pmu-syscon", 1,
						       &ep->pmu_offset);
	if (IS_ERR(ep->pmu))
		return dev_err_probe(dev, PTR_ERR(ep->pmu),
				     "failed to get the PMU regmap\n");

	ret = exynos8890_pcie_get_clocks(ep);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the clocks\n");

	/* Keep the device in reset until the host is initialized */
	ep->perst = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(ep->perst))
		return dev_err_probe(dev, PTR_ERR(ep->perst),
				     "failed to get the PERST# GPIO\n");

	ep->vpcie = devm_regulator_get(dev, "vpcie");
	if (IS_ERR(ep->vpcie))
		return dev_err_probe(dev, PTR_ERR(ep->vpcie),
				     "failed to get the vpcie supply\n");

	ep->irq = platform_get_irq(pdev, 0);
	if (ep->irq < 0)
		return ep->irq;

	platform_set_drvdata(pdev, ep);

	return dw_pcie_host_init(&ep->pci.pp);
}

static void exynos8890_pcie_remove(struct platform_device *pdev)
{
	struct exynos8890_pcie *ep = platform_get_drvdata(pdev);

	dw_pcie_host_deinit(&ep->pci.pp);
}

static const struct of_device_id exynos8890_pcie_of_match[] = {
	{ .compatible = "samsung,exynos8890-pcie" },
	{ }
};
MODULE_DEVICE_TABLE(of, exynos8890_pcie_of_match);

static struct platform_driver exynos8890_pcie_driver = {
	.probe = exynos8890_pcie_probe,
	.remove = exynos8890_pcie_remove,
	.driver = {
		.name = "exynos8890-pcie",
		.of_match_table = exynos8890_pcie_of_match,
	},
};
module_platform_driver(exynos8890_pcie_driver);

MODULE_DESCRIPTION("Samsung Exynos 8890 PCIe host controller driver");
MODULE_LICENSE("GPL");
