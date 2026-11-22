// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * Samsung S6E3HF4 WQHD AMOLED command mode panel with DSC, as found in the
 * Samsung Galaxy S7 edge (SM-G935F).
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>
#include <linux/string.h>

#include <video/mipi_display.h>

#include <drm/display/drm_dsc.h>
#include <drm/display/drm_dsc_helper.h>
#include <drm/drm_mipi_dsi.h>
#include <drm/drm_modes.h>
#include <drm/drm_panel.h>
#include <drm/drm_probe_helper.h>

#define S6E3HF4_ELVSS			0xb5
#define S6E3HF4_ELVSS_LEN		23

struct s6e3hf4 {
	struct drm_panel panel;
	struct mipi_dsi_device *dsi;
	struct drm_dsc_config dsc;
	struct regulator *vdd3;
	struct regulator *vci;
	struct gpio_desc *reset_gpio;
	struct gpio_desc *enable_gpio;
	/*
	 * The boot loader left the panel powered and showing a picture. The
	 * supplies and the two lines are kept as they are until the first
	 * enable(), which sends the panel to sleep and resets it.
	 */
	bool boot_on;
	bool elvss_shown;
};

static inline struct s6e3hf4 *to_s6e3hf4(struct drm_panel *panel)
{
	return container_of(panel, struct s6e3hf4, panel);
}

#define s6e3hf4_key_on_f0(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0x5a, 0x5a)
#define s6e3hf4_key_off_f0(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xf0, 0xa5, 0xa5)
#define s6e3hf4_key_on_fc(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0x5a, 0x5a)
#define s6e3hf4_key_off_fc(ctx) \
	mipi_dsi_dcs_write_seq_multi(ctx, 0xfc, 0xa5, 0xa5)

/* I/O supply, panel enable line, analog supply: 10 ms after each step. */
static int s6e3hf4_power_on(struct s6e3hf4 *ctx)
{
	int ret;

	ret = regulator_enable(ctx->vdd3);
	if (ret)
		return ret;
	usleep_range(10000, 11000);

	gpiod_set_value_cansleep(ctx->enable_gpio, 1);
	usleep_range(10000, 11000);

	ret = regulator_enable(ctx->vci);
	if (ret) {
		gpiod_set_value_cansleep(ctx->enable_gpio, 0);
		regulator_disable(ctx->vdd3);
		return ret;
	}
	usleep_range(10000, 11000);

	return 0;
}

/* The reverse order, 5 ms after each step. */
static void s6e3hf4_power_off(struct s6e3hf4 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);

	regulator_disable(ctx->vci);
	usleep_range(5000, 6000);

	gpiod_set_value_cansleep(ctx->enable_gpio, 0);
	usleep_range(5000, 6000);

	regulator_disable(ctx->vdd3);
	usleep_range(5000, 6000);
}

static void s6e3hf4_reset(struct s6e3hf4 *ctx)
{
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 1);
	usleep_range(5000, 6000);
	gpiod_set_value_cansleep(ctx->reset_gpio, 0);
	usleep_range(10000, 11000);
}

static int s6e3hf4_init(struct s6e3hf4 *ctx)
{
	struct mipi_dsi_multi_context dsi = { .dsi = ctx->dsi };
	struct drm_dsc_picture_parameter_set pps;

	mipi_dsi_msleep(&dsi, 5);

	s6e3hf4_key_on_f0(&dsi);
	/* scaler update timing */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xb0, 0x0a);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf2, 0x0d, 0x2a);

	s6e3hf4_key_on_f0(&dsi);
	s6e3hf4_key_on_fc(&dsi);
	mipi_dsi_compression_mode_multi(&dsi, true);
	drm_dsc_pps_payload_pack(&pps, &ctx->dsc);
	mipi_dsi_picture_parameter_set_multi(&dsi, &pps);
	/* no scaling: the panel is driven at its native resolution */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xba, 0x01);

	mipi_dsi_dcs_exit_sleep_mode_multi(&dsi);
	mipi_dsi_msleep(&dsi, 120);

	s6e3hf4_key_on_f0(&dsi);
	s6e3hf4_key_on_fc(&dsi);
	/* tearing effect on; the vendor sequence has no parameter byte */
	mipi_dsi_dcs_write_seq_multi(&dsi, MIPI_DCS_SET_TEAR_ON);
	/* error flag output */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xed, 0x44);
	/* tearing effect start position */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xb9, 0x01, 0x09, 0xff, 0x00, 0x09);
	s6e3hf4_key_off_fc(&dsi);
	s6e3hf4_key_off_f0(&dsi);

	return dsi.accum_err;
}

/*
 * Bytes 4 to 23 of the ELVSS setting are per panel and are written back
 * unchanged, so they are only taken when two reads agree. A panel answers
 * with a single byte unless a longer answer has been allowed, which the
 * vendor driver does before every read.
 */
static int s6e3hf4_read_elvss(struct s6e3hf4 *ctx, u8 *elvss)
{
	u8 buf[2][S6E3HF4_ELVSS_LEN];
	int i, ret;

	for (i = 0; i < 2; i++) {
		ret = mipi_dsi_set_maximum_return_packet_size(ctx->dsi,
							      S6E3HF4_ELVSS_LEN);
		if (ret < 0)
			return ret;
		ret = mipi_dsi_dcs_read(ctx->dsi, S6E3HF4_ELVSS, buf[i],
					S6E3HF4_ELVSS_LEN);
		if (ret < 0)
			return ret;
		if (ret != S6E3HF4_ELVSS_LEN)
			return -ENODATA;
	}
	if (memcmp(buf[0], buf[1], S6E3HF4_ELVSS_LEN))
		return -EIO;

	if (!ctx->elvss_shown) {
		dev_info(ctx->panel.dev, "ELVSS setting of the panel: %*ph\n",
			 S6E3HF4_ELVSS_LEN, buf[0]);
		ctx->elvss_shown = true;
	}
	memcpy(elvss, buf[0], S6E3HF4_ELVSS_LEN);

	return 0;
}

/*
 * The only brightness setting which needs no gamma interpolation from the
 * calibration data of the panel: the reference gamma, which the vendor
 * tables call 420 nit, with the current limiter on.
 */
static int s6e3hf4_set_brightness(struct s6e3hf4 *ctx)
{
	struct mipi_dsi_multi_context dsi = { .dsi = ctx->dsi };
	u8 elvss[1 + S6E3HF4_ELVSS_LEN] = { S6E3HF4_ELVSS };
	int ret;

	s6e3hf4_key_on_f0(&dsi);
	s6e3hf4_key_on_fc(&dsi);
	if (dsi.accum_err)
		return dsi.accum_err;

	/* If the setting of the panel cannot be read, leave ELVSS alone. */
	ret = s6e3hf4_read_elvss(ctx, &elvss[1]);
	if (ret)
		dev_warn(ctx->panel.dev,
			 "cannot read the ELVSS setting (%d), not changing it\n",
			 ret);

	/* gamma */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xca,
				     0x01, 0x00, 0x01, 0x00, 0x01, 0x00,
				     0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
				     0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
				     0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
				     0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
				     0x80, 0x80, 0x80, 0x00, 0x00);
	/* AID (AMOLED impulse dimming) */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xb1, 0x00, 0x0c);
	if (!ret) {
		elvss[1] = 0x19;	/* 25 degrees Celsius */
		elvss[2] = 0xbc;
		elvss[3] = 0x0a;
		mipi_dsi_dcs_write_buffer_multi(&dsi, elvss, sizeof(elvss));
	}
	/* VINT */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf4, 0xbb, 0x1e);
	/* gamma update */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf7, 0x03);
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xf7, 0x00);
	/* automatic current limit: 15 % */
	mipi_dsi_dcs_write_seq_multi(&dsi, 0xb4, 0x50, 0x7f, 0x27, 0x12);
	mipi_dsi_dcs_write_seq_multi(&dsi, MIPI_DCS_WRITE_POWER_SAVE, 0x02);

	s6e3hf4_key_off_fc(&dsi);
	s6e3hf4_key_off_f0(&dsi);

	return dsi.accum_err;
}

/* Display off and sleep in; the panel needs 120 ms to get there. */
static int s6e3hf4_sleep_in(struct s6e3hf4 *ctx)
{
	struct mipi_dsi_multi_context dsi = { .dsi = ctx->dsi };

	mipi_dsi_dcs_set_display_off_multi(&dsi);
	mipi_dsi_dcs_enter_sleep_mode_multi(&dsi);
	mipi_dsi_msleep(&dsi, 120);

	return dsi.accum_err;
}

static int s6e3hf4_prepare(struct drm_panel *panel)
{
	struct s6e3hf4 *ctx = to_s6e3hf4(panel);
	int ret;

	/* Still running from the boot loader: enable() restarts it. */
	if (ctx->boot_on)
		return 0;

	/* The state power-off leaves: in reset, enable line low. */
	ret = gpiod_direction_output(ctx->reset_gpio, 1);
	if (ret)
		return ret;
	ret = gpiod_direction_output(ctx->enable_gpio, 0);
	if (ret)
		return ret;

	ret = s6e3hf4_power_on(ctx);
	if (ret)
		return ret;

	s6e3hf4_reset(ctx);

	return 0;
}

/*
 * The DSI host is up only now, so all commands are sent from here. The
 * display controller is waiting for the tearing effect signal and sends
 * its first frame once the initialisation has turned that signal on.
 */
static int s6e3hf4_enable(struct drm_panel *panel)
{
	struct s6e3hf4 *ctx = to_s6e3hf4(panel);
	struct mipi_dsi_multi_context dsi = { .dsi = ctx->dsi };
	int ret;

	if (ctx->boot_on) {
		/*
		 * The panel still shows the picture of the boot loader, in a
		 * state which cannot be read back. The DSI host has restarted
		 * its side by now: put the panel to sleep and reset it, with
		 * the supplies left on, and initialise it like after power-on.
		 * A panel which does not take the two commands is reset all
		 * the same.
		 */
		ctx->boot_on = false;
		ret = s6e3hf4_sleep_in(ctx);
		if (ret)
			dev_warn(panel->dev,
				 "the running panel did not take the sleep commands: %d\n",
				 ret);
		s6e3hf4_reset(ctx);
	}

	ret = s6e3hf4_init(ctx);
	if (ret)
		return ret;

	ret = s6e3hf4_set_brightness(ctx);
	if (ret)
		return ret;

	/* Two frame periods, so that the panel has a frame to show. */
	mipi_dsi_msleep(&dsi, 34);
	mipi_dsi_dcs_set_display_on_multi(&dsi);

	return dsi.accum_err;
}

static int s6e3hf4_disable(struct drm_panel *panel)
{
	struct s6e3hf4 *ctx = to_s6e3hf4(panel);

	/* In case enable() never ran for a panel the boot loader left on. */
	ctx->boot_on = false;

	return s6e3hf4_sleep_in(ctx);
}

static int s6e3hf4_unprepare(struct drm_panel *panel)
{
	struct s6e3hf4 *ctx = to_s6e3hf4(panel);

	ctx->boot_on = false;
	s6e3hf4_power_off(ctx);

	return 0;
}

static const struct drm_display_mode s6e3hf4_mode = {
	.clock = (1440 + 2 + 2 + 2) * (2560 + 3 + 1 + 15) * 60 / 1000,
	.hdisplay = 1440,
	.hsync_start = 1440 + 2,
	.hsync_end = 1440 + 2 + 2,
	.htotal = 1440 + 2 + 2 + 2,
	.vdisplay = 2560,
	.vsync_start = 2560 + 3,
	.vsync_end = 2560 + 3 + 1,
	.vtotal = 2560 + 3 + 1 + 15,
	.width_mm = 68,
	.height_mm = 122,
};

static int s6e3hf4_get_modes(struct drm_panel *panel,
			     struct drm_connector *connector)
{
	return drm_connector_helper_get_modes_fixed(connector, &s6e3hf4_mode);
}

static const struct drm_panel_funcs s6e3hf4_funcs = {
	.prepare = s6e3hf4_prepare,
	.enable = s6e3hf4_enable,
	.disable = s6e3hf4_disable,
	.unprepare = s6e3hf4_unprepare,
	.get_modes = s6e3hf4_get_modes,
};

/* DSC 1.1, 8 bits per component, 8 bits per pixel, four 360x64 slices. */
static int s6e3hf4_init_dsc(struct s6e3hf4 *ctx)
{
	struct drm_dsc_config *dsc = &ctx->dsc;
	int ret;

	dsc->dsc_version_major = 1;
	dsc->dsc_version_minor = 1;
	dsc->bits_per_component = 8;
	dsc->bits_per_pixel = 8 << 4;
	dsc->pic_width = s6e3hf4_mode.hdisplay;
	dsc->pic_height = s6e3hf4_mode.vdisplay;
	dsc->slice_count = 4;
	dsc->slice_width = dsc->pic_width / dsc->slice_count;
	dsc->slice_height = 64;
	dsc->block_pred_enable = true;
	dsc->convert_rgb = true;

	drm_dsc_set_const_params(dsc);
	drm_dsc_set_rc_buf_thresh(dsc);
	ret = drm_dsc_setup_rc_params(dsc, DRM_DSC_1_1_PRE_SCR);
	if (ret)
		return ret;
	dsc->initial_scale_value = drm_dsc_initial_scale_value(dsc);
	dsc->line_buf_depth = dsc->bits_per_component + 1;

	return drm_dsc_compute_rc_parameters(dsc);
}

/*
 * Only a running panel has both supplies and the enable line on and the
 * reset line released: powering it off leaves the reset line asserted.
 */
static bool s6e3hf4_is_on(struct s6e3hf4 *ctx)
{
	return regulator_is_enabled(ctx->vdd3) > 0 &&
	       regulator_is_enabled(ctx->vci) > 0 &&
	       gpiod_get_value_cansleep(ctx->enable_gpio) == 1 &&
	       gpiod_get_value_cansleep(ctx->reset_gpio) == 0;
}

static void s6e3hf4_release_supplies(void *data)
{
	struct s6e3hf4 *ctx = data;

	/*
	 * The panel was left on by the boot loader and never enabled by us,
	 * so it cannot be sent to sleep here. Only drop the references taken
	 * in probe(); the supplies stay on for as long as the boot loader's
	 * frame buffer holds them.
	 */
	if (ctx->boot_on) {
		regulator_disable(ctx->vci);
		regulator_disable(ctx->vdd3);
	}
}

static int s6e3hf4_probe(struct mipi_dsi_device *dsi)
{
	struct device *dev = &dsi->dev;
	struct s6e3hf4 *ctx;
	int ret;

	ctx = devm_drm_panel_alloc(dev, struct s6e3hf4, panel, &s6e3hf4_funcs,
				   DRM_MODE_CONNECTOR_DSI);
	if (IS_ERR(ctx))
		return PTR_ERR(ctx);

	ctx->dsi = dsi;
	mipi_dsi_set_drvdata(dsi, ctx);

	ctx->vdd3 = devm_regulator_get(dev, "vdd3");
	if (IS_ERR(ctx->vdd3))
		return dev_err_probe(dev, PTR_ERR(ctx->vdd3),
				     "failed to get the vdd3 supply\n");

	ctx->vci = devm_regulator_get(dev, "vci");
	if (IS_ERR(ctx->vci))
		return dev_err_probe(dev, PTR_ERR(ctx->vci),
				     "failed to get the vci supply\n");

	ctx->reset_gpio = devm_gpiod_get(dev, "reset", GPIOD_ASIS);
	if (IS_ERR(ctx->reset_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->reset_gpio),
				     "failed to get the reset GPIO\n");

	ctx->enable_gpio = devm_gpiod_get(dev, "enable", GPIOD_ASIS);
	if (IS_ERR(ctx->enable_gpio))
		return dev_err_probe(dev, PTR_ERR(ctx->enable_gpio),
				     "failed to get the enable GPIO\n");

	if (s6e3hf4_is_on(ctx)) {
		/* Keep the supplies on when the boot loader's users go away. */
		ret = regulator_enable(ctx->vdd3);
		if (ret)
			return ret;
		ret = regulator_enable(ctx->vci);
		if (ret) {
			regulator_disable(ctx->vdd3);
			return ret;
		}
		/* Take over the two lines at the levels they have. */
		ret = gpiod_direction_output(ctx->reset_gpio, 0);
		if (!ret)
			ret = gpiod_direction_output(ctx->enable_gpio, 1);
		if (ret) {
			regulator_disable(ctx->vci);
			regulator_disable(ctx->vdd3);
			return ret;
		}
		ctx->boot_on = true;
		dev_info(dev, "the boot loader left the panel on, it is restarted when it is first enabled\n");
	}

	ret = devm_add_action_or_reset(dev, s6e3hf4_release_supplies, ctx);
	if (ret)
		return ret;

	ret = s6e3hf4_init_dsc(ctx);
	if (ret)
		return dev_err_probe(dev, ret, "invalid DSC configuration\n");

	dsi->lanes = 4;
	dsi->format = MIPI_DSI_FMT_RGB888;
	dsi->mode_flags = MIPI_DSI_CLOCK_NON_CONTINUOUS;
	dsi->dsc = &ctx->dsc;

	drm_panel_add(&ctx->panel);

	ret = mipi_dsi_attach(dsi);
	if (ret) {
		drm_panel_remove(&ctx->panel);
		return dev_err_probe(dev, ret, "failed to attach to the DSI host\n");
	}

	return 0;
}

static void s6e3hf4_remove(struct mipi_dsi_device *dsi)
{
	struct s6e3hf4 *ctx = mipi_dsi_get_drvdata(dsi);

	mipi_dsi_detach(dsi);
	drm_panel_remove(&ctx->panel);
}

static const struct of_device_id s6e3hf4_of_match[] = {
	{ .compatible = "samsung,s6e3hf4" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, s6e3hf4_of_match);

static struct mipi_dsi_driver s6e3hf4_driver = {
	.probe = s6e3hf4_probe,
	.remove = s6e3hf4_remove,
	.driver = {
		.name = "panel-samsung-s6e3hf4",
		.of_match_table = s6e3hf4_of_match,
	},
};
module_mipi_dsi_driver(s6e3hf4_driver);

MODULE_AUTHOR("Wilson Ying <wilson@exynos-theseus.org>");
MODULE_DESCRIPTION("Samsung S6E3HF4 AMOLED panel driver");
MODULE_LICENSE("GPL");
