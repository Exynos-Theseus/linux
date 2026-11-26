// SPDX-License-Identifier: GPL-2.0
/*
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * DECON display controller of the Samsung Exynos 8890.
 *
 * This DECON blends up to eight windows. A window has no buffer address of
 * its own: it is connected to one of the IDMA channels, which are separate
 * blocks. The blended picture can go through two DSC encoders before it
 * reaches the display interface.
 *
 * Supported so far: one window on IDMA channel G1, without blending, to a
 * MIPI DSI command mode panel which triggers every frame with its tearing
 * effect signal, uncompressed or with both DSC encoders.
 *
 * The controller keeps sending a frame on every pulse of that signal, also
 * when nothing has changed: a console draws straight into the buffer on
 * screen, and the frames keep the vblank count going. An update is written
 * to double-buffered registers while such a frame may be on its way, and
 * the hardware takes it over at the start of the next frame. Its event is
 * sent once the hardware reports it taken over, which is when nothing reads
 * the buffer of the previous update any more.
 */

#include <linux/clk.h>
#include <linux/component.h>
#include <linux/dma-mapping.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/platform_device.h>
#include <linux/pm_runtime.h>
#include <linux/spinlock.h>
#include <linux/units.h>

#include <drm/display/drm_dsc.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_framebuffer.h>
#include <drm/drm_vblank.h>

#include "exynos_drm_crtc.h"
#include "exynos_drm_drv.h"
#include "exynos_drm_fb.h"
#include "exynos_drm_plane.h"
#include "regs-decon8890.h"

#define DECON8890_WIN		0

enum {
	DECON8890_CLK_PCLK,
	DECON8890_CLK_ECLK,
	DECON8890_CLK_VCLK,
};

static const char * const decon8890_clks[] = {
	[DECON8890_CLK_PCLK] = "pclk",
	[DECON8890_CLK_ECLK] = "eclk",
	[DECON8890_CLK_VCLK] = "vclk",
};

/*
 * The display interface sends two pixels in every cycle of the video clock.
 * In command mode a TE pulse of the panel starts a frame, and a pulse which
 * comes while the previous frame is still on its way starts nothing. A video
 * clock too slow to send a frame within one refresh period of the panel
 * therefore halves the frame rate: at the 26 MHz the boot loader of the
 * Galaxy S7 edge leaves behind, the 480 x 2560 pixels of a compressed frame
 * take 23.6 ms and the panel gets 30 frames per second.
 *
 * These are the rates of the vendor kernel for the configurations which have
 * been seen on hardware. At 42 MHz that frame takes 14.6 ms.
 */
struct decon8890_vclk_rate {
	u16 hdisplay;
	u16 vdisplay;
	bool dsc;
	unsigned long rate;
};

static const struct decon8890_vclk_rate decon8890_vclk_rates[] = {
	{ 1440, 2560, true, 42 * HZ_PER_MHZ },
};

/* The settings of an IDMA channel besides the address of the buffer */
struct decon8890_idma_cfg {
	u32 in_con;
	u32 src_offset;
	u32 src_size;
	u32 img_size;
	u32 scaled_size;
	u32 pixel_num;
};

struct decon8890 {
	struct device *dev;
	struct drm_device *drm_dev;
	void *dma_priv;
	struct exynos_drm_crtc *crtc;
	struct exynos_drm_plane plane;
	struct exynos_drm_plane_config config;
	void __iomem *regs;
	void __iomem *idma;
	struct clk_bulk_data clks[ARRAY_SIZE(decon8890_clks)];
	/* The PLL the video clock can run from, and what selects it. */
	struct clk *pll;
	struct clk *pll_mux;
	int irq_frame_done;
	int irq_vstatus;
	int irq_fifo;
	bool idma_ready;
	/* IDMA_IN_CON after the reset, without the fields set per update */
	u32 idma_in_con;
	/* what the IDMA channel has last been set up with */
	struct decon8890_idma_cfg idma_cfg;
	/* A frame has been requested since the last reset. */
	bool started;
	/* Orders the request of an update and its event with the interrupt. */
	spinlock_t lock;
	/* The frame which has started last has been counted as a vblank. */
	bool frame_counted;
};

/*
 * The IDMA names its image formats like DRM does, from the most significant
 * bit of a little-endian word down: the frame buffer of the boot loader is
 * DRM_FORMAT_ARGB8888 and uses format 0, the one format seen on hardware so
 * far. By the same naming format 1 is DRM_FORMAT_ABGR8888, red and blue
 * swapped, which is the byte order of Android's RGBA_8888. The window copies
 * without blending, so the alpha byte is ignored and each X format is the
 * same thing as its A format.
 */
static const u32 decon8890_formats[] = {
	DRM_FORMAT_XRGB8888,
	DRM_FORMAT_ARGB8888,
	DRM_FORMAT_XBGR8888,
	DRM_FORMAT_ABGR8888,
};

static u32 decon8890_img_format(u32 fourcc)
{
	switch (fourcc) {
	case DRM_FORMAT_XBGR8888:
	case DRM_FORMAT_ABGR8888:
		return IDMA_IMG_FORMAT_ABGR8888;
	default:
		return IDMA_IMG_FORMAT_ARGB8888;
	}
}

static void decon8890_rmw(void __iomem *reg, u32 mask, u32 val)
{
	writel((readl(reg) & ~mask) | (val & mask), reg);
}

static void decon8890_cfg(struct decon8890 *ctx, u32 offset, u32 mask, u32 val)
{
	decon8890_rmw(ctx->regs + offset, mask, val);
}

static void decon8890_cfg_dsc(struct decon8890 *ctx,
			      const struct drm_dsc_config *dsc)
{
	/* Each encoder compresses two slices, half of the picture. */
	u32 width = dsc->pic_width / 2;
	u32 comp;
	int enc;

	/* The vendor driver sets up encoder 1 first. */
	for (enc = 1; enc >= 0; enc--) {
		u32 base = DECON_DSC(enc);

		decon8890_cfg(ctx, base + DSC_CONTROL0,
			      DSC_CONTROL0_MASK,
			      DSC_CONTROL0_FLATNESS_DET_TH(2) |
			      DSC_CONTROL0_DSC_CG_EN |
			      DSC_CONTROL0_DUAL_SLICE_EN);
		decon8890_cfg(ctx, base + DSC_PPS(0), GENMASK(31, 24),
			      (dsc->dsc_version_major << 28) |
			      (dsc->dsc_version_minor << 24));
		decon8890_cfg(ctx, base + DSC_PPS(16),
			      GENMASK(25, 16), dsc->initial_xmit_delay << 16);
		decon8890_cfg(ctx, base + DSC_PPS(20),
			      GENMASK(23, 16), dsc->initial_scale_value << 16);
		decon8890_cfg(ctx, base + DSC_PPS(24), GENMASK(4, 0),
			      dsc->first_line_bpg_offset);
		decon8890_cfg(ctx, base + DSC_PPS(32),
			      GENMASK(31, 16), dsc->initial_offset << 16);

		decon8890_cfg(ctx, base + DSC_IN_PIXEL_COUNT, ~0,
			      width * dsc->pic_height);
		/*
		 * The vendor driver copies the size of frame FIFO 0 here
		 * before it has set that size. Do the same.
		 */
		comp = readl(ctx->regs + DECON_FRAME_FIFO_SIZE_CONTROL_1(0));
		writel(comp, ctx->regs + base + DSC_COMP_PIXEL_COUNT);

		decon8890_cfg(ctx, base + DSC_PPS(4), GENMASK(15, 0),
			      dsc->pic_height);
		decon8890_cfg(ctx, base + DSC_PPS(8), ~0,
			      (width << 16) | dsc->slice_height);
		decon8890_cfg(ctx, base + DSC_PPS(12), ~0,
			      (dsc->slice_width << 16) | dsc->slice_chunk_size);
		decon8890_cfg(ctx, base + DSC_PPS(16), GENMASK(15, 0),
			      dsc->initial_dec_delay);
		decon8890_cfg(ctx, base + DSC_PPS(20), GENMASK(15, 0),
			      dsc->scale_increment_interval);
		decon8890_cfg(ctx, base + DSC_PPS(24), GENMASK(31, 16),
			      dsc->scale_decrement_interval << 16);
		decon8890_cfg(ctx, base + DSC_PPS(28), ~0,
			      (dsc->nfl_bpg_offset << 16) |
			      dsc->slice_bpg_offset);
		decon8890_cfg(ctx, base + DSC_PPS(32), GENMASK(15, 0),
			      dsc->final_offset);
	}
}

/* The steps of the vendor initialisation which do not start anything. */
static void decon8890_cfg_all(struct decon8890 *ctx)
{
	const struct drm_display_mode *m = &ctx->crtc->base.state->adjusted_mode;
	const struct drm_dsc_config *dsc = ctx->crtc->dsc;
	u32 width = m->hdisplay;
	u32 fifos = 1;
	int i;

	decon8890_cfg(ctx, DECON_CLOCK_CONTROL_0,
		      CLOCK_CONTROL_0_F_MASK, ~0);
	decon8890_cfg(ctx, DECON_VCLK_DIVIDER_CONTROL, ~0,
		      CLK_DIVIDER_BYPASS);
	decon8890_cfg(ctx, DECON_ECLK_DIVIDER_CONTROL, ~0,
		      CLK_DIVIDER_BYPASS);
	decon8890_cfg(ctx, DECON_SRAM_SHARE_ENABLE,
		      SRAM_SHARE_ENABLE_DSC_F | SRAM_SHARE_ENABLE_F, 0);
	decon8890_cfg(ctx, DECON_GLOBAL_CONTROL,
		      GLOBAL_CONTROL_OPERATION_MODE_I80, ~0);
	decon8890_cfg(ctx, DECON_BLENDER_BG_IMAGE_SIZE_0,
		      DECON_SIZE_MASK, DECON_SIZE(m->hdisplay, m->vdisplay));
	decon8890_cfg(ctx, DECON_BLENDER_BG_IMAGE_SIZE_1, ~0,
		      m->hdisplay * m->vdisplay);
	/* on an underrun only hold the clock; RGB order */
	decon8890_cfg(ctx, DECON_DISPIF0_DISPIF1_CONTROL,
		      DISPIF_CONTROL_UNDERRUN_SCHEME_MASK |
		      DISPIF_CONTROL_OUT_RGB_ORDER_MASK, 0);

	decon8890_cfg(ctx, DECON_DISPIF0_TIMING_CONTROL(0), ~0,
		      ((m->vtotal - m->vsync_end) << 16) |
		      (m->vsync_start - m->vdisplay));
	decon8890_cfg(ctx, DECON_DISPIF0_TIMING_CONTROL(1), ~0,
		      m->vsync_end - m->vsync_start);
	decon8890_cfg(ctx, DECON_DISPIF0_TIMING_CONTROL(2), ~0,
		      ((m->htotal - m->hsync_end) << 16) |
		      (m->hsync_start - m->hdisplay));
	decon8890_cfg(ctx, DECON_DISPIF0_TIMING_CONTROL(3), ~0,
		      m->hsync_end - m->hsync_start);

	if (dsc) {
		decon8890_cfg(ctx, DECON_DATA_PATH_CONTROL,
			      DATA_PATH_CONTROL_MASK,
			      DATA_PATH_DSC_ENC01_FF01_DISPIF0);
		decon8890_cfg_dsc(ctx, dsc);
		/* The compressed line counted in pixels of three bytes. */
		width = dsc->slice_chunk_size * dsc->slice_count / 3;
		fifos = 2;
	} else {
		decon8890_cfg(ctx, DECON_DATA_PATH_CONTROL,
			      DATA_PATH_CONTROL_MASK,
			      DATA_PATH_NOCOMP_FF0_DISPIF0);
	}

	decon8890_cfg(ctx, DECON_SPLITTER_CONTROL_0, ~0, 0);
	decon8890_cfg(ctx, DECON_SPLITTER_SIZE_CONTROL_0, ~0,
		      DECON_SIZE(width, m->vdisplay));
	decon8890_cfg(ctx, DECON_SPLITTER_SIZE_CONTROL_1, ~0,
		      width * m->vdisplay);
	for (i = 0; i < fifos; i++) {
		decon8890_cfg(ctx, DECON_FRAME_FIFO_SIZE_CONTROL_0(i),
			      ~0, DECON_SIZE(width / fifos, m->vdisplay));
		decon8890_cfg(ctx, DECON_FRAME_FIFO_SIZE_CONTROL_1(i),
			      ~0, width / fifos * m->vdisplay);
	}
	decon8890_cfg(ctx, DECON_DISPIF0_SIZE_CONTROL_0, ~0,
		      DECON_SIZE(width, m->vdisplay));
	decon8890_cfg(ctx, DECON_DISPIF0_SIZE_CONTROL_1, ~0,
		      width * m->vdisplay);

	decon8890_cfg(ctx, DECON_DISPIF0_DISPIF1_CONTROL,
		      DISPIF_CONTROL_FREE_RUN_EN, ~0);
	/* The tearing effect signal of the panel starts every frame. */
	decon8890_cfg(ctx, DECON_HW_SW_TRIG_CONTROL,
		      HW_SW_TRIG_CONTROL_HW_TRIG_EN, ~0);
}

static void decon8890_mask_trigger(struct decon8890 *ctx, bool mask)
{
	decon8890_rmw(ctx->regs + DECON_HW_SW_TRIG_CONTROL,
		      HW_SW_TRIG_CONTROL_HW_TRIG_MASK, mask ? ~0 : 0);
}

static int decon8890_reset(struct decon8890 *ctx)
{
	u32 val;
	int ret;

	writel(GLOBAL_CONTROL_SRESET, ctx->regs + DECON_GLOBAL_CONTROL);
	ret = readl_poll_timeout(ctx->regs + DECON_GLOBAL_CONTROL, val,
				 !(val & GLOBAL_CONTROL_SRESET), 10, 20000);
	if (ret)
		dev_err(ctx->dev, "reset timed out\n");

	return ret;
}

static void decon8890_idma_init(struct decon8890 *ctx)
{
	u32 val;

	writel(readl(ctx->idma + IDMA_ENABLE) | IDMA_ENABLE_SRESET,
	       ctx->idma + IDMA_ENABLE);
	if (readl_poll_timeout(ctx->idma + IDMA_ENABLE, val,
			       !(val & IDMA_ENABLE_SRESET), 10, 1000000))
		dev_err(ctx->dev, "IDMA reset timed out\n");

	decon8890_rmw(ctx->idma + IDMA_ENABLE, IDMA_ENABLE_RT_PATH_EN, ~0);
	/* The interrupts of the channel are not used. */
	decon8890_rmw(ctx->idma + IDMA_IRQ,
		      IDMA_IRQ_MASK_ALL | IDMA_IRQ_ENABLE, IDMA_IRQ_MASK_ALL);
	writel(0x44444444, ctx->idma + IDMA_QOS_LUT07_00);
	writel(0x44444444, ctx->idma + IDMA_QOS_LUT15_08);
	writel(0x3f, ctx->idma + IDMA_DYNAMIC_GATING_ENABLE);
	writel(IDMA_OUT_CON_FRAME_ALPHA(0xff), ctx->idma + IDMA_OUT_CON);
	writel(IDMA_RATIO_1_1, ctx->idma + IDMA_H_RATIO);
	writel(IDMA_RATIO_1_1, ctx->idma + IDMA_V_RATIO);

	ctx->idma_in_con = readl(ctx->idma + IDMA_IN_CON) &
			   ~(IDMA_IN_CON_IMG_FORMAT_MASK |
			     IDMA_IN_CON_ROTATION_MASK |
			     IDMA_IN_CON_IN_IC_MAX_MASK | IDMA_IN_CON_AFBC_EN |
			     IDMA_IN_CON_CHROMINANCE_STRIDE_EN |
			     IDMA_IN_CON_BLOCKING_FEATURE_EN);
	ctx->idma_ready = true;
}

static void decon8890_idma_stop(struct decon8890 *ctx)
{
	u32 val;

	if (readl_poll_timeout(ctx->idma + IDMA_ENABLE, val,
			       !(val & IDMA_ENABLE_OP_STATUS), 10, 1000000))
		dev_err(ctx->dev, "IDMA is still busy\n");

	writel(readl(ctx->idma + IDMA_IRQ) | IDMA_IRQ_MASK_ALL,
	       ctx->idma + IDMA_IRQ);
	writel(readl(ctx->idma + IDMA_ENABLE) | IDMA_ENABLE_SRESET,
	       ctx->idma + IDMA_ENABLE);
	if (readl_poll_timeout(ctx->idma + IDMA_ENABLE, val,
			       !(val & IDMA_ENABLE_SRESET), 10, 1000000))
		dev_err(ctx->dev, "IDMA reset timed out\n");

	ctx->idma_ready = false;
}

/* The update written so far is taken over at the start of the next frame. */
static void decon8890_request_update(struct decon8890 *ctx)
{
	decon8890_rmw(ctx->regs + DECON_SHADOW_REG_UPDATE_REQ,
		      SHADOW_REG_UPDATE_REQ_WIN(DECON8890_WIN), ~0);
	decon8890_rmw(ctx->regs + DECON_GLOBAL_CONTROL,
		      GLOBAL_CONTROL_DECON_EN | GLOBAL_CONTROL_DECON_EN_F, ~0);
	decon8890_rmw(ctx->regs + DECON_SHADOW_REG_UPDATE_REQ,
		      SHADOW_REG_UPDATE_REQ_GLOBAL, ~0);
}

/* Let the next TE pulse start a frame. */
static void decon8890_run(struct decon8890 *ctx)
{
	u32 val;

	if (readl_poll_timeout(ctx->regs + DECON_GLOBAL_CONTROL, val,
			       val & GLOBAL_CONTROL_RUN_STATUS, 10, 20000))
		dev_warn(ctx->dev, "did not start\n");

	ctx->started = true;
	decon8890_mask_trigger(ctx, false);
}

/* Take over the pending update and let the next TE pulse start a frame. */
static void decon8890_start(struct decon8890 *ctx)
{
	decon8890_request_update(ctx);
	decon8890_run(ctx);
}

/*
 * Whether the hardware has taken over the last update: the controller has
 * latched its registers, and the IDMA channel the address of the buffer.
 * Both happen at the start of a frame, and a frame only starts once the one
 * before it has been sent, so from then on nothing reads the buffer of the
 * update before.
 */
static bool decon8890_update_taken(struct decon8890 *ctx)
{
	if (readl(ctx->regs + DECON_SHADOW_REG_UPDATE_REQ))
		return false;

	return !ctx->idma_ready ||
	       !(readl(ctx->idma + IDMA_PINGPONG_UPDATE) &
		 IDMA_PINGPONG_UPDATE_ADDR);
}

/*
 * Until the first plane update the window shows black without reading a
 * frame buffer, so that the panel has a frame before it is switched on.
 */
static void decon8890_start_black(struct decon8890 *ctx)
{
	const struct drm_display_mode *m = &ctx->crtc->base.state->adjusted_mode;
	unsigned int win = DECON8890_WIN;

	writel(WIN_CONTROL_ALPHA1(0xff) | WIN_CONTROL_ALPHA0(0xff) |
	       WIN_CONTROL_CHMAP(DECON_CHMAP_IDMA_G1) | WIN_CONTROL_FUNC_COPY |
	       WIN_CONTROL_MAPCOLOR_EN | WIN_CONTROL_EN,
	       ctx->regs + DECON_WIN_CONTROL(win));
	writel(0, ctx->regs + DECON_WIN_START_POSITION(win));
	writel(DECON_POSITION(m->hdisplay - 1, m->vdisplay - 1),
	       ctx->regs + DECON_WIN_END_POSITION(win));
	writel(0, ctx->regs + DECON_WIN_START_TIME_CONTROL(win));
	writel(m->hdisplay * m->vdisplay,
	       ctx->regs + DECON_WIN_PIXEL_COUNT(win));
	writel(0, ctx->regs + DECON_WIN_COLORMAP(win));

	decon8890_start(ctx);
}

/*
 * Let the frame which is on its way to the panel finish. With the trigger
 * masked no other one starts.
 */
static void decon8890_wait_frame_end(struct decon8890 *ctx)
{
	u32 val;

	if (readl_poll_timeout(ctx->regs + DECON_DISPIF_LINE_COUNT, val,
			       !(val & DISPIF_LINE_COUNT_DISPIF0_MASK),
			       100, 50000))
		dev_warn_ratelimited(ctx->dev, "the frame did not finish\n");
}

/*
 * The stop sequence of the vendor kernel. @idma: the IDMA channel has been
 * in use and is stopped and reset as well.
 */
static void decon8890_stop(struct decon8890 *ctx, bool idma)
{
	u32 val;

	decon8890_mask_trigger(ctx, true);
	decon8890_wait_frame_end(ctx);

	decon8890_rmw(ctx->regs + DECON_GLOBAL_CONTROL,
		      GLOBAL_CONTROL_DECON_EN | GLOBAL_CONTROL_DECON_EN_F, 0);
	decon8890_rmw(ctx->regs + DECON_SHADOW_REG_UPDATE_REQ,
		      SHADOW_REG_UPDATE_REQ_GLOBAL, ~0);
	if (readl_poll_timeout(ctx->regs + DECON_GLOBAL_CONTROL, val,
			       !(val & GLOBAL_CONTROL_RUN_STATUS), 10, 20000))
		dev_warn(ctx->dev, "did not stop\n");

	decon8890_reset(ctx);
	writel(~0, ctx->regs + DECON_INTERRUPT_PENDING);
	ctx->started = false;

	if (idma)
		decon8890_idma_stop(ctx);
}

/*
 * Only while the controller is stopped: the PLL changes its rate and the
 * video clock its source. The vendor kernel sets the same rate every time it
 * has enabled the clocks.
 */
static void decon8890_set_vclk(struct decon8890 *ctx)
{
	const struct drm_display_mode *m = &ctx->crtc->base.state->adjusted_mode;
	struct clk *vclk = ctx->clks[DECON8890_CLK_VCLK].clk;
	unsigned long rate = 0;
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(decon8890_vclk_rates); i++) {
		const struct decon8890_vclk_rate *r = &decon8890_vclk_rates[i];

		if (r->hdisplay == m->hdisplay && r->vdisplay == m->vdisplay &&
		    r->dsc == !!ctx->crtc->dsc)
			rate = r->rate;
	}

	if (!rate || !ctx->pll || !ctx->pll_mux || clk_get_rate(vclk) == rate)
		return;

	/* The PLL first: nothing runs from it until it is selected. */
	ret = clk_set_rate(ctx->pll, rate);
	if (!ret)
		ret = clk_set_parent(ctx->pll_mux, ctx->pll);
	if (ret || clk_get_rate(vclk) != rate)
		dev_warn(ctx->dev,
			 "the video clock runs at %lu Hz instead of %lu Hz (%d)\n",
			 clk_get_rate(vclk), rate, ret);
	else
		dev_dbg(ctx->dev, "video clock set to %lu Hz\n", rate);
}

static void decon8890_atomic_enable(struct exynos_drm_crtc *crtc)
{
	struct decon8890 *ctx = crtc->ctx;
	bool taken_over = false;
	u32 irqs;
	int ret;

	ret = pm_runtime_resume_and_get(ctx->dev);
	if (ret < 0) {
		dev_err(ctx->dev, "failed to enable the clocks: %d\n", ret);
		return;
	}

	if (readl(ctx->regs + DECON_GLOBAL_CONTROL) &
	    GLOBAL_CONTROL_RUN_STATUS) {
		/*
		 * The boot loader left the controller scanning out its own
		 * buffer, with settings of its own, to a panel which is
		 * restarted further down this enable sequence. Stop it like
		 * at the end of a session, the IDMA channel included.
		 */
		dev_info(ctx->dev,
			 "the boot loader left the controller running, restarting it\n");
		decon8890_stop(ctx, true);
		taken_over = true;
	}

	/* Nothing is sent now. Like the vendor kernel: the clocks, a reset. */
	decon8890_set_vclk(ctx);
	decon8890_reset(ctx);

	decon8890_cfg_all(ctx);
	writel(readl(ctx->regs + DECON_GLOBAL_CONTROL) &
	       ~(GLOBAL_CONTROL_DECON_EN | GLOBAL_CONTROL_DECON_EN_F),
	       ctx->regs + DECON_GLOBAL_CONTROL);
	decon8890_mask_trigger(ctx, true);
	writel(~0, ctx->regs + DECON_INTERRUPT_PENDING);
	/*
	 * A panel which is still in the boot loader's state gets no frame:
	 * the DSI link is taken down next. The first plane update starts the
	 * controller in that case.
	 */
	if (!taken_over)
		decon8890_start_black(ctx);

	irqs = INTERRUPT_INT_EN | INTERRUPT_FIFO_LEVEL | INTERRUPT_FRAME_DONE;
	/* the start of a frame, as in the vendor driver */
	if (ctx->irq_vstatus)
		irqs |= INTERRUPT_DISPIF_VSTATUS | INTERRUPT_DISPIF_VSTATUS_VSA;
	ctx->frame_counted = false;
	writel(~0, ctx->regs + DECON_INTERRUPT_PENDING);
	writel(irqs, ctx->regs + DECON_INTERRUPT_ENABLE);
	enable_irq(ctx->irq_frame_done);
	if (ctx->irq_vstatus)
		enable_irq(ctx->irq_vstatus);
	if (ctx->irq_fifo)
		enable_irq(ctx->irq_fifo);
}

static void decon8890_atomic_disable(struct exynos_drm_crtc *crtc)
{
	struct decon8890 *ctx = crtc->ctx;

	disable_irq(ctx->irq_frame_done);
	if (ctx->irq_vstatus)
		disable_irq(ctx->irq_vstatus);
	if (ctx->irq_fifo)
		disable_irq(ctx->irq_fifo);
	decon8890_rmw(ctx->regs + DECON_INTERRUPT_ENABLE, INTERRUPT_INT_EN, 0);

	decon8890_stop(ctx, ctx->idma_ready);

	pm_runtime_put_sync(ctx->dev);
}

static void decon8890_atomic_begin(struct exynos_drm_crtc *crtc)
{
	struct decon8890 *ctx = crtc->ctx;
	u32 val;

	/* The previous update must have been taken over by now. */
	if (ctx->started &&
	    readl_poll_timeout(ctx->regs + DECON_SHADOW_REG_UPDATE_REQ, val,
			       !val, 100, 300000))
		dev_warn(ctx->dev, "previous update is still pending: 0x%x\n",
			 val);

	/*
	 * No frame may start between the writes of this update. A frame which
	 * is on its way goes on with the registers it has started with, like
	 * in the vendor driver, which writes an update while the frame before
	 * is still being sent.
	 */
	decon8890_mask_trigger(ctx, true);
}

static void decon8890_update_plane(struct exynos_drm_crtc *crtc,
				   struct exynos_drm_plane *plane)
{
	struct exynos_drm_plane_state *state =
				to_exynos_plane_state(plane->base.state);
	struct decon8890 *ctx = crtc->ctx;
	struct drm_framebuffer *fb = state->base.fb;
	u32 img_format = decon8890_img_format(fb->format->format);
	unsigned int win = plane->index;
	struct decon8890_idma_cfg cfg;
	bool init = !ctx->idma_ready;
	u32 val;

	/*
	 * The address of the buffer is double-buffered: the channel takes a
	 * new one at the start of a frame and reads the old one until then.
	 * Whether its other settings are is not known. They are written only
	 * between frames, and only when they change, which they do not from
	 * one buffer of the same size and format to the next.
	 */
	if (init) {
		if (ctx->started)
			decon8890_wait_frame_end(ctx);
		decon8890_idma_init(ctx);
	}

	if (readl_poll_timeout(ctx->idma + IDMA_PINGPONG_UPDATE, val,
			       !(val & IDMA_PINGPONG_UPDATE_ADDR), 10, 17000))
		dev_warn(ctx->dev, "IDMA did not take the previous address\n");

	cfg.in_con = ctx->idma_in_con | IDMA_IN_CON_IMG_FORMAT(img_format) |
		     IDMA_IN_CON_IN_IC_MAX_DEFAULT;
	cfg.src_offset = DECON_POSITION(state->src.x, state->src.y);
	cfg.src_size = DECON_SIZE(fb->pitches[0] / fb->format->cpp[0],
				  fb->height);
	cfg.img_size = DECON_SIZE(state->src.w, state->src.h);
	cfg.scaled_size = DECON_SIZE(state->crtc.w, state->crtc.h);
	cfg.pixel_num = state->crtc.w * state->crtc.h;

	if (init || memcmp(&cfg, &ctx->idma_cfg, sizeof(cfg))) {
		if (ctx->started && !init)
			decon8890_wait_frame_end(ctx);

		writel(cfg.in_con, ctx->idma + IDMA_IN_CON);
		writel(cfg.src_offset, ctx->idma + IDMA_SRC_OFFSET);
		writel(cfg.src_size, ctx->idma + IDMA_SRC_SIZE);
		writel(cfg.img_size, ctx->idma + IDMA_IMG_SIZE);
		writel(0, ctx->idma + IDMA_YHPOSITION0);
		writel(0, ctx->idma + IDMA_YVPOSITION0);
		writel(0, ctx->idma + IDMA_CHPOSITION0);
		writel(0, ctx->idma + IDMA_CVPOSITION0);
		writel(cfg.scaled_size, ctx->idma + IDMA_SCALED_SIZE);
		writel(0, ctx->idma + IDMA_BASE_ADDR_CB);
		writel(cfg.pixel_num, ctx->idma + IDMA_SMART_IF_PIXEL_NUM);
		ctx->idma_cfg = cfg;
	}

	writel(lower_32_bits(exynos_drm_fb_dma_addr(fb, 0)),
	       ctx->idma + IDMA_BASE_ADDR_Y);
	writel(IDMA_PINGPONG_UPDATE_ADDR, ctx->idma + IDMA_PINGPONG_UPDATE);

	val = WIN_CONTROL_ALPHA1(0xff) | WIN_CONTROL_ALPHA0(0xff) |
	      WIN_CONTROL_CHMAP(DECON_CHMAP_IDMA_G1) | WIN_CONTROL_FUNC_COPY |
	      WIN_CONTROL_EN;
	writel(val, ctx->regs + DECON_WIN_CONTROL(win));
	writel(DECON_POSITION(state->crtc.x, state->crtc.y),
	       ctx->regs + DECON_WIN_START_POSITION(win));
	writel(DECON_POSITION(state->crtc.x + state->crtc.w - 1,
			      state->crtc.y + state->crtc.h - 1),
	       ctx->regs + DECON_WIN_END_POSITION(win));
	writel(0, ctx->regs + DECON_WIN_START_TIME_CONTROL(win));
	writel(state->crtc.w * state->crtc.h,
	       ctx->regs + DECON_WIN_PIXEL_COUNT(win));
}

static void decon8890_disable_plane(struct exynos_drm_crtc *crtc,
				    struct exynos_drm_plane *plane)
{
	struct decon8890 *ctx = crtc->ctx;

	decon8890_rmw(ctx->regs + DECON_WIN_CONTROL(plane->index),
		      WIN_CONTROL_EN, 0);
}

static void decon8890_atomic_flush(struct exynos_drm_crtc *crtc)
{
	struct decon8890 *ctx = crtc->ctx;
	unsigned long flags;

	/*
	 * The interrupt must not see the update as taken over before it has
	 * been requested and then send its event early.
	 */
	spin_lock_irqsave(&ctx->lock, flags);
	decon8890_request_update(ctx);
	exynos_crtc_handle_event(crtc);
	spin_unlock_irqrestore(&ctx->lock, flags);

	decon8890_run(ctx);
}

static int decon8890_atomic_check(struct exynos_drm_crtc *crtc,
				  struct drm_crtc_state *state)
{
	const struct drm_dsc_config *dsc = crtc->dsc;

	if (!state->enable)
		return 0;

	if (!crtc->i80_mode)
		return -EINVAL;

	/* With DSC, only two slices per encoder at 8 bits per pixel. */
	if (dsc && (dsc->slice_count != 4 || dsc->bits_per_pixel != 8 << 4 ||
		    dsc->pic_width != state->adjusted_mode.hdisplay ||
		    dsc->pic_height != state->adjusted_mode.vdisplay))
		return -EINVAL;

	return 0;
}

static int decon8890_enable_vblank(struct exynos_drm_crtc *crtc)
{
	return 0;
}

static void decon8890_disable_vblank(struct exynos_drm_crtc *crtc)
{
}

static const struct exynos_drm_crtc_ops decon8890_crtc_ops = {
	.atomic_enable = decon8890_atomic_enable,
	.atomic_disable = decon8890_atomic_disable,
	.enable_vblank = decon8890_enable_vblank,
	.disable_vblank = decon8890_disable_vblank,
	.atomic_check = decon8890_atomic_check,
	.atomic_begin = decon8890_atomic_begin,
	.update_plane = decon8890_update_plane,
	.disable_plane = decon8890_disable_plane,
	.atomic_flush = decon8890_atomic_flush,
};

static irqreturn_t decon8890_irq_handler(int irq, void *data)
{
	struct decon8890 *ctx = data;
	u32 pending;

	spin_lock(&ctx->lock);

	pending = readl(ctx->regs + DECON_INTERRUPT_PENDING);
	writel(pending, ctx->regs + DECON_INTERRUPT_PENDING);

	if (pending & INTERRUPT_FIFO_LEVEL)
		dev_warn_ratelimited(ctx->dev, "FIFO underrun\n");

	/*
	 * A frame counts as a vblank once it shows the last update, which is
	 * when the update has been taken over. That is checked at the start
	 * of the frame, like the vendor driver releases the buffers of the
	 * update before, and at its end in case the registers were latched
	 * only after the interrupt of the start. Without the interrupt of the
	 * start only the end of a frame is there.
	 */
	if (ctx->irq_vstatus) {
		if ((pending & INTERRUPT_FRAME_DONE) && !ctx->frame_counted &&
		    decon8890_update_taken(ctx)) {
			drm_crtc_handle_vblank(&ctx->crtc->base);
			ctx->frame_counted = true;
		}
		if (pending & INTERRUPT_DISPIF_VSTATUS) {
			ctx->frame_counted = decon8890_update_taken(ctx);
			if (ctx->frame_counted)
				drm_crtc_handle_vblank(&ctx->crtc->base);
		}
	} else if ((pending & INTERRUPT_FRAME_DONE) &&
		   decon8890_update_taken(ctx)) {
		drm_crtc_handle_vblank(&ctx->crtc->base);
	}

	spin_unlock(&ctx->lock);

	return IRQ_HANDLED;
}

static int decon8890_bind(struct device *dev, struct device *master, void *data)
{
	struct decon8890 *ctx = dev_get_drvdata(dev);
	struct drm_device *drm_dev = data;
	int ret;

	ctx->drm_dev = drm_dev;

	ctx->config.pixel_formats = decon8890_formats;
	ctx->config.num_pixel_formats = ARRAY_SIZE(decon8890_formats);
	ctx->config.type = DRM_PLANE_TYPE_PRIMARY;
	ret = exynos_plane_init(drm_dev, &ctx->plane, DECON8890_WIN,
				&ctx->config);
	if (ret)
		return ret;

	ctx->crtc = exynos_drm_crtc_create(drm_dev, &ctx->plane.base,
					   EXYNOS_DISPLAY_TYPE_LCD,
					   &decon8890_crtc_ops, ctx);
	if (IS_ERR(ctx->crtc))
		return PTR_ERR(ctx->crtc);

	return exynos_drm_register_dma(drm_dev, dev, &ctx->dma_priv);
}

static void decon8890_unbind(struct device *dev, struct device *master,
			     void *data)
{
	struct decon8890 *ctx = dev_get_drvdata(dev);

	exynos_drm_unregister_dma(ctx->drm_dev, dev, &ctx->dma_priv);
}

static const struct component_ops decon8890_component_ops = {
	.bind = decon8890_bind,
	.unbind = decon8890_unbind,
};

static int decon8890_runtime_suspend(struct device *dev)
{
	struct decon8890 *ctx = dev_get_drvdata(dev);

	clk_bulk_disable_unprepare(ARRAY_SIZE(ctx->clks), ctx->clks);

	return 0;
}

static int decon8890_runtime_resume(struct device *dev)
{
	struct decon8890 *ctx = dev_get_drvdata(dev);

	return clk_bulk_prepare_enable(ARRAY_SIZE(ctx->clks), ctx->clks);
}

static DEFINE_RUNTIME_DEV_PM_OPS(decon8890_pm_ops, decon8890_runtime_suspend,
				 decon8890_runtime_resume, NULL);

static int decon8890_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct decon8890 *ctx;
	int i, ret;

	ctx = devm_kzalloc(dev, sizeof(*ctx), GFP_KERNEL);
	if (!ctx)
		return -ENOMEM;

	ctx->dev = dev;
	spin_lock_init(&ctx->lock);
	platform_set_drvdata(pdev, ctx);

	ctx->regs = devm_platform_ioremap_resource_byname(pdev, "decon");
	if (IS_ERR(ctx->regs))
		return PTR_ERR(ctx->regs);

	ctx->idma = devm_platform_ioremap_resource_byname(pdev, "idma");
	if (IS_ERR(ctx->idma))
		return PTR_ERR(ctx->idma);

	for (i = 0; i < ARRAY_SIZE(decon8890_clks); i++)
		ctx->clks[i].id = decon8890_clks[i];
	ret = devm_clk_bulk_get(dev, ARRAY_SIZE(ctx->clks), ctx->clks);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get the clocks\n");

	ctx->pll = devm_clk_get_optional(dev, "pll");
	if (IS_ERR(ctx->pll))
		return dev_err_probe(dev, PTR_ERR(ctx->pll),
				     "failed to get the PLL\n");
	ctx->pll_mux = devm_clk_get_optional(dev, "pll-mux");
	if (IS_ERR(ctx->pll_mux))
		return dev_err_probe(dev, PTR_ERR(ctx->pll_mux),
				     "failed to get the mux of the PLL\n");

	/* The address registers of the IDMA channels are 32 bits wide. */
	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(32));
	if (ret)
		return ret;

	ctx->irq_frame_done = platform_get_irq_byname(pdev, "frame-done");
	if (ctx->irq_frame_done < 0)
		return ctx->irq_frame_done;
	ret = devm_request_irq(dev, ctx->irq_frame_done, decon8890_irq_handler,
			       IRQF_NO_AUTOEN, dev_name(dev), ctx);
	if (ret)
		return ret;

	ret = platform_get_irq_byname_optional(pdev, "vstatus");
	if (ret > 0) {
		ctx->irq_vstatus = ret;
		ret = devm_request_irq(dev, ctx->irq_vstatus,
				       decon8890_irq_handler, IRQF_NO_AUTOEN,
				       dev_name(dev), ctx);
		if (ret)
			return ret;
	} else if (ret != -ENXIO) {
		return ret;
	}

	ret = platform_get_irq_byname_optional(pdev, "fifo");
	if (ret > 0) {
		ctx->irq_fifo = ret;
		ret = devm_request_irq(dev, ctx->irq_fifo,
				       decon8890_irq_handler, IRQF_NO_AUTOEN,
				       dev_name(dev), ctx);
		if (ret)
			return ret;
	} else if (ret != -ENXIO) {
		return ret;
	}

	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return ret;

	return component_add(dev, &decon8890_component_ops);
}

static void decon8890_remove(struct platform_device *pdev)
{
	component_del(&pdev->dev, &decon8890_component_ops);
}

static const struct of_device_id decon8890_of_match[] = {
	{ .compatible = "samsung,exynos8890-decon" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, decon8890_of_match);

struct platform_driver exynos8890_decon_driver = {
	.probe = decon8890_probe,
	.remove = decon8890_remove,
	.driver = {
		.name = "exynos8890-decon",
		.pm = pm_ptr(&decon8890_pm_ops),
		.of_match_table = decon8890_of_match,
	},
};
