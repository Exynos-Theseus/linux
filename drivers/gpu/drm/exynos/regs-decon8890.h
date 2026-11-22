/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 *
 * Registers of the DECON display controller of the Exynos 8890 and of the
 * IDMA channels which feed its windows.
 */

#ifndef EXYNOS_REGS_DECON8890_H
#define EXYNOS_REGS_DECON8890_H

#include <linux/bits.h>

#define DECON_GLOBAL_CONTROL			0x0000
#define GLOBAL_CONTROL_SRESET			BIT(28)
#define GLOBAL_CONTROL_OPERATION_MODE_I80	BIT(8)
#define GLOBAL_CONTROL_RUN_STATUS		BIT(4)
#define GLOBAL_CONTROL_DECON_EN			BIT(1)
#define GLOBAL_CONTROL_DECON_EN_F		BIT(0)

#define DECON_SRAM_SHARE_ENABLE			0x0030
#define SRAM_SHARE_ENABLE_DSC_F			BIT(4)
#define SRAM_SHARE_ENABLE_F			BIT(0)

#define DECON_INTERRUPT_ENABLE			0x0040
#define DECON_INTERRUPT_PENDING			0x0048
#define INTERRUPT_DPU1				BIT(29)
#define INTERRUPT_DPU0				BIT(28)
#define INTERRUPT_DISPIF_VSTATUS		BIT(24)
#define INTERRUPT_DISPIF_VSTATUS_VSA		(1 << 20)
#define INTERRUPT_RESOURCE_CONFLICT		BIT(18)
#define INTERRUPT_FRAME_DONE			BIT(12)
#define INTERRUPT_FIFO_LEVEL			BIT(8)
#define INTERRUPT_INT_EN			BIT(0)

#define DECON_SHADOW_REG_UPDATE_REQ		0x0060
#define SHADOW_REG_UPDATE_REQ_GLOBAL		BIT(31)
#define SHADOW_REG_UPDATE_REQ_WIN(n)		BIT(n)

#define DECON_HW_SW_TRIG_CONTROL		0x0070
#define HW_SW_TRIG_CONTROL_HW_TRIG_MASK		BIT(5)
#define HW_SW_TRIG_CONTROL_HW_TRIG_EN		BIT(4)

#define DECON_DISPIF0_DISPIF1_CONTROL		0x0080
#define DISPIF_CONTROL_UNDERRUN_SCHEME_MASK	GENMASK(13, 12)
#define DISPIF_CONTROL_OUT_RGB_ORDER_MASK	GENMASK(10, 8)
#define DISPIF_CONTROL_FREE_RUN_EN		BIT(4)

#define DECON_DISPIF_LINE_COUNT			0x008c
#define DISPIF_LINE_COUNT_DISPIF0_MASK		GENMASK(15, 0)

/* 0: vertical back/front porch, 1: vsync, 2: horizontal porches, 3: hsync */
#define DECON_DISPIF0_TIMING_CONTROL(n)		(0x0090 + (n) * 4)
#define DECON_DISPIF0_SIZE_CONTROL_0		0x00a0
#define DECON_DISPIF0_SIZE_CONTROL_1		0x00a4

#define DECON_CLOCK_CONTROL_0			0x00f0
#define CLOCK_CONTROL_0_F_MASK			0xf31000ff
#define DECON_VCLK_DIVIDER_CONTROL		0x00f4
#define DECON_ECLK_DIVIDER_CONTROL		0x00f8
/* numerator 1, denominator 1: the clock is passed on undivided */
#define CLK_DIVIDER_BYPASS			0x00010001

#define DECON_BLENDER_BG_IMAGE_SIZE_0		0x0110
#define DECON_BLENDER_BG_IMAGE_SIZE_1		0x0114

#define DECON_WIN_CONTROL(n)			(0x0130 + (n) * 0x20)
#define WIN_CONTROL_ALPHA1(x)			((u32)(x) << 24)
#define WIN_CONTROL_ALPHA0(x)			((u32)(x) << 16)
#define WIN_CONTROL_CHMAP(x)			((x) << 12)
#define WIN_CONTROL_FUNC_COPY			(1 << 8)
#define WIN_CONTROL_MAPCOLOR_EN			BIT(1)
#define WIN_CONTROL_EN				BIT(0)
#define DECON_WIN_START_POSITION(n)		(0x0134 + (n) * 0x20)
#define DECON_WIN_END_POSITION(n)		(0x0138 + (n) * 0x20)
#define DECON_WIN_COLORMAP(n)			(0x013c + (n) * 0x20)
#define DECON_WIN_START_TIME_CONTROL(n)		(0x0140 + (n) * 0x20)
#define DECON_WIN_PIXEL_COUNT(n)		(0x0144 + (n) * 0x20)

#define DECON_DATA_PATH_CONTROL			0x0230
#define DATA_PATH_CONTROL_MASK			GENMASK(10, 0)
/* blender, no compression, FIFO 0, interface 0 */
#define DATA_PATH_NOCOMP_FF0_DISPIF0		0x01
/* blender, both DSC encoders, FIFO 0 and 1, merger, interface 0 */
#define DATA_PATH_DSC_ENC01_FF01_DISPIF0	0x11

#define DECON_SPLITTER_CONTROL_0		0x0240
#define DECON_SPLITTER_SIZE_CONTROL_0		0x0244
#define DECON_SPLITTER_SIZE_CONTROL_1		0x0248
#define DECON_FRAME_FIFO_SIZE_CONTROL_0(n)	(0x0250 + (n) * 8)
#define DECON_FRAME_FIFO_SIZE_CONTROL_1(n)	(0x0254 + (n) * 8)

/* width in bits 13:0, height in bits 29:16 */
#define DECON_SIZE(w, h)			(((h) << 16) | (w))
#define DECON_SIZE_MASK				(GENMASK(29, 16) | GENMASK(13, 0))
/* x in bits 12:0, y in bits 28:16 */
#define DECON_POSITION(x, y)			(((y) << 16) | (x))

/* The two DSC encoders */
#define DECON_DSC(n)				(0x2000 + (n) * 0x1000)
#define DSC_CONTROL0				0x00
#define DSC_CONTROL0_MASK			GENMASK(10, 0)
#define DSC_CONTROL0_FLATNESS_DET_TH(x)		((x) << 4)
#define DSC_CONTROL0_DSC_CG_EN			BIT(1)
#define DSC_CONTROL0_DUAL_SLICE_EN		BIT(0)
#define DSC_IN_PIXEL_COUNT			0x0c
#define DSC_COMP_PIXEL_COUNT			0x10
/* The picture parameter set, four bytes per register, first byte on top */
#define DSC_PPS(first_byte)			(0x20 + (first_byte))

/* Registers of an IDMA channel */
#define IDMA_ENABLE				0x00
#define IDMA_ENABLE_SRESET			BIT(24)
#define IDMA_ENABLE_RT_PATH_EN			BIT(16)
#define IDMA_ENABLE_OP_STATUS			BIT(2)
#define IDMA_IRQ				0x04
#define IDMA_IRQ_STATUS_MASK			(BIT(20) | BIT(19) | BIT(17) | BIT(16))
#define IDMA_IRQ_MASK_ALL			(BIT(5) | BIT(4) | BIT(2) | BIT(1))
#define IDMA_IRQ_ENABLE				BIT(0)
#define IDMA_IN_CON				0x08
#define IDMA_IN_CON_IN_IC_MAX_MASK		GENMASK(23, 19)
#define IDMA_IN_CON_IN_IC_MAX_DEFAULT		(0x10 << 19)
#define IDMA_IN_CON_IMG_FORMAT_MASK		GENMASK(15, 11)
#define IDMA_IN_CON_IMG_FORMAT(x)		((x) << 11)
#define IDMA_IN_CON_ROTATION_MASK		GENMASK(10, 8)
#define IDMA_IN_CON_AFBC_EN			BIT(7)
#define IDMA_IN_CON_CHROMINANCE_STRIDE_EN	BIT(4)
#define IDMA_IN_CON_BLOCKING_FEATURE_EN		BIT(3)
#define IDMA_OUT_CON				0x0c
#define IDMA_OUT_CON_FRAME_ALPHA(x)		((u32)(x) << 24)
#define IDMA_SRC_SIZE				0x10
#define IDMA_SRC_OFFSET				0x14
#define IDMA_IMG_SIZE				0x18
#define IDMA_PINGPONG_UPDATE			0x1c
#define IDMA_PINGPONG_UPDATE_ADDR		BIT(0)
#define IDMA_SCALED_SIZE			0x2c
#define IDMA_H_RATIO				0x44
#define IDMA_V_RATIO				0x48
#define IDMA_RATIO_1_1				BIT(20)
#define IDMA_QOS_LUT07_00			0x60
#define IDMA_QOS_LUT15_08			0x64
#define IDMA_BASE_ADDR_Y			0x74
#define IDMA_BASE_ADDR_CB			0x94
#define IDMA_YHPOSITION0			0x5b0
#define IDMA_YVPOSITION0			0x5b4
#define IDMA_CHPOSITION0			0x5b8
#define IDMA_CVPOSITION0			0x5bc
#define IDMA_SMART_IF_PIXEL_NUM			0xa48
#define IDMA_DYNAMIC_GATING_ENABLE		0xa54

/* Value of the channel map field of a window for IDMA channel G1 */
#define DECON_CHMAP_IDMA_G1			0

/*
 * The image formats are named like the DRM formats: the components from the
 * most significant byte of a little-endian word to the least significant one.
 */
#define IDMA_IMG_FORMAT_ARGB8888		0
#define IDMA_IMG_FORMAT_ABGR8888		1
#define IDMA_IMG_FORMAT_RGBA8888		2
#define IDMA_IMG_FORMAT_BGRA8888		3
#define IDMA_IMG_FORMAT_XRGB8888		4
#define IDMA_IMG_FORMAT_XBGR8888		5
#define IDMA_IMG_FORMAT_RGBX8888		6
#define IDMA_IMG_FORMAT_BGRX8888		7

#endif /* EXYNOS_REGS_DECON8890_H */
