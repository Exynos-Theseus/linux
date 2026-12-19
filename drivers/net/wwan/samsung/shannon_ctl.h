/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Samsung Shannon 335 modem on Exynos 8890: image layout, the secure
 * monitor calls and power management unit writes used to start the
 * modem, and the mailbox values.
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#ifndef _SAMSUNG_SHANNON_CTL_H
#define _SAMSUNG_SHANNON_CTL_H

#include <linux/bits.h>
#include <linux/types.h>

/* ---- image (modem.bin) ---- */

#define SHANNON_TOC_ENTRY	32
#define SHANNON_TOC_MAX		16	/* 0x200 bytes of table */
#define SHANNON_CP_BASE		0x40000000u	/* modem view of the region */
#define SHANNON_BOOT_RGN	0x8000000u	/* 128 MiB boot region */
#define SHANNON_NV_SIZE		0x100000u	/* 1 MiB */

struct shannon_part {
	u32 file_off;		/* in modem.bin */
	u32 rgn_off;		/* in the boot region */
	u32 size;
};

struct shannon_toc {
	struct shannon_part boot;
	struct shannon_part main;
	struct shannon_part nv;		/* file_off unused */
};

int shannon_toc_parse(const u8 *img, size_t size, struct shannon_toc *toc);

/* ---- secure monitor calls ---- */

#define SHANNON_SMC_CP		0x82000700u
#define SHANNON_SMC_CP_VERIFY	0	/* x2 boot size, x3 main size */
#define SHANNON_SMC_CP_DUMP	1	/* never used */
#define SHANNON_SMC_CP_REINIT	2	/* x2 = x3 = 0 */
#define SHANNON_SMC_CP_READ	3	/* x2 0, x3 selector */
#define SHANNON_SMC_CP_WRITE	4	/* x2 value, x3 selector */
/* result of CP_CTRL reads and re-init before an image check (G935F) */
#define SHANNON_SMC_NOT_NOW	0xbu
#define SHANNON_SMC_CAL		0x82001014u	/* x1 0, x2 0x2002, x3 0x1c */
#define SHANNON_SMC_CAL_CMD	0x2002
#define SHANNON_SMC_CAL_IDX	0x1c

/* x3 of the READ and WRITE calls */
#define SHANNON_CTRL_S		0
#define SHANNON_CTRL_NS		1

/* bits of CP_CTRL_NS and CP_CTRL_S */
#define SHANNON_CP_PWRON	BIT(1)
#define SHANNON_CP_RESET_SET	BIT(2)
#define SHANNON_CP_START	BIT(3)
#define SHANNON_CP_ACTIVE_CLR	BIT(6)
#define SHANNON_CP_RESET_REQ_CLR BIT(8)

/* PMU registers written (with 0) before a reset; off by default */
#define SHANNON_PMU_N_RESET_REGS 6
extern const u32 shannon_pmu_reset_regs[SHANNON_PMU_N_RESET_REGS];

struct shannon_smc_res {
	unsigned long a0, a1, a2, a3;
};

struct shannon_ctl_ops {
	void (*smc)(void *ctx, unsigned long x0, unsigned long x1,
		    unsigned long x2, unsigned long x3,
		    struct shannon_smc_res *res);
	int (*pmu_write)(void *ctx, u32 reg, u32 val);
};

struct shannon_ctl {
	const struct shannon_ctl_ops *ops;
	void *ctx;
	bool allow_reset;	/* CP_RESET_SET and the PMU zero writes */
	u32 boot_max;		/* bound for the verify sizes */
};

bool shannon_smc_allowed(const struct shannon_ctl *c, unsigned long x0,
			 unsigned long x1, unsigned long x2, unsigned long x3);
bool shannon_ctrl_write_allowed(const struct shannon_ctl *c, u32 sel,
				u32 old, u32 val);

int shannon_ctrl_read(struct shannon_ctl *c, u32 sel, u32 *val);
#if IS_ENABLED(CONFIG_KUNIT)
int shannon_ctrl_update(struct shannon_ctl *c, u32 sel, u32 bit, bool set);
#endif
int shannon_cp_powered(struct shannon_ctl *c);
int shannon_cp_on(struct shannon_ctl *c);
int shannon_cp_off(struct shannon_ctl *c);
int shannon_cp_reset(struct shannon_ctl *c);
int shannon_cp_clear_active(struct shannon_ctl *c);
int shannon_cp_clear_reset_req(struct shannon_ctl *c);
int shannon_cp_reinit(struct shannon_ctl *c);
int shannon_cp_verify(struct shannon_ctl *c, u32 boot_size, u32 main_size);
int shannon_read_cal(struct shannon_ctl *c, u32 *cal);

/* ---- mailbox ---- */

/* shared registers (ISSR) */
#define SHANNON_MBX_AP2CP_MSG		0
#define SHANNON_MBX_CP2AP_MSG		1
#define SHANNON_MBX_AP2CP_STATUS	4
#define SHANNON_MBX_CP2AP_STATUS	5
#define SHANNON_MBX_AP2CP_ACTIVE	6
#define SHANNON_MBX_CP2AP_WAKELOCK	8
#define SHANNON_MBX_CP2AP_ACTIVE	9
#define SHANNON_MBX_SEC			0xe
#define SHANNON_MBX_USEC		0xf
#define SHANNON_MBX_ET_DAC_CAL		0x20
#define SHANNON_MBX_INFO		0x21
#define SHANNON_MBX_REGS		64

/* interrupt numbers, AP to CP */
#define SHANNON_INT_AP2CP_MSG		0
#define SHANNON_INT_AP2CP_ACTIVE	3
/* interrupt numbers, CP to AP */
#define SHANNON_INT_CP2AP_MSG		0
#define SHANNON_INT_CP2AP_STATUS	2
#define SHANNON_INT_CP2AP_ACTIVE	4
#define SHANNON_INT_CP2AP_WAKELOCK	8

/* message word */
#define SHANNON_MSG_VALID	0x80
#define SHANNON_MSG_CMD		0x40
#define SHANNON_MSG_CMD_MASK	0x3f
#define SHANNON_MSG_SEND_FMT	0x02
#define SHANNON_MSG_SEND_RAW	0x01

#define SHANNON_CMD_INIT_START		0x01
#define SHANNON_CMD_INIT_END		0x02
#define SHANNON_CMD_CRASH_RESET		0x07
#define SHANNON_CMD_PHONE_START		0x08
#define SHANNON_CMD_CRASH_EXIT		0x09
#define SHANNON_CMD_PIF_INIT_DONE	0x0d

#define SHANNON_STATUS_TX_STOP		0x10

/* magic words at the start of the IPC region */
#define SHANNON_MAGIC_IPC	0xaa
#define SHANNON_MAGIC_BOOT	0x424f4f54
#define SHANNON_DEBUG_OFF	0xf80
#define SHANNON_DEBUG_FLAG	0xdeb		/* at IPC + 0xf80 */
#define SHANNON_CAL_OFF		0x1000		/* DRAM CAL copy, IPC + */
#define SHANNON_CAL_SIZE	0x800

static inline u32 shannon_cmd(u32 cmd)
{
	return SHANNON_MSG_VALID | SHANNON_MSG_CMD | (cmd & SHANNON_MSG_CMD_MASK);
}

u32 shannon_info_value(u32 board_rev, bool dual_sim);

/* ---- boot handshake on the BOOT channel ---- */

#define SHANNON_BOOT_REQ1	0x900d
#define SHANNON_BOOT_ACK1	0xa00d
#define SHANNON_BOOT_REQ2	0x9f00
#define SHANNON_BOOT_ACK2	0xaf00

int shannon_boot_frame(u8 *out, size_t cap, u32 word);
int shannon_boot_parse(const u8 *buf, size_t len, u32 *word);

/* legacy map (boot phase), offsets in the IPC region */
#define SHANNON_LEG_MAGIC	0x00
#define SHANNON_LEG_ACCESS	0x04
#define SHANNON_LEG_FMT_TXH	0x08
#define SHANNON_LEG_RAW_TXH	0x18
#define SHANNON_LEG_RAW_TXT	0x1c
#define SHANNON_LEG_RAW_RXH	0x20
#define SHANNON_LEG_RAW_RXT	0x24
#define SHANNON_LEG_PTR_END	0x28
#define SHANNON_LEG_RAW_TX	0x3000
#define SHANNON_LEG_RAW_TX_SZ	0x1fd000
#define SHANNON_LEG_RAW_RX	0x200000
#define SHANNON_LEG_RAW_RX_SZ	0x200000

int shannon_circ_put(u8 *ipc, u32 head_off, u32 tail_off, u32 buf_off,
		     u32 qsize, const u8 *data, u32 len);
int shannon_circ_get(u8 *ipc, u32 head_off, u32 tail_off, u32 buf_off,
		     u32 qsize, u8 *out, u32 cap);

#endif
