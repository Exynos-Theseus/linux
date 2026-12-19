// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Shannon 335 modem on Exynos 8890: image layout, modem power
 * control and boot handshake helpers
 *
 * The modem is started through the secure monitor: the kernel cannot
 * write the modem control registers of the power management unit
 * itself. Every call and every register value goes through an allow
 * list here, which only accepts what the vendor kernel does to start,
 * stop and reset the modem:
 *
 *   0x82000700 x1=3      read CP_CTRL_S (x3=0) or CP_CTRL_NS (x3=1);
 *                        the value is in bits 31..16 of the result
 *   0x82000700 x1=4      write CP_CTRL_S/NS with the value read before
 *                        plus or minus one known bit:
 *                          NS | PWRON, NS & ~PWRON, S | START,
 *                          NS | ACTIVE_REQ_CLR, NS | RESET_REQ_CLR,
 *                          NS | RESET_SET (only with allow_reset)
 *   0x82000700 x1=2      re-initialise the image check (x2 = x3 = 0)
 *   0x82000700 x1=0      check the image signatures (x2 boot size,
 *                        x3 main size, both inside the boot region)
 *   0x82001014 x1=0      read the ET DAC calibration value
 *              x2=0x2002 x3=0x1c
 *
 * The register writes of the power management unit are limited to the
 * six zero writes the vendor kernel does before a reset, and only with
 * allow_reset.
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#include <linux/errno.h>
#include <linux/export.h>
#include <linux/minmax.h>
#include <linux/printk.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <kunit/visibility.h>
#include <asm/barrier.h>

#include "shannon_ctl.h"
#include "sipc5.h"

/* ---- image ---- */

static int shannon_toc_part(const u8 *e, size_t size, bool in_file,
			    struct shannon_part *p)
{
	u32 off = get_unaligned_le32(e + 12);
	u32 load = get_unaligned_le32(e + 16);
	u32 len = get_unaligned_le32(e + 20);

	if (!len || load < SHANNON_CP_BASE)
		return -EINVAL;
	load -= SHANNON_CP_BASE;
	if (load >= SHANNON_BOOT_RGN || len > SHANNON_BOOT_RGN - load)
		return -EINVAL;
	if (in_file && (off >= size || len > size - off))
		return -EINVAL;
	p->file_off = off;
	p->rgn_off = load;
	p->size = len;
	return 0;
}

static bool shannon_overlap(const struct shannon_part *a,
			    const struct shannon_part *b)
{
	return a->rgn_off < b->rgn_off + b->size &&
	       b->rgn_off < a->rgn_off + a->size;
}

/*
 * The table at the start of modem.bin: 32-byte entries of a 12-byte
 * name, then u32 file offset, load address, size, CRC and id. The first
 * entry is "TOC"; BOOT and MAIN are copied from the file, NV is where
 * the NV data goes. BOOT must sit at the start of the region.
 */
int shannon_toc_parse(const u8 *img, size_t size, struct shannon_toc *toc)
{
	bool have_boot = false, have_main = false, have_nv = false;
	unsigned int i;
	int ret;

	if (size < SHANNON_TOC_ENTRY * SHANNON_TOC_MAX)
		return -EINVAL;
	if (memcmp(img, "TOC\0", 4))
		return -EINVAL;
	memset(toc, 0, sizeof(*toc));

	for (i = 1; i < SHANNON_TOC_MAX; i++) {
		const u8 *e = img + i * SHANNON_TOC_ENTRY;
		char name[13];

		memcpy(name, e, 12);
		name[12] = 0;
		if (!name[0])
			break;
		if (!strcmp(name, "BOOT")) {
			if (have_boot)
				return -EINVAL;
			ret = shannon_toc_part(e, size, true, &toc->boot);
			have_boot = true;
		} else if (!strcmp(name, "MAIN")) {
			if (have_main)
				return -EINVAL;
			ret = shannon_toc_part(e, size, true, &toc->main);
			have_main = true;
		} else if (!strcmp(name, "NV")) {
			if (have_nv)
				return -EINVAL;
			ret = shannon_toc_part(e, size, false, &toc->nv);
			have_nv = true;
		} else {
			ret = 0;	/* OFFSET and others: not loaded */
		}
		if (ret)
			return ret;
	}

	if (!have_boot || !have_main || !have_nv)
		return -EINVAL;
	if (toc->boot.rgn_off != 0 || toc->boot.file_off < 0x200 ||
	    toc->main.file_off < 0x200)
		return -EINVAL;
	if (toc->nv.size != SHANNON_NV_SIZE)
		return -EINVAL;
	if (shannon_overlap(&toc->boot, &toc->main) ||
	    shannon_overlap(&toc->boot, &toc->nv) ||
	    shannon_overlap(&toc->main, &toc->nv))
		return -EINVAL;
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(shannon_toc_parse);

/* ---- allow list ---- */

const u32 shannon_pmu_reset_regs[SHANNON_PMU_N_RESET_REGS] = {
	0x0280,	/* CENTRAL_SEQ_CP_CONFIGURATION */
	0x1170,	/* RESET_AHEAD_CP_SYS_PWR_REG */
	0x11cc,	/* CLEANY_BUS_SYS_PWR_REG */
	0x11d0,	/* LOGIC_RESET_CP_SYS_PWR_REG */
	0x11d4,	/* TCXO_GATE_SYS_PWR_REG */
	0x11d8,	/* RESET_ASB_CP_SYS_PWR_REG */
};
EXPORT_SYMBOL_IF_KUNIT(shannon_pmu_reset_regs);

bool shannon_ctrl_write_allowed(const struct shannon_ctl *c, u32 sel,
				u32 old, u32 val)
{
	if (old > 0xffff || val > 0xffff)
		return false;
	if (sel == SHANNON_CTRL_S)
		return val == (old | SHANNON_CP_START);
	if (sel != SHANNON_CTRL_NS)
		return false;
	if (val == (old | SHANNON_CP_PWRON) ||
	    val == (old & ~SHANNON_CP_PWRON) ||
	    val == (old | SHANNON_CP_ACTIVE_CLR) ||
	    val == (old | SHANNON_CP_RESET_REQ_CLR))
		return true;
	return c->allow_reset && val == (old | SHANNON_CP_RESET_SET);
}
EXPORT_SYMBOL_IF_KUNIT(shannon_ctrl_write_allowed);

bool shannon_smc_allowed(const struct shannon_ctl *c, unsigned long x0,
			 unsigned long x1, unsigned long x2, unsigned long x3)
{
	if (x0 == SHANNON_SMC_CAL)
		return x1 == 0 && x2 == SHANNON_SMC_CAL_CMD &&
		       x3 == SHANNON_SMC_CAL_IDX;
	if (x0 != SHANNON_SMC_CP)
		return false;

	switch (x1) {
	case SHANNON_SMC_CP_VERIFY:
		return x2 && x3 && x2 <= c->boot_max && x3 <= c->boot_max;
	case SHANNON_SMC_CP_REINIT:
		return x2 == 0 && x3 == 0;
	case SHANNON_SMC_CP_READ:
		return x2 == 0 &&
		       (x3 == SHANNON_CTRL_S || x3 == SHANNON_CTRL_NS);
	case SHANNON_SMC_CP_WRITE:
		/* the value itself is checked by shannon_ctrl_write() */
		return x2 <= 0xffff &&
		       (x3 == SHANNON_CTRL_S || x3 == SHANNON_CTRL_NS);
	default:
		return false;
	}
}
EXPORT_SYMBOL_IF_KUNIT(shannon_smc_allowed);

static int shannon_smc(struct shannon_ctl *c, unsigned long x0,
		       unsigned long x1, unsigned long x2, unsigned long x3,
		       struct shannon_smc_res *res)
{
	if (!shannon_smc_allowed(c, x0, x1, x2, x3))
		return -EPERM;
	memset(res, 0, sizeof(*res));
	c->ops->smc(c->ctx, x0, x1, x2, x3, res);
	return 0;
}

int shannon_ctrl_read(struct shannon_ctl *c, u32 sel, u32 *val)
{
	struct shannon_smc_res res;
	int ret;

	ret = shannon_smc(c, SHANNON_SMC_CP, SHANNON_SMC_CP_READ, 0, sel, &res);
	if (ret)
		return ret;
	if (res.a0 & 0xffff) {
		pr_warn("samsung_shannon: CP_CTRL %u read refused: a0 0x%08lx a1 0x%lx a2 0x%lx a3 0x%lx\n",
			sel, res.a0, res.a1, res.a2, res.a3);
		return -EIO;
	}
	*val = (res.a0 >> 16) & 0xffff;
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(shannon_ctrl_read);

static int shannon_ctrl_write(struct shannon_ctl *c, u32 sel, u32 old,
			      u32 val)
{
	struct shannon_smc_res res;
	int ret;

	if (!shannon_ctrl_write_allowed(c, sel, old, val))
		return -EPERM;
	ret = shannon_smc(c, SHANNON_SMC_CP, SHANNON_SMC_CP_WRITE, val, sel,
			  &res);
	if (ret)
		return ret;
	/*
	 * The vendor kernel takes the result as an int and only treats
	 * values above 0 as an error. Anything but 0 stops us here: a write
	 * that was refused must not look like one that went through.
	 */
	return (u32)res.a0 ? -EIO : 0;
}

/* read-modify-write of one bit, as the vendor kernel does it */
VISIBLE_IF_KUNIT int shannon_ctrl_update(struct shannon_ctl *c, u32 sel,
					 u32 bit, bool set)
{
	u32 old;
	int ret;

	ret = shannon_ctrl_read(c, sel, &old);
	if (ret)
		return ret;
	return shannon_ctrl_write(c, sel, old, set ? old | bit : old & ~bit);
}
EXPORT_SYMBOL_IF_KUNIT(shannon_ctrl_update);

int shannon_cp_powered(struct shannon_ctl *c)
{
	u32 v;
	int ret = shannon_ctrl_read(c, SHANNON_CTRL_NS, &v);

	return ret ? ret : !!(v & SHANNON_CP_PWRON);
}
EXPORT_SYMBOL_IF_KUNIT(shannon_cp_powered);

/* power on if needed, then start */
int shannon_cp_on(struct shannon_ctl *c)
{
	int ret = shannon_cp_powered(c);

	if (ret < 0)
		return ret;
	if (!ret) {
		ret = shannon_ctrl_update(c, SHANNON_CTRL_NS, SHANNON_CP_PWRON,
					  true);
		if (ret)
			return ret;
	}
	return shannon_ctrl_update(c, SHANNON_CTRL_S, SHANNON_CP_START, true);
}
EXPORT_SYMBOL_IF_KUNIT(shannon_cp_on);

int shannon_cp_off(struct shannon_ctl *c)
{
	return shannon_ctrl_update(c, SHANNON_CTRL_NS, SHANNON_CP_PWRON, false);
}
EXPORT_SYMBOL_IF_KUNIT(shannon_cp_off);

int shannon_cp_reset(struct shannon_ctl *c)
{
	unsigned int i;
	int ret;

	if (!c->allow_reset)
		return -EPERM;
	for (i = 0; i < SHANNON_PMU_N_RESET_REGS; i++) {
		ret = c->ops->pmu_write(c->ctx, shannon_pmu_reset_regs[i], 0);
		if (ret)
			return ret;
	}
	return shannon_ctrl_update(c, SHANNON_CTRL_NS, SHANNON_CP_RESET_SET,
				   true);
}
EXPORT_SYMBOL_IF_KUNIT(shannon_cp_reset);

int shannon_cp_clear_active(struct shannon_ctl *c)
{
	return shannon_ctrl_update(c, SHANNON_CTRL_NS, SHANNON_CP_ACTIVE_CLR,
				   true);
}
EXPORT_SYMBOL_IF_KUNIT(shannon_cp_clear_active);

int shannon_cp_clear_reset_req(struct shannon_ctl *c)
{
	return shannon_ctrl_update(c, SHANNON_CTRL_NS,
				   SHANNON_CP_RESET_REQ_CLR, true);
}
EXPORT_SYMBOL_IF_KUNIT(shannon_cp_clear_reset_req);

int shannon_cp_reinit(struct shannon_ctl *c)
{
	struct shannon_smc_res res;
	int ret;

	ret = shannon_smc(c, SHANNON_SMC_CP, SHANNON_SMC_CP_REINIT, 0, 0, &res);
	if (ret)
		return ret;
	if ((u32)res.a0)
		pr_info("samsung_shannon: re-init: a0 0x%08lx\n", res.a0);
	/*
	 * 0xb: also returned to the vendor cbd when it runs as root, which
	 * ignores it; the modem starts afterwards.
	 */
	if ((u32)res.a0 == SHANNON_SMC_NOT_NOW)
		return -EAGAIN;
	return (u32)res.a0 ? -EIO : 0;
}
EXPORT_SYMBOL_IF_KUNIT(shannon_cp_reinit);

int shannon_cp_verify(struct shannon_ctl *c, u32 boot_size, u32 main_size)
{
	struct shannon_smc_res res;
	int ret;

	ret = shannon_smc(c, SHANNON_SMC_CP, SHANNON_SMC_CP_VERIFY, boot_size,
			  main_size, &res);
	if (ret)
		return ret;
	pr_info("samsung_shannon: image check: a0 0x%08lx\n", res.a0);
	return (u32)res.a0 ? -EKEYREJECTED : 0;
}
EXPORT_SYMBOL_IF_KUNIT(shannon_cp_verify);

int shannon_read_cal(struct shannon_ctl *c, u32 *cal)
{
	struct shannon_smc_res res;
	int ret;

	ret = shannon_smc(c, SHANNON_SMC_CAL, 0, SHANNON_SMC_CAL_CMD,
			  SHANNON_SMC_CAL_IDX, &res);
	if (ret)
		return ret;
	pr_info("samsung_shannon: ET_DAC read: a0 0x%08lx a2 0x%lx\n",
		res.a0, res.a2);
	*cal = (res.a2 >> 16) & 0xffff;
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(shannon_read_cal);

/* ---- mailbox ---- */

/* board revision in the low bits, bit 8 set with two SIM slots */
u32 shannon_info_value(u32 board_rev, bool dual_sim)
{
	return (board_rev & 0xff) | (dual_sim ? 1u << 8 : 0);
}
EXPORT_SYMBOL_IF_KUNIT(shannon_info_value);

/* ---- boot handshake ---- */

/* one u32 on the BOOT channel, padded as during the boot phase */
int shannon_boot_frame(u8 *out, size_t cap, u32 word)
{
	u8 le[4];

	put_unaligned_le32(word, le);
	return sipc5_build(out, cap, SIPC5_CH_BOOT, le, sizeof(le), false, 0,
			   false, true);
}
EXPORT_SYMBOL_IF_KUNIT(shannon_boot_frame);

int shannon_boot_parse(const u8 *buf, size_t len, u32 *word)
{
	struct sipc5_frame f;
	int ret;

	ret = sipc5_parse(buf, len, &f);
	if (ret)
		return ret;
	if (f.ch != SIPC5_CH_BOOT || f.multi || f.len < 4)
		return -EPROTO;
	*word = get_unaligned_le32(f.data);
	return f.total;
}
EXPORT_SYMBOL_IF_KUNIT(shannon_boot_parse);

/* ---- legacy circular queues ---- */

static int shannon_circ_ptrs(const u8 *ipc, u32 head_off, u32 tail_off,
			     u32 qsize, u32 *in, u32 *out)
{
	*in = get_unaligned_le32(ipc + head_off);
	*out = get_unaligned_le32(ipc + tail_off);
	return (*in < qsize && *out < qsize) ? 0 : -EPROTO;
}

int shannon_circ_put(u8 *ipc, u32 head_off, u32 tail_off, u32 buf_off,
		     u32 qsize, const u8 *data, u32 len)
{
	u32 in, out, space, first;
	int ret;

	ret = shannon_circ_ptrs(ipc, head_off, tail_off, qsize, &in, &out);
	if (ret)
		return ret;
	space = in < out ? out - in - 1 : qsize - in + out - 1;
	if (len > space)
		return -ENOSPC;
	first = min_t(u32, len, qsize - in);
	memcpy(ipc + buf_off + in, data, first);
	memcpy(ipc + buf_off, data + first, len - first);
	/* the data is in place before the modem sees the new head */
	wmb();
	put_unaligned_le32((in + len) % qsize, ipc + head_off);
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(shannon_circ_put);

/* Takes everything that is there, up to @cap bytes. */
int shannon_circ_get(u8 *ipc, u32 head_off, u32 tail_off, u32 buf_off,
		     u32 qsize, u8 *out_buf, u32 cap)
{
	u32 in, out, used, first;
	int ret;

	ret = shannon_circ_ptrs(ipc, head_off, tail_off, qsize, &in, &out);
	if (ret)
		return ret;
	used = in >= out ? in - out : qsize - out + in;
	used = min(used, cap);
	first = min_t(u32, used, qsize - out);
	memcpy(out_buf, ipc + buf_off + out, first);
	memcpy(out_buf + first, ipc + buf_off, used - first);
	/* done with the bytes before the modem may overwrite them */
	mb();
	put_unaligned_le32((out + used) % qsize, ipc + tail_off);
	return used;
}
EXPORT_SYMBOL_IF_KUNIT(shannon_circ_get);
