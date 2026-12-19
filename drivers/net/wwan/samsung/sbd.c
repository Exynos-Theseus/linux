// SPDX-License-Identifier: GPL-2.0-only
/*
 * Shared buffer descriptor (SBD) rings
 *
 * The application processor lays out the rings in the IPC region when
 * the modem asks for it (INIT_START), and the modem reads the layout
 * from the global descriptor at the start of the descriptor area:
 *
 *   0x800    global descriptor: u32 version, u32 number of rings,
 *            u32 offset of the pointer arrays, then per ring id
 *            { u32 UL descriptor, UL vector, DL descriptor, DL vector }
 *            and per ring id and direction a 20-byte ring descriptor
 *            { u16 ch, u16 0, u16 direction, u16 signalling,
 *              u32 signal mask, u16 length, u16 id, u16 buffer size,
 *              u16 payload offset }
 *   ...      u16 pointers: UL read[n], UL write[n], DL read[n], DL write[n]
 *   ...      per ring and direction: u32 buffer offsets[len],
 *            u32 buffer lengths[len]
 *   0x10000  the buffers, one direction of one ring after the other
 *
 * Each ring is a single-producer, single-consumer queue of fixed-size
 * buffers; one slot stays empty so that read == write means empty. All
 * the values read back from shared memory come from the modem and are
 * checked before use.
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#include <linux/errno.h>
#include <linux/export.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <kunit/visibility.h>
#include <asm/barrier.h>

#include "sbd.h"

static u16 rd16(const u8 *ipc, u32 off)
{
	return get_unaligned_le16(ipc + off);
}

static u32 rd32(const u8 *ipc, u32 off)
{
	return get_unaligned_le32(ipc + off);
}

static void wr16(u8 *ipc, u32 off, u16 v)
{
	put_unaligned_le16(v, ipc + off);
}

static void wr32(u8 *ipc, u32 off, u32 v)
{
	put_unaligned_le32(v, ipc + off);
}

static int sbd_alloc(u32 *cursor, u32 end, u32 size, u32 *off)
{
	if (size > end - *cursor)
		return -ENOSPC;
	*off = *cursor;
	*cursor += size;
	return 0;
}

static int sbd_check_cfg(const struct sbd_ring_cfg *cfg, unsigned int n)
{
	unsigned int i, j, d;

	if (!n || n > SBD_MAX_RINGS)
		return -EINVAL;
	for (i = 0; i < n; i++) {
		for (d = SBD_UL; d <= SBD_DL; d++)
			if (cfg[i].len[d] < 2 || !cfg[i].size[d])
				return -EINVAL;
		for (j = 0; j < i; j++)
			if (cfg[j].ch == cfg[i].ch)
				return -EINVAL;
	}
	return 0;
}

/*
 * Writes the whole layout into @ipc and returns it in @lay. The
 * descriptor area is cleared first; the buffers are left as they are.
 */
int sbd_build(u8 *ipc, size_t ipc_size, const struct sbd_ring_cfg *cfg,
	      unsigned int n, struct sbd_layout *lay)
{
	u32 desc = SBD_DESC_START, buff = SBD_BUFF_START, gdesc, rbps;
	u32 buff_end;
	unsigned int i, d, k;
	int ret;

	ret = sbd_check_cfg(cfg, n);
	if (ret)
		return ret;
	if (ipc_size < SBD_BUFF_START)
		return -ENOSPC;
	buff_end = ipc_size > U32_MAX ? U32_MAX : (u32)ipc_size;

	memset(lay, 0, sizeof(*lay));
	memset(ipc + SBD_DESC_START, 0, SBD_BUFF_START - SBD_DESC_START);

	ret = sbd_alloc(&desc, SBD_DESC_END, SBD_GDESC_SIZE, &gdesc);
	if (!ret)
		ret = sbd_alloc(&desc, SBD_DESC_END, 2 * 4 * n, &rbps);
	if (ret)
		return ret;

	wr32(ipc, gdesc + 0, SBD_VERSION);
	wr32(ipc, gdesc + 4, n);
	wr32(ipc, gdesc + 8, rbps);

	for (i = 0; i < n; i++) {
		u32 rb_ch = gdesc + 12 + i * SBD_RB_CH_SIZE;

		for (d = SBD_UL; d <= SBD_DL; d++) {
			struct sbd_ring *r = &lay->ring[i][d];
			u32 rbd = gdesc + 12 + SBD_MAX_RINGS * SBD_RB_CH_SIZE +
				  (i * 2 + d) * SBD_RB_DESC_SIZE;
			u64 bytes = (u64)cfg[i].len[d] * cfg[i].size[d];

			r->id = i;
			r->ch = cfg[i].ch;
			r->dir = d;
			r->hdr = cfg[i].hdr;
			r->len = cfg[i].len[d];
			r->size = cfg[i].size[d];
			r->rp = rbps + 2 * (n * (2 * d) + i);
			r->wp = rbps + 2 * (n * (2 * d + 1) + i);

			if (bytes > buff_end - buff)
				return -ENOSPC;
			r->buf = buff;
			buff += bytes;
			ret = sbd_alloc(&desc, SBD_DESC_END, 4 * r->len,
					&r->addr_v);
			if (!ret)
				ret = sbd_alloc(&desc, SBD_DESC_END,
						4 * r->len, &r->size_v);
			if (ret)
				return ret;
			for (k = 0; k < r->len; k++) {
				wr32(ipc, r->addr_v + 4 * k,
				     r->buf + k * r->size);
				wr32(ipc, r->size_v + 4 * k, 0);
			}

			wr16(ipc, rbd + 0, r->ch);
			wr16(ipc, rbd + 2, 0);
			wr16(ipc, rbd + 4, d);
			wr16(ipc, rbd + 6, 1);
			wr32(ipc, rbd + 8, SBD_SIG_MASK);
			wr16(ipc, rbd + 12, r->len);
			wr16(ipc, rbd + 14, i);
			wr16(ipc, rbd + 16, r->size);
			wr16(ipc, rbd + 18, 0);

			wr32(ipc, rb_ch + 8 * d, rbd);
			wr32(ipc, rb_ch + 8 * d + 4, r->addr_v);
		}
	}

	lay->n = n;
	lay->desc_end = desc;
	lay->buff_end = buff;
	/* the layout is complete before anybody is told about it */
	wmb();
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(sbd_build);

static int sbd_ptrs(const u8 *ipc, const struct sbd_ring *r, u16 *rp,
		    u16 *wp)
{
	*rp = rd16(ipc, r->rp);
	*wp = rd16(ipc, r->wp);
	if (*rp >= r->len || *wp >= r->len)
		return -EPROTO;
	return 0;
}

/* Free slots for the producer, or -EPROTO for broken pointers */
int sbd_ring_space(const u8 *ipc, const struct sbd_ring *r)
{
	u16 rp, wp;
	int ret = sbd_ptrs(ipc, r, &rp, &wp);

	if (ret)
		return ret;
	return rp > wp ? rp - wp - 1 : r->len - wp + rp - 1;
}
EXPORT_SYMBOL_IF_KUNIT(sbd_ring_space);

/* Filled slots for the consumer, or -EPROTO for broken pointers */
int sbd_ring_pending(const u8 *ipc, const struct sbd_ring *r)
{
	u16 rp, wp;
	int ret = sbd_ptrs(ipc, r, &rp, &wp);

	if (ret)
		return ret;
	return wp >= rp ? wp - rp : r->len - rp + wp;
}
EXPORT_SYMBOL_IF_KUNIT(sbd_ring_pending);

/*
 * Puts one buffer on an uplink ring. @ps_ch is the packet data channel
 * of the buffer on rings without link headers, 0 otherwise. The caller
 * signals the modem afterwards.
 */
int sbd_tx(u8 *ipc, const struct sbd_ring *r, const void *data, size_t len,
	   u8 ps_ch)
{
	u16 rp, wp;
	int ret;

	if (r->dir != SBD_UL)
		return -EINVAL;
	if (!len || len > r->size)
		return -EMSGSIZE;
	if (r->hdr && ps_ch)
		return -EINVAL;
	ret = sbd_ptrs(ipc, r, &rp, &wp);
	if (ret)
		return ret;
	if ((wp + 1) % r->len == rp)
		return -ENOSPC;

	memcpy(ipc + r->buf + (u32)wp * r->size, data, len);
	wr32(ipc, r->size_v + 4 * wp, (u32)len | (u32)ps_ch << 16);
	/* the data is in place before the modem sees the new pointer */
	wmb();
	wr16(ipc, r->wp, (wp + 1) % r->len);
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(sbd_tx);

/*
 * Looks at the oldest buffer of a downlink ring without taking it.
 * Returns 1 with the buffer in @b, 0 when the ring is empty, or a
 * negative error for broken pointers or lengths.
 */
int sbd_rx_peek(const u8 *ipc, const struct sbd_ring *r,
		struct sbd_rx_buf *b)
{
	u16 rp, wp;
	u32 sz;
	int ret;

	if (r->dir != SBD_DL)
		return -EINVAL;
	ret = sbd_ptrs(ipc, r, &rp, &wp);
	if (ret)
		return ret;
	if (rp == wp)
		return 0;
	/* the pointer is read before the buffer it covers */
	rmb();
	sz = rd32(ipc, r->size_v + 4 * rp);
	b->len = sz & 0xffff;
	b->ps_ch = r->hdr ? 0 : (sz >> 16) & 0xff;
	if (b->len > r->size)
		return -EPROTO;
	b->data = ipc + r->buf + (u32)rp * r->size;
	return 1;
}
EXPORT_SYMBOL_IF_KUNIT(sbd_rx_peek);

void sbd_rx_consume(u8 *ipc, const struct sbd_ring *r)
{
	u16 rp = rd16(ipc, r->rp);

	if (rp >= r->len)
		return;
	/* done with the buffer before the modem may reuse it */
	mb();
	wr16(ipc, r->rp, (rp + 1) % r->len);
}
EXPORT_SYMBOL_IF_KUNIT(sbd_rx_consume);

int sbd_find_ring(const struct sbd_layout *lay, u8 ch)
{
	unsigned int i;

	for (i = 0; i < lay->n; i++)
		if (lay->ring[i][SBD_UL].ch == ch)
			return i;
	return -ENOENT;
}
EXPORT_SYMBOL_IF_KUNIT(sbd_find_ring);
