// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung IPC 5 link framing
 *
 * A frame is a header and a payload:
 *
 *   byte 0     configuration: 11111 in bits 7..3, bit 2 padding present,
 *              bits 1..0: 00 plain, 11 multi-frame (control byte),
 *              10 32-bit length; 01 is read as plain
 *   byte 1     channel
 *   bytes 2-3  frame length, header included, padding excluded
 *              (bytes 2-5 for the 32-bit length form)
 *   byte 4     control, multi-frame only: bit 7 more pieces follow,
 *              bits 6..0 message id
 *
 * A padded frame is followed by zero bytes up to the next multiple of 8.
 * Everything here works on plain buffers so that it can be tested on its
 * own; the data comes from the modem and is not trusted.
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#include <linux/errno.h>
#include <linux/export.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <kunit/visibility.h>

#include "sipc5.h"

int sipc5_hdr_len(u8 cfg)
{
	if ((cfg & SIPC5_CFG_START) != SIPC5_CFG_START)
		return -EPROTO;
	if (!(cfg & SIPC5_CFG_EXT))
		return SIPC5_HDR_LEN;
	return (cfg & SIPC5_CFG_CTRL) ? SIPC5_HDR_LEN_CTRL : SIPC5_HDR_LEN_EXT;
}
EXPORT_SYMBOL_IF_KUNIT(sipc5_hdr_len);

/*
 * The frame length (header included, padding excluded) from the first
 * bytes of a frame. Only the header has to be there.
 */
int sipc5_peek_len(const u8 *buf, size_t avail, u32 *frame_len)
{
	int hdr;
	u32 len;

	if (avail < SIPC5_HDR_LEN)
		return -EPROTO;
	hdr = sipc5_hdr_len(buf[0]);
	if (hdr < 0)
		return hdr;
	if (avail < (size_t)hdr)
		return -EPROTO;
	if (hdr == SIPC5_HDR_LEN_EXT)
		len = get_unaligned_le32(buf + 2);
	else
		len = get_unaligned_le16(buf + 2);
	if (len < (u32)hdr)
		return -EPROTO;
	*frame_len = len;
	return hdr;
}
EXPORT_SYMBOL_IF_KUNIT(sipc5_peek_len);

static u32 sipc5_pad(u32 len)
{
	return (SIPC5_ALIGN - (len % SIPC5_ALIGN)) % SIPC5_ALIGN;
}

/* One whole frame at the start of @buf. */
int sipc5_parse(const u8 *buf, size_t avail, struct sipc5_frame *f)
{
	u32 len, total;
	int hdr;

	hdr = sipc5_peek_len(buf, avail, &len);
	if (hdr < 0)
		return hdr;
	if (len > avail)
		return -EPROTO;
	total = len;
	if (buf[0] & SIPC5_CFG_PAD) {
		total += sipc5_pad(len);
		/* the last frame of a buffer may stop before its padding */
		if (total > avail)
			total = avail;
	}

	f->ch = buf[1];
	f->multi = hdr == SIPC5_HDR_LEN_CTRL;
	f->more = f->multi && (buf[4] & SIPC5_CTRL_MORE);
	f->id = f->multi ? buf[4] & SIPC5_CTRL_ID : 0;
	f->data = buf + hdr;
	f->len = len - hdr;
	f->total = total;
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(sipc5_parse);

size_t sipc5_frame_size(size_t payload, bool multi, bool pad)
{
	size_t len = payload + (multi ? SIPC5_HDR_LEN_CTRL : SIPC5_HDR_LEN);

	return pad ? len + sipc5_pad(len) : len;
}
EXPORT_SYMBOL_IF_KUNIT(sipc5_frame_size);

/*
 * Builds one frame. The 16-bit length form only: the sender splits
 * longer messages into multi-frame pieces.
 */
int sipc5_build(u8 *out, size_t cap, u8 ch, const u8 *data, size_t len,
		bool multi, u8 id, bool more, bool pad)
{
	size_t hdr = multi ? SIPC5_HDR_LEN_CTRL : SIPC5_HDR_LEN;
	size_t size = sipc5_frame_size(len, multi, pad);

	if (hdr + len > 0xffff || size > cap)
		return -EMSGSIZE;
	if (!multi && (more || id))
		return -EINVAL;
	if (id > SIPC5_CTRL_ID)
		return -EINVAL;

	out[0] = SIPC5_CFG_START | (pad ? SIPC5_CFG_PAD : 0) |
		 (multi ? SIPC5_CFG_EXT | SIPC5_CFG_CTRL : 0);
	out[1] = ch;
	put_unaligned_le16(hdr + len, out + 2);
	if (multi)
		out[4] = (more ? SIPC5_CTRL_MORE : 0) | id;
	memcpy(out + hdr, data, len);
	memset(out + hdr + len, 0, size - hdr - len);
	return size;
}
EXPORT_SYMBOL_IF_KUNIT(sipc5_build);

static void sipc5_slot_clear(struct sipc5_reasm_slot *s)
{
	kvfree(s->buf);
	s->buf = NULL;
	s->used = false;
	s->len = 0;
}

/*
 * Puts multi-frame messages back together. Returns 1 with a complete
 * message in @msg (the caller frees it with kvfree()), 0 when more
 * pieces are needed, or -errno when the piece was dropped. May sleep.
 */
int sipc5_reasm_feed(struct sipc5_reasm *r, const struct sipc5_frame *f,
		     u8 **msg, u32 *msg_len)
{
	struct sipc5_reasm_slot *s = NULL, *free_slot = NULL;
	u8 *nbuf;
	int i;

	if (!f->multi) {
		nbuf = kvmalloc(f->len ? f->len : 1, GFP_KERNEL);
		if (!nbuf)
			return -ENOMEM;
		memcpy(nbuf, f->data, f->len);
		*msg = nbuf;
		*msg_len = f->len;
		return 1;
	}

	for (i = 0; i < SIPC5_REASM_SLOTS; i++) {
		if (r->slot[i].used && r->slot[i].id == f->id)
			s = &r->slot[i];
		else if (!r->slot[i].used && !free_slot)
			free_slot = &r->slot[i];
	}
	if (!s) {
		if (!free_slot) {
			r->dropped++;
			return -ENOSPC;
		}
		s = free_slot;
		s->used = true;
		s->id = f->id;
		s->len = 0;
		s->buf = NULL;
	}

	if (f->len > SIPC5_MSG_MAX - s->len) {
		sipc5_slot_clear(s);
		r->dropped++;
		return -EMSGSIZE;
	}
	nbuf = kvrealloc(s->buf, s->len + f->len + 1, GFP_KERNEL);
	if (!nbuf) {
		sipc5_slot_clear(s);
		r->dropped++;
		return -ENOMEM;
	}
	memcpy(nbuf + s->len, f->data, f->len);
	s->buf = nbuf;
	s->len += f->len;

	if (f->more)
		return 0;

	*msg = s->buf;
	*msg_len = s->len;
	s->buf = NULL;
	s->used = false;
	s->len = 0;
	return 1;
}
EXPORT_SYMBOL_IF_KUNIT(sipc5_reasm_feed);

void sipc5_reasm_free(struct sipc5_reasm *r)
{
	int i;

	for (i = 0; i < SIPC5_REASM_SLOTS; i++)
		sipc5_slot_clear(&r->slot[i]);
}
EXPORT_SYMBOL_IF_KUNIT(sipc5_reasm_free);

/*
 * The remote file system channel is a byte stream of messages that each
 * start with their own length (u32, little endian, header included):
 * the vendor kernel hands the payload of every frame to user space as
 * it comes and lets the reader find the boundaries. The port promises
 * one message per read, so the boundaries are found here.
 *
 * sipc5_stream_feed() adds the payload of one frame; it returns 0, or
 * -errno after dropping everything it held (a stream that lost its
 * boundaries cannot be trusted again until the link restarts, but the
 * next message that starts a frame is tried all the same). May sleep.
 */
int sipc5_stream_feed(struct sipc5_stream *s, const u8 *data, u32 len)
{
	u8 *nbuf;

	if (len > SIPC5_STREAM_MAX - s->have) {
		sipc5_stream_free(s);
		s->dropped++;
		return -EMSGSIZE;
	}
	if (!len)
		return 0;
	nbuf = kvrealloc(s->buf, s->have + len, GFP_KERNEL);
	if (!nbuf) {
		sipc5_stream_free(s);
		s->dropped++;
		return -ENOMEM;
	}
	memcpy(nbuf + s->have, data, len);
	s->buf = nbuf;
	s->have += len;
	return 0;
}
EXPORT_SYMBOL_IF_KUNIT(sipc5_stream_feed);

/*
 * Takes the next complete message out of the stream. Returns 1 with the
 * message in @msg (the caller frees it with kvfree()), 0 when the
 * message at the head is not complete yet, or -errno after dropping
 * what the stream held (a length that cannot be right). May sleep.
 */
int sipc5_stream_next(struct sipc5_stream *s, u8 **msg, u32 *msg_len)
{
	u32 total;
	u8 *out;

	if (s->have < SIPC5_STREAM_HDR)
		return 0;
	total = get_unaligned_le32(s->buf);
	if (total < SIPC5_STREAM_HDR || total > SIPC5_MSG_MAX) {
		sipc5_stream_free(s);
		s->dropped++;
		return -EPROTO;
	}
	if (s->have < total)
		return 0;
	out = kvmalloc(total, GFP_KERNEL);
	if (!out) {
		sipc5_stream_free(s);
		s->dropped++;
		return -ENOMEM;
	}
	memcpy(out, s->buf, total);
	s->have -= total;
	if (s->have) {
		memmove(s->buf, s->buf + total, s->have);
	} else {
		kvfree(s->buf);
		s->buf = NULL;
	}
	*msg = out;
	*msg_len = total;
	return 1;
}
EXPORT_SYMBOL_IF_KUNIT(sipc5_stream_next);

void sipc5_stream_free(struct sipc5_stream *s)
{
	kvfree(s->buf);
	s->buf = NULL;
	s->have = 0;
}
EXPORT_SYMBOL_IF_KUNIT(sipc5_stream_free);
