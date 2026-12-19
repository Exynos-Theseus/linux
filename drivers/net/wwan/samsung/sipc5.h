/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Samsung IPC 5 link framing, as used by the Shannon modems that share
 * memory with the application processor (Exynos 8890).
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#ifndef _SAMSUNG_SIPC5_H
#define _SAMSUNG_SIPC5_H

#include <linux/types.h>

/* byte 0: configuration */
#define SIPC5_CFG_START		0xf8	/* bits 7..3 always set */
#define SIPC5_CFG_PAD		0x04	/* frame padded to SIPC5_ALIGN */
#define SIPC5_CFG_EXT		0x02	/* an extension field follows */
#define SIPC5_CFG_CTRL		0x01	/* with SIPC5_CFG_EXT: control byte */

#define SIPC5_HDR_LEN		4	/* cfg, ch, u16 len */
#define SIPC5_HDR_LEN_CTRL	5	/* + control byte (multi-frame) */
#define SIPC5_HDR_LEN_EXT	6	/* u32 len instead of u16 */
#define SIPC5_ALIGN		8

#define SIPC5_CTRL_MORE		0x80
#define SIPC5_CTRL_ID		0x7f

#define SIPC5_CH_PDP_FIRST	10
#define SIPC5_CH_PDP_LAST	24
#define SIPC5_CH_BOOT		215
#define SIPC5_CH_DUMP		225
#define SIPC5_CH_FMT0		235
#define SIPC5_CH_RFS0		245

/* The largest message we put back together from multi-frame pieces */
#define SIPC5_MSG_MAX		(256 * 1024)
/* Messages that may be half received at the same time on one channel */
#define SIPC5_REASM_SLOTS	8

struct sipc5_frame {
	u8 ch;
	bool multi;		/* has a control byte */
	bool more;		/* more pieces of this message follow */
	u8 id;			/* message id of a multi-frame message */
	const u8 *data;		/* payload */
	u32 len;		/* payload length */
	u32 total;		/* bytes used, header and padding included */
};

int sipc5_hdr_len(u8 cfg);
int sipc5_peek_len(const u8 *buf, size_t avail, u32 *frame_len);
int sipc5_parse(const u8 *buf, size_t avail, struct sipc5_frame *f);

size_t sipc5_frame_size(size_t payload, bool multi, bool pad);
int sipc5_build(u8 *out, size_t cap, u8 ch, const u8 *data, size_t len,
		bool multi, u8 id, bool more, bool pad);

struct sipc5_reasm_slot {
	bool used;
	u8 id;
	u32 len;
	u8 *buf;
};

struct sipc5_reasm {
	struct sipc5_reasm_slot slot[SIPC5_REASM_SLOTS];
	unsigned long dropped;
};

int sipc5_reasm_feed(struct sipc5_reasm *r, const struct sipc5_frame *f,
		     u8 **msg, u32 *msg_len);
void sipc5_reasm_free(struct sipc5_reasm *r);

/* Remote file system messages: u32 length, u8 command, u8 id, payload */
#define SIPC5_STREAM_HDR	6
/* One message being collected and the start of the next one */
#define SIPC5_STREAM_MAX	(2 * SIPC5_MSG_MAX)

struct sipc5_stream {
	u8 *buf;
	u32 have;
	unsigned long dropped;
};

int sipc5_stream_feed(struct sipc5_stream *s, const u8 *data, u32 len);
int sipc5_stream_next(struct sipc5_stream *s, u8 **msg, u32 *msg_len);
void sipc5_stream_free(struct sipc5_stream *s);

static inline bool sipc5_pdp_ch(unsigned int ch)
{
	return ch >= SIPC5_CH_PDP_FIRST && ch <= SIPC5_CH_PDP_LAST;
}

#endif
