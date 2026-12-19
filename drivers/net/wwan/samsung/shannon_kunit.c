// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the Shannon shared-memory modem helpers: SIPC 5
 * framing, the SBD ring layout and rings, the image table, the allow
 * list of secure monitor calls and register values, and the boot-phase
 * queues.
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#include <kunit/test.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "sbd.h"
#include "shannon_ctl.h"
#include "sipc5.h"

/* ---- SIPC 5 ---- */

static void sipc5_test_boot_frame(struct kunit *test)
{
	static const u8 want[] = { 0xfc, 0xd7, 0x08, 0x00,
				   0x0d, 0x90, 0x00, 0x00 };
	u8 buf[16];
	u32 w = 0;

	KUNIT_ASSERT_EQ(test, shannon_boot_frame(buf, sizeof(buf),
						 SHANNON_BOOT_REQ1), 8);
	KUNIT_EXPECT_MEMEQ(test, buf, want, 8);
	KUNIT_EXPECT_EQ(test, shannon_boot_frame(buf, 7, 1), -EMSGSIZE);

	buf[4] = 0x0d; buf[5] = 0xa0;
	KUNIT_EXPECT_EQ(test, shannon_boot_parse(buf, 8, &w), 8);
	KUNIT_EXPECT_EQ(test, w, SHANNON_BOOT_ACK1);
	buf[1] = 235;
	KUNIT_EXPECT_EQ(test, shannon_boot_parse(buf, 8, &w), -EPROTO);
}

static void sipc5_test_roundtrip(struct kunit *test)
{
	u8 data[10] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10 }, buf[32];
	struct sipc5_frame f;
	int n;

	n = sipc5_build(buf, sizeof(buf), 235, data, 10, false, 0, false,
			false);
	KUNIT_ASSERT_EQ(test, n, 14);
	KUNIT_EXPECT_EQ(test, buf[0], 0xf8);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(buf + 2), 14);
	KUNIT_ASSERT_EQ(test, sipc5_parse(buf, n, &f), 0);
	KUNIT_EXPECT_EQ(test, f.ch, 235);
	KUNIT_EXPECT_EQ(test, f.len, 10);
	KUNIT_EXPECT_EQ(test, f.total, 14);
	KUNIT_EXPECT_EQ(test, f.multi, false);
	KUNIT_EXPECT_MEMEQ(test, f.data, data, 10);

	n = sipc5_build(buf, sizeof(buf), 245, data, 10, true, 5, true, true);
	KUNIT_ASSERT_EQ(test, n, 16);
	KUNIT_EXPECT_EQ(test, buf[0], 0xff);
	KUNIT_EXPECT_EQ(test, buf[4], 0x85);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(buf + 2), 15);
	KUNIT_EXPECT_EQ(test, buf[15], 0);
	KUNIT_ASSERT_EQ(test, sipc5_parse(buf, n, &f), 0);
	KUNIT_EXPECT_EQ(test, f.multi, true);
	KUNIT_EXPECT_EQ(test, f.more, true);
	KUNIT_EXPECT_EQ(test, f.id, 5);
	KUNIT_EXPECT_EQ(test, f.len, 10);
	KUNIT_EXPECT_EQ(test, f.total, 16);
	/* a padded frame cut before its padding is still whole */
	KUNIT_ASSERT_EQ(test, sipc5_parse(buf, 15, &f), 0);
	KUNIT_EXPECT_EQ(test, f.total, 15);

	KUNIT_EXPECT_EQ(test, sipc5_build(buf, sizeof(buf), 1, data, 1, false,
					  1, false, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, sipc5_build(buf, sizeof(buf), 1, data, 1, true,
					  0x80, false, false), -EINVAL);
	KUNIT_EXPECT_EQ(test, sipc5_frame_size(3, false, true), 8);
	KUNIT_EXPECT_EQ(test, sipc5_frame_size(4, false, true), 8);
	KUNIT_EXPECT_EQ(test, sipc5_frame_size(5, false, true), 16);
}

static void sipc5_test_reject(struct kunit *test)
{
	u8 buf[8] = { 0xf8, 1, 8, 0, 0, 0, 0, 0 };
	struct sipc5_frame f;
	u32 len;

	KUNIT_EXPECT_EQ(test, sipc5_parse(buf, 8, &f), 0);
	KUNIT_EXPECT_EQ(test, sipc5_parse(buf, 7, &f), -EPROTO);
	KUNIT_EXPECT_EQ(test, sipc5_parse(buf, 3, &f), -EPROTO);
	buf[0] = 0x78;
	KUNIT_EXPECT_EQ(test, sipc5_parse(buf, 8, &f), -EPROTO);
	buf[0] = 0xf8; buf[2] = 3;
	KUNIT_EXPECT_EQ(test, sipc5_parse(buf, 8, &f), -EPROTO);
	buf[0] = 0xfb; buf[2] = 4;
	KUNIT_EXPECT_EQ(test, sipc5_parse(buf, 8, &f), -EPROTO);
	/* 32-bit length form */
	buf[0] = 0xfa; put_unaligned_le32(8, buf + 2);
	KUNIT_EXPECT_EQ(test, sipc5_peek_len(buf, 8, &len), 6);
	KUNIT_EXPECT_EQ(test, len, 8);
	KUNIT_EXPECT_EQ(test, sipc5_peek_len(buf, 5, &len), -EPROTO);
	KUNIT_EXPECT_EQ(test, sipc5_hdr_len(0xf9), 4);
}

static void sipc5_test_reasm(struct kunit *test)
{
	struct sipc5_reasm r;
	struct sipc5_frame f = { .multi = true };
	u8 a[] = "abc", b[] = "def", c[] = "XY";
	u8 *msg = NULL;
	u32 len = 0;
	int i;

	memset(&r, 0, sizeof(r));
	f.id = 1; f.more = true; f.data = a; f.len = 3;
	KUNIT_EXPECT_EQ(test, sipc5_reasm_feed(&r, &f, &msg, &len), 0);
	/* another message interleaved */
	f.id = 2; f.more = false; f.data = c; f.len = 2;
	KUNIT_ASSERT_EQ(test, sipc5_reasm_feed(&r, &f, &msg, &len), 1);
	KUNIT_EXPECT_EQ(test, len, 2);
	KUNIT_EXPECT_MEMEQ(test, msg, c, 2);
	kvfree(msg);
	f.id = 1; f.more = false; f.data = b; f.len = 3;
	KUNIT_ASSERT_EQ(test, sipc5_reasm_feed(&r, &f, &msg, &len), 1);
	KUNIT_EXPECT_EQ(test, len, 6);
	KUNIT_EXPECT_MEMEQ(test, msg, "abcdef", 6);
	kvfree(msg);

	/* plain frames are whole messages */
	f.multi = false; f.data = c; f.len = 2;
	KUNIT_ASSERT_EQ(test, sipc5_reasm_feed(&r, &f, &msg, &len), 1);
	KUNIT_EXPECT_EQ(test, len, 2);
	kvfree(msg);

	/* all slots busy */
	f.multi = true; f.more = true; f.len = 1;
	for (i = 0; i < SIPC5_REASM_SLOTS; i++) {
		f.id = 10 + i;
		KUNIT_EXPECT_EQ(test, sipc5_reasm_feed(&r, &f, &msg, &len), 0);
	}
	f.id = 99;
	KUNIT_EXPECT_EQ(test, sipc5_reasm_feed(&r, &f, &msg, &len), -ENOSPC);
	KUNIT_EXPECT_EQ(test, r.dropped, 1);

	/* too long */
	f.id = 10; f.len = SIPC5_MSG_MAX;
	KUNIT_EXPECT_EQ(test, sipc5_reasm_feed(&r, &f, &msg, &len), -EMSGSIZE);
	/* the slot was freed */
	f.id = 99; f.len = 1;
	KUNIT_EXPECT_EQ(test, sipc5_reasm_feed(&r, &f, &msg, &len), 0);
	sipc5_reasm_free(&r);
}

/* ---- SBD ---- */

#define IPC_SIZE	0x800000

/* the rings of the hero2lte vendor device tree */
static const struct sbd_ring_cfg hero2lte_rings[] = {
	{ 235, true, { 16, 32 }, { 4096, 4096 } },
	{ 236, true, { 16, 32 }, { 4096, 4096 } },
	{ 245, true, { 16, 512 }, { 2048, 2048 } },
	{ 1, true, { 32, 64 }, { 2048, 2048 } },
	{ 25, true, { 16, 16 }, { 2048, 2048 } },
	{ 28, true, { 16, 128 }, { 2048, 2048 } },
	{ 244, true, { 16, 32 }, { 2048, 2048 } },
	{ 10, false, { 256, 256 }, { 2048, 2048 } },
	{ 11, false, { 512, 1024 }, { 2048, 2048 } },
};

/* ---- the remote file system stream ---- */

static void rfs_msg(u8 *out, u32 total, u8 cmd, u8 id)
{
	u32 i;

	put_unaligned_le32(total, out);
	out[4] = cmd;
	out[5] = id;
	for (i = 6; i < total; i++)
		out[i] = (u8)(i * 7 + id);
}

static void sipc5_test_stream(struct kunit *test)
{
	struct sipc5_stream s = { 0 };
	u8 *big = kunit_kzalloc(test, 6000, GFP_KERNEL);
	u8 *two = kunit_kzalloc(test, 64, GFP_KERNEL);
	u8 *msg = NULL;
	u32 len = 0;

	KUNIT_ASSERT_NOT_NULL(test, big);
	KUNIT_ASSERT_NOT_NULL(test, two);

	/* one message in three frames: nothing comes out before the end */
	rfs_msg(big, 6000, 0x03, 9);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, big, 2044), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_next(&s, &msg, &len), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, big + 2044, 2044), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_next(&s, &msg, &len), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, big + 4088, 1912), 0);
	KUNIT_ASSERT_EQ(test, sipc5_stream_next(&s, &msg, &len), 1);
	KUNIT_EXPECT_EQ(test, len, 6000);
	KUNIT_EXPECT_MEMEQ(test, msg, big, 6000);
	kvfree(msg);
	KUNIT_EXPECT_EQ(test, sipc5_stream_next(&s, &msg, &len), 0);
	KUNIT_EXPECT_EQ(test, s.have, 0);
	KUNIT_EXPECT_PTR_EQ(test, s.buf, NULL);

	/* two messages and the start of a third in one frame */
	rfs_msg(two, 14, 0x01, 1);
	rfs_msg(two + 14, 6, 0x06, 2);
	rfs_msg(two + 20, 10, 0x02, 3);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, two, 23), 0);
	KUNIT_ASSERT_EQ(test, sipc5_stream_next(&s, &msg, &len), 1);
	KUNIT_EXPECT_EQ(test, len, 14);
	KUNIT_EXPECT_MEMEQ(test, msg, two, 14);
	kvfree(msg);
	KUNIT_ASSERT_EQ(test, sipc5_stream_next(&s, &msg, &len), 1);
	KUNIT_EXPECT_EQ(test, len, 6);
	KUNIT_EXPECT_EQ(test, msg[5], 2);
	kvfree(msg);
	/* three bytes of the third: not even its length yet */
	KUNIT_EXPECT_EQ(test, sipc5_stream_next(&s, &msg, &len), 0);
	KUNIT_EXPECT_EQ(test, s.have, 3);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, two + 23, 7), 0);
	KUNIT_ASSERT_EQ(test, sipc5_stream_next(&s, &msg, &len), 1);
	KUNIT_EXPECT_EQ(test, len, 10);
	KUNIT_EXPECT_MEMEQ(test, msg, two + 20, 10);
	kvfree(msg);

	/* one byte short of a message is not a message */
	rfs_msg(two, 10, 0x02, 4);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, two, 9), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_next(&s, &msg, &len), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, two + 9, 1), 0);
	KUNIT_ASSERT_EQ(test, sipc5_stream_next(&s, &msg, &len), 1);
	KUNIT_EXPECT_EQ(test, len, 10);
	kvfree(msg);

	/* a length below the header, and one above the limit: all dropped */
	rfs_msg(two, 5, 1, 1);
	/* judged once the whole header is there, not before */
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, two, 4), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_next(&s, &msg, &len), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, two + 4, 4), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_next(&s, &msg, &len), -EPROTO);
	KUNIT_EXPECT_EQ(test, s.have, 0);
	KUNIT_EXPECT_EQ(test, s.dropped, 1);
	put_unaligned_le32(SIPC5_MSG_MAX + 1, two);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, two, 8), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_next(&s, &msg, &len), -EPROTO);
	KUNIT_EXPECT_EQ(test, s.dropped, 2);
	put_unaligned_le32(SIPC5_MSG_MAX, two);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, two, 8), 0);
	KUNIT_EXPECT_EQ(test, sipc5_stream_next(&s, &msg, &len), 0);
	KUNIT_EXPECT_EQ(test, s.have, 8);

	/* the stream never holds more than its limit */
	s.have = SIPC5_STREAM_MAX - 4;
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, two, 5), -EMSGSIZE);
	KUNIT_EXPECT_EQ(test, s.have, 0);
	KUNIT_EXPECT_EQ(test, s.dropped, 3);
	KUNIT_EXPECT_EQ(test, sipc5_stream_feed(&s, two, 0), 0);
	KUNIT_EXPECT_PTR_EQ(test, s.buf, NULL);
	sipc5_stream_free(&s);
}

static void sbd_test_layout(struct kunit *test)
{
	struct sbd_layout *lay = kunit_kzalloc(test, sizeof(*lay), GFP_KERNEL);
	u8 *ipc = kvmalloc(IPC_SIZE, GFP_KERNEL);
	const struct sbd_ring *r;
	u32 g = SBD_DESC_START, rbd;

	KUNIT_ASSERT_NOT_NULL(test, ipc);
	memset(ipc, 0x5a, IPC_SIZE);
	KUNIT_ASSERT_EQ(test, sbd_build(ipc, IPC_SIZE, hero2lte_rings, 9, lay),
			0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ipc + g), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ipc + g + 4), 9);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ipc + g + 8),
			SBD_DESC_START + SBD_GDESC_SIZE);
	KUNIT_EXPECT_EQ(test, lay->desc_end, 27860);
	KUNIT_EXPECT_EQ(test, lay->buff_end, 0x10000 + 6324224);

	/* ring 0 UL: first buffers, first vectors */
	r = &lay->ring[0][SBD_UL];
	KUNIT_EXPECT_EQ(test, r->buf, SBD_BUFF_START);
	KUNIT_EXPECT_EQ(test, r->addr_v, SBD_DESC_START + SBD_GDESC_SIZE + 72);
	KUNIT_EXPECT_EQ(test, r->size_v, r->addr_v + 16 * 4);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ipc + r->addr_v + 4),
			SBD_BUFF_START + 4096);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ipc + r->size_v + 4), 0);
	KUNIT_EXPECT_EQ(test, lay->ring[0][SBD_DL].buf,
			SBD_BUFF_START + 16 * 4096);

	/* pointer arrays: UL rp, UL wp, DL rp, DL wp */
	KUNIT_EXPECT_EQ(test, lay->ring[7][SBD_UL].rp,
			SBD_DESC_START + SBD_GDESC_SIZE + 2 * 7);
	KUNIT_EXPECT_EQ(test, lay->ring[7][SBD_UL].wp,
			SBD_DESC_START + SBD_GDESC_SIZE + 2 * (9 + 7));
	KUNIT_EXPECT_EQ(test, lay->ring[7][SBD_DL].rp,
			SBD_DESC_START + SBD_GDESC_SIZE + 2 * (18 + 7));
	KUNIT_EXPECT_EQ(test, lay->ring[7][SBD_DL].wp,
			SBD_DESC_START + SBD_GDESC_SIZE + 2 * (27 + 7));
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + lay->ring[7][SBD_DL].wp),
			0);

	/* ring descriptor of ring 7 DL and its channel entry */
	rbd = g + 12 + SBD_MAX_RINGS * SBD_RB_CH_SIZE + 15 * SBD_RB_DESC_SIZE;
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + rbd), 10);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + rbd + 4), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + rbd + 6), 1);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ipc + rbd + 8), 0x81);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + rbd + 12), 256);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + rbd + 14), 7);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + rbd + 16), 2048);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ipc + g + 12 + 7 * 16 + 8),
			rbd);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ipc + g + 12 + 7 * 16 + 12),
			lay->ring[7][SBD_DL].addr_v);
	KUNIT_EXPECT_EQ(test, sbd_find_ring(lay, 245), 2);
	KUNIT_EXPECT_EQ(test, sbd_find_ring(lay, 12), -ENOENT);
	kvfree(ipc);
}

static void sbd_test_layout_reject(struct kunit *test)
{
	struct sbd_layout *lay = kunit_kzalloc(test, sizeof(*lay), GFP_KERNEL);
	struct sbd_ring_cfg cfg[2] = {
		{ 235, true, { 16, 16 }, { 4096, 4096 } },
		{ 235, true, { 16, 16 }, { 4096, 4096 } },
	};
	u8 *ipc = kvmalloc(IPC_SIZE, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, ipc);
	KUNIT_EXPECT_EQ(test, sbd_build(ipc, IPC_SIZE, cfg, 2, lay), -EINVAL);
	cfg[1].ch = 245;
	cfg[1].len[SBD_DL] = 1;
	KUNIT_EXPECT_EQ(test, sbd_build(ipc, IPC_SIZE, cfg, 2, lay), -EINVAL);
	cfg[1].len[SBD_DL] = 16;
	KUNIT_EXPECT_EQ(test, sbd_build(ipc, IPC_SIZE, cfg, 0, lay), -EINVAL);
	KUNIT_EXPECT_EQ(test, sbd_build(ipc, IPC_SIZE, cfg, SBD_MAX_RINGS + 1,
					lay), -EINVAL);
	/* buffers past the end of the region */
	KUNIT_EXPECT_EQ(test, sbd_build(ipc, 0x10000 + 64 * 4096 - 1, cfg, 2,
					lay), -ENOSPC);
	KUNIT_EXPECT_EQ(test, sbd_build(ipc, 0x10000 + 64 * 4096, cfg, 2, lay),
			0);
	/* vectors past the end of the descriptor area */
	cfg[0].len[SBD_DL] = 8000;
	cfg[0].size[SBD_DL] = 16;
	KUNIT_EXPECT_EQ(test, sbd_build(ipc, IPC_SIZE, cfg, 2, lay), -ENOSPC);
	kvfree(ipc);
}

static void sbd_test_rings(struct kunit *test)
{
	struct sbd_layout *lay = kunit_kzalloc(test, sizeof(*lay), GFP_KERNEL);
	struct sbd_ring_cfg cfg[2] = {
		{ 235, true, { 4, 4 }, { 64, 64 } },
		{ 10, false, { 4, 4 }, { 64, 64 } },
	};
	u8 *ipc = kvmalloc(IPC_SIZE, GFP_KERNEL);
	const struct sbd_ring *ul, *dl;
	struct sbd_rx_buf b;
	u8 big[65] = { 0 };
	int i;

	KUNIT_ASSERT_NOT_NULL(test, ipc);
	KUNIT_ASSERT_EQ(test, sbd_build(ipc, IPC_SIZE, cfg, 2, lay), 0);
	ul = &lay->ring[0][SBD_UL];
	dl = &lay->ring[0][SBD_DL];

	KUNIT_EXPECT_EQ(test, sbd_ring_space(ipc, ul), 3);
	for (i = 0; i < 3; i++)
		KUNIT_EXPECT_EQ(test, sbd_tx(ipc, ul, "hello", 5, 0), 0);
	KUNIT_EXPECT_EQ(test, sbd_tx(ipc, ul, "hello", 5, 0), -ENOSPC);
	KUNIT_EXPECT_EQ(test, sbd_ring_space(ipc, ul), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + ul->wp), 3);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ipc + ul->size_v + 8), 5);
	KUNIT_EXPECT_MEMEQ(test, ipc + ul->buf + 2 * 64, "hello", 5);
	KUNIT_EXPECT_EQ(test, sbd_tx(ipc, ul, big, 65, 0), -EMSGSIZE);
	KUNIT_EXPECT_EQ(test, sbd_tx(ipc, ul, big, 0, 0), -EMSGSIZE);
	KUNIT_EXPECT_EQ(test, sbd_tx(ipc, ul, big, 1, 10), -EINVAL);
	KUNIT_EXPECT_EQ(test, sbd_tx(ipc, dl, big, 1, 0), -EINVAL);
	/* the modem consumes two: room again, wrap around */
	put_unaligned_le16(2, ipc + ul->rp);
	KUNIT_EXPECT_EQ(test, sbd_ring_space(ipc, ul), 2);
	KUNIT_EXPECT_EQ(test, sbd_tx(ipc, ul, "a", 1, 0), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + ul->wp), 0);
	KUNIT_EXPECT_EQ(test, sbd_ring_space(ipc, ul), 1);
	KUNIT_EXPECT_EQ(test, sbd_tx(ipc, ul, "b", 1, 0), 0);
	KUNIT_EXPECT_EQ(test, sbd_ring_space(ipc, ul), 0);
	KUNIT_EXPECT_EQ(test, sbd_tx(ipc, ul, "c", 1, 0), -ENOSPC);

	/* packet data ring: channel in the upper half of the length */
	KUNIT_EXPECT_EQ(test, sbd_tx(ipc, &lay->ring[1][SBD_UL], "ip", 2, 12),
			0);
	KUNIT_EXPECT_EQ(test,
			get_unaligned_le32(ipc + lay->ring[1][SBD_UL].size_v),
			2 | 12 << 16);

	/* downlink */
	KUNIT_EXPECT_EQ(test, sbd_rx_peek(ipc, dl, &b), 0);
	memcpy(ipc + dl->buf + 3 * 64, "xyz", 3);
	put_unaligned_le32(3 | 0x0b0000, ipc + dl->size_v + 12);
	put_unaligned_le16(3, ipc + dl->rp);
	put_unaligned_le16(0, ipc + dl->wp);
	KUNIT_EXPECT_EQ(test, sbd_ring_pending(ipc, dl), 1);
	KUNIT_ASSERT_EQ(test, sbd_rx_peek(ipc, dl, &b), 1);
	KUNIT_EXPECT_EQ(test, b.len, 3);
	KUNIT_EXPECT_EQ(test, b.ps_ch, 0);
	KUNIT_EXPECT_MEMEQ(test, b.data, "xyz", 3);
	sbd_rx_consume(ipc, dl);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + dl->rp), 0);
	KUNIT_EXPECT_EQ(test, sbd_rx_peek(ipc, dl, &b), 0);

	/* PS ring keeps the channel */
	dl = &lay->ring[1][SBD_DL];
	put_unaligned_le32(40 | 13 << 16, ipc + dl->size_v);
	put_unaligned_le16(1, ipc + dl->wp);
	KUNIT_ASSERT_EQ(test, sbd_rx_peek(ipc, dl, &b), 1);
	KUNIT_EXPECT_EQ(test, b.ps_ch, 13);
	KUNIT_EXPECT_EQ(test, b.len, 40);

	/* broken values from the modem */
	put_unaligned_le32(65, ipc + dl->size_v);
	KUNIT_EXPECT_EQ(test, sbd_rx_peek(ipc, dl, &b), -EPROTO);
	put_unaligned_le16(4, ipc + dl->wp);
	KUNIT_EXPECT_EQ(test, sbd_rx_peek(ipc, dl, &b), -EPROTO);
	KUNIT_EXPECT_EQ(test, sbd_ring_pending(ipc, dl), -EPROTO);
	put_unaligned_le16(9, ipc + ul->rp);
	KUNIT_EXPECT_EQ(test, sbd_tx(ipc, ul, "a", 1, 0), -EPROTO);
	KUNIT_EXPECT_EQ(test, sbd_ring_space(ipc, ul), -EPROTO);
	put_unaligned_le16(7, ipc + dl->rp);
	sbd_rx_consume(ipc, dl);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(ipc + dl->rp), 7);
	kvfree(ipc);
}

/* ---- image table ---- */

static void toc_put(u8 *img, int i, const char *name, u32 off, u32 load,
		    u32 size)
{
	u8 *e = img + i * 32;

	memset(e, 0, 32);
	memcpy(e, name, strlen(name));
	put_unaligned_le32(off, e + 12);
	put_unaligned_le32(load, e + 16);
	put_unaligned_le32(size, e + 20);
}

static u8 *toc_image(struct kunit *test, size_t size)
{
	u8 *img = kunit_kzalloc(test, size, GFP_KERNEL);

	toc_put(img, 0, "TOC", 0, 0, 0x200);
	toc_put(img, 1, "BOOT", 0x200, 0x40000000, 0x2564);
	toc_put(img, 2, "MAIN", 0x2780, 0x40010000, 0x1000);
	toc_put(img, 3, "NV", 0, 0x47ee0000, 0x100000);
	toc_put(img, 4, "OFFSET", 0x7aa00, 0, 0x85600);
	return img;
}

static void toc_test_parse(struct kunit *test)
{
	struct shannon_toc toc;
	size_t size = 0x4000;
	u8 *img = toc_image(test, size);

	KUNIT_ASSERT_EQ(test, shannon_toc_parse(img, size, &toc), 0);
	KUNIT_EXPECT_EQ(test, toc.boot.file_off, 0x200);
	KUNIT_EXPECT_EQ(test, toc.boot.rgn_off, 0);
	KUNIT_EXPECT_EQ(test, toc.boot.size, 0x2564);
	KUNIT_EXPECT_EQ(test, toc.main.rgn_off, 0x10000);
	KUNIT_EXPECT_EQ(test, toc.nv.rgn_off, 0x7ee0000);
	KUNIT_EXPECT_EQ(test, toc.nv.size, 0x100000);

	/* MAIN past the end of the file */
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, 0x377f, &toc), -EINVAL);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, 0x3780, &toc), 0);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, 0x1ff, &toc), -EINVAL);
}

static void toc_test_reject(struct kunit *test)
{
	struct shannon_toc toc;
	size_t size = 0x4000;
	u8 *img;

	img = toc_image(test, size);
	img[0] = 'X';
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);

	img = toc_image(test, size);
	toc_put(img, 3, "NV", 0, 0x47ee0000, 0x80000);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);

	img = toc_image(test, size);
	toc_put(img, 3, "NV", 0, 0x47f00001, 0x100000);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);

	img = toc_image(test, size);
	toc_put(img, 3, "NVX", 0, 0x47ee0000, 0x100000);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);
	/* no NV entry at all */
	img = toc_image(test, size);
	toc_put(img, 3, "OTHER", 0, 0x47ee0000, 0x100000);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);

	img = toc_image(test, size);
	toc_put(img, 1, "BOOT", 0x200, 0x40001000, 0x2564);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);

	img = toc_image(test, size);
	toc_put(img, 2, "MAIN", 0x2780, 0x40002000, 0x1000);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);

	img = toc_image(test, size);
	toc_put(img, 2, "MAIN", 0x2780, 0x3fff0000, 0x1000);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);

	img = toc_image(test, size);
	toc_put(img, 2, "MAIN", 0x100, 0x40010000, 0x1000);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);

	img = toc_image(test, size);
	toc_put(img, 5, "BOOT", 0x200, 0x40000000, 0x2564);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);

	img = toc_image(test, size);
	toc_put(img, 2, "MAIN", 0x2780, 0x40010000, 0);
	KUNIT_EXPECT_EQ(test, shannon_toc_parse(img, size, &toc), -EINVAL);
}

/* ---- allow list ---- */

struct fake_cp {
	u32 ctrl[2];		/* S, NS */
	int n_smc, n_pmu;
	unsigned long call[16][4];
	u32 pmu[8];
	unsigned long read_err;
	unsigned long write_res;
	unsigned long sec_res;
};

static void fake_smc(void *ctx, unsigned long x0, unsigned long x1,
		     unsigned long x2, unsigned long x3,
		     struct shannon_smc_res *res)
{
	struct fake_cp *f = ctx;

	if (f->n_smc < 16) {
		f->call[f->n_smc][0] = x0;
		f->call[f->n_smc][1] = x1;
		f->call[f->n_smc][2] = x2;
		f->call[f->n_smc][3] = x3;
	}
	f->n_smc++;
	if (x0 == SHANNON_SMC_CAL) {
		res->a2 = 0x12345678;
		return;
	}
	if (x1 == SHANNON_SMC_CP_READ)
		res->a0 = f->read_err ? f->read_err :
			  (unsigned long)f->ctrl[x3] << 16;
	else if (x1 == SHANNON_SMC_CP_WRITE && f->write_res)
		res->a0 = f->write_res;
	else if (x1 == SHANNON_SMC_CP_WRITE)
		f->ctrl[x3] = x2;
	else
		res->a0 = f->sec_res;
}

static int fake_pmu(void *ctx, u32 reg, u32 val)
{
	struct fake_cp *f = ctx;

	if (f->n_pmu < 8)
		f->pmu[f->n_pmu] = reg | (val ? 0x80000000 : 0);
	f->n_pmu++;
	return 0;
}

static const struct shannon_ctl_ops fake_ops = {
	.smc = fake_smc,
	.pmu_write = fake_pmu,
};

static void ctl_init(struct shannon_ctl *c, struct fake_cp *f, bool reset)
{
	memset(f, 0, sizeof(*f));
	c->ops = &fake_ops;
	c->ctx = f;
	c->allow_reset = reset;
	c->boot_max = SHANNON_BOOT_RGN;
}

static void ctl_test_sequences(struct kunit *test)
{
	struct shannon_ctl c;
	struct fake_cp f;
	u32 cal = 0;

	/* off: power on, then start */
	ctl_init(&c, &f, false);
	f.ctrl[SHANNON_CTRL_NS] = 0x20;
	KUNIT_ASSERT_EQ(test, shannon_cp_on(&c), 0);
	KUNIT_EXPECT_EQ(test, f.n_smc, 5);
	KUNIT_EXPECT_EQ(test, f.call[2][1], SHANNON_SMC_CP_WRITE);
	KUNIT_EXPECT_EQ(test, f.call[2][2], 0x22);
	KUNIT_EXPECT_EQ(test, f.call[2][3], SHANNON_CTRL_NS);
	KUNIT_EXPECT_EQ(test, f.call[4][2], SHANNON_CP_START);
	KUNIT_EXPECT_EQ(test, f.call[4][3], SHANNON_CTRL_S);
	KUNIT_EXPECT_EQ(test, f.ctrl[SHANNON_CTRL_NS], 0x22);

	/* already powered: only start */
	f.n_smc = 0;
	f.ctrl[SHANNON_CTRL_S] = 0;
	KUNIT_ASSERT_EQ(test, shannon_cp_on(&c), 0);
	KUNIT_EXPECT_EQ(test, f.n_smc, 3);
	KUNIT_EXPECT_EQ(test, f.ctrl[SHANNON_CTRL_S], SHANNON_CP_START);

	f.n_smc = 0;
	KUNIT_ASSERT_EQ(test, shannon_cp_off(&c), 0);
	KUNIT_EXPECT_EQ(test, f.ctrl[SHANNON_CTRL_NS], 0x20);

	KUNIT_ASSERT_EQ(test, shannon_cp_clear_active(&c), 0);
	KUNIT_EXPECT_EQ(test, f.ctrl[SHANNON_CTRL_NS], 0x60);
	KUNIT_ASSERT_EQ(test, shannon_cp_clear_reset_req(&c), 0);
	KUNIT_EXPECT_EQ(test, f.ctrl[SHANNON_CTRL_NS], 0x160);

	/* reset is off by default: nothing at all is written */
	f.n_smc = 0;
	KUNIT_EXPECT_EQ(test, shannon_cp_reset(&c), -EPERM);
	KUNIT_EXPECT_EQ(test, f.n_smc, 0);
	KUNIT_EXPECT_EQ(test, f.n_pmu, 0);

	ctl_init(&c, &f, true);
	KUNIT_ASSERT_EQ(test, shannon_cp_reset(&c), 0);
	KUNIT_EXPECT_EQ(test, f.n_pmu, 6);
	KUNIT_EXPECT_EQ(test, f.pmu[0], 0x280);
	KUNIT_EXPECT_EQ(test, f.pmu[5], 0x11d8);
	KUNIT_EXPECT_EQ(test, f.ctrl[SHANNON_CTRL_NS], SHANNON_CP_RESET_SET);

	/* a failed read writes nothing */
	ctl_init(&c, &f, false);
	f.read_err = 3;
	KUNIT_EXPECT_EQ(test, shannon_cp_on(&c), -EIO);
	KUNIT_EXPECT_EQ(test, f.n_smc, 1);

	ctl_init(&c, &f, false);
	KUNIT_EXPECT_EQ(test, shannon_cp_reinit(&c), 0);
	KUNIT_EXPECT_EQ(test, f.call[0][1], SHANNON_SMC_CP_REINIT);
	KUNIT_EXPECT_EQ(test, shannon_cp_verify(&c, 0x2564, 0x262b2b4), 0);
	KUNIT_EXPECT_EQ(test, f.call[1][2], 0x2564);
	KUNIT_EXPECT_EQ(test, f.call[1][3], 0x262b2b4);
	KUNIT_EXPECT_EQ(test, shannon_cp_verify(&c, 0, 1), -EPERM);
	KUNIT_EXPECT_EQ(test, shannon_read_cal(&c, &cal), 0);
	KUNIT_EXPECT_EQ(test, cal, 0x1234);
	KUNIT_EXPECT_EQ(test, f.n_smc, 3);

	/* a value outside the list stops before the write call */
	ctl_init(&c, &f, false);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_update(&c, SHANNON_CTRL_NS,
						  SHANNON_CP_START, true),
			-EPERM);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_update(&c, SHANNON_CTRL_S,
						  SHANNON_CP_PWRON, true),
			-EPERM);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_update(&c, SHANNON_CTRL_NS,
						  SHANNON_CP_RESET_SET, true),
			-EPERM);
	KUNIT_EXPECT_EQ(test, f.n_smc, 3);
	KUNIT_EXPECT_EQ(test, f.call[0][1], SHANNON_SMC_CP_READ);
	KUNIT_EXPECT_EQ(test, f.call[2][1], SHANNON_SMC_CP_READ);
	KUNIT_EXPECT_EQ(test, f.ctrl[SHANNON_CTRL_NS], 0);
	KUNIT_EXPECT_EQ(test, f.ctrl[SHANNON_CTRL_S], 0);

	/* any result but 0 of a write is a failure, of either sign */
	ctl_init(&c, &f, false);
	f.write_res = 1;
	KUNIT_EXPECT_EQ(test, shannon_cp_on(&c), -EIO);
	/* two reads, the refused write, and no start after it */
	KUNIT_EXPECT_EQ(test, f.n_smc, 3);
	ctl_init(&c, &f, false);
	f.write_res = 0xffffffff;
	KUNIT_EXPECT_EQ(test, shannon_cp_off(&c), -EIO);

	/* the image check and the memory setup report their result */
	ctl_init(&c, &f, false);
	f.sec_res = 5;
	KUNIT_EXPECT_EQ(test, shannon_cp_reinit(&c), -EIO);
	KUNIT_EXPECT_EQ(test, shannon_cp_verify(&c, 0x2564, 0x1000),
			-EKEYREJECTED);
}

static void ctl_test_allow_list(struct kunit *test)
{
	struct shannon_ctl c;
	struct fake_cp f;
	const u32 S = SHANNON_CTRL_S, NS = SHANNON_CTRL_NS;

	ctl_init(&c, &f, false);
	/* calls */
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 1, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 5, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000701, 3, 0, 0), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 3, 0, 2), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 3, 1, 0), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 3, 0, 1), 1);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 2, 0, 0), 1);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 2, 1, 0), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 4, 0x10000,
						  1), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 4, 2, 2), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 0,
						  SHANNON_BOOT_RGN + 1, 1), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 0, 1,
						  SHANNON_BOOT_RGN + 1), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82000700, 0, 1, 0), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82001014, 0, 0x2002,
						  0x1c), 1);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82001014, 0, 0x2002,
						  0x1d), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82001014, 1, 0x2002,
						  0x1c), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0x82001014, 0, 0x2003,
						  0x1c), 0);
	KUNIT_EXPECT_EQ(test, shannon_smc_allowed(&c, 0xc2000700, 3, 0, 1), 0);

	/* values */
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0x20, 0x22), 1);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0x22, 0x20), 1);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0, 0x40), 1);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0, 0x100), 1);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, S, 0, 0x08), 1);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0, 0x04), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0, 0x08), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0, 0x20), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0, 0x80), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0, 0x42), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0x22, 0x02), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, S, 0x08, 0x00), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, S, 0, 0x02), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, 2, 0, 0x08), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, 2, 0, 0x02), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, 2, 0, 0x40), 0);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0x10000,
							 0x10002), 0);
	c.allow_reset = true;
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, NS, 0, 0x04), 1);
	KUNIT_EXPECT_EQ(test, shannon_ctrl_write_allowed(&c, S, 0, 0x04), 0);
}

static void ctl_test_values(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, shannon_info_value(9, false), 9);
	KUNIT_EXPECT_EQ(test, shannon_info_value(9, true), 0x109);
	KUNIT_EXPECT_EQ(test, shannon_cmd(SHANNON_CMD_PIF_INIT_DONE), 0xcd);
	KUNIT_EXPECT_EQ(test, shannon_cmd(SHANNON_CMD_INIT_END), 0xc2);
}

static void circ_test(struct kunit *test)
{
	u8 *ipc = kunit_kzalloc(test, 256, GFP_KERNEL);
	u8 out[32];

	/* queue of 16 bytes at 64, head at 0, tail at 4 */
	KUNIT_EXPECT_EQ(test, shannon_circ_put(ipc, 0, 4, 64, 16,
					       (const u8 *)"0123456789", 10), 0);
	KUNIT_EXPECT_EQ(test, shannon_circ_get(ipc, 0, 4, 64, 16, out, 6), 6);
	KUNIT_EXPECT_MEMEQ(test, out, "012345", 6);
	/* wraps */
	KUNIT_EXPECT_EQ(test, shannon_circ_put(ipc, 0, 4, 64, 16,
					       (const u8 *)"abcdefghijk", 11), 0);
	KUNIT_EXPECT_EQ(test, shannon_circ_put(ipc, 0, 4, 64, 16,
					       (const u8 *)"z", 1), -ENOSPC);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(ipc), 5);
	KUNIT_EXPECT_EQ(test, shannon_circ_get(ipc, 0, 4, 64, 16, out, 32), 15);
	KUNIT_EXPECT_MEMEQ(test, out, "6789abcdefghijk", 15);
	KUNIT_EXPECT_EQ(test, shannon_circ_get(ipc, 0, 4, 64, 16, out, 32), 0);
	put_unaligned_le32(16, ipc);
	KUNIT_EXPECT_EQ(test, shannon_circ_get(ipc, 0, 4, 64, 16, out, 32),
			-EPROTO);
	KUNIT_EXPECT_EQ(test, shannon_circ_put(ipc, 0, 4, 64, 16,
					       (const u8 *)"z", 1), -EPROTO);
}

static struct kunit_case shannon_cases[] = {
	KUNIT_CASE(sipc5_test_boot_frame),
	KUNIT_CASE(sipc5_test_roundtrip),
	KUNIT_CASE(sipc5_test_reject),
	KUNIT_CASE(sipc5_test_reasm),
	KUNIT_CASE(sipc5_test_stream),
	KUNIT_CASE(sbd_test_layout),
	KUNIT_CASE(sbd_test_layout_reject),
	KUNIT_CASE(sbd_test_rings),
	KUNIT_CASE(toc_test_parse),
	KUNIT_CASE(toc_test_reject),
	KUNIT_CASE(ctl_test_sequences),
	KUNIT_CASE(ctl_test_allow_list),
	KUNIT_CASE(ctl_test_values),
	KUNIT_CASE(circ_test),
	{}
};

static struct kunit_suite shannon_suite = {
	.name = "samsung-shannon",
	.test_cases = shannon_cases,
};

kunit_test_suite(shannon_suite);

MODULE_IMPORT_NS("EXPORTED_FOR_KUNIT_TESTING");
MODULE_DESCRIPTION("KUnit tests for the Samsung Shannon modem helpers");
MODULE_LICENSE("GPL");
