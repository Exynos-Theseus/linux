/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Shared buffer descriptor (SBD) rings in the IPC region of a Samsung
 * Shannon modem that shares memory with the application processor.
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#ifndef _SAMSUNG_SBD_H
#define _SAMSUNG_SBD_H

#include <linux/types.h>

/* Offsets from the start of the IPC region */
#define SBD_DESC_START		0x800
#define SBD_DESC_END		0xf800	/* the SR info area follows */
#define SBD_BUFF_START		0x10000

#define SBD_MAX_RINGS		32
#define SBD_VERSION		1
#define SBD_SIG_MASK		0x81	/* INT_VALID | SEND_DATA */

/* Packed sizes of the descriptor structures in shared memory */
#define SBD_RB_DESC_SIZE	20
#define SBD_RB_CH_SIZE		16
#define SBD_GDESC_SIZE		(12 + SBD_MAX_RINGS * SBD_RB_CH_SIZE + \
				 SBD_MAX_RINGS * 2 * SBD_RB_DESC_SIZE)

enum sbd_dir {
	SBD_UL = 0,	/* AP to CP */
	SBD_DL = 1,	/* CP to AP */
};

struct sbd_ring_cfg {
	u8 ch;			/* SIPC 5 channel */
	bool hdr;		/* buffers carry SIPC 5 frames */
	u16 len[2];		/* buffers per direction */
	u16 size[2];		/* bytes per buffer */
};

/* Where one ring lives, all offsets from the start of the IPC region */
struct sbd_ring {
	u8 id;
	u8 ch;
	u8 dir;
	bool hdr;
	u16 len;
	u16 size;
	u32 rp;			/* u16 read pointer */
	u32 wp;			/* u16 write pointer */
	u32 addr_v;		/* u32[len] buffer offsets */
	u32 size_v;		/* u32[len] buffer lengths */
	u32 buf;		/* first buffer */
};

struct sbd_layout {
	unsigned int n;
	struct sbd_ring ring[SBD_MAX_RINGS][2];
	u32 desc_end;
	u32 buff_end;
};

int sbd_build(u8 *ipc, size_t ipc_size, const struct sbd_ring_cfg *cfg,
	      unsigned int n, struct sbd_layout *lay);

int sbd_ring_space(const u8 *ipc, const struct sbd_ring *r);
int sbd_ring_pending(const u8 *ipc, const struct sbd_ring *r);
int sbd_tx(u8 *ipc, const struct sbd_ring *r, const void *data, size_t len,
	   u8 ps_ch);

struct sbd_rx_buf {
	const u8 *data;
	u16 len;
	u8 ps_ch;		/* upper bits of the length word, PS rings */
};

int sbd_rx_peek(const u8 *ipc, const struct sbd_ring *r,
		struct sbd_rx_buf *b);
void sbd_rx_consume(u8 *ipc, const struct sbd_ring *r);

int sbd_find_ring(const struct sbd_layout *lay, u8 ch);

#endif
