/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Samsung IPC 4 link framing
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#ifndef _SAMSUNG_SIPC4_H
#define _SAMSUNG_SIPC4_H

#include <linux/gfp.h>
#include <linux/types.h>

#define SIPC4_FRAME_START	0x7f
#define SIPC4_FRAME_END		0x7e

#define SIPC4_FMT_HDR_LEN	3
#define SIPC4_RFS_HDR_LEN	6

/* An FMT message carries its own u16 length, so it can never be larger. */
#define SIPC4_FMT_MSG_MAX	U16_MAX
/* Largest RFS frame accepted from the modem (size not documented). */
#define SIPC4_RFS_FRAME_MAX	(128 * 1024)

enum sipc4_channel {
	SIPC4_CH_FMT,
	SIPC4_CH_RFS,
};

/**
 * typedef sipc4_deliver_t - called for every complete message
 * @ctx: context given to sipc4_rx_init()
 * @msg: the message (FMT: the FMT message; RFS: RFS header and payload)
 * @len: length of @msg
 *
 * Called from the context that fed the data, which may be atomic.
 */
typedef void (*sipc4_deliver_t)(void *ctx, const u8 *msg, size_t len);

struct sipc4_rx {
	enum sipc4_channel ch;
	sipc4_deliver_t deliver;
	void *ctx;

	enum {
		SIPC4_RX_START,
		SIPC4_RX_HDR,
		SIPC4_RX_BODY,
		SIPC4_RX_END,
	} state;
	u8 hdr[SIPC4_RFS_HDR_LEN];
	unsigned int hdr_have;
	u32 body_len;		/* bytes after the link header */
	u8 *body;		/* frame buffer: link header + body */
	size_t body_cap;
	size_t body_have;

	/* FMT fragment reassembly, one buffer per fragment group id */
	u8 *frag[128];
	size_t frag_len[128];

	/* statistics */
	unsigned int dropped;
};

int sipc4_rx_init(struct sipc4_rx *rx, enum sipc4_channel ch,
		  sipc4_deliver_t deliver, void *ctx);
void sipc4_rx_free(struct sipc4_rx *rx);
void sipc4_rx_reset(struct sipc4_rx *rx);
void sipc4_rx_feed(struct sipc4_rx *rx, const u8 *data, size_t len, gfp_t gfp);

size_t sipc4_frame_len(enum sipc4_channel ch, size_t msg_len);
int sipc4_encode(enum sipc4_channel ch, const u8 *msg, size_t msg_len,
		 u8 *out, size_t out_len);

#endif
