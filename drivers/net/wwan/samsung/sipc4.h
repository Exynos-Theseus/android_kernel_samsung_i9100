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
#define SIPC4_RAW_HDR_LEN	6

/* Bytes a RAW frame adds in front of and behind the IP packet */
#define SIPC4_RAW_HEADROOM	(1 + SIPC4_RAW_HDR_LEN)
#define SIPC4_RAW_TAILROOM	1
/* Largest IP packet accepted in a RAW frame, either way (not documented) */
#define SIPC4_RAW_PAYLOAD_MAX	(16 * 1024)
#define SIPC4_RAW_CH_MAX	0x1f

/* PDP contexts and their RAW channels on the XMM626x */
#define SIPC4_PDP_CID_FIRST	1
#define SIPC4_PDP_CID_LAST	3
#define SIPC4_PDP_CH_BASE	9	/* channel = SIPC4_PDP_CH_BASE + cid */

/* Flow control commands of the CMD pipe */
#define SIPC4_CMD_SUSPEND	0x00ca
#define SIPC4_CMD_RESUME	0x00cb

/* An FMT message carries its own u16 length, so it can never be larger. */
#define SIPC4_FMT_MSG_MAX	U16_MAX
/* Largest RFS frame accepted from the modem (size not documented). */
#define SIPC4_RFS_FRAME_MAX	(128 * 1024)

enum sipc4_channel {
	SIPC4_CH_FMT,
	SIPC4_CH_RFS,
	SIPC4_CH_RAW,
};

enum sipc4_flow {
	SIPC4_FLOW_NONE,
	SIPC4_FLOW_SUSPEND,
	SIPC4_FLOW_RESUME,
};

/**
 * typedef sipc4_deliver_t - called for every complete message
 * @ctx: context given to sipc4_rx_init()
 * @msg: the message (FMT: the FMT message; RFS: RFS header and payload;
 *	 RAW: RAW header and IP packet)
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
	u8 hdr[SIPC4_RAW_HDR_LEN];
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

int sipc4_raw_wrap(u8 *head, u8 *tail, unsigned int channel,
		   size_t payload_len);
int sipc4_raw_parse(const u8 *msg, size_t len, unsigned int *channel,
		    const u8 **payload, size_t *payload_len);
int sipc4_pdp_channel(u32 cid);
int sipc4_pdp_cid(unsigned int channel);
enum sipc4_flow sipc4_flow_parse(const u8 *buf, size_t len,
				 unsigned int *unknown);

#endif
