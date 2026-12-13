// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung IPC 4 link framing
 *
 * Every frame is START, a link header, the body and END. The link header
 * depends on the channel:
 *
 *   FMT  u16 length, u8 control             (length includes the header)
 *   RFS  u32 length, u8 command, u8 id      (this is the RFS message header)
 *   RAW  u32 length, u8 channel, u8 control (the body is one IP packet)
 *
 * The FMT control byte splits a long message into fragments: bit 7 set
 * means more fragments follow, bits 0-6 identify the fragment group.
 *
 * The receive side is a byte-oriented state machine, because a USB
 * transfer may hold several frames and a frame may span several
 * transfers. On any framing error it drops the frame and looks for the
 * next START byte.
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#include <linux/export.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "sipc4.h"

static unsigned int sipc4_hdr_len(enum sipc4_channel ch)
{
	return ch == SIPC4_CH_FMT ? SIPC4_FMT_HDR_LEN : SIPC4_RFS_HDR_LEN;
}

/* RFS and RAW keep their link header in the buffer and pass it on. */
static bool sipc4_keeps_hdr(enum sipc4_channel ch)
{
	return ch != SIPC4_CH_FMT;
}

static size_t sipc4_body_cap(enum sipc4_channel ch)
{
	switch (ch) {
	case SIPC4_CH_FMT:
		return SIPC4_FMT_MSG_MAX - SIPC4_FMT_HDR_LEN;
	case SIPC4_CH_RAW:
		return SIPC4_RAW_HDR_LEN + SIPC4_RAW_PAYLOAD_MAX;
	default:
		return SIPC4_RFS_FRAME_MAX;
	}
}

int sipc4_rx_init(struct sipc4_rx *rx, enum sipc4_channel ch,
		  sipc4_deliver_t deliver, void *ctx)
{
	memset(rx, 0, sizeof(*rx));
	rx->ch = ch;
	rx->deliver = deliver;
	rx->ctx = ctx;
	rx->body_cap = sipc4_body_cap(ch);
	rx->body = kvmalloc(rx->body_cap, GFP_KERNEL);
	if (!rx->body)
		return -ENOMEM;
	return 0;
}
EXPORT_SYMBOL_GPL(sipc4_rx_init);

static void sipc4_frag_free_all(struct sipc4_rx *rx)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(rx->frag); i++) {
		kfree(rx->frag[i]);
		rx->frag[i] = NULL;
		rx->frag_len[i] = 0;
	}
}

void sipc4_rx_reset(struct sipc4_rx *rx)
{
	rx->state = SIPC4_RX_START;
	rx->hdr_have = 0;
	rx->body_have = 0;
	sipc4_frag_free_all(rx);
}
EXPORT_SYMBOL_GPL(sipc4_rx_reset);

void sipc4_rx_free(struct sipc4_rx *rx)
{
	sipc4_frag_free_all(rx);
	kvfree(rx->body);
	rx->body = NULL;
}
EXPORT_SYMBOL_GPL(sipc4_rx_free);

static void sipc4_drop(struct sipc4_rx *rx)
{
	rx->dropped++;
	rx->state = SIPC4_RX_START;
	rx->hdr_have = 0;
	rx->body_have = 0;
}

/* The link header is complete: check the length and size the body. */
static bool sipc4_parse_hdr(struct sipc4_rx *rx)
{
	unsigned int hdr_len = sipc4_hdr_len(rx->ch);
	u32 len;

	if (rx->ch == SIPC4_CH_FMT)
		len = get_unaligned_le16(rx->hdr);
	else
		len = get_unaligned_le32(rx->hdr);

	if (len <= hdr_len)
		return false;
	rx->body_len = len - hdr_len;

	if (sipc4_keeps_hdr(rx->ch)) {
		if (len > rx->body_cap)
			return false;
		/* Keep the header, it belongs to the message. */
		memcpy(rx->body, rx->hdr, hdr_len);
		rx->body_have = hdr_len;
	} else {
		if (rx->body_len > rx->body_cap)
			return false;
		rx->body_have = 0;
	}
	return true;
}

static void sipc4_fmt_complete(struct sipc4_rx *rx, gfp_t gfp)
{
	u8 control = rx->hdr[2];
	unsigned int id = control & 0x7f;
	bool more = control & 0x80;
	size_t total;
	u8 *buf;

	if (!more && !rx->frag[id]) {
		rx->deliver(rx->ctx, rx->body, rx->body_have);
		return;
	}

	total = rx->frag_len[id] + rx->body_have;
	if (total > SIPC4_FMT_MSG_MAX) {
		kfree(rx->frag[id]);
		rx->frag[id] = NULL;
		rx->frag_len[id] = 0;
		rx->dropped++;
		return;
	}

	buf = krealloc(rx->frag[id], total, gfp | __GFP_NOWARN);
	if (!buf) {
		kfree(rx->frag[id]);
		rx->frag[id] = NULL;
		rx->frag_len[id] = 0;
		rx->dropped++;
		return;
	}
	memcpy(buf + rx->frag_len[id], rx->body, rx->body_have);
	rx->frag[id] = buf;
	rx->frag_len[id] = total;

	if (more)
		return;

	rx->deliver(rx->ctx, buf, total);
	kfree(buf);
	rx->frag[id] = NULL;
	rx->frag_len[id] = 0;
}

static void sipc4_complete(struct sipc4_rx *rx, gfp_t gfp)
{
	if (rx->ch == SIPC4_CH_FMT)
		sipc4_fmt_complete(rx, gfp);
	else
		rx->deliver(rx->ctx, rx->body, rx->body_have);
	rx->state = SIPC4_RX_START;
	rx->hdr_have = 0;
	rx->body_have = 0;
}

void sipc4_rx_feed(struct sipc4_rx *rx, const u8 *data, size_t len, gfp_t gfp)
{
	unsigned int hdr_len = sipc4_hdr_len(rx->ch);
	size_t want, n;

	while (len) {
		switch (rx->state) {
		case SIPC4_RX_START:
			if (*data == SIPC4_FRAME_START) {
				rx->state = SIPC4_RX_HDR;
				rx->hdr_have = 0;
			}
			data++;
			len--;
			break;

		case SIPC4_RX_HDR:
			n = min_t(size_t, len, hdr_len - rx->hdr_have);
			memcpy(rx->hdr + rx->hdr_have, data, n);
			rx->hdr_have += n;
			data += n;
			len -= n;
			if (rx->hdr_have < hdr_len)
				break;
			if (!sipc4_parse_hdr(rx)) {
				sipc4_drop(rx);
				break;
			}
			rx->state = SIPC4_RX_BODY;
			break;

		case SIPC4_RX_BODY:
			want = rx->body_len;
			if (sipc4_keeps_hdr(rx->ch))
				want += hdr_len;
			n = min_t(size_t, len, want - rx->body_have);
			memcpy(rx->body + rx->body_have, data, n);
			rx->body_have += n;
			data += n;
			len -= n;
			if (rx->body_have == want)
				rx->state = SIPC4_RX_END;
			break;

		case SIPC4_RX_END:
			if (*data != SIPC4_FRAME_END) {
				/* Look at this byte again, it may be a START. */
				sipc4_drop(rx);
				break;
			}
			data++;
			len--;
			sipc4_complete(rx, gfp);
			break;
		}
	}
}
EXPORT_SYMBOL_GPL(sipc4_rx_feed);

/**
 * sipc4_frame_len - size of the frame that carries a message
 * @ch: channel
 * @msg_len: length of the message given to sipc4_encode()
 */
size_t sipc4_frame_len(enum sipc4_channel ch, size_t msg_len)
{
	if (ch == SIPC4_CH_FMT)
		return 1 + SIPC4_FMT_HDR_LEN + msg_len + 1;
	return 1 + msg_len + 1;
}
EXPORT_SYMBOL_GPL(sipc4_frame_len);

/**
 * sipc4_encode - wrap one message in a frame
 * @ch: channel
 * @msg: FMT message, or RFS header and payload
 * @msg_len: length of @msg
 * @out: output buffer
 * @out_len: size of @out
 *
 * The length field at the start of the message must match @msg_len.
 * Long FMT messages are not split into fragments.
 *
 * Return: the frame length, or a negative error code.
 */
int sipc4_encode(enum sipc4_channel ch, const u8 *msg, size_t msg_len,
		 u8 *out, size_t out_len)
{
	size_t frame_len = sipc4_frame_len(ch, msg_len);
	u8 *p = out;

	/* RAW frames are built around the packet, see sipc4_raw_wrap() */
	if (ch != SIPC4_CH_FMT && ch != SIPC4_CH_RFS)
		return -EINVAL;
	if (out_len < frame_len)
		return -ENOSPC;

	if (ch == SIPC4_CH_FMT) {
		/* FMT message header: u16 length and five more bytes */
		if (msg_len < 7 || msg_len > SIPC4_FMT_MSG_MAX - SIPC4_FMT_HDR_LEN)
			return -EMSGSIZE;
		if (get_unaligned_le16(msg) != msg_len)
			return -EINVAL;
		*p++ = SIPC4_FRAME_START;
		put_unaligned_le16(msg_len + SIPC4_FMT_HDR_LEN, p);
		p += 2;
		*p++ = 0;	/* control: not fragmented */
	} else {
		if (msg_len < SIPC4_RFS_HDR_LEN || msg_len > SIPC4_RFS_FRAME_MAX)
			return -EMSGSIZE;
		if (get_unaligned_le32(msg) != msg_len)
			return -EINVAL;
		*p++ = SIPC4_FRAME_START;
	}
	memcpy(p, msg, msg_len);
	p += msg_len;
	*p++ = SIPC4_FRAME_END;

	return p - out;
}
EXPORT_SYMBOL_GPL(sipc4_encode);

/**
 * sipc4_raw_wrap - write the framing around one IP packet
 * @head: SIPC4_RAW_HEADROOM bytes right in front of the packet
 * @tail: SIPC4_RAW_TAILROOM bytes right behind the packet
 * @channel: RAW channel, 0 to SIPC4_RAW_CH_MAX
 * @payload_len: length of the IP packet
 *
 * The packet stays where it is, so that a network buffer can be sent
 * without a copy.
 *
 * Return: 0, or -EINVAL for a bad channel or -EMSGSIZE for a bad length.
 */
int sipc4_raw_wrap(u8 *head, u8 *tail, unsigned int channel,
		   size_t payload_len)
{
	if (channel > SIPC4_RAW_CH_MAX)
		return -EINVAL;
	if (!payload_len || payload_len > SIPC4_RAW_PAYLOAD_MAX)
		return -EMSGSIZE;

	head[0] = SIPC4_FRAME_START;
	put_unaligned_le32(payload_len + SIPC4_RAW_HDR_LEN, head + 1);
	head[5] = channel;
	head[6] = 0;	/* control */
	tail[0] = SIPC4_FRAME_END;
	return 0;
}
EXPORT_SYMBOL_GPL(sipc4_raw_wrap);

/**
 * sipc4_raw_parse - split a received RAW message
 * @msg: RAW header and IP packet, as passed to the deliver callback
 * @len: length of @msg
 * @channel: set to the RAW channel
 * @payload: set to the start of the IP packet
 * @payload_len: set to the length of the IP packet
 *
 * Return: 0, or -EBADMSG if the header does not describe @msg.
 */
int sipc4_raw_parse(const u8 *msg, size_t len, unsigned int *channel,
		    const u8 **payload, size_t *payload_len)
{
	if (len <= SIPC4_RAW_HDR_LEN || get_unaligned_le32(msg) != len)
		return -EBADMSG;

	*channel = msg[4];
	*payload = msg + SIPC4_RAW_HDR_LEN;
	*payload_len = len - SIPC4_RAW_HDR_LEN;
	return 0;
}
EXPORT_SYMBOL_GPL(sipc4_raw_parse);

/**
 * sipc4_pdp_channel - RAW channel of a PDP context
 * @cid: PDP context ID
 *
 * Return: the channel, or -EINVAL if the modem has no such context.
 */
int sipc4_pdp_channel(u32 cid)
{
	if (cid < SIPC4_PDP_CID_FIRST || cid > SIPC4_PDP_CID_LAST)
		return -EINVAL;
	return SIPC4_PDP_CH_BASE + cid;
}
EXPORT_SYMBOL_GPL(sipc4_pdp_channel);

/**
 * sipc4_pdp_cid - PDP context of a RAW channel
 * @channel: RAW channel
 *
 * Return: the PDP context ID, or -ENOENT for a channel that carries no
 * PDP context (circuit switched data, loopback, ...).
 */
int sipc4_pdp_cid(unsigned int channel)
{
	if (channel < SIPC4_PDP_CH_BASE + SIPC4_PDP_CID_FIRST ||
	    channel > SIPC4_PDP_CH_BASE + SIPC4_PDP_CID_LAST)
		return -ENOENT;
	return channel - SIPC4_PDP_CH_BASE;
}
EXPORT_SYMBOL_GPL(sipc4_pdp_cid);

/**
 * sipc4_flow_parse - read the flow control commands of the CMD pipe
 * @buf: what one transfer on the CMD pipe carried
 * @len: length of @buf
 * @unknown: incremented for every command that is not known
 *
 * The modem sends a list of little-endian 16-bit commands; a trailing
 * odd byte is ignored.
 *
 * Return: the effect of the last known command, or SIPC4_FLOW_NONE.
 */
enum sipc4_flow sipc4_flow_parse(const u8 *buf, size_t len,
				 unsigned int *unknown)
{
	enum sipc4_flow flow = SIPC4_FLOW_NONE;
	size_t i;

	for (i = 0; i + 2 <= len; i += 2) {
		switch (get_unaligned_le16(buf + i)) {
		case SIPC4_CMD_SUSPEND:
			flow = SIPC4_FLOW_SUSPEND;
			break;
		case SIPC4_CMD_RESUME:
			flow = SIPC4_FLOW_RESUME;
			break;
		default:
			(*unknown)++;
			break;
		}
	}
	return flow;
}
EXPORT_SYMBOL_GPL(sipc4_flow_parse);
