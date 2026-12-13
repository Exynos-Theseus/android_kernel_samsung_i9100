// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the SIPC 4 framing, packet data and flow control, and
 * the XMM626x boot ROM protocol
 *
 * The boot tests run the whole boot sequence against a simulated boot
 * ROM, which checks every byte it receives and records what was loaded
 * where.
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#include <kunit/test.h>
#include <linux/crc32.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>

#include "sipc4.h"
#include "xmm626x_boot.h"

/* ---- SIPC 4 ---- */

struct sipc4_sink {
	unsigned int count;
	size_t len[8];
	u8 msg[8][256];
};

static void sipc4_sink_deliver(void *ctx, const u8 *msg, size_t len)
{
	struct sipc4_sink *s = ctx;

	if (s->count < ARRAY_SIZE(s->len)) {
		s->len[s->count] = len;
		memcpy(s->msg[s->count], msg, min_t(size_t, len, 256));
	}
	s->count++;
}

/* A 9-byte FMT message: length 9, mseq 1, aseq 0, group 5, index 1, GET */
static const u8 fmt_msg[] = { 0x09, 0x00, 0x01, 0x00, 0x05, 0x01, 0x02,
			      0xaa, 0xbb };
static const u8 fmt_frame[] = { 0x7f, 0x0c, 0x00, 0x00,
				0x09, 0x00, 0x01, 0x00, 0x05, 0x01, 0x02,
				0xaa, 0xbb, 0x7e };
/* RFS message: length 8, command 0x11, id 0x22, two payload bytes */
static const u8 rfs_msg[] = { 0x08, 0x00, 0x00, 0x00, 0x11, 0x22, 0x33, 0x44 };

static void sipc4_test_encode_fmt(struct kunit *test)
{
	u8 out[32];
	int n;

	n = sipc4_encode(SIPC4_CH_FMT, fmt_msg, sizeof(fmt_msg), out,
			 sizeof(out));
	KUNIT_ASSERT_EQ(test, n, (int)sizeof(fmt_frame));
	KUNIT_EXPECT_MEMEQ(test, out, fmt_frame, sizeof(fmt_frame));
	KUNIT_EXPECT_EQ(test, sipc4_frame_len(SIPC4_CH_FMT, sizeof(fmt_msg)),
			sizeof(fmt_frame));
}

static void sipc4_test_encode_rfs(struct kunit *test)
{
	u8 out[32];
	int n;

	n = sipc4_encode(SIPC4_CH_RFS, rfs_msg, sizeof(rfs_msg), out,
			 sizeof(out));
	KUNIT_ASSERT_EQ(test, n, (int)sizeof(rfs_msg) + 2);
	KUNIT_EXPECT_EQ(test, out[0], 0x7f);
	KUNIT_EXPECT_MEMEQ(test, out + 1, rfs_msg, sizeof(rfs_msg));
	KUNIT_EXPECT_EQ(test, out[n - 1], 0x7e);
}

static void sipc4_test_encode_reject(struct kunit *test)
{
	u8 bad[sizeof(fmt_msg)];
	u8 out[32];

	memcpy(bad, fmt_msg, sizeof(bad));
	bad[0] = 0x0a;	/* length field disagrees */
	KUNIT_EXPECT_EQ(test, sipc4_encode(SIPC4_CH_FMT, bad, sizeof(bad),
					   out, sizeof(out)), -EINVAL);
	/* shorter than an FMT header */
	KUNIT_EXPECT_EQ(test, sipc4_encode(SIPC4_CH_FMT, fmt_msg, 6, out,
					   sizeof(out)), -EMSGSIZE);
	/* shorter than an RFS header */
	KUNIT_EXPECT_EQ(test, sipc4_encode(SIPC4_CH_RFS, rfs_msg, 5, out,
					   sizeof(out)), -EMSGSIZE);
	/* output too small */
	KUNIT_EXPECT_EQ(test, sipc4_encode(SIPC4_CH_FMT, fmt_msg,
					   sizeof(fmt_msg), out, 4), -ENOSPC);
}

static void sipc4_test_rx_whole(struct kunit *test)
{
	struct sipc4_sink *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	struct sipc4_rx *rx = kunit_kzalloc(test, sizeof(*rx), GFP_KERNEL);

	KUNIT_ASSERT_EQ(test, sipc4_rx_init(rx, SIPC4_CH_FMT,
					    sipc4_sink_deliver, s), 0);
	sipc4_rx_feed(rx, fmt_frame, sizeof(fmt_frame), GFP_KERNEL);
	KUNIT_ASSERT_EQ(test, s->count, 1U);
	KUNIT_EXPECT_EQ(test, s->len[0], sizeof(fmt_msg));
	KUNIT_EXPECT_MEMEQ(test, s->msg[0], fmt_msg, sizeof(fmt_msg));
	sipc4_rx_free(rx);
}

static void sipc4_test_rx_bytewise(struct kunit *test)
{
	struct sipc4_sink *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	struct sipc4_rx *rx = kunit_kzalloc(test, sizeof(*rx), GFP_KERNEL);
	size_t i;

	KUNIT_ASSERT_EQ(test, sipc4_rx_init(rx, SIPC4_CH_FMT,
					    sipc4_sink_deliver, s), 0);
	for (i = 0; i < sizeof(fmt_frame); i++)
		sipc4_rx_feed(rx, fmt_frame + i, 1, GFP_KERNEL);
	KUNIT_ASSERT_EQ(test, s->count, 1U);
	KUNIT_EXPECT_MEMEQ(test, s->msg[0], fmt_msg, sizeof(fmt_msg));
	sipc4_rx_free(rx);
}

static void sipc4_test_rx_resync(struct kunit *test)
{
	struct sipc4_sink *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	u8 buf[3 + 2 * sizeof(fmt_frame)];
	struct sipc4_rx *rx = kunit_kzalloc(test, sizeof(*rx), GFP_KERNEL);

	/* garbage, a frame whose END is wrong, then a good frame */
	buf[0] = 0x00;
	buf[1] = 0x7e;
	buf[2] = 0x55;
	memcpy(buf + 3, fmt_frame, sizeof(fmt_frame));
	buf[3 + sizeof(fmt_frame) - 1] = 0x00;
	memcpy(buf + 3 + sizeof(fmt_frame), fmt_frame, sizeof(fmt_frame));

	KUNIT_ASSERT_EQ(test, sipc4_rx_init(rx, SIPC4_CH_FMT,
					    sipc4_sink_deliver, s), 0);
	sipc4_rx_feed(rx, buf, sizeof(buf), GFP_KERNEL);
	KUNIT_EXPECT_EQ(test, s->count, 1U);
	KUNIT_EXPECT_EQ(test, rx->dropped, 1U);
	sipc4_rx_free(rx);
}

static void sipc4_test_rx_wrong_end_is_start(struct kunit *test)
{
	struct sipc4_sink *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	u8 buf[2 * sizeof(fmt_frame) - 1];
	struct sipc4_rx *rx = kunit_kzalloc(test, sizeof(*rx), GFP_KERNEL);

	/* the first frame lost its END; the next START must not be lost */
	memcpy(buf, fmt_frame, sizeof(fmt_frame) - 1);
	memcpy(buf + sizeof(fmt_frame) - 1, fmt_frame, sizeof(fmt_frame));

	KUNIT_ASSERT_EQ(test, sipc4_rx_init(rx, SIPC4_CH_FMT,
					    sipc4_sink_deliver, s), 0);
	sipc4_rx_feed(rx, buf, sizeof(buf), GFP_KERNEL);
	KUNIT_EXPECT_EQ(test, s->count, 1U);
	sipc4_rx_free(rx);
}

static void sipc4_test_rx_fragments(struct kunit *test)
{
	struct sipc4_sink *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	/* the 9-byte message split as 4 + 5 bytes, group id 3 */
	static const u8 frames[] = {
		0x7f, 0x07, 0x00, 0x83, 0x09, 0x00, 0x01, 0x00, 0x7e,
		0x7f, 0x08, 0x00, 0x03, 0x05, 0x01, 0x02, 0xaa, 0xbb, 0x7e,
	};
	struct sipc4_rx *rx = kunit_kzalloc(test, sizeof(*rx), GFP_KERNEL);

	KUNIT_ASSERT_EQ(test, sipc4_rx_init(rx, SIPC4_CH_FMT,
					    sipc4_sink_deliver, s), 0);
	sipc4_rx_feed(rx, frames, sizeof(frames), GFP_KERNEL);
	KUNIT_ASSERT_EQ(test, s->count, 1U);
	KUNIT_EXPECT_EQ(test, s->len[0], sizeof(fmt_msg));
	KUNIT_EXPECT_MEMEQ(test, s->msg[0], fmt_msg, sizeof(fmt_msg));
	sipc4_rx_free(rx);
}

static void sipc4_test_rx_rfs(struct kunit *test)
{
	struct sipc4_sink *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	u8 frame[sizeof(rfs_msg) + 2];
	struct sipc4_rx *rx = kunit_kzalloc(test, sizeof(*rx), GFP_KERNEL);

	frame[0] = 0x7f;
	memcpy(frame + 1, rfs_msg, sizeof(rfs_msg));
	frame[sizeof(frame) - 1] = 0x7e;

	KUNIT_ASSERT_EQ(test, sipc4_rx_init(rx, SIPC4_CH_RFS,
					    sipc4_sink_deliver, s), 0);
	sipc4_rx_feed(rx, frame, sizeof(frame), GFP_KERNEL);
	KUNIT_ASSERT_EQ(test, s->count, 1U);
	/* the RFS header is part of what userspace gets */
	KUNIT_EXPECT_EQ(test, s->len[0], sizeof(rfs_msg));
	KUNIT_EXPECT_MEMEQ(test, s->msg[0], rfs_msg, sizeof(rfs_msg));
	sipc4_rx_free(rx);
}

static void sipc4_test_rx_oversize(struct kunit *test)
{
	struct sipc4_sink *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	u8 hdr[7] = { 0x7f };
	struct sipc4_rx *rx = kunit_kzalloc(test, sizeof(*rx), GFP_KERNEL);

	put_unaligned_le32(SIPC4_RFS_FRAME_MAX + 1, hdr + 1);
	KUNIT_ASSERT_EQ(test, sipc4_rx_init(rx, SIPC4_CH_RFS,
					    sipc4_sink_deliver, s), 0);
	sipc4_rx_feed(rx, hdr, sizeof(hdr), GFP_KERNEL);
	KUNIT_EXPECT_EQ(test, rx->dropped, 1U);
	KUNIT_EXPECT_EQ(test, s->count, 0U);
	sipc4_rx_free(rx);
}

/* ---- SIPC 4 packet data ---- */

/* A 20-byte IPv4 header standing in for a packet (version nibble 4) */
static const u8 raw_ip4[] = { 0x45, 0x00, 0x00, 0x14, 0x12, 0x34, 0x00, 0x00,
			      0x40, 0x01, 0x00, 0x00, 0x0a, 0x00, 0x00, 0x01,
			      0x0a, 0x00, 0x00, 0x02 };

/* Frame @payload for @channel the way the driver does: in place. */
static size_t raw_frame(u8 *buf, unsigned int channel, const u8 *payload,
			size_t len)
{
	memcpy(buf + SIPC4_RAW_HEADROOM, payload, len);
	if (sipc4_raw_wrap(buf, buf + SIPC4_RAW_HEADROOM + len, channel, len))
		return 0;
	return SIPC4_RAW_HEADROOM + len + SIPC4_RAW_TAILROOM;
}

static void sipc4_test_raw_wrap(struct kunit *test)
{
	static const u8 head[] = { 0x7f, 0x1a, 0x00, 0x00, 0x00, 0x0a, 0x00 };
	u8 buf[64];
	size_t n;

	n = raw_frame(buf, 10, raw_ip4, sizeof(raw_ip4));
	KUNIT_ASSERT_EQ(test, n, sizeof(raw_ip4) + 8);
	/* length 26 = 6 header bytes + 20, channel 10, control 0 */
	KUNIT_EXPECT_MEMEQ(test, buf, head, sizeof(head));
	KUNIT_EXPECT_MEMEQ(test, buf + 7, raw_ip4, sizeof(raw_ip4));
	KUNIT_EXPECT_EQ(test, buf[n - 1], 0x7e);
}

static void sipc4_test_raw_wrap_reject(struct kunit *test)
{
	u8 head[SIPC4_RAW_HEADROOM], tail[1];

	KUNIT_EXPECT_EQ(test, sipc4_raw_wrap(head, tail, 32, 20), -EINVAL);
	KUNIT_EXPECT_EQ(test, sipc4_raw_wrap(head, tail, 10, 0), -EMSGSIZE);
	KUNIT_EXPECT_EQ(test, sipc4_raw_wrap(head, tail, 10,
					     SIPC4_RAW_PAYLOAD_MAX + 1),
			-EMSGSIZE);
	KUNIT_EXPECT_EQ(test, sipc4_raw_wrap(head, tail, 31,
					     SIPC4_RAW_PAYLOAD_MAX), 0);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(head + 1),
			(u32)SIPC4_RAW_PAYLOAD_MAX + SIPC4_RAW_HDR_LEN);
	/* an encoder that cannot build RAW frames must say so */
	KUNIT_EXPECT_EQ(test, sipc4_encode(SIPC4_CH_RAW, raw_ip4,
					   sizeof(raw_ip4), head, sizeof(head)),
			-EINVAL);
}

static void sipc4_test_raw_parse(struct kunit *test)
{
	u8 msg[6 + sizeof(raw_ip4)];
	const u8 *payload;
	unsigned int ch;
	size_t len;

	put_unaligned_le32(sizeof(msg), msg);
	msg[4] = 11;
	msg[5] = 0;
	memcpy(msg + 6, raw_ip4, sizeof(raw_ip4));
	KUNIT_ASSERT_EQ(test, sipc4_raw_parse(msg, sizeof(msg), &ch, &payload,
					      &len), 0);
	KUNIT_EXPECT_EQ(test, ch, 11U);
	KUNIT_EXPECT_EQ(test, len, sizeof(raw_ip4));
	KUNIT_EXPECT_PTR_EQ(test, payload, (const u8 *)msg + 6);

	/* header only, header shorter than itself, length that disagrees */
	KUNIT_EXPECT_EQ(test, sipc4_raw_parse(msg, 6, &ch, &payload, &len),
			-EBADMSG);
	KUNIT_EXPECT_EQ(test, sipc4_raw_parse(msg, 3, &ch, &payload, &len),
			-EBADMSG);
	put_unaligned_le32(sizeof(msg) + 1, msg);
	KUNIT_EXPECT_EQ(test, sipc4_raw_parse(msg, sizeof(msg), &ch, &payload,
					      &len), -EBADMSG);
}

static void sipc4_test_pdp_map(struct kunit *test)
{
	KUNIT_EXPECT_EQ(test, sipc4_pdp_channel(0), -EINVAL);
	KUNIT_EXPECT_EQ(test, sipc4_pdp_channel(1), 10);
	KUNIT_EXPECT_EQ(test, sipc4_pdp_channel(2), 11);
	KUNIT_EXPECT_EQ(test, sipc4_pdp_channel(3), 12);
	KUNIT_EXPECT_EQ(test, sipc4_pdp_channel(4), -EINVAL);
	KUNIT_EXPECT_EQ(test, sipc4_pdp_channel(U32_MAX), -EINVAL);

	KUNIT_EXPECT_EQ(test, sipc4_pdp_cid(9), -ENOENT);
	KUNIT_EXPECT_EQ(test, sipc4_pdp_cid(10), 1);
	KUNIT_EXPECT_EQ(test, sipc4_pdp_cid(12), 3);
	KUNIT_EXPECT_EQ(test, sipc4_pdp_cid(13), -ENOENT);
	/* circuit switched data, router, loopback: no PDP context */
	KUNIT_EXPECT_EQ(test, sipc4_pdp_cid(1), -ENOENT);
	KUNIT_EXPECT_EQ(test, sipc4_pdp_cid(25), -ENOENT);
	KUNIT_EXPECT_EQ(test, sipc4_pdp_cid(31), -ENOENT);
}

/* The modem side: several RAW frames back to back, cut at odd places. */
static void sipc4_test_rx_raw_stream(struct kunit *test)
{
	struct sipc4_sink *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	struct sipc4_rx *rx = kunit_kzalloc(test, sizeof(*rx), GFP_KERNEL);
	u8 stream[3 * 64];
	size_t n = 0, cut;
	unsigned int ch;
	const u8 *payload;
	size_t len;
	unsigned int i;

	n += raw_frame(stream + n, 10, raw_ip4, sizeof(raw_ip4));
	n += raw_frame(stream + n, 12, raw_ip4, 7);
	n += raw_frame(stream + n, 31, raw_ip4, 1);

	KUNIT_ASSERT_EQ(test, sipc4_rx_init(rx, SIPC4_CH_RAW,
					    sipc4_sink_deliver, s), 0);
	/* in three transfers that do not line up with the frames */
	cut = 5;
	sipc4_rx_feed(rx, stream, cut, GFP_KERNEL);
	sipc4_rx_feed(rx, stream + cut, 30, GFP_KERNEL);
	sipc4_rx_feed(rx, stream + cut + 30, n - cut - 30, GFP_KERNEL);
	KUNIT_ASSERT_EQ(test, s->count, 3U);
	KUNIT_EXPECT_EQ(test, rx->dropped, 0U);

	for (i = 0; i < 3; i++) {
		static const unsigned int want_ch[] = { 10, 12, 31 };
		static const size_t want_len[] = { sizeof(raw_ip4), 7, 1 };

		KUNIT_ASSERT_EQ(test, sipc4_raw_parse(s->msg[i], s->len[i],
						      &ch, &payload, &len), 0);
		KUNIT_EXPECT_EQ(test, ch, want_ch[i]);
		KUNIT_EXPECT_EQ(test, len, want_len[i]);
		KUNIT_EXPECT_MEMEQ(test, payload, raw_ip4, len);
	}
	sipc4_rx_free(rx);
}

static void sipc4_test_rx_raw_bad(struct kunit *test)
{
	struct sipc4_sink *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	struct sipc4_rx *rx = kunit_kzalloc(test, sizeof(*rx), GFP_KERNEL);
	u8 hdr[7] = { 0x7f };
	u8 good[64];
	size_t n;

	KUNIT_ASSERT_EQ(test, sipc4_rx_init(rx, SIPC4_CH_RAW,
					    sipc4_sink_deliver, s), 0);

	/* larger than any packet the driver accepts */
	put_unaligned_le32(SIPC4_RAW_HDR_LEN + SIPC4_RAW_PAYLOAD_MAX + 1,
			   hdr + 1);
	sipc4_rx_feed(rx, hdr, sizeof(hdr), GFP_KERNEL);
	KUNIT_EXPECT_EQ(test, rx->dropped, 1U);

	/* a header that claims no payload */
	put_unaligned_le32(SIPC4_RAW_HDR_LEN, hdr + 1);
	sipc4_rx_feed(rx, hdr, sizeof(hdr), GFP_KERNEL);
	KUNIT_EXPECT_EQ(test, rx->dropped, 2U);

	/* a good frame after them still goes through */
	KUNIT_EXPECT_EQ(test, s->count, 0U);
	n = raw_frame(good, 10, raw_ip4, sizeof(raw_ip4));
	sipc4_rx_feed(rx, good, n, GFP_KERNEL);
	KUNIT_EXPECT_EQ(test, s->count, 1U);
	sipc4_rx_free(rx);
}

static void sipc4_test_rx_raw_max(struct kunit *test)
{
	struct sipc4_sink *s = kunit_kzalloc(test, sizeof(*s), GFP_KERNEL);
	struct sipc4_rx *rx = kunit_kzalloc(test, sizeof(*rx), GFP_KERNEL);
	size_t n = SIPC4_RAW_HEADROOM + SIPC4_RAW_PAYLOAD_MAX + 1;
	u8 *buf = kunit_kzalloc(test, n, GFP_KERNEL);

	KUNIT_ASSERT_NOT_NULL(test, buf);
	buf[SIPC4_RAW_HEADROOM] = 0x60;		/* IPv6 */
	KUNIT_ASSERT_EQ(test, sipc4_raw_wrap(buf, buf + n - 1, 11,
					     SIPC4_RAW_PAYLOAD_MAX), 0);
	KUNIT_ASSERT_EQ(test, sipc4_rx_init(rx, SIPC4_CH_RAW,
					    sipc4_sink_deliver, s), 0);
	sipc4_rx_feed(rx, buf, n, GFP_KERNEL);
	KUNIT_EXPECT_EQ(test, rx->dropped, 0U);
	KUNIT_ASSERT_EQ(test, s->count, 1U);
	KUNIT_EXPECT_EQ(test, s->len[0],
			(size_t)SIPC4_RAW_HDR_LEN + SIPC4_RAW_PAYLOAD_MAX);
	KUNIT_EXPECT_EQ(test, s->msg[0][4], 11);
	KUNIT_EXPECT_EQ(test, s->msg[0][6], 0x60);
	sipc4_rx_free(rx);
}

static void sipc4_test_flow(struct kunit *test)
{
	static const u8 suspend[] = { 0xca, 0x00 };
	static const u8 resume[] = { 0xcb, 0x00 };
	static const u8 both[] = { 0xca, 0x00, 0x34, 0x12, 0xcb, 0x00, 0xca };
	static const u8 swapped[] = { 0x00, 0xca };
	unsigned int unknown = 0;

	KUNIT_EXPECT_EQ(test, sipc4_flow_parse(suspend, 2, &unknown),
			SIPC4_FLOW_SUSPEND);
	KUNIT_EXPECT_EQ(test, sipc4_flow_parse(resume, 2, &unknown),
			SIPC4_FLOW_RESUME);
	KUNIT_EXPECT_EQ(test, unknown, 0U);
	/* the last command wins, the unknown one is counted, the odd byte not */
	KUNIT_EXPECT_EQ(test, sipc4_flow_parse(both, sizeof(both), &unknown),
			SIPC4_FLOW_RESUME);
	KUNIT_EXPECT_EQ(test, unknown, 1U);
	/* the commands are little-endian */
	KUNIT_EXPECT_EQ(test, sipc4_flow_parse(swapped, 2, &unknown),
			SIPC4_FLOW_NONE);
	KUNIT_EXPECT_EQ(test, unknown, 2U);
	KUNIT_EXPECT_EQ(test, sipc4_flow_parse(suspend, 1, &unknown),
			SIPC4_FLOW_NONE);
	KUNIT_EXPECT_EQ(test, unknown, 2U);
}

/* ---- boot ROM command whitelist ---- */

static void xmm626x_test_checksum(struct kunit *test)
{
	static const u8 data[] = { 0x01, 0x10, 0x11, 0x00 };

	/* 4 + 0x208 + 0x01 + 0x10 + 0x11 */
	KUNIT_EXPECT_EQ(test, xmm626x_cmd_checksum(0x208, data, 4), 0x22e);
	KUNIT_EXPECT_EQ(test, xmm626x_xor(data, 4), 0x00);
}

static u8 build_out[XMM626X_CMD_BUF_LEN];

static int build(struct xmm626x_boot_state *st, u16 code, const u8 *data,
		 size_t len)
{
	return xmm626x_cmd_build(st, code, data, len, build_out,
				 sizeof(build_out));
}

static void xmm626x_test_whitelist(struct kunit *test)
{
	struct xmm626x_boot_state st = { };
	u8 *blk = kunit_kzalloc(test, XMM626X_BLOCK, GFP_KERNEL);
	u8 a[4];
	size_t done;
	u16 code;

	/* every code outside the list is refused */
	for (code = 0; code < 0x1000; code++) {
		if (xmm626x_cmd_fixed_size(code) > 0)
			continue;
		KUNIT_EXPECT_EQ(test, build(&st, code, a, 4), -EPERM);
	}

	/* writing without an address */
	KUNIT_EXPECT_EQ(test, build(&st, XMM626X_CMD_WRITE_BLOCK, blk, 16), -EPERM);

	/* any address other than the two load addresses */
	put_unaligned_le32(XMM626X_FW_ADDRESS + 4, a);
	KUNIT_EXPECT_EQ(test, build(&st, XMM626X_CMD_SET_ADDRESS, a, 4), -EPERM);
	put_unaligned_le32(0x61080000, a);
	KUNIT_EXPECT_EQ(test, build(&st, XMM626X_CMD_SET_ADDRESS, a, 4), -EPERM);

	/* the NV region takes exactly XMM626X_NV_SIZE bytes */
	put_unaligned_le32(XMM626X_NV_ADDRESS, a);
	KUNIT_ASSERT_GT(test, build(&st, XMM626X_CMD_SET_ADDRESS, a, 4), 0);
	for (done = 0; done < XMM626X_NV_SIZE; done += XMM626X_BLOCK)
		KUNIT_ASSERT_GT(test, build(&st, XMM626X_CMD_WRITE_BLOCK, blk, XMM626X_BLOCK), 0);
	KUNIT_EXPECT_EQ(test, build(&st, XMM626X_CMD_WRITE_BLOCK, blk, 1), -EPERM);

	/* another command closes the region */
	put_unaligned_le16(0, a);
	KUNIT_ASSERT_GT(test, build(&st, XMM626X_CMD_SEC_END, a, 2), 0);
	KUNIT_EXPECT_EQ(test, build(&st, XMM626X_CMD_WRITE_BLOCK, blk, 1), -EPERM);

	/* data larger than the command's area */
	KUNIT_EXPECT_EQ(test, build(&st, XMM626X_CMD_PORT_CONFIG, blk, 0x801), -EINVAL);
}

static void xmm626x_test_cmd_layout(struct kunit *test)
{
	struct xmm626x_boot_state st = { };
	u8 *out = kunit_kmalloc(test, XMM626X_CMD_BUF_LEN, GFP_KERNEL);
	static const u8 data[] = { 0x01, 0x10, 0x11, 0x00 };
	int n, i;

	n = xmm626x_cmd_build(&st, XMM626X_CMD_HW_RESET, data, 4, out,
			      XMM626X_CMD_BUF_LEN);
	KUNIT_ASSERT_EQ(test, n, XMM626X_CMD_HDR_LEN + XMM626X_BLOCK);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(out), 0x22e);
	KUNIT_EXPECT_EQ(test, get_unaligned_le16(out + 2), 0x208);
	KUNIT_EXPECT_EQ(test, get_unaligned_le32(out + 4), 4U);
	KUNIT_EXPECT_MEMEQ(test, out + 8, data, 4);
	for (i = 12; i < n; i++)
		if (out[i])
			break;
	KUNIT_EXPECT_EQ(test, i, n);
}

/* ---- simulated boot ROM ---- */

enum sim_state {
	SIM_HELLO, SIM_PSI_HDR, SIM_PSI, SIM_PSI_CRC, SIM_EBL_SIZE, SIM_EBL,
	SIM_EBL_CRC, SIM_CMD_HDR, SIM_CMD_DATA, SIM_DONE, SIM_FAIL,
};

struct sim {
	struct kunit *test;
	enum sim_state state;
	unsigned int ignore_hellos;
	unsigned int refuse_hellos;	/* hello writes that time out */

	u8 in[XMM626X_CMD_BUF_LEN];
	size_t in_have, in_want;
	u8 xor;
	size_t left;

	u8 out[512];
	size_t out_have;

	u16 code;
	u32 addr;
	u32 fw_crc, nv_crc;
	size_t fw_len, nv_len;
	unsigned int ncodes;
	u16 codes[16];
	unsigned int failures;
};

static void sim_reply(struct sim *s, const void *p, size_t n)
{
	if (s->out_have + n > sizeof(s->out)) {
		s->failures++;
		return;
	}
	memcpy(s->out + s->out_have, p, n);
	s->out_have += n;
}

static void sim_reply16(struct sim *s, u16 v)
{
	u8 b[2];

	put_unaligned_le16(v, b);
	sim_reply(s, b, 2);
}

static void sim_fail(struct sim *s)
{
	s->failures++;
	s->state = SIM_FAIL;
}

static void sim_expect(struct sim *s, enum sim_state st, size_t n)
{
	s->state = st;
	s->in_have = 0;
	s->in_want = n;
}

static void sim_port_config(struct sim *s)
{
	u8 cfg[0x4c];
	int i;

	for (i = 0; i < sizeof(cfg); i++)
		cfg[i] = i ^ 0x5a;
	sim_reply(s, cfg, sizeof(cfg));
}

static void sim_command(struct sim *s)
{
	u16 sum = get_unaligned_le16(s->in);
	u32 len = get_unaligned_le32(s->in + 4);
	int fixed = xmm626x_cmd_fixed_size(s->code);
	u8 *data = s->in + 8;
	u8 reply[8] = { };
	size_t i;
	bool ack;

	if (s->ncodes < ARRAY_SIZE(s->codes))
		s->codes[s->ncodes++] = s->code;
	if (len > fixed || sum != xmm626x_cmd_checksum(s->code, data, len)) {
		sim_fail(s);
		return;
	}
	for (i = len; i < fixed; i++)
		if (data[i]) {
			sim_fail(s);
			return;
		}

	switch (s->code) {
	case XMM626X_CMD_PORT_CONFIG:
		for (i = 0; i < 0x4c; i++)
			if (data[i] != (i ^ 0x5a))
				s->failures++;
		ack = true;
		break;
	case XMM626X_CMD_SEC_START:
	case XMM626X_CMD_SEC_END:
		ack = true;
		break;
	case XMM626X_CMD_SET_ADDRESS:
		s->addr = get_unaligned_le32(data);
		if (s->addr != XMM626X_FW_ADDRESS &&
		    s->addr != XMM626X_NV_ADDRESS)
			s->failures++;
		ack = true;
		break;
	case XMM626X_CMD_WRITE_BLOCK:
		if (s->addr == XMM626X_FW_ADDRESS) {
			s->fw_crc = crc32_le(s->fw_crc, data, len);
			s->fw_len += len;
		} else if (s->addr == XMM626X_NV_ADDRESS) {
			s->nv_crc = crc32_le(s->nv_crc, data, len);
			s->nv_len += len;
		} else {
			s->failures++;
		}
		ack = false;
		break;
	case XMM626X_CMD_HW_RESET:
		if (get_unaligned_le32(data) != 0x111001)
			s->failures++;
		s->state = SIM_DONE;
		return;
	default:
		sim_fail(s);
		return;
	}

	if (ack) {
		put_unaligned_le16(s->code, reply + 2);
		sim_reply(s, reply, sizeof(reply));
		/* the fixed-size data part of the reply, all zero */
		s->left = fixed;
	}
	sim_expect(s, SIM_CMD_HDR, 8);
}

static void sim_byte_block(struct sim *s)
{
	switch (s->state) {
	case SIM_HELLO:
		if (memcmp(s->in, "ATAT", 4)) {
			sim_fail(s);
			break;
		}
		if (s->ignore_hellos) {
			s->ignore_hellos--;
			sim_expect(s, SIM_HELLO, 4);
			break;
		}
		sim_reply(s, "\xf0\x12", 2);
		sim_expect(s, SIM_PSI_HDR, 4);
		break;
	case SIM_PSI_HDR:
		if (s->in[0] != 0x30 || s->in[3] != 0xff ||
		    get_unaligned_le16(s->in + 1) != XMM626X_PSI_SIZE) {
			sim_fail(s);
			break;
		}
		s->xor = 0;
		s->left = XMM626X_PSI_SIZE;
		sim_expect(s, SIM_PSI, 0);
		break;
	case SIM_PSI_CRC:
		if (s->in[0] != s->xor) {
			sim_fail(s);
			break;
		}
		sim_reply(s, "0123456789abcdefghijkl", 22);
		sim_reply(s, "\x01\x01", 2);
		sim_reply16(s, 0x1234);		/* noise before the ack */
		sim_reply16(s, 0xaa00);
		sim_expect(s, SIM_EBL_SIZE, 4);
		break;
	case SIM_EBL_SIZE:
		if (get_unaligned_le32(s->in) != XMM626X_EBL_SIZE) {
			sim_fail(s);
			break;
		}
		sim_reply16(s, 0xcccc);
		s->xor = 0;
		s->left = XMM626X_EBL_SIZE;
		sim_expect(s, SIM_EBL, 0);
		break;
	case SIM_EBL_CRC:
		if (s->in[0] != s->xor) {
			sim_fail(s);
			break;
		}
		sim_reply16(s, 0xa551);
		sim_port_config(s);
		sim_expect(s, SIM_CMD_HDR, 8);
		break;
	case SIM_CMD_HDR:
		s->code = get_unaligned_le16(s->in + 2);
		if (xmm626x_cmd_fixed_size(s->code) < 0) {
			sim_fail(s);
			break;
		}
		sim_expect(s, SIM_CMD_DATA,
			   xmm626x_cmd_fixed_size(s->code));
		s->in_have = 8;
		s->in_want = 8 + xmm626x_cmd_fixed_size(s->code);
		break;
	case SIM_CMD_DATA:
		sim_command(s);
		break;
	default:
		sim_fail(s);
		break;
	}
}

static int sim_write(void *ctx, const void *buf, size_t len)
{
	struct sim *s = ctx;
	const u8 *p = buf;
	size_t n;

	/* a ROM that is not listening yet: the write itself times out */
	if (s->state == SIM_HELLO && !s->in_have && s->refuse_hellos) {
		s->refuse_hellos--;
		return -ETIMEDOUT;
	}
	while (len) {
		if (s->state == SIM_PSI || s->state == SIM_EBL) {
			n = min(len, s->left);
			s->xor ^= xmm626x_xor(p, n);
			s->left -= n;
			p += n;
			len -= n;
			if (!s->left)
				sim_expect(s, s->state == SIM_PSI ?
					   SIM_PSI_CRC : SIM_EBL_CRC, 1);
			continue;
		}
		if (s->state == SIM_DONE || s->state == SIM_FAIL) {
			s->failures++;
			return -EIO;
		}
		n = min(len, s->in_want - s->in_have);
		memcpy(s->in + s->in_have, p, n);
		s->in_have += n;
		p += n;
		len -= n;
		if (s->in_have == s->in_want)
			sim_byte_block(s);
	}
	return 0;
}

static int sim_read(void *ctx, void *buf, size_t len, unsigned int timeout_ms)
{
	struct sim *s = ctx;
	u8 *p = buf;
	size_t n;

	/* queued bytes first, then the zero data of a command reply */
	n = min(len, s->out_have);
	memcpy(p, s->out, n);
	memmove(s->out, s->out + n, s->out_have - n);
	s->out_have -= n;
	if (n < len) {
		if (len - n > s->left)
			return -ETIMEDOUT;
		memset(p + n, 0, len - n);
		s->left -= len - n;
	}
	return 0;
}

static const struct xmm626x_boot_ops sim_ops = {
	.write = sim_write,
	.read = sim_read,
};

struct boot_fixture {
	u8 *image;
	u8 *nv;
	struct sim *sim;
};

static void boot_fixture_init(struct kunit *test, struct boot_fixture *f)
{
	size_t i;

	f->image = vmalloc(XMM626X_IMAGE_MIN_SIZE);
	f->nv = vmalloc(XMM626X_NV_SIZE);
	f->sim = kunit_kzalloc(test, sizeof(*f->sim), GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, f->image);
	KUNIT_ASSERT_NOT_NULL(test, f->nv);
	KUNIT_ASSERT_NOT_NULL(test, f->sim);
	for (i = 0; i < XMM626X_IMAGE_MIN_SIZE; i++)
		f->image[i] = (i * 7) ^ (i >> 9);
	for (i = 0; i < XMM626X_NV_SIZE; i++)
		f->nv[i] = (i * 13) ^ (i >> 11);
	f->sim->test = test;
	sim_expect(f->sim, SIM_HELLO, 4);
}

static void boot_fixture_free(struct boot_fixture *f)
{
	vfree(f->image);
	vfree(f->nv);
}

static void xmm626x_test_boot(struct kunit *test)
{
	static const u16 expect_codes[] = {
		XMM626X_CMD_PORT_CONFIG, XMM626X_CMD_SEC_START,
		XMM626X_CMD_SET_ADDRESS,
	};
	struct boot_fixture f;
	struct sim *s;
	u8 chip = 0;
	int ret;

	boot_fixture_init(test, &f);
	s = f.sim;
	s->ignore_hellos = 3;
	s->refuse_hellos = 2;

	ret = xmm626x_boot_run(&sim_ops, s, f.image, XMM626X_IMAGE_MIN_SIZE,
			       f.nv, XMM626X_NV_SIZE, &chip);
	KUNIT_EXPECT_EQ(test, ret, 0);
	KUNIT_EXPECT_EQ(test, s->failures, 0U);
	KUNIT_EXPECT_EQ(test, s->state, SIM_DONE);
	KUNIT_EXPECT_EQ(test, chip, 0x12);
	KUNIT_EXPECT_MEMEQ(test, s->codes, expect_codes, sizeof(expect_codes));

	/* everything that was loaded, and only that */
	KUNIT_EXPECT_EQ(test, s->fw_len, (size_t)XMM626X_FW_SIZE);
	KUNIT_EXPECT_EQ(test, s->fw_crc,
			crc32_le(0, f.image + XMM626X_FW_OFFSET,
				 XMM626X_FW_SIZE));
	KUNIT_EXPECT_EQ(test, s->nv_len, (size_t)XMM626X_NV_SIZE);
	KUNIT_EXPECT_EQ(test, s->nv_crc, crc32_le(0, f.nv, XMM626X_NV_SIZE));

	boot_fixture_free(&f);
}

static void xmm626x_test_boot_args(struct kunit *test)
{
	struct boot_fixture f;
	u8 chip;
	int ret;

	boot_fixture_init(test, &f);
	ret = xmm626x_boot_run(&sim_ops, f.sim, f.image,
			       XMM626X_IMAGE_MIN_SIZE - 1, f.nv,
			       XMM626X_NV_SIZE, &chip);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	ret = xmm626x_boot_run(&sim_ops, f.sim, f.image,
			       XMM626X_IMAGE_MIN_SIZE, f.nv,
			       XMM626X_NV_SIZE - 1, &chip);
	KUNIT_EXPECT_EQ(test, ret, -EINVAL);
	/* nothing reached the modem */
	KUNIT_EXPECT_EQ(test, f.sim->state, SIM_HELLO);
	KUNIT_EXPECT_EQ(test, f.sim->in_have, (size_t)0);
	boot_fixture_free(&f);
}

static void xmm626x_test_boot_silent(struct kunit *test)
{
	struct boot_fixture f;
	u8 chip;
	int ret;

	boot_fixture_init(test, &f);
	/* a boot ROM that never answers */
	f.sim->ignore_hellos = 1000;
	ret = xmm626x_boot_run(&sim_ops, f.sim, f.image,
			       XMM626X_IMAGE_MIN_SIZE, f.nv,
			       XMM626X_NV_SIZE, &chip);
	KUNIT_EXPECT_EQ(test, ret, -ETIMEDOUT);
	/* it gave up after a bounded number of tries */
	KUNIT_EXPECT_EQ(test, f.sim->ignore_hellos, 1000U - 50U);
	KUNIT_EXPECT_EQ(test, f.sim->failures, 0U);
	boot_fixture_free(&f);
}

static void xmm626x_test_boot_deaf(struct kunit *test)
{
	struct boot_fixture f;
	u8 chip;
	int ret;

	boot_fixture_init(test, &f);
	/* a boot ROM whose endpoint never takes the hello */
	f.sim->refuse_hellos = 1000;
	ret = xmm626x_boot_run(&sim_ops, f.sim, f.image,
			       XMM626X_IMAGE_MIN_SIZE, f.nv,
			       XMM626X_NV_SIZE, &chip);
	KUNIT_EXPECT_EQ(test, ret, -ETIMEDOUT);
	KUNIT_EXPECT_EQ(test, f.sim->refuse_hellos, 1000U - 50U);
	KUNIT_EXPECT_EQ(test, f.sim->state, SIM_HELLO);
	boot_fixture_free(&f);
}

/* ---- HSIC relink after HW_RESET ---- */

enum link_event {
	EV_LA_LOW = 1,
	EV_LA_HIGH,
	EV_STOP,
	EV_WAIT,
	EV_START,
	EV_SLEEP,	/* followed by the time in the next entry */
};

struct link_sim {
	int ev[16];
	unsigned int n;
	bool wakeup_stuck;
	int stop_ret, start_ret;
	unsigned int wait_timeout;
};

static void link_log(struct link_sim *l, int ev)
{
	if (l->n < ARRAY_SIZE(l->ev))
		l->ev[l->n++] = ev;
}

static void link_sim_active(void *ctx, bool on)
{
	link_log(ctx, on ? EV_LA_HIGH : EV_LA_LOW);
}

static int link_sim_wait(void *ctx, unsigned int timeout_ms)
{
	struct link_sim *l = ctx;

	l->wait_timeout = timeout_ms;
	link_log(l, EV_WAIT);
	return l->wakeup_stuck ? -ETIMEDOUT : 0;
}

static void link_sim_sleep(void *ctx, unsigned int ms)
{
	link_log(ctx, EV_SLEEP);
	link_log(ctx, ms);
}

static int link_sim_stop(void *ctx)
{
	struct link_sim *l = ctx;

	link_log(l, EV_STOP);
	return l->stop_ret;
}

static int link_sim_start(void *ctx)
{
	struct link_sim *l = ctx;

	link_log(l, EV_START);
	return l->start_ret;
}

static const struct xmm626x_link_ops link_sim_ops = {
	.link_active = link_sim_active,
	.wait_wakeup_low = link_sim_wait,
	.sleep = link_sim_sleep,
	.host_stop = link_sim_stop,
	.host_start = link_sim_start,
};

static const int link_expect_full[] = {
	EV_SLEEP, XMM626X_RELINK_SETTLE_MS, EV_LA_LOW, EV_STOP, EV_WAIT,
	EV_SLEEP, XMM626X_RELINK_START_MS, EV_LA_HIGH, EV_START,
};

static void xmm626x_test_relink(struct kunit *test)
{
	struct link_sim l = { };

	KUNIT_EXPECT_EQ(test, xmm626x_relink_run(&link_sim_ops, &l, 1234), 0);
	KUNIT_EXPECT_EQ(test, l.wait_timeout, 1234U);
	KUNIT_ASSERT_EQ(test, l.n, (unsigned int)ARRAY_SIZE(link_expect_full));
	KUNIT_EXPECT_MEMEQ(test, l.ev, link_expect_full,
			   sizeof(link_expect_full));
}

static void xmm626x_test_relink_no_stop(struct kunit *test)
{
	/* the PHY reset path has nothing to take down first */
	static const int expect[] = {
		EV_SLEEP, XMM626X_RELINK_SETTLE_MS, EV_LA_LOW, EV_WAIT,
		EV_SLEEP, XMM626X_RELINK_START_MS, EV_LA_HIGH, EV_START,
	};
	struct xmm626x_link_ops ops = link_sim_ops;
	struct link_sim l = { };

	ops.host_stop = NULL;
	KUNIT_EXPECT_EQ(test, xmm626x_relink_run(&ops, &l, 10), 0);
	KUNIT_ASSERT_EQ(test, l.n, (unsigned int)ARRAY_SIZE(expect));
	KUNIT_EXPECT_MEMEQ(test, l.ev, expect, sizeof(expect));
}

static void xmm626x_test_relink_errors(struct kunit *test)
{
	struct link_sim l = { };

	/* HOST_WAKEUP stuck high: carry on, the caller times out later */
	l.wakeup_stuck = true;
	KUNIT_EXPECT_EQ(test, xmm626x_relink_run(&link_sim_ops, &l, 10), 0);
	KUNIT_EXPECT_MEMEQ(test, l.ev, link_expect_full,
			   sizeof(link_expect_full));

	/* the port could not be brought back: report it */
	memset(&l, 0, sizeof(l));
	l.start_ret = -EIO;
	KUNIT_EXPECT_EQ(test, xmm626x_relink_run(&link_sim_ops, &l, 10), -EIO);
	KUNIT_EXPECT_EQ(test, l.n, (unsigned int)ARRAY_SIZE(link_expect_full));

	/* the port could not be taken down: stop, LINK_ACTIVE stays low */
	memset(&l, 0, sizeof(l));
	l.stop_ret = -EBUSY;
	KUNIT_EXPECT_EQ(test, xmm626x_relink_run(&link_sim_ops, &l, 10),
			-EBUSY);
	KUNIT_EXPECT_EQ(test, l.n, 4U);
	KUNIT_EXPECT_EQ(test, l.ev[l.n - 1], EV_STOP);
	KUNIT_EXPECT_EQ(test, l.ev[l.n - 2], EV_LA_LOW);
}

static struct kunit_case samsung_modem_cases[] = {
	KUNIT_CASE(sipc4_test_encode_fmt),
	KUNIT_CASE(sipc4_test_encode_rfs),
	KUNIT_CASE(sipc4_test_encode_reject),
	KUNIT_CASE(sipc4_test_rx_whole),
	KUNIT_CASE(sipc4_test_rx_bytewise),
	KUNIT_CASE(sipc4_test_rx_resync),
	KUNIT_CASE(sipc4_test_rx_wrong_end_is_start),
	KUNIT_CASE(sipc4_test_rx_fragments),
	KUNIT_CASE(sipc4_test_rx_rfs),
	KUNIT_CASE(sipc4_test_rx_oversize),
	KUNIT_CASE(sipc4_test_raw_wrap),
	KUNIT_CASE(sipc4_test_raw_wrap_reject),
	KUNIT_CASE(sipc4_test_raw_parse),
	KUNIT_CASE(sipc4_test_pdp_map),
	KUNIT_CASE(sipc4_test_rx_raw_stream),
	KUNIT_CASE(sipc4_test_rx_raw_bad),
	KUNIT_CASE(sipc4_test_rx_raw_max),
	KUNIT_CASE(sipc4_test_flow),
	KUNIT_CASE(xmm626x_test_checksum),
	KUNIT_CASE(xmm626x_test_whitelist),
	KUNIT_CASE(xmm626x_test_cmd_layout),
	KUNIT_CASE(xmm626x_test_boot),
	KUNIT_CASE(xmm626x_test_boot_args),
	KUNIT_CASE(xmm626x_test_boot_silent),
	KUNIT_CASE(xmm626x_test_boot_deaf),
	KUNIT_CASE(xmm626x_test_relink),
	KUNIT_CASE(xmm626x_test_relink_no_stop),
	KUNIT_CASE(xmm626x_test_relink_errors),
	{ }
};

static struct kunit_suite samsung_modem_suite = {
	.name = "samsung-modem",
	.test_cases = samsung_modem_cases,
};

kunit_test_suite(samsung_modem_suite);

MODULE_DESCRIPTION("KUnit tests for the Samsung modem framing and boot");
MODULE_LICENSE("GPL");
