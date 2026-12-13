// SPDX-License-Identifier: GPL-2.0-only
/*
 * Intel XMM626x boot ROM protocol, Samsung image layout
 *
 * The boot ROM receives a small loader (PSI), a second loader (EBL), and
 * then a series of commands that place the firmware and the NV data at
 * fixed addresses before resetting into the firmware. Only the command
 * codes and the two load addresses listed in xmm626x_boot.h are ever
 * sent, and every write stays inside the region its address belongs to.
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#include <linux/errno.h>
#include <linux/export.h>
#include <linux/minmax.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "xmm626x_boot.h"

#define XMM626X_HELLO			"ATAT"
#define XMM626X_HELLO_TRIES		50
#define XMM626X_HELLO_TIMEOUT_MS	100

#define XMM626X_PSI_MAGIC		0x30
#define XMM626X_PSI_PAD			0xff
#define XMM626X_PSI_STATUS_LEN		24	/* 22 unknown bytes, 2 CRC acks */
#define XMM626X_PSI_ACK			0xaa00
#define XMM626X_EBL_SIZE_ACK		0xcccc
#define XMM626X_EBL_ACK			0xa551
#define XMM626X_ACK_TRIES		50
#define XMM626X_ACK_TIMEOUT_MS		1000

#define XMM626X_PORT_CONFIG_LEN		0x4c
#define XMM626X_PORT_CONFIG_TIMEOUT_MS	2000
#define XMM626X_SEC_END_MAGIC		0x0000
#define XMM626X_HW_RESET_MAGIC		0x00111001

u8 xmm626x_xor(const u8 *data, size_t len)
{
	u8 crc = 0;

	while (len--)
		crc ^= *data++;
	return crc;
}
EXPORT_SYMBOL_GPL(xmm626x_xor);

u16 xmm626x_cmd_checksum(u16 code, const u8 *data, size_t len)
{
	u16 sum = (len & 0xffff) + code;
	size_t i;

	for (i = 0; i < len; i++)
		sum += data[i];
	return sum;
}
EXPORT_SYMBOL_GPL(xmm626x_cmd_checksum);

/* Size of the zero-padded data area of a command, or -EPERM if unknown */
int xmm626x_cmd_fixed_size(u16 code)
{
	switch (code) {
	case XMM626X_CMD_PORT_CONFIG:
		return 0x800;
	case XMM626X_CMD_SEC_START:
	case XMM626X_CMD_SEC_END:
	case XMM626X_CMD_HW_RESET:
	case XMM626X_CMD_SET_ADDRESS:
	case XMM626X_CMD_WRITE_BLOCK:
		return XMM626X_BLOCK;
	default:
		return -EPERM;
	}
}
EXPORT_SYMBOL_GPL(xmm626x_cmd_fixed_size);

/**
 * xmm626x_cmd_build - build one boot ROM command, enforcing the whitelist
 * @st: load-address state, carried across the commands of one boot
 * @code: command code
 * @data: command data
 * @len: length of @data
 * @out: output buffer
 * @out_len: size of @out
 *
 * Return: the command length, -EPERM for anything outside the whitelist,
 * or another negative error code.
 */
int xmm626x_cmd_build(struct xmm626x_boot_state *st, u16 code,
		      const u8 *data, size_t len, u8 *out, size_t out_len)
{
	int fixed = xmm626x_cmd_fixed_size(code);
	u32 addr;

	if (fixed < 0)
		return fixed;
	if (!len || len > fixed)
		return -EINVAL;
	if (out_len < XMM626X_CMD_HDR_LEN + fixed)
		return -ENOSPC;

	switch (code) {
	case XMM626X_CMD_SET_ADDRESS:
		if (len != sizeof(u32))
			return -EINVAL;
		addr = get_unaligned_le32(data);
		if (addr == XMM626X_FW_ADDRESS)
			st->limit = XMM626X_FW_SIZE;
		else if (addr == XMM626X_NV_ADDRESS)
			st->limit = XMM626X_NV_SIZE;
		else
			return -EPERM;
		st->address = addr;
		st->written = 0;
		break;
	case XMM626X_CMD_WRITE_BLOCK:
		if (!st->address || len > st->limit - st->written)
			return -EPERM;
		st->written += len;
		break;
	default:
		/* Any other command closes the load region. */
		st->address = 0;
		st->written = 0;
		st->limit = 0;
		break;
	}

	put_unaligned_le16(xmm626x_cmd_checksum(code, data, len), out);
	put_unaligned_le16(code, out + 2);
	put_unaligned_le32(len, out + 4);
	memcpy(out + XMM626X_CMD_HDR_LEN, data, len);
	memset(out + XMM626X_CMD_HDR_LEN + len, 0, fixed - len);

	return XMM626X_CMD_HDR_LEN + fixed;
}
EXPORT_SYMBOL_GPL(xmm626x_cmd_build);

struct xmm626x_boot {
	const struct xmm626x_boot_ops *ops;
	void *ctx;
	struct xmm626x_boot_state st;
	u8 *buf;		/* XMM626X_CMD_BUF_LEN bytes */
};

static int xmm626x_write(struct xmm626x_boot *b, const void *buf, size_t len)
{
	return b->ops->write(b->ctx, buf, len);
}

static int xmm626x_read(struct xmm626x_boot *b, void *buf, size_t len,
			unsigned int timeout_ms)
{
	return b->ops->read(b->ctx, buf, len, timeout_ms);
}

/* Read 16-bit values until @ack arrives */
static int xmm626x_wait_ack16(struct xmm626x_boot *b, u16 ack)
{
	u8 v[2];
	int i, ret;

	for (i = 0; i < XMM626X_ACK_TRIES; i++) {
		ret = xmm626x_read(b, v, sizeof(v), XMM626X_ACK_TIMEOUT_MS);
		if (ret)
			return ret;
		if (get_unaligned_le16(v) == ack)
			return 0;
	}
	return -EPROTO;
}

static int xmm626x_cmd(struct xmm626x_boot *b, u16 code, const u8 *data,
		       size_t len, bool wait_reply)
{
	int fixed = xmm626x_cmd_fixed_size(code);
	int n, ret;

	n = xmm626x_cmd_build(&b->st, code, data, len, b->buf,
			      XMM626X_CMD_BUF_LEN);
	if (n < 0)
		return n;
	ret = xmm626x_write(b, b->buf, n);
	if (ret || !wait_reply)
		return ret;

	ret = xmm626x_read(b, b->buf, XMM626X_CMD_HDR_LEN,
			   XMM626X_ACK_TIMEOUT_MS);
	if (ret)
		return ret;
	if (get_unaligned_le16(b->buf + 2) != code)
		return -EPROTO;
	return xmm626x_read(b, b->buf, fixed, XMM626X_ACK_TIMEOUT_MS);
}

static int xmm626x_hello(struct xmm626x_boot *b, u8 *chip_id)
{
	u8 reply[2];
	int i, ret;

	for (i = 0; i < XMM626X_HELLO_TRIES; i++) {
		ret = xmm626x_write(b, XMM626X_HELLO, strlen(XMM626X_HELLO));
		/* a ROM that is not listening yet does not take the hello */
		if (ret == -ETIMEDOUT)
			continue;
		if (ret)
			return ret;
		ret = xmm626x_read(b, reply, sizeof(reply),
				   XMM626X_HELLO_TIMEOUT_MS);
		if (!ret) {
			/* reply[0] is an acknowledgment, reply[1] the chip */
			*chip_id = reply[1];
			return 0;
		}
		if (ret != -ETIMEDOUT)
			return ret;
	}
	return -ETIMEDOUT;
}

static int xmm626x_send_psi(struct xmm626x_boot *b, const u8 *psi, size_t len)
{
	u8 hdr[4] = { XMM626X_PSI_MAGIC, 0, 0, XMM626X_PSI_PAD };
	u8 crc = xmm626x_xor(psi, len);
	int ret;

	put_unaligned_le16(len, hdr + 1);
	ret = xmm626x_write(b, hdr, sizeof(hdr));
	if (!ret)
		ret = xmm626x_write(b, psi, len);
	if (!ret)
		ret = xmm626x_write(b, &crc, 1);
	if (!ret)
		ret = xmm626x_read(b, b->buf, XMM626X_PSI_STATUS_LEN,
				   XMM626X_PSI_STATUS_LEN * 100);
	if (!ret)
		ret = xmm626x_wait_ack16(b, XMM626X_PSI_ACK);
	return ret;
}

static int xmm626x_send_ebl(struct xmm626x_boot *b, const u8 *ebl, size_t len)
{
	u8 size[4], crc = xmm626x_xor(ebl, len);
	size_t off, n;
	int ret;

	put_unaligned_le32(len, size);
	ret = xmm626x_write(b, size, sizeof(size));
	if (!ret)
		ret = xmm626x_wait_ack16(b, XMM626X_EBL_SIZE_ACK);
	for (off = 0; !ret && off < len; off += n) {
		n = min_t(size_t, len - off, XMM626X_BLOCK);
		ret = xmm626x_write(b, ebl + off, n);
	}
	if (!ret)
		ret = xmm626x_write(b, &crc, 1);
	if (!ret)
		ret = xmm626x_wait_ack16(b, XMM626X_EBL_ACK);
	return ret;
}

static int xmm626x_port_config(struct xmm626x_boot *b)
{
	u8 cfg[XMM626X_PORT_CONFIG_LEN];
	int ret;

	ret = xmm626x_read(b, cfg, sizeof(cfg), XMM626X_PORT_CONFIG_TIMEOUT_MS);
	if (ret)
		return ret;
	return xmm626x_cmd(b, XMM626X_CMD_PORT_CONFIG, cfg, sizeof(cfg), true);
}

static int xmm626x_load(struct xmm626x_boot *b, u32 addr, const u8 *data,
			size_t len)
{
	u8 a[4];
	size_t off, n;
	int ret;

	put_unaligned_le32(addr, a);
	ret = xmm626x_cmd(b, XMM626X_CMD_SET_ADDRESS, a, sizeof(a), true);
	for (off = 0; !ret && off < len; off += n) {
		n = min_t(size_t, len - off, XMM626X_BLOCK);
		ret = xmm626x_cmd(b, XMM626X_CMD_WRITE_BLOCK, data + off, n,
				  false);
	}
	return ret;
}

/**
 * xmm626x_boot_run - boot the modem from its boot ROM
 * @ops: byte pipe to the boot ROM
 * @ctx: context for @ops
 * @image: the Samsung modem image
 * @image_len: length of @image, at least XMM626X_IMAGE_MIN_SIZE
 * @nv: the NV data, exactly XMM626X_NV_SIZE bytes
 * @nv_len: length of @nv
 * @chip_id: set to the chip identifier the boot ROM reports
 *
 * Ends with the reset command; the modem then leaves the bus and comes
 * back running the firmware.
 *
 * Return: 0, or a negative error code naming the failed step's cause.
 */
int xmm626x_boot_run(const struct xmm626x_boot_ops *ops, void *ctx,
		     const u8 *image, size_t image_len,
		     const u8 *nv, size_t nv_len, u8 *chip_id)
{
	struct xmm626x_boot b = { .ops = ops, .ctx = ctx };
	u8 v[4];
	int ret;

	if (image_len < XMM626X_IMAGE_MIN_SIZE || nv_len != XMM626X_NV_SIZE)
		return -EINVAL;

	b.buf = kmalloc(XMM626X_CMD_BUF_LEN, GFP_KERNEL);
	if (!b.buf)
		return -ENOMEM;

	ret = xmm626x_hello(&b, chip_id);
	if (!ret)
		ret = xmm626x_send_psi(&b, image + XMM626X_PSI_OFFSET,
				       XMM626X_PSI_SIZE);
	if (!ret)
		ret = xmm626x_send_ebl(&b, image + XMM626X_EBL_OFFSET,
				       XMM626X_EBL_SIZE);
	if (!ret)
		ret = xmm626x_port_config(&b);
	if (!ret)
		ret = xmm626x_cmd(&b, XMM626X_CMD_SEC_START,
				  image + XMM626X_SEC_OFFSET,
				  XMM626X_SEC_SIZE, true);
	if (!ret)
		ret = xmm626x_load(&b, XMM626X_FW_ADDRESS,
				   image + XMM626X_FW_OFFSET, XMM626X_FW_SIZE);
	if (!ret)
		ret = xmm626x_load(&b, XMM626X_NV_ADDRESS, nv, nv_len);
	if (!ret) {
		put_unaligned_le16(XMM626X_SEC_END_MAGIC, v);
		ret = xmm626x_cmd(&b, XMM626X_CMD_SEC_END, v, 2, true);
	}
	if (!ret) {
		put_unaligned_le32(XMM626X_HW_RESET_MAGIC, v);
		ret = xmm626x_cmd(&b, XMM626X_CMD_HW_RESET, v, 4, false);
	}

	kfree(b.buf);
	return ret;
}
EXPORT_SYMBOL_GPL(xmm626x_boot_run);

/**
 * xmm626x_relink_run() - bring the HSIC link back after HW_RESET
 * @ops: link control
 * @ctx: passed to @ops
 * @wake_timeout_ms: how long the firmware may keep HOST_WAKEUP high
 *
 * The firmware starts on the same port once the boot ROM has taken
 * HW_RESET. LINK_ACTIVE goes low, the port is taken down, the firmware
 * is given time to start (it drops HOST_WAKEUP when it is ready),
 * LINK_ACTIVE goes high again and only then is the port brought back.
 * A firmware that keeps HOST_WAKEUP high is not fatal here: the caller
 * still waits for the main device to appear.
 *
 * Return: 0, or the error of @host_stop or @host_start. LINK_ACTIVE
 * stays low if the port could not be taken down.
 */
int xmm626x_relink_run(const struct xmm626x_link_ops *ops, void *ctx,
		       unsigned int wake_timeout_ms)
{
	int ret;

	ops->sleep(ctx, XMM626X_RELINK_SETTLE_MS);
	ops->link_active(ctx, false);
	if (ops->host_stop) {
		ret = ops->host_stop(ctx);
		if (ret)
			return ret;
	}
	ops->wait_wakeup_low(ctx, wake_timeout_ms);
	ops->sleep(ctx, XMM626X_RELINK_START_MS);
	ops->link_active(ctx, true);
	return ops->host_start(ctx);
}
EXPORT_SYMBOL_GPL(xmm626x_relink_run);
