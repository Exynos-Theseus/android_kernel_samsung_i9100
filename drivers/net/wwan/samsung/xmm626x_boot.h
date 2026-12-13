/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Intel XMM626x boot ROM protocol, Samsung image layout
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#ifndef _SAMSUNG_XMM626X_BOOT_H
#define _SAMSUNG_XMM626X_BOOT_H

#include <linux/types.h>

/* Layout of the Samsung modem image (the MODEM partition) */
#define XMM626X_PSI_OFFSET		0x0
#define XMM626X_PSI_SIZE		0xf000
#define XMM626X_EBL_OFFSET		0xf000
#define XMM626X_EBL_SIZE		0x19000
#define XMM626X_FW_OFFSET		0x28000
#define XMM626X_FW_SIZE			0x9d8000
#define XMM626X_SEC_OFFSET		0x9ff800
#define XMM626X_SEC_SIZE		0x800
#define XMM626X_IMAGE_MIN_SIZE		0xa00000

#define XMM626X_NV_SIZE			0x200000

/* Boot ROM commands; the driver refuses every other code. */
#define XMM626X_CMD_PORT_CONFIG		0x0086
#define XMM626X_CMD_SEC_START		0x0204
#define XMM626X_CMD_SEC_END		0x0205
#define XMM626X_CMD_HW_RESET		0x0208
#define XMM626X_CMD_SET_ADDRESS		0x0802
#define XMM626X_CMD_WRITE_BLOCK		0x0804

/* The only two load addresses the driver will ever send */
#define XMM626X_FW_ADDRESS		0x60300000
#define XMM626X_NV_ADDRESS		0x60e80000

#define XMM626X_CMD_HDR_LEN		8
#define XMM626X_BLOCK			0x4000
#define XMM626X_CMD_BUF_LEN		(XMM626X_CMD_HDR_LEN + XMM626X_BLOCK)

/**
 * struct xmm626x_boot_ops - byte pipe to the boot ROM
 * @write: send all of @len bytes, or fail
 * @read: receive exactly @len bytes within @timeout_ms, or fail
 *	  (-ETIMEDOUT if nothing complete arrived in time)
 */
struct xmm626x_boot_ops {
	int (*write)(void *ctx, const void *buf, size_t len);
	int (*read)(void *ctx, void *buf, size_t len, unsigned int timeout_ms);
};

/* Load-address bookkeeping, so that WRITE_BLOCK cannot leave its region */
struct xmm626x_boot_state {
	u32 address;		/* 0: no SET_ADDRESS accepted yet */
	size_t written;
	size_t limit;
};

u8 xmm626x_xor(const u8 *data, size_t len);
u16 xmm626x_cmd_checksum(u16 code, const u8 *data, size_t len);
int xmm626x_cmd_fixed_size(u16 code);
int xmm626x_cmd_build(struct xmm626x_boot_state *st, u16 code,
		      const u8 *data, size_t len, u8 *out, size_t out_len);

int xmm626x_boot_run(const struct xmm626x_boot_ops *ops, void *ctx,
		     const u8 *image, size_t image_len,
		     const u8 *nv, size_t nv_len, u8 *chip_id);

/* Time between HW_RESET and dropping LINK_ACTIVE */
#define XMM626X_RELINK_SETTLE_MS	300
/* Time between HOST_WAKEUP going low and raising LINK_ACTIVE again */
#define XMM626X_RELINK_START_MS		500

/**
 * struct xmm626x_link_ops - HSIC link control around HW_RESET
 * @link_active: drive the LINK_ACTIVE line
 * @wait_wakeup_low: wait up to @timeout_ms for HOST_WAKEUP to drop;
 *		     -ETIMEDOUT if it stayed high
 * @sleep: sleep for @ms milliseconds
 * @host_stop: take the HSIC port down, or nothing (may be NULL)
 * @host_start: bring the HSIC port back with a fresh link
 */
struct xmm626x_link_ops {
	void (*link_active)(void *ctx, bool on);
	int (*wait_wakeup_low)(void *ctx, unsigned int timeout_ms);
	void (*sleep)(void *ctx, unsigned int ms);
	int (*host_stop)(void *ctx);
	int (*host_start)(void *ctx);
};

int xmm626x_relink_run(const struct xmm626x_link_ops *ops, void *ctx,
		       unsigned int wake_timeout_ms);

#endif
