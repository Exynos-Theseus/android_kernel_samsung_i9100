// SPDX-License-Identifier: GPL-2.0-only
/*
 * Intel XMM626x modem on a Samsung HSIC link (Galaxy S II)
 *
 * The modem has no storage of its own for the firmware. Every power-up
 * starts its boot ROM on the HSIC bus, the host sends the firmware image
 * and the NV data, and the modem resets and comes back as a second USB
 * device with one CDC ACM style interface pair per channel.
 *
 * Interface to userspace (sysfs attributes of the platform device):
 *
 *   nv_data  write-only binary, exactly XMM626X_NV_SIZE bytes, written
 *            from offset 0 in order before every boot. The kernel keeps
 *            no copy after the boot attempt.
 *   control  write "boot" or "off". "boot" returns once the modem is
 *            online, or with the error that stopped it.
 *   state    "off", "booting", "online" or "crashed"; changes are
 *            signalled with sysfs_notify() and a KOBJ_CHANGE uevent.
 *
 * The FMT and RFS channels appear as WWAN ports of type SIPC and
 * SIPC_RFS, one message per read() or write().
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/gpio/consumer.h>
#include <linux/interrupt.h>
#include <linux/kref.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/phy/phy.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/usb.h>
#include <linux/usb/cdc.h>
#include <linux/wwan.h>

#include "sipc4.h"
#include "xmm626x_boot.h"

#define XMM626X_ROM_TIMEOUT_MS		10000
#define XMM626X_MAIN_TIMEOUT_MS		15000
#define XMM626X_WAKE_TIMEOUT_MS		10000
/* A command reply is 8 + 0x4000 bytes; read in 4 KiB pieces. */
#define XMM626X_ROM_CHUNK		4096
#define XMM626X_ROM_FIFO		(XMM626X_CMD_BUF_LEN + XMM626X_ROM_CHUNK)
#define XMM626X_RX_URBS			4
#define XMM626X_RX_BUF			(16 * 1024)

static bool host_rebind;
module_param(host_rebind, bool, 0644);
MODULE_PARM_DESC(host_rebind,
		 "Restart the whole HSIC host controller instead of resetting the HSIC PHY");

/* Interface pair number of each channel on the main device */
#define XMM626X_PIPE_FMT		0
#define XMM626X_PIPE_RFS		2

enum xmm626x_state {
	XMM626X_OFF,
	XMM626X_BOOTING,
	XMM626X_ONLINE,
	XMM626X_CRASHED,
};

static const char * const xmm626x_state_names[] = {
	[XMM626X_OFF] = "off",
	[XMM626X_BOOTING] = "booting",
	[XMM626X_ONLINE] = "online",
	[XMM626X_CRASHED] = "crashed",
};

struct xmm626x;

/* The boot ROM device: a plain byte pipe */
struct xmm626x_rom {
	struct kref ref;
	struct usb_device *udev;
	struct usb_interface *comm;
	struct usb_interface *data;
	unsigned int in, out;
	u8 *bounce;		/* XMM626X_CMD_BUF_LEN bytes, DMA-safe */
	u8 *fifo;		/* XMM626X_ROM_FIFO bytes */
	size_t fifo_len;
	/*
	 * The boot ROM stops taking data on its OUT endpoint while what it
	 * sent on IN is not read, so IN is always kept busy: the URB below
	 * moves every packet into the FIFO, and reads wait on @wq.
	 */
	struct urb *rx_urb;
	u8 *rx_buf;		/* XMM626X_ROM_CHUNK bytes, DMA-safe */
	spinlock_t lock;	/* protects fifo, fifo_len, rx_err */
	wait_queue_head_t wq;
	int rx_err;
};

/* One channel of the main device */
struct xmm626x_pipe {
	struct xmm626x *mdm;
	struct usb_device *udev;
	struct usb_interface *comm;
	struct usb_interface *data;
	unsigned int in, out;
	enum sipc4_channel ch;
	struct sipc4_rx rx;
	spinlock_t rx_lock;	/* serialises the receive state machine */
	struct urb *rx_urb[XMM626X_RX_URBS];
	struct usb_anchor tx_anchor;
	struct wwan_port *port;
	bool gone;
};

struct xmm626x {
	struct device *dev;
	const char *fw_name;

	struct gpio_desc *cp_on;
	struct gpio_desc *reset;
	struct gpio_desc *reset_req;
	struct gpio_desc *pda_active;
	struct gpio_desc *phone_active;
	struct gpio_desc *cp_dump;
	struct gpio_desc *link_active;
	struct gpio_desc *host_wakeup;
	struct gpio_desc *slave_wakeup;

	struct mutex lock;		/* control, nv_data */
	u8 *nv;
	size_t nv_have;

	struct phy *hsic_phy;		/* optional, see xmm626x_host_start() */
	struct device *host;		/* HSIC controller, see xmm626x_host_start() */

	spinlock_t slock;		/* the fields below */
	enum xmm626x_state state;
	struct xmm626x_rom *rom;
	struct xmm626x_pipe *pipe[2];	/* FMT, RFS */
	struct completion rom_ready;
	struct completion main_ready;
};

/*
 * The USB side has to find the controller that powered the modem. A
 * board has a single modem, so a single registration is enough here.
 */
static DEFINE_SPINLOCK(xmm626x_global_lock);
static struct xmm626x *xmm626x_global;

static struct usb_driver xmm626x_usb_driver;

static void xmm626x_set_state(struct xmm626x *mdm, enum xmm626x_state state)
{
	char env[32];
	char *envp[] = { env, NULL };
	unsigned long flags;

	spin_lock_irqsave(&mdm->slock, flags);
	if (mdm->state == state) {
		spin_unlock_irqrestore(&mdm->slock, flags);
		return;
	}
	mdm->state = state;
	spin_unlock_irqrestore(&mdm->slock, flags);

	snprintf(env, sizeof(env), "MODEM_STATE=%s",
		 xmm626x_state_names[state]);
	sysfs_notify(&mdm->dev->kobj, NULL, "state");
	kobject_uevent_env(&mdm->dev->kobj, KOBJ_CHANGE, envp);
}

static enum xmm626x_state xmm626x_get_state(struct xmm626x *mdm)
{
	unsigned long flags;
	enum xmm626x_state state;

	spin_lock_irqsave(&mdm->slock, flags);
	state = mdm->state;
	spin_unlock_irqrestore(&mdm->slock, flags);
	return state;
}

/* Power sequence (protocol facts, spec part 1 section 2.2) */
static void xmm626x_power_on(struct xmm626x *mdm)
{
	gpiod_set_value_cansleep(mdm->cp_on, 0);
	gpiod_set_value_cansleep(mdm->reset, 1);
	fsleep(160);
	gpiod_set_value_cansleep(mdm->pda_active, 0);
	/* the modem needs more than 500 ms here at low temperature */
	msleep(500);
	gpiod_set_value_cansleep(mdm->reset, 0);
	fsleep(160);
	gpiod_set_value_cansleep(mdm->reset_req, 0);
	fsleep(160);
	gpiod_set_value_cansleep(mdm->cp_on, 1);
	/* a 60 us pulse: keep it short, do not sleep */
	udelay(60);
	gpiod_set_value_cansleep(mdm->cp_on, 0);
	msleep(20);
	gpiod_set_value_cansleep(mdm->pda_active, 1);
	gpiod_set_value_cansleep(mdm->link_active, 1);
}

static void xmm626x_power_off(struct xmm626x *mdm)
{
	gpiod_set_value_cansleep(mdm->link_active, 0);
	gpiod_set_value_cansleep(mdm->slave_wakeup, 0);
	gpiod_set_value_cansleep(mdm->cp_on, 0);
	gpiod_set_value_cansleep(mdm->reset, 1);
	gpiod_set_value_cansleep(mdm->reset_req, 1);
	gpiod_set_value_cansleep(mdm->pda_active, 0);
}

static void xmm626x_nv_wipe(struct xmm626x *mdm)
{
	if (mdm->nv)
		memzero_explicit(mdm->nv, XMM626X_NV_SIZE);
	kvfree(mdm->nv);
	mdm->nv = NULL;
	mdm->nv_have = 0;
}

/* ---- HSIC host ---- */

/*
 * Only a controller that carries the modem alone, on a root port, may be
 * restarted by this driver.
 */
static bool xmm626x_host_is_ours(struct usb_device *udev)
{
	struct usb_device *hub = udev->parent, *child;
	int port1;

	if (!hub || hub->parent)
		return false;
	usb_hub_for_each_child(hub, port1, child)
		if (child != udev)
			return false;
	return true;
}

static bool xmm626x_use_phy(struct xmm626x *mdm)
{
	return mdm->hsic_phy && !host_rebind;
}

/*
 * Two cases need a fresh HSIC link on Exynos4210. After HW_RESET the
 * firmware comes back on the same port, but the root port cannot reset
 * the link again (every port reset times out) until the PHY of the port
 * has been restarted. And a modem that is switched off never
 * disconnects, so its stale device would hold the port until the link
 * goes down.
 *
 * With an "hsic" PHY, the PHY and the host link of the port are put
 * through a reset and the EHCI controller keeps running. Without one,
 * or with host_rebind set, the controller driver is unbound and bound
 * again, which restarts the controller and all its PHYs.
 */
static int xmm626x_host_stop(void *ctx)
{
	struct xmm626x *mdm = ctx;

	if (!xmm626x_use_phy(mdm))
		device_release_driver(mdm->host);
	return 0;
}

static int xmm626x_host_start(void *ctx)
{
	struct xmm626x *mdm = ctx;
	int ret;

	if (xmm626x_use_phy(mdm))
		return phy_reset(mdm->hsic_phy);

	ret = device_attach(mdm->host);
	if (ret < 0)
		return ret;
	return ret ? 0 : -ENODEV;
}

static void xmm626x_link_set(void *ctx, bool on)
{
	struct xmm626x *mdm = ctx;

	gpiod_set_value_cansleep(mdm->link_active, on);
}

static int xmm626x_wait_wakeup_low(void *ctx, unsigned int timeout_ms)
{
	struct xmm626x *mdm = ctx;
	unsigned long timeout = jiffies + msecs_to_jiffies(timeout_ms);

	while (gpiod_get_value_cansleep(mdm->host_wakeup)) {
		if (time_after(jiffies, timeout)) {
			dev_warn(mdm->dev, "HOST_WAKEUP stayed high\n");
			return -ETIMEDOUT;
		}
		msleep(20);
	}
	return 0;
}

static void xmm626x_sleep(void *ctx, unsigned int ms)
{
	msleep(ms);
}

static const struct xmm626x_link_ops xmm626x_link_ops = {
	.link_active = xmm626x_link_set,
	.wait_wakeup_low = xmm626x_wait_wakeup_low,
	.sleep = xmm626x_sleep,
	.host_stop = xmm626x_host_stop,
	.host_start = xmm626x_host_start,
};

static bool xmm626x_can_restart(struct xmm626x *mdm)
{
	return xmm626x_use_phy(mdm) || mdm->host;
}

/* Clear whatever is left on the port. */
static void xmm626x_host_restart(struct xmm626x *mdm)
{
	int ret;

	if (!xmm626x_can_restart(mdm))
		return;
	xmm626x_host_stop(mdm);
	ret = xmm626x_host_start(mdm);
	if (ret)
		dev_warn(mdm->dev, "HSIC host restart failed: %d\n", ret);
}

/* After HW_RESET */
static int xmm626x_relink(struct xmm626x *mdm)
{
	int ret;

	if (!xmm626x_can_restart(mdm)) {
		dev_err(mdm->dev, "the HSIC host cannot be restarted\n");
		return -ENODEV;
	}
	ret = xmm626x_relink_run(&xmm626x_link_ops, mdm,
				 XMM626X_WAKE_TIMEOUT_MS);
	if (ret)
		dev_err(mdm->dev, "HSIC host restart failed: %d\n", ret);
	return ret;
}

/* Power off and clear the port. */
static void xmm626x_shutdown(struct xmm626x *mdm)
{
	unsigned long flags;
	bool attached;

	xmm626x_power_off(mdm);
	/* set before the disconnects so they do not count as a crash */
	xmm626x_set_state(mdm, XMM626X_OFF);
	spin_lock_irqsave(&mdm->slock, flags);
	attached = mdm->rom || mdm->pipe[0] || mdm->pipe[1];
	spin_unlock_irqrestore(&mdm->slock, flags);
	if (attached)
		xmm626x_host_restart(mdm);
}

/* ---- boot ROM byte pipe ---- */

static void xmm626x_rom_release(struct kref *ref)
{
	struct xmm626x_rom *rom = container_of(ref, struct xmm626x_rom, ref);

	usb_free_urb(rom->rx_urb);
	kfree(rom->rx_buf);
	usb_put_dev(rom->udev);
	kfree(rom->fifo);
	kfree(rom->bounce);
	kfree(rom);
}

static void xmm626x_rom_rx_complete(struct urb *urb)
{
	struct xmm626x_rom *rom = urb->context;
	unsigned long flags;
	bool again = false;

	spin_lock_irqsave(&rom->lock, flags);
	if (urb->status) {
		rom->rx_err = urb->status;
	} else if (urb->actual_length > XMM626X_ROM_FIFO - rom->fifo_len) {
		rom->rx_err = -EOVERFLOW;
	} else {
		memcpy(rom->fifo + rom->fifo_len, rom->rx_buf,
		       urb->actual_length);
		rom->fifo_len += urb->actual_length;
		again = true;
	}
	spin_unlock_irqrestore(&rom->lock, flags);
	if (again && usb_submit_urb(urb, GFP_ATOMIC)) {
		spin_lock_irqsave(&rom->lock, flags);
		rom->rx_err = -EIO;
		spin_unlock_irqrestore(&rom->lock, flags);
	}
	wake_up(&rom->wq);
}

static bool xmm626x_rom_ready(struct xmm626x_rom *rom, size_t len)
{
	unsigned long flags;
	bool ready;

	spin_lock_irqsave(&rom->lock, flags);
	ready = rom->fifo_len >= len || rom->rx_err;
	spin_unlock_irqrestore(&rom->lock, flags);
	return ready;
}

static int xmm626x_rom_write(void *ctx, const void *buf, size_t len)
{
	struct xmm626x_rom *rom = ctx;
	size_t off, n;
	int actual, ret;

	for (off = 0; off < len; off += n) {
		n = min_t(size_t, len - off, XMM626X_CMD_BUF_LEN);
		memcpy(rom->bounce, buf + off, n);
		/*
		 * The boot ROM only takes the hello once it is listening:
		 * keep that write short so the next try comes soon.
		 */
		ret = usb_bulk_msg(rom->udev, rom->out, rom->bounce, n,
				   &actual, n <= 4 ? 300 : 5000);
		if (ret)
			return ret;
		if (actual != n)
			return -EIO;
		/*
		 * A transfer that fills its last packet ends with a
		 * zero-length packet, or the boot ROM runs it together
		 * with the next one.
		 */
		if (!(n % usb_maxpacket(rom->udev, rom->out))) {
			ret = usb_bulk_msg(rom->udev, rom->out, rom->bounce, 0,
					   &actual, 5000);
			if (ret)
				return ret;
		}
	}
	return 0;
}

static int xmm626x_rom_read(void *ctx, void *buf, size_t len,
			    unsigned int timeout_ms)
{
	struct xmm626x_rom *rom = ctx;
	unsigned long flags;
	int ret = 0;

	if (len > XMM626X_ROM_FIFO)
		return -EINVAL;
	if (!wait_event_timeout(rom->wq, xmm626x_rom_ready(rom, len),
				msecs_to_jiffies(timeout_ms)))
		return -ETIMEDOUT;

	spin_lock_irqsave(&rom->lock, flags);
	if (rom->fifo_len >= len) {
		memcpy(buf, rom->fifo, len);
		memmove(rom->fifo, rom->fifo + len, rom->fifo_len - len);
		rom->fifo_len -= len;
	} else {
		ret = rom->rx_err;
	}
	spin_unlock_irqrestore(&rom->lock, flags);
	return ret;
}

static const struct xmm626x_boot_ops xmm626x_rom_ops = {
	.write = xmm626x_rom_write,
	.read = xmm626x_rom_read,
};

/* ---- main device channels ---- */

static void xmm626x_deliver(void *ctx, const u8 *msg, size_t len)
{
	struct xmm626x_pipe *pipe = ctx;
	struct sk_buff *skb;

	skb = alloc_skb(len, GFP_ATOMIC);
	if (!skb) {
		pipe->rx.dropped++;
		return;
	}
	skb_put_data(skb, msg, len);
	wwan_port_rx(pipe->port, skb);
}

static void xmm626x_rx_complete(struct urb *urb)
{
	struct xmm626x_pipe *pipe = urb->context;
	unsigned long flags;

	switch (urb->status) {
	case 0:
		break;
	case -ENOENT:
	case -ECONNRESET:
	case -ESHUTDOWN:
	case -ENODEV:
	case -EPROTO:
		return;
	default:
		dev_dbg(&pipe->comm->dev, "rx status %d\n", urb->status);
		goto resubmit;
	}

	spin_lock_irqsave(&pipe->rx_lock, flags);
	sipc4_rx_feed(&pipe->rx, urb->transfer_buffer, urb->actual_length,
		      GFP_ATOMIC);
	spin_unlock_irqrestore(&pipe->rx_lock, flags);

resubmit:
	if (!READ_ONCE(pipe->gone))
		usb_submit_urb(urb, GFP_ATOMIC);
}

static void xmm626x_tx_complete(struct urb *urb)
{
	kfree(urb->transfer_buffer);
}

/*
 * Opening the FMT channel tells the firmware the AP side is ready: one
 * unframed ASCII 'a' on the FMT pipe. Until then the modem sends nothing.
 */
static int xmm626x_port_start(struct wwan_port *port)
{
	struct xmm626x_pipe *pipe = wwan_port_get_drvdata(port);
	int actual, ret;
	u8 *buf;

	if (pipe->ch != SIPC4_CH_FMT)
		return 0;
	if (READ_ONCE(pipe->gone))
		return -ENODEV;

	buf = kmalloc(1, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	buf[0] = 'a';
	ret = usb_bulk_msg(pipe->udev, pipe->out, buf, 1, &actual, 1000);
	kfree(buf);
	if (ret)
		dev_err(&pipe->comm->dev, "IPC start: %d\n", ret);
	return ret;
}

static void xmm626x_port_stop(struct wwan_port *port)
{
}

static int xmm626x_port_tx(struct wwan_port *port, struct sk_buff *skb)
{
	struct xmm626x_pipe *pipe = wwan_port_get_drvdata(port);
	size_t len = sipc4_frame_len(pipe->ch, skb->len);
	struct urb *urb;
	u8 *buf;
	int ret;

	if (READ_ONCE(pipe->gone))
		return -ENODEV;
	if (skb_linearize(skb))
		return -ENOMEM;

	buf = kmalloc(len, GFP_KERNEL);
	if (!buf)
		return -ENOMEM;
	ret = sipc4_encode(pipe->ch, skb->data, skb->len, buf, len);
	if (ret < 0) {
		kfree(buf);
		return ret;
	}

	urb = usb_alloc_urb(0, GFP_KERNEL);
	if (!urb) {
		kfree(buf);
		return -ENOMEM;
	}
	usb_fill_bulk_urb(urb, pipe->udev, pipe->out, buf, ret,
			  xmm626x_tx_complete, pipe);
	usb_anchor_urb(urb, &pipe->tx_anchor);
	ret = usb_submit_urb(urb, GFP_KERNEL);
	if (ret) {
		usb_unanchor_urb(urb);
		kfree(buf);
	}
	usb_free_urb(urb);
	if (ret)
		return ret;

	consume_skb(skb);
	return 0;
}

static const struct wwan_port_ops xmm626x_port_ops = {
	.start = xmm626x_port_start,
	.stop = xmm626x_port_stop,
	.tx = xmm626x_port_tx,
};

static void xmm626x_pipe_free(struct xmm626x_pipe *pipe)
{
	int i;

	for (i = 0; i < XMM626X_RX_URBS; i++) {
		if (!pipe->rx_urb[i])
			continue;
		kfree(pipe->rx_urb[i]->transfer_buffer);
		usb_free_urb(pipe->rx_urb[i]);
	}
	sipc4_rx_free(&pipe->rx);
	usb_put_dev(pipe->udev);
	kfree(pipe);
}

static int xmm626x_pipe_start(struct xmm626x_pipe *pipe)
{
	int i, ret;

	for (i = 0; i < XMM626X_RX_URBS; i++) {
		struct urb *urb = usb_alloc_urb(0, GFP_KERNEL);
		void *buf;

		if (!urb)
			return -ENOMEM;
		pipe->rx_urb[i] = urb;
		buf = kmalloc(XMM626X_RX_BUF, GFP_KERNEL);
		if (!buf)
			return -ENOMEM;
		usb_fill_bulk_urb(urb, pipe->udev, pipe->in, buf,
				  XMM626X_RX_BUF, xmm626x_rx_complete, pipe);
	}
	for (i = 0; i < XMM626X_RX_URBS; i++) {
		ret = usb_submit_urb(pipe->rx_urb[i], GFP_KERNEL);
		if (ret)
			return ret;
	}
	return 0;
}

static void xmm626x_pipe_stop(struct xmm626x_pipe *pipe)
{
	int i;

	WRITE_ONCE(pipe->gone, true);
	for (i = 0; i < XMM626X_RX_URBS; i++)
		usb_kill_urb(pipe->rx_urb[i]);
	usb_kill_anchored_urbs(&pipe->tx_anchor);
}

/* ---- USB driver ---- */

static int xmm626x_find_data(struct usb_interface *intf,
			     struct usb_interface **data,
			     unsigned int *in, unsigned int *out)
{
	struct usb_device *udev = interface_to_usbdev(intf);
	struct usb_host_interface *alt = intf->cur_altsetting;
	struct usb_endpoint_descriptor *ep_in, *ep_out;
	struct usb_cdc_parsed_header hdr;
	struct usb_interface *d;
	u8 *buf = alt->extra;
	int len = alt->extralen;

	/* some devices put the class descriptors behind the endpoint */
	if (!len && alt->desc.bNumEndpoints) {
		buf = alt->endpoint[0].extra;
		len = alt->endpoint[0].extralen;
	}
	cdc_parse_cdc_header(&hdr, intf, buf, len);
	if (!hdr.usb_cdc_union_desc)
		return -ENODEV;

	d = usb_ifnum_to_if(udev, hdr.usb_cdc_union_desc->bSlaveInterface0);
	if (!d)
		return -ENODEV;
	if (usb_find_common_endpoints(d->cur_altsetting, &ep_in, &ep_out,
				      NULL, NULL))
		return -ENODEV;

	*data = d;
	*in = usb_rcvbulkpipe(udev, usb_endpoint_num(ep_in));
	*out = usb_sndbulkpipe(udev, usb_endpoint_num(ep_out));
	return 0;
}

static struct xmm626x *xmm626x_get_booting(void)
{
	struct xmm626x *mdm;

	spin_lock(&xmm626x_global_lock);
	mdm = xmm626x_global;
	spin_unlock(&xmm626x_global_lock);

	if (mdm && xmm626x_get_state(mdm) == XMM626X_BOOTING)
		return mdm;
	return NULL;
}

static int xmm626x_rom_probe(struct usb_interface *intf, struct xmm626x *mdm)
{
	struct xmm626x_rom *rom;
	unsigned long flags;
	int ret;

	rom = kzalloc(sizeof(*rom), GFP_KERNEL);
	if (!rom)
		return -ENOMEM;
	kref_init(&rom->ref);
	rom->comm = intf;
	spin_lock_init(&rom->lock);
	init_waitqueue_head(&rom->wq);
	rom->bounce = kmalloc(XMM626X_CMD_BUF_LEN, GFP_KERNEL);
	rom->fifo = kmalloc(XMM626X_ROM_FIFO, GFP_KERNEL);
	rom->rx_buf = kmalloc(XMM626X_ROM_CHUNK, GFP_KERNEL);
	rom->rx_urb = usb_alloc_urb(0, GFP_KERNEL);
	if (!rom->bounce || !rom->fifo || !rom->rx_buf || !rom->rx_urb) {
		usb_free_urb(rom->rx_urb);
		kfree(rom->rx_buf);
		kfree(rom->fifo);
		kfree(rom->bounce);
		kfree(rom);
		return -ENOMEM;
	}
	ret = xmm626x_find_data(intf, &rom->data, &rom->in, &rom->out);
	if (!ret)
		ret = usb_driver_claim_interface(&xmm626x_usb_driver,
						 rom->data, rom);
	if (ret) {
		usb_free_urb(rom->rx_urb);
		kfree(rom->rx_buf);
		kfree(rom->fifo);
		kfree(rom->bounce);
		kfree(rom);
		return ret;
	}
	rom->udev = usb_get_dev(interface_to_usbdev(intf));
	usb_fill_bulk_urb(rom->rx_urb, rom->udev, rom->in, rom->rx_buf,
			  XMM626X_ROM_CHUNK, xmm626x_rom_rx_complete, rom);
	ret = usb_submit_urb(rom->rx_urb, GFP_KERNEL);
	if (ret) {
		usb_driver_release_interface(&xmm626x_usb_driver, rom->data);
		kref_put(&rom->ref, xmm626x_rom_release);
		return ret;
	}
	usb_set_intfdata(intf, rom);

	spin_lock_irqsave(&mdm->slock, flags);
	mdm->rom = rom;
	if (!mdm->host && xmm626x_host_is_ours(rom->udev))
		mdm->host = get_device(rom->udev->bus->controller);
	spin_unlock_irqrestore(&mdm->slock, flags);
	complete(&mdm->rom_ready);
	return 0;
}

static int xmm626x_main_probe(struct usb_interface *intf, struct xmm626x *mdm)
{
	unsigned int nr = intf->cur_altsetting->desc.bInterfaceNumber / 2;
	struct usb_device *udev = interface_to_usbdev(intf);
	struct xmm626x_pipe *pipe;
	unsigned long flags;
	bool ready;
	int idx, ret;

	if (nr == XMM626X_PIPE_FMT)
		idx = 0;
	else if (nr == XMM626X_PIPE_RFS)
		idx = 1;
	else
		return -ENODEV;	/* RAW and CMD channels: not yet */

	pipe = kzalloc(sizeof(*pipe), GFP_KERNEL);
	if (!pipe)
		return -ENOMEM;
	pipe->mdm = mdm;
	pipe->comm = intf;
	pipe->ch = idx ? SIPC4_CH_RFS : SIPC4_CH_FMT;
	pipe->udev = usb_get_dev(udev);
	spin_lock_init(&pipe->rx_lock);
	init_usb_anchor(&pipe->tx_anchor);

	ret = sipc4_rx_init(&pipe->rx, pipe->ch, xmm626x_deliver, pipe);
	if (ret)
		goto err_free;
	ret = xmm626x_find_data(intf, &pipe->data, &pipe->in, &pipe->out);
	if (ret)
		goto err_free;
	ret = usb_driver_claim_interface(&xmm626x_usb_driver, pipe->data,
					 pipe);
	if (ret)
		goto err_free;
	usb_set_intfdata(intf, pipe);

	/* No link power management yet: keep the HSIC link awake. */
	usb_disable_autosuspend(udev);

	pipe->port = wwan_create_port(mdm->dev,
				      idx ? WWAN_PORT_SIPC_RFS : WWAN_PORT_SIPC,
				      &xmm626x_port_ops, NULL, pipe);
	if (IS_ERR(pipe->port)) {
		ret = PTR_ERR(pipe->port);
		goto err_release;
	}

	ret = xmm626x_pipe_start(pipe);
	if (ret)
		goto err_port;

	spin_lock_irqsave(&mdm->slock, flags);
	mdm->pipe[idx] = pipe;
	ready = mdm->pipe[0] && mdm->pipe[1];
	spin_unlock_irqrestore(&mdm->slock, flags);
	if (ready)
		complete(&mdm->main_ready);
	return 0;

err_port:
	xmm626x_pipe_stop(pipe);
	wwan_remove_port(pipe->port);
err_release:
	usb_set_intfdata(intf, NULL);
	usb_set_intfdata(pipe->data, NULL);
	usb_driver_release_interface(&xmm626x_usb_driver, pipe->data);
err_free:
	xmm626x_pipe_free(pipe);
	return ret;
}

static int xmm626x_usb_probe(struct usb_interface *intf,
			     const struct usb_device_id *id)
{
	struct xmm626x *mdm = xmm626x_get_booting();

	/* Only a modem that this driver has just powered up is accepted. */
	if (!mdm)
		return -ENODEV;

	if (id->driver_info)
		return xmm626x_main_probe(intf, mdm);
	return xmm626x_rom_probe(intf, mdm);
}

static void xmm626x_usb_disconnect(struct usb_interface *intf)
{
	struct xmm626x *mdm;
	struct xmm626x_pipe *pipe;
	struct xmm626x_rom *rom;
	unsigned long flags;
	void *priv = usb_get_intfdata(intf);
	bool was_online = false;
	int idx;

	if (!priv)
		return;

	spin_lock(&xmm626x_global_lock);
	mdm = xmm626x_global;
	spin_unlock(&xmm626x_global_lock);
	if (!mdm)
		return;

	spin_lock_irqsave(&mdm->slock, flags);
	rom = mdm->rom;
	if (rom && (rom->comm == intf || rom->data == intf)) {
		mdm->rom = NULL;
		spin_unlock_irqrestore(&mdm->slock, flags);
		usb_set_intfdata(rom->comm, NULL);
		usb_set_intfdata(rom->data, NULL);
		usb_kill_urb(rom->rx_urb);
		usb_driver_release_interface(&xmm626x_usb_driver,
					     intf == rom->comm ? rom->data :
								 rom->comm);
		kref_put(&rom->ref, xmm626x_rom_release);
		return;
	}
	for (idx = 0; idx < 2; idx++) {
		pipe = mdm->pipe[idx];
		if (pipe && (pipe->comm == intf || pipe->data == intf)) {
			mdm->pipe[idx] = NULL;
			was_online = mdm->state == XMM626X_ONLINE;
			break;
		}
	}
	spin_unlock_irqrestore(&mdm->slock, flags);
	if (idx == 2)
		return;

	usb_set_intfdata(pipe->comm, NULL);
	usb_set_intfdata(pipe->data, NULL);
	xmm626x_pipe_stop(pipe);
	wwan_remove_port(pipe->port);
	if (intf == pipe->comm)
		usb_driver_release_interface(&xmm626x_usb_driver, pipe->data);
	else
		usb_driver_release_interface(&xmm626x_usb_driver, pipe->comm);
	xmm626x_pipe_free(pipe);

	/* The modem left the bus on its own: it reset or crashed. */
	if (was_online)
		xmm626x_set_state(mdm, XMM626X_CRASHED);
}

static const struct usb_device_id xmm626x_usb_ids[] = {
	/* boot ROM */
	{ USB_DEVICE_AND_INTERFACE_INFO(0x058b, 0x0041, USB_CLASS_COMM,
					USB_CDC_SUBCLASS_ACM,
					USB_CDC_PROTO_NONE),
	  .driver_info = 0 },
	/* firmware: one ACM interface pair per channel */
	{ USB_DEVICE_AND_INTERFACE_INFO(0x1519, 0x0020, USB_CLASS_COMM,
					USB_CDC_SUBCLASS_ACM,
					USB_CDC_ACM_PROTO_AT_V25TER),
	  .driver_info = 1 },
	{ }
};
MODULE_DEVICE_TABLE(usb, xmm626x_usb_ids);

static struct usb_driver xmm626x_usb_driver = {
	.name = "samsung-xmm626x",
	.probe = xmm626x_usb_probe,
	.disconnect = xmm626x_usb_disconnect,
	.id_table = xmm626x_usb_ids,
	.disable_hub_initiated_lpm = 1,
};

/* ---- boot ---- */

static int xmm626x_boot(struct xmm626x *mdm)
{
	const struct firmware *fw;
	struct xmm626x_rom *rom;
	unsigned long flags, left;
	u8 chip_id = 0;
	int ret;

	if (mdm->nv_have != XMM626X_NV_SIZE)
		return -ENODATA;

	ret = request_firmware(&fw, mdm->fw_name, mdm->dev);
	if (ret)
		return ret;
	if (fw->size < XMM626X_IMAGE_MIN_SIZE) {
		dev_err(mdm->dev, "%s: %zu bytes, too short\n", mdm->fw_name,
			fw->size);
		ret = -EINVAL;
		goto out_fw;
	}

	reinit_completion(&mdm->rom_ready);
	reinit_completion(&mdm->main_ready);
	xmm626x_set_state(mdm, XMM626X_BOOTING);
	xmm626x_power_on(mdm);

	left = wait_for_completion_timeout(&mdm->rom_ready,
					   msecs_to_jiffies(XMM626X_ROM_TIMEOUT_MS));
	if (!left) {
		dev_err(mdm->dev, "boot ROM did not appear on the bus\n");
		ret = -ETIMEDOUT;
		goto out_off;
	}

	spin_lock_irqsave(&mdm->slock, flags);
	rom = mdm->rom;
	if (rom)
		kref_get(&rom->ref);
	spin_unlock_irqrestore(&mdm->slock, flags);
	if (!rom) {
		ret = -ENODEV;
		goto out_off;
	}

	ret = xmm626x_boot_run(&xmm626x_rom_ops, rom, fw->data, fw->size,
			       mdm->nv, mdm->nv_have, &chip_id);
	kref_put(&rom->ref, xmm626x_rom_release);
	if (ret) {
		dev_err(mdm->dev, "boot ROM protocol failed: %d\n", ret);
		goto out_off;
	}
	dev_info(mdm->dev, "firmware sent, boot ROM chip id 0x%02x\n",
		 chip_id);

	ret = xmm626x_relink(mdm);
	if (ret)
		goto out_off;

	left = wait_for_completion_timeout(&mdm->main_ready,
					   msecs_to_jiffies(XMM626X_MAIN_TIMEOUT_MS));
	if (!left) {
		dev_err(mdm->dev, "firmware did not come up on the bus\n");
		ret = -ETIMEDOUT;
		goto out_off;
	}

	xmm626x_set_state(mdm, XMM626X_ONLINE);
	ret = 0;
	goto out_fw;

out_off:
	xmm626x_shutdown(mdm);
out_fw:
	release_firmware(fw);
	return ret;
}

/* ---- sysfs ---- */

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct xmm626x *mdm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n",
			  xmm626x_state_names[xmm626x_get_state(mdm)]);
}
static DEVICE_ATTR_RO(state);

static ssize_t control_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct xmm626x *mdm = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&mdm->lock);
	if (sysfs_streq(buf, "boot")) {
		if (xmm626x_get_state(mdm) != XMM626X_OFF) {
			ret = -EBUSY;
		} else {
			ret = xmm626x_boot(mdm);
			/* The kernel keeps no NV copy after an attempt. */
			xmm626x_nv_wipe(mdm);
		}
	} else if (sysfs_streq(buf, "off")) {
		xmm626x_shutdown(mdm);
		ret = 0;
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&mdm->lock);

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(control);

static ssize_t nv_data_write(struct file *filp, struct kobject *kobj,
			     struct bin_attribute *attr, char *buf,
			     loff_t off, size_t count)
{
	struct xmm626x *mdm = dev_get_drvdata(kobj_to_dev(kobj));
	ssize_t ret = count;

	mutex_lock(&mdm->lock);
	if (xmm626x_get_state(mdm) != XMM626X_OFF) {
		ret = -EBUSY;
		goto out;
	}
	/* Whole image, in order, from offset 0 */
	if (off == 0)
		xmm626x_nv_wipe(mdm);
	if (off != mdm->nv_have || off + count > XMM626X_NV_SIZE) {
		ret = -EINVAL;
		goto out;
	}
	if (!mdm->nv) {
		mdm->nv = kvzalloc(XMM626X_NV_SIZE, GFP_KERNEL);
		if (!mdm->nv) {
			ret = -ENOMEM;
			goto out;
		}
	}
	memcpy(mdm->nv + off, buf, count);
	mdm->nv_have += count;
out:
	mutex_unlock(&mdm->lock);
	return ret;
}
static BIN_ATTR_WO(nv_data, XMM626X_NV_SIZE);

static struct attribute *xmm626x_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_control.attr,
	NULL
};

static struct bin_attribute *xmm626x_bin_attrs[] = {
	&bin_attr_nv_data,
	NULL
};

static const struct attribute_group xmm626x_group = {
	.attrs = xmm626x_attrs,
	.bin_attrs = xmm626x_bin_attrs,
};
__ATTRIBUTE_GROUPS(xmm626x);

/* ---- platform driver ---- */

static irqreturn_t xmm626x_phone_active_irq(int irq, void *data)
{
	struct xmm626x *mdm = data;
	bool in_reset = gpiod_get_value_cansleep(mdm->reset);
	bool active = gpiod_get_value_cansleep(mdm->phone_active);

	if (xmm626x_get_state(mdm) != XMM626X_ONLINE || in_reset || active)
		return IRQ_HANDLED;

	dev_err(mdm->dev, "modem stopped (crash dump %s)\n",
		gpiod_get_value_cansleep(mdm->cp_dump) ? "pending" : "none");
	xmm626x_set_state(mdm, XMM626X_CRASHED);
	return IRQ_HANDLED;
}

static int xmm626x_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct xmm626x *mdm;
	int irq, ret;

	mdm = devm_kzalloc(dev, sizeof(*mdm), GFP_KERNEL);
	if (!mdm)
		return -ENOMEM;
	mdm->dev = dev;
	mutex_init(&mdm->lock);
	spin_lock_init(&mdm->slock);
	init_completion(&mdm->rom_ready);
	init_completion(&mdm->main_ready);

	ret = device_property_read_string(dev, "firmware-name", &mdm->fw_name);
	if (ret)
		return dev_err_probe(dev, ret, "no firmware-name\n");

	/* Everything starts low, with the modem held in reset. */
	mdm->cp_on = devm_gpiod_get(dev, "power", GPIOD_OUT_LOW);
	if (IS_ERR(mdm->cp_on))
		return PTR_ERR(mdm->cp_on);
	mdm->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(mdm->reset))
		return PTR_ERR(mdm->reset);
	mdm->reset_req = devm_gpiod_get(dev, "reset-request", GPIOD_OUT_HIGH);
	if (IS_ERR(mdm->reset_req))
		return PTR_ERR(mdm->reset_req);
	mdm->pda_active = devm_gpiod_get(dev, "host-active", GPIOD_OUT_LOW);
	if (IS_ERR(mdm->pda_active))
		return PTR_ERR(mdm->pda_active);
	mdm->link_active = devm_gpiod_get(dev, "link-active", GPIOD_OUT_LOW);
	if (IS_ERR(mdm->link_active))
		return PTR_ERR(mdm->link_active);
	mdm->slave_wakeup = devm_gpiod_get(dev, "modem-wakeup", GPIOD_OUT_LOW);
	if (IS_ERR(mdm->slave_wakeup))
		return PTR_ERR(mdm->slave_wakeup);
	mdm->phone_active = devm_gpiod_get(dev, "modem-active", GPIOD_IN);
	if (IS_ERR(mdm->phone_active))
		return PTR_ERR(mdm->phone_active);
	mdm->cp_dump = devm_gpiod_get(dev, "crash-dump", GPIOD_IN);
	if (IS_ERR(mdm->cp_dump))
		return PTR_ERR(mdm->cp_dump);
	mdm->host_wakeup = devm_gpiod_get(dev, "host-wakeup", GPIOD_IN);
	if (IS_ERR(mdm->host_wakeup))
		return PTR_ERR(mdm->host_wakeup);
	mdm->hsic_phy = devm_phy_optional_get(dev, "hsic");
	if (IS_ERR(mdm->hsic_phy))
		return dev_err_probe(dev, PTR_ERR(mdm->hsic_phy),
				     "cannot get the HSIC PHY\n");

	irq = gpiod_to_irq(mdm->phone_active);
	if (irq < 0)
		return irq;
	ret = devm_request_threaded_irq(dev, irq, NULL,
					xmm626x_phone_active_irq,
					IRQF_TRIGGER_RISING |
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					"xmm626x-active", mdm);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, mdm);

	spin_lock(&xmm626x_global_lock);
	if (xmm626x_global) {
		spin_unlock(&xmm626x_global_lock);
		return -EBUSY;
	}
	xmm626x_global = mdm;
	spin_unlock(&xmm626x_global_lock);

	return 0;
}

static void xmm626x_remove(struct platform_device *pdev)
{
	struct xmm626x *mdm = platform_get_drvdata(pdev);

	mutex_lock(&mdm->lock);
	xmm626x_power_off(mdm);
	xmm626x_set_state(mdm, XMM626X_OFF);
	/* the USB driver is gone already: clear whatever is left on the port */
	xmm626x_host_restart(mdm);
	xmm626x_nv_wipe(mdm);
	mutex_unlock(&mdm->lock);
	put_device(mdm->host);

	spin_lock(&xmm626x_global_lock);
	xmm626x_global = NULL;
	spin_unlock(&xmm626x_global_lock);
}

static const struct of_device_id xmm626x_of_match[] = {
	{ .compatible = "intel,xmm6260" },
	{ }
};
MODULE_DEVICE_TABLE(of, xmm626x_of_match);

static struct platform_driver xmm626x_platform_driver = {
	.probe = xmm626x_probe,
	.remove = xmm626x_remove,
	.driver = {
		.name = "samsung-xmm626x",
		.of_match_table = xmm626x_of_match,
		.dev_groups = xmm626x_groups,
	},
};

static int __init xmm626x_init(void)
{
	int ret;

	ret = platform_driver_register(&xmm626x_platform_driver);
	if (ret)
		return ret;
	ret = usb_register(&xmm626x_usb_driver);
	if (ret)
		platform_driver_unregister(&xmm626x_platform_driver);
	return ret;
}
module_init(xmm626x_init);

static void __exit xmm626x_exit(void)
{
	usb_deregister(&xmm626x_usb_driver);
	platform_driver_unregister(&xmm626x_platform_driver);
}
module_exit(xmm626x_exit);

MODULE_DESCRIPTION("Intel XMM626x modem on a Samsung HSIC link");
MODULE_LICENSE("GPL");
