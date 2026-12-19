// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung Shannon 335 modem in the Exynos 8890 (Galaxy S7 edge)
 *
 * The modem (CP) runs from a 136 MiB area of the main memory: the first
 * 128 MiB take the firmware and the NV data, the last 8 MiB are the IPC
 * area the two sides talk through. A mailbox block carries 64 shared
 * registers and interrupts both ways. The modem is powered and started
 * through the secure monitor; shannon_ctl.c holds the allow list.
 *
 * Interface to userspace (sysfs attributes of the platform device):
 *
 *   nv_data  write-only binary, exactly 1 MiB, written from offset 0 in
 *            order before every boot. The kernel keeps no copy after the
 *            boot attempt.
 *   control  write "boot", "off" or "query". "boot" loads the firmware
 *            (through request_firmware, never changed) and returns once
 *            the modem has started, or with the error that stopped it.
 *            "query" only reads the two modem control registers through
 *            the secure monitor and logs them.
 *   state    "off", "booting", "online" or "crashed"; changes are
 *            signalled with sysfs_notify() and a KOBJ_CHANGE uevent.
 *
 * The FMT and RFS channels are WWAN ports of type SIPC and SIPC_RFS, one
 * message per read() or write(). The modem only finishes its start once
 * both are open. Packet data goes through WWAN network links, one per
 * PDP context, with the context ID as the link ID (1 to 8):
 *
 *   ip link add rmnet0 parentdev <device> type wwan linkid 1
 *
 * The links carry raw IP.
 *
 * Power management: unless the allow_suspend parameter is set, the
 * driver keeps the system awake while the modem is booting or online.
 * With it, the system may suspend while the modem is online; the driver
 * then tells the modem about suspend and resume the way the vendor
 * kernel does and arms the mailbox interrupt as a wakeup source.
 *
 * Copyright (C) 2026 Wilson Ying <wilson@exynos-theseus.org>
 */

#include <linux/bitops.h>
#include <linux/clk.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/if_arp.h>
#include <linux/interrupt.h>
#include <linux/io.h>
#include <linux/ip.h>
#include <linux/ipv6.h>
#include <linux/mfd/syscon.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/of.h>
#include <linux/of_reserved_mem.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/regmap.h>
#include <linux/rtnetlink.h>
#include <linux/spinlock.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/time.h>
#include <linux/time64.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/vmalloc.h>
#include <linux/wait.h>
#include <linux/workqueue.h>
#include <linux/wwan.h>
#include <linux/arm-smccc.h>

#include "sbd.h"
#include "shannon_ctl.h"
#include "sipc5.h"

#define SHANNON_SHM_SIZE	0x8800000
#define SHANNON_IPC_OFF		0x8000000
#define SHANNON_IPC_SIZE	0x800000

/* mailbox registers */
#define MBX_INTCR0		0x0c
#define MBX_INTMR0		0x10
#define MBX_INTSR0		0x14
#define MBX_INTGR1		0x1c
#define MBX_INTCR1		0x20
#define MBX_ISSR(n)		(0x80 + 4 * (n))
#define MBX_CP2AP_SHIFT		16

#define SHANNON_MAX_LINKS	8
#define SHANNON_PS_RING_CH	SIPC5_CH_PDP_FIRST	/* all PS traffic */
#define SHANNON_BOOT_POLL	100
#define SHANNON_HS_TIMEOUT_MS	15000
#define SHANNON_START_TIMEOUT_MS 15000
#define SHANNON_TX_RETRY_MS	2
#define SHANNON_TX_WAIT_MS	5000
#define SHANNON_TX_POLL		msecs_to_jiffies(20)
#define SHANNON_RX_WAKE_MS	200

/* bits of irq_on: the CP_FAIL and CP watchdog lines are enabled */
#define SHANNON_IRQ_FAIL	0
#define SHANNON_IRQ_WDT		1

static bool allow_pmu_reset;
module_param(allow_pmu_reset, bool, 0644);
MODULE_PARM_DESC(allow_pmu_reset,
		 "Allow resetting a modem that is already powered (PMU writes); default off");

static bool allow_suspend;
module_param(allow_suspend, bool, 0644);
MODULE_PARM_DESC(allow_suspend,
		 "Let the system suspend while the modem is online; default off");

static bool boot_confirm;
module_param(boot_confirm, bool, 0644);
MODULE_PARM_DESC(boot_confirm,
		 "Set the AP status mailbox register to 1 after the start; default off");

enum shannon_state {
	SHANNON_OFF,
	SHANNON_BOOTING,
	SHANNON_ONLINE,
	SHANNON_CRASHED,
};

static const char *const shannon_state_names[] = {
	[SHANNON_OFF] = "off",
	[SHANNON_BOOTING] = "booting",
	[SHANNON_ONLINE] = "online",
	[SHANNON_CRASHED] = "crashed",
};

/* The rings of the vendor device tree, in the order the modem expects */
static const struct sbd_ring_cfg shannon_rings[] = {
	{ 235, true, { 16, 32 }, { 4096, 4096 } },	/* FMT 0 */
	{ 236, true, { 16, 32 }, { 4096, 4096 } },	/* FMT 1 */
	{ 245, true, { 16, 512 }, { 2048, 2048 } },	/* RFS 0 */
	{ 1, true, { 32, 64 }, { 2048, 2048 } },	/* CSD */
	{ 25, true, { 16, 16 }, { 2048, 2048 } },	/* router */
	{ 28, true, { 16, 128 }, { 2048, 2048 } },	/* diagnostics */
	{ 244, true, { 16, 32 }, { 2048, 2048 } },	/* loopback */
	{ 10, false, { 256, 256 }, { 2048, 2048 } },	/* packet data */
	{ 11, false, { 512, 1024 }, { 2048, 2048 } },	/* packet data */
};

enum { SHANNON_PORT_FMT, SHANNON_PORT_RFS, SHANNON_NPORTS };

struct shannon;

struct shannon_port {
	struct shannon *mdm;
	struct wwan_port *port;
	u8 ch;
	bool open;
	u8 next_id;
};

struct shannon_rx {
	u8 *buf;		/* SIPC 5 frame spread over several buffers */
	u32 total;
	u32 rcvd;
	struct sipc5_reasm reasm;
	struct sipc5_stream stream;	/* ring of the RFS channel only */
};

struct shannon_link {
	struct shannon *mdm;
	u32 cid;
	u8 ch;
};

/*
 * The clocks of the PMIC bus, which the modem drives by itself once it
 * runs: controller, batcher and the bus bridge of the batcher, each with
 * a gate of the AP and one of the modem.
 */
static const char * const shannon_bus_clk_names[] = {
	"hsi2c", "hsi2c-batcher", "hsi2c-batcher-apb",
	"cp-hsi2c", "cp-hsi2c-batcher", "cp-hsi2c-batcher-apb",
};

struct shannon {
	struct device *dev;
	struct regmap *pmu;
	void __iomem *mbx;
	void __iomem *cal;
	u8 *shm;
	u8 *ipc;
	int irq_mbx, irq_fail, irq_wdt;
	struct clk_bulk_data bus_clks[ARRAY_SIZE(shannon_bus_clk_names)];
	bool bus_clks_on;
	struct shannon_ctl ctl;
	const char *fw_name;
	u32 board_rev;
	bool dual_sim;

	struct mutex lock;		/* control and nv_data */
	spinlock_t slock;		/* state, tx, mailbox writes */
	enum shannon_state state;
	u8 *nv;
	size_t nv_have;

	struct completion phone_start;
	bool sbd_active;
	bool phone_started;
	bool init_end_sent;
	bool tx_stopped;		/* modem flow control */
	wait_queue_head_t tx_wq;	/* blocking senders */

	/*
	 * Three wakeup sources, because each one has a single on/off state:
	 * the hold while the modem is booting (and online, unless
	 * allow_suspend), the wake lock the modem asks for, and the short
	 * one after received data.
	 */
	struct wakeup_source *ws_hold;
	struct wakeup_source *ws_cp;
	struct wakeup_source *ws_rx;
	u8 *bounce;			/* one downlink buffer, copied out */
	struct sbd_layout *lay;
	struct shannon_rx rx[ARRAY_SIZE(shannon_rings)];
	struct shannon_port port[SHANNON_NPORTS];
	struct net_device __rcu *link[SHANNON_MAX_LINKS + 1];
	struct delayed_work tx_retry;
	unsigned long irq_on;		/* SHANNON_IRQ_* bits */
	unsigned long rx_dropped;
	bool keep_cp;			/* next shutdown leaves the power alone */
};

/* ---- secure monitor and PMU for shannon_ctl ---- */

static void shannon_smc(void *ctx, unsigned long x0, unsigned long x1,
			unsigned long x2, unsigned long x3,
			struct shannon_smc_res *res)
{
	struct arm_smccc_res r;

	arm_smccc_smc(x0, x1, x2, x3, 0, 0, 0, 0, &r);
	res->a0 = r.a0;
	res->a1 = r.a1;
	res->a2 = r.a2;
	res->a3 = r.a3;
}

static int shannon_pmu_write(void *ctx, u32 reg, u32 val)
{
	struct shannon *mdm = ctx;
	unsigned int i;

	/* shannon_ctl only asks for these; checked here once more */
	for (i = 0; i < SHANNON_PMU_N_RESET_REGS; i++)
		if (reg == shannon_pmu_reset_regs[i] && val == 0)
			return regmap_write(mdm->pmu, reg, 0);
	return -EPERM;
}

static const struct shannon_ctl_ops shannon_ctl_ops = {
	.smc = shannon_smc,
	.pmu_write = shannon_pmu_write,
};

/* ---- state ---- */

static enum shannon_state shannon_get_state(struct shannon *mdm)
{
	unsigned long flags;
	enum shannon_state s;

	spin_lock_irqsave(&mdm->slock, flags);
	s = mdm->state;
	spin_unlock_irqrestore(&mdm->slock, flags);
	return s;
}

static void shannon_state_event(struct shannon *mdm, enum shannon_state to)
{
	char env[32];
	char *envp[2];

	snprintf(env, sizeof(env), "MODEM_STATE=%s", shannon_state_names[to]);
	envp[0] = env;
	envp[1] = NULL;
	sysfs_notify(&mdm->dev->kobj, NULL, "state");
	kobject_uevent_env(&mdm->dev->kobj, KOBJ_CHANGE, envp);
}

/* Moves to @to only from @from; returns false if the state was another. */
static bool shannon_change_state(struct shannon *mdm,
				 enum shannon_state from,
				 enum shannon_state to)
{
	unsigned long flags;

	spin_lock_irqsave(&mdm->slock, flags);
	if (mdm->state != from) {
		spin_unlock_irqrestore(&mdm->slock, flags);
		return false;
	}
	mdm->state = to;
	spin_unlock_irqrestore(&mdm->slock, flags);

	shannon_state_event(mdm, to);
	return true;
}

/* Moves to @to from whatever the state is; for "off" only. */
static void shannon_force_state(struct shannon *mdm, enum shannon_state to)
{
	unsigned long flags;
	bool changed;

	spin_lock_irqsave(&mdm->slock, flags);
	changed = mdm->state != to;
	mdm->state = to;
	spin_unlock_irqrestore(&mdm->slock, flags);
	if (changed)
		shannon_state_event(mdm, to);
}

/* ---- mailbox ---- */

static u32 mbx_get(struct shannon *mdm, unsigned int n)
{
	return readl(mdm->mbx + MBX_ISSR(n));
}

static void mbx_set(struct shannon *mdm, unsigned int n, u32 v)
{
	writel(v, mdm->mbx + MBX_ISSR(n));
}

/* Writes the message word and raises the AP to CP interrupt. */
static void shannon_send_locked(struct shannon *mdm, u32 msg)
{
	lockdep_assert_held(&mdm->slock);
	mbx_set(mdm, SHANNON_MBX_AP2CP_MSG, msg);
	writel(BIT(SHANNON_INT_AP2CP_MSG), mdm->mbx + MBX_INTGR1);
}

static void shannon_mbx_init(struct shannon *mdm)
{
	writel(0xffff, mdm->mbx + MBX_INTCR1);
	writel(0xffff0000, mdm->mbx + MBX_INTCR0);
	/* unmask the four CP to AP interrupts the driver handles */
	writel(0xffff0000 & ~((BIT(SHANNON_INT_CP2AP_MSG) |
			       BIT(SHANNON_INT_CP2AP_STATUS) |
			       BIT(SHANNON_INT_CP2AP_ACTIVE) |
			       BIT(SHANNON_INT_CP2AP_WAKELOCK)) <<
			      MBX_CP2AP_SHIFT),
	       mdm->mbx + MBX_INTMR0);
}

static void shannon_mbx_quiesce(struct shannon *mdm)
{
	writel(0xffff0000, mdm->mbx + MBX_INTMR0);
	writel(0xffff0000, mdm->mbx + MBX_INTCR0);
}

/* the CP_FAIL and watchdog lines are only on in some states */
static void shannon_irq_on(struct shannon *mdm, int bit)
{
	if (!test_and_set_bit(bit, &mdm->irq_on))
		enable_irq(bit == SHANNON_IRQ_FAIL ? mdm->irq_fail :
						     mdm->irq_wdt);
}

static void shannon_irq_off(struct shannon *mdm, int bit, bool nosync)
{
	int irq = bit == SHANNON_IRQ_FAIL ? mdm->irq_fail : mdm->irq_wdt;

	if (!test_and_clear_bit(bit, &mdm->irq_on))
		return;
	if (nosync)
		disable_irq_nosync(irq);
	else
		disable_irq(irq);
}

/* ---- IPC area ---- */

static u32 ipc_r32(struct shannon *mdm, u32 off)
{
	return get_unaligned_le32(mdm->ipc + off);
}

static void ipc_w32(struct shannon *mdm, u32 off, u32 v)
{
	put_unaligned_le32(v, mdm->ipc + off);
}

/* ---- legacy map ---- */

static void shannon_legacy_reset(struct shannon *mdm)
{
	memset(mdm->ipc + SHANNON_LEG_FMT_TXH, 0,
	       SHANNON_LEG_PTR_END - SHANNON_LEG_FMT_TXH);
}

/* the IPC map reset done when the modem reports PHONE_START */
static int shannon_ipc_link_reset(struct shannon *mdm)
{
	ipc_w32(mdm, SHANNON_LEG_ACCESS, 0);
	ipc_w32(mdm, SHANNON_LEG_MAGIC, 0);
	shannon_legacy_reset(mdm);
	/* the pointers are clear before the magic says the map is valid */
	wmb();
	ipc_w32(mdm, SHANNON_LEG_MAGIC, SHANNON_MAGIC_IPC);
	ipc_w32(mdm, SHANNON_LEG_ACCESS, 1);
	/* written out before they are read back */
	mb();
	if (ipc_r32(mdm, SHANNON_LEG_MAGIC) != SHANNON_MAGIC_IPC ||
	    ipc_r32(mdm, SHANNON_LEG_ACCESS) != 1)
		return -EIO;
	return 0;
}

/* ---- WWAN ports ---- */

static bool shannon_ports_open(struct shannon *mdm)
{
	return mdm->port[SHANNON_PORT_FMT].open &&
	       mdm->port[SHANNON_PORT_RFS].open;
}

/*
 * INIT_END tells the modem that both channels have a reader. It goes
 * out once per start; the modem repeats PHONE_START until it has seen
 * it, and only that repeats it (@again).
 */
static void shannon_maybe_init_end(struct shannon *mdm, bool again)
{
	unsigned long flags;

	spin_lock_irqsave(&mdm->slock, flags);
	if (mdm->phone_started && shannon_ports_open(mdm) &&
	    (again || !mdm->init_end_sent)) {
		mdm->init_end_sent = true;
		shannon_send_locked(mdm, shannon_cmd(SHANNON_CMD_INIT_END));
	}
	spin_unlock_irqrestore(&mdm->slock, flags);
}

static int shannon_port_start(struct wwan_port *wport)
{
	struct shannon_port *p = wwan_port_get_drvdata(wport);
	unsigned long flags;

	spin_lock_irqsave(&p->mdm->slock, flags);
	p->open = true;
	spin_unlock_irqrestore(&p->mdm->slock, flags);
	shannon_maybe_init_end(p->mdm, false);
	return 0;
}

static void shannon_port_stop(struct wwan_port *wport)
{
	struct shannon_port *p = wwan_port_get_drvdata(wport);
	unsigned long flags;

	spin_lock_irqsave(&p->mdm->slock, flags);
	p->open = false;
	spin_unlock_irqrestore(&p->mdm->slock, flags);
}

static void shannon_kick_tx_retry(struct shannon *mdm)
{
	schedule_delayed_work(&mdm->tx_retry,
			      msecs_to_jiffies(SHANNON_TX_RETRY_MS));
}

/*
 * One message, split into SIPC 5 frames that each fit one uplink
 * buffer. Either all frames go on the ring or none.
 */
static int shannon_port_tx(struct wwan_port *wport, struct sk_buff *skb)
{
	struct shannon_port *p = wwan_port_get_drvdata(wport);
	struct shannon *mdm = p->mdm;
	const struct sbd_ring *r;
	unsigned long flags;
	size_t left, piece, max, off;
	unsigned int frames;
	bool multi;
	u8 *frm;
	int ring, space, ret = 0;

	if (skb_linearize(skb))
		return -ENOMEM;
	if (!skb->len || skb->len > SIPC5_MSG_MAX)
		return -EMSGSIZE;

	spin_lock_irqsave(&mdm->slock, flags);
	if (mdm->state != SHANNON_ONLINE || !mdm->sbd_active) {
		ret = -ENETDOWN;
		goto out;
	}
	ring = sbd_find_ring(mdm->lay, p->ch);
	if (ring < 0) {
		ret = -ENODEV;
		goto out;
	}
	r = &mdm->lay->ring[ring][SBD_UL];
	multi = skb->len + SIPC5_HDR_LEN > r->size;
	max = r->size - (multi ? SIPC5_HDR_LEN_CTRL : SIPC5_HDR_LEN);
	frames = DIV_ROUND_UP(skb->len, max);
	if (frames > r->len - 1) {
		ret = -EMSGSIZE;
		goto out;
	}

	space = sbd_ring_space(mdm->ipc, r);
	if (space < 0) {
		ret = space;
		goto out;
	}
	if (mdm->tx_stopped || space < frames) {
		wwan_port_txoff(wport);
		shannon_kick_tx_retry(mdm);
		ret = -EAGAIN;
		goto out;
	}

	frm = kmalloc(r->size, GFP_ATOMIC);
	if (!frm) {
		ret = -ENOMEM;
		goto out;
	}
	for (off = 0, left = skb->len; left; off += piece, left -= piece) {
		piece = min(left, max);
		ret = sipc5_build(frm, r->size, p->ch, skb->data + off, piece,
				  multi, p->next_id, left > piece, false);
		if (ret < 0)
			break;
		ret = sbd_tx(mdm->ipc, r, frm, ret, 0);
		if (ret)
			break;
	}
	kfree(frm);
	if (multi)
		p->next_id = (p->next_id + 1) & SIPC5_CTRL_ID;
	if (!ret)
		shannon_send_locked(mdm, SHANNON_MSG_VALID |
					 SHANNON_MSG_SEND_RAW);
out:
	spin_unlock_irqrestore(&mdm->slock, flags);
	if (!ret)
		consume_skb(skb);
	return ret;
}

/* True when a sender that got -EAGAIN should try again (or give up). */
static bool shannon_tx_ready(struct shannon *mdm, u8 ch)
{
	unsigned long flags;
	bool ready = true;
	int ring;

	spin_lock_irqsave(&mdm->slock, flags);
	if (mdm->state == SHANNON_ONLINE && mdm->sbd_active) {
		ring = sbd_find_ring(mdm->lay, ch);
		if (mdm->tx_stopped ||
		    (ring >= 0 &&
		     sbd_ring_space(mdm->ipc,
				    &mdm->lay->ring[ring][SBD_UL]) == 0))
			ready = false;
	}
	spin_unlock_irqrestore(&mdm->slock, flags);
	return ready;
}

/*
 * A blocking write() waits for room instead of failing with -EAGAIN.
 * The caller holds the port's ops_lock, so the port stays; the wait is
 * bounded so that a modem that stopped reading cannot hold it forever.
 */
static int shannon_port_tx_blocking(struct wwan_port *wport,
				    struct sk_buff *skb)
{
	struct shannon_port *p = wwan_port_get_drvdata(wport);
	struct shannon *mdm = p->mdm;
	unsigned long end = jiffies + msecs_to_jiffies(SHANNON_TX_WAIT_MS);
	int ret;

	for (;;) {
		ret = shannon_port_tx(wport, skb);
		if (ret != -EAGAIN)
			return ret;
		if (time_after(jiffies, end))
			return -ETIMEDOUT;
		ret = wait_event_interruptible_timeout(mdm->tx_wq,
						       shannon_tx_ready(mdm,
									p->ch),
						       SHANNON_TX_POLL);
		if (ret < 0)
			return ret;
	}
}

static const struct wwan_port_ops shannon_port_ops = {
	.start = shannon_port_start,
	.stop = shannon_port_stop,
	.tx = shannon_port_tx,
	.tx_blocking = shannon_port_tx_blocking,
};

/* ---- network links ---- */

static netdev_tx_t shannon_net_xmit(struct sk_buff *skb,
				    struct net_device *ndev)
{
	struct shannon_link *link = wwan_netdev_drvpriv(ndev);
	struct shannon *mdm = link->mdm;
	const struct sbd_ring *r;
	unsigned long flags;
	int ring, ret;

	if (skb_linearize(skb))
		goto drop;

	spin_lock_irqsave(&mdm->slock, flags);
	if (mdm->state != SHANNON_ONLINE || !mdm->sbd_active) {
		spin_unlock_irqrestore(&mdm->slock, flags);
		goto drop;
	}
	ring = sbd_find_ring(mdm->lay, SHANNON_PS_RING_CH);
	if (ring < 0) {
		spin_unlock_irqrestore(&mdm->slock, flags);
		goto drop;
	}
	r = &mdm->lay->ring[ring][SBD_UL];
	if (mdm->tx_stopped) {
		ret = -ENOSPC;
	} else {
		ret = sbd_tx(mdm->ipc, r, skb->data, skb->len, link->ch);
		if (!ret)
			shannon_send_locked(mdm, SHANNON_MSG_VALID |
						 SHANNON_MSG_SEND_RAW);
	}
	spin_unlock_irqrestore(&mdm->slock, flags);

	if (ret == -ENOSPC) {
		netif_stop_queue(ndev);
		shannon_kick_tx_retry(mdm);
		return NETDEV_TX_BUSY;
	}
	if (ret)
		goto drop;
	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += skb->len;
	consume_skb(skb);
	return NETDEV_TX_OK;

drop:
	ndev->stats.tx_dropped++;
	dev_kfree_skb_any(skb);
	return NETDEV_TX_OK;
}

static int shannon_net_open(struct net_device *ndev)
{
	netif_start_queue(ndev);
	return 0;
}

static int shannon_net_stop(struct net_device *ndev)
{
	netif_stop_queue(ndev);
	return 0;
}

static const struct net_device_ops shannon_netdev_ops = {
	.ndo_open = shannon_net_open,
	.ndo_stop = shannon_net_stop,
	.ndo_start_xmit = shannon_net_xmit,
};

static void shannon_net_setup(struct net_device *ndev)
{
	ndev->netdev_ops = &shannon_netdev_ops;
	ndev->type = ARPHRD_NONE;
	ndev->flags = IFF_POINTOPOINT | IFF_NOARP;
	ndev->hard_header_len = 0;
	ndev->addr_len = 0;
	ndev->mtu = ETH_DATA_LEN;
	ndev->min_mtu = ETH_MIN_MTU;
	ndev->max_mtu = ETH_DATA_LEN;
	ndev->tx_queue_len = 1000;
	ndev->needs_free_netdev = true;
}

static int shannon_net_newlink(void *ctxt, struct net_device *ndev, u32 cid,
			       struct netlink_ext_ack *extack)
{
	struct shannon_link *link = wwan_netdev_drvpriv(ndev);
	struct shannon *mdm = ctxt;
	int ret;

	if (cid < 1 || cid > SHANNON_MAX_LINKS) {
		NL_SET_ERR_MSG(extack, "link ID must be a PDP context ID, 1 to 8");
		return -EINVAL;
	}
	if (rtnl_dereference(mdm->link[cid]))
		return -EBUSY;

	link->mdm = mdm;
	link->cid = cid;
	link->ch = SIPC5_CH_PDP_FIRST + cid - 1;

	ret = register_netdevice(ndev);
	if (ret)
		return ret;
	if (shannon_get_state(mdm) == SHANNON_ONLINE)
		netif_carrier_on(ndev);
	else
		netif_carrier_off(ndev);
	rcu_assign_pointer(mdm->link[cid], ndev);
	return 0;
}

static void shannon_net_dellink(void *ctxt, struct net_device *ndev,
				struct list_head *head)
{
	struct shannon_link *link = wwan_netdev_drvpriv(ndev);
	struct shannon *mdm = ctxt;

	RCU_INIT_POINTER(mdm->link[link->cid], NULL);
	unregister_netdevice_queue(ndev, head);
}

static const struct wwan_ops shannon_wwan_ops = {
	.priv_size = sizeof(struct shannon_link),
	.setup = shannon_net_setup,
	.newlink = shannon_net_newlink,
	.dellink = shannon_net_dellink,
};

static void shannon_links_carrier(struct shannon *mdm, bool on)
{
	struct net_device *ndev;
	int i;

	rcu_read_lock();
	for (i = 1; i <= SHANNON_MAX_LINKS; i++) {
		ndev = rcu_dereference(mdm->link[i]);
		if (!ndev)
			continue;
		if (on)
			netif_carrier_on(ndev);
		else
			netif_carrier_off(ndev);
	}
	rcu_read_unlock();
}

static void shannon_tx_wake(struct shannon *mdm)
{
	struct net_device *ndev;
	int i;

	for (i = 0; i < SHANNON_NPORTS; i++)
		if (mdm->port[i].port)
			wwan_port_txon(mdm->port[i].port);
	wake_up_all(&mdm->tx_wq);
	rcu_read_lock();
	for (i = 1; i <= SHANNON_MAX_LINKS; i++) {
		ndev = rcu_dereference(mdm->link[i]);
		if (ndev)
			netif_wake_queue(ndev);
	}
	rcu_read_unlock();
}

static void shannon_tx_retry_work(struct work_struct *work)
{
	struct shannon *mdm = container_of(to_delayed_work(work),
					   struct shannon, tx_retry);
	unsigned long flags;
	bool wake;
	unsigned int i;

	spin_lock_irqsave(&mdm->slock, flags);
	if (mdm->state != SHANNON_ONLINE || !mdm->sbd_active ||
	    mdm->tx_stopped) {
		/* off, or the status interrupt wakes the senders */
		spin_unlock_irqrestore(&mdm->slock, flags);
		return;
	}
	wake = true;
	for (i = 0; i < mdm->lay->n; i++)
		if (sbd_ring_space(mdm->ipc, &mdm->lay->ring[i][SBD_UL]) == 0)
			wake = false;
	spin_unlock_irqrestore(&mdm->slock, flags);

	if (wake)
		shannon_tx_wake(mdm);
	else
		shannon_kick_tx_retry(mdm);
}

/* ---- receive ---- */

static void shannon_deliver_msg(struct shannon *mdm, u8 ch, u8 *msg,
				u32 len)
{
	struct sk_buff *skb;
	int i;

	for (i = 0; i < SHANNON_NPORTS; i++) {
		if (mdm->port[i].ch != ch || !mdm->port[i].port)
			continue;
		/* nobody reads a closed port: do not queue for it */
		if (!READ_ONCE(mdm->port[i].open))
			break;
		skb = alloc_skb(len, GFP_KERNEL);
		if (!skb)
			break;
		skb_put_data(skb, msg, len);
		wwan_port_rx(mdm->port[i].port, skb);
		return;
	}
	mdm->rx_dropped++;
}

static void shannon_deliver_frame(struct shannon *mdm, unsigned int id,
				  const u8 *buf, u32 len)
{
	struct shannon_rx *rx = &mdm->rx[id];
	struct sipc5_frame f;
	u32 msg_len;
	u8 *msg;

	if (sipc5_parse(buf, len, &f) || f.ch != shannon_rings[id].ch) {
		dev_warn_ratelimited(mdm->dev, "bad frame on ring %u\n", id);
		mdm->rx_dropped++;
		return;
	}
	if (f.ch == SIPC5_CH_RFS0) {
		/* a byte stream: the frames say nothing about messages */
		if (sipc5_stream_feed(&rx->stream, f.data, f.len)) {
			mdm->rx_dropped++;
			return;
		}
		while (sipc5_stream_next(&rx->stream, &msg, &msg_len) == 1) {
			shannon_deliver_msg(mdm, f.ch, msg, msg_len);
			kvfree(msg);
		}
		return;
	}
	if (sipc5_reasm_feed(&rx->reasm, &f, &msg, &msg_len) == 1) {
		shannon_deliver_msg(mdm, f.ch, msg, msg_len);
		kvfree(msg);
	}
}

/* A buffer of a ring with link headers; frames may span buffers. */
static int shannon_rx_hdr(struct shannon *mdm, unsigned int id,
			  const struct sbd_rx_buf *b)
{
	struct shannon_rx *rx = &mdm->rx[id];
	u32 flen;
	int hdr;

	if (rx->buf) {
		u32 n = min_t(u32, b->len, rx->total - rx->rcvd);

		memcpy(rx->buf + rx->rcvd, b->data, n);
		rx->rcvd += n;
		if (rx->rcvd < rx->total)
			return 0;
		shannon_deliver_frame(mdm, id, rx->buf, rx->total);
		kvfree(rx->buf);
		rx->buf = NULL;
		return 0;
	}

	hdr = sipc5_peek_len(b->data, b->len, &flen);
	if (hdr < 0)
		return hdr;
	if (flen <= b->len) {
		shannon_deliver_frame(mdm, id, b->data, flen);
		return 0;
	}
	if (flen > SIPC5_MSG_MAX)
		return -EPROTO;
	rx->buf = kvmalloc(flen, GFP_KERNEL);
	if (!rx->buf)
		return -ENOMEM;
	memcpy(rx->buf, b->data, b->len);
	rx->total = flen;
	rx->rcvd = b->len;
	return 0;
}

static void shannon_rx_ps(struct shannon *mdm, const struct sbd_rx_buf *b)
{
	struct net_device *ndev;
	struct sk_buff *skb;
	u32 cid;

	if (!sipc5_pdp_ch(b->ps_ch) || !b->len) {
		mdm->rx_dropped++;
		return;
	}
	cid = b->ps_ch - SIPC5_CH_PDP_FIRST + 1;
	rcu_read_lock();
	ndev = cid <= SHANNON_MAX_LINKS ? rcu_dereference(mdm->link[cid]) :
					   NULL;
	if (!ndev) {
		rcu_read_unlock();
		mdm->rx_dropped++;
		return;
	}
	skb = netdev_alloc_skb(ndev, b->len);
	if (!skb) {
		ndev->stats.rx_dropped++;
		rcu_read_unlock();
		return;
	}
	skb_put_data(skb, b->data, b->len);
	switch (skb->data[0] & 0xf0) {
	case 0x40:
		skb->protocol = htons(ETH_P_IP);
		break;
	case 0x60:
		skb->protocol = htons(ETH_P_IPV6);
		break;
	default:
		ndev->stats.rx_errors++;
		dev_kfree_skb_any(skb);
		rcu_read_unlock();
		return;
	}
	skb_reset_network_header(skb);
	skb->dev = ndev;
	ndev->stats.rx_packets++;
	ndev->stats.rx_bytes += b->len;
	netif_rx(skb);
	rcu_read_unlock();
}

static void shannon_crashed(struct shannon *mdm, const char *why)
{
	unsigned long flags;

	dev_err(mdm->dev, "modem stopped: %s\n", why);
	spin_lock_irqsave(&mdm->slock, flags);
	mdm->sbd_active = false;
	spin_unlock_irqrestore(&mdm->slock, flags);
	shannon_links_carrier(mdm, false);
	if (shannon_change_state(mdm, SHANNON_ONLINE, SHANNON_CRASHED)) {
		/* nothing else would let the system sleep again */
		__pm_relax(mdm->ws_hold);
	} else if (shannon_change_state(mdm, SHANNON_BOOTING,
					SHANNON_CRASHED)) {
		/* the boot in progress stops waiting and cleans up */
		complete(&mdm->phone_start);
	}
	__pm_relax(mdm->ws_cp);
	wake_up_all(&mdm->tx_wq);
}

static void shannon_rx_rings(struct shannon *mdm)
{
	struct sbd_rx_buf b;
	unsigned int i;
	int ret;

	for (i = 0; i < mdm->lay->n; i++) {
		const struct sbd_ring *r = &mdm->lay->ring[i][SBD_DL];

		while ((ret = sbd_rx_peek(mdm->ipc, r, &b)) == 1) {
			if (r->hdr) {
				/*
				 * The modem can change the buffer at any
				 * time: every length is checked on this
				 * copy, not on the shared memory.
				 */
				memcpy(mdm->bounce, b.data, b.len);
				b.data = mdm->bounce;
				ret = shannon_rx_hdr(mdm, i, &b);
			} else {
				shannon_rx_ps(mdm, &b);
			}
			sbd_rx_consume(mdm->ipc, r);
			if (ret < 0)
				break;
		}
		if (ret < 0) {
			shannon_crashed(mdm, "broken downlink ring");
			return;
		}
	}
	__pm_wakeup_event(mdm->ws_rx, SHANNON_RX_WAKE_MS);
}

static void shannon_rx_free(struct shannon *mdm)
{
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(mdm->rx); i++) {
		kvfree(mdm->rx[i].buf);
		mdm->rx[i].buf = NULL;
		sipc5_reasm_free(&mdm->rx[i].reasm);
		sipc5_stream_free(&mdm->rx[i].stream);
	}
}

/* ---- commands from the modem ---- */

static void shannon_init_start(struct shannon *mdm)
{
	unsigned long flags;
	int ret;

	spin_lock_irqsave(&mdm->slock, flags);
	mdm->sbd_active = false;
	spin_unlock_irqrestore(&mdm->slock, flags);
	shannon_rx_free(mdm);

	ret = sbd_build(mdm->ipc, SHANNON_IPC_SIZE, shannon_rings,
			ARRAY_SIZE(shannon_rings), mdm->lay);
	if (ret) {
		shannon_crashed(mdm, "cannot lay out the rings");
		return;
	}
	spin_lock_irqsave(&mdm->slock, flags);
	mdm->sbd_active = true;
	shannon_send_locked(mdm, shannon_cmd(SHANNON_CMD_PIF_INIT_DONE));
	spin_unlock_irqrestore(&mdm->slock, flags);
}

static void shannon_phone_start(struct shannon *mdm)
{
	unsigned long flags;
	bool again;

	spin_lock_irqsave(&mdm->slock, flags);
	again = mdm->phone_started;
	spin_unlock_irqrestore(&mdm->slock, flags);

	if (!again && shannon_ipc_link_reset(mdm)) {
		shannon_crashed(mdm, "IPC map does not read back");
		return;
	}
	spin_lock_irqsave(&mdm->slock, flags);
	mdm->phone_started = true;
	spin_unlock_irqrestore(&mdm->slock, flags);
	shannon_maybe_init_end(mdm, again);
	complete(&mdm->phone_start);
}

static void shannon_handle_cmd(struct shannon *mdm, u32 cmd)
{
	enum shannon_state st = shannon_get_state(mdm);

	/* a modem that is off or crashed has nothing to say to us */
	if (st != SHANNON_BOOTING && st != SHANNON_ONLINE)
		return;

	switch (cmd) {
	case SHANNON_CMD_INIT_START:
		shannon_init_start(mdm);
		break;
	case SHANNON_CMD_PHONE_START:
		shannon_phone_start(mdm);
		break;
	case SHANNON_CMD_CRASH_RESET:
	case SHANNON_CMD_CRASH_EXIT:
		shannon_crashed(mdm, "modem reported a crash");
		break;
	default:
		dev_dbg(mdm->dev, "command 0x%02x ignored\n", cmd);
	}
}

static void shannon_status(struct shannon *mdm)
{
	u32 st = mbx_get(mdm, SHANNON_MBX_CP2AP_STATUS);
	bool stop = st & SHANNON_STATUS_TX_STOP;
	unsigned long flags;
	bool changed;

	spin_lock_irqsave(&mdm->slock, flags);
	changed = mdm->tx_stopped != stop;
	mdm->tx_stopped = stop;
	spin_unlock_irqrestore(&mdm->slock, flags);
	if (changed && !stop)
		shannon_tx_wake(mdm);
}

static irqreturn_t shannon_mbx_thread(int irq, void *data)
{
	struct shannon *mdm = data;
	u32 pend = readl(mdm->mbx + MBX_INTSR0) & 0xffff0000;
	u32 msg;

	if (!pend)
		return IRQ_NONE;
	writel(pend, mdm->mbx + MBX_INTCR0);
	pend >>= MBX_CP2AP_SHIFT;

	if (pend & BIT(SHANNON_INT_CP2AP_WAKELOCK)) {
		if (mbx_get(mdm, SHANNON_MBX_CP2AP_WAKELOCK))
			__pm_stay_awake(mdm->ws_cp);
		else
			__pm_relax(mdm->ws_cp);
	}
	if (pend & BIT(SHANNON_INT_CP2AP_STATUS))
		shannon_status(mdm);
	if (pend & BIT(SHANNON_INT_CP2AP_MSG)) {
		msg = mbx_get(mdm, SHANNON_MBX_CP2AP_MSG);
		if ((msg & SHANNON_MSG_VALID) && (msg & SHANNON_MSG_CMD))
			shannon_handle_cmd(mdm, msg & SHANNON_MSG_CMD_MASK);
		/*
		 * The message register holds one word: a "data" word that
		 * a command overwrote is not lost if the rings are looked
		 * at every time.
		 */
		if (READ_ONCE(mdm->sbd_active))
			shannon_rx_rings(mdm);
	}
	if ((pend & BIT(SHANNON_INT_CP2AP_ACTIVE)) &&
	    !mbx_get(mdm, SHANNON_MBX_CP2AP_ACTIVE) &&
	    shannon_get_state(mdm) == SHANNON_ONLINE)
		shannon_crashed(mdm, "modem went inactive");
	return IRQ_HANDLED;
}

static irqreturn_t shannon_fail_irq(int irq, void *data)
{
	struct shannon *mdm = data;

	shannon_irq_off(mdm, SHANNON_IRQ_FAIL, true);
	shannon_cp_clear_active(&mdm->ctl);
	shannon_crashed(mdm, "CP_FAIL");
	return IRQ_HANDLED;
}

static irqreturn_t shannon_wdt_irq(int irq, void *data)
{
	struct shannon *mdm = data;

	shannon_irq_off(mdm, SHANNON_IRQ_WDT, true);
	shannon_cp_clear_reset_req(&mdm->ctl);
	shannon_crashed(mdm, "CP watchdog");
	return IRQ_HANDLED;
}

/* ---- boot ---- */

static void shannon_nv_wipe(struct shannon *mdm)
{
	if (mdm->nv)
		kvfree_sensitive(mdm->nv, SHANNON_NV_SIZE);
	mdm->nv = NULL;
	mdm->nv_have = 0;
}

static int shannon_load(struct shannon *mdm, const struct firmware *fw,
			struct shannon_toc *toc)
{
	u8 *rgn = mdm->shm;
	int ret;

	ret = shannon_toc_parse(fw->data, fw->size, toc);
	if (ret) {
		dev_err(mdm->dev, "%s: no usable image table\n", mdm->fw_name);
		return ret;
	}
	memcpy(rgn + toc->boot.rgn_off, fw->data + toc->boot.file_off,
	       toc->boot.size);
	memcpy(rgn + toc->main.rgn_off, fw->data + toc->main.file_off,
	       toc->main.size);
	memcpy(rgn + toc->nv.rgn_off, mdm->nv, SHANNON_NV_SIZE);
	/* the images are in memory before the secure monitor checks them */
	wmb();
	return 0;
}

/*
 * The modem has no way to ask for the clocks of the PMIC bus, and one that
 * is gated under it hangs the bus both processors sit on. They are on
 * before it is powered. Nothing switches them off again, not even a power
 * off: the driver cannot tell when the modem has really let go of the bus.
 */
static int shannon_bus_clks_enable(struct shannon *mdm)
{
	int ret;

	if (mdm->bus_clks_on)
		return 0;
	ret = clk_bulk_prepare_enable(ARRAY_SIZE(mdm->bus_clks),
				      mdm->bus_clks);
	if (ret)
		return ret;
	mdm->bus_clks_on = true;
	return 0;
}

static int shannon_modem_on(struct shannon *mdm)
{
	unsigned int i;
	u32 cal = 0;
	int ret;

	ret = shannon_bus_clks_enable(mdm);
	if (ret)
		return ret;

	for (i = 0; i < SHANNON_MBX_REGS; i++)
		mbx_set(mdm, i, 0);
	mbx_set(mdm, SHANNON_MBX_INFO,
		shannon_info_value(mdm->board_rev, mdm->dual_sim));
	memcpy_fromio(mdm->ipc + SHANNON_CAL_OFF, mdm->cal, SHANNON_CAL_SIZE);
	ret = shannon_read_cal(&mdm->ctl, &cal);
	if (ret)
		return ret;
	mbx_set(mdm, SHANNON_MBX_ET_DAC_CAL, cal);
	mbx_set(mdm, SHANNON_MBX_AP2CP_ACTIVE, 1);
	/* calibration data and mailbox values are in place before power on */
	wmb();

	ret = shannon_cp_on(&mdm->ctl);
	if (ret)
		return ret;
	msleep(300);
	return 0;
}

static int shannon_wait_status(struct shannon *mdm)
{
	int i;

	for (i = 0; i < SHANNON_BOOT_POLL; i++) {
		if (mbx_get(mdm, SHANNON_MBX_CP2AP_STATUS))
			return 0;
		usleep_range(10000, 20000);
	}
	return -ETIMEDOUT;
}

static int shannon_handshake_one(struct shannon *mdm, u32 req, u32 ack)
{
	unsigned long end = jiffies + msecs_to_jiffies(SHANNON_HS_TIMEOUT_MS);
	u8 frm[16], in[16];
	int n, got = 0;
	u32 word;

	n = shannon_boot_frame(frm, sizeof(frm), req);
	if (n < 0)
		return n;
	n = shannon_circ_put(mdm->ipc, SHANNON_LEG_RAW_TXH,
			     SHANNON_LEG_RAW_TXT, SHANNON_LEG_RAW_TX,
			     SHANNON_LEG_RAW_TX_SZ, frm, n);
	if (n)
		return n;
	/* the frame and the new head reach memory; the modem polls them */
	wmb();

	do {
		n = shannon_circ_get(mdm->ipc, SHANNON_LEG_RAW_RXH,
				     SHANNON_LEG_RAW_RXT, SHANNON_LEG_RAW_RX,
				     SHANNON_LEG_RAW_RX_SZ, in + got,
				     sizeof(in) - got);
		if (n < 0)
			return n;
		got += n;
		if (got >= 8) {
			n = shannon_boot_parse(in, got, &word);
			if (n < 0)
				return n;
			return word == ack ? 0 : -EPROTO;
		}
		usleep_range(5000, 10000);
	} while (time_before(jiffies, end));
	dev_err(mdm->dev,
		"handshake 0x%x: magic 0x%x access %u fmt tx %u/%u rx %u/%u raw tx %u/%u rx %u/%u got %d\n",
		req, ipc_r32(mdm, SHANNON_LEG_MAGIC),
		ipc_r32(mdm, SHANNON_LEG_ACCESS),
		ipc_r32(mdm, SHANNON_LEG_FMT_TXH),
		ipc_r32(mdm, SHANNON_LEG_FMT_TXH + 4),
		ipc_r32(mdm, SHANNON_LEG_FMT_TXH + 8),
		ipc_r32(mdm, SHANNON_LEG_FMT_TXH + 12),
		ipc_r32(mdm, SHANNON_LEG_RAW_TXH), ipc_r32(mdm, SHANNON_LEG_RAW_TXT),
		ipc_r32(mdm, SHANNON_LEG_RAW_RXH), ipc_r32(mdm, SHANNON_LEG_RAW_RXT),
		got);
	dev_err(mdm->dev, "mailbox: cp2ap_status 0x%x cp2ap_msg 0x%x cp2ap_active 0x%x\n",
		mbx_get(mdm, SHANNON_MBX_CP2AP_STATUS),
		mbx_get(mdm, SHANNON_MBX_CP2AP_MSG),
		mbx_get(mdm, SHANNON_MBX_CP2AP_ACTIVE));
	print_hex_dump(KERN_ERR, "raw tx: ", DUMP_PREFIX_OFFSET, 16, 1,
		       mdm->ipc + SHANNON_LEG_RAW_TX, 16, false);
	print_hex_dump(KERN_ERR, "raw rx: ", DUMP_PREFIX_OFFSET, 16, 1,
		       mdm->ipc + SHANNON_LEG_RAW_RX, 16, false);
	print_hex_dump(KERN_ERR, "fmt rx: ", DUMP_PREFIX_OFFSET, 16, 1,
		       mdm->ipc + 0x2000, 16, false);
	return -ETIMEDOUT;
}

static void shannon_shutdown(struct shannon *mdm)
{
	unsigned long flags;

	shannon_irq_off(mdm, SHANNON_IRQ_FAIL, false);
	shannon_irq_off(mdm, SHANNON_IRQ_WDT, false);
	spin_lock_irqsave(&mdm->slock, flags);
	mdm->sbd_active = false;
	mdm->phone_started = false;
	mdm->init_end_sent = false;
	mdm->tx_stopped = false;
	spin_unlock_irqrestore(&mdm->slock, flags);
	shannon_links_carrier(mdm, false);
	cancel_delayed_work_sync(&mdm->tx_retry);

	/* a modem the boot loader left running is not powered off */
	if (!mdm->keep_cp && shannon_cp_powered(&mdm->ctl) > 0)
		shannon_cp_off(&mdm->ctl);
	mdm->keep_cp = false;
	/*
	 * The mailbox handler frees and lays out the receive state too:
	 * it is kept out, and its sources masked, until the state is off.
	 */
	disable_irq(mdm->irq_mbx);
	shannon_mbx_quiesce(mdm);
	shannon_rx_free(mdm);
	shannon_force_state(mdm, SHANNON_OFF);
	enable_irq(mdm->irq_mbx);
	wake_up_all(&mdm->tx_wq);
	__pm_relax(mdm->ws_cp);
	__pm_relax(mdm->ws_hold);
}

static int shannon_boot(struct shannon *mdm)
{
	const struct firmware *fw;
	struct shannon_toc toc;
	unsigned long left;
	int ret, powered;
	bool unknown = false;

	if (mdm->nv_have != SHANNON_NV_SIZE)
		return -ENODATA;

	/*
	 * A modem left running is reset only if the user allowed it.
	 * Before an image check the secure monitor may refuse to read the
	 * modem control (seen on SM-G935F: a0 = 0xb); the vendor kernel
	 * then skips its reset and goes on. Do the same, and check the
	 * power state again once the monitor has accepted the image.
	 */
	powered = shannon_cp_powered(&mdm->ctl);
	if (powered == -EIO) {
		dev_info(mdm->dev,
			 "modem control not readable before the image check\n");
		powered = 0;
		unknown = true;
	} else if (powered < 0) {
		return powered;
	}
	if (powered && !READ_ONCE(allow_pmu_reset)) {
		dev_err(mdm->dev, "modem already powered; not touching it\n");
		return -EBUSY;
	}

	ret = request_firmware(&fw, mdm->fw_name, mdm->dev);
	if (ret)
		return ret;

	if (!shannon_change_state(mdm, SHANNON_OFF, SHANNON_BOOTING)) {
		ret = -EBUSY;
		goto out_fw;
	}
	__pm_stay_awake(mdm->ws_hold);
	reinit_completion(&mdm->phone_start);
	/* masked since probe or the last shutdown; old events are dropped */
	shannon_mbx_init(mdm);

	/* 1. reset a modem left running (allowed above) */
	if (powered && ipc_r32(mdm, SHANNON_DEBUG_OFF) != SHANNON_DEBUG_FLAG) {
		mdm->ctl.allow_reset = READ_ONCE(allow_pmu_reset);
		ret = shannon_cp_reset(&mdm->ctl);
		mdm->ctl.allow_reset = false;
		if (ret) {
			dev_err(mdm->dev, "modem already powered, reset: %d\n",
				ret);
			goto out_off;
		}
		usleep_range(80, 100);
	}

	/* 2. image check reset, load, signature check */
	ret = shannon_cp_reinit(&mdm->ctl);
	if (ret == -EAGAIN)
		ret = 0;
	if (ret)
		goto out_off;
	ret = shannon_load(mdm, fw, &toc);
	if (ret)
		goto out_off;
	ret = shannon_cp_verify(&mdm->ctl, toc.boot.size, toc.main.size);
	if (ret) {
		dev_err(mdm->dev, "image check failed: %d\n", ret);
		goto out_off;
	}
	if (unknown) {
		powered = shannon_cp_powered(&mdm->ctl);
		dev_info(mdm->dev, "after the image check: powered %d\n",
			 powered);
		if (powered < 0) {
			ret = powered;
			goto out_off;
		}
		/* left running by the boot loader: not reset here */
		if (powered) {
			dev_err(mdm->dev, "modem already powered; not touching it\n");
			mdm->keep_cp = true;
			ret = -EBUSY;
			goto out_off;
		}
	}

	/* 3. power on and start */
	ret = shannon_modem_on(mdm);
	if (ret)
		goto out_off;
	ret = shannon_wait_status(mdm);
	if (ret) {
		dev_err(mdm->dev, "modem did not report a status\n");
		goto out_off;
	}
	shannon_irq_on(mdm, SHANNON_IRQ_FAIL);

	/* 4. download phase handshake on the legacy map */
	shannon_legacy_reset(mdm);
	ipc_w32(mdm, SHANNON_LEG_MAGIC, SHANNON_MAGIC_BOOT);
	/* written out before it is read back */
	mb();
	if (ipc_r32(mdm, SHANNON_LEG_MAGIC) != SHANNON_MAGIC_BOOT) {
		ret = -EIO;
		goto out_off;
	}
	/*
	 * The boot stage of the modem reports cp2ap_status, then waits for
	 * ap2cp_status before it reads the magic, once. Any other magic and
	 * it stops, so ap2cp_status may only be set now.
	 */
	mbx_set(mdm, SHANNON_MBX_AP2CP_STATUS, 1);
	ret = shannon_handshake_one(mdm, SHANNON_BOOT_REQ1, SHANNON_BOOT_ACK1);
	if (!ret)
		ret = shannon_handshake_one(mdm, SHANNON_BOOT_REQ2,
					    SHANNON_BOOT_ACK2);
	if (ret) {
		dev_err(mdm->dev, "boot handshake failed: %d\n", ret);
		goto out_off;
	}

	/* 5. wait for the modem to bring up the IPC link */
	left = msecs_to_jiffies(SHANNON_START_TIMEOUT_MS);
	left = wait_for_completion_timeout(&mdm->phone_start, left);
	shannon_irq_off(mdm, SHANNON_IRQ_FAIL, false);
	if (!left) {
		dev_err(mdm->dev, "modem did not start\n");
		ret = -ETIMEDOUT;
		goto out_off;
	}
	shannon_irq_on(mdm, SHANNON_IRQ_WDT);
	if (READ_ONCE(boot_confirm))
		mbx_set(mdm, SHANNON_MBX_AP2CP_STATUS, 1);

	if (!shannon_change_state(mdm, SHANNON_BOOTING, SHANNON_ONLINE)) {
		ret = -EIO;
		goto out_off;
	}
	shannon_links_carrier(mdm, true);
	/* without allow_suspend the hold stays for as long as it is online */
	if (READ_ONCE(allow_suspend))
		__pm_relax(mdm->ws_hold);
	dev_info(mdm->dev, "modem online\n");
	ret = 0;
	goto out_fw;

out_off:
	shannon_shutdown(mdm);
out_fw:
	release_firmware(fw);
	return ret;
}

/* ---- sysfs ---- */

static ssize_t state_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct shannon *mdm = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%s\n",
			  shannon_state_names[shannon_get_state(mdm)]);
}
static DEVICE_ATTR_RO(state);

static ssize_t control_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct shannon *mdm = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&mdm->lock);
	if (sysfs_streq(buf, "boot")) {
		if (shannon_get_state(mdm) != SHANNON_OFF) {
			ret = -EBUSY;
		} else {
			ret = shannon_boot(mdm);
			shannon_nv_wipe(mdm);
		}
	} else if (sysfs_streq(buf, "off")) {
		/*
		 * Only a modem this driver started is powered off: one the
		 * boot loader left running is not ours to touch.
		 */
		if (shannon_get_state(mdm) != SHANNON_OFF)
			shannon_shutdown(mdm);
		ret = 0;
	} else if (sysfs_streq(buf, "query")) {
		u32 ns = 0, cs = 0, cal = 0;
		int rns, rcs, rcal;

		/* read-only calls only; every result is logged */
		rns = shannon_ctrl_read(&mdm->ctl, SHANNON_CTRL_NS, &ns);
		rcs = shannon_ctrl_read(&mdm->ctl, SHANNON_CTRL_S, &cs);
		rcal = shannon_read_cal(&mdm->ctl, &cal);
		dev_info(dev, "query: CP_CTRL_NS %d 0x%04x CP_CTRL_S %d 0x%04x ET_DAC %d 0x%04x\n",
			 rns, ns, rcs, cs, rcal, cal);
		ret = rns ? rns : rcs;
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&mdm->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_WO(control);

static ssize_t nv_data_write(struct file *filp, struct kobject *kobj,
			     const struct bin_attribute *attr, char *buf,
			     loff_t off, size_t count)
{
	struct shannon *mdm = dev_get_drvdata(kobj_to_dev(kobj));
	ssize_t ret = count;

	mutex_lock(&mdm->lock);
	if (shannon_get_state(mdm) != SHANNON_OFF) {
		ret = -EBUSY;
		goto out;
	}
	if (off == 0)
		shannon_nv_wipe(mdm);
	if (off != mdm->nv_have || count > SHANNON_NV_SIZE - off) {
		ret = -EINVAL;
		goto out;
	}
	if (!mdm->nv) {
		mdm->nv = kvzalloc(SHANNON_NV_SIZE, GFP_KERNEL);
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

static const BIN_ATTR_WO(nv_data, SHANNON_NV_SIZE);

static struct attribute *shannon_attrs[] = {
	&dev_attr_state.attr,
	&dev_attr_control.attr,
	NULL
};

static const struct bin_attribute *const shannon_bin_attrs[] = {
	&bin_attr_nv_data,
	NULL
};

static const struct attribute_group shannon_group = {
	.attrs = shannon_attrs,
	.bin_attrs = shannon_bin_attrs,
};
__ATTRIBUTE_GROUPS(shannon);

/* ---- power management ---- */

static void shannon_tell_time(struct shannon *mdm, bool active)
{
	struct timespec64 ts;
	struct tm tm;

	ktime_get_real_ts64(&ts);
	time64_to_tm(ts.tv_sec, 0, &tm);
	mbx_set(mdm, SHANNON_MBX_SEC, tm.tm_min * 60 + tm.tm_sec);
	mbx_set(mdm, SHANNON_MBX_USEC, ts.tv_nsec / NSEC_PER_USEC);
	mbx_set(mdm, SHANNON_MBX_AP2CP_ACTIVE, active);
	writel(BIT(SHANNON_INT_AP2CP_ACTIVE), mdm->mbx + MBX_INTGR1);
}

static int shannon_suspend(struct device *dev)
{
	struct shannon *mdm = dev_get_drvdata(dev);

	if (shannon_get_state(mdm) == SHANNON_ONLINE)
		shannon_tell_time(mdm, false);
	if (device_may_wakeup(dev))
		enable_irq_wake(mdm->irq_mbx);
	return 0;
}

static int shannon_resume(struct device *dev)
{
	struct shannon *mdm = dev_get_drvdata(dev);

	if (device_may_wakeup(dev))
		disable_irq_wake(mdm->irq_mbx);
	if (shannon_get_state(mdm) == SHANNON_ONLINE)
		shannon_tell_time(mdm, true);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(shannon_pm, shannon_suspend, shannon_resume);

/* ---- probe ---- */

static int shannon_map_shm(struct shannon *mdm)
{
	struct device_node *np;
	struct reserved_mem *rmem;

	np = of_parse_phandle(mdm->dev->of_node, "memory-region", 0);
	if (!np)
		return -ENODEV;
	rmem = of_reserved_mem_lookup(np);
	of_node_put(np);
	if (!rmem)
		return -ENODEV;
	if (rmem->size != SHANNON_SHM_SIZE) {
		dev_err(mdm->dev, "memory region is %pa bytes, not 136 MiB\n",
			&rmem->size);
		return -EINVAL;
	}
	mdm->shm = devm_memremap(mdm->dev, rmem->base, rmem->size,
				 MEMREMAP_WC);
	if (IS_ERR(mdm->shm))
		return PTR_ERR(mdm->shm);
	mdm->ipc = mdm->shm + SHANNON_IPC_OFF;
	return 0;
}

static void shannon_wakeup_unregister(void *data)
{
	struct shannon *mdm = data;

	wakeup_source_unregister(mdm->ws_rx);
	wakeup_source_unregister(mdm->ws_cp);
	wakeup_source_unregister(mdm->ws_hold);
}

static int shannon_wakeup_register(struct shannon *mdm)
{
	mdm->ws_hold = wakeup_source_register(mdm->dev, "shannon-online");
	mdm->ws_cp = wakeup_source_register(mdm->dev, "shannon-cp-lock");
	mdm->ws_rx = wakeup_source_register(mdm->dev, "shannon-rx");
	if (!mdm->ws_hold || !mdm->ws_cp || !mdm->ws_rx) {
		shannon_wakeup_unregister(mdm);
		return -ENOMEM;
	}
	return devm_add_action_or_reset(mdm->dev, shannon_wakeup_unregister,
					mdm);
}

static void shannon_unregister_ports(struct shannon *mdm)
{
	int i;

	for (i = 0; i < SHANNON_NPORTS; i++) {
		if (mdm->port[i].port)
			wwan_remove_port(mdm->port[i].port);
		mdm->port[i].port = NULL;
	}
}

static int shannon_probe(struct platform_device *pdev)
{
	static const enum wwan_port_type types[SHANNON_NPORTS] = {
		WWAN_PORT_SIPC, WWAN_PORT_SIPC_RFS,
	};
	static const u8 chans[SHANNON_NPORTS] = {
		SIPC5_CH_FMT0, SIPC5_CH_RFS0,
	};
	struct device *dev = &pdev->dev;
	struct shannon *mdm;
	struct clk *pclk;
	u16 bounce = 0;
	int i, ret;

	mdm = devm_kzalloc(dev, sizeof(*mdm), GFP_KERNEL);
	if (!mdm)
		return -ENOMEM;
	mdm->lay = devm_kzalloc(dev, sizeof(*mdm->lay), GFP_KERNEL);
	if (!mdm->lay)
		return -ENOMEM;
	mdm->dev = dev;
	mutex_init(&mdm->lock);
	spin_lock_init(&mdm->slock);
	init_completion(&mdm->phone_start);
	init_waitqueue_head(&mdm->tx_wq);
	INIT_DELAYED_WORK(&mdm->tx_retry, shannon_tx_retry_work);
	platform_set_drvdata(pdev, mdm);

	mdm->pmu = syscon_regmap_lookup_by_phandle(dev->of_node,
						   "samsung,pmu-syscon");
	if (IS_ERR(mdm->pmu))
		return dev_err_probe(dev, PTR_ERR(mdm->pmu), "no PMU\n");
	mdm->mbx = devm_platform_ioremap_resource_byname(pdev, "mailbox");
	if (IS_ERR(mdm->mbx))
		return PTR_ERR(mdm->mbx);
	mdm->cal = devm_platform_ioremap_resource_byname(pdev, "cal");
	if (IS_ERR(mdm->cal))
		return PTR_ERR(mdm->cal);
	ret = shannon_map_shm(mdm);
	if (ret)
		return dev_err_probe(dev, ret, "no shared memory\n");

	ret = of_property_read_u32(dev->of_node, "samsung,board-rev",
				   &mdm->board_rev);
	if (ret)
		return dev_err_probe(dev, ret, "no board revision\n");
	mdm->dual_sim = of_property_read_bool(dev->of_node, "samsung,dual-sim");
	mdm->fw_name = "samsung/modem.bin";
	of_property_read_string(dev->of_node, "firmware-name", &mdm->fw_name);

	mdm->ctl.ops = &shannon_ctl_ops;
	mdm->ctl.ctx = mdm;
	mdm->ctl.boot_max = SHANNON_IPC_OFF;

	mdm->irq_mbx = platform_get_irq_byname(pdev, "mailbox");
	if (mdm->irq_mbx < 0)
		return mdm->irq_mbx;
	mdm->irq_fail = platform_get_irq_byname(pdev, "cp-fail");
	if (mdm->irq_fail < 0)
		return mdm->irq_fail;
	mdm->irq_wdt = platform_get_irq_byname(pdev, "cp-wdt");
	if (mdm->irq_wdt < 0)
		return mdm->irq_wdt;

	for (i = 0; i < ARRAY_SIZE(shannon_rings); i++)
		bounce = max(bounce, shannon_rings[i].size[SBD_DL]);
	mdm->bounce = devm_kmalloc(dev, bounce, GFP_KERNEL);
	if (!mdm->bounce)
		return -ENOMEM;
	ret = shannon_wakeup_register(mdm);
	if (ret)
		return ret;
	/* the bus clock of the mailbox stays on for as long as we are bound */
	pclk = devm_clk_get_optional_enabled(dev, "pclk");
	if (IS_ERR(pclk))
		return dev_err_probe(dev, PTR_ERR(pclk), "mailbox clock\n");
	for (i = 0; i < ARRAY_SIZE(mdm->bus_clks); i++)
		mdm->bus_clks[i].id = shannon_bus_clk_names[i];
	ret = devm_clk_bulk_get_optional(dev, ARRAY_SIZE(mdm->bus_clks),
					 mdm->bus_clks);
	if (ret)
		return dev_err_probe(dev, ret, "PMIC bus clocks\n");
	shannon_mbx_quiesce(mdm);
	ret = devm_request_threaded_irq(dev, mdm->irq_mbx, NULL,
					shannon_mbx_thread, IRQF_ONESHOT,
					"shannon-mbox", mdm);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, mdm->irq_fail, NULL,
					shannon_fail_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"shannon-cp-fail", mdm);
	if (ret)
		return ret;
	ret = devm_request_threaded_irq(dev, mdm->irq_wdt, NULL,
					shannon_wdt_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					"shannon-cp-wdt", mdm);
	if (ret)
		return ret;
	device_init_wakeup(dev, true);

	ret = wwan_register_ops(dev, &shannon_wwan_ops, mdm,
				WWAN_NO_DEFAULT_LINK);
	if (ret)
		goto err_mbx;

	for (i = 0; i < SHANNON_NPORTS; i++) {
		mdm->port[i].mdm = mdm;
		mdm->port[i].ch = chans[i];
		mdm->port[i].port = wwan_create_port(dev, types[i],
						     &shannon_port_ops, NULL,
						     &mdm->port[i]);
		if (IS_ERR(mdm->port[i].port)) {
			ret = PTR_ERR(mdm->port[i].port);
			mdm->port[i].port = NULL;
			goto err_ports;
		}
	}
	return 0;

err_ports:
	shannon_unregister_ports(mdm);
	wwan_unregister_ops(dev);
err_mbx:
	device_init_wakeup(dev, false);
	shannon_mbx_quiesce(mdm);
	return ret;
}

static void shannon_remove(struct platform_device *pdev)
{
	struct shannon *mdm = platform_get_drvdata(pdev);

	mutex_lock(&mdm->lock);
	if (shannon_get_state(mdm) != SHANNON_OFF)
		shannon_shutdown(mdm);
	shannon_nv_wipe(mdm);
	mutex_unlock(&mdm->lock);

	/* no more interrupts: nothing touches the ports or links after this */
	shannon_mbx_quiesce(mdm);
	disable_irq(mdm->irq_mbx);
	cancel_delayed_work_sync(&mdm->tx_retry);
	shannon_unregister_ports(mdm);
	wwan_unregister_ops(&pdev->dev);
	device_init_wakeup(&pdev->dev, false);
}

/*
 * Reboot and power off. The vendor kernel powers the modem off here
 * too; a modem that stayed powered over a reboot would be refused at
 * the next start. A modem this driver did not start is left alone.
 */
static void shannon_plat_shutdown(struct platform_device *pdev)
{
	struct shannon *mdm = platform_get_drvdata(pdev);

	mutex_lock(&mdm->lock);
	if (shannon_get_state(mdm) != SHANNON_OFF)
		shannon_shutdown(mdm);
	mutex_unlock(&mdm->lock);
}

static const struct of_device_id shannon_of_match[] = {
	{ .compatible = "samsung,exynos8890-shannon335" },
	{ }
};
MODULE_DEVICE_TABLE(of, shannon_of_match);

static struct platform_driver shannon_driver = {
	.probe = shannon_probe,
	.remove = shannon_remove,
	.shutdown = shannon_plat_shutdown,
	.driver = {
		.name = "samsung-shannon",
		.of_match_table = shannon_of_match,
		.dev_groups = shannon_groups,
		.pm = pm_sleep_ptr(&shannon_pm),
	},
};
module_platform_driver(shannon_driver);

MODULE_DESCRIPTION("Samsung Shannon 335 modem on Exynos 8890");
MODULE_LICENSE("GPL");
