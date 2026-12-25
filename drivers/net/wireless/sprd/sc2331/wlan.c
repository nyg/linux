// SPDX-License-Identifier: GPL-2.0
/*
 * WLAN of the Spreadtrum SC2331 ("Marlin") as a cfg80211 station, after the
 * vendor's drivers/net/wireless/sc2331.
 *
 * The firmware is a full MAC: the host sends it commands (scan, connect, set
 * a key) and Ethernet frames, and gets responses, events and Ethernet frames
 * back. The WPA handshake is left to user space, whose EAPOL frames travel as
 * ordinary data.
 *
 * To the chip, on whichever of the SDIO channels 0 to 2 is idle:
 *	struct sc2331_tx_hdr, up to 12 messages, zeros up to a multiple of 1 KiB
 * From the chip, on channels 8 and 9:
 *	8 bytes, messages, a message header of 0xff bytes
 * A message is a struct sc2331_msg and its payload, padded to 4 bytes.
 */

#include <linux/completion.h>
#include <linux/etherdevice.h>
#include <linux/ieee80211.h>
#include <linux/kthread.h>
#include <linux/mmc/sdio_func.h>
#include <linux/module.h>
#include <linux/netdevice.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/wait.h>
#include <net/cfg80211.h>

#include "sc2331.h"

#define SC2331_TX_SIZE		13312
#define SC2331_TX_ALIGN		1024
#define SC2331_TX_CHNS		3
#define SC2331_TX_MSGS		12
#define SC2331_RX_SIZE		SZ_32K
#define SC2331_RX_HDR_LEN	8
#define SC2331_RX_CHNS		0xeb00	/* 8, 9, 11, 13, 14 and 15 */

#define SC2331_CMD_MS		3000
#define SC2331_OPEN_MS		8000
#define SC2331_SCAN_MS		10000
#define SC2331_POLL_MS		10
#define SC2331_ASLEEP_MS	1000

#define SC2331_TXQ_STOP		256
#define SC2331_TXQ_WAKE		128

#define SC2331_MAX_SSIDS	9
#define SC2331_MAX_CHANNELS	14
#define SC2331_MAX_KEY_LEN	32

enum sc2331_msg_type {
	SC2331_MSG_CMD,			/* an event when it comes from the chip */
	SC2331_MSG_RSP,
	SC2331_MSG_DATA,
	SC2331_MSG_END = 0x7f,
};

enum sc2331_cmd {
	SC2331_CMD_GET_RSSI = 2,
	SC2331_CMD_SCAN = 4,
	SC2331_CMD_AUTH_TYPE = 5,
	SC2331_CMD_WPA_VERSION = 6,
	SC2331_CMD_PAIRWISE_CIPHER = 7,
	SC2331_CMD_GROUP_CIPHER = 8,
	SC2331_CMD_AKM_SUITE = 9,
	SC2331_CMD_CHANNEL = 10,
	SC2331_CMD_BSSID = 11,
	SC2331_CMD_ESSID = 12,
	SC2331_CMD_KEY_ADD = 13,
	SC2331_CMD_KEY_DEL = 14,
	SC2331_CMD_KEY_SET = 15,
	SC2331_CMD_DISCONNECT = 16,
	SC2331_CMD_OPEN = 22,
	SC2331_CMD_CLOSE = 23,
	SC2331_CMD_PSK = 24,
	SC2331_CMD_EXTRA_IE = 26,
};

enum sc2331_event {
	SC2331_EVT_CONNECT = 128,
	SC2331_EVT_DISCONNECT = 129,
	SC2331_EVT_SCAN_DONE = 130,
	SC2331_EVT_SCAN_FRAME = 138,
	SC2331_EVT_VERSION = 144,
};

#define SC2331_MODE_STATION	1
#define SC2331_IE_PROBE_REQ	1
#define SC2331_AUTH_OPEN	0

#define SC2331_CIPHER_NONE	0
#define SC2331_CIPHER_TKIP	3
#define SC2331_CIPHER_CCMP	4

#define SC2331_AKM_PSK		1
#define SC2331_AKM_8021X	2

struct sc2331_msg {
	u8 type;			/* bit 7: interface */
	u8 subtype;
	__le16 len;
} __packed;

struct sc2331_tx_hdr {
	u8 vif;
	u8 num;
	__le16 len;
	struct sc2331_msg msg[14];
	__le32 count;
} __packed;

/* Between the message header and the payload of a data frame to the chip */
struct sc2331_tx_data {
	__le32 seq;
	u8 reserved[30];
} __packed;

struct sc2331_open {
	__le16 mode;
	u8 mac[ETH_ALEN];
} __packed;

struct sc2331_add_key {
	u8 mac[ETH_ALEN];
	u8 seq[8];
	u8 pairwise;
	u8 cipher;
	u8 index;
	u8 len;
	u8 key[SC2331_MAX_KEY_LEN];
} __packed;

struct sc2331_del_key {
	u8 index;
	u8 pairwise;			/* 0 for all keys in the vendor driver */
	u8 mac[ETH_ALEN];
} __packed;

struct sc2331_scan_frame {
	u8 last;
	u8 reserved;
	__le16 channel;
	__le16 signal;
	__le16 len;
	u8 frame[];
} __packed;

struct sc2331 {
	struct sc2331_sdio *sdio;
	struct device *dev;
	struct wiphy *wiphy;
	struct wireless_dev wdev;
	struct net_device *ndev;

	/* all SDIO traffic is done by this thread */
	struct task_struct *task;
	wait_queue_head_t wait;
	bool kick;
	bool irq_pending;
	bool active;
	bool dead;
	unsigned long last_active;

	struct sk_buff_head cmdq, dataq;
	bool txq_stopped;
	u8 *txbuf, *rxbuf;
	u32 tx_count, data_seq;

	struct mutex cmd_lock;		/* one command at a time */
	spinlock_t rsp_lock;		/* the response the command waits for */
	struct completion rsp_done;
	bool rsp_wait;
	u8 rsp_cmd;
	u8 rsp[8];

	struct cfg80211_scan_request *scan_req;
	struct wiphy_delayed_work scan_timeout;

	bool opened, connecting, connected;
	u8 bssid[ETH_ALEN];
};

static unsigned int idle_sleep_ms = 500;
module_param(idle_sleep_ms, uint, 0644);
MODULE_PARM_DESC(idle_sleep_ms, "Idle time before the chip may sleep, 0 keeps it awake");

static struct sc2331 *sc2331_from_ndev(struct net_device *ndev)
{
	return *(struct sc2331 **)netdev_priv(ndev);
}

static void sc2331_kick(struct sc2331 *sc)
{
	WRITE_ONCE(sc->kick, true);
	wake_up(&sc->wait);
}

void sc2331_wlan_irq(struct sc2331 *sc)
{
	WRITE_ONCE(sc->irq_pending, true);
	sc2331_kick(sc);
}

/* ---- commands ---- */

static struct sc2331_msg *sc2331_skb_msg(struct sk_buff *skb)
{
	BUILD_BUG_ON(sizeof(struct sc2331_msg) > sizeof(skb->cb));
	return (struct sc2331_msg *)skb->cb;
}

static void sc2331_set_msg(struct sk_buff *skb, u8 type, u8 subtype)
{
	struct sc2331_msg *msg = sc2331_skb_msg(skb);

	msg->type = type;
	msg->subtype = subtype;
	msg->len = cpu_to_le16(skb->len);
}

/*
 * Sends a command and waits for the response: le32 state, 0 for success, and
 * for the commands that ask for something a le32 value.
 */
static int sc2331_query(struct sc2331 *sc, enum sc2331_cmd cmd, const void *data,
			unsigned int len, unsigned int ms, u32 *value)
{
	struct sk_buff *skb;
	u32 state = 0;
	int ret = 0;

	if (READ_ONCE(sc->dead))
		return -EIO;
	if (cmd != SC2331_CMD_OPEN && !READ_ONCE(sc->opened))
		return -ENETDOWN;

	skb = alloc_skb(len, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	if (len)
		skb_put_data(skb, data, len);
	sc2331_set_msg(skb, SC2331_MSG_CMD, cmd);

	mutex_lock(&sc->cmd_lock);
	spin_lock_bh(&sc->rsp_lock);
	reinit_completion(&sc->rsp_done);
	memset(sc->rsp, 0, sizeof(sc->rsp));
	sc->rsp_cmd = cmd;
	sc->rsp_wait = true;
	spin_unlock_bh(&sc->rsp_lock);

	skb_queue_tail(&sc->cmdq, skb);
	sc2331_kick(sc);
	if (!wait_for_completion_timeout(&sc->rsp_done, msecs_to_jiffies(ms)))
		ret = -ETIMEDOUT;

	spin_lock_bh(&sc->rsp_lock);
	sc->rsp_wait = false;
	state = get_unaligned_le32(sc->rsp);
	if (value)
		*value = get_unaligned_le32(sc->rsp + 4);
	spin_unlock_bh(&sc->rsp_lock);
	mutex_unlock(&sc->cmd_lock);

	if (ret) {
		dev_err(sc->dev, "no response to command %u\n", cmd);
	} else if (state) {
		dev_dbg(sc->dev, "command %u failed: %#x\n", cmd, state);
		ret = -EIO;
	}
	return ret;
}

static int sc2331_cmd(struct sc2331 *sc, enum sc2331_cmd cmd, const void *data,
		      unsigned int len)
{
	return sc2331_query(sc, cmd, data, len, SC2331_CMD_MS, NULL);
}

static int sc2331_cmd_u32(struct sc2331 *sc, enum sc2331_cmd cmd, u32 value)
{
	__le32 v = cpu_to_le32(value);

	return sc2331_cmd(sc, cmd, &v, sizeof(v));
}

/* ---- from the chip ---- */

static void sc2331_scan_done(struct sc2331 *sc, bool aborted)
{
	struct cfg80211_scan_info info = { .aborted = aborted };
	struct cfg80211_scan_request *req = xchg(&sc->scan_req, NULL);

	if (req)
		cfg80211_scan_done(req, &info);
}

static void sc2331_scan_timeout(struct wiphy *wiphy, struct wiphy_work *work)
{
	struct sc2331 *sc = wiphy_priv(wiphy);

	if (READ_ONCE(sc->scan_req)) {
		dev_warn(sc->dev, "the scan did not end\n");
		sc2331_scan_done(sc, true);
	}
}

static void sc2331_rx_scan_frame(struct sc2331 *sc, const u8 *p, unsigned int len)
{
	const struct sc2331_scan_frame *f = (const void *)p;
	struct ieee80211_channel *chan;
	struct cfg80211_bss *bss;
	unsigned int frame_len;

	if (len < sizeof(*f))
		return;
	if (f->last) {
		sc2331_scan_done(sc, false);
		return;
	}
	frame_len = le16_to_cpu(f->len);
	if (frame_len > len - sizeof(*f) ||
	    frame_len < offsetof(struct ieee80211_mgmt, u.beacon.variable))
		return;
	chan = ieee80211_get_channel(sc->wiphy,
				     ieee80211_channel_to_frequency(le16_to_cpu(f->channel),
								    NL80211_BAND_2GHZ));
	if (!chan)
		return;
	bss = cfg80211_inform_bss_frame(sc->wiphy, chan, (void *)f->frame, frame_len,
					DBM_TO_MBM((s16)le16_to_cpu(f->signal)),
					GFP_KERNEL);
	cfg80211_put_bss(sc->wiphy, bss);
}

static void sc2331_connect_failed(struct sc2331 *sc)
{
	/* the thread and cfg80211's disconnect may both get here */
	if (!xchg(&sc->connecting, false))
		return;
	cfg80211_connect_result(sc->ndev, sc->bssid, NULL, 0, NULL, 0,
				WLAN_STATUS_UNSPECIFIED_FAILURE, GFP_KERNEL);
}

/*
 * u8 1, u8 reassociated, u8 status, le16 length and BSSID, u8 length and
 * request IEs, two u8 that add up to the length and response IEs
 */
static void sc2331_rx_connect(struct sc2331 *sc, const u8 *p, unsigned int len)
{
	const u8 *end = p + len, *req, *resp;
	unsigned int req_len, resp_len;

	if (len < 3 + 2 + ETH_ALEN + 1 || p[0] != 1 || p[2] ||
	    get_unaligned_le16(p + 3) != ETH_ALEN) {
		sc2331_connect_failed(sc);
		return;
	}
	if (!sc->connecting && !sc->connected)
		return;

	ether_addr_copy(sc->bssid, p + 5);
	req_len = p[5 + ETH_ALEN];
	req = p + 5 + ETH_ALEN + 1;
	if (req_len + 2 > end - req) {
		sc2331_connect_failed(sc);
		return;
	}
	resp_len = req[req_len] + req[req_len + 1];
	resp = req + req_len + 2;
	resp_len = min_t(unsigned int, resp_len, end - resp);

	if (xchg(&sc->connecting, false)) {
		WRITE_ONCE(sc->connected, true);
		cfg80211_connect_result(sc->ndev, sc->bssid, req, req_len, resp,
					resp_len, WLAN_STATUS_SUCCESS, GFP_KERNEL);
	} else {
		struct cfg80211_roam_info roam = {
			.links[0].bssid = sc->bssid,
			.req_ie = req,
			.req_ie_len = req_len,
			.resp_ie = resp,
			.resp_ie_len = resp_len,
		};

		cfg80211_roamed(sc->ndev, &roam, GFP_KERNEL);
	}
	netif_carrier_on(sc->ndev);
}

static void sc2331_rx_disconnect(struct sc2331 *sc, const u8 *p, unsigned int len)
{
	u16 reason = len >= 2 ? get_unaligned_le16(p) : WLAN_REASON_UNSPECIFIED;

	sc2331_connect_failed(sc);
	if (!xchg(&sc->connected, false))
		return;
	netif_carrier_off(sc->ndev);
	cfg80211_disconnected(sc->ndev, reason, NULL, 0, false, GFP_KERNEL);
}

static void sc2331_rx_event(struct sc2331 *sc, u8 event, const u8 *p,
			    unsigned int len)
{
	switch (event) {
	case SC2331_EVT_CONNECT:
		sc2331_rx_connect(sc, p, len);
		break;
	case SC2331_EVT_DISCONNECT:
		sc2331_rx_disconnect(sc, p, len);
		break;
	case SC2331_EVT_SCAN_DONE:
		sc2331_scan_done(sc, false);
		break;
	case SC2331_EVT_SCAN_FRAME:
		sc2331_rx_scan_frame(sc, p, len);
		break;
	case SC2331_EVT_VERSION:
		if (len > 8)
			dev_info(sc->dev, "firmware %.*s\n", len - 8, p + 8);
		break;
	default:
		dev_dbg(sc->dev, "event %u: %*ph\n", event, min(len, 32u), p);
	}
}

static void sc2331_rx_data(struct sc2331 *sc, const u8 *p, unsigned int len)
{
	struct net_device *ndev = sc->ndev;
	struct sk_buff *skb;

	if (len < ETH_HLEN || !netif_running(ndev))
		return;
	skb = netdev_alloc_skb_ip_align(ndev, len);
	if (!skb) {
		ndev->stats.rx_dropped++;
		return;
	}
	skb_put_data(skb, p, len);
	skb->protocol = eth_type_trans(skb, ndev);
	ndev->stats.rx_packets++;
	ndev->stats.rx_bytes += len;
	netif_rx(skb);
}

static void sc2331_rx_response(struct sc2331 *sc, u8 cmd, const u8 *p,
			       unsigned int len)
{
	spin_lock_bh(&sc->rsp_lock);
	if (sc->rsp_wait && sc->rsp_cmd == cmd) {
		memcpy(sc->rsp, p, min(len, sizeof(sc->rsp)));
		sc->rsp_wait = false;
		complete(&sc->rsp_done);
	}
	spin_unlock_bh(&sc->rsp_lock);
}

static void sc2331_rx_parse(struct sc2331 *sc, const u8 *buf, unsigned int len)
{
	unsigned int pos = SC2331_RX_HDR_LEN;

	while (pos + sizeof(struct sc2331_msg) <= len) {
		const struct sc2331_msg *msg = (const void *)(buf + pos);
		const u8 *p = buf + pos + sizeof(*msg);
		unsigned int msg_len = le16_to_cpu(msg->len);
		u8 type = msg->type & 0x7f;

		if (type == SC2331_MSG_END ||
		    msg_len > len - pos - sizeof(*msg))
			return;

		switch (type) {
		case SC2331_MSG_CMD:
			sc2331_rx_event(sc, msg->subtype, p, msg_len);
			break;
		case SC2331_MSG_RSP:
			sc2331_rx_response(sc, msg->subtype, p, msg_len);
			break;
		case SC2331_MSG_DATA:
			/* the subtype is the offset of the frame */
			if (msg->subtype <= msg_len)
				sc2331_rx_data(sc, p + msg->subtype,
					       msg_len - msg->subtype);
			break;
		}
		pos += sizeof(*msg) + ALIGN(msg_len, 4);
	}
}

static bool sc2331_rx(struct sc2331 *sc)
{
	unsigned long active;
	unsigned int chn;
	bool did = false;
	int len, ret;
	u16 status;

	if (sc2331_chn_status(sc->sdio, &status))
		return false;

	active = status & SC2331_RX_CHNS;
	for_each_set_bit(chn, &active, 16) {
		len = sc2331_chn_len(sc->sdio, chn);
		if (len <= 0)
			continue;
		len = min(len, SC2331_RX_SIZE);
		ret = sc2331_chn_read(sc->sdio, chn, sc->rxbuf, len);
		if (ret) {
			dev_warn_ratelimited(sc->dev, "read of channel %u: %d\n",
					     chn, ret);
			continue;
		}
		did = true;
		if (chn == SC2331_CHN_WLAN_RX0 || chn == SC2331_CHN_WLAN_RX1) {
			sc2331_rx_parse(sc, sc->rxbuf, len);
		} else if (chn == SC2331_CHN_ASSERT) {
			dev_err(sc->dev, "the firmware crashed: %.*s\n",
				min(len, 200), sc->rxbuf);
			WRITE_ONCE(sc->dead, true);
			sc2331_scan_done(sc, true);
			sc2331_rx_disconnect(sc, NULL, 0);
		}
	}
	return did;
}

/* ---- to the chip ---- */

static unsigned int sc2331_msg_size(const struct sk_buff *skb, bool data)
{
	return ALIGN(sizeof(struct sc2331_msg) +
		     (data ? sizeof(struct sc2331_tx_data) : 0) + skb->len, 4);
}

static struct sk_buff *sc2331_dequeue(struct sk_buff_head *q, bool data,
				      unsigned int room)
{
	struct sk_buff *skb;

	spin_lock_bh(&q->lock);
	skb = skb_peek(q);
	if (skb && sc2331_msg_size(skb, data) <= room)
		__skb_unlink(skb, q);
	else
		skb = NULL;
	spin_unlock_bh(&q->lock);
	return skb;
}

static bool sc2331_tx_pending(struct sc2331 *sc)
{
	return !skb_queue_empty_lockless(&sc->cmdq) ||
	       !skb_queue_empty_lockless(&sc->dataq);
}

static bool sc2331_tx(struct sc2331 *sc)
{
	struct sc2331_tx_hdr *hdr = (void *)sc->txbuf;
	unsigned int pos = sizeof(*hdr), num = 0, room, size, chn;
	struct sk_buff *skb;
	u16 status;
	bool data;
	u8 *p;
	int ret;

	BUILD_BUG_ON(sizeof(*hdr) != 64);
	BUILD_BUG_ON(sizeof(struct sc2331_tx_data) != 34);

	if (!sc2331_tx_pending(sc) || sc2331_chn_status(sc->sdio, &status))
		return false;
	for (chn = 0; chn < SC2331_TX_CHNS; chn++)
		if (!(status & BIT(chn)))
			break;
	if (chn == SC2331_TX_CHNS)
		return false;

	memset(sc->txbuf, 0, SC2331_TX_SIZE);
	while (num < SC2331_TX_MSGS) {
		/* the chip does not take a completely full frame */
		room = SC2331_TX_SIZE - 1 - pos;
		data = false;
		skb = sc2331_dequeue(&sc->cmdq, data, room);
		if (!skb && skb_queue_empty_lockless(&sc->cmdq)) {
			data = true;
			skb = sc2331_dequeue(&sc->dataq, data, room);
		}
		if (!skb)
			break;

		p = sc->txbuf + pos;
		hdr->msg[num] = *sc2331_skb_msg(skb);
		memcpy(p, sc2331_skb_msg(skb), sizeof(struct sc2331_msg));
		p += sizeof(struct sc2331_msg);
		if (data) {
			put_unaligned_le32(sc->data_seq++, p);
			p += sizeof(struct sc2331_tx_data);
		}
		memcpy(p, skb->data, skb->len);
		pos += sc2331_msg_size(skb, data);
		num++;
		dev_consume_skb_any(skb);
	}
	if (!num)
		return false;

	hdr->num = num;
	hdr->len = cpu_to_le16(pos);
	hdr->count = cpu_to_le32(sc->tx_count);
	size = ALIGN(pos, SC2331_TX_ALIGN);
	ret = sc2331_chn_write(sc->sdio, chn, sc->txbuf, size);
	if (ret)
		dev_warn_ratelimited(sc->dev, "write to channel %u: %d\n", chn, ret);
	else
		sc->tx_count++;
	return true;
}

/* ---- the thread ---- */

static int sc2331_thread(void *data)
{
	struct sc2331 *sc = data;
	bool did;

	while (!kthread_should_stop()) {
		if (kthread_should_park()) {
			kthread_parkme();
			continue;
		}

		WRITE_ONCE(sc->kick, false);
		did = false;
		if (READ_ONCE(sc->irq_pending) || sc2331_tx_pending(sc)) {
			sc->active = true;
			sc->last_active = jiffies;
		}
		if (sc->active && sc2331_wake(sc->sdio)) {
			dev_warn_ratelimited(sc->dev, "the chip does not wake up\n");
			sc->active = false;
		}
		if (sc->active) {
			WRITE_ONCE(sc->irq_pending, false);
			did = sc2331_rx(sc);
			did |= sc2331_tx(sc);
			if (did)
				sc->last_active = jiffies;
			else if (idle_sleep_ms &&
				 time_after(jiffies, sc->last_active +
					    msecs_to_jiffies(idle_sleep_ms)))
				sc->active = false;
		}

		if (READ_ONCE(sc->txq_stopped) &&
		    skb_queue_len_lockless(&sc->dataq) < SC2331_TXQ_WAKE) {
			WRITE_ONCE(sc->txq_stopped, false);
			netif_wake_queue(sc->ndev);
		}

		if (!did)
			wait_event_interruptible_timeout(sc->wait,
				READ_ONCE(sc->kick) || kthread_should_stop() ||
				kthread_should_park(),
				msecs_to_jiffies(sc->active || sc2331_tx_pending(sc) ?
						 SC2331_POLL_MS : SC2331_ASLEEP_MS));
	}
	return 0;
}

void sc2331_wlan_suspend(struct sc2331 *sc)
{
	kthread_park(sc->task);
}

void sc2331_wlan_resume(struct sc2331 *sc)
{
	/* whatever the chip had to say while its interrupt was off */
	WRITE_ONCE(sc->irq_pending, true);
	kthread_unpark(sc->task);
}

/* ---- network device ---- */

static int sc2331_open(struct net_device *ndev)
{
	struct sc2331 *sc = sc2331_from_ndev(ndev);
	struct sc2331_open open = { .mode = cpu_to_le16(SC2331_MODE_STATION) };
	int ret;

	ether_addr_copy(open.mac, ndev->dev_addr);
	ret = sc2331_query(sc, SC2331_CMD_OPEN, &open, sizeof(open),
			   SC2331_OPEN_MS, NULL);
	if (ret)
		return ret;
	WRITE_ONCE(sc->opened, true);
	netif_carrier_off(ndev);
	netif_start_queue(ndev);
	return 0;
}

static int sc2331_stop(struct net_device *ndev)
{
	struct sc2331 *sc = sc2331_from_ndev(ndev);
	const u8 mode = SC2331_MODE_STATION;

	netif_stop_queue(ndev);
	netif_carrier_off(ndev);
	skb_queue_purge(&sc->dataq);
	sc2331_cmd(sc, SC2331_CMD_CLOSE, &mode, sizeof(mode));
	WRITE_ONCE(sc->opened, false);
	WRITE_ONCE(sc->txq_stopped, false);
	sc->connecting = false;
	sc->connected = false;
	sc2331_scan_done(sc, true);
	return 0;
}

static netdev_tx_t sc2331_start_xmit(struct sk_buff *skb, struct net_device *ndev)
{
	struct sc2331 *sc = sc2331_from_ndev(ndev);

	if (!READ_ONCE(sc->connected) ||
	    sc2331_msg_size(skb, true) >= SC2331_TX_SIZE - sizeof(struct sc2331_tx_hdr)) {
		ndev->stats.tx_dropped++;
		dev_kfree_skb_any(skb);
		return NETDEV_TX_OK;
	}

	ndev->stats.tx_packets++;
	ndev->stats.tx_bytes += skb->len;
	sc2331_set_msg(skb, SC2331_MSG_DATA, 0);
	skb_queue_tail(&sc->dataq, skb);
	if (skb_queue_len_lockless(&sc->dataq) >= SC2331_TXQ_STOP) {
		netif_stop_queue(ndev);
		WRITE_ONCE(sc->txq_stopped, true);
	}
	sc2331_kick(sc);
	return NETDEV_TX_OK;
}

static const struct net_device_ops sc2331_netdev_ops = {
	.ndo_open		= sc2331_open,
	.ndo_stop		= sc2331_stop,
	.ndo_start_xmit		= sc2331_start_xmit,
	.ndo_set_mac_address	= eth_mac_addr,
	.ndo_validate_addr	= eth_validate_addr,
};

/* ---- cfg80211 ---- */

static int sc2331_scan(struct wiphy *wiphy, struct cfg80211_scan_request *req)
{
	/* u8 count and channels, le32 length, SSIDs as u8 length and name */
	u8 buf[1 + SC2331_MAX_CHANNELS + 4 +
	       SC2331_MAX_SSIDS * (1 + IEEE80211_MAX_SSID_LEN)];
	struct sc2331 *sc = wiphy_priv(wiphy);
	unsigned int i, n = 0, ssids = 0;
	u8 ie[2 + 255], *p;
	int ret;

	if (!sc->opened)
		return -ENETDOWN;
	if (READ_ONCE(sc->scan_req))
		return -EBUSY;
	wiphy_delayed_work_cancel(wiphy, &sc->scan_timeout);

	if (req->ie_len && req->ie_len <= 255) {
		ie[0] = SC2331_IE_PROBE_REQ;
		ie[1] = req->ie_len;
		memcpy(ie + 2, req->ie, req->ie_len);
		ret = sc2331_cmd(sc, SC2331_CMD_EXTRA_IE, ie, 2 + req->ie_len);
		if (ret)
			return ret;
	}

	for (i = 0; i < req->n_channels && n < SC2331_MAX_CHANNELS; i++)
		buf[1 + n++] = req->channels[i]->hw_value;
	buf[0] = n;
	p = buf + 1 + n + 4;
	for (i = 0; i < min(req->n_ssids, SC2331_MAX_SSIDS); i++) {
		if (!req->ssids[i].ssid_len)
			continue;
		p[ssids++] = req->ssids[i].ssid_len;
		memcpy(p + ssids, req->ssids[i].ssid, req->ssids[i].ssid_len);
		ssids += req->ssids[i].ssid_len;
	}
	put_unaligned_le32(ssids, buf + 1 + n);

	WRITE_ONCE(sc->scan_req, req);
	ret = sc2331_cmd(sc, SC2331_CMD_SCAN, buf, 1 + n + 4 + ssids);
	/* on success, or if the end of the scan came before a late response */
	if (!ret || !xchg(&sc->scan_req, NULL)) {
		wiphy_delayed_work_queue(wiphy, &sc->scan_timeout,
					 msecs_to_jiffies(SC2331_SCAN_MS));
		return 0;
	}
	return ret;
}

static int sc2331_cipher(u32 suite)
{
	switch (suite) {
	case 0:
		return SC2331_CIPHER_NONE;
	case WLAN_CIPHER_SUITE_TKIP:
		return SC2331_CIPHER_TKIP;
	case WLAN_CIPHER_SUITE_CCMP:
		return SC2331_CIPHER_CCMP;
	default:
		return -EOPNOTSUPP;
	}
}

static int sc2331_akm(u32 suite)
{
	switch (suite) {
	case WLAN_AKM_SUITE_PSK:
		return SC2331_AKM_PSK;
	case WLAN_AKM_SUITE_8021X:
		return SC2331_AKM_8021X;
	default:
		return -EOPNOTSUPP;
	}
}

static int sc2331_connect(struct wiphy *wiphy, struct net_device *ndev,
			  struct cfg80211_connect_params *sme)
{
	struct cfg80211_crypto_settings *crypto = &sme->crypto;
	struct sc2331 *sc = wiphy_priv(wiphy);
	int pairwise = 0, group, akm = 0, ret;
	u8 ssid[2 + IEEE80211_MAX_SSID_LEN];
	const __le16 no_psk = 0;

	if (!sc->opened)
		return -ENETDOWN;
	if (sme->auth_type != NL80211_AUTHTYPE_OPEN_SYSTEM &&
	    sme->auth_type != NL80211_AUTHTYPE_AUTOMATIC)
		return -EOPNOTSUPP;
	if (sme->mfp == NL80211_MFP_REQUIRED)
		return -EOPNOTSUPP;
	group = sc2331_cipher(crypto->cipher_group);
	if (group < 0)
		return group;
	if (crypto->n_ciphers_pairwise) {
		pairwise = sc2331_cipher(crypto->ciphers_pairwise[0]);
		if (pairwise < 0)
			return pairwise;
	}
	if (crypto->n_akm_suites) {
		akm = sc2331_akm(crypto->akm_suites[0]);
		if (akm < 0)
			return akm;
	}

	ret = sc2331_cmd_u32(sc, SC2331_CMD_WPA_VERSION, crypto->wpa_versions);
	if (!ret)
		ret = sc2331_cmd_u32(sc, SC2331_CMD_AUTH_TYPE, SC2331_AUTH_OPEN);
	if (!ret && crypto->n_ciphers_pairwise)
		ret = sc2331_cmd_u32(sc, SC2331_CMD_PAIRWISE_CIPHER, pairwise);
	if (!ret)
		ret = sc2331_cmd_u32(sc, SC2331_CMD_GROUP_CIPHER, group);
	/* once more after the ciphers, as the vendor driver does */
	if (!ret)
		ret = sc2331_cmd_u32(sc, SC2331_CMD_AUTH_TYPE, SC2331_AUTH_OPEN);
	if (!ret && akm)
		ret = sc2331_cmd_u32(sc, SC2331_CMD_AKM_SUITE, akm);
	if (!ret)
		ret = sc2331_cmd(sc, SC2331_CMD_PSK, &no_psk, sizeof(no_psk));
	if (!ret && sme->channel)
		ret = sc2331_cmd_u32(sc, SC2331_CMD_CHANNEL, sme->channel->hw_value);
	if (!ret && sme->bssid) {
		ether_addr_copy(sc->bssid, sme->bssid);
		ret = sc2331_cmd(sc, SC2331_CMD_BSSID, sme->bssid, ETH_ALEN);
	}
	if (ret)
		return ret;

	put_unaligned_le16(sme->ssid_len, ssid);
	memcpy(ssid + 2, sme->ssid, sme->ssid_len);
	sc->connecting = true;
	ret = sc2331_cmd(sc, SC2331_CMD_ESSID, ssid, 2 + sme->ssid_len);
	if (ret)
		sc->connecting = false;
	return ret;
}

static int sc2331_disconnect(struct wiphy *wiphy, struct net_device *ndev,
			     u16 reason)
{
	struct sc2331 *sc = wiphy_priv(wiphy);
	__le16 r = cpu_to_le16(reason);
	bool connected = xchg(&sc->connected, false);
	int ret;

	/* the firmware does not confirm it with an event */
	netif_carrier_off(ndev);
	ret = sc2331_cmd(sc, SC2331_CMD_DISCONNECT, &r, sizeof(r));
	sc2331_connect_failed(sc);
	if (connected)
		cfg80211_disconnected(ndev, reason, NULL, 0, true, GFP_KERNEL);
	return ret;
}

static int sc2331_add_key(struct wiphy *wiphy, struct wireless_dev *wdev,
			  int link_id, u8 index, enum nl80211_key_type type,
			  const u8 *mac, struct key_params *params)
{
	struct sc2331 *sc = wiphy_priv(wiphy);
	int cipher = sc2331_cipher(params->cipher);
	struct sc2331_add_key key = {
		.pairwise = type == NL80211_KEYTYPE_PAIRWISE,
		.index = index,
		.len = params->key_len,
	};
	int ret;

	if (cipher < 0)
		return cipher;
	if (params->key_len > sizeof(key.key))
		return -EINVAL;
	key.cipher = cipher;
	if (mac)
		ether_addr_copy(key.mac, mac);
	if (params->seq)
		memcpy(key.seq, params->seq,
		       min_t(size_t, params->seq_len, sizeof(key.seq)));
	memcpy(key.key, params->key, params->key_len);

	ret = sc2331_cmd(sc, SC2331_CMD_KEY_ADD, &key,
			 offsetof(struct sc2331_add_key, key) + params->key_len);
	memzero_explicit(&key, sizeof(key));
	return ret;
}

static int sc2331_del_key(struct wiphy *wiphy, struct wireless_dev *wdev,
			  int link_id, u8 index, enum nl80211_key_type type,
			  const u8 *mac)
{
	struct sc2331 *sc = wiphy_priv(wiphy);
	struct sc2331_del_key key = { .index = index };

	if (mac)
		ether_addr_copy(key.mac, mac);
	return sc2331_cmd(sc, SC2331_CMD_KEY_DEL, &key, sizeof(key));
}

static int sc2331_set_default_key(struct wiphy *wiphy, struct net_device *ndev,
				  int link_id, u8 index, bool unicast,
				  bool multicast)
{
	return sc2331_cmd_u32(wiphy_priv(wiphy), SC2331_CMD_KEY_SET, index);
}

static int sc2331_get_station(struct wiphy *wiphy, struct wireless_dev *wdev,
			      const u8 *mac, struct station_info *sinfo)
{
	struct sc2331 *sc = wiphy_priv(wiphy);
	struct net_device *ndev = sc->ndev;
	u32 rssi;
	int ret;

	if (!sc->connected || !ether_addr_equal(mac, sc->bssid))
		return -ENOENT;

	ret = sc2331_query(sc, SC2331_CMD_GET_RSSI, NULL, 0, SC2331_CMD_MS, &rssi);
	if (ret)
		return ret;
	sinfo->signal = (s8)rssi;
	sinfo->rx_packets = ndev->stats.rx_packets;
	sinfo->rx_bytes = ndev->stats.rx_bytes;
	sinfo->tx_packets = ndev->stats.tx_packets;
	sinfo->tx_bytes = ndev->stats.tx_bytes;
	sinfo->filled = BIT_ULL(NL80211_STA_INFO_SIGNAL) |
			BIT_ULL(NL80211_STA_INFO_RX_PACKETS) |
			BIT_ULL(NL80211_STA_INFO_RX_BYTES) |
			BIT_ULL(NL80211_STA_INFO_TX_PACKETS) |
			BIT_ULL(NL80211_STA_INFO_TX_BYTES);
	return 0;
}

/*
 * User space marks the access point authorized after the handshake. There is
 * no command for it: the firmware lets data through once it has the keys.
 */
static int sc2331_change_station(struct wiphy *wiphy, struct wireless_dev *wdev,
				 const u8 *mac, struct station_parameters *params)
{
	return 0;
}

static int sc2331_change_virtual_intf(struct wiphy *wiphy, struct net_device *ndev,
				      enum nl80211_iftype type,
				      struct vif_params *params)
{
	return type == NL80211_IFTYPE_STATION ? 0 : -EOPNOTSUPP;
}

static const struct cfg80211_ops sc2331_cfg80211_ops = {
	.scan = sc2331_scan,
	.connect = sc2331_connect,
	.disconnect = sc2331_disconnect,
	.add_key = sc2331_add_key,
	.del_key = sc2331_del_key,
	.set_default_key = sc2331_set_default_key,
	.get_station = sc2331_get_station,
	.change_station = sc2331_change_station,
	.change_virtual_intf = sc2331_change_virtual_intf,
};

#define CHAN2G(_channel, _freq) {		\
	.band = NL80211_BAND_2GHZ,		\
	.center_freq = (_freq),			\
	.hw_value = (_channel),			\
	.max_power = 20,			\
}

static const struct ieee80211_channel sc2331_channels[] = {
	CHAN2G(1, 2412), CHAN2G(2, 2417), CHAN2G(3, 2422), CHAN2G(4, 2427),
	CHAN2G(5, 2432), CHAN2G(6, 2437), CHAN2G(7, 2442), CHAN2G(8, 2447),
	CHAN2G(9, 2452), CHAN2G(10, 2457), CHAN2G(11, 2462), CHAN2G(12, 2467),
	CHAN2G(13, 2472),
};

#define RATE(_bitrate) { .bitrate = (_bitrate) }

static struct ieee80211_rate sc2331_rates[] = {
	RATE(10), RATE(20), RATE(55), RATE(110), RATE(60), RATE(90),
	RATE(120), RATE(180), RATE(240), RATE(360), RATE(480), RATE(540),
};

static const u32 sc2331_ciphers[] = {
	WLAN_CIPHER_SUITE_TKIP,
	WLAN_CIPHER_SUITE_CCMP,
};

static const u32 sc2331_akms[] = {
	WLAN_AKM_SUITE_PSK,
	WLAN_AKM_SUITE_8021X,
};

/* cfg80211 writes to the band and its channels, so each chip has its own */
static int sc2331_init_wiphy(struct sc2331 *sc)
{
	struct ieee80211_supported_band *band;
	struct wiphy *wiphy = sc->wiphy;

	band = devm_kzalloc(sc->dev, sizeof(*band), GFP_KERNEL);
	if (!band)
		return -ENOMEM;
	band->band = NL80211_BAND_2GHZ;
	band->channels = devm_kmemdup(sc->dev, sc2331_channels,
				      sizeof(sc2331_channels), GFP_KERNEL);
	if (!band->channels)
		return -ENOMEM;
	band->n_channels = ARRAY_SIZE(sc2331_channels);
	band->bitrates = sc2331_rates;
	band->n_bitrates = ARRAY_SIZE(sc2331_rates);

	set_wiphy_dev(wiphy, sc->dev);
	wiphy->bands[NL80211_BAND_2GHZ] = band;
	wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION);
	wiphy->signal_type = CFG80211_SIGNAL_TYPE_MBM;
	wiphy->max_scan_ssids = SC2331_MAX_SSIDS;
	wiphy->max_scan_ie_len = 255;
	wiphy->cipher_suites = sc2331_ciphers;
	wiphy->n_cipher_suites = ARRAY_SIZE(sc2331_ciphers);
	wiphy->akm_suites = sc2331_akms;
	wiphy->n_akm_suites = ARRAY_SIZE(sc2331_akms);
	wiphy->flags &= ~WIPHY_FLAG_PS_ON_BY_DEFAULT;
	return 0;
}

struct sc2331 *sc2331_wlan_register(struct sc2331_sdio *sdio)
{
	struct device *dev = &sdio->func->dev;
	struct net_device *ndev;
	struct wiphy *wiphy;
	struct sc2331 *sc;
	int ret;

	wiphy = wiphy_new(&sc2331_cfg80211_ops, sizeof(*sc));
	if (!wiphy)
		return ERR_PTR(-ENOMEM);
	sc = wiphy_priv(wiphy);
	sc->wiphy = wiphy;
	sc->sdio = sdio;
	sc->dev = dev;
	init_waitqueue_head(&sc->wait);
	skb_queue_head_init(&sc->cmdq);
	skb_queue_head_init(&sc->dataq);
	mutex_init(&sc->cmd_lock);
	spin_lock_init(&sc->rsp_lock);
	init_completion(&sc->rsp_done);
	wiphy_delayed_work_init(&sc->scan_timeout, sc2331_scan_timeout);

	/* kmalloc: the SDIO host may do DMA on them */
	sc->txbuf = devm_kmalloc(dev, SC2331_TX_SIZE, GFP_KERNEL);
	sc->rxbuf = devm_kmalloc(dev, SC2331_RX_SIZE, GFP_KERNEL);
	if (!sc->txbuf || !sc->rxbuf) {
		ret = -ENOMEM;
		goto err_wiphy;
	}
	ret = sc2331_init_wiphy(sc);
	if (ret)
		goto err_wiphy;

	ndev = alloc_netdev(sizeof(struct sc2331 *), "wlan%d", NET_NAME_ENUM,
			    ether_setup);
	if (!ndev) {
		ret = -ENOMEM;
		goto err_wiphy;
	}
	*(struct sc2331 **)netdev_priv(ndev) = sc;
	sc->ndev = ndev;
	ndev->netdev_ops = &sc2331_netdev_ops;
	ndev->ieee80211_ptr = &sc->wdev;
	SET_NETDEV_DEV(ndev, dev);
	sc->wdev.wiphy = wiphy;
	sc->wdev.netdev = ndev;
	sc->wdev.iftype = NL80211_IFTYPE_STATION;
	/* the chip has no address of its own */
	if (is_valid_ether_addr(sdio->mac))
		eth_hw_addr_set(ndev, sdio->mac);
	else
		eth_hw_addr_random(ndev);
	netif_carrier_off(ndev);

	/* have the thread wake the chip and read what it said so far */
	sc->irq_pending = true;
	sc->task = kthread_run(sc2331_thread, sc, "sc2331");
	if (IS_ERR(sc->task)) {
		ret = PTR_ERR(sc->task);
		goto err_ndev;
	}
	ret = wiphy_register(wiphy);
	if (ret)
		goto err_thread;
	ret = register_netdev(ndev);
	if (ret)
		goto err_unregister;
	return sc;

err_unregister:
	wiphy_unregister(wiphy);
err_thread:
	kthread_stop(sc->task);
err_ndev:
	free_netdev(ndev);
err_wiphy:
	wiphy_free(wiphy);
	return ERR_PTR(ret);
}

void sc2331_wlan_unregister(struct sc2331 *sc)
{
	unregister_netdev(sc->ndev);
	wiphy_lock(sc->wiphy);
	wiphy_delayed_work_cancel(sc->wiphy, &sc->scan_timeout);
	wiphy_unlock(sc->wiphy);
	wiphy_unregister(sc->wiphy);
	kthread_stop(sc->task);
	skb_queue_purge(&sc->cmdq);
	skb_queue_purge(&sc->dataq);
	free_netdev(sc->ndev);
	wiphy_free(sc->wiphy);
}
