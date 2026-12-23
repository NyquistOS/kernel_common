// SPDX-License-Identifier: GPL-2.0-only
/*
 * MediaTek CONNSYS core: STP, the framing protocol on the BTIF.
 *
 * Every STP packet carries one channel's payload:
 *
 *   byte 0: 0x80 | seq << 3 | ack	seq/ack: 3-bit window counters
 *   byte 1: type << 4 | length >> 8	type: channel (Bluetooth, WMT, ...)
 *   byte 2: length & 0xff
 *   byte 3: sum of bytes 0-2		0 in "mandatory" mode
 *   payload, then CRC-16/ARC of the payload, little endian (0 in
 *   "mandatory" mode)
 *
 * The firmware starts in mandatory mode, which has no sequencing, acks
 * or CRC; the WMT init switches both sides to full mode. Full mode is a
 * go-back-N window of seven packets: every packet acks the last one
 * received in order, header-only packets carry a bare ack, and the sender
 * resends what is not acked after 180 ms, preceded by a resync pattern of
 * four 0x7f bytes. Type 5 packets are firmware assert reports.
 *
 * Power save: after 30 ms without traffic the host asks the firmware to
 * sleep (WMT opcode 3, sleep), then gates the BTIF clock. To send, it
 * pulses the BTIF wakeup line and waits for the firmware's wakeup event;
 * when the firmware has something to send it raises the BGF interrupt and
 * the host answers with a host-awake command.
 *
 * Only what the firmware starts is a wakeup event: its BGF interrupt holds
 * the system awake until the firmware sleeps again. The host's own wakeups
 * (to send, or for a function driver) do not, so that drivers can stop
 * their function from their suspend callbacks. A system suspend with the
 * subsystem powered puts the firmware to sleep first and holds the host's
 * wakeups until the system resumes.
 */

#include <linux/crc16.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/interrupt.h>
#include <linux/pm_wakeup.h>
#include <linux/unaligned.h>

#include "connsys.h"

#define STP_HDR_LEN		4
#define STP_CRC_LEN		2
#define STP_RTX_TIMEOUT_MS	180
#define STP_RTX_LIMIT		10

#define PSM_IDLE_MS		30
/*
 * The firmware answers from its idle loop, which a long operation, such as
 * a function power-on, keeps it from for as long as it lasts.
 */
#define PSM_EVT_TIMEOUT_MS	18500

/* WMT power-save opcode and its subcommands */
#define WMT_OP_PSM		0x03
#define WMT_OP_LTE_COEX		0x16	/* messages for the LTE modem */
#define PSM_SLEEP		0x01
#define PSM_HOST_AWAKE		0x02
#define PSM_WAKEUP		0x03

enum {
	P_SYNC,
	P_TYPE,
	P_LEN,
	P_CSUM,
	P_DATA,
	P_CRC1,
	P_CRC2,
	P_FWMSG,
	P_FWMSG_CRC1,
	P_FWMSG_CRC2,
	P_RESYNC2,
	P_RESYNC3,
	P_RESYNC4,
};

static inline u8 seq_next(u8 seq)
{
	return (seq + 1) % STP_SEQ_MOD;
}

/* Number of packets sent and not acked yet. Called with the lock held. */
static unsigned int stp_inflight(struct connsys_stp *stp)
{
	return (stp->tx_seq - stp->tx_acked - 1 + STP_SEQ_MOD) % STP_SEQ_MOD;
}

static void stp_build_hdr(u8 *hdr, u8 seq, u8 ack, u8 type, u16 len,
			  bool full)
{
	hdr[0] = 0x80 | (seq << 3) | ack;
	hdr[1] = (type << 4) | ((len >> 8) & 0x0f);
	hdr[2] = len & 0xff;
	hdr[3] = full ? (hdr[0] + hdr[1] + hdr[2]) & 0xff : 0;
}

/*
 * Frame a payload in place: the skb gets the header pushed and the CRC
 * put. Its control block keeps the type.
 */
static void stp_frame(struct sk_buff *skb, u8 type, u8 seq, u8 ack,
		      bool full)
{
	u16 len = skb->len;
	u16 crc = full ? crc16(0, skb->data, len) : 0;
	u8 *p;

	p = skb_push(skb, STP_HDR_LEN);
	stp_build_hdr(p, seq, ack, type, len, full);
	p = skb_put(skb, STP_CRC_LEN);
	p[0] = crc & 0xff;
	p[1] = crc >> 8;
}

/* Rewrite the ack of a framed packet before it is resent. */
static void stp_refresh_ack(struct sk_buff *skb, u8 ack)
{
	u8 *hdr = skb->data;

	hdr[0] = (hdr[0] & ~0x07) | ack;
	hdr[3] = (hdr[0] + hdr[1] + hdr[2]) & 0xff;
}

/* Send a header-only ack. Called with the lock held. */
static void stp_send_ack_locked(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;
	u8 hdr[STP_HDR_LEN];

	/* on failure, tx_work sends it when the BTIF has room again */
	stp_build_hdr(hdr, 0, stp->rx_seq, 0, 0, true);
	stp->ack_pending = !!connsys_btif_write(cs, hdr, sizeof(hdr));
}

static bool psm_allows_tx(struct connsys_stp *stp)
{
	return !stp->psm_enabled || stp->psm == PSM_ACT;
}

static void stp_tx_work(struct work_struct *work)
{
	struct connsys_stp *stp = container_of(work, struct connsys_stp,
					       tx_work);
	struct mtk_connsys *cs = container_of(stp, struct mtk_connsys, stp);
	bool sent = false, sent_data = false, wake = false;
	struct sk_buff *skb;
	unsigned long flags;
	u8 type;

	spin_lock_irqsave(&stp->lock, flags);

	if (stp->mode == STP_MODE_OFF)
		goto out;

	if (stp->mode == STP_MODE_MAND) {
		/* on failure, the BTIF kicks us when it has room */
		while ((skb = skb_peek(&stp->txq))) {
			if (connsys_btif_write(cs, skb->data, skb->len))
				break;
			__skb_unlink(skb, &stp->txq);
			kfree_skb(skb);
		}
		goto out;
	}

	/* Full mode: power-save commands go first, whatever the state */
	for (;;) {
		struct sk_buff_head *q;

		if (stp_inflight(stp) >= STP_WINDOW)
			break;
		if (!skb_queue_empty(&stp->psmq)) {
			q = &stp->psmq;
		} else if (!skb_queue_empty(&stp->txq)) {
			if (!psm_allows_tx(stp)) {
				wake = true;
				break;
			}
			q = &stp->txq;
		} else {
			break;
		}

		skb = skb_peek(q);
		type = skb->cb[0];
		if (q == &stp->txq)
			sent_data = true;
		if (skb_headroom(skb) < STP_HDR_LEN ||
		    skb_tailroom(skb) < STP_CRC_LEN) {
			/* checked when queued */
			__skb_unlink(skb, q);
			kfree_skb(skb);
			continue;
		}
		stp_frame(skb, type, stp->tx_seq, stp->rx_seq, true);
		if (connsys_btif_write(cs, skb->data, skb->len)) {
			/* no room now: unframe, the BTIF kicks us later */
			skb_pull(skb, STP_HDR_LEN);
			skb_trim(skb, skb->len - STP_CRC_LEN);
			break;
		}
		__skb_unlink(skb, q);
		stp->inflight[stp->tx_seq] = skb;
		stp->tx_seq = seq_next(stp->tx_seq);
		stp->ack_pending = false;
		sent = true;
	}

	if (stp->ack_pending)
		stp_send_ack_locked(cs);

	if (sent_data)
		connsys_psm_activity(cs);
	if (sent) {
		mod_timer(&stp->rtx_timer,
			  jiffies + msecs_to_jiffies(STP_RTX_TIMEOUT_MS));
	}

out:
	spin_unlock_irqrestore(&stp->lock, flags);

	if (wake)
		queue_work(stp->psm_wq, &stp->psm_wake_work);
}

/* The BTIF has room again. Any context. */
void connsys_stp_kick(struct mtk_connsys *cs)
{
	queue_work(cs->stp.wq, &cs->stp.tx_work);
}

static void stp_rtx_timer(struct timer_list *t)
{
	struct connsys_stp *stp = timer_container_of(stp, t, rtx_timer);

	queue_work(stp->wq, &stp->rtx_work);
}

static void stp_rtx_work(struct work_struct *work)
{
	struct connsys_stp *stp = container_of(work, struct connsys_stp,
					       rtx_work);
	struct mtk_connsys *cs = container_of(stp, struct mtk_connsys, stp);
	static const u8 resync[4] = { 0x7f, 0x7f, 0x7f, 0x7f };
	unsigned long flags;
	bool fail = false;
	u8 seq;

	spin_lock_irqsave(&stp->lock, flags);

	if (stp->mode != STP_MODE_FULL || !stp_inflight(stp))
		goto out;

	if (++stp->retries > STP_RTX_LIMIT) {
		fail = true;
		goto out;
	}

	dev_warn(cs->dev, "STP: no ack, resending %u packet(s) (try %u)\n",
		 stp_inflight(stp), stp->retries);

	if (connsys_btif_write(cs, resync, sizeof(resync)))
		goto rearm;

	for (seq = seq_next(stp->tx_acked); seq != stp->tx_seq;
	     seq = seq_next(seq)) {
		struct sk_buff *skb = stp->inflight[seq];

		stp_refresh_ack(skb, stp->rx_seq);
		if (connsys_btif_write(cs, skb->data, skb->len))
			break;
	}
	stp->ack_pending = false;

rearm:
	mod_timer(&stp->rtx_timer,
		  jiffies + msecs_to_jiffies(STP_RTX_TIMEOUT_MS));
out:
	spin_unlock_irqrestore(&stp->lock, flags);

	if (fail)
		connsys_schedule_reset(cs, "STP: firmware stopped acking");
}

/* Process the ack field of a received full-mode packet. Lock held. */
static void stp_process_ack(struct mtk_connsys *cs, u8 ack)
{
	struct connsys_stp *stp = &cs->stp;
	unsigned int n = stp_inflight(stp);
	unsigned int acked = (ack - stp->tx_acked + STP_SEQ_MOD) % STP_SEQ_MOD;

	/* an ack outside the window is a repeated one */
	if (!acked || acked > n)
		return;

	while (stp->tx_acked != ack) {
		stp->tx_acked = seq_next(stp->tx_acked);
		kfree_skb(stp->inflight[stp->tx_acked]);
		stp->inflight[stp->tx_acked] = NULL;
	}
	stp->retries = 0;

	if (stp_inflight(stp))
		mod_timer(&stp->rtx_timer,
			  jiffies + msecs_to_jiffies(STP_RTX_TIMEOUT_MS));
	else
		timer_delete(&stp->rtx_timer);

	if (!skb_queue_empty(&stp->txq) || !skb_queue_empty(&stp->psmq))
		queue_work(stp->wq, &stp->tx_work);
}

static void stp_flush_locked(struct connsys_stp *stp)
{
	int i;

	__skb_queue_purge(&stp->txq);
	__skb_queue_purge(&stp->psmq);
	for (i = 0; i < STP_SEQ_MOD; i++) {
		kfree_skb(stp->inflight[i]);
		stp->inflight[i] = NULL;
	}
	stp->tx_seq = 0;
	stp->tx_acked = STP_SEQ_MOD - 1;
	stp->rx_seq = STP_SEQ_MOD - 1;
	stp->ack_pending = false;
	stp->retries = 0;
	stp->preset = true;
}

void connsys_stp_set_mode(struct mtk_connsys *cs, enum connsys_stp_mode mode)
{
	struct connsys_stp *stp = &cs->stp;
	unsigned long flags;

	spin_lock_irqsave(&stp->lock, flags);
	stp->mode = mode;
	if (mode != STP_MODE_MAND)
		stp_flush_locked(stp);
	else
		stp->preset = true;
	spin_unlock_irqrestore(&stp->lock, flags);

	if (mode == STP_MODE_OFF) {
		timer_delete_sync(&stp->rtx_timer);
		cancel_work_sync(&stp->rtx_work);
		cancel_work_sync(&stp->tx_work);
		spin_lock_irqsave(&stp->lock, flags);
		stp_flush_locked(stp);
		spin_unlock_irqrestore(&stp->lock, flags);
	}
}

static int stp_queue(struct mtk_connsys *cs, struct sk_buff_head *q, u8 type,
		     struct sk_buff *skb)
{
	struct connsys_stp *stp = &cs->stp;
	unsigned long flags;
	int ret = 0;

	if (!skb->len || skb->len > STP_MAX_PAYLOAD ||
	    skb_headroom(skb) < STP_HDR_LEN ||
	    skb_tailroom(skb) < STP_CRC_LEN) {
		kfree_skb(skb);
		return -EINVAL;
	}

	skb->cb[0] = type;

	spin_lock_irqsave(&stp->lock, flags);
	if (stp->mode == STP_MODE_OFF) {
		ret = -ENODEV;
	} else if (stp->mode == STP_MODE_MAND) {
		stp_frame(skb, type, 0, 0, false);
		__skb_queue_tail(&stp->txq, skb);
		skb = NULL;
	} else {
		__skb_queue_tail(q, skb);
		skb = NULL;
	}
	spin_unlock_irqrestore(&stp->lock, flags);

	if (skb) {
		kfree_skb(skb);
		return ret;
	}

	queue_work(stp->wq, &stp->tx_work);
	return 0;
}

/*
 * Queue a payload for a channel. The skb needs STP_HDR_LEN bytes of
 * headroom and STP_CRC_LEN of tailroom; it is consumed in every case.
 */
int connsys_stp_send(struct mtk_connsys *cs, u8 type, struct sk_buff *skb)
{
	return stp_queue(cs, &cs->stp.txq, type, skb);
}

int connsys_stp_send_psm(struct mtk_connsys *cs, struct sk_buff *skb)
{
	return stp_queue(cs, &cs->stp.psmq, STP_TYPE_WMT, skb);
}

/* Hand a received WMT payload, which may hold several events, on. */
static void stp_deliver_wmt(struct mtk_connsys *cs, const u8 *data,
			    size_t len)
{
	while (len >= 4) {
		size_t evt_len = 4 + get_unaligned_le16(&data[2]);

		if (evt_len > len) {
			dev_err_ratelimited(cs->dev, "WMT: truncated event\n");
			return;
		}
		switch (data[1]) {
		case WMT_OP_PSM:
			connsys_psm_event(cs, data, evt_len);
			break;
		case WMT_OP_LTE_COEX:
			/*
			 * In-device coexistence reports for the LTE modem,
			 * whose link to CONNSYS this kernel does not have.
			 */
			break;
		default:
			connsys_wmt_event(cs, data, evt_len);
			break;
		}
		data += evt_len;
		len -= evt_len;
	}
}

static void stp_deliver(struct mtk_connsys *cs, u8 type, const u8 *data,
			size_t len)
{
	if (type == STP_TYPE_WMT)
		stp_deliver_wmt(cs, data, len);
	else
		connsys_deliver(cs, type, data, len);
}

/* A complete full-mode data packet has been received and checked. */
static void stp_rx_packet(struct mtk_connsys *cs, u8 seq, u8 ack, u8 type,
			  const u8 *data, size_t len)
{
	struct connsys_stp *stp = &cs->stp;
	unsigned long flags;
	bool in_order;

	spin_lock_irqsave(&stp->lock, flags);
	stp_process_ack(cs, ack);
	in_order = seq == seq_next(stp->rx_seq);
	if (in_order)
		stp->rx_seq = seq;
	/* in order or a resent one: ack the last packet received in order */
	stp_send_ack_locked(cs);
	spin_unlock_irqrestore(&stp->lock, flags);

	if (!in_order)
		return;

	if (type != STP_TYPE_WMT || len < 2 || data[1] != WMT_OP_PSM)
		connsys_psm_activity(cs);
	stp_deliver(cs, type, data, len);
}

static void stp_rx_ack_only(struct mtk_connsys *cs, u8 ack)
{
	struct connsys_stp *stp = &cs->stp;
	unsigned long flags;

	spin_lock_irqsave(&stp->lock, flags);
	stp_process_ack(cs, ack);
	spin_unlock_irqrestore(&stp->lock, flags);
}

/*
 * Feed received bytes to the parser. Runs in the BTIF interrupt thread
 * only, so the parser state needs no lock.
 */
void connsys_stp_rx(struct mtk_connsys *cs, const u8 *data, size_t len)
{
	struct connsys_stp *stp = &cs->stp;
	enum connsys_stp_mode mode;
	unsigned long flags;
	size_t n;
	u8 c;

	spin_lock_irqsave(&stp->lock, flags);
	mode = stp->mode;
	if (stp->preset) {
		stp->preset = false;
		stp->junk = 0;
		stp->pstate = P_SYNC;
	}
	spin_unlock_irqrestore(&stp->lock, flags);

	if (mode == STP_MODE_OFF)
		return;

	while (len) {
		c = *data;

		switch (stp->pstate) {
		case P_SYNC:
			if (mode == STP_MODE_FULL && c == 0x7f) {
				stp->pstate = P_RESYNC2;
			} else if ((c & 0xc0) == 0x80 &&
				   (mode == STP_MODE_FULL || c == 0x80)) {
				stp->phdr[0] = c;
				stp->pstate = P_TYPE;
			} else if (c != 0x55) {
				stp->junk++;
			}
			break;
		case P_RESYNC2:
		case P_RESYNC3:
		case P_RESYNC4:
			if (c != 0x7f)
				stp->pstate = P_SYNC;
			else if (stp->pstate == P_RESYNC4)
				stp->pstate = P_SYNC;
			else
				stp->pstate++;
			break;
		case P_TYPE:
			stp->phdr[1] = c;
			stp->ptype = (c >> 4) & 0x7;
			stp->plen = (c & 0x0f) << 8;
			stp->pstate = P_LEN;
			break;
		case P_LEN:
			stp->phdr[2] = c;
			stp->plen |= c;
			if (stp->plen > STP_MAX_PAYLOAD) {
				dev_err_ratelimited(cs->dev, "STP: bad length %u\n",
						    stp->plen);
				stp->pstate = P_SYNC;
				break;
			}
			stp->pstate = P_CSUM;
			break;
		case P_CSUM:
			if (mode == STP_MODE_FULL &&
			    ((stp->phdr[0] + stp->phdr[1] + stp->phdr[2]) &
			     0xff) != c) {
				dev_err_ratelimited(cs->dev,
						    "STP: header checksum error\n");
				stp->pstate = P_SYNC;
				break;
			}
			stp->pcnt = 0;
			if (!stp->plen) {
				/* header only: a bare ack, without CRC */
				if (mode == STP_MODE_FULL)
					stp_rx_ack_only(cs, stp->phdr[0] & 7);
				stp->pstate = P_SYNC;
			} else if (stp->ptype == STP_TYPE_STP ||
				   stp->ptype == STP_TYPE_INFO) {
				stp->pstate = P_FWMSG;
			} else {
				stp->pstate = P_DATA;
			}
			break;
		case P_DATA:
		case P_FWMSG:
			n = min_t(size_t, len, stp->plen - stp->pcnt);
			memcpy(stp->pbuf + stp->pcnt, data, n);
			stp->pcnt += n;
			data += n;
			len -= n;
			if (stp->pcnt == stp->plen)
				stp->pstate = stp->pstate == P_DATA ?
					      P_CRC1 : P_FWMSG_CRC1;
			continue;
		case P_CRC1:
			stp->pcrc = c;
			stp->pstate = P_CRC2;
			break;
		case P_CRC2:
			stp->pcrc |= c << 8;
			stp->pstate = P_SYNC;
			if (mode == STP_MODE_MAND) {
				stp_deliver(cs, stp->ptype, stp->pbuf,
					    stp->plen);
			} else if (crc16(0, stp->pbuf, stp->plen) != stp->pcrc) {
				dev_err_ratelimited(cs->dev,
						    "STP: CRC error, dropped\n");
			} else {
				stp_rx_packet(cs, (stp->phdr[0] >> 3) & 7,
					      stp->phdr[0] & 7, stp->ptype,
					      stp->pbuf, stp->plen);
			}
			break;
		case P_FWMSG_CRC1:
			/* firmware messages: the CRC is not checked */
			stp->pstate = P_FWMSG_CRC2;
			break;
		case P_FWMSG_CRC2:
			stp->pstate = P_SYNC;
			connsys_deliver(cs, stp->ptype, stp->pbuf, stp->plen);
			break;
		}
		data++;
		len--;
	}
}

/* Power save */

static void psm_set_state(struct mtk_connsys *cs, enum connsys_psm_state st)
{
	struct connsys_stp *stp = &cs->stp;
	unsigned long flags;

	spin_lock_irqsave(&stp->lock, flags);
	stp->psm = st;
	spin_unlock_irqrestore(&stp->lock, flags);
	wake_up_all(&stp->psm_wait);
}

/* Traffic seen: push the sleep back. */
void connsys_psm_activity(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;

	if (stp->psm_enabled && stp->psm == PSM_ACT)
		mod_delayed_work(stp->psm_wq, &stp->psm_idle_work,
				 msecs_to_jiffies(PSM_IDLE_MS));
}

void connsys_psm_event(struct mtk_connsys *cs, const u8 *evt, size_t len)
{
	struct connsys_stp *stp = &cs->stp;

	if (len != 6 || evt[0] != 0x02) {
		dev_err(cs->dev, "PSM: malformed event %*ph\n", (int)len, evt);
		return;
	}
	/* status 0 and the subcommand it answers */
	stp->psm_evt_code = evt[4] ? 0 : evt[5];
	complete(&stp->psm_evt);
}

static int psm_send_cmd(struct mtk_connsys *cs, u8 sub)
{
	struct sk_buff *skb;

	skb = alloc_skb(STP_HDR_LEN + 5 + STP_CRC_LEN, GFP_KERNEL);
	if (!skb)
		return -ENOMEM;
	skb_reserve(skb, STP_HDR_LEN);
	skb_put_data(skb, ((u8[]){ 0x01, WMT_OP_PSM, 0x01, 0x00, sub }), 5);

	return connsys_stp_send_psm(cs, skb);
}

static int psm_wait_evt(struct mtk_connsys *cs, u8 sub)
{
	struct connsys_stp *stp = &cs->stp;

	if (!wait_for_completion_timeout(&stp->psm_evt,
					 msecs_to_jiffies(PSM_EVT_TIMEOUT_MS)))
		return -ETIMEDOUT;

	return stp->psm_evt_code == sub ? 0 : -EIO;
}

static bool psm_tx_idle(struct connsys_stp *stp)
{
	unsigned long flags;
	bool idle;

	spin_lock_irqsave(&stp->lock, flags);
	idle = skb_queue_empty(&stp->txq) && skb_queue_empty(&stp->psmq) &&
	       !stp_inflight(stp) && !stp->ack_pending;
	spin_unlock_irqrestore(&stp->lock, flags);

	return idle;
}

static bool psm_tx_pending(struct connsys_stp *stp)
{
	unsigned long flags;
	bool pending;

	spin_lock_irqsave(&stp->lock, flags);
	pending = !skb_queue_empty(&stp->txq);
	spin_unlock_irqrestore(&stp->lock, flags);

	return pending;
}

static void psm_bgf_disable(struct mtk_connsys *cs)
{
	if (test_and_clear_bit(PSM_BGF_ENABLED, &cs->stp.psm_flags))
		disable_irq(cs->bgf_irq);
}

static void psm_enter_inact(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;

	connsys_btif_clk_off(cs);
	psm_set_state(cs, PSM_INACT);
	if (!test_and_set_bit(PSM_BGF_ENABLED, &stp->psm_flags))
		enable_irq(cs->bgf_irq);
	pm_relax(cs->dev);
}

/*
 * Put the firmware to sleep. Called with psm_lock held, awake (PSM_ACT).
 * Returns 0 once it sleeps; -EBUSY if traffic keeps it awake, in which case
 * it is awake or being woken again; another error if it did not answer, in
 * which case a reset is scheduled.
 */
static int psm_sleep(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;
	bool busy;
	int ret;

	if (!psm_tx_idle(stp)) {
		connsys_psm_activity(cs);
		return -EBUSY;
	}

	reinit_completion(&stp->psm_evt);
	psm_set_state(cs, PSM_ACT_INACT);
	ret = psm_send_cmd(cs, PSM_SLEEP);
	if (!ret)
		ret = psm_wait_evt(cs, PSM_SLEEP);
	if (ret == -EIO) {
		/* the firmware refused: stay awake */
		psm_set_state(cs, PSM_ACT);
		connsys_psm_activity(cs);
		queue_work(stp->wq, &stp->tx_work);
		return -EBUSY;
	}
	if (ret) {
		dev_err(cs->dev, "PSM: no answer to sleep (%d)\n", ret);
		connsys_btif_dump(cs);
		psm_set_state(cs, PSM_ACT);
		connsys_schedule_reset(cs, "PSM: sleep timed out");
		return ret;
	}

	/* the ack of the sleep event has to leave before the clock stops */
	busy = connsys_btif_drain(cs, 100) || !psm_tx_idle(stp);
	psm_enter_inact(cs);
	if (busy || psm_tx_pending(stp)) {
		/* data came in meanwhile: wake the firmware right away */
		stp->psm_wake_req = true;
		queue_work(stp->psm_wq, &stp->psm_wake_work);
		return -EBUSY;
	}

	return 0;
}

static void psm_idle_work(struct work_struct *work)
{
	struct connsys_stp *stp = container_of(to_delayed_work(work),
					       struct connsys_stp,
					       psm_idle_work);
	struct mtk_connsys *cs = container_of(stp, struct mtk_connsys, stp);

	mutex_lock(&stp->psm_lock);
	if (stp->psm_enabled && stp->psm == PSM_ACT)
		psm_sleep(cs);
	mutex_unlock(&stp->psm_lock);
}

static int psm_do_wakeup(struct mtk_connsys *cs, bool host_awake)
{
	struct connsys_stp *stp = &cs->stp;
	u8 sub = host_awake ? PSM_HOST_AWAKE : PSM_WAKEUP;
	int ret;

	/* the firmware's own wakeup holds the system until it sleeps again */
	if (host_awake)
		pm_stay_awake(cs->dev);
	psm_bgf_disable(cs);

	psm_set_state(cs, PSM_INACT_ACT);
	ret = connsys_btif_clk_on(cs);
	if (ret)
		return ret;

	reinit_completion(&stp->psm_evt);
	if (host_awake) {
		ret = psm_send_cmd(cs, PSM_HOST_AWAKE);
	} else {
		connsys_btif_raise_wakeup(cs);
		ret = 0;
	}
	if (!ret)
		ret = psm_wait_evt(cs, sub);
	if (ret)
		return ret;

	psm_set_state(cs, PSM_ACT);
	queue_work(stp->wq, &stp->tx_work);
	connsys_psm_activity(cs);

	return 0;
}

static void psm_wake_work(struct work_struct *work)
{
	struct connsys_stp *stp = container_of(work, struct connsys_stp,
					       psm_wake_work);
	struct mtk_connsys *cs = container_of(stp, struct mtk_connsys, stp);
	bool host_awake;
	int ret;

	mutex_lock(&stp->psm_lock);

	/* the requests wait for connsys_psm_resume() */
	if (stp->psm_suspended)
		goto out;

	host_awake = stp->psm_host_awake_req;
	stp->psm_host_awake_req = false;
	stp->psm_wake_req = false;

	if (!stp->psm_enabled || stp->psm != PSM_INACT)
		goto out;

	ret = psm_do_wakeup(cs, host_awake);
	if (ret) {
		dev_err(cs->dev, "PSM: %s failed (%d)\n",
			host_awake ? "host awake" : "wakeup", ret);
		connsys_btif_dump(cs);
		connsys_schedule_reset(cs, "PSM: wakeup failed");
	}
out:
	mutex_unlock(&stp->psm_lock);
}

/* BGF interrupt: the firmware has something to send while asleep. */
static irqreturn_t psm_bgf_irq(int irq, void *data)
{
	struct mtk_connsys *cs = data;
	struct connsys_stp *stp = &cs->stp;

	if (test_and_clear_bit(PSM_BGF_ENABLED, &stp->psm_flags))
		disable_irq_nosync(irq);
	stp->psm_host_awake_req = true;
	pm_wakeup_event(cs->dev, 0);
	queue_work(stp->psm_wq, &stp->psm_wake_work);

	return IRQ_HANDLED;
}

void connsys_psm_enable(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;

	mutex_lock(&stp->psm_lock);
	psm_set_state(cs, PSM_ACT);
	stp->psm_enabled = true;
	connsys_psm_activity(cs);
	mutex_unlock(&stp->psm_lock);
}

/* Wake the firmware if needed and keep it awake. */
void connsys_psm_disable(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;
	int ret;

	cancel_delayed_work_sync(&stp->psm_idle_work);

	mutex_lock(&stp->psm_lock);
	if (stp->psm_enabled && stp->psm == PSM_INACT) {
		ret = psm_do_wakeup(cs, stp->psm_host_awake_req);
		if (ret)
			dev_err(cs->dev, "PSM: wakeup failed (%d)\n", ret);
	}
	stp->psm_enabled = false;
	stp->psm_wake_req = false;
	stp->psm_host_awake_req = false;
	psm_bgf_disable(cs);
	psm_set_state(cs, PSM_ACT);
	mutex_unlock(&stp->psm_lock);

	cancel_delayed_work_sync(&stp->psm_idle_work);
	cancel_work_sync(&stp->psm_wake_work);
}

/*
 * The subsystem is about to lose power: stop power save without waking the
 * firmware, which needs no notice.
 */
void connsys_psm_stop(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;

	cancel_delayed_work_sync(&stp->psm_idle_work);

	mutex_lock(&stp->psm_lock);
	stp->psm_enabled = false;
	stp->psm_suspended = false;
	stp->psm_wake_req = false;
	stp->psm_host_awake_req = false;
	psm_bgf_disable(cs);
	psm_set_state(cs, PSM_ACT);
	mutex_unlock(&stp->psm_lock);

	cancel_delayed_work_sync(&stp->psm_idle_work);
	cancel_work_sync(&stp->psm_wake_work);
	pm_relax(cs->dev);
}

/*
 * System suspend, the subsystem powered: put the firmware to sleep and hold
 * the host's wakeups until connsys_psm_resume(). -EBUSY while traffic or an
 * awake reference keeps it awake.
 */
int connsys_psm_suspend(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;
	int ret = 0;

	cancel_delayed_work_sync(&stp->psm_idle_work);

	mutex_lock(&stp->psm_lock);
	if (!stp->psm_enabled)
		ret = -EBUSY;
	else if (stp->psm == PSM_ACT)
		ret = psm_sleep(cs);
	if (!ret && (stp->psm != PSM_INACT || stp->psm_wake_req ||
		     stp->psm_host_awake_req || psm_tx_pending(stp)))
		ret = -EBUSY;
	if (!ret)
		stp->psm_suspended = true;
	else if (stp->psm_enabled && stp->psm == PSM_ACT)
		connsys_psm_activity(cs);
	mutex_unlock(&stp->psm_lock);

	return ret;
}

/* Release what connsys_psm_suspend() held. */
void connsys_psm_resume(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;

	mutex_lock(&stp->psm_lock);
	stp->psm_suspended = false;
	if (stp->psm_wake_req || stp->psm_host_awake_req ||
	    psm_tx_pending(stp))
		queue_work(stp->psm_wq, &stp->psm_wake_work);
	mutex_unlock(&stp->psm_lock);
}

int connsys_stp_init(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;
	struct device *dev = cs->dev;
	int ret;

	spin_lock_init(&stp->lock);
	skb_queue_head_init(&stp->txq);
	skb_queue_head_init(&stp->psmq);
	timer_setup(&stp->rtx_timer, stp_rtx_timer, 0);
	INIT_WORK(&stp->tx_work, stp_tx_work);
	INIT_WORK(&stp->rtx_work, stp_rtx_work);
	mutex_init(&stp->psm_lock);
	INIT_DELAYED_WORK(&stp->psm_idle_work, psm_idle_work);
	INIT_WORK(&stp->psm_wake_work, psm_wake_work);
	init_waitqueue_head(&stp->psm_wait);
	init_completion(&stp->psm_evt);
	stp->mode = STP_MODE_OFF;
	stp->psm = PSM_ACT;
	stp_flush_locked(stp);

	stp->pbuf = devm_kmalloc(dev, STP_MAX_PAYLOAD, GFP_KERNEL);
	if (!stp->pbuf)
		return -ENOMEM;

	stp->wq = alloc_ordered_workqueue("connsys-stp",
					  WQ_HIGHPRI | WQ_MEM_RECLAIM);
	if (!stp->wq)
		return -ENOMEM;

	stp->psm_wq = alloc_ordered_workqueue("connsys-psm", WQ_HIGHPRI);
	if (!stp->psm_wq) {
		destroy_workqueue(stp->wq);
		return -ENOMEM;
	}

	ret = devm_request_irq(dev, cs->bgf_irq, psm_bgf_irq, IRQF_NO_AUTOEN,
			       "connsys-bgf", cs);
	if (ret) {
		destroy_workqueue(stp->psm_wq);
		destroy_workqueue(stp->wq);
		return ret;
	}

	return 0;
}

void connsys_stp_exit(struct mtk_connsys *cs)
{
	struct connsys_stp *stp = &cs->stp;

	connsys_stp_set_mode(cs, STP_MODE_OFF);
	destroy_workqueue(stp->psm_wq);
	destroy_workqueue(stp->wq);
}
