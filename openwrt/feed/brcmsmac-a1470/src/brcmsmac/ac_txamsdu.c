// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: A-MSDUs formed by the driver when it takes the frames out
 * of mac80211 (ac_amsdu_drv, fixed at the registration, default 0).
 *
 * Measured on the "25e" in pass 16: the deeper the ring, the emptier the
 * queue of mac80211, so the fewer A-MSDUs mac80211 forms (it only joins a
 * packet to the tail of a queue that still holds one, when the packet is
 * queued): twice as many frames, each half as long. Here the driver forms
 * the A-MSDU itself, as the original driver does (clean-room spec 38 §3.10): from
 * consecutive MSDUs of one queue of mac80211 (one peer, one TID), and it
 * keeps an A-MSDU open while its ring holds enough frames in flight
 * (§3.10 point 7: the original aggregates only while frames to the peer
 * are in flight), so that a deep ring no longer undoes it.
 *
 * Form chosen: a copy. The first MSDU's buffer becomes the A-MSDU (802.11
 * header moved 14 bytes forward, subframe header put behind it, bit 7 of
 * the QoS control, address 3 = BSSID as the norm wants); each MSDU joined
 * is copied behind it, with its padding and subframe header; the buffer is
 * grown once, for the expected size. The MSDUs joined stay whole, untouched
 * (mac80211 reads their addresses at the status for its airtime and its
 * station), chained on skb->next of the first one, and are given back with
 * its status (ac_xmit.c). Why not one descriptor per subframe: each MSDU
 * from mac80211 is an 802.11 frame with its own header and CCMP header,
 * which would have to be overwritten and put back; the padding would need
 * bytes of the buffer before it; each segment is one more mapping and
 * cache operation on this SoC (passes 10 to 15); one descriptor per MPDU
 * keeps the depth, the thresholds and the status walk unchanged. mac80211's
 * own A-MSDU (ac_amsdu_tx) is made linear, i.e. copied, too.
 *
 * J9 pass 17b: the copy cost the round of the push two passes over the
 * bytes (the first buffer grown, each MSDU copied behind it: 3.7 and 2.4 %
 * of the samples of the profiles of pass 17). Now nothing is copied when
 * the MSDUs are joined; at the post (brcms_ac_adrv_shape), an A-MSDU of up
 * to ac_amsdu_drv_zc subframes goes on one DMA descriptor per subframe
 * (clean-room spec 39 §3.8 point 1): the first buffer as above, and in the buffer of
 * each MSDU joined the padding and the subframe header written over the
 * end of its own headers, whose bytes are kept in its headroom and put
 * back when the ring gives the frame back, before the status (so the
 * reasons above against it no longer hold: the headers are put back, the
 * padding lies in the headers, and the cards are DMA-coherent on the
 * "25e", so a segment costs no cache operation). Above that count, or for
 * an MSDU whose headers cannot carry it, the copy of pass 17, grown once
 * to the exact size.
 *
 * Sequence numbers. mac80211 numbers each QoS data frame when it leaves its
 * queue (ieee80211_tx_dequeue). An MSDU joined to an A-MSDU is never sent:
 * its number would be a hole in the window of the peer. The driver counts
 * the numbers it absorbed, per peer and TID, and every QoS data frame to
 * that peer and TID leaves with number - skip (any path: brcms_ac_sn_fix);
 * the start of a session (ADDBA request) is moved the same way
 * (ac_ampdu.c). A block ack request is built by mac80211 from the header of
 * the frame given back, which carries the number sent. Never touched while
 * ac_amsdu_drv is 0.
 *
 * Where: in the rounds of the driver's push (ac_tx_push 1, 2), or, with the
 * handler of mac80211 (ac_tx_push=0), in .tx while brcms_ac_wake_tx_queue
 * runs that handler under push.lock (the end of its loop is known when it
 * returns). The status path asks for the close of an A-MSDU whose ring
 * went low through the BH work of the push (ac_txpush.c).
 *
 * Keys: CCMP by the core only (clean-room spec 24): the CCMP header of the first MSDU
 * is kept (its packet number is the lowest; the numbers of the MSDUs joined
 * are skipped, which the norm allows); the core computes the MIC over the
 * whole A-MSDU, as for the A-MSDUs of mac80211 (C3 of clean-room spec 38 met on the
 * borne with ac_amsdu_tx=1). An MSDU whose key mac80211 handles itself is
 * never joined.
 */

#include <linux/etherdevice.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/skbuff.h>
#include <linux/workqueue.h>
#include <net/mac80211.h>

#include "ac.h"
#include "ac_txpushx.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static uint ac_amsdu_drv;
module_param(ac_amsdu_drv, uint, 0444);
MODULE_PARM_DESC(ac_amsdu_drv,
		 "AC cores: A-MSDUs formed by the driver at the dequeue (any ac_tx_push): 0 = off (default), 1 = bounds of the original driver (2 subframes, 3835 bytes, VHT rate), 2 = ac_amsdu_drv_n subframes and ac_amsdu_drv_len bytes, HT or VHT rate");

static uint ac_amsdu_drv_n = 4;
module_param(ac_amsdu_drv_n, uint, 0644);
MODULE_PARM_DESC(ac_amsdu_drv_n,
		 "AC cores, ac_amsdu_drv=2: subframes per A-MSDU, 2 to 16 (default 4)");

static uint ac_amsdu_drv_len = 7935;
module_param(ac_amsdu_drv_len, uint, 0644);
MODULE_PARM_DESC(ac_amsdu_drv_len,
		 "AC cores, ac_amsdu_drv=2: A-MSDU bytes, 1000 to 11398 (default 7935), within the bounds of the peer");

/*
 * J9 pass 17b: -1 (default) = automatic, the open A-MSDU waits only while
 * its ring holds at least one aggregate ahead (average size of the last
 * aggregates of the FIFO), so that the next aggregate never waits for it.
 */
static int ac_amsdu_drv_hold = -1;
module_param(ac_amsdu_drv_hold, int, 0644);
MODULE_PARM_DESC(ac_amsdu_drv_hold,
		 "AC cores, ac_amsdu_drv: an open A-MSDU waits for the next MSDU while its ring holds at least this many frames (-1 = one aggregate, the average of the last ones: default; 0 = never waits past a round)");

/*
 * J9 pass 17b: form of the A-MSDU at the post. Up to this many subframes,
 * one DMA descriptor per subframe, the MSDUs left in their buffers (no
 * copy); above, or 0 or 1, the MSDUs are copied behind the first one (the
 * form of pass 17).
 */
static uint ac_amsdu_drv_zc = 2;
module_param(ac_amsdu_drv_zc, uint, 0644);
MODULE_PARM_DESC(ac_amsdu_drv_zc,
		 "AC cores, ac_amsdu_drv: A-MSDUs of up to this many subframes posted without copy, one descriptor per subframe (default 2; 0 or 1 = always copied; at most 16)");

static uint ac_amsdu_drv_us = 2000;
module_param(ac_amsdu_drv_us, uint, 0644);
MODULE_PARM_DESC(ac_amsdu_drv_us,
		 "AC cores, ac_amsdu_drv: longest wait of an open A-MSDU, us (default 2000)");

/* Bounds of the original driver on this core (clean-room spec 38 §1.4 R5, R6) */
#define AC_ADRV_N		2
#define AC_ADRV_LEN		3835
#define AC_ADRV_LEN_MIN		1000
#define AC_ADRV_LEN_MAX		11398
#define AC_ADRV_PKT_MIN		143	/* §3.10 point 5 */
#define AC_ADRV_HT_BA_MAX	4065	/* HT preamble in a BA session (mac80211.h) */

/* threshold of the hold for FIFO f, in frames of its ring */
static unsigned int ac_adrv_hold(struct brcms_ac *ac, int f)
{
	return brcms_ac_txpx_hold_thr(READ_ONCE(ac_amsdu_drv_hold),
				      READ_ONCE(ac->txq[f].agg16));
}

/* 802.11 header plus CCMP header of an MSDU of the driver's A-MSDUs */
static u32 ac_adrv_hl(const u8 *p)
{
	const struct ieee80211_hdr *wh = (const void *)p;

	return ieee80211_hdrlen(wh->frame_control) +
	       (ieee80211_has_protected(wh->frame_control) ?
		IEEE80211_CCMP_HDR_LEN : 0);
}

static u32 ac_adrv_max_us(void)
{
	return READ_ONCE(ac_amsdu_drv_us);
}

/* Before ieee80211_register_hw, after brcms_ac_push_register */
void brcms_ac_adrv_register(struct brcms_ac *ac)
{
	struct brcms_ac_adrv *d = &ac->adrv;

	memset(d, 0, sizeof(*d));
	d->mode = min_t(uint, ac_amsdu_drv, 2);
	ac->atx.on = ac->atx.mode || d->mode;
	brcms_ac_adrv_reset(ac);
	if (d->mode)
		ac_info(ac, "J9-P17: A-MSDUs formed by the driver, mode %u (%s), %s; held open while the ring holds %d frames (-1: one aggregate), %u us at most; sequence numbers of the joined MSDUs absorbed per peer and TID; J9-P17b: up to %u subframes posted without copy, one descriptor each (ac_amsdu_drv_zc), copied above\n",
			d->mode,
			d->mode == 1 ? "2 subframes, 3835 bytes, VHT rate" :
			"ac_amsdu_drv_n subframes, ac_amsdu_drv_len bytes",
			ac->push.mode ? "in the rounds of the driver's push" :
			"inside the handler of mac80211 (ac_tx_push=0)",
			READ_ONCE(ac_amsdu_drv_hold), ac_adrv_max_us(),
			min_t(uint, READ_ONCE(ac_amsdu_drv_zc), AC_TXPX_ZC_SEG_MAX));
}

/* posts deferred to the end of a round only with the driver's push */
static bool ac_adrv_defer(struct brcms_ac *ac)
{
	return ac->push.mode != 0;
}

void brcms_ac_adrv_reset(struct brcms_ac *ac)
{
	memset(&ac->adrv.c, 0, sizeof(ac->adrv.c));
	ac->adrv.c.t0 = ktime_get_ns();
}

/* ---------------------------------------------------------------------- */
/* Sequence numbers                                                        */
/* ---------------------------------------------------------------------- */

/*
 * The number a QoS data frame to one peer leaves with: number of mac80211
 * minus the numbers absorbed for its TID. Once per frame: in the round for
 * the frames it takes (before any later MSDU is joined), in the post for
 * any other.
 */
void brcms_ac_sn_fix(struct brcms_ac *ac, struct ieee80211_sta *sta,
		     struct sk_buff *skb)
{
	struct ieee80211_hdr *wh = (void *)skb->data;
	struct brcms_ac_sta *s;
	u16 skip;
	u8 tid;

	if (!ac->adrv.mode || !sta || skb->len < 26 ||
	    !ieee80211_is_data_qos(wh->frame_control) ||
	    ieee80211_is_qos_nullfunc(wh->frame_control) ||
	    is_multicast_ether_addr(wh->addr1))
		return;
	tid = ieee80211_get_tid(wh);
	if (tid >= 8)
		return;
	s = (void *)sta->drv_priv;
	skip = READ_ONCE(s->sn_skip[tid]);
	if (!skip)
		return;
	wh->seq_ctrl = cpu_to_le16(brcms_ac_txpx_sn_sub(le16_to_cpu(wh->seq_ctrl),
							 skip));
	ac->adrv.c.sn_rewritten++;
}

/* ---------------------------------------------------------------------- */
/* Which MSDU may join, and the bounds                                     */
/* ---------------------------------------------------------------------- */

/*
 * An MSDU of txq that may be part of an A-MSDU (clean-room spec 38 §3.10): QoS data of
 * a session whose peer accepts A-MSDUs in its aggregates, no fragment, no
 * A-MSDU already, an HT or VHT main rate (VHT in mode 1), clear or CCMP by
 * the core. hl: 802.11 header plus CCMP header; msdu: what follows.
 */
static bool ac_adrv_ok(struct brcms_ac *ac, struct ieee80211_txq *txq,
		       struct sk_buff *skb, u16 *hl, u32 *msdu)
{
	struct brcms_ac_adrv_cnt *c = &ac->adrv.c;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *wh = (void *)skb->data;
	const struct ieee80211_tx_rate *r0 = &info->control.rates[0];
	struct brcms_ac_sta *s;
	__le16 fc;
	int k;
	u16 l;

	if (!txq->sta || txq->tid >= 8 || skb_is_nonlinear(skb) ||
	    skb->len < 26 + 8) {
		c->other++;
		return false;
	}
	fc = wh->frame_control;
	if (!ieee80211_is_data_qos(fc) || ieee80211_is_qos_nullfunc(fc) ||
	    (ieee80211_has_tods(fc) && ieee80211_has_fromds(fc)) ||
	    is_multicast_ether_addr(wh->addr1) ||
	    ieee80211_has_morefrags(fc) ||
	    (le16_to_cpu(wh->seq_ctrl) & IEEE80211_SCTL_FRAG) ||
	    (*ieee80211_get_qos_ctl(wh) & IEEE80211_QOS_CTL_A_MSDU_PRESENT) ||
	    (info->flags & (IEEE80211_TX_CTL_NO_ACK |
			    IEEE80211_TX_CTL_RATE_CTRL_PROBE |
			    IEEE80211_TX_CTL_REQ_TX_STATUS |
			    IEEE80211_TX_CTL_INJECTED |
			    IEEE80211_TX_CTL_SEND_AFTER_DTIM)) ||
	    (info->control.flags & IEEE80211_TX_CTRL_PORT_CTRL_PROTO)) {
		c->other++;
		return false;
	}
	s = (void *)txq->sta->drv_priv;
	if (!(info->flags & IEEE80211_TX_CTL_AMPDU) ||
	    !(READ_ONCE(s->tid_on) & BIT(txq->tid))) {
		c->not_sess++;
		return false;
	}
	if (!(READ_ONCE(s->amsdu_ok) & BIT(txq->tid))) {
		c->not_amsdu_ok++;
		return false;
	}
	if (READ_ONCE(s->asleep)) {
		c->other++;
		return false;
	}
	if (ac->adrv.mode == 1 ? !(r0->flags & IEEE80211_TX_RC_VHT_MCS) :
	    !(r0->flags & (IEEE80211_TX_RC_MCS | IEEE80211_TX_RC_VHT_MCS))) {
		c->not_vht++;
		return false;
	}
	l = ieee80211_hdrlen(fc);
	if (ieee80211_has_protected(fc)) {
		/* only a key held by the core: the frame has no MIC yet */
		k = brcms_ac_key_tx_slot(ac, info);
		if (k < 0 || k >= AC_KEY_NSLOT) {
			c->prot++;
			return false;
		}
		l += IEEE80211_CCMP_HDR_LEN;
	}
	if (skb->len < l + 8) {		/* LLC/SNAP and type at least */
		c->other++;
		return false;
	}
	/* the packet was the MSDU minus LLC/SNAP plus the Ethernet header */
	if (ac->adrv.mode == 1 && skb->len - l + 6 < AC_ADRV_PKT_MIN) {
		c->small++;
		return false;
	}
	*hl = l;
	*msdu = skb->len - l;
	return true;
}

/*
 * Subframes and bytes of an A-MSDU opened by head (clean-room spec 38 §3.10 point 6),
 * within the peer: maximum A-MSDU length (and that rate control and the TID
 * allow), 4 065 bytes with an HT rate in a session (mac80211.h), and the
 * whole MPDU (headers, MIC, FCS) within the same length.
 */
static void ac_adrv_bounds(struct brcms_ac *ac, struct ieee80211_txq *txq,
			   struct sk_buff *head, u16 hl, u32 *maxn, u32 *lim)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(head);
	struct ieee80211_sta *sta = txq->sta;
	const struct ieee80211_sta_aggregates *a = sta->cur;
	bool prot = ieee80211_has_protected(((struct ieee80211_hdr *)head->data)->frame_control);
	u32 n, l, peer, over;

	if (ac->adrv.mode == 1) {
		n = AC_ADRV_N;
		l = AC_ADRV_LEN;
	} else {
		n = clamp_t(uint, READ_ONCE(ac_amsdu_drv_n), 2, 16);
		l = clamp_t(uint, READ_ONCE(ac_amsdu_drv_len), AC_ADRV_LEN_MIN,
			    AC_ADRV_LEN_MAX);
	}
	if (sta->max_amsdu_subframes)
		n = min_t(u32, n, sta->max_amsdu_subframes);
	peer = a ? a->max_amsdu_len : 0;
	if (a && a->max_rc_amsdu_len)
		peer = min_t(u32, peer, a->max_rc_amsdu_len);
	if (a && txq->tid < IEEE80211_NUM_TIDS && a->max_tid_amsdu_len[txq->tid])
		peer = min_t(u32, peer, a->max_tid_amsdu_len[txq->tid]);
	if (!(info->control.rates[0].flags & IEEE80211_TX_RC_VHT_MCS))
		peer = min_t(u32, peer, AC_ADRV_HT_BA_MAX);
	l = min(l, peer);
	/* mode 1: Apple's "smallest of R6 and the peer, less 14" */
	if (ac->adrv.mode == 1)
		l = l > ETH_HLEN ? l - ETH_HLEN : 0;
	over = hl + (prot ? IEEE80211_CCMP_MIC_LEN : 0) + FCS_LEN;
	if (peer > over)
		l = min(l, peer - over);
	else
		l = 0;
	*maxn = n;
	*lim = l;
}

/* ---------------------------------------------------------------------- */
/* Open, join, close                                                        */
/* ---------------------------------------------------------------------- */

static void ac_adrv_open(struct brcms_ac *ac, int fifo,
			 struct ieee80211_txq *txq, struct sk_buff *skb,
			 u16 hl, u32 msdu)
{
	struct brcms_ac_adrv_open *o = &ac->adrv.o[fifo];

	skb->next = NULL;
	o->head = skb;
	o->last = skb;
	o->txq = txq;
	o->key = IEEE80211_SKB_CB(skb)->control.hw_key;
	o->tid = txq->tid;
	o->conv = false;
	o->hl = hl;
	o->n = 1;
	o->len = AC_TXPX_SUBHDR + msdu;		/* once it is an A-MSDU */
	ac_adrv_bounds(ac, txq, skb, hl, &o->maxn, &o->lim);
	WRITE_ONCE(o->t, (u32)ktime_get_ns());
	set_bit(fifo, &ac->adrv.open_mask);
	ac->adrv.c.opened++;
}

/*
 * The first MSDU turned into an A-MSDU of one subframe. The 802.11 and CCMP
 * headers move 14 bytes forward; the destination and source addresses go
 * into the subframe header; bit 7 of the QoS control is set; address 3
 * becomes the BSSID (802.11-2016, table 9-26: address 2 from the DS,
 * address 1 to it). J9 pass 17b: only the headers are written, so the
 * buffer is replaced only when its headroom is short or its header shared
 * (counted); the MSDUs joined are not copied here (brcms_ac_adrv_shape).
 */
static bool ac_adrv_convert(struct brcms_ac *ac, struct brcms_ac_adrv_open *o)
{
	struct sk_buff *h = o->head;
	struct ieee80211_hdr *wh = (void *)h->data;
	unsigned int room = AC_TX_HDR_ROOM + AC_TXPX_SUBHDR;
	u32 msdu = h->len - o->hl;
	int nh = 0;
	u8 da[ETH_ALEN], sa[ETH_ALEN];
	__le16 fc = wh->frame_control;

	if (skb_headroom(h) < room)
		nh = room - skb_headroom(h);
	if (nh || skb_header_cloned(h)) {
		if (pskb_expand_head(h, nh, 0, GFP_ATOMIC)) {
			ac->adrv.c.no_mem++;
			return false;
		}
		ac->adrv.c.head_grow++;
	}
	wh = (void *)h->data;
	ether_addr_copy(da, ieee80211_get_DA(wh));
	ether_addr_copy(sa, ieee80211_get_SA(wh));
	skb_push(h, AC_TXPX_SUBHDR);
	memmove(h->data, h->data + AC_TXPX_SUBHDR, o->hl);
	wh = (void *)h->data;
	brcms_ac_txpx_amsdu_put_hdr(h->data + o->hl, 0, da, sa, msdu);
	*ieee80211_get_qos_ctl(wh) |= IEEE80211_QOS_CTL_A_MSDU_PRESENT;
	if (ieee80211_has_fromds(fc))
		ether_addr_copy(wh->addr3, wh->addr2);
	else if (ieee80211_has_tods(fc))
		ether_addr_copy(wh->addr3, wh->addr1);
	o->len = AC_TXPX_SUBHDR + msdu;
	o->conv = true;
	return true;
}

/*
 * skb (hl bytes of headers, then msdu bytes) joined to the open A-MSDU:
 * chained to it, its number absorbed. J9 pass 17b: nothing is copied here;
 * at the post the subframe is either laid in its own buffer (one descriptor
 * each) or copied behind the first one (brcms_ac_adrv_shape). False when
 * the first MSDU could not be turned into an A-MSDU: nothing changed.
 */
static bool ac_adrv_join(struct brcms_ac *ac, struct brcms_ac_adrv_open *o,
			 struct sk_buff *skb, u16 hl, u32 msdu)
{
	struct brcms_ac_sta *s = (void *)o->txq->sta->drv_priv;

	if (!o->conv && !ac_adrv_convert(ac, o))
		return false;
	o->len = brcms_ac_txpx_amsdu_grow(o->len, msdu);
	o->n++;
	skb->next = NULL;
	o->last->next = skb;
	o->last = skb;
	WRITE_ONCE(s->sn_skip[o->tid], (READ_ONCE(s->sn_skip[o->tid]) + 1) & 0xfff);
	ac->adrv.c.msdus++;
	return true;
}

/* The open A-MSDU of fifo posted (one frame), counted under *why */
static unsigned int ac_adrv_close(struct brcms_ac *ac, int fifo, u32 *why)
{
	struct brcms_ac_adrv *d = &ac->adrv;
	struct brcms_ac_adrv_open *o = &d->o[fifo];
	struct sk_buff *head = o->head, *chain;
	struct ieee80211_sta *sta;

	if (!head)
		return 0;
	chain = head->next;
	head->next = NULL;
	sta = o->txq->sta;
	(*why)++;
	if (o->n >= 2) {
		d->c.posted++;
		d->c.sub[min_t(u32, o->n, 4) - 2]++;
		d->c.bytes += o->len;
	} else {
		d->c.single++;
	}
	o->head = NULL;
	o->last = NULL;
	o->txq = NULL;
	o->n = 0;
	clear_bit(fifo, &d->open_mask);
	brcms_ac_xmit_drv(ac, sta, head, chain, ac_adrv_defer(ac));
	return 1;
}

/* The open A-MSDU of fifo freed, never posted (stop, reset, peer gone) */
static void ac_adrv_drop(struct brcms_ac *ac, int fifo)
{
	struct brcms_ac_adrv_open *o = &ac->adrv.o[fifo];
	struct sk_buff *skb = o->head, *next;

	while (skb) {
		next = skb->next;
		skb->next = NULL;
		ieee80211_free_txskb(ac->hw, skb);
		ac->adrv.c.dropped++;
		skb = next;
	}
	o->head = NULL;
	o->last = NULL;
	o->txq = NULL;
	o->n = 0;
	clear_bit(fifo, &ac->adrv.open_mask);
}

static void ac_adrv_po(const struct brcms_ac_adrv_open *o,
		       struct brcms_ac_txpx_open *po)
{
	po->n = o->head ? o->n : 0;
	po->len = o->len;
	po->maxn = o->maxn;
	po->lim = o->lim;
}

/*
 * A frame the round of the push took from txq (push.lock held, bottom
 * halves off). Returns the frames posted.
 */
unsigned int brcms_ac_adrv_feed(struct brcms_ac *ac, struct ieee80211_txq *txq,
				struct sk_buff *skb)
{
	struct brcms_ac_adrv *d = &ac->adrv;
	int fifo = AC_Q2FIFO(txq->ac & 3);
	struct brcms_ac_adrv_open *o = &d->o[fifo];
	struct brcms_ac_txpx_open po;
	unsigned int posted = 0;
	bool ok, same;
	u16 hl = 0;
	u32 msdu = 0;

	skb->next = NULL;
	brcms_ac_sn_fix(ac, txq->sta, skb);	/* final before any join */
	ok = ac_adrv_ok(ac, txq, skb, &hl, &msdu);
	same = o->head && o->txq == txq &&
	       IEEE80211_SKB_CB(skb)->control.hw_key == o->key;
	ac_adrv_po(o, &po);
	switch (brcms_ac_txpx_join(&po, ok, same, msdu)) {
	case AC_TXPX_J_POST:
		brcms_ac_xmit_drv(ac, txq->sta, skb, NULL, ac_adrv_defer(ac));
		return 1;
	case AC_TXPX_J_OPEN:
		ac_adrv_open(ac, fifo, txq, skb, hl, msdu);
		/* bounds of the peer leaving no room: never held */
		ac_adrv_po(o, &po);
		if (brcms_ac_txpx_full(&po))
			posted += ac_adrv_close(ac, fifo, &d->c.cl_full);
		return posted;
	case AC_TXPX_J_JOIN:
		if (!ac_adrv_join(ac, o, skb, hl, msdu)) {
			/* no memory to grow (counted): posted as it is */
			posted += ac_adrv_close(ac, fifo, &d->c.cl_other);
			ac_adrv_open(ac, fifo, txq, skb, hl, msdu);
			return posted;
		}
		ac_adrv_po(o, &po);
		if (brcms_ac_txpx_full(&po))
			posted += ac_adrv_close(ac, fifo, &d->c.cl_full);
		return posted;
	case AC_TXPX_J_CLOSE_OPEN:
		posted += ac_adrv_close(ac, fifo,
					same ? &d->c.cl_full : &d->c.cl_other);
		ac_adrv_open(ac, fifo, txq, skb, hl, msdu);
		return posted;
	case AC_TXPX_J_CLOSE_POST:
	default:
		posted += ac_adrv_close(ac, fifo, &d->c.cl_not);
		brcms_ac_xmit_drv(ac, txq->sta, skb, NULL, ac_adrv_defer(ac));
		return posted + 1;
	}
}

/*
 * ac_tx_push=0: a frame handed to .tx. Inside the handler of mac80211 run
 * by brcms_ac_wake_tx_queue on this CPU (push.lock held), a QoS data frame
 * to one peer comes from the queue of its TID: fed as in a round. Any other
 * frame, or a call from elsewhere, goes the usual way (false).
 */
bool brcms_ac_adrv_tx(struct brcms_ac *ac, struct ieee80211_sta *sta,
		      struct sk_buff *skb)
{
	struct ieee80211_hdr *wh = (void *)skb->data;
	struct ieee80211_txq *txq;
	u8 tid;

	if (ac->push.mode || !sta ||
	    READ_ONCE(ac->push.owner) != (int)raw_smp_processor_id() + 1 ||
	    skb->len < 26 || !ieee80211_is_data_qos(wh->frame_control) ||
	    is_multicast_ether_addr(wh->addr1))
		return false;
	tid = ieee80211_get_tid(wh);
	if (tid >= 8)
		return false;
	txq = sta->txq[tid];
	if (!txq)
		return false;
	brcms_ac_adrv_feed(ac, txq, skb);
	return true;
}

/*
 * End of a round (push.lock held): each open A-MSDU waits for the next MSDU
 * while its ring holds enough frames and it is young, else it is posted;
 * posted at once when the session of its TID is no longer operational.
 */
unsigned int brcms_ac_adrv_round_end(struct brcms_ac *ac)
{
	struct brcms_ac_adrv *d = &ac->adrv;
	struct brcms_ac_adrv_open *o;
	struct brcms_ac_sta *s;
	unsigned int posted = 0, used;
	u32 age, max_us = ac_adrv_max_us();
	int f;

	for (f = 0; f < 4; f++) {
		o = &d->o[f];
		if (!o->head)
			continue;
		s = (void *)o->txq->sta->drv_priv;
		if (!(READ_ONCE(s->tid_on) & BIT(o->tid))) {
			posted += ac_adrv_close(ac, f, &d->c.cl_sess);
			continue;
		}
		/* J9 pass 17b: frames, not descriptors (several per A-MSDU) */
		used = READ_ONCE(ac->txq[f].pending);
		age = ((u32)ktime_get_ns() - READ_ONCE(o->t)) / 1000;
		if (brcms_ac_txpx_hold(used, ac_adrv_hold(ac, f), age, max_us)) {
			d->c.held++;
			continue;
		}
		posted += ac_adrv_close(ac, f, age >= max_us ? &d->c.cl_age :
					&d->c.cl_end);
	}
	return posted;
}

/*
 * End of a turn of transmit statuses: an open A-MSDU whose ring went below
 * the hold, or that waited too long, gets a round of the push (BH work)
 * that will post it. Indices read without txlock: the round decides again.
 */
void brcms_ac_adrv_status(struct brcms_ac *ac)
{
	struct brcms_ac_adrv *d = &ac->adrv;
	unsigned long m = READ_ONCE(d->open_mask);
	struct brcms_ac_txq *tq;
	unsigned int used;
	bool want = false;
	u32 age;
	int f;

	if (!m)
		return;
	for (f = 0; f < 4; f++) {
		if (!(m & BIT(f)))
			continue;
		tq = &ac->txq[f];
		used = READ_ONCE(tq->pending);	/* J9 pass 17b: frames */
		age = ((u32)ktime_get_ns() - READ_ONCE(d->o[f].t)) / 1000;
		if (brcms_ac_txpx_hold(used, ac_adrv_hold(ac, f), age,
				       ac_adrv_max_us()))
			continue;
		/* the driver's push runs a round of that queue; mac80211's, none */
		if (ac->push.mode)
			set_bit(AC_FIFO2Q(f), &ac->push.req);
		want = true;
	}
	if (!want)
		return;
	smp_mb__after_atomic();
	brcms_ac_push_queue(ac);	/* J9 pass 22: mode 3 on its CPU */
	d->c.kicks++;
}

/*
 * Open A-MSDUs of sta (NULL: all) posted (post) or freed: flush of
 * mac80211, peer leaving, key removed, warm restart (clean-room spec 40 §3.5: the
 * A-MSDUs being formed are emptied), stop. Process context; waits for a
 * running round. A round that missed the lock meanwhile left its request:
 * it is run again.
 */
void brcms_ac_adrv_drain(struct brcms_ac *ac, struct ieee80211_sta *sta,
			 bool post)
{
	struct brcms_ac_adrv *d = &ac->adrv;
	unsigned int n = 0;
	int f;

	if (!d->mode || !READ_ONCE(d->open_mask))
		return;
	spin_lock_bh(&ac->push.lock);
	for (f = 0; f < 4; f++) {
		if (!d->o[f].head || (sta && d->o[f].txq->sta != sta))
			continue;
		if (post)
			n += ac_adrv_close(ac, f, &d->c.cl_end);
		else
			ac_adrv_drop(ac, f);
	}
	spin_unlock_bh(&ac->push.lock);
	if (n) {
		local_bh_disable();
		brcms_ac_tx_kick(ac);
		local_bh_enable();
	}
	smp_mb();
	if (READ_ONCE(ac->push.req))
		brcms_ac_push_queue(ac);	/* J9 pass 22 */
}

/* ---------------------------------------------------------------------- */
/* J9 pass 17b: the form at the post                                       */
/* ---------------------------------------------------------------------- */

/*
 * Whether MSDU j can carry the header of its subframe over the end of its
 * own headers (a stash of its bytes in its headroom, a header it holds
 * alone, headers long enough).
 */
static bool ac_adrv_zc_ok(const struct sk_buff *j, u32 hl)
{
	return skb_headroom(j) >= AC_TXPX_ZC_STASH && !skb_header_cloned(j) &&
	       hl >= AC_TXPX_SUBHDR + 3 && hl <= 255;
}

/*
 * The A-MSDU of skb (its first subframe in place, the MSDUs joined on
 * skb->next): without copy when every MSDU allows it and the subframes are
 * few enough (ac_amsdu_drv_zc); else each MSDU is copied behind the first
 * one, the buffer grown once to the exact size (the form of pass 17).
 * Called by ac_xmit before the header of the microcode is put; the MSDUs
 * joined keep their headers until the post (brcms_ac_adrv_zc_map).
 */
bool brcms_ac_adrv_shape(struct brcms_ac *ac, struct sk_buff *skb,
			 unsigned int *nseg, u32 *extra)
{
	struct brcms_ac_adrv_cnt *c = &ac->adrv.c;
	unsigned int n = 1, zmax;
	struct ieee80211_hdr *jw;
	struct sk_buff *j;
	u32 len, ext = 0, hl, msdu, w, tr;
	bool zc = true, short_hdr = false;
	u8 *p;

	*nseg = 1;
	*extra = 0;
	if (!skb->next)
		return true;
	len = skb->len - ac_adrv_hl(skb->data);	/* first subframe */
	for (j = skb->next; j; j = j->next) {
		hl = ac_adrv_hl(j->data);
		msdu = j->len - hl;
		if (!ac_adrv_zc_ok(j, hl)) {
			zc = false;
			short_hdr = true;
		}
		ext += brcms_ac_txpx_zc_len(len, msdu);
		len = brcms_ac_txpx_amsdu_grow(len, msdu);
		n++;
	}
	zmax = min_t(uint, READ_ONCE(ac_amsdu_drv_zc), AC_TXPX_ZC_SEG_MAX);
	if (zc && n <= zmax) {
		*nseg = n;
		*extra = ext;
		c->zc++;
		return true;
	}
	/* the copy: same bytes, behind the first subframe */
	c->flat++;
	if (short_hdr)
		c->flat_msdu++;
	else
		c->flat_n++;
	tr = skb_tailroom(skb);
	if (tr < ext || skb_cloned(skb)) {
		if (pskb_expand_head(skb, 0, tr < ext ? ext - tr : 0,
				     GFP_ATOMIC)) {
			c->no_mem++;
			return false;
		}
		c->flat_grow++;
	}
	len = skb->len - ac_adrv_hl(skb->data);
	for (j = skb->next; j; j = j->next) {
		jw = (void *)j->data;
		hl = ac_adrv_hl(j->data);
		msdu = j->len - hl;
		p = skb_put(skb, brcms_ac_txpx_zc_len(len, msdu));
		w = brcms_ac_txpx_amsdu_put_hdr(p, len, ieee80211_get_DA(jw),
						ieee80211_get_SA(jw), msdu);
		memcpy(p + w, j->data + hl, msdu);
		len = brcms_ac_txpx_amsdu_grow(len, msdu);
	}
	return true;
}

/* The headers of the first nj MSDUs joined to skb put back */
void brcms_ac_adrv_zc_undo(struct sk_buff *skb, unsigned int nj)
{
	struct sk_buff *j = skb->next;

	for (; j && nj; j = j->next, nj--)
		brcms_ac_txpx_zc_undo(j->data, j->data - AC_TXPX_ZC_STASH);
}

/*
 * Segments 1 to nseg - 1 of the A-MSDU of skb (room: prefix and header of
 * the microcode already put before its 802.11 header): each subframe
 * header written over the end of the headers of its MSDU (bytes kept in
 * its headroom), then mapped; pa[k], slen[k] for k >= 1. With the counts
 * of clean-room spec 38 (atx.on), the subframes are walked over the segments (nsub,
 * sl[4], ok). txlock held. False: nothing left written nor mapped.
 */
bool brcms_ac_adrv_zc_map(struct brcms_ac *ac, struct sk_buff *skb,
			  unsigned int room, unsigned int nseg, dma_addr_t *pa,
			  u16 *slen, unsigned int *nsub, u16 *sl, bool *ok)
{
	struct device *dma = ac->core->dma_dev;
	const u8 *seg[AC_TXPX_ZC_SEG_MAX];
	u32 sll[AC_TXPX_ZC_SEG_MAX];
	u8 da[ETH_ALEN], sa[ETH_ALEN];
	struct ieee80211_hdr *jw;
	struct sk_buff *j;
	unsigned int k = 1, m, i;
	u32 hl0, len, hl, msdu;
	int off;

	if (nseg < 2 || nseg > AC_TXPX_ZC_SEG_MAX)
		return false;
	hl0 = ac_adrv_hl(skb->data + room);
	len = skb->len - room - hl0;
	seg[0] = skb->data + room + hl0;
	sll[0] = len;
	for (j = skb->next; j && k < nseg; j = j->next, k++) {
		jw = (void *)j->data;
		hl = ac_adrv_hl(j->data);
		msdu = j->len - hl;
		ether_addr_copy(da, ieee80211_get_DA(jw));
		ether_addr_copy(sa, ieee80211_get_SA(jw));
		off = brcms_ac_txpx_zc_put(j->data, hl, msdu, len, da, sa,
					   j->data - AC_TXPX_ZC_STASH);
		if (off < 0)
			goto undo;		/* nothing written for this one */
		sll[k] = brcms_ac_txpx_zc_len(len, msdu);
		seg[k] = j->data + off;
		pa[k] = dma_map_single(dma, j->data + off, sll[k],
				       DMA_TO_DEVICE);
		if (dma_mapping_error(dma, pa[k])) {
			brcms_ac_txpx_zc_undo(j->data, j->data - AC_TXPX_ZC_STASH);
			goto undo;
		}
		slen[k] = (u16)sll[k];
		len = brcms_ac_txpx_amsdu_grow(len, msdu);
	}
	if (k != nseg)
		goto undo;
	if (ac->atx.on) {
		u16 lens[4] = { };

		m = brcms_ac_txpx_amsdu_walk_seg(seg, sll, nseg, lens, 4);
		*ok = m == nseg;
		*nsub = m ? m : nseg;
		for (i = 0; i < 4; i++)
			sl[i] = lens[i];
	}
	return true;
undo:
	m = k;
	for (k = 1, j = skb->next; k < m && j; k++, j = j->next) {
		dma_unmap_single(dma, pa[k], slen[k], DMA_TO_DEVICE);
		brcms_ac_txpx_zc_undo(j->data, j->data - AC_TXPX_ZC_STASH);
	}
	ac->adrv.c.zc_map++;
	return false;
}

/* ---------------------------------------------------------------------- */
/* Line                                                                    */
/* ---------------------------------------------------------------------- */

void brcms_ac_adrv_log(struct brcms_ac *ac)
{
	struct brcms_ac_adrv_cnt *c = &ac->adrv.c;
	u32 avg = c->posted ? (u32)div_u64(c->bytes, c->posted) : 0;

	if (!ac->adrv.mode)
		return;
	ac_info(ac, "J9-P17-B: %llu ms, mode %u: opened %u; A-MSDUs posted %u (2/3/4+ subframes %u/%u/%u, %u bytes each, %llu MSDUs joined), single MSDUs %u; closed: full %u, other queue %u, MSDU not eligible %u, round end %u, waited too long %u, session closed %u; kept open at a round end %u, rounds asked by a status %u; not eligible: no session %u, A-MSDU not allowed by the peer %u, rate %u, small %u, key %u, other %u; no memory %u, freed unposted %u; joined MSDUs given back %u (acked %u); numbers rewritten %u\n",
		div_u64(ktime_get_ns() - c->t0, 1000000), ac->adrv.mode,
		c->opened, c->posted, c->sub[0], c->sub[1], c->sub[2], avg,
		c->msdus, c->single, c->cl_full, c->cl_other, c->cl_not,
		c->cl_end, c->cl_age, c->cl_sess, c->held, c->kicks,
		c->not_sess, c->not_amsdu_ok, c->not_vht, c->small, c->prot,
		c->other, c->no_mem, c->dropped, c->given_back, c->gb_acked,
		c->sn_rewritten);
	ac_info(ac, "J9-P17b-B: A-MSDUs without copy (one descriptor per subframe, up to %u) %u; copied %u (too many subframes %u, an MSDU whose headers cannot carry its subframe header %u; buffer grown %u); first MSDUs moved to a new buffer %u; refused for want of descriptors %u; mappings failed %u; hold %d, now %u frames on the best-effort FIFO (average aggregate %u.%u)\n",
		min_t(uint, READ_ONCE(ac_amsdu_drv_zc), AC_TXPX_ZC_SEG_MAX),
		c->zc, c->flat, c->flat_n, c->flat_msdu, c->flat_grow,
		c->head_grow, c->zc_nofit, c->zc_map,
		READ_ONCE(ac_amsdu_drv_hold),
		ac_adrv_hold(ac, AC_Q2FIFO(IEEE80211_AC_BE)),
		READ_ONCE(ac->txq[AC_Q2FIFO(IEEE80211_AC_BE)].agg16) / 16,
		(READ_ONCE(ac->txq[AC_Q2FIFO(IEEE80211_AC_BE)].agg16) % 16) *
		10 / 16);
	brcms_ac_adrv_reset(ac);
}
