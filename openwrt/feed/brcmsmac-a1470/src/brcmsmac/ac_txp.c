// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: cost of the
 * transmission for the processor, and A-MSDU in transmission
 * (clean-room spec 38 §3.10 to §3.12, group C of §6). Host side only:
 * nothing here writes the core, the microcode or the radio.
 *
 * ac_tx_prof (writable at any time): 1 = time of brcms_ac_xmit per frame,
 * of each turn of the transmit statuses, of the hand-back to mac80211,
 * waits for txlock, PCIe reads of the statuses, queue stops and wakes.
 * J9-P7 line with the statistics, a1470/txprof in the debugfs of the radio.
 *
 * ac_tx_batch (fixed at the registration): 0 = each frame given back by
 * ieee80211_tx_status_irqsafe, as before (a tasklet does the work later);
 * 1 = the frames of a turn of statuses are kept on a list and given back at
 * the end of the turn by ieee80211_tx_status_skb, in the interrupt thread,
 * bottom halves held; frames refused or flushed without being sent are
 * freed by ieee80211_free_txskb. The two ways are never mixed on one radio
 * (mac80211.h: the status calls of one hardware are not to be mixed).
 *
 * ac_amsdu_tx (fixed at the registration): IEEE80211_HW_TX_AMSDU, mac80211
 * forms the A-MSDU, then makes it linear before the driver (no
 * TX_FRAG_LIST: one descriptor per frame, clean-room spec 15 §3.4); this driver only
 * bounds it in can_aggregate_in_amsdu:
 *  0  off (default);
 *  1  bounds of the original driver (clean-room spec 38 §3.10): 2 subframes, A-MSDU
 *     of at most 3 835 - 14 bytes, VHT peer, packets of 143 bytes or more;
 *     CCMP by the core allowed;
 *  2  as 1, protected frames never aggregated (C3 of §6 not met: the core
 *     would compute the MIC of an A-MSDU; mac80211 forms A-MSDUs on its
 *     fast path only, which needs a key held by the hardware, so this
 *     leaves A-MSDUs to open networks);
 *  3  wider: ac_amsdu_tx_max subframes and ac_amsdu_tx_len bytes, any HT
 *     or VHT peer, no size floor; within what the peer announces
 *     (mac80211 applies its maximum A-MSDU and MPDU lengths, the A-MSDU
 *     bit of its ADDBA response and the length minstrel_ht allows).
 */

#include <linux/debugfs.h>
#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static uint ac_tx_prof;
module_param(ac_tx_prof, uint, 0644);
MODULE_PARM_DESC(ac_tx_prof,
		 "AC cores: measure of the transmit path (J9-P7 line, debugfs a1470/txprof); 0 = off (default)");

static bool ac_tx_batch;
module_param(ac_tx_batch, bool, 0444);
MODULE_PARM_DESC(ac_tx_batch,
		 "AC cores: transmit statuses given back to mac80211 by list at the end of each turn, in the interrupt thread (default 0: one irqsafe call per frame)");

/*
 * IEEE80211_HW_SUPPORT_FAST_XMIT: mac80211 builds the 802.11 header of a
 * data frame to an authorized peer from a template, without its chain of
 * transmit handlers. The frames handed to the driver are the same, except
 * the Duration field of a unicast data frame at a CCK or OFDM rate, which
 * mac80211 then leaves at 0 (it already does for any HT or VHT rate,
 * ieee80211_duration). mac80211 forms A-MSDUs on this path only.
 */
static bool ac_tx_fast;
module_param(ac_tx_fast, bool, 0444);
MODULE_PARM_DESC(ac_tx_fast,
		 "AC cores: fast transmit path of mac80211 for data frames (default 0; implied by ac_amsdu_tx)");

static uint ac_amsdu_tx;
module_param(ac_amsdu_tx, uint, 0444);
MODULE_PARM_DESC(ac_amsdu_tx,
		 "AC cores: A-MSDU in transmission: 0 = off (default), 1 = bounds of the original driver (2 subframes, 3835 bytes, VHT peer), 2 = as 1 without protected frames, 3 = ac_amsdu_tx_max and ac_amsdu_tx_len");

static uint ac_amsdu_tx_max = 4;
module_param(ac_amsdu_tx_max, uint, 0644);
MODULE_PARM_DESC(ac_amsdu_tx_max,
		 "AC cores, ac_amsdu_tx=3: subframes per A-MSDU, 2 to 16 (default 4)");

static uint ac_amsdu_tx_len = 7935;
module_param(ac_amsdu_tx_len, uint, 0644);
MODULE_PARM_DESC(ac_amsdu_tx_len,
		 "AC cores, ac_amsdu_tx=3: A-MSDU length in bytes, 500 to 11398 (default 7935)");

/* Bounds of the original driver on this core (clean-room spec 38 §1.4 R5, R6, §3.10) */
#define AC_ATX_N		2
#define AC_ATX_LEN		3835
#define AC_ATX_LEN_MIN		500	/* range of R6 */
#define AC_ATX_LEN_MAX		11398
#define AC_ATX_PKT_MIN		143	/* §3.10 point 5, way of the aggregates */
#define AC_ATX_NLOG		8

unsigned int brcms_ac_tx_prof(void)
{
	return READ_ONCE(ac_tx_prof);
}

/* Before ieee80211_register_hw: the two choices fixed for the radio */
void brcms_ac_txp_register(struct brcms_ac *ac)
{
	ac->txs_batch = ac_tx_batch;
	ac->atx.mode = min_t(uint, ac_amsdu_tx, 3);
	ac->atx.on = ac->atx.mode;	/* J9 pass 17: or ac_amsdu_drv */
	if (ac->atx.mode)
		ieee80211_hw_set(ac->hw, TX_AMSDU);
	if (ac->atx.mode || ac_tx_fast) {
		ieee80211_hw_set(ac->hw, SUPPORT_FAST_XMIT);
		ac_info(ac, "J9-P7: fast transmit path of mac80211 (%s)\n",
			ac_tx_fast ? "ac_tx_fast=1" : "needed by ac_amsdu_tx");
	}
	if (ac->txs_batch)
		ac_info(ac, "J9-P7: transmit statuses given back by list from the interrupt thread (ac_tx_batch=1)\n");
	if (ac->atx.mode)
		ac_info(ac, "J9-38-C: A-MSDU in transmission, mode %u (%s); made linear by mac80211 unless ac_tx_fraglist=1 (line J9-P27)\n",
			ac->atx.mode,
			ac->atx.mode == 1 ? "2 subframes, 3835 bytes, VHT peer" :
			ac->atx.mode == 2 ? "as 1, protected frames left out" :
			"ac_amsdu_tx_max subframes, ac_amsdu_tx_len bytes");
}

/* ---------------------------------------------------------------------- */
/* Measure (ac_tx_prof)                                                    */
/* ---------------------------------------------------------------------- */

static u64 ac_div(u64 a, u32 b)
{
	return b ? div_u64(a, b) : 0;
}

/* Share of the elapsed time, in tenths of a percent */
static u32 ac_permille(u64 ns, u64 el)
{
	return el ? (u32)div64_u64(ns * 1000, el) : 0;
}

void brcms_ac_txp_reset(struct brcms_ac *ac)
{
	memset(&ac->txp, 0, sizeof(ac->txp));
	ac->txp.t0 = ktime_get_ns();
}

static int ac_txp_fmt(struct brcms_ac *ac, char *s, size_t n)
{
	struct brcms_ac_txp *p = &ac->txp;
	u64 el = ktime_get_ns() - p->t0;
	u32 xb = ac_permille(p->xmit_ns, el), sb = ac_permille(p->txs_ns, el);

	return scnprintf(s, n,
			 "J9-P7: %llu ms (prof %u, batch %u): xmit %u frames, %llu ns each, max %llu us, busy %u.%u %% of a core; txlock by xmit %u (%u after a wait), by the statuses %u (%u after a wait), %llu ns waited in all; TX status %u turns, %llu ns per turn, max %llu us, busy %u.%u %%; %u statuses (%llu per turn), %u frames given back (%llu per status), %llu ns per status, %llu ns per frame given back (%s); PCIe reads %u (%llu per status), bad %u; queues stopped %u, woken %u, refused with the ring full %u\n",
			 div_u64(el, 1000000), READ_ONCE(ac_tx_prof),
			 ac->txs_batch, p->xmit, ac_div(p->xmit_ns, p->xmit),
			 div_u64(p->xmit_max, 1000), xb / 10, xb % 10, p->lock_x,
			 p->lock_xw, p->lock_s, p->lock_sw, p->lock_ns, p->turns,
			 ac_div(p->txs_ns, p->turns), div_u64(p->txs_max, 1000),
			 sb / 10, sb % 10, p->statuses,
			 ac_div(p->statuses, p->turns), p->frames,
			 ac_div(p->frames, p->statuses),
			 ac_div(p->txs_ns, p->statuses),
			 ac_div(p->up_ns, p->frames),
			 ac->txs_batch ? "list, inside mac80211" :
			 "irqsafe call only, the tasklet is not counted",
			 p->reads, ac_div(p->reads, p->statuses), p->bad,
			 p->stops, p->wakes, p->ring_full);
}

/* Line of the statistics period; the counters start again */
void brcms_ac_txp_log(struct brcms_ac *ac, bool reset)
{
	char s[900];

	ac_txp_fmt(ac, s, sizeof(s));
	ac_info(ac, "%s", s);
	if (reset)
		brcms_ac_txp_reset(ac);
}

static int ac_txp_show(struct seq_file *sf, void *unused)
{
	struct brcms_ac *ac = sf->private;
	char s[900];

	ac_txp_fmt(ac, s, sizeof(s));
	seq_puts(sf, s);
	brcms_ac_txp_reset(ac);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_txp);

void brcms_ac_txp_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	debugfs_create_file("txprof", 0400, dir, ac, &ac_txp_fops);
}

/* ---------------------------------------------------------------------- */
/* A-MSDU in transmission (clean-room spec 38 §3.10 to §3.12)                         */
/* ---------------------------------------------------------------------- */

/*
 * mac80211 asks whether skb (an Ethernet frame) may join head (an 802.11
 * QoS data frame, already an A-MSDU when IEEE80211_TX_CTRL_AMSDU is set).
 * Called under the fq lock of mac80211 and an RCU read section. Length
 * counted as mac80211 builds it: the first subframe gets a 14-byte header
 * when head becomes an A-MSDU, the previous subframe is padded to 4, the
 * new one adds its 6-byte LLC/SNAP and 2-byte type to skb->len.
 */
bool brcms_ac_can_amsdu(struct ieee80211_hw *hw, struct sk_buff *head,
			struct sk_buff *skb)
{
	struct brcms_ac *ac = hw->priv;
	struct brcms_ac_atx *x = &ac->atx;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(head);
	struct ieee80211_hdr *wh = (void *)head->data;
	struct ieee80211_sta *sta;
	struct sk_buff *f;
	unsigned int n = 2, maxn, lim, hl, body;
	bool wide = x->mode == 3, vht;

	if (!x->mode || head->len < 26 ||
	    !ieee80211_is_data_qos(wh->frame_control))
		return false;
	for (f = skb_shinfo(head)->frag_list; f; f = f->next)
		n++;
	maxn = wide ? clamp_t(uint, READ_ONCE(ac_amsdu_tx_max), 2, 16) :
		      AC_ATX_N;
	if (n > maxn) {
		x->no_n++;
		return false;
	}
	hl = ieee80211_hdrlen(wh->frame_control);
	if (ieee80211_has_protected(wh->frame_control)) {
		if (x->mode == 2) {
			x->no_prot++;
			return false;
		}
		hl += IEEE80211_CCMP_HDR_LEN;	/* only CCMP keys in the core */
	}
	if (head->len < hl)
		return false;
	body = head->len - hl;
	if (!(info->control.flags & IEEE80211_TX_CTRL_AMSDU)) {
		/* body = LLC/SNAP, type, payload: the packet was body + 6 */
		if (!wide && body + 6 < AC_ATX_PKT_MIN) {
			x->no_small++;
			return false;
		}
		body += ETH_HLEN;
	}
	if (!wide && skb->len < AC_ATX_PKT_MIN) {
		x->no_small++;
		return false;
	}
	lim = wide ? clamp_t(uint, READ_ONCE(ac_amsdu_tx_len), AC_ATX_LEN_MIN,
			     AC_ATX_LEN_MAX) : AC_ATX_LEN;
	if (ALIGN(body, 4) + skb->len + 8 > lim - ETH_HLEN) {
		x->no_len++;
		return false;
	}
	rcu_read_lock();
	sta = info->control.vif ? ieee80211_find_sta(info->control.vif,
						     wh->addr1) : NULL;
	vht = sta && sta->deflink.vht_cap.vht_supported;
	if (!sta || (!wide && !vht) ||
	    (wide && !vht && !sta->deflink.ht_cap.ht_supported)) {
		rcu_read_unlock();
		x->no_peer++;
		return false;
	}
	rcu_read_unlock();
	x->yes++;
	return true;
}

/*
 * Kind of an 802.11 frame for the counts of group C: 1 = QoS data to one
 * peer with the A-MSDU bit (bit 7 of the QoS control), 2 = other QoS data
 * to one peer, 0 = anything else.
 */
int brcms_ac_amsdu_tx_kind(const u8 *p, unsigned int len)
{
	struct ieee80211_hdr *wh = (void *)p;

	if (len < 26 || !ieee80211_is_data_qos(wh->frame_control) ||
	    is_multicast_ether_addr(wh->addr1) ||
	    len < ieee80211_hdrlen(wh->frame_control))
		return 0;
	return (*ieee80211_get_qos_ctl(wh) & IEEE80211_QOS_CTL_A_MSDU_PRESENT) ?
	       1 : 2;
}

/*
 * An A-MSDU about to be posted (C1): wh is the 802.11 frame of blen bytes
 * (no FCS, no MIC of the core). Its subframes are walked: 14-byte header,
 * big-endian length, padding to 4 except after the last (§1.2). Counted,
 * and the first ones logged with their header fields.
 */
void brcms_ac_amsdu_tx_posted(struct brcms_ac *ac, const u8 *p,
			      unsigned int blen, int kslot, u8 type, u8 mcs,
			      u8 nss, u8 bw, u16 c0, u16 c1, bool agg)
{
	struct brcms_ac_atx *x = &ac->atx;
	const struct ieee80211_hdr *wh = (const void *)p;
	unsigned int hl, off, n = 0, l;
	u16 sl[4] = { };
	bool prot = ieee80211_has_protected(wh->frame_control);

	hl = ieee80211_hdrlen(wh->frame_control) +
	     (prot ? IEEE80211_CCMP_HDR_LEN : 0);
	off = hl;
	while (off + ETH_HLEN <= blen && n < 64) {
		l = get_unaligned_be16(p + off + 12);
		if (n < 4)
			sl[n] = l;
		n++;
		off += ETH_HLEN + l;
		if (off >= blen)
			break;
		off = hl + ALIGN(off - hl, 4);
	}
	x->posted++;
	if (n >= 2)
		x->sub[min(n, 4u) - 2]++;
	x->max_len = max(x->max_len, blen);
	if (kslot >= 0)
		x->core_key++;
	else if (!prot)
		x->plain++;
	if (x->logged >= AC_ATX_NLOG)
		return;
	x->logged++;
	ac_info(ac, "J9-38-C1: A-MSDU to %pM: %u bytes (FCS and MIC left out), %u subframes (%u %u %u %u), layout %s; protected %u, core key slot %d; %s MCS %u, %u ss, %u MHz; MAC control %04x %04x; %s\n",
		wh->addr1, blen, n, sl[0], sl[1], sl[2], sl[3],
		off == blen ? "ok" : "NOT AS §1.2", prot, kslot,
		type == 3 ? "VHT" : type == 2 ? "HT" : "legacy", mcs, nss,
		20 << bw, c0, c1, agg ? "aggregatable" : "alone");
}

void brcms_ac_amsdu_tx_posted_seg(struct brcms_ac *ac, const u8 *ra, bool prot,
				  unsigned int blen, unsigned int n,
				  const u16 *sl, bool ok, int kslot, u8 type,
				  u8 mcs, u8 nss, u8 bw, u16 c0, u16 c1,
				  bool agg)
{
	struct brcms_ac_atx *x = &ac->atx;

	x->posted++;
	if (n >= 2)
		x->sub[min(n, 4u) - 2]++;
	x->max_len = max(x->max_len, blen);
	if (kslot >= 0)
		x->core_key++;
	else if (!prot)
		x->plain++;
	if (x->logged >= AC_ATX_NLOG)
		return;
	x->logged++;
	ac_info(ac, "J9-38-C1: A-MSDU to %pM: %u bytes (FCS and MIC left out), %u subframes (%u %u %u %u), layout %s, one descriptor per subframe (J9 pass 17b); protected %u, core key slot %d; %s MCS %u, %u ss, %u MHz; MAC control %04x %04x; %s\n",
		ra, blen, n, n > 0 ? sl[0] : 0, n > 1 ? sl[1] : 0,
		n > 2 ? sl[2] : 0, n > 3 ? sl[3] : 0,
		ok ? "ok" : "NOT AS §1.2", prot, kslot,
		type == 3 ? "VHT" : type == 2 ? "HT" : "legacy", mcs, nss,
		20 << bw, c0, c1, agg ? "aggregatable" : "alone");
}

/* J9 pass 27: the next A-MSDU posted is still among the first ones logged */
bool brcms_ac_amsdu_tx_logging(struct brcms_ac *ac)
{
	return ac->atx.logged < AC_ATX_NLOG;
}

/* A status of a QoS data frame (kind 1 or 2) */
void brcms_ac_amsdu_tx_status(struct brcms_ac *ac, int kind, bool agg,
			      bool ack, unsigned int tries, u8 supr)
{
	struct brcms_ac_atx *x = &ac->atx;
	int k = kind == 1 ? 0 : 1;

	if (!x->on || !kind)
		return;
	if (agg) {
		x->ag[k]++;
		x->ag_ack[k] += ack;
	} else {
		x->st[k]++;
		x->st_ack[k] += ack;
		x->st_tries[k] += tries;
	}
	if (kind == 1 && x->st_logged < AC_ATX_NLOG) {
		x->st_logged++;
		ac_info(ac, "J9-38-C1s: status of an A-MSDU, %s: acked %u, tries %u, cause %u\n",
			agg ? "in an aggregate" : "alone", ack, tries, supr);
	}
}

void brcms_ac_amsdu_tx_stats(struct brcms_ac *ac)
{
	struct brcms_ac_atx *x = &ac->atx;

	if (!x->on)
		return;
	ac_info(ac, "J9-38-C: TX mode %u: joins accepted %u, refused: subframes %u, length %u, small %u, peer %u, protected %u; A-MSDUs posted %u (2/3/4+ subframes %u/%u/%u, largest %u bytes; core key %u, plain %u); statuses alone: A-MSDU %u (acked %u, tries %u), other QoS data %u (acked %u, tries %u); in aggregates: A-MSDU %u (acked %u), other %u (acked %u); PHY TX errors %u\n",
		x->mode, x->yes, x->no_n, x->no_len, x->no_small, x->no_peer,
		x->no_prot, x->posted, x->sub[0], x->sub[1], x->sub[2],
		x->max_len, x->core_key, x->plain, x->st[0], x->st_ack[0],
		x->st_tries[0], x->st[1], x->st_ack[1], x->st_tries[1],
		x->ag[0], x->ag_ack[0], x->ag[1], x->ag_ack[1],
		ac->st.phytxerr);
}
