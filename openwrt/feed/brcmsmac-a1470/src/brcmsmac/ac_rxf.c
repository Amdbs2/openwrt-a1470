// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the fast receive path of mac80211.
 *
 * mac80211 hands a data frame to ieee80211_invoke_fast_rx (net/mac80211/
 * rx.c of backports 7.2) only if the driver says it found no duplicate
 * (RX_FLAG_DUP_VALIDATED) and, under a key, checked the packet number
 * (RX_FLAG_PN_VALIDATED with RX_FLAG_DECRYPTED); ieee80211_check_fast_rx
 * sets the path up only if the driver reorders the sessions itself
 * (IEEE80211_HW_SUPPORTS_REORDERING_BUFFER) and, for an access point,
 * follows the power save of the stations (IEEE80211_HW_AP_LINK_PS). The
 * fast path does not strip the MIC under a key that it did not look up
 * itself: the driver strips it (RX_FLAG_MIC_STRIPPED). The CCMP header stays
 * in the frame; the fast path skips it.
 *
 * Two settings, nothing changes at 0:
 *  - ac_rx_sta (0644): ieee80211_rx_napi is given the station when the
 *    driver knows it surely: frame decrypted by the core with the pairwise
 *    key of a slot this driver filled, address 2 equal to the peer of the
 *    slot (the station is kept with the slot, RCU). mac80211 then skips its
 *    search of the station by address 2;
 *  - ac_rx_fast (0444, needs ac_rx_napi): the two flags above are declared
 *    and the driver does what they ask, on the model of mt76 (agg-rx.c,
 *    mac80211.c), without its code:
 *    . a window per station and receive session (RX_START: ssn, buf_size;
 *      RX_STOP), ac_rxfx.c; duplicates and late frames dropped by it; a frame
 *      held too long (ac_rx_fast_ms) releases what came before it; a BAR
 *      moves it;
 *    . at the release, the packet number of a frame decrypted with a
 *      pairwise key is checked against the highest accepted for the key and
 *      TID (seeded by ieee80211_get_key_rx_seq, started again at each key);
 *      the subframes of an A-MSDU split by the driver (ac_amsdu_rx=4) go as
 *      one entry, the same number allowed after the first; a refused number
 *      goes up with RX_FLAG_ONLY_MONITOR (monitor interfaces only);
 *    . power save from the frames themselves (PM bit, PS-Poll, U-APSD
 *      trigger), at arrival, as mac80211 did, with the count of the sleepers
 *      of ac_op_sta_notify (which mac80211 no longer calls);
 *    . everything else goes up without the two flags: the slow path of
 *      mac80211 keeps its checks (management, control, group, fragments,
 *      frames not decrypted by the core with a pairwise key, EAPOL, a frame
 *      out of session). Frames out of session that the core decrypted still
 *      have their packet number checked at arrival (as mt76), so that the
 *      number kept here never lags behind one delivered.
 *
 * Safety corrections, nothing changes at 0:
 *  - I3: a protected subframe of a split A-MSDU that leaves without the
 *    driver's check (no window, slow path not judged) loses
 *    RX_FLAG_ALLOW_SAME_PN; only the windows let the same number pass after
 *    an accepted first subframe;
 *  - M1: the first fragment of a frame decrypted by the core with a
 *    pairwise key is judged against the driver's number (refused when not
 *    above it), since the fast path no longer moves that of mac80211;
 *  - M2: the QoS control is read only when the head holds it whole (four
 *    addresses included), for the TID as for the U-APSD trigger.
 *
 * Nothing changes without
 * ac_rx_fast: protected unicast data of a peer whose pairwise key is in the
 * core, but that the core did not decrypt (bit 3 at 0, a slot not trusted:
 * the key ID, not authenticated, may be changed on the air), goes to
 * mac80211, which decrypts it and checks its number against its own, which
 * the fast path no longer moved: an old frame could be replayed. Both ways,
 * together:
 *  - (b) the numbers of the driver and of mac80211 kept as one: a frame
 *    accepted for the fast path writes its number into mac80211
 *    (ieee80211_set_key_rx_seq, only when above, so never backwards: a
 *    later subframe of the same A-MSDU writes nothing), before it goes up;
 *    every judgment of the driver first takes the number of mac80211 when
 *    it is above (a frame mac80211 accepted alone: without that, a copy of
 *    a frame held in a window, decrypted by mac80211 first, would let the
 *    original pass the fast path too). Both calls from the consumer of the
 *    ring only, between two frames handed to mac80211: no receive
 *    processing of this radio runs meanwhile, as mac80211.h asks; mac80211
 *    does not reorder (SUPPORTS_REORDERING_BUFFER), so a frame handed is
 *    checked before the next. The key conf is read through rxconf (ac.h);
 *  - (a) such a frame is judged by the driver too (at arrival, or at its
 *    release from a window), against the number synced: refused, monitor
 *    interfaces only, when not above it; counted and logged. The driver's
 *    number never takes the number of such a frame (not known authentic).
 *    Never PN_VALIDATED: mac80211 keeps its check.
 *
 * Context: the consumer of the ring (NAPI poll; the windows are only worked
 * from it, and from the ops under their lock), the timer (it only schedules
 * the poll), the ops of mac80211 (RX_START, RX_STOP, sta_pre_rcu_remove).
 */

#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/skbuff.h>
#include <linux/timer.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "ac.h"
#include "ac_keyx.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static bool ac_rx_sta;
module_param(ac_rx_sta, bool, 0644);
MODULE_PARM_DESC(ac_rx_sta,
		 "AC cores: give mac80211 the station of a frame decrypted by the core with the pairwise key of its address 2 (default 0: mac80211 looks it up)");

static bool ac_rx_fast;
module_param(ac_rx_fast, bool, 0444);
MODULE_PARM_DESC(ac_rx_fast,
		 "AC cores, with ac_rx_napi: reordering, duplicates, packet numbers and power save done by the driver, so that mac80211 takes its fast receive path (default 0)");

static uint ac_rx_fast_ms = 100;
module_param(ac_rx_fast_ms, uint, 0644);
MODULE_PARM_DESC(ac_rx_fast_ms,
		 "AC cores, ac_rx_fast: a frame held behind a hole is released after this many ms, 10 to 1000 (default 100, as mac80211)");

static const char *const ac_rxf_slow_name[AC_RXF_S_N] = {
	[AC_RXF_S_OTHER] = "not QoS data",
	[AC_RXF_S_GROUP] = "group",
	[AC_RXF_S_FRAG] = "fragment",
	[AC_RXF_S_NOSTA] = "no station",
	[AC_RXF_S_NOSESS] = "no session",
	[AC_RXF_S_PASS] = "before the start",
	[AC_RXF_S_NODEC] = "not decrypted with a pairwise key",
	[AC_RXF_S_EAPOL] = "EAPOL",
	[AC_RXF_S_STALE] = "key replaced",
};

/* Window of a receive session; ent[] and t[] of cap entries follow it */
struct brcms_ac_rxf_tid {
	spinlock_t lock;		/* the window; stopped */
	struct list_head list;		/* rxf.tids */
	struct rcu_head rcu;
	struct ieee80211_sta *sta;
	u8 tid;
	bool stopped;
	struct brcms_ac_rxfx_win w;
	u32 *t;
	void *ent[];
};

/*
 * What a held frame carries in skb->mark while the driver owns it (cleared
 * before it goes up): decrypted by the core with a pairwise key, the slot,
 * the generation of the slot then.
 */
#define AC_RXF_M_DEC		BIT(31)
/* J9 pass 31: not decrypted by the core, from the peer of the slot given */
#define AC_RXF_M_NODEC		BIT(30)
#define AC_RXF_M_SLOT_SHIFT	16
#define AC_RXF_M_SLOT_MASK	0x3f
#define AC_RXF_M_GEN_MASK	0xffff

/* Bits of the frame control word, host order */
#define AC_FC_MOREFRAGS		0x0400

bool brcms_ac_rxf_wanted(struct brcms_ac *ac)
{
	return ac->rxf.on || READ_ONCE(ac_rx_sta);
}

static void ac_rxf_reset(struct brcms_ac_rxf *f)
{
	memset(&f->c, 0, sizeof(f->c));
	f->c.t0 = ktime_get_ns();
}

/* ---------------------------------------------------------------------- */
/* Handing over                                                            */
/* ---------------------------------------------------------------------- */

static void ac_rxf_up(struct brcms_ac *ac, struct ieee80211_sta *sta,
		      struct sk_buff *skb)
{
	skb->mark = 0;
	if (sta)
		ac->rxf.c.sta_given++;
	if (ac->napi_on) {
		ieee80211_rx_napi(ac->hw, sta, skb, &ac->napi);
	} else {
		local_bh_disable();
		ieee80211_rx_napi(ac->hw, sta, skb, NULL);
		local_bh_enable();
	}
}

/* Every subframe of a chain, left to the slow path for cause why */
static void ac_rxf_up_chain(struct brcms_ac *ac, struct ieee80211_sta *sta,
			    struct sk_buff *skb, enum brcms_ac_rxf_slow why)
{
	struct sk_buff *next;

	for (; skb; skb = next) {
		next = skb->next;
		skb->next = NULL;
		ac->rxf.c.slow[why]++;
		ac_rxf_up(ac, sta, skb);
	}
}

static void ac_rxf_free_chain(struct sk_buff *skb)
{
	struct sk_buff *next;

	for (; skb; skb = next) {
		next = skb->next;
		skb->next = NULL;
		dev_kfree_skb_any(skb);
	}
}

/*
 * J9 pass 30, I3: a frame or chain that goes to mac80211 without the
 * driver's packet number check. mac80211 would judge the later subframes of
 * a split A-MSDU with RX_FLAG_ALLOW_SAME_PN against its own last number,
 * whatever became of the first: the flag is taken off the protected ones
 * (mac80211 then refuses them as replays: a loss, never a replay passed).
 */
static void ac_rxf_unjudged(struct brcms_ac *ac, struct sk_buff *skb,
			    const char *why)
{
	struct brcms_ac_rxf *f = &ac->rxf;
	struct ieee80211_rx_status *rx;
	const struct ieee80211_hdr *hdr;

	for (; skb; skb = skb->next) {
		rx = IEEE80211_SKB_RXCB(skb);
		if (likely(!(rx->flag & RX_FLAG_ALLOW_SAME_PN)))
			continue;
		hdr = (void *)skb->data;
		if (skb_headlen(skb) < 24 || !ieee80211_has_protected(hdr->frame_control))
			continue;
		rx->flag &= ~RX_FLAG_ALLOW_SAME_PN;
		f->c.same_pn_cut++;
		if (f->logged_cut >= 4)
			continue;
		f->logged_cut++;
		ac_warn(ac, "J9-P30-I3: subframe of a split A-MSDU from %pM (sequence %u) left to mac80211 unchecked by the driver (%s): RX_FLAG_ALLOW_SAME_PN taken off\n",
			hdr->addr2, le16_to_cpu(hdr->seq_ctrl) >> 4, why);
	}
}

/*
 * Station of a frame the core decrypted with a pairwise slot this driver
 * filled for its address 2 (brcms_ac_key_rx put the slot in rxf.slot);
 * NULL otherwise. RCU held.
 */
static struct ieee80211_sta *ac_rxf_slot_sta(struct brcms_ac *ac,
					     struct sk_buff *skb, int *slot,
					     u16 *gen)
{
	const struct ieee80211_hdr *hdr = (void *)skb->data;
	const struct ieee80211_rx_status *rx = IEEE80211_SKB_RXCB(skb);
	int s = ac->rxf.slot;
	const struct brcms_ac_key *k;
	struct ieee80211_sta *sta;

	if (s < AC_KEY_FIRST_PAIR || s >= AC_KEY_NSLOT ||
	    !(rx->flag & RX_FLAG_DECRYPTED) || skb_headlen(skb) < 24)
		return NULL;
	k = &ac->keys[s];
	if (!READ_ONCE(k->conf) || READ_ONCE(k->closing))
		return NULL;
	smp_rmb();	/* sta, gen and addr were written before conf */
	sta = READ_ONCE(k->sta);
	if (!sta || !ether_addr_equal(hdr->addr2, k->addr) ||
	    !ether_addr_equal(hdr->addr2, sta->addr))
		return NULL;
	if (((struct brcms_ac_sta *)sta->drv_priv)->gone)
		return NULL;
	*slot = s;
	*gen = READ_ONCE(k->gen);
	return sta;
}

/* Packet number of a protected data frame, false if its header is short */
static bool ac_rxf_pn(struct sk_buff *skb, u64 *pn)
{
	const struct ieee80211_hdr *hdr = (void *)skb->data;
	unsigned int hl = ieee80211_hdrlen(hdr->frame_control);
	u8 b[IEEE80211_CCMP_HDR_LEN];
	const u8 *p;

	p = skb_header_pointer(skb, hl, sizeof(b), b);
	if (!p)
		return false;
	*pn = brcms_ac_rxfx_pn(p);
	return true;
}

/* An LLC/SNAP header carrying EAPOL after the CCMP header */
static bool ac_rxf_eapol(struct sk_buff *skb)
{
	const struct ieee80211_hdr *hdr = (void *)skb->data;
	unsigned int hl = ieee80211_hdrlen(hdr->frame_control);
	static const u8 snap[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };
	u8 b[8];
	const u8 *p;

	p = skb_header_pointer(skb, hl + IEEE80211_CCMP_HDR_LEN, sizeof(b), b);
	return p && !memcmp(p, snap, sizeof(snap)) &&
	       get_unaligned_be16(p + 6) == ETH_P_PAE;
}

/*
 * PN state of slot s for a frame decrypted with generation gen: started
 * again from the seed when the slot holds a new key; NULL when the key of
 * the frame is no longer the one of the slot.
 */
static u64 *ac_rxf_pn_state(struct brcms_ac *ac, int s, u16 gen)
{
	struct brcms_ac_rxf *f = &ac->rxf;
	const struct brcms_ac_key *k = &ac->keys[s];

	if (f->pn[s].on && f->pn[s].gen == gen)
		return f->pn[s].last;
	if (READ_ONCE(k->gen) != gen || !READ_ONCE(k->conf))
		return NULL;
	smp_rmb();
	memcpy(f->pn[s].last, k->pn_seed, sizeof(f->pn[s].last));
	f->pn[s].gen = gen;
	f->pn[s].on = true;
	f->c.pn_reset++;
	return f->pn[s].last;
}

/*
 * J9 pass 31: key conf of pairwise slot s while it holds the key of
 * generation gen, NULL otherwise (RCU held: a conf read here is not freed
 * before the read side ends, ac.h, rxconf).
 */
static struct ieee80211_key_conf *ac_rxf_conf(struct brcms_ac *ac, int s,
					      u16 gen)
{
	const struct brcms_ac_key *k = &ac->keys[s];
	struct ieee80211_key_conf *c;

	if (READ_ONCE(k->gen) != gen)
		return NULL;
	smp_rmb();
	c = READ_ONCE(k->rxconf);
	smp_rmb();
	if (!c || READ_ONCE(k->gen) != gen)
		return NULL;
	return c;
}

/*
 * Number of mac80211 for the key and TID (the row of a non-QoS data frame
 * is 0, as mac80211). Called only from the consumer of the ring, between
 * two frames handed to mac80211, which does no other receive processing
 * for this radio meanwhile (mac80211.h asks it of both calls).
 */
static u64 ac_rxf_mac_get(struct ieee80211_key_conf *c, u8 row)
{
	struct ieee80211_key_seq seq;

	ieee80211_get_key_rx_seq(c, row, &seq);
	return brcms_ac_rxfx_pn_seq(seq.ccmp.pn);
}

static void ac_rxf_mac_tell(struct brcms_ac *ac, struct ieee80211_key_conf *c,
			    u8 row, u64 pn)
{
	struct ieee80211_key_seq seq;

	if (!brcms_ac_rxfx_pn_tell(ac_rxf_mac_get(c, row), pn))
		return;
	memset(&seq, 0, sizeof(seq));
	brcms_ac_rxfx_seq_put(pn, seq.ccmp.pn);
	ieee80211_set_key_rx_seq(c, row, &seq);
	ac->rxf.c.mac_told++;
}

/*
 * J9 pass 31: the numbers of slot s (generation gen) with that of row
 * synced from mac80211; NULL when the slot no longer holds that key. *cp:
 * the key conf, for ac_rxf_mac_tell.
 */
static u64 *ac_rxf_row(struct brcms_ac *ac, int s, u16 gen, u8 row,
		       struct ieee80211_key_conf **cp)
{
	struct ieee80211_key_conf *c = ac_rxf_conf(ac, s, gen);
	u64 *last;

	if (!c)
		return NULL;
	last = ac_rxf_pn_state(ac, s, gen);
	if (!last)
		return NULL;
	if (brcms_ac_rxfx_pn_sync(&last[row], ac_rxf_mac_get(c, row)))
		ac->rxf.c.mac_ahead++;
	if (cp)
		*cp = c;
	return last;
}

/*
 * J9 pass 31: pairwise slot of a peer (address 2 of a frame the core did not
 * decrypt), with its generation; -1 when the driver holds no key usable by
 * the receive path for it. Rare (the core decrypts the frames of its peers):
 * the slots are looked through.
 */
static int ac_rxf_peer_slot(struct brcms_ac *ac, const u8 *a2, u16 *gen)
{
	const struct brcms_ac_key *k;
	u16 g;
	int s;

	for (s = AC_KEY_FIRST_PAIR; s < AC_KEY_NSLOT; s++) {
		k = &ac->keys[s];
		g = READ_ONCE(k->gen);
		smp_rmb();
		if (!READ_ONCE(k->rxconf) || READ_ONCE(k->closing))
			continue;
		smp_rmb();	/* addr written before conf and rxconf */
		if (!ether_addr_equal(k->addr, a2))
			continue;
		smp_rmb();
		if (READ_ONCE(k->gen) != g)
			continue;
		*gen = g;
		return s;
	}
	return -1;
}

/*
 * J9 pass 31: protected unicast data (a frame, or a chain) of a peer whose
 * pairwise key is in slot s, not decrypted by the core, about to go to
 * mac80211, which will decrypt it with that key (one pairwise key per
 * station: mac80211 offers Extended Key ID only to drivers without
 * set_key) and check its number against its own. That number is kept
 * right by the fast path (ac_rxf_mac_tell); the driver judges the frame
 * too, without moving any number, and refuses a replay (monitor interfaces
 * only), counted and logged. A frame it cannot judge goes as it is.
 */
static void ac_rxf_nodec(struct brcms_ac *ac, struct sk_buff *skb, int s,
			 u16 gen, u8 row)
{
	const struct ieee80211_hdr *hdr = (void *)skb->data;
	struct brcms_ac_rxf *f = &ac->rxf;
	struct ieee80211_key_conf *c = ac_rxf_conf(ac, s, gen);
	u8 b[IEEE80211_CCMP_HDR_LEN];
	const u8 *p;
	u64 *last, pn, mac, was;
	struct sk_buff *x;
	bool ok;

	last = c ? ac_rxf_pn_state(ac, s, gen) : NULL;
	p = skb_header_pointer(skb, ieee80211_hdrlen(hdr->frame_control),
			       sizeof(b), b);
	if (!last || !p) {
		f->c.nd_unjudged++;
		return;
	}
	pn = brcms_ac_rxfx_pn(p);
	if ((p[3] >> 6) != READ_ONCE(ac->keys[s].keyidx))
		f->c.nd_kid++;
	mac = ac_rxf_mac_get(c, row);
	was = last[row];
	ok = brcms_ac_rxfx_nodec(&last[row], mac, pn);
	if (was != last[row])
		f->c.mac_ahead++;
	f->c.nd_judged++;
	if (ok) {
		f->c.nd_passed++;
		return;
	}
	f->c.nd_refused++;
	for (x = skb; x; x = x->next)
		IEEE80211_SKB_RXCB(x)->flag |= RX_FLAG_ONLY_MONITOR;
	if (f->logged_nodec >= 4)
		return;
	f->logged_nodec++;
	ac_warn(ac, "J9-P31: protected data from %pM not decrypted by the core refused: TID %u (0 for data without QoS), sequence %u, packet number %llu, number of the key %llu (driver's %llu, mac80211's %llu), key ID %u (slot's %u)\n",
		hdr->addr2, row, le16_to_cpu(hdr->seq_ctrl) >> 4, pn,
		last[row], was, mac, p[3] >> 6, READ_ONCE(ac->keys[s].keyidx));
}

/*
 * A frame released by a window, in order (RCU held): its packet number
 * judged, then up with the two flags, or to the slow path. g: the A-MSDU
 * the frame belongs to, cleared by the caller after its last subframe.
 */
static void ac_rxf_judge(struct brcms_ac *ac, struct ieee80211_sta *sta,
			 u8 tid, struct sk_buff *skb,
			 struct brcms_ac_rxfx_pngrp *g)
{
	struct ieee80211_rx_status *rx = IEEE80211_SKB_RXCB(skb);
	struct brcms_ac_rxf *f = &ac->rxf;
	struct ieee80211_sta *give = READ_ONCE(ac_rx_sta) ? sta : NULL;
	struct ieee80211_key_conf *c = NULL;
	u32 m = skb->mark;
	u64 *last, pn;
	int s;

	s = (m >> AC_RXF_M_SLOT_SHIFT) & AC_RXF_M_SLOT_MASK;
	if (!(m & AC_RXF_M_DEC)) {
		/* J9 pass 31: judged in its turn, as the frames around it */
		if (m & AC_RXF_M_NODEC)
			ac_rxf_nodec(ac, skb, s, m & AC_RXF_M_GEN_MASK, tid);
		ac_rxf_unjudged(ac, skb, ac_rxf_slow_name[AC_RXF_S_NODEC]);
		ac_rxf_up_chain(ac, NULL, skb, AC_RXF_S_NODEC);
		return;
	}
	/* J9 pass 31: the number of mac80211 for the key and TID taken first */
	last = ac_rxf_row(ac, s, m & AC_RXF_M_GEN_MASK, tid, &c);
	if (!last)
		f->c.conf_gone++;
	if (!last || !ac_rxf_pn(skb, &pn)) {
		ac_rxf_unjudged(ac, skb, ac_rxf_slow_name[AC_RXF_S_STALE]);
		ac_rxf_up_chain(ac, NULL, skb, AC_RXF_S_STALE);
		return;
	}
	if (!brcms_ac_rxfx_pn_step(&last[tid], pn, g)) {
		f->c.pn_refused++;
		rx->flag &= ~(RX_FLAG_DUP_VALIDATED | RX_FLAG_PN_VALIDATED);
		rx->flag |= RX_FLAG_ONLY_MONITOR;
		ac_rxf_up(ac, NULL, skb);
		return;
	}
	f->c.pn_ok++;
	if (ac_rxf_eapol(skb)) {
		ac_rxf_up_chain(ac, give, skb, AC_RXF_S_EAPOL);
		return;
	}
	if (!(rx->flag & RX_FLAG_MIC_STRIPPED)) {
		if (skb->len < IEEE80211_CCMP_HDR_LEN + IEEE80211_CCMP_MIC_LEN +
			       ieee80211_hdrlen(((struct ieee80211_hdr *)skb->data)->frame_control) ||
		    pskb_trim(skb, skb->len - IEEE80211_CCMP_MIC_LEN)) {
			f->c.mic_trim_fail++;
			ac_rxf_up_chain(ac, give, skb, AC_RXF_S_STALE);
			return;
		}
		rx->flag |= RX_FLAG_MIC_STRIPPED;
	}
	rx->flag |= RX_FLAG_DUP_VALIDATED | RX_FLAG_PN_VALIDATED;
	/*
	 * J9 pass 31: mac80211 checks nothing for this frame and its number
	 * would stay behind; it is told, before the frame goes up, so that its
	 * own check of the frames it decrypts (not decrypted by the core) or
	 * checks (EAPOL, out of the windows) stays right. Only here: the frames
	 * of the slow path move it themselves.
	 */
	ac_rxf_mac_tell(ac, c, tid, pn);
	f->c.fast++;
	ac_rxf_up(ac, give, skb);
}

/* Release queue of a window: entries (chains) laid out subframe by subframe */
static void ac_rxf_out(void *ctx, void *ent, enum brcms_ac_rxfx_rel why)
{
	struct sk_buff_head *q = ctx;
	struct sk_buff *skb = ent, *next;

	if (why == AC_RXFX_REL_FREE) {
		ac_rxf_free_chain(skb);
		return;
	}
	for (; skb; skb = next) {
		next = skb->next;
		skb->next = NULL;
		__skb_queue_tail(q, skb);
	}
}

/* Frames released by a window, in order, outside its lock */
static void ac_rxf_release(struct brcms_ac *ac, struct ieee80211_sta *sta,
			   u8 tid, struct sk_buff_head *q)
{
	struct brcms_ac_rxfx_pngrp g = { false, 0 };
	struct sk_buff *skb;
	bool more;

	while ((skb = __skb_dequeue(q))) {
		more = IEEE80211_SKB_RXCB(skb)->flag & RX_FLAG_AMSDU_MORE;
		ac_rxf_judge(ac, sta, tid, skb, &g);
		if (!more)
			memset(&g, 0, sizeof(g));
	}
}

static void ac_rxf_arm(struct brcms_ac *ac)
{
	struct brcms_ac_rxf *f = &ac->rxf;

	if (atomic_read(&f->held) && !timer_pending(&f->timer))
		mod_timer(&f->timer, jiffies + f->timeo);
}

/* ---------------------------------------------------------------------- */
/* Power save (IEEE80211_HW_AP_LINK_PS)                                    */
/* ---------------------------------------------------------------------- */

static void ac_rxf_sleeper(struct brcms_ac *ac, struct brcms_ac_sta *s,
			   bool asleep)
{
	if (s->asleep == asleep)
		return;
	s->asleep = asleep;
	if (asleep)
		atomic_inc(&ac->ap.sleepers);
	else
		atomic_dec(&ac->ap.sleepers);
	schedule_work(&ac->ap.hf_work);	/* MHF2_TXBCMC_NOW, clean-room spec 19 §3.8 */
}

static void ac_rxf_ps(struct brcms_ac *ac, struct ieee80211_sta *sta,
		      struct sk_buff *skb)
{
	struct ieee80211_hdr *hdr = (void *)skb->data;
	struct brcms_ac_sta *s = (void *)sta->drv_priv;
	struct brcms_ac_rxf *f = &ac->rxf;
	unsigned int act;
	bool start;

	act = brcms_ac_rxfx_ps(le16_to_cpu(hdr->frame_control),
			       is_multicast_ether_addr(hdr->addr1), s->asleep);
	if (!act)
		return;
	if (act & AC_RXFX_PS_POLL) {
		f->c.ps_poll++;
		ieee80211_sta_pspoll(sta);
	}
	if (act & AC_RXFX_PS_UAPSD) {
		/* J9 pass 30, M2: the TID read only from a whole QoS control */
		int q = brcms_ac_rxfx_qos_off(le16_to_cpu(hdr->frame_control),
					      skb_headlen(skb));

		if (q < 0) {
			f->c.ps_short++;
		} else {
			f->c.ps_uapsd++;
			ieee80211_sta_uapsd_trigger(sta, skb->data[q] &
						    IEEE80211_QOS_CTL_TID_MASK);
		}
	}
	if (!(act & (AC_RXFX_PS_SLEEP | AC_RXFX_PS_WAKE)))
		return;
	start = act & AC_RXFX_PS_SLEEP;
	if (start)
		f->c.ps_sleep++;
	else
		f->c.ps_wake++;
	ac_rxf_sleeper(ac, s, start);
	if (ieee80211_sta_ps_transition(sta, start))
		f->c.ps_einval++;	/* mac80211 had it so already */
}

/* ---------------------------------------------------------------------- */
/* Arrival                                                                 */
/* ---------------------------------------------------------------------- */

/* Packet number of a frame out of the windows that the core decrypted */
static void ac_rxf_pn_now(struct brcms_ac *ac, struct sk_buff *skb, int s,
			  u16 gen, u8 tid)
{
	struct brcms_ac_rxfx_pngrp g = { false, 0 };
	struct ieee80211_rx_status *rx;
	u64 *last, pn;

	last = ac_rxf_row(ac, s, gen, tid, NULL);	/* J9 pass 31: synced */
	if (!last)
		return;
	for (; skb; skb = skb->next) {
		if (!ac_rxf_pn(skb, &pn))
			continue;
		if (brcms_ac_rxfx_pn_step(&last[tid], pn, &g))
			continue;
		rx = IEEE80211_SKB_RXCB(skb);
		rx->flag |= RX_FLAG_ONLY_MONITOR;
		ac->rxf.c.pn_refused_now++;
	}
}

/*
 * J9 pass 30, M1: a fragment the core decrypted with a pairwise key (RCU
 * held). The frames of the fast path do not move the last number of
 * mac80211, which judges the first fragment: the driver judges it too,
 * against its own number for the key and TID, and refuses it (monitor
 * interfaces only, as a refused number at the release) when not strictly
 * above, or when it cannot be judged. Never PN_VALIDATED: mac80211 still
 * makes its own check and that of the later fragments.
 */
static void ac_rxf_frag(struct brcms_ac *ac, struct sk_buff *skb, int s,
			u16 gen, u8 tid)
{
	const struct ieee80211_hdr *hdr = (void *)skb->data;
	struct brcms_ac_rxf *f = &ac->rxf;
	u16 fc = le16_to_cpu(hdr->frame_control);
	u16 seq = le16_to_cpu(hdr->seq_ctrl);
	u64 *last, pn = 0, was = 0;
	enum brcms_ac_rxfx_frag r;
	bool nj = false;

	last = ac_rxf_row(ac, s, gen, tid, NULL);	/* J9 pass 31: synced */
	if (!last || !ac_rxf_pn(skb, &pn)) {
		if (seq & IEEE80211_SCTL_FRAG) {
			f->c.frag_later++;
			return;
		}
		f->c.frag_unjudged++;
		nj = true;
		r = AC_RXFX_FRAG_REFUSED;
	} else {
		was = last[tid];
		r = brcms_ac_rxfx_frag(&last[tid], pn, fc, seq);
	}
	switch (r) {
	case AC_RXFX_FRAG_FIRST:
		f->c.frag_first++;
		return;
	case AC_RXFX_FRAG_LATER:
		f->c.frag_later++;
		return;
	case AC_RXFX_FRAG_REFUSED:
		break;
	default:
		return;
	}
	f->c.frag_refused++;
	IEEE80211_SKB_RXCB(skb)->flag |= RX_FLAG_ONLY_MONITOR;
	if (f->logged_frag >= 4)
		return;
	f->logged_frag++;
	ac_warn(ac, "J9-P30-M1: first fragment refused: from %pM TID %u sequence %u, packet number %llu, driver's number %llu%s\n",
		hdr->addr2, tid, seq >> 4, pn, was,
		nj ? " (not judgeable: key replaced or header short)" : "");
}

static void ac_rxf_bar(struct brcms_ac *ac, struct ieee80211_sta *sta,
		       struct sk_buff *skb)
{
	struct brcms_ac_sta *s = (void *)sta->drv_priv;
	struct brcms_ac_rxf *f = &ac->rxf;
	struct brcms_ac_rxf_tid *t;
	struct sk_buff_head q;
	unsigned int n0;
	u8 b[4];
	const u8 *p;
	u16 ctl, ssn;
	int tid;

	f->c.bar++;
	p = skb_header_pointer(skb, 16, sizeof(b), b);
	if (!p) {
		f->c.bar_bad++;
		return;
	}
	ctl = get_unaligned_le16(p);
	ssn = get_unaligned_le16(p + 2) >> 4;
	/* J9 pass 29 (I1): a TID of 8 or more is not that of a window */
	tid = brcms_ac_keyx_bar_tid(ctl);
	if ((ctl & IEEE80211_BAR_CTRL_MULTI_TID) || tid < 0) {
		f->c.bar_bad++;
		return;
	}
	t = rcu_dereference(s->rxf[tid]);
	if (!t)
		return;
	__skb_queue_head_init(&q);
	spin_lock(&t->lock);
	if (t->stopped) {
		spin_unlock(&t->lock);
		return;
	}
	n0 = t->w.n;
	brcms_ac_rxfx_bar(&t->w, ssn, &f->c.w, ac_rxf_out, &q);
	atomic_sub(n0 - t->w.n, &f->held);
	spin_unlock(&t->lock);
	f->c.bar_win++;
	ac_rxf_release(ac, t->sta, t->tid, &q);
}

/* One entry (a frame, or the chain of the subframes of a split A-MSDU) */
static void ac_rxf_frame(struct brcms_ac *ac, struct sk_buff *skb)
{
	struct brcms_ac_rxf *f = &ac->rxf;
	struct ieee80211_hdr *hdr = (void *)skb->data;
	struct ieee80211_rx_status *rx = IEEE80211_SKB_RXCB(skb);
	struct ieee80211_sta *sta, *ssta, *give;
	struct brcms_ac_rxf_tid *t;
	struct sk_buff_head q;
	struct sk_buff *x;
	enum brcms_ac_rxfx_in r;
	enum brcms_ac_rxf_slow why;
	unsigned int n0, n1;
	int slot = -1, tidx, qoff, nslot = -1, nrow = -1;
	u16 gen = 0, ngen = 0, sn;
	__le16 fc;
	u8 tid = 0, *qc;
	u32 m;

	if (skb_headlen(skb) < 16 || (rx->flag & RX_FLAG_FAILED_FCS_CRC)) {
		ac_rxf_up_chain(ac, NULL, skb, AC_RXF_S_OTHER);
		return;
	}
	fc = hdr->frame_control;
	ssta = ac_rxf_slot_sta(ac, skb, &slot, &gen);
	sta = ssta;
	/*
	 * J9 pass 31: protected unicast data that the core did not decrypt (or
	 * whose slot was not trusted), from a peer whose pairwise key is in the
	 * core: judged by ac_rxf_nodec in row nrow before it goes to mac80211
	 * (fragments, TID 8 to 15 and a cut QoS control excepted: mac80211's
	 * own number, kept right by ac_rxf_mac_tell, judges them)
	 */
	if (!ssta && skb_headlen(skb) >= 24 && ieee80211_is_data_present(fc) &&
	    ieee80211_has_protected(fc) && !is_multicast_ether_addr(hdr->addr1))
		nslot = ac_rxf_peer_slot(ac, hdr->addr2, &ngen);
	/* the station by its address, for the windows and power save only */
	if (!sta && !is_multicast_ether_addr(hdr->addr1) &&
	    (ieee80211_is_data(fc) || ieee80211_is_mgmt(fc) ||
	     ieee80211_is_pspoll(fc) || ieee80211_is_back_req(fc)) &&
	    (ac->ap.up || READ_ONCE(f->nsess))) {
		f->c.lookups++;
		sta = ieee80211_find_sta_by_ifaddr(ac->hw, hdr->addr2,
						   hdr->addr1);
		if (sta && ((struct brcms_ac_sta *)sta->drv_priv)->gone)
			sta = NULL;
	}
	/* a PS-Poll has 16 bytes of header: frame control and address 1 read */
	if (sta && ac->ap.up)
		ac_rxf_ps(ac, sta, skb);
	give = READ_ONCE(ac_rx_sta) ? ssta : NULL;

	if (ieee80211_is_back_req(fc)) {
		if (sta)
			ac_rxf_bar(ac, sta, skb);
		ac_rxf_up_chain(ac, NULL, skb, AC_RXF_S_OTHER);
		return;
	}
	/*
	 * J9 pass 30, M2: a QoS data frame whose QoS control is not whole in
	 * the head (16 bytes only are sure here; 32 with four addresses) goes
	 * to the slow path, nothing more read from it
	 */
	qoff = brcms_ac_rxfx_qos_off(le16_to_cpu(fc), skb_headlen(skb));
	if (ieee80211_is_data_qos(fc) && qoff < 0) {
		f->c.qos_short++;
		if (f->logged_short < 4) {
			f->logged_short++;
			ac_warn(ac, "J9-P30-M2: QoS data from %pM with %u bytes in the head, frame control %04x: QoS control not whole, slow path\n",
				hdr->addr2, skb_headlen(skb), le16_to_cpu(fc));
		}
		why = AC_RXF_S_OTHER;
		goto slow;
	}
	if (!ieee80211_is_data_qos(fc) ||
	    (fc & cpu_to_le16(IEEE80211_STYPE_NULLFUNC))) {
		why = AC_RXF_S_OTHER;
		/* non-QoS: row 0, as mac80211; J9 pass 30, M1: fragments too */
		if (ssta && ieee80211_is_data_present(fc)) {
			if (ieee80211_is_frag(hdr))
				ac_rxf_frag(ac, skb, slot, gen, 0);
			else
				ac_rxf_pn_now(ac, skb, slot, gen, 0);
		}
		if (nslot >= 0 && !ieee80211_is_frag(hdr))
			nrow = 0;	/* J9 pass 31 */
		goto slow;
	}
	qc = skb->data + qoff;
	/*
	 * J9 pass 29 (I1): the TID is 4 bits on the air, rxf[] and the packet
	 * numbers have 8: a TID of 8 or more goes to the slow path before any
	 * of them is indexed (no PN check at arrival either)
	 */
	tidx = brcms_ac_keyx_tid(*qc);
	if (tidx < 0) {
		f->c.tid_bad++;
		why = AC_RXF_S_OTHER;
		goto slow;
	}
	tid = tidx;
	if (is_multicast_ether_addr(hdr->addr1)) {
		why = AC_RXF_S_GROUP;
		goto slow;
	}
	if (ieee80211_is_frag(hdr)) {
		/* J9 pass 30, M1: the first fragment judged by the driver too */
		if (ssta)
			ac_rxf_frag(ac, skb, slot, gen, tid);
		why = AC_RXF_S_FRAG;
		goto slow;
	}
	if (nslot >= 0)
		nrow = tid;	/* J9 pass 31 */
	if (!sta) {
		why = AC_RXF_S_NOSTA;
		goto slow;
	}
	t = rcu_dereference(((struct brcms_ac_sta *)sta->drv_priv)->rxf[tid]);
	if (!t || (*qc & IEEE80211_QOS_CTL_ACK_POLICY_MASK) ==
		  IEEE80211_QOS_CTL_ACK_POLICY_NOACK) {
		why = AC_RXF_S_NOSESS;
		goto slow_pn;
	}

	if (ssta)
		m = AC_RXF_M_DEC | (u32)slot << AC_RXF_M_SLOT_SHIFT | gen;
	else if (nslot >= 0)	/* J9 pass 31: judged at its release */
		m = AC_RXF_M_NODEC | (u32)nslot << AC_RXF_M_SLOT_SHIFT | ngen;
	else
		m = 0;
	for (x = skb; x; x = x->next)
		x->mark = m;
	sn = le16_to_cpu(hdr->seq_ctrl) >> 4;
	__skb_queue_head_init(&q);
	spin_lock(&t->lock);
	if (t->stopped) {
		spin_unlock(&t->lock);
		why = AC_RXF_S_NOSESS;
		goto slow_pn;
	}
	n0 = t->w.n;
	r = brcms_ac_rxfx_in(&t->w, sn, skb, jiffies, &f->c.w, ac_rxf_out, &q);
	n1 = t->w.n;
	spin_unlock(&t->lock);
	if (n1 > n0)
		atomic_add(n1 - n0, &f->held);
	else if (n0 > n1)
		atomic_sub(n0 - n1, &f->held);
	switch (r) {
	case AC_RXFX_TAKEN:
		ac_rxf_release(ac, t->sta, tid, &q);
		ac_rxf_arm(ac);
		return;
	case AC_RXFX_PASS:
		why = AC_RXF_S_PASS;
		goto slow_pn;
	default:		/* behind the window, or a place taken */
		ac_rxf_free_chain(skb);
		return;
	}

slow_pn:
	if (ssta) {
		ac_rxf_pn_now(ac, skb, slot, gen, tid);
		goto up;
	}
slow:
	if (nrow >= 0)		/* J9 pass 31: at arrival, out of the windows */
		ac_rxf_nodec(ac, skb, nslot, ngen, nrow);
	ac_rxf_unjudged(ac, skb, ac_rxf_slow_name[why]);	/* J9 pass 30, I3 */
up:
	ac_rxf_up_chain(ac, give, skb, why);
}

/*
 * A frame of the ring for mac80211 (consumed), counted by brcms_ac_rx_hand.
 * The subframes of a split A-MSDU wait for their last one and go as one
 * entry (they are handed back to back, ac_amsdu_up_split).
 */
void brcms_ac_rxf_hand(struct brcms_ac *ac, struct sk_buff *skb)
{
	struct brcms_ac_rxf *f = &ac->rxf;
	struct sk_buff *first, *prev, *x;
	int slot = -1;
	u16 gen;

	rcu_read_lock();
	if (!f->on || !ac->napi_on) {
		/* J9 pass 30, I3: no window, no check of the driver */
		skb->next = NULL;
		ac_rxf_unjudged(ac, skb, "no window");
		ac_rxf_up(ac, READ_ONCE(ac_rx_sta) ?
			  ac_rxf_slot_sta(ac, skb, &slot, &gen) : NULL, skb);
		goto out;
	}
	if (IEEE80211_SKB_RXCB(skb)->flag & RX_FLAG_AMSDU_MORE) {
		__skb_queue_tail(&f->grp, skb);
		goto out;
	}
	if (!skb_queue_empty(&f->grp)) {
		first = __skb_dequeue(&f->grp);
		prev = first;
		while ((x = __skb_dequeue(&f->grp))) {
			prev->next = x;
			prev = x;
		}
		prev->next = skb;
		skb->next = NULL;
		f->c.amsdu_groups++;
		if (!ether_addr_equal(((struct ieee80211_hdr *)first->data)->addr2,
				      ((struct ieee80211_hdr *)skb->data)->addr2))
			f->c.amsdu_bad++;
		skb = first;
	} else {
		skb->next = NULL;
	}
	ac_rxf_frame(ac, skb);
out:
	rcu_read_unlock();
}

/* ---------------------------------------------------------------------- */
/* Release on time: the timer schedules the poll, the poll releases        */
/* ---------------------------------------------------------------------- */

static void ac_rxf_timer(struct timer_list *tl)
{
	struct brcms_ac_rxf *f = timer_container_of(f, tl, timer);
	struct brcms_ac *ac = container_of(f, struct brcms_ac, rxf);

	f->c.timer++;
	WRITE_ONCE(f->due, true);
	if (ac->napi_on)
		napi_schedule(&ac->napi);
}

void brcms_ac_rxf_poll(struct brcms_ac *ac)
{
	struct brcms_ac_rxf *f = &ac->rxf;
	struct brcms_ac_rxf_tid *t;
	struct sk_buff_head q;
	unsigned int n0;
	u32 timeo;

	if (!f->on || !READ_ONCE(f->due))
		return;
	WRITE_ONCE(f->due, false);
	f->c.timed_polls++;
	timeo = msecs_to_jiffies(clamp_t(uint, READ_ONCE(ac_rx_fast_ms), 10, 1000));
	f->timeo = max_t(u32, timeo, 1);
	__skb_queue_head_init(&q);
	rcu_read_lock();
	list_for_each_entry_rcu(t, &f->tids, list) {
		spin_lock(&t->lock);
		if (t->stopped || !t->w.n) {
			spin_unlock(&t->lock);
			continue;
		}
		n0 = t->w.n;
		brcms_ac_rxfx_timeout(&t->w, jiffies, f->timeo, &f->c.w,
				      ac_rxf_out, &q);
		atomic_sub(n0 - t->w.n, &f->held);
		spin_unlock(&t->lock);
		ac_rxf_release(ac, t->sta, t->tid, &q);
	}
	rcu_read_unlock();
	ac_rxf_arm(ac);
}

/* ---------------------------------------------------------------------- */
/* Sessions, stations                                                      */
/* ---------------------------------------------------------------------- */

static void ac_rxf_close(struct brcms_ac *ac, struct brcms_ac_sta *s, u8 tid)
{
	struct brcms_ac_rxf *f = &ac->rxf;
	struct brcms_ac_rxf_tid *t;
	unsigned int n;

	spin_lock_bh(&f->lock);
	t = rcu_dereference_protected(s->rxf[tid], lockdep_is_held(&f->lock));
	if (t) {
		RCU_INIT_POINTER(s->rxf[tid], NULL);
		list_del_rcu(&t->list);
		f->nsess--;
	}
	spin_unlock_bh(&f->lock);
	if (!t)
		return;
	spin_lock_bh(&t->lock);
	t->stopped = true;
	n = t->w.n;
	brcms_ac_rxfx_flush(&t->w, &f->c.w, ac_rxf_out, NULL);
	spin_unlock_bh(&t->lock);
	atomic_sub(n, &f->held);
	f->c.closed++;
	kfree_rcu(t, rcu);
}

int brcms_ac_rxf_ampdu(struct brcms_ac *ac, struct ieee80211_sta *sta, u8 tid,
		       bool start, u16 ssn, u16 size)
{
	struct brcms_ac_sta *s = (void *)sta->drv_priv;
	struct brcms_ac_rxf *f = &ac->rxf;
	struct brcms_ac_rxf_tid *t = NULL;
	unsigned int cap;

	if (!f->on || tid >= 8)
		return 0;
	if (start) {
		if (!size)
			size = 64;
		size = min_t(u16, size, AC_RXFX_WIN_MAX);
		cap = brcms_ac_rxfx_cap(size);
		t = kzalloc(struct_size(t, ent, cap) + cap * sizeof(u32),
			    GFP_KERNEL);
		if (!t) {
			f->c.nomem++;
			return -ENOMEM;
		}
		spin_lock_init(&t->lock);
		t->sta = sta;
		t->tid = tid;
		t->t = (u32 *)&t->ent[cap];
		brcms_ac_rxfx_init(&t->w, ssn, size, t->ent, t->t);
	}
	ac_rxf_close(ac, s, tid);
	if (!start)
		return 0;
	spin_lock_bh(&f->lock);
	list_add_tail_rcu(&t->list, &f->tids);
	rcu_assign_pointer(s->rxf[tid], t);
	f->nsess++;
	spin_unlock_bh(&f->lock);
	f->c.opened++;
	ac_info(ac, "J9-P28: window of %pM TID %u: start %u, %u frames (room %u), released on time after %u ms\n",
		sta->addr, tid, ssn, size, cap,
		clamp_t(uint, READ_ONCE(ac_rx_fast_ms), 10, 1000));
	return 0;
}

/*
 * sta_pre_rcu_remove: the station is out of the hash of mac80211, which
 * waits (synchronize_net) before it frees it. Its slots forget it, its
 * windows close (mac80211 stopped them before; kept as a defence).
 */
void brcms_ac_rxf_sta_gone(struct brcms_ac *ac, struct ieee80211_sta *sta)
{
	struct brcms_ac_sta *s = (void *)sta->drv_priv;
	int k;

	WRITE_ONCE(s->gone, true);
	mutex_lock(&ac->mtx);
	for (k = AC_KEY_FIRST_PAIR; k < AC_KEY_NSLOT; k++) {
		if (READ_ONCE(ac->keys[k].sta) != sta &&
		    !(ac->keys[k].conf &&
		      ether_addr_equal(ac->keys[k].addr, sta->addr)))
			continue;
		WRITE_ONCE(ac->keys[k].sta, NULL);
		/*
		 * J9 pass 31: mac80211 waits for the readers now, and frees the
		 * keys of the station right after their removal, without waiting
		 * again (ieee80211_free_sta_keys): the receive path lets go of
		 * the key conf here.
		 */
		WRITE_ONCE(ac->keys[k].rxconf, NULL);
	}
	mutex_unlock(&ac->mtx);
	for (k = 0; k < 8; k++)
		ac_rxf_close(ac, s, k);
}

/* ---------------------------------------------------------------------- */
/* Registration, statistics                                                */
/* ---------------------------------------------------------------------- */

/* Before ieee80211_register_hw, after the NAPI is set up (ac->rx_napi) */
void brcms_ac_rxf_register(struct brcms_ac *ac)
{
	struct brcms_ac_rxf *f = &ac->rxf;

	spin_lock_init(&f->lock);
	INIT_LIST_HEAD(&f->tids);
	atomic_set(&f->held, 0);
	__skb_queue_head_init(&f->grp);
	timer_setup(&f->timer, ac_rxf_timer, 0);
	f->slot = -1;
	f->timeo = max_t(u32, msecs_to_jiffies(clamp_t(uint, ac_rx_fast_ms,
							10, 1000)), 1);
	ac_rxf_reset(f);
	if (!ac_rx_fast) {
		if (ac_rx_sta)
			ac_info(ac, "J9-P28: ac_rx_sta=1: the station of a frame decrypted with the pairwise key of its sender given to mac80211\n");
		return;
	}
	if (!ac->rx_napi) {
		ac_warn(ac, "J9-P28: ac_rx_fast=1 needs ac_rx_napi: fast receive path off\n");
		return;
	}
	f->on = true;
	ieee80211_hw_set(ac->hw, SUPPORTS_REORDERING_BUFFER);
	ieee80211_hw_set(ac->hw, AP_LINK_PS);
	ac_info(ac, "J9-P28: fast receive path of mac80211: SUPPORTS_REORDERING_BUFFER and AP_LINK_PS declared; windows, duplicates, packet numbers (pairwise keys of the core) and power save done by the driver; release on time after %u ms; station given to mac80211 %s (ac_rx_sta, can change)\n",
		clamp_t(uint, ac_rx_fast_ms, 10, 1000),
		ac_rx_sta ? "on" : "off");
}

/* After ieee80211_unregister_hw: stations and sessions are gone */
void brcms_ac_rxf_unregister(struct brcms_ac *ac)
{
	struct brcms_ac_rxf *f = &ac->rxf;

	timer_shutdown_sync(&f->timer);
	__skb_queue_purge(&f->grp);
	if (f->on && (f->nsess || atomic_read(&f->held)))
		ac_warn(ac, "J9-P28: %u windows and %d frames left at the unregistration\n",
			f->nsess, atomic_read(&f->held));
}

void brcms_ac_rxf_log(struct brcms_ac *ac)
{
	struct brcms_ac_rxf *f = &ac->rxf;
	struct brcms_ac_rxf_cnt *c = &f->c;
	struct brcms_ac_rxfx_cnt *w = &c->w;

	if (!f->on && !READ_ONCE(ac_rx_sta))
		return;
	if (!f->on) {
		ac_info(ac, "J9-P28: %llu ms: station given to mac80211 for %u frames\n",
			div_u64(ktime_get_ns() - c->t0, 1000000), c->sta_given);
		ac_rxf_reset(f);
		return;
	}
	ac_info(ac, "J9-P28: %llu ms: fast (DUP and PN validated) %u; slow: %s %u, %s %u, %s %u, %s %u, %s %u, %s %u, %s %u, %s %u, %s %u; QoS data of TID 8 to 15 (in \"not QoS data\") %u; station given %u, looked up %u\n",
		div_u64(ktime_get_ns() - c->t0, 1000000), c->fast,
		ac_rxf_slow_name[0], c->slow[0], ac_rxf_slow_name[1], c->slow[1],
		ac_rxf_slow_name[2], c->slow[2], ac_rxf_slow_name[3], c->slow[3],
		ac_rxf_slow_name[4], c->slow[4], ac_rxf_slow_name[5], c->slow[5],
		ac_rxf_slow_name[6], c->slow[6], ac_rxf_slow_name[7], c->slow[7],
		ac_rxf_slow_name[8], c->slow[8], c->tid_bad, c->sta_given,
		c->lookups);
	ac_info(ac, "J9-P28-W: released in order %u, pushed out %u, on time %u, by BAR %u, freed at the stop %u; held %u, holes passed %u; dropped late %u, duplicate %u; before the start %u; BARs %u (for a window %u, unreadable %u); split A-MSDUs held whole %u (other sender %u); windows open %u (opened %u, closed %u, no memory %u), frames held now %d; timer %u, polls on time %u\n",
		w->rel[AC_RXFX_REL_ORDER], w->rel[AC_RXFX_REL_OVER],
		w->rel[AC_RXFX_REL_TIMEOUT], w->rel[AC_RXFX_REL_BAR],
		w->rel[AC_RXFX_REL_FREE], w->stored, w->holes, w->old, w->dup,
		w->pass, c->bar, c->bar_win, c->bar_bad, c->amsdu_groups,
		c->amsdu_bad, READ_ONCE(f->nsess), c->opened, c->closed,
		c->nomem, atomic_read(&f->held), c->timer, c->timed_polls);
	ac_info(ac, "J9-P28-N: packet numbers accepted %u, refused at the release %u, refused out of the windows %u, states started for a key %u, MIC not cut %u; power save: asleep %u, awake %u, PS-Poll %u, U-APSD triggers %u, transitions mac80211 already had %u; sleepers now %d; J9 pass 30: first fragments accepted %u, refused %u (of which not judgeable %u), later fragments %u (M1); QoS data with the QoS control cut %u, U-APSD triggers not read %u (M2); split subframes left unchecked, ALLOW_SAME_PN taken off %u (I3); J9 pass 31: not decrypted by the core, from a peer with a key in the core: judged %u, refused %u, passed to mac80211 %u, not judgeable %u, key ID other than the slot's %u; number of mac80211 told by the fast path %u, found above the driver's %u; frames of the windows whose key went %u\n",
		c->pn_ok, c->pn_refused, c->pn_refused_now, c->pn_reset,
		c->mic_trim_fail, c->ps_sleep, c->ps_wake, c->ps_poll,
		c->ps_uapsd, c->ps_einval, atomic_read(&ac->ap.sleepers),
		c->frag_first, c->frag_refused, c->frag_unjudged, c->frag_later,
		c->qos_short, c->ps_short, c->same_pn_cut,
		c->nd_judged, c->nd_refused, c->nd_passed, c->nd_unjudged,
		c->nd_kid, c->mac_told, c->mac_ahead, c->conf_gone);
	ac_rxf_reset(f);
}
