// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: full aggregates in transmission, and the lock of the transmission.
 * Host side only: nothing here writes the core, the microcode or the radio
 * besides the end pointer of a transmit ring (clean-room spec 15 §3.4 point 3). Rates,
 * powers and the content of each frame are those of ac_xmit.c, unchanged.
 *
 * Measured on the "25e" (PC to the phone by the bridge, VHT MCS 9, 80 MHz):
 * 25 frames per aggregate on average for 64 at most, the queue of mac80211
 * almost always empty, two cores 40 % idle, and _raw_spin_lock 11 % of the
 * kernel samples of core 0, in softirq.
 *
 * 1. Depth (ac_tx_depth, writable at any time). The microcode aggregates
 *    the frames it finds in the ring (clean-room spec 20 §2, §3.5); the frames of an
 *    aggregate on the air stay in the ring until their status. The rings
 *    of 64 held 62 frames: about two aggregates of 31. The original driver
 *    lets 256 frames be pending for TID 0, 32 for the others, in rings of
 *    2 048 descriptors (clean-room spec 20 §3.5, clean-room spec 39 §3.1). The rings now have 256
 *    descriptors; ac_tx_depth is the count at which the mac80211 queue of
 *    FIFOs 0 to 3 stops: 8 to 254, default 62 (as before, the thresholds
 *    are checked by hosttest/txpush.c). Above Apple's 32 for the other
 *    TIDs, the same depth is used for every FIFO (choice of the host).
 *
 * 2. Push (ac_tx_push, fixed at the registration). With the handler of
 *    mac80211 (ieee80211_handle_wake_tx_queue), each frame bridged to the
 *    radio is dequeued and posted inside the transmit call of the network
 *    device: under the transmit lock of its queue (the wlan device has no
 *    LLTX, so __dev_queue_xmit takes it, a plain spin_lock) and under the
 *    one lock of the handler (handle_wake_tx_queue_lock, a plain spin_lock
 *    of the hardware), held for the whole loop of dequeues and posts. A
 *    second core forwarding to the same radio, or the wake of the queues
 *    from the statuses, spins on them [DÉDUIT, util.c and dev.c of the
 *    sources: the likely owner of the 11 %, to be confirmed by the profile
 *    with ac_tx_push=2]. And the microcode sees the frames one by one: the
 *    end pointer is written at each one, so an aggregate starts with what
 *    is there when the medium is free.
 *     0  handler of mac80211 (default, behaviour of pass 15);
 *     1  handler of the driver: a request bit per queue, one round at a
 *        time (trylock: a core that finds a round running leaves its
 *        request to it, never spins), the same scheduling calls as
 *        mac80211's handler (ieee80211_txq_schedule_start, next_txq,
 *        tx_dequeue, return_txq), and the end pointer of each FIFO written
 *        once at the end of the round, or every ac_tx_kick_n frames, or
 *        when the queue stops; still in the transmit call;
 *     2  as 1, the round run by a work on system_bh_wq: after the softirq
 *        pass that queued the frames (the NAPI poll of the Ethernet, or
 *        the backlog of RPS), outside the transmit lock of the device;
 *        a work is never run on two cores at once. What the original
 *        driver does (clean-room spec 39 §3.9, clean-room spec 15 §3.4): the frames of one
 *        Ethernet interrupt pass enter its queues, then go to the ring,
 *        the end pointer written at the last.
 *     3  as 2, the work queued on a chosen CPU of system_bh_wq (J9 pass
 *        22): by default the CPU of the interrupt of the radio, read from
 *        its effective affinity at each queueing (a1470-wifi sets it after
 *        the load); ac_tx_push_cpu (0644) fixes one instead. On another CPU
 *        than the caller, the BH workqueue raises it there by an IPI
 *        (irq_work, kick_bh_pool of kernel/workqueue.c). Measured with
 *        mode 2: the work ran on the CPU of the Ethernet interrupt, which
 *        saturated while the CPU of the radios stayed at a third; the copy
 *        of the A-MSDUs of mac80211 (ieee80211_tx_dequeue) is in the round.
 *        Same guarantees as mode 2: the work is one item, never run twice
 *        at once, the round under the trylock of push.lock, the request
 *        bits read again after the unlock; no barrier moved.
 *
 * 3. Counts (ac_agg_stat, writable at any time; J9-P16 lines, debugfs
 *    a1470/txpush): at each post of an aggregatable frame, descriptors in
 *    use, runs ahead of it in the ring, frames left in its mac80211 queue,
 *    AQL airtime pending; at each aggregate status, what closed it
 *    (ac_txpushx.h) and the time from the post of its first frame. The
 *    causes of the epoch flips are counted always (cheap).
 */

#include <linux/bitops.h>
#include <linux/debugfs.h>
#include <linux/cpumask.h>
#include <linux/etherdevice.h>
#include <linux/irq.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/string.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/workqueue.h>
#include <net/mac80211.h>

#include "ac.h"
#include "ac_txpushx.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static uint ac_tx_push;
module_param(ac_tx_push, uint, 0444);
MODULE_PARM_DESC(ac_tx_push,
		 "AC cores: 0 = mac80211 handler for the transmit queues (default); 1 = handler of the driver, one round at a time without spinning, ring end pointer written once per round; 2 = as 1, the round in a BH work, outside the transmit lock of the device; 3 = as 2, the BH work on the CPU of the interrupt of the radio (or ac_tx_push_cpu)");

/* J9 pass 22: CPU of the round of ac_tx_push=3, read at each queueing */
static int ac_tx_push_cpu = -1;
module_param(ac_tx_push_cpu, int, 0644);
MODULE_PARM_DESC(ac_tx_push_cpu,
		 "AC cores, ac_tx_push=3: CPU the round runs on; -1 = the CPU of the interrupt of the radio, read at each queueing (default); a CPU that is not online falls back to it");

static int ac_tx_depth = AC_TXPX_DEPTH_DEF;
module_param(ac_tx_depth, int, 0644);
MODULE_PARM_DESC(ac_tx_depth,
		 "AC cores: descriptors in use at which a data queue stops, 8 to 254 (default 62, as the rings of 64; Apple: 256 for TID 0)");

static uint ac_tx_kick_n = 64;
module_param(ac_tx_kick_n, uint, 0644);
MODULE_PARM_DESC(ac_tx_kick_n,
		 "AC cores, ac_tx_push: ring end pointer written at least every n frames of a round (default 64; 0 = end of the round only; 1 = every frame)");

static bool ac_agg_stat;
module_param(ac_agg_stat, bool, 0644);
MODULE_PARM_DESC(ac_agg_stat,
		 "AC cores: counts of the aggregates in transmission (depth at the post, what closed each aggregate), J9-P16 lines; subframes and bytes per MPDU, J9-P17 lines");

/*
 * J9 pass 17, part A: frames in flight of a data ring bounded by their
 * estimated airtime as well (as AQL does in mac80211), so that the rest
 * waits in the queue of mac80211, where it is joined into A-MSDUs.
 */
static uint ac_tx_airtime;
module_param(ac_tx_airtime, uint, 0644);
MODULE_PARM_DESC(ac_tx_airtime,
		 "AC cores: a data queue also stops when the estimated airtime in its ring reaches this many us (0 = off, default; 500 to 20000), woken at three quarters; ac_tx_depth stays the ceiling");

/*
 * J9 pass 18, part B. A wake of a mac80211 queue runs, in its tasklet,
 * _ieee80211_wake_txqs: for every queue not stopped and every access class
 * of every interface, the fq lock of mac80211 and a walk of the stations
 * (net/mac80211/util.c). That lock is the one the bridge takes to queue a
 * frame (ieee80211_txq_enqueue) and the dequeue takes for each frame: on
 * the "25e", 9 % of the samples spin on it under the wake and 8 % under
 * the enqueue. The driver stops a queue at ac_tx_depth and wakes it 7 under
 * (one stop and one wake per aggregate or so). Three host settings, none
 * of them changes what the radio sends:
 *  - ac_tx_wake_gap: the wake comes that many descriptors under the depth
 *    (default 7, as before; 1 to depth - 1): fewer stops and wakes;
 *  - ac_tx_wake_batch: one wake per status pass, at its end, instead of one
 *    at each status that crosses the threshold (default 0, as before);
 *  - ac_tx_nostop, with ac_tx_push 1 or 2: the mac80211 queues are never
 *    stopped for a full ring (no wake, no _ieee80211_wake_txqs); the round
 *    of the driver leaves a queue whose ring is at its depth, and the
 *    status pass that brings it under the wake threshold asks a new round
 *    (as drivers with their own scheduling do). Frames that reach the
 *    driver outside a round (.tx: management, block ack requests) may then
 *    use the ring up to its size. Default 0.
 */
static int ac_tx_wake_gap = AC_TXPX_WAKE_GAP;
module_param(ac_tx_wake_gap, int, 0644);
MODULE_PARM_DESC(ac_tx_wake_gap,
		 "AC cores: a stopped data queue is woken this many descriptors under ac_tx_depth (default 7, as before; 1 to depth - 1)");

static bool ac_tx_wake_batch;
module_param(ac_tx_wake_batch, bool, 0644);
MODULE_PARM_DESC(ac_tx_wake_batch,
		 "AC cores: wake the mac80211 queues once at the end of a status pass instead of at each status (default 0)");

static bool ac_tx_nostop;
module_param(ac_tx_nostop, bool, 0444);
MODULE_PARM_DESC(ac_tx_nostop,
		 "AC cores, with ac_tx_push 1 or 2: never stop the mac80211 data queues for a full ring; the round leaves the queue and the status pass asks a new one (default 0)");

/*
 * J9 pass 19, part B (clean-room spec 41 §3.7, assertion A10): deposit by lots. The
 * aggregator composes at the preparation that follows a status, with the
 * frames already in the buffer memory of the queue, and the microcode
 * waits only while the queue receives data from the DMA (clean-room spec 41 §0, §3.2):
 * frames posted one by one, with a gap between two, close the aggregate at
 * the first gap. The original driver, while a session has frames in
 * flight, hands frames to the queue only by whole lots (the smaller of the
 * window and of the subframes per aggregate), at once; with nothing in
 * flight, what it has. In the round of the driver (ac_tx_push 1 or 2, not
 * with ac_amsdu_drv), a session with an operational aggregation session:
 *  - nothing in flight: its frames up to a lot, at once;
 *  - frames in flight: a lot only when ieee80211_txq_get_depth shows a whole
 *    one and the ring has room for it under ac_tx_depth; else it waits in
 *    the mac80211 queue;
 *  - a wait longer than ac_tx_lot_us posts what is there (the watchdog of
 *    the original driver, whose period is not known): a timer asks a round,
 *    and each status pass asks one while a session waits.
 * ac_tx_lot: 0 off (default, the push as before), 1 the lot of the session,
 * 2 to 64 a lot of that many frames; at most half of ac_tx_depth. Writable
 * at any time; it only changes when the driver takes frames from mac80211.
 */
static uint ac_tx_lot;
module_param(ac_tx_lot, uint, 0644);
MODULE_PARM_DESC(ac_tx_lot,
		 "AC cores, ac_tx_push 1 or 2: deposit by lots while a session has frames in flight (clean-room spec 41 §3.7): 0 = off (default), 1 = the lot of the session (window, subframes per aggregate), 2 to 64 = that many frames; at most half of ac_tx_depth");

static uint ac_tx_lot_us = 2000;
module_param(ac_tx_lot_us, uint, 0644);
MODULE_PARM_DESC(ac_tx_lot_us,
		 "AC cores, ac_tx_lot: longest wait for a whole lot, us, 100 to 100000 (default 2000); then what is there is posted");

static u32 ac_lot_ns(void)
{
	return clamp_t(u32, READ_ONCE(ac_tx_lot_us), 100, 100000) * 1000;
}

/*
 * J9 pass 20: a session that waits is visited again within ac_tx_lot_us
 * (the timer) or at the next status pass; beyond twice that plus 5 ms of
 * scheduling, it was left without a round.
 */
#define AC_LOT_GAP_SLACK_NS	5000000ull
#define AC_LOT_KEEP		8	/* rounds a queue keeps its mark unvisited */

static u64 ac_lot_gap_ns(void)
{
	return 2ull * ac_lot_ns() + AC_LOT_GAP_SLACK_NS;
}

/* lot mode of the radio now: 0 = off (also without the round of the driver) */
static unsigned int ac_lot_mode(struct brcms_ac *ac)
{
	if (!ac->push.mode || ac->adrv.mode)
		return 0;
	return READ_ONCE(ac_tx_lot);
}

unsigned int brcms_ac_tx_wake_gap(unsigned int lim)
{
	return brcms_ac_txpx_gap(READ_ONCE(ac_tx_wake_gap), lim);
}

bool brcms_ac_tx_wake_batch(void)
{
	return READ_ONCE(ac_tx_wake_batch);
}

u32 brcms_ac_tx_air_lim(void)
{
	u32 v = READ_ONCE(ac_tx_airtime);

	return v ? clamp_t(u32, v, 500, 20000) : 0;
}

unsigned int brcms_ac_tx_lim(int fifo)
{
	return brcms_ac_txpx_lim(READ_ONCE(ac_tx_depth), AC_TX_NDESC, fifo < 4);
}

unsigned int brcms_ac_tx_kick_n(void)
{
	return READ_ONCE(ac_tx_kick_n);
}

bool brcms_ac_agg_stat(void)
{
	return READ_ONCE(ac_agg_stat);
}

/* ---------------------------------------------------------------------- */
/* Arrays of the slots of the rings (J9 pass 16: 256 descriptors)          */
/* ---------------------------------------------------------------------- */

void brcms_ac_tx_slots_free(struct brcms_ac *ac)
{
	struct brcms_ac_txq *tq;
	int f;

	for (f = 0; f < AC_TX_NFIFOS; f++) {
		tq = &ac->txq[f];
		kfree(tq->tp);
		kfree(tq->skb);
		kfree(tq->pa);
		kfree(tq->sess);
		kfree(tq->mt);
		tq->tp = NULL;
		tq->skb = NULL;
		tq->pa = NULL;
		tq->sess = NULL;
		tq->mt = NULL;
	}
}

int brcms_ac_tx_slots_alloc(struct brcms_ac *ac)
{
	struct brcms_ac_txq *tq;
	int f;

	for (f = 0; f < AC_TX_NFIFOS; f++) {
		tq = &ac->txq[f];
		tq->tp = kcalloc(AC_TX_NDESC, sizeof(*tq->tp), GFP_KERNEL);
		tq->skb = kcalloc(AC_TX_NDESC, sizeof(*tq->skb), GFP_KERNEL);
		tq->pa = kcalloc(AC_TX_NDESC, sizeof(*tq->pa), GFP_KERNEL);
		tq->sess = kcalloc(AC_TX_NDESC, sizeof(*tq->sess), GFP_KERNEL);
		tq->mt = kcalloc(AC_TX_NDESC, sizeof(*tq->mt), GFP_KERNEL);
		if (!tq->tp || !tq->skb || !tq->pa || !tq->sess || !tq->mt) {
			brcms_ac_tx_slots_free(ac);
			return -ENOMEM;
		}
	}
	return 0;
}

/* ---------------------------------------------------------------------- */
/* Counts at the post and at the status (txlock held)                     */
/* ---------------------------------------------------------------------- */

/*
 * A frame just posted on slot of tq (used: descriptors in use before it).
 * Its run: a new one when the epoch flipped or the frame is not
 * aggregatable; a run is open while one of its frames is in the ring.
 */
void brcms_ac_push_post(struct brcms_ac *ac, struct brcms_ac_txq *tq,
			struct ieee80211_sta *sta, unsigned int slot,
			unsigned int used, bool agg, bool new_run, u8 tid,
			u16 air)
{
	struct brcms_ac_push_cnt *c = &ac->push.c;
	struct brcms_ac_txmeta *m;
	struct ieee80211_txq *txq;
	unsigned long fc = 0;
	u32 aql;

	if (!tq->mt)
		return;
	m = &tq->mt[slot];
	/* J9 pass 17: airtime in the ring (ac_tx_airtime) */
	m->air = air;
	tq->air += air;
	if (tq->air > c->air_max)
		c->air_max = tq->air;
	if (new_run)
		tq->run++;
	m->run = tq->run;
	m->agg = agg;
	m->t = 0;
	/* J9 pass 19, part B: frames in flight of its session (ac_tx_lot) */
	m->flt = AC_TXPX_FLT_NONE;
	if (agg && sta && tid < IEEE80211_NUM_TIDS && ac_lot_mode(ac)) {
		m->flt = brcms_ac_txpx_flt_add(tq->flt, sta->addr, tid);
		if (m->flt == AC_TXPX_FLT_NONE)
			c->lot_untracked++;
	}
	if (agg && (new_run || !used))
		tq->open_runs++;
	if (!agg || !brcms_ac_agg_stat())
		return;
	m->t = (u32)ktime_get_ns() | 1;
	c->posts++;
	c->ring[brcms_ac_txpx_bin8(used)]++;
	c->runs[min_t(unsigned int, tq->open_runs ? tq->open_runs - 1 : 0, 4)]++;
	txq = sta && tid < IEEE80211_NUM_TIDS ? sta->txq[tid] : NULL;
	if (!txq)
		return;
	ieee80211_txq_get_depth(txq, &fc, NULL);
	c->backlog[brcms_ac_txpx_bin8(fc)]++;
	aql = ieee80211_txq_aql_pending(ac->hw, txq);
	c->aql_sum += aql;
	if (aql > c->aql_max)
		c->aql_max = aql;
}

/* The frame of slot just taken from tq (ac_ring_take) */
void brcms_ac_push_taken(struct brcms_ac *ac, struct brcms_ac_txq *tq,
			 unsigned int slot)
{
	struct brcms_ac_txmeta *m;

	tq->last_slot = slot;
	if (!tq->mt)
		return;
	m = &tq->mt[slot];
	tq->air -= min_t(u32, tq->air, m->air);	/* J9 pass 17 */
	m->air = 0;
	if (m->flt != AC_TXPX_FLT_NONE) {	/* J9 pass 19, ac_tx_lot */
		brcms_ac_txpx_flt_del(tq->flt, m->flt);
		m->flt = AC_TXPX_FLT_NONE;
	}
	if (!m->agg || !tq->open_runs)
		return;
	/* its run ends here if nothing of it is left behind */
	if (tq->in == tq->out || !tq->mt[tq->in].agg ||
	    tq->mt[tq->in].run != m->run)
		tq->open_runs--;
}

/*
 * bytes: of the aggregate (subframes, delimiters, padding); gap: bin of
 * brcms_ac_txpx_bin_gap for a close "other" (-1: none); lat_us: interrupt
 * to the status processing (U32_MAX: unknown). J9 pass 17.
 */
void brcms_ac_push_close(struct brcms_ac *ac, unsigned int cause,
			 unsigned int got, u32 age_us, u32 bytes, int gap,
			 u32 lat_us, u32 next_sub)
{
	struct brcms_ac_push_cnt *c = &ac->push.c;

	BUILD_BUG_ON(ARRAY_SIZE(c->close) != AC_TXPX_CL_N);
	BUILD_BUG_ON(ARRAY_SIZE(c->close_b) != AC_TXPX_CL_N);
	if (cause >= AC_TXPX_CL_N)
		cause = AC_TXPX_CL_OTHER;
	c->aggs++;
	c->agg_frames += got;
	c->close[cause]++;
	c->close_n[cause] += got;
	c->age_sum += age_us;
	if (age_us > c->age_max)
		c->age_max = age_us;
	c->close_b[cause] += bytes;
	c->agg_bin[brcms_ac_txpx_bin_agg(bytes)]++;
	if (gap >= 0 && gap < (int)ARRAY_SIZE(c->other_gap))
		c->other_gap[gap]++;
	if (lat_us != U32_MAX) {
		c->irq_n++;
		c->irq_lat_sum += lat_us;
		if (lat_us > c->irq_lat_max)
			c->irq_lat_max = lat_us;
	}
	/* J9 pass 18, part A: around 64 KiB */
	BUILD_BUG_ON(ARRAY_SIZE(c->big_by) != AC_TXPX_CL_N);
	if (bytes > AC_TXPX_HT_MAX)
		c->big_by[cause]++;
	if (cause != AC_TXPX_CL_OTHER)
		return;
	c->o64[brcms_ac_txpx_bin_64k(bytes)]++;
	if (next_sub && bytes + next_sub > AC_TXPX_HT_MAX) {
		c->o_next64++;
		if (bytes <= AC_TXPX_HT_MAX)
			c->o_next64_in++;
	}
}

/*
 * J9 pass 17, part 0: a QoS data frame to one peer about to be posted on a
 * data FIFO (wh: 802.11 frame of blen bytes, no FCS, no MIC of the core).
 * Its subframes: 1, or those of its A-MSDU (bit 7 of the QoS control), by
 * mac80211 (ac_amsdu_tx) or by the driver (ac_amsdu_drv). Outside txlock:
 * a unit off is possible between two paths.
 */
void brcms_ac_push_msdu(struct brcms_ac *ac, const u8 *wh, unsigned int blen,
			bool by_drv, unsigned int nsub)
{
	struct brcms_ac_push_cnt *c = &ac->push.c;
	const struct ieee80211_hdr *h = (const void *)wh;
	unsigned int n = 1, hl;
	u16 lens[1];

	if (blen < 26 || !ieee80211_is_data_qos(h->frame_control) ||
	    ieee80211_is_qos_nullfunc(h->frame_control) ||
	    is_multicast_ether_addr(h->addr1))
		return;
	hl = ieee80211_hdrlen(h->frame_control);
	if (ieee80211_has_protected(h->frame_control))
		hl += IEEE80211_CCMP_HDR_LEN;
	if (blen < hl)
		return;
	if (*ieee80211_get_qos_ctl((struct ieee80211_hdr *)h) &
	    IEEE80211_QOS_CTL_A_MSDU_PRESENT) {
		/* J9 pass 17b: on several descriptors, the count is known */
		n = nsub ? nsub :
		    brcms_ac_txpx_amsdu_walk(wh + hl, blen - hl, lens, 0);
		if (by_drv)
			c->m_by_drv++;
		else
			c->m_by_mac++;
		if (!n)		/* not as the norm: counted with the singles */
			n = 1;
	}
	c->m_posts++;
	c->m_sub[min(n, 4u) - 1]++;
	c->m_bytes += blen;
	c->m_bin[brcms_ac_txpx_bin_mpdu(blen)]++;
}

/*
 * J9 pass 17b, question 1 of the pass: who computed the TCP checksum before
 * the driver. skb->ip_summed of each MSDU as it reaches the driver: a
 * segment that the stack checksummed in software on the way (GSO without
 * a checksum feature, skb_checksum_help) arrives as none; one whose
 * checksum was checked on reception (GRO) and left as it is, unnecessary;
 * partial would ask the driver to compute it (never: the interface offers
 * no checksum feature). Counted for QoS data on FIFOs 0 to 3, with
 * ac_agg_stat.
 */
void brcms_ac_push_cs(struct brcms_ac *ac, const struct sk_buff *skb,
		      unsigned int nseg)
{
	struct brcms_ac_push_cnt *c = &ac->push.c;
	const struct sk_buff *s;

	for (s = skb; s; s = s->next)
		c->m_cs[s->ip_summed & 3]++;
	/* J9 pass 27: the MSDUs of an A-MSDU of mac80211 on its frag_list */
	skb_walk_frags(skb, s)
		c->m_cs[s->ip_summed & 3]++;
	if (nseg > 1) {
		c->m_zc++;
		c->m_zc_desc += nseg;
	}
}

/* ---------------------------------------------------------------------- */
/* Push of the driver (ac_tx_push 1 and 2)                                 */
/* ---------------------------------------------------------------------- */

/* One frame of a round, without A-MSDU of the driver, timed by ac_tx_prof */
static void ac_push_one(struct brcms_ac *ac, struct ieee80211_txq *txq,
			struct sk_buff *skb)
{
	u64 t = unlikely(brcms_ac_tx_prof()) ? ktime_get_ns() : 0;

	brcms_ac_xmit_ex(ac, txq->sta, skb, true);
	if (unlikely(t)) {
		t = ktime_get_ns() - t;
		ac->txp.xmit++;
		ac->txp.xmit_ns += t;
		if (t > ac->txp.xmit_max)
			ac->txp.xmit_max = t;
	}
}

/*
 * J9 pass 19, part B: lot of the session of txq (0: no lot rule for it, the
 * push as before).
 */
static unsigned int ac_lot_size(struct brcms_ac *ac, struct ieee80211_txq *txq,
				u8 q, unsigned int mode)
{
	unsigned int win = 0, maxn;

	/* J9 pass 20: TIDs 0 to 7 only, the marks of the session (ac.h) */
	if (!mode || !txq->sta || txq->tid >= 8)
		return 0;
	maxn = brcms_ac_ampdu_lot_n(ac, txq->sta, txq->tid, &win);
	if (!maxn)
		return 0;
	return brcms_ac_txpx_lot_size(mode, win, maxn,
				      brcms_ac_tx_lim(AC_Q2FIFO(q)));
}

/*
 * J9 pass 19, part B: the frames of the session of txq under the lot rule
 * (brcms_ac_txpx_lot_take), lot after lot while the rule allows. *held: the
 * session waits for a lot; *full: the ring is at its depth (ac_tx_nostop).
 * Returns the frames posted.
 */
static unsigned int ac_lot_txq(struct brcms_ac *ac, u8 q,
			       struct ieee80211_txq *txq, unsigned int lot,
			       bool *held, bool *full)
{
	struct brcms_ac_push_cnt *c = &ac->push.c;
	struct brcms_ac_sta *s = (void *)txq->sta->drv_priv;
	int fifo = AC_Q2FIFO(q);
	struct brcms_ac_txq *tq = &ac->txq[fifo];
	unsigned int n = 0, lim = brcms_ac_tx_lim(fifo), infl, used, room, take;
	unsigned int k, *kind_f;
	u8 tid = txq->tid;
	struct brcms_ac_txpx_lotmark *mk = &s->lot_m[tid];
	struct sk_buff *skb;
	unsigned long fc;
	u64 now, age, gap;
	bool expired;
	int mr;

	c->lot_visits++;
	for (;;) {
		if (ac->push.nostop && READ_ONCE(tq->stopped)) {
			*full = true;
			break;
		}
		/*
		 * J9 pass 20: the visit is recorded first. A mark left from
		 * another generation of the rule (ac_tx_lot turned off then on,
		 * radio stopped) is dropped: in pass 19 it gave "longest"
		 * waits of 3.8 s and 1.2 s, the age of a mark of the previous
		 * phase taken modulo 2^32 ns. A session found waiting without
		 * a visit for longer than the bound is counted and posts what
		 * is there.
		 */
		now = ktime_get_ns();
		mr = brcms_ac_txpx_mark_visit(mk, now, ac->push.lot_gen,
					      ac_lot_gap_ns(), &age, &gap);
		if (mr == AC_TXPX_MARK_GEN)
			c->lot_gen_drop++;
		if (mr == AC_TXPX_MARK_GAP) {
			c->lot_gap++;
			if (div_u64(gap, 1000) > c->lot_gap_max)
				c->lot_gap_max = min_t(u64, div_u64(gap, 1000),
						       U32_MAX);
		}
		fc = 0;
		ieee80211_txq_get_depth(txq, &fc, NULL);
		if (!fc) {
			brcms_ac_txpx_mark_clear(mk);
			break;
		}
		spin_lock_bh(&ac->txlock);
		infl = brcms_ac_txpx_flt_count(tq->flt, txq->sta->addr, tid);
		used = (tq->out + AC_TX_NDESC - tq->in) % AC_TX_NDESC;
		spin_unlock_bh(&ac->txlock);
		room = used < lim ? lim - used : 0;
		expired = mr == AC_TXPX_MARK_GAP ||
			  (mr == AC_TXPX_MARK_OK && age >= ac_lot_ns());
		take = brcms_ac_txpx_lot_take(lot, infl, fc, room, expired);
		if (!take) {
			brcms_ac_txpx_mark_hold(mk, now);
			c->lot_wait++;
			if (fc >= lot)
				c->lot_wait_room++;
			*held = true;
			break;
		}
		if (mr == AC_TXPX_MARK_OK && div_u64(age, 1000) > c->lot_wait_max)
			c->lot_wait_max = min_t(u64, div_u64(age, 1000), U32_MAX);
		brcms_ac_txpx_mark_clear(mk);
		if (!infl) {
			c->lot_now++;
			kind_f = &c->lot_now_f;
		} else if (fc >= lot && room >= lot) {
			c->lot_full++;
			kind_f = &c->lot_full_f;
		} else {
			c->lot_forced++;
			kind_f = &c->lot_forced_f;
		}
		for (k = 0; k < take; k++) {
			if (ac->push.nostop && READ_ONCE(tq->stopped)) {
				*full = true;
				break;
			}
			skb = ieee80211_tx_dequeue(ac->hw, txq);
			if (!skb)
				break;
			ac_push_one(ac, txq, skb);
		}
		*kind_f += k;
		n += k;
		if (k < take)
			break;
	}
	return n;
}

/*
 * One scheduling round of queue q, as ieee80211_handle_wake_tx_queue does
 * it, the frames posted with their end pointer deferred. Returns the frames
 * posted.
 */
static unsigned int ac_push_round(struct brcms_ac *ac, u8 q)
{
	struct brcms_ac_push_cnt *c = &ac->push.c;
	struct ieee80211_hw *hw = ac->hw;
	struct ieee80211_txq *txq;
	struct sk_buff *skb;
	unsigned long fc;
	unsigned int n = 0, lot, lmode = ac_lot_mode(ac), lots = 0;
	bool full = false, held = false;
	struct brcms_ac_sta *s;
	u64 t;

	/*
	 * J9 pass 20: a new generation of the lot rule when its mode changed
	 * since the last round (under the lock of the push): every mark of
	 * before is dropped at its next visit.
	 */
	if (unlikely(lmode != ac->push.lot_mode_last)) {
		ac->push.lot_mode_last = lmode;
		ac->push.lot_gen++;
	}
	ieee80211_txq_schedule_start(hw, q);
	while (!full && (txq = ieee80211_next_txq(hw, q))) {
		/* J9 pass 19, part B: a session under the lot rule */
		lot = ac_lot_size(ac, txq, q, lmode);
		if (lot) {
			lots++;
			n += ac_lot_txq(ac, q, txq, lot, &held, &full);
		} else {
			/*
			 * J9 pass 20: a session outside the rule (rule off, no
			 * aggregation session) keeps no mark
			 */
			s = txq->sta && txq->tid < 8 ?
			    (void *)txq->sta->drv_priv : NULL;
			if (unlikely(s && s->lot_m[txq->tid].t0)) {
				brcms_ac_txpx_mark_clear(&s->lot_m[txq->tid]);
				c->lot_out++;
			}
		}
		if (!lot) for (;;) {
			/*
			 * J9 pass 18, ac_tx_nostop: the ring of the queue at its
			 * depth, the queue is left with its frames; the status
			 * pass that brings the ring under the wake threshold
			 * asks a new round (brcms_ac_push_status_end).
			 */
			if (ac->push.nostop &&
			    READ_ONCE(ac->txq[AC_Q2FIFO(q)].stopped)) {
				full = true;
				break;
			}
			skb = ieee80211_tx_dequeue(hw, txq);
			if (!skb)
				break;
			t = unlikely(brcms_ac_tx_prof()) ? ktime_get_ns() : 0;
			/*
			 * J9 pass 17, part B: with ac_amsdu_drv, the frame
			 * may join the A-MSDU held open for its FIFO
			 * (ac_txamsdu.c); n counts the frames posted.
			 */
			if (ac->adrv.mode) {
				n += brcms_ac_adrv_feed(ac, txq, skb);
			} else {
				brcms_ac_xmit_ex(ac, txq->sta, skb, true);
				n++;
			}
			if (unlikely(t)) {
				/* J9 pass 7: as ac_op_tx */
				t = ktime_get_ns() - t;
				ac->txp.xmit++;
				ac->txp.xmit_ns += t;
				if (t > ac->txp.xmit_max)
					ac->txp.xmit_max = t;
			}
		}
		/* why the queue was left (point 3 of part A) */
		fc = 0;
		ieee80211_txq_get_depth(txq, &fc, NULL);
		if (!fc)
			c->end_empty++;
		else if (!ieee80211_txq_airtime_check(hw, txq))
			c->end_aql++;
		else
			c->end_stop++;
		ieee80211_return_txq(hw, txq, false);
	}
	ieee80211_txq_schedule_end(hw, q);
	/*
	 * J9 pass 19, part B: a session of q waits for a lot. A status pass
	 * asks a round while it waits (brcms_ac_push_lot_status), the timer
	 * after ac_tx_lot_us. A round cut short by a full ring keeps the mark
	 * it had (its waiting sessions were not visited).
	 */
	/*
	 * J9 pass 20: a round of a waiting queue may visit no session under
	 * the rule, when mac80211 does not hand the waiting one out (AQL,
	 * airtime deficit of ieee80211_next_txq). Clearing the mark of the
	 * queue then stopped the timer, and the session waited for the next
	 * frame of the stack. The mark is kept for AC_LOT_KEEP such rounds.
	 */
	if (!held && !full && !lots && lmode &&
	    (ac->push.lot_held & BIT(q)) && ac->push.lot_keep[q] < AC_LOT_KEEP) {
		ac->push.lot_keep[q]++;
		c->lot_keep++;
		held = true;
	} else if (held) {
		ac->push.lot_keep[q] = 0;
	}
	if (held) {
		WRITE_ONCE(ac->push.lot_held, ac->push.lot_held | BIT(q));
		if (!hrtimer_active(&ac->push.lot_timer))
			hrtimer_start(&ac->push.lot_timer,
				      ns_to_ktime(ac_lot_ns()), HRTIMER_MODE_REL);
	} else if (!full) {
		WRITE_ONCE(ac->push.lot_held, ac->push.lot_held & ~BIT(q));
		ac->push.lot_keep[q] = 0;
	}
	return n;
}

/*
 * J9 pass 19, part B: end of a status pass (interrupt thread). Frames came
 * back, so a session that waits for a lot may now have nothing in flight,
 * or room in the ring: a round is asked for its queue at the end of the
 * pass (brcms_ac_push_status_end).
 */
void brcms_ac_push_lot_status(struct brcms_ac *ac)
{
	u8 h = READ_ONCE(ac->push.lot_held);

	if (!h)
		return;
	ac->push.txw_round |= h;
	ac->push.c.lot_st++;
}

/* J9 pass 19, part B: ac_tx_lot_us elapsed with a session waiting */
static enum hrtimer_restart ac_lot_timer_fn(struct hrtimer *t)
{
	struct brcms_ac *ac = container_of(t, struct brcms_ac, push.lot_timer);
	struct brcms_ac_push *p = &ac->push;
	u8 h = READ_ONCE(p->lot_held);
	unsigned int q;

	if (!h || !p->mode)
		return HRTIMER_NORESTART;
	p->c.lot_timer++;
	for (q = 0; q < IEEE80211_NUM_ACS; q++)
		if (h & BIT(q))
			set_bit(q, &p->req);
	smp_mb__after_atomic();
	brcms_ac_push_queue(ac);	/* J9 pass 22 */
	return HRTIMER_NORESTART;
}

/*
 * J9 pass 22: first CPU of the effective affinity of the interrupt of the
 * radio (-1: none). Read without a lock: a1470-wifi may move it at any
 * time, and a torn read only gives another valid CPU or none.
 */
static int ac_push_irq_cpu(struct brcms_ac *ac)
{
	const struct cpumask *m = irq_get_effective_affinity_mask(ac->core->irq);
	unsigned int cpu;

	if (!m)
		return -1;
	cpu = cpumask_first(m);
	return cpu < nr_cpu_ids ? (int)cpu : -1;
}

/*
 * J9 pass 22: the work of the round queued. Modes 0 to 2 as before
 * (queue_work: the current CPU); mode 3 on the CPU of brcms_ac_txpx_push_cpu.
 * Any context (hard interrupt of the timer, interrupt thread, BH, process).
 * A refused queueing leaves the requests to the pending work, as before.
 */
void brcms_ac_push_queue(struct brcms_ac *ac)
{
	struct brcms_ac_push *p = &ac->push;
	struct brcms_ac_push_cnt *c = &p->c;
	int cpu = -1, irq, here;
	bool ok;

	if (p->mode == 3) {
		irq = ac_push_irq_cpu(ac);
		cpu = brcms_ac_txpx_push_cpu(READ_ONCE(ac_tx_push_cpu), irq,
					     cpumask_bits(cpu_online_mask)[0]);
		WRITE_ONCE(p->irq_cpu, irq);
		WRITE_ONCE(p->tgt, cpu);
		if (cpu < 0)
			c->wq_fallback++;
	}
	here = get_cpu();
	if (cpu >= 0)
		ok = queue_work_on(cpu, system_bh_wq, &p->work);
	else
		ok = queue_work(system_bh_wq, &p->work);
	put_cpu();
	if (!ok) {
		c->wq_busy++;
		return;
	}
	if (cpu < 0)
		cpu = here;
	c->wq_ok[brcms_ac_txpx_cpu_bin(cpu)]++;
	if (cpu != here)
		c->wq_remote++;
}

/*
 * Rounds while requests come. A core that finds the lock taken leaves:
 * the holder reads the request bits again after its unlock (full barrier
 * on both sides), so no request is lost.
 */
static void ac_push_run(struct brcms_ac *ac)
{
	struct brcms_ac_push *p = &ac->push;
	unsigned long req;
	unsigned int n, q;

	local_bh_disable();
	for (;;) {
		if (!spin_trylock(&p->lock)) {
			p->c.missed++;
			break;
		}
		n = 0;
		while ((req = xchg(&p->req, 0)))
			for_each_set_bit(q, &req, IEEE80211_NUM_ACS)
				n += ac_push_round(ac, q);
		/* J9 pass 17: the open A-MSDUs, kept or posted */
		if (ac->adrv.mode)
			n += brcms_ac_adrv_round_end(ac);
		if (n)
			brcms_ac_tx_kick(ac);
		p->c.rounds++;
		/* J9 pass 22: BH off, the CPU is stable */
		p->c.round_on[brcms_ac_txpx_cpu_bin(smp_processor_id())]++;
		p->c.frames += n;
		p->c.per_round[brcms_ac_txpx_bin8(n)]++;
		spin_unlock(&p->lock);
		smp_mb();
		if (!READ_ONCE(p->req))
			break;
		p->c.reruns++;
	}
	local_bh_enable();
}

static void ac_push_work(struct work_struct *w)
{
	struct brcms_ac *ac = container_of(w, struct brcms_ac, push.work);
	struct brcms_ac_push *p = &ac->push;
	int cpu = smp_processor_id(), tgt;	/* a BH work: CPU stable */

	/* J9 pass 22: where the work runs */
	p->c.run_on[brcms_ac_txpx_cpu_bin(cpu)]++;
	tgt = READ_ONCE(p->tgt);
	if (p->mode == 3 && tgt >= 0 && cpu != tgt)
		p->c.run_off++;
	if (!p->mode) {
		/*
		 * J9 pass 17, ac_tx_push=0: only asked by a status for the
		 * open A-MSDUs of the driver (posted at once, not deferred)
		 */
		local_bh_disable();
		spin_lock(&p->lock);
		brcms_ac_adrv_round_end(ac);
		spin_unlock(&p->lock);
		local_bh_enable();
		return;
	}
	ac_push_run(ac);
}

/* .wake_tx_queue of the driver: mac80211's handler unless ac_tx_push */
void brcms_ac_wake_tx_queue(struct ieee80211_hw *hw, struct ieee80211_txq *txq)
{
	struct brcms_ac *ac = hw->priv;
	struct brcms_ac_push *p = &ac->push;
	bool full = txq->ac < IEEE80211_NUM_ACS &&
		    READ_ONCE(ac->txq[AC_Q2FIFO(txq->ac)].stopped);

	/* J9 pass 18, part B: how often mac80211 calls, ring full or not */
	if (unlikely(brcms_ac_agg_stat())) {
		p->c.wtq++;
		p->c.wtq_full += full;
	}
	if (!p->mode && !ac->adrv.mode) {
		ieee80211_handle_wake_tx_queue(hw, txq);
		return;
	}
	if (!p->mode) {
		/*
		 * J9 pass 17, ac_amsdu_drv with ac_tx_push=0: the handler of
		 * mac80211 as before, its .tx calls feeding the A-MSDUs of the
		 * driver on this CPU (brcms_ac_adrv_tx); the open ones are
		 * kept or posted once its loop is over. push.lock is taken
		 * before mac80211's own lock of the handler, always in this
		 * order.
		 */
		local_bh_disable();
		spin_lock(&p->lock);
		WRITE_ONCE(p->owner, smp_processor_id() + 1);
		ieee80211_handle_wake_tx_queue(hw, txq);
		brcms_ac_adrv_round_end(ac);
		WRITE_ONCE(p->owner, 0);
		spin_unlock(&p->lock);
		local_bh_enable();
		return;
	}
	p->c.wakes++;
	set_bit(txq->ac, &p->req);
	smp_mb__after_atomic();
	/*
	 * J9 pass 18, ac_tx_nostop: the ring of this queue is at its depth,
	 * so frames are in flight and a status pass will ask the round of
	 * this queue once it is under the wake threshold (it sets the request
	 * bit itself): nothing to run now. The bit set above is harmless.
	 */
	if (p->nostop && READ_ONCE(ac->txq[AC_Q2FIFO(txq->ac)].stopped))
		return;
	if (p->mode >= 2)
		brcms_ac_push_queue(ac);	/* J9 pass 22: mode 3 on its CPU */
	else
		ac_push_run(ac);
}

/* Before ieee80211_register_hw: the mode fixed for the radio */
void brcms_ac_push_register(struct brcms_ac *ac)
{
	struct brcms_ac_push *p = &ac->push;

	spin_lock_init(&p->lock);
	INIT_WORK(&p->work, ac_push_work);
	p->req = 0;
	p->owner = 0;		/* J9 pass 17 */
	p->tfs_t = 0;
	p->mode = brcms_ac_txpx_push_mode(ac_tx_push);	/* J9 pass 22: 0 to 3 */
	p->tgt = -1;
	p->irq_cpu = -1;
	/* J9 pass 18: only with the round of the driver */
	p->nostop = ac_tx_nostop && p->mode;
	p->txw_pend = 0;
	p->txw_round = 0;
	/* J9 pass 19, part B */
	p->lot_held = 0;
	p->lot_gen = 1;		/* J9 pass 20: marks of fresh stations are 0 */
	p->lot_mode_last = 0;
	memset(p->lot_keep, 0, sizeof(p->lot_keep));
	hrtimer_setup(&p->lot_timer, ac_lot_timer_fn, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL);
	if (ac_tx_lot && !p->mode)
		ac_info(ac, "J9-P19: ac_tx_lot needs ac_tx_push 1 or 2 (and no ac_amsdu_drv): no lot\n");
	if (ac_tx_nostop && !p->mode)
		ac_info(ac, "J9-P18: ac_tx_nostop needs ac_tx_push 1 or 2: ignored, the queues stop as before\n");
	if (p->nostop)
		ac_info(ac, "J9-P18: data queues of mac80211 never stopped for a full ring (ac_tx_nostop): the round leaves a queue at %u in use, a status pass asks a new round at %u; frames outside a round may use the ring up to %u\n",
			brcms_ac_tx_lim(0),
			brcms_ac_tx_lim(0) - brcms_ac_tx_wake_gap(brcms_ac_tx_lim(0)),
			AC_TX_NDESC - 2);
	brcms_ac_push_reset(ac);
	if (p->mode || ac_tx_depth != AC_TXPX_DEPTH_DEF || ac_agg_stat ||
	    ac_tx_wake_gap != AC_TXPX_WAKE_GAP || ac_tx_wake_batch)
		ac_info(ac, "J9-P16: transmit queues pushed by %s; rings of %u descriptors, data queues stopped at %u in use (ac_tx_depth), woken at %u; end pointer %s; aggregate counts %s\n",
			p->mode == 3 ? "the driver, in a BH work on the CPU of the interrupt of the radio or ac_tx_push_cpu (ac_tx_push=3)" :
			p->mode == 2 ? "the driver, in a BH work (ac_tx_push=2)" :
			p->mode == 1 ? "the driver, in place (ac_tx_push=1)" :
			"mac80211 (ac_tx_push=0)",
			AC_TX_NDESC, brcms_ac_tx_lim(0),
			brcms_ac_tx_lim(0) - brcms_ac_tx_wake_gap(brcms_ac_tx_lim(0)),
			p->mode ? "written once per round (ac_tx_kick_n)" :
			"written at each frame",
			ac_agg_stat ? "on (ac_agg_stat=1)" : "off");
	if (brcms_ac_tx_air_lim())
		ac_info(ac, "J9-P17: data queues also stopped at %u us of estimated airtime in their ring (ac_tx_airtime), woken at three quarters; writable at any time\n",
			brcms_ac_tx_air_lim());
}

/*
 * J9 pass 18, part B: end of a status pass (interrupt thread, no lock
 * held). FIFOs whose wake was deferred (ac_tx_wake_batch): woken now unless
 * a post stopped them again in between. Queues whose ring came under the
 * wake threshold with ac_tx_nostop: a round asked for them.
 */
void brcms_ac_push_status_end(struct brcms_ac *ac)
{
	struct brcms_ac_push *p = &ac->push;
	unsigned int f, nw = 0;
	u8 pend = p->txw_pend, round = p->txw_round;
	bool again;

	p->txw_pend = 0;
	p->txw_round = 0;
	for (f = 0; f < 4 && pend; f++) {
		if (!(pend & BIT(f)))
			continue;
		spin_lock_bh(&ac->txlock);
		again = ac->txq[f].stopped;
		spin_unlock_bh(&ac->txlock);
		if (again || READ_ONCE(ac->tx_hold)) {
			p->c.wk_skip++;
			continue;
		}
		p->c.wk_pass++;
		nw++;
		ieee80211_wake_queue(ac->hw, AC_FIFO2Q(f));
	}
	if (nw > 1)
		p->c.pass_multi++;
	if (!round)
		return;
	if (p->nostop)		/* J9 pass 19: rounds of ac_tx_lot counted apart */
		p->c.wk_round++;
	for (f = 0; f < IEEE80211_NUM_ACS; f++)
		if (round & BIT(f))
			set_bit(f, &p->req);
	smp_mb__after_atomic();
	if (p->mode >= 2)
		brcms_ac_push_queue(ac);	/* J9 pass 22: mode 3 on its CPU */
	else
		ac_push_run(ac);
}

/*
 * J9 pass 18, ac_tx_nostop: after the rings were flushed or a hold
 * released, every queue gets a round (a queue left full is not marked for
 * a wake by mac80211, its frames would wait for the next enqueue).
 */
void brcms_ac_push_kick_all(struct brcms_ac *ac)
{
	struct brcms_ac_push *p = &ac->push;

	/* J9 pass 19: also with ac_tx_lot, whose sessions may wait */
	if ((!p->nostop && !ac_lot_mode(ac)) || !ac->hw_up)
		return;
	set_bit(0, &p->req);
	set_bit(1, &p->req);
	set_bit(2, &p->req);
	set_bit(3, &p->req);
	smp_mb__after_atomic();
	brcms_ac_push_queue(ac);	/* J9 pass 22: mode 3 on its CPU */
}

/* Stop of the radio, unregistration: no round left running */
void brcms_ac_push_stop(struct brcms_ac *ac)
{
	/* J9 pass 19: the timer of ac_tx_lot first, it queues the work */
	hrtimer_cancel(&ac->push.lot_timer);
	/* J9 pass 17: the work also runs for the A-MSDUs, in any mode */
	cancel_work_sync(&ac->push.work);
	WRITE_ONCE(ac->push.req, 0);
	brcms_ac_adrv_drain(ac, NULL, false);	/* J9 pass 17: freed */
	cancel_work_sync(&ac->push.work);
	WRITE_ONCE(ac->push.req, 0);
	hrtimer_cancel(&ac->push.lot_timer);	/* J9 pass 19 */
	WRITE_ONCE(ac->push.lot_held, 0);
	/*
	 * J9 pass 20: no round runs now (work cancelled, requests cleared):
	 * the marks of before the stop belong to the old generation.
	 */
	spin_lock_bh(&ac->push.lock);
	ac->push.lot_gen++;
	memset(ac->push.lot_keep, 0, sizeof(ac->push.lot_keep));
	spin_unlock_bh(&ac->push.lock);
}

void brcms_ac_push_reset(struct brcms_ac *ac)
{
	memset(&ac->push.c, 0, sizeof(ac->push.c));
	ac->push.c.t0 = ktime_get_ns();
}

/* ---------------------------------------------------------------------- */
/* Lines                                                                   */
/* ---------------------------------------------------------------------- */

static u32 ac_px_div(u64 a, u32 b)
{
	return b ? (u32)div_u64(a, b) : 0;
}

/* tenths of a frame per aggregate */
static u32 ac_px_avg10(u32 frames, u32 n)
{
	return n ? (u32)div_u64((u64)frames * 10, n) : 0;
}

static int ac_push_fmt(struct brcms_ac *ac, char *s, size_t sz)
{
	const struct brcms_ac_push_cnt *c = &ac->push.c;
	u32 av = ac_px_avg10(c->agg_frames, c->aggs), a[AC_TXPX_CL_N];
	unsigned int k;
	int n;

	for (k = 0; k < AC_TXPX_CL_N; k++)
		a[k] = ac_px_avg10(c->close_n[k], c->close[k]);
	n = scnprintf(s, sz,
		      "J9-P16: %llu ms, push %u, depth %u, kick %u: wakes %u, rounds %u (missed %u, again %u), frames %u (per round 0/1-4/5-8/9-16/17-32/33-64/65-128/more %u/%u/%u/%u/%u/%u/%u/%u), queues left empty %u, held by AQL %u, stopped %u; end pointer at round end %u, within %u; burst bit (ac_ampdu_burst) on %u frames; epoch flips: probe %u, peer %u, first %u, rate %u, hole %u, block ack request %u, session frame alone %u, other %u\n",
		      div_u64(ktime_get_ns() - c->t0, 1000000), ac->push.mode,
		      brcms_ac_tx_lim(0), brcms_ac_tx_kick_n(), c->wakes,
		      c->rounds, c->missed, c->reruns, c->frames,
		      c->per_round[0], c->per_round[1], c->per_round[2],
		      c->per_round[3], c->per_round[4], c->per_round[5],
		      c->per_round[6], c->per_round[7], c->end_empty, c->end_aql,
		      c->end_stop, c->kicks, c->kicks_n, c->burst,
		      c->flips_by[AC_FLIP_PROBE], c->flips_by[AC_FLIP_PEER],
		      c->flips_by[AC_FLIP_FIRST], c->flips_by[AC_FLIP_RATE],
		      c->flips_by[AC_FLIP_HOLE], c->flips_by[AC_FLIP_BAR],
		      c->flips_by[AC_FLIP_ALONE], c->flips_by[AC_FLIP_OTHER]);
	if (!brcms_ac_agg_stat() && !c->posts && !c->aggs)
		return n;
	n += scnprintf(s + n, sz - n,
		       "J9-P16-A: aggregatable posts %u: descriptors in use before 0/1-4/5-8/9-16/17-32/33-64/65-128/more %u/%u/%u/%u/%u/%u/%u/%u; runs ahead 0/1/2/3/4+ %u/%u/%u/%u/%u; mac80211 backlog after 0/1-4/5-8/9-16/17-32/33-64/65-128/more %u/%u/%u/%u/%u/%u/%u/%u; AQL pending %u us average, %u max\n",
		       c->posts, c->ring[0], c->ring[1], c->ring[2], c->ring[3],
		       c->ring[4], c->ring[5], c->ring[6], c->ring[7], c->runs[0],
		       c->runs[1], c->runs[2], c->runs[3], c->runs[4],
		       c->backlog[0], c->backlog[1], c->backlog[2],
		       c->backlog[3], c->backlog[4], c->backlog[5],
		       c->backlog[6], c->backlog[7],
		       ac_px_div(c->aql_sum, c->posts), c->aql_max);
	n += scnprintf(s + n, sz - n,
		       "J9-P16-C: aggregates %u, %u.%u frames each; closed by (count, frames each): limit %u %u.%u, dry %u %u.%u, epoch %u %u.%u, window %u %u.%u, duration %u %u.%u, late %u %u.%u, other %u %u.%u; post to status %u us average, %u max\n",
		       c->aggs, av / 10, av % 10,
		       c->close[AC_TXPX_CL_LIMIT], a[AC_TXPX_CL_LIMIT] / 10,
		       a[AC_TXPX_CL_LIMIT] % 10,
		       c->close[AC_TXPX_CL_DRY], a[AC_TXPX_CL_DRY] / 10,
		       a[AC_TXPX_CL_DRY] % 10,
		       c->close[AC_TXPX_CL_EPOCH], a[AC_TXPX_CL_EPOCH] / 10,
		       a[AC_TXPX_CL_EPOCH] % 10,
		       c->close[AC_TXPX_CL_WINDOW], a[AC_TXPX_CL_WINDOW] / 10,
		       a[AC_TXPX_CL_WINDOW] % 10,
		       c->close[AC_TXPX_CL_DUR], a[AC_TXPX_CL_DUR] / 10,
		       a[AC_TXPX_CL_DUR] % 10,
		       c->close[AC_TXPX_CL_LATE], a[AC_TXPX_CL_LATE] / 10,
		       a[AC_TXPX_CL_LATE] % 10,
		       c->close[AC_TXPX_CL_OTHER], a[AC_TXPX_CL_OTHER] / 10,
		       a[AC_TXPX_CL_OTHER] % 10,
		       ac_px_div(c->age_sum, c->aggs), c->age_max);
	/* J9 pass 17, part 0 and question 1 */
	n += scnprintf(s + n, sz - n,
		       "J9-P17-M: QoS data posts %u: subframes 1/2/3/4+ %u/%u/%u/%u (A-MSDUs formed by mac80211 %u, by the driver %u); %u bytes each; bytes <512/<1600/<3200/<6400/more %u/%u/%u/%u/%u\n",
		       c->m_posts, c->m_sub[0], c->m_sub[1], c->m_sub[2],
		       c->m_sub[3], c->m_by_mac, c->m_by_drv,
		       ac_px_div(c->m_bytes, c->m_posts), c->m_bin[0],
		       c->m_bin[1], c->m_bin[2], c->m_bin[3], c->m_bin[4]);
	n += scnprintf(s + n, sz - n,
		       "J9-P17-C: aggregate bytes %u average; by cause limit/dry/epoch/window/duration/late/other %u/%u/%u/%u/%u/%u/%u; <16K/<32K/<64K/<96K/<128K/more %u/%u/%u/%u/%u/%u; status interrupt to its processing %u us average, %u max (%u aggregates); \"other\": frame behind posted after the interrupt %u, after the estimated start of the aggregate %u, up to 0.5 ms before it %u, up to 2 ms %u, earlier %u\n",
		       ac_px_div(c->close_b[0] + c->close_b[1] + c->close_b[2] +
				 c->close_b[3] + c->close_b[4] + c->close_b[5] +
				 c->close_b[6], c->aggs),
		       ac_px_div(c->close_b[AC_TXPX_CL_LIMIT], c->close[AC_TXPX_CL_LIMIT]),
		       ac_px_div(c->close_b[AC_TXPX_CL_DRY], c->close[AC_TXPX_CL_DRY]),
		       ac_px_div(c->close_b[AC_TXPX_CL_EPOCH], c->close[AC_TXPX_CL_EPOCH]),
		       ac_px_div(c->close_b[AC_TXPX_CL_WINDOW], c->close[AC_TXPX_CL_WINDOW]),
		       ac_px_div(c->close_b[AC_TXPX_CL_DUR], c->close[AC_TXPX_CL_DUR]),
		       ac_px_div(c->close_b[AC_TXPX_CL_LATE], c->close[AC_TXPX_CL_LATE]),
		       ac_px_div(c->close_b[AC_TXPX_CL_OTHER], c->close[AC_TXPX_CL_OTHER]),
		       c->agg_bin[0], c->agg_bin[1], c->agg_bin[2], c->agg_bin[3],
		       c->agg_bin[4], c->agg_bin[5],
		       ac_px_div(c->irq_lat_sum, c->irq_n), c->irq_lat_max,
		       c->irq_n, c->other_gap[0], c->other_gap[1],
		       c->other_gap[2], c->other_gap[3], c->other_gap[4]);
	/* J9 pass 17b */
	n += scnprintf(s + n, sz - n,
		       "J9-P17b-K: MSDUs of QoS data posts by checksum state at the driver: none %u, unnecessary %u, complete %u, partial %u; MPDUs on several descriptors %u (%u descriptors)\n",
		       c->m_cs[CHECKSUM_NONE], c->m_cs[CHECKSUM_UNNECESSARY],
		       c->m_cs[CHECKSUM_COMPLETE], c->m_cs[CHECKSUM_PARTIAL],
		       c->m_zc, c->m_zc_desc);
	/* J9 pass 18, part A */
	n += scnprintf(s + n, sz - n,
		       "J9-P18-C: closed \"other\" %u: bytes <60K/60-62K/62-64K/64-66K/more %u/%u/%u/%u/%u; the frame behind would have taken it past 65535 bytes %u (%u of them within 65535 themselves); above 65535 bytes by cause limit/dry/epoch/window/duration/late/other %u/%u/%u/%u/%u/%u/%u\n",
		       c->close[AC_TXPX_CL_OTHER], c->o64[0], c->o64[1], c->o64[2],
		       c->o64[3], c->o64[4], c->o_next64, c->o_next64_in,
		       c->big_by[0], c->big_by[1], c->big_by[2], c->big_by[3],
		       c->big_by[4], c->big_by[5], c->big_by[6]);
	return n;
}

/* per second over ms */
static u32 ac_px_rate(u32 n, u64 ms)
{
	return ms ? (u32)div64_u64((u64)n * 1000, ms) : 0;
}

/* J9 pass 18, part B: stops and wakes of the mac80211 data queues */
static int ac_push_fmt_wake(struct brcms_ac *ac, char *s, size_t sz)
{
	const struct brcms_ac_push_cnt *c = &ac->push.c;
	u64 ms = div_u64(ktime_get_ns() - c->t0, 1000000);
	unsigned int lim = brcms_ac_tx_lim(0), gap = brcms_ac_tx_wake_gap(lim);
	u32 wk = c->wk_status + c->wk_pass + c->wk_hold + c->wk_all;

	if (!brcms_ac_agg_stat() && !ac->push.nostop && !brcms_ac_tx_wake_batch() &&
	    gap == brcms_ac_txpx_gap(AC_TXPX_WAKE_GAP, lim))
		return 0;
	return scnprintf(s, sz,
			 "J9-P18-W: %llu ms, depth %u, woken at %u (ac_tx_wake_gap %u), batch %u, nostop %u: queue stops %u (%u/s); wakes of a mac80211 queue %u (%u/s): at a status %u, at the end of a status pass %u (%u skipped, stopped again or held), at a hold release %u, all queues (restart) %u; status passes waking two queues or more %u; rounds asked by a status pass %u (%u/s); .wake_tx_queue calls %u (%u/s), %u with the ring of their queue at its depth\n",
			 ms, lim, lim - gap, gap, brcms_ac_tx_wake_batch(),
			 ac->push.nostop, c->q_stops, ac_px_rate(c->q_stops, ms),
			 wk, ac_px_rate(wk, ms), c->wk_status, c->wk_pass,
			 c->wk_skip, c->wk_hold, c->wk_all, c->pass_multi,
			 c->wk_round, ac_px_rate(c->wk_round, ms), c->wtq,
			 ac_px_rate(c->wtq, ms), c->wtq_full);
}

/* J9 pass 17, part A: the airtime bound, when set or when it acted */
static int ac_push_fmt_air(struct brcms_ac *ac, char *s, size_t sz)
{
	const struct brcms_ac_push_cnt *c = &ac->push.c;

	if (!brcms_ac_tx_air_lim() && !c->air_stops)
		return 0;
	return scnprintf(s, sz,
			 "J9-P17-A: airtime bound %u us (ac_tx_airtime), depth %u: queues stopped by the airtime %u; most airtime seen in a ring %u us\n",
			 brcms_ac_tx_air_lim(), brcms_ac_tx_lim(0), c->air_stops,
			 c->air_max);
}

/* J9 pass 19, part B: the lot rule, when set or when it acted */
static int ac_push_fmt_lot(struct brcms_ac *ac, char *s, size_t sz)
{
	const struct brcms_ac_push_cnt *c = &ac->push.c;
	u32 dep = c->lot_now + c->lot_full + c->lot_forced;
	u32 fr = c->lot_now_f + c->lot_full_f + c->lot_forced_f, av = ac_px_avg10(fr, dep);

	int n;

	if (!READ_ONCE(ac_tx_lot) && !c->lot_visits && !c->lot_timer)
		return 0;
	n = scnprintf(s, sz,
			 "J9-P19-L: lots (ac_tx_lot %u, %s, wait at most %u us): visits %u; deposits %u, %u.%u frames each: nothing in flight %u (%u frames), whole lot %u (%u), after the wait %u (%u); waits %u (%u with a lot there but no room), longest %u us; frames not counted in flight (table full) %u; timer fires %u; rounds asked by a status pass %u\n",
			 READ_ONCE(ac_tx_lot),
			 ac_lot_mode(ac) ? "on" :
			 !ac->push.mode ? "OFF, needs ac_tx_push 1 or 2" :
			 "OFF, not with ac_amsdu_drv", ac_lot_ns() / 1000,
			 c->lot_visits, dep, av / 10, av % 10, c->lot_now,
			 c->lot_now_f, c->lot_full, c->lot_full_f, c->lot_forced,
			 c->lot_forced_f, c->lot_wait, c->lot_wait_room,
			 c->lot_wait_max, c->lot_untracked, c->lot_timer, c->lot_st);
	/* J9 pass 20: the marks of the waiting sessions */
	n += scnprintf(s + n, sz - n,
		       "J9-P20-L: marks of waiting sessions (generation %u): dropped as left from another generation %u; found waiting without a visit for more than %llu us %u (longest gap %u us); cleared at a visit outside the rule %u; rounds of a waiting queue without a visit under the rule, mark kept %u\n",
		       ac->push.lot_gen, c->lot_gen_drop,
		       div_u64(ac_lot_gap_ns(), 1000), c->lot_gap,
		       c->lot_gap_max, c->lot_out, c->lot_keep);
	return n;
}

/*
 * J9 pass 22: where the work of the round was queued and ran, with ac_tx_push
 * 2 or 3, or whenever the work was queued or ran in the period.
 */
static int ac_push_fmt_cpu(struct brcms_ac *ac, char *s, size_t sz)
{
	const struct brcms_ac_push_cnt *c = &ac->push.c;
	const struct brcms_ac_push *p = &ac->push;
	u32 q = 0, r = 0;
	unsigned int k;

	for (k = 0; k < AC_TXPX_NCPU; k++) {
		q += c->wq_ok[k];
		r += c->run_on[k];
	}
	if (p->mode < 2 && !q && !r && !c->wq_busy)
		return 0;
	return scnprintf(s, sz,
			 "J9-P22-T: %llu ms, push %u, ac_tx_push_cpu %d, interrupt of the radio on CPU %d, last target %d (-1: the current CPU): work queued on CPU 0/1/2/3+ %u/%u/%u/%u (%u from another CPU), refused as already pending %u, mode 3 without a usable target %u; work runs on CPU 0/1/2/3+ %u/%u/%u/%u (%u off the last target); rounds on CPU 0/1/2/3+ %u/%u/%u/%u\n",
			 div_u64(ktime_get_ns() - c->t0, 1000000), p->mode,
			 READ_ONCE(ac_tx_push_cpu),
			 p->mode == 3 ? READ_ONCE(p->irq_cpu) : ac_push_irq_cpu(ac),
			 READ_ONCE(p->tgt), c->wq_ok[0], c->wq_ok[1], c->wq_ok[2],
			 c->wq_ok[3], c->wq_remote, c->wq_busy, c->wq_fallback,
			 c->run_on[0], c->run_on[1], c->run_on[2], c->run_on[3],
			 c->run_off, c->round_on[0], c->round_on[1],
			 c->round_on[2], c->round_on[3]);
}

#define AC_PX_TEXT	8192	/* J9 pass 18: two lines more */

/* Lines of the statistics period, one dev_info each; counters start again */
void brcms_ac_push_log(struct brcms_ac *ac)
{
	char *s, *p, *l;
	int n;

	if (!ac->ampdu && !ac->push.mode)
		return;
	s = kmalloc(AC_PX_TEXT, GFP_KERNEL);
	if (!s)
		return;
	n = ac_push_fmt(ac, s, AC_PX_TEXT);
	n += ac_push_fmt_air(ac, s + n, AC_PX_TEXT - n);
	n += ac_push_fmt_wake(ac, s + n, AC_PX_TEXT - n);	/* J9 pass 18 */
	n += ac_push_fmt_lot(ac, s + n, AC_PX_TEXT - n);	/* J9 pass 19 */
	ac_push_fmt_cpu(ac, s + n, AC_PX_TEXT - n);		/* J9 pass 22 */
	p = s;
	while ((l = strsep(&p, "\n")))
		if (*l)
			ac_info(ac, "%s\n", l);
	kfree(s);
	brcms_ac_push_reset(ac);
}

static int ac_push_show(struct seq_file *sf, void *unused)
{
	struct brcms_ac *ac = sf->private;
	char *s = kmalloc(AC_PX_TEXT, GFP_KERNEL);
	int n;

	if (!s)
		return -ENOMEM;
	n = ac_push_fmt(ac, s, AC_PX_TEXT);
	n += ac_push_fmt_air(ac, s + n, AC_PX_TEXT - n);
	n += ac_push_fmt_wake(ac, s + n, AC_PX_TEXT - n);	/* J9 pass 18 */
	n += ac_push_fmt_lot(ac, s + n, AC_PX_TEXT - n);	/* J9 pass 19 */
	ac_push_fmt_cpu(ac, s + n, AC_PX_TEXT - n);		/* J9 pass 22 */
	seq_puts(sf, s);
	kfree(s);
	brcms_ac_push_reset(ac);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_push);

void brcms_ac_push_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	debugfs_create_file("txpush", 0400, dir, ac, &ac_push_fops);
}
