// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the A-MSDUs of mac80211 posted without copy.
 *
 * ac_tx_fraglist (fixed at the registration, default 0). At 1 the driver
 * declares IEEE80211_HW_TX_FRAG_LIST: ieee80211_tx_dequeue then hands the
 * A-MSDUs it formed (ac_amsdu_tx) with their subframes on the frag_list of
 * the first buffer, instead of copying them into one buffer (net/mac80211/
 * tx.c of backports 7.2, ieee80211_tx_dequeue). Measured on 01/12/2026, that
 * copy (mmiocpy under pskb_expand_head and skb_copy_bits) was about a
 * quarter of the CPU of the radios towards the phone.
 *
 * The frame goes on one DMA descriptor per buffer (clean-room spec 39 §3.8 point 1),
 * as the A-MSDUs of the driver of pass 17b: the linear part of the head
 * (prefix, microcode header, 802.11 and CCMP headers, first subframe), then
 * the linear part of each buffer of the list (padding of the previous
 * subframe, header of its own, its MSDU). Start of frame on the first,
 * end of frame and interrupt on the last; the frame is taken back at its
 * status by its first slot, the mappings of the list by the slots after it.
 * Nothing in the buffers is written: the list goes back to mac80211 with the
 * head (ieee80211_tx_status frees it, ieee80211_free_txskb too).
 *
 * Made linear here, on the CPU of the round, as mac80211 did before
 * (skb_linearize): a buffer with page fragments or a list of its own, more
 * than AC_TXFLX_SEG_MAX segments (mac80211 is also given that bound,
 * hw->max_tx_fragments), a segment empty or over the byte count of a
 * descriptor, or a frame whose segments do not fit in the ring under the
 * refusal threshold.
 *
 * Every frame of mac80211 goes through ac_xmit (the .tx operation, the
 * rounds of the driver's push, the frames the A-MSDUs of the driver leave
 * alone: they take only linear frames), and ac_xmit calls
 * brcms_ac_txfl_shape before reading any byte past the head.
 */

#include <linux/module.h>
#include <linux/skbuff.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static bool ac_tx_fraglist;
module_param(ac_tx_fraglist, bool, 0444);
MODULE_PARM_DESC(ac_tx_fraglist,
		 "AC cores: A-MSDUs of mac80211 (ac_amsdu_tx) taken with their frag_list and posted one descriptor per buffer, without copy (TX_FRAG_LIST; default 0: mac80211 makes them linear)");

void brcms_ac_txfl_reset(struct brcms_ac *ac)
{
	memset(&ac->txfl.c, 0, sizeof(ac->txfl.c));
	ac->txfl.c.t0 = ktime_get_ns();
}

/* Before ieee80211_register_hw, after brcms_ac_txp_register (atx.mode) */
void brcms_ac_txfl_register(struct brcms_ac *ac)
{
	BUILD_BUG_ON(AC_TXFLX_SEG_MAX != AC_TXPX_ZC_SEG_MAX);

	ac->txfl.on = ac_tx_fraglist;
	brcms_ac_txfl_reset(ac);
	if (!ac->txfl.on)
		return;
	ieee80211_hw_set(ac->hw, TX_FRAG_LIST);
	/* mac80211 counts 1 + page fragments per buffer of an A-MSDU */
	ac->hw->max_tx_fragments = AC_TXFLX_SEG_MAX;
	ac_info(ac, "J9-P27: A-MSDUs of mac80211 taken with their frag_list (TX_FRAG_LIST), one descriptor per buffer, %u at most (max_tx_fragments); made linear in the driver otherwise; %s\n",
		AC_TXFLX_SEG_MAX,
		ac->atx.mode ? "A-MSDU in transmission on (ac_amsdu_tx)" :
		"ac_amsdu_tx=0: mac80211 forms no A-MSDU, no frame should come with a list");
}

bool brcms_ac_txfl_flatten(struct brcms_ac *ac, struct sk_buff *skb,
			   enum brcms_ac_txflx_why why)
{
	struct brcms_ac_txfl_cnt *c = &ac->txfl.c;

	if (why > AC_TXFLX_OK && why < AC_TXFLX_N)
		c->why[why]++;
	if (skb_linearize(skb)) {
		c->no_mem++;
		return false;
	}
	return true;
}

/*
 * Called by ac_xmit before the prefix and the microcode header are put and
 * before any byte past the head is read. A frame without a list: one
 * segment, nothing done.
 */
bool brcms_ac_txfl_shape(struct brcms_ac *ac, struct sk_buff *skb,
			 unsigned int *nseg)
{
	struct brcms_ac_txflx_in in;
	u16 sl[AC_TXFLX_SEG_MAX];
	enum brcms_ac_txflx_why why;
	struct sk_buff *f;

	*nseg = 1;
	if (likely(!skb_has_frag_list(skb)))
		return true;
	/* not asked for: mac80211 would not hand a list; made linear */
	if (unlikely(!ac->txfl.on))
		return !skb_linearize(skb);
	in.head_len = skb_headlen(skb);
	in.head_frags = skb_shinfo(skb)->nr_frags != 0;
	in.len = skb->len;
	in.nchild = 0;
	skb_walk_frags(skb, f) {
		if (in.nchild < AC_TXFLX_SEG_MAX) {
			in.clen[in.nchild] = f->len;
			in.cnonlin[in.nchild] = skb_is_nonlinear(f);
		}
		in.nchild++;
	}
	why = brcms_ac_txflx_plan(&in, AC_TXFLX_SEG_MAX, sl, nseg);
	if (why == AC_TXFLX_OK)
		return true;
	*nseg = 1;
	return brcms_ac_txfl_flatten(ac, skb, why);
}

/*
 * Segments 1 to nseg - 1 (the buffers of the list, in order) mapped, txlock
 * held, after every refusal of the post: pa[k], slen[k]. With walk, the
 * subframes are read over the segments, from the header of the first one
 * (802.11 and CCMP headers past room): nsub, the first four lengths, and
 * whether the layout is that of the norm (clean-room spec 38 §1.2); without, nsub =
 * nseg (one subframe per segment) and nothing past the head is read.
 */
bool brcms_ac_txfl_map(struct brcms_ac *ac, struct sk_buff *skb,
		       unsigned int room, unsigned int nseg, dma_addr_t *pa,
		       u16 *slen, bool walk, unsigned int *nsub, u16 *sl,
		       bool *ok)
{
	struct device *dma = ac->core->dma_dev;
	const u8 *seg[AC_TXFLX_SEG_MAX];
	u32 sll[AC_TXFLX_SEG_MAX];
	struct ieee80211_hdr *wh;
	struct sk_buff *f;
	unsigned int k = 1, i, m;
	u32 hl;

	if (nseg < 2 || nseg > AC_TXFLX_SEG_MAX)
		return false;
	skb_walk_frags(skb, f) {
		if (k >= nseg)
			break;
		pa[k] = dma_map_single(dma, f->data, f->len, DMA_TO_DEVICE);
		if (dma_mapping_error(dma, pa[k]))
			goto undo;
		slen[k] = (u16)f->len;
		seg[k] = f->data;
		sll[k] = f->len;
		k++;
	}
	if (k != nseg)
		goto undo;
	*ok = true;
	*nsub = nseg;
	if (!walk)
		return true;
	wh = (void *)(skb->data + room);
	hl = ieee80211_hdrlen(wh->frame_control) +
	     (ieee80211_has_protected(wh->frame_control) ?
	      IEEE80211_CCMP_HDR_LEN : 0);
	if (skb_headlen(skb) < room + hl + AC_TXPX_SUBHDR) {
		*ok = false;
		return true;
	}
	seg[0] = skb->data + room + hl;
	sll[0] = skb_headlen(skb) - room - hl;
	{
		u16 lens[4] = { };

		m = brcms_ac_txpx_amsdu_walk_seg(seg, sll, nseg, lens, 4);
		*ok = m == nseg;
		*nsub = m ? m : nseg;
		for (i = 0; i < 4; i++)
			sl[i] = lens[i];
	}
	return true;
undo:
	for (i = 1; i < k; i++)
		dma_unmap_single(dma, pa[i], slen[i], DMA_TO_DEVICE);
	ac->txfl.c.map_fail++;
	return false;
}

/*
 * A frame posted (txlock held): nseg descriptors of a list, or 1; was_fl, it
 * had a list that was made linear here.
 */
void brcms_ac_txfl_posted(struct brcms_ac *ac, unsigned int nseg, u32 bytes,
			  bool was_fl)
{
	struct brcms_ac_txfl_cnt *c = &ac->txfl.c;

	if (!ac->txfl.on)
		return;
	if (nseg > 1) {
		c->zc++;
		c->bin[brcms_ac_txflx_bin(nseg)]++;
		c->desc += nseg;
		c->bytes += bytes;
		return;
	}
	c->lin++;
	c->lin_fl += was_fl;
}

/* Line of the statistics period, counters started again */
void brcms_ac_txfl_log(struct brcms_ac *ac)
{
	struct brcms_ac_txfl_cnt *c = &ac->txfl.c;
	u32 d10 = c->zc ? (u32)div_u64(c->desc * 10, c->zc) : 0;
	u32 avg = c->zc ? (u32)div_u64(c->bytes, c->zc) : 0;

	if (!ac->txfl.on)
		return;
	ac_info(ac, "J9-P27-F: %llu ms: frames posted on their frag_list %u (2/3/4/5+ segments %u/%u/%u/%u, %u.%u descriptors and %u bytes each); made linear in the driver: %s %u, %s %u, %s %u, %s %u; no memory for it (refused) %u; mapping of a segment failed (refused) %u; frames posted linear %u, of which made linear here %u\n",
		div_u64(ktime_get_ns() - c->t0, 1000000), c->zc, c->bin[0],
		c->bin[1], c->bin[2], c->bin[3], d10 / 10, d10 % 10, avg,
		brcms_ac_txflx_why_name[AC_TXFLX_NONLIN], c->why[AC_TXFLX_NONLIN],
		brcms_ac_txflx_why_name[AC_TXFLX_NSEG], c->why[AC_TXFLX_NSEG],
		brcms_ac_txflx_why_name[AC_TXFLX_LEN], c->why[AC_TXFLX_LEN],
		brcms_ac_txflx_why_name[AC_TXFLX_RING], c->why[AC_TXFLX_RING],
		c->no_mem, c->map_fail, c->lin, c->lin_fl);
	brcms_ac_txfl_reset(ac);
}
