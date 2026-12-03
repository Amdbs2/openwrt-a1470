// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: reception without a copy on a coherent device, from a
 * pool of pages recycled by the stack (ac_rx_zc = 3). Rules and plain part:
 * ac_rxlenx.h.
 *
 * Ground (measured on the A1470, 25/11/2026): at the native address
 * of the RAM the core's writes reach the memory and the CPU sees them with
 * no cache operation; a dirty line (of the L2) may be written back over
 * what the core wrote, about 3 buffers in a million; clean lines never
 * fault. The driver of origin hands the system's buffers up as they are,
 * one fresh buffer per frame, no cache operation (clean-room spec 39 §3.1, §3.2); it
 * has no recycled pool (§3.1 point 4).
 *
 * Here:
 *  - a page_pool of the driver (order 0, mapped by the pool once per page;
 *    the device is coherent, so no cache operation by the DMA API), one
 *    page per slot, the zone of the core at AC_RXLENX_POOL_HR;
 *  - a page that enters the ring: RxFrameSize set to zero, then the zone
 *    cleaned to the memory, L1 by address then the outer L2 controller
 *    (brcms_ac_full_clean). Its header is kept as the last one of the slot
 *    (zero length: waited for as the zero of clean-room spec 11 §3.6 point 3);
 *  - a page left on its slot (frame copied or dropped): nothing written,
 *    header compared as in pass 14;
 *  - a frame of AC_RXLENX_POOL_COPYMAX bytes or more goes up in its page
 *    (build_skb with the whole page, skb_mark_for_recycle): no copy; the
 *    page comes back to the pool when the last skb holding it is freed;
 *  - no page (pool and system dry, or a page below 0x80000000): the buffer
 *    of the coherent ring of pass 14 for that post (never written, the fill
 *    does not stop).
 * The zone [HR, HR + AC_RX_BUFSZ) shares no line with the headroom or the
 * skb_shared_info at the end of the page (checked at the start).
 *
 * ac_rx_zc = 4, same pool, same
 * refusals, same layout:
 *  - a frame goes up as a short head allocated apart (napi_alloc_skb) that
 *    holds a copy of its headers (ac_rxfragx.h), the rest of the frame left
 *    in its page as the one fragment of the skb (skb_add_rx_frag,
 *    skb_mark_for_recycle); a split A-MSDU subframe likewise, its 802.11
 *    header built by the driver put before the headers of its MSDU;
 *  - the stack then never writes into the page. Read in the sources of the
 *    tree (Linux 6.18.60, backports 7.2): skb_ensure_writable pulls the
 *    bytes to write into the head (pskb_may_pull) before any write, and
 *    NAT, routing and nf_flow_table write only there; skb_cow_data pulls
 *    every page into the head (pages are taken as not writable);
 *    skb_try_make_writable of the flow offload writes after a
 *    pskb_may_pull of the same headers; mac80211, for a frame decrypted by
 *    the core, pulls the 802.11 and CCMP headers (pskb_may_pull), moves the
 *    802.11 header in the head and trims the MIC off the fragment
 *    (pskb_trim); frames it decrypts in software are linearised first
 *    (skb_linearize: a copy, the page only read); ieee80211_deliver_skb
 *    moves skb_headlen bytes only; cfg80211 reads the LLC/SNAP header
 *    (skb_copy_bits), then pskb_pull and an skb_push in the head; skb_pad,
 *    GSO and the transmit path of a device without NETIF_F_SG (mac80211
 *    here) copy or reference the page, never write it; bgmac maps the
 *    fragments for the device to read;
 *  - so a page that comes back from the stack was only read by the CPU:
 *    its lines are clean, and it enters the ring again with nothing written
 *    and no cache operation; the header of its last frame is kept as the
 *    one to compare (pass 14), not the zero of RxFrameSize;
 *  - a page new from the system may hold dirty lines of another use: the
 *    pool calls ac_rxpool_init_cb once for each such page (init_callback of
 *    page_pool_params, called by page_pool_set_pp_info when the page leaves
 *    the page allocator), which writes the zero of RxFrameSize and cleans
 *    the zone to the memory, as pass 15 does at every entry;
 *  - cases where a page that comes back cannot be held unwritten, then
 *    every entry of the session cleaned as a new page (asnew): a pool page
 *    that went up as a head (brcms_ac_rxpool_take: never in this mode, a
 *    guard), or pages from the system that the callback did not all see
 *    (pages_state_hold_cnt of the pool beyond the count of the callback).
 *    A writer outside the paths read here (an out-of-tree module, or a
 *    later kernel) is not seen: the S counter of pass 14 and the sums of
 *    the stack are the check on the board.
 */

#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/preempt.h>
#include <linux/module.h>
#include <linux/skbuff.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>
#include <net/mac80211.h>
#include <net/netmem.h>
#include <net/page_pool/helpers.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define AC_RXPOOL_SIZE		256	/* ptr_ring of pages given back */
#define AC_RXPOOL_TIME_EVERY	16	/* entries timed without ac_rx_prof */

static const unsigned int ac_rxpool_shinfo =
	SKB_DATA_ALIGN(sizeof(struct skb_shared_info));

void brcms_ac_rxpool_flush(struct brcms_ac *ac)
{
	struct brcms_ac_rxpool *p = &ac->rxpool;
	unsigned int i;

	for (i = 0; i < AC_RX_NDESC; i++) {
		if (!p->pg[i])
			continue;
		page_pool_put_full_page(p->pp, p->pg[i], false);
		p->pg[i] = NULL;
		p->va[i] = NULL;
		p->flushed++;
	}
}

/*
 * J9 pass 23: a page leaves the page allocator for the pool (called by
 * page_pool_set_pp_info, in the allocation of brcms_ac_rxpool_post: the
 * NAPI poll or the start, never two at once). The zero of RxFrameSize, then
 * the zone cleaned to the memory, as pass 15 does at each entry; the page
 * then stays clean until the core writes it.
 */
static void ac_rxpool_init_cb(netmem_ref nm, void *arg)
{
	struct brcms_ac *ac = arg;
	struct brcms_ac_rxpool *p = &ac->rxpool;
	u8 *va = page_address(netmem_to_page(nm)) + p->hr;
	u64 t = ktime_get_ns();

	put_unaligned_le32(0, va);		/* RxFrameSize goes there */
	p->lines += brcms_ac_full_clean(va, AC_RX_BUFSZ);
	p->fresh_ns += ktime_get_ns() - t;
	p->fresh++;
}

/*
 * J9 pass 23: after an allocation, every page the pool took from the system
 * so far went through ac_rxpool_init_cb; else (a path of page_pool that
 * does not call it) every entry of the session is cleaned as a new page.
 */
static void ac_rxpool_check_fresh(struct brcms_ac *ac)
{
	struct brcms_ac_rxpool *p = &ac->rxpool;
	u32 sys = READ_ONCE(p->pp->pages_state_hold_cnt);

	if (likely(sys == p->fresh) || p->asnew)
		return;
	p->asnew = AC_RXPOOL_ASNEW_COUNT;
	ac_warn(ac, "J9-P23-F: the pool took %u pages from the system, the callback saw %u: every page that enters the ring is now cleaned as a new one (as ac_rx_zc=3)\n",
		sys, p->fresh);
}

/*
 * Entry of slot i. The page still there: posted again, nothing written
 * (its frame was copied or dropped: the CPU only read it; rx_last holds its
 * header). Else a page of the pool: zero, clean of the zone to the memory,
 * header kept. 0: no page, the caller posts the coherent ring.
 * J9 pass 23 (p->frag): a page of the pool enters with nothing written
 * (cleaned by ac_rxpool_init_cb when new, only read by the CPU since);
 * the header in it is kept as the last one of the slot (pass 14).
 */
dma_addr_t brcms_ac_rxpool_post(struct brcms_ac *ac, unsigned int i)
{
	struct brcms_ac_rxpool *p = &ac->rxpool;
	struct page *pg;
	dma_addr_t pa;
	u32 fresh = p->fresh;
	u64 t = 0;
	u8 *va;

	if (p->pg[i]) {
		p->inplace++;
		return p->pa[i];
	}
	if (p->frag && !p->asnew &&
	    (brcms_ac_rx_prof() || !(p->entries % AC_RXPOOL_TIME_EVERY)))
		t = ktime_get_ns();
	pg = page_pool_dev_alloc_pages(p->pp);
	if (unlikely(!pg)) {
		p->nomem++;
		ac->rxp.nomem++;
		return 0;
	}
	if (unlikely((u64)page_to_phys(pg) < AC_RXLENX_NATIVE_PA)) {
		p->low++;
		page_pool_put_full_page(p->pp, pg, false);
		return 0;
	}
	pa = page_pool_get_dma_addr(pg) + p->hr;
	if (unlikely(upper_32_bits(pa) ||
		     upper_32_bits(pa + AC_RX_BUFSZ - 1))) {
		p->maperr++;
		page_pool_put_full_page(p->pp, pg, false);
		return 0;
	}
	va = page_address(pg) + p->hr;
	if (p->frag) {				/* J9 pass 23 */
		ac_rxpool_check_fresh(ac);
		if (likely(!p->asnew)) {
			/* clean lines, only read: the header of its last frame */
			memcpy(ac->rx_last[i], va, AC_RXLENX_CMP);
			/* timed when no page came from the system in this alloc */
			if (t && p->fresh == fresh) {
				p->rec_ns += ktime_get_ns() - t;
				p->rec_timed++;
			}
			goto keep;
		}
		p->asnew_n++;
		t = 0;
	}
	if (brcms_ac_rx_prof() || !(p->entries % AC_RXPOOL_TIME_EVERY))
		t = ktime_get_ns();
	put_unaligned_le32(0, va);		/* RxFrameSize goes there */
	p->lines += brcms_ac_full_clean(va, AC_RX_BUFSZ);
	if (t) {
		p->clean_ns += ktime_get_ns() - t;
		p->timed++;
	}
	memcpy(ac->rx_last[i], va, AC_RXLENX_CMP);	/* read: clean lines */
keep:
	p->pg[i] = pg;
	p->va[i] = va;
	p->pa[i] = pa;
	p->entries++;
	return pa;
}

/*
 * The page of slot i leaves the ring as an skb: data at the zone, length 0
 * (the caller puts the frame), marked for recycling. NULL if build_skb
 * fails: the page stays on the slot, the caller copies the frame.
 */
struct sk_buff *brcms_ac_rxpool_take(struct brcms_ac *ac, unsigned int i)
{
	struct brcms_ac_rxpool *p = &ac->rxpool;
	void *head = page_address(p->pg[i]);
	struct sk_buff *skb;

	/* the NAPI poll (softirq, or its thread with BH off): its skb cache */
	skb = in_softirq() ? napi_build_skb(head, PAGE_SIZE) :
			     build_skb(head, PAGE_SIZE);
	if (unlikely(!skb)) {
		p->nobuild++;
		return NULL;
	}
	skb_mark_for_recycle(skb);
	skb_reserve(skb, p->hr);
	p->pg[i] = NULL;
	p->va[i] = NULL;
	p->up++;
	/*
	 * J9 pass 23: the stack writes into a page that goes up as a head; it
	 * comes back dirty, and which page it is cannot be told then: every
	 * entry of the session is cleaned as a new page. No path takes a page
	 * so with ac_rx_zc = 4; a guard.
	 */
	if (unlikely(p->frag)) {
		p->head_up++;
		if (!p->asnew) {
			p->asnew = AC_RXPOOL_ASNEW_HEAD;
			ac_warn(ac, "J9-P23-F: a pool page went up as the head of an skb: every page that enters the ring is now cleaned as a new one (as ac_rx_zc=3)\n");
		}
	}
	return skb;
}

/*
 * J9 pass 23, ac_rx_zc = 4: the frame (or subframe) whose bytes are body,
 * blen long, in the page of slot i, goes up as an skb: a head allocated
 * apart that holds pre (plen bytes: the 802.11 header the driver built for
 * a split A-MSDU subframe, else none) and a copy of the headers at the
 * start of body (ac_rxfragx.c), then the rest of body as a fragment of the
 * page, marked for recycling. The IP header is put at 0 modulo 4 in the
 * head. NULL (frame to be copied by the caller, the page left on the slot)
 * when the headers are not those of an IP datagram, or when no head can be
 * allocated.
 */
struct sk_buff *brcms_ac_rxpool_frag(struct brcms_ac *ac, unsigned int i,
				     const u8 *pre, unsigned int plen,
				     const u8 *body, unsigned int blen)
{
	struct brcms_ac_rxpool *p = &ac->rxpool;
	struct page *pg = p->pg[i];
	enum brcms_ac_rxfragx_why w;
	unsigned int h = 0, l3 = 0, n;
	struct sk_buff *skb;

	if (pre)
		w = brcms_ac_rxfragx_msdu(body, blen, &h, &l3);
	else
		w = brcms_ac_rxfragx_frame(body, blen, &h, &l3);
	if (w != AC_RXFRAGX_FRAG) {
		p->why[w]++;
		return NULL;
	}
	n = plen + h;
	l3 += plen;
	/* the NAPI poll (softirq, or the thread with BH off): its skb cache */
	skb = in_softirq() ? napi_alloc_skb(&ac->napi, n + 3) :
			     netdev_alloc_skb(NULL, n + 3);
	if (unlikely(!skb)) {
		p->nohead++;
		return NULL;
	}
	skb_reserve(skb, brcms_ac_rxfragx_align((unsigned long)skb->data, l3));
	if (plen)
		skb_put_data(skb, pre, plen);
	skb_put_data(skb, body, h);
	skb_add_rx_frag(skb, 0, pg, body + h - (u8 *)page_address(pg),
			blen - h, PAGE_SIZE);
	skb_mark_for_recycle(skb);
	p->pg[i] = NULL;
	p->va[i] = NULL;
	p->up++;
	p->frags++;
	if (pre)
		p->frags_sub++;
	p->head_bytes += n;
	return skb;
}

/* J9-39-Z line: counters since the start of the radio */
void brcms_ac_rxpool_log(struct brcms_ac *ac, const char *when)
{
	struct brcms_ac_rxpool *p = &ac->rxpool;
	u32 sys = 0, back = 0, held = 0;
	unsigned int i;

	if (!p->pp)
		return;
	sys = READ_ONCE(p->pp->pages_state_hold_cnt);
	back = (u32)atomic_read(&p->pp->pages_state_release_cnt);
	for (i = 0; i < AC_RX_NDESC; i++)
		held += !!p->pg[i];
	ac_info(ac, "J9-39-Z: receive pool %s: pages into the ring %u (cleaned, %llu L1 lines; taken from the system %u, so recycled %u; given back to the system %u), posted again in place %u, up without a copy %u; page kept, frame copied or dropped: short %u, monitor %u, build_skb failed %u; coherent ring instead %u (no page %u, below 0x80000000 %u, address above 4 GiB %u); clean: %u timed, %llu ns per entry; on the ring %u, given back by flushes %u\n",
		when, p->entries, p->lines, sys,
		p->entries > sys ? p->entries - sys : 0, back, p->inplace,
		p->up, p->kept_short, p->kept_mon, p->nobuild, p->ring,
		p->nomem, p->low, p->maperr, p->timed,
		p->timed ? div_u64(p->clean_ns, p->timed) : 0, held,
		p->flushed);
	if (!p->frag)
		return;
	/*
	 * J9 pass 23: frames up as a fragment and bytes of their heads; pages
	 * new from the system (cleaned once, in the callback) and entries of
	 * the others (nothing written); entries cleaned as new; frames copied
	 * instead, by reason; detection of pass 14 (Z zero length, S header
	 * of the last frame, O length out of range).
	 */
	ac_info(ac, "J9-P23-F: %s: up as a fragment %u (of which A-MSDU subframes %u), head %llu bytes on average; pages new from the system %u, cleaned in the callback, %llu ns each; entries with nothing written %u, timed %u, %llu ns each (alloc and header read); entries cleaned as new %u (%s; pages up as a head %u); copied instead: not data %u, short %u, 802.11 fragment %u, A-MSDU %u, no LLC/SNAP %u, not IP %u, IP or TCP header %u, headers too long %u, no head %u; Z %u, S %u, O %u\n",
		when, p->frags, p->frags_sub,
		p->frags ? div_u64(p->head_bytes, p->frags) : 0, p->fresh,
		p->fresh ? div_u64(p->fresh_ns, p->fresh) : 0,
		p->entries - p->asnew_n, p->rec_timed,
		p->rec_timed ? div_u64(p->rec_ns, p->rec_timed) : 0,
		p->asnew_n,
		p->asnew == AC_RXPOOL_ASNEW_COUNT ? "pages from the system not all seen by the callback" :
		p->asnew == AC_RXPOOL_ASNEW_HEAD ? "a page went up as a head" :
		"none",
		p->head_up, p->why[AC_RXFRAGX_NOTDATA], p->why[AC_RXFRAGX_SHORT],
		p->why[AC_RXFRAGX_FRAG80211], p->why[AC_RXFRAGX_AMSDU],
		p->why[AC_RXFRAGX_SNAP], p->why[AC_RXFRAGX_PROTO],
		p->why[AC_RXFRAGX_IP], p->why[AC_RXFRAGX_LONG], p->nohead,
		ac->rxs.zero_len, ac->rxs.stale, ac->rxs.len_odd);
}

static void ac_rxpool_reset(struct brcms_ac_rxpool *p)
{
	p->entries = p->inplace = p->up = 0;
	p->kept_short = p->kept_mon = p->nobuild = 0;
	p->nomem = p->low = p->maperr = p->ring = p->flushed = 0;
	p->timed = 0;
	p->clean_ns = p->lines = 0;
	/* J9 pass 23 */
	p->frag = false;
	p->asnew = AC_RXPOOL_ASNEW_NONE;
	p->fresh = p->rec_timed = p->asnew_n = 0;
	p->fresh_ns = p->rec_ns = p->head_bytes = 0;
	p->frags = p->frags_sub = p->nohead = p->head_up = 0;
	memset(p->why, 0, sizeof(p->why));
}

/*
 * Start (after ac_rx_nowr_mode, before the ring is filled): with
 * rx_zc = 3, checks, then the pool; any refusal sets rx_zc to 0 (the copy
 * from the unwritten ring of pass 14). Stop (receive DMA stopped, pages of
 * the ring given back): last J9-39-Z line, pool destroyed (pages still up
 * in the stack come back to the system later, page_pool_destroy).
 */
void brcms_ac_rxpool_mode(struct brcms_ac *ac, bool start)
{
	struct brcms_ac_rxpool *p = &ac->rxpool;
	struct page_pool_params pp = {};
	enum brcms_ac_rxlenx_pool w;
	bool lay;

	if (!start) {
		if (!p->pp)
			return;
		brcms_ac_rxpool_flush(ac);
		brcms_ac_rxpool_log(ac, "at the stop");
		page_pool_destroy(p->pp);
		p->pp = NULL;
		return;
	}
	if (p->pp) {			/* a start without a stop */
		brcms_ac_rxpool_flush(ac);
		page_pool_destroy(p->pp);
		p->pp = NULL;
	}
	ac_rxpool_reset(p);
	if (ac->rx_zc != 3 && ac->rx_zc != 4)
		return;
	p->hr = AC_RXLENX_POOL_HR;
	lay = brcms_ac_rxlenx_pool_layout(PAGE_SIZE, ac_rxpool_shinfo, p->hr,
					  AC_RX_BUFSZ, AC_RXLENX_POOL_ALIGN) &&
	      brcms_ac_dcache_line() <= AC_RXLENX_POOL_ALIGN;
	w = brcms_ac_rxlenx_pool(ac->probe.mode || ac->rxhi.on || ac->coh.on,
				 brcms_ac_dma_coherent(ac), ac->rx_nowr, lay);
	if (w != AC_RXLENX_POOL_ON) {
		ac_warn(ac, "J9-39-Z: ac_rx_zc=%u refused for this start: %s; frames copied from the ring (ac_rx_zc=0)\n",
			ac->rx_zc, brcms_ac_rxlenx_pool_name[w]);
		ac->rx_zc = 0;
		return;
	}
	pp.order = 0;
	pp.pool_size = AC_RXPOOL_SIZE;
	pp.nid = NUMA_NO_NODE;
	pp.dev = ac->core->dma_dev;
	pp.dma_dir = DMA_BIDIRECTIONAL;	/* the CPU writes the zero */
	pp.flags = PP_FLAG_DMA_MAP;
	if (ac->rx_zc == 4) {
		/* J9 pass 23: each page new from the system, cleaned once */
		pp.init_callback = ac_rxpool_init_cb;
		pp.init_arg = ac;
	}
	p->pp = page_pool_create(&pp);
	if (IS_ERR(p->pp)) {
		ac_warn(ac, "J9-39-Z: ac_rx_zc=%u refused for this start: page_pool_create: %ld; frames copied from the ring (ac_rx_zc=0)\n",
			ac->rx_zc, PTR_ERR(p->pp));
		p->pp = NULL;
		ac->rx_zc = 0;
		return;
	}
	if (ac->rx_zc == 4) {
		p->frag = true;
		ac_info(ac, "J9-39-Z: receive pool on, bodies as page fragments (ac_rx_zc=4): one page of %lu bytes per slot, zone of %u bytes at %u (D-cache line %u); a page new from the system gets the zero of RxFrameSize and its zone cleaned to the memory once, in the callback of the pool; a page back from the stack, or left on its slot, enters the ring with nothing written; data frames of %u bytes or more go up as a head of their headers (%u bytes at most) and the rest of the frame as a fragment of the page; other frames, frames shorter than that and the monitor mode copied\n",
			PAGE_SIZE, AC_RX_BUFSZ, p->hr, brcms_ac_dcache_line(),
			AC_RXLENX_POOL_COPYMAX, AC_RXFRAGX_HEAD_MAX);
		return;
	}
	ac_info(ac, "J9-39-Z: receive pool on: one page of %lu bytes per slot, zone of %u bytes at %u (skb_shared_info %u bytes at the end, D-cache line %u); each page that enters the ring gets the zero of RxFrameSize and its zone cleaned to the memory (L1 then L2); a page left on its slot is posted again with nothing written; frames shorter than %u bytes and the monitor mode copied\n",
		PAGE_SIZE, AC_RX_BUFSZ, p->hr, ac_rxpool_shinfo,
		brcms_ac_dcache_line(), AC_RXLENX_POOL_COPYMAX);
}
