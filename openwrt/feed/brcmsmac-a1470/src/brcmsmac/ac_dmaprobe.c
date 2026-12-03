// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: probe of DMA coherence in reception.
 *
 * The driver of origin receives into ordinary buffers of the system and does
 * no cache operation for them (clean-room spec 39 §3.1,
 * §3.2); its §8 question 1 asks whether the DMA of the two BCM4360 is
 * coherent with the caches under Linux. This is a measure, not a new receive
 * path: with ac_dma_probe = 0 nothing changes. Otherwise one slot of the
 * receive ring out of every ac_dma_probe_every gets a probe page in place of
 * its ordinary buffer, of one of three kinds:
 *
 *  1 witness: low memory, streaming mapping with its syncs (bidirectional,
 *    so that the pattern the CPU wrote is in memory before the core writes:
 *    the judge then also sees what the core did not write);
 *  2 high memory (physical address at or above 0x80000000, the native
 *    address of the RAM on this SoC), mapped with DMA_ATTR_SKIP_CPU_SYNC,
 *    read through kmap_local_page, never synchronised;
 *  3 low memory (the alias at 0), as 2;
 *  4 the three in turn, slot by slot;
 *  5 high memory, the pattern cleaned to the memory before the core gets the
 *    buffer, its lines left in the caches but clean (J9 pass 11);
 *  6 high memory, the pattern cleaned then invalidated: nothing of the
 *    buffer in the caches (J9 pass 11);
 *  7 the modes 1, 2, 5 and 6 in turn, slot by slot (J9 pass 11);
 *  8 high memory, the pattern written dirty, then pushed out of the L1
 *    cache alone: clean by address (DCCMVAC), line by line, then a barrier,
 *    no operation of the outer L2 controller, nothing at the return (J9 pass
 *    12, part A: is the race of a dirty line between the L1 of a core and
 *    the coherency port, the L2 being on the way of the core's writes?);
 *  9 the modes 1, 2, 8 and 5 in turn, slot by slot (J9 pass 12);
 * 10 high memory, as 6 (nothing of the buffer in the caches when the core
 *    gets it), and the whole zone invalidated at the return, L2 then L1, by
 *    the unmap with its sync, before the first judge (J9 pass 12b: does an
 *    invalidation throw away what the core has just written? the case of the
 *    ordinary streaming DMA of a kernel at the native address);
 * 11 as 5 (lines present in the caches, clean), invalidated at the return;
 * 12 as 10, then the CPU reads the whole zone before the buffer is posted,
 *    which brings its 64 lines back into the caches, clean, as a prefetch
 *    would; invalidated at the return;
 * 13 the modes 1, 10, 11 and 12 in turn, slot by slot (J9 pass 12b).
 *
 * Mode 12 reads at the post, before the descriptor goes to the core: the
 * lines are then surely in the caches before the core can write. A read later
 * on, while the buffer is on the ring, would be just as safe for the data (a
 * clean line is never written back), but whether it came before or after the
 * write of the core would not be known.
 *
 * The clean by address is broadcast to the other core when bit 0 (FW) of
 * the auxiliary control register is set, which Linux does for the Cortex-A9
 * MPCore (__v7_ca9mp_setup of arch/arm/mm/proc-v7.S); the register is read
 * and logged at the start of modes 8 and 9, which are refused without the
 * bit. The fill and the clean of a mode 8 buffer run on one core anyway
 * (preemption off), so its dirty lines are in the L1 that is cleaned.
 *
 * On a kernel without memory below 0x80000000 (Linux at the native address
 * of the RAM, PHYS_OFFSET 0x80000000): the high memory modes take ordinary
 * pages, all of them at or above 0x80000000, with the same check of the
 * address; mode 3 is refused at the start and its slots in mode 4 keep their
 * ordinary buffer (counted as refused, no page taken); the witness takes any
 * page (it is synchronised: its verdict does not depend on the address).
 *
 * Modes 2 and 3: the pattern is written through the cached mapping and not
 * cleaned (lines dirty in the caches), the buffer is read back through the
 * cached mapping without invalidation and judged (ac_dmaprobex.c). A buffer
 * judged right is handed over as today, by a copy into an skb; any other is
 * dropped and counted. With ac_dma_probe_inv (default on), a bad buffer of
 * modes 2 and 3 is judged a second time after an invalidation, once its
 * verdict is counted: it tells "the data was in memory, the CPU saw stale
 * lines" from "the core did not write there".
 *
 * Counters by mode in the debugfs file a1470/dmaprobe of the radio, line
 * J9-39-P at the stop of the interface; the first bad buffers are logged
 * (physical address, RxFrameSize, lines still at the pattern).
 *
 * The descriptor of a probe slot announces the same 2048 bytes as the others
 * (AC_RX_BUFSZ); the receive offset is unchanged.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gfp.h>
#include <linux/highmem.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static uint ac_dma_probe;
module_param(ac_dma_probe, uint, 0644);
MODULE_PARM_DESC(ac_dma_probe,
		 "AC cores: probe of the RX DMA coherence, read at each start of the radio: 0 = off (default), 1 = witness (low memory, synchronised), 2 = high memory, pattern dirty, 3 = low memory, pattern dirty, 4 = 1, 2, 3 in turn, 5 = high memory, pattern clean in the caches, 6 = high memory, pattern cleaned and invalidated, 7 = 1, 2, 5, 6 in turn, 8 = high memory, pattern cleaned from the L1 cache only, 9 = 1, 2, 8, 5 in turn, 10 = as 6, invalidated at the return before the judge, 11 = as 5, invalidated at the return, 12 = as 10, read by the CPU before the post, 13 = 1, 10, 11, 12 in turn");

static uint ac_dma_probe_every = 8;
module_param(ac_dma_probe_every, uint, 0644);
MODULE_PARM_DESC(ac_dma_probe_every,
		 "AC cores: one slot of the 64 of the receive ring out of this many gets a probe buffer (2 to 64, default 8)");

static bool ac_dma_probe_inv = true;
module_param(ac_dma_probe_inv, bool, 0644);
MODULE_PARM_DESC(ac_dma_probe_inv,
		 "AC cores: a bad probe buffer of modes 2 and 3 is judged again after an invalidation, once counted (default on)");

#define AC_PROBE_HIGH_PA	0x80000000ull	/* native address of the RAM */
#define AC_PROBE_BAD_LOG	10		/* bad buffers logged per session */
#define AC_PROBE_SPIN_US	200		/* as the wait on RxFrameSize, clean-room spec 11 §3.6 */

static const char *const ac_probe_mode_name[AC_PROBEX_NMODE] = {
	"off", "witness", "high, no sync", "low, no sync", "unused",
	"high, pattern clean", "high, pattern clean and invalidated", "unused",
	"high, pattern cleaned from the L1 only", "unused",
	"high, nothing in the caches, invalidated at the return",
	"high, lines clean in the caches, invalidated at the return",
	"high, read by the CPU before the post, invalidated at the return",
};

static const char *const ac_probe_cls_name[AC_PROBEX_NCLS] = {
	"right (CRC)", "right (no line at the pattern)", "pattern intact",
	"wrong content", "other", "FCS error",
};

/* ---------------------------------------------------------------------- */
/* Pages                                                                  */
/* ---------------------------------------------------------------------- */

/*
 * Direction of the mapping of a mode. Modes 2 and 3 as in pass 10. Modes 1,
 * 5 and 6: bidirectional, because their pattern must reach the memory: on
 * ARMv7 the map and sync for the device of a FROM_DEVICE range only
 * invalidate, while those of a bidirectional range clean (L1 and L2), and
 * its sync for the CPU invalidates (arch/arm/mm/dma-mapping.c).
 */
static enum dma_data_direction ac_probe_dir(unsigned int mode)
{
	return mode == AC_PROBEX_HIGH || mode == AC_PROBEX_LOW ?
	       DMA_FROM_DEVICE : DMA_BIDIRECTIONAL;
}

/* Mapping undone and page freed (DMA stopped, or the buffer is done with) */
static void ac_probe_release(struct brcms_ac *ac,
			     const struct brcms_ac_probex_slot *s, bool sync)
{
	struct brcms_ac_probex_cnt *c = &ac->probe.c[s->mode];
	struct device *dev = ac->core->dma_dev;

	if (s->mode == AC_PROBEX_WITNESS)
		dma_unmap_page_attrs(dev, s->dma, AC_PROBEX_ZONE,
				     DMA_BIDIRECTIONAL,
				     sync ? 0 : DMA_ATTR_SKIP_CPU_SYNC);
	else
		dma_unmap_page_attrs(dev, s->dma, AC_PROBEX_ZONE,
				     ac_probe_dir(s->mode),
				     DMA_ATTR_SKIP_CPU_SYNC);
	c->unmapped++;
	__free_page(s->page);
	c->returned++;
}

/* Every probe page of the ring given back; the receive DMA is stopped */
void brcms_ac_probe_flush(struct brcms_ac *ac)
{
	struct brcms_ac_probex_slot s;
	unsigned int i;

	if (!ac->probe.book.held)
		return;
	for (i = 0; i < AC_RX_NDESC; i++)
		if (brcms_ac_probex_get(&ac->probe.book, i, &s))
			ac_probe_release(ac, &s, false);
}

/*
 * Slot i about to be posted: a probe page if the slot is one, with its
 * pattern, mapped; returns its bus address, or 0 for an ordinary buffer (not
 * a probe slot, or no page fit: counted). A page still on the slot (a
 * continuation buffer passed over by the drain) is released first.
 */
dma_addr_t brcms_ac_probe_post(struct brcms_ac *ac, unsigned int i)
{
	struct brcms_ac_probe *p = &ac->probe;
	struct device *dev = ac->core->dma_dev;
	struct brcms_ac_probex_slot n = {}, old;
	struct brcms_ac_probex_cnt *c;
	unsigned int mode;
	struct page *pg;
	dma_addr_t pa;
	phys_addr_t phys;
	u8 *va;

	if (brcms_ac_probex_get(&p->book, i, &old)) {
		p->c[old.mode].skipped++;
		ac_probe_release(ac, &old, false);
	}
	mode = brcms_ac_probex_slot_mode(i, p->every, p->mode);
	if (!mode)
		return 0;
	c = &p->c[mode];
	/* J9 pass 12: no memory below 0x80000000, mode 3 has no page */
	if (!p->low && brcms_ac_probex_low(mode)) {
		c->refused++;
		return 0;
	}

	pg = alloc_page(GFP_ATOMIC | __GFP_NOWARN |
			(brcms_ac_probex_high(mode) ? __GFP_HIGHMEM : 0));
	if (!pg) {
		c->nomem++;
		return 0;
	}
	c->taken++;
	phys = page_to_phys(pg);
	/* the witness is synchronised: any page will do (J9 pass 12) */
	if (mode != AC_PROBEX_WITNESS &&
	    brcms_ac_probex_high(mode) != ((u64)phys >= AC_PROBE_HIGH_PA)) {
		c->refused++;
		__free_page(pg);
		c->returned++;
		return 0;
	}
	n.cookie = brcms_ac_probex_cookie(&p->book);
	if (mode == AC_PROBEX_WITNESS) {
		/* the pattern reaches memory through the clean of the mapping */
		va = kmap_local_page(pg);
		brcms_ac_probex_fill(va, n.cookie);
		kunmap_local(va);
		pa = dma_map_page(dev, pg, 0, AC_PROBEX_ZONE, DMA_BIDIRECTIONAL);
	} else if (mode == AC_PROBEX_L1) {
		/*
		 * Mode 8: the pattern written dirty, then cleaned from the L1
		 * cache of this core alone (broadcast to the other one with
		 * FW), on the same core as the fill.
		 */
		u64 t;

		preempt_disable();
		va = kmap_local_page(pg);
		brcms_ac_probex_fill(va, n.cookie);
		t = ktime_get_ns();
		brcms_ac_l1_clean(va, AC_PROBEX_ZONE);
		c->clean_ns += ktime_get_ns() - t;
		c->cleans++;
		kunmap_local(va);
		preempt_enable();
		pa = dma_map_page_attrs(dev, pg, 0, AC_PROBEX_ZONE,
					ac_probe_dir(mode), DMA_ATTR_SKIP_CPU_SYNC);
	} else {
		/* modes 2 and 3: the pattern stays in the caches, dirty */
		va = kmap_local_page(pg);
		brcms_ac_probex_fill(va, n.cookie);
		kunmap_local(va);
		pa = dma_map_page_attrs(dev, pg, 0, AC_PROBEX_ZONE,
					ac_probe_dir(mode), DMA_ATTR_SKIP_CPU_SYNC);
	}
	if (dma_mapping_error(dev, pa)) {
		c->maperr++;
		__free_page(pg);
		c->returned++;
		return 0;
	}
	c->mapped++;
	/*
	 * Mode 5: cleaned (L1 and L2), the lines stay in the caches, clean.
	 * Mode 6: then invalidated (L2 and L1): nothing left in the caches,
	 * the memory holds the pattern. Nothing else until the buffer is back.
	 * J9 pass 12: the clean of mode 5 timed, beside the L1 one of mode 8.
	 */
	if (brcms_ac_probex_clean_pre(mode)) {	/* 5, 6, 10, 11, 12 */
		u64 t = ktime_get_ns();

		dma_sync_single_for_device(dev, pa, AC_PROBEX_ZONE,
					   DMA_BIDIRECTIONAL);
		c->clean_ns += ktime_get_ns() - t;
		c->cleans++;
	}
	if (brcms_ac_probex_inv_pre(mode))	/* 6, 10, 12 */
		dma_sync_single_for_cpu(dev, pa, AC_PROBEX_ZONE,
					DMA_BIDIRECTIONAL);
	if (mode == AC_PROBEX_IREAD) {
		/*
		 * J9 pass 12b, mode 12: every line read back into the caches
		 * (clean, the memory holds the pattern), before the descriptor
		 * goes to the core.
		 */
		va = kmap_local_page(pg);
		if (brcms_ac_probex_pat_lines(va, n.cookie) != ~0ull)
			c->read_pre_bad++;
		kunmap_local(va);
		c->read_pre++;
	}
	if (upper_32_bits(pa)) {	/* the descriptor takes 32 bits only */
		n.page = pg;
		n.dma = pa;
		n.mode = mode;
		c->maperr++;
		ac_probe_release(ac, &n, false);
		return 0;
	}
	n.page = pg;
	n.dma = pa;
	n.phys = phys;
	n.mode = mode;
	brcms_ac_probex_put(&p->book, i, &n, NULL);
	brcms_ac_probex_cnt_pa(c, phys);
	c->posted++;
	return pa;
}

/*
 * RxFrameSize of the probe buffer of slot i, as ac_rx_take reads it: waited
 * for while the first word is still the pattern, AC_PROBE_SPIN_US at most;
 * 0 if it stays so. *tries: the turns of the wait.
 */
unsigned int brcms_ac_probe_len(struct brcms_ac *ac, unsigned int i,
				unsigned int *tries)
{
	const struct brcms_ac_probex_slot *s = &ac->probe.book.s[i];
	struct device *dev = ac->core->dma_dev;
	bool w = s->mode == AC_PROBEX_WITNESS;
	unsigned int t, l;
	u8 *va;

	if (w) {
		va = page_address(s->page);
		dma_sync_single_range_for_cpu(dev, s->dma, 0, 4,
					      DMA_BIDIRECTIONAL);
	} else {
		va = kmap_local_page(s->page);
	}
	for (t = 0; brcms_ac_probex_first_word(va, s->cookie) &&
	     t < AC_PROBE_SPIN_US; t++) {
		udelay(1);
		rmb();
		if (w)
			dma_sync_single_range_for_cpu(dev, s->dma, 0, 4,
						      DMA_BIDIRECTIONAL);
	}
	l = brcms_ac_probex_first_word(va, s->cookie) ? 0 :
	    get_unaligned_le16(va);
	if (!w)
		kunmap_local(va);
	*tries = t;
	return l;
}

/* ---------------------------------------------------------------------- */
/* A probe buffer taken back                                              */
/* ---------------------------------------------------------------------- */

static void ac_probe_log_bad(struct brcms_ac *ac,
			     const struct brcms_ac_probex_slot *s,
			     unsigned int i, unsigned int take_len,
			     const struct brcms_ac_probex_res *r,
			     const struct brcms_ac_probex_res *r2)
{
	unsigned int fl = r->pat_frame ? (unsigned int)__ffs64(r->pat_frame) : 0;
	unsigned int ll = r->pat_frame ? (unsigned int)fls64(r->pat_frame) - 1 : 0;
	unsigned int nf = (unsigned int)hweight64(r->pat_frame);
	phys_addr_t phys = s->phys;

	ac_info(ac,"J9-39-P: probe mode %u slot %u: %s, phys %pa, RxFrameSize %u (taken %u)%s; %u lines of 32 at the pattern, bytes %d to %d; in the frame: %u lines, bytes %u to %u; CRC %08x FCS %08x (%s); after invalidation: %s, %u lines at the pattern\n",
		s->mode, i, ac_probe_cls_name[r->cls], &phys, r->len, take_len,
		r->amsdu ? ", A-MSDU piece" : r->dec ? ", decrypted by the core" : "",
		r->npat, r->first < 0 ? -1 : r->first * AC_PROBEX_LINE,
		r->last < 0 ? -1 : (r->last + 1) * AC_PROBEX_LINE - 1,
		nf, fl * AC_PROBEX_LINE,
		r->pat_frame ? (ll + 1) * AC_PROBEX_LINE - 1 : 0,
		r->crc, r->fcs, r->crc_used ? "used" : "not used",
		r2 ? ac_probe_cls_name[r2->cls] : "not done",
		r2 ? r2->npat : 0);
}

/*
 * The probe buffer of slot i out of the ring (ac_rx_take gave take_len, 0
 * for a buffer without a frame to decode, and giant): judged, counted, then
 * handed over as today by a copy if right and the radio is up, dropped
 * otherwise; the page is freed.
 */
void brcms_ac_probe_frame(struct brcms_ac *ac, unsigned int i,
			  unsigned int take_len, bool giant)
{
	struct brcms_ac_probe *p = &ac->probe;
	struct device *dev = ac->core->dma_dev;
	struct brcms_ac_probex_res r, r2;
	struct brcms_ac_probex_slot s;
	struct brcms_ac_probex_cnt *c;
	bool w, iv, inv = false, changed, give;
	u8 *va;

	if (!brcms_ac_probex_get(&p->book, i, &s))
		return;
	c = &p->c[s.mode];
	w = s.mode == AC_PROBEX_WITNESS;
	iv = brcms_ac_probex_inv_ret(s.mode);
	c->recv++;
	if (w) {
		/* unmapped with its sync: the CPU reads the memory */
		dma_unmap_page(dev, s.dma, AC_PROBEX_ZONE, DMA_BIDIRECTIONAL);
		c->unmapped++;
		va = page_address(s.page);
	} else if (iv) {
		/*
		 * J9 pass 12b, modes 10 to 12: unmapped with its sync, that is
		 * the whole zone invalidated in the L2 (outer_inv_range) then
		 * in the L1 (v7_dma_inv_range), as for a FROM_DEVICE mapping,
		 * before anything is judged.
		 */
		u64 t = ktime_get_ns();

		dma_unmap_page(dev, s.dma, AC_PROBEX_ZONE, ac_probe_dir(s.mode));
		c->inv_ret_ns += ktime_get_ns() - t;
		c->inv_ret++;
		c->unmapped++;
		va = kmap_local_page(s.page);
	} else {
		va = kmap_local_page(s.page);
	}
	brcms_ac_probex_judge(va, s.cookie, &r);
	c->cls[r.cls]++;
	if (r.cls == AC_PROBEX_RIGHT_CLEAN) {
		if (r.amsdu)
			c->amsdu++;
		else
			c->dec++;
	}
	if (r.crc_ok && r.pat_frame)
		c->crc_ok_pat++;
	/* the drain read another length, or none while the judge reads one */
	changed = take_len ? r.len != take_len :
		  !giant && r.cls != AC_PROBEX_INTACT;
	if (changed)
		c->len_changed++;

	/* modes 10 to 12: already invalidated, no second judge */
	if (!w && !iv && p->inv &&
	    (r.cls == AC_PROBEX_INTACT || r.cls == AC_PROBEX_WRONG)) {
		dma_sync_single_for_cpu(dev, s.dma, AC_PROBEX_ZONE,
					ac_probe_dir(s.mode));
		brcms_ac_probex_judge(va, s.cookie, &r2);
		inv = true;
		if (r2.cls == AC_PROBEX_RIGHT_CRC ||
		    r2.cls == AC_PROBEX_RIGHT_CLEAN)
			c->inv_right++;
		else if (r2.npat)
			c->inv_pat++;
		else
			c->inv_other++;
	}
	if ((r.cls == AC_PROBEX_INTACT || r.cls == AC_PROBEX_WRONG) &&
	    p->bad_logged < AC_PROBE_BAD_LOG) {
		p->bad_logged++;
		ac_probe_log_bad(ac, &s, i, take_len, &r, inv ? &r2 : NULL);
	}

	give = ac->hw_up && !giant && !changed && take_len &&
	       brcms_ac_probex_good(&r);
	if (give) {
		brcms_ac_rx_deliver(ac, va, r.len);
		c->delivered++;
	} else if (ac->amsdu && ac->hw_up) {
		/* as a buffer without a frame: an open A-MSDU is given up */
		if (giant && r.cls != AC_PROBEX_INTACT)
			brcms_ac_amsdu_giant(ac, va, r.len);
		else
			brcms_ac_amsdu_zero(ac);
	}
	if (!w)
		kunmap_local(va);
	if (w || iv) {		/* already unmapped */
		__free_page(s.page);
		c->returned++;
	} else {
		ac_probe_release(ac, &s, false);
	}
}

/* ---------------------------------------------------------------------- */
/* Session, log and debugfs                                               */
/* ---------------------------------------------------------------------- */

#define AC_PROBE_LINE	1280	/* allocated: too big for the stack */

static int ac_probe_fmt(struct brcms_ac *ac, unsigned int m, char *b, size_t n)
{
	const struct brcms_ac_probex_cnt *c = &ac->probe.c[m];
	phys_addr_t lo = c->pa_min, hi = c->pa_max;

	return scnprintf(b, n,
			 "J9-39-P: probe mode %u (%s): one slot in %u; posted %u, received %u: right %u by CRC, %u without a line at the pattern (%u A-MSDU pieces, %u decrypted by the core); pattern intact %u, wrong content %u, other %u; FCS errors from the core %u; delivered %u; passed over %u, length read twice and different %u, CRC right with a line at the pattern %u; after invalidation right %u, still at the pattern %u, other %u; pages refused %u, none %u, mapping failed %u; pages taken %u, returned %u, mappings %u, undone %u, on the ring %u; phys %pa to %pa; cleans before the post %u, %llu ns per buffer; invalidated at the return %u, %llu ns per buffer; read before the post %u, of them not at the pattern %u\n",
			 m, ac_probe_mode_name[m], ac->probe.every, c->posted,
			 c->recv, c->cls[AC_PROBEX_RIGHT_CRC],
			 c->cls[AC_PROBEX_RIGHT_CLEAN], c->amsdu, c->dec,
			 c->cls[AC_PROBEX_INTACT], c->cls[AC_PROBEX_WRONG],
			 c->cls[AC_PROBEX_OTHER], c->cls[AC_PROBEX_FCSERR],
			 c->delivered, c->skipped, c->len_changed,
			 c->crc_ok_pat, c->inv_right, c->inv_pat, c->inv_other,
			 c->refused, c->nomem, c->maperr, c->taken,
			 c->returned, c->mapped, c->unmapped,
			 c->taken - c->returned, c->posted ? &lo : &hi, &hi,
			 c->cleans,
			 c->cleans ? div_u64(c->clean_ns, c->cleans) : 0,
			 c->inv_ret,
			 c->inv_ret ? div_u64(c->inv_ret_ns, c->inv_ret) : 0,
			 c->read_pre, c->read_pre_bad);
}

/*
 * Modes used in this session (1 to 3 for mode 4; 1, 2, 5, 6 for mode 7;
 * 1, 2, 8, 5 for mode 9)
 */
static bool ac_probe_used(struct brcms_ac *ac, unsigned int m)
{
	unsigned int s = ac->probe.mode;

	if (s == AC_PROBEX_ALL)
		return m >= AC_PROBEX_WITNESS && m <= AC_PROBEX_LOW;
	if (s == AC_PROBEX_ALLH)
		return m == AC_PROBEX_WITNESS || m == AC_PROBEX_HIGH ||
		       m == AC_PROBEX_HCLEAN || m == AC_PROBEX_HINV;
	if (s == AC_PROBEX_ALLL1)
		return m == AC_PROBEX_WITNESS || m == AC_PROBEX_HIGH ||
		       m == AC_PROBEX_L1 || m == AC_PROBEX_HCLEAN;
	if (s == AC_PROBEX_ALLI)
		return m == AC_PROBEX_WITNESS || brcms_ac_probex_inv_ret(m);
	return s == m;
}

/*
 * Start of the radio (before the ring is filled): the settings are read and
 * the counters cleared. Stop (DMA stopped): one line per mode used, then
 * every page still on the ring is given back.
 */
void brcms_ac_probe_mode(struct brcms_ac *ac, bool start)
{
	struct brcms_ac_probe *p = &ac->probe;
	unsigned int m;
	char *b;

	if (start) {
		brcms_ac_probe_flush(ac);
		p->mode = min_t(uint, READ_ONCE(ac_dma_probe), AC_PROBEX_MAX);
		/* J9 pass 11: the receive path in high memory takes the ring */
		if (p->mode && ac->rxhi.on) {
			ac_warn(ac, "J9-39-P: probe not started: ac_rx_hi is on\n");
			p->mode = 0;
		}
		/* J9 pass 12: a kernel without memory below 0x80000000 */
		p->low = brcms_ac_low_memory();
		if (p->mode && !p->low) {
			if (p->mode == AC_PROBEX_LOW) {
				ac_warn(ac, "J9-39-P: probe mode 3 not started: no memory below 0x80000000 (PHYS_OFFSET %pa)\n",
					&(phys_addr_t){ PHYS_OFFSET });
				p->mode = 0;
			} else {
				ac_info(ac, "J9-39-P: no memory below 0x80000000 (PHYS_OFFSET %pa): every page is at the native address%s\n",
					&(phys_addr_t){ PHYS_OFFSET },
					p->mode == AC_PROBEX_ALL ?
					", the slots of mode 3 keep their ordinary buffer" : "");
			}
		}
		/* J9 pass 12: the clean of the L1 alone must reach both cores */
		if (p->mode == AC_PROBEX_L1 || p->mode == AC_PROBEX_ALLL1) {
			u32 actlr;
			bool bc = brcms_ac_maint_broadcast(&actlr);

			ac_info(ac, "J9-39-P: auxiliary control %08x: cache maintenance broadcast (FW, bit 0) %u, SMP (bit 6) %u; D-cache line %u bytes; DMA API: device %s\n",
				actlr, actlr & 1, (actlr >> 6) & 1,
				brcms_ac_dcache_line(),
				brcms_ac_dma_coherent(ac) ? "COHERENT (no cache operation by the API: mode 5 is mode 2)" : "not coherent");
			if (!bc) {
				ac_warn(ac, "J9-39-P: probe mode %u not started: the clean by address is not broadcast to the other core\n",
					p->mode);
				p->mode = 0;
			}
		}
		/*
		 * J9 pass 12b: modes 10 to 13 measure the invalidation of the
		 * DMA API; on a device it calls coherent, the unmap does none
		 * and the measure would mean nothing.
		 */
		if (p->mode >= AC_PROBEX_IINV) {
			u32 actlr;

			brcms_ac_maint_broadcast(&actlr);
			ac_info(ac, "J9-39-P: auxiliary control %08x: cache maintenance broadcast (FW, bit 0) %u; DMA API: device %s; modes 10 to 12 invalidate the zone (L2 then L1) at the return, before the judge, no second judge\n",
				actlr, actlr & 1,
				brcms_ac_dma_coherent(ac) ? "COHERENT" : "not coherent");
			if (brcms_ac_dma_coherent(ac)) {
				ac_warn(ac, "J9-39-P: probe mode %u not started: the DMA API makes no cache operation for this device\n",
					p->mode);
				p->mode = 0;
			}
		}
		/* J9 pass 21: the ring may hold 128; the book covers 64 slots */
		p->every = clamp_t(uint, READ_ONCE(ac_dma_probe_every), 2,
				   AC_PROBEX_NSLOT);
		p->inv = READ_ONCE(ac_dma_probe_inv);
		p->bad_logged = 0;
		for (m = 0; m < AC_PROBEX_NMODE; m++)
			brcms_ac_probex_cnt_reset(&p->c[m]);
		if (p->mode)
			ac_info(ac, "J9-39-P: probe of the RX DMA coherence on: mode %u, one slot of the %u of the ring in %u, second judge after invalidation %s\n",
				p->mode, ac->rx_n, p->every,
				p->inv ? "on" : "off");
		return;
	}
	brcms_ac_probe_flush(ac);
	b = p->mode ? kmalloc(AC_PROBE_LINE, GFP_ATOMIC) : NULL;
	if (p->mode && !b)
		ac_warn(ac, "J9-39-P: no memory for the lines of the probe\n");
	for (m = AC_PROBEX_WITNESS; m < AC_PROBEX_NMODE && b; m++) {
		if (brcms_ac_probex_mixed(m) || !ac_probe_used(ac, m))
			continue;
		ac_probe_fmt(ac, m, b, AC_PROBE_LINE);
		ac_info(ac, "%s", b);
	}
	kfree(b);
	p->mode = 0;
}

static int ac_probe_show(struct seq_file *sf, void *unused)
{
	struct brcms_ac *ac = sf->private;
	char *b = kmalloc(AC_PROBE_LINE, GFP_KERNEL);
	unsigned int m;

	if (!b)
		return -ENOMEM;

	seq_printf(sf, "mode %u, one slot in %u, second judge %s, probe pages on the ring %u\n",
		   ac->probe.mode, ac->probe.every, ac->probe.inv ? "on" : "off",
		   ac->probe.book.held);
	for (m = AC_PROBEX_WITNESS; m < AC_PROBEX_NMODE; m++) {
		if (brcms_ac_probex_mixed(m))
			continue;
		ac_probe_fmt(ac, m, b, AC_PROBE_LINE);
		seq_puts(sf, b);
	}
	kfree(b);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_probe);

void brcms_ac_probe_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	debugfs_create_file("dmaprobe", 0400, dir, ac, &ac_probe_fops);
}
