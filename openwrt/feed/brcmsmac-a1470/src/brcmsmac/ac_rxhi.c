// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: reception into pages of high memory, without a copy of
 * the body and without any cache operation on the frame.
 *
 * Ground: the probe of pass 10 found that what the core writes into a page
 * at or above 0x80000000 (the native address of the RAM, where Linux keeps
 * its high memory) is seen by the CPU without any cache operation, and not
 * so in low memory (alias at 0). Its long run found 10 lines out of 3.6
 * million buffers where a dirty line of the CPU was written back over the
 * data of the core: so this path never gives the core a page with a line
 * that may be dirty. The driver of origin does the same, with ordinary
 * buffers of the system and no cache operation (clean-room spec 39 §3.1, §3.2).
 *
 * With ac_rx_hi = 1 (read at each start of the radio; 0, the default, keeps
 * the current path untouched), each slot of the receive ring gets a page of
 * high memory (physical address checked, else the slot keeps its coherent
 * buffer for this post, counted), mapped with DMA_ATTR_SKIP_CPU_SYNC and read
 * through kmap_local_page without invalidation. A data frame (decrypted by
 * the core, or not protected) longer than AC_RXHI_COPYMAX goes to mac80211
 * as an skb whose linear part holds the 802.11 header, the CCMP header, the
 * LLC/SNAP header and AC_RXHI_PULL bytes (the IP and TCP headers, for GRO,
 * the bridge and the firewall), copied from the cached page; the rest of the
 * MPDU stays in the page, attached as a fragment. Anything else (management
 * and control frames, A-MSDU pieces, frames mac80211 decrypts, the monitor
 * mode, short frames, FCS errors) is copied out as today, from the cached
 * page, and the page stays on the ring.
 *
 * Lines that may be dirty when a page goes back to the core, and what is
 * done (counted, timed with ac_rx_prof):
 *  - a fresh page of the allocator may hold dirty lines of its last owner:
 *    the 2048 bytes the core may write are cleaned once (L1 and L2);
 *  - the first word is set to zero at each post (RxFrameSize goes there):
 *    its line is cleaned;
 *  - a page back from the stack: nothing in this driver writes into it, nor
 *    GRO, the bridge, the routing or the TCP receive; but a writer in place
 *    of the fragment cannot be ruled out (ESP decrypts in place into the
 *    fragments of an skb that is not cloned). With ac_rx_hi_clean = 1 (the
 *    default) the range lent to the stack is cleaned before the page goes
 *    back to the ring; 0 cleans only the first line;
 *  - the guard pattern is written then cleaned: lines left clean.
 * Reads leave clean lines in the caches; the probe modes 5 and 6 measure
 * whether that matters.
 *
 * Guard of content (ac_rx_hi_check, default on): one post in
 * ac_rx_hi_check_every gets the pattern of the probe of pass 10 (clean), and
 * the frame is judged as there. One wrong frame closes the mode for the
 * session: alert line, every next post gets the coherent buffer again, and a
 * page still on the ring is read after an invalidation (streaming DMA of a
 * buffer given clean: right whether or not the core is coherent), copied out,
 * then given back.
 *
 * Pages lent to the stack are kept in a pool of AC_RXHI_POOL, oldest first,
 * and taken again once the stack let them go (reference count back to one);
 * else a fresh page is taken. Nothing is left at the stop, at a warm restart
 * or at a change of mode: J9-39-H line with the counters (references held 0,
 * mappings made = undone), debugfs file a1470/rxhi.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/gfp.h>
#include <linux/highmem.h>
#include <linux/ieee80211.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static uint ac_rx_hi;
module_param(ac_rx_hi, uint, 0644);
MODULE_PARM_DESC(ac_rx_hi,
		 "AC cores: receive into pages of high memory, the body of data frames handed over without a copy, read at each start of the radio: 0 = off (default), 1 = on");

static bool ac_rx_hi_check = true;
module_param(ac_rx_hi_check, bool, 0644);
MODULE_PARM_DESC(ac_rx_hi_check,
		 "AC cores: with ac_rx_hi, guard of content: one post in ac_rx_hi_check_every gets a pattern and its frame is judged; one wrong frame closes the mode for the session (default on)");

static uint ac_rx_hi_check_every = 64;
module_param(ac_rx_hi_check_every, uint, 0644);
MODULE_PARM_DESC(ac_rx_hi_check_every,
		 "AC cores: guard of ac_rx_hi: one post in this many (2 to 65535, default 64)");

static uint ac_rx_hi_clean = 1;
module_param(ac_rx_hi_clean, uint, 0644);
MODULE_PARM_DESC(ac_rx_hi_clean,
		 "AC cores: with ac_rx_hi, a page back from the stack: 1 = the range lent is cleaned before the page goes back to the core (default), 0 = only the first line");

#define AC_RXHI_HIGH_PA		0x80000000ull
#define AC_RXHI_COPYMAX		256	/* shorter MPDUs: copied whole */
#define AC_RXHI_PULL		80	/* after the 802.11 and CCMP headers */
#define AC_RXHI_SPIN_US		200	/* as the wait on RxFrameSize */
#define AC_RXHI_BAD_LOG		4
#define AC_RXHI_LINE		1536	/* kmalloc'ed */

/* Receive header (clean-room spec 11 §4.1) */
#define RXH_PRS0		0x04
#define RXH_RS1			0x10
#define RXH_RS2			0x12
#define RXH_CHAN		0x16
#define PRXS0_BAD		0x0310
#define RXS_FCSERR		0x0001
#define RXS_PBPRES		0x0004
#define RXS_DECATMPT		0x0008
#define RXS_DECERR		0x0010
#define RXS2_AMSDU		0x0001
#define AC_PLCP			6

static inline u64 ac_rxhi_t(void)
{
	return brcms_ac_rx_prof() ? ktime_get_ns() : 0;
}

/* Bytes [off, off + n) of the mapping cleaned to the memory (L1 and L2) */
static unsigned int ac_rxhi_clean(struct brcms_ac *ac, dma_addr_t pa,
				  unsigned int off, unsigned int n)
{
	unsigned int a = round_down(off, AC_PROBEX_LINE);
	unsigned int e = min_t(unsigned int, round_up(off + n, AC_PROBEX_LINE),
			       AC_RX_BUFSZ);

	if (e <= a)
		return 0;
	/* bidirectional, to the device: clean (arch/arm/mm/dma-mapping.c) */
	dma_sync_single_range_for_device(ac->core->dma_dev, pa, a, e - a,
					 DMA_BIDIRECTIONAL);
	return (e - a) / AC_PROBEX_LINE;
}

static void ac_rxhi_put(struct brcms_ac_rxhi *h, struct page *pg)
{
	put_page(pg);
	h->own--;
	h->released++;
}

/* The page of slot i leaves the ring: mapping undone, *pg handed back */
static struct page *ac_rxhi_unslot(struct brcms_ac *ac, unsigned int i)
{
	struct brcms_ac_rxhi *h = &ac->rxhi;
	struct brcms_ac_rxhi_slot *s = &h->s[i];
	struct page *pg = s->pg;

	dma_unmap_page_attrs(ac->core->dma_dev, s->pa, AC_RX_BUFSZ,
			     DMA_BIDIRECTIONAL, DMA_ATTR_SKIP_CPU_SYNC);
	h->unmapped++;
	memset(s, 0, sizeof(*s));
	h->held--;
	return pg;
}

/* Every page of the ring and of the pool given back; receive DMA stopped */
void brcms_ac_rxhi_flush(struct brcms_ac *ac)
{
	struct brcms_ac_rxhi *h = &ac->rxhi;
	unsigned int i;

	for (i = 0; i < AC_RX_NDESC && h->held; i++)
		if (h->s[i].pg)
			ac_rxhi_put(h, ac_rxhi_unslot(ac, i));
	while (h->pn) {
		ac_rxhi_put(h, h->pool[h->ph].pg);
		h->pool[h->ph].pg = NULL;
		h->ph = (h->ph + 1) % AC_RXHI_POOL;
		h->pn--;
	}
	h->ph = 0;
}

/* The oldest page lent, if the stack let it go: *off, *len its range */
static struct page *ac_rxhi_pool_take(struct brcms_ac_rxhi *h,
				      unsigned int *off, unsigned int *len)
{
	struct brcms_ac_rxhi_rec *r;
	struct page *pg;

	if (!h->pn)
		return NULL;
	r = &h->pool[h->ph];
	if (page_ref_count(r->pg) != 1) {
		h->busy++;
		/* the head held too long by the stack: let it go */
		if (h->pn > AC_RXHI_POOL / 2) {
			ac_rxhi_put(h, r->pg);
			r->pg = NULL;
			h->ph = (h->ph + 1) % AC_RXHI_POOL;
			h->pn--;
			h->evicted++;
		}
		return NULL;
	}
	pg = r->pg;
	*off = r->off;
	*len = r->len;
	r->pg = NULL;
	h->ph = (h->ph + 1) % AC_RXHI_POOL;
	h->pn--;
	return pg;
}

/*
 * Slot i about to be posted: its page (the one still there, one back from
 * the stack, or a fresh one), first word at zero or the guard pattern, no
 * dirty line; returns its bus address, or 0: the ordinary coherent buffer
 * for this post.
 */
dma_addr_t brcms_ac_rxhi_post(struct brcms_ac *ac, unsigned int i)
{
	struct brcms_ac_rxhi *h = &ac->rxhi;
	struct brcms_ac_rxhi_slot *s = &h->s[i];
	struct device *dev = ac->core->dma_dev;
	unsigned int off = 0, len = 0, n;
	bool fresh = false, back = false;
	struct page *pg;
	phys_addr_t phys;
	dma_addr_t pa;
	u64 t;
	u8 *va;

	if (h->closed) {
		if (s->pg)
			ac_rxhi_put(h, ac_rxhi_unslot(ac, i));
		return 0;
	}
	if (!s->pg) {
		pg = ac_rxhi_pool_take(h, &off, &len);
		if (pg) {
			back = true;
			h->recycled++;
		} else {
			pg = alloc_page(GFP_ATOMIC | __GFP_HIGHMEM | __GFP_NOWARN);
			if (!pg) {
				h->nomem++;
				return 0;
			}
			h->taken++;
			h->own++;
			if ((u64)page_to_phys(pg) < AC_RXHI_HIGH_PA) {
				h->refused++;
				ac_rxhi_put(h, pg);
				return 0;
			}
			fresh = true;
			h->fresh++;
		}
		pa = dma_map_page_attrs(dev, pg, 0, AC_RX_BUFSZ,
					DMA_BIDIRECTIONAL, DMA_ATTR_SKIP_CPU_SYNC);
		if (dma_mapping_error(dev, pa) || upper_32_bits(pa)) {
			if (!dma_mapping_error(dev, pa))
				dma_unmap_page_attrs(dev, pa, AC_RX_BUFSZ,
						     DMA_BIDIRECTIONAL,
						     DMA_ATTR_SKIP_CPU_SYNC);
			h->maperr++;
			ac_rxhi_put(h, pg);
			return 0;
		}
		h->mapped++;
		s->pg = pg;
		s->pa = pa;
		h->held++;
		phys = page_to_phys(pg);
		if ((u64)phys < h->pa_min)
			h->pa_min = phys;
		if ((u64)phys > h->pa_max)
			h->pa_max = phys;
	}
	s->guard = h->every && !(++h->posts % h->every);
	va = kmap_local_page(s->pg);
	if (s->guard) {
		if (!++h->cookie)
			h->cookie = 1;
		s->cookie = h->cookie;
		brcms_ac_probex_fill(va, s->cookie);
		h->guard_posted++;
	} else {
		put_unaligned_le32(0, va);	/* RxFrameSize goes there */
	}
	kunmap_local(va);

	t = ac_rxhi_t();
	if (fresh || s->guard) {
		/* the whole zone: lines of the last owner, or the pattern */
		n = ac_rxhi_clean(ac, s->pa, 0, AC_RX_BUFSZ);
		if (fresh)
			h->lines_fresh += n;
		else
			h->lines_zero += n;
	} else {
		if (back && h->clean && len)
			h->lines_lent += ac_rxhi_clean(ac, s->pa, off, len);
		h->lines_zero += ac_rxhi_clean(ac, s->pa, 0, 4);
	}
	if (t)
		h->clean_ns += ktime_get_ns() - t;
	return s->pa;
}

/*
 * RxFrameSize of the page of slot i, as ac_rx_take reads it: waited for
 * while it is zero (or the guard pattern), AC_RXHI_SPIN_US at most; once the
 * mode is closed, its line is invalidated before each read.
 */
unsigned int brcms_ac_rxhi_len(struct brcms_ac *ac, unsigned int i,
			       unsigned int *tries)
{
	struct brcms_ac_rxhi *h = &ac->rxhi;
	const struct brcms_ac_rxhi_slot *s = &h->s[i];
	struct device *dev = ac->core->dma_dev;
	unsigned int t, l;
	bool wait;
	u8 *va = kmap_local_page(s->pg);

	for (t = 0; ; t++) {
		if (h->closed)
			dma_sync_single_range_for_cpu(dev, s->pa, 0,
						      AC_PROBEX_LINE,
						      DMA_BIDIRECTIONAL);
		wait = s->guard ? brcms_ac_probex_first_word(va, s->cookie) :
		       !get_unaligned_le16(va);
		if (!wait || t >= AC_RXHI_SPIN_US)
			break;
		udelay(1);
		rmb();
	}
	l = wait ? 0 : get_unaligned_le16(va);
	kunmap_local(va);
	*tries = t;
	return l;
}

static void ac_rxhi_close(struct brcms_ac *ac, unsigned int i,
			  const struct brcms_ac_probex_res *r)
{
	struct brcms_ac_rxhi *h = &ac->rxhi;
	phys_addr_t phys = page_to_phys(h->s[i].pg);
	static const char *const cls[AC_PROBEX_NCLS] = {
		"right (CRC)", "right (no line at the pattern)",
		"pattern intact", "wrong content", "other", "FCS error",
	};

	if (h->bad_logged++ < AC_RXHI_BAD_LOG)
		ac_err(ac, "J9-39-H: GUARD: slot %u, phys %pa: %s, RxFrameSize %u%s; %u lines of 32 at the pattern (bytes %d to %d), %u in the frame; CRC %08x FCS %08x (%s)%s\n",
		       i, &phys, cls[r->cls], r->len,
		       r->amsdu ? ", A-MSDU piece" : r->dec ? ", decrypted by the core" : "",
		       r->npat, r->first < 0 ? -1 : r->first * AC_PROBEX_LINE,
		       r->last < 0 ? -1 : (r->last + 1) * AC_PROBEX_LINE - 1,
		       (unsigned int)hweight64(r->pat_frame), r->crc, r->fcs,
		       r->crc_used ? "used" : "not used",
		       h->closed ? "" : ": RECEPTION INTO HIGH MEMORY CLOSED FOR THIS SESSION, back to the coherent ring");
	h->closed = true;
}

/*
 * The page of slot i after the guard closed the mode: the frame is read
 * after an invalidation (the buffer was given clean), copied out, and the
 * page is given back.
 */
static void ac_rxhi_closed_frame(struct brcms_ac *ac, unsigned int i,
				 unsigned int len, bool giant)
{
	struct brcms_ac_rxhi *h = &ac->rxhi;
	struct brcms_ac_rxhi_slot *s = &h->s[i];
	u8 *va;

	dma_sync_single_for_cpu(ac->core->dma_dev, s->pa, AC_RX_BUFSZ,
				DMA_BIDIRECTIONAL);
	va = kmap_local_page(s->pg);
	if (ac->hw_up) {
		h->after_close++;
		if (len && len == get_unaligned_le16(va))
			brcms_ac_rx_deliver(ac, va, len);
		else if (ac->amsdu)
			brcms_ac_amsdu_zero(ac);
	}
	kunmap_local(va);
	ac_rxhi_put(h, ac_rxhi_unslot(ac, i));
}

/*
 * A data frame handed over with its body left in the page: va the mapped
 * page, len its RxFrameSize, checked by the caller. The slot gives its page
 * to the skb; the pool keeps a reference.
 */
static void ac_rxhi_frag(struct brcms_ac *ac, unsigned int i, u8 *va,
			 unsigned int len, unsigned int pad, unsigned int hl)
{
	struct brcms_ac_rxhi *h = &ac->rxhi;
	u8 hb[AC_RX_HWOFF + 2 + AC_PLCP];
	unsigned int foff = AC_RX_HWOFF + pad + AC_PLCP;
	unsigned int flen = len - pad - AC_PLCP - 4, pull;
	struct brcms_ac_rxhi_rec *r;
	struct sk_buff *skb;
	struct page *pg;

	pull = min(flen, hl + AC_RXHI_PULL);
	skb = dev_alloc_skb(pull);
	if (!skb) {
		ac->st.rx_drop++;
		kunmap_local(va);
		return;
	}
	skb_put_data(skb, va + foff, pull);
	memcpy(hb, va, AC_RX_HWOFF + pad + AC_PLCP);
	kunmap_local(va);

	pg = ac_rxhi_unslot(ac, i);
	/* the reference of the slot goes to the skb; one more for the pool */
	if (h->pn < AC_RXHI_POOL) {
		get_page(pg);
		r = &h->pool[(h->ph + h->pn) % AC_RXHI_POOL];
		r->pg = pg;
		r->off = foff + pull;
		r->len = flen - pull;
		h->pn++;
	} else {
		h->own--;		/* the page is the stack's alone */
	}
	h->given++;
	h->frag++;
	skb_add_rx_frag(skb, 0, pg, foff + pull, flen - pull, PAGE_SIZE);
	brcms_ac_rx_up(ac, hb, hb + AC_RX_HWOFF + pad, skb, false);
}

/*
 * The page of slot i out of the ring (ac_rx_take gave len, 0 for a buffer
 * without a frame to decode; giant). The frame is judged if the slot had the
 * guard pattern, then handed over: body as a fragment when it may, else
 * copied out as today, the page staying on the ring.
 */
void brcms_ac_rxhi_frame(struct brcms_ac *ac, unsigned int i,
			 unsigned int len, bool giant)
{
	struct brcms_ac_rxhi *h = &ac->rxhi;
	struct brcms_ac_rxhi_slot *s = &h->s[i];
	struct brcms_ac_probex_res r;
	u16 prs0, rs1, rs2, chan, fc;
	unsigned int pad, flen, hl;
	u8 *va, *fr;

	if (h->closed) {
		ac_rxhi_closed_frame(ac, i, len, giant);
		return;
	}
	va = kmap_local_page(s->pg);
	if (s->guard) {
		s->guard = false;	/* the pattern is used up */
		if (!len) {
			h->guard_skip++;
		} else {
			brcms_ac_probex_judge(va, s->cookie, &r);
			if (r.cls == AC_PROBEX_INTACT || r.cls == AC_PROBEX_WRONG) {
				h->guard_bad++;
				kunmap_local(va);
				ac_rxhi_close(ac, i, &r);
				/* dropped; an open A-MSDU is given up */
				if (ac->amsdu && ac->hw_up)
					brcms_ac_amsdu_zero(ac);
				ac_rxhi_put(h, ac_rxhi_unslot(ac, i));
				return;
			}
			if (r.len != len || !brcms_ac_probex_good(&r)) {
				h->guard_other++;
				goto drop;
			}
			h->guard_right++;
		}
	}
	if (!ac->hw_up) {
		h->down++;
		goto out;
	}
	if (!len) {			/* as ac_rx_amsdu_gap */
		h->gaps++;
		if (ac->amsdu) {
			if (giant)
				brcms_ac_amsdu_giant(ac, va, get_unaligned_le16(va));
			else
				brcms_ac_amsdu_zero(ac);
		}
		goto out;
	}
	prs0 = get_unaligned_le16(va + RXH_PRS0);
	rs1 = get_unaligned_le16(va + RXH_RS1);
	rs2 = get_unaligned_le16(va + RXH_RS2);
	chan = get_unaligned_le16(va + RXH_CHAN);
	pad = (rs1 & RXS_PBPRES) ? 2 : 0;
	/* anything the copy path drops or treats apart goes there */
	if (len < pad + AC_PLCP + 24 + 4 + AC_RXHI_COPYMAX || ac->monitor) {
		h->small++;
		goto copy;
	}
	if (rs2 & RXS2_AMSDU) {
		h->amsdu++;
		goto copy;
	}
	if ((prs0 & PRXS0_BAD) || (rs1 & RXS_FCSERR) ||
	    (chan & 0xff) != AC_CS_CHAN(ac->chanspec) ||
	    !!(chan & AC_CS_BAND_MASK) != !ac->band_2g) {
		h->other++;
		goto copy;
	}
	fr = va + AC_RX_HWOFF + pad + AC_PLCP;
	flen = len - pad - AC_PLCP - 4;
	fc = get_unaligned_le16(fr);
	if (!ieee80211_is_data(cpu_to_le16(fc))) {
		h->nodata++;
		goto copy;
	}
	hl = ieee80211_hdrlen(cpu_to_le16(fc));
	if (ieee80211_has_protected(cpu_to_le16(fc))) {
		/* decrypted by the core, MIC right: else mac80211 decrypts */
		if ((rs1 & (RXS_DECATMPT | RXS_DECERR)) != RXS_DECATMPT) {
			h->nodec++;
			goto copy;
		}
		hl += IEEE80211_CCMP_HDR_LEN;
	}
	if (flen < hl + AC_RXHI_PULL + 64) {
		h->small++;
		goto copy;
	}
	/* an unmarked buffer ends an open A-MSDU, as in ac_rx_deliver */
	if (ac->amsdu)
		brcms_ac_amsdu_other(ac, va, len);
	ac_rxhi_frag(ac, i, va, len, pad, hl);	/* unmaps va */
	return;
copy:
	h->copied++;
	brcms_ac_rx_deliver(ac, va, len);
	goto out;
drop:
	ac->st.rx_drop++;
	if (ac->amsdu && ac->hw_up)
		brcms_ac_amsdu_zero(ac);
out:
	kunmap_local(va);
}

/* ---------------------------------------------------------------------- */
/* Session, log and debugfs                                               */
/* ---------------------------------------------------------------------- */

/* Two lines, each under the length of a line of the kernel log */
static int ac_rxhi_fmt(struct brcms_ac *ac, char *b, size_t n)
{
	const struct brcms_ac_rxhi *h = &ac->rxhi;
	phys_addr_t lo = h->pa_min, hi = h->pa_max;
	u32 posts = h->frag + h->copied + h->gaps + h->down;
	int k;

	k = scnprintf(b, n,
		      "J9-39-H: reception into high memory %s%s (guard one in %u, clean of the lent range %u): frames with the body as a fragment %u, copied %u (short or monitor %u, A-MSDU pieces %u, not data %u, left to mac80211 to decrypt %u, PLCP/FCS/channel %u), after the close %u, radio down %u, empty or giant %u; guard: posted %u, right %u, WRONG %u, other %u, without a frame %u\n",
		      h->on ? "on" : "off", h->closed ? ", CLOSED BY THE GUARD" : "",
		      h->every, h->clean, h->frag, h->copied, h->small, h->amsdu,
		      h->nodata, h->nodec, h->other, h->after_close, h->down,
		      h->gaps, h->guard_posted, h->guard_right, h->guard_bad,
		      h->guard_other, h->guard_skip);
	k += scnprintf(b + k, n - k,
		       "J9-39-H: pages fresh %u, back from the stack %u, head still lent %u, let go %u, refused (low) %u, none %u, mapping failed %u; lines cleaned: fresh pages %u, lent ranges %u, first line and guard %u (%llu ns in the cleans, %llu ns per buffer taken); pages taken %u, references dropped %u, lent %u, held %u (ring %u, pool %u), mappings %u, undone %u; phys %pa to %pa\n",
		       h->fresh, h->recycled, h->busy, h->evicted, h->refused,
		       h->nomem, h->maperr, h->lines_fresh, h->lines_lent,
		       h->lines_zero, h->clean_ns,
		       posts ? div_u64(h->clean_ns, posts) : 0, h->taken,
		       h->released, h->given, h->own, h->held, h->pn, h->mapped,
		       h->unmapped, h->fresh ? &lo : &hi, &hi);
	return k;
}

/* Short part of the J9-P5 line */
int brcms_ac_rxhi_p5(struct brcms_ac *ac, char *b, size_t n)
{
	const struct brcms_ac_rxhi *h = &ac->rxhi;

	if (!h->on)
		return scnprintf(b, n, "high memory off");
	return scnprintf(b, n, "high memory%s: %u fragments, %u copied, %llu ns in the cleans",
			 h->closed ? " (closed)" : "", h->frag, h->copied,
			 h->clean_ns);
}

/*
 * Start of the radio (ring empty, before it is filled): settings read,
 * counters cleared. Stop (receive DMA stopped): every page given back, then
 * the J9-39-H line.
 */
void brcms_ac_rxhi_mode(struct brcms_ac *ac, bool start)
{
	struct brcms_ac_rxhi *h = &ac->rxhi;
	char *b;

	brcms_ac_rxhi_flush(ac);
	if (!start) {
		b = h->on ? kmalloc(AC_RXHI_LINE, GFP_KERNEL) : NULL;
		if (b) {
			char *l2;

			ac_rxhi_fmt(ac, b, AC_RXHI_LINE);
			l2 = strchr(b, '\n');
			if (l2 && l2[1]) {
				*l2++ = 0;
				ac_info(ac, "%s\n", b);
				ac_info(ac, "%s", l2);
			} else {
				ac_info(ac, "%s", b);
			}
			kfree(b);
		}
		h->on = false;
		h->closed = false;
		return;
	}
	h->on = READ_ONCE(ac_rx_hi) != 0;
	h->closed = false;
	h->clean = min_t(uint, READ_ONCE(ac_rx_hi_clean), 1);
	h->every = READ_ONCE(ac_rx_hi_check) ?
		   clamp_t(uint, READ_ONCE(ac_rx_hi_check_every), 2, 65535) : 0;
	h->posts = 0;
	h->bad_logged = 0;
	h->frag = h->copied = h->small = h->nodata = h->amsdu = h->nodec = 0;
	h->other = h->after_close = h->down = h->gaps = 0;
	h->fresh = h->recycled = h->busy = h->evicted = h->refused = 0;
	h->nomem = h->maperr = 0;
	h->taken = h->released = h->given = 0;
	h->mapped = h->unmapped = 0;
	h->lines_fresh = h->lines_lent = h->lines_zero = 0;
	h->guard_posted = h->guard_right = h->guard_bad = 0;
	h->guard_other = h->guard_skip = 0;
	h->clean_ns = 0;
	h->pa_min = ~0ull;
	h->pa_max = 0;
	if (h->on)
		ac_info(ac, "J9-39-H: reception into pages of high memory on: guard %s (one post in %u), clean of the range lent to the stack %s, pool of %u pages, bodies of data frames over %u bytes as fragments\n",
			h->every ? "on" : "OFF", h->every,
			h->clean ? "on" : "OFF (first line only)", AC_RXHI_POOL,
			AC_RXHI_COPYMAX);
}

static int ac_rxhi_show(struct seq_file *sf, void *unused)
{
	struct brcms_ac *ac = sf->private;
	char *b = kmalloc(AC_RXHI_LINE, GFP_KERNEL);

	if (!b)
		return -ENOMEM;
	ac_rxhi_fmt(ac, b, AC_RXHI_LINE);
	seq_puts(sf, b);
	kfree(b);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_rxhi);

void brcms_ac_rxhi_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	debugfs_create_file("rxhi", 0400, dir, ac, &ac_rxhi_fops);
}
