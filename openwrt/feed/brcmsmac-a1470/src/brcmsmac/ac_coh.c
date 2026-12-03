// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: cache helpers, and the coherent path for a kernel whose
 * whole memory is at the native address of the RAM.
 *
 * Ground (tried on the A1470, 24-25/11/2026): what the
 * core writes into memory at or above 0x80000000 is seen by the CPU without
 * any cache operation, and what the CPU writes there is read by the core
 * without a clean; not so at the alias at 0. The only fault seen in 7.2
 * million buffers: a line left dirty by the CPU written back over the data
 * of the core (10 buffers out of 3.6 million, none with clean lines). The
 * driver of origin works so: ordinary buffers of the system, no copy of the
 * body, no cache operation per frame (clean-room spec 39 §3.1, §3.2).
 *
 * With ac_dma_coh (read at each start of the radio; 0, the default, keeps
 * the current paths untouched), on a kernel without memory below 0x80000000
 * (refused otherwise, with a log line):
 *
 *  - bit 0, reception: each slot of the ring holds an skb of the system (as
 *    ac_rx_zc = 2), its data at a line boundary, mapped with
 *    DMA_ATTR_SKIP_CPU_SYNC; the CPU reads it with no invalidation. A frame
 *    goes up to mac80211 as the skb of its slot, without a copy; copied as
 *    today, the skb staying on the ring: frames shorter than
 *    AC_COHX_COPYMAX, A-MSDU pieces (ac_amsdu.c, copy path), the monitor
 *    mode. Frames dropped by the checks of clean-room spec 11 leave the skb there too.
 *  - bit 1, transmission: the frame is mapped with DMA_ATTR_SKIP_CPU_SYNC on
 *    a single descriptor; the transmit header of the microcode, the PLCP,
 *    the 802.11 header and the CCMP header are cleaned as before (L1 and
 *    L2), on their own lines only; the body is not cleaned.
 *
 * Rule of the dirty lines: the core never gets a receive buffer with a line
 * that may be dirty (ac_dma_coh_clean: 0 nothing, to measure; 1 clean of
 * the L1 alone, the aim if the probe mode 8 is right; 2 clean of the L1 and
 * of the L2). Sources of dirty lines, and what is cleaned:
 *  - a fresh skb of the allocator: its last owner (another skb, the stack
 *    rewriting the headers of a frame that went up, a memmove of mac80211)
 *    may have left any line of it dirty: the 2048 bytes the core may write
 *    are cleaned, 64 lines;
 *  - the first word set to zero at each post (RxFrameSize goes there): its
 *    line;
 *  - headers rewritten by the stack: they are in skbs that went up; those
 *    never come back to the ring (no pool), their memory comes back through
 *    the allocator as a fresh skb, cleaned whole;
 *  - the pattern of the guard: the 2048 bytes, cleaned (at least the L1);
 *  - reads of the CPU leave clean lines (probe modes 5 and 6, J9 pass 11).
 * The zone starts at a 64-byte boundary and the allocation keeps 64 bytes of
 * slack at its end: no line of it is shared with the headroom, with the
 * skb_shared_info of the skb or with another object.
 *
 * Guard of content (ac_dma_coh_check, default on): one post in
 * ac_dma_coh_check_every gets the pattern of the probe of pass 10, cleaned,
 * and its frame is judged as there. One wrong frame closes the coherent
 * reception for the session: alert line, the frames of the slots posted
 * under the coherent rules are dropped, every next post gets the buffer of
 * the coherent ring (the copy of today, no cache operation, right whatever
 * the coherence).
 *
 * Counters in the debugfs file a1470/coh, J9-39-C lines at the stop, a
 * segment of the J9-P5 line; every skb is given back at the stop, at a warm
 * restart and at a change of mode (held 0, mappings made = undone).
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-map-ops.h>
#include <linux/dma-mapping.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/slab.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>
#include <asm/barrier.h>
#include <asm/outercache.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static uint ac_dma_coh;
module_param(ac_dma_coh, uint, 0644);
MODULE_PARM_DESC(ac_dma_coh,
		 "AC cores: coherent path, for a kernel without memory below 0x80000000, read at each start of the radio: 0 = off (default), bit 0 = reception into skbs of the system without a cache operation nor a copy of the body, bit 1 = transmission without a clean of the body");

static uint ac_dma_coh_clean = 1;
module_param(ac_dma_coh_clean, uint, 0644);
MODULE_PARM_DESC(ac_dma_coh_clean,
		 "AC cores: coherent reception, lines that may be dirty before a buffer goes to the core: 0 = nothing (to measure), 1 = clean of the L1 cache alone (default), 2 = clean of the L1 and of the L2");

static bool ac_dma_coh_check = true;
module_param(ac_dma_coh_check, bool, 0644);
MODULE_PARM_DESC(ac_dma_coh_check,
		 "AC cores: coherent reception, guard of content: one post in ac_dma_coh_check_every gets a clean pattern and its frame is judged; one wrong frame closes the coherent reception for the session (default on)");

static uint ac_dma_coh_check_every = 64;
module_param(ac_dma_coh_check_every, uint, 0644);
MODULE_PARM_DESC(ac_dma_coh_check_every,
		 "AC cores: guard of ac_dma_coh: one post in this many (2 to 65535, default 64)");

#define AC_COH_NATIVE_PA	0x80000000ull
#define AC_COH_ALIGN		64	/* L1_CACHE_BYTES; lines of 32 inside */
#define AC_COH_SPIN_US		200	/* as the wait on RxFrameSize */
#define AC_COH_BAD_LOG		4
#define AC_COH_TEXT		1536

/* ---------------------------------------------------------------------- */
/* Cache helpers                                                          */
/* ---------------------------------------------------------------------- */

static unsigned int ac_dline;

/* Smallest line of the data caches, from the cache type register */
unsigned int brcms_ac_dcache_line(void)
{
	unsigned int l = READ_ONCE(ac_dline);
#ifdef CONFIG_ARM
	u32 ctr;

	if (l)
		return l;
	asm volatile("mrc p15, 0, %0, c0, c0, 1" : "=r" (ctr));
	l = 4U << ((ctr >> 16) & 0xf);		/* DminLine, in words */
#else
	if (l)
		return l;
	l = 32;
#endif
	WRITE_ONCE(ac_dline, l);
	return l;
}

/*
 * Cache maintenance by address reaches the other core: bit 0 (FW) of the
 * auxiliary control register of the Cortex-A9, set by Linux for the MPCore
 * (__v7_ca9mp_setup, arch/arm/mm/proc-v7.S). True on one core.
 */
bool brcms_ac_maint_broadcast(u32 *actlr)
{
	u32 v = 0;

#if defined(CONFIG_ARM) && defined(CONFIG_SMP)
	asm volatile("mrc p15, 0, %0, c1, c0, 1" : "=r" (v));
#endif
	*actlr = v;
	return num_possible_cpus() < 2 || (v & 1);
}

/* The DMA API does no cache operation for the device (dma-coherent) */
bool brcms_ac_dma_coherent(struct brcms_ac *ac)
{
	return dev_is_dma_coherent(ac->core->dma_dev);
}

/*
 * Lines holding [va, va + len) cleaned from the L1 data cache (clean by
 * address to the point of coherency, DCCMVAC, as v7_dma_clean_range), then
 * a barrier; no operation of the outer L2 controller. Returns the lines.
 */
unsigned int brcms_ac_l1_clean(const void *va, unsigned int len)
{
	unsigned long line = brcms_ac_dcache_line();
	unsigned long a = (unsigned long)va & ~(line - 1);
	unsigned long e = (unsigned long)va + len;
	unsigned int n = 0;

	if (!len)
		return 0;
#ifdef CONFIG_ARM
	/* erratum 764369 of the Cortex-A9 MPCore: a barrier first */
	if (IS_ENABLED(CONFIG_ARM_ERRATA_764369))
		dsb(sy);
	for (; a < e; a += line, n++)
		asm volatile("mcr p15, 0, %0, c7, c10, 1" : : "r" (a) : "memory");
	dsb(st);
#else
	n = (e - a + line - 1) / line;
#endif
	return n;
}

/*
 * The same, then the outer L2 controller (as the clean of the DMA API for a
 * device that is not coherent). va is in the linear mapping.
 */
unsigned int brcms_ac_full_clean(const void *va, unsigned int len)
{
	unsigned int n = brcms_ac_l1_clean(va, len);
	phys_addr_t pa = virt_to_phys(va);

	if (n)
		outer_clean_range(pa, pa + len);
	return n;
}

/* how: 0 nothing, 1 L1, 2 L1 and L2 */
static unsigned int ac_coh_clean(const void *va, unsigned int len,
				 unsigned int how)
{
	if (how >= 2)
		return brcms_ac_full_clean(va, len);
	if (how == 1)
		return brcms_ac_l1_clean(va, len);
	return 0;
}

/* ---------------------------------------------------------------------- */
/* Reception                                                              */
/* ---------------------------------------------------------------------- */

static inline u64 ac_coh_t(void)
{
	return brcms_ac_rx_prof() ? ktime_get_ns() : 0;
}

/* The skb of slot i leaves the coherent rules (taken, dropped, flushed) */
void brcms_ac_coh_unslot(struct brcms_ac *ac, unsigned int i)
{
	struct brcms_ac_coh *c = &ac->coh;

	if (!c->slot[i])
		return;
	c->slot[i] = false;
	c->held--;
	c->unmapped++;
	if (c->guard[i]) {
		c->guard[i] = false;
		c->gheld--;
	}
}

static void ac_coh_close(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_coh *c = &ac->coh;

	if (c->closed)
		return;
	c->closed = true;
	c->rx = false;
	ac->rx_zc = 0;		/* next posts: the buffers of the coherent ring */
	ac_err(ac, "J9-39-C: GUARD: %s: COHERENT RECEPTION CLOSED FOR THIS SESSION, back to the copy from the coherent ring\n",
	       why);
}

/*
 * Slot i about to be posted under the coherent rules: the skb still there
 * (frame copied or dropped) or a fresh one, first word at zero or the guard
 * pattern, no line that may be dirty (ac_dma_coh_clean). Returns false when
 * the coherent reception is (or just got) closed: the caller posts an
 * ordinary buffer; true with *ppa the bus address, 0 when no skb (the fill
 * stops, as with ac_rx_zc = 2).
 */
bool brcms_ac_coh_post(struct brcms_ac *ac, unsigned int i, dma_addr_t *ppa)
{
	struct brcms_ac_coh *c = &ac->coh;
	struct device *dev = ac->core->dma_dev;
	struct sk_buff *skb = ac->rx_skb[i];
	bool fresh = false;
	phys_addr_t phys;
	unsigned int hr;
	dma_addr_t pa;
	u64 t;

	if (!c->rx || (skb && !c->slot[i]))
		return false;
	if (!skb) {
		skb = netdev_alloc_skb(NULL, AC_RX_BUFSZ + AC_COH_ALIGN);
		if (!skb) {
			c->nomem++;
			ac->rxp.nomem++;
			*ppa = 0;
			return true;
		}
		/* the zone at a line boundary: no line shared with the head */
		hr = PTR_ALIGN(skb->data, AC_COH_ALIGN) - skb->data;
		skb_reserve(skb, hr);
		phys = virt_to_phys(skb->data);
		if ((u64)phys < AC_COH_NATIVE_PA) {
			c->low++;
			dev_kfree_skb_any(skb);
			ac_coh_close(ac, "a receive buffer below 0x80000000");
			return false;
		}
		pa = dma_map_single_attrs(dev, skb->data, AC_RX_BUFSZ,
					  DMA_BIDIRECTIONAL,
					  DMA_ATTR_SKIP_CPU_SYNC);
		if (dma_mapping_error(dev, pa) || upper_32_bits(pa)) {
			if (!dma_mapping_error(dev, pa))
				dma_unmap_single_attrs(dev, pa, AC_RX_BUFSZ,
						       DMA_BIDIRECTIONAL,
						       DMA_ATTR_SKIP_CPU_SYNC);
			c->maperr++;
			ac->rxp.nomem++;
			dev_kfree_skb_any(skb);
			*ppa = 0;
			return true;
		}
		c->mapped++;
		ac->rx_skb[i] = skb;
		ac->rx_skb_pa[i] = pa;
		c->slot[i] = true;
		c->held++;
		fresh = true;
		c->fresh++;
		hr = skb_headroom(skb);
		if (hr < c->headroom_min)
			c->headroom_min = hr;
		if (hr > c->headroom_max)
			c->headroom_max = hr;
		if ((u64)phys < c->pa_min)
			c->pa_min = phys;
		if ((u64)phys > c->pa_max)
			c->pa_max = phys;
	} else {
		c->recycled++;
		ac->rxp.recycled++;
	}

	t = ac_coh_t();
	if (brcms_ac_cohx_guard(++c->posts, c->every)) {
		if (!++c->cookie)
			c->cookie = 1;
		c->gcookie[i] = c->cookie;
		if (!c->guard[i]) {
			c->guard[i] = true;
			c->gheld++;
		}
		brcms_ac_probex_fill(skb->data, c->cookie);
		/* the pattern clean: at least out of the L1 */
		c->lines_guard += ac_coh_clean(skb->data, AC_RX_BUFSZ,
					       max_t(unsigned int, c->clean, 1));
		c->g_posted++;
	} else {
		/* a guard slot passed over (continuation of a giant) */
		if (c->guard[i]) {
			c->guard[i] = false;
			c->gheld--;
		}
		put_unaligned_le32(0, skb->data);	/* RxFrameSize goes there */
		if (fresh)
			c->lines_fresh += ac_coh_clean(skb->data, AC_RX_BUFSZ,
						       c->clean);
		else
			c->lines_zero += ac_coh_clean(skb->data, 4, c->clean);
	}
	if (t)
		c->clean_ns += ktime_get_ns() - t;
	*ppa = ac->rx_skb_pa[i];
	return true;
}

/*
 * RxFrameSize of a guard slot, as ac_rx_take reads it: waited for while the
 * first word is still the pattern, AC_COH_SPIN_US at most, with no cache
 * operation.
 */
unsigned int brcms_ac_coh_len(struct brcms_ac *ac, unsigned int i,
			      unsigned int *tries)
{
	const u8 *va = ac->rx_skb[i]->data;
	u16 cookie = ac->coh.gcookie[i];
	unsigned int t;

	for (t = 0; brcms_ac_probex_first_word(va, cookie) &&
	     t < AC_COH_SPIN_US; t++) {
		udelay(1);
		rmb();
	}
	*tries = t;
	return brcms_ac_probex_first_word(va, cookie) ? 0 :
	       get_unaligned_le16(va);
}

static void ac_coh_log_bad(struct brcms_ac *ac, unsigned int i,
			   const struct brcms_ac_probex_res *r)
{
	struct brcms_ac_coh *c = &ac->coh;
	phys_addr_t phys = virt_to_phys(ac->rx_skb[i]->data);
	static const char *const cls[AC_PROBEX_NCLS] = {
		"right (CRC)", "right (no line at the pattern)",
		"pattern intact", "wrong content", "other", "FCS error",
	};

	if (c->bad_logged++ >= AC_COH_BAD_LOG)
		return;
	ac_err(ac, "J9-39-C: GUARD: slot %u, phys %pa: %s, RxFrameSize %u%s; %u lines of 32 at the pattern (bytes %d to %d), %u in the frame; CRC %08x FCS %08x (%s); dirty lines %u\n",
	       i, &phys, cls[r->cls], r->len,
	       r->amsdu ? ", A-MSDU piece" : r->dec ? ", decrypted by the core" : "",
	       r->npat, r->first < 0 ? -1 : r->first * AC_PROBEX_LINE,
	       r->last < 0 ? -1 : (r->last + 1) * AC_PROBEX_LINE - 1,
	       (unsigned int)hweight64(r->pat_frame), r->crc, r->fcs,
	       r->crc_used ? "used" : "not used", c->clean);
}

/*
 * A buffer of slot i out of the ring, before the ordinary handling (len its
 * RxFrameSize, 0 for a buffer without a frame to decode; giant). Returns
 * true when the frame is done with here (dropped: guard, or posted before
 * the close), false to go on as usual.
 */
bool brcms_ac_coh_frame(struct brcms_ac *ac, unsigned int i, unsigned int len,
			bool giant)
{
	struct brcms_ac_coh *c = &ac->coh;
	struct brcms_ac_probex_res r;
	u8 *va;

	if (!c->slot[i])
		return false;
	if (c->closed) {
		/* posted under the coherent rules before the close: dropped */
		c->after_close++;
		ac->st.rx_drop++;
		if (ac->amsdu && ac->hw_up)
			brcms_ac_amsdu_zero(ac);
		return true;
	}
	if (!c->guard[i])
		return false;
	c->guard[i] = false;		/* the pattern is used up */
	c->gheld--;
	if (!len) {
		c->g_skip++;
		return false;
	}
	va = ac->rx_skb[i]->data;
	brcms_ac_probex_judge(va, c->gcookie[i], &r);
	if (r.cls == AC_PROBEX_INTACT || r.cls == AC_PROBEX_WRONG) {
		c->g_bad++;
		ac_coh_log_bad(ac, i, &r);
		ac_coh_close(ac, "a wrong frame");
		goto drop;
	}
	if (r.len != len || !brcms_ac_probex_good(&r)) {
		c->g_other++;
		goto drop;
	}
	c->g_right++;
	return false;
drop:
	ac->st.rx_drop++;
	if (ac->amsdu && ac->hw_up) {
		if (giant)
			brcms_ac_amsdu_giant(ac, va, len);
		else
			brcms_ac_amsdu_zero(ac);
	}
	return true;
}

/* ---------------------------------------------------------------------- */
/* Transmission                                                           */
/* ---------------------------------------------------------------------- */

/*
 * A frame of brcms_ac_xmit (linear, its last write done): mapped without a
 * clean of the body; [0, hlen) (microcode header, PLCP, 802.11 and CCMP
 * headers) cleaned to the memory as before, L1 and L2, its lines only.
 * Returns false when the frame is left to the usual mapping (data below
 * 0x80000000); true with *ppa the mapping, which the caller checks.
 */
bool brcms_ac_coh_tx_map(struct brcms_ac *ac, struct sk_buff *skb,
			 unsigned int hlen, dma_addr_t *ppa)
{
	struct brcms_ac_coh *c = &ac->coh;
	struct device *dev = ac->core->dma_dev;
	phys_addr_t phys = virt_to_phys(skb->data);
	dma_addr_t pa;
	u64 t;

	if ((u64)phys < AC_COH_NATIVE_PA) {
		c->tx_low++;
		return false;
	}
	pa = dma_map_single_attrs(dev, skb->data, skb->len, DMA_TO_DEVICE,
				  DMA_ATTR_SKIP_CPU_SYNC);
	*ppa = pa;
	if (dma_mapping_error(dev, pa))
		return true;
	t = ac_coh_t();
	c->tx_lines += brcms_ac_full_clean(skb->data, min(hlen, skb->len));
	if (t)
		c->tx_ns += ktime_get_ns() - t;
	c->tx_frames++;
	return true;
}

/* ---------------------------------------------------------------------- */
/* Session, log and debugfs                                               */
/* ---------------------------------------------------------------------- */

static const char *const ac_coh_clean_name[3] = {
	"none (measure)", "L1 alone", "L1 and L2",
};

static int ac_coh_fmt(struct brcms_ac *ac, char *b, size_t n)
{
	const struct brcms_ac_coh *c = &ac->coh;
	phys_addr_t lo = c->pa_min, hi = c->pa_max;
	u32 posts = c->fresh + c->recycled;
	int k;

	k = scnprintf(b, n,
		      "J9-39-C: coherent reception %s%s (dirty lines: %s; guard one in %u): frames up without a copy %u; copied: short %u, A-MSDU pieces %u, monitor %u; dropped after the close %u; buffers fresh %u, reposted %u, none %u, mapping failed %u, below 0x80000000 %u; lines cleaned: fresh %u, first line %u, guard %u (%llu ns, %llu ns per post); guard: posted %u, right %u, WRONG %u, other %u, without a frame %u; mappings %u, undone %u, held %u; headroom %u to %u; phys %pa to %pa\n",
		      c->on ? "on" : "off", c->closed ? ", CLOSED BY THE GUARD" : "",
		      ac_coh_clean_name[min_t(u8, c->clean, 2)], c->every,
		      c->route[AC_COHX_UP], c->route[AC_COHX_SHORT],
		      c->route[AC_COHX_AMSDU], c->route[AC_COHX_MONITOR],
		      c->after_close, c->fresh, c->recycled, c->nomem, c->maperr,
		      c->low, c->lines_fresh, c->lines_zero, c->lines_guard,
		      c->clean_ns, posts ? div_u64(c->clean_ns, posts) : 0,
		      c->g_posted, c->g_right, c->g_bad, c->g_other, c->g_skip,
		      c->mapped, c->unmapped, c->held,
		      c->fresh ? c->headroom_min : 0, c->headroom_max,
		      c->fresh ? &lo : &hi, &hi);
	k += scnprintf(b + k, n - k,
		       "J9-39-C: coherent transmission %s: frames with the body not cleaned %u (header lines cleaned %u, %llu ns, %llu ns per frame); mapped as before %u, of which below 0x80000000 %u\n",
		       c->tx ? "on" : "off", c->tx_frames, c->tx_lines, c->tx_ns,
		       c->tx_frames ? div_u64(c->tx_ns, c->tx_frames) : 0,
		       c->tx_kept, c->tx_low);
	return k;
}

/* Short part of the J9-P5 line */
int brcms_ac_coh_p5(struct brcms_ac *ac, char *b, size_t n)
{
	const struct brcms_ac_coh *c = &ac->coh;

	if (!c->on && !c->tx)
		return scnprintf(b, n, "coherent off");
	return scnprintf(b, n, "coherent%s: %u up, %u copied, %u fresh, %llu ns in the cleans; TX %u, %llu ns",
			 c->closed ? " (closed)" : "", c->route[AC_COHX_UP],
			 c->route[AC_COHX_SHORT] + c->route[AC_COHX_AMSDU] +
			 c->route[AC_COHX_MONITOR], c->fresh, c->clean_ns,
			 c->tx_frames, c->tx_ns);
}

static void ac_coh_reset(struct brcms_ac_coh *c)
{
	c->on = c->rx = c->tx = c->closed = false;
	c->posts = 0;
	c->bad_logged = 0;
	c->fresh = c->recycled = c->nomem = c->maperr = c->low = 0;
	memset(c->route, 0, sizeof(c->route));
	c->after_close = 0;
	c->mapped = c->unmapped = 0;
	c->lines_fresh = c->lines_zero = c->lines_guard = 0;
	c->clean_ns = 0;
	c->headroom_min = ~0u;
	c->headroom_max = 0;
	c->g_posted = c->g_right = c->g_bad = c->g_other = c->g_skip = 0;
	c->tx_frames = c->tx_lines = c->tx_low = c->tx_kept = 0;
	c->tx_ns = 0;
	c->pa_min = ~0ull;
	c->pa_max = 0;
}

/*
 * Start of the radio (ring empty, before it is filled; after ac_rx_hi is
 * read): settings read, checks, counters cleared; reception sets ac_rx_zc to
 * 2. Stop (receive DMA stopped, skbs of the ring freed): the J9-39-C lines.
 */
void brcms_ac_coh_mode(struct brcms_ac *ac, bool start)
{
	struct brcms_ac_coh *c = &ac->coh;
	unsigned int want;
	u32 actlr;
	char *b;

	if (!start) {
		b = (c->on || c->tx) ? kmalloc(AC_COH_TEXT, GFP_KERNEL) : NULL;
		if (b) {
			char *l2;

			ac_coh_fmt(ac, b, AC_COH_TEXT);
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
		if (c->held)
			ac_err(ac, "J9-39-C: %u skbs still held at the stop\n",
			       c->held);
		c->on = c->rx = c->tx = c->closed = false;
		return;
	}
	ac_coh_reset(c);
	want = READ_ONCE(ac_dma_coh) & 3;
	if (!want)
		return;
	c->clean = min_t(uint, READ_ONCE(ac_dma_coh_clean), 2);
	c->every = READ_ONCE(ac_dma_coh_check) ?
		   clamp_t(uint, READ_ONCE(ac_dma_coh_check_every), 2, 65535) : 0;
	if (brcms_ac_low_memory()) {
		ac_info(ac, "J9-39-C: coherent path not started: memory below 0x80000000 (PHYS_OFFSET %pa), current paths kept\n",
			&(phys_addr_t){ PHYS_OFFSET });
		return;
	}
	if (!brcms_ac_maint_broadcast(&actlr)) {
		ac_warn(ac, "J9-39-C: coherent path not started: cache maintenance by address not broadcast to the other core (auxiliary control %08x)\n",
			actlr);
		return;
	}
	if (want & 1) {
		if (ac->rxhi.on) {
			ac_warn(ac, "J9-39-C: coherent reception not started: ac_rx_hi is on\n");
		} else {
			c->on = c->rx = true;
			ac->rx_zc = 2;
		}
	}
	c->tx = want & 2;
	ac_info(ac, "J9-39-C: coherent path on: reception %s, transmission %s; dirty lines: %s; guard %s (one post in %u); headroom NET_SKB_PAD %u bytes before the receive header, %u or %u before the 802.11 header; D-cache line %u, auxiliary control %08x, DMA API: device %s\n",
		c->rx ? "on" : "off", c->tx ? "on" : "off",
		ac_coh_clean_name[c->clean], c->every ? "on" : "OFF", c->every,
		(unsigned int)NET_SKB_PAD,
		(unsigned int)NET_SKB_PAD + AC_RX_HWOFF + 6,
		(unsigned int)NET_SKB_PAD + AC_RX_HWOFF + 8,
		brcms_ac_dcache_line(), actlr,
		brcms_ac_dma_coherent(ac) ? "coherent" : "not coherent");
}

static int ac_coh_show(struct seq_file *sf, void *unused)
{
	struct brcms_ac *ac = sf->private;
	char *b = kmalloc(AC_COH_TEXT, GFP_KERNEL);

	if (!b)
		return -ENOMEM;
	ac_coh_fmt(ac, b, AC_COH_TEXT);
	seq_puts(sf, b);
	kfree(b);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_coh);

void brcms_ac_coh_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	debugfs_create_file("coh", 0400, dir, ac, &ac_coh_fops);
}
