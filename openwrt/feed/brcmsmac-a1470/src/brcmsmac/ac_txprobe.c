// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: probe of the DMA coherence in transmission. A measure, not a new transmit path:
 * with ac_dma_txprobe = 0 nothing changes.
 *
 * Question: when the CPU has just written bytes into a page of high memory
 * and has not cleaned them to the memory, does the core that reads the page
 * to send it see those bytes, or what the memory held before?
 *
 * A probe frame is a data frame whose body (what follows the 802.11 header
 * and the CCMP header) is copied into a page of its own, put behind a second
 * descriptor (start of frame on the first, end of frame and interrupt on the
 * second: clean-room spec 39 §3.8 point 1, assertion 8). The transmit header of the
 * microcode, the PLCP and the 802.11 header stay in the skb, mapped and
 * cleaned as for any frame: nothing that drives the radio ever sits in a page
 * left unsynchronised. Before the body is copied, the page receives a
 * pattern that is brought to the memory (written, then cleaned by the
 * mapping); the body is then written through the cache:
 *
 *  1 witness: low memory, the body cleaned to the memory before the post
 *    (the mapping of today);
 *  2 high memory (physical address at or above 0x80000000), the body left
 *    dirty in the caches, no cache operation;
 *  3 low memory, the same as 2;
 *  4 the three in turn: by the ICMP sequence number (1 + seq % 3) when only
 *    ICMP echoes are probed, so that the lost replies of a ping tell their
 *    mode, else frame by frame.
 *
 * If the core reads the memory and not the caches, it sends the pattern. The
 * judge is at the far end (the FCS and the MIC are computed by the core over
 * what it read): the receiver drops the frame on a wrong IP, ICMP, TCP or UDP
 * checksum. Pages stay mapped and untouched until the status of the frame
 * (retries and aggregates read them again), and are freed then.
 *
 * Counters by mode in the debugfs file a1470/txprobe, J9-39-T lines at the
 * stop, the first probe frames logged with their ICMP sequence number.
 */

#include <linux/debugfs.h>
#include <linux/dma-mapping.h>
#include <linux/gfp.h>
#include <linux/highmem.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/bcma/bcma.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static uint ac_dma_txprobe;
module_param(ac_dma_txprobe, uint, 0644);
MODULE_PARM_DESC(ac_dma_txprobe,
		 "AC cores: probe of the TX DMA coherence, read at each start of the radio: 0 = off (default), 1 = witness (low memory, body cleaned), 2 = high memory, body left dirty, 3 = low memory, body left dirty, 4 = the three in turn");

static uint ac_dma_txprobe_every = 8;
module_param(ac_dma_txprobe_every, uint, 0644);
MODULE_PARM_DESC(ac_dma_txprobe_every,
		 "AC cores: one frame out of this many of those selected is probed (1 to 1000, default 8)");

static uint ac_dma_txprobe_sel;
module_param(ac_dma_txprobe_sel, uint, 0644);
MODULE_PARM_DESC(ac_dma_txprobe_sel,
		 "AC cores: frames the TX probe may take: 0 = data frames (default), 1 = ICMP and ICMPv6 echoes only");

#define AC_TXP_HIGH_PA	0x80000000ull
#define AC_TXP_LOG	16		/* probe frames logged per session */
#define AC_TXP_LINE	640

static const char *const ac_txp_mode_name[AC_PROBEX_ALL] = {
	"off", "witness", "high, body dirty", "low, body dirty",
};

/* Mapping undone, page freed; counters under the lock */
static void ac_txp_release(struct brcms_ac *ac,
			   const struct brcms_ac_txprobe_slot *ps)
{
	struct brcms_ac_txprobe_cnt *c = &ac->txprobe.c[ps->mode];

	/* to the device: the unmap does nothing to the caches */
	dma_unmap_page_attrs(ac->core->dma_dev, ps->pa, ps->zone,
			     DMA_TO_DEVICE, DMA_ATTR_SKIP_CPU_SYNC);
	__free_page(ps->pg);
	spin_lock_bh(&ac->txprobe.lock);
	c->unmapped++;
	c->returned++;
	spin_unlock_bh(&ac->txprobe.lock);
}

/*
 * A frame of brcms_ac_xmit, transmit header built (room bytes before the
 * 802.11 header), before the post. clear: the body is in the clear (not
 * protected, or protected with the key in the core, which encrypts what it
 * reads). Returns true with *ps filled: the body is in a page, mapped; the
 * caller posts the frame on two descriptors, or gives the page back.
 */
bool brcms_ac_txprobe_prep(struct brcms_ac *ac, struct sk_buff *skb,
			   unsigned int room, unsigned int hdrlen, bool clear,
			   struct brcms_ac_txprobe_slot *ps)
{
	struct brcms_ac_txprobe *t = &ac->txprobe;
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct device *dev = ac->core->dma_dev;
	u8 *fr = skb->data + room, *va;
	struct ieee80211_hdr *wh = (void *)fr;
	unsigned int flen = skb->len - room, base, split, blen, zone, mode;
	struct brcms_ac_txprobe_cnt *c;
	bool amsdu = false;
	struct page *pg;
	phys_addr_t phys;
	dma_addr_t pa;
	u16 seq = 0, cookie;
	int kind = 0;

	if (!ieee80211_is_data_present(wh->frame_control) ||
	    is_multicast_ether_addr(wh->addr1))
		return false;
	base = hdrlen + (ieee80211_has_protected(wh->frame_control) ?
			 IEEE80211_CCMP_HDR_LEN : 0);
	if (ieee80211_is_data_qos(wh->frame_control) && flen >= hdrlen)
		amsdu = *ieee80211_get_qos_ctl(wh) &
			IEEE80211_QOS_CTL_A_MSDU_PRESENT;
	spin_lock_bh(&t->lock);
	if (flen < base + AC_TXPROBEX_MIN) {
		t->too_short++;
		goto out;
	}
	/* never a frame of the port control (EAPOL): the link must stay */
	if (info->control.flags & IEEE80211_TX_CTRL_PORT_CTRL_PROTO) {
		t->eapol++;
		goto out;
	}
	if (clear && !amsdu)
		kind = brcms_ac_txprobex_kind(fr + base, flen - base, &seq);
	if (kind == 2) {
		t->eapol++;
		goto out;
	}
	if (t->sel == 1 && kind != 1) {
		if (!clear)
			t->not_clear++;
		goto out;
	}
	t->seen++;
	if (t->seen % t->every)
		goto out;
	split = flen - base <= PAGE_SIZE ?
		brcms_ac_txprobex_split(lower_32_bits((uintptr_t)skb->data),
					room, base, flen) : 0;
	if (!split) {
		t->no_split++;
		goto out;
	}
	mode = brcms_ac_txprobex_mode(t->mode, t->sel == 1 ? seq : t->count);
	t->count++;
	if (!++t->cookie)
		t->cookie = 1;
	cookie = t->cookie;
	c = &t->c[mode];
	spin_unlock_bh(&t->lock);

	blen = flen - split;
	zone = ALIGN(blen, AC_PROBEX_LINE);
	pg = alloc_page(GFP_ATOMIC | __GFP_NOWARN |
			(mode == AC_PROBEX_HIGH ? __GFP_HIGHMEM : 0));
	if (!pg) {
		spin_lock_bh(&t->lock);
		c->nomem++;
		goto out;
	}
	phys = page_to_phys(pg);
	/* J9 pass 12: the witness is cleaned, any page will do */
	if (mode != AC_PROBEX_WITNESS &&
	    (mode == AC_PROBEX_HIGH) != ((u64)phys >= AC_TXP_HIGH_PA)) {
		__free_page(pg);
		spin_lock_bh(&t->lock);
		c->taken++;
		c->returned++;
		c->refused++;
		goto out;
	}
	/* the pattern, brought to the memory by the clean of the mapping */
	va = kmap_local_page(pg);
	brcms_ac_probex_fill_n(va, cookie, zone);
	kunmap_local(va);
	pa = dma_map_page(dev, pg, 0, zone, DMA_TO_DEVICE);
	if (dma_mapping_error(dev, pa) || upper_32_bits(pa)) {
		if (!dma_mapping_error(dev, pa))
			dma_unmap_page_attrs(dev, pa, zone, DMA_TO_DEVICE,
					     DMA_ATTR_SKIP_CPU_SYNC);
		__free_page(pg);
		spin_lock_bh(&t->lock);
		c->taken++;
		c->returned++;
		c->maperr++;
		goto out;
	}
	/* the body, through the cache: dirty lines in modes 2 and 3 */
	va = kmap_local_page(pg);
	memcpy(va, fr + split, blen);
	kunmap_local(va);
	if (mode == AC_PROBEX_WITNESS)
		dma_sync_single_for_device(dev, pa, zone, DMA_TO_DEVICE);

	ps->pg = pg;
	ps->pa = pa;
	ps->hlen = room + split;
	ps->blen = blen;
	ps->zone = zone;
	ps->mode = mode;
	spin_lock_bh(&t->lock);
	c->taken++;
	c->mapped++;
	c->chosen++;
	c->icmp += kind == 1;
	c->bytes += blen;
	if ((u64)phys < c->pa_min)
		c->pa_min = phys;
	if ((u64)phys > c->pa_max)
		c->pa_max = phys;
	if (t->logged < AC_TXP_LOG) {
		t->logged++;
		spin_unlock_bh(&t->lock);
		ac_info(ac, "J9-39-T: probe frame to %pM, mode %u (%s): phys %pa, first segment %u bytes, body %u (from byte %u of the 802.11 frame of %u)%s, ICMP sequence %u\n",
			wh->addr1, mode, ac_txp_mode_name[mode], &phys, ps->hlen,
			blen, split, flen, clear ? "" : ", body encrypted by mac80211",
			kind == 1 ? seq : 0);
		return true;
	}
	spin_unlock_bh(&t->lock);
	return true;
out:
	spin_unlock_bh(&t->lock);
	return false;
}

/* A prepared page not posted on two descriptors (ring, refusal) */
void brcms_ac_txprobe_drop(struct brcms_ac *ac,
			   struct brcms_ac_txprobe_slot *ps, bool one_desc)
{
	struct brcms_ac_txprobe_cnt *c;

	if (!ps->pg)
		return;
	c = &ac->txprobe.c[ps->mode];
	spin_lock_bh(&ac->txprobe.lock);
	if (one_desc)
		c->one_desc++;
	else
		c->dropped++;
	spin_unlock_bh(&ac->txprobe.lock);
	ac_txp_release(ac, ps);
	memset(ps, 0, sizeof(*ps));
}

/* The frame is back (status, or flush of the ring): its page is freed */
void brcms_ac_txprobe_done(struct brcms_ac *ac, struct brcms_ac_txprobe_slot *ps)
{
	if (!ps->pg)
		return;
	spin_lock_bh(&ac->txprobe.lock);
	ac->txprobe.c[ps->mode].done++;
	spin_unlock_bh(&ac->txprobe.lock);
	ac_txp_release(ac, ps);
	memset(ps, 0, sizeof(*ps));
}

/* Rings set up again (DMA stopped): a page still there is given back */
void brcms_ac_txprobe_ring_init(struct brcms_ac *ac)
{
	unsigned int f, i;

	for (f = 0; f < AC_TX_NFIFOS; f++)
		for (i = 0; i < AC_TX_NDESC; i++)
			brcms_ac_txprobe_done(ac, &ac->txq[f].tp[i]);
}

static int ac_txp_fmt(struct brcms_ac *ac, unsigned int m, char *b, size_t n)
{
	const struct brcms_ac_txprobe_cnt *c = &ac->txprobe.c[m];
	phys_addr_t lo = c->pa_min, hi = c->pa_max;

	return scnprintf(b, n,
			 "J9-39-T: TX probe mode %u (%s): frames %u (ICMP echoes %u, %llu body bytes), sent on two descriptors %u, on one (ring) %u, refused after the page %u, given back %u; pages refused %u, none %u, mapping failed %u; pages taken %u, returned %u, mappings %u, undone %u, on the ring %u; phys %pa to %pa\n",
			 m, ac_txp_mode_name[m], c->chosen, c->icmp, c->bytes,
			 c->chosen - c->one_desc - c->dropped, c->one_desc,
			 c->dropped, c->done, c->refused, c->nomem, c->maperr,
			 c->taken, c->returned, c->mapped, c->unmapped,
			 c->taken - c->returned, c->chosen ? &lo : &hi, &hi);
}

static void ac_txp_head(struct brcms_ac *ac, char *b, size_t n)
{
	const struct brcms_ac_txprobe *t = &ac->txprobe;

	scnprintf(b, n,
		  "J9-39-T: TX probe mode %u, %s, one in %u: frames that could be chosen %u; passed over: too short %u, EAPOL %u, not in the clear %u, no split or longer than a page %u\n",
		  t->mode, t->sel ? "ICMP echoes only" : "data frames",
		  t->every, t->seen, t->too_short, t->eapol, t->not_clear,
		  t->no_split);
}

/*
 * Start of the radio (rings empty): settings read, counters cleared. Stop
 * (after the flush of the rings): one line per mode used.
 */
void brcms_ac_txprobe_mode(struct brcms_ac *ac, bool start)
{
	struct brcms_ac_txprobe *t = &ac->txprobe;
	char b[AC_TXP_LINE];
	unsigned int m;

	if (start) {
		spin_lock_bh(&t->lock);
		t->mode = min_t(uint, READ_ONCE(ac_dma_txprobe), AC_PROBEX_ALL);
		t->every = clamp_t(uint, READ_ONCE(ac_dma_txprobe_every), 1, 1000);
		t->sel = min_t(uint, READ_ONCE(ac_dma_txprobe_sel), 1);
		t->seen = t->count = 0;
		t->not_clear = t->eapol = t->too_short = t->no_split = 0;
		t->logged = 0;
		memset(t->c, 0, sizeof(t->c));
		for (m = 0; m < AC_PROBEX_ALL; m++)
			t->c[m].pa_min = ~0ull;
		spin_unlock_bh(&t->lock);
		if (t->mode)
			ac_info(ac, "J9-39-T: probe of the TX DMA coherence on: mode %u, %s, one in %u\n",
				t->mode, t->sel ? "ICMP echoes only" : "data frames",
				t->every);
		return;
	}
	if (!t->mode)
		return;
	ac_txp_head(ac, b, sizeof(b));
	ac_info(ac, "%s", b);
	for (m = AC_PROBEX_WITNESS; m < AC_PROBEX_ALL; m++) {
		if (t->mode != m && t->mode != AC_PROBEX_ALL)
			continue;
		ac_txp_fmt(ac, m, b, sizeof(b));
		ac_info(ac, "%s", b);
	}
	t->mode = 0;
}

static int ac_txp_show(struct seq_file *sf, void *unused)
{
	struct brcms_ac *ac = sf->private;
	char b[AC_TXP_LINE];
	unsigned int m;

	ac_txp_head(ac, b, sizeof(b));
	seq_puts(sf, b);
	for (m = AC_PROBEX_WITNESS; m < AC_PROBEX_ALL; m++) {
		ac_txp_fmt(ac, m, b, sizeof(b));
		seq_puts(sf, b);
	}
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_txp);

void brcms_ac_txprobe_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	debugfs_create_file("txprobe", 0400, dir, ac, &ac_txp_fops);
}
