// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the plain part of the fast receive path (ac_rxfx.h).
 * No kernel call: built in the module and, by hosttest/rxfast.c, on the PC.
 */
#include <linux/types.h>

#include "ac_rxfx.h"

unsigned int brcms_ac_rxfx_cap(unsigned int size)
{
	unsigned int c = 1;

	if (size > AC_RXFX_WIN_MAX)
		size = AC_RXFX_WIN_MAX;
	while (c < size)
		c <<= 1;
	return c;
}

void brcms_ac_rxfx_init(struct brcms_ac_rxfx_win *w, u16 ssn, u16 size,
			void **ent, u32 *t)
{
	unsigned int cap, i;

	if (!size)
		size = 1;
	if (size > AC_RXFX_WIN_MAX)
		size = AC_RXFX_WIN_MAX;
	cap = brcms_ac_rxfx_cap(size);
	w->head = ssn & AC_RXFX_SN_MASK;
	w->size = size;
	w->mask = cap - 1;
	w->n = 0;
	w->started = false;
	w->ent = ent;
	w->t = t;
	for (i = 0; i < cap; i++) {
		ent[i] = NULL;
		t[i] = 0;
	}
}

static void ac_rxfx_take(struct brcms_ac_rxfx_win *w, unsigned int i,
			 enum brcms_ac_rxfx_rel why, struct brcms_ac_rxfx_cnt *c,
			 brcms_ac_rxfx_out out, void *ctx)
{
	void *e = w->ent[i];

	w->ent[i] = NULL;
	w->n--;
	c->rel[why]++;
	out(ctx, e, why);
}

/* Every number before to leaves, holes passed over; head becomes to */
static void ac_rxfx_release_to(struct brcms_ac_rxfx_win *w, u16 to,
			       enum brcms_ac_rxfx_rel why,
			       struct brcms_ac_rxfx_cnt *c,
			       brcms_ac_rxfx_out out, void *ctx)
{
	unsigned int i;

	to &= AC_RXFX_SN_MASK;
	if (!brcms_ac_rxfx_sn_less(w->head, to))
		return;
	if (!w->n) {
		c->holes += brcms_ac_rxfx_sn_sub(to, w->head);
		w->head = to;
		return;
	}
	while (brcms_ac_rxfx_sn_less(w->head, to)) {
		i = w->head & w->mask;
		if (w->ent[i])
			ac_rxfx_take(w, i, why, c, out, ctx);
		else
			c->holes++;
		w->head = brcms_ac_rxfx_sn_add(w->head, 1);
	}
}

/* The entries that follow the head without a hole */
static void ac_rxfx_run(struct brcms_ac_rxfx_win *w,
			enum brcms_ac_rxfx_rel why, struct brcms_ac_rxfx_cnt *c,
			brcms_ac_rxfx_out out, void *ctx)
{
	unsigned int i;

	while (w->n) {
		i = w->head & w->mask;
		if (!w->ent[i])
			break;
		ac_rxfx_take(w, i, why, c, out, ctx);
		w->head = brcms_ac_rxfx_sn_add(w->head, 1);
	}
}

enum brcms_ac_rxfx_in brcms_ac_rxfx_in(struct brcms_ac_rxfx_win *w, u16 sn,
				       void *ent, u32 now,
				       struct brcms_ac_rxfx_cnt *c,
				       brcms_ac_rxfx_out out, void *ctx)
{
	bool behind;
	unsigned int i;

	sn &= AC_RXFX_SN_MASK;
	behind = brcms_ac_rxfx_sn_less(sn, w->head);
	if (!w->started) {
		/* as mac80211: older than the start, not reordered */
		if (behind) {
			c->pass++;
			return AC_RXFX_PASS;
		}
		w->started = true;
	}
	if (behind) {
		c->old++;
		return AC_RXFX_OLD;
	}
	/* past the window: room made by moving the head */
	if (brcms_ac_rxfx_sn_sub(sn, w->head) >= w->size) {
		ac_rxfx_release_to(w, brcms_ac_rxfx_sn_sub(sn, w->size - 1),
				   AC_RXFX_REL_OVER, c, out, ctx);
		ac_rxfx_run(w, AC_RXFX_REL_ORDER, c, out, ctx);
	}
	i = sn & w->mask;
	if (w->ent[i]) {
		c->dup++;
		return AC_RXFX_DUP;
	}
	if (sn == w->head) {
		w->head = brcms_ac_rxfx_sn_add(sn, 1);
		c->rel[AC_RXFX_REL_ORDER]++;
		out(ctx, ent, AC_RXFX_REL_ORDER);
		ac_rxfx_run(w, AC_RXFX_REL_ORDER, c, out, ctx);
		return AC_RXFX_TAKEN;
	}
	w->ent[i] = ent;
	w->t[i] = now;
	w->n++;
	c->stored++;
	return AC_RXFX_TAKEN;
}

unsigned int brcms_ac_rxfx_timeout(struct brcms_ac_rxfx_win *w, u32 now,
				   u32 timeo, struct brcms_ac_rxfx_cnt *c,
				   brcms_ac_rxfx_out out, void *ctx)
{
	unsigned int k, i, seen = 0;
	bool found = false;
	u16 sn, last = 0;

	if (!w->n)
		return 0;
	ac_rxfx_run(w, AC_RXFX_REL_ORDER, c, out, ctx);
	for (k = 1; k < w->size && seen < w->n; k++) {
		sn = brcms_ac_rxfx_sn_add(w->head, k);
		i = sn & w->mask;
		if (!w->ent[i])
			continue;
		seen++;
		if ((s32)(now - w->t[i]) >= (s32)timeo) {
			last = sn;
			found = true;
		}
	}
	if (found) {
		ac_rxfx_release_to(w, last, AC_RXFX_REL_TIMEOUT, c, out, ctx);
		ac_rxfx_run(w, AC_RXFX_REL_TIMEOUT, c, out, ctx);
	}
	return w->n;
}

void brcms_ac_rxfx_bar(struct brcms_ac_rxfx_win *w, u16 ssn,
		       struct brcms_ac_rxfx_cnt *c, brcms_ac_rxfx_out out,
		       void *ctx)
{
	ac_rxfx_release_to(w, ssn, AC_RXFX_REL_BAR, c, out, ctx);
	ac_rxfx_run(w, AC_RXFX_REL_BAR, c, out, ctx);
}

void brcms_ac_rxfx_flush(struct brcms_ac_rxfx_win *w,
			 struct brcms_ac_rxfx_cnt *c, brcms_ac_rxfx_out out,
			 void *ctx)
{
	unsigned int i;

	for (i = 0; i <= w->mask && w->n; i++)
		if (w->ent[i])
			ac_rxfx_take(w, i, AC_RXFX_REL_FREE, c, out, ctx);
}

u64 brcms_ac_rxfx_pn(const u8 *h)
{
	return (u64)h[0] | (u64)h[1] << 8 | (u64)h[4] << 16 |
	       (u64)h[5] << 24 | (u64)h[6] << 32 | (u64)h[7] << 40;
}

u64 brcms_ac_rxfx_pn_seq(const u8 *p)
{
	return (u64)p[0] << 40 | (u64)p[1] << 32 | (u64)p[2] << 24 |
	       (u64)p[3] << 16 | (u64)p[4] << 8 | (u64)p[5];
}

bool brcms_ac_rxfx_pn_step(u64 *last, u64 pn, struct brcms_ac_rxfx_pngrp *g)
{
	if (g->have && pn == g->first)
		return true;
	if (pn <= *last)
		return false;
	*last = pn;
	g->first = pn;
	g->have = true;
	return true;
}

unsigned int brcms_ac_rxfx_pn_check(u64 *last, const u64 *pn, unsigned int n,
				    bool *ok)
{
	struct brcms_ac_rxfx_pngrp g = { false, 0 };
	unsigned int k, refused = 0;

	for (k = 0; k < n; k++) {
		ok[k] = brcms_ac_rxfx_pn_step(last, pn[k], &g);
		refused += !ok[k];
	}
	return refused;
}

void brcms_ac_rxfx_seq_put(u64 pn, u8 *p)
{
	p[0] = pn >> 40;
	p[1] = pn >> 32;
	p[2] = pn >> 24;
	p[3] = pn >> 16;
	p[4] = pn >> 8;
	p[5] = pn;
}

bool brcms_ac_rxfx_pn_sync(u64 *last, u64 mac)
{
	if (mac <= *last)
		return false;
	*last = mac;
	return true;
}

bool brcms_ac_rxfx_pn_tell(u64 mac, u64 pn)
{
	return pn > mac;
}

bool brcms_ac_rxfx_nodec(u64 *last, u64 mac, u64 pn)
{
	brcms_ac_rxfx_pn_sync(last, mac);
	return pn > *last;
}

int brcms_ac_rxfx_qos_off(u16 fc, unsigned int headlen)
{
	unsigned int q;

	/* type data (2), subtype with the QoS bit (8) */
	if ((fc & 0x000c) != 0x0008 || !(fc & 0x0080))
		return -1;
	q = (fc & 0x0300) == 0x0300 ? 30 : 24;	/* ToDS and FromDS: four addresses */
	return headlen >= q + 2 ? (int)q : -1;
}

enum brcms_ac_rxfx_frag brcms_ac_rxfx_frag(u64 *last, u64 pn, u16 fc,
					   u16 seq)
{
	bool more = fc & 0x0400;
	unsigned int fn = seq & 0x000f;

	if (!more && !fn)
		return AC_RXFX_FRAG_NONE;
	if (fn)
		return AC_RXFX_FRAG_LATER;
	if (pn <= *last)
		return AC_RXFX_FRAG_REFUSED;
	*last = pn;
	return AC_RXFX_FRAG_FIRST;
}

unsigned int brcms_ac_rxfx_ps(u16 fc, bool mcast, bool asleep)
{
	unsigned int type = (fc >> 2) & 3, stype = (fc >> 4) & 0xf, r = 0;
	bool pm = fc & 0x1000, more = fc & 0x0400;

	if (type == 1)		/* control: PS-Poll only */
		return (stype == 0xa && asleep) ? AC_RXFX_PS_POLL : 0;
	if (type != 0 && type != 2)
		return 0;
	/* QoS data or QoS null with PM, from a station already asleep */
	if (asleep && pm && !more && type == 2 && (stype & 8))
		r |= AC_RXFX_PS_UAPSD;
	/* transition at the end of an exchange, data or management */
	if (more || mcast)
		return r;
	if (asleep && !pm)
		r |= AC_RXFX_PS_WAKE;
	else if (!asleep && pm)
		r |= AC_RXFX_PS_SLEEP;
	return r;
}
