// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: adaptive desense and detector of an adjacent
 * interferer, plain part. See ac_dsnx.h.
 */
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/string.h>

#include "ac_dsnx.h"

/*
 * Levels of the detector, 42b §3: immediates of the attach code of the
 * original driver, no data object (spec review, clean-room spec
 * 42 §4.1). Narrow band threshold 4 everywhere.
 */
const struct ac_dsnx_level ac_dsnx_levels[2][AC_DSNX_NLEVEL] = {
	{	/* 2.4 GHz */
		{ 65535, 5, 6, 0, 30, 4 },
		{ 4000, 5, 4, 0, 30, 4 },
		{ 8000, 4, 4, 1, 22, 4 },
		{ 11000, 3, 4, 2, 10, 4 },
	},
	{	/* 5 GHz */
		{ 65535, 5, 6, 0, 30, 4 },
		{ 1000, 5, 4, 0, 30, 4 },
		{ 6000, 4, 4, 1, 25, 4 },
		{ 10000, 3, 4, 2, 15, 4 },
	},
};

void ac_dsnx_srch_clear(struct ac_dsnx_srch *s)
{
	memset(s, 0, sizeof(*s));
}

void ac_dsnx_mitig_clear(struct ac_dsnx_card *c)
{
	c->lim1 = c->lim2 = 0;
	c->cur = c->app = 0;
	c->hold = 0;
	c->mwait = AC_DSNX_WAIT;
}

void ac_dsnx_card_clear(struct ac_dsnx_card *c, u16 key)
{
	memset(c, 0, sizeof(*c));
	c->key = key;
	c->ofdm.wait = AC_DSNX_WAIT;	/* §3.4: 2 s before the first decision */
	c->mwait = AC_DSNX_WAIT;
}

void ac_dsnx_reset(struct ac_dsnx *t)
{
	memset(t, 0, sizeof(*t));
}

struct ac_dsnx_card *ac_dsnx_card_get(struct ac_dsnx *t, u16 key, bool create)
{
	struct ac_dsnx_card *old = NULL;
	unsigned int i;

	if (!key)
		return NULL;
	for (i = 0; i < AC_DSNX_NCARD; i++) {
		struct ac_dsnx_card *c = &t->card[i];

		if (c->key == key) {
			c->stamp = ++t->clock;
			return c;
		}
		/* a free record first, else the oldest one */
		if (!old || (old->key && (!c->key || c->stamp < old->stamp)))
			old = c;
	}
	if (!create)
		return NULL;
	if (old->key)
		t->recycled++;
	ac_dsnx_card_clear(old, key);
	old->stamp = ++t->clock;
	return old;
}

u32 ac_dsnx_indicator(const struct ac_dsnx_srch *s)
{
	u32 a = 0, b = 0;	/* a >= b: the two largest */
	unsigned int i;

	for (i = 0; i < AC_DSNX_HIST; i++) {
		u32 v = s->hist[i];

		if (v > a) {
			b = a;
			a = v;
		} else if (v > b) {
			b = v;
		}
	}
	return (a + b) / 2;
}

bool ac_dsnx_desense_step(struct ac_dsnx_srch *s, u32 sample, int cap,
			  struct ac_dsnx_step *o)
{
	unsigned int v = s->val, nv = v, i;
	u32 ind;

	memset(o, 0, sizeof(*o));
	o->before = o->after = s->val;
	o->sample = sample;
	if (s->wait) {							/* 1 */
		s->wait--;
		o->waited = true;
		o->indicator = ac_dsnx_indicator(s);
		return false;
	}
	s->hist[s->hist_i] = sample > 0xffff ? 0xffff : sample;		/* 2 */
	s->hist_i = (s->hist_i + 1) % AC_DSNX_HIST;
	ind = ac_dsnx_indicator(s);
	o->indicator = ind;
	if (!v && ind <= AC_DSNX_OFDM_HI) {				/* 3 */
		s->down = 0;
		o->finished = true;
		return false;
	}
	if (ind > AC_DSNX_OFDM_HI) {					/* 4 */
		s->down = 0;
		s->lo = v;
		if (s->hi > v) {
			nv = (v + s->hi) / 2;
			if (nv < v + 1)
				nv = v + 1;
		} else {
			nv = v + AC_DSNX_STEP;
		}
	} else {
		unsigned int need = ind < AC_DSNX_OFDM_LO ? 4 : 8;

		if (s->lo < v && v - s->lo == 1)
			need = 12;
		o->need = need;
		if (s->down < 0xff)
			s->down++;
		if (s->down < need) {
			o->descent_wait = true;
		} else {
			s->down = 0;
			s->hi = v;
			if (s->lo < v) {
				nv = (v + s->lo) / 2;
				if (nv > v - 1)
					nv = v - 1;
			} else {
				nv = v >= AC_DSNX_STEP ? v - AC_DSNX_STEP : 0;
			}
		}
	}
	if (nv > AC_DSNX_OFDM_MAX)					/* 5 */
		nv = AC_DSNX_OFDM_MAX;
	if (cap >= 0 && nv > (unsigned int)cap) {
		nv = cap;
		o->capped = true;
	}
	o->after = nv;
	if (nv == v)
		return false;
	s->val = nv;							/* 6 */
	for (i = 0; i < AC_DSNX_HIST; i++)
		s->hist[i] = AC_DSNX_OFDM_LO;
	s->wait = 1;
	return true;
}

void ac_dsnx_derive(unsigned int D, struct ac_dsnx_derived *o)
{
	int d = D ? (int)D - 1 : 0, r, u, v;

	r = d > AC_DSNX_IG_DROP_MAX ? AC_DSNX_IG_DROP_MAX : d;
	u = d - r;
	if (u < 0)
		u = 0;
	if (u > AC_DSNX_U_MAX)
		u = AC_DSNX_U_MAX;
	v = d - AC_DSNX_V_FROM;
	if (v < 0)
		v = 0;
	o->d = d;
	o->r = r;
	o->u = u;
	o->v = v;
	o->ig_target = 69 - r;
	o->crs_lo = AC_DSNX_CRS_BASE + 11 * u / 4;
	o->crs_hi = AC_DSNX_CRS_BASE + 11 * v / 4;
	o->mf = D ? 0x5f62 : 0x4e51;
}

void ac_dsnx_limits(u8 band5, u8 app, u8 *lim1, u8 *lim2)
{
	const struct ac_dsnx_level *l;
	int a, b;

	if (app >= AC_DSNX_NLEVEL)
		app = AC_DSNX_NLEVEL - 1;
	l = &ac_dsnx_levels[band5 ? 1 : 0][app];
	a = 5 - l->base1;		/* 42b §2.2: the constant minus the base */
	b = 6 - l->base2;
	*lim1 = a < 0 ? 0 : a;
	*lim2 = b < 0 ? 0 : b;
}

bool ac_dsnx_mitig_due(struct ac_dsnx_card *c)
{
	if (c->mwait) {
		c->mwait--;
		return false;
	}
	if (c->hold)
		c->hold--;
	return true;
}

/* Over the part of the total: part not null and 4 x part above the total */
static bool ac_dsnx_part(u16 total, u16 part)
{
	return part && 4u * part > total;
}

void ac_dsnx_mitig_decide(struct ac_dsnx_card *c,
			  const struct ac_dsnx_mitig_in *in,
			  struct ac_dsnx_mitig_out *o)
{
	const struct ac_dsnx_level *tbl = ac_dsnx_levels[in->band5 ? 1 : 0];
	const struct ac_dsnx_level *l;
	unsigned int sh = in->wk > 2 ? 2 : in->wk;
	u8 cur, app;

	memset(o, 0, sizeof(*o));
	o->cur_before = c->cur;
	o->app_before = c->app;
	l = &tbl[c->cur < AC_DSNX_NLEVEL ? c->cur : AC_DSNX_NLEVEL - 1];

	if (in->det) {							/* 2 */
		if (in->t2 >= AC_DSNX_DET_TOTAL)
			o->det_seen = ac_dsnx_part(in->t2, in->p2);
		else if (in->t1 >= AC_DSNX_DET_TOTAL)
			o->det_seen = ac_dsnx_part(in->t1, in->p1);
	}
	o->nb = (in->nb & 0x7f) >> sh;					/* 3 */
	o->wb0 = (in->wb0 & 0x7f) >> sh;
	o->wb1 = (in->wb1 & 0x7f) >> sh;
	o->wb2 = (in->wb2 & 0x7f) >> sh;
	if (in->cmp) {
		bool calm = o->nb <= l->nb, loaded;

		switch (l->sel) {
		case 0:
			loaded = o->wb0 >= l->wb || o->wb1 || o->wb2;
			break;
		case 1:
			loaded = o->wb1 >= l->wb || o->wb2;
			break;
		default:
			loaded = o->wb2 >= l->wb;
		}
		o->cmp_seen = calm && loaded;
	}

	cur = c->cur;							/* 4 */
	app = c->app;
	if (!cur) {
		cur = 1;
	} else if (o->det_seen || o->cmp_seen) {
		app = cur;
		cur++;
		c->hold = AC_DSNX_HOLD;
	} else if (!c->hold) {
		cur--;
		if (app > cur)
			app = cur;
	}
	if (cur < 1)
		cur = 1;
	if (cur > AC_DSNX_NLEVEL - 1)
		cur = AC_DSNX_NLEVEL - 1;

	if (cur != c->cur) {						/* 5 */
		o->cur_chg = true;
		c->hold = AC_DSNX_HOLD;
		c->mwait = AC_DSNX_WAIT;
		o->energy = tbl[cur].energy;
	}
	c->cur = cur;
	if (app != c->app) {						/* 6 */
		o->app_chg = true;
		ac_dsnx_limits(in->band5, app, &c->lim1, &c->lim2);
	}
	c->app = app;
	o->lim1 = c->lim1;
	o->lim2 = c->lim2;
}
