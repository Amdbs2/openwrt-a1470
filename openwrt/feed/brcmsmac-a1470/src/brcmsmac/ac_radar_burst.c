// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: journal of the bursts of radar pulses.
 * See ac_radar_burst.h. Pure computation; nothing here touches the
 * hardware, nothing of the tables of the original driver is used.
 */

#include <linux/types.h>
#include <linux/string.h>

#include "ac_radar_burst.h"

void brcms_ac_rb_init(struct brcms_ac_rb *b, u64 gap_max, u32 min_n)
{
	b->gap_max = gap_max;
	b->min_n = min_n < 2 ? 2 : min_n;
	b->n = 0;
	b->have_last = false;
	b->last_t0 = 0;
	b->pulses = 0;
	b->opened = b->kept = b->small = b->cut = 0;
}

static void rb_sort32(u32 *v, u32 n)
{
	u32 i, j, x;

	for (i = 1; i < n; i++) {
		x = v[i];
		for (j = i; j && v[j - 1] > x; j--)
			v[j] = v[j - 1];
		v[j] = x;
	}
}

/*
 * The burst held is summed up into *r. Gaps sorted, then grouped: a group
 * starts at the smallest gap not yet taken and holds every gap at most
 * AC_RB_TOL steps above it; its value is the median of its gaps. The three
 * largest groups are given (ties: the shorter gap first).
 */
static void rb_close(struct brcms_ac_rb *b, struct brcms_ac_rb_rec *r)
{
	u32 *d = b->sd, *g = b->sg, i, j, k, v, c, n = b->n;

	r->t0 = b->p[0].t;
	r->span = b->p[n - 1].t - b->p[0].t;
	r->since = b->have_last && r->t0 > b->last_t0 ? r->t0 - b->last_t0 : 0;
	r->boot_ms = 0;
	r->since_ms = 0;
	r->cs = 0;
	r->n = n;
	r->fm_min = r->fm_max = b->p[0].fm;
	for (i = 0; i < n; i++) {
		d[i] = b->p[i].dur;
		if (b->p[i].fm < r->fm_min)
			r->fm_min = b->p[i].fm;
		if (b->p[i].fm > r->fm_max)
			r->fm_max = b->p[i].fm;
	}
	rb_sort32(d, n);
	r->dur_min = d[0];
	r->dur_max = d[n - 1];
	r->dur_med = d[n / 2];
	r->gaps = n - 1;
	for (i = 0; i + 1 < n; i++)
		g[i] = (u32)(b->p[i + 1].t - b->p[i].t);
	rb_sort32(g, n - 1);
	for (k = 0; k < AC_RB_NGAP; k++) {
		r->gap[k] = 0;
		r->gap_n[k] = 0;
	}
	/* groups in increasing gaps; a tie keeps the shorter gap first */
	for (i = 0; i + 1 < n; i = j) {
		for (j = i; j + 1 < n && g[j] - g[i] <= AC_RB_TOL; j++)
			;
		v = g[i + (j - i) / 2];
		c = j - i;
		for (k = 0; k < AC_RB_NGAP && r->gap_n[k] >= c; k++)
			;
		if (k == AC_RB_NGAP)
			continue;
		memmove(&r->gap[k + 1], &r->gap[k],
			(AC_RB_NGAP - 1 - k) * sizeof(r->gap[0]));
		memmove(&r->gap_n[k + 1], &r->gap_n[k],
			(AC_RB_NGAP - 1 - k) * sizeof(r->gap_n[0]));
		r->gap[k] = v;
		r->gap_n[k] = c;
	}
	b->have_last = true;
	b->last_t0 = r->t0;
}

bool brcms_ac_rb_flush(struct brcms_ac_rb *b, struct brcms_ac_rb_rec *out)
{
	bool kept = false;

	if (!b->n)
		return false;
	if (b->n >= b->min_n) {
		rb_close(b, out);
		out->cut = b->n >= AC_RB_MAXP;
		b->kept++;
		if (out->cut)
			b->cut++;
		kept = true;
	} else {
		b->small++;
	}
	b->n = 0;
	return kept;
}

bool brcms_ac_rb_add(struct brcms_ac_rb *b, const struct brcms_ac_rf_pulse *p,
		     struct brcms_ac_rb_rec *out)
{
	bool kept = false;

	b->pulses++;
	if (b->n && (p->t < b->p[b->n - 1].t ||
		     p->t - b->p[b->n - 1].t > b->gap_max ||
		     b->n >= AC_RB_MAXP))
		kept = brcms_ac_rb_flush(b, out);
	if (!b->n)
		b->opened++;
	b->p[b->n++] = *p;
	return kept;
}

void brcms_ac_rb_new_base(struct brcms_ac_rb *b)
{
	b->n = 0;
	b->have_last = false;
}

u64 brcms_ac_rb_last(const struct brcms_ac_rb *b)
{
	return b->n ? b->p[b->n - 1].t : 0;
}
