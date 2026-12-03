// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: filtering of the radar pulses of one lot before the
 * pattern detector, and the false alarm guard.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 36b §2.2 (rules P0 to P8, in their
 *    order), §2.4 (cut into bursts: counted for F7, the bursts are not used
 *    by the detector of Linux), §4 (G1; G2 needs the bursts of the original
 *    sorting and is not here), §12 (F1 to F4, F7);
 *  - project decision: the first candidate is always dropped.
 *
 * Pure computation on the host; nothing here touches the hardware. Plain C,
 * no kernel call, so that hosttest/dfs.c builds the same file on the PC.
 */

#include <linux/types.h>

#include "ac_radar_filt.h"

/* Constants of clean-room spec 36b §2.2 and §2.4, in steps of 50 ns */
#define RF_MIN_LOT	5		/* P0 */
#define RF_P1_DUR	400		/* P1: 20 us */
#define RF_P1_FM	20
#define RF_P2_GAP	690		/* P2: 34.5 us, starts */
#define RF_P4_GAP	2000		/* P4: 100 us */
#define RF_P5_WIN	3000000		/* P5: 150 ms */
#define RF_P6_MIN	6		/* P6: 0.3 us */
#define RF_P6_MAX	690		/* P6: 34.5 us */
#define RF_P7_FM	(-51)		/* P7: removed at or under */
#define RF_P8_MAX	343
#define RF_BURST_GAP	1500000		/* §2.4: 75 ms */

/* F1, fine histogram of the durations: upper bounds (exclusive) in steps */
const u32 brcms_ac_rf_dur_ub[AC_RF_NDUR - 1] = {
	1, 2, 3, 4, 5, 6, 10, 20, 40, 100, 400, 690, 2000,
};

/* F2, fine histogram of the gaps between starts: upper bounds in steps */
const u32 brcms_ac_rf_gap_ub[AC_RF_NGAP - 1] = {
	100, 300, 690, 1000, 2000, 4000, 20000, 100000, 400000, 1500000,
	3000000,
};

const char *const brcms_ac_rf_rule_name[AC_RF_NRULE] = {
	"P0 lot under 5", "P1 long and flat", "P2 merged", "P4 under 100 us",
	"P5 out of 150 ms", "P6 width out of 0.3..34.5 us", "P7 modulation <= -51",
	"P8 over 343",
};

static int rf_bin(const u32 *ub, int nub, u64 v)
{
	int k;

	for (k = 0; k < nub; k++)
		if (v < ub[k])
			break;
	return k;
}

/* F1 to F3: the raw lot, nothing removed */
static void rf_raw_stats(const struct brcms_ac_rf_pulse *p, int n,
			 struct brcms_ac_rf_stats *st)
{
	int i;

	for (i = 0; i < n; i++) {
		u32 d = p[i].dur;

		st->dur4[d < RF_P6_MIN ? 0 : d < 40 ? 1 : d < RF_P1_DUR ? 2 : 3]++;
		st->dur[rf_bin(brcms_ac_rf_dur_ub, AC_RF_NDUR - 1, d)]++;
		if (d >= RF_P1_DUR) {
			st->long_n++;
			if (p[i].fm <= RF_P1_FM)
				st->long_lowfm++;
		}
		if (i) {
			s64 g = (s64)(p[i].t - p[i - 1].t);

			if (g <= 0) {
				st->gap_neg++;
				continue;
			}
			st->gap3[g < RF_P2_GAP ? 0 : g < RF_P4_GAP ? 1 : 2]++;
			st->gap[rf_bin(brcms_ac_rf_gap_ub, AC_RF_NGAP - 1, g)]++;
		}
	}
}

/* Keep the pulses whose mark is false, in order; returns the new count */
static int rf_compact(struct brcms_ac_rf_pulse *p, int n, const bool *drop)
{
	int i, o = 0;

	for (i = 0; i < n; i++)
		if (!drop[i])
			p[o++] = p[i];
	return o;
}

/*
 * P2, one pass: when the starts of two consecutive pulses are 690 steps or
 * less apart, one pulse: instant of the first, duration = gap of the starts
 * + duration of the second, indicator = the larger. The examination goes on
 * at the next rank: the merged pulse is not compared again in this pass.
 */
static int rf_merge(struct brcms_ac_rf_pulse *p, int n,
		    struct brcms_ac_rf_stats *st)
{
	int i = 0, o = 0;

	while (i < n) {
		struct brcms_ac_rf_pulse c = p[i];

		if (i + 1 < n) {
			s64 g = (s64)(p[i + 1].t - c.t);

			if (g <= RF_P2_GAP) {
				/*
				 * A start going back (never seen on the board,
				 * "instants not increasing" 0) would give a
				 * negative gap: counted as 0 rather than guessed.
				 */
				c.dur = (u32)(g > 0 ? g : 0) + p[i + 1].dur;
				if (p[i + 1].fm > c.fm)
					c.fm = p[i + 1].fm;
				st->removed[AC_RF_P2]++;
				p[o++] = c;
				i += 2;
				continue;
			}
		}
		p[o++] = c;
		i++;
	}
	return o;
}

int brcms_ac_rf_lot(struct brcms_ac_rf_pulse *p, int n,
		    struct brcms_ac_rf_stats *st)
{
	bool drop[RF_P8_MAX + 200];
	int i, first, nb, sz;

	if (n > (int)(sizeof(drop) / sizeof(drop[0])))
		n = sizeof(drop) / sizeof(drop[0]);
	st->lots++;
	st->in += n;
	rf_raw_stats(p, n, st);

	/* P0: fewer than 5 raw pulses, counted before any filtering */
	if (n < RF_MIN_LOT) {
		st->lots_small++;
		st->removed[AC_RF_P0] += n;
		return 0;
	}

	/* P1: long and not modulated */
	for (i = 0; i < n; i++) {
		drop[i] = p[i].dur >= RF_P1_DUR && p[i].fm <= RF_P1_FM;
		st->removed[AC_RF_P1] += drop[i];
	}
	n = rf_compact(p, n, drop);

	/* P2: two passes of merging (P3 has no object with one queue) */
	n = rf_merge(p, n, st);
	n = rf_merge(p, n, st);

	/*
	 * P4: under 2 000 steps (signed) after the one before it: the later one
	 * goes, and the examination goes on at the next rank (in a tight
	 * series one pulse in two falls, not the whole series).
	 */
	for (i = 0; i < n; i++)
		drop[i] = false;
	for (i = 1; i < n;) {
		if ((s64)(p[i].t - p[i - 1].t) < RF_P4_GAP) {
			drop[i] = true;
			st->removed[AC_RF_P4]++;
			i += 2;
		} else {
			i++;
		}
	}
	n = rf_compact(p, n, drop);

	/* P5: the oldest ones go until the last is within 150 ms of the first */
	for (first = 0; first < n - 1 &&
	     (s64)(p[n - 1].t - p[first].t) > RF_P5_WIN; first++)
		st->removed[AC_RF_P5]++;
	for (i = 0; i < n; i++)
		drop[i] = i < first;
	n = rf_compact(p, n, drop);

	/* P6: duration from 6 to 690 steps, bounds included, after P2 */
	for (i = 0; i < n; i++) {
		drop[i] = p[i].dur < RF_P6_MIN || p[i].dur > RF_P6_MAX;
		st->removed[AC_RF_P6] += drop[i];
	}
	n = rf_compact(p, n, drop);

	/* P7: indicator at or under -51 */
	for (i = 0; i < n; i++) {
		drop[i] = p[i].fm <= RF_P7_FM;
		st->removed[AC_RF_P7] += drop[i];
	}
	n = rf_compact(p, n, drop);

	/* P8 */
	if (n > RF_P8_MAX) {
		st->removed[AC_RF_P8] += n - RF_P8_MAX;
		n = RF_P8_MAX;
	}

	st->out += n;
	if (n > (int)st->out_lot_max)
		st->out_lot_max = n;
	if (!n) {
		st->lots_empty++;
		return 0;
	}
	/* F7: bursts, cut where the gap exceeds 75 ms (§2.4) */
	nb = 1;
	sz = 1;
	for (i = 1; i <= n; i++) {
		if (i == n || (s64)(p[i].t - p[i - 1].t) > RF_BURST_GAP) {
			if ((u32)sz > st->burst_max)
				st->burst_max = sz;
			if (i == n)
				break;
			nb++;
			sz = 1;
		} else {
			sz++;
		}
	}
	st->bursts += nb;
	if ((u32)nb > st->bursts_lot_max)
		st->bursts_lot_max = nb;
	return n;
}

bool brcms_ac_rf_guard(struct brcms_ac_rf_guard *g, u64 now_s)
{
	bool keep = false;

	g->cand++;
	if (!g->have) {
		g->first++;
	} else {
		g->last_gap_s = now_s - g->last_s;
		keep = g->last_gap_s < AC_RF_G1_S;
		if (keep)
			g->kept++;
		else
			g->old++;
	}
	g->have = true;
	g->last_s = now_s;
	return keep;
}
