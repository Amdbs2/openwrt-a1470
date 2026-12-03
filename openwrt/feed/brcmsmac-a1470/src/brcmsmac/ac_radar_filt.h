/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: filtering of the radar pulses of one lot before the
 * pattern detector, and the false alarm guard.
 *
 * Spec: clean-room spec 36b, §2 (rules P0 to P8), §2.4 (bursts,
 * for F7 only), §4 (G1), §12 (F1 to F4, F7). Plain C without kernel calls,
 * so that hosttest/dfs.c builds it on the PC.
 *
 * Unit: steps of 50 ns (instant and duration after the division by 1, 2 or
 * 4 of clean-room spec 36 §3.3); the thresholds do not depend on the width (clean-room spec 36b,
 * "Unité").
 */

#ifndef BRCMS_AC_RADAR_FILT_H
#define BRCMS_AC_RADAR_FILT_H

#include <linux/types.h>

struct brcms_ac_rf_pulse {
	u64 t;			/* instant, 50 ns steps */
	u32 dur;		/* duration, 50 ns steps (grows by P2) */
	s16 fm;			/* modulation indicator */
};

/* Rules of clean-room spec 36b §2.2 that apply to the board (P3 has no object) */
enum {
	AC_RF_P0,		/* lot of fewer than 5 raw pulses: not sorted */
	AC_RF_P1,		/* >= 400 steps and indicator <= 20 */
	AC_RF_P2,		/* merged into the previous one (two passes) */
	AC_RF_P4,		/* under 2 000 steps after the previous one */
	AC_RF_P5,		/* outside the window of 150 ms */
	AC_RF_P6,		/* duration outside 6..690 steps */
	AC_RF_P7,		/* indicator <= -51 */
	AC_RF_P8,		/* over 343 pulses */
	AC_RF_NRULE
};

#define AC_RF_NDUR	14	/* F1, fine: see brcms_ac_rf_dur_ub */
#define AC_RF_NGAP	12	/* F2, fine: see brcms_ac_rf_gap_ub */

struct brcms_ac_rf_stats {
	u64 in;			/* raw pulses of the lots given */
	u64 out;		/* left after the filtering */
	u64 removed[AC_RF_NRULE];
	u32 lots, lots_small;	/* P0 */
	u32 lots_empty;		/* nothing left after the filtering */
	/* F1: < 6, 6..39, 40..399, >= 400 steps, then a finer histogram */
	u64 dur4[4];
	u64 dur[AC_RF_NDUR];
	/* F2: gaps between consecutive raw pulses of a lot (starts) */
	u64 gap3[3];		/* < 690, 690..1 999, >= 2 000 */
	u64 gap[AC_RF_NGAP];
	u64 gap_neg;		/* instant not increasing */
	/* F3: pulses of 400 steps or more, and those of indicator <= 20 */
	u64 long_n, long_lowfm;
	/* F7: bursts after the filtering (cut over 1 500 000 steps) */
	u64 bursts;
	u32 bursts_lot_max, burst_max;
	u32 out_lot_max;
};

extern const u32 brcms_ac_rf_dur_ub[AC_RF_NDUR - 1];
extern const u32 brcms_ac_rf_gap_ub[AC_RF_NGAP - 1];
extern const char *const brcms_ac_rf_rule_name[AC_RF_NRULE];

/*
 * Filter one lot in place (clean-room spec 36b §2.2, in its order); returns the number
 * of pulses left, 0 if the lot is not to be sorted (P0). The raw pulses are
 * counted for F1 to F3 first, without removing anything.
 */
int brcms_ac_rf_lot(struct brcms_ac_rf_pulse *p, int n,
		    struct brcms_ac_rf_stats *st);

/* G1 of clean-room spec 36b §4: a conclusion is kept only if a candidate came < 120 s ago */
#define AC_RF_G1_S	120

struct brcms_ac_rf_guard {
	bool have;		/* a candidate seen (none at the start) */
	u64 last_s;		/* time of the last candidate, seconds */
	u32 cand;		/* candidates (conclusions of the detector) */
	u32 kept;		/* passed G1: WOULD be reported */
	u32 first;		/* dropped: no candidate before (the first) */
	u32 old;		/* dropped: the last candidate 120 s ago or more */
	u64 last_gap_s;		/* delay to the previous candidate, last time */
};

/*
 * One candidate at now_s; true if G1 keeps it. Every candidate becomes the
 * last one (no G2 here). The first one is always dropped, even in the first
 * 120 s (spec review of clean-room spec 36b).
 */
bool brcms_ac_rf_guard(struct brcms_ac_rf_guard *g, u64 now_s);

#endif /* BRCMS_AC_RADAR_FILT_H */
