/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: journal of the bursts of radar pulses.
 *
 * Project decision (matter to recognise a radar, analysed off line); cut into bursts of clean-room spec
 * 36b §2.4 (a new burst when the gap between two consecutive pulses exceeds
 * 75 ms), here across the lots of 150 ms; tolerance of the gaps of clean-room spec 36b
 * §6 point 3 (128 steps, 6.4 us) to group the gaps of a burst.
 *
 * Plain C without kernel calls, so that hosttest/dfs.c builds it. Unit:
 * steps of 50 ns (clean-room spec 36 §3.3, clean-room spec 36b "Unité").
 */

#ifndef BRCMS_AC_RADAR_BURST_H
#define BRCMS_AC_RADAR_BURST_H

#include <linux/types.h>

#include "ac_radar_filt.h"

#define AC_RB_MAXP	256	/* pulses held for one burst; cut beyond */
#define AC_RB_NGAP	3	/* most frequent gaps given */
#define AC_RB_TOL	128	/* clean-room spec 36b §6 point 3: 6.4 us */

/* One burst, as journalled */
struct brcms_ac_rb_rec {
	u64 t0;			/* instant of the first pulse, steps */
	u64 span;		/* last pulse - first pulse, steps */
	u64 since;		/* first pulse since the first of the previous
				 * burst kept, same time base; 0: none */
	u64 boot_ms;		/* filled by the caller (kernel time) */
	u64 since_ms;		/* filled by the caller: since the previous
				 * burst kept on the same chanspec, any base */
	u32 n;			/* pulses */
	u32 dur_min, dur_med, dur_max;	/* steps */
	s16 fm_min, fm_max;
	u32 gap[AC_RB_NGAP];	/* median of each group of gaps, steps */
	u16 gap_n[AC_RB_NGAP];	/* gaps in the group (0: no group) */
	u16 gaps;		/* gaps of the burst (n - 1) */
	u16 cs;			/* filled by the caller */
	bool cut;		/* closed because AC_RB_MAXP pulses were held */
};

struct brcms_ac_rb {
	u64 gap_max;		/* cut, steps (clean-room spec 36b §2.4: 1 500 000) */
	u32 min_n;		/* pulses for a burst to be kept */
	struct brcms_ac_rf_pulse p[AC_RB_MAXP];
	u32 n;
	u32 sd[AC_RB_MAXP], sg[AC_RB_MAXP];	/* work: durations, gaps */
	bool have_last;
	u64 last_t0;		/* first pulse of the last burst kept */
	/* counters */
	u64 pulses;		/* pulses given */
	u32 opened, kept, small, cut;
};

void brcms_ac_rb_init(struct brcms_ac_rb *b, u64 gap_max, u32 min_n);

/*
 * One pulse, instants increasing. When it opens a new burst, the burst
 * before is closed: true if it was kept, *out filled.
 */
bool brcms_ac_rb_add(struct brcms_ac_rb *b, const struct brcms_ac_rf_pulse *p,
		     struct brcms_ac_rb_rec *out);

/* Close the burst in progress (silence, new time base): true if kept */
bool brcms_ac_rb_flush(struct brcms_ac_rb *b, struct brcms_ac_rb_rec *out);

/* New time base: the burst in progress is closed first by the caller */
void brcms_ac_rb_new_base(struct brcms_ac_rb *b);

/* Instant of the last pulse held, 0 if no burst is open */
u64 brcms_ac_rb_last(const struct brcms_ac_rb *b);

#endif /* BRCMS_AC_RADAR_BURST_H */
