// SPDX-License-Identifier: ISC
/*
 * Copyright (c) 2012 Neratec Solutions AG
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

/*
 * Origin: the DFS pattern detector of Linux, files
 * drivers/net/wireless/ath/dfs_pattern_detector.c and dfs_pri_detector.c
 * of backports 7.2 (Copyright (c) 2012 Neratec Solutions AG, ISC licence,
 * text above). Port for brcmsmac-a1470 (clean-room spec 36 §6).
 *
 * What is kept: the ETSI EN 301 893 v1.5.1 table of radar types and its
 * macros, the PRI detector (pulse queue, window, sequences, multiple of the
 * PRI with tolerance, detection test) and the pattern detector loop (reset
 * when a time stamp goes backwards, reset of a type after its detection, the
 * types after it do not see that pulse), unchanged in their arithmetic.
 *
 * What changes:
 *  - ETSI only: the FCC and JP tables, the domain switch, the channel list
 *    (one channel at a time here: the caller resets at each change of
 *    channel or width) and ath_dbg are left out;
 *  - storage: a ring per type instead of the shared pools of pulse_elem, and
 *    an array of sequences per type, of a size fixed at creation, instead of
 *    pri_sequence objects allocated with GFP_ATOMIC; a full array is handled
 *    like an allocation failure of the original (reset of that type),
 *    counted. The order of the sequences may differ from the list of the
 *    original: only which matching sequence is reported can differ, not
 *    whether a detection happens;
 *  - counters of the rejected pulses (out of width, too close) per type;
 *  - J9 pass 3b: a count of work units ("steps": one per pulse of the queue
 *    looked at, one per sequence looked at) and, per type, the most
 *    sequences alive since a lot mark; both only count, they change nothing.
 */

#include <linux/kernel.h>
#include <linux/slab.h>

#include "ac_dfs.h"

/* tolerated deviation of radar time stamp in usecs on both sides */
#define PRI_TOLERANCE	16

struct radar_detector_specs {
	u8 type_id;
	u8 width_min;
	u8 width_max;
	u16 pri_min;
	u16 pri_max;
	u8 num_pri;
	u8 ppb;
	u8 ppb_thresh;
	u8 max_pri_tolerance;
	bool chirp;
};

/* percentage on ppb threshold to trigger detection */
#define MIN_PPB_THRESH	50
#define PPB_THRESH_RATE(PPB, RATE) ((PPB * RATE + 100 - RATE) / 100)
#define PPB_THRESH(PPB) PPB_THRESH_RATE(PPB, MIN_PPB_THRESH)
#define PRF2PRI(PRF) ((1000000 + PRF / 2) / PRF)
/* percentage of pulse width tolerance */
#define WIDTH_TOLERANCE 5
#define WIDTH_LOWER(X) ((X*(100-WIDTH_TOLERANCE)+50)/100)
#define WIDTH_UPPER(X) ((X*(100+WIDTH_TOLERANCE)+50)/100)

#define ETSI_PATTERN(ID, WMIN, WMAX, PMIN, PMAX, PRF, PPB, CHIRP)	\
{								\
	ID, WIDTH_LOWER(WMIN), WIDTH_UPPER(WMAX),		\
	(PRF2PRI(PMAX) - PRI_TOLERANCE),			\
	(PRF2PRI(PMIN) * PRF + PRI_TOLERANCE), PRF, PPB * PRF,	\
	PPB_THRESH(PPB), PRI_TOLERANCE,	CHIRP			\
}

/* radar types as defined by ETSI EN-301-893 v1.5.1 */
static const struct radar_detector_specs etsi_radar_ref_types_v15[] = {
	ETSI_PATTERN(0,  0,  1,  700,  700, 1, 18, false),
	ETSI_PATTERN(1,  0,  5,  200, 1000, 1, 10, false),
	ETSI_PATTERN(2,  0, 15,  200, 1600, 1, 15, false),
	ETSI_PATTERN(3,  0, 15, 2300, 4000, 1, 25, false),
	ETSI_PATTERN(4, 20, 30, 2000, 4000, 1, 20, false),
	ETSI_PATTERN(5,  0,  2,  300,  400, 3, 10, false),
	ETSI_PATTERN(6,  0,  2,  400, 1200, 3, 15, false),
};

static_assert(ARRAY_SIZE(etsi_radar_ref_types_v15) == AC_DFS_NTYPES);

/* largest ppb of the table is 15 * 3: queue of 2 * ppb, plus one */
#define AC_DFS_QLEN	96

struct pri_sequence {
	u32 pri;
	u32 dur;
	u32 count;
	u32 count_falses;
	u64 first_ts;
	u64 last_ts;
	u64 deadline_ts;
};

struct pri_detector {
	const struct radar_detector_specs *rs;
	u64 last_ts;
	/* pulse queue: q[newest] is the newest, count entries back from it */
	u64 q[AC_DFS_QLEN];
	u32 newest;
	u32 count;
	u32 max_count;
	u32 window_size;
	struct pri_sequence *seq;
	u32 nseq, seq_cap;
	u32 lot_peak;		/* most sequences alive since the lot mark */
	u64 *steps;		/* work units of the whole detector */
	struct brcms_ac_dfs_type_stats st;
};

struct brcms_ac_dfs {
	u64 last_pulse_ts;
	u32 backwards;
	u64 steps;
	struct pri_detector pd[AC_DFS_NTYPES];
};

/* i-th pulse of the queue, 0 = newest (head of the list of the original) */
static u64 pq_at(const struct pri_detector *pde, u32 i)
{
	return pde->q[(pde->newest + AC_DFS_QLEN - i) % AC_DFS_QLEN];
}

/*
 * pde_get_multiple() - get number of multiples considering a given tolerance
 * Return value: factor if abs(val - factor*fraction) <= tolerance, 0 otherwise
 */
static u32 pde_get_multiple(u32 val, u32 fraction, u32 tolerance)
{
	u32 remainder;
	u32 factor;
	u32 delta;

	if (fraction == 0)
		return 0;

	delta = (val < fraction) ? (fraction - val) : (val - fraction);

	if (delta <= tolerance)
		/* val and fraction are within tolerance */
		return 1;

	factor = val / fraction;
	remainder = val % fraction;
	if (remainder > tolerance) {
		/* no exact match */
		if ((fraction - remainder) <= tolerance)
			/* remainder is within tolerance */
			factor++;
		else
			factor = 0;
	}
	return factor;
}

/* drop the oldest pulse (tail of the list of the original) */
static bool pulse_queue_dequeue(struct pri_detector *pde)
{
	if (pde->count)
		pde->count--;
	return pde->count > 0;
}

/* remove pulses older than window */
static void pulse_queue_check_window(struct pri_detector *pde)
{
	u64 min_valid_ts;

	/* there is no delta time with less than 2 pulses */
	if (pde->count < 2)
		return;

	if (pde->last_ts <= pde->window_size)
		return;

	min_valid_ts = pde->last_ts - pde->window_size;
	while (pde->count) {
		if (pq_at(pde, pde->count - 1) >= min_valid_ts)
			return;
		pulse_queue_dequeue(pde);
	}
}

static void pulse_queue_enqueue(struct pri_detector *pde, u64 ts)
{
	pde->newest = (pde->newest + 1) % AC_DFS_QLEN;
	pde->q[pde->newest] = ts;
	pde->count++;
	pde->last_ts = ts;
	pulse_queue_check_window(pde);
	if (pde->count >= pde->max_count)
		pulse_queue_dequeue(pde);
}

static bool pseq_handler_create_sequences(struct pri_detector *pde,
					  u64 ts, u32 min_count)
{
	u32 i, j;

	for (i = 0; i < pde->count; i++) {
		struct pri_sequence ps;
		u32 tmp_false_count;
		u64 min_valid_ts;
		u64 p_ts = pq_at(pde, i);
		u32 delta_ts = ts - p_ts;

		(*pde->steps)++;

		if (delta_ts < pde->rs->pri_min)
			/* ignore too small pri */
			continue;

		if (delta_ts > pde->rs->pri_max)
			/* stop on too large pri (sorted list) */
			break;

		/* build a new sequence with new potential pri */
		ps.count = 2;
		ps.count_falses = 0;
		ps.first_ts = p_ts;
		ps.last_ts = ts;
		/* GET_PRI_TO_USE of the original */
		ps.pri = pde->rs->pri_min + PRI_TOLERANCE ==
			 pde->rs->pri_max - PRI_TOLERANCE ?
			 pde->rs->pri_min + PRI_TOLERANCE : (u32)(ts - p_ts);
		ps.dur = ps.pri * (pde->rs->ppb - 1)
				+ 2 * pde->rs->max_pri_tolerance;

		tmp_false_count = 0;
		min_valid_ts = ts - ps.dur;
		/* check which past pulses are candidates for new sequence */
		for (j = i + 1; j < pde->count; j++) {
			u64 p2_ts = pq_at(pde, j);
			u32 factor;

			(*pde->steps)++;

			if (p2_ts < min_valid_ts)
				/* stop on crossing window border */
				break;
			/* check if pulse match (multi)PRI */
			factor = pde_get_multiple(ps.last_ts - p2_ts, ps.pri,
						  pde->rs->max_pri_tolerance);
			if (factor > 0) {
				ps.count++;
				ps.first_ts = p2_ts;
				/*
				 * on match, add the intermediate falses
				 * and reset counter
				 */
				ps.count_falses += tmp_false_count;
				tmp_false_count = 0;
			} else {
				/* this is a potential false one */
				tmp_false_count++;
			}
		}
		if (ps.count <= min_count)
			/* did not reach minimum count, drop sequence */
			continue;

		/* this is a valid one, add it */
		ps.deadline_ts = ps.first_ts + ps.dur;
		if (pde->nseq >= pde->seq_cap) {
			/* the allocation failure of the original */
			pde->st.seq_full++;
			return false;
		}
		pde->seq[pde->nseq++] = ps;
		if (pde->nseq > pde->st.seq_max)
			pde->st.seq_max = pde->nseq;
		if (pde->nseq > pde->lot_peak)
			pde->lot_peak = pde->nseq;
	}
	return true;
}

/* check new ts and add to all matching existing sequences */
static u32
pseq_handler_add_to_existing_seqs(struct pri_detector *pde, u64 ts)
{
	u32 max_count = 0;
	u32 i = 0;

	while (i < pde->nseq) {
		struct pri_sequence *ps = &pde->seq[i];
		u32 delta_ts;
		u32 factor;

		(*pde->steps)++;
		/* first ensure that sequence is within window */
		if (ts > ps->deadline_ts) {
			*ps = pde->seq[--pde->nseq];
			continue;
		}

		delta_ts = ts - ps->last_ts;
		factor = pde_get_multiple(delta_ts, ps->pri,
					  pde->rs->max_pri_tolerance);
		if (factor > 0) {
			ps->last_ts = ts;
			ps->count++;

			if (max_count < ps->count)
				max_count = ps->count;
		} else {
			ps->count_falses++;
		}
		i++;
	}
	return max_count;
}

static struct pri_sequence *
pseq_handler_check_detection(struct pri_detector *pde)
{
	u32 i;

	for (i = 0; i < pde->nseq; i++) {
		struct pri_sequence *ps = &pde->seq[i];

		(*pde->steps)++;
		/*
		 * we assume to have enough matching confidence if we
		 * 1) have enough pulses
		 * 2) have more matching than false pulses
		 */
		if ((ps->count >= pde->rs->ppb_thresh) &&
		    (ps->count * pde->rs->num_pri >= ps->count_falses))
			return ps;
	}
	return NULL;
}

/* free pulse queue and sequences list */
static void pri_detector_reset(struct pri_detector *pde, u64 ts)
{
	pde->nseq = 0;
	pde->count = 0;
	pde->last_ts = ts;
}

static struct pri_sequence *pri_detector_add_pulse(struct pri_detector *de,
						   u64 ts, u8 width, bool chirp)
{
	u32 max_updated_seq;
	struct pri_sequence *ps;
	const struct radar_detector_specs *rs = de->rs;

	/* ignore pulses not within width range */
	if ((rs->width_min > width) || (rs->width_max < width)) {
		de->st.width_out++;
		return NULL;
	}

	if ((ts - de->last_ts) < rs->max_pri_tolerance) {
		/* if delta to last pulse is too short, don't use this pulse */
		de->st.too_close++;
		return NULL;
	}
	/* radar detector spec needs chirp, but not detected */
	if (rs->chirp && rs->chirp != chirp)
		return NULL;

	de->st.taken++;
	de->last_ts = ts;

	max_updated_seq = pseq_handler_add_to_existing_seqs(de, ts);

	if (!pseq_handler_create_sequences(de, ts, max_updated_seq)) {
		pri_detector_reset(de, ts);
		return NULL;
	}

	ps = pseq_handler_check_detection(de);

	if (ps == NULL)
		pulse_queue_enqueue(de, ts);

	return ps;
}

struct brcms_ac_dfs *brcms_ac_dfs_create(u32 seq_max)
{
	struct brcms_ac_dfs *d;
	int i;

	d = kzalloc(sizeof(*d), GFP_KERNEL);
	if (!d)
		return NULL;
	for (i = 0; i < AC_DFS_NTYPES; i++) {
		struct pri_detector *de = &d->pd[i];
		const struct radar_detector_specs *rs =
			&etsi_radar_ref_types_v15[i];

		de->rs = rs;
		de->steps = &d->steps;
		de->window_size = rs->pri_max * rs->ppb * rs->num_pri;
		de->max_count = rs->ppb * 2;
		de->newest = AC_DFS_QLEN - 1;
		de->seq_cap = seq_max;
		de->seq = kvcalloc(seq_max, sizeof(*de->seq), GFP_KERNEL);
		if (!de->seq) {
			brcms_ac_dfs_destroy(d);
			return NULL;
		}
	}
	return d;
}

void brcms_ac_dfs_destroy(struct brcms_ac_dfs *d)
{
	int i;

	if (!d)
		return;
	for (i = 0; i < AC_DFS_NTYPES; i++)
		kvfree(d->pd[i].seq);
	kfree(d);
}

/* channel_detector_reset() of the original, at a new channel or time base */
void brcms_ac_dfs_reset(struct brcms_ac_dfs *d)
{
	int i;

	d->last_pulse_ts = 0;
	for (i = 0; i < AC_DFS_NTYPES; i++)
		pri_detector_reset(&d->pd[i], 0);
}

/* dpd_add_pulse() of the original; ts and width in us */
bool brcms_ac_dfs_add(struct brcms_ac_dfs *d, u64 ts, u8 width, bool chirp,
		      struct brcms_ac_dfs_hit *hit)
{
	int i;

	/* reset detector on time stamp wraparound */
	if (ts < d->last_pulse_ts) {
		d->backwards++;
		for (i = 0; i < AC_DFS_NTYPES; i++)
			pri_detector_reset(&d->pd[i], d->last_pulse_ts);
	}
	d->last_pulse_ts = ts;

	/* do type individual pattern matching */
	for (i = 0; i < AC_DFS_NTYPES; i++) {
		struct pri_detector *pd = &d->pd[i];
		struct pri_sequence *ps = pri_detector_add_pulse(pd, ts, width,
								 chirp);

		if (ps) {
			hit->type = pd->rs->type_id;
			hit->pri = ps->pri;
			hit->count = ps->count;
			hit->falses = ps->count_falses;
			pd->st.detections++;
			pri_detector_reset(pd, d->last_pulse_ts);
			return true;
		}
	}
	return false;
}

const struct brcms_ac_dfs_type_stats *
brcms_ac_dfs_stats(const struct brcms_ac_dfs *d, int i)
{
	return &d->pd[i].st;
}

u32 brcms_ac_dfs_backwards(const struct brcms_ac_dfs *d)
{
	return d->backwards;
}

u32 brcms_ac_dfs_seq_now(const struct brcms_ac_dfs *d, int i)
{
	return d->pd[i].nseq;
}

/* J9 pass 3b: work units since the creation */
u64 brcms_ac_dfs_steps(const struct brcms_ac_dfs *d)
{
	return d->steps;
}

/* J9 pass 3b: start of a lot; the peak of each type restarts from now */
void brcms_ac_dfs_lot_mark(struct brcms_ac_dfs *d)
{
	int i;

	for (i = 0; i < AC_DFS_NTYPES; i++)
		d->pd[i].lot_peak = d->pd[i].nseq;
}

/* J9 pass 3b: most sequences of type i alive since the lot mark */
u32 brcms_ac_dfs_lot_peak(const struct brcms_ac_dfs *d, int i)
{
	return d->pd[i].lot_peak;
}

/* J9 pass 3b: pulses in the queue of type i */
u32 brcms_ac_dfs_queued(const struct brcms_ac_dfs *d, int i)
{
	return d->pd[i].count;
}

void brcms_ac_dfs_clear_stats(struct brcms_ac_dfs *d)
{
	int i;

	d->backwards = 0;
	for (i = 0; i < AC_DFS_NTYPES; i++)
		memset(&d->pd[i].st, 0, sizeof(d->pd[i].st));
}

u8 brcms_ac_dfs_type_id(int i)
{
	return etsi_radar_ref_types_v15[i].type_id;
}

void brcms_ac_dfs_type_desc(int i, u8 *wmin, u8 *wmax, u16 *pmin, u16 *pmax,
			    u8 *ppb, u8 *thresh)
{
	const struct radar_detector_specs *rs = &etsi_radar_ref_types_v15[i];

	*wmin = rs->width_min;
	*wmax = rs->width_max;
	*pmin = rs->pri_min;
	*pmax = rs->pri_max;
	*ppb = rs->ppb;
	*thresh = rs->ppb_thresh;
}
