// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the radar sorting of the driver (not built into the package):
 * the ETSI pattern detector ported in ../src/brcmsmac/ac_dfs.c (pass 2) and
 * the filtering and guard of ../src/brcmsmac/ac_radar_filt.c (pass 3, clean-room spec
 * 36b §2.2, §4, F9). Build and run on the PC, from the package directory:
 *
 *   cc -O2 -Wall -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_dfs.c \
 *      src/brcmsmac/ac_radar_filt.c hosttest/dfs.c -lm -o /tmp/dfs
 *   /tmp/dfs [rate] [hours] [budget_us] [ns_per_step] [seq_max]
 *
 * Pulses are made in steps of 50 ns and cut into lots of 150 ms, as the
 * driver reads them; four detectors are fed as in the driver: raw and
 * filtered (P0 to P8), each continuous and "lot" (state dropped at each
 * lot), each behind its own guard G1 (120 s, first candidate dropped).
 *
 * Expected: the synthetic ETSI-like bursts (types 0, 1, 3 and 5; type 4
 * with a modulated pulse) give a candidate on every detector, kept by G1
 * when the burst comes again 60 s later; a burst of 0.25 us pulses falls
 * under P6 and a type 4 burst with a flat modulation under P1 on the
 * filtered detectors; beacons every 102.4 ms give nothing; random pulses
 * (Poisson, `rate` per second, 0 to 2 us, modulation -18 to 139) give the
 * rate of false candidates and of those G1 keeps, per detector.
 *
 * Pass 3b (time of a lot):
 *  - the budget of the driver (ac_radar_budget_us, per detector and per
 *    lot: past it the detector leaves the lot and its state is dropped) is
 *    applied here in work units of ac_dfs.c ("steps"), so that the result
 *    does not depend on the PC: budget_us * 1000 / ns_per_step steps, with
 *    ns_per_step the cost of a step on the board (J9-36-W, "ns a step");
 *    50 by default, to be replaced by the measure of the board;
 *  - every burst is run without and with the budget, alone and inside
 *    random pulses (`rate` per second, 2 s on each side): the candidates of
 *    the burst, per detector, must be the same (a "FAIL" line otherwise,
 *    and the exit code is the number of failures);
 *  - worst case: lots full of 127 pulses (and 128, the most a lot holds),
 *    random over the 150 ms or on a jittered grid, for 10 minutes, without
 *    then with the budget: most steps and time on the PC for a lot, most
 *    sequences per type, store full, lots over the budget.
 *
 * Pass 8, build with ac_radar_burst.c too:
 *
 *   cc -O2 -Wall -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_dfs.c \
 *      src/brcmsmac/ac_radar_filt.c src/brcmsmac/ac_radar_burst.c \
 *      hosttest/dfs.c -lm -o /tmp/dfs
 *
 *  - staggered radars (two or three PRIs in turn, ETSI types 5 and 6 of
 *    the table of Linux): a type 5 with two PRIs, a type 6 with two and
 *    with three, besides the three-PRI type 5 of pass 2;
 *  - the journal of the bursts of the driver (filtered pulses, cut over
 *    75 ms, from 5 pulses) fed as in the driver: without random pulses,
 *    every burst of the bursts that P0..P8 keep gives one entry per repeat
 *    whose most frequent gaps hold each PRI (within 6.4 us), and the
 *    bursts P0..P8 remove (0.25 us, flat type 4) and the beacons give none
 *    ("FAIL" lines otherwise, counted in the exit code); with random
 *    pulses the entries are printed.
 */
#include <math.h>
#include <time.h>
#include "ac_dfs.h"
#include "ac_radar_filt.h"
#include "ac_radar_burst.h"

#define LOT_STEPS	3000000ULL	/* 150 ms in 50 ns steps */
#define NWAY		4
#define MAXLOT		512
#define LOTCAP		128		/* a lot holds 128 pulses at most */
#define MAXEV		40000

static const char *const wname[NWAY] = {
	"raw", "filtered", "raw, lot", "filtered, lot",
};

struct way {
	struct brcms_ac_dfs *d;
	struct brcms_ac_rf_guard g;
	long cand, in_win;
	long det[AC_DFS_NTYPES];
	long over, over_pulses;
	u64 steps_max, steps_all;
	double us_max, ns_all;
	u32 peak[AC_DFS_NTYPES];	/* at the lot with the most steps */
	long lots;
};

static struct way ways[NWAY];
static struct brcms_ac_rf_stats fst;
static struct brcms_ac_rf_pulse lot[MAXLOT], flot[MAXLOT];
static int lot_n;
static u64 lot_end;
static int lot_cap = LOTCAP;
static u64 budget_steps;		/* 0: no budget */
static u64 win_lo[2], win_hi[2];	/* instants of the bursts */
static int failures;

/* Pass 8: journal of the bursts, as ac_radar_bursts() of the driver */
#define NJ		64
static struct brcms_ac_rb rb;
static struct brcms_ac_rb_rec jrec[NJ];
static int jn;
static u32 jquiet_ms;

static void jput(const struct brcms_ac_rb_rec *r)
{
	if (jn < NJ)
		jrec[jn++] = *r;
}

static void jflush(void)
{
	struct brcms_ac_rb_rec r;

	if (brcms_ac_rb_flush(&rb, &r))
		jput(&r);
	jquiet_ms = 0;
}

static void jfeed(const struct brcms_ac_rf_pulse *p, int n)
{
	struct brcms_ac_rb_rec r;

	if (n <= 0) {
		jquiet_ms += 150;
		if (rb.n && jquiet_ms >= 75)
			jflush();
		return;
	}
	jquiet_ms = 0;
	for (int i = 0; i < n; i++)
		if (brcms_ac_rb_add(&rb, &p[i], &r))
			jput(&r);
}

static double now_ns(void)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	return ts.tv_sec * 1e9 + ts.tv_nsec;
}

static void ways_reset(bool all)
{
	for (int v = 0; v < NWAY; v++) {
		brcms_ac_dfs_reset(ways[v].d);
		if (all) {
			struct brcms_ac_dfs *d = ways[v].d;

			memset(&ways[v], 0, sizeof(ways[v]));
			ways[v].d = d;
			brcms_ac_dfs_clear_stats(d);
		}
	}
	memset(&fst, 0, sizeof(fst));
	memset(win_lo, 0, sizeof(win_lo));
	memset(win_hi, 0, sizeof(win_hi));
	lot_n = 0;
	lot_end = 0;
	brcms_ac_rb_init(&rb, 1500000, 5);	/* 75 ms, 5 pulses */
	jn = 0;
	jquiet_ms = 0;
}

static void give(int v, const struct brcms_ac_rf_pulse *p)
{
	struct brcms_ac_dfs_hit h;
	u32 w = p->dur / 20;

	if (w > 255)
		w = 255;
	if (brcms_ac_dfs_add(ways[v].d, p->t / 20, w, false, &h)) {
		ways[v].cand++;
		if (h.type < AC_DFS_NTYPES)
			ways[v].det[h.type]++;
		brcms_ac_rf_guard(&ways[v].g, p->t / 20000000ULL);
		for (int k = 0; k < 2; k++)
			if (p->t >= win_lo[k] && p->t < win_hi[k])
				ways[v].in_win++;
	}
}

/* ac_radar_feed of the driver, the budget counted in steps */
static void feed(int v, const struct brcms_ac_rf_pulse *p, int n)
{
	struct way *w = &ways[v];
	u64 s0 = brcms_ac_dfs_steps(w->d), s;
	double t0 = now_ns(), dt;
	int i;

	brcms_ac_dfs_lot_mark(w->d);
	for (i = 0; i < n; i++) {
		if (budget_steps && i &&
		    brcms_ac_dfs_steps(w->d) - s0 > budget_steps)
			break;
		give(v, &p[i]);
	}
	dt = now_ns() - t0;
	s = brcms_ac_dfs_steps(w->d) - s0;
	w->lots++;
	w->steps_all += s;
	w->ns_all += dt;
	if (s > w->steps_max) {
		w->steps_max = s;
		for (int k = 0; k < AC_DFS_NTYPES; k++)
			w->peak[k] = brcms_ac_dfs_lot_peak(w->d, k);
	}
	if (dt / 1000 > w->us_max)
		w->us_max = dt / 1000;
	if (i < n) {
		brcms_ac_dfs_reset(w->d);
		w->over++;
		w->over_pulses += n - i;
	}
}

/* One lot of 150 ms, as ac_radar_sort_lot does it (one way after another) */
static void lot_flush(void)
{
	int nf;

	if (!lot_n) {
		jfeed(NULL, 0);		/* pass 8: 150 ms of silence */
		return;
	}
	brcms_ac_dfs_reset(ways[2].d);
	brcms_ac_dfs_reset(ways[3].d);
	memcpy(flot, lot, lot_n * sizeof(lot[0]));
	nf = brcms_ac_rf_lot(flot, lot_n, &fst);
	feed(0, lot, lot_n);
	feed(1, flot, nf);
	feed(2, lot, lot_n);
	feed(3, flot, nf);
	jfeed(flot, nf);		/* pass 8: filtered pulses, as the driver */
	lot_n = 0;
}

/* Pulses in increasing time; the lots are cut on a fixed grid of 150 ms */
static void pulse(u64 t, u32 dur, s16 fm)
{
	if (!lot_end)
		lot_end = (t / LOT_STEPS + 1) * LOT_STEPS;
	while (t >= lot_end) {
		lot_flush();
		lot_end += LOT_STEPS;
	}
	if (lot_n < lot_cap) {
		lot[lot_n].t = t;
		lot[lot_n].dur = dur;
		lot[lot_n].fm = fm;
		lot_n++;
	}
}

static void finish(void)
{
	lot_flush();
	jflush();
}

static void show(const char *name)
{
	printf("%s:\n", name);
	for (int v = 0; v < NWAY; v++)
		printf("  %-14s candidates %ld (in the bursts %ld), kept by G1 %u, dropped as first %u, dropped (old) %u; most steps in a lot %llu, over the budget %ld\n",
		       wname[v], ways[v].cand, ways[v].in_win, ways[v].g.kept,
		       ways[v].g.first, ways[v].g.old,
		       (unsigned long long)ways[v].steps_max, ways[v].over);
}

/* Events of a test, sorted by instant before they are given */
struct ev {
	u64 t;
	u32 dur;
	s16 fm;
};

static struct ev evs[MAXEV];
static int nev;

static int ev_cmp(const void *a, const void *b)
{
	const struct ev *x = a, *y = b;

	return x->t < y->t ? -1 : x->t > y->t;
}

static void ev_add(u64 t, u32 dur, s16 fm)
{
	if (nev < MAXEV)
		evs[nev++] = (struct ev){ t, dur, fm };
}

/* Poisson pulses at `rate` per second over [t0, t1), 0 to 2 us */
static void noise(double rate, u64 t0, u64 t1)
{
	double s = t0 / 20e6;

	for (;;) {
		s += -log((rand() + 1.0) / ((double)RAND_MAX + 2)) / rate;
		if ((u64)(s * 20e6) >= t1)
			break;
		ev_add((u64)(s * 20e6), rand() % 41, (s16)(rand() % 158) - 18);
	}
}

struct res {
	long cand[NWAY], kept[NWAY], in_win[NWAY], over[NWAY];
	u64 steps_max[NWAY];
};

/*
 * A burst (PRIs in us, width in steps), started 10 ms into a lot, then the
 * same burst 60 s later; inside random pulses if rate > 0. Run once with
 * the budget given (budget_steps), results in *out.
 */
static void burst_run(const int *pri, int npri, int n, u32 dur, s16 fm,
		      double rate, struct res *out)
{
	ways_reset(true);
	nev = 0;
	srand(11);
	for (int rep = 0; rep < 2; rep++) {
		u64 t = (u64)(100 + 60 * rep) * 20000000ULL;

		t = (t / LOT_STEPS + 1) * LOT_STEPS + 200000;
		win_lo[rep] = t;
		if (rate > 0)
			noise(rate, t - 40000000ULL, t + 40000000ULL);
		for (int i = 0; i < n; i++) {
			ev_add(t, dur, fm);
			t += (u64)pri[i % npri] * 20;
		}
		win_hi[rep] = t + LOT_STEPS;
	}
	qsort(evs, nev, sizeof(evs[0]), ev_cmp);
	for (int i = 0; i < nev; i++)
		pulse(evs[i].t, evs[i].dur, evs[i].fm);
	finish();
	for (int v = 0; v < NWAY; v++) {
		out->cand[v] = ways[v].cand;
		out->kept[v] = ways[v].g.kept;
		out->in_win[v] = ways[v].in_win;
		out->over[v] = ways[v].over;
		out->steps_max[v] = ways[v].steps_max;
	}
}

/*
 * Pass 8: the journal of the last run. jexpect 1: without random pulses,
 * one entry per repeat, whose three most frequent gaps hold every PRI of
 * the burst within 128 steps; 0: no entry; -1: printed only.
 */
static int jexpect = -1;

static void journal(const int *pri, int npri, double rate)
{
	int k, i, j, found;

	for (i = 0; i < jn; i++) {
		const struct brcms_ac_rb_rec *r = &jrec[i];

		if (rate > 0 && i >= 6) {
			printf("  journal: %d more entries\n", jn - i);
			break;
		}
		printf("  journal: %u pulses over %.1f us, duration %u/%u/%u steps, modulation %d..%d, gaps %.2f us x%u, %.2f us x%u, %.2f us x%u of %u, %.1f ms since the previous one%s\n",
		       r->n, r->span / 20.0, r->dur_min, r->dur_med, r->dur_max,
		       r->fm_min, r->fm_max, r->gap[0] / 20.0, r->gap_n[0],
		       r->gap[1] / 20.0, r->gap_n[1], r->gap[2] / 20.0,
		       r->gap_n[2], r->gaps, r->since / 20000.0,
		       r->cut ? " (cut)" : "");
	}
	if (rate > 0 || jexpect < 0)
		return;
	if (!jexpect) {
		if (jn) {
			printf("  FAIL journal: %d entries, none expected\n", jn);
			failures++;
		}
		return;
	}
	if (jn != 2) {
		printf("  FAIL journal: %d entries, 2 expected (one per repeat)\n", jn);
		failures++;
		return;
	}
	for (i = 0; i < jn; i++)
		for (k = 0; k < npri; k++) {
			found = 0;
			for (j = 0; j < AC_RB_NGAP; j++)
				if (jrec[i].gap_n[j] &&
				    llabs((long long)jrec[i].gap[j] - pri[k] * 20LL) <= AC_RB_TOL)
					found = 1;
			if (!found) {
				printf("  FAIL journal: entry %d does not give the PRI %d us among its gaps\n",
				       i, pri[k]);
				failures++;
			}
		}
}

/* Without, then with the budget: the candidates of the burst must not move */
static void burst(const char *name, const int *pri, int npri, int n,
		  u32 dur, s16 fm, double rate, u64 budget)
{
	struct res off, on;
	char title[200];

	budget_steps = 0;
	burst_run(pri, npri, n, dur, fm, rate, &off);
	budget_steps = budget;
	burst_run(pri, npri, n, dur, fm, rate, &on);
	if (rate > 0)
		snprintf(title, sizeof(title), "%s, inside %.0f random pulses per s", name, rate);
	else
		snprintf(title, sizeof(title), "%s", name);
	show(title);
	journal(pri, npri, rate);
	for (int v = 0; v < NWAY; v++)
		if (on.in_win[v] != off.in_win[v] || on.kept[v] != off.kept[v]) {
			printf("  FAIL %s: with the budget %ld candidates in the bursts and %ld kept, without %ld and %ld (most steps in a lot %llu, budget %llu)\n",
			       wname[v], on.in_win[v], on.kept[v], off.in_win[v],
			       off.kept[v], (unsigned long long)off.steps_max[v],
			       (unsigned long long)budget);
			failures++;
		}
}

/*
 * Worst case: `lots` lots of `per` pulses each, random over the lot
 * (grid = 0) or on a grid of 150 ms / per with +-20 us of jitter, widths 0
 * to 2 us, modulation -18 to 139
 */
static void worst(const char *name, int per, int lots, bool grid,
		  double ns_per_step)
{
	u64 base = 100 * LOT_STEPS;
	int saved = lot_cap;

	ways_reset(true);
	lot_cap = LOTCAP;
	srand(7);
	for (int l = 0; l < lots; l++) {
		u64 t0 = base + (u64)l * LOT_STEPS;

		nev = 0;
		for (int i = 0; i < per; i++) {
			u64 off;

			if (grid)
				off = (u64)i * (LOT_STEPS / per) + 400 +
				      rand() % 800;
			else
				off = (u64)rand() % LOT_STEPS;
			ev_add(t0 + off, rand() % 41, (s16)(rand() % 158) - 18);
		}
		qsort(evs, nev, sizeof(evs[0]), ev_cmp);
		for (int i = 0; i < nev; i++)
			pulse(evs[i].t, evs[i].dur, evs[i].fm);
	}
	finish();
	lot_cap = saved;
	printf("%s (%d lots, %s):\n", name, lots,
	       budget_steps ? "with the budget" : "no budget");
	for (int v = 0; v < NWAY; v++) {
		struct way *w = &ways[v];
		u32 full = 0, smax[AC_DFS_NTYPES];

		for (int k = 0; k < AC_DFS_NTYPES; k++) {
			const struct brcms_ac_dfs_type_stats *st =
				brcms_ac_dfs_stats(w->d, k);

			full += st->seq_full;
			smax[k] = st->seq_max;
		}
		printf("  %-14s most steps in a lot %llu (%.0f us on the board at %.0f ns a step), at most %.0f us on this PC (%.2f ns a step on average); sequences per type at that lot %u %u %u %u %u %u %u, at most %u %u %u %u %u %u %u; store full %u; over the budget %ld lots of %ld, pulses not given %ld; candidates %ld\n",
		       wname[v], (unsigned long long)w->steps_max,
		       w->steps_max * ns_per_step / 1000, ns_per_step, w->us_max,
		       w->steps_all ? w->ns_all / w->steps_all : 0,
		       w->peak[0], w->peak[1], w->peak[2], w->peak[3],
		       w->peak[4], w->peak[5], w->peak[6], smax[0], smax[1],
		       smax[2], smax[3], smax[4], smax[5], smax[6], full,
		       w->over, w->lots, w->over_pulses, w->cand);
	}
}

static void rules(void)
{
	printf("  filter: in %llu, left %llu;", (unsigned long long)fst.in,
	       (unsigned long long)fst.out);
	for (int k = 0; k < AC_RF_NRULE; k++)
		printf(" %s %llu;", brcms_ac_rf_rule_name[k],
		       (unsigned long long)fst.removed[k]);
	printf(" lots %u (under 5: %u)\n", fst.lots, fst.lots_small);
}

int main(int argc, char **argv)
{
	double rate = argc > 1 ? atof(argv[1]) : 400;
	double hours = argc > 2 ? atof(argv[2]) : 2;
	double budget_us = argc > 3 ? atof(argv[3]) : 5000;
	double ns_per_step = argc > 4 ? atof(argv[4]) : 50;
	int seq_max = argc > 5 ? atoi(argv[5]) : 512;
	u64 budget = ns_per_step > 0 ? (u64)(budget_us * 1000 / ns_per_step) : 0;
	static const int p0[] = { 1429 }, p1[] = { 1000 }, p3[] = { 300 },
		p4[] = { 400 }, p5[] = { 2600, 2900, 3100 }, pb[] = { 102400 };
	/* pass 8: staggered PRIs of ETSI types 5 (2500..3333) and 6 (833..1000) */
	static const int p5b[] = { 2600, 3100 }, p6a[] = { 860, 960 },
		p6b[] = { 840, 900, 980 };
	u64 t = 20000000ULL;	/* 1 s */

	for (int v = 0; v < NWAY; v++) {
		ways[v].d = brcms_ac_dfs_create(seq_max);
		if (!ways[v].d)
			return 1;
	}
	printf("budget %.0f us at %.1f ns a step: %llu steps per detector and per lot; %d sequences per type\n",
	       budget_us, ns_per_step, (unsigned long long)budget, seq_max);

	/* type 1 needs 5 pulses, type 0 9: a 700 Hz burst is seen as type 1 */
	for (int k = 0; k < 2; k++) {
		double r = k ? rate : 0;

		jexpect = 1;
		burst("ETSI type 0 burst (1 us, 700 Hz, 18)", p0, 1, 18, 20, 0, r, budget);
		burst("ETSI type 1 (1 us, 1000 Hz, 10)", p1, 1, 10, 20, 0, r, budget);
		burst("ETSI type 3 (10 us, 3333 Hz, 15)", p3, 1, 15, 200, 0, r, budget);
		burst("ETSI type 4 (25 us, 2500 Hz, 20, modulation 150)", p4, 1, 20, 500, 150, r, budget);
		burst("ETSI type 5 (1 us, three PRIs)", p5, 3, 30, 20, 0, r, budget);
		burst("ETSI type 5 (1 us, two PRIs 2600/3100 us, 30)", p5b, 2, 30, 20, 0, r, budget);
		burst("ETSI type 6 (1 us, two PRIs 860/960 us, 30)", p6a, 2, 30, 20, 0, r, budget);
		burst("ETSI type 6 (1 us, three PRIs 840/900/980 us, 45)", p6b, 3, 45, 20, 0, r, budget);
		jexpect = 0;
		burst("type 1 with 0.25 us pulses (filtered: must fall under P6)", p1, 1, 10, 5, 0, r, budget);
		burst("type 4 with modulation 0 (filtered: must fall under P1)", p4, 1, 20, 500, 0, r, budget);
		burst("beacons every 102.4 ms, 2 us (must not)", pb, 1, 50, 40, 0, r, budget);
		jexpect = -1;
	}

	/* pass 3b: worst cases, 10 minutes each, without then with the budget */
	for (int b = 0; b < 2; b++) {
		budget_steps = b ? budget : 0;
		worst("lots full of 127 random pulses", 127, 4000, false, ns_per_step);
		worst("lots full of 128 random pulses", 128, 4000, false, ns_per_step);
		worst("lots of 127 pulses on a jittered grid", 127, 4000, true, ns_per_step);
	}

	budget_steps = budget;
	ways_reset(true);
	srand(1);
	for (double s = 0; s < hours * 3600;) {
		double gap = -log((rand() + 1.0) / ((double)RAND_MAX + 2)) / rate;

		s += gap;
		t += (u64)(gap * 20e6);
		pulse(t, rand() % 41, (s16)(rand() % 158) - 18);
	}
	finish();
	printf("random %.0f/s for %.1f h, 0 to 40 steps (0 to 2 us), modulation -18..139, with the budget:\n",
	       rate, hours);
	for (int v = 0; v < NWAY; v++)
		printf("  %-14s candidates %ld (%.2f per hour; types 0..6: %ld %ld %ld %ld %ld %ld %ld), kept by G1 %u (%.2f per hour); most steps in a lot %llu, at most %.0f us on this PC, over the budget %ld\n",
		       wname[v], ways[v].cand, ways[v].cand / hours,
		       ways[v].det[0], ways[v].det[1], ways[v].det[2],
		       ways[v].det[3], ways[v].det[4], ways[v].det[5],
		       ways[v].det[6], ways[v].g.kept, ways[v].g.kept / hours,
		       (unsigned long long)ways[v].steps_max, ways[v].us_max,
		       ways[v].over);
	rules();
	for (int v = 0; v < NWAY; v++)
		brcms_ac_dfs_destroy(ways[v].d);
	printf("%d failure%s\n", failures, failures == 1 ? "" : "s");
	return failures;
}
