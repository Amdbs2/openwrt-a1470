// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: country table of the Apple firmware, read on the board,
 * and the target the original driver would give each chain.
 *
 * Specification of the a1470 project (clean room):
 * clean-room spec 31, with clean-room specs 23 §3.5 and 29 §3.7, and
 * project decisions of 21/11/2026.
 *
 * The block is a piece of the Apple kernel image of the board. It is read
 * from brcm/a1470/clm.bin, cut by the extractor of the project (clean-room spec 31
 * §3.1, way (a)); a larger file holding it is also taken (way (b)): the
 * header is searched by its mark in either case, and exactly one candidate
 * must pass the checks of §3.1 point 1. No value of the table is in this
 * file, and none is logged: only counts, comparisons and the targets.
 *
 * Closed by default: with ac_clm=0 nothing is read and nothing changes.
 * With ac_clm=1, every check of clean-room spec 31 §3.1 and §3.3 must pass, "EU"/45
 * must be found (apple-sku "ETSI", clean-room spec 23 §3.3), and the channel must be
 * computed for all its classes (§3.11 point 1); then the loop target of
 * each chain becomes the smaller of today's target and the high target of
 * the original driver under "EU"/45 (§3.9). The table can only lower a
 * target. Any anomaly: the table is not used and the log says why.
 *
 * The comb lists of 40 and 80 MHz below are the centre channel numbers of
 * 802.11 (clean-room spec 31 §3.4), not data of the table.
 *
 * Way (a) of Q31-2: when
 * the table is used for the channel, each frame is also lowered by the
 * per-frame attenuation of clean-room spec 16b (§2.1, §3.1): for the class of the
 * frame (clean-room spec 31 §3.7) and its rate code (clean-room spec 31 §3.3: family, chains,
 * streams), the largest gap over the chains between the retained loop
 * target and the target of the original driver for that code, in half dB,
 * rounded up, never under 0, at most the cap of clean-room spec 16b §3.1 step 2. It
 * goes into bits 10:3 of the second PHY control word of each rate block
 * (clean-room spec 15 §4.1, clean-room spec 16 §3.8), bits 8:3 of the word +0x0E of the twelve
 * classic rate entries (acks, CTS: clean-room spec 16b §2.2, §3.1 step 4) and bits
 * 10:3 of the beacon word 0x0CE (clean-room spec 19 §3.10). The field is an
 * attenuation: 0 is the level of today and no value can raise a frame.
 * Without the table for the channel, every attenuation is 0, as before.
 * Only counters of the attenuation applied are logged, by class of frame
 * and number of chains; never a limit of the table.
 *
 * Clean-room spec 32: rounding upward kept (§3.1, A1 counted); the
 * OFDM rate entries take the larger of the classes of 20 MHz and of the
 * full width, the CCK ones the class of 20 MHz (§3.2, M1), and the twelve
 * are rewritten at a change of the chains in service (§3.4, M2); the
 * decision of the original driver for the setting "in open loop" is
 * replayed and logged, not applied (§3.5 point 1, Z0); precautions of the
 * free driver (§3.6): a code whose effective target is at or under the
 * threshold of 0x641 + 6 qdB is not sent with the loop open (folded by
 * ac_xmit.c), and the loop opens only if the reference rate is above it
 * and no rate entry of the microcode is at or under it.
 */

#include <linux/debugfs.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static bool ac_clm;
module_param(ac_clm, bool, 0444);
MODULE_PARM_DESC(ac_clm,
		 "AC cores, J8 pass 3 (clean-room spec 31): read Apple's country table (brcm/a1470/clm.bin) and lower the loop target of each chain to the high target of the original driver under \"EU\"/45 when that one is lower, and lower each frame by the per-frame attenuation of its rate (clean-room spec 16b, pass 3b); never raises a target or a frame. Needs ac_tssi_idle for the targets. 0 = closed. Load time only");

#define CLM_FW		"brcm/a1470/clm.bin"
#define CLM_MARK	"CLM DATA\0\0"
#define CLM_MARK_LEN	10
#define CLM_HDR		104		/* header (§3.1) */
#define CLM_REG_LEN	64		/* registry (§3.2) */
#define CLM_WIN		65536		/* window after the header (§3.1 point 2) */
#define CLM_NCODE	178		/* rate codes (§3.3) */
#define CLM_NOV		0x80		/* "no limit" */
#define CLM_CAP		0x7f		/* common cap (clean-room spec 23 §3.4) */
#define CLM_SET_NONE	0x3ff
#define CLM_SET_MAIN	0x3fe
#define CLM_SET_DEL	0x3fd
#define CLM_MAXSET	1024		/* set numbers are 10 bits */
#define CLM_MAXRS	256		/* rate set numbers are one byte */
#define CLM_NSTART	48
#define CLM_DEF_LEN	9
#define CLM_RULE_LEN	7
#define CLM_BACKOFF	6		/* qdB (clean-room spec 23 §3.5 step 2) */
#define CLM_FLOOR	4		/* qdBm (clean-room spec 23 §3.5 step 5) */
#define CLM_NOCAP	0x7fff		/* code the board does not cap */

/* Registry words (§3.2) */
#define R_COMB2G	0x00
#define R_COMB5G	0x04
#define R_RANGES	0x08
#define R_RESTR		0x0c
#define R_RATES		0x14
#define R_KIND(k)	(0x18 + 4 * (k))
#define R_CDEFS		0x28
#define R_CCODES	0x2c
#define R_AGGR		0x30
#define R_FLAGS		0x34
#define R_SUB80		0x38
#define R_SUB160	0x3c

/* Groups of rate codes (§3.3): first, number, chains, family, beamforming */
enum { F_CCK, F_OFDM, F_MCS };
static const struct clm_grp {
	u8 first, n, chains, fam, bf;
} clm_grps[] = {
	{ 0, 4, 1, F_CCK, 0 }, { 4, 8, 1, F_OFDM, 0 }, { 12, 10, 1, F_MCS, 0 },
	{ 22, 4, 2, F_CCK, 0 }, { 26, 8, 2, F_OFDM, 0 }, { 34, 10, 2, F_MCS, 0 },
	{ 44, 10, 2, F_MCS, 0 }, { 54, 10, 2, F_MCS, 0 },
	{ 64, 4, 3, F_CCK, 0 }, { 68, 8, 3, F_OFDM, 0 }, { 76, 10, 3, F_MCS, 0 },
	{ 86, 10, 3, F_MCS, 0 }, { 96, 10, 3, F_MCS, 0 }, { 106, 10, 3, F_MCS, 0 },
	{ 116, 8, 2, F_OFDM, 1 }, { 124, 10, 2, F_MCS, 1 }, { 134, 8, 2, F_MCS, 1 },
	{ 142, 8, 3, F_OFDM, 1 }, { 150, 10, 3, F_MCS, 1 }, { 160, 10, 3, F_MCS, 1 },
	{ 170, 8, 3, F_MCS, 1 },
};

/* Combs of 40 and 80 MHz: centre channels of 802.11 (§3.4) */
static const u8 clm_c40_2g[] = { 3, 11, 1 };
static const u8 clm_c40_5g[] = { 38, 62, 8, 102, 142, 8, 151, 159, 8 };
static const u8 clm_c80_5g[] = { 42, 58, 16, 106, 138, 16, 155, 155, 16 };

struct clm_combs {
	const u8 *v;		/* triplets: first, last, step */
	unsigned int n;
};

struct brcms_ac_clm {
	u8 *b;			/* window, header at 0 */
	u32 len;
	u32 link;		/* link address of the header (0x2C) */
	u32 reg, flags;
	u32 starts[CLM_NSTART];
	unsigned int nstarts;
	bool starts_full;
	u32 comb[2], ncomb[2];	/* 20 MHz combs: 0 = 2.4 GHz, 1 = 5 GHz */
	u32 ranges, nranges;
	u32 rates;
	u32 rs_off[CLM_MAXRS];
	unsigned int nrs;
	u32 kind[4];		/* 0 = absent */
	u32 set_off[4][CLM_MAXSET];
	unsigned int nset[4];
	u32 cdefs, ncdef;
	u32 sub80, nsub80;	/* array of pairs, one per rule set */
	u32 naggr;
	unsigned int marks, cands;

	/* use on the board */
	bool ok;		/* every check passed, "EU"/45 found */
	const char *why;
	int eu, a0;		/* definitions, -1 if absent */

	/* last channel */
	u16 cs;
	bool cs_valid, cs_used;
	const char *cs_why;
	s16 apple[AC_NCHAIN], ours[AC_NCHAIN], kept[AC_NCHAIN];
	s16 w[3][AC_NCHAIN];
	const char *w_why[3];
	u8 wcentre[3];
	u32 uses, lowered, refused;

	/*
	 * Pass 3b: target of the original driver for each code, by chain and
	 * class (CLM_NOCAP: not computed), and the attenuation of each code
	 * by class, in half dB, read by the TX path (att_on false: all 0).
	 */
	s16 ct[AC_NCHAIN][3][CLM_NCODE];
	u8 att[3][CLM_NCODE];
	bool att_on;
	unsigned int natt[3];	/* ordinary codes attenuated, by class */
	/* counters of the main rate of each host frame: class, chains */
	struct {
		u32 n, natt;
		u64 sum;
		u8 max;
	} cnt[3][AC_NCHAIN];
	u32 cnt_nocode;		/* frames whose rate has no code (att 0) */
	u16 cnt_cs;		/* chanspec the counters belong to */

	/*
	 * Pass 3c (clean-room spec 32). thr: threshold of 0x641 at the build (0 =
	 * unknown: nothing may open); mk: lowest retained target of the
	 * chains; excl: code not sent with the loop open (§3.6 point 3);
	 * odd, odd_up, odd_cap: A1; zl: lowest limit of each code over the
	 * chains, capped by the board and raised to the floor (§3.5 point 1,
	 * CLM_NOCAP = no limit), for Z0 only; rt_low: rate entries of the
	 * microcode whose effective target is at or under threshold + 6.
	 */
	u8 thr;
	s16 mk;
	bool excl[3][CLM_NCODE];
	unsigned int nexcl[3], odd[3], odd_up[3], odd_cap[3];
	s16 zl[3][CLM_NCODE];
	bool z0_req;
	int z0_min;
	unsigned int z0_lt[2], z0_eq[2];	/* [0] ordinary, [1] beamforming */
	unsigned int rt_low;
	/* folds of the host frames, loop open: lower rate, reference, refused */
	u32 fold_main[3], fold_all[3];

	/*
	 * Pass 4: classes of frames computed for the channel t->cs (bit k for
	 * the class of 20 << k MHz) and the classes the width asks (clean-room spec 31
	 * §3.7: 20; 20 and 40; 20, 40 and 80).
	 */
	u8 cls_done, cls_want;
};

/* Margin over the threshold of clean-room spec 32 §3.6 points 2 and 3, qdB */
#define CLM_THR_MARGIN	6
#define CLM_NORD	116	/* ordinary codes: 0 to 115 (§3.3) */

/* ---------------------------------------------------------------------- */
/* Reading the block (§3.1, §3.2)                                          */
/* ---------------------------------------------------------------------- */

static u32 clm_le32(const struct brcms_ac_clm *t, u32 o)
{
	return get_unaligned_le32(t->b + o);
}

static u32 clm_regw(const struct brcms_ac_clm *t, u32 w)
{
	return clm_le32(t, t->reg + w);
}

/* 0: null pointer; 1: *o = relocated offset, in the window after the header; -1: outside */
static int clm_rel(const struct brcms_ac_clm *t, u32 p, u32 *o)
{
	u32 x;

	if (!p)
		return 0;
	x = p - t->link;
	if (x < CLM_HDR || x >= t->len)
		return -1;
	*o = x;
	return 1;
}

static void clm_start(struct brcms_ac_clm *t, u32 o)
{
	if (t->nstarts < CLM_NSTART)
		t->starts[t->nstarts++] = o;
	else
		t->starts_full = true;
}

/* End of the table at o: the nearest start after it, or the window end */
static u32 clm_end(const struct brcms_ac_clm *t, u32 o)
{
	u32 e = t->len;
	unsigned int i;

	for (i = 0; i < t->nstarts; i++)
		if (t->starts[i] > o && t->starts[i] < e)
			e = t->starts[i];
	return e;
}

static bool clm_bounded(const struct brcms_ac_clm *t, u32 o)
{
	return clm_end(t, o) < t->len;
}

/* Candidate header at h (§3.1 point 1) */
static bool clm_cand(const u8 *d, size_t size, size_t h)
{
	size_t len = min_t(size_t, size - h, CLM_WIN);
	u32 link, reg, fl;

	if (len < CLM_HDR + CLM_REG_LEN)
		return false;
	if (d[h + 8] || d[h + 9])
		return false;
	if (get_unaligned_le16(d + h + 10) != 10 ||
	    get_unaligned_le16(d + h + 12) != 0)
		return false;
	link = get_unaligned_le32(d + h + 0x2c);
	reg = get_unaligned_le32(d + h + 0x30) - link;
	if (reg < CLM_HDR || reg > len - CLM_REG_LEN)
		return false;
	fl = get_unaligned_le32(d + h + reg + R_FLAGS);
	return ((fl >> 8) & 0xff) == 0xb2 && (fl & 1);
}

/* First pass: every start of a table the registry designates */
static const char *clm_collect(struct brcms_ac_clm *t)
{
	static const u8 pairs[] = { R_COMB2G, R_COMB5G, R_CDEFS, R_CCODES,
				    R_AGGR, R_SUB80, R_SUB160 };
	u32 o, a, n, j, ri;
	unsigned int i;
	int r;

	clm_start(t, t->reg);
	for (i = 0; i < CLM_REG_LEN; i += 4) {
		if (i == R_FLAGS)
			continue;
		r = clm_rel(t, clm_regw(t, i), &o);
		if (r < 0)
			return "a pointer of the registry falls outside the window";
		if (r)
			clm_start(t, o);
	}
	for (i = 0; i < ARRAY_SIZE(pairs); i++) {
		if (clm_rel(t, clm_regw(t, pairs[i]), &o) <= 0)
			continue;
		if (o + 8 > t->len)
			return "a pair of the registry crosses the window end";
		n = clm_le32(t, o);
		if (!n)
			continue;
		r = clm_rel(t, clm_le32(t, o + 4), &a);
		if (r <= 0)
			return "the array of a pair is null or outside the window";
		clm_start(t, a);
		if (pairs[i] != R_SUB80)
			continue;
		if (n > 8 || a + 8 * n > t->len)
			return "too many rule sets of 80 MHz";
		for (j = 0; j < n; j++) {
			if (!clm_le32(t, a + 8 * j))
				continue;
			r = clm_rel(t, clm_le32(t, a + 8 * j + 4), &ri);
			if (r <= 0)
				return "a rule array of 80 MHz is null or outside the window";
			clm_start(t, ri);
		}
	}
	return t->starts_full ? "too many tables" : NULL;
}

/* A pair of the registry (count, array of elem bytes), within its tables */
static const char *clm_pair(const struct brcms_ac_clm *t, u32 w, u32 elem,
			    u32 maxn, bool need, u32 *n, u32 *arr)
{
	u32 o;
	int r = clm_rel(t, clm_regw(t, w), &o);

	*n = 0;
	*arr = 0;
	if (!r)
		return need ? "a pair the calculation needs is absent" : NULL;
	if (r < 0)
		return "a pointer of the registry falls outside the window";
	if (o + 8 > clm_end(t, o))
		return "a pair crosses the end of its table";
	*n = clm_le32(t, o);
	if (!*n)
		return NULL;
	if (*n > maxn)
		return "a count of a pair is too large";
	if (clm_rel(t, clm_le32(t, o + 4), arr) <= 0)
		return "the array of a pair is outside the window";
	if (*arr + *n * elem > clm_end(t, *arr))
		return "a count goes past the end of its table";
	return NULL;
}

static u16 clm_setnum(const u8 *d, int k)
{
	return d[3 + k] | ((d[7] >> (2 * k)) & 3) << 8;
}

/* One limit set of kind k from *pos (§3.3); maxrs: highest rate set used */
static const char *clm_walk_set(const struct brcms_ac_clm *t, int k, u32 *pos,
				u32 end, int *maxrs, unsigned int *radiated)
{
	const u8 *b = t->b;
	u32 p = *pos, i;
	unsigned int g = 0;
	u8 fl, cnt;

	if (k < 2) {
		if (p + 4 > end)
			return "a base set crosses the end of its table";
		p += 4 + 2 * b[p + 3];
		if (p > end)
			return "the header of a base set crosses the end of its table";
	}
	do {
		if (p + 2 > end)
			return "a group crosses the end of its table";
		fl = b[p];
		cnt = b[p + 1];
		if (fl & 0xc0)
			return "bits 7:6 of the flags of a group are not 0";
		if (fl & 0x30)
			return "records longer than 3 bytes";
		p += 2;
		if (p + 3 * cnt > end)
			return "records cross the end of their table";
		for (i = 0; i < cnt; i++, p += 3) {
			if (b[p] >= 0x80)
				return "a power of 0x80 or more";
			if (b[p + 1] >= t->nranges)
				return "a range number outside its table";
			*maxrs = max_t(int, *maxrs, b[p + 2]);
		}
		if ((fl & 2) && radiated)
			(*radiated)++;
		if (++g > 4096)
			return "too many groups in a set";
	} while (fl & 4);
	*pos = p;
	return NULL;
}

/* Second pass: forms of §3.1 points 2 to 4 and §3.3; NULL if all pass */
static const char *clm_check(struct brcms_ac_clm *t)
{
	const u8 *b = t->b;
	const char *why;
	u32 n, a, o, end, i, j, ri, nr;
	int k, maxrs = -1;
	unsigned int need[4] = {};
	u16 s;

	t->flags = clm_regw(t, R_FLAGS);
	why = clm_collect(t);
	if (why)
		return why;

	for (k = 0; k < 2; k++) {
		why = clm_pair(t, k ? R_COMB5G : R_COMB2G, 3, 64, true, &n, &a);
		if (why)
			return why;
		if (!n)
			return "no comb of 20 MHz";
		for (i = 0; i < n; i++)
			if (!b[a + 3 * i + 2] || b[a + 3 * i] > b[a + 3 * i + 1])
				return "a comb of 20 MHz has a null step or is reversed";
		t->comb[k] = a;
		t->ncomb[k] = n;
	}

	if (clm_rel(t, clm_regw(t, R_RANGES), &t->ranges) <= 0)
		return "no table of channel ranges";
	t->nranges = min_t(u32, (clm_end(t, t->ranges) - t->ranges) / 2, 256);
	if (!t->nranges)
		return "an empty table of channel ranges";
	if (clm_rel(t, clm_regw(t, R_RATES), &t->rates) <= 0)
		return "no table of rate sets";

	why = clm_pair(t, R_CDEFS, CLM_DEF_LEN, 255, true, &t->ncdef, &t->cdefs);
	if (why)
		return why;
	if (!t->ncdef)
		return "no country definition";
	why = clm_pair(t, R_AGGR, 1, 0x10000, false, &t->naggr, &a);
	if (why)
		return why;

	why = clm_pair(t, R_SUB80, 8, 8, false, &t->nsub80, &t->sub80);
	if (why)
		return why;
	for (j = 0; j < t->nsub80; j++) {
		nr = clm_le32(t, t->sub80 + 8 * j);
		if (!nr)
			continue;
		if (nr > 255 ||
		    clm_rel(t, clm_le32(t, t->sub80 + 8 * j + 4), &ri) <= 0 ||
		    ri + CLM_RULE_LEN * nr > clm_end(t, ri))
			return "a rule set of 80 MHz goes past the end of its table";
		for (i = 0; i < nr; i++) {
			o = ri + CLM_RULE_LEN * i;
			if (b[o] >= t->nranges)
				return "a rule of 80 MHz names a range outside its table";
			for (n = 1; n < CLM_RULE_LEN; n++)
				if (b[o + n] > 7)
					return "a mask of a rule of 80 MHz above 7";
		}
	}

	/* the limit sets every definition names, walked one after the other */
	for (i = 0; i < t->ncdef; i++) {
		for (k = 0; k < 4; k++) {
			s = clm_setnum(b + t->cdefs + CLM_DEF_LEN * i, k);
			if (s >= CLM_SET_DEL)
				continue;
			need[k] = max_t(unsigned int, need[k], s + 1u);
		}
	}
	for (k = 0; k < 4; k++) {
		if (!need[k])
			continue;
		if (need[k] > CLM_MAXSET)
			return "a set number is too large";
		if (clm_rel(t, clm_regw(t, R_KIND(k)), &t->kind[k]) <= 0)
			return "a table of limit sets a definition names is absent";
		o = t->kind[k];
		end = clm_end(t, o);
		for (i = 0; i < need[k]; i++) {
			t->set_off[k][i] = o;
			why = clm_walk_set(t, k, &o, end, &maxrs, NULL);
			if (why)
				return why;
		}
		t->nset[k] = need[k];
	}

	/* the rate sets the records name */
	o = t->rates;
	end = clm_end(t, o);
	for (i = 0; (int)i <= maxrs; i++) {
		if (o + 1 > end || o + 1 + b[o] > end)
			return "a rate set crosses the end of its table";
		t->rs_off[i] = o;
		for (j = 0; j < b[o]; j++)
			if (b[o + 1 + j] >= CLM_NCODE)
				return "a rate code of 178 or more";
		o += 1 + b[o];
	}
	t->nrs = maxrs + 1;
	return NULL;
}

/* Search and checks on a file holding the block; t->b is allocated */
static const char *clm_parse(struct brcms_ac_clm *t, const u8 *d, size_t size)
{
	size_t i, h = 0;

	t->marks = 0;
	t->cands = 0;
	for (i = 0; i + CLM_MARK_LEN <= size; i++) {
		const u8 *q = memchr(d + i, 'C', size - CLM_MARK_LEN + 1 - i);

		if (!q)
			break;
		i = q - d;
		if (memcmp(q, CLM_MARK, 8))
			continue;
		t->marks++;
		if (clm_cand(d, size, i)) {
			t->cands++;
			h = i;
		}
	}
	if (t->cands != 1)
		return t->cands ? "more than one candidate header" :
		       "no candidate header";
	t->len = min_t(size_t, size - h, CLM_WIN);
	t->b = kvmalloc(t->len, GFP_KERNEL);
	if (!t->b)
		return "no memory";
	memcpy(t->b, d + h, t->len);
	t->link = clm_le32(t, 0x2c);
	t->reg = clm_le32(t, 0x30) - t->link;
	return clm_check(t);
}

static int clm_find(const struct brcms_ac_clm *t, char c0, char c1, u8 rev)
{
	const u8 *d;
	u32 i;

	for (i = 0; i < t->ncdef; i++) {
		d = t->b + t->cdefs + CLM_DEF_LEN * i;
		if (d[0] == (u8)c0 && d[1] == (u8)c1 && d[2] == rev)
			return clm_setnum(d, 0) == CLM_SET_DEL ? -1 : (int)i;
	}
	return -1;
}

/* ---------------------------------------------------------------------- */
/* Ranges and combs (§3.4)                                                 */
/* ---------------------------------------------------------------------- */

static void clm_combs(const struct brcms_ac_clm *t, bool g2, int wi,
		      struct clm_combs *cl)
{
	cl->v = NULL;
	cl->n = 0;
	switch (wi) {
	case 0:
		cl->v = t->b + t->comb[g2 ? 0 : 1];
		cl->n = t->ncomb[g2 ? 0 : 1];
		break;
	case 1:
		cl->v = g2 ? clm_c40_2g : clm_c40_5g;
		cl->n = g2 ? ARRAY_SIZE(clm_c40_2g) / 3 : ARRAY_SIZE(clm_c40_5g) / 3;
		break;
	case 2:
		if (!g2) {
			cl->v = clm_c80_5g;
			cl->n = ARRAY_SIZE(clm_c80_5g) / 3;
		}
		break;
	default:
		break;		/* 160 MHz: out of scope */
	}
}

static bool clm_on_comb(const u8 *m, unsigned int c)
{
	return m[2] && c >= m[0] && c <= m[1] && !((c - m[0]) % m[2]);
}

/* §3.4: channel c in the range (first P, last D) for the comb list */
static bool clm_in(unsigned int P, unsigned int D, unsigned int c,
		   const struct clm_combs *cl)
{
	const u8 *cur = NULL, *nx;
	unsigned int i, hops;

	if (!c || c < P || c > D)
		return false;
	for (i = 0; i < cl->n && !cur; i++)			/* 2 */
		if (clm_on_comb(cl->v + 3 * i, P))
			cur = cl->v + 3 * i;
	if (!cur)
		return false;
	for (hops = 0; cur[1] < c; hops++) {			/* 3 */
		if (hops > cl->n)
			return false;
		nx = NULL;
		for (i = 0; i < cl->n; i++) {
			const u8 *m = cl->v + 3 * i;

			if (m[0] > cur[1] && (!nx || m[0] < nx[0]))
				nx = m;
		}
		if (!nx)
			return false;
		cur = nx;
	}
	return cur[2] && c >= cur[0] && !((c - cur[0]) % cur[2]);	/* 4 */
}

static bool clm_in_range(const struct brcms_ac_clm *t, unsigned int c, u8 rg,
			 const struct clm_combs *cl)
{
	return clm_in(t->b[t->ranges + 2 * rg], t->b[t->ranges + 2 * rg + 1], c,
		      cl);
}

/* ---------------------------------------------------------------------- */
/* Limits (§3.5 to §3.7)                                                   */
/* ---------------------------------------------------------------------- */

static bool clm_is_cck(unsigned int code)
{
	return code < 4 || (code >= 22 && code < 26) ||
	       (code >= 64 && code < 68);
}

static void clm_apply(const struct brcms_ac_clm *t, u8 rs, u8 val, u8 *out,
		      bool cck_only)
{
	u32 o = t->rs_off[rs];
	unsigned int j, code;

	for (j = 0; j < t->b[o]; j++) {
		code = t->b[o + 1 + j];
		if (cck_only && !clm_is_cck(code))
			continue;
		if (out[code] == CLM_NOV || val < out[code])
			out[code] = val;			/* 5, 6 */
	}
}

struct clm_q {
	u8 ch[4];	/* channel to search at 20, 40, 80, 160 MHz; 0 = none */
	u8 cck20;	/* 2.4 GHz rule of §3.5 point 7; 0 = none */
};

/* §3.5 for one query; out[] starts at "no limit" */
static const char *clm_limits(const struct brcms_ac_clm *t, u8 antgain,
			      int def, bool g2, const struct clm_q *q, u8 *out,
			      bool *found)
{
	const u8 *b = t->b, *d = b + t->cdefs + CLM_DEF_LEN * def;
	struct clm_combs cl;
	unsigned int i, val;
	int pass, k, wi;
	u32 p;
	u16 n;
	u8 fl, cnt;

	memset(out, CLM_NOV, CLM_NCODE);
	*found = false;
	for (pass = 0; pass < 2; pass++) {				/* 1 */
		k = (g2 ? 0 : 1) + 2 * pass;
		n = clm_setnum(d, k);
		if (n == CLM_SET_NONE)
			continue;
		if (n == CLM_SET_MAIN)
			return "set number 0x3fe (main table) without an additional table";
		if (n >= t->nset[k])
			return "set number not walked";
		p = t->set_off[k][n];
		if (k < 2)
			p += 4 + 2 * b[p + 3];
		do {
			fl = b[p];
			cnt = b[p + 1];
			p += 2;
			wi = (fl & 1) ? ((fl & 8) ? 3 : 1) : ((fl & 8) ? 2 : 0);
			clm_combs(t, g2, wi, &cl);			/* 2 */
			for (i = 0; i < cnt; i++, p += 3) {
				val = b[p];				/* 4 */
				if (fl & 2) {
					if (val < antgain)
						return "a radiated limit under the antenna gain";
					val -= antgain;
				}
				val = min_t(unsigned int, val, CLM_CAP);
				if (q->ch[wi] &&				/* 3 */
				    clm_in_range(t, q->ch[wi], b[p + 1], &cl)) {
					*found = true;
					clm_apply(t, b[p + 2], val, out, false);
				}
				if (!wi && q->cck20 &&				/* 7 */
				    clm_in_range(t, q->cck20, b[p + 1], &cl))
					clm_apply(t, b[p + 2], val, out, true);
			}
		} while (fl & 4);
	}
	return NULL;
}

/* §3.6: the rule of 80 MHz for the centre; *mask for sub-channel sub */
static const char *clm_rule(const struct brcms_ac_clm *t, int def, u8 centre,
			    int sub, u8 *mask)
{
	const u8 *d = t->b + t->cdefs + CLM_DEF_LEN * def;
	struct clm_combs cl;
	unsigned int k = d[8] & 7, i, nr;
	u32 ri;

	if (!k)
		return "the country has no rule set of 80 MHz";
	if (k - 1 >= t->nsub80)
		return "the rule set of the country does not exist";
	nr = clm_le32(t, t->sub80 + 8 * (k - 1));
	if (!nr)
		return "an empty rule set";
	clm_rel(t, clm_le32(t, t->sub80 + 8 * (k - 1) + 4), &ri);
	clm_combs(t, false, 2, &cl);
	for (i = 0; i < nr; i++) {
		if (clm_in_range(t, centre, t->b[ri + CLM_RULE_LEN * i], &cl)) {
			*mask = t->b[ri + CLM_RULE_LEN * i + sub];
			return NULL;
		}
	}
	return "no rule of 80 MHz holds the centre";
}

/* §3.6: limits of sub-channel sub of a channel of W MHz, centre c */
static const char *clm_sub(const struct brcms_ac_clm *t, u8 antgain, int def,
			   bool g2, int W, u8 c, int sub, u8 *out, bool *found)
{
	struct clm_q q = {};
	const char *why;
	u8 m = 0, c40, c20;

	if (W == 20) {
		q.ch[0] = c;
	} else if (W == 40) {
		q.ch[1] = c;
		if (sub && g2)
			q.cck20 = sub == 1 ? c - 2 : c + 2;
	} else if (!sub) {
		q.ch[2] = c;
	} else {
		why = clm_rule(t, def, c, sub, &m);
		if (why) {
			memset(out, CLM_NOV, CLM_NCODE);
			*found = false;
			return why;
		}
		c40 = (sub == 1 || sub == 3 || sub == 4) ? c - 4 : c + 4;
		c20 = sub == 3 ? c - 6 : sub == 4 ? c - 2 : sub == 5 ? c + 2 : c + 6;
		if ((m & 1) && sub >= 3)
			q.ch[0] = c20;
		if (m & 2)
			q.ch[1] = c40;
		if (m & 4)
			q.ch[2] = c;
		if (g2 && sub >= 3)
			q.cck20 = c20;
	}
	return clm_limits(t, antgain, def, g2, &q, out, found);
}

/* Limits of a channel by class of frame: 0 = 20 MHz, 1 = 40, 2 = 80 (§3.7) */
struct clm_chan {
	u8 lim[3][CLM_NCODE];
	bool has[3];
};

static int clm_cls(int W)
{
	return W == 80 ? 2 : W == 40 ? 1 : 0;
}

static const char *clm_chan(const struct brcms_ac_clm *t, u8 antgain, int def,
			    bool g2, int W, u8 c, u8 prim, struct clm_chan *r)
{
	const char *why;
	bool f;
	int sub;

	memset(r->has, 0, sizeof(r->has));
	why = clm_sub(t, antgain, def, g2, W, c, 0, r->lim[clm_cls(W)], &f);
	if (why || !f)
		return why ? why : "nothing for this channel";
	r->has[clm_cls(W)] = true;
	if (W == 20)
		return NULL;
	if (W == 40) {
		if (prim != c - 2 && prim != c + 2)
			return "primary not in the channel of 40 MHz";
		why = clm_sub(t, antgain, def, g2, 40, c, prim < c ? 1 : 2,
			      r->lim[0], &f);
		if (why || !f)
			return why ? why : "nothing for the frames of 20 MHz";
		r->has[0] = true;
		return NULL;
	}
	if (prim + 6 < c || prim > c + 6 || (prim + 6 - c) % 4)
		return "primary not in the channel of 80 MHz";
	why = clm_sub(t, antgain, def, g2, 80, c, prim < c ? 1 : 2, r->lim[1],
		      &f);
	if (why || !f)
		return why ? why : "nothing for the frames of 40 MHz";
	r->has[1] = true;
	sub = 3 + (prim + 6 - c) / 4;
	why = clm_sub(t, antgain, def, g2, 80, c, sub, r->lim[0], &f);
	if (why || !f)
		return why ? why : "nothing for the frames of 20 MHz";
	r->has[0] = true;
	return NULL;
}

/* ---------------------------------------------------------------------- */
/* Caps of the board by class (§3.8), targets (§3.9)                       */
/* ---------------------------------------------------------------------- */

struct clm_caps {
	s16 cck[4], ofdm[8], mcs[10];
	s16 maxp;			/* maxp of the chain */
};

static unsigned int clm_q4(u32 w, int i)
{
	return (w >> (4 * i)) & 0xf;
}

static int clm_s4(unsigned int v)
{
	v &= 0xf;
	return v >= 8 ? (int)v - 16 : (int)v;
}

static void clm_brick5(const struct brcms_ac_cal *cal, int kk, int wb,
		       s16 base, s16 *o, s16 *m)
{
	u32 w = wb == 20 ? cal->mcsbw205gpo[kk] : wb == 40 ?
		cal->mcsbw405gpo[kk] : cal->mcsbw805gpo[kk];
	int lr = clm_s4(clm_q4(cal->mcslr5gpo[kk], wb == 20 ? 0 : wb == 40 ? 1 : 2));
	int i;

	o[0] = base - 2 * clm_q4(w, 0);				/* 6, 9 */
	o[1] = o[0];
	o[2] = o[0] - 2 * lr;					/* 12, 18 */
	o[3] = o[2];
	for (i = 1; i <= 4; i++)				/* 24 to 54 */
		o[3 + i] = base - 2 * clm_q4(w, i);
	m[0] = base - 2 * clm_q4(w, 0);				/* MCS 0 */
	m[1] = m[0] - 2 * lr;					/* MCS 1, 2 */
	m[2] = m[1];
	for (i = 1; i <= 7; i++)				/* MCS 3 to VHT 9 */
		m[2 + i] = base - 2 * clm_q4(w, i);
}

/* Sub-channel offset: signed half dB, added (§3.8 "Briques") */
static void clm_offs(s16 *o, s16 *m, int lo, int hi)
{
	int i;

	if (o)
		for (i = 0; i < 8; i++)
			o[i] += 2 * (i < 6 ? lo : hi);
	if (m)
		for (i = 0; i < 10; i++)
			m[i] += 2 * (i < 5 ? lo : hi);
}

static const char *clm_caps(const struct brcms_ac_cal *cal, bool g2, int sub,
			    int ch, int W, int cls, bool edge, struct clm_caps *k)
{
	s16 base = 0x7fff, *all[3] = { k->cck, k->ofdm, k->mcs };
	static const u8 nall[3] = { 4, 8, 10 };
	int c, i, kk, sbq, lr;
	u32 lrw, hr, w;

	for (c = 0; c < 3; c++)
		for (i = 0; i < nall[c]; i++)
			all[c][i] = CLM_NOCAP;
	if (g2) {
		if (W != 20)
			return "2.4 GHz above 20 MHz not computed (the board stays in 20 MHz in this band)";
		for (c = 0; c < AC_NCHAIN; c++)
			base = min_t(s16, base, cal->maxp2g[c]);
		k->maxp = cal->maxp2g[ch];
		if (base <= 0)
			return "maxp absent or 0";
		lrw = cal->ofdmlrbw202gpo;
		hr = cal->ofdm2gpo >> 16;
		for (i = 0; i < 4; i++)
			k->cck[i] = base - 2 * clm_q4(cal->cckbw202gpo, i);
		k->ofdm[0] = k->ofdm[1] = base - 2 * clm_q4(lrw, 0);
		k->ofdm[2] = k->ofdm[3] = base - 2 * clm_q4(lrw, 1);
		for (i = 0; i < 4; i++)
			k->ofdm[4 + i] = base - 2 * clm_q4(hr, i);
		w = cal->mcsbw202gpo;
		lr = clm_s4(clm_q4(lrw, 2));
		k->mcs[0] = base - 2 * clm_q4(w, 0);
		k->mcs[1] = k->mcs[2] = k->mcs[0] - 2 * lr;
		for (i = 1; i <= 7; i++)
			k->mcs[2 + i] = base - 2 * clm_q4(w, i);
	} else {
		if (sub < 1 || sub > AC_NSUB5G)
			return "no 5 GHz sub-band for the channel";
		for (c = 0; c < AC_NCHAIN; c++)
			base = min_t(s16, base, cal->maxp5g[c][sub - 1]);
		k->maxp = cal->maxp5g[ch][sub - 1];
		if (base <= 0)
			return "maxp absent or 0";
		kk = sub <= 1 ? 0 : sub == 2 ? 1 : 2;		/* l, m, h */
		sbq = sub >= 3 ? 3 : sub;			/* quartet of sub-band */
		switch (W * 10 + cls) {
		case 200:
			clm_brick5(cal, kk, 20, base, k->ofdm, k->mcs);
			break;
		case 401:
			clm_brick5(cal, kk, 40, base, k->ofdm, k->mcs);
			clm_offs(k->ofdm, NULL, clm_s4(clm_q4(cal->dot11agduplrpo, sbq)),
				 clm_s4(clm_q4(cal->dot11agduphrpo, sbq)));
			break;
		case 400:
			clm_brick5(cal, kk, 20, base, k->ofdm, k->mcs);
			clm_offs(k->ofdm, k->mcs, clm_s4(clm_q4(cal->sb20in40lrpo, sbq)),
				 clm_s4(clm_q4(cal->sb20in40hrpo, sbq)));
			break;
		case 802:
			clm_brick5(cal, kk, 80, base, k->ofdm, k->mcs);
			clm_offs(k->ofdm, NULL, clm_s4(clm_q4(cal->dot11agduplrpo, sbq)),
				 clm_s4(clm_q4(cal->dot11agduphrpo, sbq)));
			break;
		case 801:
			clm_brick5(cal, kk, 40, base, k->ofdm, k->mcs);
			clm_offs(k->ofdm, NULL, clm_s4(clm_q4(cal->dot11agduplrpo, sbq)),
				 clm_s4(clm_q4(cal->dot11agduphrpo, sbq)));
			clm_offs(NULL, k->mcs, clm_s4(clm_q4(cal->sb40and80lr5gpo[kk], 0)),
				 clm_s4(clm_q4(cal->sb40and80hr5gpo[kk], 0)));
			break;
		case 800:
			clm_brick5(cal, kk, 20, base, k->ofdm, k->mcs);
			clm_offs(k->ofdm, k->mcs,
				 clm_s4(clm_q4(cal->sb20in80and160lr5gpo[kk], 0)),
				 clm_s4(clm_q4(cal->sb20in80and160hr5gpo[kk], 0)));
			if (edge)	/* bits 5:2, read as such (§3.8) */
				clm_offs(k->ofdm, k->mcs,
					 clm_s4(cal->sb20in80and160lr5gpo[kk] >> 2),
					 clm_s4(cal->sb20in80and160hr5gpo[kk] >> 2));
			break;
		default:
			return "class not computed";
		}
	}
	/* rule 3 (catch-up of the chain) and rule 4 (clip at maxp of the chain) */
	for (c = 0; c < 3; c++) {
		for (i = 0; i < nall[c]; i++) {
			if (all[c][i] == CLM_NOCAP)
				continue;
			if (k->maxp > base)
				all[c][i] += k->maxp - base;
			all[c][i] = min_t(s16, all[c][i], k->maxp);
		}
	}
	return NULL;
}

static s16 clm_cap_of(const struct clm_caps *k, const struct clm_grp *g, int r)
{
	switch (g->fam) {
	case F_CCK:
		return k->cck[r];
	case F_OFDM:
		return k->ofdm[r];
	default:
		return r < 10 ? k->mcs[r] : CLM_NOCAP;
	}
}

/* §3.9 for one code: min (no value is the smallest), backoff, floor */
static s16 clm_code_tgt(s16 cap, u8 lim)
{
	int v;

	if (lim == CLM_NOV || cap == CLM_NOCAP)
		return CLM_FLOOR;
	v = min_t(int, cap, lim) - CLM_BACKOFF;
	if (v < 0)
		v = 0;
	v = min(v, 127);
	return max_t(int, v, CLM_FLOOR);
}

struct clm_res {
	s16 hi[AC_NCHAIN];	/* high target: ordinary codes, all classes */
	s16 hi_bf[AC_NCHAIN];	/* the same over beamforming codes (log) */
	s16 lo[AC_NCHAIN];	/* most constrained ordinary code with a limit (log, §3.11 point 4) */
	s16 maxp[AC_NCHAIN];
	unsigned int t11;	/* codes whose limit is >= the cap of the board */
	unsigned int c2;	/* caps above maxp of their chain */
	unsigned int ncodes[3];	/* codes with a limit, by class */
};

/*
 * zl (pass 3c, Z0 of clean-room spec 32): for each class and code, the lowest over the
 * chains of the limit capped by the board and raised to the floor (clean-room spec 32
 * §3.5 point 1); CLM_NOCAP for a code without a limit or not capped.
 */
static const char *clm_target(const struct brcms_ac_clm *t, struct brcms_ac *ac,
			      int def, int W, u8 c, u8 prim, struct clm_chan *r,
			      struct clm_res *res, s16 (*ct)[3][CLM_NCODE],
			      s16 (*zl)[CLM_NCODE])
{
	bool g2 = ac->band_2g, edge;
	struct clm_caps k;
	const struct clm_grp *g;
	const char *why;
	int sub = 0, ch, cls, i, j;
	s16 cap, v, L;
	u8 lim;

	memset(res, 0, sizeof(*res));
	if (ct)
		for (ch = 0; ch < AC_NCHAIN; ch++)
			for (cls = 0; cls < 3; cls++)
				for (i = 0; i < CLM_NCODE; i++)
					ct[ch][cls][i] = CLM_NOCAP;
	if (zl)
		for (cls = 0; cls < 3; cls++)
			for (i = 0; i < CLM_NCODE; i++)
				zl[cls][i] = CLM_NOCAP;
	if (!g2)
		sub = brcms_ac_subband(ac, 5000 + 5 * c);
	why = clm_chan(t, ac->cal.antgain_qdb, def, g2, W, c, prim, r);
	if (why)
		return why;
	edge = W == 80 && (prim + 6 == c || prim == c + 6);
	for (cls = 0; cls < 3; cls++)
		if (r->has[cls])
			for (i = 0; i < CLM_NCODE; i++)
				res->ncodes[cls] += r->lim[cls][i] != CLM_NOV;
	for (ch = 0; ch < AC_NCHAIN; ch++) {
		res->hi[ch] = CLM_FLOOR;
		res->hi_bf[ch] = CLM_FLOOR;
		res->lo[ch] = 127;
		if (ch >= ac->nchains)
			continue;
		for (cls = 0; cls < 3; cls++) {
			if (!r->has[cls])
				continue;
			why = clm_caps(&ac->cal, g2, sub, ch, W, cls, edge, &k);
			if (why)
				return why;
			res->maxp[ch] = k.maxp;
			for (i = 0; i < (int)ARRAY_SIZE(clm_grps); i++) {
				g = &clm_grps[i];
				if (g->chains > ac->nchains)
					continue;
				if (g->fam == F_CCK && cls)
					continue;	/* §3.7: no CCK above 20 */
				for (j = 0; j < g->n; j++) {
					cap = clm_cap_of(&k, g, j);
					lim = r->lim[cls][g->first + j];
					if (cap != CLM_NOCAP && cap > k.maxp)
						res->c2++;
					if (cap != CLM_NOCAP && lim != CLM_NOV &&
					    lim >= cap)
						res->t11++;
					v = clm_code_tgt(cap, lim);
					if (ct)
						ct[ch][cls][g->first + j] = v;
					if (zl && cap != CLM_NOCAP && lim != CLM_NOV) {
						L = max_t(s16, min_t(s16, cap, lim),
							  CLM_FLOOR);
						zl[cls][g->first + j] =
							min(zl[cls][g->first + j], L);
					}
					if (g->bf) {
						res->hi_bf[ch] = max(res->hi_bf[ch], v);
						continue;
					}
					res->hi[ch] = max(res->hi[ch], v);
					if (lim != CLM_NOV && cap != CLM_NOCAP)
						res->lo[ch] = min(res->lo[ch], v);
				}
			}
		}
	}
	return NULL;
}

/* ---------------------------------------------------------------------- */
/* Per-frame attenuation (clean-room spec 16b §2.1, §3.1; pass 3b)                    */
/* ---------------------------------------------------------------------- */

/*
 * Rate code of clean-room spec 31 §3.3 for a frame: type of the first PHY control
 * word (0 CCK, 1 OFDM, 2 HT, 3 VHT), number of TX chains, spatial streams
 * (HT, VHT), rank in the family (CCK 0..3, OFDM 0..7, MCS 0..9). The STBC
 * and beamforming groups are never chosen here: the TX path takes them by
 * number (brcms_ac_clm_code_att, J9 pass 4, clean-room spec 37).
 * -1 when the frame has no code (more streams than chains, out of range).
 */
static int clm_frame_code(u8 type, u8 nch, u8 nss, u8 rank)
{
	static const u8 cck[3] = { 0, 22, 64 }, ofdm[3] = { 4, 26, 68 };
	static const u8 one[3] = { 12, 34, 76 };

	if (nch < 1 || nch > 3)
		return -1;
	switch (type) {
	case 0:
		return rank < 4 ? cck[nch - 1] + rank : -1;
	case 1:
		return rank < 8 ? ofdm[nch - 1] + rank : -1;
	case 2:
	case 3:
		if (rank > 9)
			return -1;
		if (nss == 1)
			return one[nch - 1] + rank;
		if (nss == 2 && nch >= 2)
			return (nch == 2 ? 54 : 96) + rank;
		if (nss == 3 && nch == 3)
			return 106 + rank;
		return -1;
	}
	return -1;
}

/*
 * Cap of clean-room spec 16b §3.1 step 2: (highest target - floor x 4) / 2, between 0
 * and 31; the floor of 1 dBm is CLM_FLOOR in qdBm.
 */
static int clm_att_cap(int hi)
{
	return clamp((hi - CLM_FLOOR) / 2, 0, 31);
}

/*
 * Gap in qdB to half dB: rounded up (implementation choice, toward less power:
 * the frame never ends above the target of its code by a quarter dB); a
 * gap of 0 or less gives 0: a frame is never raised.
 */
static u8 clm_att_val(int gap, int cap)
{
	if (gap <= 0)
		return 0;
	return min(DIV_ROUND_UP(gap, 2), cap);
}

/*
 * Attenuation of each code by class, from t->ct and the retained targets.
 * Pass 3c (clean-room spec 32): the rounding is kept upward (§3.1: Apple truncates;
 * upward is a quarter dB under the target of the code, "à garder"); the
 * odd gaps are counted for A1. A code the board computes for this class is
 * excluded with the loop open (§3.6 point 3) when its effective target,
 * lowest retained target - 2 x attenuation, is at or under the threshold
 * of 0x641 + 6 qdB; with the threshold unknown none is marked, and the loop
 * does not open (brcms_ac_clm_loop_check).
 */
static void clm_att_build(struct brcms_ac_clm *t, int nch, const bool *has,
			  u8 thr)
{
	int c, cls, i, gap, cap, hi = CLM_FLOOR, mk = 127;
	bool known, ex;
	u8 v;

	for (c = 0; c < nch && c < AC_NCHAIN; c++) {
		hi = max_t(int, hi, t->kept[c]);
		mk = min_t(int, mk, t->kept[c]);
	}
	cap = clm_att_cap(hi);
	t->thr = thr;
	t->mk = mk;
	for (cls = 0; cls < 3; cls++) {
		t->natt[cls] = 0;
		t->nexcl[cls] = 0;
		t->odd[cls] = 0;
		t->odd_up[cls] = 0;
		t->odd_cap[cls] = 0;
		for (i = 0; i < CLM_NCODE; i++) {
			gap = 0;
			known = false;
			for (c = 0; has[cls] && c < nch && c < AC_NCHAIN; c++)
				if (t->ct[c][cls][i] != CLM_NOCAP) {
					known = true;
					gap = max_t(int, gap,
						    t->kept[c] - t->ct[c][cls][i]);
				}
			v = clm_att_val(gap, cap);
			WRITE_ONCE(t->att[cls][i], v);
			if (v && i < CLM_NORD)	/* ordinary codes (§3.3) */
				t->natt[cls]++;
			if (known && gap > 0 && (gap & 1)) {	/* A1 */
				t->odd[cls]++;
				if (v == (gap + 1) / 2)
					t->odd_up[cls]++;
				else if (v == cap)
					t->odd_cap[cls]++;
			}
			ex = known && thr &&
			     mk - 2 * (int)v <= thr + CLM_THR_MARGIN;
			WRITE_ONCE(t->excl[cls][i], ex);
			if (ex && i < CLM_NORD)
				t->nexcl[cls]++;
		}
	}
}

/*
 * Z0 (clean-room spec 32 §3.5 point 1, §6): the decision of the original driver
 * replayed from t->zl. The lowest limit over every code of every class,
 * codes without a limit and those at the floor left out; the setting "in
 * open loop" is required when it, less 6 qdB, is strictly under the
 * threshold. Counted: codes whose target (limit - 6) is strictly under the
 * threshold, and equal to it, ordinary and beamforming apart.
 */
static void clm_z0(struct brcms_ac_clm *t, u8 thr)
{
	int cls, i, tg;
	bool bf;

	t->z0_min = 0x7fff;
	memset(t->z0_lt, 0, sizeof(t->z0_lt));
	memset(t->z0_eq, 0, sizeof(t->z0_eq));
	for (cls = 0; cls < 3; cls++) {
		for (i = 0; i < CLM_NCODE; i++) {
			if (t->zl[cls][i] == CLM_NOCAP ||
			    t->zl[cls][i] <= CLM_FLOOR)
				continue;
			bf = i >= CLM_NORD;
			t->z0_min = min_t(int, t->z0_min, t->zl[cls][i]);
			tg = t->zl[cls][i] - CLM_BACKOFF;
			if (tg < thr)
				t->z0_lt[bf]++;
			else if (tg == thr)
				t->z0_eq[bf]++;
		}
	}
	t->z0_req = thr && t->z0_min != 0x7fff &&
		    t->z0_min - CLM_BACKOFF < thr;
}

/* Rate entries of the microcode at or under threshold + 6 (OFDM; CCK in 2.4 GHz) */
static unsigned int clm_rt_low(struct brcms_ac *ac)
{
	struct brcms_ac_clm *t = ac->clm;
	unsigned int n = 0;
	int i;

	for (i = 0; i < 12; i++) {
		if (i >= 8 && !ac->band_2g)
			continue;	/* no CCK in 5 GHz */
		if (t->mk - 2 * (int)ac->rt_att[i] <= t->thr + CLM_THR_MARGIN)
			n++;
	}
	return n;
}

/* ---------------------------------------------------------------------- */
/* Assertions of clean-room spec 31 §6 on the table of the board                      */
/* ---------------------------------------------------------------------- */

static const char *clm_okf(bool ok)
{
	return ok ? "ok" : "fails";
}

static const char *clm_t4s(u8 v)
{
	return v == 1 ? "ok" : v == 2 ? "last table, not bounded" : "fails";
}

/* T6 (last part): a beamforming code never above the ordinary one */
static bool clm_bf_le(const u8 *l)
{
	static const u8 pairs[][3] = {	/* beamforming, ordinary, number */
		{ 116, 26, 8 }, { 124, 34, 10 }, { 134, 54, 8 },
		{ 142, 68, 8 }, { 150, 76, 10 }, { 160, 96, 10 }, { 170, 106, 8 },
	};
	unsigned int i, j;
	u8 a, b;

	for (i = 0; i < ARRAY_SIZE(pairs); i++) {
		for (j = 0; j < pairs[i][2]; j++) {
			a = l[pairs[i][0] + j];
			b = l[pairs[i][1] + j];
			if (a == CLM_NOV)
				continue;
			if (b != CLM_NOV && a > b)
				return false;
		}
	}
	return true;
}

/* T10: the limit never rises with the number of chains */
static bool clm_mono(const u8 *l, bool g2)
{
	static const u8 fam[][4] = {	/* number, one, two, three chains */
		{ 8, 4, 26, 68 }, { 10, 12, 34, 76 }, { 10, 0xff, 54, 96 },
		{ 4, 0, 22, 64 },
	};
	unsigned int f, j, s;
	u8 v[3];

	for (f = 0; f < ARRAY_SIZE(fam); f++) {
		if (f == 3 && !g2)
			continue;
		for (j = 0; j < fam[f][0]; j++) {
			for (s = 0; s < 3; s++)
				v[s] = fam[f][1 + s] == 0xff ? CLM_NOV :
				       l[fam[f][1 + s] + j];
			for (s = 0; s + 1 < 3; s++)
				if (v[s] != CLM_NOV && v[s + 1] != CLM_NOV &&
				    v[s + 1] > v[s])
					return false;
		}
	}
	return true;
}

/* T13: every limit equal, or absent */
static bool clm_flat(const u8 *l)
{
	int i, first = -1;

	for (i = 0; i < CLM_NCODE; i++) {
		if (l[i] == CLM_NOV)
			continue;
		if (first < 0)
			first = l[i];
		else if (l[i] != first)
			return false;
	}
	return true;
}

static unsigned int clm_count(const u8 *l)
{
	unsigned int i, n = 0;

	for (i = 0; i < CLM_NCODE; i++)
		n += l[i] != CLM_NOV;
	return n;
}

/* Centre of the 40 and 80 MHz channel holding a 5 GHz primary, 0 if none */
static u8 clm_centre(int W, u8 prim)
{
	const u8 *v = W == 40 ? clm_c40_5g : clm_c80_5g;
	unsigned int n = (W == 40 ? ARRAY_SIZE(clm_c40_5g) : ARRAY_SIZE(clm_c80_5g)) / 3;
	unsigned int i, c, h = W == 40 ? 2 : 6;

	for (i = 0; i < n; i++)
		for (c = v[3 * i]; c <= v[3 * i + 1]; c += v[3 * i + 2])
			if (prim + h >= c && prim <= c + h &&
			    !((prim + h - c) % 4))
				return c;
	return 0;
}

static void clm_t1_t5(struct brcms_ac *ac, struct brcms_ac_clm *t)
{
	const u8 *b = t->b;
	u32 i, j, o, end, nr, ri, nsets[4] = {}, nrs = 0;
	unsigned int bad_res = 0, maxmask = 0;
	u8 t4b[5] = {};		/* 0 fails, 1 ok, 2 not bounded */
	bool t4 = true;
	const char *why;
	int k, fr = 0, dummy = -1;

	ac_info(ac, "J8-31-T1: %u marks \"CLM DATA\" in the file, %u candidate(s) (expected 3 and 1 on the kernel image, 1 and 1 on a cut block); format 10.0; registry %u bytes after the header (expected 104): %s\n",
		t->marks, t->cands, t->reg, clm_okf(t->cands == 1 && t->reg == CLM_HDR));
	ac_info(ac, "J8-31-T2: flags bits 0-3 %x (expected f), byte 1 %02x (expected b2), bits 31:16 %s; word 0x0c %s, word 0x3c %s, pair 0x30 count %u: %s\n",
		t->flags & 0xf, (t->flags >> 8) & 0xff,
		t->flags >> 16 ? "NOT NULL" : "null",
		clm_regw(t, R_RESTR) ? "NOT NULL" : "null",
		clm_regw(t, R_SUB160) ? "NOT NULL" : "null", t->naggr,
		clm_okf((t->flags & 0xf) == 0xf && ((t->flags >> 8) & 0xff) == 0xb2 &&
			!(t->flags >> 16) && !clm_regw(t, R_RESTR) &&
			!clm_regw(t, R_SUB160) && !t->naggr));
	for (i = 0; i < t->ncdef; i++) {
		const u8 *d = b + t->cdefs + CLM_DEF_LEN * i;

		if (d[0] == 'F' && d[1] == 'R')
			fr++;
		for (k = 0; k < 4; k++)
			bad_res += clm_setnum(d, k) >= CLM_SET_DEL;
	}
	ac_info(ac, "J8-31-T3: %u definitions of 9 bytes (expected 12); \"EU\"/45 %s; \"#a\"/0 %s; \"FR\" %u (expected 0); reserved set numbers used %u (expected 0): %s\n",
		t->ncdef, t->eu >= 0 ? "found" : "NOT FOUND",
		t->a0 >= 0 ? "found" : "NOT FOUND", fr, bad_res,
		clm_okf(t->ncdef == 12 && t->eu >= 0 && t->a0 >= 0 && !fr && !bad_res));

	/*
	 * T4: whole walk of each table up to the next one. The last table of
	 * the block has no next one (no size field, §3.1): "not bounded",
	 * counted as not checked.
	 */
	for (k = 0; k < 5; k++) {
		u32 start = k < 4 ? t->kind[k] : t->rates;

		if (!start || !clm_bounded(t, start)) {
			t4b[k] = 2;
			continue;
		}
		o = start;
		end = clm_end(t, o);
		if (k < 4) {
			while (end - o >= 4) {
				why = clm_walk_set(t, k, &o, end, &dummy, NULL);
				if (why)
					break;
				nsets[k]++;
			}
			t4b[k] = end - o < 4;
		} else {
			while (o < end && o + 1 + b[o] <= end) {
				for (i = 0; i < b[o]; i++)
					if (b[o + 1 + i] >= CLM_NCODE)
						break;
				if (i < b[o])
					break;
				o += 1 + b[o];
				nrs++;
			}
			t4b[k] = o == end;
		}
		t4 &= t4b[k] != 0;
	}
	ac_info(ac, "J8-31-T4: limit sets walked to the next table %u %u %u %u, end within 4 bytes of it: %s %s %s %s; rate sets %u, the walk lands exactly on the next table: %s; records of 3 bytes, flags 7:6 null, powers below 0x80, numbers and codes within their tables (checked on the %u %u %u %u sets the definitions name, %u rate sets): %s\n",
		nsets[0], nsets[1], nsets[2], nsets[3], clm_t4s(t4b[0]),
		clm_t4s(t4b[1]), clm_t4s(t4b[2]), clm_t4s(t4b[3]), nrs,
		clm_t4s(t4b[4]), t->nset[0], t->nset[1], t->nset[2], t->nset[3],
		t->nrs, clm_okf(t4));

	for (j = 0; j < t->nsub80; j++) {
		nr = clm_le32(t, t->sub80 + 8 * j);
		if (!nr || clm_rel(t, clm_le32(t, t->sub80 + 8 * j + 4), &ri) <= 0)
			continue;
		for (i = 0; i < nr * CLM_RULE_LEN; i++)
			if (i % CLM_RULE_LEN)
				maxmask = max_t(unsigned int, maxmask, b[ri + i]);
	}
	ac_info(ac, "J8-31-T5: combs of 20 MHz %u in 2.4 GHz (expected 1), %u in 5 GHz (expected 4); rule sets of 80 MHz %u (expected 2), highest mask %u (at most 7): %s\n",
		t->ncomb[0], t->ncomb[1], t->nsub80, maxmask,
		clm_okf(t->ncomb[0] == 1 && t->ncomb[1] == 4 && t->nsub80 == 2 &&
			maxmask <= 7));
}

/* T6 to T13, C1, C2 for the band of the radio; never a limit in the log */
static void clm_t6_c2(struct brcms_ac *ac, struct brcms_ac_clm *t)
{
	struct brcms_ac_cal *cal = &ac->cal;
	struct clm_chan *r, *r2;
	struct clm_res res, ref;
	bool g2 = ac->band_2g, same, mono = true, t12 = true, t13 = true;
	bool f, t9 = true, t8 = true;
	unsigned int t11 = 0, c2 = 0, rad = 0, i, n;
	const char *why, *w13 = NULL;
	int p, W, k, c;
	u32 o;
	u8 l1[CLM_NCODE], cen;

	r = kzalloc(sizeof(*r) * 2, GFP_KERNEL);
	if (!r)
		return;
	r2 = r + 1;

	if (!g2) {
		/* T6 */
		why = clm_target(t, ac, t->eu, 20, 36, 36, r, &ref, NULL, NULL);
		if (why) {
			ac_warn(ac, "J8-31-T6: channel 36 under \"EU\"/45: %s: fails\n", why);
			goto out;
		}
		memcpy(l1, r->lim[0], CLM_NCODE);
		n = 0;
		for (i = 0; i < CLM_NCODE; i++)
			n += clm_is_cck(i) && l1[i] != CLM_NOV;
		same = true;
		for (p = 40; p <= 48; p += 4) {
			why = clm_chan(t, cal->antgain_qdb, t->eu, false, 20, p, p, r2);
			same &= !why && !memcmp(r2->lim[0], l1, CLM_NCODE);
		}
		ac_info(ac, "J8-31-T6: channel 36, 20 MHz: %u codes with a limit (expected 166), CCK codes with a limit %u (expected 0); channels 40, 44, 48 the same 178 bytes: %s; beamforming never above ordinary: %s: %s\n",
			clm_count(l1), n, same ? "yes" : "NO",
			clm_bf_le(l1) ? "yes" : "NO",
			clm_okf(clm_count(l1) == 166 && !n && same && clm_bf_le(l1)));

		/* T8, T9, T10 at 40 and 80 MHz */
		for (cen = 38; cen <= 46; cen += 8) {
			for (p = cen - 2; p <= cen + 2; p += 4) {
				why = clm_chan(t, cal->antgain_qdb, t->eu, false, 40, cen, p, r2);
				t8 &= !why && !memcmp(r2->lim[1], l1, CLM_NCODE) &&
				      !memcmp(r2->lim[0], l1, CLM_NCODE);
				mono &= !why && clm_mono(r2->lim[1], false);
			}
		}
		for (p = 36; p <= 48; p += 4) {
			why = clm_chan(t, cal->antgain_qdb, t->eu, false, 80, 42, p, r2);
			if (why) {
				t9 = false;
				ac_warn(ac, "J8-31-T9: centre 42, primary %u: %s\n", p, why);
				continue;
			}
			for (k = 0; k < 3; k++)
				t9 &= !memcmp(r2->lim[k], l1, CLM_NCODE);
			mono &= clm_mono(r2->lim[2], false) && clm_mono(r2->lim[1], false);
		}
		mono &= clm_mono(l1, false);
		ac_info(ac, "J8-31-T8: centres 38 and 46, 40 MHz: sets A and B (sub-channels 1 and 2) equal to channel 36 in 20 MHz: %s\n",
			clm_okf(t8));
		ac_info(ac, "J8-31-T9: centre 42, 80 MHz: a rule for sub-channels 1 to 6, sets A, B and C equal to channel 36 in 20 MHz: %s\n",
			clm_okf(t9));
		ac_info(ac, "J8-31-T10: limits never rise with the number of chains, 20, 40 and 80 MHz: %s\n",
			clm_okf(mono));

		/* T11, T12, C2 over the classes of the three widths, 36 to 48 */
		for (p = 36; p <= 48; p += 4) {
			s16 hw[3][AC_NCHAIN] = {};

			for (k = 0; k < 3; k++) {
				W = k == 0 ? 20 : k == 1 ? 40 : 80;
				cen = W == 20 ? p : clm_centre(W, p);
				why = clm_target(t, ac, t->eu, W, cen, p, r2, &res,
						 NULL, NULL);
				if (why) {
					t12 = false;
					ac_warn(ac, "J8-31-T12: primary %u, %u MHz: %s\n", p, W, why);
					continue;
				}
				t11 += res.t11;
				c2 += res.c2;
				for (c = 0; c < ac->nchains; c++) {
					hw[k][c] = res.hi[c];
					t12 &= res.hi[c] >= CLM_FLOOR &&
					       res.hi[c] < res.maxp[c] - CLM_BACKOFF;
				}
			}
			for (c = 0; c < ac->nchains; c++)
				t12 &= hw[0][c] == hw[1][c] && hw[1][c] == hw[2][c];
		}
		ac_info(ac, "J8-31-T11: channels 36 to 48, every class of 20, 40 and 80 MHz, all chains: %u codes whose limit is at or above the cap of the board (expected 0): %s\n",
			t11, clm_okf(!t11));
		ac_info(ac, "J8-31-T12: high target of each chain the same in 20, 40 and 80 MHz on 36 to 48, below maxp - 6 and at least 4 qdBm: %s\n",
			clm_okf(t12));
		ac_info(ac, "J8-31-C2: caps above maxp of their chain, same sweep: %u: %s\n",
			c2, clm_okf(!c2));

		/* T13 */
		why = clm_chan(t, cal->antgain_qdb, t->a0, false, 20, 36, 36, r2);
		t13 = !why && clm_flat(r2->lim[0]);
		for (p = 36; p <= 48; p += 4) {
			why = clm_chan(t, cal->antgain_qdb, t->a0, false, 80, 42, p, r2);
			if (why) {
				w13 = why;	/* nothing: all absent */
				continue;
			}
			for (k = 0; k < 3; k++)
				t13 &= clm_flat(r2->lim[k]);
		}
		ac_info(ac, "J8-31-T13: under \"#a\"/0 the 178 limits are equal or absent, channel 36 and centre 42 with its sub-channels%s%s: %s\n",
			w13 ? "; at 80 MHz: " : "", w13 ? w13 : "", clm_okf(t13));

		/* C1, sub-band 1 */
		ac_info(ac, "J8-31-C1: sub-band 1: sb20in40lrpo/hrpo quartet 1: %d %d; dot11agduplrpo/hrpo quartet 1: %d %d; sb20in80and160lr5glpo/hr5glpo quartet 0: %d %d, bits 5:2: %d %d; sb40and80lr5glpo/hr5glpo quartet 0: %d %d (expected all 0): %s\n",
			clm_s4(clm_q4(cal->sb20in40lrpo, 1)), clm_s4(clm_q4(cal->sb20in40hrpo, 1)),
			clm_s4(clm_q4(cal->dot11agduplrpo, 1)), clm_s4(clm_q4(cal->dot11agduphrpo, 1)),
			clm_s4(clm_q4(cal->sb20in80and160lr5gpo[0], 0)),
			clm_s4(clm_q4(cal->sb20in80and160hr5gpo[0], 0)),
			clm_s4(cal->sb20in80and160lr5gpo[0] >> 2),
			clm_s4(cal->sb20in80and160hr5gpo[0] >> 2),
			clm_s4(clm_q4(cal->sb40and80lr5gpo[0], 0)),
			clm_s4(clm_q4(cal->sb40and80hr5gpo[0], 0)),
			clm_okf(!clm_q4(cal->sb20in40lrpo, 1) && !clm_q4(cal->sb20in40hrpo, 1) &&
				!clm_q4(cal->dot11agduplrpo, 1) && !clm_q4(cal->dot11agduphrpo, 1) &&
				!(cal->sb20in80and160lr5gpo[0] & 0x3f) &&
				!(cal->sb20in80and160hr5gpo[0] & 0x3f) &&
				!clm_q4(cal->sb40and80lr5gpo[0], 0) &&
				!clm_q4(cal->sb40and80hr5gpo[0], 0)));
	} else {
		/* T7 */
		why = clm_chan(t, cal->antgain_qdb, t->eu, true, 20, 13, 13, r);
		f = !why;
		why = clm_chan(t, cal->antgain_qdb, t->eu, true, 20, 14, 14, r2);
		for (k = 0; k < 4; k++) {
			const u8 *d = t->b + t->cdefs + CLM_DEF_LEN * t->eu;
			int dummy = -1;
			u16 s = clm_setnum(d, k);

			if (s >= t->nset[k])
				continue;
			o = t->set_off[k][s];
			clm_walk_set(t, k, &o, clm_end(t, o), &dummy, &rad);
		}
		ac_info(ac, "J8-31-T7: \"EU\"/45: channel 13 %s, channel 14 %s; radiated groups in its four sets %u (expected 0): %s\n",
			f ? "has limits" : "has NONE",
			why ? "nothing for this channel" : "HAS LIMITS", rad,
			clm_okf(f && why && !rad));

		/* T10, T11, T12, C2 on 1 to 13 */
		for (p = 1; p <= 13; p++) {
			why = clm_target(t, ac, t->eu, 20, p, p, r2, &res, NULL,
					 NULL);
			if (why) {
				t12 = false;
				mono = false;
				ac_warn(ac, "J8-31-T12: channel %u: %s\n", p, why);
				continue;
			}
			mono &= clm_mono(r2->lim[0], true);
			t11 += res.t11;
			c2 += res.c2;
			for (c = 0; c < ac->nchains; c++)
				t12 &= res.hi[c] >= CLM_FLOOR &&
				       res.hi[c] < res.maxp[c] - CLM_BACKOFF;
		}
		ac_info(ac, "J8-31-T10: limits never rise with the number of chains, channels 1 to 13 (CCK, OFDM, one and two streams): %s\n",
			clm_okf(mono));
		ac_info(ac, "J8-31-T11: channels 1 to 13, all chains: %u codes whose limit is at or above the cap of the board (expected 0): %s\n",
			t11, clm_okf(!t11));
		ac_info(ac, "J8-31-T12: high target of each chain below maxp - 6 and at least 4 qdBm on 1 to 13: %s (equal across widths: not applicable, 20 MHz only in this band)\n",
			clm_okf(t12));
		ac_info(ac, "J8-31-C2: caps above maxp of their chain, same sweep: %u: %s\n",
			c2, clm_okf(!c2));
		why = clm_chan(t, cal->antgain_qdb, t->a0, true, 20, 1, 1, r2);
		ac_info(ac, "J8-31-T13: under \"#a\"/0 the 178 limits of channel 1 are equal or absent: %s%s%s\n",
			clm_okf(!why && clm_flat(r2->lim[0])), why ? ": " : "",
			why ? why : "");
		ac_info(ac, "J8-31-C1: 5 GHz variables: not for this radio\n");
	}
out:
	kfree(r);
}

/* ---------------------------------------------------------------------- */
/* Control without hardware: a synthetic table of our own (clean-room spec 31 §6)     */
/* ---------------------------------------------------------------------- */

#define CLM_FAKE_LINK	0x80001000u
#define CLM_FAKE_LEN	344

static void clm_fake(u8 *h)
{
	static const u8 comb2g[] = { 1, 13, 1 };
	static const u8 comb5g[] = { 36, 64, 4, 100, 144, 4 };
	static const u8 ranges[] = { 36, 48, 38, 46, 42, 42, 1, 13 };
	static const u8 rates[] = { 1, 4, 2, 12, 13, 1, 4 };
	static const u8 k0[] = { 0, 0, 0, 0, 0x00, 1, 40, 3, 0 };
	static const u8 k1[] = { 0, 0, 0, 0, 0x04, 1, 60, 0, 0,
				 0x05, 1, 50, 1, 0, 0x08, 1, 40, 2, 0 };
	static const u8 k3[] = { 0x00, 2, 55, 0, 1, 45, 0, 2 };
	static const u8 defs[] = { 'Z', 'Z', 1, 0, 0, 0, 0, 0, 1,
				   'Y', 'Y', 2, 0, 0, 0, 0, 0, 2 };
	static const u8 rule0[] = { 2, 6, 2, 7, 1, 4, 0 };
	static const u8 rule1[] = { 2, 2, 4, 1, 1, 1, 1 };
	static const u16 regp[16] = { 168, 180, 196, 0, 204, 208, 216, 228,
				      248, 252, 260, 288, 296, 0, 304, 0 };
	const u32 L = CLM_FAKE_LINK;
	int i;

	memset(h, 0, CLM_FAKE_LEN);
	memcpy(h, CLM_MARK, CLM_MARK_LEN);
	put_unaligned_le16(10, h + 10);
	put_unaligned_le32(L, h + 0x2c);
	put_unaligned_le32(L + CLM_HDR, h + 0x30);
	for (i = 0; i < 16; i++)
		put_unaligned_le32(regp[i] ? L + regp[i] : 0, h + CLM_HDR + 4 * i);
	put_unaligned_le32(0xb207, h + CLM_HDR + R_FLAGS);
	put_unaligned_le32(1, h + 168);
	put_unaligned_le32(L + 176, h + 172);
	memcpy(h + 176, comb2g, sizeof(comb2g));
	put_unaligned_le32(2, h + 180);
	put_unaligned_le32(L + 188, h + 184);
	memcpy(h + 188, comb5g, sizeof(comb5g));
	memcpy(h + 196, ranges, sizeof(ranges));
	memcpy(h + 208, rates, sizeof(rates));
	memcpy(h + 216, k0, sizeof(k0));
	memcpy(h + 228, k1, sizeof(k1));
	/* 248: kind 2, one group without records: two zero bytes */
	memcpy(h + 252, k3, sizeof(k3));
	put_unaligned_le32(2, h + 260);
	put_unaligned_le32(L + 268, h + 264);
	memcpy(h + 268, defs, sizeof(defs));
	/* 288, 296: pairs with a null count */
	put_unaligned_le32(2, h + 304);
	put_unaligned_le32(L + 312, h + 308);
	put_unaligned_le32(1, h + 312);
	put_unaligned_le32(L + 328, h + 316);
	put_unaligned_le32(1, h + 320);
	put_unaligned_le32(L + 336, h + 324);
	memcpy(h + 328, rule0, sizeof(rule0));
	memcpy(h + 336, rule1, sizeof(rule1));
}

static const char *clm_fake_run(struct brcms_ac_clm *t, const u8 *d, size_t n)
{
	memset(t, 0, sizeof(*t));
	return clm_parse(t, d, n);
}

/*
 * Pass 3b, without hardware: codes of a few frames (clean-room spec 31 §3.3 table)
 * and the arithmetic of the attenuation (clean-room spec 16b §3.1), numbers of our own
 */
static const char *clm_att_selftest(void)
{
	static const struct {
		u8 type, nch, nss, rank;
		s16 code;
	} fc[] = {
		{ 0, 1, 1, 0, 0 }, { 0, 3, 1, 3, 67 }, { 1, 1, 1, 0, 4 },
		{ 1, 2, 1, 7, 33 }, { 2, 1, 1, 7, 19 }, { 2, 3, 1, 7, 83 },
		{ 3, 2, 2, 9, 63 }, { 2, 3, 2, 0, 96 }, { 3, 3, 3, 9, 115 },
		{ 3, 1, 2, 0, -1 }, { 2, 2, 3, 0, -1 }, { 3, 1, 1, 10, -1 },
		{ 1, 1, 1, 8, -1 }, { 1, 0, 1, 0, -1 }, { 4, 1, 1, 0, -1 },
	};
	static const struct {
		s16 gap, hi;
		u8 att;
	} av[] = {
		{ 8, 50, 4 }, { 7, 50, 4 }, { 1, 50, 1 }, { 0, 50, 0 },
		{ -5, 50, 0 }, { 200, 50, 23 }, { 200, 127, 31 }, { 8, 4, 0 },
		{ 8, 6, 1 },
	};
	unsigned int i;

	for (i = 0; i < ARRAY_SIZE(fc); i++)
		if (clm_frame_code(fc[i].type, fc[i].nch, fc[i].nss,
				   fc[i].rank) != fc[i].code)
			return "the rate code of a frame";
	for (i = 0; i < ARRAY_SIZE(av); i++)
		if (clm_att_val(av[i].gap, clm_att_cap(av[i].hi)) != av[i].att)
			return "the arithmetic of the attenuation";
	return NULL;
}

/* NULL when every expectation holds, else what differs */
static const char *clm_selftest(void)
{
	static const struct {
		char cc;
		u8 g2, W, c, sub, found, c4, c12, c13, n;
	} ex[] = {
		/* country ZZ: rule masks 6 2 7 1 4 0 */
		{ 'Z', 0, 80, 42, 0, 1, 40, 0x80, 0x80, 1 },
		{ 'Z', 0, 80, 42, 1, 1, 40, 0x80, 0x80, 1 },
		{ 'Z', 0, 80, 42, 2, 1, 50, 0x80, 0x80, 1 },
		{ 'Z', 0, 80, 42, 3, 1, 40, 55, 55, 3 },
		{ 'Z', 0, 80, 42, 4, 1, 45, 55, 55, 3 },
		{ 'Z', 0, 80, 42, 5, 1, 40, 0x80, 0x80, 1 },
		{ 'Z', 0, 80, 42, 6, 0, 0x80, 0x80, 0x80, 0 },
		/* country YY: rule masks 2 4 1 1 1 1 */
		{ 'Y', 0, 80, 42, 0, 1, 40, 0x80, 0x80, 1 },
		{ 'Y', 0, 80, 42, 1, 1, 50, 0x80, 0x80, 1 },
		{ 'Y', 0, 80, 42, 2, 1, 40, 0x80, 0x80, 1 },
		{ 'Y', 0, 80, 42, 3, 1, 45, 55, 55, 3 },
		{ 'Y', 0, 80, 42, 4, 1, 45, 55, 55, 3 },
		{ 'Y', 0, 80, 42, 5, 1, 45, 55, 55, 3 },
		{ 'Y', 0, 80, 42, 6, 1, 45, 55, 55, 3 },
		/* 40 and 20 MHz, minimum of base and high rate sets */
		{ 'Z', 0, 40, 38, 0, 1, 50, 0x80, 0x80, 1 },
		{ 'Z', 0, 40, 38, 1, 1, 50, 0x80, 0x80, 1 },
		{ 'Z', 0, 20, 36, 0, 1, 45, 55, 55, 3 },
		{ 'Z', 0, 20, 52, 0, 0, 0x80, 0x80, 0x80, 0 },
		{ 'Z', 1, 20, 1, 0, 1, 40, 0x80, 0x80, 1 },
		{ 'Z', 1, 20, 14, 0, 0, 0x80, 0x80, 0x80, 0 },
	};
	static const u8 c5[] = { 36, 64, 4, 100, 144, 4 };
	static const struct {
		u8 P, D, c, in;
	} rg[] = {
		{ 60, 104, 64, 1 }, { 60, 104, 68, 0 }, { 60, 104, 100, 1 },
		{ 60, 104, 104, 1 }, { 60, 104, 102, 0 }, { 62, 104, 100, 0 },
	};
	struct clm_combs cl = { c5, 2 };
	struct brcms_ac_clm *t;
	const char *why = NULL;
	u8 *buf, out[CLM_NCODE];
	unsigned int i;
	bool f;
	int def;

	for (i = 0; i < ARRAY_SIZE(rg); i++)
		if (clm_in(rg[i].P, rg[i].D, rg[i].c, &cl) != rg[i].in)
			return "a channel in a range across two combs";
	why = clm_att_selftest();
	if (why)
		return why;
	t = kvzalloc(sizeof(*t), GFP_KERNEL);
	buf = kzalloc(1024, GFP_KERNEL);
	if (!t || !buf) {
		why = "no memory";
		goto out;
	}
	/* a decoy header with a wrong format, the table at 100 */
	memcpy(buf, CLM_MARK, CLM_MARK_LEN);
	put_unaligned_le16(9, buf + 10);
	clm_fake(buf + 100);
	why = clm_fake_run(t, buf, 1024);
	if (!why && (t->marks != 2 || t->cands != 1))
		why = "marks or candidates";
	for (i = 0; !why && i < ARRAY_SIZE(ex); i++) {
		def = clm_find(t, ex[i].cc, ex[i].cc, ex[i].cc == 'Z' ? 1 : 2);
		if (def < 0) {
			why = "a country of the synthetic table not found";
			break;
		}
		why = clm_sub(t, 0, def, ex[i].g2, ex[i].W, ex[i].c, ex[i].sub,
			      out, &f);
		if (why && !ex[i].found)
			why = NULL;		/* "nothing", as expected */
		if (!why && (f != ex[i].found || out[4] != ex[i].c4 ||
			     out[12] != ex[i].c12 || out[13] != ex[i].c13 ||
			     clm_count(out) != ex[i].n))
			why = "a limit of the synthetic table differs from the expected one";
	}
	if (!why && clm_find(t, 'Z', 'Z', 2) >= 0)
		why = "a revision that does not exist was found";
	kvfree(t->b);
	t->b = NULL;
	if (why)
		goto out;

	/* refusals: pointer outside the window, count past its table, code 178 */
	clm_fake(buf);
	put_unaligned_le32(CLM_FAKE_LINK + 0x20000, buf + CLM_HDR + R_RATES);
	if (!clm_fake_run(t, buf, CLM_FAKE_LEN))
		why = "a pointer outside the window was accepted";
	kvfree(t->b);
	t->b = NULL;
	clm_fake(buf);
	put_unaligned_le32(200, buf + 260);
	if (!why && !clm_fake_run(t, buf, CLM_FAKE_LEN))
		why = "a count past the end of its table was accepted";
	kvfree(t->b);
	t->b = NULL;
	clm_fake(buf);
	buf[211] = CLM_NCODE;
	if (!why && !clm_fake_run(t, buf, CLM_FAKE_LEN))
		why = "a rate code of 178 was accepted";
	kvfree(t->b);
	t->b = NULL;
out:
	kfree(buf);
	kvfree(t);
	return why;
}

/* ---------------------------------------------------------------------- */
/* Load, use, log                                                          */
/* ---------------------------------------------------------------------- */

bool brcms_ac_clm_wanted(void)
{
	return ac_clm;
}

void brcms_ac_clm_load(struct brcms_ac *ac)
{
	const struct firmware *fw;
	struct brcms_ac_clm *t;
	const char *why;
	int ret;

	if (!ac_clm)
		return;
	why = clm_selftest();
	ac_info(ac, "J8-31-X: control without hardware (synthetic table of our own: two countries, groups of 20, 40 and 80 MHz, two rule sets; seven sub-channels; refusal of a pointer outside the window, of a count past its table, of a code 178; pass 3b: rate codes of 15 frames, attenuation of 9 gaps): %s%s%s\n",
		why ? "FAILS" : "ok", why ? ": " : "", why ? why : "");
	if (why) {
		ac_err(ac, "J8-31: Apple's country table not used: the control without hardware fails\n");
		return;
	}
	t = kvzalloc(sizeof(*t), GFP_KERNEL);
	if (!t)
		return;
	t->eu = -1;
	t->a0 = -1;
	ac->clm = t;
	ret = firmware_request_nowarn(&fw, CLM_FW, &ac->core->dev);
	if (ret) {
		t->why = "brcm/a1470/clm.bin missing (the extractor does not cut it yet?)";
		ac_warn(ac, "J8-31: %s (%d): table not used, targets as before\n",
			t->why, ret);
		return;
	}
	why = clm_parse(t, fw->data, fw->size);
	ac_info(ac, "J8-31: %s, %zu bytes: %u mark(s), %u candidate(s); window %u bytes after the header; checks of clean-room spec 31 §3.1 and §3.3: %s%s\n",
		CLM_FW, fw->size, t->marks, t->cands, t->len,
		why ? "REFUSED: " : "ok", why ? why : "");
	release_firmware(fw);
	if (why) {
		t->why = why;
		kvfree(t->b);
		t->b = NULL;
		return;
	}
	t->eu = clm_find(t, 'E', 'U', 45);
	t->a0 = clm_find(t, '#', 'a', 0);
	clm_t1_t5(ac, t);
	if (t->eu < 0) {
		t->why = "\"EU\"/45 not in the table";
	} else if (strcmp(ac->cal.apple_sku, "ETSI")) {
		t->why = "apple-sku is not \"ETSI\": the country of the Apple firmware is not known (clean-room spec 23 §3.3)";
	} else {
		t->ok = true;
		clm_t6_c2(ac, t);
	}
	ac_info(ac, "J8-31: country of the board's calibration \"%s\"/%u %s in the table; \"EU\"/45 (apple-sku \"%s\") %s; the table %s\n",
		ac->cal.ccode, ac->cal.regrev,
		clm_find(t, ac->cal.ccode[0], ac->cal.ccode[1], ac->cal.regrev) >= 0 ?
		"is" : "is NOT", ac->cal.apple_sku, t->eu >= 0 ? "found" : "NOT FOUND",
		t->ok ? "lowers the loop targets where the target of the original driver is lower" :
		t->why);
}

/*
 * J9 pass 3 (clean-room spec 36b §5, clean-room spec 31 §3.3 revised, F8): flags byte (byte 1 of
 * the header) of the limit set of kind "5 GHz base" named by "EU"/45. Reads
 * only. Returns the byte, or -1 with *why set if the table is not there.
 * *set gets the number of the set.
 */
int brcms_ac_clm_radar_flags(struct brcms_ac *ac, const char **why,
			     unsigned int *set)
{
	const struct brcms_ac_clm *t = ac->clm;
	const u8 *d;
	u16 s;

	*set = 0;
	if (!t) {
		*why = "country table not loaded (ac_clm=0)";
		return -1;
	}
	if (!t->b) {
		*why = t->why ? t->why : "country table not read";
		return -1;
	}
	if (t->eu < 0) {
		*why = "\"EU\"/45 not in the table";
		return -1;
	}
	d = t->b + t->cdefs + CLM_DEF_LEN * t->eu;
	s = clm_setnum(d, 1);
	*set = s;
	if (s == 0x3ff) {
		*why = "\"EU\"/45 has no limit set of kind 5 GHz base";
		return -1;
	}
	if (s >= t->nset[1]) {
		*why = "the 5 GHz base set of \"EU\"/45 was not walked";
		return -1;
	}
	/* the walk of §3.3 checked that the 4 bytes of the header are in */
	return t->b[t->set_off[1][s] + 1];
}

void brcms_ac_clm_release(struct brcms_ac *ac)
{
	if (!ac->clm)
		return;
	kvfree(ac->clm->b);
	kvfree(ac->clm);
	ac->clm = NULL;
}

/* ---------------------------------------------------------------------- */
/* Pass 3c (clean-room spec 32): rate entries, exclusion, opening, folds              */
/* ---------------------------------------------------------------------- */

/*
 * Rate entries of the microcode (clean-room spec 32 §3.2): the 4 CCK take the class
 * of 20 MHz; the 8 OFDM the larger of the classes of 20 MHz and of the
 * full width of the channel (§3.2, "pour le pilote libre"); chains: those
 * of the CCK and OFDM masks now. Number of entries of ac->rt_att equal to
 * that; *raised: OFDM entries the full width raised. All 0 out of service.
 */
static unsigned int clm_rt_expect(struct brcms_ac *ac, unsigned int *raised)
{
	struct brcms_ac_clm *t = ac->clm;
	int full = brcms_ac_cs_bw(ac->chanspec) - AC_BW_20;
	int nch = hweight8(brcms_ac_chains1(ac)), i, code;
	unsigned int n = 0;
	u8 e, a0;

	*raised = 0;
	if (full < 0 || full > 2)
		full = 0;
	for (i = 0; i < 12; i++) {
		code = i < 8 ? clm_frame_code(1, nch, 1, i) :
			       clm_frame_code(0, nch, 1, i - 8);
		a0 = e = 0;
		if (t->att_on && code >= 0) {
			a0 = t->att[0][code];
			e = i < 8 ? max(a0, t->att[full][code]) : a0;
		}
		e = min_t(u8, e, 31);
		*raised += e != a0;
		n += ac->rt_att[i] == e;
	}
	return n;
}

/* Lines Z0, A1, M1 and X of clean-room spec 32, at each calculation of the targets */
static void clm_log_3c(struct brcms_ac *ac, int W)
{
	struct brcms_ac_clm *t = ac->clm;
	unsigned int n, raised;
	const char *why;
	bool rb, a1;
	u8 ref = brcms_ac_ref_r500(ac);

	if (!t->thr)
		ac_warn(ac, "J8-32-Z0: chanspec %04x: threshold of 0x641 not read back: decision not replayed, the loop does not open\n",
			ac->chanspec);
	else
		ac_info(ac, "J8-32-Z0: chanspec %04x (%u MHz): threshold of 0x641 %u qdBm; setting \"in open loop\" required by the original driver (clean-room spec 32 §3.5 point 1, replayed, not applied): %s; codes whose target is strictly under the threshold: ordinary %u, beamforming %u; equal to it: ordinary %u, beamforming %u (expected: channel 36 \"no\" and 0 ordinary; channel 1 at least one equal)\n",
			ac->chanspec, W, t->thr, t->z0_req ? "YES" : "no",
			t->z0_lt[0], t->z0_lt[1], t->z0_eq[0], t->z0_eq[1]);

	a1 = true;
	for (n = 0; n < 3; n++)
		a1 &= t->odd_up[n] + t->odd_cap[n] == t->odd[n];
	ac_info(ac, "J8-32-A1: chanspec %04x: codes with an odd gap, classes 20/40/80 MHz: %u/%u/%u; byte written (gap + 1) / 2: %u/%u/%u; held at the cap of clean-room spec 16b §3.1: %u/%u/%u: %s (rounding upward kept, clean-room spec 32 §3.1)\n",
		ac->chanspec, t->odd[0], t->odd[1], t->odd[2], t->odd_up[0],
		t->odd_up[1], t->odd_up[2], t->odd_cap[0], t->odd_cap[1],
		t->odd_cap[2], a1 ? "ok" : "DIFFERS");

	n = clm_rt_expect(ac, &raised);
	rb = brcms_ac_rate_pwr_ok(ac, NULL);
	ac_info(ac, "J8-32-M1: chanspec %04x (%u MHz), %u chain(s) in the CCK/OFDM masks: OFDM entries from the larger of the classes of 20 and %u MHz, CCK entries from the class of 20 MHz (clean-room spec 32 §3.2): %u of 12 as computed, %u raised by the class of the full width; fields read back as written: %s: %s\n",
		ac->chanspec, W, hweight8(brcms_ac_chains1(ac)), W, n, raised,
		rb ? "yes" : "NO", n == 12 && rb ? "ok" : "DIFFERS");

	why = brcms_ac_clm_loop_check(ac);
	ac_info(ac, "J8-32-X: chanspec %04x: codes not sent with the loop open (clean-room spec 32 §3.6 point 3: effective target at or under threshold + %u qdB; folded onto an admitted rate), ordinary, classes 20/40/80 MHz: %u/%u/%u; rate entries of the microcode at or under it: %u; reference rate %u kb/s (%s): effective target %s threshold + %u; loop on this channel by clean-room spec 32 §3.6: %s%s\n",
		ac->chanspec, CLM_THR_MARGIN, t->nexcl[0], t->nexcl[1],
		t->nexcl[2], t->rt_low, ref * 500,
		ac->ap.up && ac->ap.r500 ? "beacon" : "lowest basic rate",
		t->thr && t->mk - 2 * (int)brcms_ac_legacy_att(ac, ref) >
		t->thr + CLM_THR_MARGIN ? "above" : "NOT above", CLM_THR_MARGIN,
		why ? "may NOT open: " : "may open", why ? why : "");
}

u8 brcms_ac_ref_r500(struct brcms_ac *ac)
{
	if (ac->ap.up && ac->ap.r500)
		return ac->ap.r500;
	return ac->band_2g ? 2 : 12;	/* 1 or 6 Mb/s */
}

/* TX path: the code of a block is excluded (loop open, clean-room spec 32 §3.6 point 3) */
bool brcms_ac_clm_excl(struct brcms_ac *ac, u8 type, u8 nch, u8 nss, u8 rank,
		       u8 cls)
{
	struct brcms_ac_clm *t = ac->clm;
	int code;

	if (!ac_clm || !t || cls >= 3 || !READ_ONCE(t->att_on))
		return false;
	code = clm_frame_code(type, nch, nss, rank);
	return code >= 0 && READ_ONCE(t->excl[cls][code]);
}

/*
 * Precautions of the free driver for an opening of the loop (clean-room spec 32 §3.6
 * points 2 and 3, §7), mutex held. NULL: the loop may open. In 2.4 GHz,
 * only with the table in service (the exclusion needs the targets of the
 * codes); in 5 GHz without the table, as before (no attenuation, every
 * frame at the retained target).
 */
const char *brcms_ac_clm_loop_check(struct brcms_ac *ac)
{
	struct brcms_ac_clm *t = ac->clm;
	u8 att;

	if (!ac_clm || !t || !t->att_on)
		return ac->band_2g ?
		       "2.4 GHz: the loop opens only with Apple's country table in service on the channel (ac_clm=1; clean-room spec 32 §3.6)" :
		       NULL;
	if (!t->thr)
		return "threshold of 0x641 not read back: the precautions of clean-room spec 32 §3.6 cannot be judged";
	att = brcms_ac_legacy_att(ac, brcms_ac_ref_r500(ac));
	if (t->mk - 2 * (int)att <= t->thr + CLM_THR_MARGIN)
		return "the reference rate (beacon, or lowest basic rate) has its effective target at or under threshold + 6 (clean-room spec 32 §3.6 point 2)";
	if (t->rt_low)
		return "a rate entry of the microcode (acks, CTS) has its effective target at or under threshold + 6 (clean-room spec 32 §7; precaution, left open by the spec)";
	return NULL;
}

/*
 * A 40 or 80 MHz channel opens the
 * loop only with the table in service on it and every class of frames of
 * the channel computed (clean-room spec 31 §3.7, §3.11 point 1): then the retained
 * target is the minimum of ours and of the original driver's high target
 * over every class (§3.9 point 2), and the exclusion of clean-room spec 32 §3.6 point
 * 3 is judged in each class (clm_att_build). In 5 GHz without the table, a
 * 20 MHz channel may open as before; a wide one may not. Mutex held. NULL:
 * the conditions of this file hold (brcms_ac_clm_loop_check is apart).
 */
const char *brcms_ac_clm_wide_check(struct brcms_ac *ac)
{
	struct brcms_ac_clm *t = ac->clm;

	if (!ac_clm || !t)
		return "40/80 MHz: the loop opens only with Apple's country table in service on the channel (ac_clm=1; J8 pass 4)";
	if (!t->ok || !t->cs_valid || t->cs != ac->chanspec || !t->cs_used ||
	    !READ_ONCE(t->att_on))
		return "40/80 MHz: country table not in service on this channel (J8 pass 4)";
	if (!t->cls_want || (t->cls_done & t->cls_want) != t->cls_want)
		return "40/80 MHz: a class of frames of the channel not computed (clean-room spec 31 §3.7; J8 pass 4)";
	if (!t->thr)
		return "threshold of 0x641 not read back: the exclusion cannot be judged in each class";
	return NULL;
}

/* how: 0 lower rate of the same family, 1 reference rate, 2 refused */
void brcms_ac_clm_fold(struct brcms_ac *ac, bool first, int how)
{
	struct brcms_ac_clm *t = ac->clm;

	if (!t || how < 0 || how > 2)
		return;
	t->fold_all[how]++;
	if (first)
		t->fold_main[how]++;
}

/*
 * M2 (clean-room spec 32 §3.4, §6): after a change of the TX chains in service, the
 * twelve rate entries were rewritten for the new number of chains (more
 * strict than the original driver, §3.4 "pour le pilote libre"), and the
 * beacon word with the template. Mutex held, MAC running.
 */
void brcms_ac_clm_m2(struct brcms_ac *ac, u8 prev, u8 now)
{
	struct brcms_ac_clm *t = ac->clm;
	unsigned int n, raised;
	bool rb;
	int b;

	if (!ac_clm || !t)
		return;
	if (t->att_on)
		t->rt_low = clm_rt_low(ac);
	n = clm_rt_expect(ac, &raised);
	rb = brcms_ac_rate_pwr_ok(ac, NULL);
	b = brcms_ac_bcn_pc1_check(ac);
	ac_info(ac, "J8-32-M2: TX chains %x -> %x in service, no tune: rate entries rewritten for %u chain(s) in the CCK/OFDM masks: %u of 12 as computed for that number, read back as written: %s; beacon word 0x0ce %s; rate entries at or under threshold + 6: %u%s: %s\n",
		prev, now, hweight8(brcms_ac_chains1(ac)), n, rb ? "yes" : "NO",
		b < 0 ? "not checked (no BSS)" : b == 2 ? "not checked (template busy, rewritten later)" :
		b ? "as computed" : "DIFFERS", t->rt_low,
		t->rt_low && READ_ONCE(ac->lp.open) ?
		" (loop open: the precaution of clean-room spec 32 §7 is judged again at the next tune)" : "",
		n == 12 && rb && b != 0 ? "ok" : "DIFFERS");
}

/*
 * Called by the target calculation of ac_tssi.c (clean-room spec 23 §3.5), mutex
 * held, with tgt[] the loop targets of today (high target with the limit
 * of mac80211, less our backoff). Each becomes the smaller of itself and
 * the high target of the original driver under "EU"/45 at the width of
 * the chanspec (clean-room spec 31 §3.9). Never raises one.
 */
/* Counters of another chanspec: logged, then zeroed */
static void clm_cnt_chan(struct brcms_ac *ac, u16 cs)
{
	struct brcms_ac_clm *t = ac->clm;

	if (t->cnt_cs == cs)
		return;
	if (t->cnt_cs)
		brcms_ac_clm_stats(ac, "before the channel change");
	memset(t->cnt, 0, sizeof(t->cnt));
	t->cnt_nocode = 0;
	memset(t->fold_main, 0, sizeof(t->fold_main));
	memset(t->fold_all, 0, sizeof(t->fold_all));
	t->cnt_cs = cs;
}

/* Every attenuation back to 0, the level of today; rate entries rewritten */
static void clm_att_zero(struct brcms_ac *ac)
{
	struct brcms_ac_clm *t = ac->clm;

	WRITE_ONCE(t->att_on, false);
	memset(t->natt, 0, sizeof(t->natt));
	memset(t->nexcl, 0, sizeof(t->nexcl));
	t->rt_low = 0;
	brcms_ac_rate_att_write(ac);
}

/*
 * Pass 3b: no target for the channel (ac_tssi.c, clean-room spec 23): no per-frame
 * attenuation either. Mutex held.
 */
void brcms_ac_clm_off(struct brcms_ac *ac, u16 cs, const char *why)
{
	struct brcms_ac_clm *t = ac->clm;
	bool was;

	if (!ac_clm || !t)
		return;
	clm_cnt_chan(ac, cs);
	was = t->att_on;
	clm_att_zero(ac);
	if (was || brcms_ac_tssi_log())
		ac_warn(ac, "J8-31-K: chanspec %04x: no target (%s): per-frame attenuation 0 on every frame, as before\n",
			cs, why);
}

void brcms_ac_clm_apply(struct brcms_ac *ac, u16 cs, s16 *tgt)
{
	struct brcms_ac_clm *t = ac->clm;
	struct clm_chan *r;
	struct clm_res res, rw;
	const char *why;
	bool log, g2 = ac->band_2g;
	int W, c, k, nrt = 0;
	u8 prim = brcms_ac_cs_primary(cs), cen;

	if (!ac_clm || !t)
		return;
	clm_cnt_chan(ac, cs);
	log = !t->cs_valid || t->cs != cs || brcms_ac_tssi_log();
	t->cs = cs;
	t->cs_valid = true;
	t->cs_used = false;
	t->cls_done = 0;
	t->cls_want = 0;
	if (!t->ok) {
		t->refused++;
		t->cs_why = t->why;
		clm_att_zero(ac);
		if (log)
			ac_warn(ac, "J8-31-K: chanspec %04x: country table not used (%s): targets %d %d %d qdBm kept, per-frame attenuation 0\n",
				cs, t->why, tgt[0], tgt[1], tgt[2]);
		return;
	}
	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r) {
		clm_att_zero(ac);
		return;
	}
	W = brcms_ac_cs_bw(cs) == AC_BW_80 ? 80 :
	    brcms_ac_cs_bw(cs) == AC_BW_40 ? 40 : 20;
	t->cls_want = BIT(clm_cls(W) + 1) - 1;
	t->cls_done = 0;
	why = clm_target(t, ac, t->eu, W, AC_CS_CHAN(cs), prim, r, &res, t->ct,
			 t->zl);
	if (!why)
		for (k = 0; k < 3; k++)
			if (r->has[k])
				t->cls_done |= BIT(k);
	t->cs_why = why;
	if (why) {
		t->refused++;
		clm_att_zero(ac);
		if (log)
			ac_warn(ac, "J8-31-K: chanspec %04x (%u MHz, primary %u): no target from the country table (%s): targets %d %d %d qdBm kept, per-frame attenuation 0\n",
				cs, W, prim, why, tgt[0], tgt[1], tgt[2]);
		goto out;
	}
	t->uses++;
	t->cs_used = true;
	for (c = 0; c < AC_NCHAIN; c++) {
		t->apple[c] = res.hi[c];
		t->ours[c] = tgt[c];
		if (c < ac->nchains && res.hi[c] < tgt[c]) {
			tgt[c] = res.hi[c];
			t->lowered++;
		}
		t->kept[c] = tgt[c];
	}
	/*
	 * Pass 3b: per-frame attenuation from the retained targets (clean-room spec 16b
	 * §3.1 steps 1 and 2), in service, then the rate entries of the
	 * microcode (step 4). The beacon word takes it with its next template.
	 */
	clm_att_build(t, ac->nchains, r->has, ac->tx_thr);
	clm_z0(t, ac->tx_thr);
	WRITE_ONCE(t->att_on, true);
	brcms_ac_rate_att_write(ac);
	t->rt_low = clm_rt_low(ac);
	for (k = 0; k < 12; k++)
		nrt += ac->rt_att[k] != 0;
	if (log)
		clm_log_3c(ac, W);
	if (log && brcms_ac_bf_logs())	/* J9 pass 4: F6, S2 (clean-room spec 37) */
		brcms_ac_clm_f6_log(ac);
	/* the three widths around the primary, for the log (5 GHz) */
	for (k = 0; k < 3; k++) {
		int Wk = k == 0 ? 20 : k == 1 ? 40 : 80;

		cen = Wk == 20 ? prim : g2 ? 0 : clm_centre(Wk, prim);
		t->wcentre[k] = cen;
		t->w_why[k] = !cen ? (g2 ? "2.4 GHz: 20 MHz only" : "no channel of this width") :
			      clm_target(t, ac, t->eu, Wk, cen, prim, r, &rw, NULL,
					 NULL);
		for (c = 0; c < AC_NCHAIN; c++)
			t->w[k][c] = t->w_why[k] ? 0 : rw.hi[c];
	}
	if (log) {
		char wb[3][48];

		for (k = 0; k < 3; k++) {
			if (t->w_why[k])
				scnprintf(wb[k], sizeof(wb[k]), "none");
			else
				scnprintf(wb[k], sizeof(wb[k]), "%d %d %d (centre %u)",
					  t->w[k][0], t->w[k][1], t->w[k][2],
					  t->wcentre[k]);
		}
		ac_info(ac, "J8-31-K: chanspec %04x (%u MHz, primary %u): target of the original driver under \"EU\"/45 (clean-room spec 31 §3.9, every class; beamforming codes left out, their own %d %d %d) %d %d %d qdBm (most constrained code with a limit: %d %d %d, reached through the per-frame attenuation); ours %d %d %d; retained %d %d %d: chain 0 by %s, chain 1 by %s, chain 2 by %s; at 20/40/80 MHz for this primary: %s / %s / %s; T11 %u, C2 %u; classes of frames computed for this channel %x of %x; loop %s; per-frame attenuation (clean-room spec 16b, pass 3b) in service: ordinary codes attenuated in the classes of 20/40/80 MHz %u/%u/%u, rate entries of the microcode attenuated %d of 12\n",
			cs, W, prim, res.hi_bf[0], res.hi_bf[1], res.hi_bf[2],
			t->apple[0], t->apple[1], t->apple[2], res.lo[0],
			res.lo[1], res.lo[2], t->ours[0],
			t->ours[1], t->ours[2], t->kept[0], t->kept[1], t->kept[2],
			t->apple[0] < t->ours[0] ? "the country table" :
			t->apple[0] == t->ours[0] ? "both (equal)" : "ours",
			t->apple[1] < t->ours[1] ? "the country table" :
			t->apple[1] == t->ours[1] ? "both (equal)" : "ours",
			t->apple[2] < t->ours[2] ? "the country table" :
			t->apple[2] == t->ours[2] ? "both (equal)" : "ours",
			wb[0], wb[1], wb[2], res.t11, res.c2, t->cls_done,
			t->cls_want,
			brcms_ac_tssi_loop_wide() && !g2 ?
			"opened in 20 MHz, and in 40 and 80 MHz (ac_txpwr_loop_wide, J8 pass 4)" :
			"opened only in 20 MHz", t->natt[0],
			t->natt[1], t->natt[2], nrt);
	}
out:
	kfree(r);
}

/*
 * Pass 3b, TX path: attenuation of a rate block, half dB, 0 to 31 (clean-room spec
 * 16b §2.1). type, nch, nss, rank: see clm_frame_code; cls: width of the
 * frame (0, 1, 2 for 20, 40, 80 MHz). count: main rate of a host frame,
 * into the counters. 0 whenever the table is not in service.
 */
u8 brcms_ac_clm_att(struct brcms_ac *ac, u8 type, u8 nch, u8 nss, u8 rank,
		    u8 cls, bool count)
{
	struct brcms_ac_clm *t = ac->clm;
	int code;
	u8 v = 0;

	if (!ac_clm || !t)
		return 0;
	code = clm_frame_code(type, nch, nss, rank);
	if (code >= 0 && cls < 3 && READ_ONCE(t->att_on))
		v = min_t(u8, READ_ONCE(t->att[cls][code]), 31);
	if (!count)
		return v;
	if (code < 0 || cls >= 3) {
		t->cnt_nocode++;
	} else {
		typeof(t->cnt[0][0]) *p = &t->cnt[cls][nch - 1];

		p->n++;
		if (v) {
			p->natt++;
			p->sum += v;
			p->max = max(p->max, v);
		}
	}
	return v;
}

/*
 * J9 pass 4 (clean-room spec 37 §3.2, §3.6): attenuation of a rate code given by its
 * number (clean-room spec 31 §3.3), half dB, for the TX path. -1 when the table is not
 * in service on the channel (no STBC, no beamforming then: the attenuation
 * of their codes cannot be known); -3 when the code is excluded with the
 * loop open (clean-room spec 32 §3.6 point 3). *nolim: the code has no limit at this
 * class, or the board does not cap it (an STBC or beamforming code is then
 * never sent, §3.2, §3.6 "sans plafond"; an ordinary one keeps the
 * attenuation of clm_code_tgt, the floor). zl[cls][code] is computed with
 * the targets of the channel: a value other than CLM_NOCAP means a limit
 * and a cap.
 */
int brcms_ac_clm_code_att(struct brcms_ac *ac, unsigned int code, u8 cls,
			  bool *nolim)
{
	struct brcms_ac_clm *t = ac->clm;

	*nolim = false;
	if (!ac_clm || !t || cls >= 3 || code >= CLM_NCODE ||
	    !READ_ONCE(t->att_on))
		return -1;
	*nolim = READ_ONCE(t->zl[cls][code]) == CLM_NOCAP;
	if (READ_ONCE(t->excl[cls][code]))
		return -3;
	return min_t(u8, READ_ONCE(t->att[cls][code]), 31);
}

/*
 * J9 pass 4 (clean-room spec 37 §3.9, clean-room spec 31 §3.3 revised): bit 3 of byte 8 of the
 * definition of "EU"/45, "beamforming permitted". 1 or 0; -1 with *why set
 * when the table is not in use (beamforming refused then).
 */
int brcms_ac_clm_bf_permitted(struct brcms_ac *ac, const char **why)
{
	const struct brcms_ac_clm *t = ac->clm;

	if (!ac_clm || !t) {
		*why = "country table not loaded (ac_clm=0)";
		return -1;
	}
	if (!t->ok || !t->b || t->eu < 0) {
		*why = t->why ? t->why : "country table not in use";
		return -1;
	}
	*why = NULL;
	return !!(t->b[t->cdefs + CLM_DEF_LEN * t->eu + 8] & 0x08);
}

/*
 * J9 pass 4, F6 of clean-room spec 37 and S2/S4 "sans émettre": for the channel of the
 * table and each class computed, targets (qdBm, chain 0, the lowest over
 * the chains in brackets when it differs) of the beamforming codes at three
 * chains (one and two streams) and their gaps with (a) the ordinary code of
 * the same MCS at three chains, (b) the ordinary code at one chain; then
 * the attenuations (half dB) of the STBC codes at two chains next to the
 * ordinary codes at one chain. "-" = no limit. Logs only. Mutex held.
 */
static s16 clm_tmin(const struct brcms_ac_clm *t, int cls, int code, int nch)
{
	s16 v = CLM_NOCAP;
	int c;

	for (c = 0; c < nch && c < AC_NCHAIN; c++)
		if (t->ct[c][cls][code] != CLM_NOCAP)
			v = min(v, t->ct[c][cls][code]);
	return v;
}

void brcms_ac_clm_f6_log(struct brcms_ac *ac)
{
	static const u8 bf[2] = { 150, 160 }, ord3[2] = { 76, 96 }, ord1 = 12;
	struct brcms_ac_clm *t = ac->clm;
	char *s;
	int cls, n, m, len, code, nlim, neg_a;
	s16 tb, ta, t1;

	if (!ac_clm || !t || !t->att_on || !t->cs_used)
		return;
	s = kmalloc(1024, GFP_KERNEL);
	if (!s)
		return;
	for (cls = 0; cls < 3; cls++) {
		if (!(t->cls_done & BIT(cls)))
			continue;
		for (n = 0; n < 2; n++) {
			len = 0;
			nlim = 0;
			neg_a = 0;
			for (m = 0; m < 10; m++) {
				code = bf[n] + m;
				tb = clm_tmin(t, cls, code, ac->nchains);
				ta = clm_tmin(t, cls, ord3[n] + m, ac->nchains);
				t1 = n ? CLM_NOCAP : clm_tmin(t, cls, ord1 + m, 1);
				if (t->zl[cls][code] == CLM_NOCAP) {
					nlim++;
					len += scnprintf(s + len, 1024 - len,
							 " %u:-", m);
					continue;
				}
				if (ta != CLM_NOCAP && ta - tb < 0)
					neg_a++;
				len += scnprintf(s + len, 1024 - len,
						 " %u:%d(a%+d", m, tb,
						 ta == CLM_NOCAP ? 0 : ta - tb);
				if (t1 != CLM_NOCAP)
					len += scnprintf(s + len, 1024 - len,
							 ",b%+d", t1 - tb);
				len += scnprintf(s + len, 1024 - len, ",att %u)",
						 t->att[cls][code]);
			}
			ac_info(ac, "J9-37-F6: chanspec %04x, class %u MHz, beamforming codes at three chains, %u stream(s) (MCS:target qdBm(a gap with the ordinary code at three chains, b gap with the ordinary code at one chain, qdB; attenuation half dB)):%s; codes without a limit %u; negative (a) gaps %u (expected 0 in 20 MHz, clean-room spec 31 T6)\n",
				t->cs, 20 << cls, n + 1, s, nlim, neg_a);
		}
		len = 0;
		for (m = 0; m < 10; m++) {
			bool n2, n1;
			int a2 = brcms_ac_clm_code_att(ac, 44 + m, cls, &n2);
			int a1 = brcms_ac_clm_code_att(ac, ord1 + m, cls, &n1);

			len += scnprintf(s + len, 1024 - len, " %u:", m);
			len += n2 ? scnprintf(s + len, 1024 - len, "-") :
			       a2 < 0 ? scnprintf(s + len, 1024 - len, "x") :
			       scnprintf(s + len, 1024 - len, "%d", a2);
			len += a1 < 0 ? scnprintf(s + len, 1024 - len, "/x") :
			       scnprintf(s + len, 1024 - len, "/%d%s", a1,
					 n1 ? "-" : "");
		}
		ac_info(ac, "J9-37-S2: chanspec %04x, class %u MHz: attenuation (half dB) of the STBC codes 44-53 (two chains) / ordinary codes 12-21 (one chain), by MCS:%s (\"-\" no limit: no STBC at that MCS, an ordinary code keeps its attenuation; \"x\" excluded with the loop open)\n",
			t->cs, 20 << cls, s);
	}
	kfree(s);
}

/* "frames/attenuated mean/max" of one counter; mean over all frames */
static void clm_cnt_str(char *s, size_t n, const struct brcms_ac_clm *t,
			int cls, int ch)
{
	u32 f = t->cnt[cls][ch].n;
	u64 m10 = f ? div_u64(t->cnt[cls][ch].sum * 10, f) : 0;

	scnprintf(s, n, "%u/%u %llu.%llu/%u", f, t->cnt[cls][ch].natt,
		  m10 / 10, m10 % 10, t->cnt[cls][ch].max);
}

/* Counters of the attenuation applied (J8-31-A), mutex held */
void brcms_ac_clm_stats(struct brcms_ac *ac, const char *when)
{
	struct brcms_ac_clm *t = ac->clm;
	char s[3][AC_NCHAIN][40];
	int cls, ch, nrt = 0;

	if (!ac_clm || !t || !t->cnt_cs)
		return;
	for (cls = 0; cls < 3; cls++)
		for (ch = 0; ch < AC_NCHAIN; ch++)
			clm_cnt_str(s[cls][ch], sizeof(s[cls][ch]), t, cls, ch);
	for (ch = 0; ch < 12; ch++)
		nrt += ac->rt_att[ch] != 0;
	ac_info(ac, "J8-31-A: chanspec %04x (%s): per-frame attenuation applied to the frames of the host (main rate; frames/attenuated mean/max, half dB): 20 MHz, 1/2/3 chains: %s, %s, %s; 40 MHz: %s, %s, %s; 80 MHz: %s, %s, %s; frames without a rate code (attenuation 0) %u; attenuation %s; rate entries of the microcode attenuated %d of 12; beacon %s; J8-32-X folds with the loop open (main rate / every block): lower rate %u/%u, reference rate %u/%u, refused %u/%u\n",
		t->cnt_cs, when, s[0][0], s[0][1], s[0][2], s[1][0], s[1][1],
		s[1][2], s[2][0], s[2][1], s[2][2], t->cnt_nocode,
		t->att_on ? "in service" : "0 (table not used on this channel)",
		nrt, !ac->ap.up ? "none (no BSS)" :
		(ac->ap.pc1 >> 3) ? "attenuated" : "not attenuated",
		t->fold_main[0], t->fold_all[0], t->fold_main[1],
		t->fold_all[1], t->fold_main[2], t->fold_all[2]);
}

static int ac_clm_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	struct brcms_ac_clm *t = ac->clm;
	int k;

	mutex_lock(&ac->mtx);
	if (!t) {
		seq_printf(s, "country table: %s\n",
			   ac_clm ? "not loaded" : "closed (ac_clm=0)");
		goto out;
	}
	seq_printf(s, "country table: %s; marks %u, candidates %u, window %u bytes; definitions %u; \"EU\"/45 %s, \"#a\"/0 %s\n",
		   t->ok ? "in use" : t->why ? t->why : "not used", t->marks,
		   t->cands, t->len, t->ncdef, t->eu >= 0 ? "found" : "absent",
		   t->a0 >= 0 ? "found" : "absent");
	seq_printf(s, "last chanspec %04x: %s%s%s; target of the original driver %d %d %d qdBm, ours %d %d %d, retained %d %d %d; uses %u, chains lowered %u, refusals %u\n",
		   t->cs, t->cs_used ? "used" : "not used",
		   t->cs_why ? ": " : "", t->cs_why ? t->cs_why : "",
		   t->apple[0], t->apple[1], t->apple[2], t->ours[0], t->ours[1],
		   t->ours[2], t->kept[0], t->kept[1], t->kept[2], t->uses,
		   t->lowered, t->refused);
	for (k = 0; k < 3; k++)
		seq_printf(s, "%u MHz (centre %u): %s%d %d %d\n",
			   k == 0 ? 20 : k == 1 ? 40 : 80, t->wcentre[k],
			   t->w_why[k] ? t->w_why[k] : "", t->w[k][0], t->w[k][1],
			   t->w[k][2]);
	seq_printf(s, "per-frame attenuation (pass 3b): %s; ordinary codes attenuated 20/40/80 MHz %u/%u/%u; rate entries +0x0e: %s\n",
		   t->att_on ? "in service" : "0 everywhere", t->natt[0],
		   t->natt[1], t->natt[2],
		   memchr_inv(ac->rt_att, 0, sizeof(ac->rt_att)) ?
		   "some attenuated" : "all 0");
	for (k = 0; k < 3; k++) {
		char c1[40], c2[40], c3[40];

		clm_cnt_str(c1, sizeof(c1), t, k, 0);
		clm_cnt_str(c2, sizeof(c2), t, k, 1);
		clm_cnt_str(c3, sizeof(c3), t, k, 2);
		seq_printf(s, "host frames of %u MHz, chanspec %04x, 1/2/3 chains (frames/attenuated mean/max, half dB): %s, %s, %s\n",
			   k == 0 ? 20 : k == 1 ? 40 : 80, t->cnt_cs, c1, c2, c3);
	}
	seq_printf(s, "frames without a rate code: %u\n", t->cnt_nocode);
	seq_printf(s, "clean-room spec 32: threshold %u qdBm; Z0 required %s (strictly under: ordinary %u, beamforming %u; equal: %u, %u); A1 odd gaps %u/%u/%u, written (gap + 1) / 2 %u/%u/%u, at the cap %u/%u/%u; excluded with the loop open %u/%u/%u; rate entries at or under threshold + 6: %u; folds (main / all): lower %u/%u, reference %u/%u, refused %u/%u; loop check: %s\n",
		   t->thr, t->z0_req ? "yes" : "no", t->z0_lt[0], t->z0_lt[1],
		   t->z0_eq[0], t->z0_eq[1], t->odd[0], t->odd[1], t->odd[2],
		   t->odd_up[0], t->odd_up[1], t->odd_up[2], t->odd_cap[0],
		   t->odd_cap[1], t->odd_cap[2], t->nexcl[0], t->nexcl[1],
		   t->nexcl[2], t->rt_low, t->fold_main[0], t->fold_all[0],
		   t->fold_main[1], t->fold_all[1], t->fold_main[2],
		   t->fold_all[2],
		   brcms_ac_clm_loop_check(ac) ? brcms_ac_clm_loop_check(ac) :
		   "may open");
out:
	mutex_unlock(&ac->mtx);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_clm);

void brcms_ac_clm_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	if (!IS_ERR_OR_NULL(dir))
		debugfs_create_file("clm", 0444, dir, ac, &ac_clm_fops);
}
