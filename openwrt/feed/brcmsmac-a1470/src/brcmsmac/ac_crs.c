// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: calibration of the carrier sense minimum from the noise
 * measurement of the microcode.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 33: §2 (registers, state),
 *    §3.1 to §3.5 (what is read, when, computed, written, reset), §3.6
 *    (bounds, guards a to d), §3.7 (widths), §3.9 (duty cycle words: read
 *    only), §6 (assertions S1 to S8, D1);
 *  - clean-room spec 12 §3.6 (registers and order of the
 *    writes, at the tune) and its revision note of 22/11/2026;
 *  - clean-room spec 28b §3.5 (measurement);
 *  - clean-room spec 28 §3.8 steps 7 and 9;
 *  - clean-room spec 15b §4.2 (counters of the
 *    microcode at 0x0E0, positions of struct macstat of d11.h).
 *
 * Radio safety: this is reception only. Nothing here writes the shared
 * memory or a transmit register; the duty cycle words are read and logged.
 * The only writes are the carrier sense registers of clean-room spec 12 §3.6, MAC
 * suspended, with values of the table of the width (extracted on the board
 * by a1470-fwcutter), never above its rank 14 (the value of the init).
 *
 * Off by default (ac_crs_cal=0): the tune keeps the rule of clean-room spec 12 (rank
 * 14 without a measurement) and nothing is written after it. Reserve of the
 * spec review: only the chain 0 threshold follows the
 * noise; the offsets of chains 1 and 2 stay 0 unless ac_crs_offs=1, the
 * reading of clean-room spec 33 §3.4 step 3 (threshold of the chain minus 0x36), whose
 * meaning for the PHY is [INCONNU] (§7, question 2).
 *
 * Deviation from the original, on the safe side: a measurement asked before
 * a tune and finished after it is dropped (§7 leaves the case open), and a
 * measurement is used at the next turn of the PHY watchdog, mutex held, not
 * in the interrupt thread (PHY accesses are not shared with it).
 */

#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define rd(ac, a)		brcms_ac_phy_read(ac, a)
#define mod(ac, a, m, v)	brcms_ac_phy_mod(ac, a, m, v)

static bool ac_crs_cal;
module_param(ac_crs_cal, bool, 0444);
MODULE_PARM_DESC(ac_crs_cal,
		 "AC cores: carrier sense threshold calibration from the noise measurement (clean-room spec 33); 0 = none, thresholds of the tune (rank 14)");

static bool ac_crs_offs;
module_param(ac_crs_offs, bool, 0444);
MODULE_PARM_DESC(ac_crs_offs,
		 "AC cores, with ac_crs_cal=1: offsets of chains 1 and 2 = their threshold minus 0x36 (clean-room spec 33 §3.4 step 3, essay); 0 = offsets 0 (reserve of the spec review)");

static bool ac_crs_log;
module_param(ac_crs_log, bool, 0644);
MODULE_PARM_DESC(ac_crs_log,
		 "AC cores: receive counters of the microcode read at each turn, a J8-33-G line every 30 turns, a J8-33-A line at each tune and every decision logged; also without ac_crs_cal");

#define AC_CRS_LVL		67	/* noise in dBm to level (§2.2) */
#define AC_CRS_HYST		3	/* AC-PHY rev 1 (§3.3 step 4) */
#define AC_CRS_BASE		0x36	/* fallback and base of the offsets */
#define AC_CRS_TOP		14	/* last rank, value of the init */
#define AC_CRS_LOG_WRITES	20	/* write lines kept at each tune */

/* §3.7: scale to 20 MHz and rank offset, by width code 20/40/80 MHz */
static const int ac_crs_scale[3] = { 0, 3, 7 };
static const int ac_crs_roff[3] = { 34, 33, 30 };

/* Microcode counters (15b §4.2), offsets in struct macstat of d11.h */
#define AC_M_MACSTAT		0x0e0
static const struct {
	u16 off;
	const char *name;
} ac_crs_mc[AC_CRS_NMC] = {
	{ 0x2e, "rxcrsglitch" },
	{ 0x2c, "rxbadplcp" },
	{ 0x2a, "rxbadfcs" },
	{ 0x30, "rxstrt" },
	{ 0x78, "bphy_rxcrsglitch" },
	{ 0x7e, "bphy_badplcp" },
};

/* Duty cycle words (clean-room spec 28 §2.3, clean-room spec 33 §3.9): read only */
#define AC_M_DUTY_CCK		0x0a4
#define AC_M_DUTY_OFDM		0x0b4
#define AC_M_DUTY_THRESH	0x0d6

bool brcms_ac_crs_on(void)
{
	return ac_crs_cal;
}

static int ac_crs_wk(u16 cs)
{
	return clamp_t(int, brcms_ac_cs_bw(cs) - AC_BW_20, 0, 2);
}

/* Sub-band of the kept level (§3.7): 0 for 2.4 GHz, 1 to 4 in 5 GHz */
static int ac_crs_sub(struct brcms_ac *ac, u16 cs)
{
	if (!AC_CS_IS_5G(cs))
		return 0;
	return brcms_ac_subband(ac, 5000 + 5 * AC_CS_CHAN(cs));
}

static bool ac_crs_active(struct brcms_ac *ac, int c)
{
	return c < ac->nchains && (ac->rxchain & BIT(c));
}

static bool ac_crs_tbl_ok(const u8 *t)
{
	int i;

	for (i = 1; i <= AC_CRS_TOP; i++)
		if (t[i] <= t[i - 1])
			return false;
	return true;
}

static const char *ac_crs_regime(void)
{
	return ac_crs_offs ?
	       "offsets = threshold - 0x36 (ac_crs_offs=1, essay)" :
	       "chain 0 only, offsets 0";
}

/*
 * Clean-room spec 12 §3.6 step 4, MAC suspended by the caller: chain 0 in the bits 7:0
 * of its eight registers, then each offset in both halves of 0x910..0x913
 * and 0xB10..0xB13; a chain out of the receive mask is not written.
 */
void brcms_ac_crs_put(struct brcms_ac *ac, u8 thr0, s8 d1, s8 d2)
{
	int i, c;

	if (ac->rxchain & BIT(0))
		for (i = 0; i < 8; i++)
			mod(ac, brcms_ac_crs_regs[i], 0x00ff, thr0);
	for (c = 1; c < AC_NCHAIN; c++) {
		u16 base = c == 1 ? 0x910 : 0xb10;
		u8 d = c == 1 ? (u8)d1 : (u8)d2;

		if (!ac_crs_active(ac, c))
			continue;
		mod(ac, base + 0, 0xff00, d << 8);
		mod(ac, base + 0, 0x00ff, d);
		mod(ac, base + 2, 0xff00, d << 8);
		mod(ac, base + 2, 0x00ff, d);
		mod(ac, base + 1, 0x00ff, d);
		mod(ac, base + 1, 0xff00, d << 8);
		mod(ac, base + 3, 0x00ff, d);
		mod(ac, base + 3, 0xff00, d << 8);
	}
}

/* Read-back, MAC suspended: v = 0x324.. (8), o = 0x910..3 then 0xb10..3 */
static bool ac_crs_readback(struct brcms_ac *ac, u8 thr0, s8 d1, s8 d2,
			    u16 *v, u16 *o)
{
	bool ok = true;
	int i, c;

	for (i = 0; i < 8; i++) {
		v[i] = rd(ac, brcms_ac_crs_regs[i]);
		if (ac->rxchain & BIT(0))
			ok &= (v[i] & 0xff) == thr0;
	}
	for (c = 1; c < AC_NCHAIN; c++) {
		u8 d = c == 1 ? (u8)d1 : (u8)d2;
		u16 want = (u16)d << 8 | d;

		for (i = 0; i < 4; i++) {
			u16 r = rd(ac, (c == 1 ? 0x910 : 0xb10) + i);

			o[4 * (c - 1) + i] = r;
			if (ac_crs_active(ac, c))
				ok &= r == want;
		}
	}
	return ok;
}

/*
 * §3.4 steps 1 to 4 with the bounds of §3.6 a, b:
 * returns NULL, or why the offsets of chains 1 and 2 are refused.
 */
static const char *ac_crs_choose(struct brcms_ac *ac, const u8 *tbl,
				 const u8 *rank, u8 *thr0, s8 *d, u8 *floor)
{
	u8 top = tbl[AC_CRS_TOP], thr[AC_NCHAIN] = { 0 };
	int c;

	*floor = 0;
	for (c = 0; c < AC_NCHAIN; c++) {
		d[c] = 0;
		if (!ac_crs_active(ac, c))
			continue;
		thr[c] = tbl[min_t(u8, rank[c], AC_CRS_TOP)];		/* 1 */
		if (thr[c] > *floor)					/* 4 */
			*floor = thr[c];
	}
	*thr0 = ac_crs_active(ac, 0) ? thr[0] : AC_CRS_BASE;		/* 2 */
	if (*thr0 > top) {	/* guard b; cannot happen with a checked table */
		*thr0 = top;
		return "threshold of chain 0 above rank 14";
	}
	if (!ac_crs_offs || !ac_crs_active(ac, 0))
		return NULL;	/* offsets 0 (reserve, or 0x36 with 0) */
	for (c = 1; c < AC_NCHAIN; c++)					/* 3 */
		if (ac_crs_active(ac, c))
			d[c] = (s8)(thr[c] - AC_CRS_BASE);
	for (c = 1; c < AC_NCHAIN; c++)		/* guard b, sense [DÉDUIT] */
		if (ac_crs_active(ac, c) && *thr0 + d[c] > top) {
			d[1] = d[2] = 0;
			return "threshold of chain 0 plus an offset above rank 14";
		}
	return NULL;
}

/*
 * Write, read back, and on a difference put the init threshold back (rank
 * 14, offsets 0) and stop the calibration until the module is reloaded.
 */
static bool ac_crs_apply(struct brcms_ac *ac, const u8 *tbl, u8 thr0,
			 const s8 *d, u16 *v, u16 *o, const char *when)
{
	struct brcms_ac_crs *k = &ac->crs;
	bool ok;

	if (!brcms_ac_mac_suspend(ac)) {
		brcms_ac_mac_enable(ac);
		k->susp_fail++;
		k->dead = true;
		ac_err(ac, "J8-33: %s: MAC not suspended: nothing written; calibration STOPPED until reload, the next tune writes the init threshold\n",
		       when);
		return false;
	}
	brcms_ac_crs_put(ac, thr0, d[1], d[2]);
	ok = ac_crs_readback(ac, thr0, d[1], d[2], v, o);
	if (!ok) {
		u16 v2[8], o2[8];
		bool back;

		brcms_ac_crs_put(ac, tbl[AC_CRS_TOP], 0, 0);
		back = ac_crs_readback(ac, tbl[AC_CRS_TOP], 0, 0, v2, o2);
		brcms_ac_mac_enable(ac);
		k->rb_fail++;
		k->dead = true;
		k->thr0 = tbl[AC_CRS_TOP];
		memset(k->rank, AC_CRS_TOP, sizeof(k->rank));
		memset(k->off, 0, sizeof(k->off));
		ac_err(ac, "J8-33: %s: read-back DIFFERS (asked %02x, offsets %d %d; read 0x324.. %04x %04x %04x %04x %04x %04x %04x %04x, 0x910..3 %04x %04x %04x %04x, 0xb10..3 %04x %04x %04x %04x): init threshold %02x put back (%s); calibration STOPPED until reload\n",
		       when, thr0, d[1], d[2], v[0], v[1], v[2], v[3], v[4],
		       v[5], v[6], v[7], o[0], o[1], o[2], o[3], o[4], o[5],
		       o[6], o[7], tbl[AC_CRS_TOP],
		       back ? "read back ok" : "read back DIFFERS TOO");
		return false;
	}
	brcms_ac_mac_enable(ac);
	return true;
}

static void ac_crs_duty(struct brcms_ac *ac, u16 *w)
{
	w[0] = brcms_ac_read_shm(ac, AC_M_DUTY_CCK);
	w[1] = brcms_ac_read_shm(ac, AC_M_DUTY_OFDM);
	w[2] = brcms_ac_read_shm(ac, AC_M_DUTY_THRESH);
}

/*
 * §3.5 and §3.3 "tune" mode, from clean-room spec 12 §3.6 (step 11 of the tune),
 * mutex held. Always resets the state of the tune; writes only with
 * ac_crs_cal=1 and returns true when it wrote (or refused to write after a
 * failed read-back, init threshold put back); false: the caller runs the
 * rule of clean-room spec 12.
 */
bool brcms_ac_crs_tune(struct brcms_ac *ac, u16 cs, const u8 *tbl, int essay)
{
	struct brcms_ac_crs *k = &ac->crs;
	u8 rank[AC_NCHAIN], thr0, floor;
	s8 d[AC_NCHAIN];
	u16 v[8], o[8], w[3];
	const char *why;
	int c, sub, wk = ac_crs_wk(cs);

	/* §3.5: everything but the kept levels and the forced flag */
	k->gen++;
	k->cs = cs;
	k->essay = essay;
	memset(k->last, 0, sizeof(k->last));
	memset(k->hist, 0, sizeof(k->hist));
	k->hist_i = 0;
	k->t_meas = k->t_writes = k->t_turns = k->t_logged = 0;
	k->mc_valid = false;
	memset(k->mc_sum, 0, sizeof(k->mc_sum));
	memset(k->mc_w, 0, sizeof(k->mc_w));
	k->mc_w_turn = 0;
	k->by_cal = false;

	if (!ac_crs_cal || essay || k->dead)
		return false;
	if (!ac_crs_tbl_ok(tbl)) {
		if (!k->tbl_bad)
			ac_err(ac, "J8-33: table of %u MHz not strictly increasing: calibration NOT RUN\n",
			       20 << wk);
		k->tbl_bad = true;
		return false;
	}
	sub = ac_crs_sub(ac, cs);
	if (sub < 0 || sub >= AC_CRS_NSUB)
		return false;

	for (c = 0; c < AC_NCHAIN; c++)		/* M = G + scale, rank (§3.3) */
		rank[c] = clamp_t(int, k->kept[sub][c] + ac_crs_scale[wk] +
				  ac_crs_roff[wk], 0, AC_CRS_TOP);
	why = ac_crs_choose(ac, tbl, rank, &thr0, d, &floor);
	if (why)
		k->tune_refused++;	/* offsets 0 written instead */
	if (!ac_crs_apply(ac, tbl, thr0, d, v, o, "tune"))
		return true;
	k->tune_writes++;
	memcpy(k->rank, rank, sizeof(k->rank));
	k->rank_known = true;
	k->thr0 = thr0;
	memcpy(k->off, d, sizeof(k->off));
	k->floor = floor;
	k->by_cal = k->kept_set[sub];
	for (c = 0; c < AC_NCHAIN; c++)
		ac->crs_min[c] = ac_crs_active(ac, c) ? tbl[rank[c]] : 0;
	ac_crs_duty(ac, w);
	if (ac_crs_log || !ac->quiet)
		ac_info(ac, "J8-33-A: tune %u, chanspec %04x (%u MHz table, sub-band %d): kept level %d %d %d%s -> rank %u %u %u, chain 0 threshold %02x (rank 14 = %02x), offsets %d %d%s, regime: %s; read back 0x324 %04x 0x910 %04x 0xb10 %04x ok; D1: 0x0A4 %04x 0x0B4 %04x 0x0D6 %04x\n",
			k->gen, cs, 20 << wk, sub, k->kept[sub][0],
			k->kept[sub][1], k->kept[sub][2],
			k->kept_set[sub] ? "" : " (never measured: S4 rank 14)",
			rank[0], rank[1], rank[2], thr0, tbl[AC_CRS_TOP], d[1],
			d[2], why ? " (offsets REFUSED by the guard: 0)" : "",
			ac_crs_regime(), v[0], o[0], o[4], w[0], w[1], w[2]);
	return true;
}

/* The rule of clean-room spec 12 wrote (calibration off, essay, or stopped) */
void brcms_ac_crs_tune_done(struct brcms_ac *ac, const u8 *tbl)
{
	struct brcms_ac_crs *k = &ac->crs;

	k->rank_known = !!tbl;
	memset(k->rank, AC_CRS_TOP, sizeof(k->rank));
	k->thr0 = ac->crs_min[0];
	k->off[1] = (s8)(ac->crs_min[1] - ac->crs_min[0]);
	k->off[2] = (s8)(ac->crs_min[2] - ac->crs_min[0]);
	k->floor = max3(ac->crs_min[0], ac->crs_min[1], ac->crs_min[2]);
}

/* Receive counters of the microcode, deltas since the tune */
static void ac_crs_counters(struct brcms_ac *ac)
{
	struct brcms_ac_crs *k = &ac->crs;
	int i;

	for (i = 0; i < AC_CRS_NMC; i++) {
		u16 r = brcms_ac_read_shm(ac, AC_M_MACSTAT + ac_crs_mc[i].off);

		if (k->mc_valid)
			k->mc_sum[i] += (u16)(r - k->mc_prev[i]);
		k->mc_prev[i] = r;
	}
	if (k->mc_valid)
		k->t_turns++;
	k->mc_valid = true;
}

/* §3.2 point 2 (S6): step 7 of the PHY watchdog cut the turn */
void brcms_ac_crs_scan(struct brcms_ac *ac)
{
	struct brcms_ac_noise *n = &ac->noise;
	unsigned long fl;
	bool had;

	spin_lock_irqsave(&n->lock, fl);
	had = n->crs_s.ready;
	n->crs_s.ready = false;
	spin_unlock_irqrestore(&n->lock, fl);
	if (had && ac_crs_cal)
		ac->crs.scan_held++;
}

/*
 * §3.3 "measurement" mode, at step 9 of the PHY watchdog, mutex held, with
 * the measurement the interrupt thread kept.
 */
void brcms_ac_crs_turn(struct brcms_ac *ac)
{
	struct brcms_ac_crs *k = &ac->crs;
	struct brcms_ac_noise *n = &ac->noise;
	struct brcms_ac_crs_sample s;
	u8 rank[AC_NCHAIN], thr0, floor, rb[AC_NCHAIN];
	s8 before[AC_NCHAIN], d[AC_NCHAIN];
	int m[AC_NCHAIN] = { 0 }, c, i, sub, wk;
	u16 v[8], o[8];
	bool changed = false, log;
	const char *why;
	const u8 *tbl;
	unsigned long fl;

	if (ac_crs_cal || ac_crs_log)
		ac_crs_counters(ac);
	if (ac_crs_log && k->t_turns && !(k->t_turns % 30))
		ac_info(ac, "J8-33-G: chanspec %04x, %u turns since the tune: rank %u (%s), chain 0 threshold %02x, offsets %d %d; measurements %u, writes %u since the tune; %s +%u, %s +%u, %s +%u, %s +%u, %s +%u, %s +%u\n",
			ac->chanspec, k->t_turns, k->rank[0],
			k->rank_known ? (k->by_cal || k->writes ? "calibrated" :
					 "init") : "essay mode", k->thr0,
			k->off[1], k->off[2], k->t_meas, k->t_writes,
			ac_crs_mc[0].name, k->mc_sum[0], ac_crs_mc[1].name,
			k->mc_sum[1], ac_crs_mc[2].name, k->mc_sum[2],
			ac_crs_mc[3].name, k->mc_sum[3], ac_crs_mc[4].name,
			k->mc_sum[4], ac_crs_mc[5].name, k->mc_sum[5]);

	spin_lock_irqsave(&n->lock, fl);
	s = n->crs_s;
	n->crs_s.ready = false;
	spin_unlock_irqrestore(&n->lock, fl);
	if (!s.ready || !ac_crs_cal)
		return;
	if (k->dead || k->essay || k->tbl_bad || !ac->rx_tables) {
		k->off_runs++;
		return;
	}
	if (s.gen != k->gen || s.cs != ac->chanspec) {	/* asked before a tune */
		k->stale++;
		return;
	}
	if (s.missed) {			/* §3.1: sum of the powers 0 */
		k->missed++;
		return;
	}
	for (c = 0; c < AC_NCHAIN; c++)		/* guard c */
		if (ac_crs_active(ac, c) && !s.pwr[c]) {
			k->zero++;
			return;
		}
	wk = ac_crs_wk(ac->chanspec);
	sub = ac_crs_sub(ac, ac->chanspec);
	if (sub < 0 || sub >= AC_CRS_NSUB)
		return;
	tbl = brcms_ac_crs_tbl(ac, ac->chanspec);
	if (!ac_crs_tbl_ok(tbl)) {
		k->tbl_bad = true;
		ac_err(ac, "J8-33: table of %u MHz not strictly increasing: calibration STOPPED\n",
		       20 << wk);
		return;
	}
	k->meas++;
	k->t_meas++;

	for (c = 0; c < AC_NCHAIN; c++) {				/* 1 */
		if (!ac_crs_active(ac, c))
			continue;
		k->last[c] = s.dbm[c] + AC_CRS_LVL;	/* guard d: by chain */
		k->hist[c][k->hist_i] = k->last[c] + 1;
	}
	k->hist_i = (k->hist_i + 1) % AC_CRS_HIST;
	for (c = 0; c < AC_NCHAIN; c++) {				/* 2 */
		int sum = 0, nb = 0;

		if (!ac_crs_active(ac, c))
			continue;
		if (!k->hist[c][0]) {
			k->empty++;
			return;
		}
		for (i = 0; i < AC_CRS_HIST && k->hist[c][i]; i++, nb++)
			sum += k->hist[c][i];
		m[c] = sum / nb;	/* toward zero */
	}
	for (c = 0; c < AC_NCHAIN; c++) {
		int nn = m[c] - ac_crs_scale[wk];			/* 3 */

		before[c] = k->kept[sub][c];
		rb[c] = k->rank[c];
		rank[c] = rb[c];
		if (!ac_crs_active(ac, c))
			continue;
		if (abs(before[c] - nn) >= AC_CRS_HYST || k->forced) {	/* 4 */
			k->kept[sub][c] = nn;
			changed = true;
		}
		rank[c] = clamp_t(int, m[c] + ac_crs_roff[wk], 0,
				  AC_CRS_TOP);				/* 5, a */
	}
	log = ac_crs_log;
	if (!changed) {							/* 6 */
		k->nochange++;
		if (log)
			ac_info(ac, "J8-33-N: measurement %u since the tune: noise %d %d %d dBm, M %d %d %d, kept %d %d %d: within %d, nothing written (rank %u %u %u)\n",
				k->t_meas, s.dbm[0], s.dbm[1], s.dbm[2], m[0],
				m[1], m[2], before[0], before[1], before[2],
				AC_CRS_HYST, rb[0], rb[1], rb[2]);
		return;
	}
	k->kept_set[sub] = true;
	k->forced = false;
	why = ac_crs_choose(ac, tbl, rank, &thr0, d, &floor);
	if (why) {			/* guard b: the whole write refused */
		k->refused++;
		ac_warn(ac, "J8-33-W: measurement %u: write REFUSED (%s): noise %d %d %d dBm, rank %u %u %u, chain 0 threshold %02x, rank 14 = %02x; refused %u (S7)\n",
			k->t_meas, why, s.dbm[0], s.dbm[1], s.dbm[2], rank[0],
			rank[1], rank[2], thr0, tbl[AC_CRS_TOP], k->refused);
		return;
	}
	if (!ac_crs_apply(ac, tbl, thr0, d, v, o, "measurement"))
		return;
	k->writes++;
	k->t_writes++;
	memcpy(k->rank, rank, sizeof(k->rank));
	k->rank_known = true;
	k->by_cal = true;
	k->thr0 = thr0;
	memcpy(k->off, d, sizeof(k->off));
	k->floor = floor;
	for (c = 0; c < AC_NCHAIN; c++)
		if (ac_crs_active(ac, c))
			ac->crs_min[c] = tbl[rank[c]];
	if (log || k->t_logged < AC_CRS_LOG_WRITES) {
		u32 dt = k->t_turns - k->mc_w_turn;

		k->t_logged++;
		ac_info(ac, "J8-33-W: write %u since the tune (measurement %u), chanspec %04x (%u MHz, sub-band %d): noise %d %d %d dBm, M %d %d %d, kept %d %d %d -> %d %d %d, rank %u %u %u -> %u %u %u; chain 0 threshold %02x (rank 14 = %02x), offsets %d %d, floor %02x, regime: %s; read back 0x324.. %04x %04x %04x %04x %04x %04x %04x %04x 0x910..3 %04x %04x %04x %04x 0xb10..3 %04x %04x %04x %04x ok; over %u turns: %s +%u, %s +%u, %s +%u, %s +%u\n",
			k->t_writes, k->t_meas, ac->chanspec, 20 << wk, sub,
			s.dbm[0], s.dbm[1], s.dbm[2], m[0], m[1], m[2],
			before[0], before[1], before[2], k->kept[sub][0],
			k->kept[sub][1], k->kept[sub][2], rb[0], rb[1], rb[2],
			rank[0], rank[1], rank[2], thr0, tbl[AC_CRS_TOP], d[1],
			d[2], floor, ac_crs_regime(), v[0], v[1], v[2], v[3],
			v[4], v[5], v[6], v[7], o[0], o[1], o[2], o[3], o[4],
			o[5], o[6], o[7], dt, ac_crs_mc[0].name,
			k->mc_sum[0] - k->mc_w[0], ac_crs_mc[1].name,
			k->mc_sum[1] - k->mc_w[1], ac_crs_mc[2].name,
			k->mc_sum[2] - k->mc_w[2], ac_crs_mc[4].name,
			k->mc_sum[4] - k->mc_w[4]);
	}
	memcpy(k->mc_w, k->mc_sum, sizeof(k->mc_w));
	k->mc_w_turn = k->t_turns;
}

/* ---------------------------------------------------------------------- */
/* debugfs: /sys/kernel/debug/ieee80211/phyN/a1470/crs                     */
/* ---------------------------------------------------------------------- */

static int ac_crs_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	struct brcms_ac_crs *k = &ac->crs;
	u16 v[8], o[8], w[3] = { 0 };
	bool live;
	int i, j;

	mutex_lock(&ac->mtx);
	live = ac->hw_up && ac->chanspec;
	seq_printf(s, "calibration (clean-room spec 33): %s; regime: %s; %s%s\n",
		   ac_crs_cal ? "ON (ac_crs_cal=1)" : "off",
		   ac_crs_regime(), k->dead ? "STOPPED after a read-back, " : "",
		   k->tbl_bad ? "table NOT increasing" : "tables ok");
	seq_printf(s, "tune %u, chanspec %04x, essay mode %d; rank %u %u %u (%s), chain 0 threshold %02x, offsets %d %d, floor %02x\n",
		   k->gen, k->cs, k->essay, k->rank[0], k->rank[1], k->rank[2],
		   k->rank_known ? "known" : "essay", k->thr0, k->off[1],
		   k->off[2], k->floor);
	seq_printf(s, "since the tune: measurements %u, writes %u, turns %u (S3); level of the last measurement %d %d %d; history %d %d %d %d / %d %d %d %d / %d %d %d %d (next %u)\n",
		   k->t_meas, k->t_writes, k->t_turns, k->last[0], k->last[1],
		   k->last[2], k->hist[0][0], k->hist[0][1], k->hist[0][2],
		   k->hist[0][3], k->hist[1][0], k->hist[1][1], k->hist[1][2],
		   k->hist[1][3], k->hist[2][0], k->hist[2][1], k->hist[2][2],
		   k->hist[2][3], k->hist_i);
	for (i = 0; i < AC_CRS_NSUB; i++)
		seq_printf(s, "kept level, sub-band %d%s: %d %d %d\n", i,
			   k->kept_set[i] ? "" : " (never measured)",
			   k->kept[i][0], k->kept[i][1], k->kept[i][2]);
	seq_printf(s, "since attach: measurements %u, writes %u, within the hysteresis %u, empty case 0 %u, a chain at power 0 %u (guard c), missed %u, asked before a tune %u, dropped by a scan %u (S6), refused by the guard %u (S7), tunes written %u (offsets refused %u), read-backs differing %u, MAC not suspended %u, measurements not used (off) %u\n",
		   k->meas, k->writes, k->nochange, k->empty, k->zero,
		   k->missed, k->stale, k->scan_held, k->refused,
		   k->tune_writes, k->tune_refused, k->rb_fail, k->susp_fail,
		   k->off_runs);
	seq_printf(s, "microcode counters since the tune (%s):", ac_crs_cal ||
		   ac_crs_log ? "read at each turn" : "NOT READ: ac_crs_cal or ac_crs_log");
	for (j = 0; j < AC_CRS_NMC; j++)
		seq_printf(s, " %s %u", ac_crs_mc[j].name, k->mc_sum[j]);
	seq_puts(s, "\n");
	if (live) {
		bool ok = brcms_ac_mac_suspend(ac);

		ac_crs_readback(ac, k->thr0, k->off[1], k->off[2], v, o);
		brcms_ac_mac_enable(ac);
		ac_crs_duty(ac, w);
		seq_printf(s, "registers (MAC %s): 0x324.. %04x %04x %04x %04x %04x %04x %04x %04x; 0x910..3 %04x %04x %04x %04x; 0xb10..3 %04x %04x %04x %04x\n",
			   ok ? "suspended" : "NOT suspended", v[0], v[1], v[2],
			   v[3], v[4], v[5], v[6], v[7], o[0], o[1], o[2], o[3],
			   o[4], o[5], o[6], o[7]);
		seq_printf(s, "D1 duty cycle words (read only): 0x0A4 %04x 0x0B4 %04x 0x0D6 %04x\n",
			   w[0], w[1], w[2]);
	}
	mutex_unlock(&ac->mtx);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_crs);

void brcms_ac_crs_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	if (IS_ERR_OR_NULL(dir))
		return;
	debugfs_create_file("crs", 0400, dir, ac, &ac_crs_fops);
}
