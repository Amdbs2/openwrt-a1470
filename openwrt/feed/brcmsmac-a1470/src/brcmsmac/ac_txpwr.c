// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: transmit gain of the AC-PHY rev 1,
 * fixed gain with the power control loop cut, at the lowest end of the TX
 * gain table.
 *
 * Specifications: clean-room specs 16 (§3.2, §3.3, §3.5) and
 * 16b (§3.8) of the a1470 project, plus the safety rules of the project
 * for the emission test.
 *
 * Unlike the original driver, which puts index 0 (strongest) at each tune
 * and turns the loop back on, this file cuts the loop at each tune and puts a
 * weak index (127 by default, never below the floor of the band: 20 in
 * 2.4 GHz, 32 in 5 GHz). It is the single
 * place where bits 15:13 of PHY 0x070 and the gain slots are written
 * (clean-room spec 16b §3.8 point 5). The TX gain table values are those loaded from
 * the file extracted on the board; none is in this file.
 *
 * Project decision of 21/11/2026: with ac_txpwr_loop=1 the closed loop of
 * clean-room spec 16 §3.3 may be opened, from the fixed index of the module, under a
 * guard the original driver does not have: the current index of every
 * chain (0x640 bits 14:8, clean-room spec 16 §2.1, clean-room spec 23 §3.8) is read right after
 * the opening, after the first statuses, every 20 ms for 5 s, then at each
 * watchdog turn; a chain under the floor of the band, or an incoherent
 * read, cuts the loop (loop first, then the fixed gain again, clean-room spec 16
 * §3.3), and the loop stays cut until the module is reloaded. The specs
 * give no hardware bound on the index the loop reaches (clean-room specs 23 §3.7 and
 * 28 §3.1): between two reads, the floor is not guaranteed.
 *
 * A read of 0x640
 * equal to 0000 before any frame since the opening is "not published" and
 * its index is not judged; from the first TX status (or one second after
 * the first frame the microcode counts, if no status comes) every read is
 * judged. See brcms_ac_loop_guard().
 *
 * J8 pass 2d (clean-room spec 29 §3.5, §3.8, accepted 21/11/2026): the 0000 "not
 * published" is tolerated only in the first opening after a PHY init, one
 * second at most; at any other opening it cuts. An index is kept over a
 * calibration pass only from a non-zero word read with the loop open, at
 * the floor or above; else the fixed index. Fast reads every 10 ms. With
 * the loop open, measurement window 1 until 16 frames have left since the
 * opening, then 4 (ac_txpwr_win=0 keeps 4).
 */

#include <linux/module.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define rd(ac, a)		brcms_ac_phy_read(ac, a)
#define mod(ac, a, m, v)	brcms_ac_phy_mod(ac, a, m, v)

/* Registers and slots of clean-room spec 16 §2.1, §2.2 */
#define ACPHY_TXPCTL_CMD	0x070
#define  ACPHY_TXPCTL_LOOP	0xe000	/* bits 15:13, all 1 = loop on */
#define ACPHY_TXCHAINS		0x401	/* bits 2:0 = active TX chains */
#define ACPHY_TXPCTL_IDX(c)	(0x640 + AC_PHY_CHAIN(c))	/* bits 14:8 */
#define ACPHY_TSSI_THR(c)	(0x641 + AC_PHY_CHAIN(c))
#define ACPHY_TSSI_THR_BCAST	(AC_PHY_BCAST | 0x641)

#define ACPHY_TBL_TXCOEF	0x0c	/* digital multiplier slots */
#define AC_T7_GAIN1		0x100	/* + chain */
#define AC_T7_GAIN2		0x103
#define AC_T7_GAIN3		0x106
#define AC_T0C_MULT1		0x63	/* + 4 x chain */
#define AC_T0C_MULT2		0x73

#define AC_TXGAIN_N		128
#define AC_TXGAIN_ENTRY		6	/* 48 bits */

/*
 * Index of the fixed gain. 127 is the weakest entry (clean-room spec 16 §4.1). Going
 * lower than the floor needs a project decision and a recompilation
 * (safety rules of the emission test). The floor was 100, then 40; since
 * the project decision of 20/11/2026 "never louder than the Apple firmware"
 * it depends on the band: 20 in 2.4 GHz, 32 in
 * 5 GHz. The parameter serves both radios: a value between 20 and the
 * floor of a band is raised to that floor on that band only (logged); a
 * value outside 20..127 is refused and 127 is used on both.
 */
#define AC_TXIDX_MIN		20	/* lowest of the band floors */
#define AC_TXIDX_MIN_2G		20
#define AC_TXIDX_MIN_5G		32
#define AC_TXIDX_WEAKEST	127

static uint ac_tx_gain_idx = AC_TXIDX_WEAKEST;
module_param(ac_tx_gain_idx, uint, 0444);
MODULE_PARM_DESC(ac_tx_gain_idx,
		 "AC cores: fixed TX gain index, 127 = weakest; floor 20 in 2.4 GHz, 32 in 5 GHz (raised to the floor); outside 20..127 refused, 127 used");

/* Digital multiplier divided by 2^n, n = 0 to 3 (clean-room spec 16 §3.5, A11) */
static uint ac_tx_bbmult_shift;
module_param(ac_tx_bbmult_shift, uint, 0444);
MODULE_PARM_DESC(ac_tx_bbmult_shift,
		 "AC cores: divide the digital TX multiplier by 2^n, n = 0 to 3 (lowers only)");

static u8 ac_txidx(struct brcms_ac *ac)
{
	unsigned int floor = ac->band_2g ? AC_TXIDX_MIN_2G : AC_TXIDX_MIN_5G;

	if (ac_tx_gain_idx < AC_TXIDX_MIN || ac_tx_gain_idx > AC_TXIDX_WEAKEST) {
		ac_err(ac, "J5: ac_tx_gain_idx %u refused (allowed %u to %u): %u used\n",
		       ac_tx_gain_idx, AC_TXIDX_MIN, AC_TXIDX_WEAKEST,
		       AC_TXIDX_WEAKEST);
		ac_tx_gain_idx = AC_TXIDX_WEAKEST;
	}
	/* Raised for this band only; the parameter itself is left as given */
	if (ac_tx_gain_idx < floor) {
		if (!ac->txpwr_logged)
			ac_info(ac, "J5: ac_tx_gain_idx %u under the floor of the %s GHz band: %u used on this radio\n",
				ac_tx_gain_idx, ac->band_2g ? "2.4" : "5",
				floor);
		return floor;
	}
	return ac_tx_gain_idx;
}

static u64 ac_le48(const u8 *b)
{
	return get_unaligned_le32(b) | (u64)get_unaligned_le16(b + 4) << 32;
}

/* Split of an entry of table 0x20 (clean-room spec 16 §4.1) */
static void ac_txgain_split(u64 v, struct brcms_ac_txgain *g)
{
	g->mult = v & 0xff;
	g->w1 = (v >> 8) & 0xffff;
	g->w2 = (v >> 24) & 0xffff;
	g->w3 = (v >> 40) & 0xff;
}

static void ac_txgain_entry(struct brcms_ac *ac, u8 i, struct brcms_ac_txgain *g)
{
	u8 b[AC_TXGAIN_ENTRY];

	brcms_ac_tbl_read(ac, ACPHY_TBL_TXGAIN, i, 48, 1, b);
	ac_txgain_split(ac_le48(b), g);
}

/* Current content of the slots of chain c (clean-room spec 16 §3.2, last paragraph) */
static void ac_txgain_slots(struct brcms_ac *ac, int c,
			    struct brcms_ac_txgain *g, u16 *mult2)
{
	g->w1 = brcms_ac_tbl_read16(ac, ACPHY_TBL_RFSEQ, AC_T7_GAIN1 + c);
	g->w2 = brcms_ac_tbl_read16(ac, ACPHY_TBL_RFSEQ, AC_T7_GAIN2 + c);
	g->w3 = brcms_ac_tbl_read16(ac, ACPHY_TBL_RFSEQ, AC_T7_GAIN3 + c);
	g->mult = brcms_ac_tbl_read16(ac, ACPHY_TBL_TXCOEF, AC_T0C_MULT1 + 4 * c);
	*mult2 = brcms_ac_tbl_read16(ac, ACPHY_TBL_TXCOEF, AC_T0C_MULT2 + 4 * c);
}

/*
 * A5: entry 127 of table 0x20 equals the extracted file; its multiplier is
 * the smallest of the file and not 0; the second radio word of entry 0 is
 * above that of entry 127.
 */
static bool ac_txgain_table_ok(struct brcms_ac *ac)
{
	const struct firmware *fw = ac->tbl[ac->band_2g ? AC_TBL_TXGAIN_2G :
						       AC_TBL_TXGAIN_5G];
	struct brcms_ac_txgain hw127, hw0, f;
	u8 b[AC_TXGAIN_ENTRY];
	bool same, minimal = true;
	unsigned int i, fmin = 0x100;

	if (!fw || fw->size != AC_TXGAIN_N * AC_TXGAIN_ENTRY) {
		ac_err(ac, "J5-16-A5: no TX gain table for this band: no emission\n");
		return false;
	}
	brcms_ac_tbl_read(ac, ACPHY_TBL_TXGAIN, AC_TXIDX_WEAKEST, 48, 1, b);
	ac_txgain_split(ac_le48(b), &hw127);
	same = !memcmp(b, fw->data + AC_TXIDX_WEAKEST * AC_TXGAIN_ENTRY,
		       AC_TXGAIN_ENTRY);
	ac_txgain_entry(ac, 0, &hw0);
	for (i = 0; i < AC_TXGAIN_N; i++) {
		ac_txgain_split(ac_le48(fw->data + i * AC_TXGAIN_ENTRY), &f);
		fmin = min_t(unsigned int, fmin, f.mult);
		if (f.mult < hw127.mult)
			minimal = false;
	}
	ac_info(ac, "J5-16-A5: table 0x20 entry 127 %s the file; multiplier %u (file minimum %u)%s; second radio word of entry 0 %04x, of entry 127 %04x%s\n",
		same ? "equals" : "DIFFERS FROM", hw127.mult, fmin,
		!hw127.mult ? " ZERO" : minimal ? "" : " NOT THE SMALLEST",
		hw0.w2, hw127.w2, hw0.w2 > hw127.w2 ? "" : ": NOT ABOVE");
	return same && hw127.mult && minimal && hw0.w2 > hw127.w2;
}

/* §3.2: fixed gain of entry idx on chains 0 to n-1, multiplier lowered */
static void ac_txgain_set(struct brcms_ac *ac, u8 idx, unsigned int shift)
{
	struct brcms_ac_txgain *g = &ac->txgain_set;
	u16 saved;
	int c;

	saved = brcms_ac_freeze(ac);					/* 1 */
	ac_txgain_entry(ac, idx, g);					/* 2a, b */
	if (shift && (g->mult >> shift))
		g->mult >>= shift;
	for (c = 0; c < ac->nchains; c++) {
		brcms_ac_tbl_write16(ac, ACPHY_TBL_RFSEQ, AC_T7_GAIN1 + c, g->w1);
		brcms_ac_tbl_write16(ac, ACPHY_TBL_RFSEQ, AC_T7_GAIN2 + c, g->w2);
		brcms_ac_tbl_write16(ac, ACPHY_TBL_RFSEQ, AC_T7_GAIN3 + c, g->w3);
		brcms_ac_tbl_write16(ac, ACPHY_TBL_TXCOEF, AC_T0C_MULT1 + 4 * c,
				     g->mult);
		brcms_ac_tbl_write16(ac, ACPHY_TBL_TXCOEF, AC_T0C_MULT2 + 4 * c,
				     g->mult);
	}
	ac->txidx = idx;						/* 2e */
	brcms_ac_thaw(ac, saved);					/* 3 */
}

/* J8 pass 6 (clean-room spec 27 §3.3): split of entry idx of table 0x20, nothing written */
void brcms_ac_txgain_of(struct brcms_ac *ac, u8 idx, struct brcms_ac_txgain *g)
{
	ac_txgain_entry(ac, idx, g);
}

/* J8 pass 6: the fixed gain of the module put again on every chain (16 §3.2) */
void brcms_ac_txgain_restore(struct brcms_ac *ac)
{
	ac_txgain_set(ac, ac_txidx(ac), min_t(uint, ac_tx_bbmult_shift, 3));
}

/* Fixed index of the module on this band, never under the band floor */
u8 brcms_ac_txidx_fixed(struct brcms_ac *ac)
{
	return ac_txidx(ac);
}

/* Index floor of the band (project decisions of 20/11 and 21/11/2026) */
u8 brcms_ac_txidx_floor(struct brcms_ac *ac)
{
	return ac->band_2g ? AC_TXIDX_MIN_2G : AC_TXIDX_MIN_5G;
}

/* Loop bits 15:13 of 0x070 expected: all 1 when we opened it, else 0 */
static u16 ac_loop_expected(struct brcms_ac *ac)
{
	return ac->lp.open ? ACPHY_TXPCTL_LOOP : 0;
}

/* Cheap read-back for the watchdog: loop bits 15:13 of 0x070 as expected */
bool brcms_ac_txpwr_loop_cut(struct brcms_ac *ac)
{
	u16 r070 = rd(ac, ACPHY_TXPCTL_CMD);
	bool ok = (r070 & ACPHY_TXPCTL_LOOP) == ac_loop_expected(ac);

	if (!ok)
		ac_err(ac, "safety: 0x070 %04x, power control loop bits %u, expected %u\n",
		       r070, (r070 & ACPHY_TXPCTL_LOOP) >> 13,
		       ac_loop_expected(ac) >> 13);
	return ok;
}

/*
 * Read-back of the loop and of the gain slots (A2, A4): true if the loop is
 * as expected (cut, or opened by the J8 path) and every slot holds what
 * was put (the loop does not rewrite them, clean-room spec 23 §3.7). Logged with tag;
 * with tag NULL, only a failure is logged.
 */
bool brcms_ac_txpwr_check(struct brcms_ac *ac, const char *tag)
{
	const struct brcms_ac_txgain *e = &ac->txgain_set;
	struct brcms_ac_txgain g;
	u16 r070 = rd(ac, ACPHY_TXPCTL_CMD), m2;
	bool ok = (r070 & ACPHY_TXPCTL_LOOP) == ac_loop_expected(ac) && ac->txidx;
	int c;

	for (c = 0; c < ac->nchains; c++) {
		ac_txgain_slots(ac, c, &g, &m2);
		if (g.w1 != e->w1 || g.w2 != e->w2 || g.w3 != e->w3 ||
		    g.mult != e->mult || m2 != e->mult) {
			ok = false;
			ac_err(ac, "%s: chain %d: table 7 %04x %04x %04x, table 0x0c %04x %04x; put %04x %04x %04x, %04x\n",
			       tag ? tag : "safety", c, g.w1, g.w2, g.w3, g.mult, m2, e->w1,
			       e->w2, e->w3, e->mult);
		}
	}
	if (tag || !ok)
		ac_info(ac, "%s: 0x070 %04x (loop bits %u), index %u on %u chains: radio words %04x %04x %04x, multiplier %u: %s\n",
		tag ? tag : "safety", r070, (r070 & ACPHY_TXPCTL_LOOP) >> 13, ac->txidx,
		ac->nchains, e->w1, e->w2, e->w3, e->mult,
		ok ? "ok" : "NOT AS PUT");
	return ok;
}

/*
 * Step 13 of the tune (clean-room spec 09 §2.2), replaced by the recipe of clean-room spec 16
 * §3.5, with the order of the J5 safety rules: loop cut first, then the
 * fixed gain, then the threshold; the loop is never turned back on.
 * Sets ac->tx_safe when every read-back holds.
 */
void brcms_ac_txpwr_fixed(struct brcms_ac *ac, u16 cs)
{
	struct brcms_ac_cal *cal = &ac->cal;
	struct brcms_ac_txgain g;
	u16 r070, thr, m2, r401;
	bool ok, thr_ok = true;
	unsigned int shift = min_t(uint, ac_tx_bbmult_shift, 3);
	int c;

	ac->tx_safe = false;

	/* A2: loop cut, value found before the write logged */
	r070 = rd(ac, ACPHY_TXPCTL_CMD);
	mod(ac, ACPHY_TXPCTL_CMD, ACPHY_TXPCTL_LOOP, 0);
	if (ac->lp.open) {
		/* J8: the loop opened on the previous channel is cut here */
		ac->lp.open = false;
		ac->lp.cuts_tune++;
		ac->lp.fast_left = 0;
	}
	if (!ac->txpwr_logged) {
		ac_info(ac, "J5-16-A2: 0x070 before the first write %04x (loop bits %u)\n",
			r070, (r070 & ACPHY_TXPCTL_LOOP) >> 13);
		/* A4: slots before the first gain (load values) */
		for (c = 0; c < ac->nchains; c++) {
			ac_txgain_slots(ac, c, &g, &m2);
			ac_info(ac, "J5-16-A4: chain %d before the first gain: table 7 %04x %04x %04x, table 0x0c %04x %04x\n",
				c, g.w1, g.w2, g.w3, g.mult, m2);
		}
		/* A1: active TX chains, not written by the driver */
		r401 = rd(ac, ACPHY_TXCHAINS);
		ac_info(ac, "J5-16-A1: 0x401 %04x (TX chains %u)%s\n", r401,
			r401 & 7, (r401 & 7) == 7 ? "" : ", 7 written");
		if ((r401 & 7) != 7)
			mod(ac, ACPHY_TXCHAINS, 7, 7);
	}

	/* §3.5 step 1 (§3.2), multiplier lowered on request (A11) */
	ac_txgain_set(ac, ac_txidx(ac), shift);

	/* §3.1 step 3: threshold, AC-PHY rev 0 or 1 */
	thr = (cal->femctrl == 3 && (cal->boardflags3 & 7) == 2) ? 0x1e : 0x18;
	brcms_ac_phy_write(ac, ACPHY_TSSI_THR_BCAST, 0x7f00 | thr);
	for (c = 0; c < ac->nchains; c++)
		thr_ok &= rd(ac, ACPHY_TSSI_THR(c)) == (0x7f00 | thr);
	/* J8 pass 3c: the threshold for the MAC side (clean-room spec 32 §3.5, §3.6) */
	ac->tx_thr = thr_ok ? thr : 0;

	ok = brcms_ac_txpwr_check(ac, ac->quiet ? NULL : "J5-16-A2/A4");
	if (!ac->txpwr_logged) {
		ac_info(ac, "J5-16-A3: 0x641 %04x 0x841 %04x 0xa41 %04x (expected %04x): %s\n",
			rd(ac, ACPHY_TSSI_THR(0)), rd(ac, ACPHY_TSSI_THR(1)),
			rd(ac, ACPHY_TSSI_THR(2)), 0x7f00 | thr,
			thr_ok ? "ok" : "DIFFER");
		ac_info(ac, "J5-16-A6: loop cut, 0x640 bits 14:8: %u %u %u\n",
			(rd(ac, ACPHY_TXPCTL_IDX(0)) >> 8) & 0x7f,
			(rd(ac, ACPHY_TXPCTL_IDX(1)) >> 8) & 0x7f,
			(rd(ac, ACPHY_TXPCTL_IDX(2)) >> 8) & 0x7f);
		ac->txgain_table_ok = ac_txgain_table_ok(ac);
		ac->txpwr_logged = true;
	}
	ac->tx_safe = ok && ac->txgain_table_ok;
	if (!ac->tx_safe)
		ac_err(ac, "J5: TX gain or loop not as put on channel %u: no emission\n",
		       AC_CS_CHAN(cs));
}

/* ---------------------------------------------------------------------- */
/* J8 pass 2: closed loop under the guard (clean-room spec 16 §3.3, clean-room spec 23 §3.7)     */
/* ---------------------------------------------------------------------- */

#define ACPHY_TXPCTL_EST(c)	(0x642 + AC_PHY_CHAIN(c))	/* bit 8, 7:0 */
#define ACPHY_TXPCTL_START(c)	(0x644 + AC_PHY_CHAIN(c))	/* bits 6:0 */
#define ACPHY_TXPCTL_TARGET(c)	(0x646 + AC_PHY_CHAIN(c))	/* bits 7:0 */
/* pass 2d: 10 ms (was 20), to date the publication (clean-room spec 29 §6, O1) */
#define AC_LOOP_FAST_MS		10
#define AC_LOOP_FAST_N		500	/* 5 s of fast reads after an opening */
#define AC_LOOP_ST_LAST		1024	/* status thresholds 1, 4, 16 ... 1024 */
#define AC_M_TXALLFRM		0x0e0	/* frames sent, counter of the microcode */
/* AC_LOOP_UNPUB_MS (1 s) is in ac.h: see brcms_ac_loop_guard() */

/* Measurement window, 0x071 bits 10:8 (clean-room spec 29 §3.5, §3.8 point 4) */
#define ACPHY_TXPCTL_N		0x071
#define  ACPHY_TXPCTL_WIN	0x0700
#define AC_WIN_SHORT		1
#define AC_WIN_NORMAL		4
#define AC_WIN_FRAMES		16	/* short while 16 frames or fewer */

static bool ac_txpwr_win = true;
module_param(ac_txpwr_win, bool, 0444);
MODULE_PARM_DESC(ac_txpwr_win,
		 "AC cores, J8 pass 2d (clean-room spec 29 §3.5): with the loop open, measurement window 1 (short) until 16 frames have left since the opening, then 4 (normal), checked at each watchdog turn; 0 = always 4 (pass 2). Load time only");

/* TX chains of the board: those whose gain the loop drives */
static u8 ac_loop_chains(struct brcms_ac *ac)
{
	u8 hw = BIT(ac->nchains) - 1;

	return (ac->txchain ? ac->txchain : hw) & hw;
}

/*
 * Start of a watch (opening, or the loop back after a calibration pass):
 * counters of statuses and of frames sent by the microcode taken from
 * here, fast reads every 10 ms for 5 s and for as long as the index of a
 * chain has not been judged. first: the first opening since the last PHY
 * init, the only watch where a 0x640 at 0000 may be "not published" (clean-room spec
 * 29 §3.8 point 1).
 */
static void ac_loop_arm(struct brcms_ac *ac, bool first)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	int c;

	lp->first_watch = first;
	lp->unpub_last_ms = 0;
	lp->open_j = jiffies;
	lp->st_since_open = 0;
	lp->st_next = 1;
	lp->txall0 = brcms_ac_read_shm(ac, AC_M_TXALLFRM);
	lp->txall_d = 0;
	lp->frame_seen = false;
	lp->frame_j = 0;
	lp->first_st_done = false;
	lp->judged = false;
	lp->unpub_logged = false;
	for (c = 0; c < AC_NCHAIN; c++)
		lp->min_idx[c] = 0x7f;
	/* pass 7: log only */
	lp->est_seen = 0;
	memset(lp->blk_mask, 0, sizeof(lp->blk_mask));
	lp->fast_left = AC_LOOP_FAST_N;
}

/* The three registers of a chain for the log: 0x640, 0x642, 0x644 */
static void ac_loop_regs(struct brcms_ac *ac, char *buf, size_t n)
{
	u16 v, e;
	int c, o = 0;

	for (c = 0; c < AC_NCHAIN && o < (int)n; c++) {
		v = rd(ac, ACPHY_TXPCTL_IDX(c));
		e = rd(ac, ACPHY_TXPCTL_EST(c));
		o += scnprintf(buf + o, n - o,
			       "%sc%d 0x640 %04x (index %u, estimate %s%d) 0x642 %04x (%s%d) 0x644 %u",
			       c ? "; " : "", c, v, (v >> 8) & 0x7f,
			       v & BIT(15) ? "" : "invalid ", (s8)(v & 0xff), e,
			       e & BIT(8) ? "" : "invalid ", (s8)(e & 0xff),
			       rd(ac, ACPHY_TXPCTL_START(c)) & 0x7f);
	}
}

/*
 * Log only, nothing written: why the index of a chain does not move. For each
 * chain of the loop, the main rate blocks queued since the arming whose
 * chain mask holds it, whether bit 15 of 0x640 was seen at 1 since the
 * arming (an estimate made on a frame, clean-room spec 29 §3.2 points 1 and 4), and
 * 0x642 as read now; then 0x401 and the blocks by chain mask. A chain
 * with no block and no estimate since the arming emitted no frame the
 * loop could measure: its index stays where 0x644 put it (clean-room spec 28 §3.1).
 */
static void ac_loop_chain_use(struct brcms_ac *ac, const char *when)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	u8 mask = ac_loop_chains(ac);
	u32 on[AC_NCHAIN] = { 0 }, n;
	u16 e[AC_NCHAIN];
	int c, m;

	for (m = 1; m < 8; m++) {
		n = READ_ONCE(lp->blk_mask[m]);
		for (c = 0; c < AC_NCHAIN; c++)
			if (m & BIT(c))
				on[c] += n;
	}
	for (c = 0; c < AC_NCHAIN; c++) {
		e[c] = rd(ac, ACPHY_TXPCTL_EST(c));
		lp->last642[c] = e[c];
	}
	ac_info(ac, "J8-P7: %s: loop chains %x; blocks queued on chain 0/1/2 since the opening %u %u %u; estimate (0x640 bit 15) seen since the opening on %x; 0x642 %04x %04x %04x; 0x401 %04x; blocks by chain mask 1:%u 2:%u 3:%u 4:%u 5:%u 6:%u 7:%u, none:%u%s\n",
		when, mask, on[0], on[1], on[2], lp->est_seen, e[0], e[1], e[2],
		rd(ac, ACPHY_TXCHAINS), lp->blk_mask[1], lp->blk_mask[2],
		lp->blk_mask[3], lp->blk_mask[4], lp->blk_mask[5],
		lp->blk_mask[6], lp->blk_mask[7], lp->blk_mask[0],
		(mask & ~lp->est_seen & 7) ?
		": a loop chain without any estimate since the opening" : "");
}

/* Pass 7, log only: chain mask of a main rate block, from its first PHY word */
void brcms_ac_loop_blk(struct brcms_ac *ac, u8 chains)
{
	ac->lp.blk_mask[chains & 7]++;
}

/*
 * The guard, mutex held: with the
 * loop opened by us, the loop bits of 0x070 still all at 1, the target of
 * 0x646 still the one written, and the current index of every chain (0x640
 * bits 14:8) at the floor of the band or above. Anything else cuts the
 * loop for good. Reads without suspending the MAC (the original driver
 * suspends it only to display the values, clean-room spec 23 §3.8). Returns false
 * when the loop was cut here.
 *
 * The specs give no bit
 * that says whether bits 14:8 of 0x640 hold an index: bit 15 of 0x640 and
 * bit 8 of 0x642 qualify the estimate only (clean-room spec 23 §2), and the content
 * of 0x640 is [INCONNU] until the loop runs (clean-room spec 16 §2.1). The loop
 * measures after the start of a frame (0x071, clean-room spec 28 §3.1): without a
 * frame it has nothing to regulate on [DÉDUIT]. On the board, 0x640 read
 * 0000 right after the opening, and its index field reads 0 with the loop
 * cut even with a valid estimate (21/11/2026). So a read of 0x640 equal to
 * 0000 is "not published" and its index is not judged while no frame has
 * left since the opening: no status, and the frame counter of the
 * microcode (SHM 0x0E0) unchanged. Once the counter moves without any
 * status (beacons, control responses), a 0000 is kept for at most
 * AC_LOOP_UNPUB_MS; from the first status every read is judged. A read
 * other than 0000 is always judged. The other checks are never skipped.
 *
 * Pass 2d, clean-room spec 29 §3.8 point 1 (accepted 21/11/2026), narrower than pass
 * 2b: a 0000 is "not published" only in the first opening after a PHY init
 * (first_watch), for AC_LOOP_UNPUB_MS after the opening at most whether a
 * frame left or not, and before the first status. A 0000 at any other
 * opening (a reopening after a cut, after a tune, after a calibration
 * pass) is an anomaly and cuts. A word with bits 14:8 non-zero and bit 15
 * at 0 (0x2000: index published, no estimate yet) is judged on its index,
 * as before. A word with bit 15 at 1 and bits 14:8 at 0, loop open, cuts
 * (index 0, under any floor). A doubtful read cuts at once (the spec
 * allows a second read; not taken: cutting is the safe side).
 */
bool brcms_ac_loop_guard(struct brcms_ac *ac, const char *when)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	u8 mask = ac_loop_chains(ac), skipped = 0;
	const char *bad = NULL;
	unsigned int ms;
	u16 r070, v, t;
	bool grace, in_time;
	char regs[320];
	int c;

	if (!lp->open)
		return true;
	lp->checks++;
	lp->txall_d = brcms_ac_read_shm(ac, AC_M_TXALLFRM) - lp->txall0;
	if (lp->txall_d && !lp->frame_seen) {
		lp->frame_seen = true;
		lp->frame_j = jiffies;
	}
	in_time = time_before(jiffies, lp->open_j +
			      msecs_to_jiffies(AC_LOOP_UNPUB_MS));
	grace = lp->first_watch && in_time && !READ_ONCE(lp->st_since_open);

	/* Line of the first status: 0x640, 0x642, 0x644 as read then */
	if (READ_ONCE(lp->st_since_open) && !lp->first_st_done) {
		lp->first_st_done = true;
		ac_loop_regs(ac, regs, sizeof(regs));
		ac_info(ac, "J8-23-G: first status (%s): %u statuses, txallfrm +%u, %u ms after the opening: %s; floor %u, start %u\n",
			when, lp->st_since_open, lp->txall_d,
			jiffies_to_msecs(jiffies - lp->open_j), regs, lp->floor,
			lp->start);
	}

	r070 = rd(ac, ACPHY_TXPCTL_CMD);
	if ((r070 & ACPHY_TXPCTL_LOOP) != ACPHY_TXPCTL_LOOP)
		bad = "loop bits of 0x070 no longer all at 1";
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		v = rd(ac, ACPHY_TXPCTL_IDX(c));
		t = rd(ac, ACPHY_TXPCTL_TARGET(c));
		lp->last640[c] = v;
		lp->last_idx[c] = (v >> 8) & 0x7f;
		if (v != 0xffff && (v & BIT(15)))
			lp->est_seen |= BIT(c);		/* pass 7, log only */
		if (!bad && (t == 0xffff || v == 0xffff))
			bad = "a read gives ffff";
		else if (!bad && (t & 0xff) != (u8)lp->tgt[c])
			bad = "target of 0x646 not the one written";
		if (!v && grace) {
			skipped |= BIT(c);	/* not published: not judged */
			continue;
		}
		if (lp->last_idx[c] < lp->min_idx[c])
			lp->min_idx[c] = lp->last_idx[c];
		if (lp->last_idx[c] < lp->floor && !bad)
			bad = (v & BIT(15)) && !lp->last_idx[c] ?
			      "index field 0 with a valid estimate, loop open (clean-room spec 29 §3.8)" :
			      v ? "index of a chain UNDER THE FLOOR" :
			      !lp->first_watch ?
			      "0x640 0000 at an opening that is not the first since the PHY init (clean-room spec 29 §3.8)" :
			      lp->st_since_open ?
			      "0x640 still 0000 after the first status" :
			      "0x640 still 0000 one second after the first opening since the PHY init";
	}
	if (skipped) {
		lp->unpub_skips++;
		ms = jiffies_to_msecs(jiffies - lp->open_j);
		lp->unpub_max_ms = max(lp->unpub_max_ms, ms);
		lp->unpub_last_ms = ms;
		if (!lp->unpub_logged) {
			lp->unpub_logged = true;
			ac_loop_regs(ac, regs, sizeof(regs));
			ac_info(ac, "J8-23-G: %s: 0x640 0000 on chains %x, %u statuses, txallfrm +%u since the opening (%u ms): index NOT PUBLISHED, not judged (first opening since the PHY init, until the first status and at most %u ms after the opening); %s\n",
				when, skipped, lp->st_since_open, lp->txall_d,
				ms, AC_LOOP_UNPUB_MS, regs);
		}
	} else if (!lp->judged) {
		lp->judged = true;
		ac_info(ac, "J8-23-G: %s: index judged on every chain, %u ms after the opening (last not-published read at %u ms; %s), %u statuses, txallfrm +%u: index %u %u %u (floor %u), 0x640 %04x %04x %04x\n",
			when, jiffies_to_msecs(jiffies - lp->open_j),
			lp->unpub_last_ms,
			lp->first_watch ? "first opening since the PHY init" :
			"reopening", lp->st_since_open, lp->txall_d,
			lp->last_idx[0], lp->last_idx[1], lp->last_idx[2],
			lp->floor, lp->last640[0], lp->last640[1],
			lp->last640[2]);
	}
	if (lp->st_log) {
		lp->st_log = false;
		ac_info(ac, "J8-23-G: %s, %u statuses since the opening, txallfrm +%u: index %u %u %u (lowest judged since the opening %u %u %u, floor %u; not judged %x), 0x640 %04x %04x %04x\n",
			when, lp->st_since_open, lp->txall_d, lp->last_idx[0],
			lp->last_idx[1], lp->last_idx[2], lp->min_idx[0],
			lp->min_idx[1], lp->min_idx[2], lp->floor, skipped,
			lp->last640[0], lp->last640[1], lp->last640[2]);
		ac_loop_chain_use(ac, when);
	}
	if (!bad)
		return true;
	ac_err(ac, "J8-23-G: safety (%s): %s: 0x070 %04x; 0x640 %04x %04x %04x (index %u %u %u, floor %u, start %u); %u ms after the opening, %u statuses, txallfrm +%u\n",
	       when, bad, r070, lp->last640[0], lp->last640[1], lp->last640[2],
	       lp->last_idx[0], lp->last_idx[1], lp->last_idx[2], lp->floor,
	       lp->start, jiffies_to_msecs(jiffies - lp->open_j),
	       lp->st_since_open, lp->txall_d);
	brcms_ac_loop_safety_cut(ac, bad);
	return false;
}

/*
 * Cut by the guard (point 2): the loop first (bits 15:13 of 0x070 at 0,
 * clean-room spec 16 §3.3), then the fixed gain of the module put again on every
 * chain (clean-room spec 16 §3.2), read back; the loop is not opened again before the
 * module is reloaded. A read-back that differs stops every emission.
 */
void brcms_ac_loop_safety_cut(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	bool ok;

	mod(ac, ACPHY_TXPCTL_CMD, ACPHY_TXPCTL_LOOP, 0);
	lp->open = false;
	lp->dead = true;
	lp->fast_left = 0;
	brcms_ac_mac_suspend(ac);
	ac_txgain_set(ac, ac_txidx(ac), min_t(uint, ac_tx_bbmult_shift, 3));
	ok = brcms_ac_txpwr_check(ac, "J8-23-G safety");
	brcms_ac_mac_enable(ac);
	ac_err(ac, "J8-23-G: safety: power control loop CUT (%s); fixed index %u put again on %u chains, read-back %s; loop closed until the module is reloaded\n",
	       why, ac->txidx, ac->nchains, ok ? "ok" : "NOT AS PUT");
	if (!ok)
		brcms_ac_safety_fail(ac, "read-back after the cut of the loop");
}

/*
 * Opening (clean-room spec 16 §3.3 "activer"), after the writes of clean-room spec 23 §3.6 made
 * by ac_tssi.c with the loop cut: bits 15:13 of 0x070 at 1, then the start
 * index (the fixed index of the module, never the 20 of the original
 * driver) written into 0x644 of each chain; read right away by the guard,
 * then every 20 ms for 5 s, after the statuses 1, 4, 16 ... 1024, and at
 * each watchdog turn. Mutex held.
 */
void brcms_ac_loop_open(struct brcms_ac *ac)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	u8 mask = ac_loop_chains(ac);
	int c;

	if (lp->open || lp->dead)
		return;
	if (brcms_ac_listen_refuse(ac, AC_LS_LOOP))	/* J9 pass 8 */
		return;
	lp->floor = brcms_ac_txidx_floor(ac);
	if (lp->start < lp->floor || lp->start > AC_TXIDX_WEAKEST) {
		ac_err(ac, "J8-23-L: start index %u outside %u..%u: loop not opened\n",
		       lp->start, lp->floor, AC_TXIDX_WEAKEST);
		return;
	}
	/* counters taken before the loop bits */
	ac_loop_arm(ac, !lp->opened_since_init);
	lp->opened_since_init = true;
	/*
	 * Pass 2d, window (clean-room spec 29 §3.5, §3.8 point 4): reference of the frame
	 * counter taken at the opening; short window (1) written before the
	 * loop bits, normal (4) from the 17th frame (brcms_ac_loop_window).
	 */
	lp->win_ref = lp->txall0;
	if (ac_txpwr_win) {
		mod(ac, ACPHY_TXPCTL_N, ACPHY_TXPCTL_WIN, AC_WIN_SHORT << 8);
		lp->win = AC_WIN_SHORT;
	} else {
		lp->win = AC_WIN_NORMAL;	/* left as clean-room spec 23 §3.6 step 7 */
	}
	mod(ac, ACPHY_TXPCTL_CMD, ACPHY_TXPCTL_LOOP, ACPHY_TXPCTL_LOOP);
	for (c = 0; c < AC_NCHAIN; c++)
		if (mask & BIT(c))
			mod(ac, ACPHY_TXPCTL_START(c), 0x7f, lp->start);
	lp->open = true;
	lp->opens++;
	ac_warn(ac, "J8-23-L: power control loop OPEN on chanspec %04x (%s): start index %u, floor %u, targets %d %d %d qdBm (backoff included); window %u (0x071 %04x); guard reads every %u ms for %u s and until the index is judged, then each second; %s\n",
		ac->chanspec,
		lp->first_watch ? "first opening since the PHY init" : "reopening",
		lp->start, lp->floor, lp->tgt[0], lp->tgt[1], lp->tgt[2],
		lp->win, rd(ac, ACPHY_TXPCTL_N), AC_LOOP_FAST_MS,
		AC_LOOP_FAST_N * AC_LOOP_FAST_MS / 1000,
		lp->first_watch ?
		"0x640 at 0000 not judged before the first status, for 1000 ms at most" :
		"0x640 at 0000 cuts (clean-room spec 29 §3.8)");
	lp->st_log = true;
	if (!brcms_ac_loop_guard(ac, "right after the opening"))
		return;
	mod_delayed_work(system_wq, &lp->poll,
			 msecs_to_jiffies(AC_LOOP_FAST_MS));
}

/*
 * Around a calibration pass (clean-room spec 28 §3.10 steps 1 and 4; clean-room spec 16 §3.3
 * "couper"): the guard reads first, then the current index of every chain
 * is kept and the loop is cut. Returns true when the loop was open.
 *
 * Pass 2b: the index kept is the one the guard just read and judged. A
 * chain whose 0x640 read 0000 and was not judged (not published) has no
 * index to keep: clean-room spec 16 §3.3 then writes nothing into 0x644 at the
 * resume; the start index of the opening is kept instead, which 0x644
 * still holds (written by us, at or above the floor).
 *
 * Pass 2d, clean-room spec 29 §3.8 point 2: an index is kept only if read with the
 * loop open (the guard reads before the cut), in a word other than 0000,
 * and not under the floor (the guard has cut otherwise); bit 15 is not
 * required. Else the fixed index of the module.
 */
bool brcms_ac_loop_pause(struct brcms_ac *ac, u8 *kept)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	u8 mask = ac_loop_chains(ac);
	int c;

	if (!lp->open)
		return false;
	if (!brcms_ac_loop_guard(ac, "before a calibration pass"))
		return false;
	for (c = 0; c < AC_NCHAIN; c++)
		kept[c] = !(mask & BIT(c)) ? 0x7f :
			  lp->last640[c] && lp->last_idx[c] >= lp->floor ?
			  lp->last_idx[c] : brcms_ac_txidx_fixed(ac);
	mod(ac, ACPHY_TXPCTL_CMD, ACPHY_TXPCTL_LOOP, 0);
	lp->open = false;
	lp->fast_left = 0;
	return true;
}

/* §3.10 step 4: loop back, the kept index written into 0x644 */
void brcms_ac_loop_resume(struct brcms_ac *ac, const u8 *kept)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	u8 mask = ac_loop_chains(ac);
	int c;

	if (lp->dead)
		return;
	if (brcms_ac_listen_refuse(ac, AC_LS_LOOP))	/* J9 pass 8 */
		return;
	for (c = 0; c < AC_NCHAIN; c++) {
		if ((mask & BIT(c)) && kept[c] < lp->floor) {
			brcms_ac_loop_safety_cut(ac, "index kept over a calibration pass under the floor");
			return;
		}
	}
	/*
	 * pass 2b: watched again as after an opening, counters taken first;
	 * pass 2d: a reopening, where a 0000 cuts (clean-room spec 29 §3.8 point 1)
	 */
	ac_loop_arm(ac, false);
	mod(ac, ACPHY_TXPCTL_CMD, ACPHY_TXPCTL_LOOP, ACPHY_TXPCTL_LOOP);
	for (c = 0; c < AC_NCHAIN; c++)
		if (mask & BIT(c))
			mod(ac, ACPHY_TXPCTL_START(c), 0x7f, kept[c]);
	lp->open = true;
	ac_info(ac, "J8-23-L: loop back after a calibration pass on chanspec %04x: 0x644 written %u %u %u (floor %u); watched as after an opening\n",
		ac->chanspec, kept[0], kept[1], kept[2], lp->floor);
	if (brcms_ac_loop_guard(ac, "after a calibration pass"))
		mod_delayed_work(system_wq, &lp->poll,
				 msecs_to_jiffies(AC_LOOP_FAST_MS));
}

/*
 * Fast reads after an opening, and reads asked by the status path: every
 * 20 ms for 5 s, and beyond while the index of a chain is not judged yet
 * (pass 2b: the time a not-published read is kept stays within 20 ms of
 * the bound of the guard).
 */
void brcms_ac_loop_poll_work(struct work_struct *w)
{
	struct brcms_ac *ac = container_of(to_delayed_work(w), struct brcms_ac,
					   lp.poll);
	struct brcms_ac_tssi *lp = &ac->lp;

	/*
	 * The loop may open during the PHY init of a start, before hw_up:
	 * the reads only need the core clocked.
	 */
	mutex_lock(&ac->mtx);
	if (ac->clk && lp->open &&
	    brcms_ac_loop_guard(ac, lp->st_log ? "after the first statuses" :
				"fast read") && (lp->fast_left || !lp->judged)) {
		if (lp->fast_left)
			lp->fast_left--;
		mod_delayed_work(system_wq, &lp->poll,
				 msecs_to_jiffies(AC_LOOP_FAST_MS));
	}
	mutex_unlock(&ac->mtx);
}

/*
 * Pass 2d: at each PHY init (clean-room spec 29 §3.3, §3.8 point 1), the next opening
 * is again the "first since the PHY init". Called before the idle
 * measurement and the targets of the end of the PHY init.
 */
void brcms_ac_loop_phy_init(struct brcms_ac *ac)
{
	ac->lp.opened_since_init = false;
}

/*
 * Pass 2d: measurement window at each watchdog turn, loop open (clean-room spec 29
 * §3.5, §3.8 point 4; clean-room spec 28 §3.8 step 2; clean-room spec 16b §3.7 as revised):
 * frame counter of the microcode below the reference (wrapped): the
 * reference takes the value read, the register is left; else 16 frames or
 * fewer since the opening: short (1), 17 or more: normal (4). The window
 * does not touch the gain (clean-room spec 28 §3.12).
 */
void brcms_ac_loop_window(struct brcms_ac *ac)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	u16 cur, d;
	u8 w;

	if (!ac_txpwr_win || !lp->open)
		return;
	cur = brcms_ac_read_shm(ac, AC_M_TXALLFRM);
	if (cur < lp->win_ref) {
		lp->win_ref = cur;
		return;
	}
	d = cur - lp->win_ref;
	w = d <= AC_WIN_FRAMES ? AC_WIN_SHORT : AC_WIN_NORMAL;
	if (w == lp->win)
		return;
	mod(ac, ACPHY_TXPCTL_N, ACPHY_TXPCTL_WIN, w << 8);
	lp->win = w;
	lp->win_changes++;
	ac_info(ac, "J8-29-F1: window %u after %u frames since the opening on chanspec %04x: 0x071 %04x\n",
		w, d, ac->chanspec, rd(ac, ACPHY_TXPCTL_N));
}

/* Status path (interrupt thread): n statuses read; reads after 1, 4 ... */
void brcms_ac_loop_status(struct brcms_ac *ac, unsigned int n)
{
	struct brcms_ac_tssi *lp = &ac->lp;

	if (!READ_ONCE(lp->open) || !n)
		return;
	lp->st_since_open += n;
	if (lp->st_next && lp->st_since_open >= lp->st_next) {
		lp->st_next = lp->st_next >= AC_LOOP_ST_LAST ? 0 :
			      lp->st_next * 4;
		lp->st_log = true;
		mod_delayed_work(system_wq, &lp->poll, 0);
	}
}
