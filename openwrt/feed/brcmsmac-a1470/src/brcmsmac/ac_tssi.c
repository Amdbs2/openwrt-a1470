// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: power detector of the AC-PHY rev 1, idle measurement,
 * targets and estimation tables of the closed power loop.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 28: §3.2 (detector set for
 *    the power measure), §3.3 (samples of the detector, transmitter lit
 *    without signal), §3.4 (idle measurement and when it is made), §3.10
 *    (frame of a calibration pass, as seen from the loop), §6 (D1 to D5);
 *  - clean-room spec 23: §3.2 (caps of the board), §3.5
 *    (targets), §3.6 (what the AC-PHY part writes), §6 (R1 to R8);
 *  - clean-room spec 30: radio 0x04E and 0x166
 *    through the idle measurement; §6 D3a to D3e replace the radio part of
 *    D3; V1 to V5 (reads only);
 *  - clean-room spec 16 §3.3, 16b §3.7;
 *  - project decisions of 21/11/2026.
 *
 * Everything is closed by default; nothing changes unless the module is
 * loaded with:
 *  - ac_tssi_idle=1: detector set at the band settings and idle
 *    measurement at the end of the PHY init and at the full calibration a
 *    MAC init, an association or a BSS start would make. The idle
 *    measurement lights the transmitter with zero gain words and a zero
 *    multiplier: only the carrier leaks, at a level the specs leave
 *    unknown (clean-room spec 28 §3.3). The targets are computed and logged only;
 *  - ac_tssi_idle=2: in addition, the writes of clean-room spec 23 §3.6 (targets,
 *    start index, delay, window, estimation tables, table 0x21), the loop
 *    staying cut (assertion D5 of clean-room spec 28, R7 of clean-room spec 23);
 *  - ac_txpwr_loop=1 (with ac_tssi_idle): the writes, then the loop opened
 *    by ac_txpwr.c under its guard.
 *
 * Departures from the original driver, all toward less power: the target
 * of each chain is lowered by ac_txpwr_backoff_qdb (24 by default) and
 * never above the limit of the regulatory base of Linux for the channel
 * (mac80211), and with ac_clm=1 (J8 pass 3, ac_clm.c) never above the
 * target of the original driver under Apple's country table, each frame
 * then lowered by the per-frame attenuation of its rate (pass 3b); the start
 * index is the fixed
 * index of the module, not 20; the loop opens only on 20 MHz channels
 * (clean-room spec 23 covers 20 MHz only); the loop never opens without a sane idle
 * measurement and tables that pass R6.
 *
 * Project decision, no new
 * spec: with ac_txpwr_loop_wide=1 (0 by default), the loop may also open
 * on a 40 or 80 MHz channel of the 5 GHz radio, never in 2.4 GHz. Only if:
 * Apple's country table is in service on the channel with every class of
 * frames of the channel computed (clean-room spec 31 §3.7, §3.11 point 1), so that
 * the retained target is the minimum of ours and of the original driver's
 * over every class (clean-room spec 31 §3.9 point 2) and the exclusion of clean-room spec 32
 * §3.6 point 3 is judged class by class; the last idle measurement was made
 * at the width of the channel (N = 256 in 80 MHz, clean-room spec 28 §3.3 step 7) and
 * is sane; table 0x21 reads back as written (clean-room spec 23 §3.6 step 10). When
 * the measurement at the width comes later (start of the BSS), the opening
 * is judged again right after it. Nothing else is relaxed: floor, guard,
 * window, minimum of the targets, folds.
 *
 * Clean-room spec 34, revising clean-room spec 30 §6
 * and clean-room spec 28: D3b under 0x803F, D3c on bits
 * 14:6 (field 8:6 is a state the chip sets, the code of the analog TX filter
 * of the width), J8-34-F logs fields 8:6 and 5:0 (V1, V2); V5: the loop does
 * not open on a wide channel if a byte written in table 0x21 is negative
 * (J8-34-V5); V3: one word of table 0x21 changed for the test frames of
 * ac_pwrtest.c, loop cut only, put back at the end and at any tune. Clean-room spec 34
 * §4: the original driver does not measure again when the width changes;
 * our demand of a measurement at the width of the channel stays, as our own
 * precaution.
 *
 * The constants of the board (probe offsets in table 7) are read from
 * tssi-probe-offsets.bin, extracted on the board by a1470-fwcutter; none
 * is in this file and none is logged.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/math.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define rd(ac, a)		brcms_ac_phy_read(ac, a)
#define wr(ac, a, v)		brcms_ac_phy_write(ac, a, v)
#define mod(ac, a, m, v)	brcms_ac_phy_mod(ac, a, m, v)
#define rrd(ac, a)		brcms_ac_radio_read(ac, a)
#define rwr(ac, a, v)		brcms_ac_radio_write(ac, a, v)
#define rmod(ac, a, m, v)	brcms_ac_radio_mod(ac, a, m, v)

#define P(c, a)		((a) + AC_PHY_CHAIN(c))
#define R(c, a)		((a) + AC_RADIO_CHAIN(c))

#define AC_FW_DIR	"brcm/a1470/"

static uint ac_tssi_idle;
module_param(ac_tssi_idle, uint, 0444);
MODULE_PARM_DESC(ac_tssi_idle,
		 "AC cores, J8 (clean-room spec 28 §3.2-§3.4): 1 = power detector set and idle measurement (transmitter lit with zero gain words and multiplier: carrier leak, level unknown); 2 = also the targets and estimation tables of clean-room spec 23 written, loop cut (D5); 0 = closed. Load time only");

static bool ac_txpwr_loop;
module_param(ac_txpwr_loop, bool, 0444);
MODULE_PARM_DESC(ac_txpwr_loop,
		 "AC cores, J8 (clean-room spec 23, project decision of 21/11/2026): open the closed power loop from the fixed index, under the guard of the index floor (32 in 5 GHz, 20 in 2.4 GHz); needs ac_tssi_idle and a sane idle measurement; 20 MHz channels only unless ac_txpwr_loop_wide=1. Load time only");

/*
 * Project decision of 22/11/2026: the loop on 40 and
 * 80 MHz channels of the 5 GHz radio. Closed by default: without it the
 * refusal above 20 MHz stays.
 */
static bool ac_txpwr_loop_wide;
module_param(ac_txpwr_loop_wide, bool, 0444);
MODULE_PARM_DESC(ac_txpwr_loop_wide,
		 "AC cores, J8 pass 4: with ac_txpwr_loop=1, also open the loop on a 40 or 80 MHz channel of the 5 GHz radio (never in 2.4 GHz); needs ac_clm=1 with every class of frames of the channel computed, and a sane idle measurement made at the width of the channel. 0 = refused above 20 MHz. Load time only");

bool brcms_ac_tssi_loop_wide(void)
{
	return ac_txpwr_loop && ac_txpwr_loop_wide;
}

/* Reasons of a refusal that a later idle measurement may lift (pass 4) */
static const char ac_why_idle[] = "no sane idle measurement";
static const char ac_why_idle_w[] =
	"last idle measurement not made at the width of the channel (J8 pass 4: N = 256 in 80 MHz, clean-room spec 28 §3.3 step 7); judged again after the next one";

/*
 * Project decision of 21/11/2026, 19:30; clean-room spec 32 §3.6:
 * the loop may open in 2.4 GHz, after the essays Z1 to Z4 in 5 GHz. A
 * parameter of its own, so that the 5 GHz essays never open it on the
 * other radio; it also needs ac_clm=1 with the table in service on the
 * channel (exclusion of clean-room spec 32 §3.6 point 3).
 */
static bool ac_txpwr_loop_2g;
module_param(ac_txpwr_loop_2g, bool, 0444);
MODULE_PARM_DESC(ac_txpwr_loop_2g,
		 "AC cores, J8 pass 3c (clean-room spec 32 §3.6): with ac_txpwr_loop=1, also open the loop on the 2.4 GHz radio (index floor 20, start at the fixed index); needs ac_clm=1 and the country table in service on the channel. 0 = the 2.4 GHz loop stays cut. Load time only");

static uint ac_txpwr_backoff_qdb = 24;
module_param(ac_txpwr_backoff_qdb, uint, 0444);
MODULE_PARM_DESC(ac_txpwr_backoff_qdb,
		 "AC cores, J8: quarter dB taken off the target of clean-room spec 23 for every rate (24 = 6 dB by default; never negative)");

static bool ac_txpwr_log;
module_param(ac_txpwr_log, bool, 0644);
MODULE_PARM_DESC(ac_txpwr_log,
		 "AC cores, J8 diagnosis: one line per watchdog turn with 0x070, 0x640, 0x642, 0x644, 0x645, 0x646 of each chain (MAC suspended for the reads; R7, R8, D5)");

/* PHY registers and tables of this file (clean-room spec 28 §2.1, clean-room spec 23 §2) */
#define ACPHY_LOOP_BITS		0xe000		/* 0x070 bits 15:13 */
#define AC_TBL_0C		0x0c		/* digital multipliers */
#define AC_T0C_M1(c)		(0x63 + 4 * (c))
#define AC_T0C_M2(c)		(0x73 + 4 * (c))
#define AC_TBL_EST(c)		(0x40 + 0x20 * (c))	/* estimation tables */
#define AC_TBL_21		0x21
#define AC_T21_N		24

/* Bounds of the guard on the idle measurement (implementation choice, logged) */
#define AC_IDLE_LIM		500	/* |value| under the rails of 10 bits */
/*
 * Between chains, same measurement: 40 since the project decision of
 * 21/11/2026, 14:45 (Q5b; 28 to 33 seen in 2.4 GHz, stable), was 32.
 */
#define AC_IDLE_SPREAD		40
#define AC_IDLE_STEP		16	/* between two measurements, same channel */

/* Constants of clean-room spec 23 (§4) */
#define AC_TGT_BACKOFF_DEF	6	/* qdB, no backoff variable on the board */
#define AC_TGT_FLOOR		4	/* qdBm, 1 dBm (clean-room spec 16b §3.5) */

static unsigned int ac_idle_level(void)
{
	return ac_tssi_idle <= 2 ? ac_tssi_idle : 0;
}

bool brcms_ac_tssi_on(void)
{
	return ac_idle_level() > 0;
}

bool brcms_ac_tssi_loop_wanted(void)
{
	return ac_txpwr_loop && brcms_ac_tssi_on();
}

bool brcms_ac_tssi_log(void)
{
	return ac_txpwr_log;
}

/* TX chains of the board */
static u8 ac_tx_board(struct brcms_ac *ac)
{
	u8 hw = BIT(ac->nchains) - 1;

	return (ac->txchain ? ac->txchain : hw) & hw;
}

/* ---------------------------------------------------------------------- */
/* Table extracted on the board (clean-room spec 28 §4)                               */
/* ---------------------------------------------------------------------- */

void brcms_ac_tssi_tables(struct brcms_ac *ac)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	const struct firmware *fw;
	int c, ret;

	lp->probe_ok = false;
	if (ac_tssi_idle > 2)
		ac_err(ac, "J8-28: ac_tssi_idle %u refused (0, 1 or 2 allowed): closed\n",
		       ac_tssi_idle);
	if (ac_txpwr_loop && !brcms_ac_tssi_on())
		ac_err(ac, "J8-23: ac_txpwr_loop needs ac_tssi_idle: the loop stays cut\n");
	if (!brcms_ac_tssi_on())
		return;
	ret = firmware_request_nowarn(&fw, AC_FW_DIR "tssi-probe-offsets.bin",
				      &ac->core->dev);
	if (ret) {
		ac_warn(ac, "J8-28: tssi-probe-offsets.bin missing (%d): idle measurement closed (run a1470-fwcutter, format 5)\n",
			ret);
		return;
	}
	if (fw->size != 2 * AC_NCHAIN) {
		ac_err(ac, "J8-28: tssi-probe-offsets.bin: %zu bytes, expected %u: idle measurement closed\n",
		       fw->size, 2 * AC_NCHAIN);
	} else {
		for (c = 0; c < AC_NCHAIN; c++)
			lp->probe_off[c] = get_unaligned_le16(fw->data + 2 * c);
		lp->probe_ok = true;
	}
	release_firmware(fw);
	{
		/* M1 of clean-room spec 29, without hardware: -99700 over 256 reads */
		volatile s32 m1 = -99700;
		s32 r = m1 >> 8;

		ac_info(ac, "J8-29-M1: control without hardware: -99700 >> 8 = %d (expected -390): %s\n",
			r, r == -390 ? "ok" : "DIFFERS");
	}
	ac_info(ac, "J8-28: idle measurement %s (probe offsets %s); targets and tables %s; loop %s, backoff %u qdB, index floor %u on this radio\n",
		lp->probe_ok ? "ON (ac_tssi_idle)" : "CLOSED",
		lp->probe_ok ? "loaded" : "ABSENT",
		ac_idle_level() >= 2 || ac_txpwr_loop ? "written (loop cut until it opens)" :
		"computed and logged only",
		ac_txpwr_loop ? "WANTED (ac_txpwr_loop, under the guard)" : "cut",
		ac_txpwr_backoff_qdb, brcms_ac_txidx_floor(ac));
}

/* ---------------------------------------------------------------------- */
/* Pass 2d: radio 0x04E read after each step of the idle measurement       */
/* ---------------------------------------------------------------------- */

/*
 * First essay of 21/11/2026: in 2.4 GHz, radio 0x04E
 * read f400 at the "before" read of D3 and e600 at step 2 of the first
 * sample run (bits 12 and 9); in 5 GHz at the BSS start, e4c0 then e400
 * (bits 7:6). By clean-room spec 28, no step in between writes it: §3.4 step 2 (the
 * carrier search hold of clean-room spec 06 §3.8), §3.2 (PHY 0x727, 0x73C; radio
 * 0x548 to 0x54C, 0x40B, 0x01A, 0x017, 0x01F, 0x170), D1 (reads), §3.4
 * step 4 (0x401), §3.3 step 1 (0x40F bit 9, 0x394 kept) and step 2 (bit 1
 * of 0x19E). Each of them is followed here by a read of 0x04E of the three
 * chains, without any write, to name the one after which it changes.
 * Logged by ac_d3p_log() (line J8-28-D3P) with ac_tssi_trace, or when D3
 * finds radio 0x04E different. Only inside an idle measurement (d3p.on).
 */
static void ac_d3p_at(struct brcms_ac *ac, const char *at, int ch)
{
	struct brcms_ac_d3p *p = &ac->lp.d3p;
	int c;

	if (!p->on || p->n >= AC_D3P_MAX)
		return;
	for (c = 0; c < AC_NCHAIN; c++)
		p->v[p->n][c] = c < ac->nchains ? rrd(ac, R(c, 0x04e)) : 0;
	p->at[p->n] = at;
	p->ch[p->n] = ch;
	p->n++;
}

#define ac_d3p(ac, at)	ac_d3p_at(ac, at, -1)

/* ---------------------------------------------------------------------- */
/* Detector set for the power measure (clean-room spec 28 §3.2)                       */
/* ---------------------------------------------------------------------- */

void brcms_ac_det_setup(struct brcms_ac *ac)
{
	u8 mask = brcms_ac_rx_chains(ac);
	int c;

	for (c = 0; c < AC_NCHAIN; c++) {			/* PHY side */
		if (!(mask & BIT(c)))
			continue;
		mod(ac, P(c, 0x727), BIT(2), BIT(2));
		ac_d3p_at(ac, "28 §3.2 PHY 0x727 bit 2", c);
		mod(ac, P(c, 0x73c), BIT(4), 0);
		ac_d3p_at(ac, "28 §3.2 PHY 0x73c bit 4", c);
	}
	rmod(ac, 0x548, BIT(0), BIT(0));				/* 1 */
	rwr(ac, 0x549, 0);
	rwr(ac, 0x54a, 0);
	rwr(ac, 0x54b, 0);
	rwr(ac, 0x54c, 0);
	ac_d3p(ac, "28 §3.2 step 1 (radio 0x548-0x54c)");
	rmod(ac, 0x40b, BIT(0), 0);					/* 2 */
	ac_d3p(ac, "28 §3.2 step 2 (radio 0x40b)");
	for (c = 0; c < AC_NCHAIN; c++) {				/* 3 */
		if (!(mask & BIT(c)))
			continue;
		rmod(ac, R(c, 0x01a), 0x00f0, 1 << 4);			/* a */
		ac_d3p_at(ac, "28 §3.2 step 3a (radio 0x01a 7:4)", c);
		rmod(ac, R(c, 0x01a), BIT(2), BIT(2));			/* b */
		ac_d3p_at(ac, "28 §3.2 step 3b (radio 0x01a bit 2)", c);
		if (c == 0)						/* c */
			rmod(ac, 0x54b, 0xff00, 1 << 8);
		else if (c == 1)
			rmod(ac, 0x54b, 0x00ff, 1);
		else
			rmod(ac, 0x54c, 0xff00, 1 << 8);
		ac_d3p_at(ac, "28 §3.2 step 3c (radio 0x54b/0x54c)", c);
		rmod(ac, R(c, 0x01a), 0x0300, 0);			/* d */
		ac_d3p_at(ac, "28 §3.2 step 3d (radio 0x01a 9:8)", c);
		rmod(ac, R(c, 0x017), BIT(1), 0);			/* e */
		ac_d3p_at(ac, "28 §3.2 step 3e (radio 0x017 bit 1)", c);
		rmod(ac, R(c, 0x01f), BIT(2), 0);			/* f */
		ac_d3p_at(ac, "28 §3.2 step 3f (radio 0x01f bit 2)", c);
		rmod(ac, R(c, 0x170), BIT(8), BIT(8));			/* g */
		ac_d3p_at(ac, "28 §3.2 step 3g (radio 0x170 bit 8)", c);
	}
}

/* D1: the fields of §3.2 read back */
static bool ac_d1(struct brcms_ac *ac, u8 mask, char *buf, size_t n)
{
	u16 r54b = rrd(ac, 0x54b), r54c = rrd(ac, 0x54c), want = 0, a[AC_NCHAIN] = {};
	bool ok;
	int c;

	if (mask & BIT(0))
		want |= 0x0100;
	if (mask & BIT(1))
		want |= 0x0001;
	ok = r54b == want;
	if (mask & BIT(2))
		ok &= (r54c >> 8) == 1;
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		a[c] = rrd(ac, R(c, 0x01a));
		ok &= ((a[c] >> 4) & 0xf) == 1 && (a[c] & BIT(2)) &&
		      !(a[c] & 0x0300);
		ok &= !!(rrd(ac, R(c, 0x170)) & BIT(8));
		ok &= !(rrd(ac, R(c, 0x017)) & BIT(1));
		ok &= !(rrd(ac, R(c, 0x01f)) & BIT(2));
		ok &= (rd(ac, P(c, 0x727)) & BIT(2)) &&
		      !(rd(ac, P(c, 0x73c)) & BIT(4));
	}
	snprintf(buf, n, "radio 0x54b %04x 0x54c %04x, 0x01a %04x %04x %04x",
		 r54b, r54c, a[0], a[1], a[2]);
	return ok;
}

/* ---------------------------------------------------------------------- */
/* Samples of the detector, transmitter lit without signal (clean-room spec 28 §3.3)  */
/* ---------------------------------------------------------------------- */

struct ac_smp_keep {
	u16 m1[AC_NCHAIN], m2[AC_NCHAIN];
	u16 r747[AC_NCHAIN], r732[AC_NCHAIN], r733[AC_NCHAIN];
	u16 r734[AC_NCHAIN], r722[AC_NCHAIN];
	u16 ra04e[AC_NCHAIN], ra166[AC_NCHAIN];
};

/*
 * Radio 0x04E and 0x166 through one sample run. Clean-room spec 30 §3.1 confirms the
 * order of clean-room spec 28 §3.3: saved at step 3 after the forcing of 0x722 of the
 * same chain, written back at step 9 after it is lifted; the bits 14:12 of
 * 0x04E then read as the PHY state, not as written (clean-room spec 30 §3.2). Pass 2e
 * (clean-room spec 30 D3e): the restore of the spec alone, as the original driver;
 * the rewrite "from before the forcings" of pass 2c is gone. Kept for each
 * register (0 = 0x04E, 1 = 0x166) and chain, reads only:
 *  pre:  read at step 2, before any forcing of step 3;
 *  sav:  the save of the spec (step 3, under the forcings);
 *  frc:  read right after step 3 for the chain (V2 of clean-room spec 30);
 *  spec: read back after the restore of the spec (step 9, V3).
 */
#define ac_smp_ra brcms_ac_smp_ra	/* in ac.h, kept off the stack */

static const u16 ac_smp_ra_reg[2] = { 0x04e, 0x166 };

static bool ac_tssi_trace;
module_param(ac_tssi_trace, bool, 0644);
MODULE_PARM_DESC(ac_tssi_trace,
		 "AC cores, J8 diagnosis (clean-room spec 30 V1 to V3): radio 0x04E step by step through the idle measurement (J8-28-D3P), and one line per sample run with radio 0x04E and 0x166 of each chain before the forcings, saved under them, right after step 3 and after the restore of the spec (J8-28-D3T)");

bool brcms_ac_tssi_trace(void)
{
	return ac_tssi_trace;
}

/*
 * One sample run for chain c: the settings of the three chains forced, the
 * test signal started at zero amplitude, 2^lg reads of the detector of
 * chain c, everything put back. *sum: the reads summed on 32 signed bits;
 * *mean: the sum shifted right arithmetically by lg (clean-room spec 29 §3.6: rounded
 * toward minus infinity; pass 2 divided, truncating toward zero). *late:
 * the start bit of 0x403 still at 1 after 1 ms. ra: radio 0x04E and 0x166
 * through the run (struct ac_smp_ra).
 */
static noinline_for_stack void ac_sample(struct brcms_ac *ac, int c, u8 mask,
					 unsigned int lg, s16 *mean, s32 *sum,
					 bool *late, struct ac_smp_ra *ra)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	struct brcms_ac_rd_prep p;
	struct ac_smp_keep k;
	u16 m5[AC_NCHAIN][2], r400, v;
	unsigned int i, polls, n = 1u << lg;
	s32 s = 0;
	int ch, r;

	memset(ra, 0, sizeof(*ra));
	brcms_ac_aux_prepare(ac, &p);					/* 1 */
	if (lp->d3p.runs)
		ac_d3p(ac, "28 §3.3 step 1 (preparation: 0x40f bit 9)");

	mod(ac, ACPHY_RXFE_CTL, BIT(1), BIT(1));			/* 2 */
	if (lp->d3p.runs) {
		ac_d3p(ac, "28 §3.3 step 2 (0x19e bit 1 at 1)");
		lp->d3p.runs = false;	/* the first run only */
	}
	for (ch = 0; ch < ac->nchains; ch++) {
		k.m1[ch] = brcms_ac_tbl_read16(ac, AC_TBL_0C, AC_T0C_M1(ch));
		k.m2[ch] = brcms_ac_tbl_read16(ac, AC_TBL_0C, AC_T0C_M2(ch));
		k.r747[ch] = rd(ac, P(ch, 0x747));
		k.r732[ch] = rd(ac, P(ch, 0x732));
		k.r733[ch] = rd(ac, P(ch, 0x733));
		k.r734[ch] = rd(ac, P(ch, 0x734));
		k.r722[ch] = rd(ac, P(ch, 0x722));
		/* the radio values before any forcing (reads only) */
		for (r = 0; r < 2; r++)
			ra->pre[r][ch] = rrd(ac, R(ch, ac_smp_ra_reg[r]));
	}
	for (ch = 0; ch < ac->nchains; ch++) {				/* 3 */
		wr(ac, P(ch, 0x732), 0);
		wr(ac, P(ch, 0x733), 0);
		wr(ac, P(ch, 0x747), 0);
		mod(ac, P(ch, 0x734), 0x0038, 0);
		mod(ac, P(ch, 0x722), BIT(0), BIT(0));
		mod(ac, P(ch, 0x722), BIT(3), BIT(3));
		brcms_ac_tbl_write16(ac, AC_TBL_0C, AC_T0C_M1(ch), 0);
		brcms_ac_tbl_write16(ac, AC_TBL_0C, AC_T0C_M2(ch), 0);
		k.ra04e[ch] = rrd(ac, R(ch, 0x04e));
		k.ra166[ch] = rrd(ac, R(ch, 0x166));
		ra->sav[0][ch] = k.ra04e[ch];
		ra->sav[1][ch] = k.ra166[ch];
		v = brcms_ac_tbl_read16(ac, ACPHY_TBL_RFSEQ, lp->probe_off[ch]);
		rmod(ac, R(ch, 0x04e), 0x0e00, (v & 7) << 9);
		rmod(ac, R(ch, 0x166), BIT(1), BIT(1));
		/*
		 * Clean-room spec 30 V2 (reads only): 0x166 bit 1 at 1; 0x04E bits 11:9
		 * equal to the 3 low bits of the table 7 entry, bits 14:12 at 0.
		 */
		ra->t7[ch] = v;
		for (r = 0; r < 2; r++)
			ra->frc[r][ch] = rrd(ac, R(ch, ac_smp_ra_reg[r]));
		if (!(ra->frc[1][ch] & BIT(1)) ||
		    ((ra->frc[0][ch] >> 9) & 7) != (v & 7) ||
		    (ra->frc[0][ch] & 0x7000))
			ra->v2_bad++;
	}
	mod(ac, ACPHY_RXFE_CTL, BIT(1), p.b1_19e);			/* 4 */
	udelay(100);

	/* 5: test signal at zero amplitude, nested carrier search hold */
	brcms_ac_carrier_hold(ac, true);
	for (ch = 0; ch < ac->nchains; ch++) {
		m5[ch][0] = brcms_ac_tbl_read16(ac, AC_TBL_0C, AC_T0C_M1(ch));
		m5[ch][1] = brcms_ac_tbl_read16(ac, AC_TBL_0C, AC_T0C_M2(ch));
		brcms_ac_tbl_write16(ac, AC_TBL_0C, AC_T0C_M1(ch), 0);
		brcms_ac_tbl_write16(ac, AC_TBL_0C, AC_T0C_M2(ch), 0);
	}
	mod(ac, 0x471, BIT(0), 0);
	wr(ac, 0x463, 0);
	wr(ac, 0x461, 0xffff);
	wr(ac, 0x462, 0x3c);
	r400 = rd(ac, 0x400);
	mod(ac, 0x400, BIT(0), BIT(0));
	mod(ac, 0x460, BIT(2), 0);
	mod(ac, 0x460, BIT(0), 0);
	mod(ac, 0x382, 0xc000, 0);
	mod(ac, 0x460, BIT(0), BIT(0));
	for (polls = 0; polls < 100; polls++) {
		if (!(rd(ac, 0x403) & BIT(0)))
			break;
		udelay(10);
	}
	*late = polls == 100;
	wr(ac, 0x400, r400);
	brcms_ac_carrier_hold(ac, false);

	udelay(100);							/* 6 */

	brcms_ac_aux_pulse(ac, mask);					/* 7 */
	udelay(100);
	for (i = 0; i < n; i++) {
		brcms_ac_probe_sel(ac, c);
		rd(ac, 0x013);
		s += brcms_ac_aux_val(rd(ac, 0x012));
	}
	*sum = s;
	*mean = (s16)(s >> lg);		/* arithmetic shift (clean-room spec 29 §3.6) */

	v = rd(ac, 0x464);						/* 8 */
	if (v & BIT(0))
		mod(ac, 0x460, BIT(1), BIT(1));
	else if (v & BIT(1))
		mod(ac, 0x382, BIT(15), 0);
	mod(ac, 0x460, BIT(2), 0);
	for (ch = 0; ch < ac->nchains; ch++) {
		brcms_ac_tbl_write16(ac, AC_TBL_0C, AC_T0C_M1(ch), m5[ch][0]);
		brcms_ac_tbl_write16(ac, AC_TBL_0C, AC_T0C_M2(ch), m5[ch][1]);
	}
	brcms_ac_resetcca(ac);		/* clean-room spec 06 §3.7, played in any case */

	mod(ac, ACPHY_RXFE_CTL, BIT(1), BIT(1));			/* 9 */
	for (ch = 0; ch < ac->nchains; ch++) {
		wr(ac, P(ch, 0x732), k.r732[ch]);
		wr(ac, P(ch, 0x733), k.r733[ch]);
		wr(ac, P(ch, 0x747), k.r747[ch]);
		wr(ac, P(ch, 0x722), k.r722[ch]);
		wr(ac, P(ch, 0x734), k.r734[ch]);
		brcms_ac_tbl_write16(ac, AC_TBL_0C, AC_T0C_M1(ch), k.m1[ch]);
		brcms_ac_tbl_write16(ac, AC_TBL_0C, AC_T0C_M2(ch), k.m2[ch]);
		rwr(ac, R(ch, 0x04e), k.ra04e[ch]);
		rwr(ac, R(ch, 0x166), k.ra166[ch]);
	}
	/*
	 * Clean-room spec 30 V3 (reads only): 0x166 back to its value before the
	 * forcings; 0x04E bits 11:9 back to their value at the entry into the
	 * carrier search hold (§3.4 step 2). Nothing is written again here
	 * (D3e); D3a to D3c judge the measurement.
	 */
	for (ch = 0; ch < ac->nchains; ch++) {
		for (r = 0; r < 2; r++) {
			if (ra->sav[r][ch] != ra->pre[r][ch])
				ra->forced++;
			ra->spec[r][ch] = rrd(ac, R(ch, ac_smp_ra_reg[r]));
		}
		if (ra->spec[1][ch] != ra->pre[1][ch] ||
		    ((ra->spec[0][ch] ^ lp->hold_in[ch]) & 0x0e00))
			ra->v3_bad++;
	}
	mod(ac, ACPHY_RXFE_CTL, BIT(1), p.b1_19e);

	brcms_ac_aux_undo(ac, &p);					/* 10 */
}

/* One line per sample run (ac_tssi_trace), or when V2 or V3 is not seen */
static noinline_for_stack void ac_smp_ra_log(struct brcms_ac *ac, int c,
					     const struct ac_smp_ra *ra)
{
	char buf[360];
	int ch, r, o = 0;

	for (ch = 0; ch < ac->nchains; ch++) {
		for (r = 0; r < 2; r++)
			o += scnprintf(buf + o, sizeof(buf) - o,
				       "%sc%d %03x %04x/%04x/%04x/%04x",
				       o ? "; " : "", ch, ac_smp_ra_reg[r],
				       ra->pre[r][ch], ra->sav[r][ch],
				       ra->frc[r][ch], ra->spec[r][ch]);
		o += scnprintf(buf + o, sizeof(buf) - o, "; c%d table 7 bits 2:0 %u",
			       ch, ra->t7[ch] & 7);
	}
	ac_info(ac, "J8-28-D3T: sample run of chain %d, radio before the forcings/saved under them (§3.3 step 3)/right after step 3 (clean-room spec 30 V2)/after the restore of the spec (V3): %s; saves under the forcings %u, V2 %s (%u), V3 %s (%u)\n",
		c, buf, ra->forced, ra->v2_bad ? "NOT SEEN" : "ok", ra->v2_bad,
		ra->v3_bad ? "NOT SEEN" : "ok", ra->v3_bad);
}

/*
 * Pass 2d: the reads of radio 0x04E along the measurement. The first point
 * and the last one are always given; in between, only the points where a
 * chain reads otherwise than at the point before ("at <step>: c0 c1 c2").
 * Cut into several lines if needed (part k/n is not known in advance:
 * "cont." marks a continuation).
 */
static noinline_for_stack void ac_d3p_log(struct brcms_ac *ac, unsigned int m)
{
	const struct brcms_ac_d3p *p = &ac->lp.d3p;
	char buf[480], lbl[16];
	unsigned int i, chg = 0;
	int o = 0, part = 0;

	buf[0] = 0;
	for (i = 0; i < p->n; i++) {
		bool show = !i || i == p->n - 1 ||
			    memcmp(p->v[i], p->v[i - 1], sizeof(p->v[i]));

		if (!show)
			continue;
		if (i && i != p->n - 1)
			chg++;
		if (o > (int)sizeof(buf) - 96) {
			ac_info(ac, "J8-28-D3P: measurement %u, radio 0x04e c0 c1 c2%s: %s\n",
				m, part ? " (cont.)" : "", buf);
			o = 0;
			part++;
		}
		lbl[0] = 0;
		if (p->ch[i] >= 0)
			snprintf(lbl, sizeof(lbl), " c%d", p->ch[i]);
		o += scnprintf(buf + o, sizeof(buf) - o, "%s%s%s: %04x %04x %04x",
			       o ? "; " : "", p->at[i], lbl, p->v[i][0],
			       p->v[i][1], p->v[i][2]);
	}
	ac_info(ac, "J8-28-D3P: measurement %u, radio 0x04e c0 c1 c2%s: %s (%u points read, %u changes in between%s)\n",
		m, part ? " (cont.)" : "", buf, p->n, chg,
		p->n >= AC_D3P_MAX ? ", TRACE FULL" : "");
}

/* ---------------------------------------------------------------------- */
/* Idle measurement (clean-room spec 28 §3.4), with D1 to D4                          */
/* ---------------------------------------------------------------------- */

/* What D3 and D4 compare before and after */
struct ac_d34 {
	u16 r401, r394, b40f, r400, r070;
	u16 ph[AC_NCHAIN][5];		/* 0x732, 0x733, 0x747, 0x722, 0x734 */
	u16 m1[AC_NCHAIN], m2[AC_NCHAIN];
	u16 ra04e[AC_NCHAIN], ra166[AC_NCHAIN];
	u16 g[AC_NCHAIN][3];		/* table 7, 0x100/0x103/0x106 + c */
};

static const u16 ac_d3_phy[5] = { 0x732, 0x733, 0x747, 0x722, 0x734 };

static void ac_d34_take(struct brcms_ac *ac, struct ac_d34 *s)
{
	int c, i;

	s->r401 = rd(ac, 0x401);
	s->r394 = rd(ac, 0x394);
	s->b40f = rd(ac, 0x40f) & BIT(9);
	s->r400 = rd(ac, 0x400);
	s->r070 = rd(ac, 0x070) & ACPHY_LOOP_BITS;
	for (c = 0; c < ac->nchains; c++) {
		for (i = 0; i < 5; i++)
			s->ph[c][i] = rd(ac, P(c, ac_d3_phy[i]));
		s->m1[c] = brcms_ac_tbl_read16(ac, AC_TBL_0C, AC_T0C_M1(c));
		s->m2[c] = brcms_ac_tbl_read16(ac, AC_TBL_0C, AC_T0C_M2(c));
		s->ra04e[c] = rrd(ac, R(c, 0x04e));
		s->ra166[c] = rrd(ac, R(c, 0x166));
		for (i = 0; i < 3; i++)
			s->g[c][i] = brcms_ac_tbl_read16(ac, ACPHY_TBL_RFSEQ,
							 0x100 + 3 * i + c);
	}
}

/* One D3 difference, named, appended to buf (pass 2b, request 2) */
static unsigned int ac_d3_one(char *buf, size_t n, int *o, int c,
			      const char *what, u16 x, u16 y)
{
	if (x == y)
		return 0;
	if (*o >= (int)n)
		return 1;
	if (c >= 0)
		*o += scnprintf(buf + *o, n - *o, "%sc%d %s %04x>%04x (bits %04x)",
				*o ? ", " : "", c, what, x, y, x ^ y);
	else
		*o += scnprintf(buf + *o, n - *o, "%s%s %04x>%04x (bits %04x)",
				*o ? ", " : "", what, x, y, x ^ y);
	return 1;
}

/*
 * Radio 0x04E (clean-room spec 30 §1.1, §6, as revised by clean-room spec 34 §1.1 and §7): bits
 * 15 and 5:0 compared from before to after (D3b, mask 0x803F); bits 14:6
 * (fields 14:12, 11:9 and 8:6, states the chip sets by itself) compared
 * only inside the carrier search hold, from its entry to its exit (D3c,
 * D3d), still blocking. Field 8:6 of chain 0 before the measurement is the
 * code of the analog TX filter of the width (clean-room spec 34 §1.1): logged only.
 */
#define AC_R04E_FIXED		0x803f
#define AC_R04E_STATE		0x7fc0
#define AC_R04E_F86(v)		(((v) >> 6) & 7)
#define AC_R04E_F50(v)		((v) & 0x3f)

/*
 * D3 differences, each named in buf as "register before>after (bits that
 * changed)"; D4 apart (*d4 = differences of 0x070 and table 7). hin, hout:
 * radio 0x04E at the entry into the carrier search hold and just before it
 * is left (D3c). *r04e: differences of radio 0x04E (D3b and D3c).
 */
static unsigned int ac_d34_cmp(struct brcms_ac *ac, const struct ac_d34 *a,
			       const struct ac_d34 *b, const u16 *hin,
			       const u16 *hout, unsigned int *d4,
			       unsigned int *d3c, unsigned int *r04e,
			       char *buf, size_t n)
{
	static const char * const ph[5] = {
		"PHY 0x732", "PHY 0x733", "PHY 0x747", "PHY 0x722", "PHY 0x734"
	};
	unsigned int d = 0, x, y;
	int c, i, o = 0;

	buf[0] = 0;
	*d3c = 0;
	*r04e = 0;
	*d4 = (a->r070 != b->r070) + (b->r070 != 0);
	d += ac_d3_one(buf, n, &o, -1, "PHY 0x401", a->r401, b->r401);
	d += ac_d3_one(buf, n, &o, -1, "PHY 0x394", a->r394, b->r394);
	d += ac_d3_one(buf, n, &o, -1, "PHY 0x40f bit 9", a->b40f, b->b40f);
	d += ac_d3_one(buf, n, &o, -1, "PHY 0x400", a->r400, b->r400);
	for (c = 0; c < ac->nchains; c++) {
		for (i = 0; i < 5; i++)
			d += ac_d3_one(buf, n, &o, c, ph[i], a->ph[c][i],
				       b->ph[c][i]);
		d += ac_d3_one(buf, n, &o, c, "table 0x0c 0x63+4c", a->m1[c],
			       b->m1[c]);
		d += ac_d3_one(buf, n, &o, c, "table 0x0c 0x73+4c", a->m2[c],
			       b->m2[c]);
		/* D3b: bits 15, 5:0, before > after (clean-room spec 34 §7) */
		x = ac_d3_one(buf, n, &o, c, "radio 0x04e bits 15,5:0 (D3b)",
			      a->ra04e[c] & AC_R04E_FIXED,
			      b->ra04e[c] & AC_R04E_FIXED);
		/* D3c: bits 14:6, hold entry > hold exit (clean-room spec 34 §7) */
		y = ac_d3_one(buf, n, &o, c,
			      "radio 0x04e bits 14:6 in the hold, entry>exit (D3c)",
			      hin[c] & AC_R04E_STATE, hout[c] & AC_R04E_STATE);
		*d3c += y;
		*r04e += x + y;
		d += x + y;
		/* D3a: 0x166 on 16 bits, before > after */
		d += ac_d3_one(buf, n, &o, c, "radio 0x166 (D3a)", a->ra166[c],
			       b->ra166[c]);
		for (i = 0; i < 3; i++)
			*d4 += a->g[c][i] != b->g[c][i];
	}
	return d;
}

/*
 * Clean-room spec 34 §7 V1 and V2, reads only, no criterion: field 8:6 and bits 5:0 of
 * radio 0x04E of each chain before the measurement, at the entry into the
 * hold, at its exit and after (line J8-34-F). V1 expects 8:6 at 0 on the
 * three chains inside the hold; V2 expects 5:0 at 0x00, 0x09 or 0x12 for a
 * channel of 20, 40 or 80 MHz. Field 8:6 of chain 0 before: the code of the
 * width (3, 4, 5), a statement only.
 */
static noinline_for_stack void ac_r04e_fields_log(struct brcms_ac *ac,
						  unsigned int m,
						  const struct ac_d34 *b,
						  const struct ac_d34 *a)
{
	const struct brcms_ac_tssi *lp = &ac->lp;
	u8 bw = brcms_ac_cs_bw(ac->chanspec);
	u8 e50 = bw == AC_BW_80 ? 0x12 : bw == AC_BW_40 ? 0x09 : 0x00;
	bool v1 = true, v2 = true;
	int c;

	for (c = 0; c < ac->nchains; c++) {
		v1 &= !AC_R04E_F86(lp->hold_in[c]) && !AC_R04E_F86(lp->hold_out[c]);
		v2 &= AC_R04E_F50(b->ra04e[c]) == e50 &&
		      AC_R04E_F50(lp->hold_in[c]) == e50 &&
		      AC_R04E_F50(lp->hold_out[c]) == e50 &&
		      AC_R04E_F50(a->ra04e[c]) == e50;
	}
	ac_info(ac, "J8-34-F: idle measurement %u, chanspec %04x (%s MHz): radio 0x04e field 8:6 c0 c1 c2 before %u %u %u, hold entry %u %u %u, hold exit %u %u %u, after %u %u %u (V1 %s: 0 in the hold); bits 5:0 before %02x %02x %02x, hold %02x %02x %02x / %02x %02x %02x, after %02x %02x %02x (V2 %s: %02x expected); field 8:6 is not a criterion, D3b masks 0x803f\n",
		m, ac->chanspec,
		bw == AC_BW_80 ? "80" : bw == AC_BW_40 ? "40" : "20",
		AC_R04E_F86(b->ra04e[0]), AC_R04E_F86(b->ra04e[1]),
		AC_R04E_F86(b->ra04e[2]),
		AC_R04E_F86(lp->hold_in[0]), AC_R04E_F86(lp->hold_in[1]),
		AC_R04E_F86(lp->hold_in[2]),
		AC_R04E_F86(lp->hold_out[0]), AC_R04E_F86(lp->hold_out[1]),
		AC_R04E_F86(lp->hold_out[2]),
		AC_R04E_F86(a->ra04e[0]), AC_R04E_F86(a->ra04e[1]),
		AC_R04E_F86(a->ra04e[2]),
		v1 ? "ok" : "no",
		AC_R04E_F50(b->ra04e[0]), AC_R04E_F50(b->ra04e[1]),
		AC_R04E_F50(b->ra04e[2]),
		AC_R04E_F50(lp->hold_in[0]), AC_R04E_F50(lp->hold_in[1]),
		AC_R04E_F50(lp->hold_in[2]),
		AC_R04E_F50(lp->hold_out[0]), AC_R04E_F50(lp->hold_out[1]),
		AC_R04E_F50(lp->hold_out[2]),
		AC_R04E_F50(a->ra04e[0]), AC_R04E_F50(a->ra04e[1]),
		AC_R04E_F50(a->ra04e[2]),
		v2 ? "ok" : "no", e50);
}

/*
 * §3.4, MAC suspended by the caller (PHY init, or the calibration pass of
 * ac_tssi_cal) and the loop cut. why: the occasion, for the log.
 */
void brcms_ac_tssi_idle(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	u8 mask = brcms_ac_rx_chains(ac);
	/* N = 2^lg reads: 1 in 20 and 40 MHz, 256 in 80 MHz (§3.3 step 7) */
	unsigned int lg = brcms_ac_cs_bw(ac->chanspec) == AC_BW_80 ? 8 : 0;
	unsigned int n = 1u << lg;
	unsigned int d3, d4, d3c, d3_04e;
	struct ac_d34 before, after;
	s16 mean[AC_NCHAIN] = {}, lo = 511, hi = -512;
	u16 r401, r645[AC_NCHAIN] = {}, v1[2][AC_NCHAIN] = {};
	bool late = false, l, d2 = true, prev_ok, rail = false, moved = false;
	bool v1_ok = true;
	char d1buf[80], d3buf[384], why_s[160];
	struct ac_smp_ra *ra;
	unsigned int ra_forced = 0, ra_v2 = 0, ra_v3 = 0;
	u8 ra_logmask = 0;
	int c, i, wo = 0;

	if (!brcms_ac_tssi_on() || !lp->probe_ok)
		return;
	if (!ac->radio_on || !ac->chanspec || !brcms_ac_core_live(ac))
		return;
	if (brcms_ac_listen_refuse(ac, AC_LS_IDLE))	/* J9 pass 8 */
		return;
	if (ac->scanning) {						/* 1 */
		lp->idle_held++;
		return;
	}
	if (!brcms_ac_mac_suspend(ac)) {
		brcms_ac_mac_enable(ac);
		ac_err(ac, "J8-28-D: MAC not suspended: no idle measurement (%s)\n",
		       why);
		return;
	}
	if (ac->lp.open) {	/* never with the loop open (§3.10 step 1) */
		brcms_ac_mac_enable(ac);
		ac_err(ac, "J8-28-D: loop open: no idle measurement (%s)\n", why);
		return;
	}
	ac_d34_take(ac, &before);
	/* pass 2d: the read of D3, then three more 10 µs apart (stability) */
	lp->d3p.n = 0;
	lp->d3p.on = true;
	lp->d3p.runs = true;
	for (c = 0; c < AC_NCHAIN; c++)
		lp->d3p.v[0][c] = before.ra04e[c];
	lp->d3p.at[0] = "D3 before";
	lp->d3p.ch[0] = -1;
	lp->d3p.n = 1;
	for (c = 0; c < 3; c++) {
		udelay(10);
		ac_d3p(ac, "D3 before, read again 10 us later");
	}
	if (!lp->idle_n)
		for (c = 0; c < AC_NCHAIN; c++)
			lp->r645_before[c] = rd(ac, P(c, 0x645)) & 0x3ff;

	brcms_ac_carrier_hold(ac, true);				/* 2 */
	/*
	 * Clean-room spec 30 D3c: first read of radio 0x04E inside the hold, right after
	 * the entry. V1: two more reads 10 us apart, no forcing yet.
	 */
	for (c = 0; c < AC_NCHAIN; c++)
		lp->hold_in[c] = c < ac->nchains ? rrd(ac, R(c, 0x04e)) : 0;
	if (lp->d3p.n < AC_D3P_MAX) {
		for (c = 0; c < AC_NCHAIN; c++)
			lp->d3p.v[lp->d3p.n][c] = lp->hold_in[c];
		lp->d3p.at[lp->d3p.n] = "28 §3.4 step 2 (carrier search hold entered, 06 §3.8; D3c entry)";
		lp->d3p.ch[lp->d3p.n] = -1;
		lp->d3p.n++;
	}
	for (i = 0; i < 2; i++) {
		udelay(10);
		for (c = 0; c < ac->nchains; c++) {
			v1[i][c] = rrd(ac, R(c, 0x04e));
			v1_ok &= v1[i][c] == lp->hold_in[c];
		}
		if (lp->d3p.n < AC_D3P_MAX) {
			memcpy(lp->d3p.v[lp->d3p.n], v1[i], sizeof(v1[i]));
			lp->d3p.at[lp->d3p.n] = "in the hold, read again 10 us later (clean-room spec 30 V1)";
			lp->d3p.ch[lp->d3p.n] = -1;
			lp->d3p.n++;
		}
	}
	brcms_ac_det_setup(ac);						/* 3 */
	lp->d1_ok = ac_d1(ac, mask, d1buf, sizeof(d1buf));
	ac_d3p(ac, "D1 (reads)");
	r401 = rd(ac, 0x401);						/* 4 */
	mod(ac, 0x401, 0x7007, mask | (mask << 12));
	ac_d3p(ac, "28 §3.4 step 4 (0x401)");
	for (c = 0; c < AC_NCHAIN; c++) {				/* 5 */
		if (!(mask & BIT(c)))
			continue;
		ra = &lp->ra_run[c];
		ac_sample(ac, c, mask, lg, &mean[c], &lp->idle_sum[c], &l, ra);
		late |= l;
		mod(ac, P(c, 0x645), 0x03ff, (u16)mean[c] & 0x3ff);
		ra_forced += ra->forced;
		ra_v2 += ra->v2_bad;
		ra_v3 += ra->v3_bad;
		/* logged after the MAC is enabled again */
		if (ac_tssi_trace || ra->v2_bad || ra->v3_bad)
			ra_logmask |= BIT(c);
	}
	ac_d3p(ac, "28 §3.4 step 5 done (all sample runs)");
	wr(ac, 0x401, r401);						/* 6 */
	/* Clean-room spec 30 D3c: second read, 0x401 put back, just before the exit */
	for (c = 0; c < AC_NCHAIN; c++)
		lp->hold_out[c] = c < ac->nchains ? rrd(ac, R(c, 0x04e)) : 0;
	if (lp->d3p.n < AC_D3P_MAX) {
		for (c = 0; c < AC_NCHAIN; c++)
			lp->d3p.v[lp->d3p.n][c] = lp->hold_out[c];
		lp->d3p.at[lp->d3p.n] = "28 §3.4 step 6 (0x401 put back; D3c exit)";
		lp->d3p.ch[lp->d3p.n] = -1;
		lp->d3p.n++;
	}
	brcms_ac_carrier_hold(ac, false);
	ac_d3p(ac, "28 §3.4 step 6 (carrier search hold left)");

	/* D2: 0x645 holds the mean; D3, D4: everything put back */
	for (c = 0; c < AC_NCHAIN; c++) {
		r645[c] = rd(ac, P(c, 0x645)) & 0x3ff;
		if ((mask & BIT(c)) && r645[c] != ((u16)mean[c] & 0x3ff))
			d2 = false;
	}
	ac_d34_take(ac, &after);
	if (lp->d3p.n < AC_D3P_MAX) {		/* the read of D3 "after" */
		for (c = 0; c < AC_NCHAIN; c++)
			lp->d3p.v[lp->d3p.n][c] = after.ra04e[c];
		lp->d3p.at[lp->d3p.n] = "D3 after";
		lp->d3p.ch[lp->d3p.n] = -1;
		lp->d3p.n++;
	}
	/*
	 * Pass 2d: two more reads once D3 has its value (so D3 is read at the
	 * same moment as in pass 2c), MAC still suspended: does the register
	 * come back by itself?
	 */
	udelay(100);
	ac_d3p(ac, "D3 after + 100 us (MAC suspended)");
	udelay(900);
	ac_d3p(ac, "D3 after + 1 ms (MAC suspended)");
	lp->d3p.on = false;
	lp->d3p.runs = false;
	brcms_ac_mac_enable(ac);
	/*
	 * D3 (clean-room spec 28 §6 as revised by clean-room spec 30 §6): everything as before,
	 * except radio 0x04E, compared under 0x803F from before to after
	 * (D3b) and, for bits 14:6, from the entry into the hold to its exit
	 * (D3c, D3d; clean-room spec 34 §7); radio 0x166 on 16 bits (D3a). All blocking.
	 */
	d3 = ac_d34_cmp(ac, &before, &after, lp->hold_in, lp->hold_out, &d4,
			&d3c, &d3_04e, d3buf, sizeof(d3buf));
	for (c = 0; c < AC_NCHAIN; c++)
		if (ra_logmask & BIT(c))
			ac_smp_ra_log(ac, c, &lp->ra_run[c]);
	/* the path of radio 0x04E, with the trace or on a D3b/D3c miss */
	if (ac_tssi_trace || d3_04e) {
		ac_d3p_log(ac, lp->idle_n + 1);
		lp->d3p_logged++;
	}
	lp->ra_forced += ra_forced;
	lp->ra_v2_bad += ra_v2;
	lp->ra_v3_bad += ra_v3;
	if (d3c)
		lp->idle_d3c_bad++;
	if (!v1_ok)
		lp->v1_bad++;

	lp->idle_n++;
	lp->idle_t = ac->wd_ticks;
	lp->idle_why = why;
	if (late)
		lp->idle_wait_to++;
	if (d3)
		lp->idle_d3_bad++;
	if (d4)
		lp->idle_d4_bad++;
	prev_ok = lp->idle_valid && lp->idle_cs == ac->chanspec;
	if (lp->idle_valid) {
		memcpy(lp->idle_prev, lp->idle, sizeof(lp->idle));
		lp->idle_prev_cs = lp->idle_cs;
		lp->idle_prev_valid = true;
	}
	memcpy(lp->idle, mean, sizeof(lp->idle));
	lp->idle_mask = mask;
	lp->idle_cs = ac->chanspec;
	lp->idle_n_avg = n == 256 ? 0 : n;
	lp->idle_valid = mask == ac_tx_board(ac);

	/*
	 * The guard on the measurement. Pass 2b:
	 * every reason that holds is given, not the first one only.
	 */
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		rail |= abs(mean[c]) > AC_IDLE_LIM;
		lo = min(lo, mean[c]);
		hi = max(hi, mean[c]);
		moved |= prev_ok && abs(mean[c] - lp->idle_prev[c]) > AC_IDLE_STEP;
	}
	why_s[0] = 0;
#define AC_WHY(cond, s)							\
	do {								\
		if ((cond) && wo < (int)sizeof(why_s))			\
			wo += scnprintf(why_s + wo, sizeof(why_s) - wo,	\
					"%s%s", wo ? "; " : "", s);	\
	} while (0)
	AC_WHY(!lp->idle_valid, "not every TX chain measured");
	AC_WHY(rail, "a value at the rail of 10 bits");
	AC_WHY(lp->idle_valid && hi - lo > AC_IDLE_SPREAD,
	       "chains too far apart");
	AC_WHY(moved, "a chain moved since the previous measurement");
	AC_WHY(!lp->d1_ok, "D1 differs");
	AC_WHY(!d2, "D2 differs");
	AC_WHY(d3, "D3 differs");
	AC_WHY(d4, "D4 differs");
#undef AC_WHY
	lp->idle_sane = !wo;

	ac_info(ac, "J8-29-M1: idle measurement %u: sums %d %d %d, shifted right by %u: means %d %d %d (clean-room spec 29 §3.6, arithmetic shift)\n",
		lp->idle_n, lp->idle_sum[0], lp->idle_sum[1], lp->idle_sum[2],
		lg, mean[0], mean[1], mean[2]);
	ac_info(ac, "J8-28-D: idle measurement %u (%s), chanspec %04x, N %u: chains %x: %d %d %d (spread %d, bound %d); 0x645 bits 9:0 %03x %03x %03x (D2 %s; before the first measurement %03x %03x %03x); previous on this channel %s %d %d %d; D1 %s (%s); radio 0x04e in the hold, entry %04x %04x %04x, exit %04x %04x %04x (V1 %s); radio 0x04e/0x166 saved under the forcings %u, V2 misses %u, V3 misses %u; D3 %s (%u differ%s%s); D4 %s (%u differ); start of the test signal %s; %s%s\n",
		lp->idle_n, why, ac->chanspec, n, mask, mean[0], mean[1],
		mean[2], hi - lo, AC_IDLE_SPREAD, r645[0], r645[1], r645[2],
		d2 ? "ok" : "DIFFERS",
		lp->r645_before[0], lp->r645_before[1], lp->r645_before[2],
		prev_ok ? "" : "(none)", prev_ok ? lp->idle_prev[0] : 0,
		prev_ok ? lp->idle_prev[1] : 0, prev_ok ? lp->idle_prev[2] : 0,
		lp->d1_ok ? "ok" : "DIFFERS", d1buf, lp->hold_in[0],
		lp->hold_in[1], lp->hold_in[2], lp->hold_out[0],
		lp->hold_out[1], lp->hold_out[2],
		v1_ok ? "ok" : "DIFFERS (not blocking)", ra_forced, ra_v2,
		ra_v3, d3 ? "DIFFERS" : "ok", d3,
		d3 ? ": " : "", d3buf, d4 ? "DIFFERS" : "ok", d4,
		late ? "LATE (0x403 bit 0 after 1 ms)" : "ok",
		wo ? "NOT SANE for the loop: " : "sane for the loop", why_s);
	ac_r04e_fields_log(ac, lp->idle_n, &before, &after);
}

/* ---------------------------------------------------------------------- */
/* Caps of the board and targets (clean-room spec 23 §3.2, §3.5)                      */
/* ---------------------------------------------------------------------- */

static unsigned int ac_q4(u32 w, int i)
{
	return (w >> (4 * i)) & 0xf;
}

static int ac_sq4(u32 w, int i)
{
	int v = ac_q4(w, i);

	return v >= 8 ? v - 16 : v;
}

/*
 * §3.2 rule 2 from base: 2.4 GHz 4 CCK, 8 OFDM, 10 MCS (0 to 7, VHT 8 and
 * 9); 5 GHz 8 OFDM, 10 MCS. Returns the number of caps; *ofdm and *mcs
 * give where each family starts.
 */
static int ac_caps_rule2(struct brcms_ac *ac, int sub, s16 base, s16 *cap,
			 int *ofdm, int *mcs)
{
	struct brcms_ac_cal *cal = &ac->cal;
	int n = 0, i, lr, k;
	u32 w;

	if (ac->band_2g) {
		u32 lrw = cal->ofdmlrbw202gpo, hr = cal->ofdm2gpo >> 16;

		for (i = 0; i < 4; i++)
			cap[n++] = base - 2 * ac_q4(cal->cckbw202gpo, i);
		*ofdm = n;
		cap[n++] = base - 2 * ac_q4(lrw, 0);		/* 6 */
		cap[n++] = base - 2 * ac_q4(lrw, 0);		/* 9 */
		cap[n++] = base - 2 * ac_q4(lrw, 1);		/* 12 */
		cap[n++] = base - 2 * ac_q4(lrw, 1);		/* 18 */
		for (i = 0; i < 4; i++)				/* 24 to 54 */
			cap[n++] = base - 2 * ac_q4(hr, i);
		w = cal->mcsbw202gpo;
		lr = ac_sq4(lrw, 2);
	} else {
		k = sub <= 1 ? 0 : sub == 2 ? 1 : 2;	/* l, m, h */
		w = cal->mcsbw205gpo[k];
		lr = ac_sq4(cal->mcslr5gpo[k], 0);
		*ofdm = n;
		cap[n] = base - 2 * ac_q4(w, 0);		/* 6 */
		cap[n + 1] = cap[n];				/* 9 */
		cap[n + 2] = cap[n] - 2 * lr;			/* 12 */
		cap[n + 3] = cap[n + 2];			/* 18 */
		n += 4;
		for (i = 1; i <= 4; i++)			/* 24 to 54 */
			cap[n++] = base - 2 * ac_q4(w, i);
	}
	*mcs = n;
	cap[n] = base - 2 * ac_q4(w, 0);			/* MCS 0 */
	cap[n + 1] = cap[n] - 2 * lr;				/* MCS 1 */
	cap[n + 2] = cap[n + 1];				/* MCS 2 */
	n += 3;
	for (i = 1; i <= 7; i++)		/* MCS 3 to 7, VHT 8 and 9 */
		cap[n++] = base - 2 * ac_q4(w, i);
	return n;
}

/* §3.2 and §3.5 for the channel; NULL, or why no target */
static const char *ac_targets(struct brcms_ac *ac, u16 cs, int sub)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	struct brcms_ac_cal *cal = &ac->cal;
	s16 cap2[24], v, t, hi;
	int c, i, n, ofdm, mcs;

	if (!ac->band_2g && sub < 1)
		return "no 5 GHz sub-band for the channel (subband5gver not 4)";
	if (ac->reg_dbm <= 0)
		return "no limit of the regulatory base from mac80211";
	if (ac->reg_chan != brcms_ac_cs_primary(cs))
		return "limit of mac80211 known for another channel";
	lp->reg_qdbm = ac->reg_dbm * 4;

	lp->base = 0x7fff;
	for (c = 0; c < AC_NCHAIN; c++) {
		lp->maxp[c] = ac->band_2g ? cal->maxp2g[c] :
				cal->maxp5g[c][sub - 1];
		lp->base = min(lp->base, lp->maxp[c]);		/* rule 1 */
	}
	if (lp->base <= 0)
		return "maxp absent or 0";
	n = ac_caps_rule2(ac, sub, lp->base, cap2, &ofdm, &mcs);
	for (c = 0; c < AC_NCHAIN; c++) {
		hi = 0;
		for (i = 0; i < n; i++) {
			v = cap2[i];
			if (lp->maxp[c] > lp->base)		/* rule 3 */
				v += lp->maxp[c] - lp->base;
			v = min(v, lp->maxp[c]);		/* rule 4 */
			if (!c)
				lp->cap0[i] = v;
			/* §3.5: min with the regulatory limit, backoff, floor */
			t = min_t(int, v, lp->reg_qdbm) - AC_TGT_BACKOFF_DEF;
			if (t < 0)
				t = 0;
			if (t < AC_TGT_FLOOR)
				t = AC_TGT_FLOOR;
			hi = max(hi, t);
		}
		lp->hi[c] = hi;
		/* our backoff, never under the floor, never over 31.75 dBm */
		t = hi - (int)min_t(uint, ac_txpwr_backoff_qdb, 127);
		lp->tgt[c] = clamp_t(int, t, AC_TGT_FLOOR, 127);
		/* coefficients of §3.6 step 4: a1, b0, b1 */
		if (ac->band_2g) {
			lp->a1[c] = (s16)cal->pa2g[c][0];
			lp->b0[c] = (s16)cal->pa2g[c][1];
			lp->b1[c] = (s16)cal->pa2g[c][2];
		} else {
			lp->a1[c] = (s16)cal->pa5g[c][3 * (sub - 1)];
			lp->b0[c] = (s16)cal->pa5g[c][3 * (sub - 1) + 1];
			lp->b1[c] = (s16)cal->pa5g[c][3 * (sub - 1) + 2];
		}
	}
	lp->ncap0 = n;
	/*
	 * J8 pass 3 (clean-room spec 31, ac_clm=1): each target becomes the smaller of
	 * itself and the target of the original driver under "EU"/45; never
	 * higher. Without ac_clm, or if the table is refused, unchanged.
	 */
	brcms_ac_clm_apply(ac, cs, lp->tgt);
	return NULL;
}

/* §3.6 step 9 for chain c, with the checks of R6 */
static bool ac_est_build(struct brcms_ac *ac, int c)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	s32 a1 = lp->a1[c], b0 = lp->b0[c], b1 = lp->b1[c], num, den, q;
	bool ok = a1 != 0;
	int t;

	for (t = 0; t < AC_EST_N; t++) {
		den = 32768 + a1 * t;
		if (den <= 0) {
			ok = false;
			q = 127;
		} else {
			num = 512 * b0 + 32 * b1 * t;
			q = DIV_ROUND_CLOSEST(num, den);
		}
		lp->est[c][t] = clamp_t(s32, q, -8, 127);
		if (t && lp->est[c][t] > lp->est[c][t - 1])
			ok = false;				/* not decreasing */
	}
	q = clamp_t(s32, DIV_ROUND_CLOSEST(b0, 64), -8, 127);
	ok &= lp->est[c][0] == q;
	ok &= lp->est[c][127] <= lp->est[c][0] - 40;
	return ok;
}

/* §3.6 step 10: table 0x21; NULL, or why it is not given by the spec */
static const char *ac_t21(struct brcms_ac *ac, int sub, u32 *w)
{
	struct brcms_ac_cal *cal = &ac->cal;
	unsigned int sh;
	int c;
	s8 b40, b80;

	memset(w, 0, AC_T21_N * sizeof(*w));
	if (ac->band_2g)
		return cal->pdoffset2g40mvalid == 1 ? NULL :
		       "pdoffset2g40mvalid is not 1: table 0x21 not given by clean-room spec 23 §3.6 step 10";
	sh = 4 * (sub - 1);
	for (c = 0; c < AC_NCHAIN; c++) {
		b40 = (s8)(((cal->pdoffset40m[c] >> sh) & 0xf) << 4) >> 4;
		b80 = (s8)(((cal->pdoffset80m[c] >> sh) & 0xf) << 4) >> 4;
		w[1] |= (u32)(u8)b40 << (8 * c);
		w[5] |= (u32)(u8)b40 << (8 * c);
		w[6] |= (u32)(u8)b40 << (8 * c);
		w[10] |= (u32)(u8)b80 << (8 * c);
	}
	return NULL;
}

/*
 * §3.6 steps 2 to 11, the loop cut (ac_txpwr.c cut it at the tune; bits
 * 15:13 of 0x070 are never written here). Read back: targets, start
 * indices, entries 0, 64, 127 of each estimation table, loop bits at 0.
 */
static bool ac_write_targets(struct brcms_ac *ac, const u32 *t21)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	struct brcms_ac_cal *cal = &ac->cal;
	u8 mask = ac_tx_board(ac), buf[AC_EST_N * 2], b21[AC_T21_N * 4];
	static const u8 chk[3] = { 0, 64, 127 };
	u16 s19e, pd, dly;
	bool ok = true;
	int c, t;

	brcms_ac_mac_suspend(ac);
	s19e = rd(ac, ACPHY_RXFE_CTL);					/* 2 */
	mod(ac, ACPHY_RXFE_CTL, BIT(1), BIT(1));
	mod(ac, 0x072, BIT(0), BIT(0));
	mod(ac, 0x070, BIT(8),						/* 3 */
	    (ac->radio_rev == 4 || ac->phy_rev == 3) ? BIT(8) : 0);
	mod(ac, 0x072, BIT(14), BIT(14));				/* 5 */
	for (c = 0; c < AC_NCHAIN; c++)					/* 6 */
		if (mask & BIT(c))
			mod(ac, P(c, 0x644), 0x7f, lp->start);
	pd = ac->band_2g ? cal->pdgain2g : cal->pdgain5g;		/* 7 */
	dly = ac->phy_rev == 3 ? 150 : pd >= 5 ? 200 : pd == 4 ? 220 : 150;
	mod(ac, 0x071, 0x00ff, dly);
	mod(ac, 0x071, 0x0700, 4 << 8);
	mod(ac, 0x070, BIT(11), 0);
	mod(ac, 0x070, BIT(10), ac->phy_rev == 1 ? BIT(10) : 0);
	for (c = 0; c < AC_NCHAIN; c++)					/* 8 */
		if (mask & BIT(c))
			mod(ac, P(c, 0x646), 0x00ff, (u8)lp->tgt[c]);
	for (c = 0; c < AC_NCHAIN; c++) {				/* 9 */
		if (!(mask & BIT(c)))
			continue;
		for (t = 0; t < AC_EST_N; t++)
			put_unaligned_le16((u8)lp->est[c][t], buf + 2 * t);
		brcms_ac_tbl_write(ac, AC_TBL_EST(c), 0, 16, AC_EST_N, buf);
	}
	for (t = 0; t < AC_T21_N; t++)					/* 10 */
		put_unaligned_le32(t21[t], b21 + 4 * t);
	brcms_ac_tbl_write(ac, AC_TBL_21, 0, 32, AC_T21_N, b21);
	wr(ac, ACPHY_RXFE_CTL, s19e);					/* 11 */

	/* J8 pass 4: the 24 words of table 0x21 read back */
	memcpy(lp->t21, t21, sizeof(lp->t21));
	brcms_ac_tbl_read(ac, AC_TBL_21, 0, 32, AC_T21_N, b21);
	lp->t21_rb = true;
	for (t = 0; t < AC_T21_N; t++)
		lp->t21_rb &= get_unaligned_le32(b21 + 4 * t) == t21[t];
	ok &= lp->t21_rb;
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		ok &= (rd(ac, P(c, 0x646)) & 0xff) == (u8)lp->tgt[c];
		ok &= (rd(ac, P(c, 0x644)) & 0x7f) == lp->start;
		for (t = 0; t < 3; t++)
			ok &= brcms_ac_tbl_read16(ac, AC_TBL_EST(c), chk[t]) ==
			      (u8)lp->est[c][chk[t]];
	}
	ok &= !(rd(ac, 0x070) & ACPHY_LOOP_BITS);
	brcms_ac_mac_enable(ac);
	return ok;
}

/* R1 to R6, once per channel or at each tune with ac_txpwr_log */
static void ac_log_r(struct brcms_ac *ac, u16 cs, int sub, const char *no)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	const s16 *k = lp->cap0;
	bool r2 = true, r5 = true;
	int c, i, o = ac->band_2g ? 4 : 0, m = o + 8;

	ac_info(ac, "J8-23-R1: apple-sku %s (%s); R3: no backoff variable named by clean-room spec 23, default %u qdB; R4: %s\n",
		ac->cal.apple_sku,
		brcms_ac_clm_wanted() ?
		"limit of mac80211, and Apple's country table read on the board (ac_clm, clean-room spec 31): the lower target is kept" :
		"Apple's country table not used (ac_clm=0): limit of the regulatory base of Linux",
		AC_TGT_BACKOFF_DEF,
		brcms_ac_clm_wanted() ? "see the J8-31 lines" :
		"Apple's regulatory table not read");
	if (no) {
		ac_warn(ac, "J8-23: chanspec %04x: no target: %s\n", cs, no);
		return;
	}
	for (i = 0; i < lp->ncap0; i++)
		r2 &= k[i] <= lp->maxp[0] && k[i] >= 0 && k[i] <= 127;
	r2 &= k[o] == k[o + 1] && k[o + 2] == k[o + 3] && k[m + 1] == k[m + 2];
	if (ac->band_2g)
		ac_info(ac, "J8-23-R2: chanspec %04x: maxp %d %d %d qdBm, base %d; chain 0 caps CCK %d %d %d %d, OFDM %d %d %d %d %d %d %d %d, MCS %d %d %d %d %d %d %d %d (VHT 8, 9: %d %d): %s\n",
			cs, lp->maxp[0], lp->maxp[1], lp->maxp[2], lp->base,
			k[0], k[1], k[2], k[3], k[o], k[o + 1], k[o + 2],
			k[o + 3], k[o + 4], k[o + 5], k[o + 6], k[o + 7], k[m],
			k[m + 1], k[m + 2], k[m + 3], k[m + 4], k[m + 5],
			k[m + 6], k[m + 7], k[m + 8], k[m + 9],
			r2 ? "ok" : "CHECK");
	else
		ac_info(ac, "J8-23-R2: chanspec %04x, sub-band %d: maxp %d %d %d qdBm, base %d; chain 0 caps OFDM %d %d %d %d %d %d %d %d, MCS %d %d %d %d %d %d %d %d (VHT 8, 9: %d %d): %s\n",
			cs, sub, lp->maxp[0], lp->maxp[1], lp->maxp[2],
			lp->base, k[o], k[o + 1], k[o + 2], k[o + 3], k[o + 4],
			k[o + 5], k[o + 6], k[o + 7], k[m], k[m + 1], k[m + 2],
			k[m + 3], k[m + 4], k[m + 5], k[m + 6], k[m + 7],
			k[m + 8], k[m + 9], r2 ? "ok" : "CHECK");
	for (c = 0; c < AC_NCHAIN; c++)
		r5 &= lp->hi[c] >= AC_TGT_FLOOR &&
		      lp->hi[c] <= max(lp->reg_qdbm - AC_TGT_BACKOFF_DEF,
				       AC_TGT_FLOOR);
	ac_info(ac, "J8-23-R5: chanspec %04x: limit of mac80211 for channel %u: %d dBm (%d qdBm); high targets (clean-room spec 23 §3.5 with the limit of mac80211; NOT the target of the Apple firmware in service, which clean-room spec 29 §3.7 puts lower) %d %d %d qdBm: %s; targets for the loop (less %u qdB) %d %d %d qdBm\n",
		cs, ac->reg_chan, ac->reg_dbm, lp->reg_qdbm, lp->hi[0],
		lp->hi[1], lp->hi[2], r5 ? "ok" : "CHECK",
		ac_txpwr_backoff_qdb, lp->tgt[0], lp->tgt[1], lp->tgt[2]);
	for (c = 0; c < AC_NCHAIN; c++)
		ac_info(ac, "J8-23-R6: chain %d: a1 %d b0 %d b1 %d; estimation entries 0, 64, 127: %d %d %d qdBm: %s\n",
			c, lp->a1[c], lp->b0[c], lp->b1[c], lp->est[c][0],
			lp->est[c][64], lp->est[c][127],
			lp->r6_ok ? "ok" : "CHECK (no loop)");
}

/*
 * J8 pass 4, question 3 of clean-room spec 31 §7: table 0x21 as written for the
 * channel (clean-room spec 23 §3.6 step 10: words 1, 5, 6 from pdoffset40ma<c>, word
 * 10 from pdoffset80ma<c>, one signed byte per chain), and its read-back.
 * Which class of frames reads which word is [INCONNU] (clean-room spec 23 §7).
 */
static void ac_log_t21(struct brcms_ac *ac, u16 cs)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	const u32 *w = lp->t21;
	unsigned int t, other = 0;
	int bw = brcms_ac_cs_bw(cs);

	for (t = 0; t < AC_T21_N; t++)
		if (t != 1 && t != 5 && t != 6 && t != 10)
			other += w[t] != 0;
	ac_info(ac, "J8-4W-21: chanspec %04x (%u MHz): table 0x21 written for the channel: word 1 %08x, 5 %08x, 6 %08x (from pdoffset40ma, chain c in bits 8c+7:8c, signed: c0 %d c1 %d c2 %d), word 10 %08x (pdoffset80ma: c0 %d c1 %d c2 %d); other words non-zero %u (expected 0); read back as written: %s; which class of frames reads which word: unknown (clean-room spec 23 §7)\n",
		cs, bw == AC_BW_80 ? 80 : bw == AC_BW_40 ? 40 : 20, w[1], w[5],
		w[6], (s8)w[1], (s8)(w[1] >> 8), (s8)(w[1] >> 16), w[10],
		(s8)w[10], (s8)(w[10] >> 8), (s8)(w[10] >> 16), other,
		lp->t21_rb ? "yes" : "NO");
}

/*
 * Clean-room spec 34 §7 V3: one word of
 * table 0x21 (1, 2, 5, 6 or 10) gets a chosen byte for chain 0, the other
 * bytes and words as written for the channel; read back; ac_pwrtest.c then
 * sends the test frames of each class and puts the word back. Loop cut
 * only, 40 or 80 MHz channel of the 5 GHz radio, table written for this
 * channel and read back as written. The byte is bounded to -8..+8.
 *
 * Table 0x21 only corrects the estimate of the detector (clean-room spec 34 §3 point 1,
 * clean-room spec 23 §3.6 step 10); with the loop cut the gain comes from the fixed
 * index and nothing reads the estimate to set it: the emitted power does
 * not change. The loop cannot open while the word is changed (V3 checked in
 * brcms_ac_tssi_chan, and a tune puts the word back first). Mutex held.
 */
#define AC_V3_MIN	(-8)
#define AC_V3_MAX	8

static bool ac_t21_put(struct brcms_ac *ac, unsigned int word, u32 val)
{
	u8 b[4];
	bool ok;

	put_unaligned_le32(val, b);
	brcms_ac_mac_suspend(ac);
	brcms_ac_tbl_write(ac, AC_TBL_21, word, 32, 1, b);
	brcms_ac_tbl_read(ac, AC_TBL_21, word, 32, 1, b);
	ok = get_unaligned_le32(b) == val;
	brcms_ac_mac_enable(ac);
	return ok;
}

const char *brcms_ac_t21_v3_set(struct brcms_ac *ac, unsigned int word,
				int val)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	u32 w;

	if (word != 1 && word != 2 && word != 5 && word != 6 && word != 10)
		return "v3: word 1, 2, 5, 6 or 10 (clean-room spec 34 §7 V3)";
	if (val < AC_V3_MIN || val > AC_V3_MAX)
		return "v3: byte -8 to +8";
	if (lp->v3_on)
		return "v3: a word is already changed";
	if (ac_txpwr_loop || lp->open)
		return "v3: loop cut only (load without ac_txpwr_loop)";
	if (ac->band_2g || brcms_ac_cs_bw(ac->chanspec) == AC_BW_20)
		return "v3: 40 or 80 MHz channel of the 5 GHz radio only";
	if (!lp->written || !lp->t21_rb || lp->tgt_cs != ac->chanspec)
		return "v3: table 0x21 not written for this channel (ac_tssi_idle=2) or not read back as written";
	w = (lp->t21[word] & ~0xffu) | (u8)(s8)val;
	lp->v3_orig = lp->t21[word];
	lp->v3_word = word;
	lp->v3_val = val;
	lp->v3_cs = ac->chanspec;
	lp->v3_on = true;
	lp->v3_sets++;
	if (!ac_t21_put(ac, word, w)) {
		lp->v3_bad++;
		brcms_ac_t21_v3_restore(ac, "the changed word did not read back");
		return "v3: the changed word did not read back as written (word put back)";
	}
	ac_info(ac, "J8-34-V3: chanspec %04x (%u MHz), loop cut, fixed index %u: table 0x21 word %u %08x -> %08x (chain 0 byte %d -> %d), read back as written; other words as written for the channel\n",
		ac->chanspec,
		brcms_ac_cs_bw(ac->chanspec) == AC_BW_80 ? 80 : 40,
		brcms_ac_txidx_fixed(ac), word, lp->v3_orig, w,
		(s8)lp->v3_orig, val);
	return NULL;
}

/* The word of V3 put back as written for the channel; mutex held */
void brcms_ac_t21_v3_restore(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	bool ok;

	if (!lp->v3_on)
		return;
	ok = ac->hw_up && brcms_ac_core_live(ac) &&
	     ac_t21_put(ac, lp->v3_word, lp->v3_orig);
	lp->v3_on = false;
	lp->v3_restores++;
	if (!ok) {
		lp->v3_bad++;
		/* never reopened on a table not as written: rewritten at tune */
		lp->t21_rb = false;
		lp->written = false;
	}
	if (ok)
		ac_info(ac, "J8-34-V3: table 0x21 word %u put back to %08x (%s): read back as written\n",
			lp->v3_word, lp->v3_orig, why);
	else
		ac_warn(ac, "J8-34-V3: table 0x21 word %u put back to %08x (%s): NOT read back as written (targets marked not written)\n",
			lp->v3_word, lp->v3_orig, why);
}

/* Width of the last idle measurement equal to that of the channel (pass 4) */
static bool ac_idle_width_ok(struct brcms_ac *ac, u16 cs)
{
	struct brcms_ac_tssi *lp = &ac->lp;

	return lp->idle_valid && lp->idle_cs &&
	       brcms_ac_cs_bw(lp->idle_cs) == brcms_ac_cs_bw(cs);
}

/*
 * Clean-room spec 34 §7 V5: before the loop opens on a
 * 40 or 80 MHz channel, every byte of the 24 words written in table 0x21
 * for the channel is >= 0 (a positive byte raises the estimate of its class,
 * which the loop then sends lower, clean-room spec 34 §3 point 4; a negative one would
 * send it above the target). Whatever class reads the word. A negative byte:
 * its own line J8-34-V5, once per channel, and no opening.
 */
static bool ac_t21_v5(struct brcms_ac *ac, u16 cs)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	unsigned int t, b, neg = 0, first = AC_T21_N;

	for (t = 0; t < AC_T21_N; t++)
		for (b = 0; b < 4; b++)
			if ((s8)(lp->t21[t] >> (8 * b)) < 0) {
				neg++;
				if (first == AC_T21_N)
					first = t;
			}
	if (!neg)
		return true;
	if (lp->v5_cs != cs || ac_txpwr_log) {
		lp->v5_cs = cs;
		ac_warn(ac, "J8-34-V5: chanspec %04x: %u negative byte(s) in table 0x21 as written for the channel (first in word %u: %08x; words 1 %08x, 5 %08x, 6 %08x, 10 %08x): the loop is NOT opened on this channel (a class would be sent above the target)\n",
			cs, neg, first, lp->t21[first], lp->t21[1], lp->t21[5],
			lp->t21[6], lp->t21[10]);
	}
	return false;
}

/* One log line per channel and reason when the loop does not open */
static void ac_refuse(struct brcms_ac *ac, u16 cs, const char *why)
{
	struct brcms_ac_tssi *lp = &ac->lp;

	if (lp->refused == why && lp->refused_cs == cs && !ac_txpwr_log)
		return;
	lp->refused = why;
	lp->refused_cs = cs;
	ac_warn(ac, "J8-23-L: loop NOT opened on chanspec %04x: %s; fixed index %u\n",
		cs, why, brcms_ac_txidx_fixed(ac));
}

/*
 * After each tune and at the end of the PHY init (clean-room spec 23 §3.1, clean-room spec 09
 * §2.1 step 6): targets computed and logged; with ac_tssi_idle=2 or
 * ac_txpwr_loop, written with the loop cut; with ac_txpwr_loop, the loop
 * opened if every condition holds. Mutex held (or start), loop cut by the
 * tune; a call on the same channel cuts it first.
 */
void brcms_ac_tssi_chan(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	u16 cs = ac->chanspec;
	u32 t21[AC_T21_N];
	const char *no, *t21_no = NULL, *loop_no, *wide_no;
	bool wide = brcms_ac_cs_bw(cs) != AC_BW_20, logr;
	u8 kept[AC_NCHAIN];
	int sub = 0, c;

	if (!brcms_ac_tssi_on() || !cs || !ac->radio_on)
		return;
	/*
	 * J9 pass 8: on a listen-only chanspec, no targets and no loop: the
	 * loop is cut if it was open (its index is not kept), and opens again
	 * only by a later tune to 36 to 48.
	 */
	if (brcms_ac_listen_refuse(ac, AC_LS_LOOP)) {
		if (lp->open)
			brcms_ac_loop_pause(ac, kept);
		return;
	}
	/* pass 4b: the word of the V3 test put back at any tune */
	brcms_ac_t21_v3_restore(ac, why);
	if (lp->open)		/* clean-room spec 23 §3.6 step 2: the loop is cut first */
		brcms_ac_loop_pause(ac, kept);
	if (lp->tgt_cs != cs)	/* pass 4: host frames by class, per channel */
		memset(ac->tx_bw_n, 0, sizeof(ac->tx_bw_n));
	lp->written = false;
	lp->t21_rb = false;
	lp->floor = brcms_ac_txidx_floor(ac);
	lp->start = brcms_ac_txidx_fixed(ac);
	if (!ac->band_2g)
		sub = brcms_ac_subband(ac, 5000 + 5 * AC_CS_CHAN(cs));
	no = ac_targets(ac, cs, sub);
	if (no)		/* J8 pass 3b: no target, no per-frame attenuation */
		brcms_ac_clm_off(ac, cs, no);
	lp->tgt_valid = !no;
	lp->tgt_cs = cs;
	lp->tgt_why = no;
	lp->r6_ok = false;
	if (!no) {
		lp->r6_ok = true;
		for (c = 0; c < AC_NCHAIN; c++)
			lp->r6_ok &= ac_est_build(ac, c);
		t21_no = ac_t21(ac, sub, t21);
	}
	logr = ac_txpwr_log || !lp->logged_cs_valid || lp->logged_cs != cs;
	if (logr) {
		ac_log_r(ac, cs, sub, no);
		lp->logged_cs = cs;
		lp->logged_cs_valid = true;
	}
	if (!no && lp->r6_ok && !t21_no &&
	    (ac_idle_level() >= 2 || ac_txpwr_loop)) {
		lp->written = ac_write_targets(ac, t21);
		ac_info(ac, "J8-23: chanspec %04x (%s): targets %d %d %d qdBm, start index %u, estimation tables and table 0x21 written, loop cut: read-back %s\n",
			cs, why, lp->tgt[0], lp->tgt[1], lp->tgt[2], lp->start,
			lp->written ? "ok" : "DIFFERS");
		if (logr)
			ac_log_t21(ac, cs);
	}
	if (!ac_txpwr_loop)
		return;
	if (lp->dead)
		ac_refuse(ac, cs, "the guard cut it earlier (reload the module)");
	else if (ac->band_2g && !ac_txpwr_loop_2g)
		ac_refuse(ac, cs, "2.4 GHz without ac_txpwr_loop_2g=1 (clean-room spec 32 §6 Z5: after Z1 to Z4 in 5 GHz)");
	else if ((loop_no = brcms_ac_clm_loop_check(ac)))
		ac_refuse(ac, cs, loop_no);
	else if (wide && ac->band_2g)
		ac_refuse(ac, cs, "width above 20 MHz in 2.4 GHz (the 2.4 GHz radio stays in 20 MHz)");
	else if (wide && !ac_txpwr_loop_wide)
		ac_refuse(ac, cs, "width above 20 MHz without ac_txpwr_loop_wide=1 (clean-room spec 23 covers 20 MHz only; J8 pass 4)");
	else if (wide && (wide_no = brcms_ac_clm_wide_check(ac)))
		ac_refuse(ac, cs, wide_no);
	else if (!lp->idle_valid || !lp->idle_sane)
		ac_refuse(ac, cs, ac_why_idle);
	else if (wide && !ac_idle_width_ok(ac, cs))
		ac_refuse(ac, cs, ac_why_idle_w);
	else if (no)
		ac_refuse(ac, cs, no);
	else if (!lp->r6_ok)
		ac_refuse(ac, cs, "an estimation table fails R6");
	else if (t21_no)
		ac_refuse(ac, cs, t21_no);
	else if (!lp->written)
		ac_refuse(ac, cs, "targets or tables not read back as written");
	else if (wide && !ac_t21_v5(ac, cs))	/* lp->t21: as just written */
		ac_refuse(ac, cs, "a byte written in table 0x21 for the channel is negative (clean-room spec 34 §7 V5; see J8-34-V5)");
	else if (lp->v3_on)
		ac_refuse(ac, cs, "a word of table 0x21 changed by the V3 test (clean-room spec 34 §7 V3) is not put back");
	else if (ac->tx_blocked || !ac->tx_safe)
		ac_refuse(ac, cs, "emission not allowed (safety read-back)");
	else {
		if (wide)
			ac_info(ac, "J8-4W-L: chanspec %04x (%u MHz, %s): every condition of pass 4 holds: country table in service with every class computed; idle measurement on chanspec %04x, N %u, %d %d %d, sane (D3b under 0x803f, clean-room spec 34); table 0x21 read back as written, no negative byte (V5); targets %d %d %d qdBm (minimum of ours and of the original driver over every class); floor %u, start %u\n",
				cs, brcms_ac_cs_bw(cs) == AC_BW_80 ? 80 : 40, why,
				lp->idle_cs, lp->idle_n_avg ? lp->idle_n_avg : 256,
				lp->idle[0], lp->idle[1], lp->idle[2], lp->tgt[0],
				lp->tgt[1], lp->tgt[2], lp->floor, lp->start);
		brcms_ac_loop_open(ac);
	}
}

/*
 * The part of a full calibration this pass plays (clean-room spec 28 §3.4, §3.10):
 * MAC init, association, BSS start. Loop cut first (index kept), MAC
 * suspended (the word 0x0B8 is NOT written: project decision), idle
 * measurement, then the loop back with the kept index if the measurement
 * is sane, MAC enabled. Mutex held.
 */
void brcms_ac_tssi_cal(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	const char *why32;
	u8 kept[AC_NCHAIN];
	bool was;

	if (!brcms_ac_tssi_on() || !ac->hw_up)
		return;
	if (brcms_ac_listen_refuse(ac, AC_LS_IDLE))	/* J9 pass 8 */
		return;
	was = brcms_ac_loop_pause(ac, kept);				/* 1 */
	if (!brcms_ac_mac_suspend(ac))					/* 2 */
		ac_warn(ac, "J8-28-D: MAC suspension failed before the calibration pass (%s)\n",
			why);
	brcms_ac_tssi_idle(ac, why);					/* 3 */
	if (was) {							/* 4 */
		/*
		 * Pass 3c: the reference rate may have changed (a BSS started
		 * since the tune): the precautions of clean-room spec 32 §3.6 judged again
		 */
		why32 = brcms_ac_clm_loop_check(ac);
		if (why32)
			ac_warn(ac, "J8-32-X: loop left cut after the calibration pass (%s): %s; fixed index %u\n",
				why, why32, brcms_ac_txidx_fixed(ac));
		else if (lp->idle_sane)
			brcms_ac_loop_resume(ac, kept);
		else
			ac_warn(ac, "J8-28-D: loop left cut after the calibration pass (%s): idle measurement not sane; fixed index %u\n",
				why, brcms_ac_txidx_fixed(ac));
	}
	brcms_ac_mac_enable(ac);
	/*
	 * J8 pass 4: on a 40 or 80 MHz channel where the loop was refused for
	 * want of a sane idle measurement at the width of the channel, the
	 * opening is judged again now, with every condition (targets and
	 * tables written again first, loop cut).
	 */
	if (!was && brcms_ac_tssi_loop_wide() && !lp->open && !lp->dead &&
	    brcms_ac_cs_bw(ac->chanspec) != AC_BW_20 && !ac->band_2g &&
	    lp->refused_cs == ac->chanspec &&
	    (lp->refused == ac_why_idle || lp->refused == ac_why_idle_w) &&
	    lp->idle_sane && ac_idle_width_ok(ac, ac->chanspec)) {
		ac_info(ac, "J8-4W-L: chanspec %04x: idle measurement now at the width of the channel (%s, N %u): opening judged again\n",
			ac->chanspec, why, lp->idle_n_avg ? lp->idle_n_avg : 256);
		brcms_ac_tssi_chan(ac, "after the idle measurement at the width");
	}
}

/* Diagnosis line at each watchdog turn (R7, R8, D5), ac_txpwr_log */
void brcms_ac_tssi_turn(struct brcms_ac *ac)
{
	struct brcms_ac_tssi *lp = &ac->lp;
	u16 r070, r071, v640[AC_NCHAIN], v642[AC_NCHAIN], v644[AC_NCHAIN];
	u16 v645[AC_NCHAIN], v646[AC_NCHAIN];
	char s[AC_NCHAIN][128];	/* 96 cut the line on the board (pass 2b) */
	int c;

	if (!ac_txpwr_log || !brcms_ac_tssi_on() || !ac->hw_up ||
	    !ac->radio_on || !ac->chanspec)
		return;
	brcms_ac_mac_suspend(ac);
	r070 = rd(ac, 0x070);
	r071 = rd(ac, 0x071);
	for (c = 0; c < AC_NCHAIN; c++) {
		v640[c] = rd(ac, P(c, 0x640));
		v642[c] = rd(ac, P(c, 0x642));
		v644[c] = rd(ac, P(c, 0x644));
		v645[c] = rd(ac, P(c, 0x645));
		v646[c] = rd(ac, P(c, 0x646));
	}
	brcms_ac_mac_enable(ac);
	for (c = 0; c < AC_NCHAIN; c++) {
		snprintf(s[c], sizeof(s[c]),
			 "0x640 %04x (index %u, estimate %s%d) 0x642 %04x (estimate %s%d) 0x644 %u 0x646 %d 0x645 %03x",
			 v640[c], (v640[c] >> 8) & 0x7f,
			 v640[c] & BIT(15) ? "" : "invalid ",
			 (s8)(v640[c] & 0xff), v642[c],
			 v642[c] & BIT(8) ? "" : "invalid ",
			 (s8)(v642[c] & 0xff), v644[c] & 0x7f,
			 (s8)(v646[c] & 0xff), v645[c] & 0x3ff);
	}
	ac_info(ac, "J8-23-R7: turn %u, chanspec %04x, loop %s: 0x070 %04x (loop bits %u, R8 %s); 0x071 %04x (window %u, F1); c0 %s; c1 %s; c2 %s; fixed index %u; last host frame %u MHz, %u ms before the reads; host frames 20/40/80 MHz since the tune %u/%u/%u (J8 pass 4; beacons and acks of the microcode not counted, 20 MHz)\n",
		ac->wd_ticks, ac->chanspec,
		lp->open ? "OPEN" : lp->dead ? "cut by the guard" : "cut", r070,
		(r070 & ACPHY_LOOP_BITS) >> 13,
		(r070 & ACPHY_LOOP_BITS) == (lp->open ? ACPHY_LOOP_BITS : 0) ?
		"ok" : "DIFFERS", r071, (r071 >> 8) & 7, s[0], s[1], s[2],
		ac->txidx, 20u << READ_ONCE(ac->tx_last_bw),
		jiffies_to_msecs(jiffies - READ_ONCE(ac->tx_last_j)),
		ac->tx_bw_n[0], ac->tx_bw_n[1], ac->tx_bw_n[2]);
}

/* ---------------------------------------------------------------------- */
/* debugfs: /sys/kernel/debug/ieee80211/phyN/a1470/tssi                    */
/* ---------------------------------------------------------------------- */

static int ac_tssi_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	struct brcms_ac_tssi *lp = &ac->lp;
	int c;

	mutex_lock(&ac->mtx);
	seq_printf(s, "parameters: ac_tssi_idle %u, ac_txpwr_loop %u (2.4 GHz %u, 40/80 MHz %u), backoff %u qdB, floor %u; probe offsets %s\n",
		   ac_tssi_idle, ac_txpwr_loop, ac_txpwr_loop_2g,
		   ac_txpwr_loop_wide,
		   ac_txpwr_backoff_qdb,
		   brcms_ac_txidx_floor(ac), lp->probe_ok ? "loaded" : "absent");
	seq_printf(s, "idle: %s%s, chains %x, chanspec %04x, N %u, last at %u s (%s): %d %d %d; previous %d %d %d (chanspec %04x); 0x645 before the first %03x %03x %03x; measurements %u, held %u, D3 differ %u, D4 differ %u, late starts %u, D1 %s\n",
		   lp->idle_valid ? "valid" : "none",
		   lp->idle_valid ? (lp->idle_sane ? ", sane" : ", NOT SANE") : "",
		   lp->idle_mask, lp->idle_cs, lp->idle_n_avg ? lp->idle_n_avg : 256,
		   lp->idle_t, lp->idle_why ? lp->idle_why : "-", lp->idle[0],
		   lp->idle[1], lp->idle[2], lp->idle_prev[0], lp->idle_prev[1],
		   lp->idle_prev[2], lp->idle_prev_cs, lp->r645_before[0],
		   lp->r645_before[1], lp->r645_before[2], lp->idle_n,
		   lp->idle_held, lp->idle_d3_bad, lp->idle_d4_bad,
		   lp->idle_wait_to, lp->d1_ok ? "ok" : "differs");
	seq_printf(s, "idle, radio 0x04e/0x166 (clean-room spec 30): last hold entry %04x %04x %04x, exit %04x %04x %04x; D3c differ %u; V1 misses %u; saves under the forcings %u, V2 misses %u, V3 misses %u; step-by-step lines J8-28-D3P given %u\n",
		   lp->hold_in[0], lp->hold_in[1], lp->hold_in[2],
		   lp->hold_out[0], lp->hold_out[1], lp->hold_out[2],
		   lp->idle_d3c_bad, lp->v1_bad, lp->ra_forced, lp->ra_v2_bad,
		   lp->ra_v3_bad, lp->d3p_logged);
	seq_printf(s, "targets: %s on chanspec %04x%s%s; limit of mac80211 %d dBm (channel %u); maxp %d %d %d, base %d; high %d %d %d; written %d %d %d qdBm; tables %s, R6 %s\n",
		   lp->tgt_valid ? "valid" : "none", lp->tgt_cs,
		   lp->tgt_why ? ": " : "", lp->tgt_why ? lp->tgt_why : "",
		   ac->reg_dbm, ac->reg_chan, lp->maxp[0], lp->maxp[1],
		   lp->maxp[2], lp->base, lp->hi[0], lp->hi[1], lp->hi[2],
		   lp->tgt[0], lp->tgt[1], lp->tgt[2],
		   lp->written ? "written" : "not written",
		   lp->r6_ok ? "ok" : "fails");
	seq_printf(s, "table 0x21, V3 test (clean-room spec 34): %s (word %u, chain 0 byte %d, chanspec %04x); words changed %u, put back %u, read-backs differing %u\n",
		   lp->v3_on ? "A WORD IS CHANGED" : "no word changed",
		   lp->v3_word, lp->v3_val, lp->v3_cs, lp->v3_sets,
		   lp->v3_restores, lp->v3_bad);
	seq_printf(s, "table 0x21 (pass 4): words 1 %08x 5 %08x 6 %08x 10 %08x, read back %s; last idle measurement at the width of the channel: %s\n",
		   lp->t21[1], lp->t21[5], lp->t21[6], lp->t21[10],
		   lp->t21_rb ? "as written" : "NOT as written (or not written)",
		   ac_idle_width_ok(ac, ac->chanspec) ? "yes" : "no");
	for (c = 0; c < AC_NCHAIN; c++)
		seq_printf(s, "chain %d: estimation entries 0 64 127: %d %d %d qdBm; last index read %u, lowest since the opening %u, 0x640 %04x\n",
			   c, lp->est[c][0], lp->est[c][64], lp->est[c][127],
			   lp->last_idx[c], lp->min_idx[c], lp->last640[c]);
	seq_printf(s, "loop: %s, start %u, floor %u; openings %u, cut by a tune %u, guard reads %u, statuses since the opening %u, txallfrm +%u, index %s; reads not judged (0x640 0000, not published) %u, longest %u ms after an opening; last refusal: %s (chanspec %04x)\n",
		   lp->open ? "OPEN" : lp->dead ? "CUT BY THE GUARD (reload)" : "cut",
		   lp->start, lp->floor, lp->opens, lp->cuts_tune, lp->checks,
		   lp->st_since_open, lp->txall_d,
		   lp->judged ? "judged" : "not judged yet", lp->unpub_skips,
		   lp->unpub_max_ms, lp->refused ? lp->refused : "-",
		   lp->refused_cs);
	seq_printf(s, "loop, pass 2d (clean-room spec 29 §3.8): this watch is %s; a 0x640 at 0000 not judged only there, for %u ms at most; last not-published read %u ms after the opening; window (0x071 bits 10:8) %u, changes %u, reference txallfrm %u\n",
		   lp->first_watch ? "the first opening since the PHY init" :
		   "not the first opening (a 0000 cuts)", AC_LOOP_UNPUB_MS,
		   lp->unpub_last_ms, lp->win, lp->win_changes, lp->win_ref);
	mutex_unlock(&ac->mtx);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_tssi);

/*
 * Clean-room spec 30 V5: radio 0x04E of the three chains read every 10 ms for one
 * second, MAC running, with the frame counter of the microcode (SHM 0x0E0)
 * at each read. Reads only, each under the mutex; nothing is written.
 * Reading .../a1470/radio04e takes about one second.
 */
#define AC_V5_N		100
#define AC_V5_SHM_TXALLFRM	0x0e0

struct ac_v5 {
	u16 ms[AC_V5_N], tx[AC_V5_N], v[AC_V5_N][AC_NCHAIN];
};

static int ac_radio04e_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	unsigned long t0 = jiffies;
	unsigned int i, n = 0, hi76[AC_NCHAIN] = {}, nz86[AC_NCHAIN] = {};
	u8 seen86[AC_NCHAIN] = {};
	struct ac_v5 *r;
	int c;

	r = kzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return -ENOMEM;
	for (i = 0; i < AC_V5_N; i++) {
		mutex_lock(&ac->mtx);
		if (!ac->hw_up || !ac->radio_on || !brcms_ac_core_live(ac)) {
			mutex_unlock(&ac->mtx);
			break;
		}
		r->ms[i] = jiffies_to_msecs(jiffies - t0);
		r->tx[i] = brcms_ac_read_shm(ac, AC_V5_SHM_TXALLFRM);
		for (c = 0; c < AC_NCHAIN; c++)
			r->v[i][c] = c < ac->nchains ? rrd(ac, R(c, 0x04e)) : 0;
		mutex_unlock(&ac->mtx);
		n++;
		msleep(10);
	}
	seq_printf(s, "clean-room spec 30 V5: radio 0x04e every 10 ms, MAC running, %u reads%s\n",
		   n, n < AC_V5_N ? " (stopped: interface down)" : "");
	seq_puts(s, "ms txallfrm c0 c1 c2\n");
	for (i = 0; i < n; i++) {
		seq_printf(s, "%u %u %04x %04x %04x\n", r->ms[i],
			   (u16)(r->tx[i] - r->tx[0]), r->v[i][0], r->v[i][1],
			   r->v[i][2]);
		for (c = 0; c < AC_NCHAIN; c++) {
			hi76[c] += (r->v[i][c] & 0x00c0) == 0x00c0;
			nz86[c] += !!AC_R04E_F86(r->v[i][c]);
			seen86[c] |= BIT(AC_R04E_F86(r->v[i][c]));
		}
	}
	seq_printf(s, "bits 7:6 at 11: c0 %u, c1 %u, c2 %u of %u reads; frames sent %u\n",
		   hi76[0], hi76[1], hi76[2], n,
		   n ? (u16)(r->tx[n - 1] - r->tx[0]) : 0);
	/* clean-room spec 34 §7 V6 and V7: field 8:6 (code of the width: 3, 4, 5) */
	seq_printf(s, "clean-room spec 34 V6/V7: field 8:6 non-zero: c0 %u, c1 %u, c2 %u of %u reads; codes seen (bit k = code k): c0 %02x, c1 %02x, c2 %02x; chanspec %04x\n",
		   nz86[0], nz86[1], nz86[2], n, seen86[0], seen86[1],
		   seen86[2], ac->chanspec);
	kfree(r);
	return 0;
}

static int ac_radio04e_open(struct inode *inode, struct file *file)
{
	return single_open_size(file, ac_radio04e_show, inode->i_private,
				8192);
}

static const struct file_operations ac_radio04e_fops = {
	.owner = THIS_MODULE,
	.open = ac_radio04e_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

void brcms_ac_tssi_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	if (IS_ERR_OR_NULL(dir))
		return;
	debugfs_create_file("tssi", 0444, dir, ac, &ac_tssi_fops);
	debugfs_create_file("radio04e", 0400, dir, ac, &ac_radio04e_fops);
	brcms_ac_clm_debugfs(ac, dir);		/* J8 pass 3, clean-room spec 31 */
	brcms_ac_pt_debugfs(ac, dir);		/* J8 pass 3c, clean-room spec 32 §6 */
}
