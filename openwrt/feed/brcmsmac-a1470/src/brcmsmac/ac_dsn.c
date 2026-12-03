// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: adaptive desense and detector of an adjacent
 * interferer in reception. Plain part: ac_dsnx.c.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 42: §1 (registers, shared memory,
 *    state), §2.1 (moments), §3.1 (a mode), §3.2 to §3.6 (the two tasks,
 *    the tune, the application of a desense), §6 (assertions R1 to R5);
 *  - clean-room spec 42b (levels, senses, A1 to A5);
 *  - clean-room spec 12 §3.2, §3.4, §3.6, §3.7 (state at
 *    rest, which a closed setting gives back).
 *
 * Four settings, 0644, read at each turn of the watchdog, all 0 by default
 * (nothing changes then: no record, no register written, no MAC suspended):
 *  - ac_rx_desense_log: measure only. Every second the counters of §1.3 and
 *    what the original driver would make of them (a "shadow" record that is
 *    never applied), in 5 GHz; a J9-P25 line at each statistics period with
 *    the registers of the detector read back (MAC suspended for the reads,
 *    nothing written to the PHY); 2 = a J9-P25-S line every second too.
 *  - ac_rx_desense: the adaptive desense of §3.5 and §3.6, capped by the
 *    RSSI of the weakest associated peer, applied again at each tune on the
 *    service channel (§3.4); 5 GHz only (§3.6 gives 5 GHz only; the OFDM
 *    sample of 2.4 GHz is not given: INCONNU, closed there).
 *  - ac_rx_desense_fixed: r, the drop of the initial gain in dB, 1 to 12,
 *    forced instead of the result of §3.5: the OFDM desense D = r + 1 is
 *    written (§3.6 step 2: r = D - 1, u = v = 0, the carrier sense
 *    thresholds stay at 0x36 or the floor); 5 GHz only.
 *  - ac_rx_mitig: the detector of an adjacent interferer and the LNA limits
 *    (§3.1 bits 1 and 2, §3.3, 42b). With ac_rx_desense too, mode 7 of the
 *    original driver.
 *
 * Closing a setting gives back the state of the tune exactly: the fields of
 * the registers §3.1 writes are put back from a copy taken before the first
 * arming, the limits and gains are set again with steps 0, and a desense 0
 * puts back the words of the tune (brcms_ac_dsn_put). Every open and close
 * logs the registers touched, before and after.
 *
 * Implementation choices, where the specifications leave it open:
 *  - no associated peer with an RSSI: no cap by the RSSI (48 only);
 *  - RSSI of a peer: that of its data frames, smoothed by 1/8;
 *  - mac80211 tunes back to the service channel before it ends its scan:
 *    that tune has no record; the record of the channel is taken again at
 *    the next turn (one second later at most), with the full setting of the
 *    gains if its LNA steps are not 0, the desense and the arming;
 *  - at a tune on the service channel with ac_rx_mitig, §3.1 is written
 *    again, then the energy threshold of the current level (§3.3 step 5),
 *    so that a tune does not leave 1 000 behind a level 2 or 3.
 */

#include <linux/debugfs.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/etherdevice.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define rd(ac, a)		brcms_ac_phy_read(ac, a)
#define wr(ac, a, v)		brcms_ac_phy_write(ac, a, v)
#define mod(ac, a, m, v)	brcms_ac_phy_mod(ac, a, m, v)
#define P(c, r)			((r) + AC_PHY_CHAIN(c))
#define RF(c, r)		((r) + AC_RADIO_CHAIN(c))

static uint ac_rx_desense_log;
module_param(ac_rx_desense_log, uint, 0644);
MODULE_PARM_DESC(ac_rx_desense_log,
		 "AC cores: measure of the desense (clean-room spec 42 §3.5) without writing: 1 = a J9-P25 line per statistics period with the detector registers, 2 = also a line every second (default 0)");

static bool ac_rx_desense;
module_param(ac_rx_desense, bool, 0644);
MODULE_PARM_DESC(ac_rx_desense,
		 "AC cores: adaptive desense of the receiver (clean-room spec 42 §3.5, §3.6), 5 GHz, capped by the weakest peer (default 0)");

static uint ac_rx_desense_fixed;
module_param(ac_rx_desense_fixed, uint, 0644);
MODULE_PARM_DESC(ac_rx_desense_fixed,
		 "AC cores: desense forced, initial gain lowered by 1 to 12 dB (OFDM desense D = value + 1, clean-room spec 42 §3.6), 5 GHz; 0 = none (default)");

static bool ac_rx_mitig;
module_param(ac_rx_mitig, bool, 0644);
MODULE_PARM_DESC(ac_rx_mitig,
		 "AC cores: detector of an adjacent interferer and LNA limits (clean-room spec 42 §3.1, §3.3, 42b) (default 0)");

/* §3.1: 1 250 units per ms, 300 ms */
#define AC_DSN_WINDOW		(1250u * 300u)

static bool ac_dsn_active(struct brcms_ac *ac, int c)
{
	return c < ac->nchains && (ac->rxchain & BIT(c));
}

static u8 ac_dsn_wk(u16 cs)
{
	return clamp_t(int, brcms_ac_cs_bw(cs) - AC_BW_20, 0, 2);
}

static u16 ac_dsn_key(u16 cs)
{
	return ac_dsnx_key(AC_CS_CHAN(cs), ac_dsn_wk(cs));
}

/* The OFDM desense wanted on the channel of the record (5 GHz only) */
static u8 ac_dsn_want(struct brcms_ac *ac, u16 cs)
{
	struct brcms_ac_dsn *d = &ac->dsn;

	if (!d->card || !AC_CS_IS_5G(cs))
		return 0;
	if (d->p_fixed)
		return d->p_fixed;
	return d->p_adapt ? d->card->ofdm.val : 0;
}

static void ac_dsn_lims(struct brcms_ac *ac, u8 *l)
{
	struct brcms_ac_dsn *d = &ac->dsn;

	l[0] = l[1] = 0;
	if (d->card && d->p_mitig) {
		l[0] = d->card->lim1;
		l[1] = d->card->lim2;
	}
}

/* ---------------------------------------------------------------------- */
/* Registers of §3.1                                                       */
/* ---------------------------------------------------------------------- */

struct ac_dsn_regs {
	u16 phy[AC_NCHAIN][3];		/* 0x721, 0x728, 0x729 */
	u16 rf[AC_NCHAIN][3];		/* radio 0x045, 0x049, 0x033 */
	u16 blk[10];			/* 0x550..0x559 */
};

static const u16 ac_dsn_phy_regs[3] = { 0x721, 0x728, 0x729 };
static const u16 ac_dsn_rf_regs[3] = { 0x045, 0x049, 0x033 };

static void ac_dsn_regs_read(struct brcms_ac *ac, struct ac_dsn_regs *r)
{
	int c, i;

	memset(r, 0, sizeof(*r));
	for (c = 0; c < ac->nchains; c++)
		for (i = 0; i < 3; i++)
			r->phy[c][i] = rd(ac, P(c, ac_dsn_phy_regs[i]));
	brcms_ac_radio_lock(ac);
	for (c = 0; c < ac->nchains; c++)
		for (i = 0; i < 3; i++)
			r->rf[c][i] = brcms_ac_radio_read(ac, RF(c, ac_dsn_rf_regs[i]));
	brcms_ac_radio_unlock(ac);
	for (i = 0; i < 10; i++)
		r->blk[i] = rd(ac, 0x550 + i);
}

static void ac_dsn_regs_log(struct brcms_ac *ac, const char *what,
			    const struct ac_dsn_regs *r)
{
	ac_info(ac, "J9-P25-R: %s: 0x721/0x728/0x729 %04x %04x %04x | %04x %04x %04x | %04x %04x %04x; radio 0x045/0x049/0x033 %04x %04x %04x | %04x %04x %04x | %04x %04x %04x; 0x550..0x559 %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x\n",
		what, r->phy[0][0], r->phy[0][1], r->phy[0][2], r->phy[1][0],
		r->phy[1][1], r->phy[1][2], r->phy[2][0], r->phy[2][1],
		r->phy[2][2], r->rf[0][0], r->rf[0][1], r->rf[0][2], r->rf[1][0],
		r->rf[1][1], r->rf[1][2], r->rf[2][0], r->rf[2][1], r->rf[2][2],
		r->blk[0], r->blk[1], r->blk[2], r->blk[3], r->blk[4], r->blk[5],
		r->blk[6], r->blk[7], r->blk[8], r->blk[9]);
}

/* What the gains and thresholds look like, for the logs of a change */
struct ac_dsn_gains {
	u16 mf, crs[8], ig[AC_NCHAIN][2], t7[AC_NCHAIN];
	int db[AC_NCHAIN];
	u8 lim[13];
};

static void ac_dsn_gains_read(struct brcms_ac *ac, struct ac_dsn_gains *g)
{
	int c, i;

	memset(g, 0, sizeof(*g));
	g->mf = rd(ac, 0x304);
	for (i = 0; i < 8; i++)
		g->crs[i] = rd(ac, brcms_ac_crs_regs[i]);
	for (c = 0; c < ac->nchains; c++) {
		g->ig[c][0] = rd(ac, 0x6dc + AC_PHY_CHAIN(c));
		g->ig[c][1] = rd(ac, 0x6dd + AC_PHY_CHAIN(c));
		g->t7[c] = brcms_ac_tbl_read16(ac, ACPHY_TBL_RFSEQ, 0xf9 + c);
		g->db[c] = brcms_ac_initgain_db(ac, c);
	}
	brcms_ac_lna_limits_read(ac, g->lim);
}

static void ac_dsn_gains_log(struct brcms_ac *ac, const char *what,
			     const struct ac_dsn_gains *g)
{
	ac_info(ac, "J9-P25-G: %s: 0x304 %04x (0x307 0x30a 0x30d follow); 0x324.. %04x %04x %04x %04x %04x %04x %04x %04x; initial gain 0x6dc/0x6dd %04x %04x %04x %04x %04x %04x = %d %d %d dB, table 7 %04x %04x %04x; limits LNA1 %*ph LNA2 %*ph\n",
		what, g->mf, g->crs[0], g->crs[1], g->crs[2], g->crs[3],
		g->crs[4], g->crs[5], g->crs[6], g->crs[7], g->ig[0][0],
		g->ig[0][1], g->ig[1][0], g->ig[1][1], g->ig[2][0], g->ig[2][1],
		g->db[0], g->db[1], g->db[2], g->t7[0], g->t7[1], g->t7[2], 6,
		g->lim, 7, g->lim + 6);
}

/* §3.1 bits 1 and 2, MAC suspended by the caller */
static void ac_dsn_arm_regs(struct brcms_ac *ac)
{
	int c;

	for (c = 0; c < ac->nchains; c++) {				/* 2 */
		mod(ac, P(c, 0x728), 0x3800, 1 << 11);
		mod(ac, P(c, 0x721), BIT(14), BIT(14));
	}
	brcms_ac_radio_lock(ac);
	for (c = 0; c < ac->nchains; c++) {
		brcms_ac_radio_mod(ac, RF(c, 0x045), BIT(7), BIT(7));
		brcms_ac_radio_mod(ac, RF(c, 0x049), 0xffc0, 0);
	}
	brcms_ac_radio_unlock(ac);
	mod(ac, 0x550, 0x0ffd, 0x0001 | 0x0004 | 0x0008 | 0xf << 4 | 0xf << 8);
	mod(ac, 0x551, 0x00ff, 0xf | 0xf << 4);
	wr(ac, 0x552, 1);
	wr(ac, 0x553, 1);
	wr(ac, 0x554, 1000);
	wr(ac, 0x555, 1000);
	wr(ac, 0x556, 500);
	wr(ac, 0x557, 500);
	wr(ac, 0x558, AC_DSN_WINDOW & 0xfffe);
	wr(ac, 0x559, AC_DSN_WINDOW >> 16);
	for (c = 0; c < ac->nchains; c++) {				/* 3 */
		mod(ac, P(c, 0x729), BIT(12), BIT(12));
		mod(ac, P(c, 0x721), BIT(12), BIT(12));
	}
	brcms_ac_radio_lock(ac);
	for (c = 0; c < ac->nchains; c++)
		brcms_ac_radio_mod(ac, RF(c, 0x033), 0xf000, 4 << 12);
	brcms_ac_radio_unlock(ac);
}

/* The fields §3.1 writes, back from the copy; MAC suspended by the caller */
static void ac_dsn_unarm_regs(struct brcms_ac *ac)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	int c, i;

	for (c = 0; c < ac->nchains; c++) {
		mod(ac, P(c, 0x728), 0x3800, d->snap_phy[c][1]);
		mod(ac, P(c, 0x721), BIT(14) | BIT(12), d->snap_phy[c][0]);
		mod(ac, P(c, 0x729), BIT(12), d->snap_phy[c][2]);
	}
	brcms_ac_radio_lock(ac);
	for (c = 0; c < ac->nchains; c++) {
		brcms_ac_radio_mod(ac, RF(c, 0x045), BIT(7), d->snap_rf[c][0]);
		brcms_ac_radio_mod(ac, RF(c, 0x049), 0xffc0, d->snap_rf[c][1]);
		brcms_ac_radio_mod(ac, RF(c, 0x033), 0xf000, d->snap_rf[c][2]);
	}
	brcms_ac_radio_unlock(ac);
	for (i = 0; i < 10; i++)
		wr(ac, 0x550 + i, d->snap_blk[i]);
}

/* Energy threshold of the current level of the record (§3.3 step 5) */
static void ac_dsn_energy(struct brcms_ac *ac, u16 cs)
{
	struct ac_dsnx_card *k = ac->dsn.card;
	u16 e;

	if (!k || !k->cur)
		return;
	e = ac_dsnx_levels[AC_CS_IS_5G(cs) ? 1 : 0][min_t(u8, k->cur, 3)].energy;
	wr(ac, 0x554, e);
	wr(ac, 0x555, e);
}

static void ac_dsn_mitig_clear_all(struct brcms_ac *ac)
{
	int i;

	for (i = 0; i < AC_DSNX_NCARD; i++)
		ac_dsnx_mitig_clear(&ac->dsn.t.card[i]);
}

/* Floor of the noise (clean-room spec 12 §3.6 step 3) and chain 0 threshold in service */
static void ac_dsn_crs(struct brcms_ac *ac, u8 *floor, u8 *thr0)
{
	*floor = ac->crs.floor;
	*thr0 = ac->crs.thr0;
}

/* §3.6, MAC suspended by the caller; with step 3 when check_lims */
static void ac_dsn_apply(struct brcms_ac *ac, u16 cs, u8 D, bool check_lims)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	u8 l[2], floor, thr0;

	ac_dsn_lims(ac, l);
	if (check_lims && (l[0] != d->lim_hw[0] || l[1] != d->lim_hw[1] ||
			   l[0] != d->lim_tbl[0] || l[1] != d->lim_tbl[1])) {
		d->lim_hw[0] = d->lim_tbl[0] = l[0];			/* 3 */
		d->lim_hw[1] = d->lim_tbl[1] = l[1];
		brcms_ac_rxgain_redo(ac, cs);
		d->redos++;
	}
	ac_dsn_crs(ac, &floor, &thr0);
	brcms_ac_dsn_put(ac, cs, D, floor, thr0);
	d->D = D;
	d->puts++;
}

/* ---------------------------------------------------------------------- */
/* Tune (§3.4)                                                             */
/* ---------------------------------------------------------------------- */

void brcms_ac_dsn_start(struct brcms_ac *ac)
{
	struct brcms_ac_dsn *d = &ac->dsn;

	memset(d, 0, sizeof(*d));
	ac_dsnx_reset(&d->t);
	WRITE_ONCE(ac->dsn_rssi_on, false);
}

void brcms_ac_dsn_tune_pre(struct brcms_ac *ac, u16 cs)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	u8 l[2];

	d->card = NULL;
	d->card_cs = 0;
	if (d->any && !ac->scanning) {	/* a scan channel has no record */
		d->card = ac_dsnx_card_get(&d->t, ac_dsn_key(cs), true);
		d->card_cs = cs;
	}
	ac_dsn_lims(ac, l);
	d->lim_hw[0] = d->lim_tbl[0] = l[0];
	d->lim_hw[1] = d->lim_tbl[1] = l[1];
	d->mc_ok = false;
}

void brcms_ac_dsn_tune_post(struct brcms_ac *ac, u16 cs)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	u8 D;

	d->D = 0;		/* the tune wrote the state at rest (clean-room spec 12 §3.7) */
	if (!d->armed && !d->card)
		return;
	brcms_ac_mac_suspend(ac);
	if (d->armed) {
		ac_dsn_arm_regs(ac);
		ac_dsn_energy(ac, cs);
	}
	D = ac_dsn_want(ac, cs);
	if (D)
		ac_dsn_apply(ac, cs, D, false);
	brcms_ac_mac_enable(ac);
}

/* ---------------------------------------------------------------------- */
/* Opening and closing of the settings                                     */
/* ---------------------------------------------------------------------- */

static void ac_dsn_mitig_open(struct brcms_ac *ac)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	struct ac_dsn_regs before, after;
	int c, i;

	if (!brcms_ac_mac_suspend(ac)) {
		brcms_ac_mac_enable(ac);
		d->susp_fail++;
		return;		/* tried again at the next turn */
	}
	ac_dsn_regs_read(ac, &before);
	if (!d->snap_ok) {
		for (c = 0; c < AC_NCHAIN; c++)
			for (i = 0; i < 3; i++) {
				d->snap_phy[c][i] = before.phy[c][i];
				d->snap_rf[c][i] = before.rf[c][i];
			}
		memcpy(d->snap_blk, before.blk, sizeof(d->snap_blk));
		d->snap_ok = true;
	}
	ac_dsn_mitig_clear_all(ac);
	ac_dsn_arm_regs(ac);
	ac_dsn_regs_read(ac, &after);
	brcms_ac_mac_enable(ac);
	d->armed = true;
	d->p_mitig = true;
	ac_info(ac, "J9-P25: detector of an adjacent interferer ARMED (ac_rx_mitig=1, clean-room spec 42 §3.1 bits 1 and 2), chanspec %04x; first decision in %u s\n",
		ac->chanspec, AC_DSNX_WAIT);
	ac_dsn_regs_log(ac, "before arming", &before);
	ac_dsn_regs_log(ac, "after arming", &after);
}

static void ac_dsn_mitig_close(struct brcms_ac *ac)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	struct ac_dsn_regs before, after;
	struct ac_dsn_gains gb, ga;
	u16 cs = ac->chanspec;
	u8 D = d->D;

	if (!brcms_ac_mac_suspend(ac)) {
		brcms_ac_mac_enable(ac);
		d->susp_fail++;
		return;
	}
	ac_dsn_regs_read(ac, &before);
	ac_dsn_gains_read(ac, &gb);
	if (d->armed && d->snap_ok)
		ac_dsn_unarm_regs(ac);
	d->armed = false;
	d->p_mitig = false;
	ac_dsn_mitig_clear_all(ac);
	d->lim_hw[0] = d->lim_hw[1] = d->lim_tbl[0] = d->lim_tbl[1] = 0;
	/* limits and gains of the tune with steps 0, then the desense again */
	brcms_ac_rxgain_redo(ac, cs);
	d->redos++;
	ac_dsn_apply(ac, cs, D, false);
	ac_dsn_regs_read(ac, &after);
	ac_dsn_gains_read(ac, &ga);
	brcms_ac_mac_enable(ac);
	ac_info(ac, "J9-P25: detector of an adjacent interferer CLOSED (ac_rx_mitig=0): fields of §3.1 put back from the copy taken before the first arming, limits and gains of the tune set again (desense %u dB kept)\n",
		D);
	ac_dsn_regs_log(ac, "before closing", &before);
	ac_dsn_regs_log(ac, "after closing", &after);
	ac_dsn_gains_log(ac, "before closing", &gb);
	ac_dsn_gains_log(ac, "after closing", &ga);
}

static void ac_dsn_adapt_clear(struct brcms_ac *ac)
{
	int i;

	for (i = 0; i < AC_DSNX_NCARD; i++) {
		ac_dsnx_srch_clear(&ac->dsn.t.card[i].ofdm);
		ac->dsn.t.card[i].ofdm.wait = AC_DSNX_WAIT;
	}
}

/* A new desense written, logged before and after */
static void ac_dsn_change(struct brcms_ac *ac, u8 D, const char *why)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	struct ac_dsn_gains gb, ga;
	struct ac_dsnx_derived x;
	u16 cs = ac->chanspec;
	u8 prev = d->D, floor, thr0;
	bool log = ac_rx_desense_log || d->p_fixed || d->applied < 20;

	if (!brcms_ac_mac_suspend(ac)) {
		brcms_ac_mac_enable(ac);
		d->susp_fail++;
		return;
	}
	if (log)
		ac_dsn_gains_read(ac, &gb);
	ac_dsn_apply(ac, cs, D, true);
	if (log)
		ac_dsn_gains_read(ac, &ga);
	brcms_ac_mac_enable(ac);
	d->applied++;
	if (!log)
		return;
	ac_dsnx_derive(D, &x);
	ac_dsn_crs(ac, &floor, &thr0);
	ac_info(ac, "J9-P25-D: %s: OFDM desense %u -> %u dB on chanspec %04x: r %u (initial gain target %u dB), u %u, v %u; carrier sense low byte of chain 0 %02x (floor %02x, %s), high bytes %02x; 0x304 %04x\n",
		why, prev, D, cs, x.r, x.ig_target, x.u, x.v,
		D ? brcms_ac_dsn_crs_lo(D, floor) : thr0, floor,
		D ? "0x36 + 11 u / 4 or the floor" : "threshold of the tune",
		x.crs_hi, x.mf);
	ac_dsn_gains_log(ac, "before", &gb);
	ac_dsn_gains_log(ac, "after", &ga);
}

/* ---------------------------------------------------------------------- */
/* RSSI of the peers (§3.5 step 5)                                         */
/* ---------------------------------------------------------------------- */

void brcms_ac_dsn_rx(struct brcms_ac *ac, const u8 *fr, unsigned int flen,
		     s8 rssi)
{
	u8 map = READ_ONCE(ac->rxst_map);
	unsigned int i;

	if ((fr[0] & 0x0c) != 0x08 || !map || !rssi)	/* data frames only */
		return;
	smp_rmb();
	for (i = 0; i < 8; i++) {
		s16 a, v = rssi * 16;
		u8 n;

		if (!(map & BIT(i)) || memcmp(ac->rxst_sta[i], fr + 10, ETH_ALEN))
			continue;
		n = READ_ONCE(ac->rxst_rssi_n[i]);
		a = n ? ac->rxst_rssi16[i] : v;
		a += (v - a) / 8;
		WRITE_ONCE(ac->rxst_rssi16[i], a);
		WRITE_ONCE(ac->rxst_rssi_n[i], n < 255 ? n + 1 : n);
		return;
	}
}

static void ac_dsn_rssi(struct brcms_ac *ac)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	u8 map = READ_ONCE(ac->rxst_map);
	int i, v, m = 127, n = 0;

	for (i = 0; i < 8; i++) {
		if (!(map & BIT(i)) || !READ_ONCE(ac->rxst_rssi_n[i]))
			continue;
		v = DIV_ROUND_CLOSEST((int)READ_ONCE(ac->rxst_rssi16[i]), 16);
		if (v < m)
			m = v;
		n++;
	}
	d->n_peers = n;
	d->rssi_known = n > 0;
	d->rssi_min = n ? m : 0;
}

static int ac_dsn_cap(struct brcms_ac *ac)
{
	struct brcms_ac_dsn *d = &ac->dsn;

	if (!d->rssi_known)
		return -1;
	return max(d->rssi_min + AC_DSNX_RSSI_MARGIN, 0);
}

/* ---------------------------------------------------------------------- */
/* Task of the mitigation (§3.3)                                           */
/* ---------------------------------------------------------------------- */

static void ac_dsn_mitig(struct brcms_ac *ac)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	struct ac_dsnx_card *k = d->card;
	struct ac_dsnx_mitig_in in = { };
	struct ac_dsnx_mitig_out o;
	u32 s[4] = { 0 };
	u16 cs = ac->chanspec;
	int c, n = 0;

	if (!ac_dsnx_mitig_due(k))					/* 1 */
		return;
	if (!brcms_ac_mac_suspend(ac)) {
		brcms_ac_mac_enable(ac);
		d->susp_fail++;
		return;
	}
	in.det = in.cmp = true;
	in.band5 = AC_CS_IS_5G(cs);
	in.wk = ac_dsn_wk(cs);
	for (c = 0; c < AC_NCHAIN; c++) {				/* 2 */
		if (!ac_dsn_active(ac, c))
			continue;
		s[0] += rd(ac, P(c, 0x7ab));
		s[1] += rd(ac, P(c, 0x7af));
		s[2] += rd(ac, P(c, 0x7b1));
		s[3] += rd(ac, P(c, 0x7b3));
		n++;
	}
	if (n) {
		in.t1 = s[0] / n;
		in.p1 = s[1] / n;
		in.t2 = s[2] / n;
		in.p2 = s[3] / n;
	}
	in.nb = rd(ac, 0x523);						/* 3 */
	in.wb0 = rd(ac, 0x529);
	in.wb1 = rd(ac, 0x528);
	in.wb2 = rd(ac, 0x527);
	ac_dsnx_mitig_decide(k, &in, &o);				/* 4 */
	if (o.cur_chg) {						/* 5 */
		wr(ac, 0x554, o.energy);
		wr(ac, 0x555, o.energy);
	}
	if (o.app_chg) {						/* 6 */
		d->lim_hw[0] = o.lim1;
		d->lim_hw[1] = o.lim2;
		brcms_ac_lna_limits(ac, o.lim1, o.lim2);
	}
	brcms_ac_mac_enable(ac);					/* 7 */
	d->det_seen += o.det_seen;
	d->cmp_seen += o.cmp_seen;
	d->cur_chg += o.cur_chg;
	d->app_chg += o.app_chg;
	if ((o.cur_chg || o.app_chg) && (ac_rx_desense_log || d->cur_chg + d->app_chg <= 20))
		ac_info(ac, "J9-P25-M: chanspec %04x: %s%s; detector means 0x7ab %u 0x7af %u 0x7b1 %u 0x7b3 %u, clips 0x523 %u 0x529 %u 0x528 %u 0x527 %u (after >> %u); level %u -> %u (0x554/0x555 %u), applied %u -> %u (LNA steps %u %u)\n",
			cs, o.det_seen ? "seen by the detector" : "not seen by the detector",
			o.cmp_seen ? ", seen by the wide/narrow comparison" : "",
			in.t1, in.p1, in.t2, in.p2, o.nb, o.wb0, o.wb1, o.wb2,
			in.wk, o.cur_before, k->cur, o.cur_chg ? o.energy : 0,
			o.app_before, k->app, k->lim1, k->lim2);
}

/* ---------------------------------------------------------------------- */
/* Turn of the watchdog                                                    */
/* ---------------------------------------------------------------------- */

void brcms_ac_dsn_scan(struct brcms_ac *ac)
{
	ac->dsn.mc_ok = false;
	if (ac->dsn.any)
		ac->dsn.scans++;
}

static bool ac_dsn_counters(struct brcms_ac *ac)
{
	static const u16 off[3] = { 0x10e, 0x10c, 0x158 };	/* §1.3 */
	struct brcms_ac_dsn *d = &ac->dsn;
	bool ok = d->mc_ok;
	int i;

	for (i = 0; i < 3; i++) {
		u16 r = brcms_ac_read_shm(ac, off[i]);
		s16 diff = (s16)(r - d->mc_prev[i]);

		d->last[i] = ok && diff > 0 ? diff : 0;	/* negative: ignored */
		d->mc_prev[i] = r;
	}
	d->mc_ok = true;
	return ok;
}

/* The record of the service channel, taken after a scan (§3.4, late) */
static void ac_dsn_late_card(struct brcms_ac *ac)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	u16 cs = ac->chanspec;
	u8 D;

	d->card = ac_dsnx_card_get(&d->t, ac_dsn_key(cs), true);
	d->card_cs = cs;
	D = ac_dsn_want(ac, cs);
	if (!d->armed && !D && !d->card->lim1 && !d->card->lim2)
		return;
	if (!brcms_ac_mac_suspend(ac)) {
		brcms_ac_mac_enable(ac);
		d->susp_fail++;
		return;
	}
	if (d->armed) {
		ac_dsn_arm_regs(ac);
		ac_dsn_energy(ac, cs);
	}
	ac_dsn_apply(ac, cs, D, true);
	brcms_ac_mac_enable(ac);
	if (ac_rx_desense_log)
		ac_info(ac, "J9-P25: record of chanspec %04x taken again after the scan: desense %u dB, LNA steps %u %u%s\n",
			cs, D, d->lim_hw[0], d->lim_hw[1],
			d->armed ? ", detector armed again" : "");
}

void brcms_ac_dsn_turn(struct brcms_ac *ac)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	bool adapt = ac_rx_desense, mitig = ac_rx_mitig, b5, sample_ok;
	u8 fixed = min_t(uint, ac_rx_desense_fixed, AC_DSNX_IG_DROP_MAX), want;
	bool any = adapt || mitig || fixed || ac_rx_desense_log;
	struct ac_dsnx_step st, sh;
	u16 cs = ac->chanspec;
	u32 sample;
	int cap;

	WRITE_ONCE(ac->dsn_rssi_on, any);
	if (!any && !d->any && !d->armed && !d->D)
		return;
	b5 = AC_CS_IS_5G(cs);
	if (fixed && !b5) {
		if (!d->logged_2g)
			ac_info(ac, "J9-P25: ac_rx_desense_fixed=%u not applied in 2.4 GHz (clean-room spec 42 §3.6 gives 5 GHz only)\n",
				fixed);
		d->logged_2g = true;
		d->refused_2g++;
	}
	d->any = any;

	/* the settings */
	if (mitig && !d->p_mitig)
		ac_dsn_mitig_open(ac);
	else if (!mitig && (d->p_mitig || d->armed))
		ac_dsn_mitig_close(ac);
	if (!adapt && d->p_adapt)
		ac_dsn_adapt_clear(ac);
	d->p_adapt = adapt;
	d->p_fixed = b5 && fixed ? fixed + 1 : 0;	/* D = r + 1 */
	if (any && !d->card)
		ac_dsn_late_card(ac);
	if (!any && d->card) {
		d->card = NULL;		/* the records are dropped once all is off */
		ac_dsnx_reset(&d->t);
	}

	/* §1.3 and §3.5 */
	sample_ok = ac_dsn_counters(ac);
	ac_dsn_rssi(ac);
	cap = ac_dsn_cap(ac);
	sample = d->last[0] + 2 * d->last[1];
	memset(&st, 0, sizeof(st));
	memset(&sh, 0, sizeof(sh));
	if (d->shadow_cs != cs) {
		ac_dsnx_card_clear(&d->shadow, 1);
		d->shadow_cs = cs;
	}
	if (sample_ok && any) {
		d->secs++;
		d->sum[0] += d->last[0];
		d->sum[1] += d->last[1];
		d->sum[2] += d->last[2];
		if (sample > d->max_sample)
			d->max_sample = sample;
		if (b5) {
			d->sh_chg += ac_dsnx_desense_step(&d->shadow.ofdm, sample,
							  cap, &sh);
			if (sh.indicator > d->max_ind)
				d->max_ind = sh.indicator;
			if (sh.indicator > AC_DSNX_OFDM_HI)
				d->above++;
			if (d->shadow.ofdm.val > d->sh_max)
				d->sh_max = d->shadow.ofdm.val;
			if (adapt && !d->p_fixed && d->card)
				ac_dsnx_desense_step(&d->card->ofdm, sample, cap,
						     &st);
		}
	}
	want = ac_dsn_want(ac, cs);
	if (want != d->D) {
		ac_dsn_change(ac, want, d->p_fixed ? "fixed (ac_rx_desense_fixed)" :
			      adapt && want ? "adaptive (ac_rx_desense)" :
			      "closed or back to 0");
	} else if (d->D && (ac->rxchain & BIT(0)) &&
		   (rd(ac, brcms_ac_crs_regs[0]) & 0xff) !=
		   brcms_ac_dsn_crs_lo(d->D, ac->crs.floor)) {
		/* clean-room spec 33 wrote the low bytes of chain 0 meanwhile */
		if (brcms_ac_mac_suspend(ac))
			ac_dsn_apply(ac, cs, d->D, true);
		brcms_ac_mac_enable(ac);
		d->crs_fix++;
	}

	/* §3.3 */
	if (d->armed && d->card)
		ac_dsn_mitig(ac);

	if (ac_rx_desense_log >= 2 && sample_ok)
		ac_info(ac, "J9-P25-S: chanspec %04x: rxcrsglitch +%u rxbadplcp +%u bphy_rxcrsglitch +%u: sample %u, indicator %u; shadow %u dB%s; record %u dB, written %u dB; weakest peer %d dBm (%u peers, cap %d); level %u applied %u, LNA steps %u %u\n",
			cs, d->last[0], d->last[1], d->last[2], sample,
			b5 ? sh.indicator : 0, d->shadow.ofdm.val,
			b5 ? "" : " (2.4 GHz: not computed)",
			d->card ? d->card->ofdm.val : 0, d->D, d->rssi_min,
			d->n_peers, cap, d->card ? d->card->cur : 0,
			d->card ? d->card->app : 0, d->lim_hw[0], d->lim_hw[1]);
}

/* At each statistics line (ac_stats_s), from ac_stats_log */
void brcms_ac_dsn_stats(struct brcms_ac *ac)
{
	struct brcms_ac_dsn *d = &ac->dsn;
	u16 t[AC_NCHAIN][4] = { }, cl[4], r550 = 0, r554 = 0, r555 = 0;
	u16 r728[AC_NCHAIN] = { }, mf = 0, crs = 0;
	int db[AC_NCHAIN] = { }, c;
	bool ok;

	if (!d->any || !ac->hw_up)
		return;
	ok = brcms_ac_mac_suspend(ac);
	if (ok) {
		for (c = 0; c < ac->nchains; c++) {
			t[c][0] = rd(ac, P(c, 0x7ab));
			t[c][1] = rd(ac, P(c, 0x7af));
			t[c][2] = rd(ac, P(c, 0x7b1));
			t[c][3] = rd(ac, P(c, 0x7b3));
			r728[c] = rd(ac, P(c, 0x728));
			db[c] = brcms_ac_initgain_db(ac, c);
		}
		cl[0] = rd(ac, 0x523);
		cl[1] = rd(ac, 0x527);
		cl[2] = rd(ac, 0x528);
		cl[3] = rd(ac, 0x529);
		r550 = rd(ac, 0x550);
		r554 = rd(ac, 0x554);
		r555 = rd(ac, 0x555);
		mf = rd(ac, 0x304);
		crs = rd(ac, brcms_ac_crs_regs[0]);
	} else {
		memset(cl, 0, sizeof(cl));
		d->susp_fail++;
	}
	brcms_ac_mac_enable(ac);
	ac_info(ac, "J9-P25: chanspec %04x, %u s: rxcrsglitch %u rxbadplcp %u bphy_rxcrsglitch %u; sample max %u, indicator max %u, %u s above 600 (R1); shadow %u dB now, max %u, %u changes%s; record %u dB, written %u dB (%s%s%s); weakest peer %d dBm (%u peers); mitigation %s level %u applied %u, LNA steps %u %u, seen %u/%u, changes %u/%u; scans %u, MAC not suspended %u, crs low byte put back %u\n",
		ac->chanspec, d->secs, d->sum[0], d->sum[1], d->sum[2],
		d->max_sample, d->max_ind, d->above, d->shadow.ofdm.val,
		d->sh_max, d->sh_chg,
		AC_CS_IS_5G(ac->chanspec) ? "" : " (2.4 GHz: not computed)",
		d->card ? d->card->ofdm.val : 0, d->D,
		d->p_fixed ? "fixed" : d->p_adapt ? "adaptive" : "not applied",
		ac_rx_desense_log ? ", log" : "", d->card ? "" : ", no record",
		d->rssi_min, d->n_peers, d->armed ? "ARMED" : "off",
		d->card ? d->card->cur : 0, d->card ? d->card->app : 0,
		d->lim_hw[0], d->lim_hw[1], d->det_seen, d->cmp_seen,
		d->cur_chg, d->app_chg, d->scans, d->susp_fail, d->crs_fix);
	if (ok)
		ac_info(ac, "J9-P25-R: read back (MAC suspended): 0x7ab/0x7af/0x7b1/0x7b3 %u %u %u %u | %u %u %u %u | %u %u %u %u; 0x523 %u 0x527 %u 0x528 %u 0x529 %u (bits 6:0); 0x550 %04x 0x554 %u 0x555 %u; 0x728 %04x %04x %04x; 0x304 %04x, 0x324 %04x; initial gain %d %d %d dB\n",
			t[0][0], t[0][1], t[0][2], t[0][3], t[1][0], t[1][1],
			t[1][2], t[1][3], t[2][0], t[2][1], t[2][2], t[2][3],
			cl[0] & 0x7f, cl[1] & 0x7f, cl[2] & 0x7f, cl[3] & 0x7f,
			r550, r554, r555, r728[0], r728[1], r728[2], mf, crs,
			db[0], db[1], db[2]);
	d->secs = d->sum[0] = d->sum[1] = d->sum[2] = 0;
	d->max_sample = d->max_ind = d->above = d->sh_max = d->sh_chg = 0;
	d->det_seen = d->cmp_seen = d->cur_chg = d->app_chg = 0;
}

/* ---------------------------------------------------------------------- */
/* debugfs: /sys/kernel/debug/ieee80211/phyN/a1470/desense                 */
/* ---------------------------------------------------------------------- */

static int ac_dsn_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	struct brcms_ac_dsn *d = &ac->dsn;
	int i;

	mutex_lock(&ac->mtx);
	seq_printf(s, "settings seen: desense %s, fixed D %u dB, mitigation %s, log %u; chanspec %04x\n",
		   d->p_adapt ? "adaptive" : "off", d->p_fixed,
		   d->armed ? "ARMED" : "off", ac_rx_desense_log, ac->chanspec);
	seq_printf(s, "in service: desense %u dB, LNA steps (limit tables) %u %u, (gain tables) %u %u; weakest peer %d dBm (%u peers); copy before arming %s\n",
		   d->D, d->lim_hw[0], d->lim_hw[1], d->lim_tbl[0], d->lim_tbl[1],
		   d->rssi_min, d->n_peers, d->snap_ok ? "taken" : "none");
	seq_printf(s, "shadow (measure only): %u dB, bounds %u %u, history %u %u %u %u\n",
		   d->shadow.ofdm.val, d->shadow.ofdm.lo, d->shadow.ofdm.hi,
		   d->shadow.ofdm.hist[0], d->shadow.ofdm.hist[1],
		   d->shadow.ofdm.hist[2], d->shadow.ofdm.hist[3]);
	for (i = 0; i < AC_DSNX_NCARD; i++) {
		struct ac_dsnx_card *k = &d->t.card[i];

		if (!k->key)
			continue;
		seq_printf(s, "record %d%s: channel %u, width code %u: OFDM %u dB (bounds %u %u, waits %u/%u), level %u applied %u, LNA steps %u %u, hold %u\n",
			   i, k == d->card ? " (in service)" : "", k->key & 0xff,
			   (k->key >> 8) - 1, k->ofdm.val, k->ofdm.lo, k->ofdm.hi,
			   k->ofdm.wait, k->mwait, k->cur, k->app, k->lim1,
			   k->lim2, k->hold);
	}
	seq_printf(s, "since the start: desenses written %u, settings of the gains again %u, records recycled %u, MAC not suspended %u, fixed refused in 2.4 GHz %u\n",
		   d->puts, d->redos, d->t.recycled, d->susp_fail, d->refused_2g);
	mutex_unlock(&ac->mtx);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_dsn);

void brcms_ac_dsn_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	if (IS_ERR_OR_NULL(dir))
		return;
	debugfs_create_file("desense", 0400, dir, ac, &ac_dsn_fops);
}
