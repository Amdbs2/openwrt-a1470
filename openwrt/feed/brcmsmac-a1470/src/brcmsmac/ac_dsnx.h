/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the adaptive desense and of the
 * detector of an adjacent interferer. No kernel call, so that
 * hosttest/desense.c builds ac_dsnx.c on the PC; the registers are read and
 * written by ac_dsn.c and ac_rxgain.c.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 42: §1.3 (counters), §1.4 (state of
 *    the driver, five channel records), §3.3 (task of the mitigation), §3.5
 *    (task of the adaptive desense), §3.6 step 2 (derived quantities), §4.2
 *    (constants);
 *  - clean-room spec 42b: §2.1 (sense of the
 *    comparisons), §2.2 (sense of the subtraction), §3 (levels, immediates
 *    of the attach code, no data object).
 *
 * Implementation readings, where the text leaves a choice:
 *  - clean-room spec 42 §3.5 step 4, "attendre d'abord un nombre de secondes": a count
 *    of the consecutive seconds that are not above the high threshold; the
 *    descent comes when it reaches 4, 8 or 12 (the number of the second that
 *    reaches it); a second above starts the count again. The samples go on
 *    meanwhile.
 *  - clean-room spec 42 §3.3 step 2, "à défaut": the second pair is used when its
 *    total reaches 200, else the first pair when its total reaches 200; one
 *    pair only is judged.
 *  - the wait of the record (§3.4: 2 s at its creation) is kept apart for
 *    the desense (§3.5 steps 1 and 6) and for the mitigation (§3.3 steps 1
 *    and 5); both start at 2 s.
 */
#ifndef BRCMSMAC_AC_DSNX_H
#define BRCMSMAC_AC_DSNX_H

#define AC_DSNX_NCARD		5	/* clean-room spec 42 §1.4 */
#define AC_DSNX_HIST		4
#define AC_DSNX_NLEVEL		4	/* 42b §3 */

/* §4.2 */
#define AC_DSNX_OFDM_LO		300
#define AC_DSNX_OFDM_HI		600
#define AC_DSNX_OFDM_MAX	48
#define AC_DSNX_RSSI_MARGIN	85
#define AC_DSNX_STEP		4
#define AC_DSNX_HOLD		8
#define AC_DSNX_WAIT		2
#define AC_DSNX_DET_TOTAL	200
#define AC_DSNX_IG_DROP_MAX	12
#define AC_DSNX_U_MAX		30
#define AC_DSNX_V_FROM		21
#define AC_DSNX_CRS_BASE	0x36

/* One level of the mitigation table (clean-room spec 42 §4.1, 42b §3) */
struct ac_dsnx_level {
	u16 energy;		/* threshold of energy, raw, 0x554 and 0x555 */
	u8 base1, base2;	/* highest gain index allowed to LNA1, LNA2 */
	u8 sel;			/* range selector of the wide band test */
	u8 wb, nb;		/* wide band and narrow band thresholds */
};

/* 42b §3: 0 = 2.4 GHz, 1 = 5 GHz */
extern const struct ac_dsnx_level ac_dsnx_levels[2][AC_DSNX_NLEVEL];

/* Search of one desense quantity (§3.5), OFDM only here */
struct ac_dsnx_srch {
	u16 hist[AC_DSNX_HIST];
	u8 hist_i;
	u8 val;			/* dB */
	u8 lo, hi;		/* bounds of the search */
	u8 down;		/* consecutive seconds not above the high threshold */
	u8 wait;		/* wait of the desense, s */
};

/* A channel record (§1.4); key 0 = free */
struct ac_dsnx_card {
	u16 key;
	u32 stamp;
	struct ac_dsnx_srch ofdm;
	u8 lim1, lim2;		/* gain steps taken from LNA1, LNA2 */
	u8 cur, app;		/* mitigation: current and applied level */
	u8 hold, mwait;		/* s */
};

struct ac_dsnx {
	struct ac_dsnx_card card[AC_DSNX_NCARD];
	u32 clock;
	u32 recycled;
};

/* Key of a service channel: number and width code (0, 1, 2) */
static inline u16 ac_dsnx_key(u8 chan, u8 wk)
{
	return (u16)(chan | (u16)(wk + 1) << 8);
}

void ac_dsnx_reset(struct ac_dsnx *t);
void ac_dsnx_card_clear(struct ac_dsnx_card *c, u16 key);
/* The record of key, created (the oldest recycled) when create */
struct ac_dsnx_card *ac_dsnx_card_get(struct ac_dsnx *t, u16 key, bool create);

/* §3.5 steps 2 and 3: indicator = mean of the two largest of four */
u32 ac_dsnx_indicator(const struct ac_dsnx_srch *s);

/* What one second of §3.5 did */
struct ac_dsnx_step {
	bool waited;		/* step 1: wait of the record */
	bool finished;		/* step 3: record null, indicator low */
	bool descent_wait;	/* step 4: not above, still waiting */
	bool capped;		/* step 5: the cap took the value down */
	u32 sample, indicator;
	u8 before, after, need;	/* need: seconds of the descent wait */
};

/*
 * One second of §3.5 for the OFDM quantity, in 5 GHz: sample = rxcrsglitch
 * + 2 x rxbadplcp of the second; cap = RSSI of the weakest peer + 85, or
 * -1 when no peer is known (only the cap of 48 then). Returns true when the
 * value changed (§3.5 step 6 done on the record: history refilled, wait 1).
 */
bool ac_dsnx_desense_step(struct ac_dsnx_srch *s, u32 sample, int cap,
			  struct ac_dsnx_step *o);
/* Back to a null quantity (closed) */
void ac_dsnx_srch_clear(struct ac_dsnx_srch *s);

/* §3.6 step 2 and steps 5, 6 */
struct ac_dsnx_derived {
	u8 d, r, u, v;
	u8 ig_target;		/* 69 - r */
	u8 crs_lo;		/* 0x36 + 11 u / 4, before the floor of the noise */
	u8 crs_hi;		/* 0x36 + 11 v / 4 */
	u16 mf;			/* 0x304..: 0x5F62 if D, else 0x4E51 */
};
void ac_dsnx_derive(unsigned int D, struct ac_dsnx_derived *o);

/* §3.3: inputs read by the caller, MAC suspended */
struct ac_dsnx_mitig_in {
	bool det, cmp;		/* bits 1 and 2 of the mode */
	u8 band5;		/* level table */
	u8 wk;			/* width code 0, 1, 2 */
	u16 t1, p1, t2, p2;	/* means over the chains: 0x7AB, 0x7AF, 0x7B1, 0x7B3 */
	u16 nb, wb0, wb1, wb2;	/* 0x523, 0x529, 0x528, 0x527, bits 6:0 */
};

struct ac_dsnx_mitig_out {
	bool det_seen, cmp_seen;
	bool cur_chg, app_chg;
	u8 cur_before, app_before;
	u16 energy;		/* when cur_chg and det: for 0x554 and 0x555 */
	u8 lim1, lim2;		/* when app_chg */
	u16 nb, wb0, wb1, wb2;	/* after the reduction by width */
};

/*
 * §3.3 step 1: true when the rest of the task runs this second (the caller
 * then suspends the MAC, reads, calls ac_dsnx_mitig_decide).
 */
bool ac_dsnx_mitig_due(struct ac_dsnx_card *c);
/* §3.3 steps 2 to 6, on the record; the caller writes what out says */
void ac_dsnx_mitig_decide(struct ac_dsnx_card *c,
			  const struct ac_dsnx_mitig_in *in,
			  struct ac_dsnx_mitig_out *o);
/* 42b §2.2: steps taken from the LNAs at an applied level */
void ac_dsnx_limits(u8 band5, u8 app, u8 *lim1, u8 *lim2);
/* Mitigation state of the record back to its creation (closed or armed) */
void ac_dsnx_mitig_clear(struct ac_dsnx_card *c);

#endif
