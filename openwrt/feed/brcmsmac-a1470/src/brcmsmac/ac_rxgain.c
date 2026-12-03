// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: receive side of the AC-PHY rev 1 in 20 MHz: gain
 * tables, initial and clip gains, clip detector thresholds, carrier sense
 * minimum, receive chains, gain error and RSSI of a frame.
 *
 * Specification: clean-room spec 12 of the a1470 project.
 * The data blocks of its §4 are read from the files that
 * a1470-fwcutter extracts on the board (spec etape-2 §4.1); the constants
 * of its §4.8 are interface facts of the spec.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define rd(ac, a)		brcms_ac_phy_read(ac, a)
#define wr(ac, a, v)		brcms_ac_phy_write(ac, a, v)
#define mod(ac, a, m, v)	brcms_ac_phy_mod(ac, a, m, v)
#define set(ac, a, b)		brcms_ac_phy_mod(ac, a, b, b)

#define CH(c)			AC_PHY_CHAIN(c)

/* PHY tables of clean-room spec 12 §2.2 */
#define AC_TBL_GAIN(c)		(0x44 + 0x20 * (c))
#define AC_TBL_GIDX(c)		(0x45 + 0x20 * (c))
#define AC_TBL_GLIMIT		0x0b
#define AC_T7_INITGAIN		0xf9	/* + chain */

/* Offsets of the stages in the gain and index tables (§2.2) */
static const u8 ac_stage_off[AC_NSTAGE] = { 0x00, 0x08, 0x10, 0x20, 0x60, 0x70 };
/* Useful entries per stage, fixed at attach (§2.3) */
static const u8 ac_stage_n[AC_NSTAGE] = { 2, 6, 7, 10, 8, 8 };

/* Carrier sense minimum, chain 0, in writing order (§3.6 step 4, §3.7) */
const u16 brcms_ac_crs_regs[8] = {
	0x324, 0x330, 0x321, 0x32d, 0x32a, 0x336, 0x327, 0x333,
};

/* Matched filter thresholds (§3.7) */
static const u16 ac_mf_regs[4] = { 0x304, 0x307, 0x30a, 0x30d };

/*
 * Carrier sense minimum used on a tune (§3.6, question 1 of §7): 0 = the
 * rule of the specification (rank from the noise level, 14 without any
 * measurement), 1 = the fallback constant 0x36, 2 = rank 0 of the table.
 */
static int ac_crs_min;
module_param(ac_crs_min, int, 0444);
MODULE_PARM_DESC(ac_crs_min,
		 "AC cores: carrier sense minimum: 0 = clean-room spec 12 (rank 14 without noise measure), 1 = 0x36, 2 = rank 0");

#define AC_FW_DIR "brcm/a1470/"

static const struct {
	const char *name;
	size_t size;
	bool increasing;	/* checked strictly increasing (etape-2 §4.1) */
} ac_rxtbl_files[AC_RXT_NUM] = {
	[AC_RXT_LNA1_2G]	= { AC_FW_DIR "rxgain-lna1-2g.bin", 6 },
	[AC_RXT_LNA1_5G]	= { AC_FW_DIR "rxgain-lna1-5g.bin", 6 },
	[AC_RXT_LNA2_2G]	= { AC_FW_DIR "rxgain-lna2-2g.bin", 7 },
	[AC_RXT_LNA2_5G]	= { AC_FW_DIR "rxgain-lna2-5g.bin", 7 },
	[AC_RXT_MIXTIA_2G]	= { AC_FW_DIR "rxgain-mixtia-2g.bin", 10 },
	[AC_RXT_MIXTIA_5G]	= { AC_FW_DIR "rxgain-mixtia-5g.bin", 10 },
	[AC_RXT_MIXTIA_IDX_2G]	= { AC_FW_DIR "rxgain-mixtia-idx-2g.bin", 10 },
	[AC_RXT_MIXTIA_IDX_5G]	= { AC_FW_DIR "rxgain-mixtia-idx-5g.bin", 10 },
	[AC_RXT_LNA1_LIMITS]	= { AC_FW_DIR "rxgain-lna1-limits.bin", 6 },
	[AC_RXT_LNA2_LIMITS]	= { AC_FW_DIR "rxgain-lna2-limits.bin", 7 },
	[AC_RXT_CAPS_2G]	= { AC_FW_DIR "rxgain-stage-caps-2g.bin", 6 },
	[AC_RXT_CAPS_5G]	= { AC_FW_DIR "rxgain-stage-caps-5g.bin", 6 },
	[AC_RXT_NB_LEVELS]	= { AC_FW_DIR "clip-nb-levels.bin", 8, true },
	[AC_RXT_NB_RANGE]	= { AC_FW_DIR "clip-nb-range.bin", 8 },
	[AC_RXT_NB_RADIO]	= { AC_FW_DIR "clip-nb-radio.bin", 8 },
	[AC_RXT_WB_LOWMID]	= { AC_FW_DIR "clip-wb-levels-lowmid.bin", 12, true },
	[AC_RXT_WB_HIGH_2G]	= { AC_FW_DIR "clip-wb-levels-high-2g.bin", 12, true },
	[AC_RXT_WB_HIGH_5G]	= { AC_FW_DIR "clip-wb-levels-high-5g.bin", 12, true },
	[AC_RXT_CRS_MIN_20]	= { AC_FW_DIR "crs-min-20.bin", 15, true },
};

static const u8 *rxt(struct brcms_ac *ac, enum brcms_ac_rxtbl t)
{
	return ac->rxtbl[t]->data;
}

int brcms_ac_rxtables_request(struct brcms_ac *ac)
{
	struct device *dev = &ac->core->dev;
	const struct firmware *fw;
	int i, j, ret = 0;

	for (i = 0; i < AC_RXT_NUM; i++) {
		ret = request_firmware(&ac->rxtbl[i], ac_rxtbl_files[i].name,
				       dev);
		if (ret)
			break;
		fw = ac->rxtbl[i];
		if (fw->size != ac_rxtbl_files[i].size) {
			ac_err(ac, "%s: %zu bytes, expected %zu\n",
			       ac_rxtbl_files[i].name, fw->size,
			       ac_rxtbl_files[i].size);
			ret = -EINVAL;
			break;
		}
		for (j = 1; ac_rxtbl_files[i].increasing && j < fw->size; j++)
			if (fw->data[j] <= fw->data[j - 1])
				break;
		if (ac_rxtbl_files[i].increasing && j < fw->size) {
			ac_err(ac, "%s: not strictly increasing at entry %d\n",
			       ac_rxtbl_files[i].name, j);
			ret = -EINVAL;
			break;
		}
	}
	if (ret) {
		ac_err(ac, "J4 receive tables not usable (%d); run a1470-fwcutter (format 3)\n",
		       ret);
		brcms_ac_rxtables_release(ac);
		return ret;
	}
	ac->rx_tables = true;
	ac_info(ac, "J4: %d receive tables loaded from /lib/firmware/" AC_FW_DIR "\n",
		AC_RXT_NUM);
	return 0;
}

void brcms_ac_rxtables_release(struct brcms_ac *ac)
{
	int i;

	for (i = 0; i < AC_RXT_NUM; i++) {
		release_firmware(ac->rxtbl[i]);
		ac->rxtbl[i] = NULL;
	}
	ac->rx_tables = false;
}

/* Tables of the wide channels (clean-room spec 25 §3.5), same shapes as in 20 MHz */
static const struct {
	const char *name;
	size_t size;
	bool increasing;
} ac_wtbl_files[AC_WT_NUM] = {
	[AC_WT_LNA1_5G_40]	= { AC_FW_DIR "rxgain-lna1-5g-40.bin", 6 },
	[AC_WT_CRS_MIN_40]	= { AC_FW_DIR "crs-min-40.bin", 15, true },
	[AC_WT_LNA1_5G_80]	= { AC_FW_DIR "rxgain-lna1-5g-80.bin", 6 },
	[AC_WT_CRS_MIN_80]	= { AC_FW_DIR "crs-min-80.bin", 15, true },
	[AC_WT_BW80_030]	= { AC_FW_DIR "rfseq-bw80-030.bin", 16 },
	[AC_WT_BW80_0A0]	= { AC_FW_DIR "rfseq-bw80-0a0.bin", 16 },
	[AC_WT_BW80_040]	= { AC_FW_DIR "rfseq-bw80-040.bin", 16 },
	[AC_WT_BW80_0B0]	= { AC_FW_DIR "rfseq-bw80-0b0.bin", 16 },
	[AC_WT_BW80_050]	= { AC_FW_DIR "rfseq-bw80-050.bin", 16 },
	[AC_WT_BW80_0C0]	= { AC_FW_DIR "rfseq-bw80-0c0.bin", 16 },
};

/* Files from..to-1 of ac_wtbl_files; 0 or a negative error, logged */
static int ac_wtables_group(struct brcms_ac *ac, int from, int to, int mhz)
{
	struct device *dev = &ac->core->dev;
	const struct firmware *fw;
	int i, j;

	for (i = from; i < to; i++) {
		int ret = firmware_request_nowarn(&ac->wtbl[i],
						  ac_wtbl_files[i].name, dev);

		if (ret) {
			ac->wtbl[i] = NULL;
			ac_warn(ac, "J7-25: %s missing (%d): %u MHz refused (run a1470-fwcutter, format 4)\n",
				ac_wtbl_files[i].name, ret, mhz);
			return ret;
		}
		fw = ac->wtbl[i];
		if (fw->size != ac_wtbl_files[i].size) {
			ac_err(ac, "J7-25: %s: %zu bytes, expected %zu: %u MHz refused\n",
			       ac_wtbl_files[i].name, fw->size,
			       ac_wtbl_files[i].size, mhz);
			return -EINVAL;
		}
		for (j = 1; ac_wtbl_files[i].increasing && j < fw->size; j++)
			if (fw->data[j] <= fw->data[j - 1])
				break;
		if (ac_wtbl_files[i].increasing && j < fw->size) {
			ac_err(ac, "J7-25: %s: not strictly increasing at entry %d: %u MHz refused\n",
			       ac_wtbl_files[i].name, j, mhz);
			return -EINVAL;
		}
	}
	return 0;
}

static void ac_wtables_drop(struct brcms_ac *ac, int from, int to)
{
	int i;

	for (i = from; i < to; i++) {
		release_firmware(ac->wtbl[i]);
		ac->wtbl[i] = NULL;
	}
}

/*
 * Optional: a missing or malformed file leaves its width refused (project
 * decision: no fallback on the 20 MHz table), the radio still works in
 * the narrower widths. The 80 MHz tables are looked at only when the 40 MHz
 * ones are there (an 80 MHz channel holds 40 MHz frames).
 */
void brcms_ac_wtables_request(struct brcms_ac *ac)
{
	const u8 *c40, *c80;

	ac->bw40_tables = false;
	ac->bw80_tables = false;
	if (ac_wtables_group(ac, 0, AC_WT_N40, 40)) {
		brcms_ac_wtables_release(ac);
		return;
	}
	ac->bw40_tables = true;
	ac_info(ac, "J7-25: 40 MHz receive tables loaded (first LNA 5 GHz, carrier sense minimum; last entry %02x, 20 MHz %02x)\n",
		ac->wtbl[AC_WT_CRS_MIN_40]->data[14],
		ac->rx_tables ? rxt(ac, AC_RXT_CRS_MIN_20)[14] : 0);

	if (ac_wtables_group(ac, AC_WT_N40, AC_WT_NUM, 80)) {
		ac_wtables_drop(ac, AC_WT_N40, AC_WT_NUM);
		return;
	}
	ac->bw80_tables = true;
	c40 = ac->wtbl[AC_WT_CRS_MIN_40]->data;
	c80 = ac->wtbl[AC_WT_CRS_MIN_80]->data;
	/* clean-room spec 25 §3.5: last entry above 0x36, lower at each width step */
	ac_info(ac, "J7-25: 80 MHz tables loaded (first LNA 5 GHz, carrier sense minimum, six RF sequences); carrier sense last entry 20/40/80 MHz %02x/%02x/%02x%s; RF sequences %s the 20 MHz set\n",
		ac->rx_tables ? rxt(ac, AC_RXT_CRS_MIN_20)[14] : 0, c40[14],
		c80[14],
		(c80[14] > 0x36 && c80[14] < c40[14]) ? "" :
		" (NOT as clean-room spec 25 §3.5 says)",
		(ac->tbl[AC_TBL_BW20_030] &&
		 memcmp(ac->wtbl[AC_WT_BW80_030]->data,
			ac->tbl[AC_TBL_BW20_030]->data, 16)) ? "differ from" :
		"EQUAL TO");
}

void brcms_ac_wtables_release(struct brcms_ac *ac)
{
	ac_wtables_drop(ac, 0, AC_WT_NUM);
	ac->bw40_tables = false;
	ac->bw80_tables = false;
}

/* Width code of the channel being tuned, 0 = 20, 1 = 40, 2 = 80 MHz */
static int ac_wk(u16 cs)
{
	return brcms_ac_cs_bw(cs) - AC_BW_20;
}

/* Carrier sense minimum table of the width (clean-room spec 25 §2.5 point 4) */
static const u8 *ac_crs_tbl(struct brcms_ac *ac, u16 cs)
{
	if (ac_wk(cs) == 1 && ac->bw40_tables)
		return ac->wtbl[AC_WT_CRS_MIN_40]->data;
	if (ac_wk(cs) == 2 && ac->bw80_tables)
		return ac->wtbl[AC_WT_CRS_MIN_80]->data;
	return rxt(ac, AC_RXT_CRS_MIN_20);	/* 20 MHz; wider refused before */
}

/* J8 pass 5 (clean-room spec 33 §4.1): the same table for the calibration */
const u8 *brcms_ac_crs_tbl(struct brcms_ac *ac, u16 cs)
{
	return ac_crs_tbl(ac, cs);
}

/* External LNA of the radio's band (§2.3) */
static bool ac_ext_lna(struct brcms_ac *ac)
{
	return ac->cal.boardflags &
	       (ac->band_2g ? AC_BFL_EXTLNA : AC_BFL_EXTLNA_5GHZ);
}

static void ac_tblw8(struct brcms_ac *ac, u16 id, u16 off, u16 n, const void *p)
{
	brcms_ac_tbl_write(ac, id, off, 8, n, p);
}

static void ac_tblr8(struct brcms_ac *ac, u16 id, u16 off, u16 n, void *p)
{
	brcms_ac_tbl_read(ac, id, off, 8, n, p);
}

/* ---------------------------------------------------------------------- */
/* Receive chains (§3.8)                                                  */
/* ---------------------------------------------------------------------- */

/* Trigger bit of an RF sequence in 0x402/0x403, numbering of the N-PHY */
static const u8 ac_rfseq_bit[6] = { 0, 1, 5, 2, 3, 4 };

void brcms_ac_force_rfseq(struct brcms_ac *ac, int n)
{
	u16 r400 = rd(ac, 0x400), r19e = rd(ac, ACPHY_RXFE_CTL);	/* 1 */
	u16 bit = BIT(ac_rfseq_bit[n]);
	unsigned int t = 0;

	set(ac, ACPHY_RXFE_CTL, BIT(1));
	set(ac, ACPHY_RXFE_CTL, BIT(0));
	set(ac, 0x400, 0x3);						/* 2 */
	set(ac, 0x402, bit);
	while ((rd(ac, 0x403) & bit) && t < 200000) {			/* 3 */
		udelay(10);
		t += 10;
	}
	if (rd(ac, 0x403) & bit)
		ac_warn(ac, "RF sequence %d still running after 200 ms\n", n);
	wr(ac, 0x400, r400);						/* 4 */
	wr(ac, ACPHY_RXFE_CTL, r19e);
}

/* Receive chains, clean-room spec 09 §2.2 step 9 at the first tune (§3.8) */
void brcms_ac_rxchains(struct brcms_ac *ac)
{
	u8 present = (1 << (rd(ac, ACPHY_NCHAINS) & 0x7)) - 1;
	u8 m = ac->rxchain, hwtx = ac->txchain;
	u16 r400, r401;

	if (present == m && hwtx == m) {
		ac_info(ac, "J4-12: receive chains: present %x, rx %x, tx %x: nothing to do\n",
			present, m, hwtx);
		return;
	}
	ac_info(ac, "J4-12: receive chains: present %x, rx %x, tx %x: set\n",
		present, m, hwtx);
	brcms_ac_mac_suspend(ac);					/* 1 */
	r401 = rd(ac, 0x401);
	r400 = rd(ac, 0x400);
	mod(ac, 0x160, 0x7, m);						/* 2 */
	mod(ac, 0x401, 0x70, m << 4);
	mod(ac, 0x401, 0x7000, 0x7000);
	mod(ac, 0x401, 0x7, 0);
	set(ac, 0x400, BIT(0));
	brcms_ac_force_rfseq(ac, 0);					/* 3 */
	brcms_ac_force_rfseq(ac, 1);
	mod(ac, 0x401, 0x7, m & hwtx);					/* 4 */
	mod(ac, 0x401, 0x7000, r401);
	wr(ac, 0x400, r400);
	brcms_ac_mac_enable(ac);
}

/* ---------------------------------------------------------------------- */
/* Carrier sense minimum (§3.6), clean-room spec 09 §2.5 step 11                     */
/* ---------------------------------------------------------------------- */

void brcms_ac_crsmin(struct brcms_ac *ac, u16 cs)
{
	const u8 *tbl;
	u8 thr[AC_NCHAIN] = { 0 };
	s8 d1, d2;
	int c, rank;

	/* rank offsets by width (clean-room spec 25 §2.5 point 4): +34, +3 +33, +7 +30 */
	static const int roff[3] = { 34, 3 + 33, 7 + 30 };

	if (!ac->rx_tables)
		return;
	tbl = ac_crs_tbl(ac, cs);

	/*
	 * J8 pass 5 (clean-room spec 33 §3.3 "tune" mode, §3.5): with ac_crs_cal=1 the
	 * rank comes from the level kept for the sub-band. Without it, or in
	 * an essay mode of ac_crs_min, or after a read-back that differed,
	 * the rule below runs unchanged.
	 */
	if (brcms_ac_crs_tune(ac, cs, tbl, ac_crs_min))
		return;

	/*
	 * 1, 2: no noise measurement has run (the periodic one is outside the
	 * lot): the kept level is 0 for every sub-band and chain.
	 */
	for (c = 0; c < ac->nchains; c++) {
		rank = clamp(0 + roff[ac_wk(cs)], 0, 14);
		switch (ac_crs_min) {
		case 1:
			thr[c] = 0x36;
			break;
		case 2:
			thr[c] = tbl[0];
			break;
		default:
			thr[c] = tbl[rank];
		}
		ac->crs_min[c] = thr[c];
	}
	d1 = thr[1] - thr[0];						/* 3 */
	d2 = thr[2] - thr[0];

	/* 4: desense not active at this stage (§3.7) */
	brcms_ac_mac_suspend(ac);
	brcms_ac_crs_put(ac, thr[0], d1, d2);
	brcms_ac_mac_enable(ac);
	brcms_ac_crs_tune_done(ac, ac_crs_min ? NULL : tbl);
	ac_note(ac, "J4-12: channel %u (%u MHz table): carrier sense minimum %02x %02x %02x (mode %d), offsets %d %d\n",
		AC_CS_CHAN(cs), 20 << ac_wk(cs), thr[0], thr[1], thr[2],
		ac_crs_min, d1, d2);
}

/* ---------------------------------------------------------------------- */
/* Gain tables (§3.2)                                                     */
/* ---------------------------------------------------------------------- */

/* Board data set of a tune (§3.2 a): 0 = 2.4 GHz, 1 = 5 GHz low, 3 = high */
static u8 ac_gain_set(struct brcms_ac *ac, u16 cs)
{
	if (!AC_CS_IS_5G(cs))
		return 0;
	return AC_CS_CHAN(cs) >= 100 ? 3 : 1;
}

/*
 * Limits of one LNA in table 0x0B (§3.2 step 2, last point): the entries of
 * rank above (5 or 6) - term are 0x7F. term: the steps the mitigation takes
 * from the LNA (clean-room spec 42 §3.3 step 6, 42b §2.2), 0 without it.
 */
static void ac_lna_limit_table(struct brcms_ac *ac, int s, int term)
{
	const u8 *lim = rxt(ac, s == 1 ? AC_RXT_LNA1_LIMITS : AC_RXT_LNA2_LIMITS);
	int n = ac_stage_n[s], lmax = (s == 1 ? 5 : 6) - term, r;
	u8 l[7];

	for (r = 0; r < n; r++)
		l[r] = r > lmax ? 0x7f : lim[r];
	ac_tblw8(ac, AC_TBL_GLIMIT, ac_stage_off[s], n, l);
}

/* §3.2 step 2 for the first (s = 1) or second (s = 2) LNA */
static void ac_lna_tables(struct brcms_ac *ac, int s, bool b5, bool ext,
			  int wk, int term)
{
	struct brcms_ac_cal *cal = &ac->cal;
	const u8 *src;
	u8 g[7], ix[7];
	int n = ac_stage_n[s], top, r, k, c;

	if (s == 1) {
		/* clean-room spec 25 §2.5 point 1: in 5 GHz, the table of the width */
		if (b5 && wk == 1 && ac->bw40_tables)
			src = ac->wtbl[AC_WT_LNA1_5G_40]->data;
		else if (b5 && wk == 2 && ac->bw80_tables)
			src = ac->wtbl[AC_WT_LNA1_5G_80]->data;
		else
			src = rxt(ac, b5 ? AC_RXT_LNA1_5G : AC_RXT_LNA1_2G);
		top = 5;
	} else {
		src = rxt(ac, b5 ? AC_RXT_LNA2_5G : AC_RXT_LNA2_2G);
		top = 6;
		/* 2.4 GHz, external LNA, no bypass asked by the desense */
		if (!b5 && ext) {
			u8 e0 = cal->rxgain_elnagain[0][0];

			top = e0 > 10 ? 4 : e0 > 8 ? 5 : 6;
		}
	}
	/*
	 * Desense term of the stage: 0 at attach (§3.7); J9 pass 25, the steps
	 * of the channel record when ac_rx_mitig is on (clean-room spec 42 §3.4).
	 */
	top = max(top - term, 0);

	g[0] = src[1];
	ix[0] = 1;
	for (r = 1; r < n; r++) {
		k = r <= top ? r : top;
		g[r] = src[k];
		ix[r] = k;
	}
	for (c = 0; c < ac->nchains; c++) {
		ac_tblw8(ac, AC_TBL_GAIN(c), ac_stage_off[s], n, g);
		ac_tblw8(ac, AC_TBL_GIDX(c), ac_stage_off[s], n, ix);
		for (r = 0; r < n; r++) {
			ac->gain[c][s][r] = (s8)g[r];
			ac->gidx[c][s][r] = ix[r];
		}
	}
	ac_lna_limit_table(ac, s, term);
}

/* ---------------------------------------------------------------------- */
/* Gain split between the stages (§3.3)                                   */
/* ---------------------------------------------------------------------- */

static s8 ac_split(struct brcms_ac *ac, int c, int target, bool iso,
		   const u8 *caps_band, u16 *wa, u16 *wb)
{
	int t = iso ? ac->cal.rxgain_trisoa[ac->gset[c]][c] : 0;
	int caps[AC_NSTAGE], rest, cum = 0, reserve, s, r, k, g;
	u8 sel[AC_NSTAGE];

	for (s = 0; s < AC_NSTAGE; s++)					/* 1 */
		caps[s] = caps_band[s] + t;
	rest = target + t;

	for (s = 0; s < AC_NSTAGE; s++) {				/* 2 */
		if (s == 4) {
			/* unsigned 16 bits here: below 0 gives 30 */
			u16 u = rest;

			if (u % 3 == 2)
				u++;
			rest = min_t(u16, u, 30);
		}
		reserve = 0;
		for (k = s + 1; k < AC_NSTAGE; k++)
			reserve += ac->gain[c][k][0];
		for (r = ac_stage_n[s] - 1; r > 0; r--) {
			if (ac->gidx[c][s][r] == ac->gidx[c][s][0])
				break;
			g = ac->gain[c][s][r];
			if (g <= rest - reserve && (s16)(cum + g) <= caps[s])
				break;
		}
		g = ac->gain[c][s][r];
		rest -= g;
		cum = (s16)(cum + g);
		sel[s] = ac->gidx[c][s][r];
	}

	*wa = (sel[1] & 0x7) << 1 | (sel[2] & 0x7) << 4 |		/* 3 */
	      (sel[3] & 0xf) << 7;
	*wb = (iso ? 2 : 1) << 2 | (sel[4] & 0x7) << 4 | (sel[5] & 0x7) << 8;
	return (s8)(cum - t);						/* 4 */
}

/* Table 7 word of the initial gain from the words A and B (§2.2) */
static u16 ac_initgain_word(u16 a, u16 b)
{
	return ((a >> 1) & 0x7) | ((a >> 4) & 0x7) << 3 | ((a >> 7) & 0xf) << 6 |
	       ((b >> 4) & 0x7) << 10 | ((b >> 8) & 0x7) << 13;
}

/* ---------------------------------------------------------------------- */
/* Clip detector thresholds (§3.5)                                        */
/* ---------------------------------------------------------------------- */

/* wk: 0, 1, 2 for 20, 40, 80 MHz; steps of 3 dB (clean-room spec 25 §2.5 point 2) */
static int ac_level_low(int g, bool iso, int t, int e, int b, int wk)
{
	int base = -66 + 3 * wk;
	int v = iso ? base + t - e * b : base;

	v += 0;		/* noise term of the desense, 0 */
	return (s8)max(v, -(g + 25 - 3 * wk));
}


static int ac_level_high(int g, bool iso, int t, int e)
{
	int v = iso ? t - e : -e;

	return (s8)min(23 - g, v - 16);
}

static int ac_floor_half(int v)
{
	return v >= 0 ? v / 2 : -((-v + 1) / 2);
}

/* Ceiling of a / 64 towards + infinity, a of any sign */
static int ac_ceil64(int a)
{
	return a >= 0 ? (a + 63) / 64 : -((-a) / 64);
}

/*
 * Combination of a high and a low level (clean-room spec 12 §3.5 step 2, clean-room spec 25 §2.5
 * point 3): half sum rounded down in 20 MHz, (39 high + 26 low) / 64
 * rounded up in 40 and 80 MHz.
 */
static int ac_combine(int high, int low, int wk)
{
	if (!wk)
		return ac_floor_half(high + low);
	return ac_ceil64(39 * high + 26 * low);
}

static s8 ac_gain_at(struct brcms_ac *ac, int c, int s, unsigned int idx)
{
	if (idx >= ac_stage_n[s])
		idx = ac_stage_n[s] - 1;
	return ac->gain[c][s][idx];
}

static void ac_clip_thresholds(struct brcms_ac *ac, int c, bool b5, bool ext,
			       int wk)
{
	struct brcms_ac_cal *cal = &ac->cal;
	const u8 *nbl = rxt(ac, AC_RXT_NB_LEVELS);
	const u8 *lowmid = rxt(ac, AC_RXT_WB_LOWMID);
	const u8 *hi = rxt(ac, b5 ? AC_RXT_WB_HIGH_5G : AC_RXT_WB_HIGH_2G);
	int t = cal->rxgain_trisoa[ac->gset[c]][c];
	int b = cal->rxgain_trelnabyp[ac->gset[c]][c];
	int g1 = ac->clip_gain[c][0], g2 = ac->clip_gain[c][1];
	int g3 = ac->clip_gain[c][2];
	int e, n, w, p, q, x, j, rank, code, rng, lv[8], ser[3][12];
	u16 a, bw, rf, nbval;
	const bool cc = false;	/* bypass of the external LNA by the desense */

	a = rd(ac, 0x6dc + CH(c));
	e = ac->gain[c][0][a & 1];

	/* 2 */
	n = ac_combine(ac_level_high(g1, ext && cc, t, e),
		       ac_level_low(g2, ext, t, e, b, wk), wk);
	w = ac_combine(ac_level_high(g2, ext, t, e),
		       ac_level_low(g3, true, t, e, b, wk), wk);

	/* 3: narrow band detector */
	a = rd(ac, 0x6dc + CH(c));
	bw = rd(ac, 0x6dd + CH(c));
	p = n + ac_gain_at(ac, c, 0, a & 1) +
	    ac_gain_at(ac, c, 1, (a >> 1) & 0x7) +
	    ac_gain_at(ac, c, 2, (a >> 4) & 0x7) +
	    ac_gain_at(ac, c, 3, (a >> 7) & 0xf) +
	    ac_gain_at(ac, c, 4, (bw >> 4) & 0x7);
	if (cc)
		p -= t;
	x = 10 * p;
	for (j = 0; j < 8; j++)
		lv[j] = nbl[j] - 40;
	if (x < lv[0]) {
		rank = 0;
	} else if (x > lv[7]) {
		rank = 7;
		if (x - lv[7] >= 21 && ((bw >> 4) & 0x7) != 0 &&
		    ((bw >> 8) & 0x7) <= 6) {
			u16 f4 = ((bw >> 4) & 0x7) - 1, f5 = ((bw >> 8) & 0x7) + 1;

			mod(ac, 0x6dd + CH(c), 0x0770, f4 << 4 | f5 << 8);
			ac_info(ac, "J4-12: chain %d: narrow band over the last level by %d: 0x6dd stage 4/5 retouched to %u/%u\n",
				c, x - lv[7], f4, f5);
		}
	} else {
		for (j = 0; j < 7; j++)
			if (x <= lv[j + 1])
				break;
		rank = (x - lv[j] < lv[j + 1] - x) ? j : j + 1;
	}
	rng = rxt(ac, AC_RXT_NB_RANGE)[rank];
	nbval = rxt(ac, AC_RXT_NB_RADIO)[rank];
	mod(ac, 0x6ee + CH(c), 0x3, rng);
	brcms_ac_radio_lock(ac);
	rf = 0x045 + AC_RADIO_CHAIN(c);
	switch (rng) {
	case 0:
		brcms_ac_radio_mod(ac, rf, BIT(7), (nbval & 1) << 7);
		break;
	case 1:
		brcms_ac_radio_mod(ac, rf, 0x300, (nbval & 3) << 8);
		break;
	case 2:
		brcms_ac_radio_mod(ac, rf, BIT(6), (nbval & 1) << 6);
		break;
	default:
		ac_warn(ac, "J4-12: chain %d: narrow band range %d unknown\n",
			c, rng);
	}
	brcms_ac_radio_unlock(ac);

	/* 4: wide band detector */
	a = rd(ac, 0x6dc + CH(c));
	q = w + ac->gain[c][0][0] -
	    (ac_gain_at(ac, c, 1, 5) - ac_gain_at(ac, c, 1, (a >> 1) & 0x7));
	if (cc)
		q -= t;
	x = 10 * q;
	for (j = 0; j < 12; j++) {
		ser[0][j] = lowmid[j] - 340;
		ser[1][j] = lowmid[j] - 280;
		ser[2][j] = hi[j] - 220;
	}
	if (x <= ser[0][0]) {
		rng = 0;
		code = 4;
	} else if (x >= ser[2][11]) {
		rng = 2;
		code = 15;
	} else {
		rng = x > ser[1][11] ? 2 : x < ser[1][0] ? 0 : 1;
		code = 15;
		for (j = 0; j < 11; j++)
			if (ser[rng][j] <= x && x <= ser[rng][j + 1]) {
				code = (x - ser[rng][j] < ser[rng][j + 1] - x) ?
				       4 + j : 5 + j;
				break;
			}
	}
	mod(ac, 0x6ee + CH(c), 0xc, rng << 2);
	brcms_ac_radio_lock(ac);
	brcms_ac_radio_mod(ac, (b5 ? 0x033 : 0x02c) + AC_RADIO_CHAIN(c), 0xf0,
			   code << 4);
	brcms_ac_radio_unlock(ac);

	ac_info(ac, "J4-12: chain %d (%u MHz): G1/G2/G3 %d/%d/%d dB, N %d W %d; narrow band 10P %d rank %d (range %d, value %u); wide band 10Q %d range %d code %d\n",
		c, 20 << wk, g1, g2, g3, n, w, 10 * p, rank,
		rxt(ac, AC_RXT_NB_RANGE)[rank], nbval, x, rng, code);
}

/* ---------------------------------------------------------------------- */
/* Initial and clip gains (§3.4)                                          */
/* ---------------------------------------------------------------------- */

static void ac_init_gains(struct brcms_ac *ac, bool b5, bool ext, int wk)
{
	const u8 *caps = rxt(ac, b5 ? AC_RXT_CAPS_5G : AC_RXT_CAPS_2G);	/* 1 */
	const bool cc = false;	/* desense bypass of the external LNA, 0 */
	struct {
		int target;
		bool iso;
		u16 reg;
		int keep;	/* index in clip_gain[], or -1 */
	} sp[5] = {
		{ 69, ext && cc, 0x6dc, -1 },	/* initial gain */
		{ 48, ext && cc, 0x6de, 0 },	/* clip 1 */
		{ 35, ext, 0x6e0, 1 },		/* clip 2 */
		{ ext ? 20 : 13, ext, 0x6e4, -1 },	/* clip 4 */
		{ 20, true, 0x6e2, 2 },		/* clip 3 */
	};
	u16 saved, wa, wb;
	int c, i;
	s8 g;

	saved = brcms_ac_freeze(ac);
	for (c = 0; c < ac->nchains; c++) {
		for (i = 0; i < 5; i++) {				/* 2 */
			g = ac_split(ac, c, sp[i].target, sp[i].iso, caps,
				     &wa, &wb);
			wr(ac, sp[i].reg + CH(c), wa);
			wr(ac, sp[i].reg + 1 + CH(c), wb);
			if (i == 0) {
				ac->ig_t7[c] = ac_initgain_word(wa, wb);
				brcms_ac_tbl_write16(ac, ACPHY_TBL_RFSEQ,
						     AC_T7_INITGAIN + c,
						     ac->ig_t7[c]);
			}
			if (sp[i].keep >= 0)
				ac->clip_gain[c][sp[i].keep] = g;
			if (brcms_ac_diag)
				ac_info(ac, "J4-12: chain %d: split %d dB (%s) -> %d dB, %04x %04x\n",
					c, sp[i].target,
					sp[i].iso ? "isolated" : "direct", g,
					wa, wb);
		}
		ac_clip_thresholds(ac, c, b5, ext, wk);			/* §3.5 */
	}
	brcms_ac_thaw(ac, saved);
}

/* ---------------------------------------------------------------------- */
/* Step 11 of clean-room spec 09 §2.2 (§3.1)                                         */
/* ---------------------------------------------------------------------- */

/* §3.2, with the desense terms of the LNAs in ac->dsn.lim_tbl */
static void ac_gain_tables(struct brcms_ac *ac, u16 cs, bool first,
			   bool band_chg, u16 *r16c_out, u16 *saved_out)
{
	struct brcms_ac_cal *cal = &ac->cal;
	bool b5 = AC_CS_IS_5G(cs), ext = ac_ext_lna(ac);
	const u8 *mix, *mixi;
	u16 saved, r16c, v, iso;
	u8 g2[2];
	int c, i, r;

	saved = brcms_ac_freeze(ac);					/* §3.2 1 */
	r16c = rd(ac, 0x16c);
	set(ac, 0x16c, BIT(6));
	ac_lna_tables(ac, 1, b5, ext, ac_wk(cs), ac->dsn.lim_tbl[0]);	/* §3.2 2 */
	ac_lna_tables(ac, 2, b5, ext, ac_wk(cs), ac->dsn.lim_tbl[1]);
	mix = rxt(ac, b5 ? AC_RXT_MIXTIA_5G : AC_RXT_MIXTIA_2G);
	mixi = rxt(ac, b5 ? AC_RXT_MIXTIA_IDX_5G : AC_RXT_MIXTIA_IDX_2G);
	for (c = 0; c < ac->nchains; c++) {				/* §3.2 3 */
		ac->gset[c] = ac_gain_set(ac, cs);			/* a */
		iso = cal->rxgain_trisoa[ac->gset[c]][c];
		v = rd(ac, 0x6f9 + CH(c));				/* b */
		if (first)
			ac->r6f9_reset[c] = v;
		mod(ac, 0x6f9 + CH(c), 0x7f00, ((iso + (v & 0x7f)) & 0x7f) << 8);
		g2[0] = g2[1] = cal->rxgain_elnagain[ac->gset[c]][c];	/* c */
		ac_tblw8(ac, AC_TBL_GAIN(c), 0, 2, g2);
		ac->gain[c][0][0] = ac->gain[c][0][1] = (s8)g2[0];
		if (first || band_chg) {				/* d */
			wr(ac, 0x173b, b5 ? 0x2c : 0x18);
			wr(ac, 0x1726, 0x0c);
			ac_tblw8(ac, AC_TBL_GAIN(c), 0x20, 10, mix);
			ac_tblw8(ac, AC_TBL_GIDX(c), 0x20, 10, mixi);
			for (r = 0; r < 10; r++) {
				ac->gain[c][3][r] = (s8)mix[r];
				ac->gidx[c][3][r] = mixi[r];
			}
		}
		if (first) {						/* e */
			ac_tblr8(ac, AC_TBL_GIDX(c), 0x00, 1, ac->gidx[c][0]);
			ac_tblr8(ac, AC_TBL_GIDX(c), 0x20, 10, ac->gidx[c][3]);
			for (i = 4; i < AC_NSTAGE; i++) {
				ac_tblr8(ac, AC_TBL_GAIN(c), ac_stage_off[i], 8,
					 ac->gain[c][i]);
				ac_tblr8(ac, AC_TBL_GIDX(c), ac_stage_off[i], 8,
					 ac->gidx[c][i]);
			}
		}
	}
	wr(ac, 0x16c, r16c);						/* §3.2 4 */
	brcms_ac_thaw(ac, saved);
	if (r16c_out)
		*r16c_out = r16c;
	if (saved_out)
		*saved_out = saved;
}

/* Copy of 0x6DC..0x6E5 and 0x6F9 of each chain, the values of the tune */
static void ac_gain_regs_keep(struct brcms_ac *ac, u16 cs, bool first,
			      bool note)
{
	int c, i;

	for (c = 0; c < ac->nchains; c++) {
		u16 now[11];
		bool same = true;

		for (i = 0; i < 10; i++)
			now[i] = rd(ac, 0x6dc + i + CH(c));
		now[10] = rd(ac, 0x6f9 + CH(c));
		for (i = 0; i < 11; i++)
			same &= now[i] == ac->gain_regs[c][i];
		/* A17: a second tune writes the same values */
		if (note && !first && cs == ac->gain_regs_cs)
			ac_note(ac, "J4-12-A17: chain %d: 0x6dc..0x6e5 and 0x6f9 %s the previous tune%s\n",
				c, same ? "as" : "DIFFER FROM",
				(now[10] & 0x7f) == (ac->r6f9_reset[c] & 0x7f) ?
				"" : " (0x6f9 bits 6:0 CHANGED)");
		memcpy(ac->gain_regs[c], now, sizeof(now));
	}
	ac->gain_regs_cs = cs;
}

void brcms_ac_rxgain(struct brcms_ac *ac, u16 cs, bool first, bool band_chg)
{
	bool b5 = AC_CS_IS_5G(cs), ext = ac_ext_lna(ac);
	u16 saved, r16c;
	int i;

	if (!ac->rx_tables) {
		ac_warn(ac, "J4-12: no receive tables: gains of channel %u not set\n",
			AC_CS_CHAN(cs));
		return;
	}

	/*
	 * 1: desense terms are all 0 at attach and a tune does not change them
	 * (§3.7). J9 pass 25 (clean-room spec 42 §3.4): those of the record of a service
	 * channel, the LNA steps only with ac_rx_mitig (0 otherwise).
	 */
	brcms_ac_dsn_tune_pre(ac, cs);

	/* 2: gain tables (§3.2) */
	ac_gain_tables(ac, cs, first, band_chg, &r16c, &saved);

	/* 3: initial gain, clip gains and thresholds (§3.4, §3.5) */
	ac_init_gains(ac, b5, ext, ac_wk(cs));

	/* 4: desense at rest (§3.7) */
	brcms_ac_mac_suspend(ac);
	saved = brcms_ac_freeze(ac);
	for (i = 0; i < 8; i++)
		mod(ac, brcms_ac_crs_regs[i], 0xff00, 0x36 << 8);
	for (i = 0; i < 4; i++)
		wr(ac, ac_mf_regs[i], 0x4e51);
	if (!b5) {
		wr(ac, 0x299, 0x4477);
		wr(ac, 0x3c1, 0x0010);
	}
	brcms_ac_thaw(ac, saved);
	brcms_ac_mac_enable(ac);

	ac_note(ac, "J4-12-A13: 0x16c %04x -> %04x, 0x19e bit 1 %u -> %u\n",
		r16c, rd(ac, 0x16c), !!(saved & ACPHY_RXFE_FREEZE),
		!!(rd(ac, ACPHY_RXFE_CTL) & ACPHY_RXFE_FREEZE));

	ac_gain_regs_keep(ac, cs, first, true);

	/*
	 * J9 pass 25 (clean-room spec 42 §3.4): on a service channel whose record is not
	 * null, the desense of §3.6 over the state at rest just written; the
	 * detector armed again with ac_rx_mitig.
	 */
	brcms_ac_dsn_tune_post(ac, cs);
}

/* ---------------------------------------------------------------------- */
/* J9 pass 25: desense and LNA limits in service (clean-room spec 42 §3.3, §3.6)     */
/* ---------------------------------------------------------------------- */

/*
 * Limit tables of both LNAs only (clean-room spec 42 §3.3 step 6), with the steps l1
 * and l2; MAC suspended by the caller. The gain tables are not touched.
 */
void brcms_ac_lna_limits(struct brcms_ac *ac, u8 l1, u8 l2)
{
	u16 saved;

	if (!ac->rx_tables)
		return;
	saved = brcms_ac_freeze(ac);
	ac_lna_limit_table(ac, 1, l1);
	ac_lna_limit_table(ac, 2, l2);
	brcms_ac_thaw(ac, saved);
}

/* Read-back of the limit tables: 6 entries of LNA1, then 7 of LNA2 */
void brcms_ac_lna_limits_read(struct brcms_ac *ac, u8 *l)
{
	ac_tblr8(ac, AC_TBL_GLIMIT, ac_stage_off[1], 6, l);
	ac_tblr8(ac, AC_TBL_GLIMIT, ac_stage_off[2], 7, l + 6);
}

/*
 * Full setting of the gains again (clean-room spec 42 §3.6 step 3, and the close of
 * the mitigation), with the terms of ac->dsn.lim_tbl: §3.2 without the
 * parts of the first tune and of a band change, §3.4 and §3.5. MAC
 * suspended by the caller. The values kept "of the tune" follow; the state
 * of §3.7 is written by the caller (brcms_ac_dsn_put).
 */
void brcms_ac_rxgain_redo(struct brcms_ac *ac, u16 cs)
{
	if (!ac->rx_tables)
		return;
	ac_gain_tables(ac, cs, false, false, NULL, NULL);
	ac_init_gains(ac, AC_CS_IS_5G(cs), ac_ext_lna(ac), ac_wk(cs));
	ac_gain_regs_keep(ac, cs, false, false);
}

/*
 * Clean-room spec 42 §3.6, in 5 GHz, an OFDM desense of D dB; MAC suspended by the
 * caller, freeze set here. floor: the floor of the noise kept by clean-room spec 12
 * §3.6 step 3; thr0: the chain 0 threshold of the carrier sense in service
 * (clean-room spec 12 §3.6 or clean-room spec 33).
 *
 * D = 0 puts back the values of the tune exactly (consigne 5 of pass 25):
 * the state of clean-room spec 12 §3.7, the initial gain words and the table 7 words
 * the last setting of the gains wrote, and thr0 in the low bytes of chain 0.
 * The text of §3.6 would rebuild them (split at 69 dB, floor in the low
 * bytes); the copy of the tune keeps the retouch of 0x6DD of clean-room spec 12 §3.5
 * step 3 and the chain 0 threshold of clean-room spec 33, which a rebuild would lose.
 * Step 3 of §3.6 (limits) is done by the caller.
 */
void brcms_ac_dsn_put(struct brcms_ac *ac, u16 cs, unsigned int D, u8 floor,
		      u8 thr0)
{
	const u8 *caps = rxt(ac, AC_CS_IS_5G(cs) ? AC_RXT_CAPS_5G : AC_RXT_CAPS_2G);
	struct ac_dsnx_derived d;
	u16 saved, wa, wb;
	u8 lo;
	int c, i;

	if (!ac->rx_tables)
		return;
	ac_dsnx_derive(D, &d);
	saved = brcms_ac_freeze(ac);
	for (i = 0; i < 4; i++)						/* 1 */
		wr(ac, ac_mf_regs[i], d.mf);
	if (!D) {
		for (c = 0; c < ac->nchains; c++) {
			wr(ac, 0x6dc + CH(c), ac->gain_regs[c][0]);
			wr(ac, 0x6dd + CH(c), ac->gain_regs[c][1]);
			brcms_ac_tbl_write16(ac, ACPHY_TBL_RFSEQ,
					     AC_T7_INITGAIN + c, ac->ig_t7[c]);
		}
		for (i = 0; i < 8; i++) {
			mod(ac, brcms_ac_crs_regs[i], 0xff00, 0x36 << 8);
			if (ac->rxchain & BIT(0))
				mod(ac, brcms_ac_crs_regs[i], 0x00ff, thr0);
		}
		brcms_ac_thaw(ac, saved);
		return;
	}
	for (c = 0; c < ac->nchains; c++) {				/* 4 */
		/* mode of the initial gain: isolated if E and C; C is 0 here */
		ac_split(ac, c, d.ig_target, false, caps, &wa, &wb);
		wr(ac, 0x6dc + CH(c), wa);
		wr(ac, 0x6dd + CH(c), wb);
		brcms_ac_tbl_write16(ac, ACPHY_TBL_RFSEQ, AC_T7_INITGAIN + c,
				     ac_initgain_word(wa, wb));
	}
	lo = max(floor, d.crs_lo);					/* 5 */
	for (i = 0; i < 8; i++) {
		if (ac->rxchain & BIT(0))
			mod(ac, brcms_ac_crs_regs[i], 0x00ff, lo);
		mod(ac, brcms_ac_crs_regs[i], 0xff00, d.crs_hi << 8);	/* 6 */
	}
	brcms_ac_thaw(ac, saved);
}

/* The low byte of chain 0 that brcms_ac_dsn_put writes for D, floor */
u8 brcms_ac_dsn_crs_lo(unsigned int D, u8 floor)
{
	struct ac_dsnx_derived d;

	ac_dsnx_derive(D, &d);
	return max(floor, d.crs_lo);
}

/* Initial gain of chain c from its words, dB (copies of the tables) */
int brcms_ac_initgain_db(struct brcms_ac *ac, int c)
{
	u16 a = rd(ac, 0x6dc + CH(c)), b = rd(ac, 0x6dd + CH(c));

	return ac_gain_at(ac, c, 0, a & 1) + ac_gain_at(ac, c, 1, (a >> 1) & 7) +
	       ac_gain_at(ac, c, 2, (a >> 4) & 7) +
	       ac_gain_at(ac, c, 3, (a >> 7) & 0xf) +
	       ac_gain_at(ac, c, 4, (b >> 4) & 7) +
	       ac_gain_at(ac, c, 5, (b >> 8) & 7);
}

/* ---------------------------------------------------------------------- */
/* Gain error of the RSSI (§3.10.2), step 16 of clean-room spec 09 §2.2              */
/* ---------------------------------------------------------------------- */

static int ac_gainerr_set(u8 chan)
{
	if (chan <= 14)
		return 0;
	if (chan <= 48)
		return 1;
	if (chan <= 64)
		return 2;
	if (chan <= 128)
		return 3;
	return 4;
}

void brcms_ac_rssi_gainerr(struct brcms_ac *ac, u16 cs)
{
	struct brcms_ac_cal *cal = &ac->cal;
	int s = ac_gainerr_set(AC_CS_CHAN(cs)), c, g;
	u16 w[AC_NCHAIN], saved, r289;
	u8 b[3];

	if (!ac->rx_tables)
		return;
	if (cal->rxgainerr_absent[s]) {					/* 1 */
		memset(ac->rssi_gainerr, 0, sizeof(ac->rssi_gainerr));
		ac_info(ac, "J4-12-A14: board gain error absent for set %d: gain errors 0\n",
			s);
		return;
	}

	saved = brcms_ac_freeze(ac);					/* 2 */
	for (c = 0; c < AC_NCHAIN; c++)
		w[c] = brcms_ac_tbl_read16(ac, ACPHY_TBL_RFSEQ,
					   AC_T7_INITGAIN + c);
	r289 = rd(ac, 0x289);
	for (c = 0; c < ac->nchains; c++) {
		ac_tblr8(ac, AC_TBL_GAIN(c), 0x08 + (w[c] & 0x7), 1, &b[0]);
		ac_tblr8(ac, AC_TBL_GAIN(c), 0x10 + ((w[c] >> 3) & 0x7), 1,
			 &b[1]);
		ac_tblr8(ac, AC_TBL_GAIN(c), 0x20 + ((w[c] >> 6) & 0xf), 1,
			 &b[2]);
		g = (s8)b[0] + (s8)b[1] + (s8)b[2] +
		    3 * ((w[c] >> 10) & 0x7) + 3 * ((w[c] >> 13) & 0x7) -
		    (r289 & 0x7f);
		if (ac_ext_lna(ac)) {					/* 3 */
			u8 e;

			ac_tblr8(ac, AC_TBL_GAIN(c),
				 rd(ac, 0x6dc + CH(c)) & 1, 1, &e);
			g += (s8)e;
		}
		ac->rssi_g[c] = g;
		ac->rssi_gainerr[c] = (s8)(cal->rxgainerr[s][c] - 2 * g - 122);	/* 4 */
	}
	brcms_ac_thaw(ac, saved);

	ac_note(ac, "J4-12-A14: set %d, 0x289 %04x: G %d %d %d dB, board error %d %d %d, gain error %d %d %d (half dB)\n",
		s, r289, ac->rssi_g[0], ac->rssi_g[1], ac->rssi_g[2],
		cal->rxgainerr[s][0], cal->rxgainerr[s][1], cal->rxgainerr[s][2],
		ac->rssi_gainerr[0], ac->rssi_gainerr[1], ac->rssi_gainerr[2]);
}

/* ---------------------------------------------------------------------- */
/* RSSI of a frame (§3.10.1)                                              */
/* ---------------------------------------------------------------------- */

/* Nearest integer of n / 4, halves away from zero */
static int ac_div4_round(int n)
{
	return n >= 0 ? (n + 2) / 4 : -((-n + 2) / 4);
}

/*
 * Board offset of a chain for the current channel (§2.3): rank of the
 * width of the channel (clean-room spec 25 §2.5 point 5), sub-band of its centre.
 */
static int ac_rssi_corr(struct brcms_ac *ac, int c)
{
	u8 ch = AC_CS_CHAN(ac->chanspec);
	u32 f = 5000 + 5 * ch;
	int sub, wk = ac_wk(ac->chanspec);

	if (!AC_CS_IS_5G(ac->chanspec))
		return ac->cal.rssicorrnorm[c][min(wk, 1)];
	if (f < 5170)
		return 0;
	sub = f < 5250 ? 1 : f < 5500 ? 2 : f < 5745 ? 3 : 4;
	return ac->cal.rssicorrnorm5g[c][3 * (sub - 1) + wk];
}

/*
 * RSSI of a received frame from its 40-byte header; rxpwr gets the value
 * of each chain. Returns 0 (and rxpwr zeroed) if the PHY words are not
 * valid. No temperature measurement runs yet: the term T is 0.
 */
s8 brcms_ac_rssi(struct brcms_ac *ac, const u8 *hdr, s8 *rxpwr)
{
	u16 prs2 = get_unaligned_le16(hdr + 0x08);
	u16 prs3 = get_unaligned_le16(hdr + 0x0a);
	u16 rs2 = get_unaligned_le16(hdr + 0x12);
	const int temp_term = 0;
	int raw[AC_NCHAIN], v, best = -128, c;
	bool any = false;

	if (!(rs2 & BIT(8))) {						/* 1 */
		memset(rxpwr, 0, AC_NCHAIN);
		return 0;
	}
	raw[0] = (s8)(prs2 >> 8);					/* 2 */
	raw[1] = (s8)(prs3 & 0xff);
	raw[2] = (s8)(prs3 >> 8);
	for (c = 0; c < AC_NCHAIN; c++) {
		v = raw[c];
		if (v)							/* 3 */
			v -= ac_div4_round(2 * ac->rssi_gainerr[c] - temp_term);
		v += ac_rssi_corr(ac, c);				/* 4 */
		v = max(v, -128);					/* 5 */
		rxpwr[c] = (s8)v;
		if (c < ac->nchains && (ac->rxchain & BIT(c))) {	/* 6: max */
			best = any ? max(best, v) : v;
			any = true;
		}
	}
	return (s8)best;
}

/* ---------------------------------------------------------------------- */
/* Read-backs of the assertions of clean-room spec 12 after the init                 */
/* ---------------------------------------------------------------------- */

void brcms_ac_rxgain_log(struct brcms_ac *ac, const char *when)
{
	struct brcms_ac_cal *cal = &ac->cal;
	bool b5 = !ac->band_2g, ok;
	u8 g[16], ix[16], lim[16], gx[16];
	u16 a, b, t7, r;
	int c, i, sum;

	if (!ac->rx_tables || !ac->chanspec)
		return;
	ac_info(ac, "J4-12: read-backs %s, channel %u\n", when,
		AC_CS_CHAN(ac->chanspec));

	for (c = 0; c < ac->nchains; c++) {
		u8 e = cal->rxgain_elnagain[ac->gset[c]][c];

		ac_tblr8(ac, AC_TBL_GAIN(c), 0, 2, g);
		ac_info(ac, "J4-12-A1: chain %d: gain table 0/1 = %d %d, board %u (set %u): %s\n",
			c, (s8)g[0], (s8)g[1], e, ac->gset[c],
			(g[0] == e && g[1] == e) ? "ok" : "DIFFER");

		r = rd(ac, 0x6f9 + CH(c));
		ac_info(ac, "J4-12-A2: chain %d: 0x6f9 %04x (bits 14:8 %u, 6:0 %u; isolation %u; bits 6:0 before the init %u): %s\n",
			c, r, (r >> 8) & 0x7f, r & 0x7f,
			cal->rxgain_trisoa[ac->gset[c]][c],
			ac->r6f9_reset[c] & 0x7f,
			((r >> 8) & 0x7f) == ((cal->rxgain_trisoa[ac->gset[c]][c] +
					       (r & 0x7f)) & 0x7f) ? "ok" : "DIFFER");

		a = rd(ac, 0x73b + CH(c));
		b = rd(ac, 0x726 + CH(c));
		ac_info(ac, "J4-12-A3: chain %d: 0x73b %04x 0x726 %04x: %s\n",
			c, a, b, (a == (b5 ? 0x2c : 0x18) && b == 0x0c) ?
			"ok" : "DIFFER");

		ac_tblr8(ac, AC_TBL_GAIN(c), 0x20, 10, g);
		ac_tblr8(ac, AC_TBL_GIDX(c), 0x20, 10, ix);
		ac_info(ac, "J4-12-A4: chain %d: mixer/TIA gains %s, indices %s the files\n",
			c,
			!memcmp(g, rxt(ac, b5 ? AC_RXT_MIXTIA_5G : AC_RXT_MIXTIA_2G), 10) ?
			"as" : "DIFFER FROM",
			!memcmp(ix, rxt(ac, b5 ? AC_RXT_MIXTIA_IDX_5G : AC_RXT_MIXTIA_IDX_2G), 10) ?
			"as" : "DIFFER FROM");

		ac_tblr8(ac, AC_TBL_GIDX(c), 0x08, 6, ix);
		ac_tblr8(ac, AC_TBL_GIDX(c), 0x10, 7, ix + 8);
		ac_tblr8(ac, AC_TBL_GAIN(c), 0x08, 6, g);
		ac_tblr8(ac, AC_TBL_GAIN(c), 0x10, 7, g + 8);
		ac_info(ac, "J4-12-A5: chain %d: LNA1 indices %u %u %u %u %u %u, LNA2 indices %u %u %u %u %u %u %u; gains rank 0 = rank 1: %s %s\n",
			c, ix[0], ix[1], ix[2], ix[3], ix[4], ix[5], ix[8],
			ix[9], ix[10], ix[11], ix[12], ix[13], ix[14],
			g[0] == g[1] ? "yes" : "NO", g[8] == g[9] ? "yes" : "NO");
	}

	ac_tblr8(ac, AC_TBL_GLIMIT, 0x08, 6, lim);
	ac_tblr8(ac, AC_TBL_GLIMIT, 0x10, 7, lim + 8);
	ac_info(ac, "J4-12-A6: table 0x0b offsets 8 and 0x10 %s %s the files\n",
		!memcmp(lim, rxt(ac, AC_RXT_LNA1_LIMITS), 6) ? "as" : "DIFFER FROM",
		!memcmp(lim + 8, rxt(ac, AC_RXT_LNA2_LIMITS), 7) ? "as" : "DIFFER FROM");

	for (c = 0; c < ac->nchains; c++) {
		u16 v[10];

		for (i = 0; i < 10; i++)
			v[i] = rd(ac, 0x6dc + i + CH(c));
		ok = !(v[0] & 1) && ((v[1] >> 2) & 3) == 1 &&
		     ((v[3] >> 2) & 3) == 1 && ((v[5] >> 2) & 3) == 2 &&
		     ((v[7] >> 2) & 3) == 2 && ((v[9] >> 2) & 3) == 2;
		ac_info(ac, "J4-12-A7: chain %d: 0x6dc..0x6e5 %04x %04x %04x %04x %04x %04x %04x %04x %04x %04x: %s\n",
			c, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8],
			v[9], ok ? "ok" : "DIFFER");

		a = v[0];
		b = v[1];
		t7 = brcms_ac_tbl_read16(ac, ACPHY_TBL_RFSEQ, AC_T7_INITGAIN + c);
		ac_info(ac, "J4-12-A8: chain %d: T7 0x%03x %04x, from 0x6dc/0x6dd %04x: %s\n",
			c, AC_T7_INITGAIN + c, t7, ac_initgain_word(a, b),
			t7 == ac_initgain_word(a, b) ? "equal" :
			((t7 & 0x3ff) == (ac_initgain_word(a, b) & 0x3ff) &&
			 ((t7 >> 10) & 7) == ((b >> 4) & 7) + 1 &&
			 ((t7 >> 13) & 7) + 1 == ((b >> 8) & 7)) ?
			"retouched by §3.5" : "DIFFER");

		ac_tblr8(ac, AC_TBL_GAIN(c), 0, 1 + (a & 1), gx);
		sum = (s8)gx[a & 1];
		ac_tblr8(ac, AC_TBL_GAIN(c), 0x08 + ((a >> 1) & 7), 1, gx);
		sum += (s8)gx[0];
		ac_tblr8(ac, AC_TBL_GAIN(c), 0x10 + ((a >> 4) & 7), 1, gx);
		sum += (s8)gx[0];
		ac_tblr8(ac, AC_TBL_GAIN(c), 0x20 + ((a >> 7) & 0xf), 1, gx);
		sum += (s8)gx[0];
		sum += 3 * ((b >> 4) & 7) + 3 * ((b >> 8) & 7);
		ac_info(ac, "J4-12-A9: chain %d: initial gain sum %d dB (target 69)%s\n",
			c, sum, sum <= 69 ? "" : " OVER 69");

		r = rd(ac, 0x6ee + CH(c));
		brcms_ac_radio_lock(ac);
		b = brcms_ac_radio_read(ac, (b5 ? 0x033 : 0x02c) + AC_RADIO_CHAIN(c));
		a = brcms_ac_radio_read(ac, 0x045 + AC_RADIO_CHAIN(c));
		brcms_ac_radio_unlock(ac);
		ac_info(ac, "J4-12-A10: chain %d: 0x6ee %04x (nb range %u, wb range %u), radio 0x%03x bits 7:4 = %u, radio 0x045 %04x\n",
			c, r, r & 3, (r >> 2) & 3, b5 ? 0x033 : 0x02c,
			(b >> 4) & 0xf, a);
	}

	{
		u16 v[8], o[8];

		for (i = 0; i < 8; i++)
			v[i] = rd(ac, brcms_ac_crs_regs[i]);
		for (i = 0; i < 4; i++) {
			o[i] = rd(ac, 0x910 + i);
			o[4 + i] = rd(ac, 0xb10 + i);
		}
		ok = true;
		for (i = 0; i < 8; i++)
			ok &= (v[i] >> 8) == 0x36 && (v[i] & 0xff) == (v[0] & 0xff);
		ac_info(ac, "J4-12-A11: 0x324.. %04x %04x %04x %04x %04x %04x %04x %04x (rank 14 = %02x, mode %d): %s; 0x910..3 %04x %04x %04x %04x 0xb10..3 %04x %04x %04x %04x\n",
			v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7],
			ac_crs_tbl(ac, ac->chanspec)[14], ac_crs_min,
			ok ? "ok" : "DIFFER", o[0], o[1], o[2], o[3], o[4],
			o[5], o[6], o[7]);
	}
	ac_info(ac, "J4-12-A12: 0x304 %04x 0x307 %04x 0x30a %04x 0x30d %04x; 0x299 %04x 0x3c1 %04x\n",
		rd(ac, 0x304), rd(ac, 0x307), rd(ac, 0x30a), rd(ac, 0x30d),
		rd(ac, 0x299), rd(ac, 0x3c1));
}
