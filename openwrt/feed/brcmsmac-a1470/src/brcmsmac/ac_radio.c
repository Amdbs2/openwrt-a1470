// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: radio 2069 rev 4 power-up and calibrations (clean-room spec 07),
 * tuning on a channel and VCO calibration (clean-room spec 08).
 *
 * Specifications: clean-room specs 07 and 08 of the a1470 project.
 * The preferred
 * registers and the channel tuning table are read from the files that
 * a1470-fwcutter extracts on the board.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define rd(ac, a)		brcms_ac_radio_read(ac, a)
#define wr(ac, a, v)		brcms_ac_radio_write(ac, a, v)
#define mod(ac, a, m, v)	brcms_ac_radio_mod(ac, a, m, v)
#define set(ac, a, b)		brcms_ac_radio_mod(ac, a, b, b)
#define clr(ac, a, b)		brcms_ac_radio_mod(ac, a, b, 0)

/* Radio registers of the calibrations (clean-room spec 07 §2.3) */
#define R2069_CAL_EN		0x8ea	/* bit 6 rcal, bit 7 cal blocks, bit 8 board option */
#define R2069_CAL_SEL		0x8ed
#define R2069_RCAL_CTL		0x40b	/* bit 0 start, bit 3 done */
#define R2069_RCAL_EN		0x548
#define R2069_RCCAL_CTL		0x410
#define R2069_RCCAL_START	0x411
#define R2069_RCCAL_TRC		0x412
#define R2069_RCCAL_DONE	0x413
#define R2069_RCCAL_CNT1	0x414
#define R2069_RCCAL_CNT2	0x415
#define R2069_RCCAL_CODE	0x416
#define R2069_RESET		0x40c	/* bit 4 */

/* VCO calibration and PLL (clean-room spec 08 §1.2) */
#define R2069_PLL_CTL_A		0x8d0
#define R2069_PLL_CTL_B		0x8e8
#define R2069_VCO_CAL1		0x8dc
#define R2069_VCO_CAL2		0x8e5
#define R2069_VCO_STATUS	0x90b
#define  R2069_VCO_DONE		0x0100

/*
 * Clean-room spec 07 §3.4 step 10.1 (revised 19/11/2026): radio 0x126,
 * mask 0x0300, value 0x0100 (bit 8 set, bit 9 cleared), not 0x0300.
 */
#define R2069_126_PU_FIELD	0x0100

/* Destinations of words 2 to 51 of a channel entry (clean-room spec 08 §3.1) */
static const u16 ac_tune_regs[50] = {
	0x8e0, 0x8e1, 0x8dd, 0x8dc, 0x8e6, 0x8e7, 0x8c4, 0x8c5, 0x8e5, 0x8eb,
	0x8d6, 0x113, 0x8db, 0x8da, 0x8d7, 0x885, 0x886, 0x887, 0x8d9, 0x8d8,
	0x8c9, 0x8ca, 0x8cc, 0x8c7, 0x8c8, 0x892, 0x894, 0x895, 0x896, 0x897,
	0x899, 0x89a, 0x89b, 0x89c, 0x112, 0x629, 0x65b, 0x65e, 0x668, 0x11a,
	0x11b, 0x719, 0x630, 0x65c, 0x662, 0x66d, 0x893, 0x145, 0x146, 0x723,
};

bool brcms_ac_diag = true;
module_param_named(ac_j3_diag, brcms_ac_diag, bool, 0644);
MODULE_PARM_DESC(ac_j3_diag,
		 "AC cores: read back registers inside the J3 sequences (clean-room specs 07 A4, 08 A3)");

/* ---------------------------------------------------------------------- */
/* Power-up of the 2069 (clean-room spec 07 §3.4)                                     */
/* ---------------------------------------------------------------------- */

static void ac_radio_pref_regs(struct brcms_ac *ac)
{
	const u8 *p = ac->tbl[AC_TBL_RADIO_PREF]->data;
	unsigned int bad = 0, n = 0;
	u16 a, v, r;

	for (; (a = get_unaligned_le16(p)) != 0xffff; p += 4, n++)
		wr(ac, a, get_unaligned_le16(p + 2));

	if (!brcms_ac_diag)
		return;
	/* A4: read back; broadcast (0x600) addresses are read on each chain */
	for (p = ac->tbl[AC_TBL_RADIO_PREF]->data;
	     (a = get_unaligned_le16(p)) != 0xffff; p += 4) {
		v = get_unaligned_le16(p + 2);
		if ((a & 0xe00) == 0x600) {
			int c;

			for (c = 0; c < ac->nchains; c++) {
				u16 ca = (a & ~0xe00) | AC_RADIO_CHAIN(c);

				r = rd(ac, ca);
				if (r != v) {
					bad++;
					ac_info(ac, "J3-07-A4: radio %03x (chain %d of %03x) reads %04x, wrote %04x (bits %04x differ)\n",
						ca, c, a, r, v, r ^ v);
				}
			}
		} else if ((r = rd(ac, a)) != v) {
			bad++;
			ac_info(ac, "J3-07-A4: radio %03x reads %04x, wrote %04x (bits %04x differ)\n",
				a, r, v, r ^ v);
		}
	}
	ac_info(ac, "J3-07-A4: %u preferred radio registers written, %u read-backs differ\n",
		n, bad);
}

static void ac_radio_pwrup(struct brcms_ac *ac)
{
	u16 a, b;
	int c;

	a = brcms_ac_phy_read(ac, 0x728);				/* 1 */
	b = brcms_ac_phy_read(ac, ACPHY_RFCTL_CMD) & 0xfc38;

	brcms_ac_phy_write(ac, 0x415, 0);				/* 2 */
	brcms_ac_phy_write(ac, 0x40e, 0);
	brcms_ac_phy_write(ac, 0x40c, 0x2000);
	brcms_ac_phy_write(ac, ACPHY_RFCTL_CMD, b);
	brcms_ac_phy_write(ac, 0x417, 0);
	brcms_ac_phy_write(ac, 0x416, 0xd);
	brcms_ac_phy_write(ac, 0x728, a & ~(BIT(7) | BIT(8) | BIT(15)));	/* 3 */
	brcms_ac_phy_mod(ac, 0x720, BIT(7) | BIT(8), BIT(7) | BIT(8));	/* 4 */
	brcms_ac_phy_write(ac, ACPHY_RFCTL_CMD, b);			/* 5 */
	brcms_ac_phy_write(ac, ACPHY_RFCTL_CMD, b | BIT(0));
	udelay(1);
	brcms_ac_phy_write(ac, ACPHY_RFCTL_CMD, b);

	if (ac->cal.boardflags2 & BIT(1))				/* 6 */
		set(ac, R2069_CAL_EN, BIT(8));

	ac_radio_pref_regs(ac);						/* 7 */

	set(ac, 0x96b, BIT(11));					/* 8 */
	set(ac, 0x96b, BIT(14));
	set(ac, 0x96c, BIT(11));
	set(ac, 0x96b, BIT(15));
	set(ac, 0x96b, BIT(12));
	set(ac, 0x96b, BIT(2));

	set(ac, 0x407, BIT(1));						/* 9 */
	set(ac, 0x55e, BIT(4));

	for (c = 0; c < AC_NCHAIN; c++) {				/* 10 */
		u16 o = AC_RADIO_CHAIN(c);

		mod(ac, 0x126 + o, 0x0300, R2069_126_PU_FIELD);
		mod(ac, 0x127 + o, 0x0003, 2);
		clr(ac, 0x06f + o, BIT(2));
		clr(ac, 0x06f + o, BIT(0));
		clr(ac, 0x06f + o, BIT(1));
		clr(ac, 0x065 + o, BIT(0));
	}

	clr(ac, R2069_RESET, BIT(4));					/* 11 */
	brcms_ac_phy_write(ac, ACPHY_RFCTL_CMD, b | BIT(1) | BIT(2));
	udelay(100);
	set(ac, R2069_RESET, BIT(4));

	/* 12, 13: from A as read at step 1 (bit 15 kept), not the step 3 word */
	brcms_ac_phy_write(ac, 0x417, 0xd);				/* 12 */
	brcms_ac_phy_write(ac, ACPHY_RFCTL_CMD, b | BIT(1));
	brcms_ac_phy_write(ac, 0x728, a | BIT(7) | BIT(8));
	udelay(100);

	brcms_ac_phy_write(ac, 0x417, 4);				/* 13 */
	brcms_ac_phy_write(ac, 0x728, a & ~BIT(8));
}

/* Resistor calibration (clean-room spec 07 §3.5) */
static void ac_rcal(struct brcms_ac *ac)
{
	u16 v = 0;
	int i;

	set(ac, R2069_CAL_EN, BIT(6));					/* 1 */
	set(ac, R2069_CAL_EN, BIT(7));
	mod(ac, R2069_CAL_SEL, 0x0600, 0);				/* 2 */
	mod(ac, R2069_CAL_SEL, 0x1800, 0);
	set(ac, R2069_RCAL_EN, BIT(0));					/* 3 */
	for (i = 0x549; i <= 0x54c; i++)
		wr(ac, i, 0);
	clr(ac, R2069_RCAL_CTL, BIT(0));				/* 4 */
	udelay(1);
	set(ac, R2069_RCAL_CTL, BIT(0));

	for (i = 0; i < 100; i++) {					/* 5 */
		udelay(10);
		if (rd(ac, R2069_RCAL_CTL) & BIT(3))
			break;
	}
	v = rd(ac, R2069_RCAL_CTL);					/* 6 */

	clr(ac, R2069_RCAL_EN, BIT(0));					/* 7 */
	clr(ac, R2069_CAL_EN, BIT(6));
	clr(ac, R2069_CAL_EN, BIT(7));
	clr(ac, R2069_RCAL_CTL, BIT(0));

	if (i < 100)
		ac_info(ac, "J3-07-A5: rcal done after %d reads, 0x40b = %04x\n",
			i + 1, v);
	else
		ac_warn(ac, "J3-07-A5: rcal TIMED OUT after 100 reads (1 ms), 0x40b = %04x\n",
			v);
}

/* RC calibration, three passes (clean-room spec 07 §3.6) */
static void ac_rccal(struct brcms_ac *ac)
{
	static const struct {
		u8 b12, f43, f15_8;
		u16 trc;
	} pass[3] = {
		{ 1, 0, 0x1c, 0x14a },
		{ 0, 2, 0x70, 0x101 },
		{ 0, 1, 0x40, 0x11a },
	};
	u16 c1 = 0, c2 = 0, code;
	int p, i, c;

	set(ac, R2069_CAL_EN, BIT(7));
	mod(ac, R2069_CAL_SEL, 0x0600, 2 << 9);

	for (p = 0; p < 3; p++) {
		mod(ac, R2069_RCCAL_CTL, BIT(12), pass[p].b12 << 12);	/* 1 */
		mod(ac, R2069_RCCAL_CTL, 0x0018, pass[p].f43 << 3);
		mod(ac, R2069_RCCAL_START, 0xff00, pass[p].f15_8 << 8);
		wr(ac, R2069_RCCAL_TRC, pass[p].trc);

		if (p == 2)						/* 2 */
			for (c = 0; c < ac->nchains; c++) {
				clr(ac, 0x11d + AC_RADIO_CHAIN(c), BIT(2));
				set(ac, 0x171 + AC_RADIO_CHAIN(c), BIT(13));
			}

		clr(ac, R2069_RCCAL_CTL, BIT(0));			/* 3 */
		udelay(1);
		set(ac, R2069_RCCAL_CTL, BIT(0));
		udelay(35);
		set(ac, R2069_RCCAL_START, BIT(0));			/* 4 */

		for (i = 0; i < 100; i++) {				/* 5 */
			udelay(100);
			if (rd(ac, R2069_RCCAL_DONE) & BIT(4))
				break;
		}
		clr(ac, R2069_RCCAL_START, BIT(0));			/* 6 */

		if (i == 100) {						/* 7 */
			ac_warn(ac, "J3-07-A6: RC calibration pass %d TIMED OUT after 100 reads (10 ms)\n",
				p);
		} else if (p == 0) {
			c1 = rd(ac, R2069_RCCAL_CNT1);
			c2 = rd(ac, R2069_RCCAL_CNT2);
			ac->rccal_res0 = (((int)c2 - (int)c1) * 0xc1 / 256) & 0xff;
			ac_info(ac, "J3-07-A6: RC pass 0 done after %d reads: counts %u then %u, result 0x%02x\n",
				i + 1, c1, c2, ac->rccal_res0);
		} else if (p == 1) {
			code = rd(ac, R2069_RCCAL_CODE) & 0x1f;
			for (c = 0; c < ac->nchains; c++) {
				mod(ac, 0x126 + AC_RADIO_CHAIN(c), 0x1f, code);
				mod(ac, 0x043 + AC_RADIO_CHAIN(c), 0x1f, code);
			}
			ac_info(ac, "J3-07-A6: RC pass 1 done after %d reads: code 0x%02x\n",
				i + 1, code);
		} else {
			ac->rccal_code2 = (rd(ac, R2069_RCCAL_CODE) >> 5) & 0x1f;
			for (c = 0; c < ac->nchains; c++)
				clr(ac, 0x171 + AC_RADIO_CHAIN(c), BIT(13));
			ac_info(ac, "J3-07-A6: RC pass 2 done after %d reads: code 0x%02x\n",
				i + 1, ac->rccal_code2);
		}

		clr(ac, R2069_RCCAL_CTL, BIT(0));			/* 8 */
	}

	clr(ac, R2069_CAL_EN, BIT(7));

	if (brcms_ac_diag) {
		u16 r126[AC_NCHAIN] = {}, r043[AC_NCHAIN] = {}, r171[AC_NCHAIN] = {};

		for (c = 0; c < ac->nchains && c < AC_NCHAIN; c++) {
			r126[c] = rd(ac, 0x126 + AC_RADIO_CHAIN(c));
			r043[c] = rd(ac, 0x043 + AC_RADIO_CHAIN(c));
			r171[c] = rd(ac, 0x171 + AC_RADIO_CHAIN(c));
		}
		ac_info(ac, "J3-07-A7: 0x126/0x326/0x526 %04x %04x %04x, 0x043/0x243/0x443 %04x %04x %04x, 0x171/0x371/0x571 %04x %04x %04x\n",
			r126[0], r126[1], r126[2], r043[0], r043[1], r043[2],
			r171[0], r171[1], r171[2]);
	}
}

void brcms_ac_radio_log(struct brcms_ac *ac, const char *tag)
{
	u16 rev, id, ea, r40c, r96b, r96c;

	brcms_ac_radio_lock(ac);
	rev = rd(ac, AC_RADIO_REV);
	id = rd(ac, AC_RADIO_ID);
	ea = rd(ac, R2069_CAL_EN);
	r40c = rd(ac, R2069_RESET);
	r96b = rd(ac, 0x96b);
	r96c = rd(ac, 0x96c);
	brcms_ac_radio_unlock(ac);

	ac_info(ac, "%s: PHY 0x408 %04x 0x416 %04x 0x417 %04x 0x720 %04x %04x %04x 0x721 %04x %04x %04x\n",
		tag, brcms_ac_phy_read(ac, ACPHY_RFCTL_CMD),
		brcms_ac_phy_read(ac, 0x416), brcms_ac_phy_read(ac, 0x417),
		brcms_ac_phy_read(ac, 0x720), brcms_ac_phy_read(ac, 0x920),
		brcms_ac_phy_read(ac, 0xb20), brcms_ac_phy_read(ac, 0x721),
		brcms_ac_phy_read(ac, 0x921), brcms_ac_phy_read(ac, 0xb21));
	ac_info(ac, "%s: radio rev %04x id %04x, 0x8ea %04x 0x40c %04x 0x96b %04x 0x96c %04x\n",
		tag, rev, id, ea, r40c, r96b, r96c);
}

/* Radio on (clean-room spec 07 §3.3) */
void brcms_ac_radio_on(struct brcms_ac *ac)
{
	if (ac->radio_on)
		return;

	bcma_read32(ac->core, AC_D11_MACCONTROL);			/* 1 */
	brcms_ac_mac_suspend(ac);					/* 2 */
	ac_radio_pwrup(ac);						/* 3 */
	ac->radio_on = true;

	if (!(ac->cal.boardflags3 & (BIT(3) | BIT(13))))		/* 4 */
		ac_rcal(ac);
	else
		ac_info(ac, "rcal skipped (boardflags3 %04x)\n",
			ac->cal.boardflags3);
	ac_rccal(ac);							/* 5 */

	if (ac->phy_inited) {						/* 6 */
		brcms_ac_phy_por(ac);
		brcms_ac_phy_chanspec(ac, ac->chanspec, false);
	}
	brcms_ac_mac_enable(ac);					/* 7 */
}

/* AFE/ADC calibration (clean-room spec 07 §3.7) */
void brcms_ac_afecal(struct brcms_ac *ac)
{
	u16 s739, s73a, s725, v, a, b, p;
	int c, i;

	set(ac, R2069_CAL_EN, BIT(7));					/* 1 */
	for (c = 0; c < ac->nchains; c++) {				/* 2 */
		if (!(ac->rxchain & BIT(c)))
			continue;
		p = AC_PHY_CHAIN(c);
		s739 = brcms_ac_phy_read(ac, 0x739 + p);
		s73a = brcms_ac_phy_read(ac, 0x73a + p);
		s725 = brcms_ac_phy_read(ac, 0x725 + p);
		brcms_ac_phy_mod(ac, 0x739 + p, BIT(7), BIT(7));
		brcms_ac_phy_mod(ac, 0x725 + p, BIT(2), BIT(2));
		clr(ac, 0x121 + AC_RADIO_CHAIN(c), BIT(12));
		udelay(100);
		set(ac, 0x121 + AC_RADIO_CHAIN(c), BIT(12));
		v = rd(ac, 0x122 + AC_RADIO_CHAIN(c));
		wr(ac, 0x122 + AC_RADIO_CHAIN(c), v | 0xf);
		a = b = 0;
		for (i = 0; i < 10; i++) {
			udelay(10);
			a = rd(ac, 0x144 + AC_RADIO_CHAIN(c));
			b = rd(ac, 0x144 + AC_RADIO_CHAIN(c));
			if ((a & BIT(1)) && (b & BIT(0)))
				break;
		}
		wr(ac, 0x122 + AC_RADIO_CHAIN(c), v & ~0xf);
		brcms_ac_phy_write(ac, 0x725 + p, s725);
		brcms_ac_phy_write(ac, 0x739 + p, s739);
		brcms_ac_phy_write(ac, 0x73a + p, s73a);

		if (i < 10)
			ac_info(ac, "J3-07-A8: afecal chain %d done after %d reads (0x144: %04x %04x)\n",
				c, i + 1, a, b);
		else
			ac_warn(ac, "J3-07-A8: afecal chain %d TIMED OUT after 10 reads (0x144: %04x %04x)\n",
				c, a, b);
		if (brcms_ac_diag)
			ac_info(ac, "J3-07-A8: chain %d: radio 0x122 %04x, PHY 0x725 %04x/%04x 0x739 %04x/%04x 0x73a %04x/%04x (now/before)\n",
				c, rd(ac, 0x122 + AC_RADIO_CHAIN(c)),
				brcms_ac_phy_read(ac, 0x725 + p), s725,
				brcms_ac_phy_read(ac, 0x739 + p), s739,
				brcms_ac_phy_read(ac, 0x73a + p), s73a);
	}
	clr(ac, R2069_CAL_EN, BIT(7));					/* 3 */
}

/* ---------------------------------------------------------------------- */
/* Tuning (clean-room spec 08 §2.3 to §2.6)                                           */
/* ---------------------------------------------------------------------- */

/* Loop filter of the PLL in 5 GHz (clean-room spec 08 §2.4) */
static void ac_loop_filter_5g(struct brcms_ac *ac)
{
	mod(ac, 0x8c9, 0xff00, 0);
	mod(ac, 0x8c9, 0x00ff, 2);
	wr(ac, 0x8ca, 2);
	mod(ac, 0x8cc, 0x00ff, 2);
	mod(ac, 0x8cc, 0xff00, 0xff00);
	wr(ac, 0x8c7, 0xffff);
	wr(ac, 0x8c8, 0xffff);
}

/* Start of the VCO calibration (clean-room spec 08 §2.5); does not wait */
static void ac_vco_start(struct brcms_ac *ac)
{
	u16 st;

	clr(ac, R2069_VCO_CAL2, BIT(14));				/* 1 */
	clr(ac, R2069_PLL_CTL_A, BIT(0));				/* 2 */
	clr(ac, R2069_PLL_CTL_B, BIT(6));				/* 3 */
	clr(ac, R2069_VCO_CAL1, BIT(13));				/* 4 */
	st = brcms_ac_diag ? rd(ac, R2069_VCO_STATUS) : 0;			/* (08 §6) */
	udelay(11);							/* 5 */
	set(ac, R2069_PLL_CTL_A, BIT(0));				/* 6 */
	set(ac, R2069_PLL_CTL_B, BIT(6));				/* 7 */
	udelay(1);							/* 8 */
	set(ac, R2069_VCO_CAL1, BIT(13));				/* 9 */

	if (brcms_ac_diag)
		ac_info(ac, "J3-08-A6: 0x8d0 %04x 0x8e8 %04x 0x8dc %04x 0x8e5 %04x; 0x90b was %04x before the start\n",
			rd(ac, R2069_PLL_CTL_A), rd(ac, R2069_PLL_CTL_B),
			rd(ac, R2069_VCO_CAL1), rd(ac, R2069_VCO_CAL2), st);
}

/*
 * Radio part of a tune (clean-room spec 08 §2.3, 2.4, 2.5): entry written, channel 4
 * fix, 0x645, loop filter in 5 GHz, 0x723, VCO calibration started.
 */
void brcms_ac_radio_tune(struct brcms_ac *ac, const u8 *e, bool band5g)
{
	u8 chan = brcms_ac_chan_word(e, 0);
	unsigned int bad = 0;
	u16 r, r2;
	int i;

	for (i = 0; i < ARRAY_SIZE(ac_tune_regs); i++)			/* 1 */
		wr(ac, ac_tune_regs[i], brcms_ac_chan_word(e, 2 + i));

	if (brcms_ac_diag) {
		for (i = 0; i < ARRAY_SIZE(ac_tune_regs); i++) {
			u16 a = ac_tune_regs[i], w = brcms_ac_chan_word(e, 2 + i);

			/* broadcast addresses are read back on chain 0 */
			if ((a & 0xe00) == 0x600)
				a &= ~0xe00;
			r = rd(ac, a);
			if (r != w) {
				if (bad < 8) {
					udelay(10);
					r2 = rd(ac, a);
					ac_info(ac, "J3-08-A3: radio %03x reads %04x, wrote %04x (bits %04x differ), %04x 10 us later\n",
						a, r, w, r ^ w, r2);
				}
				bad++;
			}
		}
		ac_info(ac, "J3-08-A3: channel %u: 50 registers written, %u read-backs differ\n",
			chan, bad);
	}

	if (chan == 4) {						/* 2 */
		wr(ac, 0x8d6, 0x0ce4);
		mod(ac, 0x8ec, 0x0070, 5 << 4);
	}
	mod(ac, 0x645, 0x7000, 7 << 12);				/* 3 */
	if (band5g)							/* 4 */
		ac_loop_filter_5g(ac);
	wr(ac, 0x723, 0x83e0);						/* 5 */
	ac_vco_start(ac);						/* 6 */
}

/* Wait for the end of the VCO calibration: criterion of J3 (clean-room spec 08 §2.6) */
void brcms_ac_vco_wait(struct brcms_ac *ac)
{
	u16 v = 0;
	int i;

	for (i = 0; i < 100; i++) {
		udelay(10);
		v = rd(ac, R2069_VCO_STATUS);
		if (v & R2069_VCO_DONE)
			break;
	}
	ac->vco_status = v;
	ac->vco_done = i < 100;
	ac->vco_reads = ac->vco_done ? i + 1 : 100;
	if (!ac->vco_done)
		ac_warn(ac, "J3-08-A7: VCO calibration NOT done after 100 reads (0x90b = %04x)\n",
			v);
}
