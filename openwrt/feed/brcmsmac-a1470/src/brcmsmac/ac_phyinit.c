// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: AC-PHY rev 1 attach reads and init (clean-room spec 06), channel
 * change in 20 MHz on the PHY side and around it (clean-room spec 09).
 *
 * Specifications: clean-room specs 06 and 09 of
 * the a1470 project. Data blocks (catalogue, RF sequences,
 * spatial expansion, resamplers, TSSI references, TX gains, front end
 * table) are read from the files that a1470-fwcutter extracts on the
 * board; the register values below are the interface facts of the specs.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/slab.h>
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
#define clr(ac, a, b)		brcms_ac_phy_mod(ac, a, b, 0)

#define T7			ACPHY_TBL_RFSEQ

/* Analog starting values (clean-room spec 06 §2.3) */
#define AC_FILT_MULT_DEF	0x80
#define AC_RC_MULT_DEF		0x80
#define AC_DACBUF_DEF		0x0c
#define AC_ED_ENABLE		0x0fff

static bool ac_have_pmu(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = &ac->bus->drv_cc;

	return cc->core && cc->pmu.core &&
	       (cc->capabilities & BCMA_CC_CAP_PMU);
}

static u32 ac_regctl0(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = &ac->bus->drv_cc;

	if (!ac_have_pmu(ac))
		return 0;
	bcma_pmu_write32(cc, BCMA_CC_PMU_REGCTL_ADDR, 0);
	bcma_pmu_read32(cc, BCMA_CC_PMU_REGCTL_ADDR);
	return bcma_pmu_read32(cc, BCMA_CC_PMU_REGCTL_DATA);
}

/* ---------------------------------------------------------------------- */
/* Attach (clean-room spec 06 §2)                                                     */
/* ---------------------------------------------------------------------- */

/*
 * Reads that follow the identification (clean-room spec 06 §2.1), and the board data
 * defaults of §2.2 when the calibration could not be read.
 */
void brcms_ac_phy_attach_reads(struct brcms_ac *ac)
{
	static const u16 regs[10] = {
		0x739, 0x73a, 0x725, 0x729, 0x721, 0x728, 0x720, 0x408, 0x417,
		0x416,
	};
	struct brcms_ac_cal *cal = &ac->cal;
	u16 again[10];
	bool stable = true, all0 = true, all1 = true;
	u8 mask = (1 << ac->nchains) - 1;
	int i;

	for (i = 0; i < 10; i++)					/* 1 */
		ac->attach_regs[i] = rd(ac, regs[i]);
	for (i = 0; i < 10; i++) {
		again[i] = rd(ac, regs[i]);
		stable &= again[i] == ac->attach_regs[i];
		all0 &= !ac->attach_regs[i];
		all1 &= ac->attach_regs[i] == 0xffff;
	}
	ac_info(ac, "J3-06-A1: rest values 739 %04x 73a %04x 725 %04x 729 %04x 721 %04x 728 %04x 720 %04x 408 %04x 417 %04x 416 %04x: %s%s\n",
		ac->attach_regs[0], ac->attach_regs[1], ac->attach_regs[2],
		ac->attach_regs[3], ac->attach_regs[4], ac->attach_regs[5],
		ac->attach_regs[6], ac->attach_regs[7], ac->attach_regs[8],
		ac->attach_regs[9], stable ? "stable" : "UNSTABLE",
		(all0 || all1) ? ", ALL 0 OR ALL FFFF" : "");

	if (ac->bus->drv_cc.core)					/* 2 */
		ac_info(ac, "ALP clock %u Hz\n",
			bcma_chipco_get_alp_clock(&ac->bus->drv_cc));

	if (!cal->nvars) {						/* 3, 5 */
		cal->subband5gver = 4;
		cal->cckdigfilttype = 1;
		ac_warn(ac, "J3: no calibration: board data defaults of clean-room spec 06 §2.2 (femctrl 0, boardflags 0)\n");
	}
	ac->txchain = (cal->txchain ? cal->txchain : mask) & mask;
	ac->rxchain = (cal->rxchain ? cal->rxchain : mask) & mask;

	/* 6: chip OTP word 0x10, read method not specified */
	ac_info(ac, "J3: OTP word 0x10 not read (clean-room spec 06 §2.1 step 6, read method not specified)\n");

	ac->filt_mult = AC_FILT_MULT_DEF;
	ac->rc_mult = AC_RC_MULT_DEF;
	ac->dacbuf = AC_DACBUF_DEF;
	ac->ed_enable = AC_ED_ENABLE;
	ac->rccal_res0 = 0x80;		/* fallbacks of clean-room spec 07 §3.6 */
	ac->rccal_code2 = 0x0c;
}

/* ---------------------------------------------------------------------- */
/* Carrier detection (clean-room spec 06 §3.7, §3.8)                                  */
/* ---------------------------------------------------------------------- */

void brcms_ac_resetcca(struct brcms_ac *ac)
{
	u16 v;

	brcms_ac_ioctl(ac, AC_IOCTL_FGC, AC_IOCTL_FGC);			/* 1 */
	bcma_write16(ac->core, AC_D11_PSM_PHY_HDR_PARAM, 6);		/* 2 */
	v = rd(ac, ACPHY_BBCFG);					/* 3 */
	wr(ac, ACPHY_BBCFG, v | ACPHY_BBCFG_RSTCCA);
	udelay(100);							/* 4 */
	wr(ac, ACPHY_BBCFG, v & ~ACPHY_BBCFG_RSTCCA);			/* 5 */
	bcma_write16(ac->core, AC_D11_PSM_PHY_HDR_PARAM, 2);		/* 6 */
	brcms_ac_ioctl(ac, AC_IOCTL_FGC, 0);				/* 7 */
	udelay(2);							/* 8 */
}

static const u16 ac_ofdm_det_regs[4] = { 0x2ed, 0x2f1, 0x2f5, 0x2f9 };

void brcms_ac_carrier_hold(struct brcms_ac *ac, bool enter)
{
	int i, c;

	if (enter) {
		if (ac->cs_hold++)
			return;
		mod(ac, ACPHY_CLASSCTL, 0x7, 4);			/* 1 */
		for (i = 0; i < 4; i++)					/* 2 */
			clr(ac, ac_ofdm_det_regs[i], BIT(4));
		for (c = 0; c < ac->nchains; c++)			/* 3 */
			set(ac, 0x6d4 + AC_PHY_CHAIN(c), BIT(14));
		wr(ac, ACPHY_ED_ENABLE, 0);				/* 4 */
		brcms_ac_resetcca(ac);					/* 5 */
		return;
	}

	if (--ac->cs_hold)
		return;
	mod(ac, ACPHY_CLASSCTL, 0x7, ac->band_2g ? 7 : 6);		/* 1 */
	for (i = 0; i < 4; i++)						/* 2 */
		set(ac, ac_ofdm_det_regs[i], BIT(4));
	for (c = 0; c < ac->nchains; c++)				/* 3 */
		clr(ac, 0x6d4 + AC_PHY_CHAIN(c), BIT(14));
	wr(ac, ACPHY_ED_ENABLE, ac->ed_enable);				/* 4 */
}

/* ---------------------------------------------------------------------- */
/* Power-on settings and catalogue (clean-room spec 06 §3.4)                          */
/* ---------------------------------------------------------------------- */

/*
 * Read back one catalogue row and compare it with the file (clean-room spec 06 A3):
 * number of differing entries, first and last one. raw: same context as
 * the catalogue write (no framing of its own).
 */
static void ac_check_row(struct brcms_ac *ac, const char *when, int row,
			 bool raw)
{
	const struct brcms_ac_init_row *r = &ac->init_rows[row];
	unsigned int sz = r->width / 8, i, ndiff = 0, first = 0, last = 0;
	u32 got = 0, want = 0;
	u8 *buf;

	buf = kmalloc(r->n * sz, GFP_KERNEL);
	if (!buf)
		return;
	if (raw)
		brcms_ac_tbl_read_raw(ac, r->id, r->offset, r->width, r->n, buf);
	else
		brcms_ac_tbl_read(ac, r->id, r->offset, r->width, r->n, buf);
	for (i = 0; i < r->n; i++) {
		if (!memcmp(buf + i * sz, r->data + i * sz, sz))
			continue;
		if (!ndiff++)
			first = i;
		last = i;
	}
	if (!ndiff) {
		ac_info(ac, "J3-06-A3 (%s): table %02x (%u x %u bits) as in the file\n",
			when, r->id, r->n, r->width);
	} else {
		for (i = 0; i < sz; i++) {
			got |= (u32)buf[first * sz + i] << (8 * i);
			want |= (u32)r->data[first * sz + i] << (8 * i);
		}
		ac_info(ac, "J3-06-A3 (%s): table %02x (%u x %u bits) DIFFERS FROM the file: %u entries, %u to %u; entry %u reads %x, file %x\n",
			when, r->id, r->n, r->width, ndiff, first, last, first,
			got, want);
	}
	kfree(buf);
}

static void ac_load_catalogue(struct brcms_ac *ac)
{
	const struct brcms_ac_init_row *r;
	int i;

	for (i = 0; i < AC_INIT_ROWS; i++) {
		r = &ac->init_rows[i];
		brcms_ac_tbl_write_raw(ac, r->id, r->offset, r->width, r->n,
				       r->data);
	}
	ac->phy_init_por = false;
	ac_info(ac, "J3: catalogue of %d tables written (clean-room spec 06 §4.1)\n",
		AC_INIT_ROWS);
	ac_check_row(ac, "after the catalogue", 0, true);
	ac_check_row(ac, "after the catalogue", 1, true);
	ac_check_row(ac, "after the catalogue", 3, true);
}

void brcms_ac_phy_por(struct brcms_ac *ac)
{
	static const u16 zero[] = {
		0x173e, 0x1725, 0x1722, 0x1723, 0x1724, 0x1725, 0x1726, 0x1727,
		0x1750,
	};
	u16 saved, before;
	int i;

	wr(ac, 0x410, 0x77);						/* 1 */
	for (i = 0; i < ARRAY_SIZE(zero); i++)				/* 2 */
		wr(ac, zero[i], 0);
	wr(ac, 0x1728, 0x0080);						/* 3 */
	wr(ac, 0x1720, 0x0180);
	wr(ac, 0x1729, 0);						/* 4 */
	wr(ac, 0x1721, 0x5000);
	wr(ac, 0x173a, rd(ac, 0x73a) | BIT(8));				/* 5 */
	wr(ac, 0x1725, rd(ac, 0x725) | BIT(10));			/* 6 */
	before = rd(ac, ACPHY_RXFE_CTL);
	saved = brcms_ac_freeze(ac);					/* 7 */
	if (ac->phy_init_por)						/* 8 */
		ac_load_catalogue(ac);
	brcms_ac_thaw(ac, saved);					/* 9 */
	wr(ac, 0x1645, 0x025c);						/* 10 */
	if (ac->cal.boardflags3 & BIT(7))				/* 11 */
		ac_warn(ac, "boardflags3 bit 7: host flag word 1 bit 7 not set (clean-room spec 06 §3.4 step 11, not done)\n");

	if (!brcms_ac_diag)
		return;
	ac_info(ac, "J3-06-A6: 0x410 = %04x\n", rd(ac, 0x410));
	for (i = 0; i < ac->nchains; i++) {
		u16 o = AC_PHY_CHAIN(i);

		ac_info(ac, "J3-06-A7/A8: chain %d: 0x%03x %04x 0x%03x %04x 0x%03x %04x 0x%03x %04x, 0x%03x %04x 0x%03x %04x\n",
			i, 0x720 + o, rd(ac, 0x720 + o), 0x728 + o,
			rd(ac, 0x728 + o), 0x721 + o, rd(ac, 0x721 + o),
			0x645 + o, rd(ac, 0x645 + o), 0x73a + o,
			rd(ac, 0x73a + o), 0x725 + o, rd(ac, 0x725 + o));
	}
	ac_info(ac, "J3-06-A9: 0x19e bit 1 = %u (was %u before step 7)\n",
		!!(rd(ac, ACPHY_RXFE_CTL) & ACPHY_RXFE_FREEZE),
		!!(before & ACPHY_RXFE_FREEZE));
}

/* ---------------------------------------------------------------------- */
/* Registers and tables of each PHY reset (clean-room spec 06 §3.5, §3.6)             */
/* ---------------------------------------------------------------------- */

static void ac_reset_regs(struct brcms_ac *ac)
{
	static const u16 b5[4] = { 0x2f1, 0x2ed, 0x2f9, 0x2f5 };
	static const u16 lo55[4] = { 0x2ef, 0x2eb, 0x2f7, 0x2f3 };
	int i;

	set(ac, ACPHY_RXFE_CTL, 0x01c0);				/* 1 */
	if (ac->band_2g)						/* 2 */
		wr(ac, 0x3c4, 0x0668);
	set(ac, ACPHY_RXFE_CTL, BIT(9));				/* 3 */
	mod(ac, ACPHY_RXFE_CTL, 0x003c, 4 << 2);			/* 4 */
	wr(ac, 0x1f2, 200);						/* 5 */
	wr(ac, 0x026, 0x92);						/* 6 */
	wr(ac, 0x1ed, 0x50);						/* 7 */
	wr(ac, 0x025, 0x30);
	brcms_ac_ioctl(ac, AC_IOCTL_MPCLKE, AC_IOCTL_MPCLKE);		/* 8 */
	clr(ac, 0x40f, BIT(9));						/* 9 */
	for (i = 0; i < 4; i++)						/* 10 */
		clr(ac, b5[i], BIT(5));
	for (i = 0; i < 4; i++)						/* 11 */
		mod(ac, lo55[i], 0x00ff, 0x55);
	wr(ac, 0x400, 0);						/* 12 */
	clr(ac, 0x1ca, BIT(12));					/* 13 */
	brcms_ac_resetcca(ac);						/* 14 */
	set(ac, 0x072, BIT(2));						/* 15 */
	clr(ac, 0x1b0, BIT(5));						/* 16 */
	set(ac, 0x1b1, BIT(12));
	clr(ac, 0x1b6, BIT(15));
	for (i = 0; i < AC_NCHAIN; i++) {				/* 17 */
		set(ac, 0x690 + AC_PHY_CHAIN(i), BIT(9));
		set(ac, 0x690 + AC_PHY_CHAIN(i), BIT(10));
	}
	wr(ac, 0x1e6, 0x30);						/* 18 */
	mod(ac, 0x2d1, 0x00f0, 4 << 4);					/* 19 */
	mod(ac, 0x2d1, 0x0f00, 4 << 8);
	/* 20: hardware interference mitigation, outside the lot */
}

/* 25-bit word of table 7 split over a low and a high entry (06 §3.6, 09 §2.4.1) */
static u32 ac_t7_get25(struct brcms_ac *ac, u16 lo, u16 hi)
{
	u32 l = brcms_ac_tbl_read16(ac, T7, lo);
	u32 h = brcms_ac_tbl_read16(ac, T7, hi);

	return l | (h & 0x1ff) << 16;
}

static void ac_t7_put25(struct brcms_ac *ac, u16 lo, u16 hi, u32 v)
{
	brcms_ac_tbl_write16(ac, T7, lo, v & 0xffff);
	brcms_ac_tbl_write16(ac, T7, hi, (v >> 16) & 0x1ff);
}

/* Table 7 offsets set to 0x20 on each reset (clean-room spec 06 §3.6 step 10, A13) */
static const u16 t20_offs[6] = { 0x3c6, 0x3c7, 0x3d6, 0x3d7, 0x3e6, 0x3e7 };

/* TX analog filter word of chain c, state e (clean-room spec 09 §2.4.1) */
#define AC_TXF_LO(c, e)		(0x142 + 0x10 * (c) + (e))
#define AC_TXF_HI(c, e)		(0x362 + 0x10 * (c) + (e))

/* Front end table, femctrl 3 (clean-room spec 09 §2.6) */
static void ac_fem_table(struct brcms_ac *ac)
{
	struct brcms_ac_cal *cal = &ac->cal;
	u8 variant = cal->boardflags3 & 0x7;
	u16 saved;

	if (cal->femctrl == 0) {
		ac_info(ac, "J3: femctrl 0: no front end table\n");
		return;
	}
	if (cal->femctrl != 3 || variant != 2 || (cal->boardflags3 & BIT(8))) {
		ac_err(ac, "J3: front end femctrl %u variant %u (boardflags3 %04x) not supported: only femctrl 3 variant 2 (clean-room spec 09 §2.6)\n",
		       cal->femctrl, variant, cal->boardflags3);
		return;
	}

	saved = brcms_ac_freeze(ac);					/* 1 */
	clr(ac, 0x40a, BIT(8));						/* 2 */
	if (ac_have_pmu(ac))						/* 3 */
		bcma_chipco_regctl_maskset(&ac->bus->drv_cc, 0, ~0, BIT(2));
	brcms_ac_tbl_write_fw(ac, ACPHY_TBL_FEMCTRL, 0x00, 8, AC_TBL_FEM); /* 4 */
	brcms_ac_tbl_write_fw(ac, ACPHY_TBL_FEMCTRL, 0x20, 8, AC_TBL_FEM);
	brcms_ac_tbl_write_fw(ac, ACPHY_TBL_FEMCTRL, 0x40, 8, AC_TBL_FEM);
	brcms_ac_thaw(ac, saved);					/* 5 */
	if (cal->boardflags & BIT(0))
		ac_warn(ac, "boardflags bit 0 (Bluetooth coexistence): chip control bit 24 not set\n");
}

static void ac_reset_tables(struct brcms_ac *ac)
{
	static const u16 dac_base[AC_NCHAIN] = { 0x3f0, 0x060, 0x0d0 };
	static const u8 dac_word[9] = { 0xb, 0xb, 0xc, 0xc, 0xe, 0xe, 0xf, 0xf, 0xa };
	static const u8 txfix[5] = { 1, 2, 4, 5, 7 };
	u32 v, f;
	u16 saved, w, o, sh;
	int c, e, i;

	saved = brcms_ac_freeze(ac);					/* 1 */
	ac_fem_table(ac);						/* 2 */

	for (c = 0; c < ac->nchains; c++) {				/* 3 */
		if (!(ac->txchain & BIT(c)))
			continue;
		for (e = 0; e <= 8; e++) {
			v = ac_t7_get25(ac, AC_TXF_LO(c, e), AC_TXF_HI(c, e));
			v = (v & 0x1ff) | (u32)ac->filt_mult << 9 |
			    (u32)ac->rc_mult << 17;
			ac_t7_put25(ac, AC_TXF_LO(c, e), AC_TXF_HI(c, e), v);
		}
	}

	for (c = 0; c < ac->nchains; c++) {				/* 4 */
		if (!(ac->txchain & BIT(c)))
			continue;
		for (e = 0; e <= 8; e++) {
			o = dac_base[c] + dac_word[e];
			sh = (e & 1) ? 6 : 0;
			w = brcms_ac_tbl_read16(ac, T7, o);
			w = (w & ~(0x1f << sh)) | (ac->dacbuf & 0x1f) << sh;
			brcms_ac_tbl_write16(ac, T7, o, w);
		}
	}

	for (e = 0; e < 3; e++) {					/* 5 */
		f = ac->filt_mult * (e ? 215 : 221) / 256;
		for (c = 0; c < ac->nchains; c++) {
			u16 lo, hi;

			if (!(ac->rxchain & BIT(c)))
				continue;
			if (e < 2) {
				lo = 0x140 + e + 0x10 * c;
				hi = 0x360 + e + 0x10 * c;
			} else {
				lo = 0x441 + 2 * c;
				hi = 0x440 + 2 * c;
			}
			v = ac_t7_get25(ac, lo, hi);
			v = (v & ~(0xffu << 6 | 0xffu << 17)) |
			    (f & 0xff) << 6 | (u32)ac->rc_mult << 17;
			ac_t7_put25(ac, lo, hi, v);
		}
	}

	brcms_ac_tbl_write_fw(ac, T7, 0x20, 16, AC_TBL_RESET2RX_CMD);	/* 6 */
	brcms_ac_tbl_write_fw(ac, T7, 0x90, 16, AC_TBL_RESET2RX_DLY);
	brcms_ac_tbl_write_fw(ac, T7, 0x121, 16, AC_TBL_FILT_CORNERS);	/* 7 */
	brcms_ac_tbl_write_fw(ac, T7, 0x131, 16, AC_TBL_FILT_CORNERS);
	brcms_ac_tbl_write_fw(ac, T7, 0x124, 16, AC_TBL_TIA_CORNERS);
	brcms_ac_tbl_write_fw(ac, T7, 0x137, 16, AC_TBL_TIA_CORNERS);
	brcms_ac_tbl_write_fw(ac, T7, 0x00, 16, AC_TBL_RX2TX_CMD);	/* 8 */
	brcms_ac_tbl_write_fw(ac, T7, 0x10, 16, AC_TBL_TX2RX_CMD);	/* 9 */
	for (i = 0; i < ARRAY_SIZE(t20_offs); i++)			/* 10 */
		brcms_ac_tbl_write16(ac, T7, t20_offs[i], 0x20);
	if ((ac->band_2g && (ac->cal.boardflags2 & BIT(20))) ||	/* 11 */
	    (!ac->band_2g && (ac->cal.boardflags2 & BIT(21))))
		brcms_ac_tbl_write16(ac, T7, 0x80, 0x78);
	if (ac->phy_rev <= 1)						/* 12 */
		brcms_ac_tbl_write_fw(ac, ACPHY_TBL_SPATIAL, 0x4c4, 32,
				      AC_TBL_SPATIAL);

	if ((ac->radio_revword >> 4) & 0xff) {				/* 13 */
		for (c = 0; c < ac->nchains; c++) {
			if (!(ac->txchain & BIT(c)))
				continue;
			for (i = 0; i < ARRAY_SIZE(txfix); i++) {
				u32 x = txfix[i] == 7 ? 6 : 5;

				e = txfix[i];
				v = ac_t7_get25(ac, AC_TXF_LO(c, e),
						AC_TXF_HI(c, e));
				v = (v & ~0x1f8u) | x << 3 | x << 6;
				ac_t7_put25(ac, AC_TXF_LO(c, e),
					    AC_TXF_HI(c, e), v);
			}
		}
	}
	brcms_ac_thaw(ac, saved);					/* 14 */
}

static void ac_log_reset(struct brcms_ac *ac)
{
	u8 buf[32];
	u16 t[6];
	int i, diff20 = 0, diff90 = 0;

	ac_info(ac, "J3-06-A10: 0x1f2 %u 0x026 %04x 0x1ed %04x 0x025 %04x 0x1e6 %04x 0x400 %04x\n",
		rd(ac, 0x1f2), rd(ac, 0x026), rd(ac, 0x1ed), rd(ac, 0x025),
		rd(ac, 0x1e6), rd(ac, 0x400));
	ac_info(ac, "J3-06-A11: 0x19e %04x 0x2d1 %04x 0x690 %04x 0x890 %04x 0xa90 %04x 0x3c4 %04x\n",
		rd(ac, ACPHY_RXFE_CTL), rd(ac, 0x2d1), rd(ac, 0x690),
		rd(ac, 0x890), rd(ac, 0xa90), rd(ac, 0x3c4));
	ac_info(ac, "J3-06-A12: ioctl %04x (mpclke %u)\n",
		bcma_aread32(ac->core, BCMA_IOCTL),
		!!(bcma_aread32(ac->core, BCMA_IOCTL) & AC_IOCTL_MPCLKE));
	for (i = 0; i < 6; i++)
		t[i] = brcms_ac_tbl_read16(ac, T7, t20_offs[i]);
	brcms_ac_tbl_read(ac, T7, 0x20, 16, 16, buf);
	diff20 = memcmp(buf, ac->tbl[AC_TBL_RESET2RX_CMD]->data, 32);
	brcms_ac_tbl_read(ac, T7, 0x90, 16, 16, buf);
	diff90 = memcmp(buf, ac->tbl[AC_TBL_RESET2RX_DLY]->data, 32);
	ac_info(ac, "J3-06-A13: T7 3c6.. %04x %04x %04x %04x %04x %04x, 0x80 %04x, 0x20..0x2f %s, 0x90..0x9f %s\n",
		t[0], t[1], t[2], t[3], t[4], t[5],
		brcms_ac_tbl_read16(ac, T7, 0x80), diff20 ? "DIFFER" : "as extracted",
		diff90 ? "DIFFER" : "as extracted");
	for (i = 0; i < ac->nchains; i++) {
		u32 v = ac_t7_get25(ac, AC_TXF_LO(i, 0), AC_TXF_HI(i, 0));

		ac_info(ac, "J3-06-A14: chain %d TX filter state 0: %07x (bits 16:9 %02x, 24:17 %02x; multipliers %02x %02x)\n",
			i, v, (v >> 9) & 0xff, (v >> 17) & 0xff, ac->filt_mult,
			ac->rc_mult);
	}
}

/* ---------------------------------------------------------------------- */
/* Band, width and channel settings (clean-room spec 09 §2.3 to §2.5)                 */
/* ---------------------------------------------------------------------- */

static void ac_band_settings(struct brcms_ac *ac, bool band5g)
{
	struct brcms_ac_cal *cal = &ac->cal;
	u16 saved;
	u8 extpa = band5g ? cal->extpagain5g : cal->extpagain2g;

	saved = brcms_ac_freeze(ac);					/* 1 */
	wr(ac, 0x1ec, band5g ? 0x9c40 : 0x0002);			/* 2 */
	mod(ac, 0x2e4, 0x3f00, (band5g ? 0x08 : 0x0f) << 8);		/* 3 */
	if (extpa == 2 || (!band5g && ((cal->boardflags3 >> 4) & 0x7) == 1))
		ac_err(ac, "J3: TX gain table variant not extracted (extpagain %u, boardflags3 %04x): not written\n",
		       extpa, cal->boardflags3);
	else								/* 4 */
		brcms_ac_tbl_write_fw(ac, ACPHY_TBL_TXGAIN, 0, 48,
				      band5g ? AC_TBL_TXGAIN_5G : AC_TBL_TXGAIN_2G);
	if (cal->pdgain5g == 9 || cal->pdgain5g == 16)			/* 5 */
		brcms_ac_tbl_write16(ac, T7, 0x18e, band5g ? 0x0049 : 0);
	/*
	 * 6: detector set for the power measure (clean-room spec 28 §3.2), only with
	 * ac_tssi_idle (J8 pass 2); interference mitigation outside the lot
	 */
	if (brcms_ac_tssi_on())
		brcms_ac_det_setup(ac);
	brcms_ac_thaw(ac, saved);					/* 7 */
}

/*
 * Values of the width settings that depend on the width (clean-room spec 09 §2.4,
 * clean-room spec 25 §1.2 and §2.2), 20, 40 and 80 MHz.
 */
struct ac_bw_vals {
	u8 r076, r180, r1b5, r250;
	u16 r261, r262, r263;
	u8 r312, r313, r6ed;
	u8 r6ef_first, r6ef_lo, r6ef_hi;
	u8 txfilt;			/* TX analog filter, state 8 */
	u16 r197, r198;
	u8 rxfilt;	/* set of rx-filters.bin: 0 = 20, 1 = 40, 2 = 80 MHz */
};

static const struct ac_bw_vals ac_bw20 = {
	.r076 = 1, .r180 = 0x15, .r1b5 = 0x97, .r250 = 0x19,
	.r261 = 0x014, .r262 = 0x0c8, .r263 = 0x019,
	.r312 = 0x13, .r313 = 0x13, .r6ed = 0x0a,
	.r6ef_first = 0x17, .r6ef_lo = 0x0f, .r6ef_hi = 0x0e,
	.txfilt = 3, .r197 = 0x0014, .r198 = 0x0010, .rxfilt = 0,
};

static const struct ac_bw_vals ac_bw40 = {
	.r076 = 2, .r180 = 0x0b, .r1b5 = 0x8b, .r250 = 0x32,
	.r261 = 0x028, .r262 = 0x190, .r263 = 0x032,
	.r312 = 0x13, .r313 = 0x13, .r6ed = 0x14,
	.r6ef_first = 0x2a, .r6ef_lo = 0x1e, .r6ef_hi = 0x16,
	.txfilt = 4, .r197 = 0x001e, .r198 = 0x0014, .rxfilt = 1,
};

static const struct ac_bw_vals ac_bw80 = {
	.r076 = 3, .r180 = 0x05, .r1b5 = 0x97, .r250 = 0x32,
	.r261 = 0x028, .r262 = 0x190, .r263 = 0x032,
	.r312 = 0x09, .r313 = 0x09, .r6ed = 0x14,
	.r6ef_first = 0x54, .r6ef_lo = 0x3c, .r6ef_hi = 0x2c,
	.txfilt = 5, .r197 = 0x001e, .r198 = 0x0014, .rxfilt = 2,
};

static const struct ac_bw_vals *ac_bw_vals_of(u8 bw)
{
	return bw == AC_BW_80 ? &ac_bw80 : bw == AC_BW_40 ? &ac_bw40 : &ac_bw20;
}

/*
 * Table 0x14, offsets 0x30 to 0x32, written in 80 MHz only (clean-room spec 25 §2.2
 * point 6): three 48-bit entries, words from the low one up. Constants of
 * the code (clean-room spec 25 §3), not a block of data.
 */
static const u16 ac_t14_80[3][3] = {
	{ 0x0fd2, 0x0096, 0x0000 },
	{ 0x0fc2, 0x0086, 0x0000 },
	{ 0x0fd2, 0x0086, 0x0000 },
};

/* RF sequences of table 7 (clean-room spec 09 §3.7, clean-room spec 25 §3.4): offset, 20, 80 MHz */
static const struct {
	u16 off;
	enum brcms_ac_tbl t20;
	enum brcms_ac_wtbl t80;
} ac_rfseq_bw[6] = {
	{ 0x30, AC_TBL_BW20_030, AC_WT_BW80_030 },
	{ 0xa0, AC_TBL_BW20_0A0, AC_WT_BW80_0A0 },
	{ 0x40, AC_TBL_BW20_040, AC_WT_BW80_040 },
	{ 0xb0, AC_TBL_BW20_0B0, AC_WT_BW80_0B0 },
	{ 0x50, AC_TBL_BW20_050, AC_WT_BW80_050 },
	{ 0xc0, AC_TBL_BW20_0C0, AC_WT_BW80_0C0 },
};

static void ac_bw_settings(struct brcms_ac *ac, bool band5g, u8 bw)
{
	static const u8 t4a[3] = { 8, 6, 4 }, t4b[3] = { 4, 6, 8 };
	static const u8 zero3[3];
	const struct ac_bw_vals *b = ac_bw_vals_of(bw);
	const u8 *rxf = ac->tbl[AC_TBL_RX_FILT]->data +
			2 * AC_RXFILT_N * b->rxfilt;
	bool wide = bw != AC_BW_20;
	u16 saved, saved2;
	u32 v;
	int i, c;

	saved = brcms_ac_freeze(ac);					/* 1 */
	mod(ac, 0x076, 0x0007, b->r076);				/* 2 */
	mod(ac, ACPHY_CLASSCTL, BIT(11), wide ? 0 : BIT(11));		/* 3 */
	mod(ac, 0x164, BIT(4), wide ? 0 : BIT(4));			/* 4 */
	mod(ac, 0x180, 0x001f, b->r180);				/* 5 */
	for (i = 0; i < AC_RXFILT_N; i++)				/* 6 */
		mod(ac, 0x181 + i, 0x07ff, get_unaligned_le16(rxf + 2 * i));
	mod(ac, 0x1b5, 0x00ff, b->r1b5);				/* 7 */
	if (band5g) {							/* 8 */
		mod(ac, 0x250, 0x00ff, b->r250);
		mod(ac, 0x261, 0x0fff, b->r261);
		mod(ac, 0x262, 0x0fff, b->r262);
		mod(ac, 0x263, 0x0fff, b->r263);
	}
	mod(ac, 0x312, 0x00ff, b->r312);				/* 9 */
	mod(ac, 0x313, 0xff00, b->r313 << 8);
	for (c = 0; c < AC_NCHAIN; c++) {				/* 10 */
		mod(ac, 0x6ed + AC_PHY_CHAIN(c), 0x00ff, b->r6ed);
		mod(ac, 0x6ef + AC_PHY_CHAIN(c), 0x00ff, b->r6ef_first);
		mod(ac, 0x6ef + AC_PHY_CHAIN(c), 0xff00, b->r6ef_hi << 8);
	}
	for (c = 0; c < AC_NCHAIN; c++)					/* 11 */
		mod(ac, 0x6ef + AC_PHY_CHAIN(c), 0x00ff, b->r6ef_lo);

	saved2 = brcms_ac_freeze(ac);					/* 12 */
	for (c = 0; c < ac->nchains; c++) {
		if (!(ac->txchain & BIT(c)))
			continue;
		v = ac_t7_get25(ac, AC_TXF_LO(c, 8), AC_TXF_HI(c, 8));
		v = (v & ~0x1f8u) | (u32)b->txfilt << 3 | (u32)b->txfilt << 6;
		ac_t7_put25(ac, AC_TXF_LO(c, 8), AC_TXF_HI(c, 8), v);
	}
	brcms_ac_thaw(ac, saved2);

	for (i = 0; i < 3; i++)						/* 13 */
		brcms_ac_tbl_write16(ac, ACPHY_TBL_04, 0x01 + i,
				     wide ? zero3[i] : t4a[i]);
	for (i = 0; i < 3; i++)
		brcms_ac_tbl_write16(ac, ACPHY_TBL_04, 0x3d + i,
				     wide ? zero3[i] : t4b[i]);

	for (c = 0; c < ac->nchains; c++) {				/* 14 */
		if (!(ac->rxchain & BIT(c)))
			continue;
		set(ac, 0x73a + AC_PHY_CHAIN(c), BIT(7));
		set(ac, 0x725 + AC_PHY_CHAIN(c), BIT(9));
	}
	/*
	 * 15: in 40 MHz the same set as in 20 MHz; in 80 MHz the second set,
	 * after the three entries of table 0x14 (clean-room spec 25 §2.2 points 5, 6).
	 * The 80 MHz tables are there: brcms_ac_cs_ok() checked them.
	 */
	if (bw == AC_BW_80 && ac->bw80_tables) {
		u8 e[6];

		for (i = 0; i < 3; i++) {
			put_unaligned_le16(ac_t14_80[i][0], e);
			put_unaligned_le16(ac_t14_80[i][1], e + 2);
			put_unaligned_le16(ac_t14_80[i][2], e + 4);
			brcms_ac_tbl_write(ac, ACPHY_TBL_14, 0x30 + i, 48, 1, e);
		}
		for (i = 0; i < ARRAY_SIZE(ac_rfseq_bw); i++)
			brcms_ac_tbl_write(ac, T7, ac_rfseq_bw[i].off, 16, 8,
					   ac->wtbl[ac_rfseq_bw[i].t80]->data);
	} else {
		for (i = 0; i < ARRAY_SIZE(ac_rfseq_bw); i++)
			brcms_ac_tbl_write_fw(ac, T7, ac_rfseq_bw[i].off, 16,
					      ac_rfseq_bw[i].t20);
	}
	wr(ac, 0x197, b->r197);						/* 16 */
	wr(ac, 0x198, b->r198);
	brcms_ac_thaw(ac, saved);					/* 17 */
}

/* ---------------------------------------------------------------------- */
/* Widths allowed (clean-room spec 25 §2.9, project decision)                        */
/* ---------------------------------------------------------------------- */

/*
 * Largest width the driver may tune, MHz. 20 by default until the pass is
 * tried on the board; 40 opens the 40 MHz channels of 5 GHz (pass 1 of
 * J7), 80 the 80 MHz channel centred on 42 as well (pass 2).
 */
static uint ac_max_bw = 20;
module_param(ac_max_bw, uint, 0444);
MODULE_PARM_DESC(ac_max_bw,
		 "AC cores: largest channel width in MHz: 20 (default), 40 (5 GHz, centres 38 and 46) or 80 (5 GHz, centre 42 too)");

u8 brcms_ac_max_bw(void)
{
	return ac_max_bw >= 80 ? AC_BW_80 : ac_max_bw >= 40 ? AC_BW_40 :
	       AC_BW_20;
}

/*
 * A chanspec this radio may tune (clean-room spec 25 §2.9 point 3 and the J7 radio
 * safety): its band; 20 MHz as before J7 (the channels allowed for
 * emission are checked by the mac80211 side); 40 MHz only in 5 GHz,
 * centre 38 or 46 (36 to 48 kept), side band 0 or 1, ac_max_bw at least 40
 * and the 40 MHz tables loaded; 80 MHz only in 5 GHz, centre 42 (the one
 * centre of 802.11ac within 36 to 48), side band 0 to 3, ac_max_bw 80 and
 * the 40 and 80 MHz tables loaded; never a wide channel in 2.4 GHz (Apple's
 * driver keeps it closed there). Checked before any access to the hardware
 * (L18).
 */
bool brcms_ac_cs_ok(struct brcms_ac *ac, u16 cs, bool log)
{
	bool band5g = AC_CS_IS_5G(cs);
	u8 ch = AC_CS_CHAN(cs), sb = AC_CS_SB(cs);
	const char *why = NULL;

	if (band5g == ac->band_2g)
		why = "not the band of this radio";
	else if ((cs & AC_CS_BW_MASK) == AC_CS_BW_20)
		why = sb ? "side band in 20 MHz" : NULL;
	else if ((cs & AC_CS_BW_MASK) == AC_CS_BW_80) {
		if (!band5g)
			why = "80 MHz in 2.4 GHz";
		else if (ch != 42 && !(brcms_ac_listen_param() &&
				       brcms_ac_ls_centre(ch - 6, 80) == ch))
			why = "80 MHz centre other than 42 (58, 106, 122 listen-only with ac_radar_listen)";
		else if (sb > 3)
			why = "side band above 3 in 80 MHz";
		else if (brcms_ac_max_bw() < AC_BW_80)
			why = "ac_max_bw below 80";
		else if (!ac->bw40_tables || !ac->bw80_tables)
			why = "80 MHz tables not loaded";
	} else if ((cs & AC_CS_BW_MASK) != AC_CS_BW_40)
		why = "width code unknown";
	else if (!band5g)
		why = "40 MHz not opened in 2.4 GHz";
	else if (ch != 38 && ch != 46 &&
		 !(brcms_ac_listen_param() && brcms_ac_ls_centre(ch - 2, 40) == ch))
		why = "40 MHz centre other than 38 and 46 (54 to 134 listen-only with ac_radar_listen)";
	else if (sb > 1)
		why = "side band above 1 in 40 MHz";
	else if (brcms_ac_max_bw() < AC_BW_40)
		why = "ac_max_bw below 40";
	else if (!ac->bw40_tables)
		why = "40 MHz tables not loaded";
	if (why && log)
		ac_err(ac, "J7-25-L18: chanspec %04x refused before any access: %s\n",
		       cs, why);
	return !why;
}

/* Sub-band of a channel, subband5gver 4 (clean-room spec 09 §3.3); -1 if none */
int brcms_ac_subband(struct brcms_ac *ac, u16 freq)
{
	if (freq < 3000)
		return 0;
	if (ac->cal.subband5gver != 4)
		return -1;
	if (freq < 5170)
		return -1;
	if (freq < 5250)
		return 1;
	if (freq < 5500)
		return 2;
	if (freq < 5745)
		return 3;
	return 4;
}

static void ac_chan_settings(struct brcms_ac *ac, u16 cs, const u8 *e)
{
	struct brcms_ac_cal *cal = &ac->cal;
	bool band5g = AC_CS_IS_5G(cs);
	u8 chan = AC_CS_CHAN(cs);
	const u8 *rx, *tx, *ref, *cck;
	u16 freq = brcms_ac_chan_word(e, 1), saved, w;
	u8 pdgain = band5g ? cal->pdgain5g : cal->pdgain2g, type, set_n;
	int sub, c, i;

	/* 1: block of the width (clean-room spec 25 §2.3 point 1), key = centre channel */
	rx = brcms_ac_resamp_entry(ac, AC_TBL_RX_RESAMP, chan,
				   brcms_ac_cs_bw(cs) - AC_BW_20);
	tx = rx ? ac->tbl[AC_TBL_TX_RESAMP]->data +
		  (rx - ac->tbl[AC_TBL_RX_RESAMP]->data) : NULL;
	if (rx) {
		static const u16 r1[4] = { 0x19a, 0x19b, 0x19c, 0x199 };
		static const u16 r2[4] = { 0x1a1, 0x1a2, 0x1a3, 0x1a0 };
		static const u16 t1[4] = { 0x1603, 0x1602, 0x1607, 0x1606 };

		for (i = 0; i < 4; i++)
			wr(ac, r1[i], get_unaligned_le16(rx + 4 + 2 * i));
		for (i = 0; i < 4; i++)
			wr(ac, r2[i], get_unaligned_le16(rx + 4 + 2 * i));
		for (i = 0; i < 4; i++)					/* 2 */
			wr(ac, t1[i], get_unaligned_le16(tx + 4 + 2 * i));
		wr(ac, 0x1601, rd(ac, 0x601));
	} else {
		ac_note(ac, "J3: channel %u not in the resampler tables: skipped\n",
			chan);
	}

	sub = brcms_ac_subband(ac, freq);				/* 3 */
	if (sub < 0 || pdgain >= 20) {
		ac_warn(ac, "J3: no TSSI reference for %u MHz (sub-band %d, pdgain %u, subband5gver %u)\n",
			freq, sub, pdgain, cal->subband5gver);
	} else {
		ref = ac->tbl[AC_TBL_TSSI_REF]->data + (pdgain * 5 + sub) * 6;
		saved = brcms_ac_freeze(ac);
		for (c = 0; c < ac->nchains; c++) {
			if (!(ac->txchain & BIT(c)))
				continue;
			w = brcms_ac_tbl_read16(ac, T7, 0x3cd + 0x10 * c);
			w = (ref[c] & 0x7) | (u16)ref[3 + c] << 3;
			brcms_ac_tbl_write16(ac, T7, 0x3cd + 0x10 * c, w);
		}
		brcms_ac_thaw(ac, saved);
	}

	clr(ac, 0x16b, BIT(10));					/* 4 */
	udelay(3);
	wr(ac, 0x175, 0);						/* 5 */
	udelay(3);
	clr(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_RESET);			/* 6 */
	clr(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_FREEZE);
	udelay(3);
	for (i = 0; i < 6; i++)						/* 7 */
		wr(ac, 0x371 + i, brcms_ac_chan_word(e, 52 + i));
	/* 8: radio 2069 major rev 2 only */
	switch (cs & AC_CS_BW_MASK) {					/* 9 */
	case AC_CS_BW_40:	/* clean-room spec 25 §2.3 point 4 */
		mod(ac, 0x164, BIT(4), AC_CS_SB(cs) ? BIT(4) : 0);
		mod(ac, 0x30f, 0xc000, (AC_CS_SB(cs) & 1) << 14);
		break;
	case AC_CS_BW_80:	/* 0x164 left at 0 by the width settings */
		mod(ac, 0x30f, 0xc000, (AC_CS_SB(cs) & 3) << 14);
		break;
	default:
		clr(ac, 0x164, BIT(4));
		mod(ac, 0x30f, 0xc000, 0);
	}
	for (i = 0; i < 4; i++)						/* 10 */
		wr(ac, 0x31c + i, !band5g ? 0x00ff :
		   (cs & AC_CS_BW_MASK) == AC_CS_BW_80 ? 0x0100 : 0x00bf);
	brcms_ac_crsmin(ac, cs);					/* 11 */

	type = cal->cckdigfilttype;					/* 12 */
	if (chan == 14) {
		mod(ac, 0x3a9, BIT(6) | BIT(11), BIT(11));
		set_n = 0;
	} else {
		mod(ac, 0x3a9, BIT(6) | BIT(11),
		    ((type >> 1) & 1) << 6 | ((type >> 2) & 1) << 11);
		set_n = type & 1;
	}
	/* CCK TX filter set (clean-room spec 09 §3.4), from cck-tx-filters.bin (44 §4.2) */
	cck = ac->tbl[AC_TBL_CCK_FILT]->data + 2 * AC_CCKFILT_N * set_n;
	for (i = 0; i < 9; i++)
		wr(ac, 0x0ec + i, get_unaligned_le16(cck + 2 * i));
	wr(ac, 0x0f5, get_unaligned_le16(cck + 2 * 9));
}

/* ---------------------------------------------------------------------- */
/* PHY sequence of a tune (clean-room spec 09 §2.2)                                   */
/* ---------------------------------------------------------------------- */

int brcms_ac_phy_chanspec(struct brcms_ac *ac, u16 cs, bool first)
{
	bool band5g = AC_CS_IS_5G(cs), band_chg, bw_chg;
	u8 chan = AC_CS_CHAN(cs), bw = brcms_ac_cs_bw(cs);
	u16 prev = ac->chanspec;
	ktime_t t0 = ktime_get();
	const u8 *e;
	u16 rxfe;

	if (!brcms_ac_cs_ok(ac, cs, true))				/* L18 */
		return -EINVAL;
	/* 1: entry of the centre channel, one table for every width (25 §2.1) */
	e = brcms_ac_chan_entry(ac, chan);
	if (!e) {
		ac_err(ac, "J3-08-A2: channel %u not in the 2069 table: nothing written\n",
		       chan);
		return -EINVAL;
	}
	band_chg = first || !ac->chanspec ||
		   ((cs ^ ac->chanspec) & AC_CS_BAND_MASK);
	bw_chg = first || !ac->chanspec ||
		 ((cs ^ ac->chanspec) & AC_CS_BW_MASK);

	rxfe = rd(ac, ACPHY_RXFE_CTL) &					/* 2 */
	       (ACPHY_RXFE_RESET | ACPHY_RXFE_FREEZE);
	set(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_FREEZE);
	set(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_RESET);
	if (bw_chg) {							/* 3 */
		/* IOCTL bits 7:6 only, read back by brcms_ac_ioctl (25 §2.1) */
		if (!first)
			brcms_ac_set_bw(ac, bw);
		udelay(2);
	}
	mod(ac, ACPHY_BANDCTL, BIT(8), band5g ? BIT(8) : 0);		/* 4 */
	brcms_ac_carrier_hold(ac, true);				/* 5 */
	if (band_chg || bw_chg) {					/* 6 */
		set(ac, 0x728, BIT(8));
		udelay(1);
		clr(ac, 0x728, BIT(8));
	}
	brcms_ac_radio_tune(ac, e, band5g);				/* 7 */
	mod(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_FREEZE, rxfe);		/* 8 */
	mod(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_RESET, rxfe);

	if (first) {							/* 9 */
		ac_reset_regs(ac);
		ac_reset_tables(ac);
		if (brcms_ac_diag)
			ac_log_reset(ac);
		if ((rd(ac, ACPHY_NCHAINS) & 0x7) != ac->nchains)
			ac_warn(ac, "PHY 0x00b now announces %u chains\n",
				rd(ac, ACPHY_NCHAINS) & 0x7);
		brcms_ac_rxchains(ac);		/* clean-room spec 12 §3.8 */
	}
	if (band_chg)
		ac_band_settings(ac, band5g);
	if (bw_chg)
		ac_bw_settings(ac, band5g, bw);
	ac_chan_settings(ac, cs, e);					/* 10 */
	brcms_ac_rxgain(ac, cs, first, band_chg);			/* 11 */
	ac->afecal_played = bw_chg;
	if (bw_chg) {							/* 12 */
		brcms_ac_resetcca(ac);
		udelay(1);
		brcms_ac_afecal(ac);
	}
	brcms_ac_txpwr_fixed(ac, cs);	/* 13, clean-room spec 16 §3.5 instead */
	brcms_ac_vco_wait(ac);						/* 14 */
	brcms_ac_resetcca(ac);						/* 15 */
	brcms_ac_rssi_gainerr(ac, cs);					/* 16 */
	brcms_ac_carrier_hold(ac, false);				/* 17 */

	ac->chanspec = cs;
	ac->tune_us = ktime_us_delta(ktime_get(), t0);
	ac_note(ac, "J3-08-A7: channel %u (%u MHz, chanspec %04x): VCO calibration %s after %u reads, 0x90b = %04x; tune %u us (band settings %s, width settings %s)\n",
		chan, brcms_ac_chan_word(e, 1), cs,
		ac->vco_done ? "done" : "NOT DONE", ac->vco_reads,
		ac->vco_status, ac->tune_us,
		band_chg ? "played" : "skipped", bw_chg ? "played" : "skipped");
	/* L17: logged at each tune where a wide channel is involved */
	if (bw != AC_BW_20 || (prev && brcms_ac_cs_bw(prev) != AC_BW_20))
		ac_info(ac, "J7-25-L17: chanspec %04x -> %04x: tune %u us, width %s, ADC calibration %s\n",
			prev, cs, ac->tune_us, bw_chg ? "changed" : "unchanged",
			ac->afecal_played ? "replayed" : "not replayed");
	return ac->vco_done ? 0 : -ETIMEDOUT;
}

/* MAC side of a channel change (clean-room spec 09 §2.1), band unchanged */
int brcms_ac_set_chanspec(struct brcms_ac *ac, u16 cs)
{
	bool fast = ac->forcefastclk;
	u16 ifs, ifs1, prev = ac->chanspec;
	int ret = 0;

	if (!brcms_ac_cs_ok(ac, cs, true))				/* L18 */
		return -EINVAL;
	if (!brcms_ac_chan_entry(ac, AC_CS_CHAN(cs))) {
		ac_err(ac, "J3-09-A18: channel %u not in the 2069 table: nothing written\n",
		       AC_CS_CHAN(cs));
		return -EINVAL;
	}
	ifs = bcma_read16(ac->core, AC_D11_IFS_CTL);
	ifs1 = bcma_read16(ac->core, AC_D11_IFS_CTL1);

	brcms_ac_mac_suspend(ac);					/* 1 */
	if (!fast)							/* 3 */
		brcms_ac_clk_fast(ac);
	brcms_ac_write_shm(ac, AC_M_CURCHANNEL, cs);			/* 4 */
	if (cs != ac->chanspec) {					/* 5 */
		ret = brcms_ac_phy_chanspec(ac, cs, false);
		/* clean-room spec 36 §2.1 points 4, 5: carrier search hold left */
		if (!ret)
			brcms_ac_radar_tune(ac, prev);
		/* J9 pass 26: filter according to the frequency, its chanspec only */
		brcms_ac_iqcal_tune(ac);
	}
	brcms_ac_tx_crs(ac, false);	/* clean-room spec 15b §3.4, §3.7 step 4 */
	/*
	 * J9 pass 8: back from a listen-only chanspec to 36 to 48, the silence
	 * is lifted (clean-room spec 36 §5 point 5) before the targets, so that the loop
	 * may open again by its usual path; a failed tune keeps it.
	 */
	if (!ret)
		brcms_ac_listen_leave(ac, "tune");
	/*
	 * 6: TX power limits of the channel, then the targets of the loop
	 * (clean-room spec 23 §3.1), only with ac_tssi_idle / ac_txpwr_loop (J8 pass
	 * 2); the loop opens only through its guard (and never on a
	 * listen-only chanspec, J9 pass 8).
	 */
	if (!ret)
		brcms_ac_tssi_chan(ac, "tune");
	/*
	 * 7: mute (clean-room spec 36 §5 points 1 and 4, J9 pass 8): on a listen-only
	 * chanspec, right after the tune and the limits, MAC still suspended;
	 * also after a failed tune that left the PHY there.
	 */
	brcms_ac_listen_enter(ac, "tune");
	if (!fast)							/* 8 */
		brcms_ac_clk_dynamic(ac);
	/* 9: no IFS access on a core rev >= 40 */
	brcms_ac_mac_enable(ac);					/* 10 */

	ac_note(ac, "J3-09-A20: ifs_ctl %04x -> %04x, ifs_ctl1 %04x -> %04x\n",
		ifs, bcma_read16(ac->core, AC_D11_IFS_CTL), ifs1,
		bcma_read16(ac->core, AC_D11_IFS_CTL1));
	/* clean-room spec 25 §5: one line per assertion at each change of width */
	if (!ret && prev != cs &&
	    (brcms_ac_cs_bw(cs) != AC_BW_20 ||
	     (prev && brcms_ac_cs_bw(prev) != AC_BW_20)))
		brcms_ac_bw_log(ac);
	return ret;
}

/* ---------------------------------------------------------------------- */
/* PHY init (clean-room spec 06 §3.9)                                                 */
/* ---------------------------------------------------------------------- */

int brcms_ac_phy_init(struct brcms_ac *ac, u16 cs)
{
	static const u16 ed395[8] = { 0x33a, 0x33b, 0x33e, 0x33f, 0x342, 0x343,
				      0x346, 0x347 };
	static const u16 ed315[8] = { 0x33c, 0x33d, 0x340, 0x341, 0x344, 0x345,
				      0x348, 0x349 };
	struct bcma_drv_cc *cc = &ac->bus->drv_cc;
	ktime_t t0 = ktime_get();
	u16 rev;
	int i, ret;

	ac->fram_fail = 0;
	ac_info(ac, "J3: PHY init on chanspec %04x, dbgst %u\n", cs,
		brcms_ac_read_shm(ac, AC_M_UCODE_DBGST));

	brcms_ac_write_shm(ac, AC_M_CURCHANNEL, cs);			/* 1 */
	bcma_read32(ac->core, AC_D11_MACCONTROL);			/* 2 */
	brcms_ac_anacore(ac, true);					/* 3 */
	/* 4: width of the channel of the init (clean-room spec 25 §2.1 point 2) */
	if (brcms_ac_cs_ok(ac, cs, false) && ac->bw != brcms_ac_cs_bw(cs))
		brcms_ac_set_bw(ac, brcms_ac_cs_bw(cs));
	brcms_ac_radio_on(ac);						/* 5 */
	if (brcms_ac_diag)
		brcms_ac_radio_log(ac, "J3-07-A1/A2/A3: after the radio on");

	/* 6: init proper to the AC-PHY rev 1 */
	set(ac, 0x1b0, BIT(15));					/* 6.1 */
	rev = rd(ac, ACPHY_REV);					/* 6.2 */
	ac_info(ac, "J3-06-A2: PHY 0x000 = %04x (rev %u)\n", rev, rev & 0xf);
	if ((rev & 0xf) <= 1)
		ac_info(ac, "J3: PMU regulator word 0 %08x, field 24:20 not written (needs OTP word 0x10, read method not specified)\n",
			ac_regctl0(ac));
	if (cc->core)							/* 6.3 */
		bcma_cc_mask32(cc, BCMA_CC_GPIOCTL, 0xffff0000);
	brcms_ac_phy_por(ac);						/* 6.4 */
	ret = brcms_ac_phy_chanspec(ac, cs, true);			/* 6.5 */
	/* 6.6: radar detector (clean-room spec 36 §2.1 point 2), only with ac_radar=1 */
	brcms_ac_radar_phy_init(ac);
	for (i = 0; i < 8; i++)						/* 6.7 */
		wr(ac, ed395[i], 0x0395);
	for (i = 0; i < 8; i++)						/* 6.8 */
		wr(ac, ed315[i], 0x0315);
	if (ac->phy_rev <= 1) {						/* 6.9 */
		wr(ac, 0x16e, 0x13);
		wr(ac, 0x16f, 2000);
		wr(ac, 0x170, 2000);
	}
	/* 6.10, 7: outside the lot */
	ac_info(ac, "J3: SHM 0x92 = %04x\n",				/* 8 */
		brcms_ac_read_shm(ac, AC_M_SHM_92));

	/*
	 * V6 of clean-room spec 26: Apple's driver takes bit 6 of 0x1B0 (LDPC reception)
	 * for set after the PHY init. Read it; when LDPC is announced and the
	 * bit reads 0, set it, and say so (question 3 of clean-room spec 26 §8).
	 */
	ac->r1b0 = rd(ac, 0x1b0);
	if (ac->ldpc && !(ac->r1b0 & BIT(6))) {
		set(ac, 0x1b0, BIT(6));
		ac_warn(ac, "J7-26-V6: PHY 0x1b0 = %04x after the PHY init, bit 6 at 0: set (now %04x) since LDPC is announced\n",
			ac->r1b0, rd(ac, 0x1b0));
	} else {
		ac_info(ac, "J7-26-V6: PHY 0x1b0 = %04x after the PHY init: bit 6 (LDPC reception) %u; LDPC %s\n",
			ac->r1b0, !!(ac->r1b0 & BIT(6)),
			ac->ldpc ? "announced" : "not announced (ac_ldpc=0)");
	}

	ac->phy_inited = true;
	/* pass 2d: the next opening is the first since this PHY init */
	brcms_ac_loop_phy_init(ac);
	/* J8 pass 6: tables reloaded, IQ coefficients back to their load (27 §3.1) */
	brcms_ac_iqcal_phy_init(ac);
	/*
	 * Last step of the PHY init (clean-room spec 06 §3.9, clean-room spec 28 §3.4): idle
	 * measurement of the detector, then the targets of the channel (clean-room spec
	 * 23 §3.1); both closed unless ac_tssi_idle is given (J8 pass 2).
	 */
	if (!ret) {
		brcms_ac_tssi_idle(ac, "PHY init");
		brcms_ac_tssi_chan(ac, "PHY init");
	}
	ac_info(ac, "J3-06-A18: PHY init %lld us, %u MAC suspend failures in framed accesses\n",
		ktime_us_delta(ktime_get(), t0), ac->fram_fail);
	return ret;
}

/* Read-backs of the assertions after an init or a tune (clean-room specs 06, 08, 09) */
void brcms_ac_phy_log_init(struct brcms_ac *ac)
{
	struct brcms_ac_cal *cal = &ac->cal;
	bool band5g = !ac->band_2g;
	u16 cs = ac->chanspec, b0, b1, x[6];
	const u8 *e;
	u8 t4[0x40], fem[3][32];
	u32 n;
	int c, i;

	if (!cs)
		return;
	e = brcms_ac_chan_entry(ac, AC_CS_CHAN(cs));

	b0 = rd(ac, ACPHY_BANDCTL);
	ac_info(ac, "J3-09-A1: PHY 0x003 = %04x (bit 8 %u, bit 0 %u)\n", b0,
		!!(b0 & BIT(8)), b0 & 1);
	ac_info(ac, "J3-09-A2: M_CURCHANNEL = %04x\n",
		brcms_ac_read_shm(ac, AC_M_CURCHANNEL));
	b0 = rd(ac, ACPHY_CLASSCTL);
	ac_info(ac, "J3-09-A3/J3-06-A16: CLASSCTL %04x (bits 2:0 %u, bit 11 %u), 0x339 %04x, 0x6d4/0x8d4/0xad4 %04x %04x %04x, 0x2ed/2f1/2f5/2f9 %04x %04x %04x %04x\n",
		b0, b0 & 7, !!(b0 & BIT(11)), rd(ac, ACPHY_ED_ENABLE),
		rd(ac, 0x6d4), rd(ac, 0x8d4), rd(ac, 0xad4), rd(ac, 0x2ed),
		rd(ac, 0x2f1), rd(ac, 0x2f5), rd(ac, 0x2f9));
	ac_info(ac, "J3-09-A4: 0x19e = %04x\n", rd(ac, ACPHY_RXFE_CTL));
	ac_info(ac, "J3-09-A5: 0x1ec %04x, 0x2e4 bits 13:8 %02x\n",
		rd(ac, 0x1ec), (rd(ac, 0x2e4) >> 8) & 0x3f);
	ac_info(ac, "J3-09-A6: 0x076 %u 0x180 %02x 0x1b5 %02x 0x312 %02x 0x313 %02x 0x197 %04x 0x198 %04x; 5 GHz: 0x250 %02x 0x261..3 %03x %03x %03x\n",
		rd(ac, 0x076) & 7, rd(ac, 0x180) & 0x1f, rd(ac, 0x1b5) & 0xff,
		rd(ac, 0x312) & 0xff, rd(ac, 0x313) >> 8, rd(ac, 0x197),
		rd(ac, 0x198), rd(ac, 0x250) & 0xff, rd(ac, 0x261) & 0xfff,
		rd(ac, 0x262) & 0xfff, rd(ac, 0x263) & 0xfff);
	for (c = 0; c < ac->nchains; c++)
		ac_info(ac, "J3-09-A6: chain %d: 0x6ed %02x 0x6ef %04x 0x73a bit 7 %u 0x725 bit 9 %u\n",
			c, rd(ac, 0x6ed + AC_PHY_CHAIN(c)) & 0xff,
			rd(ac, 0x6ef + AC_PHY_CHAIN(c)),
			!!(rd(ac, 0x73a + AC_PHY_CHAIN(c)) & BIT(7)),
			!!(rd(ac, 0x725 + AC_PHY_CHAIN(c)) & BIT(9)));
	ac_info(ac, "J3-09-A7: 0x164 bit 4 %u, 0x30f bits 15:14 %u, 0x16b bit 10 %u, 0x175 %04x\n",
		!!(rd(ac, 0x164) & BIT(4)), rd(ac, 0x30f) >> 14,
		!!(rd(ac, 0x16b) & BIT(10)), rd(ac, 0x175));
	ac_info(ac, "J3-09-A8: 0x31c..0x31f %04x %04x %04x %04x\n",
		rd(ac, 0x31c), rd(ac, 0x31d), rd(ac, 0x31e), rd(ac, 0x31f));
	for (i = 0; i < 6; i++)
		x[i] = rd(ac, 0x371 + i);
	ac_info(ac, "J3-09-A9: 0x371..0x376 %04x %04x %04x %04x %04x %04x: %s\n",
		x[0], x[1], x[2], x[3], x[4], x[5],
		(e && x[0] == brcms_ac_chan_word(e, 52) &&
		 x[1] == brcms_ac_chan_word(e, 53) &&
		 x[2] == brcms_ac_chan_word(e, 54) &&
		 x[3] == brcms_ac_chan_word(e, 55) &&
		 x[4] == brcms_ac_chan_word(e, 56) &&
		 x[5] == brcms_ac_chan_word(e, 57)) ? "as the entry" : "DIFFER");
	n = rd(ac, 0x1603) | (u32)rd(ac, 0x1602) << 16;
	ac_info(ac, "J3-09-A10: TX resampler 0x1602/03 %08x 0x1606/07 %08x, 0x0602/03 %08x 0x0606/07 %08x, 0x1601 %04x 0x0601 %04x\n",
		n, rd(ac, 0x1607) | (u32)rd(ac, 0x1606) << 16,
		rd(ac, 0x603) | (u32)rd(ac, 0x602) << 16,
		rd(ac, 0x607) | (u32)rd(ac, 0x606) << 16, rd(ac, 0x1601),
		rd(ac, 0x601));
	ac_info(ac, "J3-09-A11: RX resampler 0x199..0x19c %04x %04x %04x %04x, 0x1a0..0x1a3 %04x %04x %04x %04x\n",
		rd(ac, 0x199), rd(ac, 0x19a), rd(ac, 0x19b), rd(ac, 0x19c),
		rd(ac, 0x1a0), rd(ac, 0x1a1), rd(ac, 0x1a2), rd(ac, 0x1a3));
	for (c = 0; c < ac->nchains; c++) {
		u16 tx8 = brcms_ac_tbl_read16(ac, T7, AC_TXF_LO(c, 8));
		u16 ref = brcms_ac_tbl_read16(ac, T7, 0x3cd + 0x10 * c);

		ac_info(ac, "J3-09-A12/A13: chain %d: T7 0x%03x fields 5:3 %u 8:6 %u; T7 0x%03x = %04x (bits 2:0 %u, 15:3 %u)\n",
			c, AC_TXF_LO(c, 8), (tx8 >> 3) & 7, (tx8 >> 6) & 7,
			0x3cd + 0x10 * c, ref, ref & 7, ref >> 3);
	}
	brcms_ac_tbl_read(ac, ACPHY_TBL_04, 0, 8, 0x40, t4);
	ac_info(ac, "J3-09-A14: table 4: 1..3 = %u %u %u, 0x3d..0x3f = %u %u %u\n",
		t4[1], t4[2], t4[3], t4[0x3d], t4[0x3e], t4[0x3f]);
	if (cal->femctrl == 3) {
		for (i = 0; i < 3; i++)
			brcms_ac_tbl_read(ac, ACPHY_TBL_FEMCTRL, 0x20 * i, 8, 32,
					  fem[i]);
		ac_info(ac, "J3-09-A15: FEM table at 0/0x20/0x40 %s the file; 0x40a bit 8 %u; PMU regulator word 0 %08x; chipctl %08x\n",
			(!memcmp(fem[0], ac->tbl[AC_TBL_FEM]->data, 32) &&
			 !memcmp(fem[1], fem[0], 32) &&
			 !memcmp(fem[2], fem[0], 32)) ? "equal to" : "DIFFER FROM",
			!!(rd(ac, 0x40a) & BIT(8)), ac_regctl0(ac),
			ac->bus->drv_cc.core ?
			bcma_cc_read32(&ac->bus->drv_cc, BCMA_CC_CHIPCTL) : 0);
	}
	b1 = rd(ac, 0x3a9);
	ac_info(ac, "J3-09-A16: 0x3a9 = %04x (bit 6 %u, bit 11 %u), 0x0f5 = %04x\n",
		b1, !!(b1 & BIT(6)), !!(b1 & BIT(11)), rd(ac, 0x0f5));
	ac_info(ac, "J3-06-A17: 0x33a %04x 0x33c %04x 0x16e %04x 0x16f %u 0x170 %u\n",
		rd(ac, 0x33a), rd(ac, 0x33c), rd(ac, 0x16e), rd(ac, 0x16f),
		rd(ac, 0x170));
	b0 = rd(ac, ACPHY_BBCFG);
	ac_info(ac, "J3-06-A15: BBCFG bit 14 %u, psm_phy_hdr_param %04x, ioctl fgc %u\n",
		!!(b0 & ACPHY_BBCFG_RSTCCA),
		bcma_read16(ac->core, AC_D11_PSM_PHY_HDR_PARAM),
		!!(bcma_aread32(ac->core, BCMA_IOCTL) & AC_IOCTL_FGC));

	brcms_ac_radio_lock(ac);
	ac_info(ac, "J3-08-A4/A5: radio 0x8c9 %04x 0x8ca %04x 0x8cc %04x 0x8c7 %04x 0x8c8 %04x (%s), 0x723 %04x, 0x645 bits 14:12 %u\n",
		brcms_ac_radio_read(ac, 0x8c9), brcms_ac_radio_read(ac, 0x8ca),
		brcms_ac_radio_read(ac, 0x8cc), brcms_ac_radio_read(ac, 0x8c7),
		brcms_ac_radio_read(ac, 0x8c8),
		band5g ? "5 GHz values" : "entry words 22 to 26",
		brcms_ac_radio_read(ac, 0x723),
		(brcms_ac_radio_read(ac, 0x645) >> 12) & 7);
	ac_info(ac, "J3-08-A9: channel %u: radio 0x8d6 %04x (word 12 %04x), 0x8ec bits 6:4 %u\n",
		AC_CS_CHAN(cs), brcms_ac_radio_read(ac, 0x8d6),
		e ? brcms_ac_chan_word(e, 12) : 0,
		(brcms_ac_radio_read(ac, 0x8ec) >> 4) & 7);
	b0 = brcms_ac_radio_read(ac, 0x90b);
	brcms_ac_radio_unlock(ac);
	mdelay(1);
	brcms_ac_radio_lock(ac);
	b1 = brcms_ac_radio_read(ac, 0x90b);
	brcms_ac_radio_unlock(ac);
	msleep(100);
	brcms_ac_radio_lock(ac);
	ac_info(ac, "J3-08-A8: 0x90b %04x, 1 ms later %04x, 100 ms later %04x\n",
		b0, b1, brcms_ac_radio_read(ac, 0x90b));
	brcms_ac_radio_unlock(ac);
}

/*
 * L10, second half: RF sequences of table 7 compared to the set of the
 * width (the 20 MHz files in 20 and 40 MHz, the 80 MHz files in 80 MHz);
 * in 80 MHz, the three entries of table 0x14 too (clean-room spec 25 §2.2 points 5, 6).
 */
static void ac_bw_log_seq(struct brcms_ac *ac, u8 bw)
{
	u8 buf[16], e[6];
	const u8 *want;
	int i, diff = 0;
	bool t14 = true;

	for (i = 0; i < ARRAY_SIZE(ac_rfseq_bw); i++) {
		if (bw == AC_BW_80)
			want = ac->bw80_tables ?
			       ac->wtbl[ac_rfseq_bw[i].t80]->data : NULL;
		else
			want = ac->tbl[ac_rfseq_bw[i].t20] ?
			       ac->tbl[ac_rfseq_bw[i].t20]->data : NULL;
		brcms_ac_tbl_read(ac, T7, ac_rfseq_bw[i].off, 16, 8, buf);
		if (!want || memcmp(buf, want, 16))
			diff |= BIT(i);
	}
	if (bw != AC_BW_80) {
		ac_info(ac, "J7-25-L10: table 7 RF sequences 0x30/0xa0/0x40/0xb0/0x50/0xc0: %s the 20 MHz set (mask %02x)\n",
			diff ? "DIFFER FROM" : "as", diff);
		return;
	}
	for (i = 0; i < 3; i++) {
		brcms_ac_tbl_read(ac, ACPHY_TBL_14, 0x30 + i, 48, 1, e);
		t14 &= get_unaligned_le16(e) == ac_t14_80[i][0] &&
		       get_unaligned_le16(e + 2) == ac_t14_80[i][1] &&
		       get_unaligned_le16(e + 4) == ac_t14_80[i][2];
		ac_info(ac, "J7-25-L10: table 0x14 offset 0x%02x: %04x %04x %04x (expected %04x %04x %04x)\n",
			0x30 + i, get_unaligned_le16(e), get_unaligned_le16(e + 2),
			get_unaligned_le16(e + 4), ac_t14_80[i][0],
			ac_t14_80[i][1], ac_t14_80[i][2]);
	}
	ac_info(ac, "J7-25-L10: 80 MHz: table 7 RF sequences 0x30..0x57, 0xa0..0xc7: %s the 80 MHz set (mask %02x); table 0x14 0x30..0x32: %s\n",
		diff ? "DIFFER FROM" : "as", diff, t14 ? "ok" : "DIFFER");
}

/*
 * Read-backs of clean-room spec 25 (L1 to L11, L14) after a tune that involves a wide
 * channel, MAC side included (after the carrier sense of clean-room spec 25 §2.6).
 * Logged at each change of width, whatever ac->quiet.
 */
void brcms_ac_bw_log(struct brcms_ac *ac)
{
	u16 cs = ac->chanspec, v, t4[6], x[20];
	const struct ac_bw_vals *b;
	u8 bw = brcms_ac_cs_bw(cs);
	bool ok, wide = bw != AC_BW_20;
	u32 ioctl, f, n, want_tx, want_rx;
	int c, i;

	if (!cs)
		return;
	b = ac_bw_vals_of(bw);
	f = 5000 + 5 * AC_CS_CHAN(cs);
	if (!AC_CS_IS_5G(cs))
		f = AC_CS_CHAN(cs) == 14 ? 2484 : 2407 + 5 * AC_CS_CHAN(cs);

	v = brcms_ac_read_shm(ac, AC_M_CURCHANNEL);
	ac_info(ac, "J7-25-L1: M_CURCHANNEL %04x (asked %04x, bits 10:8 %u): %s\n",
		v, cs, AC_CS_SB(v), v == cs ? "ok" : "DIFFER");
	ioctl = bcma_aread32(ac->core, BCMA_IOCTL);
	ac_info(ac, "J7-25-L2: ioctl %04x (bits 7:6 %u, expected %u)\n", ioctl,
		(ioctl & AC_IOCTL_BW_MASK) >> AC_IOCTL_BW_SHIFT, bw);
	ac_info(ac, "J7-25-L3/L4: 0x076 bits 2:0 %u (%u), 0x140 bit 11 %u (%u); 0x164 bit 4 %u, 0x30f bits 15:14 %u (side band %u)\n",
		rd(ac, 0x076) & 7, b->r076, !!(rd(ac, ACPHY_CLASSCTL) & BIT(11)),
		!wide, !!(rd(ac, 0x164) & BIT(4)), rd(ac, 0x30f) >> 14,
		AC_CS_SB(cs));
	ok = (rd(ac, 0x180) & 0x1f) == b->r180 &&
	     (rd(ac, 0x1b5) & 0xff) == b->r1b5 &&
	     (rd(ac, 0x312) & 0xff) == b->r312 &&
	     (rd(ac, 0x313) >> 8) == b->r313 &&
	     rd(ac, 0x197) == b->r197 && rd(ac, 0x198) == b->r198;
	if (AC_CS_IS_5G(cs))
		ok &= (rd(ac, 0x250) & 0xff) == b->r250 &&
		      (rd(ac, 0x261) & 0xfff) == b->r261 &&
		      (rd(ac, 0x262) & 0xfff) == b->r262 &&
		      (rd(ac, 0x263) & 0xfff) == b->r263;
	ac_info(ac, "J7-25-%s: 0x180 %02x 0x1b5 %02x 0x250 %02x 0x261..3 %03x %03x %03x 0x312 %02x 0x313 %02x 0x197 %04x 0x198 %04x: %s\n",
		bw == AC_BW_80 ? "L6" : "L5", rd(ac, 0x180) & 0x1f, rd(ac, 0x1b5) & 0xff, rd(ac, 0x250) & 0xff,
		rd(ac, 0x261) & 0xfff, rd(ac, 0x262) & 0xfff,
		rd(ac, 0x263) & 0xfff, rd(ac, 0x312) & 0xff, rd(ac, 0x313) >> 8,
		rd(ac, 0x197), rd(ac, 0x198), ok ? "ok" : "DIFFER");
	for (c = 0; c < ac->nchains; c++) {
		u16 ed = rd(ac, 0x6ed + AC_PHY_CHAIN(c)) & 0xff;
		u16 ef = rd(ac, 0x6ef + AC_PHY_CHAIN(c));

		ac_info(ac, "J7-25-%s/L7: chain %d: 0x6ed %02x 0x6ef %04x (expected %02x %04x), 0x725 bit 9 %u, 0x73a bit 7 %u\n",
			bw == AC_BW_80 ? "L6" : "L5", c, ed, ef, b->r6ed, b->r6ef_hi << 8 | b->r6ef_lo,
			!!(rd(ac, 0x725 + AC_PHY_CHAIN(c)) & BIT(9)),
			!!(rd(ac, 0x73a + AC_PHY_CHAIN(c)) & BIT(7)));
	}
	ok = true;
	for (i = 0; i < 20; i++) {
		x[i] = rd(ac, 0x181 + i) & 0x7ff;
		ok &= x[i] == get_unaligned_le16(ac->tbl[AC_TBL_RX_FILT]->data +
						 2 * (AC_RXFILT_N * b->rxfilt + i));
	}
	ac_info(ac, "J7-25-L8: 0x181..0x194 %03x %03x %03x %03x %03x ... %03x %03x %03x %03x %03x: %s the %u MHz set\n",
		x[0], x[1], x[2], x[3], x[4], x[15], x[16], x[17], x[18], x[19],
		ok ? "as" : "DIFFER FROM", 20 << (bw - AC_BW_20));
	ac_info(ac, "J7-25-L9: 0x31c..0x31f %04x %04x %04x %04x\n",
		rd(ac, 0x31c), rd(ac, 0x31d), rd(ac, 0x31e), rd(ac, 0x31f));
	for (c = 0; c < ac->nchains; c++) {
		u16 tx8 = brcms_ac_tbl_read16(ac, T7, AC_TXF_LO(c, 8));

		ac_info(ac, "J7-25-L10: chain %d: T7 0x%03x fields 5:3 %u 8:6 %u (expected %u)\n",
			c, AC_TXF_LO(c, 8), (tx8 >> 3) & 7, (tx8 >> 6) & 7,
			b->txfilt);
	}
	for (i = 0; i < 3; i++) {
		t4[i] = brcms_ac_tbl_read16(ac, ACPHY_TBL_04, 1 + i) & 0xff;
		t4[3 + i] = brcms_ac_tbl_read16(ac, ACPHY_TBL_04, 0x3d + i) & 0xff;
	}
	ac_info(ac, "J7-25-L10: table 4: 1..3 = %u %u %u, 0x3d..0x3f = %u %u %u (expected %s)\n",
		t4[0], t4[1], t4[2], t4[3], t4[4], t4[5],
		wide ? "zeros" : "8 6 4, 4 6 8");
	ac_bw_log_seq(ac, bw);

	/*
	 * L11: formulas of clean-room spec 09 §3.1, §3.2 with the centre frequency; in
	 * 80 MHz those of clean-room spec 25 §3.1 (TX 2^24 x 2880 / f, RX 2^16 x f / 11.25,
	 * in 5 GHz).
	 */
	n = rd(ac, 0x1603) | (u32)rd(ac, 0x1602) << 16;
	if (f > 3000 && bw == AC_BW_80)
		want_tx = (u32)div_u64(((u64)2880 << 24) + f / 2, f);
	else if (f > 3000)
		want_tx = (u32)div_u64(((u64)1920 << 24) + f / 2, f);
	else
		want_tx = (u32)div_u64(((u64)2560 << 24) + 3 * f / 2, 3 * f);
	if (f > 3000 && bw == AC_BW_80)	/* 2^16 x f x 4 / 45 */
		want_rx = (u32)div_u64(((u64)f << 18) + 22, 45) & 0xffffff;
	else
		want_rx = f > 3000 ?
			  (u32)div_u64(((u64)f << 17) + 15, 30) & 0xffffff :
			  (u32)div_u64(((u64)f << 16) * 3 + 10, 20) & 0xffffff;
	v = rd(ac, 0x19a);
	ac_info(ac, "J7-25-L11: %u MHz: TX resampler 0x1602/03 %08x 0x1606/07 %08x (formula %08x); RX 0x19b/0x19a %06x (formula %06x)\n",
		f, n, rd(ac, 0x1607) | (u32)rd(ac, 0x1606) << 16, want_tx,
		(v | (u32)rd(ac, 0x19b) << 16) & 0xffffff, want_rx);

	ac_info(ac, "J7-25-L14: d11 0x6c8 %04x, 0x6c6 %04x (put %04x, read right after the write %04x), SHM 0x05a %04x, PHY 0x42 bit 15 %u; host flags 1 bit 0 (D) %u; SHM 0x06a %04x (not written, clean-room spec 25 §2.6 point 3)\n",
		bcma_read16(ac->core, 0x6c8), bcma_read16(ac->core, 0x6c6),
		ac->ws.crs_put, ac->ws.crs_after,
		brcms_ac_read_shm(ac, 0x05a), !!(rd(ac, 0x042) & BIT(15)),
		ac->host_flags[0] & 1, brcms_ac_read_shm(ac, 0x06a));
}

/* Table read-backs after the catalogue (clean-room spec 06 A3, A4, A5) */
void brcms_ac_phy_check_tables(struct brcms_ac *ac)
{
	static const int rows[3] = { 0, 1, 3 };
	const struct brcms_ac_init_row *r;
	u8 *buf;
	u16 a, b, before;
	int i;

	buf = kmalloc(1024, GFP_KERNEL);
	if (!buf)
		return;
	for (i = 0; i < 3; i++)
		ac_check_row(ac, "end of the init", rows[i], false);
	r = &ac->init_rows[14];
	brcms_ac_tbl_read(ac, r->id, 0, r->width, r->n, buf);
	ac_info(ac, "J3-06-A4: table 40 is %s\n",
		!memcmp(buf, r->data, r->n * 2) ? "row 14 (second content)" :
		!memcmp(buf, ac->init_rows[5].data, r->n * 2) ? "ROW 5" :
		"NEITHER ROW 5 NOR ROW 14");
	kfree(buf);

	before = brcms_ac_tbl_read16(ac, T7, 0x3c7);
	brcms_ac_tbl_write16(ac, T7, 0x3c6, 0x20);
	a = brcms_ac_tbl_read16(ac, T7, 0x3c6);
	b = brcms_ac_tbl_read16(ac, T7, 0x3c7);
	ac_info(ac, "J3-06-A5: T7 0x3c6 wrote 0020 read %04x; 0x3c7 %04x -> %04x (%s)\n",
		a, before, b, (a == 0x20 && b == before) ? "ok" : "UNEXPECTED");
}
