// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: temperature of the AC-PHY, thermal protection and
 * decision of the periodic calibration.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 28: §3.3 steps 1, 7 and 10
 *    (preparing a read of the auxiliary converter, its reset pulse, choice
 *    of the probe), §3.5 (temperature), §3.6 and §3.7 (thermal protection,
 *    PHY and MAC sides), §3.8 (one turn of the PHY watchdog), §3.9
 *    (decision of the periodic calibration);
 *  - clean-room spec 28b: §3.1 (width: no
 *    correction), §3.2 (one reset pulse for all chains, reads without mask,
 *    32-bit computation, chains = current RX mask), §3.3 (current mask of
 *    the PHY side), §3.4 (change of the TX chains in service);
 *  - clean-room spec 10 §5.5 (tempthresh, temps_hysteresis,
 *    temps_period, tempoffset, phycal_tempdelta).
 *
 * Radio safety: nothing here emits. The measurement suspends the MAC and
 * puts back every register it saved (assertion T3, checked at each
 * measurement against the values before it); the thermal protection only
 * takes a TX chain out of service (chain masks of the MAC, rates brought to
 * the streams left, VHT TX set announced accordingly), never touches a gain
 * index, a multiplier, PHY register 0x401 or the power loop. The periodic
 * calibration is only decided and logged: no calibration, nothing written
 * in the shared memory word 0x0B8 (project decisions);
 * the idle measurement of the detector that a full calibration would make
 * is in ac_tssi.c, closed unless ac_tssi_idle is given (J8 pass 2).
 *
 * Log lines tagged "J8-28-Xn" refer to assertion Xn of clean-room spec 28, "J8-28b-Xn"
 * to assertion Xn of clean-room spec 28b.
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/unaligned.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define AC_FW_DIR "brcm/a1470/"

static bool ac_temp = true;
module_param(ac_temp, bool, 0644);
MODULE_PARM_DESC(ac_temp,
		 "AC cores: temperature tracking every temps_period s (clean-room spec 28 §3.7); 0 = tracking cut (essay setting)");

static bool ac_temp_log;
module_param(ac_temp_log, bool, 0644);
MODULE_PARM_DESC(ac_temp_log,
		 "AC cores: one log line per temperature measurement and per examination of the periodic calibration");

static bool ac_temp_trace;
module_param(ac_temp_trace, bool, 0644);
MODULE_PARM_DESC(ac_temp_trace,
		 "AC cores, diagnosis of T3: radio 0x00E, 0x017, 0x024 of each chain read at eight points of each measurement (reads only, MAC suspended)");

static int ac_temp_thresh;
module_param(ac_temp_thresh, int, 0644);
MODULE_PARM_DESC(ac_temp_thresh,
		 "AC cores, ESSAY ONLY: high threshold of the thermal protection in degrees C, below the board's tempthresh (0 = the board's)");

static bool ac_temp_t7;
module_param(ac_temp_t7, bool, 0644);
MODULE_PARM_DESC(ac_temp_t7,
		 "AC cores, DIAGNOSIS (28b T7, departs from the original driver): write 1 for one extra measurement with the W of another width (20 MHz W in 40/80 MHz, 80 MHz W in 20 MHz), not published; reset to 0 after it");

static bool ac_temp_pulse_each;
module_param(ac_temp_pulse_each, bool, 0644);
MODULE_PARM_DESC(ac_temp_pulse_each,
		 "AC cores, DIAGNOSIS (28b T9): converter reset pulse chain by chain as in pass 1, instead of one pulse for all chains");

/* Shared memory words read for the log (clean-room spec 28 §2.3) */
#define AC_M_DUTY_CCK		0x0a4
#define AC_M_DUTY_OFDM		0x0b4
#define AC_M_CTS_DURATION	0x0b8	/* never written here (§3.12 point 3) */
#define AC_M_DUTY_THRESH	0x0d6

/* Core registers of the probe choice (§2.3) */
#define AC_D11_PROBE_49E	0x49e

/* Durations of the PHY watchdog, ticks of 1 s (§3.8, §3.9) */
#define AC_PCAL_MIN_S		120
#define AC_PCAL_MAX_S		900
#define AC_PCAL_COUNTDOWN	120
#define AC_PCAL_MEAS_AGE	120

#define P(c, a)		((a) + AC_PHY_CHAIN(c))
#define R(c, a)		((a) + AC_RADIO_CHAIN(c))

/* §3.5 step 3: the fourteen PHY registers saved, in this order */
static const u16 ac_t_phy[14] = {
	0x73e, 0x727, 0x73c, 0x721, 0x729, 0x720, 0x728,
	0x724, 0x736, 0x725, 0x739, 0x73a, 0x722, 0x734,
};

/* §3.5 step 4: the seven radio registers saved, in this order */
static const u16 ac_t_radio[7] = {
	0x16e, 0x00e, 0x161, 0x017, 0x15f, 0x024, 0x025,
};

/* §3.5 step 3: word W of the converter setting, by width code */
#define AC_T_W20	0xd5eb
#define AC_T_W40	0x45ea
#define AC_T_W80	0x07f8

/*
 * Width field of the current channel of the PHY (last tune, clean-room spec 25), read
 * after the MAC suspension (28b §3.1 point 3). No correction by width.
 */
static u16 ac_t_word(struct brcms_ac *ac)
{
	switch (brcms_ac_cs_bw(ac->chanspec)) {
	case AC_BW_40:
		return AC_T_W40;
	case AC_BW_80:
		return AC_T_W80;
	default:
		return AC_T_W20;
	}
}

/*
 * Chains of the measurement and of the reset pulse: the current receive
 * mask of the PHY (28b §3.2 point 5). The driver never changes it (the
 * thermal protection only takes a TX chain out), so it is the receive mask
 * of the board: 7 on the board.
 */
u8 brcms_ac_rx_chains(struct brcms_ac *ac)
{
	u8 hw = BIT(ac->nchains) - 1;

	return (ac->rxchain ? ac->rxchain : hw) & hw;
}

/* TX chains of the board */
static u8 ac_t_board(struct brcms_ac *ac)
{
	u8 hw = BIT(ac->nchains) - 1;

	return (ac->txchain ? ac->txchain : hw) & hw;
}

/*
 * TX chains in service: the board's less the chain the thermal protection
 * took out (28b §3.4 step 5). It is also the "current TX mask" the MAC
 * notified to the PHY last (28b §3.3).
 */
u8 brcms_ac_tx_inservice(struct brcms_ac *ac)
{
	u8 board = ac_t_board(ac), m = board & ~READ_ONCE(ac->temp.removed);

	return m ? m : board;
}

/* TX streams in service = chains in service (28b §3.4 step 5) */
u8 brcms_ac_tx_nss(struct brcms_ac *ac)
{
	return hweight8(brcms_ac_tx_inservice(ac));
}

/*
 * Diagnosis of T3: the three radio
 * registers that read 0 after the restore, read at eight points. Reads
 * only, all while the MAC is suspended:
 *  0 after the suspension, before step 2 (state left by the previous run)
 *  1 after the PHY writes of step 3, before the radio save of step 4
 *  2 after the radio writes of step 4 for the chain
 *  3 after the four means of step 6
 *  4 after the PHY restore of step 8, before the radio restore
 *  5 right after the radio restore
 *  6 50 us later
 *  7 after the undo of the read preparation (T3 time)
 */
#define AC_TP_N		8
static const u16 ac_tp_reg[3] = { 0x00e, 0x017, 0x024 };

static void ac_tp_take(struct brcms_ac *ac, u16 tp[][3][AC_TP_N], u8 mask,
		       int c_only, int pt)
{
	int c, r;

	if (!ac_temp_trace)
		return;
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)) || (c_only >= 0 && c != c_only))
			continue;
		for (r = 0; r < 3; r++)
			tp[c][r][pt] = brcms_ac_radio_read(ac,
						ac_tp_reg[r] + AC_RADIO_CHAIN(c));
	}
}

static void ac_tp_log(struct brcms_ac *ac, u16 tp[][3][AC_TP_N], u8 mask)
{
	int c, r;

	if (!ac_temp_trace)
		return;
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		for (r = 0; r < 3; r++)
			ac_info(ac, "J8-28-T3P: chain %d radio %03x at points 0-7: %04x %04x %04x %04x %04x %04x %04x %04x\n",
				c, ac_tp_reg[r],
				tp[c][r][0], tp[c][r][1], tp[c][r][2],
				tp[c][r][3], tp[c][r][4], tp[c][r][5],
				tp[c][r][6], tp[c][r][7]);
	}
}

/*
 * Clean-room spec 30 V4 (reads only, with ac_tssi_trace): radio 0x04E of each chain
 * before step 2, under the PHY forcings of step 3 (0x722 bit 2 at 1, 0x734
 * bits 2:0 at 0), after the means of step 6, and at the end.
 */
static void ac_v4_take(struct brcms_ac *ac, u16 v4[][AC_NCHAIN], int pt)
{
	int c;

	if (!brcms_ac_tssi_trace())
		return;
	for (c = 0; c < ac->nchains && c < AC_NCHAIN; c++)
		v4[pt][c] = brcms_ac_radio_read(ac, 0x04e + AC_RADIO_CHAIN(c));
}

/*
 * Read of 0x012 or 0x013 (28b §3.2 point 4): the value shifted right by two
 * bits, WITHOUT mask, less 1 024 when it is 512 or more. Bits 11:2 in two's
 * complement while bits 15:12 read 0; otherwise the value leaves -512..511
 * (seen by T2).
 */
int brcms_ac_aux_val(u16 raw)
{
	int v = raw >> 2;

	return v >= 512 ? v - 1024 : v;
}

/* ---------------------------------------------------------------------- */
/* Tables (§4), extracted on the board by a1470-fwcutter (format 5)         */
/* ---------------------------------------------------------------------- */

void brcms_ac_temp_tables(struct brcms_ac *ac)
{
	struct brcms_ac_temp *t = &ac->temp;
	struct device *dev = &ac->core->dev;
	const struct firmware *fw;
	int c, ret;

	t->div_ok = false;
	t->mask_ok = false;
	ret = firmware_request_nowarn(&fw, AC_FW_DIR "tempsense-div.bin", dev);
	if (ret) {
		ac_warn(ac, "J8-28: tempsense-div.bin missing (%d): temperature measurement closed (run a1470-fwcutter, format 5)\n",
			ret);
	} else {
		if (fw->size != 4 * AC_NCHAIN) {
			ac_err(ac, "J8-28: tempsense-div.bin: %zu bytes, expected %u: temperature measurement closed\n",
			       fw->size, 4 * AC_NCHAIN);
		} else {
			t->div_ok = true;
			for (c = 0; c < AC_NCHAIN; c++) {
				t->div[c] = (s32)get_unaligned_le32(fw->data +
								    4 * c);
				if (!t->div[c])
					t->div_ok = false;
			}
			if (!t->div_ok)
				ac_err(ac, "J8-28: tempsense-div.bin: a divisor is 0: temperature measurement closed\n");
		}
		release_firmware(fw);
	}

	ret = firmware_request_nowarn(&fw, AC_FW_DIR "thermal-chain-mask.bin",
				      dev);
	if (ret) {
		ac_warn(ac, "J8-28: thermal-chain-mask.bin missing (%d): thermal protection closed (run a1470-fwcutter, format 5)\n",
			ret);
	} else {
		if (fw->size != sizeof(t->cmask)) {
			ac_err(ac, "J8-28: thermal-chain-mask.bin: %zu bytes, expected %zu: thermal protection closed\n",
			       fw->size, sizeof(t->cmask));
		} else {
			memcpy(t->cmask, fw->data, sizeof(t->cmask));
			t->mask_ok = true;
		}
		release_firmware(fw);
	}
	ac_info(ac, "J8-28: temperature tables: divisors %s, reduced chain masks %s (mask 7 -> %x, clean-room spec 28 §3.6 expects 1)\n",
		t->div_ok ? "loaded" : "ABSENT", t->mask_ok ? "loaded" : "ABSENT",
		t->mask_ok ? t->cmask[7] : 0);
}

/* ---------------------------------------------------------------------- */
/* Auxiliary converter (§3.3 steps 1, 7, 10)                                */
/* ---------------------------------------------------------------------- */

/* §3.3 step 1 (shared with the idle measurement, ac_tssi.c) */
void brcms_ac_aux_prepare(struct brcms_ac *ac, struct brcms_ac_rd_prep *p)
{
	p->b1_19e = brcms_ac_phy_read(ac, ACPHY_RXFE_CTL) & BIT(1);
	p->b9_40f = brcms_ac_phy_read(ac, 0x40f) & BIT(9);
	brcms_ac_phy_mod(ac, 0x40f, BIT(9), 0);
	p->r394 = brcms_ac_phy_read(ac, 0x394);
}

/* §3.3 step 10 */
void brcms_ac_aux_undo(struct brcms_ac *ac, const struct brcms_ac_rd_prep *p)
{
	brcms_ac_phy_mod(ac, ACPHY_RXFE_CTL, BIT(1), BIT(1));
	brcms_ac_phy_write(ac, 0x394, p->r394);
	brcms_ac_phy_mod(ac, 0x40f, BIT(9), p->b9_40f);
	brcms_ac_phy_mod(ac, ACPHY_RXFE_CTL, BIT(1), p->b1_19e);
}

/*
 * §3.3 step 7, rev. lot 28b (28b §3.2 point 1): ONE reset pulse for all the
 * chains of the mask. For each chain, in increasing order: read 0x739 and
 * write it back with bit 7 set, the same for 0x73A, then 0x725 with bits 9
 * and 2 set (full writes of the value read, modified); one wait of 1 us;
 * the values read written back in the reverse order of their reads (0x739
 * of chain 0 last). ac_temp_pulse_each (T9 diagnosis) plays the pulse of
 * pass 1 instead, chain by chain with one wait each.
 */
void brcms_ac_aux_pulse(struct brcms_ac *ac, u8 mask)
{
	u16 v[AC_NCHAIN][3];
	static const u16 reg[3] = { 0x739, 0x73a, 0x725 };
	static const u16 set[3] = { BIT(7), BIT(7), BIT(9) | BIT(2) };
	bool each = ac_temp_pulse_each;
	int c, i;

	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < 3; i++) {
			v[c][i] = brcms_ac_phy_read(ac, P(c, reg[i]));
			brcms_ac_phy_write(ac, P(c, reg[i]), v[c][i] | set[i]);
		}
		if (each) {
			udelay(1);
			for (i = 2; i >= 0; i--)
				brcms_ac_phy_write(ac, P(c, reg[i]), v[c][i]);
		}
	}
	if (each)
		return;
	udelay(1);
	for (c = AC_NCHAIN - 1; c >= 0; c--) {
		if (!(mask & BIT(c)))
			continue;
		for (i = 2; i >= 0; i--)
			brcms_ac_phy_write(ac, P(c, reg[i]), v[c][i]);
	}
}

/* §3.3 step 7: choice of the probe 0x10 + c, bit 8 set */
void brcms_ac_probe_sel(struct brcms_ac *ac, int c)
{
	brcms_ac_phy_write(ac, 0x392, 0);
	brcms_ac_phy_write(ac, 0x393, 0);
	brcms_ac_mctrl(ac, 0x0000c000, 0);		/* 0x120 bits 15:14 */
	bcma_write16(ac->core, AC_D11_PROBE_49E, 0);
	brcms_ac_phy_write(ac, 0x394, 0x110 + c);
	brcms_ac_phy_write(ac, 0x392, 0xffff);
	brcms_ac_phy_write(ac, 0x393, 0xffff);
}

/* ---------------------------------------------------------------------- */
/* Temperature (§3.5)                                                      */
/* ---------------------------------------------------------------------- */

/* §3.5 step 3, writes for chain c */
static void ac_t_phy_force(struct brcms_ac *ac, int c, u16 w)
{
	brcms_ac_phy_write(ac, P(c, 0x73e), 0);
	brcms_ac_phy_mod(ac, P(c, 0x727), BIT(1), BIT(1));
	brcms_ac_phy_mod(ac, P(c, 0x73c), 0x000e, 1 << 1);
	brcms_ac_phy_mod(ac, P(c, 0x727), BIT(0), BIT(0));
	brcms_ac_phy_mod(ac, P(c, 0x73c), BIT(0), BIT(0));
	brcms_ac_phy_mod(ac, P(c, 0x721), BIT(8), BIT(8));
	brcms_ac_phy_mod(ac, P(c, 0x729), BIT(8), 0);
	brcms_ac_phy_mod(ac, P(c, 0x720), BIT(5), BIT(5));
	brcms_ac_phy_mod(ac, P(c, 0x728), BIT(5), BIT(5));
	brcms_ac_phy_mod(ac, P(c, 0x720), BIT(6), BIT(6));
	brcms_ac_phy_mod(ac, P(c, 0x728), BIT(6), 0);
	brcms_ac_phy_mod(ac, P(c, 0x720), BIT(4), BIT(4));
	brcms_ac_phy_mod(ac, P(c, 0x728), BIT(4), BIT(4));
	brcms_ac_phy_write(ac, P(c, 0x736), 0x154);
	brcms_ac_phy_write(ac, P(c, 0x724), 0x3ff);
	/* converter setting from W */
	brcms_ac_phy_mod(ac, P(c, 0x73a), 0x0007, w & 0x3);
	brcms_ac_phy_mod(ac, P(c, 0x725), BIT(5), BIT(5));
	brcms_ac_phy_mod(ac, P(c, 0x739), 0x007e, ((w >> 3) & 0x3f) << 1);
	brcms_ac_phy_mod(ac, P(c, 0x725), BIT(1), BIT(1));
	brcms_ac_phy_mod(ac, P(c, 0x73a), BIT(3), ((w >> 9) & 1) << 3);
	brcms_ac_phy_mod(ac, P(c, 0x725), BIT(6), BIT(6));
	brcms_ac_phy_mod(ac, P(c, 0x73a), BIT(4), ((w >> 10) & 1) << 4);
	brcms_ac_phy_mod(ac, P(c, 0x725), BIT(7), BIT(7));
	brcms_ac_phy_mod(ac, P(c, 0x73a), BIT(6) | BIT(5),
			 ((w >> 12) & 1) << 6);
	brcms_ac_phy_mod(ac, P(c, 0x725), BIT(8), BIT(8));
	brcms_ac_phy_mod(ac, P(c, 0x734), 0x0007, 0);
	brcms_ac_phy_mod(ac, P(c, 0x722), BIT(2), BIT(2));
}

/* §3.5 step 4, writes for chain c */
static void ac_t_radio_force(struct brcms_ac *ac, int c)
{
	brcms_ac_radio_mod(ac, R(c, 0x161), BIT(14), BIT(14));
	brcms_ac_radio_mod(ac, R(c, 0x00e), BIT(0), BIT(0));
	brcms_ac_radio_mod(ac, R(c, 0x161), BIT(12), BIT(12));
	brcms_ac_radio_mod(ac, R(c, 0x017), BIT(0), BIT(0));
	brcms_ac_radio_mod(ac, R(c, 0x017), BIT(1), 0);
	brcms_ac_radio_mod(ac, R(c, 0x15f), BIT(13), BIT(13));
	brcms_ac_radio_mod(ac, R(c, 0x025), 0x03ff, 0x091);
	brcms_ac_radio_mod(ac, R(c, 0x15f), BIT(14), BIT(14));
	brcms_ac_radio_mod(ac, R(c, 0x024), 0x0700, 3 << 8);
}

/* §3.5 step 6: the four means of chain c (reads of 28b §3.2 point 4) */
static void ac_t_read_chain(struct brcms_ac *ac, int c, s16 *mv)
{
	int m, k, sum;

	brcms_ac_probe_sel(ac, c);
	for (m = 0; m < 4; m++) {
		brcms_ac_radio_mod(ac, R(c, 0x16e), BIT(1), BIT(1));
		brcms_ac_radio_mod(ac, R(c, 0x00e), BIT(1),
				   (m & 1) ? 0 : BIT(1));
		brcms_ac_radio_mod(ac, R(c, 0x16e), BIT(0), BIT(0));
		brcms_ac_radio_mod(ac, R(c, 0x00e), BIT(2),
				   m < 2 ? 0 : BIT(2));
		udelay(10);
		sum = 0;
		for (k = 0; k < 8; k++)
			sum += brcms_ac_aux_val(brcms_ac_phy_read(ac, 0x013));
		mv[m] = sum >> 3;	/* arithmetic shift (step 6) */
	}
}

/*
 * §3.5 step 7, rev. lot 28b (28b §3.2 point 3): everything in 32-bit signed
 * arithmetic. The product D x 8 766 x 128 wraps modulo 2^32 (|D| >= 1 914);
 * both divisions truncate toward zero; (S + 1 902 100) / 16 384 truncates
 * toward zero, is brought to 16 bits signed, then the tempoffset correction
 * is added on 16 bits. *t64 gets the same computation in 64 bits (T8).
 */
static s16 ac_t_compute(struct brcms_ac *ac, u8 mask, const s32 *d,
			 s16 *t64)
{
	struct brcms_ac_temp *t = &ac->temp;
	s32 s = 0, n = 0, term;
	s64 s64sum = 0, term64;
	int c;

	for (c = 0; c < AC_NCHAIN; c++)
		if (mask & BIT(c))
			n++;
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		term = (s32)((u32)d[c] * 8766u * 128u);
		term /= t->div[c];
		term /= n;
		s = (s32)((u32)s + (u32)term);
		term64 = div_s64((s64)d[c] * 8766 * 128, t->div[c]);
		s64sum += div_s64(term64, n);
	}
	*t64 = (s16)div_s64(s64sum + 1902100, 16384) + ac->cal.tempoffset;
	return (s16)((s16)((s32)((u32)s + 1902100u) / 16384) +
		     ac->cal.tempoffset);
}

/*
 * One measurement (§3.5). Returns 0 with *out in degrees C, or a negative
 * error (table absent, core not running, MAC not suspended). The registers
 * saved are put back (step 8), then read back against their value before
 * the measurement (T3). w_force: 0, or the W of another width (T7, not
 * published: neither the last value nor the protection see it).
 */
static int ac_temp_measure_w(struct brcms_ac *ac, s16 *out, u16 w_force)
{
	struct brcms_ac_temp *t = &ac->temp;
	u16 ph[AC_NCHAIN][ARRAY_SIZE(ac_t_phy)];
	u16 ra[AC_NCHAIN][ARRAY_SIZE(ac_t_radio)];
	u16 phb[AC_NCHAIN][ARRAY_SIZE(ac_t_phy)];	/* before (T3) */
	u16 rab[AC_NCHAIN][ARRAY_SIZE(ac_t_radio)];
	u16 tp[AC_NCHAIN][3][AC_TP_N] = {};
	u16 v4[4][AC_NCHAIN] = {};
	u16 r19e, w, v, b394, b40f;
	struct brcms_ac_rd_prep p;
	u8 mask = brcms_ac_rx_chains(ac);
	s16 mv[AC_NCHAIN][4] = {};
	s32 dv[AC_NCHAIN] = {};
	unsigned int bad = 0, forced = 0;
	int c, i, d, m;
	bool d_pos = false, d_neg = false, range_ok = true, t8;
	s16 temp, temp64;

	if (!t->div_ok)
		return -ENOENT;
	if (!ac->hw_up || !ac->radio_on || !brcms_ac_core_live(ac))
		return -ENODEV;
	if (!brcms_ac_mac_suspend(ac)) {				/* 1 */
		brcms_ac_mac_enable(ac);
		t->fail++;
		return -EIO;
	}

	ac_tp_take(ac, tp, mask, -1, 0);
	ac_v4_take(ac, v4, 0);

	/*
	 * T3 reference: every register of the measurement, read before
	 * anything is written. The saves of steps 3 to 5 stay those of the
	 * spec and are what step 8 writes back; but on the board, radio
	 * 0x00E, 0x017 and 0x024 read otherwise under the PHY forcings of
	 * step 3 (trace of 21/11/2026: 0000 before, 0001/0011/0003 saved,
	 * 0000 after), so T3 compares with the value before the
	 * measurement, as its wording says.
	 */
	b394 = brcms_ac_phy_read(ac, 0x394);
	b40f = brcms_ac_phy_read(ac, 0x40f) & BIT(9);
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < ARRAY_SIZE(ac_t_phy); i++)
			phb[c][i] = brcms_ac_phy_read(ac, P(c, ac_t_phy[i]));
		for (i = 0; i < ARRAY_SIZE(ac_t_radio); i++)
			rab[c][i] = brcms_ac_radio_read(ac, R(c, ac_t_radio[i]));
	}

	r19e = brcms_ac_phy_read(ac, ACPHY_RXFE_CTL);			/* 2 */
	brcms_ac_phy_mod(ac, ACPHY_RXFE_CTL, BIT(6) | BIT(7) | BIT(8), 0);

	w = w_force ? w_force : ac_t_word(ac);				/* 3 */
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < ARRAY_SIZE(ac_t_phy); i++)
			ph[c][i] = brcms_ac_phy_read(ac, P(c, ac_t_phy[i]));
		ac_t_phy_force(ac, c, w);
	}
	ac_tp_take(ac, tp, mask, -1, 1);
	ac_v4_take(ac, v4, 1);	/* 0x722 bit 2 at 1, 0x734 bits 2:0 at 0 */
	for (c = 0; c < AC_NCHAIN; c++) {				/* 4 */
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < ARRAY_SIZE(ac_t_radio); i++)
			ra[c][i] = brcms_ac_radio_read(ac, R(c, ac_t_radio[i]));
		ac_t_radio_force(ac, c);
		ac_tp_take(ac, tp, mask, c, 2);
	}

	brcms_ac_aux_prepare(ac, &p);					/* 5 */
	brcms_ac_aux_pulse(ac, mask);

	for (c = 0; c < AC_NCHAIN; c++)					/* 6 */
		if (mask & BIT(c))
			ac_t_read_chain(ac, c, mv[c]);
	ac_tp_take(ac, tp, mask, -1, 3);
	ac_v4_take(ac, v4, 2);

	brcms_ac_phy_write(ac, ACPHY_RXFE_CTL, r19e);			/* 8 */
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < ARRAY_SIZE(ac_t_phy); i++)
			brcms_ac_phy_write(ac, P(c, ac_t_phy[i]), ph[c][i]);
	}
	ac_tp_take(ac, tp, mask, -1, 4);
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < ARRAY_SIZE(ac_t_radio); i++)
			brcms_ac_radio_write(ac, R(c, ac_t_radio[i]), ra[c][i]);
	}
	ac_tp_take(ac, tp, mask, -1, 5);
	if (ac_temp_trace)
		udelay(50);
	ac_tp_take(ac, tp, mask, -1, 6);
	brcms_ac_aux_undo(ac, &p);
	ac_tp_take(ac, tp, mask, -1, 7);
	ac_v4_take(ac, v4, 3);

	/*
	 * T3: everything the measurement touched reads back equal to its
	 * value before the measurement, MAC still suspended. A save of the
	 * spec that differs from that value is only noted (read under the
	 * forcings), once per load and with ac_temp_log.
	 */
	if (brcms_ac_phy_read(ac, ACPHY_RXFE_CTL) != r19e)
		bad++;
	if (brcms_ac_phy_read(ac, 0x394) != b394)
		bad++;
	if ((brcms_ac_phy_read(ac, 0x40f) & BIT(9)) != b40f)
		bad++;
	if (p.r394 != b394 || p.b9_40f != b40f)
		forced++;
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < ARRAY_SIZE(ac_t_phy); i++) {
			v = brcms_ac_phy_read(ac, P(c, ac_t_phy[i]));
			if (v != phb[c][i]) {
				if (!bad || ac_temp_log)
					ac_warn(ac, "J8-28-T3: chain %d PHY %03x reads %04x, %04x before the measurement (saved %04x)\n",
						c, ac_t_phy[i], v, phb[c][i],
						ph[c][i]);
				bad++;
			}
			if (ph[c][i] != phb[c][i]) {
				if (!t->t3_forced || ac_temp_log)
					ac_info(ac, "J8-28-T3: chain %d PHY %03x saved %04x, %04x before the measurement (read under the forcings; not a T3 failure)\n",
						c, ac_t_phy[i], ph[c][i],
						phb[c][i]);
				forced++;
			}
		}
		for (i = 0; i < ARRAY_SIZE(ac_t_radio); i++) {
			v = brcms_ac_radio_read(ac, R(c, ac_t_radio[i]));
			if (v != rab[c][i]) {
				if (!bad || ac_temp_log)
					ac_warn(ac, "J8-28-T3: chain %d radio %03x reads %04x, %04x before the measurement (saved %04x)\n",
						c, ac_t_radio[i], v, rab[c][i],
						ra[c][i]);
				bad++;
			}
			if (ra[c][i] != rab[c][i]) {
				if (!t->t3_forced || ac_temp_log)
					ac_info(ac, "J8-28-T3: chain %d radio %03x saved %04x, %04x before the measurement (read under the forcings; not a T3 failure)\n",
						c, ac_t_radio[i], ra[c][i],
						rab[c][i]);
				forced++;
			}
		}
	}
	brcms_ac_mac_enable(ac);
	ac_tp_log(ac, tp, mask);
	if (brcms_ac_tssi_trace())
		ac_info(ac, "J8-30-V4: radio 0x04e c0 c1 c2 before step 2: %04x %04x %04x; after the PHY forcings of step 3 (0x722 bit 2 at 1, 0x734 bits 2:0 at 0): %04x %04x %04x; after the means of step 6: %04x %04x %04x; at the end: %04x %04x %04x (bits 11:9 at 0 under the forcings: %s)\n",
			v4[0][0], v4[0][1], v4[0][2], v4[1][0], v4[1][1],
			v4[1][2], v4[2][0], v4[2][1], v4[2][2], v4[3][0],
			v4[3][1], v4[3][2],
			!((v4[1][0] | v4[1][1] | v4[1][2]) & 0x0e00) ? "yes" : "no");

	/* 7: computation (AC-PHY rev. 0 and 1), no correction by width */
	for (c = 0; c < AC_NCHAIN; c++) {
		if (!(mask & BIT(c)))
			continue;
		for (m = 0; m < 4; m++)
			range_ok &= mv[c][m] >= -512 && mv[c][m] <= 511;
		d = mv[c][1] + mv[c][3] - mv[c][0] - mv[c][2];
		dv[c] = d;
		d_pos |= d > 0;
		d_neg |= d < 0;
		if (abs(d) > t->d_absmax)
			t->d_absmax = abs(d);
	}
	temp = ac_t_compute(ac, mask, dv, &temp64);
	t8 = temp == temp64;
	if (!t8)
		t->t8_differ++;

	if (bad)
		t->t3_bad++;
	if (forced)
		t->t3_forced++;
	*out = temp;
	if (w_force) {			/* T7: not published */
		ac_info(ac, "J8-28b-T7: %d C measured with W %04x instead of %04x (width code %u), not published: M c0 %d %d %d %d D %d; c1 %d %d %d %d D %d; c2 %d %d %d %d D %d; T3 %s\n",
			temp, w, ac_t_word(ac), brcms_ac_cs_bw(ac->chanspec),
			mv[0][0], mv[0][1], mv[0][2], mv[0][3], dv[0],
			mv[1][0], mv[1][1], mv[1][2], mv[1][3], dv[1],
			mv[2][0], mv[2][1], mv[2][2], mv[2][3], dv[2],
			bad ? "DIFFERS" : "ok");
		return 0;
	}
	memcpy(t->m, mv, sizeof(t->m));
	memcpy(t->d, dv, sizeof(t->d));
	t->meas_mask = mask;
	t->last_w = w;
	t->n++;
	if (!t->valid || temp < t->min)
		t->min = temp;
	if (!t->valid || temp > t->max)
		t->max = temp;
	t->valid = true;
	t->last = temp;							/* 9 */

	/* T2: means within -512..511, D of the same sign; T8: 32 = 64 bits */
	if (ac_temp_log || bad || !range_ok || (d_pos && d_neg) || !t8)
		ac_info(ac, "J8-28-T: %d C (chains %x, width code %u, W %04x, pulse %s): M c0 %d %d %d %d D %d; c1 %d %d %d %d D %d; c2 %d %d %d %d D %d; T2 means %s, D signs %s; T8 32/64 bits %d/%d %s; T3 %s (%u differ from before; %u saves read under the forcings); 0x0B8 %04x\n",
			temp, mask, brcms_ac_cs_bw(ac->chanspec), w,
			ac_temp_pulse_each ? "chain by chain (T9)" : "one for all",
			mv[0][0], mv[0][1], mv[0][2], mv[0][3], dv[0],
			mv[1][0], mv[1][1], mv[1][2], mv[1][3], dv[1],
			mv[2][0], mv[2][1], mv[2][2], mv[2][3], dv[2],
			range_ok ? "in range" : "OUT OF -512..511",
			d_pos && d_neg ? "DIFFER" : "agree", temp, temp64,
			t8 ? "same" : "DIFFER",
			bad ? "DIFFERS" : "ok", bad, forced,
			brcms_ac_read_shm(ac, AC_M_CTS_DURATION));
	return 0;
}

static int ac_temp_measure(struct brcms_ac *ac, s16 *out)
{
	return ac_temp_measure_w(ac, out, 0);
}

/* ---------------------------------------------------------------------- */
/* Thermal protection (§3.6, §3.7)                                         */
/* ---------------------------------------------------------------------- */

/* High and low thresholds; *test when ac_temp_thresh is in use */
static void ac_thresholds(struct brcms_ac *ac, int *hi, int *lo, bool *test)
{
	int board = ac->cal.tempthresh;

	*test = ac_temp_thresh > 0 && ac_temp_thresh < board;
	*hi = *test ? ac_temp_thresh : board;
	*lo = *hi - ac->cal.temps_hysteresis;
}

/*
 * §3.6, rev. lot 28b (28b §3.3): TX chain mask the PHY side gives. The
 * table is indexed by the current TX mask (the one the MAC notified last,
 * i.e. the chains in service); with that mask at "chain 0 alone", or the
 * radio off, the last mask given is given again without a measurement. Hot
 * gives the table entry, cold the chains of the board, otherwise the last
 * mask given. Only its number of chains counts for the MAC side.
 */
static u8 ac_phy_chain_active(struct brcms_ac *ac)
{
	struct brcms_ac_temp *t = &ac->temp;
	u8 board = ac_t_board(ac), cur = brcms_ac_tx_inservice(ac), red;
	int hi, lo;
	bool test;
	s16 temp;

	if (!ac->radio_on || cur == 1)
		return t->phy_ret;
	if (ac_temp_measure(ac, &temp))			/* 1 */
		return t->phy_ret;
	ac_thresholds(ac, &hi, &lo, &test);
	red = t->cmask[cur];
	if (!red || (red & ~cur)) {
		if (!t->closed_logged)
			ac_err(ac, "J8-28-H: reduced mask %x for mask %x not a subset: thermal protection closed\n",
			       red, cur);
		t->closed_logged = true;
		t->hot = false;
		t->phy_ret = board;
		return board;
	}
	if (!t->hot && temp >= hi) {				/* 2 */
		t->hot = true;
		t->hot_events++;
		t->phy_ret = red;
		ac_warn(ac, "J8-28-H: %d C >= %d C%s: PHY state hot, current mask %x -> %x (C1)\n",
			temp, hi, test ? " (TEST threshold ac_temp_thresh)" : "",
			cur, red);
	} else if (t->hot && temp <= lo) {			/* 3 */
		t->hot = false;
		t->cold_events++;
		t->phy_ret = board;
		ac_warn(ac, "J8-28-H: %d C <= %d C%s: PHY state cold, mask of the board %x\n",
			temp, lo, test ? " (TEST threshold ac_temp_thresh)" : "",
			board);
	}
	return t->phy_ret;					/* 4 */
}

/* Chain out of service (applied), 0 = none; read by the transmit path */
u8 brcms_ac_temp_removed(struct brcms_ac *ac)
{
	return READ_ONCE(ac->temp.removed);
}

/* ---------------------------------------------------------------------- */
/* Change of the TX chains in service (clean-room spec 28b §3.4)                      */
/* ---------------------------------------------------------------------- */

/* VHT TX MCS map bounded to nss streams: the others "not supported" */
static u16 ac_vht_map_bound(u16 map, u8 nss)
{
	int i;

	for (i = nss; i < 8; i++)
		map |= IEEE80211_VHT_MCS_NOT_SUPPORTED << (2 * i);
	return map;
}

/*
 * Step 6, VHT announce: in the VHT capabilities element of a beacon or of
 * a probe response (elements from ies, len bytes), the TX MCS set is
 * bounded to the streams in service; the RX set is left alone. Returns
 * true when an element was bounded. Nothing while all chains serve.
 */
bool brcms_ac_vht_ie_bound(struct brcms_ac *ac, u8 *ies, unsigned int len)
{
	u8 nss = brcms_ac_tx_nss(ac), *e = ies;
	u16 map, nmap;

	if (!ac->vht || nss >= hweight8(ac_t_board(ac)))
		return false;
	while (e + 2 <= ies + len && e + 2 + e[1] <= ies + len) {
		if (e[0] == WLAN_EID_VHT_CAPABILITY && e[1] >= 12) {
			/* capabilities (4), RX map, RX highest, then TX map */
			map = get_unaligned_le16(e + 2 + 8);
			nmap = ac_vht_map_bound(map, nss);
			if (nmap != map) {
				put_unaligned_le16(nmap, e + 2 + 8);
				ac->temp.vht_patched++;
			}
			return true;
		}
		e += 2 + e[1];
	}
	return false;
}

/* Step 6: VHT TX set of the band, beacon and probe response of the microcode */
static void ac_txc_announce(struct brcms_ac *ac)
{
	struct brcms_ac_temp *t = &ac->temp;
	struct ieee80211_sta_vht_cap *v = &ac->band.vht_cap;
	u8 nss = brcms_ac_tx_nss(ac);

	if (ac->vht && v->vht_supported) {
		if (!t->vht_bounded) {
			t->vht_tx_map0 = v->vht_mcs.tx_mcs_map;
			t->vht_bounded = true;
		}
		v->vht_mcs.tx_mcs_map = cpu_to_le16(ac_vht_map_bound(
				le16_to_cpu(t->vht_tx_map0), nss));
		if (nss >= hweight8(ac_t_board(ac))) {
			v->vht_mcs.tx_mcs_map = t->vht_tx_map0;
			t->vht_bounded = false;
		}
	}
	if (!ac->ap.up)
		return;
	/* access point: probe response template and beacon made again */
	brcms_ac_mac_suspend(ac);
	brcms_ac_prs_write(ac);
	brcms_ac_mac_enable(ac);
	brcms_ac_bcn_update(ac);
}

/*
 * Steps 5 to 7: applied with the FIFOs 0 to 3 empty (removal) or at once
 * (chains added). Mutex held.
 */
static void ac_txc_apply(struct brcms_ac *ac, const char *how)
{
	struct brcms_ac_temp *t = &ac->temp;
	u8 board = ac_t_board(ac), prev = brcms_ac_tx_inservice(ac);
	unsigned int pend = brcms_ac_tx_pending03(ac);
	unsigned int ms = t->hold ? jiffies_to_msecs(jiffies - t->hold_j) : 0;
	bool was_hold = t->hold;
	u16 r401, r160, w[6];
	bool cm_ok;

	brcms_ac_mac_suspend(ac);
	WRITE_ONCE(t->removed, t->want_rm);				/* 5 */
	brcms_ac_chainmask_shm(ac);
	/*
	 * J8 pass 3c (clean-room spec 32 §3.4, M2): the twelve rate entries rewritten
	 * for the new number of chains, MAC suspended as for the beacon;
	 * stricter than the original driver, which waits for the next
	 * calculation of the targets. Without ac_clm the fields stay 0.
	 */
	brcms_ac_rate_att_write(ac);
	brcms_ac_write_shm(ac, AC_M_DUTY_THRESH, 0);	/* clean-room spec 28 §3.7 */
	cm_ok = brcms_ac_chainmask_ok(ac, w);
	/* 7: 0x401 is never written here; read back for C3 */
	r401 = brcms_ac_phy_read(ac, 0x401);
	r160 = brcms_ac_phy_read(ac, 0x160);
	brcms_ac_mac_enable(ac);
	t->applied++;
	ac_txc_announce(ac);						/* 6 */
	t->hold = false;
	t->hold_logged = false;
	brcms_ac_tx_hold(ac, false);
	ac_warn(ac, "J8-28b-C%s: TX chains %x -> %x in service (%s), %u stream(s); %s: FIFOs 0-3 pending %u, held %u ms, frames handed over during the hold %u; chain words %04x %04x %04x %04x %04x (%s); C3: 0x401 %04x (bits 2:0 %x, 6:4 %x), 0x160 bits 2:0 %x; VHT TX map of the band %04x\n",
		t->want_rm ? "1" : "5", prev, board & ~t->want_rm,
		t->want_rm ? "chain taken out" : "chains back", hweight8(board & ~t->want_rm),
		how, pend, ms, t->posted_in_hold, w[0], w[1], w[2], w[3], w[4],
		cm_ok ? "as computed" : "DIFFER", r401, r401 & 7, (r401 >> 4) & 7,
		r160 & 7, le16_to_cpu(ac->band.vht_cap.vht_mcs.tx_mcs_map));
	if (was_hold && (pend || t->posted_in_hold))
		ac_err(ac, "J8-28b-C1: FIFOs not empty (%u) or frames handed over during the hold (%u)\n",
		       pend, t->posted_in_hold);
	brcms_ac_txpwr_check(ac, t->want_rm ? "J8-28b-C3" : "J8-28b-C5");
	brcms_ac_clm_m2(ac, prev, board & ~t->want_rm);	/* clean-room spec 32 M2 */
	brcms_ac_bf_txchains(ac, prev, board & ~t->want_rm);	/* clean-room spec 37 §3.4 */
}

/*
 * Steps 1 to 4: the thermal requester asks for the chains of the board
 * less rm. A removal with frames in the FIFOs 0 to 3 holds every new frame
 * (mac80211 queues stopped) until they are empty; an addition, or a removal
 * with empty FIFOs, is applied at once. Mutex held.
 */
static void ac_txc_request(struct brcms_ac *ac, u8 rm)
{
	struct brcms_ac_temp *t = &ac->temp;
	u8 board = ac_t_board(ac), want = board & ~rm;
	u8 cur = brcms_ac_tx_inservice(ac);

	t->want_rm = rm;
	if (!want || (want & ~board)) {				/* 1 */
		ac_err(ac, "J8-28b: chain mask %x refused (board %x)\n", want,
		       board);
		t->want_rm = READ_ONCE(t->removed);
		return;
	}
	if (want == cur) {
		if (t->hold) {		/* nothing to change any more */
			t->hold = false;
			brcms_ac_tx_hold(ac, false);
		}
		return;
	}
	/* 2: several chains to one: no forced rates, no STBC here; nothing */
	if ((cur & ~want) && brcms_ac_tx_pending03(ac)) {		/* 3 */
		if (!t->hold) {
			t->hold = true;
			t->hold_j = jiffies;
			t->posted_in_hold = 0;
			t->holds++;
			brcms_ac_tx_hold(ac, true);
		}
		ac_info(ac, "J8-28b-C1: chain change %x -> %x waits for the FIFOs 0-3 (%u frames pending): new frames held\n",
			cur, want, brcms_ac_tx_pending03(ac));
		/* a status may have emptied them meanwhile */
		if (!brcms_ac_tx_pending03(ac))
			ac_txc_apply(ac, "FIFOs empty right after the hold");
		return;
	}
	ac_txc_apply(ac, (cur & ~want) ? "FIFOs already empty" :	/* 4 */
		     "chains added, at once");
}

/* Step 4, from a status that emptied the FIFOs 0 to 3, or the watchdog */
void brcms_ac_txc_resume(struct brcms_ac *ac, const char *how)
{
	struct brcms_ac_temp *t = &ac->temp;

	if (!ac->hw_up || !t->hold)
		return;
	if (!brcms_ac_tx_pending03(ac)) {
		ac_txc_apply(ac, how);
		return;
	}
	if (!t->hold_logged && time_after(jiffies, t->hold_j + 5 * HZ)) {
		t->hold_logged = true;
		ac_warn(ac, "J8-28b-C1: chain change held for 5 s, FIFOs 0-3 still at %u frames\n",
			brcms_ac_tx_pending03(ac));
	}
}

void brcms_ac_txc_work(struct work_struct *w)
{
	struct brcms_ac *ac = container_of(w, struct brcms_ac, txc_work);

	mutex_lock(&ac->mtx);
	brcms_ac_txc_resume(ac, "FIFOs emptied at a status");
	mutex_unlock(&ac->mtx);
}

/*
 * §3.7 step 3, entry into the limited state: one chain of the current mask
 * out, in the order 1, 0, 2, among the candidates. Nothing if the TX
 * streams in service are fewer than the chains of the board (the driver
 * announces as many streams as chains).
 */
static u8 ac_chain_to_remove(struct brcms_ac *ac)
{
	static const u8 order[AC_NCHAIN] = { 1, 0, 2 };
	u8 board = ac_t_board(ac), cur = board & ~ac->temp.removed;
	int i;

	for (i = 0; i < AC_NCHAIN; i++)
		if (ac->temp.cand & cur & BIT(order[i]))
			return BIT(order[i]);
	return 0;
}

/* §3.7: at the end of each turn of the MAC watchdog, mutex held */
void brcms_ac_temp_upd(struct brcms_ac *ac)
{
	struct brcms_ac_temp *t = &ac->temp;
	u8 board = ac_t_board(ac), phymask, rm;
	bool limited;
	s16 temp, prev;

	if (!ac->hw_up)
		return;
	brcms_ac_txc_resume(ac, "FIFOs found empty by the watchdog");
	if (!t->div_ok)
		return;
	/* 28b T7 (diagnosis): one measurement with the W of another width */
	if (ac_temp_t7) {
		ac_temp_t7 = false;
		ac_temp_measure_w(ac, &temp,
				  brcms_ac_cs_bw(ac->chanspec) == AC_BW_20 ?
				  AC_T_W80 : AC_T_W20);
	}
	/* T1: a second measurement one second after the first, once */
	if (!t->t1_done && t->valid && t->n == 1 && t->cal_ref &&
	    ac->wd_ticks > t->cal_t) {
		prev = t->last;
		t->t1_done = true;
		if (!ac_temp_measure(ac, &temp))
			ac_info(ac, "J8-28-T1: %d C then %d C one second later (difference %d, at most 3 expected): %s\n",
				prev, temp, temp - prev,
				abs(temp - prev) <= 3 && temp >= 20 &&
				temp <= 110 ? "ok" : "CHECK");
	}
	if (!ac_temp)							/* 1 */
		return;
	if (ac->wd_ticks - t->t_upd < ac->cal.temps_period)
		return;
	t->t_upd = ac->wd_ticks;
	if (!t->mask_ok) {
		ac_temp_measure(ac, &temp);	/* published, no protection */
		return;
	}
	phymask = ac_phy_chain_active(ac);				/* 2 */
	/* the MAC keeps only the number of chains (28b §3.3 point 3) */
	limited = hweight8(phymask) < hweight8(board);
	if (limited == t->limited)
		return;
	t->limited = limited;						/* 3 */
	rm = limited ? ac_chain_to_remove(ac) : 0;
	/*
	 * Duty cycle: the "reduced" one is 0 (no limit) for the boards
	 * 0xC00 and 0xC01; the words are only read here, not rewritten, so
	 * that a limit the initial values may hold is never lifted. 0x0D6 is
	 * put to 0 with the change of chains (ac_txc_apply).
	 */
	ac_warn(ac, "J8-28-H: MAC side %s (PHY gave %x: %u chain(s), board %u): TX chains of the board less %x asked; duty 0x0A4 %04x 0x0B4 %04x (boardtype %03x); gain index and multipliers untouched\n",
		limited ? "LIMITED by the temperature" : "back to normal",
		phymask, hweight8(phymask), hweight8(board), rm,
		brcms_ac_read_shm(ac, AC_M_DUTY_CCK),
		brcms_ac_read_shm(ac, AC_M_DUTY_OFDM), ac->cal.boardtype);
	ac_txc_request(ac, rm);
}

/* ---------------------------------------------------------------------- */
/* PHY watchdog and periodic calibration (§3.8, §3.9)                      */
/* ---------------------------------------------------------------------- */

/* Association, BSS start, MAC init: full calibration asked (§3.9) */
void brcms_ac_temp_full_req(struct brcms_ac *ac, const char *why)
{
	ac->temp.full_req = why;
}

/* The full calibration that would run now: reference of §3.9 */
static void ac_pcal_full(struct brcms_ac *ac)
{
	struct brcms_ac_temp *t = &ac->temp;
	const char *why = t->full_req;
	s16 temp;
	int ret;

	t->full_req = NULL;
	ret = ac_temp_measure(ac, &temp);
	if (ret)
		temp = t->valid ? t->last : 0;
	t->cal_ref = true;
	t->cal_t = ac->wd_ticks;
	t->cal_temp = temp;
	t->cal_cs = ac->chanspec;
	t->countdown = 0;
	t->exam_logged = false;
	t->would_full++;
	ac_info(ac, "J8-28-P: a full calibration would run now (%s), after a temperature measurement: %d C%s, chanspec %04x; IQ calibrations only after a BSS start with ac_iqcal (J8-27 lines)\n",
		why, temp, ret ? " (no measurement: last value kept)" : "",
		t->cal_cs);
	/*
	 * Clean-room spec 28 §3.4 and §3.10: these four events mark "idle measurement
	 * to redo", which the full calibration consumes. Only that part of
	 * the calibration is played, and only with ac_tssi_idle (J8 pass 2).
	 */
	brcms_ac_tssi_cal(ac, why);
	/*
	 * J8 pass 6 (clean-room spec 27 §3.2, passe unique): after the idle measurement,
	 * the IQ calibrations, once per BSS start, closed unless ac_iqcal.
	 */
	brcms_ac_iqcal_full(ac, why);
}

/* §3.9, at turn 8 of the PHY watchdog: decided and logged, nothing run */
static void ac_pcal_decide(struct brcms_ac *ac)
{
	struct brcms_ac_temp *t = &ac->temp;
	unsigned int now = ac->wd_ticks, since;
	u8 delta = ac->cal.phycal_tempdelta;
	const char *why;
	bool measured = false;
	int dt = 0;
	s16 temp;

	if (!t->cal_ref)
		return;
	if (t->countdown) {						/* 1 */
		t->countdown--;
		return;
	}
	since = now - t->cal_t;
	if (since < AC_PCAL_MIN_S)					/* 2 */
		return;
	t->exams++;							/* 3 */
	if (!delta) {
		why = "phycal_tempdelta 0";
		goto cal;
	}
	if (!t->meas_here || now - t->meas_t > AC_PCAL_MEAS_AGE) {
		if (!ac_temp_measure(ac, &temp)) {
			t->meas_here = true;
			t->meas_t = now;
			measured = true;
		} else {
			temp = t->cal_temp;
		}
	} else {
		temp = t->cal_temp;	/* difference 0 */
	}
	dt = abs(temp - t->cal_temp);
	if (dt < delta && since < AC_PCAL_MAX_S &&
	    ac->chanspec == t->cal_cs) {
		t->countdown = AC_PCAL_COUNTDOWN;
		/* the first one after each reference always, then ac_temp_log */
		if (ac_temp_log || !t->exam_logged)
			ac_info(ac, "J8-28-P: examination %u at %u s: %d C (%s), %d C from the reference, %u s since, same channel: no calibration, countdown %u\n",
				t->exams, now, temp,
				measured ? "measured" : "reference kept", dt,
				since, AC_PCAL_COUNTDOWN);
		t->exam_logged = true;
		return;
	}
	why = dt >= delta ? "temperature moved" :
	      since >= AC_PCAL_MAX_S ? "900 s passed" : "channel changed";
	t->cal_temp = temp;
cal:
	t->would_cal++;
	ac_info(ac, "J8-28-P: a calibration in phases would start now (%s: %d C from the reference, %u s since it, chanspec %04x then %04x), %s search; NOTHING RUN (clean-room spec 27, project decision)\n",
		why, dt, since, t->cal_cs, ac->chanspec,
		ac->chanspec != t->cal_cs ? "full" : "refined");
	t->cal_t = now;
	t->cal_cs = ac->chanspec;
	t->exam_logged = false;
}

/* §3.8: one turn of the PHY watchdog, from the MAC watchdog, mutex held */
void brcms_ac_phy_watchdog(struct brcms_ac *ac)
{
	struct brcms_ac_temp *t = &ac->temp;

	t->phy_wd++;							/* 1 */
	if (!ac->hw_up || !ac->radio_on || !ac->chanspec)
		return;
	/*
	 * 2: window of the loop measure, only with the loop wanted (clean-room spec 16b
	 * §3.7): the short and normal window values are not in the specs; the
	 * window stays at 4, the value of clean-room spec 23 §3.6 step 7 (question of J8
	 * pass 2). 3: reception engines, not in this pass. 4 and 10: no
	 * Bluetooth. 6: excluded for the AC-PHY.
	 */
	if (!ac->scanning)	/* 5: measurements held while scanning */
		brcms_ac_noise_request(ac, AC_NOISE_PERIODIC);
	brcms_ac_noise_watchdog(ac);	/* 5: given up after 5 turns */
	if (ac->scanning) {						/* 7 */
		brcms_ac_crs_scan(ac);	/* clean-room spec 33 §3.2 point 2, S6 */
		brcms_ac_dsn_scan(ac);	/* J9 pass 25: clean-room spec 42 §3.2 */
		return;
	}
	if (t->full_req) {
		ac_pcal_full(ac);
	} else {
		ac_pcal_decide(ac);					/* 8 */
	}
	/*
	 * 9: the carrier sense threshold calibration (clean-room spec 33, J8 pass 5) runs
	 * on the measurement kept by the interrupt, off without ac_crs_cal;
	 * then the request for the next one (28b §3.5).
	 */
	brcms_ac_crs_turn(ac);
	/*
	 * J9 pass 25 (clean-room spec 42 §3.2): adaptive desense, then the mitigation,
	 * out of a scan; all closed by default (ac_dsn.c)
	 */
	brcms_ac_dsn_turn(ac);
	brcms_ac_noise_request(ac, AC_NOISE_THRESHOLD);
}

/* At each start of the radio (mac80211 start), mutex held */
void brcms_ac_temp_start(struct brcms_ac *ac)
{
	struct brcms_ac_temp *t = &ac->temp;
	int hi, lo;
	bool test;

	t->t_upd = 0;
	t->hot = false;
	t->limited = false;
	WRITE_ONCE(t->removed, 0);
	t->want_rm = 0;
	t->phy_ret = ac_t_board(ac);
	t->hold = false;
	t->hold_logged = false;
	brcms_ac_tx_hold(ac, false);
	if (t->vht_bounded) {		/* stopped while limited: band back */
		ac->band.vht_cap.vht_mcs.tx_mcs_map = t->vht_tx_map0;
		t->vht_bounded = false;
	}
	t->exam_logged = false;
	t->cand = ac_t_board(ac);
	t->t1_done = false;
	t->n = 0;
	t->valid = false;
	t->phy_wd = 0;
	t->cal_ref = false;
	t->countdown = 0;
	t->meas_here = false;
	t->closed_logged = false;
	t->full_req = "MAC init";
	brcms_ac_noise_start(ac);
	ac_thresholds(ac, &hi, &lo, &test);
	ac_info(ac, "J8-28: temperature %s every %u s; protection %s, thresholds %d/%d C%s (board %u/%u); periodic calibration decided only, phycal_tempdelta %u; 0x0B8 %04x 0x0D6 %04x 0x0A4 %04x 0x0B4 %04x\n",
		!t->div_ok ? "CLOSED (no divisors)" : ac_temp ? "tracked" :
		"NOT tracked (ac_temp=0)", ac->cal.temps_period,
		!t->div_ok || !t->mask_ok ? "CLOSED (table absent)" : "on",
		hi, lo, test ? " TEST (ac_temp_thresh)" : "",
		ac->cal.tempthresh, ac->cal.tempthresh - ac->cal.temps_hysteresis,
		ac->cal.phycal_tempdelta,
		brcms_ac_read_shm(ac, AC_M_CTS_DURATION),
		brcms_ac_read_shm(ac, AC_M_DUTY_THRESH),
		brcms_ac_read_shm(ac, AC_M_DUTY_CCK),
		brcms_ac_read_shm(ac, AC_M_DUTY_OFDM));
}

/* ---------------------------------------------------------------------- */
/* debugfs: /sys/kernel/debug/ieee80211/phyN/a1470-temp and -thermal       */
/* ---------------------------------------------------------------------- */

static int ac_temp_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;

	mutex_lock(&ac->mtx);
	if (ac->temp.valid)
		seq_printf(s, "%d\n", ac->temp.last);
	else
		seq_puts(s, "-\n");
	mutex_unlock(&ac->mtx);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_temp);

static int ac_thermal_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	struct brcms_ac_temp *t = &ac->temp;
	int hi, lo, c;
	bool test;

	mutex_lock(&ac->mtx);
	ac_thresholds(ac, &hi, &lo, &test);
	seq_printf(s, "temperature: %d C%s, width code %u, W %04x (no correction by width; not comparable from one width to another); min %d, max %d; measurements %u, failures %u, T3 differences %u (saves read under the forcings %u); T8 32/64-bit differences %u, largest |D| %d; reset pulse %s\n",
		   t->last, t->valid ? "" : " (none yet)",
		   brcms_ac_cs_bw(ac->chanspec), t->last_w, t->min, t->max,
		   t->n, t->fail, t->t3_bad, t->t3_forced, t->t8_differ,
		   t->d_absmax, ac_temp_pulse_each ? "chain by chain (T9)" :
		   "one for all chains");
	for (c = 0; c < AC_NCHAIN; c++)
		seq_printf(s, "chain %d%s: M %d %d %d %d, D %d\n", c,
			   t->meas_mask & BIT(c) ? "" : " (not measured)",
			   t->m[c][0], t->m[c][1], t->m[c][2], t->m[c][3],
			   t->d[c]);
	seq_printf(s, "tables: divisors %s, reduced masks %s; tracking %s every %u s\n",
		   t->div_ok ? "yes" : "no", t->mask_ok ? "yes" : "no",
		   ac_temp ? "on" : "off", ac->cal.temps_period);
	seq_printf(s, "protection: thresholds %d/%d C%s; PHY %s (last mask given %x), MAC %s; TX chains in service %x (%u streams), out of service %x, asked out %x; hot %u, cold %u\n",
		   hi, lo, test ? " (TEST)" : "", t->hot ? "hot" : "cold",
		   t->phy_ret, t->limited ? "limited" : "normal",
		   brcms_ac_tx_inservice(ac), brcms_ac_tx_nss(ac), t->removed,
		   t->want_rm, t->hot_events, t->cold_events);
	seq_printf(s, "chain changes (28b): held %u, applied %u, holding %s; frames handed over during a hold %u (C1: 0); rates brought to the streams in service %u; blocks with more streams than chains in service %u, with a chain out of service %u (C2: 0, 0); VHT elements bounded %u, band VHT TX map %04x\n",
		   t->holds, t->applied, t->hold ? "YES" : "no",
		   t->posted_in_hold, t->clamped, t->c2_wide, t->c2_outside,
		   t->vht_patched,
		   le16_to_cpu(ac->band.vht_cap.vht_mcs.tx_mcs_map));
	seq_printf(s, "periodic calibration (decided only): reference %s at %u s, %d C, chanspec %04x; examinations %u, would-be calibrations %u, full %u; countdown %u; PHY watchdog turns %u\n",
		   t->cal_ref ? "set" : "none", t->cal_t, t->cal_temp,
		   t->cal_cs, t->exams, t->would_cal, t->would_full,
		   t->countdown, t->phy_wd);
	brcms_ac_noise_show(ac, s);
	mutex_unlock(&ac->mtx);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_thermal);

void brcms_ac_temp_debugfs(struct brcms_ac *ac)
{
	struct dentry *dir = ac->hw->wiphy->debugfsdir;

	if (IS_ERR_OR_NULL(dir))
		return;
	ac->temp.dbg = debugfs_create_dir("a1470", dir);
	debugfs_create_file("temp", 0444, ac->temp.dbg, ac, &ac_temp_fops);
	debugfs_create_file("thermal", 0444, ac->temp.dbg, ac,
			    &ac_thermal_fops);
	brcms_ac_tssi_debugfs(ac, ac->temp.dbg);	/* J8 pass 2 */
	brcms_ac_crs_debugfs(ac, ac->temp.dbg);		/* J8 pass 5 */
	brcms_ac_dsn_debugfs(ac, ac->temp.dbg);		/* J9 pass 25 */
	brcms_ac_radar_debugfs(ac, ac->temp.dbg);	/* J9 pass 1 */
	brcms_ac_listen_debugfs(ac, ac->temp.dbg);	/* J9 pass 8 */
	brcms_ac_bf_debugfs(ac, ac->temp.dbg);		/* J9 pass 4 */
	brcms_ac_rxp_debugfs(ac, ac->temp.dbg);		/* J9 pass 5 */
	brcms_ac_probe_debugfs(ac, ac->temp.dbg);	/* J9 pass 10 */
	brcms_ac_txprobe_debugfs(ac, ac->temp.dbg);	/* J9 pass 11, part A */
	brcms_ac_rxhi_debugfs(ac, ac->temp.dbg);	/* J9 pass 11, part B */
	brcms_ac_coh_debugfs(ac, ac->temp.dbg);	/* J9 pass 12, part B */
	brcms_ac_txp_debugfs(ac, ac->temp.dbg);		/* J9 pass 7 */
	brcms_ac_push_debugfs(ac, ac->temp.dbg);	/* J9 pass 16 */
}

void brcms_ac_temp_debugfs_remove(struct brcms_ac *ac)
{
	debugfs_remove(ac->temp.dbg);
	ac->temp.dbg = NULL;
}
