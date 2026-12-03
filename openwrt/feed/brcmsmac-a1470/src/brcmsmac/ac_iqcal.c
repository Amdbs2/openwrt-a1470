// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: IQ calibrations of the AC-PHY rev 1 (BCM4360, radio
 * 2069 rev 4): transmit IQ and local oscillator leak by the
 * calibration engine of the PHY, receive IQ by a loopback tone, as one
 * single pass at the start of the access point.
 *
 * Specification of the a1470 project (clean room):
 * clean-room spec 27, §1 (registers), §3.2 (frame of a
 * pass), §3.3 (calibration gain), §3.4 and §3.4 bis (transmit calibration,
 * tone), §3.5 and §3.6 (results), §3.7 and §3.8 (receive calibration,
 * coefficients), §3.10 (what radiates), §4 (tables), §6 (A1 to A12); with
 * the project decision of 23/11/2026 to go by steps up to the level of the
 * original driver.
 *
 * Not ported (clean-room spec 27 §3.11): the spread series, the
 * relaunch on temperature or after 900 s, the snapshot of §3.9, the carrier
 * sense threshold calibration asked at the end, the sub-band 4 of the 5 GHz
 * band (the pass is refused there).
 *
 * Clean-room spec 27 §3.8 as revised on 30/11/2026, clean-room spec 43 §2.4bis, §1.2,
 * §2.4: the coefficients of
 * the receive calibration follow the revised spec, the cross term (m sin)
 * in 0x6A0 and the gain term (m cos) in 0x6A1, with s = -X / sqrt(PI PQ);
 * the arithmetic is in ac_iqrx.c (host test hosttest/iqrx.c). For the trial:
 *  - ac_iqcal_rx_var (0 to 3) chooses order x sign, 0 = the revised spec,
 *    3 = exactly the computation of passes 6 to 25;
 *  - ac_iqcal_rx_phase_only=1 writes the cross term only, the register of
 *    the gain term at its neutral value 0 (clean-room spec 27 §1.3, §3.8);
 *  - ac_iqcal_rx_freq=1 adds, in 80 MHz, the mode "according to the
 *    frequency" of §3.8 (0x210, 0x211, 0x212, 0x6A4 to 0x6AE). Its filter
 *    table (§4.5, 11 x 11 words) is a block of the original driver: it is
 *    read from rxiqcal-freq-filters.bin, which a1470-fwcutter does not
 *    extract yet (question of pass 26); without it the mode stays closed.
 *    Not in the spec, on the safe side: the filter, enabled on the chanspec
 *    of its calibration, is disabled (bit 0 of 0x211) on a tune to any
 *    other chanspec and enabled again when the tune comes back to it, since
 *    its taps were computed there (a scan leaves and returns).
 * 0x6A0/0x6A1 of each chain are logged at the start of the calibration,
 * after the write, and at each statistics period (J9-P26-H, clean-room spec 43 P5).
 * Nothing changes by default: the receive calibration stays asked by bit 0
 * of ac_iqcal only.
 *
 * Everything is closed by default. With ac_iqcal (bit 0 = receive, bit 1 =
 * transmit, bit 2 = also the per-index leak tables of §3.6), one pass runs
 * at the PHY watchdog turn that follows each start of a BSS. The tones are
 * played at the indices ac_iqcal_tx_idx and ac_iqcal_rx_idx (one value per
 * band, 127 = weakest by default), never stronger than the indices of the
 * original driver for the calibration concerned: 20 for the transmit
 * calibration, 10 in 2.4 GHz and 0 in 5 GHz for the receive one (clean-room spec 27
 * §3.3, §3.7 step 10 a). A value stronger than that refuses the
 * calibration. The original driver plays these tones at its own indices;
 * running at a weaker one is a departure the spec names (§3.11, Q6): the
 * convergence is logged so that it can be judged.
 *
 * Departures, all on the safe side:
 *  - the power loop is cut for the pass by brcms_ac_loop_pause() (the guard
 *    reads first) and reopened by brcms_ac_loop_resume() (watched again as
 *    a reopening), the path of the idle measurement: the tones must be
 *    played on the gain slots this file writes, which the PHY reads only
 *    with the loop cut (clean-room spec 16 §3.2), and the original driver cuts it too
 *    (§3.2 step 1);
 *  - the word M_CTS_DURATION (0x0B8) is not written (§3.2 step 2, Q3: it
 *    may make the microcode send a frame; project decision for the
 *    idle measurement, kept here);
 *  - the time spent with the tone on is bounded (AC_IQ_BUDGET_US for each
 *    calibration); past it, or when the engine or the estimator does not
 *    give the hand back, the calibration is abandoned, everything is put
 *    back and nothing is written;
 *  - after each calibration, the gain slots are compared with the fixed
 *    gain of the module (A7): a difference puts our gain back, closes the
 *    calibrations until the module is reloaded and logs a SAFETY line; any
 *    other register of A7 that differs is put back to its value before and
 *    closes them as well; the only field not compared is bits 10:8 of
 *    radio 0x024, whose read-back does not follow the writes (see
 *    AC_IQ_R24_UNCMP), and the A7 line says when it was left out;
 *  - ac_iqcal_dry=1: everything is played and measured, nothing is kept:
 *    the working coefficients, the radio registers 0x02 to 0x05 (which the
 *    engine sets by itself) and 0x6A0/0x6A1 are put back to their values
 *    before the pass.
 *
 * The small tables of §4 (command lists, gain ladders, thresholds of the
 * leak tables, loopback steps) are read from files extracted on the board
 * by a1470-fwcutter (format 8); none is in this file and none is logged.
 */

#include <linux/cordic.h>
#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/ktime.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/unaligned.h>

#include "ac.h"
#include "ac_iqrx.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define rd(ac, a)		brcms_ac_phy_read(ac, a)
#define wr(ac, a, v)		brcms_ac_phy_write(ac, a, v)
#define mod(ac, a, m, v)	brcms_ac_phy_mod(ac, a, m, v)
#define set(ac, a, b)		brcms_ac_phy_mod(ac, a, b, b)
#define clr(ac, a, b)		brcms_ac_phy_mod(ac, a, b, 0)
#define rrd(ac, a)		brcms_ac_radio_read(ac, a)
#define rwr(ac, a, v)		brcms_ac_radio_write(ac, a, v)
#define rmod(ac, a, m, v)	brcms_ac_radio_mod(ac, a, m, v)

#define P(c, a)		((a) + AC_PHY_CHAIN(c))
#define R(c, a)		((a) + AC_RADIO_CHAIN(c))

#define AC_FW_DIR	"brcm/a1470/"

/* Tables of the PHY (§1.1, §1.2) */
#define AC_TBL_TXCOEF		0x0c
#define AC_TBL_TONE		0x0e
#define AC_T0C_LADDER1		0x00
#define AC_T0C_LADDER2		0x20
#define AC_T0C_WORK(c)		(0x40 + 8 * (c))	/* a, b; +3 d; +4 e; +5 f */
#define AC_T0C_BEST(c)		(0x80 + 7 * (c))	/* a, b; +3 d; +4 e; +5 f */
#define AC_T0C_OFDM(c)		(0x60 + 4 * (c))	/* a, b; +2 d; +3 multiplier */
#define AC_T0C_CCK(c)		(0x70 + 4 * (c))	/* a, b; +2 d; +3 multiplier */
#define AC_T0C_WITNESS		0x5f
#define AC_WITNESS		0xacdc
#define AC_T7_GAIN(i, c)	(0x100 + 3 * (i) + (c))
static const u16 ac_loft_tbl[AC_NCHAIN] = { 0x42, 0x62, 0x82 };

/* Bounds (project decision) */
#define AC_IQ_BUDGET_US		60000	/* tone on, by calibration (twice §3.2's 29 ms) */
#define AC_IQ_ENGINE_US		20000	/* §3.4 step 16 c */
#define AC_IQ_EST_US		10000	/* §3.7, estimation */
#define AC_IQ_ROUNDS		16	/* loopback gain: more than the 11 steps */
#define AC_TXIDX_WEAKEST	127

/* Indices of the original driver, the strongest allowed (decision of 23/11) */
#define AC_IQ_TX_APPLE		20		/* §3.3, both bands */
#define AC_IQ_RX_APPLE_2G	10		/* §3.7 step 10 a */
#define AC_IQ_RX_APPLE_5G	0

static uint ac_iqcal;
module_param(ac_iqcal, uint, 0444);
MODULE_PARM_DESC(ac_iqcal,
		 "AC cores, J8 pass 6 (clean-room spec 27): IQ calibrations as one pass after each BSS start; bit 0 = receive (§3.7), bit 1 = transmit IQ and LO leak (§3.4), bit 2 = also the per-index leak tables (§3.6). THEY RADIATE pure tones (§3.10) at ac_iqcal_tx_idx / ac_iqcal_rx_idx. 0 = closed. Load time only");

static bool ac_iqcal_dry;
module_param(ac_iqcal_dry, bool, 0444);
MODULE_PARM_DESC(ac_iqcal_dry,
		 "AC cores, J8 pass 6: play and measure the IQ calibrations, keep nothing (coefficients, radio 0x02-0x05 and 0x6A0/0x6A1 put back). Load time only");

static uint ac_iqcal_tx_idx[2] = { AC_TXIDX_WEAKEST, AC_TXIDX_WEAKEST };
module_param_array(ac_iqcal_tx_idx, uint, NULL, 0444);
MODULE_PARM_DESC(ac_iqcal_tx_idx,
		 "AC cores, J8 pass 6: TX gain index of the tone of the transmit calibration, 2.4 GHz,5 GHz; 127 = weakest; under 20 (the original driver's) the calibration is refused");

static uint ac_iqcal_rx_idx[2] = { AC_TXIDX_WEAKEST, AC_TXIDX_WEAKEST };
module_param_array(ac_iqcal_rx_idx, uint, NULL, 0444);
MODULE_PARM_DESC(ac_iqcal_rx_idx,
		 "AC cores, J8 pass 6: TX gain index of the tones of the receive calibration, 2.4 GHz,5 GHz; 127 = weakest; under 10 in 2.4 GHz or 0 in 5 GHz (the original driver's) the calibration is refused");

/* J9 pass 26: order and sign of the receive coefficients (ac_iqrx.h) */
static uint ac_iqcal_rx_var;
module_param(ac_iqcal_rx_var, uint, 0444);
MODULE_PARM_DESC(ac_iqcal_rx_var,
		 "AC cores, J9 pass 26 (clean-room spec 43 §2.4bis): receive IQ coefficients, 0 = revised clean-room spec 27 §3.8 (0x6A0 = m sin, 0x6A1 = m cos, s = -X/sqrt(PI PQ)), 1 = revised sign with the old order, 2 = revised order with the old sign, 3 = as before the revision; above 3 the receive calibration is refused. Load time only");

static bool ac_iqcal_rx_phase_only;
module_param(ac_iqcal_rx_phase_only, bool, 0444);
MODULE_PARM_DESC(ac_iqcal_rx_phase_only,
		 "AC cores, J9 pass 26: the receive calibration writes the cross term (phase) only, the register of the gain term at its neutral value 0. Load time only");

static bool ac_iqcal_rx_freq;
module_param(ac_iqcal_rx_freq, bool, 0444);
MODULE_PARM_DESC(ac_iqcal_rx_freq,
		 "AC cores, J9 pass 26 (clean-room spec 27 §3.8, clean-room spec 43 §1.2): in 80 MHz, the receive compensation according to the frequency (0x210-0x212, 0x6A4-0x6AE), table read from " "rxiqcal-freq-filters.bin; closed without it. Load time only");

#define AC_IQ_FREQ_FILE		"rxiqcal-freq-filters.bin"

/* Types of the seven commands of a chain (§3.4 C) */
static const u8 ac_cmd_type[7] = { 4, 3, 0, 2, 0, 2, 2 };

/* Ceilings of the six attempts (§3.4 step 16) */
static const u16 ac_ceil[6] = { 0x3d, 0x1e, 0x0f, 0x07, 0x03, 0x01 };

/* Saved PHY registers of the transmit calibration (§3.4 step 4 a, b) */
static const u16 ac_tx_saved[16] = {
	0x73e, 0x725, 0x739, 0x73a, 0x721, 0x729, 0x720, 0x728, 0x724, 0x736,
	0x723, 0x735, 0x737, 0x738, 0x727, 0x73c
};

/* Their order of restore (§3.4 step 23) */
static const u16 ac_tx_restore[16] = {
	0x73e, 0x721, 0x729, 0x720, 0x728, 0x724, 0x736, 0x723, 0x735, 0x737,
	0x738, 0x727, 0x73c, 0x725, 0x739, 0x73a
};

/* Radio registers of the two loopbacks (§1.4) */
static const u16 ac_tx_radio[7] = { 0x1a, 0x1b, 0x1c, 0x1e, 0x1f, 0x24, 0x170 };
static const u16 ac_rx_radio[6] = { 0x20, 0x21, 0x22, 0x23, 0x3a, 0x3d };

/*
 * The one field A7 does not compare: bits 10:8 of radio 0x024 (the field
 * the temperature measurement sets to 3, clean-room spec 28 §3.5). Its read-back does
 * not follow the writes on this board (T3, measured on 21/11/2026:
 * written 0x0300, read 0x0003, 0x0303, then 0x0000 with no
 * write; chain 0 reads 0x0300 between two measurements). The transmit
 * calibration writes 0x024 only once, at §3.4 step 24, with the value it
 * read at step 2; the receive calibration does not write it. Palier 1 of
 * pass 6 (23/11/2026): chain 0 read 0x0300 before, 0x0000 just after that
 * write of 0x0300. The exclusion is logged on each A7 line where it plays;
 * every other bit of 0x024 and every other register stays blocking.
 */
#define AC_IQ_R24		0x024
#define AC_IQ_R24_UNCMP		0x0700

/* PHY registers saved by the receive calibration (§3.7 step 4) */
#define AC_RX_NSAVED	26	/* 0x720-0x729, 0x730-0x73e, 0x747 */
static u16 ac_rx_reg(int i)
{
	return i < 10 ? 0x720 + i : i < 25 ? 0x730 + (i - 10) : 0x747;
}

/* What A7 compares, before and after a calibration */
struct ac_iq_snap {
	u16 r140, r19e, r40f, r401, r400;
	u16 ph[AC_NCHAIN][AC_RX_NSAVED];
	u16 r678[AC_NCHAIN];
	u16 ra[AC_NCHAIN][13];		/* ac_tx_radio then ac_rx_radio */
	u16 g[AC_NCHAIN][3];		/* table 7, 0x100/0x103/0x106 + c */
	u16 m1[AC_NCHAIN], m2[AC_NCHAIN];	/* table 0x0c, 0x63/0x73 + 4c */
};

/* One slot of gain (clean-room spec 16 §3.2): three radio words, two multipliers */
struct ac_iq_gain {
	u16 g[3];
	u16 m1, m2;
};

/* Coefficients of transmission, one chain: a, b, d, e, f */
struct ac_iq_coef {
	u16 a, b, d, e, f;
};

struct ac_rx_step {
	s16 f1;
	u16 f2;
	s8 idx;
};

struct brcms_ac_iqcal {
	bool tx_tables, rx_tables;
	u16 cmds[7];
	u8 ladder[2][18][2];		/* percentage, step */
	u8 loft_thr[AC_NCHAIN];
	struct ac_rx_step loop[2][11];	/* [0] 2.4 GHz, [1] 5 GHz */
	u8 loop_idx_bad[2];		/* steps whose index is not the expected one */

	bool bss_req;			/* a BSS started: one pass at the next turn */
	bool dead;			/* a SAFETY line: closed until the reload */
	u32 passes, tx_ok, tx_fail, rx_ok, rx_fail, refused;

	/* transmit calibration (§2.1) */
	struct ac_iq_coef work[AC_NCHAIN], fin[AC_NCHAIN];
	u16 d5[AC_NCHAIN], d6[AC_NCHAIN];
	bool ladder_set[AC_NCHAIN];
	bool tx_valid;
	u16 tx_cs;
	u8 tries[AC_NCHAIN][7];
	u8 clipped[AC_NCHAIN][7];	/* 0x144 bit 2 at the last attempt */
	u32 engine_max_us;
	/*
	 * Best of the engine (0x80 + 7c: a b d e f) and working slots of the
	 * table (0x40 + 8c), read at three moments: after the last command
	 * (A10 is judged there), after the tone stop and 0x382 = 0 (§3.4 step
	 * 20), after the restore of step 25.
	 */
	u16 best[3][AC_NCHAIN][5];
	u16 workt[AC_NCHAIN][5];
	bool best_read;
	u16 r24w[AC_NCHAIN], r24r[AC_NCHAIN];	/* radio 0x024 at step 24 */

	/* receive calibration */
	u8 rank[AC_NCHAIN];
	u32 pfin[AC_NCHAIN];
	u8 rounds;
	bool beyond[AC_NCHAIN];		/* rank past 10, or under 0 */
	s32 theta[AC_NCHAIN];		/* mean, 1 degree = 65536 */
	s32 ratio[AC_NCHAIN];		/* mean, 1.0 = 1024 */
	u16 c6a0[AC_NCHAIN], c6a1[AC_NCHAIN];
	u16 rx_cs;

	/* J9 pass 26: mode according to the frequency (§3.8, §4.5) */
	bool freq_tbl;			/* rxiqcal-freq-filters.bin loaded */
	s16 freq[AC_IQRX_FREQ_ROWS][AC_IQRX_FREQ_TAPS];
	u16 freq_cs;			/* chanspec of its calibration, 0 = off */
	bool freq_off_tune;		/* disabled by a tune elsewhere */
	s32 slope[AC_NCHAIN];
	u8 frow[AC_NCHAIN];
	bool frev[AC_NCHAIN];
	s32 th_tone[AC_NCHAIN][6];
	u32 freq_toggles;
	u32 hist_lines;

	/* tone (§3.4 bis) */
	bool tone_on;
	bool mult_kept;
	u16 tone_m1[AC_NCHAIN];
	u32 tone_us;			/* time with a tone on, this calibration */
	ktime_t tone_t0;

	struct ac_iq_snap before, after;
	u8 tonebuf[160 * 4];		/* samples of a tone (§3.4 bis step 1) */
	char tl[AC_NCHAIN][160];	/* receive log, tone by tone */
};

/* ---------------------------------------------------------------------- */
/* Tables (§4), a1470-fwcutter format 8                                    */
/* ---------------------------------------------------------------------- */

/* One file of size n, or n padded with zeros to a multiple of 4 */
static const u8 *ac_iq_file(struct brcms_ac *ac, const char *name, size_t n,
			    const struct firmware **fw)
{
	size_t i;
	int ret;

	ret = firmware_request_nowarn(fw, name, &ac->core->dev);
	if (ret) {
		ac_warn(ac, "J8-27: %s missing (%d) (run a1470-fwcutter, format 8)\n",
			name, ret);
		*fw = NULL;
		return NULL;
	}
	if ((*fw)->size != n && (*fw)->size != round_up(n, 4)) {
		ac_err(ac, "J8-27: %s: %zu bytes, expected %zu\n", name,
		       (*fw)->size, n);
		goto bad;
	}
	for (i = n; i < (*fw)->size; i++)
		if ((*fw)->data[i]) {
			ac_err(ac, "J8-27: %s: padding not zero\n", name);
			goto bad;
		}
	return (*fw)->data;
bad:
	release_firmware(*fw);
	*fw = NULL;
	return NULL;
}

static bool ac_iq_tx_tables(struct brcms_ac *ac, struct brcms_ac_iqcal *iq)
{
	const struct firmware *fw;
	const u8 *d;
	int i, l;

	d = ac_iq_file(ac, AC_FW_DIR "iqcal-cmds-full.bin", 14, &fw);
	if (!d)
		return false;
	for (i = 0; i < 7; i++) {
		iq->cmds[i] = get_unaligned_le16(d + 2 * i);
		if (((iq->cmds[i] >> 8) & 0xf) != ac_cmd_type[i] ||
		    (iq->cmds[i] & 0xf000)) {
			ac_err(ac, "J8-27: iqcal-cmds-full.bin: command %d not of type %u (§3.4 C): transmit calibration closed\n",
			       i, ac_cmd_type[i]);
			release_firmware(fw);
			return false;
		}
	}
	release_firmware(fw);
	for (l = 0; l < 2; l++) {
		d = ac_iq_file(ac, l ? AC_FW_DIR "iqcal-gain-ladder-2.bin" :
			       AC_FW_DIR "iqcal-gain-ladder-1.bin", 36, &fw);
		if (!d)
			return false;
		memcpy(iq->ladder[l], d, 36);
		release_firmware(fw);
		for (i = 0; i < 18; i++)
			if (iq->ladder[l][i][0] > 100) {
				ac_err(ac, "J8-27: gain ladder %d: a percentage above 100 (§4.2): transmit calibration closed\n",
				       l + 1);
				return false;
			}
	}
	d = ac_iq_file(ac, AC_FW_DIR "iqcal-loft-thresholds.bin", 3, &fw);
	if (!d)
		return false;
	memcpy(iq->loft_thr, d, 3);
	release_firmware(fw);
	return true;
}

static bool ac_iq_rx_tables(struct brcms_ac *ac, struct brcms_ac_iqcal *iq)
{
	static const s8 expected[2] = { AC_IQ_RX_APPLE_2G, AC_IQ_RX_APPLE_5G };
	const struct firmware *fw;
	const u8 *d;
	int b, i;

	for (b = 0; b < 2; b++) {
		d = ac_iq_file(ac, b ? AC_FW_DIR "rxiqcal-loopback-5g.bin" :
			       AC_FW_DIR "rxiqcal-loopback-2g.bin", 66, &fw);
		if (!d)
			return false;
		for (i = 0; i < 11; i++) {
			const u8 *e = d + 6 * i;

			iq->loop[b][i].f1 = (s16)get_unaligned_le16(e);
			iq->loop[b][i].f2 = get_unaligned_le16(e + 2);
			iq->loop[b][i].idx = (s8)e[4];
			/* §4.4: two fields 0 to 5, a constant index column */
			if (iq->loop[b][i].f1 < 0 || iq->loop[b][i].f1 > 7 ||
			    iq->loop[b][i].f2 > 7) {
				ac_err(ac, "J8-27: loopback steps (%s GHz): step %d does not fit 0x734 (§4.4): receive calibration closed\n",
				       b ? "5" : "2.4", i);
				release_firmware(fw);
				return false;
			}
			if (iq->loop[b][i].idx != expected[b])
				iq->loop_idx_bad[b]++;
		}
		release_firmware(fw);
	}
	return true;
}

/* J9 pass 26: table of the filters according to the frequency (§4.5) */
static bool ac_iq_freq_table(struct brcms_ac *ac, struct brcms_ac_iqcal *iq)
{
	const struct firmware *fw;
	const u8 *d;
	int r, t;

	d = ac_iq_file(ac, AC_FW_DIR AC_IQ_FREQ_FILE,
		       2 * AC_IQRX_FREQ_ROWS * AC_IQRX_FREQ_TAPS, &fw);
	if (!d)
		return false;
	for (r = 0; r < AC_IQRX_FREQ_ROWS; r++)
		for (t = 0; t < AC_IQRX_FREQ_TAPS; t++)
			iq->freq[r][t] = (s16)get_unaligned_le16(d +
				2 * (AC_IQRX_FREQ_TAPS * r + t));
	release_firmware(fw);
	if (!ac_iqrx_freq_table_ok(iq->freq)) {
		ac_err(ac, "J9-P26: " AC_IQ_FREQ_FILE ": row 0 is not the identity (one tap, the centre one, clean-room spec 27 §4.5): mode according to the frequency closed\n");
		return false;
	}
	return true;
}

void brcms_ac_iqcal_load(struct brcms_ac *ac)
{
	struct brcms_ac_iqcal *iq;

	if (!ac_iqcal)
		return;
	iq = kzalloc(sizeof(*iq), GFP_KERNEL);
	if (!iq)
		return;
	if (ac_iqcal & 2)
		iq->tx_tables = ac_iq_tx_tables(ac, iq);
	if (ac_iqcal & 1)
		iq->rx_tables = ac_iq_rx_tables(ac, iq);
	if ((ac_iqcal & 1) && ac_iqcal_rx_freq)
		iq->freq_tbl = ac_iq_freq_table(ac, iq);
	ac->iq = iq;
	if (ac_iqcal & 1)
		ac_info(ac, "J9-P26: receive coefficients: variant %u, %s%s; mode according to the frequency (80 MHz): %s\n",
			ac_iqcal_rx_var, ac_iqrx_var_name(ac_iqcal_rx_var),
			ac_iqcal_rx_phase_only ?
			"; PHASE ONLY (gain term at its neutral value 0)" : "",
			!ac_iqcal_rx_freq ? "off" : iq->freq_tbl ?
			"asked, table loaded" :
			"asked, CLOSED (table " AC_IQ_FREQ_FILE " missing or refused)");
	ac_info(ac, "J8-27: IQ calibrations asked (ac_iqcal %u%s): transmit %s, receive %s; tone indices: transmit %u (2.4 GHz) %u (5 GHz), receive %u %u; one pass after each BSS start; loopback steps whose index is not the original one: %u (2.4 GHz) %u (5 GHz), our index used\n",
		ac_iqcal, ac_iqcal_dry ? ", DRY: nothing kept" : "",
		!(ac_iqcal & 2) ? "off" : iq->tx_tables ? "tables loaded" :
		"CLOSED (tables)",
		!(ac_iqcal & 1) ? "off" : iq->rx_tables ? "tables loaded" :
		"CLOSED (tables)",
		ac_iqcal_tx_idx[0], ac_iqcal_tx_idx[1], ac_iqcal_rx_idx[0],
		ac_iqcal_rx_idx[1], iq->loop_idx_bad[0], iq->loop_idx_bad[1]);
}

void brcms_ac_iqcal_release(struct brcms_ac *ac)
{
	kfree(ac->iq);
	ac->iq = NULL;
}

/* ---------------------------------------------------------------------- */
/* State without calibration: A1 to A6 (reads only)                        */
/* ---------------------------------------------------------------------- */

static void ac_iq_coef_line(struct brcms_ac *ac, const char *tag,
			    const char *when)
{
	u16 o[AC_NCHAIN][3], k[AC_NCHAIN][3];
	int c, i;

	for (c = 0; c < AC_NCHAIN; c++)
		for (i = 0; i < 3; i++) {
			o[c][i] = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF,
						      AC_T0C_OFDM(c) + i);
			k[c][i] = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF,
						      AC_T0C_CCK(c) + i);
		}
	ac_info(ac, "%s: %s: table 0x0c OFDM a b d c0 %04x %04x %04x c1 %04x %04x %04x c2 %04x %04x %04x; CCK c0 %04x %04x %04x c1 %04x %04x %04x c2 %04x %04x %04x; 0x5f %04x\n",
		tag, when, o[0][0], o[0][1], o[0][2], o[1][0], o[1][1], o[1][2],
		o[2][0], o[2][1], o[2][2], k[0][0], k[0][1], k[0][2], k[1][0],
		k[1][1], k[1][2], k[2][0], k[2][1], k[2][2],
		brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF, AC_T0C_WITNESS));
}

static void ac_iq_rx_line(struct brcms_ac *ac, const char *tag,
			  const char *when)
{
	ac_info(ac, "%s: %s: 0x6a0/0x6a1 c0 %03x %03x c1 %03x %03x c2 %03x %03x; 0x211 %04x (bit 0 %u)\n",
		tag, when, rd(ac, P(0, 0x6a0)) & 0x3ff, rd(ac, P(0, 0x6a1)) & 0x3ff,
		rd(ac, P(1, 0x6a0)) & 0x3ff, rd(ac, P(1, 0x6a1)) & 0x3ff,
		rd(ac, P(2, 0x6a0)) & 0x3ff, rd(ac, P(2, 0x6a1)) & 0x3ff,
		rd(ac, 0x211), rd(ac, 0x211) & 1);
}

static void ac_iq_radio_line(struct brcms_ac *ac, const char *tag,
			     const char *when)
{
	u16 v[AC_NCHAIN][4];
	int c, i;

	for (c = 0; c < AC_NCHAIN; c++)
		for (i = 0; i < 4; i++)
			v[c][i] = rrd(ac, R(c, 0x02 + i));
	ac_info(ac, "%s: %s: radio 0x02-0x05 c0 %04x %04x %04x %04x c1 %04x %04x %04x %04x c2 %04x %04x %04x %04x\n",
		tag, when, v[0][0], v[0][1], v[0][2], v[0][3], v[1][0], v[1][1],
		v[1][2], v[1][3], v[2][0], v[2][1], v[2][2], v[2][3]);
}

/* A1 to A6 on the current channel, MAC suspended for the reads */
static void ac_iq_log_state(struct brcms_ac *ac, const char *when)
{
	u16 r380, r464;

	brcms_ac_mac_suspend(ac);
	ac_iq_rx_line(ac, "J8-27-A1/A2", when);
	ac_iq_coef_line(ac, "J8-27-A3/A4", when);
	ac_iq_radio_line(ac, "J8-27-A5", when);
	r380 = rd(ac, 0x380);
	r464 = rd(ac, 0x464);
	ac_info(ac, "J8-27-A6: %s: 0x380 %04x 0x381 %04x 0x382 %04x 0x383 %04x 0x464 %04x: bits 15:14 of 0x380 %u, bits 1:0 of 0x464 %u (0 and 0 expected): %s\n",
		when, r380, rd(ac, 0x381), rd(ac, 0x382), rd(ac, 0x383), r464,
		r380 >> 14, r464 & 3, !(r380 >> 14) && !(r464 & 3) ? "ok" : "NOT AT REST");
	brcms_ac_mac_enable(ac);
}

/* ---------------------------------------------------------------------- */
/* Helpers                                                                 */
/* ---------------------------------------------------------------------- */

static u8 ac_iq_mask(struct brcms_ac *ac)
{
	return brcms_ac_rx_chains(ac);
}

static void ac_iq_gain_read(struct brcms_ac *ac, int c, struct ac_iq_gain *g)
{
	int i;

	for (i = 0; i < 3; i++)
		g->g[i] = brcms_ac_tbl_read16(ac, ACPHY_TBL_RFSEQ, AC_T7_GAIN(i, c));
	g->m1 = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF, AC_T0C_OFDM(c) + 3);
	g->m2 = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF, AC_T0C_CCK(c) + 3);
}

static void ac_iq_gain_write(struct brcms_ac *ac, int c,
			     const struct ac_iq_gain *g)
{
	int i;

	for (i = 0; i < 3; i++)
		brcms_ac_tbl_write16(ac, ACPHY_TBL_RFSEQ, AC_T7_GAIN(i, c), g->g[i]);
	brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_OFDM(c) + 3, g->m1);
	brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_CCK(c) + 3, g->m2);
}

/* Split of an index (clean-room spec 16 §4.1), as the ordinary fixed gain writes it */
static void ac_iq_gain_of(struct brcms_ac *ac, u8 idx, struct ac_iq_gain *g)
{
	struct brcms_ac_txgain t;

	brcms_ac_txgain_of(ac, idx, &t);
	g->g[0] = t.w1;
	g->g[1] = t.w2;
	g->g[2] = t.w3;
	g->m1 = t.mult;
	g->m2 = t.mult;
}

static void ac_iq_snap_take(struct brcms_ac *ac, struct ac_iq_snap *s)
{
	struct ac_iq_gain g;
	int c, i;

	s->r140 = rd(ac, ACPHY_CLASSCTL);
	s->r19e = rd(ac, ACPHY_RXFE_CTL);
	s->r40f = rd(ac, 0x40f);
	s->r401 = rd(ac, 0x401);
	s->r400 = rd(ac, 0x400);
	for (c = 0; c < ac->nchains; c++) {
		for (i = 0; i < AC_RX_NSAVED; i++)
			s->ph[c][i] = rd(ac, P(c, ac_rx_reg(i)));
		s->r678[c] = rd(ac, P(c, 0x678));
		for (i = 0; i < 7; i++)
			s->ra[c][i] = rrd(ac, R(c, ac_tx_radio[i]));
		for (i = 0; i < 6; i++)
			s->ra[c][7 + i] = rrd(ac, R(c, ac_rx_radio[i]));
		ac_iq_gain_read(ac, c, &g);
		memcpy(s->g[c], g.g, sizeof(g.g));
		s->m1[c] = g.m1;
		s->m2[c] = g.m2;
	}
}

/*
 * A7: everything as before. The registers that differ are put back to
 * their value before (the gain slots apart: ours are put again by the
 * caller). Returns the number of differences; the first ones are named.
 */
static unsigned int ac_iq_snap_cmp(struct brcms_ac *ac, const char *what,
				   unsigned int *gdiff)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	const struct ac_iq_snap *a = &iq->before, *b = &iq->after;
	char buf[256], xb[96];
	unsigned int n = 0;
	int c, i, o = 0, xo = 0;

#define AC_IQ_DIFF(name, reg, ch, x, y, fix)				\
	do {								\
		if ((x) != (y)) {					\
			n++;						\
			if (o < (int)sizeof(buf) - 48)			\
				o += scnprintf(buf + o, sizeof(buf) - o,	\
					       "%s%s %03x c%d %04x>%04x", \
					       o ? ", " : "", name,	\
					       (unsigned int)(reg), ch,	\
					       x, y);			\
			fix;						\
		}							\
	} while (0)

	buf[0] = 0;
	xb[0] = 0;
	*gdiff = 0;
	AC_IQ_DIFF("PHY", 0x140, 0, a->r140, b->r140, wr(ac, ACPHY_CLASSCTL, a->r140));
	AC_IQ_DIFF("PHY", 0x19e, 0, a->r19e, b->r19e, wr(ac, ACPHY_RXFE_CTL, a->r19e));
	AC_IQ_DIFF("PHY", 0x40f, 0, a->r40f, b->r40f, wr(ac, 0x40f, a->r40f));
	AC_IQ_DIFF("PHY", 0x401, 0, a->r401, b->r401, wr(ac, 0x401, a->r401));
	AC_IQ_DIFF("PHY", 0x400, 0, a->r400, b->r400, wr(ac, 0x400, a->r400));
	for (c = 0; c < ac->nchains; c++) {
		for (i = 0; i < AC_RX_NSAVED; i++)
			AC_IQ_DIFF("PHY", ac_rx_reg(i), c, a->ph[c][i], b->ph[c][i],
				   wr(ac, P(c, ac_rx_reg(i)), a->ph[c][i]));
		AC_IQ_DIFF("PHY", 0x678, c, a->r678[c], b->r678[c],
			   wr(ac, P(c, 0x678), a->r678[c]));
		for (i = 0; i < 7; i++) {
			u16 x = a->ra[c][i], y = b->ra[c][i];

			if (ac_tx_radio[i] == AC_IQ_R24 &&
			    ((x ^ y) & AC_IQ_R24_UNCMP)) {
				if (xo < (int)sizeof(xb) - 24)
					xo += scnprintf(xb + xo, sizeof(xb) - xo,
							"%sc%d %04x>%04x",
							xo ? ", " : "", c, x, y);
				x &= ~AC_IQ_R24_UNCMP;
				y &= ~AC_IQ_R24_UNCMP;
			}
			AC_IQ_DIFF("radio", ac_tx_radio[i], c, x, y,
				   rwr(ac, R(c, ac_tx_radio[i]), a->ra[c][i]));
		}
		for (i = 0; i < 6; i++)
			AC_IQ_DIFF("radio", ac_rx_radio[i], c, a->ra[c][7 + i],
				   b->ra[c][7 + i],
				   rwr(ac, R(c, ac_rx_radio[i]), a->ra[c][7 + i]));
		for (i = 0; i < 3; i++)
			AC_IQ_DIFF("table 7", 0x100 + 3 * i + c, c, a->g[c][i],
				   b->g[c][i], (*gdiff)++);
		AC_IQ_DIFF("table 0x0c", 0x63 + 4 * c, c, a->m1[c], b->m1[c],
			   (*gdiff)++);
		AC_IQ_DIFF("table 0x0c", 0x73 + 4 * c, c, a->m2[c], b->m2[c],
			   (*gdiff)++);
	}
#undef AC_IQ_DIFF
	ac_info(ac, "J8-27-A7: after the %s calibration: %u differences with the state before%s%s%s%s\n",
		what, n, n ? ": " : " (ok)", buf,
		xo ? "; NOT COMPARED, bits 10:8 of radio 024 (read-back does not follow the writes, clean-room spec 28 T3): " : "",
		xb);
	return n;
}

/* Converter reset pulse of the estimation (§3.7, first dash) */
static void ac_iq_adc_pulse(struct brcms_ac *ac, u8 mask)
{
	static const u16 reg[3] = { 0x739, 0x73a, 0x725 };
	static const u16 bits[3] = { BIT(7), BIT(7), BIT(9) | BIT(2) };
	u16 v[AC_NCHAIN][3];
	int c, i;

	for (c = 0; c < ac->nchains; c++) {
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < 3; i++) {
			v[c][i] = rd(ac, P(c, reg[i]));
			wr(ac, P(c, reg[i]), v[c][i] | bits[i]);
		}
	}
	udelay(1);
	for (c = ac->nchains - 1; c >= 0; c--) {
		if (!(mask & BIT(c)))
			continue;
		for (i = 2; i >= 0; i--)
			wr(ac, P(c, reg[i]), v[c][i]);
	}
}

/* Converter setting by width, each field followed by its forcing bit (§3.4 i) */
static void ac_iq_adc_setting(struct brcms_ac *ac, int c, int l)
{
	static const u16 f07[3] = { 3, 2, 0 };
	static const u16 f7e[3] = { 0x7a, 0x7a, 0x7e };
	static const u16 f08[3] = { 0, 0, 0x08 };
	static const u16 f60[3] = { 0x40, 0, 0 };

	mod(ac, P(c, 0x73a), 0x07, f07[l]);
	set(ac, P(c, 0x725), BIT(5));
	mod(ac, P(c, 0x739), 0x7e, f7e[l]);
	set(ac, P(c, 0x725), BIT(1));
	mod(ac, P(c, 0x73a), 0x08, f08[l]);
	set(ac, P(c, 0x725), BIT(6));
	mod(ac, P(c, 0x73a), 0x10, 0x10);
	set(ac, P(c, 0x725), BIT(7));
	mod(ac, P(c, 0x73a), 0x60, f60[l]);
	set(ac, P(c, 0x725), BIT(8));
}

/* ---------------------------------------------------------------------- */
/* Tone (§3.4 bis)                                                         */
/* ---------------------------------------------------------------------- */

static void ac_iq_tone_clock(struct brcms_ac_iqcal *iq, bool on)
{
	if (on) {
		iq->tone_t0 = ktime_get();
	} else {
		iq->tone_us += ktime_us_delta(ktime_get(), iq->tone_t0);
	}
}

static bool ac_iq_over_budget(struct brcms_ac_iqcal *iq)
{
	u32 us = iq->tone_us;

	if (iq->tone_on)
		us += ktime_us_delta(ktime_get(), iq->tone_t0);
	return us > AC_IQ_BUDGET_US;
}

/*
 * Launch of a tone of f kHz (signed), amplitude a; cal: mode "calibration"
 * (bit 15 of 0x382) instead of the sample play of 0x460. Returns false
 * when the buffer cannot be built or the start bit of 0x403 stays at 1.
 */
static noinline_for_stack bool ac_iq_tone_on(struct brcms_ac *ac, int f,
					     int a, bool cal)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	static const int bmhz[3] = { 20, 40, 80 };
	int l = brcms_ac_cs_bw(ac->chanspec) - AC_BW_20;
	int n = 40 << l, b = bmhz[l], step, i, c;
	u8 mask = ac_iq_mask(ac), *buf = iq->tonebuf;
	struct cordic_iq v;
	unsigned int t;
	u16 saved, r400;
	s32 ii, qq;
	bool ok;

	if ((360 * f) % (1000 * b))		/* 1: whole turns in n samples */
		return false;
	step = 360 * f / (1000 * b);
	for (i = 0; i < n; i++) {
		v = cordic_calc_iq(i * step);
		ii = CORDIC_FLOAT(a * v.i);
		qq = CORDIC_FLOAT(a * v.q);
		put_unaligned_le32((ii & 0x3ff) | ((qq & 0x3ff) << 10), buf + 4 * i);
	}
	saved = brcms_ac_freeze(ac);					/* 2 */
	brcms_ac_tbl_write(ac, AC_TBL_TONE, 0, 32, n, buf);
	brcms_ac_thaw(ac, saved);
	if (!iq->mult_kept) {						/* 3 */
		for (c = 0; c < ac->nchains; c++)
			if (mask & BIT(c))
				iq->tone_m1[c] = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF,
								     AC_T0C_OFDM(c) + 3);
		iq->mult_kept = true;
	}
	if (!cal)							/* 4 */
		brcms_ac_carrier_hold(ac, true);
	clr(ac, 0x471, BIT(0));						/* 5 */
	wr(ac, 0x463, n - 1);
	wr(ac, 0x461, 0xffff);
	wr(ac, 0x462, 0x3c);
	r400 = rd(ac, 0x400);						/* 6 */
	set(ac, 0x400, BIT(0));
	clr(ac, 0x460, BIT(2));
	clr(ac, 0x460, BIT(0));
	clr(ac, 0x382, 0xc000);
	iq->tone_on = true;						/* 7 */
	ac_iq_tone_clock(iq, true);
	if (cal)
		set(ac, 0x382, BIT(15));
	else
		set(ac, 0x460, BIT(0));
	for (t = 0; t < 1000 && (rd(ac, 0x403) & BIT(0)); t += 10)	/* 8 */
		udelay(10);
	ok = !(rd(ac, 0x403) & BIT(0));
	wr(ac, 0x400, r400);
	if (!cal)							/* 9 */
		brcms_ac_carrier_hold(ac, false);
	return ok;
}

static void ac_iq_tone_off(struct brcms_ac *ac)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	u8 mask = ac_iq_mask(ac);
	u16 v = rd(ac, 0x464);						/* 1 */
	int c;

	if (v & BIT(0))
		set(ac, 0x460, BIT(1));
	else if (v & BIT(1))
		clr(ac, 0x382, BIT(15));
	clr(ac, 0x460, BIT(2));						/* 2 */
	if (iq->tone_on)
		ac_iq_tone_clock(iq, false);
	iq->tone_on = false;
	if (iq->mult_kept) {						/* 3 */
		for (c = 0; c < ac->nchains; c++)
			if (mask & BIT(c))
				brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF,
						     AC_T0C_OFDM(c) + 3,
						     iq->tone_m1[c]);
		iq->mult_kept = false;
	}
	brcms_ac_resetcca(ac);						/* 4 */
	udelay(2);
}

/* ---------------------------------------------------------------------- */
/* Transmit calibration (§3.3 to §3.6)                                     */
/* ---------------------------------------------------------------------- */

/* §4.2: ladder l written with multiplier m */
static void ac_iq_ladder(struct brcms_ac *ac, u16 m)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	u16 saved = brcms_ac_freeze(ac);
	u8 b[2][18 * 2];
	int l, n;

	for (l = 0; l < 2; l++)
		for (n = 0; n < 18; n++) {
			u16 w = ((m * iq->ladder[l][n][0] / 100) & 0xff) << 8 |
				iq->ladder[l][n][1];

			put_unaligned_le16(w, b[l] + 2 * n);
		}
	brcms_ac_tbl_write(ac, AC_TBL_TXCOEF, AC_T0C_LADDER1, 16, 18, b[0]);
	brcms_ac_tbl_write(ac, AC_TBL_TXCOEF, AC_T0C_LADDER2, 16, 18, b[1]);
	brcms_ac_thaw(ac, saved);
}

static void ac_iq_work_write(struct brcms_ac *ac, int c)
{
	const struct ac_iq_coef *w = &ac->iq->work[c];

	brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c), w->a);
	brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c) + 1, w->b);
	brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c) + 3, w->d);
	brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c) + 4, w->e);
	brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c) + 5, w->f);
}

/*
 * One command (§3.4 steps 13 to 18). Returns 0, or -ETIMEDOUT when the
 * engine does not give the hand back, -E2BIG past the time budget.
 */
static int ac_iq_command(struct brcms_ac *ac, int c, int r,
			 const struct ac_iq_gain *calg)
{
	static const u16 r381[3] = { 0x7976, 0x7987, 0x7998 };
	struct brcms_ac_iqcal *iq = ac->iq;
	struct ac_iq_coef *w = &iq->work[c];
	int l = brcms_ac_cs_bw(ac->chanspec) - AC_BW_20;
	u16 cmd = iq->cmds[r], type = (cmd >> 8) & 0xf, best = AC_T0C_BEST(c);
	unsigned int t, k;
	ktime_t t0;
	bool clip = false;

	if (!iq->ladder_set[c]) {					/* 13 */
		ac_iq_ladder(ac, calg->m1);
		iq->ladder_set[c] = true;
	}
	wr(ac, 0x381, r381[l]);						/* 14 */
	if (type == 3 || type == 4) {					/* 15 */
		brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c) + 3, 0);
		w->d = 0;
	}
	if (type == 4) {
		brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c) + 4, 0);
		w->e = 0;
	}
	for (k = 0; k < ARRAY_SIZE(ac_ceil); k++) {			/* 16 */
		if (ac_iq_over_budget(iq))
			return -E2BIG;
		wr(ac, 0x383, ac_ceil[k]);
		wr(ac, 0x380, (cmd & 0x0fff) | BIT(15) | (c << 12));
		t0 = ktime_get();
		for (t = 0; t < AC_IQ_ENGINE_US && (rd(ac, 0x380) & 0xc000);
		     t += 10)
			udelay(10);
		t = ktime_us_delta(ktime_get(), t0);
		iq->engine_max_us = max_t(u32, iq->engine_max_us, t);
		if (rd(ac, 0x380) & 0xc000)
			return -ETIMEDOUT;
		clip = rrd(ac, R(c, 0x144)) & BIT(2);
		if (!clip)
			break;
		set(ac, P(c, 0x73a), BIT(8));
		clr(ac, P(c, 0x73a), BIT(8));
	}
	iq->tries[c][r] = min_t(unsigned int, k + 1, ARRAY_SIZE(ac_ceil));
	iq->clipped[c][r] = clip;
	switch (type) {							/* 17 */
	case 0:
		w->a = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF, best);
		w->b = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF, best + 1);
		brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c), w->a);
		brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c) + 1, w->b);
		break;
	case 2:
		w->d = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF, best + 3);
		brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c) + 3, w->d);
		break;
	case 3:
		w->e = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF, best + 4);
		brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c) + 4, w->e);
		break;
	case 4:
		w->f = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF, best + 5);
		brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WORK(c) + 5, w->f);
		break;
	}
	if (r == 5)							/* 18 */
		iq->d5[c] = w->d;
	else if (r == 6)
		iq->d6[c] = w->d;
	return 0;
}

/* §3.6: per-index leak tables, rank 5 under the threshold, rank 6 above */
static void ac_iq_loft_tables(struct brcms_ac *ac)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	u8 b[128 * 2];
	u16 saved;
	int c, i;

	saved = brcms_ac_freeze(ac);
	for (c = 0; c < ac->nchains; c++) {
		for (i = 0; i < 128; i++)
			put_unaligned_le16(i < iq->loft_thr[c] ? iq->d5[c] :
					   iq->d6[c], b + 2 * i);
		brcms_ac_tbl_write(ac, ac_loft_tbl[c], 0, 16, 128, b);
	}
	brcms_ac_thaw(ac, saved);
}

/* Best of the engine at moment k (and, at k = 0, the working slots) */
static void ac_iq_best_take(struct brcms_ac *ac, int k)
{
	static const u8 boff[5] = { 0, 1, 3, 4, 5 };	/* a, b, d, e, f */
	struct brcms_ac_iqcal *iq = ac->iq;
	int c, i;

	for (c = 0; c < ac->nchains; c++)
		for (i = 0; i < 5; i++) {
			iq->best[k][c][i] = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF,
								AC_T0C_BEST(c) + boff[i]);
			if (!k)
				iq->workt[c][i] = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF,
								      AC_T0C_WORK(c) + boff[i]);
		}
	if (!k)
		iq->best_read = true;
}

/* Results of the engine, one line per chain (A8, A10) */
static void ac_iq_tx_log(struct brcms_ac *ac, int err, bool kept)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	u16 ww[5];
	u16 (*b0)[5] = iq->best[0], (*b1)[5] = iq->best[1],
	    (*b2)[5] = iq->best[2], (*wt)[5] = iq->workt;
	bool a10, tbl;
	int c, r, o;
	char tr[64];

	ac_iq_best_take(ac, 2);
	for (c = 0; c < ac->nchains; c++) {
		for (r = 0, o = 0; r < 7; r++)
			o += scnprintf(tr + o, sizeof(tr) - o, "%s%u%s", r ? "," : "",
				       iq->tries[c][r], iq->clipped[c][r] ? "c" : "");
		ww[0] = iq->work[c].a;
		ww[1] = iq->work[c].b;
		ww[2] = iq->work[c].d;
		ww[3] = iq->work[c].e;
		ww[4] = iq->work[c].f;
		/* A10 at the end of the commands, before the tone stop */
		a10 = iq->best_read && !memcmp(b0[c], ww, sizeof(ww));
		tbl = iq->best_read && !memcmp(wt[c], ww, sizeof(ww));
		ac_info(ac, "J8-27-A8/A10: chain %d: attempts by rank %s (c = 0x144 bit 2 at 1 on the last one); working a b d e f %04x %04x %04x %04x %04x (table %s); best of the engine after the commands %04x %04x %04x %04x %04x (%s), after the tone stop %04x %04x %04x %04x %04x, after the restore %04x %04x %04x %04x %04x; d of ranks 5 and 6 %04x %04x; %s\n",
			c, tr, ww[0], ww[1], ww[2], ww[3], ww[4],
			!iq->best_read ? "not read" : tbl ? "same" : "DIFFERENT",
			b0[c][0], b0[c][1], b0[c][2], b0[c][3], b0[c][4],
			!iq->best_read ? "not read: commands not done" :
			a10 ? "equal, A10 ok" : "DIFFERENT",
			b1[c][0], b1[c][1], b1[c][2], b1[c][3], b1[c][4],
			b2[c][0], b2[c][1], b2[c][2], b2[c][3], b2[c][4],
			iq->d5[c], iq->d6[c],
			err ? "ABANDONED" : kept ? "kept" : "not kept (dry)");
	}
	for (c = 0; c < ac->nchains; c++)
		if (ac_iq_mask(ac) & BIT(c))
			ac_info(ac, "J8-27-A7: chain %d radio 024 written %04x at §3.4 step 24 (its value read at step 2), read %04x just after\n",
				c, iq->r24w[c], iq->r24r[c]);
}

/*
 * §3.4, one pass, full search. The MAC is suspended, the loop cut, carrier
 * search not held. Returns 0 when the results are kept (or measured, dry).
 */
static noinline_for_stack int ac_iq_tx(struct brcms_ac *ac)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	u8 mask = ac_iq_mask(ac), idx = ac_iqcal_tx_idx[!ac->band_2g];
	int l = brcms_ac_cs_bw(ac->chanspec) - AC_BW_20, c, r, i, err = 0;
	static const int fk[3] = { 1000, 2000, 4000 };
	u16 ph[AC_NCHAIN][16], ra[AC_NCHAIN][7], r140, r19e, r40f, saved, v;
	static const u8 woff[5] = { 0, 1, 3, 4, 5 };	/* a, b, d, e, f */
	u16 rad25[AC_NCHAIN][4], wk[AC_NCHAIN][5];
	struct ac_iq_gain old[AC_NCHAIN], calg;
	bool tone, keep = !ac_iqcal_dry;

	/* dry: what the pass may change by itself, kept to be put back */
	for (c = 0; c < ac->nchains; c++) {
		for (i = 0; i < 4; i++)
			rad25[c][i] = rrd(ac, R(c, 0x02 + i));
		for (i = 0; i < 5; i++)
			wk[c][i] = brcms_ac_tbl_read16(ac, AC_TBL_TXCOEF,
						       AC_T0C_WORK(c) + woff[i]);
	}
	iq->tone_us = 0;
	iq->engine_max_us = 0;
	memset(iq->tries, 0, sizeof(iq->tries));
	memset(iq->clipped, 0, sizeof(iq->clipped));
	memset(iq->best, 0, sizeof(iq->best));
	memset(iq->workt, 0, sizeof(iq->workt));
	memset(iq->r24w, 0, sizeof(iq->r24w));
	memset(iq->r24r, 0, sizeof(iq->r24r));
	iq->best_read = false;

	/* §3.3: calibration gain, nothing radiated */
	ac_iq_gain_of(ac, idx, &calg);
	for (c = 0; c < AC_NCHAIN; c++)
		iq->ladder_set[c] = false;

	/* A. preparation */
	brcms_ac_carrier_hold(ac, true);				/* 1 */
	r140 = rd(ac, ACPHY_CLASSCTL);
	mod(ac, ACPHY_CLASSCTL, 7, 4);
	for (c = 0; c < ac->nchains; c++) {				/* 2 */
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < 7; i++)
			ra[c][i] = rrd(ac, R(c, ac_tx_radio[i]));
		if (!ac->band_2g) {
			rmod(ac, R(c, 0x1a), 0x00f0, 0xb << 4);
			rmod(ac, R(c, 0x1f), BIT(2), BIT(2));
			rmod(ac, R(c, 0x170), BIT(8), BIT(8));
			rmod(ac, R(c, 0x170), BIT(14), 0);
			rmod(ac, R(c, 0x1e), BIT(2), 0);
		} else {
			rmod(ac, R(c, 0x1a), 0x00f0, 0x8 << 4);
			rmod(ac, R(c, 0x1f), BIT(2), 0);
			rmod(ac, R(c, 0x170), BIT(8), 0);
			rmod(ac, R(c, 0x170), BIT(14), BIT(14));
			rmod(ac, R(c, 0x1e), BIT(2), BIT(2));
		}
		rmod(ac, R(c, 0x1a), 0x0300, 0);
	}
	r19e = rd(ac, ACPHY_RXFE_CTL);					/* 3 */
	r40f = rd(ac, 0x40f);
	set(ac, ACPHY_RXFE_CTL, BIT(1));
	clr(ac, 0x40f, BIT(9));
	for (c = 0; c < ac->nchains; c++) {				/* 4 */
		if (!(mask & BIT(c)))
			continue;
		ph[c][0] = rd(ac, P(c, 0x73e));				/* a */
		wr(ac, P(c, 0x73e), 0);
		set(ac, P(c, 0x73e), BIT(12) | BIT(10));
		for (i = 1; i < 16; i++)				/* b */
			ph[c][i] = rd(ac, P(c, ac_tx_saved[i]));
		set(ac, P(c, 0x720), BIT(1));				/* c */
		clr(ac, P(c, 0x728), BIT(1));
		set(ac, P(c, 0x721), BIT(6));				/* d */
		clr(ac, P(c, 0x729), BIT(6));
		set(ac, P(c, 0x721), BIT(7));
		clr(ac, P(c, 0x729), BIT(7));
		set(ac, P(c, 0x721), BIT(5));
		clr(ac, P(c, 0x729), BIT(5));
		set(ac, P(c, 0x721), BIT(13));				/* e */
		clr(ac, P(c, 0x729), 0xe000);
		set(ac, P(c, 0x721), BIT(11));
		clr(ac, P(c, 0x729), BIT(11));
		set(ac, P(c, 0x721), BIT(10));
		clr(ac, P(c, 0x729), BIT(10));
		set(ac, P(c, 0x721), BIT(14));
		clr(ac, P(c, 0x728), 0x3800);
		set(ac, P(c, 0x721), BIT(12));
		clr(ac, P(c, 0x729), BIT(12));
		set(ac, P(c, 0x720), BIT(5));				/* f */
		set(ac, P(c, 0x728), BIT(5));
		set(ac, P(c, 0x720), BIT(6));
		set(ac, P(c, 0x728), BIT(6));
		set(ac, P(c, 0x720), BIT(4));
		set(ac, P(c, 0x728), BIT(4));
		set(ac, P(c, 0x721), BIT(8));				/* g */
		set(ac, P(c, 0x729), BIT(8));
		set(ac, P(c, 0x727), BIT(2));
		set(ac, P(c, 0x73c), BIT(4));
		wr(ac, P(c, 0x724), 0x03ff);				/* h */
		wr(ac, P(c, 0x736), 0x0152);
		ac_iq_adc_setting(ac, c, l);				/* i */
		set(ac, P(c, 0x723), BIT(3) | BIT(4) | BIT(11));	/* j */
		mod(ac, P(c, 0x735), 0x0700, (l + 3) << 8);
		mod(ac, P(c, 0x735), 0x3800, (l + 3) << 11);
		mod(ac, P(c, 0x738), 0x0007, l + 3);
		set(ac, P(c, 0x723), BIT(0));				/* k */
		clr(ac, P(c, 0x735), BIT(0));
		set(ac, P(c, 0x723), BIT(5));
		clr(ac, P(c, 0x735), BIT(14));
		set(ac, P(c, 0x723), BIT(1));
		mod(ac, P(c, 0x735), 0x001e, 4 << 1);
		set(ac, P(c, 0x727), BIT(1));				/* l */
		mod(ac, P(c, 0x73c), 0x000e, 2 << 1);
		set(ac, P(c, 0x727), BIT(0));
		set(ac, P(c, 0x73c), BIT(0));
	}
	set(ac, ACPHY_RXFE_CTL, BIT(6) | BIT(7) | BIT(8));		/* 5 */
	ac_iq_adc_pulse(ac, mask);
	mod(ac, ACPHY_RXFE_CTL, BIT(1), r19e & BIT(1));
	saved = brcms_ac_freeze(ac);					/* 6 */
	for (c = 0; c < ac->nchains; c++) {
		if (!(mask & BIT(c)))
			continue;
		ac_iq_gain_read(ac, c, &old[c]);
		ac_iq_gain_write(ac, c, &calg);
	}
	brcms_ac_thaw(ac, saved);
	wr(ac, 0x382, 0x8a09);						/* 7 */
	for (c = 0; c < ac->nchains; c++) {				/* 8 */
		memset(&iq->work[c], 0, sizeof(iq->work[c]));
		iq->d5[c] = iq->d6[c] = 0;
		ac_iq_work_write(ac, c);
	}

	/* B. tone, continuous, radiates (§3.10) */
	tone = ac_iq_tone_on(ac, fk[l], 250, true);			/* 9 */
	udelay(5);
	for (c = 0; c < ac->nchains; c++) {				/* 10 */
		clr(ac, P(c, 0x73a), BIT(8));
		set(ac, P(c, 0x725), BIT(10));
	}
	if (!tone)							/* 11 */
		err = -EIO;

	/* C. seven commands by chain, chain 0 first */
	for (c = 0; !err && c < ac->nchains; c++)
		for (r = 0; !err && r < 7; r++)
			err = ac_iq_command(ac, c, r, &calg);

	/* D. end */
	if (!err)		/* A10: best and working slots, tone still on */
		ac_iq_best_take(ac, 0);
	if (!err && keep) {						/* 19, §3.5 */
		for (c = 0; c < ac->nchains; c++) {
			struct ac_iq_coef *w = &iq->work[c];

			iq->fin[c] = *w;
			brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_OFDM(c), w->a);
			brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_OFDM(c) + 1, w->b);
			brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_CCK(c), w->a);
			brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_CCK(c) + 1, w->b);
			brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_OFDM(c) + 2, w->d);
			brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_CCK(c) + 2, w->d);
		}
		iq->tx_valid = true;
		iq->tx_cs = ac->chanspec;
	}
	ac_iq_tone_off(ac);						/* 20 */
	wr(ac, 0x382, 0);
	ac_iq_best_take(ac, 1);
	if (!err && keep && (ac_iqcal & 4))				/* 21 */
		ac_iq_loft_tables(ac);
	saved = brcms_ac_freeze(ac);					/* 22 */
	for (c = 0; c < ac->nchains; c++)
		if (mask & BIT(c))
			ac_iq_gain_write(ac, c, &old[c]);
	brcms_ac_thaw(ac, saved);
	for (c = 0; c < ac->nchains; c++) {				/* 23 */
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < 16; i++) {
			int j;

			for (j = 0; j < 16 && ac_tx_saved[j] != ac_tx_restore[i]; j++)
				;
			wr(ac, P(c, ac_tx_restore[i]), ph[c][j]);
		}
	}
	wr(ac, ACPHY_RXFE_CTL, r19e);
	wr(ac, 0x40f, r40f);
	brcms_ac_resetcca(ac);
	udelay(2);
	for (c = 0; c < ac->nchains; c++) {				/* 24 */
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < 7; i++) {
			rwr(ac, R(c, ac_tx_radio[i]), ra[c][i]);
			if (ac_tx_radio[i] == AC_IQ_R24) {
				iq->r24w[c] = ra[c][i];
				iq->r24r[c] = rrd(ac, R(c, AC_IQ_R24));
			}
		}
	}
	wr(ac, ACPHY_CLASSCTL, r140);					/* 25 */
	brcms_ac_carrier_hold(ac, false);

	ac_iq_tx_log(ac, err, !err && keep);
	if (err || !keep) {	/* nothing kept: what the engine set put back */
		for (c = 0; c < ac->nchains; c++) {
			for (i = 0; i < 4; i++)
				rwr(ac, R(c, 0x02 + i), rad25[c][i]);
			for (i = 0; i < 5; i++)
				brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF,
						     AC_T0C_WORK(c) + woff[i],
						     wk[c][i]);
		}
	}
	v = rd(ac, 0x380);
	ac_info(ac, "J8-27-TX: chanspec %04x, index %u (multiplier %u): %s; tone %s, on %u us (budget %u), slowest command %u us (20000 max); 0x380 %04x after (bits 15:14 %u)%s\n",
		ac->chanspec, idx, calg.m1,
		!err ? (keep ? "done, results applied (OFDM and CCK)" :
			"done, DRY: nothing kept") :
		err == -ETIMEDOUT ? "ENGINE DID NOT GIVE THE HAND BACK" :
		err == -E2BIG ? "TIME BUDGET EXCEEDED" : "TONE NOT STARTED",
		tone ? "started" : "NOT started", iq->tone_us, AC_IQ_BUDGET_US,
		iq->engine_max_us, v, v >> 14,
		!err && keep && (ac_iqcal & 4) ? "; per-index leak tables written" : "");
	return err;
}

/* ---------------------------------------------------------------------- */
/* Receive calibration (§3.7, §3.8)                                        */
/* ---------------------------------------------------------------------- */

/* Accumulators of one chain for one tone: struct ac_iqrx_acc (ac_iqrx.h) */
#define ac_iq_acc ac_iqrx_acc

/*
 * Estimation (§3.7): n samples, wait w; all chains together, or one chain
 * at a time with the others forced (5 GHz). Returns false on a timeout.
 */
static bool ac_iq_estimate(struct brcms_ac *ac, u16 n, u8 w, bool each,
			   struct ac_iq_acc *acc)
{
	u8 mask = ac_iq_mask(ac);
	unsigned int t;
	u16 sv[AC_NCHAIN][4];
	int m, o, c;

	ac_iq_adc_pulse(ac, mask);
	wr(ac, 0x272, n);
	mod(ac, 0x271, 0x00ff, w);
	clr(ac, 0x270, BIT(1));
	for (m = 0; m < ac->nchains; m++) {
		if (!(mask & BIT(m)))
			continue;
		if (each) {
			for (o = 0; o < ac->nchains; o++) {
				if (o == m || !(mask & BIT(o)))
					continue;
				sv[o][0] = rd(ac, P(o, 0x720));
				sv[o][1] = rd(ac, P(o, 0x728));
				sv[o][2] = rd(ac, P(o, 0x721));
				sv[o][3] = rd(ac, P(o, 0x729));
				set(ac, P(o, 0x720), BIT(0));
				clr(ac, P(o, 0x728), BIT(0));
				set(ac, P(o, 0x721), BIT(2));
				clr(ac, P(o, 0x729), BIT(1));
			}
			udelay(1);
		}
		set(ac, 0x270, BIT(0));
		for (t = 0; t < AC_IQ_EST_US && (rd(ac, 0x270) & BIT(0)); t += 10)
			udelay(10);
		if (each)
			for (o = ac->nchains - 1; o >= 0; o--) {
				if (o == m || !(mask & BIT(o)))
					continue;
				wr(ac, P(o, 0x729), sv[o][3]);
				wr(ac, P(o, 0x721), sv[o][2]);
				wr(ac, P(o, 0x728), sv[o][1]);
				wr(ac, P(o, 0x720), sv[o][0]);
			}
		if (rd(ac, 0x270) & BIT(0))
			return false;
		for (c = 0; c < ac->nchains; c++) {
			u32 h, lo;

			if (!(mask & BIT(c)) || (each && c != m))
				continue;
			h = rd(ac, P(c, 0x6c1));
			lo = rd(ac, P(c, 0x6c0));
			acc[c].x = (s32)(h << 16 | lo);
			h = rd(ac, P(c, 0x6c3));
			lo = rd(ac, P(c, 0x6c2));
			acc[c].pi = h << 16 | lo;
			h = rd(ac, P(c, 0x6c5));
			lo = rd(ac, P(c, 0x6c4));
			acc[c].pq = h << 16 | lo;
		}
		if (!each)
			break;
	}
	return true;
}

/*
 * Arithmetic of §3.8 (CORDIC, arc sine, s, ratio, coefficients, slope):
 * ac_iqrx.c since J9 pass 26, with the variant of ac_iqcal_rx_var.
 */
#define ac_iq_round_div ac_iqrx_round_div

/* An angle (degrees x 65536) for "%s%d.%03d", sign kept under 1 degree */
#define AC_IQ_DEG(t)	(t) < 0 ? "-" : "", abs(t) / 65536,		\
			(int)((abs(t) % 65536) * 1000 / 65536)

/* J9 pass 26: the six fields of one chain, for the start and write lines */
static void ac_iq_p26_regs(struct brcms_ac *ac, const char *tag,
			   const char *when)
{
	ac_info(ac, "%s: %s: 0x6a0/0x6a1 c0 %03x %03x c1 %03x %03x c2 %03x %03x; 0x210 %04x 0x211 %04x 0x212 %04x\n",
		tag, when, rd(ac, P(0, 0x6a0)) & 0x3ff, rd(ac, P(0, 0x6a1)) & 0x3ff,
		rd(ac, P(1, 0x6a0)) & 0x3ff, rd(ac, P(1, 0x6a1)) & 0x3ff,
		rd(ac, P(2, 0x6a0)) & 0x3ff, rd(ac, P(2, 0x6a1)) & 0x3ff,
		rd(ac, 0x210), rd(ac, 0x211), rd(ac, 0x212));
}

/* Taps of chain c read back, compared with the row written */
static unsigned int ac_iq_freq_diff(struct brcms_ac *ac, int c)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	unsigned int n = 0;
	int t, s;

	for (t = 0; t < AC_IQRX_FREQ_TAPS; t++) {
		s = iq->frev[c] ? AC_IQRX_FREQ_TAPS - 1 - t : t;
		if (rd(ac, P(c, 0x6a4 + t)) != (u16)iq->freq[iq->frow[c]][s])
			n++;
	}
	return n;
}

/*
 * §3.8, mode according to the frequency, chain by chain then bit 0 of 0x211
 * (80 MHz, ac_iqcal_rx_freq, table loaded). The order of the words follows
 * the sign of the slope, hence the sign of the variant.
 */
static void ac_iq_freq_write(struct brcms_ac *ac, u8 mask)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	int c, t, s;

	for (c = 0; c < ac->nchains; c++) {
		if (!(mask & BIT(c)))
			continue;
		mod(ac, 0x210, 0x0007, 4);
		clr(ac, 0x211, BIT(1) | BIT(2));
		mod(ac, 0x212, 0x000f, 10);
		for (t = 0; t < AC_IQRX_FREQ_TAPS; t++) {
			s = iq->frev[c] ? AC_IQRX_FREQ_TAPS - 1 - t : t;
			wr(ac, P(c, 0x6a4 + t), (u16)iq->freq[iq->frow[c]][s]);
		}
	}
	set(ac, 0x211, BIT(0));
	iq->freq_cs = ac->chanspec;
	iq->freq_off_tune = false;
}

/* Pose of index idx on chain c, under freeze (§3.7 step 10 a) */
static void ac_iq_rx_gain(struct brcms_ac *ac, int c, u8 idx)
{
	struct ac_iq_gain g;
	u16 saved = brcms_ac_freeze(ac);

	ac_iq_gain_of(ac, idx, &g);
	ac_iq_gain_write(ac, c, &g);
	brcms_ac_thaw(ac, saved);
}

/* §3.7 step 8, the radio loopback of the band */
static void ac_iq_rx_radio_set(struct brcms_ac *ac, u8 mask)
{
	int c, i;

	for (c = 0; c < ac->nchains; c++) {
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < 6; i++)
			rwr(ac, R(c, ac_rx_radio[i]), 0);
		if (ac->band_2g) {
			rmod(ac, R(c, 0x20), BIT(2), BIT(2));
			rmod(ac, R(c, 0x22), BIT(9) | BIT(7), BIT(9) | BIT(7));
		} else {
			rmod(ac, R(c, 0x21), BIT(2), BIT(2));
			rmod(ac, R(c, 0x23), BIT(0) | BIT(9), BIT(0) | BIT(9));
		}
	}
}

static noinline_for_stack int ac_iq_rx(struct brcms_ac *ac)
{
	static const int t20[2] = { 1000, -1000 }, t40[2] = { 2000, -2000 };
	static const int t80[6] = { 4000, -4000, 12000, -12000, 16000, -16000 };
	static const int fk[3] = { 1000, 2000, 4000 };
	struct brcms_ac_iqcal *iq = ac->iq;
	int l = brcms_ac_cs_bw(ac->chanspec) - AC_BW_20, b5 = !ac->band_2g;
	u8 mask = ac_iq_mask(ac), idx = ac_iqcal_rx_idx[b5];
	bool keep = !ac_iqcal_dry, leak = ac->band_2g, each = b5, done;
	bool unsettled;
	const int *tones = l == 2 ? t80 : l == 1 ? t40 : t20;
	int ntones = l == 2 ? 6 : 2, c, i, k, err = 0;
	u16 sv[AC_NCHAIN][AC_RX_NSAVED], r678[AC_NCHAIN], ra[AC_NCHAIN][6];
	u16 c6a[AC_NCHAIN][2], r40f, r401, r211, saved, w;
	unsigned int var = ac_iqcal_rx_var;
	bool freq = l == 2 && ac_iqcal_rx_freq && iq->freq_tbl;
	s32 sin_t[AC_NCHAIN] = {}, cos_t[AC_NCHAIN] = {};
	struct ac_iq_gain old[AC_NCHAIN];
	struct ac_iq_acc acc[AC_NCHAIN], acc2[AC_NCHAIN];
	s64 th_sum[AC_NCHAIN] = {}, m_sum[AC_NCHAIN] = {};
	s8 dir[AC_NCHAIN] = {};
	bool settled[AC_NCHAIN] = {};
	char (*tl)[160] = iq->tl;
	int to[AC_NCHAIN] = {};

	iq->tone_us = 0;
	iq->rounds = 0;
	memset(iq->beyond, 0, sizeof(iq->beyond));
	memset(iq->slope, 0, sizeof(iq->slope));
	memset(iq->frow, 0, sizeof(iq->frow));
	memset(iq->frev, 0, sizeof(iq->frev));
	memset(iq->th_tone, 0, sizeof(iq->th_tone));

	/* A. preparation */
	ac_iq_p26_regs(ac, "J9-P26-C", "start of the receive calibration");
	r211 = rd(ac, 0x211);
	brcms_ac_carrier_hold(ac, true);				/* 1 */
	brcms_ac_force_rfseq(ac, 2);
	for (c = 0; c < ac->nchains; c++) {				/* 2 */
		c6a[c][0] = rd(ac, P(c, 0x6a0));
		c6a[c][1] = rd(ac, P(c, 0x6a1));
		if (!(mask & BIT(c)))
			continue;
		wr(ac, P(c, 0x6a0), 0);
		wr(ac, P(c, 0x6a1), 0);
	}
	clr(ac, 0x211, BIT(0));
	saved = brcms_ac_freeze(ac);					/* 3 */
	r40f = rd(ac, 0x40f);
	clr(ac, 0x40f, BIT(9));
	for (c = 0; c < ac->nchains; c++) {				/* 4 */
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < AC_RX_NSAVED; i++)
			sv[c][i] = rd(ac, P(c, ac_rx_reg(i)));
		ac_iq_gain_read(ac, c, &old[c]);
	}
	r401 = rd(ac, 0x401);						/* 5 */
	mod(ac, 0x401, 0x7007, mask);
	for (c = 0; c < ac->nchains; c++) {				/* 6 */
		if (!(mask & BIT(c)))
			continue;
		clr(ac, P(c, 0x73e), BIT(4) | BIT(5));			/* a */
		set(ac, P(c, 0x73e), BIT(12));
		set(ac, P(c, 0x721), BIT(0));				/* b */
		set(ac, P(c, 0x729), BIT(0));
		ac_iq_adc_setting(ac, c, l);				/* c */
		for (i = 0; i < 4; i++) {				/* d */
			static const u16 bd[4] = { BIT(5), BIT(6), BIT(11), BIT(12) };

			clr(ac, P(c, 0x729), bd[i]);
			set(ac, P(c, 0x721), bd[i]);
		}
		clr(ac, P(c, 0x729), 0xe000);
		set(ac, P(c, 0x721), BIT(13));
		clr(ac, P(c, 0x728), 0x3800);
		set(ac, P(c, 0x721), BIT(14));
		clr(ac, P(c, 0x728), BIT(1));				/* e */
		set(ac, P(c, 0x720), BIT(1));
		if (b5)							/* f */
			set(ac, P(c, 0x729), BIT(5));
		set(ac, P(c, 0x729), BIT(9));				/* g */
		set(ac, P(c, 0x721), BIT(9));
		for (i = 0; i < 6; i++) {				/* h */
			static const u8 b0[6] = { 7, 2, 1, 6, 8, 4 };

			clr(ac, P(c, 0x736), BIT(b0[i]));
			set(ac, P(c, 0x724), BIT(b0[i]));
		}
		for (i = 0; i < 4; i++) {
			static const u8 b1[4] = { 9, 5, 3, 0 };

			set(ac, P(c, 0x736), BIT(b1[i]));
			set(ac, P(c, 0x724), BIT(b1[i]));
		}
		w = brcms_ac_tbl_read16(ac, ACPHY_TBL_RFSEQ,		/* i */
					l == 2 ? 0x441 + 2 * c : 0x140 + 0x10 * c + l);
		mod(ac, P(c, 0x735), 0x0700, (w & 7) << 8);
		set(ac, P(c, 0x723), BIT(3));
		mod(ac, P(c, 0x735), 0x3800, ((w >> 3) & 7) << 11);
		set(ac, P(c, 0x723), BIT(4));
		mod(ac, P(c, 0x737), 0x00ff, (w >> 6) & 0xff);
		set(ac, P(c, 0x723), BIT(9));
		clr(ac, P(c, 0x735), BIT(14));				/* j */
		set(ac, P(c, 0x723), BIT(5));
		set(ac, P(c, 0x735), BIT(0));
		set(ac, P(c, 0x723), BIT(0));
		set(ac, P(c, 0x729), BIT(8));
		set(ac, P(c, 0x721), BIT(8));
		r678[c] = rd(ac, P(c, 0x678));				/* k */
		clr(ac, P(c, 0x678), BIT(0));
	}
	brcms_ac_thaw(ac, saved);					/* 7 */
	for (c = 0; c < ac->nchains; c++) {				/* 8 */
		if (!(mask & BIT(c)))
			continue;
		for (i = 0; i < 6; i++)
			ra[c][i] = rrd(ac, R(c, ac_rx_radio[i]));
	}
	ac_iq_rx_radio_set(ac, mask);

	/* B. loopback gain, under freeze */
	saved = brcms_ac_freeze(ac);
	for (c = 0; c < ac->nchains; c++) {				/* 9 */
		iq->rank[c] = b5 ? 4 : 0;
		settled[c] = !(mask & BIT(c));
	}
	for (k = 0; k < AC_IQ_ROUNDS && !err; k++) {			/* 10 */
		done = true;
		for (c = 0; c < ac->nchains; c++)
			done &= settled[c];
		if (done)
			break;
		iq->rounds = k + 1;
		for (c = 0; c < ac->nchains; c++) {			/* a */
			const struct ac_rx_step *st;
			u16 g;

			if (settled[c])
				continue;
			st = &iq->loop[b5][iq->rank[c]];
			g = (rd(ac, P(c, 0x6dc)) >> 7) & 0xf;
			wr(ac, P(c, 0x730), g << 6 | (b5 ? 6 : 0) << 3);
			wr(ac, P(c, 0x731), b5 ? 4 : 0);
			mod(ac, P(c, 0x734), 0x003f, (st->f1 & 7) << 3 | (st->f2 & 7));
			set(ac, P(c, 0x722), BIT(1) | BIT(2) | BIT(3));
			ac_iq_rx_gain(ac, c, idx);
		}
		if (ac_iq_over_budget(iq)) {
			err = -E2BIG;
			break;
		}
		if (!ac_iq_tone_on(ac, fk[l], 181, false)) {		/* b */
			ac_iq_tone_off(ac);
			err = -EIO;
			break;
		}
		if (!ac_iq_estimate(ac, 1024, 32, false, acc))		/* c */
			err = -ETIMEDOUT;
		ac_iq_tone_off(ac);					/* d */
		if (err)
			break;
		for (c = 0; c < ac->nchains; c++) {			/* e */
			u32 p;

			if (settled[c])
				continue;
			p = (u32)(((u64)acc[c].pi + 512) / 1024 +
				  ((u64)acc[c].pq + 512) / 1024);
			iq->pfin[c] = p;
			if (!dir[c]) {
				if (p > 5789) {
					while (p > 5789 && iq->rank[c] > 1) {
						p /= 2;
						iq->rank[c]--;
					}
					dir[c] = -1;
				} else if (p < 2903) {
					while (p < 2903 && iq->rank[c] < 8) {
						p *= 2;
						iq->rank[c]++;
					}
					dir[c] = 1;
				} else {
					settled[c] = true;
				}
			} else if (dir[c] > 0) {
				if (p > 2903)
					settled[c] = true;
				else if (++iq->rank[c] > 10)
					settled[c] = iq->beyond[c] = true;
			} else {
				if (p <= 5789)
					settled[c] = true;
				else if (!iq->rank[c])	/* not in the spec: bounded */
					settled[c] = iq->beyond[c] = true;
				else
					iq->rank[c]--;
			}
		}
	}
	brcms_ac_thaw(ac, saved);
	for (c = 0; c < ac->nchains; c++)
		if (!settled[c])
			iq->beyond[c] = true;	/* rounds exhausted */

	/* C. measurements */
	for (c = 0; c < AC_NCHAIN; c++)
		tl[c][0] = 0;
	for (k = 0; k < ntones && !err; k++) {
		if (ac_iq_over_budget(iq)) {
			err = -E2BIG;
			break;
		}
		if (!ac_iq_tone_on(ac, tones[k], 181, false)) {		/* 11 */
			ac_iq_tone_off(ac);
			err = -EIO;
			break;
		}
		if (!ac_iq_estimate(ac, l == 2 ? 12288 : 16384, 32, each, acc)) /* 12 */
			err = -ETIMEDOUT;
		if (!err && leak) {					/* 13 */
			for (c = 0; c < ac->nchains; c++)
				if (mask & BIT(c))
					for (i = 0; i < 6; i++)
						rwr(ac, R(c, ac_rx_radio[i]), ra[c][i]);
			if (!ac_iq_estimate(ac, 16384, 32, each, acc2))
				err = -ETIMEDOUT;
			ac_iq_rx_radio_set(ac, mask);
		}
		ac_iq_tone_off(ac);					/* 14 */
		if (err)
			break;
		for (c = 0; c < ac->nchains; c++) {			/* 15 */
			s32 s, th, m;

			if (!(mask & BIT(c)))
				continue;
			s = ac_iqrx_s(&acc[c], var);
			if (leak) {
				u64 p1 = (u64)acc[c].pi + acc[c].pq;
				u64 p2 = (u64)acc2[c].pi + acc2[c].pq;
				u32 r = p1 ? int_sqrt64(div64_u64(p2 << 20, p1)) : 0;

				if (r >= 42)
					s += (s32)div_s64((s64)r *
							  (s - ac_iqrx_s(&acc2[c], var)),
							  1024);
			}
			th = ac_iqrx_asin(s);
			m = ac_iqrx_ratio(&acc[c], var);
			th_sum[c] += th;
			m_sum[c] += m;
			iq->th_tone[c][k] = th;
			/* J9 pass 26: accumulators of the tone (clean-room spec 43 P5b, Q0b) */
			ac_info(ac, "J9-P26-T: chain %d, tone %+d kHz: X %d A %u B %u; s %d (1.0 = 65536), angle %s%d.%03d deg, m %d (variant %u)\n",
				c, tones[k], acc[c].x, acc[c].pi, acc[c].pq, s,
				AC_IQ_DEG(th), m, var);
			to[c] += scnprintf(tl[c] + to[c], sizeof(iq->tl[c]) - to[c],
					   "%s%+d kHz: angle %s%d.%03d m %d",
					   k ? "; " : "", tones[k], AC_IQ_DEG(th), m);
		}
	}

	/* D. end */
	for (c = 0; c < ac->nchains; c++) {				/* 16 */
		struct ac_iqrx_coef kf;

		if (!(mask & BIT(c)) || err)
			continue;
		iq->theta[c] = (s32)ac_iq_round_div(th_sum[c], ntones);
		iq->ratio[c] = (s32)ac_iq_round_div(m_sum[c], ntones);
		/* J9 pass 26: order and sign of the variant (clean-room spec 43 §2.4bis) */
		ac_iqrx_coef(iq->theta[c], iq->ratio[c], var,
			     ac_iqcal_rx_phase_only, &kf);
		iq->c6a0[c] = kf.r6a0;
		iq->c6a1[c] = kf.r6a1;
		sin_t[c] = kf.sin_term;
		cos_t[c] = kf.cos_term;
		/* §3.8, mode according to the frequency (80 MHz): slope, row */
		iq->slope[c] = ac_iqrx_slope(iq->th_tone[c], tones, ntones);
		iq->frow[c] = ac_iqrx_freq_row(iq->slope[c], &iq->frev[c]);
	}
	/*
	 * Not in the spec, on the safe side: a chain whose loopback did not
	 * settle in the window (rank past 10, under 0, rounds exhausted) was
	 * measured out of the range of the original driver; nothing is written
	 * then (likely at a weak index, Q6).
	 */
	unsettled = false;
	for (c = 0; c < ac->nchains; c++)
		if ((mask & BIT(c)) && iq->beyond[c])
			unsettled = true;
	if (unsettled)
		keep = false;
	for (c = 0; c < ac->nchains; c++) {
		if (!(mask & BIT(c)))
			continue;
		if (!err && keep) {
			wr(ac, P(c, 0x6a0), iq->c6a0[c]);
			wr(ac, P(c, 0x6a1), iq->c6a1[c]);
		} else {
			wr(ac, P(c, 0x6a0), c6a[c][0]);
			wr(ac, P(c, 0x6a1), c6a[c][1]);
		}
	}
	/*
	 * J9 pass 26: the filter according to the frequency, 80 MHz only and
	 * only with ac_iqcal_rx_freq and its table. Otherwise bit 0 of 0x211
	 * stays at 0 after kept coefficients (§3.7 step 2, as in 20 and
	 * 40 MHz), and goes back to its value before when nothing is kept.
	 */
	if (!err && keep && freq) {
		ac_iq_freq_write(ac, mask);
	} else if (!err && keep) {
		iq->freq_cs = 0;
	} else {
		mod(ac, 0x211, BIT(0), r211 & BIT(0));
	}
	for (c = 0; c < ac->nchains; c++) {
		if (!(mask & BIT(c)))
			continue;
		ac_info(ac, "J9-P26-W: chain %d, variant %u%s: m sin %d, m cos %d -> 0x6a0 %03x 0x6a1 %03x (%s); read back 0x6a0 %03x 0x6a1 %03x; slope %d, row %u%s%s%s\n",
			c, var, ac_iqcal_rx_phase_only ? " phase only" : "",
			sin_t[c], cos_t[c], iq->c6a0[c], iq->c6a1[c],
			err ? "abandoned, nothing written" : !keep ?
			"not written, values of before put back" : "written",
			rd(ac, P(c, 0x6a0)) & 0x3ff, rd(ac, P(c, 0x6a1)) & 0x3ff,
			iq->slope[c], iq->frow[c],
			iq->frev[c] ? " (words reversed)" : "",
			l != 2 ? "; filter not used (not 80 MHz)" :
			!ac_iqcal_rx_freq ? "; filter not asked" :
			!iq->freq_tbl ? "; filter CLOSED (no table)" :
			!(!err && keep) ? "; filter not written" :
			"; filter written",
			!err && keep && freq && ac_iq_freq_diff(ac, c) ?
			", TAPS READ BACK DIFFERENT" : "");
	}
	ac_iq_p26_regs(ac, "J9-P26-C", "after the write");
	for (c = 0; c < ac->nchains; c++)				/* 17 */
		if (mask & BIT(c))
			for (i = 0; i < 6; i++)
				rwr(ac, R(c, ac_rx_radio[i]), ra[c][i]);
	saved = brcms_ac_freeze(ac);					/* 18 */
	wr(ac, 0x401, r401);
	for (c = 0; c < ac->nchains; c++) {
		if (!(mask & BIT(c)))
			continue;
		/* our fixed gain, as kept at step 4 (never the 20 of the original) */
		ac_iq_gain_write(ac, c, &old[c]);
		wr(ac, P(c, 0x73e), sv[c][24]);
		wr(ac, P(c, 0x678), r678[c]);
		for (i = 0; i < AC_RX_NSAVED; i++)
			if (ac_rx_reg(i) != 0x73e)
				wr(ac, P(c, ac_rx_reg(i)), sv[c][i]);
	}
	wr(ac, 0x40f, r40f);
	brcms_ac_force_rfseq(ac, 2);
	brcms_ac_thaw(ac, saved);
	brcms_ac_carrier_hold(ac, false);				/* 19 */

	for (c = 0; c < ac->nchains; c++) {
		if (!(mask & BIT(c)))
			continue;
		ac_info(ac, "J8-27-A11/A12: chain %d: loopback rank %u%s, P %u (2903 to 5789 expected); %s; mean angle %s%d.%03d deg, mean ratio %d; 0x6a0 %03x 0x6a1 %03x %s\n",
			c, iq->rank[c], iq->beyond[c] ? " (NOT SETTLED in the window)" : "",
			iq->pfin[c], tl[c][0] ? tl[c] : "no measurement",
			AC_IQ_DEG(iq->theta[c]), iq->ratio[c], iq->c6a0[c], iq->c6a1[c],
			err ? "ABANDONED, nothing written" :
			keep ? "written" : unsettled ?
			"computed, NOT WRITTEN (a loopback did not settle)" :
			"computed, DRY: not written");
	}
	ac_info(ac, "J8-27-RX: chanspec %04x, index %u, %u loopback rounds, %d tones%s%s: %s; tones on %u us (budget %u)\n",
		ac->chanspec, idx, iq->rounds, ntones,
		each ? ", chain by chain" : "", leak ? ", leak compensation" : "",
		!err ? (keep ? "done, coefficients written" :
			unsettled ? "done, NOT WRITTEN (loopback not settled)" :
			"done, DRY") :
		err == -ETIMEDOUT ? "ESTIMATOR DID NOT FINISH" :
		err == -E2BIG ? "TIME BUDGET EXCEEDED" : "TONE NOT STARTED",
		iq->tone_us, AC_IQ_BUDGET_US);
	if (!err && keep)
		iq->rx_cs = ac->chanspec;
	return err;
}

/* ---------------------------------------------------------------------- */
/* One pass (§3.2), with the safety of the project                        */
/* ---------------------------------------------------------------------- */

/* A7 and the gain: false (SAFETY) when something had to be put back */
static bool ac_iq_after(struct brcms_ac *ac, const char *what)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	unsigned int n, gdiff;
	bool ok;

	ac_iq_snap_take(ac, &iq->after);
	n = ac_iq_snap_cmp(ac, what, &gdiff);
	ok = brcms_ac_txpwr_check(ac, NULL);
	if (gdiff || !ok) {
		brcms_ac_txgain_restore(ac);
		ok = brcms_ac_txpwr_check(ac, "J8-27 SAFETY");
		iq->dead = true;
		ac_err(ac, "J8-27: SAFETY: TX gain in place after the %s calibration NOT the one before (%u differences): fixed index %u put again, read-back %s; IQ calibrations closed until the module is reloaded\n",
		       what, gdiff, ac->txidx, ok ? "ok" : "NOT AS PUT");
		if (!ok)
			brcms_ac_safety_fail(ac, "gain after an IQ calibration");
		return false;
	}
	if (n) {
		iq->dead = true;
		ac_err(ac, "J8-27: SAFETY: %u registers of A7 differed after the %s calibration, put back; IQ calibrations closed until the module is reloaded\n",
		       n, what);
		return false;
	}
	return true;
}

static const char *ac_iq_refusal(struct brcms_ac *ac, bool tx)
{
	unsigned int b5 = !ac->band_2g;
	unsigned int idx = tx ? ac_iqcal_tx_idx[b5] : ac_iqcal_rx_idx[b5];
	unsigned int apple = tx ? AC_IQ_TX_APPLE :
			     b5 ? AC_IQ_RX_APPLE_5G : AC_IQ_RX_APPLE_2G;

	if (idx > AC_TXIDX_WEAKEST)
		return "index above 127";
	if (idx < apple)
		return "index stronger than the original driver's (project decision of 23/11/2026)";
	if (tx && !ac->iq->tx_tables)
		return "tables of §4.1 and §4.2 not loaded";
	if (!tx && !ac->iq->rx_tables)
		return "tables of §4.4 not loaded";
	if (!tx && ac_iqcal_rx_var >= AC_IQRX_NVAR)
		return "ac_iqcal_rx_var above 3";
	return NULL;
}

/*
 * At the PHY watchdog turn of a full calibration (clean-room spec 28 §3.9), after the
 * idle measurement. Logs A1 to A6 once per BSS start or after a PHY init,
 * and runs one pass when a BSS was started and ac_iqcal asks for it. Mutex
 * held.
 */
void brcms_ac_iqcal_full(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	const char *no = NULL, *no_tx = NULL, *no_rx = NULL;
	bool bss = iq && iq->bss_req;
	u8 kept[AC_NCHAIN];
	bool was, go_tx, go_rx, ok = true;
	int sub = 0;

	if (!ac->hw_up || !ac->radio_on || !ac->chanspec ||
	    !brcms_ac_core_live(ac))
		return;
	if (!iq) {
		/* closed: state of A1 to A6 at the start of each BSS only */
		if (ac->ap.up && !ac->iq_state_logged) {
			ac_iq_log_state(ac, why);
			ac->iq_state_logged = true;
		}
		return;
	}
	iq->bss_req = false;
	if (!bss)
		return;
	ac_iq_log_state(ac, "before the pass (no calibration since the PHY init or the last pass)");
	if (!ac->band_2g)
		sub = brcms_ac_subband(ac, 5000 + 5 * AC_CS_CHAN(ac->chanspec));
	if (iq->dead)
		no = "a SAFETY line was given (reload the module)";
	else if (brcms_ac_listen_refuse(ac, AC_LS_IQCAL))	/* J9 pass 8 */
		no = "listen-only channel: no tone (clean-room spec 36 §5 point 3)";
	else if (!ac->ap.up)
		no = "no BSS up";
	else if (ac->scanning)
		no = "scan in progress";
	else if (ac->phy_rev != 1 || ac->radio_rev != 4)
		no = "not AC-PHY rev 1 with a radio rev 4";
	else if (sub == 4)
		no = "5 GHz sub-band 4 (index of rank 6 not ported)";
	else if (ac->tx_blocked || !ac->tx_safe)
		no = "emission not allowed (safety read-back)";
	else if (READ_ONCE(ac->temp.removed))
		no = "a TX chain out of service by the thermal protection";
	if (no) {
		iq->refused++;
		ac_warn(ac, "J8-27: IQ calibration pass NOT run (%s): %s\n", why, no);
		return;
	}
	no_tx = (ac_iqcal & 2) ? ac_iq_refusal(ac, true) : "not asked";
	no_rx = (ac_iqcal & 1) ? ac_iq_refusal(ac, false) : "not asked";
	go_tx = !no_tx;
	go_rx = !no_rx;
	ac_warn(ac, "J8-27: IQ calibration pass (%s) on chanspec %04x: transmit %s%s (index %u), receive %s%s (index %u)%s; TONES RADIATE (clean-room spec 27 §3.10)\n",
		why, ac->chanspec, go_tx ? "yes" : "NO: ", go_tx ? "" : no_tx,
		ac_iqcal_tx_idx[!ac->band_2g], go_rx ? "yes" : "NO: ",
		go_rx ? "" : no_rx, ac_iqcal_rx_idx[!ac->band_2g],
		ac_iqcal_dry ? ", DRY" : "");
	if (!go_tx && !go_rx)
		return;
	iq->passes++;
	was = brcms_ac_loop_pause(ac, kept);				/* 1 */
	if (!brcms_ac_mac_suspend(ac)) {				/* 3 */
		brcms_ac_mac_enable(ac);
		if (was)
			brcms_ac_loop_resume(ac, kept);
		ac_err(ac, "J8-27: MAC not suspended: no IQ calibration\n");
		return;
	}
	iq->mult_kept = false;
	iq->tone_on = false;
	if (go_tx) {
		ac_iq_snap_take(ac, &iq->before);
		if (ac_iq_tx(ac))
			iq->tx_fail++;
		else
			iq->tx_ok++;
		ok = ac_iq_after(ac, "transmit");
		if (iq->tone_on || (rd(ac, 0x380) & 0xc000)) {
			iq->dead = true;
			ok = false;
			ac_err(ac, "J8-27: SAFETY: tone or engine still running after the transmit calibration (0x380 %04x, 0x464 %04x): IQ calibrations closed\n",
			       rd(ac, 0x380), rd(ac, 0x464));
		}
	}
	if (go_rx && ok) {
		ac_iq_snap_take(ac, &iq->before);
		if (ac_iq_rx(ac))
			iq->rx_fail++;
		else
			iq->rx_ok++;
		ok = ac_iq_after(ac, "receive");
	}
	if (ok && !ac_iqcal_dry && iq->tx_valid && iq->tx_cs == ac->chanspec) {
		u16 saved = brcms_ac_freeze(ac);

		brcms_ac_tbl_write16(ac, AC_TBL_TXCOEF, AC_T0C_WITNESS, AC_WITNESS);
		brcms_ac_thaw(ac, saved);
	}
	if ((rd(ac, 0x464) & 3) && ok) {
		iq->dead = true;
		ac_err(ac, "J8-27: SAFETY: sample play still on after the pass (0x464 %04x): IQ calibrations closed\n",
		       rd(ac, 0x464));
	}
	brcms_ac_mac_enable(ac);
	if (was)							/* 5 */
		brcms_ac_loop_resume(ac, kept);
	ac_iq_log_state(ac, "after the pass");
	ac_info(ac, "J8-27: pass %u done: transmit %u ok %u failed, receive %u ok %u failed, %u refused%s; fixed index %u, loop %s\n",
		iq->passes, iq->tx_ok, iq->tx_fail, iq->rx_ok, iq->rx_fail,
		iq->refused, iq->dead ? "; CLOSED until reload" : "", ac->txidx,
		ac->lp.open ? "open" : "cut");
}

/* BSS started (clean-room spec 27 §3.1, UP_BSS): one pass at the next watchdog turn */
void brcms_ac_iqcal_bss(struct brcms_ac *ac)
{
	/* J9 pass 8: no pass asked on a listen-only channel */
	if (ac->iq && !brcms_ac_listen_refuse(ac, AC_LS_IQCAL))
		ac->iq->bss_req = true;
	ac->iq_state_logged = false;
}

/* After a PHY init the coefficients are those of the load (§3.1) */
void brcms_ac_iqcal_phy_init(struct brcms_ac *ac)
{
	if (ac->iq) {
		ac->iq->tx_valid = false;
		ac->iq->rx_cs = 0;
		/* J9 pass 26: no filter according to the frequency kept */
		if (ac->iq->freq_cs)
			clr(ac, 0x211, BIT(0));
		ac->iq->freq_cs = 0;
		ac->iq->freq_off_tune = false;
	}
}

/*
 * J9 pass 26, after each tune (brcms_ac_set_chanspec, MAC suspended). Not in
 * the spec, on the safe side: the filter according to the frequency is used
 * on the chanspec of its calibration only (80 MHz); a tune elsewhere (a scan,
 * a change of width) disables it, the tune back enables it again with the
 * same taps.
 */
void brcms_ac_iqcal_tune(struct brcms_ac *ac)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	bool on;

	if (!iq || !iq->freq_cs)
		return;
	on = ac->chanspec == iq->freq_cs;
	if (on == !iq->freq_off_tune)
		return;
	mod(ac, 0x211, BIT(0), on ? BIT(0) : 0);
	iq->freq_off_tune = !on;
	iq->freq_toggles++;
	if (iq->freq_toggles <= 20 || !(iq->freq_toggles % 100))
		ac_info(ac, "J9-P26-F: chanspec %04x: filter according to the frequency (calibrated on %04x) %s; 0x211 %04x; %u changes\n",
			ac->chanspec, iq->freq_cs, on ? "enabled again" :
			"disabled", rd(ac, 0x211), iq->freq_toggles);
}

/*
 * J9 pass 26, at each statistics line (clean-room spec 43 P5, assertion of hold):
 * 0x6A0/0x6A1 of each chain read back against the values written, and the
 * filter according to the frequency (0x210 to 0x212, taps). Only when the
 * receive calibration is asked (bit 0 of ac_iqcal). Mutex held.
 */
void brcms_ac_iqcal_stats(struct brcms_ac *ac)
{
	struct brcms_ac_iqcal *iq = ac->iq;
	u16 v[AC_NCHAIN][2] = { }, r210 = 0, r211 = 0, r212 = 0;
	unsigned int diff = 0, tdiff = 0;
	u8 mask;
	bool ok;
	int c;

	if (!iq || !(ac_iqcal & 1) || !ac->hw_up || !ac->chanspec)
		return;
	mask = ac_iq_mask(ac);
	ok = brcms_ac_mac_suspend(ac);
	if (ok) {
		for (c = 0; c < ac->nchains; c++) {
			v[c][0] = rd(ac, P(c, 0x6a0)) & 0x3ff;
			v[c][1] = rd(ac, P(c, 0x6a1)) & 0x3ff;
			if (!(mask & BIT(c)) || !iq->rx_cs)
				continue;
			if (v[c][0] != iq->c6a0[c] || v[c][1] != iq->c6a1[c])
				diff++;
			if (iq->freq_cs)
				tdiff += ac_iq_freq_diff(ac, c);
		}
		r210 = rd(ac, 0x210);
		r211 = rd(ac, 0x211);
		r212 = rd(ac, 0x212);
	}
	brcms_ac_mac_enable(ac);
	iq->hist_lines++;
	if (!ok) {
		ac_info(ac, "J9-P26-H: chanspec %04x: MAC not suspended, nothing read\n",
			ac->chanspec);
		return;
	}
	ac_info(ac, "J9-P26-H: chanspec %04x: 0x6a0/0x6a1 c0 %03x %03x c1 %03x %03x c2 %03x %03x (%s); 0x210 %04x 0x211 %04x 0x212 %04x; filter %s%s\n",
		ac->chanspec, v[0][0], v[0][1], v[1][0], v[1][1], v[2][0], v[2][1],
		!iq->rx_cs ? "no receive calibration kept since the PHY init" :
		diff ? "NOT the values written" : "as written",
		r210, r211, r212,
		!iq->freq_cs ? "not in service" : iq->freq_off_tune ?
		"disabled (tuned elsewhere)" : "in service",
		tdiff ? ", TAPS DIFFERENT" : "");
}
