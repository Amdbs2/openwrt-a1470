/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain arithmetic of the receive IQ calibration of
 * the AC-PHY rev 1 (revised on 30/11/2026). No kernel call apart
 * from the 64-bit divisions of linux/math64.h, so that hosttest/iqrx.c
 * builds ac_iqrx.c on the PC; the estimator is read and the registers are
 * written by ac_iqcal.c.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 27 §3.8, as revised on 30/11/2026
 *    (note at the head of clean-room spec 27);
 *  - clean-room spec 43 §2.4bis (points 1 to 5),
 *    §1.2, §2.4 point 4.
 *
 * Four variants of the computation, for the trial of pass 26 (order of the
 * two registers x sign of the sine), chosen by ac_iqcal_rx_var:
 *   0  revised spec: s = -X / sqrt(PI x PQ); 0x6A0 = m sin, 0x6A1 = m cos;
 *   1  sign of the revised spec, order of before: 0x6A0 = m cos, 0x6A1 = m sin;
 *   2  order of the revised spec, sign of before: s = +X / sqrt(PI x PQ);
 *   3  as before the revision, exactly the arithmetic of passes 6 to 25
 *      (ratio from the floor of PQ 2^20 / PI, products rounded half away
 *      from zero).
 * Variants 0 to 2 use the arithmetic of clean-room spec 43 §2.4bis: the quotient
 * (PQ - PI) / PI in units of 2^-20 rounded to the nearest before the
 * square root (point 2), the product shifted right by 15, plus 1, shifted
 * right by 1 (point 4).
 */
#ifndef BRCMSMAC_AC_IQRX_H
#define BRCMSMAC_AC_IQRX_H

#define AC_IQRX_ONE		65536		/* 1.0 of s, sine, cosine */
#define AC_IQRX_DEG		65536		/* 1 degree of the angle */
#define AC_IQRX_RATIO_ONE	1024		/* 1.0 of the ratio m */
#define AC_IQRX_NVAR		4
#define AC_IQRX_FREQ_ROWS	11		/* clean-room spec 27 §4.5 */
#define AC_IQRX_FREQ_TAPS	11
#define AC_IQRX_FREQ_K		30		/* §3.8, 80 MHz */

/* Accumulators of one chain for one tone (clean-room spec 27 §1.3) */
struct ac_iqrx_acc {
	s32 x;		/* I.Q product, 0x6C1:0x6C0 */
	u32 pi, pq;	/* 0x6C3:0x6C2 ("A"), 0x6C5:0x6C4 ("B") */
};

/* Two coefficients of a chain, 10 bits each, ready for 0x6A0 and 0x6A1 */
struct ac_iqrx_coef {
	s32 sin_term, cos_term;		/* m sin(theta), m cos(theta), unmasked */
	u16 r6a0, r6a1;			/* 10 low bits, after the variant */
	bool sin_in_6a0;		/* where the cross term went */
};

bool ac_iqrx_var_negates(unsigned int var);
bool ac_iqrx_var_sin_first(unsigned int var);
const char *ac_iqrx_var_name(unsigned int var);

/* Rotation by CORDIC, angle within +-90 degrees: cos, sin (1.0 = 65536) */
void ac_iqrx_rot(s32 theta, s32 *cs, s32 *sn);
/* Arc sine of s (1.0 = 65536), in degrees x 65536 */
s32 ac_iqrx_asin(s32 s);
/* Sine of the angle of one tone, sign of the variant (point 1) */
s32 ac_iqrx_s(const struct ac_iqrx_acc *a, unsigned int var);
/* Ratio m of one tone (point 2; old arithmetic for variant 3) */
s32 ac_iqrx_ratio(const struct ac_iqrx_acc *a, unsigned int var);
/* Division rounded to the nearest, half away from zero */
s64 ac_iqrx_round_div(s64 n, s64 d);
/*
 * Coefficients from the mean angle and mean ratio (point 4). phase_only:
 * the register of the gain term gets its neutral value, 0 (clean-room spec 27 §1.3:
 * "0 = pas de compensation"; a perfect chain, m = 1024 and theta = 0,
 * gives 0 there, §3.8).
 */
void ac_iqrx_coef(s32 theta, s32 ratio, unsigned int var, bool phase_only,
		  struct ac_iqrx_coef *k);
/*
 * Slope of the angle over the tones (point 5, 80 MHz): rounded
 * (-30 x sum(u theta) / sum(u^2) / 32768), u = tone in signed half-MHz.
 */
s32 ac_iqrx_slope(const s32 *theta, const int *tone_khz, int n);
/* Row of the filter table, and whether its 11 words go in reverse order */
unsigned int ac_iqrx_freq_row(s32 slope, bool *reverse);
/* Row 0 is the identity: one tap not zero, the centre one (clean-room spec 27 §4.5) */
bool ac_iqrx_freq_table_ok(const s16 t[AC_IQRX_FREQ_ROWS][AC_IQRX_FREQ_TAPS]);

#endif
