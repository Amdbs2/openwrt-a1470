// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: plain arithmetic of the receive IQ calibration (clean-room spec 27
 * §3.8 revised, clean-room spec 43 §2.4bis). See ac_iqrx.h.
 */
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/math64.h>

#include "ac_iqrx.h"

/* CORDIC gain 0.607252935 x 65536 (CORDIC_ANGLE_GEN of linux/cordic.h) */
#define AC_IQRX_CORDIC_GEN	39797

bool ac_iqrx_var_negates(unsigned int var)
{
	return var == 0 || var == 1;
}

bool ac_iqrx_var_sin_first(unsigned int var)
{
	return var == 0 || var == 2;
}

const char *ac_iqrx_var_name(unsigned int var)
{
	switch (var) {
	case 0:
		return "revised spec (s = -X/sqrt(PI PQ), 0x6a0 = m sin, 0x6a1 = m cos)";
	case 1:
		return "revised sign, old order (s = -X/sqrt(PI PQ), 0x6a0 = m cos, 0x6a1 = m sin)";
	case 2:
		return "revised order, old sign (s = +X/sqrt(PI PQ), 0x6a0 = m sin, 0x6a1 = m cos)";
	case 3:
		return "as before the revision (s = +X/sqrt(PI PQ), 0x6a0 = m cos, 0x6a1 = m sin)";
	}
	return "invalid";
}

/* Floor of the square root */
static u64 ac_iqrx_isqrt(u64 v)
{
	u64 r = 0, b = 1ULL << 62;

	while (b > v)
		b >>= 2;
	while (b) {
		if (v >= r + b) {
			v -= r + b;
			r = (r >> 1) + b;
		} else {
			r >>= 1;
		}
		b >>= 2;
	}
	return r;
}

s64 ac_iqrx_round_div(s64 n, s64 d)
{
	if (d < 0) {
		n = -n;
		d = -d;
	}
	return n >= 0 ? div64_s64(n + d / 2, d) : -div64_s64(-n + d / 2, d);
}

void ac_iqrx_rot(s32 theta, s32 *cs, s32 *sn)
{
	static const s32 atan_fx[18] = {	/* atan(2^-i), degrees x 65536 */
		2949120, 1740967, 919879, 466945, 234379, 117304, 58666,
		29335, 14668, 7334, 3667, 1833, 917, 458, 229, 115, 57, 29
	};
	s32 x = AC_IQRX_CORDIC_GEN, y = 0, a = 0, t;
	int i;

	for (i = 0; i < 18; i++) {
		if (theta > a) {
			t = x - (y >> i);
			y += x >> i;
			a += atan_fx[i];
		} else {
			t = x + (y >> i);
			y -= x >> i;
			a -= atan_fx[i];
		}
		x = t;
	}
	*cs = x;
	*sn = y;
}

s32 ac_iqrx_asin(s32 s)
{
	s32 lo = -90 * AC_IQRX_DEG, hi = 90 * AC_IQRX_DEG, mid, c, sn;
	int i;

	if (s > AC_IQRX_ONE)
		s = AC_IQRX_ONE;
	if (s < -AC_IQRX_ONE)
		s = -AC_IQRX_ONE;
	for (i = 0; i < 26 && hi - lo > 1; i++) {
		mid = lo + (hi - lo) / 2;
		ac_iqrx_rot(mid, &c, &sn);
		if (sn < s)
			lo = mid;
		else
			hi = mid;
	}
	return lo + (hi - lo) / 2;
}

s32 ac_iqrx_s(const struct ac_iqrx_acc *a, unsigned int var)
{
	u64 r = ac_iqrx_isqrt((u64)a->pi * a->pq);
	s64 s;

	if (!r)
		return 0;
	s = div64_s64((s64)a->x * AC_IQRX_ONE, (s64)r);
	if (s > AC_IQRX_ONE)
		s = AC_IQRX_ONE;
	if (s < -AC_IQRX_ONE)
		s = -AC_IQRX_ONE;
	return ac_iqrx_var_negates(var) ? -(s32)s : (s32)s;
}

s32 ac_iqrx_ratio(const struct ac_iqrx_acc *a, unsigned int var)
{
	s64 q, v;

	if (!a->pi)
		return AC_IQRX_RATIO_ONE;
	if (var == 3)
		return (s32)ac_iqrx_isqrt(div64_u64((u64)a->pq << 20, a->pi));
	/* clean-room spec 43 §2.4bis point 2: sqrt(2^20 x (1 + (B - A) / A)) */
	q = ac_iqrx_round_div(((s64)a->pq - (s64)a->pi) * (1LL << 20),
			      (s64)a->pi);
	v = (1LL << 20) + q;
	return v > 0 ? (s32)ac_iqrx_isqrt((u64)v) : 0;
}

/* Point 4: product shifted right by 15, plus 1, shifted right by 1 */
static s32 ac_iqrx_round_prod(s32 m, s32 t)
{
	s64 p = (s64)m * t;

	return (s32)(((p >> 15) + 1) >> 1);
}

void ac_iqrx_coef(s32 theta, s32 ratio, unsigned int var, bool phase_only,
		  struct ac_iqrx_coef *k)
{
	s32 cs, sn;

	ac_iqrx_rot(theta, &cs, &sn);
	if (var == 3) {
		k->cos_term = (s32)ac_iqrx_round_div((s64)ratio * cs, AC_IQRX_ONE);
		k->sin_term = (s32)ac_iqrx_round_div((s64)ratio * sn, AC_IQRX_ONE);
	} else {
		k->cos_term = ac_iqrx_round_prod(ratio, cs);
		k->sin_term = ac_iqrx_round_prod(ratio, sn);
	}
	k->sin_in_6a0 = ac_iqrx_var_sin_first(var);
	if (k->sin_in_6a0) {
		k->r6a0 = (u16)k->sin_term & 0x3ff;
		k->r6a1 = phase_only ? 0 : (u16)k->cos_term & 0x3ff;
	} else {
		k->r6a0 = phase_only ? 0 : (u16)k->cos_term & 0x3ff;
		k->r6a1 = (u16)k->sin_term & 0x3ff;
	}
}

s32 ac_iqrx_slope(const s32 *theta, const int *tone_khz, int n)
{
	s64 sut = 0, su2 = 0;
	int i;

	for (i = 0; i < n; i++) {
		s64 u = tone_khz[i] / 500;	/* signed half-MHz */

		sut += u * theta[i];
		su2 += u * u;
	}
	if (!su2)
		return 0;
	return (s32)ac_iqrx_round_div(-AC_IQRX_FREQ_K * sut, su2 * 32768);
}

unsigned int ac_iqrx_freq_row(s32 slope, bool *reverse)
{
	s32 a = slope < 0 ? -slope : slope;

	*reverse = slope < 0;
	return a > AC_IQRX_FREQ_ROWS - 1 ? AC_IQRX_FREQ_ROWS - 1 : (unsigned int)a;
}

bool ac_iqrx_freq_table_ok(const s16 t[AC_IQRX_FREQ_ROWS][AC_IQRX_FREQ_TAPS])
{
	int i;

	for (i = 0; i < AC_IQRX_FREQ_TAPS; i++)
		if ((i == AC_IQRX_FREQ_TAPS / 2) != (t[0][i] != 0))
			return false;
	return true;
}
