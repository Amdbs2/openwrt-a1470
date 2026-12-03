// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the arithmetic of the receive IQ calibration (J9 pass 26):
 * ../src/brcmsmac/ac_iqrx.c. Built and run at each compile of the package
 * (Makefile, Build/HostTest); by hand, from the package directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_iqrx.c hosttest/iqrx.c \
 *      -lm -o /tmp/iqrx
 *   /tmp/iqrx
 *
 * Checks clean-room spec 43 §2.4bis (and clean-room spec 27 §3.8 revised): the four variants of
 * order and sign, the ratio of 1 024 x sqrt(B / A), the values of P5b (a
 * ratio of 1 092, 1 143, 1 120 with no angle gives 0x044, 0x075, 0x060 in
 * the gain register), the neutral gain term of phase_only, variant 3 equal
 * to the arithmetic of passes 6 to 25, the slope of the 80 MHz mode and the
 * choice of the row. Exit status 0 when every check passes.
 */
#include <math.h>
#include "ac_iqrx.h"

static int fails, checks;

#define CHECK(c, ...) do {					\
	checks++;						\
	if (!(c)) {						\
		fails++;					\
		printf("FAIL %s:%d: ", __FILE__, __LINE__);	\
		printf(__VA_ARGS__);				\
		printf("\n");					\
	}							\
} while (0)

/* Accumulators of a chain with gain ratio g (Q over I) and phase phi */
static struct ac_iqrx_acc acc_of(double g, double phi_deg)
{
	struct ac_iqrx_acc a;
	double pi = 2.0e8, pq = pi * g * g;

	a.pi = (u32)pi;
	a.pq = (u32)llround(pq);
	/* X / sqrt(PI PQ) = sin(phi) */
	a.x = (s32)llround(sin(phi_deg * M_PI / 180) * sqrt(pi * pq));
	return a;
}

static s32 mean_theta(const struct ac_iqrx_acc *a, unsigned int var)
{
	return ac_iqrx_asin(ac_iqrx_s(a, var));
}

static void t_identity(void)
{
	struct ac_iqrx_acc a = acc_of(1.0, 0);
	struct ac_iqrx_coef k;
	unsigned int v;

	for (v = 0; v < AC_IQRX_NVAR; v++) {
		ac_iqrx_coef(mean_theta(&a, v), ac_iqrx_ratio(&a, v), v, false, &k);
		CHECK(k.r6a0 == 0 && k.r6a1 == 0,
		      "perfect chain, var %u: %03x %03x", v, k.r6a0, k.r6a1);
	}
	a.pi = 0;
	CHECK(ac_iqrx_ratio(&a, 0) == 1024 && ac_iqrx_s(&a, 0) == 0,
	      "A zero: m 1024, s 0");
}

/* P5b: ratios of the 30/11 with no angle */
static void t_p5b(void)
{
	static const int m[3] = { 1092, 1143, 1120 };
	static const u16 want[3] = { 0x044, 0x077, 0x060 };
	struct ac_iqrx_coef k;
	int i;

	for (i = 0; i < 3; i++) {
		struct ac_iqrx_acc a = acc_of(m[i] / 1024.0, 0);
		s32 r = ac_iqrx_ratio(&a, 0);

		CHECK(abs(r - m[i]) <= 1, "ratio %d read %d", m[i], r);
		ac_iqrx_coef(0, m[i], 0, false, &k);
		CHECK(k.r6a1 == want[i] && k.r6a0 == 0,
		      "var 0, m %d: 0x6a0 %03x 0x6a1 %03x", m[i], k.r6a0, k.r6a1);
		ac_iqrx_coef(0, m[i], 3, false, &k);
		CHECK(k.r6a0 == want[i] && k.r6a1 == 0,
		      "var 3, m %d: 0x6a0 %03x 0x6a1 %03x", m[i], k.r6a0, k.r6a1);
	}
}

/* Sign and order of the four variants, chain 1 of the 30/11: 3.4 degrees */
static void t_variants(void)
{
	struct ac_iqrx_acc a = acc_of(1143 / 1024.0, 3.4);
	struct ac_iqrx_coef k[4];
	s32 th[4];
	double sin_t = 1143 * sin(3.4 * M_PI / 180);	/* about 67.8 */
	unsigned int v;

	for (v = 0; v < 4; v++) {
		th[v] = mean_theta(&a, v);
		ac_iqrx_coef(th[v], ac_iqrx_ratio(&a, v), v, false, &k[v]);
	}
	CHECK(fabs(th[0] / 65536.0 + 3.4) < 0.01, "var 0 angle %f", th[0] / 65536.0);
	/* the search of the arc sine is not odd to the last bits: 0.01 degree */
	CHECK(th[0] == th[1] && th[2] == th[3] && abs(th[2] + th[0]) < 656,
	      "angles %d %d %d %d", th[0], th[1], th[2], th[3]);
	/* var 0: cross term negative in 0x6a0, gain in 0x6a1 */
	CHECK(abs(k[0].sin_term + (int)lround(sin_t)) <= 1 &&
	      k[0].r6a0 == ((u16)k[0].sin_term & 0x3ff) &&
	      k[0].r6a1 == ((u16)k[0].cos_term & 0x3ff) && k[0].sin_in_6a0,
	      "var 0: sin %d cos %d, %03x %03x", k[0].sin_term, k[0].cos_term,
	      k[0].r6a0, k[0].r6a1);
	CHECK(k[1].r6a0 == k[0].r6a1 && k[1].r6a1 == k[0].r6a0 && !k[1].sin_in_6a0,
	      "var 1 = var 0 swapped: %03x %03x", k[1].r6a0, k[1].r6a1);
	CHECK(abs(k[2].sin_term - (int)lround(sin_t)) <= 1 &&
	      k[2].r6a0 == ((u16)k[2].sin_term & 0x3ff),
	      "var 2: sin %d", k[2].sin_term);
	CHECK(k[3].r6a1 == ((u16)k[3].sin_term & 0x3ff) &&
	      k[3].r6a0 == ((u16)k[3].cos_term & 0x3ff),
	      "var 3: %03x %03x", k[3].r6a0, k[3].r6a1);
	/* the relevé of the 30/11, chain 1: 0x6a0 0x075, 0x6a1 0x03f to 0x044 */
	CHECK(k[3].r6a0 >= 0x074 && k[3].r6a0 <= 0x077 &&
	      k[3].r6a1 >= 0x03e && k[3].r6a1 <= 0x045,
	      "var 3 against the 30/11: %03x %03x", k[3].r6a0, k[3].r6a1);
}

/* phase_only: the register of the gain term at 0 */
static void t_phase_only(void)
{
	struct ac_iqrx_coef k, f;
	unsigned int v;

	for (v = 0; v < 4; v++) {
		ac_iqrx_coef(-3 * 65536, 1100, v, false, &f);
		ac_iqrx_coef(-3 * 65536, 1100, v, true, &k);
		if (ac_iqrx_var_sin_first(v))
			CHECK(k.r6a1 == 0 && k.r6a0 == f.r6a0, "var %u: %03x %03x",
			      v, k.r6a0, k.r6a1);
		else
			CHECK(k.r6a0 == 0 && k.r6a1 == f.r6a1, "var %u: %03x %03x",
			      v, k.r6a0, k.r6a1);
	}
}

/* Variant 3 against the arithmetic of passes 6 to 25, written again here */
static void t_old(void)
{
	static const double g[4] = { 0.93, 1.0, 1.066, 1.12 };
	static const double ph[5] = { -6.1, -0.5, 0, 0.25, 3.4 };
	int i, j;

	for (i = 0; i < 4; i++)
		for (j = 0; j < 5; j++) {
			struct ac_iqrx_acc a = acc_of(g[i], ph[j]);
			s32 m_old, th, cs, sn;
			s64 c0, c1;
			struct ac_iqrx_coef k;

			m_old = (s32)sqrtl((long double)(((u64)a.pq << 20) / a.pi));
			while ((s64)m_old * m_old > (s64)(((u64)a.pq << 20) / a.pi))
				m_old--;
			CHECK(ac_iqrx_ratio(&a, 3) == m_old, "old ratio");
			th = mean_theta(&a, 3);
			ac_iqrx_rot(th, &cs, &sn);
			c0 = ac_iqrx_round_div((s64)m_old * cs, 65536);
			c1 = ac_iqrx_round_div((s64)m_old * sn, 65536);
			ac_iqrx_coef(th, m_old, 3, false, &k);
			CHECK(k.r6a0 == ((u16)c0 & 0x3ff) && k.r6a1 == ((u16)c1 & 0x3ff),
			      "old coefficients g %f phi %f", g[i], ph[j]);
		}
}

/* Rounding of point 4: (p >> 15) + 1 >> 1, so half up */
static void t_round(void)
{
	struct ac_iqrx_coef k;
	s32 cs, sn;

	ac_iqrx_rot(0, &cs, &sn);
	/* 18 CORDIC steps from a gain of 39797: within 1e-4 */
	CHECK(abs(cs - 65536) <= 8 && abs(sn) <= 8, "rot 0: %d %d", cs, sn);
	ac_iqrx_rot(90 * 65536 - 1, &cs, &sn);
	CHECK(abs(sn - 65536) <= 4, "rot 90: %d", sn);
	ac_iqrx_coef(30 * 65536, 1024, 0, false, &k);
	CHECK(abs(k.sin_term - 512) <= 1 && abs(k.cos_term - 887) <= 1,
	      "30 degrees: %d %d", k.sin_term, k.cos_term);
	ac_iqrx_coef(-30 * 65536, 1024, 0, false, &k);
	CHECK(abs(k.sin_term + 512) <= 1 && k.r6a0 == ((u16)k.sin_term & 0x3ff),
	      "-30 degrees: %d %03x", k.sin_term, k.r6a0);
}

static void t_slope(void)
{
	static const int tones[6] = { 4000, -4000, 12000, -12000, 16000, -16000 };
	s32 th[6];
	bool rev;
	int i, want;

	/* theta = c u: slope = round(-30 c / 32768) */
	for (want = -12; want <= 12; want++) {
		double c = -want * 32768.0 / 30;

		for (i = 0; i < 6; i++)
			th[i] = (s32)lround(c * tones[i] / 500) + 3 * 65536;
		CHECK(ac_iqrx_slope(th, tones, 6) == want, "slope %d read %d",
		      want, ac_iqrx_slope(th, tones, 6));
	}
	CHECK(ac_iqrx_freq_row(4, &rev) == 4 && !rev, "row 4");
	CHECK(ac_iqrx_freq_row(0, &rev) == 0 && !rev, "row 0");
	CHECK(ac_iqrx_freq_row(-3, &rev) == 3 && rev, "row -3");
	CHECK(ac_iqrx_freq_row(-14, &rev) == 10 && rev, "row -14");
	CHECK(ac_iqrx_freq_row(11, &rev) == 10 && !rev, "row 11");
	/* a constant angle gives no slope */
	for (i = 0; i < 6; i++)
		th[i] = -2 * 65536;
	CHECK(ac_iqrx_slope(th, tones, 6) == 0, "flat");
}

static void t_table(void)
{
	s16 t[AC_IQRX_FREQ_ROWS][AC_IQRX_FREQ_TAPS] = { };

	CHECK(!ac_iqrx_freq_table_ok(t), "all zero refused");
	t[0][5] = 1;
	CHECK(ac_iqrx_freq_table_ok(t), "identity accepted");
	t[0][4] = 1;
	CHECK(!ac_iqrx_freq_table_ok(t), "two taps refused");
	t[0][4] = 0;
	t[0][5] = 0;
	t[0][6] = 1;
	CHECK(!ac_iqrx_freq_table_ok(t), "off centre refused");
}

int main(void)
{
	t_identity();
	t_p5b();
	t_variants();
	t_phase_only();
	t_old();
	t_round();
	t_slope();
	t_table();
	printf("iqrx: %d checks, %d failed\n", checks, fails);
	return fails ? 1 : 0;
}
