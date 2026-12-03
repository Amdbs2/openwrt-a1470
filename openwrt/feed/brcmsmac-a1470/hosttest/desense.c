// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the adaptive desense and of the levels of the detector of an
 * adjacent interferer (J9 pass 25): ../src/brcmsmac/ac_dsnx.c. Built and run
 * at each compile of the package (Makefile, Build/HostTest); by hand, from
 * the package directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_dsnx.c hosttest/desense.c \
 *      -o /tmp/desense
 *   /tmp/desense
 *
 * Checks the derived quantities of clean-room spec 42 §3.6, the indicator and the
 * search of §3.5 (waits, steps of 4, bisection, descent waits, caps of 48
 * and of the RSSI), the task of §3.3 with the levels of 42b §3 (assertions
 * 1 to 5 of 42b, played on the record), and the five channel records.
 * Exit status 0 when every check passes.
 */
#include "ac_dsnx.h"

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

static void t_derive(void)
{
	struct ac_dsnx_derived d;

	ac_dsnx_derive(0, &d);
	CHECK(d.mf == 0x4e51 && d.r == 0 && d.ig_target == 69 &&
	      d.crs_lo == 0x36 && d.crs_hi == 0x36, "D 0: mf %04x r %u", d.mf, d.r);
	ac_dsnx_derive(1, &d);
	CHECK(d.mf == 0x5f62 && d.d == 0 && d.r == 0 && d.ig_target == 69,
	      "D 1: mf %04x d %u", d.mf, d.d);
	ac_dsnx_derive(7, &d);
	CHECK(d.r == 6 && d.u == 0 && d.ig_target == 63 && d.crs_lo == 0x36,
	      "D 7: r %u u %u", d.r, d.u);
	ac_dsnx_derive(13, &d);
	CHECK(d.r == 12 && d.u == 0 && d.v == 0 && d.ig_target == 57,
	      "D 13: r %u u %u v %u", d.r, d.u, d.v);
	ac_dsnx_derive(17, &d);		/* d 16: u 4, 11 x 4 / 4 = 11 */
	CHECK(d.r == 12 && d.u == 4 && d.crs_lo == 0x36 + 11 && d.crs_hi == 0x36,
	      "D 17: u %u lo %02x", d.u, d.crs_lo);
	ac_dsnx_derive(23, &d);		/* d 22: u 10 -> 27, v 1 -> 2 */
	CHECK(d.u == 10 && d.v == 1 && d.crs_lo == 0x36 + 27 &&
	      d.crs_hi == 0x36 + 2, "D 23: u %u v %u lo %02x hi %02x", d.u, d.v,
	      d.crs_lo, d.crs_hi);
	ac_dsnx_derive(48, &d);		/* d 47: u 35 -> 30, v 26 */
	CHECK(d.r == 12 && d.u == 30 && d.v == 26 && d.crs_lo == 0x36 + 82 &&
	      d.crs_hi == 0x36 + 71, "D 48: u %u v %u lo %02x hi %02x", d.u,
	      d.v, d.crs_lo, d.crs_hi);
}

static void t_indicator(void)
{
	struct ac_dsnx_srch s = { .hist = { 100, 700, 300, 900 } };

	CHECK(ac_dsnx_indicator(&s) == 800, "two largest %u", ac_dsnx_indicator(&s));
	s.hist[0] = 900;
	CHECK(ac_dsnx_indicator(&s) == 900, "equal largest %u", ac_dsnx_indicator(&s));
	memset(&s, 0, sizeof(s));
	CHECK(ac_dsnx_indicator(&s) == 0, "empty");
}

/* Runs n seconds of a constant sample; returns the number of changes */
static int run(struct ac_dsnx_srch *s, unsigned int n, u32 sample, int cap,
	       unsigned int *maxv)
{
	struct ac_dsnx_step o;
	int changes = 0;

	while (n--) {
		u8 before = s->val, wait = s->wait;
		bool ch = ac_dsnx_desense_step(s, sample, cap, &o);

		if (ch)
			changes++;
		CHECK(ch == (o.after != o.before), "change flag");
		CHECK(!wait || (o.waited && !ch), "a wait changes nothing");
		CHECK(!ch || s->wait == 1, "wait 1 after a change");
		CHECK(s->val <= AC_DSNX_OFDM_MAX, "above 48: %u", s->val);
		CHECK(cap < 0 || s->val <= cap || s->val == before,
		      "above the cap %d: %u", cap, s->val);
		if (maxv && s->val > *maxv)
			*maxv = s->val;
	}
	return changes;
}

static void t_search(void)
{
	struct ac_dsnx_card c;
	struct ac_dsnx_step o;
	unsigned int mx = 0, i;
	bool ch;

	ac_dsnx_card_clear(&c, ac_dsnx_key(44, 2));
	/* §3.4: 2 s of wait at the creation */
	ch = ac_dsnx_desense_step(&c.ofdm, 5000, -1, &o);
	CHECK(!ch && o.waited, "wait 1");
	ch = ac_dsnx_desense_step(&c.ofdm, 5000, -1, &o);
	CHECK(!ch && o.waited, "wait 2");
	/* first sample: 5000, 0, 0, 0 -> 2500 above 600: step of 4 */
	ch = ac_dsnx_desense_step(&c.ofdm, 5000, -1, &o);
	CHECK(ch && c.ofdm.val == 4 && c.ofdm.lo == 0 && o.indicator == 2500,
	      "first step %u (ind %u)", c.ofdm.val, o.indicator);
	for (i = 0; i < AC_DSNX_HIST; i++)
		CHECK(c.ofdm.hist[i] == AC_DSNX_OFDM_LO, "history refilled");

	/* quiet record: the indicator at 600 finishes (step 3) */
	ac_dsnx_card_clear(&c, 1);
	c.ofdm.wait = 0;
	for (i = 0; i < 8; i++) {
		ac_dsnx_desense_step(&c.ofdm, 600, -1, &o);
		CHECK(o.finished && !c.ofdm.val, "600 is not above");
	}
	ac_dsnx_desense_step(&c.ofdm, 1201, -1, &o);	/* 1201 + 600, / 2 = 900 */
	CHECK(c.ofdm.val == 4, "above 600: %u", c.ofdm.val);

	/* sustained interference: up to 48, never above */
	ac_dsnx_card_clear(&c, 1);
	run(&c.ofdm, 200, 100000, -1, &mx);
	CHECK(c.ofdm.val == 48 && mx == 48, "sustained: %u (max %u)", c.ofdm.val, mx);
	/* then quiet: down to 0 */
	run(&c.ofdm, 600, 0, -1, NULL);
	CHECK(c.ofdm.val == 0, "quiet: back to %u", c.ofdm.val);

	/* cap of the RSSI: weakest peer at -65 dBm -> 20 */
	ac_dsnx_card_clear(&c, 1);
	mx = 0;
	run(&c.ofdm, 200, 100000, -65 + AC_DSNX_RSSI_MARGIN, &mx);
	CHECK(c.ofdm.val == 20 && mx == 20, "cap 20: %u (max %u)", c.ofdm.val, mx);
	/* the peer gets weaker: the value follows the cap down */
	ch = false;
	for (i = 0; i < 4 && !ch; i++)
		ch = ac_dsnx_desense_step(&c.ofdm, 100000, 5, &o);
	CHECK(ch && c.ofdm.val == 5 && o.capped, "cap 5: %u", c.ofdm.val);
	/* cap below 0 given as 0 by the caller: back to 0 */
	ch = false;
	for (i = 0; i < 4 && !ch; i++)
		ch = ac_dsnx_desense_step(&c.ofdm, 100000, 0, &o);
	CHECK(ch && c.ofdm.val == 0, "cap 0: %u", c.ofdm.val);

	/* descent waits: 4 s under the low threshold, 8 between, 12 at lo + 1 */
	ac_dsnx_srch_clear(&c.ofdm);
	c.ofdm.val = 10;
	c.ofdm.lo = 2;
	for (i = 0; i < AC_DSNX_HIST; i++)
		c.ofdm.hist[i] = 0;
	for (i = 1; i <= 3; i++) {
		ch = ac_dsnx_desense_step(&c.ofdm, 0, -1, &o);
		CHECK(!ch && o.descent_wait && o.need == 4, "wait %u of 4", i);
	}
	ch = ac_dsnx_desense_step(&c.ofdm, 0, -1, &o);
	CHECK(ch && c.ofdm.val == 6 && c.ofdm.hi == 10, "bisection down: %u", c.ofdm.val);
	ac_dsnx_srch_clear(&c.ofdm);
	c.ofdm.val = 10;
	c.ofdm.lo = 2;
	for (i = 0; i < AC_DSNX_HIST; i++)
		c.ofdm.hist[i] = 400;
	for (i = 1; i <= 7; i++) {
		ch = ac_dsnx_desense_step(&c.ofdm, 400, -1, &o);
		CHECK(!ch && o.need == 8, "wait %u of 8", i);
	}
	ch = ac_dsnx_desense_step(&c.ofdm, 400, -1, &o);
	CHECK(ch && c.ofdm.val == 6, "after 8 s: %u", c.ofdm.val);
	ac_dsnx_srch_clear(&c.ofdm);
	c.ofdm.val = 10;
	c.ofdm.lo = 9;
	for (i = 1; i <= 11; i++) {
		ch = ac_dsnx_desense_step(&c.ofdm, 0, -1, &o);
		CHECK(!ch && o.need == 12, "wait %u of 12", i);
	}
	ch = ac_dsnx_desense_step(&c.ofdm, 0, -1, &o);
	CHECK(ch && c.ofdm.val == 9, "at lo + 1, after 12 s: %u", c.ofdm.val);
	/* bounds above: lo not below, steps of 4 down, never under 0 */
	ac_dsnx_srch_clear(&c.ofdm);
	c.ofdm.val = 3;
	c.ofdm.lo = 3;
	for (i = 0; i < 4; i++)
		ch = ac_dsnx_desense_step(&c.ofdm, 0, -1, &o);
	CHECK(ch && c.ofdm.val == 0, "3 - 4 gives 0: %u", c.ofdm.val);
	/* bisection up: hi above the value */
	ac_dsnx_srch_clear(&c.ofdm);
	c.ofdm.val = 6;
	c.ofdm.hi = 10;
	ch = ac_dsnx_desense_step(&c.ofdm, 100000, -1, &o);
	CHECK(ch && c.ofdm.val == 8 && c.ofdm.lo == 6, "bisection up: %u", c.ofdm.val);
	c.ofdm.wait = 0;
	c.ofdm.hi = 9;
	ch = ac_dsnx_desense_step(&c.ofdm, 100000, -1, &o);
	CHECK(ch && c.ofdm.val == 9, "at least + 1: %u", c.ofdm.val);
	/* a second above starts the descent count again */
	ac_dsnx_srch_clear(&c.ofdm);
	c.ofdm.val = 10;
	c.ofdm.hi = 40;
	for (i = 0; i < 3; i++)
		ac_dsnx_desense_step(&c.ofdm, 0, -1, &o);
	CHECK(c.ofdm.down == 3, "count %u", c.ofdm.down);
	for (i = 0; i < AC_DSNX_HIST; i++)
		c.ofdm.hist[i] = 2000;
	ac_dsnx_desense_step(&c.ofdm, 2000, -1, &o);
	CHECK(c.ofdm.down == 0 && c.ofdm.val == 25, "count reset, up %u", c.ofdm.val);
}

static void in0(struct ac_dsnx_mitig_in *in, bool b5, u8 wk)
{
	memset(in, 0, sizeof(*in));
	in->det = in->cmp = true;
	in->band5 = b5;
	in->wk = wk;
}

/* Runs the task until it decides (waits passed); returns the seconds */
static int decide(struct ac_dsnx_card *c, const struct ac_dsnx_mitig_in *in,
		  struct ac_dsnx_mitig_out *o)
{
	int n = 1;

	while (!ac_dsnx_mitig_due(c))
		n++;
	ac_dsnx_mitig_decide(c, in, o);
	return n;
}

static void t_mitig(void)
{
	struct ac_dsnx_card c;
	struct ac_dsnx_mitig_in in;
	struct ac_dsnx_mitig_out o;
	int b, n, i;

	for (b = 0; b < 2; b++) {
		const u16 e1 = b ? 1000 : 4000, e2 = b ? 6000 : 8000;
		const u16 e3 = b ? 10000 : 11000;

		ac_dsnx_card_clear(&c, 1);
		in0(&in, b, 2);
		/* 42b A1: after the waits, level 1 and its energy threshold */
		n = decide(&c, &in, &o);
		CHECK(n == 3 && c.cur == 1 && c.app == 0 && o.cur_chg &&
		      o.energy == e1, "band %d: first level %u after %d s, energy %u",
		      b, c.cur, n, o.energy);
		/* quiet: nothing more */
		n = decide(&c, &in, &o);
		CHECK(!o.cur_chg && !o.app_chg && c.cur == 1, "quiet");
		/* 42b A2, A3: seen by the detector, levels 2 then 3 */
		in.t2 = 300;
		in.p2 = 100;
		decide(&c, &in, &o);
		CHECK(o.det_seen && c.cur == 2 && c.app == 1 && o.energy == e2 &&
		      c.lim1 == 0 && c.lim2 == 2, "band %d: level 2, applied 1: %u %u lim %u %u",
		      b, c.cur, c.app, c.lim1, c.lim2);
		decide(&c, &in, &o);
		CHECK(c.cur == 3 && c.app == 2 && o.energy == e3 && c.lim1 == 1 &&
		      c.lim2 == 2, "band %d: level 3: lim %u %u", b, c.lim1, c.lim2);
		decide(&c, &in, &o);
		CHECK(c.cur == 3 && c.app == 3 && !o.cur_chg && o.app_chg &&
		      c.lim1 == 2 && c.lim2 == 2, "band %d: applied 3: lim %u %u",
		      b, c.lim1, c.lim2);
		CHECK(c.hold == AC_DSNX_HOLD, "hold restarted while seen");
		/* gone: 8 s of hold, then a step down at a time; 42b A4 */
		in.t2 = in.p2 = 0;
		for (i = 0; i < 60 && (c.cur != 1 || c.app); i++) {
			decide(&c, &in, &o);
			CHECK(c.lim1 <= 2 && c.lim2 <= 2, "limit above 2");
			CHECK(c.app <= c.cur || (c.cur == 1 && !c.app), "app above cur");
		}
		CHECK(c.cur == 1 && c.app == 0 && !c.lim1 && !c.lim2,
		      "band %d: back to 1, applied 0, limits %u %u", b, c.lim1, c.lim2);
	}

	/* the detector: second pair first when its total reaches 200 */
	ac_dsnx_card_clear(&c, 1);
	in0(&in, 1, 0);
	in.cmp = false;
	decide(&c, &in, &o);			/* level 1 */
	in.t2 = 199;
	in.t1 = 300;
	in.p1 = 76;
	decide(&c, &in, &o);
	CHECK(o.det_seen, "first pair when the second is under 200");
	in.t2 = 200;
	in.p2 = 50;				/* 4 x 50 = 200: not above */
	decide(&c, &in, &o);
	CHECK(!o.det_seen, "a quarter exactly is not above; the first pair not judged");
	in.t2 = 200;
	in.p2 = 0;
	in.t1 = in.p1 = 0;
	decide(&c, &in, &o);
	CHECK(!o.det_seen, "a null part");
	in.det = false;
	in.t2 = 1000;
	in.p2 = 1000;
	decide(&c, &in, &o);
	CHECK(!o.det_seen, "bit 1 off");

	/* 42b A5: 80 MHz, level 1, 0x529 at 120 (30 after >> 2), 0x523 16 */
	ac_dsnx_card_clear(&c, 1);
	in0(&in, 1, 2);
	in.det = false;
	decide(&c, &in, &o);
	CHECK(c.cur == 1, "level 1");
	in.wb0 = 120;
	in.nb = 16 | 0x80;			/* bit 7 not part of the count */
	decide(&c, &in, &o);
	CHECK(o.cmp_seen && o.wb0 == 30 && o.nb == 4 && c.cur == 2,
	      "A5: equality on both sides (wb %u nb %u)", o.wb0, o.nb);
	/* level 2: selector 1, threshold 25 (5 GHz), on 0x528 */
	in.wb0 = 127;
	in.nb = 0;
	in.wb1 = 24 << 2;
	in.wb2 = 0;
	decide(&c, &in, &o);
	CHECK(!o.cmp_seen, "selector 1: 0x529 not looked at, 0x528 at 24");
	in.wb1 = 25 << 2;
	decide(&c, &in, &o);
	CHECK(o.cmp_seen && c.cur == 3, "selector 1: 0x528 at 25");
	/* level 3: selector 2, threshold 15, on 0x527 */
	in.wb1 = 127;
	in.wb2 = 14 << 2;
	decide(&c, &in, &o);
	CHECK(!o.cmp_seen, "selector 2: 0x527 at 14");
	in.wb2 = 15 << 2;
	decide(&c, &in, &o);
	CHECK(o.cmp_seen, "selector 2: 0x527 at 15");
	/* narrow band loud: not seen */
	in.nb = 5 << 2;
	decide(&c, &in, &o);
	CHECK(!o.cmp_seen, "narrow band above 4");
	/* 20 MHz: no reduction */
	in0(&in, 1, 0);
	ac_dsnx_card_clear(&c, 1);
	in.det = false;
	decide(&c, &in, &o);
	in.wb2 = 1;
	decide(&c, &in, &o);
	CHECK(o.cmp_seen && o.wb2 == 1, "selector 0: 0x527 not null, 20 MHz");
	/* 2.4 GHz level 2: threshold 22 */
	in0(&in, 0, 0);
	ac_dsnx_card_clear(&c, 1);
	in.det = false;
	decide(&c, &in, &o);
	in.wb2 = 1;
	decide(&c, &in, &o);			/* level 2 */
	in.wb2 = 0;
	in.wb1 = 21;
	decide(&c, &in, &o);
	CHECK(!o.cmp_seen && c.cur == 2, "2.4 GHz selector 1 at 21");
	in.wb1 = 22;
	decide(&c, &in, &o);
	CHECK(o.cmp_seen && o.energy == 11000, "2.4 GHz selector 1 at 22");
}

static void t_cards(void)
{
	static struct ac_dsnx t;
	struct ac_dsnx_card *c, *k[6];
	int i;

	ac_dsnx_reset(&t);
	CHECK(!ac_dsnx_card_get(&t, ac_dsnx_key(36, 2), false), "none yet");
	for (i = 0; i < 5; i++)
		k[i] = ac_dsnx_card_get(&t, ac_dsnx_key(36 + 4 * i, 2), true);
	CHECK(!t.recycled, "five fit");
	k[0]->ofdm.val = 12;
	c = ac_dsnx_card_get(&t, ac_dsnx_key(36, 2), true);	/* refreshed */
	CHECK(c == k[0] && c->ofdm.val == 12, "found again");
	k[5] = ac_dsnx_card_get(&t, ac_dsnx_key(149, 2), true);
	CHECK(t.recycled == 1 && k[5] == k[1], "the oldest one recycled");
	CHECK(k[5]->ofdm.wait == AC_DSNX_WAIT && !k[5]->ofdm.val, "recycled empty");
	CHECK(ac_dsnx_card_get(&t, ac_dsnx_key(36, 2), false) == k[0], "36 kept");
	CHECK(!ac_dsnx_card_get(&t, ac_dsnx_key(40, 2), false), "40 gone");
	CHECK(ac_dsnx_key(36, 0) != ac_dsnx_key(36, 2), "width in the key");
}

int main(void)
{
	t_derive();
	t_indicator();
	t_search();
	t_mitig();
	t_cards();
	printf("desense: %d checks, %d failed\n", checks, fails);
	return fails ? 1 : 0;
}
