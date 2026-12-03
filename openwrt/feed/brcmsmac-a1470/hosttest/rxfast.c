// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the plain part of J9 pass 28: ../src/brcmsmac/ac_rxfx.c.
 * Built and run at each compile of the package (Makefile, Build/HostTest);
 * by hand, from the package directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_rxfx.c hosttest/rxfast.c \
 *      -o /tmp/rxfast
 *   /tmp/rxfast
 *
 * 1. The window, case by case: in order, holes, a frame past the window,
 *    numbers across 4 095, release on time, BAR, stop, duplicates, late
 *    frames, frames before the start, sizes that do not divide 4 096.
 * 2. The window against a plain model written on absolute numbers (no
 *    modulo), with random traffic: losses, retransmissions out of order,
 *    copies, BARs, time passing; every answer and every release (frame and
 *    cause) equal; every frame given out or freed exactly once; never two
 *    frames of the same number out; numbers out always increasing.
 * 3. Packet numbers: header and seed layouts; the check (retransmissions
 *    released in order, subframes of an A-MSDU, a new key, a replay); the
 *    window and the check together: no refusal in normal traffic, a replay
 *    under a fresh sequence number refused.
 * 4. Power save: each kind of frame, then random frames against the rules
 *    of mac80211 written again here.
 * 5. J9 pass 30: I3, M1, M2.
 * 6. J9 pass 31: frames the core did not decrypt, the numbers of the driver
 *    and of mac80211 kept as one: a replay refused, a copy of a held frame
 *    delivered once, a forged high number refusing nothing, a peer without
 *    a key in the core as before; random traffic against both rules; the
 *    same traffic without the pass delivers copies twice.
 * Exit status 0 when every check passes.
 */
#include "ac_rxfx.h"

static int fails, checks;

#define CHECK(c, ...) do {					\
	checks++;						\
	if (!(c)) {						\
		fails++;					\
		if (fails < 40) {				\
			printf("FAIL %s:%d: ", __FILE__, __LINE__);	\
			printf(__VA_ARGS__);			\
			printf("\n");				\
		}						\
	}							\
} while (0)

static u32 rng = 0x2801u;

static u32 rnd(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 17;
	rng ^= rng << 5;
	return rng;
}

/* ---------------------------------------------------------------------- */
/* Frames and what comes out                                               */
/* ---------------------------------------------------------------------- */

#define NFR	400000

struct fr {
	u32 abs;		/* absolute number; sn = abs & 0xfff */
	int out;		/* times given out (not FREE) */
	int freed;		/* times freed */
};

static struct fr frs[NFR];
static int nfr;

#define NOUT	4096
struct outrec {
	int id;
	int why;
};
static struct outrec outs[NOUT];
static int nout;

static void out_cb(void *ctx, void *ent, enum brcms_ac_rxfx_rel why)
{
	int id = (int)(long)ent - 1;

	(void)ctx;
	if (nout < NOUT) {
		outs[nout].id = id;
		outs[nout].why = why;
	}
	nout++;
	if (why == AC_RXFX_REL_FREE)
		frs[id].freed++;
	else
		frs[id].out++;
}

static void *ent_of(int id)
{
	return (void *)(long)(id + 1);
}

static int new_fr(u32 abs)
{
	frs[nfr].abs = abs;
	frs[nfr].out = 0;
	frs[nfr].freed = 0;
	return nfr++;
}

struct win {
	struct brcms_ac_rxfx_win w;
	void *ent[AC_RXFX_WIN_MAX];
	u32 t[AC_RXFX_WIN_MAX];
	struct brcms_ac_rxfx_cnt c;
};

static void win_init(struct win *x, u16 ssn, u16 size)
{
	memset(&x->c, 0, sizeof(x->c));
	brcms_ac_rxfx_init(&x->w, ssn, size, x->ent, x->t);
}

static enum brcms_ac_rxfx_in put(struct win *x, int id, u32 now)
{
	return brcms_ac_rxfx_in(&x->w, frs[id].abs & 0xfff, ent_of(id), now,
				&x->c, out_cb, NULL);
}

/* ---------------------------------------------------------------------- */
/* 1. Cases                                                                */
/* ---------------------------------------------------------------------- */

static void test_cases(void)
{
	static struct win x;
	enum brcms_ac_rxfx_in r;
	int a, b, c, d, i, ids[300];
	unsigned int left;

	/* cap: powers of two at or above the size */
	CHECK(brcms_ac_rxfx_cap(1) == 1, "cap 1");
	CHECK(brcms_ac_rxfx_cap(48) == 64, "cap 48");
	CHECK(brcms_ac_rxfx_cap(64) == 64, "cap 64");
	CHECK(brcms_ac_rxfx_cap(65) == 128, "cap 65");
	CHECK(brcms_ac_rxfx_cap(256) == 256, "cap 256");
	CHECK(brcms_ac_rxfx_cap(1000) == 256, "cap 1000");
	CHECK(brcms_ac_rxfx_sn_less(4095, 0), "4095 < 0");
	CHECK(!brcms_ac_rxfx_sn_less(0, 4095), "0 not < 4095");
	CHECK(!brcms_ac_rxfx_sn_less(5, 5), "5 not < 5");

	/* in order: out at once, nothing held */
	nfr = 0;
	nout = 0;
	win_init(&x, 100, 64);
	for (i = 0; i < 10; i++) {
		a = new_fr(100 + i);
		r = put(&x, a, 0);
		CHECK(r == AC_RXFX_TAKEN && nout == i + 1 && outs[i].id == a &&
		      outs[i].why == AC_RXFX_REL_ORDER, "in order %d", i);
	}
	CHECK(x.w.n == 0 && x.w.head == 110, "in order: head %u n %u",
	      x.w.head, x.w.n);

	/* a hole: 111 and 112 held until 110 comes, then all three in order */
	nout = 0;
	b = new_fr(111);
	c = new_fr(112);
	CHECK(put(&x, b, 5) == AC_RXFX_TAKEN && put(&x, c, 6) == AC_RXFX_TAKEN &&
	      nout == 0 && x.w.n == 2, "hole: held");
	a = new_fr(110);
	put(&x, a, 7);
	CHECK(nout == 3 && outs[0].id == a && outs[1].id == b &&
	      outs[2].id == c && x.w.n == 0 && x.w.head == 113,
	      "hole filled: %d out", nout);

	/* duplicate of a held frame, late frame, copy of a frame given out */
	nout = 0;
	b = new_fr(115);
	put(&x, b, 10);
	d = new_fr(115);
	CHECK(put(&x, d, 11) == AC_RXFX_DUP && x.c.dup == 1, "dup held");
	d = new_fr(112);
	CHECK(put(&x, d, 11) == AC_RXFX_OLD && x.c.old == 1, "late");
	CHECK(nout == 0, "nothing out");

	/* on time: 115 held since 10; timeo 100 */
	left = brcms_ac_rxfx_timeout(&x.w, 109, 100, &x.c, out_cb, NULL);
	CHECK(left == 1 && nout == 0, "not yet");
	left = brcms_ac_rxfx_timeout(&x.w, 110, 100, &x.c, out_cb, NULL);
	CHECK(left == 0 && nout == 1 && outs[0].id == b &&
	      outs[0].why == AC_RXFX_REL_TIMEOUT && x.w.head == 116 &&
	      x.c.holes == 2, "on time: %d out, head %u, holes %u", nout,
	      x.w.head, x.c.holes);

	/* the late one of the hole comes after: dropped */
	d = new_fr(113);
	CHECK(put(&x, d, 200) == AC_RXFX_OLD, "late after the release");

	/* on time with two held: only the expired and what is before it */
	nout = 0;
	a = new_fr(118);
	b = new_fr(121);
	c = new_fr(122);
	put(&x, a, 300);
	put(&x, b, 350);
	put(&x, c, 351);
	left = brcms_ac_rxfx_timeout(&x.w, 400, 100, &x.c, out_cb, NULL);
	CHECK(left == 2 && nout == 1 && outs[0].id == a && x.w.head == 119,
	      "partly on time: left %u out %d head %u", left, nout, x.w.head);
	left = brcms_ac_rxfx_timeout(&x.w, 450, 100, &x.c, out_cb, NULL);
	CHECK(left == 0 && nout == 3 && outs[1].id == b && outs[2].id == c &&
	      x.w.head == 123, "rest on time");

	/* BAR: everything before its start goes, then the run */
	nout = 0;
	a = new_fr(125);
	b = new_fr(127);
	c = new_fr(128);
	put(&x, a, 500);
	put(&x, b, 500);
	put(&x, c, 500);
	brcms_ac_rxfx_bar(&x.w, 127, &x.c, out_cb, NULL);
	CHECK(nout == 3 && outs[0].id == a && outs[1].id == b &&
	      outs[2].id == c && outs[0].why == AC_RXFX_REL_BAR &&
	      x.w.head == 129 && x.w.n == 0, "BAR: %d out head %u", nout,
	      x.w.head);
	/* an old BAR changes nothing */
	brcms_ac_rxfx_bar(&x.w, 120, &x.c, out_cb, NULL);
	CHECK(x.w.head == 129 && nout == 3, "old BAR");
	/* a BAR far ahead with nothing held */
	brcms_ac_rxfx_bar(&x.w, 1000, &x.c, out_cb, NULL);
	CHECK(x.w.head == 1000, "BAR ahead: head %u", x.w.head);

	/* past the window: pushed out, holes passed over */
	nout = 0;
	win_init(&x, 0, 8);
	a = new_fr(2);
	b = new_fr(5);
	put(&x, a, 0);
	put(&x, b, 0);
	c = new_fr(10);	/* window 0..7 -> head must become 3 */
	put(&x, c, 0);
	CHECK(nout == 1 && outs[0].id == a && outs[0].why == AC_RXFX_REL_OVER &&
	      x.w.head == 3 && x.w.n == 2, "over: out %d head %u n %u", nout,
	      x.w.head, x.w.n);
	d = new_fr(13);	/* head must become 6: 5 pushed out */
	put(&x, d, 0);
	CHECK(nout == 2 && outs[1].id == b && x.w.head == 6, "over 2");

	/* across 4 095, size 48 (does not divide 4 096) */
	nout = 0;
	win_init(&x, 4080, 48);
	for (i = 0; i < 48; i++)
		ids[i] = new_fr(4080 + 47 - i);	/* backwards: 4127 .. 4080 */
	for (i = 0; i < 47; i++)
		CHECK(put(&x, ids[i], 0) == AC_RXFX_TAKEN, "wrap put %d", i);
	CHECK(nout == 0 && x.w.n == 47, "wrap held %u", x.w.n);
	put(&x, ids[47], 0);
	CHECK(nout == 48 && x.w.n == 0 && x.w.head == ((4080 + 48) & 0xfff),
	      "wrap out %d head %u", nout, x.w.head);
	for (i = 0; i < 48 && i < nout; i++)
		CHECK(outs[i].id == ids[47 - i], "wrap order %d", i);

	/* before the start: passed, until a number at or after the start */
	nout = 0;
	win_init(&x, 50, 16);
	a = new_fr(40);
	CHECK(put(&x, a, 0) == AC_RXFX_PASS && x.c.pass == 1, "pass");
	a = new_fr(52);
	put(&x, a, 0);
	b = new_fr(45);
	CHECK(put(&x, b, 0) == AC_RXFX_OLD, "late once started");

	/* size 1: every frame out at once */
	nout = 0;
	win_init(&x, 7, 1);
	for (i = 0; i < 5; i++) {
		a = new_fr(7 + 2 * i);
		put(&x, a, 0);
		CHECK(nout == i + 1 && x.w.n == 0, "size 1: %d", i);
	}

	/* stop: everything held is freed, nothing given out */
	nout = 0;
	win_init(&x, 0, 64);
	for (i = 1; i < 64; i += 3) {
		a = new_fr(i);
		put(&x, a, 0);
	}
	left = x.w.n;
	brcms_ac_rxfx_flush(&x.w, &x.c, out_cb, NULL);
	CHECK(x.w.n == 0 && x.c.rel[AC_RXFX_REL_FREE] == left &&
	      nout == (int)left, "flush %u", left);
	for (i = 0; i < nout; i++)
		CHECK(outs[i].why == AC_RXFX_REL_FREE, "flush why");
}

/* ---------------------------------------------------------------------- */
/* 2. Against a model on absolute numbers                                  */
/* ---------------------------------------------------------------------- */

#define MCAP	8192
struct model {
	u32 head;
	u32 size;
	bool started;
	int ent[MCAP];		/* by abs % MCAP, -1 none */
	u32 t[MCAP];
	int n;
};

static struct outrec mouts[NOUT];
static int nmout;

static void m_out(int id, int why)
{
	if (nmout < NOUT) {
		mouts[nmout].id = id;
		mouts[nmout].why = why;
	}
	nmout++;
}

static void m_init(struct model *m, u32 ssn, u32 size)
{
	int i;

	m->head = ssn;
	m->size = size;
	m->started = false;
	m->n = 0;
	for (i = 0; i < MCAP; i++)
		m->ent[i] = -1;
}

static void m_release_to(struct model *m, u32 to, int why)
{
	while (m->head < to) {
		int i = m->head % MCAP;

		if (m->ent[i] >= 0) {
			m_out(m->ent[i], why);
			m->ent[i] = -1;
			m->n--;
		}
		m->head++;
	}
}

static void m_run(struct model *m, int why)
{
	while (m->ent[m->head % MCAP] >= 0) {
		m_out(m->ent[m->head % MCAP], why);
		m->ent[m->head % MCAP] = -1;
		m->n--;
		m->head++;
	}
}

static int m_in(struct model *m, int id, u32 abs, u32 now)
{
	if (!m->started) {
		if (abs < m->head)
			return AC_RXFX_PASS;
		m->started = true;
	}
	if (abs < m->head)
		return AC_RXFX_OLD;
	if (abs >= m->head + m->size) {
		m_release_to(m, abs - m->size + 1, AC_RXFX_REL_OVER);
		m_run(m, AC_RXFX_REL_ORDER);
	}
	if (m->ent[abs % MCAP] >= 0)
		return AC_RXFX_DUP;
	if (abs == m->head) {
		m->head++;
		m_out(id, AC_RXFX_REL_ORDER);
		m_run(m, AC_RXFX_REL_ORDER);
		return AC_RXFX_TAKEN;
	}
	m->ent[abs % MCAP] = id;
	m->t[abs % MCAP] = now;
	m->n++;
	return AC_RXFX_TAKEN;
}

static void m_timeout(struct model *m, u32 now, u32 timeo)
{
	u32 a, last = 0;
	bool found = false;

	m_run(m, AC_RXFX_REL_ORDER);
	for (a = m->head + 1; a < m->head + m->size; a++)
		if (m->ent[a % MCAP] >= 0 && now - m->t[a % MCAP] >= timeo) {
			last = a;
			found = true;
		}
	if (found) {
		m_release_to(m, last, AC_RXFX_REL_TIMEOUT);
		m_run(m, AC_RXFX_REL_TIMEOUT);
	}
}

static void m_bar(struct model *m, u32 ssn)
{
	m_release_to(m, ssn, AC_RXFX_REL_BAR);
	m_run(m, AC_RXFX_REL_BAR);
}

static bool same_outs(void)
{
	int i;

	if (nout != nmout)
		return false;
	for (i = 0; i < nout && i < NOUT; i++)
		if (outs[i].id != mouts[i].id || outs[i].why != mouts[i].why)
			return false;
	return true;
}

static void test_model(void)
{
	static const u16 sizes[] = { 1, 2, 3, 7, 16, 32, 48, 64, 100, 255, 256 };
	static struct win x;
	static struct model m;
	unsigned int si, step, k;
	u32 now, sent, ssn, lastout, timeo = 20;
	int id, r, mr, bad = 0;
	bool have_last;

	for (si = 0; si < ARRAY_SIZE(sizes); si++) {
		u16 size = sizes[si];

		nfr = 0;
		ssn = 4000 + rnd() % 200;	/* crosses 4 095 early */
		win_init(&x, ssn & 0xfff, size);
		m_init(&m, ssn + 4096 * 4, size);	/* abs offset */
		sent = ssn;
		now = 0;
		have_last = false;
		lastout = 0;
		for (step = 0; step < 30000 && nfr < NFR - 8; step++) {
			u32 abs, kind = rnd() % 100;

			now += rnd() % 3;
			if (kind < 60) {			/* new frame */
				abs = sent++;
				if (rnd() % 10 == 0)		/* lost */
					continue;
			} else if (kind < 80) {			/* retransmission */
				u32 back = 1 + rnd() % (size + 8);

				abs = sent > back ? sent - back : sent;
			} else if (kind < 85) {			/* big jump */
				sent += rnd() % (2 * size + 2);
				abs = sent++;
			} else if (kind < 90) {			/* BAR */
				u32 b = sent - (rnd() % (size + 2));

				nout = nmout = 0;
				brcms_ac_rxfx_bar(&x.w, b & 0xfff, &x.c, out_cb,
						  NULL);
				m_bar(&m, b + 4096 * 4);
				goto compare;
			} else {				/* time */
				now += rnd() % 30;
				nout = nmout = 0;
				brcms_ac_rxfx_timeout(&x.w, now, timeo, &x.c,
						      out_cb, NULL);
				m_timeout(&m, now, timeo);
				goto compare;
			}
			id = new_fr(abs);
			nout = nmout = 0;
			r = put(&x, id, now);
			mr = m_in(&m, id, abs + 4096 * 4, now);
			CHECK(r == mr, "size %u step %u: answer %d, model %d (abs %u)",
			      size, step, r, mr, abs);
			if (r == AC_RXFX_PASS || r == AC_RXFX_OLD ||
			    r == AC_RXFX_DUP)
				frs[id].freed++;	/* the caller's part */
compare:
			if (!same_outs() && bad++ < 5)
				CHECK(0, "size %u step %u: releases differ (%d, model %d)",
				      size, step, nout, nmout);
			CHECK(x.w.n == m.n, "size %u step %u: held %u, model %d",
			      size, step, x.w.n, m.n);
			/* numbers out always increasing (absolute) */
			for (k = 0; k < (unsigned int)nout && k < NOUT; k++) {
				u32 a = frs[outs[k].id].abs;

				CHECK(!have_last || a > lastout,
				      "size %u: %u out after %u", size, a,
				      lastout);
				lastout = a;
				have_last = true;
			}
		}
		nout = nmout = 0;
		brcms_ac_rxfx_flush(&x.w, &x.c, out_cb, NULL);
		CHECK(x.w.n == 0, "flush");
		/* every frame given out or freed exactly once */
		for (k = 0; k < (unsigned int)nfr; k++)
			CHECK(frs[k].out + frs[k].freed == 1,
			      "size %u: frame %u (abs %u) out %d freed %d", size,
			      k, frs[k].abs, frs[k].out, frs[k].freed);
	}
}

/* ---------------------------------------------------------------------- */
/* 3. Packet numbers                                                       */
/* ---------------------------------------------------------------------- */

static void test_pn(void)
{
	static struct win x;
	u8 h[8] = { 0x11, 0x22, 0x00, 0x20, 0x33, 0x44, 0x55, 0x66 };
	u8 s[6] = { 0x66, 0x55, 0x44, 0x33, 0x22, 0x11 };
	struct brcms_ac_rxfx_pngrp g;
	static u64 pns[NFR];
	u64 last, pn[8];
	bool ok[8];
	unsigned int ref, step, k;
	int i, id, refused;
	u32 sent;

	CHECK(brcms_ac_rxfx_pn(h) == 0x665544332211ull, "header layout %llx",
	      (unsigned long long)brcms_ac_rxfx_pn(h));
	CHECK(brcms_ac_rxfx_pn_seq(s) == 0x665544332211ull, "seed layout");

	/* plain sequence, then a replay, then an equal number alone */
	last = 0;
	pn[0] = 1;
	pn[1] = 2;
	pn[2] = 5;
	ref = brcms_ac_rxfx_pn_check(&last, pn, 3, ok);
	CHECK(!ref && last == 5, "plain");
	pn[0] = 4;
	CHECK(brcms_ac_rxfx_pn_check(&last, pn, 1, ok) == 1 && last == 5,
	      "replay refused");
	pn[0] = 5;
	CHECK(brcms_ac_rxfx_pn_check(&last, pn, 1, ok) == 1, "equal refused");
	CHECK(brcms_ac_rxfx_pn_check(&last, pn, 0, ok) == 0, "none");

	/* an A-MSDU: the same number for every subframe after the first */
	for (k = 0; k < 6; k++)
		pn[k] = 9;
	ref = brcms_ac_rxfx_pn_check(&last, pn, 6, ok);
	CHECK(!ref && last == 9, "A-MSDU accepted");
	/* the same A-MSDU again: every subframe refused */
	ref = brcms_ac_rxfx_pn_check(&last, pn, 6, ok);
	CHECK(ref == 6, "A-MSDU replay: %u", ref);
	/* a subframe with another, higher number: judged as a first */
	pn[0] = 10;
	pn[1] = 10;
	pn[2] = 12;
	pn[3] = 10;
	ref = brcms_ac_rxfx_pn_check(&last, pn, 4, ok);
	CHECK(ok[0] && ok[1] && ok[2] && !ok[3] && ref == 1 && last == 12,
	      "mixed: %u", ref);
	/* step by step equals the check */
	last = 0;
	memset(&g, 0, sizeof(g));
	CHECK(brcms_ac_rxfx_pn_step(&last, 3, &g) &&
	      brcms_ac_rxfx_pn_step(&last, 3, &g) &&
	      !brcms_ac_rxfx_pn_step(&last, 2, &g), "steps");
	memset(&g, 0, sizeof(g));
	CHECK(!brcms_ac_rxfx_pn_step(&last, 3, &g), "new entry, same number");
	/* new key: state started again from its seed */
	last = 0;	/* seed of a new key */
	pn[0] = 1;
	CHECK(brcms_ac_rxfx_pn_check(&last, pn, 1, ok) == 0, "new key");
	/* a 48-bit number above 2^32 */
	last = 0xffffffffull;
	pn[0] = 0x100000000ull;
	CHECK(brcms_ac_rxfx_pn_check(&last, pn, 1, ok) == 0, "above 2^32");

	/*
	 * Window and check together: the sender numbers its frames with PNs
	 * that grow with the sequence numbers; retransmissions (same SN and
	 * PN) out of order; released frames checked in order: no refusal.
	 * Then replays of old frames with a fresh SN: all refused.
	 */
	nfr = 0;
	win_init(&x, 0, 64);
	last = 0;
	refused = 0;
	sent = 0;
	for (step = 0; step < 40000 && nfr < NFR - 4; step++) {
		u32 abs;

		if (rnd() % 4) {
			abs = sent++;
		} else {
			u32 back = 1 + rnd() % 70;

			abs = sent > back ? sent - back : 0;
		}
		id = new_fr(abs);
		pns[id] = 1000 + (u64)abs * 3;
		nout = 0;
		put(&x, id, step);
		for (i = 0; i < nout && i < NOUT; i++) {
			memset(&g, 0, sizeof(g));
			refused += !brcms_ac_rxfx_pn_step(&last,
							  pns[outs[i].id], &g);
		}
		if (step % 50 == 0) {
			nout = 0;
			brcms_ac_rxfx_timeout(&x.w, step, 10, &x.c, out_cb, NULL);
			for (i = 0; i < nout && i < NOUT; i++) {
				memset(&g, 0, sizeof(g));
				refused += !brcms_ac_rxfx_pn_step(&last,
								  pns[outs[i].id], &g);
			}
		}
	}
	CHECK(refused == 0, "normal traffic: %d refused", refused);
	refused = 0;
	for (k = 0; k < 200; k++) {
		u32 old = rnd() % (sent - 100);

		id = new_fr(sent++);		/* fresh SN, old PN */
		pns[id] = 1000 + (u64)old * 3;
		nout = 0;
		put(&x, id, step);
		for (i = 0; i < nout && i < NOUT; i++) {
			memset(&g, 0, sizeof(g));
			refused += !brcms_ac_rxfx_pn_step(&last,
							  pns[outs[i].id], &g);
		}
	}
	CHECK(refused == 200, "replays under a fresh SN: %d refused", refused);
}

/* ---------------------------------------------------------------------- */
/* 4. Power save                                                           */
/* ---------------------------------------------------------------------- */

#define FC(type, stype)	((u16)(((type) << 2) | ((stype) << 4)))
#define PM		0x1000
#define MF		0x0400

/* The rules of mac80211 (rx.c), written again for the comparison */
static unsigned int ps_ref(u16 fc, bool mcast, bool asleep)
{
	unsigned int type = (fc >> 2) & 3, st = (fc >> 4) & 0xf, r = 0;

	if (type == 1 && st == 0xa)
		return asleep ? AC_RXFX_PS_POLL : 0;
	if (type == 1 || type == 3)
		return 0;
	/* ieee80211_rx_h_uapsd_and_pspoll */
	if (asleep && !(fc & MF) && (fc & PM) && type == 2 && (st & 8))
		r |= AC_RXFX_PS_UAPSD;
	/* ieee80211_rx_h_sta_process */
	if (!(fc & MF) && !mcast) {
		if (asleep && !(fc & PM))
			r |= AC_RXFX_PS_WAKE;
		if (!asleep && (fc & PM))
			r |= AC_RXFX_PS_SLEEP;
	}
	return r;
}

static void test_ps(void)
{
	unsigned int i, a, n_sleep = 0, n_wake = 0;
	bool asleep;

	CHECK(brcms_ac_rxfx_ps(FC(2, 0) | PM, false, false) == AC_RXFX_PS_SLEEP,
	      "data PM: sleep");
	CHECK(brcms_ac_rxfx_ps(FC(2, 4) | PM, false, false) == AC_RXFX_PS_SLEEP,
	      "null PM: sleep");
	CHECK(brcms_ac_rxfx_ps(FC(2, 12) | PM, false, false) == AC_RXFX_PS_SLEEP,
	      "QoS null PM awake: sleep, no trigger");
	CHECK(brcms_ac_rxfx_ps(FC(2, 8), false, true) == AC_RXFX_PS_WAKE,
	      "QoS data asleep: wake");
	CHECK(brcms_ac_rxfx_ps(FC(2, 8) | PM, false, true) == AC_RXFX_PS_UAPSD,
	      "QoS data PM asleep: trigger");
	CHECK(brcms_ac_rxfx_ps(FC(2, 12) | PM, false, true) == AC_RXFX_PS_UAPSD,
	      "QoS null PM asleep: trigger");
	CHECK(brcms_ac_rxfx_ps(FC(2, 0) | PM, false, true) == 0,
	      "data PM asleep: nothing");
	CHECK(brcms_ac_rxfx_ps(FC(1, 0xa), false, true) == AC_RXFX_PS_POLL,
	      "PS-Poll asleep");
	CHECK(brcms_ac_rxfx_ps(FC(1, 0xa), false, false) == 0, "PS-Poll awake");
	CHECK(brcms_ac_rxfx_ps(FC(1, 8) | PM, false, false) == 0, "BAR");
	CHECK(brcms_ac_rxfx_ps(FC(2, 0) | PM | MF, false, false) == 0,
	      "more fragments");
	CHECK(brcms_ac_rxfx_ps(FC(2, 0) | PM, true, false) == 0, "group");
	CHECK(brcms_ac_rxfx_ps(FC(0, 0xd) | PM, false, false) == AC_RXFX_PS_SLEEP,
	      "action PM: sleep");
	CHECK(brcms_ac_rxfx_ps(FC(0, 0xd), false, true) == AC_RXFX_PS_WAKE,
	      "action: wake");
	CHECK(brcms_ac_rxfx_ps(FC(3, 1) | PM, false, false) == 0, "extension");

	/* random frames: the same answers; a state followed by the actions */
	asleep = false;
	for (i = 0; i < 200000; i++) {
		u16 fc = (u16)(rnd() & 0xfffc);
		bool mcast = rnd() % 8 == 0;
		unsigned int r = brcms_ac_rxfx_ps(fc, mcast, asleep);

		CHECK(r == ps_ref(fc, mcast, asleep), "frame %04x %d %d: %x, rules %x",
		      fc, mcast, asleep, r, ps_ref(fc, mcast, asleep));
		CHECK(!((r & AC_RXFX_PS_SLEEP) && (r & AC_RXFX_PS_WAKE)),
		      "both");
		CHECK(!(r & AC_RXFX_PS_SLEEP) || !asleep, "sleep twice");
		CHECK(!(r & AC_RXFX_PS_WAKE) || asleep, "wake twice");
		CHECK(!(r & (AC_RXFX_PS_POLL | AC_RXFX_PS_UAPSD)) || asleep,
		      "poll or trigger while awake");
		if (r & AC_RXFX_PS_SLEEP) {
			asleep = true;
			n_sleep++;
		}
		if (r & AC_RXFX_PS_WAKE) {
			asleep = false;
			n_wake++;
		}
	}
	a = n_sleep - n_wake;
	CHECK(a == (unsigned int)asleep, "transitions %u/%u", n_sleep, n_wake);
	CHECK(n_sleep > 1000, "random frames slept %u times", n_sleep);
}

/* ---------------------------------------------------------------------- */
/* 5. J9 pass 30: I3, M1, M2                                               */
/* ---------------------------------------------------------------------- */

/*
 * An entry of the window: nsub subframes (an A-MSDU split by the driver, or
 * one MPDU), all with the packet number pn; replay: a copy sent again.
 */
#define P30_N	20000
static u64 p30_pn[P30_N];
static unsigned int p30_nsub[P30_N];
static bool p30_replay[P30_N];

/*
 * What leaves the window, judged as ac_rxf_release does: one group per
 * entry, every subframe through brcms_ac_rxfx_pn_step. ok/bad: subframes
 * accepted and refused, of the copies and of the others.
 */
struct p30_res {
	unsigned int ok_new, bad_new, ok_replay, bad_replay;
};

static void p30_judge(u64 *last, struct p30_res *s)
{
	struct brcms_ac_rxfx_pngrp g;
	unsigned int i, k;
	int id;

	for (i = 0; i < (unsigned int)nout && i < NOUT; i++) {
		if (outs[i].why == AC_RXFX_REL_FREE)
			continue;
		id = outs[i].id;
		memset(&g, 0, sizeof(g));
		for (k = 0; k < p30_nsub[id]; k++) {
			bool ok = brcms_ac_rxfx_pn_step(last, p30_pn[id], &g);

			if (p30_replay[id]) {
				s->ok_replay += ok;
				s->bad_replay += !ok;
			} else {
				s->ok_new += ok;
				s->bad_new += !ok;
			}
		}
	}
	nout = 0;
}

/* packet numbers of the new entries sent, the last 64: what a copy reuses */
static u64 p30_hist[64];
static unsigned int p30_nhist;

static u64 p30_old(unsigned int back_max)
{
	unsigned int back = 1 + rnd() % back_max;

	if (back > p30_nhist)
		back = p30_nhist;
	if (back > 64)
		back = 64;
	return p30_hist[(p30_nhist - back) & 63];
}

static int p30_put(struct win *x, u32 sn, u64 pn, unsigned int nsub,
		   bool replay, u32 now)
{
	int id = new_fr(sn);

	if (!replay)
		p30_hist[p30_nhist++ & 63] = pn;
	p30_pn[id] = pn;
	p30_nsub[id] = nsub;
	p30_replay[id] = replay;
	put(x, id, now);
	return id;
}

static void test_p30(void)
{
	static struct win x;
	struct p30_res s;
	u64 last;
	unsigned int i, k, sent, holes;
	u32 now;
	int q;

	/*
	 * I3, the scenario: A-MSDU A (SN 10, PN 100, 3 subframes) released;
	 * B (SN 12, PN 102) held behind the hole of SN 11; A sent again under
	 * SN 11 fills the hole: every subframe of the copy refused, B whole.
	 */
	nfr = 0;
	nout = 0;
	win_init(&x, 10, 64);
	last = 99;
	memset(&s, 0, sizeof(s));
	p30_put(&x, 10, 100, 3, false, 0);
	p30_judge(&last, &s);
	p30_put(&x, 12, 102, 3, false, 1);
	p30_judge(&last, &s);
	CHECK(s.ok_new == 3 && x.w.n == 1, "I3: A released, B held (%u, %u)",
	      s.ok_new, x.w.n);
	p30_put(&x, 11, 100, 3, true, 2);
	p30_judge(&last, &s);
	CHECK(s.ok_replay == 0 && s.bad_replay == 3,
	      "I3 scenario: copy of A under the hole: %u subframes passed",
	      s.ok_replay);
	CHECK(s.ok_new == 6 && s.bad_new == 0 && last == 102,
	      "I3 scenario: B released whole (%u, %u)", s.ok_new, s.bad_new);

	/*
	 * I3, random traffic: A-MSDUs of 1 to 6 subframes, losses (holes
	 * released on time), and copies of A-MSDUs already handed over, sent
	 * under the number of a hole or a fresh one. No subframe of a copy
	 * passes, no subframe of a new one is refused.
	 */
	nfr = 0;
	nout = 0;
	win_init(&x, 0, 64);
	last = 0;
	memset(&s, 0, sizeof(s));
	sent = 0;
	holes = 0;
	now = 0;
	p30_nhist = 0;
	p30_put(&x, sent, 1000, 2, false, now);	/* something to copy */
	sent++;
	p30_judge(&last, &s);
	for (i = 0; i < 15000 && nfr < P30_N - 4; i++) {
		unsigned int r = rnd() % 16;

		now++;
		if (r < 2) {
			/*
			 * a hole: SN sent lost, the next one held behind it; then
			 * the copy of an A-MSDU handed over before, in the hole
			 */
			u32 hole = sent;
			u64 opn = p30_old(30);

			sent++;				/* skipped, comes later */
			p30_put(&x, sent, 1000 + (u64)sent * 2, 1 + rnd() % 6,
				false, now);
			sent++;
			p30_judge(&last, &s);
			p30_put(&x, hole, opn, 1 + rnd() % 6, true, now);
			p30_judge(&last, &s);
			holes++;
		} else if (r < 3) {
			/* a copy of an old one under a fresh number */
			u64 opn = p30_old(5);

			p30_put(&x, sent, opn, 1 + rnd() % 6, true, now);
			sent++;
			p30_judge(&last, &s);
		} else {
			p30_put(&x, sent, 1000 + (u64)sent * 2, 1 + rnd() % 6,
				false, now);
			sent++;
			p30_judge(&last, &s);
		}
		if (i % 64 == 0) {
			brcms_ac_rxfx_timeout(&x.w, now, 8, &x.c, out_cb, NULL);
			p30_judge(&last, &s);
		}
	}
	brcms_ac_rxfx_bar(&x.w, (u16)(sent + 1), &x.c, out_cb, NULL);
	p30_judge(&last, &s);
	CHECK(s.ok_replay == 0, "I3 random: %u subframes of copies passed (of %u)",
	      s.ok_replay, s.ok_replay + s.bad_replay);
	CHECK(s.bad_new == 0, "I3 random: %u subframes of new ones refused",
	      s.bad_new);
	CHECK(holes > 500 && s.bad_replay > 1000 && s.ok_new > 20000,
	      "I3 random: %u holes, %u refused, %u passed", holes, s.bad_replay,
	      s.ok_new);

	/* M1: fragments */
	last = 50;
	CHECK(brcms_ac_rxfx_frag(&last, 40, 0x0088, 0x1230) == AC_RXFX_FRAG_NONE &&
	      last == 50, "M1: not a fragment");
	CHECK(brcms_ac_rxfx_frag(&last, 60, 0x0488, 0x1230) == AC_RXFX_FRAG_FIRST &&
	      last == 60, "M1: first, above");
	CHECK(brcms_ac_rxfx_frag(&last, 61, 0x0488, 0x1231) == AC_RXFX_FRAG_LATER &&
	      last == 60, "M1: later, kept");
	CHECK(brcms_ac_rxfx_frag(&last, 62, 0x0088, 0x1232) == AC_RXFX_FRAG_LATER &&
	      last == 60, "M1: last fragment");
	CHECK(brcms_ac_rxfx_frag(&last, 60, 0x0488, 0x1240) == AC_RXFX_FRAG_REFUSED &&
	      last == 60, "M1: first, equal: refused");
	CHECK(brcms_ac_rxfx_frag(&last, 20, 0x0488, 0x1250) == AC_RXFX_FRAG_REFUSED &&
	      last == 60, "M1: first, below: refused");
	CHECK(brcms_ac_rxfx_frag(&last, 61, 0x0408, 0x0010) == AC_RXFX_FRAG_FIRST &&
	      last == 61, "M1: non-QoS first");
	/* fresh fragmented frames, then replays of their first fragments */
	{
		u64 pns[400];
		unsigned int bad = 0;

		last = 1000;
		for (i = 0; i < 400; i++) {
			unsigned int nf = 2 + i % 4;

			pns[i] = last + 1 + rnd() % 3;
			bad += brcms_ac_rxfx_frag(&last, pns[i], 0x0488,
						  (u16)(i << 4)) != AC_RXFX_FRAG_FIRST;
			for (k = 1; k < nf; k++)
				bad += brcms_ac_rxfx_frag(&last, pns[i] + k,
							  k + 1 < nf ? 0x0488 : 0x0088,
							  (u16)(i << 4 | k)) !=
				       AC_RXFX_FRAG_LATER;
			last += nf - 1;		/* fast frames after it */
		}
		CHECK(bad == 0, "M1: fresh fragments: %u wrong", bad);
		for (i = 0; i < 400; i++)
			bad += brcms_ac_rxfx_frag(&last, pns[rnd() % 400], 0x0488,
						  (u16)((4000 + i) << 4)) !=
			       AC_RXFX_FRAG_REFUSED;
		CHECK(bad == 0, "M1: replayed first fragments: %u passed", bad);
	}

	/* M2: every frame control, every length of the head */
	{
		unsigned int fc, len, bad = 0, qos = 0;

		for (fc = 0; fc < 0x10000; fc++) {
			bool isq = (fc & 0x0c) == 0x08 && (fc & 0x80);
			unsigned int off = (fc & 0x300) == 0x300 ? 30 : 24;

			for (len = 0; len <= 40; len++) {
				q = brcms_ac_rxfx_qos_off((u16)fc, len);
				if (q >= 0 && (unsigned int)q + 2 > len)
					bad++;	/* would read past the head */
				if (q != (isq && len >= off + 2 ? (int)off : -1))
					bad++;
				qos += q >= 0;
			}
		}
		CHECK(bad == 0 && qos > 0, "M2: %u wrong (%u readable)", bad, qos);
	}
}

/* ---------------------------------------------------------------------- */
/* 6. J9 pass 31: frames not decrypted by the core, two numbers kept as one */
/* ---------------------------------------------------------------------- */

/*
 * One pairwise key, one TID. The driver (ac_rxf.c, written again here on
 * the functions of ac_rxfx.c) and mac80211 (wpa.c: a frame it checks is
 * refused unless above its number, which then takes it; a forged frame
 * fails the MIC and moves nothing; a frame with PN_VALIDATED is not looked
 * at). Kinds of frames:
 */
enum p31_kind {
	P31_DEC,	/* authentic, decrypted by the core */
	P31_NODEC,	/* authentic, not decrypted by the core */
	P31_COPY_DEC,	/* copy of an earlier frame, decrypted by the core */
	P31_COPY_NODEC,	/* copy, key ID changed: the core does not decrypt */
	P31_FORGED,	/* not decrypted, any number, MIC wrong */
};

#define P31_N		40000
#define P31_BASE	0
static u8 p31_kind[P31_N];
static u64 p31_pn[P31_N];
static u8 p31_got[P31_N * 2 + 8];	/* deliveries by content (pn - base) */

struct p31_st {
	u64 last, mac;		/* driver's number, mac80211's */
	u64 last_max, mac_max;	/* never backwards */
	unsigned int refused_drv, refused_mac, mic, refused_fresh;
	unsigned int nd_judged, nd_refused, delivered, dup_deliveries;
	bool no_tell;		/* the bench run as pass 30 (see below) */
};

static void p31_deliver(struct p31_st *st, u64 pn)
{
	u64 i = pn - P31_BASE;

	if (i >= sizeof(p31_got))
		return;
	if (p31_got[i])
		st->dup_deliveries++;
	p31_got[i]++;
	st->delivered++;
}

/* mac80211 checking a frame itself; true when it hands it on */
static bool p31_mac(struct p31_st *st, int id)
{
	if (p31_kind[id] == P31_FORGED) {
		st->mic++;
		return false;
	}
	if (p31_pn[id] <= st->mac) {
		st->refused_mac++;
		return false;
	}
	st->mac = p31_pn[id];
	return true;
}

static void p31_mono(struct p31_st *st)
{
	CHECK(st->last >= st->last_max && st->mac >= st->mac_max,
	      "pass 31: a number went backwards (%llu %llu, %llu %llu)",
	      (unsigned long long)st->last, (unsigned long long)st->last_max,
	      (unsigned long long)st->mac, (unsigned long long)st->mac_max);
	st->last_max = st->last;
	st->mac_max = st->mac;
}

/*
 * A frame as ac_rxf.c handles it: in a window (released in order: judged as
 * ac_rxf_judge) or out of the windows (ac_rxf_pn_now, then mac80211).
 */
static void p31_frame(struct p31_st *st, int id, bool windowed)
{
	struct brcms_ac_rxfx_pngrp g = { false, 0 };
	u64 pn = p31_pn[id];
	bool fresh = p31_kind[id] == P31_DEC || p31_kind[id] == P31_NODEC;
	bool had = pn - P31_BASE < sizeof(p31_got) && p31_got[pn - P31_BASE];

	if (p31_kind[id] == P31_DEC || p31_kind[id] == P31_COPY_DEC) {
		/* authentic, decrypted by the core: the driver's own path */
		if (!st->no_tell)
			brcms_ac_rxfx_pn_sync(&st->last, st->mac);
		if (!brcms_ac_rxfx_pn_step(&st->last, pn, &g)) {
			st->refused_drv++;
			if (fresh && !had)
				st->refused_fresh++;
			p31_mono(st);
			return;
		}
		if (windowed) {
			/* fast path: PN_VALIDATED, mac80211 told */
			if (!st->no_tell && brcms_ac_rxfx_pn_tell(st->mac, pn))
				st->mac = pn;
			p31_deliver(st, pn);
		} else if (p31_mac(st, id)) {
			p31_deliver(st, pn);
		} else if (fresh && !had) {
			st->refused_fresh++;
		}
		p31_mono(st);
		return;
	}
	/* not decrypted by the core: ac_rxf_nodec, then mac80211 */
	st->nd_judged++;
	if (!st->no_tell && !brcms_ac_rxfx_nodec(&st->last, st->mac, pn)) {
		st->nd_refused++;
		st->refused_drv++;
		if (fresh && !had)
			st->refused_fresh++;
		p31_mono(st);
		return;
	}
	if (p31_mac(st, id))
		p31_deliver(st, pn);
	else if (fresh && !had)
		st->refused_fresh++;
	p31_mono(st);
}

static int p31_new(u32 sn, enum p31_kind kind, u64 pn)
{
	int id = new_fr(sn);

	p31_kind[id] = kind;
	p31_pn[id] = pn;
	return id;
}

static void p31_drain(struct p31_st *st)
{
	int i;

	for (i = 0; i < nout && i < NOUT; i++)
		if (outs[i].why != AC_RXFX_REL_FREE)
			p31_frame(st, outs[i].id, true);
	CHECK(nout <= NOUT, "pass 31: %d releases at once", nout);
	nout = 0;
}

static void p31_reset(struct p31_st *st, u64 start)
{
	memset(st, 0, sizeof(*st));
	st->last = st->mac = st->last_max = st->mac_max = start;
	memset(p31_got, 0, sizeof(p31_got));
	nfr = 0;
	nout = 0;
}

/* Random traffic; returns the state at the end (bench of section 6) */
static void p31_random(struct p31_st *st, bool no_tell, u32 seed)
{
	static struct win x;
	static u64 lost_pn[P31_N];
	unsigned int i, sent = 0, fresh_sent = 0, lost = 0;
	u64 next = P31_BASE + 2;
	u32 now = 0;

	p31_reset(st, P31_BASE + 1);
	st->no_tell = no_tell;
	rng = seed;
	win_init(&x, 0, 64);
	for (i = 0; i < 12000 && nfr < P31_N - 8; i++) {
		unsigned int r = rnd() % 32;
		bool windowed = (i / 500) % 4 != 3;	/* a quarter out of session */
		u64 old = next > P31_BASE + 40 ? next - 2 - 2 * (rnd() % 16) : P31_BASE;
		int id;

		now++;
		if (!windowed) {
			enum p31_kind k = r < 3 ? P31_COPY_NODEC : r < 5 ? P31_FORGED :
					  r < 7 ? P31_COPY_DEC : r < 10 ? P31_NODEC : P31_DEC;
			u64 pn = k == P31_FORGED ? (u64)1 << 44 | rnd() :
				 (k == P31_COPY_DEC || k == P31_COPY_NODEC) ? old : next;

			if (k == P31_DEC || k == P31_NODEC) {
				next += 2;
				fresh_sent++;
			}
			id = p31_new(sent++, k, pn);
			p31_frame(st, id, false);
			continue;
		}
		if (r < 4) {
			/*
			 * a hole: X withheld, Y held behind it, then a copy (of Y
			 * itself, held, or of an old frame), decrypted or not, in
			 * the hole; X comes late (dropped by the window: lost)
			 */
			u32 hole = sent;
			u64 ypn = next + 2;
			enum p31_kind ck = rnd() & 1 ? P31_COPY_NODEC : P31_COPY_DEC;

			next += 4;		/* X: ypn - 2, not sent in time */
			fresh_sent += 2;
			id = p31_new(hole + 1, rnd() % 4 ? P31_DEC : P31_NODEC, ypn);
			put(&x, id, now);
			p31_drain(st);
			sent += 2;
			id = p31_new(hole, ck, r < 2 ? ypn : old);
			put(&x, id, now);
			p31_drain(st);
			id = p31_new(hole, P31_DEC, ypn - 2);
			if (put(&x, id, now) != AC_RXFX_TAKEN)
				lost_pn[lost++] = ypn - 2;
			p31_drain(st);
		} else if (r < 6) {
			/* a forged frame, very high number, fresh place */
			id = p31_new(sent++, P31_FORGED, (u64)1 << 44 | rnd());
			put(&x, id, now);
			p31_drain(st);
		} else if (r < 8) {
			/* a copy, key ID changed, under a fresh number */
			id = p31_new(sent++, P31_COPY_NODEC, old);
			put(&x, id, now);
			p31_drain(st);
		} else {
			id = p31_new(sent++, r < 10 ? P31_NODEC : P31_DEC, next);
			next += 2;
			fresh_sent++;
			put(&x, id, now);
			p31_drain(st);
		}
		if (i % 64 == 0) {
			brcms_ac_rxfx_timeout(&x.w, now, 8, &x.c, out_cb, NULL);
			p31_drain(st);
		}
	}
	brcms_ac_rxfx_bar(&x.w, (u16)(sent + 1), &x.c, out_cb, NULL);
	p31_drain(st);
	/*
	 * every fresh frame delivered once, or lost late in the window (and
	 * then not delivered, unless a copy of it brought it in its place)
	 */
	{
		unsigned int k, got = 0, gone = 0;

		for (k = 0; k < sizeof(p31_got); k++)
			got += !!p31_got[k];
		for (k = 0; k < lost; k++)
			gone += !p31_got[lost_pn[k] - P31_BASE];
		CHECK(no_tell || got + gone == fresh_sent,
		      "pass 31 random: %u fresh delivered + %u lost, %u sent",
		      got, gone, fresh_sent);
		CHECK(no_tell || lost > 100, "pass 31 random: %u lost late", lost);
	}
}

static void test_p31(void)
{
	struct p31_st st;
	static struct win x;
	u8 b[6];
	unsigned int i;
	int id;

	/* layout: set_key_rx_seq takes what get_key_rx_seq gives */
	for (i = 0; i < 2000; i++) {
		u64 v = ((u64)rnd() << 32 | rnd()) & 0xffffffffffffull;

		brcms_ac_rxfx_seq_put(v, b);
		if (brcms_ac_rxfx_pn_seq(b) != v)
			break;
	}
	CHECK(i == 2000, "pass 31: sequence layout, %u", i);
	brcms_ac_rxfx_seq_put(0x0a0b0c0d0e0full, b);
	CHECK(b[0] == 0x0a && b[5] == 0x0f, "pass 31: PN5 first");

	/* the pieces */
	{
		u64 l = 50;

		CHECK(!brcms_ac_rxfx_pn_sync(&l, 40) && l == 50, "sync: below");
		CHECK(brcms_ac_rxfx_pn_sync(&l, 60) && l == 60, "sync: above");
		CHECK(!brcms_ac_rxfx_pn_tell(60, 60) && brcms_ac_rxfx_pn_tell(60, 61),
		      "tell: strictly above only");
		CHECK(!brcms_ac_rxfx_nodec(&l, 0, 60) && l == 60, "nodec: equal");
		CHECK(!brcms_ac_rxfx_nodec(&l, 0, 7) && l == 60, "nodec: below");
		CHECK(brcms_ac_rxfx_nodec(&l, 0, 61) && l == 60,
		      "nodec: above, the number not taken");
		CHECK(!brcms_ac_rxfx_nodec(&l, 80, 70) && l == 80,
		      "nodec: below mac80211's, synced");
		CHECK(brcms_ac_rxfx_nodec(&l, 80, (u64)1 << 47) && l == 80,
		      "nodec: forged number, not taken");
	}

	/*
	 * 1. The replayed frame (old number, bit 3 at 0) of a peer whose key
	 * is in the core: refused by the driver; and, the driver's judgment
	 * aside, by mac80211, whose number was told.
	 */
	p31_reset(&st, 99);
	win_init(&x, 10, 64);
	for (i = 0; i < 5; i++) {
		id = p31_new(10 + i, P31_DEC, 100 + i);
		put(&x, id, i);
		p31_drain(&st);
	}
	CHECK(st.delivered == 5 && st.mac == 104 && st.last == 104,
	      "pass 31: fast path told mac80211 (%llu)", (unsigned long long)st.mac);
	id = p31_new(15, P31_COPY_NODEC, 102);
	put(&x, id, 5);
	p31_drain(&st);
	CHECK(st.nd_refused == 1 && st.delivered == 5,
	      "pass 31: replay not decrypted refused by the driver");
	st.no_tell = true;	/* driver's judgment off: mac80211 alone */
	st.refused_mac = 0;
	CHECK(!p31_mac(&st, id) && st.refused_mac == 1,
	      "pass 31: replay refused by mac80211 too");
	st.no_tell = false;

	/*
	 * 2. A copy of a frame held in a window, not decrypted, in the hole
	 * before it: mac80211 takes the copy, the original must not pass the
	 * fast path after it (one delivery).
	 */
	p31_reset(&st, 99);
	win_init(&x, 10, 64);
	id = p31_new(10, P31_DEC, 100);
	put(&x, id, 0);
	id = p31_new(12, P31_DEC, 102);		/* held: 11 missing */
	put(&x, id, 0);
	p31_drain(&st);
	id = p31_new(11, P31_COPY_NODEC, 102);	/* copy of the held one */
	put(&x, id, 1);
	p31_drain(&st);
	CHECK(st.dup_deliveries == 0 && st.delivered == 2 &&
	      p31_got[102 - P31_BASE] == 1,
	      "pass 31: copy of a held frame: %u deliveries of it, %u twice",
	      p31_got[102 - P31_BASE], st.dup_deliveries);

	/* 3. A forged very high number, not decrypted: nothing legit refused */
	p31_reset(&st, 99);
	win_init(&x, 10, 64);
	id = p31_new(10, P31_FORGED, (u64)1 << 47);
	put(&x, id, 0);
	p31_drain(&st);
	id = p31_new(0, P31_FORGED, 0xffffffffffffull);	/* out of session */
	p31_frame(&st, id, false);
	{
		u32 wsn = 11;

		for (i = 0; i < 50; i++) {
			if (i % 3) {
				id = p31_new(wsn++, i % 5 ? P31_DEC : P31_NODEC,
					     100 + i);
				put(&x, id, 1);
			} else {
				id = p31_new(0, i % 5 ? P31_DEC : P31_NODEC,
					     100 + i);
				p31_frame(&st, id, false);
			}
			p31_drain(&st);
		}
	}
	CHECK(st.mic == 2 && st.delivered == 50 && st.refused_drv == 0 &&
	      st.refused_mac == 0 && st.last == 149,
	      "pass 31: after forged numbers, %u of 50 delivered, %u refused",
	      st.delivered, st.refused_drv + st.refused_mac);

	/*
	 * 4. A peer without a key in the core: no judgment of the driver, no
	 * number of its own (ac_rxf_peer_slot finds none); mac80211 alone,
	 * as before.
	 */
	p31_reset(&st, 99);
	for (i = 0; i < 20; i++) {
		id = p31_new(i, i % 4 == 3 ? P31_COPY_NODEC : P31_NODEC,
			     i % 4 == 3 ? 100 : 100 + i);
		if (p31_mac(&st, id))
			p31_deliver(&st, p31_pn[id]);
	}
	CHECK(st.nd_judged == 0 && st.last == 99 && st.delivered == 15 &&
	      st.refused_mac == 5, "pass 31: peer without a key: %u %u",
	      st.delivered, st.refused_mac);

	/* 5. Random traffic, several seeds */
	for (i = 0; i < 4; i++) {
		p31_random(&st, false, 0x3100u + i);
		CHECK(st.dup_deliveries == 0,
		      "pass 31 random %u: %u contents delivered twice", i,
		      st.dup_deliveries);
		CHECK(st.refused_fresh == 0,
		      "pass 31 random %u: %u fresh frames refused", i,
		      st.refused_fresh);
		CHECK(st.mic > 500 && st.nd_refused > 500 && st.delivered > 4000,
		      "pass 31 random %u: forged %u, refused %u, delivered %u", i,
		      st.mic, st.nd_refused, st.delivered);
	}
	/*
	 * 6. The bench can fail: the same traffic as pass 30 left it (no sync,
	 * no tell, no judgment of the driver) delivers copies twice.
	 */
	p31_random(&st, true, 0x3100u);
	CHECK(st.dup_deliveries > 0,
	      "pass 31: without the pass, %u contents twice (expected some)",
	      st.dup_deliveries);
	printf("rxfast pass 31: as pass 30, %u contents delivered twice\n",
	       st.dup_deliveries);
}

int main(void)
{
	test_cases();
	test_model();
	test_pn();
	test_ps();
	test_p30();
	test_p31();
	printf("rxfast: %d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
