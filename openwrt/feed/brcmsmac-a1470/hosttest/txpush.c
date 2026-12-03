// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the plain part of J9 pass 16: ../src/brcmsmac/ac_txpushx.c.
 * Built and run at each compile of the package (Makefile, Build/HostTest);
 * by hand, from the package directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_txpushx.c hosttest/txpush.c \
 *      -o /tmp/txpush
 *   /tmp/txpush
 *
 * Main check: with the default depth, the thresholds on a ring of 256 are
 * those of the ring of 64 of passes 1 to 15 (frame refused when the ring
 * is full, frame on two descriptors sent whole when one is left, queue
 * stopped with fewer than 2 free, woken with 8 free), for every count of
 * descriptors in use. Then the depth clamps, the airtime, the bins and the
 * causes of the close of an aggregate. Exit status 0 when every check
 * passes.
 */
#include "ac_txpushx.h"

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

/* The ring of passes 1 to 15: 64 descriptors, in and out indices */
#define OLD_N	64

static unsigned int old_nfree(unsigned int used)
{
	return OLD_N - 1 - used;	/* (in + N - out - 1) % N */
}

static void test_default_equals_old(void)
{
	unsigned int ndesc[2] = { 64, 256 }, k, used, lim;
	bool old_refuse, old_two_short, old_stop, old_wake;

	for (k = 0; k < 2; k++) {
		lim = brcms_ac_txpx_lim(AC_TXPX_DEPTH_DEF, ndesc[k], true);
		CHECK(lim == 62, "ndesc %u: default limit %u, 62 wanted", ndesc[k],
		      lim);
		CHECK(brcms_ac_txpx_lim(0, ndesc[k], true) == lim,
		      "ndesc %u: depth 0 is the default", ndesc[k]);
		for (used = 0; used < OLD_N; used++) {
			/* old: (i + 1) % N == in, i.e. 63 in use */
			old_refuse = used == OLD_N - 1;
			/* old: (i + 2) % N == in, i.e. 62 in use: sent whole */
			old_two_short = used == OLD_N - 2;
			CHECK(brcms_ac_txpx_refuse(used, lim) == old_refuse,
			      "ndesc %u, %u in use: refuse %d, old %d", ndesc[k],
			      used, brcms_ac_txpx_refuse(used, lim), old_refuse);
			if (!old_refuse)
				CHECK(brcms_ac_txpx_two(used, lim) == !old_two_short,
				      "ndesc %u, %u in use: two %d, old %d",
				      ndesc[k], used, brcms_ac_txpx_two(used, lim),
				      !old_two_short);
			/* old stop: nfree < 2 after the post; wake: nfree >= 8 */
			old_stop = old_nfree(used) < 2;
			old_wake = old_nfree(used) >= 8;
			CHECK(brcms_ac_txpx_stop(used, lim) == old_stop,
			      "ndesc %u, %u in use after: stop %d, old %d",
			      ndesc[k], used, brcms_ac_txpx_stop(used, lim),
			      old_stop);
			CHECK(brcms_ac_txpx_wake(used, lim) == old_wake,
			      "ndesc %u, %u in use after: wake %d, old %d",
			      ndesc[k], used, brcms_ac_txpx_wake(used, lim),
			      old_wake);
		}
	}
}

static void test_lim(void)
{
	unsigned int lim, used;

	CHECK(brcms_ac_txpx_lim(254, 256, true) == 254, "254 kept");
	CHECK(brcms_ac_txpx_lim(255, 256, true) == 254, "255 clamped to 254");
	CHECK(brcms_ac_txpx_lim(1000, 256, true) == 254, "1000 clamped");
	CHECK(brcms_ac_txpx_lim(3, 256, true) == AC_TXPX_DEPTH_MIN,
	      "3 raised to the minimum");
	CHECK(brcms_ac_txpx_lim(-5, 256, true) == 62, "negative: default");
	CHECK(brcms_ac_txpx_lim(200, 256, false) == 62,
	      "FIFO 4 and 5 keep the default");
	/* never a post on the last free descriptor: the ring cannot wrap */
	lim = brcms_ac_txpx_lim(254, 256, true);
	for (used = 0; used <= 255; used++) {
		if (!brcms_ac_txpx_refuse(used, lim))
			CHECK(used + 1 <= 255, "deep: %u in use, post allowed",
			      used);
		if (!brcms_ac_txpx_refuse(used, lim) &&
		    brcms_ac_txpx_two(used, lim))
			CHECK(used + 2 <= 255, "deep: %u in use, two allowed",
			      used);
	}
	/* a stopped queue is woken before the ring is empty, for any depth */
	for (lim = AC_TXPX_DEPTH_MIN; lim <= 254; lim++)
		CHECK(brcms_ac_txpx_wake(lim - AC_TXPX_WAKE_GAP, lim) &&
		      !brcms_ac_txpx_wake(lim - AC_TXPX_WAKE_GAP + 1, lim) &&
		      brcms_ac_txpx_stop(lim, lim) && !brcms_ac_txpx_stop(lim - 1, lim),
		      "depth %u: stop and wake", lim);
}

static void test_bins_air(void)
{
	static const unsigned int v[] = { 0, 1, 4, 5, 8, 9, 16, 17, 32, 33,
					  64, 65, 128, 129, 254 };
	static const unsigned int b[] = { 0, 1, 1, 2, 2, 3, 3, 4, 4, 5, 5, 6,
					  6, 7, 7 };
	unsigned int k;

	for (k = 0; k < ARRAY_SIZE(v); k++)
		CHECK(brcms_ac_txpx_bin8(v[k]) == b[k], "bin of %u: %u, %u wanted",
		      v[k], brcms_ac_txpx_bin8(v[k]), b[k]);
	/* 1 538 bytes at 6 Mb/s (r500 12): 2 051 us */
	CHECK(brcms_ac_txpx_air_us(1538, 12) == 2051, "6 Mb/s: %u",
	      brcms_ac_txpx_air_us(1538, 12));
	/* VHT MCS 9, 2 ss, 80 MHz, short GI: 866.7 Mb/s, r500 1733: 15 us */
	CHECK(brcms_ac_txpx_air_us(1544, 1733) == 15, "866 Mb/s: %u",
	      brcms_ac_txpx_air_us(1544, 1733));
	CHECK(brcms_ac_txpx_air_us(1544, 0) == 0, "rate unknown");
	CHECK(brcms_ac_txpx_sub_bytes(1538) == 1544, "subframe of 1538: %u",
	      brcms_ac_txpx_sub_bytes(1538));
	CHECK(brcms_ac_txpx_sub_bytes(1540) == 1544, "subframe of 1540: %u",
	      brcms_ac_txpx_sub_bytes(1540));
	CHECK(brcms_ac_txpx_sub_bytes(80) == 84, "subframe of 80: %u",
	      brcms_ac_txpx_sub_bytes(80));
}

static struct brcms_ac_txpx_agg base(void)
{
	struct brcms_ac_txpx_agg a = {
		.n = 25, .maxn = 64, .win = 64, .maxdur_us = 5408,
		.sn0 = 100, .air_us = 25 * 15, .next = true, .next_run = true,
		.next_sn = 125, .next_air_us = 15, .next_age_us = 5000,
	};
	return a;
}

static void test_close(void)
{
	struct brcms_ac_txpx_agg a;
	enum brcms_ac_txpx_close c;

	a = base();
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_OTHER, "base: other");
	a = base();
	a.n = 64;
	a.next = false;		/* the limit goes first */
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_LIMIT, "64 of 64: limit");
	a = base();
	a.maxn = 32;
	a.n = 32;
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_LIMIT, "32 of 32: limit");
	a = base();
	a.next = false;
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_DRY, "nothing behind: dry");
	a = base();
	a.next_run = false;
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_EPOCH, "other run: epoch");
	a = base();
	a.next_sn = 164;	/* 64 after the first */
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_WINDOW, "164: window");
	a = base();
	a.next_sn = 163;
	CHECK(brcms_ac_txpx_close(&a) != AC_TXPX_CL_WINDOW, "163: in the window");
	a = base();
	a.sn0 = 4090;		/* wrap of the 12-bit numbers */
	a.next_sn = (4090 + 70) & 0xfff;
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_WINDOW, "wrap: window");
	a = base();
	a.air_us = 5400;
	a.next_air_us = 20;
	a.next_age_us = 100000;
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_DUR, "5420 > 5408: duration");
	a = base();
	a.next_age_us = 25 * 15 + 50;
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_LATE, "posted on the air: late");
	a = base();
	a.next_age_us = 25 * 15 + AC_TXPX_LATE_MARGIN_US;
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_OTHER, "margin passed: other");
	a = base();
	a.air_us = 0;		/* rate unknown: never late nor duration */
	a.next_age_us = 0;
	CHECK(brcms_ac_txpx_close(&a) == AC_TXPX_CL_OTHER, "no airtime: other");
	for (c = 0; c < AC_TXPX_CL_N; c++)
		CHECK(brcms_ac_txpx_close_name[c] && brcms_ac_txpx_close_name[c][0],
		      "name of cause %u", (unsigned int)c);
}

/* ---------------------------------------------------------------------- */
/* J9 pass 17                                                              */
/* ---------------------------------------------------------------------- */

static void test_p17_bins(void)
{
	CHECK(brcms_ac_txpx_bin_mpdu(0) == 0 && brcms_ac_txpx_bin_mpdu(511) == 0 &&
	      brcms_ac_txpx_bin_mpdu(512) == 1 && brcms_ac_txpx_bin_mpdu(1599) == 1 &&
	      brcms_ac_txpx_bin_mpdu(1600) == 2 && brcms_ac_txpx_bin_mpdu(3199) == 2 &&
	      brcms_ac_txpx_bin_mpdu(3200) == 3 && brcms_ac_txpx_bin_mpdu(6400) == 4,
	      "MPDU bins");
	CHECK(brcms_ac_txpx_bin_agg(16383) == 0 && brcms_ac_txpx_bin_agg(16384) == 1 &&
	      brcms_ac_txpx_bin_agg(65535) == 2 && brcms_ac_txpx_bin_agg(65536) == 3 &&
	      brcms_ac_txpx_bin_agg(131071) == 4 && brcms_ac_txpx_bin_agg(131072) == 5,
	      "aggregate bins");
	/* airtime 400 us: start estimated 500 us before the interrupt */
	CHECK(brcms_ac_txpx_bin_gap(-3, 400) == 0, "posted after the interrupt");
	CHECK(brcms_ac_txpx_bin_gap(0, 400) == 1, "posted at the interrupt");
	CHECK(brcms_ac_txpx_bin_gap(499, 400) == 1, "posted after the start");
	CHECK(brcms_ac_txpx_bin_gap(500, 400) == 2, "posted at the start");
	CHECK(brcms_ac_txpx_bin_gap(999, 400) == 2, "0.5 ms before");
	CHECK(brcms_ac_txpx_bin_gap(1000, 400) == 3, "0.5 ms before, on the edge");
	CHECK(brcms_ac_txpx_bin_gap(2499, 400) == 3, "under 2 ms before");
	CHECK(brcms_ac_txpx_bin_gap(2500, 400) == 4, "2 ms before");
	CHECK(brcms_ac_txpx_bin_gap(0x7fffffff, 0xffffffffu) == 1,
	      "no overflow with huge values");
}

static void test_p17_air(void)
{
	unsigned int lim, air;

	CHECK(!brcms_ac_txpx_air_stop(100000, 0), "off: never stops");
	CHECK(brcms_ac_txpx_air_wake(100000, 0), "off: always wakes");
	CHECK(!brcms_ac_txpx_air_stop(3999, 4000) && brcms_ac_txpx_air_stop(4000, 4000),
	      "stops at the bound");
	CHECK(brcms_ac_txpx_air_wake(3000, 4000) && !brcms_ac_txpx_air_wake(3001, 4000),
	      "wakes at three quarters");
	/* every stop is followed by a wake once the ring empties */
	for (lim = 500; lim <= 20000; lim += 500)
		for (air = 0; air <= lim + 100; air += 50)
			if (brcms_ac_txpx_air_stop(air, lim))
				CHECK(brcms_ac_txpx_air_wake(0, lim) &&
				      !brcms_ac_txpx_air_wake(air, lim),
				      "bound %u, %u: stop then wake", lim, air);
	/* 1 538 bytes at 866.7 Mb/s: 15 us in an aggregate, +100 alone */
	CHECK(brcms_ac_txpx_frame_air(1538, 1733, true) == 15, "frame in an aggregate: %u",
	      brcms_ac_txpx_frame_air(1538, 1733, true));
	CHECK(brcms_ac_txpx_frame_air(1538, 1733, false) == 115, "frame alone: %u",
	      brcms_ac_txpx_frame_air(1538, 1733, false));
	CHECK(brcms_ac_txpx_frame_air(65535, 2, false) == 0xffff, "clamped");
	CHECK(brcms_ac_txpx_frame_air(1538, 0, true) == 0, "rate unknown");
}

/* An MSDU of n bytes: LLC/SNAP, type, then a pattern of k */
static void fill_msdu(u8 *p, unsigned int n, unsigned int k)
{
	static const u8 llc[8] = { 0xaa, 0xaa, 0x03, 0, 0, 0, 0x08, 0x00 };
	unsigned int i;

	for (i = 0; i < n; i++)
		p[i] = i < 8 ? llc[i] : (u8)(k * 37 + i);
}

/*
 * Builds an A-MSDU of the given MSDU lengths as the driver does (first one
 * turned into a subframe, then each one joined behind), walks it back and
 * checks the norm: header, big-endian length, padding to 4 except after
 * the last, payloads intact.
 */
static void build_and_walk(const unsigned int *len, unsigned int n)
{
	static u8 buf[20000], msdu[4000];
	static const u8 da[6] = { 2, 0, 0, 0, 0, 1 }, sa[6] = { 2, 0, 0, 0, 0, 2 };
	u16 lens[32];
	unsigned int k, w, got, off;
	u32 alen = 0, grow;

	for (k = 0; k < n; k++) {
		fill_msdu(msdu, len[k], k);
		grow = brcms_ac_txpx_amsdu_grow(alen, len[k]);
		w = brcms_ac_txpx_amsdu_put_hdr(buf + alen, alen, da, sa, len[k]);
		CHECK(alen + w + len[k] == grow, "subframe %u: %u + %u + %u != %u",
		      k, alen, w, len[k], grow);
		CHECK(!k || ((alen + w - AC_TXPX_SUBHDR) & 3) == 0,
		      "subframe %u starts on a multiple of 4", k);
		memcpy(buf + alen + w, msdu, len[k]);
		alen = grow;
	}
	got = brcms_ac_txpx_amsdu_walk(buf, alen, lens, 32);
	CHECK(got == n, "%u subframes walked, %u built", got, n);
	off = 0;
	for (k = 0; k < got && k < n; k++) {
		CHECK(lens[k] == len[k], "length %u: %u, %u wanted", k, lens[k], len[k]);
		CHECK(!memcmp(buf + off, da, 6) && !memcmp(buf + off + 6, sa, 6),
		      "addresses of subframe %u", k);
		fill_msdu(msdu, len[k], k);
		CHECK(!memcmp(buf + off + AC_TXPX_SUBHDR, msdu, len[k]),
		      "payload of subframe %u", k);
		off += AC_TXPX_SUBHDR + len[k];
		if (k + 1 < n) {
			while (off & 3) {
				CHECK(buf[off] == 0, "padding byte at %u", off);
				off++;
			}
		}
	}
	CHECK(off == alen, "end of the walk %u, A-MSDU %u", off, alen);
}

static void test_p17_amsdu(void)
{
	static const unsigned int a[] = { 1508 }, b[] = { 1508, 1508 },
		c[] = { 1507, 63, 1, 1508 }, d[] = { 8, 9, 10, 11, 12, 13, 14, 15,
						    16, 17, 18, 19, 20, 21, 22, 23 };
	u8 buf[64] = { 0 };
	u16 lens[4];

	build_and_walk(a, 1);
	build_and_walk(b, 2);
	build_and_walk(c, 4);
	build_and_walk(d, 16);
	CHECK(brcms_ac_txpx_amsdu_pad(0) == 0 && brcms_ac_txpx_amsdu_pad(1) == 3 &&
	      brcms_ac_txpx_amsdu_pad(2) == 2 && brcms_ac_txpx_amsdu_pad(3) == 1 &&
	      brcms_ac_txpx_amsdu_pad(4) == 0, "padding");
	/* 2 x 1508: 1522, padded to 1524, + 1522 = 3046 */
	CHECK(brcms_ac_txpx_amsdu_grow(brcms_ac_txpx_amsdu_grow(0, 1508), 1508) == 3046,
	      "two full subframes: %u",
	      brcms_ac_txpx_amsdu_grow(brcms_ac_txpx_amsdu_grow(0, 1508), 1508));
	/* layouts the walk refuses */
	CHECK(brcms_ac_txpx_amsdu_walk(buf, 0, lens, 4) == 0, "empty");
	CHECK(brcms_ac_txpx_amsdu_walk(buf, 10, lens, 4) == 0, "short header");
	buf[12] = 0;
	buf[13] = 20;		/* 14 + 20 = 34 > 30 */
	CHECK(brcms_ac_txpx_amsdu_walk(buf, 30, lens, 4) == 0, "past the end");
	buf[13] = 2;		/* 16 bytes, then padding to 16: nothing after */
	CHECK(brcms_ac_txpx_amsdu_walk(buf, 16, lens, 4) == 1, "one subframe");
	CHECK(brcms_ac_txpx_amsdu_walk(buf, 18, lens, 4) == 0,
	      "padding after the last subframe");
	buf[13] = 1;		/* 15, padded to 16, then 2 bytes: no room */
	CHECK(brcms_ac_txpx_amsdu_walk(buf, 18, lens, 4) == 0, "truncated second");
}

static void test_p17_join(void)
{
	struct brcms_ac_txpx_open o = { .n = 0, .len = 0, .maxn = 2, .lim = 3821 };
	unsigned int k, n;

	/* Apple's bounds: 2 subframes, 3 835 - 14 bytes */
	CHECK(brcms_ac_txpx_join(&o, false, false, 1508) == AC_TXPX_J_POST,
	      "nothing open, not eligible");
	CHECK(brcms_ac_txpx_join(&o, true, false, 1508) == AC_TXPX_J_OPEN,
	      "nothing open, eligible");
	o.n = 1;
	o.len = AC_TXPX_SUBHDR + 1508;
	CHECK(!brcms_ac_txpx_full(&o), "one subframe: room left");
	CHECK(brcms_ac_txpx_join(&o, true, true, 1508) == AC_TXPX_J_JOIN, "second joins");
	CHECK(brcms_ac_txpx_join(&o, true, false, 1508) == AC_TXPX_J_CLOSE_OPEN,
	      "other queue: closes, opens");
	CHECK(brcms_ac_txpx_join(&o, false, true, 1508) == AC_TXPX_J_CLOSE_POST,
	      "not eligible: closes, alone");
	o.lim = 3000;
	CHECK(brcms_ac_txpx_join(&o, true, true, 1508) == AC_TXPX_J_CLOSE_OPEN,
	      "too long: closes, opens");
	o.lim = 3821;
	o.n = 2;
	o.len = 3046;
	CHECK(brcms_ac_txpx_full(&o), "two of two: full");
	CHECK(brcms_ac_txpx_join(&o, true, true, 60) == AC_TXPX_J_CLOSE_OPEN,
	      "count reached: closes, opens");
	/* any sequence of joins stays within the bounds */
	o.maxn = 4;
	o.lim = 7935;
	for (k = 1; k < 1600; k += 37) {
		o.n = 1;
		o.len = AC_TXPX_SUBHDR + k;
		n = 1;
		while (brcms_ac_txpx_join(&o, true, true, k) == AC_TXPX_J_JOIN) {
			o.len = brcms_ac_txpx_amsdu_grow(o.len, k);
			o.n = ++n;
			CHECK(o.len <= o.lim && o.n <= o.maxn, "MSDU %u: %u bytes, %u",
			      k, o.len, o.n);
			if (brcms_ac_txpx_full(&o))
				break;
		}
	}
	/* hold: ring deep enough and young */
	CHECK(brcms_ac_txpx_hold(16, 16, 0, 2000) && !brcms_ac_txpx_hold(15, 16, 0, 2000),
	      "hold by the ring");
	CHECK(!brcms_ac_txpx_hold(200, 16, 2000, 2000) && brcms_ac_txpx_hold(200, 16, 1999, 2000),
	      "hold by the age");
	CHECK(!brcms_ac_txpx_hold(200, 0, 0, 2000), "hold 0: never");
}

static void test_p17_sn(void)
{
	unsigned int sn, skip, frag;
	u16 sc, out;

	CHECK(brcms_ac_txpx_sn_sub(0x1230, 0) == 0x1230, "skip 0: unchanged");
	CHECK(brcms_ac_txpx_sn_sub(0x1235, 1) == 0x1225, "fragment kept");
	CHECK(brcms_ac_txpx_sn_sub(0x0000, 1) == 0xfff0, "wrap below 0");
	CHECK(brcms_ac_txpx_ssn_sub(5, 7) == 4094, "start of a session wraps");
	for (sn = 0; sn < 4096; sn += 13)
		for (skip = 0; skip < 4096; skip += 251)
			for (frag = 0; frag < 16; frag += 5) {
				sc = (u16)(sn << 4 | frag);
				out = brcms_ac_txpx_sn_sub(sc, skip);
				CHECK((out & 0xf) == frag &&
				      ((out >> 4) + skip) % 4096 == sn &&
				      (out >> 4) == brcms_ac_txpx_ssn_sub(sn, skip),
				      "%u - %u, fragment %u: %04x", sn, skip, frag, out);
			}
	/*
	 * A run of MSDUs numbered by mac80211 from 4090, every other one
	 * joined (skip grows): the numbers sent are consecutive, no hole.
	 */
	{
		unsigned int m = 4090, sent = 0, first = 1, skipc = 0, k;
		u16 prev = 0, now;

		for (k = 0; k < 40; k++, m = (m + 1) % 4096) {
			if (k % 2) {		/* joined: number absorbed */
				skipc = (skipc + 1) % 4096;
				continue;
			}
			now = brcms_ac_txpx_sn_sub((u16)(m << 4), (u16)skipc) >> 4;
			if (!first)
				CHECK(now == ((prev + 1) & 0xfff),
				      "sent %u after %u: hole", now, prev);
			first = 0;
			prev = now;
			sent++;
		}
		CHECK(sent == 20, "20 sent");
	}
}

static void test_p17_status(void)
{
	unsigned int st;

	CHECK(brcms_ac_txpx_absorbed_st(0) == 0, "not sent");
	CHECK(brcms_ac_txpx_absorbed_st(AC_TXPX_ST_ACK) == 0,
	      "not sent, whatever else");
	st = AC_TXPX_ST_SENT | AC_TXPX_ST_ACK | AC_TXPX_ST_AMPDU;
	CHECK(brcms_ac_txpx_absorbed_st(st) == (AC_TXPX_ST_SENT | AC_TXPX_ST_ACK),
	      "acked, never the summary");
	st = AC_TXPX_ST_SENT | AC_TXPX_ST_NO_BACK;
	CHECK(brcms_ac_txpx_absorbed_st(st) == AC_TXPX_ST_SENT,
	      "lost, never the block ack request");
	st = AC_TXPX_ST_SENT | AC_TXPX_ST_NOACK_TX;
	CHECK(brcms_ac_txpx_absorbed_st(st) == st, "sent without acknowledgement");
}

/*
 * J9 pass 17b: the A-MSDU without copy. MSDUs as mac80211 gives them (an
 * 802.11 header of hl bytes, CCMP header included, then the MSDU); the
 * first one turned into the first subframe, the others into segments in
 * their own buffers. Put end to end, the segments are byte for byte the
 * A-MSDU of the copy (build_and_walk); the walk over segments finds the
 * subframes; the headers come back intact.
 */
static void zc_case(const unsigned int *len, unsigned int n, unsigned int hl)
{
	static u8 flat[20000], cat[20000], bufs[16][4200], orig[16][4200],
		  stash[16][AC_TXPX_ZC_STASH];
	static const u8 da[6] = { 2, 0, 0, 0, 0, 1 }, sa[6] = { 2, 0, 0, 0, 0, 2 };
	const u8 *seg[16];
	u32 slen[16];
	u16 lens[16];
	unsigned int k, i, got;
	u32 alen = 0, w, clen = 0;
	int off;

	/* the copy: subframes one after the other */
	for (k = 0; k < n; k++) {
		w = brcms_ac_txpx_amsdu_put_hdr(flat + alen, alen, da, sa, len[k]);
		fill_msdu(flat + alen + w, len[k], k);
		alen = brcms_ac_txpx_amsdu_grow(alen, len[k]);
	}
	/* segment 0: subframe header, then the first MSDU */
	brcms_ac_txpx_amsdu_put_hdr(cat, 0, da, sa, len[0]);
	fill_msdu(cat + AC_TXPX_SUBHDR, len[0], 0);
	seg[0] = cat;
	slen[0] = AC_TXPX_SUBHDR + len[0];
	clen = brcms_ac_txpx_amsdu_grow(0, len[0]);
	for (k = 1; k < n; k++) {
		for (i = 0; i < hl; i++)
			bufs[k][i] = (u8)(0xa0 + k * 7 + i);
		fill_msdu(bufs[k] + hl, len[k], k);
		memcpy(orig[k], bufs[k], hl + len[k]);
		off = brcms_ac_txpx_zc_put(bufs[k], hl, len[k], clen, da, sa,
					   stash[k]);
		CHECK(off >= 0, "hl %u, subframe %u: segment refused", hl, k);
		if (off < 0)
			return;
		slen[k] = brcms_ac_txpx_zc_len(clen, len[k]);
		CHECK((u32)off + slen[k] == hl + len[k],
		      "hl %u, subframe %u: segment %d + %u ends at %u", hl, k, off,
		      slen[k], hl + len[k]);
		CHECK(!memcmp(bufs[k] + hl, orig[k] + hl, len[k]),
		      "hl %u, subframe %u: MSDU untouched", hl, k);
		CHECK(!memcmp(bufs[k], orig[k], off),
		      "hl %u, subframe %u: header before the segment untouched",
		      hl, k);
		seg[k] = bufs[k] + off;
		clen = brcms_ac_txpx_amsdu_grow(clen, len[k]);
	}
	CHECK(clen == alen, "hl %u: lengths %u and %u", hl, clen, alen);
	w = 0;
	for (k = 0; k < n; k++) {
		memcpy(cat + 8192 + w, seg[k], slen[k]);
		w += slen[k];
	}
	CHECK(w == alen && !memcmp(cat + 8192, flat, alen),
	      "hl %u, %u subframes: segments end to end = the copy (%u, %u)",
	      hl, n, w, alen);
	got = brcms_ac_txpx_amsdu_walk_seg(seg, slen, n, lens, 16);
	CHECK(got == n, "hl %u: %u subframes walked over segments, %u built",
	      hl, got, n);
	for (k = 0; k < got && k < n; k++)
		CHECK(lens[k] == len[k], "hl %u: length %u", hl, k);
	for (k = 1; k < n; k++) {
		brcms_ac_txpx_zc_undo(bufs[k], stash[k]);
		CHECK(!memcmp(bufs[k], orig[k], hl + len[k]),
		      "hl %u, subframe %u: header put back", hl, k);
	}
}

static void test_p17b_zc(void)
{
	static const unsigned int a[] = { 1508, 1508 }, b[] = { 1507, 63, 1, 1508 },
		c[] = { 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23 };
	static u8 buf[64], st[AC_TXPX_ZC_STASH];
	const u8 *seg[2];
	u32 slen[2];
	u16 lens[2];
	unsigned int hl;

	/* 802.11 QoS headers: 26 (clear), 34 (CCMP), 30 and 38 (HT control) */
	for (hl = 26; hl <= 38; hl += 4) {
		zc_case(a, 2, hl);
		zc_case(b, 4, hl);
		zc_case(c, 16, hl);
	}
	/* 1522 bytes: 2 of padding, so 16 bytes of headers at least */
	CHECK(brcms_ac_txpx_zc_put(buf, 15, 100, 1522, buf, buf, st) == -1,
	      "headers shorter than 14 + padding: refused");
	CHECK(brcms_ac_txpx_zc_put(buf, 16, 40, 1522, buf, buf, st) == 0 &&
	      st[0] == 0 && st[1] == 16, "headers just long enough");
	CHECK(brcms_ac_txpx_zc_put(buf, 34, 100, 0, buf, buf, st) == -1,
	      "segment 0 is not made here");
	CHECK(brcms_ac_txpx_zc_len(1522, 1508) == 2 + 14 + 1508, "length");
	/* walk over segments: refusals */
	memset(buf, 0, sizeof(buf));
	buf[13] = 2;
	seg[0] = buf;
	slen[0] = 16;
	CHECK(brcms_ac_txpx_amsdu_walk_seg(seg, slen, 1, lens, 2) == 1, "one");
	slen[0] = 17;
	CHECK(brcms_ac_txpx_amsdu_walk_seg(seg, slen, 1, lens, 2) == 0,
	      "segment longer than its subframe");
	/* first subframe of 15 bytes: one byte of padding before the second */
	buf[13] = 1;
	slen[0] = 15;
	seg[1] = buf + 32;
	buf[32 + 1 + 13] = 2;
	slen[1] = 1 + 16;
	CHECK(brcms_ac_txpx_amsdu_walk_seg(seg, slen, 2, lens, 2) == 2 &&
	      lens[0] == 1 && lens[1] == 2, "two, with padding");
	buf[32] = 1;		/* padding not zero */
	CHECK(brcms_ac_txpx_amsdu_walk_seg(seg, slen, 2, lens, 2) == 0,
	      "padding not zero");
	CHECK(brcms_ac_txpx_amsdu_walk_seg(seg, slen, 0, lens, 2) == 0, "none");
	/* hold: fixed, never, automatic */
	CHECK(brcms_ac_txpx_hold_thr(16, 400) == 16 && brcms_ac_txpx_hold_thr(0, 400) == 0,
	      "fixed and never");
	CHECK(brcms_ac_txpx_hold_thr(-1, 0) == 2 && brcms_ac_txpx_hold_thr(-1, 16 * 28) == 28 &&
	      brcms_ac_txpx_hold_thr(-1, 16 * 28 + 1) == 29, "automatic");
	{
		u32 v = 0;
		unsigned int k;

		for (k = 0; k < 100; k++)
			v = brcms_ac_txpx_agg_avg(v, 28);
		CHECK(v / 16 >= 26 && v / 16 <= 28, "average of 28: %u", v);
		for (k = 0; k < 100; k++)
			v = brcms_ac_txpx_agg_avg(v, 48);
		CHECK(v / 16 >= 45 && v / 16 <= 48, "average of 48: %u", v);
		CHECK(brcms_ac_txpx_agg_avg(0, 16) == 256, "first one");
	}
}

/* J9 pass 18 */
static void test_p18(void)
{
	unsigned int lim, used, f, len, maxn, old;
	int g;

	/* default gap: the wake of before, for every depth and count */
	for (lim = AC_TXPX_DEPTH_MIN; lim <= 254; lim++) {
		CHECK(brcms_ac_txpx_gap(AC_TXPX_WAKE_GAP, lim) == AC_TXPX_WAKE_GAP &&
		      brcms_ac_txpx_gap(0, lim) == AC_TXPX_WAKE_GAP &&
		      brcms_ac_txpx_gap(-3, lim) == AC_TXPX_WAKE_GAP,
		      "depth %u: default gap", lim);
		for (used = 0; used <= 255; used++)
			CHECK(brcms_ac_txpx_wake(used, lim) ==
			      (used + AC_TXPX_WAKE_GAP <= lim) &&
			      brcms_ac_txpx_wake_at(used, lim,
						    brcms_ac_txpx_gap(7, lim)) ==
			      brcms_ac_txpx_wake(used, lim),
			      "depth %u, %u in use: default wake", lim, used);
		/* any gap: never woken full, always woken with one in use */
		for (g = 1; g <= 300; g += 7) {
			unsigned int gg = brcms_ac_txpx_gap(g, lim);

			CHECK(gg >= 1 && gg <= lim - 1 &&
			      !brcms_ac_txpx_wake_at(lim, lim, gg) &&
			      brcms_ac_txpx_wake_at(1, lim, gg),
			      "depth %u, gap %d: %u", lim, g, gg);
		}
	}
	CHECK(brcms_ac_txpx_gap(31, 62) == 31 && brcms_ac_txpx_gap(100, 62) == 61,
	      "gap 31 kept, 100 clamped");
	/* bins around 64 KiB */
	CHECK(brcms_ac_txpx_bin_64k(61439) == 0 && brcms_ac_txpx_bin_64k(61440) == 1 &&
	      brcms_ac_txpx_bin_64k(63487) == 1 && brcms_ac_txpx_bin_64k(63488) == 2 &&
	      brcms_ac_txpx_bin_64k(65535) == 2 && brcms_ac_txpx_bin_64k(65536) == 3 &&
	      brcms_ac_txpx_bin_64k(67583) == 3 && brcms_ac_txpx_bin_64k(67584) == 4,
	      "bins of 2 KiB");
	/* exponents */
	CHECK(brcms_ac_txpx_ampdu_bytes(0, false) == 8191 &&
	      brcms_ac_txpx_ampdu_bytes(3, false) == 65535 &&
	      brcms_ac_txpx_ampdu_bytes(5, false) == 65535 &&
	      brcms_ac_txpx_ampdu_bytes(3, true) == 65535 &&
	      brcms_ac_txpx_ampdu_bytes(7, true) == 1048575 &&
	      brcms_ac_txpx_ampdu_bytes(9, true) == 1048575, "exponents");
	/* mode 0 = the cut of before, for every HT exponent, VHT or not */
	for (f = 0; f <= 3; f++)
		for (len = 100; len <= 8000; len += 37)
			for (maxn = 1; maxn <= 64; maxn += 9) {
				unsigned int sub = len + 4 + 4 + 3, got;

				old = maxn;
				if (f < 3) {
					old = ((8192u << f) - 1) / sub;
					old = old < 1 ? 1 : old > maxn ? maxn : old;
				}
				for (g = -1; g <= 7; g++) {
					got = brcms_ac_txpx_fit(
						brcms_ac_txpx_peer_bound(0, f, g), sub, maxn);
					CHECK(got == old,
					      "mode 0, HT %u, VHT %d, len %u, maxn %u: %u, before %u",
					      f, g, len, maxn, got, old);
				}
			}
	/* mode 1: a VHT peer by its VHT exponent, others by HT */
	CHECK(brcms_ac_txpx_peer_bound(1, 3, 7) == 1048575 &&
	      brcms_ac_txpx_peer_bound(1, 1, 7) == 1048575 &&
	      brcms_ac_txpx_peer_bound(1, 3, 3) == 65535 &&
	      brcms_ac_txpx_peer_bound(1, 3, -1) == 65535 &&
	      brcms_ac_txpx_peer_bound(1, 2, -1) == 32767, "mode 1");
	CHECK(brcms_ac_txpx_fit(65535, 3100, 64) == 21 &&
	      brcms_ac_txpx_fit(1048575, 3100, 64) == 64 &&
	      brcms_ac_txpx_fit(1000, 3100, 64) == 1 &&
	      brcms_ac_txpx_fit(0, 3100, 48) == 48, "fit");
}

/* J9 pass 19 */
static void test_p19(void)
{
	static const u8 a[6] = { 2, 0, 0, 0, 0, 1 }, b[6] = { 2, 0, 0, 0, 0, 2 };
	struct brcms_ac_txpx_flt t[AC_TXPX_FLT_N];
	unsigned int lot, infl, bl, room, w, m, lim, k, ref;
	u8 idx[40], i;
	int e;

	/* bins */
	CHECK(brcms_ac_txpx_bin_hwq(0) == 0 && brcms_ac_txpx_bin_hwq(1) == 1 &&
	      brcms_ac_txpx_bin_hwq(8) == 1 && brcms_ac_txpx_bin_hwq(9) == 2 &&
	      brcms_ac_txpx_bin_hwq(16) == 2 && brcms_ac_txpx_bin_hwq(17) == 3 &&
	      brcms_ac_txpx_bin_hwq(32) == 3 && brcms_ac_txpx_bin_hwq(33) == 4 &&
	      brcms_ac_txpx_bin_hwq(47) == 4 && brcms_ac_txpx_bin_hwq(48) == 5 &&
	      brcms_ac_txpx_bin_hwq(1023) == 5, "bins of 0x522");
	CHECK(brcms_ac_txpx_bin_size(1) == 0 && brcms_ac_txpx_bin_size(4) == 1 &&
	      brcms_ac_txpx_bin_size(5) == 2 && brcms_ac_txpx_bin_size(16) == 3 &&
	      brcms_ac_txpx_bin_size(32) == 4 && brcms_ac_txpx_bin_size(33) == 5 &&
	      brcms_ac_txpx_bin_size(47) == 5 && brcms_ac_txpx_bin_size(48) == 6 &&
	      brcms_ac_txpx_bin_size(49) == 7 && brcms_ac_txpx_bin_size(63) == 7 &&
	      brcms_ac_txpx_bin_size(64) == 8, "bins of the sizes");
	/* neutrality: mode 0 never gives a lot, so the round is that of before */
	for (w = 0; w <= 64; w++)
		for (m = 0; m <= 64; m++)
			for (lim = 8; lim <= 254; lim += 3)
				CHECK(!brcms_ac_txpx_lot_size(0, w, m, lim),
				      "mode 0, win %u, maxn %u, depth %u", w, m, lim);
	/* mode 1: smaller of window, maxn and 64, at most half the depth */
	for (w = 1; w <= 64; w++)
		for (m = 1; m <= 64; m++)
			for (lim = 8; lim <= 254; lim += 3) {
				ref = w < m ? w : m;
				if (ref > lim / 2)
					ref = lim / 2;
				CHECK(brcms_ac_txpx_lot_size(1, w, m, lim) == ref,
				      "mode 1, win %u, maxn %u, depth %u", w, m, lim);
			}
	CHECK(brcms_ac_txpx_lot_size(1, 64, 48, 62) == 31 &&
	      brcms_ac_txpx_lot_size(1, 64, 48, 128) == 48 &&
	      brcms_ac_txpx_lot_size(1, 64, 64, 254) == 64 &&
	      brcms_ac_txpx_lot_size(32, 64, 48, 128) == 32 &&
	      brcms_ac_txpx_lot_size(100, 64, 48, 254) == 64 &&
	      brcms_ac_txpx_lot_size(1, 0, 0, 254) == 1, "lot sizes");
	/* the rule of clean-room spec 41 §3.7 */
	for (lot = 0; lot <= 64; lot += 4)
		for (infl = 0; infl <= 3; infl++)
			for (bl = 0; bl <= 80; bl += 5)
				for (room = 0; room <= 80; room += 10)
					for (e = 0; e <= 1; e++) {
						k = brcms_ac_txpx_lot_take(lot, infl, bl, room, e);
						if (!lot || !bl)
							ref = 0;
						else if (!infl || e)
							ref = bl < lot ? bl : lot;
						else
							ref = bl >= lot && room >= lot ? lot : 0;
						CHECK(k == ref && k <= bl && k <= lot,
						      "take: lot %u, in flight %u, backlog %u, room %u, expired %d: %u",
						      lot, infl, bl, room, e, k);
					}
	/* frames in flight by session */
	memset(t, 0, sizeof(t));
	for (k = 0; k < 40; k++)
		idx[k] = brcms_ac_txpx_flt_add(t, k & 1 ? b : a, 0);
	CHECK(brcms_ac_txpx_flt_count(t, a, 0) == 20 &&
	      brcms_ac_txpx_flt_count(t, b, 0) == 20 &&
	      !brcms_ac_txpx_flt_count(t, a, 1), "counts by session");
	for (k = 0; k < 40; k += 2)
		brcms_ac_txpx_flt_del(t, idx[k]);
	CHECK(!brcms_ac_txpx_flt_count(t, a, 0) &&
	      brcms_ac_txpx_flt_count(t, b, 0) == 20, "a session freed");
	for (i = 0; i < AC_TXPX_FLT_N; i++)
		idx[i] = brcms_ac_txpx_flt_add(t, a, i);
	CHECK(idx[AC_TXPX_FLT_N - 1] == AC_TXPX_FLT_NONE &&
	      idx[AC_TXPX_FLT_N - 2] != AC_TXPX_FLT_NONE,
	      "table full: the frame not counted");
	brcms_ac_txpx_flt_del(t, AC_TXPX_FLT_NONE);	/* no effect */
	for (k = 1; k < 40; k += 2)
		brcms_ac_txpx_flt_del(t, 0xfe);
	CHECK(brcms_ac_txpx_flt_count(t, b, 0) == 20, "foreign index ignored");
}

/*
 * J9 pass 20: the marks of the waiting sessions. The defect of pass 19: a
 * mark set while ac_tx_lot was 1, left as the rule went off for 90 s, read
 * when it came back on, gave an age of seconds (modulo 2^32 ns).
 */
static void test_p20(void)
{
	const u64 ms = 1000000ull, lot = 2 * ms, gapb = 2 * lot + 5 * ms;
	struct brcms_ac_txpx_lotmark m;
	u64 now = 13881ull * 1000 * ms, age, gap, maxw = 0;
	u16 gen = 1;
	int r, k;

	memset(&m, 0, sizeof(m));
	/* a fresh station: not waiting, whatever the generation */
	r = brcms_ac_txpx_mark_visit(&m, now, gen, gapb, &age, &gap);
	CHECK(r == AC_TXPX_MARK_NONE && !age && !gap, "fresh: none (%d)", r);
	/* a wait begins, is visited at each timer period, ends past the lot */
	brcms_ac_txpx_mark_hold(&m, now);
	for (k = 1; k <= 3; k++) {
		r = brcms_ac_txpx_mark_visit(&m, now + k * ms, gen, gapb, &age,
					     &gap);
		CHECK(r == AC_TXPX_MARK_OK && age == k * ms,
		      "visit %d: ok, age %llu", k, (unsigned long long)age);
		brcms_ac_txpx_mark_hold(&m, now + k * ms);	/* keeps t0 */
	}
	CHECK(age >= lot, "expired after 3 ms");
	brcms_ac_txpx_mark_clear(&m);
	/* the sequence of pass 19: held, rule off 90 s (new generation) */
	now += 10 * ms;
	brcms_ac_txpx_mark_visit(&m, now, gen, gapb, &age, &gap);
	brcms_ac_txpx_mark_hold(&m, now);
	gen++;				/* ac_tx_lot 1 -> 0 */
	gen++;				/* ac_tx_lot 0 -> 1 */
	now += 90000 * ms;
	r = brcms_ac_txpx_mark_visit(&m, now, gen, gapb, &age, &gap);
	CHECK(r == AC_TXPX_MARK_GEN && !age, "after 90 s off: dropped (%d)", r);
	CHECK(!m.t0, "mark gone");
	r = brcms_ac_txpx_mark_visit(&m, now + ms, gen, gapb, &age, &gap);
	CHECK(r == AC_TXPX_MARK_NONE, "then not waiting");
	/* same generation, left without a visit: a gap, the whole wait */
	brcms_ac_txpx_mark_hold(&m, now + ms);
	r = brcms_ac_txpx_mark_visit(&m, now + ms + 50 * ms, gen, gapb, &age,
				     &gap);
	CHECK(r == AC_TXPX_MARK_GAP && gap == 50 * ms && age == 50 * ms,
	      "50 ms unvisited: gap (%d)", r);
	/* on the bound: still ok */
	brcms_ac_txpx_mark_clear(&m);
	brcms_ac_txpx_mark_visit(&m, now, gen, gapb, &age, &gap);
	brcms_ac_txpx_mark_hold(&m, now);
	r = brcms_ac_txpx_mark_visit(&m, now + gapb, gen, gapb, &age, &gap);
	CHECK(r == AC_TXPX_MARK_OK, "on the bound: ok (%d)", r);
	r = brcms_ac_txpx_mark_visit(&m, now + 2 * gapb + 1, gen, gapb, &age,
				     &gap);
	CHECK(r == AC_TXPX_MARK_GAP, "past the bound: gap (%d)", r);
	/* no wrap at 2^32 ns: a wait of 5 s reads 5 s */
	brcms_ac_txpx_mark_clear(&m);
	brcms_ac_txpx_mark_visit(&m, now, gen, ~0ull, &age, &gap);
	brcms_ac_txpx_mark_hold(&m, now);
	r = brcms_ac_txpx_mark_visit(&m, now + 5000 * ms, gen, ~0ull, &age,
				     &gap);
	CHECK(r == AC_TXPX_MARK_OK && age == 5000 * ms, "5 s: no wrap");
	/* hold at 0 still marks */
	brcms_ac_txpx_mark_clear(&m);
	brcms_ac_txpx_mark_hold(&m, 0);
	CHECK(m.t0, "hold at 0 marks");
	/*
	 * A simulated phase: visits every 0.1 to 2.1 ms, a wait ended when the
	 * rule allows (here: age at the lot, or one visit in four): the
	 * longest wait read stays under twice the lot plus a visit.
	 */
	brcms_ac_txpx_mark_clear(&m);
	for (k = 0; k < 200000; k++) {
		now += (k * 7919u) % (2 * ms) + 100000;
		if (!(k % 1000))
			gen++;		/* the rule toggled now and then */
		r = brcms_ac_txpx_mark_visit(&m, now, gen, gapb, &age, &gap);
		CHECK(r != AC_TXPX_MARK_GAP, "phase %d: no gap", k);
		if (r == AC_TXPX_MARK_OK && (age >= lot || !(k % 4))) {
			if (age > maxw)
				maxw = age;
			brcms_ac_txpx_mark_clear(&m);
		} else {
			brcms_ac_txpx_mark_hold(&m, now);
		}
	}
	CHECK(maxw <= 2 * lot + 2 * ms, "phase: longest wait %llu ns",
	      (unsigned long long)maxw);
}

/*
 * J9 pass 22: ac_tx_push=3, the CPU of the round. Then a sequential model of
 * the queueing (request bits, a single work item refused while pending, run
 * on the CPU it was queued on, never on two at once) with random steps of
 * two CPUs, the work queued on the acting CPU (mode 2) or on the CPU of an
 * interrupt that moves (mode 3): no request is left without a round. The
 * model takes a run as atomic: the memory ordering inside a run (barrier
 * after the unlock) is that of mode 2, unchanged, and is not modelled.
 */
struct p22_model {
	unsigned long req;	/* request bits */
	bool pending;		/* the work is queued */
	int pend_cpu;		/* where */
	int running;		/* CPU running the work, -1: none */
	bool locked;		/* push.lock */
	int rounds_at_once, max_at_once;
	unsigned int served, asked;
};

static unsigned int p22_rng = 12345;

static unsigned int p22_rand(void)
{
	p22_rng = p22_rng * 1103515245u + 12345u;
	return p22_rng >> 16;
}

/* queue_work(_on): refused when pending; a running work may be queued again */
static bool p22_queue(struct p22_model *m, int cpu)
{
	if (m->pending)
		return false;
	m->pending = true;
	m->pend_cpu = cpu;
	return true;
}

/*
 * One run of the work on cpu, as ac_push_work/ac_push_run do it: the
 * workqueue never runs one item on two CPUs at once (a work queued while it
 * runs elsewhere waits for that run).
 */
static void p22_run(struct p22_model *m, int cpu)
{
	unsigned long r;

	m->pending = false;
	m->running = cpu;
	for (;;) {
		if (m->locked)
			break;		/* trylock failed: the holder reruns */
		m->locked = true;
		m->rounds_at_once++;
		if (m->rounds_at_once > m->max_at_once)
			m->max_at_once = m->rounds_at_once;
		while ((r = m->req)) {
			m->req = 0;
			m->served += __builtin_popcountl(r);
		}
		m->rounds_at_once--;
		m->locked = false;
		if (!m->req)
			break;
	}
	m->running = -1;
}

static void test_p22(void)
{
	unsigned long on = 0x3;		/* CPUs 0 and 1 online */
	struct p22_model m;
	int mode, step, cpu, tgt, irq, bit;
	unsigned int asked_bits;

	/* the mode */
	CHECK(brcms_ac_txpx_push_mode(0) == 0, "mode 0");
	CHECK(brcms_ac_txpx_push_mode(2) == 2, "mode 2");
	CHECK(brcms_ac_txpx_push_mode(3) == 3, "mode 3");
	CHECK(brcms_ac_txpx_push_mode(9) == 3, "mode 9 reads 3");
	/* the CPU: default -1, the interrupt's, read each time */
	CHECK(brcms_ac_txpx_push_cpu(-1, 1, on) == 1, "irq on 1: 1");
	CHECK(brcms_ac_txpx_push_cpu(-1, 0, on) == 0, "irq moved to 0: 0");
	CHECK(brcms_ac_txpx_push_cpu(-1, -1, on) == -1, "irq unknown: current");
	CHECK(brcms_ac_txpx_push_cpu(-1, 2, on) == -1, "irq on an offline CPU");
	CHECK(brcms_ac_txpx_push_cpu(-1, 64, on) == -1, "irq past the word");
	CHECK(brcms_ac_txpx_push_cpu(-7, 1, on) == 1, "any negative: irq");
	/* a fixed CPU, online or not */
	CHECK(brcms_ac_txpx_push_cpu(0, 1, on) == 0, "fixed 0");
	CHECK(brcms_ac_txpx_push_cpu(1, 0, on) == 1, "fixed 1");
	CHECK(brcms_ac_txpx_push_cpu(3, 1, on) == 1, "fixed offline: irq");
	CHECK(brcms_ac_txpx_push_cpu(3, -1, on) == -1, "fixed offline, no irq");
	CHECK(brcms_ac_txpx_push_cpu(100, 0, on) == 0, "fixed past the word");
	CHECK(brcms_ac_txpx_push_cpu(-1, 0, 0) == -1, "nothing online");
	/* bins */
	CHECK(brcms_ac_txpx_cpu_bin(0) == 0 && brcms_ac_txpx_cpu_bin(1) == 1 &&
	      brcms_ac_txpx_cpu_bin(2) == 2, "bins 0-2");
	CHECK(brcms_ac_txpx_cpu_bin(3) == 3 && brcms_ac_txpx_cpu_bin(17) == 3,
	      "bin 3+");
	CHECK(brcms_ac_txpx_cpu_bin(-1) == AC_TXPX_NCPU - 1, "bin of -1");

	/* the protocol, modes 2 and 3 */
	for (mode = 2; mode <= 3; mode++) {
		memset(&m, 0, sizeof(m));
		m.running = -1;
		asked_bits = 0;
		irq = 1;
		for (step = 0; step < 400000; step++) {
			cpu = p22_rand() & 1;		/* the CPU that acts */
			switch (p22_rand() % 6) {
			case 0:	/* a1470-wifi moves the interrupt */
				if (!(p22_rand() % 64))
					irq ^= 1;
				break;
			case 1: case 2: case 3:	/* a request, then queue */
				bit = p22_rand() % 4;
				if (!(m.req & (1ul << bit)))
					asked_bits++;
				m.req |= 1ul << bit;
				tgt = mode == 3 ?
				      brcms_ac_txpx_push_cpu(-1, irq, on) : cpu;
				if (tgt < 0)
					tgt = cpu;
				p22_queue(&m, tgt);
				break;
			default: /* a pending work runs, unless it runs elsewhere */
				if (m.pending && m.running < 0 &&
				    m.pend_cpu == cpu)
					p22_run(&m, cpu);
				break;
			}
		}
		/* drain: pending works run on their CPU */
		while (m.pending)
			p22_run(&m, m.pend_cpu);
		CHECK(!m.req, "mode %d: no request left (%lx)", mode, m.req);
		CHECK(m.served == asked_bits,
		      "mode %d: every request served (%u of %u)", mode,
		      m.served, asked_bits);
		CHECK(m.max_at_once == 1, "mode %d: rounds at once %d", mode,
		      m.max_at_once);
	}
}

int main(void)
{
	test_default_equals_old();
	test_lim();
	test_bins_air();
	test_close();
	test_p17_bins();
	test_p17_air();
	test_p17_amsdu();
	test_p17_join();
	test_p17_sn();
	test_p17_status();
	test_p17b_zc();
	test_p18();
	test_p19();
	test_p20();
	test_p22();
	printf("%d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
