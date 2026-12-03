// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the length read of a receive buffer on a coherent device (J9
 * pass 14): ../src/brcmsmac/ac_rxlenx.c. Built and run at each compile of
 * the package (Makefile, Build/HostTest); by hand, from the package
 * directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_rxlenx.c hosttest/rxlen.c \
 *      -o /tmp/rxlen
 *   /tmp/rxlen
 *
 * Besides the plain functions, a model of one slot of the ring replays the
 * cases of the race: the core's write seen at once, seen late, lost on the
 * header line, a new frame whose header equals the last one, a giant's
 * continuation. Exit status 0 when every check passes.
 */
#include "ac_rxlenx.h"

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

static void hdr(u8 *h, unsigned int len, unsigned int tsf, unsigned int rs1)
{
	unsigned int k;

	memset(h, 0, AC_RXLENX_CMP);
	h[0] = len;
	h[1] = len >> 8;
	for (k = 4; k < 0x10; k++)		/* PhyRxStatus 0 to 5 */
		h[k] = k * 7 + len;
	h[0x10] = rs1;
	h[0x11] = rs1 >> 8;
	h[0x14] = tsf;
	h[0x15] = tsf >> 8;
	h[0x16] = 44;				/* RxChan */
}

static void test_state(void)
{
	u8 a[AC_RXLENX_CMP], b[AC_RXLENX_CMP];
	unsigned int k;

	hdr(a, 0, 0, 0);
	CHECK(brcms_ac_rxlenx_state(a, NULL) == AC_RXLENX_ZERO, "zero, zeroed slot");
	hdr(a, 1500, 100, 0);
	CHECK(brcms_ac_rxlenx_state(a, NULL) == AC_RXLENX_READY, "frame, zeroed slot");
	/* zeroed slot: an old header equal to itself is still a frame */
	CHECK(brcms_ac_rxlenx_state(a, NULL) == AC_RXLENX_READY, "no last");
	memcpy(b, a, sizeof(b));
	CHECK(brcms_ac_rxlenx_state(a, b) == AC_RXLENX_SAME, "same header");
	/* any one byte of the 24 makes it new */
	for (k = 0; k < AC_RXLENX_CMP; k++) {
		memcpy(b, a, sizeof(b));
		b[k] ^= 0x01;
		CHECK(brcms_ac_rxlenx_state(a, b) == AC_RXLENX_READY,
		      "byte %u differs", k);
	}
	/* only the 24 bytes are compared */
	{
		u8 x[32], y[32];

		hdr(x, 300, 5, 0);
		memcpy(y, x, AC_RXLENX_CMP);
		x[AC_RXLENX_CMP] = 1;
		y[AC_RXLENX_CMP] = 2;
		CHECK(brcms_ac_rxlenx_state(x, y) == AC_RXLENX_SAME,
		      "byte 24 not compared");
	}
	/* zero length wins over the comparison */
	hdr(a, 0, 7, 0);
	memcpy(b, a, sizeof(b));
	CHECK(brcms_ac_rxlenx_state(a, b) == AC_RXLENX_ZERO, "zero, same");
	hdr(b, 1500, 7, 0);
	CHECK(brcms_ac_rxlenx_state(a, b) == AC_RXLENX_ZERO, "zero, other");
	/* one byte of length not zero is a length */
	hdr(a, 0x100, 7, 0);
	CHECK(brcms_ac_rxlenx_state(a, NULL) == AC_RXLENX_READY, "length 256");
	hdr(a, 0x01, 7, 0);
	CHECK(brcms_ac_rxlenx_state(a, NULL) == AC_RXLENX_READY, "length 1");
}

static void test_odd(void)
{
	CHECK(!brcms_ac_rxlenx_odd(0), "0 is not odd (zero length apart)");
	CHECK(brcms_ac_rxlenx_odd(1), "1");
	CHECK(brcms_ac_rxlenx_odd(AC_RXLENX_MIN - 1), "MIN - 1");
	CHECK(!brcms_ac_rxlenx_odd(AC_RXLENX_MIN), "MIN");
	CHECK(!brcms_ac_rxlenx_odd(1500), "1500");
	CHECK(!brcms_ac_rxlenx_odd(2008), "a giant of 2 buffers");
	CHECK(!brcms_ac_rxlenx_odd(AC_RXLENX_MAX), "MAX");
	CHECK(brcms_ac_rxlenx_odd(AC_RXLENX_MAX + 1), "MAX + 1");
	CHECK(brcms_ac_rxlenx_odd(0xffff), "0xffff");
	CHECK(AC_RXLENX_MAX == 11462, "MAX value");
}

static void test_ring(void)
{
	const u64 N = AC_RXLENX_NATIVE_PA;
	const u64 SZ = 64 * 2048;

	CHECK(brcms_ac_rxlenx_ring(false, true, true, N, N + SZ, true) ==
	      AC_RXLENX_RING_NOTCOH, "not coherent first");
	CHECK(brcms_ac_rxlenx_ring(false, false, false, 0, 0, false) ==
	      AC_RXLENX_RING_NOTCOH, "not coherent, all else off");
	CHECK(brcms_ac_rxlenx_ring(true, false, true, N, N + SZ, true) ==
	      AC_RXLENX_RING_OFF, "param off");
	CHECK(brcms_ac_rxlenx_ring(true, true, false, N, N + SZ, true) ==
	      AC_RXLENX_RING_NOTLINEAR, "not linear");
	CHECK(brcms_ac_rxlenx_ring(true, true, true, 0x1000000, 0x1000000 + SZ,
				   true) == AC_RXLENX_RING_LOWPA, "low");
	CHECK(brcms_ac_rxlenx_ring(true, true, true, N - SZ / 2, N + SZ / 2,
				   true) == AC_RXLENX_RING_LOWPA, "across");
	CHECK(brcms_ac_rxlenx_ring(true, true, true, N + 0x100000, N, true) ==
	      AC_RXLENX_RING_LOWPA, "end before start");
	CHECK(brcms_ac_rxlenx_ring(true, true, true, N, N + SZ, false) ==
	      AC_RXLENX_RING_NOBCAST, "no broadcast");
	CHECK(brcms_ac_rxlenx_ring(true, true, true, N, N + SZ, true) ==
	      AC_RXLENX_RING_NOWRITE, "native");
	CHECK(brcms_ac_rxlenx_ring(true, true, true, 0xff000000ull,
				   0xff000000ull + SZ, true) ==
	      AC_RXLENX_RING_NOWRITE, "high native");
}

static void test_csum(void)
{
	unsigned int zc;
	int coh, nw;

	/* not coherent: as pass 13, whatever the rest */
	for (zc = 0; zc <= 2; zc++)
		for (nw = 0; nw <= 1; nw++) {
			CHECK(brcms_ac_rxlenx_csum(false, false, nw, zc) ==
			      AC_RXLENX_CSUM_OK, "not coherent zc %u nw %d", zc, nw);
			CHECK(brcms_ac_rxlenx_csum(true, false, nw, zc) ==
			      AC_RXLENX_CSUM_PROBE, "probe zc %u nw %d", zc, nw);
		}
	for (coh = 0; coh <= 1; coh++)
		CHECK(brcms_ac_rxlenx_csum(true, coh, true, 0) ==
		      AC_RXLENX_CSUM_PROBE, "probe first, coh %d", coh);
	CHECK(brcms_ac_rxlenx_csum(false, true, true, 0) == AC_RXLENX_CSUM_OK,
	      "coherent, unwritten, copy");
	CHECK(brcms_ac_rxlenx_csum(false, true, true, 1) == AC_RXLENX_CSUM_OK,
	      "coherent, unwritten, copy aligned");
	CHECK(brcms_ac_rxlenx_csum(false, true, false, 0) == AC_RXLENX_CSUM_ZERO,
	      "coherent, zeroed");
	CHECK(brcms_ac_rxlenx_csum(false, true, false, 1) == AC_RXLENX_CSUM_ZERO,
	      "coherent, zeroed, 1");
	CHECK(brcms_ac_rxlenx_csum(false, true, true, 2) == AC_RXLENX_CSUM_SKB,
	      "coherent, skbs");
	CHECK(brcms_ac_rxlenx_csum(false, true, false, 2) == AC_RXLENX_CSUM_SKB,
	      "coherent, skbs, zeroed");
	/* J9 pass 15: the pool runs only with the unwritten ring */
	CHECK(brcms_ac_rxlenx_csum(false, true, true, 3) == AC_RXLENX_CSUM_OK,
	      "coherent, pool");
	CHECK(brcms_ac_rxlenx_csum(false, true, false, 3) == AC_RXLENX_CSUM_ZERO,
	      "coherent, pool without the unwritten ring");
	CHECK(brcms_ac_rxlenx_csum(true, true, true, 3) == AC_RXLENX_CSUM_PROBE,
	      "pool, probe");
	CHECK(brcms_ac_rxlenx_csum(false, false, false, 3) == AC_RXLENX_CSUM_OK,
	      "pool asked, not coherent (refused: copy, as before)");
	/* J9 pass 23: bodies as fragments, the same conditions as 3 */
	CHECK(brcms_ac_rxlenx_csum(false, true, true, 4) == AC_RXLENX_CSUM_OK,
	      "coherent, pool of fragments");
	CHECK(brcms_ac_rxlenx_csum(false, true, false, 4) == AC_RXLENX_CSUM_ZERO,
	      "coherent, pool of fragments without the unwritten ring");
	CHECK(brcms_ac_rxlenx_csum(true, true, true, 4) == AC_RXLENX_CSUM_PROBE,
	      "pool of fragments, probe");
}

/* J9 pass 15: decision, layout and route of the receive pool */
static void test_pool(void)
{
	int pr, coh, nw, lay;
	unsigned int sh;

	for (pr = 0; pr <= 1; pr++)
		for (coh = 0; coh <= 1; coh++)
			for (nw = 0; nw <= 1; nw++)
				for (lay = 0; lay <= 1; lay++) {
					enum brcms_ac_rxlenx_pool w =
						brcms_ac_rxlenx_pool(pr, coh, nw, lay);
					enum brcms_ac_rxlenx_pool e =
						pr ? AC_RXLENX_POOL_PROBE :
						!coh ? AC_RXLENX_POOL_NOTCOH :
						!nw ? AC_RXLENX_POOL_RING :
						!lay ? AC_RXLENX_POOL_LAYOUT :
						AC_RXLENX_POOL_ON;

					CHECK(w == e, "pool %d %d %d %d: %d", pr,
					      coh, nw, lay, w);
				}
	for (sh = 0; sh < AC_RXLENX_POOL_N; sh++)
		CHECK(brcms_ac_rxlenx_pool_name[sh] != NULL, "pool name %u", sh);

	/* 4 KiB page, skb_shared_info of 320 (ARM, SKB_DATA_ALIGN to 64) */
	CHECK(brcms_ac_rxlenx_pool_layout(4096, 320, AC_RXLENX_POOL_HR, 2048,
					  AC_RXLENX_POOL_ALIGN),
	      "layout of the driver");
	CHECK(AC_RXLENX_POOL_HR % AC_RXLENX_POOL_ALIGN == 0, "HR aligned");
	CHECK(brcms_ac_rxlenx_pool_layout(4096, 384, 128, 2048, 64), "shinfo 384");
	CHECK(brcms_ac_rxlenx_pool_layout(4096, 4096 - 2176, 128, 2048, 64),
	      "shinfo right after the zone");
	CHECK(!brcms_ac_rxlenx_pool_layout(4096, 4096 - 2176 + 1, 128, 2048, 64),
	      "shinfo one byte into the last line of the zone");
	CHECK(!brcms_ac_rxlenx_pool_layout(4096, 4096 - 2176 + 64, 128, 2048, 64),
	      "shinfo over the zone");
	CHECK(!brcms_ac_rxlenx_pool_layout(4096, 320, 100, 2048, 64),
	      "zone not on a line");
	CHECK(!brcms_ac_rxlenx_pool_layout(4096, 320, 128, 2000, 64),
	      "zone end not on a line");
	CHECK(!brcms_ac_rxlenx_pool_layout(4096, 320, 128, 2048, 48),
	      "align not a power of 2");
	CHECK(!brcms_ac_rxlenx_pool_layout(4096, 320, 128, 2048, 0), "align 0");
	CHECK(!brcms_ac_rxlenx_pool_layout(2048, 320, 128, 2048, 64),
	      "page too small");
	CHECK(!brcms_ac_rxlenx_pool_layout(4096, 4096, 0, 64, 64),
	      "shinfo the whole page");
	CHECK(brcms_ac_rxlenx_pool_layout(4096, 320, 0, 2048, 64), "HR 0");

	/* route: monitor first, A-MSDU pieces to the A-MSDU code, short copied */
	CHECK(brcms_ac_rxlenx_pool_route(1500, false, false) ==
	      AC_RXLENX_ROUTE_UP, "1500 up");
	CHECK(brcms_ac_rxlenx_pool_route(AC_RXLENX_POOL_COPYMAX, false, false) ==
	      AC_RXLENX_ROUTE_UP, "COPYMAX up");
	CHECK(brcms_ac_rxlenx_pool_route(AC_RXLENX_POOL_COPYMAX - 1, false,
					 false) == AC_RXLENX_ROUTE_SHORT,
	      "COPYMAX - 1 short");
	CHECK(brcms_ac_rxlenx_pool_route(-10, false, false) ==
	      AC_RXLENX_ROUTE_SHORT, "negative short");
	CHECK(brcms_ac_rxlenx_pool_route(40, true, false) == AC_RXLENX_ROUTE_UP,
	      "short A-MSDU piece to the A-MSDU code");
	CHECK(brcms_ac_rxlenx_pool_route(1500, false, true) ==
	      AC_RXLENX_ROUTE_MONITOR, "monitor");
	CHECK(brcms_ac_rxlenx_pool_route(1500, true, true) ==
	      AC_RXLENX_ROUTE_MONITOR, "monitor A-MSDU");
}

/*
 * Model of one slot: mem = the buffer as the CPU reads it, last = header
 * kept. take() runs the wait of ac_rx_len_nowr with a write of the core
 * that becomes visible after `late` steps (never if late < 0).
 */
struct slot {
	u8 mem[64];
	u8 last[AC_RXLENX_CMP];
	u8 pending[64];
	int late;
	unsigned int stale, zero, waited;
};

static void tick(struct slot *s, unsigned int t)
{
	if (s->late >= 0 && (int)t == s->late)
		memcpy(s->mem, s->pending, sizeof(s->mem));
}

/* returns the length, 0 when dropped */
static unsigned int take(struct slot *s)
{
	enum brcms_ac_rxlenx_state st;
	u8 h[AC_RXLENX_CMP];
	unsigned int t;

	tick(s, 0);
	memcpy(h, s->mem, AC_RXLENX_CMP);
	st = brcms_ac_rxlenx_state(h, s->last);
	for (t = 0; st != AC_RXLENX_READY && t < 200; t++) {
		tick(s, t + 1);
		memcpy(h, s->mem, AC_RXLENX_CMP);
		st = brcms_ac_rxlenx_state(h, s->last);
	}
	if (t)
		s->waited++;
	if (st == AC_RXLENX_SAME) {
		s->stale++;
		return 0;
	}
	memcpy(s->last, h, AC_RXLENX_CMP);
	if (st == AC_RXLENX_ZERO) {
		s->zero++;
		return 0;
	}
	return h[0] | h[1] << 8;
}

static void post(struct slot *s, unsigned int len, unsigned int tsf, int late)
{
	hdr(s->pending, len, tsf, 0);
	memset(s->pending + AC_RXLENX_CMP, 0xa5, sizeof(s->pending) -
	       AC_RXLENX_CMP);
	s->late = late;
}

static void test_slot(void)
{
	struct slot s;
	unsigned int l;

	memset(&s, 0, sizeof(s));	/* fresh ring: zeros, kept as last */
	post(&s, 1500, 10, 0);
	l = take(&s);
	CHECK(l == 1500 && !s.waited, "seen at once: %u", l);
	post(&s, 1500, 20, 5);		/* same length, later TSF, seen late */
	l = take(&s);
	CHECK(l == 1500 && s.waited == 1 && !s.stale, "seen late: %u", l);
	post(&s, 800, 30, -1);		/* header line lost: old header stays */
	l = take(&s);
	CHECK(l == 0 && s.stale == 1, "lost header line: %u stale %u", l,
	      s.stale);
	CHECK(s.last[0] == (1500 & 0xff) && s.last[0x14] == 20,
	      "last header kept after a loss");
	post(&s, 800, 40, 0);		/* next frame on the slot */
	l = take(&s);
	CHECK(l == 800 && s.stale == 1, "after a loss: %u", l);
	post(&s, 800, 40, 0);		/* header equal in every byte */
	l = take(&s);
	CHECK(l == 0 && s.stale == 2, "identical header dropped: %u", l);
	post(&s, 800, 40, 199);		/* late but within the wait */
	s.mem[0x14] = 41;		/* (memory not the last header) */
	l = take(&s);
	CHECK(l == 800, "differs at once: %u", l);
	post(&s, 900, 50, 200);		/* seen at the last step */
	l = take(&s);
	CHECK(l == 900, "last step: %u", l);
	post(&s, 900, 60, 201);		/* too late */
	l = take(&s);
	CHECK(l == 0 && s.stale == 3, "too late: %u", l);
	/* the core writes a zero length (never seen): zero, kept */
	post(&s, 0, 70, 0);
	l = take(&s);
	CHECK(l == 0 && s.zero == 1 && s.stale == 3, "zero: %u", l);
	post(&s, 0, 70, 0);
	l = take(&s);
	CHECK(l == 0 && s.zero == 2, "zero again is zero, not stale");
	/* a giant's continuation: body bytes become the last header */
	memset(s.mem, 0x5a, sizeof(s.mem));
	memcpy(s.last, s.mem, AC_RXLENX_CMP);
	post(&s, 1400, 80, 0);
	l = take(&s);
	CHECK(l == 1400, "after a continuation: %u", l);

	/*
	 * J9 pass 15: a pool page enters the slot: zero written and cleaned,
	 * its header kept as the last (old bytes after the zero length)
	 */
	memset(s.mem, 0x77, sizeof(s.mem));
	s.mem[0] = s.mem[1] = s.mem[2] = s.mem[3] = 0;
	memcpy(s.last, s.mem, AC_RXLENX_CMP);
	s.zero = s.stale = 0;
	post(&s, 1500, 90, 3);
	l = take(&s);
	CHECK(l == 1500 && !s.zero && !s.stale, "pool page, seen late: %u", l);
	/* the same page posted again in place, nothing written */
	post(&s, 1500, 100, 0);
	l = take(&s);
	CHECK(l == 1500 && !s.stale, "pool page in place: %u", l);
	/* a fresh page whose write is lost: zero length, not stale */
	memset(s.mem, 0x33, sizeof(s.mem));
	s.mem[0] = s.mem[1] = s.mem[2] = s.mem[3] = 0;
	memcpy(s.last, s.mem, AC_RXLENX_CMP);
	post(&s, 1500, 110, -1);
	l = take(&s);
	CHECK(l == 0 && s.zero == 1 && !s.stale, "pool page, write lost: zero");
	/* a fresh page whose old bytes equal a frame header: never READY */
	hdr(s.mem, 1500, 120, 0);
	s.mem[0] = s.mem[1] = 0;
	memcpy(s.last, s.mem, AC_RXLENX_CMP);
	CHECK(brcms_ac_rxlenx_state(s.mem, s.last) == AC_RXLENX_ZERO,
	      "pool page, zeroed old header waits");
}

int main(void)
{
	test_state();
	test_odd();
	test_ring();
	test_csum();
	test_pool();
	test_slot();
	printf("%d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
