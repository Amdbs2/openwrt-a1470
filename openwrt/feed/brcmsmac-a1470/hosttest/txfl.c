// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the plain part of J9 pass 27: ../src/brcmsmac/ac_txflx.c
 * (with ac_txpushx.c for the thresholds of the ring and the walk of the
 * subframes). Built and run at each compile of the package (Makefile,
 * Build/HostTest); by hand, from the package directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_txflx.c \
 *      src/brcmsmac/ac_txpushx.c hosttest/txfl.c -o /tmp/txfl
 *   /tmp/txfl
 *
 * 1. The cut of a frame into segments: head, then one segment per buffer of
 *    its frag_list; lengths (head, total); each cause of the copy.
 * 2. Room in the ring: the whole frame under the refusal threshold, never
 *    past the ring; two segments as the frame of the transmit probe.
 * 3. The two words of each descriptor of a frame, at every place of the
 *    ring (end of table on the last slot).
 * 4. A model of the ring, posted and taken back as ac_xmit and ac_ring_take
 *    do it, with random frames, at random fill levels and around the
 *    threshold (a ring nearly full): every mapping undone once with its
 *    length, the descriptors read by a model of the DMA give back the
 *    frames in order with their bytes, the slots all handed back.
 * 5. The walk of the subframes (C1 of clean-room spec 38) over segments laid out as
 *    mac80211 lays out an A-MSDU (padding at the front of each buffer of
 *    the list).
 * Exit status 0 when every check passes.
 */
#include "ac_txflx.h"
#include "ac_txpushx.h"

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

#define NDESC	256

static u32 rng = 0x2701u;

static u32 rnd(void)
{
	rng ^= rng << 13;
	rng ^= rng >> 17;
	rng ^= rng << 5;
	return rng;
}

static void in_set(struct brcms_ac_txflx_in *in, u32 head, unsigned int n,
		   const u32 *cl)
{
	unsigned int k;

	memset(in, 0, sizeof(*in));
	in->head_len = head;
	in->len = head;
	in->nchild = n;
	for (k = 0; k < n; k++) {
		if (k < AC_TXFLX_SEG_MAX)
			in->clen[k] = cl[k];
		in->len += cl[k];
	}
}

/* 1. ---------------------------------------------------------------------- */
static void test_plan(void)
{
	struct brcms_ac_txflx_in in;
	u32 cl[40];
	u16 sl[AC_TXFLX_SEG_MAX];
	unsigned int n, k, ns;
	enum brcms_ac_txflx_why w;

	/* no list: one segment */
	in_set(&in, 1500, 0, cl);
	w = brcms_ac_txflx_plan(&in, 16, sl, &n);
	CHECK(w == AC_TXFLX_OK && n == 1 && sl[0] == 1500, "linear: %d %u", w, n);

	/* the A-MSDU of ac_amsdu_tx=1: head (first subframe), one buffer */
	cl[0] = 2 + 14 + 1500;
	in_set(&in, 128 + 26 + 8 + 14 + 1500, 1, cl);
	w = brcms_ac_txflx_plan(&in, 16, sl, &n);
	CHECK(w == AC_TXFLX_OK && n == 2, "two subframes: %d %u", w, n);
	CHECK(sl[0] == in.head_len && sl[1] == cl[0] &&
	      (u32)sl[0] + sl[1] == in.len, "lengths %u %u, total %u", sl[0],
	      sl[1], in.len);

	/* 1 to 39 buffers on the list: OK up to 15 (16 segments), then NSEG */
	for (ns = 1; ns < 40; ns++) {
		for (k = 0; k < ns; k++)
			cl[k] = 100 + k;
		in_set(&in, 300, ns, cl);
		w = brcms_ac_txflx_plan(&in, AC_TXFLX_SEG_MAX, sl, &n);
		if (ns + 1 <= AC_TXFLX_SEG_MAX) {
			u32 sum = 0;

			CHECK(w == AC_TXFLX_OK && n == ns + 1, "%u buffers: %d %u",
			      ns, w, n);
			for (k = 0; k < n; k++)
				sum += sl[k];
			CHECK(sum == in.len, "%u buffers: sum %u, len %u", ns, sum,
			      in.len);
		} else {
			CHECK(w == AC_TXFLX_NSEG && n == 1, "%u buffers: %d %u",
			      ns, w, n);
		}
		/* a smaller bound asked */
		w = brcms_ac_txflx_plan(&in, 4, sl, &n);
		CHECK((ns + 1 <= 4) == (w == AC_TXFLX_OK), "bound 4, %u buffers: %d",
		      ns, w);
	}
	/* bounds clamped: 0 -> 2, 99 -> 16 */
	cl[0] = 10;
	cl[1] = 10;
	in_set(&in, 50, 1, cl);
	CHECK(brcms_ac_txflx_plan(&in, 0, sl, &n) == AC_TXFLX_OK && n == 2,
	      "bound 0 reads as 2");
	in_set(&in, 50, 2, cl);
	CHECK(brcms_ac_txflx_plan(&in, 0, sl, &n) == AC_TXFLX_NSEG && n == 1,
	      "bound 0: 3 segments refused");
	for (k = 0; k < 16; k++)
		cl[k] = 64;
	in_set(&in, 64, 16, cl);
	CHECK(brcms_ac_txflx_plan(&in, 99, sl, &n) == AC_TXFLX_NSEG,
	      "bound 99 reads as 16");

	/* causes */
	cl[0] = 700;
	cl[1] = 700;
	in_set(&in, 300, 2, cl);
	in.cnonlin[1] = true;
	CHECK(brcms_ac_txflx_plan(&in, 16, sl, &n) == AC_TXFLX_NONLIN && n == 1,
	      "buffer with page fragments");
	in_set(&in, 300, 2, cl);
	in.head_frags = true;
	CHECK(brcms_ac_txflx_plan(&in, 16, sl, &n) == AC_TXFLX_NONLIN,
	      "head with page fragments");
	in_set(&in, 300, 2, cl);
	in.len += 1;
	CHECK(brcms_ac_txflx_plan(&in, 16, sl, &n) == AC_TXFLX_LEN,
	      "lengths that do not add up");
	cl[1] = 0;
	in_set(&in, 300, 2, cl);
	CHECK(brcms_ac_txflx_plan(&in, 16, sl, &n) == AC_TXFLX_LEN,
	      "empty buffer");
	cl[1] = 0x8000;
	in_set(&in, 300, 2, cl);
	CHECK(brcms_ac_txflx_plan(&in, 16, sl, &n) == AC_TXFLX_LEN,
	      "buffer over the byte count");
	cl[1] = 0x7fff;
	in_set(&in, 300, 2, cl);
	CHECK(brcms_ac_txflx_plan(&in, 16, sl, &n) == AC_TXFLX_OK && n == 3 &&
	      sl[2] == 0x7fff, "buffer at the byte count");
	cl[1] = 700;
	in_set(&in, 0, 2, cl);
	CHECK(brcms_ac_txflx_plan(&in, 16, sl, &n) == AC_TXFLX_LEN,
	      "empty head");
	in_set(&in, 0x8000, 2, cl);
	CHECK(brcms_ac_txflx_plan(&in, 16, sl, &n) == AC_TXFLX_LEN,
	      "head over the byte count");
	/* too many buffers outranks a non-linear one past the bound */
	for (k = 0; k < 20; k++)
		cl[k] = 100;
	in_set(&in, 100, 20, cl);
	in.cnonlin[3] = true;
	CHECK(brcms_ac_txflx_plan(&in, 16, sl, &n) == AC_TXFLX_NSEG,
	      "20 buffers, one non-linear");
	for (k = 0; k < AC_TXFLX_N; k++)
		CHECK(brcms_ac_txflx_why_name[k] && brcms_ac_txflx_why_name[k][0],
		      "name of cause %u", k);
}

/* 2. ---------------------------------------------------------------------- */
static void test_fits(void)
{
	unsigned int depth, used, nseg, lim, r, rl[2];
	bool f;

	for (depth = 0; depth <= 300; depth++) {
		lim = brcms_ac_txpx_lim((int)depth, NDESC, true);
		rl[0] = lim;
		rl[1] = NDESC - 2;	/* ac_tx_nostop, a frame of .tx */
		for (r = 0; r < 2; r++)
			for (used = 0; used < NDESC; used++)
				for (nseg = 1; nseg <= AC_TXFLX_SEG_MAX; nseg++) {
					f = brcms_ac_txflx_fits(used, rl[r], nseg,
								NDESC);
					CHECK(f == (used + nseg <= rl[r] + 1),
					      "depth %u, rlim %u, used %u, nseg %u: %d",
					      depth, rl[r], used, nseg, f);
					if (f) {
						CHECK(used + nseg <= NDESC - 1,
						      "past the ring: used %u nseg %u",
						      used, nseg);
						CHECK(!brcms_ac_txpx_refuse(used, rl[r]),
						      "fits but refused: %u %u",
						      used, rl[r]);
					}
					if (nseg == 1)
						CHECK(f == !brcms_ac_txpx_refuse(used, rl[r]),
						      "one segment = not refused: %u %u",
						      used, rl[r]);
					if (nseg == 2 && r == 0)
						CHECK(f == brcms_ac_txpx_two(used, lim),
						      "two segments = probe rule: %u %u",
						      used, lim);
				}
	}
	CHECK(!brcms_ac_txflx_fits(0, 10, 0, NDESC), "no segment");
	/* a threshold past the ring never lets a frame wrap */
	CHECK(!brcms_ac_txflx_fits(250, 300, 6, NDESC), "wrap");
	CHECK(brcms_ac_txflx_fits(250, 300, 5, NDESC), "last slot kept free");
	/* the round stops at the depth: two segments always fit before it */
	for (depth = AC_TXPX_DEPTH_MIN; depth <= NDESC - 2; depth++) {
		lim = brcms_ac_txpx_lim((int)depth, NDESC, true);
		for (used = 0; used < lim; used++)
			CHECK(brcms_ac_txflx_fits(used, lim, 2, NDESC),
			      "depth %u, used %u: two segments under the stop",
			      depth, used);
	}
}

/* 3. ---------------------------------------------------------------------- */
static void test_desc(void)
{
	unsigned int nseg, i, k, slot, sof, eof, ioc;
	u32 c;

	for (nseg = 1; nseg <= AC_TXFLX_SEG_MAX; nseg++)
		for (i = 0; i < NDESC; i++) {
			sof = eof = ioc = 0;
			for (k = 0; k < nseg; k++) {
				slot = brcms_ac_txflx_slot(i, k, NDESC);
				CHECK(slot == (i + k) % NDESC, "slot");
				c = brcms_ac_txflx_ctrl1(k, nseg, slot, NDESC);
				sof += !!(c & AC_TXFLX_DD_SOF);
				eof += !!(c & AC_TXFLX_DD_EOF);
				ioc += !!(c & AC_TXFLX_DD_IOC);
				CHECK(!(c & AC_TXFLX_DD_SOF) == (k != 0),
				      "SOF on segment %u of %u", k, nseg);
				CHECK(!(c & AC_TXFLX_DD_EOF) == (k != nseg - 1),
				      "EOF on segment %u of %u", k, nseg);
				CHECK(!!(c & AC_TXFLX_DD_EOT) == (slot == NDESC - 1),
				      "EOT at slot %u", slot);
				CHECK(!(c & ~(AC_TXFLX_DD_SOF | AC_TXFLX_DD_EOF |
					      AC_TXFLX_DD_IOC | AC_TXFLX_DD_EOT)),
				      "other bits %08x", c);
			}
			CHECK(sof == 1 && eof == 1 && ioc == 1,
			      "nseg %u at %u: %u %u %u", nseg, i, sof, eof, ioc);
			CHECK(brcms_ac_txflx_slot(i, nseg, NDESC) == (i + nseg) % NDESC,
			      "next out");
		}
	/* the one-descriptor frame of before: 0xE0000000, | EOT at the end */
	CHECK(brcms_ac_txflx_ctrl1(0, 1, 5, NDESC) == 0xe0000000u, "one");
	CHECK(brcms_ac_txflx_ctrl1(0, 1, NDESC - 1, NDESC) == 0xf0000000u,
	      "one at the end");
	/* the 17b form: SOF alone, then EOF | IOC on the last */
	CHECK(brcms_ac_txflx_ctrl1(0, 2, 7, NDESC) == AC_TXFLX_DD_SOF, "17b 0");
	CHECK(brcms_ac_txflx_ctrl1(1, 2, 8, NDESC) ==
	      (AC_TXFLX_DD_EOF | AC_TXFLX_DD_IOC), "17b 1");
	CHECK(brcms_ac_txflx_ctrl2(0x12345) == 0x2345, "byte count masked");
	CHECK(brcms_ac_txflx_ctrl2(3000) == 3000, "byte count");
	CHECK(brcms_ac_txflx_slots(0) == 1 && brcms_ac_txflx_slots(1) == 1 &&
	      brcms_ac_txflx_slots(5) == 5, "slots taken back");
	CHECK(brcms_ac_txflx_bin(2) == 0 && brcms_ac_txflx_bin(3) == 1 &&
	      brcms_ac_txflx_bin(4) == 2 && brcms_ac_txflx_bin(5) == 3 &&
	      brcms_ac_txflx_bin(16) == 3 && brcms_ac_txflx_bin(1) == 0,
	      "bins");
}

/* 4. ---------------------------------------------------------------------- */

/* A mapping: a frame id and a segment, its length; live until undone */
struct map {
	u32 id;
	u16 seg;
	u32 len;
	bool live;
};

#define NMAP	(NDESC * 4)

struct ring {
	u32 ctrl1[NDESC], ctrl2[NDESC];
	u32 addr[NDESC];		/* index into maps */
	u32 skb[NDESC];			/* frame id on its first slot, 0 else */
	u8 nseg[NDESC], fl[NDESC];
	u16 slen[NDESC];
	u32 headlen[NDESC];		/* skb_headlen at the take */
	unsigned int in, out;
	struct map maps[NMAP];
	unsigned int nmap_live;
	/* frames posted, in order, for the DMA model */
	u32 q_id[NDESC], q_len[NDESC];
	unsigned int q_in, q_out;
	unsigned int copies, refused, posted_fl, posted_lin;
};

static u32 map_new(struct ring *r, u32 id, u16 seg, u32 len)
{
	unsigned int k;

	for (k = 0; k < NMAP; k++)
		if (!r->maps[k].live) {
			r->maps[k] = (struct map){ id, seg, len, true };
			r->nmap_live++;
			return k;
		}
	CHECK(0, "out of mappings");
	return 0;
}

static void map_undo(struct ring *r, u32 a, u32 id, u32 len)
{
	CHECK(a < NMAP && r->maps[a].live, "mapping %u undone twice", a);
	if (a >= NMAP || !r->maps[a].live)
		return;
	CHECK(r->maps[a].id == id, "mapping of frame %u undone by frame %u",
	      r->maps[a].id, id);
	CHECK(r->maps[a].len == len, "mapping of %u bytes undone with %u",
	      r->maps[a].len, len);
	r->maps[a].live = false;
	r->nmap_live--;
}

static unsigned int ring_used(const struct ring *r)
{
	return (r->out + NDESC - r->in) % NDESC;
}

/*
 * The post of ac_xmit for a frame described by in (room bytes of prefix
 * and microcode header pushed on its head): plan (copy if not OK), then
 * under the lock the refusal, the fit (copy and again), the mappings and
 * the descriptors. Returns 1 posted, 0 refused.
 */
static int post(struct ring *r, u32 id, struct brcms_ac_txflx_in *in,
		u32 room, unsigned int rlim)
{
	u16 sl[AC_TXFLX_SEG_MAX];
	unsigned int nseg, used, i, k, j;
	u32 a[AC_TXFLX_SEG_MAX], headlen;

	if (brcms_ac_txflx_plan(in, AC_TXFLX_SEG_MAX, sl, &nseg) != AC_TXFLX_OK) {
		nseg = 1;
		in->nchild = 0;		/* skb_linearize */
		in->head_len = in->len;
		in->head_frags = false;
		r->copies++;
	}
	in->head_len += room;		/* skb_push of the prefix and header */
	in->len += room;
relock:
	used = ring_used(r);
	if (brcms_ac_txpx_refuse(used, rlim)) {
		r->refused++;
		return 0;
	}
	if (nseg > 1 && !brcms_ac_txflx_fits(used, rlim, nseg, NDESC)) {
		nseg = 1;
		in->nchild = 0;
		in->head_len = in->len;
		r->copies++;
		goto relock;
	}
	i = r->out;
	headlen = in->head_len;
	a[0] = map_new(r, id, 0, headlen);
	for (k = 1; k < nseg; k++)
		a[k] = map_new(r, id, k, in->clen[k - 1]);
	r->skb[i] = id;
	r->nseg[i] = 0;
	r->fl[i] = 0;
	r->headlen[i] = headlen;
	if (nseg > 1) {
		for (k = 1; k < nseg; k++) {
			j = brcms_ac_txflx_slot(i, k, NDESC);
			r->skb[j] = 0;
			r->nseg[j] = 0;
			r->fl[j] = 0;
			r->slen[j] = (u16)in->clen[k - 1];
			r->addr[j] = a[k];
			r->ctrl2[j] = brcms_ac_txflx_ctrl2(in->clen[k - 1]);
			r->ctrl1[j] = brcms_ac_txflx_ctrl1(k, nseg, j, NDESC);
		}
		r->nseg[i] = (u8)nseg;
		r->fl[i] = 1;
		r->posted_fl++;
	} else {
		r->posted_lin++;
	}
	r->addr[i] = a[0];
	r->ctrl2[i] = brcms_ac_txflx_ctrl2(headlen);
	r->ctrl1[i] = brcms_ac_txflx_ctrl1(0, nseg, i, NDESC);
	r->out = brcms_ac_txflx_slot(i, nseg, NDESC);
	CHECK(ring_used(r) <= NDESC - 1 && ring_used(r) == used + nseg,
	      "used %u after %u + %u", ring_used(r), used, nseg);
	r->q_id[r->q_out % NDESC] = id;
	r->q_len[r->q_out % NDESC] = in->len;
	r->q_out++;
	return 1;
}

/*
 * The DMA engine: from in, one frame from a start of frame to an end of
 * frame, its bytes the sum of the byte counts; compared with the oldest
 * frame posted. Returns the descriptors it read.
 */
static unsigned int dma_frame(const struct ring *r, unsigned int at, u32 id,
			      u32 len)
{
	unsigned int n = 0, s = at;
	u32 sum = 0, c;

	for (;;) {
		c = r->ctrl1[s];
		CHECK(!!(c & AC_TXFLX_DD_SOF) == (n == 0),
		      "frame %u: SOF at descriptor %u", id, n);
		CHECK(!!(c & AC_TXFLX_DD_EOT) == (s == NDESC - 1), "EOT at %u", s);
		sum += r->ctrl2[s] & AC_TXFLX_DD_LEN;
		CHECK(r->maps[r->addr[s]].live && r->maps[r->addr[s]].id == id &&
		      r->maps[r->addr[s]].seg == n &&
		      r->maps[r->addr[s]].len == (r->ctrl2[s] & AC_TXFLX_DD_LEN),
		      "frame %u: descriptor %u points at its segment", id, n);
		n++;
		if (c & AC_TXFLX_DD_EOF) {
			CHECK(c & AC_TXFLX_DD_IOC, "IOC with EOF");
			break;
		}
		CHECK(n < AC_TXFLX_SEG_MAX, "frame %u: no EOF", id);
		if (n >= AC_TXFLX_SEG_MAX)
			break;
		s = (s + 1) % NDESC;
	}
	CHECK(sum == len, "frame %u: %u bytes read, %u posted", id, sum, len);
	return n;
}

/* The take of ac_ring_take, after the DMA model read the frame */
static void take(struct ring *r)
{
	unsigned int i = r->in, n, k, j, nd;
	u32 id = r->skb[i];

	CHECK(r->q_in < r->q_out, "take of an empty ring");
	CHECK(id == r->q_id[r->q_in % NDESC], "frame %u taken, %u expected", id,
	      r->q_id[r->q_in % NDESC]);
	nd = dma_frame(r, i, id, r->q_len[r->q_in % NDESC]);
	r->q_in++;
	r->skb[i] = 0;
	if (r->nseg[i] > 1) {
		n = brcms_ac_txflx_slots(r->nseg[i]);
		CHECK(r->fl[i], "frame on its list");
		map_undo(r, r->addr[i], id, r->headlen[i]);
		for (k = 1; k < n; k++) {
			j = brcms_ac_txflx_slot(i, k, NDESC);
			CHECK(!r->skb[j], "slot %u of a segment holds a frame", j);
			map_undo(r, r->addr[j], id, r->slen[j]);
		}
		r->nseg[i] = 0;
		r->fl[i] = 0;
		r->in = brcms_ac_txflx_slot(i, n, NDESC);
	} else {
		n = 1;
		map_undo(r, r->addr[i], id, r->headlen[i]);
		r->in = (i + 1) % NDESC;
	}
	CHECK(n == nd, "frame %u: %u slots taken back, %u descriptors", id, n,
	      nd);
}

/* A random frame: linear, or an A-MSDU on a list, sometimes not fit */
static void rand_frame(struct brcms_ac_txflx_in *in)
{
	unsigned int n, k, kind = rnd() % 16;
	u32 cl[AC_TXFLX_SEG_MAX + 8];

	if (kind < 4) {
		in_set(in, 40 + rnd() % 2300, 0, cl);
		return;
	}
	n = kind < 12 ? 1 + rnd() % 3 :		/* 2 to 4 subframes */
	    kind < 15 ? 4 + rnd() % 12 :	/* 5 to 16 */
	    16 + rnd() % 8;			/* too many */
	for (k = 0; k < n && k < AC_TXFLX_SEG_MAX + 8; k++)
		cl[k] = 1 + rnd() % 1600;
	in_set(in, 26 + 8 + 14 + rnd() % 1600, n, cl);
	if (n <= AC_TXFLX_SEG_MAX && rnd() % 64 == 0)
		in->cnonlin[rnd() % n] = true;
	if (rnd() % 256 == 0)
		in->head_frags = true;
}

static void test_ring(void)
{
	static struct ring r;
	struct brcms_ac_txflx_in in;
	unsigned int step, depth, lim, rlim, burst, k;
	u32 id = 1;
	int posted;

	for (depth = 8; depth <= NDESC - 2; depth += 37) {
		memset(&r, 0, sizeof(r));
		lim = brcms_ac_txpx_lim((int)depth, NDESC, true);
		for (step = 0; step < 60000; step++) {
			/* a burst of posts: a round up to the stop, or .tx */
			burst = 1 + rnd() % 24;
			rlim = rnd() % 8 ? lim : NDESC - 2;
			for (k = 0; k < burst; k++) {
				if (rlim == lim &&
				    brcms_ac_txpx_stop(ring_used(&r), lim))
					break;	/* the queue is stopped */
				rand_frame(&in);
				posted = post(&r, id, &in, 128, rlim);
				if (posted)
					id = id + 1 ? id + 1 : 1;
			}
			/* statuses: some of the oldest frames */
			burst = rnd() % 20;
			for (k = 0; k < burst && r.in != r.out; k++)
				take(&r);
		}
		while (r.in != r.out)
			take(&r);
		CHECK(r.nmap_live == 0, "depth %u: %u mappings left", depth,
		      r.nmap_live);
		CHECK(r.q_in == r.q_out, "depth %u: frames left", depth);
		CHECK(r.posted_fl > 1000 && r.posted_lin > 1000 && r.copies > 100,
		      "depth %u: mix %u on lists, %u linear, %u copies",
		      depth, r.posted_fl, r.posted_lin, r.copies);
	}

	/* a ring nearly full: each fill level against each segment count */
	for (depth = 8; depth <= NDESC - 2; depth += 1) {
		unsigned int fill, nseg;

		lim = brcms_ac_txpx_lim((int)depth, NDESC, true);
		for (fill = lim > 20 ? lim - 20 : 0; fill <= lim + 1; fill++)
			for (nseg = 2; nseg <= AC_TXFLX_SEG_MAX; nseg++) {
				u32 cl[AC_TXFLX_SEG_MAX];
				unsigned int c0;

				memset(&r, 0, sizeof(r));
				/* start anywhere in the ring: wrap included */
				r.in = r.out = rnd() % NDESC;
				in_set(&in, 300, 0, cl);
				for (k = 0; k < fill; k++) {
					in_set(&in, 300, 0, cl);
					post(&r, id++, &in, 0, NDESC - 2);
				}
				for (k = 0; k + 1 < nseg; k++)
					cl[k] = 200 + k;
				in_set(&in, 400, nseg - 1, cl);
				c0 = r.copies;
				posted = post(&r, id++, &in, 128, lim);
				if (fill >= lim + 1) {
					CHECK(!posted, "fill %u lim %u: refused", fill,
					      lim);
				} else if (fill + nseg <= lim + 1) {
					CHECK(posted && r.copies == c0 &&
					      ring_used(&r) == fill + nseg,
					      "fill %u lim %u nseg %u: on its list",
					      fill, lim, nseg);
				} else {
					CHECK(posted && r.copies == c0 + 1 &&
					      ring_used(&r) == fill + 1,
					      "fill %u lim %u nseg %u: made linear",
					      fill, lim, nseg);
				}
				while (r.in != r.out)
					take(&r);
				CHECK(r.nmap_live == 0, "mappings left");
			}
	}
}

/* 5. ---------------------------------------------------------------------- */

/*
 * An A-MSDU laid out as mac80211 does it (net/mac80211/tx.c,
 * ieee80211_amsdu_aggregate): segment 0 holds the header of the first
 * subframe and its MSDU; each buffer of the list the padding of the
 * previous subframe (so that the subframe before ends on 4 counted from the
 * first header), the header of its own subframe, its MSDU.
 */
static void test_walk(void)
{
	static u8 buf[AC_TXFLX_SEG_MAX][2100];
	const u8 *seg[AC_TXFLX_SEG_MAX];
	u32 sll[AC_TXFLX_SEG_MAX], len, pad, msdu;
	u16 lens[4];
	unsigned int n, k, m, t;

	for (t = 0; t < 20000; t++) {
		n = 1 + rnd() % AC_TXFLX_SEG_MAX;
		len = 0;
		for (k = 0; k < n; k++) {
			msdu = 1 + rnd() % 1500;
			pad = k ? brcms_ac_txpx_amsdu_pad(len) : 0;
			memset(buf[k], 0, pad);
			memset(buf[k] + pad, 0xa5, 12);
			buf[k][pad + 12] = (u8)(msdu >> 8);
			buf[k][pad + 13] = (u8)msdu;
			memset(buf[k] + pad + 14, 0x3c, msdu);
			seg[k] = buf[k];
			sll[k] = pad + 14 + msdu;
			if (k < 4)
				lens[k] = 0;
			len = brcms_ac_txpx_amsdu_grow(len, msdu);
		}
		m = brcms_ac_txpx_amsdu_walk_seg(seg, sll, n, lens, 4);
		CHECK(m == n, "walk: %u subframes read, %u laid", m, n);
		/* a padding byte not zero, or a length one off: not the norm */
		if (n > 1) {
			k = 1 + rnd() % (n - 1);
			if (sll[k] > 14 + 1) {
				sll[k]--;
				CHECK(brcms_ac_txpx_amsdu_walk_seg(seg, sll, n, lens,
								  4) == 0,
				      "walk: short segment seen");
				sll[k]++;
			}
		}
	}
}

int main(void)
{
	test_plan();
	test_fits();
	test_desc();
	test_ring();
	test_walk();
	printf("txfl: %d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
