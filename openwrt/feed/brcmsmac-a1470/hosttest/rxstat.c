// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the receive statistics by rate and by chain (J9 pass 24):
 * ../src/brcmsmac/ac_rxstx.c. Built and run at each compile of the package
 * (Makefile, Build/HostTest); by hand, from the package directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_rxstx.c hosttest/rxstat.c \
 *      -o /tmp/rxstat
 *   /tmp/rxstat
 *
 * Replays sequences of receive headers: aggregates with good and bad MPDUs,
 * a PPDU whose close never comes, null PLCPs with no start seen, refused
 * PLCPs, A-MSDU pieces (whole, unfinished, orphan), MPDUs from others, the
 * cells running out; then the differences and the strings of the lines.
 * Exit status 0 when every check passes.
 */
#include "ac_rxstx.h"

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

/* VHT-SIG-A: MCS, streams, width code, short GI, LDPC */
static void vht(u8 *p, unsigned int mcs, unsigned int nss, unsigned int bw,
		bool sgi, bool ldpc)
{
	memset(p, 0, 6);
	p[0] = (bw & 3) | 0x04;			/* reserved bit at 1 */
	p[1] = ((nss - 1) & 7) << 2;
	p[2] = 0x80;
	p[3] = (mcs << 4) | (sgi ? 1 : 0) | (ldpc ? 4 : 0);
	p[4] = 0x02;
}

static const u8 null_plcp[6];

/* An unmarked buffer, sta = from an associated station */
static void mpdu(struct brcms_ac_rxstx *s, unsigned int ft, const u8 *plcp,
		 bool bad, bool close, bool sta, int r0)
{
	struct brcms_ac_rxstx_in in = {
		.prs0 = ft,
		.rs1 = bad ? AC_RXSTX_RS1_FCSERR : 0,
		.rs2 = (3 << 1) | (close ? AC_RXSTX_RS2_PHYVALID : 0),
		.plcp = plcp,
		.sta = sta,
		.pwr = { r0, r0 - 2, r0 - 4 },
	};

	brcms_ac_rxstx_buf(s, &in);
}

/* A marked piece at position pos (1 first, 0 middle, 2 last, 3 alone) */
static void piece(struct brcms_ac_rxstx *s, unsigned int pos, const u8 *plcp,
		  bool bad, bool close, int r0)
{
	struct brcms_ac_rxstx_in in = {
		.prs0 = AC_RXSTX_FT_VHT,
		.rs1 = bad ? AC_RXSTX_RS1_FCSERR : 0,
		.rs2 = AC_RXSTX_RS2_AMSDU | (pos << 1) |
		       (close ? AC_RXSTX_RS2_PHYVALID : 0),
		.plcp = plcp,
		.sta = true,
		.pwr = { r0, r0, r0 },
	};

	brcms_ac_rxstx_buf(s, &in);
}

static void test_keys(void)
{
	char b[64];
	u8 p[6];
	u32 k;

	vht(p, 9, 2, 2, true, true);
	k = brcms_ac_rxstx_key(AC_RXSTX_FT_VHT, p);
	brcms_ac_rxstx_key_str(k, b, sizeof(b));
	CHECK(!strcmp(b, "VHT MCS 9 2ss 80 MHz SGI LDPC"), "VHT key: %s", b);
	CHECK(AC_RXSTX_K_MCS(k) == 9 && AC_RXSTX_K_NSS(k) == 2 &&
	      AC_RXSTX_K_BW(k) == 2, "VHT fields %x", k);

	/* STBC: two space-time streams, one spatial stream */
	vht(p, 7, 2, 1, false, false);
	p[0] |= 0x08;
	k = brcms_ac_rxstx_key(AC_RXSTX_FT_VHT, p);
	brcms_ac_rxstx_key_str(k, b, sizeof(b));
	CHECK(!strcmp(b, "VHT MCS 7 1ss 40 MHz STBC"), "VHT STBC key: %s", b);

	memset(p, 0, 6);
	p[0] = 15 | 0x80;
	p[3] = 0x80 | 0x08;
	k = brcms_ac_rxstx_key(AC_RXSTX_FT_HT, p);
	brcms_ac_rxstx_key_str(k, b, sizeof(b));
	CHECK(!strcmp(b, "HT MCS 15 2ss 40 MHz SGI"), "HT key: %s", b);

	memset(p, 0, 6);
	p[0] = 0x0c;				/* RATE 0xC: 54 Mb/s */
	k = brcms_ac_rxstx_key(AC_RXSTX_FT_OFDM, p);
	brcms_ac_rxstx_key_str(k, b, sizeof(b));
	CHECK(!strcmp(b, "OFDM 54 Mb/s"), "OFDM key: %s", b);

	p[0] = 110;				/* 11 Mb/s */
	k = brcms_ac_rxstx_key(AC_RXSTX_FT_CCK, p);
	brcms_ac_rxstx_key_str(k, b, sizeof(b));
	CHECK(!strcmp(b, "CCK 11.0 Mb/s"), "CCK key: %s", b);

	CHECK(brcms_ac_rxstx_rank(0) == 0 && brcms_ac_rxstx_rank(1) == 1 &&
	      brcms_ac_rxstx_rank(3) == 2 && brcms_ac_rxstx_rank(4) == 3 &&
	      brcms_ac_rxstx_rank(63) == 6 && brcms_ac_rxstx_rank(64) == 7 &&
	      brcms_ac_rxstx_rank(1000) == 7, "rank buckets");
	CHECK(brcms_ac_rxstx_starts(0x0006) && brcms_ac_rxstx_starts(0x0003) &&
	      brcms_ac_rxstx_starts(0x0007) && !brcms_ac_rxstx_starts(0x0001) &&
	      !brcms_ac_rxstx_starts(0x0005), "starts");
}

static void test_aggregate(void)
{
	struct brcms_ac_rxstx s;
	struct brcms_ac_rxstx_cell *c;
	u8 p[6];

	brcms_ac_rxstx_reset(&s);
	vht(p, 8, 2, 2, true, true);
	/* first good, two good, one bad, last bad closing at -40/-42/-44 */
	mpdu(&s, AC_RXSTX_FT_VHT, p, false, false, true, 0);
	mpdu(&s, AC_RXSTX_FT_VHT, null_plcp, false, false, true, 0);
	mpdu(&s, AC_RXSTX_FT_VHT, null_plcp, false, false, true, 0);
	mpdu(&s, AC_RXSTX_FT_VHT, null_plcp, true, false, true, 0);
	mpdu(&s, AC_RXSTX_FT_VHT, null_plcp, true, true, true, -40);
	CHECK(s.ncell == 1, "one cell, %u", s.ncell);
	c = &s.cell[0];
	CHECK(c->n[0] == 3 && c->n[1] == 2, "good %u bad %u", c->n[0], c->n[1]);
	CHECK(c->pos[0][AC_RXSTX_P_FIRST] == 1 &&
	      c->pos[0][AC_RXSTX_P_MIDDLE] == 2 &&
	      c->pos[1][AC_RXSTX_P_MIDDLE] == 1 &&
	      c->pos[1][AC_RXSTX_P_LAST] == 1, "places");
	CHECK(c->rs_n[0] == 3 && c->rs_n[1] == 2, "RSSI given %u %u",
	      c->rs_n[0], c->rs_n[1]);
	CHECK(c->rs_sum[0][0] == -120 && c->rs_sum[0][2] == -132 &&
	      c->rs_sum[1][1] == -84, "RSSI sums %lld %lld %lld",
	      (long long)c->rs_sum[0][0], (long long)c->rs_sum[0][2],
	      (long long)c->rs_sum[1][1]);
	CHECK(s.c[AC_RXSTX_C_RANK_G + 0] == 1 && s.c[AC_RXSTX_C_RANK_G + 1] == 1 &&
	      s.c[AC_RXSTX_C_RANK_G + 2] == 1 && s.c[AC_RXSTX_C_RANK_B + 2] == 1 &&
	      s.c[AC_RXSTX_C_RANK_B + 3] == 1, "ranks");
	CHECK(s.c[AC_RXSTX_C_PPDU] == 1 && !s.agg_open, "PPDU closed");

	/* a null PLCP after the close: no rate */
	mpdu(&s, AC_RXSTX_FT_VHT, null_plcp, true, true, true, -40);
	CHECK(s.c[AC_RXSTX_C_NORATE_B] == 1 && c->n[1] == 2, "no rate");

	/* a single frame, alone */
	mpdu(&s, AC_RXSTX_FT_VHT, p, true, true, true, -50);
	CHECK(c->pos[1][AC_RXSTX_P_ALONE] == 1 && c->rs_n[1] == 3, "alone");

	/* a refused PLCP, counted apart; the PPDU after it starts afresh */
	{
		struct brcms_ac_rxstx_in in = {
			.prs0 = AC_RXSTX_FT_VHT | 0x0100, .rs1 = 1,
			.rs2 = 6 | AC_RXSTX_RS2_PHYVALID, .plcp = p, .sta = true,
		};

		brcms_ac_rxstx_buf(&s, &in);
	}
	CHECK(s.c[AC_RXSTX_C_PLCPBAD_B] == 1 && c->n[1] == 3, "PLCP refused");

	/* a PPDU never closed: its MPDUs lose their RSSI */
	mpdu(&s, AC_RXSTX_FT_VHT, p, false, false, true, 0);
	mpdu(&s, AC_RXSTX_FT_VHT, null_plcp, true, false, true, 0);
	mpdu(&s, AC_RXSTX_FT_VHT, p, false, true, true, -45);
	CHECK(s.c[AC_RXSTX_C_PPDU_LOST] == 1 && s.c[AC_RXSTX_C_RS_LOST_G] == 1 &&
	      s.c[AC_RXSTX_C_RS_LOST_B] == 1, "PPDU lost %u %u %u",
	      s.c[AC_RXSTX_C_PPDU_LOST], s.c[AC_RXSTX_C_RS_LOST_G],
	      s.c[AC_RXSTX_C_RS_LOST_B]);
	CHECK(c->n[0] == 5 && c->rs_n[0] == 4, "good %u, with RSSI %u",
	      c->n[0], c->rs_n[0]);

	/* from someone else: apart; a legacy frame between two aggregates */
	mpdu(&s, AC_RXSTX_FT_VHT, p, true, true, false, -45);
	CHECK(s.c[AC_RXSTX_C_NOTSTA_B] == 1, "not a station");
	memset(p, 0, 6);
	p[0] = 0x0b;
	mpdu(&s, AC_RXSTX_FT_OFDM, p, false, true, true, -30);
	CHECK(s.ncell == 2 && s.cell[1].n[0] == 1 &&
	      s.cell[1].pos[0][AC_RXSTX_P_ALONE] == 1, "legacy cell");
	/* no room for a PLCP */
	mpdu(&s, AC_RXSTX_FT_VHT, NULL, true, true, true, 0);
	CHECK(s.c[AC_RXSTX_C_SHORT_B] == 1, "short");

	/* the ring starts again inside a PPDU: no rate for what follows */
	vht(p, 8, 2, 2, true, true);
	mpdu(&s, AC_RXSTX_FT_VHT, p, false, false, true, 0);
	brcms_ac_rxstx_break(&s);
	CHECK(!s.agg_open && s.c[AC_RXSTX_C_RS_LOST_G] == 2, "break");
	mpdu(&s, AC_RXSTX_FT_VHT, null_plcp, false, true, true, -40);
	CHECK(s.c[AC_RXSTX_C_NORATE_G] == 1, "no rate after the break");
}

static void test_amsdu(void)
{
	struct brcms_ac_rxstx s;
	struct brcms_ac_rxstx_cell *c;
	u8 p[6];

	brcms_ac_rxstx_reset(&s);
	vht(p, 9, 2, 2, true, true);
	/* MPDU 1: first piece with the PLCP, middle, last good */
	piece(&s, 1, p, false, false, 0);
	piece(&s, 0, NULL, false, false, 0);
	piece(&s, 2, NULL, false, false, 0);
	/* MPDU 2: first piece (null PLCP), last bad and closing */
	piece(&s, 1, null_plcp, false, false, 0);
	piece(&s, 2, NULL, true, true, -60);
	c = &s.cell[0];
	CHECK(s.ncell == 1 && c->n[0] == 1 && c->n[1] == 1, "A-MSDU MPDUs %u %u",
	      c->n[0], c->n[1]);
	CHECK(c->pos[0][AC_RXSTX_P_FIRST] == 1 && c->pos[1][AC_RXSTX_P_LAST] == 1,
	      "A-MSDU places");
	CHECK(c->rs_n[0] == 1 && c->rs_n[1] == 1 && c->rs_sum[1][2] == -60,
	      "A-MSDU RSSI");
	CHECK(s.c[AC_RXSTX_C_RANK_B + 1] == 1, "A-MSDU rank");
	/* a first piece that never ends, then a piece alone */
	piece(&s, 1, p, false, false, 0);
	piece(&s, 3, p, true, true, -55);
	CHECK(s.c[AC_RXSTX_C_NOEND] == 1 && c->pos[1][AC_RXSTX_P_ALONE] == 1,
	      "unfinished, alone");
	/* an orphan last piece closing a PPDU */
	mpdu(&s, AC_RXSTX_FT_VHT, p, false, false, true, 0);
	piece(&s, 2, NULL, true, true, -50);
	CHECK(s.c[AC_RXSTX_C_ORPHAN] == 1 && !s.agg_open && c->rs_n[0] == 2,
	      "orphan");
}

static void test_full_and_diff(void)
{
	struct brcms_ac_rxstx s, prev, d;
	unsigned int i;
	char b[64];
	u8 p[6];
	s64 sum[3] = { -415, 0, -9 };

	brcms_ac_rxstx_reset(&s);
	for (i = 0; i < AC_RXSTX_NCELL + 2; i++) {
		memset(p, 0, 6);
		p[0] = (i % 32) | (i >= 32 ? 0x80 : 0);
		p[1] = 0x10;		/* HT length: the PLCP is not null */
		mpdu(&s, AC_RXSTX_FT_HT, p, false, true, true, -50);
	}
	CHECK(s.ncell == AC_RXSTX_NCELL && s.c[AC_RXSTX_C_FULL_G] == 2,
	      "cells full: %u, %u", s.ncell, s.c[AC_RXSTX_C_FULL_G]);

	brcms_ac_rxstx_reset(&s);
	vht(p, 7, 2, 2, false, true);
	mpdu(&s, AC_RXSTX_FT_VHT, p, false, true, true, -47);
	prev = s;
	mpdu(&s, AC_RXSTX_FT_VHT, p, false, false, true, 0);
	mpdu(&s, AC_RXSTX_FT_VHT, null_plcp, true, true, true, -49);
	vht(p, 9, 2, 2, false, true);
	mpdu(&s, AC_RXSTX_FT_VHT, p, true, true, true, -48);
	brcms_ac_rxstx_diff(&s, &prev, &d);
	CHECK(d.ncell == 2 && d.cell[0].n[0] == 1 && d.cell[0].n[1] == 1 &&
	      d.cell[1].n[1] == 1 && d.c[AC_RXSTX_C_GOOD] == 1 &&
	      d.c[AC_RXSTX_C_BAD] == 2, "diff");
	CHECK(d.cell[0].rs_sum[0][0] == -49 && d.cell[0].rs_n[0] == 1, "diff RSSI");

	brcms_ac_rxstx_mean_str(sum, 10, 7, b, sizeof(b));
	CHECK(!strcmp(b, "-41.5/0.0/-0.9"), "mean: %s", b);
	brcms_ac_rxstx_mean_str(sum, 10, 5, b, sizeof(b));
	CHECK(!strcmp(b, "-41.5/-0.9"), "mean, chains 0 and 2: %s", b);
	brcms_ac_rxstx_mean_str(sum, 0, 3, b, sizeof(b));
	CHECK(!strcmp(b, "-/-"), "mean of none: %s", b);
	sum[0] = -1;
	brcms_ac_rxstx_mean_str(sum, 30, 1, b, sizeof(b));
	CHECK(!strcmp(b, "0.0"), "mean near 0: %s", b);
	brcms_ac_rxstx_mean_str(sum, 10, 7, b, 6);
	CHECK(strlen(b) <= 5, "truncated mean: %s", b);
	CHECK(brcms_ac_rxstx_bad_bp(95, 5) == 500 &&
	      brcms_ac_rxstx_bad_bp(0, 0) == 0 &&
	      brcms_ac_rxstx_bad_bp(329000, 16000) == 464,
	      "share %u", brcms_ac_rxstx_bad_bp(329000, 16000));
}

int main(void)
{
	test_keys();
	test_aggregate();
	test_amsdu();
	test_full_and_diff();
	printf("rxstat: %d checks, %d failed\n", checks, fails);
	return fails ? 1 : 0;
}
