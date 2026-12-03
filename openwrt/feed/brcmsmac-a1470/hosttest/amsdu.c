// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the plain part of the A-MSDU reception (J9 pass 6,
 * clean-room spec 38), not built into the package:
 * ../src/brcmsmac/ac_amsdux.c. Build and run on the PC, from the package
 * directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_amsdux.c hosttest/amsdu.c \
 *      -o /tmp/amsdu
 *   /tmp/amsdu
 *
 * An A-MSDU is built as a whole MPDU (QoS data, bit 7 of the QoS control,
 * sub-headers with big-endian lengths, padding to 4 between subframes,
 * MIC when protected, FCS), then cut into pieces as clean-room spec 38 §3.1 says: PLCP
 * and 802.11 header on the first, the padding of a subframe in its piece,
 * MIC and FCS on the last; one receive header of 40 bytes per piece, with
 * or without the 2-byte pad. The pieces go through the automaton, the bytes
 * it keeps are put end to end and compared with the MPDU.
 *
 * Cases: complete (one piece, 2, 3, 100), 101 pieces, the bound in bytes,
 * protected with and without the CRC, four addresses and HT control,
 * disordered (middle or last without a first, two firsts, an unmarked
 * buffer inside), truncated, a byte changed (A6), a piece without its
 * padding (A4), FCS error on the last piece, refused first pieces, A7.
 * J9 pass 21: index of bits 15:10 of RxStatus2 (steps, wrap, places of a
 * jump against the assembly), FCS errors by position.
 * Exit status 0 when every check passes.
 */
#include "ac_amsdux.h"
#include <linux/crc32.h>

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

static void put16(u8 *p, u16 v)
{
	p[0] = v & 0xff;
	p[1] = v >> 8;
}

#define MAXP	128
#define MAXB	(16 * 1024)

/* One built A-MSDU: the MPDU, and its pieces as the microcode gives them */
struct built {
	u8 mpdu[MAXB];
	unsigned int mlen;		/* with the FCS */
	unsigned int np;
	u8 buf[MAXP][2048 + 64];
	unsigned int rxlen[MAXP];
};

struct opts {
	unsigned int nsub;
	unsigned int sublen;		/* length L of every subframe */
	bool prot, a4, htc;
	bool pbpres;			/* 2-byte pad in every piece */
	bool dec;			/* bit 3 on the last piece */
	bool nopad_first;		/* A4 broken: padding left out of the first */
	u8 fc0;				/* 0x88 unless set */
	bool qos_bit_off;
	bool group_a2;
	u16 chan_last;			/* RxChan of the last piece, 0 = same */
	/* pass 6b */
	bool sa_a2;			/* source of each subframe = address 2 */
	unsigned int bad_sa;		/* 1 + index of a subframe with another SA */
	bool fromds, group_a1, morefrag, attack;
	unsigned int big_l;		/* 1 + index of a piece whose L is too big */
	/* pass 30 */
	bool tid_set;			/* QoS TID tid rather than 5 */
	u8 tid;
	unsigned int slot_piece;	/* 1 + index of a piece of another key slot */
	unsigned int dec_piece;		/* 1 + index of a piece without bit 3 */
	unsigned int idx_jump;		/* 1 + index of a piece whose index jumps */
	u8 ta_last;			/* address 2: last byte, 0 = 0x15 */
};

static const u16 rxchan = 0x1024;

/*
 * J9 pass 30: index of bits 15:10 of RxStatus2, one per buffer handed over
 * (clean-room spec 38b §1.4), running from A-MSDU to A-MSDU as on the ring
 */
static unsigned int idx_next = 60;

/* 802.11 header of the A-MSDU into m; returns its length */
static unsigned int build_hdr(u8 *m, const struct opts *o)
{
	unsigned int h, i;

	memset(m, 0, 64);
	m[0] = o->fc0 ? o->fc0 : 0x88;
	m[1] = (o->a4 ? 3 : o->fromds ? 2 : 1) | (o->prot ? 0x40 : 0) |
	       (o->htc ? 0x80 : 0) | (o->morefrag ? 0x04 : 0);
	for (i = 0; i < 6; i++) {
		m[4 + i] = 0x02 + i;		/* addr1 */
		m[10 + i] = 0x10 + i;		/* addr2 */
		m[16 + i] = 0x20 + i;		/* addr3 */
	}
	if (o->group_a2)
		m[10] |= 1;
	if (o->group_a1)
		m[4] |= 1;
	if (o->ta_last)
		m[15] = o->ta_last;
	put16(m + 22, 0x1230);
	h = 24;
	if (o->a4) {
		for (i = 0; i < 6; i++)
			m[24 + i] = 0x30 + i;
		h = 30;
	}
	m[h] = (o->tid_set ? o->tid : 0x05) | (o->qos_bit_off ? 0 : 0x80);
	h += 2;
	if (o->htc)
		h += 4;
	if (o->prot) {
		for (i = 0; i < 8; i++)
			m[h + i] = 0x40 + i;
		h += 8;
	}
	return h;
}

/*
 * The MPDU (header; body with the padding of each subframe but the last
 * to a multiple of 4 of its own length; MIC; FCS), then its pieces (§3.1).
 */
static void build_body(struct built *b, const struct opts *o)
{
	unsigned int h;
	u8 hdr[64];
	unsigned int i, k, p, sub_start[MAXP], sub_end[MAXP];
	static u8 body[MAXB];
	u32 fcs;

	h = build_hdr(hdr, o);

	p = 0;
	for (k = 0; k < o->nsub; k++) {
		sub_start[k] = p;
		for (i = 0; i < 6; i++) {
			body[p + i] = 0xa0 + i + k;		/* DA */
			body[p + 6 + i] = o->sa_a2 ? 0x10 + i : 0xb0 + i;
		}
		if (k == 0 && o->attack)
			memcpy(body + p, "\xaa\xaa\x03\x00\x00\x00", 6);
		if (o->bad_sa == k + 1)
			body[p + 6] ^= 0x40;
		body[p + 12] = o->sublen >> 8;
		body[p + 13] = o->sublen & 0xff;
		for (i = 0; i < o->sublen; i++)
			body[p + 14 + i] = (u8)(k * 7 + i);
		p += 14 + o->sublen;
		if (k + 1 < o->nsub)
			while (p & 3)
				body[p++] = 0;
		sub_end[k] = p;
	}
	if (o->prot) {
		for (i = 0; i < 8; i++)
			body[p + i] = 0xc0 + i;
		p += 8;
	}
	memcpy(b->mpdu, hdr, h);
	memcpy(b->mpdu + h, body, p);
	fcs = ~crc32_le(~0u, b->mpdu, h + p);
	b->mpdu[h + p] = fcs;
	b->mpdu[h + p + 1] = fcs >> 8;
	b->mpdu[h + p + 2] = fcs >> 16;
	b->mpdu[h + p + 3] = fcs >> 24;
	b->mlen = h + p + 4;
	sub_end[o->nsub - 1] = p + 4;

	for (k = 0; k < o->nsub; k++) {
		u8 *q = b->buf[k];
		unsigned int pad = o->pbpres ? 2 : 0, len = 0, pos, n;
		u16 rs1 = o->pbpres ? 0x0004 : 0, rs2;

		memset(q, 0, 64);
		pos = o->nsub == 1 ? 3 : k == 0 ? 1 : k + 1 == o->nsub ? 2 : 0;
		if (k == 0) {
			memset(q + 40 + pad, 0x11, 6);		/* PLCP */
			memcpy(q + 40 + pad + 6, hdr, h);
			len = 6 + h;
		}
		n = sub_end[k] - sub_start[k];
		if (k + 1 == o->nsub)
			memcpy(q + 40 + pad + len, b->mpdu + h + sub_start[k], n);
		else
			memcpy(q + 40 + pad + len, body + sub_start[k], n);
		len += n;
		if (k == 0 && o->nopad_first && pos == 1)
			len -= n - (14 + o->sublen);
		/*
		 * pass 30: bit 3 and the key slot on every piece, written
		 * before the first (clean-room spec 38b §1.5)
		 */
		if (o->dec && o->dec_piece != k + 1)
			rs1 |= 0x0008 | ((o->slot_piece == k + 1 ? 6 : 5) << 5);
		if (pos == 2 || pos == 3)
			rs2 = 0x0100;
		else
			rs2 = 0;
		rs2 |= 1 | pos << 1;
		if (o->idx_jump == k + 1)
			idx_next++;		/* a buffer the host did not see */
		rs2 |= (u16)((idx_next++ & 63) << 10);
		put16(q + 0x00, len + pad);
		put16(q + 0x10, rs1);
		put16(q + 0x12, rs2);
		put16(q + 0x14, 0x4000 + k);
		put16(q + 0x16, (pos == 2 && o->chan_last) ? o->chan_last : rxchan);
		b->rxlen[k] = len + pad;
	}
	b->np = o->nsub;
	if (o->big_l) {				/* pass 6b: L beyond the piece */
		unsigned int pad = o->pbpres ? 2 : 0;

		k = o->big_l - 1;
		i = 40 + pad + (k ? 0 : 6 + h);
		b->buf[k][i + 12] = (o->sublen + 8) >> 8;
		b->buf[k][i + 13] = (o->sublen + 8) & 0xff;
	}
}

static u8 out[MAXB];
static unsigned int olen;

/* Feeds pieces [from, to) and puts the kept bytes end to end */
static int feed(struct brcms_ac_amsdux *a, struct built *b, unsigned int from,
		unsigned int to)
{
	unsigned int k, off, n;
	int r = -1;

	for (k = from; k < to; k++) {
		r = brcms_ac_amsdux_piece(a, b->buf[k], b->rxlen[k], &off, &n);
		if (r == AC_AMSDUX_DROP)
			continue;
		if (a->n == 1)
			olen = 0;
		memcpy(out + olen, b->buf[k] + off, n);
		olen += n;
	}
	return r;
}

static struct built B;

/*
 * Pass 6b: feeds pieces [from, to) with split_on and builds, as ac_amsdu.c
 * does, the 802.11 frame of each subframe (header from brcms_ac_amsdux_subhdr,
 * then the MSDU); nsa counts the subframes refused for their source.
 */
static u8 subf[MAXP][2048 + 64];
static unsigned int subl[MAXP], nsubf, nsa;

static int feed_split(struct brcms_ac_amsdux *a, struct built *b,
		      unsigned int from, unsigned int to)
{
	unsigned int k, off, n, hl;
	u8 wh[AC_AMSDUX_WHMAX];
	int r = -1;

	for (k = from; k < to; k++) {
		r = brcms_ac_amsdux_piece(a, b->buf[k], b->rxlen[k], &off, &n);
		if (r == AC_AMSDUX_DROP)
			continue;
		if (a->n == 1)
			nsubf = nsa = 0;
		if (!a->split || !a->sub_fits)
			continue;
		hl = brcms_ac_amsdux_subhdr(a, b->buf[k] + a->sub_off, wh);
		if (!hl) {
			nsa++;
			continue;
		}
		memcpy(subf[nsubf], wh, hl);
		memcpy(subf[nsubf] + hl, b->buf[k] + a->sub_off + 14, a->sub_len);
		subl[nsubf++] = hl + a->sub_len;
	}
	return r;
}

/* The frame expected for subframe k: QoS bit 7 at 0, DA as address 3 */
static unsigned int expect_sub(const struct opts *o, unsigned int k, u8 *e)
{
	unsigned int h = build_hdr(e, o), i;

	e[24] &= ~0x80;
	for (i = 0; i < 6; i++)
		e[16 + i] = 0xa0 + i + k;
	for (i = 0; i < o->sublen; i++)
		e[h + i] = (u8)(k * 7 + i);
	return h + o->sublen;
}

static void split_whole(const char *what, const struct opts *o)
{
	/* pass 30: protected ones split only with split_prot (ac_rx_fast) */
	struct brcms_ac_amsdux a = { .split_on = true, .split_prot = true };
	static u8 e[2048 + 64];
	unsigned int k, el;
	int r;

	build_body(&B, o);
	r = feed_split(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DONE && a.valid && a.split && a.c.split == 1,
	      "%s: verdict %d valid %u split %u", what, r, a.valid, a.split);
	CHECK(nsubf + nsa == o->nsub && nsa == (o->bad_sa ? 1u : 0u),
	      "%s: %u subframes, %u refused, for %u", what, nsubf, nsa, o->nsub);
	for (k = 0; k < nsubf; k++) {
		unsigned int kk = o->bad_sa && k + 1 >= o->bad_sa ? k + 1 : k;

		el = expect_sub(o, kk, e);
		CHECK(subl[k] == el && !memcmp(subf[k], e, el),
		      "%s: subframe %u: %u bytes, expected %u", what, kk,
		      subl[k], el);
	}
	if (o->prot)
		CHECK(brcms_ac_amsdux_pn(&a) == 0x474645444140ull &&
		      brcms_ac_amsdux_tid(&a) == 5, "%s: PN %llx TID %u", what,
		      (unsigned long long)brcms_ac_amsdux_pn(&a),
		      brcms_ac_amsdux_tid(&a));
	/* the rebuilt MPDU of pass 6 is still there, for A6 */
	CHECK(a.len == B.mlen - 4 && !a.c.sub_misfit, "%s: length %u", what,
	      a.len);
}

static void whole(const char *what, const struct opts *o, bool crc_prot)
{
	struct brcms_ac_amsdux a = { .crc_prot = crc_prot };
	int r;

	build_body(&B, o);
	r = feed(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DONE, "%s: verdict %d", what, r);
	CHECK(a.valid, "%s: not valid (len_bad %u, crc_ok %d)", what,
	      a.len_bad, a.crc_ok);
	CHECK(olen == B.mlen - 4 && !memcmp(out, B.mpdu, olen),
	      "%s: rebuilt %u bytes, MPDU %u", what, olen, B.mlen - 4);
	CHECK(a.n == o->nsub, "%s: %u pieces kept for %u", what, a.n, o->nsub);
	if (!o->prot || crc_prot)
		CHECK(a.crc_ok == 1, "%s: CRC %08x, FCS %08x", what, a.crc_val,
		      a.fcs);
	else
		CHECK(a.crc_ok == -1 && a.c.crc_skip == 1, "%s: CRC computed", what);
	CHECK(a.c.done == 1 && !a.open, "%s: done %u", what, a.c.done);
	CHECK(a.len == B.mlen - 4, "%s: length %u", what, a.len);
}

/*
 * J9 pass 20: the cause of each abandon. The 802.11 header of the first
 * piece is at 40 + pad + 6 of its buffer.
 */
static void unmarked(u8 *q, u8 type, u8 ta0, u16 seq)
{
	memset(q, 0, 40 + 2 + 6 + 32);
	put16(q + 0x00, 2 + 6 + 30);		/* RxFrameSize */
	put16(q + 0x10, 0x0004);		/* pad */
	put16(q + 0x14, 0x4000 + 600);		/* RxTSFTime */
	q[48] = type;
	q[49] = 0x01;
	memcpy(q + 48 + 10, "\x10\x11\x12\x13\x14\x15", 6);
	q[58] = ta0;
	put16(q + 48 + 22, seq);
}

static void test_p20(void)
{
	struct brcms_ac_amsdux a;
	struct opts o;
	u8 u[128];
	int r;

	/* FCS error on the last of four: lost, FCS, 3 pieces kept, 3 us */
	memset(&a, 0, sizeof(a));
	o = (struct opts){ .nsub = 4, .sublen = 300, .pbpres = true };
	build_body(&B, &o);
	put16(B.buf[3] + 0x10, 0x0005);
	feed(&a, &B, 0, 4);
	CHECK(a.c.ab_lost[AC_AMSDUX_LOST_FCS] == 1 && a.c.ab_n[2] == 1 &&
	      a.c.ab_dt[0] == 1 && a.c.ab_total == 1 &&
	      a.c.last.why == AC_AMSDUX_AB_LOST && a.c.last.dt == 3 &&
	      a.c.last.n == 3 && a.c.last.seq == 0x1230 && a.c.last.has_rxh,
	      "P20 FCS: lost %u n %u dt %u", a.c.ab_lost[AC_AMSDUX_LOST_FCS],
	      a.c.last.n, a.c.last.dt);
	/* the same A-MSDU sent again after a truncated copy: same sequence */
	memset(&a, 0, sizeof(a));
	build_body(&B, &o);
	feed(&a, &B, 0, 2);
	r = feed(&a, &B, 0, 4);
	CHECK(r == AC_AMSDUX_DONE && a.c.ab_seq_same == 1 && !a.c.ab_seq_next &&
	      a.c.ab_n[1] == 1, "P20 same sequence: %u", a.c.ab_seq_same);
	/* the next one after a truncated copy */
	feed(&a, &B, 0, 1);
	put16(B.buf[0] + 40 + 2 + 6 + 22, 0x1240);
	r = feed(&a, &B, 0, 4);
	CHECK(r == AC_AMSDUX_DONE && a.c.ab_seq_next == 1 && a.c.ab_n[0] == 1 &&
	      a.c.last.seq_new == 0x1240, "P20 next sequence: %u",
	      a.c.ab_seq_next);
	CHECK(!a.c.done_old && a.c.done == 2, "P20 newer: old %u", a.c.done_old);
	/* the older one complete again: not after the newest of its TID */
	put16(B.buf[0] + 40 + 2 + 6 + 22, 0x1230);
	feed(&a, &B, 0, 4);
	CHECK(a.c.done_old == 1, "P20 older again: %u", a.c.done_old);
	/* retry bit */
	B.buf[0][40 + 2 + 6 + 1] |= 0x08;
	feed(&a, &B, 0, 4);
	CHECK(a.c.open_retry == 1 && a.c.done_retry == 1 && a.c.done_old == 2,
	      "P20 retry: %u/%u", a.c.open_retry, a.c.done_retry);
	/* unmarked buffers of each kind */
	memset(&a, 0, sizeof(a));
	B.buf[0][40 + 2 + 6 + 1] &= ~0x08;
	feed(&a, &B, 0, 2);
	unmarked(u, 0x88, 0x10, 0x1230);
	brcms_ac_amsdux_abandon_at(&a, AC_AMSDUX_AB_UNMARKED, AC_AMSDUX_UNM_N,
				   u, 2 + 6 + 30);
	CHECK(a.c.ab_unm[AC_AMSDUX_UNM_SAME] == 1 && a.c.ab_unm_samesn == 1 &&
	      a.c.last.dt == 600 && a.c.ab_dt[1] == 1 && !a.open,
	      "P20 unmarked, same peer, same number: %u dt %u",
	      a.c.ab_unm[AC_AMSDUX_UNM_SAME], a.c.last.dt);
	feed(&a, &B, 0, 2);
	unmarked(u, 0x88, 0x77, 0x1230);
	brcms_ac_amsdux_abandon_at(&a, AC_AMSDUX_AB_UNMARKED, AC_AMSDUX_UNM_N,
				   u, 2 + 6 + 30);
	CHECK(a.c.ab_unm[AC_AMSDUX_UNM_DATA] == 1, "P20 unmarked, other peer");
	feed(&a, &B, 0, 2);
	unmarked(u, 0x84, 0x10, 0);		/* control (BAR) */
	brcms_ac_amsdux_abandon_at(&a, AC_AMSDUX_AB_UNMARKED, AC_AMSDUX_UNM_N,
				   u, 2 + 6 + 30);
	CHECK(a.c.ab_unm[AC_AMSDUX_UNM_MGMT] == 1, "P20 unmarked, control");
	feed(&a, &B, 0, 2);
	unmarked(u, 0x88, 0x10, 0x1230);
	brcms_ac_amsdux_abandon_at(&a, AC_AMSDUX_AB_UNMARKED, AC_AMSDUX_UNM_N,
				   u, 2 + 6 + 10);
	CHECK(a.c.ab_unm[AC_AMSDUX_UNM_SHORT] == 1, "P20 unmarked, short");
	/* lost in the ring, no buffer; nothing open: nothing counted */
	feed(&a, &B, 0, 2);
	brcms_ac_amsdux_abandon_at(&a, AC_AMSDUX_AB_LOST, AC_AMSDUX_LOST_ZERO,
				   NULL, 0);
	CHECK(a.c.ab_lost[AC_AMSDUX_LOST_ZERO] == 1 && !a.c.last.has_rxh &&
	      a.c.ab_total == 5, "P20 zero length: total %u", a.c.ab_total);
	brcms_ac_amsdux_abandon_at(&a, AC_AMSDUX_AB_LOST, AC_AMSDUX_LOST_ZERO,
				   NULL, 0);
	CHECK(a.c.ab_total == 5 && a.c.abandon[AC_AMSDUX_AB_LOST] == 1,
	      "P20 nothing open: total %u", a.c.ab_total);
	/* the old counts are those of before */
	CHECK(a.c.abandon[AC_AMSDUX_AB_UNMARKED] == 4, "P20 old counts");
}

/* rs2 of a buffer: index i, marked or not, position */
static u16 rs2_of(unsigned int i, bool marked, unsigned int pos)
{
	return (u16)(i << 10) | (marked ? 1 : 0) | pos << 1;
}

/*
 * J9 pass 21: index of bits 15:10 of RxStatus2 followed over the ring, the
 * place of each step against the assembly, FCS errors by position (C4)
 */
static void test_p21(void)
{
	struct brcms_ac_amsdux a;
	struct brcms_ac_amsdux_idx t;
	struct opts o;
	unsigned int d, k, w;
	u16 rs2;

	memset(&t, 0, sizeof(t));
	/* the first header gives no step */
	d = brcms_ac_amsdux_idx_step(&t, rs2_of(62, false, 3), AC_AMSDUX_IW_OUT);
	CHECK(d == 0 && t.hdrs == 1 && !t.st[0][0], "P21 first: %u", d);
	/* 63 then 0: a step of 1 across the wrap */
	d = brcms_ac_amsdux_idx_step(&t, rs2_of(63, false, 3), AC_AMSDUX_IW_OUT);
	CHECK(d == 0, "P21 63: %u", d);
	d = brcms_ac_amsdux_idx_step(&t, rs2_of(0, true, 1), AC_AMSDUX_IW_OUT);
	CHECK(d == 0 && t.st[AC_AMSDUX_IW_OUT][AC_AMSDUX_IS_1] == 2,
	      "P21 wrap: %u", d);
	/* 0 then 2: one missed, inside an A-MSDU */
	d = brcms_ac_amsdux_idx_step(&t, rs2_of(2, true, 2), AC_AMSDUX_IW_INRUN);
	CHECK(d == 1 && t.st[AC_AMSDUX_IW_INRUN][AC_AMSDUX_IS_2] == 1 &&
	      t.missed == 1, "P21 one missed: %u", d);
	/* 2 then 1: 62 missed (counted as 3 or more) */
	d = brcms_ac_amsdux_idx_step(&t, rs2_of(1, false, 3), AC_AMSDUX_IW_ORPHAN);
	CHECK(d == 62 && t.st[AC_AMSDUX_IW_ORPHAN][AC_AMSDUX_IS_3] == 1 &&
	      t.missed == 63, "P21 backwards: %u", d);
	/* the same index twice: 63 missed */
	d = brcms_ac_amsdux_idx_step(&t, rs2_of(1, false, 3), AC_AMSDUX_IW_OUT);
	CHECK(d == 63, "P21 same index: %u", d);
	/* a place out of range is counted outside */
	d = brcms_ac_amsdux_idx_step(&t, rs2_of(2, false, 3), 9);
	CHECK(d == 0 && t.st[AC_AMSDUX_IW_OUT][AC_AMSDUX_IS_1] == 3,
	      "P21 place out of range");
	/* reset: the next header gives no step */
	brcms_ac_amsdux_idx_reset(&t);
	d = brcms_ac_amsdux_idx_step(&t, rs2_of(40, false, 3), AC_AMSDUX_IW_OUT);
	CHECK(d == 0 && t.last == 40 && t.hdrs == 8, "P21 reset: %u", d);

	/* places against the assembly, an A-MSDU of three pieces */
	memset(&a, 0, sizeof(a));
	o = (struct opts){ .nsub = 3, .sublen = 400, .pbpres = true };
	build_body(&B, &o);
	CHECK(brcms_ac_amsdux_idx_place(&a, rs2_of(0, true, 1)) ==
	      AC_AMSDUX_IW_OUT, "P21 place: nothing open");
	feed(&a, &B, 0, 1);
	CHECK(brcms_ac_amsdux_idx_place(&a, rs2_of(0, true, 1)) ==
	      AC_AMSDUX_IW_ORPHAN, "P21 place: new first after one piece");
	CHECK(brcms_ac_amsdux_idx_place(&a, rs2_of(0, false, 3)) ==
	      AC_AMSDUX_IW_ORPHAN, "P21 place: unmarked after one piece");
	CHECK(brcms_ac_amsdux_idx_place(&a, rs2_of(0, true, 3)) ==
	      AC_AMSDUX_IW_ORPHAN, "P21 place: alone after one piece");
	CHECK(brcms_ac_amsdux_idx_place(&a, rs2_of(0, true, 0)) ==
	      AC_AMSDUX_IW_INRUN, "P21 place: middle");
	CHECK(brcms_ac_amsdux_idx_place(&a, rs2_of(0, true, 2)) ==
	      AC_AMSDUX_IW_INRUN, "P21 place: last");
	/* an unmarked buffer with position 0 still ends the A-MSDU */
	CHECK(brcms_ac_amsdux_idx_place(&a, rs2_of(0, false, 0)) ==
	      AC_AMSDUX_IW_ORPHAN, "P21 place: unmarked, position 0");
	feed(&a, &B, 1, 2);
	CHECK(brcms_ac_amsdux_idx_place(&a, rs2_of(0, true, 1)) ==
	      AC_AMSDUX_IW_ENDS, "P21 place: new first after two pieces");
	CHECK(brcms_ac_amsdux_idx_place(&a, rs2_of(0, true, 2)) ==
	      AC_AMSDUX_IW_INRUN, "P21 place: last after two pieces");
	feed(&a, &B, 2, 3);
	CHECK(!a.open && brcms_ac_amsdux_idx_place(&a, rs2_of(0, true, 0)) ==
	      AC_AMSDUX_IW_OUT, "P21 place: complete, then nothing open");

	/* the ring of a whole A-MSDU, index taken from each piece */
	memset(&a, 0, sizeof(a));
	memset(&t, 0, sizeof(t));
	for (k = 0; k < 3; k++) {
		rs2 = (u16)(B.buf[k][0x12] | B.buf[k][0x13] << 8);
		rs2 = (rs2 & 0x3ff) | (u16)((10 + k) << 10);
		B.buf[k][0x12] = rs2 & 0xff;
		B.buf[k][0x13] = rs2 >> 8;
		w = brcms_ac_amsdux_idx_place(&a, rs2);
		brcms_ac_amsdux_idx_step(&t, rs2, w);
		feed(&a, &B, k, k + 1);
	}
	CHECK(t.st[AC_AMSDUX_IW_INRUN][AC_AMSDUX_IS_1] == 2 && !t.missed &&
	      a.c.done == 1, "P21 ring of one A-MSDU: %u in run, %u missed",
	      t.st[AC_AMSDUX_IW_INRUN][AC_AMSDUX_IS_1], t.missed);
	/* index bits do not disturb the assembly: the same A-MSDU again */
	CHECK(feed(&a, &B, 0, 3) == AC_AMSDUX_DONE && a.c.done == 2,
	      "P21 index bits and the assembly");

	/* C4: FCS error on the last piece and on a middle one, by position */
	memset(&a, 0, sizeof(a));
	build_body(&B, &o);
	put16(B.buf[2] + 0x10, 0x0005);
	feed(&a, &B, 0, 3);
	CHECK(a.c.fcs_pos[AC_AMSDUX_LAST] == 1 && a.c.lost_fcs == 1 &&
	      a.c.ab_lost[AC_AMSDUX_LOST_FCS] == 1 && !a.open,
	      "P21 FCS on the last: %u", a.c.fcs_pos[AC_AMSDUX_LAST]);
	build_body(&B, &o);
	put16(B.buf[1] + 0x10, 0x0005);
	feed(&a, &B, 0, 3);
	CHECK(a.c.fcs_pos[AC_AMSDUX_MID] == 1 && a.c.lost_fcs == 2 &&
	      a.c.done == 0, "P21 FCS on a middle: %u, done %u",
	      a.c.fcs_pos[AC_AMSDUX_MID], a.c.done);
}

/*
 * J9 pass 30: I3 (protected A-MSDUs split
 * only with split_prot), TID on 4 bits, C1 (pieces of more than one MPDU).
 */
static void test_p30(void)
{
	static struct built A, V;
	struct brcms_ac_amsdux a;
	struct opts o;
	unsigned int t, k, bad;
	int r;

	/* I3: protected, split_prot clear: rebuilt, whole and valid */
	memset(&a, 0, sizeof(a));
	a.split_on = true;
	o = (struct opts){ .nsub = 4, .sublen = 900, .pbpres = true,
			   .prot = true, .dec = true, .sa_a2 = true };
	build_body(&B, &o);
	r = feed(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DONE && a.valid && !a.split && !a.c.split &&
	      a.c.nosplit_prot == 1 && olen == B.mlen - 4 &&
	      !memcmp(out, B.mpdu, olen),
	      "I3: protected without split_prot: split %u, rebuilt %u", a.split,
	      a.c.nosplit_prot);
	/* clear A-MSDUs are split without split_prot */
	o.prot = o.dec = false;
	build_body(&B, &o);
	r = feed(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DONE && a.valid && a.split && a.c.split == 1 &&
	      a.c.nosplit_prot == 1, "I3: clear A-MSDU split");
	/* with split_prot, the protected one is split */
	a.split_prot = true;
	o.prot = o.dec = true;
	build_body(&B, &o);
	r = feed(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DONE && a.valid && a.split && a.c.split == 2,
	      "I3: protected with split_prot split");

	/* TID 0 to 15: split below 8 only; brcms_ac_amsdux_tid gives 4 bits */
	for (t = 0; t < 16; t++) {
		bool prot = t & 1;

		memset(&a, 0, sizeof(a));
		a.split_on = a.split_prot = true;
		o = (struct opts){ .nsub = 3, .sublen = 300, .pbpres = true,
				   .prot = prot, .dec = prot, .sa_a2 = true,
				   .tid_set = true, .tid = (u8)t };
		build_body(&B, &o);
		r = feed(&a, &B, 0, B.np);
		CHECK(r == AC_AMSDUX_DONE && a.valid && a.tid == t,
		      "TID %u: verdict %d valid %u tid %u", t, r, a.valid, a.tid);
		if (t < 8)
			CHECK(a.split && a.c.split == 1 && !a.c.nosplit_tid &&
			      brcms_ac_amsdux_tid(&a) == t,
			      "TID %u: split %u, TID read %u", t, a.split,
			      brcms_ac_amsdux_tid(&a));
		else
			CHECK(!a.split && !a.c.split && a.c.nosplit_tid == 1 &&
			      olen == B.mlen - 4 && !memcmp(out, B.mpdu, olen),
			      "TID %u: split %u, rebuilt %u", t, a.split,
			      a.c.nosplit_tid);
		/* a split A-MSDU never gives a TID of 8 or more */
		CHECK(!a.split || brcms_ac_amsdux_tid(&a) < 8, "TID %u split", t);
		/* the newest sequence numbers are kept for TID 0 to 7 only */
		CHECK(t < 8 ? a.have_sn == 1u << t : a.have_sn == 0,
		      "TID %u: have_sn %x", t, a.have_sn);
	}

	/* C1, normal traffic: protected A-MSDUs one after the other, index wrapping */
	memset(&a, 0, sizeof(a));
	a.split_on = a.split_prot = true;
	for (k = 0; k < 300; k++) {
		o = (struct opts){ .nsub = 1 + k % 9, .sublen = 40 + 13 * (k % 50),
				   .pbpres = true, .prot = k & 1, .dec = k & 1,
				   .sa_a2 = true };
		build_body(&B, &o);
		r = feed(&a, &B, 0, B.np);
		CHECK(r == AC_AMSDUX_DONE && a.valid && !a.chim, "C1 run %u: chim %x",
		      k, a.chim);
	}
	CHECK(a.c.chim_total == 0 && a.c.done == 300, "C1 normal: %u refused",
	      a.c.chim_total);

	/*
	 * C1, the scenario: a forged first piece (protected, address 2 of the
	 * victim, its own packet number) whose MPDU does not end, then the next
	 * A-MSDU of the victim whose first piece the host does not see: its
	 * middle and last pieces close the open one. Refused, nothing valid.
	 */
	for (k = 0; k < 2; k++) {
		memset(&a, 0, sizeof(a));
		a.split_on = a.split_prot = k == 1;
		o = (struct opts){ .nsub = 3, .sublen = 600, .pbpres = true,
				   .prot = true, .dec = true, .sa_a2 = true };
		build_body(&A, &o);		/* the forged one */
		o.nsub = 4;
		build_body(&V, &o);		/* the victim's */
		r = k ? feed_split(&a, &A, 0, 1) : feed(&a, &A, 0, 1);
		CHECK(r == AC_AMSDUX_MORE, "C1 forged first: %d", r);
		r = k ? feed_split(&a, &V, 1, 4) : feed(&a, &V, 1, 4);
		CHECK(r == AC_AMSDUX_DONE && !a.valid &&
		      (a.chim & (1u << AC_AMSDUX_CH_IDX)) &&
		      a.c.chim[AC_AMSDUX_CH_IDX] == 1 && a.c.chim_total == 1 &&
		      a.ch.piece == 2 && a.ch.n == 4 &&
		      a.ch.idx_got == ((a.ch.idx_exp + 3) & 63),
		      "C1 chimera (%s): verdict %d valid %u chim %x piece %u, index %u for %u",
		      k ? "split" : "rebuilt", r, a.valid, a.chim, a.ch.piece,
		      a.ch.idx_got, a.ch.idx_exp);
		/* the next whole A-MSDU of the victim goes through */
		o.nsub = 2;
		build_body(&V, &o);
		r = feed(&a, &V, 0, 2);
		CHECK(r == AC_AMSDUX_DONE && a.valid && !a.chim &&
		      a.c.chim_total == 1, "C1 after the chimera");
	}

	/* C1: each field, on each piece after the first */
	for (k = 2; k <= 4; k++) {
		static const char *const what[3] = { "slot", "bit 3", "index" };
		unsigned int f;

		for (f = 0; f < 3; f++) {
			memset(&a, 0, sizeof(a));
			o = (struct opts){ .nsub = 4, .sublen = 300, .pbpres = true,
					   .prot = true, .dec = true };
			if (f == 0)
				o.slot_piece = k;
			else if (f == 1)
				o.dec_piece = k;
			else
				o.idx_jump = k;
			build_body(&B, &o);
			r = feed(&a, &B, 0, 4);
			CHECK(r == AC_AMSDUX_DONE && !a.valid && a.ch.piece == k &&
			      a.chim == 1u << (f == 2 ? AC_AMSDUX_CH_IDX :
						    AC_AMSDUX_CH_KEY),
			      "C1 %s on piece %u: valid %u chim %x piece %u",
			      what[f], k, a.valid, a.chim, a.ch.piece);
		}
	}
	/* a jump before the first piece, or on a piece alone: nothing */
	memset(&a, 0, sizeof(a));
	o = (struct opts){ .nsub = 3, .sublen = 300, .pbpres = true,
			   .idx_jump = 1 };
	build_body(&B, &o);
	r = feed(&a, &B, 0, 3);
	CHECK(r == AC_AMSDUX_DONE && a.valid && !a.chim, "C1 jump before the first");
	o = (struct opts){ .nsub = 1, .sublen = 300, .pbpres = true,
			   .idx_jump = 1, .chan_last = 0x1028 };
	build_body(&B, &o);
	r = feed(&a, &B, 0, 1);
	CHECK(r == AC_AMSDUX_DONE && a.valid && !a.chim, "C1 piece alone");
	/* every slot value against every other, on the last piece */
	bad = 0;
	for (k = 0; k < 64; k++) {
		for (t = 0; t < 64; t += 7) {
			memset(&a, 0, sizeof(a));
			o = (struct opts){ .nsub = 2, .sublen = 100, .pbpres = true,
					   .prot = true, .dec = true };
			build_body(&B, &o);
			B.buf[0][0x10] = (B.buf[0][0x10] & 0x1f) | (k << 5);
			B.buf[0][0x11] = (B.buf[0][0x11] & 0xf8) | (k >> 3);
			B.buf[1][0x10] = (B.buf[1][0x10] & 0x1f) | (t << 5);
			B.buf[1][0x11] = (B.buf[1][0x11] & 0xf8) | (t >> 3);
			feed(&a, &B, 0, 2);
			bad += a.valid != (k == t);
		}
	}
	CHECK(bad == 0, "C1 slots: %u wrong", bad);
}

int main(void)
{
	struct brcms_ac_amsdux a;
	struct opts o;
	int r, k;
	unsigned int off, n;

	/* complete A-MSDUs */
	o = (struct opts){ .nsub = 1, .sublen = 1500, .pbpres = true };
	whole("single piece", &o, false);
	o.nsub = 2;
	whole("two pieces", &o, false);
	o.nsub = 3;
	o.sublen = 601;		/* odd length: padding of 1 to 3 */
	whole("three pieces, padding", &o, false);
	o.nsub = 3;
	o.pbpres = false;
	whole("three pieces, no 2-byte pad", &o, false);
	o = (struct opts){ .nsub = 100, .sublen = 31, .pbpres = true };
	whole("100 pieces", &o, false);
	o = (struct opts){ .nsub = 4, .sublen = 1000, .pbpres = true,
			   .prot = true, .dec = true };
	whole("protected, decrypted, no CRC", &o, false);
	whole("protected, decrypted, CRC", &o, true);
	o = (struct opts){ .nsub = 3, .sublen = 222, .pbpres = true,
			   .a4 = true, .htc = true };
	whole("four addresses and HT control", &o, false);
	o.prot = true;
	whole("four addresses, HT control, protected", &o, true);

	/* 101 pieces: abandoned, too long */
	memset(&a, 0, sizeof(a));
	o = (struct opts){ .nsub = 101, .sublen = 15, .pbpres = true };
	build_body(&B, &o);
	r = feed(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DROP && a.c.abandon[AC_AMSDUX_AB_LONG] == 1 &&
	      !a.c.done && !a.c.bad_seq && !a.open,
	      "101 pieces: verdict %d, long %u, done %u, bad_seq %u", r,
	      a.c.abandon[AC_AMSDUX_AB_LONG], a.c.done, a.c.bad_seq);

	/* the bound in bytes */
	memset(&a, 0, sizeof(a));
	a.cap = 3000;
	o = (struct opts){ .nsub = 3, .sublen = 1400, .pbpres = true };
	build_body(&B, &o);
	r = feed(&a, &B, 0, B.np);
	CHECK(a.c.abandon[AC_AMSDUX_AB_LONG] == 1 && !a.c.done,
	      "bound 3000: long %u done %u", a.c.abandon[AC_AMSDUX_AB_LONG],
	      a.c.done);

	/* disordered */
	memset(&a, 0, sizeof(a));
	o = (struct opts){ .nsub = 4, .sublen = 300, .pbpres = true };
	build_body(&B, &o);
	r = feed(&a, &B, 1, 2);			/* middle alone */
	CHECK(r == AC_AMSDUX_DROP && a.c.bad_seq == 1, "middle first");
	r = feed(&a, &B, 3, 4);			/* last alone */
	CHECK(r == AC_AMSDUX_DROP && a.c.bad_seq == 2, "last first");
	feed(&a, &B, 0, 1);			/* first, first again */
	r = feed(&a, &B, 0, 4);
	CHECK(r == AC_AMSDUX_DONE && a.valid && a.c.abandon[AC_AMSDUX_AB_SEQ] == 1 &&
	      a.c.bad_seq == 3 && olen == B.mlen - 4 &&
	      !memcmp(out, B.mpdu, olen),
	      "two firsts: verdict %d, seq %u, bad_seq %u", r,
	      a.c.abandon[AC_AMSDUX_AB_SEQ], a.c.bad_seq);
	feed(&a, &B, 0, 2);			/* unmarked buffer inside */
	brcms_ac_amsdux_abandon(&a, AC_AMSDUX_AB_UNMARKED);
	r = feed(&a, &B, 2, 4);
	CHECK(r == AC_AMSDUX_DROP && a.c.abandon[AC_AMSDUX_AB_UNMARKED] == 1 &&
	      a.c.done == 1 && a.c.bad_seq == 5,
	      "unmarked inside: verdict %d, done %u, bad_seq %u", r, a.c.done,
	      a.c.bad_seq);

	/* truncated: first and middle, then a new A-MSDU */
	feed(&a, &B, 0, 2);
	r = feed(&a, &B, 0, 4);
	CHECK(r == AC_AMSDUX_DONE && a.valid && a.c.done == 2 &&
	      a.c.abandon[AC_AMSDUX_AB_SEQ] == 2, "truncated then whole");

	/* a byte changed in a middle piece: A6 fails */
	memset(&a, 0, sizeof(a));
	build_body(&B, &o);
	B.buf[2][40 + 2 + 100] ^= 0x01;
	r = feed(&a, &B, 0, 4);
	CHECK(r == AC_AMSDUX_DONE && !a.valid && a.crc_ok == 0 &&
	      a.c.crc_clear_bad == 1, "changed byte: valid %u crc %d", a.valid,
	      a.crc_ok);

	/* first piece without the padding of its subframe: A4 */
	memset(&a, 0, sizeof(a));
	o.nopad_first = true;
	o.sublen = 301;
	build_body(&B, &o);
	r = feed(&a, &B, 0, 4);
	CHECK(r == AC_AMSDUX_DONE && !a.valid && a.c.len_bad[1] == 1,
	      "no padding: valid %u, len_bad first %u", a.valid, a.c.len_bad[1]);
	o.nopad_first = false;

	/* FCS error on the last piece */
	memset(&a, 0, sizeof(a));
	build_body(&B, &o);
	put16(B.buf[3] + 0x10, 0x0005);
	r = feed(&a, &B, 0, 4);
	CHECK(r == AC_AMSDUX_DROP && a.c.lost_fcs == 1 && !a.c.done &&
	      a.c.abandon[AC_AMSDUX_AB_LOST] == 1, "FCS error on the last");

	/* PLCP error on a middle piece */
	memset(&a, 0, sizeof(a));
	build_body(&B, &o);
	put16(B.buf[1] + 0x04, 0x0010);
	feed(&a, &B, 0, 4);
	CHECK(a.c.lost_plcp == 1 && !a.c.done && a.c.bad_seq == 2,
	      "PLCP error on a middle: lost %u bad_seq %u", a.c.lost_plcp,
	      a.c.bad_seq);

	/* refused first pieces */
	memset(&a, 0, sizeof(a));
	o = (struct opts){ .nsub = 2, .sublen = 200, .pbpres = true, .fc0 = 0x08 };
	build_body(&B, &o);
	feed(&a, &B, 0, 2);
	CHECK(a.c.bad_fmt == 1 && a.c.miss_open == 1 && a.c.bad_seq == 1,
	      "plain data: fmt %u", a.c.bad_fmt);
	o = (struct opts){ .nsub = 2, .sublen = 200, .pbpres = true,
			   .qos_bit_off = true };
	build_body(&B, &o);
	feed(&a, &B, 0, 2);
	CHECK(a.c.bad_fmt == 2, "QoS bit 7 at 0: fmt %u", a.c.bad_fmt);
	o = (struct opts){ .nsub = 2, .sublen = 200, .pbpres = true,
			   .group_a2 = true };
	build_body(&B, &o);
	feed(&a, &B, 0, 2);
	CHECK(a.c.bad_addr == 1 && a.c.miss_open == 3, "group address 2");

	/* short pieces */
	memset(&a, 0, sizeof(a));
	o = (struct opts){ .nsub = 3, .sublen = 200, .pbpres = true };
	build_body(&B, &o);
	r = brcms_ac_amsdux_piece(&a, B.buf[0], 2 + 40, &off, &n);
	CHECK(r == AC_AMSDUX_DROP && a.c.short_fr == 1 && a.c.miss_open == 1,
	      "short first");
	feed(&a, &B, 0, 1);
	r = brcms_ac_amsdux_piece(&a, B.buf[1], 2 + 12, &off, &n);
	CHECK(r == AC_AMSDUX_DROP && a.c.abandon[AC_AMSDUX_AB_SHORT] == 1,
	      "short middle");

	/* A7: RxChan of the last differs; PHY state on the last only */
	memset(&a, 0, sizeof(a));
	o = (struct opts){ .nsub = 3, .sublen = 500, .pbpres = true,
			   .chan_last = 0x1028, .dec = true };
	build_body(&B, &o);
	feed(&a, &B, 0, 3);
	/* pass 30: bit 3 and slot on every piece (38b §1.5): same slot */
	CHECK(a.c.a7_n == 1 && a.c.a7_chan == 1 && a.c.a7_phy_first == 0 &&
	      a.c.a7_phy_last == 1 && a.c.a7_tsf == 1 && a.c.a7_slot == 0 &&
	      a.c.a7_dec_first == 1 && a.c.dec[1] == 1,
	      "A7: n %u chan %u phy %u/%u tsf %u slot %u dec1 %u", a.c.a7_n,
	      a.c.a7_chan, a.c.a7_phy_first, a.c.a7_phy_last, a.c.a7_tsf,
	      a.c.a7_slot, a.c.dec[1]);
	CHECK(a.c.crc_dec_ok == 1, "A6 on a frame marked decrypted, clear here");
	/* pass 30, C1: the channel of the last differs: refused */
	CHECK(!a.valid && a.chim == 1u << AC_AMSDUX_CH_CHAN &&
	      a.c.chim[AC_AMSDUX_CH_CHAN] == 1 && a.c.chim_total == 1 &&
	      a.ch.chan_first == rxchan && a.ch.chan_piece == 0x1028 &&
	      a.ch.piece == 3, "A7 channel: valid %u chim %x", a.valid, a.chim);

	/* counts by position and pad */
	memset(&a, 0, sizeof(a));
	o = (struct opts){ .nsub = 5, .sublen = 100, .pbpres = true };
	build_body(&B, &o);
	feed(&a, &B, 0, 5);
	CHECK(a.c.pieces[1] == 1 && a.c.pieces[0] == 3 && a.c.pieces[2] == 1 &&
	      a.c.pbpres[0] == 3 && a.c.max_n == 5, "counts by position");

	/* sequences one after the other, no state left behind */
	memset(&a, 0, sizeof(a));
	for (k = 0; k < 50; k++) {
		o = (struct opts){ .nsub = 1 + k % 7, .sublen = 60 + 37 * k,
				   .pbpres = k & 1 };
		build_body(&B, &o);
		r = feed(&a, &B, 0, B.np);
		CHECK(r == AC_AMSDUX_DONE && a.valid && olen == B.mlen - 4 &&
		      !memcmp(out, B.mpdu, olen), "run %d", k);
	}
	CHECK(a.c.done == 50 && !a.c.bad_seq, "50 runs: done %u", a.c.done);

	/* pass 6b: subframe by subframe */
	o = (struct opts){ .nsub = 1, .sublen = 1500, .pbpres = true,
			   .sa_a2 = true };
	split_whole("split, one piece", &o);
	o.nsub = 2;
	split_whole("split, two pieces", &o);
	o = (struct opts){ .nsub = 3, .sublen = 601, .sa_a2 = true };
	split_whole("split, three pieces, odd, no 2-byte pad", &o);
	o = (struct opts){ .nsub = 100, .sublen = 31, .pbpres = true,
			   .sa_a2 = true };
	split_whole("split, 100 pieces", &o);
	o = (struct opts){ .nsub = 4, .sublen = 1000, .pbpres = true,
			   .prot = true, .dec = true, .sa_a2 = true };
	split_whole("split, protected", &o);
	o.htc = true;
	split_whole("split, protected, HT control", &o);
	o = (struct opts){ .nsub = 1, .sublen = 700, .pbpres = true,
			   .prot = true, .dec = true, .sa_a2 = true };
	split_whole("split, protected, one piece", &o);
	o = (struct opts){ .nsub = 3, .sublen = 400, .pbpres = true,
			   .sa_a2 = true, .bad_sa = 2 };
	split_whole("split, second source not address 2", &o);
	o.bad_sa = 1;
	split_whole("split, first source not address 2", &o);
	o.bad_sa = 3;
	split_whole("split, last source not address 2", &o);

	/* not split: rebuilt as in pass 6, counted */
	memset(&a, 0, sizeof(a));
	a.split_on = true;
	o = (struct opts){ .nsub = 3, .sublen = 222, .pbpres = true,
			   .a4 = true, .htc = true, .sa_a2 = true };
	build_body(&B, &o);
	r = feed(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DONE && a.valid && !a.split &&
	      a.c.nosplit_ds == 1 && olen == B.mlen - 4 &&
	      !memcmp(out, B.mpdu, olen), "four addresses: rebuilt");
	o = (struct opts){ .nsub = 2, .sublen = 300, .pbpres = true,
			   .fromds = true, .sa_a2 = true };
	build_body(&B, &o);
	r = feed(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DONE && !a.split && a.c.nosplit_ds == 2,
	      "from the DS: rebuilt");
	o = (struct opts){ .nsub = 2, .sublen = 300, .pbpres = true,
			   .group_a1 = true, .sa_a2 = true };
	build_body(&B, &o);
	r = feed(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DONE && !a.split && a.c.nosplit_group == 1,
	      "group address 1: rebuilt");
	o = (struct opts){ .nsub = 2, .sublen = 300, .pbpres = true,
			   .morefrag = true, .sa_a2 = true };
	build_body(&B, &o);
	r = feed(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DONE && !a.split && a.c.nosplit_frag == 1,
	      "more fragments: rebuilt");
	CHECK(a.c.split == 0, "none split: %u", a.c.split);

	/* first DA is an LLC/SNAP header: refused, the rest out of sequence */
	memset(&a, 0, sizeof(a));
	a.split_on = true;
	o = (struct opts){ .nsub = 3, .sublen = 300, .pbpres = true,
			   .attack = true, .sa_a2 = true };
	build_body(&B, &o);
	r = feed_split(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DROP && a.c.attack == 1 && a.c.miss_open == 1 &&
	      a.c.bad_seq == 2 && !a.c.done && !a.open,
	      "attack: verdict %d attack %u bad_seq %u", r, a.c.attack,
	      a.c.bad_seq);
	/* without split_on, the same A-MSDU is rebuilt (mac80211 refuses it) */
	memset(&a, 0, sizeof(a));
	r = feed(&a, &B, 0, B.np);
	CHECK(r == AC_AMSDUX_DONE && a.valid && !a.c.attack,
	      "attack without split: rebuilt");

	/* L beyond its piece: no subframe built from it, A-MSDU invalid */
	for (k = 1; k <= 3; k++) {
		memset(&a, 0, sizeof(a));
		a.split_on = true;
		o = (struct opts){ .nsub = 3, .sublen = 300, .pbpres = true,
				   .sa_a2 = true, .big_l = k };
		build_body(&B, &o);
		r = feed_split(&a, &B, 0, B.np);
		CHECK(r == AC_AMSDUX_DONE && !a.valid && a.c.sub_misfit == 1 &&
		      nsubf == 2, "L too big in piece %d: valid %u misfit %u, %u subframes",
		      k - 1, a.valid, a.c.sub_misfit, nsubf);
	}

	/* a truncated split A-MSDU, then a whole one */
	memset(&a, 0, sizeof(a));
	a.split_on = true;
	o = (struct opts){ .nsub = 4, .sublen = 300, .pbpres = true,
			   .sa_a2 = true };
	build_body(&B, &o);
	feed_split(&a, &B, 0, 2);
	r = feed_split(&a, &B, 0, 4);
	CHECK(r == AC_AMSDUX_DONE && a.valid && nsubf == 4 &&
	      a.c.abandon[AC_AMSDUX_AB_SEQ] == 1 && a.c.split == 2,
	      "split truncated then whole: %u subframes", nsubf);

	/* packet numbers */
	{
		u64 last = 0;

		CHECK(brcms_ac_amsdux_pn_check(&last, 5) && last == 5, "PN 5");
		CHECK(!brcms_ac_amsdux_pn_check(&last, 5) && last == 5,
		      "PN 5 again refused");
		CHECK(brcms_ac_amsdux_pn_check(&last, 3) && last == 5,
		      "PN 3 passes, mac80211 judges");
		CHECK(brcms_ac_amsdux_pn_check(&last, 9) && last == 9, "PN 9");
		CHECK(!brcms_ac_amsdux_pn_check(&last, 9), "PN 9 again refused");
		CHECK(brcms_ac_amsdux_pn_check(&last, 5), "PN 5 after 9 passes");
	}

	test_p20();
	test_p21();
	test_p30();

	printf("%d checks, %d failed\n", checks, fails);
	return fails ? 1 : 0;
}
