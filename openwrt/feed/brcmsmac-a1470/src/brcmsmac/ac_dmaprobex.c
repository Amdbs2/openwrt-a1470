// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the plain part of the probe of DMA coherence in
 * reception. See ac_dmaprobex.h. No kernel call but crc32_le,
 * so that hosttest/dmaprobe.c builds it on the PC.
 */

#include <linux/types.h>
#include <linux/crc32.h>
#include <linux/string.h>

#include "ac_dmaprobex.h"

static u16 px_le16(const u8 *p)
{
	return p[0] | p[1] << 8;
}

static u32 px_le32(const u8 *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (u32)p[3] << 24;
}

/*
 * Word at offset off: the cookie in the high half, the word index xor 0xf000
 * in the low half. The first word thus reads as an RxFrameSize of 0xf000 or
 * more, never plausible for a buffer of 2048 bytes, and no two words of a
 * buffer are equal; the cookie changes at each post.
 */
u32 brcms_ac_probex_word(u16 cookie, unsigned int off)
{
	return (u32)cookie << 16 | (0xf000 ^ (off >> 2));
}

void brcms_ac_probex_fill_n(u8 *buf, u16 cookie, unsigned int n)
{
	unsigned int off;
	u32 w;

	for (off = 0; off + 4 <= n; off += 4) {
		w = brcms_ac_probex_word(cookie, off);
		buf[off] = w;
		buf[off + 1] = w >> 8;
		buf[off + 2] = w >> 16;
		buf[off + 3] = w >> 24;
	}
}

void brcms_ac_probex_fill(u8 *buf, u16 cookie)
{
	brcms_ac_probex_fill_n(buf, cookie, AC_PROBEX_ZONE);
}

bool brcms_ac_probex_first_word(const u8 *buf, u16 cookie)
{
	return px_le32(buf) == brcms_ac_probex_word(cookie, 0);
}

/* Bytes [off, off + n) of buf equal the pattern (off and n multiples of 4) */
static bool px_is_pat(const u8 *buf, u16 cookie, unsigned int off,
		      unsigned int n)
{
	unsigned int o;

	for (o = off; o < off + n; o += 4)
		if (px_le32(buf + o) != brcms_ac_probex_word(cookie, o))
			return false;
	return true;
}

/* J9 pass 12b: every word of every line is read (all lines are touched) */
u64 brcms_ac_probex_pat_lines(const u8 *buf, u16 cookie)
{
	unsigned int l, o;
	u64 m = 0;
	bool p;

	for (l = 0; l < AC_PROBEX_NLINE; l++) {
		p = true;
		for (o = l * AC_PROBEX_LINE; o < (l + 1) * AC_PROBEX_LINE; o += 4)
			p &= px_le32(buf + o) == brcms_ac_probex_word(cookie, o);
		if (p)
			m |= 1ull << l;
	}
	return m;
}

void brcms_ac_probex_judge(const u8 *buf, u16 cookie,
			   struct brcms_ac_probex_res *r)
{
	unsigned int l, end, full, tail, pad, n;
	u16 rs1, rs2;
	const u8 *fr;

	memset(r, 0, sizeof(*r));
	r->first = r->last = -1;
	for (l = 0; l < AC_PROBEX_NLINE; l++) {
		if (!px_is_pat(buf, cookie, l * AC_PROBEX_LINE, AC_PROBEX_LINE))
			continue;
		r->pat |= 1ull << l;
		if (r->first < 0)
			r->first = l;
		r->last = l;
		r->npat++;
	}
	r->len = px_le16(buf);
	if (r->pat & 1) {			/* header never seen */
		r->cls = AC_PROBEX_INTACT;
		return;
	}
	rs1 = px_le16(buf + AC_PROBEX_RS1);
	rs2 = px_le16(buf + AC_PROBEX_RS2);
	pad = (rs1 & AC_PROBEX_RS1_PBPRES) ? 2 : 0;
	r->amsdu = rs2 & AC_PROBEX_RS2_AMSDU;
	r->dec = rs1 & AC_PROBEX_RS1_DECATMPT;
	/*
	 * Plausible header: the PLCP and the FCS at least, and the whole frame
	 * in the buffer. A middle piece of an A-MSDU has neither PLCP nor 802.11
	 * header (clean-room spec 38 §3.1): only the bound of the buffer and a non-null
	 * length for it.
	 */
	if (!r->len || AC_PROBEX_RXH + r->len > AC_PROBEX_ZONE ||
	    (!r->amsdu && r->len < pad + AC_PROBEX_PLCP + 10 + 4)) {
		r->cls = AC_PROBEX_OTHER;
		return;
	}
	/* lines of [0, 40 + len): the full ones, and the last if 4 bytes or more */
	end = AC_PROBEX_RXH + r->len;
	full = end / AC_PROBEX_LINE;
	tail = end % AC_PROBEX_LINE & ~3u;
	r->pat_frame = r->pat & (full >= 64 ? ~0ull : (1ull << full) - 1);
	if (tail && px_is_pat(buf, cookie, full * AC_PROBEX_LINE, tail))
		r->pat_frame |= 1ull << full;

	if (!r->amsdu && !r->dec) {
		fr = buf + AC_PROBEX_RXH + pad + AC_PROBEX_PLCP;
		n = r->len - pad - AC_PROBEX_PLCP;
		r->crc = ~crc32_le(~0u, fr, n - 4);
		r->fcs = px_le32(fr + n - 4);
		r->crc_ok = r->crc == r->fcs;
	}
	if (rs1 & AC_PROBEX_RS1_FCSERR) {
		r->cls = AC_PROBEX_FCSERR;
		return;
	}
	if (r->pat_frame) {
		r->cls = AC_PROBEX_WRONG;
		return;
	}
	if (r->amsdu || r->dec) {
		r->cls = AC_PROBEX_RIGHT_CLEAN;
		return;
	}
	r->crc_used = true;
	r->cls = r->crc_ok ? AC_PROBEX_RIGHT_CRC : AC_PROBEX_WRONG;
}

unsigned int brcms_ac_probex_slot_mode(unsigned int i, unsigned int every,
				       unsigned int mode)
{
	static const u8 allh[4] = {
		AC_PROBEX_WITNESS, AC_PROBEX_HIGH, AC_PROBEX_HCLEAN, AC_PROBEX_HINV,
	};
	/* J9 pass 12: the L1 clean between the dirty and the clean pattern */
	static const u8 alll1[4] = {
		AC_PROBEX_WITNESS, AC_PROBEX_HIGH, AC_PROBEX_L1, AC_PROBEX_HCLEAN,
	};
	/* J9 pass 12b: the witness and the three states before the return */
	static const u8 alli[4] = {
		AC_PROBEX_WITNESS, AC_PROBEX_IINV, AC_PROBEX_ICLEAN, AC_PROBEX_IREAD,
	};

	if (mode == AC_PROBEX_OFF || mode > AC_PROBEX_MAX || !every ||
	    i >= AC_PROBEX_NSLOT || i % every)
		return 0;
	if (mode == AC_PROBEX_ALL)
		return 1 + (i / every) % 3;
	if (mode == AC_PROBEX_ALLH)
		return allh[(i / every) % 4];
	if (mode == AC_PROBEX_ALLL1)
		return alll1[(i / every) % 4];
	if (mode == AC_PROBEX_ALLI)
		return alli[(i / every) % 4];
	return mode;
}

/* J9 pass 12, part B: route of a frame on the coherent path */
unsigned int brcms_ac_cohx_route(unsigned int flen, bool amsdu, bool monitor)
{
	if (amsdu)
		return AC_COHX_AMSDU;
	if (monitor)
		return AC_COHX_MONITOR;
	if (flen < AC_COHX_COPYMAX)
		return AC_COHX_SHORT;
	return AC_COHX_UP;
}

unsigned int brcms_ac_cohx_lines(unsigned int off, unsigned int n,
				 unsigned int max, unsigned int line,
				 unsigned int *first)
{
	unsigned int a, e;

	*first = 0;
	if (!n || !line || off >= max)
		return 0;
	e = n > max - off ? max : off + n;
	a = off & ~(line - 1);
	e = (e + line - 1) & ~(line - 1);
	if (e > ((max + line - 1) & ~(line - 1)))
		e = (max + line - 1) & ~(line - 1);
	*first = a / line;
	return (e - a) / line;
}

void brcms_ac_probex_cnt_reset(struct brcms_ac_probex_cnt *c)
{
	memset(c, 0, sizeof(*c));
	c->pa_min = ~0ull;
}

void brcms_ac_probex_cnt_pa(struct brcms_ac_probex_cnt *c, u64 pa)
{
	if (pa < c->pa_min)
		c->pa_min = pa;
	if (pa > c->pa_max)
		c->pa_max = pa;
}

void brcms_ac_probex_book_reset(struct brcms_ac_probex_book *b)
{
	memset(b, 0, sizeof(*b));
}

/* A non-null cookie, different at each post */
u16 brcms_ac_probex_cookie(struct brcms_ac_probex_book *b)
{
	if (!++b->cookie)
		b->cookie = 1;
	return b->cookie;
}

bool brcms_ac_probex_put(struct brcms_ac_probex_book *b, unsigned int i,
			 const struct brcms_ac_probex_slot *n,
			 struct brcms_ac_probex_slot *old)
{
	bool had;

	if (i >= AC_PROBEX_NSLOT)
		return false;
	had = b->s[i].page;
	if (old)
		*old = b->s[i];
	if (!had)
		b->held++;
	b->s[i] = *n;
	if (!n->page) {
		memset(&b->s[i], 0, sizeof(b->s[i]));
		b->held--;
	}
	return had;
}

/* ---------------------------------------------------------------------- */
/* J9 pass 11, part A: transmission                                        */
/* ---------------------------------------------------------------------- */

bool brcms_ac_txprobex_seg_bad(u32 addr, unsigned int len)
{
	unsigned int head = (64 - (addr & 63)) & 63, r;

	if (len <= 128 || len <= head)
		return false;
	r = (len - head) % 128;
	return r >= 1 && r <= 4;
}

unsigned int brcms_ac_txprobex_split(u32 a0, unsigned int pre,
				     unsigned int base, unsigned int flen)
{
	unsigned int k, s;

	for (k = 0; k < AC_TXPROBEX_SHIFT; k++) {
		s = base + k;
		if (s > flen || flen - s < AC_TXPROBEX_MIN)
			return 0;
		if (!brcms_ac_txprobex_seg_bad(a0, pre + s) &&
		    !brcms_ac_txprobex_seg_bad(0, flen - s))
			return s;
	}
	return 0;
}

static u16 px_be16(const u8 *p)
{
	return p[0] << 8 | p[1];
}

int brcms_ac_txprobex_kind(const u8 *body, unsigned int n, u16 *seq)
{
	static const u8 snap[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };
	const u8 *ip = body + 8;
	unsigned int ihl, type;
	u16 et;

	*seq = 0;
	if (n < 8 || memcmp(body, snap, sizeof(snap)))
		return 0;
	et = px_be16(body + 6);
	if (et == 0x888e)
		return 2;
	n -= 8;
	if (et == 0x0800) {
		if (n < 20 || (ip[0] >> 4) != 4 || ip[9] != 1)
			return 0;
		ihl = (ip[0] & 15) * 4;
		/* not a fragment other than the first */
		if (ihl < 20 || n < ihl + 8 || (px_be16(ip + 6) & 0x1fff))
			return 0;
		type = ip[ihl];
		if (type != 0 && type != 8)
			return 0;
		*seq = px_be16(ip + ihl + 6);
		return 1;
	}
	if (et == 0x86dd) {
		if (n < 40 + 8 || (ip[0] >> 4) != 6 || ip[6] != 58)
			return 0;
		type = ip[40];
		if (type != 128 && type != 129)
			return 0;
		*seq = px_be16(ip + 40 + 6);
		return 1;
	}
	return 0;
}

bool brcms_ac_probex_get(struct brcms_ac_probex_book *b, unsigned int i,
			 struct brcms_ac_probex_slot *out)
{
	if (!brcms_ac_probex_held(b, i)) {
		if (out)
			memset(out, 0, sizeof(*out));
		return false;
	}
	if (out)
		*out = b->s[i];
	memset(&b->s[i], 0, sizeof(b->s[i]));
	b->held--;
	return true;
}
