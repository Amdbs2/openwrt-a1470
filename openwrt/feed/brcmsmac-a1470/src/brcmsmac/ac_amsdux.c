// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the plain part of the A-MSDU reception
 * (clean-room spec 38 §3.1 to §3.3, assertions A2 to A7). See
 * ac_amsdux.h. No kernel call but crc32_le, so that hosttest/amsdu.c builds
 * the same file on the PC.
 */

#include <linux/types.h>
#include <linux/crc32.h>
#include <linux/string.h>

#include "ac_amsdux.h"

const char *const brcms_ac_amsdux_ab_name[AC_AMSDUX_AB_N] = {
	"first in a run", "unmarked buffer", "marked buffer dropped",
	"short piece", "too long", "ring restarted",
};

static u16 ax_le16(const u8 *p)
{
	return p[0] | p[1] << 8;
}

static u32 ax_le32(const u8 *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | (u32)p[3] << 24;
}

/* Length of a subframe, octets 12 and 13 of its sub-header, big-endian */
static u16 ax_sublen(const u8 *p)
{
	return p[12] << 8 | p[13];
}

static u32 ax_round4(u32 v)
{
	return (v + 3) & ~3u;
}

int brcms_ac_amsdux_qos_off(const u8 *fr, unsigned int flen)
{
	unsigned int q;

	if (flen < 2 || (fr[0] & 0xfc) != 0x88)
		return -1;
	q = (fr[1] & 3) == 3 ? 30 : 24;	/* both DS bits: four addresses */
	return flen >= q + 2 ? (int)q : -1;
}

unsigned int brcms_ac_amsdux_hdrlen(const u8 *fr)
{
	unsigned int h = ((fr[1] & 3) == 3 ? 30 : 24) + 2;

	if (fr[1] & 0x80)		/* order bit of a QoS frame: HT control */
		h += 4;
	if (fr[1] & 0x40)		/* protected: CCMP header */
		h += 8;
	return h;
}

/* LLC/SNAP header of RFC 1042, as mac80211 compares it */
static const u8 ax_rfc1042[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };

/*
 * Pass 6b: can this A-MSDU go up subframe by subframe? fr: its 802.11
 * header; first: its first sub-header. Only an A-MSDU sent to an AP (ToDS
 * alone: address 3 is the destination, address 2 the source) to a unicast
 * address 1, not a fragment; the others are rebuilt and left to mac80211.
 * Returns 1 split, 0 rebuild, -1 refuse (the first destination is an
 * LLC/SNAP header: an MSDU turned into an A-MSDU by flipping bit 7 of the
 * QoS control, which CCMP does not protect; mac80211 purges such an A-MSDU).
 */
static int ax_split_ok(struct brcms_ac_amsdux *a, const u8 *fr,
		       const u8 *first)
{
	if ((fr[1] & 3) != 1) {
		a->c.nosplit_ds++;
		return 0;
	}
	/*
	 * J9 pass 30, TID: 4 bits on the air (QoS control at 24 here, ToDS
	 * alone); the packet numbers of the split have rows 0 to 7 only
	 */
	if (fr[24] & 0x08) {
		a->c.nosplit_tid++;
		return 0;
	}
	/*
	 * J9 pass 30, I3: a protected A-MSDU is split only when the driver
	 * judges its packet number behind its own window (split_prot);
	 * otherwise rebuilt, and mac80211 judges the number once, on the MPDU
	 */
	if ((fr[1] & 0x40) && !a->split_prot) {
		a->c.nosplit_prot++;
		return 0;
	}
	if (fr[4] & 1) {
		a->c.nosplit_group++;
		return 0;
	}
	if ((fr[1] & 0x04) || (fr[22] & 0x0f)) {
		a->c.nosplit_frag++;
		return 0;
	}
	if (!memcmp(first, ax_rfc1042, 6)) {
		a->c.attack++;
		return -1;
	}
	a->c.split++;
	return 1;
}

unsigned int brcms_ac_amsdux_subhdr(const struct brcms_ac_amsdux *a,
				    const u8 *sub, u8 *out)
{
	if (memcmp(sub + 6, a->wh + 10, 6))	/* SA against address 2 */
		return 0;
	memcpy(out, a->wh, a->hdrlen);
	memcpy(out + 16, sub, 6);		/* DA as address 3 */
	return a->hdrlen;
}

u64 brcms_ac_amsdux_pn(const struct brcms_ac_amsdux *a)
{
	const u8 *c = a->wh + a->hdrlen - 8;	/* CCMP header */

	return (u64)c[0] | (u64)c[1] << 8 | (u64)c[4] << 16 |
	       (u64)c[5] << 24 | (u64)c[6] << 32 | (u64)c[7] << 40;
}

unsigned int brcms_ac_amsdux_tid(const struct brcms_ac_amsdux *a)
{
	return a->wh[(a->wh[1] & 3) == 3 ? 30 : 24] & 0x0f;	/* pass 30 */
}

const char *const brcms_ac_amsdux_ch_name[AC_AMSDUX_CH_N] = {
	"index of the pieces not following", "key slot or bit 3 differ",
	"channel differs",
};

/*
 * J9 pass 30, C1: a middle or last piece (rxh) against the first piece and
 * the piece before it, in the A-MSDU being assembled; the causes found are
 * added to a->chim, the first one recorded. Clean-room spec 38b: the microcode poses
 * the pieces of one MPDU one after the other, nothing between them (§0
 * point 7), and copies the index of the buffer handed over into bits 15:10
 * of each header (§1.4): one MPDU gives indices that follow, + 1 modulo 64.
 * Bit 3 and bits 10:5 of RxStatus1 and RxChan are written before the first
 * piece and valid on every piece (§1.5). RxTSFTime is not read: stale on
 * every piece but the last (§1.5, §3.9 point 3).
 */
static void ax_chim(struct brcms_ac_amsdux *a, const u8 *rxh)
{
	u16 rs1 = ax_le16(rxh + AC_AMSDUX_RS1);
	u16 rs1f = ax_le16(a->rxh0 + AC_AMSDUX_RS1);
	u16 chan = ax_le16(rxh + AC_AMSDUX_CHAN);
	u16 chanf = ax_le16(a->rxh0 + AC_AMSDUX_CHAN);
	u8 idx = AC_AMSDUX_IDX(ax_le16(rxh + AC_AMSDUX_RS2));
	u8 exp = (a->idx_last + 1) & 63;
	u8 found = 0;
	const u16 key = AC_AMSDUX_RS1_DECATMPT | AC_AMSDUX_RS1_SLOT;

	if (idx != exp)
		found |= 1u << AC_AMSDUX_CH_IDX;
	if ((rs1 & key) != (rs1f & key))
		found |= 1u << AC_AMSDUX_CH_KEY;
	if (chan != chanf)
		found |= 1u << AC_AMSDUX_CH_CHAN;
	a->idx_last = idx;
	if (!found)
		return;
	if (!a->chim) {
		struct brcms_ac_amsdux_chrec *r = &a->ch;

		r->piece = a->n > 254 ? 255 : a->n + 1;
		r->idx_exp = exp;
		r->idx_got = idx;
		r->rs1_first = rs1f;
		r->rs1_piece = rs1;
		r->chan_first = chanf;
		r->chan_piece = chan;
	}
	a->chim |= found;
}

bool brcms_ac_amsdux_pn_check(u64 *last, u64 pn)
{
	if (pn == *last)
		return false;
	if (pn > *last)
		*last = pn;
	return true;
}

void brcms_ac_amsdux_abandon(struct brcms_ac_amsdux *a, int why)
{
	if (!a->open)
		return;
	a->open = false;
	a->c.abandon[why]++;
}

const char *const brcms_ac_amsdux_lost_name[AC_AMSDUX_LOST_N] = {
	"pad", "PLCP", "FCS", "short", "zero length", "longer than a buffer",
};

const char *const brcms_ac_amsdux_unm_name[AC_AMSDUX_UNM_N] = {
	"data of the same transmitter", "data of another transmitter",
	"management or control", "too short to tell",
};

/* J9 pass 20: the 802.11 frame of a buffer, NULL below 24 bytes */
static const u8 *ax_frame(const u8 *rxh, unsigned int rxlen)
{
	unsigned int pad = (ax_le16(rxh + AC_AMSDUX_RS1) & AC_AMSDUX_RS1_PBPRES) ?
			   2 : 0;

	if (rxlen < pad + AC_AMSDUX_PLCP + 24)
		return NULL;
	return rxh + AC_AMSDUX_RXH + pad + AC_AMSDUX_PLCP;
}

/* J9 pass 20: kind of an unmarked buffer against the open A-MSDU */
static int ax_unm_kind(const struct brcms_ac_amsdux *a, const u8 *fr,
		       bool *samesn)
{
	*samesn = false;
	if (!fr)
		return AC_AMSDUX_UNM_SHORT;
	if ((fr[0] & 0x0c) != 0x08)		/* type: not data */
		return AC_AMSDUX_UNM_MGMT;
	if (memcmp(fr + 10, a->ta, 6))
		return AC_AMSDUX_UNM_DATA;
	*samesn = (ax_le16(fr + 22) >> 4) == (a->seq >> 4);
	return AC_AMSDUX_UNM_SAME;
}

void brcms_ac_amsdux_abandon_at(struct brcms_ac_amsdux *a, int why, int sub,
				const u8 *rxh, unsigned int rxlen)
{
	struct brcms_ac_amsdux_abrec *r = &a->c.last;
	const u8 *fr = rxh ? ax_frame(rxh, rxlen) : NULL;
	bool same = false;
	unsigned int d;

	if (!a->open)
		return;
	memset(r, 0, sizeof(*r));
	r->why = why;
	r->n = a->n > 255 ? 255 : a->n;
	r->seq = a->seq;
	memcpy(r->ta, a->ta, 6);
	if (rxh) {
		r->has_rxh = true;
		r->rs1 = ax_le16(rxh + AC_AMSDUX_RS1);
		r->rs2 = ax_le16(rxh + AC_AMSDUX_RS2);
		r->prs0 = ax_le16(rxh + AC_AMSDUX_PRS0);
		r->len = rxlen > 0xffff ? 0xffff : rxlen;
		r->dt = ax_le16(rxh + AC_AMSDUX_TSF) -
			ax_le16(a->rxh0 + AC_AMSDUX_TSF);
		a->c.ab_dt[r->dt < 100 ? 0 : r->dt < 1000 ? 1 :
			   r->dt < 10000 ? 2 : 3]++;
		if (fr && (why == AC_AMSDUX_AB_SEQ || why == AC_AMSDUX_AB_UNMARKED))
			r->seq_new = ax_le16(fr + 22);
	}
	switch (why) {
	case AC_AMSDUX_AB_LOST:
		if (sub >= 0 && sub < AC_AMSDUX_LOST_N) {
			a->c.ab_lost[sub]++;
			r->sub = sub;
		}
		break;
	case AC_AMSDUX_AB_UNMARKED:
		if (sub < 0 || sub >= AC_AMSDUX_UNM_N)
			sub = ax_unm_kind(a, fr, &same);
		a->c.ab_unm[sub]++;
		if (same)
			a->c.ab_unm_samesn++;
		r->sub = sub;
		break;
	case AC_AMSDUX_AB_SEQ:
		d = ((r->seq_new >> 4) - (a->seq >> 4)) & 0xfff;
		if (!fr)
			a->c.ab_seq_other++;
		else if (!d)
			a->c.ab_seq_same++;
		else if (d == 1)
			a->c.ab_seq_next++;
		else
			a->c.ab_seq_other++;
		break;
	default:
		break;
	}
	a->c.ab_n[a->n <= 1 ? 0 : a->n == 2 ? 1 : 2]++;
	a->c.ab_total++;
	brcms_ac_amsdux_abandon(a, why);
}

/* §3.3 point 1: checks of a first (or single) piece; d at the PLCP */
static bool ax_open_ok(struct brcms_ac_amsdux *a, const u8 *d,
		       unsigned int dlen)
{
	const u8 *fr = d + AC_AMSDUX_PLCP;
	int q;

	if (dlen < AC_AMSDUX_PLCP + 26 + 14) {		/* 46 */
		a->c.short_fr++;
		goto miss;
	}
	q = brcms_ac_amsdux_qos_off(fr, dlen - AC_AMSDUX_PLCP);
	if (q < 0 || !(fr[q] & 0x80)) {
		a->c.bad_fmt++;
		goto miss;
	}
	if (!(fr[10] | fr[11] | fr[12] | fr[13] | fr[14] | fr[15]) ||
	    (fr[10] & 1)) {
		a->c.bad_addr++;
		goto miss;
	}
	/* the first sub-header must be there (longer header, CCMP) */
	if (dlen < AC_AMSDUX_PLCP + brcms_ac_amsdux_hdrlen(fr) + 14) {
		a->c.short_fr++;
		goto miss;
	}
	return true;
miss:
	a->c.miss_open++;
	return false;
}

/* §3.3 point 7 and A6, A7: the last (or single) piece closes the A-MSDU */
static void ax_close(struct brcms_ac_amsdux *a, const u8 *rxh, const u8 *d,
		     unsigned int dlen, int pos)
{
	u16 rs1 = ax_le16(rxh + AC_AMSDUX_RS1);
	u16 rs2 = ax_le16(rxh + AC_AMSDUX_RS2);
	u16 rs1f = ax_le16(a->rxh0 + AC_AMSDUX_RS1);
	u16 rs2f = ax_le16(a->rxh0 + AC_AMSDUX_RS2);

	a->open = false;
	a->c.done++;
	if (pos == AC_AMSDUX_ALONE)
		a->c.done_alone++;
	/* J9 pass 20: sent again; not after the newest complete of its TID */
	if (a->retry)
		a->c.done_retry++;
	/* pass 30: last_sn[] has 8 rows; a TID of 8 to 15 is not followed */
	if (a->tid >= 8) {
		/* nothing */
	} else if (a->have_sn & (1u << a->tid)) {
		unsigned int dsn = ((a->seq >> 4) - a->last_sn[a->tid]) & 0xfff;

		if (!dsn || dsn >= 2048)
			a->c.done_old++;
		else
			a->last_sn[a->tid] = a->seq >> 4;
	} else {
		a->have_sn |= 1u << a->tid;
		a->last_sn[a->tid] = a->seq >> 4;
	}
	if (a->prot)
		a->c.prot++;
	a->c.dec[(rs1 >> 3) & 3]++;

	a->fcs = ax_le32(d + dlen - 4);
	if (a->do_crc) {
		a->crc_val = ~a->crc;
		a->crc_ok = a->crc_val == a->fcs;
		if (rs1 & AC_AMSDUX_RS1_DECATMPT) {
			if (a->crc_ok)
				a->c.crc_dec_ok++;
			else
				a->c.crc_dec_bad++;
		} else if (a->crc_ok) {
			a->c.crc_clear_ok++;
		} else {
			a->c.crc_clear_bad++;
		}
	} else {
		a->crc_ok = -1;
		a->c.crc_skip++;
	}

	if (pos == AC_AMSDUX_LAST) {		/* A7 */
		a->c.a7_n++;
		if (ax_le16(rxh + AC_AMSDUX_CHAN) != ax_le16(a->rxh0 + AC_AMSDUX_CHAN))
			a->c.a7_chan++;
		if (memcmp(rxh + AC_AMSDUX_PRS0, a->rxh0 + AC_AMSDUX_PRS0, 12))
			a->c.a7_prs++;
		if (rs2f & AC_AMSDUX_RS2_PHYVALID)
			a->c.a7_phy_first++;
		if (rs2 & AC_AMSDUX_RS2_PHYVALID)
			a->c.a7_phy_last++;
		if (rs1f & (AC_AMSDUX_RS1_DECATMPT | AC_AMSDUX_RS1_DECERR))
			a->c.a7_dec_first++;
		if ((rs1 & AC_AMSDUX_RS1_DECATMPT) &&
		    (rs1 & AC_AMSDUX_RS1_SLOT) != (rs1f & AC_AMSDUX_RS1_SLOT))
			a->c.a7_slot++;
		if (ax_le16(rxh + AC_AMSDUX_TSF) != ax_le16(a->rxh0 + AC_AMSDUX_TSF))
			a->c.a7_tsf++;
	}
	if (a->n > a->c.max_n)
		a->c.max_n = a->n;
	if (a->len > a->c.max_len)
		a->c.max_len = a->len;
	a->valid = !a->len_bad && a->crc_ok != 0;
	/* J9 pass 30, C1: pieces of more than one MPDU, refused */
	if (a->chim) {
		unsigned int k;

		for (k = 0; k < AC_AMSDUX_CH_N; k++)
			if (a->chim & (1u << k))
				a->c.chim[k]++;
		a->c.chim_total++;
		a->ch.chim = a->chim;
		a->ch.n = a->n > 255 ? 255 : a->n;
		a->ch.seq = a->seq;
		memcpy(a->ch.ta, a->ta, 6);
		a->valid = false;
	}
}

int brcms_ac_amsdux_piece(struct brcms_ac_amsdux *a, const u8 *rxh,
			  unsigned int rxlen, unsigned int *off,
			  unsigned int *n)
{
	u16 rs1 = ax_le16(rxh + AC_AMSDUX_RS1);
	u16 rs2 = ax_le16(rxh + AC_AMSDUX_RS2);
	u16 prs0 = ax_le16(rxh + AC_AMSDUX_PRS0);
	int pos = (rs2 >> 1) & 3;
	unsigned int pad = (rs1 & AC_AMSDUX_RS1_PBPRES) ? 2 : 0;
	unsigned int dlen, body, got, exp, start, take, avail, mic;
	const u8 *d;
	int sp, lw;

	a->c.pieces[pos]++;
	if (pad)
		a->c.pbpres[pos]++;

	/* §3.2 steps 1, 2, 4, 5: a marked buffer the host drops */
	if (rxlen < pad) {
		a->c.lost_pad++;
		lw = AC_AMSDUX_LOST_PAD;
		goto lost;
	}
	if (prs0 & AC_AMSDUX_PRS0_BAD) {
		a->c.lost_plcp++;
		lw = AC_AMSDUX_LOST_PLCP;
		goto lost;
	}
	if (rs1 & AC_AMSDUX_RS1_FCSERR) {
		a->c.lost_fcs++;
		a->c.fcs_pos[pos]++;	/* J9 pass 21, C4 */
		lw = AC_AMSDUX_LOST_FCS;
		goto lost;
	}
	dlen = rxlen - pad;
	if (dlen < 8) {
		a->c.lost_short++;
		lw = AC_AMSDUX_LOST_SHORT;
		goto lost;
	}
	d = rxh + AC_AMSDUX_RXH + pad;

	switch (pos) {
	case AC_AMSDUX_FIRST:
	case AC_AMSDUX_ALONE:
		if (a->open) {
			a->c.bad_seq++;
			brcms_ac_amsdux_abandon_at(a, AC_AMSDUX_AB_SEQ, -1, rxh,
						   rxlen);
		}
		if (!ax_open_ok(a, d, dlen))
			return AC_AMSDUX_DROP;
		a->prot = d[AC_AMSDUX_PLCP + 1] & 0x40;
		a->hdrlen = brcms_ac_amsdux_hdrlen(d + AC_AMSDUX_PLCP);
		body = AC_AMSDUX_PLCP + a->hdrlen;
		if (pos == AC_AMSDUX_ALONE &&
		    dlen < body + 14 + (a->prot ? 8 : 0) + 4) {
			a->c.short_fr++;
			a->c.miss_open++;
			return AC_AMSDUX_DROP;
		}
		a->split = false;
		if (a->split_on) {			/* pass 6b */
			sp = ax_split_ok(a, d + AC_AMSDUX_PLCP, d + body);
			if (sp < 0) {
				a->c.miss_open++;
				return AC_AMSDUX_DROP;
			}
			if (sp) {
				u8 *w = a->wh;

				a->split = true;
				memcpy(w, d + AC_AMSDUX_PLCP, a->hdrlen);
				w[(w[1] & 3) == 3 ? 30 : 24] &= ~0x80;
			}
		}
		a->open = true;
		a->n = 0;
		a->len = 0;
		a->len_bad = 0;
		/* J9 pass 20: who sent it, its number, sent again or not */
		{
			const u8 *fr = d + AC_AMSDUX_PLCP;
			int q = brcms_ac_amsdux_qos_off(fr, dlen - AC_AMSDUX_PLCP);

			a->seq = ax_le16(fr + 22);
			memcpy(a->ta, fr + 10, 6);
			a->tid = q >= 0 ? fr[q] & 0x0f : 0;	/* pass 30 */
			a->retry = fr[1] & 0x08;
			if (a->retry)
				a->c.open_retry++;
		}
		a->crc = ~0u;
		a->do_crc = !a->prot || a->crc_prot;
		a->idx_last = AC_AMSDUX_IDX(rs2);	/* pass 30, C1 */
		a->chim = 0;
		memcpy(a->rxh0, rxh, AC_AMSDUX_RXH);
		memcpy(a->plcp, d, AC_AMSDUX_PLCP);
		mic = a->prot ? 8 : 0;
		got = dlen - body;
		a->sub_off = body;
		a->sub_len = ax_sublen(d + body);
		if (pos == AC_AMSDUX_FIRST) {
			exp = ax_round4(14u + a->sub_len);
			avail = got;
		} else {
			exp = 14u + a->sub_len + mic + 4;
			avail = got - mic - 4;
		}
		start = AC_AMSDUX_PLCP;
		break;
	case AC_AMSDUX_MID:
		if (!a->open) {
			a->c.bad_seq++;
			return AC_AMSDUX_DROP;
		}
		if (dlen < 14 + 1) {
			a->c.short_fr++;
			brcms_ac_amsdux_abandon_at(a, AC_AMSDUX_AB_SHORT, -1, rxh,
						   rxlen);
			return AC_AMSDUX_DROP;
		}
		got = dlen;
		a->sub_off = 0;
		a->sub_len = ax_sublen(d);
		exp = ax_round4(14u + a->sub_len);
		avail = got;
		start = 0;
		break;
	default:		/* AC_AMSDUX_LAST */
		if (!a->open) {
			a->c.bad_seq++;
			return AC_AMSDUX_DROP;
		}
		if (dlen < 14 + 4 + (a->prot ? 8 : 0)) {
			a->c.short_fr++;
			brcms_ac_amsdux_abandon_at(a, AC_AMSDUX_AB_SHORT, -1, rxh,
						   rxlen);
			return AC_AMSDUX_DROP;
		}
		mic = a->prot ? 8 : 0;
		got = dlen;
		a->sub_off = 0;
		a->sub_len = ax_sublen(d);
		exp = 14u + a->sub_len + mic + 4;
		avail = got - mic - 4;
		start = 0;
		break;
	}

	/* J9 pass 30, C1: a middle or last piece is of the MPDU of the first */
	if (pos == AC_AMSDUX_MID || pos == AC_AMSDUX_LAST)
		ax_chim(a, rxh);

	/* pass 6b: where the subframe of this piece lies, and if it fits */
	a->sub_off += AC_AMSDUX_RXH + pad;
	a->sub_fits = 14u + a->sub_len <= avail;
	if (a->split && !a->sub_fits)
		a->c.sub_misfit++;

	/* A4, counted rather than refused (§3.12 point 5) */
	if (got != exp) {
		a->c.len_bad[pos]++;
		if (a->len_bad < 255)
			a->len_bad++;
	}

	take = dlen - start;
	if (pos == AC_AMSDUX_LAST || pos == AC_AMSDUX_ALONE)
		take -= 4;			/* FCS */
	if (a->n >= AC_AMSDUX_MAXN || (a->cap && a->len + take > a->cap)) {
		brcms_ac_amsdux_abandon_at(a, AC_AMSDUX_AB_LONG, -1, rxh, rxlen);
		return AC_AMSDUX_DROP;
	}
	a->n++;
	if (a->do_crc)
		a->crc = crc32_le(a->crc, d + start, take);
	a->len += take;
	*off = AC_AMSDUX_RXH + pad + start;
	*n = take;

	if (pos == AC_AMSDUX_LAST || pos == AC_AMSDUX_ALONE) {
		ax_close(a, rxh, d, dlen, pos);
		return AC_AMSDUX_DONE;
	}
	return AC_AMSDUX_MORE;

lost:
	brcms_ac_amsdux_abandon_at(a, AC_AMSDUX_AB_LOST, lw, rxh, rxlen);
	return AC_AMSDUX_DROP;
}

/* J9 pass 21: index of bits 15:10 of RxStatus2 (clean-room spec 38b §1.4, C2) */
const char *const brcms_ac_amsdux_iw_name[AC_AMSDUX_IW_N] = {
	"outside an A-MSDU",
	"after an orphan first piece",
	"after an open A-MSDU of 2 pieces or more",
	"inside an A-MSDU",
};

int brcms_ac_amsdux_idx_place(const struct brcms_ac_amsdux *a, u16 rs2)
{
	int pos = (rs2 >> 1) & 3;

	if (!a->open)
		return AC_AMSDUX_IW_OUT;
	if ((rs2 & AC_AMSDUX_RS2_AMSDU) &&
	    (pos == AC_AMSDUX_MID || pos == AC_AMSDUX_LAST))
		return AC_AMSDUX_IW_INRUN;
	return a->n <= 1 ? AC_AMSDUX_IW_ORPHAN : AC_AMSDUX_IW_ENDS;
}

unsigned int brcms_ac_amsdux_idx_step(struct brcms_ac_amsdux_idx *t, u16 rs2,
				      int w)
{
	unsigned int i = AC_AMSDUX_IDX(rs2), d;

	t->hdrs++;
	if (!t->have) {
		t->have = true;
		t->last = i;
		return 0;
	}
	d = (i - t->last - 1) & 63;
	t->last = i;
	if (w < 0 || w >= AC_AMSDUX_IW_N)
		w = AC_AMSDUX_IW_OUT;
	t->st[w][d == 0 ? AC_AMSDUX_IS_1 : d == 1 ? AC_AMSDUX_IS_2 :
		 AC_AMSDUX_IS_3]++;
	t->missed += d;
	return d;
}

void brcms_ac_amsdux_idx_reset(struct brcms_ac_amsdux_idx *t)
{
	t->have = false;
}
