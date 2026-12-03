// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: receive statistics by rate and by chain, plain part.
 * See ac_rxstx.h.
 */
#include <linux/types.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/string.h>

#include "ac_rxstx.h"

/* What became of an MPDU before the cells */
enum {
	AC_RXSTX_KIND_OK = 0,
	AC_RXSTX_KIND_PLCPBAD,
	AC_RXSTX_KIND_NORATE,
	AC_RXSTX_KIND_SHORT,
};

static const u8 ac_rxstx_kind_cnt[] = {
	[AC_RXSTX_KIND_PLCPBAD] = AC_RXSTX_C_PLCPBAD_G,
	[AC_RXSTX_KIND_NORATE] = AC_RXSTX_C_NORATE_G,
	[AC_RXSTX_KIND_SHORT] = AC_RXSTX_C_SHORT_G,
};

void brcms_ac_rxstx_reset(struct brcms_ac_rxstx *s)
{
	memset(s, 0, sizeof(*s));
	s->pend_i = -1;
}

bool brcms_ac_rxstx_starts(u16 rs2)
{
	unsigned int pos = (rs2 >> 1) & 3;

	return !(rs2 & AC_RXSTX_RS2_AMSDU) || pos == 1 || pos == 3;
}

bool brcms_ac_rxstx_null_plcp(const u8 *plcp)
{
	return !plcp[0] && !plcp[1] && !plcp[2];
}

u32 brcms_ac_rxstx_key(unsigned int ft, const u8 *p)
{
	unsigned int mcs, nss = 1, bw = 0;
	u32 k = ft & 3;

	switch (ft & 3) {
	case AC_RXSTX_FT_CCK:		/* SIGNAL, 100 kb/s units: rate in 500 */
		mcs = p[0] / 5;
		break;
	case AC_RXSTX_FT_OFDM:		/* RATE, 4 bits */
		mcs = p[0] & 0xf;
		break;
	case AC_RXSTX_FT_HT:		/* HT-SIG (clean-room spec 11 §3.7) */
		mcs = p[0] & 0x7f;
		nss = mcs < 32 ? mcs / 8 + 1 : 1;
		bw = (p[0] & 0x80) ? 1 : 0;
		if (p[3] & 0x80)
			k |= AC_RXSTX_K_SGI;
		if (p[3] & 0x40)
			k |= AC_RXSTX_K_LDPC;
		if (p[3] & 0x30)
			k |= AC_RXSTX_K_STBC;
		break;
	default:			/* VHT-SIG-A */
		mcs = p[3] >> 4;
		nss = ((p[1] >> 2) & 7) + 1;
		if (p[0] & 0x08) {
			k |= AC_RXSTX_K_STBC;
			nss >>= 1;
		}
		bw = p[0] & 3;
		if (p[3] & 0x01)
			k |= AC_RXSTX_K_SGI;
		if (p[3] & 0x04)
			k |= AC_RXSTX_K_LDPC;
		break;
	}
	nss = nss < 1 ? 1 : nss > 4 ? 4 : nss;
	k |= (mcs & 0x7f) << 2;
	k |= (nss - 1) << 9;
	k |= (bw & 3) << 11;
	return k;
}

unsigned int brcms_ac_rxstx_rank(u32 rank)
{
	unsigned int b = 0;

	if (!rank)
		return 0;
	while (rank && b < AC_RXSTX_NRANK - 1) {
		b++;
		rank >>= 1;
	}
	return b;
}

static int ac_rxstx_cell(struct brcms_ac_rxstx *s, u32 key)
{
	u32 i;

	for (i = 0; i < s->ncell; i++)
		if (s->cell[i].key == key)
			return i;
	if (s->ncell >= AC_RXSTX_NCELL)
		return -1;
	s->cell[i].key = key;
	s->ncell = i + 1;
	return i;
}

/* The MPDUs of the PPDU in progress will not get its RSSI */
static void ac_rxstx_pend_lost(struct brcms_ac_rxstx *s)
{
	s->c[AC_RXSTX_C_RS_LOST_G] += s->pend[0];
	s->c[AC_RXSTX_C_RS_LOST_B] += s->pend[1];
	s->pend[0] = s->pend[1] = 0;
	s->pend_i = -1;
}

void brcms_ac_rxstx_break(struct brcms_ac_rxstx *s)
{
	ac_rxstx_pend_lost(s);
	s->agg_open = false;
	s->mp_open = false;
}

/* A PLCP that is not null: a new PPDU */
static void ac_rxstx_ppdu_open(struct brcms_ac_rxstx *s, bool known, u32 key)
{
	if (s->agg_open || s->pend[0] || s->pend[1]) {
		s->c[AC_RXSTX_C_PPDU_LOST]++;
		ac_rxstx_pend_lost(s);
	}
	s->agg_open = known;
	s->agg_key = key;
	s->agg_rank = 0;
}

/* Bit 8: the PPDU is closed, its RSSI goes to the MPDUs waiting for it */
static void ac_rxstx_ppdu_close(struct brcms_ac_rxstx *s,
				const struct brcms_ac_rxstx_in *in)
{
	struct brcms_ac_rxstx_cell *c;
	unsigned int b, ch;

	if (s->pend_i >= 0 && (s->pend[0] || s->pend[1])) {
		c = &s->cell[s->pend_i];
		for (b = 0; b < 2; b++) {
			c->rs_n[b] += s->pend[b];
			for (ch = 0; ch < AC_RXSTX_NCHAIN; ch++)
				c->rs_sum[b][ch] += (s64)s->pend[b] * in->pwr[ch];
		}
	}
	s->pend[0] = s->pend[1] = 0;
	s->pend_i = -1;
	s->agg_open = false;
	s->c[AC_RXSTX_C_PPDU]++;
}

/* The buffer that ends an MPDU (in: its header) */
static void ac_rxstx_finish(struct brcms_ac_rxstx *s, unsigned int kind,
			    u32 key, bool first, u32 rank, bool sta,
			    const struct brcms_ac_rxstx_in *in)
{
	unsigned int bad = (in->rs1 & AC_RXSTX_RS1_FCSERR) ? 1 : 0;
	bool last = in->rs2 & AC_RXSTX_RS2_PHYVALID;
	struct brcms_ac_rxstx_cell *c;
	unsigned int place;
	int i;

	if (kind != AC_RXSTX_KIND_OK) {
		s->c[ac_rxstx_kind_cnt[kind] + bad]++;
	} else if (!sta) {
		s->c[AC_RXSTX_C_NOTSTA_G + bad]++;
	} else {
		i = ac_rxstx_cell(s, key);
		if (i < 0) {
			s->c[AC_RXSTX_C_FULL_G + bad]++;
		} else {
			c = &s->cell[i];
			place = first ? (last ? AC_RXSTX_P_ALONE : AC_RXSTX_P_FIRST) :
					(last ? AC_RXSTX_P_LAST : AC_RXSTX_P_MIDDLE);
			c->n[bad]++;
			c->pos[bad][place]++;
			s->c[AC_RXSTX_C_GOOD + bad]++;
			s->c[(bad ? AC_RXSTX_C_RANK_B : AC_RXSTX_C_RANK_G) +
			     brcms_ac_rxstx_rank(rank)]++;
			if (s->pend_i != i && (s->pend[0] || s->pend[1]))
				ac_rxstx_pend_lost(s);
			s->pend_i = i;
			s->pend[bad]++;
		}
	}
	if (last)
		ac_rxstx_ppdu_close(s, in);
}

void brcms_ac_rxstx_buf(struct brcms_ac_rxstx *s,
			const struct brcms_ac_rxstx_in *in)
{
	bool marked = in->rs2 & AC_RXSTX_RS2_AMSDU;
	unsigned int pos = (in->rs2 >> 1) & 3;
	unsigned int ft = in->prs0 & 3, kind = AC_RXSTX_KIND_OK;
	bool first = false;
	u32 key = 0, rank = 0;

	if (!brcms_ac_rxstx_starts(in->rs2)) {
		/* a middle (0) or last (2) piece */
		if (!s->mp_open) {
			s->c[AC_RXSTX_C_ORPHAN]++;
			if (pos == 2 && (in->rs2 & AC_RXSTX_RS2_PHYVALID))
				ac_rxstx_ppdu_close(s, in);
			return;
		}
		if (pos == 0)
			return;
		s->mp_open = false;
		ac_rxstx_finish(s, s->mp_kind, s->mp_key, s->mp_first,
				s->mp_rank, s->mp_sta, in);
		return;
	}
	if (s->mp_open) {
		s->c[AC_RXSTX_C_NOEND]++;
		s->mp_open = false;
	}
	if (in->prs0 & AC_RXSTX_PRS0_BAD) {
		kind = AC_RXSTX_KIND_PLCPBAD;
		/* a PLCP the PHY refused: a PPDU of its own, rate unknown */
		if (in->plcp && !brcms_ac_rxstx_null_plcp(in->plcp))
			ac_rxstx_ppdu_open(s, false, 0);
	} else if (!in->plcp) {
		kind = AC_RXSTX_KIND_SHORT;
	} else if (ft >= AC_RXSTX_FT_HT && brcms_ac_rxstx_null_plcp(in->plcp)) {
		if (!s->agg_open || AC_RXSTX_K_FT(s->agg_key) != ft) {
			kind = AC_RXSTX_KIND_NORATE;
		} else {
			key = s->agg_key;
			rank = ++s->agg_rank;
		}
	} else {
		key = brcms_ac_rxstx_key(ft, in->plcp);
		first = true;
		ac_rxstx_ppdu_open(s, true, key);
	}
	if (marked && pos == 1) {
		s->mp_open = true;
		s->mp_kind = kind;
		s->mp_key = key;
		s->mp_first = first;
		s->mp_rank = rank;
		s->mp_sta = in->sta;
		return;
	}
	ac_rxstx_finish(s, kind, key, first, rank, in->sta, in);
}

void brcms_ac_rxstx_diff(const struct brcms_ac_rxstx *now,
			 const struct brcms_ac_rxstx *prev,
			 struct brcms_ac_rxstx *d)
{
	u32 i, n = now->ncell, b, k;

	if (n > AC_RXSTX_NCELL)
		n = AC_RXSTX_NCELL;
	memset(d, 0, sizeof(*d));
	d->ncell = n;
	for (i = 0; i < AC_RXSTX_C_N; i++)
		d->c[i] = now->c[i] - prev->c[i];
	for (i = 0; i < n; i++) {
		const struct brcms_ac_rxstx_cell *a = &now->cell[i], *p;
		struct brcms_ac_rxstx_cell *c = &d->cell[i];

		*c = *a;
		if (i >= prev->ncell || prev->cell[i].key != a->key)
			continue;
		p = &prev->cell[i];
		for (b = 0; b < 2; b++) {
			c->n[b] -= p->n[b];
			c->rs_n[b] -= p->rs_n[b];
			for (k = 0; k < AC_RXSTX_P_N; k++)
				c->pos[b][k] -= p->pos[b][k];
			for (k = 0; k < AC_RXSTX_NCHAIN; k++)
				c->rs_sum[b][k] -= p->rs_sum[b][k];
		}
	}
}

static const char *const ac_rxstx_bw[4] = { "20", "40", "80", "160" };
/* OFDM rate in Mb/s by the low 3 bits of RATE (clean-room spec 11 §4.3) */
static const u8 ac_rxstx_ofdm[8] = { 48, 24, 12, 6, 54, 36, 18, 9 };

int brcms_ac_rxstx_key_str(u32 k, char *s, size_t n)
{
	unsigned int m = AC_RXSTX_K_MCS(k);

	switch (AC_RXSTX_K_FT(k)) {
	case AC_RXSTX_FT_CCK:
		return snprintf(s, n, "CCK %u.%u Mb/s", m / 2, (m & 1) * 5);
	case AC_RXSTX_FT_OFDM:
		return snprintf(s, n, "OFDM %u Mb/s", ac_rxstx_ofdm[m & 7]);
	default:
		return snprintf(s, n, "%s MCS %u %uss %s MHz%s%s%s",
				AC_RXSTX_K_FT(k) == AC_RXSTX_FT_HT ? "HT" : "VHT",
				m, AC_RXSTX_K_NSS(k), ac_rxstx_bw[AC_RXSTX_K_BW(k)],
				(k & AC_RXSTX_K_SGI) ? " SGI" : "",
				(k & AC_RXSTX_K_LDPC) ? " LDPC" : "",
				(k & AC_RXSTX_K_STBC) ? " STBC" : "");
	}
}

int brcms_ac_rxstx_mean_str(const s64 *sum, u32 n, unsigned int mask,
			    char *s, size_t len)
{
	unsigned int ch;
	int w = 0;

	if (!len)
		return 0;
	s[0] = 0;
	for (ch = 0; ch < AC_RXSTX_NCHAIN; ch++) {
		s64 t, a;

		if (!(mask & (1u << ch)))
			continue;
		if ((size_t)w >= len)
			break;
		if (w)
			w += snprintf(s + w, len - w, "/");
		if ((size_t)w >= len)
			break;
		if (!n) {
			w += snprintf(s + w, len - w, "-");
			continue;
		}
		/* tenths, rounded half away from zero */
		t = sum[ch] * 10;
		a = t < 0 ? -t : t;
		a = div_u64((u64)a + n / 2, n);
		w += snprintf(s + w, len - w, "%s%u.%u", t < 0 && a ? "-" : "",
			      (unsigned int)(a / 10), (unsigned int)(a % 10));
	}
	return w;
}

u32 brcms_ac_rxstx_bad_bp(u32 good, u32 bad)
{
	u64 t = (u64)good + bad;

	if (!t)
		return 0;
	return (u32)div64_u64((u64)bad * 10000 + t / 2, t);
}
