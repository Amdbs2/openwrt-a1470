// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: plain part of the transmit push (ac_txpushx.h). No kernel
 * call: built on the PC by hosttest/txpush.c.
 */
#include "ac_txpushx.h"

unsigned int brcms_ac_txpx_lim(int depth, unsigned int ndesc, bool data_fifo)
{
	unsigned int d;

	if (!data_fifo || depth <= 0)
		d = AC_TXPX_DEPTH_DEF;
	else
		d = depth;
	if (d < AC_TXPX_DEPTH_MIN)
		d = AC_TXPX_DEPTH_MIN;
	if (d > ndesc - 2)
		d = ndesc - 2;
	return d;
}

bool brcms_ac_txpx_refuse(unsigned int used, unsigned int lim)
{
	return used >= lim + 1;
}

bool brcms_ac_txpx_two(unsigned int used, unsigned int lim)
{
	return used + 2 <= lim + 1;
}

bool brcms_ac_txpx_stop(unsigned int after, unsigned int lim)
{
	return after >= lim;
}

bool brcms_ac_txpx_wake(unsigned int after, unsigned int lim)
{
	return brcms_ac_txpx_wake_at(after, lim,
				     brcms_ac_txpx_gap(AC_TXPX_WAKE_GAP, lim));
}

/* J9 pass 18 */
unsigned int brcms_ac_txpx_gap(int gap, unsigned int lim)
{
	unsigned int g = gap <= 0 ? AC_TXPX_WAKE_GAP : (unsigned int)gap;

	if (lim < 2)
		return 1;
	if (g > lim - 1)
		g = lim - 1;
	return g < 1 ? 1 : g;
}

bool brcms_ac_txpx_wake_at(unsigned int after, unsigned int lim,
			   unsigned int gap)
{
	return after + gap <= lim;
}

unsigned int brcms_ac_txpx_bin8(unsigned int n)
{
	return !n ? 0 : n <= 4 ? 1 : n <= 8 ? 2 : n <= 16 ? 3 : n <= 32 ? 4 :
	       n <= 64 ? 5 : n <= 128 ? 6 : 7;
}

/*
 * bits / (r500 / 2) Mb/s = 16 * bytes / r500 us, rounded up; 32-bit only
 * (no 64-bit division in the module): an aggregate is far below 2^27 bytes.
 */
u32 brcms_ac_txpx_air_us(u32 bytes, u32 r500)
{
	if (!r500)
		return 0;
	if (bytes > 0x07ffffffu)
		bytes = 0x07ffffffu;
	return (bytes * 16 + r500 - 1) / r500;
}

/* frame (FCS counted), 4-byte delimiter, padding to 4 (802.11 A-MPDU) */
u32 brcms_ac_txpx_sub_bytes(u32 frame_len)
{
	return 4 + ((frame_len + 3) & ~3u);
}

const char *const brcms_ac_txpx_close_name[AC_TXPX_CL_N] = {
	"limit", "dry", "epoch", "window", "duration", "late", "other",
};

enum brcms_ac_txpx_close brcms_ac_txpx_close(const struct brcms_ac_txpx_agg *a)
{
	if (a->maxn && a->n >= a->maxn)
		return AC_TXPX_CL_LIMIT;
	if (!a->next)
		return AC_TXPX_CL_DRY;
	if (!a->next_run)
		return AC_TXPX_CL_EPOCH;
	if (a->win && (unsigned int)((a->next_sn - a->sn0) & 0xfff) >= a->win)
		return AC_TXPX_CL_WINDOW;
	if (a->maxdur_us && a->air_us && a->next_air_us &&
	    a->air_us + a->next_air_us > a->maxdur_us)
		return AC_TXPX_CL_DUR;
	if (a->air_us && a->next_age_us < a->air_us + AC_TXPX_LATE_MARGIN_US)
		return AC_TXPX_CL_LATE;
	return AC_TXPX_CL_OTHER;
}

/* ---------------------------------------------------------------------- */
/* J9 pass 17                                                              */
/* ---------------------------------------------------------------------- */

unsigned int brcms_ac_txpx_bin_mpdu(u32 bytes)
{
	return bytes < 512 ? 0 : bytes < 1600 ? 1 : bytes < 3200 ? 2 :
	       bytes < 6400 ? 3 : 4;
}

unsigned int brcms_ac_txpx_bin_agg(u32 bytes)
{
	return bytes < 16384 ? 0 : bytes < 32768 ? 1 : bytes < 65536 ? 2 :
	       bytes < 98304 ? 3 : bytes < 131072 ? 4 : 5;
}

unsigned int brcms_ac_txpx_bin_gap(s32 irq_age_us, u32 air_us)
{
	s64 before;

	if (irq_age_us < 0)
		return 0;
	/* how long before the estimated start of the aggregate it was posted */
	before = (s64)irq_age_us - air_us - AC_TXPX_LATE_MARGIN_US;
	return before < 0 ? 1 : before < 500 ? 2 : before < 2000 ? 3 : 4;
}

bool brcms_ac_txpx_air_stop(u32 air_us, u32 lim_us)
{
	return lim_us && air_us >= lim_us;
}

bool brcms_ac_txpx_air_wake(u32 air_us, u32 lim_us)
{
	return !lim_us || (u64)air_us * 4 <= (u64)lim_us * 3;
}

u16 brcms_ac_txpx_frame_air(u32 frame_len, u32 r500, bool agg)
{
	u32 us = brcms_ac_txpx_air_us(brcms_ac_txpx_sub_bytes(frame_len), r500);

	if (!agg)
		us += AC_TXPX_LATE_MARGIN_US;
	return us > 0xffff ? 0xffff : (u16)us;
}

u32 brcms_ac_txpx_amsdu_pad(u32 len)
{
	return (4 - (len & 3)) & 3;
}

u32 brcms_ac_txpx_amsdu_grow(u32 len, u32 msdu)
{
	return len + brcms_ac_txpx_amsdu_pad(len) + AC_TXPX_SUBHDR + msdu;
}

u32 brcms_ac_txpx_amsdu_put_hdr(u8 *p, u32 len, const u8 *da, const u8 *sa,
				u16 msdu)
{
	u32 pad = brcms_ac_txpx_amsdu_pad(len), i;

	for (i = 0; i < pad; i++)
		p[i] = 0;
	p += pad;
	for (i = 0; i < 6; i++) {
		p[i] = da[i];
		p[6 + i] = sa[i];
	}
	p[12] = msdu >> 8;		/* big-endian (clean-room spec 38 §1.2) */
	p[13] = msdu & 0xff;
	return pad + AC_TXPX_SUBHDR;
}

unsigned int brcms_ac_txpx_amsdu_walk(const u8 *b, u32 blen, u16 *lens,
				      unsigned int nmax)
{
	unsigned int n = 0;
	u32 off = 0, end, l;

	if (!blen)
		return 0;
	for (;;) {
		if (off + AC_TXPX_SUBHDR > blen)
			return 0;
		l = (u32)b[off + 12] << 8 | b[off + 13];
		end = off + AC_TXPX_SUBHDR + l;
		if (end > blen)
			return 0;
		if (n < nmax)
			lens[n] = l;
		n++;
		if (end == blen)
			return n;
		off = end + brcms_ac_txpx_amsdu_pad(end);
		if (off >= blen)	/* padding after the last subframe */
			return 0;
	}
}

enum brcms_ac_txpx_join brcms_ac_txpx_join(const struct brcms_ac_txpx_open *o,
					   bool ok, bool same, u32 msdu)
{
	if (!o->n)
		return ok ? AC_TXPX_J_OPEN : AC_TXPX_J_POST;
	if (!ok)
		return AC_TXPX_J_CLOSE_POST;
	if (!same || o->n >= o->maxn ||
	    brcms_ac_txpx_amsdu_grow(o->len, msdu) > o->lim)
		return AC_TXPX_J_CLOSE_OPEN;
	return AC_TXPX_J_JOIN;
}

bool brcms_ac_txpx_full(const struct brcms_ac_txpx_open *o)
{
	return o->n >= o->maxn || brcms_ac_txpx_amsdu_grow(o->len, 1) > o->lim;
}

bool brcms_ac_txpx_hold(unsigned int used, unsigned int hold, u32 age_us,
			u32 max_us)
{
	return hold && used >= hold && age_us < max_us;
}

u16 brcms_ac_txpx_sn_sub(u16 seq_ctrl, u16 skip)
{
	u16 sn = (seq_ctrl >> 4) & 0xfff;

	return (u16)(((sn - skip) & 0xfff) << 4) | (seq_ctrl & 0xf);
}

u16 brcms_ac_txpx_ssn_sub(u16 ssn, u16 skip)
{
	return (ssn - skip) & 0xfff;
}

unsigned int brcms_ac_txpx_absorbed_st(unsigned int st)
{
	if (!(st & AC_TXPX_ST_SENT))
		return 0;
	return st & (AC_TXPX_ST_SENT | AC_TXPX_ST_ACK | AC_TXPX_ST_NOACK_TX);
}

/* ---------------------------------------------------------------------- */
/* J9 pass 17b                                                             */
/* ---------------------------------------------------------------------- */

u32 brcms_ac_txpx_zc_len(u32 len, u32 msdu)
{
	return brcms_ac_txpx_amsdu_pad(len) + AC_TXPX_SUBHDR + msdu;
}

int brcms_ac_txpx_zc_put(u8 *buf, u32 hl, u32 msdu, u32 len, const u8 *da,
			 const u8 *sa, u8 *stash)
{
	u32 n = brcms_ac_txpx_amsdu_pad(len) + AC_TXPX_SUBHDR, i;

	if (!len || hl < n || hl > 255 || msdu > 0xffff ||
	    2 + n > AC_TXPX_ZC_STASH)
		return -1;
	stash[0] = (u8)(hl - n);
	stash[1] = (u8)n;
	for (i = 0; i < n; i++)
		stash[2 + i] = buf[hl - n + i];
	brcms_ac_txpx_amsdu_put_hdr(buf + hl - n, len, da, sa, (u16)msdu);
	return (int)(hl - n);
}

void brcms_ac_txpx_zc_undo(u8 *buf, const u8 *stash)
{
	u32 i;

	for (i = 0; i < stash[1]; i++)
		buf[stash[0] + i] = stash[2 + i];
}

unsigned int brcms_ac_txpx_amsdu_walk_seg(const u8 *const *seg, const u32 *slen,
					  unsigned int nseg, u16 *lens,
					  unsigned int nmax)
{
	unsigned int n = 0, k;
	u32 len = 0, pad, l, i;
	const u8 *p;

	if (!nseg)
		return 0;
	for (k = 0; k < nseg; k++) {
		p = seg[k];
		pad = k ? brcms_ac_txpx_amsdu_pad(len) : 0;
		if (slen[k] < pad + AC_TXPX_SUBHDR)
			return 0;
		for (i = 0; i < pad; i++)
			if (p[i])
				return 0;
		l = (u32)p[pad + 12] << 8 | p[pad + 13];
		if (!l || pad + AC_TXPX_SUBHDR + l != slen[k])
			return 0;
		if (n < nmax)
			lens[n] = (u16)l;
		n++;
		len = brcms_ac_txpx_amsdu_grow(len, l);
	}
	return n;
}

unsigned int brcms_ac_txpx_hold_thr(int hold, u32 agg16)
{
	u32 t;

	if (hold >= 0)
		return (unsigned int)hold;
	t = (agg16 + 15) / 16;
	return t < 2 ? 2 : t;
}

u32 brcms_ac_txpx_agg_avg(u32 agg16, unsigned int got)
{
	u32 v = got * 16;

	if (!agg16)
		return v;
	return agg16 - agg16 / 8 + v / 8;
}

/* ---------------------------------------------------------------------- */
/* J9 pass 18                                                              */
/* ---------------------------------------------------------------------- */

unsigned int brcms_ac_txpx_bin_64k(u32 bytes)
{
	return bytes < 60 * 1024 ? 0 : bytes < 62 * 1024 ? 1 :
	       bytes < 64 * 1024 ? 2 : bytes < 66 * 1024 ? 3 : 4;
}

u32 brcms_ac_txpx_ampdu_bytes(unsigned int exp, bool vht)
{
	unsigned int m = vht ? 7 : 3;

	if (exp > m)
		exp = m;
	return (1u << (13 + exp)) - 1;
}

u32 brcms_ac_txpx_peer_bound(int mode, unsigned int ht_exp, int vht_exp)
{
	if (mode <= 0)
		return ht_exp < 3 ? brcms_ac_txpx_ampdu_bytes(ht_exp, false) : 0;
	if (vht_exp >= 0)
		return brcms_ac_txpx_ampdu_bytes((unsigned int)vht_exp, true);
	return brcms_ac_txpx_ampdu_bytes(ht_exp, false);
}

unsigned int brcms_ac_txpx_fit(u32 bound, u32 sub, unsigned int maxn)
{
	u32 n;

	if (!bound || !sub)
		return maxn;
	n = bound / sub;
	if (n < 1)
		n = 1;
	return n < maxn ? n : maxn;
}

/* ---------------------------------------------------------------------- */
/* J9 pass 19                                                              */
/* ---------------------------------------------------------------------- */

unsigned int brcms_ac_txpx_bin_hwq(unsigned int n)
{
	return !n ? 0 : n <= 8 ? 1 : n <= 16 ? 2 : n <= 32 ? 3 : n <= 47 ? 4 : 5;
}

unsigned int brcms_ac_txpx_bin_size(unsigned int n)
{
	return n <= 1 ? 0 : n <= 4 ? 1 : n <= 8 ? 2 : n <= 16 ? 3 :
	       n <= 32 ? 4 : n <= 47 ? 5 : n == 48 ? 6 : n <= 63 ? 7 : 8;
}

unsigned int brcms_ac_txpx_lot_size(unsigned int mode, unsigned int win,
				    unsigned int maxn, unsigned int lim)
{
	unsigned int n;

	if (!mode)
		return 0;
	if (mode == 1) {
		n = win < maxn ? win : maxn;
		if (n > 64)
			n = 64;
	} else {
		n = mode > 64 ? 64 : mode;
	}
	if (n > lim / 2)
		n = lim / 2;
	return n < 1 ? 1 : n;
}

unsigned int brcms_ac_txpx_lot_take(unsigned int lot, unsigned int inflight,
				    unsigned int backlog, unsigned int room,
				    bool expired)
{
	unsigned int some = backlog < lot ? backlog : lot;

	if (!lot || !backlog)
		return 0;
	if (!inflight || expired)
		return some;
	return backlog >= lot && room >= lot ? lot : 0;
}

/* J9 pass 20: marks of the sessions that wait for a lot */
int brcms_ac_txpx_mark_visit(struct brcms_ac_txpx_lotmark *m, u64 now,
			     u16 gen, u64 gap_ns, u64 *age, u64 *gap)
{
	int r = AC_TXPX_MARK_NONE;

	*age = 0;
	*gap = 0;
	if (m->t0) {
		if (m->gen != gen) {
			m->t0 = 0;
			r = AC_TXPX_MARK_GEN;
		} else if (now - m->tv > gap_ns) {
			*age = now - m->t0;
			*gap = now - m->tv;
			r = AC_TXPX_MARK_GAP;
		} else {
			*age = now - m->t0;
			r = AC_TXPX_MARK_OK;
		}
	}
	m->tv = now;
	m->gen = gen;
	return r;
}

void brcms_ac_txpx_mark_hold(struct brcms_ac_txpx_lotmark *m, u64 now)
{
	if (!m->t0)
		m->t0 = now ? now : 1;
}

void brcms_ac_txpx_mark_clear(struct brcms_ac_txpx_lotmark *m)
{
	m->t0 = 0;
}

static bool ac_txpx_ra_eq(const u8 *a, const u8 *b)
{
	unsigned int i;

	for (i = 0; i < 6; i++)
		if (a[i] != b[i])
			return false;
	return true;
}

u8 brcms_ac_txpx_flt_add(struct brcms_ac_txpx_flt *t, const u8 *ra, u8 tid)
{
	unsigned int i, f = AC_TXPX_FLT_N;

	for (i = 0; i < AC_TXPX_FLT_N; i++) {
		if (!t[i].n) {
			if (f == AC_TXPX_FLT_N)
				f = i;
			continue;
		}
		if (t[i].tid == tid && ac_txpx_ra_eq(t[i].ra, ra)) {
			if (t[i].n == 0xffff)
				return AC_TXPX_FLT_NONE;
			t[i].n++;
			return (u8)i;
		}
	}
	if (f == AC_TXPX_FLT_N)
		return AC_TXPX_FLT_NONE;
	for (i = 0; i < 6; i++)
		t[f].ra[i] = ra[i];
	t[f].tid = tid;
	t[f].n = 1;
	return (u8)f;
}

void brcms_ac_txpx_flt_del(struct brcms_ac_txpx_flt *t, u8 idx)
{
	if (idx < AC_TXPX_FLT_N && t[idx].n)
		t[idx].n--;
}

unsigned int brcms_ac_txpx_flt_count(const struct brcms_ac_txpx_flt *t,
				     const u8 *ra, u8 tid)
{
	unsigned int i;

	for (i = 0; i < AC_TXPX_FLT_N; i++)
		if (t[i].n && t[i].tid == tid && ac_txpx_ra_eq(t[i].ra, ra))
			return t[i].n;
	return 0;
}

/* J9 pass 22 */
unsigned int brcms_ac_txpx_push_mode(unsigned int v)
{
	return v > AC_TXPX_PUSH_MAX ? AC_TXPX_PUSH_MAX : v;
}

static bool ac_txpx_cpu_ok(int cpu, unsigned long online)
{
	return cpu >= 0 && cpu < (int)(8 * sizeof(online)) &&
	       (online >> cpu) & 1;
}

int brcms_ac_txpx_push_cpu(int want, int irq_cpu, unsigned long online)
{
	if (want >= 0 && ac_txpx_cpu_ok(want, online))
		return want;
	if (ac_txpx_cpu_ok(irq_cpu, online))
		return irq_cpu;
	return -1;
}

unsigned int brcms_ac_txpx_cpu_bin(int cpu)
{
	if (cpu < 0)
		return AC_TXPX_NCPU - 1;
	return cpu < AC_TXPX_NCPU - 1 ? (unsigned int)cpu : AC_TXPX_NCPU - 1;
}
