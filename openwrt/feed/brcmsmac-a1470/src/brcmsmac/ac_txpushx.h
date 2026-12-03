/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the transmit push: depth of the
 * transmit rings, and what closed
 * an aggregate. No kernel call, so that hosttest/txpush.c builds
 * ac_txpushx.c on the PC.
 *
 * Depth. On this core the microcode builds the aggregates from the frames
 * it finds in the ring (clean-room spec 20 §2, §3.5): while one aggregate is on the
 * air its frames stay in the ring until their status, and the next one can
 * only take what is posted behind them. The original driver lets up to 256
 * frames be pending for TID 0 and 32 for the others, in rings of 2 048
 * descriptors (clean-room spec 20 §3.5, clean-room spec 39 §3.1 point 3, clean-room spec 15 §3.2). This
 * driver had rings of 64 descriptors, the mac80211 queue stopped at 62 in
 * use and woken at 55, a frame refused at 63. The rings now have 256
 * descriptors (one page, as they were allocated) and the stop is a
 * setting, ac_tx_depth; its default, 62, gives the three thresholds of
 * before, checked by the host test for every count of descriptors.
 *
 * What closed an aggregate. The status says how many frames an aggregate
 * took (clean-room spec 20 §3.6), not why it stopped there. The causes are read from
 * what the ring held, in the order of this list [DÉDUIT, clean-room spec 20 §3.4 and
 * §4.1; the density only spaces the subframes, it never closes one]:
 *  1. limit: n reached the number of subframes of the header (0x66);
 *  2. dry: no frame posted behind the last one, even at the status;
 *  3. epoch: the frame behind is of another run (epoch bit flipped, or a
 *     frame that is not aggregatable);
 *  4. window: the frame behind is a block ack window or more after the
 *     first one;
 *  5. duration: with the frame behind, the estimated airtime would pass
 *     the maximum duration of the header (0x68);
 *  6. late: the frame behind was posted less than the estimated airtime
 *     (plus a margin for the preamble and the block ack) before the status,
 *     so most likely once the aggregate was on the air;
 *  7. other: none of the above.
 */
#ifndef AC_TXPUSHX_H
#define AC_TXPUSHX_H

#include <linux/types.h>

/* Descriptors in use (FIFOs 0 to 3) at which the mac80211 queue stops */
#define AC_TXPX_DEPTH_DEF	62	/* the ring of 64 of passes 1 to 15 */
#define AC_TXPX_DEPTH_MIN	8
#define AC_TXPX_WAKE_GAP	7	/* woken 7 under the stop (55 for 62) */

/* Preamble, SIFS and block ack around an aggregate, for "late" */
#define AC_TXPX_LATE_MARGIN_US	100

/*
 * Stop threshold of a ring of ndesc descriptors: depth asked for a FIFO of
 * data (0 to 3), else the default (FIFO 4 is never stopped, but its frames
 * are refused at the same count as before). 0 or less = default; clamped
 * to [AC_TXPX_DEPTH_MIN, ndesc - 2] so that a frame is always refused before
 * the ring wraps.
 */
unsigned int brcms_ac_txpx_lim(int depth, unsigned int ndesc, bool data_fifo);

/* used: descriptors in use before the post */
bool brcms_ac_txpx_refuse(unsigned int used, unsigned int lim);
/* room for a frame on two descriptors (J9 pass 11) */
bool brcms_ac_txpx_two(unsigned int used, unsigned int lim);
/* after: descriptors in use after the post, or after a frame is taken */
bool brcms_ac_txpx_stop(unsigned int after, unsigned int lim);
bool brcms_ac_txpx_wake(unsigned int after, unsigned int lim);

/* Bins of 8: 0, 1-4, 5-8, 9-16, 17-32, 33-64, 65-128, more */
unsigned int brcms_ac_txpx_bin8(unsigned int n);

/*
 * Airtime of bytes at a rate in 500 kb/s units, in us (0 when the rate is
 * not known); bytes of one subframe: frame with FCS, delimiter, padding.
 */
u32 brcms_ac_txpx_air_us(u32 bytes, u32 r500);
u32 brcms_ac_txpx_sub_bytes(u32 frame_len);

enum brcms_ac_txpx_close {
	AC_TXPX_CL_LIMIT,
	AC_TXPX_CL_DRY,
	AC_TXPX_CL_EPOCH,
	AC_TXPX_CL_WINDOW,
	AC_TXPX_CL_DUR,
	AC_TXPX_CL_LATE,
	AC_TXPX_CL_OTHER,
	AC_TXPX_CL_N
};

extern const char *const brcms_ac_txpx_close_name[AC_TXPX_CL_N];

/* An aggregate seen at its status, and the frame posted behind it */
struct brcms_ac_txpx_agg {
	unsigned int n;		/* frames the status covers */
	unsigned int maxn;	/* 0x66 of its first frame */
	unsigned int win;	/* 0x6A + 1 of its first frame */
	u32 maxdur_us;		/* 0x68 bits 15:4, us */
	u16 sn0;		/* sequence number of its first frame */
	u32 air_us;		/* estimated airtime of its n subframes */
	bool next;		/* a frame posted behind its last one */
	bool next_run;		/* that frame aggregatable, same run */
	u16 next_sn;
	u32 next_air_us;	/* estimated airtime of that subframe */
	u32 next_age_us;	/* status time minus its post time */
};

enum brcms_ac_txpx_close brcms_ac_txpx_close(const struct brcms_ac_txpx_agg *a);

/* ---------------------------------------------------------------------- */
/* J9 pass 17                                                             */
/* ---------------------------------------------------------------------- */

/*
 * Bins of the bytes of an MPDU posted: below 512, 1 600, 3 200, 6 400, more;
 * of the bytes of an aggregate: below 16, 32, 64, 96, 128 KiB, more.
 */
unsigned int brcms_ac_txpx_bin_mpdu(u32 bytes);
unsigned int brcms_ac_txpx_bin_agg(u32 bytes);

/*
 * An aggregate closed "other": when was the frame behind it posted, against
 * the time of the transmit status interrupt (irq_age_us: interrupt time
 * minus post time, negative when posted after it) and the estimated airtime
 * of the aggregate. Bins: 0 posted after the interrupt; 1 after the
 * estimated start of the aggregate (interrupt - airtime - margin), so
 * "late" when judged at the interrupt; 2 less than 500 us before that
 * start; 3 less than 2 ms; 4 more.
 */
unsigned int brcms_ac_txpx_bin_gap(s32 irq_age_us, u32 air_us);

/*
 * Airtime bound of a data ring (ac_tx_airtime, us; 0 = off): the mac80211
 * queue stops once the estimated airtime in the ring reaches the bound, and
 * is woken at three quarters of it (and by the descriptor rule as before).
 */
bool brcms_ac_txpx_air_stop(u32 air_us, u32 lim_us);
bool brcms_ac_txpx_air_wake(u32 air_us, u32 lim_us);

/*
 * Estimated airtime of one frame in the ring, us, at most 0xffff: its
 * subframe at the nominal rate of its main block, plus the margin of a
 * frame sent alone (preamble, SIFS, acknowledgement) when not aggregatable.
 */
u16 brcms_ac_txpx_frame_air(u32 frame_len, u32 r500, bool agg);

/*
 * A-MSDU of the norm (clean-room spec 38 §1.2): a subframe is a 14-byte header
 * (destination, source, big-endian length of what follows, padding not
 * counted), then the MSDU; zeros pad each subframe but the last to a
 * multiple of 4. Lengths are counted from the start of the first subframe.
 */
#define AC_TXPX_SUBHDR		14

u32 brcms_ac_txpx_amsdu_pad(u32 len);
/* length once a subframe of msdu bytes is appended (len 0: the first) */
u32 brcms_ac_txpx_amsdu_grow(u32 len, u32 msdu);
/*
 * At p, the end of an A-MSDU of len bytes: the padding of the previous
 * subframe (none when len is 0), then the header of a subframe of msdu
 * bytes. Returns the bytes written; the MSDU goes right after.
 */
u32 brcms_ac_txpx_amsdu_put_hdr(u8 *p, u32 len, const u8 *da, const u8 *sa,
				u16 msdu);
/*
 * Subframes of an A-MSDU of blen bytes at b, their lengths in lens (nmax at
 * most kept, all counted); 0 when the layout is not that of the norm (a
 * subframe past the end, padding after the last one, empty body).
 */
unsigned int brcms_ac_txpx_amsdu_walk(const u8 *b, u32 blen, u16 *lens,
				      unsigned int nmax);

/*
 * Joining an MSDU to the A-MSDU the driver holds open for a FIFO (ac_amsdu_drv).
 * open_n: subframes held (0: nothing open); same: the MSDU comes from the
 * same mac80211 queue (same peer, same TID) and the same key; ok: it may
 * join an A-MSDU at all (eligible).
 */
enum brcms_ac_txpx_join {
	AC_TXPX_J_POST,		/* nothing open, not eligible: posted alone */
	AC_TXPX_J_OPEN,		/* nothing open, eligible: it opens one */
	AC_TXPX_J_JOIN,		/* appended to the open one */
	AC_TXPX_J_CLOSE_OPEN,	/* the open one posted, this one opens */
	AC_TXPX_J_CLOSE_POST,	/* the open one posted, this one alone */
};

struct brcms_ac_txpx_open {
	unsigned int n;		/* subframes held */
	u32 len;		/* A-MSDU bytes (subframes, padding) */
	unsigned int maxn;	/* subframes at most */
	u32 lim;		/* A-MSDU bytes at most */
};

enum brcms_ac_txpx_join brcms_ac_txpx_join(const struct brcms_ac_txpx_open *o,
					   bool ok, bool same, u32 msdu);
/* after a join: no room left (count reached, or not even one more byte) */
bool brcms_ac_txpx_full(const struct brcms_ac_txpx_open *o);

/*
 * End of a round of the driver's push: an open A-MSDU is kept for the next
 * MSDU (clean-room spec 38 §3.10 point 7: the original driver aggregates while frames
 * to the peer are in flight) when its ring holds at least hold descriptors
 * in use and it is younger than max_us; else it is posted.
 */
bool brcms_ac_txpx_hold(unsigned int used, unsigned int hold, u32 age_us,
			u32 max_us);

/*
 * Sequence numbers. mac80211 numbers each QoS data frame when it leaves its
 * queue; an MSDU the driver joins to an A-MSDU is never sent, so its number
 * would leave a hole in the window of the peer. The driver keeps, per peer
 * and TID, how many numbers it absorbed (skip) and sends number - skip;
 * the fragment number is kept.
 */
u16 brcms_ac_txpx_sn_sub(u16 seq_ctrl, u16 skip);
u16 brcms_ac_txpx_ssn_sub(u16 ssn, u16 skip);	/* start of a session */

/*
 * Status of an MSDU joined to an A-MSDU, from that of the A-MSDU: sent and
 * acknowledged as it, never the summary of an aggregate nor the request of
 * a block ack (its own header keeps the number of mac80211: a request built
 * from it would be wrong).
 */
#define AC_TXPX_ST_SENT		0x01
#define AC_TXPX_ST_ACK		0x02
#define AC_TXPX_ST_NOACK_TX	0x04	/* sent without acknowledgement asked */
#define AC_TXPX_ST_AMPDU	0x08	/* summary of an aggregate */
#define AC_TXPX_ST_NO_BACK	0x10	/* block ack request asked */

unsigned int brcms_ac_txpx_absorbed_st(unsigned int st);

/*
 * J9 pass 17b: the A-MSDU of the driver without copy, one DMA descriptor
 * per subframe (clean-room spec 39 §3.8 point 1: a frame takes one descriptor per
 * segment, start of frame on the first, end of frame on the last).
 * Segment 0 is the first MSDU's buffer turned into the first subframe (its
 * headers moved 14 bytes forward). Segment k >= 1 lies in the buffer of
 * MSDU k: the padding of the previous subframe and the header of its own
 * subframe are written over the last 14 + pad bytes of its 802.11 and CCMP
 * headers (hl bytes), then its MSDU follows, untouched. The bytes written
 * over are kept in a stash of AC_TXPX_ZC_STASH bytes (offset, count, bytes)
 * and put back before the MSDU goes back to mac80211, which reads its
 * header at the status.
 */
#define AC_TXPX_ZC_STASH	24
#define AC_TXPX_ZC_SEG_MAX	16	/* descriptors of one MPDU, at most */

/*
 * Segment of an MSDU joined to an A-MSDU of len bytes (len > 0): returns its
 * offset in buf (its length is the return of brcms_ac_txpx_zc_len), or -1
 * when the headers are too short or the MSDU too long. da, sa: copies of
 * the addresses (the header is written over).
 */
int brcms_ac_txpx_zc_put(u8 *buf, u32 hl, u32 msdu, u32 len, const u8 *da,
			 const u8 *sa, u8 *stash);
u32 brcms_ac_txpx_zc_len(u32 len, u32 msdu);
/* the header bytes of buf put back from the stash */
void brcms_ac_txpx_zc_undo(u8 *buf, const u8 *stash);
/*
 * Subframes of an A-MSDU in nseg segments laid out as above (segment 0
 * starts at the header of the first subframe), lengths in lens (nmax kept);
 * 0 when a segment does not hold exactly its padding and one subframe.
 */
unsigned int brcms_ac_txpx_amsdu_walk_seg(const u8 *const *seg, const u32 *slen,
					  unsigned int nseg, u16 *lens,
					  unsigned int nmax);

/*
 * J9 pass 17b, hold of an open A-MSDU (ac_amsdu_drv_hold): fixed (hold > 0),
 * never (0), or automatic (-1): kept only while the ring holds at least one
 * aggregate ahead, the average size of the last aggregates of the FIFO
 * (agg16: sixteenths of a frame), and never under 2 descriptors.
 */
unsigned int brcms_ac_txpx_hold_thr(int hold, u32 agg16);
/* running average of the aggregate size, sixteenths of a frame (1/8 new) */
u32 brcms_ac_txpx_agg_avg(u32 agg16, unsigned int got);

/* ---------------------------------------------------------------------- */
/* J9 pass 18                                                             */
/* ---------------------------------------------------------------------- */

/*
 * Wake of a stopped data queue: woken once at most lim - gap descriptors
 * are in use. gap asked by ac_tx_wake_gap (0 or less: AC_TXPX_WAKE_GAP),
 * clamped to [1, lim - 1] so that a queue is never woken full nor only
 * once its ring is empty. brcms_ac_txpx_wake is the default gap.
 */
unsigned int brcms_ac_txpx_gap(int gap, unsigned int lim);
bool brcms_ac_txpx_wake_at(unsigned int after, unsigned int lim,
			   unsigned int gap);

/*
 * Bytes of an aggregate closed "other", bins of 2 KiB around 64 KiB: below
 * 60 KiB, 60 to 62, 62 to 64, 64 to 66, more. 64 KiB is 65 536 bytes; the
 * HT bound of an A-MPDU (exponent 3) is 65 535.
 */
#define AC_TXPX_HT_MAX		65535u
unsigned int brcms_ac_txpx_bin_64k(u32 bytes);

/*
 * Largest A-MPDU a peer accepts, from the exponent it announces (802.11:
 * 2^(13 + exponent) - 1 bytes): HT exponent 0 to 3 (8 to 64 KiB), VHT 0 to
 * 7 (8 KiB to 1 MiB). Out-of-range exponents are clamped.
 */
u32 brcms_ac_txpx_ampdu_bytes(unsigned int exp, bool vht);

/*
 * Byte bound of the aggregates to a peer, applied by cutting the number of
 * subframes (clean-room spec 20 §8 question 8: the microcode gets no byte bound).
 * mode 0 (ac_ampdu_bytes=0, as before): the HT bound only when the HT
 * exponent is below 3, never for a VHT peer as such; mode 1: a VHT peer
 * (vht_exp >= 0) by its VHT exponent, any other by its HT exponent. 0 = no
 * bound.
 */
u32 brcms_ac_txpx_peer_bound(int mode, unsigned int ht_exp, int vht_exp);
/* subframes of sub bytes each that fit bound, between 1 and maxn */
unsigned int brcms_ac_txpx_fit(u32 bound, u32 sub, unsigned int maxn);

/* ---------------------------------------------------------------------- */
/* J9 pass 19 (clean-room spec 41)                                                   */
/* ---------------------------------------------------------------------- */

/*
 * Part A. Frames in the buffer memory of a queue (0x522 bits 9:0, clean-room spec 41
 * §1.2), and descriptors of a ring, in the bins of the pass: 0, 1 to 8, 9 to
 * 16, 17 to 32, 33 to 47, 48 and more (48: the maximum of the header for a
 * peer of two streams, clean-room spec 41 §3.2 point 2).
 */
unsigned int brcms_ac_txpx_bin_hwq(unsigned int n);
/*
 * Sizes of the histogram of the microcode (clean-room spec 41 §4.1), n = 1 to 64:
 * 1, 2-4, 5-8, 9-16, 17-32 (the bins of J6-20), 33-47, 48, 49-63, 64.
 */
unsigned int brcms_ac_txpx_bin_size(unsigned int n);

/*
 * Part B, deposit by lots (clean-room spec 41 §3.7, A10). Size of a lot for a session:
 * mode 0 (ac_tx_lot=0): 0, no lot (the push as before); mode 1: the smaller
 * of the window of the session and the subframes per aggregate (0x66, maxn),
 * and 64; mode 2 to 64: that many frames. Then at most half of the stop
 * threshold of the ring (lim), so that a lot can be posted while another is
 * in flight, and at least 1.
 */
unsigned int brcms_ac_txpx_lot_size(unsigned int mode, unsigned int win,
				    unsigned int maxn, unsigned int lim);
/*
 * Frames to take now from the mac80211 queue of a session: inflight, its
 * frames posted and not yet given back by a status; backlog, frames in its
 * mac80211 queue; room, descriptors free under the stop threshold; expired,
 * the session has waited for a lot longer than ac_tx_lot_us. 0 = wait.
 *  - nothing in flight: what is there, up to a lot (clean-room spec 41 §3.7 point 2);
 *  - frames in flight: a lot, only when a whole lot is there and the ring
 *    has room for it (points 3 and 4);
 *  - expired: what is there, up to a lot (point 5, the watchdog).
 */
unsigned int brcms_ac_txpx_lot_take(unsigned int lot, unsigned int inflight,
				    unsigned int backlog, unsigned int room,
				    bool expired);

/*
 * Frames in flight by session (peer address, TID) of one ring: a small
 * table, an entry per session with frames in the ring, freed when its count
 * falls to 0. A frame keeps the index of its entry from its post to its
 * status. A full table gives AC_TXPX_FLT_NONE: the frame is not counted, so
 * its session looks idle and gets its frames at once (the push as before).
 */
#define AC_TXPX_FLT_N		8
#define AC_TXPX_FLT_NONE	0xff

struct brcms_ac_txpx_flt {
	u8 ra[6];
	u8 tid;
	u16 n;		/* 0: free entry */
};

/*
 * J9 pass 20: mark of a session that waits for a lot (one per peer and TID,
 * written by the round only). t0: when the wait began, ns, 0 = not waiting;
 * tv: its last visit under the lot rule; gen: generation of the rule at that
 * visit. The generation changes whenever the rule is turned off or on and at
 * each stop of the radio, so that a mark left from before cannot count.
 * Times are 64 bits: the low 32 bits of pass 19 wrapped every 4.29 s.
 */
struct brcms_ac_txpx_lotmark {
	u64 t0, tv;
	u16 gen;
};

enum {
	AC_TXPX_MARK_NONE,	/* not waiting */
	AC_TXPX_MARK_OK,	/* waiting, visited within the bound */
	AC_TXPX_MARK_GEN,	/* left from another generation: dropped */
	AC_TXPX_MARK_GAP,	/* waiting, left without a visit beyond the bound */
};

/*
 * A visit of the session at now (ns, not 0) under generation gen. *age: its
 * wait so far (0 unless OK or GAP); *gap: time since its last visit (GAP
 * only). GEN: the mark is dropped, the session counts as not waiting. GAP:
 * the mark is kept, the caller posts what is there. The visit is recorded.
 */
int brcms_ac_txpx_mark_visit(struct brcms_ac_txpx_lotmark *m, u64 now,
			     u16 gen, u64 gap_ns, u64 *age, u64 *gap);
/* The session waits: the wait begins at now unless it had begun */
void brcms_ac_txpx_mark_hold(struct brcms_ac_txpx_lotmark *m, u64 now);
/* The session posted its frames, or left the lot rule */
void brcms_ac_txpx_mark_clear(struct brcms_ac_txpx_lotmark *m);

u8 brcms_ac_txpx_flt_add(struct brcms_ac_txpx_flt *t, const u8 *ra, u8 tid);
void brcms_ac_txpx_flt_del(struct brcms_ac_txpx_flt *t, u8 idx);
unsigned int brcms_ac_txpx_flt_count(const struct brcms_ac_txpx_flt *t,
				     const u8 *ra, u8 tid);

/*
 * J9 pass 22 (27/11/2026): the round of
 * ac_tx_push=3 is the round of mode 2 put on a chosen CPU.
 *
 * Mode of the push from ac_tx_push: 0 to 3, larger values read as 3.
 */
#define AC_TXPX_PUSH_MAX	3
unsigned int brcms_ac_txpx_push_mode(unsigned int v);

/*
 * CPU the work of the round is queued on, mode 3. want: ac_tx_push_cpu (-1
 * or less: the CPU of the interrupt of the radio); irq_cpu: first CPU of the
 * effective affinity of that interrupt, read at each queueing (-1: unknown);
 * online: mask of the online CPUs (bit n, CPU n; CPUs past the word are
 * not taken). A fixed CPU that is not online falls back to the CPU of the
 * interrupt. Returns the CPU, or -1: the current CPU (queue_work, as mode
 * 2), counted as a fallback.
 */
int brcms_ac_txpx_push_cpu(int want, int irq_cpu, unsigned long online);

/* Bins of the per-CPU counts of pass 22: CPUs 0 to 2, then 3 and above */
#define AC_TXPX_NCPU		4
unsigned int brcms_ac_txpx_cpu_bin(int cpu);

#endif /* AC_TXPUSHX_H */
