/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the fast receive path: what the
 * driver does so that mac80211 may
 * take its fast receive path (ieee80211_invoke_fast_rx, net/mac80211/rx.c
 * of backports 7.2): a reordering window per station and TID, the replay
 * check of the CCMP packet numbers at the release, the power save state of
 * a station read from the frames it sends. No kernel call, so that
 * hosttest/rxfast.c builds ac_rxfx.c on the PC.
 *
 * Structure after mt76 (agg-rx.c, mac80211.c: mt76_check_ccmp_pn,
 * mt76_check_sta), no code taken from it; rules of mac80211 itself
 * (ieee80211_sta_manage_reorder_buf, ieee80211_rx_h_check_dup,
 * ieee80211_rx_h_uapsd_and_pspoll, ieee80211_rx_h_sta_process,
 * ieee80211_crypto_ccmp_decrypt).
 */
#ifndef AC_RXFX_H
#define AC_RXFX_H

#include <linux/types.h>

/* Sequence numbers, modulo 4 096 (as ieee80211_sn_* of mac80211) */
#define AC_RXFX_SN_MASK		0xfff
static inline u16 brcms_ac_rxfx_sn_add(u16 a, u16 b)
{
	return (a + b) & AC_RXFX_SN_MASK;
}

static inline u16 brcms_ac_rxfx_sn_sub(u16 a, u16 b)
{
	return (a - b) & AC_RXFX_SN_MASK;
}

static inline bool brcms_ac_rxfx_sn_less(u16 a, u16 b)
{
	return ((a - b) & AC_RXFX_SN_MASK) > 2048;
}

/* Window of a session: 1 to 256 frames (the buf_size of RX_START) */
#define AC_RXFX_WIN_MAX		256

/*
 * Room of the window: the power of two at or above its size, so that two
 * numbers less than a window apart never share a place, even across 4 095
 * (sn % size would, for a size that does not divide 4 096).
 */
unsigned int brcms_ac_rxfx_cap(unsigned int size);

/* Why an entry leaves the window */
enum brcms_ac_rxfx_rel {
	AC_RXFX_REL_ORDER,	/* its turn came (in order, or after a release) */
	AC_RXFX_REL_OVER,	/* pushed out by a number past the window */
	AC_RXFX_REL_TIMEOUT,	/* a hole before it waited too long */
	AC_RXFX_REL_BAR,	/* block ack request of the originator */
	AC_RXFX_REL_FREE,	/* session stopped: the caller frees it */
	AC_RXFX_REL_N
};

typedef void (*brcms_ac_rxfx_out)(void *ctx, void *ent,
				  enum brcms_ac_rxfx_rel why);

struct brcms_ac_rxfx_cnt {
	u32 rel[AC_RXFX_REL_N];	/* entries out of the window, by cause */
	u32 holes;		/* numbers passed over without an entry */
	u32 stored;		/* entries kept for a while */
	u32 old;		/* dropped: behind the window (duplicate, or late) */
	u32 dup;		/* dropped: place already taken */
	u32 pass;		/* before the start of the session: not windowed */
};

/*
 * One window. ent[] and t[] have cap entries (brcms_ac_rxfx_cap(size)),
 * given by the caller; the place of number sn is sn & (cap - 1).
 */
struct brcms_ac_rxfx_win {
	u16 head;		/* next number awaited */
	u16 size;		/* buf_size of the session */
	u16 mask;		/* cap - 1 */
	u16 n;			/* entries held */
	bool started;		/* a number at or after the start was seen */
	void **ent;
	u32 *t;			/* time the entry came (jiffies) */
};

void brcms_ac_rxfx_init(struct brcms_ac_rxfx_win *w, u16 ssn, u16 size,
			void **ent, u32 *t);

enum brcms_ac_rxfx_in {
	AC_RXFX_TAKEN,		/* the window owns ent; given to out in turn */
	AC_RXFX_PASS,		/* before the start: handed over as it is,
				 * without the window (nor DUP_VALIDATED) */
	AC_RXFX_OLD,		/* behind the window: the caller frees it */
	AC_RXFX_DUP,		/* place already taken: the caller frees it */
};

/*
 * A frame of number sn at time now. In order: out(ent, ORDER) at once,
 * then every entry that follows without a hole. Past the window: the
 * entries it pushes out first (OVER, holes passed over), then as above.
 */
enum brcms_ac_rxfx_in brcms_ac_rxfx_in(struct brcms_ac_rxfx_win *w, u16 sn,
				       void *ent, u32 now,
				       struct brcms_ac_rxfx_cnt *c,
				       brcms_ac_rxfx_out out, void *ctx);

/*
 * Release on time: an entry held timeo or longer releases every number
 * before it (holes passed over) and the run after it. Returns the entries
 * still held (the caller arms its timer again when not zero).
 */
unsigned int brcms_ac_rxfx_timeout(struct brcms_ac_rxfx_win *w, u32 now,
				   u32 timeo, struct brcms_ac_rxfx_cnt *c,
				   brcms_ac_rxfx_out out, void *ctx);

/* Block ack request with starting number ssn: everything before it goes */
void brcms_ac_rxfx_bar(struct brcms_ac_rxfx_win *w, u16 ssn,
		       struct brcms_ac_rxfx_cnt *c, brcms_ac_rxfx_out out,
		       void *ctx);

/* End of the session: every entry to out(FREE) */
void brcms_ac_rxfx_flush(struct brcms_ac_rxfx_win *w,
			 struct brcms_ac_rxfx_cnt *c, brcms_ac_rxfx_out out,
			 void *ctx);

/*
 * Packet number of a CCMP header (8 bytes after the 802.11 header): PN0,
 * PN1, reserved, key ID, PN2 to PN5.
 */
u64 brcms_ac_rxfx_pn(const u8 *ccmp);

/*
 * Packet number of ieee80211_get_key_rx_seq (struct ieee80211_key_seq,
 * ccmp.pn[0] is PN5) as a number.
 */
u64 brcms_ac_rxfx_pn_seq(const u8 *pn6);

/*
 * Replay check of the subframes of one entry (n >= 1; one A-MSDU split by
 * the driver, or one MPDU), against *last, the highest number accepted for
 * this key and TID: the first must be above it; each next one must carry
 * the number of the first, accepted (same A-MSDU), else it is judged as a
 * first. ok[k] tells each; *last moves to what was accepted. Returns the
 * number refused.
 */
unsigned int brcms_ac_rxfx_pn_check(u64 *last, const u64 *pn, unsigned int n,
				    bool *ok);

/*
 * The same, one subframe at a time: g is cleared before the first subframe
 * of an entry (memset 0), kept between its subframes.
 */
struct brcms_ac_rxfx_pngrp {
	bool have;
	u64 first;
};
bool brcms_ac_rxfx_pn_step(u64 *last, u64 pn, struct brcms_ac_rxfx_pngrp *g);

/*
 * J9 pass 30, M2: offset of the QoS control of a QoS data frame (frame
 * control fc, host order) when the first headlen bytes hold it whole; -1
 * for any other frame, or when they do not (the frame goes to the slow
 * path, its QoS control not read).
 */
int brcms_ac_rxfx_qos_off(u16 fc, unsigned int headlen);

/*
 * J9 pass 30, M1: a fragment decrypted by the core with a pairwise key,
 * under ac_rx_fast. mac80211 checks the first fragment against its own
 * last number, which the frames of the fast path do not move: the driver
 * checks it too, against *last (its number for the key and TID). fc and
 * seq: frame control and sequence control, host order.
 */
enum brcms_ac_rxfx_frag {
	AC_RXFX_FRAG_NONE,	/* not a fragment: nothing done */
	AC_RXFX_FRAG_FIRST,	/* first fragment, above *last: *last = pn */
	AC_RXFX_FRAG_REFUSED,	/* first fragment, not above *last */
	AC_RXFX_FRAG_LATER,	/* a later one: not judged, *last kept
				 * (mac80211 checks that it follows the first) */
};
enum brcms_ac_rxfx_frag brcms_ac_rxfx_frag(u64 *last, u64 pn, u16 fc,
					   u16 seq);

/*
 * J9 pass 31: the packet number of the driver and that of mac80211 for one
 * pairwise key and TID, kept as one. The frames of the fast path no longer
 * move the number of mac80211 (it checks nothing for them); the frames that
 * mac80211 checks itself (not decrypted by the core, EAPOL, out of the
 * windows) no longer move the driver's. Both only ever hold numbers of
 * frames found authentic (MIC checked by the core or by mac80211).
 *
 * brcms_ac_rxfx_seq_put: a number as ieee80211_set_key_rx_seq takes it
 * (ccmp.pn[0] is PN5), the converse of brcms_ac_rxfx_pn_seq.
 */
void brcms_ac_rxfx_seq_put(u64 pn, u8 *pn6);

/*
 * Before any judgment of a frame of the key and TID: *last takes the number
 * of mac80211 when it is above (a frame mac80211 accepted alone). Returns
 * true when *last moved.
 */
bool brcms_ac_rxfx_pn_sync(u64 *last, u64 mac);

/*
 * A frame accepted for the fast path (packet number pn, judged by
 * brcms_ac_rxfx_pn_step): true when mac80211 must be told, its number mac
 * being below (false for the later subframes of an A-MSDU, same number).
 */
bool brcms_ac_rxfx_pn_tell(u64 mac, u64 pn);

/*
 * A protected unicast data frame of a peer whose pairwise key the driver
 * put in the core, but that the core did not decrypt (bit 3 at 0, or a slot
 * not trusted): mac80211 will decrypt it and check its number. Judged here
 * too against the number of the key and TID, synced first with mac (that of
 * mac80211): true when above it (it goes to mac80211), false when not (a
 * replay: refused). *last never takes pn: the frame is not known authentic,
 * a forged number however high moves nothing.
 */
bool brcms_ac_rxfx_nodec(u64 *last, u64 mac, u64 pn);

/*
 * Power save of a station that sent a frame to us (spec: mac80211, the
 * handlers named above, with IEEE80211_HW_AP_LINK_PS the driver's own).
 * fc: frame control in host order; mcast: address 1 is a group address;
 * asleep: the state known before this frame. Bits of what to do, in this
 * order: PS-Poll answered, U-APSD trigger, then the transition.
 */
#define AC_RXFX_PS_POLL		0x1
#define AC_RXFX_PS_UAPSD	0x2
#define AC_RXFX_PS_SLEEP	0x4
#define AC_RXFX_PS_WAKE		0x8
unsigned int brcms_ac_rxfx_ps(u16 fc, bool mcast, bool asleep);

#endif /* AC_RXFX_H */
