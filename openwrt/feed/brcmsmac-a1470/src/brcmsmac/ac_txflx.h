/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the transmit frag_list path: an
 * A-MSDU of mac80211 posted without copy,
 * one DMA descriptor per buffer of its frag_list. No kernel call, so that
 * hosttest/txfl.c builds ac_txflx.c on the PC.
 *
 * With IEEE80211_HW_TX_AMSDU, mac80211 chains the subframes of an A-MSDU on
 * the frag_list of its first buffer (net/mac80211/tx.c of backports 7.2,
 * ieee80211_amsdu_aggregate): the head holds the 802.11 header, the CCMP
 * header and the first subframe; each buffer of the list holds the padding
 * of the previous subframe, the header of its own subframe and its MSDU.
 * Without IEEE80211_HW_TX_FRAG_LIST, ieee80211_tx_dequeue makes the frame
 * linear (a copy of every subframe). With it, the driver gets the list.
 *
 * Clean-room spec 39 §3.8 point 1: a frame takes one descriptor per segment, start of
 * frame on the first, end of frame and interrupt on the last. Segment 0 is
 * the linear part of the head (prefix, microcode header, 802.11 header,
 * first subframe), segment k the linear part of the k-th buffer of the list.
 */
#ifndef AC_TXFLX_H
#define AC_TXFLX_H

#include <linux/types.h>

/* Bits of the first word of a DMA descriptor (the values of ac_xmit.c) */
#define AC_TXFLX_DD_SOF		0x80000000u
#define AC_TXFLX_DD_EOF		0x40000000u
#define AC_TXFLX_DD_IOC		0x20000000u
#define AC_TXFLX_DD_EOT		0x10000000u
#define AC_TXFLX_DD_LEN		0x00007fffu	/* byte count of the second word */

/* Descriptors of one frame, at most (AC_TXPX_ZC_SEG_MAX of pass 17b) */
#define AC_TXFLX_SEG_MAX	16

/*
 * Why a frame with a frag_list is made linear in the driver (the copy that
 * mac80211 made before), or OK: posted on its segments.
 */
enum brcms_ac_txflx_why {
	AC_TXFLX_OK,
	AC_TXFLX_NONLIN,	/* a buffer (head or list) has page fragments
				 * or a list of its own */
	AC_TXFLX_NSEG,		/* more segments than AC_TXFLX_SEG_MAX */
	AC_TXFLX_LEN,		/* a segment empty or over the byte count of a
				 * descriptor, or the lengths do not add up */
	AC_TXFLX_RING,		/* the segments do not fit in the ring under the
				 * refusal threshold (decided under txlock) */
	AC_TXFLX_N
};

extern const char *const brcms_ac_txflx_why_name[AC_TXFLX_N];

/*
 * A frame as the driver sees it, prefix and microcode header already in
 * the head or not (the lengths only matter): head_len, the linear part of
 * the head; head_frags, page fragments on the head; len, skb->len (the head
 * and every buffer of its list); nchild buffers on the list, the first
 * AC_TXFLX_SEG_MAX described by clen (their length) and cnonlin (page
 * fragments or a list of their own).
 */
struct brcms_ac_txflx_in {
	u32 head_len;
	bool head_frags;
	u32 len;
	unsigned int nchild;
	u32 clen[AC_TXFLX_SEG_MAX];
	bool cnonlin[AC_TXFLX_SEG_MAX];
};

/*
 * Segments of the frame: *nseg (1 + nchild) and their lengths in seglen
 * (seglen[0] = head_len), when OK; else the cause, *nseg = 1. segmax is
 * clamped to [2, AC_TXFLX_SEG_MAX]. A frame without a list (nchild 0) is
 * OK on one segment.
 */
enum brcms_ac_txflx_why brcms_ac_txflx_plan(const struct brcms_ac_txflx_in *in,
					    unsigned int segmax, u16 *seglen,
					    unsigned int *nseg);

/*
 * Room in the ring for a frame of nseg descriptors (txlock held): used,
 * descriptors in use before it; rlim, the refusal threshold of the post (a
 * frame is refused at used >= rlim + 1, brcms_ac_txpx_refuse). The whole
 * frame must fit under that threshold, as the frame of the transmit probe
 * on two descriptors (brcms_ac_txpx_two); else it goes linear. ndesc: size
 * of the ring, never filled (one slot always free).
 */
bool brcms_ac_txflx_fits(unsigned int used, unsigned int rlim,
			 unsigned int nseg, unsigned int ndesc);

/*
 * First word of the descriptor of segment k (0 to nseg - 1) on ring slot
 * slot: start of frame on segment 0, end of frame and interrupt on the last,
 * end of table on the last slot of the ring.
 */
u32 brcms_ac_txflx_ctrl1(unsigned int k, unsigned int nseg, unsigned int slot,
			 unsigned int ndesc);
/* Second word: the byte count */
u32 brcms_ac_txflx_ctrl2(u32 len);

/* Ring slot of segment k of a frame whose first slot is i */
unsigned int brcms_ac_txflx_slot(unsigned int i, unsigned int k,
				 unsigned int ndesc);
/*
 * Slots a frame takes back at its status, from the count kept on its first
 * slot (0 or 1: one descriptor).
 */
unsigned int brcms_ac_txflx_slots(unsigned int nseg);

/* Bins of the segments of a frame posted on its list: 2, 3, 4, 5 and more */
#define AC_TXFLX_NBIN		4
unsigned int brcms_ac_txflx_bin(unsigned int nseg);

#endif /* AC_TXFLX_H */
