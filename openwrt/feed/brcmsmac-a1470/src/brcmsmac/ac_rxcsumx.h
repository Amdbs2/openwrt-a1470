/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the checksum marking on receive
 * (clean-room spec 39 §3.5 "remise au
 * système" point 3 and §5). No kernel call, so that hosttest/rxcsum.c builds
 * ac_rxcsumx.c on the PC.
 *
 * The original driver hands each received TCP frame to the stack marked
 * "IPv4 and TCP sums already checked" (clean-room spec 39 §3.5). Here the judge says
 * whether one 802.11 frame, as it goes to mac80211 (FCS removed; CCMP header
 * and MIC still in place when the core decrypted it), may be marked
 * CHECKSUM_UNNECESSARY. It refuses in every doubtful case; the first reason
 * found is returned, in the order of the enum.
 */
#ifndef AC_RXCSUMX_H
#define AC_RXCSUMX_H

#include <linux/types.h>

/* ac_rx_csum: what may be marked */
#define AC_CSUMX_MODE_OFF	0
#define AC_CSUMX_MODE_TCP4	1	/* TCP over IPv4, as the original */
#define AC_CSUMX_MODE_TCP46	2	/* also TCP over IPv6 (beyond it) */

/* Flags of the frame, from its receive status */
#define AC_CSUMX_F_FCSBAD	0x01	/* FCS error reported by the core */
#define AC_CSUMX_F_DECRYPTED	0x02	/* decrypted by the core, MIC good */

enum brcms_ac_csumx_why {
	AC_CSUMX_MARK = 0,	/* may be marked */
	AC_CSUMX_FCS,		/* FCS error */
	AC_CSUMX_SHORT,		/* too short for the headers looked at */
	AC_CSUMX_NOTQOSDATA,	/* not a QoS data frame with a body */
	AC_CSUMX_DS,		/* both or neither of ToDS and FromDS */
	AC_CSUMX_GROUP,		/* group address 1 */
	AC_CSUMX_FRAG,		/* 802.11 fragment */
	AC_CSUMX_AMSDU,		/* A-MSDU (bit 7 of the QoS control) */
	AC_CSUMX_CLEAR,		/* not protected: only the FCS checked it */
	AC_CSUMX_NOTHW,		/* protected, not decrypted by the core */
	AC_CSUMX_SNAP,		/* no RFC 1042 LLC/SNAP header */
	AC_CSUMX_PROTO,		/* not IPv4 (nor IPv6 in mode 2) */
	AC_CSUMX_IP,		/* IP header not plain or lengths off */
	AC_CSUMX_IPFRAG,	/* IPv4 fragment */
	AC_CSUMX_L4,		/* not TCP (IPv6: next header not TCP) */
	AC_CSUMX_TCP,		/* TCP header length off */
	AC_CSUMX_N
};

extern const char *const brcms_ac_csumx_name[AC_CSUMX_N];

/*
 * fr, len: the 802.11 frame without its FCS; flags: AC_CSUMX_F_*; mode:
 * AC_CSUMX_MODE_TCP4 or _TCP46. *v6 (may be NULL) tells IPv6 on a mark.
 */
enum brcms_ac_csumx_why brcms_ac_csumx_judge(const u8 *fr, unsigned int len,
					     unsigned int flags,
					     unsigned int mode, bool *v6);

/*
 * J9 pass 23 (ac_rx_zc = 4): the same judge for a frame of len bytes of
 * which only the first hlen may be read (its linear head; the body is a page
 * fragment). The lengths are checked against len; a header that is not
 * whole in the head gives AC_CSUMX_SHORT. hlen = len: brcms_ac_csumx_judge.
 */
enum brcms_ac_csumx_why brcms_ac_csumx_judge_hd(const u8 *fr, unsigned int len,
						unsigned int hlen,
						unsigned int flags,
						unsigned int mode, bool *v6);

#endif
