/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the reception with the body of the
 * frame as a page fragment (ac_rx_zc = 4). No kernel call, so that hosttest/rxfrag.c builds
 * ac_rxfragx.c on the PC.
 *
 * With ac_rx_zc = 4, a frame of a pool page goes up to mac80211 as a short
 * linear head that holds a copy of its headers, the rest of the frame left
 * in the page as the one fragment of the skb. The stack then never writes
 * into the page (checked in the sources of Linux 6.18.60 and backports 7.2,
 * see ac_rxpool.c): a page that comes back to the pool was only read by the
 * CPU, so it can enter the ring again with no cache operation.
 *
 * The head holds what mac80211 and the stack read and write in place:
 *  - the 802.11 header (QoS control, HT control, four addresses) and the
 *    CCMP header: mac80211 pulls them (pskb_may_pull), then moves the
 *    802.11 header over the CCMP one (memmove in the head);
 *  - the LLC/SNAP header (RFC 1042 or bridge tunnel), which cfg80211 takes
 *    off before it pushes the Ethernet header in the head;
 *  - the IPv4 or IPv6 header and the TCP header with its options, or the
 *    UDP header: what NAT, routing and the software flow offload rewrite,
 *    each after skb_ensure_writable or pskb_may_pull, which would pull them
 *    into the head anyway (one more allocation per frame).
 * Nothing of the payload: GRO then appends the fragment of the next segment
 * to the first (the head holds the headers only).
 *
 * Any other frame (management, null, 802.11 fragment, unsplit A-MSDU, no
 * LLC/SNAP, neither IPv4 nor IPv6, headers longer than the bound) is copied
 * as before, its page left on the slot.
 */
#ifndef AC_RXFRAGX_H
#define AC_RXFRAGX_H

#include <linux/types.h>

/* Bytes of headers put into the head at most (30 + 4 + 8 + 8 + 60 + 60) */
#define AC_RXFRAGX_HEAD_MAX	192

enum brcms_ac_rxfragx_why {
	AC_RXFRAGX_FRAG = 0,	/* headers found: the body as a fragment */
	AC_RXFRAGX_NOTDATA,	/* not a data frame with a body */
	AC_RXFRAGX_SHORT,	/* too short for its headers, or no body left */
	AC_RXFRAGX_FRAG80211,	/* 802.11 fragment (defragmented by mac80211) */
	AC_RXFRAGX_AMSDU,	/* A-MSDU not split by the driver */
	AC_RXFRAGX_SNAP,	/* no LLC/SNAP header */
	AC_RXFRAGX_PROTO,	/* neither IPv4 nor IPv6 */
	AC_RXFRAGX_IP,		/* IP or TCP header not plain */
	AC_RXFRAGX_LONG,	/* headers longer than AC_RXFRAGX_HEAD_MAX */
	AC_RXFRAGX_N
};

extern const char *const brcms_ac_rxfragx_name[AC_RXFRAGX_N];

/*
 * One 802.11 frame fr of flen bytes (FCS removed; CCMP header and MIC in
 * place when protected). On AC_RXFRAGX_FRAG: *head, the bytes from fr to
 * copy into the head (fewer than flen less the MIC: the fragment holds at
 * least one byte of the body), *l3, the offset of the IP header from fr.
 */
enum brcms_ac_rxfragx_why brcms_ac_rxfragx_frame(const u8 *fr,
						 unsigned int flen,
						 unsigned int *head,
						 unsigned int *l3);

/*
 * The MSDU of a subframe split by the driver (J9 pass 6b): LLC/SNAP at m,
 * len bytes, no MIC. Same outputs, from m.
 */
enum brcms_ac_rxfragx_why brcms_ac_rxfragx_msdu(const u8 *m, unsigned int len,
						unsigned int *head,
						unsigned int *l3);

/*
 * Bytes of headroom to reserve in a head whose data starts at address data,
 * so that the IP header (at l3 from the data) is at 0 modulo 4: mac80211
 * then has nothing to move (ieee80211_deliver_skb, without efficient
 * unaligned access).
 */
unsigned int brcms_ac_rxfragx_align(unsigned long data, unsigned int l3);

#endif
