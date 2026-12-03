/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the length read of a receive buffer
 * when the device is DMA-coherent.
 * No kernel call, so that hosttest/rxlen.c builds ac_rxlenx.c on the PC.
 *
 * The receive DMA gives no length: the frame size is the first 16-bit word
 * of the buffer, RxFrameSize (clean-room spec 11 §3.6 point 1). Clean-room spec 11 §3.2 step 4 and
 * clean-room spec 39 §3.1 point 6: the driver sets that word to zero when it posts the
 * buffer, and waits (1 us steps, 200 at most) while it still reads zero
 * (clean-room spec 11 §3.6 point 3). The original driver does so with no cache
 * operation, its device being coherent (clean-room spec 39 §3.2).
 *
 * Measured on the A1470 (25/11/2026): at the native
 * address of the RAM, the core writes through the coherency port and the
 * CPU sees it with no cache operation, but a line left dirty by the CPU can
 * be written back over what the core wrote (about 3 buffers in a million),
 * and pushing it from the L1 to the L2 does not help; clean lines never
 * fault. When the DMA API holds the device coherent it does no clean at
 * all, so the zero of RxFrameSize stays a dirty line.
 *
 * Here, on such a device, the CPU writes nothing into the ring of receive
 * buffers (allocated coherent, cleaned once to the memory when the ring is
 * started). The zero is replaced by a copy of the receive header of the
 * last frame taken from each slot, kept by the driver: a header still equal
 * to it means the core's write is not seen yet, and is waited for as the
 * zero is. A header that stays equal is a write of the core lost (or not
 * there): the buffer is dropped and counted.
 */
#ifndef AC_RXLENX_H
#define AC_RXLENX_H

#include <linux/types.h>

/* Bytes of the receive header the microcode writes (clean-room spec 11 §4.1, 0..0x17) */
#define AC_RXLENX_CMP		24
/* PLCP 6 + shortest 802.11 frame (ACK, CTS: 10 bytes) + FCS 4 */
#define AC_RXLENX_MIN		20
/* pad 2 + PLCP 6 + longest VHT MPDU, FCS included (11454) */
#define AC_RXLENX_MAX		(2 + 6 + 11454)
/* Native address of the RAM, where the coherency port works (pass 11) */
#define AC_RXLENX_NATIVE_PA	0x80000000ull

/* What the header of a buffer says, the core's write seen or not */
enum brcms_ac_rxlenx_state {
	AC_RXLENX_READY = 0,	/* a frame: RxFrameSize not zero, header new */
	AC_RXLENX_ZERO,		/* RxFrameSize still zero */
	AC_RXLENX_SAME,		/* header equal to that of the last frame */
};

/*
 * hdr: the first AC_RXLENX_CMP bytes of the buffer as read; last: those of
 * the last frame taken from the slot, or NULL when the slot is zeroed at
 * each post (then only the zero is looked at).
 */
enum brcms_ac_rxlenx_state brcms_ac_rxlenx_state(const u8 *hdr,
						 const u8 *last);

/* A length read that no frame can have (not zero, out of [MIN, MAX]) */
bool brcms_ac_rxlenx_odd(unsigned int len);

/* May the CPU leave the ring of receive buffers unwritten? First refusal */
enum brcms_ac_rxlenx_ring {
	AC_RXLENX_RING_NOWRITE = 0,	/* yes: no zero, header compared */
	AC_RXLENX_RING_NOTCOH,		/* device not coherent: zero, as before */
	AC_RXLENX_RING_OFF,		/* ac_rx_nowrite = 0: zero kept */
	AC_RXLENX_RING_NOTLINEAR,	/* ring not in the linear mapping */
	AC_RXLENX_RING_LOWPA,		/* ring below the native address */
	AC_RXLENX_RING_NOBCAST,		/* cache maintenance not broadcast */
	AC_RXLENX_RING_N
};

extern const char *const brcms_ac_rxlenx_ring_name[AC_RXLENX_RING_N];

/*
 * coherent: the DMA API does no cache operation for the device; param:
 * ac_rx_nowrite; linear: the ring is in the linear mapping (its physical
 * address known, so that it can be cleaned once); pa, end: its physical
 * range [pa, end); bcast: cache maintenance by address reaches every core.
 */
enum brcms_ac_rxlenx_ring brcms_ac_rxlenx_ring(bool coherent, bool param,
					       bool linear, u64 pa, u64 end,
					       bool bcast);

/* May the frames of the ordinary path be marked checksum-checked? */
enum brcms_ac_rxlenx_csum {
	AC_RXLENX_CSUM_OK = 0,
	AC_RXLENX_CSUM_PROBE,	/* a probe of passes 10 to 12 runs */
	AC_RXLENX_CSUM_ZERO,	/* coherent device, ring zeroed at each post */
	AC_RXLENX_CSUM_SKB,	/* coherent device, ac_rx_zc = 2: fresh skbs */
	AC_RXLENX_CSUM_N
};

extern const char *const brcms_ac_rxlenx_csum_name[AC_RXLENX_CSUM_N];

/*
 * probe: a probe of passes 10 to 12 runs (ac_dma_probe, ac_rx_hi,
 * ac_dma_coh); coherent: as above; nowrite: the ring is left unwritten
 * (AC_RXLENX_RING_NOWRITE); rx_zc: ac_rx_zc of the session.
 */
enum brcms_ac_rxlenx_csum brcms_ac_rxlenx_csum(bool probe, bool coherent,
					       bool nowrite, unsigned int rx_zc);

/*
 * J9 pass 15, ac_rx_zc = 3 (ac_rxpool.c): reception without a copy on a
 * coherent device. Each slot of the ring gets a page of a page_pool of the
 * driver; the frame goes up to mac80211 in that page (build_skb, marked for
 * recycling), and the page comes back to the pool when the stack frees it.
 *
 * Rule of the dirty lines (passes 11, 12, 12b): no line of the zone the
 * core may write can be dirty when the buffer goes to the core.
 *  - A page that enters the ring (fresh from the system, or back from the
 *    stack, which may have written anywhere in it: mac80211 headers, NAT,
 *    in-place decryption, padding) gets the zero of RxFrameSize, then its
 *    whole zone cleaned to the memory, L1 then L2. Always: the driver cannot
 *    know which lines the stack wrote.
 *  - A page left on its slot (frame copied or dropped: the CPU only read
 *    it) is posted again with nothing written, as the ring of pass 14: the
 *    header of its last frame is compared.
 *  - Lines outside the zone (headroom, skb_shared_info) may stay dirty: the
 *    core never writes there, and the zone shares no line with them.
 */
#define AC_RXLENX_POOL_HR	128	/* bytes before the zone, in the page */
#define AC_RXLENX_POOL_ALIGN	64	/* L1_CACHE_BYTES; lines of 32 inside */
#define AC_RXLENX_POOL_COPYMAX	256	/* shorter 802.11 frames: copied */

enum brcms_ac_rxlenx_pool {
	AC_RXLENX_POOL_ON = 0,
	AC_RXLENX_POOL_PROBE,		/* a probe of passes 10 to 12 runs */
	AC_RXLENX_POOL_NOTCOH,		/* device not coherent */
	AC_RXLENX_POOL_RING,		/* ring not left unwritten (pass 14) */
	AC_RXLENX_POOL_LAYOUT,		/* zone and skb_shared_info overlap */
	AC_RXLENX_POOL_N
};

extern const char *const brcms_ac_rxlenx_pool_name[AC_RXLENX_POOL_N];

/*
 * May the receive pool run? coherent: as above; nowrite: the ring of pass
 * 14 is left unwritten (its conditions hold: linear mapping, native
 * address, broadcast of the cache maintenance); layout_ok: from
 * brcms_ac_rxlenx_pool_layout.
 */
enum brcms_ac_rxlenx_pool brcms_ac_rxlenx_pool(bool probe, bool coherent,
					       bool nowrite, bool layout_ok);

/*
 * Layout of a page of page_size bytes given to build_skb with frag_size =
 * page_size: the zone [hr, hr + zone) the core may write, then the
 * skb_shared_info (shinfo bytes, already rounded by SKB_DATA_ALIGN) at the
 * end of the page. True when the zone starts and ends on an align boundary
 * and no line of it is shared with the skb_shared_info.
 */
bool brcms_ac_rxlenx_pool_layout(unsigned int page_size, unsigned int shinfo,
				 unsigned int hr, unsigned int zone,
				 unsigned int align);

/* What becomes of a frame of a pool slot, flen its 802.11 length */
enum brcms_ac_rxlenx_route {
	AC_RXLENX_ROUTE_UP = 0,		/* the page goes up, no copy */
	AC_RXLENX_ROUTE_SHORT,		/* copied, the page stays on the slot */
	AC_RXLENX_ROUTE_MONITOR,	/* copied (monitor mode) */
};

enum brcms_ac_rxlenx_route brcms_ac_rxlenx_pool_route(int flen, bool amsdu,
						      bool monitor);

#endif
