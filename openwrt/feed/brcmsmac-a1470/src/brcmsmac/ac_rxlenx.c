// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the plain part of the length read of a receive buffer
 * on a DMA-coherent device. See ac_rxlenx.h.
 */
#include <linux/string.h>

#include "ac_rxlenx.h"

const char *const brcms_ac_rxlenx_ring_name[AC_RXLENX_RING_N] = {
	[AC_RXLENX_RING_NOWRITE] = "the CPU writes nothing into the receive buffers; a header equal to the last one of the slot is waited for",
	[AC_RXLENX_RING_NOTCOH] = "device not coherent: first word set to zero at each post, cleaned by the DMA API",
	[AC_RXLENX_RING_OFF] = "ac_rx_nowrite=0: first word set to zero at each post, LEFT DIRTY (the DMA API does no clean)",
	[AC_RXLENX_RING_NOTLINEAR] = "ring not in the linear mapping: first word set to zero at each post, LEFT DIRTY",
	[AC_RXLENX_RING_LOWPA] = "ring below 0x80000000: first word set to zero at each post, LEFT DIRTY",
	[AC_RXLENX_RING_NOBCAST] = "cache maintenance not broadcast (ACTLR.FW 0): first word set to zero at each post, LEFT DIRTY",
};

const char *const brcms_ac_rxlenx_csum_name[AC_RXLENX_CSUM_N] = {
	[AC_RXLENX_CSUM_OK] = "allowed",
	[AC_RXLENX_CSUM_PROBE] = "a probe of passes 10 to 12 runs (ac_dma_probe, ac_rx_hi or the coherent path)",
	[AC_RXLENX_CSUM_ZERO] = "coherent device and the first word of each receive buffer set to zero by the CPU (a dirty line may be written back over the frame)",
	[AC_RXLENX_CSUM_SKB] = "coherent device and ac_rx_zc=2 (fresh skbs of the allocator may hold dirty lines, none cleaned)",
};

enum brcms_ac_rxlenx_state brcms_ac_rxlenx_state(const u8 *hdr,
						 const u8 *last)
{
	if (!hdr[0] && !hdr[1])
		return AC_RXLENX_ZERO;
	if (last && !memcmp(hdr, last, AC_RXLENX_CMP))
		return AC_RXLENX_SAME;
	return AC_RXLENX_READY;
}

bool brcms_ac_rxlenx_odd(unsigned int len)
{
	return len && (len < AC_RXLENX_MIN || len > AC_RXLENX_MAX);
}

enum brcms_ac_rxlenx_ring brcms_ac_rxlenx_ring(bool coherent, bool param,
					       bool linear, u64 pa, u64 end,
					       bool bcast)
{
	if (!coherent)
		return AC_RXLENX_RING_NOTCOH;
	if (!param)
		return AC_RXLENX_RING_OFF;
	if (!linear)
		return AC_RXLENX_RING_NOTLINEAR;
	if (pa < AC_RXLENX_NATIVE_PA || end < pa)
		return AC_RXLENX_RING_LOWPA;
	if (!bcast)
		return AC_RXLENX_RING_NOBCAST;
	return AC_RXLENX_RING_NOWRITE;
}

enum brcms_ac_rxlenx_csum brcms_ac_rxlenx_csum(bool probe, bool coherent,
					       bool nowrite, unsigned int rx_zc)
{
	if (probe)
		return AC_RXLENX_CSUM_PROBE;
	if (!coherent)
		return AC_RXLENX_CSUM_OK;	/* as before: zero cleaned */
	if (rx_zc == 2)
		return AC_RXLENX_CSUM_SKB;
	if (!nowrite)
		return AC_RXLENX_CSUM_ZERO;
	/*
	 * rx_zc 0, 1 (unwritten ring), 3 (pool: cleaned at each entry) or 4
	 * (J9 pass 23: pool, cleaned when new, only read by the CPU since)
	 */
	return AC_RXLENX_CSUM_OK;
}

const char *const brcms_ac_rxlenx_pool_name[AC_RXLENX_POOL_N] = {
	[AC_RXLENX_POOL_ON] = "on",
	[AC_RXLENX_POOL_PROBE] = "a probe of passes 10 to 12 runs (ac_dma_probe, ac_rx_hi or the coherent path)",
	[AC_RXLENX_POOL_NOTCOH] = "device not coherent for the DMA API (ac_rx_zc=2 is the mode without a copy there)",
	[AC_RXLENX_POOL_RING] = "the ring of pass 14 is not left unwritten (see the J9-39-L line; ac_rx_nowrite and its conditions are needed)",
	[AC_RXLENX_POOL_LAYOUT] = "the zone of the core and the skb_shared_info would share a line in the page",
};

enum brcms_ac_rxlenx_pool brcms_ac_rxlenx_pool(bool probe, bool coherent,
					       bool nowrite, bool layout_ok)
{
	if (probe)
		return AC_RXLENX_POOL_PROBE;
	if (!coherent)
		return AC_RXLENX_POOL_NOTCOH;
	if (!nowrite)
		return AC_RXLENX_POOL_RING;
	if (!layout_ok)
		return AC_RXLENX_POOL_LAYOUT;
	return AC_RXLENX_POOL_ON;
}

bool brcms_ac_rxlenx_pool_layout(unsigned int page_size, unsigned int shinfo,
				 unsigned int hr, unsigned int zone,
				 unsigned int align)
{
	unsigned int end = hr + zone;

	if (!align || (align & (align - 1)) || hr % align || end % align)
		return false;
	if (shinfo >= page_size || end < hr)
		return false;
	/* first line of the skb_shared_info: after the last of the zone */
	return end <= ((page_size - shinfo) & ~(align - 1));
}

enum brcms_ac_rxlenx_route brcms_ac_rxlenx_pool_route(int flen, bool amsdu,
						      bool monitor)
{
	if (monitor)
		return AC_RXLENX_ROUTE_MONITOR;
	if (amsdu)			/* the A-MSDU code takes the page */
		return AC_RXLENX_ROUTE_UP;
	if (flen < AC_RXLENX_POOL_COPYMAX)
		return AC_RXLENX_ROUTE_SHORT;
	return AC_RXLENX_ROUTE_UP;
}
