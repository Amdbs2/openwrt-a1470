// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: reception on the MAC side for the d11 core rev 42 and
 * the microcode 840.1: address table, receive FIFO 0 (64-bit DMA), filter
 * bits of maccontrol, receive interrupt, and the 40-byte receive header.
 *
 * Specification: clean-room spec 11 of the a1470 project.
 * The bounded listening window of milestone J4 decodes the
 * frames into the kernel log (beacons of the neighbours, rate, channel,
 * RSSI); once the radio is started by mac80211, the same drain hands the
 * frames to brcms_ac_rx_deliver() (ac_mac80211.c).
 */

#include <linux/crc32.h>
#include <linux/ctype.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/seq_file.h>
#include <linux/skbuff.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

/*
 * Burst and prefetch fields of the receive control (clean-room spec 11 §3.2, question
 * 8 of §8): 1 = the values of Apple for the 4360 (4, 2, 0), 0 = zero as
 * brcmsmac writes them.
 */
static bool ac_rx_burst = true;
module_param(ac_rx_burst, bool, 0444);
MODULE_PARM_DESC(ac_rx_burst,
		 "AC cores: RX DMA burst/prefetch fields of Apple (1) or zero as brcmsmac (0)");

/* Interrupt coalescing (clean-room spec 11 §3.5): 0 = brcmsmac, 1 = Apple's default */
static bool ac_rx_lazy_apple;
module_param(ac_rx_lazy_apple, bool, 0444);
MODULE_PARM_DESC(ac_rx_lazy_apple,
		 "AC cores: intrcvlazy 0x200000C8 of Apple instead of 0x01000000");

/* MCTL_KEEPBADFCS, never set by Apple (clean-room spec 11 §3.4, question 3) */
static bool ac_rx_badfcs;
module_param(ac_rx_badfcs, bool, 0444);
MODULE_PARM_DESC(ac_rx_badfcs, "AC cores: set MCTL_KEEPBADFCS while listening");

/* Frames whose header is logged in full while listening */
static int ac_rx_dump = 3;
module_param(ac_rx_dump, int, 0444);
MODULE_PARM_DESC(ac_rx_dump, "AC cores: frames logged in detail while listening");

/*
 * Host side only, read at each start
 * of the radio under mac80211:
 *  - ac_rx_zc: 0 = each frame copied out of the coherent ring into a fresh
 *    skb (as before); 1 = the same copy, the skb data put at the offset
 *    modulo 4 the frame has in the DMA buffer (46 or 48); 2 = no copy: each
 *    descriptor gets its own skb, mapped for streaming DMA, which goes up to
 *    mac80211 as is (as dma_rxfill and dma_rx of brcmsmac); a fresh one
 *    takes its place in the ring.
 *  - ac_rx_lean: per-frame diagnostic counters left out (J7 widths and
 *    sub-bands, VHT reserved bits, probe requests, STBC and sounding frames
 *    of pass 4); nothing that mac80211 gets changes.
 *  - ac_rx_prof (writable at any time): 1 = time of each turn of the
 *    interrupt thread and of each NAPI poll; 2 = also the time spent inside
 *    mac80211 for each frame. J9-P5 line with the statistics, and the file
 *    a1470/rxprof in the debugfs of the radio (read: since the last read).
 */
/*
 * J9 pass 15: 3 = no copy on a coherent device, from a pool of pages
 * recycled by the stack, each page cleaned to the memory when it enters
 * the ring (ac_rxpool.c); refused (copy, 0) on a device that is not
 * coherent or without the unwritten ring of pass 14.
 * J9 pass 23: 4 = the same pool, refused in the same cases; each data frame
 * goes up as a short head holding a copy of its headers and the rest of the
 * frame as a fragment of its page, which the stack then only reads; a page
 * is cleaned to the memory once, when the pool takes it from the system,
 * and enters the ring with nothing written when it comes back (ac_rxpool.c,
 * ac_rxfragx.h).
 */
static uint ac_rx_zc;
module_param(ac_rx_zc, uint, 0444);
MODULE_PARM_DESC(ac_rx_zc,
		 "AC cores: receive buffers: 0 = copy (default), 1 = copy at the alignment of the DMA buffer, 2 = no copy (the buffer becomes the skb), 3 = no copy on a coherent device, pages of a recycled pool cleaned to the memory at each entry into the ring, 4 = the same pool, headers copied into a short head and the body left in the page as a fragment, a page cleaned only when new from the system");

static bool ac_rx_lean;
module_param(ac_rx_lean, bool, 0444);
MODULE_PARM_DESC(ac_rx_lean,
		 "AC cores: leave out the per-frame diagnostic counters of the receive path");

static uint ac_rx_prof;
module_param(ac_rx_prof, uint, 0644);
MODULE_PARM_DESC(ac_rx_prof,
		 "AC cores: measure the receive path: 0 = off (default), 1 = per turn of the IRQ thread and per NAPI poll, 2 = also inside mac80211 per frame");

unsigned int brcms_ac_rx_prof(void)
{
	return READ_ONCE(ac_rx_prof);
}

/*
 * Clean-room spec 39 §3.5 and §5, read at each
 * start of the radio under mac80211, both closed by default:
 *  - ac_rx_csum: frames of the ordinary path that the judge of ac_rxcsumx.c
 *    accepts go to mac80211 marked CHECKSUM_UNNECESSARY, as the original
 *    driver marks the TCP frames it gives to the system: 1 = TCP over IPv4
 *    only (as the original), 2 = TCP over IPv6 too. Only frames decrypted
 *    by the core with a key of ours (CCMP MIC checked by the core); never
 *    an FCS error, a frame left to software decryption, a fragment, an
 *    A-MSDU, a group frame, a frame in clear. Refused for the session when
 *    a probe of passes 10 to 12 (ac_dma_probe, ac_rx_hi, ac_dma_coh) runs.
 *    Counters by reason: J9-39-S line.
 *  - ac_rx_regs: the status of the receive ring (current descriptor) is
 *    read again only once the frames up to the last value read are taken
 *    (clean-room spec 39 §2), not at each lot of AC_RX_BOUND; the TSF that dates the
 *    frames is read with it. Reads counted in any case: J9-39-R line.
 */
static uint ac_rx_csum;
module_param(ac_rx_csum, uint, 0444);
MODULE_PARM_DESC(ac_rx_csum,
		 "AC cores: received TCP frames decrypted by the core given to the stack as checksum-checked: 0 = never (default), 1 = TCP over IPv4, 2 = TCP over IPv4 and IPv6");

static bool ac_rx_regs;
module_param(ac_rx_regs, bool, 0444);
MODULE_PARM_DESC(ac_rx_regs,
		 "AC cores: read the receive ring status (and the TSF) again only when the last value read is used up (clean-room spec 39), not at each lot");

/*
 * See ac_rxlenx.h; read at each start of
 * the radio under mac80211, only on a device the DMA API holds coherent
 * (dma-coherent in the device tree): the CPU writes nothing into the ring of
 * receive buffers, which is cleaned once to the memory at the start of the
 * ring; RxFrameSize is no longer set to zero at each post, a header equal to
 * that of the last frame of the slot is waited for instead. 0 keeps the
 * zero, left dirty (to measure; ac_rx_csum is then refused). Without effect
 * on a device that is not coherent: the zero, cleaned by the DMA API.
 */
static bool ac_rx_nowrite = true;
module_param(ac_rx_nowrite, bool, 0644);
MODULE_PARM_DESC(ac_rx_nowrite,
		 "AC cores, coherent device only: write nothing into the receive buffers (no zero of RxFrameSize; a header equal to the last one of the slot is waited for instead), default 1");

/*
 * Slots of the receive ring,
 * read once when the ring is allocated: 64 (default, as before) or 128 (the
 * double ring, for a trial; 256 KiB of coherent buffers). The probe of pass
 * 10 keeps to the first 64 slots.
 */
static uint ac_rx_ring = AC_RX_NSTD;
module_param(ac_rx_ring, uint, 0444);
MODULE_PARM_DESC(ac_rx_ring,
		 "AC cores: slots of the receive ring: 64 (default) or 128");

/* Receive control bits (clean-room spec 11 §1.2; dma.c names) */
#define AC_RC_RE		0x00000001
#define AC_RC_RO_SHIFT		1
#define AC_RC_PD		0x00000800
#define AC_RC_AE		0x00030000
#define AC_RC_BURST_SHIFT	18
#define AC_RC_PF_SHIFT		21
#define AC_RC_PFTH_SHIFT	24
#define AC_RC_TUNABLES		0x03fc0000	/* bits 25:18 */

#define AC_RS0_CD_MASK		0x00001fff
#define AC_RS0_RS_MASK		0xf0000000

#define AC_DD_EOT		0x10000000	/* D64_CTRL1_EOT */
#define AC_DD_BC_MASK		0x00007fff
#define AC_DMA_PCIE_H32		0x80000000	/* SI_PCIE_DMA_H32 of brcmsmac */

/* Receive header fields (clean-room spec 11 §4.1) */
#define RXH_FRAMESIZE		0x00
#define RXH_PRS0		0x04
#define RXH_PRS1		0x06
#define RXH_PRS2		0x08
#define RXH_PRS3		0x0a
#define RXH_PRS4		0x0c
#define RXH_PRS5		0x0e
#define RXH_RS1			0x10
#define RXH_RS2			0x12
#define RXH_TSF			0x14
#define RXH_CHAN		0x16

#define PRXS0_FT_MASK		0x0003
#define PRXS0_SHORTH		0x0080
#define PRXS0_BAD		0x0310	/* UNSRATE, PLCPFV, PLCPHCF */
#define RXS_FCSERR		0x0001
#define RXS_PBPRES		0x0004
#define RXS_AMSDU		0x0001
#define RXS_PHYRXST_VALID	0x0100

#define AC_PLCP_LEN		6
#define AC_RX_BOUND		8	/* frames per pass, RXBND of brcmsmac */

/* Address table entries and attributes (clean-room spec 11 §1.4, §3.3) */
#define AC_AMT_N		64
#define AC_AMT_MAC		63
#define AC_AMT_BSSID		62
#define AC_AMT_ATTR_MAC		0x8008

/* ---------------------------------------------------------------------- */
/* Address table (§1.4, §3.3)                                             */
/* ---------------------------------------------------------------------- */

void brcms_ac_amt_write(struct brcms_ac *ac, int n, const u8 *addr, u16 attr)
{
	unsigned long fl;

	spin_lock_irqsave(&ac->objlock, fl);
	bcma_write32(ac->core, AC_D11_OBJADDR, AC_OBJADDR_RCMTA_SEL |	/* 1 */
		     AC_OBJADDR_WINC | AC_OBJADDR_RINC | (2 * n));
	bcma_read32(ac->core, AC_D11_OBJADDR);				/* 2 */
	bcma_write32(ac->core, AC_D11_OBJDATA, get_unaligned_le32(addr));	/* 3 */
	bcma_write32(ac->core, AC_D11_OBJDATA,				/* 4 */
		     get_unaligned_le16(addr + 4) | (u32)attr << 16);
	spin_unlock_irqrestore(&ac->objlock, fl);
}

void brcms_ac_amt_read(struct brcms_ac *ac, int n, u32 *w0, u32 *w1)
{
	unsigned long fl;

	spin_lock_irqsave(&ac->objlock, fl);
	bcma_write32(ac->core, AC_D11_OBJADDR, AC_OBJADDR_RCMTA_SEL |
		     AC_OBJADDR_WINC | AC_OBJADDR_RINC | (2 * n));
	bcma_read32(ac->core, AC_D11_OBJADDR);
	*w0 = bcma_read32(ac->core, AC_D11_OBJDATA);
	*w1 = bcma_read32(ac->core, AC_D11_OBJDATA);
	spin_unlock_irqrestore(&ac->objlock, fl);
}

static void ac_amt_log(struct brcms_ac *ac, const char *tag, const char *when)
{
	static const int ent[3] = { 0, 62, 63 };
	u32 w0[3], w1[3];
	int i;

	for (i = 0; i < 3; i++)
		brcms_ac_amt_read(ac, ent[i], &w0[i], &w1[i]);
	ac_info(ac, "%s: address table %s: entry 0 %08x %08x, 62 %08x %08x, 63 %08x %08x\n",
		tag, when, w0[0], w1[0], w0[1], w1[1], w0[2], w1[2]);
}

/* Erase of the 64 entries, core init (clean-room spec 04 §3.5 step 2) */
void brcms_ac_amt_clear(struct brcms_ac *ac)
{
	static const u8 zero[6];
	int n;

	for (n = 0; n < AC_AMT_N; n++)
		brcms_ac_amt_write(ac, n, zero, 0);
	ac_amt_log(ac, "J4-11-A3", "after the core init");
}

/* MAC address in entry 63, attributes kept (§1.4 last paragraph) */
void brcms_ac_amt_set_mac(struct brcms_ac *ac, const u8 *addr)
{
	u32 w0, w1, n0, n1, m0, m1;

	brcms_ac_amt_read(ac, AC_AMT_MAC, &w0, &w1);
	brcms_ac_amt_read(ac, AC_AMT_MAC - 1, &n0, &n1);
	brcms_ac_amt_write(ac, AC_AMT_MAC, addr, AC_AMT_ATTR_MAC | (w1 >> 16));
	brcms_ac_amt_read(ac, AC_AMT_MAC, &w0, &w1);
	brcms_ac_amt_read(ac, AC_AMT_MAC - 1, &m0, &m1);
	/* clean-room spec 20 §3.1 step 2, clean-room spec 18 §3.7: block ack template, 0x48 */
	brcms_ac_ampdu_tpl_mac(ac, addr);
	ac_info(ac, "J4-11-A3: entry 63 %08x %08x for %pM (attributes %04x): %s; entry 62 %s\n",
		w0, w1, addr, w1 >> 16,
		(w0 == get_unaligned_le32(addr) &&
		 (w1 & 0xffff) == get_unaligned_le16(addr + 4) &&
		 (w1 >> 16) == AC_AMT_ATTR_MAC) ? "ok" : "DIFFER",
		(m0 == n0 && m1 == n1) ? "unchanged" : "CHANGED");
}

/* ---------------------------------------------------------------------- */
/* Receive FIFO 0 (§1.2, §3.2)                                            */
/* ---------------------------------------------------------------------- */

int brcms_ac_rx_alloc(struct brcms_ac *ac)
{
	struct device *dma = ac->core->dma_dev;
	size_t rsz;

	/* J9 pass 21: the double ring if asked, else (or if refused) 64 */
	ac->rx_n = ac_rx_ring >= AC_RX_NDESC ? AC_RX_NDESC : AC_RX_NSTD;
	rsz = ac->rx_n * sizeof(struct brcms_ac_dd);
	/* 8 KiB keeps the ring inside one 8 KiB block (D64RINGALIGN) */
	ac->rxd = dma_alloc_coherent(dma, 8192, &ac->rxd_pa, GFP_KERNEL);
	if (!ac->rxd)
		return -ENOMEM;
	ac->rxbuf = dma_alloc_coherent(dma, ac->rx_n * AC_RX_BUFSZ,
				       &ac->rxbuf_pa, GFP_KERNEL);
	if (!ac->rxbuf && ac->rx_n > AC_RX_NSTD) {
		ac_warn(ac, "J9-P21-R: no memory for a ring of %u slots: %u\n",
			ac->rx_n, AC_RX_NSTD);
		ac->rx_n = AC_RX_NSTD;
		rsz = ac->rx_n * sizeof(struct brcms_ac_dd);
		ac->rxbuf = dma_alloc_coherent(dma, ac->rx_n * AC_RX_BUFSZ,
					       &ac->rxbuf_pa, GFP_KERNEL);
	}
	if (!ac->rxbuf) {
		dma_free_coherent(dma, 8192, ac->rxd, ac->rxd_pa);
		ac->rxd = NULL;
		return -ENOMEM;
	}
	memset(ac->rxd, 0, rsz);
	if ((ac->rxd_pa & 0x1fff) || ((u64)ac->rxd_pa >> 32) ||
	    ((u64)(ac->rxbuf_pa + ac->rx_n * AC_RX_BUFSZ - 1) >> 32))
		ac_warn(ac, "J4: ring at %pad, buffers at %pad: not 8 KiB aligned or above 4 GiB\n",
			&ac->rxd_pa, &ac->rxbuf_pa);
	if (ac->rx_n != AC_RX_NSTD)
		ac_info(ac, "J9-P21-R: receive ring of %u slots (ac_rx_ring)\n",
			ac->rx_n);
	return 0;
}

void brcms_ac_rx_free(struct brcms_ac *ac)
{
	struct device *dma = ac->core->dma_dev;

	brcms_ac_rx_zc_flush(ac);
	brcms_ac_rxpool_mode(ac, false);	/* J9 pass 15: pool, if left */
	brcms_ac_probe_flush(ac);	/* J9 pass 10 */
	brcms_ac_rxhi_flush(ac);	/* J9 pass 11, part B */
	if (ac->rxbuf)
		dma_free_coherent(dma, ac->rx_n * AC_RX_BUFSZ, ac->rxbuf,
				  ac->rxbuf_pa);
	if (ac->rxd)
		dma_free_coherent(dma, 8192, ac->rxd, ac->rxd_pa);
	ac->rxbuf = NULL;
	ac->rxd = NULL;
}

static u8 *ac_rxbuf(struct brcms_ac *ac, unsigned int i)
{
	return ac->rxbuf + i * AC_RX_BUFSZ;
}

/*
 * Buffer i of the coherent ring before it goes to the core: RxFrameSize set
 * to zero (clean-room spec 11 §3.2 step 4), except on a coherent device with
 * ac_rx_nowrite (J9 pass 14): nothing written, no line made dirty.
 */
static void ac_rx_ring_arm(struct brcms_ac *ac, unsigned int i)
{
	if (!ac->rx_nowr)
		put_unaligned_le32(0, ac_rxbuf(ac, i));	/* RxFrameSize goes there */
}

/*
 * Buffer of slot i, posted: the skb of ac_rx_zc = 2, the page of the pool
 * (ac_rx_zc = 3, J9 pass 15), or the coherent ring.
 */
static u8 *ac_rx_bufp(struct brcms_ac *ac, unsigned int i)
{
	if (ac->rx_skb[i])
		return ac->rx_skb[i]->data;
	if (ac->rxpool.va[i])
		return ac->rxpool.va[i];
	return ac_rxbuf(ac, i);
}

/* Slot i holds a buffer that can go up as is (ac_rx_zc 2 or 3) */
static bool ac_rx_slot_zc(struct brcms_ac *ac, unsigned int i)
{
	return ac->rx_skb[i] || ac->rxpool.va[i];
}

/* J9 pass 14: header of the last frame of slot i, as it is in the buffer */
static void ac_rx_ring_keep(struct brcms_ac *ac, unsigned int i)
{
	if (ac->rx_nowr && !ac->rx_skb[i])
		memcpy(ac->rx_last[i], ac_rx_bufp(ac, i), AC_RXLENX_CMP);
}

/*
 * J9 pass 14: at each start of the radio under mac80211, before the core
 * init fills the ring. The ring is left unwritten only on a coherent device
 * whose ring is in the linear mapping at the native address (where the
 * coherency port works, J9 pass 11) and whose cache maintenance by address
 * reaches the other core (for the clean of the start).
 */
static void ac_rx_nowr_mode(struct brcms_ac *ac)
{
	bool coh = brcms_ac_dma_coherent(ac);
	bool lin = ac->rxbuf && virt_addr_valid(ac->rxbuf);
	u64 pa = lin ? (u64)virt_to_phys(ac->rxbuf) : 0;
	u32 actlr = 0;
	bool bc = brcms_ac_maint_broadcast(&actlr);

	ac->rx_ring = brcms_ac_rxlenx_ring(coh, ac_rx_nowrite, lin, pa,
					   pa + ac->rx_n * AC_RX_BUFSZ, bc);
	ac->rx_nowr = ac->rx_ring == AC_RXLENX_RING_NOWRITE;
	if (coh)
		ac_info(ac, "J9-39-L: DMA API: device coherent; receive ring at %#llx (ACTLR %08x): %s\n",
			(unsigned long long)pa, actlr,
			brcms_ac_rxlenx_ring_name[ac->rx_ring]);
}

/*
 * J9 pass 14: ring started (DMA stopped, nothing posted): with rx_nowr, the
 * lines of the whole ring cleaned to the memory once (L1 then L2: the zeros
 * of the allocation, which the DMA API does not clean for a coherent
 * device, and the zeros of earlier sessions without rx_nowr), then the
 * header of each slot kept as the one of its last frame.
 */
static void ac_rx_ring_start(struct brcms_ac *ac)
{
	unsigned int i, n;
	u64 t;

	if (!ac->rx_nowr)
		return;
	t = ktime_get_ns();
	n = brcms_ac_full_clean(ac->rxbuf, ac->rx_n * AC_RX_BUFSZ);
	for (i = 0; i < ac->rx_n; i++)
		memcpy(ac->rx_last[i], ac_rxbuf(ac, i), AC_RXLENX_CMP);
	ac_info(ac, "J9-39-L: receive ring cleaned to the memory, %u lines in %llu us; no CPU write into it from now\n",
		n, div_u64(ktime_get_ns() - t, 1000));
}

/*
 * J9 pass 5, ac_rx_zc = 2: buffer of slot i, posted. The ring of coherent
 * buffers is uncached on this SoC (PCIe not marked dma-coherent): reading a
 * frame there costs one bus access per word. A streaming buffer is read
 * through the cache once the range the CPU reads is synchronised.
 */
/*
 * J9 pass 12: the slot decides (an skb, or the coherent ring), not the mode
 * of the session: after a close of the coherent path the ring holds both
 * for a while. With ac_rx_zc = 2 every slot posted holds its skb; with 0 or
 * 1 none does (ac_rx_bufp, above).
 */

/* J9 pass 12: no cache operation on the coherent path */
static void ac_rx_sync(struct brcms_ac *ac, unsigned int i, unsigned int len)
{
	if (ac->rx_zc == 2 && !ac->coh.on)
		dma_sync_single_for_cpu(ac->core->dma_dev, ac->rx_skb_pa[i],
					len, DMA_BIDIRECTIONAL);
}

/* The skb of slot i freed, its mapping undone (J9 pass 12: coherent aware) */
static void ac_rx_skb_drop(struct brcms_ac *ac, unsigned int i)
{
	bool coh = ac->coh.slot[i];

	dma_unmap_single_attrs(ac->core->dma_dev, ac->rx_skb_pa[i],
			       AC_RX_BUFSZ, DMA_BIDIRECTIONAL,
			       coh ? DMA_ATTR_SKIP_CPU_SYNC : 0);
	if (unlikely(coh))
		brcms_ac_coh_unslot(ac, i);
	dev_kfree_skb_any(ac->rx_skb[i]);
	ac->rx_skb[i] = NULL;
}

/*
 * Buffer of slot i for ac_rx_zc = 2: the one still there (frame not handed
 * over: posted again), or a fresh skb. The first word is set to zero before
 * the device gets the buffer (§3.2 step 4), hence the bidirectional mapping:
 * the CPU write must reach the memory before the DMA (a FROM_DEVICE mapping
 * would only invalidate the line). Returns the bus address, 0 if none.
 */
static dma_addr_t ac_rx_zc_buf(struct brcms_ac *ac, unsigned int i)
{
	struct device *dma = ac->core->dma_dev;
	struct sk_buff *skb = ac->rx_skb[i];
	dma_addr_t pa;

	/* J9 pass 12: the coherent path, else (closed now) the coherent ring */
	if (unlikely(ac->coh.rx)) {
		if (brcms_ac_coh_post(ac, i, &pa))
			return pa;
		if (ac->rx_skb[i])
			ac_rx_skb_drop(ac, i);
		ac_rx_ring_arm(ac, i);
		return ac->rxbuf_pa + i * AC_RX_BUFSZ;
	}
	if (skb) {
		put_unaligned_le32(0, skb->data);
		dma_sync_single_for_device(dma, ac->rx_skb_pa[i], 4,
					   DMA_BIDIRECTIONAL);
		ac->rxp.recycled++;
		return ac->rx_skb_pa[i];
	}
	skb = dev_alloc_skb(AC_RX_BUFSZ);
	if (!skb) {
		ac->rxp.nomem++;
		return 0;
	}
	put_unaligned_le32(0, skb->data);
	pa = dma_map_single(dma, skb->data, AC_RX_BUFSZ, DMA_BIDIRECTIONAL);
	if (dma_mapping_error(dma, pa)) {
		dev_kfree_skb_any(skb);
		ac->rxp.nomem++;
		return 0;
	}
	if (upper_32_bits(pa)) {	/* the descriptor takes 32 bits only */
		dma_unmap_single(dma, pa, AC_RX_BUFSZ, DMA_BIDIRECTIONAL);
		dev_kfree_skb_any(skb);
		ac->rxp.nomem++;
		return 0;
	}
	ac->rx_skb[i] = skb;
	ac->rx_skb_pa[i] = pa;
	return pa;
}

/* The skb of slot i leaves the ring (synchronised by the caller) */
static struct sk_buff *ac_rx_zc_take(struct brcms_ac *ac, unsigned int i)
{
	struct sk_buff *skb = ac->rx_skb[i];

	dma_unmap_single_attrs(ac->core->dma_dev, ac->rx_skb_pa[i],
			       AC_RX_BUFSZ, DMA_BIDIRECTIONAL,
			       DMA_ATTR_SKIP_CPU_SYNC);
	if (unlikely(ac->coh.slot[i]))		/* J9 pass 12 */
		brcms_ac_coh_unslot(ac, i);
	ac->rx_skb[i] = NULL;
	return skb;
}

/*
 * The buffer of slot i leaves the ring as an skb whose data is the start of
 * the buffer, empty: the skb of ac_rx_zc = 2, or the page of the pool (J9
 * pass 15; NULL if build_skb fails, the buffer stays on the slot).
 */
static struct sk_buff *ac_rx_slot_take(struct brcms_ac *ac, unsigned int i)
{
	if (ac->rxpool.va[i])
		return brcms_ac_rxpool_take(ac, i);
	return ac_rx_zc_take(ac, i);
}

/* J9 pass 6b: a piece of an A-MSDU that becomes the skb of its subframe */
struct sk_buff *brcms_ac_rx_zc_skb(struct brcms_ac *ac, int slot)
{
	return ac_rx_slot_take(ac, slot);
}

/*
 * Every skb of the ring freed, every page of the pool given back; the
 * receive DMA is stopped (core reset)
 */
void brcms_ac_rx_zc_flush(struct brcms_ac *ac)
{
	unsigned int i;

	for (i = 0; i < AC_RX_NDESC; i++)
		if (ac->rx_skb[i])
			ac_rx_skb_drop(ac, i);
	if (ac->rxpool.pp)
		brcms_ac_rxpool_flush(ac);	/* J9 pass 15 */
}

/*
 * J9 pass 13, part A: settings of the start (after the modes of passes 10
 * to 12, which refuse the marking: their buffers are judged by a pattern or
 * a guard, and the sum checked by the stack stays the check of the path).
 */
static void ac_rx_csum_mode(struct brcms_ac *ac)
{
	enum brcms_ac_rxlenx_csum w;

	memset(&ac->csum, 0, sizeof(ac->csum));
	ac->rx_regs = ac_rx_regs;
	ac->rx_csum = min_t(uint, ac_rx_csum, AC_CSUMX_MODE_TCP46);
	/*
	 * J9 pass 14: also refused on a coherent device while a line of a
	 * receive buffer may be dirty when the core writes it (the zero of
	 * RxFrameSize kept, or fresh skbs with ac_rx_zc = 2).
	 */
	w = brcms_ac_rxlenx_csum(ac->probe.mode || ac->rxhi.on || ac->coh.on,
				 brcms_ac_dma_coherent(ac), ac->rx_nowr,
				 ac->rx_zc);
	if (ac->rx_csum && w == AC_RXLENX_CSUM_PROBE) {
		ac_warn(ac, "J9-39-S: ac_rx_csum=%u refused for this start: a probe of passes 10 to 12 runs (ac_dma_probe mode %u, ac_rx_hi %u, coherent path %u); the stack checks every sum\n",
			ac->rx_csum, ac->probe.mode, ac->rxhi.on, ac->coh.on);
		ac->rx_csum = 0;
	} else if (ac->rx_csum && w != AC_RXLENX_CSUM_OK) {
		ac_warn(ac, "J9-39-S: ac_rx_csum=%u refused for this start: %s; the stack checks every sum\n",
			ac->rx_csum, brcms_ac_rxlenx_csum_name[w]);
		ac->rx_csum = 0;
	}
	if (ac->rx_csum || ac->rx_regs)
		ac_info(ac, "J9-39: checksum marking %s; receive ring status read %s\n",
			ac->rx_csum == AC_CSUMX_MODE_TCP46 ? "of TCP over IPv4 and IPv6 decrypted by the core" :
			ac->rx_csum ? "of TCP over IPv4 decrypted by the core" : "off",
			ac->rx_regs ? "again only when the last value is used up (ac_rx_regs)" :
			"at each lot");
}

/*
 * J9 pass 13, part A: skb, the 802.11 frame of the ordinary path with its
 * receive status, is marked CHECKSUM_UNNECESSARY if the judge accepts it.
 * The flags come from the status: FCS error, decrypted by the core with a
 * key of ours and the MIC good (brcms_ac_key_rx, clean-room spec 24 §3.6).
 */
static void ac_rx_csum_mark(struct brcms_ac *ac, struct sk_buff *skb)
{
	const struct ieee80211_rx_status *rx = IEEE80211_SKB_RXCB(skb);
	enum brcms_ac_csumx_why w;
	unsigned int fl = 0;
	bool v6;

	if (rx->flag & RX_FLAG_FAILED_FCS_CRC)
		fl |= AC_CSUMX_F_FCSBAD;
	if (rx->flag & RX_FLAG_DECRYPTED)
		fl |= AC_CSUMX_F_DECRYPTED;
	/* J9 pass 23: the lengths of the whole frame, read in its head only */
	w = brcms_ac_csumx_judge_hd(skb->data, skb->len, skb_headlen(skb), fl,
				    ac->rx_csum, &v6);
	ac->csum.why[w]++;
	if (w != AC_CSUMX_MARK)
		return;
	skb->ip_summed = CHECKSUM_UNNECESSARY;	/* csum_level 0: TCP alone */
	if (v6)
		ac->csum.v6++;
	if (!ac->csum.logged) {
		ac->csum.logged = true;
		ac_info(ac, "J9-39-S: first frame marked checksum-checked: TCP over IPv%u from %pM, %u bytes with the CCMP header and MIC\n",
			v6 ? 6 : 4, ((struct ieee80211_hdr *)skb->data)->addr2,
			skb->len);
	}
}

/* J9-39-S line: counters since the start of the radio */
void brcms_ac_rx_csum_stats(struct brcms_ac *ac)
{
	char s[640];
	u32 judged = 0;
	int k, i;

	for (i = 0; i < AC_CSUMX_N; i++)
		judged += ac->csum.why[i];
	k = scnprintf(s, sizeof(s),
		      "J9-39-S: ac_rx_csum %u: %u frames to mac80211, %u judged (the others: A-MSDUs, rebuilt or split), %u marked (%u IPv6); not marked:",
		      ac->rx_csum, ac->csum.handed, judged,
		      ac->csum.why[AC_CSUMX_MARK], ac->csum.v6);
	for (i = 1; i < AC_CSUMX_N; i++)
		k += scnprintf(s + k, sizeof(s) - k, "%s %s %u",
			       i > 1 ? "," : "", brcms_ac_csumx_name[i],
			       ac->csum.why[i]);
	ac_info(ac, "%s\n", s);
}

/*
 * Modes of pass 5, read at the start of the radio under mac80211 (before
 * the core init that fills the ring) and dropped at its stop (after the core
 * reset that stops the DMA); the listening windows of J4 keep the copy.
 */
void brcms_ac_rx_mode(struct brcms_ac *ac, bool start)
{
	if (start) {
		ac->rx_zc = min_t(uint, ac_rx_zc, 4);	/* J9 pass 23: 4 */
		ac->rx_lean = ac_rx_lean;
		memset(&ac->rxp, 0, sizeof(ac->rxp));
		ac->rxp.t0 = ktime_get_ns();
		brcms_ac_amsdu_mode(ac, true);	/* J9 pass 6 */
		brcms_ac_rxst_mode(ac, true);	/* J9 pass 24 */
		brcms_ac_rxhi_mode(ac, true);	/* J9 pass 11, part B */
		if (ac->rxhi.on && ac->rx_zc >= 2)
			ac->rx_zc = 0;	/* the ring is the one of ac_rx_hi */
		brcms_ac_coh_mode(ac, true);	/* J9 pass 12: may set rx_zc 2 */
		brcms_ac_probe_mode(ac, true);	/* J9 pass 10 */
		brcms_ac_txprobe_mode(ac, true);	/* J9 pass 11, part A */
		ac_rx_nowr_mode(ac);		/* J9 pass 14 */
		brcms_ac_rxpool_mode(ac, true);	/* J9 pass 15: may set rx_zc 0 */
		ac_rx_csum_mode(ac);		/* J9 pass 13 */
		return;
	}
	if (ac->rx_csum)
		brcms_ac_rx_csum_stats(ac);	/* J9 pass 13: last J9-39-S */
	ac->rx_csum = 0;
	ac->rx_regs = false;
	brcms_ac_amsdu_mode(ac, false);
	brcms_ac_rxst_mode(ac, false);	/* J9 pass 24 */
	brcms_ac_probe_mode(ac, false);	/* J9 pass 10: J9-39-P lines */
	brcms_ac_txprobe_mode(ac, false);	/* J9 pass 11: J9-39-T lines */
	brcms_ac_rxhi_mode(ac, false);	/* J9 pass 11: J9-39-H lines */
	brcms_ac_rx_zc_flush(ac);
	brcms_ac_rxpool_mode(ac, false);	/* J9 pass 15: J9-39-Z, pool gone */
	brcms_ac_coh_mode(ac, false);	/* J9 pass 12: J9-39-C lines */
	ac->rx_zc = 0;
	ac->rx_lean = false;
}

/* Fill of one descriptor and its buffer (§3.2 step 4) */
static bool ac_rx_post(struct brcms_ac *ac, unsigned int i)
{
	struct brcms_ac_dd *d = &ac->rxd[i];
	dma_addr_t pa;

	/* J9 pass 11: a page of high memory, else the coherent buffer below */
	if (unlikely(ac->rxhi.on || ac->rxhi.held)) {
		pa = brcms_ac_rxhi_post(ac, i);
		if (pa)
			goto desc;
	}
	/*
	 * J9 pass 10: a probe page on a probe slot, else the ordinary buffer
	 * (an skb left on the slot by ac_rx_zc = 2 is freed).
	 */
	if (unlikely(ac->probe.mode || ac->probe.book.held)) {
		pa = brcms_ac_probe_post(ac, i);
		if (pa) {
			if (ac->rx_skb[i])
				ac_rx_skb_drop(ac, i);
			goto desc;
		}
	}
	if (ac->rx_zc == 2) {
		pa = ac_rx_zc_buf(ac, i);
		if (!pa)
			return false;
	} else if (ac->rx_zc >= 3) {
		/* J9 pass 15 (and 23): a page of the pool, else the ring */
		if (unlikely(ac->rx_skb[i]))
			ac_rx_skb_drop(ac, i);
		pa = brcms_ac_rxpool_post(ac, i);
		if (!pa) {
			/* never written (rx_nowr): its header is the last */
			memcpy(ac->rx_last[i], ac_rxbuf(ac, i), AC_RXLENX_CMP);
			ac->rxpool.ring++;
			pa = ac->rxbuf_pa + i * AC_RX_BUFSZ;
		}
	} else {
		/* J9 pass 12: an skb left by the closed coherent path */
		if (unlikely(ac->rx_skb[i]))
			ac_rx_skb_drop(ac, i);
		ac_rx_ring_arm(ac, i);		/* J9 pass 14 */
		pa = ac->rxbuf_pa + i * AC_RX_BUFSZ;
	}
desc:
	d->addrlow = cpu_to_le32(lower_32_bits(pa));
	d->addrhigh = cpu_to_le32(AC_DMA_PCIE_H32);
	d->ctrl2 = cpu_to_le32(AC_RX_BUFSZ & AC_DD_BC_MASK);
	d->ctrl1 = cpu_to_le32(i == ac->rx_n - 1 ? AC_DD_EOT : 0);
	return true;
}

/*
 * Post every free descriptor but one, then move the pointer. With
 * ac_rx_zc = 2, an allocation that fails stops the fill: the slot is tried
 * again after the next drain.
 */
static void ac_rx_fill(struct brcms_ac *ac)
{
	unsigned int n = 0;

	while ((ac->rxout + 1) % ac->rx_n != ac->rxin) {
		if (!ac_rx_post(ac, ac->rxout))
			break;
		ac->rxout = (ac->rxout + 1) % ac->rx_n;
		n++;
	}
	if (n) {
		wmb();
		bcma_write32(ac->core, AC_D11_RX0_PTR,
			     lower_32_bits(ac->rxd_pa) +
			     ac->rxout * sizeof(struct brcms_ac_dd));
	}
}

/*
 * Start of the receive engine at the end of the core init (§3.2): ring
 * address, control with the 40-byte offset, then the buffers.
 */
void brcms_ac_rx_dma_init(struct brcms_ac *ac)
{
	u32 ctl;

	if (!ac->rxd)
		return;
	brcms_ac_rx_zc_flush(ac);	/* J9 pass 5: skbs of the last session */
	brcms_ac_probe_flush(ac);	/* J9 pass 10: probe pages, likewise */
	brcms_ac_rxhi_flush(ac);	/* J9 pass 11: pages of high memory */
	brcms_ac_amsdu_reset(ac);	/* J9 pass 6: an open A-MSDU is gone */
	brcms_ac_rxst_ring_reset(ac);	/* J9 pass 24: and the open PPDU */
	ac_rx_ring_start(ac);		/* J9 pass 14: coherent device */
	memset(ac->rxd, 0, ac->rx_n * sizeof(struct brcms_ac_dd));	/* 1 */
	memset(ac->rx_dat_ok, 0, sizeof(ac->rx_dat_ok));	/* J9 pass 21 */
	ac->rxin = ac->rxout = 0;
	bcma_write32(ac->core, AC_D11_RX0_ADDRLOW, lower_32_bits(ac->rxd_pa));	/* 2 */
	bcma_write32(ac->core, AC_D11_RX0_ADDRHIGH, AC_DMA_PCIE_H32);

	ctl = bcma_read32(ac->core, AC_D11_RX0_CONTROL);		/* 3 */
	ac_info(ac, "J4-11-A2: RX control before the start %08x: burst %u, prefetch %u, prefetch threshold %u\n",
		ctl, (ctl >> AC_RC_BURST_SHIFT) & 7,
		(ctl >> AC_RC_PF_SHIFT) & 7, (ctl >> AC_RC_PFTH_SHIFT) & 3);
	ctl = (ctl & AC_RC_AE) | AC_RC_RE | AC_RC_PD |
	      AC_RX_HWOFF << AC_RC_RO_SHIFT;
	if (ac_rx_burst)
		ctl |= 4 << AC_RC_BURST_SHIFT | 2 << AC_RC_PF_SHIFT |
		       0 << AC_RC_PFTH_SHIFT;
	ac->rx_ctl = ctl;
	bcma_write32(ac->core, AC_D11_RX0_CONTROL, ctl);

	ac_rx_fill(ac);							/* 4 */

	ctl = bcma_read32(ac->core, AC_D11_RX0_CONTROL);
	ac_info(ac, "J4-11-A1: RX control wrote %08x, reads %08x (enable %u, offset %u): %s\n",
		ac->rx_ctl, ctl, ctl & AC_RC_RE, (ctl >> 1) & 0x7f,
		((ctl & 1) && ((ctl >> 1) & 0x7f) == AC_RX_HWOFF) ? "ok" : "DIFFER");
}

void brcms_ac_rx_dma_stop(struct brcms_ac *ac)
{
	unsigned int t = 0;

	bcma_write32(ac->core, AC_D11_RX0_CONTROL, 0);
	while ((bcma_read32(ac->core, AC_D11_RX0_STATUS0) & AC_RS0_RS_MASK) &&
	       t < 10000) {
		udelay(10);
		t += 10;
	}
	if (bcma_read32(ac->core, AC_D11_RX0_STATUS0) & AC_RS0_RS_MASK)
		ac_warn(ac, "J4: RX DMA not idle after 10 ms (status0 %08x)\n",
			bcma_read32(ac->core, AC_D11_RX0_STATUS0));
}

/* Interrupt coalescing at the core init (§3.5) */
void brcms_ac_rx_lazy(struct brcms_ac *ac)
{
	ac->rx_lazy = ac_rx_lazy_apple ? 0x200000c8 : 0x01000000;
	bcma_write32(ac->core, AC_D11_INTRCVLAZY0, ac->rx_lazy);
}

/* ---------------------------------------------------------------------- */
/* Frame decoding (§3.6 to §3.8)                                          */
/* ---------------------------------------------------------------------- */

/* Rate in 500 kb/s units from the RATE field of an OFDM SIGNAL (§3.7) */
static const u8 ac_ofdm_rate[8] = {
	/* index = RATE & 7, RATE = 0x8..0xF: 48, 24, 12, 6, 54, 36, 18, 9 */
	96, 48, 24, 12, 108, 72, 36, 18,
};

static void ac_rate_str(const u8 *hdr, const u8 *plcp, char *s, size_t n)
{
	u16 prs0 = get_unaligned_le16(hdr + RXH_PRS0);
	unsigned int r;

	switch (prs0 & PRXS0_FT_MASK) {
	case 0:
		r = plcp[0] / 5;
		snprintf(s, n, "CCK %u.%u Mb/s%s", r / 2, (r & 1) * 5,
			 (prs0 & PRXS0_SHORTH) ? " short" : "");
		break;
	case 1:
		r = ac_ofdm_rate[plcp[0] & 7];
		snprintf(s, n, "OFDM %u Mb/s (RATE %x)", r / 2, plcp[0] & 0xf);
		break;
	case 2:
		snprintf(s, n, "HT MCS %u%s%s", plcp[0] & 0x7f,
			 (plcp[0] & 0x80) ? " 40" : "",
			 (plcp[3] & 0x80) ? " SGI" : "");
		break;
	default:
		snprintf(s, n, "VHT MCS %u, %u ss, bw %u%s", plcp[3] >> 4,
			 (((plcp[1] >> 2) & 7) + 1) >> ((plcp[0] >> 3) & 1),
			 20 << (plcp[0] & 3), (plcp[3] & 1) ? " SGI" : "");
	}
}

/* TSF of a frame from RxTSFTime and the TSF read after the drain (§3.8) */
static u64 ac_rx_tsf(struct brcms_ac *ac, const u8 *hdr)
{
	u16 rx = get_unaligned_le16(hdr + RXH_TSF);
	u32 lo = (ac->tsf_l & 0xffff0000) | rx, hi = ac->tsf_h;

	if ((ac->tsf_l & 0xffff) < rx)
		lo -= 0x10000;
	if (ac->tsf_l < lo)
		hi--;
	return (u64)hi << 32 | lo;
}

static struct brcms_ac_bss *ac_bss_find(struct brcms_ac *ac, const u8 *addr,
					bool *fresh)
{
	unsigned int i;

	*fresh = false;
	for (i = 0; i < ac->nbss; i++)
		if (ether_addr_equal(ac->bss[i].addr, addr))
			return &ac->bss[i];
	if (ac->nbss == AC_RX_NBSS)
		return NULL;
	memset(&ac->bss[ac->nbss], 0, sizeof(ac->bss[0]));
	ether_addr_copy(ac->bss[ac->nbss].addr, addr);
	*fresh = true;
	return &ac->bss[ac->nbss++];
}

/* Beacon body: SSID (element 0) and DS parameter set (element 3) */
static void ac_beacon_ies(struct brcms_ac_bss *b, const u8 *ie, int len)
{
	while (len >= 2 && ie[1] + 2 <= len) {
		if (ie[0] == 0 && ie[1] <= 32) {
			int k;

			/* never printed as received (threat M3): ASCII only */
			for (k = 0; k < ie[1]; k++)
				b->ssid[k] = (ie[2 + k] < 0x80 &&
					      isprint(ie[2 + k])) ? ie[2 + k] : '?';
			b->ssid[ie[1]] = 0;
			b->ssid_len = ie[1];
		} else if (ie[0] == 3 && ie[1] == 1) {
			b->ds_chan = ie[2];
		}
		len -= ie[1] + 2;
		ie += ie[1] + 2;
	}
}

/* One frame; len = RxFrameSize, header at buf (§3.6 steps 4 to 6) */
static void ac_rx_frame(struct brcms_ac *ac, u8 *buf, unsigned int len)
{
	u16 prs0 = get_unaligned_le16(buf + RXH_PRS0);
	u16 rs1 = get_unaligned_le16(buf + RXH_RS1);
	u16 rs2 = get_unaligned_le16(buf + RXH_RS2);
	u16 chan = get_unaligned_le16(buf + RXH_CHAN);
	unsigned int pad;
	const u8 *plcp, *fr;
	struct brcms_ac_bss *b;
	char rate[48];
	s8 rssi, pwr[3];
	u32 fcs, crc;
	int flen;
	bool fresh, bcn, dump, stale;
	u64 tsf;

	ac->rxs.frames++;
	ac->rxs.ft[prs0 & PRXS0_FT_MASK]++;
	dump = ac->rxs.frames <= ac_rx_dump;

	if (dump || !ac->rx_hdr_logged) {				/* A8 */
		ac_info(ac, "J4-11-A8: frame %u, header: %*ph\n", ac->rxs.frames,
			AC_RX_HWOFF, buf);
		ac->rx_hdr_logged = true;
	}

	pad = (rs1 & RXS_PBPRES) ? 2 : 0;				/* 4 */
	if (len < pad) {
		ac->rxs.short_fr++;
		return;
	}
	if (prs0 & PRXS0_BAD) {						/* 5 */
		ac->rxs.plcp_bad++;
		return;
	}
	if (rs1 & RXS_FCSERR)
		ac->rxs.fcs_bad++;
	if (rs2 & RXS_AMSDU) {
		ac->rxs.amsdu++;
		return;
	}
	if (len - pad < AC_PLCP_LEN + 10) {	/* 8 bytes after the PLCP, FCS */
		ac->rxs.short_fr++;
		return;
	}
	plcp = buf + AC_RX_HWOFF + pad;
	fr = plcp + AC_PLCP_LEN;					/* 6 */
	flen = len - pad - AC_PLCP_LEN - 4;
	fcs = get_unaligned_le32(fr + flen);
	crc = ~crc32_le(~0, fr, flen);
	if (crc != fcs && !(rs1 & RXS_FCSERR))
		ac->rxs.fcs_sw_bad++;
	if (!(rs2 & RXS_PHYRXST_VALID))
		ac->rxs.rssi_absent++;

	/* A10: channel and band of RxChan */
	stale = (chan & 0xff) != AC_CS_CHAN(ac->chanspec) ||
		!!(chan & AC_CS_BAND_MASK) != !ac->band_2g;
	if (stale)
		ac->rxs.chan_bad++;

	/* A13: rebuilt TSF below the TSF read, by less than 65536 us */
	tsf = ac_rx_tsf(ac, buf);
	if (tsf > ((u64)ac->tsf_h << 32 | ac->tsf_l) ||
	    ((u64)ac->tsf_h << 32 | ac->tsf_l) - tsf >= 65536 ||
	    (u32)tsf < ac->last_tsf)
		ac->rxs.tsf_bad++;
	ac->last_tsf = (u32)tsf;

	rssi = brcms_ac_rssi(ac, buf, pwr);
	bcn = flen >= 24 + 12 && fr[0] == 0x80 && fr[1] == 0x00;

	if (dump) {
		ac_rate_str(buf, plcp, rate, sizeof(rate));
		ac_info(ac, "J4-11-A9: frame %u: RxFrameSize %u = PLCP 6 + 802.11 %d + FCS 4%s; fc %02x%02x at offset %u; FCS %08x %s; RxStatus1 %04x RxStatus2 %04x; RxChan %04x; %s; RSSI %d (%d %d %d); TSF %llu\n",
			ac->rxs.frames, len, flen, pad ? " + pad 2" : "",
			fr[0], fr[1], (unsigned int)(fr - buf), fcs,
			crc == fcs ? "ok" : "BAD", rs1, rs2, chan, rate, rssi,
			pwr[0], pwr[1], pwr[2], tsf);
	}
	/*
	 * Frames received on the previous channel are still in the ring after
	 * a tune (clean-room spec 15b §3.7): told apart by RxChan, not counted below.
	 */
	if (rs1 & RXS_FCSERR || crc != fcs || stale)
		return;

	/* J5: answers to our frames, addressed to our MAC address */
	if (flen >= 10 && ether_addr_equal(fr + 4, ac->cal.macaddr)) {
		if (fr[0] == 0xd4) {
			ac->rxs.ack_to_us++;
		} else if (fr[0] == 0x50 && flen >= 24) {
			if (++ac->rxs.prresp <= 3)
				ac_info(ac, "J5-15-A9: probe response from %pM to us, seq %u, RSSI %d dBm\n",
					fr + 10, get_unaligned_le16(fr + 22) >> 4,
					rssi);
		}
	}

	if (!bcn)
		return;
	ac->rxs.beacons++;
	b = ac_bss_find(ac, fr + 16, &fresh);
	if (!b)
		return;
	b->n++;
	b->rssi = rssi;
	memcpy(b->rxpwr, pwr, sizeof(pwr));
	if (fresh) {
		ac_beacon_ies(b, fr + 24 + 12, flen - 24 - 12);
		ac_rate_str(buf, plcp, rate, sizeof(rate));
		ac_info(ac, "J4: beacon %pM \"%s\" DS channel %u: %s, RxChan %04x, RxStatus1 %04x RxStatus2 %04x, PhyRxStatus0 %04x 5 %04x, RSSI %d dBm (%d %d %d)\n",
			b->addr, b->ssid, b->ds_chan, rate, chan, rs1, rs2,
			prs0, get_unaligned_le16(buf + RXH_PRS5), rssi,
			pwr[0], pwr[1], pwr[2]);
	}
}

/* ---------------------------------------------------------------------- */
/* Frames handed to mac80211 (clean-room spec 11 §3.6 to §3.8; clean-room spec 18 §3.6)          */
/* ---------------------------------------------------------------------- */

static int ac_rx_legacy_idx(struct brcms_ac *ac, unsigned int r500)
{
	int i;

	for (i = 0; i < ac->band.n_bitrates; i++)
		if (ac->band.bitrates[i].bitrate == r500 * 5)
			return i;
	return -1;
}

/* DS channel element of a beacon or probe response, 0 if absent */
static u8 ac_ds_chan(const u8 *fr, int flen)
{
	int i = 24 + 12;

	while (i + 2 <= flen && i + 2 + fr[i + 1] <= flen) {
		if (fr[i] == WLAN_EID_DS_PARAMS && fr[i + 1] >= 1)
			return fr[i + 2];
		i += 2 + fr[i + 1];
	}
	return 0;
}

/*
 * Primary 20 MHz channel a frame was received on (clean-room spec 25 §2.8): on a wide
 * channel, a management frame of 20 MHz is placed by bits 15:12 of
 * PhyRxStatus_0 (one bit per sub-band; in 40 MHz, value 2 = upper for
 * OFDM, value 1 = upper for CCK); any other frame is on our primary.
 * Width and sub-band are counted for the J7-25 line; the first frames of a
 * wide channel give an L12/L13 line.
 */
static u8 ac_rx_chan(struct brcms_ac *ac, u16 chan, u16 prs0, const u8 *fr,
		     int flen, enum rate_info_bw bw)
{
	u8 c = chan & 0xff, sbv = prs0 >> 12, p;
	bool mgmt = ieee80211_is_mgmt(((struct ieee80211_hdr *)fr)->frame_control);
	int k;

	if (!ac->rx_lean) {		/* J9 pass 5: diagnostics only */
		k = sbv == 0 ? 0 : sbv == 1 ? 1 : sbv == 2 ? 2 : sbv == 4 ? 3 :
		    sbv == 8 ? 4 : 5;
		ac->ws.sb[k]++;
		ac->ws.bw[bw == RATE_INFO_BW_80 ? 2 :
			  bw == RATE_INFO_BW_40 ? 1 : 0]++;
		if ((chan & 0x3f00) != (ac->chanspec & 0x3f00))
			ac->ws.cs_other++;
	}

	switch (chan & AC_CS_BW_MASK) {
	case AC_CS_BW_40:
		if (!mgmt || bw != RATE_INFO_BW_20)
			p = brcms_ac_cs_primary(ac->chanspec);
		else if (prs0 & PRXS0_FT_MASK)
			p = sbv == 2 ? c + 2 : c - 2;
		else
			p = sbv == 1 ? c + 2 : c - 2;	/* CCK: inverse rule */
		break;
	case AC_CS_BW_80:
		p = !mgmt || bw != RATE_INFO_BW_20 ?
		    brcms_ac_cs_primary(ac->chanspec) :
		    sbv == 2 ? c - 2 : sbv == 4 ? c + 2 : sbv == 8 ? c + 6 : c - 6;
		break;
	default:
		return c;
	}

	if (ac->ws.logged < 12 && mgmt && flen >= 24 + 12 &&
	    (ieee80211_is_beacon(((struct ieee80211_hdr *)fr)->frame_control) ||
	     ieee80211_is_probe_resp(((struct ieee80211_hdr *)fr)->frame_control))) {
		ac->ws.logged++;
		ac_info(ac, "J7-25-L12/L13: %s from %pM: RxChan %04x (bits 13:11 %u, 10:8 %u; tune %04x), PhyRxStatus_0 %04x (type %u, bits 15:12 = %u) -> primary %u, DS element %u%s\n",
			ieee80211_is_beacon(((struct ieee80211_hdr *)fr)->frame_control) ?
			"beacon" : "probe response", fr + 16, chan,
			(chan >> 11) & 7, AC_CS_SB(chan), ac->chanspec, prs0,
			prs0 & PRXS0_FT_MASK, sbv, p, ac_ds_chan(fr, flen),
			ac_ds_chan(fr, flen) && ac_ds_chan(fr, flen) != p ?
			" DIFFER" : "");
	}
	return p;
}

/*
 * One frame of the ring, once the radio is started: rate, channel, TSF and
 * RSSI into the receive status, the 802.11 frame without its FCS into a
 * fresh skb. Frames of another channel (still in the ring after a tune,
 * clean-room spec 15b §3.7) are dropped by RxChan; bad FCS only with FIF_FCSFAIL.
 * slot >= 0 (ac_rx_zc = 2): buf is the skb of that slot, synchronised for
 * the RxFrameSize + 40 bytes; it goes up as is, or stays in the ring when
 * the frame is dropped before an skb is needed.
 */
static void ac_rx_deliver(struct brcms_ac *ac, u8 *buf, unsigned int len,
			  int slot)
{
	u16 prs0 = get_unaligned_le16(buf + RXH_PRS0);
	u16 rs1 = get_unaligned_le16(buf + RXH_RS1);
	u16 rs2 = get_unaligned_le16(buf + RXH_RS2);
	u16 chan = get_unaligned_le16(buf + RXH_CHAN);
	unsigned int pad = (rs1 & RXS_PBPRES) ? 2 : 0;
	unsigned int route = AC_COHX_UP;
	struct sk_buff *skb = NULL;
	u8 *plcp, *fr;
	int flen;

	/*
	 * J9 pass 15: a page of the pool; short frames and the monitor mode
	 * are copied, the page stays on the slot (posted again unwritten).
	 */
	if (slot >= 0 && ac->rxpool.va[slot]) {
		flen = (int)len - (int)pad - AC_PLCP_LEN - 4;
		switch (brcms_ac_rxlenx_pool_route(flen, rs2 & RXS_AMSDU,
						   ac->monitor)) {
		case AC_RXLENX_ROUTE_SHORT:
			ac->rxpool.kept_short++;
			slot = -1;
			break;
		case AC_RXLENX_ROUTE_MONITOR:
			ac->rxpool.kept_mon++;
			slot = -1;
			break;
		default:
			break;
		}
	}
	/*
	 * J9 pass 12: a slot of the coherent path; short frames, A-MSDU
	 * pieces and the monitor mode are copied, the skb stays in the ring.
	 */
	if (slot >= 0 && unlikely(ac->coh.slot[slot])) {
		flen = (int)len - (int)pad - AC_PLCP_LEN - 4;
		route = brcms_ac_cohx_route(max(flen, 0), rs2 & RXS_AMSDU,
					    ac->monitor);
		if (route != AC_COHX_UP)
			slot = -1;
		if (route == AC_COHX_AMSDU && ac->amsdu)
			ac->coh.route[route]++;
	}
	/*
	 * J9 pass 6 (clean-room spec 38 §3.2 step 6, §3.3): with ac_amsdu_rx, a marked
	 * buffer goes to the assembly, whatever its length (a middle piece
	 * has no PLCP); its buffer stays in the ring, or becomes the skb of
	 * its subframe (stage 4, ac_rx_zc = 2). Any other buffer ends an open
	 * A-MSDU (point 6).
	 */
	/* J9 pass 24 (ac_rx_perstat): every buffer counted first, bad FCS too */
	if (unlikely(READ_ONCE(ac->rxst_on)))
		brcms_ac_rxst_buf(ac, buf, len);
	if (ac->amsdu) {
		if (rs2 & RXS_AMSDU) {
			brcms_ac_amsdu_piece(ac, buf, len, slot);
			return;
		}
		brcms_ac_amsdu_other(ac, buf, len);
	}
	if (len < pad + AC_PLCP_LEN + 10 + 4) {
		ac->st.rx_drop++;
		return;
	}
	if (prs0 & PRXS0_BAD) {
		ac->st.rx_plcp++;
		return;
	}
	if (rs2 & RXS_AMSDU) {
		ac->st.rx_amsdu++;
		return;
	}
	if ((chan & 0xff) != AC_CS_CHAN(ac->chanspec) ||
	    !!(chan & AC_CS_BAND_MASK) != !ac->band_2g) {
		ac->st.rx_stale++;
		return;
	}
	if ((rs1 & RXS_FCSERR) && !(ac->fif & FIF_FCSFAIL)) {
		ac->st.rx_fcs++;
		return;
	}
	plcp = buf + AC_RX_HWOFF + pad;
	fr = plcp + AC_PLCP_LEN;
	flen = len - pad - AC_PLCP_LEN - 4;

	if (slot >= 0 && ac->rxpool.frag && ac->rxpool.va[slot]) {
		/*
		 * J9 pass 23: headers into a head, the rest of the frame left
		 * in the page as a fragment; NULL (not an IP data frame, no
		 * head): copied below, the page left on the slot, unwritten.
		 */
		skb = brcms_ac_rxpool_frag(ac, slot, NULL, 0, fr, flen);
	} else if (slot >= 0) {	/* J9 pass 5: the DMA buffer goes up */
		if (unlikely(ac->coh.slot[slot]))	/* J9 pass 12 */
			ac->coh.route[AC_COHX_UP]++;
		/* J9 pass 15: NULL (pool, build_skb failed): copied below */
		skb = ac_rx_slot_take(ac, slot);
		if (skb) {
			skb_put(skb, AC_RX_HWOFF + len);
			skb_pull(skb, fr - buf);
			skb_trim(skb, flen);
		}
	}
	if (!skb) {
		/*
		 * ac_rx_zc = 1: same offset modulo 4 as in the DMA buffer
		 * (46 or 48, clean-room spec 11 §3.2), where the microcode put the 2-byte
		 * pad of RXS_PBPRES; the copy of before puts the 802.11 header
		 * at 0 modulo 4.
		 */
		unsigned int al = ac->rx_zc == 1 ? (fr - buf) & 3 : 0;

		skb = dev_alloc_skb(flen + al);
		if (!skb) {
			ac->st.rx_drop++;
			return;
		}
		skb_reserve(skb, al);
		skb_put_data(skb, fr, flen);
		if (unlikely(route != AC_COHX_UP))	/* J9 pass 12 */
			ac->coh.route[route]++;
	}
	if (!ac->rx_csum) {
		brcms_ac_rx_up(ac, buf, plcp, skb, false);
		return;
	}
	/* J9 pass 13: brcms_ac_rx_up, with the judge between its halves */
	if (brcms_ac_rx_stat(ac, buf, plcp, skb, false) != AC_RXUP_OK) {
		dev_kfree_skb(skb);
		return;
	}
	ac_rx_csum_mark(ac, skb);
	brcms_ac_rx_hand(ac, skb);
}

/*
 * Receive status of skb (the 802.11 frame without its FCS) from the receive
 * header hdr and the PLCP plcp (clean-room spec 11 §3.6 to §3.8), then mac80211. For a
 * rebuilt A-MSDU (J9 pass 6, clean-room spec 38 §3.4, §3.12 point 3): hdr is the one
 * of the last piece, plcp the one of the first; protected and not decrypted
 * by the core (§3.5 step 1): dropped. skb is consumed in every case.
 */
int brcms_ac_rx_up(struct brcms_ac *ac, u8 *hdr, const u8 *plcp,
		   struct sk_buff *skb, bool amsdu)
{
	int r = brcms_ac_rx_stat(ac, hdr, plcp, skb, amsdu);

	if (r != AC_RXUP_OK) {
		dev_kfree_skb(skb);
		return r;
	}
	brcms_ac_rx_hand(ac, skb);
	return AC_RXUP_OK;
}

/*
 * First half of brcms_ac_rx_up (J9 pass 6b): the receive status of skb,
 * which is not freed. For the subframes of a split A-MSDU it is worked out
 * once, on the first, then copied (ac_amsdu.c).
 */
int brcms_ac_rx_stat(struct brcms_ac *ac, u8 *hdr, const u8 *plcp,
		     struct sk_buff *skb, bool amsdu)
{
	u8 *buf = hdr;
	u16 prs0 = get_unaligned_le16(buf + RXH_PRS0);
	u16 rs1 = get_unaligned_le16(buf + RXH_RS1);
	u16 rs2 = get_unaligned_le16(buf + RXH_RS2);
	u16 chan = get_unaligned_le16(buf + RXH_CHAN);
	enum nl80211_band band = ac->band.band;
	struct ieee80211_rx_status *rx;
	const u8 *fr = skb->data;
	int flen = skb->len, idx, c;
	unsigned int nss;
	u8 p[AC_PLCP_LEN];
	s8 pwr[AC_NCHAIN];
	bool null_plcp, drop;

	memcpy(p, plcp, AC_PLCP_LEN);
	rx = IEEE80211_SKB_RXCB(skb);
	memset(rx, 0, sizeof(*rx));
	rx->band = band;
	rx->mactime = ac_rx_tsf(ac, buf);
	rx->flag |= RX_FLAG_MACTIME_START;
	if (rs1 & RXS_FCSERR)
		rx->flag |= RX_FLAG_FAILED_FCS_CRC;

	switch (prs0 & PRXS0_FT_MASK) {
	case 0:			/* CCK: SIGNAL in 100 kb/s units */
		idx = ac_rx_legacy_idx(ac, p[0] / 5);
		if (prs0 & PRXS0_SHORTH)
			rx->enc_flags |= RX_ENC_FLAG_SHORTPRE;
		goto legacy;
	case 1:			/* OFDM: low 3 bits of RATE */
		idx = ac_rx_legacy_idx(ac, ac_ofdm_rate[p[0] & 7]);
legacy:
		if (idx < 0) {
			ac->st.rx_drop++;
			return AC_RXUP_RATE;
		}
		rx->encoding = RX_ENC_LEGACY;
		rx->rate_idx = idx;
		break;
	case 2:			/* HT-SIG; null for the next MPDUs of an A-MPDU */
		null_plcp = !p[0] && !p[1] && !p[2];
		brcms_ac_ampdu_rx(ac, p, null_plcp, false, rx);	/* clean-room spec 20 §3.10 */
		if (null_plcp)
			memcpy(p, ac->last_ht_plcp, AC_PLCP_LEN);
		else
			memcpy(ac->last_ht_plcp, p, AC_PLCP_LEN);
		rx->encoding = RX_ENC_HT;
		rx->rate_idx = p[0] & 0x7f;
		if (p[0] & 0x80)
			rx->bw = RATE_INFO_BW_40;
		if (p[3] & 0x80)
			rx->enc_flags |= RX_ENC_FLAG_SHORT_GI;
		if (p[3] & 0x40)
			rx->enc_flags |= RX_ENC_FLAG_LDPC;
		rx->enc_flags |= ((p[3] >> 4) & 3) << RX_ENC_FLAG_STBC_SHIFT;
		if (rx->rate_idx > 76) {
			ac->st.rx_drop++;
			return AC_RXUP_RATE;
		}
		break;
	default:		/* VHT-SIG-A (clean-room spec 26 §3.4) */
		/* point 2: a null PLCP takes the rate of the last VHT frame */
		null_plcp = !p[0] && !p[1] && !p[2];
		brcms_ac_ampdu_rx(ac, p, null_plcp, true, rx);
		if (null_plcp) {
			memcpy(p, ac->last_vht_plcp, AC_PLCP_LEN);
			if (!ac->rx_lean)
				ac->ws.rx_vht_next++;
		} else {
			memcpy(ac->last_vht_plcp, p, AC_PLCP_LEN);
			/* V7: reserved bits (byte 0 bit 2, 2 bit 7, 4 bit 1) */
			if (!ac->rx_lean) {
				ac->ws.rx_vht++;
				if (!(p[0] & 0x04) || !(p[2] & 0x80) ||
				    !(p[4] & 0x02))
					ac->ws.rx_vht_rsvd++;
			}
		}
		rx->encoding = RX_ENC_VHT;
		rx->rate_idx = p[3] >> 4;
		nss = (((p[1] >> 2) & 7) + 1) >> ((p[0] >> 3) & 1);
		rx->nss = nss;
		rx->bw = (p[0] & 3) == 2 ? RATE_INFO_BW_80 :
			 (p[0] & 3) == 1 ? RATE_INFO_BW_40 : RATE_INFO_BW_20;
		if (p[3] & 1)
			rx->enc_flags |= RX_ENC_FLAG_SHORT_GI;
		if (p[3] & 0x04)
			rx->enc_flags |= RX_ENC_FLAG_LDPC;
		if (p[0] & 0x08)
			rx->enc_flags |= 1 << RX_ENC_FLAG_STBC_SHIFT;
		if (!null_plcp && ac->ws.vht_rx_logged < 6) {
			ac->ws.vht_rx_logged++;
			ac_info(ac, "J7-26-V7: VHT frame received: PLCP %6ph: MCS %u, %u ss, %u MHz, %s GI, %s%s; reserved bits %u %u %u (expected 1 1 1)\n",
				p, rx->rate_idx, nss, 20 << (p[0] & 3),
				(p[3] & 1) ? "short" : "long",
				(p[3] & 0x04) ? "LDPC" : "BCC",
				(p[0] & 0x08) ? ", STBC" : "", !!(p[0] & 0x04),
				!!(p[2] & 0x80), !!(p[4] & 0x02));
		}
		/*
		 * Point 4: an MCS above 9, more than three streams or a width
		 * above 80 MHz is not given as such to mac80211 (it warns on
		 * an invalid rate): 20 MHz, MCS 0, one stream, with a message.
		 */
		if (rx->rate_idx > 9 || !nss || nss > 3 || (p[0] & 3) == 3) {
			if (!ac->ws.rx_vht_bad++)
				ac_warn(ac, "J7-26: VHT frame with PLCP %6ph (MCS %u, %u ss, width code %u) given as MCS 0, 1 ss, 20 MHz\n",
					p, rx->rate_idx, nss, p[0] & 3);
			rx->rate_idx = 0;
			rx->nss = 1;
			rx->bw = RATE_INFO_BW_20;
		}
		break;
	}
	/* clean-room spec 25 §2.8: RxChan carries the centre; mac80211 wants the primary */
	rx->freq = ieee80211_channel_to_frequency(ac_rx_chan(ac, chan, prs0,
							     fr, flen, rx->bw),
						  band);

	if (rs2 & RXS_PHYRXST_VALID) {
		rx->signal = brcms_ac_rssi(ac, buf, pwr);
		rx->chains = ac->rxchain & (BIT(ac->nchains) - 1);
		for (c = 0; c < AC_NCHAIN; c++)
			rx->chain_signal[c] = pwr[c];
		/* J9 pass 25: RSSI of the associated peers (clean-room spec 42 §3.5) */
		if (unlikely(READ_ONCE(ac->dsn_rssi_on)) && flen >= 16)
			brcms_ac_dsn_rx(ac, fr, flen, rx->signal);
	} else {
		rx->flag |= RX_FLAG_NO_SIGNAL_VAL;
	}
	/* clean-room spec 24 §3.6: decryption by the core, bits 3 and 4 of RxStatus1 */
	brcms_ac_key_rx(ac, rs1, skb, rx, &drop);
	if (drop)
		return AC_RXUP_MIC;
	/*
	 * Clean-room spec 38 §3.5 step 1, §3.12 point 4: an A-MSDU with the protected
	 * bit goes up only once decrypted by the core with a key of ours (bit
	 * 3 for a slot this driver filled, key slot of the last piece).
	 */
	if (amsdu && ieee80211_has_protected(((struct ieee80211_hdr *)fr)->frame_control) &&
	    !(rx->flag & RX_FLAG_DECRYPTED))
		return AC_RXUP_NODEC;
	return AC_RXUP_OK;
}

/* Second half of brcms_ac_rx_up: counted, then to mac80211 (skb consumed) */
void brcms_ac_rx_hand(struct brcms_ac *ac, struct sk_buff *skb)
{
	struct ieee80211_rx_status *rx = IEEE80211_SKB_RXCB(skb);

	ac->st.rx++;
	if (ac->rx_csum)		/* J9 pass 13 */
		ac->csum.handed++;
	if (!ac->rx_lean) {		/* J9 pass 5: diagnostics only */
		/* clean-room spec 19 D8: probe requests that reach the host */
		if (ieee80211_is_probe_req(((struct ieee80211_hdr *)skb->data)->frame_control))
			ac->ap.prq_rx++;
		/* J9 pass 4: S5, F9 (pass 23: the head only is read) */
		brcms_ac_bf_rx(ac, skb->data, skb_headlen(skb), rx);
	}
	ac->rxp.frames++;
	/*
	 * J9 pass 5: the thread drains only while the NAPI is not enabled,
	 * the poll only while it is; napi_on tells the two apart.
	 */
	/* J9 pass 28: ac_rx_sta, ac_rx_fast (ac_rxf.c) */
	if (unlikely(brcms_ac_rxf_wanted(ac))) {
		u64 t = READ_ONCE(ac_rx_prof) >= 2 ? ktime_get_ns() : 0;

		brcms_ac_rxf_hand(ac, skb);
		if (t)
			ac->rxp.mac_ns += ktime_get_ns() - t;
	} else if (READ_ONCE(ac_rx_prof) >= 2) {
		u64 t = ktime_get_ns();

		if (ac->napi_on)
			ieee80211_rx_napi(ac->hw, NULL, skb, &ac->napi);
		else
			ieee80211_rx_ni(ac->hw, skb);
		ac->rxp.mac_ns += ktime_get_ns() - t;
	} else if (ac->napi_on) {	/* from the NAPI poll: GRO */
		ieee80211_rx_napi(ac->hw, NULL, skb, &ac->napi);
	} else {
		ieee80211_rx_ni(ac->hw, skb);
	}
}

void brcms_ac_rx_deliver(struct brcms_ac *ac, u8 *buf, unsigned int len)
{
	ac_rx_deliver(ac, buf, len, -1);
}

/* Index of the descriptor the hardware works on (as _dma_getnextrxp) */
static unsigned int ac_rx_curr(struct brcms_ac *ac)
{
	u32 cd = bcma_read32(ac->core, AC_D11_RX0_STATUS0) & AC_RS0_CD_MASK;
	unsigned int c, a;

	ac->rxp.rd_curr++;		/* J9 pass 13 */
	c = ((cd - (lower_32_bits(ac->rxd_pa) & AC_RS0_CD_MASK)) &
	     AC_RS0_CD_MASK) / sizeof(struct brcms_ac_dd);
	/*
	 * J9 pass 29 (M3): an index at or past the ring is no place of the
	 * ring. Given as rxin, so that nothing is taken this round (ac_rx_take
	 * would otherwise run up to rxout, through buffers the core may still
	 * write); counted, logged once per load.
	 */
	if (unlikely(c >= ac->rx_n)) {
		ac->rxs.curr_bad++;
		if (!ac->rx_curr_bad_logged) {
			ac->rx_curr_bad_logged = true;
			ac_warn(ac, "J9-P29: RX0_STATUS0 current descriptor %04x gives index %u, ring of %u (base %08x): nothing taken this round\n",
				cd, c, ac->rx_n, lower_32_bits(ac->rxd_pa));
		}
		return ac->rxin;
	}
	if (likely(!ac->rxr.on))
		return c;
	/*
	 * J9 pass 21: buffers posted ahead of the core, from the one it works
	 * on to the first not posted (a read past the ring counts as 0)
	 */
	a = c < ac->rx_n ? (ac->rxout + ac->rx_n - c) % ac->rx_n : 0;
	ac->rxr.reads++;
	ac->rxr.last = a;
	if (a < ac->rxr.min)
		ac->rxr.min = a;
	if (a < ac->rxr.min_all)
		ac->rxr.min_all = a;
	if (!a) {
		ac->rxr.empty++;
		ac->rxr.empty_all++;
	}
	if (a < 8) {
		ac->rxr.low++;
		ac->rxr.low_all++;
		if (!ac->rxr.below) {
			ac->rxr.low_eps++;
			ac->rxr.eps_all++;
		}
	}
	ac->rxr.below = a < 8;
	return c;
}

/*
 * J9 pass 14: length of the frame in slot i of the coherent ring, the CPU
 * having written nothing there (ac_rx_nowrite on a coherent device). The
 * core's write is seen when RxFrameSize is not zero and the header differs
 * from that of the last frame of the slot; waited for as the zero of clean-room spec
 * 11 §3.6 step 3 (1 us steps, 200 at most). Still equal: a write of the
 * core lost; 0 returned, *stale set, the header kept as it is.
 */
static unsigned int ac_rx_len_nowr(struct brcms_ac *ac, unsigned int i,
				   const u8 *buf, unsigned int *pt, bool *stale)
{
	enum brcms_ac_rxlenx_state s;
	u8 h[AC_RXLENX_CMP];
	unsigned int t;

	memcpy(h, buf, AC_RXLENX_CMP);
	s = brcms_ac_rxlenx_state(h, ac->rx_last[i]);
	for (t = 0; s != AC_RXLENX_READY && t < 200; t++) {
		udelay(1);
		rmb();
		memcpy(h, buf, AC_RXLENX_CMP);
		s = brcms_ac_rxlenx_state(h, ac->rx_last[i]);
	}
	*pt = t;
	if (s == AC_RXLENX_SAME) {
		*stale = true;
		return 0;
	}
	memcpy(ac->rx_last[i], h, AC_RXLENX_CMP);
	return s == AC_RXLENX_READY ? get_unaligned_le16(h) : 0;
}

/*
 * Take one frame out of the ring (as dma_rx): *idx = its first buffer,
 * *len = RxFrameSize, or 0 if nothing is to be decoded; *giant: the frame
 * did not fit in one buffer (its first buffer is still in the ring until
 * the next fill). Returns false when the ring is empty.
 */
/*
 * J9 pass 21: *kind (AC_P21_*) and *wait (us waited for the length, at most
 * 200) for brcms_ac_amsdu_ring.
 */
static bool ac_rx_take(struct brcms_ac *ac, unsigned int curr,
		       unsigned int *idx, unsigned int *len, bool *giant,
		       u8 *kind, u8 *wait)
{
	unsigned int i = ac->rxin, l, n, t;
	bool stale = false;
	u8 *buf;

	*giant = false;
	*kind = AC_P21_FRAME;
	if (i == ac->rxout || i == curr)
		return false;
	if (unlikely(brcms_ac_probe_held(ac, i))) {	/* J9 pass 10 */
		rmb();
		l = brcms_ac_probe_len(ac, i, &t);
		goto got_len;
	}
	if (unlikely(brcms_ac_rxhi_held(ac, i))) {	/* J9 pass 11 */
		rmb();
		l = brcms_ac_rxhi_len(ac, i, &t);
		goto got_len;
	}
	if (unlikely(ac->coh.gheld && ac->coh.guard[i])) {	/* J9 pass 12 */
		rmb();
		l = brcms_ac_coh_len(ac, i, &t);
		goto got_len;
	}
	buf = ac_rx_bufp(ac, i);
	rmb();
	if (ac->rx_nowr && !ac->rx_skb[i]) {
		l = ac_rx_len_nowr(ac, i, buf, &t, &stale);	/* J9 pass 14 */
		goto got_len;
	}
	ac_rx_sync(ac, i, 4);		/* ac_rx_zc = 2: the word read */
	l = get_unaligned_le16(buf);
	for (t = 0; !l && t < 200; t++) {			/* §3.6 step 3 */
		udelay(1);
		rmb();
		ac_rx_sync(ac, i, 4);
		l = get_unaligned_le16(buf);
	}
got_len:
	if (t)
		ac->rxs.len_retry++;
	*wait = min(t, 255u);
	ac->rxin = (i + 1) % ac->rx_n;
	ac->rxs.bufs++;
	*idx = i;
	*len = l;
	if (!l) {
		if (stale)
			ac->rxs.stale++;	/* J9 pass 14: dropped */
		else
			ac->rxs.zero_len++;
		*kind = stale ? AC_P21_STALE : AC_P21_ZERO;
		return true;
	}
	if (unlikely(brcms_ac_rxlenx_odd(l)))
		ac->rxs.len_odd++;	/* J9 pass 14: counted only */
	if (l + AC_RX_HWOFF > AC_RX_BUFSZ) {
		/* continues in the next buffers, without header: dropped */
		n = DIV_ROUND_UP(l + AC_RX_HWOFF - AC_RX_BUFSZ, AC_RX_BUFSZ);
		while (n-- && ac->rxin != ac->rxout && ac->rxin != curr) {
			ac_rx_ring_keep(ac, ac->rxin);	/* J9 pass 14 */
			ac->rxin = (ac->rxin + 1) % ac->rx_n;
			ac->rxs.bufs++;
		}
		ac->rxs.giants++;
		*len = 0;
		*giant = true;
		*kind = AC_P21_GIANT;
	}
	return true;
}

/*
 * J9 pass 6: a buffer without a frame to decode, in the order of the ring:
 * an open A-MSDU is given up; a giant is logged (clean-room spec 38 A8).
 */
/*
 * J9 pass 21: kind and wait of ac_rx_take, for brcms_ac_amsdu_ring (the
 * header and the 16 bytes after it synchronised first).
 */
static void ac_rx_amsdu_gap(struct brcms_ac *ac, unsigned int i, bool giant,
			    u8 kind, u8 wait)
{
	u8 *buf = ac_rx_bufp(ac, i);

	if (!giant) {
		ac_rx_sync(ac, i, AC_RX_HWOFF + 16);
		brcms_ac_amsdu_ring(ac, i, buf, 0, kind, wait);
		brcms_ac_amsdu_zero(ac);
		return;
	}
	ac_rx_sync(ac, i, 128);
	brcms_ac_amsdu_ring(ac, i, buf, get_unaligned_le16(buf), kind, wait);
	brcms_ac_amsdu_giant(ac, buf, get_unaligned_le16(buf));
}

/* ---------------------------------------------------------------------- */
/* Interrupt (§3.9)                                                       */
/* ---------------------------------------------------------------------- */

static irqreturn_t ac_isr(int irq, void *data)
{
	struct brcms_ac *ac = data;
	u32 st;

	if (!ac->irq_on)
		return IRQ_NONE;
	st = bcma_read32(ac->core, AC_D11_MACINTSTATUS);		/* 1 */
	if (st == 0xffffffff || !(st & ac->intmask))
		return IRQ_NONE;
	st &= ac->intmask;
	bcma_write32(ac->core, AC_D11_MACINTMASK, 0);			/* 2 */
	bcma_read32(ac->core, AC_D11_MACINTMASK);
	bcma_write32(ac->core, AC_D11_MACINTSTATUS, st);		/* 3 */
	if (st & AC_MI_DMAINT)						/* 4 */
		bcma_write32(ac->core, AC_D11_INTSTATUS(0), AC_I_RI);
	ac->intstatus |= st;
	ac->rxs.irqs++;
	return IRQ_WAKE_THREAD;
}

/* FIFO errors (§3.9 step 8): logged; the listening stops on any of them */
bool brcms_ac_fifo_errors(struct brcms_ac *ac)
{
	bool bad = false;
	u32 st;
	int n;

	ac->rxp.rd_fifo += 6;		/* J9 pass 13 */
	for (n = 0; n < 6; n++) {
		st = bcma_read32(ac->core, AC_D11_INTSTATUS(n));
		/*
		 * J9 pass 21: the core ran out of receive descriptors (I_RU,
		 * not an error: brcmsmac leaves it out of I_ERRORS); counted
		 * and cleared while ac_amsdu_rx is on, else left as before
		 */
		if (n == 0 && (st & AC_I_RU) && ac->rxr.on) {
			bcma_write32(ac->core, AC_D11_INTSTATUS(0), AC_I_RU);
			ac->rxr.ru++;
			ac->rxr.ru_all++;
		}
		st &= AC_I_ERRORS;
		if (!st)
			continue;
		bcma_write32(ac->core, AC_D11_INTSTATUS(n), st);
		ac->rxs.fifo_err++;
		if (n == 0 && (st & AC_I_RO))
			ac->rxs.ro++;
		ac_err(ac, "J4-11-A14: FIFO %d error status %04x%s\n", n, st,
		       (n == 0 && (st & AC_I_RO)) ?
		       " (receive overflow: ring not refilled in time)" : "");
		bad = true;
	}
	return bad;
}

/*
 * Frames of FIFO 0, by lots of AC_RX_BOUND (§3.9 steps 5 and 6): decoded
 * into the log during the J4 window, handed to mac80211 once started.
 * budget > 0 (NAPI poll, J9 pass 5): no new lot once that many buffers are
 * taken; returns the buffers taken, at most budget.
 */
int brcms_ac_rx_drain_budget(struct brcms_ac *ac, int budget)
{
	unsigned int curr = 0, n, k, idx[AC_RX_BOUND], len[AC_RX_BOUND];
	bool giant[AC_RX_BOUND], fresh = true;
	u8 kind[AC_RX_BOUND], wait[AC_RX_BOUND];	/* J9 pass 21 */
	int done = 0;

	do {
		/*
		 * J9 pass 13 (ac_rx_regs, clean-room spec 39 §2): the status is read again
		 * only when the frames up to the last value are all taken; the
		 * TSF right after it, so that every frame up to curr came in
		 * before it (what ac_rx_tsf needs). Without it, as before: the
		 * status at each lot, the TSF after the lot is taken.
		 */
		if (!ac->rx_regs || fresh || ac->rxin == curr) {
			curr = ac_rx_curr(ac);
			if (ac->rx_regs) {
				ac->tsf_l = bcma_read32(ac->core, AC_D11_TSF_TIMERLOW);
				ac->tsf_h = bcma_read32(ac->core, AC_D11_TSF_TIMERHIGH);
				ac->rxp.rd_tsf += 2;
			}
			fresh = false;
		}
		for (n = 0; n < AC_RX_BOUND; n++)
			if (!ac_rx_take(ac, curr, &idx[n], &len[n], &giant[n],
					&kind[n], &wait[n]))
				break;
		/* 6: one TSF read after the drain, for the whole lot */
		if (!ac->rx_regs) {
			ac->tsf_l = bcma_read32(ac->core, AC_D11_TSF_TIMERLOW);
			ac->tsf_h = bcma_read32(ac->core, AC_D11_TSF_TIMERHIGH);
			ac->rxp.rd_tsf += 2;
		}
		for (k = 0; k < n; k++) {
			/* J9 pass 10: judged, handed over by a copy or dropped */
			if (unlikely(brcms_ac_probe_held(ac, idx[k]))) {
				brcms_ac_probe_frame(ac, idx[k], len[k],
						     giant[k]);
				continue;
			}
			/* J9 pass 11: body as a fragment, or copied */
			if (unlikely(brcms_ac_rxhi_held(ac, idx[k]))) {
				brcms_ac_rxhi_frame(ac, idx[k], len[k],
						    giant[k]);
				continue;
			}
			/* J9 pass 12: guard of the coherent path, or closed */
			if (unlikely(ac->coh.on) &&
			    brcms_ac_coh_frame(ac, idx[k], len[k], giant[k]))
				continue;
			if (!len[k]) {
				if (ac->amsdu && ac->hw_up)	/* J9 pass 6 */
					ac_rx_amsdu_gap(ac, idx[k], giant[k],
							kind[k], wait[k]);
				continue;
			}
			if (!ac->hw_up) {
				/* a last poll after the stop: frame dropped */
				if (!ac->rx_skb[idx[k]])
					ac_rx_frame(ac, ac_rx_bufp(ac, idx[k]),
						    len[k]);
				continue;
			}
			/* len[k] + 40 fits in the buffer (giants dropped) */
			ac_rx_sync(ac, idx[k], AC_RX_HWOFF + len[k]);
			if (ac->amsdu)			/* J9 pass 21 */
				brcms_ac_amsdu_ring(ac, idx[k],
						    ac_rx_bufp(ac, idx[k]), len[k],
						    kind[k], wait[k]);
			ac_rx_deliver(ac, ac_rx_bufp(ac, idx[k]), len[k],
				      ac_rx_slot_zc(ac, idx[k]) ? (int)idx[k] : -1);
		}
		ac_rx_fill(ac);		/* buffers posted after decoding */
		done += n;
		ac->rxp.lots++;
		ac->rxp.bufs += n;
	} while (n == AC_RX_BOUND && (budget <= 0 || done < budget));
	return budget > 0 ? min(done, budget) : done;
}

void brcms_ac_rx_drain(struct brcms_ac *ac)
{
	brcms_ac_rx_drain_budget(ac, 0);
}

/* A frame is waiting in the ring (status0 moved past the next slot) */
bool brcms_ac_rx_pending(struct brcms_ac *ac)
{
	if (ac->rxin == ac->rxout)
		return false;
	ac->rxp.rd_pend++;		/* J9 pass 13: also counted in rd_curr */
	return ac_rx_curr(ac) != ac->rxin;
}

/* ---------------------------------------------------------------------- */
/* J9 pass 5: measure of the receive path                                  */
/* ---------------------------------------------------------------------- */

static u64 ac_div(u64 a, u32 b)
{
	return b ? div_u64(a, b) : 0;
}

/* Share of the elapsed time, in tenths of a percent */
static u32 ac_permille(u64 ns, u64 el)
{
	return el ? (u32)div64_u64(ns * 1000, el) : 0;
}

#define AC_RXP_LINE	896	/* J9-P5 line, A-MSDU (6b), high memory (11), coherent (12) */

static int ac_rxp_fmt(struct brcms_ac *ac, char *s, size_t n)
{
	struct brcms_ac_rxp *p = &ac->rxp;
	u64 el = ktime_get_ns() - p->t0;
	u32 tb = ac_permille(p->turn_ns, el), pb = ac_permille(p->poll_ns, el);
	int k;

	k = scnprintf(s, n,
			 "J9-P5: %llu ms (prof %u, napi %u, zc %u, lean %u): thread %u turns (%u with DMAINT, %u with TFS), busy %u.%u %% of a core, %llu ns per turn, max %llu us; drain %llu ns per buffer; TX status %llu ns per turn with TFS; NAPI %u polls (%u used the budget), busy %u.%u %%, max %llu us; %u lots, %u buffers (%llu per turn with DMAINT, %llu per poll), %u frames to mac80211, %llu ns each inside mac80211; no fresh skb %u, buffers reposted %u; A-MSDU (stage %u): %u pieces, %u complete, %llu ns per complete A-MSDU in the driver (%llu ns per piece), of which %llu ns inside mac80211\n",
			 div_u64(el, 1000000), READ_ONCE(ac_rx_prof), ac->rx_napi,
			 ac->rx_zc, ac->rx_lean, p->turns, p->turns_rx,
			 p->turns_txs, tb / 10, tb % 10,
			 ac_div(p->turn_ns, p->turns), div_u64(p->turn_max, 1000),
			 ac_div(p->drain_ns, p->bufs),
			 ac_div(p->txs_ns, p->turns_txs), p->polls, p->polls_full,
			 pb / 10, pb % 10, div_u64(p->poll_max, 1000), p->lots,
			 p->bufs, ac_div(p->bufs, p->turns_rx),
			 ac_div(p->bufs, p->polls), p->frames,
			 ac_div(p->mac_ns, p->frames), p->nomem, p->recycled,
			 brcms_ac_amsdu_stage(ac), p->amsdu_pieces, p->amsdu_n,
			 ac_div(p->amsdu_ns, p->amsdu_n),
			 ac_div(p->amsdu_ns, p->amsdu_pieces),
			 ac_div(p->amsdu_mac_ns, p->amsdu_n));
	/* J9 pass 11: the path of the ring, the newline moved to the end */
	if (k > 0 && s[k - 1] == '\n')
		k--;
	k += scnprintf(s + k, n - k, "; ");
	k += brcms_ac_rxhi_p5(ac, s + k, n - k);
	k += scnprintf(s + k, n - k, "; ");		/* J9 pass 12 */
	k += brcms_ac_coh_p5(ac, s + k, n - k);
	k += scnprintf(s + k, n - k, "\n");
	return k;
}

/* a / b in hundredths, for the J9-39-R line */
static u32 ac_cent(u64 a, u32 b)
{
	return b ? (u32)div_u64(a * 100, b) : 0;
}

/*
 * J9 pass 13, part B: J9-39-R line, reads of registers of the core by the
 * receive path since the last reset of the J9-P5 counters. The reads of the
 * transmit statuses are those of the J9-P7 line (ac_tx_prof).
 */
static noinline int ac_rxreg_fmt(struct brcms_ac *ac, char *s, size_t n)
{
	struct brcms_ac_rxp *p = &ac->rxp;
	u64 el = ktime_get_ns() - p->t0;
	u32 tot = p->rd_isr + p->rd_thread + p->rd_fifo + p->rd_curr +
		  p->rd_tsf;
	u32 pb = ac_cent(tot, p->bufs), pf = ac_cent(tot, p->frames);
	u32 cl = ac_cent(p->rd_curr - p->rd_pend, p->lots);

	return scnprintf(s, n,
			 "J9-39-R: %llu ms (ac_rx_regs %u): register reads of the receive path: hard handler %u, thread %u, FIFO error statuses %u, ring status %u (of which %u at the end of a NAPI poll), TSF %u; total %u for %u buffers (%u.%02u per buffer), %u frames to mac80211 (%u.%02u per frame); %u lots, %u.%02u ring status reads per lot in the drain\n",
			 div_u64(el, 1000000), ac->rx_regs, p->rd_isr,
			 p->rd_thread, p->rd_fifo, p->rd_curr, p->rd_pend,
			 p->rd_tsf, tot, p->bufs, pb / 100, pb % 100, p->frames,
			 pf / 100, pf % 100, p->lots, cl / 100, cl % 100);
}

static noinline void ac_rxreg_log(struct brcms_ac *ac)
{
	char s[400];

	ac_rxreg_fmt(ac, s, sizeof(s));
	ac_info(ac, "%s", s);
}

static void ac_rxp_reset(struct brcms_ac *ac)
{
	memset(&ac->rxp, 0, sizeof(ac->rxp));
	ac->rxp.t0 = ktime_get_ns();
}

/* Line of the statistics period; the counters start again */
void brcms_ac_rxp_log(struct brcms_ac *ac, bool reset)
{
	char s[AC_RXP_LINE];

	ac_rxp_fmt(ac, s, sizeof(s));
	ac_info(ac, "%s", s);
	ac_rxreg_log(ac);		/* J9 pass 13 */
	if (reset)
		ac_rxp_reset(ac);
}

static int ac_rxp_show(struct seq_file *sf, void *unused)
{
	struct brcms_ac *ac = sf->private;
	char s[AC_RXP_LINE];

	ac_rxp_fmt(ac, s, sizeof(s));
	seq_puts(sf, s);
	ac_rxreg_fmt(ac, s, sizeof(s));	/* J9 pass 13 */
	seq_puts(sf, s);
	ac_rxp_reset(ac);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_rxp);

void brcms_ac_rxp_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	debugfs_create_file("rxprof", 0400, dir, ac, &ac_rxp_fops);
}

static irqreturn_t ac_isr_thread(int irq, void *data)
{
	struct brcms_ac *ac = data;
	u32 st = ac->intstatus;

	ac->intstatus = 0;
	if (st & AC_MI_DMAINT) {					/* 5 */
		ac->rxs.dmaint++;
		if (brcms_ac_fifo_errors(ac)) {
			ac->rx_dead = true;
			return IRQ_HANDLED;	/* interrupts stay closed */
		}
		brcms_ac_rx_drain(ac);
	}
	if (ac->irq_on)							/* 7 */
		bcma_write32(ac->core, AC_D11_MACINTMASK, ac->intmask);
	return IRQ_HANDLED;
}

/* ---------------------------------------------------------------------- */
/* Listening window (§3.1 steps 3 to 6)                                   */
/* ---------------------------------------------------------------------- */

static void ac_rx_reset_stats(struct brcms_ac *ac)
{
	memset(&ac->rxs, 0, sizeof(ac->rxs));
	ac->nbss = 0;
	ac->rx_hdr_logged = false;
	ac->last_tsf = 0;
}

static void ac_rx_summary(struct brcms_ac *ac, unsigned int ms, u32 mi)
{
	unsigned int i;

	ac_info(ac, "J4-11-A7: channel %u, %u ms: %u interrupts (%u with MI_DMAINT), macintstatus %08x; %u buffers, %u frames (CCK %u, OFDM %u, HT %u, VHT %u), %u beacons from %u transmitters%s\n",
		AC_CS_CHAN(ac->chanspec), ms, ac->rxs.irqs, ac->rxs.dmaint, mi,
		ac->rxs.bufs, ac->rxs.frames, ac->rxs.ft[0], ac->rxs.ft[1],
		ac->rxs.ft[2], ac->rxs.ft[3], ac->rxs.beacons, ac->nbss,
		ac->rx_dead ? "; STOPPED ON A FIFO ERROR" : "");
	ac_info(ac, "J4-11: channel %u: dropped: PLCP %u, FCS (hardware) %u, FCS (software only) %u, short %u, A-MSDU %u, giants %u, zero length %u (length re-read %u); RSSI absent %u; RxChan not the tuned channel/band %u (A10); TSF out of order %u (A13); FIFO errors %u (overflow %u)\n",
		AC_CS_CHAN(ac->chanspec), ac->rxs.plcp_bad, ac->rxs.fcs_bad,
		ac->rxs.fcs_sw_bad, ac->rxs.short_fr, ac->rxs.amsdu,
		ac->rxs.giants, ac->rxs.zero_len, ac->rxs.len_retry,
		ac->rxs.rssi_absent, ac->rxs.chan_bad, ac->rxs.tsf_bad,
		ac->rxs.fifo_err, ac->rxs.ro);
	if (brcms_ac_tx_wanted())
		ac_info(ac, "J5-15-A9: channel %u: %u probe responses and %u ACKs addressed to us\n",
			AC_CS_CHAN(ac->chanspec), ac->rxs.prresp,
			ac->rxs.ack_to_us);
	for (i = 0; i < ac->nbss; i++)
		ac_info(ac, "J4-12-A16: channel %u: %pM \"%s\" (DS channel %u): %u beacons, last RSSI %d dBm (chains %d %d %d)\n",
			AC_CS_CHAN(ac->chanspec), ac->bss[i].addr,
			ac->bss[i].ssid, ac->bss[i].ds_chan, ac->bss[i].n,
			ac->bss[i].rssi, ac->bss[i].rxpwr[0],
			ac->bss[i].rxpwr[1], ac->bss[i].rxpwr[2]);
}

/*
 * Listening in monitor mode on each channel of chans[] in turn (ms each);
 * the band is that of the radio. Returns the number of beacons received.
 */
int brcms_ac_rx_listen(struct brcms_ac *ac, const u8 *chans, int nch,
		       unsigned int ms)
{
	struct bcma_device *core = ac->core;
	u32 mc, mask, val, mi;
	unsigned int i, total = 0;
	int ret, k;
	u16 cs;

	if (!ac->rxd || !ac->chanspec) {
		ac_err(ac, "J4: no receive ring or no channel: no listening\n");
		return -EINVAL;
	}
	ac_rx_reset_stats(ac);
	ac->rx_dead = false;

	/* 3: MAC address in entry 63 */
	brcms_ac_amt_set_mac(ac, ac->cal.macaddr);

	/* 4: filter bits (§3.4) and host flag (§2); monitor mode */
	mask = AC_MCTL_PROMISC | AC_MCTL_KEEPCONTROL | AC_MCTL_BCNS_PROMISC |
	       AC_MCTL_KEEPBADFCS;
	val = AC_MCTL_PROMISC | AC_MCTL_KEEPCONTROL | AC_MCTL_BCNS_PROMISC |
	      (ac_rx_badfcs ? AC_MCTL_KEEPBADFCS : 0);
	brcms_ac_mctrl(ac, mask, val);
	if (ac->host_flags[4] & AC_MHF5_NOPRBREQ) {
		ac->host_flags[4] &= ~AC_MHF5_NOPRBREQ;
		brcms_ac_write_shm(ac, AC_M_HOST_FLAGS5, ac->host_flags[4]);
	}
	ac_info(ac, "J4-11-A6: host flags word 5 %04x (bit 15 %u)\n",
		brcms_ac_read_shm(ac, AC_M_HOST_FLAGS5),
		!!(brcms_ac_read_shm(ac, AC_M_HOST_FLAGS5) & AC_MHF5_NOPRBREQ));
	ac_info(ac, "J4-11-A5: intrcvlazy %08x (wrote %08x), queue 0 mask %08x\n",
		bcma_read32(core, AC_D11_INTRCVLAZY0), ac->rx_lazy,
		bcma_read32(core, AC_D11_INTMASK0));

	ac->intmask = AC_MI_DMAINT;
	ac->intstatus = 0;
	ret = request_threaded_irq(core->irq, ac_isr, ac_isr_thread,
				   IRQF_SHARED, "brcmsmac-ac", ac);
	if (ret) {
		ac_err(ac, "J4: IRQ %d not available (%d)\n", core->irq, ret);
		return ret;
	}
	ret = bcma_host_pci_irq_ctl(ac->bus, core, true);
	if (ret)
		ac_warn(ac, "J4: PCI interrupt routing of the core: %d\n", ret);

	/* 5: MAC enable (clean-room spec 04 §3.8), MAC init of clean-room spec 15b §3.2 around it */
	brcms_ac_tx_mac_init(ac);
	ac->tsf_l = bcma_read32(core, AC_D11_TSF_TIMERLOW);
	ac->tsf_h = bcma_read32(core, AC_D11_TSF_TIMERHIGH);
	brcms_ac_mac_enable(ac);
	brcms_ac_tx_mac_up(ac);
	brcms_ac_tx_bringup_end(ac);	/* clean-room spec 15 §3.7, 0xA00 */
	mc = bcma_read32(core, AC_D11_MACCONTROL);
	ac_info(ac, "J4-11-A4: maccontrol %08x with the MAC enabled (expected 41520403 or 45520403, bit 31 aside%s)\n",
		mc, ac_rx_badfcs ? ", plus KEEPBADFCS" : "");

	/* 6: interrupts open after the MAC enable */
	ac->irq_on = true;
	bcma_write32(core, AC_D11_MACINTMASK, ac->intmask);
	ac_info(ac, "J4-11-A5: macintmask %08x; listening %u ms per channel (RX control %08x, lazy %08x, ring %pad)\n",
		bcma_read32(core, AC_D11_MACINTMASK), ms, ac->rx_ctl,
		ac->rx_lazy, &ac->rxd_pa);

	for (k = 0; k < nch && !ac->rx_dead; k++) {
		cs = (ac->chanspec & ~0xff) | chans[k];
		if (cs != ac->chanspec && brcms_ac_set_chanspec(ac, cs)) {
			ac_err(ac, "J4: channel %u: tune failed, skipped\n",
			       chans[k]);
			continue;
		}
		ac_rx_reset_stats(ac);
		for (i = 0; i < ms / 100; i++) {
			/* J5: frames sent in the middle of the window */
			if (i == ms / 200 && brcms_ac_tx_wanted())
				brcms_ac_tx_burst(ac);
			msleep(100);
			if (ac->rx_dead)
				break;
		}
		ac_rx_summary(ac, ms, bcma_read32(core, AC_D11_MACINTSTATUS));
		total += ac->rxs.beacons;
	}

	/* close: interrupts, then the MAC */
	ac->irq_on = false;
	bcma_write32(core, AC_D11_MACINTMASK, 0);
	bcma_read32(core, AC_D11_MACINTMASK);
	mi = bcma_read32(core, AC_D11_MACINTSTATUS);
	bcma_host_pci_irq_ctl(ac->bus, core, false);
	free_irq(core->irq, ac);
	bcma_write32(core, AC_D11_MACINTMASK, 0);	/* the thread may have reopened it */
	if (!brcms_ac_mac_suspend(ac))
		ac_err(ac, "J4: MAC not suspended after the listening\n");
	brcms_ac_mctrl(ac, mask, 0);
	brcms_ac_tx_dma_stop(ac);
	brcms_ac_rx_dma_stop(ac);
	ac_info(ac, "J4: listening closed, macintstatus %08x\n", mi);
	return total;
}
