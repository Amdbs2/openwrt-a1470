// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: transmission on the MAC side for the d11 core rev 42
 * and the microcode 840.1: FIFO buffer memory, transmit DMA
 * rings, 124-byte transmit header, transmit status in two packets of four
 * words, MAC timings of the band, and a bounded emission test.
 *
 * Specifications: clean-room specs 15 and 15b of the a1470 project, and
 * the safety rules of the project for the emission test:
 * nothing is sent unless ac_tx_test=1; at most AC_TX_MAX_PER_CHAN frames
 * per channel and AC_TX_MAX_EMIT emissions per load and per radio, fixed
 * in the code; 6 Mb/s OFDM on a single chain; power byte 0; the gain is
 * the fixed weak gain of ac_txpwr.c and nothing is sent if its read-back
 * fails. The test runs at probe time, before the radio is handed to
 * mac80211 (ac_mac80211.c, ac_xmit.c), and shares its rings.
 *
 * Revision of clean-room spec 15 of 20/11/2026: each buffer handed to the DMA starts
 * with a 4-byte prefix (0x02, 0, 0, 0) before the 124-byte header, and
 * bit 0 of the register 0xA00 is cleared at the end of the bring-up
 * (§3.3 step 6, §3.7, §4.1, A16 to A20).
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define r16(ac, a)		bcma_read16((ac)->core, a)
#define w16(ac, a, v)		bcma_write16((ac)->core, a, v)
#define r32(ac, a)		bcma_read32((ac)->core, a)
#define w32(ac, a, v)		bcma_write32((ac)->core, a, v)

/* ---------------------------------------------------------------------- */
/* Bounds of the test, fixed in the code (J5 safety rules)                 */
/* ---------------------------------------------------------------------- */

#define AC_TX_MAX_EMIT		10	/* emissions per load and per radio */
#define AC_TX_MAX_PER_CHAN	3	/* frames per channel */
#define AC_TX_RETRY_TEST	2	/* retry limits for a unicast frame */

static bool ac_tx_test;
module_param(ac_tx_test, bool, 0444);
MODULE_PARM_DESC(ac_tx_test,
		 "AC cores: J5 emission test while listening (off by default; at most 10 emissions per radio)");

static uint ac_tx_frames = 2;
module_param(ac_tx_frames, uint, 0444);
MODULE_PARM_DESC(ac_tx_frames, "AC cores: J5 frames per channel, 1 to 3");

/*
 * 0: broadcast probe request; 1: probe request to an absent unicast
 * address (A11); 2: probe request to the strongest neighbour heard on the
 * channel (A10). Unicast frames run with retry limits of 2.
 */
static uint ac_tx_kind;
module_param(ac_tx_kind, uint, 0444);
MODULE_PARM_DESC(ac_tx_kind,
		 "AC cores: J5 frame: 0 broadcast, 1 unicast to an absent address, 2 unicast to the strongest neighbour");

static uint ac_tx_chain;
module_param(ac_tx_chain, uint, 0444);
MODULE_PARM_DESC(ac_tx_chain, "AC cores: J5 single TX chain, 0 to 2 (A12)");

/* Burst and prefetch fields of the TX control (clean-room spec 15 §3.2, question 8) */
static bool ac_tx_burst = true;
module_param(ac_tx_burst, bool, 0444);
MODULE_PARM_DESC(ac_tx_burst,
		 "AC cores: TX DMA burst/prefetch fields of Apple (1) or zero as brcmsmac (0)");

/* Sequence number left to the microcode (bit 11 of the first word) */
static bool ac_tx_hwseq;
module_param(ac_tx_hwseq, bool, 0444);
MODULE_PARM_DESC(ac_tx_hwseq, "AC cores: J5 sequence number left to the microcode");

/*
 * A18 (clean-room spec 15 rev. 20/11): control test without the prefix and without
 * touching 0xA00, honoured only when bit 0 of 0xA00 reads 0 at the end of
 * the bring-up. The path "bit 0 at 1, no prefix" (question 14) is not
 * offered: it waits for a decision.
 */
static bool ac_tx_noprefix;
module_param(ac_tx_noprefix, bool, 0444);
MODULE_PARM_DESC(ac_tx_noprefix,
		 "AC cores: J5 control test A18, frames without the 4-byte prefix (only if 0xA00 bit 0 is 0)");

/* ---------------------------------------------------------------------- */
/* Registers (clean-room spec 15 §1, 15b §1)                                          */
/* ---------------------------------------------------------------------- */

#define AC_D11_TXPREFIX		0xa00	/* no name in d11.h (15 §1.5) */
#define AC_TXPREFIX_BYPASS	0x0001
#define AC_TX_PREFIX_LEN	4
#define AC_TX_PREFIX0		0x02	/* first byte of the prefix (§4.1) */

#define AC_TXQ_P520		0x520
#define AC_TXQ_LNK_CMD		0x530
#define AC_TXQ_LNK_N		0x532
#define AC_TXQ_LNK_FIRST	0x534
#define AC_TXQ_LNK_LAST		0x536
#define AC_TXQ_CMD		0x540
#define AC_TXQ_TOTAL		0x542
#define AC_TXQ_SEL		0x548
#define AC_TXQ_MAX		0x54a
#define AC_TXQ_MIN		0x54c
#define AC_TXQ_P54E		0x54e
#define AC_TXQ_P550		0x550
#define AC_TXQ_RESERVE		42	/* buffers of queue 7 */
#define AC_TXQ_MIN_REV42	32	/* minimum of queues 0 to 5 (§4.3) */

#define AC_TX_CTL(n)		(AC_D11_DMA64_BASE + 0x40 * (n))
#define AC_TX_PTR(n)		(AC_TX_CTL(n) + 0x04)
#define AC_TX_ADDRLOW(n)	(AC_TX_CTL(n) + 0x08)
#define AC_TX_ADDRHIGH(n)	(AC_TX_CTL(n) + 0x0c)
#define AC_TX_STATUS0(n)	(AC_TX_CTL(n) + 0x10)

#define AC_XC_XE		0x00000001
#define AC_XC_SE		0x00000002	/* D64_XC_SE */
#define AC_XC_PD		0x00000800
#define AC_XC_TUNABLES		0x03fc00c0	/* bits 25:18 and 7:6 */
#define AC_XC_APPLE		(1 << 6 | 4 << 18 | 3 << 21 | 3 << 24)
#define AC_XS0_CD_MASK		0x00001fff
#define AC_XS0_XS_MASK		0xf0000000
#define AC_XS0_XS_SHIFT		28

#define AC_DD_SOF		0x80000000
#define AC_DD_EOF		0x40000000
#define AC_DD_IOC		0x20000000
#define AC_DD_EOT		0x10000000
#define AC_DMA_PCIE_H32		0x80000000

#define AC_D11_TXSTATUS(i)	(0x170 + 4 * (i))
#define AC_D11_IFS_SIFS_RXTX	0x680
#define AC_D11_IFS_SIFS_NAV	0x682
#define AC_D11_IFS_686		0x686
#define AC_D11_NAV_CTL		0x700
#define AC_D11_CRS_PRIM		0x6c6
#define AC_D11_CRS_SEC		0x6c8	/* secondary sub-bands (clean-room spec 25 §1.3) */
#define AC_D11_RFDISABLEDLY	0x3dc

/* SHM words (15b §1.2, d11.h names) */
#define AC_M_CRS_COPY		0x05a	/* copy of 0x6C6 (15b §3.4) */
#define AC_M_064		0x064
#define AC_M_MBURST_TXOP	0x082
#define AC_M_MACSTAT		0x0e0
#define AC_M_RT_DIRMAP_A	0x1c0
#define AC_M_RT_DIRMAP_B	0x200
#define AC_M_RT_BBRSMAP_A	0x1e0
#define AC_M_EDCF_QINFO		0x240
#define AC_M_AC_TXLMT		0x300
#define AC_M_CHAINMASK		0x5d4	/* CCK, OFDM, 1, 2, 3 streams */
#define AC_M_5DE		0x5de

#define AC_SCR_CWMIN		3
#define AC_SCR_CWMAX		4

/* struct macstat offsets of d11.h (15b §4.2) */
#define MS_TXALL		0x00
#define MS_TXCTS		0x04
#define MS_TXACK		0x06
#define MS_TXDNL		0x08
#define MS_TXFUNFL(f)		(0x0c + 2 * (f))
#define MS_TXPHYERR		0x1e
#define MS_RXACKUCAST		0x3c
#define MS_RXRSPTMOUT		0x54

/* Transmit header of the microcode 840.1 (clean-room spec 15 §4.1) */
#define TXH_LEN			124
#define TXH_MACCTL0		0x02
#define TXH_MACCTL1		0x04
#define TXH_CHANSPEC		0x06
#define TXH_HDRLEN		0x08
#define TXH_FRMLEN		0x0a
#define TXH_FID			0x0c
#define TXH_SEQ			0x0e
#define TXH_RATE0		0x14	/* first rate block */
#define TXR_PHYCTL0		0x00
#define TXR_PHYCTL1		0x02
#define TXR_PHYCTL2		0x04
#define TXR_PLCP		0x06
#define TXR_BWFB		0x0c
#define TXR_RATE		0x0e
#define TXR_RTSCTL		0x10

#define TXC0_EXPECT_ACK		0x0080
#define TXC0_HWSEQ		0x0800
#define TXC0_FIRST_FRAG		0x4000
#define TXC1_FIXED_RATE		0x0002
#define PHYC0_OFDM_FIXED	0x0005	/* type 1, bit 2 always set */
#define PHYC0_CHAIN_SHIFT	6
#define TXR_RTSCTL_LAST		0x0020
#define TXR_BWFB_20		0x00c0
#define OFDM_6M_SIGNAL		0x0b
#define RATE_6M_500K		12

#define AC_TX_FIFO		1	/* TX_AC_BE_FIFO, no WME (15b §3.6) */
#define AC_TX_NFIFO		AC_TX_NFIFOS

/* ---------------------------------------------------------------------- */
/* FIFO buffer memory, core init (clean-room spec 15 §3.1)                            */
/* ---------------------------------------------------------------------- */

/*
 * Wait, 200 us at most, until (reg & mask) reads 0. Returns the number of
 * reads; *last gets the last value read, the one the wait ended on.
 */
static unsigned int ac_poll16(struct brcms_ac *ac, u16 reg, u16 mask,
			      u16 *last)
{
	unsigned int n = 1;
	u16 v;

	while (((v = r16(ac, reg)) & mask) && n <= 20) {
		udelay(10);
		n++;
	}
	if (last)
		*last = v;
	return n;
}

void brcms_ac_txfifo_init(struct brcms_ac *ac)
{
	static const u8 order[7] = { 7, 0, 1, 2, 3, 4, 5 };
	u32 cap = r32(ac, AC_D11_MACHWCAP);
	u16 n = (cap >> 1) & 0xffc, first, last;
	unsigned int reads, kmax = 0, late = 0;
	u16 v[AC_TXQ_RESERVE];
	int i, k;

	ac->txfifo_n = n;
	ac_info(ac, "J5-15-A1: machwcap %08x, N = %u buffers%s\n", cap, n,
		n > AC_TXQ_RESERVE + 6 * AC_TXQ_MIN_REV42 ? "" :
		" (NOT ABOVE 234)");
	w16(ac, AC_TXQ_TOTAL, n);					/* 2 */
	w16(ac, AC_TXQ_CMD, 5);						/* 3 */
	reads = ac_poll16(ac, AC_TXQ_CMD, 1, NULL);			/* 4 */
	ac_info(ac, "J5-15-A2: 0x540 bit 0 %s after %u reads\n",
		(r16(ac, AC_TXQ_CMD) & 1) ? "STILL SET" : "cleared", reads);

	for (i = 0; i < 7; i++) {					/* 5 */
		u8 q = order[i];

		w16(ac, AC_TXQ_MAX, q == 7 ? AC_TXQ_RESERVE : n - AC_TXQ_RESERVE);
		w16(ac, AC_TXQ_MIN, q == 7 ? AC_TXQ_RESERVE : AC_TXQ_MIN_REV42);
		w16(ac, AC_TXQ_P520, q == 7 ? 0x002a : 0x000b);
		w16(ac, AC_TXQ_P54E, q == 7 ? 0x262a : 0x1216);
		w16(ac, AC_TXQ_P550, 0x740c);
		w16(ac, AC_TXQ_SEL, q | 0x10);
		brcms_ac_agghw_init_q(ac, i);	/* J9 pass 19: reads only */
	}

	for (k = 0; k < AC_TXQ_RESERVE; k++) {				/* 6 */
		first = k;
		last = min(k + 2, AC_TXQ_RESERVE - 1);
		w16(ac, AC_TXQ_LNK_FIRST, first);
		w16(ac, AC_TXQ_LNK_LAST, last);
		w16(ac, AC_TXQ_LNK_N, last - first + 1);
		w16(ac, AC_TXQ_LNK_CMD, 0x8007 | k << 4);
		reads = ac_poll16(ac, AC_TXQ_LNK_CMD, 0xffff, &v[k]);
		kmax = max(kmax, reads);
		if (v[k])
			late++;
	}
	/* A3, A20: the value the wait of each rank ended on (rev. 20/11) */
	ac_info(ac, "J5-15-A3/A20: 0x530 wait of each rank: at most %u reads; %u of 42 ranks still non-zero after 200 us\n",
		kmax, late);
	for (k = 0; k < AC_TXQ_RESERVE; k += 21) {
		char line[21 * 5 + 1];
		int j, o = 0;

		for (j = k; j < k + 21; j++)
			o += scnprintf(line + o, sizeof(line) - o, " %04x", v[j]);
		ac_info(ac, "J5-15-A20: 0x530 at the end of the waits, ranks %d-%d:%s\n",
			k, k + 20, line);
	}
	ac_info(ac, "J5-15-A4: read-back 0x542 %04x (N %04x) 0x540 %04x 0x548 %04x 0x54a %04x 0x54c %04x 0x520 %04x 0x54e %04x 0x550 %04x\n",
		r16(ac, AC_TXQ_TOTAL), n, r16(ac, AC_TXQ_CMD),
		r16(ac, AC_TXQ_SEL), r16(ac, AC_TXQ_MAX), r16(ac, AC_TXQ_MIN),
		r16(ac, AC_TXQ_P520), r16(ac, AC_TXQ_P54E),
		r16(ac, AC_TXQ_P550));
}

/* B4: what the core initvals leave, before any host write (15b §6) */
void brcms_ac_tx_log_initvals(struct brcms_ac *ac)
{
	u16 w[16];
	int i, b;

	ac_info(ac, "J5-15b-B4: after the core initvals: scratch 3 %u, 4 %u, 6 %u, 7 %u; 0x300..0x306 %04x %04x %04x %04x; 0x5d4..0x5de %04x %04x %04x %04x %04x %04x\n",
		brcms_ac_read_scr(ac, AC_SCR_CWMIN),
		brcms_ac_read_scr(ac, AC_SCR_CWMAX),
		brcms_ac_read_scr(ac, AC_SCR_SRC_LMT),
		brcms_ac_read_scr(ac, AC_SCR_LRC_LMT),
		brcms_ac_read_shm(ac, AC_M_AC_TXLMT),
		brcms_ac_read_shm(ac, AC_M_AC_TXLMT + 2),
		brcms_ac_read_shm(ac, AC_M_AC_TXLMT + 4),
		brcms_ac_read_shm(ac, AC_M_AC_TXLMT + 6),
		brcms_ac_read_shm(ac, AC_M_CHAINMASK),
		brcms_ac_read_shm(ac, AC_M_CHAINMASK + 2),
		brcms_ac_read_shm(ac, AC_M_CHAINMASK + 4),
		brcms_ac_read_shm(ac, AC_M_CHAINMASK + 6),
		brcms_ac_read_shm(ac, AC_M_CHAINMASK + 8),
		brcms_ac_read_shm(ac, AC_M_5DE));
	for (i = 0; i < 16; i++)
		w[i] = brcms_ac_read_shm(ac, AC_M_RT_BBRSMAP_A + 2 * i);
	ac_info(ac, "J5-15b-B4: M_RT_BBRSMAP_A %*ph\n", 32, w);
	for (b = 0; b < 4; b++) {
		for (i = 0; i < 8; i++)
			w[i] = brcms_ac_read_shm(ac, AC_M_EDCF_QINFO + 0x20 * b +
						 2 * i);
		ac_info(ac, "J5-15b-B4: EDCF block %03x: %u %u %u %u %u %u %u %04x\n",
			AC_M_EDCF_QINFO + 0x20 * b, w[0], w[1], w[2], w[3],
			w[4], w[5], w[6], w[7]);
	}
}

/* ---------------------------------------------------------------------- */
/* Band init, MAC side (clean-room spec 15b §3.1 steps 6, 7 and 12)                   */
/* ---------------------------------------------------------------------- */

void brcms_ac_tx_bsinit_slot(struct brcms_ac *ac)
{
	/* 6: contention windows */
	brcms_ac_write_scr(ac, AC_SCR_CWMIN, 15);
	brcms_ac_write_scr(ac, AC_SCR_CWMAX, 1023);
	/*
	 * 7: short slot in 5 GHz; in 2.4 GHz the host setting, long at the
	 * start (clean-room spec 18 §3.8.2), then as mac80211 says (ERP slot)
	 */
	w16(ac, AC_D11_IFS_SLOT,
	    (!ac->band_2g || ac->short_slot) ? 0x0207 : 0x0212);
	brcms_ac_write_shm(ac, AC_M_DOT11_SLOT,
			   (!ac->band_2g || ac->short_slot) ? 9 : 20);
}

static bool ac_inits_value(const struct firmware *fw, u16 addr, u32 *v)
{
	const u8 *p = fw ? fw->data : NULL;
	size_t i;

	for (i = 0; p && i + 8 <= fw->size; i += 8) {
		if (get_unaligned_le16(p + i) == 0xffff)
			break;
		if (get_unaligned_le16(p + i) == addr) {
			*v = get_unaligned_le32(p + i + 4);
			return true;
		}
	}
	return false;
}

void brcms_ac_tx_bsinit_end(struct brcms_ac *ac)
{
	static const u16 regs[4] = { AC_D11_IFS_SIFS_RXTX, AC_D11_IFS_SIFS_NAV,
				     AC_D11_IFS_686, AC_D11_NAV_CTL };
	unsigned int same = 0, i;
	u16 v[4];
	u32 f;

	brcms_ac_write_shm(ac, AC_M_064, 0x0480);			/* 12 */

	ac_info(ac, "J5-15b-%s: ifs_slot %04x, M_DOT11_SLOT %u, M_PHYTYPE %u, M_PHYVER %u, M_SYNTHPU_DLY %04x, SHM 0x064 %04x, host flags 5 bit 3 %u, scratch 3 %u 4 %u\n",
		ac->band_2g ? "B2" : "B1", r16(ac, AC_D11_IFS_SLOT),
		brcms_ac_read_shm(ac, AC_M_DOT11_SLOT),
		brcms_ac_read_shm(ac, AC_M_PHYTYPE),
		brcms_ac_read_shm(ac, AC_M_PHYVER),
		brcms_ac_read_shm(ac, AC_M_SYNTHPU_DLY),
		brcms_ac_read_shm(ac, AC_M_064),
		!!(brcms_ac_read_shm(ac, AC_M_HOST_FLAGS5) & AC_MHF5_BAND5G),
		brcms_ac_read_scr(ac, AC_SCR_CWMIN),
		brcms_ac_read_scr(ac, AC_SCR_CWMAX));
	for (i = 0; i < 4; i++) {
		v[i] = r16(ac, regs[i]);
		if (ac_inits_value(ac->fw.bsinitvals, regs[i], &f) &&
		    (u16)f == v[i])
			same++;
	}
	ac_info(ac, "J5-15b-B3: 0x680 %04x 0x682 %04x 0x686 %04x 0x700 %04x: %u of 4 equal to the band initvals\n",
		v[0], v[1], v[2], v[3], same);
}

/* ---------------------------------------------------------------------- */
/* Rings (clean-room spec 15 §3.2, §3.4)                                              */
/* ---------------------------------------------------------------------- */

int brcms_ac_tx_alloc(struct brcms_ac *ac)
{
	struct device *dma = ac->core->dma_dev;
	int n;

	/* J9 pass 16: the rings of 256 descriptors still fit in their page */
	BUILD_BUG_ON(AC_TX_NDESC * sizeof(struct brcms_ac_dd) > PAGE_SIZE);
	for (n = 0; n < AC_TX_NFIFO; n++) {
		/* one page: never across an 8 KiB block (D64RINGALIGN) */
		ac->txd[n] = dma_alloc_coherent(dma, PAGE_SIZE, &ac->txd_pa[n],
						GFP_KERNEL);
		if (!ac->txd[n])
			goto fail;
	}
	/* J9 pass 16: per-slot arrays of the rings of 256 (ac_txpush.c) */
	if (brcms_ac_tx_slots_alloc(ac))
		goto fail;
	/* buffers of the bounded J5 test only; mac80211 frames are mapped */
	if (!ac_tx_test)
		return 0;
	ac->txbuf = dma_alloc_coherent(dma, AC_TX_NDESC * AC_TX_BUFSZ,
				       &ac->txbuf_pa, GFP_KERNEL);
	if (!ac->txbuf)
		goto fail;
	return 0;
fail:
	brcms_ac_tx_free(ac);
	return -ENOMEM;
}

void brcms_ac_tx_free(struct brcms_ac *ac)
{
	struct device *dma = ac->core->dma_dev;
	int n;

	for (n = 0; n < AC_TX_NFIFO; n++) {
		if (ac->txd[n])
			dma_free_coherent(dma, PAGE_SIZE, ac->txd[n],
					  ac->txd_pa[n]);
		ac->txd[n] = NULL;
	}
	brcms_ac_tx_slots_free(ac);
	if (ac->txbuf)
		dma_free_coherent(dma, AC_TX_NDESC * AC_TX_BUFSZ, ac->txbuf,
				  ac->txbuf_pa);
	ac->txbuf = NULL;
	ac->tx_dma_on = false;
}

/*
 * Start of the six transmit engines at the end of the core init, before
 * the receive engine (§3.2). The ring address goes before the enable if
 * the engine has no alignment requirement, after it otherwise, as
 * dma_txinit of brcmsmac.
 */
void brcms_ac_tx_dma_init(struct brcms_ac *ac)
{
	u32 before[AC_TX_NFIFO], after[AC_TX_NFIFO], ctl, s0;
	bool aligned;
	int n;

	ac->tx_dma_on = false;
	if (!ac->txd[0])
		return;
	w32(ac, AC_TX_ADDRLOW(0), 0xff0);
	aligned = !r32(ac, AC_TX_ADDRLOW(0));

	for (n = 0; n < AC_TX_NFIFO; n++) {
		memset(ac->txd[n], 0, AC_TX_NDESC * sizeof(struct brcms_ac_dd));	/* 1 */
		ctl = r32(ac, AC_TX_CTL(n));				/* 2 */
		before[n] = ctl;
		ctl = (ctl & ~AC_XC_TUNABLES) | (ac_tx_burst ? AC_XC_APPLE : 0);
		w32(ac, AC_TX_CTL(n), ctl);
		if (!aligned) {						/* 3 */
			w32(ac, AC_TX_ADDRLOW(n), lower_32_bits(ac->txd_pa[n]));
			w32(ac, AC_TX_ADDRHIGH(n), AC_DMA_PCIE_H32);
		}
		w32(ac, AC_TX_CTL(n), ctl | AC_XC_XE | AC_XC_PD);	/* 4 */
		if (aligned) {
			w32(ac, AC_TX_ADDRLOW(n), lower_32_bits(ac->txd_pa[n]));
			w32(ac, AC_TX_ADDRHIGH(n), AC_DMA_PCIE_H32);
		}
		after[n] = r32(ac, AC_TX_CTL(n));
	}
	ac->txin = ac->txout = 0;
	brcms_ac_txprobe_ring_init(ac);	/* J9 pass 11: pages left, given back */
	for (n = 0; n < AC_TX_NFIFO; n++) {
		ac->txq[n].in = ac->txq[n].out = 0;
		ac->txq[n].pending = 0;
		/* J9 pass 19 (ac_tx_lot): no frame in flight */
		memset(ac->txq[n].flt, 0, sizeof(ac->txq[n].flt));
	}

	ac_info(ac, "J5-15-A5: TX control before (bits 25:18, 7:6): %02x/%u %02x/%u %02x/%u %02x/%u %02x/%u %02x/%u; ring alignment %s\n",
		(before[0] >> 18) & 0xff, (before[0] >> 6) & 3,
		(before[1] >> 18) & 0xff, (before[1] >> 6) & 3,
		(before[2] >> 18) & 0xff, (before[2] >> 6) & 3,
		(before[3] >> 18) & 0xff, (before[3] >> 6) & 3,
		(before[4] >> 18) & 0xff, (before[4] >> 6) & 3,
		(before[5] >> 18) & 0xff, (before[5] >> 6) & 3,
		aligned ? "required" : "free");
	ac_info(ac, "J5-15-A5: TX control after: %08x %08x %08x %08x %08x %08x (expected %08x, bits 17:16 aside)\n",
		after[0], after[1], after[2], after[3], after[4], after[5],
		AC_XC_XE | AC_XC_PD | (ac_tx_burst ? AC_XC_APPLE : 0));
	s0 = r32(ac, AC_TX_STATUS0(AC_TX_FIFO));
	ac_info(ac, "J5-15-A6: TX FIFO %d status0 %08x: state %u, descriptor %04x (ring %04x)\n",
		AC_TX_FIFO, s0, s0 >> AC_XS0_XS_SHIFT, s0 & AC_XS0_CD_MASK,
		lower_32_bits(ac->txd_pa[AC_TX_FIFO]) & AC_XS0_CD_MASK);
	ac->tx_dma_on = true;
}

/* Stop of the transmit engines, as dma_txreset */
void brcms_ac_tx_dma_stop(struct brcms_ac *ac)
{
	unsigned int t;
	u32 st;
	int n;

	if (!ac->tx_dma_on)
		return;
	for (n = 0; n < AC_TX_NFIFO; n++) {
		w32(ac, AC_TX_CTL(n), AC_XC_SE);
		for (t = 0; t < 1000; t++) {
			st = r32(ac, AC_TX_STATUS0(n)) >> AC_XS0_XS_SHIFT;
			if (st == 0 || st == 2 || st == 3)
				break;
			udelay(10);
		}
		w32(ac, AC_TX_CTL(n), 0);
		for (t = 0; t < 1000; t++) {
			if (!(r32(ac, AC_TX_STATUS0(n)) & AC_XS0_XS_MASK))
				break;
			udelay(10);
		}
		if (r32(ac, AC_TX_STATUS0(n)) & AC_XS0_XS_MASK)
			ac_warn(ac, "J5: TX DMA %d not disabled (status0 %08x)\n",
				n, r32(ac, AC_TX_STATUS0(n)));
	}
	ac->tx_dma_on = false;
}

/*
 * J9 pass 8, silence of a channel (clean-room spec 15b §3.7, clean-room spec 36 §5 point 1 and
 * point 5): the suspend bit of the DMA of the six FIFOs set (on) or
 * cleared, in the order 1, 3, 0, 2, 4, 5, as dma_txsuspend and
 * dma_txresume; MAC suspended by the caller. With on, a FIFO is held for
 * suspended once its engine reads disabled, idle or stopped (as
 * dma_txsuspendedidle) and its bit of chnstatus (0x150) reads 0, within
 * 10 ms; returns the mask of those (0x3f: all six), and chnstatus in *chn.
 */
u8 brcms_ac_tx_fifo_suspend(struct brcms_ac *ac, bool on, u32 *chn)
{
	static const u8 order[AC_TX_NFIFO] = { 1, 3, 0, 2, 4, 5 };
	unsigned int t;
	u8 ok = 0;
	u32 st, c = 0;
	int i, n;

	for (i = 0; i < AC_TX_NFIFO; i++) {
		n = order[i];
		if (on)
			w32(ac, AC_TX_CTL(n), r32(ac, AC_TX_CTL(n)) | AC_XC_SE);
		else
			w32(ac, AC_TX_CTL(n), r32(ac, AC_TX_CTL(n)) & ~AC_XC_SE);
	}
	if (!on)
		return 0;
	for (t = 0; t < 1000; t++) {
		c = r32(ac, AC_D11_CHNSTATUS);
		ok = 0;
		for (n = 0; n < AC_TX_NFIFO; n++) {
			st = r32(ac, AC_TX_STATUS0(n)) >> AC_XS0_XS_SHIFT;
			if ((r32(ac, AC_TX_CTL(n)) & AC_XC_SE) &&
			    (st == 0 || st == 2 || st == 3) && !(c & BIT(n)))
				ok |= BIT(n);
		}
		if (ok == BIT(AC_TX_NFIFO) - 1)
			break;
		udelay(10);
	}
	if (chn)
		*chn = c;
	return ok;
}

/* J9 pass 8: FIFOs whose suspend bit is set now */
u8 brcms_ac_tx_fifo_se(struct brcms_ac *ac)
{
	u8 m = 0;
	int n;

	for (n = 0; n < AC_TX_NFIFO; n++)
		if (r32(ac, AC_TX_CTL(n)) & AC_XC_SE)
			m |= BIT(n);
	return m;
}

/* ---------------------------------------------------------------------- */
/* MAC init around the enable (clean-room spec 15b §3.2, §3.3, §3.4)                  */
/* ---------------------------------------------------------------------- */

/* §3.2 steps 3 and 5, MAC suspended */
void brcms_ac_tx_mac_init(struct brcms_ac *ac)
{
	brcms_ac_write_shm(ac, AC_M_MBURST_TXOP, 10000);
	/* clean-room spec 20 §3.1 step 3: M_MIMO_MAXSYM, M_WATCHDOG_8TU */
	brcms_ac_ampdu_shm_init(ac);
	/*
	 * §3.3: chain masks of the frames of the microcode, five classes, by
	 * the chain policy of clean-room spec 17 §2.5 (minimal: chain 0 for CCK, OFDM
	 * and one stream)
	 */
	brcms_ac_chainmask_shm(ac);
	ac_info(ac, "J5-15b-B7: 0x5d4..0x5dc %04x %04x %04x %04x %04x\n",
		brcms_ac_read_shm(ac, AC_M_CHAINMASK),
		brcms_ac_read_shm(ac, AC_M_CHAINMASK + 2),
		brcms_ac_read_shm(ac, AC_M_CHAINMASK + 4),
		brcms_ac_read_shm(ac, AC_M_CHAINMASK + 6),
		brcms_ac_read_shm(ac, AC_M_CHAINMASK + 8));
}

/*
 * §3.4: carrier sense by energy; after the enable and each tune. Masks of
 * a wide channel from clean-room spec 25 §2.6 point 5: M = 0x0F0F (the "cut" variant
 * is not used), D = host flags word 1 bit 0, kept at 0 by this driver as
 * by Apple's (§2.7 point 3). Order in 40 and 80 MHz: 0x6C8, SHM 0x05A,
 * 0x6C6, PHY 0x42; in 20 MHz: 0x6C6, SHM 0x05A, PHY 0x42 (0x6C8 not
 * written).
 */
void brcms_ac_tx_crs(struct brcms_ac *ac, bool log)
{
	const u16 m = 0x0f0f;
	u16 cs = ac->chanspec, sec, prim;
	bool d = ac->host_flags[0] & 0x0001;	/* MHF1 bit 0 */
	u8 sb = AC_CS_SB(cs);

	switch (cs & AC_CS_BW_MASK) {
	case AC_CS_BW_40:
		sec = sb ? 0x0101 : 0x0202;
		prim = d ? (sb ? 0x0202 : 0x0101) : 0x0303;
		break;
	case AC_CS_BW_80:
		sec = (sb & 3) < 2 ? 0x0c0c : 0x0303;
		prim = d ? ((sb & 3) < 2 ? 0x0303 : 0x0c0c) : 0x0f0f;
		break;
	default:
		sec = 0;
		prim = m;
	}
	if (sec) {
		w16(ac, AC_D11_CRS_SEC, sec & m);
		brcms_ac_write_shm(ac, AC_M_CRS_COPY, prim & m);
		w16(ac, AC_D11_CRS_PRIM, prim & m);
	} else {
		w16(ac, AC_D11_CRS_PRIM, m);
		brcms_ac_write_shm(ac, AC_M_CRS_COPY, m);
	}
	/* J7 diagnosis: what was put, and 0x6C6 read back at once */
	ac->ws.crs_put = sec ? prim & m : m;
	ac->ws.crs_sec_put = sec & m;
	ac->ws.crs_after = r16(ac, AC_D11_CRS_PRIM);
	brcms_ac_phy_mod(ac, 0x042, BIT(15), BIT(15));
	if (log)
		ac_info(ac, "J5-15b-B5: channel %u: 0x6c6 %04x, SHM 0x05a %04x, PHY 0x42 bit 15 %u\n",
			AC_CS_CHAN(ac->chanspec), r16(ac, AC_D11_CRS_PRIM),
			brcms_ac_read_shm(ac, AC_M_CRS_COPY),
			!!(brcms_ac_phy_read(ac, 0x042) & BIT(15)));
}

/*
 * J7 diagnosis, each second on a wide channel (d11 registers only): 0x6C6
 * and 0x6C8 compared to what brcms_ac_tx_crs put. Clean-room spec 25 §6 leaves the
 * use the microcode makes of these registers [INCONNU]; a value read at
 * 000f on the primary 48 (21/11) is to be told apart from a write of ours.
 */
void brcms_ac_crs_sample(struct brcms_ac *ac)
{
	u16 p, s;

	if ((ac->chanspec & AC_CS_BW_MASK) == AC_CS_BW_20 || !ac->ws.crs_put)
		return;
	/* J7 correction: never a read of the core stopped or in reset */
	if (!ac->hw_up || !brcms_ac_core_live(ac))
		return;
	p = r16(ac, AC_D11_CRS_PRIM);
	s = r16(ac, AC_D11_CRS_SEC);
	ac->ws.crs_samples++;
	if (p != ac->ws.crs_put) {
		ac->ws.crs_differ++;
		ac->ws.crs_last_differ = p;
	}
	if (s != ac->ws.crs_sec_put) {
		ac->ws.crs_sec_differ++;
		ac->ws.crs_sec_last_differ = s;
	}
}

/*
 * J7 diagnosis, with the statistics line on a wide channel: every value
 * that depends on the rank of the primary (clean-room spec 25 §1.2, §2.3 point 4,
 * §2.6 point 5, §2.7 points 1 and 6), read again long after the tune, to
 * see whether one of them drifts while frames fail.
 */
void brcms_ac_rank_log(struct brcms_ac *ac)
{
	u16 cs = ac->chanspec;
	u8 sb = AC_CS_SB(cs), want164;
	u16 r30f, r164;

	if ((cs & AC_CS_BW_MASK) == AC_CS_BW_20)
		return;
	/*
	 * Correction of 21/11/2026: read back only while the
	 * core runs; once it is stopped, only what was kept in memory.
	 */
	if (!brcms_ac_core_live(ac)) {
		ac_info(ac, "J7-25-R: chanspec %04x (rank %u, primary %u), core stopped: no read; kept: 0x6c6 put %04x (read right after the write %04x), differing in %u of %u samples (last %04x); 0x6c8 put %04x, differing %u (last %04x)\n",
			cs, sb, brcms_ac_cs_primary(cs), ac->ws.crs_put,
			ac->ws.crs_after, ac->ws.crs_differ, ac->ws.crs_samples,
			ac->ws.crs_last_differ, ac->ws.crs_sec_put,
			ac->ws.crs_sec_differ, ac->ws.crs_sec_last_differ);
		return;
	}
	want164 =(cs & AC_CS_BW_MASK) == AC_CS_BW_40 ? !!sb : 0;
	r30f = brcms_ac_phy_read(ac, 0x30f);
	r164 = brcms_ac_phy_read(ac, 0x164);
	ac_info(ac, "J7-25-R: chanspec %04x (rank %u, primary %u): M_CURCHANNEL %04x; PHY 0x30f bits 15:14 %u, 0x164 bit 4 %u (expected %u), 0x042 bit 15 %u: %s; 0x6c6 now %04x put %04x (read right after the write %04x), differing in %u of %u samples (last %04x); 0x6c8 now %04x put %04x, differing %u (last %04x); SHM 0x05a %04x; beacon 0x0ce %04x\n",
		cs, sb, brcms_ac_cs_primary(cs),
		brcms_ac_read_shm(ac, AC_M_CURCHANNEL), r30f >> 14,
		!!(r164 & BIT(4)), want164,
		!!(brcms_ac_phy_read(ac, 0x042) & BIT(15)),
		(r30f >> 14) == (sb & 3) && !!(r164 & BIT(4)) == want164 ?
		"ok" : "DIFFER",
		r16(ac, AC_D11_CRS_PRIM), ac->ws.crs_put, ac->ws.crs_after,
		ac->ws.crs_differ, ac->ws.crs_samples, ac->ws.crs_last_differ,
		r16(ac, AC_D11_CRS_SEC), ac->ws.crs_sec_put,
		ac->ws.crs_sec_differ, ac->ws.crs_sec_last_differ,
		brcms_ac_read_shm(ac, AC_M_CRS_COPY),
		brcms_ac_read_shm(ac, 0x0ce));
}

/* §3.2 step 9, after the enable */
void brcms_ac_tx_mac_up(struct brcms_ac *ac)
{
	w32(ac, AC_D11_RFDISABLEDLY, 10000000);
	brcms_ac_tx_crs(ac, true);
	ac_info(ac, "J5-15b-B6: scratch 6 %u 7 %u, rfdisabledly %u, M_MBURST_TXOP %u\n",
		brcms_ac_read_scr(ac, AC_SCR_SRC_LMT),
		brcms_ac_read_scr(ac, AC_SCR_LRC_LMT),
		r32(ac, AC_D11_RFDISABLEDLY),
		brcms_ac_read_shm(ac, AC_M_MBURST_TXOP));
}

/* A16 (rev. 20/11): 0xA00 read without writing, at the given place */
void brcms_ac_tx_a00_log(struct brcms_ac *ac, const char *when)
{
	ac_info(ac, "J5-15-A16: 0xa00 %s: %04x (bit 0 %u)\n", when,
		r16(ac, AC_D11_TXPREFIX), r16(ac, AC_D11_TXPREFIX) & 1);
}

/*
 * End of the bring-up (clean-room spec 15 §3.7, rev. 20/11): after the core init, the
 * MAC enable and the MAC init of 15b, before any frame of the host. Bit 0
 * of 0xA00 is cleared if set, the other bits kept; from then on every
 * frame carries the 4-byte prefix. With ac_tx_noprefix (A18), and only if
 * bit 0 reads 0, nothing is written and the frames go without prefix.
 */
void brcms_ac_tx_bringup_end(struct brcms_ac *ac)
{
	u16 v = r16(ac, AC_D11_TXPREFIX);

	ac_info(ac, "J5-15-A16: 0xa00 at the end of the bring-up, before any write: %04x (bit 0 %u)\n",
		v, v & AC_TXPREFIX_BYPASS);
	ac->tx_ready = false;
	if (ac_tx_noprefix) {
		if (v & AC_TXPREFIX_BYPASS) {
			ac_err(ac, "J5-15-A18: 0xa00 bit 0 is 1: control test without prefix refused, nothing will be sent\n");
			return;
		}
		ac->tx_pre = 0;
		ac->tx_ready = true;
		ac_info(ac, "J5-15-A18: control test: 0xa00 left as is, frames WITHOUT the prefix\n");
		return;
	}
	if (v & AC_TXPREFIX_BYPASS)
		w16(ac, AC_D11_TXPREFIX, v & ~AC_TXPREFIX_BYPASS);
	ac->tx_pre = AC_TX_PREFIX_LEN;
	ac->tx_ready = true;
	ac_info(ac, "J5-15-A16: 0xa00 %s, read back %04x (expected %04x): frames with the 4-byte prefix\n",
		(v & AC_TXPREFIX_BYPASS) ? "bit 0 cleared" : "bit 0 already 0, not written",
		r16(ac, AC_D11_TXPREFIX), v & ~AC_TXPREFIX_BYPASS);
}

/* ---------------------------------------------------------------------- */
/* Emission test                                                           */
/* ---------------------------------------------------------------------- */

struct ac_mstat {
	u16 txall, txcts, txack, txdnl, txfunfl, txphyerr, rxackucast,
	    rxrsptmout;
};

static void ac_mstat_read(struct brcms_ac *ac, struct ac_mstat *m)
{
	u16 b = AC_M_MACSTAT;

	m->txall = brcms_ac_read_shm(ac, b + MS_TXALL);
	m->txcts = brcms_ac_read_shm(ac, b + MS_TXCTS);
	m->txack = brcms_ac_read_shm(ac, b + MS_TXACK);
	m->txdnl = brcms_ac_read_shm(ac, b + MS_TXDNL);
	m->txfunfl = brcms_ac_read_shm(ac, b + MS_TXFUNFL(AC_TX_FIFO));
	m->txphyerr = brcms_ac_read_shm(ac, b + MS_TXPHYERR);
	m->rxackucast = brcms_ac_read_shm(ac, b + MS_RXACKUCAST);
	m->rxrsptmout = brcms_ac_read_shm(ac, b + MS_RXRSPTMOUT);
}

/*
 * C1 (clean-room spec 16b): power field (+0x0E, bits 8:3) of the twelve rate entries
 * found through the direct maps. Returns true when each is what the driver
 * wrote: 0, or with ac_clm=1 the attenuation of J8 pass 3b (ac->rt_att,
 * an attenuation that can only lower those frames, clean-room spec 16b §2.2). The
 * words are logged with bits 8:3 masked: the attenuation of a rate is not
 * logged (it would give a limit of the country table), only how many
 * entries carry one.
 */
bool brcms_ac_rate_pwr_ok(struct brcms_ac *ac, const char *tag)
{
	/* low nibble of the PLCP SIGNAL: OFDM 6..54, then CCK 1, 2, 5.5, 11 */
	static const u8 nib[12] = { 0xb, 0xf, 0xa, 0xe, 0x9, 0xd, 0x8, 0xc,
				    0xa, 0x4, 0x7, 0xe };
	u16 addr[12], w[12];
	bool ok = true;
	int i, natt = 0;

	for (i = 0; i < 12; i++) {
		addr[i] = 2 * brcms_ac_read_shm(ac, (i < 8 ? AC_M_RT_DIRMAP_A :
						     AC_M_RT_DIRMAP_B) +
						nib[i] * 2);
		w[i] = brcms_ac_read_shm(ac, addr[i] + 0x0e);
		ok &= ((w[i] & 0x01f8) >> 3) == ac->rt_att[i] &&
		      ac->rt_att[i] <= 31;
		natt += ac->rt_att[i] != 0;
		w[i] &= ~0x01f8;
	}
	if (tag || !ok)
		ac_info(ac, "%s: rate entries %03x %03x %03x %03x %03x %03x %03x %03x / %03x %03x %03x %03x, words +0x0e without bits 8:3 %04x %04x %04x %04x %04x %04x %04x %04x / %04x %04x %04x %04x: %s (%d of 12 attenuated by the driver, J8 pass 3b)\n",
			tag ? tag : "safety", addr[0], addr[1], addr[2], addr[3],
			addr[4], addr[5], addr[6], addr[7], addr[8], addr[9],
			addr[10], addr[11], w[0], w[1], w[2], w[3], w[4], w[5],
			w[6], w[7], w[8], w[9], w[10], w[11],
			ok ? (natt ? "power field as written" : "power field 0") :
			"POWER FIELD NOT AS WRITTEN", natt);
	return ok;
}

static void ac_retry_limits(struct brcms_ac *ac, u32 srl, u32 lrl)
{
	brcms_ac_write_scr(ac, AC_SCR_SRC_LMT, srl);
	brcms_ac_write_scr(ac, AC_SCR_LRC_LMT, lrl);
	ac_info(ac, "J5-15-A7: retry limits written %u/%u, read %u/%u\n", srl,
		lrl, brcms_ac_read_scr(ac, AC_SCR_SRC_LMT),
		brcms_ac_read_scr(ac, AC_SCR_LRC_LMT));
}

/* Probe request; returns the length of the 802.11 frame without FCS */
static unsigned int ac_probe_req(struct brcms_ac *ac, u8 *f, const u8 *da,
				 u16 seqctl)
{
	static const u8 r5[] = { 1, 8, 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48,
				 0x60, 0x6c };
	static const u8 r2[] = { 1, 8, 0x82, 0x84, 0x8b, 0x96, 0x0c, 0x12,
				 0x18, 0x24, 50, 4, 0x30, 0x48, 0x60, 0x6c };
	unsigned int n = 24;

	memset(f, 0, 24);
	f[0] = 0x40;				/* management, probe request */
	ether_addr_copy(f + 4, da);
	ether_addr_copy(f + 10, ac->cal.macaddr);
	ether_addr_copy(f + 16, da);
	put_unaligned_le16(seqctl, f + 22);
	f[n++] = 0;				/* SSID, wildcard */
	f[n++] = 0;
	if (ac->band_2g) {
		memcpy(f + n, r2, sizeof(r2));
		n += sizeof(r2);
		f[n++] = 3;			/* DS parameter set */
		f[n++] = 1;
		f[n++] = AC_CS_CHAN(ac->chanspec);
	} else {
		memcpy(f + n, r5, sizeof(r5));
		n += sizeof(r5);
	}
	return n;
}

/* PLCP of an OFDM frame, as brcms_c_compute_ofdm_plcp (clean-room spec 15 §3.3) */
static void ac_ofdm_plcp(u8 *plcp, u8 signal, unsigned int len)
{
	u32 v = signal | (len & 0xfff) << 5;

	memset(plcp, 0, 6);
	plcp[0] = v & 0xff;
	plcp[1] = (v >> 8) & 0xff;
	plcp[2] = (v >> 16) & 0xff;
}

/* Header of buffer i, behind the prefix when there is one (§4.1) */
static u8 *ac_tx_hdr(struct brcms_ac *ac, unsigned int i)
{
	return ac->txbuf + i * AC_TX_BUFSZ + ac->tx_pre;
}

/*
 * Prefix, header (§4.1) and frame into buffer i; returns the length
 * handed to DMA, 4 + 124 + n (§3.3, rev. 20/11).
 */
static unsigned int ac_tx_build(struct brcms_ac *ac, unsigned int i,
				const u8 *da, bool ucast, u16 *fid, u16 *seqctl)
{
	u8 *b = ac->txbuf + i * AC_TX_BUFSZ, *h = ac_tx_hdr(ac, i);
	u8 *f = h + TXH_LEN, *r = h + TXH_RATE0;
	u16 c0 = TXC0_FIRST_FRAG;
	unsigned int flen;

	memset(b, 0, AC_TX_BUFSZ);					/* 1 */
	ac->tx_cnt++;
	*seqctl = ac_tx_hwseq ? 0 : (ac->tx_seq++ & 0xfff) << 4;	/* 3 */
	if (ac_tx_hwseq)
		c0 |= TXC0_HWSEQ;
	if (ucast)
		c0 |= TXC0_EXPECT_ACK;
	flen = ac_probe_req(ac, f, da, *seqctl);
	*fid = ((ac->tx_cnt << 4) << 5 & 0x7fe0) | AC_TX_FIFO;

	put_unaligned_le16(c0, h + TXH_MACCTL0);			/* 2 */
	put_unaligned_le16(TXC1_FIXED_RATE, h + TXH_MACCTL1);
	put_unaligned_le16(ac->chanspec, h + TXH_CHANSPEC);
	h[TXH_HDRLEN] = 24;
	put_unaligned_le16(flen + 4, h + TXH_FRMLEN);
	put_unaligned_le16(*fid, h + TXH_FID);
	put_unaligned_le16(get_unaligned_le16(f + 22), h + TXH_SEQ);

	/* 4: first rate block, OFDM 6 Mb/s, 20 MHz, one chain, power byte 0 */
	put_unaligned_le16(PHYC0_OFDM_FIXED |
			   BIT(PHYC0_CHAIN_SHIFT + min_t(uint, ac_tx_chain, 2)),
			   r + TXR_PHYCTL0);
	put_unaligned_le16(0, r + TXR_PHYCTL1);
	put_unaligned_le16(0, r + TXR_PHYCTL2);
	ac_ofdm_plcp(r + TXR_PLCP, OFDM_6M_SIGNAL, flen + 4);
	put_unaligned_le16(TXR_BWFB_20, r + TXR_BWFB);
	put_unaligned_le16(RATE_6M_500K, r + TXR_RATE);
	put_unaligned_le16(TXR_RTSCTL_LAST, r + TXR_RTSCTL);
	/* 5: Duration left at 0 (single fragment) */
	/* 6: prefix 0x02, 0, 0, 0, last operation on the buffer */
	if (ac->tx_pre)
		b[0] = AC_TX_PREFIX0;
	return ac->tx_pre + TXH_LEN + flen;
}

/* One descriptor for the whole frame (§3.4) */
static void ac_tx_post(struct brcms_ac *ac, unsigned int i, unsigned int len)
{
	struct brcms_ac_dd *d = &ac->txd[AC_TX_FIFO][i];

	d->addrlow = cpu_to_le32(lower_32_bits(ac->txbuf_pa) + i * AC_TX_BUFSZ);
	d->addrhigh = cpu_to_le32(AC_DMA_PCIE_H32);
	d->ctrl2 = cpu_to_le32(len & 0x7fff);
	d->ctrl1 = cpu_to_le32(AC_DD_SOF | AC_DD_EOF | AC_DD_IOC |
			       (i == AC_TX_NDESC - 1 ? AC_DD_EOT : 0));
	wmb();
	ac->txout = (i + 1) % AC_TX_NDESC;
	w32(ac, AC_TX_PTR(AC_TX_FIFO), lower_32_bits(ac->txd_pa[AC_TX_FIFO]) +
	    ac->txout * sizeof(struct brcms_ac_dd));
}

/*
 * Wait for MI_TFS (polled: it is not in the interrupt mask of the
 * listening), then read one status in two packets (§3.5).
 */
static int ac_tx_status(struct brcms_ac *ac, u32 *a, u32 *b, u32 *wait_us)
{
	unsigned int t;
	int i;

	for (t = 0; t < 2000; t++) {
		if (r32(ac, AC_D11_MACINTSTATUS) & AC_MI_TFS)
			break;
		udelay(10);
	}
	*wait_us = t * 10;
	if (t == 2000)
		return -ETIMEDOUT;
	w32(ac, AC_D11_MACINTSTATUS, AC_MI_TFS);
	r32(ac, AC_D11_TSF_TIMERLOW);					/* 1 */
	a[0] = r32(ac, AC_D11_TXSTATUS(0));				/* 2 */
	if (a[0] == 0xffffffff)
		return -ENODEV;
	if (!(a[0] & 1))
		return -ENODATA;
	for (i = 1; i < 4; i++)						/* 3 */
		a[i] = r32(ac, AC_D11_TXSTATUS(i));
	for (i = 0; i < 4; i++)						/* 4 */
		b[i] = r32(ac, AC_D11_TXSTATUS(i));
	return (b[0] & 1) ? 0 : -EIO;
}

static bool ac_tx_dest(struct brcms_ac *ac, u8 *da)
{
	static const u8 absent[ETH_ALEN] = { 0x02, 0x00, 0x00, 0xa1, 0x47, 0x00 };
	struct brcms_ac_bss *best = NULL;
	unsigned int i;

	switch (ac_tx_kind) {
	case 1:
		ether_addr_copy(da, absent);
		return true;
	case 2:
		for (i = 0; i < ac->nbss; i++)
			if ((!best || ac->bss[i].rssi > best->rssi) &&
			    (!ac->bss[i].ds_chan ||
			     ac->bss[i].ds_chan == AC_CS_CHAN(ac->chanspec)))
				best = &ac->bss[i];
		if (!best)
			return false;
		ether_addr_copy(da, best->addr);
		return true;
	default:
		eth_broadcast_addr(da);
		return true;
	}
}

/*
 * A few frames on the current channel, MAC enabled and listening open.
 * Returns the number of frames whose status said "sent".
 */
int brcms_ac_tx_burst(struct brcms_ac *ac)
{
	u8 chan = AC_CS_CHAN(ac->chanspec), da[ETH_ALEN];
	bool ucast = ac_tx_kind == 1 || ac_tx_kind == 2;
	unsigned int cost = ucast ? AC_TX_RETRY_TEST : 1, nf, f, len, i;
	unsigned int posted = 0;
	u32 a[4], b[4], wait, s0, s0_before, err;
	struct ac_mstat m0, m1;
	u16 fid, seqctl, sfid, bfid;
	int ret, sent = 0, tries;
	u8 nb, supr;

	if (!ac_tx_test)
		return 0;
	if (brcms_ac_listen_refuse(ac, AC_LS_TXTEST))	/* J9 pass 8 */
		return 0;
	if (!ac->tx_dma_on || !ac->txbuf) {
		ac_err(ac, "J5: channel %u: no TX ring: nothing sent\n", chan);
		return 0;
	}
	if (!ac->tx_ready) {
		ac_err(ac, "J5: channel %u: 0xa00 not handled (clean-room spec 15 §3.7): nothing sent\n",
		       chan);
		return 0;
	}
	/* C3: loop cut and fixed gain read back, C1: power fields at 0 */
	if (!ac->tx_safe || !brcms_ac_txpwr_check(ac, "J5-16b-C3") ||
	    !brcms_ac_rate_pwr_ok(ac, "J5-16b-C1")) {
		ac_err(ac, "J5: channel %u: safety read-back failed: nothing sent\n",
		       chan);
		return 0;
	}
	if (!ac_tx_dest(ac, da)) {
		ac_info(ac, "J5: channel %u: no neighbour heard: nothing sent\n",
			chan);
		return 0;
	}
	nf = clamp_t(uint, ac_tx_frames, 1, AC_TX_MAX_PER_CHAN);
	if (ucast)
		ac_retry_limits(ac, AC_TX_RETRY_TEST, AC_TX_RETRY_TEST);

	for (f = 0; f < nf; f++) {
		if (ac->tx_emitted + cost > AC_TX_MAX_EMIT) {
			ac_info(ac, "J5: emission budget of %u reached\n",
				AC_TX_MAX_EMIT);
			break;
		}
		if ((ac->txout + 1) % AC_TX_NDESC == ac->txin)
			break;
		ac_mstat_read(ac, &m0);
		i = ac->txout;
		len = ac_tx_build(ac, i, da, ucast, &fid, &seqctl);
		if (!ac->tx_hdr_logged) {				/* C2 */
			u8 *h = ac_tx_hdr(ac, i);

			ac_info(ac, "J5-15-A17: buffer of %u bytes: prefix %*ph (%u bytes), header at byte %u, fid at byte %u\n",
				len, ac->tx_pre ? AC_TX_PREFIX_LEN : 0,
				ac->txbuf + i * AC_TX_BUFSZ, ac->tx_pre, ac->tx_pre,
				ac->tx_pre + TXH_FID);
			ac_info(ac, "J5-16b-C2: header 0x00-0x27 %*ph; PHY word 1 %04x (power byte %u)\n",
				40, h, get_unaligned_le16(h + TXH_RATE0 + TXR_PHYCTL1),
				(get_unaligned_le16(h + TXH_RATE0 + TXR_PHYCTL1) >> 3) & 0xff);
			ac_info(ac, "J5: frame %*ph\n",
				len - ac->tx_pre - TXH_LEN, h + TXH_LEN);
			ac->tx_hdr_logged = true;
		}
		ac->tx_emitted += cost;
		s0_before = r32(ac, AC_TX_STATUS0(AC_TX_FIFO));
		ac_tx_post(ac, i, len);
		posted++;

		ret = ac_tx_status(ac, a, b, &wait);
		if (ret) {
			ac_err(ac, "J5-15-A8: channel %u frame %04x to %pM: no status (%d) after %u us, macintstatus %08x, TX status0 %08x\n",
			       chan, fid, da, ret, wait,
			       r32(ac, AC_D11_MACINTSTATUS),
			       r32(ac, AC_TX_STATUS0(AC_TX_FIFO)));
			break;
		}
		ac_mstat_read(ac, &m1);

		/* §3.5 processing: oldest frame of the ring */
		sfid = a[0] >> 16;
		nb = (a[0] >> 8) & 0x7f;
		supr = (a[0] >> 4) & 0xf;
		tries = (a[2] & 0xff) + ((a[2] >> 16) & 0xff) +
			(a[3] & 0xff) + ((a[3] >> 16) & 0xff);
		s0 = r32(ac, AC_TX_STATUS0(AC_TX_FIFO));
		/*
		 * The test has one frame in flight on FIFO 1: the host retires
		 * it whatever the status names (A19, rev. 20/11), else the ring
		 * drifts; its fid is read behind the prefix (§3.5 step 2).
		 */
		bfid = get_unaligned_le16(ac_tx_hdr(ac, ac->txin) + TXH_FID);
		ac->txin = (ac->txin + 1) % AC_TX_NDESC;
		if ((a[0] & BIT(15)) || (!supr && nb))
			sent++;

		ac_info(ac, "J5-15-A8: channel %u frame %04x seq %u to %pM: status after %u us: %08x %08x %08x %08x / %08x %08x %08x %08x\n",
			chan, fid, seqctl >> 4, da, wait, a[0], a[1], a[2],
			a[3], b[0], b[1], b[2], b[3]);
		ac_info(ac, "J5-15-A8: fid %04x (%s), frames %u, ack %u, suppress %u, seq %04x, PHY error %02x, tries %u (blocks %u %u %u %u), RTS tries %u; 0x170 after: bit 0 %u\n",
			sfid, sfid == fid ? "same" : "DIFFERENT", nb,
			!!(a[0] & BIT(15)), supr, a[1] & 0xffff,
			(a[1] >> 16) & 0xff, tries, a[2] & 0xff,
			(a[2] >> 16) & 0xff, a[3] & 0xff, (a[3] >> 16) & 0xff,
			(b[0] >> 16) & 0xff, r32(ac, AC_D11_TXSTATUS(0)) & 1);
		ac_info(ac, "J5-15-A13: TX status0 %08x: descriptor %04x, expected %04x; fid of the retired buffer %04x (%s)\n",
			s0, s0 & AC_XS0_CD_MASK,
			(lower_32_bits(ac->txd_pa[AC_TX_FIFO]) +
			 ac->txout * (u32)sizeof(struct brcms_ac_dd)) &
			AC_XS0_CD_MASK, bfid,
			bfid == sfid ? "same as the status" : "NOT the status");
		if (sfid != fid)
			ac_info(ac, "J5-15-A19: status fid %04x (%s, FIFO %u) is not the frame: retired by the host from ring %d; status0 %08x before the post, %08x after the status\n",
				sfid, sfid ? "foreign" : "null", sfid & 7,
				AC_TX_FIFO, s0_before, s0);
		ac_info(ac, "J5-15b-B9: txallfrm +%u, txdnlfrm +%u, txackfrm +%u, txctsfrm +%u, rxackucast +%u, rxrsptmout +%u; B10: txphyerr +%u, txfunfl[%d] +%u\n",
			(u16)(m1.txall - m0.txall), (u16)(m1.txdnl - m0.txdnl),
			(u16)(m1.txack - m0.txack), (u16)(m1.txcts - m0.txcts),
			(u16)(m1.rxackucast - m0.rxackucast),
			(u16)(m1.rxrsptmout - m0.rxrsptmout),
			(u16)(m1.txphyerr - m0.txphyerr), AC_TX_FIFO,
			(u16)(m1.txfunfl - m0.txfunfl));

		err = r32(ac, AC_D11_INTSTATUS(AC_TX_FIFO)) & AC_I_ERRORS;
		if (err) {
			w32(ac, AC_D11_INTSTATUS(AC_TX_FIFO), err);
			ac_err(ac, "J5-15-A15: FIFO %d error status %04x: burst stopped\n",
			       AC_TX_FIFO, err);
			break;
		}
		if (sfid != fid)
			break;
		msleep(20);
	}

	if (ucast)
		ac_retry_limits(ac, AC_RETRY_SHORT_DEF, AC_RETRY_LONG_DEF);
	/* A7 (clean-room spec 16), C4 (clean-room spec 16b): nothing rewrote the gain or the fields */
	if (!brcms_ac_txpwr_check(ac, "J5-16-A7/16b-C4") |
	    !brcms_ac_rate_pwr_ok(ac, "J5-16b-C4")) {
		ac_err(ac, "J5: gain, loop or power fields changed during the burst: test stopped\n");
		ac->tx_safe = false;
	}
	ac_info(ac, "J5: channel %u: %d of %u frames sent (prefix %u bytes); %u of %u emissions used\n",
		chan, sent, posted, ac->tx_pre, ac->tx_emitted, AC_TX_MAX_EMIT);
	return sent;
}

bool brcms_ac_tx_wanted(void)
{
	return ac_tx_test;
}
