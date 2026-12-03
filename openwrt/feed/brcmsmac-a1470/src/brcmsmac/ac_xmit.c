// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: transmission of the frames of mac80211 on the d11 core
 * rev 42 with the microcode 840.1.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 17: 124-byte header for any
 *    CCK, OFDM or HT20 rate, chains, RTS/CTS, frame ID, queue;
 *  - clean-room spec 15 (§3.3 to §3.6, §4.1, §4.2): prefix, rings, status;
 *  - clean-room spec 15b (§3.2, §3.3, §3.5 to §3.8): chain masks of
 *    the microcode, EDCF blocks, pending counts, flush;
 *  - clean-room spec 18 (§3.7, §3.8): addresses, slot, retry limits;
 *  - clean-room spec 20 (§3.3 to §3.9, §4.1, §4.2): bit 6 and final block of an
 *    aggregatable frame, epoch bit of the prefix, status of an aggregate;
 *  - project decisions for the mac80211 step: minimal chain policy, power
 *    byte 0, frames refused when a safety read-back differs;
 *  - correction of 21/11/2026: the main rate and the
 *    fallbacks of mac80211 in the rate blocks (clean-room specs 17 §3.1 to §3.4 and
 *    26 §2.8), ac_tx_rates of them at most; a frame with one block keeps
 *    the fixed-rate form (tries in the low byte of A3, success in A1 bit
 *    15).
 *
 * A frame goes out as one DMA descriptor: the 4-byte prefix and the header
 * are pushed into the headroom of the skb (AC_TX_HDR_ROOM), the whole is
 * mapped and posted on the FIFO of its access category.
 */

#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>
#include <net/mac80211.h>

#include "ac.h"
#include "ac_bfx.h"
#include "ac_txpushx.h"
#include "rate.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define r16(ac, a)		bcma_read16((ac)->core, a)
#define w16(ac, a, v)		bcma_write16((ac)->core, a, v)
#define r32(ac, a)		bcma_read32((ac)->core, a)
#define w32(ac, a, v)		bcma_write32((ac)->core, a, v)

/*
 * Chain policy (clean-room spec 17 §2.5; project decision of 20/11/2026):
 * 0 = minimal, as many chains as streams, the default;
 * 1 = all chains, only with ac_chain_policy_allow=1, and not before the
 * radiated power is measured (M4); -1 = automatic, not written (it needs
 * the per-rate powers of J8): refused.
 */
static int ac_chain_policy;
module_param(ac_chain_policy, int, 0444);
MODULE_PARM_DESC(ac_chain_policy,
		 "AC cores: TX chain policy, 0 minimal (default), 1 all chains (needs ac_chain_policy_allow=1), -1 automatic (refused for now)");
static bool ac_chain_policy_allow;
module_param(ac_chain_policy_allow, bool, 0444);
MODULE_PARM_DESC(ac_chain_policy_allow,
		 "AC cores: allow a chain policy other than the minimal one");

/*
 * Clean-room spec 19 §3.8: in access point mode, frames that mac80211 marks
 * SEND_AFTER_DTIM go to FIFO 4, which the microcode holds until the DTIM
 * beacon. Whether it does so with MCTL_DISCARD_PMQ kept (way A) is
 * question 8 of the spec: ac_bcmc_fifo=0 sends them on their usual FIFO.
 */
static bool ac_bcmc_fifo = true;
module_param(ac_bcmc_fifo, bool, 0644);
MODULE_PARM_DESC(ac_bcmc_fifo,
		 "AC cores, access point: broadcast after the DTIM on FIFO 4 (clean-room spec 19 §3.8); 0 = usual FIFO");

/*
 * Correction of 21/11/2026: rate blocks of a frame (clean-room spec 17
 * §3.1, §3.2; clean-room spec 26 §2.8). The main rate and the fallbacks of the series
 * mac80211 gives (control.rates[]), one block each, at most this many: 1 =
 * one block, the fixed-rate form of J5 to J7 pass 2, for comparison; 2 =
 * main rate and one fallback, whose counts are in A3 (clean-room spec 20 §4.2); 3 and
 * 4 read blocks 2 and 3 in A4, a reading that is only [DÉDUIT] (clean-room spec 17
 * §3.4, essay C8). Read once, at the registration (hw->max_rates).
 */
static uint ac_tx_rates = 2;
module_param(ac_tx_rates, uint, 0444);
MODULE_PARM_DESC(ac_tx_rates,
		 "AC cores: rate blocks per frame, main rate and fallbacks of mac80211 (1 = one rate, as before; default 2; at most 4)");

#define AC_TX_NBLK		4	/* rate blocks of the header */
#define AC_TX_BLK_LEN		0x14	/* 20 bytes each (clean-room spec 15 §4.1) */

unsigned int brcms_ac_tx_rates(void)
{
	return clamp_t(uint, ac_tx_rates, 1, AC_TX_NBLK);
}

/* Registers and shared memory (clean-room specs 15 §1, 15b §1, 18 §1) */
#define AC_M_BCMC_FID		0x0a8	/* clean-room spec 19 §1.5 */
#define AC_BCMC_FIFO		4	/* TX_BCMC_FIFO */
#define AC_TX_CTL(n)		(AC_D11_DMA64_BASE + 0x40 * (n))
#define AC_TX_PTR(n)		(AC_TX_CTL(n) + 0x04)
#define AC_D11_TXSTATUS(i)	(0x170 + 4 * (i))
#define AC_D11_IFS_CTL_EDCF	0x0004		/* IFS_USEEDCF */

#define AC_DD_SOF		0x80000000
#define AC_DD_EOF		0x40000000
#define AC_DD_IOC		0x20000000
#define AC_DD_EOT		0x10000000
#define AC_DMA_PCIE_H32		0x80000000

#define AC_M_RT_DIRMAP_A	0x1c0
#define AC_M_RT_BBRSMAP_A	0x1e0
#define AC_M_RT_DIRMAP_B	0x200
#define AC_M_RT_BBRSMAP_B	0x220
#define AC_M_EDCF_QINFO		0x240
#define AC_M_AC_TXLMT		0x300
#define AC_M_CHAINMASK		0x5d4
#define AC_SCR_CWMIN		3
#define AC_SCR_CWMAX		4

/* Transmit header (clean-room spec 15 §4.1) */
#define TXH_LEN			124
#define TXH_MACCTL0		0x02
#define TXH_MACCTL1		0x04
#define TXH_CHANSPEC		0x06
#define TXH_HDRLEN		0x08
#define TXH_FRMLEN		0x0a
#define TXH_FID			0x0c
#define TXH_SEQ			0x0e
#define TXH_RATE0		0x14
#define TXH_AMPDU_MAXN		0x66	/* clean-room spec 20 §4.1: 0x66, 0x67 */
#define TXH_AMPDU_DUR		0x68	/* duration and density */
#define TXH_AMPDU_WIN		0x6a	/* window - 1 */
#define TXR_PHYCTL0		0x00
#define TXR_PHYCTL1		0x02
#define TXR_PHYCTL2		0x04
#define TXR_PLCP		0x06
#define TXR_BWFB		0x0c
#define TXR_RATE		0x0e
#define TXR_RTSCTL		0x10

#define TXC0_EXPECT_ACK		0x0080
#define TXC0_IGNOREPMQ		0x0200	/* bit 9 (clean-room spec 19 §3.8) */
#define TXC0_FIRST_FRAG		0x4000
#define TXC1_FIXED_RATE		0x0002
#define PHYC0_ALWAYS		0x0004
#define PHYC0_SHORT_HDR		0x0010
#define PHYC0_CHAIN_SHIFT	6
#define RTSC_OFDM		0x0001
#define RTSC_RTS		0x0004
#define RTSC_CTS		0x0008
#define RTSC_SHORT		0x0010
#define RTSC_LAST		0x0020
#define TXR_BWFB_20		0x00c0

/* low nibble of the PLCP code, OFDM 6..54 Mb/s by rank (clean-room spec 17 §3.5) */
static const u8 ac_ofdm_code[8] = { 0xb, 0xf, 0xa, 0xe, 0x9, 0xd, 0x8, 0xc };
static const u8 ac_ofdm_r500[8] = { 12, 18, 24, 36, 48, 72, 96, 108 };
static const u8 ac_cck_r500[4] = { 2, 4, 11, 22 };

/* A rate of a block: family, rank in it or MCS, 500 kb/s value */
struct ac_rate {
	u8 type;		/* 0 CCK, 1 OFDM, 2 HT, 3 VHT (clean-room spec 17 §2.1, 26 §2.1) */
	u8 rank;		/* CCK 0..3, OFDM 0..7, HT: MCS, VHT: MCS 0..9 */
	u8 nss;			/* VHT: spatial streams, 1..3 */
	u8 r500;		/* CCK, OFDM */
	bool sgi;
	bool ldpc;		/* HT, VHT: LDPC coding (clean-room spec 26 §2.5) */
	bool shortpre;
	u8 bw;			/* width of the frame: 0 = 20, 1 = 40, 2 = 80 MHz (25 §2.7) */
	/* J9 pass 4 (clean-room spec 37): STBC, beamformed, link, their power byte */
	bool stbc, bf;
	u8 link, xatt;
};

/*
 * Modulation and coding of the MCS 0 to 9 (802.11 standard, clean-room spec 26 §4):
 * coded bits per subcarrier, then numerator and denominator of the rate.
 */
static const u8 ac_mcs_mod[10][3] = {
	{ 1, 1, 2 }, { 2, 1, 2 }, { 2, 3, 4 }, { 4, 1, 2 }, { 4, 3, 4 },
	{ 6, 2, 3 }, { 6, 3, 4 }, { 6, 5, 6 }, { 8, 3, 4 }, { 8, 5, 6 },
};

/* Data subcarriers of 20, 40, 80 MHz (clean-room spec 26 §2.4) */
static const u16 ac_nsd[3] = { 52, 108, 234 };

/*
 * Rate field of a block (+0x0E), clean-room spec 26 §2.4: nominal rate in kb/s
 * divided by 500. Q = Nsd x bits x num x nss / den; long guard: Q x 250
 * kb/s, short: (Q x 2500 + 4) / 9.
 */
static u16 ac_nominal_r500(u8 mcs, u8 nss, u8 bw, bool sgi)
{
	u32 q, kbps;

	if (mcs > 9 || bw > 2)
		return 0;
	q = (u32)ac_nsd[bw] * ac_mcs_mod[mcs][0] * ac_mcs_mod[mcs][1] * nss /
	    ac_mcs_mod[mcs][2];
	kbps = sgi ? (q * 2500 + 4) / 9 : q * 250;
	return kbps / 500;
}

static int ac_rank(const u8 *t, int n, u8 r500)
{
	int i;

	for (i = 0; i < n; i++)
		if (t[i] == r500)
			return i;
	return -1;
}

static int ac_legacy(u8 r500, struct ac_rate *r)
{
	int k = ac_rank(ac_cck_r500, 4, r500);

	r->r500 = r500;
	if (k >= 0) {
		r->type = 0;
		r->rank = k;
		return 0;
	}
	k = ac_rank(ac_ofdm_r500, 8, r500);
	if (k < 0)
		return -EINVAL;
	r->type = 1;
	r->rank = k;
	return 0;
}

/* ---------------------------------------------------------------------- */
/* Chains (clean-room spec 17 §2.5, clean-room spec 15b §3.3)                                    */
/* ---------------------------------------------------------------------- */

static int ac_policy(void)
{
	if (ac_chain_policy == 1 && ac_chain_policy_allow)
		return 1;
	return 0;
}

bool brcms_ac_chain_policy_ok(struct brcms_ac *ac)
{
	if (ac_chain_policy != 0 && ac_policy() != ac_chain_policy)
		ac_err(ac, "chain policy %d refused (minimal only, or all chains with ac_chain_policy_allow=1): minimal used\n",
		       ac_chain_policy);
	ac_info(ac, "J6-17: chain policy %s\n",
		ac_policy() ? "ALL CHAINS" : "minimal (as many chains as streams)");
	return ac_policy() == ac_chain_policy;
}

/*
 * Mask of the chains for nss streams: the lowest chains in service. Clean-room spec
 * 28b §3.4 step 5: the masks by class are made again among the chains in
 * service (one chain = chain 0; two = chains 0 and 2 with chain 1 out). A
 * class with more streams than chains in service (the three-stream word of
 * clean-room spec 15b §3.3) gets every chain in service; no frame uses it then, its
 * rate being brought down first (ac_rate_bound). Gains and multipliers are
 * never touched here.
 */
static u8 ac_chains(struct brcms_ac *ac, int nss)
{
	u8 avail = brcms_ac_tx_inservice(ac), m = 0;
	int c;

	if (!avail)
		avail = 1;
	if (ac_policy() == 1)
		return avail;
	for (c = 0; c < AC_NCHAIN && nss > 0; c++)
		if (avail & BIT(c)) {
			m |= BIT(c);
			nss--;
		}
	return m;
}

/* Five words from 0x5D4: CCK, OFDM, one, two, three streams (15b §3.3) */
static const u8 ac_cm_nss[5] = { 1, 1, 1, 2, 3 };

void brcms_ac_chainmask_shm(struct brcms_ac *ac)
{
	int i;

	for (i = 0; i < 5; i++)
		brcms_ac_write_shm(ac, AC_M_CHAINMASK + 2 * i,
				   ac_chains(ac, ac_cm_nss[i]) & 0xf);
}

/* D15 of clean-room spec 19: the five words as written above, and 0x5DE at 0 */
bool brcms_ac_chainmask_ok(struct brcms_ac *ac, u16 *w)
{
	bool ok = true;
	int i;

	for (i = 0; i < 6; i++) {
		w[i] = brcms_ac_read_shm(ac, AC_M_CHAINMASK + 2 * i);
		ok &= w[i] == (i < 5 ? ac_chains(ac, ac_cm_nss[i]) & 0xf : 0);
	}
	return ok;
}

u8 brcms_ac_chains1(struct brcms_ac *ac)
{
	return ac_chains(ac, 1);
}

/* ---------------------------------------------------------------------- */
/* Rate blocks (clean-room spec 17 §2, §3.1, §3.5)                                    */
/* ---------------------------------------------------------------------- */

/* PLCP of an OFDM rate, as brcms_c_compute_ofdm_plcp (clean-room spec 15 §3.3) */
static void ac_plcp_ofdm(u8 *p, u8 code, unsigned int len)
{
	u32 v = code | (len & 0xfff) << 5;

	p[0] = v & 0xff;
	p[1] = (v >> 8) & 0xff;
	p[2] = (v >> 16) & 0xff;
}

/* PLCP of a CCK rate, as brcms_c_cck_plcp_set (clean-room spec 17 §2.4) */
static void ac_plcp_cck(u8 *p, u8 r500, unsigned int len)
{
	unsigned int dur;
	u8 service = 0x04;

	switch (r500) {
	case 2:
		dur = 8 * len;
		break;
	case 4:
		dur = 4 * len;
		break;
	case 11:
		dur = DIV_ROUND_UP(16 * len, 11);
		break;
	default:
		dur = DIV_ROUND_UP(8 * len, 11);
		if (11 * dur - 8 * len >= 8)
			service |= 0x80;
		break;
	}
	p[0] = r500 * 5;	/* 100 kb/s units */
	p[1] = service;
	put_unaligned_le16(dur, p + 2);
}

/*
 * PLCP of an HT rate, as brcms_c_compute_mimo_plcp (clean-room spec 17 §2.4, clean-room spec 26
 * §2.3): bit 7 of byte 0 in 40 MHz; byte 3 0x07, + 0x40 in LDPC, + 0x80
 * with the short guard interval.
 */
static void ac_plcp_ht(u8 *p, u8 mcs, bool sgi, bool is40, bool ldpc,
		       unsigned int len)
{
	p[0] = mcs | (is40 ? 0x80 : 0);		/* bit 7: 40 MHz */
	put_unaligned_le16(len, p + 1);
	p[3] = 0x07 | (ldpc ? 0x40 : 0) | (sgi ? 0x80 : 0);
}

/*
 * PLCP of a VHT rate (clean-room spec 26 §2.2): VHT-SIG-A1 in bytes 0 to 2, VHT-SIG-A2
 * in bytes 3 and 4, byte 5 nul; no length. Group ID 0 for a frame to an
 * access point (to DS 1, from DS 0), 63 otherwise; partial AID 0; reserved
 * bits at 1; no STBC, no beamforming; the ambiguity and LDPC extra symbol
 * bits are left to the PHY (0).
 */
static void ac_plcp_vht(u8 *p, const struct ac_rate *r, __le16 fc)
{
	u8 gid = (ieee80211_has_tods(fc) && !ieee80211_has_fromds(fc)) ? 0 : 63;
	u8 nsts = r->nss - 1;

	p[0] = (r->bw & 3) | 0x04 | (gid & 0x0f) << 4;
	p[1] = (gid >> 4) | (nsts & 7) << 2;
	p[2] = 0x80;
	p[3] = (r->sgi ? 0x01 : 0) | (r->ldpc ? 0x04 : 0) | (r->rank & 0xf) << 4;
	p[4] = 0x02;
	p[5] = 0;
}

/* C2 of clean-room spec 28b: a block never has more streams or chains than in service */
static u8 ac_chains_blk(struct brcms_ac *ac, int nss)
{
	u8 m = ac_chains(ac, nss), in = brcms_ac_tx_inservice(ac);

	if (nss > hweight8(in))
		ac->temp.c2_wide++;
	if (m & ~in)
		ac->temp.c2_outside++;
	return m;
}

/*
 * J8 pass 3b: attenuation of the block (clean-room spec 16b §2.1), half dB, from the
 * rate code of its family, chains (bits 9:6 of the first PHY word),
 * streams and width (ac_clm.c); 0 without ac_clm=1 or without the table
 * for the channel. Block 0 (main rate) feeds the counters.
 */
static u8 ac_block_att(struct brcms_ac *ac, const struct ac_rate *r, u16 p0,
		       bool first)
{
	u8 nch = hweight8((p0 >> PHYC0_CHAIN_SHIFT) & 0xf);
	u8 nss = r->type == 3 ? r->nss : r->type == 2 ? r->rank / 8 + 1 : 1;
	u8 rank = r->type == 2 ? r->rank % 8 : r->rank;

	return brcms_ac_clm_att(ac, r->type, nch, nss, rank, r->bw, first);
}

/*
 * force (J8 pass 3c, test frames of ac_pwrtest.c only, else -1): power byte
 * asked by the test, never below the attenuation of the rate (it can only
 * lower the frame).
 */
static void ac_block(struct brcms_ac *ac, u8 *b, const struct ac_rate *r,
		     unsigned int len, u16 rtsctl, __le16 fc, bool first,
		     int force)
{
	u16 p0, p1, p2 = r->rank & 0x3f, rate;
	u8 att;

	switch (r->type) {
	case 3:
		/* clean-room spec 26 §2.1: type 3, mixed mode (bit 4 at 0), chains of nss */
		p0 = 3 | ac_chains_blk(ac, r->nss) << PHYC0_CHAIN_SHIFT;
		p2 = (r->rank & 0xf) | ((r->nss - 1) & 3) << 4;
		ac_plcp_vht(b + TXR_PLCP, r, fc);
		rate = ac_nominal_r500(r->rank, r->nss, r->bw, r->sgi);
		break;
	case 2:
		p0 = 2 | ac_chains_blk(ac, r->rank / 8 + 1) << PHYC0_CHAIN_SHIFT;
		ac_plcp_ht(b + TXR_PLCP, r->rank, r->sgi, r->bw, r->ldpc, len);
		/*
		 * nominal rate of the block in kb/s / 500, 10/9 with the short
		 * guard interval (§2.6), at the width of the frame
		 */
		rate = mcs_2_rate(r->rank, r->bw, r->sgi) / 500;
		break;
	case 0:
		p0 = 0 | (r->shortpre ? PHYC0_SHORT_HDR : 0) |
		     ac_chains(ac, 1) << PHYC0_CHAIN_SHIFT;
		ac_plcp_cck(b + TXR_PLCP, r->r500, len);
		rate = r->r500;
		break;
	default:
		p0 = 1 | ac_chains(ac, 1) << PHYC0_CHAIN_SHIFT;
		ac_plcp_ofdm(b + TXR_PLCP, ac_ofdm_code[r->rank], len);
		rate = r->r500;
		break;
	}
	/*
	 * Clean-room spec 25 §2.7: width of the frame in bits 15:14 of the first word;
	 * position of the primary in bits 2:0 of the second = side band of
	 * the channel shifted right by the width code of the frame. Power
	 * byte (bits 10:3): the attenuation of J8 pass 3b, 0 without it
	 * (clean-room spec 16b §2.1: unsigned, half dB, at most 31; it can only lower
	 * the frame). Fallback width field kept at 0x00C0 (D = 0).
	 */
	p0 |= (u16)r->bw << 14;
	p1 = (AC_CS_SB(ac->chanspec) >> r->bw) & 7;
	att = ac_block_att(ac, r, p0, first);
	if (force >= 0)
		att = max_t(u8, att, min(force, 31));
	p1 |= (u16)(att & 0x1f) << 3;
	put_unaligned_le16(p0 | PHYC0_ALWAYS, b + TXR_PHYCTL0);	/* §2.1 */
	put_unaligned_le16(p1, b + TXR_PHYCTL1);	/* §2.2, 16b §2.1 */
	put_unaligned_le16(p2, b + TXR_PHYCTL2);	/* §2.3, 26 §2.1 */
	put_unaligned_le16(TXR_BWFB_20, b + TXR_BWFB);			/* §2.6 */
	put_unaligned_le16(rate, b + TXR_RATE);
	put_unaligned_le16(rtsctl, b + TXR_RTSCTL);			/* §3.5 */
	/*
	 * J9 pass 4 (clean-room spec 37 §1.3): a beamformed block goes on every chain in
	 * service with the attenuation a1; an STBC block on the chains of the
	 * class "two streams" with the attenuation of its STBC code. The
	 * fallback width field stays 0x00C0 (clean-room spec 25 §2.7, D = 0): its bit 8
	 * is never set.
	 */
	if (r->bf)
		brcms_ac_bfx_bf(b, r->type, r->type == 3 ? r->nss : r->rank / 8 + 1,
				brcms_ac_tx_inservice(ac), r->link, r->xatt);
	else if (r->stbc)
		brcms_ac_bfx_stbc(b, r->type, ac_chains_blk(ac, 2), r->xatt);
	/* J8 pass 7, log only: chains of the main block, as finally put */
	if (first)
		brcms_ac_loop_blk(ac, (get_unaligned_le16(b + TXR_PHYCTL0) >>
				       PHYC0_CHAIN_SHIFT) & 7);
}

/* Spatial streams of an HT or VHT rate, 1 otherwise */
static u8 ac_rate_nss(const struct ac_rate *r)
{
	return r->type == 3 ? r->nss : r->type == 2 ? r->rank / 8 + 1 : 1;
}

/* Peer announces the reception of STBC for the family of the rate (§3.1) */
static bool ac_peer_rx_stbc(struct ieee80211_sta *sta, u8 type)
{
	u32 v;

	if (type == 3) {
		v = (sta->deflink.vht_cap.cap & IEEE80211_VHT_CAP_RXSTBC_MASK) >>
		    IEEE80211_VHT_CAP_RXSTBC_SHIFT;
		return sta->deflink.vht_cap.vht_supported && v >= 1 && v <= 4;
	}
	return sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_RX_STBC;
}

static void ac_bf_cnt_att(struct brcms_ac *ac, int a, bool nolim, bool first,
			  enum brcms_ac_bfc notbl, enum brcms_ac_bfc nl,
			  enum brcms_ac_bfc ex)
{
	if (!first)
		return;
	brcms_ac_bf_cnt(ac, a == -1 ? notbl : a == -3 ? ex : nl);
}

/*
 * J9 pass 4: STBC (clean-room spec 37 §3.1, §3.2) and beamforming (§3.6) of a block,
 * after its width, guard, LDPC and fold; never on a test frame of
 * ac_pwrtest.c, a group frame or without a peer. Power: the attenuation of
 * the STBC code at two chains, or of the beamforming code at three chains
 * (a1), each never below that of the ordinary code the frame would have
 * (one stream on its chains for STBC; the same streams on three chains for
 * beamforming); a code without a limit, excluded, or no table in service:
 * the function is not used for the block. g = 0 in the gain test.
 */
static void ac_bf_decide(struct brcms_ac *ac, struct ieee80211_sta *sta,
			 bool bcmc, int pt_att, struct ac_rate *r, bool first)
{
	u8 nss = ac_rate_nss(r), mcs = r->type == 2 ? r->rank % 8 : r->rank;
	u8 nch0, a0;
	int a, a1, o3, link;
	bool nl, nl3;

	r->stbc = false;
	r->bf = false;
	if (r->type < 2 || pt_att >= 0 || !sta || bcmc)
		return;
	nch0 = hweight8(ac_chains(ac, nss));
	a0 = brcms_ac_clm_att(ac, r->type, nch0, nss, mcs, r->bw, false);
	if (brcms_ac_stbc_tx() && nss == 1 && brcms_ac_tx_nss(ac) >= 2) {
		if (!ac_peer_rx_stbc(sta, r->type)) {
			if (first)
				brcms_ac_bf_cnt(ac, AC_BFC_STBC_PEER);
		} else {
			a = brcms_ac_clm_code_att(ac, 44 + mcs, r->bw, &nl);
			if (a < 0 || nl) {
				ac_bf_cnt_att(ac, a, nl, first, AC_BFC_STBC_NOTBL,
					      AC_BFC_STBC_NOLIM, AC_BFC_STBC_EXCL);
			} else {
				if (a < a0) {
					a = a0;
					if (first)
						brcms_ac_bf_cnt(ac, AC_BFC_STBC_RAISED);
				}
				r->stbc = true;
				r->xatt = a;
				nch0 = hweight8(ac_chains(ac, 2));
				a0 = a;
			}
		}
	}
	link = brcms_ac_bf_tx_link(ac, sta);
	if (link < 0)
		return;
	if (!brcms_ac_bfx_rate_ok(r->type, nss)) {
		if (first)
			brcms_ac_bf_cnt(ac, AC_BFC_BF_RATE);
		return;
	}
	if (brcms_ac_tx_nss(ac) != 3) {
		if (first)
			brcms_ac_bf_cnt(ac, AC_BFC_BF_CHAINS);
		return;
	}
	a1 = brcms_ac_clm_code_att(ac, (nss == 1 ? 150 : 160) + mcs, r->bw, &nl);
	if (a1 < 0 || nl) {
		ac_bf_cnt_att(ac, a1, nl, first, AC_BFC_BF_NOTBL, AC_BFC_BF_NOLIM,
			      AC_BFC_BF_EXCL);
		return;
	}
	o3 = brcms_ac_clm_code_att(ac, (nss == 1 ? 76 : 96) + mcs, r->bw, &nl3);
	if (o3 == -3 || o3 == -1) {
		ac_bf_cnt_att(ac, o3, false, first, AC_BFC_BF_NOTBL,
			      AC_BFC_BF_NOLIM, AC_BFC_BF_EXCL);
		return;
	}
	if (o3 > a1) {
		a1 = o3;
		if (first)
			brcms_ac_bf_cnt(ac, AC_BFC_BF_RAISED);
	}
	if (!brcms_ac_bfx_keep(nch0, 3, a0, a1)) {
		if (first)
			brcms_ac_bf_cnt(ac, AC_BFC_BF_GAIN);
		return;
	}
	if (!(sta->deflink.vht_cap.cap & (IEEE80211_VHT_CAP_SU_BEAMFORMEE_CAPABLE |
					  IEEE80211_VHT_CAP_MU_BEAMFORMEE_CAPABLE))) {
		brcms_ac_bf_cnt(ac, AC_BFC_BAD);	/* never: the link needs it */
		return;
	}
	r->stbc = false;
	r->bf = true;
	r->link = link;
	r->xatt = a1;
}

/*
 * PLCP (6 bytes, the unused ones at 0) and first and third PHY control
 * words of a CCK or OFDM rate in 20 MHz, long preamble, one chain by the
 * policy: what the frames of the microcode carry (clean-room spec 19 §3.4, §3.7).
 * Returns the family (0 CCK, 1 OFDM) or -EINVAL.
 */
int brcms_ac_legacy_phy(struct brcms_ac *ac, u8 r500, unsigned int len,
			u8 *plcp, u16 *pc0, u16 *pc2)
{
	struct ac_rate r;

	if (ac_legacy(r500, &r))
		return -EINVAL;
	memset(plcp, 0, 6);
	if (r.type == 0)
		ac_plcp_cck(plcp, r500, len);
	else
		ac_plcp_ofdm(plcp, ac_ofdm_code[r.rank], len);
	*pc0 = r.type | PHYC0_ALWAYS | ac_chains(ac, 1) << PHYC0_CHAIN_SHIFT;
	*pc2 = r.rank & 0x3f;
	return r.type;
}

static u8 ac_plcp_nibble(u8 r500);
static bool ac_is_ofdm(u8 r500);

/* Byte address of the rate entry, through the direct maps (15 §3.6) */
u16 brcms_ac_rate_entry(struct brcms_ac *ac, u8 r500)
{
	return 2 * brcms_ac_read_shm(ac, (ac_is_ofdm(r500) ? AC_M_RT_DIRMAP_A :
					  AC_M_RT_DIRMAP_B) +
				     ac_plcp_nibble(r500) * 2);
}

/*
 * J8 pass 3b: attenuation of a classic rate sent by the microcode (beacon,
 * acks, CTS): 20 MHz class, chains of the CCK or OFDM word of 0x5D4 (one
 * by the minimal policy). 0 without ac_clm=1 or the table for the channel.
 */
static u8 ac_legacy_att_cls(struct brcms_ac *ac, u8 r500, u8 cls)
{
	struct ac_rate r;

	if (ac_legacy(r500, &r))
		return 0;
	return brcms_ac_clm_att(ac, r.type, hweight8(ac_chains(ac, 1)), 1,
				r.rank, cls, false);
}

u8 brcms_ac_legacy_att(struct brcms_ac *ac, u8 r500)
{
	return ac_legacy_att_cls(ac, r500, 0);
}

/*
 * J8 pass 3b, clean-room spec 16b §3.1 step 4 and §2.2: bits 8:3 of the word +0x0E of
 * the twelve classic rate entries replaced by the attenuation of the rate,
 * the other bits kept (read, mask 0x01F8, write). Kept in ac->rt_att[] for
 * the safety read-back (brcms_ac_rate_pwr_ok). Same order as that one:
 * OFDM 6 to 54, then CCK 1, 2, 5.5, 11. Core clocked.
 *
 * Pass 3c (clean-room spec 32 §3.2, as revised in clean-room spec 16b): the CCK entries take the
 * class of 20 MHz; the OFDM entries the larger of the classes of 20 MHz and
 * of the full width of the channel, so that neither form of an ack (20 MHz
 * or duplicated) is above the target of its code. In 20 MHz, unchanged.
 */
void brcms_ac_rate_att_write(struct brcms_ac *ac)
{
	static const u8 rt[12] = { 12, 18, 24, 36, 48, 72, 96, 108,
				   2, 4, 11, 22 };
	int full = brcms_ac_cs_bw(ac->chanspec) - AC_BW_20;
	u16 a, w;
	u8 v;
	int i;

	if (full < 0 || full > 2)
		full = 0;
	for (i = 0; i < 12; i++) {
		v = brcms_ac_legacy_att(ac, rt[i]);
		if (i < 8 && full)
			v = max(v, ac_legacy_att_cls(ac, rt[i], full));
		v = min_t(u8, v, 31);
		a = brcms_ac_rate_entry(ac, rt[i]);
		if (!a || a >= 0x2000) {	/* as brcms_ac_prs_write */
			ac->rt_att[i] = 0;
			continue;
		}
		w = brcms_ac_read_shm(ac, a + 0x0e);
		w = (w & ~0x01f8) | (u16)v << 3;
		brcms_ac_write_shm(ac, a + 0x0e, w);
		ac->rt_att[i] = v;
	}
}

/*
 * Width asked by the rate control (0, 1, 2 for 20, 40, 80 MHz), brought
 * back to that of the channel (clean-room spec 25 §2.7, clean-room spec 26 §2.2): a 40 MHz frame
 * on a 20 MHz channel goes in 20 MHz, an 80 MHz one on a 40 MHz channel in
 * 40 MHz. HT goes at most in 40 MHz (clean-room spec 26 §2.3).
 */
static u8 ac_tx_bw(struct brcms_ac *ac, const struct ieee80211_tx_rate *tr,
		   u8 most, bool count)
{
	u8 want = (tr->flags & IEEE80211_TX_RC_80_MHZ_WIDTH) ? 2 :
		  (tr->flags & IEEE80211_TX_RC_40_MHZ_WIDTH) ? 1 : 0;
	u8 chan = brcms_ac_cs_bw(ac->chanspec) - AC_BW_20;
	u8 bw = min3(want, chan, most);

	if (!count)		/* fallback blocks: not in the counters */
		return bw;
	if (bw < want)
		ac->ws.tx_narrowed++;
	ac->ws.tx_bw[bw]++;
	return bw;
}

/*
 * LDPC (clean-room spec 26 §2.5): HT or VHT rate, LDPC opened (ac->ldpc, after V6),
 * mac80211 asks for it, and the peer announces LDPC reception in the
 * capabilities of the family of the rate.
 */
static bool ac_tx_ldpc(struct brcms_ac *ac, struct ieee80211_sta *sta,
		       struct ieee80211_tx_info *info, bool vht)
{
	if (!ac->ldpc || !sta || !(info->flags & IEEE80211_TX_CTL_LDPC))
		return false;
	if (vht)
		return sta->deflink.vht_cap.vht_supported &&
		       (sta->deflink.vht_cap.cap & IEEE80211_VHT_CAP_RXLDPC);
	return sta->deflink.ht_cap.cap & IEEE80211_HT_CAP_LDPC_CODING;
}

/*
 * Clean-room spec 28b §3.4 step 6: no rate with more streams than TX chains in
 * service. The original driver bounds the rate set of each peer; mac80211
 * offers no way to make the rate control of an associated peer again, so
 * a rate it still proposes above the streams in service is brought down
 * here to the same MCS on the streams in service (implementation choice,
 * left to it by 28b §3.4, not taken from the wl). VHT MCS 9 in 20 MHz does
 * not exist on one or two streams: MCS 8 then. The rate is written back
 * into control.rates[k], so the status reports the rate sent.
 */
static void ac_rate_bound(struct brcms_ac *ac, struct ieee80211_tx_rate *tr,
			  struct ac_rate *r, bool first)
{
	u8 ns = brcms_ac_tx_nss(ac);

	if (r->type == 3) {
		if (r->nss <= ns)
			return;
		r->nss = ns;
		if (r->rank == 9 && r->bw == 0 && ns < 3)
			r->rank = 8;
		ieee80211_rate_set_vht(tr, r->rank, r->nss);
	} else if (r->type == 2) {
		if (r->rank / 8 + 1 <= ns)
			return;
		r->rank = (r->rank % 8) + 8 * (ns - 1);
		tr->idx = r->rank;
	} else {
		return;
	}
	if (first)
		ac->temp.clamped++;
}

/*
 * Rate of block k from control.rates[k] (clean-room spec 17 §2, clean-room spec 26 §2.8: each
 * block filled the same way, for its own rate and width). Block 0 is the
 * main rate and feeds the counters; a fallback block (k > 0) stops the
 * series when mac80211 gives no more rate (-ENOENT) or one this driver does
 * not send (-EINVAL), so that block k is always control.rates[k].
 */
static int ac_tx_rate(struct brcms_ac *ac, struct ieee80211_sta *sta,
		      struct ieee80211_tx_info *info, unsigned int k,
		      struct ac_rate *r)
{
	struct ieee80211_tx_rate *tr = &info->control.rates[k];
	bool first = !k;
	int idx;

	if (!first && (tr->idx < 0 || !tr->count))
		return -ENOENT;
	idx = tr->idx < 0 ? 0 : tr->idx;
	memset(r, 0, sizeof(*r));
	if (tr->flags & (IEEE80211_TX_RC_160_MHZ_WIDTH |
			 IEEE80211_TX_RC_GREEN_FIELD))
		return -EINVAL;
	if (tr->flags & IEEE80211_TX_RC_VHT_MCS) {
		/* clean-room spec 26 §2.6: MCS above 9 or more than 3 streams refused */
		r->rank = ieee80211_rate_get_vht_mcs(tr);
		r->nss = ieee80211_rate_get_vht_nss(tr);
		if (!ac->vht || r->rank > 9 || r->nss < 1 || r->nss > 3 ||
		    r->nss > ac->nchains) {
			if (first)
				ac->ws.tx_vht_bad++;
			return -EINVAL;
		}
		r->type = 3;
		r->sgi = !!(tr->flags & IEEE80211_TX_RC_SHORT_GI);
		r->ldpc = ac_tx_ldpc(ac, sta, info, true);
		r->bw = ac_tx_bw(ac, tr, 2, first);
		ac_rate_bound(ac, tr, r, first);
		if (first) {
			ac->ws.tx_vht++;
			ac->ws.tx_vht_ldpc += r->ldpc;
		}
		return 0;
	}
	if (tr->flags & IEEE80211_TX_RC_MCS) {
		if (idx > 23)
			return -EINVAL;
		r->type = 2;
		r->rank = idx;
		r->sgi = !!(tr->flags & IEEE80211_TX_RC_SHORT_GI);
		r->ldpc = ac_tx_ldpc(ac, sta, info, false);
		r->bw = ac_tx_bw(ac, tr, 1, first);
		ac_rate_bound(ac, tr, r, first);
		return 0;
	}
	/* CCK and OFDM: always 20 MHz on the primary, never duplicated (§2.7) */
	if (first && (tr->flags & (IEEE80211_TX_RC_40_MHZ_WIDTH |
				   IEEE80211_TX_RC_80_MHZ_WIDTH)))
		ac->ws.tx_narrowed++;
	if (first)
		ac->ws.tx_bw[0]++;
	if (idx >= ac->band.n_bitrates)
		return -EINVAL;
	if (ac_legacy(ac->band.bitrates[idx].bitrate / 5, r))
		return -EINVAL;
	/* short preamble: CCK only, never at 1 Mb/s (§2.1) */
	r->shortpre = r->type == 0 && r->r500 != 2 &&
		      (tr->flags & IEEE80211_TX_RC_USE_SHORT_PREAMBLE);
	return 0;
}

/* Index of a CCK or OFDM rate in the band given to mac80211, -1 if absent */
int brcms_ac_band_idx(struct brcms_ac *ac, u8 r500)
{
	int i;

	for (i = 0; i < ac->band.n_bitrates; i++)
		if (ac->band.bitrates[i].bitrate / 5 == r500)
			return i;
	return -1;
}

/* Code of a block excluded with the loop open (clean-room spec 32 §3.6 point 3) */
static bool ac_rate_excl(struct brcms_ac *ac, const struct ac_rate *r)
{
	u8 nss = r->type == 3 ? r->nss : r->type == 2 ? r->rank / 8 + 1 : 1;
	u8 rank = r->type == 2 ? r->rank % 8 : r->rank;

	return brcms_ac_clm_excl(ac, r->type, hweight8(ac_chains(ac, nss)),
				 nss, rank, r->bw);
}

#define AC_RC_NOT_LEGACY	(IEEE80211_TX_RC_MCS | IEEE80211_TX_RC_VHT_MCS | \
				 IEEE80211_TX_RC_SHORT_GI |			\
				 IEEE80211_TX_RC_40_MHZ_WIDTH |			\
				 IEEE80211_TX_RC_80_MHZ_WIDTH |			\
				 IEEE80211_TX_RC_160_MHZ_WIDTH |		\
				 IEEE80211_TX_RC_GREEN_FIELD |			\
				 IEEE80211_TX_RC_DUP_DATA)

/*
 * Clean-room spec 32 §3.6 point 3 (exclusion accepted as a project decision
 * on 21/11/2026): with the loop open, a block whose code is excluded is
 * folded onto an admitted rate; the way of the two the spec offers that
 * reads plainly in the log (counters J8-31-A), the rate set of mac80211
 * being static. Order: same family and streams, lower rank; HT and VHT,
 * then fewer streams (VHT from MCS 7 at most, which every peer accepts);
 * then the reference rate of §3.6 point 2 (beacon, or lowest basic rate),
 * which the opening checked admitted. None admitted: -EPERM, the block is
 * not sent. The rate is written back into control.rates[k] so the status
 * reports the rate sent. Never with the loop cut, never on a test frame
 * of ac_pwrtest.c.
 */
static int ac_fold(struct brcms_ac *ac, struct ieee80211_tx_rate *tr,
		   struct ac_rate *r, bool first)
{
	struct ac_rate c = *r;
	int m, n, idx;
	u8 ref;

	if (!READ_ONCE(ac->lp.open) || !ac_rate_excl(ac, r))
		return 0;
	switch (r->type) {
	case 3:
		for (n = r->nss; n >= 1; n--) {
			m = n == r->nss ? (int)r->rank - 1 : min_t(int, r->rank, 7);
			for (; m >= 0; m--) {
				c.nss = n;
				c.rank = m;
				if (ac_rate_excl(ac, &c))
					continue;
				*r = c;
				ieee80211_rate_set_vht(tr, m, n);
				goto folded;
			}
		}
		break;
	case 2:
		for (m = (int)r->rank - 1; m >= 0; m--) {
			c.rank = m;
			if (ac_rate_excl(ac, &c))
				continue;
			*r = c;
			tr->idx = m;
			goto folded;
		}
		break;
	default:
		for (m = (int)r->rank - 1; m >= 0; m--) {
			c.rank = m;
			c.r500 = r->type ? ac_ofdm_r500[m] : ac_cck_r500[m];
			c.shortpre = r->shortpre && c.r500 != 2;
			idx = brcms_ac_band_idx(ac, c.r500);
			if (idx < 0 || ac_rate_excl(ac, &c))
				continue;
			*r = c;
			tr->idx = idx;
			if (!c.shortpre)
				tr->flags &= ~IEEE80211_TX_RC_USE_SHORT_PREAMBLE;
			goto folded;
		}
		break;
	}
	ref = brcms_ac_ref_r500(ac);
	idx = brcms_ac_band_idx(ac, ref);
	memset(&c, 0, sizeof(c));
	if (idx >= 0 && !ac_legacy(ref, &c) && !ac_rate_excl(ac, &c)) {
		*r = c;
		tr->flags &= ~(AC_RC_NOT_LEGACY | IEEE80211_TX_RC_USE_SHORT_PREAMBLE);
		tr->idx = idx;
		brcms_ac_clm_fold(ac, first, 1);
		return 0;
	}
	brcms_ac_clm_fold(ac, first, 2);
	return -EPERM;
folded:
	brcms_ac_clm_fold(ac, first, 0);
	return 0;
}

/*
 * RTS rate of a CCK or OFDM fallback block (clean-room spec 17 §3.5: "with the RTS
 * rate of its own rate"): the fastest basic rate not faster than the block,
 * else the slowest basic rate, the rule mac80211 applies to the main rate
 * (rate_fixup_ratelist). An HT or VHT fallback keeps the RTS rate of the
 * frame, as mac80211 gives it for the main rate.
 */
static void ac_rts_legacy(struct brcms_ac *ac, struct ieee80211_tx_info *info,
			  u8 r500, struct ac_rate *r)
{
	u32 basic = ac->basic_rates;
	int i, best = -1, low = -1;
	u8 b;

	if (info->control.vif && info->control.vif->bss_conf.basic_rates)
		basic = info->control.vif->bss_conf.basic_rates;
	for (i = 0; i < ac->band.n_bitrates; i++) {
		if (!(basic & BIT(i)))
			continue;
		b = ac->band.bitrates[i].bitrate / 5;
		if (low < 0 || b < ac->band.bitrates[low].bitrate / 5)
			low = i;
		if (b <= r500 &&
		    (best < 0 || b > ac->band.bitrates[best].bitrate / 5))
			best = i;
	}
	if (best < 0)
		best = low;
	if (best >= 0)
		ac_legacy(ac->band.bitrates[best].bitrate / 5, r);
}

/*
 * RTS/CTS command of block k (§3.5), 0 when none; force_rts: RTS asked for
 * an aggregatable frame (clean-room spec 20 §3.3). The decision is taken once for the
 * frame (control.rates[0]); every block filled gets the command, with the
 * RTS rate of its own rate (clean-room spec 17 §3.5).
 */
static u16 ac_rtsctl(struct brcms_ac *ac, struct ieee80211_tx_info *info,
		     bool force_rts, unsigned int k, const struct ac_rate *blk)
{
	struct ieee80211_tx_rate *tr = &info->control.rates[0];
	const struct ieee80211_rate *rr;
	struct ac_rate r;
	bool rts = force_rts || (tr->flags & IEEE80211_TX_RC_USE_RTS_CTS);
	bool cts = tr->flags & IEEE80211_TX_RC_USE_CTS_PROTECT;
	bool bss_long = false;
	u16 c;

	if (!rts && !cts)
		return 0;
	rr = ieee80211_get_rts_cts_rate(ac->hw, info);
	if (!rr || ac_legacy(rr->bitrate / 5, &r))
		ac_legacy(ac->band_2g ? 2 : 12, &r);
	if (k && blk->type <= 1)
		ac_rts_legacy(ac, info, blk->r500, &r);
	if (info->control.vif)
		bss_long = !info->control.vif->bss_conf.use_short_preamble;
	c = rts ? RTSC_RTS : RTSC_CTS;
	if (r.type == 1) {
		c |= RTSC_OFDM | ac_ofdm_code[r.rank] << 8;
	} else {
		c |= ((r.r500 * 5) & 0xf) << 8;
		if (r.r500 != 2 && !bss_long)
			c |= RTSC_SHORT;
	}
	return c;
}

/* 802.11 header length as the microcode counts it (§3.8) */
static u8 ac_hdrlen(__le16 fc)
{
	u8 n;

	if (ieee80211_is_ctl(fc))
		return 16;
	if (!ieee80211_is_data(fc))
		return 24;
	n = ieee80211_has_a4(fc) ? 30 : 24;
	if (ieee80211_is_data_qos(fc))
		n += 2;
	return n;
}

/* ---------------------------------------------------------------------- */
/* Emission                                                                */
/* ---------------------------------------------------------------------- */

/*
 * A frame done: to mac80211, or freed here when it is a test frame of
 * ac_pwrtest.c (J8 pass 3c, never handed to mac80211). sent: it left.
 */
/*
 * Status path only (interrupt thread, brcms_ac_txstatus). J9 pass 7: with
 * ac_tx_batch, the frame waits on txs_done, given back at the end of the
 * turn (ac_txs_up).
 */
static void ac_up_one(struct brcms_ac *ac, struct sk_buff *skb)
{
	u64 t;

	if (ac->txs_batch) {
		__skb_queue_tail(&ac->txs_done, skb);
		return;
	}
	if (likely(!brcms_ac_tx_prof())) {
		ieee80211_tx_status_irqsafe(ac->hw, skb);
		return;
	}
	t = ktime_get_ns();
	ieee80211_tx_status_irqsafe(ac->hw, skb);
	ac->txp.up_ns += ktime_get_ns() - t;
	ac->txp.frames++;
}

static void ac_drop_one(struct brcms_ac *ac, struct sk_buff *skb)
{
	if (ac->txs_batch)
		ieee80211_free_txskb(ac->hw, skb);
	else
		ieee80211_tx_status_irqsafe(ac->hw, skb);
}

/*
 * J9 pass 17: status of an A-MSDU formed by the driver (ac_txamsdu.c), in
 * the bits of brcms_ac_txpx_absorbed_st, for the MSDUs joined to it.
 */
static unsigned int ac_chain_st(const struct ieee80211_tx_info *ci)
{
	unsigned int st = 0;

	if (ci->status.rates[0].idx >= 0)
		st |= AC_TXPX_ST_SENT;
	if (ci->flags & IEEE80211_TX_STAT_ACK)
		st |= AC_TXPX_ST_ACK;
	if (ci->flags & IEEE80211_TX_STAT_NOACK_TRANSMITTED)
		st |= AC_TXPX_ST_NOACK_TX;
	if (ci->flags & IEEE80211_TX_STAT_AMPDU)
		st |= AC_TXPX_ST_AMPDU;
	if (ci->flags & IEEE80211_TX_STAT_AMPDU_NO_BACK)
		st |= AC_TXPX_ST_NO_BACK;
	return brcms_ac_txpx_absorbed_st(st);
}

/*
 * The MSDUs joined to an A-MSDU, given back after it, in order: sent and
 * acknowledged as it (st), or dropped with it. Their own headers are
 * untouched (mac80211 finds the station and the airtime by them); they
 * carry IEEE80211_TX_CTL_AMPDU without the summary, so minstrel leaves them
 * aside, and never the block ack request.
 */
static void ac_chain_back(struct brcms_ac *ac, struct sk_buff *chain,
			  unsigned int st, bool drop)
{
	struct ieee80211_tx_info *info;
	struct sk_buff *s;

	while ((s = chain)) {
		chain = s->next;
		s->next = NULL;
		info = IEEE80211_SKB_CB(s);
		ieee80211_tx_info_clear_status(info);
		info->status.rates[1].idx = -1;
		ac->adrv.c.given_back++;
		if (drop || !(st & AC_TXPX_ST_SENT)) {
			info->status.rates[0].idx = -1;
			if (drop) {
				ac_drop_one(ac, s);
				continue;
			}
		}
		if (st & AC_TXPX_ST_ACK) {
			info->flags |= IEEE80211_TX_STAT_ACK;
			ac->adrv.c.gb_acked++;
		}
		if (st & AC_TXPX_ST_NOACK_TX)
			info->flags |= IEEE80211_TX_STAT_NOACK_TRANSMITTED;
		ac_up_one(ac, s);
	}
}

static void ac_skb_done(struct brcms_ac *ac, struct sk_buff *skb, bool sent,
			bool acked)
{
	struct sk_buff *chain = skb->next;	/* J9 pass 17 */
	unsigned int st = 0;

	skb->next = NULL;
	if (brcms_ac_pt_take(ac, skb, sent, acked))
		return;
	if (unlikely(chain))
		st = ac_chain_st(IEEE80211_SKB_CB(skb));
	ac_up_one(ac, skb);
	if (unlikely(chain))
		ac_chain_back(ac, chain, st, false);
}

/*
 * A frame that was not sent (refused, flushed): with ac_tx_batch, freed by
 * ieee80211_free_txskb, any context; else as a status, as before. J9 pass
 * 17: the MSDUs joined to it go with it.
 */
static void ac_skb_drop(struct brcms_ac *ac, struct sk_buff *skb)
{
	struct sk_buff *chain = skb->next;

	skb->next = NULL;
	if (brcms_ac_pt_take(ac, skb, false, false))
		return;
	ac_drop_one(ac, skb);
	if (unlikely(chain))
		ac_chain_back(ac, chain, 0, true);
}

/* J9 pass 7: the frames of the turn, given back to mac80211 in order */
static void ac_txs_up(struct brcms_ac *ac)
{
	struct sk_buff *skb;
	unsigned int n = 0;
	u64 t = 0;

	if (skb_queue_empty(&ac->txs_done))
		return;
	if (brcms_ac_tx_prof())
		t = ktime_get_ns();
	local_bh_disable();
	while ((skb = __skb_dequeue(&ac->txs_done))) {
		ieee80211_tx_status_skb(ac->hw, skb);
		n++;
	}
	local_bh_enable();
	if (t) {
		ac->txp.up_ns += ktime_get_ns() - t;
		ac->txp.frames += n;
	}
}

/*
 * txlock, J9 pass 7: with ac_tx_prof, the takings and the waits when the
 * lock was held elsewhere (counted under the lock itself).
 */
static void ac_txlock(struct brcms_ac *ac, bool xmit)
{
	u64 t;

	if (likely(!brcms_ac_tx_prof())) {
		spin_lock_bh(&ac->txlock);
		return;
	}
	if (spin_trylock_bh(&ac->txlock)) {
		if (xmit)
			ac->txp.lock_x++;
		else
			ac->txp.lock_s++;
		return;
	}
	t = ktime_get_ns();
	spin_lock_bh(&ac->txlock);
	ac->txp.lock_ns += ktime_get_ns() - t;
	if (xmit) {
		ac->txp.lock_x++;
		ac->txp.lock_xw++;
	} else {
		ac->txp.lock_s++;
		ac->txp.lock_sw++;
	}
}

static void ac_tx_refuse(struct brcms_ac *ac, struct sk_buff *skb,
			 const char *why)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);

	ac->st.tx_refused++;
	if (why && !ac->safety_logged) {
		ac_err(ac, "frames refused: %s\n", why);
		ac->safety_logged = true;
	}
	ieee80211_tx_info_clear_status(info);
	info->status.rates[0].idx = -1;	/* not sent */
	ac_skb_drop(ac, skb);
}

/*
 * Epoch bit of the prefix (clean-room spec 20 §3.4), txlock held, in the order of the
 * posting. Rule 1 for an aggregatable frame: the epoch of the FIFO flips
 * when the frame cannot travel with the previous one (rate probe, other
 * peer or TID, previous frame not aggregated, other PHY words or PLCP bytes
 * 0 and 3 of the main block, hole in the numbering of the session). Rule 2
 * for any other frame posted to a FIFO that carries aggregates (driver
 * choice of §3.4): flip if the previous frame was aggregated. The bit goes
 * into byte 2 of the prefix of every frame of such a FIFO; a frame of a
 * FIFO that never carried an aggregate keeps 02 00 00 00.
 *
 * J9 pass 16: returns whether the epoch flipped; the first cause that holds
 * is counted (push.c.flips_by), the decision itself is unchanged.
 */
static bool ac_epoch(struct brcms_ac *ac, struct brcms_ac_txq *tq,
		     struct ieee80211_sta *sta, struct ieee80211_tx_info *info,
		     const struct ieee80211_hdr *wh,
		     const struct brcms_ac_agg_hdr *ag, const u8 *txh,
		     u8 *prefix)
{
	struct brcms_ac_epoch *ep = &tq->ep;
	struct brcms_ac_sta *s = sta ? (void *)sta->drv_priv : NULL;
	const u8 *blk = txh + TXH_RATE0;
	u16 pc0 = get_unaligned_le16(blk + TXR_PHYCTL0);
	u16 pc1 = get_unaligned_le16(blk + TXR_PHYCTL1);
	u8 p0 = blk[TXR_PLCP], p3 = blk[TXR_PLCP + 3];
	u16 sn = 0;
	bool flip = false;
	int why = -1;

	/* a frame of a session is QoS data: its header has the number */
	if (ag->kind != AC_AGG_NONE)
		sn = IEEE80211_SEQ_TO_SN(le16_to_cpu(wh->seq_ctrl));
	if (ag->kind == AC_AGG_YES) {
		if (info->flags & IEEE80211_TX_CTL_RATE_CTRL_PROBE)
			why = AC_FLIP_PROBE;
		else if (!ep->agg)
			why = AC_FLIP_FIRST;
		else if (ep->tid != ag->tid || !ether_addr_equal(ep->ra, wh->addr1))
			why = AC_FLIP_PEER;
		else if (ep->pc0 != pc0 || ep->pc1 != pc1 ||
			 ep->plcp0 != p0 || ep->plcp3 != p3)
			why = AC_FLIP_RATE;
		else if ((s->seq_ok & BIT(ag->tid)) && s->next_seq[ag->tid] != sn)
			why = AC_FLIP_HOLE;
		flip = why >= 0;
		ep->used = true;
		ep->agg = true;
		ep->tid = ag->tid;
		ether_addr_copy(ep->ra, wh->addr1);
		ep->pc0 = pc0;
		ep->pc1 = pc1;
		ep->plcp0 = p0;
		ep->plcp3 = p3;
	} else if (ag->kind == AC_AGG_ALONE || ep->used) {
		flip = ep->agg;
		ep->agg = false;
		why = ag->kind == AC_AGG_ALONE ? AC_FLIP_ALONE :
		      ieee80211_is_back_req(wh->frame_control) ? AC_FLIP_BAR :
		      AC_FLIP_OTHER;
	}
	if (flip) {
		ep->epoch ^= 1;
		ac->ag.flips++;
		ac->push.c.flips_by[why]++;
	}
	if (ag->kind != AC_AGG_NONE && s) {
		s->next_seq[ag->tid] = (sn + 1) & IEEE80211_SN_MASK;
		s->seq_ok |= BIT(ag->tid);
	}
	if (ag->kind != AC_AGG_NONE || ep->used)
		prefix[2] = ep->epoch ? 0x02 : 0x00;
	return flip;
}

void brcms_ac_xmit(struct brcms_ac *ac, struct ieee80211_sta *sta,
		   struct sk_buff *skb)
{
	brcms_ac_xmit_ex(ac, sta, skb, false);
}

/*
 * defer (J9 pass 16, ac_tx_push only): the frame comes from a round of the
 * driver's push (ac_txpush.c); the end pointer of its FIFO is written at
 * the end of the round, or every ac_tx_kick_n frames, or when the queue
 * stops, instead of at each frame (clean-room spec 15 §3.4 point 3, rev. lot 39r: the
 * original driver writes it once, at the last subframe). FIFO 4 is never
 * deferred (its frame ID goes to the shared memory just before, clean-room spec 19
 * §3.8).
 */
static void ac_xmit(struct brcms_ac *ac, struct ieee80211_sta *sta,
		    struct sk_buff *skb, struct sk_buff *chain, bool defer,
		    bool sn_done);

void brcms_ac_xmit_ex(struct brcms_ac *ac, struct ieee80211_sta *sta,
		      struct sk_buff *skb, bool defer)
{
	ac_xmit(ac, sta, skb, NULL, defer, false);
}

/*
 * J9 pass 17: a frame of the round of the push when the driver forms
 * A-MSDUs (ac_txamsdu.c): its sequence number is final already, and chain
 * holds the MSDUs joined to it (NULL for a frame alone).
 */
void brcms_ac_xmit_drv(struct brcms_ac *ac, struct ieee80211_sta *sta,
		       struct sk_buff *skb, struct sk_buff *chain, bool defer)
{
	ac_xmit(ac, sta, skb, chain, defer, true);
}

/*
 * J9 pass 17: the MSDUs joined to skb (an A-MSDU of the driver) hang on
 * skb->next from here to the status; every way out of this function gives
 * them back with skb (ac_skb_drop, ac_skb_done).
 */
static void ac_xmit(struct brcms_ac *ac, struct ieee80211_sta *sta,
		    struct sk_buff *skb, struct sk_buff *chain, bool defer,
		    bool sn_done)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *wh = (void *)skb->data;
	struct device *dma = ac->core->dma_dev;
	unsigned int q = skb_get_queue_mapping(skb), len, room, i, used, lim;
	unsigned int rlim;	/* J9 pass 18: refusal threshold */
	unsigned int kick_n;
	u32 air_lim;
	u16 air;
	bool new_run, air_stop;
	struct brcms_ac_agg_hdr ag;
	struct brcms_ac_txq *tq;
	struct ac_rate rs[AC_TX_NBLK], r;
	struct brcms_ac_txprobe_slot tps = { };	/* J9 pass 11, part A */
	u16 c0 = 0, c1 = TXC1_FIXED_RATE, seqctl = 0, fid, rtsctl;
	u8 *h, *pre, hdrlen;
	dma_addr_t pa;
	unsigned int nb = 1, k;
	bool bcmc, key_log = false, any_vht, two;
	int fifo, kslot, pt_att;
	struct {
		u8 ra[ETH_ALEN];
		unsigned int blen;
		bool prot, ext;
	} klog = { };
	/*
	 * J9 pass 17b: an A-MSDU of the driver without copy takes nseg
	 * descriptors: its first buffer, then one segment in the buffer of
	 * each MSDU joined (extra bytes in all, zpa and zlen from 1).
	 */
	unsigned int nseg = 1, zsub = 0;
	u32 extra = 0;
	dma_addr_t zpa[AC_TXPX_ZC_SEG_MAX];
	u16 zlen[AC_TXPX_ZC_SEG_MAX], zsl[4] = { };
	bool zok = false, zlog = false, zprot = false;
	u8 zra[ETH_ALEN];
	/*
	 * J9 pass 27: a frame of mac80211 with a frag_list (ac_tx_fraglist)
	 * takes fl_nseg descriptors (zpa and zlen from 1, as above); fl_had:
	 * it came with a list (counts). mlen: bytes mapped on the first slot.
	 */
	unsigned int fl_nseg = 1, nd, mlen;
	bool fl_had = false;

	BUILD_BUG_ON(AC_TXFLX_DD_SOF != AC_DD_SOF ||
		     AC_TXFLX_DD_EOF != AC_DD_EOF ||
		     AC_TXFLX_DD_IOC != AC_DD_IOC ||
		     AC_TXFLX_DD_EOT != AC_DD_EOT);
	skb->next = chain;		/* J9 pass 17 */
	/* J9 pass 17: numbers absorbed by the A-MSDUs of the driver */
	if (!sn_done)
		brcms_ac_sn_fix(ac, sta, skb);
	if (q > 3)
		q = 2;			/* best effort */
	fifo = AC_Q2FIFO(q);
	/* §3.8 of clean-room spec 19: broadcast held for the DTIM, on FIFO 4 */
	bcmc = ac_bcmc_fifo && ac->ap.up && skb->len >= 24 &&
	       (info->flags & IEEE80211_TX_CTL_SEND_AFTER_DTIM);
	if (bcmc) {
		fifo = AC_BCMC_FIFO;
		c0 |= TXC0_IGNOREPMQ;
		wh->frame_control |= cpu_to_le16(IEEE80211_FCTL_MOREDATA);
	}
	tq = &ac->txq[fifo];

	/* safety: loop cut and fixed gain read back, power fields at 0 */
	if (!ac->hw_up || !ac->tx_dma_on) {
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	/* J9 pass 8: nothing leaves on (or towards) a listen-only channel */
	if (brcms_ac_listen_tx_drop(ac)) {
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	if (ac->tx_blocked || !ac->tx_safe || !ac->tx_ready) {
		ac_tx_refuse(ac, skb, ac->tx_blocked ? "a safety read-back differed" :
			     !ac->tx_safe ? "TX gain or loop not as put" :
			     "register 0xa00 not handled");
		return;
	}
	if (skb->len < 10 || ac_tx_rate(ac, sta, info, 0, &r)) {
		ac->st.tx_dropped++;
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	/*
	 * J8 pass 3c: a test frame of ac_pwrtest.c has its power byte asked
	 * (pt_att >= 0) and is never folded; any other main rate is folded
	 * if its code is excluded with the loop open (clean-room spec 32 §3.6 point 3).
	 */
	pt_att = brcms_ac_pt_att(ac, skb);
	if (pt_att < 0 && ac_fold(ac, &info->control.rates[0], &r, true)) {
		ac->st.tx_dropped++;
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	/* J8 pass 4: width class of the last host frame, for the loop logs */
	if (pt_att < 0 && r.bw < 3) {
		WRITE_ONCE(ac->tx_last_bw, r.bw);
		WRITE_ONCE(ac->tx_last_j, jiffies);
		ac->tx_bw_n[r.bw]++;
	}

	/*
	 * J9 pass 27: a frame with a frag_list (an A-MSDU of mac80211 with
	 * ac_tx_fraglist) goes on its segments, or is made linear here;
	 * nothing above read past its head. An A-MSDU of the driver is built
	 * from linear frames only (ac_adrv_ok): a list there is made linear.
	 */
	if (unlikely(skb_has_frag_list(skb))) {
		fl_had = true;
		if (chain ? skb_linearize(skb) :
			    !brcms_ac_txfl_shape(ac, skb, &fl_nseg)) {
			ac->st.tx_dropped++;
			ac_tx_refuse(ac, skb, NULL);
			return;
		}
		wh = (void *)skb->data;
	}

	/*
	 * Clean-room spec 28b §3.4 step 6: while a chain is out of service, the probe
	 * responses hostapd sends announce the VHT TX set of the streams in
	 * service (the beacon is bounded in ac_ap.c).
	 */
	if (ieee80211_is_probe_resp(wh->frame_control) && skb->len > 36)
		brcms_ac_vht_ie_bound(ac, skb->data + 36, skb->len - 36);

	/*
	 * J9 pass 17b: form of an A-MSDU of the driver, before its length is
	 * counted: without copy (nseg descriptors, extra bytes behind this
	 * buffer) or copied into this buffer (the form of pass 17).
	 */
	if (chain && !brcms_ac_adrv_shape(ac, skb, &nseg, &extra)) {
		ac->st.tx_dropped++;
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	len = skb->len + extra + 4;	/* FCS counted (clean-room spec 15 §3.3) */
	/*
	 * Clean-room spec 24 §3.4: key in the core: mac80211 wrote the CCMP header
	 * (GENERATE_IV) and left no MIC; the MIC the core adds is counted in
	 * the length, PLCP included. A key mac80211 handles itself (refused,
	 * §3.8) comes with the MIC already in the buffer: length unchanged.
	 */
	kslot = brcms_ac_key_tx_slot(ac, info);
	if (kslot >= 0)
		len += IEEE80211_CCMP_MIC_LEN;
	/*
	 * J9 pass 7: an OFDM PLCP carries 12 bits of length (clean-room spec 15 §3.3);
	 * a longer frame (an A-MSDU of ac_amsdu_tx=3 folded down to an OFDM
	 * rate) is never sent at such a rate. Below 4 096 bytes, unchanged.
	 */
	if (r.type == 1 && len > 0xfff) {
		ac->st.tx_dropped++;
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	hdrlen = ac_hdrlen(wh->frame_control);
	if (hdrlen >= 24) {
		seqctl = le16_to_cpu(wh->seq_ctrl);
		/* §3.9: bit 14 on the first fragment */
		if (!(seqctl & IEEE80211_SCTL_FRAG))
			c0 |= TXC0_FIRST_FRAG;
	} else {
		c0 |= TXC0_FIRST_FRAG;
	}
	/* §3.8: ACK expected for a unicast frame that does not refuse it */
	if (!is_multicast_ether_addr(wh->addr1) &&
	    !(info->flags & IEEE80211_TX_CTL_NO_ACK))
		c0 |= TXC0_EXPECT_ACK;

	/*
	 * J7 correction, fallback rates (clean-room spec 17 §3.2, clean-room spec 26 §2.8): for a
	 * frame to a peer that expects an acknowledgement, the next rates of
	 * the series mac80211 gives fill the next blocks, up to ac_tx_rates;
	 * the series stops at the first rate missing or not sent here, so
	 * that block k is control.rates[k] for the status. With two blocks or
	 * more, bit 1 of the second MAC control word is removed (rates of the
	 * selection) and A3 is read by bytes (clean-room spec 15 §4.2). A frame left
	 * with one block keeps the fixed-rate form.
	 */
	rs[0] = r;
	if (sta && !bcmc && (c0 & TXC0_EXPECT_ACK))
		for (k = 1; k < brcms_ac_tx_rates(); k++) {
			if (ac_tx_rate(ac, sta, info, k, &rs[k]) ||
			    (pt_att < 0 && ac_fold(ac, &info->control.rates[k],
						   &rs[k], false)) ||
			    (rs[k].type == 1 && len > 0xfff))
				break;
			nb++;
		}
	if (nb > 1)
		c1 &= ~TXC1_FIXED_RATE;
	ac->ws.fb_posted[nb - 1]++;
	any_vht = false;
	for (k = 0; k < nb; k++)
		any_vht |= rs[k].type == 3;
	/* J9 pass 4 (clean-room spec 37 §3.1, §3.6): block by block, as the original */
	for (k = 0; k < nb; k++)
		ac_bf_decide(ac, sta, bcmc, pt_att, &rs[k], k == 0);
	if (rs[0].stbc)
		brcms_ac_bf_cnt(ac, AC_BFC_STBC);
	if (rs[0].bf)
		brcms_ac_bf_cnt(ac, AC_BFC_BF);

	/* clean-room spec 20 §3.3: aggregatable, alone in its session, or neither */
	if (bcmc)
		memset(&ag, 0, sizeof(ag));
	else
		brcms_ac_ampdu_classify(ac, sta, skb, r.type >= 2, &ag);
	if (ag.kind == AC_AGG_YES)
		c0 |= AC_TXC0_AMPDU;	/* bit 15 stays 0 */
	else if (ag.kind == AC_AGG_ALONE)
		c1 |= AC_TXC1_ALONE;
	/* J9 pass 16, clean-room spec 20 §3.3: bit 10 only with ac_ampdu_burst=1 */
	if (!bcmc && pt_att < 0 &&
	    brcms_ac_ampdu_burst(sta, &ag, rs[0].type >= 2 || rs[0].r500 > 4,
				 ac_rate_nss(&rs[0]))) {
		c0 |= AC_TXC0_BURST;
		ac->push.c.burst++;
	}
	/*
	 * Clean-room spec 26 §3.2 point 4: a frame that is not aggregatable and one of
	 * whose blocks is VHT goes alone with bit 2 of the second word (the
	 * microcode wraps it in a delimiter); on an aggregatable one the bit
	 * stays 0.
	 */
	if (any_vht && ag.kind != AC_AGG_YES) {
		c1 |= AC_TXC1_ALONE;
		ac->ws.tx_vht_alone++;
	}

	room = ac->tx_pre + TXH_LEN;
	if (skb_headroom(skb) < room &&
	    pskb_expand_head(skb, room, 0, GFP_ATOMIC)) {
		ac->st.tx_dropped++;
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	h = skb_push(skb, room);
	wh = (void *)(skb->data + room);
	memset(h, 0, room);
	pre = h;
	if (ac->tx_pre)
		pre[0] = 0x02;		/* prefix (clean-room spec 15 §4.1) */
	h += ac->tx_pre;

	put_unaligned_le16(c0, h + TXH_MACCTL0);
	/* bit 1 ("fixed rate") only on a frame left with one block (above) */
	put_unaligned_le16(c1, h + TXH_MACCTL1);
	put_unaligned_le16(ac->chanspec, h + TXH_CHANSPEC);
	h[TXH_HDRLEN] = hdrlen;
	put_unaligned_le16(len, h + TXH_FRMLEN);
	put_unaligned_le16(seqctl, h + TXH_SEQ);	/* §3.7: copy, bit 11 at 0 */
	/*
	 * Clean-room spec 17 §3.1: blocks 0 to nb - 1 in order, each for its own rate,
	 * width and PLCP; bit 5 of the RTS/CTS command on the last one only;
	 * the blocks not used stay at zero.
	 */
	for (k = 0; k < nb; k++) {
		rtsctl = ac_rtsctl(ac, info, ag.kind == AC_AGG_YES && ag.rts, k,
				   &rs[k]);
		ac_block(ac, h + TXH_RATE0 + k * AC_TX_BLK_LEN, &rs[k], len,
			 rtsctl | (k == nb - 1 ? RTSC_LAST : 0),
			 wh->frame_control, k == 0 && pt_att < 0,
			 k == 0 ? pt_att : -1);
	}
	/*
	 * S2 and F7 of clean-room spec 37: the first STBC and beamformed headers, block
	 * 0 read back field by field, with the values expected.
	 */
	if ((rs[0].stbc || rs[0].bf) && brcms_ac_bf_log_hdr(ac, rs[0].bf)) {
		struct brcms_ac_bfx_fields f;
		u8 ns = ac_rate_nss(&rs[0]);

		brcms_ac_bfx_read(h + TXH_RATE0, rs[0].type, &f);
		if (rs[0].bf)
			ac_info(ac, "J9-37-F7: frame to %pM, %s MCS %u, %u ss, %u MHz, beamformed: PHY words %04x %04x %04x, PLCP %6ph, RTS/CTS %04x, 0x0c %04x: bit 3 %u (1), mask %x (%x, every chain in service), PLCP byte 4 bit 0 %u (1 in VHT), link %u (%u), power byte %u (a1 %u), STBC %u (0)\n",
				wh->addr1, rs[0].type == 3 ? "VHT" : "HT",
				rs[0].type == 3 ? rs[0].rank : rs[0].rank % 8, ns,
				20 << rs[0].bw, f.pc0, f.pc1, f.pc2, f.plcp, f.rts,
				f.bwfb, f.bf, f.mask, brcms_ac_tx_inservice(ac),
				f.vht_bf, f.link, rs[0].link, f.att, rs[0].xatt,
				f.stbc);
		else
			ac_info(ac, "J9-37-S2: frame to %pM, %s MCS %u, 1 ss, %u MHz, STBC: PHY words %04x %04x %04x, PLCP %6ph: third word bit 6 %u (1), %s, mask %x (%x, two chains), power byte %u (code %u: %u), beamforming bit %u (0)\n",
				wh->addr1, rs[0].type == 3 ? "VHT" : "HT",
				rs[0].type == 3 ? rs[0].rank : rs[0].rank % 8,
				20 << rs[0].bw, f.pc0, f.pc1, f.pc2, f.plcp, f.stbc,
				rs[0].type == 3 ?
				(f.vht_stbc && f.vht_nsts == 1 ? "PLCP byte 0 bit 3 = 1 and byte 1 bits 4:2 = 1 (ok)" :
				 "PLCP STBC FIELDS DIFFER") :
				(f.ht_stbc == 1 ? "HT-SIG STBC = 01 (ok)" : "HT-SIG STBC DIFFERS"),
				f.mask, ac_chains(ac, 2), f.att,
				44 + (rs[0].type == 2 ? rs[0].rank % 8 : rs[0].rank),
				rs[0].xatt, f.bf);
	}
	/* F1: the first headers with several blocks, block by block */
	if (nb > 1 && ac->ws.fb_logged < 8) {
		char s[4][72];

		ac->ws.fb_logged++;
		for (k = 0; k < AC_TX_NBLK; k++) {
			const u8 *b = h + TXH_RATE0 + k * AC_TX_BLK_LEN;

			if (k >= nb) {
				s[k][0] = 0;
				continue;
			}
			snprintf(s[k], sizeof(s[k]), "; %u: %04x %04x %04x %6ph %04x %u %04x",
				 k, get_unaligned_le16(b + TXR_PHYCTL0),
				 get_unaligned_le16(b + TXR_PHYCTL1),
				 get_unaligned_le16(b + TXR_PHYCTL2),
				 b + TXR_PLCP, get_unaligned_le16(b + TXR_BWFB),
				 get_unaligned_le16(b + TXR_RATE),
				 get_unaligned_le16(b + TXR_RTSCTL));
		}
		ac_info(ac, "J7-17-F1: frame to %pM, %u blocks, MAC control %04x %04x, %s; by block: PHY words, PLCP, 0x0c, rate, RTS/CTS%s%s%s%s\n",
			wh->addr1, nb, c0, c1,
			ag.kind == AC_AGG_YES ? "aggregatable" :
			ag.kind == AC_AGG_ALONE ? "session frame alone" : "alone",
			s[0], s[1], s[2], s[3]);
	}
	if (ag.kind == AC_AGG_YES) {			/* clean-room spec 20 §4.1 */
		h[TXH_AMPDU_MAXN] = ag.maxn;
		h[TXH_AMPDU_MAXN + 1] = ag.maxn;
		put_unaligned_le16(ag.durdens, h + TXH_AMPDU_DUR);
		h[TXH_AMPDU_WIN] = ag.win - 1;
	}
	/* V2, V12 of clean-room spec 26: one VHT header a second, its block decoded */
	if (r.type == 3 && ac->ws.vht_logged < 30 &&
	    (!ac->ws.vht_logged || time_after(jiffies, ac->ws.vht_log_j + HZ))) {
		const u8 *b = h + TXH_RATE0;
		u16 w0 = get_unaligned_le16(b + TXR_PHYCTL0);
		u16 rf = get_unaligned_le16(b + TXR_RATE);
		u16 rc = get_unaligned_le16(b + TXR_RTSCTL);
		u16 fb = get_unaligned_le16(b + TXR_BWFB);
		const u8 *pl = b + TXR_PLCP;
		bool bf0 = !(w0 & BIT(3)) && !(rc & 0xf000) && !(fb & BIT(8)) &&
			   !(pl[4] & 1);

		ac->ws.vht_logged++;
		ac->ws.vht_log_j = jiffies;
		ac_info(ac, "J7-26-V2: VHT MCS %u, %u ss, %u MHz, %s GI, %s: MAC control %04x %04x; PHY words %04x %04x %04x (type %u, width %u); PLCP %6ph; 0x0c %04x, rate %u (%u expected), RTS/CTS %04x; length %u; V12 beamforming fields %s (set only by ac_bf=4, J9-37-F7)\n",
			r.rank, r.nss, 20 << r.bw, r.sgi ? "short" : "long",
			r.ldpc ? "LDPC" : "BCC", c0, c1, w0,
			get_unaligned_le16(b + TXR_PHYCTL1),
			get_unaligned_le16(b + TXR_PHYCTL2), w0 & 3, w0 >> 14, pl,
			fb, rf, ac_nominal_r500(r.rank, r.nss, r.bw, r.sgi), rc,
			len, bf0 ? "at 0" : "NOT 0");
	}
	if (kslot >= 0) {				/* clean-room spec 24 §3.4 step 3 */
		h[AC_TXH_KEY_ALGO] = AC_KEY_ALGO_CCMP << 4;
		h[AC_TXH_KEY_SLOT] = kslot;
		ether_addr_copy(klog.ra, wh->addr1);
		klog.blen = skb->len - room + extra;	/* J9 pass 17b */
		klog.prot = ieee80211_has_protected(wh->frame_control);
		klog.ext = klog.blen >= hdrlen + 4u &&
			   (((u8 *)wh)[hdrlen + 3] & 0x20);
	}
	/*
	 * J9 pass 7, C1 of clean-room spec 38: an A-MSDU (bit 7 of the QoS control, set
	 * by mac80211) is counted and its first ones logged here, before the
	 * posting: once posted, the frame may be gone. Nothing of the header
	 * depends on it (§3.11 point 4).
	 */
	/*
	 * J9 pass 17b: an A-MSDU on several descriptors is walked over its
	 * segments once they are written (under txlock), logged after.
	 */
	/*
	 * J9 pass 27: likewise an A-MSDU of mac80211 on its frag_list
	 * (fl_nseg > 1); one made linear at the ring is logged there.
	 */
	if (ac->atx.on && pt_att < 0 && nseg == 1 && fl_nseg == 1 &&
	    brcms_ac_amsdu_tx_kind((u8 *)wh, skb->len - room) == 1)
		brcms_ac_amsdu_tx_posted(ac, (u8 *)wh, skb->len - room, kslot,
					 r.type, r.type == 2 ? r.rank % 8 : r.rank,
					 ac_rate_nss(&r), r.bw, c0, c1,
					 ag.kind == AC_AGG_YES);
	if (ac->atx.on && pt_att < 0 && (nseg > 1 || fl_nseg > 1)) {
		zlog = true;
		zprot = ieee80211_has_protected(wh->frame_control);
		ether_addr_copy(zra, wh->addr1);
	}
	/*
	 * J9 pass 17, part 0 (ac_agg_stat): subframes and bytes per MPDU. J9
	 * pass 27: an A-MSDU of mac80211 on its list has one subframe per
	 * segment (the count holds if it is made linear at the ring).
	 */
	if (unlikely(brcms_ac_agg_stat()) && pt_att < 0 && !bcmc && fifo < 4) {
		brcms_ac_push_msdu(ac, (u8 *)wh, skb->len - room + extra,
				   chain != NULL,
				   nseg > 1 ? nseg : fl_nseg > 1 ? fl_nseg : 0);
		/* J9 pass 17b: checksum state of its MSDUs */
		if (ieee80211_is_data_qos(wh->frame_control))
			brcms_ac_push_cs(ac, skb, nseg);
	}
	/*
	 * J9 pass 17, part A: estimated airtime of the frame in the ring, at
	 * the nominal rate of its main block (ac_tx_airtime)
	 */
	air = brcms_ac_txpx_frame_air(len,
				      get_unaligned_le16(h + TXH_RATE0 + TXR_RATE),
				      ag.kind == AC_AGG_YES);

	/*
	 * J9 pass 11, part A: a frame chosen by the transmit probe has its
	 * body copied into a page of its own, posted behind a second
	 * descriptor; the header part stays here and is mapped as always.
	 * J9 pass 17: never an A-MSDU of the driver.
	 */
	/* J9 pass 27: nor a frame on its frag_list */
	if (unlikely(ac->txprobe.mode) && pt_att < 0 && !bcmc && !chain &&
	    fl_nseg == 1)
		brcms_ac_txprobe_prep(ac, skb, room, hdrlen,
				      !ieee80211_has_protected(wh->frame_control) ||
				      kslot >= 0, &tps);

	/*
	 * Frame ID and epoch in the order of the posting, then the mapping:
	 * the prefix is the last write to the buffer (clean-room spec 15 §3.3 step 6).
	 */
relock:
	ac_txlock(ac, true);
	i = tq->out;
	/*
	 * J9 pass 16: descriptors in use against the depth of the FIFO
	 * (ac_tx_depth); with its default, the thresholds of the rings of 64
	 * (hosttest/txpush.c).
	 */
	used = (tq->out + AC_TX_NDESC - tq->in) % AC_TX_NDESC;
	lim = brcms_ac_tx_lim(fifo);
	/*
	 * J9 pass 18, ac_tx_nostop: the mac80211 queue is not stopped, so a
	 * frame from outside a round (.tx) may come while the ring is at its
	 * depth: it may use the ring up to its size (the round never goes
	 * past the depth, brcms_ac_push_round). The depth stays the stop rule.
	 */
	rlim = ac->push.nostop && !defer && fifo < 4 ? AC_TX_NDESC - 2 : lim;
	/*
	 * J9 pass 27: a frame on its frag_list needs its fl_nseg descriptors
	 * under the refusal threshold (brcms_ac_txflx_fits); else it is made
	 * linear here, out of txlock, and the checks start again with one
	 * descriptor. Its buffer moves: the pointers into it are taken again,
	 * and an A-MSDU is logged now (C1 of clean-room spec 38) as a linear one.
	 */
	if (unlikely(fl_nseg > 1) && ac->tx_dma_on &&
	    !brcms_ac_txpx_refuse(used, rlim) &&
	    (!tq->mt || !brcms_ac_txflx_fits(used, rlim, fl_nseg, AC_TX_NDESC))) {
		spin_unlock_bh(&ac->txlock);
		fl_nseg = 1;
		if (!brcms_ac_txfl_flatten(ac, skb, AC_TXFLX_RING)) {
			skb_pull(skb, room);
			ac->st.tx_dropped++;
			ac_tx_refuse(ac, skb, NULL);
			return;
		}
		pre = skb->data;
		h = pre + ac->tx_pre;
		wh = (void *)(skb->data + room);
		if (zlog && nseg == 1) {
			zlog = false;
			if (brcms_ac_amsdu_tx_kind((u8 *)wh, skb->len - room) == 1)
				brcms_ac_amsdu_tx_posted(ac, (u8 *)wh,
							 skb->len - room, kslot,
							 r.type, r.type == 2 ?
							 r.rank % 8 : r.rank,
							 ac_rate_nss(&r), r.bw,
							 c0, c1,
							 ag.kind == AC_AGG_YES);
		}
		goto relock;
	}
	/*
	 * J9 pass 17b: an A-MSDU without copy needs its nseg descriptors,
	 * within the ring (the depth stays the rule for the first one).
	 */
	if (!ac->tx_dma_on || brcms_ac_txpx_refuse(used, rlim) ||
	    (nseg > 1 && (!tq->mt || used + nseg > AC_TX_NDESC - 1))) {
		if (ac->tx_dma_on && nseg > 1 && !brcms_ac_txpx_refuse(used, rlim))
			ac->adrv.c.zc_nofit++;
		else if (ac->tx_dma_on)
			ac->txp.ring_full++;
		spin_unlock_bh(&ac->txlock);
		brcms_ac_txprobe_drop(ac, &tps, false);
		skb_pull(skb, room);
		ac->st.tx_dropped++;
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	/*
	 * J9 pass 8: checked again under txlock, where the tune to a
	 * listen-only channel sets its state; a frame posted before is in the
	 * count of pending frames the tune waits for.
	 */
	if (brcms_ac_listen_tx_drop(ac)) {
		spin_unlock_bh(&ac->txlock);
		brcms_ac_txprobe_drop(ac, &tps, false);
		skb_pull(skb, room);
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	/* clean-room spec 24 §3.7 B (a): never a frame on a slot not holding its key */
	if (kslot >= 0 && !brcms_ac_key_tx_post(ac, info, kslot)) {
		spin_unlock_bh(&ac->txlock);
		brcms_ac_txprobe_drop(ac, &tps, false);
		skb_pull(skb, room);
		ac->st.tx_dropped++;
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	/* J9 pass 11: a probe frame needs two free descriptors */
	if (unlikely(tps.pg) && !brcms_ac_txpx_two(used, rlim))
		two = false;
	else
		two = tps.pg;
	if (kslot >= 0 && (bcmc ? ac->ks.bcmc_logged < 2 : ac->ks.tx_logged < 3)) {
		key_log = true;
		if (bcmc)
			ac->ks.bcmc_logged++;
		else
			ac->ks.tx_logged++;
	}
	tq->seq++;
	/* frame ID: FIFO in bits 2:0, counter and fragment in 14:5 (§3.8) */
	fid = (((tq->seq << 4) | (seqctl & IEEE80211_SCTL_FRAG)) << 5 &
	       0x7fe0) | fifo;
	put_unaligned_le16(fid, h + TXH_FID);
	new_run = true;
	if (ac->tx_pre)		/* also a block ack request: §3.8 of clean-room spec 20 */
		new_run = ac_epoch(ac, tq, sta, info, wh, &ag, h, pre) ||
			  ag.kind != AC_AGG_YES;
	if (ag.kind == AC_AGG_YES)
		ac->ag.tx_agg++;
	else if (ag.kind == AC_AGG_ALONE)
		ac->ag.tx_solo++;
	if (unlikely(tps.pg) && !two)	/* J9 pass 11: sent whole */
		brcms_ac_txprobe_drop(ac, &tps, true);
	/*
	 * J9 pass 12, part B: on the coherent path the body is not cleaned;
	 * the microcode header, the PLCP, the 802.11 and CCMP headers are, as
	 * before (never a frame of ac_pwrtest nor of the probe).
	 */
	/*
	 * J9 pass 17: an A-MSDU of the driver has a body the processor wrote
	 * (copied subframes): mapped whole, as before pass 12.
	 */
	/*
	 * J9 pass 27: a frame on its frag_list maps the linear part of its
	 * head here (skb_headlen; skb->len for any linear frame), the usual
	 * way, never the coherent one; its list is mapped below.
	 */
	mlen = two ? tps.hlen : skb_headlen(skb);
	if (unlikely(ac->coh.tx) && !two && pt_att < 0 && !chain &&
	    fl_nseg == 1 &&
	    brcms_ac_coh_tx_map(ac, skb, room + hdrlen +
				(ieee80211_has_protected(wh->frame_control) ?
				 IEEE80211_CCMP_HDR_LEN : 0), &pa)) {
		/* mapped */
	} else {
		if (unlikely(ac->coh.tx))
			ac->coh.tx_kept++;
		pa = dma_map_single(dma, skb->data, mlen, DMA_TO_DEVICE);
	}
	if (dma_mapping_error(dma, pa)) {
		/* J9 pass 17b: the key slot taken above is given back */
		brcms_ac_key_tx_taken(ac, skb->data + ac->tx_pre);
		spin_unlock_bh(&ac->txlock);
		brcms_ac_txprobe_drop(ac, &tps, false);
		skb_pull(skb, room);
		ac->st.tx_dropped++;
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	/*
	 * J9 pass 17b: the segments of the MSDUs joined, written and mapped
	 * now that nothing refuses the frame any more; undone if a mapping
	 * fails.
	 */
	if (nseg > 1 &&
	    !brcms_ac_adrv_zc_map(ac, skb, room, nseg, zpa, zlen, &zsub, zsl,
				  &zok)) {
		dma_unmap_single(dma, pa, mlen, DMA_TO_DEVICE);
		brcms_ac_key_tx_taken(ac, skb->data + ac->tx_pre);
		spin_unlock_bh(&ac->txlock);
		skb_pull(skb, room);
		ac->st.tx_dropped++;
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	/*
	 * J9 pass 27: the buffers of the list mapped now that nothing refuses
	 * the frame any more; the subframes are read over them only for the
	 * first A-MSDUs logged (C1 of clean-room spec 38).
	 */
	if (fl_nseg > 1 &&
	    !brcms_ac_txfl_map(ac, skb, room, fl_nseg, zpa, zlen,
			       zlog && brcms_ac_amsdu_tx_logging(ac), &zsub,
			       zsl, &zok)) {
		dma_unmap_single(dma, pa, mlen, DMA_TO_DEVICE);
		brcms_ac_key_tx_taken(ac, skb->data + ac->tx_pre);
		spin_unlock_bh(&ac->txlock);
		skb_pull(skb, room);
		ac->st.tx_dropped++;
		ac_tx_refuse(ac, skb, NULL);
		return;
	}
	tq->skb[i] = skb;
	tq->pa[i] = pa;
	tq->sess[i] = ag.kind == AC_AGG_ALONE;	/* bit 2 for a session frame */
	if (tq->mt) {
		tq->mt[i].nseg = 0;		/* J9 pass 17b: one descriptor */
		tq->mt[i].fl = 0;
	}
	nd = nseg > 1 ? nseg : fl_nseg;
	if (nd > 1) {
		/*
		 * J9 pass 17b, clean-room spec 39 §3.8 point 1: one descriptor per
		 * segment, start of frame on the first (this buffer: prefix,
		 * microcode header, 802.11 header, first subframe), end of
		 * frame and interrupt on the last; the frame is taken back by
		 * slot i, which keeps the count and the lengths. J9 pass 27:
		 * the same for a frame on its frag_list (mt[i].fl), its first
		 * descriptor carrying the linear part of the head only.
		 */
		unsigned int j;

		for (k = 1; k < nd; k++) {
			j = brcms_ac_txflx_slot(i, k, AC_TX_NDESC);
			tq->skb[j] = NULL;
			tq->pa[j] = zpa[k];
			tq->mt[j].nseg = 0;
			tq->mt[j].fl = 0;
			tq->mt[j].slen = zlen[k];
			ac->txd[fifo][j].addrlow = cpu_to_le32(lower_32_bits(zpa[k]));
			ac->txd[fifo][j].addrhigh = cpu_to_le32(AC_DMA_PCIE_H32);
			ac->txd[fifo][j].ctrl2 =
				cpu_to_le32(brcms_ac_txflx_ctrl2(zlen[k]));
			ac->txd[fifo][j].ctrl1 =
				cpu_to_le32(brcms_ac_txflx_ctrl1(k, nd, j,
								 AC_TX_NDESC));
		}
		tq->mt[i].nseg = nd;
		tq->mt[i].fl = fl_nseg > 1;
		ac->txd[fifo][i].addrlow = cpu_to_le32(lower_32_bits(pa));
		ac->txd[fifo][i].addrhigh = cpu_to_le32(AC_DMA_PCIE_H32);
		ac->txd[fifo][i].ctrl2 = cpu_to_le32(brcms_ac_txflx_ctrl2(mlen));
		ac->txd[fifo][i].ctrl1 =
			cpu_to_le32(brcms_ac_txflx_ctrl1(0, nd, i, AC_TX_NDESC));
		wmb();
		tq->out = brcms_ac_txflx_slot(i, nd, AC_TX_NDESC);
		goto posted;
	}
	if (unlikely(two)) {
		/*
		 * J9 pass 11, clean-room spec 39 §3.8 point 1: header part on slot i
		 * (start of frame), body on slot i + 1 (end of frame and
		 * interrupt), written before the first; the frame is taken
		 * back by slot i, which keeps the page.
		 */
		unsigned int j = (i + 1) % AC_TX_NDESC;

		tq->tp[i] = tps;
		tq->skb[j] = NULL;
		ac->txd[fifo][j].addrlow = cpu_to_le32(lower_32_bits(tps.pa));
		ac->txd[fifo][j].addrhigh = cpu_to_le32(AC_DMA_PCIE_H32);
		ac->txd[fifo][j].ctrl2 = cpu_to_le32(tps.blen & 0x7fff);
		ac->txd[fifo][j].ctrl1 = cpu_to_le32(AC_DD_EOF | AC_DD_IOC |
						     (j == AC_TX_NDESC - 1 ? AC_DD_EOT : 0));
		ac->txd[fifo][i].addrlow = cpu_to_le32(lower_32_bits(pa));
		ac->txd[fifo][i].addrhigh = cpu_to_le32(AC_DMA_PCIE_H32);
		ac->txd[fifo][i].ctrl2 = cpu_to_le32(tps.hlen & 0x7fff);
		ac->txd[fifo][i].ctrl1 = cpu_to_le32(AC_DD_SOF |
						     (i == AC_TX_NDESC - 1 ? AC_DD_EOT : 0));
		wmb();
		tq->out = (j + 1) % AC_TX_NDESC;
		goto posted;
	}
	ac->txd[fifo][i].addrlow = cpu_to_le32(lower_32_bits(pa));
	ac->txd[fifo][i].addrhigh = cpu_to_le32(AC_DMA_PCIE_H32);
	ac->txd[fifo][i].ctrl2 = cpu_to_le32(skb->len & 0x7fff);
	ac->txd[fifo][i].ctrl1 = cpu_to_le32(AC_DD_SOF | AC_DD_EOF | AC_DD_IOC |
					     (i == AC_TX_NDESC - 1 ? AC_DD_EOT : 0));
	wmb();
	tq->out = (i + 1) % AC_TX_NDESC;
posted:
	tq->pending++;
	/* J9 pass 27: the frame on its list, or linear (not the driver's) */
	if (unlikely(ac->txfl.on) && nseg <= 1)
		brcms_ac_txfl_posted(ac, fl_nseg, skb->len - room, fl_had);
	/* J9 pass 16: run of the frame, counts of ac_agg_stat (slot i) */
	brcms_ac_push_post(ac, tq, sta, i, used, ag.kind == AC_AGG_YES, new_run,
			   ag.tid, air);
	if (ac->tx_hold)	/* C1 of clean-room spec 28b: never during a hold */
		ac->temp.posted_in_hold++;
	if (bcmc) {
		/* clean-room spec 19 §3.8: ID of this frame, just before the DMA */
		brcms_ac_write_shm(ac, AC_M_BCMC_FID, fid);
		ac->ap.bcmc_tx++;
	}
	used = (tq->out + AC_TX_NDESC - tq->in) % AC_TX_NDESC;
	/* J9 pass 19, part A (ac_agg_hw): one post of 64, ring after it */
	if (unlikely(brcms_ac_agghw_on()) && ag.kind == AC_AGG_YES)
		brcms_ac_agghw_post(ac, fifo, used);
	kick_n = brcms_ac_tx_kick_n();
	/*
	 * J9 pass 17, part A: a data FIFO also stops at the airtime bound
	 * (ac_tx_airtime, 0 = off), the depth staying the ceiling.
	 */
	air_lim = fifo < 4 ? brcms_ac_tx_air_lim() : 0;
	air_stop = brcms_ac_txpx_air_stop(tq->air, air_lim);
	/* FIFO 4 is shared by the four queues: never stops one of them */
	if ((brcms_ac_txpx_stop(used, lim) || air_stop) && !tq->stopped &&
	    !bcmc) {
		tq->stopped = true;
		ac->txp.stops++;
		ac->push.c.q_stops++;		/* J9 pass 18 */
		if (!brcms_ac_txpx_stop(used, lim))
			ac->push.c.air_stops++;
		/*
		 * J9 pass 18, ac_tx_nostop: the stop stays in the driver, the
		 * round leaves the queue (brcms_ac_push_round).
		 */
		if (!ac->push.nostop)
			ieee80211_stop_queue(ac->hw, q);
		defer = false;		/* the round ends: written now */
	}
	if (defer && !bcmc && kick_n != 1 &&
	    (!kick_n || tq->unkicked + 1 < kick_n)) {
		/* J9 pass 16: written by brcms_ac_tx_kick at the end of the round */
		tq->kick = true;
		tq->unkicked++;
	} else {
		w32(ac, AC_TX_PTR(fifo), lower_32_bits(ac->txd_pa[fifo]) +
		    tq->out * sizeof(struct brcms_ac_dd));
		if (tq->kick)
			ac->push.c.kicks_n++;
		tq->kick = false;
		tq->unkicked = 0;
	}
	ac->st.tx++;
	spin_unlock_bh(&ac->txlock);
	/* J9 pass 17b: C1 of clean-room spec 38 for an A-MSDU on several descriptors */
	if (zlog)
		brcms_ac_amsdu_tx_posted_seg(ac, zra, zprot,
					     len - 4 - (kslot >= 0 ?
							IEEE80211_CCMP_MIC_LEN : 0),
					     zsub, zsl, zok, kslot, r.type,
					     r.type == 2 ? r.rank % 8 : r.rank,
					     ac_rate_nss(&r), r.bw, c0, c1,
					     ag.kind == AC_AGG_YES);
	/* B5, B8 of clean-room spec 24, from copies: the frame may be gone already */
	if (key_log)
		ac_info(ac, "J6b-24-%s: frame to %pM on FIFO %d: 0x64 %02x, 0x65 %02x; 0x0A %u = buffer %u + %d (%s); MAC control %04x %04x; protected %u, extended IV %u\n",
			bcmc ? "B8" : "B5", klog.ra, fifo, AC_KEY_ALGO_CCMP << 4,
			kslot, len, klog.blen, (int)len - (int)klog.blen,
			len == klog.blen + 12 ? "ok" : "NOT 12", c0, c1,
			klog.prot, klog.ext);
}

/* ---------------------------------------------------------------------- */
/* Status (clean-room spec 15 §3.5, §4.2; clean-room spec 17 §3.4; clean-room spec 15b §3.8)                */
/* ---------------------------------------------------------------------- */

static struct sk_buff *ac_ring_take(struct brcms_ac *ac, int fifo, bool *wake)
{
	struct brcms_ac_txq *tq = &ac->txq[fifo];
	struct sk_buff *skb;
	unsigned int i, used;

	*wake = false;
	if (tq->in == tq->out)
		return NULL;
	i = tq->in;
	skb = tq->skb[i];
	tq->skb[i] = NULL;
	tq->last_sess = tq->sess[i];
	if (tq->pending)
		tq->pending--;
	if (unlikely(tq->tp[i].pg)) {
		/* J9 pass 11: a probe frame, on two descriptors */
		tq->in = (i + 2) % AC_TX_NDESC;
		dma_unmap_single(ac->core->dma_dev, tq->pa[i], tq->tp[i].hlen,
				 DMA_TO_DEVICE);
		brcms_ac_txprobe_done(ac, &tq->tp[i]);
	} else if (tq->mt && tq->mt[i].nseg > 1) {
		/*
		 * J9 pass 17b: an A-MSDU without copy, on nseg slots: every
		 * segment unmapped, the headers of the MSDUs joined put back
		 * before they go back to mac80211 with it. J9 pass 27: a frame
		 * on its frag_list (fl), the linear part of its head on the
		 * first slot, nothing to put back.
		 */
		unsigned int n = brcms_ac_txflx_slots(tq->mt[i].nseg), k, j;

		dma_unmap_single(ac->core->dma_dev, tq->pa[i], skb_headlen(skb),
				 DMA_TO_DEVICE);
		for (k = 1; k < n; k++) {
			j = brcms_ac_txflx_slot(i, k, AC_TX_NDESC);
			dma_unmap_single(ac->core->dma_dev, tq->pa[j],
					 tq->mt[j].slen, DMA_TO_DEVICE);
		}
		if (!tq->mt[i].fl)
			brcms_ac_adrv_zc_undo(skb, n - 1);
		tq->mt[i].nseg = 0;
		tq->mt[i].fl = 0;
		tq->in = brcms_ac_txflx_slot(i, n, AC_TX_NDESC);
	} else {
		tq->in = (i + 1) % AC_TX_NDESC;
		/* J9 pass 27: skb_headlen, skb->len for a linear frame */
		dma_unmap_single(ac->core->dma_dev, tq->pa[i], skb_headlen(skb),
				 DMA_TO_DEVICE);
	}
	brcms_ac_key_tx_taken(ac, skb->data + ac->tx_pre);	/* clean-room spec 24 §3.7 B c */
	brcms_ac_push_taken(ac, tq, i);		/* J9 pass 16: runs in the ring */
	used = (tq->out + AC_TX_NDESC - tq->in) % AC_TX_NDESC;
	/*
	 * J9 pass 17: the airtime bound too (always true when it is off).
	 * J9 pass 18: the wake gap is ac_tx_wake_gap (default 7, as before).
	 */
	if (tq->stopped &&
	    brcms_ac_txpx_wake_at(used, brcms_ac_tx_lim(fifo),
				  brcms_ac_tx_wake_gap(brcms_ac_tx_lim(fifo))) &&
	    brcms_ac_txpx_air_wake(tq->air, fifo < 4 ? brcms_ac_tx_air_lim() : 0)) {
		tq->stopped = false;
		*wake = fifo < 4;
		ac->txp.wakes += *wake;
	}
	return skb;
}

/*
 * J9 pass 18, part B: a data FIFO whose ring came under the wake threshold
 * at a status (interrupt thread). As before, its mac80211 queue is woken
 * at once; with ac_tx_wake_batch, at the end of the status pass; with
 * ac_tx_nostop, the queue was never stopped and a round is asked at the end
 * of the pass (brcms_ac_push_status_end). Never during a hold (clean-room spec 28b
 * §3.4).
 */
static void ac_wake_fifo(struct brcms_ac *ac, int fifo)
{
	if (READ_ONCE(ac->tx_hold) || fifo >= 4)
		return;
	if (ac->push.nostop) {
		ac->push.txw_round |= BIT(AC_FIFO2Q(fifo));
		return;
	}
	if (brcms_ac_tx_wake_batch()) {
		ac->push.txw_pend |= BIT(fifo);
		return;
	}
	ac->push.c.wk_status++;
	ieee80211_wake_queue(ac->hw, AC_FIFO2Q(fifo));
}

static unsigned int ac_hist_bin(unsigned int n)
{
	return n <= 1 ? 0 : n <= 4 ? 1 : n <= 8 ? 2 : n <= 16 ? 3 :
	       n <= 32 ? 4 : n <= 64 ? 5 : 6;
}

static u16 ac_txh16(struct brcms_ac *ac, struct sk_buff *skb, unsigned int off)
{
	return get_unaligned_le16(skb->data + ac->tx_pre + off);
}

/*
 * J7 diagnosis: VHT frames with a status, by width (first PHY word bits
 * 15:14) and streams (third word bits 5:4) of block 0, header still there
 */
static void ac_vht_tally(struct brcms_ac *ac, struct sk_buff *skb,
			 unsigned int n, unsigned int acked)
{
	u16 p0 = ac_txh16(ac, skb, TXH_RATE0 + TXR_PHYCTL0);
	u16 p2 = ac_txh16(ac, skb, TXH_RATE0 + TXR_PHYCTL2);
	unsigned int bw = p0 >> 14, ss = (p2 >> 4) & 3;

	brcms_ac_bf_tx_status(ac, p0, p2, n, acked);	/* J9 pass 4: S3, F8 */
	if ((p0 & 3) != 3 || bw > 2 || ss > 2)
		return;
	ac->ws.vht_sent[bw][ss] += n;
	ac->ws.vht_acked[bw][ss] += acked;
}

/* Blocks of a posted frame: up to the one with bit 5 of its command */
static unsigned int ac_txh_nblk(struct brcms_ac *ac, struct sk_buff *skb)
{
	unsigned int k;

	for (k = 0; k < AC_TX_NBLK; k++)
		if (ac_txh16(ac, skb, TXH_RATE0 + k * AC_TX_BLK_LEN +
			     TXR_RTSCTL) & RTSC_LAST)
			return k + 1;
	return 1;
}

/*
 * Counts of block k when bit 1 of the second MAC control word is 0 (clean-room spec 15
 * §4.2, clean-room spec 17 §3.4, clean-room spec 20 §4.2): A3 byte 0 sent and byte 1 acknowledged
 * at the main rate, bytes 2 and 3 at the first fallback; A4 the same for
 * blocks 2 and 3 [DÉDUIT, essay C8].
 */
static void ac_blk_counts(const u32 *a, unsigned int k, u8 *sent, u8 *acked)
{
	u32 w = a[2 + k / 2];
	unsigned int sh = (k & 1) * 16;

	*sent = (w >> sh) & 0xff;
	*acked = (w >> (sh + 8)) & 0xff;
}

/*
 * Rates of a frame with several blocks given back to mac80211: block k is
 * control.rates[k] (brcms_ac_xmit), so status.rates[k] keeps its index and
 * flags and gets the count of block k, up to the last block used; the next
 * entry closes the series. A block skipped before the last one used counts
 * one attempt, so that minstrel walks the series to the rate of the
 * success (it gives the success to the last valid entry).
 */
static void ac_status_rates(struct ieee80211_tx_info *info, const u8 *cnt,
			    unsigned int nb)
{
	unsigned int k, last = 0;

	for (k = 0; k < nb; k++)
		if (cnt[k])
			last = k;
	for (k = 0; k <= last; k++)
		info->status.rates[k].count = clamp_t(u8, cnt[k], 1, 31);
	if (last + 1 < IEEE80211_TX_MAX_RATES)
		info->status.rates[last + 1].idx = -1;
}

/*
 * J9 pass 16, ac_agg_stat: what closed an aggregate of got frames, read
 * from the ring as it is at the status, txlock held, headers still on the
 * frames (ac_txpushx.h for the order of the causes). first: slot of its
 * first frame. The frame behind is the oldest one still in the ring.
 * J9 pass 19: returns the cause, -1 when not counted.
 */
static int ac_push_agg(struct brcms_ac *ac, struct brcms_ac_txq *tq,
		       struct sk_buff *const *f, unsigned int got,
		       unsigned int first)
{
	struct brcms_ac_txpx_agg a = { };
	const struct brcms_ac_txmeta *ml, *mn = NULL;
	struct sk_buff *nx;
	u32 now, bytes = 0, r500, irq, lat = U32_MAX;
	u16 durdens;
	unsigned int i, cause;
	int gap = -1;

	if (!brcms_ac_agg_stat() || !got || !tq->mt)
		return -1;
	now = (u32)ktime_get_ns();
	/* J9 pass 17: time of the last transmit status interrupt */
	irq = READ_ONCE(ac->push.tfs_t);
	if (irq && (s32)(now - irq) >= 0)
		lat = (now - irq) / 1000;
	r500 = ac_txh16(ac, f[0], TXH_RATE0 + TXR_RATE);
	for (i = 0; i < got; i++)
		bytes += brcms_ac_txpx_sub_bytes(ac_txh16(ac, f[i], TXH_FRMLEN));
	a.n = got;
	a.maxn = f[0]->data[ac->tx_pre + TXH_AMPDU_MAXN];
	a.win = f[0]->data[ac->tx_pre + TXH_AMPDU_WIN] + 1u;
	durdens = ac_txh16(ac, f[0], TXH_AMPDU_DUR);
	a.maxdur_us = (u32)(durdens >> 4) * 16;
	a.sn0 = IEEE80211_SEQ_TO_SN(ac_txh16(ac, f[0], TXH_SEQ));
	a.air_us = brcms_ac_txpx_air_us(bytes, r500);
	ml = &tq->mt[tq->last_slot];
	nx = tq->in != tq->out ? tq->skb[tq->in] : NULL;
	if (nx) {
		mn = &tq->mt[tq->in];
		a.next = true;
		a.next_run = mn->agg && ml->agg && mn->run == ml->run;
		a.next_sn = IEEE80211_SEQ_TO_SN(ac_txh16(ac, nx, TXH_SEQ));
		a.next_air_us = brcms_ac_txpx_air_us(
			brcms_ac_txpx_sub_bytes(ac_txh16(ac, nx, TXH_FRMLEN)), r500);
		a.next_age_us = mn->t ? (now - mn->t) / 1000 : U32_MAX;
	}
	cause = brcms_ac_txpx_close(&a);
	/*
	 * J9 pass 17, question 1: "other" judged again at the interrupt time
	 * (the status is read later, by the interrupt thread)
	 */
	if (cause == AC_TXPX_CL_OTHER && mn && mn->t && lat != U32_MAX)
		gap = brcms_ac_txpx_bin_gap((s32)(irq - mn->t) / 1000, a.air_us);
	brcms_ac_push_close(ac, cause, got,
			    tq->mt[first].t ? (now - tq->mt[first].t) / 1000 : 0,
			    bytes, gap, lat,
			    nx ? brcms_ac_txpx_sub_bytes(ac_txh16(ac, nx, TXH_FRMLEN)) :
				 0);	/* J9 pass 18 */
	return cause;
}

/*
 * Status of an aggregate (clean-room spec 20 §3.6, §3.7, §4.2): the frame taken from
 * the ring carries bit 6; the status covers it and the n - 1 next frames of
 * the same ring, frame of rank i acknowledged when bit i of B2 (ranks 0 to
 * 31) or B3 (32 to 63) is set, whatever the suppression cause. A1 bit 15
 * and the intermediate bit are not looked at. Nothing is posted again: a
 * frame not acknowledged goes back to mac80211 as failed, and the last one
 * carries IEEE80211_TX_STAT_AMPDU_NO_BACK so that mac80211 sends the block
 * ack request (§3.8). The first frame carries the summary for the rate
 * control (IEEE80211_TX_STAT_AMPDU, n, acknowledged).
 */
static void ac_txs_agg(struct brcms_ac *ac, int fifo, struct sk_buff *first,
		       const u32 *a, const u32 *b, bool wake)
{
	struct sk_buff *f[64];
	struct ieee80211_tx_info *info;
	unsigned int n = (a[0] >> 8) & 0x7f, got = 1, i, nack = 0, nb6 = 1;
	u8 supr = (a[0] >> 4) & 0xf;
	u16 c1 = ac_txh16(ac, first, TXH_MACCTL1), sn0, sn1;
	u32 sent, acked3, tries;
	unsigned int nb = ac_txh_nblk(ac, first), k;
	u8 cnt[AC_TX_NBLK] = { }, s8b, a8b;
	bool multi = !(c1 & TXC1_FIXED_RATE) && nb > 1, fb_used = false;
	int last_lost = -1;
	char more[200];
	bool w, ack;
	unsigned int first_slot;
	int cause;

	if (n > 64) {
		ac->ag.st_big++;
		n = 64;
	}
	f[0] = first;
	ac_txlock(ac, false);
	first_slot = ac->txq[fifo].last_slot;	/* J9 pass 16 */
	while (got < n) {
		f[got] = ac_ring_take(ac, fifo, &w);
		if (!f[got])
			break;
		wake |= w;
		got++;
	}
	/* J9 pass 16 (ac_agg_stat): what closed it, ring as it is now */
	cause = ac_push_agg(ac, &ac->txq[fifo], f, got, first_slot);
	/* J9 pass 19, part A (ac_agg_hw): what the aggregator sees now */
	if (unlikely(brcms_ac_agghw_on()))
		brcms_ac_agghw_status(ac, fifo, got,
				      (ac->txq[fifo].out + AC_TX_NDESC -
				       ac->txq[fifo].in) % AC_TX_NDESC, cause);
	/* J9 pass 17b: average size, for the hold of the driver's A-MSDUs */
	WRITE_ONCE(ac->txq[fifo].agg16,
		   brcms_ac_txpx_agg_avg(ac->txq[fifo].agg16, got));
	spin_unlock_bh(&ac->txlock);
	if (got < n)
		ac->ag.st_short++;

	/* A3 (§4.2): by bit 1 of the second MAC control word */
	if (c1 & TXC1_FIXED_RATE) {
		sent = a[2] & 0xffff;
		acked3 = a[2] >> 16;
	} else {
		sent = (a[2] & 0xff) + ((a[2] >> 16) & 0xff);
		acked3 = ((a[2] >> 8) & 0xff) + (a[2] >> 24);
	}
	for (i = 0; i < got; i++) {
		ack = i < 32 ? b[1] & BIT(i) : b[2] & BIT(i - 32);
		if (ack)
			nack++;
		else
			last_lost = i;
		if (i && (ac_txh16(ac, f[i], TXH_MACCTL0) & AC_TXC0_AMPDU))
			nb6++;
	}
	ac_vht_tally(ac, f[0], got, nack);
	ac->ag.st++;
	ac->ag.hist[ac_hist_bin((a[0] >> 8) & 0x7f)]++;
	ac->ag.st_frames += got;
	ac->ag.st_acked += nack;
	ac->ag.st_lost += got - nack;
	ac->ag.st_nob6 += got - nb6;
	if (brcms_ac_ampdu_log_more(ac)) {
		sn0 = IEEE80211_SEQ_TO_SN(ac_txh16(ac, f[0], TXH_SEQ));
		sn1 = IEEE80211_SEQ_TO_SN(ac_txh16(ac, f[got - 1], TXH_SEQ));
		snprintf(more, sizeof(more),
			 "FIFO %d, ID %04x, n %u (%u taken, %u with bit 6), cause %u; bitmap: %u acked of %u%s; A3: sent %u, acked %u (%s); sequence %u to %u",
			 fifo, a[0] >> 16, n, got, nb6, supr, nack, got,
			 nack == got ? " (2^n - 1)" : "", sent, acked3,
			 acked3 == nack ? "= bitmap" : "DIFFERS from the bitmap",
			 sn0, sn1);
		brcms_ac_ampdu_log_status(ac, "J6-20-E4", a, b, more);
	}

	/* attempts of the aggregate for the rate control, as Apple's ratio */
	tries = clamp_t(u32, DIV_ROUND_UP(sent ? sent : got, got), 1, 15);
	/*
	 * J7 correction: with several blocks, the same ratio block by block
	 * (A3 by bytes; A4 for blocks 2 and 3, only read with three or four
	 * blocks); a block not used counts 0.
	 */
	if (multi) {
		for (k = 0; k < nb; k++) {
			ac_blk_counts(a, k, &s8b, &a8b);
			cnt[k] = s8b ? clamp_t(u32, DIV_ROUND_UP(s8b, got), 1, 15) :
				       0;
			fb_used |= k && s8b;
		}
		ac->ws.fb_agg++;
		if (fb_used) {
			ac->ws.fb_agg_used++;
			ac->ws.fb_agg_frames += got;
		}
	}
	for (i = 0; i < got; i++) {
		ack = i < 32 ? b[1] & BIT(i) : b[2] & BIT(i - 32);
		/* J9 pass 7, C1 of clean-room spec 38: by kind of frame, header still there */
		if (ac->atx.on)
			brcms_ac_amsdu_tx_status(ac,
				brcms_ac_amsdu_tx_kind(f[i]->data + ac->tx_pre + TXH_LEN,
						       f[i]->len - ac->tx_pre - TXH_LEN),
				true, ack, 0, supr);
		skb_pull(f[i], ac->tx_pre + TXH_LEN);
		info = IEEE80211_SKB_CB(f[i]);
		ieee80211_tx_info_clear_status(info);
		if (i || !multi)
			info->status.rates[1].idx = -1;
		ac->st.txs++;
		ac->st.txs_supr[supr]++;
		if (ack) {
			info->flags |= IEEE80211_TX_STAT_ACK;
			ac->st.txs_ack++;
		} else {
			ac->st.txs_noack++;
			if ((int)i == last_lost && supr != 1) {
				info->flags |= IEEE80211_TX_STAT_AMPDU_NO_BACK;
				ac->ag.bar++;
			}
		}
		if (!i) {
			if (supr && !sent) {
				info->status.rates[0].idx = -1;	/* never sent */
			} else {
				info->flags |= IEEE80211_TX_STAT_AMPDU;
				info->status.ampdu_len = got;
				info->status.ampdu_ack_len = nack;
				if (multi)
					ac_status_rates(info, cnt, nb);
				else
					info->status.rates[0].count = tries;
			}
		}
		ac_skb_done(ac, f[i], true, false);
	}
	if (wake)	/* 28b §3.4: hold kept; J9 pass 18 */
		ac_wake_fifo(ac, fifo);
}

static void ac_txs_one(struct brcms_ac *ac, const u32 *a, const u32 *b)
{
	u16 fid = a[0] >> 16, hfid, c0, c1;
	u8 nb = (a[0] >> 8) & 0x7f, supr = (a[0] >> 4) & 0xf;
	u8 tries = a[2] & 0xff, cnt[AC_TX_NBLK] = { };
	unsigned int nblk, k;
	bool ack = a[0] & BIT(15), wake, sess, multi;
	struct ieee80211_tx_info *info;
	struct sk_buff *skb;
	int fifo = fid & 7;
	char more[120];

	if (fifo >= AC_TX_NFIFOS) {
		ac->st.txs_bad++;
		return;
	}
	ac_txlock(ac, false);
	skb = ac_ring_take(ac, fifo, &wake);
	/*
	 * Session frame sent alone: as bit 2 of the second word before J7;
	 * a VHT frame out of any session carries the bit too (clean-room spec 26 §3.2)
	 * but is not one.
	 */
	sess = skb && ac->txq[fifo].last_sess;
	/* clean-room spec 19 §3.8: MHF2_TXBCMC_NOW dropped once FIFO 4 is empty */
	if (fifo == AC_BCMC_FIFO && !ac->txq[fifo].pending &&
	    (ac->host_flags[1] & AC_MHF2_TXBCMC_NOW))
		schedule_work(&ac->ap.hf_work);
	spin_unlock_bh(&ac->txlock);
	if (!skb) {			/* §3.5 step 1: status dropped */
		ac->st.txs_bad++;
		return;
	}
	hfid = ac_txh16(ac, skb, TXH_FID);
	c0 = ac_txh16(ac, skb, TXH_MACCTL0);
	c1 = ac_txh16(ac, skb, TXH_MACCTL1);
	/* clean-room spec 20 §3.6 step 2: bit 6 of the frame taken sends to the aggregate */
	if ((c0 & AC_TXC0_AMPDU) && hfid == fid && nb) {
		ac_txs_agg(ac, fifo, skb, a, b, wake);
		return;
	}
	/*
	 * J7 correction: a frame with several blocks (bit 1 of the second
	 * word at 0) has its counts by block, A3 by bytes (clean-room spec 15 §4.2,
	 * clean-room spec 17 §3.4); its tries are their sum over the blocks posted.
	 */
	nblk = ac_txh_nblk(ac, skb);
	multi = !(c1 & TXC1_FIXED_RATE) && nblk > 1;
	if (multi && hfid == fid && nb) {
		u8 s8b, a8b, acks = 0;
		bool at_fb = false, ack_fb = false;

		tries = 0;
		for (k = 0; k < nblk; k++) {
			ac_blk_counts(a, k, &s8b, &a8b);
			cnt[k] = s8b;
			tries += s8b;
			acks += a8b;
			at_fb |= k && s8b;
			ack_fb |= k && a8b;
			ac->ws.fb_sent[k] += s8b;
			ac->ws.fb_acked[k] += a8b;
		}
		ac->ws.fb_st++;
		ac->ws.fb_used += at_fb;
		ac->ws.fb_ack_at_fb += ack && ack_fb;
		if (!supr && ack != !!acks)
			ac->ws.fb_ack_differ++;
		if (ac->ws.fb_st_logged < 12 &&
		    (ac->ws.fb_st_logged < 4 || at_fb)) {
			ac->ws.fb_st_logged++;
			ac_info(ac, "J7-17-F2: frame alone, %u blocks: FIFO %d, ID %04x, n %u, A1 bit 15 (acked) %u, cause %u; A3 %08x A4 %08x B2 %08x; sent/acked by block %u/%u %u/%u %u/%u %u/%u; %s\n",
				nblk, fifo, fid, nb, ack, supr, a[2], a[3],
				b[1], a[2] & 0xff, (a[2] >> 8) & 0xff,
				(a[2] >> 16) & 0xff, a[2] >> 24, a[3] & 0xff,
				(a[3] >> 8) & 0xff, (a[3] >> 16) & 0xff,
				a[3] >> 24,
				supr || ack == !!acks ? "A1 bit 15 = acknowledged bytes" :
				"A1 bit 15 DIFFERS from the acknowledged bytes");
		}
	}
	/* §3.9: frame of a session sent alone, E3 */
	if (sess) {
		ac->ag.solo_st++;
		ac->ag.solo_ack += ack;
		if (brcms_ac_ampdu_log_more(ac)) {
			snprintf(more, sizeof(more),
				 "frame of a session alone: FIFO %d, ID %04x (header %04x), n %u, A1 bit 15 %u, cause %u, B2 %08x, sequence %u",
				 fifo, fid, hfid, nb, ack, supr, b[1],
				 IEEE80211_SEQ_TO_SN(ac_txh16(ac, skb, TXH_SEQ)));
			brcms_ac_ampdu_log_status(ac, "J6-20-E3", a, b, more);
		}
	}
	/* V5 of clean-room spec 26: VHT frame out of any session, bit 2 set */
	if (!sess && (c1 & AC_TXC1_ALONE) && ac->ws.vht_st_logged < 6) {
		ac->ws.vht_st_logged++;
		ac_info(ac, "J7-26-V5: VHT frame alone (bit 2 of the second word, no session): FIFO %d, ID %04x (header %04x), n %u, A1 bit 15 (acked) %u, cause %u, tries %u; PHY word 0 %04x\n",
			fifo, fid, hfid, nb, ack, supr, tries,
			ac_txh16(ac, skb, TXH_RATE0 + TXR_PHYCTL0));
	}
	if (hfid == fid && nb && !(supr && !tries) &&
	    !(IEEE80211_SKB_CB(skb)->flags & IEEE80211_TX_CTL_NO_ACK))
		ac_vht_tally(ac, skb, 1, ack);
	/* J9 pass 7, C1 of clean-room spec 38: by kind of frame, header still there */
	if (ac->atx.on && hfid == fid && nb && !(supr && !tries))
		brcms_ac_amsdu_tx_status(ac,
			brcms_ac_amsdu_tx_kind(skb->data + ac->tx_pre + TXH_LEN,
					       skb->len - ac->tx_pre - TXH_LEN),
			false, ack, tries, supr);
	skb_pull(skb, ac->tx_pre + TXH_LEN);
	info = IEEE80211_SKB_CB(skb);
	ieee80211_tx_info_clear_status(info);
	if (!multi)
		info->status.rates[1].idx = -1;

	ac->st.txs++;
	ac->st.txs_supr[supr]++;
	if (hfid != fid || !nb) {
		/* §3.5 step 2: freed without more processing */
		ac->st.txs_bad++;
		info->status.rates[0].idx = -1;
	} else if (supr && !tries) {
		info->status.rates[0].idx = -1;	/* never sent */
	} else {
		if (multi)
			ac_status_rates(info, cnt, nblk);
		else
			info->status.rates[0].count = max_t(u8, tries, 1);
		if (info->flags & IEEE80211_TX_CTL_NO_ACK) {
			if (!supr)
				info->flags |= IEEE80211_TX_STAT_NOACK_TRANSMITTED;
		} else if (ack) {
			info->flags |= IEEE80211_TX_STAT_ACK;
			ac->st.txs_ack++;
		} else {
			ac->st.txs_noack++;
		}
	}
	if (sess && hfid == fid && nb) {
		/* a frame mac80211 meant for an aggregate still feeds its rates */
		if ((info->flags & IEEE80211_TX_CTL_AMPDU) &&
		    info->status.rates[0].idx >= 0) {
			info->flags |= IEEE80211_TX_STAT_AMPDU;
			info->status.ampdu_len = 1;
			info->status.ampdu_ack_len = ack;
		}
		/* clean-room spec 20 §3.9: block ack request after a loss, unless cause 1 */
		if (!ack && supr != 1) {
			info->flags |= IEEE80211_TX_STAT_AMPDU_NO_BACK;
			ac->ag.bar++;
		}
	}
	if (wake)	/* 28b §3.4: hold kept; J9 pass 18 */
		ac_wake_fifo(ac, fifo);
	ac_skb_done(ac, skb, info->status.rates[0].idx >= 0, ack);
}

/* MI_TFS: every status available, in two packets of four words (§3.5) */
void brcms_ac_txstatus(struct brcms_ac *ac)
{
	bool prof = brcms_ac_tx_prof();
	u64 t0 = prof ? ktime_get_ns() : 0, t;
	u32 a[4], b[4];
	int n, i, bad = 0;

	r32(ac, AC_D11_TSF_TIMERLOW);					/* 1 */
	for (n = 0; n < 4 * AC_TX_NDESC; n++) {
		a[0] = r32(ac, AC_D11_TXSTATUS(0));			/* 2 */
		if (a[0] == 0xffffffff || !(a[0] & 1))
			break;
		for (i = 1; i < 4; i++)					/* 3 */
			a[i] = r32(ac, AC_D11_TXSTATUS(i));
		for (i = 0; i < 4; i++)					/* 4 */
			b[i] = r32(ac, AC_D11_TXSTATUS(i));
		if (!(b[0] & 1)) {
			ac->st.txs_bad++;
			bad++;
			continue;
		}
		ac_txs_one(ac, a, b);
	}
	/* J9 pass 7: the frames of the turn, given back by list */
	if (ac->txs_batch)
		ac_txs_up(ac);
	/* J9 pass 17: an open A-MSDU of the driver whose ring went low */
	brcms_ac_adrv_status(ac);
	/* J9 pass 19: a session waiting for a lot gets a round (ac_tx_lot) */
	brcms_ac_push_lot_status(ac);
	/* J9 pass 18: deferred wakes, rounds asked (nothing by default) */
	if (ac->push.txw_pend || ac->push.txw_round)
		brcms_ac_push_status_end(ac);
	if (prof) {
		/* reads: TSF, 8 per status, the first word that ended the loop */
		t = ktime_get_ns() - t0;
		ac->txp.turns++;
		ac->txp.txs_ns += t;
		if (t > ac->txp.txs_max)
			ac->txp.txs_max = t;
		ac->txp.statuses += n - bad;
		ac->txp.bad += bad;
		ac->txp.reads += 1 + 8 * n + (n < 4 * AC_TX_NDESC);
	}
	brcms_ac_loop_status(ac, n);	/* J8 pass 2: guard after the first frames */
	/*
	 * Clean-room spec 28b §3.4 step 4 (clean-room spec 15b §3.6): the chain change waiting is
	 * played once the FIFOs 0 to 3 are empty, at the end of a status
	 * (under the mutex, from a work).
	 */
	if (READ_ONCE(ac->tx_hold) && !brcms_ac_tx_pending03(ac))
		schedule_work(&ac->txc_work);
}

/*
 * Clean-room spec 28b §3.4 step 3, clean-room spec 15b §3.6 point 2: while a chain change waits,
 * no new frame is handed to the hardware. The four queues of mac80211 stop
 * (frames stay in its queues, their rate not yet chosen); the status path
 * does not wake them while the hold lasts. Released: each queue wakes
 * unless its ring is full.
 */
void brcms_ac_tx_hold(struct brcms_ac *ac, bool on)
{
	bool stopped[4];
	int q;

	spin_lock_bh(&ac->txlock);
	ac->tx_hold = on;
	for (q = 0; q < 4; q++)
		stopped[q] = ac->txq[AC_Q2FIFO(q)].stopped;
	spin_unlock_bh(&ac->txlock);
	if (!ac->hw_up)
		return;
	if (on) {
		ieee80211_stop_queues(ac->hw);
		return;
	}
	/*
	 * J9 pass 18, ac_tx_nostop: a full ring never stops its mac80211
	 * queue, so every queue is woken from the hold, and each gets a round.
	 */
	for (q = 0; q < 4; q++)
		if (!stopped[q] || ac->push.nostop) {
			ac->push.c.wk_hold++;
			ieee80211_wake_queue(ac->hw, q);
		}
	brcms_ac_push_kick_all(ac);
}

/* Frames pending in the FIFOs 0 to 3 (clean-room spec 15b §3.6) */
unsigned int brcms_ac_tx_pending03(struct brcms_ac *ac)
{
	unsigned int n = 0;
	int f;

	spin_lock_bh(&ac->txlock);
	for (f = 0; f < 4; f++)
		n += ac->txq[f].pending;
	spin_unlock_bh(&ac->txlock);
	return n;
}

/*
 * Flush of the transmit rings, host side (clean-room spec 15b §3.7, clean-room spec 18 §3.5): the
 * DMA is stopped (core reset); every frame still in a ring goes back to
 * mac80211 as not acknowledged, without status of the hardware.
 */
void brcms_ac_tx_flush_rings(struct brcms_ac *ac)
{
	struct ieee80211_tx_info *info;
	struct sk_buff *skb;
	unsigned int n = 0;
	bool wake;
	int f;

	for (f = 0; f < AC_TX_NFIFOS; f++) {
		for (;;) {
			spin_lock_bh(&ac->txlock);
			skb = ac_ring_take(ac, f, &wake);
			spin_unlock_bh(&ac->txlock);
			if (!skb)
				break;
			skb_pull(skb, ac->tx_pre + TXH_LEN);
			info = IEEE80211_SKB_CB(skb);
			ieee80211_tx_info_clear_status(info);
			info->status.rates[0].idx = -1;
			ac_skb_drop(ac, skb);
			n++;
		}
		spin_lock_bh(&ac->txlock);
		ac->txq[f].in = ac->txq[f].out = 0;
		ac->txq[f].pending = 0;
		ac->txq[f].stopped = false;
		memset(&ac->txq[f].ep, 0, sizeof(ac->txq[f].ep));
		ac->txq[f].open_runs = 0;	/* J9 pass 16 */
		ac->txq[f].kick = false;
		ac->txq[f].unkicked = 0;
		ac->txq[f].air = 0;		/* J9 pass 17 */
		/* J9 pass 19: every frame was taken, the table is empty already */
		memset(ac->txq[f].flt, 0, sizeof(ac->txq[f].flt));
		spin_unlock_bh(&ac->txlock);
	}
	if (n)
		ac_info(ac, "J6-18-C12: %u frames of the rings given back to mac80211 without status\n",
			n);
}

/* J9 pass 17: descriptors in use in the ring of fifo */
unsigned int brcms_ac_tx_used(struct brcms_ac *ac, int fifo)
{
	struct brcms_ac_txq *tq = &ac->txq[fifo];
	unsigned int used;

	spin_lock_bh(&ac->txlock);
	used = (tq->out + AC_TX_NDESC - tq->in) % AC_TX_NDESC;
	spin_unlock_bh(&ac->txlock);
	return used;
}

bool brcms_ac_tx_idle(struct brcms_ac *ac)
{
	bool idle = true;
	int f;

	spin_lock_bh(&ac->txlock);
	for (f = 0; f < AC_TX_NFIFOS; f++)
		idle &= !ac->txq[f].pending;
	spin_unlock_bh(&ac->txlock);
	return idle;
}

/*
 * J9 pass 16: end of a round of the driver's push: the end pointer of each
 * FIFO with frames posted and not yet announced is written (clean-room spec 15 §3.4
 * point 3). Nothing when the DMA is off (the rings are flushed then).
 */
void brcms_ac_tx_kick(struct brcms_ac *ac)
{
	struct brcms_ac_txq *tq;
	int f;

	spin_lock_bh(&ac->txlock);
	for (f = 0; f < 4; f++) {
		tq = &ac->txq[f];
		if (!tq->kick)
			continue;
		if (ac->tx_dma_on)
			w32(ac, AC_TX_PTR(f), lower_32_bits(ac->txd_pa[f]) +
			    tq->out * sizeof(struct brcms_ac_dd));
		tq->kick = false;
		tq->unkicked = 0;
		ac->push.c.kicks++;
	}
	spin_unlock_bh(&ac->txlock);
}

/* ---------------------------------------------------------------------- */
/* Response rate tables (clean-room spec 15 §3.6, as brcms_c_set_ratetable)           */
/* ---------------------------------------------------------------------- */

static u8 ac_plcp_nibble(u8 r500)
{
	int k = ac_rank(ac_ofdm_r500, 8, r500);

	return k >= 0 ? ac_ofdm_code[k] : (r500 * 5) & 0xf;
}

static bool ac_is_ofdm(u8 r500)
{
	return ac_rank(ac_ofdm_r500, 8, r500) >= 0;
}

/*
 * For each rate of the band, the basic rate of the answer: the best basic
 * rate of the same modulation at or below it, else 6, 12 or 24 Mb/s by
 * rank for OFDM, the rate itself for CCK (brcms_c_rate_lookup_init). The
 * pointer of that basic rate, read in the direct map, goes into the table
 * of the rate.
 */
void brcms_ac_ratetable(struct brcms_ac *ac)
{
	/* rates of the band in ascending order, 500 kb/s units */
	static const u8 all[12] = { 2, 4, 11, 12, 18, 22, 24, 36, 48, 72, 96,
				    108 };
	u8 br[12] = { 0 }, cck_basic = 0, ofdm_basic = 0, rate, basic;
	u16 ptr;
	int i, k;

	for (i = 0; i < ac->band.n_bitrates; i++)
		if (ac->basic_rates & BIT(i)) {
			rate = ac->band.bitrates[i].bitrate / 5;
			for (k = 0; k < 12; k++)
				if (all[k] == rate)
					br[k] = rate;
		}
	for (k = 0; k < 12; k++) {
		rate = all[k];
		if (ac->band_2g ? false : !ac_is_ofdm(rate))
			continue;	/* no CCK in 5 GHz */
		if (br[k]) {
			if (ac_is_ofdm(rate))
				ofdm_basic = rate;
			else
				cck_basic = rate;
			continue;
		}
		br[k] = ac_is_ofdm(rate) ? ofdm_basic : cck_basic;
		if (br[k])
			continue;
		if (ac_is_ofdm(rate))
			br[k] = rate >= 48 ? 48 : rate >= 24 ? 24 : 12;
		else
			br[k] = rate;
	}
	for (k = 0; k < 12; k++) {
		rate = all[k];
		basic = br[k];
		if (!basic)
			continue;
		ptr = brcms_ac_read_shm(ac, (ac_is_ofdm(basic) ? AC_M_RT_DIRMAP_A :
					     AC_M_RT_DIRMAP_B) +
					ac_plcp_nibble(basic) * 2);
		brcms_ac_write_shm(ac, (ac_is_ofdm(rate) ? AC_M_RT_BBRSMAP_A :
					AC_M_RT_BBRSMAP_B) +
				   ac_plcp_nibble(rate) * 2, ptr);
	}
}

/* ---------------------------------------------------------------------- */
/* EDCF (clean-room spec 15b §3.5, §4.1; clean-room spec 18 §3.8.1)                             */
/* ---------------------------------------------------------------------- */

/*
 * Defaults: the EDCA parameters of the 802.11 standard, station profile
 * (FIFO 0 = background, 1 = best effort, 2 = video, 3 = voice); mac80211
 * gives its own through conf_tx.
 */
void brcms_ac_edcf_defaults(struct brcms_ac *ac)
{
	static const struct brcms_ac_edcf d[4] = {
		{ .txop = 0, .cwmin = 15, .cwmax = 1023, .aifs = 7 },
		{ .txop = 0, .cwmin = 15, .cwmax = 1023, .aifs = 3 },
		{ .txop = 94, .cwmin = 7, .cwmax = 15, .aifs = 2 },
		{ .txop = 47, .cwmin = 3, .cwmax = 7, .aifs = 2 },
	};

	memcpy(ac->edcf, d, sizeof(d));
}

/* Block of one FIFO, sixteen words; the caller suspends the MAC */
void brcms_ac_edcf_write(struct brcms_ac *ac, int fifo)
{
	const struct brcms_ac_edcf *e = &ac->edcf[fifo];
	u16 base = AC_M_EDCF_QINFO + 0x20 * fifo, w[16] = { 0 };
	u8 aifs = e->aifs;
	int i;

	if (aifs < 1 || aifs > 15)
		return;
	/* the one gap of 15b §3.5: video without TXOP, station only */
	if (fifo == 2 && !e->txop && ac->vif &&
	    ac->vif->type == NL80211_IFTYPE_STATION)
		aifs = min_t(u8, aifs + 1, 15);
	w[0] = e->txop * 32;						/* 1 */
	w[1] = e->cwmin;						/* 2 */
	w[2] = e->cwmax;						/* 3 */
	w[3] = e->cwmin;						/* 4 */
	w[4] = aifs;							/* 5 */
	w[5] = r16(ac, AC_D11_TSF_RANDOM) & w[3];			/* 6 */
	w[6] = w[5] + aifs;						/* 7 */
	w[7] = brcms_ac_read_shm(ac, base + 0x0e) | 0x0100;		/* 8 */
	for (i = 0; i < 16; i++)					/* 9 */
		brcms_ac_write_shm(ac, base + 2 * i, w[i]);
}

/* ---------------------------------------------------------------------- */
/* Retry limits, slot (clean-room spec 15 §3.6, 15b §3.1 and §3.2, 18 §3.8)           */
/* ---------------------------------------------------------------------- */

/*
 * Four words M_AC_TXLMT (15b §3.2 step 10): what the initvals left is
 * kept, the long limit goes into bits 11:8.
 */
void brcms_ac_txlmt_init(struct brcms_ac *ac)
{
	u16 v;
	int i;

	for (i = 0; i < 4; i++) {
		v = brcms_ac_read_shm(ac, AC_M_AC_TXLMT + 2 * i);
		v = (v & ~0x0f00) | (ac->lrl & 0xf) << 8;
		brcms_ac_write_shm(ac, AC_M_AC_TXLMT + 2 * i, v);
	}
}

/* Scratch 6 and 7, and the limits of the four classes (fallbacks kept) */
void brcms_ac_retry_write(struct brcms_ac *ac)
{
	u16 v;
	int i;

	brcms_ac_write_scr(ac, AC_SCR_SRC_LMT, ac->srl);
	brcms_ac_write_scr(ac, AC_SCR_LRC_LMT, ac->lrl);
	for (i = 0; i < 4; i++) {
		v = brcms_ac_read_shm(ac, AC_M_AC_TXLMT + 2 * i);
		v = (v & ~0x0f0f) | (ac->srl & 0xf) | (ac->lrl & 0xf) << 8;
		brcms_ac_write_shm(ac, AC_M_AC_TXLMT + 2 * i, v);
	}
}

/*
 * J7 correction, F0: what decides the move from block 0 to the next (clean-room spec
 * 17 §3.3): the fallback limits of the four classes, bits 7:4 (short) and
 * 15:12 (long) of M_AC_TXLMT, kept as the initvals left them. Core running.
 */
void brcms_ac_fb_limits_log(struct brcms_ac *ac)
{
	u16 v[4];
	int i;

	for (i = 0; i < 4; i++)
		v[i] = brcms_ac_read_shm(ac, AC_M_AC_TXLMT + 2 * i);
	ac_info(ac, "J7-17-F0: rate blocks per frame at most %u (ac_tx_rates); M_AC_TXLMT %04x %04x %04x %04x: short/short fallback/long/long fallback %u/%u/%u/%u %u/%u/%u/%u %u/%u/%u/%u %u/%u/%u/%u; scratch 6 %u 7 %u\n",
		brcms_ac_tx_rates(), v[0], v[1], v[2], v[3],
		v[0] & 0xf, (v[0] >> 4) & 0xf, (v[0] >> 8) & 0xf, v[0] >> 12,
		v[1] & 0xf, (v[1] >> 4) & 0xf, (v[1] >> 8) & 0xf, v[1] >> 12,
		v[2] & 0xf, (v[2] >> 4) & 0xf, (v[2] >> 8) & 0xf, v[2] >> 12,
		v[3] & 0xf, (v[3] >> 4) & 0xf, (v[3] >> 8) & 0xf, v[3] >> 12,
		brcms_ac_read_scr(ac, AC_SCR_SRC_LMT),
		brcms_ac_read_scr(ac, AC_SCR_LRC_LMT));
}

/* J7 correction, F: the fallback counters, from memory only */
void brcms_ac_fb_stats(struct brcms_ac *ac)
{
	ac_info(ac, "J7-17-F: posted with 1/2/3/4 blocks %u/%u/%u/%u; frames alone with several blocks: statuses %u, sent by block %u/%u/%u/%u, acked by block %u/%u/%u/%u, gone out at a fallback %u, acked at a fallback %u, A1 bit 15 differing from the bytes %u; aggregates with several blocks %u, with a fallback block %u (%u frames)\n",
		ac->ws.fb_posted[0], ac->ws.fb_posted[1], ac->ws.fb_posted[2],
		ac->ws.fb_posted[3], ac->ws.fb_st, ac->ws.fb_sent[0],
		ac->ws.fb_sent[1], ac->ws.fb_sent[2], ac->ws.fb_sent[3],
		ac->ws.fb_acked[0], ac->ws.fb_acked[1], ac->ws.fb_acked[2],
		ac->ws.fb_acked[3], ac->ws.fb_used, ac->ws.fb_ack_at_fb,
		ac->ws.fb_ack_differ, ac->ws.fb_agg, ac->ws.fb_agg_used,
		ac->ws.fb_agg_frames);
}

/* Slot in 2.4 GHz, MAC suspended (15b §3.1 step 7); 5 GHz: always short */
void brcms_ac_set_slot(struct brcms_ac *ac, bool shortslot)
{
	ac->short_slot = shortslot;
	if (!ac->band_2g)
		return;
	brcms_ac_mac_suspend(ac);
	w16(ac, AC_D11_IFS_SLOT, shortslot ? 0x0207 : 0x0212);
	brcms_ac_write_shm(ac, AC_M_DOT11_SLOT, shortslot ? 9 : 20);
	brcms_ac_mac_enable(ac);
}
