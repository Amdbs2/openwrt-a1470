// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the radio under mac80211: monitor and station
 * interfaces, access point with one BSS (clean-room spec 19),
 * A-MPDU aggregation by the microcode (clean-room spec 20, in ac_ampdu.c);
 * CCMP-128 by the core (clean-room spec 24, in ac_key.c), other ciphers left to
 * mac80211.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 18: interrupts and deferred work,
 *    fatal errors and warm restart, start and stop, mode bits, parameters
 *    pushed by mac80211, channel change and scan, MAC watchdog;
 *  - clean-room spec 17 (through ac_xmit.c);
 *  - 11, 15, 15b for what they already describe;
 *  - project decisions for the mac80211 step
 *    (radio safety unchanged: loop cut
 *    and fixed gain read back before any emission, gain index 20 (2.4 GHz)
 *    or 32 (5 GHz) to 127,
 *    power byte 0, channels 36 to 48 and 1 to 13, minimal chain policy;
 *    frames refused, and logged once, as soon as a read-back differs).
 *
 * Log lines tagged "J6-NN-Ck" refer to assertion Ck of spec NN.
 */

#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/interrupt.h>
#include <linux/module.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define r16(ac, a)		bcma_read16((ac)->core, a)
#define w16(ac, a, v)		bcma_write16((ac)->core, a, v)
#define r32(ac, a)		bcma_read32((ac)->core, a)
#define w32(ac, a, v)		bcma_write32((ac)->core, a, v)

static bool ac_ht = true;
module_param(ac_ht, bool, 0444);
MODULE_PARM_DESC(ac_ht, "AC cores: announce HT20 (MCS 0 to 23) to mac80211");

static bool ac_ht_sgi = true;
module_param(ac_ht_sgi, bool, 0444);
MODULE_PARM_DESC(ac_ht_sgi, "AC cores: announce the short guard interval in HT20");

/*
 * J7 pass 2 (clean-room spec 26 §3.5 point 8): VHT is announced in 5 GHz when the
 * 80 MHz channel is opened (ac_max_bw=80 and its tables there), so that the
 * fallback ac_max_bw=20 or 40 behaves as before. LDPC stays off by default
 * (BCC first, clean-room spec 26 §2.5 and V3); ac_ldpc=1 announces and uses it in 5 GHz
 * with VHT, bit 6 of PHY 0x1B0 checked at each PHY init (V6).
 */
static bool ac_vht = true;
module_param(ac_vht, bool, 0444);
MODULE_PARM_DESC(ac_vht,
		 "AC cores: announce VHT in 5 GHz when ac_max_bw=80 (clean-room spec 26)");

static bool ac_ldpc;
module_param(ac_ldpc, bool, 0444);
MODULE_PARM_DESC(ac_ldpc,
		 "AC cores: announce and use LDPC (HT and VHT, 5 GHz with VHT); 0 = BCC only (default)");

static uint ac_vht_ampdu_exp = 7;
module_param(ac_vht_ampdu_exp, uint, 0444);
MODULE_PARM_DESC(ac_vht_ampdu_exp,
		 "AC cores: VHT A-MPDU length exponent announced, 0 to 7 (default 7, as Apple)");

/*
 * J9 pass 19, part C (clean-room spec 26 §3.5 point 8, clean-room spec 38 §3.9): longest MPDU
 * announced for reception. What bounds the reception: buffers of 2 048
 * bytes, a frame whose RxFrameSize passes 2 008 is dropped and counted
 * (giant, ac_rx_take); the microcode cuts every A-MSDU into one buffer per
 * subframe (clean-room spec 38, P2: 13 907 of 13 907 checked; associated peers, no
 * giant), so the length of the MPDU that carries an A-MSDU does not meet the
 * buffers; the A-MSDU rebuilt (ac_amsdu_rx 2 and 3) holds 11 500 bytes,
 * stage 4 hands the subframes one by one. An MPDU without A-MSDU stays
 * bounded by the buffers whatever is announced (a 2 304-byte MSDU would be a
 * giant, as now). So: 0 = VHT 3 895, HT A-MSDU 3 839, as before (default);
 * 1 = VHT 7 991 and HT 7 935; 2 = VHT 11 454 and HT 7 935 (Apple, clean-room spec 26
 * §3.5). Only with ac_amsdu_rx 2 to 4 (A-MSDUs handed to mac80211): with 0
 * or 1 they are dropped, so nothing larger is announced. hostapd must ask
 * them too ([MAX-MPDU-7991] or [MAX-MPDU-11454], [MAX-AMSDU-7935]).
 */
static uint ac_vht_mpdu;
module_param(ac_vht_mpdu, uint, 0444);
MODULE_PARM_DESC(ac_vht_mpdu,
		 "AC cores, with ac_amsdu_rx 2 to 4: longest MPDU announced for reception, 0 = VHT 3895 and HT A-MSDU 3839 (default), 1 = VHT 7991 and HT 7935, 2 = VHT 11454 and HT 7935 (Apple)");

static unsigned int ac_rx_mpdu_code(void)
{
	unsigned int st = brcms_ac_amsdu_rx_param();

	return st >= 2 ? min_t(uint, ac_vht_mpdu, 2) : 0;
}

/* Interrupt mask: the bits handled (default), or the whole mask of Apple */
static bool ac_intmask_apple;
module_param(ac_intmask_apple, bool, 0444);
MODULE_PARM_DESC(ac_intmask_apple,
		 "AC cores: open the whole interrupt mask of Apple (0xb0e7a860) instead of the bits handled");

static uint ac_stats_s = 60;
module_param(ac_stats_s, uint, 0644);
MODULE_PARM_DESC(ac_stats_s, "AC cores: period of the statistics line in seconds, 0 = none");

/*
 * Frames drained by a NAPI poll and
 * handed over by ieee80211_rx_napi (GRO before IP) instead of the interrupt
 * thread and ieee80211_rx_ni. 1 = poll in the softirq of the CPU of the
 * thread; 2 = threaded NAPI (its own kernel thread, napi/<phy>-<id>, which
 * can sit on the other core). Read when the radio registers.
 */
static uint ac_rx_napi;
module_param(ac_rx_napi, uint, 0444);
MODULE_PARM_DESC(ac_rx_napi,
		 "AC cores: 0 = frames handed over by the IRQ thread (default), 1 = NAPI poll and GRO, 2 = threaded NAPI");

/* C13 of clean-room spec 18: one warm restart on demand, from the watchdog */
static bool ac_force_reset;
module_param(ac_force_reset, bool, 0644);
MODULE_PARM_DESC(ac_force_reset,
		 "AC cores: write 1 to play one warm restart of every started radio (clean-room spec 18 C13)");

/*
 * Interrupt bits handled here (clean-room spec 18 §1.1, §3.1); C1 asks for these, the
 * remaining bits of Apple's mask (17, 21, 22, 23) start nothing. Bit 18,
 * "noise measurement done", since J8 pass 1b (clean-room spec 28b §3.5).
 */
#define AC_INTMASK_HANDLED	(AC_MI_ATIMWINEND | AC_MI_PMQ | AC_MI_PHYTXERR | \
				 AC_MI_GP0 | AC_MI_DMAINT | AC_MI_TXSTOP | \
				 AC_MI_BG_NOISE | AC_MI_RFDISABLE | AC_MI_TFS | \
				 AC_MI_TO)

#define AC_D11_PHYDEBUG_RFD	BIT(16)		/* PDBG_RFD */
#define AC_TPL_ADDR_BLOCK	0x30		/* template RAM (18 §3.7) */
#define AC_AMT_MAC		63
#define AC_AMT_BSSID		62
#define AC_SCR_CWMIN		3
#define AC_SCR_CWMAX		4
#define AC_CC_CAP_PMU		0x10000000	/* BCMA_CC_CAP_PMU */

/* ---------------------------------------------------------------------- */
/* Band of the radio: channels allowed before J8 only                      */
/* ---------------------------------------------------------------------- */

static bool ac_ht40(struct brcms_ac *ac);
static bool ac_vht80(struct brcms_ac *ac);

/* J9 pass 8: listen-only channels announced on this radio */
static bool ac_radar_listen_on(struct brcms_ac *ac)
{
	return brcms_ac_listen_param() && !ac->band_2g;
}

/*
 * VHT capabilities of clean-room spec 26 §3.5 point 8: what the driver can hold, no
 * more. MPDU of 3 895 bytes (receive buffers of 2 KiB, A-MSDU dropped),
 * short guard interval at 80 MHz with ac_ht_sgi, LDPC reception with
 * ac_ldpc, A-MPDU exponent 7; no beamforming, no STBC, no MU. MCS 0 to 9
 * on as many streams as chains, the others "not supported" (0xFFEA with
 * three chains).
 */
static void ac_vht_init(struct brcms_ac *ac, int nrx, int ntx)
{
	struct ieee80211_sta_vht_cap *v = &ac->band.vht_cap;
	u16 rx = 0xffff, tx = 0xffff;
	int i;

	memset(v, 0, sizeof(*v));
	if (!ac->vht)
		return;
	v->vht_supported = true;
	/* J9 pass 19, part C: code 0, 1 or 2 by ac_vht_mpdu (0: as before) */
	v->cap = (ac_rx_mpdu_code() == 2 ? IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_11454 :
		  ac_rx_mpdu_code() == 1 ? IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_7991 :
		  IEEE80211_VHT_CAP_MAX_MPDU_LENGTH_3895) |
		 min_t(u32, ac_vht_ampdu_exp, 7) <<
		 IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_SHIFT;
	if (ac_ht_sgi)
		v->cap |= IEEE80211_VHT_CAP_SHORT_GI_80;
	if (ac->ldpc)
		v->cap |= IEEE80211_VHT_CAP_RXLDPC;
	for (i = 0; i < 3; i++) {
		if (i < nrx)
			rx &= ~(3 << (2 * i)) | IEEE80211_VHT_MCS_SUPPORT_0_9 << (2 * i);
		if (i < ntx)
			tx &= ~(3 << (2 * i)) | IEEE80211_VHT_MCS_SUPPORT_0_9 << (2 * i);
	}
	v->vht_mcs.rx_mcs_map = cpu_to_le16(rx);
	v->vht_mcs.tx_mcs_map = cpu_to_le16(tx);
}

static void ac_band_init(struct brcms_ac *ac)
{
	/* 100 kb/s units: CCK 1, 2, 5.5, 11 then OFDM 6 to 54 Mb/s */
	static const u16 rates[12] = { 10, 20, 55, 110, 60, 90, 120, 180, 240,
				       360, 480, 540 };
	static const u8 ch5[4] = { 36, 40, 44, 48 };
	static const u8 ls5[15] = { 52, 56, 60, 64, 100, 104, 108, 112, 116,
				    120, 124, 128, 132, 136, 140 };
	struct ieee80211_supported_band *b = &ac->band;
	struct ieee80211_sta_ht_cap *ht = &b->ht_cap;
	u8 rxc = ac->rxchain & (BIT(ac->nchains) - 1);
	u8 txc = ac->txchain & (BIT(ac->nchains) - 1);
	int i, k, first, nrx, ntx;

	memset(b, 0, sizeof(*b));
	memset(ac->chans, 0, sizeof(ac->chans));
	/* clean-room spec 26 §3.5 point 7: VHT in 5 GHz only; LDPC goes with it here */
	ac->vht = ac_ht && ac_vht && !ac->band_2g &&
		  brcms_ac_max_bw() >= AC_BW_80 && ac->bw40_tables &&
		  ac->bw80_tables;
	ac->ldpc = ac_ldpc && ac->vht;
	if (ac->band_2g) {
		b->band = NL80211_BAND_2GHZ;
		for (i = 0; i < 13; i++) {
			ac->chans[i].band = NL80211_BAND_2GHZ;
			ac->chans[i].center_freq = 2407 + 5 * (i + 1);
			ac->chans[i].hw_value = i + 1;
			/* Apple keeps 2.4 GHz in 20 MHz (clean-room spec 25 §2.9) */
			ac->chans[i].flags = IEEE80211_CHAN_NO_HT40;
		}
		b->n_channels = 13;
		first = 0;
	} else {
		b->band = NL80211_BAND_5GHZ;
		for (i = 0; i < 4; i++) {
			ac->chans[i].band = NL80211_BAND_5GHZ;
			ac->chans[i].center_freq = 5000 + 5 * ch5[i];
			ac->chans[i].hw_value = ch5[i];
			/*
			 * 40 MHz pairs 36/40 and 44/48 only (centres 38, 46):
			 * 36 and 44 go up, 40 and 48 down. The regulatory code
			 * may clear these flags again; ac_chandef_cs() refuses
			 * any other pair.
			 */
			ac->chans[i].flags = (i & 1) ? IEEE80211_CHAN_NO_HT40PLUS :
						       IEEE80211_CHAN_NO_HT40MINUS;
			if (!ac_ht40(ac))
				ac->chans[i].flags = IEEE80211_CHAN_NO_HT40;
			/* 80 MHz on centre 42 only (36 to 48), J7 pass 2 */
			if (!ac_vht80(ac))
				ac->chans[i].flags |= IEEE80211_CHAN_NO_80MHZ;
			ac->chans[i].flags |= IEEE80211_CHAN_NO_160MHZ;
		}
		b->n_channels = 4;
		first = 4;
		/*
		 * J9 pass 8 (ac_radar_listen=1): 52 to 64 and 100 to 140,
		 * listen-only. First barrier: NO_IR (mac80211 never emits there
		 * on its own: passive scan, no injection, cfg80211 refuses
		 * beaconing) and RADAR (cfg80211 asks a CAC before any beacon,
		 * and mac80211 refuses the CAC: no interface combination
		 * announces a radar detection width). 40 MHz pairs and 80 MHz
		 * blocks of ac_listen_rule.c when the widths are opened; 140
		 * alone in 20 MHz, 132 to 140 never in 80 MHz (144 would be in
		 * the block).
		 */
		for (k = 0; ac_radar_listen_on(ac) && k < ARRAY_SIZE(ls5); k++) {
			struct ieee80211_channel *ch = &ac->chans[b->n_channels];
			unsigned int c = ls5[k], c40 = brcms_ac_ls_centre(c, 40);

			ch->band = NL80211_BAND_5GHZ;
			ch->center_freq = 5000 + 5 * c;
			ch->hw_value = c;
			ch->flags = IEEE80211_CHAN_NO_IR | IEEE80211_CHAN_RADAR |
				    IEEE80211_CHAN_NO_160MHZ;
			if (!ac_ht40(ac) || !c40)
				ch->flags |= IEEE80211_CHAN_NO_HT40;
			else
				ch->flags |= c < c40 ? IEEE80211_CHAN_NO_HT40MINUS :
						       IEEE80211_CHAN_NO_HT40PLUS;
			if (!ac_vht80(ac) || !brcms_ac_ls_centre(c, 80))
				ch->flags |= IEEE80211_CHAN_NO_80MHZ;
			b->n_channels++;
		}
	}
	for (i = first; i < 12; i++) {
		struct ieee80211_rate *r = &ac->rates[i - first];

		r->bitrate = rates[i];
		r->hw_value = rates[i] / 5;
		if (i >= 1 && i <= 3)
			r->flags = IEEE80211_RATE_SHORT_PREAMBLE;
	}
	b->channels = ac->chans;
	b->bitrates = ac->rates;
	b->n_bitrates = 12 - first;

	if (ac_ht) {
		nrx = hweight8(rxc ? rxc : 7);
		ntx = hweight8(txc ? txc : 7);
		ht->ht_supported = true;
		ht->cap = WLAN_HT_CAP_SM_PS_DISABLED << IEEE80211_HT_CAP_SM_PS_SHIFT;
		if (ac_ht_sgi)
			ht->cap |= IEEE80211_HT_CAP_SGI_20;
		/*
		 * J7 pass 1 (clean-room spec 25 §2.9): 40 MHz in 5 GHz only, when opened by
		 * ac_max_bw and the 40 MHz tables are there; short guard
		 * interval at 40 MHz with ac_ht_sgi (no other setting in the
		 * spec). No greenfield, no STBC (clean-room spec 26 §3.5 point 8); LDPC
		 * with ac_ldpc only.
		 */
		if (ac_ht40(ac)) {
			ht->cap |= IEEE80211_HT_CAP_SUP_WIDTH_20_40;
			if (ac_ht_sgi)
				ht->cap |= IEEE80211_HT_CAP_SGI_40;
		}
		if (ac->ldpc)
			ht->cap |= IEEE80211_HT_CAP_LDPC_CODING;
		/* J9 pass 19, part C: A-MSDU of 7 935 bytes by ac_vht_mpdu */
		if (ac_rx_mpdu_code())
			ht->cap |= IEEE80211_HT_CAP_MAX_AMSDU;
		/* clean-room spec 20 §3.11: exponent 3 (64 KiB), density 5 (4 us) */
		ht->ampdu_factor = IEEE80211_HT_MAX_AMPDU_64K;
		ht->ampdu_density = IEEE80211_HT_MPDU_DENSITY_4;
		for (i = 0; i < nrx && i < 3; i++)
			ht->mcs.rx_mask[i] = 0xff;
		ht->mcs.tx_params = IEEE80211_HT_MCS_TX_DEFINED;
		if (ntx != nrx)
			ht->mcs.tx_params |= IEEE80211_HT_MCS_TX_RX_DIFF |
				(ntx - 1) << IEEE80211_HT_MCS_TX_MAX_STREAMS_SHIFT;
		ac_vht_init(ac, nrx, ntx);
		/* J9 pass 4 (clean-room spec 37 §3.3, §3.4): STBC and beamforming roles */
		brcms_ac_bf_caps(ac, ht, &b->vht_cap, ntx);
	}
	ac->hw->wiphy->bands[b->band] = b;
}

/* Basic rates by default: CCK in 2.4 GHz, 6, 12 and 24 Mb/s in 5 GHz */
static u32 ac_basic_default(struct brcms_ac *ac)
{
	return ac->band_2g ? 0x00f : 0x015;
}

static bool ac_chan_ok(struct brcms_ac *ac, unsigned int ch)
{
	if (ac->band_2g)
		return ch >= 1 && ch <= 13;
	/* J9 pass 8: listen-only ones, unless a SAFETY alert closed them */
	return ch == 36 || ch == 40 || ch == 44 || ch == 48 ||
	       brcms_ac_listen_chan(ac, ch);
}

static u16 ac_cs(struct brcms_ac *ac, unsigned int ch)
{
	return (ac->band_2g ? 0 : AC_CS_BAND_5G) | AC_CS_BW_20 | (ch & 0xff);
}

/* 40 MHz opened on this radio: 5 GHz, ac_max_bw, tables (clean-room spec 25 §2.9) */
static bool ac_ht40(struct brcms_ac *ac)
{
	return ac_ht && !ac->band_2g && brcms_ac_max_bw() >= AC_BW_40 &&
	       ac->bw40_tables;
}

/* 80 MHz opened on this radio: VHT announced (ac_band_init), clean-room spec 25 §2.9 */
static bool ac_vht80(struct brcms_ac *ac)
{
	return ac->vht;
}

/*
 * Chanspec of a chandef of mac80211 (clean-room spec 25 §1.1): 20 MHz on the primary,
 * 40 MHz on centres 38 and 46 only (36/40 and 44/48), or 80 MHz on centre
 * 42 only (36 to 48), the primary giving the side band. 0 if refused.
 */
static u16 ac_chandef_cs(struct brcms_ac *ac, const struct cfg80211_chan_def *cd)
{
	struct ieee80211_channel *ch = cd->chan;
	unsigned int c, centre;

	if (!ch || ch->band != ac->band.band || !ac_chan_ok(ac, ch->hw_value))
		return 0;
	c = ch->hw_value;
	switch (cd->width) {
	case NL80211_CHAN_WIDTH_20_NOHT:
	case NL80211_CHAN_WIDTH_20:
		return ac_cs(ac, c);
	case NL80211_CHAN_WIDTH_40:
		if (!ac_ht40(ac))
			return 0;
		centre = ieee80211_frequency_to_channel(cd->center_freq1);
		/* J9 pass 8: listen-only pairs (ac_listen_rule.c) */
		if (brcms_ac_listen_chan(ac, c) &&
		    brcms_ac_ls_centre(c, 40) == centre)
			return AC_CS_BAND_5G | AC_CS_BW_40 |
			       (c > centre ? 1 << AC_CS_SB_SHIFT : 0) | centre;
		if ((centre != 38 && centre != 46) ||
		    (c != centre - 2 && c != centre + 2))
			return 0;
		return AC_CS_BAND_5G | AC_CS_BW_40 |
		       (c > centre ? 1 << AC_CS_SB_SHIFT : 0) | centre;
	case NL80211_CHAN_WIDTH_80:
		if (!ac_vht80(ac) || cd->center_freq2)
			return 0;
		centre = ieee80211_frequency_to_channel(cd->center_freq1);
		/* J9 pass 8: listen-only blocks of 58, 106, 122 */
		if (brcms_ac_listen_chan(ac, c) &&
		    brcms_ac_ls_centre(c, 80) == centre)
			return AC_CS_BAND_5G | AC_CS_BW_80 |
			       ((c + 6 - centre) / 4) << AC_CS_SB_SHIFT | centre;
		if (centre != 42 || c < 36 || c > 48 || (c - 36) % 4)
			return 0;
		/* rank of the primary from the bottom, 0 to 3 (25 §1.1) */
		return AC_CS_BAND_5G | AC_CS_BW_80 |
		       ((c - 36) / 4) << AC_CS_SB_SHIFT | centre;
	default:
		return 0;
	}
}

/* ---------------------------------------------------------------------- */
/* Addresses, mode bits, filters (clean-room spec 18 §3.6, §3.7)                      */
/* ---------------------------------------------------------------------- */

static bool ac_is_sta(struct brcms_ac *ac)
{
	return ac->vif && ac->vif->type == NL80211_IFTYPE_STATION;
}

static const u8 *ac_own_addr(struct brcms_ac *ac)
{
	return ac->vif ? ac->vif->addr : ac->hw->wiphy->perm_addr;
}

/* Entry 62 and, with a BSSID, the address block of the templates */
static void ac_apply_bssid(struct brcms_ac *ac)
{
	u16 attr = is_zero_ether_addr(ac->bssid) ? 0 :
		   ac_is_sta(ac) ? AC_RX_ATTR_BSSID_STA : AC_RX_ATTR_BSSID;
	u8 blk[20] = { 0 };
	int i;

	brcms_ac_amt_write(ac, AC_AMT_BSSID, ac->bssid, attr);
	if (!attr)
		return;
	ether_addr_copy(blk, ac->bssid);
	ether_addr_copy(blk + 6, ac_own_addr(ac));
	ether_addr_copy(blk + 12, ac->bssid);
	w32(ac, AC_D11_TPLATEWRPTR, AC_TPL_ADDR_BLOCK);
	for (i = 0; i < 20; i += 4)
		w32(ac, AC_D11_TPLATEWRDATA, get_unaligned_le32(blk + i));
}

static void ac_apply_mode(struct brcms_ac *ac)
{
	u32 fmask = AC_MCTL_PROMISC | AC_MCTL_KEEPCONTROL |
		    AC_MCTL_BCNS_PROMISC | AC_MCTL_KEEPBADFCS;
	u32 f = 0;

	/*
	 * Access point (clean-room spec 19 §3.1 step 12, §3.9 way A; clean-room spec 18 §3.6): AP
	 * and INFRA, DISCARD_PMQ kept, bit 27 at 0; never PROMISC; beacons of
	 * the neighbours kept in 2.4 GHz or with 802.11n. MCTL_AP is dropped
	 * while scanning off channel (18 §3.9). ap.up is only set once the
	 * read-backs of D15 passed.
	 */
	/* J9 pass 8: never MCTL_AP while the silence of clean-room spec 36 §5 is posted */
	if (ac->ap.up && !ac->scanning && !ac->ls.muted) {
		brcms_ac_mctrl(ac, AC_MCTL_DISCARD_PMQ | AC_MCTL_INFRA | BIT(27),
			       AC_MCTL_DISCARD_PMQ | AC_MCTL_INFRA);
		brcms_ac_mctrl(ac, AC_MCTL_AP, AC_MCTL_AP);
		if (ac_ht || ac->band_2g)
			f |= AC_MCTL_BCNS_PROMISC;
		if (ac->fif & (FIF_CONTROL | FIF_PSPOLL))
			f |= AC_MCTL_KEEPCONTROL;
		if (ac->fif & FIF_FCSFAIL)
			f |= AC_MCTL_KEEPBADFCS;
		if (ac->rx_kbf)		/* J9 pass 21, ac_rx_keepbadfcs */
			f |= AC_MCTL_KEEPBADFCS;
		brcms_ac_mctrl(ac, fmask, f);
		return;
	}
	/* §3.6: no access point: DISCARD_PMQ and INFRA set */
	brcms_ac_mctrl(ac, AC_MCTL_DISCARD_PMQ | AC_MCTL_INFRA | BIT(27),
		       AC_MCTL_DISCARD_PMQ | AC_MCTL_INFRA);
	brcms_ac_mctrl(ac, AC_MCTL_AP, 0);
	/* filters: clean-room spec 11 §3.4 rule 1 for the monitor, then 18 §3.6 table */
	if (ac->monitor)
		f |= AC_MCTL_PROMISC | AC_MCTL_KEEPCONTROL | AC_MCTL_BCNS_PROMISC;
	if (ac->fif & FIF_OTHER_BSS)
		f |= AC_MCTL_PROMISC;
	if ((ac->fif & FIF_BCN_PRBRESP_PROMISC) || ac->scanning)
		f |= AC_MCTL_BCNS_PROMISC;
	if (ac->fif & (FIF_CONTROL | FIF_PSPOLL))
		f |= AC_MCTL_KEEPCONTROL;
	if (ac->fif & FIF_FCSFAIL)
		f |= AC_MCTL_KEEPBADFCS;
	if (ac->rx_kbf)			/* J9 pass 21, ac_rx_keepbadfcs */
		f |= AC_MCTL_KEEPBADFCS;
	brcms_ac_mctrl(ac, fmask, f);
}

/* J9 pass 8: maccontrol back as the mode wants, MAC suspended by the caller */
void brcms_ac_apply_mode(struct brcms_ac *ac)
{
	ac_apply_mode(ac);
}

static void ac_log_amt(struct brcms_ac *ac, const char *when)
{
	u32 m0, m1, b0, b1;

	brcms_ac_amt_read(ac, AC_AMT_MAC, &m0, &m1);
	brcms_ac_amt_read(ac, AC_AMT_BSSID, &b0, &b1);
	ac_info(ac, "J6-18-C7: %s: entry 63 %08x %08x (attributes %04x), entry 62 %08x %08x (attributes %04x)\n",
		when, m0, m1, m1 >> 16, b0, b1, b1 >> 16);
}

/* Station associated: beacon period, pre-TBTT, listen (18 §3.8.6, C9) */
static void ac_assoc_timing(struct brcms_ac *ac)
{
	u16 bi = ac->beacon_int ? ac->beacon_int : 100;

	w32(ac, AC_D11_TSF_CFPREP, (u32)bi << 16);
	w16(ac, AC_D11_TSF_CFPPRETBTT, 1024);
	brcms_ac_write_shm(ac, AC_M_PRETBTT, 1024);
	brcms_ac_write_shm(ac, AC_M_BCN_LI, 0);
}

/* End of an association (18 §3.7), MAC suspended by the caller */
static void ac_disassoc(struct brcms_ac *ac)
{
	static const u8 zero[ETH_ALEN];

	brcms_ac_amt_write(ac, AC_AMT_BSSID, zero, 0);
	w32(ac, AC_D11_TSF_CFPREP, 0x80000000);
	brcms_ac_write_scr(ac, AC_SCR_CWMIN, 15);
	brcms_ac_write_scr(ac, AC_SCR_CWMAX, 1023);
	if (ac->band_2g) {
		ac->short_slot = false;
		w16(ac, AC_D11_IFS_SLOT, 0x0212);
		brcms_ac_write_shm(ac, AC_M_DOT11_SLOT, 20);
	}
}

/* ---------------------------------------------------------------------- */
/* Radio safety                                                            */
/* ---------------------------------------------------------------------- */

/*
 * A read-back differed: no more frames of the host until the next start,
 * and entry 63 emptied so that the microcode stops answering (the silence
 * of clean-room spec 15b §3.7, entry 63 part).
 */
static void ac_ap_stop(struct brcms_ac *ac, const char *why);
static void ac_copy_bssid(struct brcms_ac *ac, const u8 *bssid);

static void ac_safety_fail(struct brcms_ac *ac, const char *why)
{
	static const u8 zero[ETH_ALEN];

	ac->tx_blocked = true;
	ac->tx_safe = false;
	if (ac->lp.open)		/* J8 pass 2: the loop cut first */
		brcms_ac_loop_safety_cut(ac, why);
	ac_ap_stop(ac, "safety read-back");	/* beacons of the microcode too */
	brcms_ac_mac_suspend(ac);
	brcms_ac_amt_write(ac, AC_AMT_MAC, zero, 0);
	brcms_ac_mac_enable(ac);
	ac_err(ac, "SAFETY: %s: emission stopped (host frames refused, entry 63 emptied) until the next start\n",
	       why);
}

void brcms_ac_safety_fail(struct brcms_ac *ac, const char *why)
{
	if (!ac->tx_blocked)
		ac_safety_fail(ac, why);
}

/*
 * J8 pass 2: limit of the regulatory base of Linux for the channel, as
 * mac80211 gives it (project decision of 21/11/2026), in dBm; the
 * loop target never goes above it. 0 = none known.
 */
static void ac_reg_limit(struct brcms_ac *ac, struct ieee80211_channel *ch)
{
	int p = 0;

	if (ch) {
		p = ch->max_power;
		if (ch->max_reg_power && (!p || ch->max_reg_power < p))
			p = ch->max_reg_power;
	}
	ac->reg_dbm = p > 0 ? p : 0;
	ac->reg_chan = ch ? ch->hw_value : 0;
}

static bool ac_safety_full(struct brcms_ac *ac, const char *tag)
{
	return brcms_ac_txpwr_check(ac, tag) && brcms_ac_rate_pwr_ok(ac, tag);
}

/* ---------------------------------------------------------------------- */
/* Access point, one BSS (clean-room spec 19 §3.0, §3.1, §3.6), mutex held            */
/* ---------------------------------------------------------------------- */

static bool ac_is_ap(struct brcms_ac *ac)
{
	return ac->vif && ac->vif->type == NL80211_IFTYPE_AP;
}

/*
 * Start of the BSS (§3.1). Everything the microcode may use is written,
 * then read back (D15, §3.0), and only then MCTL_AP is set; nothing is set
 * when a read-back differs. Step 16 (full PHY calibration) is not done:
 * question 10 of the spec.
 */
static void ac_ap_start(struct brcms_ac *ac, const char *why)
{
	struct ieee80211_bss_conf *bss;
	u16 bi;
	int ret;

	if (!ac->hw_up || ac->ap.up || !ac_is_ap(ac) || !ac->ap.wanted)
		return;
	/* J9 pass 8: no BSS on (or towards) a listen-only chanspec */
	if (brcms_ac_listen_refuse(ac, AC_LS_BSS)) {
		ac_err(ac, "J6-19: BSS not started (%s): listen-only channel\n",
		       why);
		return;
	}
	if (ac->tx_blocked || !ac->tx_safe || !ac->tx_ready) {
		ac_err(ac, "J6-19: BSS not started (%s): emission not allowed (safety)\n",
		       why);
		return;
	}
	bss = &ac->vif->bss_conf;
	if (brcms_ac_ap_prepare(ac))
		return;
	bi = bss->beacon_int ? bss->beacon_int : 100;			/* 3 */
	ac->beacon_int = bi;

	brcms_ac_mac_suspend(ac);					/* 2 */
	if (ac->host_flags[0] & AC_MHF1_MBSS) {				/* 1 */
		ac->host_flags[0] &= ~AC_MHF1_MBSS;
		brcms_ac_write_shm(ac, AC_M_HOST_FLAGS1, ac->host_flags[0]);
	}
	if (ac->chanspec != ac->cur_cs) {				/* 3 */
		ret = brcms_ac_set_chanspec(ac, ac->cur_cs);
		if (ret || !ac->tx_safe) {
			brcms_ac_mac_enable(ac);
			ac_err(ac, "J6-19: BSS not started: tune to channel %u failed\n",
			       ac->cur_chan);
			return;
		}
	}
	ether_addr_copy(ac->bssid, ac->vif->addr);			/* 4 */
	brcms_ac_amt_set_mac(ac, ac->vif->addr);
	ac_apply_bssid(ac);
	ac->basic_rates = bss->basic_rates ? bss->basic_rates :		/* 5 */
			  ac_basic_default(ac);
	brcms_ac_ratetable(ac);
	if (ac->band_2g)						/* 6 */
		brcms_ac_set_slot(ac, bss->use_short_slot);
	ret = brcms_ac_ap_write_all(ac);				/* 7 to 10 */
	if (ret || !brcms_ac_ap_d15(ac) || ac->tx_blocked) {
		brcms_ac_mac_enable(ac);
		ac_err(ac, "J6-19: BSS NOT STARTED (%s): %s; MCTL_AP left at 0\n",
		       why, ret ? "no beacon from mac80211" : "a read-back of D15 differs");
		return;
	}
	/* 11: one BSS per radio, so always the first one */
	w32(ac, AC_D11_TSF_TIMERLOW, 0);
	w32(ac, AC_D11_TSF_TIMERHIGH, 0);
	w32(ac, AC_D11_TSF_CFPREP, (u32)bi << 16);
	w32(ac, AC_D11_TSF_CFPSTART, (u32)bi << 10);
	ac->ap.up = true;						/* 12 */
	ac_apply_mode(ac);
	w16(ac, AC_D11_TSF_CFPPRETBTT, 2);				/* 13 */
	brcms_ac_write_shm(ac, AC_M_PRETBTT, 2);
	brcms_ac_mac_enable(ac);					/* 14 */

	ac->ap.t0 = ac->wd_ticks;					/* 15 */
	ac->ap.tbtt = ac->ap.bit25 = ac->ap.bcntpl = 0;
	ac->ap.upd = ac->ap.busy = ac->ap.prq_rx = 0;
	ac->ap.bcmc_tx = ac->ap.bcmc_now = 0;
	ac->intmask_ap = AC_MI_TBTT | AC_MI_BIT25;
	brcms_ac_intmask_apply(ac);
	ac_info(ac, "J6-19: BSS %pM started (%s) on channel %u (chanspec %04x): beacon %u TU, DTIM %u, %u kb/s; full PHY calibration of step 16 not done (question 10)\n",
		ac->bssid, why, ac->cur_chan, ac->chanspec, bi, ac->ap.dtim,
		ac->ap.r500 * 500);
	brcms_ac_ap_log_d5(ac);
	brcms_ac_ap_d4(ac);
	brcms_ac_temp_full_req(ac, "BSS started");	/* clean-room spec 28 §3.9 */
	brcms_ac_iqcal_bss(ac);		/* J8 pass 6: clean-room spec 27 §3.1, UP_BSS */
}

/* Stop of the beacons, then of the BSS (§3.6); D14 */
static void ac_ap_stop(struct brcms_ac *ac, const char *why)
{
	u16 b0, b1;
	u32 mcmd;

	if (!ac->ap.up)
		return;
	if (ac->hw_up && ac->clk)
		brcms_ac_ap_counters(ac, "before the stop");
	ac->ap.up = false;
	ac->ap.bcn_wait = false;
	ac->intmask_ap = 0;
	brcms_ac_intmask_apply(ac);
	if (!ac->hw_up || !ac->clk)
		return;
	brcms_ac_mac_suspend(ac);
	brcms_ac_write_ihr(ac, 0x47, 3);	/* both valid bits withdrawn */
	brcms_ac_mac_enable(ac);
	mcmd = r32(ac, AC_D11_MACCOMMAND);
	brcms_ac_mac_suspend(ac);
	ac_apply_mode(ac);			/* MCTL_AP to 0, INFRA kept */
	if (ac->host_flags[1] & AC_MHF2_TXBCMC_NOW) {
		ac->host_flags[1] &= ~AC_MHF2_TXBCMC_NOW;
		brcms_ac_write_shm(ac, AC_M_HOST_FLAGS2, ac->host_flags[1]);
	}
	brcms_ac_mac_enable(ac);
	b0 = brcms_ac_read_shm(ac, AC_M_TXBCNFRM);
	msleep(3 * (ac->beacon_int ? ac->beacon_int : 100));
	b1 = brcms_ac_read_shm(ac, AC_M_TXBCNFRM);
	ac_info(ac, "J6-19-D14: BSS stopped (%s): maccommand %08x after register 0x47 (bits 1:0 %u); maccontrol %08x (bit 18 %u); txbcnfrm %u then %u over 3 periods\n",
		why, mcmd, mcmd & 3, r32(ac, AC_D11_MACCONTROL),
		!!(r32(ac, AC_D11_MACCONTROL) & AC_MCTL_AP), b0, b1);
}

static void ac_bcn_work(struct work_struct *w)
{
	struct brcms_ac *ac = container_of(w, struct brcms_ac, ap.bcn_work);

	mutex_lock(&ac->mtx);
	brcms_ac_bcn_update(ac);
	mutex_unlock(&ac->mtx);
}

static void ac_hf_work(struct work_struct *w)
{
	struct brcms_ac *ac = container_of(w, struct brcms_ac, ap.hf_work);

	mutex_lock(&ac->mtx);
	if (ac->hw_up)
		brcms_ac_ap_hf_update(ac);
	mutex_unlock(&ac->mtx);
}

/* Changes of a running access point pushed by mac80211 */
static void ac_bss_ap(struct brcms_ac *ac, struct ieee80211_vif *vif,
		      struct ieee80211_bss_conf *info, u64 changed)
{
	if (changed & BSS_CHANGED_BSSID)
		ac_copy_bssid(ac, info->bssid);
	if (changed & BSS_CHANGED_BEACON_ENABLED)
		ac->ap.wanted = info->enable_beacon;
	if (!ac->hw_up)
		return;
	if (!ac->ap.wanted) {
		ac_ap_stop(ac, "beaconing disabled");
		return;
	}
	if (!ac->ap.up) {
		if (changed & (BSS_CHANGED_BEACON_ENABLED | BSS_CHANGED_BEACON))
			ac_ap_start(ac, "beaconing enabled");
		return;
	}
	if (changed & BSS_CHANGED_ERP_SLOT)
		brcms_ac_set_slot(ac, info->use_short_slot);
	if (changed & (BSS_CHANGED_BASIC_RATES | BSS_CHANGED_SSID |
		       BSS_CHANGED_BEACON | BSS_CHANGED_AP_PROBE_RESP)) {
		u8 r500 = ac->ap.r500;

		if (brcms_ac_ap_prepare(ac))
			return;
		brcms_ac_mac_suspend(ac);
		if (changed & BSS_CHANGED_BASIC_RATES) {
			ac->basic_rates = info->basic_rates ? info->basic_rates :
					  ac_basic_default(ac);
			brcms_ac_ratetable(ac);
		}
		/* §3.4 points 3 and 4 again if the beacon rate changed */
		if (r500 != ac->ap.r500)
			brcms_ac_ap_rate_words(ac);
		brcms_ac_prs_write(ac);	/* Apple: at each change of the beacon */
		brcms_ac_mac_enable(ac);
		brcms_ac_bcn_update(ac);
	}
}

/* ---------------------------------------------------------------------- */
/* Interrupts (clean-room spec 18 §3.1, §3.2)                                         */
/* ---------------------------------------------------------------------- */

/*
 * Mask of the host: the default one, plus MI_TBTT and bit 25 while a BSS
 * of access point runs, plus MI_BCNTPL while a beacon update waits (clean-room spec
 * 19 §3.3, §3.5). intlock keeps int_open and the register together.
 * J9 pass 5: without MI_DMAINT while a NAPI poll is pending; the poll puts
 * it back when the ring is empty.
 */
static u32 ac_imask(struct brcms_ac *ac)
{
	return (ac->intmask_def | ac->intmask_ap |
		(ac->ap.bcn_wait ? AC_MI_BCNTPL : 0)) &
	       ~(ac->rx_napi_busy ? AC_MI_DMAINT : 0);
}

void brcms_ac_intmask_apply(struct brcms_ac *ac)
{
	unsigned long fl;

	spin_lock_irqsave(&ac->intlock, fl);
	if (ac->int_open && ac->clk)
		w32(ac, AC_D11_MACINTMASK, ac_imask(ac));
	spin_unlock_irqrestore(&ac->intlock, fl);
}

static void ac_int_close(struct brcms_ac *ac)
{
	unsigned long fl;

	spin_lock_irqsave(&ac->intlock, fl);
	ac->irq_on = false;
	ac->int_open = false;
	if (ac->clk) {
		w32(ac, AC_D11_MACINTMASK, 0);
		r32(ac, AC_D11_MACINTMASK);
		udelay(1);
	}
	spin_unlock_irqrestore(&ac->intlock, fl);
}

static void ac_int_open(struct brcms_ac *ac)
{
	unsigned long fl;

	spin_lock_irqsave(&ac->intlock, fl);
	ac->irq_on = true;
	ac->int_open = true;
	w32(ac, AC_D11_MACINTMASK, ac_imask(ac));
	spin_unlock_irqrestore(&ac->intlock, fl);
}

static irqreturn_t ac_hw_isr(int irq, void *data)
{
	struct brcms_ac *ac = data;
	u32 st;

	spin_lock(&ac->intlock);
	if (!ac->int_open)
		goto none;
	st = r32(ac, AC_D11_MACINTSTATUS);				/* 1 */
	ac->rxp.rd_isr++;		/* J9 pass 13 */
	if (st == 0xffffffff)
		goto none;
	st &= ac_imask(ac);
	if (!st)
		goto none;
	ac->int_open = false;		/* current mask of the host at 0 */
	/* J9 pass 17 (ac_agg_stat): time of the transmit status interrupt */
	if ((st & AC_MI_TFS) && unlikely(brcms_ac_agg_stat()))
		WRITE_ONCE(ac->push.tfs_t, (u32)ktime_get_ns() | 1);
	w32(ac, AC_D11_MACINTMASK, 0);					/* 2 */
	r32(ac, AC_D11_MACINTMASK);
	ac->rxp.rd_isr++;
	spin_unlock(&ac->intlock);
	w32(ac, AC_D11_MACINTSTATUS, st);				/* 3 */
	if (st & AC_MI_DMAINT)						/* 4 */
		w32(ac, AC_D11_INTSTATUS(0), AC_I_RI);
	ac->intstatus |= st;
	ac->st.irqs++;
	return IRQ_WAKE_THREAD;
none:
	spin_unlock(&ac->intlock);
	return IRQ_NONE;
}

static void ac_schedule_reset(struct brcms_ac *ac, const char *why)
{
	ac_err(ac, "J6-18: fatal event (%s): warm restart scheduled\n", why);
	ac->reset_pending = true;
	schedule_work(&ac->reset_work);
}

/*
 * J9 pass 5: NAPI poll. Frames of FIFO 0 by lots, at most budget buffers
 * (clean-room spec 11 §3.9 steps 5 and 6, unchanged); when the ring is empty, the
 * acknowledgement of step 4 is written once more, the ring looked at again
 * (a frame that came after the last lot), and MI_DMAINT put back in the
 * mask if the thread is not running (it puts the mask back itself).
 */
static int ac_napi_poll(struct napi_struct *napi, int budget)
{
	struct brcms_ac *ac = container_of(napi, struct brcms_ac, napi);
	unsigned int prof = brcms_ac_rx_prof();
	unsigned long fl;
	u64 t0 = prof ? ktime_get_ns() : 0, t1;
	int done;

	if (budget <= 0)
		return 0;
	done = brcms_ac_rx_drain_budget(ac, budget);
	brcms_ac_rxf_poll(ac);		/* J9 pass 28: release on time */
	t1 = prof ? ktime_get_ns() : 0;
	ac->rxp.polls++;
	if (done >= budget) {
		ac->rxp.polls_full++;
		goto out;
	}
	w32(ac, AC_D11_INTSTATUS(0), AC_I_RI);
	if (brcms_ac_rx_pending(ac)) {
		done = budget;		/* polled again */
		goto out;
	}
	if (napi_complete_done(napi, done)) {
		spin_lock_irqsave(&ac->intlock, fl);
		ac->rx_napi_busy = false;
		if (ac->int_open && ac->clk)
			w32(ac, AC_D11_MACINTMASK, ac_imask(ac));
		spin_unlock_irqrestore(&ac->intlock, fl);
	}
out:
	if (prof) {
		u64 t = ktime_get_ns() - t0;

		ac->rxp.drain_ns += t1 - t0;
		ac->rxp.poll_ns += t;
		if (t > ac->rxp.poll_max)
			ac->rxp.poll_max = t;
	}
	return done;
}

/* NAPI stopped (interrupts closed): no poll runs or will run */
static void ac_napi_off(struct brcms_ac *ac)
{
	unsigned long fl;

	if (!ac->napi_on)
		return;
	napi_disable(&ac->napi);
	ac->napi_on = false;
	spin_lock_irqsave(&ac->intlock, fl);
	ac->rx_napi_busy = false;
	spin_unlock_irqrestore(&ac->intlock, fl);
}

/* Removal of the NAPI and its dummy device (radio stopped) */
static void ac_napi_free(struct brcms_ac *ac)
{
	if (!ac->napi_dev)
		return;
	ac_napi_off(ac);
	netif_napi_del(&ac->napi);
	free_netdev(ac->napi_dev);
	ac->napi_dev = NULL;
	ac->rx_napi = false;
}

static void ac_napi_on(struct brcms_ac *ac)
{
	if (!ac->rx_napi || ac->napi_on)
		return;
	napi_enable(&ac->napi);
	ac->napi_on = true;
}

static irqreturn_t ac_hw_thread(int irq, void *data)
{
	struct brcms_ac *ac = data;
	u32 st = ac->intstatus, st2;
	unsigned int prof = brcms_ac_rx_prof();
	bool poll = false;
	unsigned long fl;
	u64 t0 = prof ? ktime_get_ns() : 0, t;

	ac->intstatus = 0;
	/* second read, against the default mask (§3.1) */
	st2 = r32(ac, AC_D11_MACINTSTATUS);
	ac->rxp.rd_thread++;		/* J9 pass 13 */
	if (st2 == 0xffffffff) {
		ac_err(ac, "J6-18: hardware gone (macintstatus reads all ones)\n");
		return IRQ_HANDLED;		/* interrupts stay closed */
	}
	st2 &= ac_imask(ac);
	if (st2) {
		w32(ac, AC_D11_MACINTSTATUS, st2);
		if (st2 & AC_MI_DMAINT)
			w32(ac, AC_D11_INTSTATUS(0), AC_I_RI);
		st |= st2;
	}

	if (st & AC_MI_TFS) {						/* 6 */
		ac->st.tfs++;
		t = prof ? ktime_get_ns() : 0;
		brcms_ac_txstatus(ac);
		if (prof) {
			ac->rxp.txs_ns += ktime_get_ns() - t;
			ac->rxp.turns_txs++;
		}
	}
	if (st & AC_MI_PMQ)						/* 7 */
		ac->st.pmq++;
	if (st & AC_MI_PHYTXERR)					/* 9 */
		ac->st.phytxerr++;
	if (st & AC_MI_DMAINT) {					/* 10 */
		ac->st.dmaint++;
		if (brcms_ac_fifo_errors(ac)) {
			ac_schedule_reset(ac, "FIFO error");
			return IRQ_HANDLED;
		}
		if (prof)
			ac->rxp.turns_rx++;
		if (ac->napi_on) {
			/* J9 pass 5: MI_DMAINT stays masked until the poll ends */
			spin_lock_irqsave(&ac->intlock, fl);
			ac->rx_napi_busy = true;
			spin_unlock_irqrestore(&ac->intlock, fl);
			poll = true;
		} else {
			t = prof ? ktime_get_ns() : 0;
			brcms_ac_rx_drain(ac);
			if (prof)
				ac->rxp.drain_ns += ktime_get_ns() - t;
		}
	}
	if (st & AC_MI_TXSTOP)						/* 11 */
		ac->st.txstop++;
	if (st & AC_MI_BG_NOISE)		/* clean-room spec 28b §3.5, J8 pass 1b */
		brcms_ac_noise_irq(ac);
	if (st & AC_MI_GP0) {						/* 13 */
		ac->st.gp0++;
		brcms_ac_psm_dump(ac);
		ac_schedule_reset(ac, "MI_GP0, watchdog of the microcode");
		return IRQ_HANDLED;
	}
	if (st & AC_MI_TO) {						/* 14 */
		ac->st.to++;
		w32(ac, AC_D11_GPTIMER, 0);
	}
	if (st & AC_MI_RFDISABLE) {					/* 15 */
		if (!ac->st.rfdis++)
			ac_warn(ac, "J6-18: MI_RFDISABLE, phydebug %08x (radio disable input %u)\n",
				r32(ac, AC_D11_PHYDEBUG),
				!!(r32(ac, AC_D11_PHYDEBUG) & AC_D11_PHYDEBUG_RFD));
	}
	/* access point (clean-room spec 19 §3.5): nothing written on a TBTT */
	if (st & (AC_MI_TBTT | AC_MI_DTIM_TBTT))
		ac->ap.tbtt++;
	if (st & AC_MI_BIT25)
		ac->ap.bit25++;
	if (st & AC_MI_BCNTPL) {
		ac->ap.bcntpl++;
		ac->ap.bcn_wait = false;	/* re-armed by the update if needed */
		schedule_work(&ac->ap.bcn_work);
	}

	spin_lock_irqsave(&ac->intlock, fl);
	if (ac->irq_on) {
		ac->int_open = true;
		w32(ac, AC_D11_MACINTMASK, ac_imask(ac));
	}
	spin_unlock_irqrestore(&ac->intlock, fl);
	if (prof) {
		t = ktime_get_ns() - t0;
		ac->rxp.turns++;
		ac->rxp.turn_ns += t;
		if (t > ac->rxp.turn_max)
			ac->rxp.turn_max = t;
	}
	/*
	 * J9 pass 5: the poll is scheduled once the mask is back (without
	 * MI_DMAINT). Bottom halves are held around it so that a poll in the
	 * softirq runs here, at local_bh_enable, rather than later from
	 * ksoftirqd; a threaded NAPI only wakes its thread.
	 */
	if (poll) {
		local_bh_disable();
		napi_schedule(&ac->napi);
		local_bh_enable();
	}
	return IRQ_HANDLED;
}

/* ---------------------------------------------------------------------- */
/* Bring-up and stop (clean-room spec 18 §3.3 to §3.5)                                */
/* ---------------------------------------------------------------------- */

/*
 * C1 of clean-room spec 18: macintmask reads 0 while an interrupt is being handled
 * (§3.1, C3), so the read-back is retried until the handler has reopened
 * the mask; a 0 read with the mask closed by the handler is not a gap.
 */
static void ac_log_intmask(struct brcms_ac *ac)
{
	u32 m = 0;
	int i, waits = 0;

	for (i = 0; i < 50; i++) {
		m = r32(ac, AC_D11_MACINTMASK);
		if (m || !ac->irq_on || ac->int_open)
			break;
		waits++;
		usleep_range(100, 200);	/* lets the IRQ thread run */
	}
	if (!m && ac->irq_on && !ac->int_open) {
		ac_info(ac, "J6-18-C1: macintmask 00000000 while an interrupt is handled, %d reads: not checked\n",
			waits + 1);
		return;
	}
	ac_info(ac, "J6-18-C1: macintmask %08x (wrote %08x; bits 5 6 11 13 15 16 28 29 31 %s, bit 2 %u)%s\n",
		m, ac_imask(ac),
		(m & 0xb001a860) == 0xb001a860 ? "set" : "NOT ALL SET",
		!!(m & AC_MI_TBTT),
		waits ? " after an interrupt was handled" : "");
}

static void ac_log_start(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = &ac->bus->drv_cc;
	u32 cap = cc->core ? bcma_cc_read32(cc, BCMA_CC_CAP) : 0;
	u32 mc = r32(ac, AC_D11_MACCONTROL);

	ac_log_intmask(ac);
	ac_info(ac, "J6-18-C2: queue masks 0x024 %08x, 0x02c %08x 0x034 %08x 0x03c %08x 0x044 %08x 0x04c %08x\n",
		r32(ac, AC_D11_INTMASK(0)), r32(ac, AC_D11_INTMASK(1)),
		r32(ac, AC_D11_INTMASK(2)), r32(ac, AC_D11_INTMASK(3)),
		r32(ac, AC_D11_INTMASK(4)), r32(ac, AC_D11_INTMASK(5)));
	ac_info(ac, "J6-18-C5: ChipCommon capabilities %08x, bit 28 (PMU) %u\n",
		cap, !!(cap & AC_CC_CAP_PMU));
	ac_info(ac, "J6-18-C6: maccontrol %08x (%s; station 44020403, monitor 45520403, bit 31 aside)\n",
		mc, ac_is_sta(ac) ? "station" : ac->monitor ? "monitor" : "no interface");
}

/*
 * Full init of the core on the channel of mac80211, up to the MAC enabled
 * (clean-room spec 18 §3.4 steps 1 to 9 and 11, 14; §3.3 step 7 for a warm restart).
 * Interrupts stay closed; the caller opens them.
 */
static int ac_hw_init(struct brcms_ac *ac)
{
	u16 cs = ac->cur_cs ? ac->cur_cs : ac_cs(ac, ac->cur_chan);
	int f;

	/* no frame posted until the rings are set up again */
	spin_lock_bh(&ac->txlock);
	ac->tx_dma_on = false;
	spin_unlock_bh(&ac->txlock);
	/* no access point until the BSS start of clean-room spec 19 runs again */
	ac->ap.up = false;
	ac->ap.bcn_wait = false;
	ac->intmask_ap = 0;

	brcms_ac_bp_first_up(ac);					/* 1 */
	ac->forcefastclk = true;					/* 3 */
	brcms_ac_corereset(ac, ac->core_flags);
	brcms_ac_tx_flush_rings(ac);	/* §3.3 step 5, DMA stopped */
	brcms_ac_bp_chipctl_clear(ac);

	if (brcms_ac_coreinit(ac))					/* 6 */
		return -EIO;
	ac->phy_init_por = true;	/* PHY reset: the catalogue again */
	ac->chanspec = 0;
	ac->chanspec_req = cs;
	brcms_ac_bsinit(ac);
	if (!ac->chanspec || !ac->vco_done) {
		ac_err(ac, "J6: PHY init on channel %u failed (VCO %s)\n",
		       ac->cur_chan, ac->vco_done ? "done" : "NOT DONE");
		return -EIO;
	}
	if (!ac->quiet || ac_is_ap(ac))
		brcms_ac_ap_log_d1(ac);		/* clean-room spec 19 D1 */
	/* 5: EDCF in use (mac80211 always has the four queues) */
	ac->host_flags[0] |= AC_MHF1_EDCF;
	brcms_ac_write_shm(ac, AC_M_HOST_FLAGS1, ac->host_flags[0]);

	/* 15b §3.2: steps 3, 5, 6, 7 */
	brcms_ac_tx_mac_init(ac);
	brcms_ac_ratetable(ac);
	w16(ac, AC_D11_IFS_CTL, r16(ac, AC_D11_IFS_CTL) | 0x0004);
	for (f = 0; f < 4; f++)
		brcms_ac_edcf_write(ac, f);
	/* addresses and modes of the interface (§3.3 step 7, §3.7) */
	if (!ac->tx_blocked)
		brcms_ac_amt_set_mac(ac, ac_own_addr(ac));
	ac_apply_bssid(ac);
	ac_apply_mode(ac);
	if (ac->band_2g && ac->short_slot)
		brcms_ac_set_slot(ac, true);
	brcms_ac_ampdu_log_e1(ac);		/* clean-room spec 20 E1, MAC suspended */
	/*
	 * Clean-room spec 24 §3.3: key table emptied, then every known key put back,
	 * before the MAC runs again and before any frame is posted.
	 */
	brcms_ac_key_init(ac);
	/*
	 * J9 pass 8 (clean-room spec 36 §5 point 4): on a listen-only chanspec the
	 * silence is posted again at the end of the MAC init, before the MAC
	 * runs (the core reset dropped it; entry 63 was written above).
	 */
	brcms_ac_listen_hw_init(ac);

	brcms_ac_mac_enable(ac);					/* 15b 8 */
	brcms_ac_tx_mac_up(ac);			/* 15b 9, carrier sense */
	if (brcms_ac_cs_bw(ac->chanspec) != AC_BW_20)
		brcms_ac_bw_log(ac);		/* clean-room spec 25 §5 */
	brcms_ac_txlmt_init(ac);					/* 11 */
	brcms_ac_retry_write(ac);
	if (!ac->quiet)
		brcms_ac_fb_limits_log(ac);	/* J7 correction, F0 */
	if (ac->assoc) {						/* §3.3 8 */
		brcms_ac_mac_suspend(ac);
		ac_assoc_timing(ac);
		brcms_ac_mac_enable(ac);
	}
	brcms_ac_tx_bringup_end(ac);		/* 14: 0xA00, after every reset */
	brcms_ac_clk_dynamic(ac);					/* 9 */

	/* safety read-back before any frame (16b C1, 16 A2/A4) */
	if (!ac_safety_full(ac, ac->quiet ? NULL : "J6-16b-C1/16-A4"))
		ac_safety_fail(ac, "read-back after the init");
	brcms_ac_ampdu_stats(ac, true);		/* starting point of the counters */
	/* J9 pass 4 (clean-room spec 37 §3.4 point 3): F1, then the general words */
	if (!ac->tx_blocked)
		brcms_ac_bf_up(ac);
	return 0;
}

/* Hardware side of the stop (§3.5 step 6), interrupts already closed */
static void ac_hw_down(struct brcms_ac *ac)
{
	brcms_ac_radar_down(ac);	/* no PHY read after this point */
	brcms_ac_listen_down(ac);	/* J9 pass 8: the core reset drops it */
	if (!ac->clk)
		return;
	if (r32(ac, AC_D11_MACCONTROL) & AC_MCTL_EN_MAC)
		brcms_ac_mac_suspend(ac);
	brcms_ac_corereset(ac, ac->core_flags);	/* stops the rings */
	brcms_ac_tx_flush_rings(ac);
	brcms_ac_coredisable(ac);
	brcms_ac_bp_chipctl_clear(ac);
	ac->tx_dma_on = false;
}

/* Warm restart (§3.3), mutex held */
static void ac_reinit(struct brcms_ac *ac, const char *why)
{
	ktime_t t0 = ktime_get();
	int ret;

	ac->st.resets++;
	ieee80211_stop_queues(ac->hw);
	/* J9 pass 17, clean-room spec 40 §3.5: the A-MSDUs being formed are emptied */
	brcms_ac_adrv_drain(ac, NULL, false);
	ac_int_close(ac);
	synchronize_irq(ac->core->irq);
	ac_napi_off(ac);		/* J9 pass 5: no poll on the ring below */
	ac->reset_pending = false;
	ac_info(ac, "J6-18-C13: warm restart %u (%s): maccontrol %08x\n",
		ac->st.resets, why, r32(ac, AC_D11_MACCONTROL));
	ret = ac_hw_init(ac);
	if (ret) {
		ac_err(ac, "J6-18: warm restart failed (%d): radio left stopped\n",
		       ret);
		ac_hw_down(ac);
		ac->hw_up = false;
		return;
	}
	ac_napi_on(ac);
	ac_int_open(ac);
	brcms_ac_temp_full_req(ac, "MAC init, warm restart");	/* clean-room spec 28 §3.9 */
	ac_info(ac, "J6-18-C13: warm restart done in %lld ms: maccontrol %08x, macintmask %08x, 0x188 %08x, 0x612 %u\n",
		ktime_ms_delta(ktime_get(), t0), r32(ac, AC_D11_MACCONTROL),
		r32(ac, AC_D11_MACINTMASK), r32(ac, AC_D11_TSF_CFPREP),
		r16(ac, AC_D11_TSF_CFPPRETBTT));
	ac_log_amt(ac, "after the warm restart");
	ac_ap_start(ac, "warm restart");	/* clean-room spec 18 §3.3: BSS restarted */
	/* clean-room spec 28b §3.4: the rings are empty now; a held change is applied */
	brcms_ac_txc_resume(ac, "warm restart, rings flushed");
	if (!ac->temp.hold) {
		ac->push.c.wk_all++;		/* J9 pass 18 */
		ieee80211_wake_queues(ac->hw);
		brcms_ac_push_kick_all(ac);	/* J9 pass 18, ac_tx_nostop */
	}
}

static void ac_reset_work(struct work_struct *w)
{
	struct brcms_ac *ac = container_of(w, struct brcms_ac, reset_work);

	mutex_lock(&ac->mtx);
	if (ac->hw_up && ac->reset_pending)
		ac_reinit(ac, "fatal event");
	mutex_unlock(&ac->mtx);
}

static void ac_stats_log(struct brcms_ac *ac)
{
	/* J9 pass 14: the last segment, receive buffers with a length lost */
	ac_info(ac, "J6-18-C14: %u s, channel %u: irqs %u (TFS %u, DMAINT %u, PHYTXERR %u, PMQ %u, TO %u), restarts %u; TX %u posted, %u refused, %u dropped; status %u (ACK %u, no ACK %u, bad %u, suppress 4: %u); RX %u (FCS %u, other channel %u, PLCP %u, A-MSDU %u, dropped %u, giants %u); RX buffers: zero length %u, header of the last frame %u, length out of range %u, length waited for %u, descriptor index past the ring %u (ring %s)\n",
		ac->wd_ticks, AC_CS_CHAN(ac->chanspec), ac->st.irqs, ac->st.tfs,
		ac->st.dmaint, ac->st.phytxerr, ac->st.pmq, ac->st.to,
		ac->st.resets, ac->st.tx, ac->st.tx_refused, ac->st.tx_dropped,
		ac->st.txs, ac->st.txs_ack, ac->st.txs_noack, ac->st.txs_bad,
		ac->st.txs_supr[4], ac->st.rx, ac->st.rx_fcs, ac->st.rx_stale,
		ac->st.rx_plcp, ac->st.rx_amsdu, ac->st.rx_drop,
		ac->rxs.giants, ac->rxs.zero_len, ac->rxs.stale,
		ac->rxs.len_odd, ac->rxs.len_retry, ac->rxs.curr_bad,
		ac->rx_nowr ? "unwritten" : "zeroed");
	brcms_ac_rxpool_log(ac, "since the start");	/* J9 pass 15, if on */
	brcms_ac_key_stats(ac);
	ac_info(ac, "J7-25: chanspec %04x: RX by PLCP width 20/40/80 MHz %u/%u/%u, by PhyRxStatus_0 15:12 = 0/1/2/4/8/other %u/%u/%u/%u/%u/%u, RxChan 13:8 other than the tune %u; TX 20/40/80 MHz %u/%u/%u, narrowed to the channel %u\n",
		ac->chanspec, ac->ws.bw[0], ac->ws.bw[1], ac->ws.bw[2],
		ac->ws.sb[0], ac->ws.sb[1], ac->ws.sb[2], ac->ws.sb[3],
		ac->ws.sb[4], ac->ws.sb[5], ac->ws.cs_other, ac->ws.tx_bw[0],
		ac->ws.tx_bw[1], ac->ws.tx_bw[2], ac->ws.tx_narrowed);
	if (ac->vht)
		ac_info(ac, "J7-26: TX VHT %u (LDPC %u, alone with bit 2 %u, refused %u); RX VHT with a PLCP %u, next subframes %u, reserved bits not at 1 %u, invalid rates given as MCS 0 %u\n",
			ac->ws.tx_vht, ac->ws.tx_vht_ldpc, ac->ws.tx_vht_alone,
			ac->ws.tx_vht_bad, ac->ws.rx_vht, ac->ws.rx_vht_next,
			ac->ws.rx_vht_rsvd, ac->ws.rx_vht_bad);
	if (ac->vht)
		ac_info(ac, "J7-26-T: VHT frames with a status, acked/given: 20 MHz 1/2/3 ss %u/%u %u/%u %u/%u; 40 MHz %u/%u %u/%u %u/%u; 80 MHz %u/%u %u/%u %u/%u\n",
			ac->ws.vht_acked[0][0], ac->ws.vht_sent[0][0],
			ac->ws.vht_acked[0][1], ac->ws.vht_sent[0][1],
			ac->ws.vht_acked[0][2], ac->ws.vht_sent[0][2],
			ac->ws.vht_acked[1][0], ac->ws.vht_sent[1][0],
			ac->ws.vht_acked[1][1], ac->ws.vht_sent[1][1],
			ac->ws.vht_acked[1][2], ac->ws.vht_sent[1][2],
			ac->ws.vht_acked[2][0], ac->ws.vht_sent[2][0],
			ac->ws.vht_acked[2][1], ac->ws.vht_sent[2][1],
			ac->ws.vht_acked[2][2], ac->ws.vht_sent[2][2]);
	brcms_ac_fb_stats(ac);
	brcms_ac_rank_log(ac);
	brcms_ac_clm_stats(ac, "periodic");	/* J8 pass 3b, ac_clm=1 */
	brcms_ac_bf_stats(ac);			/* J9 pass 4, clean-room spec 37 */
	brcms_ac_amsdu_stats(ac);		/* J9 pass 6, clean-room spec 38 */
	brcms_ac_rxst_stats(ac);		/* J9 pass 24, ac_rx_perstat */
	brcms_ac_dsn_stats(ac);			/* J9 pass 25, clean-room spec 42 */
	brcms_ac_iqcal_stats(ac);		/* J9 pass 26, clean-room spec 43 P5 */
	brcms_ac_amsdu_tx_stats(ac);		/* J9 pass 7, clean-room spec 38 group C */
	if (ac->rx_csum)			/* J9 pass 13, part A */
		brcms_ac_rx_csum_stats(ac);
	if (brcms_ac_rx_prof())			/* J9 pass 5 */
		brcms_ac_rxp_log(ac, true);
	if (brcms_ac_tx_prof())			/* J9 pass 7 */
		brcms_ac_txp_log(ac, true);
	brcms_ac_push_log(ac);			/* J9 pass 16 */
	brcms_ac_agghw_log(ac);			/* J9 pass 19, ac_agg_hw */
	brcms_ac_adrv_log(ac);			/* J9 pass 17 */
	brcms_ac_txfl_log(ac);			/* J9 pass 27 */
	brcms_ac_rxf_log(ac);			/* J9 pass 28 */
}

/* MAC watchdog, 1 s (§3.10) plus the radio safety read-backs */
static void ac_watchdog(struct work_struct *w)
{
	struct brcms_ac *ac = container_of(to_delayed_work(w), struct brcms_ac,
					   watchdog);
	bool ok;

	mutex_lock(&ac->mtx);
	if (!ac->hw_up)
		goto out;
	ac->wd_ticks++;							/* 2 */
	if (ac_force_reset) {
		ac_force_reset = false;
		ac_reinit(ac, "asked by ac_force_reset");
		goto resched;
	}
	if (brcms_ac_fifo_errors(ac)) {					/* 4 */
		ac_reinit(ac, "FIFO error seen by the watchdog");
		goto resched;
	}
	/*
	 * J9 pass 21 (clean-room spec 38b C4): MCTL_KEEPBADFCS asked or withdrawn; J9
	 * pass 24: also while ac_rx_perstat counts, whatever ac_amsdu_rx
	 */
	brcms_ac_rxst_turn(ac);
	if ((brcms_ac_amsdu_keepbadfcs(ac) || ac->rxst_on) != ac->rx_kbf) {
		ac->rx_kbf = !ac->rx_kbf;
		ac_apply_mode(ac);
		ac_info(ac, "J9-P21-C: MCTL_KEEPBADFCS %s (ac_rx_keepbadfcs, ac_rx_perstat): maccontrol %08x\n",
			ac->rx_kbf ? "set" : "cleared",
			r32(ac, AC_D11_MACCONTROL));
	}
	/* J8 pass 2: the guard of an open loop, first (it cuts by itself) */
	brcms_ac_loop_guard(ac, "watchdog");
	brcms_ac_loop_window(ac);	/* pass 2d: clean-room spec 29 §3.5, loop open */
	if (!ac->tx_blocked) {
		/* every second: loop bits and power fields; every 30 s: all */
		ok = brcms_ac_txpwr_loop_cut(ac) &&
		     brcms_ac_rate_pwr_ok(ac, NULL);
		if (ok && !(ac->wd_ticks % 30))
			ok = brcms_ac_txpwr_check(ac, NULL);
		if (!ok)
			ac_safety_fail(ac, "watchdog read-back");
	}
	brcms_ac_phy_watchdog(ac);	/* J8 pass 1, clean-room spec 28 §3.8, §3.9 */
	brcms_ac_tssi_turn(ac);		/* J8 pass 2: diagnosis line (R7, D5) */
	brcms_ac_crs_sample(ac);	/* J7 diagnosis, d11 registers only */
	brcms_ac_radar_turn(ac);	/* J9 pass 1: summary line (clean-room spec 36 §8) */
	brcms_ac_listen_turn(ac);	/* J9 pass 8: proof of the silence */
	brcms_ac_bf_turn(ac);		/* J9 pass 4: guard of F2 (clean-room spec 37) */
	if (ac_stats_s && !(ac->wd_ticks % ac_stats_s)) {
		ac_stats_log(ac);
		brcms_ac_ampdu_stats(ac, false);
	}
	if (ac->ap.up) {
		unsigned int n = ac->wd_ticks - ac->ap.t0;

		if (n == 3 || n == 10 ||
		    (ac_stats_s && !(ac->wd_ticks % ac_stats_s)))
			brcms_ac_ap_counters(ac, "watchdog");
	}
	brcms_ac_temp_upd(ac);		/* clean-room spec 28 §3.7, end of the turn */
resched:
	/*
	 * J8 pass 1b: one turn every 1 000 ms of wall time (clean-room spec 18 §3.10).
	 * Rescheduling HZ after the end of a turn let the turns slip by the
	 * time of the turn itself (about 5 % on 21/11/2026: 120 turns in
	 * 127 s), so the durations of clean-room spec 28 counted in turns ran late. The
	 * next turn is now one second after the previous deadline; a turn
	 * that ran late restarts from now.
	 */
	if (ac->hw_up) {
		unsigned long now = jiffies;

		ac->wd_next += HZ;
		if (time_before_eq(ac->wd_next, now))
			ac->wd_next = now + 1;
		schedule_delayed_work(&ac->watchdog, ac->wd_next - now);
	}
out:
	mutex_unlock(&ac->mtx);
}

/* ---------------------------------------------------------------------- */
/* mac80211 operations                                                     */
/* ---------------------------------------------------------------------- */

static void ac_op_tx(struct ieee80211_hw *hw, struct ieee80211_tx_control *ctl,
		     struct sk_buff *skb)
{
	struct brcms_ac *ac = hw->priv;
	u64 t;

	/*
	 * J9 pass 17: with ac_amsdu_drv and the handler of mac80211
	 * (ac_tx_push=0), a QoS data frame it takes out of a queue may join
	 * the A-MSDU held open for its FIFO (ac_txamsdu.c)
	 */
	if (unlikely(ac->adrv.mode) && brcms_ac_adrv_tx(ac, ctl->sta, skb))
		return;
	if (likely(!brcms_ac_tx_prof())) {
		brcms_ac_xmit(ac, ctl->sta, skb);
		return;
	}
	/* J9 pass 7: time of the whole transmit path of the driver */
	t = ktime_get_ns();
	brcms_ac_xmit(ac, ctl->sta, skb);
	t = ktime_get_ns() - t;
	ac->txp.xmit++;
	ac->txp.xmit_ns += t;
	if (t > ac->txp.xmit_max)
		ac->txp.xmit_max = t;
}

static int ac_op_start(struct ieee80211_hw *hw)
{
	struct brcms_ac *ac = hw->priv;
	struct ieee80211_channel *ch = hw->conf.chandef.chan;
	int ret;

	u16 cs;

	mutex_lock(&ac->mtx);
	cs = ac_chandef_cs(ac, &hw->conf.chandef);
	ac_reg_limit(ac, ch);		/* J8 pass 2 */
	if (cs) {
		ac->cur_chan = ch->hw_value;
		ac->cur_cs = cs;
	} else if (ch && ac_chan_ok(ac, ch->hw_value)) {
		ac->cur_chan = ch->hw_value;
		ac->cur_cs = ac_cs(ac, ac->cur_chan);
	} else {
		ac->cur_cs = ac_cs(ac, ac->cur_chan);
	}
	/*
	 * Mode bits from the state of mac80211, not from the last session:
	 * after the last monitor is removed, mac80211 clears its monitor flag
	 * without telling a stopped driver (C6 of clean-room spec 18).
	 */
	ac->monitor = !!(hw->conf.flags & IEEE80211_CONF_MONITOR);
	ac->scanning = false;
	brcms_ac_listen_start(ac);	/* J9 pass 8: before the init */
	ac->host_flags[1] &= ~(AC_MHF2_SCAN_TSF | AC_MHF2_SCAN_10);
	ac->quiet = false;
	ac->tx_blocked = false;
	ac->safety_logged = false;
	ac->wd_ticks = 0;
	memset(&ac->st, 0, sizeof(ac->st));
	memset(&ac->ag, 0, sizeof(ac->ag));
	memset(&ac->ks, 0, sizeof(ac->ks));
	memset(&ac->ws, 0, sizeof(ac->ws));
	ac->ap.wanted = false;
	ac->ap.bcn_err_logged = false;
	atomic_set(&ac->ap.sleepers, 0);
	brcms_ac_chain_policy_ok(ac);
	brcms_ac_rx_mode(ac, true);	/* J9 pass 5, before the ring is filled */
	brcms_ac_txp_reset(ac);		/* J9 pass 7 */
	brcms_ac_push_reset(ac);	/* J9 pass 16 */
	brcms_ac_agghw_start(ac);	/* J9 pass 19 */
	brcms_ac_adrv_reset(ac);	/* J9 pass 17 */
	brcms_ac_dsn_start(ac);		/* J9 pass 25, before the init */
	{
		u8 mode = ac->atx.mode;	/* counters cleared, mode kept */
		bool on = ac->atx.on;	/* J9 pass 17 */

		memset(&ac->atx, 0, sizeof(ac->atx));
		ac->atx.mode = mode;
		ac->atx.on = on;
	}

	ret = ac_hw_init(ac);
	if (ret)
		goto fail;
	ret = request_threaded_irq(ac->core->irq, ac_hw_isr, ac_hw_thread,
				   IRQF_SHARED, "brcmsmac-ac", ac);
	if (ret) {
		ac_err(ac, "IRQ %d not available (%d)\n", ac->core->irq, ret);
		goto fail;
	}
	if (bcma_host_pci_irq_ctl(ac->bus, ac->core, true))
		ac_warn(ac, "PCI interrupt routing of the core failed\n");
	ac->hw_up = true;
	ac_napi_on(ac);
	ac_int_open(ac);
	brcms_ac_temp_start(ac);	/* clean-room spec 28: MAC init asks a full calibration */
	brcms_ac_radar_start(ac);	/* J9 pass 1: scan of the queue (clean-room spec 36 §3) */
	ac_log_start(ac);
	ac_log_amt(ac, "after the start");
	ac_info(ac, "J6: started on channel %u (chanspec %04x), %s\n",
		ac->cur_chan, ac->chanspec,
		ac->tx_blocked ? "EMISSION BLOCKED" : "emission allowed");
	ac->quiet = true;
	ac->wd_next = jiffies + HZ;
	schedule_delayed_work(&ac->watchdog, HZ);
	mutex_unlock(&ac->mtx);
	/*
	 * stop() stopped the queues of mac80211; nothing else wakes them, so
	 * without this a second start never gets a frame (pass 1, gap 1).
	 */
	ieee80211_wake_queues(hw);
	return 0;
fail:
	ac_hw_down(ac);
	brcms_ac_rx_mode(ac, false);
	mutex_unlock(&ac->mtx);
	return ret ? ret : -EIO;
}

static void ac_op_stop(struct ieee80211_hw *hw, bool suspend)
{
	struct brcms_ac *ac = hw->priv;
	bool was_up;

	ieee80211_stop_queues(hw);
	mutex_lock(&ac->mtx);
	ac_ap_stop(ac, "interface stopped");
	ac->ap.wanted = false;
	was_up = ac->hw_up;
	ac->hw_up = false;
	ac_int_close(ac);					/* §3.5 step 2 */
	mutex_unlock(&ac->mtx);
	if (!was_up)
		return;
	free_irq(ac->core->irq, ac);
	bcma_host_pci_irq_ctl(ac->bus, ac->core, false);
	ac_napi_off(ac);		/* J9 pass 5, after the thread */
	cancel_delayed_work_sync(&ac->watchdog);		/* step 4 */
	cancel_work_sync(&ac->reset_work);
	cancel_work_sync(&ac->ap.bcn_work);
	cancel_work_sync(&ac->ap.hf_work);
	cancel_work_sync(&ac->txc_work);
	brcms_ac_push_stop(ac);		/* J9 pass 16, BH work of ac_tx_push=2 */
	cancel_delayed_work_sync(&ac->lp.poll);
	brcms_ac_radar_stop(ac);	/* J9 pass 1, scan of the queue */
	brcms_ac_pt_stop(ac);		/* J8 pass 3c, test frames */

	mutex_lock(&ac->mtx);
	/*
	 * Correction of 21/11/2026: every line that reads the
	 * core, the PHY or the shared memory goes out here, core still
	 * running; after ac_hw_down only the wrapper registers are read.
	 */
	brcms_ac_ampdu_stats(ac, false);
	ac_stats_log(ac);
	brcms_ac_bf_down(ac);		/* J9 pass 4, clean-room spec 37 §3.4 point 4 */
	ac_info(ac, "J6-18-C12: stop: macintmask %08x before the reset\n",
		brcms_ac_core_live(ac) ? r32(ac, AC_D11_MACINTMASK) : 0);
	ac_hw_down(ac);						/* step 6 */
	brcms_ac_rx_mode(ac, false);	/* J9 pass 5: DMA stopped, skbs freed */
	ac->lp.open = false;		/* core reset: loop state of the PHY gone */
	ac_info(ac, "J6-18-C12: stopped: reset_ctl %x, ioctl %x; pending %u %u %u %u %u %u\n",
		bcma_aread32(ac->core, BCMA_RESET_CTL),
		bcma_aread32(ac->core, BCMA_IOCTL), ac->txq[0].pending,
		ac->txq[1].pending, ac->txq[2].pending, ac->txq[3].pending,
		ac->txq[4].pending, ac->txq[5].pending);
	brcms_ac_key_forget_all(ac);	/* the core was reset: nothing kept */
	ac->quiet = false;
	/* filters: mac80211 pushes them again through configure_filter */
	ac->fif = 0;
	ac->monitor = false;
	ac->scanning = false;
	mutex_unlock(&ac->mtx);
}

static int ac_op_add_interface(struct ieee80211_hw *hw,
			       struct ieee80211_vif *vif)
{
	struct brcms_ac *ac = hw->priv;

	if (vif->type != NL80211_IFTYPE_STATION &&
	    vif->type != NL80211_IFTYPE_AP)
		return -EOPNOTSUPP;
	mutex_lock(&ac->mtx);
	if (ac->vif) {
		mutex_unlock(&ac->mtx);
		return -EBUSY;
	}
	/* J9 pass 8: monitor alone on a listen-only channel */
	if (brcms_ac_listen_refuse(ac, AC_LS_IFACE)) {
		mutex_unlock(&ac->mtx);
		return -EBUSY;
	}
	ac->vif = vif;
	eth_zero_addr(ac->bssid);
	ac->assoc = false;
	ac->ap.wanted = false;
	brcms_ac_edcf_defaults(ac);
	if (ac->hw_up) {
		brcms_ac_mac_suspend(ac);
		if (!ac->tx_blocked)
			brcms_ac_amt_set_mac(ac, vif->addr);
		ac_apply_bssid(ac);
		ac_apply_mode(ac);
		brcms_ac_mac_enable(ac);
		ac_info(ac, "J6-18-C6: %s %pM: maccontrol %08x (expected 44020403, bit 31 aside%s)\n",
			ac_is_ap(ac) ? "access point" : "station", vif->addr,
			r32(ac, AC_D11_MACCONTROL),
			ac_is_ap(ac) ? "; MCTL_AP only once the BSS starts" : "");
	}
	mutex_unlock(&ac->mtx);
	return 0;
}

static void ac_op_remove_interface(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif)
{
	struct brcms_ac *ac = hw->priv;

	mutex_lock(&ac->mtx);
	ac_ap_stop(ac, "interface removed");
	ac->ap.wanted = false;
	ac->vif = NULL;
	eth_zero_addr(ac->bssid);
	ac->assoc = false;
	if (ac->hw_up) {
		brcms_ac_mac_suspend(ac);
		/* J9 pass 8: entry 63 stays empty while the silence holds */
		if (!ac->tx_blocked && !ac->ls.muted)
			brcms_ac_amt_write(ac, AC_AMT_MAC, ac_own_addr(ac),
					   0x8008);
		ac_apply_bssid(ac);
		ac_apply_mode(ac);
		brcms_ac_mac_enable(ac);
	}
	mutex_unlock(&ac->mtx);
}

static int ac_op_config(struct ieee80211_hw *hw, int radio_idx, u32 changed)
{
	struct ieee80211_conf *conf = &hw->conf;
	struct brcms_ac *ac = hw->priv;
	int ret = 0;

	mutex_lock(&ac->mtx);
	if (changed & IEEE80211_CONF_CHANGE_CHANNEL) {
		struct ieee80211_channel *ch = conf->chandef.chan;
		u16 cs = ac_chandef_cs(ac, &conf->chandef);

		if (!cs) {
			ac_err(ac, "channel %u width %d (centre %u MHz) refused (allowed: 1-13, 36/40/44/48 in 20 MHz; 38 and 46 in 40 MHz with ac_max_bw=40; 42 in 80 MHz with ac_max_bw=80; with ac_radar_listen=1, listen-only 52-64 and 100-140, 40 MHz centres 54 to 134, 80 MHz centres 58, 106, 122)\n",
			       ch ? ch->hw_value : 0, conf->chandef.width,
			       conf->chandef.center_freq1);
			ret = -EINVAL;
		} else if (brcms_ac_listen_tune_begin(ac, cs)) {
			/* J9 pass 8: interface, alert or posted frames */
			ret = -EBUSY;
		} else {
			ac->cur_chan = ch->hw_value;
			ac->cur_cs = cs;
			ac_reg_limit(ac, ch);	/* J8 pass 2 */
			if (ac->hw_up) {
				ret = brcms_ac_set_chanspec(ac, cs);
				if (ret)
					ac_err(ac, "J6: tune to channel %u (chanspec %04x) failed (%d)\n",
					       ac->cur_chan, cs, ret);
				else if (ac->ap.up)
					/* 0x0CE follows the side band (25 §2.7) */
					brcms_ac_bcn_update(ac);
				if (!ac->tx_safe && !ac->tx_blocked)
					ac_safety_fail(ac, "read-back after a tune");
			}
		}
	}
	if (changed & IEEE80211_CONF_CHANGE_MONITOR) {
		ac->monitor = !!(conf->flags & IEEE80211_CONF_MONITOR);
		if (ac->hw_up) {
			ac_apply_mode(ac);
			ac_info(ac, "J6-18-C6: monitor flag %u: maccontrol %08x (%s expected, bit 31 aside)\n",
				ac->monitor, r32(ac, AC_D11_MACCONTROL),
				ac->monitor ? "45520403" :
				ac_is_sta(ac) ? "44020403" : "no interface,");
		}
	}
	if (changed & IEEE80211_CONF_CHANGE_RETRY_LIMITS) {
		ac->srl = clamp_t(u8, conf->short_frame_max_tx_count, 1, 15);
		ac->lrl = clamp_t(u8, conf->long_frame_max_tx_count, 1, 15);
		if (ac->hw_up)
			brcms_ac_retry_write(ac);
	}
	mutex_unlock(&ac->mtx);
	return ret;
}

static void ac_copy_bssid(struct brcms_ac *ac, const u8 *bssid)
{
	if (bssid)
		ether_addr_copy(ac->bssid, bssid);
	else
		eth_zero_addr(ac->bssid);
}

static void ac_op_bss_info_changed(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif,
				   struct ieee80211_bss_conf *info, u64 changed)
{
	struct brcms_ac *ac = hw->priv;

	mutex_lock(&ac->mtx);
	if (changed & BSS_CHANGED_BEACON_INT)
		ac->beacon_int = info->beacon_int;
	if (changed & BSS_CHANGED_BASIC_RATES)
		ac->basic_rates = info->basic_rates ? info->basic_rates :
				  ac_basic_default(ac);
	if (vif->type == NL80211_IFTYPE_AP) {
		ac_bss_ap(ac, vif, info, changed);
		goto out;
	}
	if (!ac->hw_up) {
		if (changed & BSS_CHANGED_BSSID)
			ac_copy_bssid(ac, info->bssid);
		if (changed & BSS_CHANGED_ASSOC)
			ac->assoc = vif->cfg.assoc;
		if (changed & BSS_CHANGED_ERP_SLOT)
			ac->short_slot = info->use_short_slot;
		goto out;
	}

	if (changed & BSS_CHANGED_BSSID) {
		ac_copy_bssid(ac, info->bssid);
		brcms_ac_mac_suspend(ac);
		ac_apply_bssid(ac);
		brcms_ac_mac_enable(ac);
		ac_log_amt(ac, "BSSID");
	}
	if (changed & BSS_CHANGED_ASSOC) {
		ac->assoc = vif->cfg.assoc;
		brcms_ac_mac_suspend(ac);
		if (ac->assoc) {
			ac_assoc_timing(ac);
			brcms_ac_temp_full_req(ac, "association");	/* 28 §3.9 */
		} else {
			ac_disassoc(ac);
			ac->basic_rates = ac_basic_default(ac);
			brcms_ac_ratetable(ac);
		}
		brcms_ac_mac_enable(ac);
		ac_info(ac, "J6-18-C9: %s: 0x188 %08x, 0x612 %u, M_PRETBTT %u, M_BCN_LI %u, beacon %u TU\n",
			ac->assoc ? "associated" : "disassociated",
			r32(ac, AC_D11_TSF_CFPREP), r16(ac, AC_D11_TSF_CFPPRETBTT),
			brcms_ac_read_shm(ac, AC_M_PRETBTT),
			brcms_ac_read_shm(ac, AC_M_BCN_LI), ac->beacon_int);
		ac_log_amt(ac, ac->assoc ? "associated" : "disassociated");
	} else if ((changed & BSS_CHANGED_BEACON_INT) && ac->assoc) {
		brcms_ac_mac_suspend(ac);
		ac_assoc_timing(ac);
		brcms_ac_mac_enable(ac);
	}
	if (changed & BSS_CHANGED_ERP_SLOT)
		brcms_ac_set_slot(ac, info->use_short_slot);
	if ((changed & BSS_CHANGED_BASIC_RATES) && ac->assoc) {
		brcms_ac_mac_suspend(ac);
		brcms_ac_ratetable(ac);
		brcms_ac_mac_enable(ac);
	}
out:
	mutex_unlock(&ac->mtx);
}

#define AC_FIF_SUPPORTED	(FIF_ALLMULTI | FIF_FCSFAIL | FIF_CONTROL | \
				 FIF_OTHER_BSS | FIF_PSPOLL | \
				 FIF_BCN_PRBRESP_PROMISC | FIF_PROBE_REQ)

static void ac_op_configure_filter(struct ieee80211_hw *hw,
				   unsigned int changed_flags,
				   unsigned int *total_flags, u64 multicast)
{
	struct brcms_ac *ac = hw->priv;

	*total_flags &= AC_FIF_SUPPORTED;
	mutex_lock(&ac->mtx);
	ac->fif = *total_flags;
	if (ac->hw_up)
		ac_apply_mode(ac);
	mutex_unlock(&ac->mtx);
}

/* §3.9: host flags of word 2 and beacon promiscuity during a scan */
static void ac_scan(struct brcms_ac *ac, bool on)
{
	mutex_lock(&ac->mtx);
	ac->scanning = on;
	if (on)
		ac->host_flags[1] |= AC_MHF2_SCAN_TSF | AC_MHF2_SCAN_10;
	else
		ac->host_flags[1] &= ~(AC_MHF2_SCAN_TSF | AC_MHF2_SCAN_10);
	if (ac->hw_up) {
		brcms_ac_mac_suspend(ac);
		brcms_ac_write_shm(ac, AC_M_HOST_FLAGS2, ac->host_flags[1]);
		ac_apply_mode(ac);
		brcms_ac_mac_enable(ac);
	}
	mutex_unlock(&ac->mtx);
}

static void ac_op_sw_scan_start(struct ieee80211_hw *hw,
				struct ieee80211_vif *vif, const u8 *mac_addr)
{
	ac_scan(hw->priv, true);
}

static void ac_op_sw_scan_complete(struct ieee80211_hw *hw,
				   struct ieee80211_vif *vif)
{
	ac_scan(hw->priv, false);
}

static int ac_op_conf_tx(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			 unsigned int link_id, u16 queue,
			 const struct ieee80211_tx_queue_params *p)
{
	struct brcms_ac *ac = hw->priv;
	int fifo, i;
	u16 w[8];

	if (queue > 3)
		return -EINVAL;
	fifo = AC_Q2FIFO(queue);
	mutex_lock(&ac->mtx);
	ac->edcf[fifo].txop = p->txop;
	ac->edcf[fifo].cwmin = p->cw_min;
	ac->edcf[fifo].cwmax = p->cw_max;
	ac->edcf[fifo].aifs = p->aifs;
	if (ac->hw_up) {
		brcms_ac_mac_suspend(ac);
		brcms_ac_edcf_write(ac, fifo);
		brcms_ac_mac_enable(ac);
		for (i = 0; i < 8; i++)
			w[i] = brcms_ac_read_shm(ac, 0x240 + 0x20 * fifo + 2 * i);
		ac_info(ac, "J6-18-C11: FIFO %d: TXOP %u us, CW %u/%u (cur %u), AIFSN %u, backoff %u, %u, status %04x; maccontrol bit 0 %u\n",
			fifo, w[0], w[1], w[2], w[3], w[4], w[5], w[6], w[7],
			r32(ac, AC_D11_MACCONTROL) & AC_MCTL_EN_MAC);
	}
	mutex_unlock(&ac->mtx);
	return 0;
}

static void ac_op_flush(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			u32 queues, bool drop)
{
	struct brcms_ac *ac = hw->priv;
	int t;

	/* J9 pass 17: an open A-MSDU of the driver goes first (or is freed) */
	brcms_ac_adrv_drain(ac, NULL, !drop && ac->hw_up);
	for (t = 0; t < 40 && ac->hw_up && !brcms_ac_tx_idle(ac); t++)
		msleep(5);
}

/*
 * Keys (clean-room spec 24): CCMP-128 into the table of the core, anything else
 * refused so that mac80211 encrypts it. A removal whose frames did not all
 * get their status in time ends with a warm restart: the rings are
 * flushed and the init wipes the slot (§3.7 B c, "vider les files").
 */
static int ac_op_set_key(struct ieee80211_hw *hw, enum set_key_cmd cmd,
			 struct ieee80211_vif *vif, struct ieee80211_sta *sta,
			 struct ieee80211_key_conf *key)
{
	struct brcms_ac *ac = hw->priv;
	int ret = 0;

	/* J9 pass 17: no open A-MSDU of the driver keeps a key being removed */
	if (cmd != SET_KEY)
		brcms_ac_adrv_drain(ac, sta, false);
	mutex_lock(&ac->mtx);
	if (cmd == SET_KEY) {
		ret = brcms_ac_key_set(ac, vif, sta, key);
	} else if (brcms_ac_key_del(ac, key) == -ETIMEDOUT && ac->hw_up) {
		/* BSS started again by the warm restart itself */
		ac_reinit(ac, "key removal: frames of the slot still posted");
	}
	mutex_unlock(&ac->mtx);
	return ret;
}

static u64 ac_op_get_tsf(struct ieee80211_hw *hw, struct ieee80211_vif *vif)
{
	struct brcms_ac *ac = hw->priv;
	u32 lo = 0, hi = 0;

	/* J7 correction: under the mutex, so never across a stop */
	mutex_lock(&ac->mtx);
	if (ac->hw_up && brcms_ac_core_live(ac)) {
		lo = r32(ac, AC_D11_TSF_TIMERLOW);	/* §3.8.7: low, then high */
		hi = r32(ac, AC_D11_TSF_TIMERHIGH);
	}
	mutex_unlock(&ac->mtx);
	return (u64)hi << 32 | lo;
}

static void ac_op_set_tsf(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  u64 tsf)
{
	struct brcms_ac *ac = hw->priv;
	u16 bi;
	u64 next;

	mutex_lock(&ac->mtx);
	if (ac->hw_up) {
		bi = ac->beacon_int ? ac->beacon_int : 1024;
		next = (div_u64(tsf, bi * 1024) + 1) * bi * 1024;
		brcms_ac_mctrl(ac, AC_MCTL_TBTTHOLD, AC_MCTL_TBTTHOLD);
		w32(ac, AC_D11_TSF_TIMERLOW, lower_32_bits(tsf));
		w32(ac, AC_D11_TSF_TIMERHIGH, upper_32_bits(tsf));
		w32(ac, AC_D11_TSF_CFPREP, (u32)bi << 16);
		w32(ac, AC_D11_TSF_CFPSTART, lower_32_bits(next));
		brcms_ac_mctrl(ac, AC_MCTL_TBTTHOLD, 0);
	}
	mutex_unlock(&ac->mtx);
}

/* TIM changed: the beacon is rebuilt (clean-room spec 19 §3.3), out of atomic context */
static int ac_op_set_tim(struct ieee80211_hw *hw, struct ieee80211_sta *sta,
			 bool set)
{
	struct brcms_ac *ac = hw->priv;

	if (ac->ap.up)
		schedule_work(&ac->ap.bcn_work);
	return 0;
}

/*
 * Stations in power save, for MHF2_TXBCMC_NOW (clean-room spec 19 §3.8). Not called by
 * mac80211 with ac_rx_fast (AP_LINK_PS): ac_rxf.c keeps the count then.
 */
static void ac_op_sta_notify(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			     enum sta_notify_cmd cmd, struct ieee80211_sta *sta)
{
	struct brcms_ac *ac = hw->priv;
	struct brcms_ac_sta *s = (void *)sta->drv_priv;

	if (cmd == STA_NOTIFY_SLEEP && !s->asleep) {
		s->asleep = true;
		atomic_inc(&ac->ap.sleepers);
	} else if (cmd == STA_NOTIFY_AWAKE && s->asleep) {
		s->asleep = false;
		atomic_dec(&ac->ap.sleepers);
	}
	schedule_work(&ac->ap.hf_work);
}

static int ac_op_sta_state(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			   struct ieee80211_sta *sta,
			   enum ieee80211_sta_state old_state,
			   enum ieee80211_sta_state new_state)
{
	struct brcms_ac *ac = hw->priv;
	struct brcms_ac_sta *s = (void *)sta->drv_priv;

	/* J9 pass 17: a peer on its way out keeps no open A-MSDU */
	if (new_state < old_state)
		brcms_ac_adrv_drain(ac, sta, false);
	/* J9 pass 24: the stations whose data frames ac_rx_perstat counts */
	if (old_state < IEEE80211_STA_ASSOC && new_state >= IEEE80211_STA_ASSOC)
		brcms_ac_rxst_sta(ac, sta->addr, true);
	else if (old_state >= IEEE80211_STA_ASSOC &&
		 new_state < IEEE80211_STA_ASSOC)
		brcms_ac_rxst_sta(ac, sta->addr, false);
	if (new_state == IEEE80211_STA_NOTEXIST && s->asleep) {
		s->asleep = false;
		atomic_dec(&ac->ap.sleepers);
		schedule_work(&ac->ap.hf_work);
	}
	/* J9 pass 4 (clean-room spec 37 §3.5): beamforming link set and removed */
	brcms_ac_bf_sta(ac, vif, sta, old_state, new_state);
	return 0;
}

/*
 * J9 pass 28: the station leaves the hash of mac80211, which waits for the
 * readers before freeing it: the key slots forget it (ac_rx_sta,
 * ac_rx_fast), its receive windows close.
 */
static void ac_op_sta_pre_rcu_remove(struct ieee80211_hw *hw,
				     struct ieee80211_vif *vif,
				     struct ieee80211_sta *sta)
{
	brcms_ac_rxf_sta_gone(hw->priv, sta);
}

static const struct ieee80211_ops ac_ops = {
	.set_tim = ac_op_set_tim,
	.sta_notify = ac_op_sta_notify,
	.sta_state = ac_op_sta_state,
	.sta_pre_rcu_remove = ac_op_sta_pre_rcu_remove,	/* J9 pass 28 */
	.ampdu_action = brcms_ac_ampdu_action,
	.can_aggregate_in_amsdu = brcms_ac_can_amsdu,	/* J9 pass 7 */
	.add_chanctx = ieee80211_emulate_add_chanctx,
	.remove_chanctx = ieee80211_emulate_remove_chanctx,
	.change_chanctx = ieee80211_emulate_change_chanctx,
	.switch_vif_chanctx = ieee80211_emulate_switch_vif_chanctx,
	.tx = ac_op_tx,
	.wake_tx_queue = brcms_ac_wake_tx_queue,	/* J9 pass 16 */
	.start = ac_op_start,
	.stop = ac_op_stop,
	.add_interface = ac_op_add_interface,
	.remove_interface = ac_op_remove_interface,
	.config = ac_op_config,
	.bss_info_changed = ac_op_bss_info_changed,
	.configure_filter = ac_op_configure_filter,
	.sw_scan_start = ac_op_sw_scan_start,
	.sw_scan_complete = ac_op_sw_scan_complete,
	.conf_tx = ac_op_conf_tx,
	.flush = ac_op_flush,
	.set_key = ac_op_set_key,
	.get_tsf = ac_op_get_tsf,
	.set_tsf = ac_op_set_tsf,
};

/* ---------------------------------------------------------------------- */
/* Allocation and registration                                             */
/* ---------------------------------------------------------------------- */

int brcms_ac_hw_alloc(struct bcma_device *core, struct brcms_ac **pac)
{
	struct ieee80211_hw *hw;
	struct brcms_ac *ac;

	hw = ieee80211_alloc_hw(sizeof(*ac), &ac_ops);
	if (!hw)
		return -ENOMEM;
	SET_IEEE80211_DEV(hw, &core->dev);
	ac = hw->priv;
	memset(ac, 0, sizeof(*ac));
	ac->hw = hw;
	ac->core = core;
	ac->bus = core->bus;
	mutex_init(&ac->mtx);
	spin_lock_init(&ac->txlock);
	spin_lock_init(&ac->objlock);
	spin_lock_init(&ac->txprobe.lock);	/* J9 pass 11, part A */
	spin_lock_init(&ac->intlock);
	INIT_DELAYED_WORK(&ac->watchdog, ac_watchdog);
	INIT_WORK(&ac->reset_work, ac_reset_work);
	INIT_WORK(&ac->ap.bcn_work, ac_bcn_work);
	INIT_WORK(&ac->ap.hf_work, ac_hf_work);
	INIT_WORK(&ac->txc_work, brcms_ac_txc_work);
	INIT_DELAYED_WORK(&ac->lp.poll, brcms_ac_loop_poll_work);
	spin_lock_init(&ac->noise.lock);
	atomic_set(&ac->ap.sleepers, 0);
	__skb_queue_head_init(&ac->txs_done);	/* J9 pass 7 */
	*pac = ac;
	return 0;
}

void brcms_ac_hw_free(struct brcms_ac *ac)
{
	ieee80211_free_hw(ac->hw);
}

int brcms_ac_hw_register(struct brcms_ac *ac)
{
	struct ieee80211_hw *hw = ac->hw;
	u8 addr[ETH_ALEN];
	int ret;

	ac_band_init(ac);
	ieee80211_hw_set(hw, SIGNAL_DBM);
	ieee80211_hw_set(hw, REPORTS_TX_ACK_STATUS);
	ieee80211_hw_set(hw, MFP_CAPABLE);
	hw->extra_tx_headroom = AC_TX_HDR_ROOM;
	hw->queues = 4;
	/*
	 * Correction of 21/11/2026: one rate block per
	 * entry of control.rates[], up to ac_tx_rates (clean-room spec 17 §3.2: 1 to
	 * 4 blocks on this core); 1 gives back the single rate of before.
	 */
	hw->max_rates = brcms_ac_tx_rates();
	hw->max_rate_tries = 7;
	hw->rate_control_algorithm = "minstrel_ht";
	/*
	 * Pass 2 of J6: access point too (clean-room spec 19). Neither
	 * HOST_BROADCAST_PS_BUFFERING nor AP_LINK_PS nor the probe response
	 * offload: hostapd answers the probes (§3.7, §3.8, §3.9 way A).
	 */
	hw->wiphy->interface_modes = BIT(NL80211_IFTYPE_STATION) |
				     BIT(NL80211_IFTYPE_AP);
	hw->sta_data_size = sizeof(struct brcms_ac_sta);
	brcms_ac_ampdu_register(ac);	/* clean-room spec 20 §3.11, E2 */
	brcms_ac_amsdu_register(ac);	/* J9 pass 6: clean-room spec 38 §3.12 point 6 */
	brcms_ac_txp_register(ac);	/* J9 pass 7: ac_tx_batch, ac_amsdu_tx */
	brcms_ac_txfl_register(ac);	/* J9 pass 27: ac_tx_fraglist */
	brcms_ac_push_register(ac);	/* J9 pass 16: ac_tx_push, ac_tx_depth */
	brcms_ac_adrv_register(ac);	/* J9 pass 17: ac_amsdu_drv */

	ether_addr_copy(addr, ac->cal.macaddr);
	if (!is_valid_ether_addr(addr)) {
		eth_random_addr(addr);
		ac_warn(ac, "no MAC address in the calibration: %pM drawn\n",
			addr);
	}
	SET_IEEE80211_PERM_ADDR(hw, addr);

	ac->intmask_def = ac_intmask_apple ? AC_INTMASK_APPLE :
			  AC_INTMASK_HANDLED;
	ac->cur_chan = ac->band_2g ? 1 : 36;
	ac->cur_cs = ac_cs(ac, ac->cur_chan);
	ac->basic_rates = ac_basic_default(ac);
	ac->srl = AC_RETRY_SHORT_DEF;
	ac->lrl = AC_RETRY_LONG_DEF;
	brcms_ac_edcf_defaults(ac);

	/*
	 * J9 pass 5: NAPI on a dummy device (as mt76), before the hw is
	 * registered; disabled until the start.
	 */
	if (ac_rx_napi) {
		ac->napi_dev = alloc_netdev_dummy(0);
		if (!ac->napi_dev) {
			ac_warn(ac, "J9-P5: no dummy device for NAPI: frames handed over by the IRQ thread\n");
		} else {
			strscpy(ac->napi_dev->name, wiphy_name(hw->wiphy),
				sizeof(ac->napi_dev->name));
			if (ac_rx_napi >= 2)
				netif_threaded_enable(ac->napi_dev);
			netif_napi_add(ac->napi_dev, &ac->napi, ac_napi_poll);
			ac->rx_napi = true;
		}
	}

	/*
	 * J9 pass 28: ac_rx_fast (needs the NAPI) declares
	 * SUPPORTS_REORDERING_BUFFER and AP_LINK_PS; ac_rx_sta
	 */
	brcms_ac_rxf_register(ac);

	ret = ieee80211_register_hw(hw);
	if (ret) {
		ac_err(ac, "ieee80211_register_hw: %d\n", ret);
		brcms_ac_rxf_unregister(ac);
		ac_napi_free(ac);
		return ret;
	}
	ac->registered = true;
	if (ac->rx_napi)
		ac_info(ac, "J9-P5: frames drained by a NAPI poll%s, handed over by ieee80211_rx_napi (GRO)\n",
			ac_rx_napi >= 2 ? " in its own thread" : "");
	brcms_ac_temp_debugfs(ac);	/* clean-room spec 28 §3.5: temperature published */
	if (ac_radar_listen_on(ac))
		ac_info(ac, "J9-LS: %u listen-only channels announced (52 to 64, 100 to 140: NO_IR and RADAR, 40 MHz %s, 80 MHz %s; %u interface combinations, so no radar detection width); monitor alone there, every emission refused by the driver, silence proven every second (ac_radar_listen=1, J9 pass 8)\n",
			ac->band.n_channels - 4,
			ac_ht40(ac) ? "pairs 54 to 134" : "closed",
			ac_vht80(ac) ? "blocks 58, 106, 122" : "closed",
			hw->wiphy->n_iface_combinations);
	ac_info(ac, "J6: registered with mac80211 as %s: %s band, %u channels, HT20 %s, HT40 %s, monitor, station and access point; CCMP-128 by the core %s\n",
		wiphy_name(hw->wiphy), ac->band_2g ? "2.4 GHz" : "5 GHz",
		ac->band.n_channels, ac_ht ? "on (MCS 0-23)" : "off",
		ac_ht40(ac) ? "on (centres 38 and 46)" :
		ac->band_2g ? "off (2.4 GHz)" :
		brcms_ac_max_bw() < AC_BW_40 ? "off (ac_max_bw=20)" :
		"off (40 MHz tables missing)",
		brcms_ac_hwcrypt() ? "on (slots 0-3 group, 4-53 pairwise)" :
				     "OFF (ac_hwcrypt=0, mac80211 encrypts)");
	/* V1 of clean-room spec 26: what goes into the elements */
	ac_info(ac, "J7-26-V1: VHT80 %s; HT capabilities %04x; VHT %s: capabilities %08x, MCS maps RX %04x TX %04x; LDPC %s\n",
		ac_vht80(ac) ? "on (centre 42, J7 pass 2)" :
		ac->band_2g ? "off (2.4 GHz)" :
		!ac_vht ? "off (ac_vht=0)" :
		brcms_ac_max_bw() < AC_BW_80 ? "off (ac_max_bw below 80)" :
		"off (80 MHz tables missing)",
		ac->band.ht_cap.cap, ac->band.vht_cap.vht_supported ? "on" : "off",
		ac->band.vht_cap.cap,
		le16_to_cpu(ac->band.vht_cap.vht_mcs.rx_mcs_map),
		le16_to_cpu(ac->band.vht_cap.vht_mcs.tx_mcs_map),
		ac->ldpc ? "on (ac_ldpc=1)" : "off (BCC)");
	/* J9 pass 19, part C */
	if (ac_vht_mpdu)
		ac_info(ac, "J9-P19-C: longest MPDU announced for reception: VHT %s, HT A-MSDU %s (ac_vht_mpdu %u, ac_amsdu_rx %u%s); receive buffers of %u bytes, larger frames dropped as before\n",
			!ac->band.vht_cap.vht_supported ? "not announced" :
			ac_rx_mpdu_code() == 2 ? "11454" :
			ac_rx_mpdu_code() == 1 ? "7991" : "3895",
			ac_rx_mpdu_code() ? "7935" : "3839", ac_vht_mpdu,
			brcms_ac_amsdu_rx_param(),
			ac_rx_mpdu_code() ? "" :
			": A-MSDUs dropped, nothing larger announced",
			AC_RX_BUFSZ);
	return 0;
}

void brcms_ac_hw_unregister(struct brcms_ac *ac)
{
	if (!ac->registered)
		return;
	brcms_ac_temp_debugfs_remove(ac);
	ieee80211_unregister_hw(ac->hw);	/* stops the radio first */
	brcms_ac_push_stop(ac);			/* J9 pass 16: no round left */
	ac->registered = false;
	ac_napi_free(ac);
	brcms_ac_rxf_unregister(ac);		/* J9 pass 28 */
}
