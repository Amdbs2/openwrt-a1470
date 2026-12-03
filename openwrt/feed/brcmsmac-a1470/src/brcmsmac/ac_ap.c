// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: access point with one BSS, MAC side.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 19: beacon templates and their
 *    parameters (§3.2 to §3.4), probe response of the microcode and its
 *    cut (§3.7), prerequisites of MCTL_AP (§3.0), counters (§4.4),
 *    assertions D1 to D16 (§6);
 *  - project decisions for the access point:
 *    beacon written into both template slots, only slot 0 validated; probe
 *    template replaced (or emptied) and cut by both means; nothing set in
 *    MCTL_AP when a read-back differs; power save by way A.
 *
 * The sequence of the BSS start (§3.1) and the mode bits are in
 * ac_mac80211.c; this file holds what is written into the template RAM and
 * the shared memory. Log lines tagged "J6-19-Dk" refer to assertion Dk.
 */

#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define r16(ac, a)		bcma_read16((ac)->core, a)
#define r32(ac, a)		bcma_read32((ac)->core, a)
#define w32(ac, a, v)		bcma_write32((ac)->core, a, v)

#define shm_r(ac, a)		brcms_ac_read_shm(ac, a)
#define shm_w(ac, a, v)		brcms_ac_write_shm(ac, a, v)

/* Shared memory (clean-room spec 19 §1.5) */
#define AC_M_DOT11_DTIMPERIOD	0x012
#define AC_M_BCN0_FRM_BYTESZ	0x018
#define AC_M_BCN1_FRM_BYTESZ	0x01a
#define AC_M_BCN_TXTSF_OFFSET	0x01c
#define AC_M_TIMBPOS_INBEACON	0x01e
#define AC_M_SSIDLEN		0x048
#define AC_M_PRB_RESP_FRM_LEN	0x04a
#define AC_M_PRS_MAXTIME	0x074
#define AC_M_BCN_PCTL0		0x0cc	/* three PHY words of the beacon */
#define AC_M_BCN_PCTL1		0x0ce
#define AC_M_BCN_PCTL2		0x0d0
#define AC_M_SSID		0x160
#define AC_SCR_DTIMCOUNT	8	/* S_DOT11_DTIMCOUNT */

#define AC_MCMD_BCN0VLD		0x00000001
#define AC_MCMD_BCN1VLD		0x00000002
#define AC_BCN_CHAIN_CLR	0x3fc0	/* §3.4 point 1, AC-PHY */
#define AC_PRS_ZERO_MIN		128	/* bytes cleared at 0x700, >= 72 (§3.7) */

/* Microcode counters (clean-room spec 19 §4.4, clean-room spec 15b §4.2), in the order of c0[] */
static const u16 ac_ap_cnt[12] = {
	0x0ea,	/* 0 txbcnfrm */
	0x0e0,	/* 1 txallfrm */
	0x136,	/* 2 bcntxcancl */
	0x0fe,	/* 3 txphyerr */
	0x0fc,	/* 4 txtplunfl */
	0x14a,	/* 5 txcgprssuc */
	0x148,	/* 6 txcgprsfail */
	0x14c,	/* 7 prs_timeout */
	0x144,	/* 8 rxcgprqfrm */
	0x142,	/* 9 pmqovfl */
	0x12e,	/* 10 rxbeaconmbss */
	0x146,	/* 11 rxcgprsqovfl */
};

/* Rates of the hardware set, 500 kb/s units: CCK (2.4 GHz only), OFDM */
static const u8 ac_ap_rates[12] = { 2, 4, 11, 22, 12, 18, 24, 36, 48, 72,
				    96, 108 };

/* ---------------------------------------------------------------------- */
/* Template RAM (§3.3 step 6)                                              */
/* ---------------------------------------------------------------------- */

static void ac_tpl_write(struct brcms_ac *ac, u16 base, const u8 *buf,
			 unsigned int len)
{
	unsigned int i;
	u8 w[4];

	w32(ac, AC_D11_TPLATEWRPTR, base);
	for (i = 0; i < len; i += 4) {
		memset(w, 0, sizeof(w));
		memcpy(w, buf + i, min(4u, len - i));
		w32(ac, AC_D11_TPLATEWRDATA, get_unaligned_le32(w));
	}
}

/*
 * D2: read-back of a template. The way is [INCONNU] (the spec asks to try
 * tplatewrdata after setting tplatewrptr again). Returns the words that
 * differ.
 */
static unsigned int ac_tpl_readback(struct brcms_ac *ac, u16 base,
				    const u8 *buf, unsigned int len,
				    u32 *first)
{
	unsigned int i, bad = 0;
	u8 w[4];
	u32 v;

	w32(ac, AC_D11_TPLATEWRPTR, base);
	for (i = 0; i < len; i += 4) {
		memset(w, 0, sizeof(w));
		memcpy(w, buf + i, min(4u, len - i));
		v = r32(ac, AC_D11_TPLATEWRDATA);
		if (!i)
			*first = v;
		bad += v != get_unaligned_le32(w);
	}
	return bad;
}

/* ---------------------------------------------------------------------- */
/* Beacon (§3.2, §3.4)                                                     */
/* ---------------------------------------------------------------------- */

/* Lowest basic rate of the BSS (§3.2), 500 kb/s units */
static u8 ac_bcn_rate(struct brcms_ac *ac, struct ieee80211_vif *vif)
{
	u32 br = vif->bss_conf.basic_rates;
	int i;

	for (i = 0; i < ac->band.n_bitrates; i++)
		if (br & BIT(i))
			return ac->band.bitrates[i].bitrate / 5;
	return ac->band_2g ? 2 : 12;
}

/* M_BCN_TXTSF_OFFSET (§3.4 point 4), µs */
static u16 ac_bcn_txtsf(u8 r500, int type)
{
	if (type == 0)		/* CCK, long preamble: 24 bytes */
		return 3 + 192 + (24 * 16) / r500;
	return 22 + 4 * DIV_ROUND_UP(208, 2 * r500);	/* OFDM */
}

/*
 * Word 0x0CE (clean-room spec 19 §3.10, clean-room spec 25 §2.7 point 6): bits 2:0 = rank of
 * the primary; bits 10:3 = power byte of the beacon rate, the per-frame
 * attenuation of J8 pass 3b (0 without ac_clm=1 or the table for the
 * channel; it can only lower the beacon, clean-room spec 16b §2.1).
 */
static u16 ac_bcn_pc1(struct brcms_ac *ac)
{
	return (AC_CS_SB(ac->chanspec) & 7) |
	       (u16)(brcms_ac_legacy_att(ac, ac->ap.r500) & 0x1f) << 3;
}

/*
 * J8 pass 3c, M2 of clean-room spec 32: 0x0CE as computed now (chains in service).
 * -1 no BSS, 2 template busy (rewritten at the next MI_BCNTPL), 1 ok, 0
 * differs.
 */
int brcms_ac_bcn_pc1_check(struct brcms_ac *ac)
{
	if (!ac->ap.up)
		return -1;
	if (ac->ap.bcn_wait)
		return 2;
	return shm_r(ac, AC_M_BCN_PCTL1) == ac_bcn_pc1(ac);
}

/* Parameters of the BSS read from mac80211, before any write */
int brcms_ac_ap_prepare(struct brcms_ac *ac)
{
	struct ieee80211_vif *vif = ac->vif;
	u8 plcp[6];
	int type;

	if (!vif)
		return -ENODEV;
	ac->ap.r500 = ac_bcn_rate(ac, vif);
	type = brcms_ac_legacy_phy(ac, ac->ap.r500, 100, plcp, &ac->ap.pc0,
				   &ac->ap.pc2);
	/*
	 * Clean-room spec 25 §2.7 point 6: a 20 MHz frame whatever the channel width;
	 * bits 2:0 of 0x0CE = rank of the primary; power byte: J8 pass 3b.
	 */
	ac->ap.pc1 = ac_bcn_pc1(ac);
	if (type < 0) {
		ac_err(ac, "J6-19: beacon rate %u kb/s unknown\n",
		       ac->ap.r500 * 500);
		return -EINVAL;
	}
	ac->ap.txtsf = ac_bcn_txtsf(ac->ap.r500, type);
	ac->ap.dtim = vif->bss_conf.dtim_period ? vif->bss_conf.dtim_period : 1;
	ac->ap.ssid_len = min_t(u8, vif->cfg.ssid_len, 32);
	memset(ac->ap.ssid, 0, sizeof(ac->ap.ssid));
	memcpy(ac->ap.ssid, vif->cfg.ssid, ac->ap.ssid_len);
	return 0;
}

/*
 * Beacon of mac80211 into ap.buf: 12-byte PLCP zone, then the frame
 * without FCS (§3.2, §4.1). Sets bcn_len and timpos.
 */
static int ac_bcn_build(struct brcms_ac *ac)
{
	u8 *b = ac->ap.buf, plcp[6], *f, *tim;
	u16 tim_off = 0, tim_len = 0, pc0, pc2;
	struct sk_buff *skb;
	unsigned int flen;
	int type;

	skb = ieee80211_beacon_get_tim(ac->hw, ac->vif, &tim_off, &tim_len, 0);
	if (!skb)
		return -ENOENT;
	flen = skb->len;
	if (AC_BCN_PLCP_LEN + flen > AC_TPL_MAX || flen < 36 ||
	    tim_off + 5 > flen || skb->data[tim_off] != WLAN_EID_TIM) {
		if (!ac->ap.bcn_err_logged)
			ac_err(ac, "J6-19: beacon of %u bytes refused (max %u), TIM at %u (element %u)\n",
			       flen, AC_TPL_MAX - AC_BCN_PLCP_LEN, tim_off,
			       tim_off < flen ? skb->data[tim_off] : 0);
		ac->ap.bcn_err_logged = true;
		dev_kfree_skb_any(skb);
		return -E2BIG;
	}
	memset(b, 0, AC_BCN_PLCP_LEN);
	f = b + AC_BCN_PLCP_LEN;
	memcpy(f, skb->data, flen);
	dev_kfree_skb_any(skb);

	put_unaligned_le16(0, f + 2);		/* duration 0 */
	put_unaligned_le16(0, f + 22);		/* sequence control 0 (§3.2) */
	memset(f + 24, 0, 8);			/* timestamp 0 */
	/* TIM as Apple writes it: count = period - 1, bit 0 of the control 0 */
	tim = f + tim_off;
	tim[2] = ac->ap.dtim - 1;
	tim[3] = ac->ap.dtim;
	tim[4] &= ~0x01;
	/* clean-room spec 28b §3.4 step 6: VHT TX set of the streams in service */
	brcms_ac_vht_ie_bound(ac, f + 36, flen - 36);

	type = brcms_ac_legacy_phy(ac, ac->ap.r500, flen + 4, plcp, &pc0, &pc2);
	if (type < 0)
		return type;
	/* PLCP at byte 6 for CCK, 3 for OFDM, 6 bytes (§4.1) */
	memcpy(b + (type == 0 ? 6 : 3), plcp, 6);
	ac->ap.bcn_len = AC_BCN_PLCP_LEN + flen;
	ac->ap.timpos = AC_BCN_PLCP_LEN + tim_off;
	return 0;
}

/* §3.4: parameters of the beacon; full = at the start of the BSS */
static void ac_bcn_params(struct brcms_ac *ac, bool full)
{
	u16 v;

	ac->ap.pc1 = ac_bcn_pc1(ac);		/* clean-room spec 25 §2.7 point 6, 3b */
	if (full) {				/* points 3 and 4 */
		shm_w(ac, AC_M_BCN_PCTL0, ac->ap.pc0);
		/* power byte (J8 pass 3b, else 0); bits 2:0 = rank of primary */
		shm_w(ac, AC_M_BCN_PCTL1, ac->ap.pc1);
		shm_w(ac, AC_M_BCN_PCTL2, ac->ap.pc2);
		shm_w(ac, AC_M_BCN_TXTSF_OFFSET, ac->ap.txtsf);
	} else {				/* point 1 */
		v = shm_r(ac, AC_M_BCN_PCTL0) & ~AC_BCN_CHAIN_CLR;
		shm_w(ac, AC_M_BCN_PCTL0,
		      v | (brcms_ac_chains1(ac) & 0xf) << 6);
		/* rewritten with each template (clean-room spec 25 §2.7 point 6) */
		shm_w(ac, AC_M_BCN_PCTL1, ac->ap.pc1);
	}
	shm_w(ac, AC_M_TIMBPOS_INBEACON, ac->ap.timpos);	/* point 2 */
}

/* Beacon rate changed in a running BSS: §3.4 points 3 and 4 again */
void brcms_ac_ap_rate_words(struct brcms_ac *ac)
{
	ac_bcn_params(ac, true);
}

static void ac_bcn_slot(struct brcms_ac *ac, int slot)
{
	ac_tpl_write(ac, slot ? AC_TPL_BCN1 : AC_TPL_BCN0, ac->ap.buf,
		     ac->ap.bcn_len);
	shm_w(ac, slot ? AC_M_BCN1_FRM_BYTESZ : AC_M_BCN0_FRM_BYTESZ,
	      ac->ap.bcn_len);
}

/*
 * Update of the beacon in a running BSS (§3.3), MAC not suspended, mutex
 * held. MI_BCNTPL is armed only while both slots are taken.
 */
void brcms_ac_bcn_update(struct brcms_ac *ac)
{
	u32 mc;
	int slot;

	if (!ac->hw_up || !ac->ap.up)
		return;
	ac->ap.bcn_wait = false;					/* 1 */
	brcms_ac_intmask_apply(ac);
	mc = r32(ac, AC_D11_MACCOMMAND);				/* 2 */
	if ((mc & 3) == 3) {
		w32(ac, AC_D11_MACINTSTATUS, AC_MI_BCNTPL);
		mc = r32(ac, AC_D11_MACCOMMAND);
	}
	if ((mc & 3) == 3) {						/* 3 */
		ac->ap.busy++;
		ac->ap.bcn_wait = true;
		brcms_ac_intmask_apply(ac);
		return;
	}
	if (ac_bcn_build(ac))						/* 4 */
		return;
	ac_bcn_params(ac, false);
	slot = !(mc & AC_MCMD_BCN0VLD) ? 0 : 1;				/* 5 */
	ac_bcn_slot(ac, slot);						/* 6, 7 */
	mc = r32(ac, AC_D11_MACCOMMAND);				/* 8 */
	w32(ac, AC_D11_MACCOMMAND,
	    mc | (slot ? AC_MCMD_BCN1VLD : AC_MCMD_BCN0VLD));
	ac->ap.upd++;
}

/* ---------------------------------------------------------------------- */
/* Probe response of the microcode (§3.7)                                  */
/* ---------------------------------------------------------------------- */

/* Duration of an n-byte frame, long preamble (as brcms_c_calc_frame_time) */
static u16 ac_frame_us(struct brcms_ac *ac, u8 r500, unsigned int n)
{
	if (r500 == 2 || r500 == 4 || r500 == 11 || r500 == 22)
		return 192 + DIV_ROUND_UP(16 * n, r500);
	return 20 + 4 * DIV_ROUND_UP(22 + 8 * n, 2 * r500) +
	       (ac->band_2g ? 6 : 0);
}

/*
 * Default rule of the free driver, MAC suspended, before MCTL_AP: our
 * probe response (from ieee80211_proberesp_get) or an emptied template,
 * and both cuts (host flag word 2 bit 0, M_PRS_MAXTIME = 1).
 */
void brcms_ac_prs_write(struct brcms_ac *ac)
{
	unsigned int len = 0, wlen, i;
	struct sk_buff *skb;
	u8 *b = ac->ap.buf, plcp[6];
	u16 pc0, pc2, a, sifs = ac->band_2g ? 10 : 16;

	skb = ac->vif ? ieee80211_proberesp_get(ac->hw, ac->vif) : NULL;
	memset(b, 0, AC_TPL_MAX);
	if (skb && skb->len >= 24 && skb->len <= AC_TPL_MAX) {
		len = skb->len;
		memcpy(b, skb->data, len);
		put_unaligned_le16(IEEE80211_FTYPE_MGMT |
				   IEEE80211_STYPE_PROBE_RESP, b);	/* 1 */
		eth_zero_addr(b + 4);
		put_unaligned_le16(0, b + 22);
		/* clean-room spec 28b §3.4 step 6: VHT TX set of the streams in service */
		if (len > 36)
			brcms_ac_vht_ie_bound(ac, b + 36, len - 36);
	}
	if (skb)
		dev_kfree_skb_any(skb);
	ac->ap.prs_len = len;
	if (!len) {			/* moyen c: emptied template */
		ac->ap.ssid_len = 0;
		memset(ac->ap.ssid, 0, sizeof(ac->ap.ssid));
	}

	wlen = max_t(unsigned int, len, AC_PRS_ZERO_MIN);
	ac_tpl_write(ac, AC_TPL_PRS, b, wlen);				/* 3 */
	shm_w(ac, AC_M_PRB_RESP_FRM_LEN, len);				/* 4 */
	for (i = 0; i < 32; i += 2)					/* 5 */
		shm_w(ac, AC_M_SSID + i, get_unaligned_le16(ac->ap.ssid + i));
	shm_w(ac, AC_M_SSIDLEN, ac->ap.ssid_len);
	for (i = 0; i < ARRAY_SIZE(ac_ap_rates); i++) {			/* 6 */
		if (!ac->band_2g && i < 4)
			continue;
		a = brcms_ac_rate_entry(ac, ac_ap_rates[i]);
		if (!a || a >= 0x2000)
			continue;
		if (brcms_ac_legacy_phy(ac, ac_ap_rates[i], len + 4, plcp,
					&pc0, &pc2) < 0)
			continue;
		shm_w(ac, a + 0x08, get_unaligned_le16(plcp));
		shm_w(ac, a + 0x0a, get_unaligned_le16(plcp + 2));
		shm_w(ac, a + 0x0c, ac_frame_us(ac, ac_ap_rates[i], len + 4) +
		      sifs);
	}
	/* cuts a and b, both */
	ac->host_flags[1] |= AC_MHF2_PRB_CUT;
	shm_w(ac, AC_M_HOST_FLAGS2, ac->host_flags[1]);
	shm_w(ac, AC_M_PRS_MAXTIME, 1);
	ac_info(ac, "J6-19: probe response template %s (%u bytes, SSID of %u bytes), cut by host flag word 2 bit 0 and M_PRS_MAXTIME 1\n",
		len ? "from mac80211" : "EMPTIED (none from mac80211)", len,
		ac->ap.ssid_len);
}

/* ---------------------------------------------------------------------- */
/* Start of the BSS: §3.1 steps 7 to 10, MAC suspended                     */
/* ---------------------------------------------------------------------- */

int brcms_ac_ap_write_all(struct brcms_ac *ac)
{
	u32 first = 0, mc;
	unsigned int bad;
	int ret;

	brcms_ac_write_scr(ac, AC_SCR_DTIMCOUNT, 0);			/* 7 */
	shm_w(ac, AC_M_DOT11_DTIMPERIOD, ac->ap.dtim);			/* 8 */
	ret = ac_bcn_build(ac);						/* 9 */
	if (ret)
		return ret;
	ac_bcn_params(ac, true);
	ac_bcn_slot(ac, 0);
	ac_bcn_slot(ac, 1);	/* §3.0: both slots, only slot 0 validated */
	mc = r32(ac, AC_D11_MACCOMMAND);
	w32(ac, AC_D11_MACCOMMAND, mc | AC_MCMD_BCN0VLD);
	ac_info(ac, "J6-19-D4: maccommand %08x after validating slot 0 (before %08x)\n",
		r32(ac, AC_D11_MACCOMMAND), mc);

	bad = ac_tpl_readback(ac, AC_TPL_BCN0, ac->ap.buf, ac->ap.bcn_len,
			      &first);
	ac_info(ac, "J6-19-D2: read-back of template 0 through tplatewrdata: %u of %u words differ (first word %08x, written %08x)%s\n",
		bad, DIV_ROUND_UP(ac->ap.bcn_len, 4), first,
		get_unaligned_le32(ac->ap.buf),
		bad ? ": read-back not possible this way, see txtplunfl" : "");
	ac_info(ac, "J6-19-D3: M_BCN0_FRM_BYTESZ %u, M_BCN1_FRM_BYTESZ %u (12 + frame of %u = %u); M_TIMBPOS_INBEACON %u, byte there %u (expected 5); beacon %u kb/s, DTIM period %u\n",
		shm_r(ac, AC_M_BCN0_FRM_BYTESZ), shm_r(ac, AC_M_BCN1_FRM_BYTESZ),
		ac->ap.bcn_len - AC_BCN_PLCP_LEN, ac->ap.bcn_len,
		shm_r(ac, AC_M_TIMBPOS_INBEACON), ac->ap.buf[ac->ap.timpos],
		ac->ap.r500 * 500, ac->ap.dtim);

	brcms_ac_prs_write(ac);
	return 0;
}

/* ---------------------------------------------------------------------- */
/* Assertions                                                              */
/* ---------------------------------------------------------------------- */

/* D1: right after the initvals, before any write of this lot */
void brcms_ac_ap_log_d1(struct brcms_ac *ac)
{
	ac_info(ac, "J6-19-D1: after the initvals: maccommand %08x; BCN0/1 bytes %u %u, TXTSF %u, TIMBPOS %u, SSIDLEN %u, PRB_RESP_FRM_LEN %u, PRS_MAXTIME %u, PRETBTT %u; 0x0cc %04x 0x0ce %04x 0x0d0 %04x; 0x612 %u, scratch 8 %08x; cfprep %08x cfpstart %08x\n",
		r32(ac, AC_D11_MACCOMMAND), shm_r(ac, AC_M_BCN0_FRM_BYTESZ),
		shm_r(ac, AC_M_BCN1_FRM_BYTESZ), shm_r(ac, AC_M_BCN_TXTSF_OFFSET),
		shm_r(ac, AC_M_TIMBPOS_INBEACON), shm_r(ac, AC_M_SSIDLEN),
		shm_r(ac, AC_M_PRB_RESP_FRM_LEN), shm_r(ac, AC_M_PRS_MAXTIME),
		shm_r(ac, AC_M_PRETBTT), shm_r(ac, AC_M_BCN_PCTL0),
		shm_r(ac, AC_M_BCN_PCTL1), shm_r(ac, AC_M_BCN_PCTL2),
		r16(ac, AC_D11_TSF_CFPPRETBTT),
		brcms_ac_read_scr(ac, AC_SCR_DTIMCOUNT),
		r32(ac, AC_D11_TSF_CFPREP), r32(ac, AC_D11_TSF_CFPSTART));
}

/*
 * D15: read-back of everything the microcode may use, MAC suspended, just
 * before MCTL_AP. Also takes the starting points of D6 and D9.
 */
bool brcms_ac_ap_d15(struct brcms_ac *ac)
{
	u16 cm[6], ssid[16], prs_len, ssid_len, maxt, hf2;
	bool ok = true, pc, cmok, pwr, bcn, prs, ssid_ok = true;
	u32 mc, mctl;
	int i;

	pc = shm_r(ac, AC_M_BCN_PCTL0) == ac->ap.pc0 &&
	     shm_r(ac, AC_M_BCN_PCTL1) == ac->ap.pc1 &&
	     shm_r(ac, AC_M_BCN_PCTL2) == ac->ap.pc2;
	cmok = brcms_ac_chainmask_ok(ac, cm);
	pwr = brcms_ac_rate_pwr_ok(ac, NULL);
	mc = r32(ac, AC_D11_MACCOMMAND);
	bcn = (mc & 3) == AC_MCMD_BCN0VLD &&
	      shm_r(ac, AC_M_BCN0_FRM_BYTESZ) == ac->ap.bcn_len &&
	      shm_r(ac, AC_M_BCN1_FRM_BYTESZ) == ac->ap.bcn_len &&
	      shm_r(ac, AC_M_TIMBPOS_INBEACON) == ac->ap.timpos &&
	      shm_r(ac, AC_M_BCN_TXTSF_OFFSET) == ac->ap.txtsf &&
	      shm_r(ac, AC_M_DOT11_DTIMPERIOD) == ac->ap.dtim;
	maxt = shm_r(ac, AC_M_PRS_MAXTIME);
	hf2 = shm_r(ac, AC_M_HOST_FLAGS2);
	prs_len = shm_r(ac, AC_M_PRB_RESP_FRM_LEN);
	ssid_len = shm_r(ac, AC_M_SSIDLEN);
	for (i = 0; i < 16; i++) {
		ssid[i] = shm_r(ac, AC_M_SSID + 2 * i);
		ssid_ok &= ssid[i] == get_unaligned_le16(ac->ap.ssid + 2 * i);
	}
	prs = maxt == 1 && (hf2 & AC_MHF2_PRB_CUT) &&
	      prs_len == ac->ap.prs_len && ssid_len == ac->ap.ssid_len &&
	      ssid_ok;
	mctl = r32(ac, AC_D11_MACCONTROL);
	ok = pc && cmok && pwr && bcn && prs && !(mctl & AC_MCTL_AP);

	for (i = 0; i < ARRAY_SIZE(ac_ap_cnt); i++)
		ac->ap.c0[i] = shm_r(ac, ac_ap_cnt[i]);

	/* power byte of 0x0CE masked in the log (J8 pass 3b: not logged) */
	ac_info(ac, "J6-19-D15/J7-25-L15: 0x0cc %04x 0x0ce %04x 0x0d0 %04x (expected %04x %04x %04x; chanspec %04x; 0x0ce without bits 10:3, power byte %s): %s; 0x5d4..0x5de %04x %04x %04x %04x %04x %04x: %s; rate entries +0x0e: %s\n",
		shm_r(ac, AC_M_BCN_PCTL0), shm_r(ac, AC_M_BCN_PCTL1) & ~0x07f8,
		shm_r(ac, AC_M_BCN_PCTL2), ac->ap.pc0, ac->ap.pc1 & ~0x07f8,
		ac->ap.pc2, ac->chanspec,
		(ac->ap.pc1 & 0x07f8) ? "attenuated (J8 pass 3b)" : "0",
		pc ? "ok" : "DIFFER", cm[0], cm[1], cm[2], cm[3], cm[4], cm[5],
		cmok ? "ok" : "DIFFER",
		pwr ? "power field as written" : "POWER FIELD NOT AS WRITTEN");
	ac_info(ac, "J6-19-D15: maccommand %08x, BCN0/1 bytes %u %u (ours %u), TIMBPOS %u (%u), TXTSF %u (%u), DTIMPERIOD %u (%u): %s; PRS_MAXTIME %u, host flags 2 %04x, PRB_RESP_FRM_LEN %u (%u), SSIDLEN %u (%u), SSID %s: %s; maccontrol %08x (bit 18 %u)\n",
		mc, shm_r(ac, AC_M_BCN0_FRM_BYTESZ),
		shm_r(ac, AC_M_BCN1_FRM_BYTESZ), ac->ap.bcn_len,
		shm_r(ac, AC_M_TIMBPOS_INBEACON), ac->ap.timpos,
		shm_r(ac, AC_M_BCN_TXTSF_OFFSET), ac->ap.txtsf,
		shm_r(ac, AC_M_DOT11_DTIMPERIOD), ac->ap.dtim,
		bcn ? "ok" : "DIFFER", maxt, hf2, prs_len, ac->ap.prs_len,
		ssid_len, ac->ap.ssid_len, ssid_ok ? "ours" : "NOT OURS",
		prs ? "ok" : "DIFFER", mctl, !!(mctl & AC_MCTL_AP));
	ac_info(ac, "J6-19-D15: starting points: txbcnfrm %u, txallfrm %u, bcntxcancl %u, txcgprssuc %u, txcgprsfail %u, prs_timeout %u, rxcgprqfrm %u: %s\n",
		ac->ap.c0[0], ac->ap.c0[1], ac->ap.c0[2], ac->ap.c0[5],
		ac->ap.c0[6], ac->ap.c0[7], ac->ap.c0[8],
		ok ? "MCTL_AP may be set" : "A READ-BACK DIFFERS: MCTL_AP NOT SET");
	return ok;
}

/* D5, after the MAC enable of §3.1 step 14 */
void brcms_ac_ap_log_d5(struct brcms_ac *ac)
{
	u32 mctl = r32(ac, AC_D11_MACCONTROL), t1, t2;

	t1 = r32(ac, AC_D11_TSF_TIMERLOW);
	udelay(50);
	t2 = r32(ac, AC_D11_TSF_TIMERLOW);
	ac_info(ac, "J6-19-D5: maccontrol %08x (bits 30 27 18 17: %u %u %u %u; way A expects 1 0 1 1); cfprep %08x cfpstart %08x; 0x612 %u, M_PRETBTT %u; DTIMPERIOD %u; maccommand %08x; TSF %u then %u\n",
		mctl, !!(mctl & AC_MCTL_DISCARD_PMQ), !!(mctl & BIT(27)),
		!!(mctl & AC_MCTL_AP), !!(mctl & AC_MCTL_INFRA),
		r32(ac, AC_D11_TSF_CFPREP), r32(ac, AC_D11_TSF_CFPSTART),
		r16(ac, AC_D11_TSF_CFPPRETBTT), shm_r(ac, AC_M_PRETBTT),
		shm_r(ac, AC_M_DOT11_DTIMPERIOD), r32(ac, AC_D11_MACCOMMAND),
		t1, t2);
}

/* D4: the valid bit falls once the microcode takes the template */
void brcms_ac_ap_d4(struct brcms_ac *ac)
{
	unsigned int limit = 3 * (ac->beacon_int ? ac->beacon_int : 100);
	ktime_t t0 = ktime_get();
	u32 mc = 0;

	while (ktime_ms_delta(ktime_get(), t0) < limit) {
		mc = r32(ac, AC_D11_MACCOMMAND);
		if (!(mc & AC_MCMD_BCN0VLD))
			break;
		usleep_range(1000, 2000);
	}
	ac_info(ac, "J6-19-D4: maccommand %08x: valid bit of slot 0 %s after %lld ms (beacon period %u TU); txbcnfrm %u\n",
		mc, (mc & AC_MCMD_BCN0VLD) ? "STILL SET" : "fell",
		ktime_ms_delta(ktime_get(), t0), ac->beacon_int,
		shm_r(ac, AC_M_TXBCNFRM));
}

/* D6, D8, D9, D12, D16: counters against the starting points of D15 */
void brcms_ac_ap_counters(struct brcms_ac *ac, const char *when)
{
	u16 c[ARRAY_SIZE(ac_ap_cnt)], d[ARRAY_SIZE(ac_ap_cnt)];
	u32 mctl = r32(ac, AC_D11_MACCONTROL);
	int i;

	for (i = 0; i < ARRAY_SIZE(ac_ap_cnt); i++) {
		c[i] = shm_r(ac, ac_ap_cnt[i]);
		d[i] = c[i] - ac->ap.c0[i];
	}
	ac_info(ac, "J6-19-D6: %s, %u s after the start: txbcnfrm +%u, txallfrm +%u, bcntxcancl +%u, txphyerr +%u, txtplunfl +%u; TBTT interrupts %u (bit 25: %u); beacon updates %u (busy %u, MI_BCNTPL %u); maccommand %08x\n",
		when, ac->wd_ticks - ac->ap.t0, d[0], d[1], d[2], d[3], d[4],
		ac->ap.tbtt, ac->ap.bit25, ac->ap.upd, ac->ap.busy,
		ac->ap.bcntpl, r32(ac, AC_D11_MACCOMMAND));
	ac_info(ac, "J6-19-D9: txcgprssuc +%u, txcgprsfail +%u, prs_timeout +%u, rxcgprqfrm +%u (queue overflow +%u); probe requests up to the host %u; PRS_MAXTIME %u, host flags 2 %04x, PRB_RESP_FRM_LEN %u, SSIDLEN %u\n",
		d[5], d[6], d[7], d[8], d[11], ac->ap.prq_rx,
		shm_r(ac, AC_M_PRS_MAXTIME), shm_r(ac, AC_M_HOST_FLAGS2),
		shm_r(ac, AC_M_PRB_RESP_FRM_LEN), shm_r(ac, AC_M_SSIDLEN));
	ac_info(ac, "J6-19-D12: maccontrol %08x (bit 30 %u); MI_PMQ %u; suppress cause 1: %u; pmqovfl +%u; stations asleep %d; FIFO 4: %u posted, %u pending, TXBCMC_NOW set %u times\n",
		mctl, !!(mctl & AC_MCTL_DISCARD_PMQ), ac->st.pmq,
		ac->st.txs_supr[1], d[9], atomic_read(&ac->ap.sleepers),
		ac->ap.bcmc_tx, ac->txq[4].pending, ac->ap.bcmc_now);
}

/* §3.8: MHF2_TXBCMC_NOW while nobody sleeps and FIFO 4 holds frames */
void brcms_ac_ap_hf_update(struct brcms_ac *ac)
{
	bool want = ac->ap.up && !atomic_read(&ac->ap.sleepers) &&
		    ac->txq[4].pending;
	u16 hf = ac->host_flags[1];

	hf = want ? hf | AC_MHF2_TXBCMC_NOW : hf & ~AC_MHF2_TXBCMC_NOW;
	if (hf == ac->host_flags[1] || !ac->clk)
		return;
	ac->host_flags[1] = hf;
	shm_w(ac, AC_M_HOST_FLAGS2, hf);
	if (want)
		ac->ap.bcmc_now++;
}
