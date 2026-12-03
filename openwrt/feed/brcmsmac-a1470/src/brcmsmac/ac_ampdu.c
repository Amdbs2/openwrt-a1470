// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: A-MPDU aggregation in HT20 on the d11 core rev 42 with
 * the microcode 840.1.
 *
 * Specification of the a1470 project (clean room):
 * clean-room spec 20, and project decisions (nothing tried before E1, E3, E4; a subframe
 * not acknowledged is never posted again, it goes back to mac80211 as
 * failed; density 5 announced; bits 10 and 15 of the first MAC control
 * word at 0; the epoch bit written where the prefix is put).
 *
 * On this core the microcode aggregates (clean-room spec 20 §2): the host posts plain
 * frames, each with its 124-byte header, marked by bit 6 of the first MAC
 * control word, with four fields of the final block and an epoch bit in
 * the prefix (ac_xmit.c). A status covers n frames of the ring, with a
 * 64-bit acknowledgement bitmap in B2 and B3 (ac_xmit.c). Sessions are
 * opened and closed by mac80211 (ampdu_action here), which also sends the
 * block ack requests and reorders on reception.
 *
 * Log lines tagged "J6-20-Ek" refer to assertion Ek of clean-room spec 20.
 */

#include <linux/bitfield.h>
#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>
#include <net/mac80211.h>

#include "ac.h"
#include "ac_txpushx.h"		/* J9 pass 17: start of a session */

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define r32(ac, a)		bcma_read32((ac)->core, a)
#define w32(ac, a, v)		bcma_write32((ac)->core, a, v)

/* Shared memory and template RAM (clean-room spec 20 §1) */
#define AC_M_MIMO_MAXSYM	0x0ba
#define AC_M_WATCHDOG_8TU	0x03c
#define AC_MIMO_MAXSYM_MAX	0xffff
#define AC_WATCHDOG_8TU_MAX	10
#define AC_TPL_BA_ADDR		0x48	/* T_BA_TPL_BASE + 16 */

/* Session values (clean-room spec 20 §3.2, §4.1) */
#define AC_AMPDU_WIN		64
#define AC_AMPDU_DENS_MIN	5	/* floor of the density code, core 42 */
#define AC_AMPDU_MAXDUR		0x1520	/* 0x68 bits 15:4, 5408 us */
#define AC_PLCP3_AMPDU		0x08	/* MIMO_PLCP_AMPDU (clean-room spec 20 §3.10) */

static bool ac_ampdu = true;
module_param(ac_ampdu, bool, 0444);
MODULE_PARM_DESC(ac_ampdu,
		 "AC cores: A-MPDU aggregation (clean-room spec 20), both directions");

static bool ac_ampdu_hf = true;
module_param(ac_ampdu_hf, bool, 0444);
MODULE_PARM_DESC(ac_ampdu_hf,
		 "AC cores: host flag word 3 bit 6 with aggregation (clean-room spec 20 §3.1; 0 for question 2)");

static bool ac_ampdu_agg = true;
module_param(ac_ampdu_agg, bool, 0644);
MODULE_PARM_DESC(ac_ampdu_agg,
		 "AC cores: mark the frames of a session as aggregatable (bit 6); 0 = every frame alone (E3)");

static uint ac_ampdu_max;
module_param(ac_ampdu_max, uint, 0644);
MODULE_PARM_DESC(ac_ampdu_max,
		 "AC cores: subframes per aggregate in 0x66/0x67, 1 to 64; 0 = by the streams of the peer (E10)");

static int ac_ampdu_dens = -1;
module_param(ac_ampdu_dens, int, 0644);
MODULE_PARM_DESC(ac_ampdu_dens,
		 "AC cores: density code in 0x68, 0 to 7; -1 = the larger of the peer's and 5 (E11)");

/*
 * The driver of Apple asks for an RTS before every aggregatable frame
 * (clean-room spec 20 §3.3). Off by default: question 7 of the spec, and the RTS path
 * of clean-room spec 17 §3.5 is not tried yet; E12 sets it.
 */
static bool ac_ampdu_rts;
module_param(ac_ampdu_rts, bool, 0644);
MODULE_PARM_DESC(ac_ampdu_rts,
		 "AC cores: RTS before every aggregatable frame, as Apple (question 7, E12)");

/*
 * J9 pass 16, clean-room spec 20 §3.3: bit 10 of the first MAC control word ("burst")
 * on a data frame of an aggregation session whose main block is above
 * 2 Mb/s, unless the block has several streams to a peer in dynamic
 * spatial multiplexing power save (the two indicators that impose an RTS,
 * [DÉDUIT]). The driver of Apple sets it (burst in service on the A1470);
 * meaning [DÉDUIT]: the microcode may keep the channel for the next frame
 * or aggregate, within M_MBURST_TXOP (10 000, clean-room spec 15b §3.2). Bit 15 stays
 * 0 (no reduced spacing). Off by default: a change of the medium access,
 * to be decided after the trial.
 */
static bool ac_ampdu_burst;
module_param(ac_ampdu_burst, bool, 0644);
MODULE_PARM_DESC(ac_ampdu_burst,
		 "AC cores: bit 10 (burst) on the data frames of an aggregation session, as Apple (clean-room spec 20 §3.3; default 0)");

/*
 * J9 pass 18, part A: byte bound of the aggregates to a peer, by cutting
 * the subframes in 0x66/0x67 (the microcode gets no byte bound, clean-room spec 20
 * §3.2 and §8 question 8; the original driver computes the bound but does
 * not pass it on in this mode). 0: as before, cut only for an HT exponent
 * below 3; 1: a VHT peer by its VHT exponent (up to 1 MiB), any other by
 * its HT exponent. Lowers aggregates only, never raises them.
 */
static int ac_ampdu_bytes;
module_param(ac_ampdu_bytes, int, 0644);
MODULE_PARM_DESC(ac_ampdu_bytes,
		 "AC cores: byte bound of an aggregate, by cutting its subframes: 0 = only for an HT size exponent below 3 (default, as before); 1 = the VHT exponent of a VHT peer, else its HT exponent (J9 pass 18)");

static uint ac_ampdu_log = 40;
module_param(ac_ampdu_log, uint, 0644);
MODULE_PARM_DESC(ac_ampdu_log,
		 "AC cores: statuses of session frames logged with their eight raw words, per start");

/* ---------------------------------------------------------------------- */
/* Attach and init (clean-room spec 20 §3.1)                                          */
/* ---------------------------------------------------------------------- */

/* Step 1: bit of host flags word 3, set with the other host flags */
u16 brcms_ac_ampdu_hf3(struct brcms_ac *ac)
{
	return ac->ampdu && ac_ampdu_hf ? AC_MHF3_AMPDU : 0;
}

/* Step 3: full init, after M_MBURST_TXOP, before the chain masks */
void brcms_ac_ampdu_shm_init(struct brcms_ac *ac)
{
	if (!ac->ampdu)
		return;
	brcms_ac_write_shm(ac, AC_M_MIMO_MAXSYM, AC_MIMO_MAXSYM_MAX);
	brcms_ac_write_shm(ac, AC_M_WATCHDOG_8TU, AC_WATCHDOG_8TU_MAX);
}

/*
 * Step 2: own address then two zero bytes at 0x48 of the template RAM,
 * transmitter of the block ack template; at every MAC address change, with
 * or without aggregation (as brcms_c_ampdu_macaddr_upd).
 */
void brcms_ac_ampdu_tpl_mac(struct brcms_ac *ac, const u8 *addr)
{
	w32(ac, AC_D11_TPLATEWRPTR, AC_TPL_BA_ADDR);
	w32(ac, AC_D11_TPLATEWRDATA, get_unaligned_le32(addr));
	w32(ac, AC_D11_TPLATEWRDATA, get_unaligned_le16(addr + 4));
}

/* E1, MAC suspended by the caller (template read as D2 of clean-room spec 19) */
void brcms_ac_ampdu_log_e1(struct brcms_ac *ac)
{
	const u8 *own = ac->vif ? ac->vif->addr : ac->hw->wiphy->perm_addr;
	u16 hf3 = brcms_ac_read_shm(ac, AC_M_HOST_FLAGS3);
	u16 sym = brcms_ac_read_shm(ac, AC_M_MIMO_MAXSYM);
	u16 wd = brcms_ac_read_shm(ac, AC_M_WATCHDOG_8TU);
	bool want = brcms_ac_ampdu_hf3(ac);
	u8 a[6];
	u32 w0, w1;
	bool ok;

	w32(ac, AC_D11_TPLATEWRPTR, AC_TPL_BA_ADDR);
	w0 = r32(ac, AC_D11_TPLATEWRDATA);
	w1 = r32(ac, AC_D11_TPLATEWRDATA);
	put_unaligned_le32(w0, a);
	put_unaligned_le16(w1 & 0xffff, a + 4);
	ok = !!(hf3 & AC_MHF3_AMPDU) == want && ether_addr_equal(a, own) &&
	     !(w1 >> 16);
	if (ac->ampdu)
		ok &= sym == AC_MIMO_MAXSYM_MAX && wd == AC_WATCHDOG_8TU_MAX;
	ac_info(ac, "J6-20-E1: aggregation %s; host flags 3 %04x (bit 6 %u, wanted %u); M_MIMO_MAXSYM %04x, M_WATCHDOG_8TU %u (wanted ffff, 10 with aggregation); template 0x48: %pM then %04x (wanted %pM then 0000): %s\n",
		ac->ampdu ? "on" : "off", hf3, !!(hf3 & AC_MHF3_AMPDU), want,
		sym, wd, a, w1 >> 16, own, ok ? "ok" : "DIFFER");
}

/* ---------------------------------------------------------------------- */
/* Transmit side: which frames are aggregated (clean-room spec 20 §3.2, §3.3)        */
/* ---------------------------------------------------------------------- */

/*
 * Subframes per aggregate from the streams of the peer (§3.2): for a VHT
 * peer on a radio that announces VHT, its VHT MCS map (three streams if the
 * third is not "not supported", two if the second is not; clean-room spec 26 §3.2
 * point 2), else its HT MCS set.
 */
static u8 ac_ampdu_streams(struct brcms_ac *ac, struct ieee80211_sta *sta)
{
	const struct ieee80211_sta_ht_cap *ht = &sta->deflink.ht_cap;
	const struct ieee80211_sta_vht_cap *vht = &sta->deflink.vht_cap;
	u16 map;

	if (ac->vht && vht->vht_supported) {
		map = le16_to_cpu(vht->vht_mcs.rx_mcs_map);
		if (((map >> 4) & 3) != IEEE80211_VHT_MCS_NOT_SUPPORTED)
			return 3;
		if (((map >> 2) & 3) != IEEE80211_VHT_MCS_NOT_SUPPORTED)
			return 2;
		return 1;
	}
	return ht->mcs.rx_mask[2] ? 3 : ht->mcs.rx_mask[1] ? 2 : 1;
}

static u8 ac_ampdu_maxn(struct brcms_ac *ac, struct ieee80211_sta *sta)
{
	static const u8 n[4] = { 32, 32, 48, 64 };

	return n[ac_ampdu_streams(ac, sta)];
}

/* J9 pass 18: VHT size exponent of a VHT peer on a VHT radio, else -1 */
static int ac_ampdu_vht_exp(struct brcms_ac *ac, struct ieee80211_sta *sta)
{
	const struct ieee80211_sta_vht_cap *vht = &sta->deflink.vht_cap;

	if (!ac->vht || !vht->vht_supported)
		return -1;
	return u32_get_bits(vht->cap,
			    IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK);
}

static u32 ac_ampdu_bound(struct brcms_ac *ac, struct ieee80211_sta *sta)
{
	return brcms_ac_txpx_peer_bound(READ_ONCE(ac_ampdu_bytes),
					sta->deflink.ht_cap.ampdu_factor,
					ac_ampdu_vht_exp(ac, sta));
}

/*
 * Frame of a session = QoS data to one peer whose TID has an operational
 * session, or marked IEEE80211_TX_CTL_AMPDU by mac80211. It is aggregatable
 * when mac80211 marked it, its main rate is HT, the session is still open
 * and the peer awake (§3.3; clean-room spec 19 §3.9); else it goes alone (bit 2 of the
 * second word, final block at 0).
 */
void brcms_ac_ampdu_classify(struct brcms_ac *ac, struct ieee80211_sta *sta,
			     struct sk_buff *skb, bool ht_rate,
			     struct brcms_ac_agg_hdr *ag)
{
	struct ieee80211_tx_info *info = IEEE80211_SKB_CB(skb);
	struct ieee80211_hdr *wh = (void *)skb->data;
	const struct ieee80211_sta_ht_cap *ht;
	struct brcms_ac_sta *s;
	unsigned int maxn;
	u32 bound;
	u8 tid, on, dens, w;

	memset(ag, 0, sizeof(*ag));
	if (!ac->ampdu || !sta || skb->len < 26 ||
	    !ieee80211_is_data_qos(wh->frame_control) ||
	    is_multicast_ether_addr(wh->addr1))
		return;
	tid = ieee80211_get_tid(wh);
	if (tid >= 8)
		return;
	s = (void *)sta->drv_priv;
	on = READ_ONCE(s->tid_on) & BIT(tid);
	if (!on && !(info->flags & IEEE80211_TX_CTL_AMPDU))
		return;
	ag->tid = tid;
	ag->kind = AC_AGG_ALONE;
	if (!on || !(info->flags & IEEE80211_TX_CTL_AMPDU) || !ht_rate ||
	    READ_ONCE(s->asleep) || !ac_ampdu_agg || !ac->tx_pre)
		return;

	ag->kind = AC_AGG_YES;
	ht = &sta->deflink.ht_cap;
	maxn = ac_ampdu_maxn(ac, sta);
	if (ac_ampdu_max)
		maxn = clamp_t(unsigned int, ac_ampdu_max, 1, 64);
	/*
	 * Question 8 of the spec, precaution [DÉDUIT]: no byte limit goes to
	 * the microcode, so for a peer whose size exponent is below 3 the
	 * number of subframes is cut so that they fit (frame, FCS, delimiter
	 * and padding). J9 pass 18: the bound by ac_ampdu_bytes; with its
	 * default, the same cut as before (hosttest/txpush.c).
	 */
	bound = ac_ampdu_bound(ac, sta);
	if (bound)
		/* clean-room spec 24 §3.4: the MIC the core adds is part of the frame */
		maxn = brcms_ac_txpx_fit(bound,
					 skb->len + (info->control.hw_key ?
						     IEEE80211_CCMP_MIC_LEN : 0) +
					 4 + 4 + 3, maxn);
	dens = max_t(u8, ht->ampdu_density, AC_AMPDU_DENS_MIN);
	if (ac_ampdu_dens >= 0 && ac_ampdu_dens <= 7)
		dens = ac_ampdu_dens;
	w = READ_ONCE(s->win[tid]);
	ag->maxn = maxn;
	ag->durdens = AC_AMPDU_MAXDUR | dens;
	ag->win = w ? w : AC_AMPDU_WIN;
	ag->rts = ac_ampdu_rts;
}

/*
 * J9 pass 19, part B (ac_tx_lot, clean-room spec 41 §3.7 point 1): subframes per
 * aggregate of the frames of a session (0x66, as brcms_ac_ampdu_classify
 * writes it before the byte cut, which depends on the frame) and its window;
 * 0 when its frames are not aggregated (no operational session, peer
 * asleep, aggregation off).
 */
unsigned int brcms_ac_ampdu_lot_n(struct brcms_ac *ac, struct ieee80211_sta *sta,
				  u8 tid, unsigned int *win)
{
	struct brcms_ac_sta *s;
	unsigned int maxn;
	u8 w;

	if (!ac->ampdu || !sta || tid >= 8 || !ac_ampdu_agg || !ac->tx_pre)
		return 0;
	s = (void *)sta->drv_priv;
	if (!(READ_ONCE(s->tid_on) & BIT(tid)) || READ_ONCE(s->asleep))
		return 0;
	maxn = ac_ampdu_maxn(ac, sta);
	if (ac_ampdu_max)
		maxn = clamp_t(unsigned int, ac_ampdu_max, 1, 64);
	w = READ_ONCE(s->win[tid]);
	*win = w ? w : AC_AMPDU_WIN;
	return maxn;
}

/*
 * J9 pass 18, part A: the size exponents of the peer (HT, VHT), ours, and
 * the byte bound the driver applies, at each session made operational.
 */
static void ac_ampdu_log_bytes(struct brcms_ac *ac, struct ieee80211_sta *sta,
			       u8 tid)
{
	const struct ieee80211_supported_band *sb;
	int vexp = ac_ampdu_vht_exp(ac, sta), own_v = -1, own_h = -1;
	u8 hexp = sta->deflink.ht_cap.ampdu_factor;
	u32 bound = ac_ampdu_bound(ac, sta);

	sb = ac->hw->wiphy->bands[NL80211_BAND_5GHZ];
	if (!sb)
		sb = ac->hw->wiphy->bands[NL80211_BAND_2GHZ];
	if (sb && sb->ht_cap.ht_supported)
		own_h = sb->ht_cap.ampdu_factor;
	if (sb && sb->vht_cap.vht_supported)
		own_v = u32_get_bits(sb->vht_cap.cap,
				     IEEE80211_VHT_CAP_MAX_A_MPDU_LENGTH_EXPONENT_MASK);
	ac_info(ac, "J9-P18-A: TX session to %pM TID %u: peer A-MPDU size exponent HT %u (%u bytes), VHT %d (%u bytes%s); ours HT %d, VHT %d; byte bound applied by the driver (ac_ampdu_bytes=%d): %u%s; none goes to the microcode (clean-room spec 20 §3.2)\n",
		sta->addr, tid, hexp, brcms_ac_txpx_ampdu_bytes(hexp, false),
		vexp, vexp >= 0 ? brcms_ac_txpx_ampdu_bytes(vexp, true) : 0,
		vexp >= 0 ? "" : ", not a VHT peer", own_h, own_v,
		READ_ONCE(ac_ampdu_bytes), bound,
		bound ? " bytes, by cutting the subframes" : " (none)");
}

/* J9 pass 16: bit 10 for a frame of a session (clean-room spec 20 §3.3), if asked */
bool brcms_ac_ampdu_burst(struct ieee80211_sta *sta,
			  const struct brcms_ac_agg_hdr *ag, bool fast, u8 nss)
{
	if (!READ_ONCE(ac_ampdu_burst) || !sta || ag->kind == AC_AGG_NONE ||
	    !fast)
		return false;
	return !(nss > 1 && sta->deflink.smps_mode == IEEE80211_SMPS_DYNAMIC);
}

/* ---------------------------------------------------------------------- */
/* Sessions (clean-room spec 20 §3.2, §3.10), mac80211 ampdu_action                   */
/* ---------------------------------------------------------------------- */

int brcms_ac_ampdu_action(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_ampdu_params *p)
{
	struct brcms_ac *ac = hw->priv;
	struct ieee80211_sta *sta = p->sta;
	struct brcms_ac_sta *s = (void *)sta->drv_priv;
	const struct ieee80211_sta_ht_cap *ht = &sta->deflink.ht_cap;
	u8 bit, win;

	if (p->tid >= 8)
		return -EINVAL;
	bit = BIT(p->tid);

	switch (p->action) {
	case IEEE80211_AMPDU_RX_START:
		if (!ac->ampdu)
			return -EOPNOTSUPP;
		/*
		 * §3.10: nothing written to the hardware; mac80211 reorders, or
		 * the driver with ac_rx_fast (J9 pass 28, ac_rxf.c)
		 */
		ac_info(ac, "J6-20-E13: RX session of %pM TID %u: start %u, window %u (nothing written to the core)\n",
			sta->addr, p->tid, p->ssn, p->buf_size);
		return brcms_ac_rxf_ampdu(ac, sta, p->tid, true, p->ssn,
					  p->buf_size);
	case IEEE80211_AMPDU_RX_STOP:
		ac_info(ac, "J6-20: RX session of %pM TID %u closed\n",
			sta->addr, p->tid);
		return brcms_ac_rxf_ampdu(ac, sta, p->tid, false, 0, 0);
	case IEEE80211_AMPDU_TX_START:
		if (!ac->ampdu)
			return -EOPNOTSUPP;
		spin_lock_bh(&ac->txlock);
		s->tid_on &= ~bit;
		s->seq_ok &= ~bit;
		s->amsdu_ok &= ~bit;
		spin_unlock_bh(&ac->txlock);
		/*
		 * J9 pass 17: the start of the window in the numbers the peer
		 * sees (numbers absorbed by the A-MSDUs of the driver; 0 when
		 * ac_amsdu_drv is off). mac80211 keeps the value written here.
		 */
		if (READ_ONCE(s->sn_skip[p->tid])) {
			u16 ssn = p->ssn;

			p->ssn = brcms_ac_txpx_ssn_sub(ssn,
						       READ_ONCE(s->sn_skip[p->tid]));
			ac_info(ac, "J9-P17: TX session to %pM TID %u: start %u moved to %u (numbers absorbed by the A-MSDUs of the driver)\n",
				sta->addr, p->tid, ssn, p->ssn);
		}
		ac_info(ac, "J6-20: TX session to %pM TID %u asked by mac80211 (start %u)\n",
			sta->addr, p->tid, p->ssn);
		return IEEE80211_AMPDU_TX_START_IMMEDIATE;
	case IEEE80211_AMPDU_TX_OPERATIONAL:
		/* §3.2: window of the answer, refused above 64 by Apple */
		win = clamp_t(u16, p->buf_size, 1, AC_AMPDU_WIN);
		spin_lock_bh(&ac->txlock);
		s->win[p->tid] = win;
		s->seq_ok &= ~bit;
		s->tid_on |= bit;
		/* J9 pass 17, clean-room spec 38 §3.10 point 3: A-MSDU bit of the response */
		if (p->amsdu)
			s->amsdu_ok |= bit;
		else
			s->amsdu_ok &= ~bit;
		spin_unlock_bh(&ac->txlock);
		if (ac->adrv.mode)
			ac_info(ac, "J9-P17: TX session to %pM TID %u: A-MSDU in its aggregates %s by the peer (ADDBA response)\n",
				sta->addr, p->tid, p->amsdu ? "allowed" : "NOT allowed");
		ac_info(ac, "J6-20: TX session to %pM TID %u operational: peer window %u (0x6a %u), peer streams %u (0x66/0x67 %u%s), peer density %u (0x68 %04x), peer size exponent %u%s\n",
			sta->addr, p->tid, p->buf_size, win - 1,
			ac_ampdu_streams(ac, sta), ac_ampdu_maxn(ac, sta),
			ac_ampdu_max ? ", overridden" : "",
			ht->ampdu_density,
			AC_AMPDU_MAXDUR | max_t(u8, ht->ampdu_density,
						AC_AMPDU_DENS_MIN),
			ht->ampdu_factor,
			ht->ampdu_factor < IEEE80211_HT_MAX_AMPDU_64K ?
			" (subframes cut to fit, question 8)" : "");
		ac_ampdu_log_bytes(ac, sta, p->tid);
		return 0;
	case IEEE80211_AMPDU_TX_STOP_CONT:
		spin_lock_bh(&ac->txlock);
		s->tid_on &= ~bit;
		s->seq_ok &= ~bit;
		s->amsdu_ok &= ~bit;		/* J9 pass 17 */
		spin_unlock_bh(&ac->txlock);
		ieee80211_stop_tx_ba_cb_irqsafe(vif, sta->addr, p->tid);
		ac_info(ac, "J6-20: TX session to %pM TID %u stopped\n",
			sta->addr, p->tid);
		return 0;
	case IEEE80211_AMPDU_TX_STOP_FLUSH:
	case IEEE80211_AMPDU_TX_STOP_FLUSH_CONT:
		spin_lock_bh(&ac->txlock);
		s->tid_on &= ~bit;
		s->seq_ok &= ~bit;
		s->amsdu_ok &= ~bit;		/* J9 pass 17 */
		spin_unlock_bh(&ac->txlock);
		ac_info(ac, "J6-20: TX session to %pM TID %u flushed\n",
			sta->addr, p->tid);
		return 0;
	}
	return -EOPNOTSUPP;
}

/* ---------------------------------------------------------------------- */
/* Reception (clean-room spec 20 §3.10), from the delivery of ac_rx.c                 */
/* ---------------------------------------------------------------------- */

/*
 * HT frame: first subframe of an aggregate when bit 3 of PLCP byte 3 is
 * set; a following subframe when the first three PLCP bytes are 0 (its rate
 * is taken from the last HT frame by the caller, clean-room spec 11 §3.7).
 */
void brcms_ac_ampdu_rx(struct brcms_ac *ac, const u8 *plcp, bool null_plcp,
		       bool vht, struct ieee80211_rx_status *rx)
{
	if (null_plcp) {
		if (!ac->ag.rx_next++)
			ac_info(ac, "J6-20-E13: first subframe with a null PLCP (%6ph) after an aggregate start\n",
				plcp);
	} else if (vht) {
		/* clean-room spec 26 §3.4 point 2: any VHT frame with a PLCP opens one */
		ac->ag.rx_first++;
		ac->ag.rx_ref++;
	} else if (plcp[3] & AC_PLCP3_AMPDU) {
		ac->ag.rx_first++;
		ac->ag.rx_ref++;
		if (ac->ag.rx_logged < 4) {
			ac->ag.rx_logged++;
			ac_info(ac, "J6-20-E13: first subframe of a received aggregate: PLCP %6ph (byte 3 bit 3 set)\n",
				plcp);
		}
	} else {
		return;
	}
	rx->flag |= RX_FLAG_AMPDU_DETAILS;
	rx->ampdu_reference = ac->ag.rx_ref;
}

/* ---------------------------------------------------------------------- */
/* Logs (clean-room spec 20 §6)                                                      */
/* ---------------------------------------------------------------------- */

bool brcms_ac_ampdu_log_more(struct brcms_ac *ac)
{
	return ac->ag.logged < ac_ampdu_log;
}

void brcms_ac_ampdu_log_status(struct brcms_ac *ac, const char *tag,
			       const u32 *a, const u32 *b, const char *more)
{
	if (!brcms_ac_ampdu_log_more(ac))
		return;
	ac->ag.logged++;
	ac_info(ac, "%s: A1 %08x A2 %08x A3 %08x A4 %08x B1 %08x B2 %08x B3 %08x B4 %08x; %s\n",
		tag, a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3], more);
}

/*
 * Counters of the microcode for E4, E12 to E14 (clean-room spec 20 §1; struct
 * macstat from M_UCODE_MACSTAT 0xE0): txallfrm, txrtsfrm, txackfrm,
 * rxcfrmucast, rxctsucast, rxackucast, rxrsptmout, frmscons, txburst.
 */
static const u16 ac_ampdu_cnt[9] = {
	0x0e0, 0x0e2, 0x0e6, 0x116, 0x11a, 0x11c, 0x134, 0x150, 0x156,
};

void brcms_ac_ampdu_stats(struct brcms_ac *ac, bool baseline)
{
	struct brcms_ac_agg_st *g = &ac->ag;
	u16 c, d[ARRAY_SIZE(ac_ampdu_cnt)];
	int i;

	/* J7 correction: shared memory read only while the core runs */
	if (!ac->ampdu || !brcms_ac_core_live(ac))
		return;
	for (i = 0; i < ARRAY_SIZE(ac_ampdu_cnt); i++) {
		c = brcms_ac_read_shm(ac, ac_ampdu_cnt[i]);
		d[i] = c - g->c0[i];
		g->c0[i] = c;
	}
	if (baseline)
		return;
	ac_info(ac, "J6-20: %u s: posted %u aggregatable, %u session frames alone, epoch flips %u; aggregate statuses %u for %u frames (acked %u, not %u; n 1:%u 2-4:%u 5-8:%u 9-16:%u 17-32:%u 33-64:%u >64:%u; ring short %u, frames without bit 6 %u); alone statuses %u (acked %u); BAR asked %u; RX aggregates %u, next subframes %u\n",
		ac->wd_ticks, g->tx_agg, g->tx_solo, g->flips, g->st,
		g->st_frames, g->st_acked, g->st_lost, g->hist[0], g->hist[1],
		g->hist[2], g->hist[3], g->hist[4], g->hist[5], g->hist[6],
		g->st_short, g->st_nob6, g->solo_st, g->solo_ack, g->bar,
		g->rx_first, g->rx_next);
	ac_info(ac, "J6-20: microcode counters since the last line: txallfrm +%u txrtsfrm +%u txackfrm +%u rxcfrmucast +%u rxctsucast +%u rxackucast +%u rxrsptmout +%u frmscons +%u txburst +%u\n",
		d[0], d[1], d[2], d[3], d[4], d[5], d[6], d[7], d[8]);
}

/* ---------------------------------------------------------------------- */
/* Registration (clean-room spec 20 §3.11), E2                                       */
/* ---------------------------------------------------------------------- */

void brcms_ac_ampdu_register(struct brcms_ac *ac)
{
	struct ieee80211_sta_ht_cap *ht = &ac->band.ht_cap;
	struct ieee80211_hw *hw = ac->hw;

	ac->ampdu = ac_ampdu && ht->ht_supported;
	if (!ac->ampdu) {
		ac_info(ac, "J6-20: A-MPDU off (%s)\n",
			ac_ampdu ? "no HT" : "ac_ampdu=0");
		return;
	}
	ieee80211_hw_set(hw, AMPDU_AGGREGATION);
	hw->max_tx_aggregation_subframes = AC_AMPDU_WIN;
	hw->max_rx_aggregation_subframes = AC_AMPDU_WIN;
	ac_info(ac, "J6-20-E2: A-MPDU on: parameters byte %02x announced (size exponent %u, density %u), window 64 both ways; host flag %s; RTS before aggregates %s; bit 10 of the first MAC control word %s, bit 15 at 0\n",
		ht->ampdu_factor | ht->ampdu_density << 2, ht->ampdu_factor,
		ht->ampdu_density, ac_ampdu_hf ? "on" : "OFF (question 2)",
		ac_ampdu_rts ? "on" : "off (question 7)",
		ac_ampdu_burst ? "on session frames (ac_ampdu_burst=1, J9 pass 16)" :
		"at 0");
}
