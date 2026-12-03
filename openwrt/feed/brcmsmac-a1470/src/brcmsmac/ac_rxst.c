// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: received MPDUs by rate and by chain. Measure only, closed by default; the plain part is ac_rxstx.c.
 *
 * ac_rx_perstat (0644, taken by the watchdog within a second):
 *  - MCTL_KEEPBADFCS is set (as ac_rx_keepbadfcs does, whatever
 *    ac_amsdu_rx): the MPDUs with a bad FCS come to the host, marked
 *    RXS_FCSERR; they are counted here, then dropped by the receive path as
 *    before (ac_rx.c, or the A-MSDU assembly for a marked piece). None goes
 *    up to mac80211 unless FIF_FCSFAIL asks for them, as without this.
 *  - every buffer of the ring is looked at once, before the A-MSDU code and
 *    the drops: receive header, PLCP and the 802.11 header of the buffer
 *    that starts an MPDU; the RSSI of the chains (clean-room spec 12 §3.10, no
 *    register read) on the buffer with bit 8 of RxStatus2 only;
 *  - at each statistics line (ac_stats_s): J9-P24 (totals), J9-P24-R (one
 *    line per rate with MPDUs in the period) and J9-P24-C (microcode
 *    counters of J9-P21-C, read whatever ac_amsdu_rx), in differences.
 *
 * "Data from an associated station": a data frame whose address 2 is a
 * station of mac80211 in the state ASSOC or above on this radio.
 */

#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/unaligned.h>

#include "ac.h"
#include "ac_rxstx.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static bool ac_rx_perstat;
module_param(ac_rx_perstat, bool, 0644);
MODULE_PARM_DESC(ac_rx_perstat,
		 "AC cores: received MPDUs counted by rate, place in the aggregate and chain, bad FCS kept by MCTL_KEEPBADFCS and dropped (J9-P24 lines at each ac_stats_s), taken within a second (default 0)");

/* Rate lines per period at most */
#define AC_RXST_LINES		16

/* Microcode counters of J9-P21-C (clean-room spec 38b §1.3), byte offsets */
static const u16 ac_rxst_cnt[] = {
	0x10a,	/* rxbadfcs */
	0x104,	/* rxfrmtoolong */
	0x106,	/* rxfrmtooshrt */
	0x10c,	/* rxbadplcp */
	0x13a,	/* rxf0ovfl */
	0x142,	/* pmqovfl */
};
#define AC_RXST_NC	ARRAY_SIZE(ac_rxst_cnt)

#define AC_RXST_RS1	0x10
#define AC_RXST_RS2	0x12
#define AC_RXST_PRS0	0x04
#define AC_RXST_PBPRES	0x0004
#define AC_RXST_PLCP	6

struct brcms_ac_rxst {
	struct brcms_ac_rxstx s;	/* written by the receive path only */
	struct brcms_ac_rxstx prev;	/* at the last line */
	struct brcms_ac_rxstx d;	/* the period */
	u32 tick;			/* wd_ticks at the last line */
	bool c_have;
	u32 c_resets;
	u16 c_last[AC_RXST_NC];
};

void brcms_ac_rxst_mode(struct brcms_ac *ac, bool start)
{
	struct brcms_ac_rxst *r = ac->rxst;

	WRITE_ONCE(ac->rxst_on, false);
	ac->rxst = NULL;
	kvfree(r);
	if (!start)
		return;
	r = kvzalloc(sizeof(*r), GFP_KERNEL);
	if (!r)
		return;
	brcms_ac_rxstx_reset(&r->s);
	ac->rxst = r;
}

void brcms_ac_rxst_ring_reset(struct brcms_ac *ac)
{
	if (ac->rxst)
		brcms_ac_rxstx_break(&ac->rxst->s);
}

/* Watchdog, before MCTL_KEEPBADFCS is judged */
void brcms_ac_rxst_turn(struct brcms_ac *ac)
{
	struct brcms_ac_rxst *r = ac->rxst;
	bool want = r && READ_ONCE(ac_rx_perstat);
	unsigned int i;

	if (want == ac->rxst_on)
		return;
	if (want) {
		/* off since at least one turn: nothing touches the state */
		brcms_ac_rxstx_reset(&r->s);
		brcms_ac_rxstx_reset(&r->prev);
		r->tick = ac->wd_ticks;
		/* the microcode counters, base of the first line */
		for (i = 0; i < AC_RXST_NC; i++)
			r->c_last[i] = brcms_ac_read_shm(ac, ac_rxst_cnt[i]);
		r->c_have = true;
		r->c_resets = ac->st.resets;
	}
	WRITE_ONCE(ac->rxst_on, want);
	ac_info(ac, "J9-P24: received MPDUs by rate and chain %s (ac_rx_perstat)%s\n",
		want ? "counted" : "no longer counted",
		want ? "; MCTL_KEEPBADFCS asked, bad MPDUs dropped after the count" :
		"");
}

void brcms_ac_rxst_sta(struct brcms_ac *ac, const u8 *addr, bool assoc)
{
	u8 map = ac->rxst_map;
	unsigned int i, free_i = 8;

	for (i = 0; i < 8; i++) {
		if (!(map & BIT(i))) {
			if (free_i == 8)
				free_i = i;
			continue;
		}
		if (!ether_addr_equal(ac->rxst_sta[i], addr))
			continue;
		if (!assoc)
			WRITE_ONCE(ac->rxst_map, map & ~BIT(i));
		return;
	}
	if (!assoc || free_i == 8)
		return;
	ether_addr_copy(ac->rxst_sta[free_i], addr);
	WRITE_ONCE(ac->rxst_rssi_n[free_i], 0);	/* J9 pass 25: no RSSI yet */
	smp_wmb();		/* the address before its bit */
	WRITE_ONCE(ac->rxst_map, map | BIT(free_i));
}

/* fr: 802.11 header of at least 16 bytes */
static bool ac_rxst_from_sta(struct brcms_ac *ac, const u8 *fr)
{
	u8 map = READ_ONCE(ac->rxst_map);
	unsigned int i;

	if ((fr[0] & 0x0c) != 0x08 || !map)	/* data frames only */
		return false;
	smp_rmb();
	for (i = 0; i < 8; i++)
		if ((map & BIT(i)) && !memcmp(ac->rxst_sta[i], fr + 10, ETH_ALEN))
			return true;
	return false;
}

/*
 * A buffer of the ring, len its RxFrameSize, synchronised for len + 40
 * bytes; called while rxst_on only (ac_rx.c)
 */
void brcms_ac_rxst_buf(struct brcms_ac *ac, const u8 *buf, unsigned int len)
{
	struct brcms_ac_rxst *r = ac->rxst;
	struct brcms_ac_rxstx_in in;
	unsigned int pad;
	const u8 *plcp;

	if (!r)
		return;
	in.prs0 = get_unaligned_le16(buf + AC_RXST_PRS0);
	in.rs1 = get_unaligned_le16(buf + AC_RXST_RS1);
	in.rs2 = get_unaligned_le16(buf + AC_RXST_RS2);
	in.plcp = NULL;
	in.sta = false;
	pad = (in.rs1 & AC_RXST_PBPRES) ? 2 : 0;
	plcp = buf + AC_RX_HWOFF + pad;
	if (brcms_ac_rxstx_starts(in.rs2)) {
		if (len >= pad + AC_RXST_PLCP)
			in.plcp = plcp;
		if (len >= pad + AC_RXST_PLCP + 16)
			in.sta = ac_rxst_from_sta(ac, plcp + AC_RXST_PLCP);
	}
	/* bit 8 is stale on a first or middle piece (clean-room spec 38b §1.5) */
	if ((in.rs2 & AC_RXSTX_RS2_PHYVALID) &&
	    (!(in.rs2 & AC_RXSTX_RS2_AMSDU) || (in.rs2 & 0x0004)))
		brcms_ac_rssi(ac, buf, in.pwr);
	else
		memset(in.pwr, 0, sizeof(in.pwr));
	brcms_ac_rxstx_buf(&r->s, &in);
}

static void ac_rxst_rates(struct brcms_ac *ac, struct brcms_ac_rxst *r,
			  unsigned int mask)
{
	const struct brcms_ac_rxstx *d = &r->d;
	unsigned int i, lines = 0, skipped = 0;
	char k[48], g[32], b[32];

	for (i = 0; i < d->ncell; i++) {
		const struct brcms_ac_rxstx_cell *c = &d->cell[i];
		u32 bp;

		if (!c->n[0] && !c->n[1])
			continue;
		if (lines >= AC_RXST_LINES) {
			skipped++;
			continue;
		}
		lines++;
		brcms_ac_rxstx_key_str(c->key, k, sizeof(k));
		brcms_ac_rxstx_mean_str(c->rs_sum[0], c->rs_n[0], mask, g,
					sizeof(g));
		brcms_ac_rxstx_mean_str(c->rs_sum[1], c->rs_n[1], mask, b,
					sizeof(b));
		bp = brcms_ac_rxstx_bad_bp(c->n[0], c->n[1]);
		ac_info(ac, "J9-P24-R: %s: good +%u, bad +%u (%u.%02u %%); by place first/middle/last/alone: good %u/%u/%u/%u, bad %u/%u/%u/%u; RSSI of the PPDU by chain, dBm: good %s (%u MPDUs), bad %s (%u MPDUs)\n",
			k, c->n[0], c->n[1], bp / 100, bp % 100,
			c->pos[0][0], c->pos[0][1], c->pos[0][2], c->pos[0][3],
			c->pos[1][0], c->pos[1][1], c->pos[1][2], c->pos[1][3],
			g, c->rs_n[0], b, c->rs_n[1]);
	}
	if (skipped)
		ac_info(ac, "J9-P24-R: %u more rates with MPDUs in the period, not printed\n",
			skipped);
}

static void ac_rxst_counters(struct brcms_ac *ac, struct brcms_ac_rxst *r)
{
	const u32 *c = r->d.c;
	u16 v[AC_RXST_NC], dd[AC_RXST_NC];
	unsigned int i;
	bool base, first = !r->c_have;
	u32 host;

	for (i = 0; i < AC_RXST_NC; i++)
		v[i] = brcms_ac_read_shm(ac, ac_rxst_cnt[i]);
	base = first || r->c_resets != ac->st.resets;
	for (i = 0; i < AC_RXST_NC; i++) {
		dd[i] = base ? 0 : (u16)(v[i] - r->c_last[i]);
		r->c_last[i] = v[i];
	}
	r->c_have = true;
	r->c_resets = ac->st.resets;
	if (base) {
		ac_info(ac, "J9-P24-C: %s: counters taken as the base: rxbadfcs %u, rxfrmtoolong %u, rxfrmtooshrt %u, rxbadplcp %u, rxf0ovfl %u, pmqovfl %u\n",
			first ? "first read" : "warm restart since the last read",
			v[0], v[1], v[2], v[3], v[4], v[5]);
		return;
	}
	/* bad MPDUs seen by the host: last buffers marked RXS_FCSERR */
	host = c[AC_RXSTX_C_BAD] + c[AC_RXSTX_C_PLCPBAD_B] +
	       c[AC_RXSTX_C_NORATE_B] + c[AC_RXSTX_C_SHORT_B] +
	       c[AC_RXSTX_C_NOTSTA_B] + c[AC_RXSTX_C_FULL_B];
	ac_info(ac, "J9-P24-C: rxbadfcs +%u, rxfrmtoolong +%u, rxfrmtooshrt +%u, rxbadplcp +%u, rxf0ovfl +%u, pmqovfl +%u; MPDUs with a bad FCS seen by the host +%u; MCTL_KEEPBADFCS %s\n",
		dd[0], dd[1], dd[2], dd[3], dd[4], dd[5], host,
		ac->rx_kbf ? "set" : "clear");
}

/* Statistics line (watchdog, MAC awake) */
void brcms_ac_rxst_stats(struct brcms_ac *ac)
{
	struct brcms_ac_rxst *r = ac->rxst;
	unsigned int mask;
	const u32 *c;
	u32 bp;

	if (!r || !ac->rxst_on)
		return;
	brcms_ac_rxstx_diff(&r->s, &r->prev, &r->d);
	memcpy(&r->prev, &r->s, sizeof(r->prev));
	c = r->d.c;
	mask = ac->rxchain & (BIT(ac->nchains) - 1);
	bp = brcms_ac_rxstx_bad_bp(c[AC_RXSTX_C_GOOD], c[AC_RXSTX_C_BAD]);
	ac_info(ac, "J9-P24: over %u s, data MPDUs from associated stations: good +%u, bad FCS +%u (%u.%02u %%); apart, good/bad: PLCP refused %u/%u, rate unknown (start of the PPDU not seen) %u/%u, no room for the PLCP %u/%u, not data from an associated station %u/%u, no cell left %u/%u; A-MSDU MPDUs without their last piece %u, pieces without their first %u; PPDUs closed %u, opened again before their close %u; MPDUs without the RSSI of their PPDU good/bad %u/%u; rank in the PPDU 0/1/2-3/4-7/8-15/16-31/32-63/64+: good %u/%u/%u/%u/%u/%u/%u/%u, bad %u/%u/%u/%u/%u/%u/%u/%u; chains %#x\n",
		ac->wd_ticks - r->tick, c[AC_RXSTX_C_GOOD], c[AC_RXSTX_C_BAD],
		bp / 100, bp % 100,
		c[AC_RXSTX_C_PLCPBAD_G], c[AC_RXSTX_C_PLCPBAD_B],
		c[AC_RXSTX_C_NORATE_G], c[AC_RXSTX_C_NORATE_B],
		c[AC_RXSTX_C_SHORT_G], c[AC_RXSTX_C_SHORT_B],
		c[AC_RXSTX_C_NOTSTA_G], c[AC_RXSTX_C_NOTSTA_B],
		c[AC_RXSTX_C_FULL_G], c[AC_RXSTX_C_FULL_B],
		c[AC_RXSTX_C_NOEND], c[AC_RXSTX_C_ORPHAN],
		c[AC_RXSTX_C_PPDU], c[AC_RXSTX_C_PPDU_LOST],
		c[AC_RXSTX_C_RS_LOST_G], c[AC_RXSTX_C_RS_LOST_B],
		c[AC_RXSTX_C_RANK_G + 0], c[AC_RXSTX_C_RANK_G + 1],
		c[AC_RXSTX_C_RANK_G + 2], c[AC_RXSTX_C_RANK_G + 3],
		c[AC_RXSTX_C_RANK_G + 4], c[AC_RXSTX_C_RANK_G + 5],
		c[AC_RXSTX_C_RANK_G + 6], c[AC_RXSTX_C_RANK_G + 7],
		c[AC_RXSTX_C_RANK_B + 0], c[AC_RXSTX_C_RANK_B + 1],
		c[AC_RXSTX_C_RANK_B + 2], c[AC_RXSTX_C_RANK_B + 3],
		c[AC_RXSTX_C_RANK_B + 4], c[AC_RXSTX_C_RANK_B + 5],
		c[AC_RXSTX_C_RANK_B + 6], c[AC_RXSTX_C_RANK_B + 7], mask);
	r->tick = ac->wd_ticks;
	ac_rxst_rates(ac, r, mask);
	ac_rxst_counters(ac, r);
}
