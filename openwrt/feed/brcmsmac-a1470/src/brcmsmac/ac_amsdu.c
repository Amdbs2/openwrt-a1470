// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: A-MSDU reception (clean-room spec 38). The microcode cuts a received A-MSDU into
 * one buffer per subframe, each with its receive header (§1.3, §3.1); this
 * file follows the pieces with the automaton of ac_amsdux.c (one per radio,
 * §3.3) and, from stage 2 on, hands the rebuilt MPDU to mac80211 (§3.12).
 *
 * ac_amsdu_rx, read at each start of the radio (stage 3 at registration):
 *  0  marked buffers dropped and counted, as before (default);
 *  1  stage 1, observation (group A of §6): pieces followed, counted, length
 *     rule (A4) and CRC-32 against the FCS (A6) checked, headers of the
 *     first and last piece compared (A7), oversized buffers logged (A8);
 *     nothing is handed to mac80211;
 *  2  stage 2: as 1, and each complete A-MSDU that passed the checks goes
 *     up as one MPDU (header of the first piece, pieces end to end, FCS
 *     removed), receive status from the last header (§3.4);
 *  3  stage 3: as 2, and IEEE80211_HW_SUPPORTS_AMSDU_IN_AMPDU, so that the
 *     ADDBA responses of mac80211 set the A-MSDU bit (§3.8, group B);
 *  4  stage 4: as 3, but an A-MSDU sent
 *     to the DS (ToDS alone, unicast address 1, not a fragment) is not
 *     rebuilt: each piece becomes the skb of its subframe as it comes, an
 *     802.11 frame of its own (header of the first piece, QoS bit 7 at 0,
 *     DA of the subframe as address 3, CCMP header kept), kept in a list;
 *     once the last piece is accepted the list goes up with
 *     RX_FLAG_AMSDU_MORE on all but the last and RX_FLAG_ALLOW_SAME_PN on
 *     all but the first. One copy per byte (none with ac_rx_zc=2: the DMA
 *     buffer becomes the skb of its subframe). The other A-MSDUs are
 *     rebuilt as at stage 3.
 *
 * At stage 4 the driver makes the checks that mac80211 makes on an A-MSDU
 * and would not make on separate frames: the first destination must not be
 * an LLC/SNAP header (the whole A-MSDU is refused), the source of each
 * subframe must be address 2 (the subframe is dropped), address 1 must be
 * unicast (else rebuilt, and mac80211 drops it). The driver drops an
 * A-MSDU whose packet number equals the highest it split for that key and
 * TID (a copy of the newest one, whose later subframes RX_FLAG_ALLOW_SAME_PN
 * would let pass).
 *
 * I3: that check is made before
 * any reordering, while mac80211 judges the packet numbers after its own:
 * a copy of an A-MSDU already handed over, sent again under the sequence
 * number of a hole in front of a newer one, would see its later subframes
 * pass. mac80211 tells the driver nothing back on the first subframe. So a
 * protected A-MSDU is split only with ac_rx_fast, whose windows judge each
 * split A-MSDU at their release (ac_rxf.c, brcms_ac_rxfx_pn_step: the same
 * number allowed only after the first subframe is accepted), and every
 * path of ac_rxf.c that leaves a subframe unjudged takes
 * RX_FLAG_ALLOW_SAME_PN off it; without ac_rx_fast, protected A-MSDUs are
 * rebuilt as at stage 3 (mac80211 judges the one MPDU). A TID of 8 to 15 is
 * rebuilt too (the packet numbers of the split have 8 rows). C1: a complete
 * A-MSDU whose pieces do not come from one MPDU (index of bits 15:10 not
 * following, key slot or channel differing from the first piece) is
 * refused, nothing goes up.
 * Port control, unprotected frames under a key and EAPOL are judged by
 * mac80211 on each subframe, as on the subframes it cuts itself.
 *
 * Clean-room spec 38b §6, C1 to C4, measures only,
 * nothing handed to mac80211 changes: microcode counters of the receive
 * side in differences (J9-P21-C); the index of bits 15:10 of RxStatus2
 * followed over every buffer of the ring, its jumps by place and by what
 * came before (J9-P21-I, I1); each zero-length or stale buffer with its
 * header, the index around it and whether its data changed (J9-P21-Z, Z1);
 * the buffers posted ahead of the core and I_RU (J9-P21-R, ac_rx.c);
 * MCTL_KEEPBADFCS on demand (ac_rx_keepbadfcs).
 *
 * The state is only touched by the consumer of the ring (interrupt thread,
 * or NAPI poll with ac_rx_napi): no lock. It is reset when the ring is set
 * up again (core init, warm restart) and freed at the stop; the subframes
 * waiting for their last piece are freed with an abandoned A-MSDU.
 */

#include <linux/math64.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/skbuff.h>
#include <linux/unaligned.h>

#include "ac.h"
#include "ac_amsdux.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static uint ac_amsdu_rx;
module_param(ac_amsdu_rx, uint, 0444);
MODULE_PARM_DESC(ac_amsdu_rx,
		 "AC cores: received A-MSDUs: 0 = dropped (default), 1 = followed and checked, still dropped, 2 = handed to mac80211, 3 = also announced in the ADDBA responses, 4 = as 3, handed over subframe by subframe when sent to the DS");

static uint ac_amsdu_log = 32;
module_param(ac_amsdu_log, uint, 0444);
MODULE_PARM_DESC(ac_amsdu_log,
		 "AC cores: pieces logged per position, and A-MSDUs logged in full, from each start (A1, A7)");

/* Abandons and source mismatches logged one by one */
static uint ac_amsdu_ab_log = 16;
module_param(ac_amsdu_ab_log, uint, 0644);
MODULE_PARM_DESC(ac_amsdu_ab_log,
		 "AC cores, ac_amsdu_rx: abandoned A-MSDUs and subframes whose source is not address 2 logged one by one, from each start (default 16 of each)");

/*
 * Clean-room spec 38b §6, C4: MCTL_KEEPBADFCS while
 * the assembly is on, set or cleared within a second (watchdog). The last
 * piece of an MPDU with a bad FCS then comes, marked RXS_FCSERR: it abandons
 * its A-MSDU (counted under the FCS, by position); frames with a bad FCS are
 * still dropped by the driver, as without it.
 */
static bool ac_rx_keepbadfcs;
module_param(ac_rx_keepbadfcs, bool, 0644);
MODULE_PARM_DESC(ac_rx_keepbadfcs,
		 "AC cores, ac_amsdu_rx: set MCTL_KEEPBADFCS (clean-room spec 38b C4), taken within a second; frames with a bad FCS still dropped (default 0)");

/* J9 pass 21: zero-length and stale buffers logged one by one (C3) */
static uint ac_amsdu_z_log = 32;
module_param(ac_amsdu_z_log, uint, 0644);
MODULE_PARM_DESC(ac_amsdu_z_log,
		 "AC cores, ac_amsdu_rx: buffers of zero length (or with the header of the last frame of their slot) logged one by one, from each start (default 32)");

/*
 * J9 pass 21 (clean-room spec 38b §1.3, C1): microcode counters in the shared memory,
 * byte offsets, names of the macstat table of brcmsmac
 */
static const u16 ac_p21_cnt[] = {
	0x10a,	/* rxbadfcs */
	0x104,	/* rxfrmtoolong */
	0x106,	/* rxfrmtooshrt */
	0x10c,	/* rxbadplcp */
	0x13a,	/* rxf0ovfl */
	0x142,	/* pmqovfl */
};
#define AC_P21_NC	ARRAY_SIZE(ac_p21_cnt)

/* What came between two headers of the ring, for a jump of the index */
enum {
	AC_P21_PRE_ZERO,	/* a buffer of zero length */
	AC_P21_PRE_STALE,	/* a buffer whose header stayed the last one */
	AC_P21_PRE_WAIT,	/* a wait for the length (this buffer included) */
	AC_P21_PRE_GIANT,	/* the last header was that of a giant */
	AC_P21_PRE_NONE,
	AC_P21_PRE_N,
};

/* Of each radio, while ac_amsdu_rx is on; reset at each start */
struct brcms_ac_p21 {
	/* C: counters at the last read */
	bool c_have;
	u32 c_resets, c_tick;
	u16 c_last[AC_P21_NC];
	u32 c_sum[AC_P21_NC];
	u32 c_ab, c_ab_seq, c_fcs, c_rxfcs;
	/* I: index of bits 15:10 */
	struct brcms_ac_amsdux_idx t;
	u32 pre[AC_P21_PRE_N];
	u32 jump_low;		/* fewer than 8 buffers posted at the last read */
	u32 jumps, logged_i;
	/* since the last header */
	u8 g_zero, g_stale, g_waits, g_wmax;
	bool last_giant, seq_have;
	u16 seq_last;
	u64 t_last;
	/* Z: a zero-length or stale buffer waiting for the index after it */
	bool z_pend;
	bool z_have_before;
	u8 z_before, z_slot, z_kind, z_wait;
	s8 z_same;		/* data after the header: 1 same, 0 changed, -1 ? */
	u8 z_hdr[AC_AMSDUX_RXH];
	u8 z_dat[16];
	u32 z_nr;
	u32 z_zero, z_stale, z_marked, z_blank, z_logged;
	u32 z_after[4];		/* +1, +2, other, another such buffer first */
	u32 z_dsame, z_ddiff, z_dunk;
};

/*
 * Largest MPDU kept, 802.11 header to the end of the body, FCS left out:
 * the VHT MPDU of 11 454 bytes (code 2) plus margin; the announcements of
 * this driver are smaller (clean-room spec 26 §3.5). A larger one is given up, counted.
 */
#define AC_AMSDU_CAP		11500

/* Counters of the host side, on top of those of ac_amsdux.c */
struct brcms_ac_amsdu_st {
	u32 up;			/* stage 2: handed to mac80211 */
	u32 drop_invalid;	/* lengths or CRC refused */
	u32 drop_stale;		/* RxChan of the last: another channel */
	u32 drop_nodec;		/* protected, not decrypted by the core (§3.5) */
	u32 drop_mic;		/* bits 3 and 4 (§3.5 step 2) */
	u32 drop_other;		/* rate refused, no memory */
	u32 whole;		/* unmarked QoS data with bit 7 (§3.7) */
	u32 giants, giants_marked, giants_amsdu;	/* A8 */
	u32 zero;		/* zero-length buffers inside an A-MSDU */
	u32 logged[4], logged_done, logged_giant;
	/* stage 4 */
	u32 split_up;		/* A-MSDUs handed over subframe by subframe */
	u32 sub_up;		/* their subframes */
	u32 sub_sa;		/* subframes dropped: source is not address 2 */
	u32 sub_nomem;		/* subframes lost: no skb */
	u32 sub_freed;		/* subframes freed with an abandoned A-MSDU */
	u32 split_none;		/* complete, but no subframe left to hand over */
	u32 drop_pn;		/* same packet number as the newest split one */
	u32 sub_taken;		/* ac_rx_zc = 2: DMA buffers that became the skb */
	/*
	 * J9 pass 20. Subframes dropped for their source, by the end of their
	 * A-MSDU: handed over (the A-MSDU was whole and its other subframes
	 * went up: a loss the peer does not see, its MPDU was acknowledged)
	 * or given up (abandoned or refused at its end). Abandons and source
	 * mismatches logged. Unmarked QoS data and their retry bit, to set the
	 * retry rate of the A-MSDUs against.
	 */
	u32 sa_up, sa_ab;
	u32 logged_ab, logged_sa;
	u32 plain_qos, plain_retry;
	/*
	 * J9 pass 30: complete A-MSDUs refused, pieces of more than one MPDU
	 * (C1), the first four of each start logged; split A-MSDUs of a TID of
	 * 8 or more at the packet number check (never: they are rebuilt)
	 */
	u32 drop_chim, logged_ch;
	u32 drop_tid;
};

struct brcms_ac_amsdu {
	struct brcms_ac_amsdux x;
	struct brcms_ac_amsdu_st s;
	struct brcms_ac_p21 p;	/* J9 pass 21 */
	u8 mode;		/* 1 to 4 */
	struct sk_buff_head q;	/* stage 4: subframes waiting for the last piece */
	u32 cur_sa;		/* J9 pass 20: of the open A-MSDU, source mismatches */
	/* stage 4: highest packet number split, per key slot and TID */
	const void *pn_key[AC_KEY_NSLOT];	/* key the row belongs to */
	u64 pn_last[AC_KEY_NSLOT][8];
	u32 blen;		/* bytes in buf */
	u8 buf[];		/* stage 2: the MPDU being rebuilt */
};

/* Stage 4: the subframes of an A-MSDU that will not go up */
static void ac_amsdu_purge(struct brcms_ac_amsdu *m)
{
	m->s.sa_ab += m->cur_sa;	/* J9 pass 20 */
	m->cur_sa = 0;
	if (skb_queue_empty(&m->q))
		return;
	m->s.sub_freed += skb_queue_len(&m->q);
	__skb_queue_purge(&m->q);
}

/* Stage 3, before ieee80211_register_hw (clean-room spec 38 §3.12 point 6) */
/* J9 pass 19, part C: the stage asked, for the receive announcements */
unsigned int brcms_ac_amsdu_rx_param(void)
{
	return ac_amsdu_rx;
}

void brcms_ac_amsdu_register(struct brcms_ac *ac)
{
	if (ac_amsdu_rx < 3)
		return;
	ieee80211_hw_set(ac->hw, SUPPORTS_AMSDU_IN_AMPDU);
	ac_info(ac, "J9-38: A-MSDU in A-MPDU announced in the ADDBA responses (ac_amsdu_rx=%u)%s\n",
		ac_amsdu_rx, ac->ampdu ? "" : "; A-MPDU is off: no effect");
}

/* Start (before the ring is filled) and stop (DMA stopped) of the radio */
void brcms_ac_amsdu_mode(struct brcms_ac *ac, bool start)
{
	struct brcms_ac_amsdu *m = ac->amsdu;
	u8 mode = min_t(uint, ac_amsdu_rx, 4);

	if (m) {
		brcms_ac_amsdux_abandon(&m->x, AC_AMSDUX_AB_STOP);
		ac_amsdu_purge(m);
	}
	ac->amsdu = NULL;
	WRITE_ONCE(ac->amsdu_stage, 0);
	kvfree(m);		/* about 15 KiB with the stage 2 buffer */
	/* J9 pass 21: ring watch and MCTL_KEEPBADFCS follow the assembly */
	memset(&ac->rxr, 0, sizeof(ac->rxr));
	ac->rx_kbf = false;
	if (!start || !mode)
		return;
	m = kvzalloc(sizeof(*m) + (mode >= 2 ? AC_AMSDU_CAP : 0), GFP_KERNEL);
	if (!m && mode >= 2) {
		ac_warn(ac, "J9-38: no memory for the assembly: observation only\n");
		mode = 1;
		m = kvzalloc(sizeof(*m), GFP_KERNEL);
	}
	if (!m)
		return;
	m->mode = mode;
	m->x.cap = AC_AMSDU_CAP;
	/* stage 1 checks every A-MSDU; stage 2 leaves protected ones to the core */
	m->x.crc_prot = mode == 1;
	m->x.split_on = mode == 4;
	/*
	 * J9 pass 30, I3: protected A-MSDUs split only when the driver judges
	 * their packet number at the release of its own window (ac_rx_fast)
	 */
	m->x.split_prot = mode == 4 && ac->rxf.on;
	__skb_queue_head_init(&m->q);
	ac->rxr.min = ac->rxr.min_all = U32_MAX;	/* J9 pass 21 */
	ac->rxr.on = true;
	ac->amsdu = m;
	WRITE_ONCE(ac->amsdu_stage, mode);
	ac_info(ac, "J9-38: A-MSDU reception stage %u (%s)%s\n", mode,
		mode == 1 ? "followed and checked, dropped" :
		mode == 2 ? "handed to mac80211" :
		mode == 3 ? "handed to mac80211, announced in the ADDBA responses" :
		"announced; subframe by subframe when sent to the DS, else rebuilt",
		mode < 4 ? "" : m->x.split_prot ?
		"; protected ones split too, their packet numbers judged behind the windows of ac_rx_fast" :
		"; protected ones rebuilt, ac_rx_fast being off (J9 pass 30, I3)");
}

/* Stage in force on this radio, 0 when off (J9-P5 line) */
unsigned int brcms_ac_amsdu_stage(struct brcms_ac *ac)
{
	return READ_ONCE(ac->amsdu_stage);
}

/* Ring set up again (core init, warm restart): the open A-MSDU is gone */
void brcms_ac_amsdu_reset(struct brcms_ac *ac)
{
	struct brcms_ac_amsdu *m = ac->amsdu;

	if (!m)
		return;
	brcms_ac_amsdux_abandon(&m->x, AC_AMSDUX_AB_STOP);
	ac_amsdu_purge(m);
	/* J9 pass 21: the index starts again; a waiting zero is dropped */
	brcms_ac_amsdux_idx_reset(&m->p.t);
	m->p.z_pend = false;
	m->p.g_zero = m->p.g_stale = m->p.g_waits = m->p.g_wmax = 0;
	m->p.last_giant = m->p.seq_have = false;
}

/*
 * J9 pass 20: an abandon happened since the count was ab0: logged, up to
 * ac_amsdu_ab_log per start, from the record of ac_amsdux.c.
 */
static void ac_amsdu_ab_note(struct brcms_ac *ac, struct brcms_ac_amsdu *m,
			     u32 ab0)
{
	const struct brcms_ac_amsdux_abrec *r = &m->x.c.last;

	if (likely(m->x.c.ab_total == ab0) ||
	    m->s.logged_ab >= READ_ONCE(ac_amsdu_ab_log))
		return;
	m->s.logged_ab++;
	ac_info(ac, "J9-P20-A1: A-MSDU %u abandoned: %s%s%s, %u pieces kept, from %pM sequence %u fragment %u; %s: RxFrameSize %u, RxStatus1 %04x, RxStatus2 %04x (mark %u, position %u), PhyRxStatus_0 %04x, sequence %u, %u us after the first piece\n",
		m->s.logged_ab, brcms_ac_amsdux_ab_name[r->why],
		r->why == AC_AMSDUX_AB_LOST || r->why == AC_AMSDUX_AB_UNMARKED ?
		": " : "",
		r->why == AC_AMSDUX_AB_LOST ? brcms_ac_amsdux_lost_name[r->sub] :
		r->why == AC_AMSDUX_AB_UNMARKED ? brcms_ac_amsdux_unm_name[r->sub] :
		"", r->n, r->ta, r->seq >> 4, r->seq & 15,
		r->has_rxh ? "buffer that gave it up" : "no buffer",
		r->len, r->rs1, r->rs2, r->rs2 & 1, (r->rs2 >> 1) & 3, r->prs0,
		r->seq_new >> 4, r->dt);
}

/*
 * A buffer of the ring that is not a piece: zero length or oversized
 * (giant, A8), or a frame without the mark (A2). An open A-MSDU is given
 * up: a marked buffer was lost, or an unmarked one came between pieces.
 * J9 pass 20: with the cause (sub, LOST_* or UNM_*, AC_AMSDUX_UNM_N to work
 * it out from hdr) and the buffer, NULL when there is none.
 */
static void ac_amsdu_gap(struct brcms_ac *ac, struct brcms_ac_amsdu *m,
			 int why, int sub, const u8 *hdr, unsigned int len)
{
	u32 ab0 = m->x.c.ab_total;

	brcms_ac_amsdux_abandon_at(&m->x, why, sub, hdr, len);
	ac_amsdu_ab_note(ac, m, ab0);
	ac_amsdu_purge(m);
}

/* ---------------------------------------------------------------------- */
/* J9 pass 21: where the bursts of MPDUs are lost (clean-room spec 38b, C1 to C4)     */
/* ---------------------------------------------------------------------- */

bool brcms_ac_amsdu_keepbadfcs(struct brcms_ac *ac)
{
	return ac->amsdu && READ_ONCE(ac_rx_keepbadfcs);
}

/*
 * Sequence number of the buffer whose receive header is hdr, len its
 * RxFrameSize: -1 for a middle or last piece (no 802.11 header), a control
 * frame, or a frame too short.
 */
static int ac_p21_seq(const u8 *hdr, unsigned int len)
{
	u16 rs1 = get_unaligned_le16(hdr + AC_AMSDUX_RS1);
	u16 rs2 = get_unaligned_le16(hdr + AC_AMSDUX_RS2);
	unsigned int pad = (rs1 & AC_AMSDUX_RS1_PBPRES) ? 2 : 0;
	unsigned int pos = (rs2 >> 1) & 3;
	const u8 *fr = hdr + AC_AMSDUX_RXH + pad + AC_AMSDUX_PLCP;

	if ((rs2 & AC_AMSDUX_RS2_AMSDU) &&
	    (pos == AC_AMSDUX_MID || pos == AC_AMSDUX_LAST))
		return -1;
	/* a giant: its header is in the first buffer, synchronised for 128 */
	if (len < pad + AC_AMSDUX_PLCP + 24)
		return -1;
	if ((fr[0] & 0x0c) == 0x04)
		return -1;
	return get_unaligned_le16(fr + 22) >> 4;
}

/* The slot is a buffer of the coherent ring (its data stays from frame to frame) */
static bool ac_p21_ring_slot(struct brcms_ac *ac, unsigned int slot)
{
	return slot < AC_RX_NDESC && !ac->rx_skb[slot] && !ac->rxpool.va[slot];
}

/* C3: the waiting zero-length (or stale) buffer, with the index after it */
static void ac_p21_z_done(struct brcms_ac *ac, struct brcms_ac_p21 *p,
			  int after)
{
	unsigned int d = 0, k;

	if (after < 0) {
		k = 3;			/* another such buffer came first */
	} else if (!p->z_have_before) {
		k = 2;
	} else {
		d = (after - p->z_before) & 63;
		k = d == 1 ? 0 : d == 2 ? 1 : 2;
	}
	p->z_after[k]++;
	p->z_pend = false;
	if (p->z_logged >= READ_ONCE(ac_amsdu_z_log))
		return;
	p->z_logged++;
	ac_info(ac, "J9-P21-Z1: %u: %s in slot %u, waited %u us; index before %d, after %d (%s); data after the header %s; header %*ph; 16 bytes after it %16ph\n",
		p->z_nr, p->z_kind == AC_P21_STALE ?
		"header of the last frame of the slot" : "zero length",
		p->z_slot, p->z_wait,
		p->z_have_before ? p->z_before : -1, after,
		after < 0 ? "another such buffer came first" :
		!p->z_have_before ? "no index before" :
		d == 1 ? "+1: no index of its own" :
		d == 2 ? "+2: one index for it" : "other",
		p->z_same < 0 ? "not followed" :
		p->z_same ? "unchanged since the last frame of the slot" : "CHANGED",
		AC_AMSDUX_RXH, p->z_hdr, p->z_dat);
}

/* C2: a jump of the index, logged (bounded by ac_amsdu_ab_log) */
static void ac_p21_jump_log(struct brcms_ac *ac, struct brcms_ac_amsdu *m,
			    unsigned int slot, const u8 *buf, unsigned int len,
			    int kind, unsigned int wait, unsigned int d, int w,
			    int pre, int seq, u64 now)
{
	struct brcms_ac_p21 *p = &m->p;
	u16 rs1 = get_unaligned_le16(buf + AC_AMSDUX_RS1);
	u16 rs2 = get_unaligned_le16(buf + AC_AMSDUX_RS2);
	static const char *const pre_name[AC_P21_PRE_N] = {
		"a zero-length buffer", "a stale header", "a wait for the length",
		"a giant", "nothing",
	};

	if (p->logged_i >= READ_ONCE(ac_amsdu_ab_log))
		return;
	p->logged_i++;
	ac_info(ac, "J9-P21-I1: jump %u: index %u to %u (%u missed), %s, after %s; buffer in slot %u: %s, RxFrameSize %u, RxStatus1 %04x, RxStatus2 %04x (mark %u, position %u), waited %u us, sequence %d (last seen %d); open A-MSDU %u pieces, sequence %u; since the last header %llu us: zero %u, stale %u, waited %u (longest %u us); ring: %u posted ahead at the last read, rxin %u, rxout %u\n",
		p->jumps, (p->t.last - d - 1) & 63, p->t.last, d,
		brcms_ac_amsdux_iw_name[w], pre_name[pre], slot,
		kind == AC_P21_GIANT ? "giant" : "frame", len, rs1, rs2,
		rs2 & 1, (rs2 >> 1) & 3, wait, seq,
		p->seq_have ? p->seq_last : -1, m->x.open ? m->x.n : 0,
		m->x.open ? m->x.seq >> 4 : 0,
		p->t_last ? div_u64(now - p->t_last, 1000) : 0,
		p->g_zero, p->g_stale, p->g_waits, p->g_wmax,
		ac->rxr.last, ac->rxin, ac->rxout);
}

void brcms_ac_amsdu_ring(struct brcms_ac *ac, unsigned int slot, const u8 *buf,
			 unsigned int len, int kind, unsigned int wait)
{
	struct brcms_ac_amsdu *m = ac->amsdu;
	struct brcms_ac_p21 *p;
	bool ring = ac_p21_ring_slot(ac, slot);
	unsigned int d;
	int w, pre, seq;
	u16 rs2;
	u64 now;

	if (!m)
		return;
	p = &m->p;
	if (wait) {
		if (p->g_waits < 255)
			p->g_waits++;
		if (wait > p->g_wmax)
			p->g_wmax = wait;
	}
	if (kind == AC_P21_ZERO || kind == AC_P21_STALE) {
		if (p->z_pend)
			ac_p21_z_done(ac, p, -1);
		if (kind == AC_P21_ZERO) {
			p->z_zero++;
			if (p->g_zero < 255)
				p->g_zero++;
		} else {
			p->z_stale++;
			if (p->g_stale < 255)
				p->g_stale++;
		}
		p->z_nr++;
		p->z_pend = true;
		p->z_have_before = p->t.have;
		p->z_before = p->t.last;
		p->z_slot = slot;
		p->z_kind = kind;
		p->z_wait = min(wait, 255u);
		memcpy(p->z_hdr, buf, AC_AMSDUX_RXH);
		memcpy(p->z_dat, buf + AC_RX_HWOFF, 16);
		if (get_unaligned_le16(buf + AC_AMSDUX_RS2) & AC_AMSDUX_RS2_AMSDU)
			p->z_marked++;
		if (!memchr_inv(buf, 0, AC_AMSDUX_RXH))
			p->z_blank++;
		if (ring && ac->rx_dat_ok[slot]) {
			p->z_same = !memcmp(ac->rx_dat[slot], buf + AC_RX_HWOFF, 16);
			if (p->z_same)
				p->z_dsame++;
			else
				p->z_ddiff++;
		} else {
			p->z_same = -1;
			p->z_dunk++;
		}
		if (ring) {
			memcpy(ac->rx_dat[slot], buf + AC_RX_HWOFF, 16);
			ac->rx_dat_ok[slot] = true;
		} else if (slot < AC_RX_NDESC) {
			ac->rx_dat_ok[slot] = false;
		}
		return;
	}

	/* a header: a frame, or the first buffer of a giant */
	now = ktime_get_ns();
	rs2 = get_unaligned_le16(buf + AC_AMSDUX_RS2);
	w = brcms_ac_amsdux_idx_place(&m->x, rs2);
	d = brcms_ac_amsdux_idx_step(&p->t, rs2, w);
	seq = ac_p21_seq(buf, len);
	if (p->z_pend)
		ac_p21_z_done(ac, p, p->t.last);
	if (d) {
		pre = p->g_zero ? AC_P21_PRE_ZERO :
		      p->g_stale ? AC_P21_PRE_STALE :
		      p->g_waits ? AC_P21_PRE_WAIT :
		      p->last_giant ? AC_P21_PRE_GIANT : AC_P21_PRE_NONE;
		p->pre[pre]++;
		p->jumps++;
		if (ac->rxr.last < 8)
			p->jump_low++;
		ac_p21_jump_log(ac, m, slot, buf, len, kind, wait, d, w, pre,
				seq, now);
	}
	p->g_zero = p->g_stale = p->g_waits = p->g_wmax = 0;
	p->last_giant = kind == AC_P21_GIANT;
	p->t_last = now;
	if (seq >= 0) {
		p->seq_last = seq;
		p->seq_have = true;
	}
	if (ring) {
		memcpy(ac->rx_dat[slot], buf + AC_RX_HWOFF, 16);
		ac->rx_dat_ok[slot] = true;
	} else if (slot < AC_RX_NDESC) {
		ac->rx_dat_ok[slot] = false;
	}
}

/* J9-P21 lines, with the statistics (watchdog, MAC awake) */
static void ac_p21_stats(struct brcms_ac *ac, struct brcms_ac_amsdu *m)
{
	struct brcms_ac_p21 *p = &m->p;
	struct brcms_ac_amsdux_cnt *c = &m->x.c;
	struct brcms_ac_amsdux_idx *t = &p->t;
	u16 v[AC_P21_NC], dd[AC_P21_NC];
	u32 fcs = c->fcs_pos[0] + c->fcs_pos[1] + c->fcs_pos[2] + c->fcs_pos[3];
	unsigned int i;
	bool base;

	for (i = 0; i < AC_P21_NC; i++)
		v[i] = brcms_ac_read_shm(ac, ac_p21_cnt[i]);
	/* first read, or a warm restart since the last one: a new base */
	base = !p->c_have || p->c_resets != ac->st.resets;
	for (i = 0; i < AC_P21_NC; i++) {
		dd[i] = base ? 0 : (u16)(v[i] - p->c_last[i]);
		p->c_sum[i] += dd[i];
		p->c_last[i] = v[i];
	}
	if (base)
		ac_info(ac, "J9-P21-C: %s: counters taken as the base: rxbadfcs %u, rxfrmtoolong %u, rxfrmtooshrt %u, rxbadplcp %u, rxf0ovfl %u, pmqovfl %u\n",
			p->c_have ? "warm restart since the last read" : "first read",
			v[0], v[1], v[2], v[3], v[4], v[5]);
	else
		ac_info(ac, "J9-P21-C: over %u s: rxbadfcs +%u, rxfrmtoolong +%u, rxfrmtooshrt +%u, rxbadplcp +%u, rxf0ovfl +%u, pmqovfl +%u; A-MSDUs abandoned +%u (by a new first piece +%u), marked pieces with RXS_FCSERR +%u, unmarked frames with RXS_FCSERR +%u; since the base: %u, %u, %u, %u, %u, %u; MCTL_KEEPBADFCS %s; marked with RXS_FCSERR by position first/middle/last/alone %u/%u/%u/%u\n",
			ac->wd_ticks - p->c_tick, dd[0], dd[1], dd[2], dd[3],
			dd[4], dd[5], c->ab_total - p->c_ab,
			c->abandon[AC_AMSDUX_AB_SEQ] - p->c_ab_seq,
			fcs - p->c_fcs, ac->st.rx_fcs - p->c_rxfcs,
			p->c_sum[0], p->c_sum[1], p->c_sum[2], p->c_sum[3],
			p->c_sum[4], p->c_sum[5], ac->rx_kbf ? "set" : "clear",
			c->fcs_pos[1], c->fcs_pos[0], c->fcs_pos[2], c->fcs_pos[3]);
	p->c_have = true;
	p->c_resets = ac->st.resets;
	p->c_tick = ac->wd_ticks;
	p->c_ab = c->ab_total;
	p->c_ab_seq = c->abandon[AC_AMSDUX_AB_SEQ];
	p->c_fcs = fcs;
	p->c_rxfcs = ac->st.rx_fcs;

	ac_info(ac, "J9-P21-I: %u headers followed, %u jumps, %u indices missed; steps of 1/2/3+: %s %u/%u/%u, %s %u/%u/%u, %s %u/%u/%u, %s %u/%u/%u; jumps after a zero-length buffer %u, a stale header %u, a wait for the length %u, a giant %u, nothing %u; with fewer than 8 buffers posted at the last read %u\n",
		t->hdrs, p->jumps, t->missed,
		brcms_ac_amsdux_iw_name[AC_AMSDUX_IW_OUT],
		t->st[AC_AMSDUX_IW_OUT][0], t->st[AC_AMSDUX_IW_OUT][1],
		t->st[AC_AMSDUX_IW_OUT][2],
		brcms_ac_amsdux_iw_name[AC_AMSDUX_IW_ORPHAN],
		t->st[AC_AMSDUX_IW_ORPHAN][0], t->st[AC_AMSDUX_IW_ORPHAN][1],
		t->st[AC_AMSDUX_IW_ORPHAN][2],
		brcms_ac_amsdux_iw_name[AC_AMSDUX_IW_ENDS],
		t->st[AC_AMSDUX_IW_ENDS][0], t->st[AC_AMSDUX_IW_ENDS][1],
		t->st[AC_AMSDUX_IW_ENDS][2],
		brcms_ac_amsdux_iw_name[AC_AMSDUX_IW_INRUN],
		t->st[AC_AMSDUX_IW_INRUN][0], t->st[AC_AMSDUX_IW_INRUN][1],
		t->st[AC_AMSDUX_IW_INRUN][2],
		p->pre[AC_P21_PRE_ZERO], p->pre[AC_P21_PRE_STALE],
		p->pre[AC_P21_PRE_WAIT], p->pre[AC_P21_PRE_GIANT],
		p->pre[AC_P21_PRE_NONE], p->jump_low);

	ac_info(ac, "J9-P21-Z: zero length %u, header of the last frame of the slot %u (logged %u); read in them: marked %u, header all zero %u; index after the one before: +1 %u, +2 %u, other %u, another such buffer first %u%s; data after the header unchanged %u, changed %u, not followed %u\n",
		p->z_zero, p->z_stale, p->z_logged, p->z_marked, p->z_blank,
		p->z_after[0], p->z_after[1], p->z_after[2], p->z_after[3],
		p->z_pend ? ", one waiting" : "", p->z_dsame, p->z_ddiff,
		p->z_dunk);

	ac_info(ac, "J9-P21-R: ring of %u slots: %u reads of the current descriptor, fewest buffers posted ahead of the core %d (since the start %d), reads under 8: %u in %u episodes, at 0: %u; I_RU seen %u; since the start: under 8 %u in %u episodes, at 0 %u, I_RU %u\n",
		ac->rx_n, ac->rxr.reads,
		ac->rxr.min == U32_MAX ? -1 : (int)ac->rxr.min,
		ac->rxr.min_all == U32_MAX ? -1 : (int)ac->rxr.min_all,
		ac->rxr.low, ac->rxr.low_eps, ac->rxr.empty, ac->rxr.ru,
		ac->rxr.low_all, ac->rxr.eps_all, ac->rxr.empty_all,
		ac->rxr.ru_all);
	ac->rxr.reads = ac->rxr.low = ac->rxr.low_eps = ac->rxr.empty = 0;
	ac->rxr.ru = 0;
	ac->rxr.min = U32_MAX;
}

/* A buffer of zero length (clean-room spec 11 §3.6 step 3): taken as a lost piece */
void brcms_ac_amsdu_zero(struct brcms_ac *ac)
{
	struct brcms_ac_amsdu *m = ac->amsdu;

	if (!m || !m->x.open)
		return;
	m->s.zero++;
	ac_amsdu_gap(ac, m, AC_AMSDUX_AB_LOST, AC_AMSDUX_LOST_ZERO, NULL, 0);
}

/*
 * A8: a frame longer than a buffer. hdr: its first buffer, synchronised for
 * at least 96 bytes; len: RxFrameSize. Logged with its frame control and
 * QoS control; counted when it is a QoS data frame with bit 7 (an A-MSDU
 * that the microcode did not cut).
 */
void brcms_ac_amsdu_giant(struct brcms_ac *ac, const u8 *hdr, unsigned int len)
{
	struct brcms_ac_amsdu *m = ac->amsdu;
	u16 rs1 = get_unaligned_le16(hdr + AC_AMSDUX_RS1);
	u16 rs2 = get_unaligned_le16(hdr + AC_AMSDUX_RS2);
	unsigned int pad = (rs1 & AC_AMSDUX_RS1_PBPRES) ? 2 : 0;
	const u8 *fr = hdr + AC_AMSDUX_RXH + pad + AC_AMSDUX_PLCP;
	int q = -1;

	if (!m)
		return;
	m->s.giants++;
	if (rs2 & AC_AMSDUX_RS2_AMSDU)
		m->s.giants_marked++;
	else
		q = brcms_ac_amsdux_qos_off(fr, 48);
	if (q >= 0 && (fr[q] & 0x80))
		m->s.giants_amsdu++;
	/*
	 * J9 pass 20: only the start of the frame is in this buffer; len, its
	 * RxFrameSize, is enough to tell a frame header apart
	 */
	if (rs2 & AC_AMSDUX_RS2_AMSDU)
		ac_amsdu_gap(ac, m, AC_AMSDUX_AB_LOST, AC_AMSDUX_LOST_GIANT,
			     hdr, len);
	else
		ac_amsdu_gap(ac, m, AC_AMSDUX_AB_UNMARKED, AC_AMSDUX_UNM_N,
			     hdr, len);
	if (m->s.logged_giant >= 8)
		return;
	m->s.logged_giant++;
	ac_info(ac, "J9-38-A8: frame longer than a buffer: RxFrameSize %u, RxStatus1 %04x, RxStatus2 %04x (mark %u, position %u), PhyRxStatus_0 %04x; frame control %02x%02x, QoS control %s%02x%02x (bit 7 %s)\n",
		len, rs1, rs2, rs2 & 1, (rs2 >> 1) & 3,
		get_unaligned_le16(hdr + AC_AMSDUX_PRS0), fr[0], fr[1],
		q >= 0 ? "" : "(none) ", q >= 0 ? fr[q] : 0,
		q >= 0 ? fr[q + 1] : 0,
		q >= 0 ? ((fr[q] & 0x80) ? "set: A-MSDU not cut" : "0") : "-");
}

/* An unmarked frame: §3.3 point 6 (A2), and §3.7 (A-MSDU in one buffer) */
void brcms_ac_amsdu_other(struct brcms_ac *ac, const u8 *hdr, unsigned int len)
{
	struct brcms_ac_amsdu *m = ac->amsdu;
	u16 rs1 = get_unaligned_le16(hdr + AC_AMSDUX_RS1);
	unsigned int pad = (rs1 & AC_AMSDUX_RS1_PBPRES) ? 2 : 0;
	const u8 *fr = hdr + AC_AMSDUX_RXH + pad + AC_AMSDUX_PLCP;
	int q;

	if (!m)
		return;
	if (m->x.open)
		ac_amsdu_gap(ac, m, AC_AMSDUX_AB_UNMARKED, AC_AMSDUX_UNM_N,
			     hdr, len);
	else
		ac_amsdu_purge(m);
	/* J9 pass 21: with MCTL_KEEPBADFCS, a bad frame is not looked into */
	if (rs1 & AC_AMSDUX_RS1_FCSERR)
		return;
	if (len < pad + AC_AMSDUX_PLCP + 2)
		return;
	q = brcms_ac_amsdux_qos_off(fr, len - pad - AC_AMSDUX_PLCP);
	if (q >= 0 && (fr[q] & 0x80))
		m->s.whole++;
	/* J9 pass 20: QoS data from a peer, sent again or not */
	if (q >= 0 && len >= pad + AC_AMSDUX_PLCP + 24) {
		m->s.plain_qos++;
		if (fr[1] & 0x08)
			m->s.plain_retry++;
	}
}

static void ac_amsdu_log_piece(struct brcms_ac *ac, struct brcms_ac_amsdu *m,
			       const u8 *hdr, unsigned int len)
{
	u16 rs1 = get_unaligned_le16(hdr + AC_AMSDUX_RS1);
	u16 rs2 = get_unaligned_le16(hdr + AC_AMSDUX_RS2);
	unsigned int pos = (rs2 >> 1) & 3, n;

	if (m->s.logged[pos] >= ac_amsdu_log)
		return;
	m->s.logged[pos]++;
	n = min(len, 32u);
	ac_info(ac, "J9-38-A1: piece %u of position %u (%s): RxFrameSize %u, RxStatus1 %04x (pad %u, bits 4:3 %u, slot %u), RxStatus2 %04x, PhyRxStatus_0 %04x, RxChan %04x; %u bytes after the header: %*ph\n",
		m->s.logged[pos], pos,
		pos == 1 ? "first" : pos == 0 ? "middle" : pos == 2 ? "last" : "alone",
		len, rs1, !!(rs1 & AC_AMSDUX_RS1_PBPRES), (rs1 >> 3) & 3,
		(rs1 & AC_AMSDUX_RS1_SLOT) >> 5, rs2,
		get_unaligned_le16(hdr + AC_AMSDUX_PRS0),
		get_unaligned_le16(hdr + AC_AMSDUX_CHAN), n, n,
		hdr + AC_AMSDUX_RXH);
}

static void ac_amsdu_log_done(struct brcms_ac *ac, struct brcms_ac_amsdu *m,
			      const u8 *hdr)
{
	struct brcms_ac_amsdux *x = &m->x;

	if (m->s.logged_done >= ac_amsdu_log)
		return;
	m->s.logged_done++;
	ac_info(ac, "J9-38-A6: A-MSDU %u: %u pieces, %u bytes, %s, header length %u; lengths off the rule %u; CRC %08x, FCS %08x: %s\n",
		m->s.logged_done, x->n, x->len,
		x->prot ? "protected" : "clear", x->hdrlen, x->len_bad,
		x->crc_val, x->fcs,
		x->crc_ok < 0 ? "not computed" : x->crc_ok ? "equal" : "DIFFER");
	if (m->s.logged_done <= 8)
		ac_info(ac, "J9-38-A7: A-MSDU %u: first header %*ph; last header %*ph\n",
			m->s.logged_done, AC_AMSDUX_RXH, x->rxh0,
			AC_AMSDUX_RXH, hdr);
}

/*
 * J9 pass 30, C1: a complete A-MSDU whose pieces are not of one MPDU is
 * refused, nothing goes up; the first four of each start logged (addresses
 * and fields of the receive headers, no byte of the frame body)
 */
static bool ac_amsdu_chim(struct brcms_ac *ac, struct brcms_ac_amsdu *m)
{
	const struct brcms_ac_amsdux_chrec *r = &m->x.ch;

	if (likely(!m->x.chim))
		return false;
	m->s.drop_chim++;
	if (m->s.logged_ch >= 4)
		return true;
	m->s.logged_ch++;
	ac_warn(ac, "J9-P30-C1: A-MSDU %u refused, pieces of more than one MPDU (%s%s%s): from %pM sequence %u, %u pieces, first cause at piece %u: index %u awaited, %u read; RxStatus1 first %04x, that piece %04x; RxChan first %04x, that piece %04x\n",
		m->s.logged_ch,
		(r->chim & BIT(AC_AMSDUX_CH_IDX)) ? "index " : "",
		(r->chim & BIT(AC_AMSDUX_CH_KEY)) ? "key " : "",
		(r->chim & BIT(AC_AMSDUX_CH_CHAN)) ? "channel" : "",
		r->ta, r->seq >> 4, r->n, r->piece, r->idx_exp, r->idx_got,
		r->rs1_first, r->rs1_piece, r->chan_first, r->chan_piece);
	return true;
}

/* Stage 2: the rebuilt MPDU goes up with the status of the last header */
static void ac_amsdu_up(struct brcms_ac *ac, struct brcms_ac_amsdu *m,
			u8 *hdr)
{
	struct brcms_ac_amsdux *x = &m->x;
	u16 chan = get_unaligned_le16(hdr + AC_AMSDUX_CHAN);
	u16 rs1 = get_unaligned_le16(hdr + AC_AMSDUX_RS1);
	struct sk_buff *skb;

	if (ac_amsdu_chim(ac, m))	/* J9 pass 30, C1 */
		return;
	if (!x->valid || m->blen != x->len) {
		m->s.drop_invalid++;
		return;
	}
	if ((chan & 0xff) != AC_CS_CHAN(ac->chanspec) ||
	    !!(chan & AC_CS_BAND_MASK) != !ac->band_2g) {
		m->s.drop_stale++;
		ac->st.rx_stale++;
		return;
	}
	if (x->prot && !(rs1 & AC_AMSDUX_RS1_DECATMPT)) {
		m->s.drop_nodec++;	/* §3.5 step 1, §3.12 point 4 */
		return;
	}
	if (x->prot && (rs1 & AC_AMSDUX_RS1_DECERR)) {
		m->s.drop_mic++;	/* §3.5 step 2 */
		return;
	}
	skb = dev_alloc_skb(m->blen);
	if (!skb) {
		m->s.drop_other++;
		ac->st.rx_drop++;
		return;
	}
	skb_put_data(skb, m->buf, m->blen);
	switch (brcms_ac_rx_up(ac, hdr, x->plcp, skb, true)) {
	case AC_RXUP_OK:
		m->s.up++;
		break;
	case AC_RXUP_NODEC:
		m->s.drop_nodec++;
		break;
	case AC_RXUP_MIC:
		m->s.drop_mic++;
		break;
	default:
		m->s.drop_other++;
	}
}

/*
 * Stage 4: the skb of the subframe of the piece just kept, queued. One copy
 * from the DMA buffer, the MSDU put at 0 modulo 4 (its IP header too, once
 * mac80211 has put the Ethernet header in place of the 802.11 one and of
 * the LLC/SNAP header); with ac_rx_zc = 2 (slot >= 0), no copy: the DMA
 * buffer leaves the ring and the header is written in front of the MSDU,
 * over the receive header and the sub-header (at least 54 bytes there, 44
 * at most needed).
 */
static void ac_amsdu_sub(struct brcms_ac *ac, struct brcms_ac_amsdu *m,
			 u8 *hdr, int slot)
{
	struct brcms_ac_amsdux *x = &m->x;
	const u8 *sub = hdr + x->sub_off;
	unsigned int hl, l = x->sub_len;
	u8 wh[AC_AMSDUX_WHMAX];
	struct sk_buff *skb;

	if (!x->sub_fits)
		return;		/* A4 broken: the A-MSDU is refused at its end */
	hl = brcms_ac_amsdux_subhdr(x, sub, wh);
	if (!hl) {
		m->s.sub_sa++;
		m->cur_sa++;		/* J9 pass 20: counted by its end */
		if (m->s.logged_sa < READ_ONCE(ac_amsdu_ab_log)) {
			u16 rs1 = get_unaligned_le16(hdr + AC_AMSDUX_RS1);
			u16 rs2 = get_unaligned_le16(hdr + AC_AMSDUX_RS2);

			m->s.logged_sa++;
			ac_info(ac, "J9-P20-A2: subframe %u of an A-MSDU from %pM (sequence %u, piece %u, position %u): source %pM, destination %pM, length %u; sub-header at %u of RxFrameSize %u (pad %u), RxStatus1 %04x, RxStatus2 %04x, PhyRxStatus_0 %04x; 16 bytes before it %16ph\n",
				m->s.logged_sa, x->ta, x->seq >> 4, x->n,
				(rs2 >> 1) & 3, sub + 6, sub, l, x->sub_off,
				get_unaligned_le16(hdr),
				(rs1 & AC_AMSDUX_RS1_PBPRES) ? 2 : 0, rs1, rs2,
				get_unaligned_le16(hdr + AC_AMSDUX_PRS0),
				sub - 16);
		}
		return;
	}
	/*
	 * J9 pass 23 (ac_rx_zc = 4): the 802.11 header built here and the
	 * headers of the MSDU into a head, the rest of the MSDU left in the
	 * page as a fragment: nothing written into the page. NULL (not an IP
	 * datagram, no head): copied below, the page left on the slot.
	 */
	if (slot >= 0 && ac->rxpool.frag && ac->rxpool.va[slot]) {
		skb = brcms_ac_rxpool_frag(ac, slot, wh, hl, sub + 14, l);
		if (skb)
			m->s.sub_taken++;
	} else {
		/* J9 pass 15: NULL (pool page, build_skb failed): copied below */
		skb = slot >= 0 ? brcms_ac_rx_zc_skb(ac, slot) : NULL;
		if (skb) {
			skb_put(skb, x->sub_off + 14 + l);
			skb_pull(skb, x->sub_off + 14);
			memcpy(skb_push(skb, hl), wh, hl);
			m->s.sub_taken++;
		}
	}
	if (!skb) {
		skb = dev_alloc_skb(hl + l + 3);
		if (!skb) {
			m->s.sub_nomem++;
			ac->st.rx_drop++;
			return;
		}
		skb_reserve(skb, (4 - (hl & 3)) & 3);
		skb_put_data(skb, wh, hl);
		skb_put_data(skb, sub + 14, l);
	}
	__skb_queue_tail(&m->q, skb);
}

/*
 * Stage 4: the last piece is in; hdr: its receive header. The same checks
 * as ac_amsdu_up, the receive status worked out once on the first subframe
 * (rate from the PLCP of the first piece, the rest from hdr), then each
 * subframe goes up with a copy of it.
 */
static void ac_amsdu_up_split(struct brcms_ac *ac, struct brcms_ac_amsdu *m,
			      u8 *hdr)
{
	struct brcms_ac_amsdux *x = &m->x;
	u16 chan = get_unaligned_le16(hdr + AC_AMSDUX_CHAN);
	u16 rs1 = get_unaligned_le16(hdr + AC_AMSDUX_RS1);
	struct ieee80211_rx_status rx, *st;
	struct sk_buff *skb;
	unsigned int n = 0, tid;

	if (ac_amsdu_chim(ac, m))	/* J9 pass 30, C1 */
		goto purge;
	if (!x->valid) {
		m->s.drop_invalid++;
		goto purge;
	}
	if ((chan & 0xff) != AC_CS_CHAN(ac->chanspec) ||
	    !!(chan & AC_CS_BAND_MASK) != !ac->band_2g) {
		m->s.drop_stale++;
		ac->st.rx_stale++;
		goto purge;
	}
	if (x->prot && !(rs1 & AC_AMSDUX_RS1_DECATMPT)) {
		m->s.drop_nodec++;
		goto purge;
	}
	if (x->prot && (rs1 & AC_AMSDUX_RS1_DECERR)) {
		m->s.drop_mic++;
		goto purge;
	}
	skb = skb_peek(&m->q);
	if (!skb) {
		m->s.split_none++;
		return;
	}
	switch (brcms_ac_rx_stat(ac, hdr, x->plcp, skb, true)) {
	case AC_RXUP_OK:
		break;
	case AC_RXUP_NODEC:
		m->s.drop_nodec++;
		goto purge;
	case AC_RXUP_MIC:
		m->s.drop_mic++;
		goto purge;
	default:
		m->s.drop_other++;
		goto purge;
	}
	rx = *IEEE80211_SKB_RXCB(skb);
	if (x->prot) {
		/* RX_FLAG_DECRYPTED, for a slot the driver filled (rx_stat) */
		unsigned int s = AC_RXS_SECKINDX(rs1);
		const void *key;

		if (s >= AC_KEY_NSLOT) {	/* rx_stat refuses it already */
			m->s.drop_nodec++;
			goto purge;
		}
		key = READ_ONCE(ac->keys[s].conf);
		if (m->pn_key[s] != key) {	/* a new key in the slot */
			m->pn_key[s] = key;
			memset(m->pn_last[s], 0, sizeof(m->pn_last[s]));
		}
		/*
		 * J9 pass 30: the TID is 4 bits; an A-MSDU of TID 8 or more
		 * is rebuilt, never split (ac_amsdux.c): a defence only
		 */
		tid = brcms_ac_amsdux_tid(x);
		if (tid >= ARRAY_SIZE(m->pn_last[s])) {
			m->s.drop_tid++;
			goto purge;
		}
		if (!brcms_ac_amsdux_pn_check(&m->pn_last[s][tid],
					      brcms_ac_amsdux_pn(x))) {
			m->s.drop_pn++;
			goto purge;
		}
		rx.flag |= RX_FLAG_MIC_STRIPPED;	/* left out of the last */
	}
	while ((skb = __skb_dequeue(&m->q))) {
		st = IEEE80211_SKB_RXCB(skb);
		*st = rx;
		if (n)
			st->flag |= RX_FLAG_ALLOW_SAME_PN;
		if (!skb_queue_empty(&m->q))
			st->flag |= RX_FLAG_AMSDU_MORE;
		brcms_ac_rx_hand(ac, skb);
		n++;
	}
	m->s.split_up++;
	m->s.sub_up += n;
	m->s.sa_up += m->cur_sa;	/* J9 pass 20 */
	m->cur_sa = 0;
	return;
purge:
	ac_amsdu_purge(m);
}

/*
 * A marked buffer (bit 0 of RxStatus2); hdr: its receive header, len:
 * RxFrameSize, synchronised; slot >= 0 with ac_rx_zc = 2. Never handed over
 * by itself: its bytes are copied (stage 2), its buffer stays in the ring;
 * at stage 4 it may become the skb of its subframe.
 */
void brcms_ac_amsdu_piece(struct brcms_ac *ac, u8 *hdr, unsigned int len,
			  int slot)
{
	struct brcms_ac_amsdu *m = ac->amsdu;
	struct brcms_ac_rxp *p = &ac->rxp;
	u8 rxh[AC_AMSDUX_RXH] __aligned(4);
	unsigned int off, n;
	u64 t = 0, mac = 0;
	u32 ab0;
	int r;

	ac->st.rx_amsdu++;
	if (!m)
		return;
	if (brcms_ac_rx_prof()) {	/* time of the assembly, per A-MSDU */
		t = ktime_get_ns();
		mac = p->mac_ns;
	}
	ac_amsdu_log_piece(ac, m, hdr, len);
	ab0 = m->x.c.ab_total;		/* J9 pass 20 */
	r = brcms_ac_amsdux_piece(&m->x, hdr, len, &off, &n);
	ac_amsdu_ab_note(ac, m, ab0);
	if (r == AC_AMSDUX_DROP) {
		ac_amsdu_purge(m);	/* nothing open is left */
		goto out;
	}
	if (m->x.n == 1)		/* a new A-MSDU: the last one is gone */
		ac_amsdu_purge(m);
	if (m->x.split) {
		/*
		 * With ac_rx_zc = 2 the 802.11 header goes over the receive
		 * header, which the end of the A-MSDU still reads: a copy.
		 */
		if (slot >= 0) {
			memcpy(rxh, hdr, sizeof(rxh));
			ac_amsdu_sub(ac, m, hdr, slot);
			hdr = rxh;
		} else {
			ac_amsdu_sub(ac, m, hdr, slot);
		}
	} else if (m->mode >= 2) {
		if (m->x.n == 1)
			m->blen = 0;
		/* the bound of ac_amsdux.c keeps blen + n within the buffer */
		if (m->blen + n <= AC_AMSDU_CAP) {
			memcpy(m->buf + m->blen, hdr + off, n);
			m->blen += n;
		}
	}
	if (r != AC_AMSDUX_DONE)
		goto out;
	ac_amsdu_log_done(ac, m, hdr);
	if (m->x.split)
		ac_amsdu_up_split(ac, m, hdr);
	else if (m->mode >= 2)
		ac_amsdu_up(ac, m, hdr);
out:
	if (!t)
		return;
	p->amsdu_ns += ktime_get_ns() - t;
	p->amsdu_mac_ns += p->mac_ns - mac;
	p->amsdu_pieces++;
	if (r == AC_AMSDUX_DONE)
		p->amsdu_n++;
}

void brcms_ac_amsdu_stats(struct brcms_ac *ac)
{
	struct brcms_ac_amsdu *m = ac->amsdu;
	struct brcms_ac_amsdux_cnt *c;

	if (!m)
		return;
	c = &m->x.c;
	ac_info(ac, "J9-38: stage %u: pieces first/middle/last/alone %u/%u/%u/%u (2-byte pad %u/%u/%u/%u); complete %u (alone %u, protected %u, largest %u pieces, %u bytes); refused first pieces %u (format %u, address 2 %u, short %u); bad runs %u; abandoned: %s %u, %s %u, %s %u, %s %u, %s %u, %s %u; marked dropped first: pad %u, PLCP %u, FCS %u, short %u, zero length %u\n",
		m->mode, c->pieces[1], c->pieces[0], c->pieces[2], c->pieces[3],
		c->pbpres[1], c->pbpres[0], c->pbpres[2], c->pbpres[3],
		c->done, c->done_alone, c->prot, c->max_n, c->max_len,
		c->miss_open, c->bad_fmt, c->bad_addr, c->short_fr, c->bad_seq,
		brcms_ac_amsdux_ab_name[0], c->abandon[0],
		brcms_ac_amsdux_ab_name[1], c->abandon[1],
		brcms_ac_amsdux_ab_name[2], c->abandon[2],
		brcms_ac_amsdux_ab_name[3], c->abandon[3],
		brcms_ac_amsdux_ab_name[4], c->abandon[4],
		brcms_ac_amsdux_ab_name[5], c->abandon[5],
		c->lost_pad, c->lost_plcp, c->lost_fcs, c->lost_short, m->s.zero);
	ac_info(ac, "J9-38: lengths off the rule (A4) first/middle/last/alone %u/%u/%u/%u; CRC against FCS (A6): bit 3 at 0 equal %u, DIFFER %u; bit 3 at 1 equal %u, differ %u; not computed %u; last piece bits 4:3 = 0/1/2/3: %u/%u/%u/%u (B3); A7 over %u: RxChan differs %u, PhyRxStatus differs %u, PHY valid on first %u, on last %u, decryption bits on first %u, key slot differs %u, RxTSFTime differs %u\n",
		c->len_bad[1], c->len_bad[0], c->len_bad[2], c->len_bad[3],
		c->crc_clear_ok, c->crc_clear_bad, c->crc_dec_ok, c->crc_dec_bad,
		c->crc_skip, c->dec[0], c->dec[1], c->dec[2], c->dec[3],
		c->a7_n, c->a7_chan, c->a7_prs, c->a7_phy_first, c->a7_phy_last,
		c->a7_dec_first, c->a7_slot, c->a7_tsf);
	ac_info(ac, "J9-38: to mac80211 %u; dropped: checks %u, other channel %u, protected not decrypted %u, MIC %u, other %u; unmarked QoS data with bit 7 (whole in one buffer) %u; longer than a buffer (A8) %u (marked %u, unmarked A-MSDU %u)\n",
		m->s.up, m->s.drop_invalid, m->s.drop_stale, m->s.drop_nodec,
		m->s.drop_mic, m->s.drop_other, m->s.whole, m->s.giants,
		m->s.giants_marked, m->s.giants_amsdu);
	/* J9 pass 30: C1, refused at the close (0 awaited) */
	ac_info(ac, "J9-P30-C: A-MSDUs of pieces of more than one MPDU %u (%s %u, %s %u, %s %u), refused before mac80211 %u\n",
		c->chim_total,
		brcms_ac_amsdux_ch_name[AC_AMSDUX_CH_IDX], c->chim[AC_AMSDUX_CH_IDX],
		brcms_ac_amsdux_ch_name[AC_AMSDUX_CH_KEY], c->chim[AC_AMSDUX_CH_KEY],
		brcms_ac_amsdux_ch_name[AC_AMSDUX_CH_CHAN], c->chim[AC_AMSDUX_CH_CHAN],
		m->s.drop_chim);
	/* J9 pass 20: why the A-MSDUs were abandoned, and who sends again */
	ac_info(ac, "J9-P20-A: abandoned while receiving %u: %s %u (new first: same sequence %u, next %u, other %u); %s %u (%s %u, %s %u, %s %u, %s %u, %s %u, %s %u); %s %u (%s %u, of which same sequence %u; %s %u; %s %u; %s %u); %s %u; %s %u; %s %u; pieces kept 1/2/3+ %u/%u/%u; after the first piece <100 us/<1 ms/<10 ms/more %u/%u/%u/%u; retry bit: A-MSDUs opened %u of %u, complete %u of %u, complete not after the newest of their TID %u; unmarked QoS data %u of %u\n",
		c->ab_total,
		brcms_ac_amsdux_ab_name[AC_AMSDUX_AB_SEQ], c->abandon[AC_AMSDUX_AB_SEQ],
		c->ab_seq_same, c->ab_seq_next, c->ab_seq_other,
		brcms_ac_amsdux_ab_name[AC_AMSDUX_AB_LOST], c->abandon[AC_AMSDUX_AB_LOST],
		brcms_ac_amsdux_lost_name[0], c->ab_lost[0],
		brcms_ac_amsdux_lost_name[1], c->ab_lost[1],
		brcms_ac_amsdux_lost_name[2], c->ab_lost[2],
		brcms_ac_amsdux_lost_name[3], c->ab_lost[3],
		brcms_ac_amsdux_lost_name[4], c->ab_lost[4],
		brcms_ac_amsdux_lost_name[5], c->ab_lost[5],
		brcms_ac_amsdux_ab_name[AC_AMSDUX_AB_UNMARKED],
		c->abandon[AC_AMSDUX_AB_UNMARKED],
		brcms_ac_amsdux_unm_name[0], c->ab_unm[0], c->ab_unm_samesn,
		brcms_ac_amsdux_unm_name[1], c->ab_unm[1],
		brcms_ac_amsdux_unm_name[2], c->ab_unm[2],
		brcms_ac_amsdux_unm_name[3], c->ab_unm[3],
		brcms_ac_amsdux_ab_name[AC_AMSDUX_AB_SHORT], c->abandon[AC_AMSDUX_AB_SHORT],
		brcms_ac_amsdux_ab_name[AC_AMSDUX_AB_LONG], c->abandon[AC_AMSDUX_AB_LONG],
		brcms_ac_amsdux_ab_name[AC_AMSDUX_AB_STOP], c->abandon[AC_AMSDUX_AB_STOP],
		c->ab_n[0], c->ab_n[1], c->ab_n[2],
		c->ab_dt[0], c->ab_dt[1], c->ab_dt[2], c->ab_dt[3],
		c->open_retry, c->pieces[1] + c->pieces[3], c->done_retry,
		c->done, c->done_old, m->s.plain_retry, m->s.plain_qos);
	ac_p21_stats(ac, m);		/* J9 pass 21 */
	if (m->mode < 4)
		return;
	ac_info(ac, "J9-P20-A: subframes dropped, source not address 2: %u in A-MSDUs handed over (acknowledged and lost), %u in A-MSDUs given up\n",
		m->s.sa_up, m->s.sa_ab);
	ac_info(ac, "J9-38b: split %u A-MSDUs opened (rebuilt instead: DS bits %u, group address 1 %u, fragment %u, TID 8 to 15 %u, protected without ac_rx_fast %u; refused, first DA is LLC/SNAP %u), %u handed over in %u subframes; subframes dropped: source not address 2 %u, no memory %u, freed with an abandoned A-MSDU %u, longer than their piece %u; complete without a subframe %u; dropped, same packet number as the newest split %u, TID 8 to 15 at the packet number check %u; DMA buffers taken as subframes %u\n",
		c->split, c->nosplit_ds, c->nosplit_group, c->nosplit_frag,
		c->nosplit_tid, c->nosplit_prot,
		c->attack, m->s.split_up, m->s.sub_up, m->s.sub_sa,
		m->s.sub_nomem, m->s.sub_freed, c->sub_misfit, m->s.split_none,
		m->s.drop_pn, m->s.drop_tid, m->s.sub_taken);
}
