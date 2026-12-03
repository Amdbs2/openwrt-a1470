/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the receive statistics by rate and by
 * chain. No kernel call, so that hosttest/rxstat.c builds
 * ac_rxstx.c on the PC.
 *
 * Measure only: the MPDUs received, good and with a bad FCS (kept by
 * MCTL_KEEPBADFCS, never handed to mac80211), counted by rate, by place in
 * the aggregate, with the RSSI of each chain. What is read, all from the
 * receive header and the PLCP, never a register:
 *
 *  - rate (clean-room spec 11 §3.7): PhyRxStatus_0 bits 1:0 give the format, the six
 *    bytes of PLCP give the rate (HT-SIG, VHT-SIG-A). The MPDUs after the
 *    first of an aggregate have the first three bytes of PLCP at zero: they
 *    take the rate of the first MPDU of their PPDU, when it was seen (the
 *    first of the PPDU had a PLCP and the PPDU was not closed since); else
 *    the rate is unknown and the MPDU is counted apart. A buffer whose
 *    PhyRxStatus_0 has one of the bits 0x0310 (rate not handled, PLCP
 *    invalid) is counted apart too.
 *  - place in the aggregate: first = a PLCP that is not null (HT, VHT);
 *    last = RxStatus2 bit 8, "PHY status valid", which the microcode sets on
 *    the MPDU that closes the reception of the PPDU only (clean-room spec 38b §1.4);
 *    both = alone; neither = middle. The rank of the MPDU in its PPDU
 *    counts the MPDUs seen since its first (0 for the first).
 *  - RSSI of each chain (clean-room spec 12 §3.10): valid on the MPDU that closes the
 *    PPDU only (bit 8). It is the RSSI of the whole PPDU: it is given to
 *    every MPDU of the PPDU seen before, good and bad, in its cell. MPDUs
 *    of a PPDU whose closing MPDU never came have no RSSI.
 *  - A-MSDU cut by the microcode (clean-room spec 38b): an MPDU is the buffers from a
 *    first piece (position 1) to the last one (position 2), or a piece
 *    alone (3), or an unmarked buffer. The rate and the header come from
 *    the first piece; the FCS verdict (RxStatus1 bit 0) and bit 8 from the
 *    last one. A first piece that comes while an MPDU is still open ends
 *    that MPDU unfinished, counted apart; a middle or last piece with no
 *    open MPDU too.
 *
 * Only the MPDUs whose 802.11 header the caller judged "data from an
 * associated station" go into the cells; for a bad MPDU the header itself
 * may be wrong: those not judged so are counted apart, by verdict.
 *
 * The state is touched by the consumer of the receive ring only; the
 * statistics read it from the watchdog, unlocked: differences against a
 * copy (brcms_ac_rxstx_diff), so that no one but the consumer writes it.
 */
#ifndef AC_RXSTX_H
#define AC_RXSTX_H

#include <linux/types.h>

#define AC_RXSTX_NCHAIN		3
#define AC_RXSTX_NCELL		40	/* rates followed between two resets */

/* Key of a cell (one rate): fields of brcms_ac_rxstx_key() */
#define AC_RXSTX_K_FT(k)	((k) & 3)		/* PhyRxStatus_0 1:0 */
#define AC_RXSTX_K_MCS(k)	(((k) >> 2) & 0x7f)	/* or legacy code */
#define AC_RXSTX_K_NSS(k)	((((k) >> 9) & 3) + 1)
#define AC_RXSTX_K_BW(k)	(((k) >> 11) & 3)	/* 0 20, 1 40, 2 80 MHz */
#define AC_RXSTX_K_SGI		(1u << 13)
#define AC_RXSTX_K_LDPC		(1u << 14)
#define AC_RXSTX_K_STBC		(1u << 15)

#define AC_RXSTX_FT_CCK		0
#define AC_RXSTX_FT_OFDM	1
#define AC_RXSTX_FT_HT		2
#define AC_RXSTX_FT_VHT		3

/* Place of an MPDU in its PPDU */
enum {
	AC_RXSTX_P_FIRST = 0,
	AC_RXSTX_P_MIDDLE,
	AC_RXSTX_P_LAST,
	AC_RXSTX_P_ALONE,
	AC_RXSTX_P_N,
};

/* Rank of an MPDU in its PPDU: 0, 1, 2-3, 4-7, 8-15, 16-31, 32-63, 64+ */
#define AC_RXSTX_NRANK		8

/* One rate; index 0 good, 1 bad FCS */
struct brcms_ac_rxstx_cell {
	u32 key;
	u32 n[2];			/* MPDUs */
	u32 pos[2][AC_RXSTX_P_N];	/* by place */
	u32 rs_n[2];			/* MPDUs given the RSSI of their PPDU */
	s64 rs_sum[2][AC_RXSTX_NCHAIN];	/* sum of the chain RSSI, dBm */
};

/* Counters outside the cells (diffs as an array) */
enum {
	AC_RXSTX_C_GOOD = 0,	/* MPDUs in the cells, good */
	AC_RXSTX_C_BAD,		/* MPDUs in the cells, bad FCS */
	AC_RXSTX_C_PLCPBAD_G,	/* PhyRxStatus_0 0x0310, good FCS */
	AC_RXSTX_C_PLCPBAD_B,	/* same, bad FCS */
	AC_RXSTX_C_NORATE_G,	/* null PLCP, start of the PPDU not seen */
	AC_RXSTX_C_NORATE_B,
	AC_RXSTX_C_SHORT_G,	/* no room for a PLCP in the buffer */
	AC_RXSTX_C_SHORT_B,
	AC_RXSTX_C_NOTSTA_G,	/* header not data from an associated station */
	AC_RXSTX_C_NOTSTA_B,
	AC_RXSTX_C_FULL_G,	/* no cell left for the rate */
	AC_RXSTX_C_FULL_B,
	AC_RXSTX_C_NOEND,	/* A-MSDU MPDU opened, its last piece never came */
	AC_RXSTX_C_ORPHAN,	/* middle or last piece with no MPDU open */
	AC_RXSTX_C_PPDU,	/* PPDUs closed (bit 8 seen) */
	AC_RXSTX_C_PPDU_LOST,	/* PPDUs opened again before their close */
	AC_RXSTX_C_RS_LOST_G,	/* cell MPDUs that never got an RSSI, good */
	AC_RXSTX_C_RS_LOST_B,
	AC_RXSTX_C_RANK_G,	/* + AC_RXSTX_NRANK: rank of the good ones */
	AC_RXSTX_C_RANK_B = AC_RXSTX_C_RANK_G + AC_RXSTX_NRANK,
	AC_RXSTX_C_N = AC_RXSTX_C_RANK_B + AC_RXSTX_NRANK,
};

struct brcms_ac_rxstx {
	struct brcms_ac_rxstx_cell cell[AC_RXSTX_NCELL];
	u32 ncell;
	u32 c[AC_RXSTX_C_N];
	/* PPDU in progress: its first MPDU seen, its close not yet */
	bool agg_open;
	u32 agg_key;
	u32 agg_rank;		/* MPDUs seen in it so far */
	/* MPDUs of the PPDU in progress waiting for its RSSI, in cell pend_i */
	int pend_i;
	u32 pend[2];
	/* A-MSDU MPDU open (first piece seen) */
	bool mp_open;
	u8 mp_kind;
	bool mp_first, mp_sta;
	u32 mp_key, mp_rank;
};

/* One buffer of the receive ring, as the caller read it */
struct brcms_ac_rxstx_in {
	u16 prs0, rs1, rs2;	/* PhyRxStatus_0, RxStatus1, RxStatus2 */
	/*
	 * The six bytes of PLCP, NULL when the buffer has none (a middle or
	 * last piece) or is too short to hold it
	 */
	const u8 *plcp;
	/*
	 * For a buffer that starts an MPDU (unmarked, first or alone piece):
	 * the 802.11 header is a data frame from an associated station
	 */
	bool sta;
	/* RSSI of each chain (clean-room spec 12 §3.10), read when bit 8 of rs2 is set */
	s8 pwr[AC_RXSTX_NCHAIN];
};

#define AC_RXSTX_RS1_FCSERR	0x0001
#define AC_RXSTX_RS2_AMSDU	0x0001
#define AC_RXSTX_RS2_PHYVALID	0x0100
#define AC_RXSTX_PRS0_BAD	0x0310

void brcms_ac_rxstx_reset(struct brcms_ac_rxstx *s);

/*
 * The ring starts again (core init, warm restart): the open MPDU and PPDU
 * are gone, the MPDUs waiting for an RSSI counted without; cells kept
 */
void brcms_ac_rxstx_break(struct brcms_ac_rxstx *s);

/*
 * A buffer starts or continues an MPDU that the caller must look into
 * (header, station): true for an unmarked buffer, a first or an alone piece
 */
bool brcms_ac_rxstx_starts(u16 rs2);

/* Key of the rate of a PLCP that is not null, ft = PhyRxStatus_0 1:0 */
u32 brcms_ac_rxstx_key(unsigned int ft, const u8 *plcp);

/* Three bytes of PLCP at zero: an MPDU after the first of its aggregate */
bool brcms_ac_rxstx_null_plcp(const u8 *plcp);

/* Bucket of a rank */
unsigned int brcms_ac_rxstx_rank(u32 rank);

void brcms_ac_rxstx_buf(struct brcms_ac_rxstx *s,
			const struct brcms_ac_rxstx_in *in);

/* d = now - prev, cell by cell (prev may have fewer cells: zeros) */
void brcms_ac_rxstx_diff(const struct brcms_ac_rxstx *now,
			 const struct brcms_ac_rxstx *prev,
			 struct brcms_ac_rxstx *d);

/* "VHT MCS 9 2ss 80 MHz SGI LDPC" */
int brcms_ac_rxstx_key_str(u32 key, char *s, size_t n);

/*
 * Mean of sum over n, tenths, as "-47.3" (n = 0: "-"); the chains of mask
 * only, separated by '/'
 */
int brcms_ac_rxstx_mean_str(const s64 *sum, u32 n, unsigned int mask,
			    char *s, size_t len);

/* Share of bad over good + bad, in hundredths of a percent */
u32 brcms_ac_rxstx_bad_bp(u32 good, u32 bad);

#endif
