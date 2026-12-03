/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the A-MSDU reception
 * (clean-room spec 38): one assembly per radio (§3.3), checks of
 * the first piece, of the positions and of the lengths (§3.1, §3.3, A2 to
 * A5), CRC-32 of the rebuilt MPDU against the FCS of the last piece (A6),
 * comparison of the receive headers of the first and of the last piece
 * (A7). Plain C without kernel calls but crc32_le, so that hosttest/amsdu.c
 * builds it on the PC.
 *
 * With split_on, an A-MSDU sent to
 * the DS (ToDS alone, unicast address 1, not a fragment) is handed over
 * subframe by subframe, each as an 802.11 frame of its own: the header of
 * the first piece (CCMP header included) with bit 7 of the QoS control at 0
 * and the destination of the subframe as address 3, then the MSDU. Any
 * other A-MSDU is still rebuilt as one MPDU.
 */

#ifndef BRCMS_AC_AMSDUX_H
#define BRCMS_AC_AMSDUX_H

#include <linux/types.h>

#define AC_AMSDUX_RXH		40	/* receive header of each piece (§1.1) */
#define AC_AMSDUX_PLCP		6
#define AC_AMSDUX_MAXN		100	/* pieces of one A-MSDU (§3.6 point 3) */

/* Receive header (clean-room spec 11 §4.1) */
#define AC_AMSDUX_PRS0		0x04
#define AC_AMSDUX_RS1		0x10
#define AC_AMSDUX_RS2		0x12
#define AC_AMSDUX_TSF		0x14
#define AC_AMSDUX_CHAN		0x16

#define AC_AMSDUX_RS1_FCSERR	0x0001
#define AC_AMSDUX_RS1_PBPRES	0x0004
#define AC_AMSDUX_RS1_DECATMPT	0x0008
#define AC_AMSDUX_RS1_DECERR	0x0010
#define AC_AMSDUX_RS1_SLOT	0x07e0	/* bits 10:5, key slot (clean-room spec 35) */
#define AC_AMSDUX_RS2_AMSDU	0x0001
#define AC_AMSDUX_RS2_PHYVALID	0x0100
#define AC_AMSDUX_PRS0_BAD	0x0310

/* Position, bits 2:1 of RxStatus2 (§1.1) */
enum {
	AC_AMSDUX_MID = 0,
	AC_AMSDUX_FIRST = 1,
	AC_AMSDUX_LAST = 2,
	AC_AMSDUX_ALONE = 3,
};

/* Verdict on one piece */
enum {
	AC_AMSDUX_DROP,		/* not kept (counted) */
	AC_AMSDUX_MORE,		/* kept, the A-MSDU goes on */
	AC_AMSDUX_DONE,		/* kept, the A-MSDU is complete */
};

/* Why an open A-MSDU is abandoned */
enum {
	AC_AMSDUX_AB_SEQ,	/* a first piece came while one was open */
	AC_AMSDUX_AB_UNMARKED,	/* a buffer without the mark came (A2) */
	AC_AMSDUX_AB_LOST,	/* a marked buffer was dropped before the assembly */
	AC_AMSDUX_AB_SHORT,	/* a middle or last piece too short */
	AC_AMSDUX_AB_LONG,	/* more than 100 pieces, or above the bound */
	AC_AMSDUX_AB_STOP,	/* ring started again, radio stopped */
	AC_AMSDUX_AB_N,
};

/*
 * J9 pass 20: what dropped the marked buffer that abandoned an A-MSDU
 * (AC_AMSDUX_AB_LOST), in the piece or in the ring
 */
enum {
	AC_AMSDUX_LOST_PAD,	/* shorter than its 2-byte pad */
	AC_AMSDUX_LOST_PLCP,	/* bits 0x0310 of PhyRxStatus_0 */
	AC_AMSDUX_LOST_FCS,	/* RXS_FCSERR */
	AC_AMSDUX_LOST_SHORT,	/* fewer than 8 bytes */
	AC_AMSDUX_LOST_ZERO,	/* zero length in the ring, or a guard drop */
	AC_AMSDUX_LOST_GIANT,	/* longer than a buffer */
	AC_AMSDUX_LOST_N,
};

/*
 * J9 pass 20: kind of the unmarked buffer that abandoned an A-MSDU
 * (AC_AMSDUX_AB_UNMARKED)
 */
enum {
	AC_AMSDUX_UNM_SAME,	/* data from the transmitter of the A-MSDU */
	AC_AMSDUX_UNM_DATA,	/* data from another transmitter */
	AC_AMSDUX_UNM_MGMT,	/* management or control */
	AC_AMSDUX_UNM_SHORT,	/* too short to tell */
	AC_AMSDUX_UNM_N,
};

/* J9 pass 20: the last abandon, for the log of ac_amsdu.c */
struct brcms_ac_amsdux_abrec {
	u8 why, sub;		/* AC_AMSDUX_AB_*, then LOST_* or UNM_* */
	u8 n;			/* pieces kept, at most 255 */
	bool has_rxh;		/* the fields below that come from the buffer */
	u16 seq, seq_new;	/* sequence control: open A-MSDU, new buffer */
	u16 dt;			/* RxTSFTime of the buffer minus the first's */
	u16 rs1, rs2, prs0;	/* of the buffer that abandoned it */
	u16 len;		/* its RxFrameSize */
	u8 ta[6];		/* address 2 of the open A-MSDU */
};

struct brcms_ac_amsdux_cnt {
	u32 pieces[4];		/* marked buffers by position (A1) */
	u32 pbpres[4];		/* of which with the 2-byte pad (A5) */
	u32 lost_pad, lost_plcp, lost_fcs, lost_short;	/* marked, dropped first */
	u32 bad_seq;		/* middle or last without a first; first in a run */
	u32 short_fr;		/* too short for the position */
	u32 bad_fmt;		/* first piece: not QoS data, or bit 7 of QoS at 0 */
	u32 bad_addr;		/* first piece: address 2 null or group */
	u32 miss_open;		/* first piece refused */
	u32 abandon[AC_AMSDUX_AB_N];
	u32 done, done_alone;	/* complete A-MSDUs; of which in one piece */
	u32 len_bad[4];		/* pieces off the length rule of A4, by position */
	u32 crc_clear_ok, crc_clear_bad;	/* A6, bit 3 at 0 on the last */
	u32 crc_dec_ok, crc_dec_bad;		/* bit 3 at 1 (for the record) */
	u32 crc_skip;		/* complete without CRC (protected, stage 2) */
	u32 dec[4];		/* last piece: bits 4:3 of RxStatus1 = 0..3 (B3) */
	u32 prot;		/* complete A-MSDUs with the protected bit */
	/* A7: first against last piece of one A-MSDU of two pieces or more */
	u32 a7_n;		/* compared */
	u32 a7_chan;		/* RxChan differs */
	u32 a7_prs;		/* PhyRxStatus_0 to _5 differ */
	u32 a7_phy_first, a7_phy_last;	/* bit 8 of RxStatus2 set */
	u32 a7_dec_first;	/* bits 3 or 4 of RxStatus1 set on the first */
	u32 a7_slot;		/* bits 10:5 differ while bit 3 is set on the last */
	u32 a7_tsf;		/* RxTSFTime differs */
	u32 max_n, max_len;	/* largest A-MSDU seen: pieces, bytes */
	/* pass 6b, with split_on: A-MSDUs opened subframe by subframe, or not */
	u32 split;		/* opened to be split */
	u32 nosplit_ds;		/* DS bits other than ToDS alone */
	u32 nosplit_group;	/* address 1 of group */
	u32 nosplit_frag;	/* more fragments, or a fragment number */
	u32 attack;		/* first DA is an LLC/SNAP header: refused */
	u32 sub_misfit;		/* 14 + L longer than what the piece holds */
	/*
	 * The cause of each abandon.
	 * AB_SEQ by the sequence number of the new first piece against the
	 * open A-MSDU: the same (a copy sent again, its last piece never
	 * came), the next, another. AB_LOST by what dropped the buffer;
	 * AB_UNMARKED by the kind of buffer. Pieces kept when abandoned (1,
	 * 2, 3 or more); RxTSFTime from the first piece to the buffer that
	 * abandoned it (under 100 us, 1 ms, 10 ms, more).
	 */
	u32 ab_seq_same, ab_seq_next, ab_seq_other;
	u32 ab_lost[AC_AMSDUX_LOST_N];
	u32 ab_unm[AC_AMSDUX_UNM_N], ab_unm_samesn;
	u32 ab_n[3];
	u32 ab_dt[4];
	u32 ab_total;		/* every abandon, the log follows it */
	struct brcms_ac_amsdux_abrec last;
	/*
	 * J9 pass 20: retry bit of the frame control, A-MSDUs opened and
	 * complete; complete A-MSDUs whose sequence number is not after the
	 * newest complete one of their TID (sent again, or reordered).
	 */
	u32 open_retry, done_retry, done_old;
	/*
	 * J9 pass 21 (clean-room spec 38b §3.4, C4): marked buffers with RXS_FCSERR, by
	 * position (with MCTL_KEEPBADFCS the last piece of a bad MPDU comes);
	 * each abandons its A-MSDU, under lost_fcs and AB_LOST
	 */
	u32 fcs_pos[4];
	/*
	 * I3: protected A-MSDUs
	 * rebuilt rather than split, the driver not judging their packet number
	 * behind its own window (split_prot clear). TID: QoS TID of 8 to 15,
	 * rebuilt (the packet numbers of the split have 8 rows). C1: complete
	 * A-MSDUs refused, their pieces not of one MPDU, by cause (AC_AMSDUX_CH_*,
	 * each cause counted once per A-MSDU), and A-MSDUs refused.
	 */
	u32 nosplit_prot, nosplit_tid;
	u32 chim[3], chim_total;
};

/*
 * J9 pass 30, C1: why the pieces of an A-MSDU are not those of one MPDU
 * (clean-room spec 38b §0 point 7, §1.4, §1.5): bits of brcms_ac_amsdux.chim
 */
enum {
	AC_AMSDUX_CH_IDX,	/* index of bits 15:10 of RxStatus2 not + 1 */
	AC_AMSDUX_CH_KEY,	/* bit 3 or bits 10:5 of RxStatus1 differ */
	AC_AMSDUX_CH_CHAN,	/* RxChan differs */
	AC_AMSDUX_CH_N,
};

extern const char *const brcms_ac_amsdux_ch_name[AC_AMSDUX_CH_N];

/* J9 pass 30, C1: the last A-MSDU refused, for the log of ac_amsdu.c */
struct brcms_ac_amsdux_chrec {
	u8 chim;		/* bits of AC_AMSDUX_CH_* */
	u8 n;			/* pieces, at most 255 */
	u8 piece;		/* the piece where the first cause showed */
	u8 idx_exp, idx_got;	/* index awaited and read, for CH_IDX */
	u16 seq;		/* sequence control of the first piece */
	u16 rs1_first, rs1_piece;	/* RxStatus1 of the first piece, of that one */
	u16 chan_first, chan_piece;	/* RxChan */
	u8 ta[6];		/* address 2 of the first piece */
};

#define AC_AMSDUX_WHMAX		44	/* 30 + 2 + 4 + 8 */

struct brcms_ac_amsdux {
	/* settings, by the caller */
	u32 cap;		/* largest MPDU kept (header to body, no FCS); 0 = any */
	bool crc_prot;		/* the CRC also on protected frames */
	bool split_on;		/* pass 6b: split the A-MSDUs that allow it */
	/*
	 * J9 pass 30, I3: split the protected ones too. Only when the driver
	 * judges the packet number of each split A-MSDU at the release of its
	 * own reordering window (ac_rx_fast): the later subframes go up with
	 * RX_FLAG_ALLOW_SAME_PN, which mac80211 would otherwise judge against
	 * its last number before its own reordering is known to the driver.
	 */
	bool split_prot;

	/* the A-MSDU being assembled */
	bool open;
	u16 n;			/* pieces kept so far */
	u32 len;		/* bytes of the MPDU so far, FCS left out */
	u32 crc;		/* running crc32_le, from ~0 */
	bool do_crc;
	bool prot;		/* protected bit of the frame control */
	u8 hdrlen;		/* 802.11 header plus CCMP header */
	u8 len_bad;		/* pieces of this A-MSDU off the A4 rule */
	u8 rxh0[AC_AMSDUX_RXH];	/* receive header of the first piece */
	u8 plcp[AC_AMSDUX_PLCP];	/* PLCP of the first piece */
	bool split;		/* pass 6b: this A-MSDU goes up subframe by subframe */
	u8 wh[AC_AMSDUX_WHMAX];	/* its 802.11 header, QoS bit 7 at 0 (split) */
	/* J9 pass 20: of the open A-MSDU, whether split or not */
	u16 seq;		/* sequence control */
	u8 ta[6];		/* address 2 */
	u8 tid;			/* 4 bits (pass 30) */
	bool retry;
	/* J9 pass 30, C1: index of the last piece kept; causes found so far */
	u8 idx_last;
	u8 chim;
	struct brcms_ac_amsdux_chrec ch;	/* of the last A-MSDU refused */
	/* J9 pass 20: newest complete sequence number by TID, bit t: known */
	u16 last_sn[8];
	u8 have_sn;

	/* the subframe of the last piece kept (MORE or DONE) */
	u16 sub_off;		/* offset of its 14-byte sub-header, from rxh */
	u16 sub_len;		/* L, octets 12 and 13 of the sub-header */
	bool sub_fits;		/* 14 + L within the piece (MIC and FCS left out) */

	/* result, after AC_AMSDUX_DONE */
	bool valid;		/* positions, lengths, and the CRC if computed */
	s8 crc_ok;		/* 1, 0, or -1 when not computed */
	u32 fcs, crc_val;

	struct brcms_ac_amsdux_cnt c;
};

/*
 * One marked buffer (bit 0 of RxStatus2): rxh = its receive header, rxlen =
 * RxFrameSize. On MORE or DONE, *off and *n give the bytes of this buffer
 * that belong to the MPDU, from rxh: the 802.11 header on (first piece),
 * the whole piece (middle), the piece without its FCS (last).
 */
int brcms_ac_amsdux_piece(struct brcms_ac_amsdux *a, const u8 *rxh,
			  unsigned int rxlen, unsigned int *off,
			  unsigned int *n);

/* The open A-MSDU, if any, is given up (counted under why) */
void brcms_ac_amsdux_abandon(struct brcms_ac_amsdux *a, int why);

/*
 * J9 pass 20: the same, with the buffer that gives it up (rxh: its receive
 * header, NULL when there is none; rxlen: RxFrameSize) and the detail of
 * the cause (LOST_* for AB_LOST; UNM_* for AB_UNMARKED, worked out here
 * from the buffer when rxh is given and sub is AC_AMSDUX_UNM_N).
 */
void brcms_ac_amsdux_abandon_at(struct brcms_ac_amsdux *a, int why, int sub,
				const u8 *rxh, unsigned int rxlen);

extern const char *const brcms_ac_amsdux_lost_name[AC_AMSDUX_LOST_N];
extern const char *const brcms_ac_amsdux_unm_name[AC_AMSDUX_UNM_N];

/*
 * Offset of the QoS control field in a QoS data frame (type and subtype
 * 0x88), -1 for any other frame or one shorter than flen.
 */
int brcms_ac_amsdux_qos_off(const u8 *fr, unsigned int flen);

/* 802.11 header length of a QoS data frame, CCMP header included */
unsigned int brcms_ac_amsdux_hdrlen(const u8 *fr);

/*
 * Pass 6b: 802.11 header of the subframe whose sub-header is at sub, into
 * out (AC_AMSDUX_WHMAX bytes): the header of the A-MSDU, QoS bit 7 at 0, the
 * destination of the subframe as address 3. Returns its length, or 0 when
 * the source of the subframe is not address 2 (the check mac80211 makes on
 * the subframes of an A-MSDU sent to an AP): that subframe is dropped.
 */
unsigned int brcms_ac_amsdux_subhdr(const struct brcms_ac_amsdux *a,
				    const u8 *sub, u8 *out);

/*
 * Packet number of the CCMP header of a protected A-MSDU; TID of its QoS
 * control, 4 bits (J9 pass 30: an A-MSDU of TID 8 to 15 is never split, so
 * that a split one always gives 0 to 7)
 */
u64 brcms_ac_amsdux_pn(const struct brcms_ac_amsdux *a);
unsigned int brcms_ac_amsdux_tid(const struct brcms_ac_amsdux *a);

/*
 * Pass 6b: *last is the highest packet number handed over subframe by
 * subframe for one key and one TID. False (drop) when pn equals it: the
 * later subframes go up with RX_FLAG_ALLOW_SAME_PN, so a copy of the newest
 * A-MSDU would pass mac80211 but for its first subframe. A lower number
 * passes (reordering, mac80211 judges it); a higher one becomes *last.
 */
bool brcms_ac_amsdux_pn_check(u64 *last, u64 pn);

extern const char *const brcms_ac_amsdux_ab_name[AC_AMSDUX_AB_N];

/*
 * J9 pass 21 (clean-room spec 38b §1.4, §3.9 point 2, assertion C2): bits 15:10 of
 * RxStatus2 are copied by the microcode at each pose of a receive header,
 * from a register of the receive engine: an index of the buffers handed
 * over, modulo 64 [DÉDUIT in the spec]. Followed on every buffer of the ring
 * that holds a header, marked or not, in the order of the ring; a step
 * other than 1 is a jump: buffers posed by the core that the host did not
 * see (or posed without a header the host can read).
 */
#define AC_AMSDUX_IDX(rs2)	(((rs2) >> 10) & 63)

/* Where a jump falls, against the A-MSDU being assembled before the buffer */
enum {
	AC_AMSDUX_IW_OUT,	/* no A-MSDU open */
	AC_AMSDUX_IW_ORPHAN,	/* open with its first piece alone, and ended
				 * by this buffer (a new first, or unmarked) */
	AC_AMSDUX_IW_ENDS,	/* open with two pieces or more, ended likewise */
	AC_AMSDUX_IW_INRUN,	/* open, this buffer is a middle or last piece */
	AC_AMSDUX_IW_N,
};

/* Size of a step: 1 (nothing missed), 2 (one missed), 3 or more */
enum {
	AC_AMSDUX_IS_1,
	AC_AMSDUX_IS_2,
	AC_AMSDUX_IS_3,
	AC_AMSDUX_IS_N,
};

struct brcms_ac_amsdux_idx {
	bool have;		/* an index seen since the start of the ring */
	u8 last;		/* index of the last header */
	u32 hdrs;		/* headers followed */
	u32 st[AC_AMSDUX_IW_N][AC_AMSDUX_IS_N];	/* steps by place and size */
	u32 missed;		/* sum of the indices skipped over */
};

/*
 * Place of the buffer of RxStatus2 rs2 against the A-MSDU a assembles, read
 * before the buffer is fed to the assembly
 */
int brcms_ac_amsdux_idx_place(const struct brcms_ac_amsdux *a, u16 rs2);

/*
 * One header of the ring, at place w (AC_AMSDUX_IW_*): counted, the index
 * kept. Returns the indices skipped over since the last header (0 for a
 * step of 1, and for the first header after a reset), from 0 to 63.
 */
unsigned int brcms_ac_amsdux_idx_step(struct brcms_ac_amsdux_idx *t, u16 rs2,
				      int w);

/* Ring started again: the next header gives no step */
void brcms_ac_amsdux_idx_reset(struct brcms_ac_amsdux_idx *t);

extern const char *const brcms_ac_amsdux_iw_name[AC_AMSDUX_IW_N];

#endif /* BRCMS_AC_AMSDUX_H */
