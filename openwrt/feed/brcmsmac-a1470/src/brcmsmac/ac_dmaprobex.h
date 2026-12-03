/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the probe of DMA coherence in
 * reception (clean-room spec 39 §3.2, §8 question 1; ring, descriptors and
 * receive header of clean-room spec 11). Plain C without kernel calls but crc32_le, so
 * that hosttest/dmaprobe.c builds it on the PC.
 *
 * A probe buffer is a page given to the receive ring in place of an ordinary
 * buffer; the CPU writes a pattern over the whole zone the core may write
 * (the 2048 bytes announced in the descriptor), word by word, with a cookie
 * of its own. Once the core is done with it, the CPU reads it and judges:
 *
 *  - INTACT: the first line (32 bytes, the start of the receive header) is
 *    still the pattern: what the core wrote is not where the CPU reads;
 *  - OTHER: header not at the pattern but not plausible (RxFrameSize null,
 *    too short, or beyond the buffer);
 *  - FCSERR: the core says the FCS is wrong (bit 0 of RxStatus1): judges
 *    nothing, counted apart;
 *  - WRONG: header plausible, content wrong: a line of the frame still at the
 *    pattern, or a CRC-32 of the MPDU that differs from its FCS;
 *  - RIGHT_CRC: the CRC-32 of the MPDU equals the FCS at its end;
 *  - RIGHT_CLEAN: no line of the frame at the pattern, the CRC not usable:
 *    frame decrypted by the core (bit 3 of RxStatus1: the body is plain, the
 *    FCS was over the cipher text, clean-room spec 38 §3.1), or piece of an A-MSDU cut
 *    by the core (bit 0 of RxStatus2: the FCS is on the last piece only).
 *
 * Why the second check holds: every line of the zone was written by the CPU
 * with the pattern just before the buffer went to the core, so the CPU can
 * see, line by line, only the pattern (line still in a cache, or written back
 * over the DMA data) or what is in memory, that is what the core wrote. A
 * line of the frame that is not the pattern is the data of the core.
 */

#ifndef BRCMS_AC_DMAPROBEX_H
#define BRCMS_AC_DMAPROBEX_H

#include <linux/types.h>

#define AC_PROBEX_ZONE		2048	/* bytes announced to the core */
#define AC_PROBEX_LINE		32	/* cache line of the Cortex-A9 and PL310 */
#define AC_PROBEX_NLINE		(AC_PROBEX_ZONE / AC_PROBEX_LINE)	/* 64 */
#define AC_PROBEX_RXH		40	/* receive header (clean-room spec 11 §4.1) */
#define AC_PROBEX_PLCP		6
#define AC_PROBEX_NSLOT		64	/* AC_RX_NDESC */

/* Receive header fields used (clean-room spec 11 §4.1) */
#define AC_PROBEX_RS1		0x10
#define AC_PROBEX_RS2		0x12
#define AC_PROBEX_RS1_FCSERR	0x0001
#define AC_PROBEX_RS1_PBPRES	0x0004
#define AC_PROBEX_RS1_DECATMPT	0x0008
#define AC_PROBEX_RS2_AMSDU	0x0001

/*
 * Modes of a probe buffer; 4 = 1, 2, 3 in turn, slot by slot. J9 pass 11
 * (complement of 25/11/2026): 5 and 6 are high memory with the pattern
 * brought to the memory before the core gets the buffer, lines left in the
 * caches but clean (5), or cleaned then invalidated, nothing in the caches
 * (6); no operation at the return. 7 = 1, 2, 5, 6 in turn.
 */
enum {
	AC_PROBEX_OFF = 0,
	AC_PROBEX_WITNESS = 1,	/* low memory, streaming mapping with syncs */
	AC_PROBEX_HIGH = 2,	/* high memory, pattern dirty, no cache operation */
	AC_PROBEX_LOW = 3,	/* low memory, no cache operation at all */
	AC_PROBEX_ALL = 4,	/* 1, 2, 3 in turn */
	AC_PROBEX_HCLEAN = 5,	/* high memory, pattern cleaned, lines kept */
	AC_PROBEX_HINV = 6,	/* high memory, pattern cleaned and invalidated */
	AC_PROBEX_ALLH = 7,	/* 1, 2, 5, 6 in turn */
	/*
	 * 8 is high memory,
	 * the pattern written dirty then pushed out of the L1 cache alone
	 * (clean by address, line by line, no operation of the outer L2
	 * controller); 9 = 1, 2, 8, 5 in turn.
	 */
	AC_PROBEX_L1 = 8,	/* high memory, pattern cleaned from the L1 only */
	AC_PROBEX_ALLL1 = 9,	/* 1, 2, 8, 5 in turn */
	/*
	 * Does an invalidation
	 * throw away what the core has just written? High memory, the whole
	 * zone invalidated at the return (L2 then L1, as the unmap of a
	 * FROM_DEVICE or bidirectional mapping does) before the first judge.
	 * Before the post: 10 nothing of the buffer in the caches (as 6, the
	 * case of the ordinary DMA); 11 lines present and clean (as 5); 12 as
	 * 10, then the zone read by the CPU, which brings its lines back into
	 * the caches before the core can write. 13 = 1, 10, 11, 12 in turn.
	 */
	AC_PROBEX_IINV = 10,	/* nothing in the caches; invalidated at the return */
	AC_PROBEX_ICLEAN = 11,	/* lines clean in the caches; invalidated at the return */
	AC_PROBEX_IREAD = 12,	/* as 10, then read by the CPU; invalidated at the return */
	AC_PROBEX_ALLI = 13,	/* 1, 10, 11, 12 in turn */
	AC_PROBEX_MAX = 13,	/* highest session mode */
	AC_PROBEX_NMODE = 13,	/* counters indexed 1 to 12 (4, 7, 9 unused) */
};

/* The page of the mode is in high memory (at or above 0x80000000) */
static inline bool brcms_ac_probex_high(unsigned int mode)
{
	return mode == AC_PROBEX_HIGH || mode == AC_PROBEX_HCLEAN ||
	       mode == AC_PROBEX_HINV || mode == AC_PROBEX_L1 ||
	       mode == AC_PROBEX_IINV || mode == AC_PROBEX_ICLEAN ||
	       mode == AC_PROBEX_IREAD;
}

/* Pattern cleaned (L1 and L2) to the memory before the post: 5, 6, 10-12 */
static inline bool brcms_ac_probex_clean_pre(unsigned int mode)
{
	return mode == AC_PROBEX_HCLEAN || mode == AC_PROBEX_HINV ||
	       mode == AC_PROBEX_IINV || mode == AC_PROBEX_ICLEAN ||
	       mode == AC_PROBEX_IREAD;
}

/* Then invalidated (L2 and L1) before the post: 6, 10, 12 */
static inline bool brcms_ac_probex_inv_pre(unsigned int mode)
{
	return mode == AC_PROBEX_HINV || mode == AC_PROBEX_IINV ||
	       mode == AC_PROBEX_IREAD;
}

/*
 * Invalidated at the return, before the first judge (J9 pass 12b): 10 to 12.
 * The second judge after invalidation has no sense for them and is not done.
 */
static inline bool brcms_ac_probex_inv_ret(unsigned int mode)
{
	return mode == AC_PROBEX_IINV || mode == AC_PROBEX_ICLEAN ||
	       mode == AC_PROBEX_IREAD;
}

/*
 * Lines of the zone at the pattern in buf (bit i: line i): what a read by the
 * CPU of mode 12 sees just after the invalidation before the post, where the
 * memory holds the pattern (64 lines expected).
 */
u64 brcms_ac_probex_pat_lines(const u8 *buf, u16 cookie);

/* The page of the mode is in low memory (below 0x80000000) */
static inline bool brcms_ac_probex_low(unsigned int mode)
{
	return mode == AC_PROBEX_LOW;
}

/* A mode of a session (not of a slot): runs several modes in turn */
static inline bool brcms_ac_probex_mixed(unsigned int mode)
{
	return mode == AC_PROBEX_ALL || mode == AC_PROBEX_ALLH ||
	       mode == AC_PROBEX_ALLL1 || mode == AC_PROBEX_ALLI;
}

enum {
	AC_PROBEX_RIGHT_CRC,
	AC_PROBEX_RIGHT_CLEAN,
	AC_PROBEX_INTACT,
	AC_PROBEX_WRONG,
	AC_PROBEX_OTHER,
	AC_PROBEX_FCSERR,
	AC_PROBEX_NCLS,
};

struct brcms_ac_probex_res {
	u8 cls;			/* AC_PROBEX_* above */
	bool crc_used;		/* the CRC decided (RIGHT_CRC, or WRONG by it) */
	bool crc_ok;		/* CRC computed and equal to the FCS */
	bool amsdu, dec;	/* bit 0 of RxStatus2; bit 3 of RxStatus1 */
	u16 len;		/* RxFrameSize as read */
	u64 pat;		/* lines of the zone still at the pattern */
	u64 pat_frame;		/* of them, lines of [0, 40 + RxFrameSize) */
	int first, last;	/* first and last line at the pattern, or -1 */
	unsigned int npat;	/* number of lines at the pattern */
	u32 crc, fcs;
};

/* Word of the pattern at byte offset off (multiple of 4) */
u32 brcms_ac_probex_word(u16 cookie, unsigned int off);
/* The pattern over the AC_PROBEX_ZONE bytes of buf */
void brcms_ac_probex_fill(u8 *buf, u16 cookie);
/* The first word still the pattern (RxFrameSize not written yet) */
bool brcms_ac_probex_first_word(const u8 *buf, u16 cookie);
/* Judge of a probe buffer of AC_PROBEX_ZONE bytes */
void brcms_ac_probex_judge(const u8 *buf, u16 cookie,
			   struct brcms_ac_probex_res *r);
/* The class may go up to mac80211 (as the ordinary path would) */
static inline bool brcms_ac_probex_good(const struct brcms_ac_probex_res *r)
{
	return r->cls == AC_PROBEX_RIGHT_CRC || r->cls == AC_PROBEX_RIGHT_CLEAN ||
	       (r->cls == AC_PROBEX_FCSERR && !r->pat_frame);
}

/*
 * Mode of slot i of the ring for the session mode and one slot of every
 * `every`: 0 when the slot keeps an ordinary buffer. Mode 4 gives 1, 2, 3 to
 * the probe slots in turn, mode 7 gives 1, 2, 5, 6.
 */
unsigned int brcms_ac_probex_slot_mode(unsigned int i, unsigned int every,
				       unsigned int mode);

/* Counters of one mode */
struct brcms_ac_probex_cnt {
	u32 posted;		/* probe buffers given to the core */
	u32 recv;		/* taken back with a frame header to read */
	u32 cls[AC_PROBEX_NCLS];
	u32 amsdu, dec;		/* RIGHT_CLEAN: A-MSDU pieces; decrypted */
	u32 crc_ok_pat;		/* CRC right yet a line at the pattern */
	u32 delivered;		/* copied out and handed over as today */
	u32 skipped;		/* posted, then passed over (continuation) */
	u32 len_changed;	/* RxFrameSize read twice and different */
	u32 refused;		/* page not in the wanted memory: given back */
	u32 nomem, maperr;	/* no page; mapping failed */
	u32 inv_right;		/* bad, then right once invalidated (modes 2, 3) */
	u32 inv_pat;		/* bad, still at the pattern once invalidated */
	u32 inv_other;		/* bad, then other once invalidated */
	u32 taken, returned;	/* pages allocated and freed */
	u32 mapped, unmapped;	/* DMA mappings made and undone */
	u64 pa_min, pa_max;	/* physical addresses of the pages used */
	/* J9 pass 12: cache operations before the post (modes 5, 6, 8) */
	u32 cleans;		/* buffers cleaned */
	u64 clean_ns;		/* time spent in them */
	/* J9 pass 12b (modes 10 to 12) */
	u32 inv_ret;		/* buffers invalidated at the return */
	u64 inv_ret_ns;		/* time spent in those invalidations */
	u32 read_pre;		/* mode 12: zones read by the CPU before the post */
	u32 read_pre_bad;	/* of them, a line not at the pattern */
};

void brcms_ac_probex_cnt_reset(struct brcms_ac_probex_cnt *c);
void brcms_ac_probex_cnt_pa(struct brcms_ac_probex_cnt *c, u64 pa);

/*
 * Book of the probe slots of the ring: what each slot holds, and the count of
 * pages taken and given back. put: a page posted on slot i (any page still
 * there is handed back through *old, to be released by the caller); get: the
 * page of slot i leaves the ring (NULL if the slot holds none).
 */
struct brcms_ac_probex_slot {
	void *page;		/* struct page * in the driver */
	u64 dma;		/* bus address of the mapping */
	u64 phys;		/* physical address of the page */
	u16 cookie;
	u8 mode;		/* AC_PROBEX_WITNESS, _HIGH or _LOW */
};

struct brcms_ac_probex_book {
	struct brcms_ac_probex_slot s[AC_PROBEX_NSLOT];
	unsigned int held;	/* slots holding a page */
	u16 cookie;		/* last cookie given */
};

void brcms_ac_probex_book_reset(struct brcms_ac_probex_book *b);
u16 brcms_ac_probex_cookie(struct brcms_ac_probex_book *b);
bool brcms_ac_probex_put(struct brcms_ac_probex_book *b, unsigned int i,
			 const struct brcms_ac_probex_slot *n,
			 struct brcms_ac_probex_slot *old);
bool brcms_ac_probex_get(struct brcms_ac_probex_book *b, unsigned int i,
			 struct brcms_ac_probex_slot *out);
static inline bool brcms_ac_probex_held(const struct brcms_ac_probex_book *b,
					unsigned int i)
{
	return i < AC_PROBEX_NSLOT && b->s[i].page;
}

/*
 * J9 pass 11, part A: probe of the DMA coherence in transmission. The body
 * of a data frame (what follows the 802.11 header and the CCMP header) goes
 * into a page of its own, in a second descriptor; the transmit header of the
 * microcode, the PLCP and the 802.11 header stay in the skb, mapped and
 * synchronised as before. Plain helpers below.
 */

/* The pattern over the first n bytes of buf (n a multiple of 4) */
void brcms_ac_probex_fill_n(u8 *buf, u16 cookie, unsigned int n);

/*
 * A DMA segment that the workaround of clean-room spec 39 §3.8 point 2 would cut: more
 * than 128 bytes, and its length counted from the first 64-byte boundary of
 * its address exceeds a multiple of 128 by 1 to 4 bytes. Whether the 4360
 * needs the workaround is not known; the probe never makes such a segment.
 */
bool brcms_ac_txprobex_seg_bad(u32 addr, unsigned int len);

#define AC_TXPROBEX_MIN		64	/* shortest body probed */
#define AC_TXPROBEX_SHIFT	16	/* split moved by 15 bytes at most */

/*
 * Split of a frame of flen bytes (802.11 header at offset pre of the first
 * segment, whose low address bits are a0; body at offset 0 of the page,
 * 64-byte aligned): the first split >= base, base + 15 at most, such that
 * neither segment is one the workaround would cut and the body keeps
 * AC_TXPROBEX_MIN bytes or more. 0 if there is none.
 */
unsigned int brcms_ac_txprobex_split(u32 a0, unsigned int pre,
				     unsigned int base, unsigned int flen);

/*
 * Body of a frame in the clear (LLC/SNAP first): 1 for an ICMP echo request
 * or reply over IPv4, or an ICMPv6 echo over IPv6, with its sequence number
 * (as ping shows it) in *seq; 2 for an EAPOL frame (never probed); 0
 * otherwise.
 */
int brcms_ac_txprobex_kind(const u8 *body, unsigned int n, u16 *seq);

/* Mode of a probe frame: session mode, or 1 + key % 3 for mode 4 */
static inline unsigned int brcms_ac_txprobex_mode(unsigned int mode,
						  unsigned int key)
{
	return mode == AC_PROBEX_ALL ? 1 + key % 3 : mode;
}

/*
 * J9 pass 12, part B: the coherent receive path (ac_coh.c), for a kernel
 * whose whole memory is at the native address of the RAM. Ordinary skbs on
 * the ring, no cache operation at the read, handed to mac80211 without a
 * copy of the body; what is copied today for good reasons stays copied.
 * Route of one frame (802.11 frame of flen bytes, FCS left out; amsdu: bit 0
 * of RxStatus2; monitor: the radio is in monitor mode):
 */
enum {
	AC_COHX_UP,		/* the skb of the slot goes up, no copy */
	AC_COHX_SHORT,		/* copied: short frame, the skb stays */
	AC_COHX_AMSDU,		/* copied: A-MSDU piece (ac_amsdu.c) */
	AC_COHX_MONITOR,	/* copied: monitor mode */
	AC_COHX_NROUTE,
};

#define AC_COHX_COPYMAX		256	/* shorter 802.11 frames: copied */

unsigned int brcms_ac_cohx_route(unsigned int flen, bool amsdu, bool monitor);

/*
 * Lines of `line` bytes (a power of two) that hold bytes [off, off + n) of a
 * buffer of max bytes whose start is line aligned; *first: the first one.
 * 0 when n is 0 or off is at or past max.
 */
unsigned int brcms_ac_cohx_lines(unsigned int off, unsigned int n,
				 unsigned int max, unsigned int line,
				 unsigned int *first);

/*
 * Guard of the coherent path: post number `post` (counted from 1) gets the
 * pattern when every is not 0 and divides it.
 */
static inline bool brcms_ac_cohx_guard(unsigned int post, unsigned int every)
{
	return every && !(post % every);
}

#endif
