/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain parts of STBC and beamforming
 * (clean-room spec 37): fields of a rate
 * block (§1.3), words of a link sub-block and of the address table (§1.1,
 * §1.2), table of the seven links (§3.5 step 3), gain test (§3.6 step 4).
 * Plain C without kernel calls, so that hosttest/bf.c builds it on the PC.
 */

#ifndef BRCMS_AC_BFX_H
#define BRCMS_AC_BFX_H

#include <linux/types.h>

#define AC_BFX_NLINK		7	/* links 0 to 6 (§1.1) */
#define AC_BFX_BLK_LEN		0x14	/* rate block (clean-room spec 15 §4.1) */

/* Offsets in a rate block (clean-room spec 15 §4.1, clean-room spec 17 §2) */
#define AC_BFX_PHYCTL0		0x00
#define AC_BFX_PHYCTL1		0x02
#define AC_BFX_PHYCTL2		0x04
#define AC_BFX_PLCP		0x06
#define AC_BFX_BWFB		0x0c
#define AC_BFX_RTSCTL		0x10

/* First PHY word: bit 3 "beamformed", bits 9:6 chain mask (§1.3) */
#define AC_BFX_PC0_BF		0x0008
#define AC_BFX_PC0_MASK		0x03c0
#define AC_BFX_PC0_MASK_SHIFT	6
/* Second PHY word: power byte, bits 10:3 (clean-room spec 16b §2.1), 0 to 31 used */
#define AC_BFX_PC1_ATT_MASK	0x07f8
#define AC_BFX_PC1_ATT_SHIFT	3
/* Third PHY word: bit 6 STBC (clean-room spec 26 §2.1) */
#define AC_BFX_PC2_STBC		0x0040
/* RTS/CTS command: bits 15:12 link number (§1.3) */
#define AC_BFX_RTS_LINK_SHIFT	12
#define AC_BFX_RTS_LINK_MASK	0xf000

/* Families of the first PHY word (clean-room spec 17 §2.1, clean-room spec 26 §2.1) */
#define AC_BFX_HT		2
#define AC_BFX_VHT		3

/*
 * STBC on a block built for one spatial stream (§1.3): bit 6 of the third
 * word; VHT PLCP byte 0 bit 3 and space-time streams 2 x 1 - 1 = 1 in byte
 * 1 bits 4:2; HT PLCP byte 3 bits 5:4 = 01; chain mask and power byte
 * replaced (mask2: mask of the class "two streams", att: half dB).
 */
void brcms_ac_bfx_stbc(u8 *blk, u8 type, u8 mask2, u8 att);

/*
 * Beamforming on a block (§1.3, §3.6 step 5): STBC removed, bit 3 and the
 * mask of every active chain in the first word, VHT PLCP byte 4 bit 0 and
 * space-time streams = streams, link in bits 15:12 of the RTS/CTS command,
 * power byte att (a1). nss: spatial streams of the rate.
 */
void brcms_ac_bfx_bf(u8 *blk, u8 type, u8 nss, u8 mask_all, u8 link, u8 att);

/* Fields read back from a block, for the logs and the bench */
struct brcms_ac_bfx_fields {
	u16 pc0, pc1, pc2, rts, bwfb;
	u8 plcp[6];
	bool bf;		/* pc0 bit 3 */
	bool stbc;		/* pc2 bit 6 */
	u8 mask;		/* pc0 bits 9:6 */
	u8 att;			/* pc1 bits 10:3 */
	u8 link;		/* rts bits 15:12 */
	bool vht_stbc;		/* PLCP byte 0 bit 3 (VHT) */
	u8 vht_nsts;		/* PLCP byte 1 bits 4:2 (VHT) */
	bool vht_bf;		/* PLCP byte 4 bit 0 (VHT) */
	u8 ht_stbc;		/* PLCP byte 3 bits 5:4 (HT) */
};
void brcms_ac_bfx_read(const u8 *blk, u8 type, struct brcms_ac_bfx_fields *f);

/*
 * Gain test of §3.6 step 4, g = 0: G + 2 x (a0 - a1) >= 0, quarters of
 * dB; a0, a1 in half dB; G from the chains without (n0) and with (n1)
 * beamforming: 12 for 1 -> 2, 19 for 1 -> 3, 7 for 2 -> 3, else 0.
 */
int brcms_ac_bfx_gain(u8 n0, u8 n1);
bool brcms_ac_bfx_keep(u8 n0, u8 n1, u8 a0, u8 a1);

/* Rates admitted (§3.6 step 3, §4): HT or VHT on one or two streams */
bool brcms_ac_bfx_rate_ok(u8 type, u8 nss);

/* Words of a link sub-block (§1.1); bw: 0, 1, 2 for 20, 40, 80 MHz */
u16 brcms_ac_bfx_w08(bool vht);
u16 brcms_ac_bfx_w0a(bool three_chains, u8 peer_sts, bool vht, bool flag);
u16 brcms_ac_bfx_w0c(bool vht, u8 bw);
#define AC_BFX_W0E		0x1001
u16 brcms_ac_bfx_w10(bool vht, u8 bw);

/* Word of an address table entry (§1.2): link < 0 clears bits 15:12 */
u16 brcms_ac_bfx_amt_word(u16 old, int link);

/* Table of the links (§3.5 step 3, step 7) */
struct brcms_ac_bfx_links {
	bool used[AC_BFX_NLINK];
	u8 addr[AC_BFX_NLINK][6];
};
/* Link of addr: its own if any, else the lowest free one, else -1 */
int brcms_ac_bfx_link_get(struct brcms_ac_bfx_links *l, const u8 *addr);
int brcms_ac_bfx_link_find(const struct brcms_ac_bfx_links *l, const u8 *addr);
void brcms_ac_bfx_link_put(struct brcms_ac_bfx_links *l, int i);
unsigned int brcms_ac_bfx_link_count(const struct brcms_ac_bfx_links *l);

#endif /* BRCMS_AC_BFX_H */
