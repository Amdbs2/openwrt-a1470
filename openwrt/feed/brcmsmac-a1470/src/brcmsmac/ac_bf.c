// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: STBC in transmission and reception, explicit VHT
 * beamforming (beamformer and beamformee).
 *
 * Specification of the a1470 project (clean room):
 * clean-room spec 37, with the project decision of 23/11/2026:
 *  - every function closed by default, one parameter each: ac_stbc_rx
 *    (S5), ac_stbc_tx (S2 to S4), ac_bf by stages (1: F1 then F2 with the
 *    guard; 2: beamformee role announced, F3; 3: beamformer role announced
 *    and links set at the association, F4, F5, F10; 4: frames marked
 *    beamformed, F7, F8); each stage includes the previous ones;
 *  - clean-room spec 26 §3.8 corrected without copying the original: no frame is
 *    marked beamformed while ac_bf < 4, even to a beamformee peer;
 *  - STBC and beamforming only with Apple's country table in service on
 *    the channel (ac_clm=1): their attenuation comes from their own codes
 *    (§3.2, §3.6), never below that of the ordinary code; a code without a
 *    limit is not sent.
 *
 * The plain parts (block fields, words, links) are in ac_bfx.c.
 * Log lines "J9-37-Xn" refer to assertion Xn of clean-room spec 37 §6.
 */

#include <linux/debugfs.h>
#include <linux/etherdevice.h>
#include <linux/firmware.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <net/mac80211.h>

#include "ac.h"
#include "ac_bfx.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static bool ac_stbc_rx;
module_param(ac_stbc_rx, bool, 0444);
MODULE_PARM_DESC(ac_stbc_rx,
		 "AC cores, J9 pass 4 (clean-room spec 37 §3.3, S5): announce the STBC reception of one stream (HT and VHT); nothing else written. 0 = closed (default)");

static bool ac_stbc_tx;
module_param(ac_stbc_tx, bool, 0444);
MODULE_PARM_DESC(ac_stbc_tx,
		 "AC cores, J9 pass 4 (clean-room spec 37 §3.1, §3.2, S2 to S4): STBC for the one-stream blocks to a peer that announces its reception (one stream on two chains, attenuation of the STBC codes); needs ac_clm=1. 0 = closed (default)");

static uint ac_bf;
module_param(ac_bf, uint, 0444);
MODULE_PARM_DESC(ac_bf,
		 "AC cores, J9 pass 4 (clean-room spec 37), beamforming by stages: 0 closed (default); 1 shared memory read (F1), general words written with the guard (F2); 2 + beamformee role announced (F3); 3 + beamformer role announced, links set at the association, sounding by the microcode (F4, F5, F10); 4 + frames marked beamformed on three chains (F7, F8; needs ac_clm=1)");

#define BF_FW			"brcm/a1470/bf-block-words.bin"
#define BF_FW_LEN		32

/* Shared memory (§1.1, §1.2) */
#define AC_M_BF_PTR		0x0b0	/* word address B of the block */
#define AC_M_BF_AMT		0x668	/* one word per address entry */
#define AC_M_BF_6E0		0x6e0
#define BF_SUB_WORDS		16	/* words of a link sub-block */
#define BF_GEN_FIRST		0x0e0	/* general words, offset in the block */
#define BF_GEN_END		0x140
#define BF_NGEN			((BF_GEN_END - BF_GEN_FIRST) / 2)
#define BF_SHM_END		0x2000	/* bound of the rate entry checks */
#define BF_PERIOD		6250	/* 25 ms in 4 us units */
#define BF_AMT_FIRST		34	/* entries of the peers without key */
#define BF_AMT_LAST		60
#define BF_AMT_N		64
#define BF_AMT_ATTR		0x8004

/* Seven words written by the code at the start (§1.1, §5) */
static const u16 bf_fixed[7] = {
	0x41c2, 0x0000, 0x0017, 0x024b, 0x0097, 0x0500, 0x0000,
};
#define BF_FIXED_OFF		0x0f6
#define BF_TBL_OFF		0x120

/* Microcode counters (15b §4.2, struct macstat of d11.h) */
static const u16 bf_mc[5] = {
	0x0e0,	/* txallfrm */
	0x0ea,	/* txbcnfrm */
	0x0e6,	/* txackfrm */
	0x0e4,	/* txctsfrm */
	0x0e2,	/* txrtsfrm */
};

/* Guard of F2: window before the write, window after (turns of 1 s) */
#define BF_G_BEFORE_S		30
#define BF_G_AFTER_S		60

enum { BF_G_NONE, BF_G_BEFORE, BF_G_AFTER, BF_G_DONE };

/* NDP announcement: control frame of subtype 5 */
#define BF_FC_NDPA		0x0054

struct bf_link {
	struct ieee80211_sta *sta;	/* only compared, never dereferenced late */
	bool tx_role, rx_role;		/* roles agreed at the setting (§3.5 1) */
	bool tx_est;			/* step 4 written */
	bool rx_set;			/* step 5 sub-block words written */
	bool vht;
	u8 sts;				/* bits 15:13 of the peer */
	int amt;			/* entry whose §1.2 word carries the link */
	bool amt_ours;			/* entry of 34..60 written by step 5 */
	u16 w[BF_SUB_WORDS];		/* sub-block words as written */
	u8 bw;
};

struct brcms_ac_bf {
	const struct firmware *fw;
	u16 words[16];
	bool words_ok;
	const char *words_why;
	int permitted;			/* §3.9, -1 unknown */
	const char *perm_why;

	u16 B;				/* 0: no block */
	bool armed;			/* general words written */
	bool dead;			/* guard tripped: closed until reload */
	bool en;			/* "in service" (§3.4) */
	bool tx_ok;			/* frames may be marked (stage 4) */
	bool wrote_e8;			/* 0xE8 and 0x104 written (two chains) */

	struct brcms_ac_bfx_links lt;
	struct bf_link lk[AC_BFX_NLINK];

	/* F1 */
	bool f1_valid;
	u16 f1_sub[AC_BFX_NLINK][BF_SUB_WORDS];
	u16 f1_gen[BF_NGEN];
	u16 f1_6e0;
	u32 f1_n;

	/* guard of F2 */
	int g_phase;
	unsigned int g_turns;
	bool g_prev_ok;
	u16 g_prev[5];
	u32 g_prev_host;
	u32 g_own[2];			/* own frames: before, after */
	u32 g_all[2];
	bool g_links;			/* a link existed during the window */

	/* counters */
	u32 links_set, links_tx, links_rx, links_removed, no_link, amt_words;
	u32 amt_full, amt_cleared, pending;
	u32 cnt[AC_BFC_N];
	u32 st_stbc_n, st_stbc_ack, st_bf_n, st_bf_ack;
	u32 rx_stbc, rx_cbf, rx_ndpa, rx_ht_stbc;
	u32 hdr_logged[2];
	u32 phytxerr0;
	struct dentry *dbg;
};

bool brcms_ac_bf_logs(void)
{
	return ac_bf || ac_stbc_tx || ac_stbc_rx;
}

bool brcms_ac_stbc_tx(void)
{
	return ac_stbc_tx;
}

static unsigned int bf_level(struct brcms_ac *ac)
{
	return ac->bf && !ac->bf->dead ? min_t(uint, ac_bf, 4) : 0;
}

/* ---------------------------------------------------------------------- */
/* Load, capabilities                                                      */
/* ---------------------------------------------------------------------- */

void brcms_ac_bf_load(struct brcms_ac *ac)
{
	struct brcms_ac_bf *b;
	int i, ret;

	if (!brcms_ac_bf_logs())
		return;
	b = kzalloc(sizeof(*b), GFP_KERNEL);
	if (!b)
		return;
	ac->bf = b;
	b->permitted = -1;
	for (i = 0; i < AC_BFX_NLINK; i++)
		b->lk[i].amt = -1;
	if (ac_bf) {
		ret = firmware_request_nowarn(&b->fw, BF_FW, &ac->core->dev);
		if (ret) {
			b->words_why = "file missing (a1470-fwcutter)";
		} else if (b->fw->size != BF_FW_LEN) {
			b->words_why = "file of a wrong size";
			release_firmware(b->fw);
			b->fw = NULL;
		} else {
			for (i = 0; i < 16; i++)
				b->words[i] = b->fw->data[2 * i] |
					      b->fw->data[2 * i + 1] << 8;
			b->words_ok = true;
		}
		b->permitted = brcms_ac_clm_bf_permitted(ac, &b->perm_why);
	}
	ac_info(ac, "J9-37-P: STBC reception %s, STBC transmission %s, beamforming stage %u%s; table of the 16 block words %s; country permission of beamforming (clean-room spec 37 §3.9) %s%s\n",
		ac_stbc_rx ? "announced (ac_stbc_rx=1)" : "closed",
		ac_stbc_tx ? "open (ac_stbc_tx=1, with the country table)" : "closed",
		min_t(uint, ac_bf, 4), ac_bf > 4 ? " (asked above 4: 4)" : "",
		!ac_bf ? "not asked" : b->words_ok ? "loaded" : b->words_why,
		b->permitted < 0 ? "unknown: " : b->permitted ? "bit 3 at 1, permitted" :
		"bit 3 at 0, REFUSED", b->permitted < 0 && b->perm_why ?
		b->perm_why : "");
	if (ac_bf && !b->words_ok)
		ac_warn(ac, "J9-37-P: without %s the general words are not written and no role is announced (clean-room spec 37 §4): only the read of F1\n",
			BF_FW);
}

void brcms_ac_bf_release(struct brcms_ac *ac)
{
	struct brcms_ac_bf *b = ac->bf;

	if (!b)
		return;
	release_firmware(b->fw);
	kfree(b);
	ac->bf = NULL;
}

/*
 * Capabilities (clean-room spec 37 §3.3, §3.4 point 2), at the registration: RX STBC
 * of one stream (HT bits 9:8, VHT bits 10:8); TX STBC (HT bit 7, VHT bit 7)
 * with two chains or more; beamformee (VHT bit 12, bits 15:13 = 2) from
 * stage 2; beamformer (bit 11, bits 18:16 = TX chains - 1) from stage 3,
 * with the table of the 16 words loaded. The HT element keeps its
 * beamforming field at zero, as the original driver. The link adaptation
 * bits 27:26 are left at 0 (implementation choice: no MFB handled here; F3 and F4
 * ask for bits 11, 12, 15:13 and 18:16 only).
 */
void brcms_ac_bf_caps(struct brcms_ac *ac, struct ieee80211_sta_ht_cap *ht,
		      struct ieee80211_sta_vht_cap *vht, int ntx)
{
	unsigned int lvl = bf_level(ac);
	u32 h0 = ht->cap, v0 = vht->cap;

	if (!ac->bf)
		return;
	if (ac_stbc_rx) {
		ht->cap |= 1 << IEEE80211_HT_CAP_RX_STBC_SHIFT;
		if (vht->vht_supported)
			vht->cap |= IEEE80211_VHT_CAP_RXSTBC_1;
	}
	if (ac_stbc_tx && ntx >= 2) {
		ht->cap |= IEEE80211_HT_CAP_TX_STBC;
		if (vht->vht_supported)
			vht->cap |= IEEE80211_VHT_CAP_TXSTBC;
	}
	if (!ac->bf->words_ok)
		lvl = min(lvl, 1u);
	if (vht->vht_supported && lvl >= 2)
		vht->cap |= IEEE80211_VHT_CAP_SU_BEAMFORMEE_CAPABLE |
			    2 << IEEE80211_VHT_CAP_BEAMFORMEE_STS_SHIFT;
	if (vht->vht_supported && lvl >= 3 && ntx >= 2)
		vht->cap |= IEEE80211_VHT_CAP_SU_BEAMFORMER_CAPABLE |
			    (ntx - 1) << IEEE80211_VHT_CAP_SOUNDING_DIMENSIONS_SHIFT;
	ac_info(ac, "J9-37-S1: capabilities: HT %04x -> %04x (TX_STBC %u, RX_STBC %u), VHT %08x -> %08x (TXSTBC %u, RXSTBC %u, beamformer %u, beamformee %u, beamformee STS %u, sounding dimensions %u)%s\n",
		h0, ht->cap, !!(ht->cap & IEEE80211_HT_CAP_TX_STBC),
		(ht->cap & IEEE80211_HT_CAP_RX_STBC) >> IEEE80211_HT_CAP_RX_STBC_SHIFT,
		v0, vht->cap, !!(vht->cap & IEEE80211_VHT_CAP_TXSTBC),
		(vht->cap & IEEE80211_VHT_CAP_RXSTBC_MASK) >> IEEE80211_VHT_CAP_RXSTBC_SHIFT,
		!!(vht->cap & IEEE80211_VHT_CAP_SU_BEAMFORMER_CAPABLE),
		!!(vht->cap & IEEE80211_VHT_CAP_SU_BEAMFORMEE_CAPABLE),
		(vht->cap & IEEE80211_VHT_CAP_BEAMFORMEE_STS_MASK) >>
		IEEE80211_VHT_CAP_BEAMFORMEE_STS_SHIFT,
		(vht->cap & IEEE80211_VHT_CAP_SOUNDING_DIMENSIONS_MASK) >>
		IEEE80211_VHT_CAP_SOUNDING_DIMENSIONS_SHIFT,
		vht->vht_supported ? "" : " (no VHT on this radio: beamforming not announced)");
}

/* ---------------------------------------------------------------------- */
/* Shared memory: F1, general words (F2), guard                            */
/* ---------------------------------------------------------------------- */

static u16 bf_addr(struct brcms_ac_bf *b, unsigned int off)
{
	return 2 * b->B + off;
}

static u16 bf_sub(struct brcms_ac_bf *b, int i, unsigned int off)
{
	return 2 * (b->B + BF_SUB_WORDS * i) + off;
}

/* Non-zero words of a region, for the log: count and the first four */
static void bf_nz(char *s, size_t n, const u16 *w, unsigned int nw,
		  unsigned int off0)
{
	unsigned int i, k = 0, len;

	for (i = 0; i < nw; i++)
		k += !!w[i];
	len = scnprintf(s, n, "%u not zero", k);
	k = 0;
	for (i = 0; i < nw && k < 4; i++) {
		if (!w[i])
			continue;
		len += scnprintf(s + len, n - len, "%s%03x=%04x", k ? " " : ": ",
				 off0 + 2 * i, w[i]);
		k++;
	}
}

/* F1: read only, before any write; mutex held, MAC running */
static bool bf_f1(struct brcms_ac *ac)
{
	struct brcms_ac_bf *b = ac->bf;
	char s1[96], s2[96];
	unsigned int i, j, nz = 0;
	u16 B = brcms_ac_read_shm(ac, AC_M_BF_PTR);

	b->B = 0;
	if (!B || 2 * (u32)B + BF_GEN_END > BF_SHM_END) {
		ac_err(ac, "J9-37-F1: SHM 0x0b0 = %04x: %s; nothing is written\n",
		       B, B ? "block beyond the shared memory bound 0x2000" :
		       "no beamforming block");
		return false;
	}
	b->B = B;
	for (i = 0; i < AC_BFX_NLINK; i++)
		for (j = 0; j < BF_SUB_WORDS; j++) {
			b->f1_sub[i][j] = brcms_ac_read_shm(ac, bf_sub(b, i, 2 * j));
			nz += !!b->f1_sub[i][j];
		}
	for (j = 0; j < BF_NGEN; j++)
		b->f1_gen[j] = brcms_ac_read_shm(ac, bf_addr(b, BF_GEN_FIRST + 2 * j));
	b->f1_6e0 = brcms_ac_read_shm(ac, AC_M_BF_6E0);
	b->f1_valid = true;
	if (b->f1_n++ < 4 || !ac->quiet) {
		bf_nz(s1, sizeof(s1), &b->f1_sub[0][0],
		      AC_BFX_NLINK * BF_SUB_WORDS, 0);
		bf_nz(s2, sizeof(s2), b->f1_gen, BF_NGEN, BF_GEN_FIRST);
		ac_info(ac, "J9-37-F1: SHM 0x0b0 = %04x: block at byte %04x, end of the general words %04x (bound %04x): ok; before any write: link sub-blocks (7 x 16 words) %s; general words 0x0e0-0x13e %s; word 0x6e0 %04x (bit 8 %u); full read-back in debugfs a1470/bf\n",
			B, 2 * B, 2 * B + BF_GEN_END, BF_SHM_END, s1, s2,
			b->f1_6e0, !!(b->f1_6e0 & 0x100));
	}
	return true;
}

static u8 bf_tx_mask(struct brcms_ac *ac)
{
	return brcms_ac_tx_inservice(ac);
}

/* §3.4 point 3 steps 2 to 6, with the read-back of F2; mutex held */
static void bf_arm(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_bf *b = ac->bf;
	unsigned int ntx = hweight8(bf_tx_mask(ac)), i, bad = 0;
	u16 e8 = 0, w104 = 0, v;
	bool tbl_ok = true, fix_ok = true;

	if (!b->B || !b->words_ok || b->dead)
		return;
	brcms_ac_write_shm(ac, bf_addr(b, 0xe0), BF_PERIOD);			/* 2 */
	b->wrote_e8 = false;
	if (ntx < 2) {								/* 3 */
		b->en = false;
	} else if (ntx == 2) {
		e8 = (u16)bf_tx_mask(ac) << 6 | 0x8002;
		w104 = (u16)bf_tx_mask(ac) << 6 | 0x8003;
		brcms_ac_write_shm(ac, bf_addr(b, 0xe8), e8);
		brcms_ac_write_shm(ac, bf_addr(b, 0x104), w104);
		b->wrote_e8 = true;
	}
	brcms_ac_write_shm(ac, bf_addr(b, 0xe4),				/* 4 */
			   hweight8(brcms_ac_rx_chains(ac)) - 1);
	v = brcms_ac_read_shm(ac, AC_M_BF_6E0);				/* 5 */
	brcms_ac_write_shm(ac, AC_M_BF_6E0, v & ~0x0100);
	for (i = 0; i < 16; i++)						/* 6 */
		brcms_ac_write_shm(ac, bf_addr(b, BF_TBL_OFF + 2 * i), b->words[i]);
	for (i = 0; i < 7; i++)
		brcms_ac_write_shm(ac, bf_addr(b, BF_FIXED_OFF + 2 * i), bf_fixed[i]);
	b->armed = true;

	/* F2 read-back */
	for (i = 0; i < 16; i++)
		tbl_ok &= brcms_ac_read_shm(ac, bf_addr(b, BF_TBL_OFF + 2 * i)) ==
			  b->words[i];
	for (i = 0; i < 7; i++)
		fix_ok &= brcms_ac_read_shm(ac, bf_addr(b, BF_FIXED_OFF + 2 * i)) ==
			  bf_fixed[i];
	bad += brcms_ac_read_shm(ac, bf_addr(b, 0xe0)) != BF_PERIOD;
	bad += brcms_ac_read_shm(ac, bf_addr(b, 0xe4)) !=
	       hweight8(brcms_ac_rx_chains(ac)) - 1;
	bad += !tbl_ok + !fix_ok;
	ac_info(ac, "J9-37-F2: general words written (%s), TX chains %x (%u), RX chains %x: 0x0e0 %u (6250 expected), 0x0e4 %u (%u expected), 0x0e8/0x104 %s, word 0x6e0 %04x -> %04x, seven words 0x0f6-0x102 %s, 16 words 0x120-0x13e %s; links set %u, roles announced: beamformee %s, beamformer %s: %s\n",
		why, bf_tx_mask(ac), ntx, brcms_ac_rx_chains(ac),
		brcms_ac_read_shm(ac, bf_addr(b, 0xe0)),
		brcms_ac_read_shm(ac, bf_addr(b, 0xe4)),
		hweight8(brcms_ac_rx_chains(ac)) - 1,
		b->wrote_e8 ? "written (two chains)" : ntx < 2 ? "not written, \"in service\" removed (one chain)" :
		"not written (three chains)", v,
		brcms_ac_read_shm(ac, AC_M_BF_6E0), fix_ok ? "read back" : "DIFFER",
		tbl_ok ? "equal to the file" : "DIFFER FROM THE FILE",
		brcms_ac_bfx_link_count(&b->lt), bf_level(ac) >= 2 ? "yes" : "no",
		bf_level(ac) >= 3 ? "yes" : "no", bad ? "DIFFERS" : "ok");
}

/* Words written by bf_arm put back to their state of F1 (guard of F2) */
static void bf_unarm(struct brcms_ac *ac)
{
	struct brcms_ac_bf *b = ac->bf;
	unsigned int j;

	if (!b->B || !b->f1_valid)
		return;
	for (j = 0; j < BF_NGEN; j++) {
		unsigned int off = BF_GEN_FIRST + 2 * j;

		if (off == 0xe0 || off == 0xe4 ||
		    (b->wrote_e8 && (off == 0xe8 || off == 0x104)) ||
		    (off >= BF_FIXED_OFF && off < BF_FIXED_OFF + 14) ||
		    off >= BF_TBL_OFF)
			brcms_ac_write_shm(ac, bf_addr(b, off), b->f1_gen[j]);
	}
	brcms_ac_write_shm(ac, AC_M_BF_6E0, b->f1_6e0);
	b->armed = false;
}

static void bf_tx_update(struct brcms_ac *ac)
{
	struct brcms_ac_bf *b = ac->bf;

	WRITE_ONCE(b->tx_ok, bf_level(ac) >= 4 && b->armed && !b->dead &&
			     b->en && b->permitted == 1 && b->words_ok);
}

/* Own frames of the microcode since the last call: guard of F2 */
static u32 bf_own(struct brcms_ac *ac, u32 *all)
{
	struct brcms_ac_bf *b = ac->bf;
	u16 c[5], d[5];
	u32 host = ac->st.tx, dh;
	int i, own;

	for (i = 0; i < 5; i++)
		c[i] = brcms_ac_read_shm(ac, bf_mc[i]);
	if (!b->g_prev_ok) {
		memcpy(b->g_prev, c, sizeof(c));
		b->g_prev_host = host;
		b->g_prev_ok = true;
		*all = 0;
		return 0;
	}
	for (i = 0; i < 5; i++)
		d[i] = c[i] - b->g_prev[i];
	dh = host - b->g_prev_host;
	memcpy(b->g_prev, c, sizeof(c));
	b->g_prev_host = host;
	*all = d[0];
	own = (int)d[0] - d[1] - d[2] - d[3] - d[4] - (int)dh;
	return own > 0 ? own : 0;
}

/* ---------------------------------------------------------------------- */
/* Links (§3.5)                                                            */
/* ---------------------------------------------------------------------- */

static void bf_amt_word(struct brcms_ac *ac, int entry, int link)
{
	u16 a = AC_M_BF_AMT + 2 * entry;
	u16 old = brcms_ac_read_shm(ac, a);

	brcms_ac_write_shm(ac, a, brcms_ac_bfx_amt_word(old, link));
	ac->bf->amt_words++;
}

static int bf_amt_find(struct brcms_ac *ac, const u8 *addr, u16 *attr)
{
	u32 w0, w1;
	u8 a[ETH_ALEN];
	int n;

	for (n = 0; n < BF_AMT_N; n++) {
		brcms_ac_amt_read(ac, n, &w0, &w1);
		a[0] = w0;
		a[1] = w0 >> 8;
		a[2] = w0 >> 16;
		a[3] = w0 >> 24;
		a[4] = w1;
		a[5] = w1 >> 8;
		if ((w1 >> 16) && ether_addr_equal(a, addr)) {
			*attr = w1 >> 16;
			return n;
		}
	}
	return -1;
}

/* Step 4: sub-block of the beamformer role; MAC suspended here */
static void bf_write_tx(struct brcms_ac *ac, int i)
{
	struct brcms_ac_bf *b = ac->bf;
	struct bf_link *l = &b->lk[i];
	const u8 *bss = ac->bssid;
	unsigned int k;

	l->bw = brcms_ac_cs_bw(ac->chanspec) - AC_BW_20;
	if (l->bw > 2)
		l->bw = 0;
	l->w[0x08 / 2] = brcms_ac_bfx_w08(l->vht);
	l->w[0x0a / 2] = brcms_ac_bfx_w0a(hweight8(bf_tx_mask(ac)) == 3, l->sts,
					  l->vht, false);
	l->w[0x0c / 2] = brcms_ac_bfx_w0c(l->vht, l->bw);
	for (k = 0; k < 3; k++)
		l->w[0x12 / 2 + k] = bss[2 * k] | bss[2 * k + 1] << 8;
	brcms_ac_mac_suspend(ac);
	for (k = 0x08; k <= 0x16; k += 2)
		if (k != 0x0e && k != 0x10)
			brcms_ac_write_shm(ac, bf_sub(b, i, k), l->w[k / 2]);
	brcms_ac_mac_enable(ac);
	l->tx_est = true;
}

/* Step 5, sub-block part: words +0x0E and +0x10 */
static void bf_write_rx(struct brcms_ac *ac, int i)
{
	struct brcms_ac_bf *b = ac->bf;
	struct bf_link *l = &b->lk[i];

	l->bw = brcms_ac_cs_bw(ac->chanspec) - AC_BW_20;
	if (l->bw > 2)
		l->bw = 0;
	l->w[0x0e / 2] = AC_BFX_W0E;
	l->w[0x10 / 2] = brcms_ac_bfx_w10(l->vht, l->bw);
	brcms_ac_write_shm(ac, bf_sub(b, i, 0x0e), l->w[0x0e / 2]);
	brcms_ac_write_shm(ac, bf_sub(b, i, 0x10), l->w[0x10 / 2]);
	l->rx_set = true;
}

static void bf_log_link(struct brcms_ac *ac, int i, const u8 *addr,
			const char *what)
{
	struct brcms_ac_bf *b = ac->bf;
	struct bf_link *l = &b->lk[i];
	u16 r[BF_SUB_WORDS];
	unsigned int k;
	bool ok = true;

	for (k = 0; k < BF_SUB_WORDS; k++) {
		r[k] = brcms_ac_read_shm(ac, bf_sub(b, i, 2 * k));
		if ((l->tx_est && k >= 4 && k <= 0x16 / 2 && k != 7 && k != 8) ||
		    (l->rx_set && (k == 7 || k == 8)))
			ok &= r[k] == l->w[k];
	}
	ac_info(ac, "J9-37-F4: %s: link %d for %pM (%s, beamformee STS of the peer %u): beamformer side %s, beamformee side %s; sub-block at %04x: +00 %04x, +08 %04x, +0a %04x, +0c %04x, +0e %04x, +10 %04x, +12 %04x %04x %04x; read back %s; address entry %d; \"in service\" %u; channel width %u MHz\n",
		what, i, addr, l->vht ? "VHT" : "HT", l->sts,
		l->tx_est ? "established" : l->tx_role ? "PENDING" : "no",
		l->rx_set ? "written" : l->rx_role ? "PENDING" : "no",
		bf_sub(b, i, 0), r[0], r[4], r[5], r[6], r[7], r[8], r[9],
		r[10], r[11], ok ? "as written" : "DIFFERS", l->amt, b->en,
		20 << l->bw);
}

static void bf_link_open_peer(struct brcms_ac *ac, int i, const u8 *addr);

/* Writes of a link set before the arming, or again after a core init */
static void bf_link_write(struct brcms_ac *ac, int i, const u8 *addr,
			  const char *what)
{
	struct brcms_ac_bf *b = ac->bf;
	struct bf_link *l = &b->lk[i];
	struct brcms_ac_sta *s;
	u16 attr;
	int e;

	if (!b->armed || !ac->hw_up)
		return;
	if (l->tx_role)
		bf_write_tx(ac, i);
	if (l->rx_role)
		bf_write_rx(ac, i);
	/* the §1.2 word of the peer's entry, found again after a core init */
	if (l->amt < 0 || l->amt_ours) {
		e = bf_amt_find(ac, addr, &attr);
		if (e >= 0 && (attr & BF_AMT_ATTR) == BF_AMT_ATTR) {
			l->amt = e;
			bf_amt_word(ac, e, i);
		} else if (l->amt_ours) {
			/* entry of 34..60 wiped by the core init: again */
			l->amt = -1;
			l->amt_ours = false;
			bf_link_open_peer(ac, i, addr);
		}
	} else {
		bf_amt_word(ac, l->amt, i);
	}
	if (l->tx_est && l->sta) {
		s = (void *)l->sta->drv_priv;
		WRITE_ONCE(s->bf_link1, i + 1);
	}
	bf_log_link(ac, i, addr, what);
}

/* Step 5, address part, for a peer without a key of the core */
static void bf_link_open_peer(struct brcms_ac *ac, int i, const u8 *addr)
{
	struct brcms_ac_bf *b = ac->bf;
	struct bf_link *l = &b->lk[i];
	u32 w0, w1;
	u16 attr;
	int e;

	if (!b->armed || !ac->hw_up || !l->rx_role)
		return;
	e = bf_amt_find(ac, addr, &attr);
	if (e >= 0) {
		if ((attr & BF_AMT_ATTR) != BF_AMT_ATTR)
			brcms_ac_amt_write(ac, e, addr, attr | BF_AMT_ATTR);
	} else {
		for (e = BF_AMT_FIRST; e <= BF_AMT_LAST; e++) {
			brcms_ac_amt_read(ac, e, &w0, &w1);
			if (!w0 && !w1)
				break;
		}
		if (e > BF_AMT_LAST) {
			b->amt_full++;
			ac_warn(ac, "J9-37-F4: link %d for %pM: no free address entry in 34..60\n",
				i, addr);
			return;
		}
		brcms_ac_amt_write(ac, e, addr, BF_AMT_ATTR);
		l->amt_ours = true;
	}
	l->amt = e;
	bf_amt_word(ac, e, i);
	ac_info(ac, "J9-37-F4: link %d for %pM without a key of the core: address entry %d%s, word %03x = %04x\n",
		i, addr, e, l->amt_ours ? " (written, 34..60)" : "",
		AC_M_BF_AMT + 2 * e, brcms_ac_read_shm(ac, AC_M_BF_AMT + 2 * e));
}

static bool bf_peer_has_key(struct brcms_ac *ac, const u8 *addr)
{
	int s;

	for (s = AC_KEY_FIRST_PAIR; s < AC_KEY_NSLOT; s++)
		if (ac->keys[s].conf && !ac->keys[s].closing &&
		    ether_addr_equal(ac->keys[s].addr, addr))
			return true;
	return false;
}

/* §3.5 steps 1 to 5 at the association; mutex held */
static void bf_link_set(struct brcms_ac *ac, struct ieee80211_sta *sta)
{
	struct brcms_ac_bf *b = ac->bf;
	const struct ieee80211_sta_vht_cap *vc = &sta->deflink.vht_cap;
	unsigned int lvl = bf_level(ac);
	bool cap_tx = lvl >= 3 && b->words_ok, cap_rx = lvl >= 2 && b->words_ok;
	bool peer_bfee, peer_bfer, tx, rx;
	struct bf_link *l;
	int i;

	if (!vc->vht_supported)
		return;			/* §3.5: no link for an HT peer */
	peer_bfee = vc->cap & (IEEE80211_VHT_CAP_SU_BEAMFORMEE_CAPABLE |
			       IEEE80211_VHT_CAP_MU_BEAMFORMEE_CAPABLE);
	peer_bfer = vc->cap & (IEEE80211_VHT_CAP_SU_BEAMFORMER_CAPABLE |
			       IEEE80211_VHT_CAP_MU_BEAMFORMER_CAPABLE);
	tx = cap_tx && peer_bfee;
	rx = cap_rx && peer_bfer;
	if (!tx && !rx) {						/* 1 */
		if (lvl >= 2)
			ac_info(ac, "J9-37-F3: %pM associated: no role agreed (peer beamformee %u, beamformer %u; ours: beamformer %u, beamformee %u): no link\n",
				sta->addr, peer_bfee, peer_bfer, cap_tx, cap_rx);
		return;
	}
	if (hweight8(bf_tx_mask(ac)) > 1)				/* 2 */
		b->en = true;
	i = brcms_ac_bfx_link_get(&b->lt, sta->addr);			/* 3 */
	if (i < 0) {
		b->no_link++;
		ac_warn(ac, "J9-37-F11: %pM: the seven links are taken: no link, no sounding, no beamforming for this peer\n",
			sta->addr);
		return;
	}
	l = &b->lk[i];
	memset(l, 0, sizeof(*l));
	l->amt = -1;
	l->sta = sta;
	l->vht = true;
	l->sts = (vc->cap & IEEE80211_VHT_CAP_BEAMFORMEE_STS_MASK) >>
		 IEEE80211_VHT_CAP_BEAMFORMEE_STS_SHIFT;
	l->tx_role = tx;
	l->rx_role = rx;
	b->links_set++;
	b->links_tx += tx;
	b->links_rx += rx;
	if (!b->armed) {
		b->pending++;
		bf_log_link(ac, i, sta->addr, "set, writes pending until the general words are written");
	} else {
		bf_link_write(ac, i, sta->addr, "set at the association");	/* 4, 5 */
	}
	bf_tx_update(ac);
}

/* §3.5 step 7; mutex held */
static void bf_link_remove(struct brcms_ac *ac, struct ieee80211_sta *sta)
{
	static const u8 zero[ETH_ALEN];
	struct brcms_ac_bf *b = ac->bf;
	struct brcms_ac_sta *s = (void *)sta->drv_priv;
	struct bf_link *l;
	u16 w = 0;
	int i = brcms_ac_bfx_link_find(&b->lt, sta->addr);

	WRITE_ONCE(s->bf_link1, 0);
	if (i < 0)
		return;
	l = &b->lk[i];
	l->tx_est = false;
	if (ac->hw_up && b->B) {
		if (l->amt >= BF_AMT_FIRST && l->amt <= BF_AMT_LAST && l->amt_ours)
			brcms_ac_amt_write(ac, l->amt, zero, 0);
		if (l->amt >= 0) {
			bf_amt_word(ac, l->amt, -1);
			w = brcms_ac_read_shm(ac, AC_M_BF_AMT + 2 * l->amt);
		}
	}
	ac_info(ac, "J9-37-F10: %pM gone: link %d given back; address entry %d%s, word %s%04x (bits 15:12 %x, expected 0); links left %u\n",
		sta->addr, i, l->amt, l->amt_ours ? " emptied (34..60)" : "",
		l->amt >= 0 ? "" : "none ", w, w >> 12,
		brcms_ac_bfx_link_count(&b->lt) - 1);
	b->links_removed++;
	memset(l, 0, sizeof(*l));
	l->amt = -1;
	brcms_ac_bfx_link_put(&b->lt, i);
	if (!brcms_ac_bfx_link_count(&b->lt))
		b->en = false;
	bf_tx_update(ac);
}

void brcms_ac_bf_sta(struct brcms_ac *ac, struct ieee80211_vif *vif,
		     struct ieee80211_sta *sta, enum ieee80211_sta_state old,
		     enum ieee80211_sta_state new)
{
	int i;

	if (!ac->bf)
		return;
	mutex_lock(&ac->mtx);
	if (old == IEEE80211_STA_AUTH && new == IEEE80211_STA_ASSOC) {
		bf_link_set(ac, sta);
	} else if (old == IEEE80211_STA_ASSOC && new == IEEE80211_STA_AUTHORIZED) {
		/* §3.5 step 5: a peer without a key of the core at this point */
		i = brcms_ac_bfx_link_find(&ac->bf->lt, sta->addr);
		if (i >= 0 && !bf_peer_has_key(ac, sta->addr) &&
		    ac->bf->lk[i].amt < 0)
			bf_link_open_peer(ac, i, sta->addr);
	} else if (old == IEEE80211_STA_ASSOC && new == IEEE80211_STA_AUTH) {
		bf_link_remove(ac, sta);
	}
	mutex_unlock(&ac->mtx);
}

/*
 * §3.5 step 6: the address entry of a peer written with its key (clean-room spec 24
 * §3.1, attributes 0x8004): its §1.2 word gets the link when one exists for
 * the address. The link is not marked "established on the transmit side"
 * here (particularity of the original, not copied). An entry reused without
 * a link has a stale bit 12 cleared (implementation choice). Mutex held.
 */
void brcms_ac_bf_key_amt(struct brcms_ac *ac, int entry, const u8 *addr)
{
	struct brcms_ac_bf *b = ac->bf;
	u16 w;
	int i;

	if (!b || entry < 0 || entry >= BF_AMT_N)
		return;
	i = brcms_ac_bfx_link_find(&b->lt, addr);
	w = brcms_ac_read_shm(ac, AC_M_BF_AMT + 2 * entry);
	if (i < 0) {
		if (w & 0x1000) {
			brcms_ac_write_shm(ac, AC_M_BF_AMT + 2 * entry,
					   brcms_ac_bfx_amt_word(w, -1));
			b->amt_cleared++;
		}
		if (bf_level(ac) >= 2)
			ac_info(ac, "J9-37-F4: key of %pM in address entry %d: no link, word %03x %04x -> %04x (bits 15:12 expected 0)\n",
				addr, entry, AC_M_BF_AMT + 2 * entry, w,
				brcms_ac_read_shm(ac, AC_M_BF_AMT + 2 * entry));
		return;
	}
	b->lk[i].amt = entry;
	b->lk[i].amt_ours = false;
	if (!b->armed) {
		/* written with the sub-block, once the general words are */
		ac_info(ac, "J9-37-F4: key of %pM in address entry %d: link %d, word %03x left at %04x until the general words are written\n",
			addr, entry, i, AC_M_BF_AMT + 2 * entry, w);
		return;
	}
	bf_amt_word(ac, entry, i);
	ac_info(ac, "J9-37-F4: key of %pM in address entry %d: link %d, word %03x %04x -> %04x (bit 12 expected 1, bits 15:13 = %d, bits 11:0 kept)\n",
		addr, entry, i, AC_M_BF_AMT + 2 * entry, w,
		brcms_ac_read_shm(ac, AC_M_BF_AMT + 2 * entry), i);
}

/* ---------------------------------------------------------------------- */
/* Start, stop, chain changes, watchdog                                    */
/* ---------------------------------------------------------------------- */

/*
 * Start ("mise en marche", §3.4 point 3), mutex held, MAC running: F1,
 * then the general words at once when the guard already passed during this
 * load, else after the window "before" of the guard (bf_turn). Links kept
 * across a warm restart are written again (§3.5: "à chaque init").
 */
void brcms_ac_bf_up(struct brcms_ac *ac)
{
	struct brcms_ac_bf *b = ac->bf;
	int i;

	if (!b)
		return;
	b->armed = false;
	b->g_prev_ok = false;
	b->phytxerr0 = ac->st.phytxerr;
	if (!ac_bf || !bf_f1(ac) || b->dead) {
		bf_tx_update(ac);
		return;
	}
	if (!b->words_ok) {
		bf_tx_update(ac);
		return;
	}
	if (b->g_phase == BF_G_DONE) {
		bf_arm(ac, "start, guard already passed");
		for (i = 0; i < AC_BFX_NLINK; i++)
			if (b->lt.used[i])
				bf_link_write(ac, i, b->lt.addr[i], "written again after the init");
	} else {
		b->g_phase = BF_G_BEFORE;
		b->g_turns = 0;
		memset(b->g_own, 0, sizeof(b->g_own));
		memset(b->g_all, 0, sizeof(b->g_all));
		b->g_links = false;
		ac_info(ac, "J9-37-F2: guard: %u s of counting before the general words are written, %u s after\n",
			BF_G_BEFORE_S, BF_G_AFTER_S);
	}
	bf_tx_update(ac);
}

/* §3.4 point 4: list emptied, "in service" removed, nothing written */
void brcms_ac_bf_down(struct brcms_ac *ac)
{
	struct brcms_ac_bf *b = ac->bf;
	int i;

	if (!b)
		return;
	for (i = 0; i < AC_BFX_NLINK; i++) {
		memset(&b->lk[i], 0, sizeof(b->lk[i]));
		b->lk[i].amt = -1;
		brcms_ac_bfx_link_put(&b->lt, i);
	}
	b->en = false;
	b->armed = false;
	if (b->g_phase != BF_G_DONE)
		b->g_phase = BF_G_NONE;
	bf_tx_update(ac);
}

/* §3.4 point 5 (clean-room spec 28b), after the change is applied; mutex held */
void brcms_ac_bf_txchains(struct brcms_ac *ac, u8 prev, u8 now)
{
	struct brcms_ac_bf *b = ac->bf;
	struct bf_link *l;
	u16 w;
	int i;

	if (!b || !b->armed)
		return;
	if (hweight8(now) < 2) {
		b->en = false;
	} else {
		brcms_ac_mac_suspend(ac);
		for (i = 0; i < AC_BFX_NLINK; i++) {
			l = &b->lk[i];
			if (!b->lt.used[i] || !l->tx_est)
				continue;
			l->w[0x0a / 2] = brcms_ac_bfx_w0a(hweight8(now) == 3, l->sts,
							  l->vht, false);
			brcms_ac_write_shm(ac, bf_sub(b, i, 0x0a), l->w[0x0a / 2]);
			w = brcms_ac_read_shm(ac, bf_sub(b, i, 0));
			brcms_ac_write_shm(ac, bf_sub(b, i, 0), w & ~0x0100);
		}
		if (hweight8(now) == 2) {
			brcms_ac_write_shm(ac, bf_addr(b, 0xe8), (u16)now << 6 | 0x8002);
			brcms_ac_write_shm(ac, bf_addr(b, 0x104), (u16)now << 6 | 0x8003);
			b->wrote_e8 = true;
		}
		brcms_ac_mac_enable(ac);
		b->en = brcms_ac_bfx_link_count(&b->lt) > 0;
	}
	bf_tx_update(ac);
	ac_info(ac, "J9-37: TX chains %x -> %x: links rewritten, sounding to do again; \"in service\" %u; beamformed frames %s (three chains in service needed)\n",
		prev, now, b->en, hweight8(now) == 3 && READ_ONCE(b->tx_ok) ?
		"allowed" : "not sent");
}

/* Watchdog turn (1 s), mutex held: the guard of F2 */
void brcms_ac_bf_turn(struct brcms_ac *ac)
{
	struct brcms_ac_bf *b = ac->bf;
	u32 own, all;
	int ph, i;

	if (!b || !b->B || (b->g_phase != BF_G_BEFORE && b->g_phase != BF_G_AFTER))
		return;
	ph = b->g_phase == BF_G_BEFORE ? 0 : 1;
	own = bf_own(ac, &all);
	b->g_own[ph] += own;
	b->g_all[ph] += all;
	b->g_links |= brcms_ac_bfx_link_count(&b->lt) > 0;
	b->g_turns++;
	if (!ph && b->g_turns >= BF_G_BEFORE_S) {
		bf_arm(ac, "after the window of the guard");
		b->g_phase = BF_G_AFTER;
		b->g_turns = 0;
		for (i = 0; i < AC_BFX_NLINK; i++)
			if (b->lt.used[i])
				bf_link_write(ac, i, b->lt.addr[i], "written once the general words are");
		bf_tx_update(ac);
		return;
	}
	if (!ph || b->g_turns < BF_G_AFTER_S)
		return;
	b->g_phase = BF_G_DONE;
	/* more than four times the rate before, plus 30 frames: tripped */
	if (b->g_own[1] > 4 * b->g_own[0] + 30) {
		if (b->g_links && bf_level(ac) >= 3) {
			ac_warn(ac, "J9-37-F2: guard: frames of the microcode %u in %u s before, %u in %u s after (all frames %u, %u): more after, with a link set at stage %u: sounding expected, kept (F5)\n",
				b->g_own[0], BF_G_BEFORE_S, b->g_own[1],
				BF_G_AFTER_S, b->g_all[0], b->g_all[1],
				bf_level(ac));
			return;
		}
		bf_unarm(ac);
		b->dead = true;
		bf_tx_update(ac);
		ac_err(ac, "J9-37-F2: GUARD: frames of the microcode %u in %u s before the write, %u in %u s after (all frames %u, %u): the general words are put back to their state of F1 and beamforming stays closed until the module is reloaded\n",
		       b->g_own[0], BF_G_BEFORE_S, b->g_own[1], BF_G_AFTER_S,
		       b->g_all[0], b->g_all[1]);
		return;
	}
	ac_info(ac, "J9-37-F2: guard passed: frames of the microcode of its own (all less beacons, acks, CTS, RTS and frames of the host) %u in %u s before the write, %u in %u s after; all frames %u, %u; links set during the windows: %s\n",
		b->g_own[0], BF_G_BEFORE_S, b->g_own[1], BF_G_AFTER_S,
		b->g_all[0], b->g_all[1], b->g_links ? "yes" : "no");
}

/* ---------------------------------------------------------------------- */
/* TX and RX paths                                                         */
/* ---------------------------------------------------------------------- */

/* Link of the peer for a beamformed block, -1 when none (atomic context) */
int brcms_ac_bf_tx_link(struct brcms_ac *ac, struct ieee80211_sta *sta)
{
	struct brcms_ac_bf *b = ac->bf;
	struct brcms_ac_sta *s;
	u8 n;

	if (!b || !sta || !READ_ONCE(b->tx_ok))
		return -1;
	s = (void *)sta->drv_priv;
	n = READ_ONCE(s->bf_link1);
	if (!n || n > AC_BFX_NLINK)
		return -1;
	n--;
	if (READ_ONCE(b->lk[n].sta) != sta || !READ_ONCE(b->lk[n].tx_est))
		return -1;
	return n;
}

void brcms_ac_bf_cnt(struct brcms_ac *ac, enum brcms_ac_bfc c)
{
	if (ac->bf && c < AC_BFC_N)
		ac->bf->cnt[c]++;
}

/* First few STBC (bf false) or beamformed headers logged: S2, F7 */
bool brcms_ac_bf_log_hdr(struct brcms_ac *ac, bool bf)
{
	struct brcms_ac_bf *b = ac->bf;

	if (!b || b->hdr_logged[bf] >= 6)
		return false;
	b->hdr_logged[bf]++;
	return true;
}

/* Status of block 0 of a frame (S3, F8): sent n, acknowledged */
void brcms_ac_bf_tx_status(struct brcms_ac *ac, u16 pc0, u16 pc2,
			   unsigned int n, unsigned int acked)
{
	struct brcms_ac_bf *b = ac->bf;

	if (!b)
		return;
	if (pc0 & AC_BFX_PC0_BF) {
		b->st_bf_n += n;
		b->st_bf_ack += acked;
	} else if ((pc0 & 3) >= 2 && (pc2 & AC_BFX_PC2_STBC)) {
		b->st_stbc_n += n;
		b->st_stbc_ack += acked;
	}
}

/* Frames given to mac80211: STBC received (S5), NDPA, reports (F9) */
void brcms_ac_bf_rx(struct brcms_ac *ac, const u8 *fr, unsigned int len,
		    const struct ieee80211_rx_status *rx)
{
	struct brcms_ac_bf *b = ac->bf;
	u16 fc;

	if (!b || len < 2)
		return;
	if (rx->enc_flags & RX_ENC_FLAG_STBC_MASK) {
		if (rx->encoding == RX_ENC_VHT)
			b->rx_stbc++;
		else
			b->rx_ht_stbc++;
	}
	fc = fr[0] | fr[1] << 8;
	if ((fc & 0x00fc) == BF_FC_NDPA)
		b->rx_ndpa++;
	if (len >= 26 && ieee80211_is_action(cpu_to_le16(fc)) &&
	    fr[24] == WLAN_CATEGORY_VHT &&
	    fr[25] == WLAN_VHT_ACTION_COMPRESSED_BF)
		b->rx_cbf++;
}

/* Line of the statistics period (J9-37-C); mutex held */
void brcms_ac_bf_stats(struct brcms_ac *ac)
{
	struct brcms_ac_bf *b = ac->bf;
	const u32 *c;

	if (!b)
		return;
	c = b->cnt;
	ac_info(ac, "J9-37-C: STBC: blocks 0 sent %u (status %u acked of %u; S2-S4), not sent: peer without RX STBC %u, table not in service %u, code without a limit %u, excluded %u; attenuation raised to the ordinary code %u. Beamforming: stage %u, \"in service\" %u, frames allowed %u, links %u (set %u: beamformer %u, beamformee %u; removed %u; refused, seven taken %u); blocks 0 beamformed %u (status %u acked of %u; F7, F8), not: three streams %u, chains %u, no table %u, no limit %u, excluded %u, gain %u; a1 raised %u; BAD (to a peer that does not announce it, or a group frame) %u; received: VHT STBC %u, HT STBC %u, NDPA %u, compressed reports to the host %u (F9); PHY TX errors since the start %u\n",
		c[AC_BFC_STBC], b->st_stbc_ack, b->st_stbc_n, c[AC_BFC_STBC_PEER],
		c[AC_BFC_STBC_NOTBL], c[AC_BFC_STBC_NOLIM], c[AC_BFC_STBC_EXCL],
		c[AC_BFC_STBC_RAISED], bf_level(ac), b->en, READ_ONCE(b->tx_ok),
		brcms_ac_bfx_link_count(&b->lt), b->links_set, b->links_tx,
		b->links_rx, b->links_removed, b->no_link, c[AC_BFC_BF],
		b->st_bf_ack, b->st_bf_n, c[AC_BFC_BF_RATE], c[AC_BFC_BF_CHAINS],
		c[AC_BFC_BF_NOTBL], c[AC_BFC_BF_NOLIM], c[AC_BFC_BF_EXCL],
		c[AC_BFC_BF_GAIN], c[AC_BFC_BF_RAISED], c[AC_BFC_BAD],
		b->rx_stbc, b->rx_ht_stbc, b->rx_ndpa, b->rx_cbf,
		ac->st.phytxerr - b->phytxerr0);
}

/* ---------------------------------------------------------------------- */
/* debugfs: /sys/kernel/debug/ieee80211/phyN/a1470/bf                      */
/* ---------------------------------------------------------------------- */

static int ac_bf_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	struct brcms_ac_bf *b = ac->bf;
	unsigned int i, j;
	u16 w;

	mutex_lock(&ac->mtx);
	if (!b) {
		seq_puts(s, "closed (ac_bf=0, ac_stbc_tx=0, ac_stbc_rx=0)\n");
		goto out;
	}
	seq_printf(s, "stage %u%s; words file %s; country permission %d; block B %04x (byte %04x); armed %u; in service %u; frames allowed %u; guard phase %d (own frames %u before, %u after)\n",
		   bf_level(ac), b->dead ? " (GUARD TRIPPED)" : "",
		   b->words_ok ? "loaded" : "missing", b->permitted, b->B,
		   2 * b->B, b->armed, b->en, b->tx_ok, b->g_phase, b->g_own[0],
		   b->g_own[1]);
	if (!ac->hw_up || !ac->clk || !b->B)
		goto links;
	for (i = 0; i < AC_BFX_NLINK; i++) {
		seq_printf(s, "sub-block %u (%04x):", i, bf_sub(b, i, 0));
		for (j = 0; j < BF_SUB_WORDS; j++)
			seq_printf(s, " %04x", brcms_ac_read_shm(ac, bf_sub(b, i, 2 * j)));
		seq_puts(s, "\n");
	}
	for (j = 0; j < BF_NGEN; j++) {
		if (!(j % 8))
			seq_printf(s, "%sgeneral %03x:", j ? "\n" : "",
				   BF_GEN_FIRST + 2 * j);
		seq_printf(s, " %04x", brcms_ac_read_shm(ac,
				bf_addr(b, BF_GEN_FIRST + 2 * j)));
	}
	seq_printf(s, "\nword 0x6e0: %04x\nwords 0x668 + 2 x entry, bits 15:12 not zero:",
		   brcms_ac_read_shm(ac, AC_M_BF_6E0));
	for (j = 0; j < BF_AMT_N; j++) {
		w = brcms_ac_read_shm(ac, AC_M_BF_AMT + 2 * j);
		if (w & 0xf000)
			seq_printf(s, " %u:%04x", j, w);
	}
	seq_puts(s, "\n");
links:
	for (i = 0; i < AC_BFX_NLINK; i++)
		if (b->lt.used[i])
			seq_printf(s, "link %u: %pM, beamformer side %s, beamformee side %s, STS %u, entry %d%s\n",
				   i, b->lt.addr[i], b->lk[i].tx_est ? "established" :
				   b->lk[i].tx_role ? "pending" : "no",
				   b->lk[i].rx_set ? "written" : b->lk[i].rx_role ?
				   "pending" : "no", b->lk[i].sts, b->lk[i].amt,
				   b->lk[i].amt_ours ? " (ours)" : "");
	brcms_ac_bf_stats(ac);
	seq_puts(s, "counters: see the J9-37-C line just written to the kernel log\n");
out:
	mutex_unlock(&ac->mtx);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(ac_bf);

void brcms_ac_bf_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	if (!IS_ERR_OR_NULL(dir))
		debugfs_create_file("bf", 0444, dir, ac, &ac_bf_fops);
}
