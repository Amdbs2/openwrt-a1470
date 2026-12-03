// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: plain parts of STBC and beamforming
 * (clean-room spec 37). See ac_bfx.h.
 */

#include <linux/types.h>
#include <linux/string.h>

#include "ac_bfx.h"

static u16 bfx_get16(const u8 *p)
{
	return p[0] | (u16)p[1] << 8;
}

static void bfx_put16(u8 *p, u16 v)
{
	p[0] = v & 0xff;
	p[1] = v >> 8;
}

/* Chain mask and power byte of a block (clean-room spec 17 §2.5, clean-room spec 16b §2.1) */
static void bfx_mask_att(u8 *blk, u8 mask, u8 att)
{
	u16 pc0 = bfx_get16(blk + AC_BFX_PHYCTL0);
	u16 pc1 = bfx_get16(blk + AC_BFX_PHYCTL1);

	pc0 = (pc0 & ~AC_BFX_PC0_MASK) |
	      ((u16)(mask & 0xf) << AC_BFX_PC0_MASK_SHIFT);
	if (att > 31)
		att = 31;
	pc1 = (pc1 & ~AC_BFX_PC1_ATT_MASK) | ((u16)att << AC_BFX_PC1_ATT_SHIFT);
	bfx_put16(blk + AC_BFX_PHYCTL0, pc0);
	bfx_put16(blk + AC_BFX_PHYCTL1, pc1);
}

void brcms_ac_bfx_stbc(u8 *blk, u8 type, u8 mask2, u8 att)
{
	u8 *p = blk + AC_BFX_PLCP;
	u16 pc2 = bfx_get16(blk + AC_BFX_PHYCTL2);

	bfx_put16(blk + AC_BFX_PHYCTL2, pc2 | AC_BFX_PC2_STBC);
	if (type == AC_BFX_VHT) {
		/* clean-room spec 26 §2.2: STBC bit, NSTS - 1 = 2 x 1 - 1 */
		p[0] |= 0x08;
		p[1] = (p[1] & ~0x1c) | (1 << 2);
	} else {
		/* clean-room spec 26 §2.3: + 0x10 in byte 3 (STBC field 01) */
		p[3] = (p[3] & ~0x30) | 0x10;
	}
	bfx_mask_att(blk, mask2, att);
}

void brcms_ac_bfx_bf(u8 *blk, u8 type, u8 nss, u8 mask_all, u8 link, u8 att)
{
	u8 *p = blk + AC_BFX_PLCP;
	u16 pc0, pc2, rts;

	/* §3.6 step 5: STBC removed */
	pc2 = bfx_get16(blk + AC_BFX_PHYCTL2) & ~AC_BFX_PC2_STBC;
	bfx_put16(blk + AC_BFX_PHYCTL2, pc2);
	if (type == AC_BFX_VHT) {
		p[0] &= ~0x08;
		p[1] = (p[1] & ~0x1c) | (((nss - 1) & 7) << 2);
		p[4] |= 0x01;		/* §1.3: VHT-SIG-A2 beamformed */
	} else {
		p[3] &= ~0x30;
	}
	pc0 = bfx_get16(blk + AC_BFX_PHYCTL0) | AC_BFX_PC0_BF;
	bfx_put16(blk + AC_BFX_PHYCTL0, pc0);
	rts = bfx_get16(blk + AC_BFX_RTSCTL) & ~AC_BFX_RTS_LINK_MASK;
	rts |= (u16)(link & 0xf) << AC_BFX_RTS_LINK_SHIFT;
	bfx_put16(blk + AC_BFX_RTSCTL, rts);
	bfx_mask_att(blk, mask_all, att);
}

void brcms_ac_bfx_read(const u8 *blk, u8 type, struct brcms_ac_bfx_fields *f)
{
	const u8 *p = blk + AC_BFX_PLCP;

	memset(f, 0, sizeof(*f));
	f->pc0 = bfx_get16(blk + AC_BFX_PHYCTL0);
	f->pc1 = bfx_get16(blk + AC_BFX_PHYCTL1);
	f->pc2 = bfx_get16(blk + AC_BFX_PHYCTL2);
	f->rts = bfx_get16(blk + AC_BFX_RTSCTL);
	f->bwfb = bfx_get16(blk + AC_BFX_BWFB);
	memcpy(f->plcp, p, 6);
	f->bf = f->pc0 & AC_BFX_PC0_BF;
	f->stbc = f->pc2 & AC_BFX_PC2_STBC;
	f->mask = (f->pc0 & AC_BFX_PC0_MASK) >> AC_BFX_PC0_MASK_SHIFT;
	f->att = (f->pc1 & AC_BFX_PC1_ATT_MASK) >> AC_BFX_PC1_ATT_SHIFT;
	f->link = f->rts >> AC_BFX_RTS_LINK_SHIFT;
	if (type == AC_BFX_VHT) {
		f->vht_stbc = p[0] & 0x08;
		f->vht_nsts = (p[1] >> 2) & 7;
		f->vht_bf = p[4] & 0x01;
	} else if (type == AC_BFX_HT) {
		f->ht_stbc = (p[3] >> 4) & 3;
	}
}

int brcms_ac_bfx_gain(u8 n0, u8 n1)
{
	if (n0 == 1 && n1 == 2)
		return 12;
	if (n0 == 1 && n1 == 3)
		return 19;
	if (n0 == 2 && n1 == 3)
		return 7;
	return 0;
}

bool brcms_ac_bfx_keep(u8 n0, u8 n1, u8 a0, u8 a1)
{
	return brcms_ac_bfx_gain(n0, n1) + 2 * ((int)a0 - (int)a1) >= 0;
}

bool brcms_ac_bfx_rate_ok(u8 type, u8 nss)
{
	return (type == AC_BFX_HT || type == AC_BFX_VHT) &&
	       nss >= 1 && nss <= 2;
}

u16 brcms_ac_bfx_w08(bool vht)
{
	return vht ? 0x0015 : 0x001d;
}

u16 brcms_ac_bfx_w0a(bool three_chains, u8 peer_sts, bool vht, bool flag)
{
	return (three_chains && peer_sts == 2 ? 0x1 : 0) | (vht ? 0x2 : 0) |
	       (flag ? 0x4 : 0);
}

u16 brcms_ac_bfx_w0c(bool vht, u8 bw)
{
	return (vht ? 0x000d : 0x0005) | (bw == 1 ? 0x2000 : 0) |
	       (bw == 2 ? 0x4000 : 0);
}

u16 brcms_ac_bfx_w10(bool vht, u8 bw)
{
	if (vht)
		return bw == 2 ? 0x8490 : bw == 1 ? 0x8450 : 0x8410;
	return bw ? 0x0798 : 0x0788;
}

u16 brcms_ac_bfx_amt_word(u16 old, int link)
{
	old &= 0x0fff;
	if (link < 0 || link >= AC_BFX_NLINK)
		return old;
	return old | 0x1000 | (u16)link << 13;
}

int brcms_ac_bfx_link_find(const struct brcms_ac_bfx_links *l, const u8 *addr)
{
	int i;

	for (i = 0; i < AC_BFX_NLINK; i++)
		if (l->used[i] && !memcmp(l->addr[i], addr, 6))
			return i;
	return -1;
}

int brcms_ac_bfx_link_get(struct brcms_ac_bfx_links *l, const u8 *addr)
{
	int i = brcms_ac_bfx_link_find(l, addr);

	if (i >= 0)
		return i;
	for (i = 0; i < AC_BFX_NLINK; i++) {
		if (l->used[i])
			continue;
		l->used[i] = true;
		memcpy(l->addr[i], addr, 6);
		return i;
	}
	return -1;
}

void brcms_ac_bfx_link_put(struct brcms_ac_bfx_links *l, int i)
{
	if (i < 0 || i >= AC_BFX_NLINK)
		return;
	l->used[i] = false;
	memset(l->addr[i], 0, 6);
}

unsigned int brcms_ac_bfx_link_count(const struct brcms_ac_bfx_links *l)
{
	unsigned int n = 0;
	int i;

	for (i = 0; i < AC_BFX_NLINK; i++)
		n += l->used[i];
	return n;
}
