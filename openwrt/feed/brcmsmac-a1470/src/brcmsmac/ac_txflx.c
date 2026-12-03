// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: plain part of the transmit frag_list path (ac_txflx.h).
 * No kernel call:
 * built into the module and into hosttest/txfl.c.
 */
#include "ac_txflx.h"

const char *const brcms_ac_txflx_why_name[AC_TXFLX_N] = {
	"posted on its segments", "buffer not linear", "too many segments",
	"segment length", "ring",
};

enum brcms_ac_txflx_why brcms_ac_txflx_plan(const struct brcms_ac_txflx_in *in,
					    unsigned int segmax, u16 *seglen,
					    unsigned int *nseg)
{
	unsigned int k, n;
	u32 sum;

	*nseg = 1;
	if (segmax < 2)
		segmax = 2;
	if (segmax > AC_TXFLX_SEG_MAX)
		segmax = AC_TXFLX_SEG_MAX;
	if (!in->nchild) {
		if (in->head_len != in->len || !in->head_len ||
		    in->head_len > AC_TXFLX_DD_LEN)
			return AC_TXFLX_LEN;
		seglen[0] = (u16)in->head_len;
		return in->head_frags ? AC_TXFLX_NONLIN : AC_TXFLX_OK;
	}
	if (in->head_frags)
		return AC_TXFLX_NONLIN;
	n = 1 + in->nchild;
	if (n > segmax || in->nchild > AC_TXFLX_SEG_MAX)
		return AC_TXFLX_NSEG;
	for (k = 0; k < in->nchild; k++)
		if (in->cnonlin[k])
			return AC_TXFLX_NONLIN;
	if (!in->head_len || in->head_len > AC_TXFLX_DD_LEN)
		return AC_TXFLX_LEN;
	sum = in->head_len;
	for (k = 0; k < in->nchild; k++) {
		if (!in->clen[k] || in->clen[k] > AC_TXFLX_DD_LEN)
			return AC_TXFLX_LEN;
		sum += in->clen[k];
	}
	if (sum != in->len)
		return AC_TXFLX_LEN;
	seglen[0] = (u16)in->head_len;
	for (k = 0; k < in->nchild; k++)
		seglen[k + 1] = (u16)in->clen[k];
	*nseg = n;
	return AC_TXFLX_OK;
}

bool brcms_ac_txflx_fits(unsigned int used, unsigned int rlim,
			 unsigned int nseg, unsigned int ndesc)
{
	if (!nseg)
		return false;
	return used + nseg <= rlim + 1 && used + nseg <= ndesc - 1;
}

u32 brcms_ac_txflx_ctrl1(unsigned int k, unsigned int nseg, unsigned int slot,
			 unsigned int ndesc)
{
	u32 c = 0;

	if (!k)
		c |= AC_TXFLX_DD_SOF;
	if (k + 1 >= nseg)
		c |= AC_TXFLX_DD_EOF | AC_TXFLX_DD_IOC;
	if (slot == ndesc - 1)
		c |= AC_TXFLX_DD_EOT;
	return c;
}

u32 brcms_ac_txflx_ctrl2(u32 len)
{
	return len & AC_TXFLX_DD_LEN;
}

unsigned int brcms_ac_txflx_slot(unsigned int i, unsigned int k,
				 unsigned int ndesc)
{
	return (i + k) % ndesc;
}

unsigned int brcms_ac_txflx_slots(unsigned int nseg)
{
	return nseg > 1 ? nseg : 1;
}

unsigned int brcms_ac_txflx_bin(unsigned int nseg)
{
	if (nseg <= 2)
		return 0;
	if (nseg >= 5)
		return 3;
	return nseg - 2;
}
