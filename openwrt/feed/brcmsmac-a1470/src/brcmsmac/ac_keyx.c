// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the plain part of the trust in bit 3 of RxStatus1 and
 * the TID of a QoS control or a BAR. See ac_keyx.h.
 */
#include "ac_keyx.h"

static bool ac_keyx_group(const u8 *a)
{
	return a[0] & 0x01;
}

static bool ac_keyx_same(const u8 *a, const u8 *b)
{
	unsigned int i;

	for (i = 0; i < 6; i++)
		if (a[i] != b[i])
			return false;
	return true;
}

enum brcms_ac_keyx_why brcms_ac_keyx_judge(unsigned int slot,
					   const struct brcms_ac_keyx_slot *s,
					   const u8 *a1, const u8 *a2,
					   int ccmp3)
{
	bool pair = slot >= AC_KEYX_FIRST_PAIR;
	unsigned int kid;

	/* the checks of J6b-24-B7, unchanged */
	if (slot >= AC_KEYX_NSLOT || !s->filled)
		return AC_KEYX_UNKNOWN;
	if (pair && (!s->peer || !ac_keyx_same(a2, s->peer)))
		return AC_KEYX_UNKNOWN;
	/* clean-room spec 24 §3.6 step 1, §3.1 */
	if (!ac_keyx_group(a1) && !pair)
		return AC_KEYX_MM_UCGRP;
	if (ac_keyx_group(a1) && pair)
		return AC_KEYX_MM_GRPPAIR;
	if (ccmp3 < 0 || !(ccmp3 & AC_KEYX_EXTIV))
		return AC_KEYX_MM_EXTIV;
	kid = (ccmp3 >> 6) & 3;
	if (kid != s->keyidx || (!pair && kid != slot))
		return AC_KEYX_MM_KEYID;
	return AC_KEYX_OK;
}

const char *brcms_ac_keyx_name(enum brcms_ac_keyx_why w)
{
	switch (w) {
	case AC_KEYX_OK:
		return "ok";
	case AC_KEYX_UNKNOWN:
		return "slot not filled for the transmitter";
	case AC_KEYX_MM_UCGRP:
		return "unicast frame on a group slot";
	case AC_KEYX_MM_GRPPAIR:
		return "group frame on a pairwise slot";
	case AC_KEYX_MM_KEYID:
		return "key ID not that of the slot";
	case AC_KEYX_MM_EXTIV:
		return "extended IV absent or frame too short";
	}
	return "?";
}

int brcms_ac_keyx_tid(u8 qc0)
{
	unsigned int tid = qc0 & 0x0f;

	return tid < 8 ? (int)tid : -1;
}

int brcms_ac_keyx_bar_tid(u16 ctl)
{
	unsigned int tid = ctl >> 12;

	return tid < 8 ? (int)tid : -1;
}
