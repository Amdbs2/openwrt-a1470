/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: the plain part of the trust in bit 3 of RxStatus1
 * ("decrypted by the core", clean-room spec 24 §3.6) and
 * the TID of a QoS control (security review I2 and I1,
 * 01/12/2026). No kernel call, so that hosttest/keyrx.c
 * builds ac_keyx.c on the PC.
 *
 * Clean-room spec 24 §3.6 step 1: the host chooses the key it expects for a protected
 * frame by itself, and uses no slot number given by the microcode: the key
 * of the peer when address 1 is unicast, else the group key whose ID is in
 * bits 7:6 of the fourth byte of the CCMP header. §3.1: group keys sit at
 * the slot equal to their key ID (0 to 3), pairwise keys from slot 4 on, the
 * slot tied to the address of the peer.
 *
 * So bit 3 is trusted only when the slot the core names (bits 10:5) is the
 * slot of that very key:
 *  - address 1 unicast: a pairwise slot, filled by the driver for address 2,
 *    whose key has the key ID of the frame;
 *  - address 1 group: a group slot, filled by the driver, equal to the key
 *    ID of the frame (the key installed there has that ID);
 *  - in both cases, the frame long enough for the CCMP header, its extended
 *    IV bit (0x20 of the fourth byte) set.
 * Otherwise the frame is left to mac80211, not marked decrypted.
 */
#ifndef AC_KEYX_H
#define AC_KEYX_H

#include <linux/types.h>

/* Same values as AC_KEY_NSLOT and AC_KEY_FIRST_PAIR (checked in ac_key.c) */
#define AC_KEYX_NSLOT		54
#define AC_KEYX_FIRST_PAIR	4

#define AC_KEYX_EXTIV		0x20	/* fourth byte of the CCMP header */

/* What the driver holds in the slot the core named */
struct brcms_ac_keyx_slot {
	bool filled;		/* a key of this driver, usable (else false) */
	u8 keyidx;		/* its key ID */
	const u8 *peer;		/* pairwise slot: address of the peer */
};

enum brcms_ac_keyx_why {
	AC_KEYX_OK = 0,		/* bit 3 trusted */
	/*
	 * Slot out of the table, not filled by the driver (or ac_hwcrypt=0),
	 * or pairwise slot of another transmitter: the "unknown slot" of
	 * J6b-24-B7, counted as before
	 */
	AC_KEYX_UNKNOWN,
	/* Filled slot, but not the key the host expects (rx_mismatch) */
	AC_KEYX_MM_UCGRP,	/* unicast address 1, group slot */
	AC_KEYX_MM_GRPPAIR,	/* group address 1, pairwise slot */
	AC_KEYX_MM_KEYID,	/* key ID of the frame not that of the slot */
	AC_KEYX_MM_EXTIV,	/* extended IV absent, or too short for CCMP */
};

#define AC_KEYX_MM_FIRST	AC_KEYX_MM_UCGRP
#define AC_KEYX_MM_N		4

/*
 * slot: bits 10:5 of RxStatus1; s: what the driver holds there (looked at
 * only for a slot below AC_KEYX_NSLOT); a1, a2: addresses 1 and 2 of the
 * frame; ccmp3: the fourth byte of the CCMP header, or -1 when the frame is
 * too short for it. Checks in this order: the unknown slot, the kind of
 * slot against address 1, the extended IV, the key ID.
 */
enum brcms_ac_keyx_why brcms_ac_keyx_judge(unsigned int slot,
					   const struct brcms_ac_keyx_slot *s,
					   const u8 *a1, const u8 *a2,
					   int ccmp3);

const char *brcms_ac_keyx_name(enum brcms_ac_keyx_why w);

/*
 * I1: the TID of the first byte of a QoS control (4 bits on the air), or -1
 * when it is 8 or more: the arrays of the driver have 8 TIDs, such a frame
 * goes to the slow path of mac80211 before any of them is indexed.
 */
int brcms_ac_keyx_tid(u8 qc0);

/* I1, for a BAR: the TID of its BAR control (16 bits), -1 when 8 or more */
int brcms_ac_keyx_bar_tid(u16 ctl);

#endif /* AC_KEYX_H */
