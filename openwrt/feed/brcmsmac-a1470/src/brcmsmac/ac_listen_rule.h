/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * brcmsmac, AC path: rule of the listen-only channels 52 to 64 and 100 to
 * 140 of the 5 GHz radio.
 *
 * Project decision (no
 * emission at all on 52 to 140, second barrier in the driver, independent
 * of the one of mac80211); clean-room specs 36 §5 (silence), 09 §1.1 and 25 §1.1, §2.9
 * point 3 (chanspec, centres of 40 and 80 MHz).
 *
 * Plain C without kernel calls, so that hosttest/listen.c builds the same
 * file on the PC: every path that may emit asks brcms_ac_ls_refuse() itself.
 */

#ifndef BRCMS_AC_LISTEN_RULE_H
#define BRCMS_AC_LISTEN_RULE_H

#include <linux/types.h>

/* Chanspec of clean-room spec 09 §1.1 / 25 §1.1, the fields this file needs */
#define AC_LS_CS_CHAN(cs)	((cs) & 0xff)
#define AC_LS_CS_BW(cs)		((cs) & 0x3800)
#define AC_LS_CS_BW20		0x1000
#define AC_LS_CS_BW40		0x1800
#define AC_LS_CS_BW80		0x2000
#define AC_LS_CS_5G(cs)		(((cs) & 0xc000) == 0xc000)

/* What asks: every path of the driver that may make the radio emit */
enum {
	AC_LS_FRAME,		/* a frame handed by mac80211 (brcms_ac_xmit) */
	AC_LS_IFACE,		/* add of a station or access point interface */
	AC_LS_BSS,		/* start of a BSS (beacons of the microcode) */
	AC_LS_IDLE,		/* idle TSSI measurement (clean-room spec 30) */
	AC_LS_LOOP,		/* opening of the power loop, targets (clean-room spec 23) */
	AC_LS_IQCAL,		/* IQ calibrations, tones (clean-room spec 27) */
	AC_LS_TXTEST,		/* bounded J5 test (ac_tx_test) */
	AC_LS_PROBE,		/* test frames of ac_pwrtest.c */
	AC_LS_TUNE,		/* tune to a listen-only chanspec */
	AC_LS_NPATH
};

extern const char *const brcms_ac_ls_path_name[AC_LS_NPATH];

struct brcms_ac_ls_state {
	bool param;		/* ac_radar_listen=1 */
	bool on;		/* listen-only state (set before such a tune) */
	bool dead;		/* a SAFETY alert: listening refused until reload */
	u16 cs;			/* chanspec of the PHY now, 0 none */
	u16 target;		/* AC_LS_TUNE: chanspec asked */
	bool vif;		/* a station or access point interface exists */
	bool idle;		/* no frame posted in the transmit rings */
};

/* Listen-only 20 MHz channel: 52, 56, 60, 64, 100 to 140 by 4 */
bool brcms_ac_ls_chan(unsigned int ch);

/* 20 MHz channel that may emit in 5 GHz: 36, 40, 44, 48 */
bool brcms_ac_ls_tx_chan(unsigned int ch);

/*
 * A 5 GHz chanspec any 20 MHz part of which is a listen-only channel
 * (centre - 2 and + 2 in 40 MHz, centre - 6 to + 6 in 80 MHz)
 */
bool brcms_ac_ls_cs(u16 cs);

/*
 * Centre of a wide listen-only channel: 40 MHz pairs 52/56 (54), 60/64
 * (62), 100/104 (102), 108/112 (110), 116/120 (118), 124/128 (126), 132/136
 * (134); 80 MHz blocks 52-64 (58), 100-112 (106), 116-128 (122). The block
 * 132-144 (138) holds 144, outside the listen-only channels: never.
 * Returns the centre, 0 if the primary has none at that width (20 MHz:
 * the primary itself when it is a listen-only channel).
 */
unsigned int brcms_ac_ls_centre(unsigned int primary, unsigned int mhz);

/* NULL when the path may go on, else why it is refused */
const char *brcms_ac_ls_refuse(const struct brcms_ac_ls_state *s, int path);

#endif /* BRCMS_AC_LISTEN_RULE_H */
