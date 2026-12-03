// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: rule of the listen-only channels. See
 * ac_listen_rule.h. Pure computation; nothing here touches the hardware.
 */

#include <linux/types.h>

#include "ac_listen_rule.h"

const char *const brcms_ac_ls_path_name[AC_LS_NPATH] = {
	"frame of mac80211", "interface other than monitor", "BSS start",
	"idle TSSI measurement", "power loop", "IQ calibration",
	"J5 test frames", "test frames of ac_pwrtest", "tune",
};

bool brcms_ac_ls_chan(unsigned int ch)
{
	if (ch % 4)
		return false;
	return (ch >= 52 && ch <= 64) || (ch >= 100 && ch <= 140);
}

bool brcms_ac_ls_tx_chan(unsigned int ch)
{
	return ch == 36 || ch == 40 || ch == 44 || ch == 48;
}

bool brcms_ac_ls_cs(u16 cs)
{
	unsigned int c = AC_LS_CS_CHAN(cs), lo, hi, k;

	if (!cs || !AC_LS_CS_5G(cs))
		return false;
	switch (AC_LS_CS_BW(cs)) {
	case AC_LS_CS_BW40:
		lo = c - 2;
		hi = c + 2;
		break;
	case AC_LS_CS_BW80:
		lo = c - 6;
		hi = c + 6;
		break;
	default:
		lo = hi = c;
	}
	for (k = lo; k <= hi; k += 4)
		if (brcms_ac_ls_chan(k))
			return true;
	return false;
}

unsigned int brcms_ac_ls_centre(unsigned int primary, unsigned int mhz)
{
	static const unsigned int c40[] = { 54, 62, 102, 110, 118, 126, 134 };
	static const unsigned int c80[] = { 58, 106, 122 };
	unsigned int i;

	if (!brcms_ac_ls_chan(primary))
		return 0;
	if (mhz == 20)
		return primary;
	if (mhz == 40) {
		for (i = 0; i < sizeof(c40) / sizeof(c40[0]); i++)
			if (primary == c40[i] - 2 || primary == c40[i] + 2)
				return c40[i];
		return 0;
	}
	if (mhz == 80) {
		for (i = 0; i < sizeof(c80) / sizeof(c80[0]); i++)
			if (primary + 6 >= c80[i] && primary <= c80[i] + 6)
				return c80[i];
	}
	return 0;
}

const char *brcms_ac_ls_refuse(const struct brcms_ac_ls_state *s, int path)
{
	if (path == AC_LS_TUNE) {
		if (!brcms_ac_ls_cs(s->target))
			return NULL;	/* not a listen-only chanspec */
		if (!s->param)
			return "listen-only channels closed (ac_radar_listen=0)";
		if (s->dead)
			return "listening refused after a SAFETY alert, until the module is reloaded";
		if (s->vif)
			return "an interface other than monitor exists (listen-only: monitor alone)";
		if (!s->idle)
			return "frames still posted in the transmit rings";
		return NULL;
	}
	if (path < 0 || path >= AC_LS_NPATH)
		return "unknown path";
	if (s->on || brcms_ac_ls_cs(s->cs))
		return "listen-only channel: nothing is emitted (ac_radar_listen, J9 pass 8)";
	return NULL;
}
