// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the plain part of the reception with the body of the
 * frame as a page fragment. See ac_rxfragx.h. Header layouts:
 * IEEE 802.11 (frame control, sequence control, QoS control, HT control),
 * RFC 1042 and the bridge tunnel encapsulation, RFC 791, RFC 8200, RFC 9293,
 * RFC 768.
 */

#include <linux/types.h>

#include "ac_rxfragx.h"

const char *const brcms_ac_rxfragx_name[AC_RXFRAGX_N] = {
	"fragment", "not data", "short", "802.11 fragment", "A-MSDU",
	"no LLC/SNAP", "not IP", "IP or TCP header", "headers too long",
};

/* Frame control (little-endian 16 bits) */
#define FX_FC_TYPE_MASK		0x000c
#define FX_FC_TYPE_DATA		0x0008
#define FX_FC_QOS		0x0080	/* subtype bit 3 */
#define FX_FC_NODATA		0x0040	/* subtype bit 2: no body */
#define FX_FC_TODS		0x0100
#define FX_FC_FROMDS		0x0200
#define FX_FC_MOREFRAG		0x0400
#define FX_FC_PROTECTED		0x4000
#define FX_FC_ORDER		0x8000	/* HT control, in a QoS data frame */

#define FX_HDR3			24	/* three addresses, sequence control */
#define FX_CCMP_HDR		8
#define FX_CCMP_MIC		8
#define FX_SNAP			8	/* LLC/SNAP and EtherType */

static unsigned int fx_le16(const u8 *p)
{
	return p[0] | p[1] << 8;
}

static unsigned int fx_be16(const u8 *p)
{
	return p[0] << 8 | p[1];
}

/* TCP (6) or UDP (17) header at t, room bytes readable: its length, 0 if bad */
static unsigned int fx_l4(unsigned int proto, const u8 *t, unsigned int room)
{
	unsigned int doff;

	if (proto == 17)
		return room >= 8 ? 8 : 0;
	if (room < 13)
		return 0;
	doff = (t[12] >> 4) * 4;
	if (doff < 20 || doff > room)
		return 0;
	return doff;
}

enum brcms_ac_rxfragx_why brcms_ac_rxfragx_msdu(const u8 *m, unsigned int len,
						unsigned int *head,
						unsigned int *l3)
{
	const u8 *ip = m + FX_SNAP;
	unsigned int et, h, l4, room;

	if (len < FX_SNAP)
		return AC_RXFRAGX_SHORT;
	/* RFC 1042 (OUI 0) or bridge tunnel (OUI 00-00-F8), as cfg80211 */
	if (m[0] != 0xaa || m[1] != 0xaa || m[2] != 0x03 || m[3] || m[4] ||
	    (m[5] != 0x00 && m[5] != 0xf8))
		return AC_RXFRAGX_SNAP;
	et = fx_be16(m + 6);
	room = len - FX_SNAP;
	if (et == 0x0800) {
		if (room < 20)
			return AC_RXFRAGX_SHORT;
		h = (ip[0] & 0x0f) * 4;
		if ((ip[0] >> 4) != 4 || h < 20 || h > room)
			return AC_RXFRAGX_IP;
		/* a fragment past the first carries no TCP or UDP header */
		if (!(fx_be16(ip + 6) & 0x1fff) && (ip[9] == 6 || ip[9] == 17)) {
			l4 = fx_l4(ip[9], ip + h, room - h);
			if (!l4)
				return AC_RXFRAGX_IP;
			h += l4;
		}
	} else if (et == 0x86dd) {
		if (room < 40)
			return AC_RXFRAGX_SHORT;
		if ((ip[0] >> 4) != 6)
			return AC_RXFRAGX_IP;
		h = 40;
		/* an extension header: the fixed header only */
		if (ip[6] == 6 || ip[6] == 17) {
			l4 = fx_l4(ip[6], ip + h, room - h);
			if (!l4)
				return AC_RXFRAGX_IP;
			h += l4;
		}
	} else {
		return AC_RXFRAGX_PROTO;
	}
	h += FX_SNAP;
	if (h >= len)			/* nothing left for the fragment */
		return AC_RXFRAGX_SHORT;
	if (h > AC_RXFRAGX_HEAD_MAX)
		return AC_RXFRAGX_LONG;
	*head = h;
	*l3 = FX_SNAP;
	return AC_RXFRAGX_FRAG;
}

enum brcms_ac_rxfragx_why brcms_ac_rxfragx_frame(const u8 *fr,
						 unsigned int flen,
						 unsigned int *head,
						 unsigned int *l3)
{
	unsigned int fc, hl, mic = 0, h, l;
	enum brcms_ac_rxfragx_why w;

	if (flen < FX_HDR3)
		return AC_RXFRAGX_SHORT;
	fc = fx_le16(fr);
	if ((fc & FX_FC_TYPE_MASK) != FX_FC_TYPE_DATA || (fc & FX_FC_NODATA))
		return AC_RXFRAGX_NOTDATA;
	if ((fc & FX_FC_MOREFRAG) || (fx_le16(fr + 22) & 0x000f))
		return AC_RXFRAGX_FRAG80211;
	hl = FX_HDR3;
	if ((fc & (FX_FC_TODS | FX_FC_FROMDS)) == (FX_FC_TODS | FX_FC_FROMDS))
		hl += 6;			/* address 4 */
	if (fc & FX_FC_QOS) {
		if (flen < hl + 2)
			return AC_RXFRAGX_SHORT;
		if (fr[hl] & 0x80)		/* QoS control, bit 7 */
			return AC_RXFRAGX_AMSDU;
		hl += 2;
		if (fc & FX_FC_ORDER)
			hl += 4;		/* HT control */
	}
	if (fc & FX_FC_PROTECTED) {
		hl += FX_CCMP_HDR;
		mic = FX_CCMP_MIC;
	}
	if (flen < hl + mic)
		return AC_RXFRAGX_SHORT;
	w = brcms_ac_rxfragx_msdu(fr + hl, flen - hl - mic, &h, &l);
	if (w != AC_RXFRAGX_FRAG)
		return w;
	if (hl + h > AC_RXFRAGX_HEAD_MAX)
		return AC_RXFRAGX_LONG;
	*head = hl + h;
	*l3 = hl + l;
	return AC_RXFRAGX_FRAG;
}

unsigned int brcms_ac_rxfragx_align(unsigned long data, unsigned int l3)
{
	return (4 - ((data + l3) & 3)) & 3;
}
