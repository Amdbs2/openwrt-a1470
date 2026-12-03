// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the plain part of the checksum marking on receive
 * (clean-room spec 39 §3.5). See ac_rxcsumx.h. Header layouts: IEEE
 * 802.11 (frame control, sequence control, QoS control, HT control), RFC
 * 1042, RFC 791, RFC 8200, RFC 9293.
 */

#include <linux/types.h>

#include "ac_rxcsumx.h"

const char *const brcms_ac_csumx_name[AC_CSUMX_N] = {
	"marked", "FCS error", "short", "not QoS data", "DS bits",
	"group address", "802.11 fragment", "A-MSDU", "not protected",
	"not decrypted by the core", "no LLC/SNAP", "not IP", "IP header",
	"IPv4 fragment", "not TCP", "TCP header",
};

/* Frame control (little-endian 16 bits) */
#define CX_FC_TYPE_MASK		0x000c
#define CX_FC_TYPE_DATA		0x0008
#define CX_FC_QOS		0x0080	/* subtype bit 3 */
#define CX_FC_NODATA		0x0040	/* subtype bit 2: null, CF-Ack/Poll only */
#define CX_FC_TODS		0x0100
#define CX_FC_FROMDS		0x0200
#define CX_FC_MOREFRAG		0x0400
#define CX_FC_PROTECTED		0x4000
#define CX_FC_ORDER		0x8000	/* HT control present in a QoS data frame */

#define CX_HDR3			24	/* three addresses, sequence control */
#define CX_CCMP_HDR		8
#define CX_CCMP_MIC		8
#define CX_SNAP			8	/* LLC/SNAP and EtherType */
#define CX_TCP_MIN		20

static unsigned int cx_le16(const u8 *p)
{
	return p[0] | p[1] << 8;
}

static unsigned int cx_be16(const u8 *p)
{
	return p[0] << 8 | p[1];
}

/* TCP header at t, l bytes of TCP segment: data offset within the segment */
static enum brcms_ac_csumx_why cx_tcp(const u8 *t, unsigned int l)
{
	unsigned int doff = (t[12] >> 4) * 4;

	if (doff < CX_TCP_MIN || doff > l)
		return AC_CSUMX_TCP;
	return AC_CSUMX_MARK;
}

/*
 * J9 pass 23: rd, the bytes from ip that may be read (the linear head of a
 * frame whose body is a page fragment); avail for a linear frame.
 */
static enum brcms_ac_csumx_why cx_ipv4(const u8 *ip, unsigned int avail,
				       unsigned int rd)
{
	unsigned int ihl, tot;

	if (avail < 20 || rd < 20)
		return AC_CSUMX_SHORT;
	ihl = (ip[0] & 0x0f) * 4;
	tot = cx_be16(ip + 2);
	if ((ip[0] >> 4) != 4 || ihl < 20 || tot < ihl + CX_TCP_MIN ||
	    tot > avail)
		return AC_CSUMX_IP;
	if (cx_be16(ip + 6) & 0x3fff)		/* more fragments, or offset */
		return AC_CSUMX_IPFRAG;
	if (ip[9] != 6)
		return AC_CSUMX_L4;
	if (ihl + 13 > rd)		/* data offset of TCP not in the head */
		return AC_CSUMX_SHORT;
	return cx_tcp(ip + ihl, tot - ihl);
}

static enum brcms_ac_csumx_why cx_ipv6(const u8 *ip, unsigned int avail,
				       unsigned int rd)
{
	unsigned int plen;

	if (avail < 40 || rd < 40)
		return AC_CSUMX_SHORT;
	plen = cx_be16(ip + 4);
	if ((ip[0] >> 4) != 6 || plen < CX_TCP_MIN || plen + 40 > avail)
		return AC_CSUMX_IP;
	if (ip[6] != 6)		/* an extension header is refused too */
		return AC_CSUMX_L4;
	if (40 + 13 > rd)
		return AC_CSUMX_SHORT;
	return cx_tcp(ip + 40, plen);
}

enum brcms_ac_csumx_why brcms_ac_csumx_judge(const u8 *fr, unsigned int len,
					     unsigned int flags,
					     unsigned int mode, bool *v6)
{
	return brcms_ac_csumx_judge_hd(fr, len, len, flags, mode, v6);
}

enum brcms_ac_csumx_why brcms_ac_csumx_judge_hd(const u8 *fr, unsigned int len,
						unsigned int hlen,
						unsigned int flags,
						unsigned int mode, bool *v6)
{
	static const u8 rfc1042[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };
	unsigned int fc, hl, off, end, ds, et, i, rd;

	if (v6)
		*v6 = false;
	if (flags & AC_CSUMX_F_FCSBAD)
		return AC_CSUMX_FCS;
	if (hlen > len)
		hlen = len;
	if (len < CX_HDR3 + 2 || hlen < CX_HDR3 + 2)
		return AC_CSUMX_SHORT;
	fc = cx_le16(fr);
	if ((fc & CX_FC_TYPE_MASK) != CX_FC_TYPE_DATA || !(fc & CX_FC_QOS) ||
	    (fc & CX_FC_NODATA))
		return AC_CSUMX_NOTQOSDATA;
	ds = fc & (CX_FC_TODS | CX_FC_FROMDS);
	if (ds != CX_FC_TODS && ds != CX_FC_FROMDS)
		return AC_CSUMX_DS;
	if (fr[4] & 0x01)
		return AC_CSUMX_GROUP;
	if ((fc & CX_FC_MOREFRAG) || (cx_le16(fr + 22) & 0x000f))
		return AC_CSUMX_FRAG;
	if (fr[CX_HDR3] & 0x80)		/* QoS control, bit 7 */
		return AC_CSUMX_AMSDU;
	if (!(fc & CX_FC_PROTECTED))
		return AC_CSUMX_CLEAR;
	if (!(flags & AC_CSUMX_F_DECRYPTED))
		return AC_CSUMX_NOTHW;

	hl = CX_HDR3 + 2 + ((fc & CX_FC_ORDER) ? 4 : 0);
	off = hl + CX_CCMP_HDR;
	if (len < off + CX_SNAP + CX_CCMP_MIC || hlen < off + CX_SNAP)
		return AC_CSUMX_SHORT;
	end = len - CX_CCMP_MIC;
	rd = hlen < end ? hlen : end;	/* bytes that may be read */
	for (i = 0; i < sizeof(rfc1042); i++)
		if (fr[off + i] != rfc1042[i])
			return AC_CSUMX_SNAP;
	et = cx_be16(fr + off + 6);
	off += CX_SNAP;
	if (et == 0x0800)
		return cx_ipv4(fr + off, end - off, rd - off);
	if (et == 0x86dd && mode >= AC_CSUMX_MODE_TCP46) {
		enum brcms_ac_csumx_why w = cx_ipv6(fr + off, end - off,
						    rd - off);

		if (v6 && w == AC_CSUMX_MARK)
			*v6 = true;
		return w;
	}
	return AC_CSUMX_PROTO;
}
