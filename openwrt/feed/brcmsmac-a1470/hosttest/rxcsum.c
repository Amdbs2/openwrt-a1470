// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the judge of the checksum marking on receive (J9 pass 13,
 * part A, clean-room spec 39 §3.5), not built into the
 * package: ../src/brcmsmac/ac_rxcsumx.c. Build and run on the PC, from the
 * package directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_rxcsumx.c hosttest/rxcsum.c \
 *      -o /tmp/rxcsum
 *   /tmp/rxcsum
 *
 * A QoS data frame from a station (ToDS), decrypted by the core (CCMP header
 * and MIC in place), LLC/SNAP, IPv4 or IPv6, TCP, is built, then changed one
 * field at a time; each change must give its reason, and the plain frame
 * the mark. Exit status 0 when every check passes.
 */
#include "ac_rxcsumx.h"

static int fails, checks;

#define CHECK(c, ...) do {					\
	checks++;						\
	if (!(c)) {						\
		fails++;					\
		printf("FAIL %s:%d: ", __FILE__, __LINE__);	\
		printf(__VA_ARGS__);				\
		printf("\n");					\
	}							\
} while (0)

struct fr {
	u8 b[2048];
	unsigned int len;
	unsigned int hl;	/* 802.11 header */
	unsigned int ip;	/* IP header */
};

static void put_be16(u8 *p, unsigned int v)
{
	p[0] = v >> 8;
	p[1] = v;
}

/*
 * fc: frame control; htc: HT control present; v6: IPv6; pay: TCP payload;
 * prot: CCMP header and MIC present.
 */
static void build(struct fr *f, unsigned int fc, bool v6, unsigned int pay,
		  bool prot)
{
	static const u8 snap[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };
	unsigned int o, iph = v6 ? 40 : 20, tcp = 20;

	memset(f, 0, sizeof(*f));
	f->b[0] = fc;
	f->b[1] = fc >> 8;
	f->b[4] = 0x02;				/* address 1, unicast */
	f->b[22] = 0x10;			/* sequence 1, fragment 0 */
	f->b[24] = 0x00;			/* QoS control, TID 0 */
	f->hl = 26 + ((fc & 0x8000) ? 4 : 0);
	o = f->hl;
	if (prot) {
		f->b[o + 3] = 0x20;		/* extended IV */
		o += 8;
	}
	memcpy(f->b + o, snap, 6);
	put_be16(f->b + o + 6, v6 ? 0x86dd : 0x0800);
	o += 8;
	f->ip = o;
	if (v6) {
		f->b[o] = 0x60;
		put_be16(f->b + o + 4, tcp + pay);
		f->b[o + 6] = 6;
	} else {
		f->b[o] = 0x45;
		put_be16(f->b + o + 2, iph + tcp + pay);
		put_be16(f->b + o + 6, 0x4000);	/* DF, not a fragment */
		f->b[o + 9] = 6;
	}
	o += iph;
	f->b[o + 12] = 5 << 4;			/* data offset 5 words */
	o += tcp + pay;
	if (prot)
		o += 8;				/* MIC */
	f->len = o;
}

#define FC_QOSDATA_TODS		0x4188	/* QoS data, ToDS, protected */
#define DEC			AC_CSUMX_F_DECRYPTED
#define M1			AC_CSUMX_MODE_TCP4
#define M2			AC_CSUMX_MODE_TCP46

static enum brcms_ac_csumx_why judge(struct fr *f, unsigned int flags,
				     unsigned int mode)
{
	return brcms_ac_csumx_judge(f->b, f->len, flags, mode, NULL);
}

#define EXPECT(f, flags, mode, w, what) do {				\
	enum brcms_ac_csumx_why _r = judge(f, flags, mode);		\
	CHECK(_r == (w), "%s: got \"%s\", expected \"%s\"", what,	\
	      brcms_ac_csumx_name[_r], brcms_ac_csumx_name[w]);	\
} while (0)

int main(void)
{
	static struct fr f;
	bool v6;
	unsigned int pay;

	/* plain frames, several lengths, both directions, HT control */
	for (pay = 0; pay <= 1460; pay += 365) {
		build(&f, FC_QOSDATA_TODS, false, pay, true);
		EXPECT(&f, DEC, M1, AC_CSUMX_MARK, "IPv4 TCP, ToDS");
		EXPECT(&f, DEC, M2, AC_CSUMX_MARK, "IPv4 TCP, mode 2");
	}
	build(&f, (FC_QOSDATA_TODS & ~0x0100) | 0x0200, false, 100, true);
	EXPECT(&f, DEC, M1, AC_CSUMX_MARK, "IPv4 TCP, FromDS");
	build(&f, FC_QOSDATA_TODS | 0x8000, false, 100, true);
	EXPECT(&f, DEC, M1, AC_CSUMX_MARK, "IPv4 TCP, HT control");
	build(&f, FC_QOSDATA_TODS, true, 1000, true);
	EXPECT(&f, DEC, M1, AC_CSUMX_PROTO, "IPv6 TCP, mode 1");
	EXPECT(&f, DEC, M2, AC_CSUMX_MARK, "IPv6 TCP, mode 2");
	CHECK(brcms_ac_csumx_judge(f.b, f.len, DEC, M2, &v6) == AC_CSUMX_MARK &&
	      v6, "IPv6 flag");
	/* padding after the IP datagram (shorter IP length): still marked */
	build(&f, FC_QOSDATA_TODS, false, 20, true);
	put_be16(f.b + f.ip + 2, 40);
	EXPECT(&f, DEC, M1, AC_CSUMX_MARK, "IPv4 shorter than the body");

	/* receive status */
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	EXPECT(&f, DEC | AC_CSUMX_F_FCSBAD, M1, AC_CSUMX_FCS, "FCS error");
	EXPECT(&f, 0, M1, AC_CSUMX_NOTHW, "protected, software decryption");
	build(&f, FC_QOSDATA_TODS & ~0x4000, false, 100, false);
	EXPECT(&f, 0, M1, AC_CSUMX_CLEAR, "not protected");
	EXPECT(&f, DEC, M1, AC_CSUMX_CLEAR, "not protected, flag set");

	/* 802.11 header */
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	EXPECT(&f, DEC, M1, AC_CSUMX_MARK, "reference");
	f.len = 25;
	EXPECT(&f, DEC, M1, AC_CSUMX_SHORT, "25 bytes");
	build(&f, 0x4108, false, 100, true);		/* data, not QoS */
	EXPECT(&f, DEC, M1, AC_CSUMX_NOTQOSDATA, "data without QoS");
	build(&f, 0x41c8, false, 100, true);		/* QoS null */
	EXPECT(&f, DEC, M1, AC_CSUMX_NOTQOSDATA, "QoS null");
	build(&f, 0x4180, false, 100, true);		/* management type */
	EXPECT(&f, DEC, M1, AC_CSUMX_NOTQOSDATA, "management");
	build(&f, FC_QOSDATA_TODS | 0x0200, false, 100, true);
	EXPECT(&f, DEC, M1, AC_CSUMX_DS, "four addresses");
	build(&f, FC_QOSDATA_TODS & ~0x0100, false, 100, true);
	EXPECT(&f, DEC, M1, AC_CSUMX_DS, "no DS bit");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.b[4] = 0x01;
	EXPECT(&f, DEC, M1, AC_CSUMX_GROUP, "group address 1");
	build(&f, FC_QOSDATA_TODS | 0x0400, false, 100, true);
	EXPECT(&f, DEC, M1, AC_CSUMX_FRAG, "more fragments");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.b[22] |= 0x01;
	EXPECT(&f, DEC, M1, AC_CSUMX_FRAG, "fragment number 1");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.b[24] |= 0x80;
	EXPECT(&f, DEC, M1, AC_CSUMX_AMSDU, "A-MSDU bit");

	/* LLC/SNAP and EtherType */
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.b[f.hl + 8 + 2] = 0x00;
	EXPECT(&f, DEC, M1, AC_CSUMX_SNAP, "LLC not UI");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.b[f.hl + 8 + 5] = 0xf8;			/* bridge tunnel */
	EXPECT(&f, DEC, M1, AC_CSUMX_SNAP, "bridge tunnel");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	put_be16(f.b + f.hl + 8 + 6, 0x888e);		/* EAPOL */
	EXPECT(&f, DEC, M2, AC_CSUMX_PROTO, "EAPOL");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.len = f.hl + 8 + 8 + 8 - 1;
	EXPECT(&f, DEC, M1, AC_CSUMX_SHORT, "no room for LLC/SNAP");

	/* IPv4 */
	build(&f, FC_QOSDATA_TODS, false, 0, true);
	f.len = f.ip + 19 + 8;
	EXPECT(&f, DEC, M1, AC_CSUMX_SHORT, "19 bytes of IPv4");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.b[f.ip] = 0x55;
	EXPECT(&f, DEC, M1, AC_CSUMX_IP, "IP version 5");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.b[f.ip] = 0x44;
	EXPECT(&f, DEC, M1, AC_CSUMX_IP, "IHL 4");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	put_be16(f.b + f.ip + 2, 140 + 1);
	EXPECT(&f, DEC, M1, AC_CSUMX_IP, "total length beyond the body");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	put_be16(f.b + f.ip + 2, 39);
	EXPECT(&f, DEC, M1, AC_CSUMX_IP, "total length below 40");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	put_be16(f.b + f.ip + 6, 0x2000);
	EXPECT(&f, DEC, M1, AC_CSUMX_IPFRAG, "IPv4 more fragments");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	put_be16(f.b + f.ip + 6, 0x0001);
	EXPECT(&f, DEC, M1, AC_CSUMX_IPFRAG, "IPv4 fragment offset");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.b[f.ip + 9] = 17;
	EXPECT(&f, DEC, M1, AC_CSUMX_L4, "UDP");
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.b[f.ip + 20 + 12] = 4 << 4;
	EXPECT(&f, DEC, M1, AC_CSUMX_TCP, "TCP data offset 4");
	build(&f, FC_QOSDATA_TODS, false, 0, true);
	f.b[f.ip + 20 + 12] = 6 << 4;
	EXPECT(&f, DEC, M1, AC_CSUMX_TCP, "TCP header beyond the segment");
	/* IPv4 options: IHL 6, TCP after them */
	build(&f, FC_QOSDATA_TODS, false, 100, true);
	f.b[f.ip] = 0x46;
	f.b[f.ip + 24 + 12] = 5 << 4;
	EXPECT(&f, DEC, M1, AC_CSUMX_MARK, "IPv4 with options");

	/* IPv6 */
	build(&f, FC_QOSDATA_TODS, true, 100, true);
	f.b[f.ip + 6] = 0;				/* hop-by-hop */
	EXPECT(&f, DEC, M2, AC_CSUMX_L4, "IPv6 extension header");
	build(&f, FC_QOSDATA_TODS, true, 100, true);
	put_be16(f.b + f.ip + 4, 121);
	EXPECT(&f, DEC, M2, AC_CSUMX_IP, "IPv6 payload beyond the body");
	build(&f, FC_QOSDATA_TODS, true, 100, true);
	put_be16(f.b + f.ip + 4, 0);
	EXPECT(&f, DEC, M2, AC_CSUMX_IP, "IPv6 jumbo or empty");
	build(&f, FC_QOSDATA_TODS, true, 0, true);
	f.len = f.ip + 39 + 8;
	EXPECT(&f, DEC, M2, AC_CSUMX_SHORT, "39 bytes of IPv6");

	printf("%d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
