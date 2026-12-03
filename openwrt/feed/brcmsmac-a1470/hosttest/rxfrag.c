// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the reception with the body of the frame as a page fragment
 * (J9 pass 23, ac_rx_zc = 4): ../src/brcmsmac/ac_rxfragx.c, and the judge
 * of the checksum marking read through the head only (ac_rxcsumx.c,
 * brcms_ac_csumx_judge_hd). Built and run at each compile of the package
 * (Makefile, Build/HostTest); by hand, from the package directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_rxfragx.c \
 *      src/brcmsmac/ac_rxcsumx.c hosttest/rxfrag.c -o /tmp/rxfrag
 *   /tmp/rxfrag
 *
 * Frames of every shape the radio gives up (QoS or not, HT control, four
 * addresses, protected or not, IPv4 with options, IPv6, TCP with options,
 * UDP, other protocols) are built; the head must end exactly after the
 * last header, the IP header must be at the offset given, the fragment
 * must hold at least one byte of the body, and the judge given the head
 * alone must say what it says of the whole frame. Exit status 0 when every
 * check passes.
 */
#include "ac_rxfragx.h"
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
	u8 b[2400];
	unsigned int len;
	unsigned int hl;	/* 802.11 header, CCMP header included */
	unsigned int ip;	/* IP header */
	unsigned int hdrs;	/* end of the last header (L4 or IP) */
};

static void put_be16(u8 *p, unsigned int v)
{
	p[0] = v >> 8;
	p[1] = v;
}

#define FC_QOSDATA_TODS		0x4188	/* QoS data, ToDS, protected */
#define FC_PROT			0x4000
#define FC_ORDER		0x8000

/*
 * fc: frame control; et: EtherType; l4: 6, 17 or another protocol; ihl:
 * IPv4 header length in bytes; doff: TCP header length; pay: payload.
 */
static void build(struct fr *f, unsigned int fc, unsigned int et,
		  unsigned int l4, unsigned int ihl, unsigned int doff,
		  unsigned int pay)
{
	static const u8 snap[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };
	bool v6 = et == 0x86dd, prot = fc & FC_PROT;
	unsigned int o, iph = v6 ? 40 : ihl, l4h;

	l4h = l4 == 6 ? doff : l4 == 17 ? 8 : 0;
	memset(f, 0, sizeof(*f));
	f->b[0] = fc;
	f->b[1] = fc >> 8;
	f->b[4] = 0x02;				/* address 1, unicast */
	f->b[22] = 0x10;			/* sequence 1, fragment 0 */
	o = 24;
	if ((fc & 0x0300) == 0x0300)
		o += 6;
	if (fc & 0x0080) {
		f->b[o] = 0x00;			/* QoS control, TID 0 */
		o += 2;
		if (fc & FC_ORDER)
			o += 4;
	}
	if (prot) {
		f->b[o + 3] = 0x20;		/* extended IV */
		o += 8;
	}
	f->hl = o;
	memcpy(f->b + o, snap, 6);
	put_be16(f->b + o + 6, et);
	o += 8;
	f->ip = o;
	if (v6) {
		f->b[o] = 0x60;
		put_be16(f->b + o + 4, l4h + pay);
		f->b[o + 6] = l4;
	} else if (et == 0x0800) {
		f->b[o] = 0x40 | ihl / 4;
		put_be16(f->b + o + 2, iph + l4h + pay);
		put_be16(f->b + o + 6, 0x4000);	/* DF, not a fragment */
		f->b[o + 9] = l4;
	} else {
		iph = 0;
		l4h = 0;
	}
	o += iph;
	if (l4 == 6 && et != 0)
		f->b[o + 12] = (doff / 4) << 4;
	o += l4h;
	f->hdrs = o;
	o += pay;
	if (prot)
		o += 8;				/* MIC */
	f->len = o;
}

static void expect_frag(struct fr *f, const char *what)
{
	unsigned int head = 0, l3 = 0;
	enum brcms_ac_rxfragx_why w;

	w = brcms_ac_rxfragx_frame(f->b, f->len, &head, &l3);
	CHECK(w == AC_RXFRAGX_FRAG, "%s: got \"%s\"", what,
	      brcms_ac_rxfragx_name[w]);
	if (w != AC_RXFRAGX_FRAG)
		return;
	CHECK(head == f->hdrs, "%s: head %u, headers end at %u", what, head,
	      f->hdrs);
	CHECK(l3 == f->ip, "%s: IP header at %u, said %u", what, f->ip, l3);
	CHECK(head <= AC_RXFRAGX_HEAD_MAX, "%s: head %u", what, head);
	CHECK(head < f->len - ((f->b[1] & 0x40) ? 8 : 0),
	      "%s: no body left (head %u, length %u)", what, head, f->len);
}

static void expect_why(struct fr *f, enum brcms_ac_rxfragx_why want,
		       const char *what)
{
	unsigned int head = 0, l3 = 0;
	enum brcms_ac_rxfragx_why w;

	w = brcms_ac_rxfragx_frame(f->b, f->len, &head, &l3);
	CHECK(w == want, "%s: got \"%s\", expected \"%s\"", what,
	      brcms_ac_rxfragx_name[w], brcms_ac_rxfragx_name[want]);
}

/* The judge through the head says what it says of the whole frame */
static void same_judge(struct fr *f, const char *what)
{
	enum brcms_ac_csumx_why a, b;
	unsigned int head = 0, l3 = 0, mode;
	bool va, vb;

	if (brcms_ac_rxfragx_frame(f->b, f->len, &head, &l3) != AC_RXFRAGX_FRAG)
		return;
	for (mode = AC_CSUMX_MODE_TCP4; mode <= AC_CSUMX_MODE_TCP46; mode++) {
		a = brcms_ac_csumx_judge(f->b, f->len, AC_CSUMX_F_DECRYPTED,
					 mode, &va);
		b = brcms_ac_csumx_judge_hd(f->b, f->len, head,
					    AC_CSUMX_F_DECRYPTED, mode, &vb);
		CHECK(a == b && va == vb,
		      "%s, mode %u: whole frame \"%s\", head of %u \"%s\"",
		      what, mode, brcms_ac_csumx_name[a], head,
		      brcms_ac_csumx_name[b]);
	}
}

static void test_shapes(void)
{
	static const unsigned int fcs[] = {
		FC_QOSDATA_TODS,			/* station to AP */
		(FC_QOSDATA_TODS & ~0x0100) | 0x0200,	/* AP to station */
		FC_QOSDATA_TODS | FC_ORDER,		/* HT control */
		FC_QOSDATA_TODS | 0x0200,		/* four addresses */
		FC_QOSDATA_TODS & ~FC_PROT,		/* in clear */
		0x4108,					/* data, not QoS */
		0x0108,					/* data, not QoS, clear */
	};
	static const unsigned int pays[] = { 1, 200, 1000, 1448, 2000 };
	unsigned int i, p, ihl, doff;
	char what[96];
	static struct fr f;

	for (i = 0; i < ARRAY_SIZE(fcs); i++)
		for (p = 0; p < ARRAY_SIZE(pays); p++) {
			for (ihl = 20; ihl <= 60; ihl += 20)
				for (doff = 20; doff <= 60; doff += 12) {
					snprintf(what, sizeof(what),
						 "fc %04x, IPv4 IHL %u, TCP %u, payload %u",
						 fcs[i], ihl, doff, pays[p]);
					build(&f, fcs[i], 0x0800, 6, ihl, doff,
					      pays[p]);
					expect_frag(&f, what);
					same_judge(&f, what);
				}
			snprintf(what, sizeof(what), "fc %04x, IPv4 UDP, payload %u",
				 fcs[i], pays[p]);
			build(&f, fcs[i], 0x0800, 17, 20, 0, pays[p]);
			expect_frag(&f, what);
			snprintf(what, sizeof(what), "fc %04x, IPv4 ICMP, payload %u",
				 fcs[i], pays[p]);
			build(&f, fcs[i], 0x0800, 1, 20, 0, pays[p]);
			expect_frag(&f, what);
			snprintf(what, sizeof(what), "fc %04x, IPv6 TCP 32, payload %u",
				 fcs[i], pays[p]);
			build(&f, fcs[i], 0x86dd, 6, 0, 32, pays[p]);
			expect_frag(&f, what);
			same_judge(&f, what);
			snprintf(what, sizeof(what), "fc %04x, IPv6 UDP, payload %u",
				 fcs[i], pays[p]);
			build(&f, fcs[i], 0x86dd, 17, 0, 0, pays[p]);
			expect_frag(&f, what);
			snprintf(what, sizeof(what), "fc %04x, IPv6 hop-by-hop, payload %u",
				 fcs[i], pays[p]);
			build(&f, fcs[i], 0x86dd, 0, 0, 0, pays[p]);
			expect_frag(&f, what);
		}
}

static void test_refusals(void)
{
	static struct fr f;

	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	expect_frag(&f, "reference");
	build(&f, 0x4180, 0x0800, 6, 20, 20, 1000);	/* management */
	expect_why(&f, AC_RXFRAGX_NOTDATA, "management");
	build(&f, 0x41c8, 0x0800, 6, 20, 20, 1000);	/* QoS null */
	expect_why(&f, AC_RXFRAGX_NOTDATA, "QoS null");
	build(&f, FC_QOSDATA_TODS | 0x0400, 0x0800, 6, 20, 20, 1000);
	expect_why(&f, AC_RXFRAGX_FRAG80211, "more fragments");
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	f.b[22] |= 0x02;
	expect_why(&f, AC_RXFRAGX_FRAG80211, "fragment number 2");
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	f.b[24] |= 0x80;
	expect_why(&f, AC_RXFRAGX_AMSDU, "A-MSDU bit");
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	f.b[f.hl + 2] = 0x00;
	expect_why(&f, AC_RXFRAGX_SNAP, "LLC not UI");
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	f.b[f.hl + 5] = 0xf8;
	expect_frag(&f, "bridge tunnel");
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	f.b[f.hl + 5] = 0x01;
	expect_why(&f, AC_RXFRAGX_SNAP, "other OUI");
	build(&f, FC_QOSDATA_TODS, 0x888e, 0, 0, 0, 1000);
	expect_why(&f, AC_RXFRAGX_PROTO, "EAPOL");
	build(&f, FC_QOSDATA_TODS, 0x0806, 0, 0, 0, 1000);
	expect_why(&f, AC_RXFRAGX_PROTO, "ARP");
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	f.b[f.ip] = 0x55;
	expect_why(&f, AC_RXFRAGX_IP, "IP version 5");
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	f.b[f.ip] = 0x44;
	expect_why(&f, AC_RXFRAGX_IP, "IHL 4");
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	f.b[f.ip + 20 + 12] = 4 << 4;
	expect_why(&f, AC_RXFRAGX_IP, "TCP data offset 4");
	build(&f, FC_QOSDATA_TODS, 0x86dd, 6, 0, 20, 1000);
	f.b[f.ip] = 0x40;
	expect_why(&f, AC_RXFRAGX_IP, "IPv6 EtherType, version 4");
	/* IPv4 fragment past the first: the IP header alone */
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	put_be16(f.b + f.ip + 6, 0x0010);
	f.hdrs = f.ip + 20;
	expect_frag(&f, "IPv4 fragment offset 16");
	/* first fragment: TCP header there */
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	put_be16(f.b + f.ip + 6, 0x2000);
	expect_frag(&f, "IPv4 first fragment");
	/* no body left after the headers (a pure ACK, MIC alone after it) */
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 32, 0);
	expect_why(&f, AC_RXFRAGX_SHORT, "TCP without payload, protected");
	build(&f, FC_QOSDATA_TODS & ~FC_PROT, 0x0800, 6, 20, 32, 0);
	expect_why(&f, AC_RXFRAGX_SHORT, "TCP without payload, clear");
	/* TCP header cut by the end of the frame */
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 60, 0);
	f.len -= 8 + 30;
	expect_why(&f, AC_RXFRAGX_IP, "TCP options beyond the frame");
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 0);
	f.len = f.ip + 10 + 8;
	expect_why(&f, AC_RXFRAGX_SHORT, "10 bytes of IPv4");
	f.len = 20;
	expect_why(&f, AC_RXFRAGX_SHORT, "20 bytes");
	f.len = 25;		/* QoS control cut */
	expect_why(&f, AC_RXFRAGX_SHORT, "25 bytes, QoS");
	/* 30 + 2 + 4 + 8 + 8 + 60 + 60 = 172: within the bound */
	build(&f, FC_QOSDATA_TODS | 0x0200 | FC_ORDER, 0x0800, 6, 60, 60,
	      1000);
	expect_frag(&f, "longest headers");
}

/* A-MSDU subframes split by the driver: the MSDU alone, no MIC */
static void test_msdu(void)
{
	static struct fr f;
	unsigned int head, l3;
	enum brcms_ac_rxfragx_why w;

	build(&f, FC_QOSDATA_TODS & ~FC_PROT, 0x0800, 6, 20, 32, 1400);
	w = brcms_ac_rxfragx_msdu(f.b + f.hl, f.len - f.hl, &head, &l3);
	CHECK(w == AC_RXFRAGX_FRAG && head == 8 + 20 + 32 && l3 == 8,
	      "MSDU IPv4 TCP: %s, head %u, IP at %u",
	      brcms_ac_rxfragx_name[w], head, l3);
	build(&f, FC_QOSDATA_TODS & ~FC_PROT, 0x86dd, 17, 0, 0, 1400);
	w = brcms_ac_rxfragx_msdu(f.b + f.hl, f.len - f.hl, &head, &l3);
	CHECK(w == AC_RXFRAGX_FRAG && head == 8 + 40 + 8 && l3 == 8,
	      "MSDU IPv6 UDP: %s, head %u", brcms_ac_rxfragx_name[w], head);
	w = brcms_ac_rxfragx_msdu(f.b + f.hl, 8 + 40 + 8, &head, &l3);
	CHECK(w == AC_RXFRAGX_SHORT, "MSDU without payload: %s",
	      brcms_ac_rxfragx_name[w]);
	w = brcms_ac_rxfragx_msdu(f.b + f.hl, 7, &head, &l3);
	CHECK(w == AC_RXFRAGX_SHORT, "MSDU of 7 bytes: %s",
	      brcms_ac_rxfragx_name[w]);
}

/* The judge given a head shorter than the headers: refused, never read */
static void test_judge_head(void)
{
	static struct fr f;
	unsigned int h;
	enum brcms_ac_csumx_why w;

	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 1000);
	CHECK(brcms_ac_csumx_judge_hd(f.b, f.len, f.hdrs, AC_CSUMX_F_DECRYPTED,
				      AC_CSUMX_MODE_TCP4, NULL) == AC_CSUMX_MARK,
	      "head of the headers: marked");
	/* the TCP data offset is byte 12 of the TCP header */
	h = f.ip + 20 + 13;
	CHECK(brcms_ac_csumx_judge_hd(f.b, f.len, h, AC_CSUMX_F_DECRYPTED,
				      AC_CSUMX_MODE_TCP4, NULL) == AC_CSUMX_MARK,
	      "head to the TCP data offset: marked");
	for (h = 0; h < f.ip + 20 + 13; h++) {
		w = brcms_ac_csumx_judge_hd(f.b, f.len, h, AC_CSUMX_F_DECRYPTED,
					    AC_CSUMX_MODE_TCP4, NULL);
		CHECK(w == AC_CSUMX_SHORT, "head of %u: \"%s\"", h,
		      brcms_ac_csumx_name[w]);
	}
	build(&f, FC_QOSDATA_TODS, 0x86dd, 6, 0, 20, 1000);
	CHECK(brcms_ac_csumx_judge_hd(f.b, f.len, f.ip + 40 + 12,
				      AC_CSUMX_F_DECRYPTED, AC_CSUMX_MODE_TCP46,
				      NULL) == AC_CSUMX_SHORT,
	      "IPv6, head one byte short");
	CHECK(brcms_ac_csumx_judge_hd(f.b, f.len, f.ip + 40 + 13,
				      AC_CSUMX_F_DECRYPTED, AC_CSUMX_MODE_TCP46,
				      NULL) == AC_CSUMX_MARK,
	      "IPv6, head to the TCP data offset");
	/* hlen beyond len: the judge of the whole frame */
	build(&f, FC_QOSDATA_TODS, 0x0800, 6, 20, 20, 100);
	CHECK(brcms_ac_csumx_judge_hd(f.b, f.len, 5000, AC_CSUMX_F_DECRYPTED,
				      AC_CSUMX_MODE_TCP4, NULL) ==
	      brcms_ac_csumx_judge(f.b, f.len, AC_CSUMX_F_DECRYPTED,
				   AC_CSUMX_MODE_TCP4, NULL),
	      "head longer than the frame");
}

static void test_align(void)
{
	unsigned long d;
	unsigned int l3, a;

	for (d = 0x1000; d < 0x1008; d++)
		for (l3 = 30; l3 < 60; l3++) {
			a = brcms_ac_rxfragx_align(d, l3);
			CHECK(a < 4 && !((d + a + l3) & 3),
			      "data %#lx, IP at %u: reserve %u", d, l3, a);
		}
}

int main(void)
{
	test_shapes();
	test_refusals();
	test_msdu();
	test_judge_head();
	test_align();
	printf("%d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
