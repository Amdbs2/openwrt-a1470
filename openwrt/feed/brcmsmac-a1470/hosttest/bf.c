// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the plain parts of STBC and beamforming (J9 pass 4,
 * clean-room spec 37), not built into the
 * package: ../src/brcmsmac/ac_bfx.c. Build and run on the PC, from the
 * package directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_bfx.c hosttest/bf.c -o /tmp/bf
 *   /tmp/bf
 *
 * S2 (clean-room spec 37 §6.2): a one-stream block built as ac_block() builds it, then
 * made STBC: bit 6 of the third word, VHT PLCP byte 0 bit 3 and byte 1
 * bits 4:2 = 1, HT-SIG STBC = 01, mask of two chains, power byte of the
 * STBC code; the rest of the block unchanged.
 * F7: a one- or two-stream block made beamformed: bit 3 and the mask of
 * three chains in the first word, VHT PLCP byte 4 bit 0, link in bits 15:12
 * of the RTS/CTS command (bit 5 kept), power byte a1, STBC removed.
 * F11: eight peers, the eighth without a link; links given back and taken
 * again. Words of §1.1 and §1.2 for the values of F4.
 * Exit status 0 when every check passes.
 */
#include "ac_bfx.h"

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

static void put16(u8 *p, u16 v)
{
	p[0] = v & 0xff;
	p[1] = v >> 8;
}

static u16 get16(const u8 *p)
{
	return p[0] | p[1] << 8;
}

/*
 * A block as ac_block() of ac_xmit.c writes it (clean-room specs 26 §2.1 to §2.4 and
 * 25 §2.7): first word type | bit 2 | mask << 6 | width << 14; second word
 * position of the primary and the power byte; third word MCS and streams;
 * PLCP of VHT (clean-room spec 26 §2.2) or HT (clean-room spec 17 §2.4, 26 §2.3); 0x0C at
 * 0x00C0; rate field; RTS/CTS command.
 */
static void mk_block(u8 *b, u8 type, u8 mcs, u8 nss, u8 bw, u8 mask, u8 att,
		     u16 rts)
{
	u8 *p = b + AC_BFX_PLCP;

	memset(b, 0, AC_BFX_BLK_LEN);
	put16(b + AC_BFX_PHYCTL0, type | 0x0004 | (u16)mask << 6 | (u16)bw << 14);
	put16(b + AC_BFX_PHYCTL1, 1 | (u16)att << 3);
	if (type == AC_BFX_VHT) {
		put16(b + AC_BFX_PHYCTL2, (mcs & 0xf) | ((nss - 1) & 3) << 4);
		p[0] = (bw & 3) | 0x04 | (63 & 0x0f) << 4;
		p[1] = (63 >> 4) | ((nss - 1) & 7) << 2;
		p[2] = 0x80;
		p[3] = (mcs & 0xf) << 4;
		p[4] = 0x02;
	} else {
		u8 m = mcs + 8 * (nss - 1);

		put16(b + AC_BFX_PHYCTL2, m & 0x3f);
		p[0] = m | (bw ? 0x80 : 0);
		p[1] = 100;
		p[3] = 0x07;
	}
	put16(b + AC_BFX_BWFB, 0x00c0);
	put16(b + 0x0e, 650);
	put16(b + AC_BFX_RTSCTL, rts);
}

/* Bytes outside the fields a transformation may touch: unchanged */
static bool same_outside(const u8 *a, const u8 *b, u8 type)
{
	u8 x[AC_BFX_BLK_LEN], y[AC_BFX_BLK_LEN];

	memcpy(x, a, sizeof(x));
	memcpy(y, b, sizeof(y));
	/* pc0 bits 9:6 and 3; pc1 bits 10:3; pc2 bit 6; rts bits 15:12 */
	put16(x + 0, get16(x + 0) & ~0x03c8);
	put16(y + 0, get16(y + 0) & ~0x03c8);
	put16(x + 2, get16(x + 2) & ~0x07f8);
	put16(y + 2, get16(y + 2) & ~0x07f8);
	put16(x + 4, get16(x + 4) & ~0x0040);
	put16(y + 4, get16(y + 4) & ~0x0040);
	put16(x + 0x10, get16(x + 0x10) & 0x0fff);
	put16(y + 0x10, get16(y + 0x10) & 0x0fff);
	if (type == AC_BFX_VHT) {
		x[6] &= ~0x08; y[6] &= ~0x08;
		x[7] &= ~0x1c; y[7] &= ~0x1c;
		x[10] &= ~0x01; y[10] &= ~0x01;
	} else {
		x[9] &= ~0x30; y[9] &= ~0x30;
	}
	return !memcmp(x, y, sizeof(x));
}

static void test_s2(void)
{
	u8 b[AC_BFX_BLK_LEN], o[AC_BFX_BLK_LEN];
	struct brcms_ac_bfx_fields f;
	u8 bw, mcs;

	for (bw = 0; bw < 3; bw++)
		for (mcs = 0; mcs < 10; mcs++) {
			mk_block(b, AC_BFX_VHT, mcs, 1, bw, 0x1, 2, 0x0020);
			memcpy(o, b, sizeof(o));
			brcms_ac_bfx_stbc(b, AC_BFX_VHT, 0x3, 7);
			brcms_ac_bfx_read(b, AC_BFX_VHT, &f);
			CHECK(f.stbc, "VHT %u/%u: third word bit 6", mcs, bw);
			CHECK(f.vht_stbc && f.vht_nsts == 1,
			      "VHT %u/%u: PLCP STBC %u NSTS %u", mcs, bw,
			      f.vht_stbc, f.vht_nsts);
			CHECK(f.mask == 0x3 && f.att == 7, "VHT mask %x att %u",
			      f.mask, f.att);
			CHECK(!f.bf && !f.vht_bf && !f.link, "VHT: no beamforming bit");
			CHECK((f.pc0 & 3) == 3 && f.pc0 >> 14 == bw &&
			      (f.pc2 & 0xf) == mcs && !(f.pc2 & 0x30),
			      "VHT: type, width, MCS, streams kept");
			CHECK(f.bwfb == 0x00c0, "0x0c kept at 00c0");
			CHECK(same_outside(o, b, AC_BFX_VHT), "VHT: other bytes changed");
		}
	for (mcs = 0; mcs < 8; mcs++) {
		mk_block(b, AC_BFX_HT, mcs, 1, mcs & 1, 0x1, 0, 0);
		memcpy(o, b, sizeof(o));
		brcms_ac_bfx_stbc(b, AC_BFX_HT, 0x5, 3);
		brcms_ac_bfx_read(b, AC_BFX_HT, &f);
		CHECK(f.stbc && f.ht_stbc == 1 && b[AC_BFX_PLCP + 3] == 0x17,
		      "HT %u: HT-SIG byte 3 %02x", mcs, b[AC_BFX_PLCP + 3]);
		CHECK(f.mask == 0x5 && f.att == 3 && !f.bf, "HT mask, att");
		CHECK(same_outside(o, b, AC_BFX_HT), "HT: other bytes changed");
	}
	/* the power byte never above 31 (clean-room spec 16b §2.1) */
	mk_block(b, AC_BFX_VHT, 0, 1, 0, 1, 0, 0);
	brcms_ac_bfx_stbc(b, AC_BFX_VHT, 0x3, 40);
	brcms_ac_bfx_read(b, AC_BFX_VHT, &f);
	CHECK(f.att == 31, "power byte capped at 31: %u", f.att);
}

static void test_f7(void)
{
	u8 b[AC_BFX_BLK_LEN], o[AC_BFX_BLK_LEN];
	struct brcms_ac_bfx_fields f;
	u8 nss, link, bw;

	for (nss = 1; nss <= 2; nss++)
		for (link = 0; link < AC_BFX_NLINK; link++)
			for (bw = 0; bw < 3; bw++) {
				mk_block(b, AC_BFX_VHT, 4, nss, bw,
					 nss == 1 ? 0x1 : 0x3, 1, 0x0020);
				if (nss == 1)	/* STBC first: removed by the beamforming */
					brcms_ac_bfx_stbc(b, AC_BFX_VHT, 0x3, 2);
				memcpy(o, b, sizeof(o));
				brcms_ac_bfx_bf(b, AC_BFX_VHT, nss, 0x7, link, 9);
				brcms_ac_bfx_read(b, AC_BFX_VHT, &f);
				CHECK(f.bf && f.mask == 0x7 && f.vht_bf,
				      "VHT %u ss: bit 3 %u mask %x byte 4 bit 0 %u",
				      nss, f.bf, f.mask, f.vht_bf);
				CHECK(f.link == link && (f.rts & 0x0fff) == 0x0020,
				      "RTS/CTS %04x for link %u", f.rts, link);
				CHECK(f.att == 9 && !f.stbc && !f.vht_stbc &&
				      f.vht_nsts == nss - 1,
				      "att %u, STBC %u/%u, NSTS %u", f.att, f.stbc,
				      f.vht_stbc, f.vht_nsts);
				CHECK(f.bwfb == 0x00c0, "bit 8 of 0x0c never set");
				CHECK(same_outside(o, b, AC_BFX_VHT),
				      "VHT beamformed: other bytes changed");
			}
	mk_block(b, AC_BFX_HT, 7, 2, 1, 0x3, 0, 0);
	brcms_ac_bfx_bf(b, AC_BFX_HT, 2, 0x7, 3, 4);
	brcms_ac_bfx_read(b, AC_BFX_HT, &f);
	CHECK(f.bf && f.mask == 7 && f.link == 3 && !f.ht_stbc &&
	      b[AC_BFX_PLCP + 3] == 0x07, "HT beamformed block");

	/* §3.6 step 3: one and two streams, HT or VHT only */
	CHECK(brcms_ac_bfx_rate_ok(AC_BFX_VHT, 1) && brcms_ac_bfx_rate_ok(AC_BFX_HT, 2),
	      "one and two streams admitted");
	CHECK(!brcms_ac_bfx_rate_ok(AC_BFX_VHT, 3) && !brcms_ac_bfx_rate_ok(1, 1) &&
	      !brcms_ac_bfx_rate_ok(0, 1), "three streams, OFDM, CCK refused");
	/* §3.6 step 4, g = 0 */
	CHECK(brcms_ac_bfx_gain(1, 3) == 19 && brcms_ac_bfx_gain(1, 2) == 12 &&
	      brcms_ac_bfx_gain(2, 3) == 7 && brcms_ac_bfx_gain(3, 3) == 0,
	      "gains G");
	CHECK(brcms_ac_bfx_keep(1, 3, 0, 9) && !brcms_ac_bfx_keep(1, 3, 0, 10),
	      "1 -> 3: kept up to a1 - a0 = 9 half dB");
	CHECK(brcms_ac_bfx_keep(2, 3, 4, 7) && !brcms_ac_bfx_keep(2, 3, 4, 8),
	      "2 -> 3: kept up to a1 - a0 = 3 half dB");
	CHECK(brcms_ac_bfx_keep(3, 3, 5, 5) && !brcms_ac_bfx_keep(3, 3, 5, 6),
	      "3 -> 3: kept while a1 <= a0");
}

static void test_f11(void)
{
	struct brcms_ac_bfx_links l;
	u8 a[8][6];
	int i, n;

	memset(&l, 0, sizeof(l));
	for (i = 0; i < 8; i++) {
		memset(a[i], 0, 6);
		a[i][0] = 0x02;
		a[i][5] = i + 1;
	}
	for (i = 0; i < 7; i++) {
		n = brcms_ac_bfx_link_get(&l, a[i]);
		CHECK(n == i, "peer %d: link %d", i, n);
	}
	CHECK(brcms_ac_bfx_link_get(&l, a[7]) == -1, "eighth peer: no link");
	CHECK(brcms_ac_bfx_link_find(&l, a[7]) == -1, "eighth peer: not found");
	CHECK(brcms_ac_bfx_link_get(&l, a[3]) == 3, "same address: same link");
	CHECK(brcms_ac_bfx_link_count(&l) == 7, "seven links");
	brcms_ac_bfx_link_put(&l, 2);
	brcms_ac_bfx_link_put(&l, 5);
	CHECK(brcms_ac_bfx_link_get(&l, a[7]) == 2, "lowest free link after a removal");
	CHECK(brcms_ac_bfx_link_find(&l, a[2]) == -1, "removed peer gone");
	CHECK(brcms_ac_bfx_link_count(&l) == 6, "six links");
}

static void test_words(void)
{
	/* F4: VHT peer, 80 MHz */
	CHECK(brcms_ac_bfx_w08(true) == 0x0015 && brcms_ac_bfx_w08(false) == 0x001d,
	      "+0x08");
	CHECK(brcms_ac_bfx_w0c(true, 2) == 0x400d && brcms_ac_bfx_w0c(true, 1) == 0x200d &&
	      brcms_ac_bfx_w0c(false, 0) == 0x0005, "+0x0C");
	CHECK(brcms_ac_bfx_w10(true, 0) == 0x8410 && brcms_ac_bfx_w10(true, 1) == 0x8450 &&
	      brcms_ac_bfx_w10(true, 2) == 0x8490 && brcms_ac_bfx_w10(false, 0) == 0x0788 &&
	      brcms_ac_bfx_w10(false, 1) == 0x0798, "+0x10");
	CHECK(brcms_ac_bfx_w0a(true, 2, true, false) == 0x3 &&
	      brcms_ac_bfx_w0a(true, 3, true, false) == 0x2 &&
	      brcms_ac_bfx_w0a(false, 2, true, false) == 0x2 &&
	      brcms_ac_bfx_w0a(true, 2, false, true) == 0x5, "+0x0A");
	/* §1.2 */
	CHECK(brcms_ac_bfx_amt_word(0x0123, 0) == 0x1123, "link 0");
	CHECK(brcms_ac_bfx_amt_word(0x0123, 6) == 0xd123, "link 6");
	CHECK(brcms_ac_bfx_amt_word(0xf123, -1) == 0x0123, "cleared, 11:0 kept");
	CHECK(brcms_ac_bfx_amt_word(0xbabc, 2) == 0x5abc, "replaced, 11:0 kept");
}

int main(void)
{
	test_s2();
	test_f7();
	test_f11();
	test_words();
	printf("J9-37 bench: %d checks, %d failed: %s\n", checks, fails,
	       fails ? "FAILS" : "ok");
	return fails != 0;
}
