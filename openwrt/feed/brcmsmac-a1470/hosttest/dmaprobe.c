// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the plain part of the probe of DMA coherence in reception
 * (J9 pass 10, 24/11/2026; clean-room spec 39
 * §3.2, §8 question 1), not built into the package:
 * ../src/brcmsmac/ac_dmaprobex.c. Build and run on the PC, from the package
 * directory:
 *
 *   cc -O2 -Wall -Wextra -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_dmaprobex.c \
 *      hosttest/dmaprobe.c -o /tmp/dmaprobe
 *   /tmp/dmaprobe
 *
 * A probe buffer is filled with the pattern, then what the core would write
 * (receive header of 40 bytes, PLCP, MPDU with its FCS) is put over it, in
 * whole or in part, and the judge is checked: right by CRC, right without a
 * line at the pattern (decrypted by the core, A-MSDU piece), pattern intact,
 * wrong content (a byte, a line left at the pattern, the partial last line,
 * lines of an older post), other (null, short, beyond the buffer), FCS
 * error. Then the choice of the probe slots, the cookies, and the book of the
 * pages over a random life of the ring: every page taken is given back.
 * J9 pass 11: the modes 5 to 7 of the slots; for the transmit probe, the
 * segments the workaround of clean-room spec 39 §3.8 would cut, the split of a frame,
 * the kind of a body (ICMP echo and its sequence number, EAPOL) and the mode
 * of a frame. Exit status 0 when every check passes.
 */
#include "ac_dmaprobex.h"
#include <linux/crc32.h>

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
	p[0] = v;
	p[1] = v >> 8;
}

static void put32(u8 *p, u32 v)
{
	put16(p, v);
	put16(p + 2, v >> 16);
}

static u32 seed = 1;

static u32 rnd(void)
{
	seed = seed * 1103515245u + 12345u;
	return seed >> 8;
}

/*
 * What the core writes for an MPDU of mlen bytes (FCS included) into buf,
 * over the pattern: header (RxFrameSize, RxStatus1, RxStatus2), pad, PLCP,
 * MPDU with a right FCS. Returns RxFrameSize.
 */
static unsigned int core_write(u8 *buf, unsigned int mlen, bool pad, u16 rs1,
			       u16 rs2)
{
	unsigned int p = pad ? 2 : 0, len = p + AC_PROBEX_PLCP + mlen, k;
	u8 *fr = buf + AC_PROBEX_RXH + p + AC_PROBEX_PLCP;

	memset(buf, 0, AC_PROBEX_RXH + p + AC_PROBEX_PLCP);
	put16(buf, len);
	put16(buf + 0x04, 1);				/* PhyRxStatus_0: OFDM */
	put16(buf + AC_PROBEX_RS1, rs1 | (pad ? AC_PROBEX_RS1_PBPRES : 0));
	put16(buf + AC_PROBEX_RS2, rs2);
	put16(buf + 0x16, 36);				/* RxChan */
	for (k = 0; k < AC_PROBEX_PLCP; k++)
		buf[AC_PROBEX_RXH + p + k] = 0x0b + k;
	fr[0] = 0x88;					/* QoS data */
	fr[1] = 0x01;
	for (k = 2; k < mlen - 4; k++)
		fr[k] = rnd();
	put32(fr + mlen - 4, ~crc32_le(~0u, fr, mlen - 4));
	return len;
}

static void test_crc_shim(void)
{
	const char *s = "123456789";

	CHECK(~crc32_le(~0u, (const u8 *)s, 9) == 0xcbf43926,
	      "CRC-32 of 123456789: %08x", ~crc32_le(~0u, (const u8 *)s, 9));
}

static void test_pattern(void)
{
	u8 b[AC_PROBEX_ZONE];
	struct brcms_ac_probex_res r;
	unsigned int off;
	bool distinct = true;

	brcms_ac_probex_fill(b, 0x1234);
	CHECK(brcms_ac_probex_first_word(b, 0x1234), "first word");
	CHECK(!brcms_ac_probex_first_word(b, 0x1235), "first word, other cookie");
	CHECK((b[0] | b[1] << 8) >= 0xf000, "RxFrameSize of the pattern %u",
	      b[0] | b[1] << 8);
	for (off = 4; off < AC_PROBEX_ZONE; off += 4)
		if (brcms_ac_probex_word(0x1234, off) ==
		    brcms_ac_probex_word(0x1234, off - 4))
			distinct = false;
	CHECK(distinct, "words of a buffer all different");

	brcms_ac_probex_judge(b, 0x1234, &r);
	CHECK(r.cls == AC_PROBEX_INTACT, "untouched: class %u", r.cls);
	CHECK(r.npat == AC_PROBEX_NLINE && r.first == 0 && r.last == 63,
	      "untouched: %u lines, %d to %d", r.npat, r.first, r.last);
	CHECK(!brcms_ac_probex_good(&r), "untouched not good");

	/* the header written, nothing else (the core stopped: line 1 at it) */
	brcms_ac_probex_fill(b, 7);
	put16(b, 200);
	put16(b + AC_PROBEX_RS1, 0);
	brcms_ac_probex_judge(b, 7, &r);
	CHECK(r.cls == AC_PROBEX_WRONG && (r.pat_frame & 2),
	      "header only: class %u, frame lines %llx", r.cls,
	      (unsigned long long)r.pat_frame);
	/* line 0 at the pattern, the rest written: intact all the same */
	brcms_ac_probex_fill(b, 9);
	core_write(b, 300, false, 0, 0);
	brcms_ac_probex_fill(b, 9);
	memset(b + 32, 0x55, 400);
	brcms_ac_probex_judge(b, 9, &r);
	CHECK(r.cls == AC_PROBEX_INTACT && r.first == 0,
	      "line 0 at the pattern: class %u", r.cls);
}

static void test_right(void)
{
	static const unsigned int mlens[] = { 24, 28, 60, 100, 1500, 1538,
					      2048 - 40 - 6 - 2 };
	u8 b[AC_PROBEX_ZONE];
	struct brcms_ac_probex_res r;
	unsigned int k, len, end, p;

	for (p = 0; p < 2; p++)
		for (k = 0; k < ARRAY_SIZE(mlens); k++) {
			brcms_ac_probex_fill(b, 0x4242);
			len = core_write(b, mlens[k], p, 0, 0);
			brcms_ac_probex_judge(b, 0x4242, &r);
			CHECK(r.cls == AC_PROBEX_RIGHT_CRC && r.crc_used &&
			      r.crc_ok && !r.pat_frame && r.len == len,
			      "MPDU %u pad %u: class %u crc %08x fcs %08x frame lines %llx",
			      mlens[k], p, r.cls, r.crc, r.fcs,
			      (unsigned long long)r.pat_frame);
			CHECK(brcms_ac_probex_good(&r), "right is good");
			/* lines after the frame: still the pattern, not in it */
			end = AC_PROBEX_RXH + len;
			CHECK(r.npat == AC_PROBEX_NLINE -
			      (end + AC_PROBEX_LINE - 1) / AC_PROBEX_LINE,
			      "MPDU %u pad %u: %u lines at the pattern", mlens[k],
			      p, r.npat);
		}
	/* the whole buffer used: no line left at the pattern */
	brcms_ac_probex_fill(b, 1);
	len = core_write(b, 2048 - 40 - 6, false, 0, 0);
	brcms_ac_probex_judge(b, 1, &r);
	CHECK(r.cls == AC_PROBEX_RIGHT_CRC && r.npat == 0 && r.first == -1,
	      "full buffer: class %u, %u lines", r.cls, r.npat);
}

static void test_wrong(void)
{
	u8 b[AC_PROBEX_ZONE], old[AC_PROBEX_ZONE];
	struct brcms_ac_probex_res r;
	unsigned int len, l;

	/* one byte of the body changed: CRC */
	brcms_ac_probex_fill(b, 0x77);
	len = core_write(b, 1000, false, 0, 0);
	b[AC_PROBEX_RXH + AC_PROBEX_PLCP + 500] ^= 0x10;
	brcms_ac_probex_judge(b, 0x77, &r);
	CHECK(r.cls == AC_PROBEX_WRONG && r.crc_used && !r.crc_ok &&
	      !r.pat_frame, "byte changed: class %u", r.cls);
	CHECK(!brcms_ac_probex_good(&r), "wrong is not good");

	/* lines 10 to 12 left at the pattern (stale lines in a cache) */
	brcms_ac_probex_fill(b, 0x77);
	len = core_write(b, 1000, false, 0, 0);
	for (l = 10; l <= 12; l++) {
		u8 t[AC_PROBEX_ZONE];

		brcms_ac_probex_fill(t, 0x77);
		memcpy(b + l * 32, t + l * 32, 32);
	}
	brcms_ac_probex_judge(b, 0x77, &r);
	CHECK(r.cls == AC_PROBEX_WRONG && r.pat_frame == 0x1c00ull &&
	      r.first == 10, "lines 10-12: class %u frame %llx first %d",
	      r.cls, (unsigned long long)r.pat_frame, r.first);

	/* decrypted by the core: the same lines, no CRC, still wrong */
	brcms_ac_probex_fill(b, 0x78);
	core_write(b, 1000, false, AC_PROBEX_RS1_DECATMPT, 0);
	brcms_ac_probex_fill(old, 0x78);
	memcpy(b + 20 * 32, old + 20 * 32, 32);
	brcms_ac_probex_judge(b, 0x78, &r);
	CHECK(r.cls == AC_PROBEX_WRONG && !r.crc_used && r.dec,
	      "decrypted with a line at the pattern: class %u", r.cls);

	/* partial last line: 8 bytes of the frame in it, at the pattern */
	brcms_ac_probex_fill(b, 0x79);
	len = core_write(b, 96 + 8 - 40 - 6, false, 0, 0);	/* end at 104 */
	CHECK(AC_PROBEX_RXH + len == 104, "end at %u", AC_PROBEX_RXH + len);
	brcms_ac_probex_fill(old, 0x79);
	memcpy(b + 96, old + 96, 8);
	brcms_ac_probex_judge(b, 0x79, &r);
	CHECK(r.cls == AC_PROBEX_WRONG && r.pat_frame == 8,
	      "partial line: class %u frame %llx", r.cls,
	      (unsigned long long)r.pat_frame);
	/* 2 bytes of the frame in the last line: not judged by the pattern */
	brcms_ac_probex_fill(b, 0x7a);
	len = core_write(b, 96 + 2 - 40 - 6, false, 0, 0);
	brcms_ac_probex_judge(b, 0x7a, &r);
	CHECK(r.cls == AC_PROBEX_RIGHT_CRC && !r.pat_frame,
	      "2 bytes in the last line: class %u", r.cls);

	/* lines of an older post (another cookie): content, wrong by CRC */
	brcms_ac_probex_fill(b, 0x80);
	core_write(b, 1200, false, 0, 0);
	brcms_ac_probex_fill(old, 0x7f);
	memcpy(b + 15 * 32, old + 15 * 32, 64);
	brcms_ac_probex_judge(b, 0x80, &r);
	CHECK(r.cls == AC_PROBEX_WRONG && r.crc_used && !r.pat_frame,
	      "older pattern: class %u", r.cls);
	/* the same decrypted: no CRC, judged right (limit of the check) */
	brcms_ac_probex_fill(b, 0x80);
	core_write(b, 1200, false, AC_PROBEX_RS1_DECATMPT, 0);
	memcpy(b + 15 * 32, old + 15 * 32, 64);
	brcms_ac_probex_judge(b, 0x80, &r);
	CHECK(r.cls == AC_PROBEX_RIGHT_CLEAN,
	      "older pattern, decrypted: class %u (the check is the current pattern only)",
	      r.cls);
	(void)len;
}

static void test_clean_other_fcs(void)
{
	u8 b[AC_PROBEX_ZONE];
	struct brcms_ac_probex_res r;
	unsigned int len;

	/* decrypted: body plain, FCS of the cipher text: no CRC */
	brcms_ac_probex_fill(b, 0x10);
	len = core_write(b, 800, true, AC_PROBEX_RS1_DECATMPT, 0);
	b[AC_PROBEX_RXH + 2 + AC_PROBEX_PLCP + 100] ^= 0xff;
	brcms_ac_probex_judge(b, 0x10, &r);
	CHECK(r.cls == AC_PROBEX_RIGHT_CLEAN && r.dec && !r.amsdu &&
	      !r.crc_used && r.len == len, "decrypted: class %u", r.cls);
	CHECK(brcms_ac_probex_good(&r), "decrypted is good");

	/* middle piece of an A-MSDU, 30 bytes, no PLCP */
	brcms_ac_probex_fill(b, 0x11);
	memset(b, 0xab, AC_PROBEX_RXH + 30);
	put16(b, 30);
	put16(b + AC_PROBEX_RS1, 0);
	put16(b + AC_PROBEX_RS2, AC_PROBEX_RS2_AMSDU);
	brcms_ac_probex_judge(b, 0x11, &r);
	CHECK(r.cls == AC_PROBEX_RIGHT_CLEAN && r.amsdu,
	      "A-MSDU piece: class %u", r.cls);
	/* 8 bytes: too short for a frame, not for a piece */
	put16(b, 8);
	brcms_ac_probex_judge(b, 0x11, &r);
	CHECK(r.cls == AC_PROBEX_RIGHT_CLEAN, "short piece: class %u", r.cls);
	put16(b + AC_PROBEX_RS2, 0);
	brcms_ac_probex_judge(b, 0x11, &r);
	CHECK(r.cls == AC_PROBEX_OTHER, "short frame: class %u", r.cls);

	/* null, beyond the buffer */
	put16(b, 0);
	brcms_ac_probex_judge(b, 0x11, &r);
	CHECK(r.cls == AC_PROBEX_OTHER, "null: class %u", r.cls);
	put16(b, 2048 - 40 + 1);
	brcms_ac_probex_judge(b, 0x11, &r);
	CHECK(r.cls == AC_PROBEX_OTHER && !brcms_ac_probex_good(&r),
	      "giant: class %u", r.cls);

	/* FCS error from the core: apart, good only without pattern lines */
	brcms_ac_probex_fill(b, 0x12);
	core_write(b, 500, false, AC_PROBEX_RS1_FCSERR, 0);
	b[AC_PROBEX_RXH + AC_PROBEX_PLCP + 50] ^= 1;
	brcms_ac_probex_judge(b, 0x12, &r);
	CHECK(r.cls == AC_PROBEX_FCSERR && brcms_ac_probex_good(&r),
	      "FCS error: class %u", r.cls);
	{
		u8 t[AC_PROBEX_ZONE];

		brcms_ac_probex_fill(t, 0x12);
		memcpy(b + 5 * 32, t + 5 * 32, 32);
	}
	brcms_ac_probex_judge(b, 0x12, &r);
	CHECK(r.cls == AC_PROBEX_FCSERR && !brcms_ac_probex_good(&r),
	      "FCS error with a line at the pattern: class %u", r.cls);
}

static void test_slots(void)
{
	unsigned int i, n, m[4] = { 0 }, m7[8];

	for (n = 0, i = 0; i < 64; i++)
		n += !!brcms_ac_probex_slot_mode(i, 8, AC_PROBEX_HIGH);
	CHECK(n == 8, "one in 8: %u slots", n);
	CHECK(brcms_ac_probex_slot_mode(8, 8, AC_PROBEX_HIGH) == 2 &&
	      !brcms_ac_probex_slot_mode(9, 8, AC_PROBEX_HIGH), "slots 8, 9");
	for (i = 0; i < 64; i++)
		m[brcms_ac_probex_slot_mode(i, 8, AC_PROBEX_ALL)]++;
	CHECK(m[1] == 3 && m[2] == 3 && m[3] == 2 && m[0] == 56,
	      "mode 4: %u %u %u, %u ordinary", m[1], m[2], m[3], m[0]);
	CHECK(brcms_ac_probex_slot_mode(0, 8, AC_PROBEX_ALL) == 1 &&
	      brcms_ac_probex_slot_mode(8, 8, AC_PROBEX_ALL) == 2 &&
	      brcms_ac_probex_slot_mode(16, 8, AC_PROBEX_ALL) == 3 &&
	      brcms_ac_probex_slot_mode(24, 8, AC_PROBEX_ALL) == 1, "mode 4 order");
	for (n = 0, i = 0; i < 64; i++)
		n += !!brcms_ac_probex_slot_mode(i, 64, AC_PROBEX_WITNESS);
	CHECK(n == 1, "one in 64: %u", n);
	for (n = 0, i = 0; i < 64; i++)
		n += !!brcms_ac_probex_slot_mode(i, 8, AC_PROBEX_OFF) +
		     !!brcms_ac_probex_slot_mode(i, 8, 14) +
		     !!brcms_ac_probex_slot_mode(i, 0, 2);
	CHECK(n == 0, "off, mode 14, every 0: %u", n);
	CHECK(!brcms_ac_probex_slot_mode(64, 8, 2), "slot 64");

	/* J9 pass 11: modes 5 and 6 alone, mode 7 = 1, 2, 5, 6 in turn */
	CHECK(brcms_ac_probex_slot_mode(16, 8, AC_PROBEX_HCLEAN) == 5 &&
	      brcms_ac_probex_slot_mode(16, 8, AC_PROBEX_HINV) == 6 &&
	      !brcms_ac_probex_slot_mode(17, 8, AC_PROBEX_HINV), "modes 5, 6");
	memset(m7, 0, sizeof(m7));
	for (i = 0; i < 64; i++)
		m7[brcms_ac_probex_slot_mode(i, 8, AC_PROBEX_ALLH)]++;
	CHECK(m7[1] == 2 && m7[2] == 2 && m7[5] == 2 && m7[6] == 2 &&
	      m7[3] == 0 && m7[4] == 0 && m7[0] == 56,
	      "mode 7: %u %u %u %u, 3: %u, 4: %u, %u ordinary", m7[1], m7[2],
	      m7[5], m7[6], m7[3], m7[4], m7[0]);
	CHECK(brcms_ac_probex_slot_mode(0, 8, AC_PROBEX_ALLH) == 1 &&
	      brcms_ac_probex_slot_mode(8, 8, AC_PROBEX_ALLH) == 2 &&
	      brcms_ac_probex_slot_mode(16, 8, AC_PROBEX_ALLH) == 5 &&
	      brcms_ac_probex_slot_mode(24, 8, AC_PROBEX_ALLH) == 6 &&
	      brcms_ac_probex_slot_mode(32, 8, AC_PROBEX_ALLH) == 1, "mode 7 order");
	for (n = 0, i = 0; i < 64; i++)
		n += !!brcms_ac_probex_slot_mode(i, 16, AC_PROBEX_ALLH);
	CHECK(n == 4, "mode 7, one in 16: %u", n);
	CHECK(brcms_ac_probex_high(2) && brcms_ac_probex_high(5) &&
	      brcms_ac_probex_high(6) && !brcms_ac_probex_high(1) &&
	      !brcms_ac_probex_high(3) && !brcms_ac_probex_high(4) &&
	      !brcms_ac_probex_high(7), "high memory modes");
	CHECK(brcms_ac_probex_mixed(4) && brcms_ac_probex_mixed(7) &&
	      !brcms_ac_probex_mixed(5), "mixed modes");

	/* J9 pass 12: mode 8 alone, mode 9 = 1, 2, 8, 5 in turn */
	CHECK(brcms_ac_probex_slot_mode(16, 8, AC_PROBEX_L1) == 8 &&
	      !brcms_ac_probex_slot_mode(17, 8, AC_PROBEX_L1), "mode 8");
	{
		unsigned int m9[10] = { 0 };

		for (i = 0; i < 64; i++)
			m9[brcms_ac_probex_slot_mode(i, 8, AC_PROBEX_ALLL1)]++;
		CHECK(m9[1] == 2 && m9[2] == 2 && m9[8] == 2 && m9[5] == 2 &&
		      m9[3] == 0 && m9[6] == 0 && m9[9] == 0 && m9[0] == 56,
		      "mode 9: %u %u %u %u, %u ordinary", m9[1], m9[2], m9[8],
		      m9[5], m9[0]);
	}
	CHECK(brcms_ac_probex_slot_mode(0, 8, AC_PROBEX_ALLL1) == 1 &&
	      brcms_ac_probex_slot_mode(8, 8, AC_PROBEX_ALLL1) == 2 &&
	      brcms_ac_probex_slot_mode(16, 8, AC_PROBEX_ALLL1) == 8 &&
	      brcms_ac_probex_slot_mode(24, 8, AC_PROBEX_ALLL1) == 5 &&
	      brcms_ac_probex_slot_mode(32, 8, AC_PROBEX_ALLL1) == 1, "mode 9 order");
	CHECK(brcms_ac_probex_high(8) && !brcms_ac_probex_high(9) &&
	      brcms_ac_probex_mixed(9) && !brcms_ac_probex_mixed(8) &&
	      brcms_ac_probex_low(3) && !brcms_ac_probex_low(1) &&
	      !brcms_ac_probex_low(8), "modes 8, 9: memory, mixed");
	CHECK(AC_PROBEX_NMODE > AC_PROBEX_L1, "counters cover mode 8");

	/* J9 pass 12b: modes 10 to 12, mode 13 = 1, 10, 11, 12 in turn */
	{
		unsigned int m13[14] = { 0 }, k;

		for (i = 0; i < 64; i++)
			m13[brcms_ac_probex_slot_mode(i, 8, AC_PROBEX_ALLI)]++;
		CHECK(m13[1] == 2 && m13[10] == 2 && m13[11] == 2 &&
		      m13[12] == 2 && m13[0] == 56 && m13[13] == 0 &&
		      m13[2] == 0 && m13[5] == 0 && m13[6] == 0,
		      "mode 13: %u %u %u %u, %u ordinary", m13[1], m13[10],
		      m13[11], m13[12], m13[0]);
		CHECK(brcms_ac_probex_slot_mode(0, 8, AC_PROBEX_ALLI) == 1 &&
		      brcms_ac_probex_slot_mode(8, 8, AC_PROBEX_ALLI) == 10 &&
		      brcms_ac_probex_slot_mode(16, 8, AC_PROBEX_ALLI) == 11 &&
		      brcms_ac_probex_slot_mode(24, 8, AC_PROBEX_ALLI) == 12 &&
		      brcms_ac_probex_slot_mode(32, 8, AC_PROBEX_ALLI) == 1,
		      "mode 13 order");
		for (k = 10; k <= 12; k++)
			CHECK(brcms_ac_probex_slot_mode(16, 8, k) == k &&
			      !brcms_ac_probex_slot_mode(17, 8, k), "mode %u", k);
		/* what each mode does, mode by mode (0 to 13) */
		for (k = 0; k <= 13; k++) {
			bool hi = k == 2 || k == 5 || k == 6 || k == 8 ||
				  (k >= 10 && k <= 12);
			bool cl = k == 5 || k == 6 || (k >= 10 && k <= 12);
			bool ip = k == 6 || k == 10 || k == 12;
			bool ir = k >= 10 && k <= 12;
			bool mx = k == 4 || k == 7 || k == 9 || k == 13;

			CHECK(brcms_ac_probex_high(k) == hi &&
			      brcms_ac_probex_clean_pre(k) == cl &&
			      brcms_ac_probex_inv_pre(k) == ip &&
			      brcms_ac_probex_inv_ret(k) == ir &&
			      brcms_ac_probex_mixed(k) == mx &&
			      !(ir && brcms_ac_probex_low(k)),
			      "mode %u: high, clean, inv before, inv at return, mixed", k);
		}
	}
	CHECK(AC_PROBEX_NMODE > AC_PROBEX_IREAD &&
	      AC_PROBEX_MAX == AC_PROBEX_ALLI && AC_PROBEX_NMODE == 13,
	      "counters cover modes 10 to 12");
}

/* J9 pass 12b: lines at the pattern as mode 12 reads them */
static void test_pat_lines(void)
{
	static u8 b[AC_PROBEX_ZONE];
	unsigned int l, k;
	u64 m;

	brcms_ac_probex_fill(b, 0x4321);
	CHECK(brcms_ac_probex_pat_lines(b, 0x4321) == ~0ull, "whole pattern");
	CHECK(brcms_ac_probex_pat_lines(b, 0x4322) == 0, "other cookie");
	for (k = 0; k < 200; k++) {
		l = (k * 37 + 5) % AC_PROBEX_NLINE;
		brcms_ac_probex_fill(b, 0x4321);
		/* one byte off in line l, at a place that moves */
		b[l * AC_PROBEX_LINE + (k % AC_PROBEX_LINE)] ^= 1 << (k % 8);
		m = brcms_ac_probex_pat_lines(b, 0x4321);
		if (m != ~(1ull << l)) {
			CHECK(0, "one byte off in line %u (k %u): %016llx", l, k,
			      (unsigned long long)m);
			return;
		}
	}
	CHECK(1, "one byte off, 200 places");
	/* agrees with the judge */
	brcms_ac_probex_fill(b, 0x7777);
	memset(b + 96, 0, 200);
	{
		struct brcms_ac_probex_res r;

		brcms_ac_probex_judge(b, 0x7777, &r);
		CHECK(brcms_ac_probex_pat_lines(b, 0x7777) == r.pat,
		      "lines at the pattern as the judge");
	}
}

/* J9 pass 12, part B: route of a frame, lines to clean, guard posts */
static void test_coh(void)
{
	unsigned int f, n, i, g;

	CHECK(brcms_ac_cohx_route(1500, false, false) == AC_COHX_UP, "data up");
	CHECK(brcms_ac_cohx_route(AC_COHX_COPYMAX, false, false) == AC_COHX_UP,
	      "at the bound: up");
	CHECK(brcms_ac_cohx_route(AC_COHX_COPYMAX - 1, false, false) ==
	      AC_COHX_SHORT, "short: copied");
	CHECK(brcms_ac_cohx_route(0, false, false) == AC_COHX_SHORT, "null: copied");
	CHECK(brcms_ac_cohx_route(1500, true, false) == AC_COHX_AMSDU &&
	      brcms_ac_cohx_route(10, true, true) == AC_COHX_AMSDU, "A-MSDU piece");
	CHECK(brcms_ac_cohx_route(1500, false, true) == AC_COHX_MONITOR &&
	      brcms_ac_cohx_route(10, false, true) == AC_COHX_MONITOR, "monitor");

	/* the first word: one line; the zone: 64 lines of 32 */
	n = brcms_ac_cohx_lines(0, 4, 2048, 32, &f);
	CHECK(n == 1 && f == 0, "first word: %u lines from %u", n, f);
	n = brcms_ac_cohx_lines(0, 2048, 2048, 32, &f);
	CHECK(n == 64 && f == 0, "zone: %u lines", n);
	n = brcms_ac_cohx_lines(30, 4, 2048, 32, &f);
	CHECK(n == 2 && f == 0, "word across two lines: %u", n);
	n = brcms_ac_cohx_lines(100, 3000, 2048, 32, &f);
	CHECK(n == 61 && f == 3, "clipped at the end: %u from %u", n, f);
	n = brcms_ac_cohx_lines(2048, 4, 2048, 32, &f);
	CHECK(n == 0, "past the end: %u", n);
	n = brcms_ac_cohx_lines(5, 0, 2048, 32, &f);
	CHECK(n == 0, "nothing: %u", n);
	/* a header part of 150 bytes at the start of a frame */
	n = brcms_ac_cohx_lines(0, 150, 1600, 32, &f);
	CHECK(n == 5, "header of 150 bytes: %u lines", n);
	for (i = 0; i < 2000; i++) {
		unsigned int off = rnd() % 2100, len = rnd() % 2100, a, e;

		n = brcms_ac_cohx_lines(off, len, 2048, 32, &f);
		if (!len || off >= 2048) {
			CHECK(n == 0, "random %u %u: %u", off, len, n);
			continue;
		}
		a = off / 32;
		e = ((off + len > 2048 ? 2048 : off + len) + 31) / 32;
		if (n != e - a || f != a)
			CHECK(0, "random %u %u: %u from %u, want %u from %u",
			      off, len, n, f, e - a, a);
	}
	CHECK(1, "random spans");

	/* guard: one post in every, none with 0 */
	for (g = 0, i = 1; i <= 640; i++)
		g += brcms_ac_cohx_guard(i, 64);
	CHECK(g == 10, "guard one in 64: %u of 640", g);
	for (g = 0, i = 1; i <= 640; i++)
		g += brcms_ac_cohx_guard(i, 0);
	CHECK(g == 0, "guard off: %u", g);
	CHECK(!brcms_ac_cohx_guard(1, 2) && brcms_ac_cohx_guard(2, 2), "guard 2");
}

/* The ring as the driver drives it: post, take, pass over, flush */
static void test_book(void)
{
	struct brcms_ac_probex_book b;
	struct brcms_ac_probex_slot n, o;
	unsigned int taken = 0, returned = 0, k, i, t, dummy[64];
	bool zero = false;

	brcms_ac_probex_book_reset(&b);
	for (k = 0; k < 70000; k++)
		if (!brcms_ac_probex_cookie(&b))
			zero = true;
	CHECK(!zero, "cookie never null");
	brcms_ac_probex_book_reset(&b);

	CHECK(!brcms_ac_probex_get(&b, 3, &o) && !o.page, "get on empty");
	memset(&n, 0, sizeof(n));
	n.page = &dummy[3];
	n.mode = 2;
	CHECK(!brcms_ac_probex_put(&b, 3, &n, &o), "put on empty");
	CHECK(b.held == 1 && brcms_ac_probex_held(&b, 3), "held 1");
	n.page = &dummy[4];
	CHECK(brcms_ac_probex_put(&b, 3, &n, &o) && o.page == &dummy[3],
	      "put on a held slot gives the old page back");
	CHECK(b.held == 1, "still 1 held: %u", b.held);
	CHECK(brcms_ac_probex_get(&b, 3, &o) && o.page == &dummy[4] &&
	      b.held == 0 && !brcms_ac_probex_held(&b, 3), "get");
	CHECK(!brcms_ac_probex_held(&b, 64) && !brcms_ac_probex_get(&b, 64, NULL),
	      "slot 64");

	/* random life: the driver releases what put and get give back */
	for (t = 0; t < 200000; t++) {
		i = rnd() % 64;
		switch (rnd() % 3) {
		case 0:		/* post (a page held there is passed over) */
			if (!brcms_ac_probex_slot_mode(i, 8, AC_PROBEX_ALL))
				break;
			n.page = &dummy[i];
			n.mode = brcms_ac_probex_slot_mode(i, 8, AC_PROBEX_ALL);
			n.cookie = brcms_ac_probex_cookie(&b);
			taken++;
			if (brcms_ac_probex_put(&b, i, &n, &o))
				returned++;
			break;
		case 1:		/* taken back by the drain */
			if (brcms_ac_probex_get(&b, i, &o))
				returned++;
			break;
		default:
			if (rnd() % 1000 == 0)	/* flush (core reset) */
				for (k = 0; k < 64; k++)
					if (brcms_ac_probex_get(&b, k, NULL))
						returned++;
		}
		if (taken - returned != b.held) {
			CHECK(0, "turn %u: taken %u returned %u held %u", t,
			      taken, returned, b.held);
			break;
		}
	}
	for (k = 0; k < 64; k++)
		if (brcms_ac_probex_get(&b, k, NULL))
			returned++;
	/* about 200000 / 3 turns of posting, on 8 slots of 64 */
	CHECK(taken == returned && b.held == 0 && taken > 6000,
	      "after the flush: taken %u returned %u held %u", taken,
	      returned, b.held);
}

static void test_cnt(void)
{
	struct brcms_ac_probex_cnt c;

	brcms_ac_probex_cnt_reset(&c);
	brcms_ac_probex_cnt_pa(&c, 0x88001000ull);
	brcms_ac_probex_cnt_pa(&c, 0x8fff0000ull);
	brcms_ac_probex_cnt_pa(&c, 0x8a000000ull);
	CHECK(c.pa_min == 0x88001000ull && c.pa_max == 0x8fff0000ull,
	      "min %llx max %llx", (unsigned long long)c.pa_min,
	      (unsigned long long)c.pa_max);
}

/* J9 pass 11, part A: segments, split, kind of body, mode of a frame */
static unsigned int icmp_body(u8 *b, bool v6, u8 type, u16 seq, unsigned int pl)
{
	static const u8 snap[6] = { 0xaa, 0xaa, 0x03, 0x00, 0x00, 0x00 };
	u8 *ip = b + 8, *ic;
	unsigned int k;

	memcpy(b, snap, 6);
	if (v6) {
		b[6] = 0x86;
		b[7] = 0xdd;
		memset(ip, 0, 40);
		ip[0] = 0x60;
		ip[6] = 58;
		ic = ip + 40;
	} else {
		b[6] = 0x08;
		b[7] = 0x00;
		memset(ip, 0, 20);
		ip[0] = 0x45;
		ip[9] = 1;
		ic = ip + 20;
	}
	ic[0] = type;
	ic[1] = 0;
	ic[4] = 0x12;
	ic[5] = 0x34;
	ic[6] = seq >> 8;
	ic[7] = seq;
	for (k = 0; k < pl; k++)
		ic[8 + k] = k;
	return (unsigned int)(ic + 8 + pl - b);
}

static void test_tx(void)
{
	u8 b[2048], p[64];
	unsigned int n, s, a, len, base, k;
	u16 seq;
	bool ok;

	/* segments: aligned lengths 129..132 cut, 128 and 133 not */
	CHECK(!brcms_ac_txprobex_seg_bad(0, 128) && brcms_ac_txprobex_seg_bad(0, 129) &&
	      brcms_ac_txprobex_seg_bad(0, 132) && !brcms_ac_txprobex_seg_bad(0, 133) &&
	      brcms_ac_txprobex_seg_bad(0, 1281) && !brcms_ac_txprobex_seg_bad(0, 1280),
	      "aligned segments");
	/* counted from the first 64-byte boundary: address 60, 4 bytes before it */
	CHECK(brcms_ac_txprobex_seg_bad(60, 4 + 129) &&
	      !brcms_ac_txprobex_seg_bad(60, 129) && !brcms_ac_txprobex_seg_bad(60, 100),
	      "unaligned segments");
	/* split: never a cut segment, body >= 64, shift < 16, from base */
	ok = true;
	for (a = 0; a < 64 && ok; a += 2)
		for (len = 100; len < 2400 && ok; len += 7) {
			base = 34;
			s = brcms_ac_txprobex_split(a, 132, base, len);
			if (!s) {
				/* only when the body is too short */
				ok = len - base < AC_TXPROBEX_MIN + AC_TXPROBEX_SHIFT;
				continue;
			}
			ok = s >= base && s < base + AC_TXPROBEX_SHIFT &&
			     len - s >= AC_TXPROBEX_MIN &&
			     !brcms_ac_txprobex_seg_bad(a, 132 + s) &&
			     !brcms_ac_txprobex_seg_bad(0, len - s);
			for (k = base; ok && k < s; k++)	/* the first fit */
				ok = brcms_ac_txprobex_seg_bad(a, 132 + k) ||
				     brcms_ac_txprobex_seg_bad(0, len - k);
		}
	CHECK(ok, "split at address %u, length %u", a, len);
	CHECK(brcms_ac_txprobex_split(0, 132, 34, 34 + 63) == 0 &&
	      brcms_ac_txprobex_split(0, 132, 34, 20) == 0, "body too short");
	/* body of 129 bytes from base: moved by one byte to 128 */
	CHECK(brcms_ac_txprobex_split(0, 0, 34, 34 + 129) == 35, "129 -> 128");

	/* kind of body */
	n = icmp_body(b, false, 0, 4242, 1400);
	CHECK(brcms_ac_txprobex_kind(b, n, &seq) == 1 && seq == 4242,
	      "ICMP echo reply: seq %u", seq);
	n = icmp_body(b, false, 8, 7, 56);
	CHECK(brcms_ac_txprobex_kind(b, n, &seq) == 1 && seq == 7, "echo request");
	n = icmp_body(b, false, 3, 7, 56);
	CHECK(brcms_ac_txprobex_kind(b, n, &seq) == 0, "ICMP unreachable");
	n = icmp_body(b, true, 129, 9, 56);
	CHECK(brcms_ac_txprobex_kind(b, n, &seq) == 1 && seq == 9, "ICMPv6 echo reply");
	n = icmp_body(b, true, 135, 9, 56);
	CHECK(brcms_ac_txprobex_kind(b, n, &seq) == 0, "neighbour solicitation");
	n = icmp_body(b, false, 0, 1, 56);
	b[8 + 6] = 0x00;
	b[8 + 7] = 0x10;			/* fragment offset 16 */
	CHECK(brcms_ac_txprobex_kind(b, n, &seq) == 0, "later fragment");
	b[8 + 7] = 0x00;
	b[8 + 9] = 6;				/* TCP */
	CHECK(brcms_ac_txprobex_kind(b, n, &seq) == 0, "TCP");
	b[6] = 0x88;
	b[7] = 0x8e;
	CHECK(brcms_ac_txprobex_kind(b, n, &seq) == 2, "EAPOL");
	b[0] = 0x00;
	CHECK(brcms_ac_txprobex_kind(b, n, &seq) == 0, "no LLC/SNAP (A-MSDU, cipher)");
	CHECK(brcms_ac_txprobex_kind(b, 20, &seq) == 0, "short");

	/* mode of a frame */
	CHECK(brcms_ac_txprobex_mode(AC_PROBEX_ALL, 0) == 1 &&
	      brcms_ac_txprobex_mode(AC_PROBEX_ALL, 4) == 2 &&
	      brcms_ac_txprobex_mode(AC_PROBEX_ALL, 65535) == 1 &&
	      brcms_ac_txprobex_mode(AC_PROBEX_HIGH, 5) == 2, "frame modes");

	/* pattern of n bytes: the same words as the full one, nothing beyond */
	memset(p, 0x5a, sizeof(p));
	brcms_ac_probex_fill_n(p, 0x77, 32);
	brcms_ac_probex_fill(b, 0x77);
	CHECK(!memcmp(p, b, 32) && p[32] == 0x5a && p[63] == 0x5a, "fill_n");
}

int main(void)
{
	test_crc_shim();
	test_pattern();
	test_right();
	test_wrong();
	test_clean_other_fcs();
	test_slots();
	test_pat_lines();
	test_book();
	test_cnt();
	test_tx();
	test_coh();
	printf("%d checks, %d failed\n", checks, fails);
	return fails != 0;
}
