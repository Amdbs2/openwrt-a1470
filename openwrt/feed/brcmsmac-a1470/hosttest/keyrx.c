// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the trust in bit 3 of RxStatus1 and of the TID guard (J9
 * pass 29, security review I2 and I1; clean-room spec 24
 * §3.1 and §3.6 step 1), not built into the package:
 * ../src/brcmsmac/ac_keyx.c. Build and run on the PC, from the package
 * directory:
 *
 *   cc -O2 -Wall -Wextra -Werror -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_keyx.c hosttest/keyrx.c \
 *      -o /tmp/keyrx
 *   /tmp/keyrx
 *
 * 1. Every case of: address 1 unicast or group (broadcast, IPv4 and IPv6
 *    multicast) x slot named by the core 0 to 63 x what the driver holds
 *    there x every fourth byte of the CCMP header (key ID 0 to 3, extended
 *    IV present or not) or a frame too short for it x address 2 equal to
 *    the peer of the slot, to another peer, or to no peer. The answer is
 *    checked against a model written the other way round: the host first
 *    chooses the key it expects by itself (the key of the peer found by
 *    address 2, or the group key of the frame's key ID, §3.6 step 1), and
 *    bit 3 is trusted only if the core named the slot of that key.
 * 2. Explicit cases, each with its cause.
 * 3. The TID of a QoS control (256 values) and of a BAR control (65536).
 * Exit status 0 when every check passes.
 */
#include "ac_keyx.h"

static int fails, checks;

#define CHECK(c, ...) do {					\
	checks++;						\
	if (!(c)) {						\
		fails++;					\
		if (fails < 40) {				\
			printf("FAIL %s:%d: ", __FILE__, __LINE__); \
			printf(__VA_ARGS__);			\
			printf("\n");				\
		}						\
	}							\
} while (0)

/* The key table of the model: 64 slots, beyond the 54 of the driver */
struct mslot {
	bool filled;
	u8 keyidx;
	u8 peer[6];
};

static struct mslot tab[64];

static const u8 bssid[6] = { 0x02, 0x11, 0x22, 0x33, 0x44, 0x55 };
static const u8 peer_a[6] = { 0x02, 0xaa, 0, 0, 0, 1 };
static const u8 peer_b[6] = { 0x02, 0xbb, 0, 0, 0, 2 };
static const u8 peer_c[6] = { 0x02, 0xcc, 0, 0, 0, 3 };
static const u8 peer_d[6] = { 0x02, 0xdd, 0, 0, 0, 4 };	/* no key */
static const u8 bcast[6] = { 0xff, 0xff, 0xff, 0xff, 0xff, 0xff };
static const u8 mc4[6] = { 0x01, 0x00, 0x5e, 0x00, 0x00, 0xfb };
static const u8 mc6[6] = { 0x33, 0x33, 0x00, 0x00, 0x00, 0x01 };

static void setup(void)
{
	memset(tab, 0, sizeof(tab));
	/* group keys of hostapd: IDs 1 and 2 at their slots; 0 and 3 empty */
	tab[1].filled = true;
	tab[1].keyidx = 1;
	tab[2].filled = true;
	tab[2].keyidx = 2;
	/* pairwise keys: A at 4 (ID 0), B at 5 (ID 1, extended key ID), C at 53 */
	tab[4].filled = true;
	memcpy(tab[4].peer, peer_a, 6);
	tab[5].filled = true;
	tab[5].keyidx = 1;
	memcpy(tab[5].peer, peer_b, 6);
	tab[53].filled = true;
	memcpy(tab[53].peer, peer_c, 6);
	/* slot 6 empty; slots 54 to 63 filled in the model, out of the driver */
	for (int s = 54; s < 64; s++) {
		tab[s].filled = true;
		memcpy(tab[s].peer, peer_a, 6);
	}
}

/* What the driver would hand the judge for slot s (ac_key_rx_judge) */
static struct brcms_ac_keyx_slot drv(unsigned int s)
{
	struct brcms_ac_keyx_slot k = { false, 0, NULL };

	if (s < AC_KEYX_NSLOT) {
		k.filled = tab[s].filled;
		k.keyidx = tab[s].keyidx;
		k.peer = tab[s].peer;
	}
	return k;
}

static bool same(const u8 *a, const u8 *b)
{
	return !memcmp(a, b, 6);
}

/*
 * The model. The slot the host expects (-1: none): for a unicast frame, the
 * pairwise slot of the peer of address 2; for a group frame, the slot of
 * the key ID of the frame. Then the key there must have the frame's key ID,
 * and the frame its extended IV.
 */
static int expected_slot(const u8 *a1, const u8 *a2, int ccmp3)
{
	int s;

	if (ccmp3 < 0 || !(ccmp3 & 0x20))
		return -1;
	if (!(a1[0] & 1)) {
		for (s = AC_KEYX_FIRST_PAIR; s < AC_KEYX_NSLOT; s++)
			if (tab[s].filled && same(tab[s].peer, a2))
				return tab[s].keyidx == ((ccmp3 >> 6) & 3) ? s : -1;
		return -1;
	}
	s = (ccmp3 >> 6) & 3;
	return tab[s].filled && tab[s].keyidx == s ? s : -1;
}

/* The slot is no key of this driver for this transmitter */
static bool unknown_slot(unsigned int s, const u8 *a2)
{
	if (s >= AC_KEYX_NSLOT || !tab[s].filled)
		return true;
	return s >= AC_KEYX_FIRST_PAIR && !same(tab[s].peer, a2);
}

static void table(void)
{
	const u8 *a1s[] = { bssid, peer_b, bcast, mc4, mc6 };
	const u8 *a2s[] = { peer_a, peer_b, peer_c, peer_d, bssid };
	unsigned int i, j, s, n_ok = 0, n_unk = 0, n_mm[AC_KEYX_MM_N] = { 0 };
	int c;

	for (i = 0; i < 5; i++)
		for (j = 0; j < 5; j++)
			for (s = 0; s < 64; s++)
				for (c = -1; c < 256; c++) {
					struct brcms_ac_keyx_slot k = drv(s);
					enum brcms_ac_keyx_why w;
					int e = expected_slot(a1s[i], a2s[j], c);

					w = brcms_ac_keyx_judge(s, &k, a1s[i], a2s[j], c);
					CHECK((w == AC_KEYX_OK) == (e >= 0 && (int)s == e),
					      "a1 %u a2 %u slot %u ccmp3 %d: %s, expected slot %d",
					      i, j, s, c, brcms_ac_keyx_name(w), e);
					CHECK((w == AC_KEYX_UNKNOWN) == unknown_slot(s, a2s[j]),
					      "a1 %u a2 %u slot %u ccmp3 %d: %s (unknown?)",
					      i, j, s, c, brcms_ac_keyx_name(w));
					if (w == AC_KEYX_OK)
						n_ok++;
					else if (w == AC_KEYX_UNKNOWN)
						n_unk++;
					else
						n_mm[w - AC_KEYX_MM_FIRST]++;
				}
	printf("table: %u cases trusted, %u unknown slot, mismatch %u/%u/%u/%u\n",
	       n_ok, n_unk, n_mm[0], n_mm[1], n_mm[2], n_mm[3]);
	/* every cause is reached */
	CHECK(n_ok && n_unk && n_mm[0] && n_mm[1] && n_mm[2] && n_mm[3],
	      "a cause never reached");
}

static void one(unsigned int s, const u8 *a1, const u8 *a2, int c,
		enum brcms_ac_keyx_why want, const char *what)
{
	struct brcms_ac_keyx_slot k = drv(s);
	enum brcms_ac_keyx_why w = brcms_ac_keyx_judge(s, &k, a1, a2, c);

	CHECK(w == want, "%s: %s, want %s", what, brcms_ac_keyx_name(w),
	      brcms_ac_keyx_name(want));
}

#define CC(kid, ext)	((int)((kid) << 6 | ((ext) ? 0x20 : 0)))

static void cases(void)
{
	struct brcms_ac_keyx_slot k;

	/* the frames of a normal association */
	one(4, bssid, peer_a, CC(0, 1), AC_KEYX_OK, "unicast from A, its slot");
	one(5, bssid, peer_b, CC(1, 1), AC_KEYX_OK, "unicast from B, key ID 1");
	one(53, bssid, peer_c, CC(0, 1), AC_KEYX_OK, "unicast from C, slot 53");
	one(1, bcast, peer_a, CC(1, 1), AC_KEYX_OK, "broadcast, group key 1");
	one(2, mc4, peer_c, CC(2, 1), AC_KEYX_OK, "multicast, group key 2");
	one(1, mc6, peer_d, CC(1, 1), AC_KEYX_OK,
	    "group frame of a peer without pairwise key: group key alone");
	/* I2: a unicast frame decrypted with a group slot */
	one(1, bssid, peer_d, CC(1, 1), AC_KEYX_MM_UCGRP,
	    "unicast from D (no pairwise key) on group slot 1");
	one(1, bssid, peer_a, CC(1, 1), AC_KEYX_MM_UCGRP,
	    "unicast from A on group slot 1");
	one(2, bssid, peer_a, CC(0, 1), AC_KEYX_MM_UCGRP,
	    "unicast from A on group slot 2, key ID 0");
	/* a group frame on a pairwise slot of its transmitter */
	one(4, bcast, peer_a, CC(0, 1), AC_KEYX_MM_GRPPAIR,
	    "broadcast from A on its pairwise slot");
	/* key ID */
	one(4, bssid, peer_a, CC(1, 1), AC_KEYX_MM_KEYID,
	    "unicast from A, key ID 1 on a key of ID 0");
	one(5, bssid, peer_b, CC(0, 1), AC_KEYX_MM_KEYID,
	    "unicast from B, key ID 0 on a key of ID 1");
	one(1, bcast, peer_a, CC(2, 1), AC_KEYX_MM_KEYID,
	    "broadcast, key ID 2 on slot 1");
	/* a group slot whose key is not of its ID (never set so by set_key) */
	k = drv(1);
	k.keyidx = 2;
	CHECK(brcms_ac_keyx_judge(1, &k, bcast, peer_a, CC(1, 1)) ==
	      AC_KEYX_MM_KEYID, "group slot 1 holding a key of ID 2");
	CHECK(brcms_ac_keyx_judge(1, &k, bcast, peer_a, CC(2, 1)) ==
	      AC_KEYX_MM_KEYID, "group slot 1 holding a key of ID 2, frame ID 2");
	/* extended IV */
	one(4, bssid, peer_a, CC(0, 0), AC_KEYX_MM_EXTIV,
	    "unicast from A without extended IV");
	one(1, bcast, peer_a, CC(1, 0), AC_KEYX_MM_EXTIV,
	    "broadcast without extended IV");
	one(4, bssid, peer_a, -1, AC_KEYX_MM_EXTIV, "too short, unicast");
	one(1, bcast, peer_a, -1, AC_KEYX_MM_EXTIV, "too short, group");
	/* the unknown slots, as before the pass */
	one(4, bssid, peer_b, CC(0, 1), AC_KEYX_UNKNOWN,
	    "unicast from B on the slot of A");
	one(4, bcast, peer_b, CC(0, 1), AC_KEYX_UNKNOWN,
	    "broadcast from B on the slot of A");
	one(0, bcast, peer_a, CC(0, 1), AC_KEYX_UNKNOWN, "empty group slot 0");
	one(6, bssid, peer_a, CC(0, 1), AC_KEYX_UNKNOWN, "empty pairwise slot");
	one(54, bssid, peer_a, CC(0, 1), AC_KEYX_UNKNOWN, "slot 54");
	one(63, bssid, peer_a, CC(0, 1), AC_KEYX_UNKNOWN, "slot 63");
	k = drv(4);
	k.filled = false;		/* ac_hwcrypt=0, closing, not ready */
	CHECK(brcms_ac_keyx_judge(4, &k, bssid, peer_a, CC(0, 1)) ==
	      AC_KEYX_UNKNOWN, "slot not usable");
	k = drv(4);
	k.peer = NULL;
	CHECK(brcms_ac_keyx_judge(4, &k, bssid, peer_a, CC(0, 1)) ==
	      AC_KEYX_UNKNOWN, "pairwise slot without peer");
	/* bits other than key ID and extended IV do not matter */
	for (int b = 0; b < 32; b++)
		one(4, bssid, peer_a, CC(0, 1) | b, AC_KEYX_OK, "other bits");
	/* every cause has a name */
	for (int w = AC_KEYX_OK; w <= AC_KEYX_MM_EXTIV; w++)
		CHECK(strcmp(brcms_ac_keyx_name(w), "?"), "name of %d", w);
	CHECK(AC_KEYX_MM_EXTIV - AC_KEYX_MM_FIRST + 1 == AC_KEYX_MM_N,
	      "number of causes");
}

static void tids(void)
{
	unsigned int v;
	int t;

	for (v = 0; v < 256; v++) {
		t = brcms_ac_keyx_tid(v);
		CHECK(t < 8, "QoS %02x gives TID %d", v, t);
		CHECK(t == ((v & 15) < 8 ? (int)(v & 15) : -1),
		      "QoS %02x gives TID %d", v, t);
	}
	for (v = 0; v < 65536; v++) {
		t = brcms_ac_keyx_bar_tid(v);
		CHECK(t < 8, "BAR control %04x gives TID %d", v, t);
		CHECK(t == ((v >> 12) < 8 ? (int)(v >> 12) : -1),
		      "BAR control %04x gives TID %d", v, t);
	}
	/* TID 8 to 15 refused, A-MSDU, EOSP and ack policy bits ignored */
	for (v = 8; v < 16; v++) {
		CHECK(brcms_ac_keyx_tid(v) == -1, "TID %u", v);
		CHECK(brcms_ac_keyx_tid(v | 0xf0) == -1, "TID %u with bits", v);
		CHECK(brcms_ac_keyx_bar_tid(v << 12) == -1, "BAR TID %u", v);
	}
	CHECK(brcms_ac_keyx_tid(0x80 | 5) == 5, "A-MSDU bit");
	CHECK(brcms_ac_keyx_bar_tid(0x0004 | 3 << 12) == 3, "BAR, compressed");
}

int main(void)
{
	setup();
	table();
	cases();
	tids();
	printf("keyrx: %d checks, %d failures\n", checks, fails);
	return fails ? 1 : 0;
}
