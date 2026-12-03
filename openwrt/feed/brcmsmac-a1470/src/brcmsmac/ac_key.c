// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: CCMP-128 delegated to the d11 core rev 42 with the
 * microcode 840.1.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 24: key table (§1, §3.1), install
 *    (§3.2), init (§3.3), transmit header (§3.4), receive status (§3.6),
 *    removal (§3.7: the careful order of B by default, not Apple's), keys
 *    refused (§3.8), assertions B1 to B13 (§6);
 *  - revisions "lot 24" of clean-room specs 11 (address table, RxStatus1), 15 (bytes
 *    0x64 and 0x65, length at 0x0A) and 19 (broadcast after the DTIM);
 *  - project decisions: CCMP-128 only, slots 4 to 53, a parameter
 *    that refuses every key, keys put back after every init, never a key
 *    byte in the log, radio safety unchanged.
 *
 * Share of the work (clean-room spec 24 §2): mac80211 writes the CCMP header and keeps
 * the packet numbers (IEEE80211_KEY_FLAG_GENERATE_IV, no MIC space), checks
 * the replays and strips header and MIC on receive (RX_FLAG_DECRYPTED
 * alone); the core does the AES and the MIC.
 *
 * Log lines tagged "J6b-24-Bn" refer to assertion Bn of clean-room spec 24.
 */

#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/string.h>
#include <net/mac80211.h>

#include "ac.h"
#include "ac_keyx.h"

static_assert(AC_KEYX_NSLOT == AC_KEY_NSLOT &&
	      AC_KEYX_FIRST_PAIR == AC_KEY_FIRST_PAIR);

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static bool ac_hwcrypt = true;
module_param(ac_hwcrypt, bool, 0444);
MODULE_PARM_DESC(ac_hwcrypt,
		 "AC cores: CCMP-128 by the d11 core (clean-room spec 24); 0 = every key refused, mac80211 encrypts (as nohwcrypt of b43)");

static bool ac_key_apple_order;
module_param(ac_key_apple_order, bool, 0644);
MODULE_PARM_DESC(ac_key_apple_order,
		 "AC cores, test of question 1 of clean-room spec 24 §8 only: wipe a removed key at once, frames already posted or not (order of Apple's driver, risk W10); 0 = careful order of §3.7 B");

/* Shared memory and address table (clean-room spec 24 §1) */
#define AC_M_SECRXKEYS_PTR	0x056	/* word address of the key block */
#define AC_M_SECKINDXALGO_BLK	0x5e0	/* one word per slot */
#define AC_SECKINDXALGO_N	68	/* slots 0 to 67 */
#define AC_SKL_INDEX_SHIFT	4	/* bits 9:4 */
#define AC_AMT_KEY_ATTR		0x8004	/* entry s - 4 of a pairwise key */
#define AC_AMT_VALID		0x8000
#define AC_AMT_KEY_CHECK	57	/* entries 0 to 56 (B2) */
#define AC_MHF1_DEFKEYVALID	0x4000	/* host flags word 1 bit 14 */

/* Bound of the wait for the frames of a slot being removed (§3.7 B c) */
#define AC_KEY_WAIT_MS		1000

bool brcms_ac_hwcrypt(void)
{
	return ac_hwcrypt;
}

static u16 ac_key_base(struct brcms_ac *ac, int s)
{
	return 2 * ac->key_ptr + AC_KEY_LEN * s;
}

static bool ac_key_hw_ok(struct brcms_ac *ac)
{
	return ac->hw_up && ac->clk && ac->key_ptr;
}

/* Words of the key of slot s: byte 2i low, byte 2i + 1 high (§1) */
static void ac_key_write_words(struct brcms_ac *ac, int s, const u8 *key)
{
	u16 base = ac_key_base(ac, s);
	int i;

	for (i = 0; i < AC_KEY_LEN / 2; i++)
		brcms_ac_write_shm(ac, base + 2 * i,
				   key ? key[2 * i] | key[2 * i + 1] << 8 : 0);
}

/* True if the 8 words of slot s read as the key (or as zero) */
static bool ac_key_words_are(struct brcms_ac *ac, int s, const u8 *key)
{
	u16 base = ac_key_base(ac, s), v;
	bool same = true;
	int i;

	for (i = 0; i < AC_KEY_LEN / 2; i++) {
		v = brcms_ac_read_shm(ac, base + 2 * i);
		same &= v == (key ? key[2 * i] | key[2 * i + 1] << 8 : 0);
	}
	return same;
}

/*
 * §3.2 step 1: entry s - 4 invalidated. A valid entry keeps its attributes
 * without bit 15 (it reads back 0x0004), any other gets attributes 0.
 */
static void ac_key_amt_invalidate(struct brcms_ac *ac, int s)
{
	static const u8 zero[ETH_ALEN];
	u32 w0, w1;
	u16 attr;

	brcms_ac_amt_read(ac, s - AC_KEY_FIRST_PAIR, &w0, &w1);
	attr = w1 >> 16;
	brcms_ac_amt_write(ac, s - AC_KEY_FIRST_PAIR, zero,
			   (attr & AC_AMT_VALID) ? attr & ~AC_AMT_VALID : 0);
}

/* §3.2 step 6: bit 14 of host flags word 1 only for WEP: 0 with CCMP */
static void ac_key_defkeys(struct brcms_ac *ac)
{
	if (!(ac->host_flags[0] & AC_MHF1_DEFKEYVALID))
		return;
	ac->host_flags[0] &= ~AC_MHF1_DEFKEYVALID;
	brcms_ac_write_shm(ac, AC_M_HOST_FLAGS1, ac->host_flags[0]);
}

/* §3.2, steps 1 to 4 and 6, for the key kept in slot s; no MAC suspend */
static void ac_key_hw_install(struct brcms_ac *ac, int s)
{
	const struct brcms_ac_key *k = &ac->keys[s];
	u32 w0, w1;

	if (s >= AC_KEY_FIRST_PAIR)
		ac_key_amt_invalidate(ac, s);				/* 1 */
	brcms_ac_write_shm(ac, AC_M_SECKINDXALGO_BLK + 2 * s,		/* 2 */
			   s << AC_SKL_INDEX_SHIFT | AC_KEY_ALGO_CCMP);
	ac_key_write_words(ac, s, k->key);				/* 3 */
	if (s >= AC_KEY_FIRST_PAIR) {					/* 4 */
		brcms_ac_amt_read(ac, s - AC_KEY_FIRST_PAIR, &w0, &w1);
		brcms_ac_amt_write(ac, s - AC_KEY_FIRST_PAIR, k->addr,
				   AC_AMT_KEY_ATTR | (w1 >> 16));
		/* J9 pass 4, clean-room spec 37 §3.5 step 6: word of §1.2 of the entry */
		brcms_ac_bf_key_amt(ac, s - AC_KEY_FIRST_PAIR, k->addr);
	} else {
		ac_key_defkeys(ac);					/* 6 */
	}
}

/* Index word without algorithm and 16 zero bytes (§3.7 A step 3, B d) */
static void ac_key_hw_wipe(struct brcms_ac *ac, int s)
{
	brcms_ac_write_shm(ac, AC_M_SECKINDXALGO_BLK + 2 * s,
			   s << AC_SKL_INDEX_SHIFT);
	ac_key_write_words(ac, s, NULL);
	if (s < AC_KEY_FIRST_PAIR)
		ac_key_defkeys(ac);
}

/* Read-back of slot s: B3, B4 (installed), B10 (removed), B11 (init) */
static void ac_key_log_slot(struct brcms_ac *ac, int s, const char *tag,
			    const char *when, int hw_key_idx)
{
	const struct brcms_ac_key *k = &ac->keys[s];
	bool on = k->conf && !k->closing;
	u16 idx = brcms_ac_read_shm(ac, AC_M_SECKINDXALGO_BLK + 2 * s);
	u16 want = s << AC_SKL_INDEX_SHIFT | (on ? AC_KEY_ALGO_CCMP : 0);
	bool words = ac_key_words_are(ac, s, on ? k->key : NULL);
	u32 w0, w1;
	u8 a[ETH_ALEN];

	if (s < AC_KEY_FIRST_PAIR) {
		ac_info(ac, "%s: %s: slot %d (group key): SHM %03x = %04x (expected %04x), key words %s; host flags 1 %04x (bit 14 %u); hw_key_idx %d\n",
			tag, when, s, AC_M_SECKINDXALGO_BLK + 2 * s, idx, want,
			words ? (on ? "= the key" : "all zero") :
				(on ? "DIFFER FROM THE KEY" : "NOT ZERO"),
			brcms_ac_read_shm(ac, AC_M_HOST_FLAGS1),
			!!(brcms_ac_read_shm(ac, AC_M_HOST_FLAGS1) &
			   AC_MHF1_DEFKEYVALID), hw_key_idx);
		return;
	}
	brcms_ac_amt_read(ac, s - AC_KEY_FIRST_PAIR, &w0, &w1);
	a[0] = w0;
	a[1] = w0 >> 8;
	a[2] = w0 >> 16;
	a[3] = w0 >> 24;
	a[4] = w1;
	a[5] = w1 >> 8;
	ac_info(ac, "%s: %s: slot %d (pairwise, peer %pM): SHM %03x = %04x (expected %04x), key words %s; address entry %d: %pM attributes %04x (%s); hw_key_idx %d\n",
		tag, when, s, k->addr, AC_M_SECKINDXALGO_BLK + 2 * s, idx, want,
		words ? (on ? "= the key" : "all zero") :
			(on ? "DIFFER FROM THE KEY" : "NOT ZERO"),
		s - AC_KEY_FIRST_PAIR, a, w1 >> 16,
		on ? ((ether_addr_equal(a, k->addr) && (w1 >> 16) == AC_AMT_KEY_ATTR) ?
		      "ok" : "DIFFERS") :
		     ((is_zero_ether_addr(a) && !(w1 & 0x80000000)) ? "ok" : "DIFFERS"),
		hw_key_idx);
}

/* ---------------------------------------------------------------------- */
/* Init of the table (§3.3), MAC suspended, mutex held                     */
/* ---------------------------------------------------------------------- */

void brcms_ac_key_init(struct brcms_ac *ac)
{
	static const u8 zero[ETH_ALEN];
	unsigned int nz = 0, na = 0, n = 0;
	u32 w0, w1, m0, m1, b0, b1;
	u16 ptr;
	int s, i;

	spin_lock_bh(&ac->txlock);
	ac->key_ready = false;
	memset(ac->key_inflight, 0, sizeof(ac->key_inflight));
	spin_unlock_bh(&ac->txlock);

	ptr = brcms_ac_read_shm(ac, AC_M_SECRXKEYS_PTR);		/* 1 */
	ac->key_ptr_prev = ac->key_ptr;
	ac->key_ptr = ptr;
	if (!ptr || ptr >= 0x8000 - AC_KEY_NSLOT * AC_KEY_LEN / 2) {
		ac->key_ptr = 0;
		ac_err(ac, "J6b-24-B1: SHM 0x056 = %04x: no key block, hardware crypto off until the next init (keys refused)\n",
		       ptr);
		return;
	}
	ac_info(ac, "J6b-24-B1: SHM 0x056 = %04x, key block at byte %04x; init before: %04x (%s); hardware crypto %s\n",
		ptr, 2 * ptr, ac->key_ptr_prev,
		!ac->key_ptr_prev ? "first init" :
		ac->key_ptr_prev == ptr ? "same" : "DIFFERS",
		ac_hwcrypt ? "on" : "OFF (ac_hwcrypt=0)");

	for (s = 0; s < AC_KEY_NSLOT; s++)				/* 2 */
		ac_key_write_words(ac, s, NULL);
	for (i = 0; i < AC_SECKINDXALGO_N; i++)				/* 3 */
		brcms_ac_write_shm(ac, AC_M_SECKINDXALGO_BLK + 2 * i, 0);
	for (i = 0; i < AC_KEY_NSLOT - AC_KEY_FIRST_PAIR; i++)		/* 4 */
		brcms_ac_amt_write(ac, i, zero, 0);
	ac_key_defkeys(ac);						/* 5 */

	/* B2: the table without keys */
	for (i = 0; i < AC_SECKINDXALGO_N; i++)
		nz += !!brcms_ac_read_shm(ac, AC_M_SECKINDXALGO_BLK + 2 * i);
	for (i = 0; i < AC_AMT_KEY_CHECK; i++) {
		brcms_ac_amt_read(ac, i, &w0, &w1);
		na += w0 || w1;
	}
	brcms_ac_amt_read(ac, 63, &m0, &m1);
	brcms_ac_amt_read(ac, 62, &b0, &b1);
	ac_info(ac, "J6b-24-B2: after the init: index words 0x5e0-0x666 %s (%u not zero), address entries 0-56 %s (%u not null), host flags 1 %04x (bit 14 %u); entry 62 %08x %08x, entry 63 %08x %08x\n",
		nz ? "NOT ALL ZERO" : "all zero", nz, na ? "NOT ALL NULL" : "all null",
		na, brcms_ac_read_shm(ac, AC_M_HOST_FLAGS1),
		!!(brcms_ac_read_shm(ac, AC_M_HOST_FLAGS1) & AC_MHF1_DEFKEYVALID),
		b0, b1, m0, m1);

	for (s = 0; s < AC_KEY_NSLOT; s++) {				/* 6 */
		if (!ac->keys[s].conf || ac->keys[s].closing)
			continue;
		ac_key_hw_install(ac, s);
		ac_key_log_slot(ac, s, "J6b-24-B11", "put back after the init",
				ac->keys[s].conf->hw_key_idx);
		n++;
	}
	if (n)
		ac_info(ac, "J6b-24-B11: %u keys put back after the init\n", n);

	spin_lock_bh(&ac->txlock);
	ac->key_ready = true;
	spin_unlock_bh(&ac->txlock);
}

/* ---------------------------------------------------------------------- */
/* set_key of mac80211, mutex held                                         */
/* ---------------------------------------------------------------------- */

static int ac_key_find(struct brcms_ac *ac, struct ieee80211_key_conf *key)
{
	int s;

	for (s = 0; s < AC_KEY_NSLOT; s++)
		if (ac->keys[s].conf == key)
			return s;
	return -1;
}

/* Slot of a pairwise key: the peer's own, else the first free one (§3.1) */
static int ac_key_pair_slot(struct brcms_ac *ac, const u8 *addr)
{
	int s;

	for (s = AC_KEY_FIRST_PAIR; s < AC_KEY_NSLOT; s++)
		if (ac->keys[s].conf && ether_addr_equal(ac->keys[s].addr, addr))
			return s;
	for (s = AC_KEY_FIRST_PAIR; s < AC_KEY_NSLOT; s++)
		if (!ac->keys[s].conf && !ac->keys[s].closing)
			return s;
	return -1;
}

/*
 * J9 pass 28: the packet numbers mac80211 holds for a pairwise key, by TID
 * (zero for a new key), from which ac_rxf.c starts its replay check.
 */
static void ac_key_rx_seed(struct brcms_ac_key *k,
			   struct ieee80211_key_conf *key)
{
	struct ieee80211_key_seq seq;
	int t;

	for (t = 0; t < 8; t++) {
		if (!(key->flags & IEEE80211_KEY_FLAG_PAIRWISE)) {
			k->pn_seed[t] = 0;
			continue;
		}
		ieee80211_get_key_rx_seq(key, t, &seq);
		k->pn_seed[t] = brcms_ac_rxfx_pn_seq(seq.ccmp.pn);
	}
}

static int ac_key_refuse(struct brcms_ac *ac, struct ieee80211_key_conf *key,
			 const char *why, int err)
{
	ac->ks.refused++;
	ac_info(ac, "J6b-24-B7: key %d (cipher %08x, %s) refused: %s; mac80211 encrypts it\n",
		key->keyidx, key->cipher,
		(key->flags & IEEE80211_KEY_FLAG_PAIRWISE) ? "pairwise" : "group",
		why);
	return err;
}

int brcms_ac_key_set(struct brcms_ac *ac, struct ieee80211_vif *vif,
		     struct ieee80211_sta *sta, struct ieee80211_key_conf *key)
{
	bool pairwise = key->flags & IEEE80211_KEY_FLAG_PAIRWISE;
	struct brcms_ac_key *k;
	int s;

	if (!ac_hwcrypt)
		return ac_key_refuse(ac, key, "ac_hwcrypt=0", -EOPNOTSUPP);
	if (key->cipher != WLAN_CIPHER_SUITE_CCMP || key->keylen != AC_KEY_LEN)
		return ac_key_refuse(ac, key, "not CCMP-128", -EOPNOTSUPP);
	if (vif->type != NL80211_IFTYPE_AP && vif->type != NL80211_IFTYPE_STATION)
		return ac_key_refuse(ac, key, "interface type", -EOPNOTSUPP);
	if (!ac_key_hw_ok(ac))
		return ac_key_refuse(ac, key, "radio stopped or no key block",
				     -EOPNOTSUPP);
	if (pairwise) {
		if (!sta)
			return ac_key_refuse(ac, key, "pairwise without a peer",
					     -EOPNOTSUPP);
		s = ac_key_pair_slot(ac, sta->addr);
		if (s < 0)
			return ac_key_refuse(ac, key, "table full (50 peers)",
					     -ENOSPC);
	} else {
		if (key->keyidx > 3)
			return ac_key_refuse(ac, key, "key ID above 3",
					     -EOPNOTSUPP);
		s = key->keyidx;
		if (ac->keys[s].closing)
			return ac_key_refuse(ac, key, "slot being removed",
					     -EBUSY);
	}

	k = &ac->keys[s];
	/*
	 * J9 pass 28: the peer, its station, the generation and the packet
	 * numbers of mac80211 for the key, all before conf (ac_rxf.c reads
	 * conf, then these). A slot taken back by the same peer (new key) keeps
	 * the same peer.
	 */
	if (pairwise)
		ether_addr_copy(k->addr, sta->addr);
	else
		eth_zero_addr(k->addr);
	k->keyidx = key->keyidx;	/* J9 pass 29: read at reception */
	ac_key_rx_seed(k, key);
	WRITE_ONCE(k->sta, pairwise ? sta : NULL);
	WRITE_ONCE(k->gen, k->gen + 1);
	smp_wmb();
	spin_lock_bh(&ac->txlock);
	k->conf = key;
	k->closing = false;
	spin_unlock_bh(&ac->txlock);
	/* J9 pass 31: usable by the receive path (ac_rxf.c), after conf */
	WRITE_ONCE(k->rxconf, pairwise ? key : NULL);
	memcpy(k->key, key->key, AC_KEY_LEN);

	key->hw_key_idx = s;
	key->flags |= IEEE80211_KEY_FLAG_GENERATE_IV |
		      IEEE80211_KEY_FLAG_SW_MGMT_TX;
	ac_key_hw_install(ac, s);
	ac->ks.set++;
	ac_key_log_slot(ac, s, pairwise ? "J6b-24-B4" : "J6b-24-B3",
			"installed", key->hw_key_idx);
	return 0;
}

static void ac_key_forget(struct brcms_ac *ac, int s)
{
	struct brcms_ac_key *k = &ac->keys[s];

	/*
	 * J9 pass 31: no longer usable by the receive path; mac80211 waits for
	 * its readers (synchronize_net) before it frees the key
	 */
	WRITE_ONCE(k->rxconf, NULL);
	spin_lock_bh(&ac->txlock);
	k->conf = NULL;
	k->closing = false;
	spin_unlock_bh(&ac->txlock);
	/* J9 pass 28: the station and the packet numbers go with the key */
	WRITE_ONCE(k->sta, NULL);
	smp_wmb();	/* J9 pass 31: rxconf cleared before the generation moves */
	WRITE_ONCE(k->gen, k->gen + 1);
	memzero_explicit(k->key, sizeof(k->key));
	eth_zero_addr(k->addr);
}

/*
 * Removal (§3.7 B): (a) no more frame posted with the slot, (b) address
 * entry invalidated, which stops the decryption on receive, (c) wait for
 * the status of every frame already posted with the slot, bounded, (d) only
 * then the index word without algorithm and the 16 zero bytes. With
 * ac_key_apple_order: §3.7 A, everything at once. Returns -ETIMEDOUT when
 * (c) did not end: the caller then flushes the rings by a warm restart,
 * whose init wipes the table (the slot is already forgotten here).
 */
int brcms_ac_key_del(struct brcms_ac *ac, struct ieee80211_key_conf *key)
{
	int s = ac_key_find(ac, key), t;
	unsigned int left = 0;
	ktime_t t0;
	u8 addr[ETH_ALEN];

	if (s < 0)
		return 0;		/* refused, or replaced by a newer key */
	ac->ks.removed++;
	if (!ac_key_hw_ok(ac)) {
		ac_key_forget(ac, s);
		return 0;
	}
	ether_addr_copy(addr, ac->keys[s].addr);

	if (ac_key_apple_order) {
		if (s >= AC_KEY_FIRST_PAIR)
			ac_key_amt_invalidate(ac, s);
		ac_key_hw_wipe(ac, s);
		spin_lock_bh(&ac->txlock);
		left = ac->key_inflight[s];
		spin_unlock_bh(&ac->txlock);
		ac_key_forget(ac, s);
		ac_warn(ac, "J6b-24-B13: slot %d (%pM) wiped at once (ac_key_apple_order=1), %u frames of the slot still posted\n",
			s, addr, left);
		ac_key_log_slot(ac, s, "J6b-24-B10", "removed", -1);
		return 0;
	}

	spin_lock_bh(&ac->txlock);					/* a */
	ac->keys[s].closing = true;
	spin_unlock_bh(&ac->txlock);
	if (s >= AC_KEY_FIRST_PAIR)					/* b */
		ac_key_amt_invalidate(ac, s);
	t0 = ktime_get();						/* c */
	for (t = 0; t <= AC_KEY_WAIT_MS; t += 5) {
		spin_lock_bh(&ac->txlock);
		left = ac->key_inflight[s];
		spin_unlock_bh(&ac->txlock);
		if (!left || !ac->hw_up)
			break;
		msleep(5);
	}
	if (left) {
		ac->ks.timeouts++;
		ac_key_forget(ac, s);
		ac_err(ac, "J6b-24-B13: slot %d (%pM): %u frames still posted after %d ms: rings flushed by a warm restart before the slot is used again\n",
		       s, addr, left, AC_KEY_WAIT_MS);
		return -ETIMEDOUT;
	}
	ac_key_hw_wipe(ac, s);						/* d */
	ac_key_forget(ac, s);
	ac_info(ac, "J6b-24-B13: slot %d (%pM): frames of the slot done after %lld ms, key wiped\n",
		s, addr, ktime_ms_delta(ktime_get(), t0));
	ac_key_log_slot(ac, s, "J6b-24-B10", "removed", -1);
	return 0;
}

/* Stop of the radio: mac80211 removed its keys before; nothing kept */
void brcms_ac_key_forget_all(struct brcms_ac *ac)
{
	unsigned int n = 0;
	int s;

	for (s = 0; s < AC_KEY_NSLOT; s++) {
		if (ac->keys[s].conf)
			n++;
		ac_key_forget(ac, s);
	}
	if (n)
		ac_warn(ac, "J6b-24: %u keys still known at the stop: forgotten\n",
			n);
}

/* ---------------------------------------------------------------------- */
/* Transmission (§3.4)                                                     */
/* ---------------------------------------------------------------------- */

/* Slot of the key mac80211 attached to the frame, -1 when none */
int brcms_ac_key_tx_slot(struct brcms_ac *ac, struct ieee80211_tx_info *info)
{
	struct ieee80211_key_conf *key = info->control.hw_key;

	if (!key)
		return -1;
	return key->hw_key_idx < AC_KEY_NSLOT ? key->hw_key_idx : AC_KEY_NSLOT;
}

/*
 * txlock held, just before the frame is posted: the slot holds this very
 * key, the table is set up and the key is not being removed; else the
 * frame is refused (never an algorithm 5 on a slot that is not the key's).
 */
bool brcms_ac_key_tx_post(struct brcms_ac *ac, struct ieee80211_tx_info *info,
			  int s)
{
	if (s < 0 || s >= AC_KEY_NSLOT || !ac->key_ready ||
	    ac->keys[s].conf != info->control.hw_key || ac->keys[s].closing) {
		ac->ks.tx_refused++;
		return false;
	}
	ac->key_inflight[s]++;
	ac->ks.tx_hw++;
	return true;
}

/* txlock held: a frame leaves the ring (status, aggregate, flush) */
void brcms_ac_key_tx_taken(struct brcms_ac *ac, const u8 *txh)
{
	u8 s = txh[AC_TXH_KEY_SLOT];

	if (txh[AC_TXH_KEY_ALGO] != AC_KEY_ALGO_CCMP << 4 || s >= AC_KEY_NSLOT)
		return;
	if (ac->key_inflight[s])
		ac->key_inflight[s]--;
}

/* ---------------------------------------------------------------------- */
/* Reception (§3.6)                                                        */
/* ---------------------------------------------------------------------- */

/*
 * Bit 3 set: the slot of bits 10:5 (the slot number, clean-room spec 24 §8 question 2,
 * seen on the box) must hold a key this driver installed since the last
 * init, for the transmitter of the frame when it is a pairwise slot, and
 * (J9 pass 29, I2) be the slot of the key the host expects for the frame
 * (clean-room spec 24 §3.6 step 1, §3.1; ac_keyx.c). Otherwise the bit is not trusted
 * (with ac_hwcrypt=0 the core gave it for an empty table): the frame is
 * left to mac80211 as if bit 3 were 0.
 */
static enum brcms_ac_keyx_why ac_key_rx_judge(struct brcms_ac *ac, u16 rs1,
					      const struct ieee80211_hdr *wh,
					      int ccmp3)
{
	struct brcms_ac_keyx_slot ks = { false, 0, NULL };
	unsigned int s = AC_RXS_SECKINDX(rs1);
	const struct brcms_ac_key *k;

	if (ac_hwcrypt && READ_ONCE(ac->key_ready) && s < AC_KEY_NSLOT) {
		k = &ac->keys[s];
		ks.filled = READ_ONCE(k->conf) && !READ_ONCE(k->closing);
		smp_rmb();		/* keyidx and addr written before conf */
		ks.keyidx = READ_ONCE(k->keyidx);
		ks.peer = k->addr;
	}
	return brcms_ac_keyx_judge(s, &ks, wh->addr1, wh->addr2, ccmp3);
}

/*
 * Bit 3 alone: decrypted by the core, RX_FLAG_DECRYPTED only (header and
 * MIC still in the frame, replay checked by mac80211). Bits 3 and 4: MIC
 * wrong, dropped. Bit 3 at 0, or bit 3 for a slot the driver did not fill:
 * left as is, mac80211 decrypts if it has the key.
 */
void brcms_ac_key_rx(struct brcms_ac *ac, u16 rs1, struct sk_buff *skb,
		     struct ieee80211_rx_status *rx, bool *drop)
{
	struct ieee80211_hdr *wh = (void *)skb->data;
	enum brcms_ac_keyx_why why;
	unsigned int hl;
	bool data, ext = false;
	int ccmp3 = -1;
	u8 kid = 0, b;

	*drop = false;
	ac->rxf.slot = -1;		/* J9 pass 28: set below when decrypted */
	if (skb->len < 24 || !ieee80211_has_protected(wh->frame_control))
		return;
	data = ieee80211_is_data(wh->frame_control);
	hl = ieee80211_hdrlen(wh->frame_control);
	/* J9 pass 29: the whole CCMP header in the frame, read wherever it is */
	if (skb->len >= hl + IEEE80211_CCMP_HDR_LEN &&
	    !skb_copy_bits(skb, hl + 3, &b, 1)) {
		ccmp3 = b;
		ext = b & 0x20;
		kid = b >> 6;
	}
	why = rs1 & AC_RXS_DECATMPT ? ac_key_rx_judge(ac, rs1, wh, ccmp3) :
				      AC_KEYX_OK;
	/*
	 * J9 pass 29 (I2): a slot of ours, but not the one of the key the host
	 * expects for this frame. Left to mac80211 as an unknown slot (not
	 * marked decrypted, not counted as a MIC error of ours, not dropped),
	 * counted apart: a behaviour of the microcode to look into.
	 */
	if (why >= AC_KEYX_MM_FIRST) {
		ac->ks.rx_mismatch[why - AC_KEYX_MM_FIRST]++;
		if (ac->ks.rx_mismatch_logged < 4) {
			ac->ks.rx_mismatch_logged++;
			ac_warn(ac, "J9-P29: protected %s from %pM to %pM: RxStatus1 %04x (bit 3 1, bit 4 %u, slot %u), CCMP byte 3 %s%02x (key ID %u, extended IV %u), key ID of the slot %u: %s; left to mac80211, not marked decrypted\n",
				data ? "data" : "frame", wh->addr2, wh->addr1,
				rs1, !!(rs1 & AC_RXS_DECERR),
				AC_RXS_SECKINDX(rs1), ccmp3 < 0 ? "absent " : "",
				ccmp3 < 0 ? 0 : ccmp3, kid, ext,
				AC_RXS_SECKINDX(rs1) < AC_KEY_NSLOT ?
				READ_ONCE(ac->keys[AC_RXS_SECKINDX(rs1)].keyidx) : 0,
				brcms_ac_keyx_name(why));
		}
		return;
	}
	/*
	 * Not counted as a MIC error of ours: the slot does not hold a key of
	 * this transmitter (a third party, 21/11/2026), so the failure is not
	 * one of a key we installed. Counted apart, with bit 4 (pass 2b).
	 */
	if (why == AC_KEYX_UNKNOWN) {
		ac->ks.rx_unknown++;
		if (rs1 & AC_RXS_DECERR)
			ac->ks.rx_unknown_fail++;
		if (ac->ks.rx_unknown_logged < 4) {
			ac->ks.rx_unknown_logged++;
			ac_warn(ac, "J6b-24-B7: protected %s from %pM to %pM: RxStatus1 %04x (bit 3 1, bit 4 %u, bits 10:5 = %u), key ID %u, for a slot the driver did not fill for this transmitter (%s): left to mac80211, not marked decrypted, not counted as a MIC error\n",
				data ? "data" : "frame", wh->addr2, wh->addr1, rs1,
				!!(rs1 & AC_RXS_DECERR), AC_RXS_SECKINDX(rs1), kid,
				ac_hwcrypt ? "no such key" : "ac_hwcrypt=0");
		}
		return;
	}
	if (rs1 & AC_RXS_DECATMPT) {
		if (rs1 & AC_RXS_DECERR) {
			ac->ks.rx_err++;
			*drop = true;
			if (ac->ks.rx_err_logged < 8) {
				ac->ks.rx_err_logged++;
				ac_warn(ac, "J6b-24-B6: MIC error on a key of ours: %s from %pM to %pM, RxStatus1 %04x (slot %u, %s), key ID %u, length %u: dropped (clean-room spec 24 §3.6 step 5)\n",
					data ? "data" : "frame", wh->addr2,
					wh->addr1, rs1, AC_RXS_SECKINDX(rs1),
					AC_RXS_SECKINDX(rs1) < AC_KEY_FIRST_PAIR ?
					"group slot, any transmitter" : "pairwise slot of this transmitter",
					kid, skb->len);
			}
		} else {
			ac->ks.rx_hw++;
			rx->flag |= RX_FLAG_DECRYPTED;
			ac->rxf.slot = AC_RXS_SECKINDX(rs1);
		}
		if (data && ac->ks.rx_logged < 4) {
			ac->ks.rx_logged++;
			ac_info(ac, "J6b-24-B6: protected data from %pM: RxStatus1 %04x (bit 3 %u, bit 4 %u, bits 10:5 = %u), extended IV %u, key ID %u, length %u (header %u + CCMP 8 + body + MIC 8)%s\n",
				wh->addr2, rs1, !!(rs1 & AC_RXS_DECATMPT),
				!!(rs1 & AC_RXS_DECERR), AC_RXS_SECKINDX(rs1),
				ext, kid, skb->len, hl,
				*drop ? ": DROPPED" : "");
		}
		return;
	}
	ac->ks.rx_sw++;
	if (data && ac->ks.rx_sw_logged < 2) {
		ac->ks.rx_sw_logged++;
		ac_info(ac, "J6b-24-B7: protected data from %pM with bit 3 at 0 (RxStatus1 %04x, extended IV %u, key ID %u, length %u): left to mac80211\n",
			wh->addr2, rs1, ext, kid, skb->len);
	}
}

void brcms_ac_key_stats(struct brcms_ac *ac)
{
	unsigned int n = 0;
	int s;

	for (s = 0; s < AC_KEY_NSLOT; s++)
		n += ac->keys[s].conf != NULL;
	const u32 *mm = ac->ks.rx_mismatch;

	ac_info(ac, "J6b-24: keys in the core %u; set %u, refused %u, removed %u (wait timeouts %u); TX with a key %u, refused %u; RX decrypted by the core %u, MIC errors on a key of ours %u, left to mac80211 %u (of which bit 3 for a slot not filled for the transmitter %u, with bit 4 %u; rx_mismatch %u: unicast on a group slot %u, group on a pairwise slot %u, key ID %u, extended IV %u)\n",
		n, ac->ks.set, ac->ks.refused, ac->ks.removed, ac->ks.timeouts,
		ac->ks.tx_hw, ac->ks.tx_refused, ac->ks.rx_hw, ac->ks.rx_err,
		ac->ks.rx_sw + ac->ks.rx_unknown + mm[0] + mm[1] + mm[2] + mm[3],
		ac->ks.rx_unknown, ac->ks.rx_unknown_fail,
		mm[0] + mm[1] + mm[2] + mm[3], mm[0], mm[1], mm[2], mm[3]);
}
