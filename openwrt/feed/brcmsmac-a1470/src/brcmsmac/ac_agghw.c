// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path (clean-room spec 41): what the aggregator
 * of the core sees when it composes an aggregate. Read only, never on by
 * default (ac_agg_hw, writable at any time).
 *
 * The aggregator composes at the preparation that follows the previous
 * status, with the frames already in the buffer memory of the queue (clean-room spec
 * 41 §0, §3.1). The microcode waits only while the queue has fewer frames
 * than 0x66 and its bit is set in 0x55E (§3.2). Read here:
 *  1. at each aggregate status of a data FIFO (txlock, interrupt thread):
 *     0x548 bits 3:0, the queue the microcode selected last, and 0x522 (its
 *     frames, bits 9:0; bit 10 empty) counted when it is the queue of the
 *     status; the descriptors still in the ring behind the aggregate; the
 *     bit of the queue in 0x55E; 0x820, end code (bits 15:13) and subframes
 *     (bits 6:0) of the last composition, which may already be the next
 *     aggregate (compared with the count of the status);
 *  2. at one post in 64 of an aggregatable frame: the same, the ring after
 *     the post: the gap between posted and loaded;
 *  3. at each statistics period (ac_stats_s, mutex): the differences of the
 *     three histograms of the microcode (§4: end codes, sizes, burst
 *     lengths), of the count of aggregates sent (0x054), and 0x173C;
 *  4. once, at the period that follows the activation: N, and the queue
 *     registers 0x54A, 0x54C, 0x520, 0x54E, 0x550 as read back at the core
 *     init after each queue was set (clean-room spec 15 §3.1, where the host selects
 *     the queue anyway), and as they read now for the queue selected.
 * The host never writes 0x548 nor a register of the aggregator here (clean-room spec
 * 41 §1.2: the microcode uses 0x548 all the time).
 */

#include <linux/kernel.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "ac.h"
#include "ac_txpushx.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)

/* Registers of clean-room spec 41 §1.1, §1.2; queue registers of clean-room spec 15 §3.1 */
#define AH_P520			0x520
#define AH_QFRAMES		0x522
#define AH_QBYTES		0x524
#define AH_QSTATE		0x52c
#define AH_QSEL			0x548
#define AH_QMAX			0x54a
#define AH_QMIN			0x54c
#define AH_P54E			0x54e
#define AH_P550			0x550
#define AH_QDMA			0x55e
#define AH_RESULT		0x820
#define AH_READY		0x838

/* Shared memory of clean-room spec 41 §1.3, §4 (bytes) */
#define AH_M_AGGS		0x054
#define AH_M_CUR		0x173c
#define AH_M_SIZE(n)		(0x173e + 2 * (n))	/* n = 1 to 64 */
#define AH_M_CODE(c)		(0x17c0 + 2 * (c))
#define AH_M_BURST(k)		(0x17d0 + 2 * (k))

static bool ac_agg_hw;
module_param(ac_agg_hw, bool, 0644);
MODULE_PARM_DESC(ac_agg_hw,
		 "AC cores: read what the aggregator of the core sees (0x522, 0x55E, 0x820 at each aggregate status and at one post in 64; histograms of the microcode at each statistics period), J9-P19 lines (default 0)");

bool brcms_ac_agghw_on(void)
{
	return READ_ONCE(ac_agg_hw);
}

static u16 ah_r16(struct brcms_ac *ac, u16 off)
{
	return bcma_read16(ac->core, off);
}

/*
 * Core init (clean-room spec 15 §3.1 step 5), right after the host selected and set
 * queue rank i of its order: the registers read back, MAC not running yet.
 */
void brcms_ac_agghw_init_q(struct brcms_ac *ac, unsigned int i)
{
	u16 *v;

	if (i >= ARRAY_SIZE(ac->ah.init_q))
		return;
	v = ac->ah.init_q[i];
	v[0] = ah_r16(ac, AH_QSEL);
	v[1] = ah_r16(ac, AH_QMAX);
	v[2] = ah_r16(ac, AH_QMIN);
	v[3] = ah_r16(ac, AH_P520);
	v[4] = ah_r16(ac, AH_P54E);
	v[5] = ah_r16(ac, AH_P550);
	if (i == ARRAY_SIZE(ac->ah.init_q) - 1)
		ac->ah.init_ok = true;
}

static void ah_reset(struct brcms_ac *ac)
{
	memset(&ac->ah.c, 0, sizeof(ac->ah.c));
	ac->ah.c.t0 = ktime_get_ns();
}

/* Start of the radio: the next period takes a new snapshot */
void brcms_ac_agghw_start(struct brcms_ac *ac)
{
	ac->ah.base = false;
	ac->ah.post_k = 0;
	ah_reset(ac);
}

/* txlock held; used: descriptors in use in the ring of fifo after the post */
void brcms_ac_agghw_post(struct brcms_ac *ac, int fifo, unsigned int used)
{
	struct brcms_ac_agghw_cnt *c = &ac->ah.c;
	u16 sel, q;

	if (fifo >= 4 || (++ac->ah.post_k & 63))
		return;
	sel = ah_r16(ac, AH_QSEL);
	q = ah_r16(ac, AH_QFRAMES);
	c->post_n++;
	if (ah_r16(ac, AH_QDMA) & BIT(fifo))
		c->post_dma++;
	c->post_ring[brcms_ac_txpx_bin_hwq(used)]++;
	c->post_ring_sum += used;
	if ((sel & 0xf) != fifo) {
		c->post_other++;
		return;
	}
	c->post_q[brcms_ac_txpx_bin_hwq(q & 0x3ff)]++;
	c->post_q_sum += q & 0x3ff;
}

/*
 * txlock held, after the frames of the aggregate were taken from the ring:
 * got, their count; used, the descriptors still in the ring behind them;
 * cause, our cause of the close (ac_agg_stat), or -1.
 */
void brcms_ac_agghw_status(struct brcms_ac *ac, int fifo, unsigned int got,
			   unsigned int used, int cause)
{
	struct brcms_ac_agghw_cnt *c = &ac->ah.c;
	u16 sel, q, dma, res;
	unsigned int code, sub;

	if (fifo >= 4)
		return;
	sel = ah_r16(ac, AH_QSEL);
	q = ah_r16(ac, AH_QFRAMES);
	dma = ah_r16(ac, AH_QDMA);
	res = ah_r16(ac, AH_RESULT);
	code = res >> 13;
	sub = res & 0x7f;
	c->st_n++;
	c->code_n[code]++;
	c->code_sub[code] += sub;
	if (sub == got)
		c->code_eq++;
	if (cause >= 0 && cause < (int)ARRAY_SIZE(c->code_by_cause))
		c->code_by_cause[cause][code]++;
	if (dma & BIT(fifo))
		c->st_dma++;
	c->st_ring[brcms_ac_txpx_bin_hwq(used)]++;
	c->st_ring_sum += used;
	if ((sel & 0xf) != fifo) {
		c->st_other++;
		return;
	}
	if (q & BIT(10))
		c->st_empty++;
	c->st_q[brcms_ac_txpx_bin_hwq(q & 0x3ff)]++;
	c->st_q_sum += q & 0x3ff;
}

/* tenths */
static u32 ah_avg10(u64 sum, u32 n)
{
	return n ? (u32)div_u64(sum * 10, n) : 0;
}

static void ah_snap(struct brcms_ac *ac, u16 *code, u16 *size, u16 *burst,
		    u16 *aggs)
{
	unsigned int k;

	for (k = 0; k < 8; k++) {
		code[k] = brcms_ac_read_shm(ac, AH_M_CODE(k));
		burst[k] = brcms_ac_read_shm(ac, AH_M_BURST(k));
	}
	for (k = 0; k < 64; k++)
		size[k] = brcms_ac_read_shm(ac, AH_M_SIZE(k + 1));
	*aggs = brcms_ac_read_shm(ac, AH_M_AGGS);
}

#define AH_TEXT		4096

static int ah_fmt_init(struct brcms_ac *ac, char *s, size_t sz)
{
	static const u8 order[7] = { 7, 0, 1, 2, 3, 4, 5 };
	const struct brcms_ac_agghw *ah = &ac->ah;
	unsigned int i;
	int n;

	n = scnprintf(s, sz,
		      "J9-P19-I: N %u buffers; now, no queue selected by the host: 0x548 %04x 0x522 %04x 0x524 %04x 0x55e %04x 0x52c %04x 0x838 %04x 0x820 %04x; 0x54a %04x 0x54c %04x 0x520 %04x 0x54e %04x 0x550 %04x\n",
		      ac->txfifo_n, ah_r16(ac, AH_QSEL), ah_r16(ac, AH_QFRAMES),
		      ah_r16(ac, AH_QBYTES), ah_r16(ac, AH_QDMA),
		      ah_r16(ac, AH_QSTATE), ah_r16(ac, AH_READY),
		      ah_r16(ac, AH_RESULT), ah_r16(ac, AH_QMAX),
		      ah_r16(ac, AH_QMIN), ah_r16(ac, AH_P520),
		      ah_r16(ac, AH_P54E), ah_r16(ac, AH_P550));
	if (!ah->init_ok)
		return n;
	n += scnprintf(s + n, sz - n,
		       "J9-P19-I: read back at the core init after each queue was set (queue: 0x548 0x54a 0x54c 0x520 0x54e 0x550):");
	for (i = 0; i < 7; i++)
		n += scnprintf(s + n, sz - n, " %u: %04x %04x %04x %04x %04x %04x;",
			       order[i], ah->init_q[i][0], ah->init_q[i][1],
			       ah->init_q[i][2], ah->init_q[i][3],
			       ah->init_q[i][4], ah->init_q[i][5]);
	n += scnprintf(s + n, sz - n, "\n");
	return n;
}

static int ah_fmt_counts(struct brcms_ac *ac, char *s, size_t sz)
{
	const struct brcms_ac_agghw_cnt *c = &ac->ah.c;
	u32 own = c->st_n - c->st_other, pown = c->post_n - c->post_other;
	u32 aq = ah_avg10(c->st_q_sum, own), ar = ah_avg10(c->st_ring_sum, c->st_n);
	u32 pq = ah_avg10(c->post_q_sum, pown);
	u32 pr = ah_avg10(c->post_ring_sum, c->post_n);
	u32 cs[8];
	unsigned int k, j;
	int n;

	for (k = 0; k < 8; k++)
		cs[k] = ah_avg10(c->code_sub[k], c->code_n[k]);
	n = scnprintf(s, sz,
		      "J9-P19-S: %llu ms: aggregate statuses %u (queue of the status selected %u, another %u): 0x522 frames 0/1-8/9-16/17-32/33-47/48+ %u/%u/%u/%u/%u/%u, %u.%u average, empty bit %u; ring behind the aggregate 0/1-8/9-16/17-32/33-47/48+ %u/%u/%u/%u/%u/%u, %u.%u average; bit of the queue in 0x55E set %u; 0x820 by end code 0..7 (count, subframes each): %u %u.%u, %u %u.%u, %u %u.%u, %u %u.%u, %u %u.%u, %u %u.%u, %u %u.%u, %u %u.%u; 0x820 subframes equal to the status count %u\n",
		      div_u64(ktime_get_ns() - c->t0, 1000000), c->st_n, own,
		      c->st_other, c->st_q[0], c->st_q[1], c->st_q[2], c->st_q[3],
		      c->st_q[4], c->st_q[5], aq / 10, aq % 10, c->st_empty,
		      c->st_ring[0], c->st_ring[1], c->st_ring[2], c->st_ring[3],
		      c->st_ring[4], c->st_ring[5], ar / 10, ar % 10, c->st_dma,
		      c->code_n[0], cs[0] / 10, cs[0] % 10,
		      c->code_n[1], cs[1] / 10, cs[1] % 10,
		      c->code_n[2], cs[2] / 10, cs[2] % 10,
		      c->code_n[3], cs[3] / 10, cs[3] % 10,
		      c->code_n[4], cs[4] / 10, cs[4] % 10,
		      c->code_n[5], cs[5] / 10, cs[5] % 10,
		      c->code_n[6], cs[6] / 10, cs[6] % 10,
		      c->code_n[7], cs[7] / 10, cs[7] % 10, c->code_eq);
	/* with ac_agg_stat: our causes (J9-P16-C) against the end code */
	if (brcms_ac_agg_stat()) {
		n += scnprintf(s + n, sz - n,
			       "J9-P19-X: our cause (limit/dry/epoch/window/duration/late/other) by 0x820 end code 0..7:");
		for (j = 0; j < 7; j++) {
			n += scnprintf(s + n, sz - n, " %s", brcms_ac_txpx_close_name[j]);
			for (k = 0; k < 8; k++)
				n += scnprintf(s + n, sz - n, "%c%u", k ? '/' : ' ',
					       c->code_by_cause[j][k]);
			n += scnprintf(s + n, sz - n, ";");
		}
		n += scnprintf(s + n, sz - n, "\n");
	}
	n += scnprintf(s + n, sz - n,
		       "J9-P19-P: posts sampled (1 in 64 aggregatable) %u (queue of the post selected %u, another %u): 0x522 frames 0/1-8/9-16/17-32/33-47/48+ %u/%u/%u/%u/%u/%u, %u.%u average; ring after the post %u/%u/%u/%u/%u/%u, %u.%u average; bit of the queue in 0x55E set %u\n",
		       c->post_n, pown, c->post_other, c->post_q[0], c->post_q[1],
		       c->post_q[2], c->post_q[3], c->post_q[4], c->post_q[5],
		       pq / 10, pq % 10, c->post_ring[0], c->post_ring[1],
		       c->post_ring[2], c->post_ring[3], c->post_ring[4],
		       c->post_ring[5], pr / 10, pr % 10, c->post_dma);
	return n;
}

static int ah_fmt_hist(struct brcms_ac *ac, char *s, size_t sz,
		       const u16 *code, const u16 *size, const u16 *burst,
		       u16 aggs)
{
	struct brcms_ac_agghw *ah = &ac->ah;
	u32 dc[8], db[8], bins[9] = { }, tot = 0, most = 0, mean;
	u64 sum = 0;
	unsigned int k, at = 0;
	u16 d;

	for (k = 0; k < 8; k++) {
		dc[k] = (u16)(code[k] - ah->h_code[k]);
		db[k] = (u16)(burst[k] - ah->h_burst[k]);
	}
	for (k = 0; k < 64; k++) {
		d = size[k] - ah->h_size[k];
		bins[brcms_ac_txpx_bin_size(k + 1)] += d;
		tot += d;
		sum += (u64)d * (k + 1);
		if (d > most) {
			most = d;
			at = k + 1;
		}
	}
	mean = ah_avg10(sum, tot);
	return scnprintf(s, sz,
			 "J9-P19-H: %llu ms (16-bit counters of the microcode: one turn at most between two periods): aggregates sent (0x054) %u; sizes 1/2-4/5-8/9-16/17-32/33-47/48/49-63/64 %u/%u/%u/%u/%u/%u/%u/%u/%u, %u in all, %u.%u subframes on average, most often %u (%u times); end codes 0..7 %u/%u/%u/%u/%u/%u/%u/%u; burst lengths 1..8 %u/%u/%u/%u/%u/%u/%u/%u; 0x173c %u\n",
			 div_u64(ktime_get_ns() - ah->h_t, 1000000),
			 (u16)(aggs - ah->h_054), bins[0], bins[1], bins[2],
			 bins[3], bins[4], bins[5], bins[6], bins[7], bins[8],
			 tot, mean / 10, mean % 10, at, most, dc[0], dc[1],
			 dc[2], dc[3], dc[4], dc[5], dc[6], dc[7], db[0], db[1],
			 db[2], db[3], db[4], db[5], db[6], db[7],
			 brcms_ac_read_shm(ac, AH_M_CUR));
}

/* Statistics period, mutex held, core running */
void brcms_ac_agghw_log(struct brcms_ac *ac)
{
	struct brcms_ac_agghw *ah = &ac->ah;
	u16 code[8], size[64], burst[8], aggs;
	char *s, *p, *l;
	int n = 0;

	if (!brcms_ac_agghw_on()) {
		ah->base = false;
		return;
	}
	if (!ac->hw_up)
		return;
	s = kmalloc(AH_TEXT, GFP_KERNEL);
	if (!s)
		return;
	ah_snap(ac, code, size, burst, &aggs);
	if (!ah->base)
		n += ah_fmt_init(ac, s, AH_TEXT);
	else {
		n += ah_fmt_counts(ac, s + n, AH_TEXT - n);
		n += ah_fmt_hist(ac, s + n, AH_TEXT - n, code, size, burst, aggs);
	}
	memcpy(ah->h_code, code, sizeof(code));
	memcpy(ah->h_size, size, sizeof(size));
	memcpy(ah->h_burst, burst, sizeof(burst));
	ah->h_054 = aggs;
	ah->h_t = ktime_get_ns();
	ah->base = true;
	ah_reset(ac);
	p = s;
	while ((l = strsep(&p, "\n")))
		if (*l)
			ac_info(ac, "%s\n", l);
	kfree(s);
}
