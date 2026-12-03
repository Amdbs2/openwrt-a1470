// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: bounded test frames and reads of the power loop for
 * the essays of clean-room spec 32 §6: F1 (power byte with the loop
 * cut), Z1 and Z4 (index under beacons only), Z2 and Z3 (frames lowered
 * under the threshold of the detector, loop open).
 *
 * Specification of the a1470 project (clean room):
 * clean-room spec 32 §6, with clean-room spec 16b §2.1 (the
 * power byte is an unsigned attenuation in half dB, 0 to 31).
 *
 * Closed by default: nothing here exists unless the module is loaded with
 * ac_pwr_test=1. Then a file a1470/pwrtest in the debugfs of the radio
 * takes one command at a time:
 *
 *   read N [MS]       N reads (1 to 400) of 0x640 and 0x642 of each chain,
 *                     one every MS ms (20 to 200, 100 by default); nothing
 *                     is sent. With the loop open, the rounded mean of the
 *                     published indices becomes the reference of Z2.
 *   send N ATT [MS]   N frames (1 to 400), one every MS ms (10 to 200, 10
 *                     by default), each read back after its status as
 *                     above. Each frame: a broadcast null data frame of
 *                     the access point, 24 bytes, 6 Mb/s OFDM, 20 MHz, on
 *                     the one chain of the policy, no acknowledgement,
 *                     power byte ATT half dB (0 to 31), never below the
 *                     attenuation the driver gives that rate (it can only
 *                     lower the frame: clean-room spec 16b §2.1).
 *   stop              ends the command in progress.
 *
 * Question 3 of clean-room spec 31 §7: the
 * file also works on the 40 MHz channels of centres 38 and 46 and on the
 * 80 MHz channel of centre 42 (5 GHz radio). "send N ATT MS W" with W = 20
 * (6 Mb/s OFDM, the default), 40 or 80: VHT MCS 0, one stream, at that
 * width (never above that of the channel), power byte never below the
 * attenuation of that code in that class; the estimate of 0x642 read after
 * each frame is then the one of a frame of known class. Each read also
 * notes the class of the last host frame and how long before it left
 * (beacons and acks of the microcode, 20 MHz, are not seen there): the
 * line of a "read" splits the estimates by that class.
 *
 * Clean-room spec 34 §7 V3: "v3 WORD BYTE
 * [N [MS]]", loop cut only (module loaded without ac_txpwr_loop), on a 40 or
 * 80 MHz channel of the 5 GHz radio, table 0x21 written for the channel
 * (ac_tssi_idle=2): N frames (30 by default, 60 at most) of each class of
 * the channel (20, 40, 80 MHz) with the table as written, then the same
 * with word WORD (1, 2, 5, 6 or 10) carrying BYTE (-8 to +8) for chain 0,
 * then the word put back (also when the command stops, and at any tune).
 * Line J8-34-V3: mean estimate of 0x642 by class, before and after. The
 * table corrects the estimate only; at the fixed index the gain and the
 * power byte (never below the driver's) do not change.
 *
 * Bounds fixed in the code: 400 frames per command, 4000 per load and per
 * radio, one frame at a time waiting for its status (8 at most without
 * one: the command stops), access point up, 20 MHz channel among 1 to 13
 * and 36 to 48, emission allowed by the safety read-backs, no chain change
 * waiting. With the loop open, a send needs a read on the same channel
 * since the same opening (Z1), and stops at once when the index of a chain
 * of the frames goes more than 2 under that reference (the gain rises:
 * the case clean-room spec 32 §3.6 fears); the guard of ac_txpwr.c (index floor) stays
 * in service. The gain is never touched here.
 *
 * Log: J8-32-T (one line per command, and lines of 20 reads:
 * "index/estimate of 0x640/estimate of 0x642", "x" for an estimate whose
 * bit says not valid, "-" for a word 0000). No value of Apple's tables is
 * logged.
 */

#include <linux/debugfs.h>
#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/slab.h>
#include <linux/uaccess.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static bool ac_pwr_test;
module_param(ac_pwr_test, bool, 0444);
MODULE_PARM_DESC(ac_pwr_test,
		 "AC cores, J8 pass 3c (clean-room spec 32 §6 F1, Z1 to Z4): debugfs file a1470/pwrtest for bounded test frames (6 Mb/s, one chain, power byte asked, never louder than the driver) and reads of 0x640/0x642; 0 = absent. Load time only");

#define AC_PT_MAXN	400	/* frames or reads per command */
#define AC_PT_TOTAL	4000	/* test frames per load and per radio */
#define AC_PT_NOUT	8	/* frames without a status */
#define AC_PT_R500	12	/* 6 Mb/s OFDM */
#define AC_PT_DROP	2	/* Z2: stop under the reference by more */
#define AC_PT_HEAD	192	/* headroom for the prefix and the header */

#define P640(c)		(0x640 + AC_PHY_CHAIN(c))
#define P642(c)		(0x642 + AC_PHY_CHAIN(c))

struct ac_pt_smp {
	u16 v640[AC_NCHAIN], v642[AC_NCHAIN];
	bool late;		/* read before the status of its frame */
	u8 hbw;			/* pass 4: class of the last host frame */
	u16 hms;		/* ms since it left (65535 at most) */
};

struct brcms_ac_pt {
	struct brcms_ac *ac;
	struct delayed_work work;
	spinlock_t lock;		/* out[], nout, statuses */
	struct sk_buff *out[AC_PT_NOUT];
	unsigned int nout;
	u32 st, st_sent, st_lost;	/* statuses of the test frames */

	/* command, under ac->mtx */
	bool busy, send, stopreq;
	unsigned int n, done, ns, ms;
	u8 att_req, att_used, mask;
	u8 w;				/* pass 4: class of the test frames */
	bool loop;			/* loop open at the start */
	u32 opens;			/* lp.opens at the start */
	u16 cs;
	u32 st0;			/* statuses before the command */
	const char *stop;
	unsigned int total;
	u16 seq;

	/* reference of Z2: last read with the loop open */
	bool ref_ok;
	u16 ref_cs;
	u32 ref_opens;
	u8 ref_idx[AC_NCHAIN];

	/*
	 * Pass 4b, clean-room spec 34 §7 V3: "v3 WORD BYTE [N [MS]]": the frames of each
	 * class with table 0x21 as written, then with the word changed, then
	 * the word put back. Phase p: class p % ncls, word changed from ncls.
	 */
	bool v3;
	u8 v3_word, v3_ncls, v3_phase, v3_att;
	s8 v3_val;
	struct ac_pt_v3 {
		u8 w, att;
		bool changed;
		unsigned int nv[AC_NCHAIN], late;
		int sum[AC_NCHAIN], lo[AC_NCHAIN], hi[AC_NCHAIN];
	} v3s[2 * 3];

	struct ac_pt_smp s[AC_PT_MAXN];
	char sum[480];
};

bool brcms_ac_pt_wanted(void)
{
	return ac_pwr_test;
}

/* ---------------------------------------------------------------------- */
/* TX path hooks (ac_xmit.c)                                               */
/* ---------------------------------------------------------------------- */

static int ac_pt_find(struct brcms_ac_pt *pt, struct sk_buff *skb)
{
	int i;

	for (i = 0; i < AC_PT_NOUT; i++)
		if (pt->out[i] == skb)
			return i;
	return -1;
}

/* Power byte of a test frame, -1 for any other frame */
int brcms_ac_pt_att(struct brcms_ac *ac, struct sk_buff *skb)
{
	struct brcms_ac_pt *pt = ac->pt;
	unsigned long fl;
	int i;

	if (!pt || !READ_ONCE(pt->nout))
		return -1;
	spin_lock_irqsave(&pt->lock, fl);
	i = ac_pt_find(pt, skb);
	spin_unlock_irqrestore(&pt->lock, fl);
	return i < 0 ? -1 : pt->att_used;
}

/* A test frame done (status, refusal or flush): counted and freed here */
bool brcms_ac_pt_take(struct brcms_ac *ac, struct sk_buff *skb, bool sent,
		      bool acked)
{
	struct brcms_ac_pt *pt = ac->pt;
	unsigned long fl;
	int i;

	if (!pt || !READ_ONCE(pt->nout))
		return false;
	spin_lock_irqsave(&pt->lock, fl);
	i = ac_pt_find(pt, skb);
	if (i >= 0) {
		pt->out[i] = NULL;
		pt->nout--;
		pt->st++;
		if (sent)
			pt->st_sent++;
		else
			pt->st_lost++;
	}
	spin_unlock_irqrestore(&pt->lock, fl);
	if (i < 0)
		return false;
	dev_kfree_skb_any(skb);
	return true;
}

/* ---------------------------------------------------------------------- */
/* Commands                                                                */
/* ---------------------------------------------------------------------- */

/*
 * 20 MHz among 1 to 13 and 36 to 48; pass 4: in 5 GHz also the 40 MHz
 * centres 38 and 46 and the 80 MHz centre 42 (channels 36 to 48 only).
 */
static bool ac_pt_chan_ok(u16 cs)
{
	u8 c = AC_CS_CHAN(cs);

	switch (brcms_ac_cs_bw(cs)) {
	case AC_BW_40:
		return AC_CS_IS_5G(cs) && (c == 38 || c == 46);
	case AC_BW_80:
		return AC_CS_IS_5G(cs) && c == 42;
	default:
		return (c >= 1 && c <= 13) || c == 36 || c == 40 || c == 44 ||
		       c == 48;
	}
}

/* Why the command cannot go on now, NULL if it can; mutex held */
static const char *ac_pt_cant(struct brcms_ac *ac, struct brcms_ac_pt *pt,
			      bool send)
{
	if (!ac->hw_up || !ac->clk)
		return "radio not started";
	if (!ac_pt_chan_ok(ac->chanspec))
		return "channel not among 1 to 13 and 36 to 48 in 20 MHz, 38 and 46 in 40 MHz, 42 in 80 MHz";
	if (brcms_ac_listen_refuse(ac, AC_LS_PROBE))	/* J9 pass 8 */
		return "listen-only channel (ac_radar_listen)";
	if (!send)
		return NULL;
	if (!ac->ap.up || !ac->vif)
		return "no access point started (the frames are those of a BSS)";
	if (ac->tx_blocked || !ac->tx_safe || !ac->tx_ready)
		return "emission not allowed (safety read-back)";
	if (READ_ONCE(ac->tx_hold))
		return "a chain change is waiting";
	return NULL;
}

static void ac_pt_sample(struct brcms_ac *ac, struct ac_pt_smp *s)
{
	unsigned int ms = jiffies_to_msecs(jiffies - READ_ONCE(ac->tx_last_j));
	int c;

	s->hbw = min_t(u8, READ_ONCE(ac->tx_last_bw), 2);
	s->hms = min_t(unsigned int, ms, 0xffff);
	for (c = 0; c < AC_NCHAIN; c++) {
		s->v640[c] = c < ac->nchains ? brcms_ac_phy_read(ac, P640(c)) : 0;
		s->v642[c] = c < ac->nchains ? brcms_ac_phy_read(ac, P642(c)) : 0;
	}
}

static unsigned int ac_pt_idx(u16 v)
{
	return (v >> 8) & 0x7f;
}

/* "index/est640/est642" of one read and chain */
static int ac_pt_fmt(char *b, size_t n, const struct ac_pt_smp *s, int c)
{
	char e1[8], e2[8];

	if (!s->v640[c])
		return scnprintf(b, n, " -");
	if (s->v640[c] & BIT(15))
		scnprintf(e1, sizeof(e1), "%d", (s8)(s->v640[c] & 0xff));
	else
		scnprintf(e1, sizeof(e1), "x");
	if (s->v642[c] & BIT(8))
		scnprintf(e2, sizeof(e2), "%d", (s8)(s->v642[c] & 0xff));
	else
		scnprintf(e2, sizeof(e2), "x");
	return scnprintf(b, n, " %u/%s/%s%s", ac_pt_idx(s->v640[c]), e1, e2,
			 s->late ? "*" : "");
}

/*
 * Pass 4, question 3 of clean-room spec 31 §7, a "read": the estimates of 0x642 split
 * by the class of the last host frame, for the reads made within MS ms of
 * it (a host frame left since about the read before); the others counted
 * apart (only frames of the microcode since: beacons, acks, 20 MHz). The
 * last frame measured may still be a frame of the microcode: indicative;
 * "send ... W" gives frames of a known class.
 */
static void ac_pt_by_class(struct brcms_ac *ac, struct brcms_ac_pt *pt)
{
	int lo[3][AC_NCHAIN], hi[3][AC_NCHAIN], i, k, c, o;
	unsigned int n[3] = {}, nv[3][AC_NCHAIN] = {}, old = 0;
	char b[3][160];

	for (k = 0; k < 3; k++)
		for (c = 0; c < AC_NCHAIN; c++) {
			lo[k][c] = 0x7fff;
			hi[k][c] = -0x7fff;
		}
	for (i = 0; i < (int)pt->ns; i++) {
		const struct ac_pt_smp *s = &pt->s[i];

		if (s->hms > pt->ms) {
			old++;
			continue;
		}
		k = s->hbw;
		n[k]++;
		for (c = 0; c < ac->nchains; c++) {
			if (!(s->v642[c] & BIT(8)))
				continue;
			nv[k][c]++;
			lo[k][c] = min_t(int, lo[k][c], (s8)(s->v642[c] & 0xff));
			hi[k][c] = max_t(int, hi[k][c], (s8)(s->v642[c] & 0xff));
		}
	}
	for (k = 0; k < 3; k++) {
		o = scnprintf(b[k], sizeof(b[k]), "%u reads", n[k]);
		for (c = 0; c < ac->nchains; c++)
			o += nv[k][c] ?
			     scnprintf(b[k] + o, sizeof(b[k]) - o,
				       ", c%d %d..%d (%u valid)", c, lo[k][c],
				       hi[k][c], nv[k][c]) :
			     scnprintf(b[k] + o, sizeof(b[k]) - o,
				       ", c%d none valid", c);
	}
	ac_info(ac, "J8-4W-E: chanspec %04x, loop %s: estimate of 0x642 (qdBm) by the class of the last host frame, reads within %u ms of it (indicative: the last frame measured may be a beacon or an ack, 20 MHz): 20 MHz: %s; 40 MHz: %s; 80 MHz: %s; reads with no host frame within %u ms: %u\n",
		pt->cs, pt->loop ? "OPEN" : "cut", pt->ms, b[0], b[1], b[2],
		pt->ms, old);
}

/* ---------------------------------------------------------------------- */
/* Pass 4b: V3 of clean-room spec 34 §7                                               */
/* ---------------------------------------------------------------------- */

#define AC_V3_NMAX	60	/* frames per class and phase: 6 x 60 <= 400 */

/* Power byte of a test frame of class w: never below the driver's */
static u8 ac_pt_att_for(struct brcms_ac *ac, struct brcms_ac_pt *pt, u8 att,
			u8 w)
{
	return max_t(u8, att, w ?
		     brcms_ac_clm_att(ac, 3, hweight8(pt->mask), 1, 0, w, false) :
		     brcms_ac_legacy_att(ac, AC_PT_R500));
}

/* The reads of the phase that ends, kept (valid estimates of 0x642) */
static void ac_pt_v3_keep(struct brcms_ac *ac, struct brcms_ac_pt *pt)
{
	struct ac_pt_v3 *v = &pt->v3s[pt->v3_phase];
	unsigned int i;
	int c, e;

	for (i = 0; i < pt->ns; i++) {
		const struct ac_pt_smp *s = &pt->s[i];

		v->late += s->late;
		if (s->late)		/* only reads after the status */
			continue;
		for (c = 0; c < ac->nchains; c++) {
			if (!(s->v642[c] & BIT(8)))
				continue;
			e = (s8)(s->v642[c] & 0xff);
			if (!v->nv[c] || e < v->lo[c])
				v->lo[c] = e;
			if (!v->nv[c] || e > v->hi[c])
				v->hi[c] = e;
			v->sum[c] += e;
			v->nv[c]++;
		}
	}
	ac_info(ac, "J8-34-V3: phase %u of %u: %u frames of %u MHz, power byte %u, table 0x21 %s; 0x642 estimate (qdBm, reads after the status) c0 %d..%d (%u valid), c1 %d..%d (%u), c2 %d..%d (%u); reads before the status %u\n",
		pt->v3_phase + 1, 2 * pt->v3_ncls, pt->done, 20u << v->w, v->att,
		v->changed ? "with the word changed" : "as written",
		v->lo[0], v->hi[0], v->nv[0], v->lo[1], v->hi[1], v->nv[1],
		v->lo[2], v->hi[2], v->nv[2], v->late);
}

/* Start phase p of a V3 command; NULL, or why it stops */
static const char *ac_pt_v3_phase(struct brcms_ac *ac, struct brcms_ac_pt *pt,
				  unsigned int p)
{
	struct ac_pt_v3 *v = &pt->v3s[p];
	unsigned long fl;
	const char *why;

	pt->v3_phase = p;
	pt->done = 0;
	pt->ns = 0;
	memset(v, 0, sizeof(*v));
	v->w = p % pt->v3_ncls;
	v->changed = p >= pt->v3_ncls;
	if (p == pt->v3_ncls) {
		why = brcms_ac_t21_v3_set(ac, pt->v3_word, pt->v3_val);
		if (why)
			return why;
	}
	pt->w = v->w;
	pt->att_used = v->att = ac_pt_att_for(ac, pt, pt->v3_att, v->w);
	spin_lock_irqsave(&pt->lock, fl);
	pt->st0 = pt->st;
	spin_unlock_irqrestore(&pt->lock, fl);
	return NULL;
}

/* End of a V3 command (done or stopped): the word back, the summary */
static void ac_pt_v3_end(struct brcms_ac *ac, struct brcms_ac_pt *pt)
{
	const struct ac_pt_v3 *a, *b;
	char line[3][200];
	unsigned int k;
	int c, o, ma, mb;

	if (pt->ns)
		ac_pt_v3_keep(ac, pt);
	brcms_ac_t21_v3_restore(ac, pt->stop ? pt->stop : "end of the V3 command");
	for (k = 0; k < pt->v3_ncls; k++) {
		a = &pt->v3s[k];
		b = &pt->v3s[k + pt->v3_ncls];
		o = scnprintf(line[k], sizeof(line[k]), "%u MHz:", 20u << k);
		for (c = 0; c < ac->nchains; c++) {
			if (!a->nv[c] || !b->nv[c] || pt->v3_phase < k + pt->v3_ncls) {
				o += scnprintf(line[k] + o, sizeof(line[k]) - o,
					       " c%d -", c);
				continue;
			}
			/* means in tenths of qdB */
			ma = DIV_ROUND_CLOSEST(a->sum[c] * 10, (int)a->nv[c]);
			mb = DIV_ROUND_CLOSEST(b->sum[c] * 10, (int)b->nv[c]);
			o += scnprintf(line[k] + o, sizeof(line[k]) - o,
				       " c%d %d -> %d (%+d)", c, ma, mb, mb - ma);
		}
	}
	for (; k < 3; k++)
		scnprintf(line[k], sizeof(line[k]), "%u MHz: not on this channel",
			  20u << k);
	ac_info(ac, "J8-34-V3: chanspec %04x, word %u, chain 0 byte %d, %s: mean 0x642 estimate (tenths of qdBm) as written -> word changed, by class of the test frames: %s; %s; %s (clean-room spec 34 §7 V3: 2 qdB per unit if the step is half a dB, 1 if a quarter)\n",
		pt->cs, pt->v3_word, pt->v3_val,
		pt->stop ? "STOPPED" : "done", line[0], line[1], line[2]);
	pt->v3 = false;
}

/* End of a command: summary line, reads by 20, reference of Z2 */
static void ac_pt_finish(struct brcms_ac *ac, struct brcms_ac_pt *pt)
{
	unsigned int c, i, k, nv1[AC_NCHAIN] = {}, nv2[AC_NCHAIN] = {};
	unsigned int npub[AC_NCHAIN] = {}, sum[AC_NCHAIN] = {}, late = 0;
	int imin[AC_NCHAIN], imax[AC_NCHAIN], e1min[AC_NCHAIN], e1max[AC_NCHAIN];
	int e2min[AC_NCHAIN], e2max[AC_NCHAIN];
	char line[20 * 16 + 1], cs[AC_NCHAIN][120];
	unsigned long fl;
	u32 st, sent, lost;
	int o;

	if (pt->v3)	/* pass 4b: the word of table 0x21 put back first */
		ac_pt_v3_end(ac, pt);
	for (c = 0; c < AC_NCHAIN; c++) {
		imin[c] = e1min[c] = e2min[c] = 0x7fff;
		imax[c] = e1max[c] = e2max[c] = -0x7fff;
	}
	for (i = 0; i < pt->ns; i++) {
		const struct ac_pt_smp *s = &pt->s[i];

		late += s->late;
		for (c = 0; c < ac->nchains; c++) {
			if (s->v640[c]) {
				npub[c]++;
				sum[c] += ac_pt_idx(s->v640[c]);
				imin[c] = min_t(int, imin[c], ac_pt_idx(s->v640[c]));
				imax[c] = max_t(int, imax[c], ac_pt_idx(s->v640[c]));
			}
			if (s->v640[c] & BIT(15)) {
				nv1[c]++;
				e1min[c] = min_t(int, e1min[c], (s8)(s->v640[c] & 0xff));
				e1max[c] = max_t(int, e1max[c], (s8)(s->v640[c] & 0xff));
			}
			if (s->v642[c] & BIT(8)) {
				nv2[c]++;
				e2min[c] = min_t(int, e2min[c], (s8)(s->v642[c] & 0xff));
				e2max[c] = max_t(int, e2max[c], (s8)(s->v642[c] & 0xff));
			}
		}
	}
	for (c = 0; c < AC_NCHAIN; c++) {
		if (c >= ac->nchains || !pt->ns) {
			scnprintf(cs[c], sizeof(cs[c]), "none");
			continue;
		}
		scnprintf(cs[c], sizeof(cs[c]),
			  "index %d..%d (mean %u, %u published), 0x640 estimate %d..%d (%u valid), 0x642 estimate %d..%d (%u valid)",
			  npub[c] ? imin[c] : -1, npub[c] ? imax[c] : -1,
			  npub[c] ? DIV_ROUND_CLOSEST(sum[c], npub[c]) : 0,
			  npub[c], nv1[c] ? e1min[c] : 0, nv1[c] ? e1max[c] : 0,
			  nv1[c], nv2[c] ? e2min[c] : 0, nv2[c] ? e2max[c] : 0,
			  nv2[c]);
	}
	spin_lock_irqsave(&pt->lock, fl);
	st = pt->st - pt->st0;
	sent = pt->st_sent;
	lost = pt->st_lost;
	spin_unlock_irqrestore(&pt->lock, fl);

	if (!pt->send && pt->loop && pt->ns) {	/* reference of Z2 */
		bool all = true;

		for (c = 0; c < ac->nchains; c++) {
			all &= npub[c] > 0;
			pt->ref_idx[c] = npub[c] ?
					 DIV_ROUND_CLOSEST(sum[c], npub[c]) : 0;
		}
		pt->ref_ok = all;
		pt->ref_cs = pt->cs;
		pt->ref_opens = pt->opens;
	}
	scnprintf(pt->sum, sizeof(pt->sum),
		  "%s %u of %u%s, chanspec %04x, loop %s, %s",
		  pt->send ? "send" : "read", pt->ns, pt->n,
		  pt->stop ? " (STOPPED)" : "", pt->cs,
		  pt->loop ? "open" : "cut",
		  pt->stop ? pt->stop : "done");
	if (pt->send)
		ac_info(ac, "J8-32-T: chanspec %04x, loop %s (index floor %u): %u test frames of %u asked (%s, chains %x), power byte asked %u, used %u half dB, one every %u ms; statuses %u (sent %u, not sent %u in all), reads before the status %u; %s; c0 %s; c1 %s; c2 %s; test frames this load %u of %u\n",
			pt->cs, pt->loop ? "OPEN" : "cut", ac->lp.floor,
			pt->done, pt->n,
			pt->w == 2 ? "VHT MCS 0, one stream, 80 MHz" :
			pt->w == 1 ? "VHT MCS 0, one stream, 40 MHz" :
			"6 Mb/s, 20 MHz", pt->mask, pt->att_req, pt->att_used,
			pt->ms, st, sent, lost, late,
			pt->stop ? pt->stop : "done", cs[0], cs[1], cs[2],
			pt->total, AC_PT_TOTAL);
	else
		ac_info(ac, "J8-32-T: chanspec %04x, loop %s: %u reads of %u, one every %u ms, nothing sent by the test; %s; c0 %s; c1 %s; c2 %s%s\n",
			pt->cs, pt->loop ? "OPEN" : "cut", pt->ns, pt->n, pt->ms,
			pt->stop ? pt->stop : "done", cs[0], cs[1], cs[2],
			pt->loop ? (pt->ref_ok ? "; reference of Z2 taken (mean index of each chain)" :
				    "; NO reference of Z2 (a chain without a published index)") : "");
	if (!pt->send && pt->ns)
		ac_pt_by_class(ac, pt);
	/* reads by 20, chains of the frames (all chains for a read) */
	for (c = 0; c < ac->nchains; c++) {
		if (pt->send && !(pt->mask & BIT(c)))
			continue;
		for (k = 0; k < pt->ns; k += 20) {
			o = 0;
			for (i = k; i < pt->ns && i < k + 20; i++)
				o += ac_pt_fmt(line + o, sizeof(line) - o,
					       &pt->s[i], c);
			ac_info(ac, "J8-32-T: c%u reads %u-%u (index/0x640 estimate/0x642 estimate%s):%s\n",
				c, k, i - 1, pt->send ? ", * read before the status" : "",
				line);
		}
	}
	pt->busy = false;
}

static void ac_pt_work(struct work_struct *w)
{
	struct brcms_ac_pt *pt = container_of(to_delayed_work(w),
					      struct brcms_ac_pt, work);
	struct brcms_ac *ac = pt->ac;
	struct ieee80211_hdr_3addr *h;
	struct ieee80211_tx_info *info;
	struct sk_buff *skb;
	unsigned long fl;
	const char *why;
	int idx, slot, c;
	u32 st;

	mutex_lock(&ac->mtx);
	if (!pt->busy)
		goto out;
	why = pt->stopreq ? "stopped by the command \"stop\"" :
	      ac_pt_cant(ac, pt, pt->send);
	if (!why && ac->chanspec != pt->cs)
		why = "channel changed";
	if (!why && (READ_ONCE(ac->lp.open) != pt->loop ||
		     (pt->loop && ac->lp.opens != pt->opens)))
		why = "loop state changed (cut, reopened or opened)";
	if (why && !pt->stop)
		pt->stop = why;

	/* the read of the frame before (send), or the read itself */
	if (!pt->stop && (pt->send ? pt->done > pt->ns : pt->ns < pt->n)) {
		struct ac_pt_smp *s = &pt->s[pt->ns];

		spin_lock_irqsave(&pt->lock, fl);
		st = pt->st - pt->st0;
		spin_unlock_irqrestore(&pt->lock, fl);
		s->late = pt->send && st < pt->done;
		ac_pt_sample(ac, s);
		pt->ns++;
		if (!pt->send)
			pt->done++;
		/* Z2: the index of a chain of the frames more than 2 under Z1 */
		for (c = 0; pt->send && pt->loop && c < ac->nchains; c++) {
			if (!(pt->mask & BIT(c)) || !s->v640[c])
				continue;
			if (ac_pt_idx(s->v640[c]) + AC_PT_DROP < pt->ref_idx[c]) {
				pt->stop = "index of a chain of the frames MORE THAN 2 UNDER THE REFERENCE (gain up): stopped at once (clean-room spec 32 Z2)";
				ac_warn(ac, "J8-32-T: chain %d: index %u, reference %u: test stopped\n",
					c, ac_pt_idx(s->v640[c]), pt->ref_idx[c]);
				break;
			}
		}
	}

	if (!pt->stop && pt->send && pt->done < pt->n) {
		idx = pt->w ? 0 : brcms_ac_band_idx(ac, AC_PT_R500);
		skb = idx < 0 ? NULL : dev_alloc_skb(AC_PT_HEAD + sizeof(*h));
		if (!skb) {
			pt->stop = idx < 0 ? "6 Mb/s not in the band" : "no memory";
			goto check_end;
		}
		skb_reserve(skb, AC_PT_HEAD);
		h = skb_put_zero(skb, sizeof(*h));
		h->frame_control = cpu_to_le16(IEEE80211_FTYPE_DATA |
					       IEEE80211_STYPE_NULLFUNC |
					       IEEE80211_FCTL_FROMDS);
		eth_broadcast_addr(h->addr1);
		ether_addr_copy(h->addr2, ac->vif->addr);
		ether_addr_copy(h->addr3, ac->vif->addr);
		h->seq_ctrl = cpu_to_le16((pt->seq++ & 0xfff) << 4);
		info = IEEE80211_SKB_CB(skb);
		memset(info, 0, sizeof(*info));
		info->flags = IEEE80211_TX_CTL_NO_ACK;
		info->band = ac->band_2g ? NL80211_BAND_2GHZ : NL80211_BAND_5GHZ;
		info->control.vif = ac->vif;
		info->control.rates[0].idx = idx;
		info->control.rates[0].count = 1;
		if (pt->w) {	/* pass 4: VHT MCS 0, one stream, 40 or 80 MHz */
			info->control.rates[0].flags = IEEE80211_TX_RC_VHT_MCS |
				(pt->w == 2 ? IEEE80211_TX_RC_80_MHZ_WIDTH :
					      IEEE80211_TX_RC_40_MHZ_WIDTH);
			ieee80211_rate_set_vht(&info->control.rates[0], 0, 1);
		}
		info->control.rates[1].idx = -1;
		skb_set_queue_mapping(skb, 2);		/* best effort */

		spin_lock_irqsave(&pt->lock, fl);
		slot = ac_pt_find(pt, NULL);
		if (slot >= 0) {
			pt->out[slot] = skb;
			pt->nout++;
		}
		spin_unlock_irqrestore(&pt->lock, fl);
		if (slot < 0) {
			dev_kfree_skb_any(skb);
			pt->stop = "8 test frames without a status: stopped";
			goto check_end;
		}
		pt->done++;
		pt->total++;
		brcms_ac_xmit(ac, NULL, skb);
	}
check_end:
	/* pass 4b: next phase of a V3 command */
	if (!pt->stop && pt->v3 && pt->ns >= pt->n &&
	    pt->v3_phase + 1u < 2u * pt->v3_ncls) {
		ac_pt_v3_keep(ac, pt);
		why = ac_pt_v3_phase(ac, pt, pt->v3_phase + 1);
		if (!why) {
			mod_delayed_work(system_wq, &pt->work,
					 msecs_to_jiffies(pt->ms));
			goto out;
		}
		pt->stop = why;
	}
	if (pt->stop || pt->ns >= pt->n) {
		ac_pt_finish(ac, pt);
		goto out;
	}
	mod_delayed_work(system_wq, &pt->work, msecs_to_jiffies(pt->ms));
out:
	mutex_unlock(&ac->mtx);
}

/* Parse and start a command; mutex held. NULL, or why it is refused */
static const char *ac_pt_start(struct brcms_ac *ac, struct brcms_ac_pt *pt,
			       const char *cmd)
{
	unsigned int n = 0, att = 0, ms = 0, wmhz = 20, word = 0;
	unsigned long fl;
	const char *why;
	int k, c, val = 0;

	pt->w = 0;
	pt->v3 = false;
	if ((k = sscanf(cmd, "v3 %u %d %u %u", &word, &val, &n, &ms)) >= 2) {
		/* pass 4b, clean-room spec 34 §7 V3: loop cut, 40 or 80 MHz, 5 GHz */
		if (k < 3)
			n = 30;
		if (k < 4)
			ms = 20;
		if (word != 1 && word != 2 && word != 5 && word != 6 &&
		    word != 10)
			return "v3: word 1, 2, 5, 6 or 10 (clean-room spec 34 §7 V3)";
		if (val < -8 || val > 8)
			return "v3: byte -8 to +8";
		if (!n || n > AC_V3_NMAX)
			return "v3: N from 1 to 60 frames per class and phase";
		if (ms < 10 || ms > 200)
			return "v3: one frame every 10 to 200 ms";
		if (READ_ONCE(ac->lp.open) || brcms_ac_tssi_loop_wanted())
			return "v3: loop cut only (load without ac_txpwr_loop)";
		if (ac->band_2g || !ac->vht ||
		    brcms_ac_cs_bw(ac->chanspec) == AC_BW_20)
			return "v3: 40 or 80 MHz channel of the 5 GHz radio only";
		if (!ac->lp.written || !ac->lp.t21_rb ||
		    ac->lp.tgt_cs != ac->chanspec)
			return "v3: table 0x21 not written for this channel (ac_tssi_idle=2) or not read back as written";
		pt->send = true;
		pt->v3 = true;
		pt->v3_word = word;
		pt->v3_val = val;
		pt->v3_att = 0;
		pt->v3_ncls = brcms_ac_cs_bw(ac->chanspec) - AC_BW_20 + 1;
		memset(pt->v3s, 0, sizeof(pt->v3s));
	} else if (sscanf(cmd, "read %u %u", &n, &ms) >= 1) {
		pt->send = false;
		if (!ms)
			ms = 100;
		if (ms < 20 || ms > 200)
			return "read: one read every 20 to 200 ms";
	} else if ((k = sscanf(cmd, "send %u %u %u %u", &n, &att, &ms,
			       &wmhz)) >= 2) {
		pt->send = true;
		if (k < 3)
			ms = 10;
		if (att > 31)
			return "send: power byte 0 to 31 half dB (clean-room spec 16b §2.1)";
		if (ms < 10 || ms > 200)
			return "send: one frame every 10 to 200 ms";
		if (wmhz != 20 && wmhz != 40 && wmhz != 80)
			return "send: width 20, 40 or 80 MHz";
		pt->w = wmhz == 80 ? 2 : wmhz == 40 ? 1 : 0;
		if (pt->w > brcms_ac_cs_bw(ac->chanspec) - AC_BW_20)
			return "send: width above that of the channel";
		if (pt->w && (!ac->vht || ac->band_2g))
			return "send: 40 or 80 MHz test frames need VHT (5 GHz radio)";
	} else {
		return "commands: read N [MS], send N ATT [MS [W]], v3 WORD BYTE [N [MS]], stop";
	}
	if (!n || n > AC_PT_MAXN)
		return "N from 1 to 400";
	why = ac_pt_cant(ac, pt, pt->send);
	if (why) {
		pt->v3 = false;
		return why;
	}
	pt->loop = READ_ONCE(ac->lp.open);
	pt->opens = ac->lp.opens;
	pt->cs = ac->chanspec;
	if (pt->send) {
		if (pt->total + (pt->v3 ? 2u * pt->v3_ncls * n : n) > AC_PT_TOTAL) {
			pt->v3 = false;
			return "4000 test frames per load and radio reached";
		}
		if (pt->loop && (!pt->ref_ok || pt->ref_cs != pt->cs ||
				 pt->ref_opens != pt->opens))
			return "loop open: make a read first (Z1) on this channel since this opening";
		pt->att_req = att;
		/* never louder than what the driver gives the rate */
		pt->mask = brcms_ac_chains1(ac);
		pt->att_used = ac_pt_att_for(ac, pt, att, pt->w);
		if (pt->v3) {	/* phase 0: class 20 MHz, table as written */
			why = ac_pt_v3_phase(ac, pt, 0);
			if (why) {
				pt->v3 = false;
				return why;
			}
		}
	} else {
		pt->att_req = pt->att_used = 0;
		pt->mask = BIT(ac->nchains) - 1;
	}
	pt->n = n;
	pt->ms = ms;
	pt->done = 0;
	pt->ns = 0;
	pt->stop = NULL;
	pt->stopreq = false;
	spin_lock_irqsave(&pt->lock, fl);
	pt->st0 = pt->st;
	spin_unlock_irqrestore(&pt->lock, fl);
	pt->busy = true;
	if (pt->v3)
		ac_info(ac, "J8-34-V3: chanspec %04x, loop cut, fixed index %u: %u frames per class (20%s%s MHz), every %u ms, chains %x, power byte of the driver for each class; first with table 0x21 as written, then word %u with chain 0 byte %d, then the word put back\n",
			pt->cs, brcms_ac_txidx_fixed(ac), n,
			pt->v3_ncls > 1 ? ", 40" : "",
			pt->v3_ncls > 2 ? ", 80" : "", ms, pt->mask,
			pt->v3_word, pt->v3_val);
	else if (pt->send)
		ac_info(ac, "J8-32-T: chanspec %04x, loop %s: %u test frames of %u MHz, power byte %u asked, %u used, every %u ms, chains %x%s\n",
			pt->cs, pt->loop ? "OPEN" : "cut", n, 20u << pt->w, att,
			pt->att_used, ms, pt->mask,
			pt->loop ? "; reference index of Z2" : "");
	if (pt->send && pt->loop)
		for (c = 0; c < ac->nchains; c++)
			ac_info(ac, "J8-32-T: chain %d: reference index %u (stop under %u)\n",
				c, pt->ref_idx[c],
				pt->ref_idx[c] > AC_PT_DROP ?
				pt->ref_idx[c] - AC_PT_DROP : 0);
	mod_delayed_work(system_wq, &pt->work, 0);
	return NULL;
}

static ssize_t ac_pt_write(struct file *f, const char __user *ubuf,
			   size_t count, loff_t *ppos)
{
	struct brcms_ac *ac = f->private_data;
	struct brcms_ac_pt *pt = ac->pt;
	const char *why = NULL;
	char buf[48];
	size_t n = min(count, sizeof(buf) - 1);

	if (!pt)
		return -ENODEV;
	if (copy_from_user(buf, ubuf, n))
		return -EFAULT;
	buf[n] = 0;
	mutex_lock(&ac->mtx);
	if (!strncmp(buf, "stop", 4)) {
		pt->stopreq = true;
	} else if (pt->busy) {
		why = "a command is in progress (\"stop\" to end it)";
	} else {
		why = ac_pt_start(ac, pt, buf);
	}
	mutex_unlock(&ac->mtx);
	if (why) {
		ac_warn(ac, "J8-32-T: command refused: %s\n", why);
		return -EINVAL;
	}
	return count;
}

static ssize_t ac_pt_read(struct file *f, char __user *ubuf, size_t count,
			  loff_t *ppos)
{
	struct brcms_ac *ac = f->private_data;
	struct brcms_ac_pt *pt = ac->pt;
	char buf[640];
	int n;

	if (!pt)
		return -ENODEV;
	mutex_lock(&ac->mtx);
	n = scnprintf(buf, sizeof(buf),
		      "state: %s; last: %s; test frames this load %u of %u, without a status now %u; reference of Z2: %s (chanspec %04x) %u %u %u\n",
		      pt->busy ? "busy" : "idle",
		      pt->sum[0] ? pt->sum : "none", pt->total, AC_PT_TOTAL,
		      READ_ONCE(pt->nout), pt->ref_ok ? "taken" : "none",
		      pt->ref_cs, pt->ref_idx[0], pt->ref_idx[1],
		      pt->ref_idx[2]);
	mutex_unlock(&ac->mtx);
	return simple_read_from_buffer(ubuf, count, ppos, buf, n);
}

static const struct file_operations ac_pt_fops = {
	.owner = THIS_MODULE,
	.open = simple_open,
	.read = ac_pt_read,
	.write = ac_pt_write,
	.llseek = default_llseek,
};

void brcms_ac_pt_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	struct brcms_ac_pt *pt;

	if (!ac_pwr_test || IS_ERR_OR_NULL(dir))
		return;
	if (!ac->pt) {
		pt = kvzalloc(sizeof(*pt), GFP_KERNEL);
		if (!pt)
			return;
		pt->ac = ac;
		spin_lock_init(&pt->lock);
		INIT_DELAYED_WORK(&pt->work, ac_pt_work);
		ac->pt = pt;
	}
	debugfs_create_file("pwrtest", 0600, dir, ac, &ac_pt_fops);
	ac_info(ac, "J8-32-T: test frames of clean-room spec 32 §6 open (ac_pwr_test=1): a1470/pwrtest; at most %u per command, %u per load\n",
		AC_PT_MAXN, AC_PT_TOTAL);
}

/* Interface stopped (ac_op_stop, mutex not held): the command ends */
void brcms_ac_pt_stop(struct brcms_ac *ac)
{
	struct brcms_ac_pt *pt = ac->pt;

	if (!pt)
		return;
	cancel_delayed_work_sync(&pt->work);
	mutex_lock(&ac->mtx);
	if (pt->busy) {
		pt->stop = "interface stopped";
		ac_pt_finish(ac, pt);
	}
	pt->ref_ok = false;
	mutex_unlock(&ac->mtx);
}

void brcms_ac_pt_release(struct brcms_ac *ac)
{
	if (!ac->pt)
		return;
	cancel_delayed_work_sync(&ac->pt->work);
	kvfree(ac->pt);
	ac->pt = NULL;
}
