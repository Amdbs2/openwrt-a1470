// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: noise measurement by the microcode.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 28b §2 (command bit 4 of
 *    0x124, interrupt bit 18, shared memory 0x308 to 0x314 and 0x08C), §3.5
 *    (request, abandon after 5 turns, read-back at the interrupt), §6
 *    (assertions B1 to B4);
 *  - clean-room spec 28 §3.8 steps 5 and 9.
 *
 * Plan of wlc_phy_noise_sample_request() and wlc_phy_noise_read_shmem() of
 * brcmsmac (phy_cmn.c); the conversion to dB is wlc_phy_compute_dB() of
 * brcmsmac, which clean-room spec 28b names as the homologue of the conversion it did
 * not read.
 *
 * Radio safety: nothing here emits. The microcode measures the received
 * power, receiver idle (28b §3.5, B1 and B2). The carrier sense threshold
 * calibration that the original driver starts from this measurement is in
 * ac_crs.c (clean-room spec 33, J8 pass 5), off by default: without ac_crs_cal the
 * values are published (debugfs) and logged only.
 */

#include <linux/module.h>
#include <linux/seq_file.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static bool ac_noise = true;
module_param(ac_noise, bool, 0644);
MODULE_PARM_DESC(ac_noise,
		 "AC cores: noise measurement by the microcode at each turn of the PHY watchdog (clean-room spec 28b §3.5); 0 = none (essay)");

static bool ac_noise_log;
module_param(ac_noise_log, bool, 0644);
MODULE_PARM_DESC(ac_noise_log,
		 "AC cores: one log line per noise measurement (B1 to B4 of clean-room spec 28b)");

/* Shared memory (byte offsets, 28b §2) */
#define AC_M_PWRIND(c)		(0x308 + 4 * (c))	/* low; high at + 2 */
#define AC_M_JSSI_AUX		0x08c			/* bits 7:0: channel */
#define AC_M_NOISE_314		0x314			/* read, not used */
#define AC_M_TXALLFRM		0x0e0			/* counter of the microcode */

#define AC_MCMD_BG_NOISE	0x00000010		/* 0x124 bit 4 */

#define AC_NOISE_LOG2_UCODE	9	/* division by 512 */
#define AC_NOISE_DB_OFFSET	104	/* dB to dBm for the AC-PHY */
#define AC_NOISE_FLOOR		(-92)	/* missed measurement, floor */
#define AC_NOISE_GIVE_UP	5	/* turns */

/*
 * wlc_phy_compute_dB() of brcmsmac: 3 dB per bit of the rank of the top
 * bit, 2 more when the next bit is set (that function shifts by -1 for a
 * value of 1; here the next bit is then 0).
 */
static s8 ac_noise_db(u32 v)
{
	u8 top = fls(v), second = 0;

	if (!top)
		return 0;
	top--;
	if (top)
		second = (v >> (top - 1)) & 1;
	return (s8)(3 * top + 2 * second);
}

/* At each start of the radio, mutex held */
void brcms_ac_noise_start(struct brcms_ac *ac)
{
	struct brcms_ac_noise *n = &ac->noise;
	unsigned long fl;

	spin_lock_irqsave(&n->lock, fl);
	n->pending = 0;
	n->thr_recalc = false;
	n->req = n->done = n->missed = n->dropped = n->stale = 0;
	n->would_crs = n->other_chan = n->txall_moved = 0;
	n->last_ms = n->max_ms = 0;
	n->noise = AC_NOISE_FLOOR;
	memset(n->hist, AC_NOISE_FLOOR, sizeof(n->hist));
	memset(n->mon, AC_NOISE_FLOOR, sizeof(n->mon));
	n->hist_i = n->mon_i = 0;
	n->logged = 0;
	n->crs_s.ready = false;
	spin_unlock_irqrestore(&n->lock, fl);
}

/*
 * §3.5, request (homologue wlc_phy_noise_sample_request). Mutex held (PHY
 * watchdog). The MAC is not suspended.
 */
void brcms_ac_noise_request(struct brcms_ac *ac, u8 motive)
{
	struct brcms_ac_noise *n = &ac->noise;
	unsigned long fl;
	int c;

	if (!ac_noise || !ac->hw_up || !ac->radio_on || !ac->chanspec)
		return;
	spin_lock_irqsave(&n->lock, fl);
	n->thr_recalc = false;						/* 1 */
	if (n->pending) {						/* 2 */
		if (motive == AC_NOISE_THRESHOLD)
			n->thr_recalc = true;
		spin_unlock_irqrestore(&n->lock, fl);
		return;
	}
	n->pending |= motive;						/* 3 */
	if (motive == AC_NOISE_PERIODIC)
		n->chan = ac->chanspec & 0xff;
	n->req_turn = ac->temp.phy_wd;					/* 4 */
	n->req_j = jiffies;
	n->req_gen = ac->crs.gen;	/* pass 5: tune of the request */
	n->req_cs = ac->chanspec;
	n->req++;
	spin_unlock_irqrestore(&n->lock, fl);
	n->txall0 = brcms_ac_read_shm(ac, AC_M_TXALLFRM);		/* B2 */
	for (c = 0; c < AC_NCHAIN; c++) {				/* 5 */
		brcms_ac_write_shm(ac, AC_M_PWRIND(c), 0);
		brcms_ac_write_shm(ac, AC_M_PWRIND(c) + 2, 0);
	}
	bcma_set32(ac->core, AC_D11_MACCOMMAND, AC_MCMD_BG_NOISE);
}

/* §3.5, in step 5 of the PHY watchdog: a request of more than 5 turns ago */
void brcms_ac_noise_watchdog(struct brcms_ac *ac)
{
	struct brcms_ac_noise *n = &ac->noise;
	unsigned long fl;

	spin_lock_irqsave(&n->lock, fl);
	if (n->pending && ac->temp.phy_wd - n->req_turn > AC_NOISE_GIVE_UP) {
		n->pending = 0;
		n->dropped++;
	}
	spin_unlock_irqrestore(&n->lock, fl);
}

/* §3.5, at the interrupt (bit 18), from the interrupt thread */
void brcms_ac_noise_irq(struct brcms_ac *ac)
{
	struct brcms_ac_noise *n = &ac->noise;
	u32 pwr[AC_NCHAIN], sum = 0, cmd, ms;
	s8 dbm[AC_NCHAIN], noise = AC_NOISE_FLOOR;
	u16 aux, w314, txall;
	bool missed, crs, log;
	unsigned long fl;
	u8 chan, motives;
	int c;

	aux = brcms_ac_read_shm(ac, AC_M_JSSI_AUX);			/* 1 */
	chan = aux & 0xff;
	for (c = 0; c < AC_NCHAIN; c++) {				/* 2 */
		pwr[c] = (u32)brcms_ac_read_shm(ac, AC_M_PWRIND(c) + 2) << 16 |
			 brcms_ac_read_shm(ac, AC_M_PWRIND(c));
		sum += pwr[c];
	}
	w314 = brcms_ac_read_shm(ac, AC_M_NOISE_314);
	txall = brcms_ac_read_shm(ac, AC_M_TXALLFRM);
	cmd = bcma_read32(ac->core, AC_D11_MACCOMMAND);

	missed = !sum;
	for (c = 0; c < AC_NCHAIN; c++) {				/* 3 */
		dbm[c] = AC_NOISE_FLOOR;
		if (!missed && pwr[c])
			dbm[c] = ac_noise_db(pwr[c] >> AC_NOISE_LOG2_UCODE) -
				 AC_NOISE_DB_OFFSET;
		if (dbm[c] > noise)					/* 5 */
			noise = dbm[c];
	}

	spin_lock_irqsave(&n->lock, fl);
	if (!n->pending) {	/* given up, or not asked by this driver */
		n->stale++;
		spin_unlock_irqrestore(&n->lock, fl);
		return;
	}
	motives = n->pending;
	ms = jiffies_to_msecs(jiffies - n->req_j);
	n->last_ms = ms;
	if (ms > n->max_ms)
		n->max_ms = ms;
	n->done++;
	if (missed)
		n->missed++;
	/*
	 * 4: the carrier sense threshold calibration (clean-room spec 33, J8 pass 5).
	 * Counted always; with ac_crs_cal=1 the values by chain are kept for
	 * step 9 of the next turn of the PHY watchdog (brcms_ac_crs_turn).
	 */
	crs = motives == AC_NOISE_THRESHOLD || n->thr_recalc;
	if (crs) {
		n->would_crs++;
		n->crs_s.ready = true;
		n->crs_s.missed = missed;
		n->crs_s.gen = n->req_gen;
		n->crs_s.cs = n->req_cs;
		memcpy(n->crs_s.pwr, pwr, sizeof(n->crs_s.pwr));
		memcpy(n->crs_s.dbm, dbm, sizeof(n->crs_s.dbm));
	}
	n->thr_recalc = false;
	memcpy(n->pwr, pwr, sizeof(n->pwr));
	memcpy(n->dbm, dbm, sizeof(n->dbm));
	for (c = 0; c < AC_NCHAIN; c++)					/* 5 */
		n->hist[c][n->hist_i] = dbm[c];
	n->hist_i = (n->hist_i + 1) % AC_NOISE_HIST;
	n->noise = noise;
	n->got_chan = chan;
	n->txall_d = txall - n->txall0;
	if (n->txall_d)
		n->txall_moved++;
	if (motives & AC_NOISE_PERIODIC) {				/* 6 */
		if (chan == n->chan) {
			n->mon[n->mon_i] = noise;
			n->mon_i = (n->mon_i + 1) % AC_NOISE_MON_HIST;
		} else {
			n->other_chan++;
		}
	}
	n->pending = 0;		/* periodic, external, threshold: bits down */
	log = ac_noise_log || n->logged < 3;
	if (log)
		n->logged++;
	spin_unlock_irqrestore(&n->lock, fl);

	if (log)
		ac_info(ac, "J8-28b-B: noise measurement %u done %u ms after the request (motives %x): channel %u in 0x08C (%04x; current %u), command bit 4 %u; powers %u %u %u, /512 %u %u %u; noise %d %d %d dBm, %d dBm kept%s; 0x314 %04x; txallfrm +%u (B2: 0 without emission)%s\n",
			n->done, ms, motives, chan, aux, ac->chanspec & 0xff,
			!!(cmd & AC_MCMD_BG_NOISE), pwr[0], pwr[1], pwr[2],
			pwr[0] >> AC_NOISE_LOG2_UCODE,
			pwr[1] >> AC_NOISE_LOG2_UCODE,
			pwr[2] >> AC_NOISE_LOG2_UCODE, dbm[0], dbm[1], dbm[2],
			noise, missed ? " (MISSED: all powers 0)" : "", w314,
			(u16)(txall - n->txall0),
			!crs ? "" : brcms_ac_crs_on() ?
			"; handed to the carrier sense threshold calibration (clean-room spec 33)" :
			"; carrier sense threshold calibration NOT RUN (ac_crs_cal=0)");
}

/* debugfs: lines of the thermal file, mutex held */
void brcms_ac_noise_show(struct brcms_ac *ac, struct seq_file *s)
{
	struct brcms_ac_noise *n = &ac->noise;
	unsigned long fl;
	s8 mon[AC_NOISE_MON_HIST];
	int i;

	spin_lock_irqsave(&n->lock, fl);
	seq_printf(s, "noise (28b, read only): %s; requests %u, done %u, missed %u, given up after 5 turns %u, stale interrupts %u, other channel %u; pending %x; last %u ms (max %u); powers %u %u %u; noise %d %d %d dBm, kept %d dBm, channel %u; txallfrm moved during %u measurements; measurements for the threshold calibration %u (%s; see the crs file)\n",
		   ac_noise ? "on" : "OFF (ac_noise=0)", n->req, n->done,
		   n->missed, n->dropped, n->stale, n->other_chan, n->pending,
		   n->last_ms, n->max_ms, n->pwr[0], n->pwr[1], n->pwr[2],
		   n->dbm[0], n->dbm[1], n->dbm[2], n->noise, n->got_chan,
		   n->txall_moved, n->would_crs,
		   brcms_ac_crs_on() ? "calibration on" : "NOT RUN, ac_crs_cal=0");
	for (i = 0; i < AC_NOISE_MON_HIST; i++)
		mon[i] = n->mon[(n->mon_i + i) % AC_NOISE_MON_HIST];
	spin_unlock_irqrestore(&n->lock, fl);
	seq_printf(s, "noise of the periodic follow-up, oldest first: %d %d %d %d %d %d %d %d dBm\n",
		   mon[0], mon[1], mon[2], mon[3], mon[4], mon[5], mon[6],
		   mon[7]);
}
