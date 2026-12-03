// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: listen-only channels 52 to 64 and 100 to 140 of the
 * 5 GHz radio, to let the radar detector listen to real radars, in
 * reception only.
 *
 * Specifications of the a1470 project (clean room):
 *  - project decision:
 *    no emission at all on 52 to 140 (no frame, beacon, acknowledgement or
 *    calibration tone), nothing signalled to cfg80211, no DFS capability;
 *  - clean-room spec 36 §5 (silence: points 1, 4, 5, 6);
 *  - clean-room spec 15b §3.7 (silence of a channel,
 *    order of the six FIFOs), §4.2 (counters of the microcode);
 *  - clean-room spec 19 §4.4 (counters of the probe
 *    responses of the microcode, line J6-19-D15).
 *
 * Off by default (ac_radar_listen=0): the channel list stays 36 to 48 and
 * nothing here runs.
 *
 * First barrier, in the declaration (ac_mac80211.c): the listen-only
 * channels carry IEEE80211_CHAN_NO_IR and IEEE80211_CHAN_RADAR, and no
 * width of radar detection is announced (no interface combination at all).
 *
 * Second barrier, here, independent of the first: as long as the radio is
 * tuned outside 36 to 48 (ac->ls.on),
 *  - the silence of clean-room spec 36 §5 point 1 is posted right after the tune of
 *    the PHY and the power limits, MAC still suspended (point 4), and again
 *    at the end of each MAC init: six FIFOs suspended (1, 3, 0, 2, 4, 5),
 *    entry 63 at the zero address with attributes 0, flag "muted" up,
 *    maccontrol with MCTL_INFRA and without MCTL_AP;
 *  - every path that may emit asks brcms_ac_listen_refuse() itself and
 *    refuses (ac_listen_rule.c): frames of mac80211, interfaces other than
 *    monitor, BSS start, idle measurement, power loop, IQ calibrations, J5
 *    test, test frames of ac_pwrtest;
 *  - proof of the silence: the counters of the microcode (all frames,
 *    RTS, CTS, acknowledgements, host frames, beacons, probe responses sent
 *    and failed) and the frames posted by the host are taken at the silence
 *    and read at each watchdog turn, with entry 63, MCTL_AP and the suspend
 *    bits. Any advance or change is an alert: SAFETY line, detector
 *    stopped, radio back on 36, listening refused until the module is
 *    reloaded.
 * The way back to 36 to 48 lifts the silence by clean-room spec 36 §5 point 5 (FIFOs
 * resumed in the same order, own address with attributes 0x8008 in entry
 * 63, flag down, maccontrol as the mode wants), without the calibration
 * that follows it in the original (project decision).
 */

#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/etherdevice.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <net/mac80211.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define r32(ac, a)		bcma_read32((ac)->core, a)

static bool ac_radar_listen;
module_param(ac_radar_listen, bool, 0444);
MODULE_PARM_DESC(ac_radar_listen,
		 "AC cores, 5 GHz radio: announce the channels 52 to 64 and 100 to 140 as listen-only (NO_IR and RADAR, no radar detection width), monitor alone; the driver keeps them silent and proves it (J9 pass 8); 0 = channels 36 to 48 only");

static uint ac_listen_stat_s = 30;
module_param(ac_listen_stat_s, uint, 0644);
MODULE_PARM_DESC(ac_listen_stat_s,
		 "AC cores, with ac_radar_listen=1: seconds between two J9-LS-SILENT lines on a listen-only channel (the proof is checked every second); the first 10 s after the silence; 0 = only at the silence and when it is lifted");

#define AC_LS_AMT_MAC		63
#define AC_LS_ATTR_MAC		0x8008
#define AC_LS_IDLE_WAIT_MS	200
#define AC_LS_CS36		(AC_CS_BAND_5G | AC_CS_BW_20 | 36)

/* Counters of the microcode (clean-room spec 15b §4.2, clean-room spec 19 §4.4), SHM bytes */
static const u16 ac_ls_cnt[AC_LS_NCNT] = {
	0x0e0, 0x0e2, 0x0e4, 0x0e6, 0x0e8, 0x0ea, 0x14a, 0x148,
};

static const char *const ac_ls_cnt_name[AC_LS_NCNT] = {
	"txallfrm", "txrtsfrm", "txctsfrm", "txackfrm", "txdnlfrm",
	"txbcnfrm", "txcgprssuc", "txcgprsfail",
};

bool brcms_ac_listen_param(void)
{
	return ac_radar_listen;
}

/* A listen-only 20 MHz channel this radio may announce and tune now */
bool brcms_ac_listen_chan(struct brcms_ac *ac, unsigned int ch)
{
	return ac_radar_listen && !ac->band_2g && !ac->ls.dead &&
	       brcms_ac_ls_chan(ch);
}

static void ac_ls_state(struct brcms_ac *ac, struct brcms_ac_ls_state *s,
			u16 target)
{
	s->param = ac_radar_listen && !ac->band_2g;
	/* the chanspec asked by mac80211 counts too (interface, BSS) */
	s->on = READ_ONCE(ac->ls.on) || READ_ONCE(ac->ls.muted) ||
		brcms_ac_ls_cs(READ_ONCE(ac->cur_cs));
	s->dead = ac->ls.dead;
	s->cs = READ_ONCE(ac->chanspec);
	s->target = target;
	s->vif = !!ac->vif;
	s->idle = true;
}

/*
 * Any path that may emit, any context: NULL if it may go on. A refusal is
 * counted, and logged once per path until the module is reloaded.
 */
const char *brcms_ac_listen_refuse(struct brcms_ac *ac, int path)
{
	struct brcms_ac_ls_state s;
	const char *why;

	ac_ls_state(ac, &s, 0);
	why = brcms_ac_ls_refuse(&s, path);
	if (!why)
		return NULL;
	if (path >= 0 && path < AC_LS_NPATH) {
		ac->ls.ref[path]++;
		if (!(ac->ls.ref_logged & BIT(path))) {
			ac->ls.ref_logged |= BIT(path);
			ac_warn(ac, "J9-LS: %s REFUSED on chanspec %04x: %s (counted, logged once)\n",
				brcms_ac_ls_path_name[path], s.cs, why);
		}
	}
	return why;
}

/* Transmit path of mac80211, atomic: true if the frame is to be dropped */
bool brcms_ac_listen_tx_drop(struct brcms_ac *ac)
{
	if (!brcms_ac_listen_refuse(ac, AC_LS_FRAME))
		return false;
	ac->ls.drop++;
	return true;
}

/*
 * ac_op_config, mutex held, before a tune to cs: NULL if the tune may go
 * on. For a listen-only chanspec the state "on" is set first (the transmit
 * path refuses from now), then the rings are given up to 200 ms to empty;
 * still posted frames refuse the tune and put "on" back as it was.
 */
const char *brcms_ac_listen_tune_begin(struct brcms_ac *ac, u16 cs)
{
	struct brcms_ac_ls *ls = &ac->ls;
	struct brcms_ac_ls_state s;
	const char *why;
	bool was = ls->on;
	int t;

	if (!brcms_ac_ls_cs(cs))
		return NULL;
	ac_ls_state(ac, &s, cs);
	why = brcms_ac_ls_refuse(&s, AC_LS_TUNE);
	if (!why) {
		/* under txlock: brcms_ac_xmit checks it there before posting */
		spin_lock_bh(&ac->txlock);
		WRITE_ONCE(ls->on, true);
		spin_unlock_bh(&ac->txlock);
		for (t = 0; ac->hw_up && t < AC_LS_IDLE_WAIT_MS / 5 &&
		     !brcms_ac_tx_idle(ac); t++)
			msleep(5);
		s.idle = !ac->hw_up || brcms_ac_tx_idle(ac);
		why = brcms_ac_ls_refuse(&s, AC_LS_TUNE);
		if (why)
			WRITE_ONCE(ls->on, was);
	}
	if (why) {
		ls->ref[AC_LS_TUNE]++;
		ac_err(ac, "J9-LS: tune to the listen-only chanspec %04x REFUSED: %s\n",
		       cs, why);
	}
	return why;
}

/* ac_op_start, mutex held, before the init: the state of the asked channel */
void brcms_ac_listen_start(struct brcms_ac *ac)
{
	ac->ls.muted = false;
	WRITE_ONCE(ac->ls.on, brcms_ac_ls_cs(ac->cur_cs));
}

/* The counters of the proof, against the silence; true when all silent */
static bool ac_ls_read(struct brcms_ac *ac)
{
	struct brcms_ac_ls *ls = &ac->ls;
	bool ok = true;
	int k;

	for (k = 0; k < AC_LS_NCNT; k++) {
		ls->d[k] = brcms_ac_read_shm(ac, ac_ls_cnt[k]) - ls->c0[k];
		if (ls->d[k])
			ok = false;
	}
	ls->dtx = ac->st.tx - ls->tx0;
	brcms_ac_amt_read(ac, AC_LS_AMT_MAC, &ls->w63[0], &ls->w63[1]);
	ls->mctl = r32(ac, AC_D11_MACCONTROL);
	ls->se = brcms_ac_tx_fifo_se(ac);
	ls->checks++;
	return ok && !ls->dtx && !ls->w63[0] && !ls->w63[1] &&
	       !(ls->mctl & AC_MCTL_AP) && ls->se == BIT(AC_TX_NFIFOS) - 1;
}

static void ac_ls_line(struct brcms_ac *ac, const char *when, bool ok)
{
	struct brcms_ac_ls *ls = &ac->ls;
	char c[200];
	int k, o = 0;

	for (k = 0; k < AC_LS_NCNT; k++)
		o += scnprintf(c + o, sizeof(c) - o, "%s%s +%u",
			       k ? ", " : "", ac_ls_cnt_name[k], ls->d[k]);
	ls->lines++;
	dev_printk(ok ? KERN_INFO : KERN_ERR, &ac->core->dev,
		   "J9-LS-SILENT: %s: chanspec %04x, %lu s since the silence: %s; host frames posted +%u, frames of mac80211 dropped %u; entry 63 %08x %08x, maccontrol %08x (MCTL_AP %u), FIFOs with the suspend bit %02x (want 3f): %s\n",
		   when, ls->cs, (jiffies - ls->t_j) / HZ, c, ls->dtx, ls->drop,
		   ls->w63[0], ls->w63[1], ls->mctl, !!(ls->mctl & AC_MCTL_AP),
		   ls->se, ok ? "silent" : "NOT SILENT");
}

/* Why the proof failed, into ls->alert_why */
static void ac_ls_why(struct brcms_ac *ac)
{
	struct brcms_ac_ls *ls = &ac->ls;
	int k;

	for (k = 0; k < AC_LS_NCNT; k++)
		if (ls->d[k]) {
			snprintf(ls->alert_why, sizeof(ls->alert_why),
				 "counter %s of the microcode moved by %u",
				 ac_ls_cnt_name[k], ls->d[k]);
			return;
		}
	snprintf(ls->alert_why, sizeof(ls->alert_why), "%s",
		 ls->dtx ? "host frames were posted" :
		 ls->w63[0] || ls->w63[1] ? "entry 63 no longer empty" :
		 ls->mctl & AC_MCTL_AP ? "MCTL_AP set again" :
		 "a FIFO lost its suspend bit");
}

/*
 * Clean-room spec 36 §5 point 1, MAC suspended by the caller, mutex held: the silence
 * is posted on a listen-only chanspec (point 4: right after the tune of the
 * PHY and the power limits; again at the end of a MAC init). A tune from
 * one listen-only chanspec to another checks the proof first, then takes
 * it again from here.
 */
void brcms_ac_listen_enter(struct brcms_ac *ac, const char *why)
{
	static const u8 zero[ETH_ALEN];
	struct brcms_ac_ls *ls = &ac->ls;
	u32 w0, w1;
	int k;

	if (!brcms_ac_ls_cs(ac->chanspec) || !ac->clk)
		return;
	WRITE_ONCE(ls->on, true);
	ls->enters++;
	if (ls->muted) {
		bool ok = ac_ls_read(ac);

		ac_ls_line(ac, "before a tune to another listen-only chanspec", ok);
		if (!ok && !ls->alert) {
			ac_ls_why(ac);
			ls->alert = true;	/* acted on at the next turn */
		}
	}
	/* 1: six FIFOs suspended, in the order 1, 3, 0, 2, 4, 5 */
	ls->susp = brcms_ac_tx_fifo_suspend(ac, true, &ls->chn);
	/* 2: zero address, attributes 0, in entry 63 */
	brcms_ac_amt_write(ac, AC_LS_AMT_MAC, zero, 0);
	/* 3: flag "muted" up: the calibrations refuse (clean-room spec 36 §5 point 3) */
	ls->muted = true;
	/* 4: MCTL_INFRA forced, MCTL_AP at 0 */
	brcms_ac_mctrl(ac, AC_MCTL_INFRA | AC_MCTL_AP, AC_MCTL_INFRA);

	ls->cs = ac->chanspec;
	ls->t_j = jiffies;
	ls->t_wd = ac->wd_ticks;
	for (k = 0; k < AC_LS_NCNT; k++)
		ls->c0[k] = brcms_ac_read_shm(ac, ac_ls_cnt[k]);
	ls->tx0 = ac->st.tx;
	memset(ls->d, 0, sizeof(ls->d));
	ls->dtx = 0;
	ls->mutes++;
	brcms_ac_amt_read(ac, AC_LS_AMT_MAC, &w0, &w1);
	ls->w63[0] = w0;
	ls->w63[1] = w1;
	ls->mctl = r32(ac, AC_D11_MACCONTROL);
	ls->se = brcms_ac_tx_fifo_se(ac);
	ac_info(ac, "J9-LS: silence posted on the listen-only chanspec %04x (%s): FIFOs suspended %02x (want 3f, chnstatus %08x), entry 63 %08x %08x (want 0 0), maccontrol %08x (MCTL_INFRA %u, MCTL_AP %u): %s; proof taken from here: %s %u, %s %u, %s %u, %s %u, %s %u, %s %u, %s %u, %s %u, host frames %u\n",
		ls->cs, why, ls->susp, ls->chn, w0, w1, ls->mctl,
		!!(ls->mctl & AC_MCTL_INFRA), !!(ls->mctl & AC_MCTL_AP),
		ls->susp == BIT(AC_TX_NFIFOS) - 1 && !w0 && !w1 &&
		!(ls->mctl & AC_MCTL_AP) ? "posted" : "NOT ALL AS WANTED",
		ac_ls_cnt_name[0], ls->c0[0], ac_ls_cnt_name[1], ls->c0[1],
		ac_ls_cnt_name[2], ls->c0[2], ac_ls_cnt_name[3], ls->c0[3],
		ac_ls_cnt_name[4], ls->c0[4], ac_ls_cnt_name[5], ls->c0[5],
		ac_ls_cnt_name[6], ls->c0[6], ac_ls_cnt_name[7], ls->c0[7],
		ls->tx0);
	if (ls->susp != BIT(AC_TX_NFIFOS) - 1 || w0 || w1 ||
	    (ls->mctl & AC_MCTL_AP)) {
		if (!ls->alert)
			snprintf(ls->alert_why, sizeof(ls->alert_why),
				 "silence not posted as wanted (FIFOs %02x, entry 63 %08x %08x, maccontrol %08x)",
				 ls->susp, w0, w1, ls->mctl);
		ls->alert = true;
	}
}

/*
 * Clean-room spec 36 §5 point 5 without the calibration that follows it, MAC
 * suspended by the caller, mutex held: the tune went to a chanspec that is
 * not listen-only; the proof is read a last time, then the silence is
 * lifted and the state "on" cleared.
 */
void brcms_ac_listen_leave(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_ls *ls = &ac->ls;
	const u8 *addr;
	bool ok;

	if (brcms_ac_ls_cs(ac->chanspec) || (!ls->on && !ls->muted))
		return;
	if (ls->muted && ac->clk) {
		ok = ac_ls_read(ac);
		ac_ls_line(ac, "silence lifted", ok);
		if (!ok) {
			ac_ls_why(ac);
			ac_err(ac, "J9-LS-SAFETY: SAFETY: the silence on chanspec %04x was NOT kept (%s): listen-only channels refused until the module is reloaded\n",
			       ls->cs, ls->alert_why);
			ls->dead = true;
			brcms_ac_radar_halt(ac, "silence not kept");
		}
		brcms_ac_tx_fifo_suspend(ac, false, NULL);	/* 1, 3, 0, 2, 4, 5 */
		addr = ac->vif ? ac->vif->addr : ac->hw->wiphy->perm_addr;
		if (!ac->tx_blocked)
			brcms_ac_amt_write(ac, AC_LS_AMT_MAC, addr,
					   AC_LS_ATTR_MAC);
		ls->muted = false;
		brcms_ac_apply_mode(ac);	/* maccontrol as the mode wants */
		ls->unmutes++;
		ac_info(ac, "J9-LS: silence lifted (%s) on chanspec %04x: FIFOs resumed (suspend bits now %02x), entry 63 %s, maccontrol %08x; no calibration follows (project decision)\n",
			why, ac->chanspec, brcms_ac_tx_fifo_se(ac),
			ac->tx_blocked ? "left empty (emission blocked)" :
			"own address, attributes 8008", r32(ac, AC_D11_MACCONTROL));
	}
	ls->alert = false;
	WRITE_ONCE(ls->on, false);
}

/*
 * End of a MAC init (ac_hw_init, before the MAC is enabled): the core was
 * reset, the silence is gone; posted again on a listen-only chanspec
 * (clean-room spec 36 §5 point 4, "à la fin de l'init du MAC").
 */
void brcms_ac_listen_hw_init(struct brcms_ac *ac)
{
	ac->ls.muted = false;
	if (brcms_ac_ls_cs(ac->chanspec))
		brcms_ac_listen_enter(ac, "end of the MAC init");
	else
		WRITE_ONCE(ac->ls.on, brcms_ac_ls_cs(ac->cur_cs));
}

/* Core put into reset (ac_hw_down): no silence held by the hardware */
void brcms_ac_listen_down(struct brcms_ac *ac)
{
	ac->ls.muted = false;
}

/*
 * The alert (project decision: SAFETY line, detector stopped, radio back on
 * 36, listening refused until the reload). Mutex held, from the watchdog.
 */
static void ac_ls_alert(struct brcms_ac *ac)
{
	struct brcms_ac_ls *ls = &ac->ls;
	int ret;

	ls->dead = true;
	ls->alert = false;
	ac_err(ac, "J9-LS-SAFETY: SAFETY: silence on the listen-only chanspec %04x NOT proven (%s), %lu s after it: radar detector stopped, radio back on channel 36, listen-only channels refused until the module is reloaded\n",
	       ls->cs, ls->alert_why, (jiffies - ls->t_j) / HZ);
	brcms_ac_radar_halt(ac, "SAFETY of the listen-only channels");
	ac->cur_chan = 36;
	WRITE_ONCE(ac->cur_cs, AC_LS_CS36);
	ret = brcms_ac_set_chanspec(ac, AC_LS_CS36);
	ac_err(ac, "J9-LS-SAFETY: tune to channel 36 %s (chanspec now %04x, silence %s)\n",
	       ret ? "FAILED" : "done", ac->chanspec,
	       ls->muted ? "STILL POSTED" : "lifted");
}

/* Watchdog, every second, mutex held: the proof */
void brcms_ac_listen_turn(struct brcms_ac *ac)
{
	struct brcms_ac_ls *ls = &ac->ls;
	uint every = READ_ONCE(ac_listen_stat_s);
	unsigned int n;
	bool ok;

	if (!ls->muted || !ac->hw_up || !ac->clk)
		return;
	ok = ac_ls_read(ac);
	if (!ok && !ls->alert) {
		ac_ls_why(ac);
		ls->alert = true;
	}
	n = ac->wd_ticks - ls->t_wd;
	if (!ok || ls->alert || n == 10 || (every && n > 10 && !(n % every)))
		ac_ls_line(ac, ls->alert ? "ALERT" : "periodic", ok);
	if (ls->alert)
		ac_ls_alert(ac);
}

/* ---------------------------------------------------------------------- */
/* debugfs: /sys/kernel/debug/ieee80211/phyN/a1470/listen                  */
/* ---------------------------------------------------------------------- */

static int ac_ls_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	struct brcms_ac_ls *ls = &ac->ls;
	int k;

	mutex_lock(&ac->mtx);
	seq_printf(s, "listen-only channels (ac_radar_listen=%u): %s; state %s, silence %s%s; chanspec now %04x, asked %04x\n",
		   ac_radar_listen, ac->band_2g ? "not on this radio" :
		   "52 to 64 and 100 to 140, NO_IR and RADAR, monitor alone",
		   ls->on ? "LISTEN-ONLY (no emission)" : "normal",
		   ls->muted ? "POSTED" : "not posted",
		   ls->dead ? "; REFUSED until the reload (SAFETY)" : "",
		   ac->chanspec, ac->cur_cs);
	seq_printf(s, "silences %u, lifted %u, tunes into a listen-only chanspec %u; checks %u, SILENT lines %u; frames of mac80211 dropped %u\n",
		   ls->mutes, ls->unmutes, ls->enters, ls->checks, ls->lines,
		   ls->drop);
	seq_puts(s, "refusals:");
	for (k = 0; k < AC_LS_NPATH; k++)
		seq_printf(s, "%s %s %u", k ? "," : "", brcms_ac_ls_path_name[k],
			   ls->ref[k]);
	seq_puts(s, "\n");
	if (ls->muted) {
		seq_printf(s, "proof on chanspec %04x since %lu s:", ls->cs,
			   (jiffies - ls->t_j) / HZ);
		for (k = 0; k < AC_LS_NCNT; k++)
			seq_printf(s, " %s +%u", ac_ls_cnt_name[k], ls->d[k]);
		seq_printf(s, "; host +%u; entry 63 %08x %08x; maccontrol %08x; suspend bits %02x (at the silence %02x, chnstatus %08x)\n",
			   ls->dtx, ls->w63[0], ls->w63[1], ls->mctl, ls->se,
			   ls->susp, ls->chn);
	}
	if (ls->dead)
		seq_printf(s, "alert: %s\n", ls->alert_why);
	mutex_unlock(&ac->mtx);
	return 0;
}

static int ac_ls_open(struct inode *inode, struct file *f)
{
	return single_open(f, ac_ls_show, inode->i_private);
}

static const struct file_operations ac_ls_fops = {
	.owner = THIS_MODULE,
	.open = ac_ls_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

void brcms_ac_listen_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	if (IS_ERR_OR_NULL(dir) || ac->band_2g || !ac_radar_listen)
		return;
	debugfs_create_file("listen", 0400, dir, ac, &ac_ls_fops);
}
