// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: radar detector of the AC-PHY rev 1, reception only.
 *
 * Specifications of the a1470 project (clean room):
 *  - clean-room spec 36: §1 (registers and words), §2.1
 *    (when), §2.2 (arming), §2.3 (stop), §3.1 to §3.3 (scan every 150 ms,
 *    emptying of the queue, format of a pulse), §4.1 and §4.2 (tables,
 *    extracted on the board by a1470-fwcutter format 7), §8 (assertions R1
 *    to R10; R11 is not in this pass);
 *  - clean-room spec 06 §3.8 and §3.9 step 6 (moment of the
 *    arming, carrier search hold);
 *  - clean-room spec 05 §3.6 (host flags).
 *
 * Pass 2 (clean-room spec 36 §6): each decoded pulse of an
 * armed detector goes to the ETSI pattern detector ported from Linux
 * (ac_dfs.c): instant and duration in us, chirp false (no ETSI type of the
 * table needs it), no level (the chip gives none: nothing is passed). What
 * it would conclude is logged and counted (J9-36-D lines, per channel and
 * width), never signalled: no cfg80211_radar_event, no DFS capability, the
 * channel list is unchanged. No pulse is filtered out before it.
 *
 * Pass 3 (clean-room spec 36b, way (a) of clean-room spec 36b §7):
 *  - the lot is decoded first, then sorted, by up to four detectors fed in
 *    parallel on the same listening: "raw" (every pulse, as in pass 2) and
 *    "filtered" (rules P0 to P8 of clean-room spec 36b §2.2 first, ac_radar_filt.c,
 *    ac_radar_filter=1), each "continuous" (as in pass 2) and, with
 *    ac_radar_lot=1, "lot" (state of the detector dropped at each lot of
 *    150 ms, clean-room spec 36b §2.1 and §7 point 4);
 *  - each detector has its own guard G1 (clean-room spec 36b §4): a conclusion is only
 *    a candidate; it is kept ("WOULD be reported") only if a candidate of
 *    the same detector came less than 120 s before; the first candidate is
 *    always dropped. G2 (rank in a burst of the original sorting) is not
 *    ported: the detector of Linux has no bursts;
 *  - mode "Europe" (clean-room spec 36b §5, F8): bits 1:0 of the flags byte of the
 *    5 GHz base limit set of "EU"/45 (ac_clm=1); unless they read 1,
 *    nothing is sorted (pulses decoded and counted only);
 *  - F1 to F4 and F7 counted per chanspec, in steps of 50 ns.
 * Still nothing signalled: no cfg80211_radar_event, no DFS capability, the
 * channel list is unchanged.
 *
 * Pass 3b (time of a lot; the night of 23/11
 * saw one lot of 481 ms against 0.67 ms on average):
 *  - time of the decoding, of the filter, of each detector and of the whole
 *    lot, measured apart; for the slowest lot of each: its rank since the
 *    arming, its raw and filtered pulses and, for a detector, its work units
 *    (ac_dfs.c "steps") and the most sequences of each type during the lot
 *    (J9-36-W lines and debugfs);
 *  - a budget per detector and per lot (ac_radar_budget_us, 5 ms by
 *    default): past it, the detector at work leaves the lot between two
 *    pulses, its whole state is dropped (nothing of the lot is left half
 *    in it), it is counted ("over budget", J9-36-B) and starts again at the
 *    next lot; G1 is not touched;
 *  - the lines of this file go to a buffer and are printed by a work of
 *    their own, outside the lock of the driver [DÉDUIT: the console of the
 *    board is ttyS0 at 115200 bauds, written at once by printk with
 *    PREEMPT_NONE, about 90 us a character: the 24 J9-36-P lines of the
 *    first lot cost about half a second under the lock]. The time of each
 *    batch is measured. ac_radar_log_inline=1 prints at once, as before, to
 *    check that cause.
 *
 * Pass 8 (listen-only channels 52 to 140,
 * ac_listen.c): matter to recognise a real radar, analysed off line:
 *  - counters of every chanspec seen (32 kept), the periodic lines giving
 *    the chanspec in service only (ac_radar_log_all_cs=1: all, as before);
 *  - a journal of the bursts (ac_radar_burst.c, debugfs a1470/radar_bursts,
 *    256 kept): the filtered pulses (ac_radar_burst_raw=1: the raw ones)
 *    cut where the gap exceeds 75 ms (clean-room spec 36b §2.4, here across the lots;
 *    ac_radar_burst_gap_ms), kept from ac_radar_burst_min pulses: time,
 *    pulses, duration median and extremes, three most frequent gaps
 *    (grouped within 6.4 us, clean-room spec 36b §6 point 3), range of the modulation
 *    indicator, time since the previous burst of the chanspec;
 *  - the raw pulses of the last 8 lots where a detector concluded, with
 *    the lot before (debugfs a1470/radar_cand), the detectors that
 *    concluded, and what each rule P0 to P8 removed in that lot; per
 *    chanspec, the candidate lots by the set of detectors that concluded
 *    (a raw candidate the filtered or lot detectors missed is counted) and
 *    the pulses removed by rule in those lots (J9-36c-C lines);
 *  - brcms_ac_radar_halt(): the detector stops (SAFETY of ac_listen.c).
 * Still nothing signalled to cfg80211.
 *
 * Off by default (ac_radar=0): nothing is loaded, read or written, and the
 * PHY init is the one of the previous passes. With ac_radar=1 the detector
 * is armed at each PHY init on the 5 GHz radio, as the original does; the
 * queue is emptied every 150 ms on any 5 GHz channel (the original scans on
 * radar channels only: here the channels are 36 to 48, where the PHY arms
 * the same way, §2.1 point 6), and the pulses are decoded, counted and
 * logged. No pattern sorting, no radar event to cfg80211, no DFS capability:
 * the list of channels announced to mac80211 is unchanged.
 *
 * Radio safety: nothing here transmits. The writes are the detector
 * registers of §2.2, the word 0x66 of the shared memory and bit 13 of the
 * first host flag word, all at the moments of the original (after the
 * carrier search hold is left, never during it: reserve of §2.1 point 5 on
 * 0x2ED and 0x2F1).
 *
 * The values of the tables (§4.1, §4.2) are never put in the log: only
 * whether a register reads back the value of the file.
 */

#include <linux/debugfs.h>
#include <linux/firmware.h>
#include <linux/ktime.h>
#include <linux/math64.h>
#include <linux/mm.h>
#include <linux/module.h>
#include <linux/seq_file.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/string.h>
#include <linux/uaccess.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include "ac.h"
#include "ac_dfs.h"
#include "ac_radar_filt.h"
#include "ac_radar_burst.h"

static __printf(2, 3) void ac_radar_say(struct brcms_ac *ac,
					const char *fmt, ...);

/* Pass 3b: the information lines go through the buffer (ac_radar_say) */
#define ac_info(ac, fmt, ...) ac_radar_say(ac, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define rd(ac, a)		brcms_ac_phy_read(ac, a)
#define wr(ac, a, v)		brcms_ac_phy_write(ac, a, v)

static bool ac_radar;
module_param(ac_radar, bool, 0444);
MODULE_PARM_DESC(ac_radar,
		 "AC cores: radar detector of the PHY armed at each PHY init in 5 GHz, queue emptied every 150 ms, pulses counted and logged (clean-room spec 36, reception only; no DFS)");

static bool ac_radar_retune;
module_param(ac_radar_retune, bool, 0444);
MODULE_PARM_DESC(ac_radar_retune,
		 "AC cores, with ac_radar=1: arm again at each tune in 5 GHz (clean-room spec 36 §2.1 point 5, deviation from the original); 0 = at the PHY init only");

static bool ac_radar_drain = true;
module_param(ac_radar_drain, bool, 0644);
MODULE_PARM_DESC(ac_radar_drain,
		 "AC cores, with ac_radar=1: read the pulses out of the queue (0x253); 0 = read the fill level 0x251 only (R6)");

static bool ac_radar_purge;
module_param(ac_radar_purge, bool, 0644);
MODULE_PARM_DESC(ac_radar_purge,
		 "AC cores, with ac_radar=1: when the fill level reads above 512, read the queue out anyway and drop it (question 2 of clean-room spec 36 §9); 0 = nothing read, as the original");

static uint ac_radar_log = 24;
module_param(ac_radar_log, uint, 0644);
MODULE_PARM_DESC(ac_radar_log,
		 "AC cores, with ac_radar=1: pulses still to log one per line (J9-36-P); counted down, may be set again");

static bool ac_radar_sort = true;
module_param(ac_radar_sort, bool, 0644);
MODULE_PARM_DESC(ac_radar_sort,
		 "AC cores, with ac_radar=1: give the pulses of the armed detector to the ETSI pattern detector (ported from Linux), log and count what it would report, never signalled (J9 pass 2); 0 = decode only");

static uint ac_radar_stat_s = 30;
module_param(ac_radar_stat_s, uint, 0644);
MODULE_PARM_DESC(ac_radar_stat_s,
		 "AC cores, with ac_radar=1: seconds between two series of summary lines (J9-36-S, -R8, -F, -W), the first at 10 s; 0 = only the first");

static uint ac_radar_dlog = 50;
module_param(ac_radar_dlog, uint, 0644);
MODULE_PARM_DESC(ac_radar_dlog,
		 "AC cores, with ac_radar=1: detections still to log one per line (J9-36-D); counted down, may be set again (all are counted)");

static uint ac_radar_seq_max = 512;
module_param(ac_radar_seq_max, uint, 0444);
MODULE_PARM_DESC(ac_radar_seq_max,
		 "AC cores, with ac_radar=1: sequences kept per ETSI type by the pattern detector (a full store resets that type, as an allocation failure of the original; counted)");

static bool ac_radar_filter = true;
module_param(ac_radar_filter, bool, 0444);
MODULE_PARM_DESC(ac_radar_filter,
		 "AC cores, with ac_radar=1: a second detector fed with the pulses left by the rules P0 to P8 of clean-room spec 36b, beside the raw one (J9 pass 3); 0 = the raw one only, as in pass 2");

static bool ac_radar_lot;
module_param(ac_radar_lot, bool, 0444);
MODULE_PARM_DESC(ac_radar_lot,
		 "AC cores, with ac_radar=1: also detectors whose state is dropped at each lot of 150 ms (clean-room spec 36b §7 point 4), beside the continuous ones, on the same listening; 0 = continuous only");

static uint ac_radar_budget_us = 5000;
module_param(ac_radar_budget_us, uint, 0644);
MODULE_PARM_DESC(ac_radar_budget_us,
		 "AC cores, with ac_radar=1: time budget of each pattern detector for one lot, in us; past it the detector leaves the lot, its state is dropped and it starts again at the next lot (counted, J9-36-B); 0 = no budget (J9 pass 3b)");

static bool ac_radar_log_inline;
module_param(ac_radar_log_inline, bool, 0644);
MODULE_PARM_DESC(ac_radar_log_inline,
		 "AC cores, with ac_radar=1: print the radar lines at once, under the lock of the driver, as before pass 3b; 0 = through a buffer printed by a work of its own, outside the lock (J9 pass 3b)");

/* Pass 8: bursts and candidate lots */
static uint ac_radar_burst_min = 5;
module_param(ac_radar_burst_min, uint, 0644);
MODULE_PARM_DESC(ac_radar_burst_min,
		 "AC cores, with ac_radar=1: pulses for a burst to enter the journal (debugfs radar_bursts), at least 2 (J9 pass 8)");

static uint ac_radar_burst_gap_ms = 75;
module_param(ac_radar_burst_gap_ms, uint, 0644);
MODULE_PARM_DESC(ac_radar_burst_gap_ms,
		 "AC cores, with ac_radar=1: a new burst of the journal when two pulses are further apart, in ms (clean-room spec 36b §2.4: 75), 1 to 1000");

static bool ac_radar_burst_raw;
module_param(ac_radar_burst_raw, bool, 0644);
MODULE_PARM_DESC(ac_radar_burst_raw,
		 "AC cores, with ac_radar=1: the journal of the bursts takes the raw pulses; 0 = those left by P0 to P8 (default)");

static uint ac_radar_blog = 20;
module_param(ac_radar_blog, uint, 0644);
MODULE_PARM_DESC(ac_radar_blog,
		 "AC cores, with ac_radar=1: bursts still to log one per line (J9-36-J); counted down, may be set again (all are journalled)");

static bool ac_radar_log_all_cs;
module_param(ac_radar_log_all_cs, bool, 0644);
MODULE_PARM_DESC(ac_radar_log_all_cs,
		 "AC cores, with ac_radar=1: the periodic lines give every chanspec seen; 0 = the chanspec in service only (debugfs radar gives all)");

#define AC_FW_DIR		"brcm/a1470/"
#define AC_RADAR_SCAN_MS	150		/* §3.1 point 1 */
#define AC_RADAR_FILL		0x251		/* bits 9:0, words */
#define AC_RADAR_FIFO		0x253
#define AC_RADAR_FILL_MAX	512		/* §3.2 step 3 */
#define AC_RADAR_TH0		0x255
#define AC_RADAR_TH1		0x256
#define AC_M_RADAR		0x066		/* M_RADAR_REG (§1.2) */
#define AC_MHF1_RADAR		0x2000		/* host flags word 1 bit 13 */
#define AC_RADAR_TH1_VAL	0x30		/* §2.2 step 1 */
#define AC_RADAR_RING		256		/* pulses kept for R8 and debugfs */
#define AC_RADAR_SHOW		32
#define AC_RADAR_BCN		2048000ULL	/* 102.4 ms in 50 ns steps (R8) */
#define AC_RADAR_WIN		2000		/* +-100 us around it */
#define AC_RADAR_CTRL		20000		/* control window, 1 ms further */
#define AC_RADAR_NBIN		20		/* bins of 10 us */
#define AC_RADAR_NDUR		10

#define AC_RW_N			5
#define AC_RF_N			3

#define AC_RADAR_SAT		508		/* highest fill seen (pass 1) */
#define AC_RADAR_GAP_S		10		/* no pulse for so long: new base */
#define AC_RADAR_NCS		32		/* chanspecs with their counters */
#define AC_RADAR_NBJ		256		/* bursts journalled (pass 8) */
#define AC_RADAR_NCAND		8		/* candidate lots kept (pass 8) */
#define AC_RADAR_LOTP		(AC_RADAR_FILL_MAX / 4)
#define AC_RADAR_NHIT		16
#define AC_RADAR_LINE		900		/* one line of the log, pass 3 */
#define AC_RADAR_LOGBUF		(32 * 1024)	/* lines waiting to be printed */
#define AC_RADAR_BLINES		20		/* J9-36-B lines at most */

/* §2.2 step 2, in the order of writing; §2.2 step 8 */
static const u16 ac_radar_wregs[AC_RW_N] = { 0x25b, 0x261, 0x262, 0x263, 0x250 };
static const u16 ac_radar_fregs[AC_RF_N] = { 0x25c, 0x260, 0x264 };

/* R1: every register the arming writes, in address order */
static const u16 ac_radar_r1[16] = {
	0x250, 0x255, 0x256, 0x259, 0x25b, 0x25c, 0x25d, 0x25f,
	0x260, 0x261, 0x262, 0x263, 0x264, 0x2ed, 0x2f1, 0x2f5,
};

/* Duration bins, in us: upper bounds (the last one is "at the ceiling") */
static const u16 ac_radar_dur_ub[AC_RADAR_NDUR - 1] = {
	1, 2, 5, 10, 20, 50, 100, 200, 400,
};

struct brcms_ac_radar_pulse {
	u64 t;			/* instant, 50 ns steps, extended (§3.3) */
	u16 w[4];		/* words A, B, C, D as read */
	u16 dur;		/* duration, 50 ns steps */
	s16 fm;			/* modulation indicator, -256 to 255 */
	u16 cs;
	u16 gen;		/* tune generation of the lot */
	bool flag;		/* host flag bit 13 at 1 when read */
};

/* Pass 3: the detectors fed in parallel (ways) */
enum {
	AC_RV_RAW,		/* every pulse, state kept (pass 2) */
	AC_RV_FILT,		/* after P0 to P8, state kept */
	AC_RV_RAW_LOT,		/* every pulse, state dropped at each lot */
	AC_RV_FILT_LOT,		/* after P0 to P8, state dropped at each lot */
	AC_RV_N
};

static const char *const ac_rv_name[AC_RV_N] = {
	"raw", "filtered", "raw, lot", "filtered, lot",
};

struct brcms_ac_radar_way {
	struct brcms_ac_dfs *dfs;	/* NULL: way not in service */
	struct brcms_ac_rf_guard g;	/* G1 of clean-room spec 36b §4 */
	u64 given;
	u32 over;		/* lots left over the budget (pass 3b) */
	u64 over_pulses;	/* pulses of those lots not given */
};

/* Pass 3b: the stages of a lot, timed apart */
enum {
	AC_RT_DECODE,		/* decoding of the words, counters */
	AC_RT_FILTER,		/* P0 to P8 and F1 to F4, F7 */
	AC_RT_WAY,		/* one per way: AC_RT_WAY + v */
	AC_RT_LOT = AC_RT_WAY + AC_RV_N,	/* the whole lot */
	AC_RT_N
};

static const char *const ac_rt_name[AC_RT_N] = {
	"decoding", "filter P0..P8", "raw detector", "filtered detector",
	"raw, lot detector", "filtered, lot detector", "whole lot",
};

struct brcms_ac_radar_tm {
	u64 ns;			/* in all */
	u32 n;			/* lots timed */
	u32 max_ns;
	/* the slowest lot of this stage */
	u32 lot;		/* number of the lot (lots read) */
	u32 rank;		/* lots read since the last arming */
	u64 boot_s;
	u16 raw, filt;		/* pulses of the lot, raw and left by P0..P8 */
	u16 given, todo;	/* detector: pulses given, of so many */
	u64 steps;		/* detector: work units of that lot */
	u32 peak[AC_DFS_NTYPES];	/* detector: most sequences per type */
	/* detectors: work in all, and the lot with the most work */
	u64 steps_all, steps_max;
	u32 steps_max_ns;
};

/* Pass 3b: lines waiting to be printed outside the lock */
struct brcms_ac_radar_log {
	spinlock_t lock;
	char *buf, *spare;
	size_t len;
	struct work_struct work;
	u32 lines, dropped, batches, batch_lines_max;
	u64 ns;
	u32 ns_max;
};

/* Counters of one way on one chanspec */
struct brcms_ac_radar_wcs {
	u64 given;
	u32 det[AC_DFS_NTYPES];		/* candidates by type */
	u32 det_total;			/* candidates */
	u32 kept;			/* passed G1 */
};

/* Counters of one chanspec (channel and width), passes 2 and 3 */
struct brcms_ac_radar_cs {
	u16 cs;			/* 0: the slot of the others (table full) */
	u32 scans;
	u32 lots, lots_drop;
	u32 lots_sat;		/* fill at 508 or more */
	u32 lots_flag;		/* bits 15:10 of 0x251 not zero */
	u32 lots_over;		/* fill above 512: nothing read */
	u64 pulses;
	struct brcms_ac_radar_wcs w[AC_RV_N];
	struct brcms_ac_rf_stats rf;	/* F1 to F4, F7 */
	/* pass 8: lots with a candidate, by the set of ways that concluded */
	u32 cand_lots, cand_mask[1 << AC_RV_N];
	u32 raw_not_filt;	/* a raw way concluded, no filtered one */
	u32 cont_not_lot;	/* raw concluded, raw by lot did not (lot on) */
	u64 cand_removed[AC_RF_NRULE];	/* by P0..P8 in those lots */
	u32 bursts;		/* bursts journalled */
	u64 last_burst_ms;
};

/* Pass 8: one lot where a detector concluded, with the lot before */
struct brcms_ac_radar_cand {
	u64 boot_ms;
	u16 cs;
	u32 lot;		/* lots read */
	u8 ways;		/* ways that concluded in this lot */
	u8 type[AC_RV_N];
	u16 pri[AC_RV_N];
	u16 n, n_prev;		/* raw pulses of the lot, of the lot before */
	u16 nf;			/* left by P0..P8 (0 without the filter) */
	u32 removed[AC_RF_NRULE];
	struct brcms_ac_rf_pulse p[AC_RADAR_LOTP], prev[AC_RADAR_LOTP];
};

struct brcms_ac_radar_hit {
	u64 boot_s;		/* seconds since boot */
	u64 us;			/* instant given to the detector */
	u16 cs;
	u8 way;
	bool kept;		/* passed G1 */
	struct brcms_ac_dfs_hit h;
};

struct brcms_ac_radar {
	struct brcms_ac *ac;
	struct delayed_work work;
	unsigned long next;

	/* tables (§4.1, §4.2): [low, high][20, 40, 80 MHz][register] */
	bool tables;
	u16 wv[2][3][AC_RW_N];
	u16 fv[AC_RF_N];

	/* arming */
	bool regs_set;		/* §2.2 written since the last PHY init */
	bool armed;		/* host flag bit 13 at 1 */
	u16 arm_cs;		/* chanspec the thresholds were chosen for */
	u16 t0;			/* threshold 0 written */
	u32 arms, arm_bad, arm_refused, tunes_kept, tune_lines;
	bool r10_logged;

	/* scan (§3.2) */
	u32 tune_gen;		/* PHY inits, tunes and armings: lot dropped */
	u32 scan_gen;
	bool ext_valid;
	u64 ext;		/* native instant, extended */
	u32 last_raw;
	u32 scans, nosusp, lots, lots_tune, lots_over, lots_small, lots_purged;
	u32 fill_odd, fill_cap, fill_max, after_max, lot_max;
	u16 fills[16], afters[16];
	u8 fi;
	u64 pulses, pulses_noflag;
	u32 disorder;		/* instants not increasing inside a lot */
	u32 dur_hist[AC_RADAR_NDUR];
	u32 fm_hist[5];		/* < -128, -128..-17, -16..16, 17..128, > 128 */
	s16 fm_min, fm_max;
	bool fm_seen;

	/* R8, by width: pairs at 51.2, 102.4, 204.8 ms, control window */
	u32 pair[3][3];
	u32 pair_ctrl[3];
	u32 bin[3][AC_RADAR_NBIN];

	/* summary lines */
	u64 pulses_turn;
	u32 scans_turn;

	/* pass 2: ETSI pattern detector (ac_dfs.c); pass 3: four ways */
	struct brcms_ac_radar_way way[AC_RV_N];
	struct brcms_ac_dfs *dfs;	/* way[AC_RV_RAW].dfs */
	int mode;		/* flags byte of the country (clean-room spec 36b §5), -1 */
	bool europe;		/* bits 1:0 at 1: sorting allowed */
	u16 dfs_cs;		/* chanspec of the detectors' state */
	unsigned long last_pulse_j;
	u64 given, nogive_disarmed, nogive_off, nogive_mode, width_capped;
	u32 base_tune, base_gap, base_cs;
	u64 sort_ns;
	u32 sort_ns_max;
	/* pass 3b */
	u32 lots_arm;		/* lots read since the last arming */
	struct brcms_ac_radar_tm tm[AC_RT_N];
	u32 b_lines;
	struct brcms_ac_radar_log lg;
	struct brcms_ac_radar_cs cst[AC_RADAR_NCS];
	struct brcms_ac_radar_cs cst_other;
	struct brcms_ac_radar_hit hits[AC_RADAR_NHIT];
	u32 hit_n;

	struct brcms_ac_radar_pulse ring[AC_RADAR_RING];
	u32 ring_n;
	u16 ring_i;
	u16 buf[AC_RADAR_FILL_MAX];

	/* pass 3: the decoded lot, then the copy the filter works on */
	struct brcms_ac_rf_pulse lot[AC_RADAR_FILL_MAX / 4];
	struct brcms_ac_rf_pulse flot[AC_RADAR_FILL_MAX / 4];
	int lot_n;
	bool lot_flag;

	/* pass 8 */
	bool halted;		/* SAFETY of ac_listen.c: no more scan */
	struct brcms_ac_rb rb;	/* bursts in progress */
	u16 rb_cs;		/* chanspec of the pulses held */
	u64 rb_open_ms;		/* boot time of the scan that opened it */
	u32 rb_quiet_ms;	/* scans without a pulse since the last one */
	struct brcms_ac_rb_rec bj[AC_RADAR_NBJ];
	u32 bj_n;
	struct brcms_ac_radar_cand *cand;	/* AC_RADAR_NCAND, kvzalloc */
	u32 cand_n;
	u8 lot_ways;		/* ways that concluded in the lot at work */
	u8 lot_type[AC_RV_N];
	u16 lot_pri[AC_RV_N];
	u32 lot_removed[AC_RF_NRULE];
	int lot_nf;
	struct brcms_ac_rf_pulse plot[AC_RADAR_LOTP];	/* the lot before */
	int plot_n;
};

/* ---------------------------------------------------------------------- */
/* Lines printed outside the lock (pass 3b)                                */
/* ---------------------------------------------------------------------- */

/*
 * One line (ending with a new line) into the buffer, any context of the
 * driver; printed later by ac_radar_log_work. At once if the buffer is
 * missing or with ac_radar_log_inline=1. A line that does not fit is
 * dropped and counted.
 */
static void ac_radar_say(struct brcms_ac *ac, const char *fmt, ...)
{
	struct brcms_ac_radar *r = ac->radar;
	struct brcms_ac_radar_log *lg;
	va_list args;
	size_t room;
	int n;

	if (!r || !r->lg.buf || READ_ONCE(ac_radar_log_inline)) {
		struct va_format vaf;

		va_start(args, fmt);
		vaf.fmt = fmt;
		vaf.va = &args;
		dev_info(&ac->core->dev, "%pV", &vaf);
		va_end(args);
		return;
	}
	lg = &r->lg;
	spin_lock(&lg->lock);
	room = AC_RADAR_LOGBUF - lg->len;
	va_start(args, fmt);
	n = vsnprintf(lg->buf + lg->len, room, fmt, args);
	va_end(args);
	if (n < 0 || (size_t)n >= room)
		lg->dropped++;		/* the length is not moved */
	else
		lg->len += n;
	spin_unlock(&lg->lock);
	queue_work(system_long_wq, &lg->work);
}

/* The buffer is swapped under its lock, then printed line by line */
static void ac_radar_log_work(struct work_struct *w)
{
	struct brcms_ac_radar_log *lg = container_of(w, struct brcms_ac_radar_log,
						     work);
	struct brcms_ac_radar *r = container_of(lg, struct brcms_ac_radar, lg);
	struct device *dev = &r->ac->core->dev;
	char *b, *p, *e;
	size_t len;
	u32 lines = 0, dt;
	u64 t0;

	spin_lock(&lg->lock);
	b = lg->buf;
	lg->buf = lg->spare;
	lg->spare = b;
	len = lg->len;
	lg->len = 0;
	spin_unlock(&lg->lock);
	if (!len)
		return;
	t0 = ktime_get_ns();
	for (p = b; p < b + len; p = e + 1) {
		e = memchr(p, '\n', b + len - p);
		if (!e)
			e = b + len;
		dev_info(dev, "%.*s\n", (int)(e - p), p);
		lines++;
		cond_resched();
	}
	dt = min_t(u64, ktime_get_ns() - t0, U32_MAX);
	spin_lock(&lg->lock);
	lg->lines += lines;
	lg->batches++;
	lg->ns += dt;
	if (dt > lg->ns_max) {
		lg->ns_max = dt;
		lg->batch_lines_max = lines;
	}
	spin_unlock(&lg->lock);
}

static void ac_radar_log_init(struct brcms_ac_radar *r)
{
	spin_lock_init(&r->lg.lock);
	INIT_WORK(&r->lg.work, ac_radar_log_work);
	r->lg.buf = kvmalloc(AC_RADAR_LOGBUF, GFP_KERNEL);
	r->lg.spare = kvmalloc(AC_RADAR_LOGBUF, GFP_KERNEL);
	if (!r->lg.buf || !r->lg.spare) {
		kvfree(r->lg.buf);
		kvfree(r->lg.spare);
		r->lg.buf = r->lg.spare = NULL;	/* lines printed at once */
	}
}

/* Release: what is left is printed now (the work no longer runs) */
static void ac_radar_log_free(struct brcms_ac_radar *r)
{
	cancel_work_sync(&r->lg.work);
	if (r->lg.buf)
		ac_radar_log_work(&r->lg.work);
	kvfree(r->lg.buf);
	kvfree(r->lg.spare);
	r->lg.buf = r->lg.spare = NULL;
}

/* State of every detector dropped (new channel, new time base) */
static void ac_radar_reset_ways(struct brcms_ac_radar *r)
{
	int v;

	for (v = 0; v < AC_RV_N; v++)
		if (r->way[v].dfs)
			brcms_ac_dfs_reset(r->way[v].dfs);
}

/* Counters of a chanspec: a free slot at the first sight, else "others" */
static struct brcms_ac_radar_cs *ac_radar_cs(struct brcms_ac_radar *r, u16 cs)
{
	int k;

	for (k = 0; k < AC_RADAR_NCS; k++) {
		if (r->cst[k].cs == cs)
			return &r->cst[k];
		if (!r->cst[k].cs) {
			r->cst[k].cs = cs;
			return &r->cst[k];
		}
	}
	return &r->cst_other;
}

static void ac_radar_work(struct work_struct *w);

static int ac_radar_wk(u16 cs)
{
	return clamp_t(int, brcms_ac_cs_bw(cs) - AC_BW_20, 0, 2);
}

/* §2.2 step 1: "low" sub-band below channel 71 (centre channel) */
static int ac_radar_hi(u16 cs)
{
	return AC_CS_CHAN(cs) >= 71;
}

/* ---------------------------------------------------------------------- */
/* Tables (§4.1, §4.2), a1470-fwcutter format 7                            */
/* ---------------------------------------------------------------------- */

/*
 * One file: n triplets of 16-bit words "0x4000, register, value", the
 * registers in the order of the spec; zero padding to a multiple of 4
 * accepted.
 */
static int ac_radar_file(struct brcms_ac *ac, const char *name,
			 const u16 *regs, int n, u16 *v)
{
	const struct firmware *fw;
	size_t i, sz = 6 * n;
	int ret, k;

	ret = firmware_request_nowarn(&fw, name, &ac->core->dev);
	if (ret) {
		ac_err(ac, "J9-36: %s missing (%d) (run a1470-fwcutter, format 7)\n",
		       name, ret);
		return ret;
	}
	ret = -EINVAL;
	if (fw->size != sz && fw->size != round_up(sz, 4)) {
		ac_err(ac, "J9-36: %s: %zu bytes, expected %zu\n", name,
		       fw->size, sz);
		goto out;
	}
	for (i = sz; i < fw->size; i++)
		if (fw->data[i]) {
			ac_err(ac, "J9-36: %s: padding not zero\n", name);
			goto out;
		}
	for (k = 0; k < n; k++) {
		u16 m = get_unaligned_le16(fw->data + 6 * k);
		u16 r = get_unaligned_le16(fw->data + 6 * k + 2);

		if (m != 0x4000 || r != regs[k]) {
			ac_err(ac, "J9-36: %s: entry %d is %04x %04x, expected 4000 %04x\n",
			       name, k, m, r, regs[k]);
			goto out;
		}
		v[k] = get_unaligned_le16(fw->data + 6 * k + 4);
	}
	ret = 0;
out:
	release_firmware(fw);
	return ret;
}

/* Facts of form of §4.1, logged (never a refusal) */
static void ac_radar_form(struct brcms_ac *ac)
{
	struct brcms_ac_radar *r = ac->radar;
	bool same261 = true, grows = true, lohi = true;
	int s, b, k;

	for (s = 0; s < 2; s++)
		for (b = 0; b < 3; b++) {
			if (r->wv[s][b][1] != r->wv[0][0][1])
				same261 = false;
			if (memcmp(r->wv[0][b], r->wv[1][b], sizeof(r->wv[0][b])))
				lohi = false;
			for (k = 0; k < AC_RW_N; k++)
				if (k != 1 && b && r->wv[s][b][k] < r->wv[s][b - 1][k])
					grows = false;
		}
	ac_info(ac, "J9-36-R4: tables loaded (5 files of width, 1 fixed): 0x261 the same in the six lists: %s; the four others not decreasing with the width: %s; low and high lists equal at each width: %s\n",
		same261 ? "yes" : "NO", grows ? "yes" : "NO",
		lohi ? "yes" : "NO (each sub-band uses its own)");
}

/*
 * Pass 3: mode of the country (clean-room spec 36b §5, F8), then the detectors of the
 * ways asked (ac_radar_filter, ac_radar_lot).
 */
static void ac_radar_ways(struct brcms_ac *ac)
{
	struct brcms_ac_radar *r = ac->radar;
	u32 seq = max_t(uint, ac_radar_seq_max, 16);
	const char *why = NULL;
	unsigned int set;
	int v;

	r->mode = brcms_ac_clm_radar_flags(ac, &why, &set);
	if (r->mode < 0)
		ac_err(ac, "J9-36b-F8: flags byte of the 5 GHz base set of \"EU\"/45 NOT read (%s): mode \"Europe\" not established, pulses decoded and counted, NOT sorted (load with ac_clm=1)\n",
		       why);
	else
		ac_info(ac, "J9-36b-F8: \"EU\"/45, 5 GHz base limit set %u: flags byte %02x, bits 1:0 = %u (1 Europe, 2 United States, 0 none; 1 expected), bit 2 = %u: %s\n",
			set, r->mode, r->mode & 3, !!(r->mode & 4),
			(r->mode & 3) == 1 ?
			"mode \"Europe\", sorting allowed" :
			"NOT \"Europe\": pulses decoded and counted, NOT sorted");
	r->europe = r->mode >= 0 && (r->mode & 3) == 1;

	for (v = 0; v < AC_RV_N; v++) {
		if ((v == AC_RV_FILT || v == AC_RV_FILT_LOT) && !ac_radar_filter)
			continue;
		if ((v == AC_RV_RAW_LOT || v == AC_RV_FILT_LOT) && !ac_radar_lot)
			continue;
		r->way[v].dfs = brcms_ac_dfs_create(seq);
		if (!r->way[v].dfs) {
			ac_err(ac, "J9-36: no memory for the ETSI pattern detector \"%s\": that way is off\n",
			       ac_rv_name[v]);
			continue;
		}
	}
	r->dfs = r->way[AC_RV_RAW].dfs;
	ac_info(ac, "J9-36: ETSI pattern detector (port of the Linux one, ac_dfs.c): %u types, %u sequences per type; sort %s (ac_radar_sort); ways: raw %s, filtered by P0..P8 (clean-room spec 36b) %s, raw by lot %s, filtered by lot %s; guard G1 (120 s, first candidate dropped) behind each; what they conclude is logged and counted, NEVER signalled (no radar event, no DFS capability)\n",
		AC_DFS_NTYPES, seq, ac_radar_sort ? "on" : "off",
		r->way[0].dfs ? "on" : "OFF", r->way[1].dfs ? "on" : "off",
		r->way[2].dfs ? "on" : "off", r->way[3].dfs ? "on" : "off");
}

void brcms_ac_radar_load(struct brcms_ac *ac)
{
	static const char *const sub[2] = { "lo", "hi" };
	struct brcms_ac_radar *r;
	char name[48];
	int s, b, ret = 0;

	if (!ac_radar)
		return;
	/* pass 8: 32 chanspecs, the journal of the bursts: kvzalloc */
	r = kvzalloc(sizeof(*r), GFP_KERNEL);
	if (!r) {
		ac_err(ac, "J9-36: no memory: detector closed\n");
		return;
	}
	r->cand = kvcalloc(AC_RADAR_NCAND, sizeof(*r->cand), GFP_KERNEL);
	brcms_ac_rb_init(&r->rb, (u64)clamp_t(uint, ac_radar_burst_gap_ms, 1,
					      1000) * 20000, ac_radar_burst_min);
	r->ac = ac;
	ac_radar_log_init(r);
	ac->radar = r;
	INIT_DELAYED_WORK(&r->work, ac_radar_work);
	if (ac->band_2g) {
		ac_info(ac, "J9-36: 2.4 GHz radio: nothing loaded, the detector is never armed (clean-room spec 36 §2.1 point 3)\n");
		return;
	}
	for (s = 0; s < 2 && !ret; s++)
		for (b = 0; b < 3 && !ret; b++) {
			snprintf(name, sizeof(name), AC_FW_DIR "radar-%s-%u.bin",
				 sub[s], 20 << b);
			ret = ac_radar_file(ac, name, ac_radar_wregs, AC_RW_N,
					    r->wv[s][b]);
		}
	if (!ret)
		ret = ac_radar_file(ac, AC_FW_DIR "radar-fixed.bin",
				    ac_radar_fregs, AC_RF_N, r->fv);
	r->tables = !ret;
	if (!r->tables) {
		ac_err(ac, "J9-36: tables missing or malformed: detector NOT armed\n");
		return;
	}
	ac_radar_form(ac);
	ac_radar_ways(ac);
	ac_info(ac, "J9-36: detector open (ac_radar=1): armed at each PHY init in 5 GHz%s; queue read every %u ms%s; budget of each detector for a lot %u us%s; lines of the radar %s\n",
		ac_radar_retune ? " and at each tune (ac_radar_retune=1)" : "",
		AC_RADAR_SCAN_MS, ac_radar_drain ? "" :
		" (fill level only: ac_radar_drain=0)", ac_radar_budget_us,
		ac_radar_budget_us ? "" : " (none)",
		!r->lg.buf ? "printed at once (NO memory for the buffer)" :
		ac_radar_log_inline ? "printed at once (ac_radar_log_inline=1)" :
		"printed outside the lock (pass 3b)");
}

void brcms_ac_radar_release(struct brcms_ac *ac)
{
	int v;

	if (ac->radar) {
		for (v = 0; v < AC_RV_N; v++)
			brcms_ac_dfs_destroy(ac->radar->way[v].dfs);
		ac_radar_log_free(ac->radar);
		kvfree(ac->radar->cand);
	}
	kvfree(ac->radar);
	ac->radar = NULL;
}

/* ---------------------------------------------------------------------- */
/* Arming (§2.2) and stop (§2.3)                                           */
/* ---------------------------------------------------------------------- */

static void ac_radar_hf(struct brcms_ac *ac, bool on)
{
	if (on)
		ac->host_flags[0] |= AC_MHF1_RADAR;
	else
		ac->host_flags[0] &= ~AC_MHF1_RADAR;
	brcms_ac_write_shm(ac, AC_M_HOST_FLAGS1, ac->host_flags[0]);
}

/*
 * §2.2, mutex held, MAC suspended by the caller, carrier search hold left.
 * Logs R2 (and R3 by the channel), R4 and R5. Returns false if nothing was
 * written.
 */
static bool ac_radar_arm(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_radar *r = ac->radar;
	u16 cs = ac->chanspec, t0, b[4], a[4], th[2], v[AC_RW_N], f[AC_RF_N];
	u16 r259, r25d, r25f, shm, hf;
	int wk, hi, k, bad = 0, wbad = 0, fbad = 0;
	bool r5;

	if (!r || !r->tables || !cs || !AC_CS_IS_5G(cs) || r->halted)
		return false;
	if (ac->cs_hold) {
		r->arm_refused++;
		ac_err(ac, "J9-36: %s: carrier search hold in progress (depth %d): NOT armed (reserve of clean-room spec 36 §2.1 point 5)\n",
		       why, ac->cs_hold);
		return false;
	}
	wk = ac_radar_wk(cs);
	hi = ac_radar_hi(cs);
	t0 = !hi ? 0x6b8 : (wk == 2 ? 0x6b0 : 0x6ac);			/* 1 */

	for (k = 0; k < 4; k++)		/* 0x2ED, 0x2F1, 0x2F5, 0x2F9 before */
		b[k] = rd(ac, 0x2ed + 4 * k);
	for (k = 0; k < AC_RW_N; k++)					/* 2 */
		wr(ac, ac_radar_wregs[k], r->wv[hi][wk][k]);
	wr(ac, AC_RADAR_TH0, t0);					/* 3 */
	wr(ac, AC_RADAR_TH1, AC_RADAR_TH1_VAL);
	wr(ac, 0x25d, 0);						/* 4 */
	wr(ac, 0x2ed, 0x1e);						/* 5 */
	wr(ac, 0x2f1, 0x1e);
	wr(ac, 0x259, 0x7f09);						/* 6 */
	wr(ac, 0x25f, 0x5f88);
	brcms_ac_write_shm(ac, AC_M_RADAR, AC_RADAR_TH1_VAL);		/* 7 */
	for (k = 0; k < AC_RF_N; k++)					/* 8 */
		wr(ac, ac_radar_fregs[k], r->fv[k]);
	ac_radar_hf(ac, true);						/* 9 */

	/* read-backs */
	th[0] = rd(ac, AC_RADAR_TH0);
	th[1] = rd(ac, AC_RADAR_TH1);
	r25d = rd(ac, 0x25d);
	r259 = rd(ac, 0x259);
	r25f = rd(ac, 0x25f);
	for (k = 0; k < 4; k++)
		a[k] = rd(ac, 0x2ed + 4 * k);
	shm = brcms_ac_read_shm(ac, AC_M_RADAR);
	hf = brcms_ac_read_shm(ac, AC_M_HOST_FLAGS1);
	for (k = 0; k < AC_RW_N; k++) {
		v[k] = rd(ac, ac_radar_wregs[k]);
		if (v[k] != r->wv[hi][wk][k])
			wbad |= BIT(k);
	}
	for (k = 0; k < AC_RF_N; k++) {
		f[k] = rd(ac, ac_radar_fregs[k]);
		if (f[k] != r->fv[k])
			fbad |= BIT(k);
	}
	bad = (th[0] != t0) + (th[1] != AC_RADAR_TH1_VAL) + (r25d != 0) +
	      (r259 != 0x7f09) + (r25f != 0x5f88) + (a[0] != 0x1e) +
	      (a[1] != 0x1e) + (shm != AC_RADAR_TH1_VAL) +
	      !(hf & AC_MHF1_RADAR) + !!wbad + !!fbad;
	r5 = a[2] == b[2] && a[3] == b[3] && (b[0] & BIT(4)) &&
	     (b[1] & BIT(4)) && (a[0] & BIT(4)) && (a[1] & BIT(4));

	r->regs_set = true;
	r->armed = true;
	r->arm_cs = cs;
	r->t0 = t0;
	r->arms++;
	r->lots_arm = 0;	/* rank of a lot since the arming (pass 3b) */
	if (bad)
		r->arm_bad++;
	r->tune_gen++;		/* the next lot holds pulses of before */

	ac_info(ac, "J9-36-R2: armed (%s, arming %u) on chanspec %04x (channel %u, %s sub-band, %u MHz): 0x255 %04x (want %04x) 0x256 %04x (want 0030) 0x25d %04x 0x259 %04x 0x25f %04x; SHM 0x66 %04x, host flags 1 %04x (bit 13 %u): %s\n",
		why, r->arms, cs, AC_CS_CHAN(cs), hi ? "high" : "low", 20 << wk,
		th[0], t0, th[1], r25d, r259, r25f, shm, hf,
		!!(hf & AC_MHF1_RADAR), bad ? "MISMATCH" : "read back");
	ac_info(ac, "J9-36-R4: the five width registers (0x25b 0x261 0x262 0x263 0x250) read the %u MHz file: %s (mask of the differing ones %02x); the three fixed ones (0x25c 0x260 0x264): %s (mask %x)\n",
		20 << wk, wbad ? "NO" : "yes", wbad, fbad ? "NO" : "yes", fbad);
	ac_info(ac, "J9-36-R5: 0x2ed %04x -> %04x, 0x2f1 %04x -> %04x, 0x2f5 %04x -> %04x, 0x2f9 %04x -> %04x: %s\n",
		b[0], a[0], b[1], a[1], b[2], a[2], b[3], a[3],
		r5 ? "0x2f5/0x2f9 unchanged, bit 4 at 1 before and after" :
		"NOT AS EXPECTED");
	return true;
}

/* Clean-room spec 36 §2.1 point 2: step 6.6 of the PHY init (clean-room spec 06 §3.9) */
void brcms_ac_radar_phy_init(struct brcms_ac *ac)
{
	struct brcms_ac_radar *r = ac->radar;
	u16 v[ARRAY_SIZE(ac_radar_r1)];
	int k;

	if (!r)
		return;
	r->regs_set = false;
	r->armed = false;
	r->tune_gen++;
	r->ext_valid = false;
	if (!ac->chanspec)
		return;
	if (!AC_CS_IS_5G(ac->chanspec)) {			/* §2.1 point 3 */
		if (!r->r10_logged)
			ac_info(ac, "J9-36-R10: 2.4 GHz (chanspec %04x): detector not armed; 0x255 %04x 0x256 %04x (values of the reset)\n",
				ac->chanspec, rd(ac, AC_RADAR_TH0),
				rd(ac, AC_RADAR_TH1));
		r->r10_logged = true;
		return;
	}
	/* R1: before any arming (width registers: values of clean-room spec 09/25) */
	for (k = 0; k < ARRAY_SIZE(ac_radar_r1); k++)
		v[k] = rd(ac, ac_radar_r1[k]);
	ac_info(ac, "J9-36-R1: PHY init on chanspec %04x, before the arming: 0x250 %04x 0x255 %04x 0x256 %04x 0x259 %04x 0x25b %04x 0x25c %04x 0x25d %04x 0x25f %04x 0x260 %04x 0x261 %04x 0x262 %04x 0x263 %04x 0x264 %04x 0x2ed %04x 0x2f1 %04x 0x2f5 %04x 0x2f9 %04x\n",
		ac->chanspec, v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7],
		v[8], v[9], v[10], v[11], v[12], v[13], v[14], v[15],
		rd(ac, 0x2f9));
	ac_radar_arm(ac, "PHY init");
}

/*
 * After the PHY sequence of a tune (clean-room spec 09 §2.2 step 17, hold left), MAC
 * suspended by brcms_ac_set_chanspec. Clean-room spec 36 §2.1 point 4 (the original
 * does not arm again) or point 5 (ac_radar_retune=1).
 */
void brcms_ac_radar_tune(struct brcms_ac *ac, u16 prev)
{
	struct brcms_ac_radar *r = ac->radar;
	u16 cs = ac->chanspec, v[AC_RW_N];
	int wk, hi, k, wbad = 0;

	if (!r || !r->tables)
		return;
	r->tune_gen++;
	r->ext_valid = false;
	if (!AC_CS_IS_5G(cs) || !r->regs_set)
		return;
	if (ac_radar_retune) {
		ac_radar_arm(ac, "tune");
		return;
	}
	r->tunes_kept++;
	if (r->tune_lines >= 20)
		return;
	r->tune_lines++;
	wk = ac_radar_wk(cs);
	hi = ac_radar_hi(cs);
	for (k = 0; k < AC_RW_N; k++) {
		v[k] = rd(ac, ac_radar_wregs[k]);
		if (v[k] != r->wv[hi][wk][k])
			wbad |= BIT(k);
	}
	ac_info(ac, "J9-36-T: tune %04x -> %04x: detector NOT armed again (ac_radar_retune=0, clean-room spec 36 §2.1 point 4): thresholds of %04x (0x255 %04x, %s for this channel); width registers read the %u MHz file: %s (mask %02x); 0x2ed %04x 0x2f1 %04x; flag %u\n",
		prev, cs, r->arm_cs, rd(ac, AC_RADAR_TH0),
		rd(ac, AC_RADAR_TH0) == (!hi ? 0x6b8 : wk == 2 ? 0x6b0 : 0x6ac) ?
		"right" : "NOT the one", 20 << wk, wbad ? "NO" : "yes", wbad,
		rd(ac, 0x2ed), rd(ac, 0x2f1), r->armed);
}

/* §2.3, mutex held; R9 read-back */
static void ac_radar_disarm(struct brcms_ac *ac)
{
	struct brcms_ac_radar *r = ac->radar;
	u16 hf;

	ac_radar_hf(ac, false);
	r->armed = false;
	hf = brcms_ac_read_shm(ac, AC_M_HOST_FLAGS1);
	ac_info(ac, "J9-36-R9: disarmed: host flags 1 %04x (bit 13 %u); 0x255 %04x 0x256 %04x 0x25d %04x 0x259 %04x 0x25f %04x 0x2ed %04x 0x2f1 %04x, SHM 0x66 %04x (registers left as they are, §2.3)\n",
		hf, !!(hf & AC_MHF1_RADAR), rd(ac, AC_RADAR_TH0),
		rd(ac, AC_RADAR_TH1), rd(ac, 0x25d), rd(ac, 0x259),
		rd(ac, 0x25f), rd(ac, 0x2ed), rd(ac, 0x2f1),
		brcms_ac_read_shm(ac, AC_M_RADAR));
}

/* ac_hw_down: the core goes into reset; nothing armed any more */
void brcms_ac_radar_down(struct brcms_ac *ac)
{
	if (!ac->radar)
		return;
	ac->radar->regs_set = false;
	ac->radar->armed = false;
}

/*
 * Pass 8, SAFETY of the listen-only channels (ac_listen.c), mutex held: the
 * detector is disarmed (§2.3) and never scans nor arms again until the
 * module is reloaded.
 */
void brcms_ac_radar_halt(struct brcms_ac *ac, const char *why)
{
	struct brcms_ac_radar *r = ac->radar;

	if (!r || r->halted)
		return;
	r->halted = true;
	if (r->armed && ac->clk) {
		brcms_ac_mac_suspend(ac);
		ac_radar_disarm(ac);
		brcms_ac_mac_enable(ac);
	}
	ac_err(ac, "J9-36: detector STOPPED (%s): no more scan nor arming until the module is reloaded\n",
	       why);
}

/* ---------------------------------------------------------------------- */
/* Scan (§3.1, §3.2) and decoding (§3.3)                                   */
/* ---------------------------------------------------------------------- */

static void ac_radar_pair(struct brcms_ac_radar *r,
			  const struct brcms_ac_radar_pulse *p, int wk)
{
	static const u64 tgt[3] = {
		AC_RADAR_BCN / 2, AC_RADAR_BCN, AC_RADAR_BCN * 2,
	};
	u32 n = min_t(u32, r->ring_n, AC_RADAR_RING), i;
	int j;

	for (i = 0; i < n; i++) {
		const struct brcms_ac_radar_pulse *q = &r->ring[i];
		u64 dt;

		if (q->gen != p->gen || q->cs != p->cs || q->t >= p->t)
			continue;
		dt = p->t - q->t;
		if (dt > 2 * AC_RADAR_BCN + AC_RADAR_WIN)
			continue;
		for (j = 0; j < 3; j++) {
			if (dt + AC_RADAR_WIN < tgt[j] || dt > tgt[j] + AC_RADAR_WIN)
				continue;
			r->pair[wk][j]++;
			if (j == 1)
				r->bin[wk][(u32)(dt + AC_RADAR_WIN - tgt[1]) *
					   AC_RADAR_NBIN / (2 * AC_RADAR_WIN + 1)]++;
		}
		if (dt + AC_RADAR_WIN >= AC_RADAR_BCN + AC_RADAR_CTRL &&
		    dt <= AC_RADAR_BCN + AC_RADAR_CTRL + AC_RADAR_WIN)
			r->pair_ctrl[wk]++;
	}
}

static void ac_radar_stats(struct brcms_ac_radar *r,
			   const struct brcms_ac_radar_pulse *p)
{
	u32 us = p->dur / 20;
	int k;

	for (k = 0; k < AC_RADAR_NDUR - 1; k++)
		if (us < ac_radar_dur_ub[k])
			break;
	r->dur_hist[k]++;
	if (p->fm < -128)
		r->fm_hist[0]++;
	else if (p->fm < -16)
		r->fm_hist[1]++;
	else if (p->fm <= 16)
		r->fm_hist[2]++;
	else if (p->fm <= 128)
		r->fm_hist[3]++;
	else
		r->fm_hist[4]++;
	if (!r->fm_seen || p->fm < r->fm_min)
		r->fm_min = p->fm;
	if (!r->fm_seen || p->fm > r->fm_max)
		r->fm_max = p->fm;
	r->fm_seen = true;
}

/* n events in so many scans of 150 ms: per hour, times 100 */
static u64 ac_radar_per_hour(u64 n, u32 scans)
{
	u64 ms = (u64)scans * AC_RADAR_SCAN_MS;

	return ms ? div64_u64(n * 360000000ULL, ms) : 0;
}

/* per second, times 100 */
static u64 ac_radar_per_s(u64 n, u32 scans)
{
	u64 ms = (u64)scans * AC_RADAR_SCAN_MS;

	return ms ? div64_u64(n * 100000ULL, ms) : 0;
}

/*
 * What one detector concludes (passes 2 and 3): a candidate, through its
 * guard G1 (clean-room spec 36b §4); never signalled.
 */
static void ac_radar_hit(struct brcms_ac *ac, struct brcms_ac_radar_cs *cst,
			 int v, u64 us, u8 width, s16 fm,
			 const struct brcms_ac_dfs_hit *h)
{
	struct brcms_ac_radar *r = ac->radar;
	struct brcms_ac_radar_way *w = &r->way[v];
	struct brcms_ac_radar_wcs *wc = &cst->w[v];
	struct brcms_ac_radar_hit *e = &r->hits[r->hit_n % AC_RADAR_NHIT];
	u64 ms = (u64)cst->scans * AC_RADAR_SCAN_MS, ph, now;
	bool had = w->g.have, kept;
	u32 phr;
	char g1[96];

	/* pass 8: the lot at work holds a candidate of this way */
	r->lot_ways |= BIT(v);
	r->lot_type[v] = h->type;
	r->lot_pri[v] = min_t(u32, h->pri, U16_MAX);
	now = ktime_get_boottime_seconds();
	kept = brcms_ac_rf_guard(&w->g, now);
	if (h->type < AC_DFS_NTYPES)
		wc->det[h->type]++;
	wc->det_total++;
	if (kept)
		wc->kept++;
	ph = div_u64_rem(ac_radar_per_hour(wc->det_total, cst->scans), 100,
			 &phr);
	e->boot_s = now;
	e->us = us;
	e->cs = ac->chanspec;
	e->way = v;
	e->kept = kept;
	e->h = *h;
	r->hit_n++;
	if (!ac_radar_dlog)
		return;
	ac_radar_dlog--;
	if (kept)
		snprintf(g1, sizeof(g1),
			 "KEPT, the previous candidate %llu s ago: WOULD be reported (NOT signalled)",
			 w->g.last_gap_s);
	else if (!had)
		snprintf(g1, sizeof(g1), "dropped (first candidate of this detector)");
	else
		snprintf(g1, sizeof(g1),
			 "dropped (the previous candidate %llu s ago, 120 s or more)",
			 w->g.last_gap_s);
	ac_info(ac, "J9-36-D: candidate of the %s detector: ETSI radar type %u on chanspec %04x (centre %u MHz, %u MHz wide): PRI %u us, %u pulses matching, %u not; last pulse at %llu us, %u us long, modulation %d; candidate %u of this detector on this chanspec in %llu s listened (%llu.%02u per hour); G1: %s\n",
		ac_rv_name[v], h->type, ac->chanspec,
		5000 + 5 * AC_CS_CHAN(ac->chanspec),
		20 << ac_radar_wk(ac->chanspec), h->pri, h->count, h->falses,
		us, width, fm, wc->det_total, div_u64(ms, 1000), ph, phr, g1);
}

/* One pulse (50 ns steps) to the detector of way v (clean-room spec 36 §6) */
static void ac_radar_give(struct brcms_ac *ac, struct brcms_ac_radar_cs *cst,
			  int v, const struct brcms_ac_rf_pulse *p)
{
	struct brcms_ac_radar *r = ac->radar;
	struct brcms_ac_dfs_hit h;
	u64 us = div_u64(p->t, 20);		/* 50 ns steps -> us */
	u32 wus = p->dur / 20;
	u8 width;

	if (wus > 255) {
		if (v == AC_RV_RAW)
			r->width_capped++;
		wus = 255;
	}
	width = wus;
	r->way[v].given++;
	cst->w[v].given++;
	if (v == AC_RV_RAW)
		r->given++;
	if (brcms_ac_dfs_add(r->way[v].dfs, us, width, false, &h))
		ac_radar_hit(ac, cst, v, us, width, p->fm, &h);
}

/*
 * Pass 3b: one stage of the lot just timed (dt ns). d, steps, given, todo:
 * for a detector only (d NULL otherwise).
 */
static void ac_radar_tm_end(struct brcms_ac_radar *r, int k, u64 dt, int raw,
			    int filt, const struct brcms_ac_dfs *d, u64 steps,
			    int given, int todo)
{
	struct brcms_ac_radar_tm *t = &r->tm[k];
	u32 ns = min_t(u64, dt, U32_MAX);
	int i;

	t->ns += dt;
	t->n++;
	if (d) {
		t->steps_all += steps;
		if (steps >= t->steps_max) {
			t->steps_max = steps;
			t->steps_max_ns = ns;
		}
	}
	if (ns < t->max_ns)
		return;
	t->max_ns = ns;
	t->lot = r->lots;
	t->rank = r->lots_arm;
	t->boot_s = ktime_get_boottime_seconds();
	t->raw = raw;
	t->filt = filt;
	t->given = given;
	t->todo = todo;
	t->steps = steps;
	for (i = 0; i < AC_DFS_NTYPES; i++)
		t->peak[i] = d ? brcms_ac_dfs_lot_peak(d, i) : 0;
}

/*
 * Pass 3b: n pulses to the detector of way v, within the budget. The time
 * is looked at before each pulse (a pulse is always taken whole); past the
 * budget the rest of the lot is not given and the state of the detector is
 * dropped, so that it holds nothing of this lot.
 */
static void ac_radar_feed(struct brcms_ac *ac, struct brcms_ac_radar_cs *cst,
			  int v, const struct brcms_ac_rf_pulse *p, int n,
			  int raw, int filt)
{
	struct brcms_ac_radar *r = ac->radar;
	struct brcms_ac_radar_way *w = &r->way[v];
	u64 budget = (u64)READ_ONCE(ac_radar_budget_us) * NSEC_PER_USEC;
	u64 t0, s0, dt = 0;
	int i;

	brcms_ac_dfs_lot_mark(w->dfs);
	s0 = brcms_ac_dfs_steps(w->dfs);
	t0 = ktime_get_ns();
	for (i = 0; i < n; i++) {
		if (budget && i) {
			dt = ktime_get_ns() - t0;
			if (dt > budget)
				break;
		}
		ac_radar_give(ac, cst, v, &p[i]);
	}
	dt = ktime_get_ns() - t0;
	s0 = brcms_ac_dfs_steps(w->dfs) - s0;	/* steps of this lot */
	ac_radar_tm_end(r, AC_RT_WAY + v, dt, raw, filt, w->dfs, s0, i, n);
	if (i == n)
		return;
	brcms_ac_dfs_reset(w->dfs);
	w->over++;
	w->over_pulses += n - i;
	if (r->b_lines >= AC_RADAR_BLINES)
		return;
	r->b_lines++;
	ac_info(ac, "J9-36-B: %s detector over the budget of %u us in lot %u (rank %u since the arming): %d of %d pulses given in %llu us, %llu steps, sequences per type 0..6 at most %u %u %u %u %u %u %u; its state is dropped, it starts again at the next lot (over the budget %u times)\n",
		ac_rv_name[v], (u32)div_u64(budget, NSEC_PER_USEC), r->lots,
		r->lots_arm, i, n, div_u64(dt, NSEC_PER_USEC), s0,
		brcms_ac_dfs_lot_peak(w->dfs, 0), brcms_ac_dfs_lot_peak(w->dfs, 1),
		brcms_ac_dfs_lot_peak(w->dfs, 2), brcms_ac_dfs_lot_peak(w->dfs, 3),
		brcms_ac_dfs_lot_peak(w->dfs, 4), brcms_ac_dfs_lot_peak(w->dfs, 5),
		brcms_ac_dfs_lot_peak(w->dfs, 6), w->over);
}

static u64 ac_radar_boot_ms(void)
{
	return div_u64(ktime_get_boottime_ns(), NSEC_PER_MSEC);
}

/*
 * Pass 8: a lot where at least one way concluded: counted per chanspec by
 * the set of ways, with what P0..P8 removed in it, and kept with the lot
 * before (raw pulses, steps of 50 ns) for the last AC_RADAR_NCAND.
 */
static void ac_radar_cand_put(struct brcms_ac *ac, struct brcms_ac_radar_cs *cst)
{
	struct brcms_ac_radar *r = ac->radar;
	struct brcms_ac_radar_cand *c;
	u8 m = r->lot_ways, raw = BIT(AC_RV_RAW) | BIT(AC_RV_RAW_LOT);
	u8 filt = BIT(AC_RV_FILT) | BIT(AC_RV_FILT_LOT);
	int k;

	if (!m)
		return;
	cst->cand_lots++;
	cst->cand_mask[m]++;
	if ((m & raw) && !(m & filt) &&
	    (r->way[AC_RV_FILT].dfs || r->way[AC_RV_FILT_LOT].dfs))
		cst->raw_not_filt++;
	if ((m & BIT(AC_RV_RAW)) && r->way[AC_RV_RAW_LOT].dfs &&
	    !(m & BIT(AC_RV_RAW_LOT)))
		cst->cont_not_lot++;
	for (k = 0; k < AC_RF_NRULE; k++)
		cst->cand_removed[k] += r->lot_removed[k];
	if (!r->cand)
		return;
	c = &r->cand[r->cand_n % AC_RADAR_NCAND];
	r->cand_n++;
	c->boot_ms = ac_radar_boot_ms();
	c->cs = ac->chanspec;
	c->lot = r->lots;
	c->ways = m;
	memcpy(c->type, r->lot_type, sizeof(c->type));
	memcpy(c->pri, r->lot_pri, sizeof(c->pri));
	memcpy(c->removed, r->lot_removed, sizeof(c->removed));
	c->n = r->lot_n;
	c->nf = r->lot_nf;
	memcpy(c->p, r->lot, r->lot_n * sizeof(c->p[0]));
	c->n_prev = r->plot_n;
	memcpy(c->prev, r->plot, r->plot_n * sizeof(c->prev[0]));
}

/* "a.bc" microseconds of a count of 50 ns steps */
#define AC_US(x)	(u32)((x) / 20), (u32)(((x) % 20) * 5)

/* Pass 8: one burst into the journal */
static void ac_radar_bj_put(struct brcms_ac *ac, struct brcms_ac_rb_rec *rec)
{
	struct brcms_ac_radar *r = ac->radar;
	struct brcms_ac_radar_cs *cst = ac_radar_cs(r, r->rb_cs);
	u32 ms;
	u64 s;

	rec->cs = r->rb_cs;
	rec->boot_ms = r->rb_open_ms;
	rec->since_ms = cst->last_burst_ms && rec->boot_ms >= cst->last_burst_ms ?
			rec->boot_ms - cst->last_burst_ms : 0;
	cst->last_burst_ms = rec->boot_ms;
	cst->bursts++;
	r->bj[r->bj_n % AC_RADAR_NBJ] = *rec;
	r->bj_n++;
	if (!ac_radar_blog)
		return;
	ac_radar_blog--;
	s = div_u64_rem(rec->boot_ms, 1000, &ms);
	ac_info(ac, "J9-36-J: burst %u on chanspec %04x at %llu.%03u s since boot (%s pulses): %u pulses over %llu us%s; duration %u/%u/%u steps (min/median/max); modulation %d..%d; most frequent gaps %u.%02u us x%u, %u.%02u us x%u, %u.%02u us x%u of %u; %llu ms since the previous burst of the chanspec, %llu us since the previous one of this time base\n",
		r->bj_n, rec->cs, s, ms, ac_radar_burst_raw ? "raw" : "filtered",
		rec->n, div_u64(rec->span, 20), rec->cut ? " (cut: 256 held)" : "",
		rec->dur_min, rec->dur_med, rec->dur_max, rec->fm_min,
		rec->fm_max, AC_US(rec->gap[0]), rec->gap_n[0],
		AC_US(rec->gap[1]), rec->gap_n[1], AC_US(rec->gap[2]),
		rec->gap_n[2], rec->gaps, rec->since_ms, div_u64(rec->since, 20));
}

/* Pass 8: the burst in progress closed (silence, new time base) */
static void ac_radar_rb_close(struct brcms_ac *ac)
{
	struct brcms_ac_radar *r = ac->radar;
	struct brcms_ac_rb_rec rec;

	if (brcms_ac_rb_flush(&r->rb, &rec))
		ac_radar_bj_put(ac, &rec);
	r->rb_quiet_ms = 0;
}

/*
 * Pass 8: the pulses of a lot to the journal of the bursts (filtered by
 * default, nf of them; raw with ac_radar_burst_raw). A scan without any
 * pulse for it counts 150 ms of silence; once the silence reaches the cut,
 * the burst in progress is closed.
 */
static void ac_radar_bursts(struct brcms_ac *ac, int nf)
{
	struct brcms_ac_radar *r = ac->radar;
	const struct brcms_ac_rf_pulse *p = ac_radar_burst_raw ? r->lot : r->flot;
	uint gap_ms = clamp_t(uint, READ_ONCE(ac_radar_burst_gap_ms), 1, 1000);
	int n = ac_radar_burst_raw ? r->lot_n : nf, i;
	struct brcms_ac_rb_rec rec;
	u64 now;

	r->rb.gap_max = (u64)gap_ms * 20000;
	r->rb.min_n = max_t(uint, READ_ONCE(ac_radar_burst_min), 2);
	if (n <= 0) {
		r->rb_quiet_ms += AC_RADAR_SCAN_MS;
		if (r->rb.n && r->rb_quiet_ms >= gap_ms)
			ac_radar_rb_close(ac);
		return;
	}
	r->rb_quiet_ms = 0;
	if (r->rb.n && r->rb_cs != ac->chanspec) {
		ac_radar_rb_close(ac);
		brcms_ac_rb_new_base(&r->rb);
	}
	r->rb_cs = ac->chanspec;
	now = ac_radar_boot_ms();
	for (i = 0; i < n; i++) {
		if (brcms_ac_rb_add(&r->rb, &p[i], &rec))
			ac_radar_bj_put(ac, &rec);
		if (r->rb.n == 1)
			r->rb_open_ms = now;
	}
}

/*
 * Pass 3: the decoded lot to the ways. The raw ways get every pulse; the
 * filtered ways get what P0 to P8 leave (clean-room spec 36b §2.2). The "lot" ways
 * start each lot with an empty state (clean-room spec 36b §2.1, §7 point 4).
 * Pass 3b: one way after the other (each detector sees its pulses in the
 * same order as before; the ways are independent), each timed and within
 * the budget. Returns the pulses left by the filter.
 */
static int ac_radar_sort_lot(struct brcms_ac *ac,
			     struct brcms_ac_radar_cs *cst)
{
	struct brcms_ac_radar *r = ac->radar;
	int n = r->lot_n, nf = 0, v, k;
	u64 t0, before[AC_RF_NRULE];

	r->lot_ways = 0;		/* pass 8 */
	r->lot_nf = 0;
	memset(r->lot_removed, 0, sizeof(r->lot_removed));
	if (!n)
		return 0;
	/*
	 * The filter runs (and counts F1 to F4, F7) on every lot of an armed
	 * detector, sorted or not, so that the counts do not depend on the mode
	 */
	if (ac_radar_filter && r->lot_flag) {
		t0 = ktime_get_ns();
		memcpy(before, cst->rf.removed, sizeof(before));
		memcpy(r->flot, r->lot, n * sizeof(r->lot[0]));
		nf = brcms_ac_rf_lot(r->flot, n, &cst->rf);
		ac_radar_tm_end(r, AC_RT_FILTER, ktime_get_ns() - t0, n, nf,
				NULL, 0, 0, 0);
		/* pass 8: what each rule removed in this lot */
		for (k = 0; k < AC_RF_NRULE; k++)
			r->lot_removed[k] = cst->rf.removed[k] - before[k];
		r->lot_nf = nf;
	}
	if (!ac_radar_sort) {
		r->nogive_off += n;
		return nf;
	}
	if (!r->lot_flag) {
		r->nogive_disarmed += n;
		return nf;
	}
	if (!r->europe) {		/* clean-room spec 36b §5: mode not "Europe" */
		r->nogive_mode += n;
		return nf;
	}
	if (!r->dfs)
		return nf;
	if (r->dfs_cs != ac->chanspec) {	/* one channel at a time */
		ac_radar_reset_ways(r);
		r->dfs_cs = ac->chanspec;
		r->base_cs++;
	}
	for (v = AC_RV_RAW_LOT; v <= AC_RV_FILT_LOT; v++)
		if (r->way[v].dfs)
			brcms_ac_dfs_reset(r->way[v].dfs);
	for (v = 0; v < AC_RV_N; v++) {
		bool filt = v == AC_RV_FILT || v == AC_RV_FILT_LOT;

		if (r->way[v].dfs)
			ac_radar_feed(ac, cst, v, filt ? r->flot : r->lot,
				      filt ? nf : n, n, nf);
	}
	ac_radar_cand_put(ac, cst);	/* pass 8 */
	return nf;
}

/* §3.3: one pulse of four words; shift = log2 of the width / 20 MHz */
static void ac_radar_decode(struct brcms_ac *ac, const u16 *w, int shift,
			    u32 lot, int i, int n,
			    struct brcms_ac_radar_cs *cst)
{
	struct brcms_ac_radar *r = ac->radar;
	struct brcms_ac_radar_pulse p;
	u32 raw = (u32)w[0] << 16 | (u32)(w[1] & 0xfff) << 4 | (w[3] & 0xf);
	u16 dur = ((w[3] >> 4) & 1) << 12 | (w[2] & 0xff) << 4 | w[1] >> 12;
	u64 prev_t = 0;
	bool has_prev = r->ring_n > 0;

	if (has_prev)
		prev_t = r->ring[(r->ring_i + AC_RADAR_RING - 1) %
				 AC_RADAR_RING].t;
	if (!r->ext_valid) {
		/*
		 * New time base (PHY init, tune, arming, start, long silence):
		 * the instants of the pattern detector restart, its state is
		 * dropped so that no sequence spans two bases.
		 */
		r->ext = raw;
		r->ext_valid = true;
		ac_radar_reset_ways(r);
		r->base_tune++;
		/* pass 8: no burst nor lot before spans two bases */
		ac_radar_rb_close(ac);
		brcms_ac_rb_new_base(&r->rb);
		r->plot_n = 0;
	} else {
		r->ext += (s64)(s32)(raw - r->last_raw);
		if (i && (s32)(raw - r->last_raw) <= 0)
			r->disorder++;
	}
	r->last_raw = raw;

	memcpy(p.w, w, sizeof(p.w));
	p.t = r->ext >> shift;
	p.dur = dur >> shift;
	p.fm = (s16)((((w[3] >> 5) & 1) << 8 | w[2] >> 8)) - 256;
	p.cs = ac->chanspec;
	p.gen = (u16)r->tune_gen;
	p.flag = r->armed;

	r->pulses++;
	cst->pulses++;
	if (!p.flag)
		r->pulses_noflag++;
	ac_radar_stats(r, &p);
	ac_radar_pair(r, &p, ac_radar_wk(p.cs));
	if (r->lot_n < ARRAY_SIZE(r->lot)) {	/* sorted after the lot (pass 3) */
		struct brcms_ac_rf_pulse *q = &r->lot[r->lot_n++];

		q->t = p.t;
		q->dur = p.dur;
		q->fm = p.fm;
		r->lot_flag = p.flag;
	}

	if (ac_radar_log) {
		u64 d = has_prev && p.t >= prev_t ? p.t - prev_t : 0;

		ac_radar_log--;
		ac_info(ac, "J9-36-P: lot %u, pulse %d/%d, chanspec %04x: words %04x %04x %04x %04x; instant %llu (50 ns), +%llu steps (%llu us) since the previous one; duration %u steps (%u.%02u us)%s; modulation %d; flag %u\n",
			lot, i + 1, n, p.cs, w[0], w[1], w[2], w[3], p.t, d,
			div_u64(d, 20), p.dur, p.dur / 20, (p.dur % 20) * 5,
			dur == 0x1fff ? " (ceiling)" : "", p.fm, p.flag);
	}
	r->ring[r->ring_i] = p;
	r->ring_i = (r->ring_i + 1) % AC_RADAR_RING;
	r->ring_n++;
}

/* §3.2, mutex held */
static void ac_radar_scan(struct brcms_ac *ac)
{
	struct brcms_ac_radar *r = ac->radar;
	struct brcms_ac_radar_cs *cst;
	u16 fill, after, raw, nw = 0;
	u32 gen = r->tune_gen;
	int i, n = 0, nf, shift = ac_radar_wk(ac->chanspec);
	u64 t0, t1, t2;
	u32 dt;
	bool drop;

	if (!brcms_ac_mac_suspend(ac)) {				/* 1 */
		brcms_ac_mac_enable(ac);
		r->nosusp++;
		return;
	}
	raw = rd(ac, AC_RADAR_FILL);
	fill = raw & 0x3ff;						/* 2 */
	if (fill > AC_RADAR_FILL_MAX) {					/* 3 */
		r->lots_over++;
		if (ac_radar_purge) {
			for (i = 0; i < fill; i++)
				rd(ac, AC_RADAR_FIFO);
			r->lots_purged++;
		}
	} else if (ac_radar_drain) {
		n = fill / 4;						/* 4 */
		nw = 4 * n;
		for (i = 0; i < nw; i++)
			r->buf[i] = rd(ac, AC_RADAR_FIFO);
	}
	after = rd(ac, AC_RADAR_FILL) & 0x3ff;	/* R7 */
	brcms_ac_mac_enable(ac);					/* 5 */

	r->scans++;
	cst = ac_radar_cs(r, ac->chanspec);
	cst->scans++;
	if (fill > AC_RADAR_FILL_MAX)
		cst->lots_over++;
	else if (fill >= AC_RADAR_SAT)
		cst->lots_sat++;
	if (raw & 0xfc00)
		cst->lots_flag++;
	r->fills[r->fi] = fill;
	r->afters[r->fi] = after;
	r->fi = (r->fi + 1) % ARRAY_SIZE(r->fills);
	if (fill % 4)
		r->fill_odd++;
	if (fill == AC_RADAR_FILL_MAX)
		r->fill_cap++;
	r->fill_max = max_t(u32, r->fill_max, fill);
	if (nw)
		r->after_max = max_t(u32, r->after_max, after);
	if (!n) {
		ac_radar_bursts(ac, 0);		/* pass 8: 150 ms of silence */
		return;
	}
	r->lots++;
	r->lots_arm++;
	cst->lots++;
	r->lot_max = max_t(u32, r->lot_max, n);
	drop = gen != r->scan_gen;		/* a tune or an arming since (§3.2 6) */
	r->scan_gen = gen;
	if (drop) {
		r->lots_tune++;
		cst->lots_drop++;
		r->ext_valid = false;
		return;
	}
	/*
	 * The instant is extended by a signed difference of 32 bits, right
	 * for less than half a wrap (27 s at 80 MHz). After a long silence
	 * start a new base rather than guess (pass 2: no false alarm from a
	 * wrap of the instant).
	 */
	if (r->ext_valid &&
	    time_after(jiffies, r->last_pulse_j + AC_RADAR_GAP_S * HZ)) {
		r->ext_valid = false;
		r->base_gap++;
	}
	r->last_pulse_j = jiffies;
	if (n < 5)							/* 7 */
		r->lots_small++;
	t0 = ktime_get_ns();
	r->lot_n = 0;
	for (i = 0; i < n; i++)
		ac_radar_decode(ac, &r->buf[4 * i], shift, r->lots, i, n, cst);
	t1 = ktime_get_ns();
	nf = ac_radar_sort_lot(ac, cst);
	/* pass 8: journal of the bursts, then the lot kept as "the one before" */
	ac_radar_bursts(ac, r->lot_nf);
	memcpy(r->plot, r->lot, r->lot_n * sizeof(r->plot[0]));
	r->plot_n = r->lot_n;
	t2 = ktime_get_ns();
	/* pass 3b: the decoding and the whole lot (the filter and ways inside) */
	ac_radar_tm_end(r, AC_RT_DECODE, t1 - t0, n, nf, NULL, 0, 0, 0);
	ac_radar_tm_end(r, AC_RT_LOT, t2 - t0, n, nf, NULL, 0, 0, 0);
	dt = min_t(u64, t2 - t0, U32_MAX);
	r->sort_ns += dt;
	r->sort_ns_max = max(r->sort_ns_max, dt);
}

static void ac_radar_work(struct work_struct *w)
{
	struct brcms_ac_radar *r = container_of(to_delayed_work(w),
						struct brcms_ac_radar, work);
	struct brcms_ac *ac = r->ac;
	unsigned long now;

	mutex_lock(&ac->mtx);
	if (!ac->hw_up)
		goto out;
	if (r->regs_set && ac->clk && ac->chanspec &&
	    AC_CS_IS_5G(ac->chanspec) && !r->halted)
		ac_radar_scan(ac);
	now = jiffies;
	r->next += msecs_to_jiffies(AC_RADAR_SCAN_MS);
	if (time_before_eq(r->next, now))
		r->next = now + 1;
	schedule_delayed_work(&r->work, r->next - now);
out:
	mutex_unlock(&ac->mtx);
}

/* op_start, mutex held, hw_up set */
void brcms_ac_radar_start(struct brcms_ac *ac)
{
	struct brcms_ac_radar *r = ac->radar;

	if (!r || ac->band_2g || !r->tables)
		return;
	r->scan_gen = r->tune_gen - 1;	/* the first lot is dropped */
	r->next = jiffies;		/* §3.1 point 1: a read at once */
	schedule_delayed_work(&r->work, 1);
}

/* op_stop, mutex NOT held, hw_up already cleared */
void brcms_ac_radar_stop(struct brcms_ac *ac)
{
	struct brcms_ac_radar *r = ac->radar;

	if (!r)
		return;
	cancel_delayed_work_sync(&r->work);
}

static void ac_radar_summary(struct brcms_ac *ac, struct seq_file *s)
{
	struct brcms_ac_radar *r = ac->radar;
	char line[512];
	int k, peak = 0, wk;

	for (wk = 0; wk < 3; wk++) {
		u32 best = 0;

		peak = -1;
		for (k = 0; k < AC_RADAR_NBIN; k++)
			if (r->bin[wk][k] > best) {
				best = r->bin[wk][k];
				peak = k;
			}
		snprintf(line, sizeof(line),
			 "R8, %u MHz: pairs at 51.2 ms %u, 102.4 ms %u, 204.8 ms %u, control (103.4 ms) %u; 102.4 ms peak in bin %d of %d (10 us each, centre %d..%d)",
			 20 << wk, r->pair[wk][0], r->pair[wk][1], r->pair[wk][2],
			 r->pair_ctrl[wk], peak, AC_RADAR_NBIN, AC_RADAR_NBIN / 2 - 1,
			 AC_RADAR_NBIN / 2);
		if (s)
			seq_printf(s, "%s\n", line);
		else if (r->pair[wk][1] || r->pair_ctrl[wk])
			ac_info(ac, "J9-36-%s\n", line);
	}
}

/* Pass 2: one chanspec, a line of the log or of debugfs */
static void ac_radar_cs_line(const struct brcms_ac_radar_cs *c, char *line,
			     size_t len)
{
	const struct brcms_ac_radar_wcs *w = &c->w[AC_RV_RAW];
	u64 ps = ac_radar_per_s(c->pulses, c->scans);
	u64 ph = ac_radar_per_hour(w->det_total, c->scans);
	u32 psr, phr;

	ps = div_u64_rem(ps, 100, &psr);
	ph = div_u64_rem(ph, 100, &phr);
	snprintf(line, len,
		 "chanspec %04x%s (channel %u, %u MHz): %u s listened (%u scans); lots %u (dropped after a tune %u), fill at %u or more %u, flag bits 15:10 of 0x251 %u, fill above 512 %u; pulses %llu (%llu.%02u per s), given to the raw ETSI detector %llu; its candidates %u (types 0..6: %u %u %u %u %u %u %u), %llu.%02u per hour",
		 c->cs, c->cs ? "" : " (others)", AC_CS_CHAN(c->cs),
		 20 << ac_radar_wk(c->cs),
		 (u32)div_u64((u64)c->scans * AC_RADAR_SCAN_MS, 1000), c->scans,
		 c->lots, c->lots_drop, AC_RADAR_SAT, c->lots_sat, c->lots_flag,
		 c->lots_over, c->pulses, ps, psr, w->given, w->det_total,
		 w->det[0], w->det[1], w->det[2], w->det[3], w->det[4],
		 w->det[5], w->det[6], ph, phr);
}

/* "a.bc%" of n over d */
static void ac_radar_pct(char *s, size_t len, u64 n, u64 d)
{
	u64 x = d ? div64_u64(n * 10000, d) : 0;
	u32 rem;

	x = div_u64_rem(x, 100, &rem);
	snprintf(s, len, "%llu.%02u%%", x, rem);
}

/*
 * Pass 3, one chanspec: F1 and F3 (line 0), F2 (line 1), F4 and F7 (line
 * 2), F5 and F6 for each way in service (lines 3 to 6); false when there is
 * no such line
 */
static bool ac_radar_b_line(const struct brcms_ac_radar *r,
			    const struct brcms_ac_radar_cs *c, int which,
			    char *line, size_t len)
{
	const struct brcms_ac_rf_stats *f = &c->rf;
	char a[4][16];
	int o = 0, k;

	o = scnprintf(line, len, "chanspec %04x%s (channel %u, %u MHz): ", c->cs,
		     c->cs ? "" : " (others)", AC_CS_CHAN(c->cs),
		     20 << ac_radar_wk(c->cs));
	if (which == 0) {
		if (!f->in)
			return false;
		for (k = 0; k < 4; k++)
			ac_radar_pct(a[k], sizeof(a[k]), f->dur4[k], f->in);
		o += scnprintf(line + o, len - o,
			      "F1 durations (50 ns steps) of %llu pulses: <6 %s, 6..39 %s, 40..399 %s, >=400 %s; fine",
			      f->in, a[0], a[1], a[2], a[3]);
		for (k = 0; k < AC_RF_NDUR - 1; k++)
			o += scnprintf(line + o, len - o, " <%u:%llu",
				      brcms_ac_rf_dur_ub[k], f->dur[k]);
		o += scnprintf(line + o, len - o, " more:%llu", f->dur[k]);
		ac_radar_pct(a[0], sizeof(a[0]), f->long_lowfm, f->long_n);
		snprintf(line + o, len - o,
			 "; F3 pulses of 400 steps or more %llu, of them modulation <= 20 %s",
			 f->long_n, a[0]);
		return true;
	}
	if (which == 1) {
		u64 g = f->gap3[0] + f->gap3[1] + f->gap3[2];

		if (!f->in)
			return false;
		for (k = 0; k < 3; k++)
			ac_radar_pct(a[k], sizeof(a[k]), f->gap3[k], g);
		o += scnprintf(line + o, len - o,
			      "F2 gaps between starts in a lot (50 ns steps), %llu: <690 %s, 690..1999 %s, >=2000 %s, not increasing %llu; fine",
			      g, a[0], a[1], a[2], f->gap_neg);
		for (k = 0; k < AC_RF_NGAP - 1; k++)
			o += scnprintf(line + o, len - o, " <%u:%llu",
				      brcms_ac_rf_gap_ub[k], f->gap[k]);
		snprintf(line + o, len - o, " more:%llu", f->gap[k]);
		return true;
	}
	if (which == 2) {
		u64 ps, rem_s;
		u32 psr;

		if (!f->lots)
			return false;
		ps = ac_radar_per_s(f->out, c->scans);
		rem_s = div_u64_rem(ps, 100, &psr);
		o += scnprintf(line + o, len - o, "F4 filter (clean-room spec 36b §2.2) on %llu pulses:",
			      f->in);
		for (k = 0; k < AC_RF_NRULE; k++)
			o += scnprintf(line + o, len - o, " %s %llu%s",
				      brcms_ac_rf_rule_name[k], f->removed[k],
				      k == AC_RF_NRULE - 1 ? "" : ",");
		ac_radar_pct(a[0], sizeof(a[0]), f->lots_small, f->lots);
		ac_radar_pct(a[1], sizeof(a[1]), c->lots_sat, c->lots);
		snprintf(line + o, len - o,
			 "; left %llu (%llu.%02u per s); F7 lots %u: under 5 raw pulses %u (%s), at %u words or more %u (%s of the lots read), nothing left %u; bursts (cut at 75 ms) %llu, at most %u in a lot, the largest %u pulses; most pulses left in a lot %u",
			 f->out, rem_s, psr, f->lots, f->lots_small, a[0],
			 AC_RADAR_SAT, c->lots_sat, a[1], f->lots_empty,
			 f->bursts, f->bursts_lot_max, f->burst_max,
			 f->out_lot_max);
		return true;
	}
	if (which == 3 + AC_RV_N) {	/* pass 8: candidate lots, bursts */
		u64 ph = ac_radar_per_hour(c->bursts, c->scans);
		u32 phr, m;

		if (!c->cand_lots && !c->bursts)
			return false;
		ph = div_u64_rem(ph, 100, &phr);
		o += scnprintf(line + o, len - o,
			      "candidate lots %u, by the ways that concluded (1 raw, 2 filtered, 4 raw by lot, 8 filtered by lot):",
			      c->cand_lots);
		for (m = 1; m < ARRAY_SIZE(c->cand_mask); m++)
			if (c->cand_mask[m])
				o += scnprintf(line + o, len - o, " %x:%u", m,
					      c->cand_mask[m]);
		o += scnprintf(line + o, len - o,
			      "; a raw way without any filtered one %u, raw without raw by lot %u; removed in those lots:",
			      c->raw_not_filt, c->cont_not_lot);
		for (k = 0; k < AC_RF_NRULE; k++)
			o += scnprintf(line + o, len - o, " %s %llu%s",
				      brcms_ac_rf_rule_name[k],
				      c->cand_removed[k],
				      k == AC_RF_NRULE - 1 ? "" : ",");
		snprintf(line + o, len - o,
			 "; bursts journalled %u (%llu.%02u per hour)", c->bursts,
			 ph, phr);
		return true;
	}
	k = which - 3;
	if (k < 0 || k >= AC_RV_N || !r->way[k].dfs) {
		return false;
	} else {
		const struct brcms_ac_radar_wcs *w = &c->w[k];
		u64 ph = ac_radar_per_hour(w->det_total, c->scans);
		u64 pk = ac_radar_per_hour(w->kept, c->scans);
		u32 phr, pkr;

		ph = div_u64_rem(ph, 100, &phr);
		pk = div_u64_rem(pk, 100, &pkr);
		snprintf(line + o, len - o,
			 "F5/F6 %s detector: pulses given %llu; candidates %u (types 0..6: %u %u %u %u %u %u %u), %llu.%02u per hour; kept by G1 (WOULD be reported, NOT signalled) %u, %llu.%02u per hour",
			 ac_rv_name[k], w->given, w->det_total, w->det[0],
			 w->det[1], w->det[2], w->det[3], w->det[4], w->det[5],
			 w->det[6], ph, phr, w->kept, pk, pkr);
	}
	return true;
}

/* Pass 3: G1 of each way, over every chanspec */
static void ac_radar_way_line(const struct brcms_ac_radar *r, int v,
			      char *line, size_t len)
{
	const struct brcms_ac_radar_way *w = &r->way[v];

	snprintf(line, len,
		 "%s detector: pulses given %llu; G1 (120 s): candidates %u, kept %u, dropped as the first %u, dropped with the previous one 120 s or more before %u; last candidate %s%llu s since boot",
		 ac_rv_name[v], w->given, w->g.cand, w->g.kept, w->g.first,
		 w->g.old, w->g.have ? "at " : "none, ",
		 w->g.have ? w->g.last_s : 0);
}

/* Pass 2: the pattern detector, per type */
static void ac_radar_type_line(const struct brcms_ac_radar *r, int i,
			       char *line, size_t len)
{
	const struct brcms_ac_dfs_type_stats *st = brcms_ac_dfs_stats(r->dfs, i);
	u8 wmin, wmax, ppb, th;
	u16 pmin, pmax;

	brcms_ac_dfs_type_desc(i, &wmin, &wmax, &pmin, &pmax, &ppb, &th);
	snprintf(line, len,
		 "ETSI type %u (width %u..%u us, PRI %u..%u us, %u pulses, %u needed): out of width %llu, under 16 us after the last %llu, matched against the PRI %llu; detections %u; sequences now %u, most %u, store full %u",
		 brcms_ac_dfs_type_id(i), wmin, wmax, pmin, pmax, ppb, th,
		 st->width_out, st->too_close, st->taken, st->detections,
		 brcms_ac_dfs_seq_now(r->dfs, i), st->seq_max, st->seq_full);
}

static void ac_radar_dfs_head(const struct brcms_ac_radar *r, char *line,
			      size_t len)
{
	snprintf(line, len,
		 "ETSI pattern detector: sort %s, mode %s (flags byte %s%02x), filter %s, lot ways %s; pulses given to the raw one %llu, not given: detector disarmed %llu, sort off %llu, mode not \"Europe\" %llu; durations capped at 255 us %llu; new time bases %u (after a silence of %u s: %u), chanspec changes %u, instants going back %u; decoding, filtering and sorting %llu ms in all, at most %u us for a lot",
		 ac_radar_sort ? "on" : "off",
		 r->europe ? "\"Europe\"" : "NOT \"Europe\": nothing sorted",
		 r->mode < 0 ? "NOT READ, " : "", r->mode < 0 ? 0 : r->mode,
		 ac_radar_filter ? "on" : "off", ac_radar_lot ? "on" : "off",
		 r->given, r->nogive_disarmed, r->nogive_off, r->nogive_mode,
		 r->width_capped, r->base_tune, AC_RADAR_GAP_S, r->base_gap,
		 r->base_cs, r->dfs ? brcms_ac_dfs_backwards(r->dfs) : 0,
		 div_u64(r->sort_ns, 1000000), r->sort_ns_max / 1000);
}

/* Pass 3b: time of stage k; false when it never ran */
static bool ac_radar_tm_line(const struct brcms_ac_radar *r, int k,
			     char *line, size_t len)
{
	const struct brcms_ac_radar_tm *t = &r->tm[k];
	int o, v = k - AC_RT_WAY;

	if (!t->n)
		return false;
	o = scnprintf(line, len,
		      "time of the %s: %u lots, %llu ms in all, %llu us a lot; at most %u us, lot %u (rank %u since the arming, %llu s since boot), %u raw pulses, %u left by the filter",
		      ac_rt_name[k], t->n, div_u64(t->ns, NSEC_PER_MSEC),
		      div_u64(t->ns, (u64)t->n * NSEC_PER_USEC),
		      t->max_ns / 1000, t->lot, t->rank, t->boot_s, t->raw,
		      t->filt);
	if (v >= 0 && v < AC_RV_N) {
		const struct brcms_ac_radar_way *w = &r->way[v];
		u64 ps = t->steps_all ? div64_u64(t->ns * 100, t->steps_all) : 0;
		u32 psr;

		ps = div_u64_rem(ps, 100, &psr);
		scnprintf(line + o, len - o,
			  ", given %u of %u, %llu steps, sequences per type 0..6 at most %u %u %u %u %u %u %u; steps in all %llu (%llu.%02u ns a step), most steps in a lot %llu (%u us); over the budget of %u us %u times, pulses not given %llu",
			  t->given, t->todo, t->steps, t->peak[0], t->peak[1],
			  t->peak[2], t->peak[3], t->peak[4], t->peak[5],
			  t->peak[6], t->steps_all, ps, psr, t->steps_max,
			  t->steps_max_ns / 1000, READ_ONCE(ac_radar_budget_us),
			  w->over, w->over_pulses);
	}
	return true;
}

/* Pass 3b: the lines printed outside the lock */
static void ac_radar_log_line(struct brcms_ac_radar *r, char *line, size_t len)
{
	struct brcms_ac_radar_log *lg = &r->lg;
	u32 lines, batches, bmax, dropped, nmax;
	u64 ns;

	spin_lock(&lg->lock);
	lines = lg->lines;
	batches = lg->batches;
	ns = lg->ns;
	nmax = lg->ns_max;
	bmax = lg->batch_lines_max;
	dropped = lg->dropped;
	spin_unlock(&lg->lock);
	snprintf(line, len,
		 "lines of this file %s; printed outside the lock %u in %u batches, %llu ms in all, the longest batch %u ms (%u lines), lines dropped (buffer of %u bytes full) %u",
		 !lg->buf ? "printed at once (NO buffer)" :
		 READ_ONCE(ac_radar_log_inline) ?
		 "printed at once (ac_radar_log_inline=1)" : "through the buffer",
		 lines, batches, div_u64(ns, NSEC_PER_MSEC), nmax / 1000000,
		 bmax, AC_RADAR_LOGBUF, dropped);
}

/* Pass 2: J9-36-F (per chanspec) and J9-36-W (per type) lines */
static void ac_radar_dfs_lines(struct brcms_ac *ac)
{
	struct brcms_ac_radar *r = ac->radar;
	char *line;
	int k, j;

	line = kmalloc(AC_RADAR_LINE, GFP_KERNEL);
	if (!line)
		return;
	ac_radar_dfs_head(r, line, AC_RADAR_LINE);
	ac_info(ac, "J9-36-W: %s\n", line);
	for (k = 0; k < AC_RT_N; k++)
		if (ac_radar_tm_line(r, k, line, AC_RADAR_LINE))
			ac_info(ac, "J9-36-W: %s\n", line);
	ac_radar_log_line(r, line, AC_RADAR_LINE);
	ac_info(ac, "J9-36-W: %s\n", line);
	for (k = 0; r->dfs && k < AC_DFS_NTYPES; k++) {
		ac_radar_type_line(r, k, line, AC_RADAR_LINE);
		ac_info(ac, "J9-36-W: %s\n", line);
	}
	for (k = 0; k < AC_RV_N; k++) {
		if (!r->way[k].dfs)
			continue;
		ac_radar_way_line(r, k, line, AC_RADAR_LINE);
		ac_info(ac, "J9-36b-G: %s\n", line);
	}
	for (k = 0; k <= AC_RADAR_NCS; k++) {
		const struct brcms_ac_radar_cs *c = k < AC_RADAR_NCS ?
						    &r->cst[k] : &r->cst_other;

		if (k < AC_RADAR_NCS ? !c->cs : !c->scans)
			continue;
		/* pass 8: the chanspec in service only, unless asked */
		if (!ac_radar_log_all_cs && c->cs != ac->chanspec)
			continue;
		ac_radar_cs_line(c, line, AC_RADAR_LINE);
		ac_info(ac, "J9-36-F: %s\n", line);
		for (j = 0; j < 4 + AC_RV_N; j++)
			if (ac_radar_b_line(r, c, j, line, AC_RADAR_LINE))
				ac_info(ac, "J9-36%s: %s\n",
					j == 0 ? "b-F1" : j == 1 ? "b-F2" :
					j == 2 ? "b-F4" : j < 3 + AC_RV_N ?
					"b-F5" : "c-C", line);
	}
	kfree(line);
}

/*
 * Watchdog, every second: J9-36-S (and R8, F, W) lines at 10 s, then every
 * ac_radar_stat_s seconds
 */
void brcms_ac_radar_turn(struct brcms_ac *ac)
{
	struct brcms_ac_radar *r = ac->radar;
	uint every = READ_ONCE(ac_radar_stat_s);
	u32 ds;

	if (!r || ac->band_2g || !r->tables)
		return;
	if (ac->wd_ticks != 10 && (!every || ac->wd_ticks % every))
		return;
	ds = r->scans - r->scans_turn;
	ac_info(ac, "J9-36-S: %s on chanspec %04x (arming %u, %u mismatched, %u refused; %u tunes without arming): %u scans (+%u), MAC not suspended %u; lots %u, dropped after a tune %u, under 5 pulses %u, fill above 512 %u (purged %u), fill at 512 %u, fill not a multiple of 4 %u, highest fill %u, highest after the emptying %u, most pulses in a lot %u; pulses %llu (+%llu, %llu without the flag), instants not increasing %u; durations <1 %u, <2 %u, <5 %u, <10 %u, <20 %u, <50 %u, <100 %u, <200 %u, <400 %u, longer %u us; modulation %d..%d (%u %u %u %u %u)\n",
		r->armed ? "armed" : r->regs_set ? "DISARMED (registers set)" :
		"not armed", ac->chanspec, r->arms, r->arm_bad, r->arm_refused,
		r->tunes_kept, r->scans, ds, r->nosusp, r->lots, r->lots_tune,
		r->lots_small, r->lots_over, r->lots_purged, r->fill_cap,
		r->fill_odd, r->fill_max, r->after_max, r->lot_max, r->pulses,
		r->pulses - r->pulses_turn, r->pulses_noflag, r->disorder,
		r->dur_hist[0], r->dur_hist[1], r->dur_hist[2], r->dur_hist[3],
		r->dur_hist[4], r->dur_hist[5], r->dur_hist[6], r->dur_hist[7],
		r->dur_hist[8], r->dur_hist[9], r->fm_min, r->fm_max,
		r->fm_hist[0], r->fm_hist[1], r->fm_hist[2], r->fm_hist[3],
		r->fm_hist[4]);
	ac_radar_summary(ac, NULL);
	ac_radar_dfs_lines(ac);
	r->scans_turn = r->scans;
	r->pulses_turn = r->pulses;
}

/* ---------------------------------------------------------------------- */
/* debugfs: /sys/kernel/debug/ieee80211/phyN/a1470/radar                   */
/* ---------------------------------------------------------------------- */

static int ac_radar_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	struct brcms_ac_radar *r = ac->radar;
	char *line;
	u32 n, i;
	int k;

	mutex_lock(&ac->mtx);
	seq_printf(s, "detector (clean-room spec 36): %s; tables %s; retune %u, drain %u, purge %u, log lines left %u\n",
		   r->armed ? "ARMED" : r->regs_set ? "disarmed, registers set" :
		   "not armed", r->tables ? "loaded" : "MISSING",
		   ac_radar_retune, ac_radar_drain, ac_radar_purge,
		   ac_radar_log);
	seq_printf(s, "armings %u (mismatched %u, refused %u) last on chanspec %04x, threshold 0 %04x; tunes without arming %u; chanspec now %04x\n",
		   r->arms, r->arm_bad, r->arm_refused, r->arm_cs, r->t0,
		   r->tunes_kept, ac->chanspec);
	seq_printf(s, "scans %u (MAC not suspended %u); lots %u (dropped %u, small %u, fill > 512 %u, purged %u); fill at 512 %u, not a multiple of 4 %u, highest %u (after emptying %u); most pulses in a lot %u\n",
		   r->scans, r->nosusp, r->lots, r->lots_tune, r->lots_small,
		   r->lots_over, r->lots_purged, r->fill_cap, r->fill_odd,
		   r->fill_max, r->after_max, r->lot_max);
	seq_puts(s, "last fill levels (before -> after):");
	for (k = 0; k < ARRAY_SIZE(r->fills); k++) {
		int j = (r->fi + k) % ARRAY_SIZE(r->fills);

		seq_printf(s, " %u->%u", r->fills[j], r->afters[j]);
	}
	seq_puts(s, "\n");
	seq_printf(s, "pulses %llu (without the flag %llu), instants not increasing %u\n",
		   r->pulses, r->pulses_noflag, r->disorder);
	seq_puts(s, "durations (us):");
	for (k = 0; k < AC_RADAR_NDUR - 1; k++)
		seq_printf(s, " <%u %u", ac_radar_dur_ub[k], r->dur_hist[k]);
	seq_printf(s, " longer %u\n", r->dur_hist[AC_RADAR_NDUR - 1]);
	seq_printf(s, "modulation %d..%d; < -128 %u, -128..-17 %u, -16..16 %u, 17..128 %u, > 128 %u\n",
		   r->fm_min, r->fm_max, r->fm_hist[0], r->fm_hist[1],
		   r->fm_hist[2], r->fm_hist[3], r->fm_hist[4]);
	ac_radar_summary(ac, s);
	for (k = 0; k < 3; k++) {
		seq_printf(s, "R8 bins %u MHz:", 20 << k);
		for (i = 0; i < AC_RADAR_NBIN; i++)
			seq_printf(s, " %u", r->bin[k][i]);
		seq_puts(s, "\n");
	}
	if (ac->hw_up && ac->clk && ac->chanspec && AC_CS_IS_5G(ac->chanspec)) {
		u16 fl;

		brcms_ac_mac_suspend(ac);
		fl = rd(ac, AC_RADAR_FILL);
		seq_printf(s, "now: 0x251 %04x, 0x255 %04x, 0x256 %04x, 0x2ed %04x, 0x2f1 %04x, SHM 0x66 %04x, host flags 1 %04x\n",
			   fl, rd(ac, AC_RADAR_TH0), rd(ac, AC_RADAR_TH1),
			   rd(ac, 0x2ed), rd(ac, 0x2f1),
			   brcms_ac_read_shm(ac, AC_M_RADAR),
			   brcms_ac_read_shm(ac, AC_M_HOST_FLAGS1));
		brcms_ac_mac_enable(ac);
	}
	line = kmalloc(AC_RADAR_LINE, GFP_KERNEL);
	if (line) {
		ac_radar_dfs_head(r, line, AC_RADAR_LINE);
		seq_printf(s, "%s\n", line);
		for (k = 0; k < AC_RT_N; k++)
			if (ac_radar_tm_line(r, k, line, AC_RADAR_LINE))
				seq_printf(s, "%s\n", line);
		ac_radar_log_line(r, line, AC_RADAR_LINE);
		seq_printf(s, "%s\n", line);
		for (k = 0; r->dfs && k < AC_DFS_NTYPES; k++) {
			ac_radar_type_line(r, k, line, AC_RADAR_LINE);
			seq_printf(s, "%s\n", line);
		}
		for (k = 0; k < AC_RV_N; k++) {
			if (!r->way[k].dfs)
				continue;
			ac_radar_way_line(r, k, line, AC_RADAR_LINE);
			seq_printf(s, "%s\n", line);
		}
		for (k = 0; k <= AC_RADAR_NCS; k++) {
			const struct brcms_ac_radar_cs *c = k < AC_RADAR_NCS ?
							    &r->cst[k] : &r->cst_other;
			int j;

			if (k < AC_RADAR_NCS ? !c->cs : !c->scans)
				continue;
			ac_radar_cs_line(c, line, AC_RADAR_LINE);
			seq_printf(s, "%s\n", line);
			for (j = 0; j < 4 + AC_RV_N; j++)
				if (ac_radar_b_line(r, c, j, line, AC_RADAR_LINE))
					seq_printf(s, "%s\n", line);
		}
		kfree(line);
	}
	n = min_t(u32, r->hit_n, AC_RADAR_NHIT);
	seq_printf(s, "candidates %u in all, every detector (NOT signalled); last %u (seconds since boot, chanspec, detector, G1 kept, ETSI type, PRI us, pulses matching, not matching, instant us):\n",
		   r->hit_n, n);
	for (i = 0; i < n; i++) {
		const struct brcms_ac_radar_hit *e =
			&r->hits[(r->hit_n - n + i) % AC_RADAR_NHIT];

		seq_printf(s, "%llu %04x \"%s\" %u %u %u %u %u %llu\n", e->boot_s,
			   e->cs, ac_rv_name[e->way], e->kept, e->h.type,
			   e->h.pri, e->h.count, e->h.falses, e->us);
	}
	n = min_t(u32, r->ring_n, AC_RADAR_SHOW);
	seq_printf(s, "last %u pulses (instant in 50 ns steps, duration in steps, modulation, flag, chanspec, words A B C D):\n",
		   n);
	for (i = 0; i < n; i++) {
		const struct brcms_ac_radar_pulse *p =
			&r->ring[(r->ring_i + AC_RADAR_RING - n + i) % AC_RADAR_RING];

		seq_printf(s, "%llu %u %d %u %04x %04x %04x %04x %04x\n", p->t,
			   p->dur, p->fm, p->flag, p->cs, p->w[0], p->w[1],
			   p->w[2], p->w[3]);
	}
	mutex_unlock(&ac->mtx);
	return 0;
}

static int ac_radar_open(struct inode *inode, struct file *f)
{
	return single_open(f, ac_radar_show, inode->i_private);
}

/* "arm", "disarm" (R9), "reset" (counters) */
static ssize_t ac_radar_write(struct file *f, const char __user *ubuf,
			      size_t len, loff_t *ppos)
{
	struct brcms_ac *ac = ((struct seq_file *)f->private_data)->private;
	struct brcms_ac_radar *r = ac->radar;
	char buf[16] = { 0 };
	int ret = len, k;

	if (copy_from_user(buf, ubuf, min(len, sizeof(buf) - 1)))
		return -EFAULT;
	strim(buf);
	mutex_lock(&ac->mtx);
	if (!strcmp(buf, "reset")) {
		r->scans = r->nosusp = r->lots = r->lots_tune = 0;
		r->lots_over = r->lots_small = r->lots_purged = 0;
		r->fill_odd = r->fill_cap = r->fill_max = r->after_max = 0;
		r->lot_max = r->disorder = 0;
		r->pulses = r->pulses_noflag = r->pulses_turn = 0;
		r->scans_turn = 0;
		memset(r->dur_hist, 0, sizeof(r->dur_hist));
		memset(r->fm_hist, 0, sizeof(r->fm_hist));
		memset(r->pair, 0, sizeof(r->pair));
		memset(r->pair_ctrl, 0, sizeof(r->pair_ctrl));
		memset(r->bin, 0, sizeof(r->bin));
		r->fm_seen = false;
		r->ring_n = r->ring_i = 0;
		r->given = r->nogive_disarmed = r->nogive_off = 0;
		r->nogive_mode = 0;
		r->width_capped = r->sort_ns = 0;
		r->base_tune = r->base_gap = r->base_cs = r->sort_ns_max = 0;
		memset(r->tm, 0, sizeof(r->tm));
		r->b_lines = 0;
		spin_lock(&r->lg.lock);
		r->lg.lines = r->lg.dropped = r->lg.batches = 0;
		r->lg.batch_lines_max = r->lg.ns_max = 0;
		r->lg.ns = 0;
		spin_unlock(&r->lg.lock);
		memset(r->cst, 0, sizeof(r->cst));
		memset(&r->cst_other, 0, sizeof(r->cst_other));
		r->hit_n = 0;
		/* pass 8: journal of the bursts, candidate lots */
		r->bj_n = 0;
		r->cand_n = 0;
		brcms_ac_rb_init(&r->rb, r->rb.gap_max, r->rb.min_n);
		r->rb_quiet_ms = 0;
		for (k = 0; k < AC_RV_N; k++) {
			struct brcms_ac_radar_way *w = &r->way[k];

			w->given = 0;
			w->over = 0;
			w->over_pulses = 0;
			memset(&w->g, 0, sizeof(w->g));
			if (w->dfs) {
				brcms_ac_dfs_clear_stats(w->dfs);
				brcms_ac_dfs_reset(w->dfs);
			}
		}
		ac_info(ac, "J9-36: counters reset (state of the pattern detectors and their guards G1 dropped too: the next candidate of each is a first one)\n");
	} else if (!ac->hw_up || !ac->clk || !ac->chanspec ||
		   !AC_CS_IS_5G(ac->chanspec) || !r->tables) {
		ret = -ENETDOWN;
	} else if (!strcmp(buf, "arm")) {
		brcms_ac_mac_suspend(ac);
		if (!ac_radar_arm(ac, "debugfs"))
			ret = -EBUSY;
		brcms_ac_mac_enable(ac);
	} else if (!strcmp(buf, "disarm")) {
		brcms_ac_mac_suspend(ac);
		ac_radar_disarm(ac);
		brcms_ac_mac_enable(ac);
	} else {
		ret = -EINVAL;
	}
	mutex_unlock(&ac->mtx);
	return ret;
}

static const struct file_operations ac_radar_fops = {
	.owner = THIS_MODULE,
	.open = ac_radar_open,
	.read = seq_read,
	.write = ac_radar_write,
	.llseek = seq_lseek,
	.release = single_release,
};

/*
 * Pass 8: /sys/kernel/debug/ieee80211/phyN/a1470/radar_bursts, the journal
 * of the bursts, oldest first (instants and durations in steps of 50 ns,
 * gaps and spans in us)
 */
static int ac_radar_bursts_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	struct brcms_ac_radar *r = ac->radar;
	u32 n, i, ms;
	u64 sec;

	mutex_lock(&ac->mtx);
	n = min_t(u32, r->bj_n, AC_RADAR_NBJ);
	seq_printf(s, "bursts of %s pulses, cut over %u ms, kept from %u pulses: pulses given %llu, opened %u, kept %u (journalled %u, the last %u here), too small %u, cut at %u pulses %u; open now %u pulses\n",
		   ac_radar_burst_raw ? "raw" : "filtered (P0..P8)",
		   clamp_t(uint, ac_radar_burst_gap_ms, 1, 1000), r->rb.min_n,
		   r->rb.pulses, r->rb.opened, r->rb.kept, r->bj_n, n,
		   r->rb.small, AC_RB_MAXP, r->rb.cut, r->rb.n);
	seq_puts(s, "columns: seconds since boot of the scan that opened it, chanspec, pulses, span us, duration min/median/max steps, modulation min..max, three most frequent gaps (us x count) of all gaps, ms since the previous burst of the chanspec, us since the previous burst of the same time base (0: none), cut\n");
	for (i = 0; i < n; i++) {
		const struct brcms_ac_rb_rec *b =
			&r->bj[(r->bj_n - n + i) % AC_RADAR_NBJ];

		sec = div_u64_rem(b->boot_ms, 1000, &ms);
		seq_printf(s, "%llu.%03u %04x %u %llu %u/%u/%u %d..%d %u.%02ux%u %u.%02ux%u %u.%02ux%u /%u %llu %llu%s\n",
			   sec, ms, b->cs, b->n, div_u64(b->span, 20), b->dur_min,
			   b->dur_med, b->dur_max, b->fm_min, b->fm_max,
			   AC_US(b->gap[0]), b->gap_n[0], AC_US(b->gap[1]),
			   b->gap_n[1], AC_US(b->gap[2]), b->gap_n[2], b->gaps,
			   b->since_ms, div_u64(b->since, 20),
			   b->cut ? " cut" : "");
	}
	mutex_unlock(&ac->mtx);
	return 0;
}

/*
 * Pass 8: /sys/kernel/debug/ieee80211/phyN/a1470/radar_cand, the raw pulses
 * of the last candidate lots and of the lot before each
 */
static int ac_radar_cand_show(struct seq_file *s, void *unused)
{
	struct brcms_ac *ac = s->private;
	struct brcms_ac_radar *r = ac->radar;
	u32 n, i, j, ms;
	int k;

	mutex_lock(&ac->mtx);
	n = r->cand ? min_t(u32, r->cand_n, AC_RADAR_NCAND) : 0;
	seq_printf(s, "candidate lots %u in all, the last %u here (NOT signalled); pulses: instant (50 ns steps), duration (steps), modulation\n",
		   r->cand_n, n);
	for (i = 0; i < n; i++) {
		const struct brcms_ac_radar_cand *c =
			&r->cand[(r->cand_n - n + i) % AC_RADAR_NCAND];
		u64 sec = div_u64_rem(c->boot_ms, 1000, &ms);

		seq_printf(s, "lot %u at %llu.%03u s, chanspec %04x, ways %x:",
			   c->lot, sec, ms, c->cs, c->ways);
		for (k = 0; k < AC_RV_N; k++)
			if (c->ways & BIT(k))
				seq_printf(s, " %s type %u PRI %u us;",
					   ac_rv_name[k], c->type[k], c->pri[k]);
		seq_printf(s, " %u raw pulses, %u left by P0..P8; removed:", c->n,
			   c->nf);
		for (k = 0; k < AC_RF_NRULE; k++)
			seq_printf(s, " %s %u%s", brcms_ac_rf_rule_name[k],
				   c->removed[k], k == AC_RF_NRULE - 1 ? "" : ",");
		seq_printf(s, "\n lot before (%u):", c->n_prev);
		for (j = 0; j < c->n_prev; j++)
			seq_printf(s, " %llu %u %d;", c->prev[j].t, c->prev[j].dur,
				   c->prev[j].fm);
		seq_printf(s, "\n lot (%u):", c->n);
		for (j = 0; j < c->n; j++)
			seq_printf(s, " %llu %u %d;", c->p[j].t, c->p[j].dur,
				   c->p[j].fm);
		seq_puts(s, "\n");
	}
	mutex_unlock(&ac->mtx);
	return 0;
}

static int ac_radar_bursts_open(struct inode *inode, struct file *f)
{
	return single_open(f, ac_radar_bursts_show, inode->i_private);
}

static int ac_radar_cand_open(struct inode *inode, struct file *f)
{
	return single_open(f, ac_radar_cand_show, inode->i_private);
}

static const struct file_operations ac_radar_bursts_fops = {
	.owner = THIS_MODULE,
	.open = ac_radar_bursts_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

static const struct file_operations ac_radar_cand_fops = {
	.owner = THIS_MODULE,
	.open = ac_radar_cand_open,
	.read = seq_read,
	.llseek = seq_lseek,
	.release = single_release,
};

void brcms_ac_radar_debugfs(struct brcms_ac *ac, struct dentry *dir)
{
	if (IS_ERR_OR_NULL(dir) || !ac->radar || ac->band_2g)
		return;
	debugfs_create_file("radar", 0600, dir, ac, &ac_radar_fops);
	debugfs_create_file("radar_bursts", 0400, dir, ac, &ac_radar_bursts_fops);
	debugfs_create_file("radar_cand", 0400, dir, ac, &ac_radar_cand_fops);
}
