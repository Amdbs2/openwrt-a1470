/* SPDX-License-Identifier: ISC */
/*
 * Copyright (c) 2012 Neratec Solutions AG
 *
 * Permission to use, copy, modify, and/or distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

/*
 * ETSI pattern detector, ported from the DFS pattern detector of Linux
 * (drivers/net/wireless/ath/dfs_pattern_detector.c and dfs_pri_detector.c,
 * backports 7.2, Neratec Solutions AG, ISC). See ac_dfs.c.
 */

#ifndef BRCMS_AC_DFS_H
#define BRCMS_AC_DFS_H

#include <linux/types.h>

#define AC_DFS_NTYPES		7	/* ETSI EN 301 893 v1.5.1 types 0 to 6 */

struct brcms_ac_dfs_type_stats {
	u64 width_out;		/* pulse width outside the type's window */
	u64 too_close;		/* under the PRI tolerance after the last one */
	u64 taken;		/* went through the PRI matching */
	u32 detections;
	u32 seq_full;		/* sequence store full: detector reset */
	u32 seq_max;		/* most sequences alive at once */
};

struct brcms_ac_dfs_hit {
	u8 type;		/* ETSI type id */
	u32 pri;		/* us */
	u32 count;
	u32 falses;
};

struct brcms_ac_dfs;

struct brcms_ac_dfs *brcms_ac_dfs_create(u32 seq_max);
void brcms_ac_dfs_destroy(struct brcms_ac_dfs *d);
void brcms_ac_dfs_reset(struct brcms_ac_dfs *d);
bool brcms_ac_dfs_add(struct brcms_ac_dfs *d, u64 ts, u8 width, bool chirp,
		      struct brcms_ac_dfs_hit *hit);
const struct brcms_ac_dfs_type_stats *
brcms_ac_dfs_stats(const struct brcms_ac_dfs *d, int i);
u32 brcms_ac_dfs_backwards(const struct brcms_ac_dfs *d);
u32 brcms_ac_dfs_seq_now(const struct brcms_ac_dfs *d, int i);
u64 brcms_ac_dfs_steps(const struct brcms_ac_dfs *d);
void brcms_ac_dfs_lot_mark(struct brcms_ac_dfs *d);
u32 brcms_ac_dfs_lot_peak(const struct brcms_ac_dfs *d, int i);
u32 brcms_ac_dfs_queued(const struct brcms_ac_dfs *d, int i);
void brcms_ac_dfs_clear_stats(struct brcms_ac_dfs *d);
u8 brcms_ac_dfs_type_id(int i);
void brcms_ac_dfs_type_desc(int i, u8 *wmin, u8 *wmax, u16 *pmin, u16 *pmax,
			    u8 *ppb, u8 *thresh);

#endif /* BRCMS_AC_DFS_H */
