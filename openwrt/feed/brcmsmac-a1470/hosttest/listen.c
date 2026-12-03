// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * Host test of the second barrier of the listen-only channels (J9, pass 8):
 * ../src/brcmsmac/ac_listen_rule.c, the rule every path of the driver that
 * may emit asks itself. Build and run on the PC, from the package
 * directory:
 *
 *   cc -O2 -Wall -std=gnu2x -I hosttest -I src/brcmsmac \
 *      -include linux/kernel.h src/brcmsmac/ac_listen_rule.c \
 *      hosttest/listen.c -o /tmp/listen && /tmp/listen
 *
 * Checked, every case printed, the exit code is the number of failures:
 *  - the listen-only channels are 52 to 64 and 100 to 140 by 4, nothing
 *    else (36 to 48 and 144 are not);
 *  - a chanspec is listen-only when one of its 20 MHz parts is; the wide
 *    centres given are those of the project decision (no 80 MHz block on 132 to
 *    144, no 40 MHz pair 140/144);
 *  - on a listen-only chanspec (or with the state "on", or the chanspec
 *    asked listen-only), every path that may emit is refused: frame,
 *    interface other than monitor, BSS start, idle measurement, loop, IQ
 *    calibration, J5 test, test frames; on 36 to 48 none is;
 *  - a tune to a listen-only chanspec is refused without ac_radar_listen,
 *    after a SAFETY alert, with an interface other than monitor, with
 *    frames posted; a tune to 36 to 48 is never refused by this rule.
 */
#include <stdio.h>
#include "ac_listen_rule.h"

static int failures;

static void check(bool ok, const char *what)
{
	if (!ok) {
		printf("  FAIL %s\n", what);
		failures++;
	}
}

static u16 cs20(unsigned int c)
{
	return 0xc000 | AC_LS_CS_BW20 | c;
}

static u16 cs40(unsigned int centre, unsigned int sb)
{
	return 0xc000 | AC_LS_CS_BW40 | sb << 8 | centre;
}

static u16 cs80(unsigned int centre, unsigned int sb)
{
	return 0xc000 | AC_LS_CS_BW80 | sb << 8 | centre;
}

int main(void)
{
	static const unsigned int listen[] = { 52, 56, 60, 64, 100, 104, 108,
		112, 116, 120, 124, 128, 132, 136, 140 };
	struct brcms_ac_ls_state s;
	unsigned int c, i, n = 0;
	char what[160];
	int p;

	/* channels */
	for (c = 1; c <= 200; c++) {
		bool want = false;

		for (i = 0; i < sizeof(listen) / sizeof(listen[0]); i++)
			want |= c == listen[i];
		snprintf(what, sizeof(what), "channel %u listen-only: %u, expected %u",
			 c, brcms_ac_ls_chan(c), want);
		check(brcms_ac_ls_chan(c) == want, what);
		n += want;
	}
	printf("listen-only channels: %u (expected 15)\n", n);
	check(n == 15, "15 listen-only channels");
	for (c = 36; c <= 48; c += 4)
		check(brcms_ac_ls_tx_chan(c) && !brcms_ac_ls_cs(cs20(c)),
		      "36 to 48 may emit and are not listen-only");
	check(!brcms_ac_ls_cs(cs40(38, 0)) && !brcms_ac_ls_cs(cs40(46, 1)) &&
	      !brcms_ac_ls_cs(cs80(42, 3)), "38, 46, 42 not listen-only");
	check(!brcms_ac_ls_cs(0x1000 | 1) && !brcms_ac_ls_cs(0x1000 | 13),
	      "2.4 GHz never listen-only");
	check(!brcms_ac_ls_cs(cs20(144)) && !brcms_ac_ls_cs(cs20(149)),
	      "144 and 149 not listen-only (outside the project decision)");

	/* wide centres */
	printf("40 MHz centres:");
	for (i = 0; i < sizeof(listen) / sizeof(listen[0]); i++)
		printf(" %u->%u", listen[i], brcms_ac_ls_centre(listen[i], 40));
	printf("\n80 MHz centres:");
	for (i = 0; i < sizeof(listen) / sizeof(listen[0]); i++)
		printf(" %u->%u", listen[i], brcms_ac_ls_centre(listen[i], 80));
	printf("\n");
	check(brcms_ac_ls_centre(52, 40) == 54 && brcms_ac_ls_centre(56, 40) == 54 &&
	      brcms_ac_ls_centre(136, 40) == 134 && !brcms_ac_ls_centre(140, 40),
	      "40 MHz pairs, none for 140");
	check(brcms_ac_ls_centre(52, 80) == 58 && brcms_ac_ls_centre(64, 80) == 58 &&
	      brcms_ac_ls_centre(100, 80) == 106 && brcms_ac_ls_centre(112, 80) == 106 &&
	      brcms_ac_ls_centre(116, 80) == 122 && brcms_ac_ls_centre(128, 80) == 122,
	      "80 MHz blocks 58, 106, 122");
	for (c = 132; c <= 140; c += 4)
		check(!brcms_ac_ls_centre(c, 80), "no 80 MHz block on 132 to 140");
	check(!brcms_ac_ls_centre(36, 20) && !brcms_ac_ls_centre(44, 80),
	      "no listen-only centre for 36 to 48");
	check(brcms_ac_ls_cs(cs40(54, 0)) && brcms_ac_ls_cs(cs80(58, 2)) &&
	      brcms_ac_ls_cs(cs80(122, 0)) && brcms_ac_ls_cs(cs40(134, 1)),
	      "wide listen-only chanspecs");

	/* paths that may emit */
	for (p = 0; p < AC_LS_NPATH; p++) {
		if (p == AC_LS_TUNE)
			continue;
		s = (struct brcms_ac_ls_state){ .param = true, .idle = true,
						.cs = cs20(36) };
		check(!brcms_ac_ls_refuse(&s, p), "a path refused on 36");
		s.cs = cs80(42, 1);
		check(!brcms_ac_ls_refuse(&s, p), "a path refused on 42/80");
		s.cs = cs20(120);
		snprintf(what, sizeof(what), "%s allowed on 120",
			 brcms_ac_ls_path_name[p]);
		check(brcms_ac_ls_refuse(&s, p) != NULL, what);
		s.cs = cs80(106, 3);
		check(brcms_ac_ls_refuse(&s, p) != NULL, "a path allowed on 106/80");
		s.cs = cs20(36);
		s.on = true;	/* set before the tune, cleared after the silence */
		snprintf(what, sizeof(what), "%s allowed with the state on",
			 brcms_ac_ls_path_name[p]);
		check(brcms_ac_ls_refuse(&s, p) != NULL, what);
		s.on = false;
		s.param = false;	/* the rule does not depend on the parameter */
		s.cs = cs20(52);
		check(brcms_ac_ls_refuse(&s, p) != NULL,
		      "a path allowed on 52 without the parameter");
		printf("path %-30s refused on 120: %s\n", brcms_ac_ls_path_name[p],
		       brcms_ac_ls_refuse(&(struct brcms_ac_ls_state){
			       .cs = cs20(120) }, p) ? "yes" : "NO");
	}

	/* tunes */
	s = (struct brcms_ac_ls_state){ .param = true, .idle = true,
					.cs = cs20(36), .target = cs20(120) };
	check(!brcms_ac_ls_refuse(&s, AC_LS_TUNE), "tune to 120, monitor alone");
	s.target = cs80(58, 1);
	check(!brcms_ac_ls_refuse(&s, AC_LS_TUNE), "tune to 58/80, monitor alone");
	s.target = cs20(120);
	s.param = false;
	check(brcms_ac_ls_refuse(&s, AC_LS_TUNE) != NULL, "tune without the parameter");
	s.param = true;
	s.dead = true;
	check(brcms_ac_ls_refuse(&s, AC_LS_TUNE) != NULL, "tune after a SAFETY alert");
	s.dead = false;
	s.vif = true;
	check(brcms_ac_ls_refuse(&s, AC_LS_TUNE) != NULL,
	      "tune with a station or access point interface");
	printf("tune to 120 with an interface: %s\n", brcms_ac_ls_refuse(&s, AC_LS_TUNE));
	s.vif = false;
	s.idle = false;
	check(brcms_ac_ls_refuse(&s, AC_LS_TUNE) != NULL, "tune with frames posted");
	s = (struct brcms_ac_ls_state){ .dead = true, .vif = true, .idle = false,
					.cs = cs20(120), .on = true,
					.target = cs20(36) };
	check(!brcms_ac_ls_refuse(&s, AC_LS_TUNE), "tune back to 36 refused");
	s.target = cs80(42, 0);
	check(!brcms_ac_ls_refuse(&s, AC_LS_TUNE), "tune back to 42/80 refused");

	printf("%d failure%s\n", failures, failures == 1 ? "" : "s");
	return failures;
}
