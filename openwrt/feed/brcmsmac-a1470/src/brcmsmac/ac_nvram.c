// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: board calibration of one radio, read from the board
 * NVRAM block that the device tree designates (u-boot,env layout on the
 * apple-nvram partition), with the formats, fallbacks and checks of
 * clean-room spec 10.
 *
 * Specification: clean-room spec 10 of the a1470 project.
 * No board value is in this file.
 *
 * Device tree, in the PCI device node of the radio (wifi@0,0):
 *   nvmem = <&apple_nvram>;  nvmem-names = "nvram";
 *   apple,nvram-prefix = "pci/1/0/";
 *   apple,band = "5g";          (or "2g")
 */

#include <linux/crc32.h>
#include <linux/etherdevice.h>
#include <linux/kernel.h>
#include <linux/nvmem-consumer.h>
#include <linux/of.h>
#include <linux/pci.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/ctype.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define AC_ENV_SIZE		0x8000	/* env-size of the DT layout (etape-2 §4.2) */
#define AC_BLOCK_MAX		0x8000	/* check C2 */

#define BFL_EXTLNA		0x00001000	/* boardflags bit 12 */
#define BFL_EXTLNA_5GHZ		0x10000000	/* boardflags bit 28 */

#define DEVID_2G		0x43a1
#define DEVID_5G		0x43a2

/* The private list of the radio: name=value entries, prefix removed */
struct ac_nv {
	char *buf;		/* entries back to back, each NUL-terminated */
	size_t len;
	unsigned int n;
	unsigned int odd;	/* values with a leading 0 or trailing chars (A16) */
};

static const char *ac_nv_get(const struct ac_nv *nv, const char *name)
{
	size_t l = strlen(name);
	const char *p;

	/* first entry that starts with name followed by '=' (§2.4) */
	for (p = nv->buf; p < nv->buf + nv->len && *p; p += strlen(p) + 1)
		if (!strncmp(p, name, l) && p[l] == '=')
			return p + l + 1;
	return NULL;
}

/*
 * One integer (§3.1): leading blanks, sign, base 16/8/10 by prefix, digits
 * up to the first non-digit, 32 bits unsigned, overflow = 0xFFFFFFFF.
 */
static u32 ac_parse_u32(struct ac_nv *nv, const char *s, const char **end)
{
	unsigned int base = 10;
	bool neg = false;
	u64 v = 0;
	bool over = false;
	int d;

	s = skip_spaces(s);
	if (*s == '+' || *s == '-')
		neg = *s++ == '-';
	if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
		base = 16;
		s += 2;
	} else if (s[0] == '0' && isdigit(s[1])) {
		base = 8;
		nv->odd++;
	}
	for (;; s++) {
		d = hex_to_bin(*s);
		if (d < 0 || d >= base)
			break;
		v = v * base + d;
		if (v > U32_MAX)
			over = true;
	}
	if (end)
		*end = s;
	if (over)
		return U32_MAX;
	return neg ? (u32)-(s64)v : (u32)v;
}

static bool ac_nv_has(const struct ac_nv *nv, const char *name)
{
	return ac_nv_get(nv, name) != NULL;
}

/* Scalar; def if absent (§3.1, step 6) */
static u32 ac_nv_u32(struct ac_nv *nv, const char *name, u32 def)
{
	const char *v = ac_nv_get(nv, name), *end;
	u32 r;

	if (!v)
		return def;
	r = ac_parse_u32(nv, v, &end);
	if (*end)
		nv->odd++;
	return r;
}

/* Element idx of a comma-separated list; def past the end (§3.2) */
static u32 ac_nv_list(struct ac_nv *nv, const char *name, unsigned int idx,
		      u32 def)
{
	const char *v = ac_nv_get(nv, name), *end;
	unsigned int i;
	u32 r;

	if (!v || !*v)
		return def;
	for (i = 0; ; i++) {
		r = ac_parse_u32(nv, v, &end);
		if (i == idx)
			return r;
		v = strchr(end, ',');
		if (!v)
			return def;
		v++;
	}
}

static unsigned int ac_nv_listlen(const struct ac_nv *nv, const char *name)
{
	const char *v = ac_nv_get(nv, name);
	unsigned int n = 1;

	if (!v)
		return 0;
	if (!*v)
		return 0;
	for (; *v; v++)
		if (*v == ',')
			n++;
	return n;
}

static s32 ac_sext(u32 v, unsigned int bits)
{
	return sign_extend32(v, bits - 1);
}

/* ---------------------------------------------------------------------- */

/*
 * apple-sku, outside the prefixes of the radios (clean-room spec 23 §3.3, R1): copied
 * for the log only; the driver applies no Apple country table.
 */
static void ac_nv_sku(struct brcms_ac *ac, const u8 *env, size_t size)
{
	static const char key[] = "apple-sku=";
	size_t off = 4, l;
	const char *e;

	strscpy(ac->cal.apple_sku, "(absent)", sizeof(ac->cal.apple_sku));
	while (off < size && env[off]) {
		e = (const char *)env + off;
		l = strnlen(e, size - off);
		if (off + l >= size)
			break;
		if (l >= sizeof(key) - 1 && !strncmp(e, key, sizeof(key) - 1)) {
			strscpy(ac->cal.apple_sku, e + sizeof(key) - 1,
				sizeof(ac->cal.apple_sku));
			return;
		}
		off += l + 1;
	}
}

/* Copy of the radio's block from the whole NVRAM (§2.3) */
static int ac_nv_copy(struct brcms_ac *ac, struct ac_nv *nv, const u8 *env,
		      size_t size, const char *prefix, u32 *names_crc)
{
	size_t pl = strlen(prefix), off = 4, l;
	const char *e;
	char *dst;

	nv->buf = kzalloc(AC_BLOCK_MAX + 1, GFP_KERNEL);
	if (!nv->buf)
		return -ENOMEM;
	dst = nv->buf;
	*names_crc = ~0;

	while (off < size && env[off]) {
		e = (const char *)env + off;
		l = strnlen(e, size - off);
		if (off + l >= size)
			break;
		if (l > pl && !strncmp(e, prefix, pl)) {
			if (dst + (l - pl) + 1 > nv->buf + AC_BLOCK_MAX) {
				ac_err(ac, "nvram: block of %s over 32 KiB (C2)\n",
				       prefix);
				return -E2BIG;
			}
			memcpy(dst, e + pl, l - pl);
			*names_crc = crc32_le(*names_crc, e + pl,
					      strcspn(e + pl, "="));
			dst += l - pl + 1;
			nv->n++;
		}
		off += l + 1;
	}
	nv->len = dst - nv->buf;
	*names_crc = ~*names_crc;
	return 0;
}

/* C4 (§2.2): 0 refused; 1..0xFF accepted; above, 1/2 then three decimals */
static bool ac_boardrev_ok(u16 r)
{
	if (r == 0)
		return false;
	if (r <= 0xff)
		return true;
	if ((r >> 12) != 1 && (r >> 12) != 2)
		return false;
	if (((r >> 8) & 0xf) < 1 || ((r >> 8) & 0xf) > 9)
		return false;
	return ((r >> 4) & 0xf) <= 9 && (r & 0xf) <= 9;
}

static void ac_read_rxgains(struct brcms_ac *ac, struct ac_nv *nv)
{
	static const char * const band[4] = { "2g", "5g", "5gm", "5gh" };
	struct brcms_ac_cal *cal = &ac->cal;
	u8 raw[4][AC_NCHAIN][3];
	char name[32];
	bool ext;
	int b, c;

	for (b = 0; b < 4; b++) {
		ext = b == 0 ? cal->boardflags & BFL_EXTLNA :
			       cal->boardflags & BFL_EXTLNA_5GHZ;
		for (c = 0; c < AC_NCHAIN; c++) {
			raw[b][c][0] = raw[b][c][2] = 0;
			if (ext) {
				snprintf(name, sizeof(name), "rxgains%selnagaina%d",
					 band[b], c);
				raw[b][c][0] = ac_nv_u32(nv, name, 0);
				snprintf(name, sizeof(name), "rxgains%strelnabypa%d",
					 band[b], c);
				raw[b][c][2] = ac_nv_u32(nv, name, 0);
			}
			snprintf(name, sizeof(name), "rxgains%strisoa%d",
				 band[b], c);
			raw[b][c][1] = ac_nv_u32(nv, name, 0);

			/* rules 3 and 4: unprogrammed mid/high copied */
			if (b >= 2 &&
			    ((!raw[b][c][0] && !raw[b][c][1] && !raw[b][c][2]) ||
			     (raw[b][c][0] == 7 && raw[b][c][1] == 15 &&
			      raw[b][c][2] == 1))) {
				cal->rxgain_elnagain[b][c] = cal->rxgain_elnagain[b - 1][c];
				cal->rxgain_trisoa[b][c] = cal->rxgain_trisoa[b - 1][c];
				cal->rxgain_trelnabyp[b][c] = cal->rxgain_trelnabyp[b - 1][c];
				continue;
			}
			snprintf(name, sizeof(name), "rxgains%selnagaina%d",
				 band[b], c);
			cal->rxgain_elnagain[b][c] = ext && ac_nv_has(nv, name) ?
				2 * raw[b][c][0] + 6 : 0;
			snprintf(name, sizeof(name), "rxgains%strisoa%d",
				 band[b], c);
			cal->rxgain_trisoa[b][c] = ac_nv_has(nv, name) ?
				2 * raw[b][c][1] + 8 : 0;
			cal->rxgain_trelnabyp[b][c] = raw[b][c][2];
		}
	}

	/* A8 ranges and A15 (sentinels of mid and high sub-bands) */
	for (b = 0; b < 4; b++)
		for (c = 0; c < AC_NCHAIN; c++)
			if (raw[b][c][0] > 7 || raw[b][c][1] > 15 ||
			    raw[b][c][2] > 1)
				ac_warn(ac, "J2b-A8: rxgains%s chain %d out of range\n",
					band[b], c);
	for (b = 2; b < 4; b++)
		for (c = 0; c < AC_NCHAIN; c++)
			ac_info(ac, "J2b-A15: rxgains%s chain %d: %s\n", band[b], c,
				((!raw[b][c][0] && !raw[b][c][1] && !raw[b][c][2]) ||
				 (raw[b][c][0] == 7 && raw[b][c][1] == 15 &&
				  raw[b][c][2] == 1)) ? "sentinel, copied" : "programmed");
}

/* Gain errors and noise levels (§5.10) */
static void ac_read_gainerr(struct brcms_ac *ac, struct ac_nv *nv)
{
	struct brcms_ac_cal *cal = &ac->cal;
	u32 g0, g1, g2, n;
	char name[32];
	int s, c;

	for (s = 0; s < 1 + AC_NSUB5G; s++) {
		if (s == 0) {
			g0 = ac_nv_u32(nv, "rxgainerr2ga0", 0) & 0x3f;
			g1 = ac_nv_u32(nv, "rxgainerr2ga1", 0) & 0x1f;
			g2 = ac_nv_u32(nv, "rxgainerr2ga2", 0) & 0x1f;
		} else {
			g0 = ac_nv_list(nv, "rxgainerr5ga0", s - 1, 0) & 0x3f;
			g1 = ac_nv_list(nv, "rxgainerr5ga1", s - 1, 0) & 0x1f;
			g2 = ac_nv_list(nv, "rxgainerr5ga2", s - 1, 0) & 0x1f;
		}
		if (g0 == 0x3f && g1 == 0x1f && g2 == 0x1f) {
			cal->rxgainerr_absent[s] = true;
			memset(cal->rxgainerr[s], 0, sizeof(cal->rxgainerr[s]));
		} else {
			cal->rxgainerr_absent[s] = false;
			cal->rxgainerr[s][0] = ac_sext(g0, 6);
			cal->rxgainerr[s][1] = ac_sext(g0, 6) + ac_sext(g1, 5);
			cal->rxgainerr[s][2] = ac_sext(g0, 6) + ac_sext(g2, 5);
		}

		for (c = 0; c < AC_NCHAIN && s == 0; c++) {
			/* RSSI board offsets (clean-room spec 12 §2.3): signed bytes, 0 if absent */
			unsigned int i;

			snprintf(name, sizeof(name), "rssicorrnorm_c%d", c);
			for (i = 0; i < 2; i++)
				cal->rssicorrnorm[c][i] =
					(s8)(ac_nv_list(nv, name, i, 0) & 0xff);
			snprintf(name, sizeof(name), "rssicorrnorm5g_c%d", c);
			for (i = 0; i < 12; i++)
				cal->rssicorrnorm5g[c][i] =
					(s8)(ac_nv_list(nv, name, i, 0) & 0xff);
		}

		for (c = 0; c < AC_NCHAIN; c++) {
			if (s == 0) {
				snprintf(name, sizeof(name), "noiselvl2ga%d", c);
				n = ac_nv_u32(nv, name, 0) & 0xff;
			} else {
				snprintf(name, sizeof(name), "noiselvl5ga%d", c);
				n = ac_nv_list(nv, name, s - 1, 0) & 0xff;
			}
			cal->noiselvl[s][c] = -70 - (s32)n;
		}
	}
}

/* Per-rate power offsets (§5.9), read only if sromrev > 10 */
static void ac_read_rate_po(struct brcms_ac *ac, struct ac_nv *nv)
{
	static const char sb[3] = { 'l', 'm', 'h' };
	struct brcms_ac_cal *cal = &ac->cal;
	char name[40];
	u32 lr;
	int i;

	if (cal->sromrev <= 10)
		return;

	cal->cckbw202gpo = ac_nv_u32(nv, "cckbw202gpo", 0);
	cal->cckbw20ul2gpo = ac_nv_u32(nv, "cckbw20ul2gpo", 0);
	/*
	 * Merge of line 2: high half = dot11agofdmhrbw202gpo; low half = each
	 * of the two low nibbles of ofdmlrbw202gpo written twice in a row
	 * (read here as n0 n0 n1 n1 from bit 0 up; consumer is J5).
	 */
	lr = ac_nv_u32(nv, "ofdmlrbw202gpo", 0);
	cal->ofdmlrbw202gpo = lr;	/* clean-room spec 23 §3.2: quartet 2 signed */
	cal->ofdm2gpo = (ac_nv_u32(nv, "dot11agofdmhrbw202gpo", 0) & 0xffff) << 16 |
			(lr & 0xf) | (lr & 0xf) << 4 |
			((lr >> 4) & 0xf) << 8 | ((lr >> 4) & 0xf) << 12;
	cal->mcsbw202gpo = ac_nv_u32(nv, "mcsbw202gpo", 0);
	cal->mcsbw402gpo = ac_nv_u32(nv, "mcsbw402gpo", 0);
	for (i = 0; i < 3; i++) {
		snprintf(name, sizeof(name), "mcsbw205g%cpo", sb[i]);
		cal->mcsbw205gpo[i] = ac_nv_u32(nv, name, 0);
		snprintf(name, sizeof(name), "mcsbw405g%cpo", sb[i]);
		cal->mcsbw405gpo[i] = ac_nv_u32(nv, name, 0);
		snprintf(name, sizeof(name), "mcsbw805g%cpo", sb[i]);
		cal->mcsbw805gpo[i] = ac_nv_u32(nv, name, 0);
		snprintf(name, sizeof(name), "mcslr5g%cpo", sb[i]);
		cal->mcslr5gpo[i] = ac_nv_u32(nv, name, 0);
		snprintf(name, sizeof(name), "sb20in80and160hr5g%cpo", sb[i]);
		cal->sb20in80and160hr5gpo[i] = ac_nv_u32(nv, name, 0);
		snprintf(name, sizeof(name), "sb20in80and160lr5g%cpo", sb[i]);
		cal->sb20in80and160lr5gpo[i] = ac_nv_u32(nv, name, 0);
		snprintf(name, sizeof(name), "sb40and80hr5g%cpo", sb[i]);
		cal->sb40and80hr5gpo[i] = ac_nv_u32(nv, name, 0);
		snprintf(name, sizeof(name), "sb40and80lr5g%cpo", sb[i]);
		cal->sb40and80lr5gpo[i] = ac_nv_u32(nv, name, 0);
	}
	cal->sb20in40hrpo = ac_nv_u32(nv, "sb20in40hrpo", 0);
	cal->sb20in40lrpo = ac_nv_u32(nv, "sb20in40lrpo", 0);
	cal->dot11agduphrpo = ac_nv_u32(nv, "dot11agduphrpo", 0);
	cal->dot11agduplrpo = ac_nv_u32(nv, "dot11agduplrpo", 0);
}

static void ac_read_power(struct brcms_ac *ac, struct ac_nv *nv)
{
	struct brcms_ac_cal *cal = &ac->cal;
	char name[32];
	int c, i;

	/* §5.7 */
	for (c = 0; c < AC_NCHAIN; c++) {
		snprintf(name, sizeof(name), "maxp2ga%d", c);
		cal->maxp2g[c] = ac_nv_u32(nv, name, 0);
		snprintf(name, sizeof(name), "maxp5ga%d", c);
		for (i = 0; i < AC_NSUB5G; i++)
			cal->maxp5g[c][i] = ac_nv_list(nv, name, i, 0);
		snprintf(name, sizeof(name), "pa2ga%d", c);
		for (i = 0; i < 3; i++)
			cal->pa2g[c][i] = ac_nv_list(nv, name, i, 0);
		snprintf(name, sizeof(name), "pa5ga%d", c);
		for (i = 0; i < 3 * AC_NSUB5G; i++)
			cal->pa5g[c][i] = ac_nv_list(nv, name, i, 0);
	}
	cal->subband5gver = ac_nv_u32(nv, "subband5gver", 4);

	/* §5.8 */
	cal->tssifloor2g = ac_nv_list(nv, "tssifloor2g", 0, 0);
	for (i = 0; i < AC_NSUB5G; i++) {
		cal->tssifloor5g[i] = ac_nv_list(nv, "tssifloor5g", i, 0);
		snprintf(name, sizeof(name), "rpcal5gb%d", i);
		cal->rpcal5g[i] = ac_nv_u32(nv, name, 0);
	}
	for (c = 0; c < AC_NCHAIN; c++) {
		snprintf(name, sizeof(name), "pdoffset40ma%d", c);
		cal->pdoffset40m[c] = ac_nv_u32(nv, name, 0);
		snprintf(name, sizeof(name), "pdoffset80ma%d", c);
		cal->pdoffset80m[c] = ac_nv_u32(nv, name, 0);
		snprintf(name, sizeof(name), "pdoffset2g40ma%d", c);
		cal->pdoffset2g40m[c] = ac_nv_u32(nv, name, 0);
	}
	cal->pdoffset2g40mvalid = ac_nv_u32(nv, "pdoffset2g40mvalid", 0);
	cal->rpcal2g = ac_nv_u32(nv, "rpcal2g", 0);
	cal->txidxcap2g = ac_nv_u32(nv, "txidxcap2g", 0);
	cal->txidxcap5g = ac_nv_u32(nv, "txidxcap5g", 0);

	ac_read_rate_po(ac, nv);
}

static void ac_read_misc(struct brcms_ac *ac, struct ac_nv *nv)
{
	struct brcms_ac_cal *cal = &ac->cal;
	const char *s;
	char name[32];
	u32 v;
	s8 t;
	int c;

	/* §5.2 */
	s = ac_nv_get(nv, "ccode");
	if (s)
		strscpy(cal->ccode, s, sizeof(cal->ccode));
	cal->regrev = ac_nv_u32(nv, "regrev", 0);

	/* §5.3 */
	v = ac_nv_u32(nv, "txchain", 0) & 0xff;
	cal->txchain = (v == 0 || v == 0xff) ? 7 : v;
	v = ac_nv_u32(nv, "rxchain", 0) & 0xff;
	cal->rxchain = (v == 0 || v == 0xff) ? 7 : v;
	v = ac_nv_u32(nv, ac->band_2g ? "aa2g" : "aa5g", 0) & 0xff;
	if (!v)
		v = ac_nv_u32(nv, ac->band_2g ? "aa0" : "aa1", 0) & 0xff;
	cal->aa = (v < 1 || v > 15) ? 3 : v;
	cal->antswitch = ac_nv_u32(nv, "antswitch", 0);
	cal->antgain_qdb = 0;
	for (c = 0; c < AC_NCHAIN; c++) {
		if (cal->sromrev >= 11)
			snprintf(name, sizeof(name), "%s%d",
				 ac->band_2g ? "agbg" : "aga", c);
		else
			snprintf(name, sizeof(name), "%s",
				 ac->band_2g ? "ag0" : "ag1");
		v = ac_nv_u32(nv, name, 0) & 0xff;
		v = (v & 0x3f) * 4 + (v >> 6);
		cal->antgain_qdb = max_t(u32, cal->antgain_qdb, v);
	}

	/* §5.4 */
	cal->femctrl = ac_nv_u32(nv, "femctrl", 0);
	cal->pdgain2g = ac_nv_u32(nv, "pdgain2g", 0);
	cal->pdgain5g = ac_nv_u32(nv, "pdgain5g", 0);

	/* §5.5 */
	v = ac_nv_u32(nv, "tempthresh", 0) & 0xff;
	cal->tempthresh = (v == 0 || v == 0xff) ? 150 : v;
	v = ac_nv_u32(nv, "temps_hysteresis", 0) & 0xff;
	cal->temps_hysteresis = (v == 0 || v == 15) ? 5 : v;
	v = ac_nv_u32(nv, "temps_period", 0);
	cal->temps_period = (v >= 1 && v <= 14) ? v : 10;
	t = (s8)(ac_nv_u32(nv, "tempoffset", 0) & 0xff);
	if (t == 0 || t == -1)
		cal->tempoffset = 0;
	else if (t > 48)
		cal->tempoffset = 16;
	else if (t < 16)
		cal->tempoffset = -16;
	else
		cal->tempoffset = t - 32;
	v = ac_nv_u32(nv, "rawtempsense", 0) & 0x1ff;
	cal->rawtempsense = v == 0x1ff ? 255 : ac_sext(v, 9);
	v = ac_nv_u32(nv, "phycal_tempdelta", 0) & 0xff;
	/* above 64: the value before the read is kept, 0 on attach (clean-room spec 10
	 * §5.5 as revised on 21/11/2026 after clean-room spec 28) */
	cal->phycal_tempdelta = v > 64 ? 0 : v;
	cal->xtalfreq = ac_nv_u32(nv, "xtalfreq", 0);

	/* §5.11: value discarded on this hardware */
	ac_nv_u32(nv, ac->band_2g ? "sar2g" : "sar5g", 0);
	cal->sar = 0x7f;

	/* §5.12: absent on the board, fallbacks */
	cal->extpagain2g = ac_nv_u32(nv, "extpagain2g", 0);
	cal->extpagain5g = ac_nv_u32(nv, "extpagain5g", 0);
	cal->cckdigfilttype = ac_nv_u32(nv, "cckdigfilttype", 1);
	for (c = 0; c < AC_NCHAIN; c++) {
		snprintf(name, sizeof(name), "pdoffsetcckma%d", c);
		cal->pdoffsetcck[c] = ac_nv_u32(nv, name, 0);
	}
	cal->antswctl = ac_nv_u32(nv, ac->band_2g ? "antswctl2g" : "antswctl5g", 0);
	if (!(cal->boardflags3 & BIT(8)))
		ac_info(ac, "femctrl from nvram not enabled (boardflags3 bit 8 clear)\n");
}

/* Assertions A7, A8, A10 to A14 of clean-room spec 10 */
static void ac_nv_assert(struct brcms_ac *ac, struct ac_nv *nv)
{
	static const char * const absent[] = {
		"extpagain2g", "extpagain5g", "cckdigfilttype", "swctrlmap_2g",
		"swctrlmapext_2g", "swctrlmap_5g", "swctrlmapext_5g",
		"rssicorrnorm_c0", "rssicorrnorm_c1", "rssicorrnorm_c2",
		"rssicorrnorm5g_c0", "rssicorrnorm5g_c1", "rssicorrnorm5g_c2",
		"pdoffsetcckma0", "pdoffsetcckma1", "pdoffsetcckma2",
		"antswctl2g", "antswctl5g", "vendid", "aa0", "aa1", "ag0", "ag1",
	};
	static const struct { const char *name; unsigned int len; } lists[] = {
		{ "pa2ga0", 3 }, { "pa2ga1", 3 }, { "pa2ga2", 3 },
		{ "pa5ga0", 12 }, { "pa5ga1", 12 }, { "pa5ga2", 12 },
		{ "maxp5ga0", 4 }, { "maxp5ga1", 4 }, { "maxp5ga2", 4 },
		{ "tssifloor5g", 4 }, { "rxgainerr5ga0", 4 },
		{ "rxgainerr5ga1", 4 }, { "rxgainerr5ga2", 4 },
		{ "noiselvl5ga0", 4 }, { "noiselvl5ga1", 4 }, { "noiselvl5ga2", 4 },
	};
	struct brcms_ac_cal *cal = &ac->cal;
	unsigned int i, bad = 0, present = 0, unprog;
	bool ok;
	int c, s;

	for (i = 0; i < ARRAY_SIZE(lists); i++)
		if (ac_nv_listlen(nv, lists[i].name) != lists[i].len) {
			ac_warn(ac, "J2b-A7: %s has %u elements, expected %u\n",
				lists[i].name, ac_nv_listlen(nv, lists[i].name),
				lists[i].len);
			bad++;
		}
	ac_info(ac, "J2b-A7: list lengths %s\n", bad ? "MISMATCH" : "ok");

	ok = cal->txchain && !(cal->txchain & ~7) &&
	     cal->rxchain && !(cal->rxchain & ~7) &&
	     ac_nv_u32(nv, "temps_period", 0) >= 1 &&
	     ac_nv_u32(nv, "temps_period", 0) <= 14 &&
	     ac_nv_u32(nv, "phycal_tempdelta", 0) <= 64 &&
	     cal->subband5gver == 4;
	ac_info(ac, "J2b-A8: txchain %x rxchain %x temps_period %u phycal_tempdelta %u subband5gver %u: %s\n",
		cal->txchain, cal->rxchain, ac_nv_u32(nv, "temps_period", 0),
		ac_nv_u32(nv, "phycal_tempdelta", 0), cal->subband5gver,
		ok ? "ok" : "OUT OF RANGE");

	ac_info(ac, "J2b-A10: boardflags %08x (bit 28 %u, bit 12 %u, bit 5 %u), boardflags2 %08x\n",
		cal->boardflags, !!(cal->boardflags & BIT(28)),
		!!(cal->boardflags & BIT(12)), !!(cal->boardflags & BIT(5)),
		cal->boardflags2);
	ac_info(ac, "J2b-A11: boardflags3 %04x (bit 7 %u, bit 8 %u)\n",
		cal->boardflags3, !!(cal->boardflags3 & BIT(7)),
		!!(cal->boardflags3 & BIT(8)));

	for (i = 0; i < ARRAY_SIZE(absent); i++)
		if (ac_nv_has(nv, absent[i])) {
			ac_warn(ac, "J2b-A12: %s is present\n", absent[i]);
			present++;
		}
	ac_info(ac, "J2b-A12: %u of the variables of §5.12 present\n", present);

	unprog = 0;
	for (c = 0; c < AC_NCHAIN; c++) {
		if (ac->band_2g) {
			for (s = 0; s < AC_NSUB5G; s++)
				unprog += cal->maxp5g[c][s] == 0xff;
		} else {
			unprog += cal->maxp2g[c] == 0xff;
		}
	}
	ac_info(ac, "J2b-A13: other band max power unprogrammed: %u of %u\n",
		unprog, ac->band_2g ? AC_NCHAIN * AC_NSUB5G : AC_NCHAIN);

	ac_info(ac, "J2b-A14: gain error absent: 2g %u, 5g %u %u %u %u\n",
		cal->rxgainerr_absent[0], cal->rxgainerr_absent[1],
		cal->rxgainerr_absent[2], cal->rxgainerr_absent[3],
		cal->rxgainerr_absent[4]);
	ac_info(ac, "J2b-A16: %u numeric values with a leading zero or trailing characters\n",
		nv->odd);
}

/* Source of the variables, A9 (§1, §2.1): the board has no SROM/OTP image */
static void ac_nv_source(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = &ac->bus->drv_cc;
	u32 sromctl = 0;
	bool cap;

	if (!cc->core)
		return;
	cap = cc->capabilities & BCMA_CC_CAP_SPROM;
	if (cc->core->id.rev > 30)
		sromctl = bcma_cc_read32(cc, BCMA_CC_SROM_CONTROL);
	ac_info(ac, "J2b-A9: cc cap bit 30 %u, srom ctl bit 0 %u: %s\n", cap,
		!!(sromctl & BCMA_CC_SROM_CONTROL_PRESENT),
		(cap && (sromctl & BCMA_CC_SROM_CONTROL_PRESENT)) ?
		"chip announces an SROM/OTP image (clean-room spec 10 Q1), NVRAM used anyway" :
		"NVRAM is the source");
}

/*
 * Read and check the calibration of this radio (clean-room spec 10 §2, §5, §7).
 * Returns 0, -ENOENT when the device tree names no block for this radio,
 * or another error that refuses the probe.
 */
int brcms_ac_nvram_read(struct brcms_ac *ac)
{
	static const u8 c1_ok[] = { 1, 2, 3, 4, 5, 8, 9, 10, 11 };
	struct brcms_ac_cal *cal = &ac->cal;
	struct device_node *np = ac->bus->dev ? ac->bus->dev->of_node : NULL;
	struct pci_dev *pdev = ac->bus->hosttype == BCMA_HOSTTYPE_PCI ?
		ac->bus->host_pci : NULL;
	struct nvmem_device *nvmem;
	struct ac_nv nv = {};
	const char *prefix, *band, *s;
	u32 crc, names_crc;
	u16 dt_devid;
	u8 *env;
	int ret, i;

	/*
	 * No radio node yet: the PCIe controller of each radio is still to be
	 * read on the board. The caller goes on without calibration.
	 */
	if (!np || !of_property_present(np, "apple,band")) {
		ac_warn(ac, "J2b: no apple,band in the device tree for this radio: calibration not read\n");
		return -ENOENT;
	}
	if (of_property_read_string(np, "apple,nvram-prefix", &prefix) ||
	    of_property_read_string(np, "apple,band", &band)) {
		ac_err(ac, "%pOF: apple,nvram-prefix or apple,band missing\n", np);
		return -EINVAL;
	}
	if (!strcmp(band, "2g")) {
		ac->band_2g = true;
	} else if (!strcmp(band, "5g")) {
		ac->band_2g = false;
	} else {
		ac_err(ac, "%pOF: apple,band \"%s\" is neither 2g nor 5g\n", np, band);
		return -EINVAL;
	}
	dt_devid = ac->band_2g ? DEVID_2G : DEVID_5G;

	nvmem = of_nvmem_device_get(np, "nvram");
	if (IS_ERR(nvmem)) {
		ret = PTR_ERR(nvmem);
		if (ret != -EPROBE_DEFER)
			ac_err(ac, "%pOF: board NVRAM not found (%d)\n", np, ret);
		return ret;
	}

	env = kmalloc(AC_ENV_SIZE, GFP_KERNEL);
	if (!env) {
		nvmem_device_put(nvmem);
		return -ENOMEM;
	}
	ret = nvmem_device_read(nvmem, 0, AC_ENV_SIZE, env);
	nvmem_device_put(nvmem);
	if (ret != AC_ENV_SIZE) {
		ac_err(ac, "board NVRAM read: %d\n", ret);
		ret = ret < 0 ? ret : -EIO;
		goto out;
	}

	crc = ~crc32_le(~0, env + 4, AC_ENV_SIZE - 4);
	if (crc != get_unaligned_le32(env)) {
		ac_err(ac, "board NVRAM CRC %08x, header says %08x\n", crc,
		       get_unaligned_le32(env));
		ret = -EINVAL;
		goto out;
	}

	ac_nv_source(ac);
	ac_nv_sku(ac, env, AC_ENV_SIZE);

	ret = ac_nv_copy(ac, &nv, env, AC_ENV_SIZE, prefix, &names_crc);
	if (ret)
		goto out;
	cal->nvars = nv.n;
	ac_info(ac, "J2b-A1: %u variables under %s (names crc %08x), %zu bytes\n",
		nv.n, prefix, names_crc, nv.len);

	/* C1 */
	s = ac_nv_get(&nv, "sromrev");
	if (!s) {
		ac_err(ac, "nvram: sromrev missing under %s (C1)\n", prefix);
		ret = -ENODEV;
		goto out;
	}
	cal->sromrev = ac_nv_u32(&nv, "sromrev", 0) & 0xff;
	for (i = 0; i < ARRAY_SIZE(c1_ok); i++)
		if (cal->sromrev == c1_ok[i])
			break;
	if (i == ARRAY_SIZE(c1_ok)) {
		ac_err(ac, "nvram: sromrev %u not accepted (C1)\n", cal->sromrev);
		ret = -ENODEV;
		goto out;
	}
	ac_info(ac, "J2b-A2: sromrev %u\n", cal->sromrev);

	/* C3: devid replaces the PCI id; must match the band of the DT */
	cal->devid = ac_nv_u32(&nv, "devid", 0xffff);
	ac_info(ac, "J2b-A3/A4: devid %04x, PCI id %04x, device tree band %s\n",
		cal->devid, pdev ? pdev->device : 0, band);
	if (cal->devid == 0xffff && pdev)
		cal->devid = pdev->device;
	if (cal->devid != dt_devid) {
		ac_err(ac, "nvram: devid %04x does not designate the %s band of the device tree\n",
		       cal->devid, band);
		ret = -ENODEV;
		goto out;
	}

	/* C4 */
	cal->boardrev = ac_nv_u32(&nv, "boardrev", 0);
	if (cal->boardrev == 0xff)
		cal->boardrev = 1;
	if (!ac_boardrev_ok(cal->boardrev)) {
		ac_err(ac, "nvram: boardrev %04x refused (C4)\n", cal->boardrev);
		ret = -ENODEV;
		goto out;
	}
	ac_info(ac, "J2b-A5: boardrev %04x passes C4\n", cal->boardrev);

	/* C5 */
	s = ac_nv_get(&nv, "macaddr");
	if (!s)
		s = ac_nv_get(&nv, "et1macaddr");
	if (!s || !mac_pton(s, cal->macaddr)) {
		ac_err(ac, "nvram: macaddr missing or malformed (C5)\n");
		ret = -ENODEV;
		goto out;
	}
	if (is_zero_ether_addr(cal->macaddr) ||
	    is_broadcast_ether_addr(cal->macaddr)) {
		ac_err(ac, "nvram: macaddr %pM refused (C5)\n", cal->macaddr);
		ret = -ENODEV;
		goto out;
	}
	ac_info(ac, "J2b-A6: macaddr %pM\n", cal->macaddr);

	/* §5.1 */
	cal->boardvendor = ac_nv_u32(&nv, "boardvendor", 0);
	if (!cal->boardvendor && pdev)
		cal->boardvendor = pdev->subsystem_vendor;
	cal->boardtype = ac_nv_u32(&nv, "boardtype", 0);
	if (!cal->boardtype && pdev)
		cal->boardtype = pdev->subsystem_device;
	cal->boardflags = ac_nv_u32(&nv, "boardflags", 0);
	cal->boardflags2 = ac_nv_u32(&nv, "boardflags2", 0);
	cal->boardflags3 = ac_nv_u32(&nv, "boardflags3", 0);

	ac_read_misc(ac, &nv);
	ac_read_rxgains(ac, &nv);
	ac_read_power(ac, &nv);
	ac_read_gainerr(ac, &nv);
	ac_nv_assert(ac, &nv);
	ret = 0;

out:
	kfree(nv.buf);
	kfree(env);
	return ret;
}

void brcms_ac_nvram_log(struct brcms_ac *ac)
{
	struct brcms_ac_cal *cal = &ac->cal;

	ac_info(ac, "cal: vendor %04x type %04x ccode \"%s\" regrev %u, chains tx %x rx %x, aa %x, antgain %u qdB, femctrl %u, xtalfreq %u\n",
		cal->boardvendor, cal->boardtype, cal->ccode, cal->regrev,
		cal->txchain, cal->rxchain, cal->aa, cal->antgain_qdb,
		cal->femctrl, cal->xtalfreq);
	ac_info(ac, "cal: tempthresh %u hysteresis %u period %u offset %d rawtempsense %d tempdelta %u\n",
		cal->tempthresh, cal->temps_hysteresis, cal->temps_period,
		cal->tempoffset, cal->rawtempsense, cal->phycal_tempdelta);
}
