// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * a1470-fwcutter: extract the d11 microcode of the BCM4360 radios, and the
 * PHY and radio data tables the driver loads at run time, from the Apple
 * firmware bank of an AirPort Time Capsule A1470, on the device itself.
 *
 * The Apple bank holds a small boot program followed by a gzip-compressed
 * NetBSD kernel, a raw ARM image linked at 0x80100000. The kernel embeds a
 * copy of its ELF header, section headers, symbol table and string table
 * (NetBSD ksyms). The wl driver is linked statically into it, and its
 * microcode objects and data tables are found there by symbol name.
 *
 * Output, under <dir> (normally /lib/firmware/brcm):
 *   d11ucode42.bin, d11ac1initvals42.bin, d11ac1bsinitvals42.bin
 *   a1470/<name>.bin     one raw table each, bytes as found (little endian)
 *   a1470/acphy-init-tables.bin
 *   a1470/iqcal-*.bin, rxiqcal-*.bin   IQ and LO calibration tables
 *   a1470/bf-block-words.bin  16 words of the beamforming block (clean-room spec 37 §4)
 *   a1470/radar-*.bin    radar detector register lists (marker, register, value)
 *   a1470/clm.bin        regulatory table of the country, 16 KiB window from its header
 *   a1470/rx-filters.bin RX digital filters, 3 x 20 u16 (20, 40, 80 MHz; 0x181..0x194)
 *   a1470/cck-tx-filters.bin  CCK TX filter sets 0 and 1, 2 x 10 u16 (0x0EC..0x0F5)
 *                        the PHY init table list, resolved into a container:
 *                        "A47T", u32 record count, then per record
 *                        u16 table id, u16 offset, u16 entry width in bits,
 *                        u16 entry count, entry bytes, zero padding to 4.
 *   a1470/.complete      written last, holds FORMAT_STAMP
 *
 * This program contains no Apple or Broadcom data: only the names of the
 * data symbols it looks for, the expected version, and the sizes and SHA-256
 * fingerprints of two functions whose instruction operands hold the filters. Each device extracts its
 * own copy, nothing is redistributed.
 */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <zlib.h>

#define KERNEL_BASE	0x80100000u
#define MAX_KERNEL	(32u << 20)
#define EXPECT_MAJOR	840
#define EXPECT_MINOR	1
#define FORMAT_STAMP	"a1470-fwcutter 10\n"
#define SUBDIR		"a1470"

enum check { CHECK_NONE, CHECK_PAIRS_FFFF, CHECK_CHAN_TUNING, CHECK_RISING8, CHECK_REG_4000 };

struct object {
	const char *symbol;	/* name in the kernel symbol table */
	const char *file;	/* output file name, relative to the output dir */
	uint32_t size;		/* expected symbol size, 0 = any */
	uint32_t copy;		/* bytes to copy from the start, 0 = all */
	enum check check;
};

static const struct object objects[] = {
	/* Microcode 840.1 for d11 core revision 42 (BCM4360 rev 3). */
	{ "d11ucode42",		"d11ucode42.bin",		44096, 0, CHECK_NONE },
	{ "d11ac1initvals42",	"d11ac1initvals42.bin",		4864, 0, CHECK_NONE },
	{ "d11ac1bsinitvals42",	"d11ac1bsinitvals42.bin",	592, 0, CHECK_NONE },

	/* AC-PHY rev 1, reset-time RF sequences, table 7 (spec wl 06, 4.2). */
	{ "rfseq_reset2rx_cmd",	SUBDIR "/rfseq-reset2rx-cmd.bin", 32, 0, CHECK_NONE },
	{ "rfseq_reset2rx_dly",	SUBDIR "/rfseq-reset2rx-dly.bin", 32, 0, CHECK_NONE },
	{ "rfseq_updl_lpf_hpc_ml", SUBDIR "/rfseq-filter-corners.bin", 4, 0, CHECK_NONE },
	{ "rfseq_updl_tia_hpc_ml", SUBDIR "/rfseq-tia-corners.bin", 4, 0, CHECK_NONE },
	{ "rfseq_rx2tx_cmd",	SUBDIR "/rfseq-rx2tx-cmd.bin",	32, 0, CHECK_NONE },
	{ "rfseq_tx2rx_cmd",	SUBDIR "/rfseq-tx2rx-cmd.bin",	32, 0, CHECK_NONE },
	/* Spatial expansion vectors, table 0x10: 243 entries used (06, 4.3). */
	{ "acphy_txv_for_spexp", SUBDIR "/spatial-expansion.bin", 7776, 972, CHECK_NONE },

	/* Radio 2069 rev 4 (spec wl 07, 4.1 and 08, 3.1). */
	{ "prefregs_2069_rev4",	SUBDIR "/radio-preferred-regs.bin", 100, 0, CHECK_PAIRS_FFFF },
	{ "chan_tuning_2069rev4", SUBDIR "/radio-channel-tuning.bin", 8932, 0, CHECK_CHAN_TUNING },

	/* 20 MHz channel change (spec wl 09, 3). */
	{ "rx_farrow_tbl",	SUBDIR "/rx-resampler.bin",	4428, 0, CHECK_NONE },
	{ "tx_farrow_dac1_tbl",	SUBDIR "/tx-resampler.bin",	4428, 0, CHECK_NONE },
	{ "avvmid_set",		SUBDIR "/tssi-reference.bin",	600, 0, CHECK_NONE },
	{ "acphy_txgain_epa_2g_2069rev4", SUBDIR "/txgain-2g.bin", 768, 0, CHECK_NONE },
	{ "acphy_txgain_epa_5g_2069rev4", SUBDIR "/txgain-5g.bin", 768, 0, CHECK_NONE },
	{ "rf_updh_cmd_clamp",	SUBDIR "/rfseq-bw20-030.bin",	16, 0, CHECK_NONE },
	{ "rf_updh_dly_clamp",	SUBDIR "/rfseq-bw20-0a0.bin",	16, 0, CHECK_NONE },
	{ "rf_updl_cmd_clamp",	SUBDIR "/rfseq-bw20-040.bin",	16, 0, CHECK_NONE },
	{ "rf_updl_dly_clamp",	SUBDIR "/rfseq-bw20-0b0.bin",	16, 0, CHECK_NONE },
	{ "rf_updu_cmd_clamp",	SUBDIR "/rfseq-bw20-050.bin",	16, 0, CHECK_NONE },
	{ "rf_updu_dly_clamp",	SUBDIR "/rfseq-bw20-0c0.bin",	16, 0, CHECK_NONE },
	/* Front-end control, femctrl 3 variant 2 (compiler-named constant). */
	{ "C.568.24596",	SUBDIR "/fem-control.bin",	32, 0, CHECK_NONE },

	/* 20 MHz reception: RX gain control and carrier sense (spec wl 12). */
	{ "ac_lna1_2g",		SUBDIR "/rxgain-lna1-2g.bin",	6, 0, CHECK_NONE },
	{ "ac_lna1_5g_20mhz",	SUBDIR "/rxgain-lna1-5g.bin",	6, 0, CHECK_NONE },
	{ "ac_lna2_2g",		SUBDIR "/rxgain-lna2-2g.bin",	7, 0, CHECK_NONE },
	{ "ac_lna2_5g",		SUBDIR "/rxgain-lna2-5g.bin",	7, 0, CHECK_NONE },
	/* Mixer/TIA gains and indices; 5 GHz: the external LNA variant. */
	{ "C.492.23876",	SUBDIR "/rxgain-mixtia-2g.bin",	10, 0, CHECK_NONE },
	{ "C.493.23877",	SUBDIR "/rxgain-mixtia-idx-2g.bin", 10, 0, CHECK_NONE },
	{ "C.494.23878",	SUBDIR "/rxgain-mixtia-5g.bin",	10, 0, CHECK_NONE },
	{ "C.495.23879",	SUBDIR "/rxgain-mixtia-idx-5g.bin", 10, 0, CHECK_NONE },
	{ "C.2102.35901",	SUBDIR "/rxgain-lna1-limits.bin", 6, 0, CHECK_NONE },
	{ "C.2103.35902",	SUBDIR "/rxgain-lna2-limits.bin", 7, 0, CHECK_NONE },
	{ "C.2050.35296",	SUBDIR "/rxgain-stage-caps-2g.bin", 6, 0, CHECK_NONE },
	{ "C.2051.35297",	SUBDIR "/rxgain-stage-caps-5g.bin", 6, 0, CHECK_NONE },
	/* Clip detectors: narrow band (levels, range, radio field), wide band. */
	{ "C.2065.35578",	SUBDIR "/clip-nb-levels.bin",	8, 0, CHECK_RISING8 },
	{ "C.2067.35580",	SUBDIR "/clip-nb-range.bin",	8, 0, CHECK_NONE },
	{ "C.2068.35581",	SUBDIR "/clip-nb-radio.bin",	8, 0, CHECK_NONE },
	{ "C.2087.35728",	SUBDIR "/clip-wb-levels-lowmid.bin", 12, 0, CHECK_RISING8 },
	{ "C.2088.35729",	SUBDIR "/clip-wb-levels-high-2g.bin", 12, 0, CHECK_RISING8 },
	{ "C.2089.35730",	SUBDIR "/clip-wb-levels-high-5g.bin", 12, 0, CHECK_RISING8 },
	/* Minimum carrier sense power by noise level, 20 MHz. */
	{ "C.1487.30312",	SUBDIR "/crs-min-20.bin",	15, 0, CHECK_RISING8 },
	/* J7 (clean-room spec 25 §3.4, §3.5): 40 and 80 MHz */
	{ "C.1488.30313",	SUBDIR "/crs-min-40.bin",	15, 0, CHECK_RISING8 },
	{ "C.1489.30314",	SUBDIR "/crs-min-80.bin",	15, 0, CHECK_RISING8 },
	{ "ac_lna1_5g_40mhz",	SUBDIR "/rxgain-lna1-5g-40.bin", 6, 0, CHECK_NONE },
	{ "ac_lna1_5g_80mhz",	SUBDIR "/rxgain-lna1-5g-80.bin", 6, 0, CHECK_NONE },
	{ "rf_updh_cmd_adcrst",	SUBDIR "/rfseq-bw80-030.bin",	16, 0, CHECK_NONE },
	{ "rf_updh_dly_adcrst",	SUBDIR "/rfseq-bw80-0a0.bin",	16, 0, CHECK_NONE },
	{ "rf_updl_cmd_adcrst",	SUBDIR "/rfseq-bw80-040.bin",	16, 0, CHECK_NONE },
	{ "rf_updl_dly_adcrst",	SUBDIR "/rfseq-bw80-0b0.bin",	16, 0, CHECK_NONE },
	{ "rf_updu_cmd_adcrst",	SUBDIR "/rfseq-bw80-050.bin",	16, 0, CHECK_NONE },
	{ "rf_updu_dly_adcrst",	SUBDIR "/rfseq-bw80-0c0.bin",	16, 0, CHECK_NONE },
	/* J8 (clean-room spec 28 §4): temperature, detector probe, hot chain mask */
	{ "C.1911.34032",	SUBDIR "/tempsense-div.bin",	12, 0, CHECK_NONE },
	{ "C.1575.31112",	SUBDIR "/tssi-probe-offsets.bin", 6, 0, CHECK_NONE },
	{ "C.2105.35950",	SUBDIR "/thermal-chain-mask.bin", 8, 0, CHECK_NONE },
	/* J9 (clean-room spec 36 §4): radar detector settings, PHY register lists of
	 * three 16-bit words each (marker 0x4000, register, value); lower and
	 * upper sub-band of 5 GHz at 20, 40 and 80 MHz, then the fixed set. */
	{ "write_phy_reg_table.29854", SUBDIR "/radar-lo-20.bin", 30, 0, CHECK_REG_4000 },
	{ "write_phy_reg_table.29855", SUBDIR "/radar-lo-40.bin", 30, 0, CHECK_REG_4000 },
	{ "write_phy_reg_table.29856", SUBDIR "/radar-lo-80.bin", 30, 0, CHECK_REG_4000 },
	{ "write_phy_reg_table.29857", SUBDIR "/radar-hi-20.bin", 30, 0, CHECK_REG_4000 },
	{ "write_phy_reg_table.29858", SUBDIR "/radar-hi-40.bin", 30, 0, CHECK_REG_4000 },
	{ "write_phy_reg_table.29859", SUBDIR "/radar-hi-80.bin", 30, 0, CHECK_REG_4000 },
	{ "write_phy_reg_table.29860", SUBDIR "/radar-fixed.bin", 18, 0, CHECK_REG_4000 },
	/* J8 (clean-room spec 27 §3.4, §3.6, §4): IQ and LO calibrations */
	{ "C.1465.29974",	SUBDIR "/iqcal-cmds-full.bin",	14, 0, CHECK_NONE },
	{ "C.1466.29975",	SUBDIR "/iqcal-cmds-resume.bin", 14, 0, CHECK_NONE },
	{ "C.1269.29122",	SUBDIR "/iqcal-gain-ladder-1.bin", 36, 0, CHECK_NONE },
	{ "C.1270.29123",	SUBDIR "/iqcal-gain-ladder-2.bin", 36, 0, CHECK_NONE },
	{ "C.1460.29878",	SUBDIR "/iqcal-loft-thresholds.bin", 3, 0, CHECK_NONE },
	{ "C.1468.29977",	SUBDIR "/iqcal-subband4-gain.bin", 3, 0, CHECK_NONE },
	{ "C.1845.32834",	SUBDIR "/rxiqcal-loopback-2g.bin", 66, 0, CHECK_NONE },
	{ "C.1844.32833",	SUBDIR "/rxiqcal-loopback-5g.bin", 66, 0, CHECK_NONE },
	{ "C.2047.35075",	SUBDIR "/rxiqcal-freq-filters.bin", 242, 0, CHECK_NONE },
	/* J9 (clean-room spec 37 §4, §5): words 0x120 to 0x13E of the beamforming block */
	{ "C.37.21069",		SUBDIR "/bf-block-words.bin", 32, 0, CHECK_NONE },
};

#define NOBJ (sizeof(objects) / sizeof(objects[0]))

/* PHY init table list, rev 0 and 1 (spec wl 06, 4.1). */
#define CATALOGUE	"acphytbl_info_rev0"
#define CATALOGUE_N	"acphytbl_info_sz_rev0"
#define CATALOGUE_ROWS	23
#define CATALOGUE_FILE	SUBDIR "/acphy-init-tables.bin"

static uint16_t le16(const uint8_t *p) { return p[0] | p[1] << 8; }
static uint32_t le32(const uint8_t *p) { return le16(p) | (uint32_t)le16(p + 2) << 16; }

static uint8_t *read_file(const char *path, size_t *len)
{
	FILE *f = fopen(path, "rb");
	uint8_t *buf = NULL;
	size_t cap = 0, n = 0, r;

	if (!f)
		return NULL;
	do {
		if (n == cap) {
			uint8_t *nb;

			cap = cap ? cap * 2 : 1u << 20;
			nb = realloc(buf, cap);
			if (!nb) {
				free(buf);
				fclose(f);
				return NULL;
			}
			buf = nb;
		}
		r = fread(buf + n, 1, cap - n, f);
		n += r;
	} while (r > 0);
	fclose(f);
	*len = n;
	return buf;
}

/* Inflate the first gzip stream that decodes cleanly. */
static uint8_t *inflate_kernel(const uint8_t *bank, size_t len, size_t *klen)
{
	size_t i;

	for (i = 0; i + 10 < len; i++) {
		z_stream zs;
		uint8_t *out;
		int ret;

		if (bank[i] != 0x1f || bank[i + 1] != 0x8b || bank[i + 2] != 8)
			continue;
		out = malloc(MAX_KERNEL);
		if (!out)
			return NULL;
		memset(&zs, 0, sizeof(zs));
		zs.next_in = (Bytef *)(bank + i);
		zs.avail_in = len - i;
		zs.next_out = out;
		zs.avail_out = MAX_KERNEL;
		if (inflateInit2(&zs, 16 + MAX_WBITS) != Z_OK) {
			free(out);
			return NULL;
		}
		ret = inflate(&zs, Z_FINISH);
		inflateEnd(&zs);
		if (ret == Z_STREAM_END && zs.total_out > (1u << 20)) {
			*klen = zs.total_out;
			fprintf(stderr, "gzip stream at 0x%zx, kernel %zu bytes\n", i, *klen);
			return out;
		}
		free(out);
	}
	return NULL;
}

struct symtab {
	const uint8_t *sym;	/* Elf32_Sym array */
	uint32_t nsym;
	const uint8_t *str;
	uint32_t strsz;
};

/*
 * Find the embedded ELF header: ARM, executable, entry 0x80100000, whose
 * section headers describe a SYMTAB with its STRTAB inside the image.
 * Section offsets are relative to the copied header.
 */
static int find_symtab(const uint8_t *k, size_t klen, struct symtab *st)
{
	size_t i;

	for (i = 0; i + 52 <= klen; i += 4) {
		const uint8_t *eh = k + i;
		uint32_t shoff, j;
		uint16_t shentsize, shnum;

		if (memcmp(eh, "\177ELF\1\1\1", 7) || le16(eh + 16) != 2 ||
		    le16(eh + 18) != 40 || le32(eh + 24) != KERNEL_BASE)
			continue;
		shoff = le32(eh + 32);
		shentsize = le16(eh + 46);
		shnum = le16(eh + 48);
		if (shentsize != 40 || !shnum || i + shoff + (size_t)shnum * 40 > klen)
			continue;
		for (j = 0; j < shnum; j++) {
			const uint8_t *sh = eh + shoff + j * 40;
			const uint8_t *strsh;
			uint32_t off, size, link;

			if (le32(sh + 4) != 2)	/* SHT_SYMTAB */
				continue;
			off = le32(sh + 16);
			size = le32(sh + 20);
			link = le32(sh + 24);
			if (link >= shnum || i + off + size > klen || size % 16)
				break;
			strsh = eh + shoff + link * 40;
			if (le32(strsh + 4) != 3 ||	/* SHT_STRTAB */
			    i + le32(strsh + 16) + le32(strsh + 20) > klen)
				break;
			st->sym = eh + off;
			st->nsym = size / 16;
			st->str = eh + le32(strsh + 16);
			st->strsz = le32(strsh + 20);
			fprintf(stderr, "symbol table at 0x%zx: %u symbols\n",
				(size_t)(st->sym - k), st->nsym);
			return 0;
		}
	}
	return -1;
}

/* Returns the kernel-image offset and size of a data symbol, or -1. */
static long lookup(const struct symtab *st, size_t klen, const char *name, uint32_t *size)
{
	uint32_t i;

	for (i = 0; i < st->nsym; i++) {
		const uint8_t *s = st->sym + i * 16;
		uint32_t nameoff = le32(s), value = le32(s + 4);

		if (nameoff >= st->strsz ||
		    strncmp((const char *)st->str + nameoff, name, st->strsz - nameoff) ||
		    st->str[nameoff + strlen(name)] != '\0')
			continue;
		*size = le32(s + 8);
		if (value < KERNEL_BASE || value - KERNEL_BASE + (size_t)*size > klen)
			return -1;
		return value - KERNEL_BASE;
	}
	return -1;
}

static int read_version(const struct symtab *st, const uint8_t *k, size_t klen,
			const char *name, uint32_t *val)
{
	uint32_t size;
	long off = lookup(st, klen, name, &size);

	if (off < 0)
		return -1;
	if (size == 2)
		*val = le16(k + off);
	else if (size == 4)
		*val = le32(k + off);
	else
		return -1;
	return 0;
}

/* Same name twice in the table would make the lookup ambiguous. */
static int count_symbol(const struct symtab *st, const char *name)
{
	uint32_t i;
	int n = 0;
	size_t len = strlen(name);

	for (i = 0; i < st->nsym; i++) {
		uint32_t nameoff = le32(st->sym + i * 16);

		if (nameoff + len < st->strsz &&
		    !memcmp(st->str + nameoff, name, len) && st->str[nameoff + len] == '\0')
			n++;
	}
	return n;
}

static int chan_freq(unsigned int ch)
{
	if (ch == 14)
		return 2484;
	if (ch >= 1 && ch <= 13)
		return 2407 + 5 * ch;
	if (ch >= 184 && ch <= 216)
		return 4000 + 5 * ch;
	if (ch >= 32 && ch <= 177)
		return 5000 + 5 * ch;
	return -1;
}

static int check_object(const struct object *o, const uint8_t *p, uint32_t size)
{
	uint32_t i;

	switch (o->check) {
	case CHECK_PAIRS_FFFF:
		/* (address, value) pairs of u16, only the last address is 0xffff */
		if (size % 4)
			return -1;
		for (i = 0; i < size; i += 4)
			if ((le16(p + i) == 0xffff) != (i + 4 == size))
				return -1;
		return 0;
	case CHECK_REG_4000:
		/* (marker 0x4000, register, value) triples */
		if (size % 6)
			return -1;
		for (i = 0; i < size; i += 6)
			if (le16(p + i) != 0x4000)
				return -1;
		return 0;
	case CHECK_RISING8:
		/* bytes in strictly rising order */
		for (i = 1; i < size; i++)
			if (p[i] <= p[i - 1])
				return -1;
		return 0;
	case CHECK_CHAN_TUNING: {
		/* 116-byte entries: channel number, then its centre frequency */
		unsigned int n2g = 0, n5g = 0;

		if (size % 116)
			return -1;
		for (i = 0; i < size; i += 116) {
			unsigned int ch = le16(p + i);

			if (chan_freq(ch) != le16(p + i + 2))
				return -1;
			if (ch <= 14)
				n2g++;
			else
				n5g++;
		}
		return n2g == 14 && n5g == 63 ? 0 : -1;
	}
	default:
		return 0;
	}
}

/*
 * Resolve the PHY init table list: rows of five u32 (data pointer, entry
 * count, table id, offset, entry width in bits) into the container above.
 */
static uint8_t *build_catalogue(const struct symtab *st, const uint8_t *k, size_t klen,
				uint32_t *outlen)
{
	uint32_t size, nsize, rows, r, len = 8;
	long off = lookup(st, klen, CATALOGUE, &size);
	long noff = lookup(st, klen, CATALOGUE_N, &nsize);
	uint8_t *out, *w;

	if (off < 0 || noff < 0 || nsize != 4 || count_symbol(st, CATALOGUE) != 1)
		return NULL;
	rows = le32(k + noff);
	if (rows != CATALOGUE_ROWS || size != rows * 20)
		return NULL;
	for (r = 0; r < rows; r++) {
		const uint8_t *e = k + off + r * 20;
		uint32_t ptr = le32(e), n = le32(e + 4), width = le32(e + 16);
		uint32_t bytes = n * (width / 8);

		if ((width != 8 && width != 16 && width != 32) || !n || n > 4096 ||
		    le32(e + 8) > 0xffff || le32(e + 12) > 0xffff ||
		    ptr < KERNEL_BASE || ptr - KERNEL_BASE + (size_t)bytes > klen)
			return NULL;
		len += 8 + ((bytes + 3) & ~3u);
	}
	out = calloc(1, len);
	if (!out)
		return NULL;
	memcpy(out, "A47T", 4);
	out[4] = rows;
	w = out + 8;
	for (r = 0; r < rows; r++) {
		const uint8_t *e = k + off + r * 20;
		uint32_t n = le32(e + 4), id = le32(e + 8), first = le32(e + 12);
		uint32_t width = le32(e + 16), bytes = n * (width / 8);

		w[0] = id; w[1] = id >> 8;
		w[2] = first; w[3] = first >> 8;
		w[4] = width; w[5] = width >> 8;
		w[6] = n; w[7] = n >> 8;
		memcpy(w + 8, k + le32(e) - KERNEL_BASE, bytes);
		w += 8 + ((bytes + 3) & ~3u);
	}
	*outlen = len;
	return out;
}

/*
 * Regulatory table of the country (clean-room spec 31
 * §3.1): found by its mark, not by a symbol.  The header has no size field, so
 * a fixed window is cut; the driver checks every pointer before use.
 */
#define CLM_FILE	SUBDIR "/clm.bin"
#define CLM_WINDOW	16384

static long find_clm(const uint8_t *k, size_t klen)
{
	static const uint8_t mark[10] = "CLM DATA\0";
	long found = -1;
	size_t i;

	for (i = 0; i + 104 <= klen; i++) {
		uint32_t link, reg, flags;
		size_t r;

		if (memcmp(k + i, mark, sizeof(mark)))
			continue;
		if (le16(k + i + 10) != 10 || le16(k + i + 12) != 0)
			continue;
		link = le32(k + i + 0x2c);
		reg = le32(k + i + 0x30);
		if (reg < link || reg - link < 104 || reg - link > klen - i - 64)
			continue;
		r = i + (reg - link);
		flags = le32(k + r + 0x34);
		if (((flags >> 8) & 0xff) != 0xb2 || !(flags & 1))
			continue;
		if (found >= 0)
			return -2;
		found = i;
	}
	return found;
}

/*
 * Values that wl keeps as instruction operands, not as data objects
 * (clean-room spec 44): the RX digital filters of the three bandwidths and
 * the two CCK TX filter sets. Each function is found without its name: among
 * the function symbols of the expected size, the one whose normalised body
 * has the expected SHA-256 (clean-room spec 44 §6.4), exactly one or refuse. Then a
 * minimal interpretation of its ARM instructions recovers the values.
 */
#define RXFILT_FILE	SUBDIR "/rx-filters.bin"	/* 3 x 20 u16: 20, 40, 80 MHz, 0x181.. */
#define CCKFILT_FILE	SUBDIR "/cck-tx-filters.bin"	/* 2 x 10 u16: set 0, set 1, 0x0EC.. */

struct code_fn {
	uint32_t size;
	uint8_t sha[32];
};

static const struct code_fn fn_rxfilt = { 4608, {
	0x95, 0xfb, 0x59, 0x07, 0x5f, 0x77, 0xa0, 0x9b, 0x0b, 0x15, 0xac, 0xd4, 0x1e, 0xd7, 0x6a, 0xc3,
	0xe2, 0x29, 0x8c, 0x30, 0x86, 0x33, 0xba, 0x80, 0x7f, 0x9c, 0xfd, 0x1b, 0x98, 0x2f, 0xbe, 0x0a } };
static const struct code_fn fn_cckfilt = { 764, {
	0x82, 0xc8, 0x35, 0x9c, 0x5d, 0xb7, 0x9a, 0xd2, 0x3c, 0x27, 0x26, 0xab, 0x26, 0x2e, 0xdf, 0xfe,
	0x70, 0x6d, 0x64, 0x72, 0x49, 0x66, 0xe7, 0xb3, 0xa6, 0x7e, 0x67, 0x7a, 0x35, 0x1f, 0x29, 0x7f } };

/* SHA-256 (FIPS 180-4), small and slow, enough for a few KiB */
static const uint32_t sha_k[64] = {
	0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5,
	0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174,
	0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
	0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967,
	0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85,
	0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
	0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
	0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2 };

static uint32_t rotr(uint32_t x, unsigned int n) { return x >> n | x << (32 - n); }

static void sha_block(uint32_t h[8], const uint8_t *p)
{
	uint32_t w[64], a[8], t1, t2;
	int i;

	for (i = 0; i < 16; i++)
		w[i] = (uint32_t)p[4 * i] << 24 | p[4 * i + 1] << 16 | p[4 * i + 2] << 8 | p[4 * i + 3];
	for (; i < 64; i++)
		w[i] = (rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ w[i - 2] >> 10) + w[i - 7] +
		       (rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ w[i - 15] >> 3) + w[i - 16];
	memcpy(a, h, sizeof(a));
	for (i = 0; i < 64; i++) {
		t1 = a[7] + (rotr(a[4], 6) ^ rotr(a[4], 11) ^ rotr(a[4], 25)) +
		     ((a[4] & a[5]) ^ (~a[4] & a[6])) + sha_k[i] + w[i];
		t2 = (rotr(a[0], 2) ^ rotr(a[0], 13) ^ rotr(a[0], 22)) +
		     ((a[0] & a[1]) ^ (a[0] & a[2]) ^ (a[1] & a[2]));
		memmove(a + 1, a, 7 * sizeof(a[0]));
		a[4] += t1;
		a[0] = t1 + t2;
	}
	for (i = 0; i < 8; i++)
		h[i] += a[i];
}

static void sha256(const uint8_t *d, size_t len, uint8_t out[32])
{
	uint32_t h[8] = { 0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
			  0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19 };
	uint8_t last[128];
	size_t i, n = len & ~(size_t)63, rest = len - n, tail;
	uint64_t bits = (uint64_t)len * 8;

	for (i = 0; i < n; i += 64)
		sha_block(h, d + i);
	memset(last, 0, sizeof(last));
	memcpy(last, d + n, rest);
	last[rest] = 0x80;
	tail = rest < 56 ? 64 : 128;
	for (i = 0; i < 8; i++)
		last[tail - 1 - i] = bits >> (8 * i);
	for (i = 0; i < tail; i += 64)
		sha_block(h, last + i);
	for (i = 0; i < 32; i++)
		out[i] = h[i / 4] >> (24 - 8 * (i % 4));
}

/* Fingerprint of clean-room spec 44 §6.4: branch offsets and kernel addresses masked */
static void fingerprint(const uint8_t *p, uint32_t size, uint8_t out[32])
{
	uint8_t *n = malloc(size);
	uint32_t i, w;

	if (!n) {
		memset(out, 0, 32);
		return;
	}
	for (i = 0; i < size; i += 4) {
		w = le32(p + i);
		if ((w >> 25 & 7) == 5)
			w &= 0xff000000u;
		else if (w >= 0x80000000u && w < 0x82000000u)
			w = 0x80000000u;
		n[i] = w;
		n[i + 1] = w >> 8;
		n[i + 2] = w >> 16;
		n[i + 3] = w >> 24;
	}
	sha256(n, size, out);
	free(n);
}

/* Kernel-image offset of the one function matching fn; -1 none, -2 several */
static long find_function(const struct symtab *st, const uint8_t *k, size_t klen,
			  const struct code_fn *fn)
{
	uint8_t h[32];
	long found = -1;
	uint32_t i;

	for (i = 0; i < st->nsym; i++) {
		const uint8_t *s = st->sym + i * 16;
		uint32_t value = le32(s + 4), size = le32(s + 8);

		if ((s[12] & 0xf) != 2 || size != fn->size || size % 4 ||
		    value < KERNEL_BASE || value - KERNEL_BASE + (size_t)size > klen)
			continue;
		fingerprint(k + (value - KERNEL_BASE), size, h);
		if (memcmp(h, fn->sha, 32))
			continue;
		if (found >= 0 && (uint32_t)found != value - KERNEL_BASE)
			return -2;
		found = value - KERNEL_BASE;
	}
	return found;
}

/* ARM immediate operand: 8 bits rotated right by twice the 4-bit field */
static uint32_t arm_imm(uint32_t w)
{
	unsigned int r = 2 * (w >> 8 & 0xf);

	return r ? rotr(w & 0xff, r) : (w & 0xff);
}

static int32_t branch_off(uint32_t w)
{
	int32_t o = w & 0xffffff;

	if (o & 0x800000)
		o -= 1 << 24;
	return o * 4;
}

/* Register state of the straight-line pass: value, or unknown */
struct regs {
	uint32_t v[16];
	uint16_t known;
};

static void set_reg(struct regs *r, unsigned int n, int known, uint32_t v)
{
	r->v[n] = v;
	if (known)
		r->known |= 1u << n;
	else
		r->known &= ~(1u << n);
}

static int reg_known(const struct regs *r, unsigned int n) { return r->known >> n & 1; }

/*
 * RX filters (clean-room spec 44 §6.2): one straight pass per bandwidth. The masking
 * that isolates the bandwidth field of the chanspec (0x3800) yields the
 * bandwidth of the pass (brcmutil d11ac encoding: 20, 40, 80 MHz = 0x1000,
 * 0x1800, 0x2000). At each call, (r1 = 0x181..0x194, r2 = 0x7ff) gives r3.
 * Only the "equal / not equal" condition is followed; any other condition
 * makes its destination unknown.
 */
static int extract_rxfilt(const uint8_t *k, long off, uint32_t size, uint16_t out[3][20])
{
	static const uint32_t bw[3] = { 0x1000, 0x1800, 0x2000 };
	uint32_t base = KERNEL_BASE + off, end = base + size, target = 0;
	int b;

	for (b = 0; b < 3; b++) {
		struct regs r = { { 0 }, 0 };
		int z = -1, seen[20] = { 0 };	/* z: -1 unknown, 0, 1 */
		uint32_t pc = base;

		while (pc < end) {
			uint32_t w = le32(k + (pc - KERNEL_BASE)), c = w >> 28, next = pc + 4;
			unsigned int rd = w >> 12 & 0xf;
			int ok = c == 0xe ? 1 : c == 0 ? z : c == 1 ? (z < 0 ? -1 : !z) : -1;

			if ((w & 0x0f000000) == 0x0b000000) {			/* bl */
				if (ok == 1) {
					uint32_t t = pc + 8 + branch_off(w);

					if (reg_known(&r, 1) && reg_known(&r, 2) &&
					    r.v[1] >= 0x181 && r.v[1] <= 0x194 && r.v[2] == 0x7ff) {
						unsigned int i = r.v[1] - 0x181;

						if (!reg_known(&r, 3) || r.v[3] > 0x7ff || seen[i]++ ||
						    (target && t != target))
							return -1;
						target = t;
						out[b][i] = r.v[3];
					}
					r.known &= ~(1u << 0 | 1u << 1 | 1u << 2 | 1u << 3 | 1u << 12);
				}
			} else if ((w & 0x0f000000) == 0x0a000000) {		/* b */
				uint32_t t = pc + 8 + branch_off(w);

				if (ok == 1 && t > pc && t < end)
					next = t;
			} else if ((w & 0x0fe00000) == 0x03a00000) {		/* mov rd, #imm */
				if (ok >= 0 && ok)
					set_reg(&r, rd, 1, arm_imm(w));
				else if (ok < 0)
					set_reg(&r, rd, 0, 0);
			} else if ((w & 0x0fe00ff0) == 0x01a00000) {		/* mov rd, rm */
				if (ok == 1)
					set_reg(&r, rd, reg_known(&r, w & 0xf), r.v[w & 0xf]);
				else if (ok < 0)
					set_reg(&r, rd, 0, 0);
			} else if ((w & 0x0f7f0000) == 0x051f0000) {		/* ldr rd, [pc, #off] */
				uint32_t a = pc + 8 + ((w & 0x800000) ? (w & 0xfff) : -(w & 0xfff));

				if (ok == 1 && a >= base && a + 4 <= end)
					set_reg(&r, rd, 1, le32(k + (a - KERNEL_BASE)));
				else if (ok != 0)
					set_reg(&r, rd, 0, 0);
			} else if ((w & 0x0fe00000) == 0x02000000 && arm_imm(w) == 0x3800) {
				if (ok != 0)					/* and rd, rn, #0x3800 */
					set_reg(&r, rd, 1, bw[b]);
			} else if ((w & 0x0ff00000) == 0x03500000) {		/* cmp rn, #imm */
				if (ok != 0) {
					unsigned int rn = w >> 16 & 0xf;

					z = reg_known(&r, rn) ? r.v[rn] == arm_imm(w) : -1;
				}
			} else if ((w & 0x0c000000) == 0) {			/* other data processing */
				unsigned int op = w >> 21 & 0xf;

				if (ok != 0) {
					if (op < 8 || op > 11)
						set_reg(&r, rd, 0, 0);
					if (w & 0x00100000)
						z = -1;
				}
			} else if ((w & 0x0c000000) == 0x04000000) {		/* other load/store */
				if (ok != 0 && (w & 0x00100000))
					set_reg(&r, rd, 0, 0);
			}
			pc = next;
		}
		for (int i = 0; i < 20; i++)
			if (seen[i] != 1)
				return -1;
	}
	return 0;
}

/*
 * CCK TX filters (clean-room spec 44 §6.3): run the function from its entry, following
 * branches, with PHY revision 1 and the set number as second argument. Its
 * only register-relative load is the PHY revision. Each call or tail jump out
 * of the function is one simple PHY write (r1 = register, r2 = value).
 */
static int extract_cck(const uint8_t *k, long off, uint32_t size, unsigned int set, uint16_t out[10])
{
	uint32_t base = KERNEL_BASE + off, end = base + size, pc = base;
	struct regs r = { { 0 }, 0 };
	int fl = 0, n = 0, steps;	/* fl: flags known */
	int N = 0, Z = 0, C = 0;

	set_reg(&r, 1, 1, 1);
	set_reg(&r, 2, 1, set);
	for (steps = 0; steps < 400; steps++) {
		uint32_t w = le32(k + (pc - KERNEL_BASE)), c = w >> 28, next = pc + 4;
		unsigned int rd = w >> 12 & 0xf, rn = w >> 16 & 0xf;
		int ok;

		(void)N;
		switch (c) {
		case 0xe: ok = 1; break;
		case 0x0: ok = Z; break;
		case 0x1: ok = !Z; break;
		case 0x2: ok = C; break;
		case 0x3: ok = !C; break;
		case 0x8: ok = C && !Z; break;
		case 0x9: ok = !C || Z; break;
		default: return -1;
		}
		if (c != 0xe && !fl)
			return -1;
		if ((w & 0x0e000000) == 0x0a000000) {				/* b, bl */
			uint32_t t = pc + 8 + branch_off(w);

			if (ok) {
				if (t >= base && t < end && !(w & 0x01000000)) {
					next = t;
				} else {
					if (!reg_known(&r, 1) || !reg_known(&r, 2) || n >= 10 ||
					    r.v[1] != 0x0ec + (uint32_t)n || r.v[2] > 0xffff)
						return -1;
					out[n++] = r.v[2];
					if (!(w & 0x01000000))
						return n == 10 ? 0 : -1;
					r.known &= ~(1u << 0 | 1u << 1 | 1u << 2 | 1u << 3 | 1u << 12);
				}
			}
		} else if ((w & 0x0e508000) == 0x08108000) {			/* ldm ..., {.., pc} */
			if (ok)
				return n == 10 ? 0 : -1;
		} else if ((w & 0x0e000000) == 0x08000000) {			/* push */
		} else if ((w & 0x0f7f0000) == 0x051f0000) {			/* ldr rd, [pc, #off] */
			uint32_t a = pc + 8 + ((w & 0x800000) ? (w & 0xfff) : -(w & 0xfff));

			if (ok) {
				if (a < base || a + 4 > end)
					return -1;
				set_reg(&r, rd, 1, le32(k + (a - KERNEL_BASE)));
			}
		} else if ((w & 0x0e500000) == 0x04100000) {			/* ldr rd, [rn, #imm] */
			if (ok)
				set_reg(&r, rd, 1, 1);	/* the PHY revision */
		} else if ((w & 0x0c000000) == 0) {
			unsigned int op = w >> 21 & 0xf;
			int bk;
			uint32_t b;

			if (w & 0x02000000) {
				bk = 1;
				b = arm_imm(w);
			} else {
				bk = !(w & 0xff0) && reg_known(&r, w & 0xf);
				b = r.v[w & 0xf];
			}
			if (!ok) {
			} else if (op == 10) {					/* cmp */
				uint32_t a = r.v[rn], d;

				if (!reg_known(&r, rn) || !bk)
					return -1;
				d = a - b;
				N = d >> 31;
				Z = d == 0;
				C = a >= b;
				fl = 1;
			} else if (op == 13) {					/* mov */
				set_reg(&r, rd, bk, b);
			} else if (op == 12) {					/* orr */
				int known = bk && reg_known(&r, rn);

				set_reg(&r, rd, known, r.v[rn] | b);
				if (w & 0x00100000) {
					if (!known)
						return -1;
					N = r.v[rd] >> 31;
					Z = r.v[rd] == 0;
					fl = 1;
				}
			} else {
				set_reg(&r, rd, 0, 0);
			}
		}
		pc = next;
		if (pc < base || pc >= end)
			return -1;
	}
	return -1;
}

static int write_object(const char *dir, const char *file, const uint8_t *data, uint32_t size)
{
	char path[512], tmp[520];
	FILE *f;

	snprintf(path, sizeof(path), "%s/%s", dir, file);
	snprintf(tmp, sizeof(tmp), "%s.tmp", path);
	f = fopen(tmp, "wb");
	if (!f || fwrite(data, 1, size, f) != size || fclose(f)) {
		fprintf(stderr, "cannot write %s: %s\n", tmp, strerror(errno));
		return -1;
	}
	if (rename(tmp, path)) {
		fprintf(stderr, "cannot rename %s: %s\n", tmp, strerror(errno));
		return -1;
	}
	fprintf(stderr, "wrote %s (%u bytes)\n", path, size);
	return 0;
}

static int make_dir(const char *dir, const char *sub)
{
	char path[512];

	snprintf(path, sizeof(path), "%s%s%s", dir, sub ? "/" : "", sub ? sub : "");
	if (mkdir(path, 0755) && errno != EEXIST) {
		fprintf(stderr, "cannot create %s: %s\n", path, strerror(errno));
		return -1;
	}
	return 0;
}

int main(int argc, char **argv)
{
	const char *bank_path, *outdir;
	uint8_t *bank, *k, *cat;
	size_t blen, klen = 0;
	struct symtab st;
	uint32_t major, minor, catlen = 0;
	long offs[NOBJ], clm, frx, fcck;
	uint16_t rxf[3][20], cckf[2][10];
	uint8_t rxb[120], cckb[40];
	size_t i;

	if (argc == 2 && !strcmp(argv[1], "--stamp")) {
		fputs(FORMAT_STAMP, stdout);
		return 0;
	}
	if (argc != 3) {
		fprintf(stderr, "usage: %s <apple bank (mtd or file)> <output dir>\n"
			"       %s --stamp\n", argv[0], argv[0]);
		return 2;
	}
	bank_path = argv[1];
	outdir = argv[2];

	bank = read_file(bank_path, &blen);
	if (!bank) {
		fprintf(stderr, "cannot read %s\n", bank_path);
		return 1;
	}
	k = inflate_kernel(bank, blen, &klen);
	free(bank);
	if (!k) {
		fprintf(stderr, "no gzip-compressed kernel found\n");
		return 1;
	}
	if (find_symtab(k, klen, &st)) {
		fprintf(stderr, "no embedded symbol table found\n");
		return 1;
	}
	if (read_version(&st, k, klen, "d11ucode_ge40_bommajor", &major) ||
	    read_version(&st, k, klen, "d11ucode_ge40_bomminor", &minor)) {
		fprintf(stderr, "microcode version symbols not found\n");
		return 1;
	}
	if (major != EXPECT_MAJOR || minor != EXPECT_MINOR) {
		fprintf(stderr, "microcode %u.%u, expected %u.%u: refusing\n",
			major, minor, EXPECT_MAJOR, EXPECT_MINOR);
		return 1;
	}
	fprintf(stderr, "microcode %u.%u\n", major, minor);

	/* Check everything before writing anything. */
	for (i = 0; i < NOBJ; i++) {
		const struct object *o = &objects[i];
		uint32_t size;
		const char *err = NULL;

		offs[i] = lookup(&st, klen, o->symbol, &size);
		if (offs[i] < 0)
			err = "not found";
		else if (count_symbol(&st, o->symbol) != 1)
			err = "ambiguous symbol";
		else if (o->size && size != o->size)
			err = "unexpected size";
		else if (check_object(o, k + offs[i], size))
			err = "unexpected content";
		if (err) {
			fprintf(stderr, "%s: %s\n", o->symbol, err);
			return 1;
		}
	}
	cat = build_catalogue(&st, k, klen, &catlen);
	if (!cat) {
		fprintf(stderr, "%s: missing or unexpected\n", CATALOGUE);
		return 1;
	}
	clm = find_clm(k, klen);
	if (clm < 0) {
		fprintf(stderr, "regulatory table: %s\n",
			clm == -2 ? "more than one candidate" : "not found");
		return 1;
	}
	frx = find_function(&st, k, klen, &fn_rxfilt);
	fcck = find_function(&st, k, klen, &fn_cckfilt);
	if (frx < 0 || fcck < 0) {
		fprintf(stderr, "filter code: %s\n", (frx == -2 || fcck == -2) ?
			"more than one candidate" : "not found (size or fingerprint)");
		return 1;
	}
	if (extract_rxfilt(k, frx, fn_rxfilt.size, rxf) ||
	    extract_cck(k, fcck, fn_cckfilt.size, 0, cckf[0]) ||
	    extract_cck(k, fcck, fn_cckfilt.size, 1, cckf[1])) {
		fprintf(stderr, "filter code: unexpected instructions\n");
		return 1;
	}
	for (i = 0; i < 60; i++) {
		rxb[2 * i] = rxf[i / 20][i % 20];
		rxb[2 * i + 1] = rxf[i / 20][i % 20] >> 8;
	}
	for (i = 0; i < 20; i++) {
		cckb[2 * i] = cckf[i / 10][i % 10];
		cckb[2 * i + 1] = cckf[i / 10][i % 10] >> 8;
	}
	if (make_dir(outdir, NULL) || make_dir(outdir, SUBDIR))
		return 1;
	if (write_object(outdir, RXFILT_FILE, rxb, sizeof(rxb)) ||
	    write_object(outdir, CCKFILT_FILE, cckb, sizeof(cckb)))
		return 1;
	if (write_object(outdir, CLM_FILE, k + clm,
			 klen - clm < CLM_WINDOW ? klen - clm : CLM_WINDOW))
		return 1;
	for (i = 0; i < NOBJ; i++)
		if (write_object(outdir, objects[i].file, k + offs[i],
				 objects[i].copy ? objects[i].copy : objects[i].size))
			return 1;
	if (write_object(outdir, CATALOGUE_FILE, cat, catlen) ||
	    write_object(outdir, SUBDIR "/.complete", (const uint8_t *)FORMAT_STAMP,
			 strlen(FORMAT_STAMP)))
		return 1;
	free(cat);
	free(k);
	return 0;
}
