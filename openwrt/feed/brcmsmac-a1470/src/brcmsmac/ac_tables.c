// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: the tables that a1470-fwcutter extracts on the board
 * (loading and shape checks), and access to the AC-PHY tables.
 *
 * Specifications: project specification of step 2 §4.1 (files and their
 * shapes), clean-room specs 06 §3.1 to §3.3 and §4, 08
 * §3.1, 09 §3, 44 §4.1 and §4.2 of the a1470 project. No table
 * value is in this file: the data are read from /lib/firmware at run time.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/math64.h>
#include <linux/unaligned.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define AC_FW_DIR "brcm/a1470/"

static const struct {
	const char *name;
	size_t size;
} ac_tbl_files[AC_TBL_NUM] = {
	[AC_TBL_INIT]		= { AC_FW_DIR "acphy-init-tables.bin", 7232 },
	[AC_TBL_RESET2RX_CMD]	= { AC_FW_DIR "rfseq-reset2rx-cmd.bin", 32 },
	[AC_TBL_RESET2RX_DLY]	= { AC_FW_DIR "rfseq-reset2rx-dly.bin", 32 },
	[AC_TBL_FILT_CORNERS]	= { AC_FW_DIR "rfseq-filter-corners.bin", 4 },
	[AC_TBL_TIA_CORNERS]	= { AC_FW_DIR "rfseq-tia-corners.bin", 4 },
	[AC_TBL_RX2TX_CMD]	= { AC_FW_DIR "rfseq-rx2tx-cmd.bin", 32 },
	[AC_TBL_TX2RX_CMD]	= { AC_FW_DIR "rfseq-tx2rx-cmd.bin", 32 },
	[AC_TBL_SPATIAL]	= { AC_FW_DIR "spatial-expansion.bin", 972 },
	[AC_TBL_RADIO_PREF]	= { AC_FW_DIR "radio-preferred-regs.bin", 100 },
	[AC_TBL_CHAN_TUNE]	= { AC_FW_DIR "radio-channel-tuning.bin", 8932 },
	[AC_TBL_RX_RESAMP]	= { AC_FW_DIR "rx-resampler.bin", 4428 },
	[AC_TBL_TX_RESAMP]	= { AC_FW_DIR "tx-resampler.bin", 4428 },
	[AC_TBL_TSSI_REF]	= { AC_FW_DIR "tssi-reference.bin", 600 },
	[AC_TBL_TXGAIN_2G]	= { AC_FW_DIR "txgain-2g.bin", 768 },
	[AC_TBL_TXGAIN_5G]	= { AC_FW_DIR "txgain-5g.bin", 768 },
	[AC_TBL_BW20_030]	= { AC_FW_DIR "rfseq-bw20-030.bin", 16 },
	[AC_TBL_BW20_0A0]	= { AC_FW_DIR "rfseq-bw20-0a0.bin", 16 },
	[AC_TBL_BW20_040]	= { AC_FW_DIR "rfseq-bw20-040.bin", 16 },
	[AC_TBL_BW20_0B0]	= { AC_FW_DIR "rfseq-bw20-0b0.bin", 16 },
	[AC_TBL_BW20_050]	= { AC_FW_DIR "rfseq-bw20-050.bin", 16 },
	[AC_TBL_BW20_0C0]	= { AC_FW_DIR "rfseq-bw20-0c0.bin", 16 },
	[AC_TBL_FEM]		= { AC_FW_DIR "fem-control.bin", 32 },
	[AC_TBL_RX_FILT]	= { AC_FW_DIR "rx-filters.bin", 2 * AC_RXFILT_N * 3 },
	[AC_TBL_CCK_FILT]	= { AC_FW_DIR "cck-tx-filters.bin", 2 * AC_CCKFILT_N * 2 },
};

/*
 * Catalogue of the first init for AC-PHY rev 0 and 1 (clean-room spec 06 §4.1): table
 * ID, entry width and entry count of each row, in writing order. These are
 * interface facts of the spec; the entries come from the file.
 */
static const struct {
	u16 id;
	u8 width;
	u16 n;
} ac_init_catalogue[AC_INIT_ROWS] = {
	{ 0x01, 16, 128 }, { 0x02, 8, 38 }, { 0x04, 8, 256 }, { 0x03, 32, 256 },
	{ 0x05, 32, 22 },
	{ 0x40, 16, 128 }, { 0x60, 16, 128 }, { 0x80, 16, 128 },
	{ 0x41, 32, 128 }, { 0x61, 32, 128 }, { 0x81, 32, 128 },
	{ 0x42, 16, 128 }, { 0x62, 16, 128 }, { 0x82, 16, 128 },
	{ 0x40, 16, 128 }, { 0x60, 16, 128 }, { 0x80, 16, 128 },
	{ 0x47, 32, 64 }, { 0x67, 32, 64 }, { 0x87, 32, 64 },
	{ 0x48, 32, 64 }, { 0x68, 32, 64 }, { 0x88, 32, 64 },
};

#define AC_CHAN_TUNE_ENTRY	(AC_CHAN_TUNE_WORDS * 2)	/* 116 bytes */
#define AC_CHAN_TUNE_N		77
#define AC_RESAMP_ENTRY		12
#define AC_RESAMP_N		123	/* entries per width block */
#define AC_RADIO_PREF_N		24

/*
 * 802.11 centre frequency of a channel number. The 2069 tuning table
 * (clean-room spec 08 §3.1) puts numbers 184 to 216 on the 4000 MHz base; the
 * resampler tables (clean-room spec 09 §3.1, §3.2) go on up to 228 on that base
 * (4920 to 5140 MHz) and never use 184 or more on the 5000 MHz base
 * (measured on the A1470, 19/11/2026), so they take the wider bound.
 */
static u32 ac_chan_freq_base(u8 ch, u8 last_4g)
{
	if (ch >= 1 && ch <= 13)
		return 2407 + 5 * ch;
	if (ch == 14)
		return 2484;
	if (ch >= 184 && ch <= last_4g)
		return 4000 + 5 * ch;
	return 5000 + 5 * ch;
}

static u32 ac_chan_freq(u8 ch)
{
	return ac_chan_freq_base(ch, 216);
}

static u32 ac_resamp_chan_freq(u8 ch)
{
	return ac_chan_freq_base(ch, 255);
}

/* Container "A47T" (etape-2 §4.1): header, then rows of 4 words + entries */
static int ac_check_init(struct brcms_ac *ac, const struct firmware *fw)
{
	const u8 *p = fw->data, *end = fw->data + fw->size;
	u32 n;
	int i;

	if (fw->size < 8 || memcmp(p, "A47T", 4)) {
		ac_err(ac, "acphy-init-tables: no A47T header\n");
		return -EINVAL;
	}
	n = get_unaligned_le32(p + 4);
	if (n != AC_INIT_ROWS) {
		ac_err(ac, "acphy-init-tables: %u rows, expected %u\n", n,
		       AC_INIT_ROWS);
		return -EINVAL;
	}
	p += 8;
	for (i = 0; i < AC_INIT_ROWS; i++) {
		struct brcms_ac_init_row *r = &ac->init_rows[i];
		size_t len;

		if (end - p < 8)
			goto short_file;
		r->id = get_unaligned_le16(p);
		r->offset = get_unaligned_le16(p + 2);
		r->width = get_unaligned_le16(p + 4);
		r->n = get_unaligned_le16(p + 6);
		p += 8;
		if (r->id != ac_init_catalogue[i].id ||
		    r->width != ac_init_catalogue[i].width ||
		    r->n != ac_init_catalogue[i].n || r->offset != 0) {
			ac_err(ac, "acphy-init-tables: row %d is %02x/%u/%u/%u, clean-room spec 06 says %02x/0/%u/%u\n",
			       i, r->id, r->offset, r->width, r->n,
			       ac_init_catalogue[i].id,
			       ac_init_catalogue[i].width,
			       ac_init_catalogue[i].n);
			return -EINVAL;
		}
		len = (size_t)r->n * (r->width / 8);
		if (end - p < len)
			goto short_file;
		r->data = p;
		p += ALIGN(len, 4);
	}
	if (p != end) {
		ac_err(ac, "acphy-init-tables: %td bytes after the last row\n",
		       end - p);
		return -EINVAL;
	}
	return 0;

short_file:
	ac_err(ac, "acphy-init-tables: file too short at row %d\n", i);
	return -EINVAL;
}

/* Preferred radio registers: 24 (address, value) pairs, then 0xFFFF */
static int ac_check_radio_pref(struct brcms_ac *ac, const struct firmware *fw)
{
	int i;

	for (i = 0; i < AC_RADIO_PREF_N; i++)
		if (get_unaligned_le16(fw->data + 4 * i) == 0xffff)
			break;
	if (i != AC_RADIO_PREF_N ||
	    get_unaligned_le16(fw->data + 4 * AC_RADIO_PREF_N) != 0xffff) {
		ac_err(ac, "radio-preferred-regs: end mark at pair %d, expected %d\n",
		       i, AC_RADIO_PREF_N);
		return -EINVAL;
	}
	return 0;
}

/* Channel tuning table: word 1 = 802.11 frequency of word 0 (clean-room spec 08 A1) */
static int ac_check_chan_tune(struct brcms_ac *ac, const struct firmware *fw)
{
	unsigned int i, n2g = 0, n5g = 0;
	const u8 *e;
	u16 ch, f;

	for (i = 0; i < AC_CHAN_TUNE_N; i++) {
		e = fw->data + i * AC_CHAN_TUNE_ENTRY;
		ch = get_unaligned_le16(e);
		f = get_unaligned_le16(e + 2);
		if (ch > 0xff || f != ac_chan_freq(ch)) {
			ac_err(ac, "radio-channel-tuning: entry %u: channel %u at %u MHz, expected %u MHz\n",
			       i, ch, f, ch > 0xff ? 0 : ac_chan_freq(ch));
			return -EINVAL;
		}
		if (f < 3000)
			n2g++;
		else
			n5g++;
	}
	ac_info(ac, "J3-08-A1: 2069 channel table: %u entries (%u in 2.4 GHz, %u in 5 GHz)\n",
		AC_CHAN_TUNE_N, n2g, n5g);
	return 0;
}

/*
 * Resampler tables (clean-room spec 09 §3.1, §3.2): channel byte and frequency of each
 * entry of the 20 MHz block; the TX ratios are compared with the formula of
 * §3.2 and the 5 GHz RX ratios with that of §3.1 (logged, not refused).
 */
static int ac_check_resamp(struct brcms_ac *ac, enum brcms_ac_tbl t,
			   const struct firmware *fw)
{
	unsigned int i, bad = 0, checked = 0;
	const u8 *e;
	u32 got, want;
	u16 f;
	u64 num, den;

	for (i = 0; i < AC_RESAMP_N; i++) {
		e = fw->data + i * AC_RESAMP_ENTRY;
		f = get_unaligned_le16(e + 2);
		if (f != ac_resamp_chan_freq(e[0])) {
			ac_err(ac, "%s: entry %u: channel %u at %u MHz\n",
			       ac_tbl_files[t].name, i, e[0], f);
			return -EINVAL;
		}
		if (t == AC_TBL_TX_RESAMP) {
			if (f > 3000) {
				num = (u64)1920 << 24;
				den = f;
			} else {
				num = (u64)2560 << 24;
				den = 3 * (u64)f;
			}
			want = (u32)div64_u64(num + den / 2, den);
			got = get_unaligned_le32(e + 4);
			checked++;
			if (got != want || get_unaligned_le32(e + 8) != want)
				bad++;
		} else if (f > 3000) {
			want = (u32)div_u64(((u64)f << 17) + 15, 30) & 0xffffff;
			got = get_unaligned_le16(e + 4) |
			      ((u32)get_unaligned_le16(e + 6) << 16);
			checked++;
			if ((got & 0xffffff) != want)
				bad++;
		}
	}
	ac_info(ac, "%s: 20 MHz block, %u entries, %u of %u ratios differ from the formula of clean-room spec 09\n",
		ac_tbl_files[t].name, AC_RESAMP_N, bad, checked);
	return 0;
}

/* RX digital filters (clean-room spec 44 §4.1): every value fits in 11 bits */
static int ac_check_rxfilt(struct brcms_ac *ac, const struct firmware *fw)
{
	unsigned int i;
	u16 v;

	for (i = 0; i < 3 * AC_RXFILT_N; i++) {
		v = get_unaligned_le16(fw->data + 2 * i);
		if (v & ~0x07ffu) {
			ac_err(ac, "%s: word %u (set %u, register %03x) is %04x, wider than 11 bits\n",
			       ac_tbl_files[AC_TBL_RX_FILT].name, i,
			       i / AC_RXFILT_N, 0x181 + i % AC_RXFILT_N, v);
			return -EINVAL;
		}
	}
	return 0;
}

int brcms_ac_tables_request(struct brcms_ac *ac)
{
	struct device *dev = &ac->core->dev;
	int i, ret = 0;

	for (i = 0; i < AC_TBL_NUM; i++) {
		ret = request_firmware(&ac->tbl[i], ac_tbl_files[i].name, dev);
		if (ret) {
			ac_err(ac, "%s: not found (%d)\n", ac_tbl_files[i].name,
			       ret);
			break;
		}
		if (ac->tbl[i]->size != ac_tbl_files[i].size) {
			ac_err(ac, "%s: %zu bytes, expected %zu\n",
			       ac_tbl_files[i].name, ac->tbl[i]->size,
			       ac_tbl_files[i].size);
			ret = -EINVAL;
			break;
		}
	}
	if (!ret)
		ret = ac_check_init(ac, ac->tbl[AC_TBL_INIT]);
	if (!ret)
		ret = ac_check_radio_pref(ac, ac->tbl[AC_TBL_RADIO_PREF]);
	if (!ret)
		ret = ac_check_chan_tune(ac, ac->tbl[AC_TBL_CHAN_TUNE]);
	if (!ret)
		ret = ac_check_resamp(ac, AC_TBL_RX_RESAMP,
				      ac->tbl[AC_TBL_RX_RESAMP]);
	if (!ret)
		ret = ac_check_resamp(ac, AC_TBL_TX_RESAMP,
				      ac->tbl[AC_TBL_TX_RESAMP]);
	if (!ret)
		ret = ac_check_rxfilt(ac, ac->tbl[AC_TBL_RX_FILT]);
	if (ret) {
		ac_err(ac, "J3 tables not usable (%d); run a1470-fwcutter\n", ret);
		brcms_ac_tables_release(ac);
		return ret;
	}
	ac_info(ac, "J3: %d extracted tables loaded from /lib/firmware/" AC_FW_DIR "\n",
		AC_TBL_NUM);
	return 0;
}

void brcms_ac_tables_release(struct brcms_ac *ac)
{
	int i;

	for (i = 0; i < AC_TBL_NUM; i++) {
		release_firmware(ac->tbl[i]);
		ac->tbl[i] = NULL;
	}
	memset(ac->init_rows, 0, sizeof(ac->init_rows));
}

/* First entry of the channel tuning table for a channel (clean-room spec 08 §2.2) */
const u8 *brcms_ac_chan_entry(struct brcms_ac *ac, u8 chan)
{
	const u8 *e;
	int i;

	for (i = 0; i < AC_CHAN_TUNE_N; i++) {
		e = ac->tbl[AC_TBL_CHAN_TUNE]->data + i * AC_CHAN_TUNE_ENTRY;
		if (get_unaligned_le16(e) == chan)
			return e;
	}
	return NULL;
}

u16 brcms_ac_chan_word(const u8 *entry, unsigned int i)
{
	return get_unaligned_le16(entry + 2 * i);
}

/*
 * Entry of a resampler table (clean-room spec 09 §2.5, 1 and 2) in the block of a
 * width: 0 = 20 MHz, 1 = 40 MHz, 2 = 80 MHz (clean-room spec 25 §2.3 point 1, §3.1)
 */
const u8 *brcms_ac_resamp_entry(struct brcms_ac *ac, enum brcms_ac_tbl t,
				 u8 chan, unsigned int blk)
{
	const u8 *e;
	int i;

	if (blk > 2)
		return NULL;
	for (i = 0; i < AC_RESAMP_N; i++) {
		e = ac->tbl[t]->data + (blk * AC_RESAMP_N + i) * AC_RESAMP_ENTRY;
		if (e[0] == chan)
			return e;
	}
	return NULL;
}

/* ---------------------------------------------------------------------- */
/* PHY table access (clean-room spec 06 §3.1 to §3.3)                                 */
/* ---------------------------------------------------------------------- */

/* "Data only" accesses: 16 bits at 0x3FE, address untouched (clean-room spec 02 §2.2) */
static void ac_phy_data_write(struct brcms_ac *ac, u16 v)
{
	bcma_write16(ac->core, AC_D11_PHYREGDATA, v);
}

static u16 ac_phy_data_read(struct brcms_ac *ac)
{
	return bcma_read16(ac->core, AC_D11_PHYREGDATA);
}

/* Write of a table, entries little-endian, no framing (clean-room spec 06 §3.1) */
void brcms_ac_tbl_write_raw(struct brcms_ac *ac, u16 id, u16 off, u8 width,
			    u16 n, const u8 *p)
{
	u32 v;
	u16 i;

	brcms_ac_phy_write(ac, ACPHY_TABLE_ID, id);
	brcms_ac_phy_write(ac, ACPHY_TABLE_OFFSET, off);
	for (i = 0; i < n; i++) {
		switch (width) {
		case 8:
			brcms_ac_phy_write(ac, ACPHY_TABLE_DATA1, *p);
			p += 1;
			break;
		case 16:
			brcms_ac_phy_write(ac, ACPHY_TABLE_DATA1,
					   get_unaligned_le16(p));
			p += 2;
			break;
		case 32:
			v = get_unaligned_le32(p);
			brcms_ac_phy_write(ac, ACPHY_TABLE_DATA2, v >> 16);
			brcms_ac_phy_write(ac, ACPHY_TABLE_DATA1, v & 0xffff);
			p += 4;
			break;
		case 48:
			brcms_ac_phy_write(ac, ACPHY_TABLE_DATA3,
					   get_unaligned_le16(p));
			ac_phy_data_write(ac, get_unaligned_le16(p + 2));
			ac_phy_data_write(ac, get_unaligned_le16(p + 4));
			p += 6;
			break;
		}
	}
}

/* Read of a table into little-endian entries, no framing (clean-room spec 06 §3.2) */
void brcms_ac_tbl_read_raw(struct brcms_ac *ac, u16 id, u16 off, u8 width,
			   u16 n, u8 *p)
{
	u32 lo, hi;
	u16 i;

	brcms_ac_phy_write(ac, ACPHY_TABLE_ID, id);
	brcms_ac_phy_write(ac, ACPHY_TABLE_OFFSET, off);
	for (i = 0; i < n; i++) {
		switch (width) {
		case 8:
			*p = brcms_ac_phy_read(ac, ACPHY_TABLE_DATA1) & 0xff;
			p += 1;
			break;
		case 16:
			put_unaligned_le16(brcms_ac_phy_read(ac, ACPHY_TABLE_DATA1), p);
			p += 2;
			break;
		case 32:
			lo = brcms_ac_phy_read(ac, ACPHY_TABLE_DATA1);
			hi = brcms_ac_phy_read(ac, ACPHY_TABLE_DATA2);
			put_unaligned_le32(lo | hi << 16, p);
			p += 4;
			break;
		case 48:
			put_unaligned_le16(brcms_ac_phy_read(ac, ACPHY_TABLE_DATA3), p);
			put_unaligned_le16(ac_phy_data_read(ac), p + 2);
			put_unaligned_le16(ac_phy_data_read(ac), p + 4);
			p += 6;
			break;
		}
	}
}

/* Freeze of the PHY over a series of accesses: bit 1 of 0x19E (06 §3.3) */
u16 brcms_ac_freeze(struct brcms_ac *ac)
{
	u16 saved = brcms_ac_phy_read(ac, ACPHY_RXFE_CTL) & ACPHY_RXFE_FREEZE;

	brcms_ac_phy_mod(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_FREEZE,
			 ACPHY_RXFE_FREEZE);
	return saved;
}

void brcms_ac_thaw(struct brcms_ac *ac, u16 saved)
{
	brcms_ac_phy_mod(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_FREEZE, saved);
}

/* Framing of a table access after the initial load (clean-room spec 06 §3.3) */
static u16 ac_tbl_frame_enter(struct brcms_ac *ac)
{
	u16 saved;

	if (!brcms_ac_mac_suspend(ac))					/* 1 */
		ac->fram_fail++;
	udelay(2);
	saved = brcms_ac_phy_read(ac, ACPHY_RXFE_CTL) &			/* 2 */
		(ACPHY_RXFE_RESET | ACPHY_RXFE_FREEZE);
	brcms_ac_ioctl(ac, AC_IOCTL_FGC, AC_IOCTL_FGC);			/* 3 */
	udelay(2);
	brcms_ac_phy_mod(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_FREEZE,		/* 4 */
			 ACPHY_RXFE_FREEZE);
	brcms_ac_phy_mod(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_RESET,
			 ACPHY_RXFE_RESET);
	return saved;
}

static void ac_tbl_frame_exit(struct brcms_ac *ac, u16 saved)
{
	brcms_ac_phy_mod(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_RESET, saved);	/* 6 */
	brcms_ac_phy_mod(ac, ACPHY_RXFE_CTL, ACPHY_RXFE_FREEZE, saved);
	brcms_ac_ioctl(ac, AC_IOCTL_FGC, 0);				/* 7 */
	udelay(2);
	brcms_ac_mac_enable(ac);					/* 8 */
	udelay(2);
}

void brcms_ac_tbl_write(struct brcms_ac *ac, u16 id, u16 off, u8 width,
			u16 n, const u8 *data)
{
	u16 saved = ac_tbl_frame_enter(ac);

	brcms_ac_tbl_write_raw(ac, id, off, width, n, data);
	ac_tbl_frame_exit(ac, saved);
}

void brcms_ac_tbl_read(struct brcms_ac *ac, u16 id, u16 off, u8 width,
		       u16 n, u8 *data)
{
	u16 saved = ac_tbl_frame_enter(ac);

	brcms_ac_tbl_read_raw(ac, id, off, width, n, data);
	ac_tbl_frame_exit(ac, saved);
}

/* Write a whole extracted file into a table, framed */
void brcms_ac_tbl_write_fw(struct brcms_ac *ac, u16 id, u16 off, u8 width,
			   enum brcms_ac_tbl t)
{
	brcms_ac_tbl_write(ac, id, off, width,
			   ac->tbl[t]->size / (width / 8), ac->tbl[t]->data);
}

void brcms_ac_tbl_write16(struct brcms_ac *ac, u16 id, u16 off, u16 val)
{
	u8 b[2];

	put_unaligned_le16(val, b);
	brcms_ac_tbl_write(ac, id, off, 16, 1, b);
}

u16 brcms_ac_tbl_read16(struct brcms_ac *ac, u16 id, u16 off)
{
	u8 b[2];

	brcms_ac_tbl_read(ac, id, off, 16, 1, b);
	return get_unaligned_le16(b);
}
