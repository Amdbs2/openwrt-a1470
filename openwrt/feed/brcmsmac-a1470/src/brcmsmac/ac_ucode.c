// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: shared memory, microcode 840.1 and initvals loading,
 * start of the microcode and core init on the d11 core rev 42.
 *
 * Specifications: clean-room specs 04 and 05 of the
 * a1470 project. The three objects are extracted on the board
 * by a1470-fwcutter (spec etape-2 §4.1); nothing of them is in this file.
 */

#include <linux/delay.h>
#include <linux/firmware.h>
#include <linux/ktime.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

#define AC_FW_UCODE		"brcm/d11ucode42.bin"
#define AC_FW_INITVALS		"brcm/d11ac1initvals42.bin"
#define AC_FW_BSINITVALS	"brcm/d11ac1bsinitvals42.bin"

MODULE_FIRMWARE(AC_FW_UCODE);
MODULE_FIRMWARE(AC_FW_INITVALS);
MODULE_FIRMWARE(AC_FW_BSINITVALS);

/* Expected microcode version (clean-room spec 05 §3.3): 840.1 */
#define AC_UCODE_MAJOR		840
#define AC_UCODE_MINOR		1

/* Fallback thresholds of brcmsmac; retry limits in ac.h (clean-room spec 15b §3.2) */
#define AC_RETRY_SHORT_FB	3
#define AC_RETRY_LONG_FB	2

#define AC_MAXTXFRAMEBURST	8	/* M_MBURST_SIZE (clean-room spec 04 §3.6) */
#define AC_ANTCNT		10	/* M_MAX_ANTCNT */
#define AC_SYNTHPU_DLY_ACPHY	0x200	/* M_SYNTHPU_DLY, AC-PHY (clean-room spec 05 §4) */
#define AC_MAX_MAC_SUSPEND_US	83000	/* clean-room spec 04 §3.8 */

#define BFL_NOPLLDOWN		0x00000020	/* boardflags bit 5 */

/* One initvals entry (clean-room spec 04 §3.1), same shape as struct d11init */
struct ac_d11init {
	__le16 addr;
	__le16 size;
	__le32 value;
} __packed;

/* ---------------------------------------------------------------------- */
/* Shared memory and PSM scratch registers (clean-room spec 05 §3.1, §3.2)           */
/* ---------------------------------------------------------------------- */

/*
 * objaddr/objdata pairs are taken under objlock: the transmit path writes
 * M_BCMC_FID in atomic context (clean-room spec 19 §3.8) while the control paths use
 * the same window.
 */
u16 brcms_ac_read_shm(struct brcms_ac *ac, u16 offset)
{
	unsigned long fl;
	u16 v;

	spin_lock_irqsave(&ac->objlock, fl);
	bcma_write32(ac->core, AC_D11_OBJADDR, AC_OBJADDR_SHM_SEL | (offset >> 2));
	bcma_read32(ac->core, AC_D11_OBJADDR);
	v = bcma_read16(ac->core, AC_D11_OBJDATA + (offset & 2));
	spin_unlock_irqrestore(&ac->objlock, fl);
	return v;
}

void brcms_ac_write_shm(struct brcms_ac *ac, u16 offset, u16 val)
{
	unsigned long fl;

	spin_lock_irqsave(&ac->objlock, fl);
	bcma_write32(ac->core, AC_D11_OBJADDR, AC_OBJADDR_SHM_SEL | (offset >> 2));
	bcma_read32(ac->core, AC_D11_OBJADDR);
	bcma_write16(ac->core, AC_D11_OBJDATA + (offset & 2), val);
	spin_unlock_irqrestore(&ac->objlock, fl);
}

u32 brcms_ac_read_scr(struct brcms_ac *ac, u16 reg)
{
	unsigned long fl;
	u32 v;

	spin_lock_irqsave(&ac->objlock, fl);
	bcma_write32(ac->core, AC_D11_OBJADDR, AC_OBJADDR_SCR_SEL | reg);
	bcma_read32(ac->core, AC_D11_OBJADDR);
	v = bcma_read32(ac->core, AC_D11_OBJDATA);
	spin_unlock_irqrestore(&ac->objlock, fl);
	return v;
}

void brcms_ac_write_scr(struct brcms_ac *ac, u16 reg, u32 val)
{
	unsigned long fl;

	spin_lock_irqsave(&ac->objlock, fl);
	bcma_write32(ac->core, AC_D11_OBJADDR, AC_OBJADDR_SCR_SEL | reg);
	bcma_read32(ac->core, AC_D11_OBJADDR);
	bcma_write32(ac->core, AC_D11_OBJDATA, val);
	spin_unlock_irqrestore(&ac->objlock, fl);
}

/* Internal register n of the PSM, 16 bits (clean-room spec 19 §1.1: objaddr 0x3xxxx) */
void brcms_ac_write_ihr(struct brcms_ac *ac, u16 reg, u16 val)
{
	unsigned long fl;

	spin_lock_irqsave(&ac->objlock, fl);
	bcma_write32(ac->core, AC_D11_OBJADDR, AC_OBJADDR_IHR_SEL | reg);
	bcma_read32(ac->core, AC_D11_OBJADDR);
	bcma_write16(ac->core, AC_D11_OBJDATA, val);
	spin_unlock_irqrestore(&ac->objlock, fl);
}

/* ---------------------------------------------------------------------- */
/* The three files (clean-room spec 04 §3.1, §4)                                      */
/* ---------------------------------------------------------------------- */

static int ac_check_inits(struct brcms_ac *ac, const char *name,
			  const struct firmware *fw)
{
	const struct ac_d11init *in = (const void *)fw->data;
	size_t n = fw->size / sizeof(*in), i;
	unsigned int bad = 0;
	u16 addr, size;

	if (!fw->size || fw->size % sizeof(*in)) {
		ac_err(ac, "%s: size %zu is not a multiple of 8\n", name,
		       fw->size);
		return -EINVAL;
	}

	for (i = 0; i < n; i++) {
		addr = le16_to_cpu(in[i].addr);
		size = le16_to_cpu(in[i].size);
		if (addr == 0xffff)
			break;
		if ((size != 2 && size != 4) || (addr & 1) || addr >= 0x1000)
			bad++;
	}
	if (i != n - 1) {
		ac_err(ac, "%s: end mark at entry %zu of %zu\n", name, i, n);
		return -EINVAL;
	}
	if (bad)
		ac_warn(ac, "%s: %u entries of unexpected form (skipped if size)\n",
			name, bad);
	ac_info(ac, "J2-04-A1: %s: %zu bytes, %zu entries, end mark last\n",
		name, fw->size, n);
	return 0;
}

int brcms_ac_ucode_request(struct brcms_ac *ac)
{
	struct device *dev = &ac->core->dev;
	int ret;

	ret = request_firmware(&ac->fw.ucode, AC_FW_UCODE, dev);
	if (ret)
		goto err;
	ret = request_firmware(&ac->fw.initvals, AC_FW_INITVALS, dev);
	if (ret)
		goto err;
	ret = request_firmware(&ac->fw.bsinitvals, AC_FW_BSINITVALS, dev);
	if (ret)
		goto err;

	if (!ac->fw.ucode->size || ac->fw.ucode->size % 4) {
		ac_err(ac, "%s: size %zu is not a multiple of 4\n", AC_FW_UCODE,
		       ac->fw.ucode->size);
		ret = -EINVAL;
		goto err;
	}
	ac_info(ac, "J2-04-A1: %s: %zu bytes, %zu words\n", AC_FW_UCODE,
		ac->fw.ucode->size, ac->fw.ucode->size / 4);

	ret = ac_check_inits(ac, AC_FW_INITVALS, ac->fw.initvals);
	if (!ret)
		ret = ac_check_inits(ac, AC_FW_BSINITVALS, ac->fw.bsinitvals);
	if (ret)
		goto err;
	return 0;

err:
	ac_err(ac, "microcode files not usable (%d); run a1470-fwcutter\n", ret);
	brcms_ac_ucode_release(ac);
	return ret;
}

void brcms_ac_ucode_release(struct brcms_ac *ac)
{
	release_firmware(ac->fw.ucode);
	release_firmware(ac->fw.initvals);
	release_firmware(ac->fw.bsinitvals);
	memset(&ac->fw, 0, sizeof(ac->fw));
}

/* ---------------------------------------------------------------------- */
/* Loading and start (clean-room spec 04 §3.3 to §3.7)                                */
/* ---------------------------------------------------------------------- */

/* Microcode write: 0x03000000 in objaddr, dummy read, words (§3.3) */
static void ac_ucode_write(struct brcms_ac *ac)
{
	const __le32 *w = (const void *)ac->fw.ucode->data;
	size_t n = ac->fw.ucode->size / 4, i;

	bcma_write32(ac->core, AC_D11_OBJADDR, AC_OBJADDR_UCM_SEL |
		     AC_OBJADDR_WINC | AC_OBJADDR_RINC);
	bcma_read32(ac->core, AC_D11_OBJADDR);
	for (i = 0; i < n; i++)
		bcma_write32(ac->core, AC_D11_OBJDATA, le32_to_cpu(w[i]));
}

/* Initvals: size 2 = 16-bit write, 4 = 32-bit write, other sizes skipped */
static void ac_write_inits(struct brcms_ac *ac, const struct firmware *fw)
{
	const struct ac_d11init *in = (const void *)fw->data;
	size_t n = fw->size / sizeof(*in), i;
	u16 addr;

	for (i = 0; i < n; i++) {
		addr = le16_to_cpu(in[i].addr);
		if (addr == 0xffff)
			break;
		switch (le16_to_cpu(in[i].size)) {
		case 2:
			bcma_write16(ac->core, addr, le32_to_cpu(in[i].value));
			break;
		case 4:
			bcma_write32(ac->core, addr, le32_to_cpu(in[i].value));
			break;
		}
	}
}

void brcms_ac_psm_dump(struct brcms_ac *ac)
{
	ac_err(ac, "psmdebug %08x phydebug %08x psm_brc %04x 0x4d8 %04x, 0x7c0..6 %04x %04x %04x %04x, dbgst %u\n",
	       bcma_read32(ac->core, AC_D11_PSMDEBUG),
	       bcma_read32(ac->core, AC_D11_PHYDEBUG),
	       bcma_read16(ac->core, AC_D11_PSM_BRC),
	       bcma_read16(ac->core, 0x4d8),
	       bcma_read16(ac->core, 0x7c0), bcma_read16(ac->core, 0x7c2),
	       bcma_read16(ac->core, 0x7c4), bcma_read16(ac->core, 0x7c6),
	       brcms_ac_read_shm(ac, AC_M_UCODE_DBGST));
}

void brcms_ac_log_ucode(struct brcms_ac *ac, const char *when)
{
	ac_info(ac, "SHM %s: words 0x0 %u, 0x2 %u, dbgst %u\n", when,
		brcms_ac_read_shm(ac, AC_M_BOM_REV_MAJOR),
		brcms_ac_read_shm(ac, AC_M_BOM_REV_MINOR),
		brcms_ac_read_shm(ac, AC_M_UCODE_DBGST));
}

/*
 * Core init up to the start of the microcode and the initvals (clean-room spec 04
 * §3.3 to §3.6). The core is out of reset with its clocks (clean-room spec 01 §3.4).
 * Returns 0 if the microcode suspended itself.
 */
int brcms_ac_coreinit(struct brcms_ac *ac)
{
	struct bcma_device *core = ac->core;
	u32 mc, mi, t = 0;
	ktime_t t0;
	int ret = 0;

	brcms_ac_log_ucode(ac, "before the microcode (J2-05-A2)");

	/* §3.3 step 1 */
	bcma_write32(core, AC_D11_MACCONTROL,
		     AC_MCTL_IHR_EN | AC_MCTL_PSM_JMP_0 | AC_MCTL_WAKE);
	mc = bcma_read32(core, AC_D11_MACCONTROL);
	ac_info(ac, "J2-04-A2: maccontrol %08x (jmp0 %u run %u)\n", mc,
		!!(mc & AC_MCTL_PSM_JMP_0), !!(mc & AC_MCTL_PSM_RUN));

	/* §3.3 steps 2 to 4 */
	ac_ucode_write(ac);

	/* assertion 3: PSM stopped, MACSSPNDD must not rise */
	bcma_write32(core, AC_D11_MACINTSTATUS, 0xffffffff);
	udelay(100);
	ac_info(ac, "J2-04-A3: PSM stopped, macintstatus bit 0 = %u\n",
		bcma_read32(core, AC_D11_MACINTSTATUS) & AC_MI_MACSSPNDD);

	/* §3.4 */
	bcma_write32(core, AC_D11_MACINTSTATUS, 0xffffffff);
	t0 = ktime_get();
	bcma_write32(core, AC_D11_MACCONTROL, AC_MCTL_IHR_EN | AC_MCTL_INFRA |
		     AC_MCTL_PSM_RUN | AC_MCTL_WAKE);
	while (!(bcma_read32(core, AC_D11_MACINTSTATUS) & AC_MI_MACSSPNDD) &&
	       t < 1000000) {
		udelay(10);
		t += 10;
	}
	mi = bcma_read32(core, AC_D11_MACINTSTATUS);
	mc = bcma_read32(core, AC_D11_MACCONTROL);
	if (!(mi & AC_MI_MACSSPNDD)) {
		ac_err(ac, "ucode did not self-suspend!\n");
		brcms_ac_psm_dump(ac);
		ret = -ETIMEDOUT;
	} else {
		ac_info(ac, "J2-04-A4: MAC suspended after %lld us\n",
			ktime_us_delta(ktime_get(), t0));
	}
	ac->mac_suspend_depth = 1;	/* the microcode suspended itself */
	ac_info(ac, "J2-04-A5: maccontrol %08x (run %u jmp0 %u en_mac %u)\n",
		mc, !!(mc & AC_MCTL_PSM_RUN), !!(mc & AC_MCTL_PSM_JMP_0),
		!!(mc & AC_MCTL_EN_MAC));
	brcms_ac_log_ucode(ac, "after the start (J2-04-A7)");

	/* §3.5: 1 GPIO init outside the lot; 2 address table (clean-room spec 11 §3.3) */
	if (ac->rxd)
		brcms_ac_amt_clear(ac);
	ac->scr9 = brcms_ac_read_scr(ac, AC_SCR_SEQ_NUM);		/* 3 */
	ac_info(ac, "J2-05-A7: PSM scratch 9 = %08x\n", ac->scr9);
	bcma_aread32(core, BCMA_IOST);					/* 4 */
	brcms_ac_tx_a00_log(ac, "before the core initvals");	/* 15 A16 */
	ac_write_inits(ac, ac->fw.initvals);				/* 5 */
	brcms_ac_tx_log_initvals(ac);		/* clean-room spec 15b B4 */

	/* FIFO buffer memory, in place of xmtfifocmd/xmtfifodef (15 §3.1) */
	brcms_ac_txfifo_init(ac);

	/* §3.6 (TX FIFO buffer of gap 1 and DMA init: outside the lot) */
	brcms_ac_write_shm(ac, AC_M_MBURST_SIZE, AC_MAXTXFRAMEBURST);
	brcms_ac_write_shm(ac, AC_M_MAX_ANTCNT, AC_ANTCNT);
	if (ac->rxd)
		brcms_ac_rx_lazy(ac);		/* clean-room spec 11 §3.5 */
	brcms_ac_mctrl(ac, AC_MCTL_INFRA | AC_MCTL_AP | AC_MCTL_DISCARD_PMQ,
		       AC_MCTL_INFRA | AC_MCTL_DISCARD_PMQ);
	bcma_write32(core, AC_D11_TSF_CFPREP, 0x80000000);
	bcma_write32(core, AC_D11_TSF_CFPSTART, 0x02000000);
	bcma_write32(core, AC_D11_MACINTSTATUS, AC_MI_GP1);
	bcma_write32(core, AC_D11_INTMASK0, 0x00010000);
	brcms_ac_ioctl(ac, AC_IOCTL_MPCLKE, AC_IOCTL_MPCLKE);
	brcms_ac_write_shm(ac, AC_M_MACHW_VER, core->id.rev);
	brcms_ac_write_shm(ac, AC_M_MACHW_CAP_L, ac->machwcap & 0xffff);
	brcms_ac_write_shm(ac, AC_M_MACHW_CAP_H, ac->machwcap >> 16);
	brcms_ac_write_scr(ac, AC_SCR_SRC_LMT, AC_RETRY_SHORT_DEF);
	brcms_ac_write_scr(ac, AC_SCR_LRC_LMT, AC_RETRY_LONG_DEF);
	brcms_ac_write_shm(ac, AC_M_SFRMTXCNTFBRTHSD, AC_RETRY_SHORT_FB);
	brcms_ac_write_shm(ac, AC_M_LFRMTXCNTFBRTHSD, AC_RETRY_LONG_FB);
	brcms_ac_write_scr(ac, AC_SCR_SEQ_NUM, ac->scr9);		/* gap 2 */
	bcma_write16(core, AC_D11_IFS_CTL,
		     bcma_read16(core, AC_D11_IFS_CTL) & 0x0fff);
	bcma_write16(core, AC_D11_IFS_AIFSN, 1);
	bcma_write16(core, AC_D11_SCC_FASTPWRUP, AC_FASTPWRUP_DLY);	/* gap 3 */
	/* DMA engines: transmit (clean-room spec 15 §3.2), then receive (clean-room spec 11 §3.2) */
	brcms_ac_tx_dma_init(ac);
	brcms_ac_rx_dma_init(ac);
	brcms_ac_tx_a00_log(ac, "after the core init");		/* 15 A16 */

	ac_info(ac, "J2-04-A9: M_MACHW_VER reads %u\n",
		brcms_ac_read_shm(ac, AC_M_MACHW_VER));

	/* TSF clock fraction, between core init and band init (clean-room spec 04 §3.7) */
	brcms_ac_tsf_clk_frac(ac);
	return ret;
}

static void ac_write_host_flags(struct brcms_ac *ac)
{
	static const u16 off[5] = {
		AC_M_HOST_FLAGS1, AC_M_HOST_FLAGS2, AC_M_HOST_FLAGS3,
		AC_M_HOST_FLAGS4, AC_M_HOST_FLAGS5,
	};
	int i;

	for (i = 0; i < 5; i++)
		brcms_ac_write_shm(ac, off[i], ac->host_flags[i]);
}

/* Band init (clean-room spec 04 §3.7, clean-room spec 05 §3.6) */
void brcms_ac_bsinit(struct brcms_ac *ac)
{
	static const u16 off[5] = {
		AC_M_HOST_FLAGS1, AC_M_HOST_FLAGS2, AC_M_HOST_FLAGS3,
		AC_M_HOST_FLAGS4, AC_M_HOST_FLAGS5,
	};
	u16 hf5;
	int i;

	/* 1. host flags: all 0 but FORCEFASTCLK from boardflags (minimum for J2) */
	memset(ac->host_flags, 0, sizeof(ac->host_flags));
	if (ac->cal.boardflags & BFL_NOPLLDOWN)
		ac->host_flags[0] |= AC_MHF1_FORCEFASTCLK;
	/* word 3 bit 6: aggregation by the microcode (clean-room spec 20 §3.1 step 1) */
	ac->host_flags[2] |= brcms_ac_ampdu_hf3(ac);
	bcma_read16(ac->core, AC_D11_PHYVERSION);
	ac_write_host_flags(ac);

	/* 2. */
	ac_write_inits(ac, ac->fw.bsinitvals);
	/*
	 * The initvals leave the power field of the rate entries at 0 (clean-room spec
	 * 16b §3.2); J8 pass 3b writes it again at the targets of the tune.
	 */
	memset(ac->rt_att, 0, sizeof(ac->rt_att));

	/* 3. PHY init on the channel (J3, clean-room spec 06 §3.9); band SHM words */
	if (ac->chanspec_req)
		brcms_ac_phy_init(ac, ac->chanspec_req);
	brcms_ac_tx_bsinit_slot(ac);	/* clean-room spec 15b §3.1 steps 6, 7 */
	brcms_ac_write_shm(ac, AC_M_PHYTYPE, ac->phy_type);
	brcms_ac_write_shm(ac, AC_M_PHYVER, ac->phy_rev);
	brcms_ac_write_shm(ac, AC_M_SYNTHPU_DLY, AC_SYNTHPU_DLY_ACPHY);

	/* host flags word 5 bit 3: 1 in 5 GHz, after the PHY init */
	hf5 = ac->band_2g ? ac->host_flags[4] & ~AC_MHF5_BAND5G :
			    ac->host_flags[4] | AC_MHF5_BAND5G;
	if (hf5 != ac->host_flags[4]) {
		ac->host_flags[4] = hf5;
		brcms_ac_write_shm(ac, AC_M_HOST_FLAGS5, hf5);
	}
	brcms_ac_tx_bsinit_end(ac);	/* clean-room spec 15b §3.1 step 12, B1 to B3 */

	for (i = 0; i < 5; i++)
		if (brcms_ac_read_shm(ac, off[i]) != ac->host_flags[i])
			break;
	ac_info(ac, "J2-05-A5: host flags %04x %04x %04x %04x %04x: %s\n",
		ac->host_flags[0], ac->host_flags[1], ac->host_flags[2],
		ac->host_flags[3], ac->host_flags[4],
		i == 5 ? "read back" : "MISMATCH");
}

/*
 * Activation of the MAC (clean-room spec 04 §3.8). Nested like brcmsmac
 * (mac_suspend_depth): only the last enable touches the hardware.
 */
void brcms_ac_mac_enable(struct brcms_ac *ac)
{
	if (--ac->mac_suspend_depth > 0)
		return;
	if (ac->mac_suspend_depth < 0) {
		ac_warn(ac, "MAC enable without a suspend\n");
		ac->mac_suspend_depth = 0;
	}
	brcms_ac_mctrl(ac, AC_MCTL_EN_MAC, AC_MCTL_EN_MAC);
	bcma_write32(ac->core, AC_D11_MACINTSTATUS, AC_MI_MACSSPNDD);
}

/* Later suspension of the MAC (clean-room spec 04 §3.8); only the first one waits */
bool brcms_ac_mac_suspend(struct brcms_ac *ac)
{
	u32 mc, mi, t = 0;

	if (++ac->mac_suspend_depth > 1)
		return true;

	brcms_ac_mctrl(ac, AC_MCTL_WAKE, AC_MCTL_WAKE);
	mc = bcma_read32(ac->core, AC_D11_MACCONTROL);
	mi = bcma_read32(ac->core, AC_D11_MACINTSTATUS);
	if (mc == 0xffffffff || mi == 0xffffffff) {
		ac_err(ac, "dead chip (maccontrol %08x macintstatus %08x)\n",
		       mc, mi);
		return false;
	}
	brcms_ac_mctrl(ac, AC_MCTL_EN_MAC, 0);
	while (!(bcma_read32(ac->core, AC_D11_MACINTSTATUS) & AC_MI_MACSSPNDD) &&
	       t < AC_MAX_MAC_SUSPEND_US) {
		udelay(10);
		t += 10;
	}
	if (!(bcma_read32(ac->core, AC_D11_MACINTSTATUS) & AC_MI_MACSSPNDD)) {
		ac_err(ac, "MAC not suspended after %u us\n", t);
		brcms_ac_psm_dump(ac);
		return false;
	}
	return true;
}
