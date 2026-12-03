// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: attach of a d11 core rev 40/42 with an AC-PHY.
 *
 * The probe plays the attach (J1, J2b), loads the microcode and the tables
 * extracted on the board, and registers the radio with mac80211
 * (ac_mac80211.c): the core stays stopped until mac80211 starts it.
 *
 * The bounded tests of milestones J2 to J5 run at probe time only when
 * asked (ac_probe_up=1, or ac_tx_test=1 for the emission test): one
 * bring-up of the core with a PHY init on one channel, a bounded listening
 * in monitor mode (J4, frames decoded into the log), then the radio off and
 * the core stopped again before the registration.
 *
 * Specifications: clean-room specs 01 to 18. Log lines
 * tagged "Jn-NN-Ak" refer to assertion k of spec NN for milestone Jn.
 */

#include <linux/module.h>
#include <linux/delay.h>
#include <linux/pci.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static bool ac_mac80211 = true;
module_param(ac_mac80211, bool, 0444);
MODULE_PARM_DESC(ac_mac80211, "AC cores: register the radio with mac80211");

static bool ac_probe_up;
module_param(ac_probe_up, bool, 0444);
MODULE_PARM_DESC(ac_probe_up,
		 "AC cores: bounded bring-up tests at probe time (J2 to J4; J5 with ac_tx_test=1)");

static bool ac_mac_test;
module_param(ac_mac_test, bool, 0444);
MODULE_PARM_DESC(ac_mac_test,
		 "AC cores: enable then suspend the MAC once after the microcode start (clean-room spec 05 A3)");

static bool ac_j3 = true;
module_param(ac_j3, bool, 0444);
MODULE_PARM_DESC(ac_j3, "AC cores: PHY init and tune on one channel (J3)");

/* Channels allowed before J8 (etape-2 risks 2 and 3): 1 to 13, 36 to 48 */
static int ac_chan_2g = 1;
module_param(ac_chan_2g, int, 0444);
MODULE_PARM_DESC(ac_chan_2g, "AC cores: channel of the 2.4 GHz radio (1-13)");
static int ac_chan_5g = 36;
module_param(ac_chan_5g, int, 0444);
MODULE_PARM_DESC(ac_chan_5g, "AC cores: channel of the 5 GHz radio (36, 40, 44, 48)");

static bool ac_tune_test;
module_param(ac_tune_test, bool, 0444);
MODULE_PARM_DESC(ac_tune_test,
		 "AC cores: after the init, retune the same channel, ask a missing one, tune channel 4 or 40 (clean-room specs 08, 09)");

static int ac_radio_cycles;
module_param(ac_radio_cycles, int, 0444);
MODULE_PARM_DESC(ac_radio_cycles,
		 "AC cores: radio off then on cycles after the init (clean-room spec 07 A11)");

/* J4: listening time in monitor mode after the PHY init, 0 = none */
static uint ac_rx_ms = 2000;
module_param(ac_rx_ms, uint, 0444);
MODULE_PARM_DESC(ac_rx_ms,
		 "AC cores: listening time in monitor mode after the init, ms (J4; 0 = none)");

static bool ac_rx_scan = true;
module_param(ac_rx_scan, bool, 0444);
MODULE_PARM_DESC(ac_rx_scan,
		 "AC cores: listen on the other allowed channels too (1, 6, 11; 36 to 48)");

static uint ac_bus_2g;
module_param(ac_bus_2g, uint, 0444);
MODULE_PARM_DESC(ac_bus_2g,
		 "AC cores without a device tree node: mask of bcma bus numbers taken as 2.4 GHz radios (test only)");

static void ac_log_wrapper(struct brcms_ac *ac, const char *tag)
{
	u32 ioctl = bcma_aread32(ac->core, BCMA_IOCTL);
	u32 rctl = bcma_aread32(ac->core, BCMA_RESET_CTL);

	ac_info(ac, "%s: ioctl %04x (clk %u fgc %u pclke %u prst %u bw %u dac %u gmode %u), reset_ctl %x reset_st %x, running %s\n",
		tag, ioctl, !!(ioctl & AC_IOCTL_CLK), !!(ioctl & AC_IOCTL_FGC),
		!!(ioctl & AC_IOCTL_PCLKE), !!(ioctl & AC_IOCTL_PRST),
		(ioctl & AC_IOCTL_BW_MASK) >> AC_IOCTL_BW_SHIFT,
		(ioctl & AC_IOCTL_DAC_MASK) >> 8, !!(ioctl & AC_IOCTL_GMODE),
		rctl, bcma_aread32(ac->core, BCMA_RESET_ST),
		((ioctl & (AC_IOCTL_CLK | AC_IOCTL_FGC)) == AC_IOCTL_CLK &&
		 !(rctl & BCMA_RESET_CTL_RESET)) ? "yes" : "no");
}

#define AC_PCI_ID_4360_2G	0x43a1
#define AC_PCI_ID_4360_5G	0x43a2

/*
 * Band without a device tree node (no calibration): from the PCI device ID
 * (the devid values of clean-room spec 10, A3), else from the IOST when it names a
 * single band.
 */
static int ac_band_fallback(struct brcms_ac *ac)
{
	struct pci_dev *pdev = ac->bus->hosttype == BCMA_HOSTTYPE_PCI ?
		ac->bus->host_pci : NULL;
	u32 iost = bcma_aread32(ac->core, BCMA_IOST);
	u32 phys = iost & (AC_IOST_2G_PHY | AC_IOST_5G_PHY | AC_IOST_DB_PHY);

	if (ac->bus->num < 32 && (ac_bus_2g & BIT(ac->bus->num))) {
		ac->band_2g = true;
		ac_info(ac, "band 2.4 GHz from the ac_bus_2g parameter (bus %u, no device tree node)\n",
			ac->bus->num);
		return 0;
	}
	if (pdev && pdev->device == AC_PCI_ID_4360_2G)
		ac->band_2g = true;
	else if (pdev && pdev->device == AC_PCI_ID_4360_5G)
		ac->band_2g = false;
	else if (phys == AC_IOST_2G_PHY)
		ac->band_2g = true;
	else if (phys && !(phys & AC_IOST_2G_PHY))
		ac->band_2g = false;
	else {
		ac_err(ac, "band unknown (PCI ID %04x, iost %04x): the device tree must name it (apple,band)\n",
		       pdev ? pdev->device : 0, iost);
		return -ENODEV;
	}
	ac_info(ac, "band %s from the PCI ID %04x / iost %04x\n",
		ac->band_2g ? "2.4 GHz" : "5 GHz", pdev ? pdev->device : 0,
		iost);
	return 0;
}

/*
 * clean-room spec 05 A1: a 16-bit SHM word at an offset multiple of 4 (low half, 0x164)
 * and the next one (high half, 0x166) read back without disturbing each
 * other. Done before the microcode is loaded; both words are put back.
 */
static void ac_shm_check(struct brcms_ac *ac)
{
	static const u16 off = 0x8;	/* clear of the word 0 of the validation */
	u16 lo, hi, rlo, rhi;

	lo = brcms_ac_read_shm(ac, off);
	hi = brcms_ac_read_shm(ac, off + 2);
	brcms_ac_write_shm(ac, off, 0x1234);
	brcms_ac_write_shm(ac, off + 2, 0xabcd);
	rlo = brcms_ac_read_shm(ac, off);
	rhi = brcms_ac_read_shm(ac, off + 2);
	brcms_ac_write_shm(ac, off, lo);
	brcms_ac_write_shm(ac, off + 2, hi);
	ac_info(ac, "J2-05-A1: SHM 0x%03x/0x%03x wrote 1234/abcd, read %04x/%04x: %s\n",
		off, off + 2, rlo, rhi,
		(rlo == 0x1234 && rhi == 0xabcd) ? "ok" : "MISMATCH");
}

/* Attach (clean-room spec 01 §3.10, clean-room spec 02 §2.7): J1 */
static int ac_attach(struct brcms_ac *ac)
{
	u32 iost, mc;
	int ret;

	ac_log_wrapper(ac, "state left by the boot loader");

	/* first reset: no band flag, no PHY step */
	brcms_ac_corereset(ac, 0);
	ac_log_wrapper(ac, "J1-01-A1/A2: after the first reset");
	ac_info(ac, "J1-01-A5: HT clock available after %u us\n",
		ac->ht_wait_us);
	ac_info(ac, "J1-01-A3: maccontrol %08x\n",
		bcma_read32(ac->core, AC_D11_MACCONTROL));

	if (!brcms_ac_validate_chip_access(ac)) {
		ac_err(ac, "MAC access validation failed\n");
		return -ENODEV;
	}

	ac_shm_check(ac);

	/* bit 31 is to be ignored on core rev >= 40 */
	ac->machwcap = bcma_read32(ac->core, AC_D11_MACHWCAP) & ~BIT(31);
	ac_info(ac, "J1-01-A6: machwcap %08x\n", ac->machwcap);

	iost = bcma_aread32(ac->core, BCMA_IOST);
	ac_info(ac, "J1-01-A10: iost %04x (2g %u 5g %u dual %u), radio of the %s band\n",
		iost, !!(iost & AC_IOST_2G_PHY), !!(iost & AC_IOST_5G_PHY),
		!!(iost & AC_IOST_DB_PHY), ac->band_2g ? "2.4 GHz" : "5 GHz");
	if (ac->band_2g) {
		/*
		 * Clean-room spec 01 §4 only fails the attach in 5 GHz; its A10 (deduced)
		 * expects bit 0 on the 2.4 GHz radio, but both A1470 chips read
		 * iost 100c (dual band, bit 0 clear). Logged, not refused.
		 */
		if (!(iost & AC_IOST_2G_PHY))
			ac_info(ac, "J1-01-A10: iost bit 0 clear on the 2.4 GHz radio (dual band %u), attach goes on\n",
				!!(iost & AC_IOST_DB_PHY));
		ac->core_flags = AC_IOCTL_GMODE;
	} else {
		if (!(iost & (AC_IOST_5G_PHY | AC_IOST_DB_PHY))) {
			ac_err(ac, "no 5 GHz PHY: wrong band for this radio\n");
			return -ENODEV;
		}
		ac->core_flags = 0;
	}

	/* second reset with the band flags, PHY not registered yet */
	brcms_ac_corereset(ac, ac->core_flags);
	ac_log_wrapper(ac, "after the second reset");

	ret = brcms_ac_phy_identify(ac);
	if (ret)
		return ret;
	ac->phy_known = true;

	ac_info(ac, "J1: PHY AC rev %u, radio 2069 rev %u, %u chains\n",
		ac->phy_rev, ac->radio_revword & 0xf, ac->nchains);

	mc = bcma_read32(ac->core, AC_D11_MACCONTROL);
	if (mc & AC_MCTL_LOCK_RADIO)
		brcms_ac_mctrl(ac, AC_MCTL_LOCK_RADIO, 0);
	return 0;
}

static u16 ac_chanspec(bool band5g, int chan)
{
	return (band5g ? AC_CS_BAND_5G : 0) | AC_CS_BW_20 | (chan & 0xff);
}

/* Channel of the PHY init, within the allowed channels; 0 if refused */
static u16 ac_init_chanspec(struct brcms_ac *ac)
{
	int c = ac->band_2g ? ac_chan_2g : ac_chan_5g;

	if (ac->band_2g ? (c < 1 || c > 13) :
	    (c != 36 && c != 40 && c != 44 && c != 48)) {
		ac_err(ac, "J3: channel %d refused (allowed: 1-13, 36/40/44/48)\n",
		       c);
		return 0;
	}
	return ac_chanspec(!ac->band_2g, c);
}

/* Tests of milestone J3 after the PHY init, driven by module parameters */
static void ac_j3_tests(struct brcms_ac *ac)
{
	u16 cs = ac->chanspec, x0, x1;
	int i;

	if (ac_tune_test) {
		/* clean-room spec 09 A19: same channel, band and width unchanged */
		brcms_ac_phy_chanspec(ac, cs, false);

		/* clean-room spec 08 A2, 09 A18: a channel missing from the table */
		x0 = brcms_ac_phy_read(ac, 0x371);
		x1 = brcms_ac_phy_read(ac, 0x376);
		brcms_ac_set_chanspec(ac, ac_chanspec(!ac->band_2g,
						      ac->band_2g ? 15 : 35));
		ac_info(ac, "J3-09-A18: 0x371 %04x -> %04x, 0x376 %04x -> %04x\n",
			x0, brcms_ac_phy_read(ac, 0x371), x1,
			brcms_ac_phy_read(ac, 0x376));

		/* clean-room spec 08 A9 (channel 4), then back */
		brcms_ac_set_chanspec(ac, ac_chanspec(!ac->band_2g,
						      ac->band_2g ? 4 : 40));
		brcms_ac_phy_log_init(ac);
		brcms_ac_set_chanspec(ac, cs);
	}

	for (i = 0; i < ac_radio_cycles && i < 20; i++) {
		brcms_ac_radio_off(ac);
		brcms_ac_radio_on(ac);
		brcms_ac_radio_log(ac, "J3-07-A11: after a radio off/on cycle");
	}
}

/* One bring-up of the core up to the microcode version (J2) and J3 */
static void ac_up_once(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = &ac->bus->drv_cc;
	u16 major, minor, date, time;
	u32 p1, p2;

	brcms_ac_bp_first_up(ac);

	/*
	 * Full reset of clean-room spec 01 §3.4, PHY known. The HT clock stays forced over
	 * the whole bring-up (rule of brcms_b_corereset, clean-room spec 01 §3.4 step 7).
	 */
	ac->forcefastclk = true;
	brcms_ac_corereset(ac, ac->core_flags);
	ac_log_wrapper(ac, "J1-01-A7/A8/A9/A11: after the reset with the AC-PHY known");
	ac_info(ac, "J1-01-A12: phyversion after the reset, no PLL request: %04x\n",
		bcma_read16(ac->core, AC_D11_PHYVERSION));

	brcms_ac_bp_chipctl_clear(ac);
	if (cc->core)
		ac_info(ac, "J1-03-A11: chipctl %08x after the up\n",
			bcma_cc_read32(cc, BCMA_CC_CHIPCTL));

	if (brcms_ac_coreinit(ac))
		return;
	ac->phy_init_por = true;	/* first init after the hardware up */
	ac->chanspec_req = (ac_j3 && ac->tbl[AC_TBL_INIT]) ?
			   ac_init_chanspec(ac) : 0;
	brcms_ac_bsinit(ac);

	/* version, MAC still suspended (clean-room spec 05 §3.3) */
	major = brcms_ac_read_shm(ac, AC_M_BOM_REV_MAJOR);
	minor = brcms_ac_read_shm(ac, AC_M_BOM_REV_MINOR);
	ac_info(ac, "J2-05-A2: microcode %u.%u%s\n", major, minor,
		(major == 840 && minor == 1) ? "" : " (expected 840.1)");
	ac_info(ac, "J2-04-A8: macintstatus bit 0 = %u after the inits\n",
		bcma_read32(ac->core, AC_D11_MACINTSTATUS) & AC_MI_MACSSPNDD);

	date = brcms_ac_read_shm(ac, AC_M_UCODE_DATE);
	time = brcms_ac_read_shm(ac, AC_M_UCODE_TIME);
	ac_info(ac, "J2-05-A4: words 0x4 %04x 0x6 %04x: 20%02u-%02u-%02u %02u:%02u:%02u (b43 decoding)\n",
		date, time, (date >> 12) & 0xf, (date >> 8) & 0xf, date & 0xff,
		(time >> 11) & 0x1f, (time >> 5) & 0x3f, (time & 0x1f) * 2);
	ac_info(ac, "J2-05-A3: dbgst %u (suspended = %u)\n",
		brcms_ac_read_shm(ac, AC_M_UCODE_DBGST), AC_DBGST_SUSPENDED);
	ac_info(ac, "J2-05-A6: M_MACHW_VER %u, cap %04x%04x (machwcap %08x)\n",
		brcms_ac_read_shm(ac, AC_M_MACHW_VER),
		brcms_ac_read_shm(ac, AC_M_MACHW_CAP_H),
		brcms_ac_read_shm(ac, AC_M_MACHW_CAP_L), ac->machwcap);
	p1 = bcma_read32(ac->core, AC_D11_PSMDEBUG);
	udelay(50);
	p2 = bcma_read32(ac->core, AC_D11_PSMDEBUG);
	ac_info(ac, "J2-05-A8: psmdebug %08x then %08x, psm_brc %04x\n", p1, p2,
		bcma_read16(ac->core, AC_D11_PSM_BRC));

	if (ac->chanspec_req && ac->chanspec) {
		brcms_ac_phy_log_init(ac);
		brcms_ac_phy_check_tables(ac);
		brcms_ac_rxgain_log(ac, "after the init");
		ac_j3_tests(ac);
		ac_info(ac, "J3: %s, VCO calibration %s on channel %u\n",
			ac->band_2g ? "2.4 GHz" : "5 GHz",
			ac->vco_done ? "done" : "NOT DONE",
			AC_CS_CHAN(ac->chanspec));
		if (ac->rxd && ac->rx_tables && ac->vco_done && ac_rx_ms) {
			/* channels allowed before J8, the init one first */
			static const u8 l2[] = { 1, 6, 11 }, l5[] = { 36, 40, 44, 48 };
			const u8 *l = ac->band_2g ? l2 : l5;
			int n = ac->band_2g ? ARRAY_SIZE(l2) : ARRAY_SIZE(l5);
			u8 ch[4];
			int i, k = 0, r;

			ch[k++] = AC_CS_CHAN(ac->chanspec);
			for (i = 0; i < n && ac_rx_scan; i++)
				if (l[i] != ch[0])
					ch[k++] = l[i];
			r = brcms_ac_rx_listen(ac, ch, k, ac_rx_ms);
			ac_info(ac, "J4: %s: %d beacons on %d channel(s)%s\n",
				ac->band_2g ? "2.4 GHz" : "5 GHz", r, k,
				r > 0 ? "" : r < 0 ? ", LISTENING FAILED" :
				", NO BEACON");
		}
		brcms_ac_radio_off(ac);
		brcms_ac_radio_log(ac, "J3-07-A9: after the radio off");
	}

	if (ac_mac_test) {
		brcms_ac_mac_enable(ac);
		udelay(100);
		ac_info(ac, "J2-05-A3: MAC enabled, dbgst %u\n",
			brcms_ac_read_shm(ac, AC_M_UCODE_DBGST));
		ac_info(ac, "MAC suspend: %s, dbgst %u\n",
			brcms_ac_mac_suspend(ac) ? "ok" : "FAILED",
			brcms_ac_read_shm(ac, AC_M_UCODE_DBGST));
	}
}

static void ac_release(struct brcms_ac *ac)
{
	brcms_ac_rx_free(ac);
	brcms_ac_tx_free(ac);
	brcms_ac_wtables_release(ac);
	brcms_ac_rxtables_release(ac);
	brcms_ac_tables_release(ac);
	brcms_ac_ucode_release(ac);
	brcms_ac_clm_release(ac);
	brcms_ac_pt_release(ac);
	brcms_ac_radar_release(ac);
	brcms_ac_iqcal_release(ac);
	brcms_ac_bf_release(ac);
}

int brcms_ac_probe(struct bcma_device *core)
{
	struct brcms_ac *ac;
	bool test;
	int ret;

	dev_info(&core->dev, "AC core: d11 rev %u, chip %04x rev %u\n",
		 core->id.rev, core->bus->chipinfo.id, core->bus->chipinfo.rev);

	if (core->id.rev != 40 && core->id.rev != 42)
		return -ENODEV;
	/* J9 safety: a chip that does not read back is never attached */
	ret = brcms_ac_bp_check(core);
	if (ret)
		return ret;

	ret = brcms_ac_hw_alloc(core, &ac);
	if (ret)
		return ret;
	ac->phy_wreg_limit = AC_PHY_WREG_LIMIT;
	ac->bw = AC_BW_20;	/* width before any channel: unknown (clean-room spec 01 §7) */
	bcma_set_drvdata(core, ac);

	/* J2b: calibration, band of the radio (clean-room spec 10) */
	ret = brcms_ac_nvram_read(ac);
	if (ret == -ENOENT)
		ret = ac_band_fallback(ac);
	else if (!ret)
		brcms_ac_nvram_log(ac);
	if (ret)
		goto fail;

	/* clean-room spec 03: backplane attach */
	brcms_ac_bp_log(ac, "before attach");
	brcms_ac_bp_attach(ac);
	brcms_ac_bp_log(ac, "after attach");

	/* J1 */
	ret = ac_attach(ac);
	brcms_ac_coredisable(ac);
	ac_log_wrapper(ac, "end of attach, core stopped");
	if (ret)
		goto fail;

	/* J2: microcode; J3, J4: tables; rings kept for mac80211 */
	test = ac_probe_up || brcms_ac_tx_wanted();
	if (brcms_ac_ucode_request(ac))
		goto no_radio;
	if (brcms_ac_tables_request(ac) || brcms_ac_rxtables_request(ac))
		goto no_radio;
	brcms_ac_wtables_request(ac);	/* J7, optional (clean-room spec 25 §3.5) */
	brcms_ac_temp_tables(ac);	/* J8, optional (clean-room spec 28 §4) */
	brcms_ac_tssi_tables(ac);	/* J8 pass 2, optional (clean-room spec 28 §4) */
	brcms_ac_clm_load(ac);		/* J8 pass 3, optional (clean-room spec 31) */
	brcms_ac_radar_load(ac);	/* J9 pass 1, ac_radar=1 only (clean-room spec 36) */
	brcms_ac_iqcal_load(ac);	/* J8 pass 6, ac_iqcal only (clean-room spec 27) */
	brcms_ac_bf_load(ac);		/* J9 pass 4, clean-room spec 37 (after the table) */
	if (brcms_ac_rx_alloc(ac) || brcms_ac_tx_alloc(ac)) {
		ac_err(ac, "no memory for the DMA rings\n");
		goto no_radio;
	}

	if (test) {
		ac_up_once(ac);
		brcms_ac_bp_chipctl_clear(ac);
		brcms_ac_coredisable(ac);
		ac_log_wrapper(ac, "J1-01-A11: after the stop");
	}

	if (ac_mac80211) {
		ret = brcms_ac_hw_register(ac);
		if (ret)
			goto fail;
	}
	return 0;

no_radio:
	/* attach only: the bus and the core stay as J1 left them */
	ac_err(ac, "microcode, tables or rings missing: radio not registered (run a1470-fwcutter)\n");
	ac_release(ac);
	return 0;

fail:
	ac_release(ac);
	bcma_set_drvdata(core, NULL);
	brcms_ac_hw_free(ac);
	return ret;
}

void brcms_ac_remove(struct bcma_device *core)
{
	struct brcms_ac *ac = bcma_get_drvdata(core);

	if (!ac)
		return;
	brcms_ac_hw_unregister(ac);	/* stops the radio if started */
	if (ac->clk)
		brcms_ac_coredisable(ac);
	ac_release(ac);
	bcma_set_drvdata(core, NULL);
	brcms_ac_hw_free(ac);
}
