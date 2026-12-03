// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: backplane particulars of the BCM4360 (clean-room spec 03) and
 * d11 core rev 42 reset and clocks (clean-room spec 01).
 *
 * Specifications: clean-room specs 01 and 03
 * of the a1470 project.
 */

#include <linux/delay.h>
#include <linux/math64.h>
#include <linux/pci.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_warn(ac, fmt, ...) dev_warn(&(ac)->core->dev, fmt, ##__VA_ARGS__)

/*
 * "Wait for a condition, at most a duration": read again every 10 µs until
 * the condition holds or the time is out; on time-out the sequence goes on
 * as if it held (clean-room spec 01 §3). Evaluates to the time waited, in µs.
 */
#define AC_WAIT(cond, max_us)						\
({									\
	u32 __t = 0;							\
	while (!(cond) && __t < (max_us)) {				\
		udelay(10);						\
		__t += 10;						\
	}								\
	__t;								\
})

/* ---------------------------------------------------------------------- */
/* Backplane: ChipCommon, PMU, PCIe Gen 2 (clean-room spec 03)                        */
/* ---------------------------------------------------------------------- */

#define AC_CHIPCTL_CLEAR_MASK	0x01000008	/* bits 3 and 24 (clean-room spec 03 §3.5) */
#define AC_CHIPSTAT_XTAL_40MHZ	0x00000001	/* bit 0 */
#define AC_CHIPSTAT_BIT5	0x00000020	/* bit 5, meaning unknown (§2.1) */
#define AC_CHIPSTAT_BIT8	0x00000100	/* bit 8 (clean-room spec 05 A9) */
#define AC_CORECTL_BIT2		0x00000004	/* clean-room spec 03 §3.6.1 */
#define AC_PMU_MAXRES_4360	0x000001ff	/* resources 0 to 8 (§3.2 step 6) */
#define AC_PMU_PLL_REG6_VAL	0x09048562	/* §3.3 */
#define AC_PMU_VCO_PLL2		0x00000c31	/* §3.4: div 1, frac mode, N 24 */
#define AC_PMU_VCO_PLL3		0x0000100e	/* §3.4: fraction */
#define AC_PMU_UPDN_RES		6		/* §4.1: resource of the entry */
#define AC_PMU_UPDN_TIME	0x00200001	/* §4.1: up 0x20 (25:16), down 1 */
#define AC_PCIE2_SROM_WORD0	0x800		/* §2.3 */
#define AC_PCIE2_SROM_PI_MASK	0xf000
#define AC_PCIE2_SROM_PI_SHIFT	12
#define AC_WRAP_REG_160		0x160		/* §2.4, name unknown */
#define AC_WRAP_REG_164		0x164

static bool ac_chip_4360_family(u16 id)
{
	/* 4360, 43460, 43526, 4352 (clean-room spec 03 §3.5) */
	return id == 0x4360 || id == 0xa9c4 || id == 0xaa06 || id == 0x4352;
}

static struct bcma_drv_cc *ac_cc(struct brcms_ac *ac)
{
	return &ac->bus->drv_cc;
}

static bool ac_have_pmu(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = ac_cc(ac);

	return cc->core && cc->pmu.core &&
	       (cc->capabilities & BCMA_CC_CAP_PMU);
}

static struct bcma_device *ac_pcie2_core(struct brcms_ac *ac)
{
	return bcma_find_core(ac->bus, BCMA_CORE_PCIE2);
}

/*
 * Safety of the probe (project decision of 23/11/2026): a chip left
 * in reset (PCI reset of 23/11, incident of 22/11 at 21:19) reads the same
 * wrong word everywhere ("before attach": chipstat 04000001, pmu ctl 0, cap
 * 04000001) and the attach that follows blocks the board. Reads only, in an
 * order where each one is made only if the previous ones were sane: chip
 * identity, capabilities (live and as bcma read them at the scan), status,
 * then the PMU control word. Any doubt: refused, no further access to the
 * chip (the caller returns at once).
 */
int brcms_ac_bp_check(struct bcma_device *core)
{
	struct bcma_bus *bus = core->bus;
	struct bcma_drv_cc *cc = &bus->drv_cc;
	u32 id, cap, st = 0, pctl = 0;
	const char *why = NULL;

	if (!cc->core) {
		why = "no ChipCommon core";
		id = cap = 0;
		goto out;
	}
	id = bcma_cc_read32(cc, BCMA_CC_ID);
	if (id == 0xffffffff || (id & BCMA_CC_ID_ID) != bus->chipinfo.id ||
	    !ac_chip_4360_family(id & BCMA_CC_ID_ID)) {
		why = "chip identity does not read back";
		cap = 0;
		goto out;
	}
	cap = bcma_cc_read32(cc, BCMA_CC_CAP);
	if (cap == 0xffffffff || cap != cc->capabilities ||
	    !(cap & BCMA_CC_CAP_PMU) || !cc->pmu.core) {
		why = "capabilities do not read back (or no PMU)";
		goto out;
	}
	st = bcma_cc_read32(cc, BCMA_CC_CHIPSTAT);
	if (st == 0xffffffff || st == cap || st == id) {
		why = "chip status reads like another register";
		goto out;
	}
	pctl = bcma_pmu_read32(cc, BCMA_CC_PMU_CTL);
	if (!pctl || pctl == 0xffffffff || pctl == cap || pctl == id)
		why = "PMU control word does not read back";
out:
	if (why) {
		dev_err(&core->dev, "J9-SAFETY: chip REFUSED before attach: %s (id %08x, expected chip %04x; cap %08x, at the scan %08x; chipstat %08x; pmu ctl %08x): no further access to this chip; a power cycle of the board is needed\n",
			why, id, bus->chipinfo.id, cap, cc->capabilities, st,
			pctl);
		return -ENODEV;
	}
	dev_info(&core->dev, "J9-SAFETY: chip %04x reads back before attach (cap %08x, chipstat %08x, pmu ctl %08x)\n",
		 id & BCMA_CC_ID_ID, cap, st, pctl);
	return 0;
}

void brcms_ac_bp_log(struct brcms_ac *ac, const char *when)
{
	struct bcma_drv_cc *cc = ac_cc(ac);
	struct bcma_device *pcie2 = ac_pcie2_core(ac);
	u32 chipstat, sromctl = 0;

	if (!cc->core)
		return;

	chipstat = bcma_cc_read32(cc, BCMA_CC_CHIPSTAT);
	if (cc->core->id.rev > 30)
		sromctl = bcma_cc_read32(cc, BCMA_CC_SROM_CONTROL);

	ac_info(ac, "bp %s: chip %04x rev %u pkg %u, cc rev %u, pmu rev %u, pcie2 rev %d\n",
		when, ac->bus->chipinfo.id, ac->bus->chipinfo.rev,
		ac->bus->chipinfo.pkg, cc->core->id.rev, cc->pmu.rev,
		pcie2 ? pcie2->id.rev : -1);
	ac_info(ac, "bp %s: chipstat %08x (xtal40 %u, bit5 %u, bit8 %u), chipctl %08x, corectl %08x\n",
		when, chipstat, !!(chipstat & AC_CHIPSTAT_XTAL_40MHZ),
		!!(chipstat & AC_CHIPSTAT_BIT5), !!(chipstat & AC_CHIPSTAT_BIT8),
		bcma_cc_read32(cc, BCMA_CC_CHIPCTL),
		bcma_cc_read32(cc, BCMA_CC_CORECTL));
	ac_info(ac, "bp %s: cap %08x (sprom %u), srom ctl %08x (present %u), clkctlst %08x (ht %u)\n",
		when, cc->capabilities, !!(cc->capabilities & BCMA_CC_CAP_SPROM),
		sromctl, !!(sromctl & BCMA_CC_SROM_CONTROL_PRESENT),
		bcma_cc_read32(cc, BCMA_CLKCTLST),
		!!(bcma_cc_read32(cc, BCMA_CLKCTLST) & BCMA_CLKCTLST_HAVEHT));

	if (!ac_have_pmu(ac))
		return;

	ac_info(ac, "bp %s: pmu ctl %08x cap %08x min %08x max %08x res %08x, pll2 %08x pll3 %08x pll6 %08x pll14 %08x\n",
		when, bcma_pmu_read32(cc, BCMA_CC_PMU_CTL),
		bcma_pmu_read32(cc, BCMA_CC_PMU_CAP),
		bcma_pmu_read32(cc, BCMA_CC_PMU_MINRES_MSK),
		bcma_pmu_read32(cc, BCMA_CC_PMU_MAXRES_MSK),
		bcma_pmu_read32(cc, BCMA_CC_PMU_RES_STAT),
		bcma_chipco_pll_read(cc, 2), bcma_chipco_pll_read(cc, 3),
		bcma_chipco_pll_read(cc, 6), bcma_chipco_pll_read(cc, 14));
}

/* PMU resources and the two PLL registers written with them (§3.2, §3.3) */
static void ac_bp_pmu_resources(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = ac_cc(ac);
	struct bcma_chipinfo *ci = &ac->bus->chipinfo;
	u32 chipstat, nres, max, before, after;
	bool bit5;

	if (!ac_have_pmu(ac))
		return;

	chipstat = bcma_cc_read32(cc, BCMA_CC_CHIPSTAT);
	bit5 = chipstat & AC_CHIPSTAT_BIT5;

	/* 1. number of resources */
	nres = (bcma_pmu_read32(cc, BCMA_CC_PMU_CAP) & 0x1f00) >> 8;

	/*
	 * 2. the single entry of the 4360 up/down time table (§4.1), written
	 * as is whatever the PMU revision. The word read before the write is
	 * logged for assertion 10 bis (reset value unknown).
	 * 3. no dependency table; 4. no NVRAM override on the board.
	 */
	bcma_pmu_write32(cc, BCMA_CC_PMU_RES_TABSEL, AC_PMU_UPDN_RES);
	before = bcma_pmu_read32(cc, BCMA_CC_PMU_RES_UPDNTM);
	bcma_pmu_write32(cc, BCMA_CC_PMU_RES_TABSEL, AC_PMU_UPDN_RES);
	bcma_pmu_write32(cc, BCMA_CC_PMU_RES_UPDNTM, AC_PMU_UPDN_TIME);
	bcma_pmu_write32(cc, BCMA_CC_PMU_RES_TABSEL, AC_PMU_UPDN_RES);
	after = bcma_pmu_read32(cc, BCMA_CC_PMU_RES_UPDNTM);
	ac_info(ac, "J1-03-A10bis: pmu %u resources; res %u up/down time %08x -> %08x (expect %08x, up field %03x expect 020, low bits %x expect 1): %s\n",
		nres, AC_PMU_UPDN_RES, before, after, AC_PMU_UPDN_TIME,
		(after >> 16) & 0x3ff, after & 0x3ff,
		after == AC_PMU_UPDN_TIME ? "ok" :
		(((after >> 16) & 0x3ff) == 0x20 && (after & 0x3ff) == 1) ?
		"ok on the fields" : "DIFFERS");

	/* 5. §3.3: 4360 exactly, chip rev < 4, chipstat bit 5 clear */
	if (ci->id == 0x4360 && ci->rev < 4 && !bit5) {
		bcma_chipco_pll_write(cc, 6, AC_PMU_PLL_REG6_VAL);
		bcma_chipco_pll_write(cc, 14, AC_PMU_PLL_REG6_VAL);
		bcma_pmu_set32(cc, BCMA_CC_PMU_CTL, BCMA_CC_PMU_CTL_PLL_UPD);
	}

	/* 6. max resource mask; 7. min mask never written for the 4360 */
	if (ci->rev > 2 && !bit5) {
		max = bcma_pmu_read32(cc, BCMA_CC_PMU_MAXRES_MSK);
		bcma_pmu_write32(cc, BCMA_CC_PMU_MAXRES_MSK,
				 max | AC_PMU_MAXRES_4360);
		bcma_pmu_write32(cc, BCMA_CC_PMU_MAXRES_MSK, AC_PMU_MAXRES_4360);
	}

	/* 8. */
	usleep_range(2000, 2500);
}

/* Baseband PLL VCO at attach, chip rev > 2 (clean-room spec 03 §3.4) */
static void ac_bp_vco(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = ac_cc(ac);
	struct bcma_chipinfo *ci = &ac->bus->chipinfo;

	if (!ac_have_pmu(ac) || ci->id != 0x4360 || ci->rev <= 2)
		return;

	if (bcma_cc_read32(cc, BCMA_CLKCTLST) & BCMA_CLKCTLST_HAVEHT) {
		ac_info(ac, "pmu: HT clock available, baseband PLL left as is\n");
		return;
	}

	bcma_chipco_pll_write(cc, 2, AC_PMU_VCO_PLL2);
	bcma_chipco_pll_write(cc, 3, AC_PMU_VCO_PLL3);
	bcma_pmu_set32(cc, BCMA_CC_PMU_CTL, BCMA_CC_PMU_CTL_PLL_UPD);
	ac_info(ac, "pmu: baseband PLL programmed (pll2 %08x pll3 %08x)\n",
		bcma_chipco_pll_read(cc, 2), bcma_chipco_pll_read(cc, 3));
}

/* VCO frequency of the baseband PLL in units of 100 Hz (clean-room spec 03 §3.4) */
u32 brcms_ac_bp_vco_100hz(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = ac_cc(ac);
	u32 pll2, pll3, xtal, n, mode;
	u64 vco;

	if (!ac_have_pmu(ac))
		return 0;

	xtal = (bcma_cc_read32(cc, BCMA_CC_CHIPSTAT) & AC_CHIPSTAT_XTAL_40MHZ) ?
		400000 : 200000;
	pll2 = bcma_chipco_pll_read(cc, 2);
	pll3 = bcma_chipco_pll_read(cc, 3) & 0x00ffffff;
	n = pll2 >> 7;
	mode = (pll2 >> 4) & 0x7;

	vco = (u64)xtal * n;
	if (mode)
		vco += div_u64((u64)xtal * pll3, 1 << 24);
	return (u32)vco;
}

/* Revision-dependent writes before the d11 reset (clean-room spec 03 §3.6, 1 to 3) */
static void ac_bp_rev_fixups(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = ac_cc(ac);
	struct bcma_device *pcie2 = ac_pcie2_core(ac);
	struct pci_dev *pdev = ac->bus->hosttype == BCMA_HOSTTYPE_PCI ?
		ac->bus->host_pci : NULL;
	u16 devctl2 = 0;

	if (cc->core && cc->core->id.rev > 20)
		bcma_cc_set32(cc, BCMA_CC_CORECTL, AC_CORECTL_BIT2);

	if (!pcie2 || !pdev)
		return;

	if (pcie2->id.rev == 1) {
		pcie_capability_read_word(pdev, PCI_EXP_DEVCTL2, &devctl2);
		bcma_awrite32(ac->core, AC_WRAP_REG_160,
			      (devctl2 & PCI_EXP_DEVCTL2_LTR_EN) ?
			      0x02838280 : 0x02848180);
		bcma_awrite32(ac->core, AC_WRAP_REG_164, 3);
		ac_info(ac, "pcie2 rev 1: wrapper 0x160 %08x 0x164 %08x\n",
			bcma_aread32(ac->core, AC_WRAP_REG_160),
			bcma_aread32(ac->core, AC_WRAP_REG_164));
	}

	if (pcie2->id.rev < 5)
		pcie_capability_clear_word(pdev, PCI_EXP_DEVCTL2,
					   PCI_EXP_DEVCTL2_OBFF_WAKE_EN); /* bits 14:13 */
}

/* Attach to the backplane (clean-room spec 03 §3): PLL first, then resources */
void brcms_ac_bp_attach(struct brcms_ac *ac)
{
	struct bcma_chipinfo *ci = &ac->bus->chipinfo;

	if (ac_chip_4360_family(ci->id) && ci->rev < 3)
		ac_warn(ac, "chip rev %u < 3: PCIe Gen 2 workaround (clean-room spec 03 §3.1) not implemented\n",
			ci->rev);

	ac_bp_rev_fixups(ac);
	ac_bp_vco(ac);
	ac_bp_pmu_resources(ac);
}

/* First hardware bring-up (clean-room spec 03 §3, second moment, and §3.6.4) */
void brcms_ac_bp_first_up(struct brcms_ac *ac)
{
	struct bcma_device *pcie2 = ac_pcie2_core(ac);
	u16 w, pi;

	if (ac->bp_up_done)
		return;
	ac->bp_up_done = true;

	if (ac->bus->hosttype == BCMA_HOSTTYPE_PCI && ac->core->id.rev >= 40)
		ac_bp_pmu_resources(ac);

	if (!pcie2)
		return;

	w = bcma_read16(pcie2, AC_PCIE2_SROM_WORD0);
	pi = (w & AC_PCIE2_SROM_PI_MASK) >> AC_PCIE2_SROM_PI_SHIFT;
	if (pi != pcie2->core_index) {
		w = (w & ~AC_PCIE2_SROM_PI_MASK) |
		    (pcie2->core_index << AC_PCIE2_SROM_PI_SHIFT);
		bcma_write16(pcie2, AC_PCIE2_SROM_WORD0, w);
		ac_info(ac, "pcie2: SROM core index %u -> %u\n", pi,
			pcie2->core_index);
	}
}

/* ChipCommon chip control bits 3 and 24 cleared on every up and down (§3.5) */
void brcms_ac_bp_chipctl_clear(struct brcms_ac *ac)
{
	struct bcma_drv_cc *cc = ac_cc(ac);

	if (!cc->core || ac->bus->hosttype != BCMA_HOSTTYPE_PCI ||
	    !ac_chip_4360_family(ac->bus->chipinfo.id))
		return;

	bcma_cc_mask32(cc, BCMA_CC_CHIPCTL, ~AC_CHIPCTL_CLEAR_MASK);
}

/* ---------------------------------------------------------------------- */
/* d11 core reset and clocks (clean-room spec 01)                                     */
/* ---------------------------------------------------------------------- */

/* Modify the IOCTL under a mask, read it back (clean-room spec 01 §3.5, §3.6) */
u32 brcms_ac_ioctl(struct brcms_ac *ac, u32 mask, u32 val)
{
	u32 v = bcma_aread32(ac->core, BCMA_IOCTL);

	v = (v & ~mask) | (val & mask);
	bcma_awrite32(ac->core, BCMA_IOCTL, v);
	return bcma_aread32(ac->core, BCMA_IOCTL);
}

void brcms_ac_mctrl(struct brcms_ac *ac, u32 mask, u32 val)
{
	u32 v = bcma_read32(ac->core, AC_D11_MACCONTROL);

	bcma_write32(ac->core, AC_D11_MACCONTROL, (v & ~mask) | (val & mask));
}

/* Core running: IOCTL CLK set, FGC clear, RESET_CTL bit 0 clear (§3.1) */
static bool ac_core_running(struct brcms_ac *ac)
{
	u32 ioctl = bcma_aread32(ac->core, BCMA_IOCTL);

	if ((ioctl & (AC_IOCTL_CLK | AC_IOCTL_FGC)) != AC_IOCTL_CLK)
		return false;
	return !(bcma_aread32(ac->core, BCMA_RESET_CTL) & BCMA_RESET_CTL_RESET);
}

/*
 * Correction of 21/11/2026: true when the registers of the
 * d11 core, the PHY and the shared memory may be read. Only the wrapper
 * (agent) registers are looked at: a read of the core itself once it is in
 * reset left the backplane of the chip in an error state (867ab8db2c).
 */
bool brcms_ac_core_live(struct brcms_ac *ac)
{
	return ac->clk && ac_core_running(ac);
}

static u32 ac_wait_reset_st(struct brcms_ac *ac, u32 max_us)
{
	return AC_WAIT(bcma_aread32(ac->core, BCMA_RESET_ST) == 0, max_us);
}

/* Wrapper reset (clean-room spec 01 §3.1); flags = IOCTL bits kept after the reset */
static void ac_wrapper_reset(struct brcms_ac *ac, u32 flags)
{
	int i;

	ac_wait_reset_st(ac, 300);					/* 1 */
	bcma_awrite32(ac->core, BCMA_IOCTL,
		      flags | AC_IOCTL_FGC | AC_IOCTL_CLK);		/* 2 */
	bcma_aread32(ac->core, BCMA_IOCTL);
	ac_wait_reset_st(ac, 300);					/* 3 */
	bcma_awrite32(ac->core, BCMA_RESET_CTL, BCMA_RESET_CTL_RESET);	/* 4 */
	udelay(10);

	for (i = 0; i < 9; i++) {					/* 5 */
		ac_wait_reset_st(ac, 300);
		bcma_awrite32(ac->core, BCMA_RESET_CTL, 0);
		ac_wait_reset_st(ac, 300);
		if (!(bcma_aread32(ac->core, BCMA_RESET_CTL) &
		      BCMA_RESET_CTL_RESET))
			break;
	}
	if (i == 9)
		ac_warn(ac, "core still held in reset after 9 releases\n");

	bcma_awrite32(ac->core, BCMA_IOCTL, flags | AC_IOCTL_CLK);	/* 6 */
	bcma_aread32(ac->core, BCMA_IOCTL);
	udelay(1);
}

/* Wrapper disable (clean-room spec 01 §3.2) */
void brcms_ac_core_wrapper_disable(struct brcms_ac *ac)
{
	u32 t;

	if (bcma_aread32(ac->core, BCMA_RESET_CTL) & BCMA_RESET_CTL_RESET)
		return;							/* 1 */

	t = ac_wait_reset_st(ac, 300);					/* 2 */
	if (bcma_aread32(ac->core, BCMA_RESET_ST))
		t += ac_wait_reset_st(ac, 10000);
	bcma_awrite32(ac->core, BCMA_RESET_CTL, BCMA_RESET_CTL_RESET);	/* 3 */
	bcma_aread32(ac->core, BCMA_RESET_CTL);
	udelay(1);
	bcma_awrite32(ac->core, BCMA_IOCTL, 0);				/* 4 */
	bcma_aread32(ac->core, BCMA_IOCTL);
	udelay(10);
}

/* Force the HT clock of the core (clean-room spec 01 §3.3, PMU case) */
void brcms_ac_clk_fast(struct brcms_ac *ac)
{
	if (!ac->clk)
		return;

	bcma_set32(ac->core, AC_D11_CLK_CTL_ST, AC_CCS_FORCEHT);
	udelay(64);
	ac->ht_wait_us = 64 + AC_WAIT(bcma_read32(ac->core, AC_D11_CLK_CTL_ST) &
				      AC_CCS_HTAVAIL, 20000);
	if (!(bcma_read32(ac->core, AC_D11_CLK_CTL_ST) & AC_CCS_HTAVAIL))
		ac_warn(ac, "HT clock not available after %u us\n",
			ac->ht_wait_us);
	ac->forcefastclk = true;
}

/* Release the forced HT clock (clean-room spec 01 §3.3) */
void brcms_ac_clk_dynamic(struct brcms_ac *ac)
{
	if (ac->clk)
		bcma_mask32(ac->core, AC_D11_CLK_CTL_ST, ~AC_CCS_FORCEHT);
	ac->forcefastclk = false;
}

/* Stop the six TX DMA channels and RX channel 0 (clean-room spec 01 §3.4 step 1) */
static void ac_dma_stop(struct brcms_ac *ac)
{
	/* 64-bit DMA layout of d11.h: xmt at +0x00, rcv at +0x20, status0 +0x10 */
	u16 base;
	int i;

	for (i = 0; i < 6; i++) {
		base = AC_D11_DMA64_BASE + i * 0x40;
		bcma_write32(ac->core, base, 0x2);	/* D64_XC_SE: suspend */
		AC_WAIT(((bcma_read32(ac->core, base + 0x10) >> 28) & 0xf) == 0 ||
			((bcma_read32(ac->core, base + 0x10) >> 28) & 0xf) == 2 ||
			((bcma_read32(ac->core, base + 0x10) >> 28) & 0xf) == 3,
			10000);
		bcma_write32(ac->core, base, 0);
		AC_WAIT((bcma_read32(ac->core, base + 0x10) >> 28) == 0, 10000);
	}
	udelay(300);
	base = AC_D11_DMA64_BASE + 0x20;
	bcma_write32(ac->core, base, 0);
	AC_WAIT((bcma_read32(ac->core, base + 0x10) >> 28) == 0, 10000);
}

/* PHY clock on, AC form (clean-room spec 01 §3.5) */
static void ac_phy_clk_on(struct brcms_ac *ac)
{
	if (ac->core->id.rev >= 40)
		brcms_ac_ioctl(ac, AC_IOCTL_DAC_MASK, AC_IOCTL_DAC_1);
	brcms_ac_ioctl(ac, AC_IOCTL_FGC | AC_IOCTL_PCLKE | AC_IOCTL_PRST, 0);
	udelay(1);
	brcms_ac_ioctl(ac, AC_IOCTL_PCLKE, AC_IOCTL_PCLKE);
	udelay(1);
}

/* PHY clock off (clean-room spec 01 §3.5) */
void brcms_ac_phy_clk_off(struct brcms_ac *ac)
{
	brcms_ac_ioctl(ac, AC_IOCTL_PRST | AC_IOCTL_FGC | AC_IOCTL_GMODE,
		       AC_IOCTL_PRST | AC_IOCTL_FGC);
	udelay(1);
	brcms_ac_ioctl(ac, AC_IOCTL_FGC, 0);
	udelay(1);
}

/* PHY reset seen from the IOCTL, AC-PHY (clean-room spec 01 §3.5, clean-room spec 02 §2.8) */
void brcms_ac_phy_reset(struct brcms_ac *ac)
{
	u32 m = AC_IOCTL_BW_MASK | AC_IOCTL_PRST | AC_IOCTL_PCLKE | AC_IOCTL_FGC;

	brcms_ac_ioctl(ac, m, (ac->bw << AC_IOCTL_BW_SHIFT) | AC_IOCTL_PRST |
		       AC_IOCTL_PCLKE | AC_IOCTL_FGC);
	udelay(2);
	ac_phy_clk_on(ac);
	brcms_ac_anacore(ac, true);
}

/* Width: only the IOCTL field for the AC-PHY (clean-room spec 01 §3.6) */
void brcms_ac_set_bw(struct brcms_ac *ac, u8 bw)
{
	ac->bw = bw;
	brcms_ac_ioctl(ac, AC_IOCTL_BW_MASK, bw << AC_IOCTL_BW_SHIFT);
}

/*
 * Reset of the d11 core (clean-room spec 01 §3.4). flags: band flags of the IOCTL
 * (GMODE on the 2.4 GHz radio), 0 on the very first reset of the attach.
 */
void brcms_ac_corereset(struct brcms_ac *ac, u32 flags)
{
	bool fastclk = ac->forcefastclk;

	/* 1. */
	if (ac_core_running(ac)) {
		ac->clk = true;
		if (!fastclk)
			brcms_ac_clk_fast(ac);
		ac_dma_stop(ac);
	}

	/* 2. wrapper reset, PHY clock kept on (clean-room spec 02 §2.7 step 3) */
	ac_wrapper_reset(ac, flags | AC_IOCTL_PCLKE);
	ac->clk = true;
	ac->forcefastclk = false;	/* cleared by the reset */

	/* 3. gap A */
	if (ac->phy_known) {
		brcms_ac_ioctl(ac, AC_IOCTL_DAC_MASK, AC_IOCTL_DAC_1);
		brcms_ac_ioctl(ac, AC_IOCTL_FGC | AC_IOCTL_PCLKE, 0);
		brcms_ac_ioctl(ac, AC_IOCTL_PCLKE, AC_IOCTL_PCLKE);
	}

	/* 4. */
	bcma_write32(ac->core, AC_D11_MACCONTROL, AC_MCTL_RESET_VAL);

	/* 5. */
	brcms_ac_clk_fast(ac);

	/* 6. */
	if (ac->phy_known)
		brcms_ac_phy_reset(ac);

	/* 7. no PHY PLL request for core 42 (§3.7) */
	if (!fastclk)
		brcms_ac_clk_dynamic(ac);
}

/* Validation of MAC accesses (clean-room spec 01 §3.9) */
bool brcms_ac_validate_chip_access(struct brcms_ac *ac)
{
	static const u32 pat[2] = { 0xaa5555aa, 0x55aaaa55 };
	struct bcma_device *core = ac->core;
	u32 w, val;
	int i;

	bcma_write32(core, AC_D11_OBJADDR, AC_OBJADDR_SHM_SEL | 0);
	bcma_read32(core, AC_D11_OBJADDR);
	w = bcma_read32(core, AC_D11_OBJDATA);

	for (i = 0; i < 2; i++) {
		bcma_write32(core, AC_D11_OBJADDR, AC_OBJADDR_SHM_SEL | 0);
		bcma_read32(core, AC_D11_OBJADDR);
		bcma_write32(core, AC_D11_OBJDATA, pat[i]);

		bcma_write32(core, AC_D11_OBJADDR, AC_OBJADDR_SHM_SEL | 0);
		bcma_read32(core, AC_D11_OBJADDR);
		val = bcma_read32(core, AC_D11_OBJDATA);
		if (val != pat[i]) {
			ac_warn(ac, "validate: SHM 0 reads %08x, expected %08x\n",
				val, pat[i]);
			return false;
		}
	}

	bcma_write32(core, AC_D11_OBJADDR, AC_OBJADDR_SHM_SEL | 0);
	bcma_read32(core, AC_D11_OBJADDR);
	bcma_write32(core, AC_D11_OBJDATA, w);

	bcma_write32(core, AC_D11_TSF_CFPSTART, 0);

	w = bcma_read32(core, AC_D11_MACCONTROL);
	if (w != AC_MCTL_RESET_VAL && w != (AC_MCTL_RESET_VAL | AC_MCTL_GMODE)) {
		ac_warn(ac, "validate: maccontrol %08x, expected %08x or %08x\n",
			w, AC_MCTL_RESET_VAL, AC_MCTL_RESET_VAL | AC_MCTL_GMODE);
		return false;
	}

	ac_info(ac, "J1-A4: SHM patterns read back, word 0 %08x restored\n",
		bcma_read32(core, AC_D11_OBJDATA));
	return true;
}

/* Stop of the d11 core (clean-room spec 01 §3.11) */
void brcms_ac_coredisable(struct brcms_ac *ac)
{
	if (ac->clk && ac->phy_known) {
		brcms_ac_radio_off(ac);
		brcms_ac_anacore(ac, false);
	}
	brcms_ac_core_wrapper_disable(ac);
	ac->clk = false;
	ac->forcefastclk = false;
}

/* TSF clock fraction, 4360 family: computed (clean-room spec 01 §3.8) */
void brcms_ac_tsf_clk_frac(struct brcms_ac *ac)
{
	u32 vco = brcms_ac_bp_vco_100hz(ac);
	u32 frac;

	if (!vco) {
		ac_warn(ac, "TSF clock fraction: no VCO frequency\n");
		return;
	}

	frac = (u32)div_u64(15000ULL << 28, vco);
	bcma_write16(ac->core, AC_D11_TSF_CLK_FRAC_L, frac & 0xffff);
	bcma_write16(ac->core, AC_D11_TSF_CLK_FRAC_H, frac >> 16);
	ac_info(ac, "TSF clock fraction %08x (VCO %u.%04u MHz)\n", frac,
		vco / 10000, vco % 10000);
}
