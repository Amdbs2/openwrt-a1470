// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * brcmsmac, AC path: access to the AC-PHY and 2069 radio registers,
 * identification of the PHY and radio (clean-room spec 02), radio off (clean-room spec 07 §3.2).
 *
 * Specifications: clean-room specs 02 and 07 of the a1470 project.
 */

#include <linux/delay.h>
#include <linux/bcma/bcma.h>

#include "ac.h"

#define ac_info(ac, fmt, ...) dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__)
#define ac_err(ac, fmt, ...) dev_err(&(ac)->core->dev, fmt, ##__VA_ARGS__)

static bool ac_on_pci(struct brcms_ac *ac)
{
	return ac->bus->hosttype == BCMA_HOSTTYPE_PCI;
}

/* PHY read (clean-room spec 02 §2.1) */
u16 brcms_ac_phy_read(struct brcms_ac *ac, u16 addr)
{
	bcma_write16(ac->core, AC_D11_PHYREGADDR, addr);
	ac->phy_wreg = 0;
	return bcma_read16(ac->core, AC_D11_PHYREGDATA);
}

/* PHY write: one 32-bit access, address low, value high (clean-room spec 02 §2.2, §2.3) */
void brcms_ac_phy_write(struct brcms_ac *ac, u16 addr, u16 val)
{
	if (ac_on_pci(ac) && ++ac->phy_wreg >= ac->phy_wreg_limit) {
		ac->phy_wreg = 0;
		bcma_read16(ac->core, AC_D11_PHYVERSION);
	}
	bcma_write32(ac->core, AC_D11_PHYREGADDR, addr | ((u32)val << 16));
}

/* PHY modify: address once, data read then written (clean-room spec 02 §2.2) */
void brcms_ac_phy_mod(struct brcms_ac *ac, u16 addr, u16 mask, u16 val)
{
	u16 v;

	bcma_write16(ac->core, AC_D11_PHYREGADDR, addr);
	v = bcma_read16(ac->core, AC_D11_PHYREGDATA);
	bcma_write16(ac->core, AC_D11_PHYREGDATA, (v & ~mask) | (val & mask));
	ac->phy_wreg = 0;
}

/* Radio read, core rev >= 24, no prefix for the AC-PHY (clean-room spec 02 §2.4) */
u16 brcms_ac_radio_read(struct brcms_ac *ac, u16 addr)
{
	u16 v;

	bcma_write16(ac->core, AC_D11_RADIOREGADDR, addr);
	v = bcma_read16(ac->core, AC_D11_RADIOREGDATA);
	ac->phy_wreg = 0;
	return v;
}

/* Radio write (clean-room spec 02 §2.4); dummy read of maccontrol per §2.3 */
void brcms_ac_radio_write(struct brcms_ac *ac, u16 addr, u16 val)
{
	if (ac_on_pci(ac) && ++ac->phy_wreg >= ac->phy_wreg_limit) {
		ac->phy_wreg = 0;
		bcma_read32(ac->core, AC_D11_MACCONTROL);
	}
	bcma_write16(ac->core, AC_D11_RADIOREGADDR, addr);
	bcma_write16(ac->core, AC_D11_RADIOREGDATA, val);
}

/* Radio modify: a full read then a full write (clean-room spec 02 §2.4) */
void brcms_ac_radio_mod(struct brcms_ac *ac, u16 addr, u16 mask, u16 val)
{
	u16 v = brcms_ac_radio_read(ac, addr);

	brcms_ac_radio_write(ac, addr, (v & ~mask) | (val & mask));
}

/* Radio lock around a series of radio accesses (clean-room spec 02 §2.5) */
void brcms_ac_radio_lock(struct brcms_ac *ac)
{
	brcms_ac_mctrl(ac, AC_MCTL_LOCK_RADIO, AC_MCTL_LOCK_RADIO);
	udelay(10);
}

void brcms_ac_radio_unlock(struct brcms_ac *ac)
{
	bcma_read16(ac->core, AC_D11_PHYVERSION);
	ac->phy_wreg = 0;
	brcms_ac_mctrl(ac, AC_MCTL_LOCK_RADIO, 0);
}

/* Analog core on (0) or off (0xF4) (clean-room spec 02 §1.1, §2.7 step 8) */
void brcms_ac_anacore(struct brcms_ac *ac, bool on)
{
	bcma_write16(ac->core, AC_D11_PHYANACORE,
		     on ? AC_ANACORE_ON : AC_ANACORE_OFF);
}

/* Radio off (clean-room spec 07 §3.2) */
void brcms_ac_radio_off(struct brcms_ac *ac)
{
	static const struct { u16 reg; u16 val; } bcast[] = {
		{ 0x73e, 0 }, { 0x739, 0 }, { 0x73a, 0 }, { 0x725, 0x1fff },
		{ 0x729, 0 }, { 0x721, 0xffff }, { 0x728, 0 }, { 0x720, 0x3ff },
	};
	int i;

	bcma_read32(ac->core, AC_D11_MACCONTROL);			/* 1 */
	brcms_ac_phy_mod(ac, 0x19e, BIT(0), BIT(0));			/* 2 */
	brcms_ac_phy_mod(ac, 0x19e, BIT(1), BIT(1));
	udelay(3);							/* 3 */
	brcms_ac_phy_write(ac, 0x175, 0xe);
	udelay(3);
	brcms_ac_phy_mod(ac, 0x16b, BIT(10), BIT(10));			/* 4 */
	for (i = 0; i < ARRAY_SIZE(bcast); i++)				/* 5 */
		brcms_ac_phy_write(ac, bcast[i].reg | AC_PHY_BCAST,
				   bcast[i].val);
	brcms_ac_phy_mod(ac, ACPHY_RFCTL_CMD, BIT(1), 0);		/* 6 */
	brcms_ac_phy_write(ac, 0x417, 0);				/* 7 */
	brcms_ac_phy_write(ac, 0x416, 1);
	ac->radio_on = false;
}

static void ac_radio_id_read(struct brcms_ac *ac, u16 *rev, u16 *id)
{
	bcma_write16(ac->core, AC_D11_RADIOREGADDR, AC_RADIO_REV);
	*rev = bcma_read16(ac->core, AC_D11_RADIOREGDATA);
	bcma_write16(ac->core, AC_D11_RADIOREGADDR, AC_RADIO_ID);
	*id = bcma_read16(ac->core, AC_D11_RADIOREGDATA);
	ac->phy_wreg = 0;
}

/*
 * PHY round trip (clean-room spec 02 A5): the AC-PHY table offset register (b43
 * B43_PHY_AC_TABLE_OFFSET) only selects a table entry until a data
 * register is touched, so writing it has no side effect.
 */
#define ACPHY_TABLE_OFFSET	0x00e

static void ac_phy_roundtrip(struct brcms_ac *ac)
{
	u16 old = brcms_ac_phy_read(ac, ACPHY_TABLE_OFFSET);
	u16 a, b;

	brcms_ac_phy_write(ac, ACPHY_TABLE_OFFSET, 0x00a5);
	a = brcms_ac_phy_read(ac, ACPHY_TABLE_OFFSET);
	brcms_ac_phy_write(ac, ACPHY_TABLE_OFFSET, 0x005a);
	b = brcms_ac_phy_read(ac, ACPHY_TABLE_OFFSET);
	brcms_ac_phy_write(ac, ACPHY_TABLE_OFFSET, old);
	ac_info(ac, "J1-02-A5: PHY 0x%03x round trip %s (0x00a5 -> 0x%04x, 0x005a -> 0x%04x)\n",
		ACPHY_TABLE_OFFSET,
		(a == 0x00a5 && b == 0x005a) ? "ok" : "FAILED", a, b);
}

/*
 * Identification at the PHY attach (clean-room spec 02 §2.7, steps 4 to 14). The core
 * has gone through its second reset, with the PHY clock on.
 */
int brcms_ac_phy_identify(struct brcms_ac *ac)
{
	u16 rev2, id2;
	int ret = 0;

	/* 4, 5 */
	ac->phy_ver = bcma_read16(ac->core, AC_D11_PHYVERSION);
	ac->phy_type = (ac->phy_ver >> 8) & 0xf;
	ac->phy_rev = ac->phy_ver & 0xf;
	ac->phy_anarev = (ac->phy_ver >> 12) & 0xf;
	ac_info(ac, "J1-02-A1: phyversion %04x: type %u rev %u, analog rev %u\n",
		ac->phy_ver, ac->phy_type, ac->phy_rev, ac->phy_anarev);

	if (ac->phy_type != AC_PHY_TYPE_AC) {
		ac_err(ac, "PHY type %u not supported (AC-PHY = %u)\n",
		       ac->phy_type, AC_PHY_TYPE_AC);
		return -ENODEV;
	}

	/* 6 */
	ac->nchains = brcms_ac_phy_read(ac, ACPHY_NCHAINS) & 0x7;
	ac_info(ac, "J1-02-A4: PHY 0x00b: %u chains\n", ac->nchains);
	brcms_ac_phy_attach_reads(ac);		/* clean-room spec 06 §2.1 */

	/* 7 */
	if (ac->phy_rev > AC_PHY_REV_MAX) {
		ac_err(ac, "AC-PHY rev %u not supported\n", ac->phy_rev);
		return -ENODEV;
	}

	ac_phy_roundtrip(ac);

	/* 8 to 11 */
	brcms_ac_anacore(ac, true);
	ac_radio_id_read(ac, &ac->radio_revword, &ac->radio_id);
	ac_radio_id_read(ac, &rev2, &id2);
	ac->radio_rev = ac->radio_revword & 0xff;

	ac_info(ac, "J1-02-A2: radio %04x rev %u (rev word %04x: minor %u, major %u)\n",
		ac->radio_id, ac->radio_rev, ac->radio_revword,
		ac->radio_revword & 0xf, (ac->radio_revword >> 4) & 0xff);
	ac_info(ac, "J1-02-A3: second read rev %04x id %04x: %s\n", rev2, id2,
		(rev2 == ac->radio_revword && id2 == ac->radio_id &&
		 id2 != 0 && id2 != 0xffff) ? "stable" : "UNSTABLE");

	/* 13 */
	if (ac->radio_id != AC_RADIO_ID_2069) {
		ac_err(ac, "radio %04x is not a 2069\n", ac->radio_id);
		ret = -ENODEV;
	}

	/* 14: radio off in both cases */
	brcms_ac_radio_off(ac);
	return ret;
}
