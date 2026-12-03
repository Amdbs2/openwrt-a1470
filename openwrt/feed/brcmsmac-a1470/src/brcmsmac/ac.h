// SPDX-License-Identifier: ISC
/*
 * brcmsmac, AC path: d11 core rev 40/42 with an AC-PHY (BCM4360 of the
 * Apple AirPort Time Capsule A1470).
 *
 * Written from the clean-room specifications of the a1470 project
 * (cited as "clean-room spec NN"); each function names the section it follows.
 */

#ifndef _BRCMS_AC_H_
#define _BRCMS_AC_H_

#include <linux/types.h>
#include <linux/mutex.h>
#include <linux/spinlock.h>
#include <linux/workqueue.h>
#include <linux/bcma/bcma.h>
#include <net/mac80211.h>

#include "ac_listen_rule.h"
#include "ac_dmaprobex.h"
#include "ac_rxcsumx.h"
#include "ac_rxlenx.h"
#include "ac_rxfragx.h"
#include "ac_txpushx.h"
#include "ac_txflx.h"
#include "ac_rxfx.h"
#include "ac_dsnx.h"
#include <linux/hrtimer.h>

/* IOCTL of the d11 core wrapper (clean-room spec 01 §2.1) */
#define AC_IOCTL_CLK		0x0001	/* BCMA_IOCTL_CLK */
#define AC_IOCTL_FGC		0x0002	/* BCMA_IOCTL_FGC */
#define AC_IOCTL_PCLKE		0x0004	/* SICF_PCLKE: PHY clock */
#define AC_IOCTL_PRST		0x0008	/* SICF_PRST: PHY reset */
#define AC_IOCTL_MPCLKE		0x0010	/* SICF_MPCLKE */
#define AC_IOCTL_BW_MASK	0x00c0	/* SICF_BWMASK */
#define AC_IOCTL_BW_SHIFT	6
#define AC_IOCTL_DAC_MASK	0x0300	/* B43_BCMA_IOCTL_DAC */
#define AC_IOCTL_DAC_1		0x0100
#define AC_IOCTL_GMODE		0x2000	/* SICF_GMODE */

/* Width codes of the IOCTL bandwidth field (clean-room spec 01 §2.1) */
#define AC_BW_10		0
#define AC_BW_20		1
#define AC_BW_40		2
#define AC_BW_80		3

/* IOST bits looked at on attach (clean-room spec 01 §2.1) */
#define AC_IOST_2G_PHY		0x0001	/* SISF_2G_PHY */
#define AC_IOST_5G_PHY		0x0002	/* SISF_5G_PHY */
#define AC_IOST_DB_PHY		0x0008	/* SISF_DB_PHY */

/* d11 core registers (clean-room spec 01 §2.2, 02 §1.1, 04 §2, 05 §2, 11 §1; d11.h) */
#define AC_D11_GPTIMER		0x018	/* clean-room spec 18 §1.1 */
#define AC_D11_INTSTATUS(n)	(0x020 + 8 * (n))	/* intctrlregs[n].intstatus */
#define AC_D11_INTMASK(n)	(0x024 + 8 * (n))	/* intctrlregs[n].intmask */
#define AC_D11_INTMASK0		0x024	/* intctrlregs[0].intmask */
#define AC_D11_INTRCVLAZY0	0x100	/* intrcvlazy[0] (clean-room spec 11 §1.3) */
#define AC_D11_MACCONTROL	0x120
#define AC_D11_MACCOMMAND	0x124
#define AC_D11_MACINTSTATUS	0x128
#define AC_D11_MACINTMASK	0x12c
#define AC_D11_TPLATEWRPTR	0x130	/* template RAM (clean-room spec 18 §1.4) */
#define AC_D11_TPLATEWRDATA	0x134
#define AC_D11_CHNSTATUS	0x150
#define AC_D11_PSMDEBUG		0x154
#define AC_D11_PHYDEBUG		0x158
#define AC_D11_MACHWCAP		0x15c
#define AC_D11_OBJADDR		0x160
#define AC_D11_OBJDATA		0x164
#define AC_D11_TSF_TIMERLOW	0x180
#define AC_D11_TSF_TIMERHIGH	0x184
#define AC_D11_TSF_CFPREP	0x188
#define AC_D11_TSF_CFPSTART	0x18c
#define AC_D11_TSF_CFPPRETBTT	0x612	/* 16 bits (clean-room spec 18 §1.3) */
#define AC_D11_TSF_RANDOM	0x65a	/* clean-room spec 15b §3.5 step 6 */
#define AC_D11_IFS_SLOT		0x684
#define AC_D11_CLK_CTL_ST	0x1e0
#define AC_D11_DMA64_BASE	0x200	/* fifo64regs[], 0x40 per FIFO */
#define AC_D11_RX0_CONTROL	0x220	/* RX FIFO 0, struct dma64regs (clean-room spec 11 §1.2) */
#define AC_D11_RX0_PTR		0x224
#define AC_D11_RX0_ADDRLOW	0x228
#define AC_D11_RX0_ADDRHIGH	0x22c
#define AC_D11_RX0_STATUS0	0x230
#define AC_D11_RX0_STATUS1	0x234
#define AC_D11_RADIOREGADDR	0x3d8
#define AC_D11_RADIOREGDATA	0x3da
#define AC_D11_PHYVERSION	0x3e0
#define AC_D11_PHYANACORE	0x3e6
#define AC_D11_PHYREGADDR	0x3fc
#define AC_D11_PHYREGDATA	0x3fe
#define AC_D11_PSM_BRC		0x490
#define AC_D11_PSM_PHY_HDR_PARAM 0x492	/* clean-room spec 06 §1.3 */
#define AC_D11_TSF_CLK_FRAC_L	0x62e
#define AC_D11_TSF_CLK_FRAC_H	0x630
#define AC_D11_IFS_CTL		0x688
#define AC_D11_IFS_AIFSN	0x69c
#define AC_D11_IFS_CTL1		0x69e
#define AC_D11_SCC_FASTPWRUP	0x6a8

/* maccontrol bits (d11.h names) */
#define AC_MCTL_EN_MAC		0x00000001
#define AC_MCTL_PSM_RUN		0x00000002
#define AC_MCTL_PSM_JMP_0	0x00000004
#define AC_MCTL_IHR_EN		0x00000400
#define AC_MCTL_INFRA		0x00020000
#define AC_MCTL_AP		0x00040000
#define AC_MCTL_LOCK_RADIO	0x00080000
#define AC_MCTL_BCNS_PROMISC	0x00100000
#define AC_MCTL_KEEPCONTROL	0x00400000
#define AC_MCTL_KEEPBADFCS	0x00800000
#define AC_MCTL_PROMISC		0x01000000
#define AC_MCTL_WAKE		0x04000000
#define AC_MCTL_TBTTHOLD	0x10000000
#define AC_MCTL_DISCARD_PMQ	0x40000000
#define AC_MCTL_GMODE		0x80000000

/* maccontrol right after the core reset (clean-room spec 01 §3.4 step 4) */
#define AC_MCTL_RESET_VAL	(AC_MCTL_IHR_EN | AC_MCTL_WAKE)

/* macintstatus bits (d11.h names, clean-room spec 18 §1.1) */
#define AC_MI_MACSSPNDD		0x00000001
#define AC_MI_BCNTPL		0x00000002	/* clean-room spec 19 §3.3, §3.5 */
#define AC_MI_TBTT		0x00000004
#define AC_MI_DTIM_TBTT		0x00080000
#define AC_MI_BIT25		0x02000000	/* MI_RESERVED1, armed with MI_TBTT */
#define AC_MI_ATIMWINEND	0x00000020
#define AC_MI_PMQ		0x00000040
#define AC_MI_PHYTXERR		0x00000800
#define AC_MI_GP0		0x00002000
#define AC_MI_GP1		0x00004000
#define AC_MI_DMAINT		0x00008000
#define AC_MI_TXSTOP		0x00010000
#define AC_MI_RFDISABLE		0x10000000
#define AC_MI_TFS		0x20000000
#define AC_MI_TO		0x80000000

/* Default interrupt mask of Apple (clean-room spec 18 §3.2) */
#define AC_INTMASK_APPLE	0xb0e7a860

/* Queue interrupt status bits (clean-room spec 11 §1.3, names of brcmsmac) */
#define AC_I_RI			0x00010000	/* receive interrupt */
#define AC_I_ERRORS		0x0000dc00	/* I_PC, I_PD, I_DE, I_RO, I_XU */
#define AC_I_RO			0x00004000	/* receive overflow */
#define AC_I_RU			0x00002000	/* descriptor underflow (I_RU) */

/* clk_ctl_st bits (clean-room spec 01 §2.2) */
#define AC_CCS_FORCEHT		0x00000002
#define AC_CCS_HTAVAIL		0x00020000

/* objaddr (clean-room spec 04 §2, 05 §2.1) */
#define AC_OBJADDR_UCM_SEL	0x00000000
#define AC_OBJADDR_SHM_SEL	0x00010000
#define AC_OBJADDR_SCR_SEL	0x00020000
#define AC_OBJADDR_IHR_SEL	0x00030000	/* internal registers (clean-room spec 19 §1.1) */
#define AC_OBJADDR_RCMTA_SEL	0x00040000	/* address table (clean-room spec 11 §1.4) */
#define AC_OBJADDR_WINC		0x01000000
#define AC_OBJADDR_RINC		0x02000000

/* SHM words (clean-room spec 05 §4, addresses of d11.h, unchanged in 840.1) */
#define AC_M_BOM_REV_MAJOR	0x000
#define AC_M_BOM_REV_MINOR	0x002
#define AC_M_UCODE_DATE		0x004	/* b43 B43_SHM_SH_UCODEDATE (A4) */
#define AC_M_UCODE_TIME		0x006	/* b43 B43_SHM_SH_UCODETIME (A4) */
#define AC_M_MACHW_VER		0x016
#define AC_M_UCODE_DBGST	0x040
#define AC_M_SFRMTXCNTFBRTHSD	0x044
#define AC_M_LFRMTXCNTFBRTHSD	0x046
#define AC_M_PHYVER		0x050
#define AC_M_PHYTYPE		0x052
#define AC_M_MAX_ANTCNT		0x05c
#define AC_M_HOST_FLAGS1	0x05e
#define AC_M_HOST_FLAGS2	0x060
#define AC_M_HOST_FLAGS3	0x062
#define AC_M_HOST_FLAGS4	0x078
#define AC_M_MBURST_SIZE	0x080
#define AC_M_SYNTHPU_DLY	0x094
#define AC_M_MACHW_CAP_L	0x0c0
#define AC_M_MACHW_CAP_H	0x0c2
#define AC_M_HOST_FLAGS5	0x0d4
#define AC_M_SHM_92		0x092	/* read after the PHY init (clean-room spec 06 §3.9) */
#define AC_M_CURCHANNEL		0x0a0	/* full 11ac chanspec on core >= 40 (clean-room spec 09 §2.1) */
#define AC_M_PRETBTT		0x096	/* clean-room spec 18 §1.3 */
#define AC_M_BCN_LI		0x0b6
#define AC_M_DOT11_SLOT		0x010

/* M_UCODE_DBGST codes (d11.h) */
#define AC_DBGST_SUSPENDED	3
#define AC_DBGST_ASLEEP		4

/* Host flag bits used on the 4360 (clean-room spec 05 §3.6, clean-room spec 18 §3.9) */
#define AC_MHF1_EDCF		0x0100	/* MHF1_EDCF */
#define AC_MHF1_FORCEFASTCLK	0x0400
#define AC_MHF1_MBSS		0x0004	/* word 1 bit 2: several BSS, kept 0 (19 §1.6) */
#define AC_MHF2_PRB_CUT		0x0001	/* word 2 bit 0: probe answer cut (19 §3.7 a) */
#define AC_MHF2_TXBCMC_NOW	0x0040	/* word 2 bit 6 (19 §3.8) */
#define AC_MHF2_SCAN_TSF	0x0010	/* word 2 bit 4: no TSF adjust (18 §3.9) */
#define AC_MHF2_SCAN_10		0x0400	/* word 2 bit 10, sense unknown */
#define AC_MHF5_BAND5G		0x0008	/* word 5 bit 3: 1 in 5 GHz */
#define AC_MHF5_NOPRBREQ	0x8000	/* word 5 bit 15 (clean-room spec 11 §2) */

/* PSM scratch registers (clean-room spec 04 §3.5, §3.6) */
#define AC_SCR_SRC_LMT		6	/* S_DOT11_SRC_LMT */
#define AC_SCR_LRC_LMT		7	/* S_DOT11_LRC_LMT */
#define AC_SCR_SEQ_NUM		9	/* S_SEQ_NUM */

/* Retry limits: Apple's defaults for a core rev >= 40 (clean-room spec 15b §3.2) */
#define AC_RETRY_SHORT_DEF	7
#define AC_RETRY_LONG_DEF	6

/* Fast power-up delay of the HT clock for the 4360, µs (clean-room spec 03 §3.2) */
#define AC_FASTPWRUP_DLY	1500

/* PHY types accepted on attach (clean-room spec 02 §2.7) */
#define AC_PHY_TYPE_HT		7
#define AC_PHY_TYPE_AC		11
#define AC_PHY_REV_MAX		7

#define AC_RADIO_ID_2069	0x2069

/* phyanacore values (clean-room spec 02 §1.1) */
#define AC_ANACORE_ON		0x0000
#define AC_ANACORE_OFF		0x00f4

/* PHY write counter limit on a PCI bus (clean-room spec 02 §2.3) */
#define AC_PHY_WREG_LIMIT	24

/* PHY broadcast to the three chains (clean-room spec 07 §2.1) */
#define AC_PHY_BCAST		0x1000
#define AC_PHY_CHAIN(c)		((c) * 0x200)
#define AC_RADIO_CHAIN(c)	((c) * 0x200)

/* PHY registers named in the specs */
#define ACPHY_REV		0x000	/* bits 3:0 = PHY revision (clean-room spec 06 §1.1) */
#define ACPHY_BBCFG		0x001	/* B43_PHY_AC_BBCFG */
#define  ACPHY_BBCFG_RSTCCA	0x4000
#define ACPHY_BANDCTL		0x003	/* B43_PHY_AC_BANDCTL; band is bit 8 (clean-room spec 09) */
#define ACPHY_NCHAINS		0x00b	/* bits 2:0 = number of chains (clean-room spec 02 §1.3) */
#define ACPHY_TABLE_ID		0x00d	/* B43_PHY_AC_TABLE_ID */
#define ACPHY_TABLE_OFFSET	0x00e	/* B43_PHY_AC_TABLE_OFFSET */
#define ACPHY_TABLE_DATA1	0x00f	/* B43_PHY_AC_TABLE_DATA1 */
#define ACPHY_TABLE_DATA2	0x010	/* B43_PHY_AC_TABLE_DATA2 */
#define ACPHY_TABLE_DATA3	0x011	/* B43_PHY_AC_TABLE_DATA3 */
#define ACPHY_CLASSCTL		0x140	/* B43_PHY_AC_CLASSCTL */
#define ACPHY_RXFE_CTL		0x19e	/* RX front end control (clean-room spec 06 §1.1) */
#define  ACPHY_RXFE_RESET	0x0001
#define  ACPHY_RXFE_FREEZE	0x0002
#define ACPHY_ED_ENABLE		0x339	/* energy detection enable (clean-room spec 06) */
#define ACPHY_RFCTL_CMD		0x408	/* B43_PHY_AC_RFCTL_CMD (b43) */

/* PHY tables (clean-room spec 06 §4, clean-room spec 09 §3) */
#define ACPHY_TBL_RFSEQ		0x07	/* RF sequences, 16-bit entries */
#define ACPHY_TBL_04		0x04	/* RX EVM shaping, 8-bit entries */
#define ACPHY_TBL_FEMCTRL	0x0a	/* front end control, 8-bit entries */
#define ACPHY_TBL_SPATIAL	0x10	/* spatial expansion, 32-bit entries */
#define ACPHY_TBL_TXGAIN	0x20	/* TX gain, 48-bit entries */

/* Chanspec, 11ac format of brcmutil (clean-room spec 09 §1.1) */
#define AC_CS_CHAN(cs)		((cs) & 0xff)
#define AC_CS_SB_MASK		0x0700	/* rank of the primary (clean-room spec 25 §1.1) */
#define AC_CS_SB_SHIFT		8
#define AC_CS_SB(cs)		(((cs) & AC_CS_SB_MASK) >> AC_CS_SB_SHIFT)
#define AC_CS_BW_MASK		0x3800
#define AC_CS_BW_20		0x1000
#define AC_CS_BW_40		0x1800
#define AC_CS_BW_80		0x2000
#define AC_CS_BAND_MASK		0xc000
#define AC_CS_BAND_5G		0xc000
#define AC_CS_IS_5G(cs)		(((cs) & AC_CS_BAND_MASK) == AC_CS_BAND_5G)

/* IOCTL width code of a chanspec (clean-room spec 25 §1.3), AC_BW_20 if unknown */
static inline u8 brcms_ac_cs_bw(u16 cs)
{
	switch (cs & AC_CS_BW_MASK) {
	case AC_CS_BW_40:
		return AC_BW_40;
	case AC_CS_BW_80:
		return AC_BW_80;
	default:
		return AC_BW_20;
	}
}

/* Primary 20 MHz channel of a chanspec (clean-room spec 25 §1.1) */
static inline u8 brcms_ac_cs_primary(u16 cs)
{
	u8 c = AC_CS_CHAN(cs), sb = AC_CS_SB(cs);

	switch (cs & AC_CS_BW_MASK) {
	case AC_CS_BW_40:
		return sb ? c + 2 : c - 2;
	case AC_CS_BW_80:
		return c - 6 + 4 * (sb & 3);
	default:
		return c;
	}
}

/* Radio registers named in the specs (clean-room spec 02 §1.3) */
#define AC_RADIO_REV		0x000
#define AC_RADIO_ID		0x001

/* Calibration read from the board NVRAM (clean-room spec 10) */
#define AC_NSUB5G		4	/* 5 GHz sub-bands */
#define AC_NCHAIN		3

struct brcms_ac_cal {
	unsigned int nvars;		/* variables in the radio's block (A1) */
	u8 sromrev;
	u16 devid;
	u16 boardrev;
	u8 macaddr[6];
	u16 boardvendor;
	u16 boardtype;
	u32 boardflags;
	u32 boardflags2;
	u16 boardflags3;
	char ccode[3];
	u32 regrev;

	/* antennas and chains (§5.3) */
	u8 txchain;
	u8 rxchain;
	u8 aa;			/* aa2g or aa5g, the radio's band */
	u8 antswitch;
	u8 antgain_qdb;		/* max of agbg/aga, quarter dB */

	/* front end and power detector (§5.4) */
	u8 femctrl;
	u8 pdgain2g;
	u8 pdgain5g;

	/* temperature (§5.5) */
	u8 tempthresh;
	u8 temps_hysteresis;
	u8 temps_period;
	s8 tempoffset;
	s16 rawtempsense;
	u8 phycal_tempdelta;
	u32 xtalfreq;

	/* RX gains (§5.6): [band 0 = 2g, 1 = 5g low, 2 = 5g mid, 3 = 5g high] */
	u8 rxgain_elnagain[4][AC_NCHAIN];
	u8 rxgain_trisoa[4][AC_NCHAIN];
	u8 rxgain_trelnabyp[4][AC_NCHAIN];

	/* max power and PA (§5.7) */
	u8 maxp2g[AC_NCHAIN];
	u8 maxp5g[AC_NCHAIN][AC_NSUB5G];
	u16 pa2g[AC_NCHAIN][3];
	u16 pa5g[AC_NCHAIN][3 * AC_NSUB5G];
	u8 subband5gver;

	/* TSSI and detector offsets (§5.8) */
	u16 tssifloor2g;
	u16 tssifloor5g[AC_NSUB5G];
	u16 pdoffset40m[AC_NCHAIN];
	u16 pdoffset80m[AC_NCHAIN];
	u8 pdoffset2g40m[AC_NCHAIN];
	u8 pdoffset2g40mvalid;
	u16 rpcal2g;
	u16 rpcal5g[AC_NSUB5G];
	u8 txidxcap2g;
	u8 txidxcap5g;

	/* per-rate power offsets (§5.9) */
	u16 cckbw202gpo;
	u16 cckbw20ul2gpo;
	u32 ofdm2gpo;		/* merged, §5.9 line 2 */
	u32 ofdmlrbw202gpo;	/* raw (clean-room spec 23 §3.2: quartet 2 is signed) */
	u32 mcsbw202gpo;
	u32 mcsbw402gpo;
	u32 mcsbw205gpo[3];	/* l, m, h */
	u32 mcsbw405gpo[3];
	u32 mcsbw805gpo[3];
	u16 mcslr5gpo[3];
	u16 sb20in40hrpo;
	u16 sb20in40lrpo;
	u16 dot11agduphrpo;
	u16 dot11agduplrpo;
	u16 sb20in80and160hr5gpo[3];
	u16 sb20in80and160lr5gpo[3];
	u16 sb40and80hr5gpo[3];
	u16 sb40and80lr5gpo[3];

	/* gain errors and noise (§5.10): [0] = 2g, [1..4] = 5g sub-bands */
	s8 rxgainerr[1 + AC_NSUB5G][AC_NCHAIN];
	bool rxgainerr_absent[1 + AC_NSUB5G];
	s8 noiselvl[1 + AC_NSUB5G][AC_NCHAIN];

	u8 sar;			/* §5.11: 0x7f on this hardware */
	char apple_sku[16];	/* outside the radio prefix (clean-room spec 23 R1) */

	/* RSSI board offsets (clean-room spec 12 §2.3), dB; 0 when absent */
	s8 rssicorrnorm[AC_NCHAIN][2];		/* 2.4 GHz: 20, 40 MHz */
	s8 rssicorrnorm5g[AC_NCHAIN][12];	/* 3 x (sub-band - 1) + width */

	/* §5.12, absent on the board: fallbacks */
	u8 extpagain2g;
	u8 extpagain5g;
	u8 cckdigfilttype;
	u8 pdoffsetcck[AC_NCHAIN];
	u8 antswctl;
};

struct brcms_ac_ucode {
	const struct firmware *ucode;
	const struct firmware *initvals;
	const struct firmware *bsinitvals;
};

/*
 * Digital filters extracted by a1470-fwcutter (clean-room spec 44 §4.1, §4.2), 16-bit
 * little-endian words: rx-filters.bin holds the 20, 40 then 80 MHz sets of
 * the RX filter (registers 0x181 to 0x194, 11 bits each); cck-tx-filters.bin
 * the CCK TX filter sets n° 0 then n° 1 (registers 0x0EC to 0x0F4, then the
 * value of 0x0F5).
 */
#define AC_RXFILT_N	20
#define AC_CCKFILT_N	10

/* Tables extracted on the board by a1470-fwcutter (etape-2 §4.1) */
enum brcms_ac_tbl {
	AC_TBL_INIT,		/* catalogue of the first init (clean-room spec 06 §4.1) */
	AC_TBL_RESET2RX_CMD,	/* clean-room spec 06 §3.6 step 6 */
	AC_TBL_RESET2RX_DLY,
	AC_TBL_FILT_CORNERS,	/* clean-room spec 06 §3.6 step 7 */
	AC_TBL_TIA_CORNERS,
	AC_TBL_RX2TX_CMD,	/* clean-room spec 06 §3.6 step 8 */
	AC_TBL_TX2RX_CMD,	/* clean-room spec 06 §3.6 step 9 */
	AC_TBL_SPATIAL,		/* clean-room spec 06 §4.3 */
	AC_TBL_RADIO_PREF,	/* clean-room spec 07 §4.1 */
	AC_TBL_CHAN_TUNE,	/* clean-room spec 08 §3.1 */
	AC_TBL_RX_RESAMP,	/* clean-room spec 09 §3.1 */
	AC_TBL_TX_RESAMP,	/* clean-room spec 09 §3.2 */
	AC_TBL_TSSI_REF,	/* clean-room spec 09 §3.3 */
	AC_TBL_TXGAIN_2G,	/* clean-room spec 09 §3.6 */
	AC_TBL_TXGAIN_5G,
	AC_TBL_BW20_030,	/* clean-room spec 09 §3.7, suffix = offset in table 7 */
	AC_TBL_BW20_0A0,
	AC_TBL_BW20_040,
	AC_TBL_BW20_0B0,
	AC_TBL_BW20_050,
	AC_TBL_BW20_0C0,
	AC_TBL_FEM,		/* clean-room spec 09 §3.8, femctrl 3 variant 2 */
	AC_TBL_RX_FILT,		/* clean-room spec 09 §3.5, 25 §3.3, 44 §4.1: 3 x 20 words */
	AC_TBL_CCK_FILT,	/* clean-room spec 09 §3.4, 44 §4.2: 2 x 10 words */
	AC_TBL_NUM
};

/* Receive tables, also extracted by a1470-fwcutter (clean-room spec 12 §4, J4) */
enum brcms_ac_rxtbl {
	AC_RXT_LNA1_2G,		/* clean-room spec 12 §4.1 */
	AC_RXT_LNA1_5G,
	AC_RXT_LNA2_2G,
	AC_RXT_LNA2_5G,
	AC_RXT_MIXTIA_2G,	/* §4.2 */
	AC_RXT_MIXTIA_5G,
	AC_RXT_MIXTIA_IDX_2G,
	AC_RXT_MIXTIA_IDX_5G,
	AC_RXT_LNA1_LIMITS,	/* §4.3 */
	AC_RXT_LNA2_LIMITS,
	AC_RXT_CAPS_2G,		/* §4.4 */
	AC_RXT_CAPS_5G,
	AC_RXT_NB_LEVELS,	/* §4.5 */
	AC_RXT_NB_RANGE,
	AC_RXT_NB_RADIO,
	AC_RXT_WB_LOWMID,	/* §4.6 */
	AC_RXT_WB_HIGH_2G,
	AC_RXT_WB_HIGH_5G,
	AC_RXT_CRS_MIN_20,	/* §4.7 */
	AC_RXT_NUM
};

/*
 * Tables of the wide channels (clean-room spec 25 §3.4, §3.5), extracted by
 * a1470-fwcutter format 4. Optional: a missing one makes the driver refuse
 * the width (project decision, J7), never fall back on the 20 MHz table.
 * Entries up to AC_WT_N40 serve 40 MHz, the others 80 MHz.
 */
enum brcms_ac_wtbl {
	AC_WT_LNA1_5G_40,	/* clean-room spec 12 §4.1, 40 MHz */
	AC_WT_CRS_MIN_40,	/* clean-room spec 12 §4.7, 40 MHz */
	AC_WT_N40,
	AC_WT_LNA1_5G_80 = AC_WT_N40,	/* clean-room spec 12 §4.1, 80 MHz */
	AC_WT_CRS_MIN_80,	/* clean-room spec 12 §4.7, 80 MHz */
	AC_WT_BW80_030,		/* clean-room spec 25 §3.4, suffix = offset in table 7 */
	AC_WT_BW80_0A0,
	AC_WT_BW80_040,
	AC_WT_BW80_0B0,
	AC_WT_BW80_050,
	AC_WT_BW80_0C0,
	AC_WT_NUM
};

/* PHY table written in 80 MHz only (clean-room spec 25 §2.2 point 6), 48-bit entries */
#define ACPHY_TBL_14		0x14

#define AC_NSTAGE		6	/* RX gain stages (clean-room spec 12 §2.2) */
#define AC_STAGE_MAX		10	/* entries of the largest stage */

/*
 * Receive ring of FIFO 0 (clean-room spec 11 §3.2); sizes are host choices. J9 pass 21:
 * AC_RX_NDESC bounds the arrays per slot; the ring in use has rx_n slots,
 * AC_RX_NSTD unless ac_rx_ring asks for the double one.
 */
#define AC_RX_NDESC		128
#define AC_RX_NSTD		64
#define AC_RX_BUFSZ		2048
#define AC_RX_HWOFF		40	/* header and DMA receive offset */
#define AC_RX_NBSS		32	/* distinct transmitters kept for the log */

/*
 * J9 pass 5: measure of the receive path (ac_rx_prof), since the last
 * J9-P5 line (or the last read of a1470/rxprof). Times in ns.
 */
struct brcms_ac_rxp {
	u64 turn_ns, turn_max;		/* interrupt thread, whole turn */
	u64 drain_ns;			/* frames taken and handed over */
	u64 mac_ns;			/* inside mac80211 (ac_rx_prof = 2) */
	u64 txs_ns;			/* transmit statuses (MI_TFS) */
	u64 poll_ns, poll_max;		/* NAPI poll */
	u32 turns, turns_rx, turns_txs;	/* thread turns; with MI_DMAINT, MI_TFS */
	u32 polls, polls_full;		/* NAPI polls; that used the whole budget */
	u32 lots, bufs, frames;		/* lots of AC_RX_BOUND, buffers, to mac80211 */
	u32 nomem, recycled;		/* ac_rx_zc = 2: no fresh skb; buffer reposted */
	/* J9 pass 6b: marked buffers through the A-MSDU code (ac_amsdu_rx) */
	u64 amsdu_ns;			/* time inside brcms_ac_amsdu_piece */
	u64 amsdu_mac_ns;		/* of which inside mac80211 (prof 2) */
	u32 amsdu_pieces, amsdu_n;	/* pieces; complete A-MSDUs */
	/*
	 * J9 pass 13, part B: reads of registers of the core by the receive
	 * path, counted whatever ac_rx_prof (J9-39-R line): hard handler
	 * (macintstatus, read-back of macintmask), thread (second read of
	 * macintstatus), FIFO error statuses (6 per turn with MI_DMAINT),
	 * status of the ring (current descriptor), TSF (2 per read), end of a
	 * NAPI poll (status of the ring).
	 */
	u32 rd_isr, rd_thread, rd_fifo, rd_curr, rd_tsf, rd_pend;
	u64 t0;				/* ktime of the last reset */
};

/*
 * J9 pass 15: receive pool (ac_rx_zc = 3, ac_rxpool.c, rules in
 * ac_rxlenx.h): a page of a page_pool on each slot, cleaned to the memory
 * at each entry into the ring. Counters since the start of the radio.
 */
struct page_pool;
struct brcms_ac_rxpool {
	struct page_pool *pp;		/* NULL when off */
	u16 hr;				/* zone offset in the page */
	struct page *pg[AC_RX_NDESC];	/* page of each slot, or NULL */
	u8 *va[AC_RX_NDESC];		/* its zone */
	dma_addr_t pa[AC_RX_NDESC];
	u32 entries;			/* pages into the ring, cleaned */
	u32 inplace;			/* pages posted again, nothing written */
	u32 up;				/* pages up to mac80211 (A-MSDU too) */
	u32 kept_short, kept_mon;	/* frames copied, page left on the slot */
	u32 nobuild;			/* build_skb failed: frame copied */
	u32 nomem, low, maperr;		/* no page: the coherent ring instead */
	u32 ring;			/* posts of the coherent ring */
	u32 flushed;			/* pages given back by a flush */
	u32 timed;			/* entries timed (1 in 16, all with prof) */
	u64 clean_ns;			/* zero and clean of the timed entries */
	u64 lines;			/* L1 lines cleaned (and the L2 range) */
	/*
	 * J9 pass 23, ac_rx_zc = 4: the body of each frame as a fragment of
	 * its page, the headers copied into a short head; a page is cleaned
	 * once, when the pool takes it from the system (init_callback), and
	 * enters the ring again with nothing written when it comes back.
	 */
	bool frag;			/* ac_rx_zc = 4 */
	u8 asnew;			/* AC_RXPOOL_ASNEW_*: every entry cleaned */
	u32 fresh;			/* pages taken from the system, cleaned */
	u64 fresh_ns;			/* their zero and clean, each timed */
	u32 rec_timed;			/* entries without a page from the system */
	u64 rec_ns;			/* their time (alloc and header read) */
	u32 asnew_n;			/* entries cleaned as new (asnew set) */
	u32 frags, frags_sub;		/* up as a fragment; of which subframes */
	u64 head_bytes;			/* copied into the heads */
	u32 nohead;			/* no head allocated: frame copied */
	u32 why[AC_RXFRAGX_N];		/* [AC_RXFRAGX_FRAG] unused: frags */
	u32 head_up;			/* page up as a head: asnew set */
};

/* J9 pass 23: why every entry of the session is cleaned as a new page */
#define AC_RXPOOL_ASNEW_NONE	0
#define AC_RXPOOL_ASNEW_COUNT	1	/* pages from the system not all seen */
#define AC_RXPOOL_ASNEW_HEAD	2	/* a pool page went up as a head */

/* J9 pass 13, part A: checksum marking on receive (ac_rx_csum) */
struct brcms_ac_rxcsum {
	u32 why[AC_CSUMX_N];		/* [AC_CSUMX_MARK]: frames marked */
	u32 v6;				/* of which IPv6 */
	u32 handed;			/* frames to mac80211, judged or not */
	bool logged;			/* first mark logged */
};

/*
 * J9 pass 10: probe of the RX DMA coherence (ac_dmaprobe.c), settings of the
 * session (ac_dma_probe*), probe slots of the ring and counters by mode
 * (index 1 to 3). mode 0: off, nothing on the ring.
 */
struct brcms_ac_probe {
	u8 mode;			/* AC_PROBEX_OFF to AC_PROBEX_ALL */
	u8 every;			/* one slot of the ring in every */
	bool inv;			/* second judge after an invalidation */
	bool low;			/* memory below 0x80000000 (J9 pass 12) */
	unsigned int bad_logged;
	struct brcms_ac_probex_book book;
	struct brcms_ac_probex_cnt c[AC_PROBEX_NMODE];
};

/*
 * J9 pass 11, part B (ac_rxhi.c): reception into pages of high memory. A
 * slot of the ring holds a page (pg) or the ordinary coherent buffer (pg
 * NULL). A page lent to the stack as the fragment of an skb is kept in the
 * pool, with the range lent, until the stack lets it go.
 */
#define AC_RXHI_POOL		256

struct brcms_ac_rxhi_slot {
	struct page *pg;
	dma_addr_t pa;
	u16 cookie;		/* guard: pattern of this post */
	bool guard;		/* the pattern was put for the content guard */
};

struct brcms_ac_rxhi_rec {
	struct page *pg;
	u16 off, len;		/* bytes of the page lent to the stack */
};

struct brcms_ac_rxhi {
	bool on;		/* ac_rx_hi at the start of the radio */
	bool closed;		/* the guard saw a wrong frame: current path */
	u8 clean;		/* ac_rx_hi_clean */
	u16 every;		/* guard: one post in every, 0 = no guard */
	u16 cookie;
	u32 posts;
	unsigned int held;	/* slots holding a page */
	unsigned int ph, pn;	/* pool: head, count */
	unsigned int bad_logged;
	struct brcms_ac_rxhi_slot s[AC_RX_NDESC];
	struct brcms_ac_rxhi_rec pool[AC_RXHI_POOL];
	/* counters, cleared at each start */
	u32 frag, copied, small, nodata, amsdu, nodec, other, after_close;
	u32 down, gaps;
	u32 fresh, recycled, busy, evicted, refused, nomem, maperr;
	u32 own;		/* page references held (ring and pool) */
	u32 taken, released;	/* pages allocated; references dropped */
	u32 given;		/* pages lent to the stack */
	u32 mapped, unmapped;
	u32 lines_fresh, lines_lent, lines_zero;	/* lines cleaned */
	u32 guard_posted, guard_right, guard_bad, guard_other, guard_skip;
	u64 clean_ns;		/* time in the cleans (ac_rx_prof) */
	u64 pa_min, pa_max;
};

/*
 * J9 pass 12, part B (ac_coh.c): the coherent path, for a kernel whose whole
 * memory is at the native address of the RAM. Receive buffers are skbs of
 * the system on the ring (as ac_rx_zc = 2) with no cache operation at the
 * read; transmit frames are mapped with no clean of their body. A slot of
 * the ring posted under its rules has slot[i] set; guard[i]: its buffer got
 * the pattern of the content guard (cookie[i]).
 */
struct brcms_ac_coh {
	bool on;		/* reception asked and started this session */
	bool rx;		/* reception: posts under the coherent rules */
	bool tx;		/* transmission: bodies mapped without a clean */
	bool closed;		/* the guard (or a low buffer) closed reception */
	u8 clean;		/* ac_dma_coh_clean: 0 none, 1 L1 only, 2 L1 and L2 */
	u16 every;		/* guard: one post in every, 0 = none */
	u16 cookie;
	u32 posts;
	unsigned int held;	/* slots with slot[i] set */
	unsigned int gheld;	/* slots with guard[i] set */
	unsigned int bad_logged;
	bool slot[AC_RX_NDESC];
	bool guard[AC_RX_NDESC];
	u16 gcookie[AC_RX_NDESC];
	/* counters, cleared at each start */
	u32 fresh, recycled, nomem, maperr, low;
	u32 route[AC_COHX_NROUTE];	/* frames by route (brcms_ac_cohx_route) */
	u32 after_close;		/* frames of slots posted before the close */
	u32 mapped, unmapped;
	u32 lines_fresh, lines_zero, lines_guard;
	u64 clean_ns;			/* time in the cleans (ac_rx_prof) */
	u32 headroom_min, headroom_max;	/* before the receive header */
	u32 g_posted, g_right, g_bad, g_other, g_skip;
	u32 tx_frames, tx_lines, tx_low, tx_kept;
	u64 tx_ns;			/* time in the header cleans (ac_rx_prof) */
	u64 pa_min, pa_max;
};

/* J9 pass 11, part A: counters of one mode of the transmit probe */
struct brcms_ac_txprobe_cnt {
	u32 chosen;		/* frames chosen for this mode, page ready */
	u32 icmp;		/* of them, ICMP echoes */
	u64 bytes;		/* their bodies */
	u32 done;		/* given back at their status, or flushed */
	u32 one_desc;		/* one descriptor left in the ring: sent whole */
	u32 dropped;		/* frame refused after the page was ready */
	u32 refused, nomem, maperr;	/* page not in the wanted memory; none */
	u32 taken, returned;	/* pages allocated and freed */
	u32 mapped, unmapped;	/* DMA mappings made and undone */
	u64 pa_min, pa_max;
};

/* J9 pass 11, part A: transmit probe of the session (ac_dma_txprobe*) */
struct brcms_ac_txprobe {
	spinlock_t lock;	/* counters: xmit runs on any CPU */
	u8 mode;		/* AC_PROBEX_OFF to AC_PROBEX_ALL */
	u8 sel;			/* 0 data frames, 1 ICMP echoes only */
	u16 every;		/* one selected frame out of every */
	u32 seen;		/* frames that could be chosen */
	u32 count;		/* probe frames, for the turn of mode 4 */
	u32 not_clear, eapol, too_short, no_split;	/* frames passed over */
	u16 cookie;
	unsigned int logged;
	struct brcms_ac_txprobe_cnt c[AC_PROBEX_ALL];	/* index 1 to 3 */
};

/*
 * J9 pass 7: measure of the transmit path (ac_tx_prof), since the last
 * J9-P7 line (or the last read of a1470/txprof). Times in ns. The xmit
 * fields are written by ac_op_tx without a lock (one unit off possible);
 * the lock and ring fields under txlock; the status fields by the
 * interrupt thread only.
 */
struct brcms_ac_txp {
	u64 xmit_ns, xmit_max;		/* brcms_ac_xmit, whole */
	u64 lock_ns;			/* waits for txlock, when contended */
	u64 txs_ns, txs_max;		/* brcms_ac_txstatus, whole turn */
	u64 up_ns;			/* frames given back to mac80211 */
	u32 xmit;			/* frames through ac_op_tx */
	u32 lock_x, lock_xw;		/* txlock taken by xmit; after a wait */
	u32 lock_s, lock_sw;		/* taken by the status path; after a wait */
	u32 turns, statuses, frames, reads, bad;
	u32 stops, wakes, ring_full;
	u64 t0;				/* ktime of the last reset */
};

/*
 * J9 pass 7, clean-room spec 38 §3.10 to §3.12: A-MSDU in transmission (ac_txp.c).
 * Decisions of can_aggregate_in_amsdu run under the fq lock of mac80211
 * (one at a time); posted counts under txlock; status counts in the
 * interrupt thread.
 */
struct brcms_ac_atx {
	u8 mode;			/* ac_amsdu_tx at the registration */
	bool on;			/* counts: ac_amsdu_tx or ac_amsdu_drv */
	u32 yes, no_n, no_len, no_small, no_peer, no_prot;
	u32 posted, sub[3], max_len, core_key, plain;	/* sub: 2, 3, 4 or more */
	u32 st[2], st_ack[2], st_tries[2];		/* alone: A-MSDU, other */
	u32 ag[2], ag_ack[2];				/* in aggregates */
	u32 logged, st_logged;
};

struct brcms_ac_bss {
	u8 addr[6];
	u8 ssid_len;
	char ssid[33];
	u8 ds_chan;
	u32 n;
	s8 rssi;
	s8 rxpwr[3];
};

/* One row of the catalogue, as found in acphy-init-tables.bin */
struct brcms_ac_init_row {
	u16 id;
	u16 offset;
	u8 width;		/* bits: 8, 16 or 32 */
	u16 n;
	const u8 *data;		/* n entries, little-endian */
};

#define AC_INIT_ROWS		23
#define AC_CHAN_TUNE_WORDS	58	/* words of one channel entry (clean-room spec 08 §3.1) */

/*
 * Transmit rings (clean-room spec 15 §3.2); sizes are host choices. J9 pass 16: 256
 * descriptors, the page the rings always had (the original driver: 2 048,
 * clean-room spec 39 §3.1); frames in flight bounded by ac_tx_depth (ac_txpushx.h),
 * whose default keeps the 62 of the rings of 64.
 */
#define AC_TX_NFIFOS		6
#define AC_TX_NDESC		256
#define AC_TX_BUFSZ		512	/* J5 test buffers, one per descriptor */
#define AC_TX_HDR_ROOM		(4 + 124)	/* prefix and header (clean-room spec 15 §3.3) */

/* mac80211 queue (0 VO .. 3 BK) <-> FIFO (0 BK .. 3 VO), clean-room spec 17 §3.8 */
#define AC_Q2FIFO(q)		(3 - (q))
#define AC_FIFO2Q(f)		(3 - (f))

/*
 * Epoch of one FIFO and memory of the last frame posted to it (clean-room spec 20
 * §3.4): two frames of a FIFO travel in the same aggregate only if their
 * epoch bit is equal.
 */
struct brcms_ac_epoch {
	bool used;		/* the FIFO has carried an aggregatable frame */
	u8 epoch;		/* 0 or 1, bit 1 of byte 2 of the prefix */
	bool agg;		/* last frame posted was aggregatable (HT) */
	u8 tid;
	u8 ra[6];
	u16 pc0, pc1;		/* PHY control words 0 and 1, main block */
	u8 plcp0, plcp3;	/* PLCP bytes 0 and 3, main block */
};

/*
 * J9 pass 11, part A (ac_txprobe.c): the body of a probe frame, in a page of
 * its own behind a second descriptor. Kept on the first descriptor of the
 * frame (pg != NULL: the frame takes two descriptors) until its status.
 */
struct brcms_ac_txprobe_slot {
	struct page *pg;
	dma_addr_t pa;		/* bus address of the body */
	u16 hlen;		/* first segment: prefix, header, 802.11, IV */
	u16 blen;		/* body, second segment */
	u16 zone;		/* bytes of the page mapped (pattern) */
	u8 mode;		/* AC_PROBEX_WITNESS, _HIGH or _LOW */
};

/*
 * J9 pass 16: what the driver remembers of a posted frame for the counts
 * of the close of an aggregate (ac_txpush.c): its run (aggregatable frames
 * of one epoch in a row; any other frame is a run of its own), whether it
 * was aggregatable, and when it was posted (ns, low 32 bits, only with
 * ac_agg_stat).
 */
struct brcms_ac_txmeta {
	u32 t;
	u16 run;
	u8 agg;
	u16 air;	/* J9 pass 17: estimated airtime, us (ac_tx_airtime) */
	/*
	 * J9 pass 17b: an A-MSDU of the driver without copy takes nseg
	 * descriptors from its first slot (0 or 1: one); slen is the length
	 * mapped on each slot after the first.
	 */
	u8 nseg;
	u16 slen;
	/*
	 * J9 pass 27: the frame of a first slot with nseg > 1 is a frame of
	 * mac80211 posted on its frag_list (nothing to put back at the
	 * status), not an A-MSDU of the driver.
	 */
	u8 fl;
	/*
	 * J9 pass 19, part B: entry of the frames in flight of its session in
	 * the table of its ring (AC_TXPX_FLT_NONE: not counted).
	 */
	u8 flt;
};

/*
 * One transmit ring under mac80211 (clean-room spec 15 §3.4, clean-room spec 15b §3.6). J9 pass
 * 16: the per-slot arrays have AC_TX_NDESC entries, allocated with the
 * rings (brcms_ac_tx_alloc), so that the rings of 256 do not grow the
 * hardware structure of mac80211.
 */
struct brcms_ac_txq {
	struct brcms_ac_txprobe_slot *tp;	/* J9 pass 11 */
	struct sk_buff **skb;
	dma_addr_t *pa;
	bool *sess;		/* frame of a session sent alone (clean-room spec 20 §3.9) */
	struct brcms_ac_txmeta *mt;	/* J9 pass 16 */
	unsigned int in, out;	/* oldest posted, first free */
	u16 pending;		/* frames in the ring (15b §3.6) */
	u16 seq;		/* frame ID counter (15 §4.1) */
	bool stopped;		/* mac80211 queue stopped by us */
	bool last_sess;		/* sess[] of the last frame taken (txlock) */
	struct brcms_ac_epoch ep;	/* clean-room spec 20 §3.4 */
	/* J9 pass 16, under txlock */
	u16 run;		/* run counter of the FIFO */
	u16 open_runs;		/* runs with a frame still in the ring */
	u16 last_slot;		/* slot of the last frame taken */
	bool kick;		/* frames posted, end pointer not written yet */
	u16 unkicked;		/* how many */
	u32 air;		/* J9 pass 17: estimated airtime in the ring, us */
	u32 agg16;		/* J9 pass 17b: aggregate size, 1/16 frame, average */
	/* J9 pass 19, part B (ac_tx_lot): frames in flight by session, txlock */
	struct brcms_ac_txpx_flt flt[AC_TXPX_FLT_N];
};

/*
 * Private part of a station of mac80211 (drv_priv): power save (clean-room spec 19
 * §3.8, §3.9) and transmit aggregation sessions (clean-room spec 20 §3.2). The
 * session fields are changed under txlock.
 */
struct brcms_ac_sta {
	bool asleep;
	u8 tid_on;		/* TX sessions operational, by TID */
	u8 seq_ok;		/* next_seq known, by TID */
	u8 win[8];		/* window of each session, 1 to 64 */
	u16 next_seq[8];	/* sequence number after the last frame posted */
	/*
	 * J9 pass 4 (clean-room spec 37 §3.5): beamforming link of the peer plus one,
	 * established on the transmit side (step 4); 0 = none. Written under
	 * the mutex, read by the TX path.
	 */
	u8 bf_link1;
	/*
	 * J9 pass 17 (ac_txamsdu.c): A-MSDU allowed by the ADDBA response of
	 * the peer, by TID (txlock); sequence numbers of mac80211 absorbed by
	 * the A-MSDUs of the driver, by TID, modulo 4 096 (written by the
	 * round of the push, read by every post): the peer sees number - skip.
	 */
	u8 amsdu_ok;
	u16 sn_skip[8];
	/*
	 * J9 pass 19, part B (ac_tx_lot): the wait of the session for a whole
	 * lot, by TID 0 to 7 (J9 pass 20: 64-bit times and the generation of
	 * the rule, ac_txpushx.h); written by the round of the push only.
	 */
	struct brcms_ac_txpx_lotmark lot_m[8];
	/*
	 * J9 pass 28 (ac_rxf.c, ac_rx_fast): the reordering window of each
	 * receive session, by TID (RCU; set at RX_START, cleared at RX_STOP);
	 * gone: sta_pre_rcu_remove passed, nothing more is done for it.
	 */
	struct brcms_ac_rxf_tid __rcu *rxf[8];
	bool gone;
};

/*
 * J9 pass 16: why the epoch of a FIFO flipped (clean-room spec 20 §3.4), first cause
 * that holds, in the order of rule 1; rule 2 by the kind of the frame.
 */
enum brcms_ac_flip {
	AC_FLIP_PROBE,		/* rule 1: rate probe of minstrel */
	AC_FLIP_PEER,		/* rule 1: other peer or TID */
	AC_FLIP_FIRST,		/* rule 1: previous frame not aggregatable */
	AC_FLIP_RATE,		/* rule 1: PHY words or PLCP bytes 0, 3 */
	AC_FLIP_HOLE,		/* rule 1: hole in the numbering */
	AC_FLIP_BAR,		/* rule 2: block ack request */
	AC_FLIP_ALONE,		/* rule 2: frame of a session sent alone */
	AC_FLIP_OTHER,		/* rule 2: any other frame */
	AC_FLIP_N
};

/*
 * J9 pass 16 (ac_txpush.c): transmit push of the driver (ac_tx_push), and
 * the counts of the aggregates in transmission (ac_agg_stat). The push
 * counts are written by the one round running (push.lock), the post counts
 * under txlock, the status counts by the status path; read without a lock
 * for the J9-P16 lines (a unit off is possible).
 */
struct brcms_ac_push_cnt {
	/* push */
	u32 wakes, missed, reruns, rounds, frames, kicks, kicks_n;
	u32 per_round[8];		/* frames per round, bins of 8 */
	u32 end_empty, end_aql, end_stop;	/* why a queue was left */
	u32 burst;			/* frames posted with bit 10 */
	u64 xmit_ns;			/* with ac_tx_prof */
	/* at the post of an aggregatable frame (ac_agg_stat) */
	u32 posts;
	u32 ring[8];			/* descriptors in use before it */
	u32 runs[5];			/* runs in the ring: 0, 1, 2, 3, 4+ */
	u32 backlog[8];			/* frames left in the mac80211 queue */
	u64 aql_sum;			/* AQL pending airtime of the queue, us */
	u32 aql_max;
	/* at the status of an aggregate (ac_agg_stat) */
	u32 aggs, agg_frames;
	u32 close[7];			/* AC_TXPX_CL_* */
	u32 close_n[7];			/* frames of those aggregates */
	u64 age_sum;			/* post of the first frame to status, us */
	u32 age_max;
	u32 flips_by[AC_FLIP_N];	/* always counted */
	u64 t0;				/* ktime of the last reset */
	/*
	 * J9 pass 17, with ac_agg_stat. At the post of a QoS data frame to
	 * one peer on FIFOs 0 to 3: subframes (1, 2, 3, 4 or more), who
	 * formed the A-MSDU, bytes of the MPDU (bins of
	 * brcms_ac_txpx_bin_mpdu). At the status of an aggregate: its bytes
	 * by cause, its bytes in bins, latency from the interrupt of the
	 * status, and for "other" when the frame behind it was posted.
	 */
	u32 m_posts, m_sub[4], m_by_mac, m_by_drv;
	u64 m_bytes;
	u32 m_bin[5];
	u64 close_b[7];			/* bytes of the aggregates, by cause */
	u32 agg_bin[6];
	u32 irq_n;
	u64 irq_lat_sum;		/* interrupt to status processing, us */
	u32 irq_lat_max;
	u32 other_gap[5];		/* brcms_ac_txpx_bin_gap */
	/* ac_tx_airtime: stops of a queue by the airtime bound */
	u32 air_stops;
	u32 air_max;			/* most airtime seen in one ring, us */
	/*
	 * J9 pass 17b, with ac_agg_stat: checksum state (skb->ip_summed:
	 * none, unnecessary, complete, partial) of each MSDU of a QoS data
	 * frame posted on FIFOs 0 to 3, as it reaches the driver; MPDUs
	 * posted on several descriptors, and those descriptors.
	 */
	u32 m_cs[4];
	u32 m_zc, m_zc_desc;
	/*
	 * J9 pass 18, part A, with ac_agg_stat: aggregates closed "other" in
	 * bins of brcms_ac_txpx_bin_64k; of those, the ones the subframe
	 * behind would have taken past 65 535 bytes, and among them the ones
	 * within 65 535 bytes themselves; aggregates above 65 535 bytes, by
	 * cause.
	 */
	u32 o64[5];
	u32 o_next64, o_next64_in;
	u32 big_by[7];
	/*
	 * J9 pass 18, part B, always: stops of a data queue (depth or airtime);
	 * wakes of a mac80211 queue at a status, at the end of a status pass
	 * (ac_tx_wake_batch; skipped when stopped again in between), at a hold
	 * release, of all queues (warm restart); rounds asked by a status pass
	 * (ac_tx_nostop); status passes that woke two queues or more. With
	 * ac_agg_stat: calls of .wake_tx_queue, and those that found the ring
	 * of their queue at its depth.
	 */
	u32 q_stops, wk_status, wk_pass, wk_skip, wk_hold, wk_all, wk_round;
	u32 pass_multi;
	u32 wtq, wtq_full;
	/*
	 * J9 pass 19, part B (ac_tx_lot), by the round: visits of a session
	 * under the lot rule; deposits with nothing in flight, of a whole lot,
	 * of an incomplete lot after ac_tx_lot_us, and their frames; waits
	 * (backlog short of a lot, ring short of room for one), the longest
	 * wait seen, us; frames posted outside the table (full); fires of the
	 * timer; rounds asked by a status pass for a waiting queue.
	 */
	u32 lot_visits, lot_now, lot_now_f, lot_full, lot_full_f;
	u32 lot_forced, lot_forced_f, lot_wait, lot_wait_room, lot_wait_max;
	u32 lot_untracked, lot_timer, lot_st;
	/*
	 * J9 pass 20: marks dropped as left from another generation of the
	 * rule; sessions found waiting without a visit beyond the bound, and
	 * the longest such gap, us; rounds of a waiting queue that visited no
	 * session under the rule and kept the mark of the queue (AQL,
	 * airtime deficit); marks cleared at a visit outside the rule.
	 */
	u32 lot_gen_drop, lot_gap, lot_gap_max, lot_keep, lot_out;
	/*
	 * J9 pass 22 (ac_tx_push 2 and 3): queueings of the work of the round
	 * accepted, by the CPU they were queued on (mode 3: the target; mode
	 * 2, and the fallback of mode 3: the current CPU), and of those the
	 * ones on another CPU than the caller (an IPI); refused because the
	 * work was already pending; mode 3 without a usable target (queued on
	 * the current CPU). Runs of the work and rounds, by the CPU they ran
	 * on; runs of mode 3 on another CPU than the last target. The queueing
	 * counts are written from several contexts without a lock (a unit off
	 * is possible), the run counts by the work (one at a time).
	 */
	u32 wq_ok[AC_TXPX_NCPU], wq_remote, wq_busy, wq_fallback;
	u32 run_on[AC_TXPX_NCPU], round_on[AC_TXPX_NCPU], run_off;
};

struct brcms_ac_push {
	u8 mode;			/* ac_tx_push at the registration */
	spinlock_t lock;		/* one round at a time (trylock) */
	unsigned long req;		/* bit q: queue q asked (wake_tx_queue) */
	struct work_struct work;	/* mode 2, on system_bh_wq */
	struct brcms_ac_push_cnt c;	/* cleared at each start */
	u32 tfs_t;			/* J9 pass 17: last MI_TFS, ns, low bits */
	/*
	 * J9 pass 17, ac_tx_push=0 with ac_amsdu_drv: CPU + 1 running the
	 * handler of mac80211 under lock (0: none); its .tx calls feed the
	 * A-MSDUs of the driver.
	 */
	int owner;
	/*
	 * J9 pass 18, part B. nostop (ac_tx_nostop, with ac_tx_push 1 or 2,
	 * fixed at the registration): the data queues of mac80211 are never
	 * stopped for a full ring; the round leaves a queue whose ring is at
	 * its depth, and the status pass that frees room asks a new round.
	 * Masks of the status pass (interrupt thread only): FIFOs to wake at
	 * its end (ac_tx_wake_batch), queues to ask a round for (nostop).
	 */
	bool nostop;
	u8 txw_pend, txw_round;
	/*
	 * J9 pass 19, part B (ac_tx_lot): queues with a session waiting for a
	 * lot at the end of their last round (written by the round, read by
	 * the status pass and the timer); timer of ac_tx_lot_us that asks a
	 * round for them.
	 */
	u8 lot_held;
	struct hrtimer lot_timer;
	/*
	 * J9 pass 20, written by the round under lock: generation of the lot
	 * rule (changed when the mode read by a round differs from the last
	 * one, and at each stop); rounds left of a queue that keeps its mark
	 * though no session under the rule was visited.
	 */
	u16 lot_gen;
	u32 lot_mode_last;
	u8 lot_keep[IEEE80211_NUM_ACS];
	/*
	 * J9 pass 22, mode 3: CPU the work was last queued on (-1: the current
	 * one, mode 2 or fallback), and the CPU read from the interrupt at that
	 * queueing (-1: unknown); for the counts and the lines only.
	 */
	int tgt, irq_cpu;
};

/*
 * J9 pass 19, part A (ac_agghw.c, ac_agg_hw): what the aggregator of the
 * core sees (clean-room spec 41 §1). Read only: 0x522 and 0x548 (queue the microcode
 * selected last; never written by the host, MAC running), 0x55E, 0x820,
 * and the histograms of the microcode in the shared memory (§4). Counts at
 * each aggregate status and at one post of 64 (txlock); differences of
 * the histograms at each statistics period (mutex).
 */
struct brcms_ac_agghw_cnt {
	u32 st_n, st_other;		/* statuses; another queue selected */
	u32 st_q[6], st_ring[6];	/* brcms_ac_txpx_bin_hwq */
	u64 st_q_sum, st_ring_sum;
	u32 st_dma, st_empty;		/* 0x55E bit of the queue; 0x522 bit 10 */
	u32 code_n[8], code_sub[8];	/* 0x820 bits 15:13, bits 6:0 */
	u32 code_eq;			/* 0x820 bits 6:0 = the status count */
	u32 code_by_cause[7][8];	/* with ac_agg_stat: our cause, 0x820 code */
	u32 post_n, post_other;
	u32 post_q[6], post_ring[6];
	u64 post_q_sum, post_ring_sum;
	u32 post_dma;
	u64 t0;
};

struct brcms_ac_agghw {
	struct brcms_ac_agghw_cnt c;
	u32 post_k;			/* posts seen, 1 in 64 sampled */
	bool base;			/* a snapshot of the histograms is held */
	u16 h_code[8], h_size[64], h_burst[8], h_054;
	u64 h_t;
	/* read back at the core init, after each queue was set (clean-room spec 15 §3.1) */
	u16 init_q[7][6];		/* 0x548 0x54a 0x54c 0x520 0x54e 0x550 */
	bool init_ok;
};

/*
 * J9 pass 17 (ac_txamsdu.c): A-MSDUs formed by the driver (ac_amsdu_drv).
 * One A-MSDU at most is held open per data FIFO, by the round of the push
 * (push.lock); the MSDUs joined to it hang on skb->next of its first one
 * until its status. Counts read without a lock for the line.
 */
struct brcms_ac_adrv_open {
	struct sk_buff *head;		/* first MSDU, becomes the A-MSDU */
	struct sk_buff *last;		/* last MSDU joined (chain on ->next) */
	struct ieee80211_txq *txq;	/* its queue: peer and TID */
	struct ieee80211_key_conf *key;
	u8 tid;
	bool conv;			/* head turned into an A-MSDU */
	u16 hl;				/* 802.11 header plus CCMP header */
	u32 n, len, maxn, lim;		/* brcms_ac_txpx_open */
	u32 t;				/* ktime of the opening, ns, low bits */
};

struct brcms_ac_adrv_cnt {
	u32 opened, posted, single, sub[3];	/* sub: 2, 3, 4 or more */
	u64 msdus, bytes;			/* joined MSDUs, A-MSDU bytes */
	u32 cl_full, cl_other, cl_not, cl_end, cl_age, cl_sess;
	u32 held;				/* kept open at a round end */
	u32 kicks;				/* rounds asked by a status */
	u32 no_mem, dropped, given_back, gb_acked;
	u32 not_vht, not_sess, not_amsdu_ok, small, prot, other;
	u32 sn_rewritten;
	/*
	 * J9 pass 17b: A-MSDUs posted without copy (one descriptor per
	 * subframe) or copied; why copied: too many subframes for
	 * ac_amsdu_drv_zc, an MSDU whose headers cannot carry its subframe
	 * header (headroom, shared header, short header); copies that had to
	 * grow the buffer; first MSDUs whose headers had to be moved to a
	 * new buffer; refused for want of descriptors; mappings failed.
	 */
	u32 zc, flat, flat_n, flat_msdu, flat_grow, head_grow, zc_nofit;
	u32 zc_map;
	u64 t0;
};

struct brcms_ac_adrv {
	u8 mode;			/* ac_amsdu_drv at the registration */
	unsigned long open_mask;	/* bit f: FIFO f holds an open A-MSDU */
	struct brcms_ac_adrv_open o[4];	/* FIFOs 0 to 3 */
	struct brcms_ac_adrv_cnt c;
};

/*
 * J9 pass 27 (ac_txfl.c): frames of mac80211 with a frag_list (its
 * A-MSDUs, IEEE80211_HW_TX_FRAG_LIST) posted one descriptor per buffer.
 * Counters of a statistics period, written without a lock from the posting
 * contexts (one unit of error possible, as the other counters).
 */
struct brcms_ac_txfl_cnt {
	u32 zc;				/* posted on their segments */
	u32 bin[AC_TXFLX_NBIN];		/* of which 2, 3, 4, 5+ segments */
	u64 desc;			/* descriptors they took */
	u64 bytes;			/* their bytes (skb->len) */
	u32 why[AC_TXFLX_N];		/* made linear by cause (OK unused) */
	u32 no_mem;			/* made linear: no memory, refused */
	u32 map_fail;			/* a mapping failed: refused */
	u32 lin;			/* frames posted linear, one descriptor */
	u32 lin_fl;			/* of which made linear here */
	u64 t0;
};

struct brcms_ac_txfl {
	bool on;		/* ac_tx_fraglist at the registration */
	struct brcms_ac_txfl_cnt c;
};

/* Aggregation counters, cleared at each start (clean-room spec 20 §6) */
struct brcms_ac_agg_st {
	u32 tx_agg, tx_solo, flips;	/* frames posted: aggregatable, alone */
	u32 st, st_frames, st_acked, st_lost, st_short, st_nob6, st_big;
	u32 hist[7];		/* statuses by n: 1, 2-4, 5-8, 9-16, 17-32, 33-64, >64 */
	u32 solo_st, solo_ack, bar;
	u32 rx_first, rx_next, rx_ref;
	u32 logged, rx_logged;
	u16 c0[9];		/* microcode counters at the last line */
};

/* EDCF parameters of one FIFO, as given by mac80211 (clean-room spec 15b §3.5) */
struct brcms_ac_edcf {
	u16 txop;		/* 32 us units */
	u16 cwmin, cwmax;
	u8 aifs;
};

/* Template RAM of the core 42 (clean-room spec 19 §1.2) */
#define AC_TPL_BCN0		0x200
#define AC_TPL_BCN1		0x480
#define AC_TPL_PRS		0x700
#define AC_TPL_MAX		640
#define AC_BCN_PLCP_LEN		12	/* PLCP zone before the beacon (19 §3.2) */

/* Access point, one BSS (clean-room spec 19); pass 2 of J6 */
struct brcms_ac_ap {
	bool wanted;		/* beaconing enabled by mac80211 */
	bool up;		/* BSS started, MCTL_AP set */
	bool bcn_wait;		/* MI_BCNTPL armed (§3.3 step 3) */
	bool bcn_err_logged;
	u8 r500;		/* beacon rate, 500 kb/s units */
	u8 dtim;
	u16 pc0, pc1, pc2;	/* PHY words 0x0CC, 0x0CE, 0x0D0 (§3.4, 25 §2.7) */
	u16 txtsf;		/* M_BCN_TXTSF_OFFSET */
	u16 bcn_len, timpos;
	u16 prs_len;
	u8 ssid_len;
	u8 ssid[32];
	unsigned int t0;	/* watchdog tick of the start */
	u16 c0[12];		/* microcode counters at D15 (D6, D9) */
	u32 tbtt, bit25, bcntpl, upd, busy, prq_rx, bcmc_tx, bcmc_now;
	atomic_t sleepers;	/* stations in power save (sta_notify) */
	struct work_struct bcn_work;
	struct work_struct hf_work;
	u8 buf[AC_TPL_MAX];	/* template being built */
};

/*
 * Key table of the d11 core (clean-room spec 24, J6b). Slots 0 to 3: group keys by key
 * ID; 4 to 53: one pairwise key per peer (50 clients, clean-room spec 24 §3.1 and the
 * J6b project decisions). The host keeps a copy of each key: the table does not
 * survive a core init (§3.3).
 */
#define AC_KEY_NSLOT		54
#define AC_KEY_FIRST_PAIR	4
#define AC_KEY_LEN		16

struct brcms_ac_key {
	struct ieee80211_key_conf *conf;	/* NULL: free; identity only */
	u8 addr[ETH_ALEN];		/* peer of a pairwise key, else zero */
	u8 key[AC_KEY_LEN];
	bool closing;			/* removal under way (§3.7 B), txlock */
	/*
	 * J9 pass 28 (ac_rxf.c): the station of a pairwise key (RCU: cleared
	 * by sta_pre_rcu_remove, before mac80211 waits and frees it), the
	 * generation of the slot (one more at each key set or forgotten), and
	 * the packet numbers mac80211 had for the key when it was set
	 * (ieee80211_get_key_rx_seq, by TID). All written before conf.
	 */
	struct ieee80211_sta *sta;
	u16 gen;
	u64 pn_seed[8];
	/*
	 * J9 pass 29: key ID of the key (keyidx), written before conf, so that
	 * the receive path never reads the key conf of mac80211
	 */
	u8 keyidx;
	/*
	 * J9 pass 31: the key conf of a pairwise key as the receive path may use
	 * it (ieee80211_get_key_rx_seq, ieee80211_set_key_rx_seq; ac_rxf.c, RCU
	 * held): set after conf, cleared when the key is removed (mac80211 then
	 * waits, synchronize_net, before it frees a key it replaced or removed)
	 * and at sta_pre_rcu_remove (the keys of a leaving station are freed
	 * right after their removal, the wait having come before).
	 */
	struct ieee80211_key_conf *rxconf;
};

struct brcms_ac_key_st {
	u32 set, refused, removed, timeouts;
	u32 tx_hw, tx_refused;		/* frames posted with a slot, refused */
	u32 rx_hw, rx_err, rx_sw;	/* bit 3 alone, bits 3 and 4, bit 3 at 0 */
	u32 rx_unknown;			/* bit 3 for a slot the driver did not fill */
	u32 rx_unknown_fail;		/* of which bit 4 at 1 (attempt failed) */
	/*
	 * J9 pass 29 (I2): bit 3 for a slot filled by the driver but not the
	 * one the host expects for the frame (clean-room spec 24 §3.6 step 1), by cause
	 * (AC_KEYX_MM_*): left to mac80211 as an unknown slot
	 */
	u32 rx_mismatch[4];
	u8 rx_mismatch_logged;
	u8 rx_err_logged;
	u8 tx_logged, bcmc_logged, rx_logged, rx_sw_logged, rx_unknown_logged;
};

/*
 * J9 pass 28 (ac_rxf.c): why a frame goes to the slow path of mac80211,
 * without RX_FLAG_DUP_VALIDATED nor RX_FLAG_PN_VALIDATED.
 */
enum brcms_ac_rxf_slow {
	AC_RXF_S_OTHER,		/* management, control, null, non-QoS data */
	AC_RXF_S_GROUP,		/* group address 1 */
	AC_RXF_S_FRAG,		/* fragment */
	AC_RXF_S_NOSTA,		/* no station known for its address 2 */
	AC_RXF_S_NOSESS,	/* no receive session on its TID, or no ack */
	AC_RXF_S_PASS,		/* before the start of its session */
	AC_RXF_S_NODEC,		/* not decrypted by the core with a pairwise key */
	AC_RXF_S_EAPOL,		/* port control (mac80211 checks it itself) */
	AC_RXF_S_STALE,		/* its key was replaced while it was held */
	AC_RXF_S_N
};

/* Counters of a statistics period (consumer of the ring, timer, ops) */
struct brcms_ac_rxf_cnt {
	u64 t0;
	u32 fast;			/* DUP_VALIDATED and PN_VALIDATED */
	u32 slow[AC_RXF_S_N];
	struct brcms_ac_rxfx_cnt w;	/* the windows (ac_rxfx.h) */
	u32 pn_ok, pn_refused, pn_refused_now;	/* at the release, at arrival */
	u32 pn_reset;			/* PN state started for a new key */
	u32 mic_trim_fail;
	u32 bar, bar_win, bar_bad;	/* BARs; for a window; unreadable */
	u32 tid_bad;			/* J9 pass 29: QoS data of TID 8 to 15 */
	u32 ps_sleep, ps_wake, ps_poll, ps_uapsd, ps_einval;
	u32 sta_given;			/* ieee80211_rx_napi given the station */
	u32 lookups;			/* station looked for by its address */
	u32 opened, closed, nomem;	/* windows */
	u32 timer, timed_polls;
	u32 amsdu_groups, amsdu_bad;	/* split A-MSDUs held as one entry */
	/*
	 * J9 pass 30. M1: fragments decrypted by the core, first ones above the
	 * number of the driver, refused (of which not judgeable: key replaced,
	 * header short), later ones (not judged). M2: QoS data whose QoS control
	 * is not whole in the head (slow path, not read), U-APSD triggers not
	 * read for that cause. I3: protected subframes of a split A-MSDU left
	 * to mac80211 without the driver's check, RX_FLAG_ALLOW_SAME_PN taken
	 * off. Counted by period, as the rest.
	 */
	u32 frag_first, frag_refused, frag_unjudged, frag_later;
	u32 qos_short, ps_short;
	u32 same_pn_cut;
	/*
	 * J9 pass 31. Protected unicast data of a peer whose pairwise key is in
	 * the core, not decrypted by it: judged, refused (not above the number),
	 * passed to mac80211; not judgeable (CCMP header short, key gone); judged
	 * with a key ID other than that of the slot (mac80211 has one pairwise
	 * key per station with this driver: it decrypts with that of the slot).
	 * Number of mac80211 written by the fast path; number of mac80211 found
	 * above the driver's at a judgment; frames of the windows whose key
	 * conf was no longer usable (slow path, as a key replaced).
	 */
	u32 nd_judged, nd_refused, nd_passed, nd_unjudged, nd_kid;
	u32 mac_told, mac_ahead, conf_gone;
};

struct brcms_ac_rxf {
	bool on;		/* ac_rx_fast at the registration, NAPI on */
	unsigned int timeo;	/* release on time, jiffies */
	spinlock_t lock;	/* tids, nsess */
	struct list_head tids;	/* the open windows (RCU) */
	unsigned int nsess;
	atomic_t held;		/* entries held in all the windows */
	struct timer_list timer;
	bool due;		/* the timer fired: the next poll looks */
	struct sk_buff_head grp;	/* subframes of a split A-MSDU, before its last */
	int slot;		/* key slot of the frame being handed (rx_stat) */
	/* highest packet number accepted, by key slot and TID (consumer) */
	struct {
		u16 gen;
		bool on;
		u64 last[8];
	} pn[AC_KEY_NSLOT];
	/* J9 pass 30: M1, M2, I3 logged, the first four of each since the registration */
	u32 logged_frag, logged_short, logged_cut;
	u32 logged_nodec;	/* J9 pass 31: refusals logged, the first four */
	struct brcms_ac_rxf_cnt c;
};

/* Fields of an entry of the TX gain table (clean-room spec 16 §4.1) */
struct brcms_ac_txgain {
	u16 mult;	/* digital multiplier, bits 7:0 */
	u16 w1, w2, w3;	/* radio gain words */
};

/*
 * J8 pass 1 (clean-room spec 28 §3.5 to §3.9): temperature, thermal protection,
 * decision of the periodic calibration (logged only, nothing run). Times
 * are watchdog ticks (seconds since the start).
 */
struct brcms_ac_temp {
	bool div_ok;		/* tempsense-div.bin loaded (§4) */
	bool mask_ok;		/* thermal-chain-mask.bin loaded (§4) */
	s32 div[AC_NCHAIN];	/* K(c) of §3.5 step 7 */
	u8 cmask[8];		/* reduced TX chain mask by current mask (§3.6) */

	bool valid;		/* last measurement gave a value */
	s16 last;		/* °C (§3.5 step 9) */
	s16 min, max;
	s16 m[AC_NCHAIN][4];	/* M(c, m) of the last measurement */
	s32 d[AC_NCHAIN];	/* D(c), 32 bits (28b §3.2 point 3) */
	u8 meas_mask;		/* chains measured */
	u32 n, fail, t3_bad;	/* measurements, failures, T3 differences */
	u32 t3_forced;		/* measurements where a save of §3.5 differs from
				 * the value before the measurement (read under
				 * the forcings; not a T3 failure) */
	u32 t8_differ;		/* 32-bit and 64-bit computations differ (28b T8) */
	s32 d_absmax;		/* largest |D| seen (28b T8) */
	u16 last_w;		/* W of the last measurement */
	bool t1_done;		/* T1 pair of the start taken */

	/* protection, PHY side (§3.6) and MAC side (§3.7) */
	unsigned int t_upd;	/* tick of the last §3.7 pass */
	bool hot;		/* PHY state "hot" */
	u8 phy_ret;		/* last mask the PHY side gave (28b §3.3) */
	bool limited;		/* MAC state "limited by the temperature" */
	u8 removed;		/* TX chain out of service (applied), 0 = none */
	u8 cand;		/* candidate chains, board chains at attach */
	u32 hot_events, cold_events;
	bool closed_logged;

	/*
	 * Change of the TX chains in service (clean-room spec 28b §3.4): wanted removal,
	 * frames held until the FIFOs 0 to 3 are empty, then applied.
	 */
	u8 want_rm;		/* removal asked by the thermal requester */
	bool hold;		/* "chain change pending": no frame handed over */
	bool hold_logged;
	unsigned long hold_j;	/* jiffies of the start of the hold */
	u32 holds, applied;	/* changes held, changes applied */
	u32 posted_in_hold;	/* frames handed to the hardware during a hold (C1: 0) */
	u32 clamped;		/* rates brought to the streams in service */
	u32 c2_wide;		/* blocks with more streams than chains in service (C2: 0) */
	u32 c2_outside;		/* blocks with a chain out of service (C2: 0) */
	u32 vht_patched;	/* VHT elements bounded (beacon, probe responses) */
	bool vht_bounded;	/* band VHT TX map bounded */
	__le16 vht_tx_map0;	/* band VHT TX map before the bound */

	/* periodic calibration decision (§3.8, §3.9) */
	u32 phy_wd;		/* PHY watchdog ticks (§3.8 step 1) */
	const char *full_req;	/* full calibration asked (§3.9, other requests) */
	bool cal_ref;		/* a (would-be) calibration is the reference */
	unsigned int cal_t;	/* tick of it */
	s16 cal_temp;
	u16 cal_cs;
	bool meas_here;		/* a measurement was made by §3.9 step 3 */
	unsigned int meas_t;	/* its tick */
	unsigned int countdown;
	u32 exams, would_cal, would_full;
	bool exam_logged;	/* first examination after a reference logged */

	struct dentry *dbg;
};

/*
 * Noise measurement by the microcode (clean-room spec 28b §3.5): request and read-back
 * only; the carrier sense threshold calibration it starts is not read and
 * not ported. lock: request (watchdog) against the interrupt thread.
 */
#define AC_NOISE_PERIODIC	BIT(0)	/* PHY_NOISE_SAMPLE_MON */
#define AC_NOISE_EXTERNAL	BIT(1)	/* link quality, unused here */
#define AC_NOISE_THRESHOLD	BIT(2)	/* carrier sense threshold calibration */
#define AC_NOISE_HIST		16
#define AC_NOISE_MON_HIST	8

/*
 * J8 pass 5: one measurement handed to the carrier sense threshold
 * calibration (clean-room spec 33 §3.1), filled by the interrupt thread, taken by the
 * PHY watchdog (mutex held) at its step 9. Under brcms_ac_noise.lock.
 */
struct brcms_ac_crs_sample {
	bool ready;
	bool missed;		/* the three powers were 0 */
	u32 gen;		/* tune generation at the request */
	u16 cs;			/* chanspec at the request */
	u32 pwr[AC_NCHAIN];
	s8 dbm[AC_NCHAIN];
};

struct brcms_ac_noise {
	spinlock_t lock;
	u32 req_gen;		/* brcms_ac_crs.gen at the request (pass 5) */
	u16 req_cs;
	struct brcms_ac_crs_sample crs_s;
	u8 pending;		/* motives waiting for a measurement */
	bool thr_recalc;	/* "threshold to recompute at the next measurement" */
	u32 req_turn;		/* PHY watchdog turn of the request */
	u8 chan;		/* channel noted by the periodic motive */
	unsigned long req_j;	/* jiffies of the request (B1, B4) */
	u16 txall0;		/* txallfrm at the request (B2) */
	u32 req, done, missed, dropped, stale, would_crs, other_chan;
	u32 last_ms;		/* request to interrupt, last measurement */
	u32 max_ms;
	u32 pwr[AC_NCHAIN];	/* last cumulated powers (B3) */
	s8 dbm[AC_NCHAIN];	/* last noise by chain, dBm */
	s8 noise;		/* last noise of the measurement */
	u8 got_chan;		/* channel read in word 0x08C */
	u16 txall_d;		/* txallfrm advance over the last measurement */
	u32 txall_moved;	/* measurements during which txallfrm moved */
	s8 hist[AC_NCHAIN][AC_NOISE_HIST];
	u8 hist_i;
	s8 mon[AC_NOISE_MON_HIST];
	u8 mon_i;
	u32 logged;
};

/*
 * J8 pass 5: carrier sense threshold calibration from the noise measurement
 * (clean-room spec 33 §2.2). Mutex held for everything here.
 */
#define AC_CRS_HIST		4
#define AC_CRS_NSUB		5	/* 2.4 GHz and the four 5 GHz sub-bands */
#define AC_CRS_NMC		6	/* receive counters of the microcode read */

struct brcms_ac_crs {
	u32 gen;			/* tunes since attach */
	u16 cs;				/* chanspec of the last tune */
	int essay;			/* ac_crs_min of the last tune */
	s8 kept[AC_CRS_NSUB][AC_NCHAIN];	/* 20 MHz scale; 0 at attach */
	bool kept_set[AC_CRS_NSUB];	/* a measurement wrote it (S4) */
	s8 last[AC_NCHAIN];		/* level of the last measurement */
	s8 hist[AC_NCHAIN][AC_CRS_HIST];	/* level + 1, 0 = empty */
	u8 hist_i;
	bool forced;			/* "recompute forced": never raised here */
	u8 rank[AC_NCHAIN];		/* rank behind the values written */
	bool rank_known;		/* false after a tune in an essay mode */
	u8 thr0;			/* chain 0 threshold written */
	s8 off[AC_NCHAIN];		/* offsets written, chains 1 and 2 */
	u8 floor;			/* floor kept for the desense (§3.4 step 4) */
	bool dead;			/* read-back differed: init until reload */
	bool tbl_bad;			/* a table not strictly increasing */
	bool by_cal;			/* values of the tune came from a level */
	/* since the tune (S3) */
	u32 t_meas, t_writes, t_turns, t_logged;
	/* since attach */
	u32 meas, writes, nochange, empty, zero, missed, stale, scan_held;
	u32 refused, tune_refused, tune_writes, rb_fail, susp_fail, off_runs;
	/* receive counters of the microcode (15b §4.2, names of d11.h) */
	bool mc_valid;
	u16 mc_prev[AC_CRS_NMC];
	u32 mc_sum[AC_CRS_NMC];		/* since the tune */
	u32 mc_w[AC_CRS_NMC];		/* mc_sum at the last write */
	u32 mc_w_turn;			/* t_turns at the last write */
};

/*
 * J9 pass 25 (clean-room spec 42 §1.4, §3.3 to §3.6, 42b): adaptive desense and
 * detector of an adjacent interferer (ac_dsn.c, plain part ac_dsnx.c).
 * Under the mutex.
 */
struct brcms_ac_dsn {
	struct ac_dsnx t;		/* the five channel records */
	struct ac_dsnx_card *card;	/* record of the channel tuned, NULL on a scan */
	u16 card_cs;
	struct ac_dsnx_card shadow;	/* what the original would do (measure only) */
	u16 shadow_cs;
	/* in service */
	u8 D;				/* OFDM desense written (dB), 0 = state of the tune */
	u8 lim_hw[2];			/* LNA steps in the limit tables */
	u8 lim_tbl[2];			/* LNA steps of the gain tables (last tune) */
	bool armed;			/* §3.1 bits 1 and 2 written by this driver */
	bool snap_ok;
	u16 snap_phy[AC_NCHAIN][3];	/* 0x721, 0x728, 0x729 before the first arming */
	u16 snap_blk[10];		/* 0x550..0x559 */
	u16 snap_rf[AC_NCHAIN][3];	/* radio 0x045, 0x049, 0x033 */
	/* settings seen at the last turn */
	bool p_adapt, p_mitig;
	u8 p_fixed;
	bool any;
	/* counters of the microcode (§1.3): 0x10E, 0x10C, 0x158 */
	bool mc_ok;
	u16 mc_prev[3];
	u32 last[3];			/* differences of the last second */
	/* since the last period line */
	u32 secs, sum[3], max_sample, max_ind, above, sh_max, sh_chg;
	u32 det_seen, cmp_seen, cur_chg, app_chg, applied, crs_fix;
	s8 rssi_min;
	bool rssi_known;
	u8 n_peers;
	/* since the start */
	u32 susp_fail, scans, refused_2g, puts, redos;
	bool logged_2g;
};

/*
 * J8 pass 2: power detector, idle measurement (clean-room spec 28 §3.2 to §3.4),
 * targets and estimation tables (clean-room spec 23 §3.2, §3.5, §3.6), closed loop
 * with the guard of the project decision (21/11/2026).
 * Everything here is closed unless ac_tssi_idle / ac_txpwr_loop are given
 * at load time.
 */
#define AC_EST_N		128	/* entries of an estimation table */

/*
 * Radio 0x04E (index 0) and 0x166 (index 1) through one sample run of the
 * idle measurement, by chain (ac_tssi.c), reads only: before the forcings
 * (step 2), saved under them (clean-room spec 28 §3.3 step 3), right after step 3 for
 * the chain (V2 of clean-room spec 30), after the restore of the spec (step 9, V3).
 * Pass 2e: the restore is the one of the spec alone (clean-room spec 30 D3e); the
 * value read before the forcings is never written again.
 */
struct brcms_ac_smp_ra {
	u16 pre[2][AC_NCHAIN], sav[2][AC_NCHAIN];
	u16 frc[2][AC_NCHAIN], spec[2][AC_NCHAIN];
	u16 t7[AC_NCHAIN];	/* table 7 entry read at step 3 */
	unsigned int forced;	/* saves that differ from pre */
	unsigned int v2_bad;	/* clean-room spec 30 V2 not seen */
	unsigned int v3_bad;	/* clean-room spec 30 V3 not seen */
};

/*
 * Pass 2d: radio 0x04E of each chain read after each step of the idle
 * measurement, from the "before" read of D3 to step 2 of the first sample
 * run, then on the way out (reads only; ac_tssi.c).
 */
/*
 * Longest time a read of 0x640 at 0000 stays "not published", from the
 * first opening after a PHY init (clean-room spec 29 §3.8 point 1; window of one
 * second, project decision (21/11/2026); published before 490 ms on
 * the board). Any other 0000 cuts the loop (ac_txpwr.c).
 */
#define AC_LOOP_UNPUB_MS	1000

#define AC_D3P_MAX		56
struct brcms_ac_d3p {
	bool on;		/* inside an idle measurement */
	bool runs;		/* points of the first sample run wanted */
	u8 n;
	s8 ch[AC_D3P_MAX];	/* chain of a per-chain step, or -1 */
	const char *at[AC_D3P_MAX];
	u16 v[AC_D3P_MAX][AC_NCHAIN];
};

struct brcms_ac_tssi {
	/* tssi-probe-offsets.bin (clean-room spec 28 §4) */
	bool probe_ok;
	u16 probe_off[AC_NCHAIN];

	/* idle measurement (§3.4), by chain, signed 10 bits */
	bool idle_valid;	/* last measurement gave three values */
	bool idle_sane;		/* within the bounds of the guard */
	bool idle_prev_valid;
	s16 idle[AC_NCHAIN];
	s16 idle_prev[AC_NCHAIN];
	u16 r645_before[AC_NCHAIN];	/* 0x645 before the first measurement */
	u8 idle_mask;		/* chains measured */
	u8 idle_n_avg;		/* N of §3.3 step 7: 1 or 0 (= 256) */
	u32 idle_n, idle_held, idle_d3_bad, idle_d4_bad, idle_wait_to;
	/* radio 0x04E/0x166 across a sample run (ac_tssi.c; clean-room spec 30) */
	u32 ra_forced, ra_v2_bad, ra_v3_bad;
	struct brcms_ac_smp_ra ra_run[AC_NCHAIN];	/* last measurement */
	/*
	 * Clean-room spec 30 D3c: radio 0x04E read right after the carrier search hold
	 * is entered (§3.4 step 2), and just before it is left (step 6,
	 * 0x401 put back). V1: two more reads 10 us after the first one.
	 */
	u16 hold_in[AC_NCHAIN], hold_out[AC_NCHAIN];
	u32 idle_d3c_bad, v1_bad;
	struct brcms_ac_d3p d3p;	/* pass 2d: radio 0x04E step by step */
	u32 d3p_logged;
	s32 idle_sum[AC_NCHAIN];	/* clean-room spec 29 §3.6, M1: sum of the N reads */
	bool d1_ok;
	const char *idle_why;	/* last occasion */
	unsigned int idle_t;	/* watchdog tick of the last measurement */

	/* board caps and targets (clean-room spec 23 §3.2, §3.5), qdBm */
	bool tgt_valid;
	u16 tgt_cs;		/* chanspec of the targets */
	int reg_qdbm;		/* regulatory limit used, qdBm */
	s16 maxp[AC_NCHAIN];
	s16 base;
	s16 hi[AC_NCHAIN];	/* high target of the chain (§3.5) */
	s16 tgt[AC_NCHAIN];	/* written into 0x646: hi - backoff, >= floor */
	s16 cap0[24];		/* caps of chain 0 (R2): 4 CCK, 8 OFDM, 10 MCS */
	u8 ncap0;
	s16 a1[AC_NCHAIN], b0[AC_NCHAIN], b1[AC_NCHAIN];
	s8 est[AC_NCHAIN][AC_EST_N];
	bool r6_ok;
	const char *tgt_why;	/* why no targets on this channel */
	bool written;		/* §3.6 written on the current channel */
	/*
	 * J8 pass 4: table 0x21 (clean-room spec 23 §3.6 step 10) as written for the
	 * channel and read back, and whether the read-back matched.
	 */
	u32 t21[24];
	bool t21_rb;
	/*
	 * J8 pass 4b (clean-room spec 34 §7 V3, V5): one word of table 0x21 changed by
	 * the V3 test (loop cut only), its word as written, the byte of chain
	 * 0 put there; chanspec of the last J8-34-V5 line.
	 */
	bool v3_on;
	u8 v3_word;
	s8 v3_val;
	u32 v3_orig;
	u16 v3_cs;
	u32 v3_sets, v3_restores, v3_bad;
	u16 v5_cs;
	bool logged_cs_valid;
	u16 logged_cs;		/* R2/R5/R6 logged for this chanspec */

	/* loop and guard */
	bool open;		/* bits 15:13 of 0x070 put at 1 by us */
	bool dead;		/* guard cut: never reopened before a reload */
	u8 floor;		/* index floor of the band */
	u8 start;		/* start index written into 0x644 */
	u8 min_idx[AC_NCHAIN];	/* lowest index read since the opening */
	u8 last_idx[AC_NCHAIN];
	u16 last640[AC_NCHAIN], last642[AC_NCHAIN];
	/*
	 * J8 pass 7 (log only): chains whose 0x640 bit 15 was seen at 1 since
	 * the arming, and main rate blocks queued since the arming by chain
	 * mask (bits 9:6 of their first PHY word, clean-room spec 17 §2.5); frames of
	 * the microcode (beacons, control responses) are not counted.
	 */
	u8 est_seen;
	u32 blk_mask[8];
	u32 opens, cuts_tune, checks, fast_left, st_since_open, st_next;
	bool st_log;		/* a status threshold asks for a log line */
	/*
	 * Pass 2b: a read of 0x640 that is 0000 before any frame since the
	 * opening is "not published", not judged.
	 */
	u16 txall0;		/* txallfrm of the microcode at the opening */
	u16 txall_d;		/* its advance at the last read of the guard */
	bool frame_seen;	/* txallfrm moved since the opening */
	unsigned long frame_j;	/* when the guard first saw it move */
	bool first_st_done;	/* the line of the first status was given */
	bool judged;		/* the index of every chain judged since arming */
	bool unpub_logged;
	u32 unpub_skips;	/* reads of a chain not judged (not published) */
	u32 unpub_max_ms;	/* longest time a not-published read was kept */
	/*
	 * Pass 2d (clean-room spec 29 §3.8 point 1): a 0000 is "not published" only in
	 * the first opening after a PHY init, for one second at most.
	 */
	bool opened_since_init;	/* an opening since the last PHY init */
	bool first_watch;	/* this watch is that first opening */
	u32 unpub_last_ms;	/* last not-published read of this watch */
	/* pass 2d: measurement window, 0x071 bits 10:8 (clean-room spec 29 §3.5) */
	u16 win_ref;		/* txallfrm at the opening on this channel */
	u8 win;			/* value written: 1 short, 4 normal, 0 none */
	u32 win_changes;
	u16 idle_cs, idle_prev_cs;	/* chanspec of the idle measurements */
	unsigned long open_j;
	const char *refused;	/* why the loop did not open on this channel */
	u16 refused_cs;
	struct delayed_work poll;
	struct dentry *dbg;
};

/*
 * J9 pass 8 (project decision): listen-only state of the 5 GHz
 * radio. on: no emission at all (set before a tune to a listen-only
 * chanspec, cleared once the silence is lifted on 36 to 48); muted: the
 * silence of clean-room spec 36 §5 point 1 is posted; dead: a SAFETY alert, the
 * listen-only channels are refused until the module is reloaded.
 */
#define AC_LS_NCNT		8	/* microcode counters of the proof */

struct brcms_ac_ls {
	bool on;
	bool muted;
	bool dead;
	bool alert;		/* proof failed at a tune: alert at the next turn */
	u16 cs;			/* chanspec of the silence */
	unsigned long t_j;	/* jiffies of the silence (start of the proof) */
	unsigned int t_wd;	/* watchdog turn of the silence */
	u16 c0[AC_LS_NCNT];	/* microcode counters at the silence */
	u16 d[AC_LS_NCNT];	/* their advance at the last check */
	u32 tx0;		/* host frames posted (st.tx) at the silence */
	u32 dtx;		/* their advance at the last check */
	u8 susp;		/* FIFOs confirmed suspended at the silence */
	u8 se;			/* FIFOs with the suspend bit at the last check */
	u32 chn;		/* chnstatus after the suspension */
	u32 w63[2];		/* entry 63 at the last check */
	u32 mctl;		/* maccontrol at the last check */
	u32 mutes, unmutes, checks, lines, enters;
	u32 drop;		/* frames of mac80211 dropped (not locked: a count) */
	u32 ref[AC_LS_NPATH];	/* refusals by path */
	u32 ref_logged;		/* paths whose refusal was logged once */
	char alert_why[160];
};

struct brcms_ac {
	struct bcma_device *core;
	struct bcma_bus *bus;

	bool band_2g;		/* radio serves 2.4 GHz, else 5 GHz */
	u32 core_flags;		/* IOCTL flags kept across resets (GMODE) */
	u8 bw;			/* AC_BW_* code of the current width */

	bool clk;		/* core out of reset, clocked */
	bool forcefastclk;	/* HT clock wanted forced */
	bool phy_known;		/* PHY type known to the MAC layer */
	u32 ht_wait_us;		/* last HT-available wait (clean-room spec 01 A5) */
	bool bp_up_done;	/* first hardware bring-up done (clean-room spec 03 §3) */

	u32 machwcap;
	u16 phy_ver;
	u8 phy_type;
	u8 phy_rev;
	u8 phy_anarev;
	u8 nchains;
	u16 radio_id;
	u16 radio_revword;
	u8 radio_rev;

	u16 phy_wreg;		/* consecutive PHY/radio writes (clean-room spec 02 §2.3) */
	u16 phy_wreg_limit;
	bool radio_on;
	u8 txchain;		/* active chains, from the calibration or the PHY */
	u8 rxchain;
	u16 attach_regs[10];	/* rest values read on attach (clean-room spec 06 §2.1) */

	/* J3: PHY state (clean-room specs 06 to 09) */
	int mac_suspend_depth;	/* 1 after the core init, as the microcode */
	bool phy_init_por;	/* next PHY init loads the catalogue (06 §3.4) */
	bool phy_inited;	/* PHY initialized once since attach (07 §3.3) */
	int cs_hold;		/* carrier search hold nesting (06 §3.8) */
	u16 chanspec;		/* channel of the PHY, 0 before the first tune */
	u16 chanspec_req;	/* channel of the PHY init, 0 = no PHY init */
	u8 filt_mult;		/* analog settings (06 §2.3) */
	u8 rc_mult;
	u8 dacbuf;
	u16 ed_enable;		/* word put back in 0x339 (06 §2.3) */
	u8 rccal_res0;		/* RC calibration results kept (07 §3.6) */
	u8 rccal_code2;
	u32 vco_reads;		/* last VCO calibration wait (08 §2.6) */
	u16 vco_status;
	bool vco_done;
	unsigned int fram_fail;	/* MAC suspend failures in framed accesses */

	struct brcms_ac_init_row init_rows[AC_INIT_ROWS];
	const struct firmware *tbl[AC_TBL_NUM];

	/* J4: receive gains and RSSI, PHY side (clean-room spec 12) */
	const struct firmware *rxtbl[AC_RXT_NUM];
	bool rx_tables;		/* the files of clean-room spec 12 §4 are loaded */
	const struct firmware *wtbl[AC_WT_NUM];	/* clean-room spec 25 §3.5, J7 */
	bool bw40_tables;	/* both 40 MHz tables loaded */
	bool bw80_tables;	/* the eight 80 MHz tables loaded (J7 pass 2) */
	u32 tune_us;		/* duration of the last PHY tune (clean-room spec 25 L17) */
	bool afecal_played;	/* the last tune replayed the ADC calibration */
	s8 gain[AC_NCHAIN][AC_NSTAGE][AC_STAGE_MAX];	/* working copies (§3.2) */
	u8 gidx[AC_NCHAIN][AC_NSTAGE][AC_STAGE_MAX];
	u8 gset[AC_NCHAIN];	/* board data set of the last tune (§3.2 a) */
	s8 clip_gain[AC_NCHAIN][3];	/* G1, G2, G3 (§3.4) */
	s8 rssi_gainerr[AC_NCHAIN];	/* half dB (§3.10.2) */
	s16 rssi_g[AC_NCHAIN];	/* G of the last gain error computation */
	u8 crs_min[AC_NCHAIN];	/* carrier sense minimum written (§3.6) */
	u16 r6f9_reset[AC_NCHAIN];	/* 0x6F9 before the first write (A2) */
	u16 gain_regs[AC_NCHAIN][11];	/* 0x6DC..0x6E5, 0x6F9 after a tune (A17) */
	u16 gain_regs_cs;		/* channel of gain_regs */
	u16 ig_t7[AC_NCHAIN];	/* table 7 words of the initial gain written (§2.2) */

	/* J4: reception, MAC side (clean-room spec 11) */
	struct brcms_ac_dd *rxd;	/* descriptor ring */
	dma_addr_t rxd_pa;
	u8 *rxbuf;			/* AC_RX_NDESC buffers */
	dma_addr_t rxbuf_pa;
	unsigned int rxin;		/* next descriptor to take back */
	unsigned int rxout;		/* first descriptor not posted */
	unsigned int rx_n;		/* J9 pass 21: slots of the ring */
	/*
	 * J9 pass 21: the ring as the core
	 * sees it at each read of the current descriptor, while ac_amsdu_rx
	 * is on: buffers posted ahead of it; I_RU (descriptor underflow of
	 * FIFO 0, latched, outside I_ERRORS) read and cleared with the FIFO
	 * errors. Since the last J9-P21-R line, and since the start.
	 */
	struct {
		bool on;
		bool below;		/* the last read was under 8 */
		u32 reads, low, low_eps, empty, ru;
		u32 last, min, min_all;
		u32 low_all, eps_all, empty_all, ru_all;
	} rxr;
	bool rx_kbf;			/* J9 pass 21: MCTL_KEEPBADFCS in force */
	u32 rx_ctl;			/* value written into 0x220 */
	u32 rx_lazy;			/* value written into intrcvlazy[0] */
	u32 intmask;			/* macintmask while interrupts are open */
	u32 intstatus;			/* bits taken by the hard handler */
	bool irq_on;
	bool rx_dead;			/* FIFO error seen: interrupts stay closed */
	u32 tsf_l, tsf_h;		/* TSF read after the last drain */
	struct {
		u32 irqs, dmaint, frames, bufs, giants, zero_len, len_retry;
		u32 plcp_bad, fcs_bad, fcs_sw_bad, short_fr, amsdu, beacons;
		u32 ro, fifo_err, tsf_bad, rssi_absent;
		u32 chan_bad, ft[4];
		u32 prresp, ack_to_us;	/* J5: answers to our frames */
		/*
		 * J9 pass 14: buffers whose header stayed that of the last
		 * frame of the slot (ac_rx_nowrite: a write of the core lost,
		 * dropped), lengths no frame can have (counted only)
		 */
		u32 stale, len_odd;
		/*
		 * J9 pass 29 (M3): descriptor index read from RX0_STATUS0 at
		 * or past the ring (nothing taken that round)
		 */
		u32 curr_bad;
	} rxs;
	bool rx_curr_bad_logged;	/* J9 pass 29: once per load */
	/*
	 * J9 pass 14 (ac_rxlenx.h): on a coherent device, the CPU writes
	 * nothing into rxbuf; rx_last holds the header of the last frame
	 * taken from each slot. rx_ring: why (AC_RXLENX_RING_*), set at each
	 * start of the radio under mac80211.
	 */
	bool rx_nowr;
	u8 rx_ring;
	u8 rx_last[AC_RX_NDESC][AC_RXLENX_CMP];
	/*
	 * J9 pass 21 (C3): 16 bytes after the receive header of the last frame
	 * taken from each slot of the coherent ring, to tell whether the core
	 * wrote the data of a buffer that comes with a zero length
	 */
	u8 rx_dat[AC_RX_NDESC][16];
	bool rx_dat_ok[AC_RX_NDESC];
	/* J7: width and sub-band of the frames given to mac80211 (clean-room spec 25 §2.8) */
	struct {
		u32 bw[3];		/* PLCP width 20, 40, 80 MHz */
		u32 sb[6];		/* PhyRxStatus_0 15:12 = 0, 1, 2, 4, 8, other */
		u32 cs_other;		/* RxChan bits 13:8 not those of the tune */
		u32 logged;		/* L12/L13 lines given */
		u32 tx_bw[3];		/* frames posted in 20, 40, 80 MHz */
		u32 tx_narrowed;	/* width asked above that of the channel */
		u32 tx_vht, tx_vht_ldpc, tx_vht_alone, tx_vht_bad;
		u32 rx_vht, rx_vht_next, rx_vht_bad, rx_vht_rsvd;
		u32 vht_logged, vht_rx_logged;	/* V2, V7 lines given */
		u32 vht_st_logged;		/* V5 lines given */
		unsigned long vht_log_j;	/* jiffies of the last V2 line */
		/* VHT frames with a status, by width and streams: given, acked */
		u32 vht_sent[3][3], vht_acked[3][3];
		/*
		 * Masks of clean-room spec 25 §2.6 point 5 as put, 0x6C6 read right after
		 * the write (MAC suspended), then sampled each second while the
		 * channel is wide: samples, samples that differ, last value
		 */
		u16 crs_put, crs_sec_put, crs_after;
		u32 crs_samples, crs_differ, crs_sec_differ;
		u16 crs_last_differ, crs_sec_last_differ;
		/*
		 * J7 correction, fallback rates (clean-room spec 17 §3.1 to §3.4, clean-room spec 26
		 * §2.8): frames posted by number of blocks; statuses of frames
		 * alone with several blocks: emissions and acknowledged frames
		 * by block, frames that went out at a fallback block, frames
		 * acknowledged there, A1 bit 15 against the acknowledged bytes;
		 * aggregates whose status shows a fallback block
		 */
		u32 fb_posted[4];
		u32 fb_st, fb_sent[4], fb_acked[4], fb_used, fb_ack_at_fb;
		u32 fb_ack_differ, fb_agg, fb_agg_used, fb_agg_frames;
		u32 fb_logged, fb_st_logged;	/* F lines given */
	} ws;
	bool rx_hdr_logged;
	u32 last_tsf;
	unsigned int nbss;
	struct brcms_ac_bss bss[AC_RX_NBSS];

	/* J5: transmit gain, PHY side (clean-room specs 16, 16b) */
	u8 txidx;		/* fixed gain index put, 0 = none yet */
	struct brcms_ac_txgain txgain_set;	/* what the slots must hold */
	bool txpwr_logged;
	bool txgain_table_ok;	/* A5 */
	bool tx_safe;		/* loop cut and gain read back after the tune */

	/* J5: transmission, MAC side (clean-room specs 15, 15b) */
	u16 txfifo_n;		/* buffers of the FIFO memory (15 §3.1) */
	struct brcms_ac_dd *txd[AC_TX_NFIFOS];
	dma_addr_t txd_pa[AC_TX_NFIFOS];
	u8 *txbuf;		/* AC_TX_NDESC buffers, FIFO 1 only */
	dma_addr_t txbuf_pa;
	unsigned int txin, txout;	/* ring of FIFO 1 */
	bool tx_dma_on;
	bool tx_hdr_logged;
	unsigned int tx_emitted;	/* against AC_TX_MAX_EMIT, per load */
	u16 tx_seq;
	u16 tx_cnt;
	u8 tx_pre;		/* prefix length before the header, 4 or 0 (15 §4.1) */
	bool tx_ready;		/* 0xA00 handled at the end of the bring-up (§3.7) */

	/* mac80211 (clean-room specs 17, 18), pass 1: monitor and station */
	struct ieee80211_hw *hw;
	struct ieee80211_vif *vif;	/* the one station interface */
	struct ieee80211_supported_band band;
	/* 13 in 2.4 GHz; 4, or 19 with the listen-only ones (J9 pass 8) */
	struct ieee80211_channel chans[24];
	struct ieee80211_rate rates[12];
	struct mutex mtx;		/* control paths: ops, watchdog, reset */
	spinlock_t txlock;		/* transmit rings */
	spinlock_t objlock;		/* objaddr/objdata window */
	spinlock_t intlock;		/* macintmask and int_open */
	u32 intmask_ap;			/* bits added for the access point (19 §3.5) */
	struct brcms_ac_ap ap;
	struct delayed_work watchdog;
	struct work_struct reset_work;
	bool registered;		/* ieee80211_register_hw done */
	bool hw_up;			/* started; frames go to mac80211 */
	bool quiet;			/* no per-tune log lines */
	bool int_open;			/* hard handler may take the interrupt */
	bool reset_pending;
	bool safety_logged;
	bool tx_blocked;		/* a safety read-back differed: sticky */
	u32 intmask_def;		/* default mask of the host (18 §3.2) */
	u16 cur_chan;			/* primary channel asked by mac80211 */
	u16 cur_cs;			/* chanspec asked by mac80211 (J7) */
	unsigned int fif;		/* FIF_* flags of configure_filter */
	bool monitor;			/* IEEE80211_CONF_MONITOR */
	bool scanning;
	bool assoc;
	bool short_slot;
	u16 beacon_int;
	u32 basic_rates;		/* bitmap over band.bitrates */
	u8 bssid[6];
	u8 srl, lrl;			/* retry limits */
	struct brcms_ac_edcf edcf[4];	/* by FIFO */
	struct brcms_ac_txq txq[AC_TX_NFIFOS];
	u8 last_ht_plcp[6];		/* clean-room spec 11 §3.7, rev. lot 22 */
	u8 last_vht_plcp[6];		/* clean-room spec 26 §3.4 point 2 */
	bool vht;			/* VHT announced on this radio (clean-room spec 26 §3.5) */
	bool ldpc;			/* LDPC announced and used (clean-room spec 26 §2.5, V6) */
	u16 r1b0;			/* PHY 0x1B0 read after the PHY init (V6) */
	unsigned int wd_ticks;
	struct {
		u32 irqs, tfs, dmaint, gp0, to, rfdis, phytxerr, pmq, txstop;
		u32 resets, tx, tx_refused, tx_dropped, txs, txs_ack;
		u32 txs_noack, txs_bad, txs_supr[16], rx, rx_drop;
		u32 rx_fcs, rx_stale, rx_plcp, rx_amsdu, rx_giant;
	} st;
	struct brcms_ac_agg_st ag;	/* clean-room spec 20, pass 3 of J6 */
	bool ampdu;			/* aggregation in service (clean-room spec 20 §3.1) */

	/* J6b: key table of the core (clean-room spec 24) */
	u16 key_ptr;			/* SHM 0x056 read at the last init, 0 = none */
	u16 key_ptr_prev;		/* the one of the init before (B1) */
	bool key_ready;			/* table set up since the last init (txlock) */
	struct brcms_ac_key keys[AC_KEY_NSLOT];
	u16 key_inflight[AC_KEY_NSLOT];	/* frames posted with the slot (txlock) */
	struct brcms_ac_key_st ks;

	u32 scr9;		/* PSM scratch 9 saved over core init (clean-room spec 04 §3.6) */
	u16 host_flags[5];	/* M_HOST_FLAGS1..5 (clean-room spec 05 §3.6) */

	struct brcms_ac_cal cal;
	struct brcms_ac_ucode fw;

	struct brcms_ac_temp temp;	/* J8 pass 1, clean-room spec 28 */
	struct brcms_ac_noise noise;	/* J8 pass 1b, clean-room spec 28b §3.5 */
	struct brcms_ac_crs crs;	/* J8 pass 5, clean-room spec 33 */
	bool tx_hold;			/* clean-room spec 28b §3.4 step 3 (txlock) */
	struct work_struct txc_work;	/* chain change once the FIFOs are empty */
	unsigned long wd_next;		/* jiffies of the next watchdog turn */

	struct brcms_ac_tssi lp;	/* J8 pass 2, clean-room specs 28 and 23 */
	int reg_dbm;			/* limit of mac80211 for reg_chan, 0 = none */
	u16 reg_chan;
	struct brcms_ac_clm *clm;	/* J8 pass 3, clean-room spec 31 (ac_clm.c) */
	/*
	 * J8 pass 3b: attenuation (bits 8:3 of the word +0x0E, half dB) the
	 * driver wrote in the twelve classic rate entries, OFDM 6 to 54 then
	 * CCK 1 to 11 (clean-room spec 16b §2.2, §3.1 step 4); 0 unless ac_clm=1. The
	 * safety read-back compares with it.
	 */
	u8 rt_att[12];
	/*
	 * J8 pass 3c (clean-room spec 32): threshold of the detector written into 0x641
	 * at the last tune (clean-room spec 16 §3.1 step 3, clean-room spec 16b §2.3), qdBm; 0 =
	 * not written yet. Used by the MAC side only for the decision of clean-room spec
	 * 32 §3.5 point 1 (Z0) and the precautions of §3.6.
	 */
	u8 tx_thr;
	struct brcms_ac_pt *pt;		/* J8 pass 3c, ac_pwrtest.c (ac_pwr_test) */
	/*
	 * J8 pass 4 (question 3 of clean-room spec 31 §7): width class (0, 1, 2) of the
	 * main rate of the last host frame handed to the DMA, and when; read
	 * by the log lines of the loop only.
	 */
	u8 tx_last_bw;
	unsigned long tx_last_j;
	u32 tx_bw_n[3];			/* host frames by class since the tune */

	struct brcms_ac_radar *radar;	/* J9 pass 1, clean-room spec 36 (ac_radar.c) */
	struct brcms_ac_iqcal *iq;	/* J8 pass 6, clean-room spec 27 (ac_iqcal.c) */
	bool iq_state_logged;		/* A1 to A6 of clean-room spec 27 given for this BSS */
	struct brcms_ac_bf *bf;		/* J9 pass 4, clean-room spec 37 (ac_bf.c) */

	/*
	 * J9 pass 5 (24/11/2026): cost of the reception for the
	 * processor. Host side only: NAPI and GRO (ac_rx_napi), receive buffers
	 * that become the skb (ac_rx_zc = 2, as dma_rxfill of brcmsmac), the
	 * per-frame diagnostics left out (ac_rx_lean), and the measure of the
	 * interrupt thread and of the NAPI poll (ac_rx_prof).
	 */
	struct net_device *napi_dev;	/* dummy device of the NAPI, or NULL */
	struct napi_struct napi;
	bool rx_napi;			/* frames drained by the NAPI poll */
	bool napi_on;			/* napi_enable() done, not disabled */
	bool rx_napi_busy;		/* poll pending: MI_DMAINT masked (intlock) */
	bool rx_lean;			/* ac_rx_lean since the start */
	u8 rx_zc;			/* ac_rx_zc since the start: 0 to 3 */
	u8 rx_csum;			/* ac_rx_csum since the start (J9 pass 13) */
	bool rx_regs;			/* ac_rx_regs since the start (J9 pass 13) */
	struct brcms_ac_rxcsum csum;
	struct sk_buff *rx_skb[AC_RX_NDESC];	/* ac_rx_zc = 2: buffer of each slot */
	dma_addr_t rx_skb_pa[AC_RX_NDESC];
	struct brcms_ac_rxpool rxpool;	/* J9 pass 15 (ac_rxpool.c) */
	struct brcms_ac_rxp rxp;
	struct brcms_ac_probe probe;	/* J9 pass 10 (ac_dmaprobe.c) */
	struct brcms_ac_txprobe txprobe;	/* J9 pass 11, part A */
	struct brcms_ac_rxhi rxhi;	/* J9 pass 11, part B */
	struct brcms_ac_coh coh;	/* J9 pass 12, part B (ac_coh.c) */

	/* J9 pass 6, clean-room spec 38: A-MSDU reception (ac_amsdu.c), NULL when off */
	struct brcms_ac_amsdu *amsdu;
	u8 amsdu_stage;		/* its mode, 0 when off (read by the J9-P5 line) */

	/*
	 * J9 pass 24 (30/11/2026): received MPDUs by rate and by
	 * chain (ac_rxst.c); state allocated at each start, counting while
	 * rxst_on (set by the watchdog from ac_rx_perstat). Associated
	 * stations, written by sta_state, read unlocked by the receive path.
	 */
	struct brcms_ac_rxst *rxst;
	bool rxst_on;
	u8 rxst_map;
	u8 rxst_sta[8][ETH_ALEN];
	/*
	 * J9 pass 25 (clean-room spec 42 §3.5 step 5): RSSI of the data frames of each of
	 * these stations, x 16, smoothed (1/8); written by the receive path
	 * while dsn_rssi_on, read by the watchdog.
	 */
	s16 rxst_rssi16[8];
	u8 rxst_rssi_n[8];
	bool dsn_rssi_on;
	struct brcms_ac_dsn dsn;

	/*
	 * J9 pass 7 (24/11/2026): cost of the transmission for
	 * the processor (ac_tx_prof), statuses given back by list from the
	 * interrupt thread (ac_tx_batch, fixed at the registration; txs_done
	 * is only touched by brcms_ac_txstatus), A-MSDU in transmission.
	 */
	struct brcms_ac_txp txp;
	bool txs_batch;
	struct sk_buff_head txs_done;
	struct brcms_ac_atx atx;

	/* J9 pass 16: push of the transmit queues, counts of the aggregates */
	struct brcms_ac_push push;
	struct brcms_ac_agghw ah;	/* J9 pass 19, part A */
	/* J9 pass 17: A-MSDUs formed by the driver (ac_txamsdu.c) */
	struct brcms_ac_adrv adrv;
	/* J9 pass 27: A-MSDUs of mac80211 without copy (ac_txfl.c) */
	struct brcms_ac_txfl txfl;
	/* J9 pass 28: fast receive path of mac80211 (ac_rxf.c) */
	struct brcms_ac_rxf rxf;

	/* J9 pass 8: listen-only channels 52 to 64, 100 to 140 (ac_listen.c) */
	struct brcms_ac_ls ls;
};

/* Log lines repeated at each tune: kept quiet once under mac80211 */
#define ac_note(ac, fmt, ...)						\
	do {								\
		if (!(ac)->quiet)					\
			dev_info(&(ac)->core->dev, fmt, ##__VA_ARGS__);	\
	} while (0)

/* ac_hw.c: backplane (clean-room spec 03) */
void brcms_ac_bp_log(struct brcms_ac *ac, const char *when);
void brcms_ac_bp_attach(struct brcms_ac *ac);
void brcms_ac_bp_first_up(struct brcms_ac *ac);
void brcms_ac_bp_chipctl_clear(struct brcms_ac *ac);
u32 brcms_ac_bp_vco_100hz(struct brcms_ac *ac);
int brcms_ac_bp_check(struct bcma_device *core);	/* J9 safety */

/* ac_hw.c: d11 core reset and clocks (clean-room spec 01) */
u32 brcms_ac_ioctl(struct brcms_ac *ac, u32 mask, u32 val);
void brcms_ac_clk_fast(struct brcms_ac *ac);
void brcms_ac_clk_dynamic(struct brcms_ac *ac);
void brcms_ac_corereset(struct brcms_ac *ac, u32 flags);
void brcms_ac_phy_reset(struct brcms_ac *ac);
void brcms_ac_phy_clk_off(struct brcms_ac *ac);
void brcms_ac_set_bw(struct brcms_ac *ac, u8 bw);
bool brcms_ac_validate_chip_access(struct brcms_ac *ac);
bool brcms_ac_core_live(struct brcms_ac *ac);
void brcms_ac_core_wrapper_disable(struct brcms_ac *ac);
void brcms_ac_coredisable(struct brcms_ac *ac);
void brcms_ac_tsf_clk_frac(struct brcms_ac *ac);
void brcms_ac_mctrl(struct brcms_ac *ac, u32 mask, u32 val);

/* ac_phy.c: PHY and radio access (clean-room spec 02) */
u16 brcms_ac_phy_read(struct brcms_ac *ac, u16 addr);
void brcms_ac_phy_write(struct brcms_ac *ac, u16 addr, u16 val);
void brcms_ac_phy_mod(struct brcms_ac *ac, u16 addr, u16 mask, u16 val);
u16 brcms_ac_radio_read(struct brcms_ac *ac, u16 addr);
void brcms_ac_radio_write(struct brcms_ac *ac, u16 addr, u16 val);
void brcms_ac_radio_mod(struct brcms_ac *ac, u16 addr, u16 mask, u16 val);
void brcms_ac_radio_lock(struct brcms_ac *ac);
void brcms_ac_radio_unlock(struct brcms_ac *ac);
void brcms_ac_anacore(struct brcms_ac *ac, bool on);
int brcms_ac_phy_identify(struct brcms_ac *ac);
void brcms_ac_radio_off(struct brcms_ac *ac);

/* ac_ucode.c: SHM, microcode and core init (clean-room specs 04, 05) */
u16 brcms_ac_read_shm(struct brcms_ac *ac, u16 offset);
void brcms_ac_write_shm(struct brcms_ac *ac, u16 offset, u16 val);
u32 brcms_ac_read_scr(struct brcms_ac *ac, u16 reg);
void brcms_ac_write_scr(struct brcms_ac *ac, u16 reg, u32 val);
void brcms_ac_write_ihr(struct brcms_ac *ac, u16 reg, u16 val);
int brcms_ac_ucode_request(struct brcms_ac *ac);
void brcms_ac_ucode_release(struct brcms_ac *ac);
int brcms_ac_coreinit(struct brcms_ac *ac);
void brcms_ac_bsinit(struct brcms_ac *ac);
void brcms_ac_log_ucode(struct brcms_ac *ac, const char *when);
void brcms_ac_mac_enable(struct brcms_ac *ac);
bool brcms_ac_mac_suspend(struct brcms_ac *ac);
void brcms_ac_psm_dump(struct brcms_ac *ac);

/* ac_tables.c: extracted tables and PHY table access (clean-room spec 06 §3.1 to §3.3) */
int brcms_ac_tables_request(struct brcms_ac *ac);
void brcms_ac_tables_release(struct brcms_ac *ac);
const u8 *brcms_ac_chan_entry(struct brcms_ac *ac, u8 chan);
u16 brcms_ac_chan_word(const u8 *entry, unsigned int i);
const u8 *brcms_ac_resamp_entry(struct brcms_ac *ac, enum brcms_ac_tbl t,
				 u8 chan, unsigned int blk);
void brcms_ac_tbl_write_raw(struct brcms_ac *ac, u16 id, u16 off, u8 width,
			    u16 n, const u8 *data);
void brcms_ac_tbl_read_raw(struct brcms_ac *ac, u16 id, u16 off, u8 width,
			   u16 n, u8 *data);
void brcms_ac_tbl_write(struct brcms_ac *ac, u16 id, u16 off, u8 width,
			u16 n, const u8 *data);
void brcms_ac_tbl_read(struct brcms_ac *ac, u16 id, u16 off, u8 width,
		       u16 n, u8 *data);
void brcms_ac_tbl_write_fw(struct brcms_ac *ac, u16 id, u16 off, u8 width,
			   enum brcms_ac_tbl t);
void brcms_ac_tbl_write16(struct brcms_ac *ac, u16 id, u16 off, u16 val);
u16 brcms_ac_tbl_read16(struct brcms_ac *ac, u16 id, u16 off);
u16 brcms_ac_freeze(struct brcms_ac *ac);
void brcms_ac_thaw(struct brcms_ac *ac, u16 saved);

/* ac_radio.c: radio 2069 on, calibrations, tuning (clean-room specs 07, 08) */
extern bool brcms_ac_diag;
void brcms_ac_radio_on(struct brcms_ac *ac);
void brcms_ac_afecal(struct brcms_ac *ac);
void brcms_ac_radio_tune(struct brcms_ac *ac, const u8 *entry, bool band5g);
void brcms_ac_vco_wait(struct brcms_ac *ac);
void brcms_ac_radio_log(struct brcms_ac *ac, const char *tag);

/* ac_phyinit.c: AC-PHY init and channel (clean-room specs 06, 09) */
void brcms_ac_phy_attach_reads(struct brcms_ac *ac);
void brcms_ac_phy_por(struct brcms_ac *ac);
void brcms_ac_resetcca(struct brcms_ac *ac);
int brcms_ac_phy_init(struct brcms_ac *ac, u16 chanspec);
int brcms_ac_phy_chanspec(struct brcms_ac *ac, u16 chanspec, bool first);
int brcms_ac_set_chanspec(struct brcms_ac *ac, u16 chanspec);
void brcms_ac_phy_log_init(struct brcms_ac *ac);
void brcms_ac_bw_log(struct brcms_ac *ac);
void brcms_ac_phy_check_tables(struct brcms_ac *ac);
void brcms_ac_carrier_hold(struct brcms_ac *ac, bool enter);
int brcms_ac_subband(struct brcms_ac *ac, u16 freq);

/* ac_rxgain.c: receive gains, carrier sense, RSSI (clean-room spec 12) */
#define AC_BFL_EXTLNA		0x00001000	/* boardflags bit 12 */
#define AC_BFL_EXTLNA_5GHZ	0x10000000	/* boardflags bit 28 */
int brcms_ac_rxtables_request(struct brcms_ac *ac);
void brcms_ac_rxtables_release(struct brcms_ac *ac);
void brcms_ac_wtables_request(struct brcms_ac *ac);
void brcms_ac_wtables_release(struct brcms_ac *ac);
bool brcms_ac_cs_ok(struct brcms_ac *ac, u16 cs, bool log);
u8 brcms_ac_max_bw(void);
void brcms_ac_rxchains(struct brcms_ac *ac);
void brcms_ac_force_rfseq(struct brcms_ac *ac, int n);	/* §3.8, n = 0 to 5 */
void brcms_ac_crsmin(struct brcms_ac *ac, u16 cs);
void brcms_ac_rxgain(struct brcms_ac *ac, u16 cs, bool first, bool band_chg);
void brcms_ac_rssi_gainerr(struct brcms_ac *ac, u16 cs);
s8 brcms_ac_rssi(struct brcms_ac *ac, const u8 *hdr, s8 *rxpwr);
void brcms_ac_rxgain_log(struct brcms_ac *ac, const char *when);

/* ac_rx.c: reception, MAC side (clean-room spec 11) */
struct brcms_ac_dd {
	__le32 ctrl1;
	__le32 ctrl2;
	__le32 addrlow;
	__le32 addrhigh;
};
int brcms_ac_rx_alloc(struct brcms_ac *ac);
void brcms_ac_rx_free(struct brcms_ac *ac);
void brcms_ac_amt_clear(struct brcms_ac *ac);
void brcms_ac_rx_lazy(struct brcms_ac *ac);
void brcms_ac_rx_dma_init(struct brcms_ac *ac);
int brcms_ac_rx_listen(struct brcms_ac *ac, const u8 *chans, int nch,
		       unsigned int ms);
void brcms_ac_amt_write(struct brcms_ac *ac, int n, const u8 *addr, u16 attr);
void brcms_ac_amt_read(struct brcms_ac *ac, int n, u32 *w0, u32 *w1);
void brcms_ac_amt_set_mac(struct brcms_ac *ac, const u8 *addr);
void brcms_ac_rx_dma_stop(struct brcms_ac *ac);
bool brcms_ac_fifo_errors(struct brcms_ac *ac);
void brcms_ac_rx_drain(struct brcms_ac *ac);
/* J9 pass 5 */
int brcms_ac_rx_drain_budget(struct brcms_ac *ac, int budget);
bool brcms_ac_rx_pending(struct brcms_ac *ac);
void brcms_ac_rx_zc_flush(struct brcms_ac *ac);
void brcms_ac_rx_mode(struct brcms_ac *ac, bool start);
unsigned int brcms_ac_rx_prof(void);
void brcms_ac_rxp_log(struct brcms_ac *ac, bool reset);
void brcms_ac_rxp_debugfs(struct brcms_ac *ac, struct dentry *dir);
/* J9 pass 13, part A: J9-39-S line (checksum marking), when ac_rx_csum */
void brcms_ac_rx_csum_stats(struct brcms_ac *ac);
/*
 * ac_rxpool.c, J9 pass 15 (ac_rx_zc = 3): mode at the start (after the
 * ring mode of pass 14; may set rx_zc to 0) and at the stop (after the
 * flush); entry of slot i (bus address, 0: none, post the coherent ring);
 * its page as an skb (data at the zone, empty; NULL if build_skb fails);
 * pages of the ring given back; J9-39-Z line.
 */
void brcms_ac_rxpool_mode(struct brcms_ac *ac, bool start);
dma_addr_t brcms_ac_rxpool_post(struct brcms_ac *ac, unsigned int i);
struct sk_buff *brcms_ac_rxpool_take(struct brcms_ac *ac, unsigned int i);
struct sk_buff *brcms_ac_rxpool_frag(struct brcms_ac *ac, unsigned int i,
				     const u8 *pre, unsigned int plen,
				     const u8 *body, unsigned int blen);
void brcms_ac_rxpool_flush(struct brcms_ac *ac);
void brcms_ac_rxpool_log(struct brcms_ac *ac, const char *when);
/* ac_dmaprobe.c: probe of the RX DMA coherence (J9 pass 10) */
void brcms_ac_probe_mode(struct brcms_ac *ac, bool start);
void brcms_ac_probe_flush(struct brcms_ac *ac);
dma_addr_t brcms_ac_probe_post(struct brcms_ac *ac, unsigned int i);
unsigned int brcms_ac_probe_len(struct brcms_ac *ac, unsigned int i,
				unsigned int *tries);
void brcms_ac_probe_frame(struct brcms_ac *ac, unsigned int i,
			  unsigned int take_len, bool giant);
void brcms_ac_probe_debugfs(struct brcms_ac *ac, struct dentry *dir);
static inline bool brcms_ac_probe_held(const struct brcms_ac *ac, unsigned int i)
{
	return ac->probe.book.held && brcms_ac_probex_held(&ac->probe.book, i);
}
/* ac_txprobe.c: probe of the TX DMA coherence (J9 pass 11, part A) */
void brcms_ac_txprobe_mode(struct brcms_ac *ac, bool start);
bool brcms_ac_txprobe_prep(struct brcms_ac *ac, struct sk_buff *skb,
			   unsigned int room, unsigned int hdrlen, bool clear,
			   struct brcms_ac_txprobe_slot *ps);
void brcms_ac_txprobe_drop(struct brcms_ac *ac,
			   struct brcms_ac_txprobe_slot *ps, bool one_desc);
void brcms_ac_txprobe_done(struct brcms_ac *ac,
			   struct brcms_ac_txprobe_slot *ps);
void brcms_ac_txprobe_ring_init(struct brcms_ac *ac);
void brcms_ac_txprobe_debugfs(struct brcms_ac *ac, struct dentry *dir);
/* ac_rxhi.c: reception into pages of high memory (J9 pass 11, part B) */
void brcms_ac_rxhi_mode(struct brcms_ac *ac, bool start);
void brcms_ac_rxhi_flush(struct brcms_ac *ac);
dma_addr_t brcms_ac_rxhi_post(struct brcms_ac *ac, unsigned int i);
unsigned int brcms_ac_rxhi_len(struct brcms_ac *ac, unsigned int i,
			       unsigned int *tries);
void brcms_ac_rxhi_frame(struct brcms_ac *ac, unsigned int i,
			 unsigned int len, bool giant);
void brcms_ac_rxhi_debugfs(struct brcms_ac *ac, struct dentry *dir);
int brcms_ac_rxhi_p5(struct brcms_ac *ac, char *b, size_t n);
static inline bool brcms_ac_rxhi_held(const struct brcms_ac *ac, unsigned int i)
{
	return ac->rxhi.held && ac->rxhi.s[i].pg;
}
/*
 * ac_coh.c: cache helpers and the coherent path (J9 pass 12). Memory below
 * 0x80000000 exists unless Linux runs at the native address of the RAM.
 */
static inline bool brcms_ac_low_memory(void)
{
	return (u64)PHYS_OFFSET < 0x80000000ull;
}
unsigned int brcms_ac_dcache_line(void);
bool brcms_ac_maint_broadcast(u32 *actlr);
bool brcms_ac_dma_coherent(struct brcms_ac *ac);
unsigned int brcms_ac_l1_clean(const void *va, unsigned int len);
unsigned int brcms_ac_full_clean(const void *va, unsigned int len);
void brcms_ac_coh_mode(struct brcms_ac *ac, bool start);
bool brcms_ac_coh_post(struct brcms_ac *ac, unsigned int i, dma_addr_t *pa);
void brcms_ac_coh_unslot(struct brcms_ac *ac, unsigned int i);
unsigned int brcms_ac_coh_len(struct brcms_ac *ac, unsigned int i,
			      unsigned int *tries);
bool brcms_ac_coh_frame(struct brcms_ac *ac, unsigned int i, unsigned int len,
			bool giant);
bool brcms_ac_coh_tx_map(struct brcms_ac *ac, struct sk_buff *skb,
			 unsigned int hlen, dma_addr_t *ppa);
void brcms_ac_coh_debugfs(struct brcms_ac *ac, struct dentry *dir);
int brcms_ac_coh_p5(struct brcms_ac *ac, char *b, size_t n);

/* ac_txpwr.c: TX gain, loop cut (clean-room specs 16, 16b); loop and guard (J8) */
void brcms_ac_txpwr_fixed(struct brcms_ac *ac, u16 cs);
bool brcms_ac_txpwr_check(struct brcms_ac *ac, const char *tag);
bool brcms_ac_txpwr_loop_cut(struct brcms_ac *ac);
u8 brcms_ac_txidx_fixed(struct brcms_ac *ac);
u8 brcms_ac_txidx_floor(struct brcms_ac *ac);
void brcms_ac_loop_open(struct brcms_ac *ac);
bool brcms_ac_loop_guard(struct brcms_ac *ac, const char *when);
void brcms_ac_loop_safety_cut(struct brcms_ac *ac, const char *why);
bool brcms_ac_loop_pause(struct brcms_ac *ac, u8 *kept);
void brcms_ac_loop_resume(struct brcms_ac *ac, const u8 *kept);
void brcms_ac_loop_poll_work(struct work_struct *w);
void brcms_ac_loop_status(struct brcms_ac *ac, unsigned int n);
void brcms_ac_loop_blk(struct brcms_ac *ac, u8 chains);	/* J8 pass 7, log */
void brcms_ac_loop_phy_init(struct brcms_ac *ac);
void brcms_ac_loop_window(struct brcms_ac *ac);
/* J8 pass 6: split of an index, and the fixed gain of the module put again */
void brcms_ac_txgain_of(struct brcms_ac *ac, u8 idx, struct brcms_ac_txgain *g);
void brcms_ac_txgain_restore(struct brcms_ac *ac);

/* ac_tssi.c: detector, idle measurement, targets (clean-room specs 28, 23), J8 pass 2 */
void brcms_ac_tssi_tables(struct brcms_ac *ac);
bool brcms_ac_tssi_on(void);
bool brcms_ac_tssi_loop_wanted(void);
bool brcms_ac_tssi_loop_wide(void);	/* J8 pass 4: ac_txpwr_loop_wide */
bool brcms_ac_tssi_log(void);
void brcms_ac_det_setup(struct brcms_ac *ac);
void brcms_ac_tssi_idle(struct brcms_ac *ac, const char *why);
void brcms_ac_tssi_chan(struct brcms_ac *ac, const char *why);
void brcms_ac_tssi_cal(struct brcms_ac *ac, const char *why);
void brcms_ac_tssi_turn(struct brcms_ac *ac);
void brcms_ac_tssi_debugfs(struct brcms_ac *ac, struct dentry *dir);
bool brcms_ac_tssi_trace(void);	/* ac_tssi_trace (clean-room spec 30 V1 to V4) */
/* J8 pass 4b, clean-room spec 34 §7 V3: one word of table 0x21 changed, loop cut */
const char *brcms_ac_t21_v3_set(struct brcms_ac *ac, unsigned int word,
				int val);
void brcms_ac_t21_v3_restore(struct brcms_ac *ac, const char *why);
void brcms_ac_safety_fail(struct brcms_ac *ac, const char *why);

/* ac_clm.c: country table read on the board, J8 pass 3 (clean-room spec 31) */
bool brcms_ac_clm_wanted(void);
void brcms_ac_clm_load(struct brcms_ac *ac);
void brcms_ac_clm_release(struct brcms_ac *ac);
int brcms_ac_clm_radar_flags(struct brcms_ac *ac, const char **why,
			     unsigned int *set);	/* J9 pass 3, clean-room spec 36b §5 */
void brcms_ac_clm_apply(struct brcms_ac *ac, u16 cs, s16 *tgt);
void brcms_ac_clm_debugfs(struct brcms_ac *ac, struct dentry *dir);
/* J8 pass 3b: per-frame attenuation (clean-room spec 16b §2.1, §3.1) */
u8 brcms_ac_clm_att(struct brcms_ac *ac, u8 type, u8 nch, u8 nss, u8 rank,
		    u8 cls, bool count);
void brcms_ac_clm_off(struct brcms_ac *ac, u16 cs, const char *why);
void brcms_ac_clm_stats(struct brcms_ac *ac, const char *when);
/* J8 pass 3c (clean-room spec 32): exclusion, opening condition, folds, M2 */
bool brcms_ac_clm_excl(struct brcms_ac *ac, u8 type, u8 nch, u8 nss, u8 rank,
		       u8 cls);
const char *brcms_ac_clm_loop_check(struct brcms_ac *ac);
const char *brcms_ac_clm_wide_check(struct brcms_ac *ac);	/* pass 4 */
u8 brcms_ac_ref_r500(struct brcms_ac *ac);
void brcms_ac_clm_fold(struct brcms_ac *ac, bool first, int how);
void brcms_ac_clm_m2(struct brcms_ac *ac, u8 prev, u8 now);

/* ac_pwrtest.c: bounded test frames of clean-room spec 32 §6 (F1, Z1 to Z4) */
bool brcms_ac_pt_wanted(void);
void brcms_ac_pt_debugfs(struct brcms_ac *ac, struct dentry *dir);
void brcms_ac_pt_stop(struct brcms_ac *ac);
void brcms_ac_pt_release(struct brcms_ac *ac);
bool brcms_ac_pt_take(struct brcms_ac *ac, struct sk_buff *skb, bool status,
		      bool acked);
int brcms_ac_pt_att(struct brcms_ac *ac, struct sk_buff *skb);

/* ac_tx.c: transmission, MAC side (clean-room specs 15, 15b), J5 test */
void brcms_ac_txfifo_init(struct brcms_ac *ac);
void brcms_ac_tx_log_initvals(struct brcms_ac *ac);
void brcms_ac_tx_bsinit_slot(struct brcms_ac *ac);
void brcms_ac_tx_bsinit_end(struct brcms_ac *ac);
int brcms_ac_tx_alloc(struct brcms_ac *ac);
void brcms_ac_tx_free(struct brcms_ac *ac);
void brcms_ac_tx_dma_init(struct brcms_ac *ac);
void brcms_ac_tx_dma_stop(struct brcms_ac *ac);
void brcms_ac_tx_mac_init(struct brcms_ac *ac);
void brcms_ac_tx_crs(struct brcms_ac *ac, bool log);
void brcms_ac_crs_sample(struct brcms_ac *ac);
void brcms_ac_rank_log(struct brcms_ac *ac);
void brcms_ac_tx_mac_up(struct brcms_ac *ac);
void brcms_ac_tx_a00_log(struct brcms_ac *ac, const char *when);
void brcms_ac_tx_bringup_end(struct brcms_ac *ac);
int brcms_ac_tx_burst(struct brcms_ac *ac);
bool brcms_ac_tx_wanted(void);
bool brcms_ac_rate_pwr_ok(struct brcms_ac *ac, const char *tag);

/* ac_xmit.c: transmission under mac80211 (clean-room specs 17, 15, 15b, 18) */
#define AC_RX_ATTR_BSSID_STA	0x8006	/* clean-room spec 18 §3.7 */
#define AC_RX_ATTR_BSSID	0x8002
void brcms_ac_xmit(struct brcms_ac *ac, struct ieee80211_sta *sta,
		   struct sk_buff *skb);
void brcms_ac_xmit_ex(struct brcms_ac *ac, struct ieee80211_sta *sta,
		      struct sk_buff *skb, bool defer);
/* J9 pass 17: sequence number already final; chain: MSDUs joined to skb */
void brcms_ac_xmit_drv(struct brcms_ac *ac, struct ieee80211_sta *sta,
		       struct sk_buff *skb, struct sk_buff *chain, bool defer);
unsigned int brcms_ac_tx_used(struct brcms_ac *ac, int fifo);
void brcms_ac_tx_kick(struct brcms_ac *ac);
void brcms_ac_txstatus(struct brcms_ac *ac);
void brcms_ac_tx_flush_rings(struct brcms_ac *ac);
bool brcms_ac_tx_idle(struct brcms_ac *ac);
void brcms_ac_chainmask_shm(struct brcms_ac *ac);
void brcms_ac_ratetable(struct brcms_ac *ac);
void brcms_ac_edcf_write(struct brcms_ac *ac, int fifo);
void brcms_ac_edcf_defaults(struct brcms_ac *ac);
void brcms_ac_retry_write(struct brcms_ac *ac);
void brcms_ac_txlmt_init(struct brcms_ac *ac);
void brcms_ac_set_slot(struct brcms_ac *ac, bool shortslot);
bool brcms_ac_chain_policy_ok(struct brcms_ac *ac);
unsigned int brcms_ac_tx_rates(void);
void brcms_ac_fb_limits_log(struct brcms_ac *ac);
void brcms_ac_fb_stats(struct brcms_ac *ac);
int brcms_ac_legacy_phy(struct brcms_ac *ac, u8 r500, unsigned int len,
			u8 *plcp, u16 *pc0, u16 *pc2);
u16 brcms_ac_rate_entry(struct brcms_ac *ac, u8 r500);
u8 brcms_ac_chains1(struct brcms_ac *ac);
u8 brcms_ac_legacy_att(struct brcms_ac *ac, u8 r500);
void brcms_ac_rate_att_write(struct brcms_ac *ac);
bool brcms_ac_chainmask_ok(struct brcms_ac *ac, u16 *w);
void brcms_ac_tx_hold(struct brcms_ac *ac, bool on);
unsigned int brcms_ac_tx_pending03(struct brcms_ac *ac);
int brcms_ac_band_idx(struct brcms_ac *ac, u8 r500);

/* ac_ap.c: access point, MAC side (clean-room spec 19) */
#define AC_M_TXBCNFRM		0x0ea	/* microcode counters (19 §4.4) */
void brcms_ac_ap_log_d1(struct brcms_ac *ac);
int brcms_ac_ap_prepare(struct brcms_ac *ac);
int brcms_ac_ap_write_all(struct brcms_ac *ac);
bool brcms_ac_ap_d15(struct brcms_ac *ac);
void brcms_ac_ap_log_d5(struct brcms_ac *ac);
void brcms_ac_ap_d4(struct brcms_ac *ac);
void brcms_ac_bcn_update(struct brcms_ac *ac);
void brcms_ac_ap_rate_words(struct brcms_ac *ac);
void brcms_ac_prs_write(struct brcms_ac *ac);
int brcms_ac_bcn_pc1_check(struct brcms_ac *ac);
void brcms_ac_ap_counters(struct brcms_ac *ac, const char *when);
void brcms_ac_ap_hf_update(struct brcms_ac *ac);

/* ac_ampdu.c: A-MPDU aggregation by the microcode (clean-room spec 20) */
#define AC_MHF3_AMPDU		0x0040	/* host flags word 3 bit 6 (20 §3.1) */
#define AC_TXC0_AMPDU		0x0040	/* first MAC control word bit 6 */
#define AC_TXC1_ALONE		0x0004	/* second word bit 2: session frame alone */
#define AC_TXC0_BURST		0x0400	/* first word bit 10, burst (20 §3.3) */

/* What the transmit path does with a frame (clean-room spec 20 §3.3) */
enum brcms_ac_agg_kind {
	AC_AGG_NONE,		/* out of any session */
	AC_AGG_ALONE,		/* frame of a session, not aggregatable */
	AC_AGG_YES,		/* aggregatable: bit 6 and the final block */
};

struct brcms_ac_agg_hdr {
	enum brcms_ac_agg_kind kind;
	u8 tid;
	u8 maxn;		/* 0x66 and 0x67 */
	u16 durdens;		/* 0x68 */
	u8 win;			/* session window; 0x6A = win - 1 */
	bool rts;		/* RTS asked in the rate block (§3.3) */
};

u16 brcms_ac_ampdu_hf3(struct brcms_ac *ac);
void brcms_ac_ampdu_shm_init(struct brcms_ac *ac);
void brcms_ac_ampdu_tpl_mac(struct brcms_ac *ac, const u8 *addr);
void brcms_ac_ampdu_log_e1(struct brcms_ac *ac);
void brcms_ac_ampdu_classify(struct brcms_ac *ac, struct ieee80211_sta *sta,
			     struct sk_buff *skb, bool ht_rate,
			     struct brcms_ac_agg_hdr *ag);
bool brcms_ac_ampdu_burst(struct ieee80211_sta *sta,
			  const struct brcms_ac_agg_hdr *ag, bool fast, u8 nss);
bool brcms_ac_ampdu_log_more(struct brcms_ac *ac);
void brcms_ac_ampdu_log_status(struct brcms_ac *ac, const char *tag,
			       const u32 *a, const u32 *b, const char *more);
void brcms_ac_ampdu_stats(struct brcms_ac *ac, bool baseline);
int brcms_ac_ampdu_action(struct ieee80211_hw *hw, struct ieee80211_vif *vif,
			  struct ieee80211_ampdu_params *p);
void brcms_ac_ampdu_rx(struct brcms_ac *ac, const u8 *plcp, bool null_plcp,
		       bool vht, struct ieee80211_rx_status *rx);
void brcms_ac_ampdu_register(struct brcms_ac *ac);

/* ac_key.c: key table and CCMP-128 by the core (clean-room spec 24, J6b) */
#define AC_KEY_ALGO_CCMP	5	/* core rev >= 40 (clean-room spec 24 §1) */
#define AC_TXH_KEY_ALGO		0x64	/* algorithm << 4 (clean-room spec 24 §3.4) */
#define AC_TXH_KEY_SLOT		0x65
#define AC_RXS_DECATMPT		0x0008	/* RxStatus1 bit 3 (clean-room spec 24 §3.6) */
#define AC_RXS_DECERR		0x0010	/* RxStatus1 bit 4 */
#define AC_RXS_SECKINDX(rs1)	(((rs1) >> 5) & 0x3f)	/* bits 10:5 (§8 q. 2) */
bool brcms_ac_hwcrypt(void);
void brcms_ac_key_init(struct brcms_ac *ac);
int brcms_ac_key_set(struct brcms_ac *ac, struct ieee80211_vif *vif,
		     struct ieee80211_sta *sta, struct ieee80211_key_conf *key);
int brcms_ac_key_del(struct brcms_ac *ac, struct ieee80211_key_conf *key);
void brcms_ac_key_forget_all(struct brcms_ac *ac);
int brcms_ac_key_tx_slot(struct brcms_ac *ac, struct ieee80211_tx_info *info);
bool brcms_ac_key_tx_post(struct brcms_ac *ac, struct ieee80211_tx_info *info,
			  int s);
void brcms_ac_key_tx_taken(struct brcms_ac *ac, const u8 *txh);
void brcms_ac_key_rx(struct brcms_ac *ac, u16 rs1, struct sk_buff *skb,
		     struct ieee80211_rx_status *rx, bool *drop);
void brcms_ac_key_stats(struct brcms_ac *ac);

/* ac_temp.c: temperature, thermal protection, periodic calibration (clean-room spec 28) */
void brcms_ac_temp_tables(struct brcms_ac *ac);
void brcms_ac_temp_start(struct brcms_ac *ac);
void brcms_ac_temp_full_req(struct brcms_ac *ac, const char *why);
void brcms_ac_phy_watchdog(struct brcms_ac *ac);
void brcms_ac_temp_upd(struct brcms_ac *ac);
u8 brcms_ac_temp_removed(struct brcms_ac *ac);
u8 brcms_ac_tx_inservice(struct brcms_ac *ac);
u8 brcms_ac_tx_nss(struct brcms_ac *ac);
void brcms_ac_txc_work(struct work_struct *w);
void brcms_ac_txc_resume(struct brcms_ac *ac, const char *how);
bool brcms_ac_vht_ie_bound(struct brcms_ac *ac, u8 *ies, unsigned int len);
void brcms_ac_temp_debugfs(struct brcms_ac *ac);
/* auxiliary converter, shared with the idle measurement (clean-room spec 28 §3.3) */
struct brcms_ac_rd_prep {
	u16 b1_19e;
	u16 b9_40f;
	u16 r394;
};
void brcms_ac_aux_prepare(struct brcms_ac *ac, struct brcms_ac_rd_prep *p);
void brcms_ac_aux_undo(struct brcms_ac *ac, const struct brcms_ac_rd_prep *p);
void brcms_ac_aux_pulse(struct brcms_ac *ac, u8 mask);
void brcms_ac_probe_sel(struct brcms_ac *ac, int c);
int brcms_ac_aux_val(u16 raw);
u8 brcms_ac_rx_chains(struct brcms_ac *ac);

/* ac_noise.c: noise measurement by the microcode (clean-room spec 28b §3.5) */
#define AC_MI_BG_NOISE		0x00040000	/* MI_BG_NOISE, bit 18 */
struct seq_file;
void brcms_ac_noise_start(struct brcms_ac *ac);
void brcms_ac_noise_request(struct brcms_ac *ac, u8 motive);
void brcms_ac_noise_watchdog(struct brcms_ac *ac);
void brcms_ac_noise_irq(struct brcms_ac *ac);
void brcms_ac_noise_show(struct brcms_ac *ac, struct seq_file *s);

/* ac_crs.c: carrier sense threshold calibration (J8 pass 5, clean-room spec 33) */
extern const u16 brcms_ac_crs_regs[8];
const u8 *brcms_ac_crs_tbl(struct brcms_ac *ac, u16 cs);	/* ac_rxgain.c */
bool brcms_ac_crs_on(void);
void brcms_ac_crs_put(struct brcms_ac *ac, u8 thr0, s8 d1, s8 d2);
bool brcms_ac_crs_tune(struct brcms_ac *ac, u16 cs, const u8 *tbl, int essay);
void brcms_ac_crs_tune_done(struct brcms_ac *ac, const u8 *tbl);
void brcms_ac_crs_turn(struct brcms_ac *ac);
void brcms_ac_crs_scan(struct brcms_ac *ac);
void brcms_ac_crs_debugfs(struct brcms_ac *ac, struct dentry *dir);
void brcms_ac_temp_debugfs_remove(struct brcms_ac *ac);

/* ac_radar.c: radar detector of the AC-PHY, reception only (J9, clean-room spec 36) */
struct brcms_ac_radar;
void brcms_ac_radar_load(struct brcms_ac *ac);
void brcms_ac_radar_release(struct brcms_ac *ac);
void brcms_ac_radar_phy_init(struct brcms_ac *ac);
void brcms_ac_radar_tune(struct brcms_ac *ac, u16 prev);
void brcms_ac_radar_start(struct brcms_ac *ac);
void brcms_ac_radar_stop(struct brcms_ac *ac);
void brcms_ac_radar_down(struct brcms_ac *ac);
void brcms_ac_radar_turn(struct brcms_ac *ac);
void brcms_ac_radar_debugfs(struct brcms_ac *ac, struct dentry *dir);
void brcms_ac_radar_halt(struct brcms_ac *ac, const char *why);	/* pass 8 */

/* ac_listen.c: listen-only channels 52 to 64, 100 to 140 (J9 pass 8) */
bool brcms_ac_listen_param(void);
bool brcms_ac_listen_chan(struct brcms_ac *ac, unsigned int ch);
const char *brcms_ac_listen_refuse(struct brcms_ac *ac, int path);
bool brcms_ac_listen_tx_drop(struct brcms_ac *ac);
const char *brcms_ac_listen_tune_begin(struct brcms_ac *ac, u16 cs);
void brcms_ac_listen_start(struct brcms_ac *ac);
void brcms_ac_listen_leave(struct brcms_ac *ac, const char *why);
void brcms_ac_listen_enter(struct brcms_ac *ac, const char *why);
void brcms_ac_listen_hw_init(struct brcms_ac *ac);
void brcms_ac_listen_down(struct brcms_ac *ac);
void brcms_ac_listen_turn(struct brcms_ac *ac);
void brcms_ac_listen_debugfs(struct brcms_ac *ac, struct dentry *dir);
void brcms_ac_apply_mode(struct brcms_ac *ac);			/* ac_mac80211.c */
u8 brcms_ac_tx_fifo_suspend(struct brcms_ac *ac, bool on, u32 *chn);	/* ac_tx.c */
u8 brcms_ac_tx_fifo_se(struct brcms_ac *ac);			/* ac_tx.c */
void brcms_ac_amt_read(struct brcms_ac *ac, int n, u32 *w0, u32 *w1);

/* ac_iqcal.c: IQ calibrations, one pass at the BSS start (J8 pass 6, clean-room spec 27) */
struct brcms_ac_iqcal;
void brcms_ac_iqcal_load(struct brcms_ac *ac);
void brcms_ac_iqcal_release(struct brcms_ac *ac);
void brcms_ac_iqcal_bss(struct brcms_ac *ac);
void brcms_ac_iqcal_phy_init(struct brcms_ac *ac);
void brcms_ac_iqcal_tune(struct brcms_ac *ac);		/* J9 pass 26 */
void brcms_ac_iqcal_stats(struct brcms_ac *ac);		/* J9 pass 26 */
void brcms_ac_iqcal_full(struct brcms_ac *ac, const char *why);

/* ac_clm.c, J9 pass 4 (clean-room spec 37 §3.2, §3.6, §3.9, F6) */
int brcms_ac_clm_code_att(struct brcms_ac *ac, unsigned int code, u8 cls,
			  bool *nolim);
int brcms_ac_clm_bf_permitted(struct brcms_ac *ac, const char **why);
void brcms_ac_clm_f6_log(struct brcms_ac *ac);

/* ac_bf.c: STBC and beamforming, J9 pass 4 (clean-room spec 37) */
struct brcms_ac_bf;
enum brcms_ac_bfc {		/* counters of the TX path (ac_xmit.c) */
	AC_BFC_STBC,		/* blocks 0 sent in STBC */
	AC_BFC_STBC_PEER,	/* one-stream block, peer without RX STBC */
	AC_BFC_STBC_NOTBL,	/* table not in service: no STBC */
	AC_BFC_STBC_NOLIM,	/* STBC code without a limit: no STBC */
	AC_BFC_STBC_EXCL,	/* STBC code excluded with the loop open */
	AC_BFC_STBC_RAISED,	/* STBC attenuation raised to the ordinary one */
	AC_BFC_BF,		/* blocks 0 sent beamformed */
	AC_BFC_BF_RATE,		/* rate not admitted (three streams) */
	AC_BFC_BF_CHAINS,	/* fewer than three chains in service */
	AC_BFC_BF_NOTBL,
	AC_BFC_BF_NOLIM,
	AC_BFC_BF_EXCL,
	AC_BFC_BF_RAISED,	/* a1 raised to the ordinary three-chain code */
	AC_BFC_BF_GAIN,		/* gain test failed (§3.6 step 4) */
	AC_BFC_BAD,		/* STBC or beamforming to a peer that does not
				 * announce it, or on a group frame: must stay 0 */
	AC_BFC_N
};
bool brcms_ac_bf_logs(void);
bool brcms_ac_stbc_tx(void);
void brcms_ac_bf_load(struct brcms_ac *ac);
void brcms_ac_bf_release(struct brcms_ac *ac);
void brcms_ac_bf_caps(struct brcms_ac *ac, struct ieee80211_sta_ht_cap *ht,
		      struct ieee80211_sta_vht_cap *vht, int ntx);
void brcms_ac_bf_up(struct brcms_ac *ac);
void brcms_ac_bf_down(struct brcms_ac *ac);
void brcms_ac_bf_sta(struct brcms_ac *ac, struct ieee80211_vif *vif,
		     struct ieee80211_sta *sta, enum ieee80211_sta_state old,
		     enum ieee80211_sta_state new);
void brcms_ac_bf_key_amt(struct brcms_ac *ac, int entry, const u8 *addr);
void brcms_ac_bf_txchains(struct brcms_ac *ac, u8 prev, u8 now);
void brcms_ac_bf_turn(struct brcms_ac *ac);
void brcms_ac_bf_rx(struct brcms_ac *ac, const u8 *fr, unsigned int len,
		    const struct ieee80211_rx_status *rx);
void brcms_ac_bf_stats(struct brcms_ac *ac);
void brcms_ac_bf_debugfs(struct brcms_ac *ac, struct dentry *dir);
int brcms_ac_bf_tx_link(struct brcms_ac *ac, struct ieee80211_sta *sta);
void brcms_ac_bf_cnt(struct brcms_ac *ac, enum brcms_ac_bfc c);
void brcms_ac_bf_tx_status(struct brcms_ac *ac, u16 pc0, u16 pc2,
			   unsigned int n, unsigned int acked);
bool brcms_ac_bf_log_hdr(struct brcms_ac *ac, bool bf);

/* ac_mac80211.c: registration and operations (clean-room specs 17, 18) */
int brcms_ac_hw_alloc(struct bcma_device *core, struct brcms_ac **pac);
int brcms_ac_hw_register(struct brcms_ac *ac);
void brcms_ac_hw_unregister(struct brcms_ac *ac);
void brcms_ac_hw_free(struct brcms_ac *ac);
void brcms_ac_rx_deliver(struct brcms_ac *ac, u8 *buf, unsigned int len);
void brcms_ac_intmask_apply(struct brcms_ac *ac);

/*
 * ac_rx.c: status of a frame from a receive header and a PLCP, then handed
 * to mac80211 (clean-room spec 11 §3.6 to §3.8); amsdu: a rebuilt A-MSDU (clean-room spec 38
 * §3.12), protected and not decrypted by the core: dropped.
 */
enum {
	AC_RXUP_OK,		/* handed to mac80211 */
	AC_RXUP_RATE,		/* rate not known: dropped */
	AC_RXUP_MIC,		/* bits 3 and 4 of RxStatus1: dropped */
	AC_RXUP_NODEC,		/* A-MSDU protected, not decrypted: dropped */
};
int brcms_ac_rx_up(struct brcms_ac *ac, u8 *hdr, const u8 *plcp,
		   struct sk_buff *skb, bool amsdu);
/*
 * J9 pass 6b: the two halves of brcms_ac_rx_up. rx_stat fills the receive
 * status of skb and returns AC_RXUP_*, without freeing it; rx_hand counts
 * the frame and hands it to mac80211. rx_zc_skb: with ac_rx_zc = 2, the skb
 * of a slot leaves the ring (synchronised by the drain).
 */
int brcms_ac_rx_stat(struct brcms_ac *ac, u8 *hdr, const u8 *plcp,
		     struct sk_buff *skb, bool amsdu);
void brcms_ac_rx_hand(struct brcms_ac *ac, struct sk_buff *skb);
struct sk_buff *brcms_ac_rx_zc_skb(struct brcms_ac *ac, int slot);

/* ac_amsdu.c: A-MSDU reception, J9 pass 6 (clean-room spec 38) */
struct brcms_ac_amsdu;
void brcms_ac_amsdu_register(struct brcms_ac *ac);
void brcms_ac_amsdu_mode(struct brcms_ac *ac, bool start);
void brcms_ac_amsdu_reset(struct brcms_ac *ac);
unsigned int brcms_ac_amsdu_stage(struct brcms_ac *ac);
void brcms_ac_amsdu_zero(struct brcms_ac *ac);
void brcms_ac_amsdu_giant(struct brcms_ac *ac, const u8 *hdr, unsigned int len);
void brcms_ac_amsdu_other(struct brcms_ac *ac, const u8 *hdr, unsigned int len);
void brcms_ac_amsdu_piece(struct brcms_ac *ac, u8 *hdr, unsigned int len,
			  int slot);
void brcms_ac_amsdu_stats(struct brcms_ac *ac);
/*
 * J9 pass 21 (clean-room spec 38b, C2 and C3): each buffer taken from the ring under
 * mac80211, in the order of the ring, before it is decoded; buf: the buffer
 * (its header synchronised), len: RxFrameSize (that of the first buffer for
 * a giant, 0 otherwise when there is none), wait: microseconds waited for
 * its length.
 */
enum {
	AC_P21_FRAME,		/* a frame in one buffer */
	AC_P21_GIANT,		/* the first buffer of a frame longer than one */
	AC_P21_ZERO,		/* RxFrameSize still zero after the wait */
	AC_P21_STALE,		/* ac_rx_nowrite: header still that of the last */
};
void brcms_ac_amsdu_ring(struct brcms_ac *ac, unsigned int slot, const u8 *buf,
			 unsigned int len, int kind, unsigned int wait);
/* J9 pass 21 (C4): MCTL_KEEPBADFCS asked for this radio (ac_rx_keepbadfcs) */
bool brcms_ac_amsdu_keepbadfcs(struct brcms_ac *ac);

/* J9 pass 24 (ac_rxst.c): received MPDUs by rate and by chain */
void brcms_ac_rxst_mode(struct brcms_ac *ac, bool start);
void brcms_ac_rxst_ring_reset(struct brcms_ac *ac);
void brcms_ac_rxst_turn(struct brcms_ac *ac);
void brcms_ac_rxst_buf(struct brcms_ac *ac, const u8 *buf, unsigned int len);
void brcms_ac_rxst_sta(struct brcms_ac *ac, const u8 *addr, bool assoc);

/* ac_rxgain.c, J9 pass 25 (clean-room spec 42 §3.3 step 6, §3.6) */
void brcms_ac_lna_limits(struct brcms_ac *ac, u8 l1, u8 l2);
void brcms_ac_lna_limits_read(struct brcms_ac *ac, u8 *l);
void brcms_ac_rxgain_redo(struct brcms_ac *ac, u16 cs);
void brcms_ac_dsn_put(struct brcms_ac *ac, u16 cs, unsigned int D, u8 floor,
		      u8 thr0);
u8 brcms_ac_dsn_crs_lo(unsigned int D, u8 floor);
int brcms_ac_initgain_db(struct brcms_ac *ac, int c);
/* ac_dsn.c, J9 pass 25 */
void brcms_ac_dsn_start(struct brcms_ac *ac);
void brcms_ac_dsn_tune_pre(struct brcms_ac *ac, u16 cs);
void brcms_ac_dsn_tune_post(struct brcms_ac *ac, u16 cs);
void brcms_ac_dsn_turn(struct brcms_ac *ac);
void brcms_ac_dsn_scan(struct brcms_ac *ac);
void brcms_ac_dsn_stats(struct brcms_ac *ac);
void brcms_ac_dsn_rx(struct brcms_ac *ac, const u8 *fr, unsigned int flen,
		     s8 rssi);
void brcms_ac_dsn_debugfs(struct brcms_ac *ac, struct dentry *dir);
void brcms_ac_rxst_stats(struct brcms_ac *ac);

/* ac_txp.c: cost of the transmission, A-MSDU in transmission (J9 pass 7) */
unsigned int brcms_ac_tx_prof(void);
void brcms_ac_txp_register(struct brcms_ac *ac);
void brcms_ac_txp_reset(struct brcms_ac *ac);
void brcms_ac_txp_log(struct brcms_ac *ac, bool reset);
void brcms_ac_txp_debugfs(struct brcms_ac *ac, struct dentry *dir);
bool brcms_ac_can_amsdu(struct ieee80211_hw *hw, struct sk_buff *head,
			struct sk_buff *skb);
int brcms_ac_amsdu_tx_kind(const u8 *wh, unsigned int len);
void brcms_ac_amsdu_tx_posted(struct brcms_ac *ac, const u8 *p,
			      unsigned int blen, int kslot, u8 type, u8 mcs,
			      u8 nss, u8 bw, u16 c0, u16 c1, bool agg);
/*
 * J9 pass 17b: the same for an A-MSDU on several descriptors, its subframes
 * walked over the segments (n, their first lengths sl, layout ok) under
 * txlock; ra: its receiver; blen: the whole frame.
 */
void brcms_ac_amsdu_tx_posted_seg(struct brcms_ac *ac, const u8 *ra, bool prot,
				  unsigned int blen, unsigned int n,
				  const u16 *sl, bool ok, int kslot, u8 type,
				  u8 mcs, u8 nss, u8 bw, u16 c0, u16 c1,
				  bool agg);
bool brcms_ac_amsdu_tx_logging(struct brcms_ac *ac);	/* J9 pass 27 */
void brcms_ac_amsdu_tx_status(struct brcms_ac *ac, int kind, bool agg,
			      bool ack, unsigned int tries, u8 supr);
void brcms_ac_amsdu_tx_stats(struct brcms_ac *ac);

/* ac_txpush.c: push of the transmit queues, aggregates (J9 pass 16) */
void brcms_ac_push_register(struct brcms_ac *ac);
void brcms_ac_push_stop(struct brcms_ac *ac);
void brcms_ac_wake_tx_queue(struct ieee80211_hw *hw, struct ieee80211_txq *txq);
void brcms_ac_push_reset(struct brcms_ac *ac);
void brcms_ac_push_log(struct brcms_ac *ac);
void brcms_ac_push_debugfs(struct brcms_ac *ac, struct dentry *dir);
unsigned int brcms_ac_tx_lim(int fifo);
unsigned int brcms_ac_tx_kick_n(void);
bool brcms_ac_agg_stat(void);
void brcms_ac_push_post(struct brcms_ac *ac, struct brcms_ac_txq *tq,
			struct ieee80211_sta *sta, unsigned int slot,
			unsigned int used, bool agg, bool new_run, u8 tid,
			u16 air);
void brcms_ac_push_taken(struct brcms_ac *ac, struct brcms_ac_txq *tq,
			 unsigned int slot);
void brcms_ac_push_close(struct brcms_ac *ac, unsigned int cause,
			 unsigned int got, u32 age_us, u32 bytes, int gap,
			 u32 lat_us, u32 next_sub);
/* J9 pass 18, part B: stops and wakes of the mac80211 data queues */
unsigned int brcms_ac_tx_wake_gap(unsigned int lim);
bool brcms_ac_tx_wake_batch(void);
void brcms_ac_push_status_end(struct brcms_ac *ac);
void brcms_ac_push_kick_all(struct brcms_ac *ac);
/* J9 pass 22: the work of the round queued (mode 3: on its CPU), any mode */
void brcms_ac_push_queue(struct brcms_ac *ac);
/* J9 pass 17 */
u32 brcms_ac_tx_air_lim(void);
void brcms_ac_push_msdu(struct brcms_ac *ac, const u8 *wh, unsigned int blen,
			bool by_drv, unsigned int nsub);
/* J9 pass 17b: checksum state of the MSDUs of a frame, MPDU on nseg */
void brcms_ac_push_cs(struct brcms_ac *ac, const struct sk_buff *skb,
		      unsigned int nseg);

/* J9 pass 19, part B: deposit by lots (ac_txpush.c) */
void brcms_ac_push_lot_status(struct brcms_ac *ac);
/* J9 pass 19, part A: ac_agghw.c */
bool brcms_ac_agghw_on(void);
void brcms_ac_agghw_init_q(struct brcms_ac *ac, unsigned int i);
void brcms_ac_agghw_start(struct brcms_ac *ac);
void brcms_ac_agghw_post(struct brcms_ac *ac, int fifo, unsigned int used);
void brcms_ac_agghw_status(struct brcms_ac *ac, int fifo, unsigned int got,
			   unsigned int used, int cause);
void brcms_ac_agghw_log(struct brcms_ac *ac);
/* J9 pass 19, part B: lot of a session, ac_ampdu.c (0: not aggregated) */
unsigned int brcms_ac_ampdu_lot_n(struct brcms_ac *ac, struct ieee80211_sta *sta,
				  u8 tid, unsigned int *win);
/* J9 pass 19, part C: ac_amsdu.c */
unsigned int brcms_ac_amsdu_rx_param(void);

/* ac_txamsdu.c: A-MSDUs formed by the driver (J9 pass 17, part B) */
void brcms_ac_adrv_register(struct brcms_ac *ac);
void brcms_ac_adrv_reset(struct brcms_ac *ac);
void brcms_ac_sn_fix(struct brcms_ac *ac, struct ieee80211_sta *sta,
		     struct sk_buff *skb);
unsigned int brcms_ac_adrv_feed(struct brcms_ac *ac, struct ieee80211_txq *txq,
				struct sk_buff *skb);
unsigned int brcms_ac_adrv_round_end(struct brcms_ac *ac);
bool brcms_ac_adrv_tx(struct brcms_ac *ac, struct ieee80211_sta *sta,
		      struct sk_buff *skb);
void brcms_ac_adrv_status(struct brcms_ac *ac);
void brcms_ac_adrv_drain(struct brcms_ac *ac, struct ieee80211_sta *sta,
			 bool post);
void brcms_ac_adrv_log(struct brcms_ac *ac);
/*
 * J9 pass 17b, at the post of an A-MSDU of the driver (skb->next: the MSDUs
 * joined): shape decides between the form without copy (*nseg descriptors,
 * *extra bytes behind the first buffer) and the copy into the first buffer
 * (*nseg = 1, *extra = 0); false when the copy found no memory. zc_map
 * writes the segments and maps them (txlock held, after every refusal);
 * zc_undo puts the headers of the joined MSDUs back.
 */
bool brcms_ac_adrv_shape(struct brcms_ac *ac, struct sk_buff *skb,
			 unsigned int *nseg, u32 *extra);
bool brcms_ac_adrv_zc_map(struct brcms_ac *ac, struct sk_buff *skb,
			  unsigned int room, unsigned int nseg, dma_addr_t *pa,
			  u16 *slen, unsigned int *nsub, u16 *sl, bool *ok);
void brcms_ac_adrv_zc_undo(struct sk_buff *skb, unsigned int nj);

/*
 * ac_txfl.c, J9 pass 27: frames of mac80211 with a frag_list. register:
 * before ieee80211_register_hw (ac_tx_fraglist, TX_FRAG_LIST,
 * max_tx_fragments). shape: at the post, before any byte past the head is
 * read: *nseg segments (1: linear, made so here when it had a list and
 * cannot go on its segments); false when the copy found no memory (refuse
 * the frame). flatten: the copy at the post, under no lock, for cause why.
 * map: segments 1 to nseg - 1 mapped (txlock held), pa[k] and slen[k]; with
 * walk, the subframes read over the segments (nsub, sl[4], ok); false:
 * nothing left mapped. unmap: the segments of slot i at the status.
 */
void brcms_ac_txfl_register(struct brcms_ac *ac);
bool brcms_ac_txfl_shape(struct brcms_ac *ac, struct sk_buff *skb,
			 unsigned int *nseg);
bool brcms_ac_txfl_flatten(struct brcms_ac *ac, struct sk_buff *skb,
			   enum brcms_ac_txflx_why why);
bool brcms_ac_txfl_map(struct brcms_ac *ac, struct sk_buff *skb,
		       unsigned int room, unsigned int nseg, dma_addr_t *pa,
		       u16 *slen, bool walk, unsigned int *nsub, u16 *sl,
		       bool *ok);
void brcms_ac_txfl_posted(struct brcms_ac *ac, unsigned int nseg, u32 bytes,
			  bool was_fl);
void brcms_ac_txfl_log(struct brcms_ac *ac);
void brcms_ac_txfl_reset(struct brcms_ac *ac);
int brcms_ac_tx_slots_alloc(struct brcms_ac *ac);
void brcms_ac_tx_slots_free(struct brcms_ac *ac);

/*
 * ac_rxf.c, J9 pass 28: the fast receive path of mac80211. register: before
 * ieee80211_register_hw (ac_rx_fast: SUPPORTS_REORDERING_BUFFER,
 * AP_LINK_PS); unregister: after it. hand: a frame of the ring to mac80211
 * (consumed), from brcms_ac_rx_hand. poll: from each NAPI poll, releases on
 * time. ampdu: RX_START (start) and RX_STOP of a session. sta_gone: from
 * sta_pre_rcu_remove. key_rx: the slot of the frame being worked out
 * (-1: none). log: line of the statistics period.
 */
void brcms_ac_rxf_register(struct brcms_ac *ac);
void brcms_ac_rxf_unregister(struct brcms_ac *ac);
void brcms_ac_rxf_hand(struct brcms_ac *ac, struct sk_buff *skb);
void brcms_ac_rxf_poll(struct brcms_ac *ac);
int brcms_ac_rxf_ampdu(struct brcms_ac *ac, struct ieee80211_sta *sta, u8 tid,
		       bool start, u16 ssn, u16 size);
void brcms_ac_rxf_sta_gone(struct brcms_ac *ac, struct ieee80211_sta *sta);
void brcms_ac_rxf_log(struct brcms_ac *ac);
bool brcms_ac_rxf_wanted(struct brcms_ac *ac);

/* ac_nvram.c: board calibration (clean-room spec 10) */
int brcms_ac_nvram_read(struct brcms_ac *ac);
void brcms_ac_nvram_log(struct brcms_ac *ac);

/* ac_main.c: attach of an AC core */
int brcms_ac_probe(struct bcma_device *core);
void brcms_ac_remove(struct bcma_device *core);

static inline bool brcms_ac_core(struct bcma_device *core)
{
	return core->id.rev >= 40;
}

#endif /* _BRCMS_AC_H_ */
