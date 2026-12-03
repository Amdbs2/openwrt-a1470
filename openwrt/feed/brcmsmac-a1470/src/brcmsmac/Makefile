#
# Makefile fragment for Broadcom 802.11n Networking Device Driver
#
# Copyright (c) 2010 Broadcom Corporation
#
# Permission to use, copy, modify, and/or distribute this software for any
# purpose with or without fee is hereby granted, provided that the above
# copyright notice and this permission notice appear in all copies.
#
# THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
# WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
# MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR ANY
# SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
# WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN ACTION
# OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF OR IN
# CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.

ccflags-y := \
	-I $(src) \
	-I $(src)/phy \
	-I $(src)/../include

brcmsmac-y := \
	mac80211_if.o \
	ucode_loader.o \
	ampdu.o \
	antsel.o \
	channel.o \
	main.o \
	phy_shim.o \
	pmu.o \
	rate.o \
	stf.o \
	aiutils.o \
	phy/phy_cmn.o \
	phy/phy_lcn.o \
	phy/phy_n.o \
	phy/phytbl_lcn.o \
	phy/phytbl_n.o \
	phy/phy_qmath.o \
	dma.o \
	brcms_trace_events.o \
	debug.o \
	ac_hw.o \
	ac_phy.o \
	ac_ucode.o \
	ac_nvram.o \
	ac_tables.o \
	ac_radio.o \
	ac_phyinit.o \
	ac_rxgain.o \
	ac_rx.o \
	ac_txpwr.o \
	ac_tx.o \
	ac_xmit.o \
	ac_ampdu.o \
	ac_ap.o \
	ac_key.o \
	ac_temp.o \
	ac_noise.o \
	ac_crs.o \
	ac_dsnx.o \
	ac_iqrx.o \
	ac_dsn.o \
	ac_tssi.o \
	ac_clm.o \
	ac_pwrtest.o \
	ac_radar.o \
	ac_dfs.o \
	ac_radar_filt.o \
	ac_radar_burst.o \
	ac_listen_rule.o \
	ac_listen.o \
	ac_iqcal.o \
	ac_bfx.o \
	ac_bf.o \
	ac_amsdux.o \
	ac_amsdu.o \
	ac_txp.o \
	ac_txpushx.o \
	ac_txpush.o \
	ac_agghw.o \
	ac_txamsdu.o \
	ac_txflx.o \
	ac_txfl.o \
	ac_rxfx.o \
	ac_rxf.o \
	ac_keyx.o \
	ac_dmaprobex.o \
	ac_dmaprobe.o \
	ac_txprobe.o \
	ac_rxhi.o \
	ac_coh.o \
	ac_rxcsumx.o \
	ac_rxlenx.o \
	ac_rxfragx.o \
	ac_rxpool.o \
	ac_rxstx.o \
	ac_rxst.o \
	ac_mac80211.o \
	ac_main.o

brcmsmac-$(CPTCFG_BRCMSMAC_LEDS) += led.o

obj-$(CPTCFG_BRCMSMAC)	+= brcmsmac.o
