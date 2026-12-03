# SPDX-License-Identifier: GPL-2.0-only
#
# brcmsmac hors arbre pour l'Apple AirPort Time Capsule A1470 (BCM4360).
#
# src/ part d'une copie intacte de brcmsmac, brcmutil et brcm80211/include tirés de
# backports 7.2 tel que préparé par package/kernel/mac80211 (licence ISC).
# Les écarts par rapport à cette copie se lisent par git log/diff sur src/.
#
include $(TOPDIR)/rules.mk

PKG_NAME:=brcmsmac-a1470
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-or-later ISC
PKG_BUILD_PARALLEL:=1

STAMP_CONFIGURED_DEPENDS := $(STAGING_DIR)/usr/include/mac80211-backport/backport/autoconf.h

include $(INCLUDE_DIR)/kernel.mk
include $(INCLUDE_DIR)/package.mk

define KernelPackage/brcmsmac-a1470
  SUBMENU:=Wireless Drivers
  TITLE:=Broadcom SoftMAC driver for the A1470 (BCM4360, out of tree)
  DEPENDS:=@TARGET_bcm53xx +kmod-mac80211 +@DRIVER_11AC_SUPPORT +kmod-lib-cordic +kmod-lib-crc8 \
	@!PACKAGE_kmod-brcmsmac @!PACKAGE_kmod-brcmutil
  FILES:= \
	$(PKG_BUILD_DIR)/brcmutil/brcmutil.ko \
	$(PKG_BUILD_DIR)/brcmsmac/brcmsmac.ko
  # No AUTOLOAD while the driver is being written: a crash at boot would
  # cost a power cycle. Load it by hand (modprobe brcmsmac) over SSH.
endef

define KernelPackage/brcmsmac-a1470/description
 brcmsmac built out of tree from a local copy, to be extended for the
 BCM4360 radios (d11 core 42, AC-PHY, radio 2069) of the A1470.
 Also ships brcmutil: backports only builds it along with brcmsmac or
 brcmfmac, so kmod-brcmutil cannot be built on its own.
endef

NOSTDINC_FLAGS := \
	$(KERNEL_NOSTDINC_FLAGS) \
	-I$(PKG_BUILD_DIR) \
	-I$(STAGING_DIR)/usr/include/mac80211-backport/uapi \
	-I$(STAGING_DIR)/usr/include/mac80211-backport \
	-I$(STAGING_DIR)/usr/include/mac80211/uapi \
	-I$(STAGING_DIR)/usr/include/mac80211 \
	-include backport/autoconf.h \
	-include backport/backport.h

define Build/Prepare
	mkdir -p $(PKG_BUILD_DIR)
	$(CP) ./src/* $(PKG_BUILD_DIR)/
endef

# Host test of the plain part of the RX DMA probe (J9 pass 10), built and run
# on the build host at each compile: a failed check fails the build.
define Build/HostTest
	$(HOSTCC) -O2 -Wall -Wextra -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_dmaprobex.c \
		./hosttest/dmaprobe.c -o $(PKG_BUILD_DIR)/hosttest-dmaprobe
	$(PKG_BUILD_DIR)/hosttest-dmaprobe > $(PKG_BUILD_DIR)/hosttest-dmaprobe.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-dmaprobe.log; false; }
	# J9 pass 14: length read of a receive buffer on a coherent device
	$(HOSTCC) -O2 -Wall -Wextra -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_rxlenx.c \
		./hosttest/rxlen.c -o $(PKG_BUILD_DIR)/hosttest-rxlen
	$(PKG_BUILD_DIR)/hosttest-rxlen > $(PKG_BUILD_DIR)/hosttest-rxlen.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-rxlen.log; false; }
	# J9 pass 16: depth of the transmit rings, close of an aggregate
	$(HOSTCC) -O2 -Wall -Wextra -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_txpushx.c \
		./hosttest/txpush.c -o $(PKG_BUILD_DIR)/hosttest-txpush
	$(PKG_BUILD_DIR)/hosttest-txpush > $(PKG_BUILD_DIR)/hosttest-txpush.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-txpush.log; false; }
	# J9 pass 20: A-MSDU reception, causes of the abandons
	# J9 pass 30: -Werror (I3, TID, C1 cases added)
	$(HOSTCC) -O2 -Wall -Wextra -Werror -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_amsdux.c \
		./hosttest/amsdu.c -o $(PKG_BUILD_DIR)/hosttest-amsdu
	$(PKG_BUILD_DIR)/hosttest-amsdu > $(PKG_BUILD_DIR)/hosttest-amsdu.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-amsdu.log; false; }
	# J9 pass 13: judge of the checksum marking on receive
	$(HOSTCC) -O2 -Wall -Wextra -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_rxcsumx.c \
		./hosttest/rxcsum.c -o $(PKG_BUILD_DIR)/hosttest-rxcsum
	$(PKG_BUILD_DIR)/hosttest-rxcsum > $(PKG_BUILD_DIR)/hosttest-rxcsum.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-rxcsum.log; false; }
	# J9 pass 23: body of the frame as a page fragment, head of its headers
	$(HOSTCC) -O2 -Wall -Wextra -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_rxfragx.c \
		./src/brcmsmac/ac_rxcsumx.c \
		./hosttest/rxfrag.c -o $(PKG_BUILD_DIR)/hosttest-rxfrag
	$(PKG_BUILD_DIR)/hosttest-rxfrag > $(PKG_BUILD_DIR)/hosttest-rxfrag.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-rxfrag.log; false; }
	# J9 pass 24: received MPDUs by rate, place in the aggregate and chain
	$(HOSTCC) -O2 -Wall -Wextra -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_rxstx.c \
		./hosttest/rxstat.c -o $(PKG_BUILD_DIR)/hosttest-rxstat
	$(PKG_BUILD_DIR)/hosttest-rxstat > $(PKG_BUILD_DIR)/hosttest-rxstat.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-rxstat.log; false; }
	# J9 pass 25: adaptive desense, levels of the adjacent interferer detector
	$(HOSTCC) -O2 -Wall -Wextra -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_dsnx.c \
		./hosttest/desense.c -o $(PKG_BUILD_DIR)/hosttest-desense
	$(PKG_BUILD_DIR)/hosttest-desense > $(PKG_BUILD_DIR)/hosttest-desense.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-desense.log; false; }
	# J9 pass 26: coefficients of the receive IQ calibration (clean-room spec 43)
	$(HOSTCC) -O2 -Wall -Wextra -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_iqrx.c \
		./hosttest/iqrx.c -lm -o $(PKG_BUILD_DIR)/hosttest-iqrx
	$(PKG_BUILD_DIR)/hosttest-iqrx > $(PKG_BUILD_DIR)/hosttest-iqrx.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-iqrx.log; false; }
	# J9 pass 27: A-MSDUs of mac80211 on their frag_list, one descriptor each
	$(HOSTCC) -O2 -Wall -Wextra -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_txflx.c \
		./src/brcmsmac/ac_txpushx.c \
		./hosttest/txfl.c -o $(PKG_BUILD_DIR)/hosttest-txfl
	$(PKG_BUILD_DIR)/hosttest-txfl > $(PKG_BUILD_DIR)/hosttest-txfl.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-txfl.log; false; }
	# J9 pass 28: reordering window, packet numbers, power save (ac_rx_fast)
	$(HOSTCC) -O2 -Wall -Wextra -Werror -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_rxfx.c \
		./hosttest/rxfast.c -o $(PKG_BUILD_DIR)/hosttest-rxfast
	$(PKG_BUILD_DIR)/hosttest-rxfast > $(PKG_BUILD_DIR)/hosttest-rxfast.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-rxfast.log; false; }
	# J9 pass 29: trust in bit 3 of RxStatus1 (the key the host expects), TID
	$(HOSTCC) -O2 -Wall -Wextra -Werror -std=gnu2x -I./hosttest -I./src/brcmsmac \
		-include linux/kernel.h ./src/brcmsmac/ac_keyx.c \
		./hosttest/keyrx.c -o $(PKG_BUILD_DIR)/hosttest-keyrx
	$(PKG_BUILD_DIR)/hosttest-keyrx > $(PKG_BUILD_DIR)/hosttest-keyrx.log 2>&1 || \
		{ cat $(PKG_BUILD_DIR)/hosttest-keyrx.log; false; }
endef

# Plan de mise en service 3.3 : "make … A1470_UBSAN=1" instrumente ce paquet
# seul par UBSan (bornes des tableaux, décalages, bool/enum invalides,
# division), le noyau restant sans CONFIG_UBSAN ; les appels vont aux
# gestionnaires de kmod-a1470-ubsan (a1470_ubsan.ko, à charger avant).
# Changer d'option demande un clean du paquet.
ifeq ($(A1470_UBSAN),1)
A1470_UBSAN_FLAGS := CFLAGS_MODULE="-fsanitize=bounds -fsanitize=shift \
	-fsanitize=bool -fsanitize=enum -fsanitize=integer-divide-by-zero"
endif

define Build/Compile
	$(call Build/HostTest)
	+$(KERNEL_MAKE) $(PKG_JOBS) \
		CPTCFG_BRCMUTIL=m \
		CPTCFG_BRCMSMAC=m \
		M="$(PKG_BUILD_DIR)" \
		NOSTDINC_FLAGS="$(NOSTDINC_FLAGS)" \
		$(A1470_UBSAN_FLAGS) \
		modules > $(PKG_BUILD_DIR)/kbuild.log 2>&1 || { cat $(PKG_BUILD_DIR)/kbuild.log; false; }
endef

$(eval $(call KernelPackage,brcmsmac-a1470))
