# SPDX-License-Identifier: GPL-2.0-or-later
#
# a1470-fwcutter: extract the BCM4360 d11 microcode (840.1) and the AC-PHY
# and radio 2069 data tables from the Apple firmware bank of the A1470, on
# the device, at boot. No Apple or Broadcom
# data is shipped in the package.
#
include $(TOPDIR)/rules.mk

PKG_NAME:=a1470-fwcutter
PKG_RELEASE:=3
PKG_LICENSE:=GPL-2.0-or-later

include $(INCLUDE_DIR)/package.mk

define Package/a1470-fwcutter
  SECTION:=utils
  CATEGORY:=Utilities
  TITLE:=Extract the d11 microcode and PHY tables from the A1470 Apple bank
  DEPENDS:=@TARGET_bcm53xx +zlib
endef

define Package/a1470-fwcutter/description
 Reads the read-only "apple-bank" MTD partition (Apple firmware), inflates
 its NetBSD kernel and copies the d11 core 42 microcode objects and the
 AC-PHY and radio 2069 tables, found by symbol name, to /lib/firmware/brcm/
 and /lib/firmware/brcm/a1470/. Refuses any version but 840.1.
endef

define Build/Compile
	$(TARGET_CC) $(TARGET_CPPFLAGS) $(TARGET_CFLAGS) -Wall -Wextra \
		-o $(PKG_BUILD_DIR)/a1470-fwcutter ./src/a1470-fwcutter.c \
		$(TARGET_LDFLAGS) -lz
endef

define Package/a1470-fwcutter/install
	$(INSTALL_DIR) $(1)/usr/sbin $(1)/etc/init.d
	$(INSTALL_BIN) $(PKG_BUILD_DIR)/a1470-fwcutter $(1)/usr/sbin/
	$(INSTALL_BIN) ./files/a1470-fwcutter.init $(1)/etc/init.d/a1470-fwcutter
endef

$(eval $(call BuildPackage,a1470-fwcutter))
