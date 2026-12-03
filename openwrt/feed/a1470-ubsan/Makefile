# SPDX-License-Identifier: GPL-2.0-only
#
# Gestionnaires UBSan pour un module instrumenté seul (plan de mise en
# service du dépôt routeur, action 3.3) : le noyau de la borne est construit
# sans CONFIG_UBSAN (sinon tout le noyau serait instrumenté et l'image ne
# tiendrait plus dans flash1). Le pilote brcmsmac-a1470 construit avec
# A1470_UBSAN=1 appelle les __ubsan_handle_* exportés ici.
#
include $(TOPDIR)/rules.mk

PKG_NAME:=a1470-ubsan
PKG_RELEASE:=1
PKG_LICENSE:=GPL-2.0-only

include $(INCLUDE_DIR)/kernel.mk
include $(INCLUDE_DIR)/package.mk

define KernelPackage/a1470-ubsan
  SUBMENU:=Other modules
  TITLE:=UBSan handlers for one instrumented module (A1470)
  DEPENDS:=@TARGET_bcm53xx
  FILES:=$(PKG_BUILD_DIR)/a1470_ubsan.ko
endef

define KernelPackage/a1470-ubsan/description
 Report-only UBSan handlers (bounds, shift, invalid bool/enum, division),
 for a module built with -fsanitize while the kernel is not.
endef

define Build/Prepare
	mkdir -p $(PKG_BUILD_DIR)
	$(CP) ./src/* $(PKG_BUILD_DIR)/
endef

define Build/Compile
	+$(KERNEL_MAKE) M="$(PKG_BUILD_DIR)" modules
endef

$(eval $(call KernelPackage,a1470-ubsan))
