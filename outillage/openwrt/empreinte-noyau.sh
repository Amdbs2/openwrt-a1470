#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Empreinte de la configuration du noyau d'un arbre OpenWrt construit, pour
# apparier l'image de flash1 et le paquet Wi-Fi externe (paquet-wifi.sh,
# /etc/a1470-noyau). Toute la configuration compte : l'image allégée doit être
# construite avec les mêmes modules que la complète, en « =m » (construits,
# non installés), sans quoi les deux noyaux diffèrent.
#   outillage/openwrt/empreinte-noyau.sh        # OWRT_SRC, défaut ~/dev/openwrt
set -euo pipefail
src="${OWRT_SRC:-$HOME/dev/openwrt}"
c="$(ls "$src"/build_dir/target-arm_cortex-a9_musl_eabi/linux-bcm53xx_generic/linux-6.18.*/.config | head -n 1)"
grep -E '^CONFIG_' "$c" | sort | md5sum | cut -d' ' -f1
