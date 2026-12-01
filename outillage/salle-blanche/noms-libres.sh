#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Signale les identifiants entre accents graves d'une spec ou d'un brouillon
# qui n'apparaissent dans aucune source libre (brcmsmac, b43, bcma, ssb,
# en-têtes publics de mac80211, cfg80211 et nl80211 depuis le 20/11/2026) ni
# parmi les noms de variables de la NVRAM de la borne : candidats à un nom
# interne du wl (critère de refus du relecteur, docs/spec/etape-2.md §3.3).
#   outillage/salle-blanche/noms-libres.sh clean-room spec 09…
# Code de sortie 1 s'il reste des noms à examiner.
set -uo pipefail
projet="$(cd "$(dirname "$0")/../.." && pwd)"
openwrt="${OWRT_SRC:-$HOME/dev/openwrt}"
noyau="$(ls -d "$openwrt"/build_dir/target-*/linux-bcm53xx_generic/linux-* 2>/dev/null | head -1)"
sources=("$openwrt/package/kernel/brcmsmac-a1470/src")
[ -n "$noyau" ] && sources+=("$noyau/drivers/bcma" "$noyau/drivers/net/wireless/broadcom"
                              "$noyau/drivers/ssb" "$noyau/drivers/firmware/broadcom"
                              "$noyau/include/linux/bcma" "$noyau/include/linux/ssb"
                              "$noyau/include/net/mac80211.h" "$noyau/include/net/cfg80211.h"
                              "$noyau/include/linux/ieee80211.h" "$noyau/include/linux/ieee80211-ht.h"
                              "$noyau/include/uapi/linux/nl80211.h")
nvram="$projet/dumps/2026-11-18/flash3.bin"
noms_nvram=""
[ -r "$nvram" ] && noms_nvram="$(strings "$nvram" | grep = | sed 's/=.*//; s#^pci/[0-9]*/[0-9]*/##; s#^sb/[0-9]*/##' | sort -u)"
# Termes du projet ou génériques, pas des identifiants de pilote.
permis='^(flash[0-9]|dumps|bcma|brcmsmac|brcmutil|b43|wl|devmem|iw|dmesg|nvmem|apple-bank|_DATA)$'

rapport="$(for f in "$@"; do
    grep -oE '`[A-Za-z_][A-Za-z0-9_]{3,}`' "$f" | tr -d '`' | sort -u | while read -r id; do
        [[ "$id" =~ $permis ]] && continue
        grep -rqE "[A-Za-z0-9_]*$id[A-Za-z0-9_]*" "${sources[@]}" 2>/dev/null && continue
        grep -qx "$id" <<<"$noms_nvram" && continue
        grep -qx "$id" "$(dirname "$0")/noms-permis.txt" && continue
        echo "$(basename "$f") : \`$id\` absent des sources libres et de la NVRAM"
    done
done)"
[ -z "$rapport" ] && exit 0
printf '%s\n' "$rapport"
exit 1
