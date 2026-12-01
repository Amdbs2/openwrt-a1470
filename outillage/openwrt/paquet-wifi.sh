#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Fabrique le « paquet Wi-Fi » de la borne : une image squashfs à écrire telle
# quelle sur une partition d'un support externe (clé USB, disque), que
# /usr/sbin/a1470-wifi monte au démarrage (J9, démarrage à froid : le Wi-Fi ne
# tient pas dans flash1, docs/recherche/j9-demarrage-a-froid-place.md).
#   outillage/openwrt/paquet-wifi.sh [sortie.sqfs]
# OWRT_SRC : arbre OpenWrt construit en configuration complète SUR LE MÊME NOYAU
# que l'image de flash1 (les modules d'un autre noyau planteraient la borne).
# Le paquet porte l'empreinte de la configuration du noyau ; a1470-wifi la
# compare à celle de l'image avant de charger quoi que ce soit.
# Rien d'Apple ni de Broadcom dans le paquet : le microcode reste extrait sur
# la borne par a1470-fwcutter.
set -euo pipefail
src="${OWRT_SRC:-$HOME/dev/openwrt}"
sortie="${1:-$src/bin/a1470-paquet-wifi.sqfs}"
c="$src/build_dir/target-arm_cortex-a9_musl_eabi"
n="$c/linux-bcm53xx_generic"
un() { local f; f=$(ls $1 2>/dev/null | head -n 1) || true; [ -n "$f" ] || { echo "absent : $1" >&2; exit 1; }; echo "$f"; }
t="$(mktemp -d)"; trap 'rm -rf "$t"' EXIT
mkdir -p "$t/modules" "$t/bin" "$t/firmware"
strip="$(un "$src/staging_dir/toolchain-arm_cortex-a9_*/bin/arm-openwrt-linux-strip")"
vmlinux="$(un "$n/linux-6.18.*/vmlinux")"
# Pilote construit avec A1470_UBSAN=1 (plan 3.3) : ses gestionnaires UBSan
# (paquet a1470-ubsan) sont chargés juste avant lui.
ubsan=
if "$(un "$src/staging_dir/toolchain-arm_cortex-a9_*/bin/arm-openwrt-linux-nm")" -u \
        "$(un "$n/brcmsmac-a1470/brcmsmac/brcmsmac.ko")" | grep -q __ubsan_handle; then
    ubsan="$n/a1470-ubsan/a1470_ubsan.ko"
    echo "pilote instrumenté par UBSan : a1470_ubsan joint au paquet" >&2
fi
# ordre de chargement
i=0
for m in "$n"/linux-6.18.*/lib/crc/crc8.ko "$n"/linux-6.18.*/lib/math/cordic.ko \
         "$n"/mac80211-regular/backports-*/compat/compat.ko \
         "$n"/mac80211-regular/backports-*/net/wireless/cfg80211.ko \
         "$n"/mac80211-regular/backports-*/net/mac80211/mac80211.ko \
         $ubsan \
         "$n"/brcmsmac-a1470/brcmutil/brcmutil.ko "$n"/brcmsmac-a1470/brcmsmac/brcmsmac.ko; do
    f="$(un "$m")"; b="$(basename "$f" .ko)"
    # Un module hors du noyau (mac80211, pilote) plus ancien que vmlinux a été
    # construit contre un autre noyau : OpenWrt ne les reconstruit pas quand la
    # configuration du noyau change (panne du 23/11/2026 : cfg80211 chargé avec
    # une autre forme de struct net_device). Les nettoyer puis les reconstruire.
    case "$f" in "$n"/linux-6.18.*) ;; *)
        [ "$f" -nt "$vmlinux" ] || { echo "$f est plus ancien que le noyau : bin/owrt make package/kernel/mac80211/clean package/kernel/brcmsmac-a1470/clean, puis compile" >&2; exit 1; } ;;
    esac
    "$strip" --strip-debug -o "$t/modules/$b.ko" "$f"
    echo "$b" >> "$t/modules/ordre"; i=$((i+1))
done
cp "$(un "$c/hostapd-full-mbedtls/hostapd-*/ipkg-arm_cortex-a9/hostapd-mbedtls/usr/sbin/hostapd")" "$t/bin/hostapd"
cp "$(un "$c/iw-tiny/iw-*/iw")" "$t/bin/iw"
cp "$(un "$c/a1470-fwcutter/a1470-fwcutter")" "$t/bin/a1470-fwcutter"
"$strip" "$t/bin/hostapd" "$t/bin/iw" "$t/bin/a1470-fwcutter" 2>/dev/null || true
# Outil de mesure de débit, pour les essais (non lancé par le service) :
#   LD_LIBRARY_PATH=/mnt/a1470-wifi/lib /mnt/a1470-wifi/bin/iperf3 -s
i3="$(ls "$c"/iperf-nossl/iperf-*/ipkg-arm_cortex-a9/iperf3/usr/bin/iperf3 2>/dev/null | head -n 1)" || true
if [ -n "$i3" ]; then
    mkdir -p "$t/lib"
    cp "$i3" "$t/bin/iperf3"
    cp "$(un "$c/iperf-nossl/iperf-*/ipkg-arm_cortex-a9/libiperf3/usr/lib/libiperf.so.0.0.0")" "$t/lib/libiperf.so.0"
    cp "$(un "$c/toolchain/ipkg-arm_cortex-a9/libatomic/lib/libatomic.so.1.2.0")" "$t/lib/libatomic.so.1"
fi
chmod 755 "$t"/bin/*
cp "$(un "$c/wireless-regdb-*/regulatory.db")" "$t/firmware/"
[ -f "$(dirname "$(un "$c/wireless-regdb-*/regulatory.db")")/regulatory.db.p7s" ] &&
    cp "$(dirname "$(un "$c/wireless-regdb-*/regulatory.db")")/regulatory.db.p7s" "$t/firmware/"
{
    echo "paquet=a1470-wifi 1"
    echo "noyau=$(OWRT_SRC="$src" "$(dirname "$0")/empreinte-noyau.sh")"
    echo "pilote=$(git -C "$src" log -1 --format=%h -- package/kernel/brcmsmac-a1470 2>/dev/null)"
    echo "date=$(date +%F)"
    [ -z "$ubsan" ] || echo "ubsan=1"
} > "$t/a1470-wifi.paquet"
rm -f "$sortie"
"$(un "$src/staging_dir/host/bin/mksquashfs4")" "$t" "$sortie" -comp xz -noappend -all-root -no-progress > /dev/null
cat "$t/a1470-wifi.paquet"; ls -la "$sortie" | awk '{print $5 " octets : " $9}'
