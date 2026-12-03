#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Construit l'image de service et le paquet Wi-Fi qui va avec, dans l'arbre
# OpenWrt $OWRT_SRC (patch appliqué, paquets du port copiés, feeds installés ;
# docs/install.md, étape 3). Ordre imposé :
#   1. configuration complète (a1470-service-complet.config) : construit le
#      pilote, mac80211, hostapd… en modules ;
#   2. empreinte de la configuration du noyau ;
#   3. paquet Wi-Fi (paquet-wifi.sh), à écrire sur une clé USB, tiré de la
#      construction qui a produit les modules ;
#   4. image allégée (a1470-service-essai4.config), qui tient dans flash1 et
#      porte cette empreinte dans /etc/a1470-noyau.
# Le service a1470-wifi refuse un paquet dont l'empreinte de noyau diffère de
# celle de l'image : l'image et le paquet d'une même construction vont ensemble.
#   OWRT_SRC=… [OWRT_SSH_KEY=~/.ssh/<clé>.pub] outillage/openwrt/construit-service.sh
# Rien n'est écrit sur la borne.
set -euo pipefail
R="$(cd "$(dirname "$0")/../.." && pwd)"
W="${OWRT_SRC:?OWRT_SRC : arbre OpenWrt à construire}"
export OWRT_SRC="$W"
J=${JOBS:-$(nproc)}
mkdir -p "$W/logs"
log() { echo "== $(date +%T) $*"; }
construit() { # $1 = nom du journal
    "$R/bin/owrt" make -j"$J" > "$W/logs/$1.log" 2>&1 ||
        { log "ÉCHEC, journal $W/logs/$1.log :"; tail -n 20 "$W/logs/$1.log"; exit 1; }
}

config() { # $1 = graine, $2 = nom du journal
    "$R/bin/owrt-config" "$R/outillage/openwrt/$1" > "$W/logs/$2.log" 2>&1 ||
        { log "ÉCHEC de la configuration, journal $W/logs/$2.log :"; tail -n 20 "$W/logs/$2.log"; exit 1; }
    tail -n 1 "$W/logs/$2.log"
}

log "1/4 configuration complète (une à deux heures la première fois)"
config a1470-service-complet.config config-complet
# OpenWrt ne reconstruit pas mac80211 ni le pilote quand la configuration du
# noyau change : leurs modules seraient refusés par paquet-wifi.sh (plus
# anciens que le noyau).
# On les reconstruit toujours (arbre déjà construit seulement).
if ls -d "$W"/build_dir/target-*/linux-bcm53xx_generic/brcmsmac-a1470 > /dev/null 2>&1; then
    "$R/bin/owrt" make package/kernel/mac80211/clean package/kernel/brcmsmac-a1470/clean > "$W/logs/clean.log" 2>&1 ||
        { log "ÉCHEC du nettoyage, journal $W/logs/clean.log"; exit 1; }
fi
construit complet
E=$("$R/outillage/openwrt/empreinte-noyau.sh")
log "2/4 empreinte du noyau : $E"

log "3/4 paquet Wi-Fi"
"$R/outillage/openwrt/paquet-wifi.sh" "$W/bin/a1470-paquet-wifi.sqfs" | tail -n 8

log "4/4 image allégée"
config a1470-service-essai4.config config-allegee
echo "$E" > "$W/files/etc/a1470-noyau"
construit allegee
E2=$("$R/outillage/openwrt/empreinte-noyau.sh")
[ "$E" = "$E2" ] || { log "ÉCHEC : empreinte de l'image allégée $E2, de la complète $E"; exit 1; }
I=$(ls "$W"/bin/targets/bcm53xx/generic/*a1470*initramfs*.bin)
log "image : $I ($(stat -c %s "$I") octets ; place dans flash1 : 6025216)"

log "fin : image $I, paquet $W/bin/a1470-paquet-wifi.sqfs"
