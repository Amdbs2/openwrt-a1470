#!/usr/bin/env bash
# Écoute longue d'un canal soumis au radar, en réception seule (J9, passe 8).
# Rien n'est émis : moniteur seul, pilote chargé avec ac_radar_listen=1, qui
# pose le silence et le prouve chaque seconde (lignes J9-LS-SILENT).
# Toutes les impulsions lues sont enregistrées une par ligne (J9-36-P), pour
# rejouer hors ligne les tris au banc (décision de l'humain du 24/11/2026).
#   radar-ecoute.sh lance [canal] [largeur]   # défaut 124 HT20 ; charge le pilote au besoin
#   radar-ecoute.sh etat                      # où en est l'écoute, sans rien changer
#   radar-ecoute.sh releve <dossier>          # rapatrie journal et fichiers debugfs (l'écoute continue)
#   radar-ecoute.sh arret                     # radio ramenée sur 36, mesure de température rétablie
# La mesure de température de la radio est coupée pendant l'écoute : elle met
# une dizaine d'impulsions dans le détecteur toutes les 10 s (relevé du 24/11).
# Hôte : OWRT_HOST (défaut 192.168.2.1). Enregistrement en RAM sur la borne
# (/tmp/radar-ecoute.log) : perdu si elle redémarre avant le relevé.
set -euo pipefail
here="$(cd "$(dirname "$0")/../.." && pwd)"
lx() {
    ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR \
        -o BatchMode=yes -o ConnectTimeout=10 "root@${OWRT_HOST:-192.168.2.1}" "$@"
}
commun='IW=/tmp/iw; P=/sys/module/brcmsmac/parameters
phy=$(basename /sys/bus/bcma/devices/bcma1:1/ieee80211/phy* 2>/dev/null); D=/sys/kernel/debug/ieee80211/$phy/a1470'

case "${1:-}" in
lance)
    canal="${2:-124}"; largeur="${3:-HT20}"
    if ! lx 'grep -q "^brcmsmac " /proc/modules && [ "$(cat /sys/module/brcmsmac/parameters/ac_radar_listen 2>/dev/null)" = Y ]'; then
        echo "pilote absent ou chargé sans l'écoute seule : chargement"
        lx '[ -x /tmp/iw ]' || "$here/bin/borne-outils" > /dev/null
        "$here/bin/borne-module" charge ac_radar=1 ac_radar_retune=1 ac_radar_lot=1 \
            ac_radar_listen=1 ac_clm=1 ac_max_bw=80 > /dev/null
    fi
    lx "$commun"'
[ -d "$D" ] || { echo "radio 5 GHz introuvable"; exit 1; }
[ -x $IW ] || { echo "iw absent de /tmp : bin/borne-outils"; exit 1; }
cp /tmp/regulatory.db* /lib/firmware/ 2>/dev/null; $IW reg set FR
[ -d /sys/class/net/mon0 ] || $IW phy $phy interface add mon0 type monitor
for i in $($IW dev | sed -n "s/.*Interface //p"); do
    [ $i = mon0 ] || { echo "interface $i présente : écoute refusée (moniteur seul)"; exit 1; }
done
ip link set mon0 up
kill $(cat /tmp/radar-ecoute.pid 2>/dev/null) 2>/dev/null
echo 0 > $P/ac_temp; echo 600 > $P/ac_radar_stat_s; echo 600 > $P/ac_listen_stat_s
echo 2000000000 > $P/ac_radar_log
echo reset > $D/radar
$IW dev mon0 set channel '"$canal $largeur"' || { echo "accord refusé"; exit 1; }
( awk "/J9-36-[PJDSF]|J9-36c|J9-36b-F5|J9-LS|SAFETY|WARNING: CPU: [0-9]|Oops/ { print; fflush() }" /dev/kmsg > /tmp/radar-ecoute.log 2>/dev/null & echo $! > /tmp/radar-ecoute.pid ) > /dev/null 2>&1 < /dev/null
date > /tmp/radar-ecoute.debut
sleep 2; $IW dev mon0 info | grep channel; sed -n 1p $D/listen | cut -c1-200
echo "écoute lancée : $(cat /tmp/radar-ecoute.debut)"'
    ;;
etat)
    lx "$commun"'
cat /tmp/radar-ecoute.debut 2>/dev/null; date; $IW dev mon0 info 2>/dev/null | grep channel
sed -n 1,2p $D/listen | cut -c1-260; grep -oE "proof on chanspec.*host \+[0-9]+" $D/listen
cs=$(sed -n "s/.*chanspec now \([0-9a-f]*\).*/\1/p" $D/radar | head -1)
grep "chanspec $cs .*listened" $D/radar | cut -c1-330
grep "chanspec $cs .*F5/F6" $D/radar | cut -c1-260
sed -n 1p $D/radar_bursts | cut -c1-260; sed -n 1p $D/radar_cand | cut -c1-160
echo "lignes enregistrées : $(wc -l < /tmp/radar-ecoute.log), dont impulsions $(grep -c J9-36-P /tmp/radar-ecoute.log)"
echo "alertes : $(grep -cE "SAFETY|NOT SILENT|WARNING: CPU: [0-9]|Oops" /tmp/radar-ecoute.log)"
echo "ac_temp=$(cat $P/ac_temp) ac_radar_log=$(cat $P/ac_radar_log)"'
    ;;
releve)
    d="${2:?usage : radar-ecoute.sh releve <dossier>}"; mkdir -p "$d"
    lx "$commun"'
for f in radar radar_bursts radar_cand listen; do cat $D/$f > /tmp/radar-ecoute-$f.txt; done
gzip -c /tmp/radar-ecoute.log > /tmp/radar-ecoute.log.gz; date > /tmp/radar-ecoute.releve'
    for f in radar radar_bursts radar_cand listen; do lx "cat /tmp/radar-ecoute-$f.txt" > "$d/$f.txt"; done
    lx 'cat /tmp/radar-ecoute.log.gz' | gunzip > "$d/journal.txt"
    { lx 'echo "début : $(cat /tmp/radar-ecoute.debut)"; echo "relevé : $(cat /tmp/radar-ecoute.releve)"'; } > "$d/heures.txt"
    wc -l "$d"/*.txt
    ;;
arret)
    lx "$commun"'
kill $(cat /tmp/radar-ecoute.pid 2>/dev/null) 2>/dev/null; rm -f /tmp/radar-ecoute.pid
echo 0 > $P/ac_radar_log; echo 30 > $P/ac_radar_stat_s; echo 30 > $P/ac_listen_stat_s
[ -d /sys/class/net/mon0 ] && { $IW dev mon0 set channel 36 HT20; ip link set mon0 down; $IW dev mon0 del; }
echo 1 > $P/ac_temp
sed -n 1p $D/listen | cut -c1-200; echo "ac_temp=$(cat $P/ac_temp)"; $IW dev | grep -c Interface'
    ;;
*)
    sed -n '2,13p' "$0" | sed 's/^# \{0,1\}//'; exit 2 ;;
esac
