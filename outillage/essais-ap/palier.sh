#!/usr/bin/env bash
# palier.sh <indice> <bcmaN:1> <conf> : charge, AP, niveau reçu par le PC (médiane de 5 balayages)
cd "$(cd "$(dirname "$0")/../.." && pwd)"
bin/tc-ssh "sh /tmp/ap.sh arret >/dev/null 2>&1; cp /tmp/$3 /tmp/ap.conf"
bin/borne-module charge ac_tx_gain_idx=$1 >/dev/null 2>&1 || { echo "charge en échec"; exit 1; }
bin/tc-ssh "sh /tmp/ap.sh marche $2 >/dev/null; sleep 3; dmesg | grep '${2}' | grep -o 'index [0-9]* on 3 chains[^:]*: radio words [^,]*, multiplier [0-9]*: [a-z]*\|under the floor[^$]*' | sort -u | tr '\n' ';'; echo; dmesg | grep -c 'NOT STARTED\|refused'"
for i in 1 2 3 4 5 6 7 8; do
  nmcli dev wifi list --rescan yes >/dev/null 2>&1
  iw dev "${TEMOIN_IF:-wlp2s0}" scan dump 2>/dev/null | awk '/signal:/{s=$2} /SSID: a1470-essai/{print int(s)}'
done | sort -n | tr '\n' ' ' | awk '{print "niveaux reçus par le PC : " $0 " ; médiane " $(int((NF+1)/2)) " dBm"}'
