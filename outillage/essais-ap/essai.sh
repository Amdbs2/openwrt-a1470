#!/usr/bin/env bash
# essai.sh <étiquette> <durée> : rescan, association, résumé ; variables TEMOIN_* transmises
cd "$(cd "$(dirname "$0")/../.." && pwd)"
nmcli dev wifi list --rescan yes >/dev/null 2>&1; nmcli dev wifi list --rescan yes >/dev/null 2>&1
echo "=== $1"
OWRT_HOST=192.168.50.1 bin/temoin-wifi associe a1470-essai "$2" dumps/phrase-essai.txt 2>&1 | grep -i "loss\|sender\|receiver\|refus\|erreur\|économie\|rtt" | sed 's/^\[ *[0-9]*\] *//'
