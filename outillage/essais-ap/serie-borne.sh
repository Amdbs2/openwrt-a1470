#!/bin/sh
# sur la borne : sh /tmp/serie.sh <nom> [interface] [secondes]
# Une série d'essai au téléphone (J9, passe 13) : attend que le trafic reçu sur
# l'interface dépasse 5 Mo/s, laisse 10 s au flux TCP pour s'installer, puis
# relève pendant <secondes> (60 par défaut) : profil du noyau (a1470-profil,
# chargé d'avance), compteurs de réception du pilote (rxprof, remis à zéro à
# la lecture), charge des cœurs (/tmp/telephone.sh), lignes du pilote utiles.
# Résultat dans /tmp/serie-<nom>.txt.
n=$1; i=${2:-wl5}; s=${3:-60}
o=/tmp/serie-$n.txt
pr=/sys/kernel/debug/a1470-profil
rp=$(ls /sys/kernel/debug/ieee80211/phy*/a1470/rxprof 2>/dev/null | while read f; do
	[ -d "$(dirname "$(dirname "$f")")/netdev:$i" ] && echo "$f"; done | head -n 1)
rx() { cat /sys/class/net/$i/statistics/rx_bytes; }
a=$(rx)
while sleep 1; do b=$(rx); [ $((b - a)) -gt 5000000 ] && break; a=$b; done
sleep 10
d0=$(dmesg | wc -l)
[ -n "$rp" ] && cat "$rp" > /dev/null
echo c > $pr/run; echo 1 > $pr/run
sh /tmp/telephone.sh $i $s > /dev/null 2>&1 &
r0=$(rx); sleep $s; r1=$(rx)
echo 0 > $pr/run
sleep 3
{
	echo "série $n, $s s, $(date)"
	echo "reçu sur $i : $(( (r1 - r0) * 8 / s / 1000000 )) Mbit/s"
	echo "--- rxprof"; [ -n "$rp" ] && cat "$rp"
	echo "--- pilote"
	dmesg | tail -n +$((d0 + 1)) | grep -E 'J9-39|J4-11-A14|FIFO|MIC error|J6-18' | tail -n 12
	echo "--- cœurs"; tail -n 4 /tmp/telephone-$i.txt 2>/dev/null
	echo "--- profil"; head -n 40 $pr/report
} > $o
echo "fini : $o"
