#!/bin/sh
# montee.sh (sur la borne, en RAM) : monte wl5 et wl2 sur un pilote déjà chargé
# par bin/borne-module, comme un() de a1470-wifi (interface, hostapd avec la
# configuration du service, répartition sur les cœurs). Essais de passe, 01/12/2026.
IW=/mnt/a1470-wifi/bin/iw; H=/mnt/a1470-wifi/bin/hostapd
$IW reg set FR; sleep 1
for x in "bcma1:1 wl5 ap-5g.conf" "bcma2:1 wl2 ap-2g4.conf"; do
	set -- $x
	phy=$(basename /sys/bus/bcma/devices/$1/ieee80211/phy* 2>/dev/null)
	[ -d /sys/class/ieee80211/$phy ] || { echo "$1 : pas de radio"; continue; }
	$IW phy $phy interface add $2 type managed || echo "$2 : interface refusée"
	$H -B -s -P /var/run/hostapd-$2.pid /etc/a1470-wifi/$3 || echo "$2 : hostapd refusé"
done
for q in $(sed -n "s/^ *\([0-9]*\):.*brcmsmac.*/\1/p" /proc/interrupts); do echo 2 > /proc/irq/$q/smp_affinity; done
for n in $(pgrep "napi/phy"); do taskset -p 2 $n >/dev/null 2>&1; done
for i in wl5 wl2 br-lan eth0 lan1 lan2 lan3 wan; do echo 0 > /sys/class/net/$i/queues/rx-0/rps_cpus 2>/dev/null; done
echo 1 > /sys/class/net/wl5/queues/rx-0/rps_cpus 2>/dev/null
sleep 3; logread | grep -E "AP-ENABLED" | tail -2
