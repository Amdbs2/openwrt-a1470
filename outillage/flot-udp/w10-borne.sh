# Essai W10 côté borne (sh busybox) : flot UDP vers la station, puis désauthentification.
#   sh /tmp/w10-borne.sh <début de MAC à ignorer (le PC)> [secondes de flot avant le retrait=6]
# Demande /tmp/flot-udp, /tmp/hostapd_cli, /tmp/iw, un point d'accès wtest (ctrl /tmp/hostapd-ctl)
# et le fichier de baux /tmp/dnsm-wtest.leases. Ordre de retrait : paramètre ac_key_apple_order.
pc="$1"; avant="${2:-6}"
sta=""; n=0
while [ -z "$sta" ] && [ $n -lt 20 ]; do
    sta=$(/tmp/iw dev wtest station dump | sed -n 's/^Station \([0-9a-f:]*\).*/\1/p' | grep -v -i "^$pc" | head -n 1)
    [ -z "$sta" ] && sleep 1; n=$((n+1))
done
[ -n "$sta" ] || { echo "aucune station (hors PC)"; exit 1; }
ip=$(grep -i "$sta" /tmp/dnsm-wtest.leases | cut -d" " -f3 | head -n 1)
[ -n "$ip" ] || { echo "pas de bail pour la station"; exit 1; }
echo "station $(echo $sta | cut -c1-8):xx:xx:xx, adresse $ip, ordre apple=$(cat /sys/module/brcmsmac/parameters/ac_key_apple_order)"
/tmp/flot-udp $ip $((avant + 3)) 1400 > /tmp/flot.txt 2>&1 &
sleep $avant
echo "retrait à $(cut -d' ' -f1 /proc/uptime)"
/tmp/hostapd_cli -p /tmp/hostapd-ctl -i wtest deauthenticate $sta
wait
cat /tmp/flot.txt
dmesg | grep "J6b-24-B1[03]" | tail -n 2 | cut -c1-260 | sed -E 's/([0-9a-f]{2}:[0-9a-f]{2}:[0-9a-f]{2}):[0-9a-f]{2}:[0-9a-f]{2}:[0-9a-f]{2}/\1:xx:xx:xx/g'
dmesg | grep "J6b-24: " | tail -n 1 | cut -c36-300
