# sur la borne : sh /tmp/ap2.sh marche | arret | etat
# Deux points d'accès d'essai à la fois (premier pas de J9) : 5 GHz sur bcma1:1
# (/tmp/ap-a.conf, interface wtest5, 192.168.50.1) et 2,4 GHz sur bcma2:1
# (/tmp/ap-b.conf, interface wtest2, 192.168.51.1). Les deux configurations sont
# préparées par l'appelant (interface, ssid et ctrl_interface distincts).
un() {  # un <bcma> <interface> <conf> <réseau> <n>
  P=$(basename /sys/bus/bcma/devices/$1/ieee80211/phy*)
  /tmp/iw phy $P interface add $2 type managed
  (/tmp/hostapd $3 > /tmp/hostapd-$2.log 2>&1 &); sleep 8
  ip addr add $4.1/24 dev $2
  nft insert rule inet fw4 input iifname $2 accept
  dnsmasq -i $2 --bind-interfaces --except-interface=lo -p 0 --dhcp-range=$4.10,$4.20,10m --dhcp-option=3 --dhcp-option=6 -x /tmp/dnsm-$2.pid -C /dev/null -l /tmp/dnsm-$2.leases
  LD_LIBRARY_PATH=/tmp/lib /tmp/iperf3 -s -D -B $4.1
  tail -n 1 /tmp/hostapd-$2.log; /tmp/iw dev $2 info | grep channel
}
case "$1" in
marche)
  /tmp/iw reg set FR; sleep 1
  un bcma1:1 wtest5 /tmp/ap-a.conf 192.168.50
  un bcma2:1 wtest2 /tmp/ap-b.conf 192.168.51 ;;
arret)
  killall iperf3 2>/dev/null
  for i in wtest5 wtest2; do kill $(cat /tmp/dnsm-$i.pid) 2>/dev/null; done
  killall hostapd 2>/dev/null; sleep 2
  for i in wtest5 wtest2; do
    h=$(nft -a list chain inet fw4 input | sed -n "s/.*iifname \"$i\" accept # handle \([0-9]*\)/\1/p"); for x in $h; do nft delete rule inet fw4 input handle $x; done
    /tmp/iw dev $i del 2>/dev/null
  done ;;
etat)
  for i in wtest5 wtest2; do /tmp/iw dev $i info | grep -E "Interface|channel"; /tmp/iw dev $i station dump | grep -cE "^Station"; done
  ps | grep -c "[h]ostapd" ;;
esac
