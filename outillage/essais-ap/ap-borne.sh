# sur la borne : sh /tmp/ap.sh marche <bcmaN:1> | arret
case "$1" in
marche)
  /tmp/iw reg set FR; sleep 1
  P=$(basename /sys/bus/bcma/devices/$2/ieee80211/phy*)
  /tmp/iw phy $P interface add wtest type managed
  (/tmp/hostapd /tmp/ap.conf > /tmp/hostapd.log 2>&1 &); sleep 8
  ip addr add 192.168.50.1/24 dev wtest
  nft insert rule inet fw4 input iifname wtest accept
  dnsmasq -i wtest --bind-interfaces --except-interface=lo -p 0 --dhcp-range=192.168.50.10,192.168.50.20,10m --dhcp-option=3 --dhcp-option=6 -x /tmp/dnsm-wtest.pid -C /dev/null -l /tmp/dnsm-wtest.leases
  LD_LIBRARY_PATH=/tmp/lib /tmp/iperf3 -s -D -B 192.168.50.1
  tail -n 2 /tmp/hostapd.log; /tmp/iw dev wtest info | grep channel ;;
arret)
  killall iperf3 2>/dev/null; kill $(cat /tmp/dnsm-wtest.pid) 2>/dev/null; killall hostapd 2>/dev/null; sleep 2
  h=$(nft -a list chain inet fw4 input | sed -n 's/.*iifname "wtest" accept # handle \([0-9]*\)/\1/p'); for x in $h; do nft delete rule inet fw4 input handle $x; done
  /tmp/iw dev wtest del 2>/dev/null; dmesg | grep 'J6-19-D14\|C14' | tail -n 3 | cut -c1-300 ;;
esac
