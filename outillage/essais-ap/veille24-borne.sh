# sur la borne : relevé toutes les 5 minutes pendant 24 h (J9) ; ne coupe rien
#   (sh /tmp/veille24.sh > /tmp/veille24.txt 2>&1 &)
n=0
while [ $n -lt 288 ]; do
  echo "$(date +%F_%T) up $(cut -d. -f1 /proc/uptime) temp $(cat /sys/class/hwmon/hwmon1/temp*_input | tr "\n" " ") hostapd $(pgrep hostapd | wc -l) led $(cat /sys/class/leds/green:status/brightness)/$(cat /sys/class/leds/amber:status/brightness) safety $(dmesg | grep -c safety) warn $(dmesg | grep -cE "WARNING: CPU: [0-9]|Oops") sta5 $(/mnt/a1470-wifi/bin/iw dev wl5 station dump | grep -c ^Station) sta2 $(/mnt/a1470-wifi/bin/iw dev wl2 station dump | grep -c ^Station) $(dmesg | grep "bcma1:1: J6-19-D6" | tail -1 | grep -o "TBTT interrupts [0-9]*") | $(dmesg | grep "bcma2:1: J6-19-D6" | tail -1 | grep -o "TBTT interrupts [0-9]*") bcncancl $(dmesg | grep "J6-19-D6" | grep -vc "bcntxcancl +0")"
  n=$((n+1)); sleep 300
done
