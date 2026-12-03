# sur la borne : attend une station, puis relève /proc/stat toutes les 2 s pendant 44 s
while [ -z "$(/tmp/iw dev wtest station dump)" ]; do sleep 1; done
i=0; while [ $i -lt 22 ]; do echo $(cut -d. -f1 /proc/uptime) $(head -n 1 /proc/stat); sleep 2; i=$((i+1)); done > /tmp/cpu.txt
