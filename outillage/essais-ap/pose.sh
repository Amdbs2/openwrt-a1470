#!/usr/bin/env bash
# Pose sur la borne (RAM) de quoi essayer le point d'accès : outils (bin/borne-outils),
# hostapd_cli, scripts ap.sh et cpu.sh, configurations hostapd avec la phrase d'essai
# (dumps/phrase-essai.txt, hors dépôt ; créée si absente, sans caractère ambigu).
# À refaire après chaque redémarrage de la borne.
set -euo pipefail
ici="$(cd "$(dirname "$0")" && pwd)"; projet="$(cd "$ici/../.." && pwd)"
src="${OWRT_SRC:-$HOME/dev/openwrt}"
f="$projet/dumps/phrase-essai.txt"
[ -s "$f" ] || (umask 077; python3 -I -c "import secrets; a='abcdefghjkmnpqrstuvwxyz23456789'; print(''.join(secrets.choice(a) for _ in range(12)))" > "$f")
e() { ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR -o BatchMode=yes "root@${OWRT_HOST:-192.168.2.1}" "cat > $2" < "$1"; }
"$projet/bin/borne-outils"
e "$ici/ap-borne.sh" /tmp/ap.sh; e "$ici/cpu-borne.sh" /tmp/cpu.sh; e "$ici/cpu.awk" /tmp/cpu.awk
e "$(ls "$src"/build_dir/target-arm_cortex-a9_musl_eabi/hostapd-full-mbedtls/hostapd-*/hostapd/hostapd_cli | head -n 1)" /tmp/hostapd_cli
for c in 5g 2g4; do sed "s/@PHRASE@/$(cat "$f")/" "$ici/ap-$c.conf.in" | ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR "root@${OWRT_HOST:-192.168.2.1}" "cat > /tmp/ap-$c.conf"; done
ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR "root@${OWRT_HOST:-192.168.2.1}" 'chmod 755 /tmp/hostapd_cli; ls /tmp/ap.sh /tmp/ap-5g.conf /tmp/ap-2g4.conf /tmp/hostapd_cli'
