#!/usr/bin/env bash
# Construit flot-udp pour la borne avec la chaîne croisée de l'arbre OpenWrt
# et le dépose dans /tmp de la borne (RAM).
set -euo pipefail
ici="$(cd "$(dirname "$0")" && pwd)"
src="${OWRT_SRC:-$HOME/dev/openwrt}"
tc="$(ls -d "$src"/staging_dir/toolchain-arm_cortex-a9_gcc-*_musl_eabi | head -n 1)"
sortie="${1:-$ici/flot-udp}"
STAGING_DIR="$src/staging_dir" "$tc/bin/arm-openwrt-linux-muslgnueabi-gcc" -O2 -Wall -static -o "$sortie" "$ici/flot-udp.c"
ssh -o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o LogLevel=ERROR -o BatchMode=yes \
    "root@${OWRT_HOST:-192.168.2.1}" 'cat > /tmp/flot-udp; chmod 755 /tmp/flot-udp' < "$sortie"
echo "déposé : /tmp/flot-udp sur la borne"
