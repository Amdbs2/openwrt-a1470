#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Assemble selecteur.S avec la chaîne croisée de l'arbre OpenWrt.
#   assemble.sh <sortie.bin>
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
src="${OWRT_SRC:-$HOME/dev/openwrt}"
cross="$(ls -d "$src"/staging_dir/toolchain-arm*/bin | head -1)/arm-openwrt-linux-"
out="${1:?usage: assemble.sh <sortie.bin>}"
export STAGING_DIR="$src/staging_dir"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT
"${cross}gcc" -nostdlib -nostartfiles -Wl,-Ttext=0 -Wl,--build-id=none \
    -o "$tmp/selecteur.elf" "$here/selecteur.S"
"${cross}objcopy" -O binary "$tmp/selecteur.elf" "$out"
"${cross}objdump" -d "$tmp/selecteur.elf" > "${out%.bin}.lst"
echo "$(stat -c %s "$out") octets -> $out"
