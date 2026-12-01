#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-or-later
# Passe le banc d'émulation du sélecteur (emule.py) sur une image de flash1,
# avec ses trois volets : retour Apple, fenêtre de choix dans les deux sens,
# décompression du noyau Linux. À faire avant toute écriture de flash1.
#   outillage/selecteur/banc.sh [dossier des images]   # défaut dumps/selecteur
# Unicorn n'est pas dans le système : il vit dans un environnement Python
# durable, hors du dépôt (~/.local/share/routeur/banc-unicorn, ou BANC_VENV),
# créé au premier lancement (il faut alors Internet, pour PyPI). Version
# figée : celle des bancs du 19/11 et du 23/11/2026.
set -euo pipefail
here="$(cd "$(dirname "$0")/../.." && pwd)"
sel="${1:-$here/dumps/selecteur}"
# BORNE_DUMPS : dossier de la sauvegarde (flash0.bin) ; le noyau Apple décompressé y est
# déduit de flash0.bin au premier passage (premier flux gzip qui se décode en entier).
[ -d "$here/dumps/sauvegarde" ] && defdumps="$here/dumps/sauvegarde" || defdumps="$here/dumps/sauvegarde"
dumps="${BORNE_DUMPS:-$defdumps}"
venv="${BANC_VENV:-$HOME/.local/share/routeur/banc-unicorn}"
version=2.1.4

if ! "$venv/bin/python" -c "import unicorn" 2>/dev/null; then
    echo "banc : création de l'environnement $venv (unicorn $version)" >&2
    python3 -m venv "$venv"
    "$venv/bin/pip" install -q "unicorn==$version"
fi
[ "$("$venv/bin/python" -c 'import unicorn; print(unicorn.__version__)')" = "$version" ] ||
    { echo "banc : unicorn n'est pas en version $version dans $venv" >&2; exit 1; }

[ -f "$sel/flash1-selecteur.bin" ] || { echo "banc : $sel/flash1-selecteur.bin absent" >&2; exit 1; }
(cd "$sel" && sha256sum --quiet -c SHA256SUMS) || { echo "banc : images altérées" >&2; exit 1; }
[ -f "$dumps/flash0.bin" ] || { echo "banc : $dumps/flash0.bin absent (BORNE_DUMPS)" >&2; exit 1; }
noyau="$dumps/netbsd-noyau-banque0.bin"
if [ ! -f "$noyau" ]; then
    python3 -I - "$dumps/flash0.bin" "$noyau" <<'PY'
import sys, zlib
d = open(sys.argv[1], "rb").read()
i = d.find(b"\x1f\x8b\x08")
while i >= 0:
    try:
        o = zlib.decompressobj(31); k = o.decompress(d[i:])
        if o.eof and len(k) > 1 << 20:
            open(sys.argv[2], "wb").write(k); print("banc : noyau Apple décompressé", len(k), "octets", file=sys.stderr); break
    except zlib.error:
        pass
    i = d.find(b"\x1f\x8b\x08", i + 1)
else:
    sys.exit("banc : aucun noyau Apple dans flash0.bin")
PY
fi
echo "banc : $sel/flash1-selecteur.bin ($(sha256sum "$sel/flash1-selecteur.bin" | cut -c1-16)…), unicorn $version"
rm -f "$sel/banc-ok"
"$venv/bin/python" "$here/outillage/selecteur/emule.py" \
    --image "$sel/flash1-selecteur.bin" \
    --flash0 "$dumps/flash0.bin" \
    --noyau-apple "$noyau" \
    --noyau-linux
# Marque lue par bin/borne-selecteur avant toute écriture : empreinte de l'image passée au banc
sha256sum "$sel/flash1-selecteur.bin" | cut -d" " -f1 > "$sel/banc-ok"
echo "banc : marque écrite ($sel/banc-ok)"
