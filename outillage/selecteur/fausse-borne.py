#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""
Fausse borne pour essayer bin/borne-selecteur sans la vraie (BORNE_SSH).

Elle tient les partitions dans des fichiers (dossier FAUSSE_BORNE) et
interprète les seules commandes que le script envoie. L'écriture suit la
physique d'une NOR : sans effacement, un bit ne passe que de 1 à 0.
FAUSSE_PANNE=muette : les écritures de flash0 sont ignorées (banque protégée).
FAUSSE_PANNE=coupe  : l'écriture de l'image s'arrête à la moitié.
"""
import hashlib
import os
import re
import sys

d = os.environ["FAUSSE_BORNE"]
panne = os.environ.get("FAUSSE_PANNE", "")
cmd = " ".join(sys.argv[1:])


def chemin(dev):
    return os.path.join(d, dev + ".bin")


def lit(dev):
    return bytearray(open(chemin(dev), "rb").read())


m = re.fullmatch(r"/bin/dd if=/dev/r(flash\d)\.raw bs=65536( skip=(\d+) count=1)?"
                 r" 2>/dev/null( \| openssl dgst -sha256)?", cmd)
if m:
    data = lit(m.group(1))
    if m.group(2):
        off = int(m.group(3)) * 65536
        data = data[off:off + 65536]
    if m.group(4):
        print("(stdin)= " + hashlib.sha256(data).hexdigest())
    else:
        sys.stdout.buffer.write(data)
    sys.exit(0)

m = re.fullmatch(r"(/sbin/flashctl /dev/r(flash\d)\.raw erase </dev/null && )?"
                 r"/bin/dd of=/dev/r(flash\d)\.raw ibs=4096 obs=65536( seek=(\d+))?",
                 cmd)
if m:
    dev = m.group(3)
    assert dev in ("flash0", "flash1"), dev
    data = lit(dev)
    if m.group(1):
        assert m.group(2) == dev
        data = bytearray(b"\xff" * len(data))
    new = sys.stdin.buffer.read()
    if panne == "coupe" and len(new) > 65536:
        new = new[:len(new) // 2]
    off = int(m.group(5) or 0) * 65536
    assert off + len(new) <= len(data)
    if not (panne == "muette" and dev == "flash0"):
        for i, b in enumerate(new):
            data[off + i] &= b
    open(chemin(dev), "wb").write(data)
    sys.exit(0)

sys.exit("fausse borne : commande non prévue : " + cmd)
