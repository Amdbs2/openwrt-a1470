#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""
Construit l'image « sélecteur » de flash1 (essai sans console, ADR 0005).

Disposition de la banque (14 Mio = 0xE00000) :
  0x000000  sélecteur (selecteur.S), 0x1000 octets avec le remplissage
  0x001000  blob Linux : zImage + DTB ajouté, initramfs dedans ; le DTB est
            retouché pour décrire cette disposition (partitions « selecteur »,
            « config », « apple-copie »)
  0x5C0000  zone « config » (384 Kio) : réglages conservés par a1470-config,
            vierge dans l'image
  apple_off copie du firmware Apple : flash0 du début jusqu'à son dernier
            octet différent de 0xFF (hors pied) ; le sélecteur y saute
            directement
  0xDFFFE0  pied laissé à 0xFF : flash1 n'a pas de pied valide, et le CFE
            la lance quand même quand celui de flash0 est invalide

Sorties (dans le dossier donné, à garder hors de git : elles contiennent
le firmware Apple) :
  flash1-selecteur.bin   image complète de flash1
  flash0-pied-zero.bin   dernier secteur de flash0 (64 Kio), pied à zéro
  flash0-pied-apple.bin  dernier secteur de flash0 d'origine (retour arrière)
  SHA256SUMS

Usage :
  construit.py --tete selecteur.bin --initramfs openwrt-…-initramfs.bin \
               --flash0 dumps/sauvegarde/flash0.bin --defaut linux \
               -o dumps/selecteur
"""

import argparse
import glob
import hashlib
import os
import re
import struct
import subprocess
import sys
import tempfile
import zlib

BANK = 0xE00000
FOOT = BANK - 32
SECT = 0x10000
HEAD_SIZE = 0x1000
LOAD_ADDR = 0x01000000
FLASH1 = 0xF00000               # position de flash1 dans la puce
CONFIG_OFF = 0x5C0000           # zone des réglages conservés (a1470-config)
CONFIG_SIZE = 0x60000
APPLE_PART = CONFIG_OFF + CONFIG_SIZE


def die(msg):
    sys.exit("construit: " + msg)


def blob_linux(image):
    """Extrait le blob noyau d'une image initramfs faite par a1470-bank.py.

    L'adresse de chargement de son en-tête doit être LOAD_ADDR ; celle que le
    sélecteur emploie est choisie à part (--charge)."""
    if image[4:8] != b"A147":
        die("l'image initramfs n'a pas la magie A147")
    off, size, load = struct.unpack_from("<III", image, 8)
    blob = image[off:off + size]
    if len(blob) != size or off + size != len(image):
        die("en-tête de l'image initramfs incohérent")
    if struct.unpack_from("<I", blob, 0x24)[0] != 0x016F2818:
        die("le blob ne commence pas par un zImage ARM")
    if load != LOAD_ADDR:
        die("adresse de chargement inattendue : 0x%x" % load)
    return blob


def partitions_selecteur(blob, dtc):
    """
    Remplace, dans l'arbre matériel ajouté au zImage, les partitions
    « kernel » et « rootfs » de flash1 par celles de l'image du sélecteur.
    Linux voit ainsi la zone « config » comme une partition à part, et ne
    peut pas déborder sur le noyau ou sur la copie Apple en l'écrivant.
    """
    debut, fin = struct.unpack_from("<II", blob, 0x28)
    zimage, dtb = blob[:fin - debut], blob[fin - debut:]
    if dtb[:4] != b"\xd0\x0d\xfe\xed":
        die("arbre matériel introuvable après le zImage")
    with tempfile.TemporaryDirectory() as tmp:
        src, dst = os.path.join(tmp, "a.dtb"), os.path.join(tmp, "b.dtb")
        open(src, "wb").write(dtb)
        dts = subprocess.run([dtc, "-q", "-I", "dtb", "-O", "dts", src],
                             check=True, capture_output=True, text=True).stdout
        m = re.search(r'memory@[0-9a-f]+ \{[^}]*?reg = <(0x[0-9a-f]+) ', dts)
        if not m:
            die("nœud memory introuvable dans l'arbre matériel")
        base = int(m.group(1), 16)
        for label in ("kernel", "rootfs"):
            dts, n = re.subn(r'\t+partition@[0-9a-f]+ \{\n\t+label = "%s";\n'
                             r'(?:\t+[^\n}]*\n)*\t+\};\n\n?' % label, "", dts)
            if n != 1:
                die("partition « %s » introuvable dans l'arbre matériel" % label)
        m = re.search(r'(\t+)partition@[0-9a-f]+ \{\n\t+label = "bank-footer";',
                      dts)
        if not m:
            die("partition « bank-footer » introuvable")
        t = m.group(1)
        nouvelles = ""
        for label, off, size in (("selecteur", 0, CONFIG_OFF),
                                 ("config", CONFIG_OFF, CONFIG_SIZE),
                                 ("apple-copie", APPLE_PART,
                                  BANK - SECT - APPLE_PART)):
            nouvelles += ("%spartition@%x {\n%s\tlabel = \"%s\";\n"
                          "%s\treg = <0x%x 0x%x>;\n%s};\n\n"
                          % (t, FLASH1 + off, t, label, t, FLASH1 + off, size, t))
        dts = dts[:m.start()] + nouvelles + dts[m.start():]
        subprocess.run([dtc, "-q", "-I", "dts", "-O", "dtb", "-o", dst, "-"],
                       input=dts, check=True, text=True)
        return zimage + open(dst, "rb").read(), base


def apple_utile(flash0):
    if len(flash0) != BANK:
        die("flash0 : taille inattendue")
    csum, end = struct.unpack_from(">II", flash0, FOOT)
    if not 0 < end < BANK or zlib.adler32(flash0[:end]) != csum:
        die("flash0 : pied Adler-32 invalide, dump à revoir")
    if flash0[FOOT + 8:] != b"\xff" * 24:
        die("flash0 : fin de pied inattendue")
    n = FOOT
    while n and flash0[n - 1] == 0xFF:
        n -= 1
    n = (n + 3) & ~3
    if n < end:
        die("flash0 : incohérence entre le pied et les données")
    return n


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tete", required=True)
    ap.add_argument("--initramfs", required=True)
    ap.add_argument("--flash0", required=True)
    ap.add_argument("-o", "--sortie", required=True)
    ap.add_argument("--fenetre", type=float, default=8.0,
                    help="durée de la fenêtre de choix, en secondes")
    ap.add_argument("--defaut", choices=["apple", "linux"], required=True,
                    help="système lancé sans appui sur le bouton")
    ap.add_argument("--charge", type=lambda v: int(v, 0), default=None,
                    help="adresse où le sélecteur copie le blob Linux (défaut : "
                    "base de la mémoire décrite par l'arbre matériel + "
                    "0x%08x, soit 0x81000000 pour une mémoire décrite à "
                    "0x80000000 ; une valeur qui ne correspond pas à l'arbre "
                    "matériel est refusée : le noyau ne démarrerait pas)"
                    % LOAD_ADDR)
    ap.add_argument("--dtc", help="compilateur d'arbres matériels (défaut : "
                    "celui de l'arbre du noyau OpenWrt)")
    a = ap.parse_args()

    tete = open(a.tete, "rb").read()
    flash0 = open(a.flash0, "rb").read()
    src = os.environ.get("OWRT_SRC", os.path.expanduser("~/dev/openwrt"))
    dtc = a.dtc or next(iter(glob.glob(os.path.join(
        src, "build_dir/target-*/linux-*/linux-*/scripts/dtc/dtc"))),
        None)
    if not dtc:
        die("dtc introuvable : le donner par --dtc")
    blob, base = partitions_selecteur(blob_linux(open(a.initramfs, "rb").read()), dtc)
    # Le zImage (AUTO_ZRELADDR) déduit la base physique de son adresse de
    # chargement : elle doit tomber dans la mémoire décrite par l'arbre
    # matériel, sinon le noyau meurt avant toute console (v0.2 du 02/12/2026,
    # construite à 0x01000000 pour une mémoire décrite à 0x80000000).
    attendu = base + LOAD_ADDR
    if a.charge is None:
        a.charge = attendu
    elif a.charge != attendu:
        die("--charge 0x%08x ne correspond pas à la mémoire de l'arbre matériel "
            "(base 0x%08x) : attendu 0x%08x" % (a.charge, base, attendu))
    print("chargement du blob Linux : 0x%08x (mémoire décrite à 0x%08x)"
          % (a.charge, base))

    if tete[4:8] != b"A14S":
        die("magie A14S absente du sélecteur")
    if len(tete) > HEAD_SIZE:
        die("sélecteur trop gros : 0x%x" % len(tete))

    apple_len = apple_utile(flash0)
    apple_off = (FOOT - apple_len) & ~0xFFF
    if apple_off < APPLE_PART:
        die("la copie Apple déborde sur la zone des réglages")
    libre = CONFIG_OFF - HEAD_SIZE
    print("Apple : 0x%x octets en 0x%x ; place pour Linux : %d octets, "
          "blob : %d octets" % (apple_len, apple_off, libre, len(blob)))
    if len(blob) > libre:
        die("blob Linux trop gros de %d octets" % (len(blob) - libre))

    img = bytearray(b"\xff" * BANK)
    img[:len(tete)] = tete
    img[HEAD_SIZE:HEAD_SIZE + len(blob)] = blob
    img[apple_off:apple_off + apple_len] = flash0[:apple_len]
    ticks = int(a.fenetre * 1e9 / 64)
    struct.pack_into("<IIII", img, 0x08, HEAD_SIZE, len(blob), a.charge, 0)
    struct.pack_into("<II", img, 0x18, apple_off, apple_len)
    struct.pack_into("<II", img, 0x28, BANK, ticks)
    struct.pack_into("<I", img, 0x3C, 1 if a.defaut == "linux" else 0)
    img = bytes(img)

    # Le sélecteur saute dans la copie, là où l'amorceur l'a chargée : elle
    # doit être flash0 à l'identique, du début à son dernier octet utile
    if img[apple_off:apple_off + apple_len] != flash0[:apple_len]:
        die("la copie Apple diffère de flash0")
    # flash1 ne doit pas avoir de pied valide (ni le CFE ni ACPd ne la
    # prennent alors pour une banque de secours)
    if img[FOOT:] != b"\xff" * 32:
        die("le pied de flash1 n'est pas vierge")

    zero = bytearray(flash0[BANK - SECT:])
    zero[SECT - 32:SECT - 24] = b"\x00" * 8
    orig = flash0[BANK - SECT:]
    # Une NOR ne passe que de 1 à 0 sans effacement : le bloc « zéro » doit
    # être atteignable depuis l'original par programmation seule
    if any(z & ~o for z, o in zip(zero, orig)):
        die("le bloc pied-zéro demande un effacement")

    os.makedirs(a.sortie, exist_ok=True)
    sorties = {
        "flash1-selecteur.bin": img,
        "flash0-pied-zero.bin": bytes(zero),
        "flash0-pied-apple.bin": orig,
    }
    with open(os.path.join(a.sortie, "SHA256SUMS"), "w") as sums:
        for nom, data in sorties.items():
            with open(os.path.join(a.sortie, nom), "wb") as f:
                f.write(data)
            h = hashlib.sha256(data).hexdigest()
            sums.write("%s  %s\n" % (h, nom))
            print("%s  %s (%d octets)" % (h[:16], nom, len(data)))
    print("copie Apple identique à flash0 sur 0x%x octets" % apple_len)


if __name__ == "__main__":
    main()
