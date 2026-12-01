#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""
Banc d'émulation du sélecteur (Unicorn, Cortex-A9), avant toute écriture.

Il reproduit l'état que le CFE laisse au saut (image de la banque en RAM à
0x8C000000, registres, MMU coupée) et vérifie :

  apple    sans appui sur le bouton : le sélecteur saute dans la copie du
           firmware Apple avec tous les registres du CFE et les GPIO remis
           en état, sans jamais réexécuter une adresse réécrite (cache L2) ;
           puis le programme de tête d'Apple décompresse le noyau, comparé
           au noyau extrait du dump, et l'état au saut dans le noyau est
           comparé à celui d'un lancement direct de flash0 ;
  fenêtre  avec une horloge simulée, pour les deux réglages du système par
           défaut (Apple ou Linux) : sans appui, bouton tenu, rebonds, appui
           tardif, UART muet, compteur de cycles figé ; côté Linux, saut au
           blob recopié avec r0 = 0, r1 = ~0, r2 = 0 et, avec --noyau-linux,
           décompression du zImage jusqu'au saut dans le noyau.

Usage :
  emule.py --image dumps/selecteur/flash1-selecteur.bin \
           --flash0 dumps/2026-11-18/flash0.bin \
           --noyau-apple dumps/2026-11-18/netbsd-noyau-banque0.bin
"""

import argparse
import ctypes
import struct
import sys

from unicorn import (Uc, UcError, UC_ARCH_ARM, UC_MODE_ARM, UC_HOOK_BLOCK,
                     UC_HOOK_CODE, UC_HOOK_MEM_UNMAPPED, UC_HOOK_MEM_WRITE,
                     UC_PROT_ALL)
from unicorn import arm_const as A

BANK = 0xE00000
BASE = 0x8C000000
RAM_HI = 0x80000000
RAM_SIZE = 0x10000000           # 256 Mio
LOW_ALIAS = 0x08000000          # les 128 premiers Mio sont aussi vus en 0
CC = 0x18000000
GPIOIN, GPIOOUT, GPIOOUTEN = 0x60, 0x64, 0x68
BTN = 1 << 22
LEDS = (1 << 10) | (1 << 11)
KERNEL_APPLE = 0x80100000
GZBOOT = 0x88000000             # adresse de lien du programme de tête d'Apple
FLASH = 0x1E000000
HORLOGE = 0xF00                 # compteur simulé, voir horloge_simulee()

CFE_REGS = {
    A.UC_ARM_REG_R0: 0, A.UC_ARM_REG_R1: 0xA8D,
    A.UC_ARM_REG_R2: 0x80200000, A.UC_ARM_REG_R3: 0x43464531,
    A.UC_ARM_REG_R4: 0x44444444, A.UC_ARM_REG_R5: 0x55555555,
    A.UC_ARM_REG_R6: 0x66666666, A.UC_ARM_REG_R7: 0x77777777,
    A.UC_ARM_REG_R8: 0x88888888, A.UC_ARM_REG_R9: 0x99999999,
    A.UC_ARM_REG_R10: 0xAAAAAAAA, A.UC_ARM_REG_R11: 0xBBBBBBBB,
    A.UC_ARM_REG_R12: 0xCCCCCCCC, A.UC_ARM_REG_SP: 0x00EFFF00,
    A.UC_ARM_REG_LR: 0x00F2E500,
}
NOMS = {A.UC_ARM_REG_SP: "sp", A.UC_ARM_REG_LR: "lr"}
NOMS.update({getattr(A, "UC_ARM_REG_R%d" % i): "r%d" % i for i in range(13)})

echecs = []


def verifie(cond, texte):
    print("  [%s] %s" % ("ok" if cond else "ÉCHEC", texte))
    if not cond:
        echecs.append(texte)


class Borne:
    """RAM, ChipCommon (GPIO, UART) et état du CFE au saut."""

    puce = None                 # dump des 32 Mio de la puce, si fourni

    def __init__(self, image, bouton=lambda n: False, pas=1000):
        self.uc = uc = Uc(UC_ARCH_ARM, UC_MODE_ARM)
        uc.ctl_set_cpu_model(17)            # UC_CPU_ARM_CORTEX_A9
        self.buf = ctypes.create_string_buffer(RAM_SIZE)
        ptr = ctypes.addressof(self.buf)
        uc.mem_map_ptr(RAM_HI, RAM_SIZE, UC_PROT_ALL, ptr)
        uc.mem_map_ptr(0, LOW_ALIAS, UC_PROT_ALL, ptr)
        self.gpio = {GPIOOUT: 0x00020C00, GPIOOUTEN: 0x00020400}
        self.gpio0 = dict(self.gpio)
        self.bouton = bouton
        self.lectures = 0
        self.ticks = 0
        self.pas = pas
        self.leds = set()
        self.uart = bytearray()
        self.hors_carte = []
        uc.mmio_map(CC, 0x1000, self._lit, None, self._ecrit, None)
        # Autres périphériques du SoC (contrôleur de cache L2 que coupe le
        # zImage, etc.) : lus à zéro, écritures comptées. Le sélecteur ne
        # doit jamais y toucher.
        self.autres = []
        uc.mmio_map(CC + 0x1000, 0x01FFF000, lambda *_: 0, None,
                    lambda uc, off, size, val, _:
                    self.autres.append(CC + 0x1000 + off), None)
        uc.hook_add(UC_HOOK_MEM_UNMAPPED, self._absent)
        self.ecrit_ram(BASE, image)
        if self.puce:
            # Le programme de tête d'Apple recopie la table de pages du CFE
            # (lue par TTBR0) avant de rallumer la MMU. Le CFE tourne sur la
            # table d'identité de flash4 + 0x20000, vue par la fenêtre flash ;
            # toutes ses entrées sont du domaine 0. [DÉDUIT pour TTBR0 et
            # DACR : valeurs non relevées sur la borne]
            uc.mem_map(FLASH, len(self.puce), UC_PROT_ALL)
            uc.mem_write(FLASH, self.puce)
            uc.reg_write(A.UC_ARM_REG_CP_REG, (15, 0, 0, 2, 0, 0, 0,
                                               FLASH + 0x20000))
            uc.reg_write(A.UC_ARM_REG_CP_REG, (15, 0, 0, 3, 0, 0, 0,
                                               0x55555555))
        uc.reg_write(A.UC_ARM_REG_CPSR, 0xDF)   # mode système, IRQ/FIQ masquées
        for reg, val in CFE_REGS.items():
            uc.reg_write(reg, val)

    def surveille_cache(self):
        """
        Garde-fou contre le défaut vu sur la borne le 19/11/2026 : le CFE
        laisse le cache L2 allumé, et du code réécrit à une adresse déjà
        exécutée peut être servi dans son ancienne version. L'émulateur n'a
        pas de cache ; on relève donc toute exécution d'une ligne de cache
        (32 octets) modifiée après avoir été exécutée. Rend la liste des
        adresses fautives, remplie au fil de l'exécution.
        """
        vues, sales, fautes = set(), set(), []

        def bloc(uc, adresse, size, _):
            for ligne in range(adresse >> 5, (adresse + max(size, 1) - 1 >> 5) + 1):
                if ligne in sales and len(fautes) < 8:
                    fautes.append(ligne << 5)
                vues.add(ligne)

        def ecrit(uc, acces, adresse, size, val, _):
            ligne = adresse >> 5
            if ligne in vues:
                sales.add(ligne)

        self._cache = [self.uc.hook_add(UC_HOOK_BLOCK, bloc),
                       self.uc.hook_add(UC_HOOK_MEM_WRITE, ecrit)]
        return fautes

    def fin_surveillance(self):
        for h in self._cache:
            self.uc.hook_del(h)

    def ecrit_ram(self, adresse, data):
        ctypes.memmove(ctypes.addressof(self.buf) + adresse - RAM_HI,
                       data, len(data))

    def ram(self, adresse, taille):
        off = adresse - RAM_HI if adresse >= RAM_HI else adresse
        return self.buf.raw[off:off + taille] if taille < 1 << 20 else \
            ctypes.string_at(ctypes.addressof(self.buf) + off, taille)

    def _lit(self, uc, off, size, _):
        if off == GPIOIN:
            self.lectures += 1
            return 0 if self.bouton(self.lectures) else BTN
        if off in self.gpio:
            return self.gpio[off]
        if off == HORLOGE:
            self.ticks = (self.ticks + self.pas) & 0xFFFFFFFF
            return self.ticks
        if off == 0x305:
            return 0x60                     # UART : émetteur libre
        return 0

    def _ecrit(self, uc, off, size, val, _):
        if off in self.gpio:
            self.gpio[off] = val
            if off == GPIOOUT:
                self.leds.add(val & LEDS)
        elif off == 0x300:
            self.uart.append(val & 0xFF)

    def _absent(self, uc, acces, adresse, size, val, _):
        self.hors_carte.append((uc.reg_read(A.UC_ARM_REG_PC), adresse))
        return False

    def court(self, depart, arrets, maxi=0):
        """Exécute jusqu'à l'une des adresses d'arrêt ; rend le PC final."""
        etat = {"pc": None}
        debut = [depart]

        def code(uc, adresse, size, _):
            if adresse in arrets and not (debut and adresse == debut[0]):
                etat["pc"] = adresse
                uc.emu_stop()
            if debut:
                debut.clear()

        hooks = [self.uc.hook_add(UC_HOOK_CODE, code, begin=a, end=a)
                 for a in set(arrets) | {depart}]
        try:
            self.uc.emu_start(depart, 0xFFFFFFF0, count=maxi)
        except UcError as e:
            print("  arrêt de l'émulateur : %s, pc=0x%x, accès hors carte : %s"
                  % (e, self.uc.reg_read(A.UC_ARM_REG_PC),
                     ["pc=0x%x @0x%x" % x for x in self.hors_carte[-3:]]))
        for h in hooks:
            self.uc.hook_del(h)
        return etat["pc"]

    def registres(self):
        return {r: self.uc.reg_read(r) for r in CFE_REGS}


def regle(image, **mots):
    """Change des mots de l'en-tête du sélecteur (fenêtre, tenue, plafond)."""
    pos = {"fenetre": 0x2C, "tenue": 0x30, "plafond": 0x34, "tours": 0x38,
           "defaut": 0x3C}
    img = bytearray(image)
    for nom, val in mots.items():
        struct.pack_into("<I", img, pos[nom], val)
    return bytes(img)


def horloge_simulee(image):
    """
    Unicorn ne donne pas un compteur de cycles exploitable. Pour essayer la
    logique de la fenêtre, les deux lectures de PMCCNTR du sélecteur sont
    remplacées par la lecture d'un compteur simulé dans la page du
    ChipCommon (r12 y pointe aux deux endroits). Ce sont les deux seuls
    mots qui diffèrent de l'image réelle ; l'essai « apple » se fait aussi
    sur l'image réelle, sans cette substitution.
    """
    img = bytearray(image)
    n = 0
    for reg in (4, 5):
        mrc = struct.pack("<I", 0xEE190F1D | reg << 12)
        ldr = struct.pack("<I", 0xE59C0000 | reg << 12 | HORLOGE)
        pos = bytes(img[:0x1000]).find(mrc)
        while pos >= 0:
            img[pos:pos + 4] = ldr
            n += 1
            pos = bytes(img[:0x1000]).find(mrc, pos + 4)
    assert n == 2, "lectures de PMCCNTR attendues : 2, trouvées : %d" % n
    return bytes(img)


def essai_apple(image, flash0, noyau_apple):
    entree = BASE + struct.unpack_from("<I", image, 0x18)[0]
    print("apple : image réelle, sans appui (compteur de l'émulateur, "
          "quel qu'il soit)")
    # Apple forcé comme système par défaut : un seul mot de l'en-tête change
    b = Borne(regle(image, plafond=20000, defaut=0))
    fautes = b.surveille_cache()
    pc = b.court(BASE, [entree, BASE])
    etat_apple(b, pc, flash0, image)

    if not noyau_apple or not Borne.puce:
        print("  (suite dans le programme de tête d'Apple sautée : "
              "--noyau-apple et --puce absents)")
        return
    print("apple : suite dans le programme de tête d'Apple")
    # Jusqu'à sa recopie à son adresse de lien, sous surveillance du cache
    pc = b.court(entree, [GZBOOT + 0x50])
    b.fin_surveillance()
    verifie(pc == GZBOOT + 0x50,
            "le programme de tête s'est recopié à 0x%08x" % GZBOOT)
    verifie(not fautes, "aucun code réécrit puis réexécuté (cache L2) %s"
            % ["0x%x" % f for f in fautes])
    pc = b.court(GZBOOT + 0x50, [KERNEL_APPLE])
    verifie(pc == KERNEL_APPLE, "saut dans le noyau NetBSD (0x%08x)"
            % KERNEL_APPLE)
    n = len(noyau_apple)
    verifie(b.ram(KERNEL_APPLE, n) == noyau_apple,
            "noyau décompressé identique au dump (%d octets)" % n)

    print("apple : référence, flash0 lancée directement (comme le CFE)")
    ref = Borne(flash0)
    pc = ref.court(BASE, [KERNEL_APPLE])
    verifie(pc == KERNEL_APPLE, "la référence atteint le noyau")
    # Seule différence admise : l'adresse du flux compressé, que le
    # programme de tête garde dans r4 et dans une case morte de sa pile.
    # Le noyau ne reçoit que r0 à r3.
    flux = entree + 0x8164
    args = [A.UC_ARM_REG_R0, A.UC_ARM_REG_R1, A.UC_ARM_REG_R2, A.UC_ARM_REG_R3]
    verifie([b.uc.reg_read(r) for r in args] == [ref.uc.reg_read(r) for r in args],
            "mêmes arguments r0 à r3 à l'entrée du noyau que la référence")
    diff = ["%s : 0x%x au lieu de 0x%x" % (NOMS[r], v, ref.registres()[r])
            for r, v in b.registres().items()
            if v != ref.registres()[r] and v != flux]
    verifie(not diff, "autres registres identiques, sauf l'adresse du flux %s"
            % (diff or ""))
    x = b.ram(RAM_HI, BASE - RAM_HI)
    y = ref.ram(RAM_HI, BASE - RAM_HI)
    autres = [i for i in range(0, len(x), 4) if x[i:i + 4] != y[i:i + 4]
              and struct.unpack_from("<I", x, i)[0] != flux] if x != y else []
    nb = sum(x[i:i + 4] != y[i:i + 4] for i in range(0, 0x100000, 4))
    verifie(not autres and nb <= 4,
            "192 premiers Mio de RAM identiques à la référence, sauf %d "
            "case(s) de pile morte portant l'adresse du flux" % nb)
    verifie(ref.gpio == b.gpio, "GPIO identiques à la référence")
    cp = [(1, 0, 0, 0), (2, 0, 0, 0), (2, 0, 0, 2), (3, 0, 0, 0)]
    lit = lambda x: [x.uc.reg_read(A.UC_ARM_REG_CP_REG, (15, 0, 0) + c)
                     for c in cp]
    verifie(lit(ref) == lit(b), "SCTLR, TTBR0, TTBCR, DACR identiques")


def etat_apple(b, pc, flash0, image):
    off, taille = struct.unpack_from("<II", image, 0x18)
    verifie(pc == BASE + off, "saut dans la copie Apple (0x%08x)" % (BASE + off))
    diff = ["%s=0x%x" % (NOMS[r], v) for r, v in b.registres().items()
            if v != CFE_REGS[r]]
    verifie(not diff, "registres du CFE restaurés %s" % (diff or ""))
    verifie(b.uc.reg_read(A.UC_ARM_REG_CPSR) & 0xFF == 0xDF,
            "mode système, interruptions masquées")
    verifie(b.ram(BASE + off, taille) == flash0[:taille],
            "copie Apple en RAM identique à flash0 (0x%x octets)" % taille)
    verifie(b.gpio == b.gpio0, "GPIO remis dans l'état d'entrée")
    verifie(not b.uart, "rien d'écrit sur l'UART")
    verifie(not b.hors_carte and not b.autres,
            "aucun accès hors carte ni à un autre périphérique")


def etat_linux(b, pc, image, uart=True):
    off, size, load = struct.unpack_from("<III", image, 8)
    verifie(pc == load, "saut à l'adresse du blob Linux (0x%08x)" % load)
    r = b.uc.reg_read
    verifie((r(A.UC_ARM_REG_R0), r(A.UC_ARM_REG_R1), r(A.UC_ARM_REG_R2))
            == (0, 0xFFFFFFFF, 0), "r0 = 0, r1 = ~0, r2 = 0")
    verifie(b.ram(load, size) == image[off:off + size],
            "blob recopié intact (%d octets)" % size)
    verifie(b.gpio[GPIOOUT] & LEDS == 1 << 10 and
            b.gpio[GPIOOUTEN] & LEDS == LEDS,
            "LED verte allumée, ambre éteinte (actives à l'état bas)")
    if uart:
        verifie(b"jumping to kernel" in b.uart, "messages sur l'UART")
    verifie(not b.hors_carte and not b.autres,
            "aucun accès hors carte ni à un autre périphérique")


def suite_linux(b, image):
    load = struct.unpack_from("<I", image, 0x10)[0]
    print("  suite dans le décompresseur du zImage (long)")
    # Le décompresseur place le noyau au début du bloc de 128 Mio où il
    # tourne, plus 0x8000 : alias bas (0x8000) ou adresse native (0x80008000).
    noyau = (load & 0xF8000000) + 0x8000
    pc = b.court(load, [noyau])
    verifie(pc == noyau, "saut dans le noyau Linux décompressé (0x%x)" % noyau)
    r2 = b.uc.reg_read(A.UC_ARM_REG_R2)
    dans_ram = r2 < LOW_ALIAS or RAM_HI <= r2 < RAM_HI + RAM_SIZE
    magie = b.ram(r2, 4) if dans_ram else b""
    verifie(magie == b"\xd0\x0d\xfe\xed",
            "r2 pointe un arbre matériel (0x%x)" % r2)
    verifie(not b.hors_carte, "aucun accès hors carte")


def essais_fenetre(image, flash0, defaut, suite_noyau):
    """
    Logique de la fenêtre, avec l'horloge simulée (1000 ticks par tour),
    pour un système par défaut donné (0 = Apple, 1 = Linux).
    """
    image = regle(image, defaut=defaut)
    sim = horloge_simulee(image)
    fenetre, tenue = struct.unpack_from("<II", image, 0x2C)
    load = struct.unpack_from("<I", image, 0x10)[0]
    apple = struct.unpack_from("<I", image, 0x18)[0]
    arrets = [BASE + apple, load, BASE]
    tours = fenetre // 1000
    t_tenue = tenue // 1000
    repos, appui = ("linux", "apple") if defaut else ("apple", "linux")
    print("=== système par défaut : %s ; bouton tenu : %s ===" % (repos, appui))

    def etat(b, pc, chemin, **kw):
        if chemin == "apple":
            etat_apple(b, pc, flash0, image, **kw)
        else:
            etat_linux(b, pc, image)

    print("sans appui : réglages réels (%.1f s, tenue %.2f s)"
          % (fenetre * 64 / 1e9, tenue * 64 / 1e9))
    b = Borne(sim)
    pc = b.court(BASE, arrets)
    etat(b, pc, repos)
    verifie(len(b.leds) > 1, "la LED verte a clignoté")
    verifie(abs(b.lectures - tours) <= 2,
            "fenêtre de la durée prévue (%d tours)" % b.lectures)
    if suite_noyau and repos == "linux":
        suite_linux(b, image)

    print("bouton tenu à partir du 50e tour")
    b = Borne(sim, bouton=lambda n: n >= 50)
    pc = b.court(BASE, arrets)
    etat(b, pc, appui)
    verifie(abs(b.lectures - 50 - t_tenue) <= 2,
            "décision après la durée de tenue (%d tours)" % (b.lectures - 50))
    if suite_noyau and appui == "linux":
        suite_linux(b, image)

    print("UART muet (émetteur jamais libre), chemin Linux")
    b = Borne(sim, bouton=(lambda n: n >= 50) if appui == "linux"
              else (lambda n: False))
    lit0 = b._lit
    b.uc.mem_unmap(CC, 0x1000)
    b.uc.mmio_map(CC, 0x1000,
                  lambda uc, o, sz, d: 0 if o == 0x305 else lit0(uc, o, sz, d),
                  None, b._ecrit, None)
    pc = b.court(BASE, arrets)
    verifie(pc == load and not b.uart, "le saut a lieu sans rien émettre")

    print("rebond : appuis répétés plus courts que la tenue")
    court = max(t_tenue * 2 // 3, 1)
    b = Borne(sim, bouton=lambda n: n % (2 * court) < court)
    pc = b.court(BASE, arrets)
    etat(b, pc, repos)

    print("tardif : appui commencé trop près de la fin de la fenêtre")
    b = Borne(sim, bouton=lambda n: n >= tours - t_tenue // 2)
    pc = b.court(BASE, arrets)
    etat(b, pc, repos)

    print("compteur figé : bouton tenu en permanence, plafond d'itérations")
    b = Borne(regle(sim, plafond=30000), bouton=lambda n: True, pas=0)
    pc = b.court(BASE, arrets)
    etat(b, pc, repos)
    verifie(b.lectures == 30000 - 1, "arrêt au plafond (%d tours)" % b.lectures)

    print("compteur figé : bouton tenu à partir du 50e tour, repli compté "
          "en tours")
    b = Borne(regle(sim, tours=5000), bouton=lambda n: n >= 50, pas=0)
    pc = b.court(BASE, arrets)
    etat(b, pc, appui)
    verifie(b.lectures == 50 + 5000 - 1,
            "décision après le nombre de tours prévu (%d)" % (b.lectures - 50))

    print("compteur figé : appuis hachés, jamais assez longs")
    b = Borne(regle(sim, tours=5000, plafond=40000),
              bouton=lambda n: n % 4000 != 0, pas=0)
    pc = b.court(BASE, arrets)
    etat(b, pc, repos)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", required=True)
    ap.add_argument("--flash0", required=True)
    ap.add_argument("--noyau-apple")
    ap.add_argument("--puce", help="dump des 32 Mio de la puce (table de "
                    "pages du CFE), pour suivre le programme de tête d'Apple")
    ap.add_argument("--noyau-linux", action="store_true",
                    help="laisse aussi le zImage se décompresser")
    a = ap.parse_args()
    image = open(a.image, "rb").read()
    flash0 = open(a.flash0, "rb").read()
    noyau = open(a.noyau_apple, "rb").read() if a.noyau_apple else None
    if a.puce:
        Borne.puce = open(a.puce, "rb").read()
    assert len(image) == BANK and len(flash0) == BANK

    defaut = struct.unpack_from("<I", image, 0x3C)[0]
    assert defaut in (0, 1)
    print("image : système par défaut = %s" % ("Linux" if defaut else "Apple"))
    essai_apple(image, flash0, noyau)
    # Le réglage de l'image d'abord, puis l'autre : les deux sens sont essayés
    essais_fenetre(image, flash0, defaut, a.noyau_linux)
    essais_fenetre(image, flash0, 1 - defaut, False)
    if echecs:
        sys.exit("%d ÉCHEC(S)" % len(echecs))
    print("tous les essais passent")


if __name__ == "__main__":
    main()
