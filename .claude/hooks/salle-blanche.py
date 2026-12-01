#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-or-later
"""Barrières de la salle blanche du pilote wl (docs/spec/etape-2.md §3.2).

Hook PreToolUse : refuse (code 2) les lectures et écritures interdites à
chaque rôle, d'après le champ agent_type de l'entrée. Les refus sont
consignés dans salle-blanche/journal-barrieres.log (non versionné).

Précautions légères : protège contre l'accident, pas contre un contournement
délibéré. Bash n'est pas filtré ici : l'écrivain tourne dans le sandbox de sa
session (outillage/salle-blanche/ecrivain.json), le relecteur n'a pas Bash.
"""
import datetime
import json
import os
import sys

PROJET = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
OPENWRT = os.path.expanduser("~/dev/openwrt")
PILOTE = os.path.join(OPENWRT, "package/kernel/brcmsmac-a1470")
# L'extracteur nomme les symboles du wl : l'écrivain ne le lit pas.
EXTRACTEUR = [
    os.path.join(OPENWRT, "package/utils/a1470-fwcutter"),
    os.path.join(OPENWRT, "build_dir/target-arm_cortex-a9_musl_eabi/a1470-fwcutter"),
]
DTS_A1470 = os.path.join(
    OPENWRT,
    "target/linux/bcm53xx/files/arch/arm/boot/dts/broadcom/bcm53018-apple-a1470.dts",
)


def p(*parts):
    return os.path.join(PROJET, *parts)


# Chemins interdits en lecture, par rôle.
LECTURE_INTERDITE = {
    "ecrivain-wl": [
        p("dumps"),
        p("tools"),
        p("salle-blanche"),
        p("docs/recherche/wl"),
        p("vendor"),
        os.path.join(OPENWRT, "dl"),
        p("openwrt-patches"),
        *EXTRACTEUR,
    ],
    "relecteur-wl": [p("dumps"), p("tools")],
}

# Seuls chemins où chaque rôle peut écrire (None : pas de restriction).
ECRITURE_PERMISE = {
    "lecteur-wl": [p("salle-blanche/brouillons"), p("dumps/2026-11-18/analyse-wl")],
    "relecteur-wl": [p("docs/spec/wl"), p("salle-blanche/refus")],
    "ecrivain-wl": [PILOTE, DTS_A1470, p("docs/spec/wl/questions.md")],
}

# La session principale (aucun agent_type) n'écrit pas le code du pilote.
ECRITURE_INTERDITE_PRINCIPALE = [os.path.join(PILOTE, "src")]

OUTILS_LECTURE = {"Read", "Grep", "Glob", "NotebookRead"}
OUTILS_ECRITURE = {"Edit", "Write", "MultiEdit", "NotebookEdit"}


def normalise(chemin, cwd):
    if not chemin:
        return None
    chemin = os.path.expanduser(chemin)
    if not os.path.isabs(chemin):
        chemin = os.path.join(cwd, chemin)
    return os.path.realpath(chemin)


def sous(chemin, racine):
    racine = os.path.realpath(racine)
    return chemin == racine or chemin.startswith(racine + os.sep)


def contient(chemin, racine):
    """Vrai si une recherche lancée sur `chemin` descendrait dans `racine`."""
    return sous(os.path.realpath(racine), chemin)


def chemins_vises(outil, entree, cwd):
    """Chemins lus ou écrits par l'appel, et vrai si c'est une recherche."""
    if outil in ("Grep", "Glob"):
        base = normalise(entree.get("path") or cwd, cwd)
        motif = entree.get("pattern") if outil == "Glob" else entree.get("glob")
        vises = [base]
        if motif and os.path.isabs(os.path.expanduser(motif)):
            vises.append(normalise(motif.split("*")[0] or "/", cwd))
        return vises, True
    cle = "notebook_path" if outil.startswith("Notebook") else "file_path"
    return [normalise(entree.get(cle), cwd)], False


def journal(role, outil, chemin, motif):
    try:
        os.makedirs(p("salle-blanche"), exist_ok=True)
        with open(p("salle-blanche/journal-barrieres.log"), "a", encoding="utf-8") as f:
            f.write(
                f"{datetime.datetime.now().isoformat(timespec='seconds')}\t"
                f"{role or 'principale'}\t{outil}\t{chemin}\t{motif}\n"
            )
    except OSError:
        pass


def refuse(role, outil, chemin, motif):
    journal(role, outil, chemin, motif)
    print(
        f"Salle blanche : {motif} ({outil} sur {chemin}, rôle "
        f"{role or 'session principale'}). Voir docs/spec/etape-2.md §3.",
        file=sys.stderr,
    )
    sys.exit(2)


def main():
    try:
        donnees = json.load(sys.stdin)
    except (json.JSONDecodeError, ValueError):
        return
    role = donnees.get("agent_type")
    outil = donnees.get("tool_name", "")
    entree = donnees.get("tool_input") or {}
    cwd = donnees.get("cwd") or os.getcwd()

    if outil not in OUTILS_LECTURE | OUTILS_ECRITURE:
        return
    vises, recherche = chemins_vises(outil, entree, cwd)

    for chemin in filter(None, vises):
        for interdit in LECTURE_INTERDITE.get(role, []):
            if sous(chemin, interdit):
                refuse(role, outil, chemin, f"lecture interdite à ce rôle : {interdit}")
            if recherche and contient(chemin, interdit):
                refuse(
                    role, outil, chemin,
                    f"recherche trop large, elle descendrait dans {interdit} : "
                    "précise un sous-dossier permis",
                )
        if outil in OUTILS_ECRITURE:
            permis = ECRITURE_PERMISE.get(role)
            if permis is not None and not any(sous(chemin, r) for r in permis):
                refuse(role, outil, chemin, "écriture hors des dossiers de ce rôle")
            if role is None and any(sous(chemin, r) for r in ECRITURE_INTERDITE_PRINCIPALE):
                refuse(role, outil, chemin, "la session principale n'écrit pas le code du pilote")


if __name__ == "__main__":
    main()
