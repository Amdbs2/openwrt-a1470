---
statut: acceptée
date: 2026-11-18
---

# Rétro-ingénierie en salle blanche du `wl` d'Apple

## Contexte

Le pilote libre retenu par l'[ADR 0001](0001-openwrt-noyau-recent-pilote-wifi-libre.md) n'a ni code source ni documentation à partir desquels travailler [VÉRIFIÉ]. La borne contient le pilote Broadcom propriétaire `wl` 6.30.229.2908 (r429500), compilé pour NetBSD [VÉRIFIÉ SUR L'APPAREIL]. C'est une copie licite. L'art. 6 de la directive 2009/24/CE autorise la décompilation de cette copie à des fins d'interopérabilité, pour un usage personnel. La même directive interdit de redistribuer le code d'Apple ou de Broadcom. Un `wl.ko` ARM existe aussi dans les firmwares Asus. Sources : carte `wl` *(non publié)*, cadrage *(non publié)* (Q5/Q6), `CLAUDE.md` *(non publié)*, [glossaire](../../GLOSSARY.md).

## Décision

- On analyse le **`wl` du firmware Apple de la borne**.
- La méthode est la **salle blanche**, avec deux rôles séparés :
  - Les sous-agents qui lisent le binaire (Fable, skill `rea:reverse-engineer-anything`, Ghidra) ne produisent que des **specs en prose** dans `docs/recherche/wl/` : registres, séquences, tables décrites.
  - Le pilote libre est écrit à partir de ces specs, **sans jamais lire le code décompilé**.
- Rien ne va dans git qui vienne d'Apple ou de Broadcom : ni code décompilé, ni pseudo-code recopié, ni binaire. Le microcode et les tables extraites restent dans `dumps/`, que `.gitignore` exclut.
- Le **`wl.ko` d'Asus** ne sert qu'**en dernier recours**, et seulement après une nouvelle vérification du cadre légal.

## Alternatives écartées

- **Partir du `wl.ko` Asus.** Son cadre légal n'est pas vérifié comme l'est celui de la copie présente sur la borne. Il est donc réservé au dernier recours.
- **Réécrire directement le pilote à partir du code décompilé, sans séparer les rôles.** Le code d'Apple ou de Broadcom risquerait de passer dans les sources du pilote et dans git. Cela sortirait du cadre de l'art. 6.

## Conséquences

- Les specs en prose sont le seul lien entre l'analyse et l'écriture du pilote. Leur qualité limite donc celle du pilote.
- La séparation des rôles demande de la discipline outillée : un flux salle blanche à définir dans la spec de l'étape 2 (carte `wl` *(non publié)*).
- Deux points restent ouverts : la publication du pilote et des specs, qui dépend des conditions légales, et l'usage du microcode d11 extrait.
