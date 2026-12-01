---
statut: acceptée
date: 2026-11-18
---

# Sources autorisées dans la salle blanche du pilote `wl`

## Contexte

L'[ADR 0002](0002-salle-blanche-wl-apple.md) fixe la méthode : des lecteurs analysent le `wl` d'Apple et produisent des specs en prose, puis un écrivain code le pilote à partir de ces specs. Il restait à dire quelles autres sources chacun peut lire. Trois familles existent :

- le code Broadcom publié sous licence libre dans Linux (`brcm80211` sous ISC, `b43`/`bcma`/`ssb` sous GPL) et les specs b43 écrites en salle blanche ;
- les archives GPL des constructeurs, qui mêlent des fichiers sous licence libre et des fichiers marqués « Broadcom Proprietary and Confidential » ;
- les SDK divulgués.

Cadre juridique [DÉDUIT, lecture générale, pas un avis de juriste] :
- l'art. 6 de la directive 2009/24/CE couvre la décompilation de **la copie licitement détenue** (le `wl` de la borne), pas le code source de Broadcom, qui est une autre œuvre ;
- en droit français, la copie privée ne s'applique pas aux logiciels (art. L122-5 CPI) ;
- la directive 2016/943 vise l'utilisation d'un secret d'affaires dont on sait qu'il a été obtenu illicitement.

Sources : volets 2 et 3 du ticket Organisation du flux salle blanche *(non publié)*.

## Décision

- **Libre pour les trois rôles (lecteur, relecteur, écrivain)** : le code Broadcom de Linux sous ISC ou GPL et les specs b43. Même chose pour les fichiers d'archives GPL dont l'en-tête porte une licence libre explicite.
- **L'humain et les lecteurs, sans restriction d'usage** (révisé le 18/11/2026 à la demande de l'humain : matériel obsolète, sans maintenance) : les fichiers « Proprietary » publiés officiellement par un constructeur dans son archive GPL. **Jamais l'écrivain**, pour que la séparation des rôles tienne. Chaque spec qui s'en sert l'indique par `[SOURCE : archive GPL <constructeur>, <fichier>]`.
- **SDK divulgués : hors du flux outillé.** Les agents du projet ne les cherchent pas, ne les téléchargent pas, ne les analysent pas et ne s'en servent pas pour les specs ou le pilote. L'humain a exprimé le souhait de s'en servir ; ce point reste hors du travail des agents.
- **Projets tiers hors salle blanche** (`b43-next`, `b43-ac-wip`, `bcm4360-acphy`, PR OpenWrt 25788 et 26717 ; aucun n'est en salle blanche, voir origine des portages tiers *(non publié)*) : chacun peut lire leur documentation. Leur code n'est lu que par les lecteurs, et seulement pour comparer, jamais par l'écrivain. Aucun ne sert de base (origine établie le 18/11 : traces, désassemblage et décompilation de `wl.ko`). Les **sorties de décompilation publiées par des tiers** (par exemple les fichiers décompilés du dépôt `bcm4360-acphy`) sont du code Broadcom reproduit sans autorisation : elles suivent la règle des SDK divulgués, et les agents n'y touchent pas.

## Alternatives écartées

- **Fichiers « Proprietary » réservés aux lecteurs, et seulement au besoin** (première version de cette décision) : élargie à la demande de l'humain.
- **Règle stricte (aucun fichier « Proprietary »)** : plus sûre pour une intégration dans Linux ou OpenWrt, mais elle se prive d'un recours utile pour un projet personnel. Les étiquettes permettent d'y revenir avant une publication.
- **Tout lire, SDK divulgués compris** : l'acquisition elle-même pose problème (secret d'affaires obtenu illicitement), et la salle blanche ne protège que contre la reprise de la forme du code.

## Conséquences

- Toute spec qui s'appuie sur un fichier « Proprietary » est repérable. Avant une publication, on retire ces specs et on réécrit les parties du pilote qui en dépendent, ou on les vérifie autrement.
- `brcmsmac` (PHY N et LCN) est une base légitime pour l'architecture des PHY.
