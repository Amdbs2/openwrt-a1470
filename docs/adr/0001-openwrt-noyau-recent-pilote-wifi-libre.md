---
statut: acceptée
date: 2026-11-18
---

# OpenWrt sur noyau récent, avec un pilote Wi-Fi libre à écrire pour les deux radios internes

## Contexte

Le SoC BCM53018 (Northstar) est pris en charge par le noyau principal et la cible OpenWrt `bcm53xx`, switch `b53` compris [VÉRIFIÉ]. Le Wi-Fi bloque : aucun pilote libre ne fait fonctionner le BCM4360 sous Linux ARM. `brcmfmac` ne couvre pas cette puce, le 11ac de `b43` est marqué BROKEN depuis 2017, et le Wi-Fi de l'Asus RT-AC68U (BCM4708 + BCM4360) n'a jamais été pris en charge par OpenWrt [VÉRIFIÉ]. Le seul pilote ARM qui existe est le blob `wl.ko` des firmwares Asus/FreshTomato. Ce blob est lié à un noyau Broadcom SDK figé (2.6.36 / 4.1.x), ne peut pas être recompilé [VÉRIFIÉ] et ne fonctionne pas avec un noyau OpenWrt moderne [DÉDUIT]. L'étude de faisabilité conseillait de viser seulement un démarrage en Ethernet. Le cadrage a choisi d'aller au-delà. Sources : [recherche, sections Noyau et Wi-Fi](../recherche/portage-a1470.md), cadrage *(non publié)*.

## Décision

- Le système est OpenWrt sur un noyau **récent**.
- Le Wi-Fi passe par un **pilote libre** à écrire ou à compléter. Ce pilote se fonde sur la rétro-ingénierie du `wl` d'Apple (méthode : [ADR 0002](0002-salle-blanche-wl-apple.md)).
- Le Wi-Fi utilise **uniquement les deux radios BCM4360 internes** (`bwl0` 5 GHz, `bwl1` 2,4 GHz).
- Objectif : les **deux radios en AP 802.11ac VHT80**, comme sous le firmware Apple. Ce n'est pas un premier jalon en 11n.
- Le Wi-Fi est l'**objectif**, pas une condition d'abandon. La clause « si c'est infaisable, le plan conclut à l'abandon » a été retirée le 18/11.

## Alternatives écartées

- **Noyau Broadcom SDK figé avec le `wl.ko` d'Asus.** C'est la seule voie vers un Wi-Fi qui fonctionne tout de suite, mais elle ne donne pas un vrai OpenWrt moderne : le noyau reste ancien et le blob ne peut pas être recompilé (Q4).
- **Clé USB Wi-Fi ou remplacement des cartes radio.** La destination fixée au cadrage, ce sont les radios internes de la borne.
- **Firmware Apple modifié.** La destination est Linux/OpenWrt. Le firmware Apple ne sert que de secours ([ADR 0003](0003-ecriture-banque-secondaire-seule.md)).
- **Commencer par le 11n.** Écarté en Q7 : on vise directement le maximum.
- **Abandonner si le Wi-Fi s'avère infaisable.** Clause retirée le 18/11.

## Conséquences

- Le projet repose sur un travail que la communauté n'a jamais mené à bout : un pilote BCM4360 complet, avec l'AC-PHY, la radio et la calibration [VÉRIFIÉ pour l'absence de pilote ; DÉDUIT pour l'ampleur].
- Le chemin se découpe en deux étapes. L'étape 1 *(non publié)* démarre OpenWrt en Ethernet seul. L'étape 2 apporte le Wi-Fi ; la carte `wl` *(non publié)* la prépare en parallèle.
- Plusieurs points restent ouverts : le choix du microcode d11 (celui extrait du `wl` ou un microcode libre), le banc de test, et les conditions de publication du pilote.
