# OpenWrt sur l'AirPort Time Capsule A1470 d'Apple

*English version: [README.md](README.md).*

Linux (OpenWrt, noyau 6.18) sur l'AirPort Time Capsule de 5e génération (modèle A1470, 2013), démarré **sans console série**, avec les deux radios Wi-Fi BCM4360 menées par un nouveau pilote libre. Apple ne met plus cet appareil à jour depuis 2019 ; il sert désormais de routeur.

> **État en décembre 2026.** La v0.2 ajoute le **pilote Wi-Fi** des deux radios, avec `a1470-fwcutter` et le service Wi-Fi, au système de base de la v0.1 (sélecteur de démarrage, OpenWrt avec l'Ethernet, le commutateur, l'USB, le SATA, les ventilateurs et les LED). Essayé sur une seule A1470.

## Nouveau dans la v0.2

- **Le Wi-Fi sur les deux radios** : le pilote (`openwrt/feed/brcmsmac-a1470`), `a1470-fwcutter`, qui extrait le microcode et les tables de la puce du firmware Apple de votre propre borne, et le service `a1470-wifi`, qui les charge depuis une clé USB au démarrage (le Wi-Fi ne tient pas dans `flash1`). Installation : [étape 7 du guide](docs/installation.md#7-wi-fi).
- **Le paquet Wi-Fi est épinglé** par une empreinte SHA-256 gardée sur la borne : une clé qui ne porte pas exactement le paquet que vous avez construit est refusée, au lieu de faire charger ses modules noyau.
- **Un seul script de construction**, `outillage/openwrt/construit-service.sh`, fait l'image de `flash1` et le paquet Wi-Fi qui va avec ; le service refuse un paquet construit pour un autre noyau.
- **Des réglages d'exemple** (`outillage/openwrt/wifi-exemples/`) : les paramètres du pilote en service sur la borne de l'auteur et deux fichiers `hostapd` sans secrets.
- **KFENCE** (contrôles de la mémoire par échantillonnage) est activé dans le noyau.
- **Essais de sécurité du pilote** : 8 heures de libFuzzer sur le chemin de réception (14,3 milliards d'exécutions, aucun rapport), une version instrumentée par UBSan passée sur la borne sans aucun rapport, puis 12 085 trames 802.11 malformées envoyées par l'air au point d'accès en marche : aucun plantage, aucune alerte de KFENCE ni du noyau.


## v0.2.1

Documentation seulement : [`docs/publication/provenance.md`](docs/publication/provenance.md) énonce une limite de plus de la méthode de salle blanche. Le code du pilote est écrit par un modèle de langage, dont on ne peut pas prouver que les données d'entraînement ne contiennent aucun code Broadcom. Aucun changement de code : les images et le paquet Wi-Fi construits avec la v0.2 restent valables.

## Corrections de la v0.1.2

Si vous avez construit une image avec la v0.1 ou la v0.1.1, reconstruisez-la avec la v0.1.2.

- **L'image de `flash1` construite en suivant le guide ne démarrait pas.** L'arbre matériel décrit la mémoire à `0x80000000`, mais `construit.py` faisait copier le noyau par le sélecteur à `0x01000000`. Le noyau meurt alors avant tout affichage : pas de ventilateur, pas de lien Ethernet. La borne reste récupérable : tenir le bouton reset pendant le clignotement vert lance le firmware Apple. `construit.py` lit maintenant la base de la mémoire dans l'arbre matériel et en déduit l'adresse de chargement (`0x81000000`) ; une valeur de `--charge` contraire à l'arbre matériel est refusée.
- **Deux machines branchées sur deux prises LAN différentes ne se joignaient pas.** L'amorceur laisse les ports 0 à 4 du switch protégés (registre page 0x00, adresse 0x24) : ils ne parlent qu'au processeur, et le pilote `b53` ne lève jamais cette protection. Chaque machine câblée joignait pourtant la borne et le Wi-Fi. Le nouveau patch noyau `721-net-dsa-b53-clear-protected-ports-on-Northstar.patch` (dans `openwrt/a1470.patch`) la lève, comme le fait le firmware Apple.

## Ce qui marche

| Partie                                                  | État                                                                                                                                                                                                        |
| ------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Démarrage                                               | Un petit sélecteur, dans la seconde banque de la flash, lance OpenWrt par défaut ; le bouton reset tenu pendant que la LED clignote en vert lance le firmware Apple d'origine. Ni console série ni soudure. |
| Ethernet, commutateur                                   | WAN et trois ports LAN ; routage avec NAT mesuré à 890 Mbit/s en descendant et 821 en montant (accès fibre 1 Gbit/s)                                                                                        |
| Les deux cœurs du processeur                            | Oui (le firmware Apple n'en utilise qu'un)                                                                                                                                                                  |
| USB, SATA, ventilateurs, température, LED, bouton reset | Oui ; le disque interne est vu, le partage du disque n'est pas en place                                                                                                                                     |
| Wi-Fi 5 GHz et 2,4 GHz | En service avec notre pilote : 802.11ac VHT80, WPA2/WPA3 et 802.11w ; 575 à 609 Mbit/s dans chaque sens vers un téléphone à 1 m, autant que le firmware Apple au même endroit                        |

## Ce qu'on a découvert sur la borne

Relevés faits sur l'appareil, sans console série (détails dans `docs/`) :

- **Le SoC est un Broadcom BCM53018**, pas le BCM53019 annoncé par les fiches en ligne : deux cœurs Cortex-A9 à 1 GHz, dont le firmware Apple n'utilise qu'un seul. **256 Mo de RAM**, pas 512.
- **Flash** : Macronix MX25L25635 de 32 Mo en boîtier **WSON-8** (une pince SOIC ne convient pas), cinq partitions : deux banques Apple identiques, une NVRAM, une zone de configuration, l'amorceur.
- **L'amorceur est un CFE Broadcom adapté par Apple**, et une banque n'est **pas chiffrée en flash**. Il ne vérifie qu'une somme **Adler-32**, sans signature : on peut lancer son propre code sans toucher à l'amorceur.
- **Le démon ACPd d'Apple réécrit `flash0` depuis `flash1`** au démarrage si le pied de `flash0` est invalide et celui de `flash1` valide. D'où l'image de `flash1` sans pied, et l'interdiction de `sysupgrade`.
- **Pas de plots de console série trouvés** sur la carte : d'où le sélecteur, qui s'installe et se règle sans console.
- **L'amorceur laisse le cache L2 allumé** : la première version du sélecteur, qui recopiait le firmware Apple en RAM avant d'y sauter, a bloqué le chemin Apple. Le chemin Linux a servi de sortie, et le banc d'émulation détecte désormais ce cas.
- **Le SATA passe par un contrôleur ASMedia ASM1061 en PCIe**, pas par le SoC. Les deux radios BCM4360 sont en PCIe : `pcie0` en 5 GHz, `pcie1` en 2,4 GHz. Leur calibration d'usine (171 variables par radio) est dans la NVRAM.
- **Le capteur thermique interne du SoC lit 418 °C** (valeur fausse) ; les températures fiables viennent du capteur EMC1413 de la carte.
- **Firmwares Apple 7.7.3 et 7.9.1** : même microcode Wi-Fi 840.1 ; la 7.9.1 corrige la pile réseau de NetBSD, mais pas les failles du pilote Wi-Fi d'Apple (CVE-2019-9501/9502).
- **Wi-Fi** : le débit montant plafonnait en MCS 7 à cause de la calibration IQ de réception (deux coefficients intervertis et un signe inversé dans notre spec). Une fois corrigée, la borne atteint les débits du firmware Apple.

## Wi-Fi

Les deux radios sont des Broadcom BCM4360. Jusqu'ici, aucun pilote Linux libre ne savait mener leur couche physique « AC-PHY » : `b43` s'arrête aux couches plus anciennes et `brcmfmac` ne couvre pas cette puce. Ce projet étend `brcmsmac` (le pilote du noyau pour les puces Broadcom SoftMAC plus anciennes) à l'AC-PHY, écrit en **salle blanche** à partir de spécifications en prose : voir la [provenance du pilote](docs/publication/provenance.md). Le microcode d11 de la puce et ses tables d'initialisation ne sont jamais distribués : `a1470-fwcutter` les extrait, au premier démarrage, du firmware Apple présent dans **votre** borne, comme `b43-fwcutter` le fait pour `b43`.

La même puce équipe l'AirPort Extreme A1521, les Mac d'environ 2013 à 2015 et plusieurs routeurs Northstar (RT-AC68U, R7000…). Les retours sont bienvenus ; rien n'a été essayé hors de l'A1470.

## Feuille de route

### Chantiers en cours

- **Les réglages éprouvés du pilote comme valeurs par défaut**, pour que `parametres` ne soit plus nécessaire à pleine vitesse.
- **Charge du processeur.** En Wi-Fi montant à pleine vitesse, le cœur qui sert les radios est occupé à environ 90 % ; la réception sans copie est écrite et en évaluation. Le routage filaire à 890 Mbit/s occupe l'autre cœur à 95-98 %.

### Ce qui manque

- **Canaux DFS (52 à 140)** : la détection radar est écrite, l'émission sur ces canaux n'est pas ouverte ; le point d'accès 5 GHz utilise les canaux 36 à 48.
- **Les règles d'autres pays** que la table « EU », et toute mesure de la puissance rayonnée.
- **Le disque interne** : vu par Linux, mais pas encore de partage de fichiers ni de service Time Machine.
- **Une interface web** (LuCI n'est pas dans l'image, pour la place) et **des images toutes faites** : tout se construit depuis les sources.
- **Le Wi-Fi sans clé USB** : le pilote et la pile mac80211 ne tiennent pas dans `flash1` à côté de la copie du firmware Apple.
- **Le réglage du pays** : le service Wi-Fi fixe le domaine réglementaire de Linux à `FR` ; il devrait suivre le `country_code` des fichiers `hostapd`.
- **Un démarrage plus robuste** : sélecteur isolé dans son propre bloc de flash et chien de garde matériel avec compteur de démarrages, qui bascule tout seul.
- **D'autres bornes et d'autres versions du firmware** : une seule A1470, sous le firmware Apple 7.7.3, a été essayée.
- **Du matériel inemployé** : le capteur de courant et l'accéléromètre sur I2C n'ont pas de pilote ; le capteur thermique propre au SoC donne une valeur fausse.

### Perspectives

- **Envoi en amont** : le support de la carte A1470 (Ethernet) à OpenWrt d'abord, puis `a1470-fwcutter`, puis l'AC-PHY à Linux (`linux-wireless`), ce qui demandera de publier les spécifications de la salle blanche.
- **Autres appareils à BCM4360** (AirPort Extreme A1521, Mac de 2013 à 2015, routeurs Northstar) : le pilote est générique, mais il lui faut les tables d'initialisation de la puce, tirées d'un firmware que l'utilisateur possède.
- **Un microcode d11 libre**, la dernière pièce fermée de la chaîne Wi-Fi, à long terme.
- **Essai du pilote SATA** : le disque interne est vu, mais ni la vitesse négociée, ni le débit, ni l'état SMART, ni la mise en veille n'ont été éprouvés.
- **Gestion des LED** : la LED de façade dit déjà l'état de la borne ; restent des réglages (extinction la nuit, choix des états) et l'état de l'accès Internet.
- **Consommation d'énergie** : lire le capteur de courant et de puissance (PAC171X, I2C) pour mesurer ce que consomme la borne, sous Apple comme sous Linux.

## Installation

Lire d'abord [docs/installation.md](docs/installation.md) en entier. En bref : ouvrir le SSH du firmware Apple, sauvegarder toute la flash, construire l'image, écrire la seconde banque, puis basculer les 8 derniers octets de la première. Compter un après-midi.

**Risques.** On écrit la flash d'un appareil sans console série. Jusqu'à la bascule finale, le firmware Apple reste intact, et les outils relisent chaque écriture et s'arrêtent au premier écart ; ensuite, chaque chemin sert de secours à l'autre, sauf pendant l'écriture du sélecteur lui-même : une coupure de courant au mauvais moment, ou une règle du guide ignorée, peut obliger à passer par un programmateur SPI (boîtier WSON-8). Aucune garantie.

**Règles radio.** Le pilote Wi-Fi est réglé pour l'Union européenne (table de pays « EU »), canaux 1 à 13 et 36 à 48, jamais plus fort que le firmware Apple : le pilote applique la table de pays « EU » d'Apple lue dans votre firmware, et le service Wi-Fi fixe le domaine réglementaire de Linux à `FR` (à changer ailleurs, [étape 7](docs/installation.md#7-wi-fi)). Hors de l'UE, vérifier d'abord les règles locales.

## Organisation

| Chemin | Contenu |
|---|---|
| `openwrt/a1470.patch`, `openwrt/BASE` | tout ce qui est ajouté à OpenWrt (carte, arbre matériel, image, correctifs du noyau), sur le commit d'OpenWrt indiqué dans `BASE` |
| `openwrt/feed/` | paquets du port : pilote Wi-Fi, `a1470-fwcutter`, `a1470-ubsan` (gestionnaires UBSan pour une version d'essai du pilote) |
| `outillage/selecteur/` | le sélecteur de démarrage (assembleur ARM), la construction de son image et un banc d'émulation |
| `outillage/openwrt/` | conteneur et script de construction, graines de configuration, fichiers ajoutés à l'image, paquet Wi-Fi et réglages d'exemple |
| `outillage/essais-ap/`, `outillage/flot-udp/` | outils d'essai du point d'accès et du débit, tirés de la mise au point |
| `bin/` | aides à la construction et à l'installation |
| `docs/` | décisions (`adr/`), notes de recherche et guides |

## À propos

Projet personnel d'apprentissage d'**Amdbs2**, écrit avec Claude Code (Anthropic). Licences : [LICENSE](LICENSE). Failles de sécurité : [SECURITY.md](SECURITY.md). Contributions : [CONTRIBUTING.md](CONTRIBUTING.md).

AirPort et Time Capsule sont des marques d'Apple Inc. Ce projet n'est lié ni à Apple ni à Broadcom.
