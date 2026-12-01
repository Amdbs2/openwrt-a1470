---
statut: acceptée
date: 2026-11-19
amende: 0003
---

# Essai sans console : sélecteur dans `flash1` et pied de `flash0` invalidé

## Contexte

Les plots de la console série n'ont pas été trouvés sur la carte (19/11/2026). L'humain demande un essai de Linux par Ethernet seul et en accepte les risques. Sans console, l'amorceur ne lance `flash1` que dans deux cas VÉRIFIÉ SUR L'APPAREIL, [amorceur *(non publié)* §3.8] :

- la variable `boot_config` de sa NVRAM est changée, ce qui écrit `flash4` : une erreur de secteur efface l'amorceur, et seule une reprogrammation externe (CH341A et sonde WSON, non éprouvés) répare la borne ;
- le pied Adler-32 de `flash0` est invalide : `airboot auto` lance alors `flash1`, que son pied soit valide ou non.

L'[ADR 0003](0003-ecriture-banque-secondaire-seule.md) interdit d'écrire `flash0`. Le ticket Essai de démarrage sans console par un sélecteur *(non publié)* compare les voies.

## Décision

Décision de l'humain du 19/11/2026.

- **`flash4` n'est jamais écrite**, et `flashctl unlock` reste interdit. L'amorceur reste donc intact quoi qu'il arrive : une borne bloquée se répare à la console, sans programmateur.
- **`flash1` reçoit une image à trois parts** : un *sélecteur* écrit par nous (`outillage/selecteur/selecteur.S`), le noyau Linux avec son initramfs, et une **copie du firmware Apple** prise dans `flash0`.
- **Une seule écriture dans `flash0`** : les 8 octets de son pied passent à zéro, par un `dd` d'un bloc de 64 Kio sur son dernier secteur, sans effacement. Le reste de `flash0` n'est pas touché. Cette exception à l'ADR 0003 est la seule.
- **Le sélecteur lance Apple par défaut.** Il restaure tous les registres et saute dans la copie du firmware Apple, là où l'amorceur l'a chargée avec le reste de `flash1` : le programme de tête d'Apple est indépendant de sa position. (Première version, abandonnée le jour même : recopie au début de l'image, voir « Essai du 19/11/2026 ».) Il ne lance Linux que si le bouton reset est tenu pendant la fenêtre qu'il ouvre au démarrage (LED verte clignotante, 8 s).
- **Linux tourne en RAM** (initramfs) : il n'écrit rien en flash.
- **Ordre des écritures** : répétition de l'écriture du pied sur `flash1` (encore identique à `flash0`), puis écriture et relecture de `flash1`, puis seulement le pied de `flash0`. Chaque étape compare les empreintes des partitions (`bin/borne-selecteur`).
- **Avant toute écriture**, le sélecteur passe le banc d'émulation (`outillage/selecteur/emule.py`).

## Invariant

L'invariant de l'étape 1 est devenu, à la pose : *un cycle d'alimentation sans appui sur le bouton ramène le firmware Apple, par le sélecteur.* Depuis le passage à Linux par défaut (plus bas) : *bouton tenu pendant le clignotement → Apple.* Il ne repose plus sur l'amorceur seul, mais sur un programme à nous.

## Risques acceptés

- **Sélecteur défaillant sur le vrai matériel** (réalisé puis corrigé le 19/11/2026, voir plus bas) : la borne ne démarre plus rien. L'amorceur est intact, donc la console série (`airboot primary`) ou un programmateur la réparent, mais aucun des deux n'est disponible aujourd'hui. C'est le risque principal. Parade : le banc d'émulation suit le chemin Apple jusqu'au saut dans le noyau NetBSD, avec le vrai programme de tête d'Apple, et compare l'état à celui d'un lancement direct de `flash0`. Ce que l'émulateur ne reproduit pas : les caches, le contrôleur mémoire, le compteur de cycles, les GPIO réels.
- **Écriture de `flash0` mal comprise** : le comportement de `dd` sur `/dev/rflash0.raw` est répété d'abord sur `flash1`. Même si `flash0` était abîmée, le firmware Apple démarrerait depuis sa copie dans `flash1`.
- **Recopie par ACPd** : au démarrage, ACPd réécrit `flash0` depuis `flash1` si le pied de `flash0` est invalide et celui de `flash1` valide (recherche *(non publié)*). L'image de `flash1` n'a donc **pas de pied** (0xFF) : deux pieds invalides, ACPd n'écrit rien. Ne jamais poser de pied valide dans `flash1` tant que le sélecteur sert.
- **Mise à jour du firmware Apple** : toujours interdite tant que le sélecteur est en place (elle réécrirait une banque).

## Essai du 19/11/2026

- Écritures faites sans écart : répétition sur `flash1`, écriture de `flash1`, pied de `flash0`. [VÉRIFIÉ SUR L'APPAREIL]
- **Première version du sélecteur : chemin Apple bloqué.** Elle recopiait le firmware Apple au début de l'image en RAM puis y sautait. Sur la borne : clignotement vert, puis LED orange et plus rien (ni Ethernet ni Wi-Fi). Cause la plus probable : le CFE laisse le cache L2 allumé (le noyau Linux commence d'ailleurs par le couper), et le code réécrit à une adresse déjà exécutée a été servi dans son ancienne version. [DÉDUIT : pas de console pour le prouver ; le correctif qui évite ce cas a suffi] L'émulateur n'a pas de cache : le banc ne pouvait pas le voir. Le risque principal de cet ADR s'est donc réalisé.
- **Le chemin Linux a marché du premier coup** et a servi de sortie : OpenWrt 6.18 en RAM, joignable en 192.168.2.1 (relevés dans `docs/inspection/linux-2026-11-19/`). Depuis Linux, `flash1` a été réécrite avec le sélecteur corrigé (`mtd write` des trois partitions, relecture conforme).
- **Version corrigée** : saut direct dans la copie Apple, plus aucune recopie. Le banc relève désormais toute exécution d'une ligne de cache réécrite après exécution ; il attrape l'ancienne version et laisse passer la nouvelle. Sur la borne : Apple démarre sans appui, Linux avec appui. Sous Apple, les deux pieds étant invalides, ACPd n'a rien réécrit. [VÉRIFIÉ SUR L'APPAREIL]
- LED (GPIO 10 et 11, actives à l'état bas), bouton (GPIO 22) et compteur de cycles : conformes aux hypothèses. [VÉRIFIÉ SUR L'APPAREIL, par observation de l'humain]

## Linux par défaut et réglages conservés (19/11/2026, soir)

Décision de l'humain, les deux chemins ayant été vus sur la borne :

- **Le sélecteur lance Linux sans appui**, et Apple si le bouton reset est tenu pendant la fenêtre (mot 0x3C de son en-tête, option `--defaut` de `construit.py`). L'invariant devient : *bouton reset tenu pendant le clignotement vert → Apple.*
- **Disposition de `flash1`**, décrite à Linux par l'arbre matériel que `construit.py` retouche : `selecteur` (0 à 0x5C0000 : sélecteur et Linux), `config` (384 Kio), `apple-copie`, `bank-footer`.
- **Réglages** : Linux tourne en RAM ; `a1470-config sauve` enregistre dans `config` les fichiers que `sysupgrade` garderait, relus au démarrage. Rien n'est enregistré sans cette commande.
- **Ventilateur** : service `a1470-ventilateur` (paliers selon l'EMC1413, à fond si la sonde manque).
- Vu sur la borne : démarrage de Linux sans appui, `reboot` à chaud, réglages restaurés, ventilateur à la consigne basse vers 40 °C. [VÉRIFIÉ SUR L'APPAREIL] Le retour à Apple au bouton avec cette image n'est passé qu'au banc.

## Règle d'écriture de `flash1` tant que le sélecteur sert

- Autorisé, sous Apple (`flashctl … erase` puis `dd`) ou sous Linux (`mtd write` des partitions `kernel`, `rootfs`, `bank-footer`) : une image de sélecteur produite par `construit.py`, passée au banc `emule.py`, relue et comparée avant tout redémarrage.
- Interdit : `sysupgrade` et toute image avec un pied valide (ACPd réécrirait `flash0`), sauf pour le retour volontaire à l'état d'origine.
- L'annonce « Unlocking … » de `mtd` est sans effet sur cette puce : le pilote `spi-nor` ne lui déclare aucun verrou (MX25L25635E, pas de `SPI_NOR_HAS_LOCK`), la demande est refusée par le noyau. [VÉRIFIÉ : `drivers/mtd/spi-nor/macronix.c`, `mtdcore.c`, Linux 6.18.60]

## Retour à l'état d'origine

Par le mécanisme d'Apple : sous Apple, réécrire `flash1` avec le firmware d'origine et son pied valide (`flashctl … erase` puis `dd` de `dumps/2026-11-18/flash1.bin`). Au démarrage suivant, l'amorceur lance `flash1` (Apple) et ACPd restaure `flash0` depuis `flash1`. [DÉDUIT de l'analyse d'ACPd ; non essayé] Ce n'est pas nécessaire au fonctionnement, puisque la borne démarre Apple par le sélecteur.

## Alternatives écartées

- **`boot_config` écrit depuis NetBSD** : touche `flash4` ; déjà écartée aux tickets 10 et 15.
- **Linux direct dans `flash1`, sans repli** : au premier échec de Linux, plus de retour à Apple.
- **Lire `flash0` par la fenêtre flash depuis le sélecteur** au lieu d'embarquer une copie : l'état du contrôleur SPI après la lecture de `flash1` par l'amorceur est [INCONNU].
- **Attendre la console** : reste la voie de référence pour la mise au point ; la recherche des plots continue.
