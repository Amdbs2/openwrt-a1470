# Mode opératoire : essai de Linux sans console série

> **Trace historique de la première pose (19/11/2026), avec Apple par défaut.** Plusieurs consignes ne valent plus avec Linux par défaut (fin du document). Le mode opératoire à jour est le [guide d'installation](../installation.md).

Décision et risques : [ADR 0005](../adr/0005-selecteur-flash1-pied-flash0.md). Rédigé le 19/11/2026, puis corrigé après l'essai du même jour : les écritures sont faites, le sélecteur corrigé est en place, les deux chemins ont été vus sur la borne. Les sections « Écritures » et « Premier démarrage » gardent la trace de la pose.

## Ce qui change sur la borne

- `flash1` : notre image (sélecteur, Linux, copie du firmware Apple).
- `flash0` : les 8 octets de son pied passent à zéro. L'amorceur lance alors `flash1` à chaque démarrage.
- `flash4` (amorceur) : rien.

**Depuis le 19/11/2026 au soir, Linux est le système par défaut** : dans ce qui suit, inverser « sans appui » et « bouton tenu ». Sans appui, Linux démarre ; bouton tenu une seconde pendant le clignotement vert, Apple démarre. Sous Linux : `a1470-config sauve` enregistre les réglages, `bin/borne-selecteur linux-maj` (depuis le PC) met à jour le sélecteur et Linux.

> **Règle du chemin Apple (M5, plan de mise en service, 01/12/2026)** : le firmware Apple d'origine (abandonné depuis 2019, pilote `wl` touché par CVE-2019-9501/9502, ni WPA3 ni 802.11w) ne sert que **câble WAN débranché et sans client Wi-Fi**. Avant de tenir le bouton reset : débrancher la prise WAN. Sous Apple : ne pas rebrancher le WAN, ne pas y associer d'appareil de la maison ; refuser toute mise à jour proposée (interdite tant que le sélecteur est dans `flash1`, ADR 0005). Pour revenir : cycle d'alimentation sans appui, puis rebrancher le WAN une fois Linux en service. Un démarrage Apple involontaire (bouton touché) se règle de la même façon. Mesures de référence sous Apple (`docs/inspection/apple-2026-11-30/`) : sur un montage d'essai sans accès Internet seulement.

À la pose (Apple par défaut), **à chaque mise sous tension** :

1. l'amorceur charge `flash1` (quelques secondes) ;
2. le sélecteur ouvre une fenêtre de 8 s : **la LED verte clignote vite** [VÉRIFIÉ SUR L'APPAREIL] ;
3. sans appui, il lance Apple, comme avant ;
4. si le bouton reset est tenu au moins une demi-seconde pendant la fenêtre, il lance Linux : la LED passe à l'ambre un instant, puis au vert fixe ; elle s'éteint quand Linux prend la main, et les ventilateurs partent à fond (consigne par défaut, à baisser : `echo 70 > /sys/class/hwmon/hwmon0/pwm1`).

## Préparation (PC)

- Câble Ethernet entre le PC et une prise **LAN** de la borne.
- Borne branchée sur une prise qui ne risque pas d'être coupée pendant les écritures.
- Ouvrir la connexion SSH partagée, dans un terminal : `bin/tc-ssh true` (mot de passe de la borne). Elle sert 4 h aux commandes suivantes.

## Écritures (borne sous Apple)

Dans l'ordre. Chaque commande relit la flash et s'arrête au moindre écart.

| # | Commande | Effet | Si elle échoue |
|---|---|---|---|
| 1 | `bin/borne-selecteur etat` | lecture seule | rien n'a été écrit |
| 2 | `bin/borne-selecteur repete` | écrit le pied à zéro sur `flash1`, pour voir comment la flash réagit | `flash0` intacte, Apple démarre toujours ; on s'arrête |
| 3 | `bin/borne-selecteur ecrit` | efface `flash1`, écrit l'image, la relit | idem ; on peut relancer |
| 4 | `bin/borne-selecteur bascule --pied-de-flash0` | **point de non-retour** : pied de `flash0` à zéro | lire le message : s'il dit de ne pas couper le courant, ne pas le couper |

Ne pas couper le courant pendant les étapes 2 à 4.

## Premier démarrage : Apple par le sélecteur

C'est l'essai qui compte : il vérifie le chemin de retour.

1. Débrancher la borne, attendre 10 s, rebrancher. **Ne pas toucher au bouton.**
2. Observer la LED : clignotement vert rapide pendant 8 s environ, puis le démarrage habituel d'Apple.
3. Au bout d'une à deux minutes : `bin/tc-ssh uptime` répond, puis `bin/borne-selecteur etat` (rouvrir la connexion partagée).

Si la borne ne répond plus après 5 minutes : couper, rebrancher, attendre encore. Si rien ne vient, le sélecteur ne marche pas sur le vrai matériel ; la borne attend alors la console série (`airboot primary` à l'invite) ou un programmateur.

## Deuxième démarrage : Linux

1. Débrancher, attendre 10 s, rebrancher.
2. **N'appuyer qu'une fois le clignotement vert rapide commencé** (un appui plus tôt est vu par l'amorceur, qui attend le relâchement). Tenir le bouton reset une seconde, avec une pointe.
3. **Relâcher dès que la LED cesse de clignoter** : un bouton encore tenu quand Linux démarre déclenche le mode de secours d'OpenWrt.
4. Linux démarre en 30 à 60 s. Le PC reçoit une adresse en 192.168.2.x ; `ssh root@192.168.2.1` (clé du PC, pas de mot de passe).

Si la LED ne clignote pas du tout pendant la fenêtre (LED ailleurs que prévu, ou compteur du processeur muet) : rebrancher, attendre 10 s après la mise sous tension, puis tenir le bouton 15 s.

Linux ne répond pas ? Couper le courant, rebrancher sans toucher au bouton : Apple revient. Sous Linux, `reboot` revient aussi à Apple.

## À relever sous Linux

`dmesg`, `ip link`, `cat /proc/mtd`, `cat /sys/class/hwmon/*/temp*_input` (température : limiter la session si le ventilateur ne tourne pas), puis les points de la spec *(non publié)* §12. **Ne pas lancer `sysupgrade`** : il poserait un pied valide dans `flash1`, et ACPd réécrirait `flash0`. Réécrire `flash1` par `mtd write` est permis pour une image de sélecteur passée au banc (règle dans l'ADR 0005).
