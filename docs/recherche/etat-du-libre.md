# État du libre de la borne sous OpenWrt

État au 19/11/2026, revu le 01/12/2026 (points 4 et 6) : configuration avec le sélecteur de l'ADR 0005, Linux par défaut et le pilote Wi-Fi de la salle blanche, borne en service comme routeur depuis le 01/12. À mettre à jour quand une couche change (autre microcode, publication, remplacement de l'amorceur).

## Par couche

| Couche | Ce qui tourne | Libre ? |
|---|---|---|
| Amorceur (`flash4`) | Apple CFE (CFE Broadcom adapté par Apple) | **Non.** Il s'exécute à chaque démarrage puis passe la main. Rien de lui ne reste actif sous Linux [DÉDUIT]. On ne peut ni l'auditer ni le remplacer sans écrire `flash4`, ce qui est interdit. |
| Sélecteur (`flash1`) | `outillage/selecteur/selecteur.S` | **Oui**, GPL-2.0-or-later |
| Copie du firmware Apple (`flash1`) | NetBSD 6, ACPd, `wl` | **Non**, mais ne s'exécute que sur le chemin Apple (bouton reset tenu pendant le clignotement vert) |
| Noyau et espace utilisateur | OpenWrt, Linux 6.18, branche `a1470` | **Oui** |
| Pilotes du SoC BCM53018 | `bgmac`, `b53`, `ahci` (ASM1061), `emc1403`, GPIO | **Oui**, déjà dans Linux. Aucun firmware chargé depuis Linux [DÉDUIT] |
| Outils et description du matériel à nous | DTS, `a1470-config`, `a1470-ventilateur`, `a1470-fwcutter` | **Oui**, sans aucun octet Apple ou Broadcom |
| Pilote Wi-Fi | `brcmsmac` étendu, écrit en salle blanche | **Oui** (fichiers du projet en GPL-2.0-or-later depuis le 01/12/2026, base `brcmsmac` en ISC). La salle blanche le rend redistribuable. |
| Microcode d11 840.1 | Tourne en permanence dans le cœur MAC de chaque BCM4360 | **Non**, et non redistribuable. C'est le principal point fermé. |
| Tables PHY, initvals | Données Broadcom extraites par `a1470-fwcutter` | **Non** (des données, mais propriétaires) |
| Calibration radio (`flash3`) | 171 variables par radio, mesurées en usine | Des données propres à la borne. Leur format est documenté par nos specs. |
| Firmwares des périphériques | Disque dur, peut-être l'ASM1061, OTP des BCM4360 (non lu, Q-E3) | **Non**, et hors de portée, comme sur un PC [DÉDUIT] |

## Selon l'angle

1. **Code qui s'exécute sur le CPU sous Linux** : environ 100 % libre. Il n'y a pas de pilote `broadcom-wl`, et `BRCMSMAC_USE_FW_FROM_WL` est coupé [VÉRIFIÉ : spec de l'étape 2, graine `a1470.config`]. C'est mieux que la plupart des routeurs Broadcom sous OpenWrt.
2. **Code qui s'exécute sur la machine entière** : en partie fermé. Le microcode touche à tout le trafic Wi-Fi, et bientôt au chiffrement (J6b). Sa portée reste bornée : le BCM4360 est un composant SoftMAC sans processeur ARM, et il n'a pas de firmware FullMAC. C'est la même situation que `b43` avec `b43-fwcutter`. Les marges de manœuvre sont dans prospective : microcode d11 *(non publié)*.
3. **Chaîne de démarrage** : fermée mais pas verrouillée. L'amorceur ne vérifie qu'une somme Adler-32, sans signature [VÉRIFIÉ : `portage-a1470.md`]. On a donc la liberté de lancer son propre code sans avoir les sources de l'amorceur. Un U-Boot libre à sa place est possible en théorie, mais exclu tant que `flash4` est interdite d'écriture.
4. **Redistribution** : une image construite depuis notre arbre ne contient aucun octet Apple ou Broadcom. Chaque borne extrait sa propre copie du microcode depuis son propre `flash0`. La limite : le Wi-Fi dépend d'un firmware Apple 840.1 présent dans `flash0`. Réserve relevée le 01/12/2026 : le code du pilote garde quelques constantes fonctionnelles relevées dans `wl` (coefficients de filtres de réception, seuils, écritures de registres), hors des tables extraites par `a1470-fwcutter` ; point 1 de `docs/publication/plan.md` *(non publié)* [VÉRIFIÉ : `ac_dsnx.c:13-14`].
5. **Documentation du matériel** : il n'existe ni datasheet publique du BCM4360 ni schéma d'Apple. Les specs en prose de `docs/spec/wl/`, sans valeurs propriétaires, sont un apport de connaissance libre une fois publiées.
6. **Publication** : rien n'est publié au 01/12/2026. Le dépôt n'a pas de remote ni de `LICENSE` à la racine, et la branche OpenWrt `a1470` est locale. Plan accepté le 01/12 : dépôt GitHub neuf, rempli par un export sur liste blanche, sans l'historique privé ni les specs de la salle blanche au début (`docs/publication/plan.md` *(non publié)*). `dumps/` et `vendor/` n'ont jamais été commités [VÉRIFIÉ le 01/12/2026].

## En résumé

- **Logiciel du CPU** : libre.
- **Wi-Fi** : pilote libre, microcode fermé. C'est le meilleur niveau actuel pour ce matériel.
- **Démarrage** : amorceur fermé mais non verrouillé.
- **Critères *Respects Your Freedom* de la FSF** : non atteints, à cause du microcode et de l'amorceur.

Le pas le plus rentable pour aller plus loin est de **publier notre code avec une licence**. Un microcode libre serait le seul moyen d'atteindre 100 %, mais c'est un chantier à part entière (voir la prospective).
