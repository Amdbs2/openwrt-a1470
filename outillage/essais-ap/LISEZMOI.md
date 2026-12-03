# Essais du point d'accès sur la borne

> **Publié pour référence.** Ces outils ont servi à la mise au point du pilote et dépendent d'outils non publiés (`bin/borne-module`, `bin/borne-outils`, `bin/temoin-wifi`, `bin/telephone`) et du poste de l'auteur (`TEMOIN_IF` : carte Wi-Fi du PC, défaut `wlp2s0`). Pour installer le Wi-Fi, suivre `docs/installation.md`, étape 7.

Outils de la session principale pour essayer le pilote Wi-Fi en point d'accès, avec la carte Wi-Fi du PC comme client (`bin/temoin-wifi associe`). Tout ce qui va sur la borne est en RAM.

1. `outillage/essais-ap/pose.sh` : pose les outils, les scripts et les configurations hostapd (`/tmp/ap-5g.conf` canal 36, `/tmp/ap-2g4.conf` canal 1 ; phrase dans `dumps/phrase-essai.txt`).
2. Charger le pilote : `bin/borne-module charge ac_tx_gain_idx=32` (5 GHz) ou `=40` (2,4 GHz), plus les paramètres de l'essai.
3. Sur la borne : `cp /tmp/ap-5g.conf /tmp/ap.conf; sh /tmp/ap.sh marche bcma1:1` (5 GHz) ou `bcma2:1` avec `ap-2g4.conf` (2,4 GHz) ; `sh /tmp/ap.sh arret` pour finir. `ap.sh` crée l'interface `wtest`, lance hostapd, pose 192.168.50.1, une règle nft d'entrée, dnsmasq et `iperf3 -s`.
4. Sur le PC : `outillage/essais-ap/essai.sh "étiquette" 45` (rescan, association, `ping`, `iperf3` dans les deux sens ; Internet coupé 45 s ; `TEMOIN_IPERF_S`, `TEMOIN_REPOS_S`). `palier.sh <indice> <bcmaN:1> <conf dans /tmp de la borne>` relève le niveau reçu par le PC.
5. Charge processeur : lancer `sh /tmp/cpu.sh &` sur la borne avant l'essai, puis `awk -f /tmp/cpu.awk /tmp/cpu.txt`.

Le PC ne voit le réseau d'essai qu'après `nmcli dev wifi list --rescan yes` (fait par `essai.sh`). `ctrl_interface` de hostapd : `/tmp/hostapd-ctl` (pas `/tmp/hostapd`, qui est le binaire).
