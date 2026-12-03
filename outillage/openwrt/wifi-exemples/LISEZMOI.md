# Réglages du Wi-Fi (exemples)

Fichiers à copier dans `/etc/a1470-wifi/` sur la borne, puis à garder par `a1470-config sauve`. Ce sont les réglages en service sur la borne du projet depuis le 01/12/2026, sans le nom du réseau ni la phrase de passe.

| Fichier | Rôle |
|---|---|
| `parametres` | paramètres du module `brcmsmac`, **sur une seule ligne, sans commentaire** (le service les passe tels quels à `insmod`) |
| `ap-5g.conf`, `ap-2g4.conf` | configuration de `hostapd` (**changer `ssid` et la phrase d'exemple**, valide et publique) : WPA2 et WPA3 mêlés, 802.11w, 5 GHz en VHT80 sur le canal 44, 2,4 GHz sur le canal 1 ; points d'accès dans le pont `br-lan` (même accès que le LAN) |

Ce que règlent les paramètres, en bref :
- **puissance** : `ac_tx_gain_idx=40` (indice de départ ; plancher 20 en 2,4 GHz et 32 en 5 GHz imposé par le pilote), boucle fermée de puissance (`ac_txpwr_loop*`, `ac_tssi_idle`), table de pays lue dans le firmware Apple (`ac_clm=1`, qui ne peut que baisser la puissance). Règle du projet : jamais plus fort que le firmware Apple au même endroit ;
- **largeur** : `ac_max_bw=80` (sans lui, la 5 GHz reste en 20 MHz et `hostapd` refuse la configuration VHT80) ;
- **calibration IQ** : `ac_iqcal=7 ac_iqcal_rx_idx=10,0 ac_iqcal_tx_idx=20,20` (c'est elle qui donne les débits montants au niveau d'Apple) ;
- **débit et charge du processeur** : agrégation (`ac_amsdu_tx`, `ac_amsdu_rx=4`, `ac_ampdu_burst`), réception rapide (`ac_rx_fast`, `ac_rx_napi=2`, `ac_rx_csum`, `ac_rx_ring`), émission (`ac_tx_batch`, `ac_tx_fast`, `ac_tx_push=3`, `ac_tx_depth=254`, `ac_tx_fraglist`), `ac_ldpc` ;
- **journal** : `ac_stats_s=60` (une ligne de compteurs par minute et par radio).

Avec ces exemples (points d'accès dans `br-lan`), créer aussi deux fichiers **vides** `/etc/a1470-wifi/reseau-5g` et `/etc/a1470-wifi/reseau-2g4` : sans eux, le service donne à chaque point d'accès son propre réseau (`192.168.50.0/24` et `192.168.51.0/24`, avec un serveur DHCP).

Le service fixe le domaine réglementaire de Linux à `FR` (`iw reg set FR` dans `/usr/sbin/a1470-wifi`) : ailleurs, changer cette ligne et `country_code` dans les deux fichiers `hostapd`.

Pour activer le service : épingler l'empreinte du paquet (le fichier `.sha256` écrit à côté du paquet par `paquet-wifi.sh` sur le PC qui l'a construit ; ne pas la relire sur la clé elle-même, l'épinglage n'aurait plus d'objet), créer `/etc/a1470-wifi/actif`, puis `a1470-config sauve`. Pas à pas : `docs/installation.md`, étape 7.
