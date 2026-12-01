# Installer OpenWrt sur une A1470

*English version: [install.md](install.md).* Raisons et conception : [ADR 0005](adr/0005-selecteur-flash1-pied-flash0.md).

Ceci est la v0.1 : OpenWrt avec l'Ethernet, l'USB et le SATA. Le pilote Wi-Fi arrive avec la v0.2. Essayé sur une seule A1470, sous le firmware Apple 7.7.3. L'ouverture du SSH (étape 1) n'a pas été essayée sous d'autres versions du firmware.

## Règles qui gardent la borne récupérable

À lire avant tout le reste.

1. **Ne jamais lancer `flashctl unlock`** sous le firmware Apple : il efface les verrous de tous les secteurs, amorceur compris.
2. **On n'écrit jamais que `flash1`**, plus les 8 derniers octets de `flash0` (par `bin/borne-selecteur bascule`, une fois). Jamais `flash4` (l'amorceur), jamais `flash3` (la NVRAM : calibration des radios, adresses MAC et numéro de série de votre borne), et jamais `flash2` vous-même (Apple y garde ses réglages).
3. **Ne jamais lancer `sysupgrade`**, ni écrire les images `*factory.bin` ou `*sysupgrade.bin` que la construction d'OpenWrt produit aussi : elles portent un pied valide, et l'`ACPd` d'Apple réécrirait alors `flash0`. Seul le noyau `*initramfs*.bin` sert, à l'intérieur de l'image construite à l'étape 4. Mettre Linux à jour seulement par `bin/borne-selecteur linux-maj`.
4. **Aucune mise à jour du firmware Apple** tant que Linux occupe `flash1`.
5. **Coupures de courant.** Jusqu'à `bascule` (étape 5), une coupure est sans conséquence : `flash0` est intacte et Apple démarre. **Pendant `bascule`, puis pendant tout `reecrit` ou `linux-maj` ultérieur, il n'y a aucun secours tant que la flash s'écrit** : une coupure peut alors obliger à passer par un programmateur SPI. Utiliser un onduleur si possible, et attendre la ligne de verdict.
6. **Le chemin Apple ne sert qu'à la maintenance** : débrancher le câble WAN avant de tenir le bouton reset, et ne pas y associer les appareils de la maison. Le firmware Apple n'est plus maintenu depuis 2019 (son pilote Wi-Fi a des failles connues, CVE-2019-9501/9502).
7. **Toute nouvelle image de `flash1` passe le banc d'émulation** (`outillage/selecteur/banc.sh`) avant d'être écrite : le banc laisse une marque, et `bin/borne-selecteur` refuse d'écrire une image qui ne l'a pas. Le banc ne modélise aucun cache : il n'a pas pu voir le défaut qui a bloqué le chemin Apple avec le premier sélecteur (l'amorceur laisse le cache L2 allumé, et du code réécrit à une adresse déjà exécutée a tourné dans son ancienne version). Il signale désormais toute exécution de code réécrit, mais il reste un émulateur : **essayer les deux chemins sur la borne après chaque changement du sélecteur** (section 6).
8. **Garder sa sauvegarde** (étape 2) en lieu sûr, et **ne jamais la partager**, pas plus que l'image de `flash1` construite à l'étape 4, qui embarque une copie du firmware Apple : toutes deux contiennent du code d'Apple et de Broadcom protégé par le droit d'auteur.

Si la borne ne démarre plus aucun des deux systèmes, le retour passe par un programmateur SPI sur la puce flash (Macronix MX25L25635, boîtier WSON-8 : une pince SOIC ne convient pas) et par la sauvegarde.

## Ce qu'il faut

- Un PC sous Linux récent (glibc 2.41 ou plus, par exemple Debian 13 ou Fedora 42 : des outils construits dans le conteneur tournent sur l'hôte) avec `podman`, `git`, `python3` avec `venv`, un accès à Internet et environ 30 Go libres.
- Un câble Ethernet du PC à une prise **LAN** de la borne, pendant toute la procédure.
- La borne dans son mode routeur habituel (réseau Apple par défaut, borne en 10.0.1.1 ; sinon, mettre son adresse partout à la place, dans `.tc-host` ou `TC_HOST`), et son mot de passe d'administration (celui de l'Utilitaire AirPort).
- Ce dépôt : `git clone https://github.com/Amdbs2/openwrt-a1470`. **Lancer toutes les commandes depuis sa racine**, sauf mention contraire.

## 1. Ouvrir le SSH du firmware Apple

Le firmware Apple a un serveur SSH caché, qu'on active par le protocole ACP d'Apple. Le projet se sert du client ACP de [TimeCapsuleSMB](https://github.com/jamesyc/TimeCapsuleSMB), au commit avec lequel il a été essayé :

```sh
git clone https://github.com/jamesyc/TimeCapsuleSMB vendor/TimeCapsuleSMB
git -C vendor/TimeCapsuleSMB checkout ab53a93dac99a3c11a886abbd9799dbc9b6f4e49
TC_PASS='<mot de passe>' python3 -I scripts/acp_ssh.py enable 10.0.1.1
```

`enable` redémarre la borne : attendre environ deux minutes, puis :

```sh
echo 10.0.1.1 > .tc-host            # adresse de la borne, lue par bin/tc-ssh
bin/tc-ssh uptime                   # demande le mot de passe une fois, puis partage la connexion
```

## 2. Sauvegarder toute la flash

Cinq partitions, lues deux fois chacune et comparées sur le PC, puis vérifiées contre une empreinte calculée sur la borne (lecture seule). Le bloc s'arrête au premier écart :

```sh
mkdir -p dumps/sauvegarde
( set -e; cd dumps/sauvegarde
  for n in 0 1 2 3 4; do
    for passe in a b; do ../../bin/tc-ssh "dd if=/dev/rflash$n.raw bs=65536" > flash$n.$passe; done
    cmp flash$n.a flash$n.b
    mv flash$n.a flash$n.bin && rm flash$n.b
    ../../bin/tc-ssh "openssl dgst -sha256 /dev/rflash$n.raw"
  done
  sha256sum flash?.bin | tee SHA256SUMS )
```

Il faut cinq fichiers, de `flash0.bin` à `flash4.bin`, et chaque ligne d'`openssl` doit correspondre à `SHA256SUMS`. Sinon, s'arrêter là.

## 3. Construire OpenWrt

```sh
git clone https://git.openwrt.org/openwrt/openwrt.git ~/openwrt-a1470
cd ~/openwrt-a1470 && git checkout "$(cat <ce dépôt>/openwrt/BASE)"
git apply <ce dépôt>/openwrt/a1470.patch
cd <ce dépôt>
podman build -t localhost/routeur-owrt:trixie -f outillage/openwrt/Containerfile outillage/openwrt
export OWRT_SRC=~/openwrt-a1470
bin/owrt ./scripts/feeds update -a && bin/owrt ./scripts/feeds install -a
OWRT_SSH_KEY=~/.ssh/<votre clé>.pub bin/owrt-config outillage/openwrt/a1470-service-essai4.config
bin/owrt make -j"$(nproc)"
```

`a1470-service-essai4.config` est la graine de l'image en service (nom historique) : une image allégée d'environ 5,9 Mo, qui tient dans `flash1` à côté de la copie du firmware Apple (6 Mo disponibles). La graine de développement `a1470.config` donne une image trop grosse pour `flash1`. Une construction complète prend une à deux heures. Les feeds ne sont pas figés (`feeds update` prend ceux du jour), et la graine cite deux paquets Wi-Fi de la v0.2 que `defconfig` écarte sans le dire en v0.1. La marge dans `flash1` est faible (environ 85 Ko) : si `construit.py` répond « blob Linux trop gros », retirer des paquets de la graine. De ce qu'elle produit, seul `bin/targets/bcm53xx/generic/*a1470*initramfs*.bin` sert (règle 3) : OpenWrt tourne en RAM, et les réglages sont gardés par `a1470-config sauve` dans une petite partition de `flash1`.

## 4. Construire et essayer l'image de `flash1`

```sh
export OWRT_SRC=~/openwrt-a1470                # à nouveau, si c'est un nouveau terminal
outillage/selecteur/assemble.sh /tmp/selecteur.bin
python3 -I outillage/selecteur/construit.py --tete /tmp/selecteur.bin \
    --initramfs ~/openwrt-a1470/bin/targets/bcm53xx/generic/*a1470*initramfs*.bin \
    --flash0 dumps/sauvegarde/flash0.bin --defaut linux -o dumps/selecteur
outillage/selecteur/banc.sh dumps/selecteur
```

Le premier passage du banc crée un environnement Python (Unicorn 2.1.4, depuis PyPI). Il doit finir par `tous les essais passent` et `banc : marque écrite`. `construit.py` refuse une image trop grosse pour `flash1`. Les outils lisent la sauvegarde dans `dumps/sauvegarde` (ou dans `BORNE_DUMPS` si on la définit). `dumps/selecteur` contient une copie du firmware Apple : à garder privé, lui aussi.

## 5. Écrire la borne (sous le firmware Apple)

```sh
bin/borne-selecteur etat                      # lecture seule
bin/borne-selecteur repete                    # répète l'écriture du pied sur flash1
bin/borne-selecteur ecrit                     # efface et écrit flash1, la relit
bin/borne-selecteur bascule --pied-de-flash0  # POINT DE NON-RETOUR : 8 derniers octets de flash0 à zéro
```

Chaque commande finit par une ligne de réussite : `Répétition réussie`, `sélecteur écrit et relu, empreinte conforme`, `Bascule faite`. Les étapes franchies sont notées dans `dumps/selecteur/etat-borne/` : ne pas l'effacer, et ne pas relancer `repete` après sa réussite (il refuserait, `flash1` n'étant plus d'origine). Avant d'aller plus loin, `etat` doit afficher `flash4 … intact`, `flash3 … intacte`, et `firmware Apple d'origine, pied valide` pour `flash0` comme pour `flash1`. `repete` exige deux banques identiques, ce qui est le cas d'une borne dont les deux banques portent le même firmware Apple ; si elles diffèrent, s'arrêter et le signaler. Chaque commande relit la flash et s'arrête au premier écart ; jusqu'à `bascule`, un arrêt laisse `flash0` intacte et Apple démarre comme avant. Pendant `bascule`, ne pas couper le courant (règle 5) ; elle finit en disant quel système démarre par défaut.

## 6. Premiers démarrages

Le sélecteur ouvre une fenêtre de 8 secondes à chaque démarrage : **la LED clignote vite en vert**. N'appuyer sur le bouton reset qu'une fois le clignotement commencé (un appui plus tôt est vu par l'amorceur, qui attend le relâchement), et le tenir jusqu'à l'arrêt du clignotement.

- **Apple d'abord**, pour vérifier le chemin de retour : débrancher, attendre 10 s, rebrancher, tenir le bouton pendant le clignotement comme ci-dessus. Le firmware Apple démarre comme avant.
- **Puis Linux** : débrancher, rebrancher, ne rien toucher. Au bout de 30 à 60 s, renouveler l'adresse du PC (elle passe de 10.0.1.x à 192.168.2.x), puis `ssh root@192.168.2.1` avec votre clé.

`acp_ssh.py enable` et `disable` redémarrent toujours la borne : après la bascule, tenir le bouton pendant le clignotement de ce redémarrage pour rester sous Apple.

Une fois les deux chemins vus, **refermer le serveur SSH d'Apple** : démarrer Apple (WAN débranché), puis `TC_PASS='<mot de passe>' python3 -I scripts/acp_ssh.py disable 10.0.1.1`. Il ouvre une session root avec le mot de passe d'administration et des algorithmes anciens ; ne le rouvrir qu'au besoin (réécrire `flash1` depuis Apple).

Désormais Linux démarre par défaut, et le bouton reset pendant le clignotement vert choisit Apple. Enregistrer les réglages par `a1470-config sauve`. Un cycle d'alimentation sans toucher au bouton ramène toujours Linux.

### Si un des deux chemins ne démarre pas

Chaque chemin est le filet de l'autre ; c'est ce qui a sauvé la borne quand le premier sélecteur a bloqué le chemin Apple (clignotement vert, puis LED orange et plus rien).

- **Apple ne démarre pas** : cycle d'alimentation sans toucher au bouton ; Linux démarre. Ne rien écrire d'autre. Le signaler, puis réécrire `flash1` depuis Linux avec une image corrigée (`bin/borne-selecteur linux-maj`, banc passé).
- **Linux ne démarre pas** : cycle d'alimentation en tenant le bouton pendant le clignotement vert ; Apple démarre. Rouvrir son SSH (`acp_ssh.py enable`, en tenant le bouton pendant le redémarrage qu'il provoque), puis réécrire `flash1` depuis Apple (`bin/borne-selecteur reecrit`).
- **Aucun ne démarre** : programmateur SPI sur la puce flash et sauvegarde.

`linux-maj` et `reecrit` réécrivent le sélecteur lui-même : **pendant l'écriture, il n'y a aucun secours** (règle 5). Ne les lancer qu'avec une image passée au banc, sur une alimentation stable, et attendre la ligne de verdict.

## Mettre Linux à jour

Reconstruire OpenWrt (étape 3), reconstruire l'image de `flash1` avec **le même** `flash0.bin` (étape 4), passer le banc, puis, OpenWrt en marche :

```sh
bin/borne-selecteur linux-maj
```

Il joint OpenWrt en `root@192.168.2.1` (`OWRT_HOST` pour une autre adresse) avec votre clé SSH : la charger dans l'agent (`ssh-add ~/.ssh/<votre clé>`) ou la déclarer dans `~/.ssh/config`. Il n'écrit que la partition `selecteur` (sélecteur et Linux), garde vos réglages et la copie Apple, et relit tout. Pendant l'écriture, il n'y a aucun secours (règle 5).

Le message `Unlocking …` affiché par `mtd` sous Linux est sans effet : cette puce n'a pas de verrous, le noyau refuse la demande.

## Revenir à l'état d'origine

**Non essayé.** Démarrer Apple (bouton tenu pendant le clignotement), rouvrir son SSH (étape 1 ; tenir à nouveau le bouton pendant le redémarrage), puis réécrire `flash1` avec sa sauvegarde (dont le pied est valide), puis la vérifier :

```sh
bin/tc-ssh "/sbin/flashctl /dev/rflash1.raw erase </dev/null && /bin/dd of=/dev/rflash1.raw ibs=4096 obs=65536" < dumps/sauvegarde/flash1.bin
bin/tc-ssh "/bin/dd if=/dev/rflash1.raw bs=65536 2>/dev/null | openssl dgst -sha256"
grep flash1.bin dumps/sauvegarde/SHA256SUMS      # les deux empreintes doivent être égales avant tout redémarrage
```

Au démarrage suivant, l'amorceur lance `flash1` (Apple), et ACPd devrait restaurer `flash0` à partir d'elle. Pendant l'écriture, il n'y a aucun secours (règle 5). D'ici là, la borne continue de démarrer Apple par le sélecteur avec le bouton reset.

## Wi-Fi (v0.2)

Le pilote Wi-Fi, `a1470-fwcutter` et les outils d'essai arrivent avec la v0.2, avec leurs étapes de construction (le feed des paquets, une construction complète pour relever l'empreinte du noyau, puis l'image allégée et un paquet Wi-Fi chargé depuis une clé USB par le service `a1470-wifi`). `a1470-fwcutter` extrait le microcode et les tables de la banque Apple de votre propre borne au premier démarrage.
