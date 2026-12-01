---
statut: acceptée
date: 2026-11-18
---

# N'écrire que la banque secondaire, après des dumps intégraux vérifiés, et jamais `flashctl unlock`

## Contexte

La flash SPI NOR de 32 Mo est découpée en cinq partitions [VÉRIFIÉ SUR L'APPAREIL] :

- `flash4` : l'amorceur ;
- `flash3` : la configuration/NVRAM présumée ;
- `flash0` : la banque primaire (14 MiB) ;
- `flash1` : la banque secondaire (14 MiB) ;
- `flash2` : `/mnt/Flash`.

L'amorceur Apple vérifie seulement le pied Adler-32 de chaque banque [VÉRIFIÉ]. Comme ce pied est écrit en dernier, une écriture interrompue laisse une banque que l'amorceur ignore [VÉRIFIÉ]. Sur la borne, l'aide de `flashctl` indique que `unlock` « Clears all sector lock bits », ceux de l'amorceur compris [VÉRIFIÉ SUR L'APPAREIL]. Ce que fait réellement `flashctl` sur la flash de l'A1470 n'est pas vérifié [INCONNU]. En dernier recours, on peut reprogrammer la puce de l'extérieur avec un CH341A et `flashrom`. Cela suppose d'avoir un dump pris avant toute modification [DÉDUIT]. Sources : [recherche, section Amorceur et feuille de route](../recherche/portage-a1470.md), `CLAUDE.md` *(non publié)*, cadrage *(non publié)*.

## Décision

- Avant toute écriture : **dumps intégraux des cinq partitions**, idéalement complétés par une image complète de 32 Mo de la puce. On les vérifie hors ligne (pieds Adler-32, en-tête basebinary). Tant que ce n'est pas fait, la borne reste en lecture seule.
- Le projet **n'écrit que `flash1`**, la banque secondaire. Il passe par le shell, avec `flashctl … erase` puis `dd`.
- `flash0` garde le firmware Apple comme secours et n'est **jamais écrite**.
- On ne lance **jamais `flashctl unlock`**.

## Alternatives écartées

- **Écrire la banque primaire.** On perdrait le firmware Apple de secours, et une erreur risquerait de bloquer la borne.
- **Sauvegarder seulement les deux banques.** Le dump de l'amorceur (`flash4`) est le plus précieux pour une récupération externe.
- **Remplacer l'amorceur par U-Boot (palier 5).** Cela fait perdre le chemin de récupération ACP, et personne ne l'a encore fait publiquement. On n'y viendra qu'une fois la récupération par CH341A maîtrisée. Conditions et avertissement détaillés dans la voie d'escalade du ticket Voie de démarrage de Linux *(non publié)* (18/11/2026) ; y monter exige un nouvel ADR qui remplace celui-ci.

## Conséquences

- Le palier 1 (dumps) passe avant tout le reste. Les dumps restent dans `dumps/`, hors de git.
- Linux doit démarrer en chaîne depuis l'amorceur Apple, à partir de `flash1`. L'image doit tenir dans 14 MiB [DÉDUIT]. Ce sont des points de l'étape 1 *(non publié)*, qui restent à préciser :
  - la disposition de `flash1` ;
  - le format accepté par l'amorceur [INCONNU] ;
  - la façon dont il choisit la banque à démarrer [INCONNU].
- Pour itérer sans réécrire la flash à chaque essai, on prévoit de passer par la console série (TFTP, initramfs).
