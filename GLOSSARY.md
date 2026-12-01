# routeur — Linux sur Time Capsule A1470

Vocabulaire du projet de portage d'OpenWrt sur l'AirPort Time Capsule 5e génération.

## Matériel

**Borne** :
L'AirPort Time Capsule A1470 de ce projet, l'exemplaire physique.
_Éviter_ : routeur, Time Capsule (ambigu entre générations), box

**Radio** :
L'une des deux puces Wi-Fi BCM4360 internes de la borne (`bwl0` 5 GHz, `bwl1` 2,4 GHz).
_Éviter_ : carte Wi-Fi, antenne

**Banque** :
L'une des deux zones de 14 MiB de la flash qui contiennent chacune une image système amorçable : `flash0` (primaire) et `flash1` (secondaire).
_Éviter_ : partition (réservé aux 5 zones `flash0`…`flash4`), slot

**Banque primaire** :
`flash0`, qui contient le firmware Apple de secours et n'est jamais écrite par le projet.

**Banque secondaire** :
`flash1`, la seule banque que le projet a le droit d'écrire.

**Amorceur** :
Le programme Apple en `flash4` qui choisit une banque, la valide et lui passe la main.
_Éviter_ : bootloader, CFE, U-Boot (sauf pour désigner ces logiciels précis)

## Démarche

**Étape** :
Une portion du chemin vers l'objectif final, qui fait l'objet de sa propre carte et de sa propre spec, puis est exécutée hors carte. L'étape 1 est le démarrage d'OpenWrt en Ethernet seul ; l'étape 2 est le Wi-Fi.
_Éviter_ : palier (pour ce sens-là)

**Palier** :
Un échelon de risque de la feuille de route de `docs/recherche/portage-a1470.md` (0 reconnaissance … 5 remplacement de l'amorceur). Une étape couvre un ou plusieurs paliers.

**Démarrage en chaîne** :
Faire lancer un noyau Linux par l'amorceur Apple (ou par un étage intermédiaire), sans remplacer l'amorceur.
_Éviter_ : chainload, kexec

**Salle blanche** :
Méthode où l'analyse du binaire `wl` produit uniquement des specs en prose, et où le pilote libre est écrit à partir de ces specs sans jamais lire le code décompilé.
_Éviter_ : clean room (en français dans les docs)

**Lecteur** :
Rôle de la salle blanche qui lit le binaire `wl` et n'en tire que des brouillons de specs en prose.

**Relecteur** :
Rôle de la salle blanche qui accepte ou refuse les brouillons du lecteur sans jamais voir le binaire.

**Écrivain** :
Rôle de la salle blanche qui écrit le pilote à partir des seules specs acceptées et des sources libres.
_Éviter_ : développeur, implémenteur

**Phase** :
Une division du déroulé d'une spec (P0…P6 pour l'étape 1, E0, E1 puis les jalons pour l'étape 2), chacune avec sa vérification.

**Jalon** :
Une phase du pilote Wi-Fi (J0…J9) dont la vérification se fait sur la borne avant d'ouvrir la suivante.

**Lot** :
Le morceau du `wl` qu'un lecteur spécifie en une session, au plus ~20 Kio de code, pour le jalon suivant.
