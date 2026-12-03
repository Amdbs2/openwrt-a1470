# Provenance du pilote Wi-Fi et méthode de salle blanche / Driver provenance and clean-room method

Cette page décrit la méthode sans publier les specs de la salle blanche, qui restent privées pour l'instant. Sources : [ADR 0002](../adr/0002-salle-blanche-wl-apple.md), [ADR 0004](../adr/0004-sources-autorisees-salle-blanche.md), spec de l'étape 2 *(non publié)* §3.

## Français

*Le pilote Wi-Fi n'est pas dans la v0.1 ; il est publié à partir de la v0.2.*

### Point de départ

Il n'existe ni datasheet publique du BCM4360 ni pilote libre capable de piloter sa couche physique « AC-PHY ». Le seul pilote fonctionnel pour cette borne est le `wl` de Broadcom inclus dans le firmware d'Apple (version 6.30.229.2908, noyau NetBSD). L'auteur en possède une copie licite, sur sa propre borne. L'article 6 de la directive 2009/24/CE autorise la décompilation de cette copie pour obtenir l'interopérabilité.

### Méthode

Trois rôles séparés, tenus par des agents d'IA (Claude Code), sous la conduite de l'auteur :

| Rôle | Lit | Produit |
|---|---|---|
| Lecteur | le binaire `wl` de la borne (Ghidra, outils de rétro-ingénierie), les sources libres | des brouillons de specs **en prose** : registres, séquences, formats de tables, décrits en mots |
| Relecteur | les brouillons et les sources libres, **jamais le binaire** | accepte la spec ou la refuse si elle contient du code, du pseudo-code ou une recopie |
| Écrivain | les specs acceptées et les sources libres (Linux, specs b43), **jamais le binaire, les brouillons, ni les notes de recherche** | le pilote : `brcmsmac` (ISC, Linux) étendu à l'AC-PHY |

- Les barrières entre rôles sont outillées : définitions des agents, crochet qui bloque les lectures interdites, test des barrières. Elles visent la contamination **accidentelle** et laissent une trace de bonne foi. Ce n'est pas une isolation contre quelqu'un qui chercherait à la contourner.
- Aucun code, pseudo-code ni binaire d'Apple ou de Broadcom n'entre dans le dépôt.
- Les **données** de la puce (microcode d11, tables d'initialisation de la PHY et de la radio, table de pays) ne sont pas dans le pilote : l'outil `a1470-fwcutter` les extrait au premier démarrage du firmware Apple présent dans la flash de **la borne de l'utilisateur**, comme `b43-fwcutter` le fait pour `b43`.
- Les SDK Broadcom divulgués et les sorties de décompilation publiées par des tiers sont exclus pour tous les rôles. Les lecteurs (jamais l'écrivain) ont eu le droit de consulter, au besoin, des fichiers marqués « Broadcom Proprietary » publiés officiellement par des constructeurs dans leurs archives GPL ; une spec qui s'en servirait le dirait par une étiquette. Aucune spec acceptée n'en porte (vérifié le 01/12/2026). Le code des portages tiers (b43-next, b43-ac-wip, bcm4360-acphy, PR OpenWrt 25788 et 26717) n'a été lu que par les lecteurs, pour comparer, jamais par l'écrivain.

### Limites connues

- Le code garde quelques **constantes fonctionnelles** décrites par les specs : adresses de registres, coefficients de filtres de réception, seuils, valeurs écrites à l'initialisation. Ce sont des faits nécessaires au fonctionnement de la puce, pas de l'expression. Leur extraction par `a1470-fwcutter`, comme pour les tables, est à l'étude.
- Les specs ne sont pas publiées pour l'instant : la séparation des rôles n'est donc pas vérifiable de l'extérieur. Leur publication sera réexaminée, notamment en vue d'un envoi à `linux-wireless`.
- **L'écrivain est un modèle de langage**, entraîné sur une grande quantité de code public. Ces données peuvent contenir du code Broadcom ayant fuité, ou des travaux qui en dérivent. La séparation des rôles empêche l'écrivain de lire le binaire pendant le travail ; elle ne peut pas prouver que rien de ce qu'il écrit ne reprend ce qu'il a vu à l'entraînement. Le pilote part de `brcmsmac` (ISC), et le code ajouté suit les specs pas à pas ; un signalement de ressemblance avec du code non libre sera examiné et le passage réécrit.
- Le code du pilote renvoie à ces specs sous la forme « clean-room spec NN §x » (commentaires et messages de journal) : chaque renvoi désigne la spec non publiée d'où vient le passage. Ils sont gardés pour la maintenance et pour le jour où les specs seront publiées. Les étiquettes « Jn pass N » datent l'étape de mise au point du passage.
- L'auteur n'est pas juriste. Cette page décrit une démarche de bonne foi, pas un avis juridique.

## English

*The Wi-Fi driver is not in v0.1; it is published from v0.2 on.*

### Starting point

There is no public BCM4360 datasheet and no free driver for its "AC-PHY". The only working driver for this device is Broadcom's `wl` shipped inside Apple's firmware (version 6.30.229.2908, NetBSD kernel). The author owns a lawful copy, on their own unit. Article 6 of EU Directive 2009/24/EC permits decompiling that copy to achieve interoperability.

### Method

Three separate roles, played by AI agents (Claude Code) under the author's direction:

| Role | Reads | Produces |
|---|---|---|
| Reader | the device's `wl` binary (Ghidra, reverse-engineering tools), free sources | draft specifications **in prose**: registers, sequences, table formats, described in words |
| Reviewer | drafts and free sources, **never the binary** | accepts the spec, or rejects it if it contains code, pseudo-code or copied material |
| Writer | accepted specs and free sources (Linux, b43 specs), **never the binary, the drafts or the research notes** | the driver: `brcmsmac` (ISC, Linux) extended to the AC-PHY |

- The barriers between roles are tooled (agent definitions, a hook blocking forbidden reads, a barrier test). They target **accidental** contamination and leave a good-faith trail; they are not designed to stop deliberate circumvention.
- No Apple or Broadcom code, pseudo-code or binary is in the repository.
- Chip **data** (d11 microcode, PHY and radio init tables, country table) is not in the driver: `a1470-fwcutter` extracts it on first boot from the Apple firmware stored in **the user's own unit**, the same way `b43-fwcutter` works for `b43`.
- Leaked Broadcom SDKs and third-party decompiler output are excluded for all roles. Readers (never the writer) were allowed to consult, when needed, files marked "Broadcom Proprietary" that vendors officially published in their GPL archives; a spec using one would say so with a label. No accepted spec carries one (checked on 1 December 2026). Code from third-party ports (b43-next, b43-ac-wip, bcm4360-acphy, OpenWrt PRs 25788 and 26717) was read by readers only, for comparison, never by the writer.

### Known limits

- The code keeps some **functional constants** described by the specs: register addresses, RX filter coefficients, thresholds, init-time register values. These are facts needed to operate the chip, not expression; extracting them with `a1470-fwcutter`, like the tables, is being considered.
- The specs are not published yet, so the role separation cannot be checked from outside. Publishing them will be reconsidered, especially before any submission to `linux-wireless`.
- **The writer is a language model**, trained on a large amount of public code. That data may include leaked Broadcom code, or work derived from it. The role separation keeps the writer from reading the binary during the work; it cannot prove that nothing it writes echoes what it saw in training. The driver starts from `brcmsmac` (ISC) and the added code follows the specs step by step; any report of a resemblance to non-free code will be looked into and the passage rewritten.
- The driver code refers to these specs as "clean-room spec NN §x" (in comments and log messages): each reference names the unpublished spec the passage comes from. They are kept for maintenance and for the day the specs are published. The "Jn pass N" tags date the development step of the passage.
- The author is not a lawyer. This page describes a good-faith process, not legal advice.
