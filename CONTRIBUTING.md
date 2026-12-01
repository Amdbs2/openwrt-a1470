# Contributing / Contribuer

Reports from other units are the most useful contribution, especially the AirPort Extreme A1521 and other Apple firmware versions. Please use the issue template and attach read-only logs (`dmesg`, `cat /proc/mtd`), filtered of anything private (MAC addresses, network names).

Code:

- Sign off your commits (`git commit -s`, [Developer Certificate of Origin](https://developercertificate.org/)), so the work can later go upstream to OpenWrt and Linux.
- **Wi-Fi driver: clean-room rule.** Do not contribute code or values taken from leaked Broadcom SDKs, from decompiled firmware, or from third-party decompiler output. Explain where a register value comes from. See [driver provenance](docs/publication/provenance.md).
- Never add Apple or Broadcom binaries, dumps or tables to the repository.
- Flash-writing tools: keep the recovery rules of [docs/install.md](docs/install.md) intact.

---

Les retours d'autres bornes sont la contribution la plus utile (A1521, autres versions du firmware Apple) : utiliser le modèle d'issue, journaux en lecture seule, sans données privées. Pour le code : commits signés (`git commit -s`), règle de la salle blanche pour le pilote Wi-Fi (rien qui vienne d'un SDK divulgué ou d'une décompilation), jamais de binaire Apple ou Broadcom, règles de récupération du guide d'installation intactes.
