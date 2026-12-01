# SPDX-License-Identifier: GPL-2.0-or-later
"""Active ou inspecte le SSH caché d'une AirPort Time Capsule (A1470) via ACP.

Réutilise uniquement le client ACP de vendor/TimeCapsuleSMB (stdlib seule),
sans la CLI ni la télémétrie du projet.

Usage :
    TC_PASS='…' python3 -I scripts/acp_ssh.py status 10.0.1.1
    TC_PASS='…' python3 -I scripts/acp_ssh.py enable 10.0.1.1
    TC_PASS='…' python3 -I scripts/acp_ssh.py disable 10.0.1.1
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

VENDOR_SRC = Path(__file__).resolve().parent.parent / "vendor" / "TimeCapsuleSMB" / "src"
sys.path.insert(0, str(VENDOR_SRC))

from timecapsulesmb.integrations import acp  # noqa: E402

# syNm : nom de la borne, syVs : version firmware, dbug : drapeau debug (0x3000 = SSH).
STATUS_PROPS = ("syNm", "syVs", "dbug")


def status(host: str, password: str) -> None:
    values = acp.get_properties(host, password, STATUS_PROPS)
    for name in STATUS_PROPS:
        value = values.get(name)
        if value is None:
            print(f"{name}: (absent)")
        elif isinstance(value, Exception):
            print(f"{name}: erreur — {value}")
        elif name == "dbug" and len(value) == 4:
            print(f"{name}: {acp.property_uint32(name, value):#x}")
        else:
            text = value.rstrip(b"\x00").decode("utf-8", errors="replace")
            print(f"{name}: {text}")


def main() -> int:
    if len(sys.argv) != 3 or sys.argv[1] not in {"status", "enable", "disable"}:
        print(__doc__)
        return 2
    action, host = sys.argv[1], sys.argv[2]
    password = os.environ.get("TC_PASS")
    if not password:
        print("Définis TC_PASS (mot de passe de la borne).", file=sys.stderr)
        return 2

    if action == "status":
        status(host, password)
    else:
        value = acp.DBUG_SSH_VALUE if action == "enable" else 0
        acp.set_dbug(host, password, value, verbose=True)
        acp.reboot(host, password, verbose=True)
        print("Redémarrage demandé : compter ~2 min avant de retenter.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
