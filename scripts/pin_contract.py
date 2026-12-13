"""Re-pin `contracts.lock.json` from the UNITE contract.

    .venv/Scripts/python.exe scripts/pin_contract.py            # re-pin from the deployed copy unite/models/ (after brains.py deploy-model)
    .venv/Scripts/python.exe scripts/pin_contract.py --check     # exit 1 if the lock is stale

Pinning is a deliberate act (RULES.md R27). Run it only when you mean to move to a new contract, and
expect a retrain: a changed `interface_sha256` invalidates every policy trained against the old one.
The script prints what changed so that decision is visible.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import sys
from pathlib import Path
from typing import Optional

ROOT = Path(__file__).resolve().parent.parent
LOCK = ROOT / "contracts.lock.json"
CREATURE = "unitree_r1_a5"
CONTRACT = ROOT / "unite" / "models" / CREATURE / "contract.json"  # the deployed copy (UNITE R26/R27)


def build(contract_path: Path = CONTRACT, existing_legacy: Optional[list] = None) -> dict:
    c = json.loads(contract_path.read_text(encoding="utf-8"))
    # UNITE v4 removed legacy_interfaces from contract.json; keep PoRobotTrain's grandfathered list in the lock (R22).
    legacy = c["legacy_interfaces"] if "legacy_interfaces" in c else (existing_legacy or [])
    return {
        "_comment": "Pinned reference to the UNITE contract this repo's trainers and runtimes must match. "
        "The full contract is this repo's deployed copy at contract_path (brains.py deploy-model). "
        "Regenerate with scripts/pin_contract.py after a contract change (that is a breaking change).",
        "contract_version": int(c.get("contract_version", 1)),
        "creature": c["name"],
        "contract_path": f"unite/models/{c['name']}/contract.json",
        "n_obs": c["observation"]["n_obs"],
        "n_action": c["action"]["n_action"],
        "control_dt": c["physics"]["control_dt"],
        "decimation": c["physics"]["decimation"],
        "timestep": c["physics"]["timestep"],
        "mujoco": c["physics"]["mujoco"],
        "hashes": c["hashes"],
        "legacy_interfaces": legacy,
        "hardware": {
            "owner_app": c["hardware"]["owner_app"],
            "policy_rate_hz": c["hardware"]["policy_rate_hz"],
            "num_slots": c["hardware"]["bus"]["num_slots"],
        },
        "pinned_at": dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--contract", type=Path, default=CONTRACT, help="contract.json to pin from")
    a = ap.parse_args()

    contract_path = a.contract
    if not contract_path.exists():
        print(f"no contract at {contract_path}; nothing to pin", file=sys.stderr)
        return 2

    old = json.loads(LOCK.read_text(encoding="utf-8")) if LOCK.exists() else None
    new = build(contract_path, existing_legacy=old.get("legacy_interfaces") if old else None)

    if a.check:
        if old is None:
            print("MISSING contracts.lock.json")
            return 1
        for k in ("contract_version", "n_obs", "n_action", "hashes", "legacy_interfaces", "mujoco"):
            if old.get(k) != new.get(k):
                print(f"STALE contracts.lock.json: {k} differs")
                return 1
        print("up to date contracts.lock.json")
        return 0

    if old is not None:
        for k in ("contract_version", "n_obs", "n_action", "mujoco"):
            if old.get(k) != new.get(k):
                print(f"CHANGED {k}: {old.get(k)} -> {new.get(k)}")
        if old.get("hashes", {}).get("interface_sha256") != new["hashes"]["interface_sha256"]:
            print("CHANGED interface_sha256 — every existing policy is now out of date; a retrain is required")
        if old.get("hashes", {}).get("physics_sha256") != new["hashes"]["physics_sha256"]:
            print("CHANGED physics_sha256 — policies trained on the old physics are refused (R14/R17); retrain")
        added = [
            e["name"]
            for e in new["legacy_interfaces"]
            if e["name"] not in {x["name"] for x in old.get("legacy_interfaces", [])}
        ]
        if added:
            print(f"recorded new legacy interfaces: {added} (no retrain needed; they were already in the wild)")

    LOCK.write_text(json.dumps(new, indent=2) + "\n", encoding="utf-8")
    print(
        f"pinned {LOCK.relative_to(ROOT)}: {new['n_obs']}/{new['n_action']} "
        f"interface {new['hashes']['interface_sha256_16']}, "
        f"{len(new['legacy_interfaces'])} legacy interfaces"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())
