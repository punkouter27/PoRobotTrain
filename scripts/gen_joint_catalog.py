"""Generate the joint table in src/PoRobotTrain.Shared/Contracts/RobotJointCatalog.cs from the joint truth,
RobotControl/configs/r1_joint_map.yaml, so the C# mirror cannot drift.

    python scripts/gen_joint_catalog.py          # rewrite the generated block
    python scripts/gen_joint_catalog.py --check  # exit 1 if the C# file is out of date (CI)
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
YAML = ROOT / "RobotControl/configs/r1_joint_map.yaml"
CS = ROOT / "src/PoRobotTrain.Shared/Contracts/RobotJointCatalog.cs"
BEGIN = (
    "        // <generated> by scripts/gen_joint_catalog.py from RobotControl/configs/r1_joint_map.yaml: do not edit"
)
END = "        // </generated>"
WORDS = {"shoulder": "Shld"}
GROUPS = {"hip": "Leg", "knee": "Leg", "ankle": "Leg", "shoulder": "Arm", "elbow": "Arm", "wrist": "Arm"}


def label(name: str) -> str:
    parts = name[: -len("_joint")].split("_")
    side = {"left": "L", "right": "R"}.get(parts[0])
    words = [WORDS.get(w, w.capitalize()) for w in (parts[1:] if side else parts)]
    return " ".join(([side] if side else []) + words)


def group(name: str) -> str:
    parts = name.split("_")
    if parts[0] in ("left", "right"):
        return ("Left" if parts[0] == "left" else "Right") + GROUPS[parts[1]]
    return parts[0].capitalize()  # waist, head


def deg(rad: float) -> str:
    d = round(math.degrees(rad), 1) + 0.0  # + 0.0 turns -0.0 into 0.0
    return f"{d:.1f}"


def rows() -> list:
    joints = sorted(yaml.safe_load(YAML.read_text(encoding="utf-8"))["joints"], key=lambda j: j["policy_index"])
    out = []
    for j in joints:
        lo, hi = j["limits"]
        cols = [
            f"{j['policy_index']},".ljust(4),
            f'"{j["name"]}",'.ljust(29),
            f'"{label(j["name"])}",'.ljust(16),
            f"{j['motor_slot']},".rjust(3).ljust(5),
            f"JointGroup.{group(j['name'])},".ljust(21),
            f"{deg(lo)},".rjust(7),
            f"{deg(hi)},".rjust(7),
            deg(j["default"]).rjust(6),
        ]
        out.append("        new(" + " ".join(cols) + "),")
    return out


def render(text: str) -> str:
    head, rest = text.split(BEGIN, 1)
    _, tail = rest.split(END, 1)
    return head + BEGIN + "\n" + "\n".join(rows()) + "\n" + END + tail


def main() -> int:
    text = CS.read_text(encoding="utf-8")
    new = render(text)
    if "--check" in sys.argv:
        if new != text:
            print(
                f"{CS.relative_to(ROOT)} is out of date with {YAML.relative_to(ROOT)}: run python scripts/gen_joint_catalog.py"
            )
            return 1
        print("joint catalog matches r1_joint_map.yaml")
        return 0
    CS.write_text(new, encoding="utf-8", newline="\n")
    print(f"wrote {CS.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
