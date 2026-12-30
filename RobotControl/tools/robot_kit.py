"""Build the self-contained robot kit: one .tar.gz to copy onto the R1's Jetson.

Contents (unpacked into ~/porobot on the robot):
  robotcontrol/        the runner package (interfaces, safety guard, policy runner, tools) - no training code
  bundle/              policy.onnx + deploy.yaml + r1_joint_map.yaml + MANIFEST.json (from deploy_pack)
  head_skills/<id>/    validated trained head skills (policy.onnx + deploy.yaml); unvalidated ones are left out
  wheels/cp38|cp310    offline Python wheels for linux aarch64 (numpy, pyyaml, onnxruntime)
  src/                 CycloneDDS C source + Python sdist 0.10.2, unitree_sdk2_python
  setup_robot.sh       offline install into ./.venv, then a software-only preflight
  run.sh               runs a robotcontrol module with the right environment
  KIT_MANIFEST.json    policy name, bundle checksums, build time

Usage (laptop):
  .venv/Scripts/python.exe scripts/fetch_robot_vendor.py         # once, needs internet
  .venv/Scripts/python.exe -m robotcontrol.tools.robot_kit       # newest bundle in dist/
"""

from __future__ import annotations

import argparse
import io
import json
import tarfile
import time
from pathlib import Path
from typing import List, Optional

from .. import PACKAGE_DIR, PROJECT_ROOT
from .deploy_pack import verify_bundle

# walk: the Level 2 walk sandbox is simulation only and must never reach the robot; sim_features + scenarios are
# simulation-only display tools (docs/sim_features.md); user_data: this PC's git-ignored operator data (diagnostics
# records): running diagnostics wrote there and made the robot's code look "old" (2026-12-08)
EXCLUDE_DIRS = {"__pycache__", "training", "models", "tests", ".pytest_cache", "robot_kit_files", "walk",
                "sim_features", "scenarios", "user_data"}  # fmt: skip
FILES_DIR = PACKAGE_DIR / "tools" / "robot_kit_files"


def latest_bundle(dist: Path) -> Path:
    cands = sorted(
        [p for p in dist.iterdir() if p.is_dir() and (p / "MANIFEST.json").exists()], key=lambda p: p.stat().st_mtime
    )
    if not cands:
        raise FileNotFoundError(f"no deploy bundle in {dist}; run robotcontrol.tools.deploy_pack first")
    return cands[-1]


def _add_text(tar: tarfile.TarFile, arcname: str, text: str, mode: int = 0o644) -> None:
    data = text.replace("\r\n", "\n").encode("utf-8")
    info = tarfile.TarInfo(arcname)
    info.size = len(data)
    info.mode = mode
    info.mtime = int(time.time())
    tar.addfile(info, io.BytesIO(data))


def _add_tree(tar: tarfile.TarFile, src: Path, arc: str, exclude=frozenset()) -> int:
    n = 0
    for p in sorted(src.rglob("*")):
        rel = p.relative_to(src)
        if any(part in exclude for part in rel.parts) or p.suffix == ".pyc":
            continue
        if p.is_file():
            tar.add(p, arcname=f"{arc}/{rel.as_posix()}", recursive=False)
            n += 1
    return n


def code_sha256() -> str:
    """One hash over the runtime code and contract the kit ships (the robotcontrol files _add_tree packs, plus
    contract_files() when the UNITE checkout is present, else contracts.lock.json in lock-only mode), so the laptop
    and CI can compute it whether or not PoPunkouterSoftware sits beside this repo."""
    import hashlib

    from ..configs import contract as C

    h = hashlib.sha256()
    for p in sorted(PACKAGE_DIR.rglob("*")):
        rel = p.relative_to(PACKAGE_DIR)
        if any(part in EXCLUDE_DIRS for part in rel.parts) or p.suffix == ".pyc" or not p.is_file():
            continue
        h.update(rel.as_posix().encode() + b"\0" + p.read_bytes() + b"\0")
    try:
        cfiles = contract_files()
    except FileNotFoundError:
        cfiles = {"contracts.lock.json": C.LOCK_PATH.read_text(encoding="utf-8")}
    for arc, text in sorted(cfiles.items()):
        h.update(arc.encode() + b"\0" + text.encode("utf-8") + b"\0")
    return h.hexdigest()


def robot_kit_status(host: Optional[str] = None) -> dict:
    """{"current": bool, "robot": <its code_sha256 or None>, "laptop": <code_sha256()>} from the robot's KIT_MANIFEST."""
    import subprocess

    from ..utils import ROBOT_DIR, ROBOT_HOST, SSH_OPTS

    laptop = code_sha256()
    r = subprocess.run(
        ["ssh", *SSH_OPTS, host or ROBOT_HOST, f"cat {ROBOT_DIR}/KIT_MANIFEST.json"],
        capture_output=True,
        text=True,
        timeout=30,
    )
    try:
        robot = json.loads(r.stdout).get("code_sha256")
    except ValueError:
        robot = None
    return {"current": robot == laptop, "robot": robot, "laptop": laptop}


def _add_head_skills(tar: tarfile.TarFile) -> List[str]:
    """Only skills whose validation passed for their exact ONNX file (the robot re-checks the sha256)."""
    from ..behaviours.head_skills import SKILLS, SKILLS_SUBDIR, skill_status

    added = []
    for sid in SKILLS:
        st = skill_status(sid)
        if st["state"] != "ready":
            continue
        for name in ("policy.onnx", "deploy.yaml"):
            tar.add(Path(st["dir"]) / name, arcname=f"{SKILLS_SUBDIR}/{sid}/{name}", recursive=False)
        added.append(sid)
    return added


def contract_files() -> dict:
    """{kit path: text} for the contract the runtime loads on the robot: contracts.lock.json, and the pinned creature
    contract as unite_contract.json (configs/contract.KIT_CONTRACT). Refuses a stale lock, so the robot never gets a
    contract that does not match the pin (its hashes are checked again when it loads there)."""
    from ..configs import contract as C

    problems = C.verify_lock()
    if problems:
        raise RuntimeError(f"contract lock is not valid here, kit not built: {problems[0]}")
    pinned = C._lock_entry(C.read_lock(), C.CREATURE)
    full = C._model_contract_path(pinned)
    if not full.is_file():
        raise FileNotFoundError(
            f"{full} missing: the kit ships the deployed model's contract; deploy the model first (brains.py deploy-model)"
        )
    return {
        "contracts.lock.json": C.LOCK_PATH.read_text(encoding="utf-8"),
        C.KIT_CONTRACT.name: full.read_text(encoding="utf-8"),
    }


def build(bundle: Path, out_dir: Path, vendor: Path) -> Path:
    problems = verify_bundle(bundle)
    if problems:
        raise RuntimeError(f"bundle {bundle} failed verification: {problems}")
    for need in ("wheels/cp38", "wheels/cp310", "src/unitree_sdk2_python", "src/cyclonedds"):
        if not (vendor / need).exists():
            raise FileNotFoundError(f"{vendor / need} missing - run scripts/fetch_robot_vendor.py first")
    manifest = json.loads((bundle / "MANIFEST.json").read_text(encoding="utf-8"))
    name = manifest.get("policy_name", bundle.name)
    out_dir.mkdir(parents=True, exist_ok=True)
    out = out_dir / f"r1_robot_kit_{name}_{time.strftime('%Y%m%d_%H%M')}.tar.gz"
    with tarfile.open(out, "w:gz") as tar:
        n_pkg = _add_tree(tar, PACKAGE_DIR, "robotcontrol", EXCLUDE_DIRS)
        _add_tree(tar, bundle, "bundle")
        skills = _add_head_skills(tar)
        _add_tree(tar, vendor / "wheels", "wheels")
        _add_tree(tar, vendor / "src", "src", {"build", "install"})
        for arc, text in contract_files().items():
            _add_text(tar, arc, text)
        for script in ("setup_robot.sh", "run.sh"):
            _add_text(tar, script, (FILES_DIR / script).read_text(encoding="utf-8"), mode=0o755)
        kit_manifest = {
            "policy_name": name,
            "bundle": bundle.name,
            "bundle_files": manifest["files"],
            "built": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "robotcontrol_files": n_pkg,
            "head_skills": skills,
            "code_sha256": code_sha256(),
        }
        _add_text(tar, "KIT_MANIFEST.json", json.dumps(kit_manifest, indent=2))
    return out


def push_kit(kit: Path, host: Optional[str] = None, remote_dir: Optional[str] = None) -> int:
    """Copy the kit to the Jetson, unpack it over the robot's folder (its .venv is kept) and run setup_robot.sh, which
    ends with a software-only preflight. The same steps as scripts/push_to_robot.ps1, without a password prompt (ssh
    keys). Sends nothing to the motors. Returns the exit code of the failing step, or 0."""
    import subprocess

    from ..utils import ROBOT_DIR, ROBOT_HOST, SSH_OPTS

    host, remote_dir = host or ROBOT_HOST, remote_dir or ROBOT_DIR
    print(f"@progress 1/3\ncopying {kit.name} ({kit.stat().st_size / 1e6:.1f} MB) to {host}", flush=True)
    r = subprocess.run(["scp", "-q", *SSH_OPTS, str(kit), f"{host}:{kit.name}"], timeout=600)
    if r.returncode != 0:
        print("ERROR: copy to the robot failed (is the laptop on 192.168.123.x and the robot on?)", flush=True)
        return r.returncode
    print("@progress 2/3\nunpacking and running setup_robot.sh on the robot", flush=True)
    remote = (
        f"mkdir -p {remote_dir} && tar -xzf ~/{kit.name} -C {remote_dir} && rm -f ~/{kit.name} "
        f"&& cd {remote_dir} && bash setup_robot.sh"
    )
    r = subprocess.run(["ssh", *SSH_OPTS, host, remote], timeout=1800)
    if r.returncode != 0:
        print("ERROR: setup on the robot failed: see the lines above", flush=True)
        return r.returncode
    st = robot_kit_status(host)
    print("@progress 3/3", flush=True)
    if not st["current"]:
        print(f"ERROR: the robot still reports code {st['robot']}, this PC has {st['laptop']}", flush=True)
        return 1
    print(f"robot code updated: {st['laptop'][:16]}", flush=True)
    return 0


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Build the offline robot kit (.tar.gz) for the R1 Jetson")
    ap.add_argument("--bundle", type=Path, default=None, help="deploy bundle dir (default: newest in dist/)")
    ap.add_argument("--out", type=Path, default=PROJECT_ROOT / "dist")
    ap.add_argument("--vendor", type=Path, default=PROJECT_ROOT / "vendor" / "robot")
    ap.add_argument("--push", action="store_true", help="then install it on the robot (no motor command is sent)")
    args = ap.parse_args(argv)
    bundle = args.bundle or latest_bundle(PROJECT_ROOT / "dist")
    out = build(bundle, args.out, args.vendor)
    print(f"robot kit: {out}  ({out.stat().st_size / 1e6:.1f} MB)  bundle: {bundle.name}")
    return push_kit(out) if args.push else 0


if __name__ == "__main__":
    raise SystemExit(main())
