"""PoRobotTrain's deploy gate for a full-body UNITE brain on the physical R1 (UNITE RULES.md R43, C8).

    python -m RobotControl.tools.robot_gate status <brain_dir>
    python -m RobotControl.tools.robot_gate diff   <brain_dir> --sim logs/sim.npz --real logs/real.npz
    python -m RobotControl.tools.robot_gate allow  <brain_dir> <stage>          # exit 0 = this stage may run now
    python -m RobotControl.tools.robot_gate stage  <brain_dir> <stage> --pass|--fail [--log <telemetry>] [--note ..]

<brain_dir> holds policy.onnx + policy.json (sidecar) + policy.training.json (card): an accepted portable brain,
e.g. from ``brains.py fetch <name> --out unite/brains``. The gate never moves a motor; the bring-up
runner asks ``allow`` before each stage and the operator records the outcome with ``stage``.

What it checks, in order (docs/unite_r1_robot_path.md steps 3-5):

1. **Portable** - ``verify_policy.py --verify-sidecar --require-portable`` (R41) on this exact file.
2. **Calibrated twin** - ``RobotControl/configs/sim_calibration.yaml``: ``last_calibrated_at`` set and
   ``parity_rms_deg`` <= 2, ``parity_max_deg`` <= 5 (written by ``calibrate_sim``).
3. **sim_real_diff** - recorded here by ``diff``: < 5 deg on every joint at every tick, over >= 500 ticks.
4. **Bring-up, in order** - ``gantry`` -> ``low_gain`` -> ``supported_floor`` -> ``free``. The **first stage** (on the
   stand) is where sim_real_diff is measured: it may START with 1-2 alone, because only a real run of this brain can
   produce the log check 3 compares, and it is recorded as PASSED only when check 3 passes on that run's own log
   (``bringup_report`` rehearses the same run on the twin and records the diff). Every later stage needs 1-3. Once
   ``gantry`` and ``low_gain`` pass, the gate writes the evidence into the card (tier ``robot``, R43 ``robot`` block;
   the release card is kept as ``policy.training.release.json``), and ``supported_floor`` and ``free`` also need
   ``verify_policy.py --require-robot-ready`` to pass. A failed stage clears itself and every later stage: the brain
   goes back to the twin (step 3 or 4), not forward.

**Posture brains** (UNITE v3.2, R49-R50: the sidecar says ``posture``) have their own short list: check 1 is
``verify_policy.py --verify-sidecar --require-posture <posture>`` (posture-portable; a posture brain is never
``portable``), checks 2-3 are the same, then ONE stage: ``gantry`` (on the stand) for a gantry brain, ``supine``
(lying flat on its back) for a supine brain. That one stage is its first stage: it starts with 1-2 and passes with 3. A posture brain never gets another stage, a standing brain never gets
``supine``, and the gate writes no robot card for a posture brain (docs/unite_r1_robot_path.md, "Posture brains").

Records live in the git-ignored ``logs/robot_gate/<sha16>.json``, keyed by the ONNX sha256, so a new brain starts
from nothing and an old record can never vouch for a new file.
"""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional

from .. import PROJECT_ROOT
from ..configs import contract as C
from ..configs import postures as P
from ..utils import ROBOT_DIR, ROBOT_HOST, SSH_OPTS, load_yaml, remote_quote, sha256_file

STANDING_STAGES = ("gantry", "low_gain", "supported_floor", "free")
POSTURE_STAGES = {"gantry": ("gantry",), "supine": ("supine",)}  # a posture brain's one stage (R50)
STAGES = STANDING_STAGES + ("supine",)  # every stage name the CLI and the runner know
PRE_CARD = ("gantry", "low_gain")  # the stages R43 requires before the card can be tier robot
CALIBRATION = PROJECT_ROOT / "RobotControl" / "configs" / "sim_calibration.yaml"
GATE_DIR = PROJECT_ROOT / "logs" / "robot_gate"
UNITE = C.resolve_unite_dir()
VERIFY = UNITE / "tools" / "verify_policy.py"
ENVELOPE = PROJECT_ROOT / "unite" / "data" / "training-envelope.json"  # deployed copy (UNITE R26)
CREATURE = "unitree_r1_a5"
TICKET = "gate_ticket.json"  # one stage for one exact brain, issued here, checked by unite_runner on the robot
TICKET_HOURS = 2.0
REMOTE_BRAINS = "unite_brains"  # <ROBOT_DIR>/unite_brains/<sha16>/ on the Jetson


def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S")


def _limits() -> dict:
    """The R43 numbers from the deployed UNITE envelope (unite/data/, written by brains.py deploy-model)."""
    return json.loads(ENVELOPE.read_text(encoding="utf-8"))["robot"]


def _files(brain_dir: Path) -> Dict[str, Path]:
    d = Path(brain_dir)
    f = {"onnx": d / "policy.onnx", "sidecar": d / "policy.json", "card": d / "policy.training.json"}
    missing = [str(p) for p in f.values() if not p.is_file()]
    if missing:
        raise SystemExit(f"robot_gate: {d} is not a brain folder (missing {', '.join(missing)})")
    return f


def _record_path(onnx: Path) -> Path:
    return GATE_DIR / f"{sha256_file(onnx)[:16]}.json"


def load_record(onnx: Path) -> dict:
    p = _record_path(onnx)
    try:
        rec = json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        rec = {}
    rec.setdefault("policy_sha256", sha256_file(onnx))
    rec.setdefault("bringup", {})
    return rec


def save_record(onnx: Path, rec: dict) -> None:
    p = _record_path(onnx)
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(rec, indent=1) + "\n", encoding="utf-8")


def _verify(onnx: Path, flag: str) -> dict:
    if not VERIFY.is_file():
        return {"ok": False, "why": [f"{VERIFY} is absent (no PoPunkouterSoftware/unite next to this repo)"]}
    r = subprocess.run(
        [sys.executable, str(VERIFY), str(onnx), "--creature", CREATURE, "--verify-sidecar", flag],
        capture_output=True,
        text=True,
    )
    lines = (r.stdout + r.stderr).strip().splitlines()
    return {"ok": r.returncode == 0, "why": [ln.strip() for ln in lines if ln.strip().startswith("-")] or lines[-2:]}


def stages_for(posture: str) -> tuple:
    """The bring-up stage list of a brain in this posture: four for a standing brain, one for a posture brain."""
    return STANDING_STAGES if posture == P.STANDING else POSTURE_STAGES[posture]


def load_check_flag(posture: str) -> str:
    """verify_policy's load check for this posture: portable (R41) or posture-portable (R50)."""
    return "--require-portable" if posture == P.STANDING else f"--require-posture={posture}"


def calibration_check(path: Path = CALIBRATION, limits: Optional[dict] = None) -> dict:
    lim = (limits or _limits())["calibration"]
    cal = load_yaml(path) or {}
    why = []
    if not cal.get("last_calibrated_at"):
        why.append("twin never calibrated against the robot (sim_calibration.yaml last_calibrated_at is null)")
    for k, mx in (("parity_rms_deg", lim["parity_rms_deg_max"]), ("parity_max_deg", lim["parity_max_deg_max"])):
        if cal.get(k) is None or float(cal[k]) > float(mx):
            why.append(f"{k} = {cal.get(k)}, must be <= {mx}")
    return {
        "ok": not why,
        "why": why,
        "calibrated_at": cal.get("last_calibrated_at"),
        "parity_rms_deg": cal.get("parity_rms_deg"),
        "parity_max_deg": cal.get("parity_max_deg"),
    }


def sim_real_check(rec: dict, limits: Optional[dict] = None) -> dict:
    lim = (limits or _limits())["sim_real_diff"]
    srd = rec.get("sim_real_diff") or {}
    why = []
    if srd.get("max_deg") is None:
        why.append("no sim_real_diff recorded (robot_gate diff --sim .. --real ..)")
    else:
        if float(srd["max_deg"]) >= float(lim["max_deg_max"]):
            why.append(f"sim_real_diff max {srd['max_deg']:.2f} deg, must be < {lim['max_deg_max']}")
        if int(srd.get("ticks", 0)) < int(lim["min_ticks"]):
            why.append(f"sim_real_diff over {srd.get('ticks')} ticks, need >= {lim['min_ticks']}")
    return {"ok": not why, "why": why, **srd}


def status(brain_dir: Path) -> dict:
    f = _files(brain_dir)
    rec = load_record(f["onnx"])
    posture = P.brain_posture(brain_dir)
    stage_list = stages_for(posture)
    if not ENVELOPE.is_file():
        # Fail closed when PoPunkouterSoftware/unite is absent (e.g. CI fresh clone): never hard-code limits
        absent = f"{ENVELOPE} is absent (deploy the model: brains.py deploy-model)"
        load_name = "portable" if posture == P.STANDING else "posture_portable"
        return {
            "brain": str(brain_dir),
            "policy_sha256": rec["policy_sha256"],
            "posture": posture,
            "checks": {
                load_name: {"ok": False, "why": [absent]},
                "calibration": {"ok": False, "why": [absent]},
                "sim_real_diff": {"ok": False, "why": [absent]},
            },
            "robot_ready": {"ok": False, "why": [absent]},
            "stages": {s: {"passed": False, "allowed": False, "why": [absent]} for s in stage_list},
            "next_stage": stage_list[0] if stage_list else None,
        }
    limits = _limits()
    checks = {
        "portable" if posture == P.STANDING else "posture_portable": _verify(f["onnx"], load_check_flag(posture)),
        "calibration": calibration_check(limits=limits),
        "sim_real_diff": sim_real_check(rec, limits),
    }
    load_name = next(iter(checks))
    pre_ok = all(c["ok"] for c in checks.values())
    # The first stage is where sim_real_diff is measured, so it may start without one; record_stage then refuses to
    # mark it passed until the diff of that run is within the limit. Every later stage needs all three checks.
    start_ok = checks[load_name]["ok"] and checks["calibration"]["ok"]
    if posture != P.STANDING:  # one stage, no card: robot-ready (R43) belongs to the standing bring-up
        robot_ready = {"ok": False, "why": [f"posture brain ({posture}): its one stage needs no robot card"]}
    else:
        robot_ready = (
            _verify(f["onnx"], "--require-robot-ready") if pre_ok else {"ok": False, "why": ["steps 1-3 first"]}
        )
    stages = {}
    for i, s in enumerate(stage_list):
        earlier = [p for p in stage_list[:i] if not (rec["bringup"].get(p) or {}).get("passed")]
        if i == 0:
            why = [] if start_ok else [f"{load_name} and a calibrated twin first"]
        else:
            why = [] if pre_ok else [f"{load_name}, calibrated twin and sim_real_diff first"]
        if earlier:
            why.append(f"earlier stage(s) not passed: {', '.join(earlier)}")
        if posture == P.STANDING and s not in PRE_CARD and not robot_ready["ok"]:
            why.append("verify_policy --require-robot-ready refuses: " + "; ".join(robot_ready["why"][:3]))
        stages[s] = {"passed": bool((rec["bringup"].get(s) or {}).get("passed")), "allowed": not why, "why": why}
    nxt = next((s for s in stage_list if not stages[s]["passed"]), None)
    return {
        "brain": str(brain_dir),
        "policy_sha256": rec["policy_sha256"],
        "posture": posture,
        "checks": checks,
        "robot_ready": robot_ready,
        "stages": stages,
        "next_stage": nxt,
    }


def record_diff(brain_dir: Path, sim: Path, real: Path, key: str = "q") -> dict:
    from .sim_real_diff import compare, load_log

    f = _files(brain_dir)
    t_a, a, names = load_log(sim, key)
    t_b, b, _ = load_log(real, key)
    res = compare(t_a, a, t_b, b)
    worst = int(res["max_deg"].argmax())
    rec = load_record(f["onnx"])
    rec["sim_real_diff"] = {
        "max_deg": round(float(res["max_deg"].max()), 4),
        "worst_joint": names[worst],
        "ticks": int(len(res["t"])),
        "overlap_s": round(float(res["overlap_s"]), 3),
        "sim_log": str(Path(sim).resolve()),
        "real_log": str(Path(real).resolve()),
        "recorded_at": _now(),
    }
    save_record(f["onnx"], rec)
    return rec["sim_real_diff"]


def _write_robot_card(f: Dict[str, Path], rec: dict, cal: dict) -> None:
    """The card's R43 robot block from this gate's evidence; tier robot. The release card is kept beside it."""
    card = json.loads(f["card"].read_text(encoding="utf-8"))
    backup = f["card"].with_name("policy.training.release.json")
    if card.get("tier") != "robot" and not backup.exists():
        shutil.copyfile(f["card"], backup)
    srd = rec.get("sim_real_diff") or {}
    card["tier"] = "robot"
    card["robot"] = {
        "calibration": {
            "file": "RobotControl/configs/sim_calibration.yaml",
            "calibrated_at": cal["calibrated_at"],
            "parity_rms_deg": cal["parity_rms_deg"],
            "parity_max_deg": cal["parity_max_deg"],
        },
        "sim_real_diff": {
            "max_deg": srd.get("max_deg"),
            "ticks": srd.get("ticks"),
            "sim_log": srd.get("sim_log"),
            "real_log": srd.get("real_log"),
        },
        "deploy_gate": {
            "app": "PoRobotTrain",
            "tool": "RobotControl/tools/robot_gate.py",
            "record": str(_record_path(f["onnx"]).relative_to(PROJECT_ROOT)),
            "passed": True,
        },
        "bringup": {
            s: {"passed": True, "date": (rec["bringup"][s] or {}).get("at", "")[:10]}
            for s in STAGES
            if (rec["bringup"].get(s) or {}).get("passed")
        },
    }
    f["card"].write_text(json.dumps(card, indent=2) + "\n", encoding="utf-8")
    _reseal(f["onnx"])


def _reseal(onnx: Path) -> None:
    """The sidecar pins the card's hash (R10): UNITE's own verify_policy.py --write re-checks the new card and
    rewrites the sidecar, so the robot card is sealed by the same tool that sealed the release one."""
    if not VERIFY.is_file():
        raise SystemExit(f"robot_gate: cannot reseal the sidecar, {VERIFY} is absent")
    r = subprocess.run(
        [sys.executable, str(VERIFY), str(onnx), "--creature", CREATURE, "--require-card", "--write"],
        capture_output=True,
        text=True,
    )
    if r.returncode != 0:
        raise SystemExit("robot_gate: verify_policy refused the robot card:\n" + (r.stdout + r.stderr)[-1500:])


def stage_verdict(st: dict, stage: str) -> dict:
    """The gate's verdict on one stage, refusing a stage that is not in this brain's list (posture vs standing)."""
    if stage not in STAGES:
        raise SystemExit(f"robot_gate: unknown stage {stage!r}; stages are {', '.join(STAGES)}")
    if stage not in st["stages"]:
        raise SystemExit(
            f"robot_gate: {stage} is not a stage for a {st.get('posture', P.STANDING)} brain; its stages are "
            + ", ".join(st["stages"])
        )
    return st["stages"][stage]


def first_stage_pass_refusal(st: dict, rec: dict, log: Optional[Path] = None) -> List[str]:
    """Why the first stage cannot be recorded as passed: it started without a sim_real_diff, so it passes only with
    one inside the limit, and (when the stage log is named) one made from that log, not from an earlier run."""
    srd = st["checks"]["sim_real_diff"]
    if not srd["ok"]:
        return list(srd["why"]) + ["compare this run with the twin first (bringup_report, or robot_gate diff)"]
    diff_log = (rec.get("sim_real_diff") or {}).get("real_log")
    if log and diff_log and Path(diff_log).name != Path(log).name:
        return [f"the recorded sim_real_diff is from {Path(diff_log).name}, not from this run's log {Path(log).name}"]
    return []


def record_stage(brain_dir: Path, stage: str, passed: bool, log: Optional[Path] = None, note: str = "") -> dict:
    f = _files(brain_dir)
    st = status(brain_dir)
    stage_verdict(st, stage)
    stage_list = stages_for(st["posture"])
    if not st["stages"][stage]["allowed"] and not st["stages"][stage]["passed"]:
        raise SystemExit(
            f"robot_gate: {stage} was not allowed for this brain: " + "; ".join(st["stages"][stage]["why"])
        )
    rec = load_record(f["onnx"])
    if passed and stage == stage_list[0]:
        why = first_stage_pass_refusal(st, rec, log)
        if why:
            raise SystemExit(f"robot_gate: {stage} cannot be recorded as passed: " + "; ".join(why))
    if passed:
        rec["bringup"][stage] = {"passed": True, "at": _now(), "log": str(log) if log else None, "note": note}
    else:
        for s in stage_list[stage_list.index(stage) :]:  # a failure clears this stage and everything after it
            rec["bringup"].pop(s, None)
        rec.setdefault("failures", []).append(
            {"stage": stage, "at": _now(), "log": str(log) if log else None, "note": note}
        )
    save_record(f["onnx"], rec)
    if st["posture"] == P.STANDING and passed and all((rec["bringup"].get(s) or {}).get("passed") for s in PRE_CARD):
        _write_robot_card(f, rec, st["checks"]["calibration"])
    return status(brain_dir)


def gate_available() -> bool:
    """True where the full gate can decide (this laptop, beside PoPunkouterSoftware); False on the robot's Jetson, which
    has no UNITE tools and decides from the ticket the laptop issued instead."""
    return VERIFY.is_file()


def issue_ticket(brain_dir: Path, stage: str, hours: float = TICKET_HOURS) -> dict:
    """A ticket for one stage of one exact brain, only when the full gate allows that stage now."""
    f = _files(brain_dir)
    v = stage_verdict(status(brain_dir), stage)
    if not v["allowed"]:
        raise SystemExit(f"robot_gate: {stage} is BLOCKED for this brain: " + "; ".join(v["why"]))
    now = time.time()
    return {
        "policy_sha256": sha256_file(f["onnx"]),
        "stage": stage,
        "issued_at": _now(),
        "issued_epoch": now,
        "expires_epoch": now + hours * 3600.0,
        "issued_by": "PoRobotTrain robot_gate",
    }


def ticket_allows(brain_dir: Path, stage: str, now: Optional[float] = None) -> dict:
    """The robot-side check: a ticket beside the brain, for this exact file, this stage, not expired."""
    d = Path(brain_dir)
    try:
        t = json.loads((d / TICKET).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {"ok": False, "why": [f"no {TICKET} beside the brain: push it with robot_gate push <brain_dir> {stage}"]}
    why = []
    if t.get("policy_sha256") != sha256_file(d / "policy.onnx"):
        why.append("the ticket is for a different policy.onnx")
    if t.get("stage") != stage:
        why.append(f"the ticket is for stage {t.get('stage')!r}, not {stage!r}")
    if float(t.get("expires_epoch", 0.0)) < (time.time() if now is None else now):
        why.append(f"the ticket expired (issued {t.get('issued_at')}); push again")
    return {"ok": not why, "why": why}


def push(brain_dir: Path, stage: str, host: str = ROBOT_HOST, remote_dir: str = ROBOT_DIR) -> str:
    """Copy one allowed brain and its stage ticket to the robot; returns the brain folder on the robot. Moves nothing."""
    import tempfile

    from .robot_kit import robot_kit_status

    f = _files(brain_dir)
    ticket = issue_ticket(brain_dir, stage)
    kit = robot_kit_status(host)
    if not kit["current"]:
        raise SystemExit(
            "robot_gate: the robot runs older PoRobotTrain code than this laptop (kit "
            f"{str(kit['robot'])[:12]} vs {kit['laptop'][:12]}); update it first: "
            "powershell -ExecutionPolicy Bypass -File scripts\\push_to_robot.ps1"
        )
    remote = f"{remote_dir}/{REMOTE_BRAINS}/{ticket['policy_sha256'][:16]}"
    with tempfile.TemporaryDirectory() as tmp:
        tp = Path(tmp) / TICKET
        tp.write_text(json.dumps(ticket, indent=1) + "\n", encoding="utf-8")
        subprocess.run(["ssh", *SSH_OPTS, host, f"mkdir -p {remote_quote(remote)}"], check=True, timeout=30)
        subprocess.run(
            ["scp", "-q", *SSH_OPTS, str(f["onnx"]), str(f["sidecar"]), str(f["card"]), str(tp), f"{host}:{remote}/"],
            check=True,
            timeout=120,
        )
    rec = load_record(f["onnx"])
    rec.setdefault("pushes", []).append({"stage": stage, "at": ticket["issued_at"], "remote": f"{host}:{remote}"})
    save_record(f["onnx"], rec)
    return remote


def _print_status(st: dict) -> None:
    print(f"brain {st['brain']}  sha256 {st['policy_sha256'][:16]}  posture {st.get('posture', P.STANDING)}")
    for name, c in st["checks"].items():
        print(f"  {'OK ' if c['ok'] else 'NO '} {name}" + ("" if c["ok"] else ": " + "; ".join(c["why"][:3])))
    print(f"  {'OK ' if st['robot_ready']['ok'] else 'NO '} robot-ready (R43)")
    for s, v in st["stages"].items():
        mark = "PASSED" if v["passed"] else ("allowed" if v["allowed"] else "blocked")
        print(f"  stage {s:16s} {mark}" + ("" if v["allowed"] or v["passed"] else ": " + "; ".join(v["why"])))
    print(f"next stage: {st['next_stage'] or 'none (all passed)'}")


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="PoRobotTrain deploy gate for UNITE brains on the physical R1 (R43)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("status")
    p.add_argument("brain_dir", type=Path)
    p.add_argument("--json", action="store_true")
    p = sub.add_parser("diff")
    p.add_argument("brain_dir", type=Path)
    p.add_argument("--sim", type=Path, required=True)
    p.add_argument("--real", type=Path, required=True)
    p.add_argument("--key", default="q")
    p = sub.add_parser("allow")
    p.add_argument("brain_dir", type=Path)
    p.add_argument("stage", choices=STAGES)
    p = sub.add_parser("push", help="copy an allowed brain + a one-stage ticket to the robot (moves nothing)")
    p.add_argument("brain_dir", type=Path)
    p.add_argument("stage", choices=STAGES)
    p.add_argument("--host", default=ROBOT_HOST)
    p = sub.add_parser("stage")
    p.add_argument("brain_dir", type=Path)
    p.add_argument("stage", choices=STAGES)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--pass", dest="passed", action="store_true")
    g.add_argument("--fail", dest="failed", action="store_true")
    p.add_argument("--log", type=Path)
    p.add_argument("--note", default="")
    a = ap.parse_args(argv)

    if a.cmd == "status":
        st = status(a.brain_dir)
        print(json.dumps(st, indent=1)) if a.json else _print_status(st)
        return 0
    if a.cmd == "diff":
        srd = record_diff(a.brain_dir, a.sim, a.real, a.key)
        print(json.dumps(srd, indent=1))
        return 0 if sim_real_check({"sim_real_diff": srd})["ok"] else 1
    if a.cmd == "allow":
        v = stage_verdict(status(a.brain_dir), a.stage)
        print(f"{a.stage}: " + ("ALLOWED" if v["allowed"] else "BLOCKED - " + "; ".join(v["why"])))
        return 0 if v["allowed"] else 1
    if a.cmd == "push":
        remote = push(a.brain_dir, a.stage, host=a.host)
        print(f"pushed with a {a.stage} ticket ({TICKET_HOURS:g} h) to {a.host}:{remote}")
        print(
            f"on the robot: cd {ROBOT_DIR} && ./run.sh robotcontrol.unite_runner {remote} --stage {a.stage} "
            "--target real --observe   (then without --observe)"
        )
        return 0
    st = record_stage(a.brain_dir, a.stage, passed=a.passed, log=a.log, note=a.note)
    _print_status(st)
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
