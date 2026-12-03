"""Run a full-body UNITE brain on the R1, one bring-up stage at a time, through the deploy gate (R43).

    # rehearse a stage on the twin (no gate needed): the same runner, gains and limits as on the robot
    python -m RobotControl.unite_runner RobotControl/models/unite/r1_stand --stage gantry --target sim
    # shadow run on the robot: reads the live state, runs the brain, publishes NOTHING
    python -m RobotControl.unite_runner RobotControl/models/unite/r1_stand --stage gantry --target real --observe
    # the real stage: only when `robot_gate allow <brain_dir> <stage>` passes
    python -m RobotControl.unite_runner RobotControl/models/unite/r1_stand --stage gantry --target real

<brain_dir> is an installed portable brain (policy.onnx + policy.json + policy.training.json, e.g. from
``brains.py fetch <name> --out RobotControl/models/unite``). The loop is ``execution.policy_runner.PolicyRunner``,
the same one ``main_runner`` uses: the sidecar is checked against contracts.lock.json (R14), the 131 observations and
28 targets come from the UNITE contract, ``SafetyGuard`` clamps every target and damps on a tilt or limit trip, the
robot moves to the default pose over 3 s first, and Ctrl-C damps and exits. A foreign brain is refused.

Stages (docs/unite_r1_robot_path.md step 5), each a fixed profile:

==================  =====================  ==========  ========  ==========================================
stage               where                  gains       default   command
==================  =====================  ==========  ========  ==========================================
``gantry``          hanging, feet off      contract    20 s      zero
``low_gain``        gantry, feet touching  kp x0.5     20 s      zero
``supported_floor`` feet down, harness     contract    30 s      zero
``free``            floor                  contract    60 s      --vx/--vy/--wz (within the skill's range)
==================  =====================  ==========  ========  ==========================================

After a real run the outcome goes to the gate: a safety trip is recorded as a failure at once (with the telemetry
log); a clean run is recorded as a pass only when the operator answers ``y`` (or passes ``--record pass``), because
"it looked right" is the operator's call, not the loop's.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import signal
import threading
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Optional

import numpy as np

from . import LOGS_DIR
from .configs import contract as C
from .configs.deploy_config import DeployConfig
from .configs.joint_map import JointMap
from .execution.policy_runner import OnnxPolicy, PolicyRunner, build_interface
from .execution.safety_guard import SafetyConfig, SafetyGuard
from .tools import robot_gate as G

log = logging.getLogger("robotcontrol.unite_runner")


@dataclass(frozen=True)
class StageProfile:
    scene: str  # sim scene that matches where the robot is for this stage
    kp_scale: float
    kd_scale: float
    duration_s: float
    commands: bool  # may the operator give velocity commands


STAGE_PROFILES = {
    "gantry": StageProfile("stand", 1.0, 1.0, 20.0, False),
    # half the stiffness; kd x sqrt(0.5) keeps each joint's damping ratio
    "low_gain": StageProfile("stand", 0.5, math.sqrt(0.5), 20.0, False),
    "supported_floor": StageProfile("ground", 1.0, 1.0, 30.0, False),
    "free": StageProfile("ground", 1.0, 1.0, 60.0, True),
}


def unite_deploy_config(brain_dir: Path, contract: C.Contract) -> DeployConfig:
    """The few DeployConfig fields PolicyRunner still reads for a role policy (name, step, command size); gains,
    defaults, scales and the observation layout come from the contract through role_interface."""
    return DeployConfig.from_dict(
        {
            "policy_name": f"unite_{Path(brain_dir).name}",
            "step_dt": float(contract.control_dt),
            "joint_names": [],
            "default_joint_pos": [],
            "kp": [],
            "kd": [],
            "action_scale": [],
            "commands": {"velocity": 3},
            "num_obs": int(contract.n_obs),
            "num_actions": int(contract.n_action),
            "metadata": {"interface": "unite", "brain_dir": str(brain_dir)},
        }
    )


def skill_command_range(card: dict) -> dict:
    ranges = (card.get("skill") or {}).get("command_ranges") or {}
    return {k: tuple(ranges.get(k, (0.0, 0.0))) for k in ("vx", "vy", "wz")}


def command_vector(card: dict, vx: float, vy: float, wz: float, allowed: bool) -> np.ndarray:
    """The constant velocity command for this run: zero unless the stage allows commands, and never outside the
    range the brain was trained on (a stand brain only ever saw zero)."""
    want = {"vx": vx, "vy": vy, "wz": wz}
    if not allowed:
        if any(abs(v) > 0 for v in want.values()):
            raise SystemExit("this stage runs with a zero command; velocity commands start at stage 'free'")
        return np.zeros(3)
    rng = skill_command_range(card)
    for k, v in want.items():
        lo, hi = rng[k]
        if not lo - 1e-9 <= v <= hi + 1e-9:
            raise SystemExit(f"--{k} {v} is outside the brain's trained range [{lo}, {hi}]")
    return np.array([vx, vy, wz], dtype=np.float64)


def build_runner(
    brain_dir: Path,
    stage: str,
    target: str,
    *,
    command: np.ndarray,
    observe: bool = False,
    dry_run: bool = False,
    iface: Optional[str] = None,
    render: bool = False,
    realtime: bool = True,
    log_dir: Optional[Path] = LOGS_DIR / "unite_runs",
    max_tilt_deg: float = 25.0,
):
    """(interface, runner, log stem) for one stage; the interface is not connected yet."""
    f = G._files(brain_dir)
    contract = C.load()
    jm = JointMap.load()
    prof = STAGE_PROFILES[stage]
    deploy = unite_deploy_config(brain_dir, contract)
    policy = OnnxPolicy(f["onnx"])
    extra = {"observe_only": True} if target == "real" and observe else {}
    itf = build_interface(
        target, jm, scene=prof.scene, iface=iface, dry_run=dry_run, render=render, policy_dt=deploy.step_dt, **extra
    )
    stem = f"{Path(brain_dir).name}_{stage}_{target}_{time.strftime('%Y%m%d_%H%M%S')}"
    runner = PolicyRunner(
        itf,
        policy,
        deploy,
        jm,
        command_fn=lambda t, s: command,
        safety=SafetyGuard(jm, SafetyConfig(max_tilt_deg=max_tilt_deg)),
        log_dir=None if log_dir is None else str(log_dir),
        log_stem=stem,
        realtime=realtime,
        auto_reset=False,  # a fall ends the run on the twin too, so the rehearsal fails like the robot would
    )
    if runner.role is None:
        raise SystemExit(f"{f['onnx']} is not a UNITE role policy ({contract.n_obs}/{contract.n_action})")
    if runner.role.foreign:
        raise SystemExit(f"refusing a foreign brain: trained for {runner.role.trained_for} (R13/R21)")
    runner.kp_full = runner.kp_full * prof.kp_scale
    runner.kd_full = runner.kd_full * prof.kd_scale
    return itf, runner, stem


def run_stage(a) -> int:
    brain_dir = Path(a.brain_dir)
    stage = a.stage
    prof = STAGE_PROFILES[stage]
    f = G._files(brain_dir)
    card = json.loads(f["card"].read_text(encoding="utf-8"))
    command = command_vector(card, a.vx, a.vy, a.wz, prof.commands)
    moves_robot = a.target == "real" and not a.observe and not a.dry_run

    st = G.status(brain_dir)
    gate = st["stages"][stage]
    if moves_robot and not gate["allowed"]:
        log.error("deploy gate: %s is BLOCKED for this brain - %s", stage, "; ".join(gate["why"]))
        log.error("see: python -m RobotControl.tools.robot_gate status %s", brain_dir)
        return 5
    if not gate["allowed"]:
        log.info("deploy gate would block %s on the robot (%s); this run moves no motor", stage, "; ".join(gate["why"]))

    if moves_robot and a.iface is None:
        from .interfaces.unitree_interface import detect_robot_iface

        a.iface = detect_robot_iface()
        if a.iface is None:
            log.error("no interface with a 192.168.123.x address; pass --iface explicitly")
            return 3
    if moves_robot and not a.yes:
        print(f"REAL ROBOT, stage {stage}: {prof.scene}, kp x{prof.kp_scale:g}, {a.duration or prof.duration_s:g} s.")
        print("Emergency stop in hand, area clear, spotter ready.")
        if input("Type the stage name to start: ").strip() != stage:
            print("not started")
            return 1

    itf, runner, stem = build_runner(
        brain_dir,
        stage,
        a.target,
        command=command,
        observe=a.observe,
        dry_run=a.dry_run,
        iface=a.iface,
        render=a.render,
        realtime=not a.no_realtime,
        log_dir=Path(a.log_dir),
    )
    stop = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    with itf:
        if moves_robot:
            log.info("moving to the default pose over 3 s (kp x%g)", prof.kp_scale)
            itf.move_to(runner.hold_full, duration_s=3.0, kp=runner.kp_full, kd=runner.kd_full, stop_event=stop)
        result = runner.run(duration_s=a.duration or prof.duration_s, stop_event=stop)
    telemetry = Path(a.log_dir) / f"{stem}.npz"
    summary = {
        "stage": stage,
        "target": a.target + (" (observe)" if a.observe else "") + (" (dry-run)" if a.dry_run else ""),
        "steps": result["steps"],
        "seconds": round(float(result["t"]), 2),
        "tripped": bool(result["tripped"]),
        "safety": result["safety"],
        "telemetry": str(telemetry) if telemetry.exists() else None,
        "stopped_by_operator": stop.is_set(),
    }
    print(json.dumps(summary, indent=1))

    if not moves_robot:
        return 2 if summary["tripped"] else 0
    log_path = telemetry if telemetry.exists() else None
    if summary["tripped"]:
        G.record_stage(brain_dir, stage, passed=False, log=log_path, note=f"safety trip: {result['safety']}")
        log.error("stage %s FAILED (safety trip), recorded; back to the twin (step 3 or 4)", stage)
        return 2
    answer = a.record or input(f"Did {stage} pass (y = record pass, n = record fail, enter = record nothing)? ")
    answer = answer.strip().lower()
    if answer in ("y", "pass"):
        G._print_status(G.record_stage(brain_dir, stage, passed=True, log=log_path, note=a.note))
    elif answer in ("n", "fail"):
        G._print_status(G.record_stage(brain_dir, stage, passed=False, log=log_path, note=a.note or "operator"))
    else:
        log.info("nothing recorded; record later with robot_gate stage %s %s --pass|--fail", brain_dir, stage)
    return 0


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description="Run a UNITE brain on the R1, one bring-up stage at a time (R43)")
    ap.add_argument("brain_dir", type=Path)
    ap.add_argument("--stage", required=True, choices=list(STAGE_PROFILES))
    ap.add_argument("--target", choices=["sim", "real"], default="sim")
    ap.add_argument("--observe", action="store_true", help="real: shadow run, NOTHING is published")
    ap.add_argument("--dry-run", action="store_true", help="real: log LowCmd instead of publishing")
    ap.add_argument("--iface", default=None, help="real: network interface (auto-detected)")
    ap.add_argument("--duration", type=float, default=None, help="seconds (default: the stage's)")
    ap.add_argument("--vx", type=float, default=0.0)
    ap.add_argument("--vy", type=float, default=0.0)
    ap.add_argument("--wz", type=float, default=0.0)
    ap.add_argument("--render", action="store_true", help="sim: MuJoCo viewer")
    ap.add_argument("--no-realtime", action="store_true", help="sim: as fast as possible")
    ap.add_argument("--log-dir", default=str(LOGS_DIR / "unite_runs"))
    ap.add_argument("--record", choices=["pass", "fail"], help="real: record the outcome without asking")
    ap.add_argument("--note", default="")
    ap.add_argument("--yes", action="store_true", help="real: skip typing the stage name")
    ap.add_argument("-v", "--verbose", action="store_true")
    return ap


def main(argv=None) -> int:
    a = build_parser().parse_args(argv)
    logging.basicConfig(
        level=logging.DEBUG if a.verbose else logging.INFO,
        format="%(asctime)s %(levelname)s %(name)s: %(message)s",
        datefmt="%H:%M:%S",
    )
    return run_stage(a)


if __name__ == "__main__":
    raise SystemExit(main())
