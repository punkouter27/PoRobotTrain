"""Run a full-body UNITE brain on the R1, one bring-up stage at a time, through the deploy gate (R43).

    # rehearse a stage on the twin (no gate needed): the same runner, gains and limits as on the robot
    python -m RobotControl.unite_runner unite/brains/r1_stand --stage gantry --target sim
    # ... on the calibrated twin (sim_calibration.yaml: armature, friction, latency, noise): closest to the R1
    python -m RobotControl.unite_runner unite/brains/r1_stand --stage gantry --target sim --realistic
    # shadow run on the robot: reads the live state, runs the brain, publishes NOTHING
    python -m RobotControl.unite_runner unite/brains/r1_stand --stage gantry --target real --observe
    # the real stage: only when `robot_gate allow <brain_dir> <stage>` passes
    python -m RobotControl.unite_runner unite/brains/r1_stand --stage gantry --target real

<brain_dir> is an installed portable brain (policy.onnx + policy.json + policy.training.json, e.g. from
``brains.py fetch <name> --out unite/brains``). The loop is ``execution.policy_runner.PolicyRunner``,
the same one ``main_runner`` uses: the sidecar is checked against contracts.lock.json (R14), the 131 observations and
28 targets come from the UNITE contract, ``SafetyGuard`` clamps every target and damps on a tilt, limit or stale-state
trip, the robot moves to the default pose over 3 s first (through the same guard: ``PolicyRunner.ramp_to``), and Ctrl-C,
SIGTERM or a dropped ssh session (SIGHUP) damps and exits. A foreign brain is refused.

Stages (docs/unite_r1_robot_path.md step 5), each a fixed profile:

==================  =====================  ==========  ========  ==========================================
stage               where                  gains       default   command
==================  =====================  ==========  ========  ==========================================
``gantry``          hanging, feet off      contract    20 s      zero
``low_gain``        gantry, feet touching  kp x0.5     20 s      zero
``supported_floor`` feet down, harness     contract    30 s      zero
``free``            floor                  contract    60 s      --vx/--vy/--wz (within the skill's range)
``supine``          lying flat on its back contract    20 s      the skill command (no base command)
==================  =====================  ==========  ========  ==========================================

Posture brains (UNITE v3.2, R49-R50; the sidecar says ``posture``) run only in their posture's stage: a gantry brain
only in ``gantry`` (on the stand; the twin rehearses it on the gantry posture scene, pelvis welded 0.18 m above the
standing keyframe), a supine brain only in ``supine``. A standing brain is refused in ``supine`` and a posture brain in
every other stage. For a posture brain the three command floats carry the skill's command (``--vx/--vy/--wz`` inside
the card's trained range; never a base velocity), the gait-phase slot its cycle clock (``configs.postures.PostureClock``),
and ``SafetyGuard`` additionally enforces the skill's own caps from the card (joint speed as the slew limit, torque as a
share of the effort); in ``supine`` the tilt trip measures the angle from the lying pose's up axis (chest up), so
rolling or sitting up damps the robot.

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
from .configs import postures as P
from .configs.deploy_config import DeployConfig
from .configs.joint_map import JointMap
from .execution.policy_runner import OnnxPolicy, PolicyRunner, build_interface
from .execution.safety_guard import SafetyConfig, SafetyGuard
from .tools import robot_gate as G
from .utils import sha256_file

log = logging.getLogger("robotcontrol.unite_runner")


@dataclass(frozen=True)
class StageProfile:
    scene: str  # sim scene that matches where the robot is for this stage
    kp_scale: float
    kd_scale: float
    duration_s: float
    commands: bool  # may the operator give velocity commands (a standing brain)
    postures: tuple = (P.STANDING,)  # the brain postures this stage runs (R50)
    posture_scene: Optional[str] = None  # the twin scene for a posture brain in this stage


STAGE_PROFILES = {
    "gantry": StageProfile("stand", 1.0, 1.0, 20.0, False, (P.STANDING, "gantry"), "gantry"),
    # half the stiffness; kd x sqrt(0.5) keeps each joint's damping ratio
    "low_gain": StageProfile("stand", 0.5, math.sqrt(0.5), 20.0, False),
    "supported_floor": StageProfile("ground", 1.0, 1.0, 30.0, False),
    "free": StageProfile("ground", 1.0, 1.0, 60.0, True),
    # lying flat on the back: nothing can fall. The gains the brain was trained with (owner 2026-12-03: the robot runs
    # a lying-flat behaviour in the same mode it was trained in); the skill's speed/torque caps and the roll trip stay
    "supine": StageProfile("supine", 1.0, 1.0, 20.0, False, ("supine",), "supine"),
}
SUPINE_UP_BODY = (1.0, 0.0, 0.0)  # lying on the back: the pelvis x axis (chest) points up


def posture_refusal(posture: str, stage: str) -> Optional[str]:
    """Why this brain may not run in this stage (None = it may): posture brains only in their posture's stage."""
    prof = STAGE_PROFILES[stage]
    if posture in prof.postures:
        return None
    if posture == P.STANDING:
        return f"stage {stage} runs only {'/'.join(prof.postures)} posture brains; this is a standing brain (R50)"
    return (
        f"this is a {posture} posture brain: it runs only in stage {G.POSTURE_STAGES[posture][0]} "
        f"(R50, verify_policy --require-posture {posture}), not in {stage}"
    )


def stage_scene(stage: str, posture: str) -> str:
    prof = STAGE_PROFILES[stage]
    return prof.posture_scene if posture != P.STANDING and prof.posture_scene else prof.scene


def safety_config(stage: str, posture: str, card: dict, max_tilt_deg: float) -> SafetyConfig:
    """SafetyGuard for this stage: the posture's up axis for the tilt trip, a posture skill's caps (only tighter)."""
    kw = {"max_tilt_deg": max_tilt_deg}
    if stage == "supine":
        kw["up_axis_body"] = SUPINE_UP_BODY
    lim = P.limits_of_card(card) if posture != P.STANDING else None
    if lim:
        speed = float(lim.get("max_joint_speed_rad_s", 0.0))
        if speed > 0:
            kw["max_slew_arms_head"] = min(SafetyConfig.max_slew_arms_head, speed)
            kw["max_slew_legs_waist"] = min(SafetyConfig.max_slew_legs_waist, speed)
        frac = float(lim.get("max_torque_frac", 1.0))
        if 0.0 < frac <= 1.0:
            kw["effort_frac"] = frac
    return SafetyConfig(**kw)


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


def command_vector(card: dict, vx: float, vy: float, wz: float, allowed: bool, posture: str = P.STANDING) -> np.ndarray:
    """The constant command for this run: zero unless the stage allows commands, and never outside the range the
    brain was trained on (a stand brain only ever saw zero). A posture brain's command is its skill command (never a
    base velocity), allowed in its one stage within the card's trained range."""
    want = {"vx": vx, "vy": vy, "wz": wz}
    if posture != P.STANDING:
        allowed = True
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


def telemetry_line(d: dict, active_motors: Optional[int] = None) -> str:
    """One ``@telemetry {...}`` line for the behaviour service's live panels (q in degrees, IMU, safety)."""
    pkt = {
        "t": round(float(d["t"]), 2),
        "phase": str(d.get("phase") or "stage"),
        "q_deg": None if d["q_act"] is None else [round(float(np.degrees(v)), 1) for v in d["q_act"]],
        "imu_rpy_deg": None if d["rpy_deg"] is None else [round(float(v), 1) for v in d["rpy_deg"]],
        "command": [round(float(v), 3) for v in d["command"]],
        "safety": d["safety"],
        "tripped": bool(d["tripped"]),
    }
    if active_motors is not None:
        pkt["active_motors"] = int(active_motors)
    if d.get("base") is not None:
        pkt["base"] = d["base"]
    return "@telemetry " + json.dumps(pkt, separators=(",", ":"))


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
    realistic: bool = False,
    realtime: bool = True,
    log_dir: Optional[Path] = LOGS_DIR / "unite_runs",
    max_tilt_deg: float = 25.0,
    telemetry_lines: bool = False,
    active_joints: Optional[list[str]] = None,
    gain_scale: float = 1.0,
    balance_brain_dir: Optional[Path] = None,
    balance_hold_s: float = 3.0,
    blend_s: float = 0.25,
):
    """(interface, runner, log stem) for one stage; the interface is not connected yet."""
    if not 0.25 <= float(gain_scale) <= 1.0:
        raise SystemExit(f"gain_scale must be in [0.25, 1.0], got {gain_scale}")
    f = G._files(brain_dir)
    contract = C.load()
    jm = JointMap.load()
    prof = STAGE_PROFILES[stage]
    posture = P.brain_posture(brain_dir)
    why = posture_refusal(posture, stage)
    if why:
        raise SystemExit(f"refusing: {why}")
    balance_policy = None
    if balance_brain_dir is not None:
        if stage == "supine":
            raise SystemExit("refusing: --balance-brain cannot be used on lying-flat supine stage")
        if not 1.0 <= float(balance_hold_s) <= 15.0:
            raise SystemExit(f"balance_hold_s must be in [1.0, 15.0], got {balance_hold_s}")
        if not 0.05 <= float(blend_s) <= 1.0:
            raise SystemExit(f"blend_s must be in [0.05, 1.0], got {blend_s}")
        bf = G._files(Path(balance_brain_dir))
        bal_posture = P.brain_posture(Path(balance_brain_dir))
        if bal_posture != P.STANDING:
            raise SystemExit(
                f"refusing: balance brain must be a 'standing' posture brain, got {bal_posture!r} ({balance_brain_dir})"
            )
        balance_policy = OnnxPolicy(bf["onnx"])
    card = json.loads(f["card"].read_text(encoding="utf-8"))
    deploy = unite_deploy_config(brain_dir, contract)
    policy = OnnxPolicy(f["onnx"])
    extra = {"observe_only": True} if target == "real" and observe else {}
    if target == "sim" and realistic:
        extra["realistic"] = True  # the calibrated twin (sim_calibration.yaml)
    scene = stage_scene(stage, posture)
    itf = build_interface(
        target, jm, scene=scene, iface=iface, dry_run=dry_run, render=render, policy_dt=deploy.step_dt, **extra
    )
    # "_real_" in a log name means a powered run on the R1: a watch-only or dry run is named apart, so it can never be
    # fetched or compared as the stage's evidence
    kind = target + ("-observe" if target == "real" and observe else "-dryrun" if target == "real" and dry_run else "")
    stem = f"{Path(brain_dir).name}_{stage}_{kind}_{time.strftime('%Y%m%d_%H%M%S')}"
    powered_count = 0 if (observe or dry_run) else (len(active_joints) if active_joints is not None else jm.num_joints)
    runner = PolicyRunner(
        itf,
        policy,
        deploy,
        jm,
        command_fn=lambda t, s: command,
        safety=SafetyGuard(jm, safety_config(stage, posture, card, max_tilt_deg)),
        log_dir=None if log_dir is None else str(log_dir),
        log_stem=stem,
        realtime=realtime,
        status_hz=5.0 if telemetry_lines else 2.0,
        status_fn=(lambda d: print(telemetry_line(d, active_motors=powered_count), flush=True))
        if telemetry_lines
        else None,
        auto_reset=False,  # a fall ends the run on the twin too, so the rehearsal fails like the robot would
        posture_clock=P.PostureClock() if posture != P.STANDING else None,
        active_joints=active_joints,
        balance_policy=balance_policy,
        balance_hold_s=float(balance_hold_s),
        blend_s=float(blend_s),
    )
    if runner.logger is not None:  # what bringup_report checks before it compares this log with the twin
        runner.logger.meta.update({"policy_sha256": sha256_file(f["onnx"]), "stage": stage, "run_kind": kind})
        if balance_brain_dir is not None:
            runner.logger.meta["balance_brain"] = str(Path(balance_brain_dir).name)
            runner.logger.meta["balance_hold_s"] = float(balance_hold_s)
    if runner.role is None:
        raise SystemExit(f"{f['onnx']} is not a UNITE role policy ({contract.n_obs}/{contract.n_action})")
    if runner.role.foreign:
        raise SystemExit(f"refusing a foreign brain: trained for {runner.role.trained_for} (R13/R21)")
    gs = float(gain_scale)
    runner.kp_full = runner.kp_full * prof.kp_scale * gs
    runner.kd_full = runner.kd_full * prof.kd_scale * math.sqrt(gs)
    if active_joints is not None and runner.logger is not None:
        runner.logger.meta["active_joints"] = active_joints
    if gs < 1.0 and runner.logger is not None:
        runner.logger.meta["gain_scale"] = gs
    return itf, runner, stem


def run_stage(a) -> int:
    brain_dir = Path(a.brain_dir)
    stage = a.stage
    prof = STAGE_PROFILES[stage]
    f = G._files(brain_dir)
    card = json.loads(f["card"].read_text(encoding="utf-8"))
    posture = P.brain_posture(brain_dir)
    refusal = posture_refusal(posture, stage)
    if refusal:  # before the gate, before any interface: a posture brain in a standing stage or vice versa
        log.error("refusing: %s", refusal)
        return 5
    command = command_vector(card, a.vx, a.vy, a.wz, prof.commands, posture)
    moves_robot = a.target == "real" and not a.observe and not a.dry_run

    if G.gate_available():  # the laptop: the full R43 gate (posture-aware: verify_policy --require-posture)
        gate = G.stage_verdict(G.status(brain_dir), stage)
    else:  # the robot's Jetson: the ticket the laptop's gate issued for this brain and stage (robot_gate push)
        gate = {**G.ticket_allows(brain_dir, stage), "passed": False}
        gate["allowed"] = gate.pop("ok")
    if moves_robot and not gate["allowed"]:
        log.error("deploy gate: %s is BLOCKED for this brain - %s", stage, "; ".join(gate["why"]))
        log.error("see: python -m RobotControl.tools.robot_gate status %s", brain_dir)
        return 5
    if not gate["allowed"]:
        log.info("deploy gate would block %s on the robot (%s); this run moves no motor", stage, "; ".join(gate["why"]))

    if a.target == "real" and not a.dry_run and a.iface is None:
        from .interfaces.unitree_interface import detect_robot_iface

        a.iface = detect_robot_iface()
        if a.iface is None:
            log.error("no interface with a 192.168.123.x address; pass --iface explicitly")
            return 3
    if moves_robot and not a.yes:
        where = {"supine": "lying flat on its back", "gantry": "on the stand"}.get(stage, prof.scene)
        print(f"REAL ROBOT, stage {stage}: {where}, kp x{prof.kp_scale:g}, {a.duration or prof.duration_s:g} s.")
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
        realistic=a.realistic,
        realtime=not a.no_realtime,
        log_dir=Path(a.log_dir),
        telemetry_lines=a.telemetry_lines,
        active_joints=a.active_joint,
        gain_scale=a.gain_scale,
        balance_brain_dir=a.balance_brain,
        balance_hold_s=a.balance_hold_s,
        blend_s=a.blend_s,
    )
    stop = threading.Event()
    for name in ("SIGINT", "SIGTERM", "SIGHUP", "SIGBREAK"):  # Ctrl-C, pkill, and a dropped ssh session all damp
        if hasattr(signal, name):
            signal.signal(getattr(signal, name), lambda *_: stop.set())
    with itf:
        if moves_robot:
            log.info("moving to the default pose over 3 s (kp x%g), through the safety guard", prof.kp_scale)
        if moves_robot and not runner.ramp_to(runner.hold_full, duration_s=3.0, stop_event=stop):
            runner.shutdown()  # tripped or stopped on the way: damp, save the log, never start the brain
            result = runner.status()
        else:
            result = runner.run(duration_s=a.duration or prof.duration_s, stop_event=stop)
    telemetry = Path(a.log_dir) / f"{stem}.npz"
    summary = {
        "stage": stage,
        "posture": posture,
        "command": [round(float(v), 4) for v in command],
        "target": a.target + (" (observe)" if a.observe else "") + (" (dry-run)" if a.dry_run else ""),
        "steps": result["steps"],
        "seconds": round(float(result["t"]), 2),
        "tripped": bool(result["tripped"]),
        "safety": result["safety"],
        "loop_hz_min": None if result.get("hz_min") is None else round(float(result["hz_min"]), 1),
        "slow_seconds": result.get("slow_seconds", 0),
        "telemetry": str(telemetry) if telemetry.exists() else None,
        "stopped_by_operator": stop.is_set(),
    }
    print(json.dumps(summary, indent=1))

    if not moves_robot:
        return 2 if summary["tripped"] else 0
    log_path = telemetry if telemetry.exists() else None
    if not G.gate_available():  # on the robot: the record lives on the laptop with the gate
        verdict = "--fail" if summary["tripped"] else "--pass|--fail"
        print(f"record on the laptop: scp the log, then robot_gate stage <brain_dir> {stage} {verdict} --log <log>")
        return 2 if summary["tripped"] else 0
    if summary["tripped"]:
        G.record_stage(brain_dir, stage, passed=False, log=log_path, note=f"safety trip: {result['safety']}")
        log.error("stage %s FAILED (safety trip), recorded; back to the twin (step 3 or 4)", stage)
        return 2
    answer = a.record or input(f"Did {stage} pass (y = record pass, n = record fail, enter = record nothing)? ")
    answer = answer.strip().lower()
    if answer in ("y", "pass"):
        try:
            G._print_status(G.record_stage(brain_dir, stage, passed=True, log=log_path, note=a.note))
        except SystemExit as e:  # the first stage passes only with this run's sim_real_diff
            log.error("%s", e)
            log.error(
                "not recorded. Compare the run with the twin and record it in one step: "
                "python -m robotcontrol.tools.bringup_report %s %s --real %s --pass",
                brain_dir, stage, log_path or "<log>",
            )  # fmt: skip
            return 1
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
    ap.add_argument(
        "--realistic",
        action="store_true",
        help="sim: the calibrated twin (sim_calibration.yaml armature, friction, latency, noise)",
    )
    ap.add_argument("--no-realtime", action="store_true", help="sim: as fast as possible")
    ap.add_argument("--log-dir", default=str(LOGS_DIR / "unite_runs"))
    ap.add_argument("--record", choices=["pass", "fail"], help="real: record the outcome without asking")
    ap.add_argument("--note", default="")
    ap.add_argument("--yes", action="store_true", help="real: skip typing the stage name")
    ap.add_argument("--telemetry-lines", action="store_true", help="print @telemetry JSON lines (behaviour service)")
    ap.add_argument(
        "--active-joint",
        action="append",
        default=None,
        help="power only this policy joint; repeat for each active joint (default: all joints)",
    )
    ap.add_argument(
        "--gain-scale",
        type=float,
        default=1.0,
        help="soften stage gains (0.25..1.0; kp*scale, kd*sqrt(scale); default: 1.0)",
    )
    ap.add_argument(
        "--balance-brain",
        type=Path,
        default=None,
        help="optional standing UNITE brain dir for in-process Balance-Hold -> Skill -> Balance-Hold handoff",
    )
    ap.add_argument(
        "--balance-hold-s",
        type=float,
        default=3.0,
        help="seconds to hold standing balance before and after the skill (1..15, default: 3.0)",
    )
    ap.add_argument(
        "--blend-s",
        type=float,
        default=0.25,
        help="cross-fade blend duration between balance and skill targets (0.05..1.0, default: 0.25)",
    )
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
