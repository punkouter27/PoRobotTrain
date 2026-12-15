"""Rehearse a finished UNITE brain through the robot's own loop on the calibrated twin: one bring-up stage at a time.

    python -m robotcontrol.tools.rehearse_brain <brain_dir> [--stage free] [--seconds 20] [--json out.json]

<brain_dir> holds policy.onnx + policy.json + policy.training.json (an installed brain, or a run folder). Each stage
the brain's posture allows (standing: gantry, low_gain, supported_floor, free; a posture brain: its posture's stage) runs
through unite_runner: PolicyRunner + SafetyGuard with the stage's gains, on the calibrated twin (sim_calibration.yaml).
On the R1 the guard slows, clips or trips exactly as here, so a brain that leans on the guard is not fit for the robot
even when the twin without the guard looks fine. A stage passes when:

  * the guard never trips (tilt, limits);
  * the guard steps in (joint limit, speed, torque, acceleration) on at most GUARD_MAX_FRAC of the ticks;
  * no joint's torque goes past TORQUE_MAX_FRAC of its motor's rated effort (r1_joint_map.yaml).

Commands: a standing brain gets zero until stage free, where it walks at half its trained top speed if it can walk;
a posture brain runs the middle of its trained command range. This plays a finished brain only: no training, no eval
(AGENTS.md); it never touches the real robot. Used by tests/test_deployed_brains.py and Scripts/accept_brain.ps1.
Prints one JSON line; exit 0 every stage passed, 1 a stage failed, 2 could not run.
"""

from __future__ import annotations

import argparse
import contextlib
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

from ..configs import postures as P
from ..configs.joint_map import JointMap

STAGE_SECONDS = 20.0
GUARD_MAX_FRAC = 0.01  # share of ticks the guard may slow (slew), clip (limit/torque) or flag (acceleration)
TORQUE_MAX_FRAC = 0.8  # measured joint torque / the motor's rated effort (r1_joint_map.yaml)
GUARD_FLAGS = {4: "joint limit clipped", 8: "speed (slew) limited", 16: "torque clipped", 32: "acceleration flagged"}
STANDING_STAGES = ("gantry", "low_gain", "supported_floor", "free")  # docs/unite_r1_robot_path.md step 5


def stages_for(brain_dir: Path) -> list[str]:
    """The bring-up stages this brain may run, in order."""
    posture = P.brain_posture(brain_dir)
    return list(STANDING_STAGES) if posture == P.STANDING else [posture]


def stage_command(brain_dir: Path, stage: str):
    from .. import unite_runner as U

    card = json.loads((brain_dir / "policy.training.json").read_text(encoding="utf-8"))
    posture = P.brain_posture(brain_dir)
    if posture == P.STANDING:  # zero command until stage free; free walks at half its top speed if it can walk
        vx = 0.5 * float(U.skill_command_range(card)["vx"][1]) if stage == "free" else 0.0
        return U.command_vector(card, vx, 0.0, 0.0, U.STAGE_PROFILES[stage].commands, posture)
    r = U.skill_command_range(card)  # a posture skill runs its own command: the middle of its trained range
    mid = [0.5 * (float(r[k][0]) + float(r[k][1])) for k in ("vx", "vy", "wz")]
    return U.command_vector(card, *mid, U.STAGE_PROFILES[stage].commands, posture)


def rehearse_stage(brain_dir: Path, stage: str, seconds: float = STAGE_SECONDS, log_dir: Path | None = None) -> dict:
    """Run one stage; return its measurements and the plain-language problems (empty = passed)."""
    from .. import unite_runner as U

    brain_dir = Path(brain_dir)
    log_dir = Path(log_dir) if log_dir else Path(tempfile.mkdtemp(prefix="rehearse_"))
    cmd = stage_command(brain_dir, stage)
    itf, runner, stem = U.build_runner(brain_dir, stage, "sim", command=cmd, realistic=True, realtime=False,
                                       log_dir=log_dir)  # fmt: skip
    with itf:
        res = runner.run(duration_s=seconds)
    rep = runner.last_report
    out = {"stage": stage, "seconds": seconds, "command": [float(c) for c in cmd], "tripped": bool(res["tripped"]),
           "t": float(res.get("t", 0.0)), "trip_reason": rep.trip_reason if rep else None, "problems": []}  # fmt: skip
    if out["tripped"]:
        out["problems"].append(f"safety trip after {out['t']:.2f}s: {out['trip_reason'] or '?'}")
    z = np.load(log_dir / f"{stem}.npz", allow_pickle=True)
    flags = z["flags"]
    busy = {why: float(np.mean((flags & bit) > 0)) for bit, why in GUARD_FLAGS.items()}
    out["guard"] = {why: round(frac, 4) for why, frac in busy.items()}
    over = {why: f"{frac:.0%}" for why, frac in busy.items() if frac > GUARD_MAX_FRAC}
    if over:
        out["problems"].append(f"the safety guard had to step in on too many ticks (max {GUARD_MAX_FRAC:.0%}): {over}")
    jm = JointMap.load()
    load = np.abs(z["tau"]).max(axis=0) / jm.effort
    j = int(np.argmax(load))
    out["peak_torque_frac"], out["peak_torque_joint"] = round(float(load[j]), 4), jm.names[j]
    if load[j] > TORQUE_MAX_FRAC:
        out["problems"].append(f"{jm.names[j]} reached {load[j]:.0%} of its motor's rated torque")
    out["ok"] = not out["problems"]
    return out


def rehearse(brain_dir: Path, stages: list[str] | None = None, seconds: float = STAGE_SECONDS) -> dict:
    """Every stage (or the given ones) of one brain: {"ok", "stages": {stage: result}}."""
    brain_dir = Path(brain_dir)
    results = {s: rehearse_stage(brain_dir, s, seconds) for s in (stages or stages_for(brain_dir))}
    return {"brain": str(brain_dir), "ok": all(r["ok"] for r in results.values()), "stages": results}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="rehearse_brain", description=__doc__.split("\n\n")[0])
    ap.add_argument("brain_dir", type=Path)
    ap.add_argument("--stage", action="append", help="only this stage (repeatable); default every allowed stage")
    ap.add_argument("--seconds", type=float, default=STAGE_SECONDS)
    ap.add_argument("--json", type=Path, help="also write the result here")
    a = ap.parse_args(argv)
    try:
        if not (a.brain_dir / "policy.training.json").is_file():
            raise FileNotFoundError(f"{a.brain_dir} has no policy.training.json")
        allowed = stages_for(a.brain_dir)
        bad = [s for s in (a.stage or []) if s not in allowed]
        if bad:
            raise ValueError(f"stage {bad} is not one this brain may run ({allowed})")
        with contextlib.redirect_stdout(sys.stderr):  # the runner's progress lines; stdout is the one JSON line
            result = rehearse(a.brain_dir, a.stage, a.seconds)
    except Exception as e:  # noqa: BLE001 - one JSON verdict line for callers, whatever went wrong
        print(json.dumps({"brain": str(a.brain_dir), "ok": False, "error": f"{type(e).__name__}: {e}"}))
        return 2
    text = json.dumps(result)
    if a.json:
        a.json.write_text(text, encoding="utf-8")
    print(text)
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
