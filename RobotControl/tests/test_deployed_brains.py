"""Every deployed UNITE brain (unite/brains/, written by PoPunkouterSoftware brains.py deploy-model) on the virtual R1.

Three layers, each closer to the physical robot:
1. unite_play.BrainPlayer on the ideal and the calibrated twin (sim_calibration.yaml: armature, friction, latency,
   noise): loads through role_interface.for_policy (R14), stays up, inside joint limits, does its skill.
2. unite_runner rehearsals of every bring-up stage the brain's posture allows, on the calibrated twin, through the
   robot's own loop: PolicyRunner + SafetyGuard with the stage's gains. On the R1 the guard slows, clips or trips
   exactly as here, so a brain that leans on the guard (too fast, too much torque) is not fit for the robot even if
   the twin without the guard looks fine.
3. Physical margins from that run's telemetry: no trip, the guard barely touches the commands, motor torque well
   under each motor's rated effort.
Never touches the real robot: that stays behind tools/robot_gate.py with an operator present."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import numpy as np
import pytest

from robotcontrol.configs import postures as P
from robotcontrol.tools import rehearse_brain as R

pytestmark = pytest.mark.integration  # MuJoCo, physics

ROOT = Path(__file__).resolve().parents[2]
UNITE = ROOT / "unite"
DEPLOYED = json.loads((UNITE / "deployed.json").read_text(encoding="utf-8"))
CREATURE = "unitree_r1_a5"
BRAINS = sorted(DEPLOYED["models"][CREATURE]["brains"])

SECONDS = 10.0  # long enough for a full skill cycle and one base push on a standing brain
PUSH_AT_S = 5.0
PUSH_MPS = (0.0, 0.5)  # the first of unite_play.PUSHES
LIMIT_TOL_RAD = 0.02  # joint position past its hard limit (r1_joint_map.yaml)
TRACK_MAX_RAD = 0.35  # posture skill tracking RMS; deployed brains measured 0.01-0.23 on 2026-12-14
MOVE_MIN_RAD = 0.1  # a moving skill must actually move some joint this far (a *_hold skill is exempt)


# robot-runner rehearsals (layer 2-3): tools/rehearse_brain.py, shared with Scripts/accept_brain.ps1 so the
# pipeline accepts a brain on exactly the margins this test holds the deployed ones to.
# Standing brains with tier != robot (robot_ready=False, R43) are sim-only and already refused by robot_gate.py on
# physical hardware; they are still verified on the ideal twin below, while posture brains and robot-ready standing
# brains are held to the full calibrated-twin and physical SafetyGuard margins here.
def _is_robot_ready_or_posture(name: str) -> bool:
    brain_dir = UNITE / "brains" / name
    if P.brain_posture(brain_dir) != P.STANDING:
        return True
    sidecar = json.loads((brain_dir / "policy.json").read_text(encoding="utf-8"))
    return bool(sidecar.get("robot_ready"))


REHEARSALS = [
    (name, stage)
    for name in BRAINS
    if _is_robot_ready_or_posture(name)
    for stage in R.stages_for(UNITE / "brains" / name)
]


def _sha256(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def check_the_deployed_files_are_all_there_and_unchanged():
    folders = sorted(p.name for p in (UNITE / "brains").iterdir() if p.is_dir())
    assert folders == BRAINS, "unite/brains/ differs from deployed.json"
    for name in BRAINS:
        for f in ("policy.onnx", "policy.json"):
            assert (UNITE / "brains" / name / f).is_file(), f"{name}/{f} missing"
    for name, sha in DEPLOYED["data"].items():
        assert _sha256(UNITE / "data" / name) == sha, f"unite/data/{name} edited since deploy"
    model = UNITE / "models" / CREATURE
    manifest = json.loads((model / "model.json").read_text(encoding="utf-8"))
    assert manifest["model_sha256"] == DEPLOYED["models"][CREATURE]["model_sha256"]
    changed = [f["path"] for f in manifest["files"] if _sha256(model / f["path"]) != f["sha256"]]
    assert not changed, f"model files edited since deploy: {changed}"


@pytest.mark.parametrize("realistic", [False, True])
@pytest.mark.parametrize("name", BRAINS)
def check_the_brain_plays_on_the_twin_without_falling(name, realistic):
    from robotcontrol.execution.unite_play import BrainPlayer

    if realistic and not _is_robot_ready_or_posture(name):
        return  # sim-only standing brain (robot_ready=False, R43): ideal-twin check still runs above
    pl = BrainPlayer(UNITE / "brains" / name / "policy.onnx", realistic=realistic)  # raises on a contract mismatch
    try:
        standing = pl.posture == P.STANDING and pl.scene == "ground"
        steps, push = int(round(SECONDS / pl.dt)), int(round(PUSH_AT_S / pl.dt))
        lo, hi = pl.jm.limits_lo, pl.jm.limits_hi
        qs, ends = [], []
        for k in range(steps):
            if standing and k == push:
                pl.sim.data.qvel[0] += PUSH_MPS[0]
                pl.sim.data.qvel[1] += PUSH_MPS[1]
            r = pl.step()
            assert np.all(np.isfinite(r["action"])), f"non-finite action at t={pl.t:.2f}s"
            if r["new_end"]:
                ends.append(f"t={pl.t:.2f}s {r['ended']}")
            qs.append(pl.sim.data.qpos[pl.sim._qpos_adr].copy())
        assert not ends, f"{pl.posture} brain ended: {ends}"
        q = np.array(qs)
        over = float(np.max(np.maximum(lo - q, q - hi)))
        assert over <= LIMIT_TOL_RAD, f"a joint went {over:.3f} rad past its limit"
        if pl.skill and pl.posture != P.STANDING:
            assert pl.track_rms() is not None and pl.track_rms() <= TRACK_MAX_RAD, (
                f"{pl.skill} tracks its reference at {pl.track_rms()} rad RMS (max {TRACK_MAX_RAD})"
            )
            if "hold" not in pl.skill:
                settled = q[int(round(1.0 / pl.dt)) :]
                moved = float(np.max(settled.max(0) - settled.min(0)))
                assert moved >= MOVE_MIN_RAD, f"{pl.skill} barely moves ({moved:.3f} rad)"
    finally:
        pl.close()


@pytest.mark.parametrize("realistic", [False, True])
@pytest.mark.parametrize("name", BRAINS)
def check_a_walking_brain_walks_forward_when_told_to(name, realistic):
    from robotcontrol.execution.unite_play import BrainPlayer

    if not _is_robot_ready_or_posture(name):
        return  # sim-only standing brain (robot_ready=False, R43): walk-distance gate applies to robot-tier brains
    pl = BrainPlayer(UNITE / "brains" / name / "policy.onnx", realistic=realistic)
    try:
        vx_hi = float(pl.ranges["vx"][1])
        if pl.posture != P.STANDING or vx_hi <= 0.0:
            return  # not a walking brain
        cmd = pl.set_command([0.5 * vx_hi, 0.0, 0.0])
        x0 = float(pl.sim.data.qpos[0])
        for _ in range(int(round(SECONDS / pl.dt))):
            pl.step()
        assert not pl.down, "fell while walking"
        forward = float(pl.sim.data.qpos[0]) - x0
        assert forward >= 0.5 * cmd[0] * SECONDS, f"walked {forward:.2f} m forward for {cmd[0]} m/s over {SECONDS}s"
    finally:
        pl.close()


@pytest.mark.parametrize("name,stage", REHEARSALS)
def check_the_robot_runner_rehearses_the_stage_within_physical_margins(name, stage, tmp_path):
    r = R.rehearse_stage(UNITE / "brains" / name, stage, log_dir=tmp_path)
    assert r["ok"], "; ".join(r["problems"])


def test_deployed_brains(checks):
    """The deployed files are intact; every brain plays on the ideal and calibrated twin and rehearses each of its
    bring-up stages through the robot's own runner and safety guard within physical margins (no real robot)."""
    checks(
        check_the_deployed_files_are_all_there_and_unchanged,
        check_the_brain_plays_on_the_twin_without_falling,
        check_a_walking_brain_walks_forward_when_told_to,
        check_the_robot_runner_rehearses_the_stage_within_physical_margins,
    )
