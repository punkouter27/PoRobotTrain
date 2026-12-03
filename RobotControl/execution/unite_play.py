"""Run one UNITE brain through this app's own runtime and simulator, unchanged.

    .venv\\Scripts\\python.exe -m RobotControl.execution.unite_play <brain>/policy.onnx
    ... --realistic          the calibrated twin (sim_calibration.yaml: gearbox armature, friction, latency, noise)
    ... --trace out.npz      record (state, obs, action) for a cross-app replay (PoBasketball streetball.r1_guest)
    ... --scene supine       stand | ground | gantry | supine (default: the brain's own posture)
    ... --command 0.25 0.8 0 a posture skill's command (default: the middle of its trained range)

The path is the deploy path, not the trainer: ``role_interface.for_policy`` checks the sidecar against the
pinned contract and refuses on mismatch (R14), ``RoleInterface`` builds the 131 floats from
``MujocoInterface.get_low_state()``, and the 28 actions go out through ``send_low_cmd`` with the contract
gains.

A standing brain stands on flat ground (``mjcf/scene_ground.xml``) for ``--seconds`` with a lateral/forward base push
every 5 s; a fall is the envelope rule (pelvis below 0.55 x home height, or tilt past |g_z| < 0.3).

A posture brain (UNITE v3.2, R49-R50; its sidecar says ``posture``) starts the way postures.json describes - gantry:
the pelvis welded 0.15 m above the standing keyframe, feet in the air; supine: lying flat on the back, settled - and
gets the skill's command in the three command floats and the skill's cycle clock in the gait-phase slot
(``configs.postures.PostureClock``). No pushes; an "end" is the posture's termination (pulled off the anchor, rolled
or sat up). Its load check is ``verify_policy.py --verify-sidecar --require-posture <posture>``.

``BrainPlayer`` is the step-by-step player the behaviour service uses for the in-app 3D viewer.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import subprocess
import sys
from pathlib import Path
from typing import Dict, Optional, Sequence

import numpy as np

from ..configs import contract as C
from ..configs import postures as P
from ..configs.joint_map import JointMap
from ..interfaces.base_interface import projected_gravity_from_quat
from ..interfaces.mujoco_interface import MujocoInterface
from .role_interface import DEFAULT_GAIT_PERIOD_S, for_policy

VERIFY = Path(__file__).resolve().parents[3] / "PoPunkouterSoftware" / "docs" / "unite" / "tools" / "verify_policy.py"
PUSHES = ((0.0, 0.5), (0.5, 0.0), (0.0, -0.5), (-0.5, 0.0))  # base velocity kicks, m/s, every 5 s
SCENES = ("stand", "ground", "gantry", "supine")
DEFAULT_SCENE = {P.STANDING: "ground", "gantry": "gantry", "supine": "supine"}


class Onnx:
    def __init__(self, path: Path):
        import onnxruntime as ort

        self.path = str(path)
        self.session = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        self.num_obs = int(self.session.get_inputs()[0].shape[-1])
        self.num_actions = int(self.session.get_outputs()[0].shape[-1])

    def act(self, obs):
        return self.session.run(None, {self.input_name: np.asarray(obs, np.float32).reshape(1, -1)})[0].reshape(-1)


def sha256(p: Path) -> str:
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def _read_json(p: Path) -> dict:
    try:
        return json.loads(Path(p).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}


def verify_flag(posture: str) -> list:
    """The load check for this brain: portable for a standing brain, posture-portable for a posture brain (R50)."""
    return ["--require-portable"] if posture == P.STANDING else ["--require-posture", posture]


def verify_portable(policy: Path, creature: str, posture: str = P.STANDING) -> dict:
    if not VERIFY.is_file():
        return {"exit": 2, "output": [f"{VERIFY} is absent (no PoPunkouterSoftware next to this repo)"]}
    r = subprocess.run(
        [sys.executable, str(VERIFY), str(policy), "--creature", creature, "--verify-sidecar", *verify_flag(posture)],
        capture_output=True,
        text=True,
    )
    return {"exit": r.returncode, "output": (r.stdout + r.stderr).strip().splitlines()[-6:], "posture": posture}


def default_command(ranges: Dict[str, Sequence[float]]) -> np.ndarray:
    """A posture skill's default command: the middle of each trained range (a still skill stays at zero)."""
    return np.array([0.5 * (float(ranges[k][0]) + float(ranges[k][1])) for k in ("vx", "vy", "wz")])


class BrainPlayer:
    """One UNITE brain on the MuJoCo twin, one 50 Hz control tick per :meth:`step`. Display/acceptance only."""

    def __init__(
        self,
        policy: Path,
        scene: str = "auto",
        realistic: bool = False,
        seed: int = 0,
        command: Optional[Sequence[float]] = None,
    ):
        self.policy = Path(policy)
        self.contract = C.load()
        self.jm = JointMap.load()
        self.nn = Onnx(self.policy)
        self.iface = for_policy(self.nn, self.jm, self.contract)  # R14: ContractMismatch on a mismatching sidecar
        if self.iface is None:
            raise SystemExit(
                f"{self.policy.name} is not the role interface {self.contract.n_obs}/{self.contract.n_action}"
            )
        self.sidecar = _read_json(self.policy.with_suffix(".json"))
        card_name = self.sidecar.get("training_card") or (self.policy.stem + ".training.json")
        self.card = _read_json(self.policy.parent / card_name)
        self.posture = P.posture_of_sidecar(self.sidecar)
        if self.posture == P.STANDING:
            self.posture = P.posture_of_card(self.card) if self.card else P.STANDING
        self.skill = self.sidecar.get("skill") or (self.card.get("skill") or {}).get("name")
        self.ranges = P.command_ranges(self.card) if self.card else {k: (0.0, 0.0) for k in ("vx", "vy", "wz")}
        self.scene = DEFAULT_SCENE[self.posture] if scene in (None, "", "auto") else scene
        if self.scene not in SCENES:
            raise ValueError(f"scene must be one of {', '.join(SCENES)} (or auto), got {scene!r}")
        self.sim = MujocoInterface(self.jm, scene=self.scene, policy_dt=self.contract.control_dt, realistic=realistic,
                                   seed=seed)  # fmt: skip
        self.sim.connect()
        self.dt = float(self.contract.control_dt)
        self.clock = P.PostureClock() if self.posture != P.STANDING else None
        self.command = np.zeros(3)
        self.set_command(default_command(self.ranges) if command is None and self.clock is not None else command)
        self.role_joint = {j.get("role"): self.jm.index_of(j["name"]) for j in self.contract.joints
                           if j.get("role") and j["name"] in self.jm.names}  # fmt: skip
        self.reset()

    # ------------------------------------------------------------------ control
    def reset(self) -> None:
        self.sim.reset()
        self.home_z = float(self.sim.data.qpos[2])
        self.xy0 = self.sim.data.qpos[:2].copy()
        self.prev = np.zeros(self.contract.n_action, dtype=np.float32)
        self.t = 0.0
        self.steps = 0
        self.down = False
        self.worst_tilt = 0.0
        self.trk_sum, self.trk_n = 0.0, 0
        if self.clock is not None:
            self.clock.phase = 0.0

    def clamp(self, command: Optional[Sequence[float]]) -> np.ndarray:
        """Inside the brain's trained command range, float by float (a stand brain only ever saw zero)."""
        c = np.zeros(3) if command is None else np.asarray(command, dtype=np.float64).reshape(3)
        lo = np.array([self.ranges[k][0] for k in ("vx", "vy", "wz")])
        hi = np.array([self.ranges[k][1] for k in ("vx", "vy", "wz")])
        return np.clip(c, lo, hi)

    def set_command(self, command: Optional[Sequence[float]]) -> np.ndarray:
        self.command = self.clamp(command)
        if self.clock is not None:
            self.clock.request(self.command)
        return self.command

    def ended(self) -> Optional[str]:
        """This tick's end condition: the standing fall rule, or the posture's termination; the stand never ends."""
        q = self.sim.data.qpos
        if self.posture == P.STANDING and self.scene == "ground":
            g = projected_gravity_from_quat(q[3:7])
            if q[2] < 0.55 * self.home_z or abs(g[2]) < 0.3:
                return "fell (pelvis low or tilted past |g_z| < 0.3)"
            return None
        if self.scene in ("gantry", "supine"):
            return P.ended(self.scene, q[3:7], self.sim.up_body, self.sim.anchor_drift())
        return None

    def step(self) -> dict:
        s = self.sim.get_low_state()
        if self.clock is not None:
            cmd, t_obs, period = self.clock.latched, self.clock.phase, 1.0
        else:
            cmd, t_obs, period = self.command, self.t, DEFAULT_GAIT_PERIOD_S
        obs = self.iface.build(s, self.prev, cmd, t_obs, gait_period_s=period).copy()
        a = self.nn.act(obs)
        self.sim.send_low_cmd(self.iface.targets(a), self.iface.kp, self.iface.kd)
        self.sim.step()
        self.prev = a.astype(np.float32)
        if self.clock is not None:
            self.clock.advance(self.dt)
            self._track(cmd)
        self.t += self.dt
        self.steps += 1
        g = projected_gravity_from_quat(self.sim.data.qpos[3:7])
        self.worst_tilt = max(self.worst_tilt, float(np.degrees(np.arccos(np.clip(-g[2], -1, 1)))))
        why = self.ended()
        new_end = why is not None and not self.down
        self.down = why is not None
        return {"state": s, "obs": obs, "action": a, "ended": why, "new_end": new_end}

    def _track(self, cmd) -> None:
        if not self.skill or self.t < 1.0:  # settle first, like the posture eval
            return
        ref = P.reference_delta(self.skill, self.clock.phase, cmd)
        roles = list(ref) or [r for r in self.role_joint]
        errs = []
        for r in roles:
            j = self.role_joint.get(r)
            if j is None:
                continue
            want = float(self.iface.action.q_default[j]) + ref.get(r, 0.0)
            errs.append((float(self.sim.data.qpos[self.sim._qpos_adr[j]]) - want) ** 2)
        if errs:
            self.trk_sum += float(np.mean(errs))
            self.trk_n += 1

    # ------------------------------------------------------------------ readout
    def state(self) -> dict:
        pos, quat = self.sim.base_pose()
        return {
            "t": round(self.t, 3),
            "q": [round(float(v), 4) for v in self.sim.data.qpos[self.sim._qpos_adr]],
            "base": {"pos": [round(float(v), 4) for v in pos], "quat": [round(float(v), 5) for v in quat]},
            "command": [round(float(v), 4) for v in (self.clock.latched if self.clock is not None else self.command)],
            "requested": [round(float(v), 4) for v in self.command],
            "phase": None if self.clock is None else round(self.clock.phase, 4),
            "posture": self.posture,
            "scene": self.scene,
            "ended": self.down,
            "track_rms_rad": self.track_rms(),
        }

    def track_rms(self) -> Optional[float]:
        return round(math.sqrt(self.trk_sum / self.trk_n), 4) if self.trk_n else None

    def close(self) -> None:
        self.sim.close()


def run(
    policy: Path,
    seconds: float,
    realistic: bool,
    trace: Optional[Path],
    seed: int = 0,
    scene: str = "auto",
    command: Optional[Sequence[float]] = None,
) -> dict:
    pl = BrainPlayer(policy, scene=scene, realistic=realistic, seed=seed, command=command)
    c = pl.contract
    steps = int(round(seconds / c.control_dt))
    push_every = int(round(5.0 / c.control_dt))
    pushes = pl.posture == P.STANDING and pl.scene == "ground"
    ends, reasons = 0, []
    tr = {"q": [], "dq": [], "quat": [], "gyro": [], "prev": [], "t": [], "obs": [], "act": []}
    for k in range(steps):
        if pushes and k > 0 and k % push_every == 0:
            dv = PUSHES[(k // push_every - 1) % len(PUSHES)]
            pl.sim.data.qvel[0] += dv[0]
            pl.sim.data.qvel[1] += dv[1]
        prev = pl.prev.copy()
        r = pl.step()
        if trace is not None and k < 500:
            s = r["state"]
            for key, v in (("q", s.q), ("dq", s.dq), ("quat", s.imu_quat), ("gyro", s.gyro), ("prev", prev),
                           ("t", k * c.control_dt), ("obs", r["obs"]), ("act", r["action"])):  # fmt: skip
                tr[key].append(np.array(v, dtype=np.float64))
        if r["new_end"]:
            ends += 1
            reasons.append(r["ended"])
    if trace is not None:
        trace.parent.mkdir(parents=True, exist_ok=True)
        np.savez(trace, joint_names=np.array(pl.jm.names), **{k: np.stack(v) for k, v in tr.items()})
    res = {
        "app": "PoRobotTrain",
        "runtime": "execution/role_interface.RoleInterface + interfaces/mujoco_interface.MujocoInterface",
        "scene": pl.sim.scene_path.name
        + ("" if pl.scene in ("stand", "ground") else f" ({pl.scene} posture)")
        + (" (calibrated twin)" if realistic else ""),
        "policy": str(policy),
        "policy_sha256": sha256(policy),
        "trained_for": pl.iface.trained_for,
        "foreign": pl.iface.foreign,
        "posture": pl.posture,
        "skill": pl.skill,
        "seconds": seconds,
        "pushes_mps": [list(p) for p in PUSHES] if pushes else [],
        "command": [round(float(v), 4) for v in pl.command],
        "falls": ends,
        "end_reasons": reasons[:5],
        "standing_at_end": not pl.down,
        "height_start_end": [round(pl.home_z, 3), round(float(pl.sim.data.qpos[2]), 3)],
        "worst_tilt_deg": round(pl.worst_tilt, 2),
        "drift_m": round(float(np.linalg.norm(pl.sim.data.qpos[:2] - pl.xy0)), 3),
        "track_rms_rad": pl.track_rms(),
    }
    pl.close()
    return res


def main():
    ap = argparse.ArgumentParser(description="Run a UNITE brain in PoRobotTrain's own runtime")
    ap.add_argument("policy", type=Path)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--realistic", action="store_true")
    ap.add_argument("--trace", type=Path)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--scene", default="auto", choices=["auto", *SCENES])
    ap.add_argument("--command", type=float, nargs=3, default=None, metavar=("VX", "VY", "WZ"))
    ap.add_argument("--require-posture", choices=list(P.SAFE_POSTURES), default=None,
                    help="refuse unless the brain is a posture brain of this posture (accept_brain.ps1)")  # fmt: skip
    a = ap.parse_args()
    try:
        res = run(a.policy, a.seconds, a.realistic, a.trace, scene=a.scene, command=a.command)
    except C.ContractMismatch as e:  # R14/R46: a brain from another contract is refused, never converted
        print(f"REFUSED {a.policy}: {e}", file=sys.stderr)
        return 2
    want = a.require_posture or P.STANDING
    if res["posture"] != want and (a.require_posture or res["posture"] != P.STANDING):
        print(f"REFUSED {a.policy}: brain is for the {res['posture']} posture, the check asked for {want} (R50)",
              file=sys.stderr)  # fmt: skip
        return 2
    res["verify_portable"] = verify_portable(a.policy, C.load().creature, res["posture"])
    print(json.dumps(res, indent=2))
    if a.json:
        a.json.parent.mkdir(parents=True, exist_ok=True)
        a.json.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    return 0 if res["falls"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
