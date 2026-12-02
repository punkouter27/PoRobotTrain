"""Run one portable UNITE brain through this app's own runtime and simulator, unchanged.

    .venv-train\\Scripts\\python.exe -m robotcontrol.training.unite.play logs/unite/r1_stand_v1/policy.onnx
    ... --realistic          the calibrated twin (sim_calibration.yaml: gearbox armature, friction, latency, noise)
    ... --trace out.npz      record (state, obs, action) for a cross-app replay (PoBasketball streetball.r1_guest)

The path is the deploy path, not the trainer: ``role_interface.for_policy`` checks the sidecar against the
pinned contract and refuses on mismatch (R14), ``RoleInterface`` builds the 131 floats from
``MujocoInterface.get_low_state()``, and the 28 actions go out through ``send_low_cmd`` with the contract
gains. Scene: ``mjcf/scene_ground.xml`` (the walk sandbox's ground twin).

Scenario: stand for ``--seconds`` with a lateral/forward base push every 5 s. A fall is the envelope rule
(pelvis below 0.55 x home height, or tilt past |g_z| < 0.3).
"""

from __future__ import annotations

import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

from ...configs import contract as C
from ...configs.joint_map import JointMap
from ...execution.role_interface import for_policy
from ...interfaces.base_interface import projected_gravity_from_quat
from ...interfaces.mujoco_interface import MujocoInterface

VERIFY = Path(__file__).resolve().parents[4] / "PoPunkouterSoftware" / "docs" / "unite" / "tools" / "verify_policy.py"
PUSHES = ((0.0, 0.5), (0.5, 0.0), (0.0, -0.5), (-0.5, 0.0))  # base velocity kicks, m/s, every 5 s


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


def verify_portable(policy: Path, creature: str) -> dict:
    r = subprocess.run(
        [sys.executable, str(VERIFY), str(policy), "--creature", creature, "--verify-sidecar", "--require-portable"],
        capture_output=True,
        text=True,
    )
    return {"exit": r.returncode, "output": (r.stdout + r.stderr).strip().splitlines()[-6:]}


def run(policy: Path, seconds: float, realistic: bool, trace: Path | None, seed: int = 0) -> dict:
    c = C.load()
    jm = JointMap.load()
    nn = Onnx(policy)
    iface = for_policy(nn, jm, c)  # R14: raises ContractMismatch on a sidecar that does not match
    if iface is None:
        raise SystemExit(f"{policy.name} is not the role interface {c.n_obs}/{c.n_action}")
    sim = MujocoInterface(jm, scene="ground", policy_dt=c.control_dt, realistic=realistic, seed=seed)
    sim.connect()
    sim.reset()
    home_z = float(sim.data.qpos[2])
    steps = int(round(seconds / c.control_dt))
    prev = np.zeros(c.n_action, dtype=np.float32)
    cmd = np.zeros(3)
    falls, fallen, worst_tilt = 0, False, 0.0
    tr = {"q": [], "dq": [], "quat": [], "gyro": [], "prev": [], "t": [], "obs": [], "act": []}
    xy0 = sim.data.qpos[:2].copy()
    for k in range(steps):
        t = k * c.control_dt
        if k > 0 and k % int(round(5.0 / c.control_dt)) == 0:
            dv = PUSHES[(k // int(round(5.0 / c.control_dt)) - 1) % len(PUSHES)]
            sim.data.qvel[0] += dv[0]
            sim.data.qvel[1] += dv[1]
        s = sim.get_low_state()
        obs = iface.build(s, prev, cmd, t).copy()
        a = nn.act(obs)
        if trace is not None and k < 500:
            for key, v in (
                ("q", s.q),
                ("dq", s.dq),
                ("quat", s.imu_quat),
                ("gyro", s.gyro),
                ("prev", prev),
                ("t", t),
                ("obs", obs),
                ("act", a),
            ):
                tr[key].append(np.array(v, dtype=np.float64))
        sim.send_low_cmd(iface.targets(a), iface.kp, iface.kd)
        sim.step()
        prev = a.astype(np.float32)
        g = projected_gravity_from_quat(sim.data.qpos[3:7])
        worst_tilt = max(worst_tilt, float(np.degrees(np.arccos(np.clip(-g[2], -1, 1)))))
        down = sim.data.qpos[2] < 0.55 * home_z or abs(g[2]) < 0.3
        if down and not fallen:
            falls += 1
        fallen = bool(down)
    if trace is not None:
        trace.parent.mkdir(parents=True, exist_ok=True)
        np.savez(trace, joint_names=np.array(jm.names), **{k: np.stack(v) for k, v in tr.items()})
    return {
        "app": "PoRobotTrain",
        "runtime": "execution/role_interface.RoleInterface + interfaces/mujoco_interface.MujocoInterface",
        "scene": sim.scene_path.name + (" (calibrated twin)" if realistic else ""),
        "policy": str(policy),
        "policy_sha256": sha256(policy),
        "trained_for": iface.trained_for,
        "foreign": iface.foreign,
        "seconds": seconds,
        "pushes_mps": [list(p) for p in PUSHES],
        "falls": falls,
        "standing_at_end": not fallen,
        "height_start_end": [round(home_z, 3), round(float(sim.data.qpos[2]), 3)],
        "worst_tilt_deg": round(worst_tilt, 2),
        "drift_m": round(float(np.linalg.norm(sim.data.qpos[:2] - xy0)), 3),
    }


def main():
    ap = argparse.ArgumentParser(description="Run a portable UNITE brain in PoRobotTrain's own runtime")
    ap.add_argument("policy", type=Path)
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--realistic", action="store_true")
    ap.add_argument("--trace", type=Path)
    ap.add_argument("--json", type=Path)
    a = ap.parse_args()
    try:
        res = run(a.policy, a.seconds, a.realistic, a.trace)
    except C.ContractMismatch as e:  # R14/R46: a brain from another contract is refused, never converted
        print(f"REFUSED {a.policy}: {e}", file=sys.stderr)
        return 2
    res["verify_portable"] = verify_portable(a.policy, C.load().creature)
    print(json.dumps(res, indent=2))
    if a.json:
        a.json.parent.mkdir(parents=True, exist_ok=True)
        a.json.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    return 0 if res["falls"] == 0 else 1


if __name__ == "__main__":
    raise SystemExit(main())
