"""UNITE postures (UNITE v3.2, RULES.md R49-R51) as PoRobotTrain sees them: this repo's own code, reading the numbers
from ``../PoPunkouterSoftware/docs/unite/postures.json`` (data only; repos share no code, nothing is imported).

A posture is the situation a skill was trained and certified in:

* ``standing`` - every pre-v3.2 brain: free base on the floor (the R43 bring-up stages).
* ``gantry``   - pelvis held ``hang_clearance_m`` (0.18 m, the real stand: feet ~7 in off the floor) above the standing keyframe by a weld (compliance
                 ``weld_solref``), feet in the air. On the real R1: the test stand.
* ``supine``   - lying flat on the back: the standing keyframe turned -90 deg about the body y axis (chest up),
                 lowered until its lowest collision geom is ``drop_clearance_m`` above the floor, then settled for
                 ``settle_s`` with the joints held at their defaults.

A posture brain keeps the 131/28 interface: the three command floats carry the skill's own command (never a base
velocity; ``skills.<id>.command.meaning``) and the gait-phase slot carries the skill's cycle clock: the phase advances
at ``cmd[0]`` Hz while the command norm is >= 0.1, sits at 0 while still, and a new command is latched only when the
phase wraps (or while still), so the reference never jumps. :class:`PostureClock` is that clock.

On the robot's Jetson postures.json is absent: everything a runner needs there (posture name, command ranges, limits)
comes from the brain's own sidecar and card, which travel with it (:func:`posture_of_sidecar`, :func:`limits_of_card`).
"""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .. import PROJECT_ROOT

POSTURES_JSON = PROJECT_ROOT.parent / "PoPunkouterSoftware" / "docs" / "unite" / "postures.json"
STANDING = "standing"
POSTURES = (STANDING, "gantry", "supine")
SAFE_POSTURES = ("gantry", "supine")
ACTIVE_CMD_NORM = 0.1  # role_obs: the gait clock reads 0 below this command norm ("still")
PLATEAU_RAMP = 0.25  # postures.json profiles.plateau
GANTRY_ANCHOR = "unite_gantry"
# what the twin falls back to when postures.json is not next to this repo (the values of posture_version 1)
FALLBACK = {
    "gantry": {"hang_clearance_m": 0.18, "weld_solref": [0.03, 1.0], "termination": {"anchor_drift_max_m": 0.05}},
    "supine": {"drop_clearance_m": 0.02, "settle_s": 1.5, "termination": {"up_min": 0.5}},
}


def load(path: Optional[Path] = None) -> Optional[dict]:
    """postures.json, or None when PoPunkouterSoftware is not beside this repo (the robot's Jetson)."""
    p = Path(path) if path is not None else POSTURES_JSON
    try:
        return json.loads(p.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None


def posture_def(name: str, defs: Optional[dict] = None) -> dict:
    defs = defs if defs is not None else load()
    if name not in POSTURES:
        raise ValueError(f"unknown posture {name!r}; known: {', '.join(POSTURES)}")
    if defs and name in (defs.get("postures") or {}):
        return dict(defs["postures"][name])
    return dict(FALLBACK.get(name, {}))


def skill_def(skill: Optional[str], defs: Optional[dict] = None) -> Optional[dict]:
    defs = defs if defs is not None else load()
    if not skill or not defs:
        return None
    return (defs.get("skills") or {}).get(skill)


def posture_skills(defs: Optional[dict] = None) -> Dict[str, dict]:
    defs = defs if defs is not None else load()
    return dict((defs or {}).get("skills") or {})


def posture_of_card(card: dict, defs: Optional[dict] = None) -> str:
    """The card's posture block (R50) first, then postures.json's skill table, else standing."""
    block = card.get("posture")
    if isinstance(block, dict) and block.get("name"):
        return str(block["name"])
    if isinstance(block, str) and block:
        return block
    skill = (card.get("skill") or {}).get("name") if isinstance(card.get("skill"), dict) else card.get("skill")
    sd = skill_def(skill, defs)
    return str(sd["posture"]) if sd else STANDING


def posture_of_sidecar(sc: dict) -> str:
    """verify_policy.py writes ``posture`` into a posture brain's sidecar; a standing brain has none."""
    return str(sc.get("posture") or STANDING)


def brain_posture(brain_dir: Path) -> str:
    """The posture of an installed brain folder (sidecar first, card second); works without postures.json."""
    d = Path(brain_dir)
    for name, fn in (("policy.json", posture_of_sidecar), ("policy.training.json", posture_of_card)):
        try:
            doc = json.loads((d / name).read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        p = fn(doc)
        if p != STANDING:
            return p
    return STANDING


def command_ranges(card: dict, defs: Optional[dict] = None) -> Dict[str, Tuple[float, float]]:
    """The trained command range per float: the card's ``skill.command_ranges``, else postures.json's skill command."""
    rng = ((card.get("skill") or {}) if isinstance(card.get("skill"), dict) else {}).get("command_ranges") or {}
    if not rng:
        sd = skill_def((card.get("skill") or {}).get("name") if isinstance(card.get("skill"), dict) else None, defs)
        rng = {k: (sd or {}).get("command", {}).get(k, (0.0, 0.0)) for k in ("vx", "vy", "wz")}
    return {k: (float(rng.get(k, (0.0, 0.0))[0]), float(rng.get(k, (0.0, 0.0))[1])) for k in ("vx", "vy", "wz")}


def limits_of_card(card: dict, defs: Optional[dict] = None) -> Optional[dict]:
    """A posture skill's speed / torque caps (max_joint_speed_rad_s, max_torque_frac): the card's posture block
    (R50 puts them there so a robot-side runner can enforce them), else postures.json; None for a standing brain."""
    block = card.get("posture")
    if isinstance(block, dict) and isinstance(block.get("limits"), dict):
        return {k: float(v) for k, v in block["limits"].items()}
    sd = skill_def((card.get("skill") or {}).get("name") if isinstance(card.get("skill"), dict) else None, defs)
    return {k: float(v) for k, v in sd["limits"].items()} if sd and sd.get("limits") else None


def command_meaning(card: dict, defs: Optional[dict] = None) -> Dict[str, str]:
    block = card.get("posture")
    if isinstance(block, dict) and isinstance(block.get("command_meaning"), dict):
        return dict(block["command_meaning"])
    sd = skill_def((card.get("skill") or {}).get("name") if isinstance(card.get("skill"), dict) else None, defs)
    return dict(((sd or {}).get("command") or {}).get("meaning") or {})


# ---------------------------------------------------------------------------------------------------- the clock
def cmd_active(cmd: Sequence[float]) -> bool:
    c = np.asarray(cmd, dtype=np.float64).reshape(-1)
    return float(np.linalg.norm(c)) >= ACTIVE_CMD_NORM


class PostureClock:
    """The posture skill clock (postures.json R49): phase advances at cmd[0] Hz while the latched command is active,
    sits at 0 while still; a requested command is latched only at a cycle boundary (phase wrap) or while still."""

    def __init__(self, command: Sequence[float] = (0.0, 0.0, 0.0)):
        self.phase = 0.0
        self.latched = np.asarray(command, dtype=np.float64).reshape(3).copy()
        self.requested = self.latched.copy()

    def request(self, command: Sequence[float]) -> None:
        self.requested = np.asarray(command, dtype=np.float64).reshape(3).copy()
        if not cmd_active(self.latched):  # still: take it at once (the reference sits at rest)
            self.latched = self.requested.copy()

    def advance(self, dt: float) -> bool:
        """One control tick; returns True when the phase wrapped (and the requested command was latched)."""
        if not cmd_active(self.latched):
            self.phase = 0.0
            self.latched = self.requested.copy()
            return False
        new = self.phase + float(dt) * float(self.latched[0])
        wrapped = new >= 1.0
        self.phase = new - 1.0 if wrapped else new
        if wrapped:
            self.latched = self.requested.copy()
            if not cmd_active(self.latched):
                self.phase = 0.0
        return wrapped


# ---------------------------------------------------------------------------------------------------- reference
def profile(name: str, u: float) -> float:
    """postures.json profiles: every one is 0 at u = 0 and u = 1."""
    if name == "bump":
        return 0.5 * (1.0 - math.cos(2.0 * math.pi * u))
    if name == "sine":
        return math.sin(2.0 * math.pi * u)
    if name == "wave2":
        return math.sin(4.0 * math.pi * u)
    if name == "plateau":
        r = PLATEAU_RAMP
        if u < r:
            return 0.5 * (1.0 - math.cos(math.pi * u / r))
        if u > 1.0 - r:
            return 0.5 * (1.0 - math.cos(math.pi * (1.0 - u) / r))
        return 1.0
    raise ValueError(f"unknown motion profile {name!r}")


def reference_delta(skill: str, phase: float, cmd: Sequence[float], defs: Optional[dict] = None) -> Dict[str, float]:
    """The skill's reference joint offsets from the rest pose, by role name (e.g. ``hip_pitch_l``), at this phase and
    command (postures.json ``motion``: variants selected by a command float, amplitude scaled by another)."""
    sd = skill_def(skill, defs)
    if sd is None:
        return {}
    mo = sd["motion"]
    c = [float(x) for x in cmd]
    amp = min(max(c[int(mo["amplitude_from"])], 0.0), 1.0) if mo.get("amplitude_from") is not None else 1.0
    out: Dict[str, float] = {}
    for v in mo["variants"]:
        w = v.get("when")
        if w is not None and not (float(w["min"]) <= c[int(w["cmd"])] < float(w["max"])):
            continue
        for role, parts in v["terms"].items():
            for prof, a, u0, u1 in parts:
                u = min(max((phase - float(u0)) / (float(u1) - float(u0)), 0.0), 1.0)
                out[role] = out.get(role, 0.0) + amp * float(a) * profile(prof, u)
    return out


def moving_roles(skill: str, defs: Optional[dict] = None) -> List[str]:
    sd = skill_def(skill, defs)
    if sd is None:
        return []
    return sorted({r for v in sd["motion"]["variants"] for r in v["terms"]})


# ---------------------------------------------------------------------------------------------------- start poses
def quat_mul(a: Sequence[float], b: Sequence[float]) -> List[float]:
    w1, x1, y1, z1 = (float(v) for v in a)
    w2, x2, y2, z2 = (float(v) for v in b)
    return [
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
    ]


SUPINE_TURN = [math.cos(-0.25 * math.pi), 0.0, math.sin(-0.25 * math.pi), 0.0]  # -90 deg about the body y axis


def add_gantry(spec, root_body: str = "pelvis", solref: Optional[Sequence[float]] = None) -> None:
    """The gantry's model change (postures.json gantry._base): a mocap anchor and a weld holding the root body to it;
    the anchor is placed at the root's start pose by :func:`place_anchor`."""
    import mujoco

    sr = list(solref if solref is not None else posture_def("gantry")["weld_solref"])
    spec.worldbody.add_body(name=GANTRY_ANCHOR, mocap=True, pos=[0.0, 0.0, 1.0])
    eq = spec.add_equality()
    eq.name = "unite_gantry_weld"
    eq.type = mujoco.mjtEq.mjEQ_WELD
    eq.objtype = mujoco.mjtObj.mjOBJ_BODY
    eq.name1 = GANTRY_ANCHOR
    eq.name2 = root_body
    eq.data = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]
    eq.solref = [float(x) for x in sr]


def anchor_mocap_id(m) -> int:
    import mujoco

    bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, GANTRY_ANCHOR)
    return int(m.body_mocapid[bid]) if bid >= 0 else -1


def place_anchor(m, d) -> None:
    mid = anchor_mocap_id(m)
    if mid >= 0:
        d.mocap_pos[mid] = d.qpos[0:3]
        d.mocap_quat[mid] = d.qpos[3:7]


def lowest_collision_z(m, d) -> float:
    """The lowest point of the robot's collision geoms (world AABB of each), floor and mocap bodies excluded."""
    low = math.inf
    for g in range(m.ngeom):
        b = int(m.geom_bodyid[g])
        if b == 0 or int(m.body_mocapid[b]) >= 0 or (int(m.geom_contype[g]) == 0 and int(m.geom_conaffinity[g]) == 0):
            continue
        half = m.geom_aabb[g, 3:6]
        rot = d.geom_xmat[g].reshape(3, 3)
        centre = d.geom_xpos[g] + rot @ m.geom_aabb[g, 0:3]
        low = min(low, float(centre[2] - np.abs(rot[2, :]) @ half))
    return low


def apply_start(m, d, posture: str, hold_ctrl=None, defs: Optional[dict] = None) -> np.ndarray:
    """Turn the standing keyframe already in ``d`` into the posture's start pose; returns ``up_body`` (the body-frame
    axis that is 'up' in that pose). ``hold_ctrl(d)`` writes the PD targets that hold the joints at their defaults
    while a supine body settles (the caller's actuators)."""
    import mujoco

    up = np.array([0.0, 0.0, 1.0])
    if posture == STANDING:
        return up
    pd = posture_def(posture, defs)
    if posture == "gantry":
        d.qpos[2] += float(pd["hang_clearance_m"])
        mujoco.mj_forward(m, d)
        place_anchor(m, d)
        return up
    if posture == "supine":
        d.qpos[3:7] = quat_mul(d.qpos[3:7], SUPINE_TURN)
        mujoco.mj_forward(m, d)
        d.qpos[2] -= lowest_collision_z(m, d) - float(pd["drop_clearance_m"])
        mujoco.mj_forward(m, d)
        if hold_ctrl is not None:
            hold_ctrl(d)
        for _ in range(int(round(float(pd["settle_s"]) / m.opt.timestep))):
            mujoco.mj_step(m, d)
        d.qvel[:] = 0.0
        mujoco.mj_forward(m, d)
        rot = np.asarray(d.xmat[1]).reshape(3, 3)
        up = rot.T @ np.array([0.0, 0.0, 1.0])
        return up / max(1e-9, float(np.linalg.norm(up)))
    raise ValueError(f"posture {posture!r} has no start pose")


def up_score(quat_wxyz: Sequence[float], up_body: Sequence[float]) -> float:
    """up_body . (world up in the body frame): 1 = exactly the start orientation's up (the supine roll check)."""
    w, x, y, z = (float(v) for v in quat_wxyz)
    # third row of R(q): the world z axis expressed in the body frame
    zb = np.array([2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)])
    return float(np.dot(zb, np.asarray(up_body, dtype=np.float64)))


def ended(posture: str, quat_wxyz, up_body, drift_m: float, defs: Optional[dict] = None) -> Optional[str]:
    """The posture termination (no fall rule): gantry - pelvis pulled off the anchor; supine - rolled or sat up."""
    t = posture_def(posture, defs).get("termination") or {}
    if posture == "gantry" and drift_m > float(t.get("anchor_drift_max_m", 0.05)):
        return f"pelvis {drift_m * 100:.1f} cm off the gantry anchor"
    if posture == "supine":
        s = up_score(quat_wxyz, up_body)
        if s < float(t.get("up_min", 0.5)):
            return f"rolled or sat up (up score {s:.2f} < {t.get('up_min', 0.5)})"
    return None
