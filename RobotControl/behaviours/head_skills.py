"""Trained head skills: five RL policies (ONNX) that power ONLY the head joints, on the stand.

Each skill is trained in MuJoCo (``robotcontrol.training.train_head_skill``), exported to ONNX, and must pass
``robotcontrol.training.validate_head_skill`` before it can run anywhere. They plug into the same runner,
service and Blazor client as the scripted behaviours, so a trained skill follows the same path
(twin preview -> read-only check -> pre-flight -> confirm -> real robot) and the same safety envelope
(``JointSafetyChannel``: stale state, tracking timeout, torque cap, joint limits, plus the runner's other-joint check).

Contract shared by training and runtime (this module is the single source; keep it numpy-only and Python 3.8
compatible because it runs on the R1 Jetson):

  joints   : the skill's ``powered`` joints, in this order (subset of head_pitch_joint, head_yaw_joint)
  new brains: UNITE obs[131] -> action[28] (UniteLayout, from configs/contract.py); only command-free skills
  legacy   : [q - default (k), dq (k), last_action (k), command (3)]           -> 3k + 3 floats (kept runnable)
  action   : target = default + action_scale * clip(a, -5, 5), clipped to the soft limits
  rate     : 50 Hz policy (POLICY_DT); the backends tick faster and hold the last target between steps
  command  : hold_centre    [0, 0, 0]
             look_at        [yaw_target_rad, pitch_target_rad, 0]
             nod / shake / glance   [sin(2 pi t / T), cos(2 pi t / T), size]   size = amplitude / max amplitude

Policy files: ``RobotControl/models/head_skills/<id>/`` on the PC, ``~/porobot/head_skills/<id>/`` on the robot
(pushed by the service's read-only check, or shipped in the robot kit). A policy loads only when deploy.yaml says
``validation.passed: true`` and ``validation.policy_sha256`` matches the ONNX file.
"""

from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from .. import MODELS_DIR, PROJECT_ROOT
from .neck_turn import SweepParams

HEAD_PITCH = "head_pitch_joint"
HEAD_YAW = "head_yaw_joint"
POLICY_DT = 0.02
ACTION_CLIP = 5.0
SOFT_LIMIT_FACTOR = 0.9
NUM_CMD = 3
SKILLS_SUBDIR = "head_skills"

# ----------------------------------------------------------------------------- UNITE role-ordered interface
# Every head skill trained here is a UNITE brain (PoPunkouterSoftware/docs/unite/RULES.md R6-R9): obs[131] -> action[28],
# role-ordered, exactly the pinned contract's slot table. Nothing is hand-copied: UniteLayout.from_contract() reads
# RobotControl/configs/contract.py at training time, and the same table is written into deploy.yaml ("unite") so the
# robot (no contract file on the Jetson) packs the observation from the policy's own folder.
#
# Head skills run on the stand, so the skill takes no command: velocity_commands = 0 and gait_phase = 0 (the contract's
# rule for |command| < 0.1). That is why only command-free skills (Hold Centre, taught poses) are UNITE-trainable: the
# contract has no slot for a Look At target or a nod/shake/glance phase (UNITE_TRAINABLE / unite_why_not).
UNITE_SLOTS = (
    "joint_pos_rel",
    "joint_vel",
    "prev_action",
    "base_ang_vel",
    "projected_gravity",
    "velocity_commands",
    "gait_phase",
    "role_mask",
    "morphology_onehot",
)


class UniteLayout:
    """The contract's 131/28 interface as plain numbers (numpy only, Python 3.8: it also runs on the Jetson).

    ``pack`` follows ``contract.observation.slots[*].rule`` (RobotControl/execution/role_interface.py RoleObs is the
    reference; tests/test_unite_head_skill.py checks the two agree on the contract goldens' layout)."""

    def __init__(self, table: dict):
        self.table = dict(table)
        self.n_obs = int(table["n_obs"])
        self.n_action = int(table["n_action"])
        self.roles = list(table["roles"])
        self.mask = np.asarray(table["role_mask"], dtype=np.float32)
        self.role_joint = list(table["role_joint"])  # joint name per role, None when the creature has no joint there
        self.role_default = np.asarray(table["role_default"], dtype=np.float64)
        self.onehot = np.zeros(int(table["onehot_size"]), dtype=np.float32)
        mid = int(table["morphology_id"])
        if 0 <= mid < self.onehot.shape[0]:
            self.onehot[mid] = 1.0
        self.slots = {k: (int(v[0]), int(v[1]), float(v[2])) for k, v in table["slots"].items()}
        self.action_clip = (float(table["action_clip"][0]), float(table["action_clip"][1]))
        self.interface_sha256 = str(table.get("interface_sha256", ""))
        missing = [s for s in UNITE_SLOTS if s not in self.slots]
        if missing or len(self.roles) != self.n_action or self.mask.shape[0] != self.n_action:
            raise ValueError(f"UNITE table is incomplete (missing slots {missing}, {len(self.roles)} roles)")
        if sum(v[1] for v in self.slots.values()) != self.n_obs:
            raise ValueError("UNITE slot sizes do not add up to n_obs")

    @classmethod
    def from_contract(cls) -> UniteLayout:
        """The pinned contract (needs the full contract.json from PoPunkouterSoftware/docs/unite: training only)."""
        from ..configs import contract as C

        c = C.load()
        if not c.has_full:
            raise C.ContractMismatch(
                "the full UNITE contract is not on this machine (PoPunkouterSoftware/docs/unite); a UNITE brain "
                "cannot be trained from the lock alone"
            )
        f = c.full
        roles = list(f["roles"]["canonical_order"])
        role_joint = [None] * len(roles)
        role_default = [0.0] * len(roles)
        for j in f["morphology"]["joints"]:
            r = j.get("role")
            if r in roles:
                role_joint[roles.index(r)] = j["name"]
                role_default[roles.index(r)] = float(j.get("default") or 0.0)
        return cls(
            {
                "creature": c.creature,
                "interface_sha256": c.hashes["interface_sha256"],
                "n_obs": c.n_obs,
                "n_action": c.n_action,
                "roles": roles,
                "role_mask": [int(m) for m in f["roles"]["mask"]],
                "role_joint": role_joint,
                "role_default": role_default,
                "morphology_id": int(f["roles"].get("morphology_id", 0)),
                "onehot_size": int(f["roles"].get("morphology_onehot_size", 8)),
                "slots": {
                    s["name"]: [int(s["start"]), int(s["size"]), float(s["scale"])] for s in f["observation"]["slots"]
                },
                "action_clip": [float(x) for x in f["action"].get("clip", [-ACTION_CLIP, ACTION_CLIP])],
            }
        )

    def role_of(self, joint: str) -> int:
        return self.role_joint.index(joint)

    def joint_cols(self, names: Sequence[str]) -> np.ndarray:
        """For each role, its column in ``names`` (joint-map order), or -1."""
        idx = {n: i for i, n in enumerate(names)}
        return np.array(
            [idx.get(j, -1) if (j is not None and self.mask[r] > 0) else -1 for r, j in enumerate(self.role_joint)]
        )

    def pack(
        self,
        q_role: np.ndarray,
        dq_role: np.ndarray,
        prev_action: np.ndarray,
        gyro: Optional[np.ndarray] = None,
        gravity: Optional[np.ndarray] = None,
    ) -> np.ndarray:
        """(n, 28) absolute joint angles / velocities in role order (anything for unmapped roles), the raw previous
        policy output (n, 28), the pelvis gyro (n, 3, body frame) and projected gravity (n, 3) -> (n, 131) float32.

        On the stand the pelvis is held: gyro 0 and gravity (0, 0, -1) are the defaults. No command on the stand:
        velocity_commands and gait_phase are 0."""
        q_role = np.atleast_2d(np.asarray(q_role, dtype=np.float64))
        n = q_role.shape[0]
        on = self.mask.astype(np.float64)
        blocks = {
            "joint_pos_rel": (q_role - self.role_default) * on,
            "joint_vel": np.atleast_2d(np.asarray(dq_role, dtype=np.float64)) * on,
            "prev_action": np.atleast_2d(np.asarray(prev_action, dtype=np.float64)) * on,
            "base_ang_vel": np.zeros((n, 3)) if gyro is None else np.atleast_2d(gyro),
            "projected_gravity": np.tile([0.0, 0.0, -1.0], (n, 1)) if gravity is None else np.atleast_2d(gravity),
            "velocity_commands": np.zeros((n, 3)),
            "gait_phase": np.zeros((n, 2)),
            "role_mask": np.tile(self.mask, (n, 1)),
            "morphology_onehot": np.tile(self.onehot, (n, 1)),
        }
        obs = np.zeros((n, self.n_obs), dtype=np.float32)
        for name, v in blocks.items():
            start, size, scale = self.slots[name]
            obs[:, start : start + size] = v * scale
        return obs

    def from_joint_map(self, names: Sequence[str], q_all: np.ndarray, dq_all: np.ndarray) -> tuple:
        """(n, J) joint-map-order arrays -> (n, 28) role-order arrays (0 for unmapped roles)."""
        cols = self.joint_cols(names)
        q_all, dq_all = np.atleast_2d(q_all), np.atleast_2d(dq_all)
        n = q_all.shape[0]
        q_role, dq_role = np.tile(self.role_default, (n, 1)), np.zeros((n, self.n_action))
        have = cols >= 0
        q_role[:, have] = q_all[:, cols[have]]
        dq_role[:, have] = dq_all[:, cols[have]]
        return q_role, dq_role


# ----------------------------------------------------------------------------- grandfathered 131/28 (retired layout)
# Brains exported before 2026-11-29 with --portable used the RETIRED interface 526e01aa (gravity at 6..8, joints from 9,
# command at 121). They are registered legacy in agents/registry.json (R22): kept runnable, never promoted or ported.
# A brain uses this path only when its deploy.yaml has no "unite" table. Never train or export with it.
LEGACY_526E01AA_N_OBS = 131
LEGACY_526E01AA_ROLE = {HEAD_PITCH: 25, HEAD_YAW: 26}


def pack_legacy_526e01aa_obs(powered: Sequence[str], q_rel, dq, last_action, cmd) -> np.ndarray:
    obs = np.zeros(LEGACY_526E01AA_N_OBS, dtype=np.float32)
    obs[8] = -1.0
    for k, j in enumerate(powered):
        r = LEGACY_526E01AA_ROLE[j]
        obs[9 + r], obs[37 + r], obs[65 + r] = q_rel[k], dq[k], last_action[k]
    obs[93:121] = [0.0 if i in (13, 27) else 1.0 for i in range(28)]
    obs[121 : 121 + len(cmd)] = cmd
    return obs


# Skills that fit the UNITE interface: they need no command input. Look At needs a target and the periodic skills a phase
# and size, and the contract has no slot for either (velocity_commands is vx/vy/wz, gait_phase is the walk clock).
def unite_why_not(skill_id: str) -> str:
    """Empty when the skill can be trained as a UNITE brain, else the reason (shown in the web app)."""
    sk = SKILLS.get(skill_id)
    if sk is None:
        return f"{skill_id!r} is not a head skill"
    if sk.id == "hold_centre" or sk.pose is not None:
        return ""
    return (
        f"{sk.label} needs a command (a target or a rhythm) and the UNITE R1 contract has no input for one, so it "
        "cannot be trained as a UNITE brain yet. Its existing brain still runs (legacy)."
    )


@dataclass(frozen=True)
class HeadSkill:
    id: str
    label: str
    desc: str
    powered: Tuple[str, ...]
    primary_joint: str
    primary_label: str
    max_deg: float  # largest size the panel may select (and the trained amplitude for the periodic skills)
    period_s: float = 0.0  # periodic skills: one cycle; 0 = command-driven
    # training command ranges (rad) for look_at; periodic skills train size in [size_lo, 1]
    yaw_range: float = 0.0
    pitch_range: float = 0.0
    size_lo: float = 0.3
    # taught pose (behaviours/taught_poses.py): fixed (yaw, pitch) rad reference, command [0, 0, 0] like Hold Centre
    pose: Optional[Tuple[float, float]] = None


SKILLS: Dict[str, HeadSkill] = {
    s.id: s
    for s in (
        HeadSkill(
            "hold_centre",
            "Hold Centre",
            "Trained: holds the head still, facing forward. Head pitch + yaw only.",
            (HEAD_PITCH, HEAD_YAW),
            HEAD_YAW,
            "HEAD YAW",
            30.0,
        ),
        HeadSkill(
            "look_at",
            "Look At",
            "Trained: turns the head to a target angle and settles. Head pitch + yaw only.",
            (HEAD_PITCH, HEAD_YAW),
            HEAD_YAW,
            "HEAD YAW",
            30.0,
            yaw_range=math.radians(40.0),
            pitch_range=math.radians(20.0),
        ),
        HeadSkill(
            "nod_yes",
            "Nod Yes",
            "Trained: nods 'yes' (max 15 deg). Only the neck pitch motor moves.",
            (HEAD_PITCH,),
            HEAD_PITCH,
            "HEAD PITCH",
            15.0,
            period_s=2.0,
        ),
        HeadSkill(
            "shake_no",
            "Shake No",
            "Trained: shakes 'no' (max 20 deg). Only the neck yaw motor moves.",
            (HEAD_YAW,),
            HEAD_YAW,
            "HEAD YAW",
            20.0,
            period_s=3.0,
        ),
        HeadSkill(
            "glance_around",
            "Glance Around",
            "Trained: glances left, right and down, pausing at each. Head pitch + yaw only.",
            (HEAD_PITCH, HEAD_YAW),
            HEAD_YAW,
            "HEAD YAW",
            25.0,
            period_s=12.0,
        ),
    )
}

# glance_around keyframes (yaw, pitch) as a fraction of the size; positive pitch looks down. 3 s per segment:
# hold the key, then move to the next one during the last GLANCE_MOVE of the segment (starts and ends at centre).
GLANCE_KEYS = ((0.0, 0.0), (1.0, 0.0), (-1.0, 0.0), (0.0, 0.4))
GLANCE_MOVE = 0.4


def obs_size(skill: HeadSkill) -> int:
    return 3 * len(skill.powered) + NUM_CMD


# ----------------------------------------------------------------------------- reference motion (vectorised)
def reference(skill: HeadSkill, cmd: np.ndarray, phase: Optional[np.ndarray] = None) -> np.ndarray:
    """Desired angles (n, k) for the skill's powered joints, from the command (n, 3).

    ``phase`` (n,) in [0, 1) is the cycle fraction for periodic skills; it is recovered from sin/cos when omitted.
    """
    cmd = np.atleast_2d(np.asarray(cmd, dtype=np.float64))
    n = cmd.shape[0]
    if skill.id == "hold_centre":
        return np.zeros((n, len(skill.powered)))
    if skill.pose is not None:
        want = {HEAD_YAW: np.full(n, skill.pose[0]), HEAD_PITCH: np.full(n, skill.pose[1])}
        return np.stack([want[j] for j in skill.powered], axis=1)
    if skill.id == "look_at":
        want = {HEAD_YAW: cmd[:, 0], HEAD_PITCH: cmd[:, 1]}
        return np.stack([want[j] for j in skill.powered], axis=1)
    if phase is None:
        phase = np.mod(np.arctan2(cmd[:, 0], cmd[:, 1]) / (2 * np.pi), 1.0)
    amp = math.radians(skill.max_deg) * cmd[:, 2]
    if skill.id == "nod_yes":
        return (amp * np.sin(2 * np.pi * phase))[:, None]
    if skill.id == "shake_no":
        return (amp * np.sin(2 * np.pi * phase))[:, None]
    if skill.id == "glance_around":
        nk = len(GLANCE_KEYS)
        seg_f = phase * nk
        seg = np.floor(seg_f).astype(int) % nk
        u = np.clip((seg_f - np.floor(seg_f) - (1.0 - GLANCE_MOVE)) / GLANCE_MOVE, 0.0, 1.0)
        u = u * u * (3.0 - 2.0 * u)
        keys = np.array(GLANCE_KEYS)
        a, b = keys[seg], keys[(seg + 1) % nk]  # hold this key, then move to the next one
        yp = (a + (b - a) * u[:, None]) * amp[:, None]
        want = {HEAD_YAW: yp[:, 0], HEAD_PITCH: yp[:, 1]}
        return np.stack([want[j] for j in skill.powered], axis=1)
    raise KeyError(skill.id)


def phase_command(skill: HeadSkill, t: np.ndarray, size: np.ndarray) -> np.ndarray:
    """Periodic skills: the [sin, cos, size] command at time t (s)."""
    ph = 2 * np.pi * np.asarray(t, dtype=np.float64) / skill.period_s
    return np.stack([np.sin(ph), np.cos(ph), np.broadcast_to(size, ph.shape)], axis=-1)


def look_at_script(t: float, amp_deg: float) -> Tuple[float, float]:
    """Demo target sequence for Look At until the camera provides targets: (yaw, pitch) rad, 2.5 s each."""
    a = math.radians(amp_deg)
    p = math.radians(min(amp_deg, 20.0) * 0.5)
    seq = ((0.0, 0.0), (a, 0.0), (-a, 0.0), (0.0, p), (0.0, -p), (0.5 * a, 0.5 * p))
    return seq[int(max(t, 0.0) / 2.5) % len(seq)]


# ----------------------------------------------------------------------------- policy files + validation gate
def skill_dirs(skill_id: str) -> List[Path]:
    """Candidate policy folders: PC models dir first, then the robot kit layout (~/porobot/head_skills/<id>)."""
    return [MODELS_DIR / SKILLS_SUBDIR / skill_id, PROJECT_ROOT / SKILLS_SUBDIR / skill_id]


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


_YAML_CACHE: Dict[Tuple[str, int, int], dict] = {}


def _load_yaml(path: Path) -> dict:
    """Parsed YAML, cached by (path, mtime, size): /status re-reads every skill's deploy.yaml each second, and parsing
    ~60 of them took ~0.7 s per refresh and pushed /status past the API's 5 s timeout under load (2026-12-01).
    Returns a copy, so callers may change it."""
    import copy

    import yaml

    st = path.stat()
    key = (str(path), st.st_mtime_ns, st.st_size)
    if key not in _YAML_CACHE:
        loader = getattr(yaml, "CSafeLoader", yaml.SafeLoader)  # libyaml when installed
        _YAML_CACHE[key] = yaml.load(path.read_text(encoding="utf-8"), Loader=loader) or {}  # noqa: S506 (safe loader)
    return copy.deepcopy(_YAML_CACHE[key])


def skill_status(skill_id: str, version: Optional[int] = None) -> dict:
    """{"state": "untrained"|"unvalidated"|"failed"|"ready", "reason", "dir", "metrics", "trained_at"}.

    ``version`` checks a stored training session (PC only: models/head_skills/<id>/versions/v<N>) instead of the active
    copy; the same gate applies (validation passed for that exact ONNX file)."""
    dirs = (
        [MODELS_DIR / SKILLS_SUBDIR / skill_id / "versions" / f"v{int(version)}"] if version else skill_dirs(skill_id)
    )
    for d in dirs:
        onnx_p, dep_p = d / "policy.onnx", d / "deploy.yaml"
        if not onnx_p.exists() or not dep_p.exists():
            continue
        dep = _load_yaml(dep_p)
        val = dep.get("validation") or {}
        out = {
            "dir": str(d),
            "metrics": val.get("metrics") or {},
            "trained_at": (dep.get("metadata") or {}).get("trained_at"),
            "validated_at": val.get("validated_at"),
        }
        if not val:
            return dict(out, state="unvalidated", reason="trained but not validated yet")
        if not val.get("passed"):
            return dict(out, state="failed", reason="validation failed: " + "; ".join(val.get("failures") or ["?"]))
        if val.get("policy_sha256") != sha256_file(onnx_p):
            return dict(out, state="failed", reason="policy.onnx changed after validation (sha256 mismatch)")
        return dict(out, state="ready", reason="")
    return {"state": "untrained", "reason": "not trained yet", "dir": None, "metrics": {}, "trained_at": None}


def brain_interface(folder) -> Optional[str]:
    """ "unite" (contract 131/28 with its table), "legacy" (anything older), or None (no brain in that folder)."""
    if not folder or not (Path(folder) / "deploy.yaml").exists():
        return None
    return "unite" if _load_yaml(Path(folder) / "deploy.yaml").get("unite") else "legacy"


BRAIN_KINDS = ("stand", "world", "legacy")


def brain_kind(folder) -> dict:
    """{"kind": "stand"|"world"|"legacy"|None, "portable": bool} for the brain in a skill folder (docs/prd.md, "Two
    kinds of behaviour"). Read from what the export wrote, never guessed from the skill's name:

    * world  = UNITE brain trained full-body on the floor (deploy.yaml ``body: full``): may leave the stand once it is
      stand-proven, and goes to other UNITE apps when portable.
    * stand  = UNITE brain trained on the stand (``train_head_skill --stand``): stand only, never portable.
    * legacy = an older interface (agents/registry.json): kept runnable, never promoted.
    * portable = the UNITE sidecar policy.json says ``portable: true`` (every envelope corner passed); only a world
      brain can be portable, whatever a sidecar claims."""
    iface = brain_interface(folder)
    if iface is None:
        return {"kind": None, "portable": False}
    if iface == "legacy":
        return {"kind": "legacy", "portable": False}
    folder = Path(folder)
    if _load_yaml(folder / "deploy.yaml").get("body") != "full":
        return {"kind": "stand", "portable": False}
    try:
        portable = json.loads((folder / "policy.json").read_text(encoding="utf-8")).get("portable") is True
    except (OSError, ValueError):
        portable = False
    return {"kind": "world", "portable": portable}


def load_validated(skill_id: str, version: Optional[int] = None) -> Tuple[Path, dict]:
    st = skill_status(skill_id, version)
    if st["state"] != "ready":
        raise RuntimeError(f"{SKILLS[skill_id].label}: {st['reason']} - train it first (Train button)")
    d = Path(st["dir"])
    return d / "policy.onnx", _load_yaml(d / "deploy.yaml")


class OnnxPolicy:
    """A head-skill ONNX. ``unite`` (a UniteLayout) means a UNITE 131/28 brain; otherwise the legacy 3k+3 layout."""

    def __init__(self, path: Path, num_obs: int, unite: Optional[UniteLayout] = None):
        import onnxruntime as ort

        opts = ort.SessionOptions()
        opts.intra_op_num_threads = 1
        self.sess = ort.InferenceSession(str(path), sess_options=opts, providers=["CPUExecutionProvider"])
        self.inp = self.sess.get_inputs()[0].name
        got = self.sess.get_inputs()[0].shape[-1]
        # a 131-wide brain without a "unite" table is the grandfathered retired layout (pack_legacy_526e01aa_obs)
        self.legacy_526e01aa = unite is None and got == LEGACY_526E01AA_N_OBS
        want = unite.n_obs if unite is not None else (got if self.legacy_526e01aa else num_obs)
        if got != want:
            raise RuntimeError(f"{path.name} expects {got} observations, this skill builds {want}")
        self.num_obs = int(got)
        self.unite = unite
        self.is_unite = unite is not None

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        return self.sess.run(None, {self.inp: obs.reshape(1, -1).astype(np.float32)})[0][0]


# ----------------------------------------------------------------------------- runtime behaviour
class TrainedHeadBehaviour:
    """Runs a validated head-skill ONNX policy through the runner (sim | real).

    ``params.amplitude_deg`` is the size: the Look At reach, or the nod / shake / glance size (capped at the skill's
    max). ``params.duration_s`` is how long the skill runs (periodic skills round up to whole cycles so the head ends
    near centre). Hold Centre ignores the size.
    """

    skill: HeadSkill = SKILLS["hold_centre"]
    name = "hold_centre"
    powered: Sequence[str] = ()

    def __init__(self, joint_map, params: SweepParams, check_tracking: bool = True, policy=None, version=None):
        from .stand_behaviours import JointSafetyChannel  # lazy: stand_behaviours imports this module

        sk = self.skill
        onnx_path, dep = (None, {}) if policy is not None else load_validated(sk.id, version)
        if dep and list(dep.get("joint_names", [])) != list(sk.powered):
            raise RuntimeError(f"{sk.id}: deploy.yaml joints {dep.get('joint_names')} != {list(sk.powered)}")
        if policy is None:
            unite = UniteLayout(dep["unite"]) if dep.get("unite") else None
            policy = OnnxPolicy(onnx_path, obs_size(sk), unite=unite)
        self.policy = policy
        self.unite: Optional[UniteLayout] = getattr(policy, "unite", None)
        if self.unite is not None:
            self.unite_powered = [self.unite.role_of(j) for j in sk.powered]
            self.unite_prev = np.zeros((1, self.unite.n_action))
        self.jm = joint_map
        self.amp_deg = min(float(params.amplitude_deg), sk.max_deg)
        self.size = self.amp_deg / sk.max_deg if sk.max_deg > 0 else 1.0
        self.check_tracking = check_tracking
        dur = max(float(params.duration_s), 2.0)
        if sk.period_s > 0:
            dur = math.ceil(dur / sk.period_s) * sk.period_s
        self.run_s = dur
        self.settle_s = 1.0  # Hold Centre for 1 s at the end of every skill, so the head is released at centre
        idx = [joint_map.index_of(j) for j in sk.powered]
        self.default = np.array([joint_map.defaults[i] for i in idx], dtype=np.float64)
        self.scale = np.array([joint_map.action_scale[i] for i in idx], dtype=np.float64)
        lo = np.array([joint_map.limits_lo[i] for i in idx])
        hi = np.array([joint_map.limits_hi[i] for i in idx])
        mid, half = 0.5 * (lo + hi), 0.5 * (hi - lo) * SOFT_LIMIT_FACTOR
        self.soft_lo, self.soft_hi = mid - half, mid + half
        # Tracking timeout against the REFERENCE motion (head blocked, wrong direction, policy misbehaving). The smooth
        # skills track within ~1 deg after validation, so they get a tight window; Look At jumps between targets (up
        # to 60 deg, which takes the weak 0.86 Nm yaw motor most of a second), so it gets a wide one.
        steps = sk.id == "look_at" or sk.pose is not None  # a taught pose starts with a move of up to 30 deg
        safety = SweepParams(
            amplitude_deg=max(self.amp_deg, 1.0),
            max_amplitude_deg=90.0,
            max_err_deg=15.0 if steps else 8.0,
            max_err_time_s=1.0 if steps else 0.4,
            stale_s=params.stale_s,
            start_tol_deg=params.start_tol_deg,
        )
        self.p = safety
        self.channels = {
            j: JointSafetyChannel(
                joint_map.kp[i], joint_map.effort[i], joint_map.limits_lo[i], joint_map.limits_hi[i], safety,
                check_tracking=check_tracking,
            )
            for j, i in zip(sk.powered, idx)
        }  # fmt: skip
        self.last_action = np.zeros(len(sk.powered))
        self.target = self.default.copy()
        self.next_policy_t = 0.0
        self.abort_reason: Optional[str] = None
        self.cmd = np.zeros(NUM_CMD)

    @property
    def duration_s(self) -> float:
        return self.run_s + self.settle_s

    def start(self, q: Dict[str, float]) -> None:
        tol = math.radians(self.p.start_tol_deg)
        for j in (HEAD_PITCH, HEAD_YAW):
            v = q[j]
            if not math.isfinite(v):
                raise RuntimeError(f"{j} angle is not finite")
            if abs(v) > tol:
                raise RuntimeError(
                    f"{j.replace('_joint', '').replace('_', ' ')} is {math.degrees(v):+.1f} deg; face the head "
                    f"straight ahead (within +-{self.p.start_tol_deg:.0f} deg) and run again"
                )

    def phase(self, t: float) -> str:
        return "skill" if t < self.run_s else ("settle" if t < self.duration_s else "done")

    def command_at(self, t: float) -> np.ndarray:
        sk = self.skill
        if t >= self.run_s or sk.id == "hold_centre" or sk.pose is not None:
            return np.zeros(NUM_CMD)
        if sk.id == "look_at":
            yaw, pitch = look_at_script(t, self.amp_deg)
            return np.array([yaw, pitch, 0.0])
        return phase_command(sk, np.array(t), np.array(self.size)).reshape(NUM_CMD)

    def reference_at(self, t: float) -> np.ndarray:
        """What the policy is asked to do now (for the panel's target readout and the logs)."""
        if t >= self.run_s and self.skill.pose is None:  # a taught pose settles at its pose, not at centre
            return np.zeros(len(self.skill.powered))
        cmd = self.command_at(t)
        ph = None if self.skill.period_s <= 0 else np.array([(t / self.skill.period_s) % 1.0])
        return reference(self.skill, cmd[None, :], ph)[0]

    def _policy_step(self, t: float, q: np.ndarray, dq: np.ndarray, q_all=None, dq_all=None) -> None:
        self.cmd = self.command_at(t)
        u = self.unite
        if u is not None:
            # UNITE: the whole body's joints in role order (the stand holds the pelvis: gyro 0, gravity (0, 0, -1));
            # only the skill's head roles are applied, every other role stays PD-held / unpowered as before.
            names = list(q_all)
            q_role, dq_role = u.from_joint_map(
                names, np.array([q_all[n] for n in names]), np.array([dq_all[n] for n in names])
            )
            raw = np.asarray(self.policy(u.pack(q_role, dq_role, self.unite_prev)[0]), dtype=np.float64).reshape(-1)
            if raw.shape[0] != u.n_action or not np.all(np.isfinite(raw)):
                raise FloatingPointError("policy produced a non-finite or wrong-size action")
            self.unite_prev = raw[None, :]
            a = np.clip(raw[self.unite_powered], u.action_clip[0], u.action_clip[1])
        elif getattr(self.policy, "legacy_526e01aa", False):
            obs = pack_legacy_526e01aa_obs(self.skill.powered, q - self.default, dq, self.last_action, self.cmd)
            raw = np.asarray(self.policy(obs), dtype=np.float64).reshape(-1)
            a = np.clip(raw[[LEGACY_526E01AA_ROLE[j] for j in self.skill.powered]], -ACTION_CLIP, ACTION_CLIP)
        else:
            obs = np.concatenate([q - self.default, dq, self.last_action, self.cmd]).astype(np.float32)
            a = np.clip(np.asarray(self.policy(obs), dtype=np.float64).reshape(-1), -ACTION_CLIP, ACTION_CLIP)
        if not np.all(np.isfinite(a)):
            raise FloatingPointError("policy produced a non-finite action")
        self.last_action = a
        self.target = np.clip(self.default + self.scale * a, self.soft_lo, self.soft_hi)

    def targets(self, t: float, q: Dict[str, float], dq: Dict[str, float], age: float) -> Optional[Dict[str, float]]:
        names = self.skill.powered
        qv = np.array([q[j] for j in names], dtype=np.float64)
        dqv = np.array([dq[j] for j in names], dtype=np.float64)
        if t + 1e-9 >= self.next_policy_t:
            if np.all(np.isfinite(qv)) and np.all(np.isfinite(dqv)):
                try:
                    self._policy_step(t, qv, dqv, q, dq)
                except FloatingPointError as exc:
                    self.abort_reason = str(exc)
                    return None
            self.next_policy_t += POLICY_DT
            while self.next_policy_t <= t:  # a slow tick: skip ahead rather than burst
                self.next_policy_t += POLICY_DT
        out: Dict[str, float] = {}
        ref = self.reference_at(t)
        for k, j in enumerate(names):
            ch = self.channels[j]
            # The tracking check compares the measured angle with the REFERENCE motion (what the skill should do),
            # but the command sent is the policy's target, filtered by the same torque cap and limits.
            if ch.filter(j, t, float(ref[k]), q[j], dq[j], age) is None:
                self.abort_reason = ch.abort_reason
                return None
            band = ch.effort / max(ch.kp, 1e-6)
            v = min(max(float(self.target[k]), q[j] - band), q[j] + band)
            out[j] = min(max(v, ch.q_lo), ch.q_hi)
        return out

    def describe(self) -> str:
        sk = self.skill
        size = "" if sk.id == "hold_centre" or sk.pose is not None else f" size {self.amp_deg:.0f} deg"
        return f"trained skill {sk.label}{size} for {self.run_s:.0f} s (+{self.settle_s:.0f} s settle), ONNX policy"


def _make_class(sk: HeadSkill) -> type:
    cls_name = "".join(w.capitalize() for w in sk.id.split("_")) + "Skill"
    return type(cls_name, (TrainedHeadBehaviour,), {"skill": sk, "name": sk.id, "powered": sk.powered})


SKILL_CLASSES: Dict[str, type] = {k: _make_class(s) for k, s in SKILLS.items()}


# ----------------------------------------------------------------------------- taught poses (pose_<id> skills)
BUILTIN_SKILLS = tuple(SKILLS)


def pose_skill(pose: dict) -> HeadSkill:
    """HeadSkill for a taught pose {"id", "name", "yaw_deg", "pitch_deg"} (behaviours/taught_poses.py)."""
    y, p = float(pose["yaw_deg"]), float(pose["pitch_deg"])
    return HeadSkill(
        "pose_" + str(pose["id"]),
        f"Pose: {pose['name']}",
        f"Taught pose: holds the head at yaw {y:+.0f} deg, pitch {p:+.0f} deg. Head pitch + yaw only.",
        (HEAD_PITCH, HEAD_YAW),
        HEAD_YAW,
        "HEAD YAW",
        30.0,
        pose=(math.radians(y), math.radians(p)),
    )


def sync_taught_poses(poses: Optional[List[dict]] = None) -> None:
    """Make the pose_<id> entries of SKILLS / SKILL_CLASSES match the stored poses (built-in skills untouched)."""
    if poses is None:
        from .taught_poses import load_poses

        poses = load_poses()
    want = {}
    for p in poses:
        sk = pose_skill(p)
        want[sk.id] = sk
    for sid in [s for s in SKILLS if s not in BUILTIN_SKILLS and s not in want]:
        del SKILLS[sid]
        SKILL_CLASSES.pop(sid, None)
    for sid, sk in want.items():
        if sid in BUILTIN_SKILLS:
            continue
        if SKILLS.get(sid) != sk:
            SKILLS[sid] = sk
            SKILL_CLASSES[sid] = _make_class(sk)


sync_taught_poses()
