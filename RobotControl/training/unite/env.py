"""Vectorised UNITE locomotion env on MuJoCo Warp: the contract's creature, real-Earth envelope (R35-R38).

One ``UniteEnv`` holds N worlds of the host scene (``scene.py``). Per control step (contract ``control_dt``)
the physics runs ``decimation`` substeps; the target applied in each substep comes from a three-deep history
so actuation latency can be any whole number of substeps (0-25 ms at 5 ms).

Observation: exactly the contract's 131 floats, role ordered, built here in torch with the same rules as
``execution/role_interface.py`` (checked by ``tests/test_unite_env.py`` against that builder). Sensor noise,
encoder offsets and gyro bias are applied to the *inputs* of the builder, as a real sensor would.

Action: 28 role actions, ``clip(default + a * scale, soft_lo, soft_hi)`` exactly as the runtime maps them; masked roles and
joints no role drives are PD-held at default (R7). Gains are the model's position servos, which equal the
contract's kp/kd (asserted at construction).

Every number that defines the interface comes from the contract; every randomisation range comes from the
envelope (``training-envelope.json``) and is written into the training card unchanged.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, Optional, Tuple

import mujoco
import numpy as np
import torch

from . import scene as S

GAIT_PERIOD_S = 0.8  # contract gait_phase rule + role_interface.DEFAULT_GAIT_PERIOD_S
MOVING_COMMAND_THRESHOLD = 0.1
FOOT_CONTACT_M = 0.012  # sole site within this height of the ground counts as contact (reward shaping only)


@dataclass
class Randomisation:
    """Ranges actually sampled. Defaults are the envelope minimums, so the card always covers them."""

    floor_friction: Tuple[float, float] = (0.3, 1.5)
    body_mass_scale: Tuple[float, float] = (0.9, 1.1)
    # Envelope v3 is body-relative: payload is a fraction of the creature's nominal mass (R1 ~29 kg -> -1.45..4.35 kg)
    base_payload_mass_frac: Tuple[float, float] = (-0.05, 0.15)
    com_offset_m: Tuple[float, float] = (-0.03, 0.03)
    kp_scale: Tuple[float, float] = (0.85, 1.15)
    kd_scale: Tuple[float, float] = (0.7, 1.3)
    motor_strength_scale: Tuple[float, float] = (0.8, 1.0)
    joint_friction_scale: Tuple[float, float] = (0.5, 2.0)
    armature_scale: Tuple[float, float] = (0.8, 1.2)
    joint_offset_rad: Tuple[float, float] = (-0.03, 0.03)
    action_latency_ms: Tuple[float, float] = (0.0, 25.0)
    imu_gyro_bias_rad_s: Tuple[float, float] = (-0.02, 0.02)
    push_max_mps: Tuple[float, float] = (0.0, 0.8)
    push_interval_s: Tuple[float, float] = (4.0, 10.0)
    terrain_rough_max_m: Tuple[float, float] = (0.0, 0.03)
    terrain_slope_max_deg: Tuple[float, float] = (0.0, 8.0)

    def as_card(self) -> Dict[str, list]:
        return {k: [float(v[0]), float(v[1])] for k, v in self.__dict__.items()}

    @staticmethod
    def nominal() -> Randomisation:
        """Every parameter pinned at its nominal value (evaluation corners override one at a time)."""
        return Randomisation(
            floor_friction=(0.9, 0.9),
            body_mass_scale=(1.0, 1.0),
            base_payload_mass_frac=(0.0, 0.0),
            com_offset_m=(0.0, 0.0),
            kp_scale=(1.0, 1.0),
            kd_scale=(1.0, 1.0),
            motor_strength_scale=(1.0, 1.0),
            joint_friction_scale=(1.0, 1.0),
            armature_scale=(1.0, 1.0),
            joint_offset_rad=(0.0, 0.0),
            action_latency_ms=(0.0, 0.0),
            imu_gyro_bias_rad_s=(0.0, 0.0),
            push_max_mps=(0.0, 0.0),
            push_interval_s=(4.0, 10.0),
            terrain_rough_max_m=(0.0, 0.0),
            terrain_slope_max_deg=(0.0, 0.0),
        )


@dataclass
class ObsNoise:
    """Std of additive Gaussian noise, in physical units, applied before the contract slot scale."""

    joint_pos_rel: float = 0.01
    joint_vel: float = 0.15
    base_ang_vel: float = 0.2
    projected_gravity: float = 0.05

    def scaled(self, f: float) -> ObsNoise:
        return ObsNoise(*(f * v for v in self.__dict__.values()))


@dataclass
class Commands:
    vx: Tuple[float, float] = (-0.5, 1.0)
    vy: Tuple[float, float] = (-0.4, 0.4)
    wz: Tuple[float, float] = (-0.6, 0.6)
    p_standing: float = 0.1
    resample_s: Tuple[float, float] = (4.0, 10.0)


# Reward weights. The ten core terms carry the envelope's reference weights except where noted; extra terms are
# task_* (R38). Weights are free, signs are fixed (check_training.py enforces both).
TORQUE_SOFT_FRAC = 0.75
STOP_MARGIN_RAD = 0.04

DEFAULT_WEIGHTS: Dict[str, float] = {
    "alive": 0.6,
    "track_lin_vel_xy": 1.6,
    "track_ang_vel_z": 0.8,
    "upright": 0.5,
    "ang_vel_xy": -0.05,
    "action_l2": -0.02,
    "action_rate": -0.01,
    "torque_l2": -1e-5,
    "joint_limit": -1.0,
    "fall": -20.0,  # reference is -1; a bigger fall cost is the standard humanoid choice (weights are free)
    "task_feet_air_time": 1.0,
    "task_foot_slip": -0.2,
    "task_lin_vel_z": -1.0,
    "task_pose": -0.5,
    "task_stand_still": -0.5,
    "task_feet_distance": -5.0,
    # R40 portability: the eval fails a brain whose single worst step exceeds 0.9 of an actuator's force limit or
    # touches a hard joint stop, so both are shaped well before they happen.
    "task_torque_sat": -2.0,
    "task_joint_stop": -2.0,
}


@dataclass
class EnvConfig:
    creature: str = "unitree_r1_a5"
    num_envs: int = 4096
    seed: int = 0
    device: str = "cuda:0"
    episode_s: float = 20.0
    randomisation: Randomisation = field(default_factory=Randomisation)
    obs_noise: ObsNoise = field(default_factory=ObsNoise)
    commands: Commands = field(default_factory=Commands)
    terrain: S.TerrainSpec = field(default_factory=S.TerrainSpec)
    weights: Dict[str, float] = field(default_factory=lambda: dict(DEFAULT_WEIGHTS))
    push_bias: float = 1.0  # > 1 skews push magnitudes toward push_max_mps[1] (1.0 = uniform, the default)
    reset_roll_pitch_max_rad: float = 0.05
    reset_joint_std_rad: float = 0.02
    reset_base_pos_std_m: float = 0.01
    naconmax_per_world: int = 64
    njmax_per_world: int = 256
    scene_dir: Optional[Path] = None
    # Head skill on the floor (PoRobotTrain head skills as UNITE brains): role -> target joint angle (rad), e.g.
    # {"head_pitch": 0.0, "head_yaw": 0.0} for Hold Centre. The brain stands (zero velocity command) under the full
    # envelope and holds the head there. The target is baked into the brain: the contract has no command slot for it.
    head_target: Optional[Dict[str, float]] = None


HEAD_TRACK_SCALE_RAD2 = 0.01  # task_head_track = exp(-sum(err^2) / this): 0.37 at 5.7 deg rms on both joints


class UniteEnv:
    def __init__(self, cfg: EnvConfig):
        import mujoco_warp as mjw
        import warp as wp

        self.cfg = cfg
        self.N = N = cfg.num_envs
        self.device = dev = torch.device(cfg.device)
        self.gen = torch.Generator(device=dev).manual_seed(cfg.seed)
        self.mjw, self.wp = mjw, wp
        wp.init()

        c = S.load_contract(cfg.creature)
        self.contract = c
        env = S.load_envelope()
        self.envelope = env
        self.n_obs = int(c["observation"]["n_obs"])
        self.n_act = int(c["action"]["n_action"])
        self.decimation = int(c["physics"]["decimation"])
        self.control_dt = float(c["physics"]["control_dt"])
        self.max_steps = int(round(cfg.episode_s / self.control_dt))

        scene_dir = cfg.scene_dir or (Path(__file__).resolve().parents[3] / "logs" / "unite" / "_scenes")
        m, self.xml_path = S.build_plane_model(cfg.creature, cfg.terrain, scene_dir)
        self.mjm = m
        if abs(m.opt.timestep * self.decimation - self.control_dt) > 1e-9:  # R19
            raise SystemExit(
                f"timestep {m.opt.timestep} x decimation {self.decimation} != control_dt {self.control_dt}"
            )
        if list(m.opt.gravity) != list(env["earth"]["gravity"]):  # R19 / R35
            raise SystemExit(f"gravity {list(m.opt.gravity)} is not Earth {env['earth']['gravity']}")
        d = mujoco.MjData(m)
        mujoco.mj_resetDataKeyframe(m, d, 0)
        self._index_model(c, m)
        # seed state clear of the terrain (every world gets its own terrain and is respawned in reset())
        d.qpos[self.free_q + 2] = 5.0
        mujoco.mj_forward(m, d)
        self.plane_mocap = int(m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "terrain_plane")])
        self.rough_mocap = int(m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "terrain_rough")])

        # ---- GPU model with per-world fields (R37)
        self.wm = mjw.put_model(
            m,
            batch_sizes={
                k: N
                for k in (
                    "body_mass",
                    "body_inertia",
                    "body_ipos",
                    "geom_friction",
                    "actuator_gainprm",
                    "actuator_biasprm",
                    "actuator_forcerange",
                    "dof_frictionloss",
                    "dof_armature",
                )
            },
        )
        self.wm.opt.warn_overflow = 0
        self.wd = mjw.put_data(m, d, nworld=N, naconmax=N * cfg.naconmax_per_world, njmax=cfg.njmax_per_world)
        t = wp.to_torch
        self.qpos, self.qvel, self.ctrl = t(self.wd.qpos), t(self.wd.qvel), t(self.wd.ctrl)
        self.site_xpos = t(self.wd.site_xpos)
        self.mocap_pos, self.mocap_quat = t(self.wd.mocap_pos), t(self.wd.mocap_quat)
        self.qacc_ws = t(self.wd.qacc_warmstart)
        self.actuator_force = t(self.wd.actuator_force)
        self.m_mass, self.m_inertia, self.m_ipos = t(self.wm.body_mass), t(self.wm.body_inertia), t(self.wm.body_ipos)
        self.m_friction = t(self.wm.geom_friction)
        self.m_gain, self.m_bias, self.m_frange = (
            t(self.wm.actuator_gainprm),
            t(self.wm.actuator_biasprm),
            t(self.wm.actuator_forcerange),
        )
        self.m_frictionloss, self.m_armature = t(self.wm.dof_frictionloss), t(self.wm.dof_armature)
        self.base = {
            k: v[0].clone()
            for k, v in dict(
                mass=self.m_mass,
                inertia=self.m_inertia,
                ipos=self.m_ipos,
                friction=self.m_friction,
                gain=self.m_gain,
                bias=self.m_bias,
                frange=self.m_frange,
                frictionloss=self.m_frictionloss,
                armature=self.m_armature,
            ).items()
        }
        self.key_qpos = torch.as_tensor(m.key_qpos[0], device=dev, dtype=torch.float32)
        self.home_z = float(m.key_qpos[0][self.free_q + 2])

        # ---- state
        z = lambda *s, **k: torch.zeros(*s, device=dev, **k)  # noqa: E731
        self.obs = z(N, self.n_obs)
        self.prev_action = z(N, self.n_act)
        self.prev_prev_action = z(N, self.n_act)
        self.targets = self.default_ctrl[None].repeat(N, 3, 1)  # [t, t-1, t-2]
        self.step_count = z(N, dtype=torch.long)
        self.time = z(N)
        self.cmd = z(N, 3)
        self.cmd_t_next = z(N)
        self.cmd_age = z(N)
        self.push_t_next = z(N)
        self.delay_sub = z(N, dtype=torch.long)
        self.joint_offset = z(N, self.n_dof_j)
        self.gyro_bias = z(N, 3)
        self.feet_air = z(N, 2)
        self.prev_contact = z(N, 2, dtype=torch.bool)
        self.prev_feet_xy = z(N, 2, 2)
        self.ep_return = z(N)
        self.ep_len = z(N)
        self.fallen = z(N, dtype=torch.bool)
        self.fresh = z(N, dtype=torch.bool)  # reset since the last reward: foot positions not yet valid
        # per-world terrain: the floor plane's unit normal, slope (deg) and how far the bumps stand proud (m)
        self.normal = z(N, 3)
        self.normal[:, 2] = 1.0
        self.slope_deg = z(N)
        self.proud = z(N)
        self.term_sums: Dict[str, torch.Tensor] = {}
        self.noise_on = True
        self.level = 1.0  # full envelope unless a trainer ramps it (evaluation always runs at 1.0)
        self._capture()
        self.reset(torch.arange(N, device=dev), full=True)

    # ------------------------------------------------------------------ model indices from the contract
    def _index_model(self, c: dict, m) -> None:
        dev = self.device
        T = mujoco.mjtObj
        fj = next(j for j in range(m.njnt) if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE)
        self.free_q, self.free_v = int(m.jnt_qposadr[fj]), int(m.jnt_dofadr[fj])
        self.root_b = mujoco.mj_name2id(m, T.mjOBJ_BODY, c["morphology"]["root_body"])
        self.creature_mass_kg = float(m.body_subtreemass[self.root_b])  # nominal, for body-relative payloads
        roles = list(c["roles"]["canonical_order"])
        mask = np.asarray(c["roles"]["mask"], dtype=np.float32)
        factor = float(c["action"].get("soft_limit_factor", 0.9))
        joints = {j["name"]: j for j in c["morphology"]["joints"]}
        actuators = c["morphology"]["actuators"]

        # hinge joints in model order (the "joint" axis of every per-joint tensor here)
        jnames = [mujoco.mj_id2name(m, T.mjOBJ_JOINT, j) for j in range(m.njnt) if j != fj]
        self.joint_names = jnames
        self.n_dof_j = len(jnames)
        jid = [mujoco.mj_name2id(m, T.mjOBJ_JOINT, n) for n in jnames]
        self.qadr = torch.as_tensor([int(m.jnt_qposadr[j]) for j in jid], device=dev)
        self.vadr = torch.as_tensor([int(m.jnt_dofadr[j]) for j in jid], device=dev)
        self.default_q = torch.as_tensor([float(joints[n].get("default") or 0.0) for n in jnames], device=dev)
        rng = np.array([joints[n]["range"] for n in jnames], dtype=np.float64)
        self.hard_lo = torch.as_tensor(rng[:, 0], device=dev, dtype=torch.float32)
        self.hard_hi = torch.as_tensor(rng[:, 1], device=dev, dtype=torch.float32)
        pad = (1.0 - factor) * 0.5 * (rng[:, 1] - rng[:, 0])
        self.soft_lo = torch.as_tensor(rng[:, 0] + pad, device=dev, dtype=torch.float32)
        self.soft_hi = torch.as_tensor(rng[:, 1] - pad, device=dev, dtype=torch.float32)

        # actuator of each joint (position servo), checked against the contract gains (R15 layer 6)
        act_of_joint = []
        for n in jnames:
            a = joints[n].get("actuator")
            aid = mujoco.mj_name2id(m, T.mjOBJ_ACTUATOR, a) if a else -1
            if aid < 0:
                raise SystemExit(f"joint {n} has no actuator in the model; contract says {a!r}")
            kp, kd = float(joints[n]["kp"]), float(joints[n]["kd"])
            if abs(m.actuator_gainprm[aid, 0] - kp) > 1e-6 or abs(m.actuator_biasprm[aid, 2] + kd) > 1e-6:
                raise SystemExit(
                    f"{a}: model kp/kv {m.actuator_gainprm[aid, 0]}/{-m.actuator_biasprm[aid, 2]} != contract {kp}/{kd}"
                )
            act_of_joint.append(aid)
        if sorted(act_of_joint) != list(range(m.nu)):
            raise SystemExit("every actuator must drive exactly one hinge joint")
        self.act_of_joint = torch.as_tensor(act_of_joint, device=dev)
        _ = actuators  # names are resolved through the joint table above

        # role -> joint index (-1 when the creature has no joint for the role, or the role is masked)
        joint_of_role = []
        for i, r in enumerate(roles):
            hit = [k for k, n in enumerate(jnames) if joints[n].get("role") == r]
            joint_of_role.append(hit[0] if hit and mask[i] > 0 else -1)
        self.joint_of_role = torch.as_tensor(joint_of_role, device=dev)
        self.role_on = self.joint_of_role >= 0
        self.role_j = self.joint_of_role.clamp(min=0)
        scale = np.array([float(joints[n].get("action_scale") or 0.0) for n in jnames])
        self.action_scale = torch.as_tensor(scale, device=dev, dtype=torch.float32)
        self.action_clip = tuple(float(x) for x in c["action"]["clip"])
        self.mask = torch.as_tensor(mask, device=dev)

        # ctrl vector in actuator order holding every joint at its default
        dc = torch.zeros(m.nu, device=dev)
        dc[self.act_of_joint] = self.default_q
        self.default_ctrl = dc

        slots = {s["name"]: (int(s["start"]), int(s["size"]), float(s["scale"])) for s in c["observation"]["slots"]}
        self.slots = slots
        # UNITE v3: the body block is the contract's 8 continuous morphology descriptors (v1/v2 had a one-hot here)
        if "morphology_desc" not in slots:
            raise SystemExit(f"{self.cfg.creature}: contract has no morphology_desc slot (UNITE v1/v2); re-pin to v3")
        desc = [float(x) for x in c["roles"].get("morphology_desc") or []]
        if len(desc) != slots["morphology_desc"][1]:
            raise SystemExit(
                f"roles.morphology_desc has {len(desc)} values, the slot wants {slots['morphology_desc'][1]}"
            )
        self.morphology_desc = torch.as_tensor(desc, device=dev, dtype=torch.float32)

        # legs / upper-body split for the pose terms (by role name, so it holds for any biped contract)
        leg_roles = {"hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll", "toe"}
        is_leg = np.zeros(self.n_dof_j, dtype=bool)
        for k, n in enumerate(jnames):
            r = joints[n].get("role") or ""
            is_leg[k] = any(r.startswith(p) for p in leg_roles)
        self.upper = torch.as_tensor(~is_leg, device=dev)

        # head skill: the pose terms pull towards this reference (the defaults with the head at its target)
        self.pose_ref = self.default_q.clone()
        head = []
        for r, ang in (self.cfg.head_target or {}).items():
            k = next((k for k, n in enumerate(jnames) if joints[n].get("role") == r), None)
            if k is None:
                raise SystemExit(f"head_target role {r!r} has no joint in {self.cfg.creature}")
            lo, hi = float(self.soft_lo[k]), float(self.soft_hi[k])
            if not lo <= ang <= hi:
                raise SystemExit(f"head_target {r} = {ang:.3f} rad outside the soft limits [{lo:.3f}, {hi:.3f}]")
            self.pose_ref[k] = float(ang)
            head.append(k)
        self.head_j = torch.as_tensor(head, device=dev, dtype=torch.long)

        # geoms: the floor, and every collision geom of the creature (friction is randomised on both, because MuJoCo
        # takes the max of the pair; setting only the floor would never reach the 0.3 low end)
        self.floor_g = mujoco.mj_name2id(m, T.mjOBJ_GEOM, "floor")
        self.body_geoms = torch.as_tensor(
            [g for g in range(m.ngeom) if m.geom_contype[g] or m.geom_conaffinity[g] if g != self.floor_g], device=dev
        )
        self.foot_sites = torch.as_tensor(
            [mujoco.mj_name2id(m, T.mjOBJ_SITE, s) for s in ("left_foot", "right_foot")], device=dev
        )
        if (self.foot_sites < 0).any():
            raise SystemExit("creature needs left_foot/right_foot sites for the locomotion terms")
        self.joint_dofs = self.vadr

    def ground(self, xy: torch.Tensor, ids: Optional[torch.Tensor] = None) -> torch.Tensor:
        """Height of each world's floor plane under world xy, shape (W, ..., 2) -> (W, ...) where W = N, or the worlds
        in ``ids``. The plane passes through the origin; the bumps (sparse, <= 3 cm) are not counted."""
        n = self.normal if ids is None else self.normal[ids]
        shape = (n.shape[0],) + (1,) * (xy.dim() - 2)
        nx, ny, nz = (n[:, i].reshape(shape) for i in range(3))
        return -(nx * xy[..., 0] + ny * xy[..., 1]) / nz

    def _terrain(self, ids: torch.Tensor) -> None:
        """Draw each reset world's terrain (R37): flat, a slope (plane tilted up to terrain_slope_max_deg in a random
        heading) or rough ground (bumps up to terrain_rough_max_m proud), and move the two mocap bodies there."""
        spec = self.cfg.terrain
        k = ids.numel()
        rc = self._eff
        if spec.only is not None:
            kind = torch.full((k,), {"flat": 0, "slope": 1, "rough": 2}[spec.only], device=self.device)
            slope = torch.full((k,), float(spec.slope_max_deg), device=self.device)
            rough = torch.full((k,), float(spec.rough_max_m), device=self.device)
        else:
            r = self.rand(k)
            kind = torch.where(r < spec.p_flat, 0, torch.where(r < spec.p_flat + spec.p_slope, 1, 2))
            slope = self.rand(k, lo=spec.slope_lo_frac, hi=1.0) * rc.terrain_slope_max_deg[1]
            rough = self.rand(k, lo=spec.rough_lo_frac, hi=1.0) * min(rc.terrain_rough_max_m[1], spec.rough_max_m)
        slope = torch.where(kind == 1, slope, torch.zeros_like(slope))
        proud = torch.where(kind == 2, rough, torch.full_like(rough, -0.01))  # flat/slope: bumps 1 cm under the floor
        head = self.rand(k, lo=0.0, hi=2 * math.pi)
        th = torch.deg2rad(slope)
        # tilt by th about the horizontal axis perpendicular to the uphill heading
        ax, ay = -torch.sin(head), torch.cos(head)
        q = torch.stack([torch.cos(th / 2), ax * torch.sin(th / 2), ay * torch.sin(th / 2), torch.zeros_like(th)], -1)
        normal = torch.stack([ay * torch.sin(th), -ax * torch.sin(th), torch.cos(th)], -1)
        self.normal[ids] = normal
        self.slope_deg[ids] = slope
        self.proud[ids] = proud.clamp(min=0.0)
        self.mocap_quat[ids, self.plane_mocap] = q
        self.mocap_pos[ids, self.plane_mocap] = 0.0
        # the bump field: same tilt, yawed and shifted per world, sunk so ``proud`` of its rough_max_m boxes shows
        yaw = self.rand(k, lo=0.0, hi=2 * math.pi)
        qy = torch.stack([torch.cos(yaw / 2), torch.zeros_like(yaw), torch.zeros_like(yaw), torch.sin(yaw / 2)], -1)
        self.mocap_quat[ids, self.rough_mocap] = self._quat_mul(q, qy)
        shift = self.rand(k, 2, lo=-1.0, hi=1.0)
        p = torch.cat([shift, self.ground(shift, ids)[:, None]], -1)
        self.mocap_pos[ids, self.rough_mocap] = p + normal * (proud - spec.rough_max_m)[:, None]

    @staticmethod
    def _quat_mul(a: torch.Tensor, b: torch.Tensor) -> torch.Tensor:
        aw, ax, ay, az = a.unbind(-1)
        bw, bx, by, bz = b.unbind(-1)
        return torch.stack(
            [
                aw * bw - ax * bx - ay * by - az * bz,
                aw * bx + ax * bw + ay * bz - az * by,
                aw * by - ax * bz + ay * bw + az * bx,
                aw * bz + ax * by - ay * bx + az * bw,
            ],
            -1,
        )

    # ------------------------------------------------------------------ physics
    def _capture(self):
        wp, mjw = self.wp, self.mjw
        with wp.ScopedCapture() as cap:
            mjw.step(self.wm, self.wd)
        self._substep = cap.graph
        # reset() runs forward on every step that ends an episode somewhere in the batch: launched kernel by kernel it
        # cost ~1 s per call at 4096 worlds (more than the 4 physics substeps), so it is captured like the step
        with wp.ScopedCapture() as cap:
            mjw.forward(self.wm, self.wd)
        self._forward = cap.graph

    def forward(self):
        self.wp.capture_launch(self._forward)

    # ------------------------------------------------------------------ helpers
    def rand(self, *shape, lo=0.0, hi=1.0):
        return torch.rand(*shape, device=self.device, generator=self.gen) * (hi - lo) + lo

    def randn(self, *shape):
        return torch.randn(*shape, device=self.device, generator=self.gen)

    @staticmethod
    def quat_rotate_inv(q: torch.Tensor, v: torch.Tensor) -> torch.Tensor:
        """R(q)^T v for wxyz quaternions."""
        w, xyz = q[..., :1], q[..., 1:]
        t = 2.0 * torch.cross(xyz, v, dim=-1)
        return v - w * t + torch.cross(xyz, t, dim=-1)

    @staticmethod
    def yaw_of(q: torch.Tensor) -> torch.Tensor:
        w, x, y, z = q.unbind(-1)
        return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    # ------------------------------------------------------------------ randomisation (R37)
    @property
    def level(self) -> float:
        """Curriculum level: 0 = every range at nominal, flat ground; 1 = the full envelope (the card's ranges)."""
        return self._level

    @level.setter
    def level(self, v: float) -> None:
        self._level = float(min(max(v, 0.0), 1.0))
        full, nom = self.cfg.randomisation, Randomisation.nominal()
        s = self._level
        blended = {}
        for k, (lo, hi) in full.__dict__.items():
            if k == "push_interval_s":
                blended[k] = (lo, hi)
                continue
            nlo, nhi = getattr(nom, k)
            blended[k] = (nlo + s * (lo - nlo), nhi + s * (hi - nhi))
        self._eff = Randomisation(**blended)

    def _randomise(self, ids: torch.Tensor):
        rc = self._eff
        k = ids.numel()
        b = self.base
        r = lambda rng, *s: self.rand(k, *s, lo=rng[0], hi=rng[1])  # noqa: E731

        ms = r(rc.body_mass_scale, 1)
        mass = b["mass"][None] * ms
        inertia = b["inertia"][None] * ms[..., None]
        payload = r(rc.base_payload_mass_frac) * self.creature_mass_kg
        m0 = mass[:, self.root_b].clone()
        m1 = (m0 + payload).clamp(min=0.2 * m0)
        mass[:, self.root_b] = m1
        inertia[:, self.root_b] *= (m1 / m0)[:, None]
        self.m_mass[ids] = mass
        self.m_inertia[ids] = inertia
        ipos = b["ipos"][None].repeat(k, 1, 1)
        ipos[:, self.root_b] += r(rc.com_offset_m, 3)
        self.m_ipos[ids] = ipos

        mu = r(rc.floor_friction)
        fr = b["friction"][None].repeat(k, 1, 1)
        fr[:, self.floor_g, 0] = mu
        fr[:, self.body_geoms, 0] = mu[:, None]
        self.m_friction[ids] = fr

        strength = r(rc.motor_strength_scale, 1)
        kp = r(rc.kp_scale, 1) * strength
        kd = r(rc.kd_scale, 1) * strength
        gain = b["gain"][None].repeat(k, 1, 1)
        bias = b["bias"][None].repeat(k, 1, 1)
        gain[..., 0] *= kp
        bias[..., 1] *= kp
        bias[..., 2] *= kd
        self.m_gain[ids] = gain
        self.m_bias[ids] = bias
        self.m_frange[ids] = b["frange"][None] * strength[..., None]

        fl = b["frictionloss"][None].repeat(k, 1)
        fl[:, self.joint_dofs] *= r(rc.joint_friction_scale, 1)
        self.m_frictionloss[ids] = fl
        ar = b["armature"][None].repeat(k, 1)
        ar[:, self.joint_dofs] *= r(rc.armature_scale, 1)
        self.m_armature[ids] = ar

        self.joint_offset[ids] = r(rc.joint_offset_rad, self.n_dof_j)
        self.gyro_bias[ids] = r(rc.imu_gyro_bias_rad_s, 3)
        sub_ms = self.control_dt / self.decimation * 1000.0
        lat = r(rc.action_latency_ms)
        self.delay_sub[ids] = torch.round(lat / sub_ms).long()

    # ------------------------------------------------------------------ commands
    def _resample_commands(self, ids: torch.Tensor):
        cc = self.cfg.commands
        k = ids.numel()
        if k == 0:
            return
        cmd = torch.stack(
            [
                self.rand(k, lo=cc.vx[0], hi=cc.vx[1]),
                self.rand(k, lo=cc.vy[0], hi=cc.vy[1]),
                self.rand(k, lo=cc.wz[0], hi=cc.wz[1]),
            ],
            -1,
        )
        stand = self.rand(k) < cc.p_standing
        cmd[stand] = 0.0
        self.cmd[ids] = cmd
        self.cmd_t_next[ids] = self.time[ids] + self.rand(k, lo=cc.resample_s[0], hi=cc.resample_s[1])
        self.cmd_age[ids] = 0.0

    # ------------------------------------------------------------------ observation (contract slots)
    def _sensors(self):
        q = self.qpos[:, self.qadr]
        dq = self.qvel[:, self.vadr]
        quat = self.qpos[:, self.free_q + 3 : self.free_q + 7]
        gyro = self.qvel[:, self.free_v + 3 : self.free_v + 6]
        return q, dq, quat, gyro

    def build_obs(self, q, dq, quat, gyro, prev_action, cmd, t) -> torch.Tensor:
        """The contract's 131 floats from (noisy) sensor values. Mirrors role_interface.RoleObs.build."""
        N = q.shape[0]
        o = torch.zeros(N, self.n_obs, device=self.device)
        on = self.role_on[None].float()
        pos = (q[:, self.role_j] - self.default_q[self.role_j][None]) * on
        vel = dq[:, self.role_j] * on
        act = prev_action * on
        g = self.quat_rotate_inv(quat, torch.tensor([0.0, 0.0, -1.0], device=self.device).expand(N, 3))
        moving = (cmd.norm(dim=-1) >= MOVING_COMMAND_THRESHOLD).float()[:, None]
        ph = (t / GAIT_PERIOD_S) % 1.0
        gait = torch.stack([torch.sin(2 * math.pi * ph), torch.cos(2 * math.pi * ph)], -1) * moving
        blocks = {
            "joint_pos_rel": pos,
            "joint_vel": vel,
            "prev_action": act,
            "base_ang_vel": gyro,
            "projected_gravity": g,
            "velocity_commands": cmd,
            "gait_phase": gait,
            "role_mask": self.mask[None].expand(N, -1),
            "morphology_desc": self.morphology_desc[None].expand(N, -1),
        }
        for name, val in blocks.items():
            s, n, sc = self.slots[name]
            o[:, s : s + n] = val * sc
        return o

    def compute_obs(self) -> torch.Tensor:
        q, dq, quat, gyro = self._sensors()
        if self.noise_on:
            nz = self.cfg.obs_noise.scaled(self._level)
            q = q + self.joint_offset + self.randn(*q.shape) * nz.joint_pos_rel
            dq = dq + self.randn(*dq.shape) * nz.joint_vel
            gyro = gyro + self.gyro_bias + self.randn(*gyro.shape) * nz.base_ang_vel
            quat_obs = quat
        else:
            quat_obs = quat
        o = self.build_obs(q, dq, quat_obs, gyro, self.prev_action, self.cmd, self.time)
        if self.noise_on and self.cfg.obs_noise.projected_gravity > 0:
            s, n, sc = self.slots["projected_gravity"]
            o[:, s : s + n] += self.randn(self.N, n) * self.cfg.obs_noise.projected_gravity * self._level * sc
        self.obs = o
        return o

    def privileged(self) -> torch.Tensor:
        """Critic-only extras (never exported): clean obs + heading-frame base velocity, height, friction."""
        q, dq, quat, gyro = self._sensors()
        clean = self.build_obs(q, dq, quat, gyro, self.prev_action, self.cmd, self.time)
        v = self._v_heading()
        h = (self.qpos[:, self.free_q + 2] - self.ground(self.qpos[:, self.free_q : self.free_q + 2]))[:, None]
        mu = self.m_friction[:, self.floor_g, 0:1]
        return torch.cat([clean, v, h, mu, self.delay_sub[:, None].float() / 5.0], -1)

    @property
    def n_priv(self) -> int:
        return self.n_obs + 6

    def _v_heading(self) -> torch.Tensor:
        """Base linear velocity (world -> heading frame) and yaw rate, the frame commands live in."""
        quat = self.qpos[:, self.free_q + 3 : self.free_q + 7]
        yaw = self.yaw_of(quat)
        vw = self.qvel[:, self.free_v : self.free_v + 3]
        c, s = torch.cos(yaw), torch.sin(yaw)
        vx = c * vw[:, 0] + s * vw[:, 1]
        vy = -s * vw[:, 0] + c * vw[:, 1]
        gyro = self.qvel[:, self.free_v + 3 : self.free_v + 6]
        wz_world = (self.quat_to_zaxis(quat) * gyro).sum(-1)  # body ang vel projected on world z
        return torch.stack([vx, vy, wz_world], -1)

    @staticmethod
    def quat_to_zaxis(q: torch.Tensor) -> torch.Tensor:
        """World z expressed in the body frame = third row of R(q)."""
        w, x, y, z = q.unbind(-1)
        return torch.stack([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)], -1)

    # ------------------------------------------------------------------ reset (R36)
    def reset(self, ids: torch.Tensor, full: bool = False):
        k = ids.numel()
        if k == 0:
            return
        self._randomise(ids)
        self._terrain(ids)
        # spawn: near the origin of this world's terrain, full yaw circle, small roll/pitch, clear of the bumps
        xy = self.rand(k, 2, lo=-1.0, hi=1.0) + self.randn(k, 2) * self.cfg.reset_base_pos_std_m
        ring = torch.stack(
            [torch.tensor([dx, dy], device=self.device) for dx in (-0.2, 0, 0.2) for dy in (-0.2, 0, 0.2)]
        )
        gz = self.ground(xy[:, None, :] + ring[None], ids).amax(dim=1) + self.proud[ids]
        qp = self.key_qpos[None].repeat(k, 1)
        qp[:, self.free_q : self.free_q + 2] = xy
        qp[:, self.free_q + 2] = self.home_z + gz + 0.02 + self.randn(k) * self.cfg.reset_base_pos_std_m
        yaw = self.rand(k, lo=-math.pi, hi=math.pi)
        rp = self.rand(k, 2, lo=-1.0, hi=1.0) * self.cfg.reset_roll_pitch_max_rad
        qp[:, self.free_q + 3 : self.free_q + 7] = self._euler_quat(rp[:, 0], rp[:, 1], yaw)
        qj = self.default_q[None] + self.randn(k, self.n_dof_j) * self.cfg.reset_joint_std_rad
        qp[:, self.qadr] = torch.max(torch.min(qj, self.soft_hi[None]), self.soft_lo[None])
        self.qpos[ids] = qp
        self.qvel[ids] = 0.0
        self.qacc_ws[ids] = 0.0
        self.ctrl[ids] = self.default_ctrl[None]
        self.targets[ids] = self.default_ctrl[None, None]
        self.prev_action[ids] = 0.0
        self.prev_prev_action[ids] = 0.0
        self.step_count[ids] = 0
        self.time[ids] = 0.0
        self.feet_air[ids] = 0.0
        self.prev_contact[ids] = True
        self.ep_return[ids] = 0.0
        self.ep_len[ids] = 0.0
        rc = self.cfg.randomisation
        self.push_t_next[ids] = self.rand(k, lo=rc.push_interval_s[0], hi=rc.push_interval_s[1])
        self._resample_commands(ids)
        if full:
            self.forward()
            self.prev_feet_xy[ids] = self.site_xpos[ids][:, self.foot_sites, :2]
        # else: no forward over the whole batch for a few reset worlds (it cost more than the 4 physics substeps); the
        # next substep recomputes their kinematics from the new qpos/mocap, and their foot terms skip one step (fresh)
        self.fresh[ids] = True
        self.compute_obs()

    @staticmethod
    def _euler_quat(roll, pitch, yaw):
        cr, sr = torch.cos(roll / 2), torch.sin(roll / 2)
        cp, sp = torch.cos(pitch / 2), torch.sin(pitch / 2)
        cy, sy = torch.cos(yaw / 2), torch.sin(yaw / 2)
        return torch.stack(
            [
                cr * cp * cy + sr * sp * sy,
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
            ],
            -1,
        )

    # ------------------------------------------------------------------ action (R7)
    def action_to_ctrl(self, action: torch.Tensor) -> torch.Tensor:
        # No clamp on ``a`` itself: contract.action.clip is not applied by any runtime (role_interface.RoleActionMap,
        # UNITE role_env.target), so the trainer must not apply it either or deploy-time targets would differ.
        # The soft joint limits below are the only clip, exactly as the runtime does it.
        a = action
        q = self.default_q[None].repeat(a.shape[0], 1)
        on = self.role_on
        j = self.joint_of_role[on]
        q[:, j] = self.default_q[j][None] + a[:, on] * self.action_scale[j][None]
        q = torch.max(torch.min(q, self.soft_hi[None]), self.soft_lo[None])
        ctrl = torch.empty(a.shape[0], self.mjm.nu, device=self.device)
        ctrl[:, self.act_of_joint] = q
        return ctrl

    # ------------------------------------------------------------------ step
    def step(self, action: torch.Tensor):
        N = self.N
        new = self.action_to_ctrl(action)
        self.targets[:, 2] = self.targets[:, 1]
        self.targets[:, 1] = self.targets[:, 0]
        self.targets[:, 0] = new
        idx = torch.arange(N, device=self.device)
        for s in range(self.decimation):
            back = s - self.delay_sub  # substeps since the current target was issued
            which = torch.where(back >= 0, 0, torch.where(back >= -self.decimation, 1, 2))
            self.ctrl[:] = self.targets[idx, which]
            self.wp.capture_launch(self._substep)
        self.prev_prev_action = self.prev_action
        self.prev_action = action.detach().clone()  # contract: prev_action is the RAW policy output
        self.time += self.control_dt
        self.step_count += 1
        self.cmd_age += self.control_dt

        # pushes: an instantaneous base velocity change (R37 push_max_mps every push_interval_s)
        rc = self._eff
        push = self.time >= self.push_t_next
        if push.any() and rc.push_max_mps[1] > 0:
            pid = push.nonzero().squeeze(-1)
            k = pid.numel()
            ang = self.rand(k, lo=0, hi=2 * math.pi)
            if self.cfg.push_bias == 1.0:
                mag = self.rand(k, lo=rc.push_max_mps[0], hi=rc.push_max_mps[1])
            else:  # same range, skewed toward strong pushes (u ** (1/bias)); the card's push range is unchanged
                u = self.rand(k) ** (1.0 / self.cfg.push_bias)
                mag = rc.push_max_mps[0] + u * (rc.push_max_mps[1] - rc.push_max_mps[0])
            self.qvel[pid, self.free_v] += mag * torch.cos(ang)
            self.qvel[pid, self.free_v + 1] += mag * torch.sin(ang)
            self.push_t_next[pid] = self.time[pid] + self.rand(k, lo=rc.push_interval_s[0], hi=rc.push_interval_s[1])
        res = (self.time >= self.cmd_t_next).nonzero().squeeze(-1)
        self._resample_commands(res)

        quat = self.qpos[:, self.free_q + 3 : self.free_q + 7]
        g = self.quat_rotate_inv(quat, torch.tensor([0.0, 0.0, -1.0], device=self.device).expand(N, 3))
        base_xy = self.qpos[:, self.free_q : self.free_q + 2]
        height = self.qpos[:, self.free_q + 2] - self.ground(base_xy)
        fall_cfg = self.envelope["env"]["termination"]
        self.fallen = (height < fall_cfg["fall_height_frac"] * self.home_z) | (
            g[:, 2].abs() < fall_cfg["fall_upright_min"]
        )
        nan = ~torch.isfinite(self.qpos).all(dim=1) | ~torch.isfinite(self.qvel).all(dim=1)
        reward, terms = self._reward(g, height)
        term = self.fallen | nan
        trunc = self.step_count >= self.max_steps
        done = term | trunc
        reward = torch.where(nan, torch.zeros_like(reward), reward)
        self.ep_return += reward
        self.ep_len += 1
        info = {
            "terminated": term,
            "truncated": trunc & ~term,
            "fallen": self.fallen.clone(),
            "nan": nan,
            "terms": terms,
        }
        done_ids = done.nonzero().squeeze(-1)
        if done_ids.numel():
            info["ep_return"] = self.ep_return[done_ids].clone()
            info["ep_len"] = self.ep_len[done_ids].clone()
            info["ep_fallen"] = self.fallen[done_ids].clone()
            # NaN worlds: restore the model data before reset so one bad world cannot poison the batch
            if nan.any():
                self.qpos[nan] = self.key_qpos[None]
                self.qvel[nan] = 0.0
            self.reset(done_ids)
        self.compute_obs()
        return self.obs, reward, done, info

    # ------------------------------------------------------------------ reward (R38)
    def _reward(self, g: torch.Tensor, height: torch.Tensor):
        w = self.cfg.weights
        v = self._v_heading()
        cmd = self.cmd
        lin_err = ((cmd[:, :2] - v[:, :2]) ** 2).sum(-1)
        ang_err = (cmd[:, 2] - v[:, 2]) ** 2
        gyro = self.qvel[:, self.free_v + 3 : self.free_v + 6]
        a = self.prev_action
        q = self.qpos[:, self.qadr]
        tau = self.actuator_force

        feet = self.site_xpos[:, self.foot_sites]  # (N, 2, 3)
        feet_h = feet[..., 2] - self.ground(feet[..., :2])
        contact = feet_h < FOOT_CONTACT_M
        first = contact & ~self.prev_contact
        self.feet_air = self.feet_air + self.control_dt
        moving = (cmd.norm(dim=-1) >= MOVING_COMMAND_THRESHOLD).float()
        air_time = ((self.feet_air - 0.4).clamp(max=0.3) * first.float()).sum(-1) * moving
        self.feet_air = torch.where(contact, torch.zeros_like(self.feet_air), self.feet_air)
        self.prev_contact = contact
        slip_v = ((feet[..., :2] - self.prev_feet_xy) / self.control_dt).norm(dim=-1)
        self.prev_feet_xy = feet[..., :2].clone()
        slip = (slip_v**2 * contact.float()).sum(-1) * (~self.fresh).float()  # a reset world's feet teleported
        self.fresh[:] = False
        # feet too close together (lateral distance in the heading frame < 0.15 m)
        yaw = self.yaw_of(self.qpos[:, self.free_q + 3 : self.free_q + 7])
        d = feet[:, 0, :2] - feet[:, 1, :2]
        lateral = (-torch.sin(yaw) * d[:, 0] + torch.cos(yaw) * d[:, 1]).abs()
        feet_close = (0.15 - lateral).clamp(min=0.0)

        dev = q - self.pose_ref[None]  # the defaults, with the head at its target for a head skill
        # |force| / this world's force limit, penalised above TORQUE_SOFT_FRAC (quadratic, 1.0 per actuator at the limit)
        frac = tau.abs() / self.m_frange[:, :, 1].abs().clamp(min=1e-6)
        torque_sat = (((frac - TORQUE_SOFT_FRAC) / (1.0 - TORQUE_SOFT_FRAC)).clamp(min=0.0) ** 2).sum(-1)
        # closeness to a hard joint stop inside STOP_MARGIN_RAD (quadratic, 1.0 per joint at the stop)
        to_stop = torch.min(self.hard_hi[None] - q, q - self.hard_lo[None])
        joint_stop = (((STOP_MARGIN_RAD - to_stop) / STOP_MARGIN_RAD).clamp(min=0.0) ** 2).sum(-1)
        terms = {
            "alive": torch.ones(self.N, device=self.device),
            "track_lin_vel_xy": torch.exp(-lin_err / 0.25),
            "track_ang_vel_z": torch.exp(-ang_err / 0.25),
            "upright": (-g[:, 2]).clamp(0.0, 1.0) ** 2,
            "ang_vel_xy": (gyro[:, :2] ** 2).sum(-1),
            "action_l2": (a**2).sum(-1),
            "action_rate": ((a - self.prev_prev_action) ** 2).sum(-1),
            "torque_l2": (tau**2).sum(-1),
            "joint_limit": ((q > self.soft_hi[None]) | (q < self.soft_lo[None])).float().sum(-1),
            "fall": self.fallen.float(),
            "task_feet_air_time": air_time,
            "task_foot_slip": slip,
            "task_lin_vel_z": self.qvel[:, self.free_v + 2] ** 2,
            "task_pose": (dev[:, self.upper] ** 2).sum(-1),
            "task_stand_still": (dev**2).sum(-1) * (1.0 - moving),
            "task_feet_distance": feet_close,
            "task_torque_sat": torque_sat,
            "task_joint_stop": joint_stop,
        }
        if self.head_j.numel():
            herr = (q[:, self.head_j] - self.pose_ref[self.head_j][None]) ** 2
            terms["task_head_track"] = torch.exp(-herr.sum(-1) / HEAD_TRACK_SCALE_RAD2)
        r = torch.zeros(self.N, device=self.device)
        weighted = {}
        for name, val in terms.items():
            wv = w.get(name, 0.0) * val
            weighted[name] = wv
            r = r + wv
        return r, weighted

    # ------------------------------------------------------------------ eval helpers
    def joint_limit_hits(self, margin: float = 0.01) -> torch.Tensor:
        """(N, joints) bool: joint within ``margin`` rad of its hard stop."""
        q = self.qpos[:, self.qadr]
        return (q >= self.hard_hi[None] - margin) | (q <= self.hard_lo[None] + margin)

    def head_err_deg(self) -> torch.Tensor:
        """(N,) worst |head joint - its target| in degrees (zeros when this is not a head skill)."""
        if not self.head_j.numel():
            return torch.zeros(self.N, device=self.device)
        q = self.qpos[:, self.qadr][:, self.head_j]
        return torch.rad2deg((q - self.pose_ref[self.head_j][None]).abs().amax(-1))

    def torque_frac(self) -> torch.Tensor:
        """(N,) peak |actuator force| / that world's force limit."""
        lim = self.m_frange[:, :, 1].abs().clamp(min=1e-6)
        return (self.actuator_force.abs() / lim).amax(-1)
