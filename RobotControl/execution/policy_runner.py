"""ONNX policy execution: ``OnnxPolicy`` (onnxruntime, zero per-step allocation),
``ObservationBuilder`` (deploy.yaml-driven), ``TrajectoryLogger`` and the 50 Hz
``PolicyRunner`` loop::

    state -> obs -> ONNX -> action -> q* = default + scale * action -> SafetyGuard -> interface
"""

from __future__ import annotations

import csv
import hashlib
import json
import logging
import math
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional

import numpy as np

from .. import LOGS_DIR
from ..configs.deploy_config import DeployConfig, find_deploy_yaml
from ..configs.joint_map import JointMap
from ..interfaces.base_interface import LowStateData, RobotHardwareInterface
from . import role_interface
from .safety_guard import LoopTimingStats, SafetyConfig, SafetyGuard, SafetyReport

log = logging.getLogger(__name__)

CommandFn = Callable[[float, LowStateData], np.ndarray]


def _strip_notes(obj):
    if isinstance(obj, dict):
        return {k: _strip_notes(v) for k, v in obj.items() if not str(k).startswith("_")}
    if isinstance(obj, list):
        return [_strip_notes(v) for v in obj]
    return obj


def _graph_contract_sha256(gc: dict) -> str:
    raw = json.dumps(_strip_notes(gc), sort_keys=True, separators=(",", ":"), ensure_ascii=False)
    return hashlib.sha256(raw.encode("utf-8")).hexdigest()


# ============================================================================
class OnnxPolicy:
    """onnxruntime wrapper. Input ``obs`` float32 (1, N) -> output ``actions`` float32 (1, A).
    Buffers are pre-allocated and bound once; ``infer`` does no per-step allocation."""

    def __init__(
        self,
        path: str | Path,
        use_cuda: bool = False,
        input_name: Optional[str] = None,
        output_name: Optional[str] = None,
        intra_op_threads: int = 1,
    ):
        import onnxruntime as ort

        self.path = Path(path)
        if not self.path.exists():
            raise FileNotFoundError(self.path)
        so = ort.SessionOptions()
        so.intra_op_num_threads = int(intra_op_threads)
        so.inter_op_num_threads = 1
        so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        available = ort.get_available_providers()
        providers = ["CPUExecutionProvider"]
        if use_cuda:
            if "CUDAExecutionProvider" in available:
                providers = ["CUDAExecutionProvider", "CPUExecutionProvider"]
            else:
                log.warning("CUDA requested but CUDAExecutionProvider not available (%s); using CPU", available)
        self.session = ort.InferenceSession(str(self.path), so, providers=providers)
        self.providers = self.session.get_providers()

        inputs = {i.name: i for i in self.session.get_inputs()}
        outputs = {o.name: o for o in self.session.get_outputs()}
        self.input_name = input_name or ("obs" if "obs" in inputs else next(iter(inputs)))
        self.output_name = output_name or ("actions" if "actions" in outputs else next(iter(outputs)))
        if self.input_name not in inputs:
            raise ValueError(f"input {self.input_name!r} not in {list(inputs)}")
        if self.output_name not in outputs:
            raise ValueError(f"output {self.output_name!r} not in {list(outputs)}")
        self.input_shape = list(inputs[self.input_name].shape)
        self.output_shape = list(outputs[self.output_name].shape)
        self.num_obs = _last_static_dim(self.input_shape, "input")
        self.num_actions = _last_static_dim(self.output_shape, "output")
        self.batch_dynamic = not isinstance(self.input_shape[0], int)

        self.obs_buf = np.zeros((1, self.num_obs), dtype=np.float32)
        self.act_buf = np.zeros((1, self.num_actions), dtype=np.float32)
        self._obs_view = self.obs_buf[0]
        self._act_view = self.act_buf[0]
        self._io = None
        try:
            self._in_val = ort.OrtValue.ortvalue_from_numpy(self.obs_buf)
            self._out_val = ort.OrtValue.ortvalue_from_numpy(self.act_buf)
            io = self.session.io_binding()
            io.bind_ortvalue_input(self.input_name, self._in_val)
            io.bind_ortvalue_output(self.output_name, self._out_val)
            self._io = io
        except Exception as exc:  # pragma: no cover - fallback path
            log.warning("io_binding unavailable (%s); falling back to session.run", exc)
            self._io = None
        self.infer_count = 0
        self.last_infer_ms = 0.0
        self.graph_contract: Optional[dict] = None
        self.graph_contract_sha256: Optional[str] = None
        self.obs_norm: str = "none"
        self.action_space: str = "raw_action"
        self._load_graph_contract()

    def _load_graph_contract(self) -> None:
        """Read and verify optional UNITE self-contained graph contract from ONNX metadata_props and sidecar."""
        meta = getattr(self.session.get_modelmeta(), "custom_metadata_map", None) or {}
        onnx_gc = None
        onnx_sha = meta.get("unite.graph_contract_sha256")
        if "unite.graph_contract" in meta:
            try:
                onnx_gc = json.loads(meta["unite.graph_contract"])
            except ValueError as exc:
                raise ValueError(f"{self.path.name}: invalid ONNX metadata unite.graph_contract ({exc})") from exc
        if onnx_gc is not None or onnx_sha is not None:
            if not isinstance(onnx_gc, dict) or not onnx_sha:
                raise ValueError(f"{self.path.name}: ONNX metadata missing graph_contract or graph_contract_sha256")
            want = _graph_contract_sha256(onnx_gc)
            if onnx_sha != want:
                raise ValueError(
                    f"{self.path.name}: ONNX graph_contract_sha256 mismatch ({onnx_sha[:16]} != {want[:16]})"
                )

        sc_gc = None
        sc_sha = None
        sidecar = self.path.with_suffix(".json")
        if sidecar.is_file():
            try:
                sc = json.loads(sidecar.read_text(encoding="utf-8"))
                sc_gc = sc.get("graph_contract")
                sc_sha = sc.get("graph_contract_sha256")
            except ValueError as exc:
                raise ValueError(f"{sidecar.name}: invalid JSON ({exc})") from exc
        if sc_gc is not None or sc_sha is not None:
            if not isinstance(sc_gc, dict) or not sc_sha:
                raise ValueError(f"{sidecar.name}: sidecar missing graph_contract or graph_contract_sha256")
            want = _graph_contract_sha256(sc_gc)
            if sc_sha != want:
                raise ValueError(
                    f"{sidecar.name}: sidecar graph_contract_sha256 mismatch ({sc_sha[:16]} != {want[:16]})"
                )
        if onnx_sha and sc_sha and onnx_sha != sc_sha:
            raise ValueError(
                f"{self.path.name}: ONNX graph_contract_sha256 ({onnx_sha[:16]}) != sidecar ({sc_sha[:16]})"
            )

        gc = onnx_gc if isinstance(onnx_gc, dict) else sc_gc
        if isinstance(gc, dict):
            obs_norm = str(gc.get("obs_norm") or "none")
            action_space = str(gc.get("action_space") or "raw_action")
            if obs_norm not in ("none", "rms"):
                raise ValueError(f"{self.path.name}: unsupported graph_contract obs_norm={obs_norm!r}")
            if action_space not in ("raw_action", "joint_targets"):
                raise ValueError(f"{self.path.name}: unsupported graph_contract action_space={action_space!r}")
            self.graph_contract = gc
            self.graph_contract_sha256 = onnx_sha or sc_sha
            self.obs_norm = obs_norm
            self.action_space = action_space

    def infer(self, obs: np.ndarray) -> np.ndarray:
        """Returns a (A,) float32 view into the internal output buffer (copy it if you keep it)."""
        t0 = time.perf_counter()
        np.copyto(self._obs_view, obs, casting="unsafe")
        if self._io is not None:
            self.session.run_with_iobinding(self._io)
        else:
            out = self.session.run([self.output_name], {self.input_name: self.obs_buf})[0]
            np.copyto(self.act_buf, out)
        self.infer_count += 1
        self.last_infer_ms = (time.perf_counter() - t0) * 1e3
        return self._act_view

    def infer_batch(self, obs: np.ndarray) -> np.ndarray:
        """(T, N) -> (T, A). Uses one batched run when the graph has a dynamic batch dim."""
        obs = np.ascontiguousarray(obs, dtype=np.float32)
        if obs.ndim == 1:
            obs = obs[None]
        if self.batch_dynamic:
            return self.session.run([self.output_name], {self.input_name: obs})[0]
        return np.stack([self.infer(o).copy() for o in obs])

    def __call__(self, obs: np.ndarray) -> np.ndarray:
        return self.infer(obs)

    def warmup(self, n: int = 5) -> None:
        for _ in range(n):
            self.infer(np.zeros(self.num_obs, dtype=np.float32))


def _last_static_dim(shape: list, what: str) -> int:
    d = shape[-1]
    if not isinstance(d, int):
        raise ValueError(f"ONNX {what} last dim must be static, got {shape}")
    return int(d)


# ============================================================================
class ObservationBuilder:
    """Assemble the observation vector from ``deploy.observations`` in order.

    Supported terms: joint_pos_rel, joint_vel, joint_vel_rel, last_action, command,
    base_ang_vel, projected_gravity, gait_phase (param ``period``, default 0.8 s).
    Optional per-term params: ``scale`` (float), ``joints`` (explicit joint list)."""

    def __init__(self, deploy: DeployConfig, joint_map: JointMap):
        self.deploy = deploy
        self.jm = joint_map
        self.act_idx = joint_map.indices_of(deploy.joint_names)
        self.num_actions = len(self.act_idx)
        self.command_dim = deploy.command_dim
        self._plan: List[tuple] = []
        offset = 0
        for term in deploy.observations:
            name = term.name
            p = term.params
            scale = float(p.get("scale", 1.0))
            if name in ("joint_pos_rel", "joint_vel", "joint_vel_rel"):
                if p.get("joints"):
                    idx = joint_map.indices_of(p["joints"])
                    defaults = joint_map.defaults[idx].copy()
                else:
                    idx = self.act_idx
                    defaults = np.asarray(deploy.default_joint_pos, dtype=np.float64)
                size = len(idx) if term.size < 0 else term.size
                if size != len(idx):
                    raise ValueError(f"{name}: size {size} but {len(idx)} joints")
                self._plan.append((name, slice(offset, offset + size), idx, defaults, scale))
            elif name == "last_action":
                size = self.num_actions if term.size < 0 else term.size
                if size != self.num_actions:
                    raise ValueError(f"last_action size {size} != num_actions {self.num_actions}")
                self._plan.append((name, slice(offset, offset + size), None, None, scale))
            elif name == "command":
                size = self.command_dim if term.size < 0 else term.size
                if size != self.command_dim:
                    raise ValueError(f"command size {size} != sum(commands) {self.command_dim}")
                self._plan.append((name, slice(offset, offset + size), None, None, scale))
            elif name in ("base_ang_vel", "projected_gravity"):
                size = 3
                self._plan.append((name, slice(offset, offset + size), None, None, scale))
            elif name == "gait_phase":
                size = 2
                period = float(p.get("period", 0.8))
                self._plan.append((name, slice(offset, offset + size), None, period, scale))
            else:
                raise ValueError(f"unknown observation term {name!r}")
            offset += size
        self.num_obs = offset
        if deploy.num_obs and deploy.num_obs != offset:
            raise ValueError(f"deploy.num_obs={deploy.num_obs} but terms sum to {offset}")
        self.obs = np.zeros(self.num_obs, dtype=np.float32)
        self._gravity = np.array([0.0, 0.0, -1.0])

    @property
    def term_slices(self) -> Dict[str, slice]:
        return {name: sl for name, sl, *_ in self._plan}

    def build(
        self, state: LowStateData, last_action: np.ndarray, command: Optional[np.ndarray] = None, t: float = 0.0
    ) -> np.ndarray:
        obs = self.obs
        for name, sl, idx, aux, scale in self._plan:
            if name == "joint_pos_rel":
                obs[sl] = (state.q[idx] - aux) * scale
            elif name == "joint_vel" or name == "joint_vel_rel":
                obs[sl] = state.dq[idx] * scale
            elif name == "last_action":
                obs[sl] = last_action * scale
            elif name == "command":
                if command is None:
                    obs[sl] = 0.0
                else:
                    obs[sl] = np.asarray(command, dtype=np.float32)[: sl.stop - sl.start] * scale
            elif name == "base_ang_vel":
                obs[sl] = state.gyro * scale
            elif name == "projected_gravity":
                obs[sl] = state.projected_gravity() * scale
            elif name == "gait_phase":
                ph = 2.0 * math.pi * t / aux
                obs[sl.start] = math.sin(ph) * scale
                obs[sl.start + 1] = math.cos(ph) * scale
        return obs


# ============================================================================
class TrajectoryLogger:
    """Collects per-step arrays and writes ``<stem>.npz`` + ``<stem>.csv``."""

    def __init__(
        self,
        log_dir: str | Path = LOGS_DIR,
        stem: Optional[str] = None,
        joint_names: Optional[List[str]] = None,
        write_csv: bool = True,
    ):
        self.log_dir = Path(log_dir)
        self.stem = stem or f"traj_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
        self.joint_names = joint_names
        self.write_csv = write_csv
        self.rows: Dict[str, List[np.ndarray]] = {
            k: [] for k in ("t", "q", "dq", "tau", "target_q", "action", "obs", "command", "kp", "kd", "flags")
        }
        self.meta: Dict[str, object] = {}

    def add(
        self,
        t: float,
        state: LowStateData,
        target_q: np.ndarray,
        action: np.ndarray,
        obs: np.ndarray,
        command: Optional[np.ndarray],
        kp: np.ndarray,
        kd: np.ndarray,
        report: Optional[SafetyReport] = None,
    ) -> None:
        r = self.rows
        r["t"].append(np.float64(t))
        r["q"].append(state.q.astype(np.float64, copy=True))
        r["dq"].append(state.dq.astype(np.float64, copy=True))
        r["tau"].append(state.tau.astype(np.float64, copy=True))
        r["target_q"].append(np.asarray(target_q, dtype=np.float64).copy())
        r["action"].append(np.asarray(action, dtype=np.float64).copy())
        r["obs"].append(np.asarray(obs, dtype=np.float32).copy())
        r["command"].append(np.zeros(0) if command is None else np.asarray(command, dtype=np.float64).copy())
        r["kp"].append(np.asarray(kp, dtype=np.float64).copy())
        r["kd"].append(np.asarray(kd, dtype=np.float64).copy())
        flags = 0
        if report is not None:
            flags = (
                (1 if report.tripped else 0)
                | (2 if report.stale else 0)
                | (4 if report.limit_clipped.any() else 0)
                | (8 if report.slew_limited.any() else 0)
                | (16 if report.torque_clipped.any() else 0)
                | (32 if report.accel_flag.any() else 0)
            )
        r["flags"].append(np.int64(flags))

    def __len__(self) -> int:
        return len(self.rows["t"])

    def save(self) -> Dict[str, Path]:
        self.log_dir.mkdir(parents=True, exist_ok=True)
        out: Dict[str, Path] = {}
        if not self.rows["t"]:
            return out
        arrays = {k: np.stack(v) if len(v) and np.ndim(v[0]) > 0 else np.asarray(v) for k, v in self.rows.items()}
        if self.joint_names:
            arrays["joint_names"] = np.array(self.joint_names)
        for k, v in self.meta.items():
            arrays[f"meta_{k}"] = np.asarray(v)
        npz = self.log_dir / f"{self.stem}.npz"
        np.savez_compressed(npz, **arrays)
        out["npz"] = npz
        if self.write_csv:
            csv_path = self.log_dir / f"{self.stem}.csv"
            names = self.joint_names or [f"j{i}" for i in range(arrays["q"].shape[1])]
            header = (
                ["t"]
                + [f"q_{n}" for n in names]
                + [f"dq_{n}" for n in names]
                + [f"target_{n}" for n in names]
                + [f"action_{i}" for i in range(arrays["action"].shape[1])]
                + [f"cmd_{i}" for i in range(arrays["command"].shape[1])]
                + ["flags"]
                + [f"obs_{i}" for i in range(arrays["obs"].shape[1])]
            )
            with open(csv_path, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(header)
                for i in range(len(arrays["t"])):
                    w.writerow(
                        [f"{arrays['t'][i]:.4f}"]
                        + [f"{x:.6f}" for x in arrays["q"][i]]
                        + [f"{x:.6f}" for x in arrays["dq"][i]]
                        + [f"{x:.6f}" for x in arrays["target_q"][i]]
                        + [f"{x:.6f}" for x in arrays["action"][i]]
                        + [f"{x:.6f}" for x in arrays["command"][i]]
                        + [int(arrays["flags"][i])]
                        + [f"{x:.6f}" for x in arrays["obs"][i]]
                    )
            out["csv"] = csv_path
        return out


# ============================================================================
def build_interface(
    target: str,
    joint_map: JointMap,
    scene: str = "stand",
    iface: Optional[str] = None,
    dry_run: bool = False,
    render: bool = False,
    policy_dt: float = 0.02,
    **kw,
) -> RobotHardwareInterface:
    target = target.lower()
    if target in ("sim", "mujoco"):
        from ..interfaces.mujoco_interface import MujocoInterface

        return MujocoInterface(joint_map, scene=scene, policy_dt=policy_dt, render=render, **kw)
    if target == "real":
        from ..interfaces.unitree_interface import UnitreeSDK2Interface

        return UnitreeSDK2Interface(joint_map, network_interface=iface, dry_run=dry_run, **kw)
    raise ValueError(f"unknown target {target!r}; choose sim|real")


class PolicyRunner:
    """Fixed-rate control loop (``deploy.step_dt``, 50 Hz by default)."""

    SHUTDOWN_DAMPING_S = 0.5  # real robot: damping is repeated this long, so one lost message cannot leave it stiff
    SLOW_LOOP_FRAC = 0.9  # warn when a second of the loop ran below this share of the brain's rate

    def __init__(
        self,
        interface: RobotHardwareInterface,
        policy: OnnxPolicy,
        deploy: DeployConfig,
        joint_map: Optional[JointMap] = None,
        command_fn: Optional[CommandFn] = None,
        safety: Optional[SafetyGuard] = None,
        log_dir: Optional[str | Path] = LOGS_DIR,
        log_stem: Optional[str] = None,
        realtime: bool = True,
        status_hz: float = 2.0,
        status_fn: Optional[Callable[[dict], None]] = None,
        exit_on_trip: bool = True,
        hold_non_policy_joints: bool = True,
        auto_reset: Optional[bool] = None,
        workspace_radius_m: float = 3.0,
        workspace_min_z_m: float = 0.25,
        posture_clock=None,
        active_joints: Optional[list[str]] = None,
        balance_policy: Optional[OnnxPolicy] = None,
        balance_hold_s: float = 3.0,
        blend_s: float = 0.25,
        quiet_tilt_deg: float = 10.0,
        quiet_ang_vel: float = 0.6,
        recover_tilt_deg: float = 18.0,
    ):
        self.itf = interface
        # UNITE posture brain (R49): the command floats carry the skill command, latched at cycle boundaries, and
        # the gait-phase slot carries the skill's cycle clock (configs.postures.PostureClock); None = standing
        self.posture_clock = posture_clock
        self.policy = policy
        self.deploy = deploy
        self.balance_policy = balance_policy
        self.balance_hold_s = max(0.0, float(balance_hold_s))
        self.blend_s = max(0.05, float(blend_s))
        self.quiet_tilt_deg = float(quiet_tilt_deg)
        self.quiet_ang_vel = float(quiet_ang_vel)
        self.recover_tilt_deg = float(recover_tilt_deg)
        self.balance_role = None
        self.balance_last_action: Optional[np.ndarray] = None
        self.phase = "balance_pre" if balance_policy is not None else "stage"
        self.phase_history: List[str] = [self.phase]
        self._phase_t0 = 0.0
        self._skill_duration_s: Optional[float] = None
        self._quiet_wait_limit_s = self.balance_hold_s + 3.0
        self._skill_started = False
        self._recovered_early = False
        self.jm = joint_map or interface.joint_map
        self.command_fn = command_fn
        self.safety = safety or SafetyGuard(self.jm, SafetyConfig())
        self.timing = LoopTimingStats()
        self.realtime = realtime
        self.status_hz = status_hz
        self.status_fn = status_fn or (lambda d: print(format_status(d), flush=True))
        self.exit_on_trip = exit_on_trip
        # Reset logic: simulated targets reset to the home keyframe on a safety trip or when the root leaves
        # the workspace (radius around the origin, minimum pelvis height). Real hardware never auto-resets:
        # it damps and exits.
        self.auto_reset = bool(getattr(interface, "is_simulation", False)) if auto_reset is None else auto_reset
        self.workspace_radius_m = float(workspace_radius_m)
        self.workspace_min_z_m = float(workspace_min_z_m)
        self.reset_count = 0
        self.dt = float(deploy.step_dt)

        self.role = role_interface.for_policy(policy, self.jm)
        if self.balance_policy is not None:
            self.balance_role = role_interface.for_policy(self.balance_policy, self.jm)
            if self.balance_role is None or self.balance_role.foreign:
                raise ValueError("balance_policy must be a non-foreign UNITE role policy for this robot")
            self.balance_last_action = np.zeros(self.balance_role.n_action, dtype=np.float32)
        if self.role is None:
            problems = deploy.validate(self.jm)
            if problems:
                raise ValueError("deploy.yaml invalid:\n  " + "\n  ".join(problems))
            if policy.num_obs != deploy.num_obs or policy.num_actions != deploy.num_actions:
                raise ValueError(
                    f"ONNX io ({policy.num_obs}->{policy.num_actions}) != deploy "
                    f"({deploy.num_obs}->{deploy.num_actions})"
                )
        elif deploy.num_obs and deploy.num_obs != self.role.n_obs:
            raise ValueError(
                f"deploy.yaml declares num_obs={deploy.num_obs}; this is a role policy ({self.role.n_obs} obs). "
                "The role layout comes from contract.json, not from observations terms."
            )

        self.act_idx = (
            np.arange(self.jm.num_joints, dtype=int) if self.role is not None else deploy.policy_indices(self.jm)
        )
        configured_passive = deploy.passive_indices(self.jm)
        self.active_joint_names = (
            list(active_joints) if active_joints is not None else [self.jm.names[i] for i in range(self.jm.num_joints)]
        )
        if active_joints is not None:
            unknown = sorted(set(active_joints) - set(self.jm.names))
            if unknown:
                raise ValueError(f"unknown active joints: {', '.join(unknown)}")
            if not active_joints:
                raise ValueError("active_joints cannot be empty")
            selected = set(self.jm.indices_of(active_joints))
            masked_policy = np.asarray([i for i in self.act_idx if i not in selected], dtype=int)
            self.passive_idx = np.unique(np.concatenate((configured_passive, masked_policy))).astype(int)
        else:
            self.passive_idx = configured_passive
        self.default_act = (
            self.role.action.q_default.copy()
            if self.role is not None
            else np.asarray(deploy.default_joint_pos, dtype=np.float64)
        )
        self.scale_act = (
            self.role.action.scale.copy()
            if self.role is not None
            else np.asarray(deploy.action_scale, dtype=np.float64)
        )
        self.clip_act = None if deploy.action_clip is None else np.asarray(deploy.action_clip, dtype=np.float64)
        self.soft_lo, self.soft_hi = self.jm.soft_limits(self.safety.cfg.soft_limit_fraction)

        if self.role is not None:
            self.kp_full = self.role.kp.copy()
            self.kd_full = self.role.kd.copy()
        else:
            self.kp_full = self.jm.kp.copy()
            self.kd_full = self.jm.kd.copy()
            self.kp_full[self.act_idx] = deploy.kp
            self.kd_full[self.act_idx] = deploy.kd
        self.kp_full[self.passive_idx] = 0.0
        self.kd_full[self.passive_idx] = (
            deploy.passive_kd if deploy.passive_kd is not None else self.jm.kd[self.passive_idx]
        )
        self.hold_full = self.jm.defaults.copy()
        self.hold_non_policy = hold_non_policy_joints

        self.obs_builder = None if self.role is not None else ObservationBuilder(deploy, self.jm)
        self.last_action = np.zeros(deploy.num_actions, dtype=np.float32)
        self.command = np.zeros(deploy.command_dim)
        self.logger = TrajectoryLogger(log_dir, log_stem, joint_names=self.jm.names) if log_dir else None
        if self.logger is not None:
            self.logger.meta["policy_name"] = deploy.policy_name
            self.logger.meta["step_dt"] = self.dt

        self.step_count = 0
        self.t_elapsed = 0.0
        self.tripped = False
        self.last_report: Optional[SafetyReport] = None
        self.last_state: Optional[LowStateData] = None
        self.last_target = self.hold_full.copy()
        self.loop_hz = 0.0
        self.loop_hz_min: Optional[float] = None  # slowest full second of this run (realtime only)
        self.slow_seconds = 0
        self._stop = threading.Event()

    # ------------------------------------------------------------------ helpers
    def _state_age(self) -> Optional[float]:
        """Seconds since the robot's last reading arrived; None on an interface without that clock (the twin)."""
        age = getattr(self.itf, "state_age_s", None)
        return None if age is None else float(age)

    @property
    def _drives_hardware(self) -> bool:
        return (
            not getattr(self.itf, "is_simulation", False)
            and not getattr(self.itf, "dry_run", False)
            and not getattr(self.itf, "observe_only", False)
        )

    def ramp_to(
        self,
        target_q: np.ndarray,
        duration_s: float = 3.0,
        stop_event: Optional[threading.Event] = None,
        rate_hz: float = 250.0,
    ) -> bool:
        """Move from the current pose to ``target_q`` over ``duration_s`` (linear, like the Unitree examples' stage 1)
        with every step through ``self.safety``: tilt, stale state, soft limits, slew and torque caps, the same guard
        the policy loop then keeps using (so its first tick is slew-limited from where the ramp ended). Returns False
        when the guard tripped (damping was sent; the caller must not start the policy) or the operator stopped it."""
        target_q = np.asarray(target_q, dtype=np.float64)
        q0 = self.itf.get_low_state().q.copy()
        dt = 1.0 / float(rate_hz)
        steps = max(1, int(round(float(duration_s) / dt)))
        t_next = time.perf_counter()
        prev_phase = self.phase
        self.phase = "ramp"
        next_status = 0.0
        try:
            for k in range(1, steps + 1):
                if stop_event is not None and stop_event.is_set():
                    return False
                state = self.itf.get_low_state()
                self.last_state = state
                r = k / steps
                goal = (1.0 - r) * q0 + r * target_q
                goal[self.passive_idx] = state.q[self.passive_idx]
                safe_q, rep = self.safety.apply(
                    goal, state, self.kp_full, self.kd_full, t=state.timestamp, state_age_s=self._state_age()
                )
                self.itf.send_low_cmd(safe_q, rep.kp, rep.kd)
                self.itf.tick()
                self.last_report, self.last_target = rep, safe_q
                ramp_t = k * dt
                self.t_elapsed = ramp_t
                if rep.tripped:
                    self.tripped = True
                    if self.status_hz > 0:
                        self.status_fn(self.status())
                    log.error("SAFETY TRIP while moving to the start pose: %s -- damping", rep.trip_reason)
                    return False
                if self.status_hz > 0 and (ramp_t >= next_status or k == steps):
                    next_status = ramp_t + 1.0 / self.status_hz
                    self.status_fn(self.status())
                if self.realtime and self._drives_hardware:
                    t_next += dt
                    slack = t_next - time.perf_counter()
                    if slack > 0:
                        time.sleep(slack)
            return True
        finally:
            self.phase = prev_phase

    def _set_phase(self, next_phase: str, t: float) -> None:
        if self.phase != next_phase:
            self.phase = next_phase
            self._phase_t0 = t
            self.phase_history.append(next_phase)
            log.info("balance handoff phase -> %s at t=%.2fs", next_phase, t)

    @staticmethod
    def _tilt_deg(state: LowStateData) -> float:
        r, p, _ = np.degrees(state.rpy())
        return float(math.hypot(float(r), float(p)))

    def _infer_skill(self, state: LowStateData, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        if self.command_fn is not None:
            self.command = np.asarray(self.command_fn(t, state), dtype=np.float64)
        if self.role is not None and self.posture_clock is not None:
            self.posture_clock.request(self.command)
            self.command = self.posture_clock.latched.copy()
            obs = self.role.build(state, self.last_action, self.command, self.posture_clock.phase, gait_period_s=1.0)
        elif self.role is not None:
            obs = self.role.build(state, self.last_action, self.command, t)
        else:
            obs = self.obs_builder.build(state, self.last_action, self.command, t)
        action = self.policy.infer(obs).copy()
        baked_targets = getattr(self.policy, "action_space", "raw_action") == "joint_targets"
        if baked_targets:
            if self.role is not None:
                target = self.role.targets_from_joint_targets(action)
                action = self.role.raw_action_from_joint_targets(action)
            else:
                target_act = np.clip(action.astype(np.float64), self.soft_lo[self.act_idx], self.soft_hi[self.act_idx])
                target = self.hold_full.copy() if self.hold_non_policy else state.q.copy()
                target[self.act_idx] = target_act
                safe_scale = np.where(np.abs(self.scale_act) > 1e-8, self.scale_act, 1.0)
                action = ((target_act - self.default_act) / safe_scale).astype(np.float32)
            return target, action, obs
        if self.clip_act is not None:
            np.clip(action, -self.clip_act, self.clip_act, out=action)
        if self.role is not None:
            target = self.role.targets(action)
        else:
            target_act = self.default_act + self.scale_act * action
            target_act = np.clip(target_act, self.soft_lo[self.act_idx], self.soft_hi[self.act_idx])
            target = self.hold_full.copy() if self.hold_non_policy else state.q.copy()
            target[self.act_idx] = target_act
        return target, action, obs

    def _infer_balance(self, state: LowStateData, t: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        assert (
            self.balance_policy is not None and self.balance_role is not None and self.balance_last_action is not None
        )
        zero_cmd = np.zeros(3, dtype=np.float64)
        obs = self.balance_role.build(state, self.balance_last_action, zero_cmd, t)
        action = self.balance_policy.infer(obs).copy()
        target = self.balance_role.targets(action)
        return target, action, obs

    # ------------------------------------------------------------------ loop
    def step_once(self, t: float) -> dict:
        t_tick0 = time.perf_counter()
        state = self.itf.get_low_state()
        self.last_state = state

        if self.balance_policy is None:
            target, action, obs = self._infer_skill(state, t)
            self.last_action[:] = action
            if self.posture_clock is not None:
                self.posture_clock.advance(self.dt)
        else:
            dt_phase = t - self._phase_t0
            tilt = self._tilt_deg(state)
            ang_vel = float(np.linalg.norm(state.gyro))
            if self.phase == "balance_pre":
                if dt_phase >= self.balance_hold_s:
                    if tilt <= self.quiet_tilt_deg and ang_vel <= self.quiet_ang_vel:
                        self._skill_started = True
                        self._set_phase("blend_in", t)
                        dt_phase = 0.0
                    elif dt_phase >= self._quiet_wait_limit_s:
                        log.warning(
                            "quiet-stand gate did not settle (tilt=%.1f deg, gyro=%.2f rad/s): staying in balance hold",
                            tilt,
                            ang_vel,
                        )
                        self._set_phase("balance_post", t)
                        dt_phase = 0.0
            elif self.phase == "blend_in" and dt_phase >= self.blend_s:
                self._set_phase("skill", t)
                dt_phase = 0.0
            elif self.phase == "skill":
                skill_dur = self._skill_duration_s if self._skill_duration_s is not None else float("inf")
                if tilt > self.recover_tilt_deg:
                    self._recovered_early = True
                    if self.balance_last_action is not None:
                        self.balance_last_action[:] = 0.0
                    log.warning(
                        "tilt %.1f deg > %.1f deg during skill: fast recovery to balance",
                        tilt,
                        self.recover_tilt_deg,
                    )
                    self._set_phase("blend_out", t)
                    dt_phase = 0.0
                elif dt_phase >= skill_dur:
                    self._set_phase("blend_out", t)
                    dt_phase = 0.0
            elif self.phase == "blend_out":
                blend_dur = min(self.blend_s, 0.05) if self._recovered_early else self.blend_s
                if dt_phase >= blend_dur:
                    self._set_phase("balance_post", t)
                    dt_phase = 0.0

            if self.phase in ("balance_pre", "balance_post"):
                target, b_act, obs = self._infer_balance(state, t)
                assert self.balance_last_action is not None
                self.balance_last_action[:] = b_act
                action = b_act
            elif self.phase == "blend_in":
                b_tgt, b_act, _ = self._infer_balance(state, t)
                s_tgt, s_act, obs = self._infer_skill(state, t)
                assert self.balance_last_action is not None
                self.balance_last_action[:] = b_act
                self.last_action[:] = s_act
                alpha = min(1.0, max(0.0, dt_phase / self.blend_s))
                target = (1.0 - alpha) * b_tgt + alpha * s_tgt
                action = s_act
                if self.posture_clock is not None:
                    self.posture_clock.advance(self.dt)
            elif self.phase == "skill":
                target, s_act, obs = self._infer_skill(state, t)
                self.last_action[:] = s_act
                action = s_act
                if self.posture_clock is not None:
                    self.posture_clock.advance(self.dt)
            else:  # blend_out
                b_tgt, b_act, obs = self._infer_balance(state, t)
                assert self.balance_last_action is not None
                self.balance_last_action[:] = b_act
                blend_dur = min(self.blend_s, 0.05) if self._recovered_early else self.blend_s
                alpha = min(1.0, max(0.0, dt_phase / max(blend_dur, 1e-6)))
                if self._recovered_early and alpha >= 1.0:
                    target = b_tgt
                else:
                    s_tgt, s_act, _ = self._infer_skill(state, t)
                    self.last_action[:] = s_act
                    target = (1.0 - alpha) * s_tgt + alpha * b_tgt
                action = b_act

        target[self.passive_idx] = state.q[self.passive_idx]

        safe_q, rep = self.safety.apply(
            target, state, self.kp_full, self.kd_full, t=state.timestamp, state_age_s=self._state_age()
        )
        self.itf.send_low_cmd(safe_q, rep.kp, rep.kd)
        self.itf.tick()

        self.last_report = rep
        self.last_target = safe_q
        self.tripped = rep.tripped
        if self.logger is not None:
            self.logger.add(t, state, safe_q, action, obs, self.command, rep.kp, rep.kd, rep)
        self.timing.record(
            (time.perf_counter() - t_tick0) * 1e3,
            self.policy.last_infer_ms,
            budget_ms=self.dt * 1e3,
        )
        self.step_count += 1
        return {
            "t": t,
            "state": state,
            "target": safe_q,
            "action": action,
            "report": rep,
            "command": self.command,
            "phase": self.phase,
        }

    def run(self, duration_s: Optional[float] = None, stop_event: Optional[threading.Event] = None) -> dict:
        stop = stop_event or self._stop
        self.policy.warmup()
        if self.balance_policy is not None:
            self.balance_policy.warmup()
            self._skill_duration_s = duration_s
            self.phase = "balance_pre"
            self.phase_history = ["balance_pre"]
            self._phase_t0 = 0.0
            self._skill_started = False
            self._recovered_early = False
            total_budget_s = (
                None if duration_s is None else float(duration_s) + 2.0 * self.balance_hold_s + 2.0 * self.blend_s + 3.0
            )
        else:
            total_budget_s = duration_s
        t_start = time.perf_counter()
        next_tick = t_start
        next_status = 0.0  # in loop time, so --no-realtime runs report too
        trip_since: Optional[float] = None
        hz_count, hz_t0 = 0, t_start
        try:
            while not stop.is_set():
                now = time.perf_counter()
                self.t_elapsed = now - t_start if self.realtime else self.step_count * self.dt
                if self.balance_policy is not None:
                    if self.phase == "balance_post" and (self.t_elapsed - self._phase_t0) >= self.balance_hold_s:
                        break
                    if total_budget_s is not None and self.t_elapsed >= total_budget_s:
                        break
                elif total_budget_s is not None and self.t_elapsed >= total_budget_s:
                    break
                info = self.step_once(self.t_elapsed)
                hz_count += 1
                if self.auto_reset:
                    reason = info["report"].trip_reason if self.tripped else self.out_of_workspace(info["state"])
                    if reason:
                        self.reset_episode(reason)
                        trip_since = None
                        continue
                if self.tripped:
                    if trip_since is None:
                        trip_since = self.t_elapsed
                        log.error("SAFETY TRIP: %s -- damping", info["report"].trip_reason)
                    if self.exit_on_trip and (self.t_elapsed - trip_since) > 0.5:
                        break
                if now - hz_t0 >= 1.0:
                    self.loop_hz = hz_count / (now - hz_t0)
                    hz_count, hz_t0 = 0, now
                    if self.realtime:
                        self.loop_hz_min = (
                            self.loop_hz if self.loop_hz_min is None else min(self.loop_hz_min, self.loop_hz)
                        )
                        if self.loop_hz < self.SLOW_LOOP_FRAC / self.dt:
                            self.slow_seconds += 1
                            if self.slow_seconds == 1 or self.slow_seconds % 10 == 0:
                                log.warning(
                                    "loop ran at %.0f Hz, below the brain's %.0f Hz (%d slow second(s) so far): "
                                    "the robot does not see the motion the brain was trained for",
                                    self.loop_hz, 1.0 / self.dt, self.slow_seconds,
                                )  # fmt: skip
                if self.status_hz > 0 and self.t_elapsed >= next_status:
                    next_status = self.t_elapsed + 1.0 / self.status_hz
                    self.status_fn(self.status())
                if self.realtime:
                    next_tick += self.dt
                    slack = next_tick - time.perf_counter()
                    if slack > 0:
                        time.sleep(slack)
                    elif slack < -self.dt:
                        next_tick = time.perf_counter()  # fell behind; resync
        finally:
            self.shutdown()
        return self.status()

    def out_of_workspace(self, state: LowStateData) -> Optional[str]:
        pos = state.extras.get("root_pos") if state.extras else None
        if pos is None:
            return None
        r = float(np.hypot(pos[0], pos[1]))
        if r > self.workspace_radius_m:
            return f"root left workspace (r={r:.2f} m > {self.workspace_radius_m} m)"
        if pos[2] < self.workspace_min_z_m:
            return f"root below workspace floor (z={pos[2]:.2f} m < {self.workspace_min_z_m} m)"
        return None

    def reset_episode(self, reason: str) -> None:
        """Simulation only: back to the home keyframe, clear policy and safety state, keep running."""
        self.reset_count += 1
        log.warning("AUTO-RESET #%d: %s", self.reset_count, reason)
        reset = getattr(self.itf, "reset", None)
        if reset is not None:
            reset()
        self.safety.reset()
        self.last_action[:] = 0.0
        self.tripped = False

    def stop(self) -> None:
        self._stop.set()

    def shutdown(self) -> dict:
        paths: dict = {}
        try:
            if self.itf.connected:
                # the twin: three ticks. The robot: repeated for SHUTDOWN_DAMPING_S, so a lost message cannot leave
                # the motors holding the last stiff target after this process stops publishing
                hold_s = self.SHUTDOWN_DAMPING_S if self._drives_hardware else 0.0
                t_end = time.monotonic() + hold_s
                sent = 0
                while sent < 3 or time.monotonic() < t_end:
                    self.itf.send_damping()
                    self.itf.tick()
                    sent += 1
                    if hold_s:
                        time.sleep(0.004)
        except Exception as exc:  # pragma: no cover
            log.warning("damping on shutdown failed: %s", exc)
        if self.logger is not None and len(self.logger):
            paths = self.logger.save()
            if paths:
                log.info("trajectory log: %s", paths.get("npz"))
            self.logger = None
        return paths

    def status(self) -> dict:
        st = self.last_state
        rep = self.last_report
        base = None
        if st is not None and st.extras and "root_pos" in st.extras and "root_quat" in st.extras:
            base = {
                "pos": [round(float(v), 4) for v in st.extras["root_pos"]],
                "quat": [round(float(v), 4) for v in st.extras["root_quat"]],
            }
        return {
            "t": self.t_elapsed,
            "steps": self.step_count,
            "hz": self.loop_hz,
            "hz_min": self.loop_hz_min,
            "slow_seconds": self.slow_seconds,
            "infer_ms": self.policy.last_infer_ms,
            "loop_timing": self.timing.summary(budget_ms=self.dt * 1e3),
            "command": self.command.copy(),
            "q_act": None if st is None else st.q[self.act_idx].copy(),
            "target_act": self.last_target[self.act_idx].copy(),
            "safety": "n/a" if rep is None else rep.summary(),
            "tripped": self.tripped,
            "resets": self.reset_count,
            "rpy_deg": None if st is None else np.degrees(st.rpy()),
            "base": base,
            "role_interface": self.role is not None,
            "foreign_policy": bool(self.role is not None and self.role.foreign),
            "trained_for": None if self.role is None else self.role.trained_for,
            "phase": self.phase,
            "phase_history": list(self.phase_history),
            "skill_started": self._skill_started if self.balance_policy is not None else True,
            "recovered_early": self._recovered_early,
        }


def format_status(d: dict) -> str:
    cmd = " ".join(f"{c:+.2f}" for c in d["command"]) if len(d["command"]) else "-"
    q = "-" if d["q_act"] is None else " ".join(f"{x:+.2f}" for x in d["q_act"])
    tq = " ".join(f"{x:+.2f}" for x in d["target_act"])
    return (
        f"t={d['t']:7.2f}s step={d['steps']:6d} {d['hz']:5.1f}Hz inf={d['infer_ms']:.2f}ms "
        f"cmd=[{cmd}] q=[{q}] q*=[{tq}] safety={d['safety']}"
    )


def load_policy_bundle(onnx_path: str | Path, deploy_path: Optional[str | Path] = None, use_cuda: bool = False):
    """Return ``(OnnxPolicy, DeployConfig)`` for a policy directory."""
    onnx_path = Path(onnx_path)
    deploy = DeployConfig.load(deploy_path or find_deploy_yaml(onnx_path))
    policy = OnnxPolicy(onnx_path, use_cuda=use_cuda)
    return policy, deploy
