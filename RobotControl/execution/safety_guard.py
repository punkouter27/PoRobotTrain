"""Pure-numpy safety layer between a policy and the motors.

Checks, in order:

0. robot state staleness       (the last robot reading older than ``max_state_age_s`` -> trip; only when the
                                 caller passes ``state_age_s``, i.e. on the real robot)
1. command staleness watchdog  (no new target within ``stale_after_s`` -> hold last)
2. per-joint soft-limit clip    (``soft_limit_fraction`` of the range about its centre)
3. slew-rate limiter            (max rad/s per joint; default 6 arms/head, 10 legs/waist; a state whose timestamp
                                 did not advance allows no step, so a frozen reading can never lift the limit)
4. torque estimate clip         (|kp * (q* - q)| <= effort  -> move q* towards q)
5. joint acceleration estimate  (> ``max_accel`` rad/s^2 -> flag; trip optional)
6. base tilt from the IMU       (roll or pitch > ``max_tilt_deg`` -> trip; with ``up_axis_body`` set - a UNITE
                                 posture such as supine - the angle between that body axis and true up instead,
                                 so a robot lying on its back is "level" and rolling or sitting up trips)

On a trip (latched until :meth:`reset`) the guard returns a damping-only command:
``target = current q``, ``kp = 0``, ``kd = trip_kd``.
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field
from typing import Optional, Sequence, Tuple

import numpy as np

from ..configs.joint_map import SOFT_LIMIT_FRACTION, JointMap
from ..interfaces.base_interface import LowStateData, quat_to_rpy


@dataclass
class SafetyConfig:
    soft_limit_fraction: float = SOFT_LIMIT_FRACTION
    max_slew_arms_head: float = 6.0  # rad/s
    max_slew_legs_waist: float = 10.0  # rad/s
    max_accel: float = 80.0  # rad/s^2
    trip_on_accel: bool = False
    max_tilt_deg: float = 25.0
    check_tilt: bool = True
    # the body axis that points up in the posture the robot is held in (None = upright: roll/pitch from the IMU)
    up_axis_body: Optional[Tuple[float, float, float]] = None
    torque_clip: bool = True
    effort_frac: float = 1.0  # torque cap as a share of the joint-map effort (a posture skill's max_torque_frac)
    stale_after_s: float = 0.1
    trip_on_stale: bool = False
    # the robot's own reading: older than this and the loop is running blind (the stand behaviours abort at 0.1 s too)
    max_state_age_s: float = 0.1
    max_loop_dt_s: Optional[float] = None  # optional control-loop overrun watchdog (e.g. 0.04 s for 50 Hz)
    trip_on_overrun: bool = False
    max_joint_vel: Optional[float] = None  # optional measured |dq| rad/s safety cap
    trip_on_vel: bool = False
    trip_ramp_ticks: int = 1  # 1 = immediate kp=0 on trip tick; >1 = linear kp ramp-down over N ticks
    latch_trips: bool = True
    max_slew: Optional[np.ndarray] = None  # explicit per-joint override
    trip_kd: Optional[np.ndarray] = None  # damping used after a trip (default: joint map kd)


@dataclass
class SafetyReport:
    tripped: bool = False
    trip_reason: Optional[str] = None
    stale: bool = False
    overrun: bool = False
    limit_clipped: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=bool))
    slew_limited: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=bool))
    torque_clipped: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=bool))
    accel_flag: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=bool))
    vel_flag: np.ndarray = field(default_factory=lambda: np.zeros(0, dtype=bool))
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    tilt_deg: float = 0.0
    max_accel: float = 0.0
    kp: np.ndarray = field(default_factory=lambda: np.zeros(0))
    kd: np.ndarray = field(default_factory=lambda: np.zeros(0))
    dt: float = 0.0

    @property
    def any_flag(self) -> bool:
        return bool(
            self.tripped
            or self.stale
            or self.overrun
            or self.limit_clipped.any()
            or self.slew_limited.any()
            or self.torque_clipped.any()
            or self.accel_flag.any()
            or self.vel_flag.any()
        )

    def summary(self) -> str:
        if self.tripped:
            return f"TRIP:{self.trip_reason}"
        parts = []
        if self.stale:
            parts.append("stale")
        if self.overrun:
            parts.append("overrun")
        if self.limit_clipped.any():
            parts.append(f"lim{np.flatnonzero(self.limit_clipped).tolist()}")
        if self.slew_limited.any():
            parts.append(f"slew{np.flatnonzero(self.slew_limited).tolist()}")
        if self.torque_clipped.any():
            parts.append(f"tau{np.flatnonzero(self.torque_clipped).tolist()}")
        if self.accel_flag.any():
            parts.append(f"acc{np.flatnonzero(self.accel_flag).tolist()}")
        if self.vel_flag.any():
            parts.append(f"vel{np.flatnonzero(self.vel_flag).tolist()}")
        return " ".join(parts) if parts else "ok"


class LoopTimingStats:
    """Rolling control-loop latency/jitter histogram (p50/p95/p99/max) for real-robot diagnostics."""

    def __init__(self, maxlen: int = 2000):
        self._loop_ms: deque[float] = deque(maxlen=max(1, int(maxlen)))
        self._infer_ms: deque[float] = deque(maxlen=max(1, int(maxlen)))
        self.overrun_count: int = 0

    def record(self, loop_ms: float, infer_ms: float = 0.0, *, budget_ms: float = 20.0) -> None:
        if math.isfinite(loop_ms) and loop_ms >= 0.0:
            self._loop_ms.append(float(loop_ms))
            if budget_ms > 0.0 and loop_ms > budget_ms:
                self.overrun_count += 1
        if math.isfinite(infer_ms) and infer_ms >= 0.0:
            self._infer_ms.append(float(infer_ms))

    def summary(self, budget_ms: float = 20.0) -> dict:
        if not self._loop_ms:
            return {
                "samples": 0,
                "budget_ms": float(budget_ms),
                "p50_ms": 0.0,
                "p95_ms": 0.0,
                "p99_ms": 0.0,
                "max_ms": 0.0,
                "infer_p95_ms": 0.0,
                "overrun_count": int(self.overrun_count),
            }
        arr = np.asarray(self._loop_ms, dtype=np.float64)
        inf = np.asarray(self._infer_ms, dtype=np.float64) if self._infer_ms else np.zeros(1, dtype=np.float64)
        return {
            "samples": int(arr.size),
            "budget_ms": float(budget_ms),
            "p50_ms": round(float(np.percentile(arr, 50)), 3),
            "p95_ms": round(float(np.percentile(arr, 95)), 3),
            "p99_ms": round(float(np.percentile(arr, 99)), 3),
            "max_ms": round(float(np.max(arr)), 3),
            "infer_p95_ms": round(float(np.percentile(inf, 95)), 3),
            "overrun_count": int(self.overrun_count),
        }

    @staticmethod
    def from_samples(loop_ms: Sequence[float], budget_ms: float = 20.0) -> dict:
        st = LoopTimingStats(maxlen=max(1, len(loop_ms)))
        for x in loop_ms:
            st.record(float(x), budget_ms=budget_ms)
        return st.summary(budget_ms=budget_ms)


def posture_tilt_deg(quat_wxyz, up_axis_body) -> float:
    """Angle (deg) between a body-frame axis and true up: 0 when the robot lies exactly as in its start pose."""
    w, x, y, z = (float(v) for v in quat_wxyz)
    world_up_in_body = np.array([2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)])
    u = np.asarray(up_axis_body, dtype=np.float64)
    c = float(np.dot(world_up_in_body, u) / max(1e-9, float(np.linalg.norm(u))))
    return math.degrees(math.acos(min(1.0, max(-1.0, c))))


class SafetyGuard:
    def __init__(self, joint_map: JointMap, config: Optional[SafetyConfig] = None):
        self.jm = joint_map
        self.cfg = config or SafetyConfig()
        n = joint_map.num_joints
        self.n = n
        self.soft_lo, self.soft_hi = joint_map.soft_limits(self.cfg.soft_limit_fraction)
        if self.cfg.max_slew is not None:
            self.max_slew = np.broadcast_to(np.asarray(self.cfg.max_slew, dtype=np.float64), (n,)).copy()
        else:
            self.max_slew = np.full(n, self.cfg.max_slew_arms_head)
            for g in ("left_leg", "right_leg", "waist"):
                if g in joint_map.groups:
                    self.max_slew[joint_map.groups[g]] = self.cfg.max_slew_legs_waist
        if not 0.0 < float(self.cfg.effort_frac) <= 1.0:
            raise ValueError(f"effort_frac {self.cfg.effort_frac} must be in (0, 1]: the guard only tightens")
        self.trip_kd = (
            np.asarray(self.cfg.trip_kd, dtype=np.float64) if self.cfg.trip_kd is not None else joint_map.kd.copy()
        )
        self.reset()

    # ------------------------------------------------------------------ state
    def reset(self) -> None:
        self.tripped = False
        self.trip_reason: Optional[str] = None
        self._trip_ticks: int = 0
        self._last_target: Optional[np.ndarray] = None
        self._last_fresh_t: Optional[float] = None
        self._last_t: Optional[float] = None
        self._last_dq: Optional[np.ndarray] = None

    def trip(self, reason: str) -> None:
        self.tripped = True
        self.trip_reason = reason

    # ------------------------------------------------------------------ apply
    def apply(
        self,
        target_q: Optional[np.ndarray],
        state: LowStateData,
        kp: Optional[np.ndarray] = None,
        kd: Optional[np.ndarray] = None,
        t: Optional[float] = None,
        state_age_s: Optional[float] = None,
    ) -> Tuple[np.ndarray, SafetyReport]:
        """Filter ``target_q`` (policy order; ``None`` = no new target this tick).
        Returns ``(safe_target_q, report)``; ``report.kp`` / ``report.kd`` are the gains to
        send (zeros / trip_kd when tripped). ``state_age_s``: seconds since the robot's last reading arrived (the real
        interface's ``state_age_s``); None where there is no such clock (the twin)."""
        n = self.n
        t = float(state.timestamp if t is None else t)
        kp_in = self.jm.kp if kp is None else np.asarray(kp, dtype=np.float64)
        kd_in = self.jm.kd if kd is None else np.asarray(kd, dtype=np.float64)
        rep = SafetyReport(
            limit_clipped=np.zeros(n, dtype=bool),
            slew_limited=np.zeros(n, dtype=bool),
            torque_clipped=np.zeros(n, dtype=bool),
            accel_flag=np.zeros(n, dtype=bool),
            vel_flag=np.zeros(n, dtype=bool),
        )
        dt = 0.0 if self._last_t is None else max(0.0, t - self._last_t)
        rep.dt = dt
        q = np.asarray(state.q, dtype=np.float64)
        dq = np.asarray(state.dq, dtype=np.float64)
        quat = np.asarray(state.imu_quat, dtype=np.float64)
        safe_q_fallback = (
            q.copy()
            if np.all(np.isfinite(q))
            else (self._last_target.copy() if self._last_target is not None else self.jm.defaults.copy())
        )
        if not (np.all(np.isfinite(q)) and np.all(np.isfinite(dq)) and np.all(np.isfinite(quat))):
            if not self.tripped:
                self.trip("non_finite_state")

        # 0. robot state staleness: the readings stopped arriving, so q, dq and the IMU are frozen
        if state_age_s is not None and float(state_age_s) > self.cfg.max_state_age_s and not self.tripped:
            self.trip(f"stale_state {float(state_age_s) * 1000:.0f} ms (> {self.cfg.max_state_age_s * 1000:.0f} ms)")

        # 0b. policy loop overrun watchdog
        if self.cfg.max_loop_dt_s is not None and self._last_t is not None and dt > float(self.cfg.max_loop_dt_s):
            rep.overrun = True
            if self.cfg.trip_on_overrun and not self.tripped:
                self.trip(f"loop_overrun {dt * 1000:.1f} ms (> {float(self.cfg.max_loop_dt_s) * 1000:.1f} ms)")

        # 1. staleness watchdog
        if target_q is None:
            if self._last_target is None:
                target = q.copy()
            else:
                target = self._last_target.copy()
            if self._last_fresh_t is not None and (t - self._last_fresh_t) > self.cfg.stale_after_s:
                rep.stale = True
                if self.cfg.trip_on_stale and not self.tripped:
                    self.trip("stale_command")
        else:
            target = np.asarray(target_q, dtype=np.float64).copy()
            if target.shape != (n,):
                raise ValueError(f"target_q shape {target.shape} != ({n},)")
            if not np.all(np.isfinite(target)):
                self.trip("non_finite_target")
                target = q.copy()
            self._last_fresh_t = t

        # 5. acceleration & velocity checks (from measured velocities)
        if np.all(np.isfinite(dq)):
            if self.cfg.max_joint_vel is not None:
                rep.vel_flag = np.abs(dq) > float(self.cfg.max_joint_vel)
                if self.cfg.trip_on_vel and rep.vel_flag.any() and not self.tripped:
                    self.trip(f"joint_vel>{self.cfg.max_joint_vel}")
            if self._last_dq is not None and dt > 1e-6:
                acc = (dq - self._last_dq) / dt
                rep.accel_flag = np.abs(acc) > self.cfg.max_accel
                rep.max_accel = float(np.max(np.abs(acc)))
                if self.cfg.trip_on_accel and rep.accel_flag.any() and not self.tripped:
                    self.trip(f"accel>{self.cfg.max_accel}")
            self._last_dq = dq.copy()

        # 6. tilt
        if self.cfg.check_tilt and np.all(np.isfinite(quat)):
            rpy = quat_to_rpy(quat)
            rep.roll_deg = math.degrees(rpy[0])
            rep.pitch_deg = math.degrees(rpy[1])
            if self.cfg.up_axis_body is not None:
                rep.tilt_deg = posture_tilt_deg(quat, self.cfg.up_axis_body)
                if rep.tilt_deg > self.cfg.max_tilt_deg and not self.tripped:
                    self.trip(f"tilt {rep.tilt_deg:.1f} deg away from the posture's up axis")
            else:
                rep.tilt_deg = max(abs(rep.roll_deg), abs(rep.pitch_deg))
                if (
                    abs(rep.roll_deg) > self.cfg.max_tilt_deg or abs(rep.pitch_deg) > self.cfg.max_tilt_deg
                ) and not self.tripped:
                    self.trip(f"tilt roll={rep.roll_deg:.1f} pitch={rep.pitch_deg:.1f} deg")

        if self.tripped:
            self._trip_ticks += 1
            ramp = max(1, int(self.cfg.trip_ramp_ticks))
            kp_scale = max(0.0, 1.0 - self._trip_ticks / ramp)
            rep.tripped = True
            rep.trip_reason = self.trip_reason
            rep.kp = kp_in * kp_scale if kp_scale > 0.0 else np.zeros(n)
            rep.kd = self.trip_kd.copy()
            self._last_t = t
            self._last_target = safe_q_fallback.copy()
            safe = np.clip(safe_q_fallback, self.soft_lo, self.soft_hi) if not np.all(np.isfinite(q)) else q.copy()
            if not self.cfg.latch_trips:
                self.tripped = False
                self._trip_ticks = 0
            return safe, rep

        # 2. soft limits
        clipped = np.clip(target, self.soft_lo, self.soft_hi)
        rep.limit_clipped = np.abs(clipped - target) > 1e-12
        target = clipped

        # 3. slew-rate limit relative to the previous (safe) target
        ref = self._last_target if self._last_target is not None else q
        if self._last_t is not None:  # dt == 0 (the same reading twice) allows no step at all
            max_step = self.max_slew * dt
            delta = target - ref
            limited = np.clip(delta, -max_step, max_step)
            rep.slew_limited = np.abs(limited - delta) > 1e-12
            target = ref + limited

        # 4. torque clip: |kp (q* - q)| <= effort
        if self.cfg.torque_clip:
            with np.errstate(divide="ignore", invalid="ignore"):
                effort = self.jm.effort * float(self.cfg.effort_frac)
                max_err = np.where(kp_in > 0, effort / np.where(kp_in > 0, kp_in, 1.0), np.inf)
            err = target - q
            err_c = np.clip(err, -max_err, max_err)
            rep.torque_clipped = np.abs(err_c - err) > 1e-12
            target = q + err_c
            target = np.clip(target, self.soft_lo, self.soft_hi)

        # flags are only meaningful for driven joints (kp > 0); passive targets are ignored by the motors
        active = kp_in > 0
        rep.limit_clipped &= active
        rep.slew_limited &= active
        rep.torque_clipped &= active

        rep.kp = kp_in.copy()
        rep.kd = kd_in.copy()
        self._last_target = target.copy()
        self._last_t = t
        return target, rep

    # ---------------------------------------------------------------- helpers
    def damping_command(self, state: LowStateData) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        return state.q.copy(), np.zeros(self.n), self.trip_kd.copy()
