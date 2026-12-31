import math

import numpy as np
import pytest

from robotcontrol.configs.joint_map import JointMap
from robotcontrol.execution.safety_guard import LoopTimingStats, SafetyConfig, SafetyGuard
from robotcontrol.interfaces.base_interface import LowStateData, projected_gravity_from_quat, quat_to_rpy


@pytest.fixture(scope="module")
def jm():
    return JointMap.load()


def _state(jm, q=None, t=0.0, quat=(1, 0, 0, 0), dq=None):
    s = LowStateData.zeros(jm.num_joints, timestamp=t)
    s.q[:] = jm.defaults if q is None else q
    if dq is not None:
        s.dq[:] = dq
    s.imu_quat[:] = quat
    return s


def check_soft_limit_clip(jm):
    g = SafetyGuard(jm, SafetyConfig(torque_clip=False))
    st = _state(jm, t=0.0)
    g.apply(jm.defaults.copy(), st, t=0.0)  # prime
    target = jm.defaults.copy()
    i = jm.index_of("head_pitch_joint")
    target[i] = 10.0
    st2 = _state(jm, t=100.0)  # huge dt -> slew does not bind
    safe, rep = g.apply(target, st2, t=100.0)
    lo, hi = jm.soft_limits(0.9)
    assert math.isclose(safe[i], hi[i])
    assert rep.limit_clipped[i] and rep.limit_clipped.sum() == 1
    assert not rep.tripped


def check_slew_rate_limit(jm):
    g = SafetyGuard(jm, SafetyConfig(torque_clip=False))
    st = _state(jm, t=0.0)
    g.apply(jm.defaults.copy(), st, t=0.0)
    target = jm.defaults.copy()
    i_arm = jm.index_of("right_elbow_joint")
    i_leg = jm.index_of("left_knee_joint")
    target[i_arm] += 1.0
    target[i_leg] += 1.0
    dt = 0.02
    safe, rep = g.apply(target, _state(jm, t=dt), t=dt)
    assert math.isclose(safe[i_arm] - jm.defaults[i_arm], 6.0 * dt, rel_tol=1e-9)
    assert math.isclose(safe[i_leg] - jm.defaults[i_leg], 10.0 * dt, rel_tol=1e-9)
    assert rep.slew_limited[i_arm] and rep.slew_limited[i_leg]
    # keeps ramping from the last safe target
    safe2, _ = g.apply(target, _state(jm, t=2 * dt), t=2 * dt)
    assert math.isclose(safe2[i_arm] - jm.defaults[i_arm], 12.0 * dt, rel_tol=1e-9)


def check_torque_clip(jm):
    g = SafetyGuard(jm, SafetyConfig())
    i = jm.index_of("head_yaw_joint")  # kp 10, effort 0.86 -> max err 0.086
    st = _state(jm, t=0.0)
    g.apply(jm.defaults.copy(), st, t=0.0)
    target = jm.defaults.copy()
    target[i] = 0.1  # within soft limits and slew (dt=1s), but kp*err = 1.0 > 0.86
    safe, rep = g.apply(target, _state(jm, t=1.0), t=1.0)
    assert rep.torque_clipped[i]
    assert math.isclose(safe[i], 0.86 / 10.0, rel_tol=1e-9)


def check_tilt_trip_returns_damping(jm):
    g = SafetyGuard(jm, SafetyConfig())
    roll = math.radians(30.0)
    quat = (math.cos(roll / 2), math.sin(roll / 2), 0.0, 0.0)
    st = _state(jm, t=0.0, quat=quat)
    safe, rep = g.apply(jm.defaults.copy(), st, t=0.0)
    assert rep.tripped and "tilt" in rep.trip_reason
    assert np.allclose(rep.kp, 0.0) and np.allclose(rep.kd, jm.kd)
    assert np.allclose(safe, st.q)
    # latched: an upright state is still tripped until reset()
    _, rep2 = g.apply(jm.defaults.copy(), _state(jm, t=0.02), t=0.02)
    assert rep2.tripped
    g.reset()
    _, rep3 = g.apply(jm.defaults.copy(), _state(jm, t=0.04), t=0.04)
    assert not rep3.tripped


def check_tilt_below_threshold_ok(jm):
    g = SafetyGuard(jm, SafetyConfig())
    pitch = math.radians(20.0)
    quat = (math.cos(pitch / 2), 0.0, math.sin(pitch / 2), 0.0)
    _, rep = g.apply(jm.defaults.copy(), _state(jm, quat=quat), t=0.0)
    assert not rep.tripped
    assert math.isclose(rep.pitch_deg, 20.0, abs_tol=1e-6)


def check_stale_hold(jm):
    g = SafetyGuard(jm, SafetyConfig(torque_clip=False))
    target = jm.defaults.copy()
    target[jm.index_of("head_pitch_joint")] = 0.1
    safe0, _ = g.apply(target, _state(jm, t=0.0), t=0.0)
    safe1, rep1 = g.apply(None, _state(jm, t=0.05), t=0.05)
    assert not rep1.stale and np.allclose(safe1, safe0)
    safe2, rep2 = g.apply(None, _state(jm, t=0.2), t=0.2)
    assert rep2.stale and np.allclose(safe2, safe0) and not rep2.tripped


def check_accel_flag(jm):
    g = SafetyGuard(jm, SafetyConfig())
    g.apply(jm.defaults.copy(), _state(jm, t=0.0, dq=np.zeros(26)), t=0.0)
    dq = np.zeros(26)
    dq[3] = 2.0  # 2 rad/s in 20 ms -> 100 rad/s^2
    _, rep = g.apply(jm.defaults.copy(), _state(jm, t=0.02, dq=dq), t=0.02)
    assert rep.accel_flag[3] and rep.accel_flag.sum() == 1 and not rep.tripped


def check_quaternion_helpers():
    yaw = math.radians(90)
    q = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)])
    rpy = quat_to_rpy(q)
    assert np.allclose(rpy, [0, 0, yaw])
    assert np.allclose(projected_gravity_from_quat(np.array([1.0, 0, 0, 0])), [0, 0, -1])
    pitch = math.radians(90)
    qp = np.array([math.cos(pitch / 2), 0, math.sin(pitch / 2), 0])
    assert np.allclose(projected_gravity_from_quat(qp), [1, 0, 0], atol=1e-9)


def check_fault_injection_supervisor_shutdown(jm):
    """Fault injection: NaN action, NaN state, loop overrun, velocity cap, and ramp-down."""
    lo, hi = jm.soft_limits(0.9)

    # 1. NaN action trips immediately within 1 tick with finite in-range target and kp=0
    g1 = SafetyGuard(jm, SafetyConfig())
    bad_tgt = jm.defaults.copy()
    bad_tgt[2] = float("nan")
    safe, rep = g1.apply(bad_tgt, _state(jm, t=0.0), t=0.0)
    assert rep.tripped and rep.trip_reason == "non_finite_target"
    assert np.all(rep.kp == 0.0) and np.all(np.isfinite(safe))

    # 2. Corrupted IMU/encoder reading (NaN) trips immediately with finite in-range safe target
    g2 = SafetyGuard(jm, SafetyConfig())
    g2.apply(jm.defaults.copy(), _state(jm, t=0.0), t=0.0)
    bad_st = _state(jm, t=0.02)
    bad_st.q[0] = float("nan")
    bad_st.imu_quat[0] = float("nan")
    safe2, rep2 = g2.apply(jm.defaults.copy(), bad_st, t=0.02)
    assert rep2.tripped and rep2.trip_reason == "non_finite_state"
    assert np.all(rep2.kp == 0.0) and np.all(np.isfinite(safe2))
    assert np.all((safe2 >= lo - 1e-12) & (safe2 <= hi + 1e-12))

    # 3. Control loop overrun (> 40 ms = 2 ticks) trips to damping
    g3 = SafetyGuard(jm, SafetyConfig(max_loop_dt_s=0.04, trip_on_overrun=True))
    _, rep_ok = g3.apply(jm.defaults.copy(), _state(jm, t=0.0), t=0.0)
    assert not rep_ok.tripped
    _, rep_ovr = g3.apply(jm.defaults.copy(), _state(jm, t=0.06), t=0.06)
    assert rep_ovr.tripped and rep_ovr.overrun and "loop_overrun" in rep_ovr.trip_reason
    assert np.all(rep_ovr.kp == 0.0)

    # 4. Joint velocity ceiling trips to damping
    g4 = SafetyGuard(jm, SafetyConfig(max_joint_vel=12.0, trip_on_vel=True))
    dq_fast = np.zeros(jm.num_joints)
    dq_fast[4] = 18.0
    _, rep_vel = g4.apply(jm.defaults.copy(), _state(jm, t=0.0, dq=dq_fast), t=0.0)
    assert rep_vel.tripped and rep_vel.vel_flag[4] and np.all(rep_vel.kp == 0.0)

    # 5. Progressive damping ramp-down reaches kp=0 within trip_ramp_ticks (2 ticks = 40 ms)
    g5 = SafetyGuard(jm, SafetyConfig(trip_ramp_ticks=2))
    roll = math.radians(35.0)
    tilted = _state(jm, t=0.0, quat=(math.cos(roll / 2), math.sin(roll / 2), 0.0, 0.0))
    _, r1 = g5.apply(jm.defaults.copy(), tilted, t=0.0)
    _, r2 = g5.apply(jm.defaults.copy(), _state(jm, t=0.02), t=0.02)
    assert r1.tripped and np.allclose(r1.kp, 0.5 * jm.kp)
    assert r2.tripped and np.all(r2.kp == 0.0) and np.allclose(r2.kd, jm.kd)

    # 6. Loop timing jitter histogram (p50/p95/p99)
    stats = LoopTimingStats()
    for ms in [10.0, 12.0, 14.0, 15.0, 18.0, 22.5]:
        stats.record(ms, infer_ms=1.5, budget_ms=20.0)
    s = stats.summary(budget_ms=20.0)
    assert s["samples"] == 6 and s["overrun_count"] == 1
    assert s["p50_ms"] <= s["p95_ms"] <= s["p99_ms"] <= s["max_ms"]


# ------------------------------------------------------------ collected tests: one per behaviour; each check gets fresh fixtures


def test_safety_guard(checks):
    """Soft limits, slew, torque clip, tilt trip, stale hold, accel flag, fault injection and quaternions."""
    checks(
        check_soft_limit_clip,
        check_slew_rate_limit,
        check_torque_clip,
        check_tilt_trip_returns_damping,
        check_tilt_below_threshold_ok,
        check_stale_hold,
        check_accel_flag,
        check_quaternion_helpers,
        check_fault_injection_supervisor_shutdown,
    )
