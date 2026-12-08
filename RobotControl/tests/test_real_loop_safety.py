"""The brain loop on the real robot: stale-state trip, frozen-timestamp slew hold, the guarded ramp to the start pose,
and damping held for a while at shutdown. A fake hardware interface stands in for the R1 (no SDK, no physics)."""

import numpy as np
import pytest

from robotcontrol.configs.joint_map import JointMap
from robotcontrol.execution.policy_runner import OnnxPolicy, PolicyRunner
from robotcontrol.execution.safety_guard import SafetyConfig, SafetyGuard
from robotcontrol.interfaces.base_interface import LowStateData, RobotHardwareInterface
from robotcontrol.tests.fixtures import make_level0_bundle


@pytest.fixture(scope="module")
def jm():
    return JointMap.load()


class FakeR1(RobotHardwareInterface):
    """Real-robot stand-in: ``is_simulation`` False, a ``state_age_s`` clock, joints that follow powered targets.
    Time advances 4 ms per ``tick`` (the robot's own clock; the runner's realtime pacing is off in these tests)."""

    def __init__(self, jm, q0=None, quat=(1.0, 0.0, 0.0, 0.0)):
        super().__init__(jm)
        self.q = (jm.defaults if q0 is None else np.asarray(q0, dtype=np.float64)).copy()
        self.quat = np.asarray(quat, dtype=np.float64)
        self.t = 0.0
        self.age = 0.002
        self.sent = []

    def connect(self):
        self.connected = True

    def close(self):
        self.connected = False

    def get_low_state(self):
        s = LowStateData.zeros(self.num_joints, timestamp=self.t)
        s.q[:] = self.q
        s.imu_quat[:] = self.quat
        return s

    def _send(self, cmd):
        self.sent.append(cmd)
        self.q = np.where(cmd.kp > 0, cmd.q, self.q)

    def tick(self):
        self.t += 0.004

    @property
    def state_age_s(self):
        return self.age


def _state(jm, t=0.0):
    s = LowStateData.zeros(jm.num_joints, timestamp=t)
    s.q[:] = jm.defaults
    return s


def _runner(tmp_path, jm, itf, **kw):
    onnx_path, _yaml, deploy = make_level0_bundle(tmp_path, jm)
    itf.connect()
    return PolicyRunner(itf, OnnxPolicy(onnx_path), deploy, jm, log_dir=None, realtime=False, status_hz=0, **kw)


# ------------------------------------------------------------------ SafetyGuard
def check_stale_state_trips_to_damping(jm):
    g = SafetyGuard(jm, SafetyConfig())
    _, ok = g.apply(jm.defaults.copy(), _state(jm, 0.0), t=0.0, state_age_s=0.05)
    assert not ok.tripped
    safe, rep = g.apply(jm.defaults.copy(), _state(jm, 0.02), t=0.02, state_age_s=0.5)
    assert rep.tripped and rep.trip_reason.startswith("stale_state")
    assert np.all(rep.kp == 0) and np.allclose(safe, jm.defaults)


def check_no_state_clock_means_no_stale_check(jm):
    g = SafetyGuard(jm, SafetyConfig())
    _, rep = g.apply(jm.defaults.copy(), _state(jm, 0.0), t=0.0, state_age_s=None)
    assert not rep.tripped


def check_frozen_timestamp_allows_no_step(jm):
    """The same reading twice (dt = 0) used to skip the slew limit entirely; now it holds the previous target."""
    g = SafetyGuard(jm, SafetyConfig(torque_clip=False))
    g.apply(jm.defaults.copy(), _state(jm, 1.0), t=1.0)
    target = jm.defaults.copy()
    i = jm.index_of("left_knee_joint")
    target[i] += 0.3
    safe, rep = g.apply(target, _state(jm, 1.0), t=1.0)
    assert safe[i] == pytest.approx(jm.defaults[i]) and rep.slew_limited[i]


# ------------------------------------------------------------------ PolicyRunner on the "robot"
def check_ramp_reaches_the_start_pose_through_the_guard(tmp_path, jm):
    q0 = jm.defaults.copy()
    i = jm.index_of("right_elbow_joint")
    q0[i] += 0.3
    itf = FakeR1(jm, q0)
    r = _runner(tmp_path, jm, itf)
    assert r.ramp_to(r.hold_full, duration_s=0.5)
    active = r.kp_full > 0
    assert np.allclose(itf.q[active], r.hold_full[active], atol=1e-6)
    assert not r.tripped and r.last_report is not None


def check_ramp_trips_on_stale_state_and_sends_damping(tmp_path, jm):
    itf = FakeR1(jm)
    r = _runner(tmp_path, jm, itf)
    itf.age = 0.4
    assert not r.ramp_to(r.hold_full, duration_s=0.5)
    assert r.tripped and np.all(itf.sent[-1].kp == 0)


def check_ramp_trips_on_tilt(tmp_path, jm):
    pitch = np.radians(40.0)
    itf = FakeR1(jm, quat=(np.cos(pitch / 2), 0.0, np.sin(pitch / 2), 0.0))
    r = _runner(tmp_path, jm, itf)
    assert not r.ramp_to(r.hold_full, duration_s=0.5)
    assert r.tripped and "tilt" in r.last_report.trip_reason


def check_run_trips_when_readings_stop(tmp_path, jm):
    itf = FakeR1(jm)
    r = _runner(tmp_path, jm, itf)
    itf.age = 1.0
    out = r.run(duration_s=2.0)
    assert out["tripped"] and out["steps"] < 100  # damps and exits ~0.5 s after the trip, not after 2 s
    assert np.all(itf.sent[-1].kp == 0)


def check_shutdown_holds_damping_on_the_robot(tmp_path, jm):
    itf = FakeR1(jm)
    r = _runner(tmp_path, jm, itf)
    r.SHUTDOWN_DAMPING_S = 0.05
    r.shutdown()
    assert len(itf.sent) > 3 and all(np.all(c.kp == 0) for c in itf.sent)


def check_shutdown_on_the_twin_stays_short(tmp_path, jm):
    class Twin(FakeR1):
        is_simulation = True

    itf = Twin(jm)
    r = _runner(tmp_path, jm, itf)
    r.shutdown()
    assert len(itf.sent) == 3


# ------------------------------------------------------------ collected tests: one per behaviour; each check gets fresh fixtures


def test_real_loop_safety(checks):
    """Stale-state trip, frozen-timestamp hold, guarded ramp to the start pose, damping held at shutdown."""
    checks(
        check_stale_state_trips_to_damping,
        check_no_state_clock_means_no_stale_check,
        check_frozen_timestamp_allows_no_step,
        check_ramp_reaches_the_start_pose_through_the_guard,
        check_ramp_trips_on_stale_state_and_sends_damping,
        check_ramp_trips_on_tilt,
        check_run_trips_when_readings_stop,
        check_shutdown_holds_damping_on_the_robot,
        check_shutdown_on_the_twin_stays_short,
    )
