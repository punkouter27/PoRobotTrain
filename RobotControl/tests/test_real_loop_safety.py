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
    kw.setdefault("status_hz", 0)
    return PolicyRunner(itf, OnnxPolicy(onnx_path), deploy, jm, log_dir=None, realtime=False, **kw)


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
    ticks = []
    r = _runner(tmp_path, jm, itf, status_hz=5.0, status_fn=lambda d: ticks.append(dict(d)))
    assert r.ramp_to(r.hold_full, duration_s=0.5)
    active = r.kp_full > 0
    assert np.allclose(itf.q[active], r.hold_full[active], atol=1e-6)
    assert not r.tripped and r.last_report is not None
    assert len(ticks) >= 2 and all(tk["phase"] == "ramp" for tk in ticks)
    assert r.phase != "ramp"


def check_active_joint_scope_masks_every_other_policy_joint(tmp_path, jm):
    q0 = jm.defaults.copy()
    q0 += 0.01
    itf = FakeR1(jm, q0)
    unscoped = _runner(tmp_path / "all", jm, FakeR1(jm))
    selected = jm.names[int(unscoped.act_idx[0])]
    runner = _runner(tmp_path / "masked", jm, itf, active_joints=[selected])
    assert runner.active_joint_names == [selected]
    assert [jm.names[i] for i in runner.act_idx if runner.kp_full[i] > 0] == [selected]
    original = itf.q.copy()
    assert runner.ramp_to(runner.hold_full, duration_s=0.25)
    masked = [i for i in runner.act_idx if jm.names[i] != selected]
    assert np.allclose(itf.q[masked], original[masked])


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


def check_shutdown_in_observe_mode_stays_short(tmp_path, jm):
    class ObserveR1(FakeR1):
        observe_only = True

    itf = ObserveR1(jm)
    r = _runner(tmp_path, jm, itf)
    r.SHUTDOWN_DAMPING_S = 0.5
    r.shutdown()
    assert len(itf.sent) == 3


def check_supine_test_trips_on_stale_state_and_repeats_damping(tmp_path, jm, monkeypatch):
    from pathlib import Path

    from robotcontrol.configs import postures as P
    from robotcontrol.tools import supine_tests as S

    monkeypatch.setattr(S, "SHUTDOWN_DAMPING_S", 0.05)
    itf = FakeR1(jm, quat=P.SUPINE_TURN)
    itf.connect()
    itf.age = 0.4
    meta = S.run_test(itf, S.plan(["left_knee_joint"])[0], jm, tmp_path, "real", realtime=False)
    assert meta["aborted"] and "stale_state" in meta["aborted"]
    assert len(itf.sent) > 3 and all(np.all(c.kp == 0) for c in itf.sent)
    assert meta["log"] and Path(meta["log"]).is_file()


def check_supine_make_interface_auto_detects_robot_iface(jm, monkeypatch):
    from robotcontrol.interfaces import unitree_interface as UI
    from robotcontrol.tools import supine_tests as S

    monkeypatch.setattr(UI, "detect_robot_iface", lambda: None)
    with pytest.raises(RuntimeError, match="192.168.123.x"):
        S.make_interface("real", jm, dry_run=False, iface=None)
    monkeypatch.setattr(UI, "detect_robot_iface", lambda: "eth0")
    itf = S.make_interface("real", jm, dry_run=False, iface=None)
    assert itf.network_interface == "eth0"


def check_balance_hold_handoff_phases_quiet_gate_and_recovery(jm):
    from pathlib import Path

    from robotcontrol import PROJECT_ROOT
    from robotcontrol import unite_runner as UR
    from robotcontrol.configs import contract as C

    brain_dir = PROJECT_ROOT / "unite" / "brains" / "r1_gantry_hold_q1206"
    onnx = brain_dir / "policy.onnx"
    if not onnx.is_file():
        pytest.skip("no local UNITE brain installed")
    deploy = UR.unite_deploy_config(brain_dir, C.load())

    # 1. Clean 5-phase transition: balance_pre -> blend_in -> skill -> blend_out -> balance_post
    itf = FakeR1(jm)
    itf.connect()
    r = PolicyRunner(
        itf,
        OnnxPolicy(onnx),
        deploy,
        jm,
        log_dir=None,
        realtime=False,
        status_hz=0,
        balance_policy=OnnxPolicy(onnx),
        balance_hold_s=0.2,
        blend_s=0.1,
    )
    r.SHUTDOWN_DAMPING_S = 0.0
    out = r.run(duration_s=0.3)
    assert out["phase_history"] == ["balance_pre", "blend_in", "skill", "blend_out", "balance_post"]
    assert out["skill_started"] and not out["recovered_early"] and not out["tripped"]
    # Zero damping gap during the 5 phases (only the final 3 shutdown ticks damp)
    assert all(np.any(c.kp > 0) for c in itf.sent[:-3])

    # 2. Quiet-stand gate blocks skill entry when robot is tilted 14 deg (> 10 deg quiet threshold, < 25 deg trip)
    tilt14 = np.radians(14.0)
    itf2 = FakeR1(jm, quat=(np.cos(tilt14 / 2), 0.0, np.sin(tilt14 / 2), 0.0))
    itf2.connect()
    r2 = PolicyRunner(
        itf2,
        OnnxPolicy(onnx),
        deploy,
        jm,
        log_dir=None,
        realtime=False,
        status_hz=0,
        balance_policy=OnnxPolicy(onnx),
        balance_hold_s=0.1,
        blend_s=0.1,
    )
    r2._quiet_wait_limit_s = 0.25
    r2.SHUTDOWN_DAMPING_S = 0.0
    out2 = r2.run(duration_s=0.2)
    assert not out2["skill_started"] and "skill" not in out2["phase_history"]
    assert out2["phase_history"] == ["balance_pre", "balance_post"]

    # 3. Mid-skill tilt > 18 deg triggers fast recovery (<=0.05 s) back to balance_post and resets balance_last_action
    itf3 = FakeR1(jm)
    itf3.connect()
    r3 = PolicyRunner(
        itf3,
        OnnxPolicy(onnx),
        deploy,
        jm,
        log_dir=None,
        realtime=False,
        status_hz=0,
        balance_policy=OnnxPolicy(onnx),
        balance_hold_s=0.1,
        blend_s=0.25,
        recover_tilt_deg=18.0,
    )
    r3.SHUTDOWN_DAMPING_S = 0.0
    tilt20 = np.radians(20.0)
    recovery_ticks = 0
    for k in range(40):
        t = k * r3.dt
        if r3.phase == "skill":
            itf3.quat = np.array([np.cos(tilt20 / 2), 0.0, np.sin(tilt20 / 2), 0.0])
        elif r3.phase == "blend_out" and r3._recovered_early:
            recovery_ticks += 1
        r3.step_once(t)
        if r3.phase == "balance_post":
            break
    assert r3._recovered_early and r3.phase == "balance_post" and not r3.tripped
    assert recovery_ticks <= 3  # 0.05 s fast recovery instead of 0.25 s (~12 ticks)

    # 4. unite_runner refuses a non-standing (gantry) balance brain
    with pytest.raises(SystemExit, match="standing"):
        UR.build_runner(
            Path(brain_dir),
            "gantry",
            "sim",
            command=np.zeros(3),
            balance_brain_dir=Path(brain_dir),
        )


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
        check_shutdown_in_observe_mode_stays_short,
        check_supine_test_trips_on_stale_state_and_repeats_damping,
        check_supine_make_interface_auto_detects_robot_iface,
        check_balance_hold_handoff_phases_quiet_gate_and_recovery,
    )
