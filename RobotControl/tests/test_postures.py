"""UNITE v3.2 postures as this repo reads them (configs/postures.py): the clock, the reference, card facts, and the
SafetyGuard additions a lying robot needs (tilt from the posture's up axis, a skill's torque cap)."""

import math

import numpy as np
import pytest

from robotcontrol.configs import postures as P
from robotcontrol.configs.joint_map import JointMap
from robotcontrol.execution.safety_guard import SafetyConfig, SafetyGuard, posture_tilt_deg
from robotcontrol.interfaces.base_interface import LowStateData

HAVE_DEFS = P.load() is not None


def check_the_clock_latches_a_new_command_only_at_a_cycle_boundary():
    c = P.PostureClock()
    c.request([0.5, 0.0, 0.0])  # still -> taken at once
    assert c.latched.tolist() == [0.5, 0.0, 0.0] and c.phase == 0.0
    for _ in range(50):  # 1 s at 0.5 Hz: half a cycle
        c.advance(0.02)
    assert abs(c.phase - 0.5) < 1e-9
    c.request([0.25, 0.0, 0.0])
    c.advance(0.02)
    assert c.latched[0] == 0.5  # not mid-cycle: the reference must not jump
    wrapped = False
    for _ in range(60):
        wrapped |= c.advance(0.02)
    assert wrapped and c.latched[0] == 0.25
    c.request([0.0, 0.0, 0.0])
    for _ in range(300):
        c.advance(0.02)
    assert c.phase == 0.0 and not P.cmd_active(c.latched)  # still again: the clock sits at 0


def check_profiles_start_and_end_at_rest():
    for name in ("bump", "sine", "wave2", "plateau"):
        assert abs(P.profile(name, 0.0)) < 1e-12 and abs(P.profile(name, 1.0)) < 1e-12
    assert P.profile("plateau", 0.5) == 1.0 and abs(P.profile("bump", 0.5) - 1.0) < 1e-12


@pytest.mark.skipif(not HAVE_DEFS, reason="PoPunkouterSoftware/docs/unite/postures.json is not next to this repo")
def check_the_reference_and_card_facts_come_from_postures_json():
    defs = P.load()
    assert set(defs["postures"]) == {"standing", "gantry", "supine"}
    # air_step: left knee bump peaks at phase 0.25 (u = 0.5), the right leg rests
    d = P.reference_delta("air_step", 0.25, [0.45, 0.0, 0.0])
    assert abs(d["knee_l"] - 0.6) < 1e-9 and abs(d["knee_r"]) < 1e-12
    # leg_swing: wz selects the axis, vy scales the amplitude
    roll = P.reference_delta("leg_swing", 0.5, [0.4, 0.5, 0.75])
    assert abs(roll["hip_roll_l"] - 0.125) < 1e-9 and "hip_pitch_l" not in roll
    assert P.moving_roles("supine_hold") == [] and "knee_l" in P.moving_roles("supine_leg_cycle")
    assert P.posture_of_card({"skill": {"name": "supine_arm_raise"}}) == "supine"
    assert P.posture_of_card({"posture": {"name": "gantry"}}) == "gantry"
    assert P.posture_of_card({"skill": {"name": "stand"}}) == "standing"
    card = {"skill": {"name": "air_step"}}
    assert P.command_ranges(card)["vx"] == (0.3, 0.6) and P.limits_of_card(card)["max_torque_frac"] == 0.5
    assert "cycle frequency" in P.command_meaning(card)["vx"]
    assert P.posture_def("gantry")["hang_clearance_m"] == 0.18  # the real stand: feet ~7 in off the floor


def check_card_facts_travel_with_the_brain_without_postures_json(monkeypatch, tmp_path):
    monkeypatch.setattr(P, "POSTURES_JSON", tmp_path / "absent.json")  # the robot's Jetson
    card = {"skill": {"name": "air_step", "command_ranges": {"vx": [0.3, 0.6]}},
            "posture": {"name": "gantry", "limits": {"max_joint_speed_rad_s": 3.0, "max_torque_frac": 0.5}}}  # fmt: skip
    assert P.posture_of_card(card) == "gantry" and P.limits_of_card(card)["max_torque_frac"] == 0.5
    assert P.command_ranges(card)["vx"] == (0.3, 0.6) and P.command_ranges(card)["wz"] == (0.0, 0.0)
    assert P.posture_of_sidecar({"posture": "supine"}) == "supine" and P.posture_of_sidecar({}) == "standing"
    assert P.posture_def("supine")["settle_s"] == 1.5  # the posture_version 1 fallback


def _state(quat):
    jm = JointMap.load()
    n = jm.num_joints
    return LowStateData(q=jm.defaults.copy(), dq=np.zeros(n), tau=np.zeros(n), imu_quat=np.asarray(quat),
                        gyro=np.zeros(3), accel=np.zeros(3), timestamp=0.0)  # fmt: skip


def check_a_lying_robot_is_level_for_the_supine_guard_and_rolling_trips_it():
    jm = JointMap.load()
    lying = P.SUPINE_TURN  # chest up
    assert posture_tilt_deg(lying, (1.0, 0.0, 0.0)) < 1e-6
    upright = SafetyGuard(jm, SafetyConfig())
    _, rep = upright.apply(jm.defaults, _state(lying), t=0.0)
    assert rep.tripped  # the standing guard trips on a lying robot
    supine = SafetyGuard(jm, SafetyConfig(up_axis_body=(1.0, 0.0, 0.0)))
    _, rep = supine.apply(jm.defaults, _state(lying), t=0.0)
    assert not rep.tripped and rep.tilt_deg < 1.0
    half = math.radians(40.0) / 2.0  # rolled 40 deg onto its side (about world x)
    rolled = P.quat_mul([math.cos(half), math.sin(half), 0.0, 0.0], lying)
    _, rep = supine.apply(jm.defaults, _state(rolled), t=0.02)
    assert rep.tripped and "posture" in rep.trip_reason


def check_a_skill_torque_cap_only_tightens_the_guard():
    jm = JointMap.load()
    with pytest.raises(ValueError, match="only tightens"):
        SafetyGuard(jm, SafetyConfig(effort_frac=1.5))
    g = SafetyGuard(jm, SafetyConfig(effort_frac=0.25, check_tilt=False))
    want = jm.defaults + 1.0
    safe, rep = g.apply(want, _state([1, 0, 0, 0]), t=0.0)
    band = jm.effort * 0.25 / np.maximum(jm.kp, 1e-6)
    assert np.all(np.abs(safe - jm.defaults) <= band + 1e-9) and rep.torque_clipped.any()


def test_postures(checks):
    """postures.json read by path: clock, reference, card facts; the supine tilt guard and the skill torque cap."""
    checks(
        check_the_clock_latches_a_new_command_only_at_a_cycle_boundary,
        check_profiles_start_and_end_at_rest,
        check_the_reference_and_card_facts_come_from_postures_json,
        check_card_facts_travel_with_the_brain_without_postures_json,
        check_a_lying_robot_is_level_for_the_supine_guard_and_rolling_trips_it,
        check_a_skill_torque_cap_only_tightens_the_guard,
    )
