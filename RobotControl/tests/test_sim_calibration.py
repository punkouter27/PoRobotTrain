"""Tests covering all 10 sim-to-real digital twin fidelity upgrades and calibration CLI."""

import json
import math
import tempfile
from pathlib import Path

import numpy as np
import pytest

from robotcontrol.behaviours.backends import SimBackend
from robotcontrol.behaviours.neck_turn import HEAD_YAW
from robotcontrol.configs.joint_map import JointMap
from robotcontrol.configs.sim_calibration import SimCalibration
from robotcontrol.interfaces.mujoco_interface import MujocoInterface
from robotcontrol.tools.calibrate_sim import (
    fit_calibration,
    load_behaviour_or_traj_log,
    measure_idle_noise,
    resolve_sweep,
    simulate_behaviour_trajectory,
)
from robotcontrol.tools.sim_real_diff import compare, fidelity_score

pytestmark = pytest.mark.integration  # MuJoCo, physics, an HTTP server or subprocesses


def check_sim_calibration_loads_and_differentiates_joint_classes():
    jm = JointMap.load()
    cal = SimCalibration.load(jm=jm)
    i_yaw = jm.index_of("head_yaw_joint")
    i_hip = jm.index_of("left_hip_pitch_joint")
    assert cal.armature[i_hip] > cal.armature[i_yaw]
    assert cal.unpowered_friction_nm[i_hip] > cal.unpowered_friction_nm[i_yaw]
    assert cal.control_delay_ms == pytest.approx(10.0)


def check_sim_backend_applies_delay_noise_bemf_and_compliant_stand():
    jm = JointMap.load()
    cal = SimCalibration.load(jm=jm)
    cal.zero_offset_rad[jm.index_of(HEAD_YAW)] = math.radians(2.5)
    b = SimBackend(jm, [HEAD_YAW], settle_s=0.5, calibration=cal, realistic=True, seed=42)
    try:
        q, dq, age = b.read()
        assert age == pytest.approx(0.01)
        assert abs(math.degrees(q[jm.index_of(HEAD_YAW)]) - 2.5) < 0.6
        b.command({HEAD_YAW: math.radians(15.0)})
        b.advance(0.4)
        tel = b.telemetry()
        assert "imu_rpy_deg" in tel and len(tel["imu_rpy_deg"]) == 3
    finally:
        b.close()


def check_mujoco_interface_realistic_mode_preserves_contract():
    jm = JointMap.load()
    with MujocoInterface(jm, scene="stand", realistic=True, seed=1) as itf:
        s0 = itf.get_low_state()
        assert s0.q.shape == (26,)
        tgt = jm.defaults.copy()
        tgt[jm.index_of(HEAD_YAW)] = 0.25
        for _ in range(10):
            itf.send_low_cmd(tgt, jm.kp, jm.kd)
            itf.tick()
        assert itf.get_low_state().q[jm.index_of(HEAD_YAW)] > 0.05


def check_calibrate_sim_noise_and_fit_against_simulated_real_log():
    jm = JointMap.load()
    cal_true = SimCalibration.load(jm=jm)
    cal_true.zero_offset_rad[jm.index_of(HEAD_YAW)] = math.radians(1.8)
    ts, qs = simulate_behaviour_trajectory(jm, cal_true, "neck_turn", amplitude_deg=10.0, freq_hz=0.2, duration_s=3.0)

    noise = measure_idle_noise(ts[:20], qs[:20])
    assert noise["pos_noise_rad"] >= 0.0 and noise["vel_noise_rad_s"] >= 0.0

    with tempfile.TemporaryDirectory() as tmp:
        real_csv = Path(tmp) / "real_neck.csv"
        cal_copy = Path(tmp) / "sim_calibration.yaml"
        cal_copy.write_text(
            Path("RobotControl/configs/sim_calibration.yaml").read_text(encoding="utf-8"), encoding="utf-8"
        )
        hdr = ["t", "phase", "target_head_yaw_joint"] + list(jm.names)
        lines = [",".join(hdr)]
        for t, qrow in zip(ts, qs):
            lines.append(",".join([f"{t:.4f}", "sweep", "0.0"] + [f"{v:.5f}" for v in qrow]))
        real_csv.write_text("\n".join(lines), encoding="utf-8")
        # a runner log always ships this sidecar; without it the replay cannot know the sweep it must reproduce
        real_csv.with_suffix(".json").write_text(
            json.dumps({"behaviour": "neck_turn", "amplitude_deg": 10.0, "freq_hz": 0.2, "duration_s": 3.0}),
            encoding="utf-8",
        )

        res = fit_calibration(real_csv, cal_path=cal_copy, write=True)
        assert res["rms_after_deg"] <= res["rms_before_deg"] + 1e-6
        assert res["max_after_deg"] < 5.0
        updated = SimCalibration.load(cal_copy, jm=jm)
        assert updated.last_calibrated_at is not None


def check_runner_log_sidecar_makes_the_replay_reproducible(tmp_path):
    """The gate's own dry run: a behaviour log replays to itself, because the sidecar carries the parameters.

    Without this the replay guesses the sweep length and the moving joint reports a ~6 deg "failure" that is
    really two different motions being compared.
    """
    from robotcontrol.behaviours.neck_turn import NeckTurn, SweepParams
    from robotcontrol.behaviours.runner import CsvLog, run

    jm = JointMap.load()
    cal = SimCalibration.load(jm=jm)
    params = SweepParams(amplitude_deg=8.0, freq_hz=0.25, duration_s=1.0)
    beh = NeckTurn(jm, params, check_tracking=False)
    backend = SimBackend(jm, beh.powered, calibration=cal, realistic=True, settle_s=0.3)
    csv_path = tmp_path / "neck_turn_sim.csv"
    log = CsvLog(
        csv_path,
        beh.powered,
        jm.names,
        meta={
            "behaviour": "neck_turn",
            "amplitude_deg": params.amplitude_deg,
            "freq_hz": params.freq_hz,
            "duration_s": params.duration_s,
        },
    )
    try:
        assert run(backend, beh, jm, log, {"flag": False}) == 0  # run() closes the log itself
    finally:
        backend.close()
    assert csv_path.with_suffix(".json").is_file()

    name, amp, hz, dur, overrides = resolve_sweep(csv_path)
    assert (name, amp, hz, dur) == ("neck_turn", 8.0, 0.25, 1.0) and not overrides
    t_real, q_real, _ = load_behaviour_or_traj_log(csv_path, jm)
    ts, qs = simulate_behaviour_trajectory(
        jm, cal, name, amp, hz, duration_s=dur, start_q=dict(zip(jm.names, q_real[0].tolist()))
    )
    res = compare(t_real, q_real, ts, qs)
    assert res["max_deg"].max() < 1.0, f"replay of its own log drifted {res['max_deg'].max():.2f} deg"


def check_resolve_sweep_prefers_the_log_and_reports_overrides(tmp_path):
    log = tmp_path / "behaviour.csv"
    log.write_text("t,phase\n0.0,sweep\n", encoding="utf-8")
    log.with_suffix(".json").write_text(
        json.dumps({"behaviour": "neck_turn", "amplitude_deg": 12.0, "freq_hz": 0.3, "duration_s": 5.0}),
        encoding="utf-8",
    )
    assert resolve_sweep(log) == ("neck_turn", 12.0, 0.3, 5.0, [])
    name, amp, hz, dur, overrides = resolve_sweep(log, None, 20.0)
    assert amp == 20.0 and overrides and "amplitude" in overrides[0]


def check_fidelity_score_detects_perfect_lag_undershoot_and_offset():
    t = np.linspace(0.0, 4.0, 201)
    q_sim = np.zeros((len(t), 3), dtype=np.float64)
    q_sim[:, 0] = np.radians(20.0 * np.sin(2.0 * np.pi * 0.5 * t))
    q_sim[:, 1] = np.radians(10.0 * np.cos(2.0 * np.pi * 0.5 * t))
    names = ["right_knee_joint", "right_hip_pitch_joint", "waist_yaw_joint"]

    exact = fidelity_score(t, q_sim, t, q_sim, names, max_replay_frames=40)
    assert exact["score"] == 100 and exact["grade"] == "A"
    assert exact["replay"] is not None and len(exact["replay"]["t"]) == 40

    # Real lags behind virtual by 100 ms (5 ticks at 50 Hz)
    q_lag = np.zeros_like(q_sim)
    q_lag[5:] = q_sim[:-5]
    lagged = fidelity_score(t, q_sim, t, q_lag, names, max_replay_frames=0)
    assert abs(lagged["lag_ms"] - 100.0) <= 20.0
    assert lagged["shape_corr"] > 0.95
    assert lagged["lag_adjusted_rms_deg"] < lagged["active_rms_deg"]

    # Undershoot (60% amplitude) + static offset on passive joint
    q_under = q_sim.copy()
    q_under[:, 0] *= 0.6
    q_under[:, 2] += np.radians(4.0)
    under = fidelity_score(t, q_sim, t, q_under, names, max_replay_frames=0)
    causes = {j["name"]: j["cause"] for j in under["top_joints"]}
    assert causes["right_knee_joint"] == "undershoot"
    assert causes["waist_yaw_joint"] == "static offset"


# ------------------------------------------------------------ collected tests: one per behaviour; each check gets fresh fixtures


def test_sim_calibration_model(checks):
    """Calibration file and the realistic sim backend."""
    checks(
        check_sim_calibration_loads_and_differentiates_joint_classes,
        check_sim_backend_applies_delay_noise_bemf_and_compliant_stand,
        check_mujoco_interface_realistic_mode_preserves_contract,
    )


def test_sim_calibration_fit_and_replay(checks):
    """Fitting against a real log, reproducible replays and sweep resolution."""
    checks(
        check_calibrate_sim_noise_and_fit_against_simulated_real_log,
        check_runner_log_sidecar_makes_the_replay_reproducible,
        check_resolve_sweep_prefers_the_log_and_reports_overrides,
        check_fidelity_score_detects_perfect_lag_undershoot_and_offset,
    )
