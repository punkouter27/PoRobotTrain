"""PoRobotTrain's R43 deploy gate for full-body UNITE brains: preconditions, stage order, failures, the robot card."""

import json

import numpy as np
import pytest

from robotcontrol.tools import robot_gate as G

CALIBRATED = "version: 1\nlast_calibrated_at: '2026-12-10'\nparity_rms_deg: 1.4\nparity_max_deg: 3.9\n"
UNCALIBRATED = "version: 1\nlast_calibrated_at: null\nparity_rms_deg: null\nparity_max_deg: null\n"


@pytest.fixture
def brain(tmp_path, monkeypatch):
    """A brain folder, a calibration file and a gate store under tmp; verify_policy stood in by the card's own tier."""
    d = tmp_path / "r1_stand"
    d.mkdir()
    (d / "policy.onnx").write_bytes(b"not really onnx, the gate only hashes it")
    (d / "policy.json").write_text("{}", encoding="utf-8")
    (d / "policy.training.json").write_text(
        json.dumps({"tier": "release", "skill": {"name": "stand"}}), encoding="utf-8"
    )
    cal = tmp_path / "sim_calibration.yaml"
    cal.write_text(CALIBRATED, encoding="utf-8")
    monkeypatch.setattr(G, "CALIBRATION", cal)
    monkeypatch.setattr(G, "GATE_DIR", tmp_path / "gate")
    monkeypatch.setattr(G, "PROJECT_ROOT", tmp_path)
    monkeypatch.setattr(G, "calibration_check", lambda path=None, limits=None, _f=G.calibration_check: _f(cal, limits))

    def fake_verify(onnx, flag):
        card = json.loads((d / "policy.training.json").read_text(encoding="utf-8"))
        if flag == "--require-portable":
            return {"ok": True, "why": []}
        bring = (card.get("robot") or {}).get("bringup") or {}
        ok = card.get("tier") == "robot" and all(s in bring for s in G.PRE_CARD)
        return {"ok": ok, "why": [] if ok else ["- not robot-ready (R43)"]}

    monkeypatch.setattr(G, "_verify", fake_verify)
    monkeypatch.setattr(G, "_reseal", lambda onnx: None)  # verify_policy --write (needs a real ONNX)
    return d


def _logs(tmp_path, offset_deg, ticks=600):
    t = np.arange(ticks) * 0.02
    q = np.tile(np.sin(t)[:, None], (1, 3))
    names = np.array(["a", "b", "c"])
    np.savez(tmp_path / "sim.npz", t=t, q=q, joint_names=names)
    np.savez(tmp_path / "real.npz", t=t, q=q + np.radians(offset_deg), joint_names=names)
    return tmp_path / "sim.npz", tmp_path / "real.npz"


def check_nothing_runs_before_calibration_and_sim_real_diff(brain, tmp_path):
    G.CALIBRATION.write_text(UNCALIBRATED, encoding="utf-8")
    st = G.status(brain)
    assert not st["checks"]["calibration"]["ok"] and not st["checks"]["sim_real_diff"]["ok"]
    assert not any(v["allowed"] for v in st["stages"].values())
    with pytest.raises(SystemExit, match="not allowed"):
        G.record_stage(brain, "gantry", passed=True)
    G.CALIBRATION.write_text(CALIBRATED, encoding="utf-8")
    sim, real = _logs(tmp_path, offset_deg=7.0)  # a 7 deg twin gap is over the 5 deg limit
    G.record_diff(brain, sim, real)
    assert not G.status(brain)["stages"]["gantry"]["allowed"]
    sim, real = _logs(tmp_path, offset_deg=2.0)
    assert G.record_diff(brain, sim, real)["ticks"] >= 500
    assert G.status(brain)["stages"]["gantry"]["allowed"]


def check_stages_pass_only_in_order_and_write_the_robot_card(brain, tmp_path):
    G.record_diff(brain, *_logs(tmp_path, offset_deg=1.0))
    with pytest.raises(SystemExit, match="earlier stage"):
        G.record_stage(brain, "low_gain", passed=True)
    G.record_stage(brain, "gantry", passed=True)
    assert json.loads((brain / "policy.training.json").read_text(encoding="utf-8"))["tier"] == "release"
    st = G.record_stage(brain, "low_gain", passed=True)
    card = json.loads((brain / "policy.training.json").read_text(encoding="utf-8"))
    assert card["tier"] == "robot" and set(card["robot"]["bringup"]) == {"gantry", "low_gain"}
    assert card["robot"]["calibration"]["parity_rms_deg"] == 1.4 and card["robot"]["deploy_gate"]["passed"]
    assert (brain / "policy.training.release.json").is_file()
    assert st["robot_ready"]["ok"] and st["stages"]["supported_floor"]["allowed"]
    assert not st["stages"]["free"]["allowed"]


def check_a_failed_stage_clears_it_and_every_later_stage(brain, tmp_path):
    G.record_diff(brain, *_logs(tmp_path, offset_deg=1.0))
    for s in ("gantry", "low_gain", "supported_floor"):
        G.record_stage(brain, s, passed=True)
    st = G.record_stage(brain, "low_gain", passed=False, note="knee oscillation")
    assert st["stages"]["gantry"]["passed"] and not st["stages"]["low_gain"]["passed"]
    assert not st["stages"]["supported_floor"]["passed"] and st["next_stage"] == "low_gain"
    assert G.load_record(brain / "policy.onnx")["failures"][-1]["note"] == "knee oscillation"


def check_a_new_brain_starts_from_nothing(brain, tmp_path):
    G.record_diff(brain, *_logs(tmp_path, offset_deg=1.0))
    G.record_stage(brain, "gantry", passed=True)
    (brain / "policy.onnx").write_bytes(b"a retrained brain")
    st = G.status(brain)
    assert not st["checks"]["sim_real_diff"]["ok"] and not st["stages"]["gantry"]["passed"]


def check_the_runner_refuses_a_blocked_stage_before_touching_the_robot(brain, monkeypatch):
    from robotcontrol import unite_runner as U

    def must_not_connect(*a, **k):
        raise AssertionError("the runner built a robot interface for a blocked stage")

    monkeypatch.setattr(U, "build_runner", must_not_connect)
    args = U.build_parser().parse_args([str(brain), "--stage", "gantry", "--target", "real", "--yes"])
    assert U.run_stage(args) == 5  # no sim_real_diff recorded: the gate blocks gantry


def check_the_runner_keeps_commands_inside_the_stage_and_the_trained_range():
    from robotcontrol import unite_runner as U

    stand = {"skill": {"command_ranges": {"vx": [0, 0], "vy": [0, 0], "wz": [0, 0]}}}
    walk = {"skill": {"command_ranges": {"vx": [-0.4, 0.8], "vy": [-0.3, 0.3], "wz": [-0.5, 0.5]}}}
    assert not U.command_vector(walk, 0, 0, 0, allowed=False).any()
    with pytest.raises(SystemExit, match="zero command"):
        U.command_vector(walk, 0.3, 0, 0, allowed=False)
    with pytest.raises(SystemExit, match="outside"):
        U.command_vector(stand, 0.1, 0, 0, allowed=True)
    assert U.command_vector(walk, 0.5, 0, 0.2, allowed=True).tolist() == [0.5, 0, 0.2]
    assert U.STAGE_PROFILES["low_gain"].kp_scale < 1.0 and list(U.STAGE_PROFILES) == list(G.STAGES)


def check_the_robot_kit_ships_the_contract_and_the_robot_loads_only_a_matching_copy(tmp_path, monkeypatch):
    from robotcontrol.configs import contract as C
    from robotcontrol.tools import robot_kit

    files = robot_kit.contract_files()
    assert set(files) == {"contracts.lock.json", "unite_contract.json"}
    # on the robot: no UNITE checkout beside the kit, only the shipped copy
    copy = tmp_path / "unite_contract.json"
    copy.write_text(files["unite_contract.json"], encoding="utf-8")
    monkeypatch.setattr(C, "_global_contract_path", lambda pinned: tmp_path / "absent" / "contract.json")
    monkeypatch.setattr(C, "KIT_CONTRACT", copy)
    assert C.load().has_full
    edited = json.loads(files["unite_contract.json"])
    edited["hashes"]["physics_sha256"] = "0" * 64
    copy.write_text(json.dumps(edited), encoding="utf-8")
    with pytest.raises(C.ContractMismatch, match="stale"):
        C.load()


def test_robot_gate(checks):
    """R43 gate: calibration + sim_real_diff first, stages in order, failures send back, keyed by the ONNX hash."""
    checks(
        check_nothing_runs_before_calibration_and_sim_real_diff,
        check_stages_pass_only_in_order_and_write_the_robot_card,
        check_a_failed_stage_clears_it_and_every_later_stage,
        check_a_new_brain_starts_from_nothing,
        check_the_runner_refuses_a_blocked_stage_before_touching_the_robot,
        check_the_runner_keeps_commands_inside_the_stage_and_the_trained_range,
        check_the_robot_kit_ships_the_contract_and_the_robot_loads_only_a_matching_copy,
    )
