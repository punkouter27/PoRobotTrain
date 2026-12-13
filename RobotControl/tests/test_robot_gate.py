"""PoRobotTrain's R43 deploy gate for full-body UNITE brains: preconditions, stage order, failures, the robot card."""

import json

import numpy as np
import pytest

from robotcontrol.configs import contract as C
from robotcontrol.tools import robot_gate as G

TEST_ENVELOPE = {
    "robot": {
        "calibration": {"parity_rms_deg_max": 2.0, "parity_max_deg_max": 5.0},
        "sim_real_diff": {"max_deg_max": 5.0, "min_ticks": 500},
        "deploy_gate": {"passed": True},
        "bringup_required": ["gantry", "low_gain"],
        "bringup_order": ["gantry", "low_gain", "supported_floor", "free"],
    }
}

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
    if not G.ENVELOPE.is_file():
        env_path = tmp_path / "training-envelope.json"
        env_path.write_text(json.dumps(TEST_ENVELOPE), encoding="utf-8")
        monkeypatch.setattr(G, "ENVELOPE", env_path)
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


def check_nothing_runs_before_calibration(brain, tmp_path):
    G.CALIBRATION.write_text(UNCALIBRATED, encoding="utf-8")
    st = G.status(brain)
    assert not st["checks"]["calibration"]["ok"] and not st["checks"]["sim_real_diff"]["ok"]
    assert not any(v["allowed"] for v in st["stages"].values())
    with pytest.raises(SystemExit, match="not allowed"):
        G.record_stage(brain, "gantry", passed=True)
    G.CALIBRATION.write_text(CALIBRATED, encoding="utf-8")  # the checks of one test share this brain folder


def check_the_first_stage_starts_without_a_diff_and_passes_only_with_one(brain, tmp_path):
    st = G.status(brain)  # calibrated twin, portable brain, no sim_real_diff yet
    assert not st["checks"]["sim_real_diff"]["ok"]
    assert st["stages"]["gantry"]["allowed"]  # the stand run is where the diff is measured
    assert not any(st["stages"][s]["allowed"] for s in ("low_gain", "supported_floor", "free"))
    with pytest.raises(SystemExit, match="cannot be recorded as passed"):
        G.record_stage(brain, "gantry", passed=True)
    sim, real = _logs(tmp_path, offset_deg=7.0)  # a 7 deg twin gap is over the 5 deg limit
    G.record_diff(brain, sim, real)
    st = G.status(brain)
    assert st["stages"]["gantry"]["allowed"] and not st["stages"]["low_gain"]["allowed"]  # measure again, no further
    with pytest.raises(SystemExit, match="cannot be recorded as passed"):
        G.record_stage(brain, "gantry", passed=True, log=real)
    assert not G.status(brain)["stages"]["gantry"]["passed"]
    sim, real = _logs(tmp_path, offset_deg=2.0)
    assert G.record_diff(brain, sim, real)["ticks"] >= 500
    with pytest.raises(SystemExit, match="not from this run's log"):  # a diff of another run does not vouch for this
        G.record_stage(brain, "gantry", passed=True, log=tmp_path / "another_run.npz")
    st = G.record_stage(brain, "gantry", passed=True, log=real)
    assert st["stages"]["gantry"]["passed"] and st["stages"]["low_gain"]["allowed"]


def check_a_failed_first_stage_is_recorded_without_a_diff(brain):
    (brain / "policy.onnx").write_bytes(b"another brain: a new file, so a gate record with no diff")
    st = G.record_stage(brain, "gantry", passed=False, note="safety trip")
    assert not st["stages"]["gantry"]["passed"] and st["next_stage"] == "gantry"
    assert G.load_record(brain / "policy.onnx")["failures"][-1]["note"] == "safety trip"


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
    args = U.build_parser().parse_args([str(brain), "--stage", "low_gain", "--target", "real", "--yes"])
    assert U.run_stage(args) == 5  # no sim_real_diff and gantry not passed: the gate blocks low_gain
    G.CALIBRATION.write_text(UNCALIBRATED, encoding="utf-8")
    args = U.build_parser().parse_args([str(brain), "--stage", "gantry", "--target", "real", "--yes"])
    assert U.run_stage(args) == 5  # no calibrated twin: the gate blocks the first stage too
    G.CALIBRATION.write_text(CALIBRATED, encoding="utf-8")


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


@pytest.mark.skipif(not C.load().has_full, reason="PoPunkouterSoftware/docs/unite not present")
def check_the_robot_kit_ships_the_contract_and_the_robot_loads_only_a_matching_copy(tmp_path, monkeypatch):
    from robotcontrol.tools import robot_kit

    files = robot_kit.contract_files()
    assert set(files) == {"contracts.lock.json", "unite_contract.json"}
    # on the robot: no UNITE checkout beside the kit, only the shipped copy
    copy = tmp_path / "unite_contract.json"
    copy.write_text(files["unite_contract.json"], encoding="utf-8")
    monkeypatch.setattr(C, "_model_contract_path", lambda pinned: tmp_path / "absent" / "contract.json")
    monkeypatch.setattr(C, "KIT_CONTRACT", copy)
    assert C.load().has_full
    edited = json.loads(files["unite_contract.json"])
    edited["hashes"]["physics_sha256"] = "0" * 64
    copy.write_text(json.dumps(edited), encoding="utf-8")
    with pytest.raises(C.ContractMismatch, match="stale"):
        C.load()


def check_a_ticket_allows_one_stage_of_one_brain_until_it_expires(brain, tmp_path, monkeypatch):
    from robotcontrol import unite_runner as U

    with pytest.raises(SystemExit, match="BLOCKED"):
        G.issue_ticket(brain, "low_gain")  # no sim_real_diff, gantry not passed: the laptop gate issues nothing
    G.CALIBRATION.write_text(UNCALIBRATED, encoding="utf-8")
    with pytest.raises(SystemExit, match="BLOCKED"):
        G.issue_ticket(brain, "gantry")  # no calibrated twin: nothing for the first stage either
    G.CALIBRATION.write_text(CALIBRATED, encoding="utf-8")
    t = G.issue_ticket(brain, "gantry")  # the first stage needs no diff: it is where the diff is measured
    (brain / G.TICKET).write_text(json.dumps(t), encoding="utf-8")
    assert G.ticket_allows(brain, "gantry")["ok"]
    assert "not 'low_gain'" in G.ticket_allows(brain, "low_gain")["why"][0]
    assert "expired" in G.ticket_allows(brain, "gantry", now=t["expires_epoch"] + 1)["why"][0]
    # on the robot (no UNITE tools): the runner decides from the ticket, and refuses a changed brain
    monkeypatch.setattr(G, "gate_available", lambda: False)
    monkeypatch.setattr(U, "build_runner", lambda *a, **k: (_ for _ in ()).throw(RuntimeError("built")))
    args = U.build_parser().parse_args([str(brain), "--stage", "low_gain", "--target", "real", "--yes"])
    assert U.run_stage(args) == 5
    (brain / "policy.onnx").write_bytes(b"swapped after the ticket was issued")
    assert "different policy" in G.ticket_allows(brain, "gantry")["why"][0]


def check_push_refuses_a_robot_running_older_code(brain, tmp_path, monkeypatch):
    from robotcontrol.tools import robot_kit

    G.record_diff(brain, *_logs(tmp_path, offset_deg=1.0))
    monkeypatch.setattr(
        robot_kit, "robot_kit_status", lambda host=None: {"current": False, "robot": None, "laptop": "ab" * 32}
    )
    monkeypatch.setattr(G.subprocess, "run", lambda *a, **k: (_ for _ in ()).throw(AssertionError("copied")))
    with pytest.raises(SystemExit, match="older PoRobotTrain code"):
        G.push(brain, "gantry")


def _make_posture(brain, posture):
    sc = (
        {"scope": "portable", "ready": True, "portable": True}
        if posture == "standing"
        else {"scope": "posture", "posture": posture, "ready": True, "portable": False}
    )
    (brain / "policy.json").write_text(json.dumps(sc), encoding="utf-8")


def check_a_posture_brain_has_its_own_short_stage_list(brain, tmp_path, monkeypatch):
    seen = []
    monkeypatch.setattr(G, "_verify", lambda onnx, flag: seen.append(flag) or {"ok": True, "why": []})
    (brain / "policy.onnx").write_bytes(b"a posture brain: a new file, so a gate record of its own")
    _make_posture(brain, "supine")
    st = G.status(brain)
    assert st["posture"] == "supine" and list(st["stages"]) == ["supine"] and "posture_portable" in st["checks"]
    assert seen == ["--require-posture=supine"]  # never --require-portable / --require-robot-ready
    assert st["stages"]["supine"]["allowed"]  # its one stage is its first stage: it starts without a diff
    with pytest.raises(SystemExit, match="cannot be recorded as passed"):
        G.record_stage(brain, "supine", passed=True)  # and passes only with one
    G.record_diff(brain, *_logs(tmp_path, offset_deg=1.0))
    assert G.status(brain)["stages"]["supine"]["allowed"]
    for wrong in ("gantry", "free"):
        with pytest.raises(SystemExit, match="not a stage for a supine brain"):
            G.record_stage(brain, wrong, passed=True)
        with pytest.raises(SystemExit, match="not a stage"):
            G.issue_ticket(brain, wrong)
    assert G.issue_ticket(brain, "supine")["stage"] == "supine"
    card_before = (brain / "policy.training.json").read_text(encoding="utf-8")
    st = G.record_stage(brain, "supine", passed=True)
    assert st["next_stage"] is None
    assert (brain / "policy.training.json").read_text(encoding="utf-8") == card_before  # no robot card
    _make_posture(brain, "gantry")
    assert list(G.status(brain)["stages"]) == ["gantry"]
    _make_posture(brain, "standing")
    st = G.status(brain)
    assert "supine" not in st["stages"] and list(st["stages"]) == list(G.STANDING_STAGES)


def check_the_runner_refuses_a_posture_brain_in_the_wrong_stage_before_anything(brain, monkeypatch):
    from robotcontrol import unite_runner as U

    monkeypatch.setattr(U, "build_runner", lambda *a, **k: (_ for _ in ()).throw(AssertionError("built")))
    monkeypatch.setattr(G, "status", lambda *a, **k: (_ for _ in ()).throw(AssertionError("gate asked")))
    for posture, stage in (("supine", "gantry"), ("gantry", "supine"), ("gantry", "free"), ("standing", "supine")):
        _make_posture(brain, posture)
        args = U.build_parser().parse_args([str(brain), "--stage", stage, "--target", "real", "--yes"])
        assert U.run_stage(args) == 5, (posture, stage)
    assert U.posture_refusal("gantry", "gantry") is None and U.posture_refusal("standing", "gantry") is None
    assert U.stage_scene("gantry", "gantry") == "gantry" and U.stage_scene("gantry", "standing") == "stand"
    sup = U.safety_config("supine", "supine", {"posture": {"limits": {"max_joint_speed_rad_s": 1.0,
                                                                      "max_torque_frac": 0.5}}}, 25.0)  # fmt: skip
    assert sup.up_axis_body == U.SUPINE_UP_BODY and sup.effort_frac == 0.5 and sup.max_slew_legs_waist == 1.0
    assert U.STAGE_PROFILES["supine"].kp_scale == 1.0  # lying flat: the trained gains (owner 2026-12-03)
    walk = {"skill": {"command_ranges": {"vx": [0.2, 0.35], "vy": [0.5, 1.0], "wz": [0, 0]}}}
    assert U.command_vector(walk, 0.3, 0.8, 0, allowed=False, posture="supine").tolist() == [0.3, 0.8, 0]
    with pytest.raises(SystemExit, match="outside"):
        U.command_vector(walk, 0.5, 0.8, 0, allowed=False, posture="supine")


def check_observe_run_auto_detects_robot_iface(brain, monkeypatch):
    from robotcontrol import unite_runner as U
    from robotcontrol.interfaces import unitree_interface as UI

    monkeypatch.setattr(UI, "detect_robot_iface", lambda: None)
    monkeypatch.setattr(U, "build_runner", lambda *a, **k: (_ for _ in ()).throw(AssertionError("built")))
    args = U.build_parser().parse_args([str(brain), "--stage", "gantry", "--target", "real", "--observe"])
    assert U.run_stage(args) == 3
    seen = {}

    def capture(*a, **k):
        seen["iface"] = k.get("iface")
        raise RuntimeError("stop-after-capture")

    monkeypatch.setattr(UI, "detect_robot_iface", lambda: "eth0")
    monkeypatch.setattr(U, "build_runner", capture)
    args = U.build_parser().parse_args([str(brain), "--stage", "gantry", "--target", "real", "--observe"])
    with pytest.raises(RuntimeError, match="stop-after-capture"):
        U.run_stage(args)
    assert seen["iface"] == "eth0"


def test_robot_gate(checks):
    """R43 gate: calibration first, the first stage measures sim_real_diff and passes only with it, stages in order,
    failures send back, keyed by the ONNX hash."""
    checks(
        check_nothing_runs_before_calibration,
        check_the_first_stage_starts_without_a_diff_and_passes_only_with_one,
        check_a_failed_first_stage_is_recorded_without_a_diff,
        check_stages_pass_only_in_order_and_write_the_robot_card,
        check_a_failed_stage_clears_it_and_every_later_stage,
        check_a_new_brain_starts_from_nothing,
        check_the_runner_refuses_a_blocked_stage_before_touching_the_robot,
        check_the_runner_keeps_commands_inside_the_stage_and_the_trained_range,
        check_the_robot_kit_ships_the_contract_and_the_robot_loads_only_a_matching_copy,
        check_a_ticket_allows_one_stage_of_one_brain_until_it_expires,
        check_push_refuses_a_robot_running_older_code,
        check_a_posture_brain_has_its_own_short_stage_list,
        check_the_runner_refuses_a_posture_brain_in_the_wrong_stage_before_anything,
        check_observe_run_auto_detects_robot_iface,
    )
