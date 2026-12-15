"""UNITE v3.2 posture brains on the twin, the lying-flat leg tests, the bring-up report and the service desk.

No robot: every real-robot path is checked for its refusal ('needs robot', typed confirmation), never run."""

import json
import platform
import shutil
import time
from pathlib import Path

import numpy as np
import pytest

from robotcontrol.configs import contract as C
from robotcontrol.configs import postures as P

from .fixtures import make_unite_brain

pytestmark = pytest.mark.integration  # MuJoCo, physics, subprocesses

AIR = {"vx": [0.3, 0.6], "vy": [0.0, 0.0], "wz": [0.0, 0.0]}
CYCLE = {"vx": [0.2, 0.35], "vy": [0.5, 1.0], "wz": [0.0, 0.0]}


def check_the_twin_starts_gantry_and_supine_the_way_postures_json_says():
    from robotcontrol.interfaces.mujoco_interface import MujocoInterface

    g = MujocoInterface(scene="gantry")
    g.connect()
    assert P.lowest_collision_z(g.model, g.data) >= 0.12  # feet clear of the floor
    assert abs(g.data.qpos[2] - (0.7332 + 0.18)) < 0.01  # 0.18 m above the standing keyframe
    for _ in range(100):
        g.send_low_cmd(g.joint_map.defaults, g.joint_map.kp, g.joint_map.kd)
        g.step()
    assert g.anchor_drift() < 0.01 and g.data.ncon == 0
    s = MujocoInterface(scene="supine")
    s.connect()
    assert s.data.qpos[2] < 0.3 and s.up_body[0] > 0.9  # low, chest (body x) up
    assert P.up_score(s.data.qpos[3:7], s.up_body) > 0.999
    q0 = s.data.qpos.copy()
    s.reset()
    assert np.allclose(s.data.qpos, q0)  # the settled start is reused


@pytest.mark.skipif(not C.load().has_full, reason="PoPunkouterSoftware/docs/unite not present")
def check_the_player_feeds_the_skill_command_and_clock(tmp_path):
    from robotcontrol.execution.unite_play import BrainPlayer, run

    b = make_unite_brain(tmp_path / "air", posture="gantry", skill="air_step", command_ranges=AIR)
    pl = BrainPlayer(b / "policy.onnx")
    assert pl.posture == "gantry" and pl.scene == "gantry" and np.allclose(pl.command, [0.45, 0.0, 0.0])
    assert pl.set_command([5.0, 1.0, -1.0]).tolist() == [0.6, 0.0, 0.0]  # clamped to the trained range
    seen = []
    orig = pl.iface.build

    def spy(s, prev, cmd, t, gait_period_s=0.8):
        seen.append((np.asarray(cmd).copy(), t, gait_period_s))
        return orig(s, prev, cmd, t, gait_period_s)

    pl.iface.build = spy
    for _ in range(30):
        pl.step()
    assert all(p == 1.0 for _c, _t, p in seen) and seen[-1][1] > 0.2  # the cycle clock, not the gait clock
    assert np.allclose(seen[0][0], [0.45, 0.0, 0.0])  # first latched command (still -> taken at once)
    st = pl.state()
    assert len(st["q"]) == 26 and len(st["base"]["quat"]) == 4 and st["phase"] is not None
    pl.close()
    sup = make_unite_brain(tmp_path / "sup", posture="supine", skill="supine_hold")
    res = run(sup / "policy.onnx", 3.0, False, None)
    assert res["posture"] == "supine" and res["falls"] == 0 and res["pushes_mps"] == []
    std = make_unite_brain(tmp_path / "std")
    res = run(std / "policy.onnx", 1.0, False, None, scene="stand")
    assert res["posture"] == "standing" and "scene_stand" in res["scene"]


@pytest.mark.skipif(not C.load().has_full, reason="PoPunkouterSoftware/docs/unite not present")
def check_a_supine_stage_runs_on_the_twin_with_trained_gains(tmp_path):
    from robotcontrol import unite_runner as U

    b = make_unite_brain(tmp_path / "cyc", posture="supine", skill="supine_leg_cycle", command_ranges=CYCLE)
    args = U.build_parser().parse_args([str(b), "--stage", "supine", "--target", "sim", "--no-realtime",
                                        "--duration", "2", "--vx", "0.3", "--vy", "0.8",
                                        "--log-dir", str(tmp_path / "logs")])  # fmt: skip
    assert U.run_stage(args) == 0
    log = next((tmp_path / "logs").glob("*.npz"))
    d = np.load(log)
    assert np.allclose(d["command"][-1], [0.3, 0.8, 0.0]) and not np.any(d["flags"] & 1)
    itf, runner, _ = U.build_runner(b, "supine", "sim", command=np.zeros(3), log_dir=None)
    assert runner.posture_clock is not None and runner.safety.cfg.up_axis_body == U.SUPINE_UP_BODY
    assert np.allclose(runner.kp_full, runner.role.kp)  # the gains the brain was trained with


def check_lying_flat_sweeps_run_on_the_twin_and_fit_and_diff(tmp_path):
    from robotcontrol.tools import supine_tests as S

    plan = S.plan_json()
    assert len(plan["tests"]) == 12 and all(t["peak_speed_rad_s"] <= 0.25 for t in plan["tests"])
    assert all(t["amplitude_deg"] <= S.MAX_AMP_DEG for t in plan["tests"])
    with pytest.raises(SystemExit, match="legs only"):
        S.plan(["head_yaw_joint"])
    res = S.run_all("sim", ["left_knee_joint"], tmp_path)
    assert res["ok"], res
    meta = res["tests"][0]
    assert meta["kind"] == "supine_sweep" and meta["posture"] == "supine" and Path(meta["log"]).is_file()
    d = S.diff(Path(meta["log"]))
    assert d["max_deg"] < 1.0 and d["joint"] == "left_knee_joint"  # the twin replays itself
    cal = tmp_path / "cal.yaml"
    shutil.copy(Path(S.__file__).parents[1] / "configs" / "sim_calibration.yaml", cal)
    f = S.fit(Path(meta["log"]), write=True, cal_path=cal)
    import yaml

    raw = yaml.safe_load(cal.read_text(encoding="utf-8"))
    assert raw["joints"]["left_knee_joint"] == f["entry"] and "left_knee_joint" in raw["supine_fits"]
    assert raw["joints"]["head_yaw_joint"]["frictionloss"] == 0.04657  # other entries kept


def check_the_lying_check_refuses_a_robot_that_is_not_flat():
    from robotcontrol.tools import supine_tests as S

    class St:
        imu_quat = np.array([1.0, 0.0, 0.0, 0.0])  # upright

    assert "not lying flat" in S.lying_check(St())
    St.imu_quat = np.array(P.SUPINE_TURN)
    assert S.lying_check(St()) is None


@pytest.mark.skipif(not C.load().has_full, reason="PoPunkouterSoftware/docs/unite not present")
def check_the_bringup_report_diffs_records_and_writes_a_summary(tmp_path, monkeypatch):
    from robotcontrol.tools import bringup_report as BR
    from robotcontrol.tools import robot_gate as G

    monkeypatch.setattr(G, "GATE_DIR", tmp_path / "gate")
    monkeypatch.setattr(G, "_verify", lambda onnx, flag: {"ok": True, "why": []})
    monkeypatch.setattr(G, "calibration_check", lambda path=None, limits=None: {"ok": True, "why": []})
    b = make_unite_brain(tmp_path / "sup", posture="supine", skill="supine_hold")
    from robotcontrol import unite_runner as U

    itf, runner, stem = U.build_runner(b, "supine", "sim", command=np.zeros(3), realtime=False,
                                       log_dir=tmp_path / "runs")  # fmt: skip
    runner.status_hz = 0.0
    with itf:
        runner.run(duration_s=11.0)
    real = tmp_path / "runs" / f"{stem}.npz"  # a twin run stands in for the robot's log
    s = BR.report(b, "supine", real, "pass", out_dir=tmp_path / "bringup")
    assert s["sim_real_diff"]["ok"] and s["sim_real_diff"]["ticks"] >= 500, s
    assert s["outcome"] == "pass" and s["next_stage"] is None and s["posture"] == "supine"
    assert "--measured-from PoRobotTrain/RobotControl/configs/sim_calibration.yaml" in s["measured_json_command"]
    assert Path(s["summary_file"]).is_file() and Path(s["summary_file"]).with_suffix(".md").is_file()
    # the log says which brain and stage it is a run of: it is never evidence for another brain or stage
    assert BR.log_refusal(real, G.sha256_file(b / "policy.onnx"), "supine") is None
    assert "another brain" in BR.log_refusal(real, "0" * 64, "supine")
    with pytest.raises(SystemExit, match="is a supine run, not a gantry run"):
        BR.report(b, "gantry", real, None, out_dir=tmp_path / "bringup")


def test_posture_twin(checks):
    """Gantry / supine starts, the posture clock, the supine stage, lying-flat sweeps + fit + diff, bring-up report."""
    checks(
        check_the_twin_starts_gantry_and_supine_the_way_postures_json_says,
        check_the_player_feeds_the_skill_command_and_clock,
        check_a_supine_stage_runs_on_the_twin_with_trained_gains,
        check_lying_flat_sweeps_run_on_the_twin_and_fit_and_diff,
        check_the_lying_check_refuses_a_robot_that_is_not_flat,
        check_the_bringup_report_diffs_records_and_writes_a_summary,
    )


# ---------------------------------------------------------------------------------------------- the service desk
def desk(tmp_path, monkeypatch):
    from robotcontrol.behaviours import service as S
    from robotcontrol.behaviours import unite_desk as D

    lib = tmp_path / "lib"
    make_unite_brain(lib / "r1_supine_hold", posture="supine", skill="supine_hold")
    make_unite_brain(lib / "r1_stand")
    make_unite_brain(lib / "r1_supine_draft", posture="supine", skill="supine_hold", posture_portable=False)
    (tmp_path / "brains.json").write_text(json.dumps({"brains": []}), encoding="utf-8")
    monkeypatch.setattr(D, "DEFAULT_DIRS", (lib,))
    monkeypatch.setattr(D, "STORE_INDEX", tmp_path / "brains.json")
    monkeypatch.setattr(D, "ACCEPT_DIR", tmp_path / "accept")
    svc = S.Service()
    svc.desk.data_dir = tmp_path / "user"
    started = []

    def fake_start(job, cmd, p, pty=False):
        started.append((job, cmd))
        svc.job = job

    monkeypatch.setattr(svc, "_start", fake_start)
    # onnxruntime's first import asks platform.system(), which on Windows runs `ver` once: cache it before the guard
    # below forbids every subprocess (the desk test failed when run on its own).
    platform.uname()
    monkeypatch.setattr("subprocess.run", lambda *a, **k: (_ for _ in ()).throw(AssertionError(f"ran {a}")))
    monkeypatch.setattr("urllib.request.urlopen", lambda *a, **k: (_ for _ in ()).throw(AssertionError("opened")))
    svc.started = started
    svc.stray_dir = tmp_path / "elsewhere"
    yield svc
    svc.desk.play_stop()


def check_the_library_lists_local_brains_and_an_empty_store(desk):
    code, lib = desk.console.handle_get("/unite/brains")
    assert code == 200 and lib["store"]["ok"] and lib["store"]["count"] == 0
    by = {b["name"]: b for b in lib["brains"]}
    sup, std = by["r1_supine_hold"], by["r1_stand"]
    assert sup["posture"] == "supine" and sup["posture_portable"] and not sup["portable"] and sup["playable"]
    assert std["posture"] == "standing" and std["portable"] and std["corners"] == {"nominal": True, "motor_weak": True}
    draft = by["r1_supine_draft"]  # in a library folder but not Complete in PoPunkouterSoftware
    assert not draft["playable"] and draft["why_not_playable"] == "not Complete in PoPunkouterSoftware"
    with pytest.raises(ValueError, match="not Complete in PoPunkouterSoftware"):
        desk.console.handle_post("/unite/play/start", {"path": draft["path"], "scene": "supine"})
    with pytest.raises(ValueError, match="not Complete in PoPunkouterSoftware"):
        desk.console.handle_post("/unite/accept", {"path": draft["path"]})
    # no back door around Step 6: the library folders are fixed and there is no endpoint to add one
    from robotcontrol.behaviours import unite_desk as D

    assert desk.console.handle_post("/unite/brains/dirs", {"dirs": [str(desk.stray_dir)]}) is None  # unknown route
    assert lib["dirs"] == [str(d) for d in D.DEFAULT_DIRS]


def check_the_library_never_reads_popunkoutersoftware_training_folders():
    from robotcontrol import PROJECT_ROOT
    from robotcontrol.behaviours import unite_desk as D

    assert D.DEFAULT_DIRS == (PROJECT_ROOT / "unite" / "brains",)  # UNITE R52: one folder, committed
    assert not any("PoPunkouterSoftware" in str(d) for d in D.DEFAULT_DIRS)


@pytest.mark.skipif(not C.load().has_full, reason="PoPunkouterSoftware/docs/unite not present")
def check_the_viewer_plays_a_posture_brain_and_takes_commands(desk):
    code, lib = desk.console.handle_get("/unite/brains")
    sup = next(b for b in lib["brains"] if b["name"] == "r1_supine_hold")
    code, res = desk.console.handle_post("/unite/play/start", {"path": sup["path"], "scene": "supine"})
    assert code == 200 and res["running"] and res["posture"] == "supine", res
    time.sleep(0.5)
    code, st = desk.console.handle_get("/unite/play")
    assert st["running"] and st["t"] > 0.1 and st["scene"] == "supine" and len(st["q"]) == 26
    code, res = desk.console.handle_post("/unite/play/command", {"command": [1, 1, 1]})
    assert res["command"] == [0.0, 0.0, 0.0]  # supine_hold was trained on zero only
    with pytest.raises(ValueError, match="not a brain"):
        desk.console.handle_post("/unite/play/start", {"path": str(Path(P.__file__))})
    stray = make_unite_brain(desk.stray_dir / "stray", posture="supine", skill="supine_hold")
    with pytest.raises(ValueError, match="library folder"):  # a real brain outside the library is not run
        desk.console.handle_post("/unite/play/start", {"path": str(stray)})
    assert desk.console.handle_post("/unite/play/stop", {})[1]["ok"]
    assert not desk.console.handle_get("/unite/play")[1]["running"]


def check_robot_paths_say_needs_robot_and_open_no_connection(desk):
    lib = desk.console.handle_get("/unite/brains")[1]
    sup = next(b for b in lib["brains"] if b["name"] == "r1_supine_hold")
    assert not desk.real_connected
    code, res = desk.console.handle_post("/unite/gate/push", {"path": sup["path"], "stage": "supine"})
    assert code == 409 and res["needs_robot"]
    code, res = desk.console.handle_post("/unite/stage/start", {"path": sup["path"], "stage": "supine",
                                                                "target": "real"})  # fmt: skip
    assert code == 400 and "type the stage name" in res["error"]
    code, res = desk.console.handle_post("/unite/stage/start", {"path": sup["path"], "stage": "supine",
                                                                "target": "real", "confirm_text": "supine"})  # fmt: skip
    assert code == 409 and res["needs_robot"]
    code, res = desk.console.handle_post("/unite/stage/start", {"path": sup["path"], "stage": "free",
                                                                "target": "sim"})  # fmt: skip
    assert code == 400 and "posture brain" in res["error"]
    code, res = desk.console.handle_post("/supine/run", {"target": "real", "confirm_text": "supine"})
    assert code == 409 and res["needs_robot"]
    code, res = desk.console.handle_post("/jog", {"joint": "left_knee_joint", "step_deg": 2, "target": "real"})
    assert code == 409 and res["needs_robot"]
    with pytest.raises(ValueError, match="at most"):
        desk.console.handle_post("/jog", {"joint": "left_knee_joint", "step_deg": 9, "target": "sim"})
    code, _body, _ctype = desk.console.handle_get("/camera.png?source=real")
    assert code == 503 and b"robot not connected" in _body
    code, res = desk.console.handle_get("/camera/real")
    assert code == 503 and res["error"] == "robot not connected"
    assert desk.started == []  # nothing was started, nothing reached for the robot
    code, res = desk.console.handle_post("/unite/stage/start", {"path": sup["path"], "stage": "supine",
                                                                "target": "sim"})  # fmt: skip
    assert code == 200 and desk.started[-1][0] == "stage_sim" and "--telemetry-lines" in desk.started[-1][1]
    assert "--realistic" in desk.started[-1][1]  # the app rehearses on the calibrated twin
    desk.job = None
    arm = ["left_shoulder_pitch_joint", "left_elbow_joint", "left_wrist_roll_joint"]
    code, res = desk.console.handle_post(
        "/unite/stage/start", {"path": sup["path"], "stage": "supine", "target": "sim", "active_joints": arm}
    )
    assert code == 200 and res["job"] == "stage_sim"
    cmd = desk.started[-1][1]
    assert cmd.count("--active-joint") == len(arm)
    assert all(j in cmd for j in arm)
    desk.job = None
    with pytest.raises(ValueError, match="unknown active joints"):
        desk.console.handle_post(
            "/unite/stage/start",
            {"path": sup["path"], "stage": "supine", "target": "sim", "active_joints": ["not_a_joint"]},
        )
    code, res = desk.console.handle_post("/jog", {"joint": "left_knee_joint", "step_deg": 2, "target": "sim"})
    assert code == 200 and abs(res["to_deg"] - res["from_deg"] - 2.0) < 1e-9 and desk.started[-1][0] == "move_virtual"


def check_the_log_fetched_is_this_brains_stage_run_and_the_robot_code_updates_as_a_job(desk, monkeypatch):
    import subprocess

    from robotcontrol.behaviours import unite_desk as D
    from robotcontrol.tools import robot_kit as K
    from robotcontrol.utils import sha256_file

    sup = next(b for b in desk.console.handle_get("/unite/brains")[1]["brains"] if b["name"] == "r1_supine_hold")
    desk.job, desk.desk.last_stage, before = None, {}, len(desk.started)  # the checks of this test share one service
    assert desk.console.handle_post("/unite/stage/fetch_log", {})[0] == 400  # which brain, which stage?
    body = {"path": sup["path"], "stage": "supine"}
    assert desk.console.handle_post("/unite/stage/fetch_log", body)[1]["needs_robot"]
    code, kit = desk.console.handle_get("/robot/kit")
    assert kit["ok"] and not kit["connected"] and kit["robot"] is None and kit["laptop"] == K.code_sha256()
    assert desk.console.handle_post("/robot/kit/update", {})[1]["needs_robot"]
    assert len(desk.started) == before
    desk.real_connected = True
    calls = []
    monkeypatch.setattr(
        D.subprocess, "run", lambda cmd, **kw: calls.append(cmd) or subprocess.CompletedProcess(cmd, 0, "", "")
    )
    code, res = desk.console.handle_post("/unite/stage/fetch_log", body)
    assert code == 404 and "no supine run of this brain" in res["error"]
    assert f"{sha256_file(Path(sup['path']))[:16]}_supine_real_*.npz" in calls[-1][-1]  # never "the newest log"
    monkeypatch.setattr(K, "robot_kit_status", lambda host=None: {"current": False, "robot": "ab" * 32, "laptop": "x"})
    code, kit = desk.console.handle_get("/robot/kit?refresh=1")
    assert kit["connected"] and kit["current"] is False and kit["robot"] == "ab" * 32
    code, res = desk.console.handle_post("/robot/kit/update", {})
    assert code == 200 and desk.started[-1][0] == "kit_update" and "--push" in desk.started[-1][1]


def test_unite_desk(checks):
    """Library, viewer, bring-up and bench endpoints of the behaviour service; robot paths refuse without a robot."""
    checks(
        check_the_library_lists_local_brains_and_an_empty_store,
        check_the_library_never_reads_popunkoutersoftware_training_folders,
        check_the_viewer_plays_a_posture_brain_and_takes_commands,
        check_robot_paths_say_needs_robot_and_open_no_connection,
        check_the_log_fetched_is_this_brains_stage_run_and_the_robot_code_updates_as_a_job,
    )
