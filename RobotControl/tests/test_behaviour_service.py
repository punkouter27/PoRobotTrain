"""Behaviour service: robot runs are gated on preview + fresh read-only check + confirmation."""

import json
import threading
import time
import urllib.request

import pytest

from robotcontrol.behaviours import service as S

pytestmark = pytest.mark.integration  # MuJoCo, physics, an HTTP server or subprocesses


def svc(monkeypatch):
    s = S.Service()
    started = []

    def fake_start(job, cmd, p, pty=False):
        started.append((job, cmd, pty))
        s.job = job

    monkeypatch.setattr(s, "_start", fake_start)
    # the pre-flight checklist gate has its own tests (test_console.py); these tests cover the older gates
    monkeypatch.setattr(s.console, "preflight_why_not", lambda scope="skill": None)
    s.started = started
    return s


P = {"behaviour": "neck_turn", "amplitude": 10.0, "freq": 0.2, "duration": 20.0}


def check_params_validated():
    assert S.parse_params({}) == P
    with pytest.raises(ValueError):
        S.parse_params({"amplitude": 45})
    with pytest.raises(ValueError):
        S.parse_params({"behaviour": "dance"})


def check_run_refused_until_preview_and_check(svc):
    assert "confirmation" in svc.run(P, confirm=False)["error"]
    assert "preview" in svc.run(P, confirm=True)["error"]
    svc.previewed = dict(P)
    assert "check" in svc.run(P, confirm=True)["error"]
    svc.checked, svc.checked_at = dict(P), time.time() - S.CHECK_VALID_S - 1  # stale
    assert "check" in svc.run(P, confirm=True)["error"]
    svc.checked_at = time.time()
    other = dict(P, amplitude=20.0)  # different settings
    assert "preview" in svc.run(other, confirm=True)["error"]
    assert svc.run(P, confirm=True) == {"ok": True}
    job, cmd, pty = svc.started[-1]
    assert job == "run" and pty and "--go" in cmd[-1] and "--amplitude 10" in cmd[-1]
    assert "busy" not in svc.status() and svc.status()["job"] == "run"


def check_preview_targets_sim_and_check_is_read_only(svc):
    svc.preview(P)
    assert svc.started[-1][1][-2:] == ["--target", "sim"]
    svc.job = None
    svc.check(P)
    remote = svc.started[-1][1][-1]
    assert "--target real" in remote and "--go" not in remote


def check_http_api(svc):
    srv = S.ThreadingHTTPServer(("127.0.0.1", 0), S.make_handler(svc))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        st = json.load(urllib.request.urlopen(base + "/status"))
        assert st["can_run_robot"] is False
        req = urllib.request.Request(base + "/run", data=json.dumps(dict(P, confirm=True)).encode(), method="POST")
        assert "preview" in json.load(urllib.request.urlopen(req))["error"]
        bad = urllib.request.Request(base + "/preview", data=b'{"amplitude": 90}', method="POST")
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(bad)
    finally:
        srv.shutdown()


def check_failure_reason_is_short_and_plain():
    assert (
        S.failure_reason("ABORT at t=0.40s: right_knee_joint moved 5.1 deg (> 5.0 deg) - only head_yaw_joint may move")
        == "right_knee_joint moved 5.1 deg (> 5.0 deg)"
    )
    assert S.failure_reason("NOT STARTED: head is 14 deg off centre") == "head is 14 deg off centre"
    assert "Connection timed out" in S.failure_reason("ssh: connect to host 1.2.3.4 port 22: Connection timed out")
    assert (
        S.failure_reason(
            "12:00:01 ERROR robotcontrol.execution.policy_runner: SAFETY TRIP: tilt=31.2 deg > 25.0 deg -- damping"
        )
        == "SAFETY TRIP: tilt=31.2 deg > 25.0 deg"
    )
    assert S.failure_reason("refusing: this is a supine posture brain").startswith("refusing: this is a supine")
    assert (
        S.failure_reason("12:00:02 ERROR robotcontrol.unite_runner: deploy gate: free is BLOCKED for this brain")
        == "deploy gate: free is BLOCKED for this brain"
    )
    assert S.failure_reason("t=  1.0s sweep head_yaw target +5.9 actual +7.1 deg") == ""


class _FakeProc:
    def __init__(self, lines, code):
        self.stdout, self._code = iter(lines), code

    def wait(self):
        return self._code


def check_results_reported_per_job(svc):
    svc.job = "preview"
    svc._pump("preview", _FakeProc(["done. other joints moved at most 1.2 deg\n"], 0), P)
    svc.job = "check"
    svc._pump("check", _FakeProc(["ssh: connect to host x port 22: Connection timed out\n"], 255), P)
    r = svc.status()["results"]
    assert r["preview"]["ok"] and r["preview"]["amplitude"] == 10.0 and r["preview"]["reason"] == ""
    assert not r["check"]["ok"] and "timed out" in r["check"]["reason"]
    assert svc.status()["why_not_run"].startswith("run the read-only robot check")


def check_robot_error_keeps_robot_connected_but_unreachable_does_not(svc):
    svc.real_connected = True
    svc.job = "check"
    svc._pump("check", _FakeProc(["runner.py: error: argument behaviour: invalid choice: 'neck_nod'\n"], 2), P)
    assert svc.status()["real_connected"] is True
    assert "invalid choice" in svc.status()["results"]["check"]["reason"]
    svc.job = "check"
    svc._pump("check", _FakeProc(["ssh: connect to host x port 22: Connection timed out\n"], 255), P)
    assert svc.status()["real_connected"] is False


def check_failed_preview_clears_step1_and_names_the_error(svc):
    svc.previewed = P
    svc.job = "preview"
    lines = [
        "Traceback (most recent call last):\n",
        '  File "x.py", line 1\n',
        "RuntimeError: scene failed to load\n",
    ]
    svc._pump("preview", _FakeProc(lines, 1), P)
    assert svc.previewed is None
    assert "scene failed to load" in svc.status()["results"]["preview"]["reason"]


def check_parse_head_lines():
    h = S.parse_head("@head t=4.20 phase=sweep yaw=5.10 pitch=-0.30 target=6.90 other=1.20")
    assert h == {"phase": "sweep", "t": 4.2, "yaw": 5.1, "pitch": -0.3, "target": 6.9, "other": 1.2}
    # the 1 Hz line every deployed runner prints (no pitch)
    h = S.parse_head("t= 18.0s sweep    head_yaw target   +6.9 actual   +2.0 deg   other joints max change 0.0 deg")
    assert h == {"t": 18.0, "phase": "sweep", "target": 6.9, "yaw": 2.0, "other": 0.0}
    assert S.parse_head("check OK") is None


def check_head_readout_in_status_and_not_in_log(svc):
    svc.job = "check"
    svc._pump(
        "check",
        _FakeProc(
            [
                "@head t=0.00 phase=centre yaw=2.00 pitch=-1.00 target=nan other=0.00\n",
                "t=  1.0s centre   head_yaw target   +0.0 actual   +2.1 deg   other joints max change 0.0 deg\n",
            ],
            0,
        ),
        P,
    )
    h = svc.status()["head"]["real"]
    assert h["yaw"] == 2.1 and h["pitch"] == -1.0 and h["source"] == "check" and "target" in h
    assert not any("@head" in line for line in svc.lines)


def check_different_behaviour_requires_own_preview_and_check(svc):
    hw = dict(P, behaviour="hand_wave")
    svc.previewed = dict(P)
    svc.checked, svc.checked_at = dict(P), time.time()
    assert "preview" in svc.run(hw, confirm=True)["error"]


def check_telemetry_parsed_and_monitor_lifecycle(svc, monkeypatch):
    pkt = {
        "t": 1.0,
        "phase": "sweep",
        "primary_label": "R.SHOULDER",
        "actual_deg": 5.2,
        "imu_rpy_deg": [0.1, -0.2, 0.0],
    }
    svc.job = "preview"
    svc._pump("preview", _FakeProc(["@telemetry " + json.dumps(pkt) + "\n", "done.\n"], 0), P)
    st = svc.status()
    assert st["telemetry"]["virtual"]["actual_deg"] == 5.2
    assert not any("@telemetry" in line for line in svc.lines)
    assert len(st["behaviours"]) == 8 and len(st["joint_names"]) == 26  # 4 scripted + 4 trained head skills

    monkeypatch.setattr(S, "robot_stream", lambda *a, **k: iter([{"q": [0.0] * 26, "max_temp_c": 38, "bus_v": 48.0}]))
    assert svc.monitor() == {"ok": True}
    deadline = time.time() + 2.0
    while svc.status()["job"] == "monitor" and time.time() < deadline:
        time.sleep(0.02)
    st = svc.status()
    assert st["job"] is None
    assert st["telemetry"]["real"]["max_temp_c"] == 38
    assert st["results"]["monitor"]["ok"] is True


def check_web_ui_served_and_sim_preview_option(svc):
    srv = S.ThreadingHTTPServer(("127.0.0.1", 0), S.make_handler(svc))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        info = json.load(urllib.request.urlopen(base + "/"))
        assert info["service"] == "porobottrain-behaviours"
        req = urllib.request.Request(base + "/preview", data=json.dumps(dict(P, target="sim")).encode(), method="POST")
        assert json.load(urllib.request.urlopen(req)) == {"ok": True}
        assert svc.started[-1][1][-2:] == ["--target", "sim"]
    finally:
        srv.shutdown()


def check_preview_uses_last_real_pose_for_virtual_matching(svc):
    q_real = [round(i * 0.5, 2) for i in range(26)]
    pkt = {"t": 0.5, "phase": "centre", "primary_label": "HEAD YAW", "actual_deg": 1.0, "q_deg": q_real}
    svc.job = "check"
    svc._pump("check", _FakeProc(["@telemetry " + json.dumps(pkt) + "\n", "done.\n"], 0), P)
    assert svc.last_real_q_deg == q_real

    assert svc.preview(P) == {"ok": True}
    cmd = svc.started[-1][1]
    arg = next(c for c in cmd if c.startswith("--start-q-deg="))[len("--start-q-deg=") :]
    assert len(arg.split(",")) == 26
    assert arg.startswith("0.00,0.50,1.00")


def check_start_pose_with_negative_first_angle_reaches_the_runner(svc):
    """The stand pose starts with left hip pitch -5.7 deg: as a separate argv item argparse took it for a flag and
    every practice check / run failed with 'expected one argument'."""
    from robotcontrol.behaviours import runner

    assert svc.check(P, practice=True) == {"ok": True}
    cmd = svc.started[-1][1]
    arg = next(c for c in cmd if c.startswith("--start-q-deg="))
    assert arg[len("--start-q-deg=") :].startswith("-")
    ns = runner.argparse.ArgumentParser()
    ns.add_argument("--start-q-deg", default=None)
    assert ns.parse_args([arg]).start_q_deg.startswith("-")


def check_snapshot_reads_one_real_sample_over_http(svc, monkeypatch):
    samples = [{"t": 0.1, "q": [0.1] * 26, "max_temp_c": 34}, {"t": 0.2, "q": [0.2] * 26, "max_temp_c": 35}]
    monkeypatch.setattr(S, "robot_stream", lambda *a, **k: iter(samples))
    srv = S.ThreadingHTTPServer(("127.0.0.1", 0), S.make_handler(svc))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        req = urllib.request.Request(base + "/snapshot", data=b"{}", method="POST")
        assert json.load(urllib.request.urlopen(req)) == {"ok": True}
        deadline = time.time() + 2.0
        while svc.status()["job"] == "snapshot" and time.time() < deadline:
            time.sleep(0.02)
        st = svc.status()
        assert st["job"] is None
        assert st["mirror_samples"] == 1
        assert st["telemetry"]["real"]["source"] == "snapshot"
        assert st["telemetry"]["real"]["q_deg"][0] == 5.7
    finally:
        srv.shutdown()


def check_move_joint_safety_and_targets(svc, monkeypatch):
    from robotcontrol.tools import robot_kit as K

    # Legs are stand-locked read-only on physical robot
    with pytest.raises(ValueError):
        svc.move_joint("left_knee_joint", 10.0, target="real", confirm=True)
    # Physical move requires confirmation
    refused = svc.move_joint("head_yaw_joint", 12.0, target="real", confirm=False)
    assert refused["ok"] is False and "confirmation" in refused["error"]
    # Virtual move runs without hardware confirmation
    assert svc.move_joint("head_yaw_joint", 12.0, target="sim", confirm=False) == {"ok": True}
    assert svc.started[-1][0] == "move_virtual"
    assert "robotcontrol.behaviours.move_joint" in svc.started[-1][1]
    svc.job = None
    # Outdated robot kit refuses physical move without starting a job
    monkeypatch.setattr(K, "robot_kit_status", lambda host=None: {"current": False, "robot": "old", "laptop": "new"})
    outdated = svc.move_joint("head_yaw_joint", 12.0, target="real", confirm=True)
    assert outdated["ok"] is False and "older PoRobotTrain code" in outdated["error"]
    # Current kit uses ./run.sh robotcontrol.behaviours.move_joint (no base64 exec injection) with pty
    monkeypatch.setattr(K, "robot_kit_status", lambda host=None: {"current": True, "robot": "abc", "laptop": "abc"})
    assert svc.move_joint("head_yaw_joint", 12.0, target="real", confirm=True) == {"ok": True}
    job, cmd, pty = svc.started[-1]
    assert job == "move_real" and pty is True
    assert "./run.sh robotcontrol.behaviours.move_joint" in cmd[-1]
    assert "base64" not in cmd[-1] and "exec(" not in cmd[-1]


def check_http_body_limits(svc):
    import http.client

    srv = S.ThreadingHTTPServer(("127.0.0.1", 0), S.make_handler(svc))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    port = srv.server_address[1]
    try:
        # Oversized Content-Length -> 413 Payload Too Large
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn.putrequest("POST", "/stop")
        conn.putheader("Content-Length", str(2 * 1024 * 1024 + 1))
        conn.endheaders()
        resp = conn.getresponse()
        assert resp.status == 413
        conn.close()
        # Negative Content-Length -> 400 Bad Request
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn.putrequest("POST", "/stop")
        conn.putheader("Content-Length", "-5")
        conn.endheaders()
        resp = conn.getresponse()
        assert resp.status == 400
        conn.close()
        # Invalid Content-Length -> 400 Bad Request
        conn = http.client.HTTPConnection("127.0.0.1", port, timeout=5)
        conn.putrequest("POST", "/stop")
        conn.putheader("Content-Length", "not-a-number")
        conn.endheaders()
        resp = conn.getresponse()
        assert resp.status == 400
        conn.close()
    finally:
        srv.shutdown()


def check_robot_view_png_endpoint(svc):
    srv = S.ThreadingHTTPServer(("127.0.0.1", 0), S.make_handler(svc))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
        data = urllib.request.urlopen(base + "/robot_view.png?mode=real&cam=iso").read()
        assert data.startswith(b"\x89PNG\r\n\x1a\n") and len(data) > 5000
    finally:
        srv.shutdown()


def check_offline_practice_mode_runs_all_workflow_steps(svc):
    assert svc.status()["real_connected"] is False
    # Snapshot in practice mode immediately populates telemetry.practice without SSH
    assert svc.snapshot(practice=True) == {"ok": True}
    st = svc.status()
    assert st["telemetry"]["practice"]["source"] == "snapshot"
    assert len(st["telemetry"]["practice"]["q_deg"]) == 26

    # Check & Run in practice mode still enforce the Step 1 -> Step 2 -> confirm safety sequence
    assert svc.check(P, practice=True) == {"ok": True}
    assert svc.started[-1][0] == "check" and "--target" in svc.started[-1][1] and "sim" in svc.started[-1][1]
    svc.job = None
    svc.previewed = dict(P)
    svc.checked, svc.checked_at = dict(P), time.time()
    assert "confirmation" in svc.run(P, confirm=False, practice=True)["error"]
    assert svc.run(P, confirm=True, practice=True) == {"ok": True}
    assert svc.started[-1][0] == "run" and "sim" in svc.started[-1][1] and svc.started[-1][2] is False
    svc.job = None

    # Practice slider move works for upper body and still locks legs
    with pytest.raises(ValueError):
        svc.move_joint("left_knee_joint", 10.0, target="practice", confirm=True)
    assert svc.move_joint("head_yaw_joint", 8.0, target="practice", confirm=True) == {"ok": True}
    assert svc.started[-1][0] == "move_practice"
    svc.job = None

    # Practice monitor streams live simulated state and stops cleanly
    assert svc.monitor(practice=True) == {"ok": True}
    deadline = time.time() + 5.0  # the first MuJoCo load in a cold process takes ~0.5 s
    while svc.mirror_samples < 1 and time.time() < deadline:
        time.sleep(0.05)
    assert svc.stop() == {"ok": True}
    deadline = time.time() + 3.0
    while svc.status()["job"] is not None and time.time() < deadline:
        time.sleep(0.05)
    assert svc.status()["job"] is None and svc.status()["mirror_samples"] >= 1


# ------------------------------------------------------------ collected tests: one per behaviour; each check gets fresh fixtures


def test_service_workflow_gates(checks):
    """Preview, read-only check and run gating per behaviour; practice mode; joint moves."""
    checks(
        check_params_validated,
        check_run_refused_until_preview_and_check,
        check_preview_targets_sim_and_check_is_read_only,
        check_different_behaviour_requires_own_preview_and_check,
        check_failed_preview_clears_step1_and_names_the_error,
        check_offline_practice_mode_runs_all_workflow_steps,
        check_start_pose_with_negative_first_angle_reaches_the_runner,
        check_preview_uses_last_real_pose_for_virtual_matching,
        check_move_joint_safety_and_targets,
    )


def test_service_results_and_telemetry(checks):
    """Job results, failure wording, connection state and head/telemetry parsing."""
    checks(
        check_failure_reason_is_short_and_plain,
        check_results_reported_per_job,
        check_robot_error_keeps_robot_connected_but_unreachable_does_not,
        check_parse_head_lines,
        check_head_readout_in_status_and_not_in_log,
        check_telemetry_parsed_and_monitor_lifecycle,
    )


def test_service_http_endpoints(checks):
    """The HTTP API over a real local server: routes, snapshot and the robot view PNG."""
    checks(
        check_http_api,
        check_web_ui_served_and_sim_preview_option,
        check_snapshot_reads_one_real_sample_over_http,
        check_robot_view_png_endpoint,
        check_http_body_limits,
    )


def test_the_real_reading_is_kept_fresh_only_while_connected_and_watched(monkeypatch):
    """Item: the operator should not have to press Read pose again before every real action."""
    s = S.Service()
    calls = []

    def fake_stream(hz, procs, include_telemetry=False, duration=0.0):
        calls.append(duration)
        if answer["robot"]:
            yield {"q": [0.0] * s.jm.num_joints, "max_temp_c": 30, "bus_v": 36.5}

    answer = {"robot": True}
    monkeypatch.setattr(S, "robot_stream", fake_stream)
    now = 1_000_000.0
    assert s.keep_fresh_once(now) is None and not calls  # never connected: no robot contact at all
    s.real_connected = True
    assert s.keep_fresh_once(now) is None and not calls  # connected but no page is open
    s.last_status_at = now
    assert s.keep_fresh_once(now) is True and calls == [2.0]  # one short read-only reading
    assert s.telemetry["real"]["source"] == "auto" and s.telemetry["real"]["max_temp_c"] == 30
    assert s.keep_fresh_once(now + 5) is None  # just read: not due
    s.job = "preview"
    s.telemetry["real"]["at"] = 0.0
    assert s.keep_fresh_once(now + 30) is None  # a job is running: leave the robot to it
    s.job = None
    answer["robot"] = False  # the robot was switched off
    s.last_status_at = now + 60
    assert s.keep_fresh_once(now + 60) is False and s.real_connected  # one miss is not a verdict
    s.last_status_at = now + 90
    assert s.keep_fresh_once(now + 90) is False and not s.real_connected  # two in a row: not connected
    assert s.keep_fresh_once(now + 120) is None  # and it stops asking
