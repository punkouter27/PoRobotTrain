"""Operator console (docs/service_api.md): events, history, limits, pre-flight, E-stop, docs, versions and HTTP routes.
Nothing here touches the robot or writes tracked files."""

import json
import math
import subprocess
import threading
import time
import urllib.error
import urllib.request

import pytest

from robotcontrol.behaviours import ops
from robotcontrol.behaviours import service as S
from robotcontrol.behaviours.console import Console
from robotcontrol.behaviours.telemetry_log import EventLog, TelemetryHistory, gravity_in_body, soc_from_cell_v
from robotcontrol.configs.joint_map import JointMap

pytestmark = pytest.mark.integration  # MuJoCo, physics, an HTTP server or subprocesses

JM = JointMap.load()
N = JM.num_joints


def svc(tmp_path, monkeypatch):
    s = S.Service()
    s.console = Console(s, data_dir=tmp_path / "user_data")
    started = []

    def fake_start(job, cmd, p, pty=False):
        started.append((job, cmd, pty))
        s.job = job

    monkeypatch.setattr(s, "_start", fake_start)
    s.started = started
    return s


# --------------------------------------------------------------------------------------- events + history (#2-#4)
def check_event_log_dedup_filter_and_file(tmp_path):
    log = EventLog(tmp_path / "ev.jsonl")
    assert log.record("warn", "temperature", "hot", dedup_key="k") is not None
    assert log.record("warn", "temperature", "hot again", dedup_key="k") is None  # deduplicated
    log.record("critical", "estop", "stop")
    log.record("info", "job", "done")
    assert [e["kind"] for e in log.list()] == ["job", "estop", "temperature"]  # newest first
    assert [e["kind"] for e in log.list(level="warn")] == ["estop", "temperature"]
    assert log.counts() == {"info": 1, "warn": 1, "critical": 1}
    assert len((tmp_path / "ev.jsonl").read_text().splitlines()) == 3
    with pytest.raises(ValueError):
        log.record("panic", "x", "y")


def check_telemetry_alarms_from_packets(svc):
    temps = [40] * N
    temps[25] = 70
    temps[24] = 58
    q = [0.0] * N
    q[24] = math.degrees(float(JM.limits_hi[24])) - 0.5  # head pitch at its limit
    svc.update_telemetry("real", {"temps_c": temps, "q_deg": q, "bus_v": 30.0}, source="monitor")
    kinds = {(e["kind"], e["level"]) for e in svc.console.events.list()}
    assert ("temperature", "critical") in kinds and ("temperature", "warn") in kinds
    assert ("limit", "warn") in kinds and ("power", "warn") in kinds  # 30 V / 9 cells < 3.5 V


def check_temperature_history_and_power_estimate():
    h = TelemetryHistory(JM.names, series_cells=13)
    t0 = time.time() - 120
    for k in range(120):
        h.add("real", {"temps_c": [30 + k // 10] * N, "bus_v": 54.0 - k * 0.02}, now=t0 + k)
    tm = h.temperatures("real")
    assert len(tm["t"]) == 120 and len(tm["series"]) == N and tm["hottest"]["temp_c"] == 41
    assert tm["rate_c_per_min"][0] == pytest.approx(6.0, abs=0.5)
    pw = h.power("real")
    assert pw["available"] and pw["latest_v"] == pytest.approx(51.62, abs=0.01)
    assert 0 < pw["soc_pct"] < 100 and pw["minutes_left"] is not None and pw["current_a"] is None
    assert h.power("nobody")["available"] is False


def check_soc_curve_and_gravity():
    assert soc_from_cell_v(4.2) == 100 and soc_from_cell_v(2.9) == 0
    assert 40 < soc_from_cell_v(3.75) < 55
    assert gravity_in_body(0, 0) == [-0.0, 0.0, 1.0]
    g = gravity_in_body(0, 90)
    assert g[0] == pytest.approx(-1.0)


def check_imu_check_drift_and_no_data():
    h = TelemetryHistory(JM.names)
    assert h.imu_check("real")["verdict"] == "no_data"
    t0 = time.time() - 30
    for k in range(60):
        h.add("real", {"imu_rpy_deg": [0.1, -0.2, k * 0.05]}, now=t0 + k * 0.5)  # 6 deg/min yaw drift
    im = h.imu_check("real")
    assert im["still"] and im["verdict"] == "warn" and im["yaw_drift_deg_per_min"] == pytest.approx(6.0, abs=0.1)
    assert im["gravity_body"][2] == pytest.approx(1.0, abs=1e-3)


# --------------------------------------------------------------------------------------- limits + pre-flight
def check_limits_only_tighten(svc):
    lim = svc.console.limits
    with pytest.raises(ValueError):
        lim.set({"amplitude_cap_deg": 45})  # above the built-in maximum
    with pytest.raises(ValueError):
        lim.set({"bogus": 1})
    lim.set({"amplitude_cap_deg": 15, "joint_range_frac": 0.5})
    with pytest.raises(ValueError, match="session cap"):
        lim.check_params({"amplitude": 20.0, "freq": 0.2})
    deg, clamped = lim.clamp_joint(JM, "head_yaw_joint", 100.0)
    assert clamped and deg == pytest.approx(57.5, abs=0.01)
    # move_joint applies the cap to the target it sends
    svc.move_joint("head_yaw_joint", 100.0, target="sim")
    assert float(svc.started[-1][1][5]) == pytest.approx(57.5, abs=0.01)
    assert lim.reset()["tightened"] == []


def check_run_needs_preflight(svc, monkeypatch):
    p = {"behaviour": "neck_turn", "amplitude": 10.0, "freq": 0.2, "duration": 20.0}
    svc.previewed, svc.checked, svc.checked_at = dict(p), dict(p), time.time()
    assert "pre-flight" in svc.run(p, confirm=True)["error"]
    assert "pre-flight" in svc.move_joint("head_yaw_joint", 5.0, target="real", confirm=True)["error"]
    assert svc.run(p, confirm=True, practice=True) == {"ok": True}  # practice never needs the checklist
    svc.job = None
    monkeypatch.setattr(
        svc.console.preflight, "auto_checks", lambda: [{"id": "x", "label": "a", "ok": True, "detail": ""}]
    )
    pf = svc.console.preflight
    assert pf.MANUAL == () and pf.state()["complete"]
    assert svc.run(p, confirm=True) == {"ok": True}
    with pytest.raises(ValueError):
        pf.tick("on_stand", True)


def check_preflight_auto_check_failure_blocks(svc, monkeypatch):
    monkeypatch.setattr(
        svc.console.preflight, "auto_checks", lambda: [{"id": "x", "label": "r", "ok": False, "detail": ""}]
    )
    assert "pre-flight checks not passing: r" in svc.console.preflight_why_not()


class _FakeRemote:
    """Stands in for the `ssh -tt` process of a powered run: records the Ctrl-C written to the robot's pty."""

    def __init__(self):
        self.sent = ""
        self.stdin = self

    def write(self, s):
        self.sent += s

    def flush(self):
        pass


@pytest.mark.parametrize(
    ("ssh_exit", "robot", "ok"),
    [(0, "confirmed", True), (1, "confirmed", True), (255, "unconfirmed", False), ("timeout", "unconfirmed", False)],
)
def check_estop_stops_a_real_run_and_reports_delivery(svc, monkeypatch, ssh_exit, robot, ok):
    calls = []

    def fake_run(cmd, **kw):
        calls.append(cmd)
        if ssh_exit == "timeout":
            raise subprocess.TimeoutExpired(cmd, kw.get("timeout"))
        return subprocess.CompletedProcess(cmd, ssh_exit)

    monkeypatch.setattr(S.subprocess, "run", fake_run)
    svc.job, svc.proc, svc._job_is_practice = "run", _FakeRemote(), False
    res = svc.console.estop()
    assert res["stopped"] == ["run"] and res["robot"] == robot and res["ok"] is ok
    assert svc.proc.sent == "\x03"  # Ctrl-C through the pty first
    assert calls and calls[0][-1].startswith("pkill -INT")  # then SIGINT every runner on the robot
    assert any(e["kind"] == "estop" and e["level"] == "critical" for e in svc.console.events.list())
    assert ("error" in res) is (not ok)


def check_estop_ignores_practice_and_training(svc, monkeypatch):
    monkeypatch.setattr(S.subprocess, "run", lambda *a, **k: pytest.fail("no ssh for simulation work"))
    for job, practice in (("run", True), ("train", False), ("preview", False)):
        svc.job, svc.proc, svc._job_is_practice = job, _FakeRemote(), practice
        res = svc.console.estop()
        assert res["robot"] == "idle" and res["stopped"] == [] and svc.proc.sent == ""
    # stopping a read-only monitor stream must NOT record a critical 10-min safety lockout
    svc.job, svc.proc, svc._job_is_practice = "monitor", None, False
    res = svc.console.estop()
    assert res["stopped"] == ["monitor"] and res["robot"] == "read_only" and res["ok"]
    assert not svc.console.events.counts(time.time() - 600)["critical"]


def check_docs_index_and_traversal():
    idx = {d["name"]: d for d in ops.docs_index()}
    assert "ui_guide" in idx and idx["ui_guide"]["title"].startswith("UI Guide")
    # Internal engineering docs are filtered out of the operator Help Drawer list
    for internal in ("agent_reference", "prd", "cross_compatibility", "service_api"):
        assert internal not in idx
    assert ops.doc_text("ui_guide")["markdown"].startswith("# ")
    assert ops.doc_text("../AGENTS")["_code"] == 400
    assert ops.doc_text("nope_nope")["_code"] == 404


def check_versions_report_policies():
    v = ops.versions()
    names = [p["name"] for p in v["policies"]]
    assert "r1_level0_upperbody" in names
    p0 = next(p for p in v["policies"] if p["name"] == "r1_level0_upperbody")
    assert len(p0["policy_sha256"]) == 64 and p0["num_actions"] == 7


# --------------------------------------------------------------------------------------- HTTP
def check_console_http_routes(svc):
    srv = S.ThreadingHTTPServer(("127.0.0.1", 0), S.make_handler(svc))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"

    def get(path):
        return json.load(urllib.request.urlopen(base + path, timeout=30))

    def post(path, body):
        req = urllib.request.Request(base + path, data=json.dumps(body).encode(), method="POST")
        try:
            return json.load(urllib.request.urlopen(req, timeout=30))
        except urllib.error.HTTPError as e:
            return dict(json.load(e), _http=e.code)

    try:
        h = get("/health")
        assert {r["section"] for r in h["rows"]} >= {"Services", "Data", "Robot", "Jobs"}
        assert get("/limits")["values"]["amplitude_cap_deg"] == 30.0
        assert post("/limits", {"values": {"amplitude_cap_deg": 10}})["tightened"] == ["amplitude_cap_deg"]
        refused = post("/preview", {"behaviour": "neck_turn", "amplitude": 20})
        assert refused["_http"] == 400 and "session cap" in refused["error"]
        assert get("/status")["console"]["limits"]["amplitude_cap_deg"] == 10
        assert post("/estop", {})["ok"]
        assert get("/events")["events"][0]["kind"] == "estop"  # nothing ran on the robot: logged as a note
        assert not get("/events?level=critical")["events"]
        assert get("/preflight")["complete"] is False and all(i["kind"] == "auto" for i in get("/preflight")["items"])
        assert post("/preflight", {"item": "on_stand", "checked": True})["_http"] == 400  # no manual items any more
        assert "policies" in [i["id"] for i in get("/preflight")["items"]]
        assert "policies" not in [i["id"] for i in get("/preflight?scope=bench")["items"]]
        assert len(get("/preflight?scope=bench")["items"]) == len(get("/preflight")["items"]) - 1
        assert get("/docs")["docs"] and get("/docs/ui_guide")["ok"]
        assert get("/imu?source=practice")["ok"]
        with pytest.raises(urllib.error.HTTPError) as e:
            urllib.request.urlopen(base + "/camera.png?source=real", timeout=5)
        assert e.value.code == 503
        assert get("/versions")["policies"]
    finally:
        srv.shutdown()


def check_virtual_sim_safety_trip_does_not_block_real_preflight(svc):
    svc.console.on_job_done("stage_sim", False, "SAFETY TRIP: tilt=30.0 deg > 25.0 deg", False)
    svc.console.on_job_done("supine_sim", False, "SAFETY TRIP: tilt=45.0 deg > 25.0 deg", False)
    ev = svc.console.events.list(level="critical")
    assert len(ev) == 2
    assert all(e["kind"] == "trip" and e.get("source") == "virtual" for e in ev)
    assert svc.console.events.counts(0.0)["critical"] == 2
    assert svc.console.events.counts(0.0, source="virtual")["critical"] == 2
    assert svc.console.events.counts(0.0, source="real")["critical"] == 0
    # Real safety trip DOES count for source="real"
    svc.console.on_job_done("stage_real", False, "SAFETY TRIP: tilt=28.0 deg > 25.0 deg", False)
    assert svc.console.events.counts(0.0, source="real")["critical"] == 1


def check_preflight_brief_in_status_is_cheap(svc):
    svc.console._auto_cache = (time.time(), [])
    assert svc.status()["console"]["preflight"]["reason"] == "checking the automatic items…"
    svc.console._auto_cache = (time.time(), [{"id": "x", "label": "robot", "ok": True, "detail": ""}])
    assert svc.status()["console"]["preflight"]["complete"] is True
    svc.console._auto_cache = (time.time(), [{"id": "x", "label": "Robot reachable", "ok": False, "detail": ""}])
    assert svc.status()["console"]["preflight"] == {"complete": False, "open": 1, "reason": "Robot reachable"}


def check_service_server_accepts_bursts_of_connections():
    """Review 2026-11-30: the stdlib default backlog of 5 refused /diag's parallel probes on Windows."""
    assert S.ServiceHTTPServer.request_queue_size >= 64


# ------------------------------------------------------------ collected tests: one per behaviour; each check gets fresh fixtures


def test_console_telemetry_and_limits(checks):
    """Event log, telemetry alarms, temperature/power/IMU history, and session limits."""
    checks(
        check_event_log_dedup_filter_and_file,
        check_telemetry_alarms_from_packets,
        check_temperature_history_and_power_estimate,
        check_soc_curve_and_gravity,
        check_imu_check_drift_and_no_data,
        check_limits_only_tighten,
    )


def test_console_preflight_and_stop(checks):
    """Pre-flight gating and real-robot E-stop."""
    checks(
        check_run_needs_preflight,
        check_preflight_auto_check_failure_blocks,
        check_virtual_sim_safety_trip_does_not_block_real_preflight,
        check_estop_stops_a_real_run_and_reports_delivery,
        check_estop_ignores_practice_and_training,
        check_preflight_brief_in_status_is_cheap,
    )


def test_console_routes_and_docs(checks):
    """Docs index, versions, HTTP routes and connection bursts."""
    checks(
        check_docs_index_and_traversal,
        check_versions_report_policies,
        check_console_http_routes,
        check_service_server_accepts_bursts_of_connections,
    )
