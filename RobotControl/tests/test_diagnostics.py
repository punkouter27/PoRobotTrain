"""Saved real-robot diagnostics (docs/prd.md C1, C2): pass / warn / fail rules, history, and the pre-flight gate."""

import time

import pytest

from robotcontrol.behaviours import diagnostics as D
from robotcontrol.behaviours import service as S
from robotcontrol.behaviours.console import Console

NAMES = ["head_yaw_joint", "head_pitch_joint"]
LIMITS = [(-60.0, 60.0), (-30.0, 30.0)]
NOW = 1_800_000_000.0
GOOD_POWER = {"available": True, "latest_v": 52.1, "soc_pct": 80.0, "low": False}
GOOD_IMU = {"verdict": "pass", "notes": []}


def real(**kw):
    return {"at": NOW - 5, "q_deg": [0.0, 0.0], "max_temp_c": 40, "hot_joint": "head_yaw", **kw}


def run(r=None, reach=(True, "ok"), power=GOOD_POWER, imu=GOOD_IMU, critical=0):
    return D.evaluate(r if r is not None else real(), NAMES, LIMITS, reach, power, imu, critical, NOW)


def status(rep, rid):
    return next(r["status"] for r in rep["rows"] if r["id"] == rid)


def check_a_healthy_robot_passes():
    rep = run()
    assert rep["overall"] == "pass" and rep["passed"]
    assert {r["status"] for r in rep["rows"]} == {"pass"}


@pytest.mark.parametrize(
    ("kw", "rid", "expect"),
    [
        ({"r": {}}, "fresh", "fail"),  # never read
        ({"r": real(at=NOW - 600)}, "fresh", "fail"),  # stale reading
        ({"reach": (False, "timed out")}, "connection", "fail"),
        ({"r": real(max_temp_c=60)}, "temps", "fail"),
        ({"power": {"available": False}}, "battery", "warn"),
        ({"power": dict(GOOD_POWER, low=True)}, "battery", "fail"),
        ({"r": real(q_deg=[70.0, 0.0])}, "joints", "fail"),
        ({"r": real(q_deg=[58.5, 0.0])}, "joints", "warn"),
        ({"r": real(q_deg=[0.0])}, "joints", "fail"),  # wrong length
        ({"imu": {"verdict": "warn", "notes": ["robot moved"]}}, "imu", "warn"),
        ({"imu": {"verdict": "no_data"}}, "imu", "warn"),
        ({"critical": 2}, "events", "fail"),
    ],
)
def check_each_check(kw, rid, expect):
    rep = run(**kw)
    assert status(rep, rid) == expect
    assert rep["passed"] is (rep["overall"] != "fail")


def check_a_warning_still_passes():
    rep = run(power={"available": False})
    assert rep["overall"] == "warn" and rep["passed"]


def check_history_and_today(tmp_path):
    today = time.strftime("%Y-%m-%d", time.localtime(NOW))
    assert D.passed_today(tmp_path, lambda: today) is None
    D.save(run(), tmp_path)
    assert D.passed_today(tmp_path, lambda: today)["passed"]
    later = D.evaluate(real(at=NOW + 55), NAMES, LIMITS, (True, ""), GOOD_POWER, GOOD_IMU, 3, NOW + 60)
    D.save(later, tmp_path)  # a failing re-check later the same day locks again
    assert D.passed_today(tmp_path, lambda: today) is None
    assert [r["stamp"] for r in D.history(tmp_path)] == [later["stamp"], run()["stamp"]]
    assert D.passed_today(tmp_path, lambda: "1999-01-01") is None  # another day


def check_console_runs_saves_and_gates_preflight(tmp_path):
    svc = S.Service()
    c = Console(svc, data_dir=tmp_path)
    rep = c.run_diagnostics()  # no robot readings in a test: fails, saved, nothing moves
    assert rep["ok"] and rep["passed"] is False and status(rep, "fresh") == "fail"
    assert len(D.history(c.diag_dir)) == 1
    row = next(r for r in c._preflight_auto() if r["id"] == "diagnostics")
    assert row["ok"] is False and "Run diagnostics" in row["detail"]
    code, body = c.handle_get("/diagnostics")
    assert code == 200 and body["today"] is None and len(body["runs"]) == 1
    assert any(e["kind"] == "diagnostics" for e in c.events.list())


def check_preflight_checks_the_selected_brain_not_level0(tmp_path, monkeypatch):
    """Owner decision 2026-11-30: the 'policies' pre-flight row judges the behaviour about to run."""
    from robotcontrol.behaviours import head_skills as hs

    svc = S.Service()
    c = Console(svc, data_dir=tmp_path)
    assert c._selected_brain_check() == (False, "play the behaviour on the virtual robot first")
    svc.previewed = {"behaviour": "neck_turn", "amplitude": 10.0}
    assert c._selected_brain_check()[0] is True  # coded move: no brain
    svc.previewed = {"behaviour": "look_at", "amplitude": 10.0}
    ok, detail = c._selected_brain_check()
    assert ok is (hs.skill_status("look_at")["state"] == "ready") and "Look At" in detail
    monkeypatch.setattr(hs, "skill_status", lambda *a, **k: {"state": "failed", "reason": "validation failed: x"})
    assert c._selected_brain_check() == (False, "Look At: validation failed: x")
    # The joint-map hash ignores line endings: CI and the robot check out LF, Windows CRLF (CI failure 2026-12-01).
    from robotcontrol.configs.joint_map import joint_map_digest, joint_map_matches

    lf, crlf = tmp_path / "lf.yaml", tmp_path / "crlf.yaml"
    lf.write_bytes(b"a: 1\nb: 2\n")
    crlf.write_bytes(b"a: 1\r\nb: 2\r\n")
    assert joint_map_digest(lf) == joint_map_digest(crlf)
    assert joint_map_matches(joint_map_digest(crlf, crlf=True), lf) and not joint_map_matches("0123abcd", lf)


def check_joint_messages_name_the_value_and_tell_missing_from_out_of_range():
    out = next(r for r in run(real(q_deg=[70.0, 0.0]))["rows"] if r["id"] == "joints")
    assert "head_yaw +70.0 deg (range -60 to +60)" in out["detail"]
    missing = next(r for r in run(real(q_deg=[None, 0.0]))["rows"] if r["id"] == "joints")
    assert missing["status"] == "fail" and "no reading for: head_yaw" in missing["detail"]


def check_loop_jitter_diagnostics(tmp_path):
    from robotcontrol.behaviours.telemetry_log import MCAP_MAGIC, export_mcap

    good = D.summarize_loop_jitter([10.0, 11.0, 12.0, 13.0, 14.0], budget_ms=20.0)
    rep_ok = D.evaluate(real(), NAMES, LIMITS, (True, "ok"), GOOD_POWER, GOOD_IMU, 0, NOW, loop_timing=good)
    assert status(rep_ok, "loop_timing") == "pass"

    warn = D.summarize_loop_jitter([10.0, 12.0, 15.0, 18.0, 22.0], budget_ms=20.0)
    rep_warn = D.evaluate(real(), NAMES, LIMITS, (True, "ok"), GOOD_POWER, GOOD_IMU, 0, NOW, loop_timing=warn)
    assert status(rep_warn, "loop_timing") == "warn"

    bad = D.summarize_loop_jitter([12.0, 15.0, 35.0, 42.0], budget_ms=20.0)
    rep_bad = D.evaluate(real(), NAMES, LIMITS, (True, "ok"), GOOD_POWER, GOOD_IMU, 0, NOW, loop_timing=bad)
    assert status(rep_bad, "loop_timing") == "fail" and not rep_bad["passed"]

    mcap_file = export_mcap(tmp_path / "run.mcap", [{"t_s": 0.0, "q": [0.0]}, {"t_s": 0.02, "q": [0.1]}])
    raw = mcap_file.read_bytes()
    assert raw.startswith(MCAP_MAGIC) and raw.endswith(MCAP_MAGIC) and b"/porobottrain/telemetry" in raw


# ------------------------------------------------------------ collected tests: one per behaviour; each check gets fresh fixtures


def test_robot_diagnostics_rules(checks):
    """Each diagnostic check, warnings, loop jitter histograms and the joint messages."""
    checks(
        check_a_healthy_robot_passes,
        check_each_check,
        check_a_warning_still_passes,
        check_joint_messages_name_the_value_and_tell_missing_from_out_of_range,
        check_loop_jitter_diagnostics,
    )


def test_diagnostics_history_and_preflight(checks):
    """Daily history and the pre-flight rows that depend on it."""
    checks(
        check_history_and_today,
        check_console_runs_saves_and_gates_preflight,
        check_preflight_checks_the_selected_brain_not_level0,
    )
