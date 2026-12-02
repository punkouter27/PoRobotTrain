"""Three-gate promotion (docs/prd.md E2, rule 3): virtual pass -> physical pass on the stand -> owner verification."""

import pytest

from robotcontrol.behaviours import promotion as P
from robotcontrol.behaviours import service as S

SHA = "a" * 64
GOOD = [(10.0, 9.0)] * P.PHYSICAL_MIN_SAMPLES  # 1 deg mean error
BAD = [(10.0, 0.0)] * P.PHYSICAL_MIN_SAMPLES  # 10 deg mean error


def store(tmp_path):
    return tmp_path / "promotion.json"


def check_physical_result_rules():
    assert P.physical_result(GOOD, True)["passed"]
    assert P.physical_result(GOOD, True)["mean_err_deg"] == 1.0
    assert "over" in P.physical_result(BAD, True)["reason"]
    assert "did not finish" in P.physical_result(GOOD, False, "ABORT tracking")["reason"]
    assert "too little telemetry" in P.physical_result(GOOD[:3], True)["reason"]
    # samples without a target (NaN joints, pitch-only readouts) are ignored, not counted as error
    assert P.physical_result(GOOD + [(None, 5.0), (float("nan"), 1.0)], True)["samples"] == len(GOOD)


def check_gates_pass_only_in_order(store):
    rec = P.record_of("hold_centre", SHA, store)
    assert P.stage(False, rec) == "trained" and P.stage(True, rec) == "virtual_passed"
    with pytest.raises(ValueError, match="real robot"):
        P.verify("hold_centre", SHA, True, path=store)  # gate 2 missing
    P.record_physical("hold_centre", 5, SHA, P.physical_result(GOOD, True), store)
    with pytest.raises(ValueError, match="virtual"):
        P.verify("hold_centre", SHA, False, path=store)  # gate 1 missing
    assert P.stage(True, P.record_of("hold_centre", SHA, store)) == "physical_passed"
    P.verify("hold_centre", SHA, True, "watched it hold for 20 s", store)
    rec = P.record_of("hold_centre", SHA, store)
    assert P.stage(True, rec) == "stand_proven" and rec["verified"]["note"] == "watched it hold for 20 s"
    with pytest.raises(ValueError, match="already"):
        P.verify("hold_centre", SHA, True, path=store)


def check_a_new_brain_starts_from_gate_one(store):
    P.record_physical("hold_centre", 5, SHA, P.physical_result(GOOD, True), store)
    P.verify("hold_centre", SHA, True, path=store)
    assert P.record_of("hold_centre", "b" * 64, store) == {}  # retrained file: no inherited gates


def check_failing_run_clears_verification(store):
    P.record_physical("hold_centre", 5, SHA, P.physical_result(GOOD, True), store)
    P.verify("hold_centre", SHA, True, path=store)
    P.record_physical("hold_centre", 5, SHA, P.physical_result(BAD, True), store)
    assert P.stage(True, P.record_of("hold_centre", SHA, store)) == "virtual_passed"


def check_reject_needs_a_reason_and_sends_back(store):
    with pytest.raises(ValueError, match="only a brain"):
        P.reject("hold_centre", SHA, True, "jittery", store)
    P.record_physical("hold_centre", 5, SHA, P.physical_result(GOOD, True), store)
    with pytest.raises(ValueError, match="say why"):
        P.reject("hold_centre", SHA, True, " ", store)
    with pytest.raises(ValueError, match="at most"):
        P.reject("hold_centre", SHA, True, "x" * (P.NOTE_MAX + 1), store)
    P.reject("hold_centre", SHA, True, "head jitters at the end", store)
    rec = P.record_of("hold_centre", SHA, store)
    assert P.stage(True, rec) == "virtual_passed" and rec["rejected"]["note"] == "head jitters at the end"
    summary = P.summary(True, rec)
    assert summary["stage"] == "virtual_passed" and summary["physical"] is None


def svc(tmp_path, monkeypatch):
    monkeypatch.setattr(P, "PROMOTION_FILE", tmp_path / "promotion.json")
    for fn in ("record_of", "record_physical", "verify", "reject"):  # default path was bound at import
        real = getattr(P, fn)
        monkeypatch.setattr(P, fn, lambda *a, _f=real, **k: _f(*a, **{**k, "path": tmp_path / "promotion.json"}))
    monkeypatch.setattr(S, "robot_copies", lambda: {"hold_centre": {"version": 5, "sha256": SHA}})
    return S.Service()


def check_a_stand_run_records_the_physical_gate_for_the_copy_the_robot_ran(svc):
    svc._record_stand_run("hold_centre", GOOD, True, "")
    assert P.record_of("hold_centre", SHA)["physical"]["passed"]
    svc._record_stand_run("look_at", GOOD, True, "")  # no copy record for it: nothing stored, nothing raised
    assert P.record_of("look_at", SHA) == {}


def check_verify_and_reject_endpoints_refuse_bad_input(svc, monkeypatch):
    # a stored session (the checked-in hold_centre brains were UNITE v2 and were removed with the v3 move)
    session = {"version": 5, "active": True, "passed": True, "sha256": SHA}
    monkeypatch.setattr(S.skill_versions, "list_versions", lambda sid: [session] if sid == "hold_centre" else [])
    assert svc.verify_skill({"behaviour": "nope", "version": 1})["_code"] == 400
    assert svc.verify_skill({"behaviour": "hold_centre", "version": "x"})["_code"] == 400
    assert svc.verify_skill({"behaviour": "hold_centre", "version": 999})["_code"] == 400
    # a stored session with no stand run yet: gate 2 is missing
    res = svc.verify_skill({"behaviour": "hold_centre", "version": 5})
    assert res["ok"] is False and "real robot" in res["error"]


def check_skills_report_shows_a_stage_for_every_session():
    for row in S.skills_report():
        for v in row["versions"]:
            assert v["stage"] in P.STAGES
            assert v["stage"] != "trained" or not v["passed"]


def check_replacing_a_stand_proven_active_version_needs_a_confirm(monkeypatch):
    versions = [
        {"version": 6, "active": False, "passed": True, "sha256": "b" * 64},
        {"version": 5, "active": True, "passed": True, "sha256": SHA},
    ]
    monkeypatch.setattr(S.skill_versions, "list_versions", lambda sid: versions)
    proven = {SHA}
    monkeypatch.setattr(
        P,
        "record_of",
        lambda sid, sha, *a, **k: {"physical": {"passed": True}, "verified": {"at": "x"}} if sha in proven else {},
    )
    why = S.Service._replaces_proven
    assert "v5 is stand-proven and v6 is not" in why("hold_centre", {"version": 6})
    assert why("hold_centre", {"version": 6, "replace_proven": True}) == ""  # the owner confirmed
    assert why("hold_centre", {"version": 5}) == ""  # re-activating the active one
    proven.add("b" * 64)
    assert why("hold_centre", {"version": 6}) == ""  # proven -> proven needs no confirm
    proven.clear()
    assert why("hold_centre", {"version": 6}) == ""  # nothing proven to protect


# ------------------------------------------------------------ collected tests: one per behaviour; each check gets fresh fixtures


def test_promotion_gate_rules(checks):
    """Physical-result rules and the gate order for a brain."""
    checks(
        check_physical_result_rules,
        check_gates_pass_only_in_order,
        check_a_new_brain_starts_from_gate_one,
        check_failing_run_clears_verification,
        check_reject_needs_a_reason_and_sends_back,
    )


def test_promotion_in_the_service(checks):
    """Stand runs record gate 3; endpoints refuse bad input; stages; replacement confirm."""
    checks(
        check_a_stand_run_records_the_physical_gate_for_the_copy_the_robot_ran,
        check_verify_and_reject_endpoints_refuse_bad_input,
        check_skills_report_shows_a_stage_for_every_session,
        check_replacing_a_stand_proven_active_version_needs_a_confirm,
    )
