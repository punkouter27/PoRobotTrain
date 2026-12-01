"""Saved real-robot diagnostics (docs/prd.md C1, C2; docs/plan.md slice 4).

A diagnostics run is read-only: it judges the latest real-robot readings the service already holds (from Read pose /
Live view), so nothing moves. Every check is pass / warn / fail with a plain reason; the run fails if any check fails.
Each run is saved as ``<data>/diagnostics/<yyyymmdd_hhmmss>.json`` in the git-ignored operator data, so sessions can
be compared. The pre-flight checklist adds "Diagnostics passed today", which keeps every powered run locked until a
run on the same local day passed.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Callable, List, Optional, Tuple

FRESH_S = 60.0  # the readings must be at most this old (take Read pose right before)
LIMIT_MARGIN_DEG = 3.0  # within this of a joint limit: warn
TEMP_FAIL_C = 55  # same line as the pre-flight temperature check (telemetry_log.TEMP_WARN_C)
MAX_RUNS = 50
STATUSES = ("pass", "warn", "fail")


def _row(rid: str, label: str, status: str, detail: str) -> dict:
    return {"id": rid, "label": label, "status": status, "detail": detail}


def evaluate(
    real: dict,
    joint_names: List[str],
    limits_deg: List[Tuple[float, float]],
    reachable: Tuple[bool, str],
    power: dict,
    imu: dict,
    critical_events: int,
    now: Optional[float] = None,
) -> dict:
    """One diagnostics report from the latest real telemetry (no I/O; the console gathers the inputs)."""
    now = time.time() if now is None else now
    rows = []
    ok, detail = reachable
    rows.append(_row("connection", "Robot reachable", "pass" if ok else "fail", detail or ("reachable" if ok else "")))

    age = now - real["at"] if real.get("at") else None
    fresh = age is not None and age <= FRESH_S
    rows.append(_row("fresh", "Fresh joint readings", "pass" if fresh else "fail",
                     f"read {age:.0f} s ago" if age is not None else "no readings yet: press Read pose"))  # fmt: skip

    mt = real.get("max_temp_c") if fresh else None
    if mt is None:
        rows.append(_row("temps", "Motor temperatures", "fail", "no temperature reading"))
    else:
        hot = real.get("hot_joint") or "?"
        rows.append(_row("temps", "Motor temperatures", "pass" if mt < TEMP_FAIL_C else "fail",
                         f"hottest {mt} C ({hot}); limit {TEMP_FAIL_C} C"))  # fmt: skip

    if not power.get("available"):
        rows.append(_row("battery", "Battery", "warn", "no bus voltage reading yet"))
    else:
        soc = power.get("soc_pct")
        text = f"{power.get('latest_v')} V" + (f", about {soc:.0f} %" if isinstance(soc, (int, float)) else "")
        rows.append(_row("battery", "Battery", "fail" if power.get("low") else "pass", text))

    q = real.get("q_deg") if fresh else None
    if not isinstance(q, list) or len(q) != len(joint_names):
        rows.append(_row("joints", "Joints inside their ranges", "fail", "no joint reading"))
    else:
        out, missing, near = [], [], []
        for name, v, (lo, hi) in zip(joint_names, q, limits_deg):
            short = name.replace("_joint", "")
            if v is None or not math.isfinite(v):
                missing.append(short)
            elif v < lo or v > hi:
                out.append(f"{short} {v:+.1f} deg (range {lo:+.0f} to {hi:+.0f})")
            elif v - lo < LIMIT_MARGIN_DEG or hi - v < LIMIT_MARGIN_DEG:
                near.append(f"{short} {v:+.1f} deg")
        if out or missing:
            parts = (["outside its range: " + ", ".join(out)] if out else []) + (
                ["no reading for: " + ", ".join(missing)] if missing else []
            )
            rows.append(_row("joints", "Joints inside their ranges", "fail", "; ".join(parts)))
        elif near:
            rows.append(_row("joints", "Joints inside their ranges", "warn",
                             f"within {LIMIT_MARGIN_DEG:.0f} deg of a limit: " + ", ".join(near)))  # fmt: skip
        else:
            rows.append(_row("joints", "Joints inside their ranges", "pass", f"all {len(q)} joints"))

    verdict = imu.get("verdict")
    notes = "; ".join(imu.get("notes") or []) or ("level and still" if verdict == "pass" else "")
    rows.append(_row("imu", "IMU (body tilt and drift)", "pass" if verdict == "pass" else
                     "fail" if verdict == "fail" else "warn", notes or "no IMU reading"))  # fmt: skip

    rows.append(_row("events", "No critical events (10 min)", "pass" if critical_events == 0 else "fail",
                     f"{critical_events} critical"))  # fmt: skip

    worst = (
        "fail"
        if any(r["status"] == "fail" for r in rows)
        else "warn"
        if any(r["status"] == "warn" for r in rows)
        else "pass"
    )
    return {
        "at": now,
        "local_date": time.strftime("%Y-%m-%d", time.localtime(now)),
        "stamp": time.strftime("%Y%m%d_%H%M%S", time.localtime(now)),
        "overall": worst,
        "passed": worst != "fail",
        "rows": rows,
    }


def save(report: dict, folder: Path) -> Path:
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"{report['stamp']}.json"
    path.write_text(json.dumps(report, indent=1), encoding="utf-8")
    return path


def history(folder: Path, limit: int = MAX_RUNS) -> List[dict]:
    """Saved runs, newest first."""
    out = []
    if folder.is_dir():
        for p in sorted(folder.glob("*.json"), reverse=True)[: max(0, limit)]:
            try:
                out.append(json.loads(p.read_text(encoding="utf-8")))
            except (OSError, ValueError):
                continue
    return out


def passed_today(folder: Path, today: Optional[Callable[[], str]] = None) -> Optional[dict]:
    """Today's newest run (local date) if it passed, else None. The newest run decides, so a failing re-check later in
    the day locks powered runs again even after an earlier pass."""
    date = (today or (lambda: time.strftime("%Y-%m-%d")))()
    for rep in history(folder, MAX_RUNS):
        if rep.get("local_date") == date:
            return rep if rep.get("passed") else None
    return None
