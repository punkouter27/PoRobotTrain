"""Three-gate promotion of a trained behaviour (docs/prd.md E2, rule 3; docs/plan.md slice 3).

A brain becomes **stand-proven** only through three gates, in this order:

1. ``virtual``  - its validation passed on the virtual robot for this exact ONNX file (deploy.yaml, skill_versions);
2. ``physical`` - a powered run of this exact file on the real R1 on its stand finished without a safety abort, and the
                  primary joint followed its target within PHYSICAL_MEAN_TOL_DEG on average;
3. ``verified`` - the owner watched it and marked it stand-proven (with an optional note).

Gates are keyed by the brain's sha256, so retraining (a new file) starts from gate 1 again and an old record can
never vouch for a new brain. A failed physical run clears the physical and verified gates (latest evidence wins).
Rejecting at verification clears gate 2 too: the brain goes back to "virtual passed" and needs a fresh stand run.
The virtual gate itself is a property of the file and cannot be revoked here.

Records live in the git-ignored ``logs/head_skills/promotion.json`` next to ``robot_copies.json``. Nothing here moves
a motor; the service feeds :func:`record_physical` from the telemetry of a run it already started.
"""

from __future__ import annotations

import json
import math
import time
from pathlib import Path
from typing import Iterable, Optional, Tuple

from .. import PROJECT_ROOT

PROMOTION_FILE = PROJECT_ROOT / "logs/head_skills/promotion.json"
PHYSICAL_MEAN_TOL_DEG = 3.0  # mean |target - measured| of the primary joint over the stand run
PHYSICAL_MIN_SAMPLES = 10  # 5 Hz telemetry: at least 2 s of the run must have been seen
NOTE_MAX = 300
STAGES = ("trained", "virtual_passed", "physical_passed", "stand_proven")


def _now() -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S")


def _load(path: Path) -> dict:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def _save(data: dict, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, indent=1), encoding="utf-8")


def record_of(skill_id: str, sha256: Optional[str], path: Path = PROMOTION_FILE) -> dict:
    """The stored gate record of one exact brain ({} when it has none)."""
    if not sha256:
        return {}
    return dict(((_load(path).get(skill_id) or {}).get(sha256)) or {})


def stage(virtual_passed: bool, rec: dict) -> str:
    """Where a brain stands: trained -> virtual_passed -> physical_passed -> stand_proven (strictly in order)."""
    if not virtual_passed:
        return "trained"
    if not (rec.get("physical") or {}).get("passed"):
        return "virtual_passed"
    return "stand_proven" if rec.get("verified") else "physical_passed"


def summary(virtual_passed: bool, rec: dict) -> dict:
    """The fields the Library shows for one session."""
    return {
        "stage": stage(virtual_passed, rec),
        "physical": rec.get("physical"),
        "verified": rec.get("verified"),
        "rejected": rec.get("rejected"),
    }


def physical_result(samples: Iterable[Tuple[float, float]], run_ok: bool, reason: str = "") -> dict:
    """Judge a stand run from (target_deg, measured_deg) samples of the primary joint."""
    errs = [abs(t - a) for t, a in samples if t is not None and a is not None and math.isfinite(t - a)]
    mean = sum(errs) / len(errs) if errs else None
    out = {
        "at": _now(),
        "samples": len(errs),
        "mean_err_deg": None if mean is None else round(mean, 2),
        "max_err_deg": round(max(errs), 2) if errs else None,
        "tol_deg": PHYSICAL_MEAN_TOL_DEG,
    }
    if not run_ok:
        why = "the run did not finish" + (f": {reason}" if reason else "")
    elif len(errs) < PHYSICAL_MIN_SAMPLES:
        why = f"too little telemetry ({len(errs)} samples, need {PHYSICAL_MIN_SAMPLES})"
    elif mean > PHYSICAL_MEAN_TOL_DEG:
        why = f"mean tracking error {mean:.1f} deg is over {PHYSICAL_MEAN_TOL_DEG:.1f} deg"
    else:
        why = ""
    return dict(out, passed=not why, reason=why)


def record_physical(skill_id: str, version: Optional[int], sha256: str, result: dict,
                    path: Path = PROMOTION_FILE) -> dict:  # fmt: skip
    """Store the latest stand run of this exact brain. A failing run clears verification (latest evidence wins)."""
    data = _load(path)
    rec = dict((data.setdefault(skill_id, {})).get(sha256) or {})
    rec.update(version=version, physical=result)
    if not result.get("passed"):
        rec.pop("verified", None)
    data[skill_id][sha256] = rec
    _save(data, path)
    return rec


def _clean_note(note) -> str:
    note = str(note or "").strip()
    if len(note) > NOTE_MAX:
        raise ValueError(f"the note must be at most {NOTE_MAX} characters")
    return note


def verify(skill_id: str, sha256: str, virtual_passed: bool, note: str = "", path: Path = PROMOTION_FILE) -> dict:
    """Gate 3: the owner marks a brain stand-proven. Refused unless gates 1 and 2 passed for this exact file."""
    note = _clean_note(note)
    data = _load(path)
    rec = dict((data.get(skill_id) or {}).get(sha256) or {})
    st = stage(virtual_passed, rec)
    if st == "stand_proven":
        raise ValueError("it is already stand-proven")
    if st != "physical_passed":
        raise ValueError(
            "pass the virtual check first"
            if st == "trained"
            else "it needs a passing run on the real robot on its stand first"
        )
    rec["verified"] = {"at": _now(), "note": note}
    rec.pop("rejected", None)
    data.setdefault(skill_id, {})[sha256] = rec
    _save(data, path)
    return rec


def reject(skill_id: str, sha256: str, virtual_passed: bool, note: str, path: Path = PROMOTION_FILE) -> dict:
    """The owner rejects at verification: back to "virtual passed", with the reason kept. A note is required."""
    note = _clean_note(note)
    if len(note) < 3:
        raise ValueError("say why (at least 3 characters), so the next session knows what to fix")
    data = _load(path)
    rec = dict((data.get(skill_id) or {}).get(sha256) or {})
    if stage(virtual_passed, rec) not in ("physical_passed", "stand_proven"):
        raise ValueError("only a brain that passed its real-robot run can be rejected")
    rec.pop("physical", None)
    rec.pop("verified", None)
    rec["rejected"] = {"at": _now(), "note": note}
    data.setdefault(skill_id, {})[sha256] = rec
    _save(data, path)
    return rec
