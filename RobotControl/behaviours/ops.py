"""Operator console: health checks, versions, pre-flight checks, session limits, and the docs index.
Contract: docs/service_api.md.

Nothing here commands a motor. The pre-flight checks and session limits only ADD restrictions to the
existing robot gates.
"""

from __future__ import annotations

import math
import platform
import re
import socket
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from importlib import metadata
from pathlib import Path
from typing import Callable, Optional

from .. import LOGS_DIR, MODELS_DIR, PROJECT_ROOT
from ..configs.joint_map import JointMap, joint_map_matches
from ..utils import load_yaml, sha256_file

DOCS_DIR = PROJECT_ROOT / "docs"
DOC_NAME_RE = re.compile(r"^[a-z0-9_]{1,60}$")
PREFLIGHT_VALID_S = 1800.0
SERVICE_VERSION = "2026.11.21"
SOFT_RANGE = 0.9


def soft_range_deg(jm: JointMap, joint: str, frac: float = SOFT_RANGE) -> tuple[float, float]:
    i = jm.index_of(joint)
    lo, hi = math.degrees(float(jm.limits_lo[i])), math.degrees(float(jm.limits_hi[i]))
    mid, half = (lo + hi) / 2.0, (hi - lo) / 2.0 * frac
    return mid - half, mid + half


def tcp_probe(host: str, port: int, timeout: float = 0.5) -> tuple[bool, float, str]:
    t0 = time.perf_counter()
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True, (time.perf_counter() - t0) * 1000.0, f"{host}:{port} accepted"
    except OSError as e:
        return False, (time.perf_counter() - t0) * 1000.0, f"{host}:{port} {type(e).__name__}"


_DEFAULT_L0_REPORT = LOGS_DIR / "level0_validation" / "report.md"
_l0_onnx_cache: Optional[tuple[tuple[str, str], tuple[bool, str]]] = None


def level0_validation_passed(report: Path = _DEFAULT_L0_REPORT) -> tuple[bool, str]:
    global _l0_onnx_cache
    try:
        text = report.read_text(encoding="utf-8")
    except OSError:
        if report != _DEFAULT_L0_REPORT:
            return False, "no validation report (legacy policy: validated when it was trained)"
        model_dir = MODELS_DIR / "r1_level0_upperbody"
        onnx, dep = model_dir / "policy.onnx", model_dir / "deploy.yaml"
        if not onnx.is_file() or not dep.is_file():
            return False, "no validation report (legacy policy: validated when it was trained)"
        key = (sha256_file(onnx, cache=True), sha256_file(dep, cache=True))
        if _l0_onnx_cache is None or _l0_onnx_cache[0] != key:
            from ..tools import onnx_validate

            errors, _ = onnx_validate.validate(onnx, dep)
            res = (
                (True, "onnx + deploy.yaml validated against joint map")
                if not errors
                else (False, "; ".join(errors[:2]))
            )
            _l0_onnx_cache = (key, res)
        return _l0_onnx_cache[1]
    return ("ALL CHECKS PASSED" in text), ("report says ALL CHECKS PASSED" if "ALL CHECKS PASSED" in text
                                            else "report does not say ALL CHECKS PASSED")  # fmt: skip


# ------------------------------------------------------------------------------------------------ versions (#6)
def policy_versions(models_dir: Path = MODELS_DIR, joint_map_path: Optional[Path] = None) -> list[dict]:
    jm_path = joint_map_path or (PROJECT_ROOT / "RobotControl/configs/r1_joint_map.yaml")
    jm_ok = jm_path.is_file()
    out = []
    for d in sorted(p for p in models_dir.iterdir() if p.is_dir()) if models_dir.is_dir() else []:
        onnx, dep = d / "policy.onnx", d / "deploy.yaml"
        if not onnx.is_file():
            continue
        y = load_yaml(dep, default={})
        meta = y.get("metadata") or {}
        val = y.get("validation") or {}
        actual = sha256_file(onnx, cache=True)
        expected = val.get("policy_sha256")
        if expected:
            gate = "validated" if expected == actual else "MISMATCH: policy.onnx changed after validation"
        elif d.name == "r1_level0_upperbody":
            ok, why = level0_validation_passed()
            gate = "validated (Level 0 gate report)" if ok else f"not validated: {why}"
        else:
            gate = "no validation hash in deploy.yaml"
        trained_map = meta.get("joint_map_sha256")
        out.append(
            {
                "name": d.name,
                "policy_sha256": actual,
                "expected_sha256": expected,
                "gate": gate,
                "ok": gate.startswith("validated"),
                "trained_at": meta.get("trained_at"),
                "num_obs": y.get("num_obs"),
                "num_actions": y.get("num_actions"),
                "joint_map_sha256": trained_map,
                "joint_map_matches": None if not trained_map or not jm_ok else joint_map_matches(trained_map, jm_path),
            }
        )  # fmt: skip
    return out


def _pkg_version(name: str) -> str:
    try:
        return metadata.version(name)
    except metadata.PackageNotFoundError:
        return "not installed"


_GIT: dict = {}


def repo_version() -> dict:
    if _GIT.get("at", 0) > time.time() - 30:
        return _GIT["v"]
    v = {"commit": None, "dirty_files": None}
    try:
        v["commit"] = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=PROJECT_ROOT, capture_output=True,
                                     text=True, timeout=3).stdout.strip() or None  # fmt: skip
        st = subprocess.run(["git", "status", "--porcelain"], cwd=PROJECT_ROOT, capture_output=True, text=True,
                            timeout=5).stdout  # fmt: skip
        v["dirty_files"] = len([ln for ln in st.splitlines() if ln.strip()])
    except (OSError, subprocess.SubprocessError):
        pass
    _GIT.update(at=time.time(), v=v)
    return v


def versions(robot_info: Optional[dict] = None) -> dict:
    pols = policy_versions()
    return {
        "service": SERVICE_VERSION,
        "repo": repo_version(),
        "python": platform.python_version(),
        "packages": {n: _pkg_version(n) for n in ("mujoco", "onnxruntime", "numpy", "unitree_sdk2py")},
        "robot": robot_info
        or {"firmware": None, "note": "the low-level state stream does not report firmware; read it on the robot"},
        "policies": pols,
        "warnings": [f"{p['name']}: {p['gate']}" for p in pols if not p["ok"]]
        + [f"{p['name']}: trained on a different joint map" for p in pols if p["joint_map_matches"] is False],
    }


# ------------------------------------------------------------------------------------------------ session limits (#10)
LIMIT_SPECS = {
    # key: (hard maximum = default, minimum, unit, label)
    "amplitude_cap_deg": (30.0, 1.0, "deg", "Behaviour sweep size cap"),
    "freq_cap_hz": (0.5, 0.05, "Hz", "Behaviour frequency cap"),
    "joint_range_frac": (0.9, 0.2, "x range", "Joint slider / motion range (fraction of the joint range)"),
    "motion_speed_scale": (1.0, 0.1, "x", "Motion playback speed scale"),
}


class SessionLimits:
    """Caps for this service session. They can only tighten the built-in limits, never loosen them."""

    def __init__(self):
        self.values = {k: spec[0] for k, spec in LIMIT_SPECS.items()}
        self.changed_at: Optional[float] = None

    def set(self, updates: dict) -> dict:
        new = dict(self.values)
        for k, v in updates.items():
            if k not in LIMIT_SPECS:
                raise ValueError(f"unknown limit {k!r}")
            hi, lo, unit, _ = LIMIT_SPECS[k]
            v = float(v)
            if not (math.isfinite(v) and lo <= v <= hi):
                raise ValueError(f"{k} must be in [{lo:g}, {hi:g}] {unit} (limits can only tighten the defaults)")
            new[k] = v
        self.values, self.changed_at = new, time.time()
        return self.describe()

    def reset(self) -> dict:
        self.values = {k: spec[0] for k, spec in LIMIT_SPECS.items()}
        self.changed_at = time.time()
        return self.describe()

    def describe(self) -> dict:
        return {
            "ok": True,
            "values": dict(self.values),
            "specs": {k: {"max": s[0], "min": s[1], "unit": s[2], "label": s[3]} for k, s in LIMIT_SPECS.items()},
            "tightened": [k for k, v in self.values.items() if v < LIMIT_SPECS[k][0]],
            "changed_at": self.changed_at,
        }

    def check_params(self, p: dict) -> None:
        if p["amplitude"] > self.values["amplitude_cap_deg"] + 1e-9:
            raise ValueError(f"amplitude {p['amplitude']:g} deg is above the session cap "
                             f"{self.values['amplitude_cap_deg']:g} deg (Limits)")  # fmt: skip
        if p["freq"] > self.values["freq_cap_hz"] + 1e-9:
            raise ValueError(
                f"frequency {p['freq']:g} Hz is above the session cap {self.values['freq_cap_hz']:g} Hz (Limits)"
            )

    def clamp_joint(self, jm: JointMap, joint: str, deg: float) -> tuple[float, bool]:
        if joint not in jm.names:
            return deg, False
        lo, hi = soft_range_deg(jm, joint, self.values["joint_range_frac"])
        c = min(hi, max(lo, deg))
        return c, abs(c - deg) > 1e-9


# ------------------------------------------------------------------------------------------------ docs (#19)
INTERNAL_DOCS = frozenset({"agent_reference", "prd", "cross_compatibility", "service_api"})


def docs_index(docs_dir: Path = DOCS_DIR) -> list[dict]:
    out = []
    for p in sorted(docs_dir.glob("*.md")) if docs_dir.is_dir() else []:
        if p.stem in INTERNAL_DOCS or not DOC_NAME_RE.match(p.stem):
            continue
        title = p.stem.replace("_", " ")
        try:
            for line in p.read_text(encoding="utf-8").splitlines():
                if line.startswith("# "):
                    title = line[2:].strip()
                    break
        except OSError:
            continue
        out.append({"name": p.stem, "title": title, "bytes": p.stat().st_size})
    return out


def doc_text(name: str, docs_dir: Path = DOCS_DIR) -> dict:
    if not DOC_NAME_RE.match(name or ""):
        return {"ok": False, "error": "bad document name", "_code": 400}
    p = docs_dir / f"{name}.md"
    if not p.is_file():
        return {"ok": False, "error": f"no document {name!r}", "_code": 404}
    text = p.read_text(encoding="utf-8")
    title = next((ln[2:].strip() for ln in text.splitlines() if ln.startswith("# ")), name)
    return {"ok": True, "name": name, "title": title, "markdown": text}


# ------------------------------------------------------------------------------------------------ health (#1)
def run_probes(probes: list[tuple[str, str, bool, Callable[[], tuple[bool, str]]]]) -> list[dict]:
    """Run (section, name, optional, fn) probes in parallel; each fn returns (ok, detail)."""

    def one(p):
        section, name, optional, fn = p
        t0 = time.perf_counter()
        try:
            ok, detail = fn()
        except Exception as e:  # a probe must never break /health
            ok, detail = False, f"{type(e).__name__}: {e}"[:160]
        return {"section": section, "name": name, "ok": bool(ok), "optional": optional,
                "ms": round((time.perf_counter() - t0) * 1000.0, 1), "detail": detail}  # fmt: skip

    with ThreadPoolExecutor(max_workers=8) as ex:
        return list(ex.map(one, probes))


class Preflight:
    """Pre-flight gate for real-robot runs: the automatic checks (robot reachable, fresh state, temperatures,
    diagnostics today, no critical events, the selected brain validated). Operator ticks are supported but none are
    defined: the owner removed the manual checklist (stand, e-stop tested, area clear, head forward, battery) on
    2026-12-01, so a real run is gated by the automatic checks, the no-power check and the confirmation only."""

    MANUAL: tuple = ()

    def __init__(self, auto_checks: Callable[[], list[dict]]):
        self.auto_checks = auto_checks
        self.ticks: dict = {}
        self._lock = threading.Lock()

    def tick(self, item: str, checked: bool) -> dict:
        if item not in dict(self.MANUAL):
            raise ValueError(f"unknown checklist item {item!r}: the pre-flight gate has no manual items")
        with self._lock:
            if checked:
                self.ticks[item] = time.time()
            else:
                self.ticks.pop(item, None)
        return self.state()

    def reset(self) -> dict:
        with self._lock:
            self.ticks.clear()
        return self.state()

    def state(self, skip: tuple = ()) -> dict:
        """``skip``: ids of automatic checks that do not apply to what is about to run (see Console.BENCH_SKIP)."""
        now = time.time()
        with self._lock:
            ticks = dict(self.ticks)
        items = []
        for k, label in self.MANUAL:
            at = ticks.get(k)
            fresh = at is not None and now - at <= PREFLIGHT_VALID_S
            items.append({"id": k, "label": label, "kind": "manual", "ok": fresh,
                          "detail": (f"ticked {int(now - at)} s ago" if fresh else ("expired: tick again" if at else ""))})  # fmt: skip
        autos = [a for a in self.auto_checks() if a.get("id") not in skip]
        items += [dict(a, kind="auto") for a in autos]
        complete = all(i["ok"] for i in items)
        oldest = min((ticks[k] for k, _ in self.MANUAL if k in ticks), default=None)
        return {
            "ok": True,
            "complete": complete,
            "items": items,
            "valid_for_s": round(PREFLIGHT_VALID_S - (now - oldest), 0) if complete and oldest else None,
            "missing": [i["label"] for i in items if not i["ok"]],
        }

    def why_not(self, skip: tuple = ()) -> Optional[str]:
        st = self.state(skip)
        if st["complete"]:
            return None
        return f"pre-flight checks not passing: {'; '.join(st['missing'][:3])}"
