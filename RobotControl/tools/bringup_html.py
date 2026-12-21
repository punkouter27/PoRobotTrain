"""Self-contained offline HTML diagnostic reports and searchable analysis library for R1 bring-up runs.

Generates:
1. Per-run ``<stem>.html`` beside ``logs/bringup/<stem>.json`` with inline SVG charts:
   - 26-joint R1 anatomical health map
   - Top active joints error comparison (on-robot motor RMS, lag-adjusted sim-to-real RMS, raw sim-to-real RMS)
   - Top 6 active joints time-series trajectories (real ``q`` vs ``target_q`` vs virtual ``sim_q`` + guard ticks)
   - Torque, tracking error envelope, and safety-guard timeline + peak torque/velocity breakdown
   - Filterable 26-joint diagnostic table
2. ``logs/bringup/index.html`` — offline searchable/filterable analysis library with historical trends.
"""

from __future__ import annotations

import argparse
import html
import json
from pathlib import Path
from typing import Any, Optional

import numpy as np

from .. import LOGS_DIR

REPORT_DIR = LOGS_DIR / "bringup"

# Anatomical front-view coordinates (viewBox 0 0 320 400) for all 26 Unitree R1 joints.
_ANAT_POS: dict[str, tuple[float, float, str]] = {
    "head_pitch_joint": (160, 38, "Head"),
    "head_yaw_joint": (160, 56, "Head"),
    "waist_yaw_joint": (160, 148, "Waist"),
    "waist_roll_joint": (160, 166, "Waist"),
    # Viewer's right = robot's left side (mirrored front view)
    "left_shoulder_pitch_joint": (214, 96, "L Arm"),
    "left_shoulder_roll_joint": (228, 108, "L Arm"),
    "left_shoulder_yaw_joint": (236, 126, "L Arm"),
    "left_elbow_joint": (244, 158, "L Arm"),
    "left_wrist_roll_joint": (252, 192, "L Arm"),
    # Viewer's left = robot's right side
    "right_shoulder_pitch_joint": (106, 96, "R Arm"),
    "right_shoulder_roll_joint": (92, 108, "R Arm"),
    "right_shoulder_yaw_joint": (84, 126, "R Arm"),
    "right_elbow_joint": (76, 158, "R Arm"),
    "right_wrist_roll_joint": (68, 192, "R Arm"),
    # Legs
    "left_hip_pitch_joint": (188, 198, "L Leg"),
    "left_hip_roll_joint": (200, 214, "L Leg"),
    "left_hip_yaw_joint": (188, 232, "L Leg"),
    "left_knee_joint": (192, 286, "L Leg"),
    "left_ankle_pitch_joint": (192, 344, "L Leg"),
    "left_ankle_roll_joint": (206, 358, "L Leg"),
    "right_hip_pitch_joint": (132, 198, "R Leg"),
    "right_hip_roll_joint": (120, 214, "R Leg"),
    "right_hip_yaw_joint": (132, 232, "R Leg"),
    "right_knee_joint": (128, 286, "R Leg"),
    "right_ankle_pitch_joint": (128, 344, "R Leg"),
    "right_ankle_roll_joint": (114, 358, "R Leg"),
}

_CSS = """
:root {
  --bg: #0b101b; --card: #121a2a; --card2: #0f1624; --border: #24324d;
  --text: #e6edf7; --muted: #93a4c4; --ok: #52d984; --warn: #ffbd42;
  --bad: #ff5c57; --blue: #3dc7f2; --accent: #38bdf8;
}
* { box-sizing: border-box; }
body {
  margin: 0; padding: 20px; background: var(--bg); color: var(--text);
  font: 14px/1.45 "Segoe UI", system-ui, -apple-system, sans-serif;
}
a { color: var(--blue); text-decoration: none; }
a:hover { text-decoration: underline; }
code, pre { font-family: Consolas, "Cascadia Mono", monospace; }
.wrap { max-width: 1380px; margin: 0 auto; display: flex; flex-direction: column; gap: 16px; }
.hdr {
  display: flex; flex-wrap: wrap; justify-content: space-between; align-items: flex-start; gap: 12px;
  padding: 16px 18px; border-radius: 12px; background: var(--card); border: 1px solid var(--border);
}
.hdr--ok { border-color: rgba(82,217,132,.55); }
.hdr--warn { border-color: rgba(255,189,66,.55); }
.hdr--bad { border-color: rgba(255,92,87,.65); }
.hdr h1 { margin: 0 0 4px; font-size: 20px; }
.meta { color: var(--muted); font-size: 12.5px; display: flex; flex-wrap: wrap; gap: 6px 14px; }
.nav-links { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
.btn {
  display: inline-flex; align-items: center; gap: 6px; padding: 6px 12px; border-radius: 8px;
  background: #1a253b; border: 1px solid var(--border); color: var(--text); font-size: 12.5px; cursor: pointer;
}
.btn:hover { background: #22304c; text-decoration: none; }
.btn.active { border-color: var(--blue); color: var(--blue); }
.pill {
  display: inline-block; padding: 2px 8px; border-radius: 999px; font-size: 11px; font-weight: 700;
  letter-spacing: .04em; background: #1e293b; color: var(--text); white-space: nowrap;
}
.pill--ok { background: rgba(82,217,132,.16); color: var(--ok); border: 1px solid rgba(82,217,132,.4); }
.pill--warn { background: rgba(255,189,66,.16); color: var(--warn); border: 1px solid rgba(255,189,66,.4); }
.pill--bad { background: rgba(255,92,87,.16); color: var(--bad); border: 1px solid rgba(255,92,87,.45); }
.pill--blue { background: rgba(61,199,242,.16); color: var(--blue); border: 1px solid rgba(61,199,242,.4); }
.kpis { display: grid; grid-template-columns: repeat(auto-fit, minmax(210px, 1fr)); gap: 10px; }
.kpi {
  padding: 12px 14px; border-radius: 10px; background: var(--card); border: 1px solid var(--border);
  display: flex; flex-direction: column; gap: 4px;
}
.kpi span { color: var(--muted); font-size: 11px; text-transform: uppercase; letter-spacing: .05em; font-weight: 700; }
.kpi b { font-size: 20px; font-variant-numeric: tabular-nums; }
.kpi small { color: var(--muted); font-size: 12px; }
.panel {
  padding: 14px 16px; border-radius: 12px; background: var(--card); border: 1px solid var(--border);
  display: flex; flex-direction: column; gap: 10px;
}
.panel h2 { margin: 0; font-size: 15px; letter-spacing: .02em; }
.grid-2 { display: grid; grid-template-columns: minmax(300px, 380px) minmax(0, 1fr); gap: 14px; align-items: stretch; }
.grid-2eq { display: grid; grid-template-columns: repeat(2, minmax(0, 1fr)); gap: 14px; }
.grid-3x2 { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 10px; }
@media (max-width: 980px) { .grid-2, .grid-2eq, .grid-3x2 { grid-template-columns: 1fr; } }
.findings { margin: 0; padding-left: 18px; display: flex; flex-direction: column; gap: 5px; }
.legend { display: flex; flex-wrap: wrap; gap: 12px; font-size: 12px; color: var(--muted); }
.leg-item { display: inline-flex; align-items: center; gap: 6px; }
.swatch { width: 12px; height: 3px; display: inline-block; border-radius: 2px; }
.svg-box { width: 100%; overflow-x: auto; }
svg { display: block; max-width: 100%; height: auto; }
.subchart { background: var(--card2); border: 1px solid var(--border); border-radius: 8px; padding: 8px; }
.subchart__hdr { display: flex; justify-content: space-between; font-size: 12px; margin-bottom: 4px; }
.tbl-tools { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; justify-content: space-between; }
.input {
  padding: 6px 10px; border-radius: 8px; background: var(--card2); border: 1px solid var(--border);
  color: var(--text); font-size: 13px;
}
.tbl-wrap { overflow-x: auto; }
table { width: 100%; border-collapse: collapse; font-size: 12.5px; font-variant-numeric: tabular-nums; }
th, td { padding: 7px 8px; border-bottom: 1px solid var(--border); text-align: left; white-space: nowrap; }
th { color: var(--muted); font-size: 11px; text-transform: uppercase; letter-spacing: .04em; }
tr:hover td { background: rgba(255,255,255,.03); }
.cmd {
  display: block; padding: 10px 12px; border-radius: 8px; background: var(--card2); border: 1px solid var(--border);
  color: #cbd5e1; font-size: 12px; overflow-x: auto; white-space: pre-wrap; word-break: break-all;
}
"""


def _esc(val: Any) -> str:
    return html.escape(str(val if val is not None else ""), quote=True)


def _pretty_joint(name: str) -> str:
    return name.replace("_joint", "").replace("_", " ").title()


def _joint_group(name: str) -> str:
    if name in _ANAT_POS:
        return _ANAT_POS[name][2]
    if "head" in name:
        return "Head"
    if "waist" in name:
        return "Waist"
    if "left_" in name and any(k in name for k in ("shoulder", "elbow", "wrist")):
        return "L Arm"
    if "right_" in name and any(k in name for k in ("shoulder", "elbow", "wrist")):
        return "R Arm"
    if "left_" in name:
        return "L Leg"
    if "right_" in name:
        return "R Leg"
    return "Other"


def _load_real_series(real_log: Optional[Path]) -> Optional[dict[str, Any]]:
    if not real_log or not real_log.is_file():
        return None
    try:
        d = np.load(real_log, allow_pickle=False)
        if "q" not in d or "joint_names" not in d:
            return None
        q = np.degrees(np.asarray(d["q"], dtype=np.float64))
        n = q.shape[0]
        if n == 0 or q.ndim != 2:
            return None
        t = np.asarray(d["t"], dtype=np.float64) if "t" in d and len(d["t"]) == n else np.arange(n) * 0.02
        t = t - float(t[0])
        tgt = (
            np.degrees(np.asarray(d["target_q"], dtype=np.float64))
            if "target_q" in d and d["target_q"].shape == q.shape
            else None
        )
        dq = np.degrees(np.asarray(d["dq"], dtype=np.float64)) if "dq" in d and d["dq"].shape == q.shape else None
        tau = np.asarray(d["tau"], dtype=np.float64) if "tau" in d and d["tau"].shape == q.shape else None
        flags = (
            np.asarray(d["flags"], dtype=np.int64)
            if "flags" in d and len(d["flags"]) == n
            else np.zeros(n, dtype=np.int64)
        )
        cmd = np.asarray(d["command"][0], dtype=np.float64).tolist() if "command" in d and len(d["command"]) else None
        names = [str(x) for x in d["joint_names"]]
        return {
            "t": t,
            "q": q,
            "target_q": tgt,
            "dq": dq,
            "tau": tau,
            "flags": flags,
            "command": cmd,
            "names": names,
        }
    except (OSError, ValueError):
        return None


def _load_sim_interp(sim_log: Optional[Path], target_t: np.ndarray, names: list[str]) -> Optional[np.ndarray]:
    if not sim_log or not sim_log.is_file() or len(target_t) == 0:
        return None
    try:
        d = np.load(sim_log, allow_pickle=False)
        if "q" not in d or "joint_names" not in d:
            return None
        sq = np.degrees(np.asarray(d["q"], dtype=np.float64))
        snames = [str(x) for x in d["joint_names"]]
        st = (
            np.asarray(d["t"], dtype=np.float64)
            if "t" in d and len(d["t"]) == sq.shape[0]
            else np.arange(sq.shape[0]) * 0.02
        )
        st = st - float(st[0])
        idx_map = {nm: i for i, nm in enumerate(snames)}
        out = np.full((len(target_t), len(names)), np.nan, dtype=np.float64)
        for j, nm in enumerate(names):
            si = idx_map.get(nm)
            if si is not None and len(st) >= 2:
                out[:, j] = np.interp(target_t, st, sq[:, si])
        return out
    except (OSError, ValueError):
        return None


def _series_from_replay(
    summary: dict[str, Any], names: list[str]
) -> tuple[Optional[np.ndarray], Optional[np.ndarray], Optional[np.ndarray]]:
    rep = ((summary.get("fidelity") or {}).get("replay")) or {}
    ts = rep.get("t") or []
    rq = rep.get("real_q_deg") or []
    sq = rep.get("sim_q_deg") or []
    if len(ts) < 2 or len(rq) != len(ts):
        return None, None, None
    t = np.asarray(ts, dtype=np.float64)
    real_q = np.asarray(rq, dtype=np.float64)
    sim_q = np.asarray(sq, dtype=np.float64) if len(sq) == len(ts) else None
    if real_q.ndim != 2 or real_q.shape[1] != len(names):
        return None, None, None
    return t, real_q, sim_q


def _verdict_info(summary: dict[str, Any]) -> tuple[str, str, str]:
    mt = summary.get("motor_tracking") or {}
    fid = summary.get("fidelity") or {}
    srd = summary.get("sim_real_diff") or {}
    tripped = bool(summary.get("tripped"))
    motors_ok = not mt or (float(mt.get("guard_pct", 0)) <= 25.0 and float(mt.get("active_rms_deg", 0)) <= 10.0)
    if tripped:
        return ("STOPPED", "bad", "Safety stop triggered during run")
    if motors_ok and srd.get("ok"):
        return ("PASSED", "ok", "Robot moved as expected (within 5° gate)")
    if (
        motors_ok
        and float(fid.get("shape_corr", 0)) >= 0.70
        and float(fid.get("lag_adjusted_rms_deg", 99)) <= 6.0
        and abs(float(fid.get("lag_ms", 0))) >= 100
    ):
        return (
            "GOOD MOTION",
            "ok",
            f"Robot moved as expected (~{abs(float(fid['lag_ms'])) / 1000.0:.2f} s behind preview)",
        )
    if motors_ok and float(fid.get("shape_corr", 0)) >= 0.70:
        return ("MOSTLY GOOD", "warn", "Motors tracked cleanly; minor amplitude/timing difference vs preview")
    if motors_ok:
        return ("CHECK MOTION", "warn", "Motors tracked cleanly, but motion differed from virtual preview")
    return ("CHECK JOINTS", "warn", "Motors lagged or hit rate-limit clamps on fast swings")


def _joint_status_color(
    track_rms: Optional[float], sim_rms: Optional[float], lag_rms: Optional[float], cause: str, tripped: bool
) -> str:
    if tripped:
        return "#ff5c57"
    if cause == "phase lag" and (lag_rms is not None and lag_rms <= 6.0):
        return "#3dc7f2"
    worst = max((v for v in (track_rms, sim_rms) if v is not None), default=0.0)
    if worst >= 12.0:
        return "#ff5c57"
    if worst >= 5.0:
        return "#ffbd42"
    return "#52d984"


def _polyline_points(
    xs: np.ndarray, ys: np.ndarray, x0: float, y0: float, w: float, h: float, ymin: float, ymax: float, tmax: float
) -> str:
    span_y = max(1e-6, ymax - ymin)
    span_t = max(1e-6, tmax)
    step = max(1, len(xs) // 180)
    pts = []
    for k in range(0, len(xs), step):
        if np.isnan(ys[k]):
            continue
        px = x0 + (float(xs[k]) / span_t) * w
        py = y0 + h - ((float(ys[k]) - ymin) / span_y) * h
        pts.append(f"{px:.1f},{py:.1f}")
    if len(xs) > 1 and (len(xs) - 1) % step != 0 and not np.isnan(ys[-1]):
        px = x0 + (float(xs[-1]) / span_t) * w
        py = y0 + h - ((float(ys[-1]) - ymin) / span_y) * h
        pts.append(f"{px:.1f},{py:.1f}")
    return " ".join(pts)


def _render_anatomy_svg(joint_rows: list[dict[str, Any]], tripped: bool) -> str:
    by_name = {r["name"]: r for r in joint_rows}
    bones = [
        ("head_pitch_joint", "head_yaw_joint"),
        ("head_yaw_joint", "waist_yaw_joint"),
        ("waist_yaw_joint", "waist_roll_joint"),
        ("waist_yaw_joint", "left_shoulder_pitch_joint"),
        ("waist_yaw_joint", "right_shoulder_pitch_joint"),
        ("left_shoulder_pitch_joint", "left_elbow_joint"),
        ("left_elbow_joint", "left_wrist_roll_joint"),
        ("right_shoulder_pitch_joint", "right_elbow_joint"),
        ("right_elbow_joint", "right_wrist_roll_joint"),
        ("waist_roll_joint", "left_hip_pitch_joint"),
        ("waist_roll_joint", "right_hip_pitch_joint"),
        ("left_hip_pitch_joint", "left_knee_joint"),
        ("left_knee_joint", "left_ankle_pitch_joint"),
        ("right_hip_pitch_joint", "right_knee_joint"),
        ("right_knee_joint", "right_ankle_pitch_joint"),
    ]
    parts = [
        '<svg viewBox="0 0 320 400" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="26-joint R1 anatomical health map">',
        '<rect x="1" y="1" width="318" height="398" rx="10" fill="#0f1624" stroke="#24324d"/>',
        '<text x="16" y="22" fill="#93a4c4" font-size="11" font-weight="700">FRONT VIEW (R = LEFT SIDE)</text>',
        '<ellipse cx="160" cy="46" rx="22" ry="26" fill="none" stroke="#2a3a58" stroke-width="1.5"/>',
        '<rect x="128" y="88" width="64" height="96" rx="14" fill="none" stroke="#2a3a58" stroke-width="1.5"/>',
    ]
    for a, b in bones:
        if a in _ANAT_POS and b in _ANAT_POS:
            ax, ay, _ = _ANAT_POS[a]
            bx, by, _ = _ANAT_POS[b]
            parts.append(
                f'<line x1="{ax}" y1="{ay}" x2="{bx}" y2="{by}" stroke="#334669" stroke-width="3" stroke-linecap="round"/>'
            )
    for nm, (cx, cy, _) in _ANAT_POS.items():
        row = by_name.get(nm, {})
        col = _joint_status_color(
            row.get("track_rms"), row.get("sim_rms"), row.get("lag_rms"), row.get("cause", ""), tripped
        )
        active = bool(row.get("active"))
        tip = f"{_pretty_joint(nm)}: track {row.get('track_rms_txt', '—')} | sim {row.get('sim_rms_txt', '—')} | {row.get('cause', 'ok')}"
        if active:
            parts.append(
                f'<circle cx="{cx}" cy="{cy}" r="9" fill="none" stroke="{col}" stroke-opacity="0.45" stroke-width="2"/>'
            )
        parts.append(
            f'<circle cx="{cx}" cy="{cy}" r="5.5" fill="{col}" stroke="#0b101b" stroke-width="1.5"><title>{_esc(tip)}</title></circle>'
        )
    parts.append("</svg>")
    return "".join(parts)


def _render_error_bars_svg(joint_rows: list[dict[str, Any]]) -> str:
    top = [r for r in joint_rows if r.get("active")][:10] or joint_rows[:10]
    if not top:
        return '<p class="meta">No per-joint error data available.</p>'
    row_h = 30
    w, pad_l, pad_r, pad_t, pad_b = 680, 155, 45, 24, 28
    h = pad_t + pad_b + len(top) * row_h
    max_val = max(10.0, max((max(r.get("track_rms") or 0.0, r.get("sim_rms") or 0.0) for r in top), default=10.0) * 1.1)
    plot_w = w - pad_l - pad_r
    parts = [
        f'<svg viewBox="0 0 {w} {h}" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="Joint error comparison chart">'
    ]
    for deg in (0, 5, 10, 15, 20, 25):
        if deg > max_val:
            continue
        gx = pad_l + (deg / max_val) * plot_w
        stroke = "#ffbd42" if deg == 5 else "#24324d"
        dash = ' stroke-dasharray="4 3"' if deg == 5 else ""
        parts.append(
            f'<line x1="{gx:.1f}" y1="{pad_t}" x2="{gx:.1f}" y2="{h - pad_b}" stroke="{stroke}" stroke-width="1"{dash}/>'
        )
        parts.append(
            f'<text x="{gx:.1f}" y="{h - 10}" text-anchor="middle" fill="#93a4c4" font-size="10">{deg}°</text>'
        )
    for idx, r in enumerate(top):
        y = pad_t + idx * row_h
        parts.append(
            f'<text x="{pad_l - 8}" y="{y + 17}" text-anchor="end" fill="#e6edf7" font-size="11">{_esc(_pretty_joint(r["name"]))}</text>'
        )
        bars = [
            (r.get("track_rms"), "#3dc7f2", y + 3, 6),
            (r.get("lag_rms"), "#52d984", y + 11, 6),
            (r.get("sim_rms"), "#ffbd42", y + 19, 6),
        ]
        for val, col, by, bh in bars:
            if val is None:
                continue
            bw = max(2.0, (float(val) / max_val) * plot_w)
            parts.append(
                f'<rect x="{pad_l}" y="{by}" width="{bw:.1f}" height="{bh}" rx="2" fill="{col}"><title>{val:.2f}°</title></rect>'
            )
        best_v = max((v for v in (r.get("track_rms"), r.get("sim_rms")) if v is not None), default=0.0)
        parts.append(
            f'<text x="{pad_l + (best_v / max_val) * plot_w + 6:.1f}" y="{y + 17}" fill="#93a4c4" font-size="10">{best_v:.1f}°</text>'
        )
    parts.append("</svg>")
    return "".join(parts)


def _render_trajectories_html(
    joint_rows: list[dict[str, Any]],
    t: Optional[np.ndarray],
    real_q: Optional[np.ndarray],
    tgt_q: Optional[np.ndarray],
    sim_q: Optional[np.ndarray],
    flags: Optional[np.ndarray],
    name_to_idx: dict[str, int],
) -> str:
    if t is None or real_q is None or len(t) < 2:
        return '<p class="meta">Time-series arrays were not available for this run (archived log missing).</p>'
    top = [r for r in joint_rows if r.get("active") and r["name"] in name_to_idx][:6] or [
        r for r in joint_rows if r["name"] in name_to_idx
    ][:6]
    tmax = float(t[-1]) if float(t[-1]) > 0 else 1.0
    cards = []
    w, h, pl, pr, pt, pb = 380, 150, 36, 10, 10, 22
    pw, ph = w - pl - pr, h - pt - pb
    guard_idx = np.where(flags != 0)[0] if flags is not None and len(flags) == len(t) else np.array([], dtype=int)
    for r in top:
        j = name_to_idx[r["name"]]
        ys = [real_q[:, j]]
        if tgt_q is not None:
            ys.append(tgt_q[:, j])
        if sim_q is not None and not np.all(np.isnan(sim_q[:, j])):
            ys.append(sim_q[:, j])
        ymin = float(min(np.nanmin(a) for a in ys))
        ymax = float(max(np.nanmax(a) for a in ys))
        pad = max(3.0, (ymax - ymin) * 0.12)
        ymin, ymax = ymin - pad, ymax + pad
        svg = [f'<svg viewBox="0 0 {w} {h}" xmlns="http://www.w3.org/2000/svg">']
        # Guard tick vertical markers (downsampled)
        for gi in guard_idx[:: max(1, len(guard_idx) // 60 or 1)]:
            gx = pl + (float(t[gi]) / tmax) * pw
            svg.append(
                f'<line x1="{gx:.1f}" y1="{pt}" x2="{gx:.1f}" y2="{pt + ph}" stroke="#ff5c57" stroke-opacity="0.22" stroke-width="2"/>'
            )
        for val in (ymin, (ymin + ymax) / 2, ymax):
            py = pt + ph - ((val - ymin) / max(1e-6, ymax - ymin)) * ph
            svg.append(
                f'<line x1="{pl}" y1="{py:.1f}" x2="{pl + pw}" y2="{py:.1f}" stroke="#24324d" stroke-width="1"/>'
            )
            svg.append(
                f'<text x="{pl - 4}" y="{py + 3:.1f}" text-anchor="end" fill="#93a4c4" font-size="9.5">{val:.0f}°</text>'
            )
        if sim_q is not None and not np.all(np.isnan(sim_q[:, j])):
            pts_s = _polyline_points(t, sim_q[:, j], pl, pt, pw, ph, ymin, ymax, tmax)
            svg.append(
                f'<polyline fill="none" stroke="#38bdf8" stroke-width="1.6" stroke-dasharray="2 3" points="{pts_s}"/>'
            )
        if tgt_q is not None:
            pts_t = _polyline_points(t, tgt_q[:, j], pl, pt, pw, ph, ymin, ymax, tmax)
            svg.append(
                f'<polyline fill="none" stroke="#ffbd42" stroke-width="1.5" stroke-dasharray="5 3" points="{pts_t}"/>'
            )
        pts_r = _polyline_points(t, real_q[:, j], pl, pt, pw, ph, ymin, ymax, tmax)
        svg.append(f'<polyline fill="none" stroke="#52d984" stroke-width="2" points="{pts_r}"/>')
        svg.append(f'<text x="{pl}" y="{h - 5}" fill="#93a4c4" font-size="9.5">0s</text>')
        svg.append(
            f'<text x="{pl + pw}" y="{h - 5}" text-anchor="end" fill="#93a4c4" font-size="9.5">{tmax:.1f}s</text>'
        )
        svg.append("</svg>")
        badge = r.get("track_rms_txt", "—")
        cards.append(
            f'<div class="subchart"><div class="subchart__hdr"><b>{_esc(_pretty_joint(r["name"]))}</b>'
            f'<span class="pill">{_esc(badge)}</span></div>{"".join(svg)}</div>'
        )
    return f'<div class="grid-3x2">{"".join(cards)}</div>'


def _render_torque_timeline_html(
    t: Optional[np.ndarray],
    real_q: Optional[np.ndarray],
    tgt_q: Optional[np.ndarray],
    tau: Optional[np.ndarray],
    dq: Optional[np.ndarray],
    flags: Optional[np.ndarray],
    names: list[str],
) -> str:
    if t is None or real_q is None or len(t) < 2:
        return '<p class="meta">Torque and tracking envelope arrays were not present in this archived report.</p>'
    w, h, pl, pr, pt, pb = 620, 210, 42, 42, 16, 26
    pw, ph = w - pl - pr, h - pt - pb
    tmax = float(t[-1]) if float(t[-1]) > 0 else 1.0
    max_err = np.max(np.abs(real_q - tgt_q), axis=1) if tgt_q is not None else None
    max_tau = np.max(np.abs(tau), axis=1) if tau is not None else None
    left_svg = [
        f'<svg viewBox="0 0 {w} {h}" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="Torque and error timeline">'
    ]
    if flags is not None and len(flags) == len(t):
        g_idx = np.where(flags != 0)[0]
        for gi in g_idx[:: max(1, len(g_idx) // 80 or 1)]:
            gx = pl + (float(t[gi]) / tmax) * pw
            left_svg.append(
                f'<line x1="{gx:.1f}" y1="{pt}" x2="{gx:.1f}" y2="{pt + ph}" stroke="#ff5c57" stroke-opacity="0.24" stroke-width="2"/>'
            )
    if max_tau is not None:
        tau_lim = max(10.0, float(np.max(max_tau)) * 1.15)
        pts_tau = _polyline_points(t, max_tau, pl, pt, pw, ph, 0.0, tau_lim, tmax)
        left_svg.append(f'<polyline fill="none" stroke="#ffbd42" stroke-width="1.8" points="{pts_tau}"/>')
        left_svg.append(f'<text x="{pl + pw + 4}" y="{pt + 10}" fill="#ffbd42" font-size="10">{tau_lim:.0f} Nm</text>')
    if max_err is not None:
        err_lim = max(10.0, float(np.max(max_err)) * 1.15)
        pts_err = _polyline_points(t, max_err, pl, pt, pw, ph, 0.0, err_lim, tmax)
        left_svg.append(f'<polyline fill="none" stroke="#3dc7f2" stroke-width="1.8" points="{pts_err}"/>')
        left_svg.append(
            f'<text x="{pl - 4}" y="{pt + 10}" text-anchor="end" fill="#3dc7f2" font-size="10">{err_lim:.0f}°</text>'
        )
    left_svg.append(f'<line x1="{pl}" y1="{pt + ph}" x2="{pl + pw}" y2="{pt + ph}" stroke="#24324d"/>')
    left_svg.append(f'<text x="{pl}" y="{h - 6}" fill="#93a4c4" font-size="10">0.0 s</text>')
    left_svg.append(
        f'<text x="{pl + pw}" y="{h - 6}" text-anchor="end" fill="#93a4c4" font-size="10">{tmax:.1f} s</text>'
    )
    left_svg.append("</svg>")

    # Right: top 8 peak torque horizontal bars
    right_html = '<p class="meta">No torque array in log.</p>'
    if tau is not None and tau.shape[1] == len(names):
        peak_tau = np.max(np.abs(tau), axis=0)
        peak_vel = np.max(np.abs(dq), axis=0) if dq is not None and dq.shape[1] == len(names) else None
        order = np.argsort(-peak_tau)[:8]
        tmax_bar = max(5.0, float(peak_tau[order[0]]) * 1.15)
        bw_max, bh_row = 300, 24
        rw, rh = 520, 24 + len(order) * bh_row
        rsvg = [
            f'<svg viewBox="0 0 {rw} {rh}" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="Peak joint torque chart">'
        ]
        for k, idx in enumerate(order):
            y = 10 + k * bh_row
            val = float(peak_tau[idx])
            bw = max(2.0, (val / tmax_bar) * bw_max)
            col = "#ff5c57" if val >= 30.0 else "#ffbd42" if val >= 15.0 else "#52d984"
            vel_txt = f" · {float(peak_vel[idx]):.0f}°/s" if peak_vel is not None else ""
            rsvg.append(
                f'<text x="150" y="{y + 14}" text-anchor="end" fill="#e6edf7" font-size="11">{_esc(_pretty_joint(names[idx]))}</text>'
            )
            rsvg.append(f'<rect x="158" y="{y + 4}" width="{bw:.1f}" height="12" rx="3" fill="{col}"/>')
            rsvg.append(
                f'<text x="{164 + bw:.1f}" y="{y + 14}" fill="#93a4c4" font-size="10.5">{val:.1f} Nm{vel_txt}</text>'
            )
        rsvg.append("</svg>")
        right_html = "".join(rsvg)

    return (
        '<div class="grid-2eq">'
        f'<div class="subchart"><div class="subchart__hdr"><b>Peak Motor Torque &amp; Tracking Error vs Time</b>'
        '<span class="meta">Cyan = max error (°) · Amber = max |τ| (Nm) · Red ticks = clamp</span></div>'
        f"{''.join(left_svg)}</div>"
        f'<div class="subchart"><div class="subchart__hdr"><b>Top 8 Joints by Peak Torque</b>'
        '<span class="meta">with peak angular velocity</span></div>'
        f"{right_html}</div></div>"
    )


def _build_joint_rows(
    summary: dict[str, Any],
    real_series: Optional[dict[str, Any]],
    sim_q: Optional[np.ndarray],
) -> tuple[list[dict[str, Any]], dict[str, int]]:
    mt = summary.get("motor_tracking") or {}
    fid = summary.get("fidelity") or {}
    mt_map = {j["name"]: j for j in (mt.get("joints") or []) if isinstance(j, dict) and "name" in j}
    fid_map = {j["name"]: j for j in (fid.get("top_joints") or []) if isinstance(j, dict) and "name" in j}
    names = list((real_series or {}).get("names") or [])
    if not names:
        for nm in list(mt_map.keys()) + list(fid_map.keys()):
            if nm not in names:
                names.append(nm)
    name_to_idx = {nm: i for i, nm in enumerate(names)}
    q = real_series["q"] if real_series else None
    tgt = real_series["target_q"] if real_series else None
    tau = real_series["tau"] if real_series else None

    rows: list[dict[str, Any]] = []
    for nm in names:
        i = name_to_idx[nm]
        mj = mt_map.get(nm, {})
        fj = fid_map.get(nm, {})
        if q is not None:
            rmin, rmax = float(q[:, i].min()), float(q[:, i].max())
            active = (rmax - rmin) >= 5.0
        else:
            rmin, rmax = mj.get("real_min_deg"), mj.get("real_max_deg")
            active = bool(mj.get("active") or fj.get("active"))
        if tgt is not None:
            tmin, tmax = float(tgt[:, i].min()), float(tgt[:, i].max())
            active = active or (tmax - tmin) >= 5.0
        else:
            tmin, tmax = mj.get("target_min_deg"), mj.get("target_max_deg")

        if q is not None and tgt is not None:
            err = q[:, i] - tgt[:, i]
            trms = float(np.sqrt(np.mean(err**2)))
            tmax_e = float(np.max(np.abs(err)))
        else:
            trms = mj.get("track_rms_deg")
            tmax_e = mj.get("track_max_deg")

        pk_tau = float(np.max(np.abs(tau[:, i]))) if tau is not None else mj.get("peak_tau_nm")

        sim_rms = fj.get("rms_deg")
        lag_rms = fj.get("lag_rms_deg")
        corr = fj.get("corr")
        lag_ms = fj.get("lag_ms")
        cause = fj.get("cause") or ("ok" if (trms or 0) < 5.0 else "tracking lag")
        if sim_rms is None and q is not None and sim_q is not None and not np.all(np.isnan(sim_q[:, i])):
            diff = q[:, i] - sim_q[:, i]
            sim_rms = float(np.sqrt(np.nanmean(diff**2)))

        rows.append(
            {
                "name": nm,
                "group": _joint_group(nm),
                "active": active,
                "real_range": f"[{rmin:+.1f}, {rmax:+.1f}]°" if rmin is not None and rmax is not None else "—",
                "target_range": f"[{tmin:+.1f}, {tmax:+.1f}]°" if tmin is not None and tmax is not None else "—",
                "track_rms": trms,
                "track_rms_txt": f"{trms:.2f}°" if trms is not None else "—",
                "track_max_txt": f"{tmax_e:.2f}°" if tmax_e is not None else "—",
                "peak_tau_txt": f"{pk_tau:.2f} Nm" if pk_tau is not None else "—",
                "sim_rms": sim_rms,
                "sim_rms_txt": f"{sim_rms:.2f}°" if sim_rms is not None else "—",
                "lag_rms": lag_rms,
                "lag_rms_txt": f"{lag_rms:.2f}°" if lag_rms is not None else "—",
                "corr_txt": f"{corr:.2f}" if corr is not None else "—",
                "lag_ms_txt": f"{lag_ms:+.0f} ms" if lag_ms is not None else "—",
                "cause": cause,
                "flagged": bool((trms is not None and trms >= 5.0) or (sim_rms is not None and sim_rms >= 5.0)),
            }
        )
    rows.sort(key=lambda r: (not r["active"], -(r["track_rms"] or 0.0), -(r["sim_rms"] or 0.0)))
    return rows, name_to_idx


def _findings_list(summary: dict[str, Any]) -> list[str]:
    out = []
    mt = summary.get("motor_tracking") or {}
    fid = summary.get("fidelity") or {}
    srd = summary.get("sim_real_diff") or {}
    if summary.get("tripped"):
        out.append(
            "Safety trip fired during the run — inspect the red guard markers in the trajectory and torque timelines."
        )
    if mt:
        if float(mt.get("guard_pct", 0)) > 25.0:
            out.append(
                f"Controller safety rate-limiter clamped {mt.get('guard_pct', 0)}% of ticks ({mt.get('guard_ticks', 0)} ticks), "
                "which smooths rapid swings and adds ~0.3 s phase lag."
            )
        else:
            out.append(
                f"On-robot motor tracking was clean: {mt.get('active_rms_deg', 0):.1f}° active RMS and {mt.get('guard_pct', 0)}% clamped ticks."
            )
        if mt.get("peak_torque_nm") is not None:
            out.append(
                f"Peak actuator torque was {mt['peak_torque_nm']:.1f} Nm on {_pretty_joint(str(mt.get('peak_torque_joint') or ''))}."
            )
    if fid:
        lag = float(fid.get("lag_ms", 0))
        if abs(lag) >= 100 and float(fid.get("shape_corr", 0)) >= 0.70:
            out.append(
                f"Motion shape closely matched the virtual twin (r={fid['shape_corr']:.2f}, {fid.get('amplitude_ratio', 0) * 100:.0f}% size), "
                f"shifted by {lag:+.0f} ms (lag-adjusted RMS drops to {fid.get('lag_adjusted_rms_deg', 0):.1f}°)."
            )
        elif fid.get("verdict"):
            out.append(str(fid["verdict"]))
    if srd and not srd.get("ok"):
        out.append(
            f"Strict 5° unaligned gate reported max gap {srd.get('max_deg', 0):.1f}° on {_pretty_joint(str(srd.get('worst_joint') or ''))} "
            "(note: timing lag inflates raw point-by-point diff)."
        )
    return out or ["Run diagnostics captured cleanly."]


def build_report_html(
    summary: dict[str, Any],
    real_log: Optional[Path] = None,
    sim_log: Optional[Path] = None,
) -> str:
    """Render a self-contained offline HTML diagnostic analysis report for one bring-up run."""
    brain_name = Path(str(summary.get("brain") or "unknown")).name
    stage = str(summary.get("stage") or "unknown")
    posture = str(summary.get("posture") or "unknown")
    sha16 = str(summary.get("policy_sha256") or "")[:16]
    written_at = str(summary.get("written_at") or "")
    outcome = summary.get("outcome") or "not recorded"
    note = str(summary.get("note") or "")
    tripped = bool(summary.get("tripped"))

    real_series = _load_real_series(real_log)
    if real_series is not None:
        t = real_series["t"]
        real_q = real_series["q"]
        tgt_q = real_series["target_q"]
        tau = real_series["tau"]
        dq = real_series["dq"]
        flags = real_series["flags"]
        names = real_series["names"]
        sim_q = _load_sim_interp(sim_log, t, names)
        if sim_q is None:
            _, _, sim_q = _series_from_replay(summary, names)
            if sim_q is not None and sim_q.shape[0] != len(t):
                sim_q = None
    else:
        names = [j["name"] for j in ((summary.get("motor_tracking") or {}).get("joints") or []) if "name" in j]
        t, real_q, sim_q = _series_from_replay(summary, names) if names else (None, None, None)
        tgt_q, tau, dq, flags = None, None, None, None

    joint_rows, name_to_idx = _build_joint_rows(summary, real_series, sim_q)
    pill_txt, pill_cls, headline = _verdict_info(summary)
    mt = summary.get("motor_tracking") or {}
    fid = summary.get("fidelity") or {}
    srd = summary.get("sim_real_diff") or {}

    ticks = mt.get("ticks") or (len(t) if t is not None else 0)
    dur_s = mt.get("duration_s") or (float(t[-1]) if t is not None and len(t) > 1 else 0.0)
    cmd_txt = ", ".join(f"{v:+.2f}" for v in (real_series or {}).get("command") or []) or "—"
    json_name = Path(str(summary.get("summary_file") or "")).name or (f"{sha16}_{stage}.json" if sha16 else "")

    anat_svg = _render_anatomy_svg(joint_rows, tripped)
    bars_svg = _render_error_bars_svg(joint_rows)
    traj_html = _render_trajectories_html(joint_rows, t, real_q, tgt_q, sim_q, flags, name_to_idx)
    torque_html = _render_torque_timeline_html(t, real_q, tgt_q, tau, dq, flags, names)

    findings_html = "".join(f"<li>{_esc(x)}</li>" for x in _findings_list(summary))
    table_rows = []
    for r in joint_rows:
        cause_cls = (
            "pill--ok" if r["cause"] in ("ok", "good") else "pill--blue" if r["cause"] == "phase lag" else "pill--warn"
        )
        table_rows.append(
            f'<tr data-active="{1 if r["active"] else 0}" data-flagged="{1 if r["flagged"] else 0}">'
            f'<td><b>{_esc(_pretty_joint(r["name"]))}</b><br><small style="color:var(--muted)">{_esc(r["name"])}</small></td>'
            f"<td>{_esc(r['group'])}</td>"
            f"<td>{'Yes' if r['active'] else 'No'}</td>"
            f"<td>{_esc(r['real_range'])}</td>"
            f"<td>{_esc(r['target_range'])}</td>"
            f"<td>{_esc(r['track_rms_txt'])}</td>"
            f"<td>{_esc(r['track_max_txt'])}</td>"
            f"<td>{_esc(r['peak_tau_txt'])}</td>"
            f"<td>{_esc(r['sim_rms_txt'])}</td>"
            f"<td>{_esc(r['lag_rms_txt'])}</td>"
            f"<td>{_esc(r['corr_txt'])}</td>"
            f"<td>{_esc(r['lag_ms_txt'])}</td>"
            f'<td><span class="pill {cause_cls}">{_esc(r["cause"])}</span></td>'
            "</tr>"
        )

    return f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>{_esc(brain_name)} · {_esc(stage)} · R1 Diagnostic Analysis</title>
<style>{_CSS}</style>
</head>
<body>
<div class="wrap">
  <header class="hdr hdr--{pill_cls}">
    <div>
      <h1>{_esc(brain_name)} <span class="pill pill--{pill_cls}">{_esc(pill_txt)}</span></h1>
      <div class="meta">
        <span><b>Verdict:</b> {_esc(headline)}</span>
        <span><b>Stage:</b> {_esc(stage)} ({_esc(posture)})</span>
        <span><b>SHA:</b> <code>{_esc(sha16)}</code></span>
        <span><b>Run:</b> {_esc(written_at)}</span>
        <span><b>Duration:</b> {dur_s:.2f} s ({ticks} ticks)</span>
        <span><b>Cmd:</b> [{_esc(cmd_txt)}]</span>
        <span><b>Outcome:</b> {_esc(outcome)}</span>
      </div>
      {f'<div class="meta" style="margin-top:4px"><span><b>Note:</b> {_esc(note)}</span></div>' if note else ""}
    </div>
    <div class="nav-links">
      <a class="btn" href="index.html">← Analysis Library</a>
      {f'<a class="btn" href="{_esc(json_name)}">Raw JSON</a>' if json_name else ""}
    </div>
  </header>

  <section class="kpis">
    <div class="kpi">
      <span>Motor Tracking (Active RMS)</span>
      <b>{(f"{mt['active_rms_deg']:.2f}°" if "active_rms_deg" in mt else "—")}</b>
      <small>Idle RMS: {(f"{mt['passive_rms_deg']:.2f}°" if "passive_rms_deg" in mt else "—")}</small>
    </div>
    <div class="kpi">
      <span>Guard / Clamp Ticks</span>
      <b>{(f"{mt['guard_pct']:.1f}%" if "guard_pct" in mt else "—")}</b>
      <small>{mt.get("guard_ticks", 0)} ticks · {("SAFETY TRIP" if tripped else "0 trips")}</small>
    </div>
    <div class="kpi">
      <span>Peak Motor Torque</span>
      <b>{(f"{mt['peak_torque_nm']:.1f} Nm" if mt.get("peak_torque_nm") is not None else "—")}</b>
      <small>{_esc(_pretty_joint(str(mt.get("peak_torque_joint") or "—")))}</small>
    </div>
    <div class="kpi">
      <span>Sim-to-Real Shape &amp; Lag</span>
      <b>{(f"r={fid['shape_corr']:.2f}" if "shape_corr" in fid else "—")}</b>
      <small>{(f"{fid['amplitude_ratio'] * 100:.0f}% size · {fid['lag_ms']:+.0f} ms lag · {fid['lag_adjusted_rms_deg']:.1f}° adj" if "lag_ms" in fid else "—")}</small>
    </div>
    <div class="kpi">
      <span>Strict 5° Gate (Unaligned)</span>
      <b>{(f"{srd['max_deg']:.1f}°" if "max_deg" in srd else "—")}</b>
      <small>{_esc(_pretty_joint(str(srd.get("worst_joint") or "—")))} · {("PASS" if srd.get("ok") else "OVER 5°")}</small>
    </div>
  </section>

  <section class="panel">
    <h2>Diagnostic Findings</h2>
    <ul class="findings">{findings_html}</ul>
  </section>

  <div class="grid-2">
    <section class="panel">
      <h2>26-Joint Anatomical Health Map</h2>
      <div class="legend">
        <span class="leg-item"><span class="swatch" style="background:#52d984"></span>&lt;5° OK</span>
        <span class="leg-item"><span class="swatch" style="background:#3dc7f2"></span>Phase lag</span>
        <span class="leg-item"><span class="swatch" style="background:#ffbd42"></span>5–12°</span>
        <span class="leg-item"><span class="swatch" style="background:#ff5c57"></span>&gt;12° / Trip</span>
      </div>
      <div class="svg-box">{anat_svg}</div>
    </section>
    <section class="panel">
      <h2>Top Active Joints Error Breakdown</h2>
      <div class="legend">
        <span class="leg-item"><span class="swatch" style="background:#3dc7f2"></span>Motor track RMS</span>
        <span class="leg-item"><span class="swatch" style="background:#52d984"></span>Lag-adjusted Sim-Real RMS</span>
        <span class="leg-item"><span class="swatch" style="background:#ffbd42"></span>Raw Sim-Real RMS (dashed = 5° gate)</span>
      </div>
      <div class="svg-box">{bars_svg}</div>
    </section>
  </div>

  <section class="panel">
    <h2>Top Active Joints — Real vs Commanded vs Virtual Trajectories</h2>
    <div class="legend">
      <span class="leg-item"><span class="swatch" style="background:#52d984"></span>Real measured q (°)</span>
      <span class="leg-item"><span class="swatch" style="background:#ffbd42"></span>Commanded target_q (°)</span>
      <span class="leg-item"><span class="swatch" style="background:#38bdf8"></span>Virtual twin sim_q (°)</span>
      <span class="leg-item"><span class="swatch" style="background:#ff5c57"></span>Guard/clamp tick</span>
    </div>
    {traj_html}
  </section>

  <section class="panel">
    <h2>Torque, Error Envelope &amp; Guard Timeline</h2>
    {torque_html}
  </section>

  <section class="panel">
    <div class="tbl-tools">
      <h2 style="margin:0">All 26 Joints Diagnostic Table</h2>
      <div style="display:flex;gap:6px;flex-wrap:wrap">
        <button class="btn active" type="button" onclick="filterJoints('all', this)">All 26</button>
        <button class="btn" type="button" onclick="filterJoints('active', this)">Active only</button>
        <button class="btn" type="button" onclick="filterJoints('flagged', this)">Flagged &gt;5°</button>
      </div>
    </div>
    <div class="tbl-wrap">
      <table id="jtbl">
        <thead>
          <tr>
            <th>Joint</th><th>Group</th><th>Active</th><th>Real Range</th><th>Target Range</th>
            <th>Track RMS</th><th>Track Max</th><th>Peak Torque</th><th>Sim-Real RMS</th>
            <th>Lag-Adj RMS</th><th>Corr r</th><th>Lag</th><th>Diagnosis</th>
          </tr>
        </thead>
        <tbody>{"".join(table_rows)}</tbody>
      </table>
    </div>
  </section>

  <section class="panel">
    <h2>Reproducibility &amp; Sim-to-Real Calibration</h2>
    <div class="meta"><span><b>Real log:</b> <code>{_esc(summary.get("real_log") or "—")}</code></span></div>
    <code class="cmd">{_esc(summary.get("measured_json_command") or "")}</code>
  </section>
</div>
<script>
function filterJoints(mode, btn) {{
  document.querySelectorAll('.tbl-tools .btn').forEach(b => b.classList.remove('active'));
  if (btn) btn.classList.add('active');
  document.querySelectorAll('#jtbl tbody tr').forEach(tr => {{
    const act = tr.dataset.active === '1';
    const flg = tr.dataset.flagged === '1';
    tr.style.display = (mode === 'all' || (mode === 'active' && act) || (mode === 'flagged' && flg)) ? '' : 'none';
  }});
}}
</script>
</body>
</html>
"""


def _render_library_trend_svg(records: list[dict[str, Any]]) -> str:
    pts = [r for r in reversed(records) if r.get("active_rms") is not None or r.get("fidelity_score") is not None]
    if len(pts) < 2:
        return '<p class="meta">Save 2 or more runs to see historical motor &amp; sim-to-real trends.</p>'
    w, h, pl, pr, pt, pb = 920, 170, 44, 44, 16, 26
    pw, ph = w - pl - pr, h - pt - pb
    n = len(pts)
    max_rms = max(12.0, max((float(r.get("active_rms") or 0) for r in pts), default=12.0) * 1.15)
    rms_pts, score_pts = [], []
    for i, r in enumerate(pts):
        x = pl + (i / max(1, n - 1)) * pw
        if r.get("active_rms") is not None:
            y = pt + ph - (float(r["active_rms"]) / max_rms) * ph
            rms_pts.append(f"{x:.1f},{y:.1f}")
        if r.get("fidelity_score") is not None:
            y2 = pt + ph - (float(r["fidelity_score"]) / 100.0) * ph
            score_pts.append(f"{x:.1f},{y2:.1f}")
    svg = [
        f'<svg viewBox="0 0 {w} {h}" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="Historical bring-up trend">'
    ]
    svg.append(f'<line x1="{pl}" y1="{pt + ph}" x2="{pl + pw}" y2="{pt + ph}" stroke="#24324d"/>')
    if rms_pts:
        svg.append(f'<polyline fill="none" stroke="#3dc7f2" stroke-width="2" points="{" ".join(rms_pts)}"/>')
    if score_pts:
        svg.append(f'<polyline fill="none" stroke="#52d984" stroke-width="2" points="{" ".join(score_pts)}"/>')
    svg.append(
        f'<text x="{pl - 4}" y="{pt + 10}" text-anchor="end" fill="#3dc7f2" font-size="10">{max_rms:.0f}° RMS</text>'
    )
    svg.append(f'<text x="{pl + pw + 4}" y="{pt + 10}" fill="#52d984" font-size="10">100 Score</text>')
    svg.append(f'<text x="{pl}" y="{h - 6}" fill="#93a4c4" font-size="10">Oldest ({n} runs)</text>')
    svg.append(f'<text x="{pl + pw}" y="{h - 6}" text-anchor="end" fill="#93a4c4" font-size="10">Newest</text>')
    svg.append("</svg>")
    return "".join(svg)


def rebuild_library_index(report_dir: Path = REPORT_DIR) -> Path:
    """Scan ``report_dir/*.json`` and write ``report_dir/index.html``."""
    report_dir = Path(report_dir)
    report_dir.mkdir(parents=True, exist_ok=True)
    records: list[dict[str, Any]] = []
    for jp in sorted(report_dir.glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True):
        try:
            d = json.loads(jp.read_text(encoding="utf-8"))
        except (OSError, ValueError, json.JSONDecodeError):
            continue
        if not isinstance(d, dict) or "stage" not in d:
            continue
        hp = jp.with_suffix(".html")
        mt = d.get("motor_tracking") or {}
        fid = d.get("fidelity") or {}
        pill_txt, pill_cls, _ = _verdict_info(d)
        records.append(
            {
                "json_name": jp.name,
                "html_name": hp.name if hp.is_file() else "",
                "brain": Path(str(d.get("brain") or "unknown")).name,
                "stage": str(d.get("stage") or ""),
                "written_at": str(d.get("written_at") or ""),
                "pill": pill_txt,
                "pill_cls": pill_cls,
                "active_rms": mt.get("active_rms_deg"),
                "guard_pct": mt.get("guard_pct"),
                "peak_tau": mt.get("peak_torque_nm"),
                "shape_corr": fid.get("shape_corr"),
                "lag_ms": fid.get("lag_ms"),
                "fidelity_score": fid.get("score"),
                "note": str(d.get("note") or ""),
            }
        )

    brains = sorted({r["brain"] for r in records})
    stages = sorted({r["stage"] for r in records if r["stage"]})
    clean_cnt = sum(1 for r in records if r["pill_cls"] == "ok")
    rms_vals = [float(r["active_rms"]) for r in records if r["active_rms"] is not None]
    mean_rms = f"{sum(rms_vals) / len(rms_vals):.1f}°" if rms_vals else "—"
    r_vals = [float(r["shape_corr"]) for r in records if r["shape_corr"] is not None]
    mean_r = f"{sum(r_vals) / len(r_vals):.2f}" if r_vals else "—"

    rows_html = []
    for r in records:
        html_link = f'<a class="btn" href="{_esc(r["html_name"])}">HTML</a>' if r["html_name"] else ""
        json_link = f'<a class="btn" href="{_esc(r["json_name"])}">JSON</a>'
        rms_s = f"{r['active_rms']:.1f}°" if r["active_rms"] is not None else "—"
        grd_s = f"{r['guard_pct']:.0f}%" if r["guard_pct"] is not None else "—"
        tau_s = f"{r['peak_tau']:.1f} Nm" if r["peak_tau"] is not None else "—"
        shp_s = f"{r['shape_corr']:.2f}" if r["shape_corr"] is not None else "—"
        lag_s = f"{r['lag_ms']:+.0f} ms" if r["lag_ms"] is not None else "—"
        rows_html.append(
            f'<tr data-brain="{_esc(r["brain"])}" data-stage="{_esc(r["stage"])}" data-pill="{_esc(r["pill"])}">'
            f"<td>{_esc(r['written_at'].replace('T', ' '))}</td>"
            f"<td><b>{_esc(r['brain'])}</b></td>"
            f"<td>{_esc(r['stage'])}</td>"
            f'<td><span class="pill pill--{r["pill_cls"]}">{_esc(r["pill"])}</span></td>'
            f"<td>{rms_s}</td>"
            f"<td>{grd_s}</td>"
            f"<td>{tau_s}</td>"
            f"<td>{shp_s}</td>"
            f"<td>{lag_s}</td>"
            f'<td style="max-width:220px;overflow:hidden;text-overflow:ellipsis">{_esc(r["note"] or "—")}</td>'
            f'<td><div style="display:flex;gap:6px">{html_link}{json_link}</div></td>'
            "</tr>"
        )

    brain_opts = "".join(f'<option value="{_esc(b)}">{_esc(b)}</option>' for b in brains)
    stage_opts = "".join(f'<option value="{_esc(s)}">{_esc(s)}</option>' for s in stages)
    trend_svg = _render_library_trend_svg(records)

    html_doc = f"""<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>PoRobotTrain · R1 Diagnostic Analysis Library</title>
<style>{_CSS}</style>
</head>
<body>
<div class="wrap">
  <header class="hdr">
    <div>
      <h1>R1 Diagnostic Analysis Library</h1>
      <div class="meta"><span>Searchable archive of real-robot runs, motor tracking, and sim-to-real parity</span></div>
    </div>
    <div class="nav-links"><a class="btn" href="/">← Back to PoRobotTrain</a></div>
  </header>

  <section class="kpis">
    <div class="kpi"><span>Total Saved Runs</span><b>{len(records)}</b><small>{len(brains)} unique brains</small></div>
    <div class="kpi"><span>Clean Motion Runs</span><b>{clean_cnt}</b><small>of {len(records)} total</small></div>
    <div class="kpi"><span>Mean Motor RMS</span><b>{mean_rms}</b><small>across runs with telemetry</small></div>
    <div class="kpi"><span>Mean Sim-to-Real Shape</span><b>{mean_r}</b><small>correlation r</small></div>
  </section>

  <section class="panel">
    <h2>Historical Trend (Active Motor RMS &amp; Sim-to-Real Score)</h2>
    <div class="svg-box">{trend_svg}</div>
  </section>

  <section class="panel">
    <div class="tbl-tools">
      <h2 style="margin:0">Saved Runs</h2>
      <div style="display:flex;gap:8px;flex-wrap:wrap">
        <input id="q" class="input" type="search" placeholder="Search brain or note..." oninput="filterLib()">
        <select id="fb" class="input" onchange="filterLib()"><option value="">All brains</option>{brain_opts}</select>
        <select id="fs" class="input" onchange="filterLib()"><option value="">All stages</option>{stage_opts}</select>
      </div>
    </div>
    <div class="tbl-wrap">
      <table id="ltbl">
        <thead>
          <tr>
            <th>Time</th><th>Brain</th><th>Stage</th><th>Verdict</th><th>Motor RMS</th>
            <th>Clamps</th><th>Peak Torque</th><th>Shape r</th><th>Lag</th><th>Note</th><th>Files</th>
          </tr>
        </thead>
        <tbody>{"".join(rows_html)}</tbody>
      </table>
    </div>
  </section>
</div>
<script>
function filterLib() {{
  const q = document.getElementById('q').value.toLowerCase();
  const b = document.getElementById('fb').value;
  const s = document.getElementById('fs').value;
  document.querySelectorAll('#ltbl tbody tr').forEach(tr => {{
    const okQ = !q || tr.textContent.toLowerCase().includes(q);
    const okB = !b || tr.dataset.brain === b;
    const okS = !s || tr.dataset.stage === s;
    tr.style.display = (okQ && okB && okS) ? '' : 'none';
  }});
}}
</script>
</body>
</html>
"""
    out = report_dir / "index.html"
    out.write_text(html_doc, encoding="utf-8")
    return out


def rebuild_all(report_dir: Path = REPORT_DIR) -> tuple[int, Path]:
    """Generate ``<stem>.html`` for every ``*.json`` in ``report_dir`` and rebuild ``index.html``."""
    report_dir = Path(report_dir)
    report_dir.mkdir(parents=True, exist_ok=True)
    count = 0
    for jp in sorted(report_dir.glob("*.json")):
        try:
            summary = json.loads(jp.read_text(encoding="utf-8"))
        except (OSError, ValueError, json.JSONDecodeError):
            continue
        if not isinstance(summary, dict) or "stage" not in summary:
            continue
        summary.setdefault("summary_file", str(jp))
        real_p = Path(summary["real_log"]) if summary.get("real_log") else None
        sim_raw = (summary.get("sim_real_diff") or {}).get("sim_log")
        sim_p = Path(sim_raw) if sim_raw else None
        hp = jp.with_suffix(".html")
        hp.write_text(build_report_html(summary, real_p, sim_p), encoding="utf-8")
        count += 1
    idx = rebuild_library_index(report_dir)
    return count, idx


def main(argv: Optional[list[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Build offline HTML diagnostic reports and library index")
    ap.add_argument("--rebuild", action="store_true", help="Rebuild HTML for all existing logs/bringup/*.json files")
    ap.add_argument("--dir", type=Path, default=REPORT_DIR)
    a = ap.parse_args(argv)
    if a.rebuild:
        n, idx = rebuild_all(a.dir)
        print(f"rebuilt {n} HTML report(s); library index: {idx}")
    else:
        idx = rebuild_library_index(a.dir)
        print(f"library index: {idx}")
    return 0


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
