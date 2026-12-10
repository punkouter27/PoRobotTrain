"""Compare two trajectory logs (``TrajectoryLogger`` .npz or .csv): per-joint max / RMS
position error in degrees after resampling B onto A's time base.  Pass if max < tol
(default 5 deg).

    python -m robotcontrol.tools.sim_real_diff logs/sim.npz logs/real.npz [--tol-deg 5] [--key q]
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np


def load_log(path: str | Path, key: str = "q") -> Tuple[np.ndarray, np.ndarray, List[str]]:
    """Return ``(t, values(T, N), joint_names)``."""
    path = Path(path)
    if path.suffix == ".npz":
        d = np.load(path, allow_pickle=False)
        t = np.asarray(d["t"], dtype=np.float64)
        v = np.asarray(d[key], dtype=np.float64)
        names = [str(n) for n in d["joint_names"]] if "joint_names" in d else [f"j{i}" for i in range(v.shape[1])]
        return t, v, names
    if path.suffix == ".csv":
        with open(path, encoding="utf-8", newline="") as f:
            r = csv.reader(f)
            header = next(r)
            rows = [row for row in r]
        prefix = {"q": "q_", "dq": "dq_", "target_q": "target_"}.get(key, key + "_")
        cols = [i for i, h in enumerate(header) if h.startswith(prefix)]
        names = [header[i][len(prefix) :] for i in cols]
        arr = np.array([[float(x) for x in row] for row in rows]) if rows else np.zeros((0, len(header)))
        return arr[:, 0], arr[:, cols], names
    raise ValueError(f"unsupported log format {path.suffix}")


def compare(
    t_a: np.ndarray, a: np.ndarray, t_b: np.ndarray, b: np.ndarray, align_start: bool = True
) -> Dict[str, np.ndarray]:
    if a.shape[1] != b.shape[1]:
        raise ValueError(f"joint count mismatch {a.shape[1]} vs {b.shape[1]}")
    if align_start:
        t_a = t_a - t_a[0]
        t_b = t_b - t_b[0]
    t0, t1 = max(t_a[0], t_b[0]), min(t_a[-1], t_b[-1])
    mask = (t_a >= t0) & (t_a <= t1)
    if mask.sum() < 2:
        raise ValueError("logs do not overlap in time")
    ta = t_a[mask]
    aa = a[mask]
    bb = np.stack([np.interp(ta, t_b, b[:, j]) for j in range(b.shape[1])], axis=1)
    err = np.degrees(aa - bb)
    return {
        "t": ta,
        "err_deg": err,
        "max_deg": np.abs(err).max(axis=0),
        "rms_deg": np.sqrt(np.mean(err**2, axis=0)),
        "mean_deg": err.mean(axis=0),
        "overlap_s": np.float64(t1 - t0),
    }


def _best_lag_steps(sim_mat: np.ndarray, real_mat: np.ndarray, max_shift: int) -> Tuple[int, float]:
    """Find integer shift ``k`` in ``[-max_shift, +max_shift]`` minimizing RMS between ``sim[t]`` and ``real[t+k]``.
    Positive ``k`` means the real robot lags behind the virtual twin."""
    n = sim_mat.shape[0]
    best_k = 0
    best_rms = float(np.sqrt(np.mean((sim_mat - real_mat) ** 2)))
    if max_shift <= 0 or n < 6:
        return best_k, best_rms
    lim = min(max_shift, n // 3)
    for k in range(-lim, lim + 1):
        if k > 0:
            diff = sim_mat[:-k] - real_mat[k:]
        elif k < 0:
            diff = sim_mat[-k:] - real_mat[:k]
        else:
            diff = sim_mat - real_mat
        rms = float(np.sqrt(np.mean(diff**2)))
        if rms < best_rms - 1e-6:
            best_rms = rms
            best_k = k
    return best_k, best_rms


def fidelity_score(
    t_sim: np.ndarray,
    q_sim: np.ndarray,
    t_real: np.ndarray,
    q_real: np.ndarray,
    names: Optional[List[str]] = None,
    *,
    align_start: bool = True,
    max_replay_frames: int = 100,
) -> Dict[str, object]:
    """Compute a 0-100 motion fidelity score comparing a real R1 trajectory against its virtual twin.

    Returns overall score, letter grade, plain-English verdict, sub-scores (shape correlation, amplitude ratio,
    timing/phase lag, active/passive RMS), per-joint breakdown with diagnosed cause, and downsampled synchronized
    replay frames (in degrees) for the 3D twin scrubber.
    """
    if q_sim.shape[1] != q_real.shape[1]:
        raise ValueError(f"joint count mismatch {q_sim.shape[1]} vs {q_real.shape[1]}")
    n_joints = q_sim.shape[1]
    jnames = list(names) if names and len(names) == n_joints else [f"j{i}" for i in range(n_joints)]
    ts = t_sim - t_sim[0] if align_start else t_sim.copy()
    tr = t_real - t_real[0] if align_start else t_real.copy()
    t0, t1 = max(float(ts[0]), float(tr[0])), min(float(ts[-1]), float(tr[-1]))
    mask = (ts >= t0) & (ts <= t1)
    if int(mask.sum()) < 2:
        raise ValueError("logs do not overlap in time")
    ta = ts[mask]
    sim_deg = np.degrees(q_sim[mask])
    real_deg = np.degrees(np.stack([np.interp(ta, tr, q_real[:, j]) for j in range(n_joints)], axis=1))
    err_deg = sim_deg - real_deg

    dt = float(np.median(np.diff(ta))) if len(ta) > 1 else 0.02
    dt = dt if dt > 1e-4 else 0.02
    max_shift = max(1, int(round(0.60 / dt)))  # search +/- 600 ms

    sim_ranges = np.ptp(sim_deg, axis=0)
    real_ranges = np.ptp(real_deg, axis=0)
    max_errs = np.abs(err_deg).max(axis=0)
    rms_errs = np.sqrt(np.mean(err_deg**2, axis=0))
    biases = err_deg.mean(axis=0)

    active_idx = [j for j in range(n_joints) if float(sim_ranges[j]) >= 3.0]
    passive_idx = [j for j in range(n_joints) if j not in active_idx]

    def _corr_pair(x: np.ndarray, y: np.ndarray, fallback_rms: float) -> float:
        if float(np.std(x)) > 1e-4 and float(np.std(y)) > 1e-4:
            c = float(np.corrcoef(x, y)[0, 1])
            return c if np.isfinite(c) else 0.0
        return 1.0 if fallback_rms < 2.0 else 0.0

    def _shift_pair(x: np.ndarray, y: np.ndarray, k: int) -> Tuple[np.ndarray, np.ndarray]:
        if k > 0:
            return x[:-k], y[k:]
        if k < 0:
            return x[-k:], y[:k]
        return x, y

    joint_rows = []
    for j in range(n_joints):
        s = sim_deg[:, j]
        r = real_deg[:, j]
        is_active = j in active_idx
        j_lag_k, j_lag_rms = (
            _best_lag_steps(s[:, None], r[:, None], max_shift) if is_active else (0, float(rms_errs[j]))
        )
        j_lag_ms = round(j_lag_k * dt * 1000.0, 1)
        sa, ra = _shift_pair(s, r, j_lag_k)
        corr = _corr_pair(sa, ra, j_lag_rms)

        max_e = float(max_errs[j])
        rms_e = float(rms_errs[j])
        bias_e = float(biases[j])
        sr = float(sim_ranges[j])
        rr = float(real_ranges[j])

        if max_e < 5.0 and rms_e < 2.5:
            cause = "good"
        elif abs(bias_e) >= 0.65 * rms_e and abs(bias_e) >= 2.0:
            cause = "static offset"
        elif is_active and j_lag_rms < 0.72 * rms_e and abs(j_lag_ms) >= 25.0:
            cause = "phase lag"
        elif is_active and sr > 1e-3 and rr < 0.80 * sr:
            cause = "undershoot"
        elif is_active and sr > 1e-3 and rr > 1.25 * sr:
            cause = "overshoot"
        else:
            cause = "tracking error"

        joint_rows.append(
            {
                "name": jnames[j],
                "active": is_active,
                "max_deg": round(max_e, 2),
                "rms_deg": round(rms_e, 2),
                "bias_deg": round(bias_e, 2),
                "sim_range_deg": round(sr, 2),
                "real_range_deg": round(rr, 2),
                "corr": round(corr, 3),
                "lag_ms": j_lag_ms,
                "lag_rms_deg": round(j_lag_rms, 2),
                "cause": cause,
            }
        )

    overall_rms = float(np.sqrt(np.mean(err_deg**2)))
    overall_max = float(max_errs.max())

    if active_idx:
        weights = np.array([float(sim_ranges[j]) for j in active_idx], dtype=np.float64)
        w_sum = float(weights.sum())
        lag_k, lag_adj_rms = _best_lag_steps(sim_deg[:, active_idx], real_deg[:, active_idx], max_shift)
        lag_ms = round(lag_k * dt * 1000.0, 1)
        shape_corr = float(
            sum(
                _corr_pair(*_shift_pair(sim_deg[:, j], real_deg[:, j], lag_k), float(rms_errs[j]))
                * float(sim_ranges[j])
                for j in active_idx
            )
            / w_sum
        )
        amp_ratio = float(
            sum((float(real_ranges[j]) / max(1e-3, float(sim_ranges[j]))) * float(sim_ranges[j]) for j in active_idx)
            / w_sum
        )
        active_rms = float(np.sqrt(np.mean(err_deg[:, active_idx] ** 2)))
        passive_rms = float(np.sqrt(np.mean(err_deg[:, passive_idx] ** 2))) if passive_idx else active_rms

        shape_score = int(round(100.0 * max(0.0, min(1.0, shape_corr))))
        amp_score = int(round(100.0 * float(np.exp(-2.2 * abs(1.0 - amp_ratio)))))
        timing_score = int(round(100.0 * float(np.exp(-abs(lag_ms) / 360.0))))
        active_rms_score = int(round(100.0 * float(np.exp(-lag_adj_rms / 10.0))))
        passive_score = int(round(100.0 * float(np.exp(-passive_rms / 8.0))))
        score = int(
            round(
                0.35 * active_rms_score
                + 0.25 * shape_score
                + 0.20 * amp_score
                + 0.10 * timing_score
                + 0.10 * passive_score
            )
        )
    else:
        shape_corr = 1.0
        amp_ratio = 1.0
        lag_ms = 0.0
        active_rms = overall_rms
        lag_adj_rms = overall_rms
        passive_rms = overall_rms
        shape_score = 100
        amp_score = 100
        timing_score = 100
        active_rms_score = int(round(100.0 * float(np.exp(-overall_rms / 10.0))))
        passive_score = active_rms_score
        score = active_rms_score

    grade = "A" if score >= 90 else "B" if score >= 80 else "C" if score >= 70 else "D" if score >= 60 else "F"

    if score >= 90 and abs(lag_ms) < 50.0:
        verdict = "Excellent match — physical motion closely reproduces the virtual behaviour."
    elif active_idx and shape_corr >= 0.80 and lag_adj_rms < 0.75 * active_rms and abs(lag_ms) >= 30.0:
        verdict = (
            f"Strong motion shape (r={shape_corr:.2f}, {amp_ratio * 100:.0f}% amplitude) — "
            f"shifted by ~{abs(lag_ms):.0f} ms timing lag (lag-adjusted RMS {lag_adj_rms:.1f}°)."
        )
    elif score >= 80:
        verdict = "Strong match — behaviour shape and amplitude are true to virtual with minor tracking error."
    elif active_idx and shape_corr >= 0.80 and amp_ratio < 0.82:
        verdict = f"Good motion shape (r={shape_corr:.2f}), but real robot reaches ~{amp_ratio * 100:.0f}% of virtual amplitude."
    elif active_idx and shape_corr >= 0.75:
        verdict = "Recognisable behaviour shape, with noticeable per-joint tracking gaps."
    else:
        verdict = "Significant sim-to-real mismatch — inspect worst joints and calibrate before advancing."

    top_joints = sorted(joint_rows, key=lambda r: (r["rms_deg"], r["max_deg"]), reverse=True)[:8]

    replay = None
    if max_replay_frames > 0 and len(ta) >= 2:
        step_idx = np.unique(np.linspace(0, len(ta) - 1, min(max_replay_frames, len(ta)), dtype=int))
        replay = {
            "t": [round(float(ta[i]), 2) for i in step_idx],
            "sim_q_deg": [[round(float(v), 1) for v in sim_deg[i]] for i in step_idx],
            "real_q_deg": [[round(float(v), 1) for v in real_deg[i]] for i in step_idx],
        }

    return {
        "score": score,
        "grade": grade,
        "verdict": verdict,
        "shape_corr": round(shape_corr, 3),
        "shape_score": shape_score,
        "amplitude_ratio": round(amp_ratio, 3),
        "amplitude_score": amp_score,
        "lag_ms": lag_ms,
        "timing_score": timing_score,
        "active_rms_deg": round(active_rms, 2),
        "lag_adjusted_rms_deg": round(lag_adj_rms, 2),
        "passive_rms_deg": round(passive_rms, 2),
        "overall_rms_deg": round(overall_rms, 2),
        "overall_max_deg": round(overall_max, 2),
        "active_joint_count": len(active_idx),
        "overlap_s": round(float(t1 - t0), 2),
        "top_joints": top_joints,
        "replay": replay,
    }


def format_table(names: List[str], res: Dict[str, np.ndarray], tol_deg: float) -> str:
    lines = [f"{'joint':30s} {'max[deg]':>9s} {'rms[deg]':>9s} {'bias[deg]':>10s}  status"]
    for i, n in enumerate(names):
        ok = res["max_deg"][i] < tol_deg
        lines.append(
            f"{n:30s} {res['max_deg'][i]:9.3f} {res['rms_deg'][i]:9.3f} {res['mean_deg'][i]:10.3f}  {'ok' if ok else 'FAIL'}"
        )
    lines.append(
        f"{'OVERALL':30s} {res['max_deg'].max():9.3f} {np.sqrt(np.mean(res['rms_deg'] ** 2)):9.3f} "
        f"{'':10s}  overlap {float(res['overlap_s']):.2f}s"
    )
    return "\n".join(lines)


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("log_a", type=Path)
    ap.add_argument("log_b", type=Path)
    ap.add_argument("--tol-deg", type=float, default=5.0)
    ap.add_argument("--key", default="q", help="array to compare: q | dq | target_q")
    ap.add_argument("--no-align", action="store_true", help="do not shift both logs to start at t=0")
    args = ap.parse_args(argv)
    t_a, a, names = load_log(args.log_a, args.key)
    t_b, b, _ = load_log(args.log_b, args.key)
    res = compare(t_a, a, t_b, b, align_start=not args.no_align)
    print(format_table(names, res, args.tol_deg))
    worst = int(np.argmax(res["max_deg"]))
    passed = res["max_deg"].max() < args.tol_deg
    print(
        f"{'PASS' if passed else 'FAIL'}: max error {res['max_deg'].max():.3f} deg on {names[worst]} (tol {args.tol_deg} deg)"
    )
    return 0 if passed else 1


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
