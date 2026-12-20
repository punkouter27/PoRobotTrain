"""After a bring-up stage on the R1: the automatic sim_real_diff, the recorded outcome and one result summary file.

    python -m robotcontrol.tools.bringup_report <brain_dir> <stage> --real logs/unite_runs/<real>.npz --pass|--fail
    python -m robotcontrol.tools.bringup_report <brain_dir> <stage> --real <log> --no-record     # diff + summary only

On the laptop, once the stage's telemetry log is back from the robot (``scp`` it into ``logs/unite_runs``):

1. **sim_real_diff** - the same brain, stage, command and duration rehearsed on the twin (``unite_runner`` with
   ``--target sim``, the stage's scene: the stand, the gantry posture or lying supine), then ``robot_gate diff``:
   < 5 deg on every joint over >= 500 ticks is the gate's evidence for the next stage.
2. **Record** - ``robot_gate stage <brain> <stage> --pass|--fail`` (a safety trip in the log is always a fail).
3. **Summary** - ``logs/bringup/<sha16>_<stage>_<time>.json`` and ``.md``: brain, posture, stage, outcome, the diff
   table's worst joints, the gate's next stage, and the R51 command that turns this repo's calibration into
   PoPunkouterSoftware's ``creatures/unitree_r1_a5/measured.json``:

       uv run PoPunkouterSoftware/unite/tools/build_creatures.py \\
           --measured-from PoRobotTrain/RobotControl/configs/sim_calibration.yaml --robot-log <real log> unitree_r1_a5

   (run in PoPunkouterSoftware; review measured.json before rebuilding: every brain of the creature retrains, R17).
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path
from typing import List, Optional

import numpy as np

from .. import LOGS_DIR, PROJECT_ROOT
from ..utils import sha256_file
from . import bringup_html as BH
from . import robot_gate as G

REPORT_DIR = LOGS_DIR / "bringup"
CREATURE = "unitree_r1_a5"


def measured_command(real_log: Optional[Path]) -> str:
    """The R51 conversion, run from the folder that holds both repos (PoPunkouterSoftware reads this repo's yaml)."""
    cal = "PoRobotTrain/RobotControl/configs/sim_calibration.yaml"
    log = str(real_log) if real_log else "<robot log the calibration was fitted on>"
    return (
        "uv run PoPunkouterSoftware/unite/tools/build_creatures.py "
        f'--measured-from {cal} --robot-log "{log}" {CREATURE}'
    )


def log_tripped(real_log: Path) -> bool:
    """A safety trip anywhere in a PolicyRunner log (flags bit 1)."""
    try:
        d = np.load(real_log, allow_pickle=False)
        return bool(np.any(np.asarray(d["flags"]).astype(np.int64) & 1)) if "flags" in d else False
    except (OSError, ValueError):
        return False


def motor_tracking(real_log: Path) -> Optional[dict]:
    """On-robot motor tracking summary (q vs target_q, guard ticks, peak torque) independent of sim."""
    try:
        d = np.load(real_log, allow_pickle=False)
    except (OSError, ValueError):
        return None
    if not all(k in d for k in ("q", "target_q", "joint_names")):
        return None
    q_deg = np.degrees(np.asarray(d["q"], dtype=np.float64))
    tgt_deg = np.degrees(np.asarray(d["target_q"], dtype=np.float64))
    names = [str(n) for n in d["joint_names"]]
    if q_deg.ndim != 2 or q_deg.shape != tgt_deg.shape or q_deg.shape[0] == 0:
        return None
    t = np.asarray(d["t"], dtype=np.float64) if "t" in d else np.arange(q_deg.shape[0]) * 0.02
    ticks = int(q_deg.shape[0])
    duration_s = round(float(t[-1] - t[0]), 2) if len(t) > 1 else 0.0
    guard_ticks = int(np.sum(np.asarray(d["flags"]).astype(np.int64) != 0)) if "flags" in d else 0
    guard_pct = round(100.0 * guard_ticks / max(1, ticks), 1)
    err = q_deg - tgt_deg
    q_span = q_deg.max(axis=0) - q_deg.min(axis=0)
    tgt_span = tgt_deg.max(axis=0) - tgt_deg.min(axis=0)
    active_mask = (q_span >= 5.0) | (tgt_span >= 5.0)
    if np.any(active_mask):
        active_rms = float(np.sqrt(np.mean(err[:, active_mask] ** 2)))
    else:
        active_rms = float(np.sqrt(np.mean(err**2)))
    passive_rms = float(np.sqrt(np.mean(err[:, ~active_mask] ** 2))) if np.any(~active_mask) else 0.0
    per_rms = np.sqrt(np.mean(err**2, axis=0))
    per_max = np.max(np.abs(err), axis=0)
    worst_i = int(np.argmax(per_max))
    tau_abs = np.abs(np.asarray(d["tau"], dtype=np.float64)) if "tau" in d else None
    peak_tau = float(np.max(tau_abs)) if tau_abs is not None and tau_abs.size else None
    peak_tau_joint = names[int(np.argmax(np.max(tau_abs, axis=0)))] if tau_abs is not None and tau_abs.size else None
    order = sorted(range(len(names)), key=lambda i: (not bool(active_mask[i]), -float(per_rms[i])))
    joints = []
    for i in order[:6]:
        joints.append(
            {
                "name": names[i],
                "active": bool(active_mask[i]),
                "real_min_deg": round(float(q_deg[:, i].min()), 1),
                "real_max_deg": round(float(q_deg[:, i].max()), 1),
                "target_min_deg": round(float(tgt_deg[:, i].min()), 1),
                "target_max_deg": round(float(tgt_deg[:, i].max()), 1),
                "track_rms_deg": round(float(per_rms[i]), 2),
                "track_max_deg": round(float(per_max[i]), 2),
                "peak_tau_nm": round(float(np.max(tau_abs[:, i])), 2) if tau_abs is not None else None,
            }
        )
    if log_tripped(real_log):
        verdict = "Safety trip recorded"
    elif active_rms <= 10.0 and guard_pct <= 25.0:
        verdict = "Motors tracked policy cleanly"
    else:
        verdict = "Noticeable motor lag/offset — review active joints & calibration"
    return {
        "ticks": ticks,
        "duration_s": duration_s,
        "guard_ticks": guard_ticks,
        "guard_pct": guard_pct,
        "active_rms_deg": round(active_rms, 2),
        "passive_rms_deg": round(passive_rms, 2),
        "max_track_err_deg": round(float(per_max[worst_i]), 2),
        "worst_track_joint": names[worst_i],
        "peak_torque_nm": round(peak_tau, 2) if peak_tau is not None else None,
        "peak_torque_joint": peak_tau_joint,
        "verdict": verdict,
        "joints": joints,
    }


def log_refusal(real_log: Path, policy_sha256: str, stage: str) -> Optional[str]:
    """Why this log is not evidence for this brain and stage, from what the runner wrote into it (``meta_*``); None
    when it matches. A log from before the runner recorded this has no ``meta_policy_sha256`` and is accepted."""
    try:
        d = np.load(real_log, allow_pickle=False)
    except (OSError, ValueError) as e:
        return f"cannot read {real_log.name}: {e}"
    sha = str(d["meta_policy_sha256"]) if "meta_policy_sha256" in d else None
    if sha and sha != policy_sha256:
        return f"{real_log.name} is a run of another brain ({sha[:16]}), not this one ({policy_sha256[:16]})"
    log_stage = str(d["meta_stage"]) if "meta_stage" in d else None
    if log_stage and log_stage != stage:
        return f"{real_log.name} is a {log_stage} run, not a {stage} run"
    kind = str(d["meta_run_kind"]) if "meta_run_kind" in d else ""
    if kind.endswith(("-observe", "-dryrun")):
        return f"{real_log.name} is a watch-only run: nothing moved, so it proves nothing about the stage"
    return None


def rehearse(brain_dir: Path, stage: str, real_log: Path, out_dir: Path) -> Path:
    """The same brain, stage, command and duration on the twin: returns the sim log."""
    from ..unite_runner import build_runner

    d = np.load(real_log, allow_pickle=False)
    t = np.asarray(d["t"], dtype=np.float64)
    duration = float(t[-1] - t[0]) + 0.02 if len(t) else 5.0
    cmd = np.asarray(d["command"][0], dtype=np.float64) if "command" in d and len(d["command"]) else np.zeros(3)
    if cmd.shape != (3,):
        cmd = np.zeros(3)
    itf, runner, stem = build_runner(Path(brain_dir), stage, "sim", command=cmd, realtime=False, log_dir=out_dir)
    runner.status_hz = 0.0
    with itf:
        runner.run(duration_s=duration)
    return out_dir / f"{stem}.npz"


def report(
    brain_dir: Path,
    stage: str,
    real_log: Path,
    outcome: Optional[str] = None,
    note: str = "",
    out_dir: Path = REPORT_DIR,
    sim_log: Optional[Path] = None,
) -> dict:
    """Diff, record (``outcome`` pass | fail | None) and write the summary; returns it."""
    brain_dir, real_log = Path(brain_dir), Path(real_log)
    f = G._files(brain_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    refusal = log_refusal(real_log, sha256_file(f["onnx"]), stage)
    if refusal:
        raise SystemExit(f"bringup_report: {refusal}")
    tripped = log_tripped(real_log)
    mt = motor_tracking(real_log)
    diff, diff_error, fidelity = None, None, None
    try:
        sim_log = sim_log or rehearse(brain_dir, stage, real_log, out_dir / "twin")
        diff = G.record_diff(brain_dir, sim_log, real_log)
        diff["ok"] = G.sim_real_check({"sim_real_diff": diff})["ok"]
        from . import sim_real_diff as SRD

        ts, qs, names = SRD.load_log(sim_log, "q")
        tr, qr, _ = SRD.load_log(real_log, "q")
        fidelity = SRD.fidelity_score(ts, qs, tr, qr, names)
    except (SystemExit, ValueError, KeyError, OSError) as e:
        diff_error = str(e)
    if tripped and outcome == "pass":
        outcome = "fail"
        note = (note + "; " if note else "") + "safety trip in the log: recorded as a fail"
    recorded, record_error = None, None
    if outcome in ("pass", "fail"):
        try:
            st = G.record_stage(brain_dir, stage, passed=outcome == "pass", log=real_log, note=note)
            recorded = outcome
        except SystemExit as e:
            st, record_error = None, str(e)
    else:
        st = None
    try:
        st = st or G.status(brain_dir)
    except SystemExit as e:
        st = {"next_stage": None, "error": str(e)}
    sha = sha256_file(f["onnx"])
    summary = {
        "brain": str(brain_dir),
        "policy_sha256": sha,
        "posture": st.get("posture"),
        "stage": stage,
        "real_log": str(real_log),
        "tripped": tripped,
        "outcome": recorded,
        "record_error": record_error,
        "note": note,
        "sim_real_diff": diff,
        "sim_real_diff_error": diff_error,
        "fidelity": fidelity,
        "motor_tracking": mt,
        "next_stage": st.get("next_stage"),
        "measured_json_command": measured_command(real_log),
        "written_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
    }
    stem = f"{sha[:16]}_{stage}_{time.strftime('%Y%m%d_%H%M%S')}"
    jp = out_dir / f"{stem}.json"
    hp = jp.with_suffix(".html")
    summary["html_name"] = hp.name
    jp.write_text(json.dumps(summary, indent=1) + "\n", encoding="utf-8")
    md = [
        f"# Bring-up {stage}: {recorded or 'not recorded'}",
        "",
        f"- brain: `{brain_dir}` (sha256 `{sha[:16]}`, posture {summary['posture']})",
        f"- robot log: `{real_log}`" + (" - **safety trip**" if tripped else ""),
        "- sim_real_diff: "
        + (
            f"max {diff['max_deg']:.2f} deg ({diff['worst_joint']}), {diff['ticks']} ticks - "
            + ("within the gate" if diff["ok"] else "**outside the gate** (< 5 deg, >= 500 ticks)")
            if diff
            else f"not computed ({diff_error})"
        ),
        f"- next stage: {summary['next_stage'] or 'none'}",
        "",
        "Turn the calibration into PoPunkouterSoftware's measured.json (R51), from the folder above both repos:",
        "",
        "```",
        summary["measured_json_command"],
        "```",
    ]
    if mt:
        md += [
            "",
            "## On-robot motor tracking",
            "",
            f"- verdict: **{mt['verdict']}**",
            f"- active RMS: {mt['active_rms_deg']:.2f} deg · idle RMS: {mt['passive_rms_deg']:.2f} deg · guard ticks: {mt['guard_ticks']} ({mt['guard_pct']}%)",
            *(
                [f"- peak torque: {mt['peak_torque_nm']:.2f} Nm ({mt['peak_torque_joint']})"]
                if mt.get("peak_torque_nm") is not None
                else []
            ),
            *[
                f"- `{j['name']}`: real [{j['real_min_deg']:+.1f}, {j['real_max_deg']:+.1f}]° vs target [{j['target_min_deg']:+.1f}, {j['target_max_deg']:+.1f}]° · RMS {j['track_rms_deg']:.2f}°"
                for j in mt["joints"][:5]
            ],
        ]
    jp.with_suffix(".md").write_text("\n".join(md) + "\n", encoding="utf-8")
    summary["summary_file"] = str(jp)
    summary["html_file"] = str(hp)
    hp.write_text(BH.build_report_html(summary, real_log, sim_log), encoding="utf-8")
    lib_path = BH.rebuild_library_index(out_dir)
    try:
        summary["summary_file_rel"] = str(jp.relative_to(PROJECT_ROOT))
        summary["html_file_rel"] = str(hp.relative_to(PROJECT_ROOT))
        summary["library_file_rel"] = str(lib_path.relative_to(PROJECT_ROOT))
    except ValueError:
        pass
    return summary


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="sim_real_diff + record + summary after a bring-up stage on the R1")
    ap.add_argument("brain_dir", type=Path)
    ap.add_argument("stage", choices=G.STAGES)
    ap.add_argument("--real", type=Path, required=True, help="the stage's telemetry log from the robot (.npz)")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--pass", dest="passed", action="store_true")
    g.add_argument("--fail", dest="failed", action="store_true")
    g.add_argument("--no-record", action="store_true")
    ap.add_argument("--note", default="")
    a = ap.parse_args(argv)
    outcome = "pass" if a.passed else ("fail" if a.failed else None)
    s = report(a.brain_dir, a.stage, a.real, outcome, a.note)
    print(json.dumps(s, indent=1))
    return 0 if (s["sim_real_diff"] or {}).get("ok") else 1


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
