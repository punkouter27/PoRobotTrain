"""Lying-flat leg tests on the R1: small, slow, one-joint-at-a-time sweeps with the robot flat on its back.

    python -m robotcontrol.tools.supine_tests plan                              # the tests and their limits (no motion)
    python -m robotcontrol.tools.supine_tests run --target sim                  # every test on the supine twin (no robot)
    python -m robotcontrol.tools.supine_tests run --target sim --joints left_knee_joint
    ./run.sh robotcontrol.tools.supine_tests run --target real                  # ON THE ROBOT'S JETSON, robot lying flat
    python -m robotcontrol.tools.supine_tests replay logs/supine/<log>.npz      # the logged commands on the supine twin
    python -m robotcontrol.tools.supine_tests diff logs/supine/<log>.npz [--brain <dir>]   # lying-flat sim_real_diff
    python -m robotcontrol.tools.calibrate_sim fit-supine logs/supine/<log>.npz --write    # fit the swept leg joint

Why these tests: so far the twin was fitted on the head only (head_yaw). The legs' armature, damping and friction
decide whether a brain that works on the twin works on the robot, and a robot lying on its back is the one situation
where a leg can move with nothing able to fall over. Each test powers ONE leg joint through a small sine sweep around
the angle it is lying at; every other joint holds its starting angle at low gain. The log (``TrajectoryLogger`` .npz
plus a ``.json`` sidecar describing the test) is what ``calibrate_sim fit-supine`` replays on the twin's supine start
(``configs.postures``: the standing keyframe turned onto its back, dropped and settled, as postures.json describes).

Limits (all only ever tighten ``SafetyGuard``): kp x0.5 of the joint map (kd x sqrt 0.5) on every joint, amplitude <= 10 deg
(clamped inside the soft limits), 0.2 Hz (peak speed 2 pi f A <= 0.22 rad/s), slew cap 0.5 rad/s on every joint,
torque cap 30 % of each joint's effort, the tilt trip measured from the lying pose's up axis (25 deg: rolled or sat
up -> damp), tracking abort when the swept joint's error grows 8 deg past its settled hold error for 0.5 s (blocked or
wrong way; at low gain a lying leg sags a few degrees under its own weight, which is the settled error), 2 s still
before and after, smooth 2 s ramps in and out. Docs: docs/unite_r1_robot_path.md,
"Lying-flat tests".
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import signal
import threading
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import List, Optional, Sequence

import numpy as np

from .. import LOGS_DIR
from ..configs.joint_map import JointMap
from ..execution.policy_runner import TrajectoryLogger
from ..execution.safety_guard import SafetyConfig, SafetyGuard, posture_tilt_deg

log = logging.getLogger("robotcontrol.supine_tests")

LOG_DIR = LOGS_DIR / "supine"
DT = 0.02  # 50 Hz, the policy rate
SWEEP_KP, HOLD_KP = 0.5, 0.5  # x joint-map kp: the swept joint, every other joint
FREQ_HZ = 0.2
CYCLES = 3
RAMP_S = 2.0
STILL_S = 2.0  # held still before and after the sweep: the legs settle at the low gain (the fit reads it too)
MAX_AMP_DEG = 10.0
SLEW_CAP = 0.5  # rad/s, every joint
EFFORT_FRAC = 0.3
MAX_TILT_DEG = 25.0
LYING_START_MAX_DEG = 15.0  # the real robot must be this close to flat on its back before anything moves
TRACK_ABORT_DEG, TRACK_ABORT_S = 8.0, 0.5
SUPINE_UP_BODY = (1.0, 0.0, 0.0)  # lying on the back: the pelvis x axis (chest) points up
SHUTDOWN_DAMPING_S = 0.5  # real robot: repeat damping on abort so one lost message cannot leave joints stiff
CONFIRM = "supine"

# (joint, amplitude deg, why) - both legs, hips first; the waist and arms stay held
LEG_SWEEPS = [
    (f"{side}_{j}", amp, why)
    for side in ("left", "right")
    for j, amp, why in (
        ("hip_pitch_joint", 8.0, "lifts the straight leg a little off the floor: hip pitch armature and friction"),
        ("hip_roll_joint", 5.0, "slides the leg sideways on the floor: hip roll friction"),
        ("hip_yaw_joint", 6.0, "turns the toes in and out: hip yaw, light load"),
        ("knee_joint", 8.0, "bends the knee a little: knee damping, the heel stays on the floor"),
        ("ankle_pitch_joint", 8.0, "points the foot: ankle pitch (parallel linkage) friction"),
        ("ankle_roll_joint", 5.0, "tilts the foot: ankle roll, smallest load"),
    )
]


@dataclass(frozen=True)
class SweepTest:
    joint: str
    amplitude_deg: float
    freq_hz: float = FREQ_HZ
    cycles: int = CYCLES
    why: str = ""

    @property
    def duration_s(self) -> float:
        return 2 * STILL_S + self.cycles / self.freq_hz

    @property
    def peak_speed_rad_s(self) -> float:
        return 2.0 * math.pi * self.freq_hz * math.radians(self.amplitude_deg)


def plan(joints: Optional[Sequence[str]] = None) -> List[SweepTest]:
    want = set(joints or [])
    tests = [SweepTest(j, min(a, MAX_AMP_DEG), why=w) for j, a, w in LEG_SWEEPS if not want or j in want]
    unknown = want - {t.joint for t in tests}
    if unknown:
        raise SystemExit(f"supine_tests: no lying-flat test for {', '.join(sorted(unknown))}; legs only")
    return tests


def envelope(t: float, test: SweepTest) -> float:
    """0 while still, smooth 0 -> 1 over RAMP_S, 1, smooth 1 -> 0 over the last RAMP_S of the sweep, 0 after."""
    sweep = test.cycles / test.freq_hz
    u = t - STILL_S
    if u <= 0.0 or u >= sweep:
        return 0.0
    x = min(u / RAMP_S, (sweep - u) / RAMP_S, 1.0)
    return x * x * (3.0 - 2.0 * x)


def sweep_target(t: float, q0: float, test: SweepTest, lo: float, hi: float) -> float:
    a = math.radians(test.amplitude_deg) * envelope(t, test)
    return min(max(q0 + a * math.sin(2.0 * math.pi * test.freq_hz * (t - STILL_S)), lo), hi)


def safety(jm: JointMap) -> SafetyGuard:
    return SafetyGuard(
        jm,
        SafetyConfig(
            max_tilt_deg=MAX_TILT_DEG,
            up_axis_body=SUPINE_UP_BODY,
            max_slew=np.full(jm.num_joints, SLEW_CAP),
            effort_frac=EFFORT_FRAC,
        ),
    )


def gains(jm: JointMap, idx: int):
    kp = jm.kp * HOLD_KP
    kd = jm.kd * math.sqrt(HOLD_KP)
    kp[idx] = jm.kp[idx] * SWEEP_KP
    kd[idx] = jm.kd[idx] * math.sqrt(SWEEP_KP)
    return kp, kd


def make_interface(target: str, jm: JointMap, dry_run: bool = False, iface: Optional[str] = None, realistic=True):
    if target == "sim":
        from ..interfaces.mujoco_interface import MujocoInterface

        return MujocoInterface(jm, scene="supine", policy_dt=DT, realistic=realistic)
    if target == "real":
        from ..interfaces.unitree_interface import UnitreeSDK2Interface, detect_robot_iface

        if not dry_run and iface is None:
            iface = detect_robot_iface()
            if iface is None:
                raise RuntimeError("no interface with a 192.168.123.x address; pass --iface explicitly")
        return UnitreeSDK2Interface(jm, network_interface=iface, dry_run=dry_run)
    raise ValueError(f"target must be sim or real, got {target!r}")


def lying_check(state) -> Optional[str]:
    """Refuse to start unless the robot lies flat on its back (from the IMU)."""
    tilt = posture_tilt_deg(state.imu_quat, SUPINE_UP_BODY)
    if tilt > LYING_START_MAX_DEG:
        return (
            f"the robot is not lying flat on its back: its chest is {tilt:.0f} deg away from straight up "
            f"(need <= {LYING_START_MAX_DEG:g}); lay it flat on a mat, legs straight, then try again"
        )
    return None


def run_test(
    itf, test: SweepTest, jm: JointMap, log_dir: Path, target: str, realtime: bool, stop=None, emit: bool = False
) -> dict:
    """One sweep on a connected interface; writes ``<stem>.npz`` (+ .csv) and ``<stem>.json``."""
    idx = jm.index_of(test.joint)
    soft_lo, soft_hi = jm.soft_limits()
    guard = safety(jm)
    kp, kd = gains(jm, idx)
    s0 = itf.get_low_state()
    q_hold = np.asarray(s0.q, dtype=np.float64).copy()
    stem = f"supine_{test.joint.replace('_joint', '')}_{target}_{time.strftime('%Y%m%d_%H%M%S')}"
    logger = TrajectoryLogger(log_dir, stem, joint_names=list(jm.names))
    steps = int(round(test.duration_s / DT))
    err_since, abort, t0 = None, None, time.perf_counter()
    peak_err, base_err, base = 0.0, 0.0, []
    for k in range(steps):
        if stop is not None and stop.is_set():
            abort = "stopped by the operator"
            break
        t = k * DT
        s = itf.get_low_state()
        want = q_hold.copy()
        want[idx] = sweep_target(t, q_hold[idx], test, soft_lo[idx], soft_hi[idx])
        age = getattr(itf, "state_age_s", None)
        safe, rep = guard.apply(want, s, kp, kd, t=t, state_age_s=None if age is None else float(age))
        itf.send_low_cmd(safe, rep.kp, rep.kd)
        itf.tick()
        logger.add(t, s, safe, np.zeros(0), np.zeros(0), None, rep.kp, rep.kd, rep)
        if emit and k % 10 == 0:  # 5 Hz for the behaviour service's live panels
            pkt = {
                "t": round(t, 2),
                "phase": "supine",
                "behaviour": "supine_tests",
                "primary_joint": test.joint,
                "target_deg": round(math.degrees(float(safe[idx])), 2),
                "actual_deg": round(math.degrees(float(s.q[idx])), 2),
                "q_deg": [round(math.degrees(float(v)), 1) for v in s.q],
                "tilt_deg": round(rep.tilt_deg, 1),
            }
            print("@telemetry " + json.dumps(pkt, separators=(",", ":")), flush=True)
        signed = float(safe[idx] - s.q[idx])
        if STILL_S - 0.5 <= t < STILL_S:  # the settled hold error at low gain (a lying leg sags a little)
            base.append(signed)
            base_err = float(np.mean(base))
        err = abs(signed - base_err) if t >= STILL_S else 0.0
        peak_err = max(peak_err, math.degrees(err))
        if rep.tripped:
            abort = f"safety trip: {rep.trip_reason}"
            break
        if err > math.radians(TRACK_ABORT_DEG):
            err_since = t if err_since is None else err_since
            if t - err_since > TRACK_ABORT_S:
                abort = f"{test.joint} tracking error {math.degrees(err):.1f} deg for > {TRACK_ABORT_S} s (blocked?)"
                break
        else:
            err_since = None
        if realtime:
            slack = t0 + (k + 1) * DT - time.perf_counter()
            if slack > 0:
                time.sleep(slack)
    if abort and target == "real":
        t_end = time.monotonic() + SHUTDOWN_DAMPING_S
        sent = 0
        while sent < 3 or time.monotonic() < t_end:
            itf.send_damping()
            sent += 1
            time.sleep(0.004)
    files = logger.save()
    meta = {
        "kind": "supine_sweep",
        "posture": "supine",
        "target": target,
        **asdict(test),
        "duration_s": test.duration_s,
        "still_s": STILL_S,
        "ramp_s": RAMP_S,
        "dt": DT,
        "sweep_kp_scale": SWEEP_KP,
        "hold_kp_scale": HOLD_KP,
        "slew_cap_rad_s": SLEW_CAP,
        "effort_frac": EFFORT_FRAC,
        "start_q": [round(float(v), 6) for v in q_hold],
        "aborted": abort,
        "peak_track_err_deg": round(peak_err, 3),
        "settled_hold_err_deg": round(math.degrees(base_err), 3),
        "log": str(files.get("npz")) if files.get("npz") else None,
        "recorded_at": time.strftime("%Y-%m-%dT%H:%M:%S"),
    }
    if files.get("npz"):
        files["npz"].with_suffix(".json").write_text(json.dumps(meta, indent=1) + "\n", encoding="utf-8")
    return meta


def run_all(
    target: str = "sim",
    joints: Optional[Sequence[str]] = None,
    log_dir: Path = LOG_DIR,
    dry_run: bool = False,
    iface: Optional[str] = None,
    yes: bool = False,
    realtime: Optional[bool] = None,
    stop=None,
    progress=None,
    emit: bool = False,
) -> dict:
    """Every planned test in order on one connected interface. sim (and real --dry-run) move no motor."""
    jm = JointMap.load()
    tests = plan(joints)
    moves_robot = target == "real" and not dry_run
    realtime = moves_robot if realtime is None else realtime
    itf = make_interface(target, jm, dry_run=dry_run, iface=iface)
    results = []
    with itf:
        if target == "real" and not dry_run:
            why = lying_check(itf.get_low_state())
            if why:
                return {"ok": False, "error": why, "tests": []}
            if not yes:
                print(f"REAL ROBOT lying flat: {len(tests)} one-joint sweeps, <= {MAX_AMP_DEG:g} deg, {FREQ_HZ} Hz.")
                print("Robot flat on its back on a mat, area clear, remote in hand (L2 + B = damp).")
                if input(f"Type '{CONFIRM}' to start: ").strip() != CONFIRM:
                    return {"ok": False, "error": "not started", "tests": []}
        for i, test in enumerate(tests):
            if progress is not None:
                progress(i, len(tests), test.joint)
            if emit:
                print(f"@progress {i}/{len(tests)}", flush=True)
            if target == "sim":
                itf.reset()  # every test from the settled lying start, like the robot lying still between tests
            meta = run_test(
                itf, test, jm, Path(log_dir), target + ("_dryrun" if dry_run else ""), realtime, stop, emit=emit
            )
            results.append(meta)
            log.info("%s: %s", test.joint, meta["aborted"] or f"done ({meta['log']})")
            if meta["aborted"]:
                break
    ok = all(not r["aborted"] for r in results) and len(results) == len(tests)
    return {"ok": ok, "target": target, "dry_run": dry_run, "tests": results}


# ---------------------------------------------------------------------------------------------- replay / diff / fit
def load_test_log(path: Path) -> dict:
    """The npz arrays and the test sidecar of one lying-flat log."""
    p = Path(path)
    d = np.load(p, allow_pickle=False)
    meta_p = p.with_suffix(".json")
    meta = json.loads(meta_p.read_text(encoding="utf-8")) if meta_p.is_file() else {}
    if meta.get("kind") != "supine_sweep":
        raise SystemExit(f"supine_tests: {p.name} has no supine_sweep sidecar ({meta_p.name})")
    return {"t": d["t"], "q": d["q"], "target_q": d["target_q"], "kp": d["kp"], "kd": d["kd"], "meta": meta}


def replay(path: Path, calibration=None, stop_s: Optional[float] = None, out: Optional[Path] = None) -> dict:
    """The logged commands (targets and gains, tick by tick) on the twin's supine start, from the logged start angles.
    Returns ``{"t", "q"}``; ``out`` writes them as a TrajectoryLogger-style .npz (for robot_gate diff)."""
    from ..interfaces.mujoco_interface import MujocoInterface

    lg = load_test_log(path)
    jm = JointMap.load()
    sim = MujocoInterface(jm, scene="supine", policy_dt=DT, calibration=calibration, realistic=True)
    sim.connect()
    sim.set_joint_positions(np.asarray(lg["meta"]["start_q"], dtype=np.float64))
    n = len(lg["t"]) if stop_s is None else int(np.searchsorted(lg["t"], lg["t"][0] + stop_s))
    ts, qs = [], []
    for k in range(n):
        s = sim.get_low_state()
        ts.append(float(lg["t"][k]))
        qs.append(s.q.copy())
        sim.send_low_cmd(lg["target_q"][k], lg["kp"][k], lg["kd"][k])
        sim.step()
    sim.close()
    res = {"t": np.asarray(ts), "q": np.asarray(qs)}
    if out is not None:
        out.parent.mkdir(parents=True, exist_ok=True)
        np.savez(out, t=res["t"], q=res["q"], joint_names=np.array(jm.names))
    return res


def diff(real_log: Path, brain: Optional[Path] = None, out: Optional[Path] = None) -> dict:
    """Lying-flat sim_real_diff: the real log against its replay on the supine twin (per joint, max/RMS deg). With
    ``brain`` the result is recorded in that brain's gate record (robot_gate diff), as its sim_real_diff evidence."""
    from .sim_real_diff import compare

    lg = load_test_log(real_log)
    sim_out = out or Path(real_log).with_name(Path(real_log).stem + "_twin.npz")
    rep = replay(real_log, out=sim_out)
    jm = JointMap.load()
    cmp = compare(lg["t"], lg["q"], rep["t"], rep["q"], align_start=True)
    j = jm.index_of(lg["meta"]["joint"])
    res = {
        "joint": lg["meta"]["joint"],
        "max_deg": round(float(cmp["max_deg"].max()), 3),
        "worst_joint": jm.names[int(cmp["max_deg"].argmax())],
        "swept_rms_deg": round(float(cmp["rms_deg"][j]), 3),
        "swept_max_deg": round(float(cmp["max_deg"][j]), 3),
        "ticks": int(len(cmp["t"])),
        "sim_log": str(sim_out),
        "real_log": str(real_log),
    }
    if brain is not None:
        from . import robot_gate as G

        res["recorded"] = G.record_diff(Path(brain), sim_out, Path(real_log))
    return res


def fit(real_log: Path, write: bool = False, cal_path: Optional[Path] = None) -> dict:
    """Fit the swept joint's armature / damping / frictionloss and zero offset against one lying-flat log by
    coordinate search over the supine replay; ``write`` stores them as that joint's entry in sim_calibration.yaml
    (the per-joint entries PoPunkouterSoftware's ``build_creatures.py --measured-from`` reads, R51)."""
    import yaml

    from ..configs.sim_calibration import DEFAULT_CALIBRATION_PATH, SimCalibration
    from ..utils import load_yaml
    from .sim_real_diff import compare

    cal_path = Path(cal_path or DEFAULT_CALIBRATION_PATH)
    jm = JointMap.load()
    lg = load_test_log(real_log)
    joint = lg["meta"]["joint"]
    i = jm.index_of(joint)
    horizon = min(float(lg["t"][-1] - lg["t"][0]), 8.0)
    mask = lg["t"] <= lg["t"][0] + horizon

    def loss(c) -> float:
        r = replay(real_log, calibration=c, stop_s=horizon)
        cmp = compare(lg["t"][mask], lg["q"][mask], r["t"], r["q"], align_start=True)
        return float(cmp["rms_deg"][i])

    cal = SimCalibration.load(cal_path, jm=jm)
    before = loss(cal)
    # the encoder zero: the mean offset while held still before the sweep
    still = lg["t"] <= lg["t"][0] + STILL_S
    r0 = replay(real_log, calibration=cal, stop_s=STILL_S)
    n0 = min(int(still.sum()), len(r0["q"]))
    if n0 > 2:
        cal.zero_offset_rad[i] += float(np.mean(lg["q"][:n0, i] - r0["q"][:n0, i])) * 0.5
    best = loss(cal)
    for attr in ("frictionloss", "damping", "armature"):
        for scale in (0.6, 0.8, 1.25, 1.6):
            cand = SimCalibration.load(cal_path, jm=jm)
            for a2 in ("frictionloss", "damping", "armature", "zero_offset_rad"):
                getattr(cand, a2)[:] = getattr(cal, a2)
            getattr(cand, attr)[i] = float(np.clip(getattr(cal, attr)[i] * scale, 1e-4, 10.0))
            v = loss(cand)
            if v < best:
                best = v
                getattr(cal, attr)[i] = getattr(cand, attr)[i]
    entry = {
        "armature": round(float(cal.armature[i]), 5),
        "damping": round(float(cal.damping[i]), 5),
        "frictionloss": round(float(cal.frictionloss[i]), 5),
        "zero_offset_deg": round(math.degrees(float(cal.zero_offset_rad[i])), 3),
    }
    if write:
        raw = load_yaml(cal_path) or {}
        raw.setdefault("joints", {})[joint] = {**(raw.get("joints") or {}).get(joint, {}), **entry}
        raw.setdefault("supine_fits", {})[joint] = {
            "log": str(real_log),
            "at": time.strftime("%Y-%m-%dT%H:%M:%S"),
            "rms_before_deg": round(before, 3),
            "rms_after_deg": round(best, 3),
        }
        cal_path.write_text(yaml.safe_dump(raw, sort_keys=False), encoding="utf-8")
    return {"joint": joint, "rms_before_deg": round(before, 3), "rms_after_deg": round(best, 3), "entry": entry,
            "written": bool(write)}  # fmt: skip


def plan_json() -> dict:
    return {
        "tests": [
            {**asdict(t), "duration_s": t.duration_s, "peak_speed_rad_s": round(t.peak_speed_rad_s, 3)} for t in plan()
        ],  # fmt: skip
        "limits": {
            "sweep_kp_scale": SWEEP_KP,
            "hold_kp_scale": HOLD_KP,
            "max_amplitude_deg": MAX_AMP_DEG,
            "freq_hz": FREQ_HZ,
            "slew_cap_rad_s": SLEW_CAP,
            "effort_frac": EFFORT_FRAC,
            "max_tilt_deg": MAX_TILT_DEG,
            "lying_start_max_deg": LYING_START_MAX_DEG,
            "track_abort_deg": TRACK_ABORT_DEG,
        },
        "confirm": CONFIRM,
    }


def main(argv: Optional[List[str]] = None) -> int:
    ap = argparse.ArgumentParser(description="Lying-flat one-joint leg sweeps on the R1 (and their twin replay)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("plan")
    p = sub.add_parser("run")
    p.add_argument("--target", choices=["sim", "real"], default="sim")
    p.add_argument("--dry-run", action="store_true", help="real: log LowCmd instead of publishing")
    p.add_argument("--joints", default="", help="comma-separated joint names (default: every leg test)")
    p.add_argument("--iface", default=None)
    p.add_argument("--log-dir", type=Path, default=LOG_DIR)
    p.add_argument("--yes", action="store_true", help="real: skip typing 'supine'")
    p.add_argument("--telemetry-lines", action="store_true", help="print @telemetry / @progress (behaviour service)")
    p = sub.add_parser("replay")
    p.add_argument("log", type=Path)
    p.add_argument("--out", type=Path, default=None)
    p = sub.add_parser("diff")
    p.add_argument("log", type=Path)
    p.add_argument("--brain", type=Path, default=None, help="record it as this brain's sim_real_diff (robot_gate)")
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(name)s: %(message)s")
    if a.cmd == "plan":
        print(json.dumps(plan_json(), indent=1))
        return 0
    if a.cmd == "run":
        joints = [j.strip() for j in a.joints.split(",") if j.strip()]
        stop = threading.Event()
        for name in ("SIGINT", "SIGTERM", "SIGHUP", "SIGBREAK"):  # Ctrl-C, pkill, and a dropped ssh session all damp
            if hasattr(signal, name):
                signal.signal(getattr(signal, name), lambda *_: stop.set())
        res = run_all(
            a.target, joints, a.log_dir, dry_run=a.dry_run, iface=a.iface, yes=a.yes, stop=stop, emit=a.telemetry_lines
        )
        print(json.dumps(res, indent=1))
        return 0 if res["ok"] else 2
    if a.cmd == "replay":
        out = a.out or a.log.with_name(a.log.stem + "_twin.npz")
        replay(a.log, out=out)
        print(out)
        return 0
    res = diff(a.log, a.brain)
    print(json.dumps(res, indent=1))
    return 0 if res["max_deg"] < 5.0 else 1


if __name__ == "__main__":  # pragma: no cover
    raise SystemExit(main())
