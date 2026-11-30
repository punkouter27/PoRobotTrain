"""Train one head skill as a UNITE brain (PPO, domain randomisation), export ONNX + sidecar + deploy.yaml, validate.

Every policy trained here uses the UNITE R1 interface (PoPunkouterSoftware/docs/unite/RULES.md R6-R11): obs[131] ->
action[28], role-ordered from RobotControl/configs/contract.py, plain MLP with no normaliser in the graph, and the export
ends in RobotControl/training/policy_guard.py (strict) which writes policy.json, the sidecar other apps check. Only
command-free skills (Hold Centre, taught poses) can be expressed in that interface (head_skills.unite_why_not).

    .venv/Scripts/python.exe -u -m robotcontrol.training.train_head_skill look_at
    .venv/Scripts/python.exe -u -m robotcontrol.training.train_head_skill all --iters 250
    .venv/Scripts/python.exe -u -m robotcontrol.training.train_head_skill look_at --checkpoint-every 25

``--checkpoint-every N`` saves the policy weights every N iterations (same format as model.pt: the ActorCritic
state_dict on the CPU) into ``models/head_skills/<skill>/checkpoints/iter_XXXXX.pt`` for the training montage
(``tools/training_montage.py``); a new run with checkpoints replaces the previous run's. ``--scratch DIR`` trains,
exports and validates into DIR only (checkpoints in DIR/checkpoints): no version is stored or activated.

Outputs (RobotControl/models/head_skills/<skill>/): policy.onnx, deploy.yaml (with the validation block),
model.pt, train_log.csv, validation.json. Prints "@progress k/n" lines that the behaviour service turns into the
Train progress bar in the Blazor client and the Unreal panel. The previous policy is kept until the new one is
exported, and a skill only runs when its validation passed (behaviours/head_skills.py: load_validated).
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import hashlib
import json
import math
import shutil
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Optional

import numpy as np
import torch
import yaml

from .. import LOGS_DIR, MODELS_DIR, PROJECT_ROOT
from ..behaviours import head_skills as hs
from .head_skill_env import HeadSkillConfig, HeadSkillEnv
from .level0_env import format_penalties
from .ppo import PPO, ActorCritic

DEFAULT_ITERS = {"hold_centre": 120, "look_at": 300, "nod_yes": 250, "shake_no": 250, "glance_around": 300}
POSE_ITERS = 150  # taught poses (pose_<id>)
CHECKPOINTS = "checkpoints"


class ExportWrapper(torch.nn.Module):
    def __init__(self, ac: ActorCritic):
        super().__init__()
        self.ac = ac

    def forward(self, obs):
        return self.ac.act_inference(obs)


def out_dir(skill_id: str) -> Path:
    return MODELS_DIR / hs.SKILLS_SUBDIR / skill_id


def checkpoint_dir(skill_id: str) -> Path:
    return out_dir(skill_id) / CHECKPOINTS


def save_checkpoint(ac: ActorCritic, folder: Path, it: int) -> Path:
    """Weights at iteration ``it`` in model.pt's format (CPU state_dict), loadable by ActorCritic.load_state_dict."""
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / f"iter_{it:05d}.pt"
    torch.save({k: v.detach().cpu().clone() for k, v in ac.state_dict().items()}, path)
    return path


def _git() -> str:
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"], cwd=PROJECT_ROOT, text=True, stderr=subprocess.DEVNULL
        ).strip()
    except Exception:
        return "nogit"


def export(ac: ActorCritic, env: HeadSkillEnv, out: Path, meta: dict) -> Path:
    import onnx

    out.mkdir(parents=True, exist_ok=True)
    ac = ac.cpu().eval()
    torch.save(ac.state_dict(), out / "model.pt")
    onnx_path = out / "policy.onnx"
    torch.onnx.export(
        ExportWrapper(ac),
        torch.zeros(1, env.num_obs),
        str(onnx_path),
        input_names=["obs"],
        output_names=["actions"],
        dynamic_axes={"obs": {0: "batch"}, "actions": {0: "batch"}},
        opset_version=17,
        dynamo=False,
    )
    model = onnx.load(str(onnx_path))
    for k, v in meta.items():
        p = model.metadata_props.add()
        p.key, p.value = k, str(v)
    onnx.save(model, str(onnx_path))
    sk, jm, u = env.skill, env.jm, env.unite
    idx = [jm.index_of(j) for j in sk.powered]
    deploy = {
        "policy_name": f"r1_head_{sk.id}",
        "skill": sk.id,
        "label": sk.label,
        "interface": "unite",
        "interface_sha256": u.interface_sha256,
        "step_dt": hs.POLICY_DT,
        "num_obs": env.num_obs,
        "num_actions": env.num_actions,
        "joint_names": list(sk.powered),
        "role_indices": [u.role_of(j) for j in sk.powered],
        # the contract's slot table, so the robot (no contract file) and Unreal build the same 131 floats
        "unite": u.table,
        "motor_slots": [int(jm.motor_slots[i]) for i in idx],
        "default_joint_pos": [float(jm.defaults[i]) for i in idx],
        "kp": [float(jm.kp[i]) for i in idx],
        "kd": [float(jm.kd[i]) for i in idx],
        "action_scale": [float(jm.action_scale[i]) for i in idx],
        "action_clip": [hs.ACTION_CLIP] * len(sk.powered),
        "soft_limit_factor": hs.SOFT_LIMIT_FACTOR,
        "observations": [
            {"name": name, "start": s[0], "size": s[1], "scale": s[2]}
            for name, s in sorted(u.slots.items(), key=lambda kv: kv[1][0])
        ],
        "command": "none (stand skill): velocity_commands = 0, gait_phase = 0",
        "actions": "28 roles; only role_indices drive actuators, the other roles are trained toward 0 (default pose)",
        "period_s": sk.period_s,
        "max_deg": sk.max_deg,
        "metadata": meta,
    }
    (out / "deploy.yaml").write_text(yaml.safe_dump(deploy, sort_keys=False), encoding="utf-8")

    from .policy_guard import check as guard_check  # UNITE R10/R11: gate every export

    # strict: a head skill export that is not the contract's 131/28 aborts here (R11), it never falls back to legacy
    guard_check(onnx_path, write_sidecar=True, strict=True)
    return onnx_path


def train(
    skill_id: str,
    iters: int,
    num_envs: int = 512,
    horizon: int = 24,
    seed: int = 0,
    progress=(0, 1),
    checkpoint_every: int = 0,
    scratch: Optional[Path] = None,
) -> Path:
    """Train a UNITE brain (obs[131] -> action[28] from the pinned contract, plain MLP, no normaliser in the graph),
    export into a staging folder, validate, then move it into place. Returns the policy folder.

    ``scratch``: export + validate into that folder only (no version stored or activated)."""
    why = hs.unite_why_not(skill_id)
    if why:
        raise SystemExit(f"[{skill_id}] not trained: {why}")
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    torch.manual_seed(seed)
    env = HeadSkillEnv(HeadSkillConfig(skill=skill_id, num_envs=num_envs, seed=seed, portable=True))
    # R24: one line naming the contract and interface this run trains against
    print(
        f"[{skill_id}] UNITE contract {env.unite.table['creature']} interface {env.unite.interface_sha256[:16]} "
        f"obs {env.num_obs} -> action {env.num_actions}",
        flush=True,
    )
    # R9: no normaliser (it would be baked into the exported graph); the contract's slot scales are the scaling
    ac = ActorCritic(env.num_obs, env.num_actions, hidden=(128, 64), init_noise_std=0.8, use_obs_norm=False)
    ppo = PPO(ac, device)
    N, T = num_envs, horizon
    print(f"[{skill_id}] device={device} envs={N} obs={env.num_obs} act={env.num_actions} iters={iters}", flush=True)
    staging = LOGS_DIR / "head_skills" / "staging"  # an interrupted run leaves nothing in models/
    staging.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix=f"{skill_id}_", dir=str(staging)))
    ckpt_dir = (Path(scratch) / CHECKPOINTS) if scratch else checkpoint_dir(skill_id)
    if checkpoint_every > 0:  # one run per montage: drop the previous run's checkpoints
        for old in ckpt_dir.glob("iter_*.pt") if ckpt_dir.is_dir() else []:
            old.unlink()
    logf = open(stage / "train_log.csv", "w", newline="", encoding="utf-8")
    w = csv.writer(logf)
    w.writerow(["iter", "time_s", "reward_mean", "track_err_deg", "max_acc", "max_frc", "kl", "lr", "std", "fps"])
    shp = lambda *s: torch.zeros(*s, device=device)  # noqa: E731
    obs_b, act_b, mu_b, sig_b = shp(T, N, env.num_obs), shp(T, N, env.num_actions), None, None
    mu_b, sig_b = torch.zeros_like(act_b), torch.zeros_like(act_b)
    logp_b, val_b, rew_b, done_b = shp(T, N), shp(T, N), shp(T, N), shp(T, N)
    obs = torch.from_numpy(env.get_obs()).to(device)
    t0 = time.time()
    k0, ktot = progress
    try:
        for it in range(1, iters + 1):
            t_it = time.time()
            infos = []
            for t in range(T):
                ac.obs_norm.update(obs)
                a, logp, v, mu, sig = ppo.act(obs)
                nobs, r, d, info = env.step(a.cpu().numpy())
                obs_b[t], act_b[t], logp_b[t], val_b[t], mu_b[t], sig_b[t] = obs, a, logp, v, mu, sig
                rew_b[t] = torch.from_numpy(r).to(device)
                done_b[t] = torch.from_numpy(d.astype(np.float32)).to(device)
                obs = torch.from_numpy(nobs).to(device)
                infos.append(info)
            with torch.no_grad():
                last_v = ac.value(obs)
            adv, ret = ppo.compute_gae(rew_b, done_b, val_b, last_v)
            st = ppo.update((obs_b, act_b, logp_b, val_b, adv, ret, mu_b, sig_b))
            err = float(np.mean([i["track_err_deg"] for i in infos]))
            std = ac.log_std.detach().exp().mean().item()
            fps = N * T / (time.time() - t_it)
            row = [it, round(time.time() - t0, 1), float(rew_b.mean()), err, max(i["max_acc"] for i in infos),
                   max(i["max_frc"] for i in infos), st["kl"], st["lr"], std, fps]  # fmt: skip
            w.writerow([f"{x:.5g}" if isinstance(x, float) else x for x in row])
            logf.flush()
            print(f"@progress {k0 + it}/{ktot}", flush=True)
            elapsed_s = time.time() - t0
            eta_s = (elapsed_s / it) * max(iters - it, 0)
            import json as _json

            print(
                "@train_stats "
                + _json.dumps(
                    {
                        "skill": skill_id,
                        "iter": it,
                        "iters": iters,
                        "reward": round(float(row[2]), 3),
                        "track_err_deg": round(float(err), 2),
                        "fps": round(float(fps), 0),
                        "elapsed_s": round(float(elapsed_s), 1),
                        "eta_s": round(float(eta_s), 1),
                        "std": round(float(std), 3),
                        "device": str(device),
                        "phase": "training",
                    },
                    separators=(",", ":"),
                ),
                flush=True,
            )
            if checkpoint_every > 0 and (it == 1 or it % checkpoint_every == 0 or it == iters):
                save_checkpoint(ac, ckpt_dir, it)
            if it == 1 or it % 10 == 0 or it == iters:
                print(
                    f"[{skill_id}] it {it:4d}/{iters} | reward {row[2]:6.3f} | track err {err:5.2f} deg | "
                    f"std {std:.3f} | {fps:6.0f} steps/s | {row[1]:6.0f} s",
                    flush=True,
                )
                print(f"[{skill_id}] penalties | {format_penalties(infos)}", flush=True)
    finally:
        logf.close()
        env.close()
    meta = {
        "trained_at": dt.datetime.now().isoformat(timespec="seconds"),
        "skill": skill_id,
        "iters": iters,
        "num_envs": N,
        "horizon": T,
        "seed": seed,
        "git": _git(),
        "device": str(device),
        "env": "HeadSkillEnv",
        "train_time_s": round(time.time() - t0, 1),
        "joint_map_sha256": hashlib.sha256((PROJECT_ROOT / "RobotControl/configs/r1_joint_map.yaml").read_bytes())
        .hexdigest()[:16],
    }  # fmt: skip
    print(
        "@train_stats "
        + '{"skill":"'
        + skill_id
        + '","iter":'
        + str(iters)
        + ',"iters":'
        + str(iters)
        + ',"phase":"validating"}',
        flush=True,
    )
    export(ac, env, stage, meta)
    return _finish(skill_id, stage, scratch)


def _finish(skill_id: str, stage: Path, scratch: Optional[Path]) -> Path:
    """Validate the staged brain; store it as the next version and activate it only when it passed."""
    from ..behaviours import skill_versions as sv
    from .validate_head_skill import validate

    print("@train_stats " + json.dumps({"skill": skill_id, "phase": "validating"}, separators=(",", ":")), flush=True)
    report = validate(skill_id, stage)
    verdict = "PASSED" if report["passed"] else "FAILED: " + "; ".join(report["failures"])
    if scratch:
        dest = Path(scratch)
        dest.mkdir(parents=True, exist_ok=True)
        for f in stage.iterdir():
            shutil.move(str(f), str(dest / f.name))
        stage.rmdir()
        print(f"[{skill_id}] scratch run in {dest}: validation {verdict} (nothing stored or activated)", flush=True)
        return dest
    version = sv.next_version(skill_id)
    stored = sv.store(skill_id, stage, version)
    print(f"[{skill_id}] v{version} validation {verdict}", flush=True)
    if report["passed"]:
        sv.activate(skill_id, version)  # a failed retrain never replaces a working version
        print(f"[{skill_id}] v{version} is now the active version", flush=True)
    else:
        print(f"[{skill_id}] kept the active version v{sv.active_version(skill_id)}", flush=True)
    print(f"[{skill_id}] stored: {stored}", flush=True)
    return out_dir(skill_id)


# ----------------------------------------------------------------------------- the UNITE way: full body, on the floor
UNITE_PY = PROJECT_ROOT / ".venv-train" / "Scripts" / "python.exe"  # MuJoCo Warp GPU stack (README: Training)
FLOOR_ITERS = 1500  # x 4096 worlds x 24 steps = 147M env steps (tier release needs >= 10M)
RUN_REPORT = PROJECT_ROOT.parent / "PoPunkouterSoftware" / "docs" / "unite" / "tools" / "run_report.py"
FLOOR_FILES = ("policy.onnx", "policy.json", "policy.training.json", "train_log.csv", "eval.json")


def head_target(skill_id: str) -> tuple:
    """(pitch, yaw) rad the brain holds: 0, 0 for Hold Centre, the taught angles for a pose."""
    sk = hs.SKILLS[skill_id]
    return (0.0, 0.0) if sk.pose is None else (float(sk.pose[1]), float(sk.pose[0]))


def train_floor(skill_id: str, iters: int, seed: int = 0, progress=(0, 1), scratch: Optional[Path] = None) -> Path:
    """The UNITE way (RULES.md R35-R45): the R1 stands free on the floor and holds its head on target, every joint
    driven by the brain, across the whole real-Earth envelope (friction 0.3-1.5, 8 deg slopes, 3 cm rough ground,
    0.8 m/s pushes, +3 kg, weak motors, 25 ms latency, sensor noise). The UNITE trainer (training/unite/train.py, GPU)
    writes the training card, the 10-corner evaluation and the sidecar; this wraps the result into a head-skill
    version, writes the run report (R45) and gates it (validate_head_skill.validate_floor)."""
    why = hs.unite_why_not(skill_id)
    if why:
        raise SystemExit(f"[{skill_id}] not trained: {why}")
    if not UNITE_PY.exists():
        raise SystemExit(f"[{skill_id}] the GPU training stack is missing: {UNITE_PY} (see README, Training)")
    pitch, yaw = head_target(skill_id)
    run_dir = LOGS_DIR / "unite" / "head" / f"{skill_id}_{dt.datetime.now():%Y%m%d_%H%M%S}"
    cmd = [str(UNITE_PY), "-u", "-m", "robotcontrol.training.unite.train", "--out", str(run_dir),
           "--head-target", f"{pitch:.6f},{yaw:.6f}", "--skill-name", skill_id, "--iters", str(iters),
           "--seed", str(seed), "--save-every", "50", "--app-progress"]  # fmt: skip
    print(f"[{skill_id}] UNITE floor training: head pitch {math.degrees(pitch):+.1f} deg, yaw {math.degrees(yaw):+.1f}"
          f" deg, {iters} iterations -> {run_dir}", flush=True)  # fmt: skip
    k0, ktot = progress
    t0 = time.time()
    proc = subprocess.Popen(cmd, cwd=PROJECT_ROOT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            encoding="utf-8", errors="replace")  # fmt: skip
    for line in proc.stdout:
        line = line.rstrip()
        if not line or "solver iterations" in line or "warn_overflow" in line:
            continue
        if not line.startswith("@unite_progress "):
            print(f"[{skill_id}] {line}", flush=True)
            continue
        u = json.loads(line.split(" ", 1)[1])
        if u.get("phase") == "evaluating":
            print(f"@progress {k0 + iters}/{ktot}", flush=True)
            print(
                "@train_stats " + json.dumps({"skill": skill_id, "phase": "validating"}, separators=(",", ":")),
                flush=True,
            )
            print(f"[{skill_id}] evaluating at the 10 UNITE test conditions (takes a few minutes)", flush=True)
            continue
        it = int(u["iter"])
        elapsed = time.time() - t0
        stats = {"skill": skill_id, "iter": it, "iters": iters, "reward": u.get("head", 0.0), "head": u.get("head"),
                 "falls": u.get("fall_rate"), "fps": u.get("sps"), "elapsed_s": round(elapsed, 1),
                 "eta_s": round(elapsed / it * max(iters - it, 0), 1), "std": 0.0, "device": "cuda (MuJoCo Warp)",
                 "phase": "training"}  # fmt: skip
        print(f"@progress {k0 + it}/{ktot}", flush=True)
        print("@train_stats " + json.dumps(stats, separators=(",", ":")), flush=True)
        if it == 1 or it % 10 == 0:
            print(
                f"[{skill_id}] it {it}/{iters}  {u['env_steps'] / 1e6:.1f}M steps  falls {u['fall_rate']:.2f}  "
                f"episode {u['ep_len_s']:.1f} s  head {u.get('head', 0):.2f}  {u['sps']:,} steps/s",
                flush=True,
            )
    code = proc.wait()
    if code != 0 or not (run_dir / "policy.training.json").exists():
        raise SystemExit(f"[{skill_id}] UNITE trainer failed (exit {code}); run folder {run_dir}")
    return package_floor_run(skill_id, run_dir, seed=seed, scratch=scratch, wall_s=time.time() - t0)


def package_floor_run(skill_id: str, run_dir: Path, seed: int = 0, scratch: Optional[Path] = None,
                      wall_s: float = 0.0) -> Path:  # fmt: skip
    """Turn a finished training/unite run folder into a head-skill version: files, deploy.yaml, run report, gate."""
    staging = LOGS_DIR / "head_skills" / "staging"
    staging.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix=f"{skill_id}_", dir=str(staging)))
    for f in FLOOR_FILES:
        shutil.copy2(run_dir / f, stage / f)
    shutil.copy2(run_dir / "latest.pt", stage / "model.pt")
    _floor_deploy(skill_id, stage, run_dir, seed, wall_s)
    _run_report(skill_id, stage, publish=scratch is None)
    return _finish(skill_id, stage, scratch)


def _floor_deploy(skill_id: str, stage: Path, run_dir: Path, seed: int, wall_s: float) -> None:
    from ..configs.joint_map import JointMap

    sk, jm, u = hs.SKILLS[skill_id], JointMap.load(), hs.UniteLayout.from_contract()
    card = json.loads((stage / "policy.training.json").read_text(encoding="utf-8"))
    pitch, yaw = head_target(skill_id)
    idx = [jm.index_of(j) for j in sk.powered]
    tr = card["trainer"]
    deploy = {
        "policy_name": f"r1_head_{sk.id}",
        "skill": sk.id,
        "label": sk.label,
        "interface": "unite",
        "interface_sha256": u.interface_sha256,
        # trained standing free on the floor with every joint driven (UNITE envelope). A full-body runtime (another
        # app, Unreal's UNITE runner) applies all 28 actions; the robot's stand runner powers only joint_names.
        "body": "full",
        "trained_on": f"floor, UNITE real-Earth envelope v{card.get('envelope_version')} (policy.training.json)",
        "tier": card.get("tier"),
        "head_target_rad": {"head_pitch": pitch, "head_yaw": yaw},
        "step_dt": hs.POLICY_DT,
        "num_obs": 131,
        "num_actions": 28,
        "joint_names": list(sk.powered),
        "role_indices": [u.role_of(j) for j in sk.powered],
        "unite": u.table,
        "motor_slots": [int(jm.motor_slots[i]) for i in idx],
        "default_joint_pos": [float(jm.defaults[i]) for i in idx],
        "kp": [float(jm.kp[i]) for i in idx],
        "kd": [float(jm.kd[i]) for i in idx],
        "action_scale": [float(jm.action_scale[i]) for i in idx],
        "action_clip": [hs.ACTION_CLIP] * len(sk.powered),
        "soft_limit_factor": hs.SOFT_LIMIT_FACTOR,
        "observations": [
            {"name": n, "start": s[0], "size": s[1], "scale": s[2]}
            for n, s in sorted(u.slots.items(), key=lambda kv: kv[1][0])
        ],  # fmt: skip
        "command": "none (stand skill): velocity_commands = 0, gait_phase = 0",
        "actions": "28 roles; a full-body runtime applies all of them, the robot stand runner only role_indices",
        "period_s": sk.period_s,
        "max_deg": sk.max_deg,
        "metadata": {
            "trained_at": dt.datetime.now().isoformat(timespec="seconds"),
            "skill": skill_id,
            "iters": int(json.loads((run_dir / "run.json").read_text(encoding="utf-8")).get("iters", 0) or 0),
            "env_steps": tr["env_steps"],
            "num_envs": tr["num_envs"],
            "seed": seed,
            "git": _git(),
            "device": tr.get("hardware"),
            "env": "UniteEnv (MuJoCo Warp, floor, full envelope)",
            "train_time_s": round(wall_s or float(tr.get("wall_s", 0.0)), 1),
            "run_dir": run_dir.relative_to(PROJECT_ROOT).as_posix(),
        },
    }
    (stage / "deploy.yaml").write_text(yaml.safe_dump(deploy, sort_keys=False), encoding="utf-8")


def _previous_card(skill_id: str) -> Optional[Path]:
    from ..behaviours import skill_versions as sv

    for v in sorted(sv._numbers(skill_id), reverse=True):
        card = sv.versions_dir(skill_id) / f"v{v}" / "policy.training.json"
        if card.exists():
            return card
    return None


def _run_report(skill_id: str, stage: Path, publish: bool = True) -> None:
    """R45: one plain-language page per exported brain on the PoPunkouterSoftware site (Training reports)."""
    if not RUN_REPORT.exists():
        print(f"[{skill_id}] run report skipped: {RUN_REPORT} not found", flush=True)
        return
    cmd = [sys.executable, str(RUN_REPORT), str(stage / "policy.training.json")]
    if not publish:  # a scratch run keeps its report to itself; only stored versions go to the site
        cmd += ["--out", str(stage / "run_report.html")]
    before = _previous_card(skill_id)
    if before:
        cmd += ["--before", str(before)]
    r = subprocess.run(cmd, capture_output=True, text=True)
    last = (r.stdout.strip().splitlines() or r.stderr.strip().splitlines() or ["(no output)"])[-1]
    print(f"[{skill_id}] run report (R45): {last}", flush=True)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Train a head skill and export a validated ONNX policy")
    ap.add_argument("skill", choices=sorted(hs.SKILLS) + ["all"])
    ap.add_argument("--iters", type=int, default=None, help="PPO iterations (default: per skill)")
    ap.add_argument("--num-envs", type=int, default=512)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--checkpoint-every", type=int, default=0, help="save weights every N iterations (montage)")
    ap.add_argument("--scratch", type=Path, default=None, help="train into this folder only; store no version")
    ap.add_argument("--stand", action="store_true",
                    help="quick dev brain on the stand (head only, CPU, minutes); never UNITE portable. Default: the "
                         "UNITE way, full body on the floor across the real-Earth envelope (GPU, hours)")  # fmt: skip
    ap.add_argument(
        "--from-run",
        type=Path,
        default=None,
        help="package an already finished training/unite run folder as the next version (no training)",
    )
    args = ap.parse_args(argv)
    if args.from_run:
        if args.skill == "all":
            ap.error("--from-run packages one skill")
        package_floor_run(args.skill, args.from_run if args.from_run.is_absolute() else PROJECT_ROOT / args.from_run,
                          seed=args.seed, scratch=args.scratch)  # fmt: skip
        return 0 if hs.skill_status(args.skill)["state"] == "ready" else 4
    if args.checkpoint_every < 0:
        ap.error("--checkpoint-every must be >= 0")
    (MODELS_DIR / hs.SKILLS_SUBDIR).mkdir(parents=True, exist_ok=True)
    # every head skill is trained as a UNITE brain; "all" means every skill the UNITE contract can express
    skills = [s for s in hs.SKILLS if not hs.unite_why_not(s)] if args.skill == "all" else [args.skill]
    if args.skill != "all" and hs.unite_why_not(args.skill):
        ap.error(hs.unite_why_not(args.skill))
    if args.stand:
        plan = [(s, args.iters or DEFAULT_ITERS.get(s, POSE_ITERS)) for s in skills]
    else:
        plan = [(s, args.iters or FLOOR_ITERS) for s in skills]
    total, done, ok = sum(n for _, n in plan), 0, True
    if args.scratch and len(plan) > 1:
        ap.error("--scratch trains one skill")
    for s, n in plan:
        if args.stand:
            dest = train(s, n, args.num_envs, seed=args.seed, progress=(done, total),
                         checkpoint_every=args.checkpoint_every, scratch=args.scratch)  # fmt: skip
        else:
            dest = train_floor(s, n, seed=args.seed, progress=(done, total), scratch=args.scratch)
        done += n
        if args.scratch:
            return 0
        ok = ok and hs.skill_status(s)["state"] == "ready"
        print(f"[{s}] status: {hs.skill_status(s)['state']} ({dest})", flush=True)
    return 0 if ok else 4


if __name__ == "__main__":
    sys.exit(main())
