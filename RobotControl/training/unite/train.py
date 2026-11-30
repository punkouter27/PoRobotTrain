"""Train, export, evaluate and card one portable UNITE brain (R6-R14, R35-R42).

    .venv-train\\Scripts\\python.exe -m robotcontrol.training.unite.train --out logs/unite/r1_walk --iters 3000
    .venv-train\\Scripts\\python.exe -m robotcontrol.training.unite.train --out logs/unite/r1_walk --resume
    .venv-train\\Scripts\\python.exe -m robotcontrol.training.unite.train --out logs/unite/smoke --smoke

Writes into ``--out``:

    train_log.csv            iter, env_steps, wall_s, mean_return, mean_ep_len_s, fall_rate, r_<term>...
    model_<iter>.pt          checkpoints (every --save-every) + latest.pt
    policy.onnx              deterministic-mean MLP, obs[batch,131] -> actions[batch,28], opset 17, no normaliser
    eval.json                the ten envelope corners (evaluate.py), on the exported file
    policy.training.json     the training card (check_training.py)
    policy.json              the sidecar, written by RobotControl/training/policy_guard.py (verify_policy --write)

Nothing is promoted or copied into RobotControl/models: that stays a deliberate step.
"""

from __future__ import annotations

import argparse
import csv
import hashlib
import json
import platform
import subprocess
import sys
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np
import torch

from . import scene as S
from .env import Commands, EnvConfig, UniteEnv
from .ppo import PPO, ActorCritic, ExportActor, PPOConfig

REPO = Path(__file__).resolve().parents[3]
TIER_FOR_STEPS = (("release", 10_000_000), ("dev", 1_000_000), ("smoke", 0))


def _git_rev() -> str:
    try:
        return (
            subprocess.run(
                ["git", "-C", str(REPO), "rev-parse", "--short", "HEAD"], capture_output=True, text=True
            ).stdout.strip()
            or "unknown"
        )
    except OSError:
        return "unknown"


def export_onnx(model: ActorCritic, n_obs: int, path: Path) -> float:
    """Export the actor mean; return max |onnxruntime - torch| over 256 random observations."""
    import onnxruntime as ort

    actor = ExportActor(model.actor).cpu().eval()
    dummy = torch.zeros(1, n_obs)
    torch.onnx.export(
        actor,
        dummy,
        str(path),
        input_names=["obs"],
        output_names=["actions"],
        opset_version=17,
        dynamic_axes={"obs": {0: "batch"}, "actions": {0: "batch"}},
        dynamo=False,
    )
    x = torch.randn(256, n_obs) * 0.5
    with torch.no_grad():
        want = actor(x).numpy()
    got = ort.InferenceSession(str(path), providers=["CPUExecutionProvider"]).run(None, {"obs": x.numpy()})[0]
    model.actor.to(next(model.critic.parameters()).device)
    return float(np.abs(got - want).max())


def write_card(out: Path, env: UniteEnv, cfg: EnvConfig, ppo_cfg: PPOConfig, meta: dict, evals: dict) -> Path:
    e = env.envelope
    c = env.contract
    tier = meta["tier"]
    card = {
        "card_version": 1,
        "envelope_version": e["envelope_version"],
        "envelope_sha256": _envelope_sha256(e),
        "creature": cfg.creature,
        "interface_sha256": c["hashes"]["interface_sha256"],
        "morphology_sha256": c["hashes"]["morphology_sha256"],
        "physics_sha256": c["hashes"]["physics_sha256"],
        "skill": {
            "name": meta.get("skill_name") or meta.get("skill", "walk"),
            "app": "PoRobotTrain",
            "kind": "posture" if cfg.head_target else "locomotion",
            **(
                {
                    "head_target_rad": dict(cfg.head_target),
                    "description": "stands still on the floor under the full envelope (zero velocity command) "
                    "and holds the head at head_target_rad",
                }
                if cfg.head_target
                else {}
            ),
            "command_ranges": {"vx": list(cfg.commands.vx), "vy": list(cfg.commands.vy), "wz": list(cfg.commands.wz)},
            "gait_period_s": 0.8,
        },
        "tier": tier,
        "env": {
            "episode_s": cfg.episode_s,
            "termination": dict(e["env"]["termination"]),
            "reset": {
                "yaw_rad": [-3.141593, 3.141593],
                "roll_pitch_max_rad": cfg.reset_roll_pitch_max_rad,
                "joint_std_rad": cfg.reset_joint_std_rad,
                "base_pos_std_m": cfg.reset_base_pos_std_m,
            },
            "command_resample_s": list(cfg.commands.resample_s),
            "world": {
                "floor": "per world: a plane on a mocap body, flat / tilted 0.25-1 x slope max in a random heading / "
                "with a field of 48 low boxes standing 0.3-1 x rough max proud (30 / 35 / 35 %); no heightfield "
                "(MuJoCo Warp's is ~8x slower and inexact on slopes)",
                "contact": {
                    "floor_friction": "randomised, applied to floor AND creature geoms (pair max)",
                    "condim_floor": 3,
                    "condim_creature": 6,
                    "floor_priority": "2 (> creature 1): floor contacts use condim 3",
                    "cone": "pyramidal",
                    "solref": "MuJoCo default",
                    "solimp": "MuJoCo default",
                },
                "gravity": list(e["earth"]["gravity"]),
            },
        },
        "randomisation": cfg.randomisation.as_card(),
        "curriculum": {
            "kind": "linear ramp from nominal to the ranges above (randomisation, push, obs noise, "
            "slope and roughness amplitudes)",
            "ramp_iters": meta["ramp_iters"],
            "full_envelope_iters": meta["full_envelope_iters"],
        },
        "obs_noise_std": asdict(cfg.obs_noise),
        "obs_noise_units": "physical (rad, rad/s, unit gravity), added before the contract slot scale",
        "reward": {"terms": dict(cfg.weights)},
        "trainer": {
            "algorithm": "ppo",
            "seed": cfg.seed,
            "env_steps": int(meta["env_steps"]),
            "num_envs": cfg.num_envs,
            "hyperparameters": ppo_cfg.as_dict(),
            "network": {
                "kind": "mlp",
                "export": "deterministic_mean",
                "hidden": ppo_cfg.actor_hidden,
                "activation": "elu",
            },
            "hardware": meta["hardware"],
            "wall_s": round(meta["wall_s"], 1),
            "mujoco": c["physics"]["mujoco"],
            "mujoco_warp": meta["mujoco_warp"],
            "entrypoint": "robotcontrol.training.unite.train",
            "git": meta["git"],
        },
        "logs": {"file": "train_log.csv"},
        "eval": {
            "corners": evals,
            "policy_evaluated": "policy.onnx (onnxruntime CPU)",
            "definitions": "RobotControl/training/unite/evaluate.py module docstring",
        },
        "benchmark": {
            "steps_per_s": int(meta["steps_per_s"]),
            "source": "measured by this training run (env steps / wall s), same machine",
        },
    }
    p = out / "policy.training.json"
    p.write_text(json.dumps(card, indent=2) + "\n", encoding="utf-8")
    return p


def _envelope_sha256(env: dict) -> str:
    sys.path.insert(0, str(S.UNITE / "tools"))
    import check_training as T  # read-only use of the shared checker's hash (R26: shell/read, never vendor)

    return T.envelope_sha256(env)


def run_guard(onnx: Path, creature: str) -> int:
    """policy_guard -> verify_policy --check, then --write (sidecar). Returns the guard's exit code."""
    guard_dir = REPO / "RobotControl" / "training"
    code = (
        f"import sys; from pathlib import Path; sys.path.insert(0, r'{guard_dir}');"
        f"import policy_guard as g; print(g.check(Path(r'{onnx}'), creature='{creature}', write_sidecar=True))"
    )
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
    print(r.stdout.rstrip())
    if r.returncode:
        print(r.stderr.rstrip())
    return r.returncode


def _pair(text: str, name: str) -> tuple[float, float]:
    try:
        lo, hi = (float(x) for x in text.split(","))
    except ValueError:
        raise SystemExit(f"{name}: expected two numbers like 0.1,0.45, got {text!r}") from None
    return lo, hi


def _apply_hard_cases(cfg: EnvConfig, a: argparse.Namespace) -> None:
    """Apply --terrain-mix/--terrain-hard/--push-interval/--push-bias/--weight (all default to the stock run)."""
    if a.terrain_mix:
        p_flat, p_slope = _pair(a.terrain_mix, "--terrain-mix")
        if p_flat < 0 or p_slope < 0 or p_flat + p_slope > 1:
            raise SystemExit("--terrain-mix: shares must be >= 0 and add up to <= 1 (the rest is rough)")
        cfg.terrain.p_flat, cfg.terrain.p_slope = p_flat, p_slope
    if a.terrain_hard is not None:
        if not 0.0 <= a.terrain_hard <= 1.0:
            raise SystemExit("--terrain-hard: a fraction in [0, 1]")
        cfg.terrain.slope_lo_frac = cfg.terrain.rough_lo_frac = a.terrain_hard
    if a.push_interval:
        lo, hi = _pair(a.push_interval, "--push-interval")
        need = cfg.randomisation.push_interval_s
        if lo <= 0 or lo > need[0] or hi < need[1]:
            raise SystemExit(f"--push-interval {lo},{hi} must cover the envelope's {need[0]}..{need[1]} s (R37)")
        cfg.randomisation.push_interval_s = (lo, hi)
    if a.push_bias <= 0:
        raise SystemExit("--push-bias must be > 0")
    cfg.push_bias = a.push_bias
    for item in a.weight:
        name, _, value = item.partition("=")
        if name not in cfg.weights:
            raise SystemExit(f"--weight: unknown reward term {name!r} (known: {', '.join(cfg.weights)})")
        new = float(value)
        if new * cfg.weights[name] < 0:
            raise SystemExit(f"--weight {name}: the sign is fixed (R38); {cfg.weights[name]} -> {new} flips it")
        cfg.weights[name] = new


def main():
    ap = argparse.ArgumentParser(description="Train a portable UNITE locomotion brain on the GPU")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--creature", default="unitree_r1_a5")
    ap.add_argument("--iters", type=int, default=3000)
    ap.add_argument("--envs", type=int, default=4096)
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--save-every", type=int, default=100)
    ap.add_argument("--log-every", type=int, default=10)
    ap.add_argument("--eval-episodes", type=int, default=32)
    ap.add_argument("--resume", action="store_true")
    ap.add_argument("--init", type=Path, help="warm start: load model weights only (same interface) from a .pt")
    ap.add_argument(
        "--keep-std",
        action="store_true",
        help="with --init: keep the checkpoint's action noise instead of re-opening it (fine-tuning)",
    )
    ap.add_argument("--smoke", action="store_true", help="tiny run that exercises every stage end to end")
    ap.add_argument("--no-eval", action="store_true")
    ap.add_argument(
        "--curriculum-frac",
        type=float,
        default=0.5,
        help="ramp randomisation/terrain/noise from nominal to the full envelope over this fraction "
        "of --iters; the rest of the run trains at the full envelope",
    )
    ap.add_argument(
        "--skill",
        choices=("walk", "stand"),
        default="walk",
        help="stand = zero velocity command throughout (balance under the full envelope)",
    )
    ap.add_argument(
        "--head-target",
        metavar="PITCH,YAW",
        help="head skill (implies --skill stand): hold head_pitch,head_yaw at these angles (rad) while "
        "standing; Hold Centre is 0,0",
    )
    # Hard-case emphasis (fine-tuning toward the 10-corner eval). Every option changes how OFTEN hard cases come up,
    # never the R37 ranges the card reports, so the card still covers training-envelope.json randomisation_min.
    ap.add_argument(
        "--terrain-mix",
        metavar="P_FLAT,P_SLOPE",
        help="share of flat and slope patches, the rest rough (default 0.3,0.35)",
    )
    ap.add_argument(
        "--terrain-hard",
        type=float,
        metavar="FRAC",
        help="slope/rough amplitude drawn in [FRAC, 1] x the envelope max (default 0.25 slope, 0.3 rough)",
    )
    ap.add_argument(
        "--push-interval",
        metavar="LO,HI",
        help="seconds between pushes (default 4,10); must still cover the envelope's 4..10",
    )
    ap.add_argument(
        "--push-bias",
        type=float,
        default=1.0,
        help="> 1 skews push size toward push_max_mps (same 0..0.8 m/s range); default 1 = uniform",
    )
    ap.add_argument(
        "--weight",
        action="append",
        default=[],
        metavar="TERM=VALUE",
        help="override a reward weight, sign kept (e.g. task_torque_sat=-4); repeatable",
    )
    ap.add_argument("--skill-name", help="name recorded in the card (default: --skill)")
    ap.add_argument("--head-weight", type=float, default=1.0, help="weight of task_head_track")
    ap.add_argument(
        "--app-progress",
        action="store_true",
        help="print '@unite_progress' JSON lines every iteration (the PoRobotTrain head-skill job reads them)",
    )
    a = ap.parse_args()
    if a.smoke:
        a.iters, a.envs, a.save_every, a.log_every, a.eval_episodes = 3, 256, 2, 1, 20

    out = a.out if a.out.is_absolute() else (REPO / a.out)
    out.mkdir(parents=True, exist_ok=True)
    torch.manual_seed(a.seed)
    commands = Commands()
    head_target = None
    if a.head_target:
        pitch, yaw = (float(x) for x in a.head_target.split(","))
        head_target = {"head_pitch": pitch, "head_yaw": yaw}
        a.skill = "stand"
    if a.skill == "stand":
        commands = Commands(vx=(0.0, 0.0), vy=(0.0, 0.0), wz=(0.0, 0.0), p_standing=1.0)
    cfg = EnvConfig(
        creature=a.creature,
        num_envs=a.envs,
        seed=a.seed,
        commands=commands,
        terrain=S.TerrainSpec(seed=a.seed),
        scene_dir=out / "scenes",
        head_target=head_target,
    )
    if head_target:
        cfg.weights["task_head_track"] = a.head_weight
    _apply_hard_cases(cfg, a)
    env = UniteEnv(cfg)
    c = env.contract
    # R24: one line naming the contract and interface hash this run trains against
    print(
        f"UNITE train: creature {a.creature}  contract {S.creature_dir(a.creature) / 'contract.json'}  "
        f"interface {c['hashes']['interface_sha256'][:16]}  {env.n_obs} obs / {env.n_act} act  "
        f"envelope v{env.envelope['envelope_version']}",
        flush=True,
    )

    pcfg = PPOConfig()
    model = ActorCritic(env.n_obs, env.n_priv, env.n_act, pcfg).to(env.device)
    ppo = PPO(model, pcfg, env.N, env.n_obs, env.n_priv, env.n_act, env.device)
    start_it, env_steps, wall0 = 0, 0, 0.0
    if a.init and not (a.resume and (out / "latest.pt").exists()):
        ck = torch.load(a.init, map_location=env.device, weights_only=False)
        model.load_state_dict(ck["model"])
        if not a.keep_std:
            with torch.no_grad():  # re-open exploration for the new skill
                model.log_std.fill_(float(np.log(pcfg.init_std)))
        print(
            f"warm start: weights from {a.init} (iter {ck.get('iter')}, {ck.get('env_steps', 0):,} steps)", flush=True
        )
    if a.resume and (out / "latest.pt").exists():
        ck = torch.load(out / "latest.pt", map_location=env.device, weights_only=False)
        model.load_state_dict(ck["model"])
        ppo.opt.load_state_dict(ck["opt"])
        ppo.lr = ck.get("lr", pcfg.lr)
        start_it, env_steps, wall0 = ck["iter"], ck["env_steps"], ck["wall_s"]
        print(f"resumed from iter {start_it} ({env_steps:,} env steps)", flush=True)

    import importlib.metadata as md

    meta = {
        "creature": a.creature,
        "skill": a.skill,
        "commands": asdict(cfg.commands),
        "seed": a.seed,
        "num_envs": a.envs,
        "hardware": f"{torch.cuda.get_device_name(0)} / {platform.processor() or platform.machine()}",
        "mujoco_warp": md.version("mujoco-warp"),
        "git": _git_rev(),
        "init": str(a.init) if a.init else None,
        "head_target": head_target,
        "skill_name": a.skill_name,
        "iters": a.iters,
        "hard_cases": {
            "terrain_mix": [cfg.terrain.p_flat, cfg.terrain.p_slope],
            "terrain_lo_frac": [cfg.terrain.slope_lo_frac, cfg.terrain.rough_lo_frac],
            "push_interval_s": list(cfg.randomisation.push_interval_s),
            "push_bias": cfg.push_bias,
            "weight_overrides": a.weight,
        },
    }
    (out / "run.json").write_text(json.dumps(meta, indent=2) + "\n", encoding="utf-8")

    terms = list(cfg.weights)
    log_path = out / "train_log.csv"
    new_log = not (a.resume and log_path.exists())
    logf = open(log_path, "w" if new_log else "a", newline="", encoding="utf-8")
    writer = csv.writer(logf)
    if new_log:
        writer.writerow(
            ["iter", "env_steps", "wall_s", "mean_return", "mean_ep_len_s", "fall_rate"]
            + [f"r_{t}" for t in terms]
            + ["steps_per_s", "lr", "std", "kl"]
        )

    obs, priv = env.obs, env.privileged()
    t_start = time.time()
    ret_hist, len_hist, fall_hist = [], [], []
    sps = 0.0
    it = start_it
    ramp = max(1, int(round(a.curriculum_frac * a.iters)))
    for it in range(start_it + 1, a.iters + 1):
        t0 = time.time()
        env.level = min(1.0, it / ramp) if a.curriculum_frac > 0 else 1.0
        sums = {t: 0.0 for t in terms}
        for _ in range(pcfg.steps_per_env):
            act = ppo.act_sample(obs, priv)
            obs, rew, done, info = env.step(act)
            priv = env.privileged()
            ppo.record(rew, done, info["truncated"])
            for t in terms:
                sums[t] += float(info["terms"][t].mean())
            if "ep_return" in info:
                ret_hist += info["ep_return"].tolist()
                len_hist += info["ep_len"].tolist()
                fall_hist += info["ep_fallen"].float().tolist()
        stats = ppo.update(priv)
        env_steps += pcfg.steps_per_env * env.N
        dt = time.time() - t0
        sps = pcfg.steps_per_env * env.N / dt
        ret_hist, len_hist, fall_hist = ret_hist[-2000:], len_hist[-2000:], fall_hist[-2000:]
        mret = float(np.mean(ret_hist)) if ret_hist else 0.0
        mlen = float(np.mean(len_hist)) * env.control_dt if len_hist else 0.0
        frate = float(np.mean(fall_hist)) if fall_hist else 0.0
        wall = wall0 + time.time() - t_start
        writer.writerow(
            [it, env_steps, round(wall, 1), round(mret, 4), round(mlen, 3), round(frate, 4)]
            + [round(sums[t] / pcfg.steps_per_env, 6) for t in terms]
            + [int(sps), f"{stats['lr']:.2e}", round(stats["std"], 4), round(stats["kl"], 5)]
        )
        if a.app_progress:
            print(
                "@unite_progress "
                + json.dumps(
                    {
                        "iter": it,
                        "iters": a.iters,
                        "env_steps": env_steps,
                        "fall_rate": round(frate, 4),
                        "ep_len_s": round(mlen, 2),
                        "sps": int(sps),
                        "wall_s": round(wall, 1),
                        **(
                            {"head": round(sums["task_head_track"] / pcfg.steps_per_env / max(a.head_weight, 1e-9), 4)}
                            if head_target
                            else {}
                        ),
                    },
                    separators=(",", ":"),
                ),
                flush=True,
            )
        if it % a.log_every == 0 or it == a.iters:
            logf.flush()
            print(
                f"it {it:5d}  steps {env_steps / 1e6:8.1f}M  ret {mret:8.2f}  ep {mlen:5.1f}s  falls {frate:.2f}  "
                f"track {sums['track_lin_vel_xy'] / pcfg.steps_per_env:.3f}  "
                + (f"head {sums['task_head_track'] / pcfg.steps_per_env:.3f}  " if head_target else "")
                + f"{sps:,.0f} sps  "
                f"lr {stats['lr']:.1e}  std {stats['std']:.2f}",
                flush=True,
            )
        if it % a.save_every == 0 or it == a.iters:
            ck = {
                "model": model.state_dict(),
                "opt": ppo.opt.state_dict(),
                "lr": ppo.lr,
                "iter": it,
                "env_steps": env_steps,
                "wall_s": wall,
            }
            torch.save(ck, out / f"model_{it}.pt")
            torch.save(ck, out / "latest.pt")
    logf.close()

    # ---- export (R9, R10, R12)
    onnx_path = out / "policy.onnx"
    diff = export_onnx(model, env.n_obs, onnx_path)
    print(f"export: {onnx_path}  onnxruntime vs torch max |diff| {diff:.2e}", flush=True)
    if diff > 1e-5:
        raise SystemExit(f"R12: ONNX and trainer disagree by {diff:.2e} > 1e-5; not shipping")

    tier = next(t for t, n in TIER_FOR_STEPS if env_steps >= n)
    meta.update(
        {
            "tier": tier,
            "env_steps": env_steps,
            "wall_s": wall0 + time.time() - t_start,
            "steps_per_s": sps,
            "ramp_iters": ramp if a.curriculum_frac > 0 else 0,
            "full_envelope_iters": a.iters - (ramp if a.curriculum_frac > 0 else 0),
        }
    )
    del env, ppo
    torch.cuda.empty_cache()

    evals = {}
    if not a.no_eval:
        from .evaluate import evaluate

        print(f"evaluating {onnx_path.name} at every envelope corner ({a.eval_episodes} episodes each)", flush=True)
        if a.app_progress:
            print('@unite_progress {"phase":"evaluating"}', flush=True)
        evals = evaluate(
            onnx_path,
            EnvConfig(creature=a.creature, commands=cfg.commands, scene_dir=out / "scenes", head_target=head_target),
            a.eval_episodes,
        )
        (out / "eval.json").write_text(json.dumps(evals, indent=2) + "\n", encoding="utf-8")
    card_cfg = cfg
    env_for_card = UniteEnv(EnvConfig(creature=a.creature, num_envs=8, scene_dir=out / "scenes"))
    write_card(
        out,
        env_for_card,
        card_cfg,
        pcfg,
        meta,
        {
            k: {
                kk: v[kk]
                for kk in (
                    "episodes",
                    "falls_per_min",
                    "lin_vel_err_mps",
                    "peak_torque_frac",
                    "joint_limit_hits_per_min",
                    "head_err_deg_mean",
                    "head_err_deg_max",
                )
                if kk in v
            }
            for k, v in evals.items()
        },
    )
    del env_for_card

    code = run_guard(onnx_path, a.creature)
    sidecar = onnx_path.with_suffix(".json")
    if sidecar.exists():
        sc = json.loads(sidecar.read_text(encoding="utf-8"))
        # the brain's name in the run report and the brain store (the file stays policy.onnx)
        if meta.get("skill_name"):
            sc["policy_name"] = f"r1_head_{meta['skill_name']}" if head_target else meta["skill_name"]
        sc.update(
            {
                "command_ranges": {
                    "vx": list(cfg.commands.vx),
                    "vy": list(cfg.commands.vy),
                    "wz": list(cfg.commands.wz),
                },
                "gait_period_s": 0.8,
                **({"head_target_rad": head_target} if head_target else {}),
                "ort_vs_torch_max_abs_diff": diff,
                "provenance": {
                    "app": "PoRobotTrain",
                    "entrypoint": "robotcontrol.training.unite.train",
                    "git": meta["git"],
                    "env_steps": env_steps,
                    "tier": tier,
                    "train_log_sha256": hashlib.sha256(log_path.read_bytes()).hexdigest(),
                },
            }
        )
        sidecar.write_text(json.dumps(sc, indent=2) + "\n", encoding="utf-8")
        print(f"sidecar: portable={sc.get('portable')}  tier={tier}")
        for why in sc.get("not_portable_reasons") or []:
            print(f"  not portable: {why}")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
