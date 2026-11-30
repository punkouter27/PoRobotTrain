"""R40: evaluate one exported ONNX at every envelope corner, on its own creature.

    .venv-train\\Scripts\\python.exe -m robotcontrol.training.unite.evaluate logs/unite/r1_walk

The *exported file* is what is evaluated (onnxruntime, CPU), not the torch weights, so the numbers describe
the artifact other apps will load. Each corner pins every parameter at nominal except the one the corner
names (``training-envelope.json`` -> ``eval.corners``), and runs ``episodes`` worlds for one full episode
each, auto-resetting after a fall so falls per minute are counted over the whole duration.

Metrics (per corner), with the definitions the card records:

* ``falls_per_min``            falls / simulated minutes
* ``lin_vel_err_mps``          mean |cmd_xy - v_xy| (heading frame) over steps >= 1 s after a command change,
                               excluding the 1 s after a fall/reset
* ``peak_torque_frac``         max over all steps and actuators of |force| / that world's force limit
* ``joint_limit_hits_per_min`` entries into the last 0.01 rad before a hard joint stop, per minute
* ``head_err_deg_mean/_max``   head skills only (``EnvConfig.head_target``): worst head joint's |q - target|,
                               mean and max over the same settled steps (PoRobotTrain's deploy gate, not R40)
"""

from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path
from typing import Dict

import numpy as np
import torch

from . import scene as S
from .env import Commands, EnvConfig, ObsNoise, Randomisation, UniteEnv

SETTLE_S = 1.0


def corner_config(name: str, spec: Dict, base: EnvConfig, episodes: int, seed: int) -> EnvConfig:
    r = Randomisation.nominal()
    noise_on = False
    noise = ObsNoise().scaled(0.0)
    terrain = S.TerrainSpec(n=4, only="flat", seed=seed)
    for k, v in spec.items():
        if k == "obs_noise":
            noise_on = True
            noise = ObsNoise()  # the envelope minimum std (dataclass defaults == obs_noise_min_std)
        elif k == "terrain_slope_max_deg":
            terrain = S.TerrainSpec(n=4, only="slope", slope_max_deg=float(v), seed=seed)
        elif k == "terrain_rough_max_m":
            terrain = S.TerrainSpec(n=4, only="rough", rough_max_m=float(v), seed=seed)
        elif k == "push_max_mps":
            r = replace(r, push_max_mps=(float(v), float(v)))
        else:
            r = replace(r, **{k: (float(v), float(v))})
    cfg = replace(base, num_envs=episodes, seed=seed, randomisation=r, obs_noise=noise, terrain=terrain)
    cfg._noise_on = noise_on  # type: ignore[attr-defined]
    return cfg


def run_corner(session, cfg: EnvConfig) -> Dict:
    env = UniteEnv(cfg)
    env.noise_on = bool(getattr(cfg, "_noise_on", False))
    N = env.N
    steps = env.max_steps
    falls = 0
    hits = 0
    err_sum, err_n = 0.0, 0
    peak = 0.0
    head_sum, head_max = 0.0, 0.0
    since_reset = torch.zeros(N, device=env.device)
    prev_hit = env.joint_limit_hits()
    obs = env.obs
    inp = session.get_inputs()[0].name
    for _ in range(steps):
        a = session.run(None, {inp: obs.detach().cpu().numpy().astype(np.float32)})[0]
        cmd = env.cmd.clone()
        obs, _r, done, info = env.step(torch.as_tensor(a, device=env.device))
        since_reset += env.control_dt
        v = env._v_heading()
        ok = (env.cmd_age >= SETTLE_S) & (since_reset >= SETTLE_S) & ~done
        e = (cmd[:, :2] - v[:, :2]).norm(dim=-1)
        err_sum += float(e[ok].sum())
        err_n += int(ok.sum())
        he = env.head_err_deg()
        head_sum += float(he[ok].sum())
        if ok.any():
            head_max = max(head_max, float(he[ok].max()))
        peak = max(peak, float(env.torque_frac().max()))
        hit = env.joint_limit_hits()
        hits += int((hit & ~prev_hit).sum())
        prev_hit = hit
        falls += int(info["terminated"].sum())
        since_reset = torch.where(done, torch.zeros_like(since_reset), since_reset)
    minutes = N * steps * env.control_dt / 60.0
    return {
        "episodes": int(N),
        "falls_per_min": round(falls / minutes, 4),
        "lin_vel_err_mps": round(err_sum / max(err_n, 1), 4),
        "peak_torque_frac": round(peak, 4),
        "joint_limit_hits_per_min": round(hits / minutes, 4),
        "falls": int(falls),
        "sim_minutes": round(minutes, 2),
        **(
            {"head_err_deg_mean": round(head_sum / max(err_n, 1), 3), "head_err_deg_max": round(head_max, 3)}
            if env.head_j.numel()
            else {}
        ),
    }


def evaluate(policy: Path, base: EnvConfig, episodes: int = 32, seed: int = 100) -> Dict[str, Dict]:
    import onnxruntime as ort

    env_def = S.load_envelope()
    if episodes < int(env_def["eval"]["episodes_min"]):
        raise SystemExit(f"episodes {episodes} < envelope minimum {env_def['eval']['episodes_min']}")
    session = ort.InferenceSession(str(policy), providers=["CPUExecutionProvider"])
    out = {}
    passing = env_def["eval"]["pass"]
    for name, spec in env_def["eval"]["corners"].items():
        res = run_corner(session, corner_config(name, spec, base, episodes, seed))
        ok = (
            res["falls_per_min"] <= passing["falls_per_min_max"]
            and res["lin_vel_err_mps"] <= passing["lin_vel_err_mps_max"]
            and res["peak_torque_frac"] <= passing["peak_torque_frac_max"]
            and res["joint_limit_hits_per_min"] <= passing["joint_limit_hits_per_min_max"]
        )
        res["pass"] = bool(ok)
        out[name] = res
        print(
            f"  {name:13s} {'PASS' if ok else 'FAIL'}  falls/min {res['falls_per_min']:.3f}  "
            f"vel err {res['lin_vel_err_mps']:.3f} m/s  peak torque {res['peak_torque_frac']:.2f}  "
            f"limit hits/min {res['joint_limit_hits_per_min']:.2f}"
            + (
                f"  head err {res['head_err_deg_mean']:.2f} / max {res['head_err_deg_max']:.1f} deg"
                if "head_err_deg_mean" in res
                else ""
            ),
            flush=True,
        )
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run_dir", type=Path)
    ap.add_argument("--episodes", type=int, default=32)
    ap.add_argument("--seed", type=int, default=100)
    a = ap.parse_args()
    meta = json.loads((a.run_dir / "run.json").read_text(encoding="utf-8"))
    base = EnvConfig(
        creature=meta["creature"],
        commands=Commands(**meta["commands"]),
        scene_dir=a.run_dir / "scenes",
        head_target=meta.get("head_target"),
    )
    res = evaluate(a.run_dir / "policy.onnx", base, a.episodes, a.seed)
    (a.run_dir / "eval.json").write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    print(f"all corners pass: {all(r['pass'] for r in res.values())}")
    return 0 if all(r["pass"] for r in res.values()) else 1


if __name__ == "__main__":
    raise SystemExit(main())
