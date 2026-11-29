"""PPO on the GPU for UNITE brains: plain-MLP actor (exported), privileged critic (never exported).

The actor sees only the contract's 131 floats and has no normaliser (R9: normalisation is not allowed in the
graph, and the contract declares ``normalizer.kind = none``). The critic additionally sees true base velocity,
height above ground, floor friction and latency; it exists only during training.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
from typing import Dict, List

import torch
import torch.nn as nn


@dataclass
class PPOConfig:
    steps_per_env: int = 24
    epochs: int = 5
    minibatches: int = 4
    gamma: float = 0.99
    lam: float = 0.95
    clip: float = 0.2
    value_coef: float = 1.0
    entropy_coef: float = 0.005
    lr: float = 1e-3
    desired_kl: float = 0.01
    max_grad_norm: float = 1.0
    init_std: float = 0.8
    actor_hidden: List[int] = field(default_factory=lambda: [512, 256, 128])
    critic_hidden: List[int] = field(default_factory=lambda: [512, 256, 128])

    def as_dict(self) -> Dict:
        return asdict(self)


def mlp(n_in: int, hidden: List[int], n_out: int) -> nn.Sequential:
    layers: List[nn.Module] = []
    d = n_in
    for h in hidden:
        layers += [nn.Linear(d, h), nn.ELU()]
        d = h
    layers.append(nn.Linear(d, n_out))
    return nn.Sequential(*layers)


class ActorCritic(nn.Module):
    def __init__(self, n_obs: int, n_priv: int, n_act: int, cfg: PPOConfig):
        super().__init__()
        self.actor = mlp(n_obs, cfg.actor_hidden, n_act)
        self.critic = mlp(n_priv, cfg.critic_hidden, 1)
        self.log_std = nn.Parameter(torch.full((n_act,), float(torch.log(torch.tensor(cfg.init_std)))))
        with torch.no_grad():  # small last layer: start near the default pose
            self.actor[-1].weight.mul_(0.01)
            self.actor[-1].bias.zero_()

    def dist(self, obs: torch.Tensor) -> torch.distributions.Normal:
        mu = self.actor(obs)
        return torch.distributions.Normal(mu, self.log_std.exp().expand_as(mu))

    def value(self, priv: torch.Tensor) -> torch.Tensor:
        return self.critic(priv).squeeze(-1)


class ExportActor(nn.Module):
    """The deterministic mean: what the ONNX contains, and nothing else."""

    def __init__(self, actor: nn.Sequential):
        super().__init__()
        self.net = actor

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.net(obs)


class PPO:
    def __init__(self, model: ActorCritic, cfg: PPOConfig, n_envs: int, n_obs: int, n_priv: int, n_act: int,
                 device):
        self.m, self.cfg, self.dev = model, cfg, device
        self.opt = torch.optim.Adam(model.parameters(), lr=cfg.lr)
        self.lr = cfg.lr
        T, N = cfg.steps_per_env, n_envs
        z = lambda *s: torch.zeros(*s, device=device)  # noqa: E731
        self.obs, self.priv, self.act = z(T, N, n_obs), z(T, N, n_priv), z(T, N, n_act)
        self.logp, self.val, self.rew, self.done = z(T, N), z(T, N), z(T, N), z(T, N)
        self.mu, self.sigma = z(T, N, n_act), z(T, N, n_act)
        self.t = 0

    @torch.no_grad()
    def act_sample(self, obs, priv):
        d = self.m.dist(obs)
        a = d.sample()
        t = self.t
        self.obs[t], self.priv[t], self.act[t] = obs, priv, a
        self.logp[t] = d.log_prob(a).sum(-1)
        self.val[t] = self.m.value(priv)
        self.mu[t], self.sigma[t] = d.mean, d.stddev
        return a

    @torch.no_grad()
    def record(self, reward, done, time_outs):
        t = self.t
        # bootstrap the value through a time-out (truncation is not failure, R36)
        self.rew[t] = reward + self.cfg.gamma * self.val[t] * time_outs.float()
        self.done[t] = done.float()
        self.t += 1

    @torch.no_grad()
    def _gae(self, last_priv):
        c = self.cfg
        T = self.t
        adv = torch.zeros_like(self.rew)
        last = self.m.value(last_priv)
        gae = torch.zeros_like(last)
        for t in reversed(range(T)):
            nv = last if t == T - 1 else self.val[t + 1]
            nonterm = 1.0 - self.done[t]
            delta = self.rew[t] + c.gamma * nv * nonterm - self.val[t]
            gae = delta + c.gamma * c.lam * nonterm * gae
            adv[t] = gae
        ret = adv + self.val
        return adv, ret

    def update(self, last_priv) -> Dict[str, float]:
        c = self.cfg
        adv, ret = self._gae(last_priv)
        T, N = self.t, self.rew.shape[1]
        B = T * N
        flat = lambda x: x[:T].reshape(B, *x.shape[2:])  # noqa: E731
        obs, priv, act = flat(self.obs), flat(self.priv), flat(self.act)
        logp_old, val_old, mu_old, sig_old = flat(self.logp), flat(self.val), flat(self.mu), flat(self.sigma)
        adv, ret = adv[:T].reshape(B), ret[:T].reshape(B)
        adv = (adv - adv.mean()) / (adv.std() + 1e-8)
        mb = B // c.minibatches
        stats = {"loss_pi": 0.0, "loss_v": 0.0, "entropy": 0.0, "kl": 0.0}
        n = 0
        for _ in range(c.epochs):
            perm = torch.randperm(B, device=self.dev)
            for k in range(c.minibatches):
                idx = perm[k * mb : (k + 1) * mb]
                d = self.m.dist(obs[idx])
                logp = d.log_prob(act[idx]).sum(-1)
                with torch.no_grad():  # analytic KL to the rollout policy, for the adaptive learning rate
                    s0, s1 = sig_old[idx], d.stddev
                    kl = (torch.log(s1 / s0) + (s0 ** 2 + (mu_old[idx] - d.mean) ** 2) / (2 * s1 ** 2) - 0.5)
                    kl = kl.sum(-1).mean()
                    if kl > 2 * c.desired_kl:
                        self.lr = max(1e-5, self.lr / 1.5)
                    elif 0 < kl < c.desired_kl / 2:
                        self.lr = min(1e-2, self.lr * 1.5)
                    for g in self.opt.param_groups:
                        g["lr"] = self.lr
                ratio = torch.exp(logp - logp_old[idx])
                a = adv[idx]
                l_pi = -torch.min(ratio * a, ratio.clamp(1 - c.clip, 1 + c.clip) * a).mean()
                v = self.m.value(priv[idx])
                v_clip = val_old[idx] + (v - val_old[idx]).clamp(-c.clip, c.clip)
                l_v = torch.max((v - ret[idx]) ** 2, (v_clip - ret[idx]) ** 2).mean()
                ent = d.entropy().sum(-1).mean()
                loss = l_pi + c.value_coef * l_v - c.entropy_coef * ent
                self.opt.zero_grad(set_to_none=True)
                loss.backward()
                nn.utils.clip_grad_norm_(self.m.parameters(), c.max_grad_norm)
                self.opt.step()
                stats["loss_pi"] += float(l_pi)
                stats["loss_v"] += float(l_v)
                stats["entropy"] += float(ent)
                stats["kl"] += float(kl)
                n += 1
        self.t = 0
        out = {k: v / n for k, v in stats.items()}
        out["lr"] = self.lr
        out["std"] = float(self.m.log_std.exp().mean())
        return out
