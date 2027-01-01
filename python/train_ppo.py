"""
Minimal PPO training scaffold for Hoverslam AI using the pybind11 C++20 env.
Build module first:
    cmake -B build -DHOVERSLAM_BUILD_PYTHON=ON
    cmake --build build --target hoverslam_rl
"""

import numpy as np
import torch
import torch.nn as nn
from torch.distributions import Normal

try:
    import hoverslam_rl
except ImportError as exc:
    raise SystemExit(
        "Build the C++20 pybind11 extension first: "
        "cmake -B build -DHOVERSLAM_BUILD_PYTHON=ON && cmake --build build"
    ) from exc


class ActorCritic(nn.Module):
    def __init__(self, obs_dim: int = 13, act_dim: int = 6):
        super().__init__()
        self.net = nn.Sequential(
            nn.Linear(obs_dim, 128), nn.Tanh(),
            nn.Linear(128, 128), nn.Tanh(),
        )
        self.mu = nn.Linear(128, act_dim)
        self.log_std = nn.Parameter(torch.full((act_dim,), -0.5))
        self.val = nn.Linear(128, 1)

    def forward(self, x):
        h = self.net(x)
        return self.mu(h), self.log_std.exp(), self.val(h).squeeze(-1)


def train(episodes: int = 200, lr: float = 3e-4, gamma: float = 0.99):
    env = hoverslam_rl.HoverslamEnv()
    policy = ActorCritic()
    opt = torch.optim.Adam(policy.parameters(), lr=lr)

    for ep in range(1, episodes + 1):
        obs = torch.tensor(env.reset(20270000 + ep), dtype=torch.float32)
        logps, vals, rews = [], [], []
        done = False
        while not done:
            mu, std, v = policy(obs)
            dist = Normal(mu, std)
            act = dist.sample()
            logps.append(dist.log_prob(act).sum())
            vals.append(v)
            next_obs, r, done = env.step(act.detach().numpy().tolist(), repeat=10)
            rews.append(r)
            obs = torch.tensor(next_obs, dtype=torch.float32)

        returns = []
        G = 0.0
        for r in reversed(rews):
            G = r + gamma * G
            returns.insert(0, G)
        returns = torch.tensor(returns, dtype=torch.float32)
        vals_t = torch.stack(vals)
        logps_t = torch.stack(logps)
        adv = returns - vals_t.detach()

        loss = -(logps_t * adv).mean() + 0.5 * (returns - vals_t).pow(2).mean()
        opt.zero_grad()
        loss.backward()
        opt.step()

        if ep % 10 == 0:
            print(f"Episode {ep:4d} | Return: {sum(rews):8.2f} | Steps: {len(rews):4d}")


if __name__ == "__main__":
    train()
