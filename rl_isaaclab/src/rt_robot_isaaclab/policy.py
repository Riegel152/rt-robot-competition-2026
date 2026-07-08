from __future__ import annotations

import torch
from torch import nn

from .specs import ACTION_DIM, OBS_DIM


class ResidualPolicy(nn.Module):
    """Small MLP policy used for export and RK3588 deployment tests."""

    def __init__(self, obs_dim: int = OBS_DIM, action_dim: int = ACTION_DIM, hidden_dims: tuple[int, ...] = (128, 128)):
        super().__init__()
        layers: list[nn.Module] = []
        last_dim = obs_dim
        for hidden_dim in hidden_dims:
            layers.append(nn.Linear(last_dim, hidden_dim))
            layers.append(nn.ELU())
            last_dim = hidden_dim
        layers.append(nn.Linear(last_dim, action_dim))
        layers.append(nn.Tanh())
        self.net = nn.Sequential(*layers)

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return self.net(obs)


def make_dummy_observation(batch_size: int = 4, device: str = "cpu") -> torch.Tensor:
    obs = torch.zeros((batch_size, OBS_DIM), dtype=torch.float32, device=device)
    obs[:, 8] = 1.0
    return obs

