from __future__ import annotations

import torch

from rt_robot_isaaclab.cpg import cpg_targets_rad, phase_features
from rt_robot_isaaclab.policy import ResidualPolicy, make_dummy_observation
from rt_robot_isaaclab.specs import ACTION_DIM, OBS_DIM, RESIDUAL_LIMIT_RAD


def main() -> None:
    device = "cuda:0" if torch.cuda.is_available() else "cpu"
    policy = ResidualPolicy().to(device)
    obs = make_dummy_observation(batch_size=8, device=device)
    actions = policy(obs)
    phases = torch.linspace(0.0, 6.0, 8, device=device)
    commands = torch.zeros((8, 3), device=device)
    commands[:, 0] = 0.2
    cpg_targets = cpg_targets_rad(phases, commands)
    phase_obs = phase_features(phases)

    assert obs.shape == (8, OBS_DIM)
    assert actions.shape == (8, ACTION_DIM)
    assert cpg_targets.shape == (8, ACTION_DIM)
    assert phase_obs.shape == (8, 2)
    assert torch.isfinite(actions).all()
    assert torch.isfinite(cpg_targets).all()
    assert torch.max(torch.abs(actions * RESIDUAL_LIMIT_RAD)) <= RESIDUAL_LIMIT_RAD + 1e-6

    print("smoke_policy ok")
    print(f"device={device}")
    print(f"obs_shape={tuple(obs.shape)} action_shape={tuple(actions.shape)}")


if __name__ == "__main__":
    main()

