from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

import torch
from torch import nn

from rt_robot_isaaclab.policy import ResidualPolicy, make_dummy_observation
from rt_robot_isaaclab.specs import ACTION_DIM, CONFIG_DIR, OBS_DIM


class RslActorPolicy(nn.Module):
    """RSL-RL actor export wrapper with deployment-side action clipping."""

    def __init__(self, obs_dim: int = OBS_DIM, action_dim: int = ACTION_DIM):
        super().__init__()
        self.actor = nn.Sequential(
            nn.Linear(obs_dim, 128),
            nn.ELU(),
            nn.Linear(128, 128),
            nn.ELU(),
            nn.Linear(128, action_dim),
        )

    def forward(self, obs: torch.Tensor) -> torch.Tensor:
        return torch.clamp(self.actor(obs), -1.0, 1.0)


def _load_policy(checkpoint: Path | None) -> nn.Module:
    if checkpoint is None:
        return ResidualPolicy()

    state = torch.load(checkpoint, map_location="cpu")
    if isinstance(state, dict) and "model_state_dict" in state:
        state = state["model_state_dict"]

    if isinstance(state, dict) and any(key.startswith("actor.") for key in state):
        policy = RslActorPolicy()
        actor_state = {key.removeprefix("actor."): value for key, value in state.items() if key.startswith("actor.")}
        policy.actor.load_state_dict(actor_state)
        return policy

    policy = ResidualPolicy()
    policy.load_state_dict(state)
    return policy


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--checkpoint", type=Path, default=None, help="Optional ResidualPolicy or RSL-RL checkpoint.")
    parser.add_argument("--output", type=Path, default=Path("exports/untrained_residual_policy.onnx"))
    args = parser.parse_args()

    policy = _load_policy(args.checkpoint)
    policy.eval()

    args.output.parent.mkdir(parents=True, exist_ok=True)
    dummy = make_dummy_observation(batch_size=1)
    torch.onnx.export(
        policy,
        dummy,
        args.output,
        input_names=["obs"],
        output_names=["residual_action"],
        dynamic_axes={"obs": {0: "batch"}, "residual_action": {0: "batch"}},
        opset_version=17,
        dynamo=False,
    )

    spec_out = args.output.with_name("obs_spec.json")
    joint_out = args.output.with_name("joint_order.yaml")
    shutil.copy2(CONFIG_DIR / "obs_spec.json", spec_out)
    shutil.copy2(CONFIG_DIR / "joint_order.yaml", joint_out)

    print(json.dumps({"exported": str(args.output), "obs_dim": OBS_DIM}, indent=2))


if __name__ == "__main__":
    main()
