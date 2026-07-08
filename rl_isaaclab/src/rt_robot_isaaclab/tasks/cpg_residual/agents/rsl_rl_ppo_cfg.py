from __future__ import annotations

from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlOnPolicyRunnerCfg, RslRlPpoActorCriticCfg, RslRlPpoAlgorithmCfg


def _make_actor_critic_cfg() -> RslRlPpoActorCriticCfg:
    kwargs = dict(
        init_noise_std=0.15,
        actor_hidden_dims=[128, 128],
        critic_hidden_dims=[128, 128],
        activation="elu",
    )
    try:
        return RslRlPpoActorCriticCfg(
            **kwargs,
            actor_obs_normalization=False,
            critic_obs_normalization=False,
        )
    except TypeError:
        return RslRlPpoActorCriticCfg(**kwargs)


@configclass
class RtRobotPPORunnerCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 48
    max_iterations = 100
    save_interval = 25
    experiment_name = "rt_robot_cpg_residual"
    obs_groups = {"policy": ["policy"], "critic": ["policy"]}
    clip_actions = 1.0
    policy = _make_actor_critic_cfg()
    algorithm = RslRlPpoAlgorithmCfg(
        value_loss_coef=1.0,
        use_clipped_value_loss=True,
        clip_param=0.2,
        entropy_coef=0.005,
        num_learning_epochs=3,
        num_mini_batches=4,
        learning_rate=1.0e-4,
        schedule="fixed",
        gamma=0.99,
        lam=0.95,
        desired_kl=0.02,
        max_grad_norm=1.0,
    )
