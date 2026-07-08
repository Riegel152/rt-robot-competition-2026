from __future__ import annotations

import argparse
import os
import platform
from pathlib import Path

from rt_robot_isaaclab.isaac_paths import enable_local_urdf_importer, ensure_isaaclab_source_paths, make_local_gui_experience


class _TensorDictRslRlCompatWrapper:
    """Adapt older Isaac Lab RSL-RL wrappers to newer TensorDict-based rsl_rl."""

    def __init__(self, env):
        self.env = env

    def __getattr__(self, name):
        return getattr(self.env, name)

    @staticmethod
    def _to_tensordict(obs):
        from tensordict import TensorDict

        if isinstance(obs, TensorDict):
            return obs
        if isinstance(obs, tuple):
            obs = obs[0]
        if isinstance(obs, dict):
            if "policy" not in obs:
                raise KeyError(f"Expected a 'policy' observation, got keys: {list(obs.keys())}")
            policy_obs = obs["policy"]
            return TensorDict(obs, batch_size=[policy_obs.shape[0]], device=policy_obs.device)
        return TensorDict({"policy": obs}, batch_size=[obs.shape[0]], device=obs.device)

    def get_observations(self):
        return self._to_tensordict(self.env.get_observations())

    def reset(self):
        result = self.env.reset()
        if isinstance(result, tuple):
            obs, extras = result
            return self._to_tensordict(obs), extras
        return self._to_tensordict(result)

    def step(self, actions):
        obs, rewards, dones, extras = self.env.step(actions)
        return self._to_tensordict(obs), rewards, dones, extras

    def close(self):
        return self.env.close()


def main() -> None:
    if os.environ.get("OMNI_KIT_ACCEPT_EULA", "").upper() not in {"YES", "Y", "1", "TRUE"}:
        raise SystemExit("Set OMNI_KIT_ACCEPT_EULA=YES after you personally accept the NVIDIA Omniverse EULA.")

    ensure_isaaclab_source_paths()

    # On Windows, loading tensordict/rsl_rl after any Kit-facing Isaac import can
    # cause a native access violation. Preload only the low-level RL library
    # before importing AppLauncher. Linux does not need this workaround, and some
    # lab machines only have rsl_rl installed.
    if platform.system() == "Windows":
        import tensordict  # noqa: F401
    from rsl_rl.runners import OnPolicyRunner

    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description="Train RT robot CPG residual policy with RSL-RL.")
    parser.add_argument("--task", default="RtRobot-CpgResidual-Direct-v0")
    parser.add_argument("--num_envs", type=int, default=32)
    parser.add_argument("--max_iterations", type=int, default=100)
    parser.add_argument("--log_dir", type=Path, default=Path("logs/rl_isaaclab/rt_robot_cpg_residual"))
    parser.add_argument(
        "--rl_device",
        default=None,
        help="Device for the PPO policy/update. Defaults to --device. Use --device cpu --rl_device cuda:0 when GPU PhysX is unavailable.",
    )
    parser.add_argument("--resume_checkpoint", type=Path, default=None, help="Optional RSL-RL checkpoint to continue training from.")
    parser.add_argument("--no_resume_optimizer", action="store_true", help="Resume weights only and reset PPO optimizer state.")
    parser.add_argument(
        "--use_cached_usd",
        action="store_true",
        help="Load the cached USD asset directly when it already exists instead of importing the URDF on startup.",
    )
    parser.add_argument(
        "--randomize_episode_start",
        action="store_true",
        help="Randomize initial episode lengths after the environment is stable.",
    )
    parser.add_argument(
        "--sim2sim_randomization",
        action="store_true",
        help="Randomize CPG and residual magnitudes for a more conservative sim2sim transfer policy.",
    )
    parser.add_argument(
        "--sim2sim_conservative_rewards",
        action="store_true",
        help="Penalize large residual actions and yaw drift more strongly for sim2sim transfer experiments.",
    )
    parser.add_argument("--cpg_target_scale_range", type=float, nargs=2, default=None)
    parser.add_argument("--cpg_target_scale_mode", choices=["full", "delta"], default=None)
    parser.add_argument("--residual_action_scale_range", type=float, nargs=2, default=None)
    parser.add_argument("--cpg_frequency_hz", type=float, default=None)
    parser.add_argument("--action_mode", choices=["joint_residual", "cpg_param_residual"], default=None)
    parser.add_argument("--command_vx_range", type=float, nargs=2, default=None)
    parser.add_argument("--stand_command_probability", type=float, default=None)
    parser.add_argument("--foot_ik_step_max_m", type=float, default=None)
    parser.add_argument("--foot_ik_lift_max_m", type=float, default=None)
    parser.add_argument("--foot_ik_min_step_m", type=float, default=None)
    parser.add_argument("--foot_ik_min_lift_m", type=float, default=None)
    parser.add_argument("--foot_ik_front_step_scale", type=float, default=None)
    parser.add_argument("--foot_ik_hind_step_scale", type=float, default=None)
    parser.add_argument("--foot_ik_left_step_scale", type=float, default=None)
    parser.add_argument("--foot_ik_right_step_scale", type=float, default=None)
    parser.add_argument("--foot_ik_duty_factor", type=float, default=None)
    parser.add_argument("--foot_ik_stance_z_m", type=float, default=None)
    parser.add_argument("--foot_ik_command_reference", type=float, default=None)
    parser.add_argument("--foot_ik_stance_direction", type=float, choices=[-1.0, 1.0], default=None)
    parser.add_argument("--cpg_param_step_delta_m", type=float, default=None)
    parser.add_argument("--cpg_param_lift_delta_m", type=float, default=None)
    parser.add_argument("--cpg_param_stance_z_delta_m", type=float, default=None)
    parser.add_argument("--cpg_param_duty_delta", type=float, default=None)
    parser.add_argument("--cpg_param_roll_delta_rad", type=float, default=None)
    parser.add_argument("--cpg_param_positive_step_lift", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--cpg_param_command_gate", action=argparse.BooleanOptionalAction, default=None)
    parser.add_argument("--cpg_param_command_gate_reference", type=float, default=None)
    parser.add_argument("--cpg_param_command_gate_gamma", type=float, default=None)
    parser.add_argument("--action_l2_reward_scale", type=float, default=None)
    parser.add_argument("--lin_vel_reward_scale", type=float, default=None)
    parser.add_argument("--speed_error_reward_scale", type=float, default=None)
    parser.add_argument("--relative_speed_error_reward_scale", type=float, default=None)
    parser.add_argument("--forward_vel_reward_scale", type=float, default=None)
    parser.add_argument("--underspeed_reward_scale", type=float, default=None)
    parser.add_argument("--overspeed_reward_scale", type=float, default=None)
    parser.add_argument("--reverse_vel_reward_scale", type=float, default=None)
    parser.add_argument("--lateral_vel_reward_scale", type=float, default=None)
    parser.add_argument("--yaw_abs_reward_scale", type=float, default=None)
    parser.add_argument("--yaw_drift_reward_scale", type=float, default=None)
    parser.add_argument("--standstill_vel_reward_scale", type=float, default=None)
    parser.add_argument("--standstill_command_threshold", type=float, default=None)
    parser.add_argument("--action_rate_reward_scale", type=float, default=None)
    parser.add_argument("--cpg_param_step_boost_reward_scale", type=float, default=None)
    parser.add_argument("--cpg_param_negative_step_reward_scale", type=float, default=None)
    parser.add_argument("--cpg_param_shape_l2_reward_scale", type=float, default=None)
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    rl_device = args.rl_device or args.device

    if not args.headless and not args.experience:
        args.experience = str(make_local_gui_experience())

    use_cached_usd = False
    if args.use_cached_usd:
        from rt_robot_isaaclab.specs import ASSET_USD_PATH

        if ASSET_USD_PATH.exists():
            os.environ["RT_ROBOT_USE_CACHED_USD"] = "1"
            use_cached_usd = True
            print(f"[rt_robot] using cached USD: {ASSET_USD_PATH}", flush=True)
        else:
            print(f"[rt_robot] cached USD not found, falling back to URDF import: {ASSET_USD_PATH}", flush=True)

    print("[rt_robot] launching Isaac app", flush=True)
    app_launcher = AppLauncher(args)
    simulation_app = app_launcher.app
    print("[rt_robot] Isaac app ready", flush=True)
    if not use_cached_usd:
        print("[rt_robot] enabling local URDF importer", flush=True)
        enable_local_urdf_importer()
        print("[rt_robot] local URDF importer ready", flush=True)

    import gymnasium as gym
    from isaaclab_tasks.utils import parse_env_cfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    import rt_robot_isaaclab.tasks  # noqa: F401
    from rt_robot_isaaclab.tasks.cpg_residual.agents.rsl_rl_ppo_cfg import RtRobotPPORunnerCfg

    print("[rt_robot] parsing environment config", flush=True)
    env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs)
    print(f"[rt_robot] sim_device={args.device} rl_device={rl_device}", flush=True)
    if args.sim2sim_randomization:
        env_cfg.cpg_target_scale_range = (0.45, 1.0)
        env_cfg.residual_action_scale_range = (0.3, 1.0)
    if args.sim2sim_conservative_rewards:
        env_cfg.action_l2_reward_scale = -0.02
        env_cfg.yaw_abs_reward_scale = -2.4
        env_cfg.yaw_drift_reward_scale = -24.0
    if args.cpg_target_scale_range is not None:
        env_cfg.cpg_target_scale_range = tuple(args.cpg_target_scale_range)
    if args.cpg_target_scale_mode is not None:
        env_cfg.cpg_target_scale_mode = args.cpg_target_scale_mode
    if args.residual_action_scale_range is not None:
        env_cfg.residual_action_scale_range = tuple(args.residual_action_scale_range)
    if args.cpg_frequency_hz is not None:
        env_cfg.cpg_frequency_hz = args.cpg_frequency_hz
    if args.action_mode is not None:
        env_cfg.action_mode = args.action_mode
    if args.command_vx_range is not None:
        env_cfg.command_vx_range = tuple(args.command_vx_range)
    if args.stand_command_probability is not None:
        env_cfg.stand_command_probability = args.stand_command_probability
    if args.foot_ik_step_max_m is not None:
        env_cfg.foot_ik_step_max_m = args.foot_ik_step_max_m
    if args.foot_ik_lift_max_m is not None:
        env_cfg.foot_ik_lift_max_m = args.foot_ik_lift_max_m
    if args.foot_ik_min_step_m is not None:
        env_cfg.foot_ik_min_step_m = args.foot_ik_min_step_m
    if args.foot_ik_min_lift_m is not None:
        env_cfg.foot_ik_min_lift_m = args.foot_ik_min_lift_m
    if args.foot_ik_front_step_scale is not None:
        env_cfg.foot_ik_front_step_scale = args.foot_ik_front_step_scale
    if args.foot_ik_hind_step_scale is not None:
        env_cfg.foot_ik_hind_step_scale = args.foot_ik_hind_step_scale
    if args.foot_ik_left_step_scale is not None:
        env_cfg.foot_ik_left_step_scale = args.foot_ik_left_step_scale
    if args.foot_ik_right_step_scale is not None:
        env_cfg.foot_ik_right_step_scale = args.foot_ik_right_step_scale
    if args.foot_ik_duty_factor is not None:
        env_cfg.foot_ik_duty_factor = args.foot_ik_duty_factor
    if args.foot_ik_stance_z_m is not None:
        env_cfg.foot_ik_stance_z_m = args.foot_ik_stance_z_m
    if args.foot_ik_command_reference is not None:
        env_cfg.foot_ik_command_reference = args.foot_ik_command_reference
    if args.foot_ik_stance_direction is not None:
        env_cfg.foot_ik_stance_direction = args.foot_ik_stance_direction
    if args.cpg_param_step_delta_m is not None:
        env_cfg.cpg_param_step_delta_m = args.cpg_param_step_delta_m
    if args.cpg_param_lift_delta_m is not None:
        env_cfg.cpg_param_lift_delta_m = args.cpg_param_lift_delta_m
    if args.cpg_param_stance_z_delta_m is not None:
        env_cfg.cpg_param_stance_z_delta_m = args.cpg_param_stance_z_delta_m
    if args.cpg_param_duty_delta is not None:
        env_cfg.cpg_param_duty_delta = args.cpg_param_duty_delta
    if args.cpg_param_roll_delta_rad is not None:
        env_cfg.cpg_param_roll_delta_rad = args.cpg_param_roll_delta_rad
    if args.cpg_param_positive_step_lift is not None:
        env_cfg.cpg_param_positive_step_lift = args.cpg_param_positive_step_lift
    if args.cpg_param_command_gate is not None:
        env_cfg.cpg_param_command_gate = args.cpg_param_command_gate
    if args.cpg_param_command_gate_reference is not None:
        env_cfg.cpg_param_command_gate_reference = args.cpg_param_command_gate_reference
    if args.cpg_param_command_gate_gamma is not None:
        env_cfg.cpg_param_command_gate_gamma = args.cpg_param_command_gate_gamma
    if args.action_l2_reward_scale is not None:
        env_cfg.action_l2_reward_scale = args.action_l2_reward_scale
    if args.lin_vel_reward_scale is not None:
        env_cfg.lin_vel_reward_scale = args.lin_vel_reward_scale
    if args.speed_error_reward_scale is not None:
        env_cfg.speed_error_reward_scale = args.speed_error_reward_scale
    if args.relative_speed_error_reward_scale is not None:
        env_cfg.relative_speed_error_reward_scale = args.relative_speed_error_reward_scale
    if args.forward_vel_reward_scale is not None:
        env_cfg.forward_vel_reward_scale = args.forward_vel_reward_scale
    if args.underspeed_reward_scale is not None:
        env_cfg.underspeed_reward_scale = args.underspeed_reward_scale
    if args.overspeed_reward_scale is not None:
        env_cfg.overspeed_reward_scale = args.overspeed_reward_scale
    if args.reverse_vel_reward_scale is not None:
        env_cfg.reverse_vel_reward_scale = args.reverse_vel_reward_scale
    if args.lateral_vel_reward_scale is not None:
        env_cfg.lateral_vel_reward_scale = args.lateral_vel_reward_scale
    if args.yaw_abs_reward_scale is not None:
        env_cfg.yaw_abs_reward_scale = args.yaw_abs_reward_scale
    if args.yaw_drift_reward_scale is not None:
        env_cfg.yaw_drift_reward_scale = args.yaw_drift_reward_scale
    if args.standstill_vel_reward_scale is not None:
        env_cfg.standstill_vel_reward_scale = args.standstill_vel_reward_scale
    if args.standstill_command_threshold is not None:
        env_cfg.standstill_command_threshold = args.standstill_command_threshold
    if args.action_rate_reward_scale is not None:
        env_cfg.action_rate_reward_scale = args.action_rate_reward_scale
    if args.cpg_param_step_boost_reward_scale is not None:
        env_cfg.cpg_param_step_boost_reward_scale = args.cpg_param_step_boost_reward_scale
    if args.cpg_param_negative_step_reward_scale is not None:
        env_cfg.cpg_param_negative_step_reward_scale = args.cpg_param_negative_step_reward_scale
    if args.cpg_param_shape_l2_reward_scale is not None:
        env_cfg.cpg_param_shape_l2_reward_scale = args.cpg_param_shape_l2_reward_scale
    print("[rt_robot] creating gym environment", flush=True)
    env = gym.make(args.task, cfg=env_cfg, render_mode=None)
    print("[rt_robot] wrapping environment for RSL-RL", flush=True)
    env = RslRlVecEnvWrapper(env)
    env = _TensorDictRslRlCompatWrapper(env)

    agent_cfg = RtRobotPPORunnerCfg()
    agent_cfg.max_iterations = args.max_iterations
    agent_cfg.device = rl_device
    train_cfg = agent_cfg.to_dict()

    args.log_dir.mkdir(parents=True, exist_ok=True)
    print(f"[rt_robot] creating PPO runner in {args.log_dir}", flush=True)
    runner = OnPolicyRunner(env, train_cfg, log_dir=str(args.log_dir), device=rl_device)
    if args.resume_checkpoint is not None:
        print(f"[rt_robot] loading checkpoint: {args.resume_checkpoint}", flush=True)
        runner.load(str(args.resume_checkpoint), load_optimizer=not args.no_resume_optimizer, map_location=rl_device)
    print(f"[rt_robot] learning for {args.max_iterations} iterations", flush=True)
    runner.learn(num_learning_iterations=args.max_iterations, init_at_random_ep_len=args.randomize_episode_start)
    print("[rt_robot] training complete", flush=True)

    env.close()
    simulation_app.close()


if __name__ == "__main__":
    main()
