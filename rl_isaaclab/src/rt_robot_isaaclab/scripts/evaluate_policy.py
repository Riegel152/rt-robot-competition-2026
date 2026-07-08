from __future__ import annotations

import argparse
import csv
import json
import os
from pathlib import Path

import torch

from rt_robot_isaaclab.isaac_paths import enable_local_urdf_importer, ensure_isaaclab_source_paths, make_local_gui_experience


def _set_command(core, vx: float, wz: float) -> None:
    core._commands[:, 0] = vx
    core._commands[:, 1] = 0.0
    core._commands[:, 2] = wz
    core._command_timer[:] = 0.0


def _scalar_mean(tensor) -> float:
    return float(tensor.mean().detach().cpu().item())


def _constant_actions(args, core):
    if args.constant_action is None:
        return None
    values = list(args.constant_action)
    if len(values) > core.action_space.shape[-1]:
        raise ValueError(f"--constant_action accepts at most {core.action_space.shape[-1]} values.")
    values += [0.0] * (core.action_space.shape[-1] - len(values))
    return torch.tensor(values, dtype=torch.float32, device=core.device).repeat(core.num_envs, 1)


def _resolve_leg_bodies(core) -> tuple[list[str], list[int], list[int], list[str]]:
    """Resolve per-leg body ids for contact and velocity diagnostics.

    The URDF has fixed FOOT links, but Isaac's importer may merge fixed joints.
    Prefer the foot body when it exists; otherwise fall back to the shank body.
    """

    leg_names = ["LF", "RF", "LH", "RH"]
    contact_body_ids: list[int] = []
    robot_body_ids: list[int] = []
    resolved_names: list[str] = []
    for leg in leg_names:
        candidates = [f"{leg}_FOOT", f"{leg}_shank", f"{leg}_.*"]
        contact_ids: list[int] = []
        contact_names: list[str] = []
        robot_ids: list[int] = []
        robot_names: list[str] = []
        for pattern in candidates:
            try:
                contact_ids, contact_names = core._contact_sensor.find_bodies(pattern)
                robot_ids, robot_names = core._robot.find_bodies(pattern)
            except Exception:
                contact_ids, contact_names, robot_ids, robot_names = [], [], [], []
            if contact_ids and robot_ids:
                break
        if not contact_ids or not robot_ids:
            raise RuntimeError(
                f"Could not resolve a contact/robot body for leg {leg}. "
                f"Robot bodies: {core._robot.body_names}"
            )
        contact_body_ids.append(int(contact_ids[0]))
        robot_body_ids.append(int(robot_ids[0]))
        resolved_names.append(str(robot_names[0]))
    return leg_names, contact_body_ids, robot_body_ids, resolved_names


def _expected_stance_mask(core, actions) -> object:
    import math
    import torch

    phase = core._phase
    duty = torch.full_like(phase, float(core.cfg.foot_ik_duty_factor))
    if core.cfg.action_mode == "cpg_param_residual" and float(core.cfg.cpg_param_duty_delta) != 0.0:
        scale = core._residual_action_scale[:, 0]
        if core.cfg.cpg_param_command_gate:
            gate_ref = max(abs(float(core.cfg.cpg_param_command_gate_reference)), 1e-6)
            gate_gamma = max(float(core.cfg.cpg_param_command_gate_gamma), 1e-6)
            gate = torch.pow((core._commands[:, 0].abs() / gate_ref).clamp(0.0, 1.0), gate_gamma)
            scale = scale * gate
        duty = (duty + actions[:, 3].clamp(-1.0, 1.0) * float(core.cfg.cpg_param_duty_delta) * scale).clamp(0.45, 0.85)

    leg_phase = torch.stack(
        (
            torch.remainder(phase + math.pi, 2.0 * math.pi),  # LF
            torch.remainder(phase, 2.0 * math.pi),  # RF
            torch.remainder(phase, 2.0 * math.pi),  # LH
            torch.remainder(phase + math.pi, 2.0 * math.pi),  # RH
        ),
        dim=1,
    )
    cycle = leg_phase / (2.0 * math.pi)
    return cycle < duty[:, None]


def _foot_diagnostic_sample(core, actions, leg_contact_ids: list[int], leg_robot_ids: list[int], threshold: float) -> dict[str, float]:
    import torch

    leg_names = ["LF", "RF", "LH", "RH"]
    forces = core._contact_sensor.data.net_forces_w_history[:, :, leg_contact_ids, :]
    force_norm = torch.linalg.norm(forces, dim=-1).max(dim=1)[0]
    contact = force_norm > threshold
    expected_stance = _expected_stance_mask(core, actions).to(contact.device)
    planar_vel = torch.linalg.norm(core._robot.data.body_lin_vel_w[:, leg_robot_ids, :2], dim=-1)
    contact_count = contact.float().sum(dim=1)

    sample: dict[str, float] = {
        "foot_contact_count": _scalar_mean(contact_count),
        "foot_all_contact_rate": _scalar_mean((contact_count >= 3.5).float()),
        "foot_no_contact_rate": _scalar_mean((contact_count <= 0.5).float()),
        "foot_diag_lf_rh_contact_rate": _scalar_mean((contact[:, 0] & contact[:, 3]).float()),
        "foot_diag_rf_lh_contact_rate": _scalar_mean((contact[:, 1] & contact[:, 2]).float()),
        "foot_mean_force": _scalar_mean(force_norm),
        "foot_max_force": float(force_norm.max().detach().cpu().item()),
        "foot_mean_planar_vel": _scalar_mean(planar_vel),
    }
    contact_weight = contact.float()
    sample["foot_contact_slip_speed"] = float(
        ((planar_vel * contact_weight).sum() / contact_weight.sum().clamp_min(1.0)).detach().cpu().item()
    )
    for index, leg in enumerate(leg_names):
        stance = expected_stance[:, index]
        swing = ~stance
        leg_contact = contact[:, index]
        leg_vel = planar_vel[:, index]
        leg_force = force_norm[:, index]
        sample[f"{leg}_contact_rate"] = _scalar_mean(leg_contact.float())
        sample[f"{leg}_expected_stance_rate"] = _scalar_mean(stance.float())
        sample[f"{leg}_stance_contact_rate"] = float(
            ((leg_contact & stance).float().sum() / stance.float().sum().clamp_min(1.0)).detach().cpu().item()
        )
        sample[f"{leg}_swing_contact_rate"] = float(
            ((leg_contact & swing).float().sum() / swing.float().sum().clamp_min(1.0)).detach().cpu().item()
        )
        sample[f"{leg}_contact_slip_speed"] = float(
            ((leg_vel * leg_contact.float()).sum() / leg_contact.float().sum().clamp_min(1.0)).detach().cpu().item()
        )
        sample[f"{leg}_mean_force"] = _scalar_mean(leg_force)
    return sample


def _make_foot_diagnostic_acc(leg_names: list[str]) -> dict[str, float]:
    acc: dict[str, float] = {
        "env_sample_count": 0.0,
        "foot_contact_count_sum": 0.0,
        "foot_all_contact_sum": 0.0,
        "foot_no_contact_sum": 0.0,
        "foot_diag_lf_rh_contact_sum": 0.0,
        "foot_diag_rf_lh_contact_sum": 0.0,
        "foot_force_sum": 0.0,
        "foot_max_force": 0.0,
        "foot_planar_vel_sum": 0.0,
        "foot_contact_slip_sum": 0.0,
        "foot_contact_slip_count": 0.0,
    }
    for leg in leg_names:
        acc[f"{leg}_contact_sum"] = 0.0
        acc[f"{leg}_expected_stance_sum"] = 0.0
        acc[f"{leg}_stance_total"] = 0.0
        acc[f"{leg}_stance_contact_sum"] = 0.0
        acc[f"{leg}_swing_total"] = 0.0
        acc[f"{leg}_swing_contact_sum"] = 0.0
        acc[f"{leg}_contact_slip_sum"] = 0.0
        acc[f"{leg}_contact_slip_count"] = 0.0
        acc[f"{leg}_force_sum"] = 0.0
    return acc


def _update_foot_diagnostic_acc(
    *,
    acc: dict[str, float],
    core,
    actions,
    leg_names: list[str],
    leg_contact_ids: list[int],
    leg_robot_ids: list[int],
    threshold: float,
) -> None:
    import torch

    forces = core._contact_sensor.data.net_forces_w_history[:, :, leg_contact_ids, :]
    force_norm = torch.linalg.norm(forces, dim=-1).max(dim=1)[0]
    contact = force_norm > threshold
    expected_stance = _expected_stance_mask(core, actions).to(contact.device)
    planar_vel = torch.linalg.norm(core._robot.data.body_lin_vel_w[:, leg_robot_ids, :2], dim=-1)
    contact_count = contact.float().sum(dim=1)
    env_count = float(contact.shape[0])

    acc["env_sample_count"] += env_count
    acc["foot_contact_count_sum"] += float(contact_count.sum().detach().cpu().item())
    acc["foot_all_contact_sum"] += float((contact_count >= 3.5).float().sum().detach().cpu().item())
    acc["foot_no_contact_sum"] += float((contact_count <= 0.5).float().sum().detach().cpu().item())
    acc["foot_diag_lf_rh_contact_sum"] += float((contact[:, 0] & contact[:, 3]).float().sum().detach().cpu().item())
    acc["foot_diag_rf_lh_contact_sum"] += float((contact[:, 1] & contact[:, 2]).float().sum().detach().cpu().item())
    acc["foot_force_sum"] += float(force_norm.sum().detach().cpu().item())
    acc["foot_max_force"] = max(acc["foot_max_force"], float(force_norm.max().detach().cpu().item()))
    acc["foot_planar_vel_sum"] += float(planar_vel.sum().detach().cpu().item())
    contact_weight = contact.float()
    acc["foot_contact_slip_sum"] += float((planar_vel * contact_weight).sum().detach().cpu().item())
    acc["foot_contact_slip_count"] += float(contact_weight.sum().detach().cpu().item())

    for index, leg in enumerate(leg_names):
        stance = expected_stance[:, index]
        swing = ~stance
        leg_contact = contact[:, index]
        leg_weight = leg_contact.float()
        acc[f"{leg}_contact_sum"] += float(leg_weight.sum().detach().cpu().item())
        acc[f"{leg}_expected_stance_sum"] += float(stance.float().sum().detach().cpu().item())
        acc[f"{leg}_stance_total"] += float(stance.float().sum().detach().cpu().item())
        acc[f"{leg}_stance_contact_sum"] += float((leg_contact & stance).float().sum().detach().cpu().item())
        acc[f"{leg}_swing_total"] += float(swing.float().sum().detach().cpu().item())
        acc[f"{leg}_swing_contact_sum"] += float((leg_contact & swing).float().sum().detach().cpu().item())
        acc[f"{leg}_contact_slip_sum"] += float((planar_vel[:, index] * leg_weight).sum().detach().cpu().item())
        acc[f"{leg}_contact_slip_count"] += float(leg_weight.sum().detach().cpu().item())
        acc[f"{leg}_force_sum"] += float(force_norm[:, index].sum().detach().cpu().item())


def _finalize_foot_diagnostics(acc: dict[str, float], leg_names: list[str]) -> dict[str, float]:
    env_count = max(acc["env_sample_count"], 1.0)
    result = {
        "foot_contact_count": acc["foot_contact_count_sum"] / env_count,
        "foot_all_contact_rate": acc["foot_all_contact_sum"] / env_count,
        "foot_no_contact_rate": acc["foot_no_contact_sum"] / env_count,
        "foot_diag_lf_rh_contact_rate": acc["foot_diag_lf_rh_contact_sum"] / env_count,
        "foot_diag_rf_lh_contact_rate": acc["foot_diag_rf_lh_contact_sum"] / env_count,
        "foot_mean_force": acc["foot_force_sum"] / (env_count * max(len(leg_names), 1)),
        "foot_max_force": acc["foot_max_force"],
        "foot_mean_planar_vel": acc["foot_planar_vel_sum"] / (env_count * max(len(leg_names), 1)),
        "foot_contact_slip_speed": acc["foot_contact_slip_sum"] / max(acc["foot_contact_slip_count"], 1.0),
    }
    for leg in leg_names:
        result[f"{leg}_contact_rate"] = acc[f"{leg}_contact_sum"] / env_count
        result[f"{leg}_expected_stance_rate"] = acc[f"{leg}_expected_stance_sum"] / env_count
        result[f"{leg}_stance_contact_rate"] = acc[f"{leg}_stance_contact_sum"] / max(
            acc[f"{leg}_stance_total"], 1.0
        )
        result[f"{leg}_swing_contact_rate"] = acc[f"{leg}_swing_contact_sum"] / max(acc[f"{leg}_swing_total"], 1.0)
        result[f"{leg}_contact_slip_speed"] = acc[f"{leg}_contact_slip_sum"] / max(
            acc[f"{leg}_contact_slip_count"], 1.0
        )
        result[f"{leg}_mean_force"] = acc[f"{leg}_force_sum"] / env_count
    return result


def main() -> None:
    if os.environ.get("OMNI_KIT_ACCEPT_EULA", "").upper() not in {"YES", "Y", "1", "TRUE"}:
        raise SystemExit("Set OMNI_KIT_ACCEPT_EULA=YES after you personally accept the NVIDIA Omniverse EULA.")

    ensure_isaaclab_source_paths()

    import tensordict  # noqa: F401
    from rsl_rl.runners import OnPolicyRunner

    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description="Evaluate a trained RT robot CPG residual policy without learning.")
    parser.add_argument("--task", default="RtRobot-CpgResidual-Direct-v0")
    parser.add_argument("--checkpoint", type=Path, default=None)
    parser.add_argument("--zero_policy", action="store_true", help="Run CPG-only targets with zero residual actions.")
    parser.add_argument("--num_envs", type=int, default=16)
    parser.add_argument("--steps", type=int, default=420)
    parser.add_argument("--settle_steps", type=int, default=120)
    parser.add_argument("--vx", type=float, nargs="+", default=[0.04, 0.06, 0.08])
    parser.add_argument("--wz", type=float, default=0.0)
    parser.add_argument("--cpg_target_scale", type=float, default=None)
    parser.add_argument("--cpg_target_scale_mode", choices=["full", "delta"], default=None)
    parser.add_argument("--residual_action_scale", type=float, default=None)
    parser.add_argument("--cpg_frequency_hz", type=float, default=None)
    parser.add_argument("--action_mode", choices=["joint_residual", "cpg_param_residual"], default=None)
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
    parser.add_argument("--foot_diagnostics", action="store_true", help="Log per-leg contact, stance/swing, and slip metrics.")
    parser.add_argument("--foot_contact_force_threshold", type=float, default=1.0)
    parser.add_argument(
        "--constant_action",
        type=float,
        nargs="+",
        default=None,
        help="Use a fixed action vector instead of PPO. Short vectors are padded with zeros.",
    )
    parser.add_argument("--output", type=Path, default=Path("logs/rl_isaaclab/eval/policy_eval.csv"))
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()

    if not args.zero_policy and args.constant_action is None and args.checkpoint is None:
        raise SystemExit("--checkpoint is required unless --zero_policy or --constant_action is set.")

    if not args.headless and not args.experience:
        args.experience = str(make_local_gui_experience())

    app_launcher = AppLauncher(args)
    simulation_app = app_launcher.app
    enable_local_urdf_importer()

    import gymnasium as gym
    import torch
    from isaaclab_tasks.utils import parse_env_cfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    import rt_robot_isaaclab.tasks  # noqa: F401
    from rt_robot_isaaclab.tasks.cpg_residual.agents.rsl_rl_ppo_cfg import RtRobotPPORunnerCfg

    raw_env = None
    wrapped_env = None
    try:
        env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs)
        if args.cpg_target_scale is not None:
            env_cfg.cpg_target_scale_range = (args.cpg_target_scale, args.cpg_target_scale)
        if args.cpg_target_scale_mode is not None:
            env_cfg.cpg_target_scale_mode = args.cpg_target_scale_mode
        if args.residual_action_scale is not None:
            env_cfg.residual_action_scale_range = (args.residual_action_scale, args.residual_action_scale)
        if args.cpg_frequency_hz is not None:
            env_cfg.cpg_frequency_hz = args.cpg_frequency_hz
        if args.action_mode is not None:
            env_cfg.action_mode = args.action_mode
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
        raw_env = gym.make(args.task, cfg=env_cfg, render_mode=None)
        wrapped_env = RslRlVecEnvWrapper(raw_env)
        core = wrapped_env.unwrapped
        leg_names: list[str] = []
        leg_contact_ids: list[int] = []
        leg_robot_ids: list[int] = []
        leg_body_names: list[str] = []
        if args.foot_diagnostics:
            leg_names, leg_contact_ids, leg_robot_ids, leg_body_names = _resolve_leg_bodies(core)
            print(
                "foot diagnostics bodies: "
                + ", ".join(f"{leg}={body}" for leg, body in zip(leg_names, leg_body_names)),
                flush=True,
            )

        policy = None
        constant_actions = _constant_actions(args, core)
        if not args.zero_policy and constant_actions is None:
            agent_cfg = RtRobotPPORunnerCfg()
            agent_cfg.device = args.device
            train_cfg = agent_cfg.to_dict()
            runner = OnPolicyRunner(wrapped_env, train_cfg, log_dir=None, device=args.device)
            runner.load(str(args.checkpoint), load_optimizer=False, map_location=args.device)
            policy = runner.get_inference_policy(device=args.device)

        rows: list[dict[str, float | int | str]] = []
        for vx in args.vx:
            obs, _ = wrapped_env.reset()
            core._phase[:] = 0.0
            _set_command(core, vx, args.wz)
            previous_actions = torch.zeros((core.num_envs, core.action_space.shape[-1]), device=core.device)

            samples: list[dict[str, float]] = []
            foot_diag_acc = _make_foot_diagnostic_acc(leg_names) if args.foot_diagnostics else None
            done_count = 0.0
            base_height_count = 0.0
            base_contact_count = 0.0
            tilt_count = 0.0
            timeout_count = 0.0
            for step in range(args.steps):
                with torch.inference_mode():
                    if args.zero_policy:
                        actions = torch.zeros(
                            (core.num_envs, core.action_space.shape[-1]),
                            dtype=torch.float32,
                            device=args.device,
                        )
                    elif constant_actions is not None:
                        actions = constant_actions
                    else:
                        actions = policy(obs.to(args.device))
                obs, _, dones, _ = wrapped_env.step(actions)
                _set_command(core, vx, args.wz)

                if step >= args.settle_steps:
                    root_lin = core._robot.data.root_lin_vel_b
                    root_ang = core._robot.data.root_ang_vel_b
                    root_pos = core._robot.data.root_pos_w
                    lin_error = torch.sqrt((root_lin[:, 0] - vx) ** 2 + root_lin[:, 1] ** 2)
                    action_rate = torch.sum(torch.square(actions.to(core.device) - previous_actions), dim=1)
                    samples.append(
                        {
                            "root_vx": _scalar_mean(root_lin[:, 0]),
                            "root_vy_abs": _scalar_mean(torch.abs(root_lin[:, 1])),
                            "root_wz": _scalar_mean(root_ang[:, 2]),
                            "root_wz_abs": _scalar_mean(torch.abs(root_ang[:, 2])),
                            "lin_vel_error": _scalar_mean(lin_error),
                            "base_height": _scalar_mean(root_pos[:, 2]),
                            "action_abs": _scalar_mean(torch.abs(actions)),
                            "action_0_step": _scalar_mean(actions[:, 0]),
                            "action_1_lift": _scalar_mean(actions[:, 1]),
                            "action_2_stance_z": _scalar_mean(actions[:, 2]),
                            "action_3_duty": _scalar_mean(actions[:, 3]),
                            "action_4_roll": _scalar_mean(actions[:, 4]),
                            "action_rate": _scalar_mean(action_rate),
                        }
                    )
                    if foot_diag_acc is not None:
                        _update_foot_diagnostic_acc(
                            acc=foot_diag_acc,
                            core=core,
                            actions=actions.to(core.device),
                            leg_names=leg_names,
                            leg_contact_ids=leg_contact_ids,
                            leg_robot_ids=leg_robot_ids,
                            threshold=args.foot_contact_force_threshold,
                        )
                    done_count += _scalar_mean(dones.float())
                    base_height_count += _scalar_mean(core._last_base_height_bad.float())
                    base_contact_count += _scalar_mean(core._last_base_contact.float())
                    tilt_count += _scalar_mean(core._last_tilt_bad.float())
                    timeout_count += _scalar_mean(core._last_timeout.float())
                previous_actions = actions.to(core.device).clone()

            count = max(1, len(samples))
            avg = {key: sum(item[key] for item in samples) / count for key in samples[0].keys()}
            if foot_diag_acc is not None:
                avg.update(_finalize_foot_diagnostics(foot_diag_acc, leg_names))
            row = {
                "checkpoint": str(args.checkpoint),
                "zero_policy": args.zero_policy,
                "constant_action": "" if args.constant_action is None else " ".join(str(x) for x in args.constant_action),
                "vx_cmd": vx,
                "wz_cmd": args.wz,
                "steps": args.steps,
                "settle_steps": args.settle_steps,
                "cpg_target_scale": args.cpg_target_scale,
                "cpg_target_scale_mode": args.cpg_target_scale_mode,
                "residual_action_scale": args.residual_action_scale,
                "cpg_frequency_hz": args.cpg_frequency_hz,
                "action_mode": args.action_mode,
                "foot_ik_step_max_m": args.foot_ik_step_max_m,
                "foot_ik_lift_max_m": args.foot_ik_lift_max_m,
                "foot_ik_min_step_m": args.foot_ik_min_step_m,
                "foot_ik_min_lift_m": args.foot_ik_min_lift_m,
                "foot_ik_front_step_scale": args.foot_ik_front_step_scale,
                "foot_ik_hind_step_scale": args.foot_ik_hind_step_scale,
                "foot_ik_left_step_scale": args.foot_ik_left_step_scale,
                "foot_ik_right_step_scale": args.foot_ik_right_step_scale,
                "foot_ik_duty_factor": args.foot_ik_duty_factor,
                "foot_ik_stance_z_m": args.foot_ik_stance_z_m,
                "foot_ik_command_reference": args.foot_ik_command_reference,
                "foot_ik_stance_direction": args.foot_ik_stance_direction,
                "cpg_param_step_delta_m": args.cpg_param_step_delta_m,
                "cpg_param_lift_delta_m": args.cpg_param_lift_delta_m,
                "cpg_param_stance_z_delta_m": args.cpg_param_stance_z_delta_m,
                "cpg_param_duty_delta": args.cpg_param_duty_delta,
                "cpg_param_roll_delta_rad": args.cpg_param_roll_delta_rad,
                "cpg_param_positive_step_lift": args.cpg_param_positive_step_lift,
                "cpg_param_command_gate": args.cpg_param_command_gate,
                "cpg_param_command_gate_reference": args.cpg_param_command_gate_reference,
                "cpg_param_command_gate_gamma": args.cpg_param_command_gate_gamma,
                "foot_diagnostics": args.foot_diagnostics,
                "foot_contact_force_threshold": args.foot_contact_force_threshold if args.foot_diagnostics else None,
                "foot_diag_body_names": ";".join(f"{leg}:{body}" for leg, body in zip(leg_names, leg_body_names)) if args.foot_diagnostics else "",
                "done_rate": done_count / count,
                "base_height_termination": base_height_count / count,
                "base_contact_termination": base_contact_count / count,
                "tilt_termination": tilt_count / count,
                "timeout_rate": timeout_count / count,
                **avg,
            }
            rows.append(row)

        summary = {
            "checkpoint": str(args.checkpoint),
            "zero_policy": args.zero_policy,
            "constant_action": "" if args.constant_action is None else " ".join(str(x) for x in args.constant_action),
            "cpg_target_scale": args.cpg_target_scale,
            "cpg_target_scale_mode": args.cpg_target_scale_mode,
            "residual_action_scale": args.residual_action_scale,
            "cpg_frequency_hz": args.cpg_frequency_hz,
            "action_mode": args.action_mode,
            "foot_ik_step_max_m": args.foot_ik_step_max_m,
            "foot_ik_lift_max_m": args.foot_ik_lift_max_m,
            "foot_ik_min_step_m": args.foot_ik_min_step_m,
            "foot_ik_min_lift_m": args.foot_ik_min_lift_m,
            "foot_ik_front_step_scale": args.foot_ik_front_step_scale,
            "foot_ik_hind_step_scale": args.foot_ik_hind_step_scale,
            "foot_ik_left_step_scale": args.foot_ik_left_step_scale,
            "foot_ik_right_step_scale": args.foot_ik_right_step_scale,
            "foot_ik_duty_factor": args.foot_ik_duty_factor,
            "foot_ik_stance_z_m": args.foot_ik_stance_z_m,
            "foot_ik_command_reference": args.foot_ik_command_reference,
            "foot_ik_stance_direction": args.foot_ik_stance_direction,
            "cpg_param_step_delta_m": args.cpg_param_step_delta_m,
            "cpg_param_lift_delta_m": args.cpg_param_lift_delta_m,
            "cpg_param_stance_z_delta_m": args.cpg_param_stance_z_delta_m,
            "cpg_param_duty_delta": args.cpg_param_duty_delta,
            "cpg_param_roll_delta_rad": args.cpg_param_roll_delta_rad,
            "cpg_param_positive_step_lift": args.cpg_param_positive_step_lift,
            "cpg_param_command_gate": args.cpg_param_command_gate,
            "cpg_param_command_gate_reference": args.cpg_param_command_gate_reference,
            "cpg_param_command_gate_gamma": args.cpg_param_command_gate_gamma,
            "foot_diagnostics": args.foot_diagnostics,
            "foot_contact_force_threshold": args.foot_contact_force_threshold if args.foot_diagnostics else None,
            "foot_diag_body_names": ";".join(f"{leg}:{body}" for leg, body in zip(leg_names, leg_body_names)) if args.foot_diagnostics else "",
            "mean_root_vx": sum(float(row["root_vx"]) for row in rows) / len(rows),
            "mean_root_wz": sum(float(row["root_wz"]) for row in rows) / len(rows),
            "mean_root_wz_abs": sum(float(row["root_wz_abs"]) for row in rows) / len(rows),
            "mean_lin_vel_error": sum(float(row["lin_vel_error"]) for row in rows) / len(rows),
            "mean_done_rate": sum(float(row["done_rate"]) for row in rows) / len(rows),
        }

        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w", newline="", encoding="utf-8") as f:
            fieldnames = list(rows[0].keys())
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
        args.output.with_suffix(".json").write_text(json.dumps({"summary": summary, "rows": rows}, indent=2), encoding="utf-8")

        print(json.dumps(summary, indent=2))
        print(f"wrote {args.output}")
    finally:
        if wrapped_env is not None:
            wrapped_env.close()
        elif raw_env is not None:
            raw_env.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
