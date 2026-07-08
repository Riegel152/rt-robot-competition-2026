from __future__ import annotations

import math
import os

import torch

import isaaclab.sim as sim_utils
from isaaclab.assets import Articulation
from isaaclab.envs import DirectRLEnv
from isaaclab.sensors import ContactSensor

from rt_robot_isaaclab.cpg import (
    foot_ik_cpg_param_residual_targets_rad,
    foot_ik_cpg_targets_rad,
    phase_features,
    scale_targets_around_stance,
    wrap_phase,
)
from rt_robot_isaaclab.specs import JOINT_NAMES

from .rt_robot_env_cfg import RtRobotCpgResidualEnvCfg


def _startup_log(message: str) -> None:
    if os.environ.get("RT_ROBOT_DEBUG_STARTUP", "").upper() in {"1", "Y", "YES", "TRUE"}:
        print(f"[rt_robot_env] {message}", flush=True)


class _LocalFlatTerrain:
    def __init__(self, *, num_envs: int, env_spacing: float, device: str, prim_path: str):
        self.prim_path = prim_path
        self.terrain_origins = None
        self.env_origins = self._compute_env_origins_grid(num_envs, env_spacing, device)

    @staticmethod
    def _compute_env_origins_grid(num_envs: int, env_spacing: float, device: str) -> torch.Tensor:
        env_origins = torch.zeros(num_envs, 3, device=device)
        num_rows = math.ceil(num_envs / int(math.sqrt(num_envs)))
        num_cols = math.ceil(num_envs / num_rows)
        ii, jj = torch.meshgrid(
            torch.arange(num_rows, device=device),
            torch.arange(num_cols, device=device),
            indexing="ij",
        )
        env_origins[:, 0] = -(ii.flatten()[:num_envs] - (num_rows - 1) / 2) * env_spacing
        env_origins[:, 1] = (jj.flatten()[:num_envs] - (num_cols - 1) / 2) * env_spacing
        return env_origins


class RtRobotCpgResidualEnv(DirectRLEnv):
    cfg: RtRobotCpgResidualEnvCfg

    def __init__(self, cfg: RtRobotCpgResidualEnvCfg, render_mode: str | None = None, **kwargs):
        _startup_log("DirectRLEnv init begin")
        super().__init__(cfg, render_mode, **kwargs)
        _startup_log("DirectRLEnv init done")
        self._joint_ids = self._resolve_joint_ids()
        _startup_log("joint ids resolved")
        num_envs = self.num_envs
        device = self.device
        self._actions = torch.zeros(num_envs, len(JOINT_NAMES), device=device)
        self._previous_actions = torch.zeros_like(self._actions)
        self._processed_targets = torch.zeros_like(self._actions)
        self._cpg_targets = torch.zeros_like(self._actions)
        self._cpg_target_scale = torch.ones(num_envs, 1, device=device)
        self._residual_action_scale = torch.ones(num_envs, 1, device=device)
        self._phase = torch.zeros(num_envs, device=device)
        self._commands = torch.zeros(num_envs, 3, device=device)
        self._command_timer = torch.zeros(num_envs, device=device)
        self._episode_sums = {
            key: torch.zeros(num_envs, dtype=torch.float32, device=device)
            for key in [
                "track_lin_vel_xy",
                "track_yaw_rate",
                "base_height",
                "upright",
                "tilt_margin",
                "speed_error",
                "relative_speed_error",
                "underspeed",
                "forward_vel",
                "overspeed",
                "reverse_vel",
                "lateral_vel",
                "yaw_drift",
                "yaw_abs",
                "standstill_vel",
                "flat_orientation",
                "z_vel",
                "ang_vel_xy",
                "action_l2",
                "action_rate",
                "cpg_param_step_boost",
                "cpg_param_negative_step",
                "cpg_param_shape_l2",
                "joint_vel",
                "joint_limit",
                "alive",
            ]
        }
        self._episode_info_sums = {
            key: torch.zeros(num_envs, dtype=torch.float32, device=device)
            for key in [
                "cmd_vx",
                "cmd_wz_abs",
                "root_vx",
                "root_wz_abs",
                "lin_vel_error",
                "speed_error",
                "underspeed",
                "overspeed",
                "reverse_vel",
                "lateral_vel",
                "standstill_vel",
                "yaw_rate_error",
                "cpg_target_scale",
                "residual_action_scale",
                "action_abs",
                "action_0_step",
                "action_1_lift",
                "action_2_stance_z",
                "action_3_duty",
                "action_4_roll",
                "cpg_param_step_boost",
                "cpg_param_negative_step",
                "cpg_param_shape_l2",
            ]
        }
        self._last_base_height_bad = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self._last_tilt_bad = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self._last_base_contact = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self._last_timeout = torch.zeros(num_envs, dtype=torch.bool, device=device)
        self._tilt_bad_steps = torch.zeros(num_envs, dtype=torch.int32, device=device)
        self._base_id, _ = self._contact_sensor.find_bodies("base")
        _startup_log("env init complete")

    def _setup_scene(self):
        _startup_log("setup_scene: create Articulation begin")
        self._robot = Articulation(self.cfg.robot)
        _startup_log("setup_scene: create Articulation done")
        self.scene.articulations["robot"] = self._robot
        _startup_log("setup_scene: create ContactSensor begin")
        self._contact_sensor = ContactSensor(self.cfg.contact_sensor)
        _startup_log("setup_scene: create ContactSensor done")
        self.scene.sensors["contact_sensor"] = self._contact_sensor
        self.cfg.terrain.num_envs = self.scene.cfg.num_envs
        self.cfg.terrain.env_spacing = self.scene.cfg.env_spacing
        ground_cfg = sim_utils.CuboidCfg(
            size=(200.0, 200.0, 0.02),
            collision_props=sim_utils.CollisionPropertiesCfg(),
            physics_material=self.cfg.terrain.physics_material,
        )
        ground_cfg.func(self.cfg.terrain.prim_path, ground_cfg, translation=(0.0, 0.0, -0.01))
        _startup_log("setup_scene: ground created")
        self._terrain = _LocalFlatTerrain(
            num_envs=self.scene.cfg.num_envs,
            env_spacing=self.scene.cfg.env_spacing,
            device=self.device,
            prim_path=self.cfg.terrain.prim_path,
        )
        _startup_log("setup_scene: clone_environments begin")
        self.scene.clone_environments(copy_from_source=False)
        _startup_log("setup_scene: clone_environments done")
        if self.device == "cpu":
            self.scene.filter_collisions(global_prim_paths=[self.cfg.terrain.prim_path])
        light_cfg = sim_utils.DomeLightCfg(intensity=1800.0, color=(0.75, 0.75, 0.75))
        light_cfg.func("/World/Light", light_cfg)
        _startup_log("setup_scene: complete")

    def _resolve_joint_ids(self) -> torch.Tensor:
        _startup_log("resolve_joint_ids begin")
        ids: list[int] = []
        for joint_name in JOINT_NAMES:
            joint_ids, _ = self._robot.find_joints(joint_name)
            if len(joint_ids) != 1:
                raise RuntimeError(f"Expected one joint named {joint_name}, found {joint_ids}.")
            ids.append(joint_ids[0])
        return torch.tensor(ids, device=self.device, dtype=torch.long)

    def _pre_physics_step(self, actions: torch.Tensor):
        self._previous_actions = self._actions.clone()
        self._actions = actions.clamp(-1.0, 1.0)
        self._phase = wrap_phase(self._phase + 2.0 * math.pi * self.cfg.cpg_frequency_hz * self.step_dt)
        self._command_timer += self.step_dt
        resample_ids = torch.nonzero(self._command_timer > self.cfg.command_resample_interval_s).flatten()
        if len(resample_ids) > 0:
            self._sample_commands(resample_ids)

        if self.cfg.action_mode == "cpg_param_residual":
            raw_cpg_targets = foot_ik_cpg_param_residual_targets_rad(
                self._phase,
                self._commands,
                self._actions,
                residual_scale=self._residual_action_scale[:, 0],
                step_max_m=self.cfg.foot_ik_step_max_m,
                lift_max_m=self.cfg.foot_ik_lift_max_m,
                min_step_m=self.cfg.foot_ik_min_step_m,
                min_lift_m=self.cfg.foot_ik_min_lift_m,
                front_step_scale=self.cfg.foot_ik_front_step_scale,
                hind_step_scale=self.cfg.foot_ik_hind_step_scale,
                left_step_scale=self.cfg.foot_ik_left_step_scale,
                right_step_scale=self.cfg.foot_ik_right_step_scale,
                duty_factor=self.cfg.foot_ik_duty_factor,
                stance_z_m=self.cfg.foot_ik_stance_z_m,
                command_reference=self.cfg.foot_ik_command_reference,
                stance_direction=self.cfg.foot_ik_stance_direction,
                step_delta_m=self.cfg.cpg_param_step_delta_m,
                lift_delta_m=self.cfg.cpg_param_lift_delta_m,
                stance_z_delta_m=self.cfg.cpg_param_stance_z_delta_m,
                duty_delta=self.cfg.cpg_param_duty_delta,
                roll_delta_rad=self.cfg.cpg_param_roll_delta_rad,
                positive_step_lift=self.cfg.cpg_param_positive_step_lift,
                command_gate=self.cfg.cpg_param_command_gate,
                command_gate_reference=self.cfg.cpg_param_command_gate_reference,
                command_gate_gamma=self.cfg.cpg_param_command_gate_gamma,
            )
            self._cpg_targets = self._scale_cpg_targets(raw_cpg_targets)
            residual = torch.zeros_like(self._actions)
        elif self.cfg.action_mode == "joint_residual":
            raw_cpg_targets = foot_ik_cpg_targets_rad(
                self._phase,
                self._commands,
                step_max_m=self.cfg.foot_ik_step_max_m,
                lift_max_m=self.cfg.foot_ik_lift_max_m,
                min_step_m=self.cfg.foot_ik_min_step_m,
                min_lift_m=self.cfg.foot_ik_min_lift_m,
                front_step_scale=self.cfg.foot_ik_front_step_scale,
                hind_step_scale=self.cfg.foot_ik_hind_step_scale,
                left_step_scale=self.cfg.foot_ik_left_step_scale,
                right_step_scale=self.cfg.foot_ik_right_step_scale,
                duty_factor=self.cfg.foot_ik_duty_factor,
                stance_z_m=self.cfg.foot_ik_stance_z_m,
                command_reference=self.cfg.foot_ik_command_reference,
                stance_direction=self.cfg.foot_ik_stance_direction,
            )
            self._cpg_targets = self._scale_cpg_targets(raw_cpg_targets)
            residual = self._actions * self.cfg.residual_action_scale_rad * self._residual_action_scale
        else:
            raise ValueError(f"Unknown action_mode: {self.cfg.action_mode}")
        default_pos = self._robot.data.default_joint_pos[:, self._joint_ids]
        lower = self._robot.data.soft_joint_pos_limits[:, self._joint_ids, 0]
        upper = self._robot.data.soft_joint_pos_limits[:, self._joint_ids, 1]
        self._processed_targets = torch.clamp(default_pos + self._cpg_targets + residual, lower, upper)

    def _apply_action(self):
        self._robot.set_joint_position_target(self._processed_targets, joint_ids=self._joint_ids)

    def _scale_cpg_targets(self, targets: torch.Tensor) -> torch.Tensor:
        if self.cfg.cpg_target_scale_mode == "full":
            return targets * self._cpg_target_scale
        if self.cfg.cpg_target_scale_mode == "delta":
            return scale_targets_around_stance(
                targets,
                self._phase,
                self._cpg_target_scale,
                stance_z_m=self.cfg.foot_ik_stance_z_m,
            )
        raise ValueError(f"Unknown cpg_target_scale_mode: {self.cfg.cpg_target_scale_mode}")

    def _get_observations(self) -> dict:
        joint_pos = self._robot.data.joint_pos[:, self._joint_ids]
        joint_vel = self._robot.data.joint_vel[:, self._joint_ids]
        default_pos = self._robot.data.default_joint_pos[:, self._joint_ids]
        obs = torch.cat(
            (
                self._robot.data.root_lin_vel_b,
                self._robot.data.root_ang_vel_b,
                self._robot.data.projected_gravity_b,
                self._commands,
                joint_pos - default_pos,
                joint_vel,
                phase_features(self._phase),
                self._cpg_targets,
                self._previous_actions,
            ),
            dim=-1,
        )
        return {"policy": obs}

    def _get_rewards(self) -> torch.Tensor:
        lin_vel_error = torch.sum(torch.square(self._commands[:, :2] - self._robot.data.root_lin_vel_b[:, :2]), dim=1)
        yaw_error = torch.square(self._commands[:, 2] - self._robot.data.root_ang_vel_b[:, 2])
        yaw_abs = torch.abs(self._robot.data.root_ang_vel_b[:, 2])
        base_height_error = torch.square(self._robot.data.root_pos_w[:, 2] - self.cfg.nominal_base_height)
        base_height = torch.exp(-base_height_error / (2.0 * self.cfg.base_height_reward_std**2))
        projected_up = torch.clamp(-self._robot.data.projected_gravity_b[:, 2], min=-1.0, max=1.0)
        upright = torch.clamp(projected_up, min=0.0, max=1.0)
        tilt_margin = torch.square(torch.relu(self.cfg.tilt_reward_projected_up_min - projected_up))
        flat_error = torch.sum(torch.square(self._robot.data.projected_gravity_b[:, :2]), dim=1)
        z_vel_error = torch.square(self._robot.data.root_lin_vel_b[:, 2])
        ang_xy_error = torch.sum(torch.square(self._robot.data.root_ang_vel_b[:, :2]), dim=1)
        action_l2 = torch.sum(torch.square(self._actions), dim=1)
        action_rate = torch.sum(torch.square(self._actions - self._previous_actions), dim=1)
        root_vx_forward = torch.clamp(self._robot.data.root_lin_vel_b[:, 0], min=0.0)
        cmd_vx_forward = torch.clamp(self._commands[:, 0], min=0.0)
        forward_progress = torch.minimum(root_vx_forward, cmd_vx_forward)
        overspeed = torch.relu(root_vx_forward - cmd_vx_forward)
        underspeed = torch.relu(cmd_vx_forward - root_vx_forward)
        reverse_vel = torch.relu(-self._robot.data.root_lin_vel_b[:, 0])
        lateral_vel = torch.abs(self._robot.data.root_lin_vel_b[:, 1])
        standstill_cmd = (
            (torch.abs(self._commands[:, 0]) < self.cfg.standstill_command_threshold)
            & (torch.abs(self._commands[:, 1]) < self.cfg.standstill_command_threshold)
            & (torch.abs(self._commands[:, 2]) < self.cfg.standstill_command_threshold)
        )
        standstill_vel = torch.where(
            standstill_cmd,
            torch.linalg.norm(self._robot.data.root_lin_vel_b[:, :2], dim=1)
            + torch.abs(self._robot.data.root_ang_vel_b[:, 2]),
            torch.zeros_like(root_vx_forward),
        )
        speed_error = torch.abs(root_vx_forward - cmd_vx_forward)
        speed_error_denom = torch.clamp(cmd_vx_forward, min=self.cfg.command_vx_range[0])
        relative_speed_error = speed_error / speed_error_denom
        if self.cfg.action_mode == "cpg_param_residual":
            moving_cmd = (cmd_vx_forward > self.cfg.standstill_command_threshold).float()
            underspeed_ratio = torch.clamp(underspeed / speed_error_denom, min=0.0, max=1.0)
            cpg_param_step_boost = torch.relu(self._actions[:, 0]) * underspeed_ratio * moving_cmd
            cpg_param_negative_step = torch.relu(-self._actions[:, 0]) * moving_cmd
            cpg_param_shape_l2 = torch.sum(torch.square(self._actions[:, 2:5]), dim=1) * moving_cmd
        else:
            cpg_param_step_boost = torch.zeros_like(root_vx_forward)
            cpg_param_negative_step = torch.zeros_like(root_vx_forward)
            cpg_param_shape_l2 = torch.zeros_like(root_vx_forward)
        joint_vel = torch.sum(torch.square(self._robot.data.joint_vel[:, self._joint_ids]), dim=1)
        limits = self._robot.data.soft_joint_pos_limits[:, self._joint_ids, :]
        joint_pos = self._robot.data.joint_pos[:, self._joint_ids]
        near_lower = joint_pos < (limits[:, :, 0] + 0.05)
        near_upper = joint_pos > (limits[:, :, 1] - 0.05)
        joint_limit = torch.sum((near_lower | near_upper).float(), dim=1)

        rewards = {
            "track_lin_vel_xy": torch.exp(-lin_vel_error / (self.cfg.lin_vel_tracking_std**2)) * self.cfg.lin_vel_reward_scale * self.step_dt,
            "track_yaw_rate": torch.exp(-yaw_error / (self.cfg.yaw_rate_tracking_std**2)) * self.cfg.yaw_rate_reward_scale * self.step_dt,
            "base_height": base_height * self.cfg.base_height_reward_scale * self.step_dt,
            "upright": upright * self.cfg.upright_reward_scale * self.step_dt,
            "tilt_margin": tilt_margin * self.cfg.tilt_margin_reward_scale * self.step_dt,
            "speed_error": speed_error * self.cfg.speed_error_reward_scale * self.step_dt,
            "relative_speed_error": relative_speed_error * self.cfg.relative_speed_error_reward_scale * self.step_dt,
            "underspeed": underspeed * self.cfg.underspeed_reward_scale * self.step_dt,
            "forward_vel": forward_progress * self.cfg.forward_vel_reward_scale * self.step_dt,
            "overspeed": overspeed * self.cfg.overspeed_reward_scale * self.step_dt,
            "reverse_vel": reverse_vel * self.cfg.reverse_vel_reward_scale * self.step_dt,
            "lateral_vel": lateral_vel * self.cfg.lateral_vel_reward_scale * self.step_dt,
            "yaw_drift": yaw_error * self.cfg.yaw_drift_reward_scale * self.step_dt,
            "yaw_abs": yaw_abs * self.cfg.yaw_abs_reward_scale * self.step_dt,
            "standstill_vel": standstill_vel * self.cfg.standstill_vel_reward_scale * self.step_dt,
            "flat_orientation": flat_error * self.cfg.flat_orientation_reward_scale * self.step_dt,
            "z_vel": z_vel_error * self.cfg.z_vel_reward_scale * self.step_dt,
            "ang_vel_xy": ang_xy_error * self.cfg.ang_vel_xy_reward_scale * self.step_dt,
            "action_l2": action_l2 * self.cfg.action_l2_reward_scale * self.step_dt,
            "action_rate": action_rate * self.cfg.action_rate_reward_scale * self.step_dt,
            "cpg_param_step_boost": cpg_param_step_boost * self.cfg.cpg_param_step_boost_reward_scale * self.step_dt,
            "cpg_param_negative_step": cpg_param_negative_step * self.cfg.cpg_param_negative_step_reward_scale * self.step_dt,
            "cpg_param_shape_l2": cpg_param_shape_l2 * self.cfg.cpg_param_shape_l2_reward_scale * self.step_dt,
            "joint_vel": joint_vel * self.cfg.joint_vel_reward_scale * self.step_dt,
            "joint_limit": joint_limit * self.cfg.joint_limit_reward_scale * self.step_dt,
            "alive": torch.ones_like(lin_vel_error) * self.cfg.alive_reward_scale * self.step_dt,
        }
        for key, value in rewards.items():
            self._episode_sums[key] += value
        infos = {
            "cmd_vx": self._commands[:, 0],
            "cmd_wz_abs": torch.abs(self._commands[:, 2]),
            "root_vx": self._robot.data.root_lin_vel_b[:, 0],
            "root_wz_abs": torch.abs(self._robot.data.root_ang_vel_b[:, 2]),
            "lin_vel_error": torch.sqrt(lin_vel_error),
            "speed_error": speed_error,
            "underspeed": underspeed,
            "overspeed": overspeed,
            "reverse_vel": reverse_vel,
            "lateral_vel": lateral_vel,
            "standstill_vel": standstill_vel,
            "yaw_rate_error": torch.sqrt(yaw_error),
            "cpg_target_scale": self._cpg_target_scale[:, 0],
            "residual_action_scale": self._residual_action_scale[:, 0],
            "action_abs": torch.mean(torch.abs(self._actions), dim=1),
            "action_0_step": self._actions[:, 0],
            "action_1_lift": self._actions[:, 1],
            "action_2_stance_z": self._actions[:, 2],
            "action_3_duty": self._actions[:, 3],
            "action_4_roll": self._actions[:, 4],
            "cpg_param_step_boost": cpg_param_step_boost,
            "cpg_param_negative_step": cpg_param_negative_step,
            "cpg_param_shape_l2": cpg_param_shape_l2,
        }
        for key, value in infos.items():
            self._episode_info_sums[key] += value * self.step_dt
        return torch.sum(torch.stack(list(rewards.values())), dim=0)

    def _get_dones(self) -> tuple[torch.Tensor, torch.Tensor]:
        time_out = self.episode_length_buf >= self.max_episode_length - 1
        grace_steps = max(1, int(self.cfg.termination_grace_s / self.step_dt))
        tilt_hold_steps = max(1, int(self.cfg.tilt_termination_hold_s / self.step_dt))
        past_grace = self.episode_length_buf > grace_steps
        base_height_bad = self._robot.data.root_pos_w[:, 2] < self.cfg.base_height_min
        projected_up = -self._robot.data.projected_gravity_b[:, 2]
        raw_tilt_bad = (projected_up < self.cfg.projected_gravity_z_min) & past_grace
        self._tilt_bad_steps = torch.where(
            raw_tilt_bad,
            self._tilt_bad_steps + 1,
            torch.zeros_like(self._tilt_bad_steps),
        )
        tilt_bad = self._tilt_bad_steps >= tilt_hold_steps
        base_forces = self._contact_sensor.data.net_forces_w_history[:, :, self._base_id]
        base_contact = torch.any(
            torch.max(torch.norm(base_forces, dim=-1), dim=1)[0] > self.cfg.base_contact_force_threshold,
            dim=1,
        )
        base_height_bad = base_height_bad & past_grace
        base_contact = base_contact & past_grace
        died = base_height_bad | tilt_bad | base_contact
        self._last_base_height_bad = base_height_bad
        self._last_tilt_bad = tilt_bad
        self._last_base_contact = base_contact
        self._last_timeout = time_out
        return died, time_out

    def _reset_idx(self, env_ids: torch.Tensor | None):
        _startup_log("reset_idx begin")
        if env_ids is None or len(env_ids) == self.num_envs:
            env_ids = self._robot._ALL_INDICES
        self._robot.reset(env_ids)
        super()._reset_idx(env_ids)
        self.episode_length_buf[env_ids] = 0

        joint_pos = self._robot.data.default_joint_pos[env_ids]
        joint_vel = self._robot.data.default_joint_vel[env_ids]
        default_root_state = self._robot.data.default_root_state[env_ids].clone()
        default_root_state[:, :3] += self._terrain.env_origins[env_ids]
        self._robot.write_root_pose_to_sim(default_root_state[:, :7], env_ids)
        self._robot.write_root_velocity_to_sim(default_root_state[:, 7:], env_ids)
        self._robot.write_joint_state_to_sim(joint_pos, joint_vel, None, env_ids)

        self._phase[env_ids] = torch.rand(len(env_ids), device=self.device) * 2.0 * math.pi
        self._actions[env_ids] = 0.0
        self._previous_actions[env_ids] = 0.0
        self._tilt_bad_steps[env_ids] = 0
        self._sample_action_scales(env_ids)
        self._sample_commands(env_ids)

        extras = {}
        for key in self._episode_sums.keys():
            extras[f"Episode_Reward/{key}"] = torch.mean(self._episode_sums[key][env_ids]) / self.max_episode_length_s
            self._episode_sums[key][env_ids] = 0.0
        for key in self._episode_info_sums.keys():
            extras[f"Episode_Info/{key}"] = torch.mean(self._episode_info_sums[key][env_ids]) / self.max_episode_length_s
            self._episode_info_sums[key][env_ids] = 0.0
        extras["Episode_Termination/base_height"] = torch.mean(self._last_base_height_bad[env_ids].float())
        extras["Episode_Termination/tilt"] = torch.mean(self._last_tilt_bad[env_ids].float())
        extras["Episode_Termination/base_contact"] = torch.mean(self._last_base_contact[env_ids].float())
        extras["Episode_Termination/timeout"] = torch.mean(self._last_timeout[env_ids].float())
        self.extras["log"] = extras
        _startup_log("reset_idx done")

    def _sample_commands(self, env_ids: torch.Tensor):
        env_count = len(env_ids)
        normal_vx = torch.empty(env_count, device=self.device).uniform_(*self.cfg.command_vx_range)
        low_vx = torch.empty(env_count, device=self.device).uniform_(*self.cfg.low_speed_vx_range)
        low_speed_mask = torch.rand(env_count, device=self.device) < self.cfg.low_speed_command_probability
        self._commands[env_ids, 0] = torch.where(low_speed_mask, low_vx, normal_vx)
        self._commands[env_ids, 1] = torch.empty(len(env_ids), device=self.device).uniform_(*self.cfg.command_vy_range)
        self._commands[env_ids, 2] = torch.empty(len(env_ids), device=self.device).uniform_(*self.cfg.command_wz_range)
        stand_mask = torch.rand(len(env_ids), device=self.device) < self.cfg.stand_command_probability
        if torch.any(stand_mask):
            self._commands[env_ids[stand_mask]] = 0.0
        self._command_timer[env_ids] = 0.0

    def _sample_action_scales(self, env_ids: torch.Tensor):
        self._cpg_target_scale[env_ids, 0] = self._sample_scale_range(self.cfg.cpg_target_scale_range, len(env_ids))
        self._residual_action_scale[env_ids, 0] = self._sample_scale_range(
            self.cfg.residual_action_scale_range,
            len(env_ids),
        )

    def _sample_scale_range(self, value_range: tuple[float, float], count: int) -> torch.Tensor:
        low, high = value_range
        if high < low:
            raise ValueError(f"Invalid scale range: {value_range}")
        if abs(high - low) < 1e-6:
            return torch.full((count,), float(low), dtype=torch.float32, device=self.device)
        return torch.empty(count, dtype=torch.float32, device=self.device).uniform_(float(low), float(high))
