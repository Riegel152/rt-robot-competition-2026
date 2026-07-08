from __future__ import annotations

import os

import isaaclab.sim as sim_utils
from isaaclab.actuators import ImplicitActuatorCfg
from isaaclab.assets import ArticulationCfg
from isaaclab.envs import DirectRLEnvCfg
from isaaclab.scene import InteractiveSceneCfg
from isaaclab.sensors import ContactSensorCfg
from isaaclab.sim import SimulationCfg
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.utils import configclass

from rt_robot_isaaclab.cpg import (
    CPG_PARAM_DUTY_DELTA,
    CPG_PARAM_LIFT_DELTA_M,
    CPG_PARAM_ROLL_DELTA_RAD,
    CPG_PARAM_STANCE_Z_DELTA_M,
    CPG_PARAM_STEP_DELTA_M,
    FOOT_IK_MIN_LIFT_M,
    FOOT_IK_MIN_STEP_M,
    FOOT_IK_FRONT_STEP_SCALE,
    FOOT_IK_HIND_STEP_SCALE,
    FOOT_IK_LEFT_STEP_SCALE,
    FOOT_IK_RIGHT_STEP_SCALE,
)
from rt_robot_isaaclab.specs import ACTION_DIM, ASSET_URDF_PATH, ASSET_USD_CACHE_DIR, ASSET_USD_PATH, JOINT_NAMES, OBS_DIM


def _make_robot_spawn_cfg():
    use_cached_usd = os.environ.get("RT_ROBOT_USE_CACHED_USD", "").upper() in {"1", "Y", "YES", "TRUE"}
    if use_cached_usd and ASSET_USD_PATH.exists():
        return sim_utils.UsdFileCfg(
            usd_path=str(ASSET_USD_PATH),
            activate_contact_sensors=True,
        )

    return sim_utils.UrdfFileCfg(
        asset_path=str(ASSET_URDF_PATH),
        usd_dir=str(ASSET_USD_CACHE_DIR),
        fix_base=False,
        merge_fixed_joints=True,
        self_collision=False,
        collision_from_visuals=False,
        activate_contact_sensors=True,
        replace_cylinders_with_capsules=True,
        joint_drive=sim_utils.UrdfFileCfg.JointDriveCfg(
            target_type="position",
            drive_type="force",
            gains=sim_utils.UrdfFileCfg.JointDriveCfg.PDGainsCfg(stiffness=38.0, damping=2.5),
        ),
    )


@configclass
class RtRobotCpgResidualEnvCfg(DirectRLEnvCfg):
    episode_length_s = 10.0
    decimation = 4
    action_space = ACTION_DIM
    observation_space = OBS_DIM
    state_space = 0

    sim: SimulationCfg = SimulationCfg(
        dt=1 / 200,
        render_interval=decimation,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=0.8,
            restitution=0.0,
        ),
    )

    terrain = TerrainImporterCfg(
        prim_path="/World/ground",
        terrain_type="plane",
        collision_group=-1,
        physics_material=sim_utils.RigidBodyMaterialCfg(
            friction_combine_mode="multiply",
            restitution_combine_mode="multiply",
            static_friction=1.0,
            dynamic_friction=0.8,
            restitution=0.0,
        ),
        debug_vis=False,
    )

    scene: InteractiveSceneCfg = InteractiveSceneCfg(num_envs=32, env_spacing=1.5, replicate_physics=True)

    robot: ArticulationCfg = ArticulationCfg(
        prim_path="/World/envs/env_.*/Robot",
        spawn=_make_robot_spawn_cfg(),
        init_state=ArticulationCfg.InitialStateCfg(
            pos=(0.0, 0.0, 0.36),
            joint_pos={name: 0.0 for name in JOINT_NAMES},
        ),
        actuators={
            "hts25l_position": ImplicitActuatorCfg(
                joint_names_expr=[".*"],
                effort_limit_sim=7.0,
                velocity_limit_sim=5.0,
                stiffness=38.0,
                damping=2.5,
                armature=0.01,
                friction=0.02,
            )
        },
    )

    contact_sensor: ContactSensorCfg = ContactSensorCfg(
        prim_path="/World/envs/env_.*/Robot/.*",
        history_length=3,
        update_period=0.005,
        track_air_time=True,
    )

    cpg_frequency_hz = 1.0
    action_mode = "cpg_param_residual"
    cpg_target_scale_range = (0.6, 0.6)
    cpg_target_scale_mode = "delta"
    foot_ik_step_max_m = 0.05
    foot_ik_lift_max_m = 0.012
    foot_ik_min_step_m = FOOT_IK_MIN_STEP_M
    foot_ik_min_lift_m = FOOT_IK_MIN_LIFT_M
    foot_ik_front_step_scale = FOOT_IK_FRONT_STEP_SCALE
    foot_ik_hind_step_scale = FOOT_IK_HIND_STEP_SCALE
    foot_ik_left_step_scale = FOOT_IK_LEFT_STEP_SCALE
    foot_ik_right_step_scale = FOOT_IK_RIGHT_STEP_SCALE
    foot_ik_duty_factor = 0.55
    foot_ik_stance_z_m = -0.300
    foot_ik_command_reference = 0.06
    foot_ik_stance_direction = -1.0
    cpg_param_step_delta_m = CPG_PARAM_STEP_DELTA_M
    cpg_param_lift_delta_m = CPG_PARAM_LIFT_DELTA_M
    cpg_param_stance_z_delta_m = CPG_PARAM_STANCE_Z_DELTA_M
    cpg_param_duty_delta = CPG_PARAM_DUTY_DELTA
    cpg_param_roll_delta_rad = CPG_PARAM_ROLL_DELTA_RAD
    cpg_param_positive_step_lift = True
    cpg_param_command_gate = False
    cpg_param_command_gate_reference = 0.08
    cpg_param_command_gate_gamma = 0.5
    residual_action_scale_rad = 0.0293215
    residual_action_scale_range = (1.0, 1.0)
    command_resample_interval_s = 4.0
    command_vx_range = (0.03, 0.08)
    low_speed_command_probability = 0.0
    low_speed_vx_range = (0.025, 0.045)
    command_vy_range = (0.0, 0.0)
    command_wz_range = (0.0, 0.0)
    stand_command_probability = 0.10
    termination_grace_s = 0.5
    tilt_termination_hold_s = 0.12
    base_height_min = 0.12
    nominal_base_height = 0.34
    base_height_reward_std = 0.08
    projected_gravity_z_min = 0.35
    tilt_reward_projected_up_min = 0.85
    base_contact_force_threshold = 120.0
    lin_vel_tracking_std = 0.035
    yaw_rate_tracking_std = 0.05

    lin_vel_reward_scale = 1.2
    yaw_rate_reward_scale = 0.2
    speed_error_reward_scale = -1.5
    relative_speed_error_reward_scale = -0.08
    underspeed_reward_scale = 0.0
    forward_vel_reward_scale = 3.0
    overspeed_reward_scale = -6.0
    reverse_vel_reward_scale = 0.0
    lateral_vel_reward_scale = 0.0
    yaw_drift_reward_scale = -18.0
    yaw_abs_reward_scale = -1.2
    standstill_vel_reward_scale = 0.0
    standstill_command_threshold = 0.005
    base_height_reward_scale = 0.45
    upright_reward_scale = 0.6
    tilt_margin_reward_scale = -4.0
    z_vel_reward_scale = -1.0
    ang_vel_xy_reward_scale = -0.05
    flat_orientation_reward_scale = -5.0
    action_l2_reward_scale = 0.0
    action_rate_reward_scale = -0.04
    cpg_param_step_boost_reward_scale = 0.0
    cpg_param_negative_step_reward_scale = 0.0
    cpg_param_shape_l2_reward_scale = 0.0
    joint_vel_reward_scale = -0.001
    joint_limit_reward_scale = -0.2
    alive_reward_scale = 0.3
