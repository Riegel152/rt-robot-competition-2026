from __future__ import annotations

import math

import torch

from .specs import ACTION_DIM, CPG_HIP_AMP_RAD, CPG_KNEE_AMP_RAD, CPG_ROLL_AMP_RAD

THIGH_LENGTH_M = 0.144
SHANK_LENGTH_M = 0.156
FOOT_IK_STEP_MAX_M = 0.05
FOOT_IK_LIFT_MAX_M = 0.012
FOOT_IK_MIN_STEP_M = 0.0
FOOT_IK_MIN_LIFT_M = 0.0
FOOT_IK_FRONT_STEP_SCALE = 1.0
FOOT_IK_HIND_STEP_SCALE = 1.0
FOOT_IK_LEFT_STEP_SCALE = 1.0
FOOT_IK_RIGHT_STEP_SCALE = 1.0
FOOT_IK_DUTY_FACTOR = 0.55
FOOT_IK_STANCE_Z_M = -0.300
FOOT_IK_COMMAND_REFERENCE = 0.06
FOOT_IK_STANCE_DIRECTION = -1.0
CPG_PARAM_STEP_DELTA_M = 0.05
CPG_PARAM_LIFT_DELTA_M = 0.018
CPG_PARAM_STANCE_Z_DELTA_M = 0.018
CPG_PARAM_DUTY_DELTA = 0.12
CPG_PARAM_ROLL_DELTA_RAD = 0.06


def wrap_phase(phase: torch.Tensor) -> torch.Tensor:
    return torch.remainder(phase, 2.0 * math.pi)


def _validate_inputs(phase: torch.Tensor, commands: torch.Tensor) -> None:
    if phase.ndim != 1:
        raise ValueError("phase must be rank-1")
    if commands.ndim != 2 or commands.shape[-1] != 3:
        raise ValueError("commands must be shaped (N, 3)")


def _param_tensor(value: float | torch.Tensor, reference: torch.Tensor) -> torch.Tensor:
    if torch.is_tensor(value):
        return value.to(device=reference.device, dtype=reference.dtype)
    return torch.full_like(reference, float(value))


def legacy_cpg_targets_rad(phase: torch.Tensor, commands: torch.Tensor) -> torch.Tensor:
    """Return 12 joint offsets in policy joint order.

    Args:
        phase: Tensor shaped ``(num_envs,)``.
        commands: Tensor shaped ``(num_envs, 3)`` containing vx, vy, wz.

    The pattern is a deliberately conservative trot seed. RL only learns a small
    residual, so the open-loop pattern stays smooth and bounded.
    """

    _validate_inputs(phase, commands)

    num_envs = phase.shape[0]
    device = phase.device
    dtype = phase.dtype
    targets = torch.zeros((num_envs, ACTION_DIM), device=device, dtype=dtype)

    phase_a = phase
    phase_b = wrap_phase(phase + math.pi)

    vx = commands[:, 0].clamp(-0.6, 0.6)
    vy = commands[:, 1].clamp(-0.3, 0.3)
    wz = commands[:, 2].clamp(-0.8, 0.8)
    speed_norm = (vx.abs() / 0.25).clamp(0.0, 1.0)
    speed_scale = (0.50 * torch.pow(speed_norm, 0.6)).clamp(0.0, 1.0)
    low_speed_blend = torch.clamp((0.05 - vx.abs()) / 0.02, min=0.0, max=1.0)
    low_speed_boost = 1.0 + 0.18 * torch.square(low_speed_blend)
    speed_scale = (speed_scale * low_speed_boost).clamp(0.0, 1.0)

    hip_a = -torch.sin(phase_a) * CPG_HIP_AMP_RAD * speed_scale
    hip_b = -torch.sin(phase_b) * CPG_HIP_AMP_RAD * speed_scale
    knee_a = (0.35 + 0.65 * torch.relu(torch.sin(phase_a + 0.45))) * CPG_KNEE_AMP_RAD * speed_scale
    knee_b = (0.35 + 0.65 * torch.relu(torch.sin(phase_b + 0.45))) * CPG_KNEE_AMP_RAD * speed_scale

    lateral = (vy * 0.8 + wz * 0.25).clamp(-1.0, 1.0) * CPG_ROLL_AMP_RAD

    # Joint order: RH_HIP, LF_KNEE, LH_HIP, RF_KNEE, LF_HIP, RH_KNEE,
    # RF_HIP, LH_KNEE, LF_ROLL, RF_ROLL, RH_ROLL, LH_ROLL.
    targets[:, 0] = hip_a
    targets[:, 1] = -knee_a
    targets[:, 2] = hip_b
    targets[:, 3] = -knee_b
    targets[:, 4] = hip_a
    targets[:, 5] = knee_a
    targets[:, 6] = hip_b
    targets[:, 7] = knee_b
    targets[:, 8] = lateral
    targets[:, 9] = -lateral
    targets[:, 10] = -lateral
    targets[:, 11] = lateral
    return targets


def _leg_ik_targets(x: torch.Tensor, z: torch.Tensor, *, front_leg: bool) -> tuple[torch.Tensor, torch.Tensor]:
    y_down = -z
    max_reach = THIGH_LENGTH_M + SHANK_LENGTH_M - 1e-4
    reach_sq = torch.clamp(x * x + y_down * y_down, min=1e-6, max=max_reach * max_reach)
    cos_knee = (reach_sq - THIGH_LENGTH_M**2 - SHANK_LENGTH_M**2) / (
        2.0 * THIGH_LENGTH_M * SHANK_LENGTH_M
    )
    knee_angle = torch.acos(torch.clamp(cos_knee, -0.999, 0.999))
    hip_angle = torch.atan2(x, y_down) - torch.atan2(
        SHANK_LENGTH_M * torch.sin(knee_angle),
        THIGH_LENGTH_M + SHANK_LENGTH_M * torch.cos(knee_angle),
    )
    if front_leg:
        return -hip_angle, knee_angle
    return hip_angle, -knee_angle


def foot_ik_stance_targets_rad(
    phase: torch.Tensor,
    *,
    stance_z_m: float | torch.Tensor = FOOT_IK_STANCE_Z_M,
) -> torch.Tensor:
    """Return the static foot-IK standing pose used as the gait neutral point."""

    if phase.ndim != 1:
        raise ValueError("phase must be rank-1")

    num_envs = phase.shape[0]
    device = phase.device
    dtype = phase.dtype
    targets = torch.zeros((num_envs, ACTION_DIM), device=device, dtype=dtype)
    foot_x = torch.zeros_like(phase)
    foot_z = _param_tensor(stance_z_m, phase).clamp(-0.31, -0.24)

    lf_hip, lf_knee = _leg_ik_targets(foot_x, foot_z, front_leg=True)
    rf_hip, rf_knee = _leg_ik_targets(foot_x, foot_z, front_leg=True)
    lh_hip, lh_knee = _leg_ik_targets(foot_x, foot_z, front_leg=False)
    rh_hip, rh_knee = _leg_ik_targets(foot_x, foot_z, front_leg=False)

    targets[:, 0] = rh_hip
    targets[:, 1] = lf_knee
    targets[:, 2] = lh_hip
    targets[:, 3] = rf_knee
    targets[:, 4] = lf_hip
    targets[:, 5] = rh_knee
    targets[:, 6] = rf_hip
    targets[:, 7] = lh_knee
    return targets


def scale_targets_around_stance(
    targets: torch.Tensor,
    phase: torch.Tensor,
    scale: float | torch.Tensor,
    *,
    stance_z_m: float | torch.Tensor = FOOT_IK_STANCE_Z_M,
) -> torch.Tensor:
    """Scale gait motion while preserving the neutral standing pose.

    Multiplying the whole IK target changes both the leg swing and the static
    stance angle. For sim2sim scans we often want only the dynamic foot motion
    to shrink, leaving standing height unchanged.
    """

    if targets.ndim != 2 or targets.shape[0] != phase.shape[0]:
        raise ValueError("targets must be shaped (N, action_dim)")
    stance = foot_ik_stance_targets_rad(phase, stance_z_m=stance_z_m)
    scale_t = _param_tensor(scale, phase).reshape(phase.shape[0], -1)
    if scale_t.shape[1] != 1:
        raise ValueError("scale must be scalar, (N,), or (N, 1)")
    return stance + (targets - stance) * scale_t.clamp(0.0, 2.0)


def foot_ik_cpg_targets_rad(
    phase: torch.Tensor,
    commands: torch.Tensor,
    *,
    step_max_m: float = FOOT_IK_STEP_MAX_M,
    lift_max_m: float = FOOT_IK_LIFT_MAX_M,
    min_step_m: float = FOOT_IK_MIN_STEP_M,
    min_lift_m: float = FOOT_IK_MIN_LIFT_M,
    front_step_scale: float = FOOT_IK_FRONT_STEP_SCALE,
    hind_step_scale: float = FOOT_IK_HIND_STEP_SCALE,
    left_step_scale: float = FOOT_IK_LEFT_STEP_SCALE,
    right_step_scale: float = FOOT_IK_RIGHT_STEP_SCALE,
    duty_factor: float = FOOT_IK_DUTY_FACTOR,
    stance_z_m: float = FOOT_IK_STANCE_Z_M,
    command_reference: float = FOOT_IK_COMMAND_REFERENCE,
    stance_direction: float = FOOT_IK_STANCE_DIRECTION,
) -> torch.Tensor:
    """Generate a conservative trot seed from foot trajectories and 2-link IK.

    This version exists because the legacy joint-space sinusoid produced useful
    Isaac curves but failed the MuJoCo zero-drift check: with realistic contact
    friction, it could not create reliable forward motion. The IK seed keeps
    zero-speed commands static while giving moving commands a small stance/swing
    foot path.
    """

    _validate_inputs(phase, commands)
    num_envs = phase.shape[0]
    device = phase.device
    dtype = phase.dtype
    targets = torch.zeros((num_envs, ACTION_DIM), device=device, dtype=dtype)

    vx = commands[:, 0].clamp(-0.12, 0.12)
    vy = commands[:, 1].clamp(-0.3, 0.3)
    wz = commands[:, 2].clamp(-0.8, 0.8)
    duty = _param_tensor(duty_factor, phase).clamp(0.05, 0.95)
    direction = torch.where(
        _param_tensor(stance_direction, phase) >= 0.0,
        torch.ones_like(phase),
        -torch.ones_like(phase),
    )
    command_reference_t = _param_tensor(command_reference, phase).abs().clamp_min(1e-6)
    step_max = _param_tensor(step_max_m, phase).clamp(0.0, 0.12)
    lift_max = _param_tensor(lift_max_m, phase).clamp(0.0, 0.06)
    min_step = _param_tensor(min_step_m, phase).clamp(0.0, 0.12)
    min_lift = _param_tensor(min_lift_m, phase).clamp(0.0, 0.06)
    stance_z = _param_tensor(stance_z_m, phase).clamp(-0.31, -0.24)
    speed_scale = (vx.abs() / command_reference_t).clamp(0.0, 1.2)
    moving = vx.abs() > 1e-4
    step = torch.where(moving, torch.maximum(step_max * speed_scale, min_step), torch.zeros_like(phase))
    lift = torch.where(moving, torch.maximum(lift_max * speed_scale, min_lift), torch.zeros_like(phase))
    front_scale = _param_tensor(front_step_scale, phase).clamp(0.0, 2.0)
    hind_scale = _param_tensor(hind_step_scale, phase).clamp(0.0, 2.0)
    left_scale = _param_tensor(left_step_scale, phase).clamp(0.0, 2.0)
    right_scale = _param_tensor(right_step_scale, phase).clamp(0.0, 2.0)

    # Trot diagonal pairs: LF/RH and RF/LH. The pi phase offset was selected by
    # MuJoCo CPG-only probing after zero-drift correction.
    leg_phases = {
        "LF": wrap_phase(phase + math.pi),
        "RH": wrap_phase(phase + math.pi),
        "RF": phase,
        "LH": phase,
    }
    leg_targets: dict[str, tuple[torch.Tensor, torch.Tensor]] = {}
    for leg_name, leg_phase in leg_phases.items():
        sagittal_scale = front_scale if leg_name in {"LF", "RF"} else hind_scale
        lateral_scale = left_scale if leg_name in {"LF", "LH"} else right_scale
        leg_step = step * sagittal_scale * lateral_scale
        cycle = leg_phase / (2.0 * math.pi)
        stance = cycle < duty
        stance_u = torch.clamp(cycle / duty, 0.0, 1.0)
        swing_u = torch.clamp((cycle - duty) / (1.0 - duty), 0.0, 1.0)
        stance_x = direction * leg_step * (-0.5 + stance_u)
        swing_x = direction * leg_step * (0.5 - swing_u)
        foot_x = torch.where(stance, stance_x, swing_x)
        swing_z = stance_z + lift * torch.sin(math.pi * swing_u)
        foot_z = torch.where(stance, stance_z, swing_z)
        leg_targets[leg_name] = _leg_ik_targets(foot_x, foot_z, front_leg=leg_name in {"LF", "RF"})

    lateral = (vy * 0.8 + wz * 0.25).clamp(-1.0, 1.0) * CPG_ROLL_AMP_RAD
    # Joint order: RH_HIP, LF_KNEE, LH_HIP, RF_KNEE, LF_HIP, RH_KNEE,
    # RF_HIP, LH_KNEE, LF_ROLL, RF_ROLL, RH_ROLL, LH_ROLL.
    targets[:, 0] = leg_targets["RH"][0]
    targets[:, 1] = leg_targets["LF"][1]
    targets[:, 2] = leg_targets["LH"][0]
    targets[:, 3] = leg_targets["RF"][1]
    targets[:, 4] = leg_targets["LF"][0]
    targets[:, 5] = leg_targets["RH"][1]
    targets[:, 6] = leg_targets["RF"][0]
    targets[:, 7] = leg_targets["LH"][1]
    targets[:, 8] = lateral
    targets[:, 9] = -lateral
    targets[:, 10] = -lateral
    targets[:, 11] = lateral
    return targets


def foot_ik_cpg_param_residual_targets_rad(
    phase: torch.Tensor,
    commands: torch.Tensor,
    actions: torch.Tensor,
    *,
    residual_scale: float | torch.Tensor = 1.0,
    step_max_m: float = FOOT_IK_STEP_MAX_M,
    lift_max_m: float = FOOT_IK_LIFT_MAX_M,
    min_step_m: float = FOOT_IK_MIN_STEP_M,
    min_lift_m: float = FOOT_IK_MIN_LIFT_M,
    front_step_scale: float = FOOT_IK_FRONT_STEP_SCALE,
    hind_step_scale: float = FOOT_IK_HIND_STEP_SCALE,
    left_step_scale: float = FOOT_IK_LEFT_STEP_SCALE,
    right_step_scale: float = FOOT_IK_RIGHT_STEP_SCALE,
    duty_factor: float = FOOT_IK_DUTY_FACTOR,
    stance_z_m: float = FOOT_IK_STANCE_Z_M,
    command_reference: float = FOOT_IK_COMMAND_REFERENCE,
    stance_direction: float = FOOT_IK_STANCE_DIRECTION,
    step_delta_m: float = CPG_PARAM_STEP_DELTA_M,
    lift_delta_m: float = CPG_PARAM_LIFT_DELTA_M,
    stance_z_delta_m: float = CPG_PARAM_STANCE_Z_DELTA_M,
    duty_delta: float = CPG_PARAM_DUTY_DELTA,
    roll_delta_rad: float = CPG_PARAM_ROLL_DELTA_RAD,
    positive_step_lift: bool = True,
    command_gate: bool = False,
    command_gate_reference: float = FOOT_IK_COMMAND_REFERENCE,
    command_gate_gamma: float = 0.5,
) -> torch.Tensor:
    """Map a 12-D policy action to low-dimensional CPG parameter residuals.

    Only the first five action channels are used:
    0 step length, 1 foot lift, 2 stance height, 3 duty factor, 4 roll bias.
    The remaining channels intentionally stay unused so the exported policy
    remains compatible with the existing 12-D action interface.
    """

    _validate_inputs(phase, commands)
    if actions.ndim != 2 or actions.shape[0] != phase.shape[0] or actions.shape[1] < 5:
        raise ValueError("actions must be shaped (N, >=5)")

    actions = actions.clamp(-1.0, 1.0)
    scale = _param_tensor(residual_scale, phase).clamp(0.0, 2.0)
    if command_gate:
        gate_ref = max(abs(float(command_gate_reference)), 1e-6)
        gate_gamma = max(float(command_gate_gamma), 1e-6)
        gate = torch.pow((commands[:, 0].abs() / gate_ref).clamp(0.0, 1.0), gate_gamma)
    else:
        gate = torch.ones_like(phase)
    gated_scale = scale * gate
    step_action = torch.relu(actions[:, 0]) if positive_step_lift else actions[:, 0]
    lift_action = torch.relu(actions[:, 1]) if positive_step_lift else actions[:, 1]
    step = (float(step_max_m) + step_action * float(step_delta_m) * gated_scale).clamp(0.0, 0.12)
    lift = (float(lift_max_m) + lift_action * float(lift_delta_m) * gated_scale).clamp(0.0, 0.06)
    stance_z = (float(stance_z_m) + actions[:, 2] * float(stance_z_delta_m) * gated_scale).clamp(-0.31, -0.24)
    duty = (float(duty_factor) + actions[:, 3] * float(duty_delta) * gated_scale).clamp(0.45, 0.85)

    targets = foot_ik_cpg_targets_rad(
        phase,
        commands,
        step_max_m=step,
        lift_max_m=lift,
        min_step_m=min_step_m,
        min_lift_m=min_lift_m,
        front_step_scale=front_step_scale,
        hind_step_scale=hind_step_scale,
        left_step_scale=left_step_scale,
        right_step_scale=right_step_scale,
        duty_factor=duty,
        stance_z_m=stance_z,
        command_reference=command_reference,
        stance_direction=stance_direction,
    )
    roll_delta = actions[:, 4] * float(roll_delta_rad) * gated_scale
    targets[:, 8] += roll_delta
    targets[:, 9] -= roll_delta
    targets[:, 10] -= roll_delta
    targets[:, 11] += roll_delta
    return targets


def cpg_targets_rad(phase: torch.Tensor, commands: torch.Tensor) -> torch.Tensor:
    return foot_ik_cpg_targets_rad(phase, commands)


def phase_features(phase: torch.Tensor) -> torch.Tensor:
    return torch.stack((torch.sin(phase), torch.cos(phase)), dim=-1)
