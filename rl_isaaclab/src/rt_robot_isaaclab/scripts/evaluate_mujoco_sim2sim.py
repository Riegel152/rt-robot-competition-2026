from __future__ import annotations

import argparse
import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import torch

from rt_robot_isaaclab.cpg import (
    FOOT_IK_DUTY_FACTOR,
    FOOT_IK_LIFT_MAX_M,
    FOOT_IK_STANCE_DIRECTION,
    FOOT_IK_STANCE_Z_M,
    cpg_targets_rad,
    foot_ik_cpg_param_residual_targets_rad,
    foot_ik_cpg_targets_rad,
    legacy_cpg_targets_rad,
    phase_features,
    scale_targets_around_stance,
    wrap_phase,
)
from rt_robot_isaaclab.specs import JOINT_NAMES, OBS_DIM, RESIDUAL_LIMIT_RAD, RL_ROOT


@dataclass(frozen=True)
class TargetVariant:
    name: str
    signs: tuple[float, ...]


def _make_variants() -> list[TargetVariant]:
    base = [1.0] * len(JOINT_NAMES)

    def variant(name: str, indices: list[int]) -> TargetVariant:
        signs = base.copy()
        for idx in indices:
            signs[idx] *= -1.0
        return TargetVariant(name=name, signs=tuple(signs))

    return [
        TargetVariant("default", tuple(base)),
        variant("flip_all_hips", [0, 2, 4, 6]),
        variant("flip_all_knees", [1, 3, 5, 7]),
        variant("flip_left_hips", [2, 4]),
        variant("flip_right_hips", [0, 6]),
        variant("flip_front_knees", [1, 3]),
        variant("flip_hind_knees", [5, 7]),
        variant("flip_diagonal_rh_lf", [0, 5, 4, 1]),
        variant("flip_diagonal_lh_rf", [2, 7, 6, 3]),
        variant("flip_rolls", [8, 9, 10, 11]),
    ]


def _select_variants(names: list[str] | None) -> list[TargetVariant]:
    variants = _make_variants()
    if names is None:
        return [variants[0]]
    requested = set(names)
    selected = [variant for variant in variants if variant.name in requested]
    missing = requested - {variant.name for variant in selected}
    if missing:
        raise ValueError(f"Unknown variants requested: {sorted(missing)}")
    return selected


def _select_cpg_fn(name: str):
    if name == "default":
        return cpg_targets_rad
    if name == "foot_ik":
        return foot_ik_cpg_targets_rad
    if name == "legacy":
        return legacy_cpg_targets_rad
    raise ValueError(f"Unknown CPG mode: {name}")


def _make_cpg_fn(args):
    if args.cpg_mode == "legacy":
        return legacy_cpg_targets_rad

    if args.cpg_mode not in {"default", "foot_ik"}:
        raise ValueError(f"Unknown CPG mode: {args.cpg_mode}")

    def run_foot_ik(phase: torch.Tensor, commands: torch.Tensor) -> torch.Tensor:
        return foot_ik_cpg_targets_rad(
            phase,
            commands,
            step_max_m=args.foot_ik_step_max,
            lift_max_m=args.foot_ik_lift_max,
            min_step_m=args.foot_ik_min_step,
            min_lift_m=args.foot_ik_min_lift,
            front_step_scale=args.foot_ik_front_step_scale,
            hind_step_scale=args.foot_ik_hind_step_scale,
            left_step_scale=args.foot_ik_left_step_scale,
            right_step_scale=args.foot_ik_right_step_scale,
            duty_factor=args.foot_ik_duty_factor,
            stance_z_m=args.foot_ik_stance_z,
            command_reference=args.foot_ik_command_reference,
            stance_direction=args.foot_ik_stance_direction,
        )

    return run_foot_ik


def _quat_to_matrix_wxyz(quat: np.ndarray) -> np.ndarray:
    w, x, y, z = quat
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _load_policy(policy_path: Path, zero_policy: bool):
    if zero_policy:
        def run_zero(obs: np.ndarray) -> np.ndarray:
            return np.zeros((obs.shape[0], len(JOINT_NAMES)), dtype=np.float32)

        return run_zero

    import onnxruntime as ort

    session = ort.InferenceSession(str(policy_path), providers=["CPUExecutionProvider"])
    input_name = session.get_inputs()[0].name
    output_name = session.get_outputs()[0].name

    def run(obs: np.ndarray) -> np.ndarray:
        return session.run([output_name], {input_name: obs.astype(np.float32)})[0]

    return run


def _constant_policy(values: list[float] | None):
    if values is None:
        return None
    action = np.zeros(len(JOINT_NAMES), dtype=np.float32)
    if len(values) > len(JOINT_NAMES):
        raise ValueError(f"--constant_action accepts at most {len(JOINT_NAMES)} values.")
    action[: len(values)] = np.asarray(values, dtype=np.float32)

    def run(obs: np.ndarray) -> np.ndarray:
        return np.repeat(action[None, :], obs.shape[0], axis=0)

    return run


def _joint_addresses(model, mujoco):
    qpos_addr: list[int] = []
    qvel_addr: list[int] = []
    for joint_name in JOINT_NAMES:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint_name)
        if joint_id < 0:
            raise RuntimeError(f"MuJoCo model is missing joint {joint_name}.")
        qpos_addr.append(int(model.jnt_qposadr[joint_id]))
        qvel_addr.append(int(model.jnt_dofadr[joint_id]))
    return np.array(qpos_addr, dtype=np.int32), np.array(qvel_addr, dtype=np.int32)


def _ctrl_ranges(model) -> tuple[np.ndarray, np.ndarray]:
    lower = model.actuator_ctrlrange[:, 0].copy()
    upper = model.actuator_ctrlrange[:, 1].copy()
    return lower, upper


def _apply_model_overrides(model, qvel_addr: np.ndarray, mujoco, args) -> dict[str, float | str | None]:
    overrides = {
        "cpg_mode": getattr(args, "cpg_mode", "default"),
        "action_mode": getattr(args, "action_mode", "joint_residual"),
        "cpg_target_scale": args.cpg_target_scale,
        "cpg_target_scale_mode": getattr(args, "cpg_target_scale_mode", "full"),
        "residual_scale": args.residual_scale,
        "cpg_command_gamma": args.cpg_command_gamma,
        "cpg_command_reference": args.cpg_command_reference,
        "foot_ik_step_max": getattr(args, "foot_ik_step_max", None),
        "foot_ik_lift_max": getattr(args, "foot_ik_lift_max", None),
        "foot_ik_min_step": getattr(args, "foot_ik_min_step", None),
        "foot_ik_min_lift": getattr(args, "foot_ik_min_lift", None),
        "foot_ik_front_step_scale": getattr(args, "foot_ik_front_step_scale", None),
        "foot_ik_hind_step_scale": getattr(args, "foot_ik_hind_step_scale", None),
        "foot_ik_left_step_scale": getattr(args, "foot_ik_left_step_scale", None),
        "foot_ik_right_step_scale": getattr(args, "foot_ik_right_step_scale", None),
        "foot_ik_duty_factor": getattr(args, "foot_ik_duty_factor", None),
        "foot_ik_stance_z": getattr(args, "foot_ik_stance_z", None),
        "foot_ik_command_reference": getattr(args, "foot_ik_command_reference", None),
        "foot_ik_stance_direction": getattr(args, "foot_ik_stance_direction", None),
        "cpg_param_step_delta_m": getattr(args, "cpg_param_step_delta_m", None),
        "cpg_param_lift_delta_m": getattr(args, "cpg_param_lift_delta_m", None),
        "cpg_param_stance_z_delta_m": getattr(args, "cpg_param_stance_z_delta_m", None),
        "cpg_param_duty_delta": getattr(args, "cpg_param_duty_delta", None),
        "cpg_param_roll_delta_rad": getattr(args, "cpg_param_roll_delta_rad", None),
        "cpg_param_positive_step_lift": getattr(args, "cpg_param_positive_step_lift", None),
        "cpg_param_command_gate": getattr(args, "cpg_param_command_gate", None),
        "cpg_param_command_gate_reference": getattr(args, "cpg_param_command_gate_reference", None),
        "cpg_param_command_gate_gamma": getattr(args, "cpg_param_command_gate_gamma", None),
        "actuator_kp": args.actuator_kp,
        "actuator_kv": args.actuator_kv,
        "actuator_force_limit": args.actuator_force_limit,
        "joint_damping": args.joint_damping,
        "joint_armature": args.joint_armature,
        "slide_friction": args.slide_friction,
        "torsional_friction": args.torsional_friction,
        "rolling_friction": args.rolling_friction,
        "solref_time": args.solref_time,
        "solref_damping": args.solref_damping,
        "tag": args.tag,
    }
    if args.joint_damping is not None:
        model.dof_damping[qvel_addr] = args.joint_damping
    if args.joint_armature is not None:
        model.dof_armature[qvel_addr] = args.joint_armature
    if args.actuator_kp is not None:
        model.actuator_gainprm[:, 0] = args.actuator_kp
        model.actuator_biasprm[:, 1] = -args.actuator_kp
    if args.actuator_kv is not None:
        model.actuator_biasprm[:, 2] = -args.actuator_kv
    if args.actuator_force_limit is not None:
        model.actuator_forcerange[:, 0] = -args.actuator_force_limit
        model.actuator_forcerange[:, 1] = args.actuator_force_limit

    friction_values = (args.slide_friction, args.torsional_friction, args.rolling_friction)
    should_update_friction = any(value is not None for value in friction_values)
    should_update_solref = args.solref_time is not None or args.solref_damping is not None
    if should_update_friction or should_update_solref:
        for geom_id in range(model.ngeom):
            geom_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, geom_id) or ""
            if geom_name != "floor" and "foot" not in geom_name.lower():
                continue
            if args.slide_friction is not None:
                model.geom_friction[geom_id, 0] = args.slide_friction
            if args.torsional_friction is not None:
                model.geom_friction[geom_id, 1] = args.torsional_friction
            if args.rolling_friction is not None:
                model.geom_friction[geom_id, 2] = args.rolling_friction
            if args.solref_time is not None:
                model.geom_solref[geom_id, 0] = args.solref_time
            if args.solref_damping is not None:
                model.geom_solref[geom_id, 1] = args.solref_damping
    return overrides


def _build_observation(
    *,
    data,
    base_id: int,
    joint_qpos: np.ndarray,
    joint_qvel: np.ndarray,
    commands: np.ndarray,
    phase: float,
    cpg_targets: np.ndarray,
    previous_action: np.ndarray,
    previous_base_pos: np.ndarray,
    dt: float,
) -> tuple[np.ndarray, np.ndarray]:
    base_pos = data.xpos[base_id].copy()
    base_quat = data.qpos[3:7].copy()
    root_rot = _quat_to_matrix_wxyz(base_quat)
    root_lin_vel_world = (base_pos - previous_base_pos) / max(dt, 1e-6)
    root_lin_vel_b = root_rot.T @ root_lin_vel_world
    root_ang_vel_b = root_rot.T @ data.qvel[3:6]
    projected_gravity_b = root_rot.T @ np.array([0.0, 0.0, -1.0], dtype=np.float64)
    phase_tensor = torch.tensor([phase], dtype=torch.float32)
    phase_obs = phase_features(phase_tensor).numpy()[0]
    obs = np.concatenate(
        (
            root_lin_vel_b,
            root_ang_vel_b,
            projected_gravity_b,
            commands,
            joint_qpos,
            joint_qvel,
            phase_obs,
            cpg_targets,
            previous_action,
        )
    ).astype(np.float32)
    if obs.shape != (OBS_DIM,):
        raise RuntimeError(f"Expected obs dim {OBS_DIM}, got {obs.shape}.")
    return obs, base_pos


def _shape_cpg_commands(commands: np.ndarray, args) -> np.ndarray:
    gamma = float(args.cpg_command_gamma)
    reference = max(float(args.cpg_command_reference), 1e-6)
    if abs(gamma - 1.0) < 1e-6:
        return commands
    shaped = commands.copy()
    vx = float(shaped[0])
    shaped[0] = math.copysign(reference * (abs(vx) / reference) ** gamma, vx)
    return shaped


def _zero_cpg_targets(phase: torch.Tensor, commands: torch.Tensor) -> torch.Tensor:
    return torch.zeros((phase.shape[0], len(JOINT_NAMES)), dtype=phase.dtype, device=phase.device)


def _scale_cpg_targets(targets: torch.Tensor, phase: torch.Tensor, args) -> torch.Tensor:
    mode = getattr(args, "cpg_target_scale_mode", "full")
    if mode == "full":
        return targets * float(args.cpg_target_scale)
    if mode == "delta":
        return scale_targets_around_stance(
            targets,
            phase,
            float(args.cpg_target_scale),
            stance_z_m=args.foot_ik_stance_z,
        )
    raise ValueError(f"Unknown cpg_target_scale_mode: {mode}")


def _set_initial_state(data, model) -> None:
    data.qpos[:] = 0.0
    data.qpos[0:3] = np.array([0.0, 0.0, 0.36])
    data.qpos[3:7] = np.array([1.0, 0.0, 0.0, 0.0])
    data.qvel[:] = 0.0
    data.ctrl[:] = 0.0


def _resolve_foot_geoms(model, mujoco) -> tuple[list[str], np.ndarray, list[str]]:
    leg_names = ["LF", "RF", "LH", "RH"]
    geom_ids: list[int] = []
    geom_names: list[str] = []
    for leg in leg_names:
        geom_name = f"{leg}_foot_geom"
        geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, geom_name)
        if geom_id < 0:
            raise RuntimeError(f"MuJoCo model is missing foot geom {geom_name}.")
        geom_ids.append(int(geom_id))
        geom_names.append(geom_name)
    return leg_names, np.array(geom_ids, dtype=np.int32), geom_names


def _expected_stance_mask_np(phase: float, commands: np.ndarray, action: np.ndarray, args) -> np.ndarray:
    duty = float(args.foot_ik_duty_factor)
    if args.action_mode == "cpg_param_residual" and float(args.cpg_param_duty_delta) != 0.0:
        scale = float(args.residual_scale)
        if args.cpg_param_command_gate:
            gate_ref = max(abs(float(args.cpg_param_command_gate_reference)), 1e-6)
            gate_gamma = max(float(args.cpg_param_command_gate_gamma), 1e-6)
            scale *= min(max(abs(float(commands[0])) / gate_ref, 0.0), 1.0) ** gate_gamma
        duty += float(np.clip(action[3], -1.0, 1.0)) * float(args.cpg_param_duty_delta) * scale
        duty = float(np.clip(duty, 0.45, 0.85))

    leg_phase = np.array(
        [
            math.remainder(phase + math.pi, 2.0 * math.pi),  # LF
            math.remainder(phase, 2.0 * math.pi),  # RF
            math.remainder(phase, 2.0 * math.pi),  # LH
            math.remainder(phase + math.pi, 2.0 * math.pi),  # RH
        ],
        dtype=np.float64,
    )
    cycle = np.mod(leg_phase, 2.0 * math.pi) / (2.0 * math.pi)
    return cycle < duty


def _make_foot_diagnostic_acc(leg_names: list[str]) -> dict[str, float]:
    acc: dict[str, float] = {
        "count": 0.0,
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
    leg_names: list[str],
    foot_geom_ids: np.ndarray,
    previous_foot_pos_xy: np.ndarray,
    model,
    data,
    mujoco,
    phase: float,
    commands: np.ndarray,
    action: np.ndarray,
    policy_dt: float,
    threshold: float,
    args,
) -> None:
    force_norm = np.zeros(len(leg_names), dtype=np.float64)
    for contact_index in range(data.ncon):
        contact = data.contact[contact_index]
        geom1 = int(contact.geom1)
        geom2 = int(contact.geom2)
        matches = np.flatnonzero((foot_geom_ids == geom1) | (foot_geom_ids == geom2))
        if matches.size == 0:
            continue
        contact_force = np.zeros(6, dtype=np.float64)
        mujoco.mj_contactForce(model, data, contact_index, contact_force)
        force = float(np.linalg.norm(contact_force[:3]))
        for match in matches:
            force_norm[int(match)] = max(force_norm[int(match)], force)

    current_foot_pos_xy = data.geom_xpos[foot_geom_ids, :2].copy()
    planar_vel = np.linalg.norm(current_foot_pos_xy - previous_foot_pos_xy, axis=1) / max(policy_dt, 1e-6)
    contact_mask = force_norm > threshold
    expected_stance = _expected_stance_mask_np(phase, commands, action, args)
    contact_count = float(np.sum(contact_mask))

    acc["count"] += 1.0
    acc["foot_contact_count_sum"] += contact_count
    acc["foot_all_contact_sum"] += float(contact_count >= 3.5)
    acc["foot_no_contact_sum"] += float(contact_count <= 0.5)
    acc["foot_diag_lf_rh_contact_sum"] += float(contact_mask[0] and contact_mask[3])
    acc["foot_diag_rf_lh_contact_sum"] += float(contact_mask[1] and contact_mask[2])
    acc["foot_force_sum"] += float(np.mean(force_norm))
    acc["foot_max_force"] = max(acc["foot_max_force"], float(np.max(force_norm)))
    acc["foot_planar_vel_sum"] += float(np.mean(planar_vel))
    acc["foot_contact_slip_sum"] += float(np.sum(planar_vel * contact_mask.astype(np.float64)))
    acc["foot_contact_slip_count"] += float(np.sum(contact_mask))

    for index, leg in enumerate(leg_names):
        contact = bool(contact_mask[index])
        stance = bool(expected_stance[index])
        acc[f"{leg}_contact_sum"] += float(contact)
        acc[f"{leg}_expected_stance_sum"] += float(stance)
        if stance:
            acc[f"{leg}_stance_total"] += 1.0
            acc[f"{leg}_stance_contact_sum"] += float(contact)
        else:
            acc[f"{leg}_swing_total"] += 1.0
            acc[f"{leg}_swing_contact_sum"] += float(contact)
        acc[f"{leg}_contact_slip_sum"] += float(planar_vel[index]) * float(contact)
        acc[f"{leg}_contact_slip_count"] += float(contact)
        acc[f"{leg}_force_sum"] += float(force_norm[index])


def _finalize_foot_diagnostics(acc: dict[str, float], leg_names: list[str]) -> dict[str, float]:
    count = max(acc["count"], 1.0)
    result = {
        "foot_contact_count": acc["foot_contact_count_sum"] / count,
        "foot_all_contact_rate": acc["foot_all_contact_sum"] / count,
        "foot_no_contact_rate": acc["foot_no_contact_sum"] / count,
        "foot_diag_lf_rh_contact_rate": acc["foot_diag_lf_rh_contact_sum"] / count,
        "foot_diag_rf_lh_contact_rate": acc["foot_diag_rf_lh_contact_sum"] / count,
        "foot_mean_force": acc["foot_force_sum"] / count,
        "foot_max_force": acc["foot_max_force"],
        "foot_mean_planar_vel": acc["foot_planar_vel_sum"] / count,
        "foot_contact_slip_speed": acc["foot_contact_slip_sum"] / max(acc["foot_contact_slip_count"], 1.0),
    }
    for leg in leg_names:
        result[f"{leg}_contact_rate"] = acc[f"{leg}_contact_sum"] / count
        result[f"{leg}_expected_stance_rate"] = acc[f"{leg}_expected_stance_sum"] / count
        result[f"{leg}_stance_contact_rate"] = acc[f"{leg}_stance_contact_sum"] / max(
            acc[f"{leg}_stance_total"], 1.0
        )
        result[f"{leg}_swing_contact_rate"] = acc[f"{leg}_swing_contact_sum"] / max(
            acc[f"{leg}_swing_total"], 1.0
        )
        result[f"{leg}_contact_slip_speed"] = acc[f"{leg}_contact_slip_sum"] / max(
            acc[f"{leg}_contact_slip_count"], 1.0
        )
        result[f"{leg}_mean_force"] = acc[f"{leg}_force_sum"] / count
    return result


def _scalar_mean(values: list[float]) -> float:
    return float(sum(values) / max(1, len(values)))


def evaluate_one(
    policy,
    args,
    vx: float,
    wz: float,
    variant: TargetVariant,
    cpg_fn=cpg_targets_rad,
) -> dict[str, float | int | str]:
    import mujoco

    # Load from XML text so Windows paths containing Chinese characters do not
    # trip MuJoCo's file opener. The MJCF is self-contained and has no meshes.
    model = mujoco.MjModel.from_xml_string(args.model.read_text(encoding="utf-8"))
    data = mujoco.MjData(model)
    qpos_addr, qvel_addr = _joint_addresses(model, mujoco)
    overrides = _apply_model_overrides(model, qvel_addr, mujoco, args)
    ctrl_lower, ctrl_upper = _ctrl_ranges(model)
    base_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "base")
    if base_id < 0:
        raise RuntimeError("MuJoCo model is missing base body.")
    leg_names: list[str] = []
    foot_geom_ids = np.array([], dtype=np.int32)
    foot_geom_names: list[str] = []
    foot_diag_acc: dict[str, float] | None = None
    if args.foot_diagnostics:
        leg_names, foot_geom_ids, foot_geom_names = _resolve_foot_geoms(model, mujoco)
        foot_diag_acc = _make_foot_diagnostic_acc(leg_names)

    _set_initial_state(data, model)
    mujoco.mj_forward(model, data)

    phase = 0.0
    commands = np.array([vx, 0.0, wz], dtype=np.float32)
    previous_action = np.zeros(len(JOINT_NAMES), dtype=np.float32)
    previous_base_pos = data.xpos[base_id].copy()
    policy_dt = float(model.opt.timestep * args.decimation)
    target_signs = np.array(variant.signs, dtype=np.float32)

    samples: list[dict[str, float]] = []
    done_count = 0.0
    base_height_count = 0.0
    tilt_count = 0.0
    for step in range(args.steps):
        phase = float(wrap_phase(torch.tensor([phase + 2.0 * math.pi * args.cpg_frequency_hz * policy_dt])).item())
        cpg_commands = _shape_cpg_commands(commands, args)
        phase_tensor = torch.tensor([phase], dtype=torch.float32)
        command_tensor = torch.from_numpy(cpg_commands[None, :]).to(dtype=torch.float32)
        raw_cpg_targets = cpg_fn(
            phase_tensor,
            command_tensor,
        )
        if cpg_fn is _zero_cpg_targets:
            scaled_cpg_targets = raw_cpg_targets
        else:
            scaled_cpg_targets = _scale_cpg_targets(raw_cpg_targets, phase_tensor, args)
        cpg_targets = scaled_cpg_targets.numpy()[0] * target_signs
        obs, previous_base_pos = _build_observation(
            data=data,
            base_id=base_id,
            joint_qpos=data.qpos[qpos_addr].copy(),
            joint_qvel=data.qvel[qvel_addr].copy(),
            commands=commands,
            phase=phase,
            cpg_targets=cpg_targets,
            previous_action=previous_action,
            previous_base_pos=previous_base_pos,
            dt=policy_dt,
        )
        action = np.clip(policy(obs[None, :])[0], -1.0, 1.0).astype(np.float32)
        action_rate = float(np.sum(np.square(action - previous_action)))
        if cpg_fn is _zero_cpg_targets:
            targets = np.clip(cpg_targets, ctrl_lower, ctrl_upper)
        elif args.action_mode == "cpg_param_residual":
            raw_param_targets = foot_ik_cpg_param_residual_targets_rad(
                phase_tensor,
                command_tensor,
                torch.from_numpy(action[None, :]).to(dtype=torch.float32),
                residual_scale=args.residual_scale,
                step_max_m=args.foot_ik_step_max,
                lift_max_m=args.foot_ik_lift_max,
                min_step_m=args.foot_ik_min_step,
                min_lift_m=args.foot_ik_min_lift,
                front_step_scale=args.foot_ik_front_step_scale,
                hind_step_scale=args.foot_ik_hind_step_scale,
                left_step_scale=args.foot_ik_left_step_scale,
                right_step_scale=args.foot_ik_right_step_scale,
                duty_factor=args.foot_ik_duty_factor,
                stance_z_m=args.foot_ik_stance_z,
                command_reference=args.foot_ik_command_reference,
                stance_direction=args.foot_ik_stance_direction,
                step_delta_m=args.cpg_param_step_delta_m,
                lift_delta_m=args.cpg_param_lift_delta_m,
                stance_z_delta_m=args.cpg_param_stance_z_delta_m,
                duty_delta=args.cpg_param_duty_delta,
                roll_delta_rad=args.cpg_param_roll_delta_rad,
                positive_step_lift=args.cpg_param_positive_step_lift,
                command_gate=args.cpg_param_command_gate,
                command_gate_reference=args.cpg_param_command_gate_reference,
                command_gate_gamma=args.cpg_param_command_gate_gamma,
            )
            param_targets = _scale_cpg_targets(raw_param_targets, phase_tensor, args).numpy()[0] * target_signs
            targets = np.clip(param_targets, ctrl_lower, ctrl_upper)
        elif args.action_mode == "joint_residual":
            targets = np.clip(cpg_targets + action * RESIDUAL_LIMIT_RAD * args.residual_scale, ctrl_lower, ctrl_upper)
        else:
            raise ValueError(f"Unknown action_mode: {args.action_mode}")
        previous_foot_pos_xy = (
            data.geom_xpos[foot_geom_ids, :2].copy() if args.foot_diagnostics else np.zeros((0, 2), dtype=np.float64)
        )
        data.ctrl[:] = targets
        for _ in range(args.decimation):
            mujoco.mj_step(model, data)

        if step >= args.settle_steps:
            root_rot = _quat_to_matrix_wxyz(data.qpos[3:7])
            root_lin_vel_b = root_rot.T @ data.qvel[0:3]
            root_ang_vel_b = root_rot.T @ data.qvel[3:6]
            projected_up = float(-(root_rot.T @ np.array([0.0, 0.0, -1.0]))[2])
            base_height = float(data.xpos[base_id, 2])
            base_height_bad = base_height < args.base_height_min
            tilt_bad = projected_up < args.projected_gravity_z_min
            done = base_height_bad or tilt_bad
            lin_error = math.sqrt((float(root_lin_vel_b[0]) - vx) ** 2 + float(root_lin_vel_b[1]) ** 2)
            samples.append(
                {
                    "root_vx": float(root_lin_vel_b[0]),
                    "root_vy_abs": abs(float(root_lin_vel_b[1])),
                    "root_wz": float(root_ang_vel_b[2]),
                    "root_wz_abs": abs(float(root_ang_vel_b[2])),
                    "lin_vel_error": lin_error,
                    "base_height": base_height,
                    "projected_up": projected_up,
                    "action_abs": float(np.mean(np.abs(action))),
                    "action_0_step": float(action[0]),
                    "action_1_lift": float(action[1]),
                    "action_2_stance_z": float(action[2]),
                    "action_3_duty": float(action[3]),
                    "action_4_roll": float(action[4]),
                    "action_rate": action_rate,
                }
            )
            if foot_diag_acc is not None:
                _update_foot_diagnostic_acc(
                    acc=foot_diag_acc,
                    leg_names=leg_names,
                    foot_geom_ids=foot_geom_ids,
                    previous_foot_pos_xy=previous_foot_pos_xy,
                    model=model,
                    data=data,
                    mujoco=mujoco,
                    phase=phase,
                    commands=commands,
                    action=action,
                    policy_dt=policy_dt,
                    threshold=float(args.foot_contact_force_threshold),
                    args=args,
                )
            done_count += float(done)
            base_height_count += float(base_height_bad)
            tilt_count += float(tilt_bad)
        previous_action = action

    count = max(1, len(samples))
    avg = {key: _scalar_mean([item[key] for item in samples]) for key in samples[0].keys()}
    if foot_diag_acc is not None:
        avg.update(_finalize_foot_diagnostics(foot_diag_acc, leg_names))
    return {
        "variant": variant.name,
        **overrides,
        "checkpoint": str(args.policy),
        "model": str(args.model),
        "vx_cmd": vx,
        "wz_cmd": wz,
        "steps": args.steps,
        "settle_steps": args.settle_steps,
        "foot_diagnostics": args.foot_diagnostics,
        "foot_contact_force_threshold": args.foot_contact_force_threshold if args.foot_diagnostics else None,
        "foot_diag_geom_names": ";".join(f"{leg}:{geom}" for leg, geom in zip(leg_names, foot_geom_names))
        if args.foot_diagnostics
        else "",
        "done_rate": done_count / count,
        "base_height_termination": base_height_count / count,
        "tilt_termination": tilt_count / count,
        **avg,
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="Run MuJoCo sim2sim evaluation for the RT robot CPG residual policy.")
    parser.add_argument("--policy", type=Path, default=Path("exports/rt_robot_cpg_residual_overguard_01_model_1799.onnx"))
    parser.add_argument("--model", type=Path, default=RL_ROOT / "assets" / "rt_robot_12dof_mujoco.xml")
    parser.add_argument("--zero_policy", action="store_true", help="Disable ONNX residual and run CPG-only targets.")
    parser.add_argument("--constant_action", type=float, nargs="+", default=None, help="Use a fixed action vector instead of ONNX.")
    parser.add_argument("--variants", nargs="+", default=None, help="Optional CPG target sign variants to evaluate.")
    parser.add_argument("--vx", type=float, nargs="+", default=[0.04, 0.06, 0.08])
    parser.add_argument("--wz", type=float, default=0.0)
    parser.add_argument("--steps", type=int, default=420)
    parser.add_argument("--settle_steps", type=int, default=120)
    parser.add_argument("--decimation", type=int, default=4)
    parser.add_argument("--cpg_frequency_hz", type=float, default=1.0)
    parser.add_argument("--cpg_mode", choices=["default", "foot_ik", "legacy"], default="foot_ik")
    parser.add_argument("--action_mode", choices=["joint_residual", "cpg_param_residual"], default="cpg_param_residual")
    parser.add_argument("--cpg_target_scale", type=float, default=0.6)
    parser.add_argument("--cpg_target_scale_mode", choices=["full", "delta"], default="delta")
    parser.add_argument("--residual_scale", type=float, default=1.0)
    parser.add_argument("--cpg_command_gamma", type=float, default=1.0)
    parser.add_argument("--cpg_command_reference", type=float, default=0.06)
    parser.add_argument("--foot_ik_step_max", type=float, default=0.05)
    parser.add_argument("--foot_ik_lift_max", type=float, default=FOOT_IK_LIFT_MAX_M)
    parser.add_argument("--foot_ik_min_step", type=float, default=0.0)
    parser.add_argument("--foot_ik_min_lift", type=float, default=0.0)
    parser.add_argument("--foot_ik_front_step_scale", type=float, default=1.0)
    parser.add_argument("--foot_ik_hind_step_scale", type=float, default=1.0)
    parser.add_argument("--foot_ik_left_step_scale", type=float, default=1.0)
    parser.add_argument("--foot_ik_right_step_scale", type=float, default=1.0)
    parser.add_argument("--foot_ik_duty_factor", type=float, default=FOOT_IK_DUTY_FACTOR)
    parser.add_argument("--foot_ik_stance_z", type=float, default=FOOT_IK_STANCE_Z_M)
    parser.add_argument("--foot_ik_command_reference", type=float, default=0.06)
    parser.add_argument(
        "--foot_ik_stance_direction",
        type=float,
        choices=[-1.0, 1.0],
        default=FOOT_IK_STANCE_DIRECTION,
        help="1 keeps the current foot-x sweep; -1 reverses stance/swing foot-x direction.",
    )
    parser.add_argument("--cpg_param_step_delta_m", type=float, default=0.05)
    parser.add_argument("--cpg_param_lift_delta_m", type=float, default=0.018)
    parser.add_argument("--cpg_param_stance_z_delta_m", type=float, default=0.018)
    parser.add_argument("--cpg_param_duty_delta", type=float, default=0.12)
    parser.add_argument("--cpg_param_roll_delta_rad", type=float, default=0.06)
    parser.add_argument("--cpg_param_positive_step_lift", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--cpg_param_command_gate", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--cpg_param_command_gate_reference", type=float, default=0.08)
    parser.add_argument("--cpg_param_command_gate_gamma", type=float, default=0.5)
    parser.add_argument("--actuator_kp", type=float, default=None)
    parser.add_argument("--actuator_kv", type=float, default=None)
    parser.add_argument("--actuator_force_limit", type=float, default=None)
    parser.add_argument("--joint_damping", type=float, default=None)
    parser.add_argument("--joint_armature", type=float, default=None)
    parser.add_argument("--slide_friction", type=float, default=None)
    parser.add_argument("--torsional_friction", type=float, default=None)
    parser.add_argument("--rolling_friction", type=float, default=None)
    parser.add_argument("--solref_time", type=float, default=None)
    parser.add_argument("--solref_damping", type=float, default=None)
    parser.add_argument("--tag", default="")
    parser.add_argument(
        "--zero_drift_check",
        action="store_true",
        help="Also run a zero-target rollout and report whether the MuJoCo model drifts without gait motion.",
    )
    parser.add_argument("--zero_drift_warning_threshold", type=float, default=0.01)
    parser.add_argument("--foot_diagnostics", action="store_true", help="Log per-leg contact, stance/swing, and slip metrics.")
    parser.add_argument("--foot_contact_force_threshold", type=float, default=1.0)
    parser.add_argument("--base_height_min", type=float, default=0.12)
    parser.add_argument("--projected_gravity_z_min", type=float, default=0.35)
    parser.add_argument("--output", type=Path, default=Path("logs/mujoco_sim2sim/eval_model_1799_fixed_vx.csv"))
    args = parser.parse_args()

    policy = _constant_policy(args.constant_action)
    if policy is None:
        policy = _load_policy(args.policy, zero_policy=args.zero_policy)
    variants = _select_variants(args.variants)
    cpg_fn = _make_cpg_fn(args)
    rows = [
        evaluate_one(policy, args, vx=vx, wz=args.wz, variant=variant, cpg_fn=cpg_fn)
        for variant in variants
        for vx in args.vx
    ]
    drift_rows: dict[str, dict[str, float | int | str]] = {}
    static_cpg_rows: dict[str, dict[str, float | int | str]] = {}
    if args.zero_drift_check:
        zero_policy = _load_policy(args.policy, zero_policy=True)
        for variant in variants:
            drift_rows[variant.name] = evaluate_one(
                zero_policy,
                args,
                vx=0.0,
                wz=0.0,
                variant=variant,
                cpg_fn=_zero_cpg_targets,
            )
            static_cpg_rows[variant.name] = evaluate_one(
                zero_policy,
                args,
                vx=0.0,
                wz=0.0,
                variant=variant,
                cpg_fn=cpg_fn,
            )
        for row in rows:
            drift = drift_rows[str(row["variant"])]
            static_cpg = static_cpg_rows[str(row["variant"])]
            zero_vx = float(drift["root_vx"])
            zero_wz = float(drift["root_wz_abs"])
            static_cpg_vx = float(static_cpg["root_vx"])
            static_cpg_wz = float(static_cpg["root_wz_abs"])
            net_vx = float(row["root_vx"]) - zero_vx
            net_err = math.sqrt((net_vx - float(row["vx_cmd"])) ** 2 + float(row["root_vy_abs"]) ** 2)
            static_cpg_net_vx = float(row["root_vx"]) - static_cpg_vx
            static_cpg_net_err = math.sqrt(
                (static_cpg_net_vx - float(row["vx_cmd"])) ** 2 + float(row["root_vy_abs"]) ** 2
            )
            row["zero_drift_root_vx"] = zero_vx
            row["zero_drift_root_wz_abs"] = zero_wz
            row["zero_drift_warning"] = abs(zero_vx) > args.zero_drift_warning_threshold
            row["net_root_vx"] = net_vx
            row["net_lin_vel_error"] = net_err
            row["static_cpg_root_vx"] = static_cpg_vx
            row["static_cpg_root_wz_abs"] = static_cpg_wz
            row["static_cpg_warning"] = abs(static_cpg_vx) > args.zero_drift_warning_threshold
            row["static_cpg_net_root_vx"] = static_cpg_net_vx
            row["static_cpg_net_lin_vel_error"] = static_cpg_net_err
    summary = {
        "checkpoint": str(args.policy),
        "model": str(args.model),
        "zero_policy": args.zero_policy,
        "constant_action": "" if args.constant_action is None else " ".join(str(x) for x in args.constant_action),
        "tag": args.tag,
        "cpg_mode": args.cpg_mode,
        "action_mode": args.action_mode,
        "cpg_target_scale": args.cpg_target_scale,
        "cpg_target_scale_mode": args.cpg_target_scale_mode,
        "residual_scale": args.residual_scale,
        "cpg_command_gamma": args.cpg_command_gamma,
        "cpg_command_reference": args.cpg_command_reference,
        "foot_ik_step_max": args.foot_ik_step_max,
        "foot_ik_lift_max": args.foot_ik_lift_max,
        "foot_ik_min_step": args.foot_ik_min_step,
        "foot_ik_min_lift": args.foot_ik_min_lift,
        "foot_ik_front_step_scale": args.foot_ik_front_step_scale,
        "foot_ik_hind_step_scale": args.foot_ik_hind_step_scale,
        "foot_ik_left_step_scale": args.foot_ik_left_step_scale,
        "foot_ik_right_step_scale": args.foot_ik_right_step_scale,
        "foot_ik_duty_factor": args.foot_ik_duty_factor,
        "foot_ik_stance_z": args.foot_ik_stance_z,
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
        "actuator_kp": args.actuator_kp,
        "actuator_kv": args.actuator_kv,
        "actuator_force_limit": args.actuator_force_limit,
        "joint_damping": args.joint_damping,
        "joint_armature": args.joint_armature,
        "slide_friction": args.slide_friction,
        "torsional_friction": args.torsional_friction,
        "rolling_friction": args.rolling_friction,
        "solref_time": args.solref_time,
        "solref_damping": args.solref_damping,
        "foot_diagnostics": args.foot_diagnostics,
        "foot_contact_force_threshold": args.foot_contact_force_threshold if args.foot_diagnostics else None,
        "foot_diag_geom_names": rows[0].get("foot_diag_geom_names", "") if args.foot_diagnostics else "",
        "mean_root_vx": sum(float(row["root_vx"]) for row in rows) / len(rows),
        "mean_root_wz": sum(float(row["root_wz"]) for row in rows) / len(rows),
        "mean_root_wz_abs": sum(float(row["root_wz_abs"]) for row in rows) / len(rows),
        "mean_lin_vel_error": sum(float(row["lin_vel_error"]) for row in rows) / len(rows),
        "mean_done_rate": sum(float(row["done_rate"]) for row in rows) / len(rows),
    }
    if args.foot_diagnostics:
        diagnostic_prefixes = (
            "foot_contact",
            "foot_all",
            "foot_no",
            "foot_diag",
            "foot_mean",
            "foot_max",
            "LF_",
            "RF_",
            "LH_",
            "RH_",
        )
        for key in rows[0].keys():
            if key.startswith(diagnostic_prefixes):
                values = [row[key] for row in rows if isinstance(row.get(key), (int, float))]
                if values:
                    summary[f"mean_{key}"] = sum(float(value) for value in values) / len(values)
    if args.zero_drift_check:
        summary["max_zero_drift_root_vx_abs"] = max(abs(float(row["root_vx"])) for row in drift_rows.values())
        summary["mean_net_root_vx"] = sum(float(row["net_root_vx"]) for row in rows) / len(rows)
        summary["mean_net_lin_vel_error"] = sum(float(row["net_lin_vel_error"]) for row in rows) / len(rows)
        summary["zero_drift_warning"] = summary["max_zero_drift_root_vx_abs"] > args.zero_drift_warning_threshold
        summary["max_static_cpg_root_vx_abs"] = max(
            abs(float(row["root_vx"])) for row in static_cpg_rows.values()
        )
        summary["mean_static_cpg_net_root_vx"] = (
            sum(float(row["static_cpg_net_root_vx"]) for row in rows) / len(rows)
        )
        summary["mean_static_cpg_net_lin_vel_error"] = (
            sum(float(row["static_cpg_net_lin_vel_error"]) for row in rows) / len(rows)
        )
        summary["static_cpg_warning"] = (
            summary["max_static_cpg_root_vx_abs"] > args.zero_drift_warning_threshold
        )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    args.output.with_suffix(".json").write_text(json.dumps({"summary": summary, "rows": rows}, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))
    print(f"wrote {args.output}")


if __name__ == "__main__":
    main()
