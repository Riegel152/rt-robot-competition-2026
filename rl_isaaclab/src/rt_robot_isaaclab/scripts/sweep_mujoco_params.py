from __future__ import annotations

import argparse
import csv
import json
import math
from argparse import Namespace
from itertools import product
from pathlib import Path

from rt_robot_isaaclab.cpg import (
    FOOT_IK_DUTY_FACTOR,
    FOOT_IK_LIFT_MAX_M,
    FOOT_IK_STANCE_DIRECTION,
    FOOT_IK_STANCE_Z_M,
)
from rt_robot_isaaclab.specs import RL_ROOT

from .evaluate_mujoco_sim2sim import (
    _constant_policy,
    _load_policy,
    _make_cpg_fn,
    _select_variants,
    _zero_cpg_targets,
    evaluate_one,
)


def _parse_values(text: str) -> list[float | None]:
    values: list[float | None] = []
    for item in text.split(","):
        item = item.strip()
        if item.lower() in {"none", "default", ""}:
            values.append(None)
        else:
            values.append(float(item))
    return values


def _mean(values: list[float]) -> float:
    return float(sum(values) / max(1, len(values)))


def _score(rows: list[dict]) -> float:
    vx_key = "net_root_vx" if "net_root_vx" in rows[0] else "root_vx"
    root = _mean([float(row[vx_key]) for row in rows])
    wz = _mean([float(row["root_wz_abs"]) for row in rows])
    err = _mean([float(row["lin_vel_error"]) for row in rows])
    done = _mean([float(row["done_rate"]) for row in rows])
    track_err = _mean([abs(float(row["vx_cmd"]) - float(row[vx_key])) for row in rows])
    return root - 0.35 * wz - 0.8 * done - 0.25 * err - 0.5 * track_err


def main() -> None:
    parser = argparse.ArgumentParser(description="Sweep MuJoCo sim2sim contact and actuator parameters.")
    parser.add_argument("--policy", type=Path, default=Path("exports/rt_robot_cpg_residual_overguard_01_model_1799.onnx"))
    parser.add_argument("--model", type=Path, default=RL_ROOT / "assets" / "rt_robot_12dof_mujoco.xml")
    parser.add_argument("--zero_policy", action="store_true")
    parser.add_argument("--variants", nargs="+", default=["default"])
    parser.add_argument("--vx", type=float, nargs="+", default=[0.04, 0.08])
    parser.add_argument("--wz", type=float, default=0.0)
    parser.add_argument("--steps", type=int, default=260)
    parser.add_argument("--settle_steps", type=int, default=80)
    parser.add_argument("--decimation", type=int, default=4)
    parser.add_argument("--cpg_frequency_hz", type=float, default=1.0)
    parser.add_argument("--cpg_mode", choices=["default", "foot_ik", "legacy"], default="foot_ik")
    parser.add_argument("--action_mode", choices=["joint_residual", "cpg_param_residual"], default="cpg_param_residual")
    parser.add_argument("--cpg_target_scale", default="0.6")
    parser.add_argument("--cpg_target_scale_mode", choices=["full", "delta"], default="delta")
    parser.add_argument("--residual_scale", default="1.0")
    parser.add_argument("--cpg_command_gamma", default="1.0")
    parser.add_argument("--cpg_command_reference", default="0.06")
    parser.add_argument("--foot_ik_step_max", default="0.05")
    parser.add_argument("--foot_ik_lift_max", default=str(FOOT_IK_LIFT_MAX_M))
    parser.add_argument("--foot_ik_min_step", default="0.0")
    parser.add_argument("--foot_ik_min_lift", default="0.0")
    parser.add_argument("--foot_ik_front_step_scale", default="1.0")
    parser.add_argument("--foot_ik_hind_step_scale", default="1.0")
    parser.add_argument("--foot_ik_left_step_scale", default="1.0")
    parser.add_argument("--foot_ik_right_step_scale", default="1.0")
    parser.add_argument("--foot_ik_duty_factor", default=str(FOOT_IK_DUTY_FACTOR))
    parser.add_argument("--foot_ik_stance_z", default=str(FOOT_IK_STANCE_Z_M))
    parser.add_argument("--foot_ik_command_reference", default="0.06")
    parser.add_argument("--foot_ik_stance_direction", default=str(FOOT_IK_STANCE_DIRECTION))
    parser.add_argument("--cpg_param_step_delta_m", type=float, default=0.05)
    parser.add_argument("--cpg_param_lift_delta_m", type=float, default=0.018)
    parser.add_argument("--cpg_param_stance_z_delta_m", type=float, default=0.018)
    parser.add_argument("--cpg_param_duty_delta", type=float, default=0.12)
    parser.add_argument("--cpg_param_roll_delta_rad", type=float, default=0.06)
    parser.add_argument("--cpg_param_positive_step_lift", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--cpg_param_command_gate", action=argparse.BooleanOptionalAction, default=False)
    parser.add_argument("--cpg_param_command_gate_reference", type=float, default=0.08)
    parser.add_argument("--cpg_param_command_gate_gamma", type=float, default=0.5)
    parser.add_argument("--action_0_step", default="0.0")
    parser.add_argument("--action_1_lift", default="0.0")
    parser.add_argument("--action_2_stance_z", default="0.0")
    parser.add_argument("--action_3_duty", default="0.0")
    parser.add_argument("--action_4_roll", default="0.0")
    parser.add_argument("--actuator_kp", default="none")
    parser.add_argument("--actuator_kv", default="none")
    parser.add_argument("--actuator_force_limit", default="none")
    parser.add_argument("--joint_damping", default="none")
    parser.add_argument("--joint_armature", default="none")
    parser.add_argument("--slide_friction", default="none")
    parser.add_argument("--torsional_friction", default="none")
    parser.add_argument("--rolling_friction", default="none")
    parser.add_argument("--solref_time", default="none")
    parser.add_argument("--solref_damping", default="none")
    parser.add_argument("--base_height_min", type=float, default=0.12)
    parser.add_argument("--projected_gravity_z_min", type=float, default=0.35)
    parser.add_argument("--zero_drift_check", action="store_true")
    parser.add_argument("--zero_drift_warning_threshold", type=float, default=0.01)
    parser.add_argument("--foot_diagnostics", action="store_true")
    parser.add_argument("--foot_contact_force_threshold", type=float, default=1.0)
    parser.add_argument("--output", type=Path, default=Path("logs/mujoco_sim2sim/param_sweep.csv"))
    args = parser.parse_args()

    grid = {
        "cpg_target_scale": _parse_values(args.cpg_target_scale),
        "residual_scale": _parse_values(args.residual_scale),
        "cpg_command_gamma": _parse_values(args.cpg_command_gamma),
        "cpg_command_reference": _parse_values(args.cpg_command_reference),
        "foot_ik_step_max": _parse_values(args.foot_ik_step_max),
        "foot_ik_lift_max": _parse_values(args.foot_ik_lift_max),
        "foot_ik_min_step": _parse_values(args.foot_ik_min_step),
        "foot_ik_min_lift": _parse_values(args.foot_ik_min_lift),
        "foot_ik_front_step_scale": _parse_values(args.foot_ik_front_step_scale),
        "foot_ik_hind_step_scale": _parse_values(args.foot_ik_hind_step_scale),
        "foot_ik_left_step_scale": _parse_values(args.foot_ik_left_step_scale),
        "foot_ik_right_step_scale": _parse_values(args.foot_ik_right_step_scale),
        "foot_ik_duty_factor": _parse_values(args.foot_ik_duty_factor),
        "foot_ik_stance_z": _parse_values(args.foot_ik_stance_z),
        "foot_ik_command_reference": _parse_values(args.foot_ik_command_reference),
        "foot_ik_stance_direction": _parse_values(args.foot_ik_stance_direction),
        "action_0_step": _parse_values(args.action_0_step),
        "action_1_lift": _parse_values(args.action_1_lift),
        "action_2_stance_z": _parse_values(args.action_2_stance_z),
        "action_3_duty": _parse_values(args.action_3_duty),
        "action_4_roll": _parse_values(args.action_4_roll),
        "actuator_kp": _parse_values(args.actuator_kp),
        "actuator_kv": _parse_values(args.actuator_kv),
        "actuator_force_limit": _parse_values(args.actuator_force_limit),
        "joint_damping": _parse_values(args.joint_damping),
        "joint_armature": _parse_values(args.joint_armature),
        "slide_friction": _parse_values(args.slide_friction),
        "torsional_friction": _parse_values(args.torsional_friction),
        "rolling_friction": _parse_values(args.rolling_friction),
        "solref_time": _parse_values(args.solref_time),
        "solref_damping": _parse_values(args.solref_damping),
    }

    policy = _load_policy(args.policy, zero_policy=args.zero_policy)
    zero_policy = _load_policy(args.policy, zero_policy=True)
    variants = _select_variants(args.variants)
    summaries: list[dict] = []
    detail_rows: list[dict] = []
    keys = list(grid.keys())
    for combo_index, combo in enumerate(product(*(grid[key] for key in keys))):
        combo_values = dict(zip(keys, combo))
        tag = "combo_" + str(combo_index)
        eval_args = Namespace(
            policy=args.policy,
            model=args.model,
            zero_policy=args.zero_policy,
            variants=args.variants,
            vx=args.vx,
            wz=args.wz,
            steps=args.steps,
            settle_steps=args.settle_steps,
            decimation=args.decimation,
            cpg_frequency_hz=args.cpg_frequency_hz,
            cpg_mode=args.cpg_mode,
            action_mode=args.action_mode,
            cpg_target_scale_mode=args.cpg_target_scale_mode,
            cpg_param_step_delta_m=args.cpg_param_step_delta_m,
            cpg_param_lift_delta_m=args.cpg_param_lift_delta_m,
            cpg_param_stance_z_delta_m=args.cpg_param_stance_z_delta_m,
            cpg_param_duty_delta=args.cpg_param_duty_delta,
            cpg_param_roll_delta_rad=args.cpg_param_roll_delta_rad,
            cpg_param_positive_step_lift=args.cpg_param_positive_step_lift,
            cpg_param_command_gate=args.cpg_param_command_gate,
            cpg_param_command_gate_reference=args.cpg_param_command_gate_reference,
            cpg_param_command_gate_gamma=args.cpg_param_command_gate_gamma,
            constant_action=[
                float(combo_values["action_0_step"]),
                float(combo_values["action_1_lift"]),
                float(combo_values["action_2_stance_z"]),
                float(combo_values["action_3_duty"]),
                float(combo_values["action_4_roll"]),
            ],
            zero_drift_check=args.zero_drift_check,
            zero_drift_warning_threshold=args.zero_drift_warning_threshold,
            foot_diagnostics=args.foot_diagnostics,
            foot_contact_force_threshold=args.foot_contact_force_threshold,
            base_height_min=args.base_height_min,
            projected_gravity_z_min=args.projected_gravity_z_min,
            tag=tag,
            **combo_values,
        )
        cpg_fn = _make_cpg_fn(eval_args)
        combo_policy = _constant_policy(eval_args.constant_action)
        if combo_policy is None:
            combo_policy = policy
        rows = [
            evaluate_one(combo_policy, eval_args, vx=vx, wz=args.wz, variant=variant, cpg_fn=cpg_fn)
            for variant in variants
            for vx in args.vx
        ]
        if args.zero_drift_check:
            drift_rows = {
                variant.name: evaluate_one(
                    zero_policy,
                    eval_args,
                    vx=0.0,
                    wz=0.0,
                    variant=variant,
                    cpg_fn=_zero_cpg_targets,
                )
                for variant in variants
            }
            static_cpg_rows = {
                variant.name: evaluate_one(
                    zero_policy,
                    eval_args,
                    vx=0.0,
                    wz=0.0,
                    variant=variant,
                    cpg_fn=cpg_fn,
                )
                for variant in variants
            }
            for row in rows:
                drift = drift_rows[str(row["variant"])]
                static_cpg = static_cpg_rows[str(row["variant"])]
                zero_vx = float(drift["root_vx"])
                zero_wz = float(drift["root_wz_abs"])
                static_cpg_vx = float(static_cpg["root_vx"])
                static_cpg_wz = float(static_cpg["root_wz_abs"])
                net_vx = float(row["root_vx"]) - zero_vx
                row["zero_drift_root_vx"] = zero_vx
                row["zero_drift_root_wz_abs"] = zero_wz
                row["zero_drift_warning"] = abs(zero_vx) > args.zero_drift_warning_threshold
                row["net_root_vx"] = net_vx
                row["net_lin_vel_error"] = math.sqrt(
                    (net_vx - float(row["vx_cmd"])) ** 2 + float(row["root_vy_abs"]) ** 2
                )
                row["static_cpg_root_vx"] = static_cpg_vx
                row["static_cpg_root_wz_abs"] = static_cpg_wz
                row["static_cpg_warning"] = abs(static_cpg_vx) > args.zero_drift_warning_threshold
                row["static_cpg_net_root_vx"] = float(row["root_vx"]) - static_cpg_vx
        detail_rows.extend(rows)
        summary = {
            "tag": tag,
            **combo_values,
            "cpg_mode": args.cpg_mode,
            "action_mode": args.action_mode,
            "cpg_target_scale_mode": args.cpg_target_scale_mode,
            "zero_policy": args.zero_policy,
            "variant_count": len(variants),
            "vx_count": len(args.vx),
            "score": _score(rows),
            "mean_root_vx": _mean([float(row["root_vx"]) for row in rows]),
            "mean_net_root_vx": _mean([float(row.get("net_root_vx", row["root_vx"])) for row in rows]),
            "mean_root_wz_abs": _mean([float(row["root_wz_abs"]) for row in rows]),
            "mean_lin_vel_error": _mean([float(row["lin_vel_error"]) for row in rows]),
            "mean_net_lin_vel_error": _mean([float(row.get("net_lin_vel_error", row["lin_vel_error"])) for row in rows]),
            "mean_done_rate": _mean([float(row["done_rate"]) for row in rows]),
        }
        summaries.append(summary)
        print(
            f"{tag} score={summary['score']:+.5f} root={summary['mean_root_vx']:+.5f} "
            f"wz={summary['mean_root_wz_abs']:.5f} err={summary['mean_lin_vel_error']:.5f} "
            f"params={combo_values}"
        )

    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(summaries[0].keys()))
        writer.writeheader()
        writer.writerows(summaries)
    detail_path = args.output.with_name(args.output.stem + "_details.csv")
    with detail_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(detail_rows[0].keys()))
        writer.writeheader()
        writer.writerows(detail_rows)
    args.output.with_suffix(".json").write_text(json.dumps({"summaries": summaries}, indent=2), encoding="utf-8")
    print(f"wrote {args.output}")
    print(f"wrote {detail_path}")


if __name__ == "__main__":
    main()
