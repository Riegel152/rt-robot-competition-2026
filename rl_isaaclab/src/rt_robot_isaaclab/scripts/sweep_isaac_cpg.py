from __future__ import annotations

import argparse
import csv
import json
import os
from itertools import product
from pathlib import Path

from rt_robot_isaaclab.isaac_paths import enable_local_urdf_importer, ensure_isaaclab_source_paths


def _parse_values(text: str) -> list[float]:
    return [float(item.strip()) for item in text.split(",") if item.strip()]


def _set_command(core, vx: float, wz: float) -> None:
    core._commands[:, 0] = vx
    core._commands[:, 1] = 0.0
    core._commands[:, 2] = wz
    core._command_timer[:] = 0.0


def _scalar_mean(tensor) -> float:
    return float(tensor.mean().detach().cpu().item())


def _apply_combo(core, combo: dict[str, float | str]) -> None:
    core.cfg.action_mode = str(combo["action_mode"])
    core.cfg.cpg_target_scale_mode = str(combo["cpg_target_scale_mode"])
    core.cfg.cpg_target_scale_range = (float(combo["cpg_target_scale"]), float(combo["cpg_target_scale"]))
    core.cfg.residual_action_scale_range = (
        float(combo["residual_action_scale"]),
        float(combo["residual_action_scale"]),
    )
    core.cfg.cpg_frequency_hz = float(combo["cpg_frequency_hz"])
    core.cfg.foot_ik_step_max_m = float(combo["foot_ik_step_max_m"])
    core.cfg.foot_ik_lift_max_m = float(combo["foot_ik_lift_max_m"])
    core.cfg.foot_ik_min_step_m = float(combo["foot_ik_min_step_m"])
    core.cfg.foot_ik_min_lift_m = float(combo["foot_ik_min_lift_m"])
    core.cfg.foot_ik_duty_factor = float(combo["foot_ik_duty_factor"])
    core.cfg.foot_ik_command_reference = float(combo["foot_ik_command_reference"])
    core.cfg.foot_ik_front_step_scale = float(combo["foot_ik_front_step_scale"])
    core.cfg.foot_ik_hind_step_scale = float(combo["foot_ik_hind_step_scale"])
    core.cfg.foot_ik_left_step_scale = float(combo["foot_ik_left_step_scale"])
    core.cfg.foot_ik_right_step_scale = float(combo["foot_ik_right_step_scale"])
    core.cfg.foot_ik_stance_z_m = float(combo["foot_ik_stance_z_m"])
    core.cfg.foot_ik_stance_direction = float(combo["foot_ik_stance_direction"])


def _score(rows: list[dict[str, float | int | str]]) -> float:
    mean_root_vx = sum(float(row["root_vx"]) for row in rows) / len(rows)
    mean_wz_abs = sum(float(row["root_wz_abs"]) for row in rows) / len(rows)
    mean_vy_abs = sum(float(row["root_vy_abs"]) for row in rows) / len(rows)
    mean_error = sum(float(row["lin_vel_error"]) for row in rows) / len(rows)
    mean_done = sum(float(row["done_rate"]) for row in rows) / len(rows)
    min_root_vx = min(float(row["root_vx"]) for row in rows)
    no_motion_penalty = max(0.0, 0.004 - min_root_vx) * 3.0
    return mean_root_vx - 0.35 * mean_wz_abs - 0.20 * mean_vy_abs - 0.45 * mean_error - mean_done - no_motion_penalty


def _append_rows(path: Path, rows: list[dict[str, float | int | str]]) -> None:
    if not rows:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    write_header = not path.exists() or path.stat().st_size == 0
    with path.open("a", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        if write_header:
            writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    if os.environ.get("OMNI_KIT_ACCEPT_EULA", "").upper() not in {"YES", "Y", "1", "TRUE"}:
        raise SystemExit("Set OMNI_KIT_ACCEPT_EULA=YES after you personally accept the NVIDIA Omniverse EULA.")

    ensure_isaaclab_source_paths()

    import tensordict  # noqa: F401
    from rsl_rl.runners import OnPolicyRunner  # noqa: F401

    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description="Sweep Isaac CPG-only parameters in one app session.")
    parser.add_argument("--task", default="RtRobot-CpgResidual-Direct-v0")
    parser.add_argument("--num_envs", type=int, default=8)
    parser.add_argument("--steps", type=int, default=220)
    parser.add_argument("--settle_steps", type=int, default=80)
    parser.add_argument("--vx", type=float, nargs="+", default=[0.02, 0.03, 0.04])
    parser.add_argument("--wz", type=float, default=0.0)
    parser.add_argument("--action_mode", choices=["joint_residual", "cpg_param_residual"], default="cpg_param_residual")
    parser.add_argument("--cpg_target_scale_mode", choices=["full", "delta"], default="delta")
    parser.add_argument("--cpg_target_scale", default="0.6,0.8")
    parser.add_argument("--residual_action_scale", default="0.0")
    parser.add_argument("--cpg_frequency_hz", default="1.0")
    parser.add_argument("--foot_ik_step_max_m", default="0.05")
    parser.add_argument("--foot_ik_lift_max_m", default="0.012,0.016")
    parser.add_argument("--foot_ik_min_step_m", default="0.0")
    parser.add_argument("--foot_ik_min_lift_m", default="0.0")
    parser.add_argument("--foot_ik_duty_factor", default="0.50,0.55,0.60")
    parser.add_argument("--foot_ik_command_reference", default="0.06")
    parser.add_argument("--foot_ik_front_step_scale", default="1.0")
    parser.add_argument("--foot_ik_hind_step_scale", default="1.0")
    parser.add_argument("--foot_ik_left_step_scale", default="1.0")
    parser.add_argument("--foot_ik_right_step_scale", default="1.0")
    parser.add_argument("--foot_ik_stance_z_m", default="-0.300")
    parser.add_argument("--foot_ik_stance_direction", default="-1.0")
    parser.add_argument("--action_0_step", default="0.0")
    parser.add_argument("--action_1_lift", default="0.0")
    parser.add_argument("--action_2_stance_z", default="0.0")
    parser.add_argument("--action_3_duty", default="0.0")
    parser.add_argument("--action_4_roll", default="0.0")
    parser.add_argument("--start_combo", type=int, default=0)
    parser.add_argument("--max_combos", type=int, default=None)
    parser.add_argument("--output", type=Path, default=Path("logs/rl_isaaclab/eval/sweep_isaac_cpg.csv"))
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()

    app_launcher = AppLauncher(args)
    simulation_app = app_launcher.app
    enable_local_urdf_importer()

    import gymnasium as gym
    import torch
    from isaaclab_tasks.utils import parse_env_cfg
    from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper

    import rt_robot_isaaclab.tasks  # noqa: F401

    grid = {
        "cpg_target_scale": _parse_values(args.cpg_target_scale),
        "residual_action_scale": _parse_values(args.residual_action_scale),
        "cpg_frequency_hz": _parse_values(args.cpg_frequency_hz),
        "foot_ik_step_max_m": _parse_values(args.foot_ik_step_max_m),
        "foot_ik_lift_max_m": _parse_values(args.foot_ik_lift_max_m),
        "foot_ik_min_step_m": _parse_values(args.foot_ik_min_step_m),
        "foot_ik_min_lift_m": _parse_values(args.foot_ik_min_lift_m),
        "foot_ik_duty_factor": _parse_values(args.foot_ik_duty_factor),
        "foot_ik_command_reference": _parse_values(args.foot_ik_command_reference),
        "foot_ik_front_step_scale": _parse_values(args.foot_ik_front_step_scale),
        "foot_ik_hind_step_scale": _parse_values(args.foot_ik_hind_step_scale),
        "foot_ik_left_step_scale": _parse_values(args.foot_ik_left_step_scale),
        "foot_ik_right_step_scale": _parse_values(args.foot_ik_right_step_scale),
        "foot_ik_stance_z_m": _parse_values(args.foot_ik_stance_z_m),
        "foot_ik_stance_direction": _parse_values(args.foot_ik_stance_direction),
        "action_0_step": _parse_values(args.action_0_step),
        "action_1_lift": _parse_values(args.action_1_lift),
        "action_2_stance_z": _parse_values(args.action_2_stance_z),
        "action_3_duty": _parse_values(args.action_3_duty),
        "action_4_roll": _parse_values(args.action_4_roll),
    }
    keys = list(grid.keys())
    raw_env = None
    wrapped_env = None
    try:
        env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs)
        env_cfg.action_mode = args.action_mode
        env_cfg.cpg_target_scale_mode = args.cpg_target_scale_mode
        raw_env = gym.make(args.task, cfg=env_cfg, render_mode=None)
        wrapped_env = RslRlVecEnvWrapper(raw_env)
        core = wrapped_env.unwrapped

        combo_count = 1
        for values in grid.values():
            combo_count *= len(values)
        args.output.parent.mkdir(parents=True, exist_ok=True)
        detail_path = args.output.with_name(args.output.stem + "_details.csv")
        if args.start_combo == 0:
            args.output.write_text("", encoding="utf-8")
            detail_path.write_text("", encoding="utf-8")
        completed = 0
        for combo_index, combo_values in enumerate(product(*(grid[key] for key in keys))):
            if combo_index < args.start_combo:
                continue
            if args.max_combos is not None and completed >= args.max_combos:
                break
            combo = dict(zip(keys, combo_values))
            combo["action_mode"] = args.action_mode
            combo["cpg_target_scale_mode"] = args.cpg_target_scale_mode
            tag = f"combo_{combo_index}"
            _apply_combo(core, combo)

            combo_rows: list[dict[str, float | int | str]] = []
            for vx in args.vx:
                obs, _ = wrapped_env.reset()
                core._phase[:] = 0.0
                _set_command(core, vx, args.wz)
                previous_actions = torch.zeros((core.num_envs, core.action_space.shape[-1]), device=core.device)

                samples: list[dict[str, float]] = []
                done_count = 0.0
                base_height_count = 0.0
                base_contact_count = 0.0
                tilt_count = 0.0
                timeout_count = 0.0
                for step in range(args.steps):
                    actions = torch.zeros(
                        (core.num_envs, core.action_space.shape[-1]),
                        dtype=torch.float32,
                        device=args.device,
                    )
                    actions[:, 0] = float(combo["action_0_step"])
                    actions[:, 1] = float(combo["action_1_lift"])
                    actions[:, 2] = float(combo["action_2_stance_z"])
                    actions[:, 3] = float(combo["action_3_duty"])
                    actions[:, 4] = float(combo["action_4_roll"])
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
                                "action_rate": _scalar_mean(action_rate),
                            }
                        )
                        done_count += _scalar_mean(dones.float())
                        base_height_count += _scalar_mean(core._last_base_height_bad.float())
                        base_contact_count += _scalar_mean(core._last_base_contact.float())
                        tilt_count += _scalar_mean(core._last_tilt_bad.float())
                        timeout_count += _scalar_mean(core._last_timeout.float())
                    previous_actions = actions.to(core.device).clone()

                count = max(1, len(samples))
                avg = {key: sum(item[key] for item in samples) / count for key in samples[0].keys()}
                row = {
                    "tag": tag,
                    "vx_cmd": vx,
                    "wz_cmd": args.wz,
                    "steps": args.steps,
                    "settle_steps": args.settle_steps,
                    "done_rate": done_count / count,
                    "base_height_termination": base_height_count / count,
                    "base_contact_termination": base_contact_count / count,
                    "tilt_termination": tilt_count / count,
                    "timeout_rate": timeout_count / count,
                    **combo,
                    **avg,
                }
                combo_rows.append(row)

            summary = {
                "tag": tag,
                **combo,
                "vx_count": len(args.vx),
                "score": _score(combo_rows),
                "mean_root_vx": sum(float(row["root_vx"]) for row in combo_rows) / len(combo_rows),
                "min_root_vx": min(float(row["root_vx"]) for row in combo_rows),
                "mean_root_wz_abs": sum(float(row["root_wz_abs"]) for row in combo_rows) / len(combo_rows),
                "max_root_wz_abs": max(float(row["root_wz_abs"]) for row in combo_rows),
                "mean_root_vy_abs": sum(float(row["root_vy_abs"]) for row in combo_rows) / len(combo_rows),
                "mean_lin_vel_error": sum(float(row["lin_vel_error"]) for row in combo_rows) / len(combo_rows),
                "mean_done_rate": sum(float(row["done_rate"]) for row in combo_rows) / len(combo_rows),
            }
            _append_rows(args.output, [summary])
            _append_rows(detail_path, combo_rows)
            print(
                f"{tag}/{combo_count - 1} score={summary['score']:+.5f} "
                f"vx={summary['mean_root_vx']:+.5f} min_vx={summary['min_root_vx']:+.5f} "
                f"wz={summary['mean_root_wz_abs']:.5f} max_wz={summary['max_root_wz_abs']:.5f} "
                f"err={summary['mean_lin_vel_error']:.5f} params={combo}",
                flush=True,
            )
            completed += 1

        summaries = list(csv.DictReader(args.output.open(encoding="utf-8"))) if args.output.stat().st_size else []
        detail_rows = list(csv.DictReader(detail_path.open(encoding="utf-8"))) if detail_path.stat().st_size else []
        args.output.with_suffix(".json").write_text(
            json.dumps({"summaries": summaries, "rows": detail_rows}, indent=2),
            encoding="utf-8",
        )
        print(f"wrote {args.output}")
        print(f"wrote {detail_path}")
    finally:
        if wrapped_env is not None:
            wrapped_env.close()
        elif raw_env is not None:
            raw_env.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
