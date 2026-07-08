from __future__ import annotations

import argparse
import csv
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Callable

from rt_robot_isaaclab.isaac_paths import enable_local_urdf_importer, ensure_isaaclab_source_paths
from rt_robot_isaaclab.specs import ACTION_DIM


@dataclass(frozen=True)
class ProbeVariant:
    name: str
    signs: tuple[float, ...]


def _make_variants() -> list[ProbeVariant]:
    base = [1.0] * ACTION_DIM

    def variant(name: str, indices: list[int]) -> ProbeVariant:
        signs = base.copy()
        for idx in indices:
            signs[idx] *= -1.0
        return ProbeVariant(name=name, signs=tuple(signs))

    return [
        ProbeVariant("default", tuple(base)),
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


def _patch_cpg_for_variant(variant: ProbeVariant):
    import torch
    import rt_robot_isaaclab.cpg as cpg
    import rt_robot_isaaclab.tasks.cpg_residual.rt_robot_env as env_mod

    original = env_mod.cpg_targets_rad
    signs = torch.tensor(variant.signs)

    def patched(phase, commands):
        local_signs = signs.to(device=phase.device, dtype=phase.dtype)
        return cpg.cpg_targets_rad(phase, commands) * local_signs

    env_mod.cpg_targets_rad = patched
    return original


def _restore_cpg(original: Callable):
    import rt_robot_isaaclab.tasks.cpg_residual.rt_robot_env as env_mod

    env_mod.cpg_targets_rad = original


def _set_command(core, vx: float, wz: float):
    core._commands[:, 0] = vx
    core._commands[:, 1] = 0.0
    core._commands[:, 2] = wz
    core._command_timer[:] = 0.0


def _run_variant(env, core, variant: ProbeVariant, vx: float, wz: float, steps: int, settle_steps: int) -> dict:
    import torch

    original_cpg = _patch_cpg_for_variant(variant)
    try:
        env.reset()
        core._phase[:] = 0.0
        _set_command(core, vx, wz)
        actions = torch.zeros((core.num_envs, ACTION_DIM), device=core.device)

        samples: list[dict] = []
        term_count = 0.0
        timeout_count = 0.0
        for step in range(steps):
            _, _, terminated, truncated, _ = env.step(actions)
            _set_command(core, vx, wz)
            if step >= settle_steps:
                root_lin = core._robot.data.root_lin_vel_b
                root_ang = core._robot.data.root_ang_vel_b
                root_pos = core._robot.data.root_pos_w
                samples.append(
                    {
                        "root_vx": torch.mean(root_lin[:, 0]).item(),
                        "root_vy_abs": torch.mean(torch.abs(root_lin[:, 1])).item(),
                        "root_wz": torch.mean(root_ang[:, 2]).item(),
                        "root_wz_abs": torch.mean(torch.abs(root_ang[:, 2])).item(),
                        "base_height": torch.mean(root_pos[:, 2]).item(),
                    }
                )
                term_count += torch.mean(terminated.float()).item()
                timeout_count += torch.mean(truncated.float()).item()

        count = max(1, len(samples))
        avg = {key: sum(item[key] for item in samples) / count for key in samples[0].keys()}
        termination_rate = term_count / count
        timeout_rate = timeout_count / count
        score = avg["root_vx"] - 0.35 * avg["root_wz_abs"] - 0.8 * termination_rate
        return {
            "variant": variant.name,
            "vx_cmd": vx,
            "wz_cmd": wz,
            "score": score,
            "termination_rate": termination_rate,
            "timeout_rate": timeout_rate,
            **avg,
        }
    finally:
        _restore_cpg(original_cpg)


def main() -> None:
    if os.environ.get("OMNI_KIT_ACCEPT_EULA", "").upper() not in {"YES", "Y", "1", "TRUE"}:
        raise SystemExit("Set OMNI_KIT_ACCEPT_EULA=YES after you personally accept the NVIDIA Omniverse EULA.")

    ensure_isaaclab_source_paths()

    from isaaclab.app import AppLauncher

    parser = argparse.ArgumentParser(description="Probe scripted CPG variants without PPO.")
    parser.add_argument("--task", default="RtRobot-CpgResidual-Direct-v0")
    parser.add_argument("--num_envs", type=int, default=8)
    parser.add_argument("--steps", type=int, default=420)
    parser.add_argument("--settle_steps", type=int, default=120)
    parser.add_argument("--vx", type=float, nargs="+", default=[0.04, 0.08])
    parser.add_argument("--wz", type=float, default=0.0)
    parser.add_argument("--variants", nargs="+", default=None, help="Optional variant names to run, for example: default.")
    parser.add_argument("--output", type=Path, default=Path("logs/rl_isaaclab/gait_probe/scripted_gait_probe.csv"))
    AppLauncher.add_app_launcher_args(parser)
    args = parser.parse_args()
    args.headless = True

    app_launcher = AppLauncher(args)
    simulation_app = app_launcher.app
    enable_local_urdf_importer()

    import gymnasium as gym
    from isaaclab_tasks.utils import parse_env_cfg

    import rt_robot_isaaclab.tasks  # noqa: F401

    env = None
    try:
        env_cfg = parse_env_cfg(args.task, device=args.device, num_envs=args.num_envs)
        env = gym.make(args.task, cfg=env_cfg, render_mode=None)
        core = env.unwrapped

        variants = _make_variants()
        if args.variants is not None:
            requested = set(args.variants)
            variants = [variant for variant in variants if variant.name in requested]
            missing = requested - {variant.name for variant in variants}
            if missing:
                raise ValueError(f"Unknown variants requested: {sorted(missing)}")

        rows = []
        for variant in variants:
            for vx in args.vx:
                rows.append(_run_variant(env, core, variant, vx=vx, wz=args.wz, steps=args.steps, settle_steps=args.settle_steps))

        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("w", newline="", encoding="utf-8") as f:
            fieldnames = [
                "variant",
                "vx_cmd",
                "wz_cmd",
                "score",
                "root_vx",
                "root_vy_abs",
                "root_wz",
                "root_wz_abs",
                "base_height",
                "termination_rate",
                "timeout_rate",
            ]
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)

        print(f"wrote {args.output}")
        print("top variants by score:")
        for row in sorted(rows, key=lambda item: item["score"], reverse=True)[:8]:
            print(
                f"{row['variant']:22s} vx_cmd={row['vx_cmd']:.3f} "
                f"score={row['score']:+.4f} root_vx={row['root_vx']:+.4f} "
                f"wz_abs={row['root_wz_abs']:.4f} height={row['base_height']:.3f} "
                f"term={row['termination_rate']:.3f}"
            )
    finally:
        if env is not None:
            env.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
