#!/usr/bin/env python3
"""Print the next safe field actions for the three-part robot integration."""

from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path


def project_root_from_script() -> Path:
    return Path(__file__).resolve().parents[1]


def latest_record(records_dir: Path, pattern: str) -> Path | None:
    paths = sorted(records_dir.glob(pattern), key=lambda item: item.stat().st_mtime, reverse=True)
    return paths[0] if paths else None


def rel(path: Path, root: Path) -> str:
    try:
        return str(path.relative_to(root)).replace("\\", "/")
    except ValueError:
        return str(path)


def build_markdown(root: Path) -> str:
    records_dir = root / "docs" / "03_test_records"
    latest_progress = latest_record(records_dir, "*_project_progress_summary.md")
    latest_integration = latest_record(records_dir, "*_three_part_integration_pipeline.md")
    latest_slam_pipeline = latest_record(records_dir, "*_slam_navigation_pipeline.md")
    latest_stm32_pipeline = latest_record(records_dir, "*_stm32_chassis_pipeline.md")
    latest_stm32 = latest_record(records_dir, "*_stm32_serial_path_diagnosis.md")
    latest_watch = latest_record(records_dir, "*_hardware_bringup_watch.md")
    latest_vision_pipeline = latest_record(records_dir, "*_maixcampro_vision_pipeline.md")

    now = datetime.now().astimezone().isoformat(timespec="seconds")
    lines: list[str] = []
    lines.append("# RT Robot Next Field Actions")
    lines.append("")
    lines.append(f"- Generated: {now}")
    lines.append(f"- Project: `{root}`")
    lines.append("- Safety: no nonzero motion command is part of this checklist.")
    lines.append("- Field demo runbook: `docs/07_field_demo_runbook.md`")
    lines.append("")
    lines.append("## Current Blockers")
    lines.append("")
    lines.append("- SLAM/navigation is waiting for `/odom` and `odom -> base_link` from STM32.")
    lines.append("- MaixCAM USB network is reachable, but the MaixCAM client is not connected to RK TCP `9100` yet.")
    lines.append("- STM32 USB-UART is visible as `/dev/ttyCH341USB0`, but no shell/protocol bytes have been received.")
    lines.append("")
    lines.append("## Action 1: Start MaixCAM Client")
    lines.append("")
    lines.append("Run on the MaixCAM Pro terminal:")
    lines.append("")
    lines.append("```bash")
    lines.append("wget -O - http://10.103.141.100:18080/install_maixcampro_from_rk.sh | sh")
    lines.append("```")
    lines.append("")
    lines.append("If `wget` streaming fails:")
    lines.append("")
    lines.append("```bash")
    lines.append("curl -L http://10.103.141.100:18080/install_maixcampro_from_rk.sh | sh")
    lines.append("```")
    lines.append("")
    lines.append("Then verify on RK:")
    lines.append("")
    lines.append("```bash")
    lines.append("cd /home/zonesion/Desktop/rt_robot_competition_2026")
    lines.append("./scripts/verify_maixcampro_vision_pipeline.sh")
    lines.append("```")
    lines.append("")
    lines.append("For a short check while iterating:")
    lines.append("")
    lines.append("```bash")
    lines.append("./scripts/verify_maixcampro_vision_pipeline.sh --quick")
    lines.append("```")
    lines.append("")
    lines.append("If the MaixCAM client starts but RK still receives nothing, run on MaixCAM:")
    lines.append("")
    lines.append("```bash")
    lines.append("cd /root/rt_robot_maixcampro")
    lines.append("./scripts/show_client_status.sh")
    lines.append("```")
    lines.append("")
    lines.append("## Action 2: Isolate STM32 USB-UART")
    lines.append("")
    lines.append("Physical setup first:")
    lines.append("")
    lines.append("1. Disconnect the USB-UART adapter TX/RX wires from STM32 UART pins.")
    lines.append("2. Temporarily short the USB-UART adapter TX pin to its RX pin.")
    lines.append("3. Do not short VCC. Keep the robot motors disabled while diagnosing.")
    lines.append("")
    lines.append("Then run on RK:")
    lines.append("")
    lines.append("```bash")
    lines.append("cd /home/zonesion/Desktop/rt_robot_competition_2026")
    lines.append("./scripts/verify_stm32_chassis_pipeline.sh --loopback-only --write-record")
    lines.append("```")
    lines.append("")
    lines.append("Interpretation:")
    lines.append("")
    lines.append("- `LOOPBACK_OK`: USB-UART adapter and cable path can transmit/receive. Reconnect STM32 and focus on UART pins, TX/RX crossover, common ground, baud rate, and RT-Thread task.")
    lines.append("- `LOOPBACK_FAIL`: recheck adapter, cable, selected port, and the TX/RX short before debugging STM32 firmware.")
    lines.append("")
    lines.append("After reconnecting STM32 and starting/flashing the RT-Thread chassis task:")
    lines.append("")
    lines.append("```bash")
    lines.append("cd /home/zonesion/Desktop/rt_robot_competition_2026")
    lines.append("STM32_PORT=/dev/ttyCH341USB0 ./scripts/verify_stm32_chassis_pipeline.sh --quick --write-record")
    lines.append("```")
    lines.append("")
    lines.append("## Action 3: Verify SLAM/Navigation Gate")
    lines.append("")
    lines.append("After `/odom` and `odom -> base_link` are live, run:")
    lines.append("")
    lines.append("```bash")
    lines.append("cd /home/zonesion/Desktop/rt_robot_competition_2026")
    lines.append("./scripts/verify_slam_navigation_pipeline.sh --start-mapping --write-record")
    lines.append("```")
    lines.append("")
    lines.append("After `/map` is live and the indoor map is ready to save:")
    lines.append("")
    lines.append("```bash")
    lines.append("./scripts/verify_slam_navigation_pipeline.sh --start-mapping --save-map --map-name=indoor_01 --write-record")
    lines.append("```")
    lines.append("")
    lines.append("## Action 4: Verify The Three-Part Stack")
    lines.append("")
    lines.append("After either hardware action, run on RK:")
    lines.append("")
    lines.append("```bash")
    lines.append("cd /home/zonesion/Desktop/rt_robot_competition_2026")
    lines.append("./scripts/verify_three_part_integration_pipeline.sh --quick --write-record")
    lines.append("python3 scripts/summarize_project_progress.py --write-record")
    lines.append("```")
    lines.append("")
    lines.append("For live observation during a hardware action:")
    lines.append("")
    lines.append("```bash")
    lines.append("cd /home/zonesion/Desktop/rt_robot_competition_2026")
    lines.append("./scripts/watch_hardware_bringup.sh --duration=120 --interval=5 --write-record")
    lines.append("```")
    lines.append("")
    lines.append("To print the field demo runbook on RK:")
    lines.append("")
    lines.append("```bash")
    lines.append("./scripts/show_field_demo_runbook.sh")
    lines.append("```")
    lines.append("")
    lines.append("## Evidence References")
    lines.append("")
    if latest_progress:
        lines.append(f"- Latest progress summary: `{rel(latest_progress, root)}`")
    if latest_integration:
        lines.append(f"- Latest three-part integration pipeline: `{rel(latest_integration, root)}`")
    if latest_slam_pipeline:
        lines.append(f"- Latest SLAM navigation pipeline: `{rel(latest_slam_pipeline, root)}`")
    if latest_stm32_pipeline:
        lines.append(f"- Latest STM32 chassis pipeline: `{rel(latest_stm32_pipeline, root)}`")
    if latest_stm32:
        lines.append(f"- Latest STM32 diagnosis: `{rel(latest_stm32, root)}`")
    if latest_watch:
        lines.append(f"- Latest hardware watch: `{rel(latest_watch, root)}`")
    if latest_vision_pipeline:
        lines.append(f"- Latest MaixCAM vision pipeline: `{rel(latest_vision_pipeline, root)}`")
    lines.append("")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", default=None)
    parser.add_argument("--write-record", action="store_true")
    parser.add_argument("--output", default=None)
    args = parser.parse_args()

    root = Path(args.project_root).resolve() if args.project_root else project_root_from_script()
    markdown = build_markdown(root)

    output: Path | None = None
    if args.output:
        output = Path(args.output)
        if not output.is_absolute():
            output = root / output
    elif args.write_record:
        records_dir = root / "docs" / "03_test_records"
        records_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
        output = records_dir / f"{stamp}_next_field_actions.md"

    print(markdown)
    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(markdown + "\n", encoding="utf-8")
        print(f"record: {output}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
