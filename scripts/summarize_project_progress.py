#!/usr/bin/env python3
"""Summarize the latest evidence for the three-part robot integration goal."""

from __future__ import annotations

import argparse
import re
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Iterable


@dataclass
class Record:
    path: Path
    text: str


def project_root_from_script() -> Path:
    return Path(__file__).resolve().parents[1]


def read_text(path: Path) -> str:
    try:
        return path.read_text(encoding="utf-8")
    except UnicodeDecodeError:
        return path.read_text(encoding="utf-8", errors="replace")


def latest_record(records_dir: Path, pattern: str, required_regex: str | None = None) -> Record | None:
    paths = sorted(records_dir.glob(pattern), key=lambda item: item.stat().st_mtime, reverse=True)
    for path in paths:
        text = read_text(path)
        if required_regex and not re.search(required_regex, text, re.MULTILINE):
            continue
        return Record(path=path, text=text)
    return None


def rel(path: Path, root: Path) -> str:
    try:
        return str(path.relative_to(root)).replace("\\", "/")
    except ValueError:
        return str(path)


def first_match(text: str, pattern: str, default: str = "unknown") -> str:
    match = re.search(pattern, text, re.MULTILINE)
    return match.group(1).strip() if match else default


def has(text: str, needle: str) -> bool:
    return needle in text


def collect_lines(text: str, contains: Iterable[str]) -> list[str]:
    result: list[str] = []
    needles = tuple(contains)
    for line in text.splitlines():
        if any(needle in line for needle in needles):
            result.append(line.strip())
    return result


def parse_counts(text: str) -> dict[str, str]:
    return {
        "PASS": first_match(text, r"[- ]PASS:\s*`?([0-9]+)`?"),
        "WARN": first_match(text, r"[- ]WARN:\s*`?([0-9]+)`?"),
        "MISSING": first_match(text, r"[- ]MISSING:\s*`?([0-9]+)`?"),
        "RESULT": first_match(text, r"[- ]RESULT:\s*`?([^`\n]+)`?"),
    }


def bullet(label: str, value: str) -> str:
    return f"- {label}: {value}"


def yes_no(condition: bool, yes: str = "yes", no: str = "no") -> str:
    return yes if condition else no


def read_env_file(path: Path) -> dict[str, str]:
    values: dict[str, str] = {}
    if not path.exists():
        return values
    for raw in read_text(path).splitlines():
        line = raw.strip()
        if not line or line.startswith("#") or "=" not in line:
            continue
        key, value = line.split("=", 1)
        values[key.strip()] = value.strip().strip('"').strip("'")
    return values


def summarize(root: Path) -> str:
    records_dir = root / "docs" / "03_test_records"
    status_doc = root / "docs" / "06_current_status_and_next_steps.md"
    field_runbook = root / "docs" / "07_field_demo_runbook.md"
    lidar_mount = read_env_file(root / "configs" / "lidar" / "mount.env")

    latest_three = latest_record(records_dir, "*_three_part_status.md", required_regex=r"RESULT:")
    latest_integration_pipeline = latest_record(records_dir, "*_three_part_integration_pipeline.md")
    latest_audit = latest_record(records_dir, "*completion_gate_audit.md", required_regex=r"RESULT:")
    latest_post = latest_record(records_dir, "*_post_hardware_verify.md")
    latest_slam_pipeline = latest_record(records_dir, "*_slam_navigation_pipeline.md")
    latest_stm32_pipeline = latest_record(records_dir, "*_stm32_chassis_pipeline.md")
    latest_stm32_diag = latest_record(records_dir, "*_stm32_serial_path_diagnosis.md")
    latest_watch = latest_record(records_dir, "*_hardware_bringup_watch.md")
    latest_vision_pipeline = latest_record(records_dir, "*_maixcampro_vision_pipeline.md")
    latest_vision_sample = latest_record(records_dir, "*_vision_detection_samples.md")

    three_text = latest_three.text if latest_three else ""
    integration_pipeline_text = latest_integration_pipeline.text if latest_integration_pipeline else ""
    audit_text = latest_audit.text if latest_audit else ""
    post_text = latest_post.text if latest_post else ""
    slam_pipeline_text = latest_slam_pipeline.text if latest_slam_pipeline else ""
    stm32_pipeline_text = latest_stm32_pipeline.text if latest_stm32_pipeline else ""
    stm32_text = latest_stm32_diag.text if latest_stm32_diag else ""
    watch_text = latest_watch.text if latest_watch else ""
    vision_pipeline_text = latest_vision_pipeline.text if latest_vision_pipeline else ""
    combined_runtime_text = "\n".join(
        [
            three_text,
            integration_pipeline_text,
            audit_text,
            post_text,
            slam_pipeline_text,
            stm32_pipeline_text,
            stm32_text,
            watch_text,
            vision_pipeline_text,
        ]
    )
    stm32_mock_or_unproven = any(
        marker in combined_runtime_text
        for marker in (
            "force_mock",
            "mock_without_serial",
            "serial_open_failed",
            "not accepted as real STM32",
            "real STM32 odometry is not proven",
        )
    )
    bench_or_mock_map = "bench_static_mock_odom" in combined_runtime_text or "mock_odom" in combined_runtime_text

    three_counts = parse_counts(three_text)
    audit_counts = parse_counts(audit_text)

    slam_scan = has(three_text, "LiDAR scan: /scan produced a sample") or has(watch_text, "scan=sample") or has(
        slam_pipeline_text, "scan=sample"
    )
    slam_laser_tf = has(three_text, "base-to-laser TF is available") or has(watch_text, "tf_base_to_laser=ok")
    slam_lidar_mount_measured = lidar_mount.get("LIDAR_MOUNT_MEASURED") == "1"
    slam_odom = has(three_text, "odometry for SLAM: /odom produced a sample") or has(watch_text, "odom=sample") or has(
        slam_pipeline_text, "odom=sample"
    )
    slam_odom_tf = has(three_text, "odom-to-base TF is available") or has(watch_text, "tf_odom_to_base=ok")
    slam_map = has(three_text, "SLAM map: /map produced a sample") or has(slam_pipeline_text, "map=sample")

    # The latest three-part status is the best current-state snapshot. Older
    # bench/mock records are useful evidence, but they must not override a
    # newer field status showing that those topics are no longer live.
    if has(three_text, "odometry for SLAM: /odom is missing") or has(
        three_text, "odometry for SLAM: /odom is missing or produced no sample"
    ):
        slam_odom = False
    if has(three_text, "odom-to-base TF is missing"):
        slam_odom_tf = False
    if has(three_text, "SLAM map: /map is not live"):
        slam_map = False

    vision_ping = has(three_text, "MaixCAM responds to ping") or has(watch_text, "maix_ping=ok") or has(
        vision_pipeline_text, "maix_ping=ok"
    )
    vision_client = (
        has(three_text, "MaixCAM bridge has an established TCP client")
        or has(watch_text, "bridge_tcp=established")
        or has(vision_pipeline_text, "TCP Client Connected")
        or "connected=True" in three_text
        or "connected=True" in watch_text
    )
    vision_detection = has(three_text, "real detection stream: /vision/detections produced a sample") or has(
        watch_text, "vision_detections=sample"
    ) or has(
        vision_pipeline_text, "MAIXCAMPRO_VISION_PIPELINE_OK"
    )
    vision_target = has(three_text, "selected target stream: /vision/target produced a sample")

    stm32_combined_text = "\n".join([stm32_pipeline_text, stm32_text])
    stm32_port = has(three_text, "STM32 candidate serial devices") or has(stm32_combined_text, "PORT_ROLE_OK") or has(
        stm32_combined_text, "PORT_STATUS=ok"
    )
    stm32_protocol_bytes = "protocol_bytes=seen" in stm32_combined_text
    stm32_base = "bridge_base_state=sample" in stm32_combined_text or has(three_text, "STM32 base feedback: /base/state produced a sample")
    stm32_odom = "bridge_odom=sample" in stm32_combined_text or has(three_text, "STM32 odometry: /odom produced a sample")
    if stm32_mock_or_unproven:
        stm32_base = False
        stm32_odom = False

    generated = datetime.now().astimezone().isoformat(timespec="seconds")
    lines: list[str] = []
    lines.append("# RT Robot Project Progress Summary")
    lines.append("")
    lines.append(f"- Generated: {generated}")
    lines.append(f"- Project: `{root}`")
    lines.append("")
    lines.append("## Latest Evidence")
    lines.append("")
    if latest_three:
        lines.append(bullet("Three-part status", f"`{rel(latest_three.path, root)}`"))
        lines.append(bullet("Three-part result", f"PASS {three_counts['PASS']} / WARN {three_counts['WARN']} / MISSING {three_counts['MISSING']} / {three_counts['RESULT']}"))
    else:
        lines.append(bullet("Three-part status", "missing"))
    if latest_integration_pipeline:
        lines.append(bullet("Three-part integration pipeline", f"`{rel(latest_integration_pipeline.path, root)}`"))
    if latest_audit:
        lines.append(bullet("Strict audit", f"`{rel(latest_audit.path, root)}`"))
        lines.append(bullet("Strict audit result", f"PASS {audit_counts['PASS']} / WARN {audit_counts['WARN']} / MISSING {audit_counts['MISSING']} / {audit_counts['RESULT']}"))
    else:
        lines.append(bullet("Strict audit", "missing"))
    if latest_post:
        lines.append(bullet("Post-hardware verifier", f"`{rel(latest_post.path, root)}`"))
    if latest_slam_pipeline:
        lines.append(bullet("SLAM navigation pipeline", f"`{rel(latest_slam_pipeline.path, root)}`"))
    if latest_stm32_pipeline:
        lines.append(bullet("STM32 chassis pipeline", f"`{rel(latest_stm32_pipeline.path, root)}`"))
    if latest_stm32_diag:
        lines.append(bullet("STM32 serial diagnosis", f"`{rel(latest_stm32_diag.path, root)}`"))
    if latest_watch:
        lines.append(bullet("Hardware watch", f"`{rel(latest_watch.path, root)}`"))
    if latest_vision_pipeline:
        lines.append(bullet("MaixCAM vision pipeline", f"`{rel(latest_vision_pipeline.path, root)}`"))
    if latest_vision_sample:
        lines.append(bullet("Latest vision sample record", f"`{rel(latest_vision_sample.path, root)}`"))
    else:
        lines.append(bullet("Latest vision sample record", "none found"))
    lines.append("")

    lines.append("## Module Status")
    lines.append("")
    lines.append("### LiDAR SLAM And Navigation")
    lines.append("")
    lines.append(bullet("/scan", yes_no(slam_scan, "live", "missing")))
    lines.append(bullet("base_link -> laser_link", yes_no(slam_laser_tf, "live", "missing")))
    lines.append(bullet("LiDAR mount measured", yes_no(slam_lidar_mount_measured, "yes", "no, using bring-up default")))
    if slam_odom and stm32_mock_or_unproven:
        lines.append(bullet("/odom", "live from mock/unproven source; not real chassis odometry"))
    else:
        lines.append(bullet("/odom", yes_no(slam_odom, "live", "missing")))
    if slam_odom_tf and stm32_mock_or_unproven:
        lines.append(bullet("odom -> base_link", "live from mock/unproven source; not real chassis TF"))
    else:
        lines.append(bullet("odom -> base_link", yes_no(slam_odom_tf, "live", "missing")))
    if slam_map and bench_or_mock_map:
        lines.append(bullet("/map", "live for bench/mock test; final real field map still pending"))
    else:
        lines.append(bullet("/map", yes_no(slam_map, "live", "not live yet")))
    if slam_scan and slam_laser_tf and not slam_odom:
        lines.append(bullet("Blocker", "waiting for STM32 chassis odometry before real SLAM/navigation"))
    if slam_scan and slam_laser_tf and stm32_mock_or_unproven:
        lines.append(bullet("Blocker", "real STM32 chassis odometry is still required before final SLAM/navigation acceptance"))
    if slam_scan and slam_laser_tf and not slam_lidar_mount_measured:
        lines.append(bullet("Mapping note", "measure configs/lidar/mount.env before final map/navigation acceptance"))
    lines.append("")

    lines.append("### MaixCAM Pro Vision")
    lines.append("")
    lines.append(bullet("USB network/ping", yes_no(vision_ping, "live", "not proven")))
    lines.append(bullet("TCP client on RK bridge", yes_no(vision_client, "connected", "not connected")))
    lines.append(bullet("/vision/detections", yes_no(vision_detection, "sample received", "no real sample yet")))
    lines.append(bullet("/vision/target", yes_no(vision_target, "sample received", "no target sample yet")))
    if vision_ping and not vision_client:
        lines.append(bullet("Blocker", "start MaixCAM client with the RK HTTP installer command"))
    lines.append("")

    lines.append("### STM32 Chassis")
    lines.append("")
    lines.append(bullet("USB-UART candidate", yes_no(stm32_port, "present", "missing")))
    lines.append(bullet("Raw/protocol bytes", yes_no(stm32_protocol_bytes, "seen", "none seen")))
    lines.append(bullet("/base/state", yes_no(stm32_base, "sample received", "no sample")))
    lines.append(bullet("/odom", yes_no(stm32_odom, "sample received", "no sample")))
    if stm32_mock_or_unproven:
        lines.append(bullet("Mock note", "current /base/state or /odom samples, if present, are not accepted as real STM32 feedback"))
    if stm32_port and not stm32_protocol_bytes:
        lines.append(bullet("Blocker", "USB-UART is visible, but STM32 sends no bytes; run TX/RX loopback next"))
    lines.append("")

    lines.append("## Highest Priority Next Actions")
    lines.append("")
    lines.append("1. On MaixCAM Pro, start the client:")
    lines.append("")
    lines.append("   ```bash")
    lines.append("   wget -O - http://10.103.141.100:18080/install_maixcampro_from_rk.sh | sh")
    lines.append("   ```")
    lines.append("")
    lines.append("2. For STM32, physically short USB-UART TX to RX, then run on RK:")
    lines.append("")
    lines.append("   ```bash")
    lines.append("   ./scripts/verify_stm32_chassis_pipeline.sh --loopback-only --write-record")
    lines.append("   ```")
    lines.append("")
    lines.append("3. After either hardware action, run:")
    lines.append("")
    lines.append("   ```bash")
    lines.append("   ./scripts/verify_three_part_integration_pipeline.sh --quick --write-record")
    lines.append("   ```")
    if field_runbook.exists():
        lines.append("")
        lines.append(bullet("Field demo runbook", f"`{rel(field_runbook, root)}`"))
    lines.append("")

    lines.append("## Evidence Snippets")
    lines.append("")
    snippets = []
    snippets.extend(collect_lines(integration_pipeline_text, ["THREE_PART_INTEGRATION_PIPELINE_", "record=docs/03_test_records"]))
    snippets.extend(collect_lines(three_text, ["RESULT:", "MISSING", "WARN", "PASS"]))
    snippets.extend(collect_lines(slam_pipeline_text, ["scan=", "odom=", "map=", "SLAM_NAVIGATION_PIPELINE_"]))
    snippets.extend(collect_lines(stm32_combined_text, ["STM32_CHASSIS_PIPELINE_", "loopback_status=", "protocol_bytes=", "bridge_base_state=", "bridge_odom=", "CONCLUSION:"]))
    snippets.extend(collect_lines(watch_text, ["maix_ping=", "bridge_tcp=", "vision_bridge_status=", "scan=", "tf_odom_to_base="]))
    snippets.extend(collect_lines(vision_pipeline_text, ["maix_ping=", "vision_stack=", "MAIXCAMPRO_VISION_PIPELINE_", "connected", "detection_count"]))
    for item in snippets[:30]:
        lines.append(f"- `{item}`")
    if not snippets:
        lines.append("- No snippets available.")
    lines.append("")

    if status_doc.exists():
        lines.append("## Operator Snapshot")
        lines.append("")
        lines.append(f"Detailed operator snapshot: `{rel(status_doc, root)}`")
        if field_runbook.exists():
            lines.append(f"Field demo runbook: `{rel(field_runbook, root)}`")
        lines.append("")

    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project-root", default=None, help="Project root. Defaults to script parent.")
    parser.add_argument("--write-record", action="store_true", help="Write summary under docs/03_test_records.")
    parser.add_argument("--output", default=None, help="Specific output path.")
    args = parser.parse_args()

    root = Path(args.project_root).resolve() if args.project_root else project_root_from_script()
    summary = summarize(root)

    output: Path | None = None
    if args.output:
        output = Path(args.output)
        if not output.is_absolute():
            output = root / output
    elif args.write_record:
        records_dir = root / "docs" / "03_test_records"
        records_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y-%m-%d_%H%M%S")
        output = records_dir / f"{stamp}_project_progress_summary.md"

    if output:
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(summary + "\n", encoding="utf-8")
        print(summary)
        print(f"record: {output}")
    else:
        print(summary)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
