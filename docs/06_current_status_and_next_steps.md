# Current Status And Next Steps

Date: 2026-05-27

This document is the operator-facing snapshot for the three-part quadruped robot
integration goal.

Field demo procedure:

```text
docs/07_field_demo_runbook.md
```

Print it on the RK board with:

```bash
./scripts/show_field_demo_runbook.sh
```

## Overall Result

Status: not complete.

Reason: the software scaffolding and MaixCAM communication are working, but
real STM32 chassis feedback, real saved map, real navigation, final visual
target selection, and final three-way hardware demo are not yet verified.

Latest strict completion audit:

```text
PASS: 19
WARN: 6
MISSING: 20
RESULT: NOT COMPLETE
```

Record:

```text
docs/03_test_records/2026-05-26_233600_completion_gate_audit.md
```

Latest field-debug three-part status:

```text
PASS: 10
WARN: 7
MISSING: 5
RESULT: NOT_READY
```

Record:

```text
docs/03_test_records/2026-05-27_004017_three_part_status.md
```

Latest generated progress summary:

```text
docs/03_test_records/2026-05-27_114535_project_progress_summary.md
```

Latest next-field-action checklist:

```text
docs/03_test_records/2026-05-27_115009_next_field_actions.md
```

Latest post-hardware verifier dry/short run:

```text
POST_HARDWARE_VERIFY_NOT_READY
```

Record:

```text
docs/03_test_records/2026-05-27_003103_post_hardware_verify.md
```

## Part 1: LiDAR SLAM And Navigation

Current state:

- SLAM/navigation launch files exist.
- Mock SLAM and mock navigation tests pass.
- Map save and navigation startup scripts now validate paths before use.
- `scripts/verify_slam_navigation_pipeline.sh` now wraps the safe SLAM and
  navigation gate: it checks LiDAR, TF, odometry, map availability, and only
  starts mapping/navigation when explicitly requested and readiness gates pass.
- Real N10P is visible as `/dev/wheeltec_lidar -> ttyACM0`.
- Real `/scan` is live from frame `laser_link` at about `10 Hz`.
- Real `/odom` is not live.
- A standalone `base_link -> laser_link` static TF launcher exists.
- LiDAR mount transform values are now centralized in
  `configs/lidar/mount.env`, but the current values are still bring-up defaults
  until the physical offset is measured and `LIDAR_MOUNT_MEASURED=1` is set.
- `odom -> base_link` TF is not live.
- No real saved map exists under `maps/`.

Latest real LiDAR record:

```text
docs/03_test_records/2026-05-26_real_n10p_lidar_scan_live.md
docs/03_test_records/2026-05-26_lidar_scan_and_static_tf_ready.md
docs/03_test_records/2026-05-27_124344_slam_navigation_pipeline.md
```

Current live SLAM input status:

- `/scan` is live.
- `base_link -> laser_link` static TF is live. Current configured offset is
  still the bring-up default from `configs/lidar/mount.env`.
- `/odom` and `odom -> base_link` are still missing until STM32 sends
  `base_state`.

Check or update the configured LiDAR mount transform with:

```bash
./scripts/show_laser_mount_config.sh
```

Next command after bringing up chassis odometry:

```bash
./scripts/verify_slam_navigation_pipeline.sh --start-mapping --write-record
```

When `/scan`, `/odom`, and both TF links are live:

```bash
./scripts/start_slam_mapping.sh start_lidar:=false start_static_laser_tf:=false
```

Safe RK-side sensor bring-up, without STM32 control or command mux:

```bash
DRY_RUN=0 ./scripts/start_real_sensors_safe.sh
```

Record:

```text
docs/03_test_records/2026-05-26_safe_sensor_bringup_verified.md
```

When it reports ready:

```bash
./scripts/verify_slam_navigation_pipeline.sh --start-mapping --save-map --map-name=indoor_01 --write-record
./scripts/verify_slam_navigation_pipeline.sh --start-navigation --map-file=/home/zonesion/Desktop/rt_robot_competition_2026/maps/indoor_01.yaml --write-record
```

Do not claim this part complete until a real indoor map is saved and at least
one real navigation goal completes with chassis feedback live.

## Part 2: MaixCAM Pro Vision

Current state:

- MaixCAM Pro USB network is live.
- RK address: `10.103.141.100`.
- MaixCAM address: `10.103.141.1`.
- TCP bridge `9100` is listening on RK, but no MaixCAM client connection is
  currently established.
- `scripts/wait_for_maixcampro_client.sh` waits for the MaixCAM-side client to
  connect and for a real `/vision/detections` sample.
- `scripts/verify_maixcampro_vision_pipeline.sh` now wraps the RK-side vision
  bring-up check: it ensures the installer server and vision bridge are ready,
  waits for the MaixCAM client, records real detections, and dry-runs automatic
  target-label selection.
- The RK bridge publishes `/vision/bridge_status` so connection state and
  received message counts are visible during bring-up.
- `/vision/detections` is live.
- `/vision/target` is live.
- `/vision/reaction_cmd_vel` is live and publishes zero velocity while no target
  is selected.
- No final `target_labels` value is configured.
- Current check produced no detection sample because the MaixCAM-side client is
  not currently connected to the RK bridge.
- MaixCAM SSH port `22` is reachable over USB networking, but non-interactive
  login is not available yet, so automatic SSH/SCP deployment cannot run.
- A fallback RK-side HTTP package server is available and currently verified for
  pulling the MaixCAM client from the MaixCAM terminal. It serves both the raw
  package and a one-command installer:
  `http://10.103.141.100:18080/install_maixcampro_from_rk.sh`.

Latest vision record:

```text
docs/03_test_records/2026-05-26_vision_bridge_waiting_for_maix_client.md
docs/03_test_records/2026-05-26_maixcampro_client_wait_timeout.md
docs/03_test_records/2026-05-26_maixcampro_bridge_status_topic.md
docs/03_test_records/2026-05-27_maixcampro_ssh_blocked_http_package_ready.md
docs/03_test_records/2026-05-27_maixcampro_http_installer_ready.md
docs/03_test_records/2026-05-27_field_scripts_next_action_hint_updated.md
docs/03_test_records/2026-05-27_post_hardware_quick_mode_added.md
docs/03_test_records/2026-05-27_maixcampro_client_diagnostics_added.md
docs/03_test_records/2026-05-27_hardware_bringup_watch_added.md
docs/03_test_records/2026-05-27_vision_target_selection_helper_added.md
docs/03_test_records/2026-05-27_project_progress_summary_script_added.md
docs/03_test_records/2026-05-27_next_field_actions_script_added.md
docs/03_test_records/2026-05-27_lidar_mount_config_added.md
docs/03_test_records/2026-05-27_lidar_mount_readiness_gate_added.md
docs/03_test_records/2026-05-27_122754_maixcampro_vision_pipeline.md
```

Use this after starting the MaixCAM client to verify the whole vision path from
the RK side:

```bash
./scripts/verify_maixcampro_vision_pipeline.sh
```

Use this to test candidate targets:

```bash
DURATION=10 ./scripts/record_vision_detection_samples.sh
```

After recording real detection samples, rank labels and prepare target
configuration with:

```bash
./scripts/select_vision_target_from_samples.sh
./scripts/select_vision_target_from_samples.sh --auto --dry-run --min-count=3 --min-score=0.5
```

If SSH key login to MaixCAM Pro is available, deploy or refresh the MaixCAM-side
client with:

```bash
./scripts/deploy_maixcampro_client.sh
```

If SSH login is not available, serve the package from RK:

```bash
./scripts/serve_maixcampro_package.sh start
```

Then run this on MaixCAM Pro:

```bash
wget -O - http://10.103.141.100:18080/install_maixcampro_from_rk.sh | sh
```

If streaming with `wget` is not supported, use:

```bash
curl -L http://10.103.141.100:18080/install_maixcampro_from_rk.sh | sh
```

The MaixCAM client package now prints startup log tails automatically. If the
client fails or no RK detection arrives after startup, run this on MaixCAM Pro:

```bash
cd /root/rt_robot_maixcampro
./scripts/show_client_status.sh
```

If starting the client manually on MaixCAM Pro, run:

```bash
cd /root/rt_robot_maixcampro
./scripts/probe_camera.sh
./scripts/start_usb_real_client.sh
```

Then verify on RK:

```bash
TIMEOUT_SECONDS=60 ./scripts/wait_for_maixcampro_client.sh
```

If the model detects the target label, configure it:

```bash
./scripts/set_vision_target_labels.sh <label>
./scripts/start_vision_stack_config.sh start_bridge:=false
```

Do not claim this part complete until the chosen target is detected on real
camera input and the documented robot reaction is verified through the safe
command path.

## Part 3: STM32 Chassis

Current state:

- RK-side STM32 serial bridge exists.
- RK-side STM32 serial bridge now publishes `/stm32/bridge_status` when it is
  running, exposing serial open state, TX/RX counts, valid `base_state` count,
  and the last serial error.
- STM32 C protocol reference exists and compiles in smoke test.
- PTY serial smoke test passes.
- Demo and mock test paths use `force_mock:=true`, so they do not open a real
  STM32 serial port by accident.
- Current hardware check shows the STM32 USB-UART again as
  `/dev/ttyCH341USB0`.
- The LiDAR is still separate as `/dev/ttyACM0`, and it resolves to
  `/dev/wheeltec_lidar`.
- The readiness, audit, real stack, verify, and probe scripts now exclude the
  LiDAR serial device from STM32 candidates and refuse to probe `/dev/ttyACM0`
  as STM32 while it resolves to `/dev/wheeltec_lidar`.
- Passive serial sampling and safe multi-baud probing still receive no bytes
  from the STM32.
- The USB-UART loopback test script has been synced to the RK board. Baseline
  run with the adapter still wired normally to STM32 produced no echo, as
  expected before temporarily shorting USB-UART TX and RX for the actual adapter
  test.
- Starting the RK STM32 bridge registers `/base/state` and `/odom`, but no real
  samples arrive. The readiness script now requires samples, not just topic
  registration.
- `/base/state`, `/odom`, and real `odom -> base_link` TF are not live because
  the STM32 firmware/UART protocol task is not responding yet.
- A motors-disconnected safe serial test opened `/dev/ttyCH341USB0` and sent
  zero `enable:false` commands, but the STM32 did not respond.
- A multi-baud probe also found no RT-Thread shell output and no response to
  safe zero protocol frames, so the remaining work is STM32 firmware/UART task
  bring-up.
- A minimal RT-Thread task template was added under
  `firmware/stm32f4_rtthread/rtthread_app/` to publish bring-up `base_state`
  without driving motors.
- The RT-Thread task template now has UART baud configuration, immediate
  `base_state` publishing, and `rt_robot_chassis_task_status` diagnostics.
- `scripts/verify_stm32_chassis_pipeline.sh` now wraps the safe RK-side chassis
  verification path: it waits for the USB-UART, runs loopback/protocol/bridge
  checks as requested, and only continues to SLAM readiness when `/base/state`
  and `/odom` are both real samples.

Latest STM32 record:

```text
docs/03_test_records/2026-05-26_stm32_usb_serial_detected_protocol_no_response.md
docs/03_test_records/2026-05-26_stm32_multi_baud_probe_no_response.md
docs/03_test_records/2026-05-26_wait_for_stm32_usb_timeout.md
docs/03_test_records/2026-05-26_stm32_reconnected_no_protocol_response.md
docs/03_test_records/2026-05-26_stm32_rtthread_task_diagnostics_added.md
docs/03_test_records/2026-05-26_stm32_status_probe_no_response.md
docs/03_test_records/2026-05-26_stm32_bridge_status_topic.md
docs/03_test_records/2026-05-27_stm32_usb_uart_loopback_baseline.md
docs/03_test_records/2026-05-27_stm32_serial_path_diagnosis_script_added.md
docs/03_test_records/2026-05-27_113209_stm32_serial_path_diagnosis.md
docs/03_test_records/2026-05-27_123551_stm32_chassis_pipeline.md
docs/03_test_records/2026-05-27_123551_stm32_serial_path_diagnosis.md
```

Next command after connecting STM32:

```bash
STM32_PORT=/dev/ttyCH341USB0 ./scripts/check_stm32_readiness.sh
```

While replugging the STM32 USB-UART, use:

```bash
TIMEOUT_SECONDS=60 ./scripts/wait_for_stm32_usb.sh
```

If the check only shows `/dev/ttyACM0` with `ROLE_HINT=known_lidar`, the STM32
is still not enumerated on the RK board. Recheck the USB-UART data cable,
power, common ground, and TX/RX wiring before retrying.

After flashing or starting the STM32 protocol task, use the consolidated chassis
pipeline verifier:

```bash
STM32_PORT=/dev/ttyCH341USB0 ./scripts/verify_stm32_chassis_pipeline.sh --quick --write-record
```

When the serial device is known:

```bash
roslaunch rt_robot_stm32_bridge stm32_bridge.launch port:=/dev/ttyCH341USB0
```

Only after `/base/state`, `/odom`, and `odom -> base_link` TF are live, and the
robot is lifted or motors are disabled, enable final command arbitration:

```bash
ROBOT_SAFE_TO_MOVE=1 START_CMD_MUX=1 STM32_PORT=/dev/ttyCH341USB0 DRY_RUN=0 ./scripts/start_real_stack_safe.sh
```

## Final Three-Way Demo Gate

Required live topics:

- `/scan`
- `/vision/detections`
- `/vision/target`
- `/vision/reaction_cmd_vel`
- `/nav/cmd_vel`
- `/cmd_vel_mux/status`
- `/cmd_vel`
- `/base/state`
- `/odom`
- `/tf`
- `/map`

Required real demo:

1. Build or load an indoor map.
2. Localize in that map.
3. Send a navigation goal.
4. Detect the chosen vision target.
5. Trigger the documented robot reaction.
6. Keep `/base/state`, `/odom`, and TF live through the full run.
7. Confirm all chassis commands pass through `cmd_vel_mux`.

Run this after every hardware change:

```bash
./scripts/verify_three_part_integration_pipeline.sh --quick --write-record
```

For the field demo sequence, use:

```bash
./scripts/show_field_demo_runbook.sh
```

Use the strict final completion gate only after the three safe pipeline checks
are green and a real field demo is ready:

```bash
./scripts/audit_completion_gates.sh --write-record
```

For a shorter field-debug summary of the three project parts:

```bash
./scripts/check_three_part_status.sh --write-record
```

To generate a compact evidence-backed project progress summary:

```bash
python3 scripts/summarize_project_progress.py --write-record
```

To print the exact next field actions for MaixCAM and STM32:

```bash
python3 scripts/next_field_actions.py --write-record
```

To watch MaixCAM, STM32, and SLAM prerequisites continuously during hardware
bring-up without starting nodes or publishing motion commands:

```bash
./scripts/watch_hardware_bringup.sh --duration=120 --interval=5 --write-record
```

After starting the STM32 firmware task and/or MaixCAM client, run the safe
top-level integration verifier:

```bash
./scripts/verify_three_part_integration_pipeline.sh --quick --write-record
```

The older post-action verifier is still available for compatibility:

```bash
./scripts/verify_after_hardware_actions.sh --quick --write-record
```

To isolate whether the STM32 USB-UART adapter itself can transmit and receive,
disconnect it from STM32 UART pins, temporarily short USB-UART TX to RX, then run:

```bash
./scripts/verify_stm32_chassis_pipeline.sh --loopback-only --write-record
```

For the consolidated STM32 serial-path diagnosis, use:

```bash
PORT=/dev/ttyCH341USB0 ./scripts/diagnose_stm32_serial_path.sh --loopback --no-protocol --no-bridge --write-record
```

After reconnecting STM32 and starting/flashing the RT-Thread protocol task:

```bash
STM32_PORT=/dev/ttyCH341USB0 ./scripts/verify_stm32_chassis_pipeline.sh --quick --write-record
```

Latest short RK-side diagnosis on 2026-05-27:

```text
STM32_PORT=/dev/ttyCH341USB0
passive_bytes=0
response_bytes=0
loopback_status=not_run
protocol_bytes=none
bridge_base_state=none
bridge_odom=none
STM32_SERIAL_PATH_DIAG_NOT_READY
```

Interpretation: the RK sees the USB-UART adapter, but the STM32 side still does
not send shell/protocol bytes. The next hardware action is still the USB-UART
TX/RX short loopback test, followed by STM32 UART/RT-Thread task verification if
the loopback passes.
