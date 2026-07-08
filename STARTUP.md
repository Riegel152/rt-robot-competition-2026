# RK3588 Project Startup

Current three-part integration status and next physical actions:

```text
docs/06_current_status_and_next_steps.md
```

Board address:

```text
<rk3588-ip>
```

SSH from Windows:

```powershell
ssh <user>@<rk3588-ip>
```

Project path on RK3588:

```bash
cd ~/rt_robot_competition_2026
```

## 1. Build

```bash
./scripts/build_ros.sh
```

## 2. Current Status Check

Use this before starting real hardware:

```bash
./scripts/preflight_real_hardware.sh
```

Current expected result before LiDAR and STM32 are connected:

- MaixCAM USB network is present.
- `/vision/detections` and `/vision/target` are live.
- `/scan` is missing.
- `/base/state`, `/odom`, and `/tf` are missing.
- `/cmd_vel` is absent.

## 3. Software Regression

Run all software-only smoke tests:

```bash
./scripts/run_all_smoke_tests.sh
```

Expected summary:

```text
ALL_SMOKE_TESTS_PASS
```

This does not require real motors, real LiDAR, or a real STM32 controller.

## 4. Real LiDAR Mapping

Before starting a real mapping run, check the LiDAR, odometry, and TF inputs:

```bash
./scripts/check_slam_readiness.sh
```

After the N10P appears as `/dev/wheeltec_lidar`:

```bash
./scripts/start_slam_mapping.sh start_lidar:=true lidar_serial_port:=/dev/wheeltec_lidar
```

Check:

```bash
rostopic hz /scan
rostopic echo -n 1 /scan
```

Save a map after a successful mapping run:

```bash
MAP_NAME=indoor_01 ./scripts/save_slam_map.sh
```

The default saved map path without `MAP_NAME` is:

```text
maps/indoor_map.yaml
```

## 5. Real STM32 Bridge

After the STM32 lower controller appears as `/dev/ttyUSB*` or `/dev/ttyACM*`:

```bash
./scripts/check_stm32_readiness.sh
```

```bash
roslaunch rt_robot_stm32_bridge stm32_bridge.launch port:=/dev/<actual_tty>
```

Check:

```bash
rostopic echo -n 1 /base/state
rostopic echo -n 1 /odom
rostopic echo -n 1 /tf
```

Do not send motion commands until the robot is lifted or motors are disabled.

## 6. Safe Real Stack Launcher

Dry-run first:

```bash
./scripts/start_real_stack_safe.sh
```

To start real processes after hardware is visible:

```bash
DRY_RUN=0 STM32_PORT=/dev/<actual_tty> ./scripts/start_real_stack_safe.sh
```

With `DRY_RUN=0`, the launcher waits for required live topics before moving to
the next stage. For example, LiDAR startup must produce `/scan`, STM32 startup
must produce `/base/state`, `/odom`, and `/tf`, and command mux startup still
requires `ROBOT_SAFE_TO_MOVE=1`.

The launcher does not start final `/cmd_vel` arbitration unless explicitly enabled:

```bash
DRY_RUN=0 ROBOT_SAFE_TO_MOVE=1 START_CMD_MUX=1 STM32_PORT=/dev/<actual_tty> ./scripts/start_real_stack_safe.sh
```

## 7. Useful Individual Smoke Tests

```bash
./scripts/smoke_slam_with_mocks.sh
./scripts/smoke_navigation_with_mocks.sh
./scripts/smoke_vision_reaction.sh
./scripts/smoke_cmd_vel_mux.sh
./scripts/smoke_stm32_serial_with_pty.sh
./scripts/smoke_integrated_with_mocks.sh
```

## 8. Vision Target Configuration

Vision defaults live here:

```text
configs/vision/maixcampro.yaml
```

To test whether the current MaixCAM model already recognizes a candidate
object, place the object in view and sample the detection labels:

```bash
DURATION=10 ./scripts/record_vision_detection_samples.sh
```

When the competition target is chosen, update the target labels with:

```bash
./scripts/set_vision_target_labels.sh person
```

Preview a change without writing the file:

```bash
./scripts/set_vision_target_labels.sh --dry-run person bottle
```

That script edits the same YAML field you can also change manually:

```yaml
vision:
  target_selector:
    target_labels: ["person"]
```

Use the config-driven vision launch when you want all vision nodes to read from
that YAML file:

```bash
./scripts/start_vision_stack_config.sh
```

Do not run it while another `/maixcampro_bridge` is already using TCP port
`9100`.

If the MaixCAM bridge is already running and you only need to reload the target
selector and reaction controller from the YAML file, use:

```bash
./scripts/start_vision_stack_config.sh start_bridge:=false
```

## Stop Project Processes

Preview project nodes and processes that would be stopped:

```bash
./scripts/stop_project_processes.sh
```

Actually stop project ROS nodes and launch processes:

```bash
DRY_RUN=0 ./scripts/stop_project_processes.sh
```

Keep `STOP_ROSCORE=0` unless you intentionally want to stop the ROS master too.
