# RT Robot Three-Part Integration Plan

This document tracks the integration target for the quadruped robot project.
Detailed completion criteria are listed in `docs/05_completion_gates.md`.

## Objective

Complete joint bring-up of three subsystems:

1. LiDAR SLAM and navigation
2. MaixCAM Pro vision recognition and robot reaction
3. STM32 chassis communication and control

The final integrated system must build a usable indoor map, localize and
navigate on it, recognize a selected visual target, and send safe chassis
commands through the STM32 lower controller while publishing robot pose.

## Current Evidence Snapshot

Checked on RK3588 over SSH on 2026-05-25 after adding the vision target
selector, the vision reaction controller, the command velocity mux, and the
SLAM/navigation launch stack.

### SLAM and Navigation

Current state:

- N10P LiDAR ROS driver and launch files exist.
- Current live ROS graph does not publish `/scan`.
- Standard ROS navigation packages are installed on RK3588 (`gmapping`,
  `map_server`, `amcl`, `move_base`, `costmap_2d`, and `dwa_local_planner`).
- Navigation launch/config entries now exist:
  - `slam_gmapping.launch` for online SLAM
  - `save_map.launch` for saving a built map
  - `localization_amcl.launch` for map-based localization
  - `move_base.launch` for navigation goals and `/cmd_vel`
- Conservative costmap and DWA local planner parameters are configured for
  initial low-speed bring-up.
- `move_base.launch` now remaps `move_base` output to `/nav/cmd_vel` by
  default. A separate command mux decides when navigation is allowed to reach
  real `/cmd_vel`.
- A no-motion smoke test using fake `/scan` and STM32 mock odometry verified
  `/scan`, `/odom`, `/tf`, and `/map` can be produced by the SLAM stack.
- `smoke_navigation_with_mocks.sh` verifies AMCL and `move_base` on a temporary
  empty map with fake `/scan` and STM32 mock odometry.
- Navigation smoke test verified `move_base` publishes `/nav/cmd_vel` after an
  initial pose and a nearby navigation goal are injected.
- `check_slam_readiness.sh` provides a read-only gate check for real mapping
  inputs: N10P device, `/scan`, `/odom`, base-to-laser TF, odom-to-base TF, and
  `/map`.
- No verified real indoor map, AMCL localization, `move_base` navigation goal,
  or real LiDAR runtime exists yet.

Next gates:

1. Start real N10P LiDAR and verify `/scan` at about 10 Hz.
2. Measure or confirm `base_link -> laser_link` static transform and pass it
   into the SLAM/navigation launch files.
3. Run `gmapping` with real `/scan` and real `/odom`.
4. Save an indoor map with `map_server`.
5. Run AMCL and `move_base` on the saved map.
6. Verify `map -> odom -> base_link -> laser_link` TF chain.
7. Drive at least one navigation goal on the built map after chassis safety is
   confirmed.

### Vision

Current state:

- RK3588 detects MaixCAM Pro over USB.
- USB network is up with RK at `10.103.141.100` and MaixCAM at
  `10.103.141.1`.
- RK bridge listens on TCP `9100` and publishes `/vision/detections`.
- `vision_target_selector.py` subscribes to `/vision/detections` and publishes
  `/vision/target` as a `rt_robot_msgs/VisionDetections` message containing
  the selected target detection.
- `vision_reaction_controller.py` subscribes to `/vision/target` and computes a
  safe, low-speed `geometry_msgs/Twist` command. Its default output topic is
  `/vision/reaction_cmd_vel`, not `/cmd_vel`, so it can be tested without
  moving the chassis.
- Vision runtime parameters are centralized in
  `configs/vision/maixcampro.yaml`.
- `vision_stack_config.launch` loads that YAML file and can start the bridge,
  target selector, and reaction controller from configuration.
- MaixCAM opens the real GC4653 camera at `320x240`.
- YOLOv5 model `/root/models/yolov5s.mud` runs when the camera is opened before
  the detector is lazy-loaded.
- `/vision/detections` is currently published at about 1.9 Hz. Empty
  detections mean the current scene has no recognized COCO-class target.
- `/vision/target` is currently published at about 1.9 Hz. With the live empty
  scene it publishes an empty detection list, and a smoke test with injected
  detections selected the expected target.
- A smoke test with an injected target verified the reaction controller outputs
  a forward velocity and yaw correction on `/vision/reaction_cmd_vel`.
- The live reaction controller is running. With no selected target it publishes
  zero velocity on `/vision/reaction_cmd_vel` and reports `mode=lost`, so the
  vision reaction path is present without commanding chassis motion.
- `record_vision_detection_samples.sh` records observed detection labels and
  scores from `/vision/detections`, which gives a repeatable way to test
  candidate targets before changing `target_labels`.

Next gates:

1. Choose the competition target.
2. If the target is a COCO class, start the bridge with `target_labels` set to
   that class name.
3. If the target is not a COCO class, train or convert a Maix-compatible model.
4. Tune reaction gains and desired target size after a target is chosen.
5. Start the command mux only after chassis feedback is live and the robot is in
   a safe test state, so navigation and vision cannot fight over chassis
   control.

### STM32 Chassis

Current state:

- STM32 bridge package and serial protocol document exist.
- `stm32_serial_bridge.py` implements the RK-to-STM32 serial bridge:
  - subscribes to `/cmd_vel`
  - sends newline-delimited JSON velocity commands
  - opens a configured serial port with `pyserial`
  - parses STM32 `base_state` JSON
  - publishes `/base/state`
  - publishes `/odom`
  - broadcasts `odom -> base_link` TF
  - includes command and heartbeat timeout handling
- `stm32_bridge.launch` exposes serial, frame, timeout, odometry, and TF
  parameters for real hardware tuning.
- `smoke_stm32_serial_with_pty.sh` uses a Linux pseudo-terminal to verify the
  real serial code path without STM32 hardware.
- PTY smoke test verified:
  - the bridge opens a serial port
  - incoming `base_state` JSON publishes `/base/state`
  - `/odom` and `/tf` are published
  - `/cmd_vel` is written as enabled newline-delimited JSON to the serial port
- Current live ROS graph does not publish `/base/state`, `/odom`, `/tf`, or
  `/cmd_vel`.
- Real STM32 hardware has not yet been verified in the current runtime state.

Next gates:

1. Confirm actual STM32 USB/UART device path.
2. Launch the bridge against the real port.
3. Verify real `/base/state`, `/odom`, and `odom -> base_link` TF.
4. Confirm the STM32 firmware protocol matches the documented JSON contract.
5. Only after a safety setup, test a small `/cmd_vel` command.

### Command Arbitration

Current state:

- `cmd_vel_mux.py` exists in `rt_robot_bringup`.
- The mux subscribes to:
  - `/nav/cmd_vel` from `move_base`
  - `/vision/reaction_cmd_vel` from the vision reaction controller
- The mux publishes the final `/cmd_vel` for the STM32 bridge.
- In `auto` mode, non-zero fresh vision commands take priority over navigation;
  otherwise fresh navigation commands pass through.
- The mux clamps maximum velocities for early bring-up.
- A smoke test verified navigation pass-through and vision priority behavior.

Next gates:

1. Run the mux with the real STM32 bridge connected but motors disabled or the
   robot safely lifted.
2. Confirm `/cmd_vel` reaches STM32 only through the mux.
3. Tune velocity limits after real chassis feedback is verified.

### Mock Integrated Bring-Up

Current state:

- `integration_mock.launch` starts the software-only integration stack:
  - fake N10P `/scan`
  - STM32 bridge in mock mode
  - `gmapping`
  - vision reaction controller
  - command mux
- `smoke_integrated_with_mocks.sh` verifies the integrated mock stack without
  commanding real hardware.
- The smoke test verified:
  - `/scan`
  - `/base/state`
  - `/odom`
  - `/tf`
  - `/map`
  - `/cmd_vel` generated from an injected vision target through the mux

Next gates:

1. Replace fake `/scan` with real N10P `/scan`.
2. Replace STM32 mock mode with real STM32 feedback.
3. Repeat the same checks on real hardware with the robot lifted or motors
   disabled before allowing movement.

### Real Hardware Preflight

Current state:

- `preflight_real_hardware.sh` checks the real hardware gates before running
  motion-capable launch files.
- Current preflight result:
  - MaixCAM USB network is present.
  - MaixCAM responds at `10.103.141.1`.
  - `/vision/detections` and `/vision/target` are live at about 1.9 Hz.
  - `/dev/wheeltec_lidar` is missing.
  - No `/dev/ttyUSB*` or `/dev/ttyACM*` serial devices are visible.
  - `/scan`, `/base/state`, `/odom`, and `/tf` are not live in the real runtime.
  - `/cmd_vel` is absent and `/stm32_serial_bridge` is not running, so there is
    no active chassis command path in the current graph.

Next gates:

1. Connect N10P LiDAR and rerun `./scripts/preflight_real_hardware.sh`.
2. Connect STM32 lower controller and rerun the same preflight.
3. Start real LiDAR and STM32 launch files only after the device paths are
   visible.

### Safe Real Stack Launcher

Current state:

- `start_real_stack_safe.sh` provides a guarded real-hardware startup path.
- It defaults to `DRY_RUN=1`.
- It refuses to start if the requested LiDAR or STM32 device is missing.
- With `DRY_RUN=0`, it waits for required live topics before continuing:
  `/scan` after LiDAR, `/base/state`, `/odom`, and `/tf` after STM32, and mux
  status plus final `/cmd_vel` after command arbitration starts.
- It refuses to start the final command mux unless `ROBOT_SAFE_TO_MOVE=1` is
  explicitly set.
- `STARTUP.md` documents the real hardware bring-up order and safety commands.

Next gates:

1. Rerun the launcher after N10P and STM32 are physically visible.
2. Start without `START_CMD_MUX` first and verify `/scan`, `/base/state`,
   `/odom`, and `/tf`.
3. Enable `START_CMD_MUX=1` only after the robot is lifted or motors are
   disabled.

## Integrated Runtime Target

Required live ROS topics:

- `/scan` from N10P LiDAR
- `/vision/detections` from MaixCAM YOLO
- `/vision/target` from target selector
- `/vision/reaction_cmd_vel` from the vision reaction controller
- `/nav/cmd_vel` from navigation
- `/cmd_vel_mux/status` from command arbitration
- `/cmd_vel` from the command mux
- `/base/state` from STM32 feedback
- `/odom` from chassis odometry
- `/tf` with `map`, `odom`, `base_link`, `laser_link`, and camera frames

Minimum integrated demo:

1. Start LiDAR, MaixCAM, STM32 bridge, SLAM/navigation, and target selector.
2. Build or load an indoor map.
3. Localize the robot in the map.
4. Send a navigation goal.
5. Detect the selected target.
6. Trigger a documented robot reaction.
7. Confirm chassis pose feedback remains live during the run.

Software-only integrated mock demo:

1. Run `./scripts/smoke_integrated_with_mocks.sh`.
2. Confirm it prints `INTEGRATED_OK`.
3. Confirm it reports `/scan`, `/odom`, `/base/state`, `/tf`, `/map`, and a
   non-zero `/cmd_vel` generated from the injected vision target.

STM32 serial protocol smoke demo:

1. Run `./scripts/smoke_stm32_serial_with_pty.sh`.
2. Confirm it prints `STM32_PTY_OK`.
3. Confirm it reports `/base/state`, `/odom`, `/tf`, and a serial JSON command
   with `"type":"cmd_vel"` and `"enable":true`.

Navigation smoke demo:

1. Run `./scripts/smoke_navigation_with_mocks.sh`.
2. Confirm it prints `NAVIGATION_MOCK_OK`.
3. Confirm it reports `/scan`, `/odom`, `/map`, and a non-zero `/nav/cmd_vel`.

Full software smoke regression:

1. Run `./scripts/run_all_smoke_tests.sh`.
2. Confirm it prints `ALL_SMOKE_TESTS_PASS`.
3. Current passing tests:
   - `smoke_vision_reaction.sh`
   - `smoke_cmd_vel_mux.sh`
   - `smoke_stm32_serial_with_pty.sh`
   - `smoke_slam_with_mocks.sh`
   - `smoke_navigation_with_mocks.sh`
   - `smoke_integrated_with_mocks.sh`

## Immediate Next Work

Priority order:

1. Bring `/scan` back online with real N10P hardware.
2. Connect and identify the real STM32 serial device, then verify chassis
   feedback topics.
3. Measure the LiDAR pose relative to `base_link`.
4. Run `gmapping` with real `/scan`, real `/odom`, and TF, then save the first
   indoor map.
5. Choose the visual target and set `target_labels`, or train a custom MaixCAM
   model if the target is not in the current model.
6. Run the command mux with real STM32 feedback and tune the final safe
   velocity limits.
