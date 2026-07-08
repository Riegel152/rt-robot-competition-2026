# Completion Gates

This document defines what must be true before the three-part quadruped robot
integration can be called complete.

## Current Software Evidence

The following software-only checks pass on RK3588:

- `./scripts/run_all_smoke_tests.sh`
- `smoke_vision_reaction.sh`
- `smoke_cmd_vel_mux.sh`
- `smoke_stm32_protocol_c.sh`
- `smoke_stm32_serial_with_pty.sh`
- `smoke_slam_with_mocks.sh`
- `smoke_navigation_with_mocks.sh`
- `smoke_integrated_with_mocks.sh`

Current real hardware snapshot on 2026-05-27:

- MaixCAM Pro USB network is live.
- RK bridge port `9100` is listening, but the MaixCAM client is not connected.
- `/vision/detections` and `/vision/target` are registered, but no real
  detection sample has been received yet.
- `/vision/reaction_cmd_vel` is live and currently publishes zero velocity
  while no target is selected.
- Real `/scan` is live from the N10P LiDAR.
- `base_link -> laser_link` is live, but the LiDAR mount values are still
  bring-up defaults until measured.
- STM32 USB-UART is visible as `/dev/ttyCH341USB0`, but no shell/protocol bytes
  have been received.
- Real `/base/state`, `/odom`, and `odom -> base_link` are not live.

Latest full status should be generated with:

```bash
./scripts/verify_three_part_integration_pipeline.sh --quick --write-record
```

## Gate 1: LiDAR SLAM and Navigation

Required evidence:

1. N10P is visible as `/dev/wheeltec_lidar` or a documented serial device.
2. `roslaunch rt_robot_lidar n10p.launch ...` publishes `/scan`.
3. `/scan` rate is stable, expected around 10 Hz.
4. The static transform `base_link -> laser_link` is measured and configured.
5. `gmapping` produces `/map` from real `/scan` and real `/odom`.
6. A real indoor map is saved under `maps/`.
7. AMCL localizes the robot on the saved map.
8. `move_base` accepts a navigation goal and publishes `/nav/cmd_vel`.
9. Through the command mux, a safe navigation command can reach `/cmd_vel`.
10. At least one navigation goal is completed in the mapped indoor area.

Not complete until:

- A real saved map exists.
- A real navigation goal is executed with chassis feedback live.

## Gate 2: MaixCAM Pro Vision Recognition and Reaction

Required evidence:

1. MaixCAM Pro is reachable at `10.103.141.1`.
2. RK bridge publishes `/vision/detections`.
3. Target selector publishes `/vision/target`.
4. The competition target is selected in `configs/vision/maixcampro.yaml`.
5. If the target is not a current YOLO class, a trained/converted Maix model is
   deployed and documented.
6. `/vision/target` publishes a non-empty detection when the target is shown.
7. Vision reaction publishes `/vision/reaction_cmd_vel`.
8. Command mux prioritizes vision reaction only when it is active and fresh.
9. A documented robot reaction occurs after target detection.

Not complete until:

- The final target is chosen and detected on real camera input.
- The robot reaction is verified through the mux and chassis safety path.

## Gate 3: RK3588 to STM32 Chassis Communication

Required evidence:

1. STM32 appears as a documented `/dev/ttyUSB*` or `/dev/ttyACM*` device.
2. `stm32_serial_bridge.py` opens the real serial port.
3. STM32 sends newline-delimited JSON `base_state`.
4. RK publishes `/base/state`.
5. RK publishes `/odom`.
6. RK broadcasts `odom -> base_link` TF.
7. RK sends newline-delimited JSON `cmd_vel` to STM32.
8. Emergency stop or heartbeat timeout forces disabled/zero command behavior.
9. A small command is tested with the robot lifted or motors disabled.
10. Chassis pose remains live while commands are sent.
11. Hiwonder bus servo controller is powered from its main input, linked to
    STM32 at 9600 baud, and safe readback is proven before any motion frame.
12. At least one LX-224HV position readback sample is observed from STM32.

Not complete until:

- Real STM32 feedback is verified.
- A safe real command path is verified.
- Servo-controller voltage/readback/unload evidence is recorded.

## Gate 4: Full System Integration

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

Required integrated demo:

1. Start real LiDAR, MaixCAM Pro, STM32 bridge, command mux, and mapping or
   navigation stack.
2. Build or load an indoor map.
3. Localize the robot in the map.
4. Send a navigation goal.
5. Detect the selected vision target.
6. Trigger the documented robot reaction.
7. Confirm `/base/state`, `/odom`, and `/tf` remain live throughout.
8. Confirm no unsafe command source bypasses `cmd_vel_mux`.

The project is complete only when all four gates have real hardware evidence.
