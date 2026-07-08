# Three-Part Field Demo Runbook

Date: 2026-05-27

This runbook is the operator procedure for proving the real three-part
quadruped integration:

1. LiDAR SLAM mapping and navigation.
2. MaixCAM Pro target recognition and robot reaction.
3. RK3588 to STM32 chassis feedback and control.

The current goal is not complete until this runbook produces real evidence for
all three parts and `scripts/audit_completion_gates.sh --write-record` reports
no missing completion gates.

## Safety Rules

- Do not publish nonzero `/cmd_vel` while the robot is on the table or the motor
  state is uncertain.
- Do not enable `cmd_vel_mux` or final chassis command arbitration until
  `/base/state`, `/odom`, and `odom -> base_link` are live.
- Before any real movement, either lift the robot or confirm the motors are
  disabled. Only then use `ROBOT_SAFE_TO_MOVE=1`.
- The safe verification scripts below do not send nonzero motion commands.

## Phase 0: Baseline Snapshot

Run this from the RK project root:

```bash
cd /home/zonesion/Desktop/rt_robot_competition_2026
./scripts/verify_three_part_integration_pipeline.sh --quick --write-record
```

Expected current incomplete state:

- `/scan` is live.
- MaixCAM USB network is reachable, but no TCP client is connected yet.
- `/dev/ttyCH341USB0` is visible, but STM32 sends no protocol bytes.
- `/odom` and `odom -> base_link` are missing.

## Phase 1: STM32 Chassis Feedback

First isolate the USB-UART adapter:

1. Disconnect USB-UART TX/RX from STM32 UART pins.
2. Short USB-UART TX to USB-UART RX.
3. Do not short VCC.
4. Run:

```bash
./scripts/verify_stm32_chassis_pipeline.sh --loopback-only --write-record
```

Interpretation:

- `LOOPBACK_OK`: adapter and cable can transmit and receive. Reconnect STM32
  and focus on UART pins, TX/RX crossover, common ground, baud rate, and the
  RT-Thread chassis protocol task.
- `LOOPBACK_FAIL`: fix adapter/cable/port/short before debugging STM32
  firmware.

After reconnecting STM32 and starting or flashing the RT-Thread chassis task:

```bash
STM32_PORT=/dev/ttyCH341USB0 ./scripts/verify_stm32_chassis_pipeline.sh --quick --write-record
```

Pass condition:

- `/base/state` has samples.
- `/odom` has samples.
- `odom -> base_link` TF is live.

## Phase 2: MaixCAM Pro Vision

On the MaixCAM Pro terminal, install and start the real client from RK:

```bash
wget -O - http://10.103.141.100:18080/install_maixcampro_from_rk.sh | sh
```

If streaming with `wget` is not supported:

```bash
curl -L http://10.103.141.100:18080/install_maixcampro_from_rk.sh | sh
```

Then verify on RK:

```bash
./scripts/verify_maixcampro_vision_pipeline.sh --write-record
```

Pass condition:

- RK bridge port `9100` has a MaixCAM TCP client.
- `/vision/detections` has real camera samples.
- A candidate target label is selected from real samples.

If the client starts but RK still receives nothing, run on MaixCAM:

```bash
cd /root/rt_robot_maixcampro
./scripts/show_client_status.sh
```

## Phase 3: SLAM Mapping

Do not start real mapping until STM32 odometry is live.

After `/odom` and `odom -> base_link` are live:

```bash
./scripts/verify_slam_navigation_pipeline.sh --start-mapping --write-record
```

While mapping, drive or move the robot only under the approved safety setup.
When `/map` is live and the indoor environment has been sufficiently covered:

```bash
./scripts/verify_slam_navigation_pipeline.sh --start-mapping --save-map --map-name=indoor_01 --write-record
```

Pass condition:

- A real map is saved under `maps/`, for example `maps/indoor_01.yaml` and
  `maps/indoor_01.pgm`.
- LiDAR mount offsets in `configs/lidar/mount.env` are measured and
  `LIDAR_MOUNT_MEASURED=1` before final acceptance.

## Phase 4: Navigation Stack

After a real map exists and odometry remains live:

```bash
./scripts/verify_slam_navigation_pipeline.sh --start-navigation --map-file=/home/zonesion/Desktop/rt_robot_competition_2026/maps/indoor_01.yaml --write-record
```

This starts or verifies the navigation stack without sending a goal.

Before sending a real navigation goal:

```bash
ROBOT_SAFE_TO_MOVE=1 START_CMD_MUX=1 STM32_PORT=/dev/ttyCH341USB0 DRY_RUN=0 ./scripts/start_real_stack_safe.sh
```

Only use `ROBOT_SAFE_TO_MOVE=1` when the robot is lifted or the test area is
safe for movement.

Pass condition:

- `move_base` accepts at least one real goal.
- `/nav/cmd_vel` is produced.
- Final chassis commands pass through `cmd_vel_mux`.
- `/base/state`, `/odom`, and TF stay live during the run.

## Phase 5: Vision Reaction Demo

After the target label has been selected from real MaixCAM samples:

```bash
./scripts/select_vision_target_from_samples.sh --auto --min-count=3 --min-score=0.5
./scripts/start_vision_stack_config.sh start_bridge:=false start_target_selector:=true start_reaction:=true
```

Pass condition:

- The selected target is detected on real camera input.
- `/vision/target` has nonempty samples.
- `/vision/reaction_cmd_vel` publishes the documented reaction command.
- The final behavior path is verified through `cmd_vel_mux` when real motion is
  enabled safely.

## Phase 6: Final Evidence

After the three modules are individually green, run:

```bash
./scripts/verify_three_part_integration_pipeline.sh --quick --write-record
./scripts/audit_completion_gates.sh --write-record
```

Completion requires all of the following evidence:

- Real saved indoor map.
- Real navigation goal completed in the mapped area.
- Real MaixCAM target detection and selected target.
- Documented robot reaction after detection.
- STM32 `/base/state`, `/odom`, and `odom -> base_link` live throughout.
- Final chassis command path goes through `cmd_vel_mux`.

If any item is missing, the project is still in bring-up or field-test status,
not complete.
