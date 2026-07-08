# STM32F4 RT-Thread Firmware

This folder is reserved for the STM32F4 chassis controller firmware.

Responsibilities:

- Motor PID control.
- Encoder odometry.
- Emergency stop and watchdog.
- Serial protocol with RK3588.

Recommended tools:

- RT-Thread Studio for STM32F4 bring-up.
- Keep protocol structs synchronized with `docs/02_protocols/stm32_serial_protocol.md`.

## Serial Protocol Reference Code

The `protocol/` folder contains a small dependency-free C reference
implementation for early bring-up:

- `rt_robot_parse_cmd_vel_json`: parses RK3588 newline JSON `cmd_vel`.
- `rt_robot_parse_gait_test_json`: parses the guarded one-servo gait test command.
- `rt_robot_format_base_state_json`: formats STM32 newline JSON `base_state`.
- `hiwonder_bus_servo_controller`: builds and parses the safe Hiwonder bus
  servo controller frames used before any motion command.
- `rt_robot_gait`: ports the legacy F103 Hopf/CPG gait parameters into a pure
  target generator for STM32F4.

On the STM32 side, the intended loop is:

1. Receive UART bytes into a line buffer until `\n`.
2. Parse `cmd_vel` or the guarded `gait_test` command.
3. Run the gait target generator from fresh enabled `cmd_vel`.
4. Keep normal `cmd_vel` disconnected from real multi-servo motion during the
   first bring-up.
5. Publish `base_state` at a stable rate, typically 20-50 Hz.

Host-side compile smoke test:

```bash
./scripts/smoke_stm32_protocol_c.sh
./scripts/smoke_rt_robot_gait_c.sh
./scripts/smoke_hiwonder_bus_servo_controller_c.sh
```

## Hiwonder Bus Servo Controller Bring-Up

For the current safe closed-loop bring-up, STM32 remains the lower controller
and the Hiwonder board is only the bus-servo driver/readback module.

Wire STM32 to the controller secondary-development serial header:

- STM32 TX -> controller RX
- STM32 RX -> controller TX
- STM32 GND -> controller GND
- Controller UART baud rate: 9600

Power the Hiwonder controller from its blue screw terminal. The TTL header 5V
pin is not the main servo power input.

First STM32-side controller tests should send only:

- `CMD_GET_BATTERY_VOLTAGE`
- `CMD_MULT_SERVO_UNLOAD`
- `CMD_MULT_SERVO_POS_READ`

Motion frames are limited to the guarded ID 1 `gait_test` path until voltage
readback, unload, position readback, and RK heartbeat-disable behavior are
proven.

## RT-Thread Bring-Up Task

`rtthread_app/rt_robot_chassis_task.c` is a minimal RT-Thread task template for
the current hardware bring-up stage. It does not drive motors by default. It:

- opens the UART connected to the board USB_UART/CH341 chip
- configures the UART as 115200 8N1 by default
- accepts newline-delimited `cmd_vel` JSON
- treats `enable=false` or command timeout as zero motor output
- accepts guarded `gait_test` JSON for one unloaded servo ID 1 test
- publishes an immediate placeholder `base_state` JSON frame, then continues at
  20 Hz
- exposes MSH status and stop commands for bring-up diagnostics

Set `RT_ROBOT_UART_NAME` to the UART wired to USB_UART on the STM32 board, set
`RT_ROBOT_HIWONDER_UART_NAME` to the UART wired to the Hiwonder controller, add
the protocol, gait, and chassis task sources to the RT-Thread Studio project,
then start it from MSH:

```text
rt_robot_chassis_task_start
```

Expected MSH output:

```text
rt_robot: chassis protocol task started on uartX baud=115200
```

After that, the UART should emit newline-delimited `base_state` JSON about every
50 ms even when no motors are connected.

Diagnostic commands:

```text
rt_robot_chassis_task_status
rt_robot_chassis_task_stop
```

`rt_robot_chassis_task_status` reports whether the task is running, how many
UART lines were received, how many valid `cmd_vel` and `gait_test` frames were
parsed, current gait mode, Hiwonder readback counters, and the current
`base_state` sequence count.

The guarded single-servo gait test command is:

```json
{"type":"gait_test","enable":true,"servo_id":1}
```

It is accepted only for servo ID 1 and only after valid position readback. The
task sends a small move bounded to the current readback position plus or minus
20 units, then returns to the start position. Keep the servo unloaded or
mechanically safe before using this command.

## RT-Thread Studio Integration Checklist

1. Enable the board serial driver and the UART wired to the USB-UART connector.
2. Add these source files to the STM32 application build:
   - `firmware/stm32f4_rtthread/protocol/rt_robot_serial_protocol.c`
   - `firmware/stm32f4_rtthread/protocol/hiwonder_bus_servo_controller.c`
   - `firmware/stm32f4_rtthread/gait/rt_robot_gait.c`
   - `firmware/stm32f4_rtthread/rtthread_app/rt_robot_chassis_task.c`
3. Add this include path to the project:
   - `firmware/stm32f4_rtthread/protocol`
   - `firmware/stm32f4_rtthread/gait`
4. Set `RT_ROBOT_UART_NAME` to the RT-Thread device name for the selected UART,
   for example by adding a project define:

```c
RT_ROBOT_UART_NAME=\"uart3\"
```

If the board uses a different serial baud rate, set:

```c
RT_ROBOT_BAUD_RATE=BAUD_RATE_115200
```

5. Build, flash, open MSH, and run:

```text
rt_robot_chassis_task_start
rt_robot_chassis_task_status
```

If MSH prints `UART uartX not found`, the RT-Thread UART name or board UART
enable setting is wrong. Use `list_device` in MSH to see the available device
names.

## Wiring And RK3588 Verification

For TTL UART wiring:

- STM32 TX -> USB-UART/RK RX
- STM32 RX -> USB-UART/RK TX
- STM32 GND -> USB-UART/RK GND
- Use 3.3 V logic level

When the STM32 USB-UART is plugged into the RK3588, it should appear as a
separate device such as `/dev/ttyCH341USB0` or `/dev/ttyUSB0`. Do not use
`/dev/ttyACM0` while it resolves to `/dev/wheeltec_lidar`; that is the LiDAR
serial port in the current robot.

After flashing/starting the task, the RK3588 should receive `base_state` on
`/dev/ttyCH341USB0` and publish `/base/state`, `/odom`, and `odom -> base_link`.

RK-side verification after flashing:

```bash
cd /home/zonesion/Desktop/rt_robot_competition_2026
STM32_PORT=/dev/ttyCH341USB0 ./scripts/verify_stm32_after_flash.sh
```

If the serial device is not visible, watch the RK kernel log while replugging
the USB-UART:

```bash
dmesg -w
```

Expected CH341-style detection includes a line similar to:

```text
ttyCH341USB0: ch341 USB device
```

The placeholder odometry is only for communication bring-up. Replace
`rt_robot_update_odometry()` with real encoder/IMU odometry before claiming
chassis pose complete.
