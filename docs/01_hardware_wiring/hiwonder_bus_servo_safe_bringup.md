# Hiwonder Bus Servo Controller Safe Bring-Up

Target chain:

```text
RK3588 -> STM32 -> Hiwonder bus servo controller -> LX-224HV servo
                       ^
                       IMU later
```

## Power

The controller is powered from the blue screw terminal. Do not expect the
`GND/TX/RX/5V` development header to power the servo controller and servo load.

For LX-224HV first bring-up, use a supply that matches the LX-224HV and the
controller input range. Confirm polarity before connecting:

```text
controller blue + -> supply +
controller blue - -> supply -
```

Do not mix LX-224HV and HTS-25L on the same powered bus. HTS-25L is a lower
voltage servo and will need a different supply during the later swap.

## Signal Wiring

Use the controller secondary-development serial header:

```text
STM32 GND -> controller GND
STM32 TX  -> controller RX
STM32 RX  -> controller TX
```

The controller serial baud rate for this interface is `9600`.

RK to STM32 remains the existing project channel:

```text
RK3588 USB-UART TX/RX/GND <-> STM32 UART
baudrate: 115200
protocol: newline JSON cmd_vel/base_state
```

## First Safe Sequence

1. Connect only one unloaded LX-224HV servo.
2. Power the controller from the blue terminal and switch it ON.
3. Confirm the controller power LED is on.
4. STM32 sends only:
   - `GET_BATTERY_VOLTAGE`
   - `MULT_SERVO_UNLOAD`
   - `MULT_SERVO_POS_READ`
5. Verify the STM32 can read the servo position at 5-10 Hz.
6. STM32 publishes placeholder `base_state` to RK so RK publishes `/base/state`,
   `/odom`, and `odom -> base_link`.

Do not add motion commands until the safe readback and timeout path are proven.

## Verification

On RK3588:

```bash
cd /home/zonesion/Desktop/rt_robot_competition_2026
./scripts/verify_hiwonder_safe_bringup.sh --quick --write-record
```

The first full pass should show:

- Hiwonder C protocol smoke test passes
- STM32 port exists and is not the LiDAR port
- `/stm32/bridge_status` has `serial_ready=true`
- `/base/state` has samples
- `/odom` has samples
- `odom -> base_link` TF is available

The script does not send servo motion commands.
