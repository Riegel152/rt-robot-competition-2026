# STM32F4 Serial Protocol

Default transport: UART/USB serial, 115200 8N1. Use newline-delimited JSON during early bring-up.

## RK3588 to STM32F4

```json
{"type":"cmd_vel","seq":1,"vx":0.10,"vy":0.0,"wz":0.0,"enable":true}
```

- `vx`: forward velocity in m/s.
- `vy`: lateral velocity in m/s for mecanum chassis.
- `wz`: yaw velocity in rad/s.
- `enable`: motor enable flag.

Guarded one-servo gait test command:

```json
{"type":"gait_test","seq":2,"servo_id":1,"enable":true}
```

This command is only for unloaded bring-up. STM32 accepts it only for servo ID 1
after a valid Hiwonder position readback, then performs a small bounded move and
returns to the start position. Normal `cmd_vel` remains disconnected from real
multi-servo motion in this phase.

## STM32F4 to RK3588

```json
{"type":"base_state","seq":1,"x":0.0,"y":0.0,"yaw":0.0,"battery":12.0,"estop":false}
```

RK publishes parsed status on `/base/state`. The bridge should stop publishing velocity commands if no STM32 heartbeat is received within 500 ms.

## STM32 Reference Implementation

Early bring-up C helpers live under:

```text
firmware/stm32f4_rtthread/protocol/
```

They intentionally avoid third-party JSON dependencies and match the current RK
bridge field names:

- `rt_robot_parse_cmd_vel_json` parses newline-delimited `cmd_vel`.
- `rt_robot_parse_gait_test_json` parses newline-delimited guarded `gait_test`.
- `rt_robot_format_base_state_json` formats newline-delimited `base_state`.

The reference parser is for controlled bring-up traffic from the RK bridge, not
for accepting arbitrary JSON from untrusted sources.
