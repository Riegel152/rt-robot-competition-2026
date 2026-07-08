# Hiwonder Bus Servo Controller Protocol Notes

This note captures the subset used for safe STM32 bring-up. The official
secondary-development documentation describes the controller serial protocol:

- UART baud rate: `9600`
- Frame header: `0x55 0x55`
- Length byte: `parameter_count + 2`

Official reference:
`https://docs.hiwonder.com/projects/Bus-Servo-Controller/en/latest/docs/2.Bus_Servo_Controller_Secondary_Development.html`

## Safe Commands For First Bring-Up

Use these before any motion command:

| Purpose | Command | Example |
| --- | --- | --- |
| Read controller voltage | `0x0F` | `55 55 02 0F` |
| Unload multiple servos | `0x14` | `55 55 06 14 03 01 02 03` |
| Read multiple positions | `0x15` | `55 55 09 15 06 01 02 03 04 05 06` |
| Move multiple servos | `0x03` | `55 55 08 03 01 BC 02 01 F4 01` |

Position read responses return one `id, position_low, position_high` tuple per
servo. Example for six servos all at position `500`:

```text
55 55 15 15 06 01 F4 01 02 F4 01 03 F4 01 04 F4 01 05 F4 01 06 F4 01
```

## Project Helper Code

The STM32 reference helpers live in:

```text
firmware/stm32f4_rtthread/protocol/hiwonder_bus_servo_controller.c
firmware/stm32f4_rtthread/protocol/hiwonder_bus_servo_controller.h
```

They include the safe read/unload helpers and one guarded move-frame builder:

- build battery-voltage read frame
- parse battery-voltage reply
- build multi-servo unload frame
- build multi-servo position-read frame
- parse multi-servo position-read reply
- build multi-servo move frame

Motion frames must remain limited to the guarded gait-test path. Normal
`cmd_vel` should stay disconnected from multi-servo motion until unloaded
readback, timeout-disable logic, and mechanical limits are proven.
