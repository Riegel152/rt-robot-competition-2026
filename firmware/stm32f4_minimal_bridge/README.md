# STM32F4 Minimal Safe Bridge Firmware

This is a temporary bare-metal firmware for safe hardware bring-up when the
full RT-Thread STM32 project is not available yet.

Target assumption:

- MCU family: STM32F407/STM32F4xx
- Clock: internal HSI, 16 MHz
- RK USB-UART line: USART1 on PA9 TX / PA10 RX
- UART: 115200 8N1

Behavior:

- Publishes newline JSON `base_state` every 50 ms.
- Accepts newline JSON `cmd_vel` only to refresh the heartbeat.
- Always reports zero velocity and zero pose.
- Sends read-only Hiwonder secondary-UART queries at 9600 baud:
  - controller voltage query
  - servo position query for ID 1
- By default, does not send servo movement commands, motor commands, GPIO
  outputs, or PWM.
- Supports one guarded manual test command over the RK UART:
  - `{"type":"servo_nudge","enable":true}`
  - moves servo ID 1 by only 20 position units, then returns it to the starting
    position
  - should be used only when the servo is unloaded or mechanically safe

Expected RK-side output:

```json
{"type":"base_state","seq":1,"x":0.0000,"y":0.0000,"yaw":0.0000,"vx":0.0000,"vy":0.0000,"wz":0.0000,"battery":12.00,"estop":false}
```

Build from this folder with an Arm GNU toolchain:

```bash
arm-none-eabi-gcc -mcpu=cortex-m4 -mthumb -O2 -ffreestanding -fdata-sections -ffunction-sections -Wall -Wextra -Werror -nostdlib -T STM32F407ZGTx_FLASH.ld startup_stm32f407xx.s main.c -Wl,--gc-sections -Wl,-Map=build/rt_robot_minimal_bridge.map -o build/rt_robot_minimal_bridge.elf
arm-none-eabi-objcopy -O binary build/rt_robot_minimal_bridge.elf build/rt_robot_minimal_bridge.bin
arm-none-eabi-objcopy -O ihex build/rt_robot_minimal_bridge.elf build/rt_robot_minimal_bridge.hex
```

Flash only after confirming the board is really an STM32F407-compatible target.

## RK3588 UART Bootloader Flow

The current RK3588 does not have `stm32flash` installed, so the project includes
a conservative helper script:

```bash
cd /home/zonesion/Desktop/rt_robot_competition_2026
python3 scripts/stm32_uart_bootloader.py --port /dev/ttyCH341USB0 identify
```

If identify prints `no bootloader ACK`, put the STM32 into ROM bootloader mode:

1. Set BOOT0 to 1 / 3.3 V.
2. Press RESET once, or power-cycle the STM32.
3. Keep the USB_UART cable connected to the RK.
4. Run the identify command again.

After the chip ID is confirmed as the expected STM32F4 target, flash the safe
bridge image:

```bash
python3 scripts/stm32_uart_bootloader.py \
  --port /dev/ttyCH341USB0 \
  flash firmware/stm32f4_minimal_bridge/build/rt_robot_minimal_bridge.bin \
  --yes-i-know-this-erases-flash \
  --go
```

After flashing, set BOOT0 back to 0 and reset the STM32 before running the RK
verification script.
