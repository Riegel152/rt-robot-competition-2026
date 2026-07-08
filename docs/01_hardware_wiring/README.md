# Hardware Wiring Notes

## RK3588 / GW3588X

- Development access: VNC/noVNC, SSH, and debug serial.
- Keep the original `/home/zonesion/catkin_ws` untouched; use this project-local `ros_ws`.

## Leishen N10P LiDAR

- Default ROS topic: `/scan`.
- Default frame: `laser_link`.
- Driver location: `ros_ws/src/vendor/lslidar_ros1_driver`.

## MaixCamPro

- Preferred mode: local inference on MaixCamPro, send compact result messages to RK3588.
- Preferred link during bring-up: TCP JSON Lines or serial JSON Lines.

## STM32F4

- Preferred role: RT-Thread chassis controller.
- Preferred link: UART/USB-serial, 115200 8N1 first.
- Do not connect TTL UART directly to RS232-level ports.
