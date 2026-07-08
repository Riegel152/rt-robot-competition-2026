# Leishen N10P LiDAR

Installed ROS1 SDK in this project:

`ros_ws/src/vendor/lslidar_ros1_driver`

## ROS1 launch commands

Build first:

```bash
cd /home/zonesion/Desktop/rt_robot_competition_2026
./scripts/build_ros.sh
source ./scripts/setup_env.sh
```

Serial N10P:

```bash
roslaunch rt_robot_lidar n10p.launch
# or explicitly:
roslaunch rt_robot_lidar n10p_real_serial.launch serial_port:=/dev/wheeltec_lidar
```

Network N10P:

```bash
roslaunch rt_robot_lidar n10p_real_net.launch device_ip:=192.168.1.200
```

Check data:

```bash
rostopic list
rostopic echo -n 1 /scan
```

## Notes

- `lidar_name` is set to `N10_P`.
- Default frame is `laser_link`.
- Default output topic is `/scan`.
- Serial default path is `/dev/wheeltec_lidar`; install the udev rule with `scripts/install_n10p_udev.sh` or override with `serial_port:=/dev/ttyACM0` on this board if you want to bypass udev temporarily.
