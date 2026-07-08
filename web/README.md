# Web Dashboard Services

该目录包含 RK3588 上运行的网页演示服务。

## 文件说明

- `robot_web_control.py`：控制服务，负责 PING、CENTER、STAND、WALK、STOP 和常驻安全保护。
- `robot_map_viewer.py`：地图服务，订阅 ROS `/scan` 与 `/map`，支持点云模式、建图模式和地图下载。
- `robot_dashboard.py`：总控台服务，把控制、地图、IMU 姿态、安全状态组合到一个页面。
- `robot_manual_mapping_bridge.py`：辅助里程计节点，基于行走命令和 IMU yaw 发布 `/odom`。

## 推荐端口

- `8090`：控制服务
- `8091`：地图服务
- `8092`：总控台服务

实际部署时请按本机串口枚举结果修改 `--serial`、`--imu-port` 和 ROS topic 参数。
