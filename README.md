# RT Robot Competition 2026

基于国产 AI 芯片 RK3588 的四足巡检机器人项目。项目采用 RK3588 上位机 + STM32F4 下位机 + 总线舵机控制板的分层架构，实现网页控制、雷达点云/建图、IMU 姿态显示、常驻安全保护和四足步态调试。

## 关键能力

- RK3588 运行 ROS Noetic、雷达驱动、SLAM/建图、网页服务和传感数据处理。
- STM32F4 负责串口协议解析、舵机回中、站立、对角步态和安全停机。
- 12 个 HTS-25L 总线舵机构成四足三自由度结构。
- N10P 激光雷达发布 `/scan`，网页支持点云模式和建图模式。
- 10 轴 IMU 通过 USB 串口接入 RK3588，网页实时显示 roll/pitch/yaw 和三维姿态。
- 网页总控台整合控制、点云/地图、IMU 姿态、安全保护和里程计状态。
- 安全保护支持倾角阈值和前方障碍阈值，不执行 WALK 时也能进入 protected 状态。
- 地图可保存为 PNG/JSON/ZIP，并通过浏览器下载。
- Isaac Lab 目录保留四足步态强化学习训练、导出和 sim2sim 验证代码。

## 仓库结构

```text
configs/                  运行配置
docs/                     项目文档、接线说明和演示流程
firmware/                 STM32F4 minimal bridge 与 RT-Thread 移植模块
maixcampro/               MaixCamPro 视觉客户端与协议
maps/                     示例地图说明
rl_isaaclab/              Isaac Lab 强化学习训练与导出代码
ros_ws/                   ROS Noetic 工作空间
scripts/                  RK3588 启动、验证和部署脚本
web/                      网页控制、地图、总控台和辅助里程计服务
```

## 网页服务

在 RK3588 上部署时，推荐使用三个端口：

```bash
# 控制服务
python3 /root/robot_web_control.py --host 0.0.0.0 --port 8090 --serial /dev/ttyCH341USB0

# 地图服务，需要先 source ROS 环境
python3 /root/robot_map_viewer.py --host 0.0.0.0 --port 8091 --scan-topic /scan --map-topic /map

# 总控台
python3 /root/robot_dashboard.py --host 0.0.0.0 --port 8092 --imu-port /dev/ttyCH341USB1 --imu-baud 115200
```

浏览器访问：

```text
http://<rk3588-ip>:8092
```

## 快速启动

```bash
cd ~/rt_robot_competition_2026
./scripts/build_ros.sh
source ./scripts/setup_env.sh
./scripts/start_demo.sh
```

真实硬件调试前请先阅读：

- [STARTUP.md](STARTUP.md)
- [docs/07_field_demo_runbook.md](docs/07_field_demo_runbook.md)
- [项目代码结构与联动说明.md](项目代码结构与联动说明.md)

## 安全说明

本项目包含真实舵机控制和机器人运动代码。调试时请遵守以下规则：

- 首次测试必须悬空或扶稳机器人。
- 先执行 `PING`、`CENTER`、`STAND`，确认舵机方向和供电正常后再执行 `WALK`。
- 发现舵机卡滞、异常发热、结构松动、电源掉电或冒烟时立即断开舵机电源。
- 不要把示例 IP、串口号当作固定配置，实际部署时应根据设备枚举结果修改。

## 当前状态

该仓库为比赛项目开源整理版，包含已验证的工程代码和演示服务。部分硬件相关参数依赖实际机械结构、舵机 ID、雷达型号、IMU 串口号和供电方案，复现时需要重新标定。

## License

本仓库代码以 MIT License 开源。第三方硬件资料、厂商驱动或模型文件如有单独许可，应以其原始许可为准。
