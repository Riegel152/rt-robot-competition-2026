# RT Robot Isaac Lab 强化学习训练模块

这个文件夹是当前四足机器人项目的 Isaac Lab 强化学习训练工程。第一版目标不是直接替代 PID，也不是端到端控制舵机力矩，而是在现有 CPG/Hopf 步态目标上输出一个小幅 residual 修正量。真实机器人仍然由 STM32 做限幅、急停、超时保护和舵机安全控制。

## 当前状态

- 本机 Windows 测试环境使用 `env_isaaclab` conda 环境。
- 已按本机环境验证 Isaac Sim 5.1.0、Isaac Lab 2.3.2、CUDA PyTorch 2.7.0 和 RSL-RL。
- 训练用的是一个简化 12 自由度 URDF，不是 ROS/RViz 里只用于显示的 fixed-joint 模型。
- 在 Windows 下，程序会先把 URDF 复制到纯英文临时路径，再交给 Isaac Sim 导入，避免中文目录导致 URDF importer 解析失败。
- 策略输出顺序固定为舵机 ID 1-12：
  `RH_HIP, LF_KNEE, LH_HIP, RF_KNEE, LF_HIP, RH_KNEE, RF_HIP, LH_KNEE, LF_ROLL, RF_ROLL, RH_ROLL, LH_ROLL`。

## 安装项目包

在 `rt_robot_competition_2026` 项目根目录下运行：

```powershell
conda activate env_isaaclab
python -m pip install -e .\rl_isaaclab
```

## 纯 PyTorch 烟测

在 `rt_robot_competition_2026\rl_isaaclab` 目录下运行。下面两个命令不会启动 Isaac Sim，也不需要 NVIDIA EULA。

```powershell
conda activate env_isaaclab
python -m rt_robot_isaaclab.scripts.smoke_policy
python -m rt_robot_isaaclab.scripts.export_policy --output exports\untrained_residual_policy.onnx
```

预期结果：

- `smoke_policy` 显示观测维度为 `62`，动作维度为 `12`。
- 导出未训练 ONNX：`exports\untrained_residual_policy.onnx`。

## Isaac Lab 环境检查

第一次启动 Isaac Sim 时会要求接受 NVIDIA Omniverse EULA。只有你本人确认接受后，才运行下面命令：

如果你使用的是 CMD / Anaconda Prompt：

```bat
set OMNI_KIT_ACCEPT_EULA=YES
conda activate env_isaaclab
python -m rt_robot_isaaclab.scripts.check_install
```

如果你使用的是 PowerShell：

```powershell
$env:OMNI_KIT_ACCEPT_EULA="YES"
conda activate env_isaaclab
python -m rt_robot_isaaclab.scripts.check_install
```

这个检查用于确认 Isaac Sim 能 headless 启动，并能识别本机 RTX 4060。

## 开始训练

在 `rt_robot_competition_2026\rl_isaaclab` 目录下运行。RTX 4060 本机先使用小规模训练参数：

如果你使用的是 CMD / Anaconda Prompt：

```bat
set OMNI_KIT_ACCEPT_EULA=YES
conda activate env_isaaclab
python -m rt_robot_isaaclab.scripts.train_rsl_rl --headless --num_envs 32 --max_iterations 100
```

如果你使用的是 PowerShell：

```powershell
$env:OMNI_KIT_ACCEPT_EULA="YES"
conda activate env_isaaclab
python -m rt_robot_isaaclab.scripts.train_rsl_rl --headless --num_envs 32 --max_iterations 100
```

如果显存不足，把 `--num_envs` 降到 `16`。当前已验证 `32 env / 10 iterations` 能跑通，训练速度大约几百 steps/s。

训练日志和 checkpoint 默认保存在：

```text
logs\rl_isaaclab\rt_robot_cpg_residual
```

## 面向 MuJoCo Sim2Sim 的继续训练

当前推荐路线已经切到新的 CPG 底座：Isaac URDF 与 MuJoCo MJCF 的关节轴向已对齐，默认步态使用 `foot_ik / cpg_param_residual / cpg_target_scale=0.6 / delta / duty=0.55 / lift=12mm / stance_direction=-1`。这组 CPG-only 在长窗口里已经能在 Isaac 和 MuJoCo 中同时保持正向低速移动，但速度仍偏慢，所以接下来只适合做“小 residual”仿真训练，不能上真机。

先跑 CPG-only 基线：

```powershell
$env:OMNI_KIT_ACCEPT_EULA="YES"
python -m rt_robot_isaaclab.scripts.evaluate_policy `
  --headless `
  --zero_policy `
  --constant_action 0 0 0 0 0 `
  --vx 0.02 0.03 0.04 `
  --foot_diagnostics `
  --output logs\rl_isaaclab\eval\eval_current_cpg_only.csv
```

再跑 MuJoCo sim2sim 基线：

```powershell
python -m rt_robot_isaaclab.scripts.evaluate_mujoco_sim2sim `
  --zero_policy `
  --constant_action 0 0 0 0 0 `
  --vx 0.02 0.03 0.04 `
  --foot_diagnostics `
  --output logs\mujoco_sim2sim\eval_current_cpg_only.csv
```

当前基线参考结果：

```text
Isaac scale=0.6:  mean_root_vx≈0.0111, mean_root_wz_abs≈0.0723, done_rate=0
MuJoCo scale=0.6: mean_root_vx≈0.0196, mean_root_wz_abs≈0.0595, done_rate=0
Isaac scale=0.8:  mean_root_vx≈0.0163, mean_root_wz_abs≈0.1019，速度更好但偏航超线
```

短训建议从当前默认环境开始，不接旧 checkpoint：

```powershell
$env:OMNI_KIT_ACCEPT_EULA="YES"
python -m rt_robot_isaaclab.scripts.train_rsl_rl `
  --headless `
  --num_envs 16 `
  --max_iterations 100 `
  --sim2sim_conservative_rewards `
  --action_rate_reward_scale -0.04 `
  --yaw_abs_reward_scale -3.0 `
  --yaw_drift_reward_scale -24.0 `
  --log_dir logs\rl_isaaclab\rt_robot_cpg_param_axisfix_01
```

训练后必须先用 Isaac 评估，再导出 ONNX，再跑 MuJoCo sim2sim。真机前仍然只能在 RK3588 上打印 residual，禁止下发给 STM32 控制舵机。

旧的 `model_1799 / model_1848 / model_1898 / model_1897` 等结果保留在 `docs/MUJOCO_SIM2SIM.md` 和 `docs/RL_SIM2SIM_STATUS_20260705.md` 中，当前不作为推荐部署路线。

MuJoCo 当前快捷评估：

```powershell
.\scripts\mujoco_sim2sim.ps1 -ZeroPolicy -FootDiagnostics
```

当前快捷脚本默认使用：

```text
CPG mode          foot_ik
action_mode       cpg_param_residual
cpg_target_scale  0.6
residual_scale    1.0
vx                0.02, 0.03, 0.04
```

## 打开 Isaac Sim 可视化训练

如果你想看到类似视频里的 Isaac Sim 网格地面、多个机器人并行训练画面，不要加 `--headless`。先用少量环境测试，否则 GUI 会比较卡。

在 CMD / Anaconda Prompt 中运行：

```bat
set OMNI_KIT_ACCEPT_EULA=YES
conda activate env_isaaclab
python -m rt_robot_isaaclab.scripts.train_rsl_rl --num_envs 4 --max_iterations 20
```

如果窗口能正常打开，再逐步提高环境数：

```bat
python -m rt_robot_isaaclab.scripts.train_rsl_rl --num_envs 8 --max_iterations 50
python -m rt_robot_isaaclab.scripts.train_rsl_rl --num_envs 16 --max_iterations 100
```

注意：`--headless` 是无界面训练模式，速度更快，适合正式训练；去掉 `--headless` 才会打开 Isaac Sim 图形窗口，适合检查模型、关节方向和训练状态。

如果可视化启动时停在类似下面的日志：

```text
Failed to solve some dependencies locally, syncing with extension registry...
Pulling extension: `omni.kit.pip_archive-0.0.0` from the registry.
```

这表示 Isaac Sim GUI 正在从 NVIDIA 扩展 registry 拉取本地没有缓存的扩展。第一次启动可能比较慢；如果 5-10 分钟没有变化，通常是网络访问 registry 不稳定。可以先 `Ctrl+C` 停掉，改用 `--num_envs 1` 或 `--num_envs 4` 重试；正式训练优先用 `--headless`。

本项目的训练脚本已经为 GUI 模式做了本地兼容处理：如果你没有手动指定 `--experience`，脚本会自动生成一个本地 GUI experience，把 URDF importer 从 Isaac Lab 默认要求的 `2.4.31` 改成本机 Isaac Sim pip 包已有的 `2.4.30`，并写入 Isaac Lab `source` 的绝对路径，避免 Kit 去 registry 拉取 untrusted 的远端 `isaaclab` 扩展。如果之前已经卡在 registry 下载，先 `Ctrl+C` 停掉旧进程，再重新运行可视化命令。

本机 GUI 启动还额外使用了更保守的设置：Windows 下使用 D3D12，不启用多 GPU，初始窗口降到 `960x600`。如果窗口标题短时间显示“未响应”，先等 1-2 分钟；如果日志出现 `[crash] A crash has occurred`，说明是 Isaac Sim viewport/RTX 渲染启动崩溃，不是训练代码崩溃。此时优先用 `--headless` 训练，或关闭其他占显存软件后再试 GUI。

## 强制使用 RTX 4060

当前训练脚本的物理和策略计算默认使用 `cuda:0`，也就是本机的 RTX 4060。可以用下面命令确认 RTX 显存是否被 Isaac/Python 占用：

```bat
nvidia-smi
```

Windows 任务管理器里的 GPU 百分比不一定准确代表训练是否在核显上跑。Isaac Sim GUI 启动阶段会大量使用 CPU 来加载扩展、编译材质和初始化 viewport，此时可能出现 CPU 99%、GPU 利用率很低。只要 `nvidia-smi` 里能看到 RTX 4060 显存增加，说明 NVIDIA GPU 已经参与工作。

已在本机 Windows 图形设置里把下面两个程序设为“高性能 GPU”：

```text
<miniconda>\envs\env_isaaclab\python.exe
<miniconda>\envs\env_isaaclab\pythonw.exe
```

如果重装 conda 环境或换 Python 路径，需要重新在“设置 -> 系统 -> 屏幕 -> 图形”中把新的 `python.exe` 设为高性能。

## 查看训练曲线

训练曲线不是 Isaac Sim 视窗，而是 TensorBoard 页面。在 `rt_robot_competition_2026\rl_isaaclab` 下运行：

```bat
conda activate env_isaaclab
tensorboard --logdir logs\rl_isaaclab\rt_robot_cpg_residual
```

然后浏览器打开：

```text
http://localhost:6006
```

## 导出训练后的策略

在 `rt_robot_competition_2026\rl_isaaclab` 目录下运行：

```powershell
conda activate env_isaaclab
python -m rt_robot_isaaclab.scripts.export_policy `
  --checkpoint logs\rl_isaaclab\rt_robot_cpg_residual\model_9.pt `
  --output exports\rt_robot_cpg_residual_model_9.onnx
```

导出的 ONNX 接口为：

```text
obs[batch, 62] -> residual_action[batch, 12]
```

输出 residual 会被限制在 `[-1, 1]`，后续部署时再映射到每个舵机目标附近的小幅修正量。

## 重要安全说明

当前导出的 `model_9.pt` 和 `rt_robot_cpg_residual_model_9.onnx` 只是烟测产物，不能直接上真机控制舵机。

真机部署必须按下面顺序验证：

1. 先在仿真中继续训练并确认策略优于 CPG-only。
2. 在 RK3588 上只运行推理并打印 residual，不发送给 STM32。
3. 机械狗悬空，STM32 保持限幅、急停、超时保护，只做小幅动作测试。
4. 确认 12 舵机 ID、中位、方向、安全限位完全正确后，再考虑落地测试。

## 后续需要补充的真实参数

- 整机重量。
- 机身长宽高和质心大致位置。
- 四个髋关节相对机身中心的位置。
- 大腿、小腿实际长度。
- 12 个舵机的真实 ID、中位、方向、最小/最大安全位置。
- 足端接触位置和是否有脚垫尺寸。
- 电池、电源、负载后的真实站立姿态。

这些参数补齐后，仿真模型会更接近实物，强化学习策略才有进一步迁移到真机的意义。
