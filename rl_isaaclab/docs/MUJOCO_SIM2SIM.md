# MuJoCo Sim2Sim 记录

## 目的

用 MuJoCo 复现实验当前 Isaac Lab 中训练出的 `CPG + residual policy`，检查策略是否只在 Isaac 简化动力学里有效，还是能在另一个物理引擎里保持相近行为。

当前 MuJoCo sim2sim 只用于离线验证，不用于真机控制。

## 新增内容

- MuJoCo 模型：`assets/rt_robot_12dof_mujoco.xml`
- 评估脚本：`src/rt_robot_isaaclab/scripts/evaluate_mujoco_sim2sim.py`
- 快捷脚本：`scripts/mujoco_sim2sim.ps1`
- 依赖：`mujoco`、`onnxruntime`

模型采用与 Isaac 训练资产相同的近似尺寸、质量、12 关节顺序和位置控制接口。控制顺序仍然是：

```text
RH_HIP, LF_KNEE, LH_HIP, RF_KNEE, LF_HIP, RH_KNEE,
RF_HIP, LH_KNEE, LF_ROLL, RF_ROLL, RH_ROLL, LH_ROLL
```

## 运行方式

在 `rl_isaaclab` 目录下运行：

```powershell
conda activate env_isaaclab
python -m rt_robot_isaaclab.scripts.evaluate_mujoco_sim2sim `
  --policy exports\rt_robot_cpg_residual_overguard_01_model_1799.onnx `
  --vx 0.03 0.04 0.05 0.06 0.07 0.08 `
  --output logs\mujoco_sim2sim\eval_model_1799_dense_vx.csv
```

或运行：

```powershell
.\scripts\mujoco_sim2sim.ps1
```

当前快捷脚本使用 MuJoCo 标定后的推荐缩放：

```text
policy           exports/rt_robot_cpg_residual_conservative_01_model_1848.onnx
cpg_target_scale = 0.45
residual_scale   = 0.3
floor/foot friction = 0.97 0.02 0.001
```

## 当前结果

Isaac dense 评估中，当前最佳模型 `model_1799` 表现为：

```text
mean_root_vx       0.0551 m/s
mean_root_wz_abs   0.0126 rad/s
mean_lin_vel_error 0.0156
done_rate          0
```

后续按低速欠速日志调整了 `cpg.py` 的低速 CPG 幅度：只在 `0.03~0.05 m/s` 区间做二次曲线增强，`0.05 m/s` 以上不改变原 CPG。该组合命名为 `cpg_lowboost2`，仍使用同一个 residual checkpoint `model_1799`。

Isaac dense 结果变为：

```text
mean_root_vx       0.0585 m/s
mean_root_wz_abs   0.0133 rad/s
mean_lin_vel_error 0.0146
done_rate          0
```

关键速度点：

```text
vx=0.03 -> root_vx=0.0322
vx=0.04 -> root_vx=0.0351
vx=0.05 -> root_vx=0.0537
vx=0.06 -> root_vx=0.0675
vx=0.07 -> root_vx=0.0773
vx=0.08 -> root_vx=0.0852
```

MuJoCo 初版模型中，同一个 ONNX 策略表现为后退和明显横摆。经过 CPG-only 方向扫描后，已将 MuJoCo MJCF 中下面 4 个关节轴向翻转：

```text
RH_HIP
LF_KNEE
LH_HIP
RF_KNEE
```

轴向修正后，同一个 ONNX 策略在 MuJoCo 中能正向移动，但仍明显弱于 Isaac：

```text
mean_root_vx       0.0203 m/s
mean_root_wz_abs   0.3967 rad/s
mean_lin_vel_error 0.1099
done_rate          0
```

使用 `cpg_lowboost2` 后，MuJoCo 中低速段也略微变快，但横摆更大，整体仍未通过：

```text
mean_root_vx       0.0218 m/s
mean_root_wz_abs   0.4112 rad/s
mean_lin_vel_error 0.1133
done_rate          0
```

2026-07-05 继续校准了 MuJoCo 模型默认参数：

```text
joint damping       1.0
default geom friction 0.8 0.02 0.001
floor/foot friction   0.97 0.02 0.001
position kp/kv      38 / 8
force limit         7
```

随后对 CPG 目标幅度和 residual 幅度做了缩放扫参。当前最好的 MuJoCo sim2sim 离线候选为：

```text
cpg_target_scale    0.45
residual_scale      0.3
mean_root_vx        0.0268 m/s
mean_root_wz_abs    0.0634 rad/s
mean_lin_vel_error  0.0309
done_rate           0
```

完整速度点如下：

```text
vx=0.03 -> root_vx=0.0265, wz_abs=0.0542, err=0.0132
vx=0.04 -> root_vx=0.0259, wz_abs=0.0480, err=0.0184
vx=0.05 -> root_vx=0.0274, wz_abs=0.0630, err=0.0241
vx=0.06 -> root_vx=0.0288, wz_abs=0.0663, err=0.0317
vx=0.07 -> root_vx=0.0262, wz_abs=0.0673, err=0.0440
vx=0.08 -> root_vx=0.0261, wz_abs=0.0814, err=0.0541
```

CPG-only 对照在同样 `cpg_target_scale=0.45` 时：

```text
mean_root_vx        0.0246 m/s
mean_root_wz_abs    0.0404 rad/s
mean_lin_vel_error  0.0330
done_rate           0
```

这说明 residual 在 MuJoCo 中仍然能略微提高速度跟踪，但会增加偏航。步频从 `0.9 Hz` 扫到 `1.5 Hz` 后，平均速度基本仍在 `0.026~0.027 m/s`，所以当前瓶颈不是步频，而是跨物理引擎后的动作幅度、接触和关节驱动匹配。

尝试从 `model_1799` 继续训练 100 iteration，并开启 `--sim2sim_randomization` 得到 `model_1898`。这次试验没有替代旧模型：

```text
Isaac default scale:
mean_root_vx        0.0691 m/s
mean_root_wz_abs    0.0288 rad/s
mean_lin_vel_error  0.0283
done_rate           0

Isaac cpg=0.45 residual=0.3:
mean_root_vx        0.0044 m/s
mean_root_wz_abs    0.0164 rad/s
mean_lin_vel_error  0.0507
done_rate           0

MuJoCo cpg=0.45 residual=0.3:
mean_root_vx        0.0173 m/s
mean_root_wz_abs    0.0615 rad/s
mean_lin_vel_error  0.0400
done_rate           0
```

所以当前不要使用 `model_1898` 部署或作为最佳策略。它说明“直接继续训练 + 宽范围动作缩放随机化”会牺牲速度跟踪；下一轮应该更谨慎地缩小随机化范围，或者先把 MuJoCo 物理模型进一步校准到 CPG-only 趋势更接近 Isaac。

随后按日志新增了更保守的 residual 奖励：

```text
action_l2_reward_scale  -0.02
yaw_abs_reward_scale    -2.4
yaw_drift_reward_scale  -24.0
```

从 `model_1799` 继续训练 50 iteration 得到 `conservative_01/model_1848`。这个模型没有显著改变 Isaac 默认表现，但在 MuJoCo 推荐缩放下有小幅改善：

```text
Isaac default scale:
mean_root_vx        0.0566 m/s
mean_root_wz_abs    0.0139 rad/s
mean_lin_vel_error  0.0148
done_rate           0

MuJoCo cpg=0.45 residual=0.3:
mean_root_vx        0.0272 m/s
mean_root_wz_abs    0.0607 rad/s
mean_lin_vel_error  0.0302
done_rate           0
```

和旧 `model_1799` 在同一 MuJoCo 缩放下对比：

```text
model_1799: root_vx=0.0268, wz_abs=0.0634, err=0.0309
model_1848: root_vx=0.0272, wz_abs=0.0607, err=0.0302
```

因此当前 MuJoCo sim2sim 的仿真候选更新为 `exports/rt_robot_cpg_residual_conservative_01_model_1848.onnx`，但它仍不能用于真机舵机下发。

继续把 action 惩罚加重到：

```text
action_l2_reward_scale  -0.04
yaw_abs_reward_scale    -3.0
yaw_drift_reward_scale  -30.0
```

从 `model_1848` 继续训练 50 iteration 得到 `conservative_02/model_1897`。这次是负结果：

```text
Isaac default scale:
mean_root_vx        0.0554 m/s
mean_root_wz_abs    0.0123 rad/s
mean_lin_vel_error  0.0144
done_rate           0

MuJoCo cpg=0.45 residual=0.3:
mean_root_vx        0.0163 m/s
mean_root_wz_abs    0.0648 rad/s
mean_lin_vel_error  0.0409
done_rate           0
```

这说明更强 action 惩罚虽然让 Isaac 中的偏航略降，但破坏了 MuJoCo 中的前进能力。当前不要使用 `conservative_02/model_1897` 作为推荐策略，推荐候选仍保持 `conservative_01/model_1848`。

随后转向 MuJoCo 物理参数校准。保持 `conservative_01/model_1848`、`cpg_target_scale=0.45`、`residual_scale=0.3` 不变，扫 `actuator_kv`、`joint_damping` 和脚端/地面滑动摩擦。结果显示真正有效的改动是只把 `floor` 和四个 `*_foot_geom` 的滑动摩擦调到 `0.97`，而不是改所有 geom 的默认摩擦。

注意：直接把 `<default><geom friction=...>` 全局改成 `0.97` 会让连杆碰撞体也变成高摩擦，结果反而退化。因此 XML 里保持默认 geom 摩擦 `0.8`，只给 `floor` 和脚端 geom 显式设置 `0.97 0.02 0.001`。

当前默认 MuJoCo 模型和快捷脚本结果：

```text
policy              conservative_01/model_1848
cpg_target_scale    0.45
residual_scale      0.3
floor/foot friction 0.97 0.02 0.001
mean_root_vx        0.0448 m/s
mean_root_wz_abs    0.0497 rad/s
mean_lin_vel_error  0.0166
done_rate           0
```

完整速度点：

```text
vx=0.03 -> root_vx=0.0443, wz_abs=0.0428, err=0.0144
vx=0.04 -> root_vx=0.0444, wz_abs=0.0443, err=0.0046
vx=0.05 -> root_vx=0.0445, wz_abs=0.0475, err=0.0056
vx=0.06 -> root_vx=0.0448, wz_abs=0.0512, err=0.0152
vx=0.07 -> root_vx=0.0451, wz_abs=0.0547, err=0.0249
vx=0.08 -> root_vx=0.0454, wz_abs=0.0574, err=0.0346
```

和上一版推荐结果对比：

```text
旧 floor/foot friction=0.8:  root_vx=0.0272, wz_abs=0.0607, err=0.0302
新 floor/foot friction=0.97: root_vx=0.0448, wz_abs=0.0497, err=0.0166
```

结论：当前 MuJoCo sim2sim 已经跑通并明显改善，但还没有通过。主要问题从“严重横摆/速度上不去”降级为“速度随命令变化不够明显，高速命令仍欠速”。这个策略不能直接部署到真机。

## 下一步

1. 继续校准 MuJoCo 模型：足端接触、摩擦、关节阻尼、位置控制器增益、关节轴方向。
2. 在 MuJoCo 中先让 CPG-only 的速度趋势接近 Isaac，再评估 ONNX residual。
3. Isaac 侧可以继续做 sim2sim 友好训练实验，但当前 `sim2sim_01/model_1898` 没有超过旧模型，不能推广：

```powershell
$env:OMNI_KIT_ACCEPT_EULA="YES"
python -m rt_robot_isaaclab.scripts.train_rsl_rl `
  --headless `
  --num_envs 32 `
  --max_iterations 300 `
  --resume_checkpoint logs\rl_isaaclab\rt_robot_cpg_residual_overguard_01\model_1799.pt `
  --no_resume_optimizer `
  --sim2sim_randomization `
  --log_dir logs\rl_isaaclab\rt_robot_cpg_residual_sim2sim_next
```

4. 后续再加入小角速度 `wz` 命令，但不要因为 Isaac 曲线好看就直接部署到真机。
5. 真机前仍然按“RK3588 只打印 residual、不下发舵机”的方式验证接口。

## 2026-07-05 当前默认更新

本轮已把 MuJoCo 评估默认值同步到轴向修正后的 CPG-only 底座：

```text
cpg_mode=foot_ik
action_mode=cpg_param_residual
cpg_target_scale=0.6
cpg_target_scale_mode=delta
cpg_frequency_hz=1.0
foot_ik_lift_max=0.012
foot_ik_duty_factor=0.55
foot_ik_stance_z=-0.300
foot_ik_command_reference=0.06
foot_ik_stance_direction=-1.0
```

快捷脚本当前用于复验低速双仿真底座：

```powershell
.\scripts\mujoco_sim2sim.ps1 -ZeroPolicy -FootDiagnostics
```

MuJoCo CPG-only 新默认验证：

```text
log: logs/mujoco_sim2sim/eval_mujoco_new_defaults_cpg_only_20260705.csv
mean_root_vx≈0.0196
mean_root_wz_abs≈0.0595
done_rate=0
```

该结果说明 MuJoCo sim2sim 的低速 CPG 基线已经能稳定复现，但仍不能说明 RL residual 策略可以真机部署。下一步应在 Isaac 中基于同一 CPG 底座做小 residual 训练，然后再用 MuJoCo 复验 ONNX。
