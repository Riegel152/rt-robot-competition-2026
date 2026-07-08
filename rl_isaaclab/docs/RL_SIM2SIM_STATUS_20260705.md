# RL 与 MuJoCo Sim2Sim 当前状态（2026-07-05）

## 本轮新增

- 新增 CPG 的 `delta` 缩放模式：`cpg_target_scale` 只缩放步态动态偏移，不再把静态站姿 IK 角度一起缩小。
- MuJoCo / Isaac 评估脚本均支持 `--cpg_target_scale_mode full|delta`。
- MuJoCo sweep 脚本补齐当前 foot-IK / CPG 参数接口，并修正默认行为：默认不再覆盖 MJCF 里的摩擦、关节阻尼和驱动参数。
- 完成一轮 MuJoCo sim2sim 低速扫参，并用 Isaac headless 验证两个候选参数。
- 新增 Isaac 批量扫参脚本：`src/rt_robot_isaaclab/scripts/sweep_isaac_cpg.py`，支持同一 Isaac 会话内连续评估多组 CPG-only 参数，并边跑边写 CSV，避免长任务超时后丢结果。

## 关键代码路径

- CPG 算法：`src/rt_robot_isaaclab/cpg.py`
- Isaac 环境：`src/rt_robot_isaaclab/tasks/cpg_residual/rt_robot_env.py`
- Isaac 评估：`src/rt_robot_isaaclab/scripts/evaluate_policy.py`
- MuJoCo 评估：`src/rt_robot_isaaclab/scripts/evaluate_mujoco_sim2sim.py`
- MuJoCo 扫参：`src/rt_robot_isaaclab/scripts/sweep_mujoco_params.py`
- Isaac 扫参：`src/rt_robot_isaaclab/scripts/sweep_isaac_cpg.py`

## 本轮有效改动

旧的 `full` 缩放会把完整 IK 目标整体乘以 scale，等于站姿角度也被缩小，导致站姿高度和接触状态跟着变化。现在新增的 `delta` 缩放逻辑为：

```text
scaled_target = stance_target + (raw_cpg_target - stance_target) * scale
```

这样可以固定静态站姿，只缩放脚的前后摆动、抬脚等动态步态量，更适合做 Isaac 与 MuJoCo 对比。

## MuJoCo 结果

对比同样 `scale=0.45, lift=12mm`：

```text
旧 full 缩放：mean_net_root_vx ≈ -0.0069 m/s
新 delta 缩放：mean_net_root_vx ≈ +0.0088 m/s
```

说明 `delta` 缩放方向正确，能消除一部分低速后退/不动问题。

较好的 MuJoCo 候选：

```text
cpg_target_scale=0.60
cpg_target_scale_mode=delta
foot_ik_step_max=0.05
foot_ik_lift_max=0.008
foot_ik_command_reference=0.04
duty=0.75
```

MuJoCo 逐速度：

```text
vx=0.02 -> net_root_vx≈0.040, root_wz_abs≈0.072
vx=0.03 -> net_root_vx≈0.027, root_wz_abs≈0.058
vx=0.04 -> net_root_vx≈0.038, root_wz_abs≈0.087
```

它的优点是三个速度点都能前进；缺点是 0.02 m/s 明显过冲，偏航也偏大。

## Isaac 验证结果

同一激进候选在 Isaac 中失败：

```text
vx=0.02 -> root_vx≈-0.0006, root_wz_abs≈0.055
vx=0.03 -> root_vx≈-0.0000, root_wz_abs≈0.101
vx=0.04 -> root_vx≈-0.0025, root_vy_abs≈0.071, root_wz_abs≈0.492
```

保守候选：

```text
cpg_target_scale=0.45
foot_ik_lift_max=0.008
foot_ik_min_step=0.03
foot_ik_command_reference=0.08
```

Isaac 中稳定但几乎不前进：

```text
vx=0.02 -> root_vx≈-0.0015, root_wz_abs≈0.031
vx=0.03 -> root_vx≈-0.0009, root_wz_abs≈0.035
vx=0.04 -> root_vx≈-0.0006, root_wz_abs≈0.045
```

## 新的双仿真保守底座

继续扫 Isaac 后发现，左右步幅比例能明显压低偏航。当前最值得保留的 CPG-only 底座是：

```text
cpg_target_scale=0.50
cpg_target_scale_mode=delta
foot_ik_step_max=0.05
foot_ik_lift_max=0.006
foot_ik_duty_factor=0.75
foot_ik_command_reference=0.08
foot_ik_left_step_scale=1.20
foot_ik_right_step_scale=1.00
cpg_frequency_hz=1.0
```

Isaac 结果：

```text
vx=0.02 -> root_vx≈0.0074, root_wz_abs≈0.0210
vx=0.03 -> root_vx≈0.0171, root_wz_abs≈0.0398
vx=0.04 -> root_vx≈0.0147, root_wz_abs≈0.0514
done_rate=0
```

MuJoCo 结果：

```text
mean_net_root_vx≈0.0160
mean_root_wz_abs≈0.0231
mean_net_lin_vel_error≈0.0083
zero_drift_warning=false
static_cpg_warning=false
```

这个底座的结论是：两套仿真都稳定、都能低速正向移动，但速度偏慢，尤其 Isaac 中 `vx=0.04` 没有继续增速。因此它适合做“小 residual 训练”的起点，不适合作为最终步态。

## 当前判断

MuJoCo sim2sim 已经接入并可重复评估，但当前不能判定通过。现在的问题不是 PPO 训练时长不够，而是底层 foot-IK CPG 在 Isaac 与 MuJoCo 之间仍不一致：

- MuJoCo 能用较激进参数产生前进，但低速过冲明显。
- Isaac 对激进参数更敏感，会出现横漂和偏航失稳。
- 保守参数在 Isaac 稳定，但不能提供可学习的前进基线。

因此暂时不应该部署新的 RL residual 到真机。训练可以继续，但应基于新的双仿真保守底座做小范围 residual 学习，先只验证仿真与导出，不允许把 residual 下发给舵机。

## 下一步

1. 基于新的保守 CPG 底座训练 CPG 参数 residual，动作范围先小，目标是把 Isaac 中 `vx=0.04` 提升到更接近命令速度，同时保持 `root_wz_abs < 0.08`。
2. 训练参数应保留 `cpg_target_scale_mode=delta`、`foot_ik_left_step_scale=1.2`、`foot_ik_right_step_scale=1.0`。
3. 继续对齐 Isaac 与 MuJoCo 的接触模型：足端半径、摩擦、关节 damping、驱动力矩限制。
4. 增加足端接触/离地观测或日志，确认每条腿是否真的按支撑相/摆动相工作。
5. 新策略必须先通过 Isaac 评估，再通过 MuJoCo sim2sim，最后才允许进入“RK3588 只打印 residual”的真机前验证阶段。

## 本轮日志

- MuJoCo 单次 delta 对比：`logs/mujoco_sim2sim/zero_cpg_delta_scale045_lift012_lowvx.csv`
- MuJoCo 低速扫参：`logs/mujoco_sim2sim/sweep_delta_cpg_lowvx_xml_defaults_20260705.csv`
- MuJoCo min-step/ref 扫参：`logs/mujoco_sim2sim/sweep_delta_cpg_lowvx_ref_minstep_20260705.csv`
- Isaac 激进候选验证：`logs/rl_isaaclab/eval/eval_isaac_zero_cpg_delta_scale060_ref004_lift008.csv`
- Isaac 保守候选验证：`logs/rl_isaaclab/eval/eval_isaac_zero_cpg_delta_scale045_minstep030_ref008_lift008.csv`
- Isaac 左右步幅扫参：`logs/rl_isaaclab/eval/sweep_isaac_cpg_delta_lr_scale050_20260705.csv`
- MuJoCo 新保守底座验证：`logs/mujoco_sim2sim/zero_cpg_delta_scale050_lift006_left12_right10_20260705.csv`

## 2026-07-05 追加复验

### 代码补齐

- `src/rt_robot_isaaclab/scripts/sweep_isaac_cpg.py` 增加 `--foot_ik_stance_direction`，后续可以把足端支撑/摆动方向纳入 Isaac sweep。
- `src/rt_robot_isaaclab/scripts/train_rsl_rl.py` 增加 `--action_rate_reward_scale`，方便训练时直接调动作平滑惩罚。
- `python -m compileall src` 已通过。

### 关键新结论

之前的保守 CPG 底座在 `steps=120 / settle_steps=40` 窗口中表现为正向前进，但拉长到 `steps=240 / settle_steps=80` 后基本不再前进。因此上一轮 `combo_7` 只能算短窗口假阳性，不能作为训练底座。

```text
短窗口 combo_7:
vx=0.02 -> root_vx≈0.0074
vx=0.03 -> root_vx≈0.0171
vx=0.04 -> root_vx≈0.0147

长窗口同参数:
vx=0.02 -> root_vx≈-0.0011
vx=0.03 -> root_vx≈-0.0019
vx=0.04 -> root_vx≈-0.0020
```

反向 `foot_ik_stance_direction=-1` 没有明显改善，说明问题不是简单的足端 x 方向符号错误。

### 长窗口 CPG 扫参

高 duty 配置（0.70/0.75）长期几乎不前进；低 duty 配置（0.55/0.60/0.65）可以产生前进，但偏航和侧滑明显变大。

代表结果：

```text
高 duty 最好候选:
mean_root_vx≈0.0020, mean_root_wz_abs≈0.0497

低 duty 快速候选:
mean_root_vx≈0.0242, mean_root_wz_abs≈0.5785

低 duty 左右步幅 0.7/0.7:
mean_root_vx≈0.0053, mean_root_wz_abs≈0.1503
```

结论：当前 CPG 还没有找到“持续前进 + 低偏航”的双仿真底座。能前进的参数偏航大；偏航小的参数几乎不前进。

### Residual 训练复验

全参数 `cpg_param_residual` 短训后，Isaac 评估基本退化成不动；MuJoCo 中还能慢速前进，但 sim2sim 不一致。

```text
Isaac model_39:
mean_root_vx≈-0.0012
mean_root_wz_abs≈0.0407

MuJoCo model_39:
mean_net_root_vx≈0.0113
mean_root_wz_abs≈0.0236
```

随后尝试 roll-only residual：禁止策略改步幅、抬脚、站高和 duty，只允许 roll 修正。但模型仍未通过，低速基本不动，高速点出现过冲和大偏航。

```text
roll-only model_39:
vx=0.02 -> root_vx≈0.0001, root_wz_abs≈0.0471
vx=0.03 -> root_vx≈0.0014, root_wz_abs≈0.0636
vx=0.04 -> root_vx≈0.0504, root_wz_abs≈0.6359
```

低 duty + 左右步幅 0.7/0.7 的 MuJoCo sim2sim 也不理想：

```text
mean_net_root_vx≈0.0020
mean_root_wz_abs≈0.0218
zero_drift_warning=false
```

### 调整后的判断

当前不应继续盲目 PPO 训练，也不应导出 residual 给真机。下一步应优先做三件事：

1. 在 Isaac 评估中加入足端接触/离地/滑移日志，确认 CPG 的支撑相和摆动相是否按预期工作。
2. 对齐 Isaac 与 MuJoCo 的足端碰撞、摩擦、关节 damping、驱动力矩限制，再重新扫 CPG。
3. 只有当 CPG-only 在 `steps>=240` 的长窗口中同时满足 `mean_root_vx>0.01` 且 `mean_root_wz_abs<0.08`，才继续 residual 训练。

### 追加日志

- 全参数 residual 训练：`logs/rl_isaaclab/rt_robot_cpg_param_delta_lr_baseline_20260705a`
- 全参数 Isaac 评估：`logs/rl_isaaclab/eval/eval_isaac_cpg_param_delta_lr_20260705a_model25.csv`、`eval_isaac_cpg_param_delta_lr_20260705a_model39.csv`
- 全参数 MuJoCo sim2sim：`logs/mujoco_sim2sim/eval_mujoco_cpg_param_delta_lr_20260705a_model39.csv`
- 长窗口高 duty sweep：`logs/rl_isaaclab/eval/sweep_isaac_cpg_delta_long_20260705a.csv`
- 低 duty sweep：`logs/rl_isaaclab/eval/sweep_isaac_cpg_delta_lowduty_20260705b.csv`
- 低 duty 左右步幅 sweep：`logs/rl_isaaclab/eval/sweep_isaac_cpg_delta_lowduty_lr_20260705c.csv`
- roll-only residual 训练：`logs/rl_isaaclab/rt_robot_cpg_roll_only_lowduty_20260705d`
- roll-only Isaac 评估：`logs/rl_isaaclab/eval/eval_isaac_roll_only_lowduty_20260705d_model25.csv`、`eval_isaac_roll_only_lowduty_20260705d_model39.csv`
- 低 duty MuJoCo CPG-only：`logs/mujoco_sim2sim/eval_mujoco_zero_cpg_lowduty_lr07_20260705d.csv`

## 2026-07-05 轴向修正后更新

### 本轮有效修正

- 将 Isaac URDF 的关节轴向与 MuJoCo MJCF 对齐：
  - `LF_KNEE`、`RF_KNEE` 改为 `axis="0 -1 0"`；
  - `LH_HIP`、`RH_HIP` 改为 `axis="0 -1 0"`；
  - 其他髋/膝/roll 轴保持与 MuJoCo 一致。
- 清理 Isaac 临时 URDF/USD 缓存后重新评估，确认 Isaac 使用新 URDF。
- 新增并验证固定 residual 动作通路：
  - `evaluate_policy.py` 支持 `--constant_action`；
  - `evaluate_mujoco_sim2sim.py` 支持 `--constant_action`；
  - `sweep_mujoco_params.py` 的固定动作 sweep bug 已修复。
- 默认 CPG 底座改为：

```text
cpg_mode=foot_ik
action_mode=cpg_param_residual
cpg_target_scale=0.6
cpg_target_scale_mode=delta
cpg_frequency_hz=1.0
foot_ik_step_max=0.05
foot_ik_lift_max=0.012
foot_ik_duty_factor=0.55
foot_ik_stance_z=-0.300
foot_ik_command_reference=0.06
foot_ik_stance_direction=-1.0
```

### 关键结果

轴向修正前，`scale=0.8/lift=20mm/duty=0.50` 在 Isaac 中偏航约 `0.35~0.40 rad/s`。轴向修正后，同组参数偏航降到约 `0.075/0.105/0.142 rad/s`，说明 Isaac 与 MuJoCo 的关节符号确实是主要不一致来源之一。

随后重新扫 `stance_direction` 后发现：在轴向对齐后的模型里，`foot_ik_stance_direction=-1` 才是当前正确方向。旧文档里“`stance_direction=-1` 没有明显改善”的结论只适用于轴向修正前，现已被本轮结果更新。

保守 CPG-only 底座：

```text
Isaac:
scale=0.6, lift=0.012, duty=0.55, direction=-1
mean_root_vx≈0.0111
min_root_vx≈0.0059
mean_root_wz_abs≈0.0723
done_rate=0

MuJoCo:
scale=0.6, lift=0.012, duty=0.55, direction=-1
mean_root_vx≈0.0196
mean_root_wz_abs≈0.0595
done_rate=0
```

激进对照：

```text
Isaac scale=0.8:
mean_root_vx≈0.0163
mean_root_wz_abs≈0.1019
done_rate=0
```

`scale=0.8` 速度更好，但偏航超过当前安全线，因此不作为默认底座。

### 当前判断

现在已经找到一个满足长窗口低速条件的双仿真 CPG-only 底座，可以开始小规模 residual 训练；但它还不是可部署步态。下一阶段目标是让 residual 在 Isaac 中把速度从 `0.011 m/s` 提升到更接近 `0.02~0.04 m/s` 命令，同时保持 `mean_root_wz_abs < 0.08`，然后必须通过 MuJoCo sim2sim 复验。

真机限制不变：RL residual 只能先在 RK3588 打印，不允许下发给 STM32 或舵机。

### 本轮新增日志

- Isaac 轴向修正后诊断：`logs/rl_isaaclab/eval/diag_isaac_zero_cpg_axisfix_scale08_lift020_duty050_z300_20260705.csv`
- Isaac `direction=-1` sweep：`logs/rl_isaaclab/eval/sweep_isaac_axisfix_dirneg_cpg_20260705.csv`
- Isaac `scale=0.8` 对照：`logs/rl_isaaclab/eval/eval_isaac_axisfix_dirneg_scale08_lift012_duty055_20260705.csv`
- MuJoCo 新底座验证：`logs/mujoco_sim2sim/eval_mujoco_axisfix_baseline_dirneg_20260705.csv`
- MuJoCo 新默认验证：`logs/mujoco_sim2sim/eval_mujoco_new_defaults_cpg_only_20260705.csv`

## 2026-07-05 axisfix_01 短训结果

按新 CPG 底座训练了 100 iteration：

```powershell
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

训练正常完成，最新 checkpoint 为：

```text
logs/rl_isaaclab/rt_robot_cpg_param_axisfix_01/model_99.pt
exports/rt_robot_cpg_param_axisfix_01_model_99.onnx
```

### 评估结果

Isaac 评估：

```text
log: logs/rl_isaaclab/eval/eval_isaac_cpg_param_axisfix_01_model99_20260705.csv
mean_root_vx≈-0.0046
mean_root_wz_abs≈0.0141
mean_lin_vel_error≈0.0347
done_rate=0
```

MuJoCo sim2sim：

```text
log: logs/mujoco_sim2sim/eval_mujoco_cpg_param_axisfix_01_model99_20260705.csv
mean_root_vx≈0.0012
mean_root_wz_abs≈0.0097
mean_lin_vel_error≈0.0288
done_rate=0
```

该策略不通过。它明显降低了偏航，但把前进速度压没了；MuJoCo 中四脚接触率接近满接触，也说明策略倾向于“站住”而不是修正步态。

### 下一轮调整

下一轮不应沿用这组奖励直接继续训练。建议：

1. 限制 CPG 参数 residual 的自由度，先禁止 `stance_z` 大幅变深，或把 `cpg_param_stance_z_delta_m` 从 `0.018` 降到 `0.004~0.008`。
2. 减弱过强的偏航惩罚，避免策略为了低 `wz` 牺牲前进。
3. 增强前进速度/欠速奖励，目标是至少超过 CPG-only 的 `mean_root_vx≈0.0111`。
4. 训练后仍必须先通过 Isaac，再通过 MuJoCo，不能部署真机。

## 2026-07-05 axisfix_02/03 评估补充

### axisfix_02 结果

训练目标是限制站高 residual、降低偏航惩罚、加强前进奖励。训练日志末期看起来比 axisfix_01 好，但固定命令正式评估没有通过。

```text
checkpoint: logs/rl_isaaclab/rt_robot_cpg_param_axisfix_02/model_74.pt
onnx: exports/rt_robot_cpg_param_axisfix_02_model_74.onnx
Isaac eval: logs/rl_isaaclab/eval/eval_isaac_cpg_param_axisfix_02_model74_20260705.csv
MuJoCo eval: logs/mujoco_sim2sim/eval_mujoco_cpg_param_axisfix_02_model74_20260705.csv

Isaac mean_root_vx=0.0067, mean_root_wz_abs=0.0223, done_rate=0
MuJoCo mean_root_vx=0.0032, mean_root_wz_abs=0.0424, done_rate=0
```

结论：稳定性可以，但速度低于 CPG-only 基线。该策略没有资格部署，只作为负样本保留。

### axisfix_03 代码和结果

新增了三项 CPG 参数 residual 奖励，目的是让策略在欠速时学习正向步长 residual，同时抑制无效负步长和 stance/duty/roll 大幅偏移：

```text
cpg_param_step_boost_reward_scale
cpg_param_negative_step_reward_scale
cpg_param_shape_l2_reward_scale
```

涉及文件：

```text
src/rt_robot_isaaclab/tasks/cpg_residual/rt_robot_env.py
src/rt_robot_isaaclab/tasks/cpg_residual/rt_robot_env_cfg.py
src/rt_robot_isaaclab/scripts/train_rsl_rl.py
```

验证通过：

```text
python -m compileall src
python -m rt_robot_isaaclab.scripts.smoke_policy
```

训练命令核心参数：

```text
--cpg_param_stance_z_delta_m 0.004
--cpg_param_duty_delta 0.06
--cpg_param_roll_delta_rad 0.03
--forward_vel_reward_scale 8.0
--yaw_abs_reward_scale -1.4
--yaw_drift_reward_scale -10.0
--cpg_param_step_boost_reward_scale 0.8
--cpg_param_negative_step_reward_scale -0.08
--cpg_param_shape_l2_reward_scale -0.05
```

正式评估：

```text
checkpoint: logs/rl_isaaclab/rt_robot_cpg_param_axisfix_03/model_74.pt
onnx: exports/rt_robot_cpg_param_axisfix_03_model_74.onnx
Isaac eval: logs/rl_isaaclab/eval/eval_isaac_cpg_param_axisfix_03_model74_20260705.csv
MuJoCo eval: logs/mujoco_sim2sim/eval_mujoco_cpg_param_axisfix_03_model74_20260705.csv

Isaac mean_root_vx=0.0057, mean_root_wz_abs=0.0280, done_rate=0
MuJoCo mean_root_vx=0.0028, mean_root_wz_abs=0.0306, done_rate=0
```

axisfix_03 学到了正向 step residual，Isaac 评估里 `action_0_step` 约 0.15，但低速固定命令仍然不走，MuJoCo 中四足接触率偏高，表现为稳定站住或轻微滑动。它仍然没有超过当前 CPG-only 基线：Isaac mean_root_vx 约 0.0111，MuJoCo mean_root_vx 约 0.0196。

### 当前判断

axisfix_02 和 axisfix_03 都不能部署到真机。当前问题不再只是 PPO 奖励权重，而是低速 CPG 足端轨迹和接触模式还不够可靠：策略倾向通过减小动作、保持多足接触来降低偏航和跌倒风险。下一步应该先做 CPG 结构扫描，而不是继续盲目训练。

建议下一轮：

1. 在 Isaac/MuJoCo 同时 sweep `duty_factor、lift、step、stance_z、front/hind/left/right scale`，以固定动作或 zero_policy 找到更明确的低速前进 CPG 底座。
2. 降低四足同时接触率：重点观察 `foot_all_contact_rate`、`swing_contact_rate`、`contact_slip_speed`。
3. 找到 `mean_root_vx > 0.015` 且 `mean_root_wz_abs < 0.08` 的 CPG-only 或 constant-action 底座后，再进行 residual 训练。
4. RL residual 仍只允许仿真验证和 RK3588 打印，不允许下发 STM32 或舵机。
