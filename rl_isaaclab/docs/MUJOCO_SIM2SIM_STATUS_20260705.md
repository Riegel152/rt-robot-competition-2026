# MuJoCo Sim2Sim 当前状态（2026-07-05）

## 本次改动

- 给 `src/rt_robot_isaaclab/scripts/evaluate_mujoco_sim2sim.py` 增加 `--zero_drift_check`。
- 评估结果新增字段：
  - `zero_drift_root_vx`：零动作、零 CPG 时模型自身漂移速度。
  - `zero_drift_warning`：零漂是否超过阈值，默认阈值 `0.01 m/s`。
  - `net_root_vx`：扣除零漂后的参考速度。
  - `net_lin_vel_error`：扣除零漂后的线速度误差参考。
- 将 MuJoCo 模型中地面和四个脚端的滑动摩擦从 `0.97` 调整为 `1.10`，其他普通碰撞体仍保持默认 `0.8`。
- `scripts/mujoco_sim2sim.ps1` 已默认开启零漂检查。

## 关键发现

旧配置 `floor/foot friction=0.97` 下，`model_1848` 看起来能达到：

```text
mean_root_vx        0.0448 m/s
mean_root_wz_abs    0.0497 rad/s
mean_lin_vel_error  0.0166
```

但加入零漂检查后发现：

```text
zero_drift_root_vx  约 -0.0515 m/s
zero_drift_warning  true
```

也就是说，旧配置下模型即使不走也会明显滑移，所以这组结果不能作为 sim2sim 通过依据。

## 当前可信评估结果

新配置 `floor/foot friction=1.10` 下，零动作漂移已经压住：

```text
max_zero_drift_root_vx_abs  0.00039 m/s
zero_drift_warning          false
```

但同一策略 `exports/rt_robot_cpg_residual_conservative_01_model_1848.onnx` 在 MuJoCo 中没有形成有效前进：

```text
mean_root_vx        -0.0012 m/s
mean_root_wz_abs     0.0407 rad/s
mean_lin_vel_error   0.0562
mean_done_rate       0
```

CPG-only 基线也没有形成有效前进：

```text
mean_root_vx        -0.0012 m/s
mean_root_wz_abs     0.0354 rad/s
mean_lin_vel_error   0.0562
```

## 日志位置

- 新可信策略评估：
  `logs/mujoco_sim2sim/eval_model_1848_conservative01_friction110_scale045_res03_driftcheck_dense_vx.csv`
- 新可信 CPG-only 基线：
  `logs/mujoco_sim2sim/eval_cpg_only_friction110_scale045_driftcheck_dense_vx.csv`
- 旧摩擦对照：
  `logs/mujoco_sim2sim/eval_model_1848_conservative01_friction097_scale045_res03_driftcheck_dense_vx.csv`

## 当前结论

MuJoCo sim2sim 已经接入并可重复评估，但当前不能判定通过。旧的较好速度主要受零动作滑移污染；修正接触摩擦后，模型稳定站住了，但 CPG 和 residual policy 都没有产生足够前进速度。

下一步应先修 MuJoCo 侧简化模型和开环 CPG 基线，重点包括：

1. 校准足端接触模型：脚底半径、接触几何、摩擦、滚动阻尼。
2. 重新设计 CPG 足端轨迹：增加真实抬腿高度、检查支撑相/摆动相、让脚尖在机身 x 方向形成有效步幅。
3. 确认 12 个关节在 MuJoCo、Isaac、真机舵机 ID 中的方向一致。
4. 等 MuJoCo CPG-only 能稳定产生随 `vx_cmd` 增大的前进速度后，再训练 residual policy。

真机部署仍然保持原限制：最多在 RK3588 上打印 residual，不下发给舵机。
