# Tracker / EKF 参数速查

本文对应 `tasks/auto_aim/tracker.cpp`、`tasks/auto_aim/target.cpp`、`tools/extended_kalman_filter.cpp` 读取的 14 个 YAML 键。默认值与旧版硬编码完全一致，不写这些键时行为不变。

## 1 噪声与初始化（8 个）

| 键 | 默认 | 建议范围 | 作用 | 生效 |
|---|---|---|---|---|
| `ekf_linear_accel_var` | 100 | 1 ~ 1000（对数） | 线性加速度方差；越大越跟手、越抖 | 重启 |
| `ekf_angular_accel_var` | 400 | 4 ~ 4000（对数） | 角加速度方差 | 重启 |
| `ekf_measure_yaw_pitch_var` | 4e-3 | 标定值 ×0.5 ~ ×2 | 方位/俯仰观测方差（rad²） | 重启 |
| `ekf_measure_distance_base_var` | 1 | 标定值 ×0.5 ~ ×2 | 距离观测方差基数（m²） | 重启 |
| `ekf_measure_angle_base_var` | 9e-2 | 标定值 ×0.5 ~ ×2 | 装甲旋转角观测方差 | 重启 |
| `ekf_outpost_linear_accel_var` | 10 | 本轮不动 | 前哨站线性加速度方差 | 重启 |
| `ekf_outpost_angular_accel_var` | 0.1 | 本轮不动 | 前哨站角加速度方差 | 重启 |
| `ekf_p0_scale` | 1.0 | 0.25 / 1 / 4 | P0 对角阵 {1,64,1,64,1,64,0.4,100,1,1,1} 的整体缩放，只影响新目标锁定瞬态 | 重启 |

## 2 一致性门限（3 个，本轮新增配置化）

| 键 | 默认 | 建议范围 | 作用 | 生效 |
|---|---|---|---|---|
| `nis_threshold` | 0.711 | 0.711 / 2 / 4 / 9.49 | 判定“这次更新异常”的门槛；4 维观测卡方 95% 分位 9.49 | 重启 |
| `nis_window` | 100 | 25 / 50 / 100 | 判定用的滑窗长度（帧） | 重启 |
| `bad_converge_ratio` | 0.4 | 0.2 / 0.4 / 0.6 | 窗口内失败比例超此值即判坏收敛、丢轨，容易误丢轨 | 重启 |

## 3 状态机（3 个）

| 键 | 默认 | 建议范围 | 作用 |
|---|---|---|---|
| `min_detect_count` | 2 | 1 / 2 / 3 | 连续检出几帧才进 tracking |
| `max_temp_lost_count` | 25 | 10 / 25 / 50 | 允许丢几帧不断轨 |
| `outpost_max_temp_lost_count` | 75 | 本轮不动 | 前哨站专用 |

## 4 校验规则

`Tracker` 构造时逐项检查，越界直接抛 `std::invalid_argument`，进程不会带病运行：

- `ekf_*_var`、`ekf_p0_scale`、`nis_threshold`：必须有限且 > 0；
- `nis_window`：整数且 ≥ 1；
- `bad_converge_ratio`：落在 (0, 1]；
- `min_detect_count` ≥ 1，`max_temp_lost_count` / `outpost_max_temp_lost_count` ≥ 0。

## 5 一次临时实验怎么改

1. 备份当前配置：`cp configs/standard3.yaml configs/standard3.yaml.bak`。
2. 只改需要的那几行；P0 只能改整体尺度，不能逐项改（11 维逐项扫代价过高）。
3. 重启对应程序（`mt_auto_aim_debug` / `standard` / `auto_debug`），配置在构造时读取一次。
4. 实验结束恢复备份，避免把调参值带到比赛配置里。

批量实验不要手改 YAML：搜索脚本每组参数写一个临时 YAML，`Tracker` 从临时文件读，详见 `tracker_寻参实验设计.md` 第 8 节。

## 6 与寻参阶段的对应

| 阶段 | 用到的键 |
|---|---|
| S1 / S2 | `ekf_linear_accel_var`、`ekf_angular_accel_var`（R 固定为标定值） |
| S3 | `ekf_p0_scale` |
| S4 | `min_detect_count`、`max_temp_lost_count` |
| S5 | `nis_threshold`、`nis_window`、`bad_converge_ratio` |
| S6 | 上述最优值交叉验证 |

## 7 已知注意点

- `nis_threshold = 0.711` 不是 χ²(4) 的标准分位（均值 4、95% 分位 9.49），是历史经验值；实测 NIS 均值只有 0.031，说明 R 相对真实观测噪声偏大。门限与 R 应一起标定，不要单独调门限。
- `ekf_p0_scale` 只影响新目标前几帧，稳态指标里看不出来，必须用“锁定时间 / 前 0.5 s 误差”评估。
- 四个新键在 `configs/standard3.yaml` 与 `configs/auto_yolo.yaml` 的 tracker 段；其他配置没写这些键时用默认值。
