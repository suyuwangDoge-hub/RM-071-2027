# T75 新版 aimer 差异与最终调参记录

记录日期：2026-12-31  
仓库：`suyuwangDoge-hub/RM-071-2027`  
分支/基线：`main`（记录时远端 HEAD `9691b53`）  
运行机器：AX650 小电脑（192.168.43.54）  
工程目录：`/root/27/071_vision_27-x86-c2T75_latest_20261230`

> 本记录只新增说明文档，不修改仓库主程序。  
> 本记录中的矩阵/标定工作是在 w 的代码下进行的。

## 1. 版本定位

| 项目 | 旧版 aimer | 新版 aimer |
|---|---|---|
| 源码备份 | `/root/27/aimer_backup_20261230_2120_pJB6jU/aimer.cpp`、`aimer.hpp` | `tasks/auto_aim/aimer.cpp`、`aimer.hpp` |
| 源码时间 | 2026-12-30 03:22 | 2026-12-30 21:22 |
| 旧可执行文件 | `/root/27/aimer_backup_20261230_2120_pJB6jU/mt_auto_aim_debug`（21:08 构建） | `build/mt_auto_aim_debug`（21:32 构建） |
| 旧版最后一次进程 | PID 133651，`--headless configs/standard4_T75_ax.yaml` | — |
| 新版实机进程 | — | PID 2740，`--headless configs/standard4_T75_ax.yaml` |
| 旧版最后确认日志 | `logs/2026-12-30_21-08-46.log` | — |
| 新版最后确认日志 | — | `logs/2026-12-30_23-35-58.log` |

旧版备份目录中的 `mt_auto_aim_debug` 为 21:08 构建；新版 `build/mt_auto_aim_debug` 为 21:32 构建。

本记录聚焦本次 aimer 修改；AX650 推理、配置与现场标定是运行环境的既有内容，不在这次 aimer.cpp/hpp 的文件差异中。

## 2. 新版与旧版 aimer 的差异

新版相对旧版只修改了两个文件：

```text
tasks/auto_aim/aimer.cpp
tasks/auto_aim/aimer.hpp
```

### 2.1 `aimer.hpp`

旧版：

```cpp
double lock_id_ = -1;
```

新版：

```cpp
struct ArmorLock
{
  ArmorName name;
  ArmorType type;
  int id;
};
std::optional<ArmorLock> lock_;
```

同时把选板函数从：

```cpp
AimPoint choose_aim_point(const Target & target);
```

改为：

```cpp
AimPoint choose_aim_point(const Target & target, int & selected_id) const;
```

### 2.2 `aimer.cpp`

新版相对旧版的主要变化：

1. **锁定状态增加目标身份**
   - 旧版只记录一个整数 `lock_id_`。
   - 新版记录目标 `name`、`armor_type` 和装甲板 `id`。
   - 目标丢失、`target.jumped == false`、目标 `name` 或 `armor_type` 改变时，清除锁定。

2. **选择结果在算完后再保存**
   - 初始瞄准点和每次弹道迭代都调用 `choose_aim_point(..., selected_id)`。
   - 不会在处理初选时提前把锁定板写死。
   - 最终只记录最后一次迭代选出的普通目标装甲板。

3. **普通目标增加 5° 切换余量**
   - 候选装甲板仍要求与目标中心方向的偏角不超过 `60°`。
   - 先找出当前预测时刻误差最小的板。
   - 如果旧锁定板仍在候选范围内，并且旧板误差不超过最佳板误差加 `5°`，继续保留旧板；否则立即切换到新的最佳板。
   - `5°` 是代码中硬编码的 `switch_margin`，当前没有单独的 YAML 参数。

4. **小陀螺与前哨站逻辑保持**
   - 小陀螺仍按 `coming_angle` / `leaving_angle` 选板。
   - 普通目标当前配置为 `60° / 20°`。
   - 前哨站固定使用 `70° / 30°`。

5. **未修改的模块**
   - 没有修改 `yaw_offset` / `pitch_offset` 的读取和应用。
   - 没有修改弹道解算、延迟补偿、Target EKF、Tracker 或 Shooter。
   - 新版 aimer 的作用是减少快速转动/换板时来回切板，不是修改固定偏置角。

## 3. 旧版与新版最后一次调参结果

### 3.1 旧版最后一次确认值

```text
Yaw  : +1.1°
Pitch: -6.35°
```

来源：旧版 PID 133651，日志 `logs/2026-12-30_21-08-46.log`：

```text
applied yaw_offset_deg=1.1000 pitch_offset_deg=-6.3500
```

### 3.2 新版最后确认的 live 值

```text
Yaw  : +0.35°
Pitch: -8.4°
```

来源：新版 PID 2740，日志 `logs/2026-12-30_23-35-58.log`：

```text
applied yaw_offset_deg=0.3500 pitch_offset_deg=-8.4000
```

### 3.3 当前静态保存值

截至本记录，源码、`standard4_T75_ax.yaml`、`standard4_T75_norec.yaml`、`standard4_T75.yaml` 和 `parameter3 / 果冻步兵` 预设中保存的仍是：

```text
Yaw  : 1.1
Pitch: -6.35
```

源码中的硬编码仍为：

```cpp
aimer->set_offsets_deg(1.1, -6.35);
```

注意：新版最后实测的 `Yaw +0.35° / Pitch -8.4°` 当时是通过 live offset 生效，没有写入源码和 YAML。上下电后会回到静态的 `Yaw 1.1 / Pitch -6.35`；这说明“每次上下电后需要重新调偏置”的直接原因是 live 值未持久化，不能据此判断每次上电硬件零点都发生了变化。

### 3.4 其它测试参数

```text
first_tolerance       : 1.5°
second_tolerance      : 1.0°
judge_distance        : 2 m
auto_fire             : true
fire_interval_ms      : 70
fire_hold_ms          : 20
high_speed_delay_time : 0.015 s
low_speed_delay_time  : 0.015 s
decision_speed        : 8 rad/s
device                : AX650
record_mode           : off
infer_request_count   : 2
```

EKF：

```text
ekf_p0_diag:
[0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.05, 4.0, 0.0004, 0.0001, 0.0001]

ekf_linear_accel_var : 0.25
ekf_angular_accel_var: 4.0
```

## 4. 矩阵与标定

当前活动标定为：

```text
预设：parameter3 / 果冻步兵
记录：reprojection 0.1061px；angle_note yaw0.37 / pitch0.70 / roll0.50 degree
```

### 4.1 内参矩阵

```text
camera_matrix:
[1760.0651193533101, 0, 717.9099462309913,
 0, 1760.2292980066165, 483.3668991689061,
 0, 0, 1]
```

### 4.2 畸变参数

```text
distort_coeffs:
[-0.06383436493367246, 0.1651490016618241,
 -0.001256754982034768, -0.0003989074425129754, 0]
```

### 4.3 云台与 IMU 矩阵

```text
R_gimbal2imubody:
[0, -1, 0,
 1,  0, 0,
 0,  0, 1]
```

### 4.4 相机到手眼/云台矩阵

```text
R_camera2gimbal:
[-0.006264288482926705, 0.01226516966239418, 0.9999051576539424,
 -0.9999424057604943, 0.008637261257802287, -0.006370469361000422,
 -0.008714576967222724, -0.9998874753346584, 0.012210356963053837]

t_camera2gimbal:
[0.12457197658804454, -0.0880225877488816, 0.02699986295323761]
```

### 4.5 枪口位置

```text
muzzle_translation_gimbal: [0, 0, 0]
```

当前仍为未标定零值；这会限制不同距离/高度的弹道精度，不能只靠固定 pitch offset 解决。

## 5. 记录结论

1. 新版 aimer 只改装甲板锁定与切换稳定性，加入 `ArmorLock`、目标身份匹配、5° 滞后余量和最终选板结果保存；没有改动固定 yaw/pitch 偏置。
2. 旧版最后一次确认 offset 是 `Yaw +1.1° / Pitch -6.35°`。
3. 新版最后一次确认的 live offset 是 `Yaw +0.35° / Pitch -8.4°`。
4. 新版这次 live 值没有写入源码和 YAML，因此上下电后仍会回到 `Yaw 1.1 / Pitch -6.35`；这是上下电后需要重新调的直接原因。是否还存在机械/IMU 零点漂移，需要在保存相同 offset 后单独复测确认。
5. 当前矩阵/标定记录为 `parameter3 / 果冻步兵`；本记录中的矩阵部分是在 w 的代码下进行的。
6. 仓库主程序未因本记录改动；本记录为文档归档。
