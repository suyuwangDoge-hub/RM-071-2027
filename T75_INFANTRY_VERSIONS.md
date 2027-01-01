# T75 步兵（Infantry）旧版 / 新版说明

本仓库新增的两条分支都是 **T75 步兵（Infantry）** 的代码，不是哨兵代码：

| 分支 | 定位 | aimer 版本 |
|---|---|---|
| `infantry-old` | T75 步兵旧版 | 旧版 aimer（`lock_id_`） |
| `infantry-new` | T75 步兵新版 | 新版 aimer（`ArmorLock` + 5° 切换余量） |

这两条分支是独立的 T75 步兵代码快照，不修改当前 `26_aimbot` 的 `main` / `v2` 分支。  
两条分支使用同一份 T75 代码基线，除 `tasks/auto_aim/aimer.cpp`、`tasks/auto_aim/aimer.hpp`、本说明和分支标记外，代码与配置相同。

## 新版与旧版 aimer 的差别

新版只修改了：

```text
tasks/auto_aim/aimer.cpp
tasks/auto_aim/aimer.hpp
```

主要变化：

1. 旧版用整数 `lock_id_` 记录锁定的装甲板。
2. 新版改为 `std::optional<ArmorLock>`，记录目标 `name`、`armor_type` 和装甲板 `id`。
3. 目标为空、`target.jumped == false`、目标 name/type 变化时清除锁定。
4. 初始瞄准和每次弹道迭代都传 `selected_id`，但只记录最后一次迭代的选板结果。
5. 普通目标仍限定在与车体正对方向 ±60° 内；旧锁定板如果仍可射击，且与最佳板的偏差不超过 5°，保留旧板，否则切换。
6. 小陀螺的 `coming_angle` / `leaving_angle` 和前哨站 70°/30° 逻辑沿用旧版。
7. 没有修改 `yaw_offset` / `pitch_offset`、Tracker、Shooter、弹道或延迟补偿。

详细文档见：

```text
T75_NEW_AIMER_AND_TUNING_20261231.md
```

## 最终调参记录

旧版最后确认值（旧版 aimer 运行期间）：

```text
Yaw  : +1.1°
Pitch: -6.35°
```

新版最后确认的 live 值：

```text
Yaw  : +0.35°
Pitch: -8.4°
```

其它测试参数：

```text
first_tolerance : 1.5°
second_tolerance: 1.0°
fire_interval_ms: 70
fire_hold_ms    : 20
auto_fire       : true
device          : AX650
record_mode     : off
```

注意：新版最后的 live 值没有写入源码和 YAML，静态配置仍是 `Yaw 1.1 / Pitch -6.35`。上下电后不会自动保留 `Yaw 0.35 / Pitch -8.4`；这解释了下一次上电后需要重新调 offset。若保存同一组 offset 后上下电仍变化，还需要单独排查 IMU/云台/机械零点，而不是继续改 aimer。

## 矩阵与标定

当前活动标定为 `parameter3 / 果冻步兵`：

```text
camera_matrix:
[1760.0651193533101, 0, 717.9099462309913,
 0, 1760.2292980066165, 483.3668991689061,
 0, 0, 1]

distort_coeffs:
[-0.06383436493367246, 0.1651490016618241,
 -0.001256754982034768, -0.0003989074425129754, 0]

R_gimbal2imubody:
[0, -1, 0, 1, 0, 0, 0, 0, 1]

R_camera2gimbal:
[-0.006264288482926705, 0.01226516966239418, 0.9999051576539424,
 -0.9999424057604943, 0.008637261257802287, -0.006370469361000422,
 -0.008714576967222724, -0.9998874753346584, 0.012210356963053837]

t_camera2gimbal:
[0.12457197658804454, -0.0880225877488816, 0.02699986295323761]
```

重投影误差：`0.1061px`  
角度注记：`yaw0.37 pitch0.70 roll0.50 degree`  
枪口平移仍为 `[0,0,0]`，尚未完成机械标定。

本记录中的矩阵/标定工作是在 w 的代码下进行的。

## 分支使用

- `infantry-old`：旧版 T75 步兵代码，旧 aimer。
- `infantry-new`：新版 T75 步兵代码，新 aimer。
- 两条分支都不修改 `26_aimbot` 的 `main` 和 `v2` 分支。
- 分支代码来自 AX650 工程 `/root/27/071_vision_27-x86-c2T75_latest_20261230`；旧版 aimer 来自 `/root/27/aimer_backup_20261230_2120_pJB6jU`。
