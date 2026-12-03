# sp_25-main-3-02（上科大 AX650）与开源 sp_vision_25 的差异

> 基线：同济 SuperPower 开源仓库 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)（main 分支）。
> 本目录对应倒数第二台小电脑：`sp_25-main-3-02`（AX650，aarch64，远端 `/root/27/sp_vision_25-main-3`，本机快照名 sp_25-main-3-02）。
> 血缘：开源 sp_vision_25 → sp_vision_25-main → sp_vision_25-main-3（舵轮）→ 本版。本版 = 舵轮版 + 参数校验 / EKF 噪声配置化 / 空目标处理 / 调试快照。

## 差异总览

| 统计 | 数量 |
|---|---|
| 与开源完全相同的文件 | 121 |
| 本版新增文件 | 7 |
| 与开源内容不同的文件 | 45 |

## 新增文件（开源没有，与舵轮版相同）

| 文件 | 用途 |
|---|---|
| `io/damiao_usbcan.cpp/.hpp` | 达妙 DM USB-CAN 后端 |
| `configs/camera_test.yaml`、`configs/intrinsics.yaml` | 相机测试与内参标定配置 |
| `tests/capture_chessboard_test.cpp`、`tests/communication_monitor_test.cpp`、`tests/intrinsics_test.cpp` | 标定采集 / 通信监控 / 内参测试 |

## 与开源的差异（继承舵轮版的部分 + 本版新增）

### 继承舵轮版（通信/相机/识别/工具，同上版）
- 达妙 USB-CAN + SocketCAN 双后端、0x100/0x101 接收与 0x0FF 发送、Plotter UDP/Influx 遥测。
- 海康相机修复、amd64/arm64 双架构 SDK 与 RPATH。
- 各兵种入口与参数化配置（standard3/4、sentry、mvs、calibration、ascento）。

### 本版相对舵轮版新增的差异（14 个文件）
| 类别 | 文件 | 改动 |
|---|---|---|
| 参数安全 | `tasks/auto_aim/solver.cpp`、`aimer.cpp/.hpp`、`tracker.cpp/.hpp` | 外参 9/9/3、内参 9/5 元素个数与有限值校验；Aimer 角度/延迟校验；Tracker 帧计数校验 |
| EKF 配置化 | `tasks/auto_aim/target.cpp/.hpp`、`tracker.cpp/.hpp` | 过程/观测噪声从代码硬编码改为 `TargetNoise` + YAML 可调（ekf_linear/angular_accel_var、ekf_measure_*_var） |
| 调试快照 | `tasks/auto_aim/multithread/commandgener.cpp/.hpp`、`aimer.hpp` | `DebugSnapshot`/`AimDebug`：选板状态机、弹速回退、高速分支、预测/飞行时间、命令与图像时刻 IMU 对比 |
| 主入口调试 | `src/mt_auto_aim_debug.cpp` | 默认配置 sentry→standard3；检测计数/目标有效性/图像年龄等遥测；未来瞄点按时间门限显示 |
| 文档 | `readme.md` | 九步调参表、颜色/时间链说明 |
| 离线测试 | `tests/auto_aim_test.cpp` | headless 开关、无目标/弹速回退/切板/±π/弹道失败覆盖统计 |

## 注意
- 本版 EKF 噪声等已配置化；相对开源的 45 个差异文件里，约 14 个是本版新增的改进。
- `standard3.yaml` 内相机内参/外参、曝光、yaw_offset 等为该车实测标定值，与其它车不同，不可互拷。
- 标定图像与演示视频未随仓库上传，可在 AX650 `/root/27/sp_vision_25-main-3/assets` 取得。
