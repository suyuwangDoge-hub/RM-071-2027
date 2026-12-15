# 071_vision_27-x86-c2 与开源 sp_vision_25 的差异

> 基线：同济 SuperPower 开源仓库 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)（main 分支）。
> 本版血缘：开源 sp_vision_25 → sp_vision_25-main-3（舵轮）→ sp_25-main-3-02（上科大）→ sp_25-main-3-03（I）→ 071_vision_27-x86-01 → 本版（NUC i 实验）。
> 下方 113/15/53 的“相对开源”统计继承自 `071_vision_27-x86-01` 的历史文档，尚未对 C2 重新计算；不能视为本目录当前总数。

## PHASE1 增量（相对 071_vision_27-x86-01）

业务源码改动 17 个文件：`io/camera.*`、`io/hikrobot/hikrobot.*`、`tools/thread_safe_queue.hpp` 实现容量 1 丢旧帧和采集/队列时间计数；`tasks/auto_aim/multithread/mt_detector.*` 与 `tasks/auto_aim/yolo.*` 实现最新 pending、独占请求、异步输入所有权和完成顺序；`src/mt_auto_aim_debug.cpp`、`tools/exiter.*`、`tools/recorder.cpp`、`tools/session_recorder.cpp` 补齐时间戳、停止清理和 Session 记录；`tasks/auto_aim/tracker.*` 增加可关闭 100ms 强制 lost 的实验开关；`tests/recognition_async_test.cpp` 覆盖替换、异常及停止竞争。

`run_phase1.sh` 固定纯识别、无头、关闭 dt 强制重置和 `--infer-requests=2`。C1/C2 业务源码相同；模型、YOLO 阈值、PnP 和 EKF 数学参数未改。具体命令与验收边界见 [PHASE1_EXPERIMENT.md](PHASE1_EXPERIMENT.md)。

## 历史差异总览（071_vision_27-x86-01 相对开源）

| 统计 | 数量 |
|---|---|
| 与开源完全相同的文件 | 113 |
| 本版新增文件 | 15 |
| 与开源内容不同的文件 | 53 |

## 新增文件（开源没有）

| 文件 | 用途 |
|---|---|
| `io/damiao_usbcan.cpp/.hpp`、`configs/camera_test.yaml`、`configs/intrinsics.yaml`、`tests/capture_chessboard_test.cpp`、`tests/communication_monitor_test.cpp`、`tests/intrinsics_test.cpp` | 与主线各版相同（达妙 USB-CAN、相机/内参测试、通信监控） |
| `tests/recognition_*.cpp` ×3、`io/cboard.cpp.bak_*` | 与 I 版相同（识别测试、距离溢出修复留证） |
| `tools/session_recorder.{hpp,cpp}` | 会话录制组件（本版 standard 全量记录的核心，来自 debug 线复用） |
| `tools/check_session.py`、`tools/session_to_package.py` | Session 校验与工作台包导出 |
| `版本说明.md` | 版本脉络说明 |

## 与开源的差异（按类别）

### 1. 电控通信（开源基本没有，最大差异）
- `io/damiao_usbcan.*` + `io/socketcan.hpp`：达妙 USB-CAN / SocketCAN 双后端。
- `io/cboard.*`：0x100（四元数姿态）/0x101（弹速+模式）接收、0x0FF 控制帧发送、TX 开关与协议校验、`horizon_distance` 越界单独 clamp（不连 yaw/pitch 一起丢）。
- 遥测改 UDP Influx（PlotJuggler）→ 本版 standard 进一步改为**全量落盘到 Session 并导出工作台包**，不再依赖 PlotJuggler。

### 2. 相机工程化
- `io/hikrobot/hikrobot.*`：可靠采集线程、句柄/生命周期修复、带超时取图 `read_for()`、逐帧元数据（帧号/设备时间戳）、曝光/增益回读、队列丢弃计数。

### 3. 算法细节
- 参数安全：`solver` 外参 9/9/3、内参 9/5 校验；`aimer`/`tracker` 参数有限值校验。
- EKF 噪声配置化（YAML `ekf_*_var`）。
- **2027 几何（本版新增）**：所有编号机器人统一 **4 块小装甲板**（大板类一律按小板处理，复用 4 小板识别/跟踪路径）；`l`(半径差)/`h`(高度差) 固定为 0，半径 `r` 仍估计。前哨站/基地保持原几何。
- Aimer 弹速回退（<14 m/s 或非有限 → 23 m/s）、选板状态机、高速分支；`standard` 开火改回 `control && shooter.shoot(...)` 判定（下电不发开火）。

### 4. 工程能力（本版核心）
- **`standard` 无 debug 完整流程 + 全量记录 + 工作台包**：每帧记录时间、上位机发送命令、Tracker/Aimer 中间量、下位机反馈、各步耗时；退出自动产出 `auto_runs/AutoTuning_<id>.zip` 供 AutoAimWorkbench 导入（复用 debug 线 session 管线）。
- 纯识别模式（`standard4.yaml`，继承自 I 版）。

### 5. 入口与配置
- 13+ 兵种入口（standard/mt_standard/sentry×4/uav×2/auto_buff…）接 CBoard+Camera。
- 配置拆分 standard3/4、sentry、mvs、calibration、demo 等 + 中文注释；standard3.yaml 含 `session_recording` 块。
- ROS2 目标按环境自动跳过。

### 6. 测试体系
- recognition/async/recorder 测试、communication_monitor_test、离线 auto_aim_test 覆盖统计。

## 注意
- 模型文件（yolov5/8/11、tiny_resnet、best2-sim 等 10 个）与开源及主线各版一致，未换权重。
- 标定图像与演示视频未上传，可在原设备取得。
