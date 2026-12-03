# Auto_debug（虚拟机调试线）与开源 sp_vision_25 的差异

> 基线：同济 SuperPower 开源仓库 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)（main 分支）。
> 本目录为「相机 + YOLO 联合自动寻参」调试分支：VM（VMware Ubuntu 22.04 x86，192.168.89.128，`~/Debug/Auto_debug`）与 Windows 源码 `D:\RM\debug\Auto_debug` 同源。
> 血缘：开源 sp_vision_25 同根（不是从小电脑主线 fork 的后续版本），叠加自动寻参入口与实验工具。

## 差异总览

| 统计 | 数量 |
|---|---|
| 与开源完全相同的文件 | 105 |
| 本版新增文件 | 26 |
| 与开源内容不同的文件 | 61 |

## 新增文件（26 个）

### 自动寻参核心
| 文件 | 用途 |
|---|---|
| `src/auto_debug.cpp` | 自动寻参主入口（批量扫描曝光/增益/阈值等参数，记录结果包） |
| `tests/camera_probe.cpp` | 相机单次枚举/取帧探针（隔离 SDK 问题） |
| `configs/auto_*.yaml`（auto_tuning、auto_grid、auto_probe/2/3、auto_roi_probe、auto_smoke、auto_resume、auto_broad_test、calib_variants_20261123 等 11 份） | 各寻参实验的参数网格与断点续跑配置 |

### 会话录制（给 AutoAimWorkbench 消费）
| 文件 | 用途 |
|---|---|
| `tools/session_recorder.cpp/.hpp`、`tests/session_recorder_test.cpp` | 录制 Session 数据包（识别/跟踪/下位机数据），供 Windows 工作台导入 |
| `SESSION_RECORDING.md` | 会话录制说明 |

### 其余新增（与主线相同部分）
- `io/damiao_usbcan.*`、`configs/camera_test.yaml`、`configs/intrinsics.yaml`、`tests/capture_chessboard_test.cpp`、`tests/communication_monitor_test.cpp`、`tests/intrinsics_test.cpp`、`tests/recognition_*_test.cpp` ×3。

## 与开源的差异（按类别）

### 自动寻参 / 实验
- 新增 `auto_debug` 入口：按 YAML 网格批量跑「相机参数 → YOLO 检测 → 传统修角 → 记录」，输出 AutoTuning 数据包（auto_runs）。
- `configs/auto_*.yaml`：每组实验一个配置，支持断点续跑与广播测试。
- `tasks/auto_aim/armor.cpp`、`detector.cpp`、`solver.cpp/.hpp` 等：为寻参加入测量输出与诊断（传统修角路径的 imshow 已注释以支持无头运行）。

### 通信 / 相机 / 识别 / 工具（与主线各版同方向的差异）
- 达妙 USB-CAN + SocketCAN、Plotter UDP/Influx、海康相机修复与诊断、各兵种入口适配。
- `tools/extended_kalman_filter.*`：与主线一致的 EKF 改进。
- `tasks/auto_aim/yolos/yolo11.hpp`、`yolov8.hpp`：yolo11/yolov8 后处理支持。

### 文档
- `AUTO_DEBUG.md`：寻参工作流（相机 + YOLO 联合寻参步骤与已知限制）。
- `TRACKER_PARAMS.md`：tracker 参数说明。
- `readme.md`：同济开源 readme 基础上补充本分支说明。

## 注意
- 本分支的 `target.cpp` 等核心与主线同代（含 TargetNoise），但并非主线某一版的直接快照；与主线的逐文件关系见仓库根目录 `版本差异详解.md`。
- 实验数据（auto_runs、records、calib_20261123）未上传，可在 VM `~/Debug/Auto_debug` 取得。
- VM 编译环境：OpenVINO 2026.2.0（`/usr/lib/cmake/openvino2026.2.0`，本分支 CMakeLists 用 `if(NOT OpenVINO_DIR)` 兜底，可移植性优于主线硬编码路径）。
