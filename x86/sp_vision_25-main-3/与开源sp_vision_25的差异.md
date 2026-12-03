# sp_vision_25-main-3（舵轮 rm-071）与开源 sp_vision_25 的差异

> 基线：同济 SuperPower 开源仓库 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)（main 分支）。
> 本目录对应最早实机版本：`sp_vision_25-main-3`（x86 NUC，rm-071，远端 `/home/rm-071/Wangsuyu/sp_vision_25-main-3`）。
> 比较方式：归一化换行后 SHA-256，范围=业务源码/配置/主 CMake（排除 SDK 头/库、第三方算法库、构建产物、日志、录像）。

## 差异总览

| 统计 | 数量 |
|---|---|
| 与开源完全相同的文件 | 133 |
| 本版新增文件 | 7 |
| 与开源内容不同的文件 | 33 |

## 新增文件（开源没有）

| 文件 | 用途 |
|---|---|
| `io/damiao_usbcan.cpp/.hpp` | 达妙 DM USB-CAN 后端（接电控板，替代开源仅有的串口路径） |
| `configs/camera_test.yaml`、`configs/intrinsics.yaml` | 相机测试与内参标定配置 |
| `tests/capture_chessboard_test.cpp` | 棋盘格采集测试 |
| `tests/communication_monitor_test.cpp` | 通信（CAN）遥测/监控测试 |
| `tests/intrinsics_test.cpp` | 内参标定测试 |

## 主要差异（按类别）

### 通信 / 电控（相对开源改动最大）
- `io/cboard.cpp/.hpp`：按电控 0x100（四元数姿态）/0x101（弹速+模式）协议接收、0x0FF 控制帧打包发送、TX 开关与协议校验、逐帧统计。
- `io/socketcan.hpp`：新增 Linux SocketCAN 后端（开源仅达妙串口）。
- `io/damiao_usbcan.*`：达妙 USB-CAN 实现。
- `tools/plotter.cpp/.hpp`：遥测输出改为 UDP Influx Line Protocol（PlotJuggler 曲线），开源为本地 CSV/文件。

### 相机
- `io/hikrobot/hikrobot.cpp/.hpp`：海康 U3V 相机的取帧/线程/参数设置与修复（句柄初始化、采集生命周期）。
- `io/CMakeLists.txt`：amd64/arm64 架构分支、SDK 链接与 RPATH 处理。
- `tests/camera_test.cpp`、`tests/camera_thread_test.cpp`：相机取帧与多线程测试。

### 识别 / 自瞄
- `tasks/auto_aim/classifier.cpp`、`tasks/auto_aim/yolos/yolov5.cpp`：分类器与 YOLOv5 后处理调整（角点解析、置信度）。
- `configs/standard3.yaml`、`configs/standard4.yaml`、`configs/sentry.yaml`、`configs/mvs.yaml`、`configs/calibration.yaml`、`configs/ascento.yaml`：各兵种/模式参数化配置（开源为单一配置）。
- `src/standard.cpp`、`src/mt_standard.cpp`、`src/mt_auto_aim_debug.cpp`、`src/auto_buff_debug.cpp`、`src/uav*.cpp`、`src/sentry*.cpp`：各兵种入口适配新配置与 CBoard/Camera 组合。

### 工具 / 基础设施
- `CMakeLists.txt`：目标组织、依赖发现（OpenVINO 路径、Ceres）、测试目标。
- `tools/exiter.cpp`、`tools/thread_safe_queue.hpp`：退出处理与队列行为调整。

## 注意
- 本版 EKF 噪声等参数仍是代码内硬编码；这些在下一版（上科大 sp_25-main-3-02）被配置化。
- 模型文件（yolov5/8/11、tiny_resnet、best2-sim 共 10 个）与开源/其余各版一致，随 `assets/` 保留。
- 标定图像与演示视频（assets/demo、assets/calib_*）未随仓库上传，可在原设备 `/home/rm-071/Wangsuyu/sp_vision_25-main-3/assets` 取得。
