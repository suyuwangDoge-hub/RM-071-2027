# sp_25-main-3-03（I / i-aimbot）与开源 sp_vision_25 的差异

> 基线：同济 SuperPower 开源仓库 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)（main 分支）。
> 本目录对应最新小电脑：`sp_25-main-3-03`（x86，主机名 i，远端 `/home/i/aimbot/sp_25-main-3-02`）。
> 血缘：开源 sp_vision_25 → sp_vision_25-main-3（舵轮）→ sp_25-main-3-02（上科大）→ 本版。
> 本版 = 上科大版 + 纯识别模式 / 启动参数冻结 / 逐帧日志 / 分段录像 / 统计报告 / 相机帧号诊断 / 异步缓冲生命周期修复。

## 差异总览

| 统计 | 数量 |
|---|---|
| 与开源完全相同的文件 | 113 |
| 本版新增文件 | 11 |
| 与开源内容不同的文件 | 53 |

## 新增文件（开源没有）

| 文件 | 用途 |
|---|---|
| `io/damiao_usbcan.cpp/.hpp`、`configs/camera_test.yaml`、`configs/intrinsics.yaml`、`tests/capture_chessboard_test.cpp`、`tests/communication_monitor_test.cpp`、`tests/intrinsics_test.cpp` | 与舵轮/上科大版相同（达妙 CAN、相机/内参测试、通信监控） |
| `tests/recognition_async_test.cpp` | 异步推理输入像素生命周期测试 |
| `tests/recognition_diagnostics_test.cpp` | 识别诊断（候选/淘汰原因/计数）测试 |
| `tests/recognition_recorder_test.cpp` | 录像/逐帧记录边界与排空测试 |
| `io/cboard.cpp.bak_distance_overflow_20261101_005505` | 距离溢出修复前的源码备份（留证） |

## 与开源的差异（继承前两版 + 本版新增）

### 本版相对上科大版新增/修改（22 文件差异 + 4 新增）
| 类别 | 文件 | 改动与用途 |
|---|---|---|
| 纯识别模式 | `src/mt_auto_aim_debug.cpp`、`configs/standard4.yaml` | 新增 `recognition_only` 同步识别流程（不构造 CBoard/命令线程），CLI 支持 --video/--frames/--headless/--record-mode；默认配置改 standard4 |
| 录像与复盘 | `tools/recorder.cpp/.hpp`、`tools/thread_safe_queue.hpp` | 有界队列+后台写线程、分段 MJPG 录像、磁盘空间检查、图像质量统计、status.json、排空/异常标记 |
| 相机诊断 | `io/camera.cpp/.hpp`、`io/hikrobot/hikrobot.cpp/.hpp` | 带超时取图 `read_for()`、逐帧元数据（帧号/设备时间戳/host 时间戳）、SDK 曝光/增益/自动模式回读、队列丢弃计数 |
| 检测诊断 | `tasks/auto_aim/multithread/mt_detector.cpp/.hpp`、`yolo.cpp/.hpp`、`yolos/yolov5.cpp/.hpp` | 逐帧耗时统计、候选级诊断（score/bbox/corners/淘汰原因）、NMS 计数；修复异步推理借用输入像素的生命周期问题 |
| 开火安全 | `src/standard.cpp` | `command.shoot` 从强制 true 改为 `control && shooter.shoot(...)` 判定（发射机构下电时不再发开火帧） |
| 通信修复 | `io/cboard.cpp` | yaw/pitch 越界仍丢弃；`horizon_distance` 单独 clamp 到 int16 Q4 范围，不再因远距离丢整帧命令 |
| 标定采集 | `calibration/capture.cpp` | 棋盘角点改回圆点阵（与本车标定板一致） |
| 构建 | `CMakeLists.txt` | 新增 3 个识别测试目标 |
| 文档 | `readme.md` | standard4 纯识别记录完整说明（输出文件语义、已知限制、离线自检） |

> 注意：`tasks/auto_aim/target.cpp` 曾有一处误改（`angle_error` 写成 `auto 6`、多出 `#这啥` 注释），本仓库已修复为与上科大版一致，并已在 x86 环境重新编译验证（auto_aim 库 Built target 成功）。

## 注意
- `configs/standard3.yaml` 为本车标定（内参重投影误差 0.0818px、pitch_offset 3.7、exposure 3ms、decision_speed 3 等），不可互拷到其它车。
- `standard4.yaml` 的 `recognition_only: true`、`auto_fire: false`、`can_tx_enabled: false` 为比赛“只识别”模式预设。
- 演示视频（assets/demo）未上传，离线 auto_aim_test 需自备 demo.avi/demo.txt。
