# mt_auto_aim_debug 原始视频与逐帧遥测（schema_version 1）

本文件说明 Ubuntu 端 `mt_auto_aim_debug` 生成的 Session 数据格式，供 Windows
离线工作台直接读取。录制只使用原始相机/视频帧，不包含 YOLO 框、角点、Tracker
状态或重投影图形；显示窗口中的绘制发生在一份独立 clone 上。

## 1. 目录结构

每次运行（`session_recording.enabled: true`）创建独立目录：

```text
records/
└── 2026-11-07_001/
    ├── raw_camera.avi          # MJPG AVI，原始分辨率；文件较大时按尺寸/分段拆分
    ├── frames.csv              # 每个已处理帧一行；视频索引映射
    ├── vision.jsonl            # 每个已处理帧的完整算法数据
    ├── events.jsonl            # 开始/结束/队列丢帧/视频或遥测错误
    ├── config_snapshot.yaml    # 本次实际构造算法时使用的 YAML 快照
    └── session_info.json       # 运行环境、模型/二进制哈希、计数、时钟锚点
```

目录名是本地日期 + 当日三位序号。若 `max_segment_frames > 0` 或图像尺寸改变，
视频会拆为 `raw_camera_01.avi`、`raw_camera_02.avi`……；每行的
`video_file`/`video_frame_index` 指明具体文件和该文件内的 0 基帧号。
`frames.csv` 和 `vision.jsonl` 中的 `schema_version` 均为 1。

## 2. 时钟与时间戳

所有数值时间戳单位是 **ns**，来源是 `std::chrono::steady_clock`（主机单调时钟），
不是 UTC 时间。`session_info.json` 的 `clock.wall_anchor_unix_ns` 与
`clock.wall_anchor_steady_ns` 是启动时成对的 wall/steady 锚点，可用
`wall = wall_anchor + (t_steady - steady_anchor)` 近似换算。

- `capture_timestamp_ns`：相机/视频帧交给视觉线程时的时间。海康路径是
  `MV_CC_GetImageBuffer` 返回后的主机接收时刻，不是曝光开始时刻；当前接口没有
  可对齐的曝光时间或设备时钟。视频源路径是 `cv::VideoCapture::read` 返回时刻。
- `process_timestamp_ns`：本帧 YOLO、Tracker、Aimer/CommandGener 等视觉处理完成
  后的主机时刻。`process_timestamp_ns - capture_timestamp_ns` 是端到端图像年龄，
  不是曝光延迟。
- `quaternion_time_ns`：`CBoard::imu_at(image_time - 1ms)` 的插值目标时刻。
  当前 `CBoard` 只返回插值四元数，不暴露前后 CAN 采样时刻；因此这是四元数的
  有效时刻，不是原始 CAN 报文时间。`quaternion_minus_image_ns` 固定为 -1000000。
- AVI 的标称 FPS 只决定播放速率，真实时间关系必须读 `frames.csv` 的
  `capture_timestamp_ns` 和 `video_frame_index`。

## 3. frames.csv

表头固定为：

```text
schema_version,frame_id,capture_timestamp_ns,process_timestamp_ns,video_file,
video_frame_index,record_status,width,height,detect_ok,armor_count,target_valid,
process_ms,source_kind,source_video_frame,source_video_time_s
```

- `frame_id`：视觉处理帧唯一编号。跟随路径沿用相机采集线程分配的采集序号；
  检测线程队列丢帧会留下编号空洞，这是有意的，不能把行号当 `frame_id`。
  未处理的采集帧不会伪造一行；`session_info.detector_stats.queue_dropped_frames`
  给出检测队列丢帧数，配合 `frame_id` 空洞可定位缺口。纯识别路径按处理序号递增。
- `video_frame_index`：该帧实际写入对应 AVI 的 0 基帧号；未写入时为空。
- `record_status`：
  - `recorded`：视频已写入；
  - `video_dropped`：视频队列满或图像为空，未写视频，但该行元数据仍保留；
  - `video_disabled`：本次运行关闭了原始视频；
  - `video_error`：编码/磁盘/写入失败，未写视频。
- `detect_ok`/`armor_count`：本帧最终检测输出的装甲板是否非空/数量（可为 0）。
- `target_valid`：Tracker 是否输出目标；纯识别模式恒为 0。
- `process_ms`：主循环本帧耗时，包含读取后的检测/跟踪/命令生成和录制提交；
  不含后台编码与磁盘写入。
- `source_kind`/`source_video_frame`/`source_video_time_s`：离线视频源的回放定位，
  相机源为空。

## 4. vision.jsonl

每行一个 JSON 对象，稳定字段名如下（缺失/不可取得写 `null`，不填假默认值）：

```json
{
  "schema_version": 1,
  "type": "vision_frame",
  "session_id": "2026-11-07_001",
  "frame_id": 123,
  "time_s": 4.1,
  "timestamps": {
    "capture_timestamp_ns": 0,
    "process_timestamp_ns": 0,
    "capture_time_source": "host_steady_after_camera_receipt",
    "process_time_source": "host_steady_after_vision_processing",
    "clock": "std::chrono::steady_clock",
    "unit": "ns",
    "camera_device_timestamp_raw": null,
    "camera_device_timestamp_unit": null,
    "sdk_host_timestamp_raw": null
  },
  "record": {
    "record_status": "recorded",
    "video_file": "raw_camera.avi",
    "video_frame_index": 0,
    "telemetry_written": true
  },
  "image": {"width": 1440, "height": 1080, "channels": 3,
            "encoding": "BGR8", "is_raw": true},
  "camera": {},
  "detector": {},
  "detections": [],
  "detection": {"detect_ok": false, "armor_count": 0},
  "pnp": null,
  "tracker": null,
  "imu": null,
  "control": null,
  "command_snapshot": null,
  "communication": null,
  "coordinate_frames": {},
  "timings_ms": {}
}
```

### 4.1 detections（每帧都写，空帧为 `[]`）

```json
{
  "detection_id": 0,
  "class_id": null,
  "class_id_note": "current YOLOv5 Armor constructor does not populate class_id",
  "name": "one", "color": "red", "type": "small",
  "yolo_score": 0.93,
  "corner_scores": null,
  "corners_xy": [[x0,y0],[x1,y1],[x2,y2],[x3,y3]],
  "bbox_xywh": [x,y,w,h],
  "bbox_definition": "axis_aligned_bounds_of_final_corners",
  "corner_score_available": false,
  "ratio": 2.1, "rectangular_error": 0.02
}
```

当前 YOLOv5 模型没有独立角点置信度，`corner_scores` 与
`corner_score_available` 如实为 `null`/`false`。`corners_xy` 是最终保留角点
（含传统方法修正后的坐标）。当前 YOLOv5 `Armor` 构造函数不填充
`class_id`，因此该字段写 `null`，不读取未初始化值；`name` 已表示装甲板编号。

### 4.2 pnp

跟随路径的 `pnp` 对象包含：

- `detection`：本帧用于原有调试的“最左侧检测”的 PnP 结果（`solvePnP IPPE`+
  yaw 优化，属于原有调用，不额外跑一次检测）。字段：
  `xyz_in_camera_m`、`xyz_in_gimbal_m`、`xyz_in_world_m`、
  `ypr_in_gimbal_rad`、`ypr_in_world_rad`、`yaw_raw_rad`、
  `ypd_in_world_rad_rad_m`、`reprojected_corners_xy`、
  `reprojection_error_px_mean`。
- `target`：当前 Tracker 目标 EKF 中心的世界/相机坐标、速度、yaw/yaw_rate、
  r/l/h、模型四块装甲板 xyza 和重投影像素角点；`reprojection_error_px_mean`
  是用“最近模型角点集 vs 检测角点集”计算并明确标注为非 Tracker 内部匹配。
- `coordinate_frames`：相机/云台/世界坐标系和单位说明。

纯识别路径 `pnp` 为 `null`。

### 4.3 tracker / EKF

`tracker` 复用原 PlotJuggler 字段（`x/vx/.../residual_*/nis/...`），并增加：

- `state`：`lost`/`detecting`/`tracking`/`temp_lost`/`switching`
- `target_valid`、`target_count`
- `target`：名称/类型/`last_id`/`jumped`/`isinit`/状态年龄/中心与速度/
  yaw/r/l/h/模型板 xyza/重投影误差
- `ekf`：`state_order`、11 维 `x`、`P_diag`（11 维对角）、残差、`nis`、
  `nis_fail`、`nees`（内部一致性值，不是真值 NEES）、`recent_nis_failures`、
  `recent_nis_window`。为控制体积只记录协方差对角，未记录完整 11×11 P。

无目标时 `tracker` 仍存在，`target`/`ekf` 缺失，`target_valid=false`。

### 4.4 imu

```json
{
  "quaternion_wxyz": [w,x,y,z],
  "quaternion_norm": 1.0,
  "quaternion_time_ns": 0,
  "image_timestamp_ns": 0,
  "quaternion_minus_image_ns": -1000000,
  "quaternion_time_source": "...",
  "gimbal_yaw_rad": 0, "gimbal_pitch_rad": 0, "gimbal_roll_rad": 0,
  "feedback_valid": true,
  "valid": true,
  "bullet_speed_mps": 15.0,
  "bullet_speed_valid": true,
  "mode": "auto_aim", "shoot_mode": "left_shoot",
  "ft_angle_rad": 0
}
```

`gimbal_*` 是 `Solver::R_gimbal2world()` 反解出的云台世界姿态角，不是 CBoard
原始 yaw/pitch；原始反馈在 `communication`/PlotJuggler 中。弹速是 CBoard 原始
反馈；Aimer 内部的低弹速回退逻辑没有改写该记录值。

### 4.5 control / command_snapshot

记录原有 `CommandGener::latest_debug()` 快照：生成时间、图像时间、`has_target`、
`control`、`shoot`、`yaw_rad`、`pitch_rad`、Aimer 状态、瞄点有效性、目标名。
这仅是主机命令快照，不代表电控执行或实际出弹。

## 5. events.jsonl

每行一个事件：`session_start`、`video_open`、`video_queue_drop`、
`telemetry_queue_drop`、`video_error`、`telemetry_error`、`video_close`、
`session_finish`。字段包含 `schema_version`、`type`、`session_id`、`event`、
`severity`、`timestamp_ns`、`wall_unix_ns`、`frame_id`、`details`。
队列丢帧事件按累计/新增计数写出，避免每丢一帧产生大量磁盘 I/O。

## 6. session_info.json

包含 `schema_version`、`session_id`、目录、开始/结束 wall+steady 锚点、
`recording.options`、`recording.counters`、`recording.video_files`、
`recording.video_bytes`、`recording.complete`、`run` 元数据（入口、命令行、
环境、OpenCV 版本、二进制/模型哈希、git 提交、有效覆盖项）和
`processing_latency_ms`（mean/p50/p95/p99/min/max）。`complete=false` 表示有
队列丢帧、视频/遥测错误、异常结束或非 normal 状态。

## 7. 视频帧关联规则（Windows 读取）

1. 读 `frames.csv`，以 `frame_id` 建索引；
2. 若需要视频帧 N，按行中的 `video_file` + `video_frame_index` 打开对应 AVI；
3. `vision.jsonl` 以相同 `frame_id` 关联，`record.video_frame_index` 与 CSV 应一致；
4. 没有 `video_frame_index` 的帧是未写入视频的帧（队列满/错误/关闭视频），
   不是“视频第 N 帧”；不要用行号或 `frame_id` 当视频帧号；
5. 视频帧号在每个 AVI 文件内独立从 0 开始；不同文件不能直接比较帧号；
6. AVI 标称 FPS 只用于播放，真实时间读 `capture_timestamp_ns`。

## 8. 丢帧与异常规则

- 视频队列满：该帧不写视频，`video_dropped+1`，`frames.csv`/`vision.jsonl`
  仍写一行，`record_status=video_dropped`，`video_frame_index=null`；
- 遥测队列满：该帧不写 CSV/JSONL，同时不提交视频，`telemetry_dropped+1`，
  `video_dropped+1`。这是为了保证“每个已写视频帧一定有 CSV/JSONL 索引”；
- 视频编码/磁盘失败：停止视频，后续行 `video_error`，遥测继续；
- 遥测写入失败：停止 CSV/JSONL，视频可继续；若失败发生在视频写入之后，
  可能出现“视频有帧但无遥测”的孤儿帧，`session_info` 的
  `video_orphan_frames` 给出数量；
- 正常退出会排空两个队列并 flush/close；强制 kill 可能丢失最后未 flush 的数据，
  用 `check_session.py` 检查尾部截断和计数不一致；
- 录制初始化失败只禁用录制并记录日志，不终止自瞄主流程。

## 9. 运行与检查

```bash
# 跟随自瞄（需要相机与 CBoard；标准3）
./build/mt_auto_aim_debug configs/standard3.yaml

# 纯识别（无电控；标准4，可接离线视频）
./build/mt_auto_aim_debug configs/standard4.yaml --headless=true
./build/mt_auto_aim_debug configs/standard4.yaml --recognition-only=true \
  --video=/absolute/path/input.avi --frames=300 --headless=true

# 检查一次 Session
python3 tools/check_session.py records/2026-11-07_001 --decode
```

关闭录制：`session_recording.enabled: false`，或临时 `--record-mode=off`。
仅遥测：`--record-mode=log`；仅视频不是独立选项，可设
`record_telemetry: false`（仍写 frames.csv 映射）。

## 10. 当前明确未记录/不可得的字段

- 相机曝光开始时刻、设备时钟与主机 steady 的对齐；
- 每角点独立置信度（模型不提供）；
- 完整 11×11 EKF 协方差（只存对角）；
- 真值 NEES（无标注/真值）；
- 原始 CAN 报文、底层 CBoard 协议字段、电控执行确认/实际出弹；
- 云台实际角速度（CBoard 现状不提供）。

`frames.csv` 和 `vision.jsonl` 都是逐行 JSON/CSV，Windows Python 可直接用
`csv.DictReader` 与 `json.loads` 读取；不需要 ROS2、数据库或额外服务。
