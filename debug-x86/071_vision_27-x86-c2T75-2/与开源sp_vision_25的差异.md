# 071_vision_27-x86-c2T75-2（精准中心击打）与开源 sp_vision_25 的差异

> 基线：同济 SuperPower 开源仓库 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)（main 分支）。
> 本目录放在 `debug-x86/` 下，是一条独立可编译的 T75 实时调试分支；算法主体沿用 x86 主线。
> 旧版 `x86/071_vision_27-x86-c2` 与开源的详细逐文件差异见本目录
> `docs/upstream/与开源sp_vision_25的差异.md`。本文件只记相对那条 T75 实验线的最新状态。

## 血脉和定位

- 以 `x86/071_vision_27-x86-c2` 的 PHASE1 双请求识别为底，再合入 2026-12-25 的
  `phase1_round6` 机械几何 / CAN 通信 / 会话快照，以及 2026-12-26 的棋盘格、
  海康相机短时无帧容忍等修正，形成 `071_vision_27-x86-c2T75`。
- `configs/standard4_T75.yaml` 是 `mt_auto_aim_debug` 默认配置：T75 标定、1000 Hz/高帧率相机、
  YOLOv5、最多 2 个 OpenVINO 请求、会话录像和自动工作台 ZIP。
- 既可在 x86_64 Ubuntu 上编译，也可在 Jetson Orin NX（aarch64 Ubuntu 22.04）上编译；
  库按 `CMAKE_SYSTEM_PROCESSOR` 选择 `io/hikrobot/lib/{amd64,arm64}` 和
  `io/mindvision/lib/{amd64,arm64}`。

## 2026-12-30 C2T75-2：精准中心击打

- 本目录完整复制 `071_vision_27-x86-c2T75` 后新增，复用其检测、EKF、弹道、CAN 和录制链路。
- 新增 `precise_fire` 配置：高转速四装甲编号机保持车体中心瞄准，按预计命中时刻的装甲板位置
  决定开火；2027-01-01 起低转速、非四板、无目标或跟踪失效时保持姿态、不开火，不回退。
- 沿用现有 yaw/pitch 与 `shoot` 字段，不扩 CAN 协议；不新增每次击打的延迟线程。
- 2026-12-30 后续：目标约 0.5 转/秒，门槛按 0.39 转/秒设为
  `precise_fire.min_angular_speed: 2.45`（rad/s），`auto_fire` 改为 `true`；最终没有新增停火联锁或 `legacy_fire_fallback`，
  未进入中心模式时由原 Shooter 按 `auto_fire` 决定。EKF 平移/角速度 P0/Q 对齐哨兵3
  （`x/y/vx/vy/z/vz` 等平移中心仍有厘米级/厘米每秒级估计噪声；015 重放 x/y σ≈2.8/2.4 cm、
  vx/vy≈1.2/1.3 cm/s，不是数学常数）。该配置已同步到 i 并重启 T75（08:18:21，PID 29684）。
  新增几何单测和调试字段，详细说明见
  [docs/C2T75-2-精准中心击打.md](docs/C2T75-2-精准中心击打.md)。
- 2026-12-30 08:48 二次调参：`gimbal_tolerance_deg` 2.0→2.2、`fire_pulse_ms` 4→18 ms，
  并在 Session 的 `tracker.debug` 补齐 `precise_converged`、alignment/z/center age/hit latency
  及真实 command delta、gimbal yaw/pitch error 等诊断字段（不改变开火逻辑）。在 i 上直接
  重建并实测 019：3450 帧/64.45 s，`shoot=1` 118 帧，推断实际触发 108 次
  （0/1/2/3 号板都触发），约 1.68 次/秒。019 已导入工作台 **2-8-2**；017 仍在 2-8-1。
  物理弹着点/射频节流/命中率未验证。
- 2026-12-30 09:00 固定几何：017/019 中 `r/l/h` 同样受观测残差修正且 Q=0，019 在重新捕获时
  重置后又上漂；确认四装甲几何按 0.2 m、`l=h=0` 固定后，把 `ekf_p0_diag` 最后三项设为 0。
  i 上 020 实测：四装甲 `r=0.2 m`、`l=h=0` 恒定（仅 4 帧误识别为前哨站 `r=0.2765`），
  `shoot=1` 189 帧，推断触发 127 次（0/1/2/3=32/32/32/31），约 1.96 次/秒，tracking
  中心 x/y σ 降至 1.24/0.73 cm；020 已导入工作台 **2-8-3**。2027-01-01 起固定几何改为
  `Tracker` 运行时强制清零，工作台四个预设及写回也固定为零，标定按钮不会再写回非零。
- 2027-01-01 取消精准模式回退：`Aimer` 不满足中心条件时返回 `control=false`，`Shooter`
  精准模式下禁止旧装甲分支开火，主循环在 `tracker.state() != "tracking"` 时传空目标保持姿态；
  显式关闭 `precise_fire.enabled` 才恢复旧逻辑。`min_angular_speed` 2.45→2.35→2.30，
  `fire_pulse_ms` 18→5 ms；随后按当前约 0.4 转/秒的每板节拍新增
  `min_fire_interval_s: 0.62`（先设 0.60，21:41 调整；跨目标切换/跟踪复位保留），并在 Session 记录拦截次数相关
  字段。新增 `restart_t75.sh`，自动设置桌面 `DISPLAY` 并在无显示时改用 `--headless=true`，
  避免 YOLOv5 调试 `cv::imshow` 丢帧。
- 2027-01-01 22:25 开火选板：云台仍锁车体旋转中心；`Shooter` 不再使用绝对最近板，而是只从
  中心线左侧（相对枪线的有符号角误差 `<=0`）的板中选绝对最近者，右侧板不获得开火资格。
  Aimer 和 Tracker 的观测匹配未改；方向用 002 包模型板坐标与像素位置核对过。
- 2027-01-02 02:33 按用户要求把开火选板方向改为只取枪线右侧：相对“目标中心 -> 枪口”的
  有符号角误差 `>= 0` 的板才进入候选，再取绝对误差最小者；左侧板不获得开火资格。
  云台仍锁车体中心，Aimer 与 Tracker 的观测匹配未改。

## 2026-12-27 本版新增 / 修改

### 实时监视、在线补偿与无下位机数据

| 文件 | 改了什么 | 有什么用 |
|---|---|---|
| `src/mt_auto_aim_debug.cpp` | 新增 `LiveOffsetServer`；`communication_enabled`/CBoard 失败不再阻止创建 Aimer/Shooter/CommandGener/Plotter；CBoard 缺失时用单位姿态占位、弹速回退 23 m/s，`imu`/`communication` 记空值；新增返回 `upper_ready` | 没有下位机也能看到上位机实时数据；补偿角可从窗口即时改，不写 YAML |
| `tasks/auto_aim/aimer.{hpp,cpp}` | yaw/pitch offset 改 `std::atomic<double>`；新增 `set_offsets_deg`、角度回读与 `AimDebug::pre_comp_*` | 窗口改补偿约 2 ms 生效；能区分“补偿前/补偿后” |
| `tasks/auto_aim/multithread/commandgener.{hpp,cpp}` | CBoard 改可空指针；debug 增加 `pre_comp_*`、`yaw_offset_deg`、`pitch_offset_deg`、`horizon_distance_m`、`shoot_requested` 等 | 给实时窗口提供完整生成命令遥测 |
| `tools/pose_communication_workbench/*` | 重写为纯实时窗口（去掉历史回放/离线视频/录制/模拟）；显示上位机生成与实际 TX、补偿角、补偿前角度、下位机反馈；新增 Yaw/Pitch 指令/TX/反馈曲线、固定值字段和“瞄装甲板/瞄中心点/固定值发送”切换按钮 | 一个窗口完成实时监视、补偿编辑、固定值输入、瞄法和固定值模式切换 |
| `src/mt_standard.cpp` | CommandGener 改为传 `&cboard` | 跟主入口接口同步，保持旧 standard 编译 |

实时窗口里“上位机 → 下位机”的大号数值只有小字为 **TX 快照 · 已提交** 时才是
`io::CBoard::send` 最近成功提交的 CAN 帧；标“这是上位机计算结果（未发送）”或
“通信关闭”的是上位机生成值。没有有效下位机反馈时显示“没有下位机”。
`vision/debug` 是命令线程生成值，`project/tx` 才是 CBoard 已提交的 TX 快照。

### 固定值发送（无目标 / 无相机）

| 文件 | 改了什么 | 有什么用 |
|---|---|---|
| `src/mt_auto_aim_debug.cpp` | 新增 `run_fixed_command_mode`：`fixed_command.enabled: true` 时跳过相机/检测/跟踪/Aimer；按 2 ms 周期调用同一个 `CBoard::send(io::Command)`。新增 `LiveFixedCommandServer` 监听 127.0.0.1:9872，可在运行中修改 `control/shoot/yaw_deg/pitch_deg/horizon_distance_m` | 没目标、没相机也能发送指定固定值；窗口改值即时生效 |
| `tools/pose_communication_workbench/viewer.py` 等 | 增加固定值发送区、5 字段 JSON、取当前生成值按钮；顶部模式按钮切换 `fixed_command.enabled`，SIGTERM 当前实例后重新启动；同屏实时曲线 | 不用手改 YAML、不用手工重启；切换结果持久到 YAML |
| `configs/standard4_T75.yaml` | 新增 `live_offset_port: 9871`、`fixed_command_port: 9872`、`fixed_command` 五字段块；仓库默认按 i 当前部署 `communication_enabled:true`、`fixed_command.enabled:false`、`require_status_feedback:false`、相对输出路径 `logs/runs` / `sessions` | 新机 clone 后直接进入瞄中心点并允许发送；按按钮可切换瞄装甲板、瞄中心点或无相机固定值 |
| `io/cboard.{hpp,cpp}` | 新增配置 `require_status_feedback`（缺省 true，保持原 0x100+0x101 校验）；false 时仅收到 0x100 四元数也可令 `feedback_valid()` 为真并放行 IMU/TX | 电控没发 0x101 状态帧时不至于永久 blocked；弹速 0 会回退 23 m/s；i 当前用 false |

固定值的 5 个字段就是 `io::Command` 的全部字段。`CBoard::send` 的 8 字节布局不变：
data[0]=control, data[1]=shoot, data[2..3]=yaw(rad×1e4, int16 BE),
data[4..5]=pitch(rad×1e4, int16 BE), data[6..7]=horizon_distance(m×1e4, int16 BE)，
CAN ID 取 `send_canid`，DLC=8。yaw/pitch 输入是度，按 `deg/57.3` 转 rad。
真正写 CAN 仍要求 `communication_enabled: true` 且 `feedback_valid()` 有效；
否则只显示“未发送”的指令遥测。

### Large dt / 构建

| 文件 | 改了什么 | 有什么用 |
|---|---|---|
| `tasks/auto_aim/tracker.cpp` | `Large dt` 的 warning + state=lost 分支改为只在 `dt_gap_reset_enabled_` 为真时执行。`--disable-dt-gap-reset` 下不告警也不置 lost | 适配 VM 慢处理 / 不因 0.1 s 阈值丢跟踪；普通启动的 0.1 s 保护仍在 |
| `io/CMakeLists.txt` | 只有在 `/opt/MVS/include/MvCameraControl.h` 与 `${HIKROBOT_SDK_LIB_DIR}/libMvUsb3vTL.so` 同时存在时才用系统 MVS；否则回落工程内完整 `arm64`/`amd64` SDK | Jetson 的 `/opt/MVS` 只有单个 libMvCameraControl.so 时不再造成 `MV_CC_EnumDevices 0x80000006` |
| `CMakeLists.txt` | `split_video` 链接补 `yaml-cpp`；`OpenVINO_DIR` 只在未指定时设默认 `/opt/intel/openvino_2024.6.0/runtime/cmake/` | 全量构建可过；适配 OpenVINO 装在别处的电脑 |

## 相机 / 系统依赖（Jetson 上遇到的问题）

- Hikrobot `2bdf:0001`（MV-CS016-10UC）需要 `/dev/bus/usb/...` 写权限；新机加
  `/etc/udev/rules.d/99-hikrobot-usb.rules`：
  `SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf", ATTR{idProduct}=="0001", MODE="0666", GROUP="plugdev"`，
  再 reload-rules/trigger。没有权限时 `MV_CC_EnumDevices` 会返回 `0x80000006`
  （`MV_E_RESOURCE`），而不是“找不到相机”。
- 构建依赖还缺 `libceres-dev`（CMake 在 `tasks/auto_buff` 里 `find_package(Ceres REQUIRED)`），
  完整依赖见上级 `README.md` 的“从零复现”。Jetson 原系统为 Ubuntu 22.04，系统时钟
  比实际慢会让你在 `make` 时看到“修改时间在未来 / 检测到时钟错误”的警告；把时钟
  校正后重新 configure 即可，或见 README。
- 远端运行路径约 `~/aimbot/071_vision_27-x86-c2T75`；`t75-pose-watch.service` 的
  `ConditionPathExists` / `WorkingDirectory` 都按 `%h/aimbot/071_vision_27-x86-c2T75` 写。
  不放在这个路径时桌面联动不会自动打开，但手动运行 `pose_communication_workbench.py`
  仍可用。

### 标定参数1 / 哨兵1 / 果冻步兵 / 哨兵

- 新增 `configs/calibration_presets.yaml`，保存旧标定（参数1）和新标定（参数2）的
  五组数组、补偿角、调参字段、`ekf_p0_diag` 和两项过程噪声（参数1: yaw_offset=-2.0/pitch_offset=0.0；哨兵1/参数2:
  2026-12-29 标定，yaw_offset=0.1/pitch_offset=0.48，并带 2026-12-28 Auto_debug 最优曝光/增益和 YOLOv5
  阈值）；参数4 哨兵（原哨兵2/3合并）与哨兵1 同标定/调参，编号机器人 EKF 的 P0 前八项改为
  `[0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.05, 4.0]`，过程噪声改为
  `ekf_linear_accel_var=0.25`、`ekf_angular_accel_var=4.0`。2027-01-01 起固定几何使所有预设的
  最后三项 `r/l/h` P0 都为 0。
  窗口右上角增加“标定 参数1 哨兵1 果冻步兵 哨兵”四个按钮（原哨兵2/3在固定几何下已合并）；
  点击会改写 `standard4_T75.yaml`
  的 `CALIBRATION_PRESET_BEGIN/END` 块、`yaw_offset`/`pitch_offset`、调参字段、三项 EKF 配置和 `calibration.yaml`
  的 PnP 内参，再走已有的 SIGTERM→重启流程让新标定生效。当前值只能匹配到某个预设时
  该按钮选中；YOLOv5 的 score/NMS 阈值支持从 YAML 读取。

### 窗口手动录制 / 校验打包 / 本机回传

- `SessionRecorder` 增加 `recording_active()`/`start()`；`mt_auto_aim_debug` 新增
  `recording_control_port: 9874` 回环 UDP，可收到窗口 `{"action":"start"|"stop"}` 后在同一进程
  开始/结束 Session。`session_recording.manual_start: true` 时启动不自动录；`recording_active`
  经 `vision/debug` 回传。`session_was_active` 用于退出时判断是否还活动，防止 UI 已 stop
  的 Session 在退出时重复打包。
- 窗口新增“开始录制 / 结束录制”按钮：结束由窗口后台跑 `check_session.py` 和
  `session_to_package.py --out auto_runs`，显示 `AutoTuning_<session_id>.zip` 文件名。
- 本机 Windows 的 `i_recordings_watcher.py`（登录自启动）通过 SSH/SFTP 把新生成的 zip
  从 i 的 `auto_runs` 自动同步到 `D:\RM\debug`（大小稳定后 `.part` 原子改名）。

## 未改 / 限制

- 未改 YOLO 模型、置信度 0.75、PnP 和 EKF 方程；2026-12-30 把 EKF 平移/角速度 P0/Q
  对齐哨兵3（后续把 `r/l/h` P0 改为 0，并在 `Tracker` 中强制清零），并把 `auto_fire` 改为 `true`；
  没有额外的停火联锁。
- 固定值模式不创建 Session 录像/诊断包；它用 5 字段 `io::Command` 直接发，不经
  Aimer/Shooter。`auto_fire` 不会覆盖固定的 `shoot`。
- 模式按钮的切换会结束当前 T75 再重启（相机瞄准模式需重新初始化相机/模型）；有多个
  T75 实例时拒绝切换。没有相机时切“瞄装甲板”或“瞄中心点”的日志是 `Not found camera!`，不是按钮故障。
- `communication_enabled:false` 或 `feedback_valid()` 无效时不写 CAN；此时曲线只有蓝色
  “指令”线，顶部标“未发送”。只有真实 TX 才画紫色 `project/tx`，只有有效下位机反馈
  才画绿色 `project/feedback`。
- `--video` / `--recognition-only` 的旧语义仍在，但 `fixed_command.enabled:true` 时
  固定值分支优先，不进入摄像头/回放路径。
