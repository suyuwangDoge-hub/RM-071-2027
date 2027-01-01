# 071_vision_27-x86-c2T75-2 双请求版（精准中心击打）

> 本工程由 `071_vision_27-x86-c2T75` 完整复制后改造，唯一算法主题是“高转速四装甲目标保持中心瞄准，
> 按预计命中时刻的装甲板位置延迟触发”。改造思路、公式、参数和验证方法见
> [C2T75-2 精准中心击打说明](docs/C2T75-2-精准中心击打.md)。其余 T75 通信、标定、录制和监视功能沿用原工程。

本说明主要适用于 `mt_auto_aim_debug`。从本工程根目录启动，默认读取 [configs/standard4_T75.yaml](configs/standard4_T75.yaml)。通信和无通信共用这一份配置。无调试 `standard` 的默认行为和测速参数见[无调试 standard 测速入口](#无调试-standard-测速入口)。

本目录是 `debug-x86` 的 T75 实时调试分支（仓库路径
`debug-x86/071_vision_27-x86-c2T75-2`）。仓库内置的默认配置在 2027-01-01 更新并同步到
i 的活动目录、重启 T75：`communication_enabled: true`、`fixed_command.enabled: false`、
`require_status_feedback: false`、`auto_fire: true`、`precise_fire.enabled: true`、
`precise_fire.min_angular_speed: 0.0`（转速门槛关闭）、
`precise_fire.min_fire_interval_s: 0.62`、`precise_fire.gimbal_tolerance_deg: 2.2`（云台反馈只判断 yaw）、
`precise_fire.fire_pulse_ms: 5.0`；
`ekf_p0_diag` 最后三项 `r/l/h` 初值方差为 **0**（固定几何 `r=0.2 m`、`l=h=0`）。`Tracker`
在运行时强制把这三项 P0 清零，四个标定预设和工作台写回也固定写 0，因此标定按钮不会再破坏
固定几何。启动即进入“瞄中心点”，允许实际 CAN 发送（仍需 CAN
反馈有效），并按配置打开自动开火。没有相机时可在窗口点“固定值发送”切到无相机固定值模式，
或把 `fixed_command.enabled` 改成 `true`。精准模式已取消低速/非四板回退：不满足中心瞄准条件
或跟踪状态不是 `tracking` 时，命令线程收到空目标，输出 `control=false/shoot=false`，保持当前
云台姿态且不开火。2027-01-01 随后新增 `precise_fire.min_fire_interval_s`：两次精准
触发的最小间隔当前为 0.62 s，从上次实际触发时刻计算，目标切换或短暂丢跟踪复位后仍保留。
**开火选板**：云台仍锁车体旋转中心；`Shooter` 只从中心线左侧（相对枪线的有符号角误差 ≤0）
的装甲板中取离中心最近者，右侧板不获得开火资格。该改动不影响云台中心瞄准和 Tracker 观测匹配。

| 配置项 | 默认值 | 作用 |
|---|---|---|
| `infer_request_count` | `2` | 最多两个 OpenVINO 请求同时在途，保留一个可替换的待处理帧。 |
| `min_confidence` | `0.65` | YOLOv5 最终置信度过滤使用严格大于。2027-01-02 按用户要求从 0.75 调低到 0.65，用于提高检测连续性；需要同步验证误检和 NIS 失败率。 |
| `score_threshold` | `0.2` | YOLOv5 NMS 前目标置信度下限；省略时沿用代码默认值 0.7。 |
| `nms_threshold` | `0.3` | YOLOv5 NMS IoU 阈值；省略时沿用代码默认值 0.3。 |
| `communication_enabled` | `true` | 本仓库复现默认打开 CAN、接收下位机数据并允许发送。设为 `false` 时只关闭下位机通信；上位机数据仍实时计算和显示，反馈一栏显示“没有下位机”。 |
| `fixed_command.enabled` | `false` | 本仓库复现默认使用相机瞄准（`precise_fire.enabled: true` 时为“瞄中心点”，否则为“瞄装甲板”）；设为 `true`（或点界面“固定值发送”）进入无相机固定值模式。 |
| `require_status_feedback` | `false` | i 这台当前只按 `0x100` 四元数校验反馈，缺 `0x101` 状态帧也允许 IMU/TX（弹速用 23 m/s 回退）。设为 `true` 则必须同时收到 0x100 和 0x101。 |
| `auto_fire` | `true` | 已按要求开启自动发射。中心模式下受精准触发门控；转速低于门槛、非四板、无目标或跟踪失效时保持当前云台姿态且不开火，不再走原装甲板 Shooter。 |
| `precise_fire.enabled` | `true` | 高转速四装甲编号机使用中心瞄准 + 未来命中时刻触发；不满足条件时保持姿态，不回退旧逻辑。只有显式设为 `false` 才恢复原装甲板瞄准和原 Shooter。 |
| `precise_fire.min_angular_speed` | `0.0` | 中心模式转速门槛。2027-01-02 按用户要求直接关闭；判定 `|w| >= 0`，四装甲目标不再因转速低被拦住。收敛、对准、yaw、稳定时间、最小开火间隔等其余门限不变。历史：2.45 → 2.35 → 2.30 → 0.45 转/秒（2.8274）→ 0。 |
| `high_speed_delay_time` / `low_speed_delay_time` | `0.700 / 0.700` s | Aimer 用于未来命中时刻预测的发弹/通信延迟。2027-01-02 按用户要求先设为 0.100 s，随后改为 0.700 s（700 ms）；`decision_speed: 8` 不变。 |
| `precise_fire.min_fire_interval_s` | `0.62` | 两次精准触发的最小间隔（秒）。当前目标约 0.4 转/秒，相邻装甲板物理节拍 `(π/2)/|w| ≈ 0.625 s`，02 包实测中位间隔 0.639 s、平均 0.623 s；先设 0.60 s，2027-01-01 21:41 按要求改为 0.62 s。只限制精准触发，不改变脉冲宽度；跨目标切换和跟踪复位保留。 |
| `precise_fire.gimbal_tolerance_deg` | `2.2` | 图像时刻云台反馈相对上一周期命令的 **yaw** 误差上限。2027-01-02 起按用户要求只判断 yaw；pitch 误差仍记录在 `precise_gimbal_pitch_error_deg`，但不再参与开火门限。历史：017 包 2.0° 时 1/3 号板俯仰误差约 2.13–2.18° 过不了门；019 包曾用 2.2° 同时约束 yaw/pitch。 |
| `precise_fire.fire_pulse_ms` | `5.0` | 每块板一次资格的脉冲宽度。历史：4 ms → 18 ms → 2027-01-01 按要求改为 5 ms；只控制一次放行后的 `shoot=true` 保持时间，不增加每块板的触发资格。实际出弹数仍由下位机解析。 |
| `min_detect_count` | `5` | 从 `lost`/`detecting` 重新确认目标所需的连续匹配帧数。 |
| `max_temp_lost_count` | `25` | 连续漏检的第 3 帧进入 `temp_lost` 后，再允许保持 25 个 `temp_lost` 帧；之后转 `lost`。前哨站仍用 `outpost_max_temp_lost_count: 75`。 |
| 编号机 EKF 初始/过程噪声 | 原哨兵2/3（现合并为“哨兵”）平移噪声 + 固定几何 | `ekf_p0_diag: [0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.05, 4.0, 0, 0, 0]`，`ekf_linear_accel_var: 0.25`、`ekf_angular_accel_var: 4.0`。最后三项 `r/l/h` 的 P0 为 0，状态从 `r=0.2、l=h=0` 初始化后不再被观测更新，避免 019 中的半径持续上漂；x/vx/y/vy/z/vz/a/w 与原哨兵3一致。**运行时强制固定几何：Tracker 构造时把最后三项 P0 无条件清零，即使配置/预设被别处写成非零也不生效。** |
| `record_mode` / `session_recording.enabled` | `video` / `true` | 保存诊断录像、Session 和工作台 ZIP。 |

**连续漏检与开火安全（2027-01-02）**：`tracker=tracking` 时允许连续漏 2 帧，前两帧用 EKF
预测状态继续保持 `tracking`（`observation_source=prediction_only`），连续漏到第 3 帧才进入
`temp_lost`。主循环只在 `observation_source=current_observation` 时把 `allow_fire=true` 传给
命令线程；预测续航帧可以继续云台瞄准，但不会新开火。已经由上一帧新观测触发且仍在 5 ms
保持中的脉冲会正常结束。

0.5 转/秒固定靶的中心估计仍会有厘米级、厘米每秒级抖动：早先 015 包在 `r/l/h` 仍可估计的
原哨兵3配置下离线重放，平移中心 x/y 标准差约 **2.8/2.4 cm**，vx/vy 约 **1.2/1.3 cm/s**，
z 约 **2.1 mm**、vz 约 **1.9 mm/s**。门槛只控制是否进入中心模式，不会把 EKF 的
xyz/vxvyvz 变成常数。更硬的 `ekf_linear_accel_var: 0.001` + 速度初值 `0.0001` 在 015
重放中可把 x/y 降到约 1.1/1.0 cm、vx/vy 降到约 2 mm/s，但会明显拖慢运动目标、且与现有
四个标定预设不匹配，因此没有作为默认；固定靶硬锁若需要，建议单建预设并重新验证。

2026-12-30 08:48 i 实测（019 包，2.2°/18 ms）：2.0°/4 ms 的 017 包只轮换 0/2 两块板
（`last_fired` 跳变推断 86 次/87.76 s，约 1.01 次/秒；`shoot=1` 16 帧）。改为 2.2°/18 ms 后，
019 的四块板 0/1/2/3 都触发（108 次/64.45 s，约 1.68 次/秒；`shoot=1` 118 帧）。Session 额外记录了
`precise_converged`、`precise_nearest_armor_id`、align/z/center age/hit latency，以及真实比较用的
command delta、gimbal yaw/pitch error；017 没有、019 全部帧都有。工作台 2-8-1 是 017，
2-8-2 是 019。

2026-12-30 09:00 i 实测（020 包，`r/l/h` P0=0）：四装甲目标 `r` 固定为 **0.2 m**、`l=h=0`，
`P_r=P_l=P_h=0`；`shoot=1` **189 帧**，推断实际触发 **127 次**（0/1/2/3 = 32/32/32/31，
约 1.96 次/秒）；tracking 3395/3554，检测成功 96.03%。与同靶位附近的 019 相比，半径漂移消失，
tracking 中心 x/y 标准差从 4.42/2.08 cm 降到 **1.24/0.73 cm**；019 的触发为 108 次/64.45 s
（1.68 次/秒）。工作台 **2-8-3** 是 020。包里有 4 帧误识别为前哨站模型（`r=0.2765`），
不属于四装甲目标半径漂移。

2027-01-01 的 02 包（1766 帧/31.05 s，录制时门槛 2.35、`fire_pulse_ms: 18`、`r/l/h` P0 仍非零）
中，`center_aim=false` 共 135 帧且全部处于 `tracking`，其中 121 帧 `|w| < 2.35`；旧 Shooter
在回退帧贡献了 102 个 `shoot=1` 帧。按 `precise_last_fired_armor_id` 跳变推断精准触发 50 次。
据此取消精准模式回退和旧分支开火，并在跟踪状态非 `tracking` 时保持姿态。i 上已用
`precise_aim_test` 验证低转速保持、不得走旧分支开火和每板一次触发；01 包关联工作台 2-8-4。
02 包 50 次精准触发的相邻间隔：平均 **0.6225 s**、中位 **0.6386 s**、最短 **0.4982 s**；
该最短值来自高 `|w|` 时 6° 对准窗口的提前触发。当前 0.62 s 下限让触发节拍贴近每板一次，
并在 Session 记录 `precise_interval_blocked`、`precise_min_fire_interval_s`、
`precise_since_last_fire_s`。

## 从零复现（换另一台小电脑）

以下流程已在 Ubuntu 22.04 的 x86_64 虚拟机和 NVIDIA Jetson Orin NX（aarch64，Ubuntu 22.04）
上实际编译运行。工程自带 Hikrobot/MindVision 的 amd64 和 arm64 库，CMake 按 CPU 架构自动选择。

1. 取源码。桌面联动服务按 `~/aimbot/071_vision_27-x86-c2T75-2` 这个路径写死，建议放到这里：

   ```bash
   cd ~
   git clone https://github.com/suyuwangDoge-hub/RM-071-2027.git
   mkdir -p ~/aimbot
   cp -a ~/RM-071-2027/debug-x86/071_vision_27-x86-c2T75-2 ~/aimbot/
   cd ~/aimbot/071_vision_27-x86-c2T75-2
   ```

2. 安装 C++/Python 依赖（Ubuntu 22.04）：

   ```bash
   sudo apt update
   sudo apt install -y build-essential cmake libopencv-dev libeigen3-dev libfmt-dev \
     libspdlog-dev libyaml-cpp-dev nlohmann-json3-dev libusb-1.0-0-dev libceres-dev \
     python3-pyqt5 python3-yaml python3-opencv
   ```

   OpenVINO 2024.6 需另行安装到 `/opt/intel/openvino_2024.6.0`。装在别处时，
   configure 时传入 `-DOpenVINO_DIR=/你的/openvino/runtime/cmake` 即可（CMakeLists 已支持）；
   没装 OpenVINO 会在 configure 阶段直接报 `find_package(OpenVINO)` 失败。

3. 给海康相机加 USB 访问权限（只需一次）：

   ```bash
   echo 'SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf", ATTR{idProduct}=="0001", MODE="0666", GROUP="plugdev"' \
     | sudo tee /etc/udev/rules.d/99-hikrobot-usb.rules
   sudo udevadm control --reload-rules
   sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=2bdf --attr-match=idProduct=0001
   lsusb | grep 2bdf        # 期望看到 2bdf:0001 U3V MV-CS016-10UC
   ```

   CMake 只有在 `/opt/MVS/include/MvCameraControl.h` 和
   `${HIKROBOT_SDK_LIB_DIR}/libMvUsb3vTL.so` **都存在**时才使用 `/opt/MVS`；如果 `/opt/MVS`
   只有单个 `libMvCameraControl.so`（Jetson 上遇到过），会自动回落工程内的
   `io/hikrobot/lib/arm64` 或 `amd64` 完整库。若运行报
   `MV_CC_EnumDevices failed: 0x80000006`，先查 `/dev/bus/usb/...` 权限和这条 udev 规则。

4. 编译并跑单元测试：

   ```bash
   cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
   cmake --build build --target mt_auto_aim_debug -j4
   cd tools/pose_communication_workbench
   QT_QPA_PLATFORM=offscreen python3 -m unittest -q test_telemetry test_watch test_viewer
   cd ../..
   ```

5. 启用监视窗口的桌面联动（当前桌面用户一次），然后启动：

   ```bash
   systemctl --user enable --now "$PWD/tools/pose_communication_workbench/t75-pose-watch.service"
   ./build/mt_auto_aim_debug
   ```

   仓库默认配置会进入“瞄中心点”模式，显示监视窗口以及标题为 `detection`/`reprojection`
   的识别画面；点右上角“固定值发送”可切到无相机固定值模式，再点“瞄装甲板”或“瞄中心点”切回。
   切换按钮会改写 `fixed_command.enabled` / `precise_fire.enabled` 并自动重启 `mt_auto_aim_debug`。

   **通过 SSH 或从无桌面环境重启**时用本目录的脚本：

   ```bash
   ./restart_t75.sh
   ```

   脚本默认检查 `/sessions/` 录制占用，有录制会拒绝退出（`--force` 才强制中断）；随后发 `SIGINT`
   正常停止 T75，超时才用 `SIGTERM`/`SIGKILL`，再后台启动并核对新进程、最新 run 配置。
   它会把 `DISPLAY` 默认设为 `:0`、`XAUTHORITY` 指向当前用户的 GDM 授权并先验证显示；
   显示不可用时显式加 `--headless=true`。**不要从 SSH 裸启动 `mt_auto_aim_debug`**：
   本机 `recognition_headless: false` 时 YOLOv5 调试框会调用 `cv::imshow`，无显示会每帧抛
   GTK 错误并丢弃检测结果，看起来进程仍在但实际看不到目标。脚本也会识别“二进制已重编但
   旧进程仍在运行”的 `/proc` exe `(deleted)` 状态，先停旧进程再启动，避免两个 T75 同时抢相机/CAN。

6. 默认已经打开 `communication_enabled`，但实际写 CAN 仍要求 `feedback_valid()` 为真。
   确认 `ip link show can0` 正常且下位机反馈有效；没有反馈时 `CBoard::send` 会阻止写 CAN，
   窗口顶部会明确标“未发送”，反馈有效后实际 TX 与反馈曲线才出现。当前 i 机用
   `require_status_feedback: false`，只收到 0x100 四元数也能放行（弹速用 23 m/s 回退）。

   输出目录现在相对工程根：`logs/runs/<run_id>/`、`sessions/<session_id>/`、
   `auto_runs/`（需要相机瞄准的 Session 模式才写）。固定值模式不创建 Session。

## 无调试 standard 测速入口

`build/standard` 默认不显示窗口、不构造 Plotter、不创建 SessionRecorder、不做逐帧诊断；
`CBoard` 内部的 100 ms UDP 遥测也默认关闭。正常不带参数运行时，完整控制链仍为
相机 → IMU/反馈 → YOLO → Tracker → Aimer → Shooter → CAN 发送。

`standard` 目前使用**同步单请求 YOLO**，不等同于 `mt_auto_aim_debug` 的双请求异步检测。
它只用于无调试基准和兼容验证，不代表已经达到百帧的检测路径。安全测速参数：

```bash
# 不打开 CAN，只测相机+同步检测；退出时输出帧率和分阶段耗时
timeout -s INT 20s ./build/standard configs/standard4_T75.yaml \
  --benchmark=true --recognition-only=true

# 接收 IMU/反馈，但不发送任何 CAN 命令
timeout -s INT 15s ./build/standard configs/standard4_T75.yaml \
  --benchmark=true --no-tx=true
```

`--record=true` 是唯一会恢复全量 Session 录制、CBoard 遥测和工作台 ZIP 导出的入口，默认关闭。
`--benchmark` 只在内存中统计阶段耗时并在退出时打印一个 JSON，不写逐帧数据。

2027-01-02 00:49 i 实测（无目标出现在画面中，装甲板观测数为 0，因此跟踪/瞄准阶段未实际工作量）：

- `--recognition-only`：**51.99 fps**，1029 帧 / 19.79 s；同步检测平均 **18.93 ms**、
  p95 26.26 ms、p99 37.66 ms；图像年龄平均 25.80 ms。
- `--no-tx`：**23.24 fps**，344 帧 / 14.80 s；IMU 插值等待平均 **14.27 ms**，同步检测平均
  **27.89 ms**，单帧总耗时平均 43.02 ms，图像年龄平均 48.93 ms。
- 两轮均确认 `[YOLO] requested=NPU selected=NPU`，`record=false`，没有生成 Session。

结论：旧 `standard` 即使关闭全部调试，仍受同步检测（约 19–28 ms）和直接主循环 IMU 插值等待
限制；要达到百帧，下一步必须把 `mt_auto_aim_debug` 的双请求异步检测和独立命令线程迁入
`standard`，而不是继续只删日志。本次没有改相机曝光、检测模型或瞄准/开火参数。

## 固定值发送（无目标 / 无相机）

`configs/standard4_T75.yaml` 的 `fixed_command` 可绕过相机、检测、PnP、Tracker 和 Aimer：

```yaml
fixed_command:
  enabled: true
  control: true       # CAN data[0]
  shoot: false        # CAN data[1]
  yaw_deg: 10.0       # 度，转换为 rad 后按原 CBoard 规则发送
  pitch_deg: -5.0     # 度
  horizon_distance_m: 1.25  # CAN data[6..7]，米
```

`enabled: true` 时程序不打开相机，也不读取识别结果，固定按 2 ms 周期调用同一个
`io::CBoard::send(io::Command)`，所以发送的字段和 CAN 编码与正常流程完全一致。这个模式
不创建录像/诊断 Session。实际写入 CAN 仍要求 `communication_enabled: true` 且下位机
反馈有效；不满足时只把固定值作为“上位机计算结果（未发送）”显示在监视窗口。
固定模式下 `control`/`shoot` 直接采用 YAML 值，`auto_fire` 不再改写 `shoot`。

固定模式启动后，监视窗口的**固定值发送**区可直接编辑这 5 个字段（`control`、`shoot`、
`Yaw`、`Pitch`、`距离`）。每次修改即通过 `fixed_command_port`（默认 9872，仅 127.0.0.1）
向运行中的 T75 发送一包 JSON，固定命令线程下一次 2 ms 迭代就使用新值，不需要重启。
窗口的 `取当前生成值` 可把最近一次有效的 `vision/debug` 生成命令复制到这 5 个字段。
下方两张实时曲线图分别显示 Yaw/Pitch 的“指令（`vision/debug`）/ 实际 TX（`project/tx`）/
下位机反馈（`project/feedback`）”，显示最近约 12 s。

监视窗口右上角的 **瞄装甲板 / 瞄中心点 / 固定值发送** 三个按钮可以直接切换模式：
“瞄装甲板”写 `precise_fire.enabled: false`，“瞄中心点”写 `precise_fire.enabled: true`，
两者都会把 `fixed_command.enabled` 设为 `false`；“固定值发送”只把 `fixed_command.enabled`
设为 `true`。点击后会结束当前 T75 并以新模式重新启动（约几秒；相机瞄准会重新初始化相机/模型）。
切换只允许一个 T75 实例，若有多个实例会拒绝并提示。没有相机时切到“瞄装甲板”或“瞄中心点”日志会报
`Not found camera!`，这是正常的硬件缺失提示。

右上角另有 **标定 参数1 哨兵1 果冻步兵 哨兵** 四个可选中按钮（参数来自
`configs/calibration_presets.yaml`）：**参数1** 是旧标定（yaw-87.85 / pitch0.28 /
roll2.68 degree，重投影误差 0.1615 px），**哨兵1**（原哨兵/参数2）是 2026-12-29 新标定
（yaw0.70 / pitch1.49 / roll0.65 degree，重投影误差未提供）+ 2026-12-28
i 机 `AutoTuning_20261228_024740` 的调参；**果冻步兵**（参数3）使用 2026-12-28 新标定
（相机同理想情况的偏角 yaw0.44 / pitch0.48 / roll0.84 degree，重投影误差 0.1077 px），
曝光 10 ms、增益 6 dB；**哨兵**（参数4，原哨兵2/3已合并）与哨兵1同标定、同补偿角（调参单独维护），编号机器人
EKF 的 P0 前八项为 `[0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.05, 4.0]`，过程噪声使用
`ekf_linear_accel_var=0.25`、`ekf_angular_accel_var=4.0`。固定几何下所有预设最后三项
`r/l/h` P0 均为 0；其余三个预设前八项为旧值
`[1, 64, 1, 64, 1, 64, 0.4, 100]`、过程噪声 `100 / 400`。点击按钮会改写
`configs/standard4_T75.yaml` 的标定块、`yaw_offset`/`pitch_offset` 和调参字段
`exposure_ms`/`gain`/`min_confidence`/`score_threshold`/`nms_threshold`/`use_traditional`/`use_roi`
以及 `ekf_p0_diag`/`ekf_linear_accel_var`/`ekf_angular_accel_var`（`ekf_p0_diag` 最后三项
`r/l/h` 强制写 0），
同时更新 `configs/calibration.yaml` 的相机内参和 R_gimbal2imubody，然后重启 T75（配置只在启动时读入）。
**参数1** 的补偿角是 Yaw `-2.0` / Pitch `0.0`，**哨兵1** 是 Yaw `0.1` / Pitch `0.48`，
**哨兵** 是 Yaw `0.3` / Pitch `0.48`，
**果冻步兵** 是 Yaw `0.44` / Pitch `0.48`。
**哨兵1** 的调参值为曝光 `12.5 ms`，**哨兵** 为曝光 `6.25 ms`（2027-01-02 按自动寻参首选下调）；
两者增益均为 `16.9089 dB`；`min_confidence` 为哨兵1 `0.75`、哨兵 `0.65`、
`score_threshold=0.20`、`nms_threshold=0.30`、`use_traditional=false`、`use_roi=false`。
启动后按钮选中项按当前 YAML 的五项标定数组、两项补偿角、上述调参字段和三项 EKF 配置自动匹配，
四个预设之外的手改值四个按钮都不选中。`detecting` 连续漏 2 帧才 `lost` 是 tracker 的全局逻辑，
因此哨兵1和哨兵都使用这项容错；固定几何后哨兵与哨兵1 的差别在 P0 前八项和两项过程噪声。
**固定几何现在是持久行为：`Tracker` 构造时无条件把编号机器人 `r/l/h` P0 清零，即使配置被
其它工具写成非零也不生效；四个预设及工作台写回也会把最后三项写为 0。因此点击标定按钮
不会再破坏固定几何。**

监视窗口里，“上位机 → 下位机”的大号数值只有标注 **TX 快照 · 已提交** 时才是最近一次真正
提交给 CAN 的帧；标注“这是上位机计算结果（未发送）”或“通信关闭”时只是待发送/计算值。

**关闭通信**　将 `communication_enabled` 改为 `false` 后重启本程序即可，无需重新编译。该模式不打开 CAN、不等待 IMU；不创建 CBoard，但仍创建 Aimer/Shooter/命令生成线程，向本地 Plotter 发布上位机生成角、补偿角和补偿前角度。检测、PnP、跟踪、视频和逐帧记录仍运行。此时使用单位姿态占位，逐帧记录的 `imu` 和 `communication` 为空，没有实际 TX 快照。仅设置 `can_tx_enabled: false` 仍会接收和等待 IMU。

## 构建

目标为 Ubuntu x86_64。需安装原工程的 C++17、CMake、OpenCV、OpenVINO 2024.6、Eigen3、fmt、spdlog、yaml-cpp、nlohmann-json、libusb 等依赖。自动打包需要 Python 3、OpenCV（cv2）、NumPy 和 PyYAML。首次使用本版必须重新编译可执行文件。

    cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
    cmake --build build --target mt_auto_aim_debug -j4

## T75 实时姿态通信监视

Ubuntu 图形桌面可以在本工程的 `mt_auto_aim_debug` 运行时自动显示[实时姿态通信监视窗口](tools/pose_communication_workbench/README.md)。它显示实时数据：上位机生成命令与实际 TX 快照、补偿角、没加补偿角前的瞄准角、下位机反馈；没有下位机时显示“没有下位机”，上位机数据仍照常显示。不提供离线视频或历史回放；录制通过窗口的“开始录制/结束录制”按钮进行。窗口可直接修改 Yaw/Pitch 补偿角，约 2 ms 内作用于当前 `mt_auto_aim_debug`，不写回 YAML。监视窗口独立运行，关闭窗口不会停止视觉程序。工程位于 `~/aimbot/071_vision_27-x86-c2T75-2` 时，在根目录执行一次以下命令即可启用当前用户的桌面联动。

    systemctl --user enable --now "$PWD/tools/pose_communication_workbench/t75-pose-watch.service"

使用 `systemctl --user reload t75-pose-watch.service` 可以单独唤起窗口。补偿角输入框发送到 `configs/standard4_T75.yaml` 的 `live_offset_port`（默认 9871，127.0.0.1），“生效值”由 `mt_auto_aim_debug` 回读。

## 窗口录制（视频 + 参数 → zip）

`standard4_T75.yaml` 的 `session_recording.manual_start: true` 让 T75 启动时不再自动开录；
窗口上方有 **开始录制 / 结束录制** 按钮：

1. 在“瞄装甲板”或“瞄中心点”模式下点“开始录制”。窗口向 `127.0.0.1:9874` 发 `{"action":"start"}`，
   `mt_auto_aim_debug` 在同一个进程里开始 Session：`sessions/<session_id>/raw_camera.avi`、
   `frames.csv`、`vision.jsonl`、`events.jsonl`、配置快照等。
2. 点“结束录制”。窗口发 `{"action":"stop"}`；T75 完成写盘后窗口运行
   `tools/check_session.py` 和 `tools/session_to_package.py`，生成
   `auto_runs/AutoTuning_<session_id>.zip`。**窗口会显示这次生成的 zip 文件名**。
3. zip 会自动被本机（Windows）的 `tools/pose_communication_workbench/i_recordings_watcher.py` 同步到 `D:\RM\debug` 根目录（仓库内也带 `i_recordings_watcher.vbs` 启动样例；它是本机当前登录脚本的副本，迁移时需改其中的路径）。
   该 watcher 通过 SSH/SFTP 轮询 i 的 `auto_runs`，文件大小连续两次一致才下载，并用 `.part`
   临时文件原子改名；Windows 登录时由 Startup 目录里的 VBS 自动启动。它只复制 zip，不读取
   或改写录制数据。

录制中 `vision/debug/recording_active=1`。固定值模式不创建 Session，若窗口处于固定值发送
模式会提示先切回“瞄装甲板”或“瞄中心点”。录制控制端口可在 `configs/standard4_T75.yaml` 的
`recording_control_port` 修改（默认 9874，只监听 127.0.0.1）。录制中窗口会拒绝切换模式或标定。
点“结束录制”后 T75 不重启，实时画面继续；可再次点“开始录制”开始新 Session。

## 运行与保存

仓库默认 `fixed_command.enabled: false`、`communication_enabled: true`，所以直接运行
`./build/mt_auto_aim_debug` 就进入相机瞄准（默认“瞄中心点”）并允许 CAN 发送；若把 `fixed_command.enabled`
设为 `true`，日志从 `[fixed]` 开始并进入无相机固定值模式（固定模式优先于下面的
`--recognition-only` / `--video` 参数）。

    ./build/mt_auto_aim_debug
    ./build/mt_auto_aim_debug --recognition-only
    ./build/mt_auto_aim_debug --video=/path/to/input.avi --headless

摄像头模式启动时查看 `[startup]` 中的 `infer_request_count`、`min_confidence` 和
`communication_enabled`。`communication_enabled` 表示通信请求，通信是否成功需看 CAN 反馈；
无下位机时保持 `false` 可不等待 IMU。旧配置的 `recognition_only: true` 仍会强制关闭通信。
命令行 `--infer-requests=1` 或 `--infer-requests=2` 可临时覆盖 YAML。

在预览窗口按 `q` 或在终端按一次 `Ctrl+C`，等待打印 `zip:` 路径及退出日志。程序会先关闭录像并校验 Session，再生成 ZIP。`Ctrl+C` 正常收尾的退出码为 130。`SIGTERM` 只收尾、校验，不自动打包。异常结束或录像队列丢帧时应另查 `session_info.json` 中的 `recording.complete` 和计数器。

| 输出 | 默认位置 |
|---|---|
| 分段录像、逐帧日志和打包状态 | `logs/runs/<run_id>/`（相对工程根） |
| 原始录像和 Session | `sessions/<session_id>/`（相对工程根） |
| 工作台数据包 | 工程根目录下的 `auto_runs/AutoTuning_<session_id>.zip` |

Session 的 `raw_camera.avi` 保存处理过的帧所对应的无标注画面，标称播放帧率为 30 FPS。实际采集时间以 `frames.csv` 为准。ZIP 的 `videos/` 目录存放 AVI，`session/` 保留配置快照、原始帧号、时间戳、逐帧数据和事件。工作台表格按视频帧序号索引，采集帧号可能跳号。保持 `session_recording.max_segment_frames: 0` 以使用单个 AVI。重复导出会追加编号。

标定配置为 `configs/calibration.yaml`，棋盘格为 11 × 8 内角点，间距 40 mm。原始合并依据见 [版本说明](版本说明.md)。`docs/upstream` 下的说明仅为历史记录。
