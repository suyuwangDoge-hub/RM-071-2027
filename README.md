# RM-071-2027 视觉代码仓库

071 战队 RoboMaster 2027 视觉组代码归档。基于开源 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)（25 赛季视觉算法）改进，按 **x86 / arm / debug(x86)** 三条线分目录保存。

## 目录结构

```
RM-071-2027/
├── x86/                         # x86 主线（x86 小电脑）
│   ├── sp_vision_25-main-3/     # 舵轮 rm-071（最早实机版）+ 与开源差异.md
│   ├── sp_25-main-3-03/         # I / i-aimbot（上一版）+ 与开源差异.md
│   ├── 071_vision_27-x86-01/    # 原主线：4 块小板几何 + standard 全量记录 + 工作台包
│   ├── 071_vision_27-x86-c1/    # PHASE1 实验：最新帧 + 1 个 OpenVINO 请求
│   └── 071_vision_27-x86-c2/    # PHASE1 实验：最新帧 + 最多 2 个 OpenVINO 请求
├── arm/                         # ARM 线（AX650 小电脑）
│   └── sp_25-main-3-02/         # 上科大 AX650（aarch64）+ 与开源差异.md
├── debug-x86/                   # 调试线（x86 虚拟机 / aarch64 Jetson）
│   ├── Auto_debug/              # 相机+YOLO 自动寻参 + 会话录制 + 与开源差异.md
│   ├── 071_vision_27-x86-c2T75/ # T75 实时监视 + 在线补偿 + 固定值发送 + 模式切换
│   └── 071_vision_27-x86-c2T75-2/ # C2T75 派生：瞄装甲板/瞄中心点精准中心击打
├── CHANGELOG.md                 # 版本脉络：每次改动从哪版改/改了什么/跑在哪台/提交号
├── 代码脉络图.md                 # 全仓库血缘/分类/重复副本总图
└── 版本差异详解.md               # 主线各版逐文件差异
```
- 每个版本目录内附《与开源 sp_vision_25 的差异.md》，写明该版相对开源新增/修改了哪些文件、改了什么、有什么用；《版本说明.md》写明从哪版改的。
- 主线各版之间的逐文件差异见《版本差异详解.md》。C1/C2 两目录的业务源码相同，`run_phase1.sh` 分别指定 `--infer-requests=1/2`；实验入口均固定纯识别，不发送控制或射击指令。
- **脉络规范**：以后每次代码改动都上传本仓库，并在 [CHANGELOG.md](CHANGELOG.md) 登记（日期/从哪版改/改了什么/跑在哪台/提交号）。

## 构建

Linux x86_64 / aarch64，依赖：C++17、OpenCV、OpenVINO CPU Runtime、Eigen、fmt、spdlog、yaml-cpp、nlohmann_json、Ceres、libusb。CMake 应从具体版本目录运行，例如 C1：

```bash
cd x86/071_vision_27-x86-c1
cmake -S . -B build
cmake --build build --target mt_auto_aim_debug recognition_async_test -j2
bash run_phase1.sh
```

运行 C2 时进入 `x86/071_vision_27-x86-c2`，执行同名构建与启动命令。两版均为识别实验；NUC 上 C2 的 9 轮测试触及 CPU 110°C 热上限，持续部署还需散热与长时间验证。

注意：x86 主线与 C1/C2 目录的 CMakeLists 硬编码 `OpenVINO_DIR=/opt/intel/openvino_2024.6.0/runtime/cmake/`；若目标机安装路径不同，需按实际环境配置。debug-x86 的 Auto_debug、071_vision_27-x86-c2T75 与 071_vision_27-x86-c2T75-2 已用 `if(NOT OpenVINO_DIR)` 兜底。

## debug-x86/071_vision_27-x86-c2T75

这是一条独立的 T75 实时调试分支，x86_64 Ubuntu 22.04 与 NVIDIA Jetson Orin NX（aarch64 Ubuntu 22.04）都已编译运行。新小电脑从 clone 到编译、启动、udev 权限、可选 CAN 发送、实时窗口和模式按钮的完整步骤见 [该目录 README](debug-x86/071_vision_27-x86-c2T75/README.md)。

## debug-x86/071_vision_27-x86-c2T75-2

该目录由 C2T75 完整复制，新增“高转速四装甲目标保持车体中心瞄准、按预计命中时刻的装甲板位置延迟触发”的精准中心击打；工作台提供“瞄装甲板 / 瞄中心点 / 固定值发送”三模式。旧标定、坐标变换与 `io/` 通信实现保持不变。2026-12-30 按要求把 `auto_fire` 打开、中心模式门槛设为 0.39 转/秒（`precise_fire.min_angular_speed: 2.45` rad/s），EKF 平移/角速度噪声对齐哨兵3；没有额外停火联锁。后续按 017 包把 `gimbal_tolerance_deg` 调到 2.2°、`fire_pulse_ms` 调到 18 ms，并补齐 Session 诊断字段；在 i 上真实录制 019（3450 帧）验证四块板都触发（约 1.68 次/秒，`shoot=1` 118 帧），019 已导入工作台 **2-8-2**。2026-12-30 09:00 按用户确认把 `ekf_p0_diag` 最后三项 `r/l/h` 的 P0 设为 0，固定几何 `r=0.2 m、l=h=0`；实测 020：`r` 不再漂移、四块板都触发、约 1.96 次/秒、`shoot=1` 189 帧，020 已导入工作台 **2-8-3**。2027-01-01 取消精准回退：低转速、非四板、无目标或跟踪失效时保持当前姿态且不开火；门槛最终 2.30 rad/s、脉冲 5 ms；`precise_fire.min_fire_interval_s` 最终为 0.62 s（20:55 先设 0.60 s）；固定几何改为持久强制：Tracker 运行时把 `r/l/h` P0 清零，标定预设与工作台写回也强制归零，不再依赖避开标定按钮；开火选板先改为只从中心线左侧取离中心最近者，2027-01-02 02:33 又改为只取枪线右侧，云台仍锁中心；原哨兵2/3合并为单一“哨兵”按钮（现为参数1/哨兵1/果冻步兵/哨兵），哨兵 yaw 补偿角为 0.3°；新增 `restart_t75.sh`（含无 DISPLAY 自动 headless 和重编后 `(deleted)` 旧进程识别）。完整说明见 [该目录精准中心击打说明](debug-x86/071_vision_27-x86-c2T75-2/docs/C2T75-2-精准中心击打.md) 与 [版本说明](debug-x86/071_vision_27-x86-c2T75-2/版本说明.md)。

2027-01-02 00:51：按用户要求把 `standard` 的默认调试全部关闭并测速。`standard` 默认不再构造 SessionRecorder、关闭 CBoard 内部遥测，新增 `--benchmark` / `--no-tx` / `--recognition-only` 安全测速开关，仅 `--record` 时恢复录制；`mt_auto_aim_debug` 的默认路径不变。i 上 `standard` 与 `mt_auto_aim_debug` 均重新编译通过。无目标画面下，识别测速 51.99 fps（同步检测平均 18.93 ms），带真实 IMU、禁 CAN 发送测速 23.24 fps（IMU 等待 14.27 ms + 检测 27.89 ms）。结论：旧同步 `standard` 即使去调试也未达百帧，下一步需迁入双请求异步检测和独立命令线程。详见 [版本说明](debug-x86/071_vision_27-x86-c2T75-2/版本说明.md)。

2027-01-02 01:20：按用户要求取消精准开火的云台 pitch 门限，只判断 yaw。`Shooter::shoot_precise` 的 `gimbal_ready` 现在只检查 yaw 误差不超过 `gimbal_tolerance_deg`，pitch 误差继续写入诊断但不阻断；其他对准、收敛、稳定、最小间隔和每板一次逻辑不变。新增回归测试验证 pitch 超限可触发、yaw 超限仍阻断，i 上通过并重启 T75（PID 112175）。重启后 12 s CAN 捕获到 57 帧 `shoot=1`，触发帧 yaw 误差 0.405–0.596°、pitch 误差 2.123–2.336°。详见 [版本说明](debug-x86/071_vision_27-x86-c2T75-2/版本说明.md)。

2027-01-02 02:33：按用户要求把精准开火选板改为只取枪线右侧。`evaluate_center_line_alignment()` 只保留相对“目标中心 -> 枪口”有符号角误差 `>=0` 的板，再取绝对误差最小者；左侧板不进入开火资格。几何/精准开火测试通过并重启 T75（PID 27387）。重启后 20 s 内 CAN 捕获到 84 帧 `shoot=1`；1106 个有选中板的中心瞄准帧按预计命中时刻复算全部在枪线右侧，26 个 ready 帧和 7 个触发帧也全为右侧板。详见 [版本说明](debug-x86/071_vision_27-x86-c2T75-2/版本说明.md)。

2027-01-02 02:55：按用户“改回去，快点”要求，立刻把精准开火选板恢复为只取枪线左侧（有符号角误差 `<=0`，中心线为左边界）；右侧板重新被排除。测试通过并在 i 上重启 T75（旧 PID 27387 → 新 PID 46357）。此次只回退左右方向，yaw-only 云台门限、pitch 仅记录不阻断、0.62 s 间隔及其他门限不变。详见 [版本说明](debug-x86/071_vision_27-x86-c2T75-2/版本说明.md)。

2027-01-02 04:23：按用户“15改25”要求，把 `standard4_T75.yaml` 的普通目标 `max_temp_lost_count` 从 15 改为 25，前哨站 `outpost_max_temp_lost_count` 保持 75。前 25 个连续漏检帧保持 `temp_lost`，第 26 个连续漏检帧转 `lost`；首次漏检仍立即进入 `temp_lost`。i 重启 T75（旧 PID 56938 → 新 PID 67016），最新 run 已加载 25，NPU 正常，无录制占用。详见 [版本说明](debug-x86/071_vision_27-x86-c2T75-2/版本说明.md)。

2027-01-02 04:37：按用户要求，`Tracker` 允许连续漏 2 帧：前两帧用预测状态保持 `tracking`（`prediction_only`），第三帧才进入 `temp_lost`；主循环和 Shooter 增加 `allow_fire`/新鲜观测门，预测续航帧可继续云台瞄准但不新触发开火。新增状态机与 Shooter 回归测试全部通过。随后按用户要求停止曝光扫描，直接设置 `exposure_ms: 12.0`（相机回读 12000 µs），并把 `precise_fire.min_angular_speed` 按 0.45 转/秒设为 2.8274 rad/s；`max_temp_lost_count: 25` 保持。T75 重启为 PID 97363，最新 run 确认配置，NPU 正常。详见 [版本说明](debug-x86/071_vision_27-x86-c2T75-2/版本说明.md)。

2027-01-02 04:43：按用户“转速门槛直接关掉”，将 `precise_fire.min_angular_speed` 设为 0.0（`|w|>=0` 对所有四装甲目标成立），其余收敛、对准、yaw、settle 和 0.62 s 间隔门限不变；低速用例已改为必须进入中心瞄准并通过测试。随后按“曝光调11.5”将当前曝光和“哨兵”预设同步为 11.5 ms，相机回读 11500 µs。T75 重启为 PID 14836，最新 run 确认配置，监视服务已同步重启，无录制占用。详见 [版本说明](debug-x86/071_vision_27-x86-c2T75-2/版本说明.md)。

2027-01-02 05:13：按“曝光改为11ms”，当前曝光与“哨兵”预设从 11.5 ms 改为 11.0 ms，相机回读 11000 µs；哨兵1 仍 12.5 ms。重启 T75 后 PID 56957，最新 run 配置确认，监视服务已重载，无活动 Session。转速门槛保持 0.0，其他开火/跟踪参数未改。

2027-01-02 05:22：按“延迟改为100”，Aimer 的 `high_speed_delay_time` 与 `low_speed_delay_time` 从 0.015 s 同时改为 0.100 s（100 ms），`decision_speed: 8` 不变；曝光 11.0 ms、转速门槛 0.0 等保持。`precise_aim_test` 使用新配置通过，重启 T75 为 PID 72674，run 配置及最近 40 帧 `aimer.delay_s=0.100` 均确认，当前低速分支，`auto_fire: true`，无录制占用。

2027-01-02 05:27：按“改为700”，Aimer 的 `high_speed_delay_time` 与 `low_speed_delay_time` 从 0.100 s 同时改为 0.700 s（700 ms），`decision_speed: 8` 不变。`precise_aim_test` 通过，重启 T75 为 PID 82895，最新 run 配置及最近 30 帧 `aimer.delay_s=0.700` 均确认，当前低速分支，无录制占用。

2027-01-02 05:50：按“将曝光调为10.8”，当前曝光与“哨兵”预设从 11.0 ms 同步改为 10.8 ms，相机回读 10800 µs；哨兵1 仍 12.5 ms。重启 T75 为 PID 116134，最新 run 配置确认，监视服务已重载，无活动 Session。其余参数未改。
