# CHANGELOG（版本脉络）

> 约定（2026-12-04 起）：**每次代码改动都必须上传本仓库，并在此登记一条记录**，
> 写明：日期 / 从哪一版改的 / 改了什么 / 跑在哪台小电脑上 / 提交号。
> 每个版本目录内另有《版本说明.md》详述该版差异。

| 日期 | 版本 | 从哪版改 | 改了什么 | 运行机器 | 提交 |
|---|---|---|---|---|---|
| 2026-12-28 | `debug-x86/071_vision_27-x86-c2T75` | 上一提交 `321eb88` | 新增窗口“开始录制 / 结束录制”按钮与 `recording_control_port:9874`：SessionRecorder 增加 `recording_active()`/`start()`，T75 主线程按回环 UDP action 在**同一进程**开始/结束 Session；`session_recording.manual_start:true`。结束后窗口后台跑 `check_session.py` + `session_to_package.py` 到 `auto_runs`，显示 `AutoTuning_*.zip` 名字；录制中禁止模式/标定切换。`vision/debug/recording_active` 回读，`session_was_active` 防止 UI 停止的 Session 退出时重复打包。本机新增登录自启动的 `i_recordings_watcher.py`（SSH/SFTP）自动同步新 zip 到 `D:\RM\debug`。i 重连后构建成功（修过 session_config 变量），新二进制启动显示 manual_start=true、control UDP on 127.0.0.1:9874；用户已切固定值发送，录制按钮尚未实机点测。Windows 18 tests OK。 | i（x86_64 Ubuntu 22.04）实机 | 见本次提交 |
| 2026-12-28 | `debug-x86/071_vision_27-x86-c2T75` | 上一提交 `50e8aa4` | 把 `yaw_offset`/`pitch_offset` 纳入标定预设：参数1=-2.0/0.0，参数2=-177.5/0.0；切换按钮同时写入 `standard4_T75.yaml`（两条 aimer 补偿角）并用当前 YAML 的五个数组+两补偿角匹配按钮；当前 `standard4_T75.yaml` 的 `yaw_offset` 已改 -177.5、pitch_offset 0。文件已传到 i，但网线在 live apply 前断开，当前 T75 PID6099 仍为内存旧值 -2；待重连后发 UDP 9871 并 reload viewer。 | i（x86_64 Ubuntu 22.04，待生效） | 见本次提交 |
| 2026-12-27 | `debug-x86/071_vision_27-x86-c2T75` | 上一提交 `0902fba` | 新增“标定 参数1 参数2”按钮与 `configs/calibration_presets.yaml`：参数1=旧标定（yaw-87.85/pitch0.28/roll2.68，重投影0.1615px），参数2=新标定（yaw-178.13/pitch0.88/roll0.96，重投影0.0844px）。点击写入 `standard4_T75.yaml` 的标定块和 `calibration.yaml` 的 PnP 内参，再 SIGTERM→重启 T75；当前选中项按五项数组自动匹配。i 上已 reload viewer 显示按钮，未点按钮/未重启当前 T75（PID5044），16 tests OK。 | i（x86_64 Ubuntu 22.04）实机 | 见本次提交 |
| 2026-12-27 | `debug-x86/071_vision_27-x86-c2T75` | 上一提交 `539852b` | 新增 `require_status_feedback`（默认 true 保持原 0x100+0x101 校验；false 时仅 0x100 四元数也放行 feedback_valid/IMU/TX，弹速 0 回退 23 m/s）；仓库内置配置按 i 当前部署设为 `communication_enabled:true`、`fixed_command.enabled:false`、`require_status_feedback:false`、相对输出路径。i 上实机验证：重启后 0x100/0x101 都恢复，feedback valid，TX 18904→26517 帧，tx_failed 0，显示“TX 快照 · 已提交”。 | i（x86_64 Ubuntu 22.04）实机 | 见本次提交 |
| 2026-12-27 | `debug-x86/071_vision_27-x86-c2T75` | 上一提交 `50d1c0b` | 按用户提供的新 T75 标定更新 `configs/standard4_T75.yaml` 与 `configs/calibration.yaml` 的 `R_gimbal2imubody`、`R_camera2gimbal`、`t_camera2gimbal`、`camera_matrix`、`distort_coeffs`；重投影误差 0.0844 px，相机与理想偏角 yaw-178.13/pitch0.88/roll0.96 degree。 | 待换机编译验证 | 见本次提交 |
| 2026-12-27 | `debug-x86/071_vision_27-x86-c2T75` | `x86/071_vision_27-x86-c2` + `phase1_round6`/棋盘格/相机快照合并 | 新建独立 T75 实时调试目录：纯实时监视窗口（去掉历史回放）显示生成/实际 TX、补偿角、补偿前角、反馈；在线改补偿；无下位机仍发布上位机数据；`fixed_command` 无相机固定值模式 + 5 字段实时编辑；Yaw/Pitch 指令/TX/反馈曲线；“摄像头识别 / 固定值发送”按钮（改 YAML 并自动重启）；Large dt 标志可关；OpenVINO_DIR 可覆盖、MVS 缺传输库回落 bundled、split_video 补 yaml-cpp；仓库默认复现状态 `communication_enabled:false` + `fixed_command.enabled:true`、相对输出路径。| Jetson Orin NX aarch64（nvidia-desktop）实机 + VMware x86 编译/测试 | 见本次提交 |
| 2026-12-16 | `x86/071_vision_27-x86-c1` | `x86/071_vision_27-x86-01`（源码基线 `131c7b1`） | 新建完整实验目录；相机容量 1 改 `drop_oldest`，检测器改可替换最新 pending + 1 个独占 InferRequest；补齐主机 steady 时间戳、逐阶段丢弃/停止残留计数、异步输入所有权与停止清理；实验脚本关闭 Tracker 的 `dt>100ms` 强制 lost 并固定纯识别。继承模型/阈值/PnP/EKF 数学参数不变。NUC i 正式 9 轮 C1，Session/计数闭合。 | NUC i（原生 x86）；此前 VM 冒烟/对照 | `e198442` |
| 2026-12-16 | `x86/071_vision_27-x86-c2` | 同一 `071_vision_27-x86-01` 基线；业务源码与 C1 相同 | 新建独立目录；`run_phase1.sh` 选最多 2 个独占 InferRequest，保留一个最新 pending；乱序完成时只交付时间递增的结果，迟到丢弃单独计数。NUC i 正式 9 轮 C2：相对 C1 吞吐提高、同口径 Image Age 降低，但 9/9 轮达到 110°C 热上限；持续部署未验收。 | NUC i（原生 x86）；此前 VM 冒烟/对照 | `e198442` |
| 2026-12-06 | `x86/071_vision_27-x86-01` | 上一提交（e208401） | 候选保存策略可配置（`diagnostics_candidates`：top2/top10/all，默认 top10）：按置信度保存 TopN 并保证 kept 全在集合内；每帧写 `candidates_total`/`candidates_truncated`；无成功候选时保留前 N 个 NMS 候选。只影响记录，不改 NMS/检测。VM 10 帧回放验证：帧 2 total=18 recorded=10 truncated=8 | 虚拟机（x86） | 见提交历史 |
| 2026-12-06 | `x86/071_vision_27-x86-01` | 上一提交（4b05cff） | 常量诊断字段（网络形状/候选上限/截断数）改为每帧无条件删除（此前“该帧无候选”时会漏删）；相机实拍 133 s（2290 帧）验证：变量 328 条、check_rc=0、全部 PnP 有效 | 虚拟机（x86，CS 相机 DA5291286 实拍） | 见提交历史 |
| 2026-12-06 | `x86/071_vision_27-x86-01` | 上一提交（9116bc2） | 录制口径按 11 组确认调整：① 加各阶段耗时（等帧/帧龄/PnP/跟踪/发令/整帧，`timings_ms`）；② 删重复时间戳（`timestamps.host_receive_ns`、`camera_device_raw`）、每帧 `type/session_id/run_id`、`record.telemetry_written`；③ 检测器写 `input`（use_roi/roi/offset/scale/source）；④ 删常量诊断（网络形状/候选上限/截断数）；⑤ 检测加 `center_xy`、删 `corner_scores`；⑥ PnP 加 `yaw_raw_rad / yaw_world_rad`；⑦ 跟踪补 `state/target_count/target{name,type,jumped,isinit,model_armors}/ekf_P_diag/世界系中心速度`；⑧ 瞄准写 `aimer` 块（弹速/延迟/飞行时间/回退/高速分支/时刻/瞄准点）；⑨ 发令补 `horizon_distance_m` 与发弹判定参数；⑩ `imu` 补 `ypr_rad` | 虚拟机（x86，10 帧回放验证） | 见提交历史 |
| 2026-12-06 | `x86/071_vision_27-x86-01` | 上一提交（f423c00） | 保留候选按置信度降序重排（与 NMS 后的 detections 同序），新增 `detector.candidates[N].detection_index`；修复双板帧“候选1 ≠ 检测框1”（如帧 62：候选1=0.912 右板、检测框1=0.9706 左板） | 虚拟机（x86，10 帧回放验证） | 见提交历史 |
| 2026-12-06 | `debug-x86/Auto_debug` | 2026-12-05 版 | 指标改为多板覆盖+连续性（见下）；细网格 7曝光×8增益=56 组、每组 80 帧；补跑完成 56/56 组、112 实验 0 失败。最佳：3.75~5ms × 14~16.9dB（objective 0.12，≥2板帧占比 20%），全网格无任何≥5帧连续多板段 | 虚拟机（x86，CS 相机） | `fcf02f3` |
| 2026-12-06 | `x86/071_vision_27-x86-01` | 上一提交（21fd229） | 录制前裁剪 `detector.candidates`：**每帧只保留一个候选**——有 `status=kept` 就保留（一帧两块板时多个）；没有成功候选时，只有 `reason=nms_suppressed` 才保留分数最高的那个；其它情况清空候选但 `counts.*` 不动；新增 `detector.candidates_recorded`。`vision.jsonl` 变量数 724 → 146 | 虚拟机（x86，10 帧回放） | 见提交历史 |
| 2026-12-05 | `x86/071_vision_27-x86-01` | 上一提交（0843570） | ① `mt_auto_aim_debug` 合并跟随/纯识别为**单一路径**：始终 检测 → PnP → EKF，CAN/IMU 可用才接 Aimer/CommandGener 发送，不可用自动降级为“只录制不发”；`recognition_only` 仅表示“不接控制硬件”，`--video` 也能走同一条路径；② 每帧把**每个检测框**的 PnP 结果写进 `vision.jsonl` 的 `pnp` 块（`detections[]` 与 `detection` 别名：`xyz_in_camera_m` / `xyz_in_gimbal_m` / `ypr_in_gimbal_rad` / `reprojected_corners_xy` / `error_px` / `valid`），数据来自 `Solver::solve` 当帧解算（`Armor` 新增 pnp_ok / xyz_in_camera / reprojected_corners / reprojection_error_px）；③ SessionRecorder 接入该单一路径，Session 不再只有纯识别模式才有 | 虚拟机（x86，CS 相机 DA5291286） | `f0cebbb` |
| 2026-12-05 | `x86/071_vision_27-x86-01` | 上一提交（f0cebbb） | 合并路径下 Session 的 capture/process 时间戳只取一次，修复 CSV 与 JSONL 的 process timestamp 不一致（`check_session` 逐帧报 “process timestamp differs between CSV and JSONL”）。VM 重编通过（`mt_auto_aim_debug`、`standard` 均 100%）；用 12-04 场 `raw_camera.avi` 回放 10 帧验证：`frames=10 detections=12 pnp_valid=12/12`、`check_session` PROBLEMS 0 / check_rc=0、包导出成功，`pnp.detection.error_px` 0.43 px、`xyz_in_camera_m` z≈2.358 m，与工作台旧版离线补算结果一致 | 虚拟机（x86，回放验证） | `21fd229` |
| 2026-12-05 | `debug-x86/Auto_debug` | 未改代码 | 核对结论：Auto_debug 的 PnP 本来就在“实验回放”时由录制器按检测角点现算并写入 `tables/detections.csv`（`pnp_valid / pnp_x1..y4 / pnp_error_px / pnp_tx,ty,tz`，相机系）。它没有 IMU/CAN、也没有外参，写不出 `xyz_in_gimbal`；相机系结果即为该工具的正确口径，与工作台新字段同源（同一套 IPPE + 56/135/230 mm 模型） | 虚拟机（x86 调试线） | 同上 |
| 2026-12-04 | `x86/071_vision_27-x86-01` | 上一提交（b95bbdd） | mt_auto_aim_debug 纯识别模式接入 SessionRecorder（vision.jsonl + frames.csv + raw_camera.avi + session_info.json），退出时自动 check_session + session_to_package 导出工作台 AutoTuning zip；standard4.yaml 采用 AutoTuning_20261204_221721 最优参数（曝光 10ms / 增益 6dB / min_confidence 0.85 / 传统修角关 / ROI 开）+ session_recording 块 + pnp_calibration | 虚拟机（x86，CS 相机 DA5291286 实测） | 见提交历史 |
| 2026-12-04 | `x86/071_vision_27-x86-01` | I 版 `sp_25-main-3-03` | ① 所有编号机器人（哨兵/1~5号）统一 4 块小装甲板，半径差/高度差固定 0（复用 4 小板路径，大板类一律按小板）；② `standard` 重写为无 debug 完整干净流程：去掉显示窗口与 Plotter 遥测，保留向下位机发送命令，每帧全量记录（时间/上位机发送/中间量/下位机反馈/各步耗时）到 Session，退出自动导出工作台 `AutoTuning_*.zip`；③ 复用 debug 线 session_recorder/check_session/session_to_package | x86（I / i-aimbot） | 见提交历史 |
| 2026-12-04 | `debug-x86/Auto_debug` | 上一版 Auto_debug | 同步机器人几何：编号机器人 4 块小装甲板、半径差/高度差固定 0 | 虚拟机（x86 调试线） | 同上 |
| 2026-12-03 | 全仓库 | I 版 | 同步 VM 侧 auto_debug/debug 入口脚本与 session_to_package.py 进 debug 线；清理重复副本 | — | `1092584` |
| 2026-12-03 | 三线初版 | — | 按 x86/arm/debug(x86) 三线归档 + 各版与开源差异说明；修复 I 版 target.cpp 误改并重编验证 | — | `86b38bf` |

## 版本血缘总图

```
开源 sp_vision_23(Python) → sp_vision_24(C++) → sp_vision_25(开源)
      ├── x86 主线：sp_vision_25-main-3(舵轮) → sp_25-main-3-03(I) → 071_vision_27-x86-01
      │                                                  ├─→ 071_vision_27-x86-c1（1 请求）
      │                                                  └─→ 071_vision_27-x86-c2（2 请求）
      ├── arm 线：  sp_25-main-3-02(上科大 AX650)
      └── debug(x86)线：Debug01 → Auto_debug(自动寻参+会话录制)
                         └─► 071_vision_27-x86-c2T75(T75 实时监视+固定值)
```

详见根目录 [代码脉络图.md](代码脉络图.md) 与 [版本差异详解.md](版本差异详解.md)。
