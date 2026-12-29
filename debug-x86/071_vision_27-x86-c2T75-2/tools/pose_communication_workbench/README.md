# 071 · T75 实时姿态通信监视

显示 `mt_auto_aim_debug` 正在发生的实时数据，不提供离线视频或历史回放；提供窗口按钮控制
Session 录制（视频 + 参数）。窗口独立于视觉程序；关闭窗口不会停止 `mt_auto_aim_debug`。

## 窗口显示什么

| 界面 | 来源 | 说明 |
|---|---|---|
| 上位机 → 下位机 | `project/tx` 快照 | 最近一次 CBoard 成功提交的 TX：Yaw/Pitch、control、shoot、age、原始 CAN ID/DLC/字节。没有成功提交时，大号数值改用当前生成的上位机计算结果并标注“未发送”，不会只显示空白。 |
| 当前生成（含补偿） | `vision/debug` | 命令线程刚生成的命令角及 control/shoot、水平距离，不代表已经写入 CAN。 |
| 补偿角 · 实时修改 | `vision/debug` 的 Aimer 回读 + 两个输入框 | 输入框是本次希望生效的 Yaw/Pitch 补偿角；“生效值”是 `mt_auto_aim_debug` 回读出的正在使用的值。 |
| 没加补偿角前 | `Aimer::debug.pre_comp_*` | 由 Aimer 直接给出的命令瞄准角（已含弹道解算），未加 `yaw_offset` / `pitch_offset`；不是纯几何视线角。 |
| 当前下位机 → 上位机 | 直接 CAN 四元数或 `project/feedback` | Yaw/Pitch/Roll、弹速、mode、shoot_mode 等。没有有效反馈就显示“没有下位机”；上位机生成、补偿前角度和 TX 仍照常显示。 |

“上位机 → 下位机”的大号数值只有在说明为 **TX 快照 · 已提交** 时才是实际提交给 CAN 的
最近一帧；“这是上位机计算结果（未发送）”/“通信关闭”都只是待发送或仅用于预览的值。
`fixed_command.enabled: true` 时程序不经过相机和目标，仍向本窗口发布固定命令遥测；
窗口显示、TX 快照和 CAN 编码与正常模式一致。

窗口下部的 **固定值发送** 区有 `control`、`shoot`、`Yaw`、`Pitch`、`距离` 五个可编辑字段；
改动即向 `127.0.0.1:fixed_command_port`（默认 9872）发回环 UDP JSON，运行中的固定模式
T75 在下一轮（约 2 ms）使用新值。`取当前生成值` 把当前有效生成命令复制到这五个字段。
下方两张实时曲线图分别显示 Yaw、Pitch 的 **指令 / 实际 TX / 下位机反馈** 三组曲线（最近
约 12 s）：蓝色指令来自 `vision/debug`；紫色实际 TX 来自 `project/tx`；绿色反馈来自
`project/feedback`。没有下位机时只有指令曲线，不代表已实际发送。

窗口右上角有 **瞄装甲板**、**瞄中心点**、**固定值发送** 三个按钮。点击会先改
`configs/standard4_T75.yaml`：前两者把 `fixed_command.enabled` 设为 false，
并分别把 `precise_fire.enabled` 设为 false / true；固定值发送只把 `fixed_command.enabled` 设为 true。
然后 SIGTERM 当前单实例 T75，等进程退出后按新模式重新启动（相机瞄准模式带
`--disable-dt-gap-reset`，仅当 `communication_enabled:false`）。所以按钮切换会重启 T75、
重新初始化；当前有多个 T75 实例时拒绝切换。切到固定值发送后 `fixed_command_port` 会监听
9872，新的固定值输入和曲线随即可用。

右上角还有 **标定 参数1 哨兵1 果冻步兵 哨兵2 哨兵3** 五个可选中按钮，预设数值在 `configs/calibration_presets.yaml`：

- **参数1**：旧标定，相机偏角 yaw-87.85 / pitch0.28 / roll2.68 degree，重投影误差 0.1615 px；
  `yaw_offset=-2.0°`、`pitch_offset=0.0°`。
- **哨兵1**（原哨兵/参数2）：2026-12-29 新标定，相机偏角 yaw0.70 / pitch1.49 / roll0.65 degree，
  重投影误差未提供；`yaw_offset=0.1°`、`pitch_offset=0.48°`。
- **果冻步兵**（参数3）：新标定，相机偏角 yaw0.44 / pitch0.48 / roll0.84 degree，
  重投影误差 0.1077 px；`yaw_offset=0.44°`、`pitch_offset=0.48°`，曝光 10 ms、增益 6 dB。
- **哨兵2**（参数4）：与哨兵1同标定、同补偿角和同调参，只把编号机器人 EKF 初始协方差对角线
  `ekf_p0_diag` 改为 `[0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.05, 4.0, 0.0009, 0.0001, 0.0001]`；
  最后两项 `l` 半径差 / `h` 高度差保持 `0.0001` 先验；过程噪声改为
  `ekf_linear_accel_var=0.25`、`ekf_angular_accel_var=4.0`；其余三个预设保持旧值
  `[1, 64, 1, 64, 1, 64, 0.4, 100, 1, 0.0001, 0.0001]` 和 `100 / 400`。
- **哨兵3**（参数5）：与哨兵2完全相同，只把 `ekf_p0_diag` 中的 r 初始方差从 `0.0009` 收紧到
  `0.0004`（σ 3 cm→2 cm），用于测试微微俯视时抑制半径塌缩。
- 每个预设还包含调参字段 `exposure_ms`、`gain`、`min_confidence`、`score_threshold`、
  `nms_threshold`、`use_traditional`、`use_roi` 和三项 EKF 配置。**哨兵1 / 哨兵2** 使用 2026-12-28 i 机
  `AutoTuning_20261228_024740` 最优值：`exposure_ms=12.5`、`gain=16.908899307250977`、
  `min_confidence=0.75`（保持原值）、`score_threshold=0.2`、`nms_threshold=0.3`、
  `use_traditional=false`、`use_roi=false`。**参数1** 保留修改前基线（10 ms / 6 / 0.75 /
  score 0.7 / nms 0.3）。

点击会改写 `configs/standard4_T75.yaml` 的 `CALIBRATION_PRESET_BEGIN/END` 块及
`yaw_offset`/`pitch_offset`、上述调参字段和三项 EKF 配置，并更新 `configs/calibration.yaml` 中的内参/畸变/
`R_gimbal2imubody`，然后同样 SIGTERM 当前单实例 T75 并重启（标定只在启动时载入）。
五个按钮互斥，选中项由当前 YAML 的五个标定数组、两项补偿角、调参字段和三项 EKF 配置与预设逐项比对决定；如果当前值
是手改的其他标定，五个按钮都不选中。`detecting` 连续漏 2 帧才 `lost` 是 tracker 的全局逻辑，
三版哨兵都使用。和模式切换共用同一个“正在切换”
锁，多个实例时同样拒绝。`configs/calibration_presets.yaml` 在项目根目录下按
`--config` 同目录查找。

所有角度在界面上按度显示。模块名里的 `yaw_offset`、`pitch_offset` 含义与 `tasks/auto_aim/aimer.cpp` 一致：
`yaw = atan2(y,x) + yaw_offset`，`pitch = -(trajectory.pitch + pitch_offset)`。

## 自动出现与手动打开

工程在 `~/aimbot/071_vision_27-x86-c2T75-2` 时，在项目根目录执行一次即可启用桌面登录联动：

```bash
systemctl --user enable --now "$PWD/tools/pose_communication_workbench/t75-pose-watch.service"
# 只显示或置前窗口（不会启动视觉程序）
systemctl --user reload t75-pose-watch.service
systemctl --user status t75-pose-watch.service --no-pager
journalctl --user -u t75-pose-watch.service -n 20 --no-pager
```

也可以单独打开：

```bash
cd ~/aimbot/071_vision_27-x86-c2T75-2
python3 tools/pose_communication_workbench/pose_communication_workbench.py \
  --config configs/standard4_T75.yaml
```

需要图形桌面、Python 3.10+、PyQt5 和 PyYAML。`--offline` 只用于空界面调试，不启动接收线程。

联动窗口按 T75 进程打开的本地 UDP 发布端口筛选遥测。直接启动界面则接收本机
`127.0.0.1:9870`。

## 实时修改补偿角

窗口右下角的 **Yaw 补偿 / Pitch 补偿** 输入框可直接改数值（方向键或鼠标微调也行）。
每改一次，窗口向 `127.0.0.1:9871` 发送一条回环 UDP JSON，例如：

```json
{"yaw_offset_deg": -1.5, "pitch_offset_deg": 0.25}
```

`mt_auto_aim_debug` 的 `LiveOffsetServer` 收到后立即更新 Aimer 的 `yaw_offset_` /
`pitch_offset_`，下一次命令线程迭代（约 2 ms）就使用新补偿角，不需要重启程序。
“生效值”与“当前生成（含补偿）”会随下一包遥测更新；“没加补偿角前”不会变。

- 该修改**只作用于当前运行**，不会写回 `configs/standard4_T75.yaml`。要永久保存，请自己改 YAML 的
  `yaw_offset` / `pitch_offset` 后重启或下次启动使用。
- “恢复启动时 YAML”把输入框恢复为窗口启动时读到 `configs/standard4_T75.yaml` 的值并立即发送。
  “清零”把两个补偿都设为 0 并立即发送。
- 端口由 `configs/standard4_T75.yaml` 的 `live_offset_port` 配置，默认 9871；只绑定 `127.0.0.1`。
- 如果 T75 没有运行或没有启动 `LiveOffsetServer`，UDP 发送不会报错，但“生效值”不会变。
  若端口绑定失败，T75 日志会有 `[live_offsets] disabled`，视觉主流程仍继续运行。

## 没有下位机时

`configs/standard4_T75.yaml` 的 `communication_enabled` 只决定是否打开 CAN 并尝试发送。
以下情况仍会创建 Aimer/Shooter/命令生成线程并继续向监视窗口发布上位机数据：

- `communication_enabled: false`；
- `can0` 不存在、CBoard 初始化失败；
- CBoard 初始化成功但下位机反馈超时。

没有下位机时界面反馈区显示“没有下位机”。此时 Aimer 使用单位姿态占位、弹速采用
Aimer 的 fallback（<14 m/s 时按 23 m/s）；这些只是上位机可用数据，不代表实测姿态。
`recognition_only: true`、`--recognition-only` 或 `--video` 仍会按原语义关闭上位机命令生成。

## 窗口录制与打包

窗口上方有 **开始录制 / 结束录制** 按钮。`standard4_T75.yaml` 的
`session_recording.manual_start: true` 时，T75 启动后不会自动开录，点“开始录制”才创建
`sessions/<session_id>/`（`raw_camera.avi` + `frames.csv` + `vision.jsonl` + `events.jsonl`）。
点击通过回环 UDP `recording_control_port`（默认 9874）发送 `{"action":"start"}` /
`{"action":"stop"}`。`manual_start` 为 false 时按钮禁用。

点“结束录制”后，窗口等 `vision/debug/recording_active` 变为 false，再在后台运行
`tools/check_session.py` 和 `tools/session_to_package.py`，结果在 `auto_runs/` 生成
`AutoTuning_<session_id>.zip`；按钮下方标签显示 **已打包：<zip 文件名>**。打包在窗口的
后台线程里进行，不阻塞界面，也不停止 T75。T75 侧录制状态由
`vision/debug/recording_active` 回读；窗口重启时若 T75 仍在录制，会自动进入“录制中”。

录制中模式/标定按钮会被拒绝，避免中断 Session；固定值发送模式没有 Session，窗口会提示
先切到“瞄装甲板”或“瞄中心点”。开始录制失败（例如旧二进制没有 control 端口）会在约 2.5 s 后提示
“没有收到录制状态”；打包失败会显示 `check_session` / `session_to_package` 的错误。

## 自检

```bash
cd ~/aimbot/071_vision_27-x86-c2T75-2/tools/pose_communication_workbench
python3 -m py_compile *.py
python3 pose_communication_workbench.py --self-test
QT_QPA_PLATFORM=offscreen python3 -m unittest -v
```

旧的历史回放实现（`records.py` 等）已不进入实时监视窗口。Session/ZIP 仍由
`mt_auto_aim_debug` / `tools/session_to_package.py` 生成，窗口只发送录制控制和后台调用校验/打包。
