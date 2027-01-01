# Auto_debug：相机 + YOLO 联合自动寻参

## 位置

- Windows 源码：`D:\RM\debug\Auto_debug`
- 原始参考工程：`D:\RM\debug\sp_25-main-3-03`（保持原始，不修改）
- VM 开发/运行：`~/Debug/Auto_debug`（由 `Auto_debug` 源码编译）

## 运行

```bash
cd ~/Debug/Auto_debug
./build/auto_debug --config configs/auto_tuning.yaml
```

- 只用海康相机 SDK + 原工程 OpenVINO YOLO，不链接/不调用 CAN、云台、发射。
- 相机参数：曝光、增益通过 MVS SDK 设置并读回确认；白平衡在建库时锁定（BalanceWhiteAuto=OFF）。
- `enemy_color` 可在 `auto_tuning.yaml` 顶层设置（red/blue）；空值沿用 `yolo_config`。
- 镜头光圈/对焦是手动的，程序不伪装自动调节。
- 参数空间过大时按预算均匀选取，跳过项写入 `parameter_space.json`；`max_* = 0` 时跑完整网格。
- 中断后重跑会复用最新未完成的数据包（无 `manifest.json` 且有 `state.json`），
  且会校验曝光/增益/YOLO 阈值与缓存记录一致，避免参数改过后错误复用视频。
- 日志逐行 flush，进程被中断也不会丢掉最后几条关键日志。
- 结束前恢复实验前曝光/增益并读回；失败写 ERROR 日志。

## 输出

```text
auto_runs/AutoTuning_YYYYMMDD_HHMMSS/
├── manifest.json
├── camera_info.json
├── parameter_space.json
├── captures.json / experiments.json / state.json
├── videos/capture_0001.avi
├── videos/capture_0001/frame_0000.jpg ...   # 工作台逐帧播放/叠加用
├── tables/
│   ├── all_experiments.csv / all_experiments.xlsx
│   ├── capture_parameters.csv
│   ├── recognition_parameters.csv
│   ├── image_stats.csv
│   ├── frame_metrics.csv
│   └── detections.csv
├── results/ranking.json / best_parameters.json / metrics.json
├── annotations/ground_truth.json
└── logs/auto_debug.log / failures.json
```

同一采集只保存一份 AVI；多个 YOLO 参数实验复用同一视频和帧目录。
ZIP 为同目录下 `AutoTuning_YYYYMMDD_HHMMSS.zip`。

## PnP 重投影（2026-11-20 起）

`detections.csv` 每行新增这些列（关闭 PnP 时为空）：

| 列 | 含义 |
|---|---|
| `pnp_valid` | 重投影误差 ≤ `pnp_max_error_px` 且 `tvec.z > 0` |
| `pnp_x1..pnp_y4` | 4 个角点经 PnP 位姿投影回图像的坐标 |
| `pnp_error_px` | 4 点平均重投影误差（像素） |
| `pnp_tx / pnp_ty / pnp_tz` | 装甲板中心在相机系的位置（米） |

只做图像系重投影：相机内参 + 56 mm 灯条、135 mm（小）/ 230 mm（大）装甲宽度，
**不需要 IMU、云台外参或 CBoard**。配置在 `configs/auto_tuning.yaml`：

```yaml
pnp_enabled: true
pnp_calibration: configs/calibration.yaml
pnp_max_error_px: 5.0
```

包根目录会写 `pnp_info.json`（内参、畸变、模型尺寸、方法），便于复核；
`all_experiments.csv` 增加 `pnp_attempts`、`pnp_valid_count`、`pnp_valid_ratio`、
`pnp_mean_error_px`。Workbench 的自动寻参页用绿色画 PnP 框，并在“当前实验”里显示
误差均值和最大值。

已有包不重采也能补：`python3 tools/add_pnp_offline.py`（默认补
`AutoTuning_20261120_000442`，先备份 `detections.csv.before_pnp`）。脚本会同时回填
`all_experiments.csv` 的四个汇总列并写 `pnp_info.json`；已带 `pnp_*` 列的包复用现有
结果，不会重复追加列。2026-11-20
包的 19002 个检测全部解出：中位 0.86 px、p95 1.44 px、最大 2.62 px。

注意：4 个共面点本身就能被 PnP 精确拟合，所以“绿框和检测角点贴合”只说明角点顺序、
类型和内参自洽，**不能反推标定精度**；标定要看不同距离下解出的尺寸一致性或棋盘格残差。

## 2026-11-23 双距法标定（最终）

- 相机 **MV-CS016-10UC**（serial `DA5291286`）+ 6 mm 镜头；卷尺基准为**镜头前端面**。
- D1 = 0.600 m → PnP z1 = 0.6429 m；D2 = 1.200 m → z2 = 1.2458 m（各 20 帧中位，
  60 cm 3 段、120 cm 4 段有效，其余段因 VMware USB `0x80000007` 掉线未参与）。
- 模型 `z = (D + d) / k`：**k = 0.995333，d = 0.0399 m**（光心在镜头前端面后约 40 mm）。
- f：`1761.000817 → 1752.782226`、`1759.939776 → 1751.726137`；cx/cy/畸变不变。
- 同一批 60/120 cm 数据下三版内参对比（`z - d` 应等于 0.600/1.200）：

  | 内参 | fx / fy | z@60 | z@120 | 扣 d 后 60/120 |
  |---|---|---|---|---|
  | 棋盘格原版 | 1730.23 / 1729.19 | 0.6317 | 1.2240 | 0.5918 / 1.1841 |
  | 1 m 中间版 | 1761.00 / 1759.94 | 0.6429 | 1.2458 | 0.6030 / 1.2059 |
  | 双距法（当前） | 1752.78 / 1751.73 | 0.6399 | 1.2399 | 0.6000 / 1.2000 |

- 备份：`calibration.yaml.bak_20261123_1mtrim`（棋盘格原版）、
  `calibration.yaml.bak_20261123_1mtrim_before_twopoint`（1 m 中间版）。
- 2026-11-20 那批（MV-CA016-10UC，19002 个检测，中位 0.9825 m）的 1 m 尺度修正是中间过程，
  已被双距法取代。
- 注意：双距法只定 f 的尺度和光心偏移，不替代棋盘格对畸变/cx/cy 的标定；`d` 依赖
  “从镜头前端面量”的前提，需用镜头实际长度核对（若前端面到 C 口法兰不足 40 mm，
  光心不会落在法兰后面，说明基准或型号要再确认）。120 cm 四段 z 极差 37 mm，
  对应 k 约 ±1.7%；要更稳可补第三个距离做最小二乘。
- 详细记录与数据包：`D:\RM\debug\Auto_debug\calib_20261123\`（REPORT.md + 两个 ZIP）。

## 指标

- 图像：平均亮度、过曝比例、Laplacian、Tenengrad。
- 检测：平均/中位置信度、空检率、推理均值/p95。
- 无 GT 时 `precision/recall/f1/corner_error` 为空，`gt_available=false`；
  `objective_score = 0.6 × multi_plate_rate + 0.4 × multi_plate_streak5_rate`，
  其中 `multi_plate_rate` 是至少 2 块装甲板的帧占比，`multi_plate_streak5_rate`
  是处于 ≥5 帧连续多板段内的帧占比；该分数奖励多板覆盖与连续性，
  仅作启发式排序，不是精度。
- `max_captures/max_experiments` 设为 0 时跑完整配置网格；设为正数才按预算抽样，
  被跳过的值写入 `parameter_space.json`，不会静默丢弃。
- 如果所有实验的 `detection_positive=false`，`best_parameters.json` 不给出最佳候选，
  而是写明“没有任何检测到装甲的实验”，避免把全零结果当成最优。
- 本工具是**离散网格搜索**，不保证连续空间全局最优；需要更细时在 YAML 中增加
  曝光/增益/阈值采样点（或分阶段先粗后细），程序不会自行猜测未采样的点。
- 有 GT 的接口已保留，但当前 Auto_debug 未实现 GT 匹配评分（需后续补）。

## 工作台

1. 打开 AutoAim Workbench → 顶部「⚙ 自动寻参」。
2. 「导入 ZIP」选择 `AutoTuning_*.zip`。
3. 左侧视频逐帧/播放，右侧显示采集参数和当前实验；下方是全部实验表。
4. 点击表格行切换采集/实验；检测框和角点叠加在帧上。
5. 导入重复包时按 `package_id` 复用，不会重复复制视频。

工作台不连接虚拟机、不控制相机、不启动实验，只读本地解压后的数据包。

## 本机实测（2026-11-13）

- 相机：Hikrobot `MV-CA016-10UC`，序列号 `00J67375798`，1440×1080。
- SDK 读回曝光范围 15–9,999,723 µs、增益 0–17.02 dB；设置/读回成功。
- 采集帧率：约 **24–30 fps**。根因是原先每帧在全分辨率上计算
  Laplacian/Tenengrad（CV_64F），单帧几百毫秒；改为 1/3 降采样统计、
  AVI/JPEG 编码移到采集之后、队列 4 帧后恢复。
- 暗场验证：20 ms / 10 dB 与 50 ms / 17 dB 都没有检出；
  **80 ms / 17 dB 检出 2 个装甲**（目标分 0.112），确认是曝光余量问题。
- 粗到细：默认 5×5 粗网格 + 1 级中点 → 9×9 = 81 段采集。
- `use_traditional: false` 基线 `AutoTuning_20261113_084045`：80/81 段成功、320 组实验、
  81 组检测为正；最佳 `capture_80_rec_1`：80 ms / 15.51 dB，目标分 0.786。
- `use_traditional: true` 重采 `AutoTuning_20261113_090715`：**81/81 段成功、324 组实验、
  248 组检测为正**；最佳 `capture_33_rec_4`：**22.5 ms / 11.99 dB / conf 0.5 /
  min_conf 0.6**，目标分 **0.958**。
- 传统修角开启时，`detector_.detect` 会二次修正 YOLO 4 个角点，再重算 bbox；
  因此 Workbench 的蓝框/黄框会与 `use_traditional: false` 的包不同，也更接近
  `mt_auto_aim_debug` 的检测层。它仍然没有 PnP 重投影框。
- 无 GT：Precision/Recall/F1 仍为空，页面显示“无 GT”，未用平均置信度冒充。
- 相机参数恢复成功（30 ms / 10.016 dB）。
- 传统修角路径中的 `cv::imshow` 已在 Auto_debug 副本中注释，避免无头运行 GTK 崩溃。

## 已知限制

- Auto_debug 未实现 GT 匹配，因此真实场景的 Precision/Recall/F1 仍为空；
  需要提供 `annotations/ground_truth.json` 后扩展评分。
- VM 当前实际采集帧率约 1.25 fps，尚未定位是 USB 透传还是 SDK 配置；表格记录真实值。
- 工作台已实现导入、逐帧/播放、参数表、排序/筛选/分页/导出、行跳转、检测叠加；
  尚未实现列显示/隐藏、按采集/YOLO 分组折叠、多选对比、PlotJuggler 曲线分析。
- 检测叠加使用逐帧 JPEG；AVI 仍保留作原始视频。

## Tracker / EKF 参数

`standard3.yaml` 与 `auto_yolo.yaml` 的 tracker 段现有 14 个可调键：原有 7 个噪声 + 3 个状态机帧数，加上本轮配置化的 `ekf_p0_scale`（P0 整体缩放）、`nis_threshold`、`nis_window`、`bad_converge_ratio`。默认值与旧版硬编码一致，不写这些键时行为不变。

- 逐项说明、取值范围与校验规则：`TRACKER_PARAMS.md`
- 寻参实验设计（重放、真值、指标、网格）：`D:\RM\tracker_寻参方案\tracker_寻参实验设计.md`
