# CHANGELOG（版本脉络）

> 约定（2026-12-04 起）：**每次代码改动都必须上传本仓库，并在此登记一条记录**，
> 写明：日期 / 从哪一版改的 / 改了什么 / 跑在哪台小电脑上 / 提交号。
> 每个版本目录内另有《版本说明.md》详述该版差异。

| 日期 | 版本 | 从哪版改 | 改了什么 | 运行机器 | 提交 |
|---|---|---|---|---|---|
| 2026-12-04 | `x86/071_vision_27-x86-01` | 上一提交（b95bbdd） | mt_auto_aim_debug 纯识别模式接入 SessionRecorder（vision.jsonl + frames.csv + raw_camera.avi + session_info.json），退出时自动 check_session + session_to_package 导出工作台 AutoTuning zip；standard4.yaml 采用 AutoTuning_20261204_221721 最优参数（曝光 10ms / 增益 6dB / min_confidence 0.85 / 传统修角关 / ROI 开）+ session_recording 块 + pnp_calibration | 虚拟机（x86，CS 相机 DA5291286 实测） | 见提交历史 |
| 2026-12-04 | `x86/071_vision_27-x86-01` | I 版 `sp_25-main-3-03` | ① 所有编号机器人（哨兵/1~5号）统一 4 块小装甲板，半径差/高度差固定 0（复用 4 小板路径，大板类一律按小板）；② `standard` 重写为无 debug 完整干净流程：去掉显示窗口与 Plotter 遥测，保留向下位机发送命令，每帧全量记录（时间/上位机发送/中间量/下位机反馈/各步耗时）到 Session，退出自动导出工作台 `AutoTuning_*.zip`；③ 复用 debug 线 session_recorder/check_session/session_to_package | x86（I / i-aimbot） | 见提交历史 |
| 2026-12-04 | `debug-x86/Auto_debug` | 上一版 Auto_debug | 同步机器人几何：编号机器人 4 块小装甲板、半径差/高度差固定 0 | 虚拟机（x86 调试线） | 同上 |
| 2026-12-03 | 全仓库 | I 版 | 同步 VM 侧 auto_debug/debug 入口脚本与 session_to_package.py 进 debug 线；清理重复副本 | — | `1092584` |
| 2026-12-03 | 三线初版 | — | 按 x86/arm/debug(x86) 三线归档 + 各版与开源差异说明；修复 I 版 target.cpp 误改并重编验证 | — | `86b38bf` |

## 版本血缘总图

```
开源 sp_vision_23(Python) → sp_vision_24(C++) → sp_vision_25(开源)
      ├── x86 主线：sp_vision_25-main-3(舵轮) → sp_25-main-3-03(I) → 071_vision_27-x86-01
      ├── arm 线：  sp_25-main-3-02(上科大 AX650)
      └── debug(x86)线：Debug01 → Auto_debug(自动寻参+会话录制)
```

详见根目录 [代码脉络图.md](代码脉络图.md) 与 [版本差异详解.md](版本差异详解.md)。
