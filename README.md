# RM-071-2027 视觉代码仓库

071 战队 RoboMaster 2027 视觉组代码归档。基于开源 [TongjiSuperPower/sp_vision_25](https://github.com/TongjiSuperPower/sp_vision_25)（25 赛季视觉算法）改进，按 **x86 / arm / debug(x86)** 三条线分目录保存。

## 目录结构

```
RM-071-2027/
├── x86/                         # x86 主线（x86 小电脑）
│   ├── sp_vision_25-main-3/     # 舵轮 rm-071（最早实机版）+ 与开源差异.md
│   ├── sp_25-main-3-03/         # I / i-aimbot（上一版）+ 与开源差异.md
│   └── 071_vision_27-x86-01/    # 当前版：4 块小板几何 + 干净 standard + 全量记录 + 工作台包 + 版本说明.md
├── arm/                         # ARM 线（AX650 小电脑）
│   └── sp_25-main-3-02/         # 上科大 AX650（aarch64）+ 与开源差异.md
├── debug-x86/                   # 调试线（虚拟机，x86）
│   └── Auto_debug/              # 相机+YOLO 自动寻参 + 会话录制 + 与开源差异.md
├── CHANGELOG.md                 # 版本脉络：每次改动从哪版改/改了什么/跑在哪台/提交号
├── 代码脉络图.md                 # 全仓库血缘/分类/重复副本总图
└── 版本差异详解.md               # 主线各版逐文件差异
```

## 血缘

```
开源 sp_vision_23(Python) → sp_vision_24(C++) → sp_vision_25(开源)
      ├── x86 主线：sp_vision_25-main-3(舵轮) → sp_25-main-3-03(I) → 071_vision_27-x86-01(当前)
      ├── arm 线：  sp_25-main-3-02(上科大 AX650)
      └── debug(x86)线：Debug01 → Auto_debug(自动寻参 + 会话录制)
```

- 每个版本目录内附《与开源 sp_vision_25 的差异.md》，写明该版相对开源新增/修改了哪些文件、改了什么、有什么用；《版本说明.md》写明从哪版改的。
- 主线各版之间的逐文件差异见《版本差异详解.md》。
- **脉络规范**：以后每次代码改动都上传本仓库，并在 [CHANGELOG.md](CHANGELOG.md) 登记（日期/从哪版改/改了什么/跑在哪台/提交号）。

## 构建

Linux x86_64 / aarch64，依赖：C++17、OpenCV、OpenVINO CPU Runtime、Eigen、fmt、spdlog、yaml-cpp、nlohmann_json、Ceres、libusb。

```bash
cmake -S . -B build-native
cmake --build build-native --target mt_auto_aim_debug -j2
```

注意：主线三版 CMakeLists 硬编码 `OpenVINO_DIR=/opt/intel/openvino_2024.6.0/runtime/cmake/`，若目标机 OpenVINO 装在别处（如 `/usr/lib/cmake/openvino2026.2.0`），需改这一行；debug-x86 的 Auto_debug 已用 `if(NOT OpenVINO_DIR)` 兜底。

