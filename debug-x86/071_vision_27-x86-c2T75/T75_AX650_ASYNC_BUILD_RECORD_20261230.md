# T75 AX650 异步识别编译任务记录与对比

记录时间：2026-12-30 14:15（Asia/Shanghai），编译结果更新于 14:21  
主机：`192.168.100.101`（hostname `ax650`）  
项目目录：`/root/27/071_vision_27-x86-c2T75_latest_20261230`

## 1. 本次发现的编译任务

当前有一个新的后台编译任务在运行：

```bash
cd /root/27/071_vision_27-x86-c2T75_latest_20261230 && \
nohup bash -c 'cmake --build build --target mt_auto_aim_debug recognition_async_test -j2 && \
./build/recognition_async_test && echo TEST_PASS' >>build/ax_build.log 2>&1 </dev/null &
```

观察到：

- PID 5632/5634：`cmake --build`
- 编译目标：`mt_auto_aim_debug`、`recognition_async_test`
- 日志：`build/ax_build.log`
- 测试命令：编译完成后执行 `./build/recognition_async_test`，成功时追加 `TEST_PASS`
- 该任务约从 14:11 开始，14:19 完成
- `build/mt_auto_aim_debug` 于 14:17 更新；`build/recognition_async_test` 于 14:19 生成
- 14:19 日志输出：
  ```text
  Recognition async latest-pending ownership, timing and shutdown accounting PASS
  TEST_PASS
  ```
- 当前构建进程已退出
- 当前没有 `mt_auto_aim_debug` 进程在运行，也没有工作台进程

## 2. 上次构建与本次构建的对比

| 项目 | 上次构建（10:47 附近） | 本次新构建 |
|---|---|---|
| 检测后端 | OpenVINO CPU | 保留 OpenVINO CPU，并新增可选的 AX650 NPU 后端 |
| 设备配置 | `device: CPU` | 未改，仍是 `device: CPU` |
| YOLO 模型 | `assets/yolov5.xml` | 未改；另新增 `tools/t75_ax/t75_yolov5.onnx` 等辅助产物 |
| AX 推理代码 | 无 | 新增 `ax_session.hpp`、`ax_request.hpp`、`ax_probe.cpp` |
| 多线程检测器 | 只有 OpenVINO 请求 | 增加 `device == "AX650"` 分支，通过 `ax_model_path` 创建 `AxRequest` |
| YOLOv5 | 直接使用 OpenVINO | 在 AX650 模式下跳过 OpenVINO 初始化；直接调用 `YOLOV5::detect()` 会抛异常，必须走 `MultiThreadDetector` |
| 构建目标 | `mt_auto_aim_debug` 等 | 新增/显式构建 `recognition_async_test`；`t75_ax_probe` 为 `EXCLUDE_FROM_ALL` 的独立基准工具 |
| 当前运行补偿 | live `Yaw +0.35° / Pitch -5.8°` | 该编译任务没有改补偿；源码/YAML 仍是 `Yaw +1.1° / Pitch -8.7°` |

结论：本次新编译任务主要是在为 T75 增加 **AX650 NPU 异步 YOLOv5 推理支持**，但当前配置没有启用它，因此使用当前配置启动新二进制时，识别仍会走 OpenVINO CPU 路径，行为与之前基本相同。

## 3. 改了什么

### 新增文件

- `tasks/auto_aim/multithread/ax_session.hpp`
  - AX Engine/AX SYS 的模型会话封装。
  - 校验模型输入为 `[1,640,640,3]`、UINT8、RGB；输出为 `[1,25200,22]`、FP32。
  - 使用 `AX_ENGINE_RunSync()` 同步执行；负责 AX 内存分配/释放和句柄生命周期。
- `tasks/auto_aim/multithread/ax_request.hpp`
  - 实现现有 `AsyncInferenceRequest` 接口。
  - `set_input()` 将 640×640 BGR 转换为 RGB 后写入 AX 输入缓冲区。
  - `start_async()` 使用 `std::async` 执行 AX 推理。
  - `cancel()` 为空实现，因为 `AX_ENGINE_RunSync` 不能中途取消。
  - `output()` 返回 `25200×22` 的 FP32 矩阵。
- `tasks/auto_aim/multithread/ax_probe.cpp`
  - 新增 `t75_ax_probe` 工具，支持 `--probe <model>` / `--check <model>`。
  - 运行 10 次 AX Engine 推理并输出平均耗时（ms），用于测量 AX 模型延迟。
- `tools/t75_ax/`
  - `export_t75.py`：从 `assets/yolov5.xml/.bin` 导出 ONNX opset 13 到 `t75_yolov5.onnx`。
  - `validate.py`：同时加载 OpenVINO XML 和导出的 ONNX，比较输出一致性，并从已有录像抽取最多 8 个片段、每段最多 8 帧，生成 `calibration.tar`。
  - `t75_yolov5.onnx`、`calibration.tar`：上述流程的产物。

### 修改文件

- `tasks/auto_aim/multithread/mt_detector.cpp`
  - 新增 `device_ == "AX650"` 分支。
  - 在定义了 `T75_AX650` 时，读取 `ax_model_path`，为每个请求槽创建 `AxRequest`，并直接返回；不再创建 OpenVINO 模型。
  - 未定义 `T75_AX650` 时，AX650 配置会抛出“AX650 backend not built”。
  - 非 AX650 路径保持原有 OpenVINO 逻辑。
- `tasks/auto_aim/yolos/yolov5.cpp`
  - 读取 `device`；在 `AX650` 时提前返回，跳过 OpenVINO 模型初始化。
  - `YOLOV5::detect()` 在 AX650 时抛出异常，要求使用 `MultiThreadDetector`。
  - 非 AX650 路径保持原有 OpenVINO 逻辑。
- `tasks/auto_aim/CMakeLists.txt`
  - 探测 `ax_engine_api.h`、`libax_engine`、`libax_sys`。
  - 找到后为 `mt_detector.cpp` 加 `T75_AX650` 编译定义，并链接 AX 库。
  - 新增 `t75_ax_probe` 目标，但标记为 `EXCLUDE_FROM_ALL`。
- `CMakeLists.txt` 中的 `recognition_async_test` 目标此前已存在（测试文件时间 03:22），本次任务只是把它和主程序一起编译并运行；不是新加的测试源文件。

### 没有变化的内容

- 配置仍是：
  ```yaml
  device: CPU
  yolo_name: yolov5
  yolov5_model_path: assets/yolov5.xml
  ```
- 当前配置没有新增 `ax_model_path`，项目内也没有找到 `.axmodel` 文件。
- P0/Q、EKF、容差、冷却、自动开火、录屏策略、headless 配置未由这个编译任务改变。
- 之前去掉的 100ms 大 dt 强制 lost 和 0.2s 过期输入门控仍保持当前状态。

## 4. 作用是什么

1. **为 T75 增加可选的 AX650 NPU 推理后端**
   - 目标是用 AX650 的 AX Engine 执行 YOLOv5，替代或补充 OpenVINO CPU 推理。
   - 理论收益是降低推理延迟、减少主 CPU 占用，并利用 AX650 的 NPU。
   - 通过 `MultiThreadDetector` 的异步请求接口接入，保留原有异步槽位生命周期。

2. **为 AX 后端准备模型与验证工具**
   - `export_t75.py` 先把 T75 的 OpenVINO IR 转成 ONNX，便于后续生成 AX 模型/做数值核对。
   - `validate.py` 对比 OpenVINO 与 ONNX 输出，并生成校准图片集 `calibration.tar`。
   - `t75_ax_probe` 用于加载 AX 模型并测量平均推理耗时。

3. **编译并运行异步识别回归测试**
   - `recognition_async_test` 用 Fake Request 测试请求替换、异常、停止和所有权生命周期。
   - 该测试针对通用异步检测状态机，不是 AX 模型精度测试。

## 5. 当前状态与风险

- 新编译已经完成，`recognition_async_test` 已运行并输出 `TEST_PASS`。
- AX 功能目前**未启用**：配置仍是 CPU/OpenVINO，没有 `ax_model_path`，也没有 `.axmodel` 文件。  
- 如把配置改成 `device: AX650` 而没有提供有效 AX 模型，程序会在检测器构造阶段失败。
- 当前项目内没有任何 `.axmodel` 产物，`t75_yolov5.onnx` 只是 ONNX，不是 AX 可加载模型。
- `AxRequest::cancel()` 是空操作；AX 的同步推理无法中途取消，清理时需要等待 `RunSync` 完成。
- `AxRequest` 固定输入输出尺寸和数据类型，只适用于当前形状的 T75 YOLOv5 模型。
- 如果新二进制编译完成后直接启动，源码硬编码补偿是 `Yaw +1.1° / Pitch -8.7°`；之前的 live 值 `Yaw +0.35° / Pitch -5.8°` 不会自动保留，需要重新发送 live offset。
- 当前没有自瞄进程运行；工作台也没有运行。

## 6. 记录备份

编译进行中的代码和日志快照：

```text
/root/27/backups/t75_ax_async_build_snapshot_20261230_1415.tar.gz
```

编译完成后的产物与日志快照：

```text
/root/27/backups/t75_ax_async_build_complete_20261230_1421.tar.gz
```

包含：新增 AX 源文件、修改的检测器/YOLOv5/CMake 文件、`tools/t75_ax`、配置、`mt_auto_aim_debug.cpp`、`mt_auto_aim_debug`、`recognition_async_test`、`build/ax_build.log`。

## 7. 建议的后续验证

1. 已确认 `build/ax_build.log` 出现 `TEST_PASS`。
2. 如要真正启用 AX：
   - 准备与当前 YOLOv5 匹配的 `.axmodel`
   - 在配置中设置 `device: AX650` 和 `ax_model_path`
   - 先运行 `./build/t75_ax_probe --check <model>` 验证加载、形状和平均耗时
   - 再运行识别程序确认输出与当前 OpenVINO 结果一致
3. 如果当前仍要使用原来的 CPU 识别，不需要改配置；新二进制在 `device: CPU` 时会走原有 OpenVINO 路径。
