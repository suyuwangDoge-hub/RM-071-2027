# 独立棋盘格拍照

在小电脑桌面终端运行：

```bash
cd ~/Wangsuyu/sp_vision_25-main-3
GDK_BACKEND=x11 ./build/capture configs/calibration.yaml --output-folder=assets/calib_standard3
```

`s`保存原始全分辨率PNG照片；`q`或Esc退出。预览缩小显示，标注不会写进照片。
照片自动编号，已有同名PNG不会被覆盖；输出目录自动创建。
窗口显示Board OK表示检出了完整棋盘；Board not found时仍可保存照片，但内参标定会跳过无法检测的图像。

棋盘参数读取`configs/intrinsics.yaml`：11×8内角点、10 mm方格（12×9个方格）。位置参数只提供相机配置；省略时使用`configs/camera_test.yaml`。
程序只采集相机照片，不读取控制板、IMU，不生成四元数txt文件，不能作为手眼标定数据采集器。

采集15—25张清晰、同分辨率、不同倾角及位置的棋盘照片后：

```bash
GDK_BACKEND=x11 ./build/calibrate_camera assets/calib_standard3
```

本轮自动验证照片放在工程的`capture_chessboard_20260921/photos`，与实际标定照片分开。
原始capture.cpp和测试日志保存在工程的`capture_chessboard_20260921`。重新编译用`cmake --build build --target capture -j2`；编译并运行离线检查可执行`bash capture_chessboard_20260921/build.sh`。
