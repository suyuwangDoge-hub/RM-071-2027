# 果冻步兵 · 姿态反馈窗口

适用于 AX650 上的果冻步兵标定。原公共窗口和其他车型沿用原入口。此目录中的修改仅涉及调试窗口，不更新主程序、CAN 控制或标定参数。

## 运行

先确认设备已按现场规程安全停机并隔离动力。关闭旧版姿态窗口，避免两个窗口同时占用本机 UDP 9870。使用小电脑图形桌面内的终端运行以下命令。

```bash
cd /root/27/071_vision_27-x86-c2T75_latest_20261230
python3 -B tools/pose_communication_workbench_jelly/pose_communication_workbench.py \
  --config configs/standard4_T75.yaml
```

标题为“071 · T75 果冻步兵 · 云台反馈”。启动时会核对配置文件与 `calibration_presets.yaml` 内的果冻步兵标定参数。如果不是这套标定，专用入口会退出，不会切换车型。更新配置后重新打开窗口。

## 读图

- 绿色为按当前安装矩阵换算的云台反馈。CAN 有效时直接使用四元数，超时后仅在 UDP 反馈提供完整姿态时才换算。绿色卡片中的 Roll 同步切换到云台坐标系。底部显示的原始四元数保持不变。
- 橙色为主程序按图像时刻上报的云台角度。两个数据源的采样时刻不同，运动中可存在时间差。显示角度采用主程序调试发布端的换算系数 57.3。
- 本窗口使用单独的快速遥测解析路径，保留对转义字符的兼容。窗口内的队列计数不包含内核接收缓冲区丢包。
- 窗口保留已有交互功能。仅观察时不要操作偏置、模式和发送控件。

## 离线验证

不连接 CAN 和实时遥测的测试命令如下。

```bash
cd /root/27/071_vision_27-x86-c2T75_latest_20261230
python3 -B tools/pose_communication_workbench_jelly/pose_communication_workbench.py \
  --config configs/standard4_T75.yaml --self-test
python3 -B tools/pose_communication_workbench_jelly/test_feedback_frame.py
```

本窗口无法消除主程序图像延迟，也不能解决或确认云台自行运动是否已经停止。
