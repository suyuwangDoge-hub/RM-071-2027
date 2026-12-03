# 同济大学SuperPower战队25赛季自瞄算法开源

## 本项目亮点
- 无ROS依赖*，新同学无需学习ROS相关知识就能上手自瞄。
- 完整工作流，包含开发、编译、调试、部署全流程。
- 模块化架构，包含各模块的功能说明、代码实现、以及独立的测试程序。
- 我们提出了“轨迹视角下的自瞄理论”，并据此设计了“自瞄轨迹规划算法”。相比传统自瞄决策算法，该算法实现更简洁、调试更方便、效果更好，击杀时间仅需10s（300HP，14rad/s，2m）。该理论也为后续自瞄技术的改进提供了方向。

*为实现哨兵“追击”功能，本项目预留了与导航通信的ROS接口。


## 1 功能介绍
自瞄的定义和意义。我们对自瞄的定义为“针对移动装甲板目标的自动瞄准和自动火控软件”。当操作手切换成自瞄模式后，自瞄会接管云台的控制权，通过对敌方运动轨迹的预测和弹道解算，控制云台进行追踪；同时，自瞄还会接管发射机构的控制权，判断开火时机。自瞄的意义在于提高我方作战能力，实现短击杀时间、高命中率的作战效果。 

自瞄的模块组成。经过多年的发展，大部份参赛队伍都具备了自瞄的能力。通过和一些队伍的交流，目前各队的自瞄类似于如图1.1所示的模块划分。装甲板识别器和目标状态估计器作为“感知模块”，提供敌方运动信息。决策器根据上述信息，进行瞄准位置的计算和开火判断，并最终交由控制器进行执行。
![自瞄模块划分](https://github.com/user-attachments/assets/0e3e960e-0bf0-430a-95f5-d0803d1a6ade)
图1.1 自瞄模块划分 

自瞄是分布式软件。识别器、估计器、决策器由于算法较为复杂，一般运行在算力较高的小电脑上；出于对实时性和稳定性的考量，控制器一般运行在嵌入式单片机上。模块划分解耦了视觉组和电控组的职责，明确了分工，提高了开发效率。

本项目包含了本队自瞄相关的视觉组部分的全部代码，包括但不限于：多线程相机驱动程序、电控通信协议和具体实现、图像-四元数对齐算法、相机内参标定和手眼标定程序、装甲板识别算法（含传统、神经网络多种实现）、装甲板位姿解算、坐标变换和yaw优化算法、基于拓展卡尔曼的整车估计器、瞄准位置和开火决策逻辑、以及各模块独立测试程序等。

本项目建立在往年[sp_vision_23](https://github.com/TongjiSuperPower/sp_vision_23)、[sp_vision_24](https://github.com/TongjiSuperPower/sp_vision_24)项目的基础之上。其中，sp_vision_23完全基于Python开发，跑通了自瞄从识别到射击的完整流程，因其运行效率不佳（在导航运行时，帧率仅60FPS），sp_vision_24采用C++重写（帧率约100FPS），并且具备参数文件加载、日志记录、离线检测与重启、类似rosbag（时间戳+视频+四元数）录制等辅助功能，以及各个模块的独立测试程序，实现“赛前问题排查、赛后问题重现”的能力，保证了自瞄的可靠性和稳定性。

本项目在上述基础上改进了识别器和决策器。其中，识别器由传统的图像处理方案更换为其它战队开源的基于神经网络的四点检测模型[1,2]，以期提高识别器的召回能力。而决策器则由基于经验主义的分段决策逻辑改为基于轨迹优化的规划器，简化代码的同时，实现了更优的云台控制效果和开火决策逻辑，其思路会在后文详细介绍。


## 2 效果展示
轨迹跟随效果。本项目创新性采用“自瞄轨迹规划算法”，降低控制难度的同时，提升轨迹跟随效果。如图2.1所示，跟随单块装甲板时，稳态误差小于0.01rad，装甲板切换时，具备提前减速的能力。
![轨迹跟随效果](https://github.com/user-attachments/assets/ac65ab13-bc2c-45c0-9c06-613442fc104d)
图2.1 轨迹跟随效果（5rad/s，3m）

调试场景演示。本项目容易上手，对新人友好。如视频2.1所示，我们通过无线局域网或插网线方式，使用NoMachine远程桌面软件连接机器人搭载的小电脑，配合PlotJuggler曲线图绘制软件，显示调试时常用的数据信息，如云台yaw关节执行情况、开火决策、击打目标的角速度等。

https://github.com/user-attachments/assets/606c2907-2f11-4392-b3fe-7ee4b7b6fd29

视频2.1 调试场景演示

量化指标统计。如图2.2所示，在25赛季国赛赛场上，搭载本算法的3、4号步兵的最高命中率为39.6%，发挥正常时，命中率不低于30%。除了命中率，我们还统计了击杀时间，面对2m处300血的敌方步兵，7rad/s转速下耗时约8s，14rad/s转速下耗时约10s。
![国赛MVP结算数据](https://github.com/user-attachments/assets/4e17085d-3bc8-422e-b0df-b0fbe6e4c934)
图2.2 国赛MVP结算数据


## 3 详细信息
### 3.1 项目环境
操作系统：Ubuntu 22.04\
运算平台：NUC12WSKI7（i7-1260P，16GB）\
相机型号：海康MV-CS016-10UC\
镜头型号：海康官方6mm镜头\
下位机型号：RoboMaster开发板C型（STM32F407）\
IMU型号：使用C板内置BMI088作为IMU\
通信方式：USB2CAN（旧）、MicroUSB虚拟串口（新）\
辅助工具：NoMachine（远程桌面）、PlotJuggler（绘制曲线图）

### 3.2 编译方式
1. 安装依赖项：
   - [MindVision SDK](https://mindvision.com.cn/category/software/sdk-installation-package/)或[HikRobot SDK](https://www.hikrobotics.com/cn2/source/support/software/MVS_STD_GML_V2.1.2_231116.zip)
   - [OpenVINO](https://docs.openvino.ai/2024/get-started/install-openvino/install-openvino-archive-linux.html)
   - [Ceres](http://ceres-solver.org/installation.html)
   - 其余：
    ```bash
    sudo apt install -y \
        git \
        g++ \
        cmake \
        can-utils \
        libopencv-dev \
        libfmt-dev \
        libeigen3-dev \
        libspdlog-dev \
        libyaml-cpp-dev \
        libusb-1.0-0-dev \
        nlohmann-json3-dev \
        openssh-server \
        screen
    ```

2. 编译：
    ```bash
    cmake -B build
    make -C build/ -j`nproc`
    ```

3. 运行demo:
    ```bash
    ./build/auto_aim_test
    ```

4. 注册自启：
    1. 确保已安装`screen`:
        ```
        sudo apt install screen
        ```
    2. 创建`.desktop`文件:
        ```
        mkdir ~/.config/autostart/
        touch ~/.config/autostart/sp_vision.desktop
        ```
    3. 在该文件中写入:
        ```
        [Desktop Entry]
        Type=Application
        Exec=/home/rm/Desktop/sp_vision_25/autostart.sh
        Name=sp_vision
        ```
        注: [Exec](https://specifications.freedesktop.org/desktop-entry-spec/desktop-entry-spec-latest.html)必须为绝对路径.
    4. 确保`autostart.sh`有可执行权限:
        ```
        chmod +x autostart.sh
        ```

5. USB2CAN设置（可选）
    1. 创建`.rules`文件:
        ```
        sudo touch /etc/udev/rules.d/99-can-up.rules
        ```
    2. 在该文件中写入:
        ```
        ACTION=="add", KERNEL=="can0", RUN+="/sbin/ip link set can0 up type can bitrate 1000000"
        ACTION=="add", KERNEL=="can1", RUN+="/sbin/ip link set can1 up type can bitrate 1000000"

6. 使用GPU推理（可选）
    ```
    mkdir neo  
    cd neo  

    wget https://github.com/intel/intel-graphics-compiler/releases/download/igc-1.0.13463.18/intel-igc-core_1.0.13463.18_amd64.deb  
    wget https://github.com/intel/intel-graphics-compiler/releases/download/igc-1.0.13463.18/intel-igc-opencl_1.0.13463.18_amd64.deb  
    wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/intel-level-zero-gpu-dbgsym_1.3.25812.14_amd64.ddeb  
    wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/intel-level-zero-gpu_1.3.25812.14_amd64.deb  
    wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/intel-opencl-icd-dbgsym_23.09.25812.14_amd64.ddeb  
    wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/intel-opencl-icd_23.09.25812.14_amd64.deb  
    wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/libigdgmm12_22.3.0_amd64.deb  
    wget https://github.com/intel/compute-runtime/releases/download/23.09.25812.14/ww09.sum  

    sha256sum -c ww09.sum  
    sudo dpkg -i *.deb  
    ```
    注：如果使用 GPU 异步推理（async-infer），最高显示分辨率限制为 1920×1080 (24Hz)

7. 串口设置
    1. 授予权限
        ```
        sudo usermod -a -G dialout $USER
        ```
    2. 获取端口 ID（serial, idVendor, idProduct）
        ```
        udevadm info -a -n /dev/ttyACM0 | grep -E '({serial}|{idVendor}|{idProduct})'
        ```
        将 /dev/ttyACM0 替换为实际设备名。
    3. 创建 udev 规则文件
        ```
        sudo touch /etc/udev/rules.d/99-usb-serial.rules
        ```
        然后在文件中写入如下内容（用真实 ID 替换示例，SYMLINK 是规则应用后固定的串口名）：
        ```
        SUBSYSTEM=="tty", ATTRS{idVendor}=="1234", ATTRS{idProduct}=="1234", ATTRS{serial}=="A1234567", SYMLINK+="gimbal"
        ```
    4. 重新加载 udev 规则
        ```
        sudo udevadm control --reload-rules
        sudo udevadm trigger
        ```
    5. 检查结果
        ```
        ls -l /dev/gimbal
        # Expected output (example):
        # lrwxrwxrwx 1 root root 7 Jul 21 10:00 /dev/gimbal -> ttyACM0
        ```

### 3.3 数据流图
视觉相关模块如图3.1所示。其中，相机线程产生图像、时间戳，通过下位机线程获取对应的云台姿态四元数；图像经过识别器，获得装甲板的四个顶点像素坐标，以及其图案类别；估计器根据装甲板信息，获得目标单位的运动状态；决策器则根据当前的目标运动状态信息，预测目标的运动轨迹，从而判断最佳瞄准位置和最佳开火时机，形成指令发送给下位机；最后控制器和执行机构则根据该指令进行执行，从而完成一个完整的自瞄流程。
![数据流图](https://github.com/user-attachments/assets/b89ce42f-a769-49c5-b82a-d69aeac02925)
图3.1 数据流图

### 3.4 软件架构
各兵种需要实现的功能往往有多个，但是每个功能不能作为独立的程序。例如步兵需要自瞄和打符，显然，这两个功能都需要从相机获取图像，但是相机只能被一个程序打开，这会导致另一个程序无法正常工作（相机被占用）。

为了解决这个问题，我们提出了视觉框架（sp_vision）：自瞄、打符等功能，被拆解为该框架下的一个个功能组，每个功能组包含多个类或函数（如识别器、解算器、预测器等等）；而运行的程序（main函数）只有一个，它负责从相机获取图像，再根据电控发来的信号（自瞄档or打符档），选择对应的功能组执行，不同兵种的执行逻辑各不相同，即不同的main函数。此外，为了方便大家合作开发，视觉框架还提供了许多常用的工具函数，减少因重复造轮子所导致的出错概率和时间成本。本框架的组成如图3.2所示。
![软件架构](https://github.com/user-attachments/assets/2603a3b3-ae1d-4fa8-afbb-490efde30d77)
图3.2 软件架构

### 3.5 文件结构
```
sp_vision_25
├── assets         // 包含demo素材、网络权重等
│   └── ...
├── calibration    // 标定相关程序
│   ├── calibrate_camera.cpp             // 相机内参标定程序
│   ├── calibrate_handeye.cpp            // 手眼标定程序
│   ├── calibrate_robotworld_handeye.cpp // 手眼标定程序（同时计算标定板位置）
│   └── capture.cpp                      // 相机标定数据采集程序
├── CMakeLists.txt // CMake配置文件
├── configs        // 每台机器人的YAML配置文件
│   └── ...
├── io             // 硬件抽象层，见3.4软件架构
│   └── ...
├── src            // 应用层，见3.4软件架构
│   └── ...
├── tasks          // 功能层，见3.4软件架构
│   ├── auto_aim       // 自瞄相关算法实现
│   │   └── ...
│   ├── auto_buff      // 打符相关算法实现
│   │   └── ...
│   └── omniperception // 全向感知相关算法实现
│   │   └── ...
├── tests
│   ├── auto_aim_test.cpp         // 自瞄录制视频测试程序
│   ├── auto_buff_test.cpp        // 打符录制视频测试程序
│   ├── camera_detect_test.cpp    // 识别器测试程序（工业相机）
│   ├── camera_test.cpp           // 相机测试程序
│   ├── camera_thread_test.cpp    // 相机线程测试程序
│   ├── cboard_test.cpp           // C板测试程序
│   ├── detector_video_test.cpp   // 识别器测试程序（视频）
│   ├── dm_test.cpp               // 达妙IMU测试程序
│   ├── fire_test.cpp             // 开火测试程序
│   ├── gimbal_response_test.cpp  // 云台响应测试程序
│   ├── gimbal_test.cpp           // 云台通信测试程序
│   ├── handeye_test.cpp          // 手眼标定测试程序
│   ├── minimum_vision_system.cpp // 最小视觉系统测试程序
│   ├── multi_usbcamera_test.cpp  // 多USB摄像头测试程序
│   ├── planner_test_offline.cpp  // 规划器测试程序（离线）
│   ├── planner_test.cpp          // 规划器测试程序（实车）
│   ├── publish_test.cpp          // ROS发送测试程序
│   ├── subscribe_test.cpp        // ROS接收测试程序
│   ├── topic_loop_test.cpp       // ROS话题循环测试程序
│   ├── usbcamera_detect_test.cpp // 识别器测试程序（USB相机）
│   ├── usbcamera_test.cpp        // USB相机测试程序
│   └── ...
└── tools          // 工具层，见3.4软件架构
    ├── crc.hpp                    // CRC校验
    ├── exiter.hpp                 // 退出检测
    ├── extended_kalman_filter.hpp // 扩展卡尔曼滤波器
    ├── img_tools.hpp              // 图像处理工具
    ├── logger.hpp                 // 日志记录器
    ├── math_tools.hpp             // 数学工具
    ├── plotter.hpp                // 曲线图绘制工具
    ├── recorder.hpp               // 视频录制器
    ├── thread_safe_queue.hpp      // 线程安全队列
    ├── trajectory.hpp             // 弹道解算
    ├── yaml.hpp                   // YAML配置文件解析器
    └── ...
```    


## 4 轨迹视角下的自瞄理论
### 4.1 引言
在自瞄的研发和测试过程中，我们发现决策器和控制器是目前的短板。

决策器实现繁琐。不同兵种、不同敌方移动状态（平移、低速小陀螺、高速小陀螺）需要不同的“自瞄行为”，例如：英雄只瞄准旋转中心位置，根据时间误差判断是否开火；平移和低速时，步兵的瞄准位置则持续跟随敌方装甲板移动，同时依据位置误差判断是否开火，而高速时则退化为类似英雄的情况。不同的自瞄行为需要不同的代码实现，而且需要设计不同的判断条件，这一方面提高了代码维护的成本，另一方面也引入额外参数，增大了调试的负担。

控制调参困难。传统控制指标的输入一般为阶跃或斜坡函数，而自瞄控制器的输入更类似于三角波，且周期和幅值随敌方运动状态变化而变化，我们无法找到合适的理论将二者联系起来，因此调参过程中更依赖于经验猜测而不是理论指导。此外，我们无法判断云台的控制效果上限在哪里，甚至对于其影响因素都缺乏充分的认识。这导致电控调参十分“坐牢”，调试一台机器人需要消耗大量时间和资源，并且调试后的机器人表现效果参差不齐。

因此，我们希望能够找到一个“理论”，统一不同决策逻辑、精简代码，同时提高我们对于自瞄以及控制的认识，指导我们更加高效、可靠地调试自瞄，最终提高整体的自瞄效果。

### 4.2 前置概念
命中率。命中率越高，意味着所发射的子弹中命中装甲板的数量越多，造成的伤害越高，是用来衡量自瞄效果最常见的指标。然而，“不谈射频的命中率是没有意义的”[3]，因为如果自瞄只在最有把握的时候射击，只要时间足够长，早晚能打死对面，所以除了命中率还需要考虑击杀时间。

击杀时间。击杀时间衡量了打死敌方单位所需的时间，是衡量自瞄好坏的“金标准”：一方面，装甲板击打检测和发射机构射频均存在上限，杜绝了依靠超高射频刷击杀时间的可行性；另一方面，该指标便于测量，仅需要秒表和靶机即可，比赛时也可以通过回放视频来快速估算。在测量该指标时，需要控制敌方血量、距离和运动状态等变量，这样才能保证时间的可比较性。

目标运动状态。目标运动状态由估计器计算得出，用于决策器预测目标在一段时间后的位置。目前主流的估计算法为基于扩展卡尔曼滤波的整车估计器[3,4]，其定义的目标运动状态包括目标旋转中心位置、速度、yaw旋转角度、yaw旋转角速度、各装甲板半径和高度差，根据这些信息，决策器可以计算出每个装甲板的位置，并在其中选择击打目标。为了方便后续的论述，这里有两点假设：假设一，估计器是完美的，无需考虑估计导致的误差；假设二，目标处于匀速运动状态，从而无需考虑预测时因目标变速导致的误差。上述两点假设简化了自瞄使用场景的复杂性，帮助我们专注于决策器的改进。

目标轨迹和云台轨迹。已知目标运动状态，根据匀速运动公式，可以计算任意时刻t下目标各装甲板位置，选择距离云台最近的装甲板，计算其相对于云台的方位角yaw，得到函数yaw_target(t)，记为目标轨迹。由于pitch计算方式类似，这里的“轨迹”只讨论yaw。云台轨迹同理，代表对应时刻云台相对于初始位置所呈的夹角yaw，记为yaw_gimbal(t)。

射击轨迹。子弹出膛后需经过子弹飞行时间t_fly后到达装甲板，将目标轨迹提前t_fly可获得射击轨迹，即：
```math
yaw_{shoot}(t) = yaw_{target}(t + t_{fly})
```
如果t时刻云台角度yaw_gimbal和对应的射击角度yaw_shoot满足一定的误差范围（半个装甲板），则此时从枪管射出的子弹会命中装甲板。更进一步，如果云台轨迹和射击轨迹重合，则任意时刻从枪管射出的子弹均会命中装甲板，“子弹发射如水流一样”[3]。如图4.1所示，射击轨迹的瞄准位置是14ms后目标轨迹的位置。
![轨迹示意图](https://github.com/user-attachments/assets/80019e43-8cdc-47d1-98cd-dd8ae3d5e20b)
图4.1 轨迹示意图

### 4.3 什么是好自瞄
在轨迹视角下，“云台轨迹”和“射击轨迹”重合度越高，击杀时间越短。击杀时间反映了DPS（Damage Per Second），公式如下：
```math
击杀时间 = \frac{血量}{DPS}
```
```math
DPS = 单位时间射击窗口占比 \times 射频 \times 单发子弹伤害
```
不难看出，重合度越高，单位时间射击窗口占比越高，DPS越高，击杀时间越短，自瞄效果越好。

轨迹重合度和云台控制能力息息相关。云台最大加速度的高低决定了云台控制能力的好坏，云台能产生的瞬时加速度越大，跟随轨迹变化的能力越强，轨迹重合度越高。云台最大加速度计算公式如下：
```math
云台最大加速度 = \frac{云台电机最大扭矩}{云台惯量}
```
其中，云台电机最大扭矩一般由电机厂家给出，云台惯量通过系统辨识[5]得出。除了云台最大加速度，控制算法的设计也会影响最终的云台控制效果，为了尽可能降低控制难度，我们采取了多种措施：
1. 我们提出了“自瞄轨迹规划器”，根据云台最大加速度优化射击轨迹，使其更容易被云台跟随。
2. 我们计算了轨迹对应的速度和加速度，作为前馈量一并发送给电控，提高云台的响应。
3. 我们采用了计算力矩控制算法[6]，其结合PID控制和动力学模型，相比双环PID调参更加简便。

除了击杀时间，命中率也可以在轨迹视角下进行分析。我们可以将云台轨迹划分为“重合射击轨迹段”和“偏离射击轨迹段”，二者的比例决定了理论命中率上限：
```math
命中率 \le 重合度 = \frac{重合射击轨迹段}{(重合射击轨迹段 + 偏离射击轨迹段)}
```
云台在移动过程中，不可避免地会出现偏离射击轨迹的情况，当该情况发生时，应停止开火，减少弹丸的浪费，保证命中率。在自瞄轨迹规划器中，我们将上述情况作为开火决策的依据，在保证击杀时间的同时提高命中率。

击杀时间越短、命中率越高，自瞄效果越好。前者依赖良好的瞄准位置决策，后者则依赖良好的开火决策。我们从轨迹视角出发，用自瞄轨迹规划器替代传统自瞄决策器：通过考虑云台控制的能力，使得决策后的瞄准位置的更具可行性；通过考虑射击轨迹和规划后轨迹的偏差，结合开火延迟时间，使得开火决策更加简洁清晰，无需额外的分段参数，调试时更加方便。

### 4.4 轨迹规划器
轨迹突变问题和提前减速策略。小陀螺时装甲板会发生切换，导致目标轨迹和射击轨迹突变，不连续点处的瞬时速度和加速度未定义，强行让控制算法跟随这样的轨迹会有明显的超调或滞后现象。针对轨迹突变问题，轨迹规划器采取“提前减速策略”：若未来一段时间后装甲板会发生切换，则提前减速向下一个装甲板过渡，使规划后轨迹的加速度小于云台最大加速度，如图4.2所示。
![提前减速策略](https://github.com/user-attachments/assets/f3c60424-5ece-4eff-a14e-f30fd9ddd584)
图4.2 提前减速策略示意图

该策略的实现方式不止一种，我们尝试了两种方案：
1. 隐式搜索，以规划后轨迹加速度序列为变量，构造代价函数（重合度尽可能高）和约束条件（不超过云台最大加速度），将该问题转换为二次规划问题，调用第三方库TinyMPC[7]求解。该库针对MPC问题的求解进行了加速优化，实测求解耗时小于1ms。这里MPC并非闭环控制器，而是作为求解器寻找可行轨迹解，其输入不包含云台的实际状态。我们也尝试过使用MPC直接作为闭环控制器，通过下位机转发MPC求解后的力矩指令给电机，当自身小陀螺时，控制效果不如下位机方案。
2. 显式搜索，以过渡时间为变量，确定切换点前后的起点和终点，使用五次多项式生成过渡段轨迹，调整时间长度，直到满足加速度限制。该方案确定性高，“跟随段”不会参与优化，和射击轨迹重合，在高转速下更加稳定。同时实现更加轻量，无需依赖第三方库和QR矩阵等额外参数。

由于时间有限，方案二仅进行了仿真验证，未上车测试，国赛上场采用了方案一。

开火延迟问题和提前开火决策。从开火命令发送到子弹出膛（摩擦轮掉速）存在时间延迟t_fire，仅考虑当前位置误差进行开火判断并不严谨。轨迹规划器会生成一段时间内的轨迹序列，通过查询t_fire时刻射击轨迹和对应规划后轨迹的误差，判断经过t_fire时间后子弹是否应该出膛，从而实现更加精细的开火决策。该方案的前提是开火延迟无波动，对机械和电控的要求较高。

预测时间偏移量。射击轨迹提前于目标轨迹的时间称为预测时间，预测时间除了子弹飞行时间外，还需考虑各个环节引入的时间延迟，包括：
- 图像传输延迟：图像时间戳对应接收完成的时刻，需要图像传输至小电脑的时间。
- 图像处理延迟：神经网络推理耗时无法忽略，需要考虑图像开始处理到形成决策命令的时间。
- 下位机通信延迟：向下位机传输决策命令所需的时间。
- 下位机控制延迟：控制云台到目标位置所需的时间。

这里不需要考虑开火延迟，因为在射击轨迹上任意时间发射均会命中[3]。在实际代码实现中，除了图像处理延迟可以直接计算外，我们把其余延迟时间的总和作为一个调试参数[8]，通过拍摄慢动作视频、比较击杀时间等方式进行调整，约15ms。


## 5 未来优化方向
将轨迹规划器部署到更多兵种上。由于时间有限，国赛中仅步兵使用了轨迹规划器。我们非常期待其在英雄（射频低）、哨兵（惯量大）、无人机（射频高）上的表现。

边跑边打。目前的自瞄并没有考虑自身的移动，无法边跑边打。在本赛季，步兵经常需要从狗洞冲下去杀对面静止的英雄，而此时自瞄会认为对面在移动，导致前几发打不准，限制了操作手的发挥。我们计划引入轮式里程计信息，改善在该场景下的表现。


## 参考文献
[1] Alan Day.【RM2024赛季-识别模型】深圳大学-RobotPilots[EB/OL]. RoboMaster论坛. https://bbs.robomaster.com/article/54091, 2025.

[2] gaoxin.【RM2024-识别训练网络及推理代码开源】北京科技大学Reborn[EB/OL]. RoboMaster论坛. https://bbs.robomaster.com/article/9655, 2024.

[3] 方俊杰. Linear Modelled Top Detector[EB/OL]. GitHub. https://github.com/julyfun/rm.cv.fans, 2023.

[4] 陈君. rm_vision[EB/OL]. GitHub. https://github.com/chenjunnn/rm_vision, 2023.

[5] 桂凯. 系统辨识心得分享[EB/OL]. 知乎. https://www.zhihu.com/question/57405191/answer/153098166, 2017.

[6] Lynch K M, Park F C. Modern Robotics: Mechanics, Planning, and Control[M]. Cambridge: Cambridge University Press, 2017.

[7] Nguyen K, Schoedel S, Alavilli A, et al. TinyMPC: Model-predictive control on resource-constrained microcontrollers[C]//2024 IEEE International Conference on Robotics and Automation (ICRA). IEEE, 2024: 1-7.

[8] 王洪玺, 计泽贤, 张兰勇. 基于卡尔曼滤波的目标识别跟踪与射击系统设计[J]. Journal of Ordnance Equipment Engineering, 2022, 43(11). 


## 项目成员
王骁扬、杨佳轩、奚睿豪、俞选涛、吴圳楠、杨瑞灵、程翔宇


## `mt_auto_aim_debug` 调参顺序（`configs/standard3.yaml`）

入口默认读取 `configs/standard3.yaml`；`standard` 也默认读取它，但用同步 YOLO 和 Aimer，直接把 `shoot` 设为 true。`mt_auto_aim_debug` 用异步检测和 `CommandGener`，开火由 `Shooter` 的 `auto_fire` 决定。两者共用 CBoard、Camera、Solver、Tracker、Aimer；`auto_aim_debug_mpc` 使用 Planner/Gimbal，是另一条链路，下面的 MPC 配置项不属于本入口。

| 顺序与现象 | 检查数据 | 可调参数或固定实现 | 注意事项 |
| --- | --- | --- | --- |
| 1. 暗、糊、漏检、角点偏 | 青色检测四角、`armor_num`、检测窗口 | `exposure_ms`、`gain`、`min_confidence`、`use_traditional`、`threshold` | 先固定曝光和增益，再比较角点；传统法参数仅启用时有效。 |
| 2. 静止时绿框也不贴板 | 青色检测四角与绿色当前模型板 | `camera_matrix`、`distort_coeffs`；装甲宽度/灯条长度在 `solver.cpp` 固定 | 绿框含不可见板；先核实板类型和物理尺寸，内参需重新标定，不逐元素盲调。 |
| 3. 转云台后世界坐标漂移 | `armor_x/y/yaw`、`x/y/a`、图像年龄 | `R_camera2gimbal`、`t_camera2gimbal`、`R_gimbal2imubody`；CBoard 用图像时间减 1ms 插值 IMU | 固定目标转云台时应保持世界坐标稳定；手眼参数须整套标定，平移单位米。 |
| 4. 跟踪抖动、滞后、断轨 | `residual_*`、`nis`、`recent_nis_failures`、`x/vx/y/vy/z/vz/a/w` | `min_detect_count`、`max_temp_lost_count`、`outpost_max_temp_lost_count`、`ekf_*_var` | 先排除检测和标定误差；`P0` 只影响新轨迹初始化，半径/高低差在 Tracker/Target 固定。 |
| 5. 静止目标偏枪 | `cmd_yaw/pitch`、`debug/*bullet_speed*`、图像时刻 IMU 角 | `yaw_offset`、`pitch_offset`、弹速反馈 | 零偏只改命令，不移动绿/红框；弹速小于 14m/s 或非有限时用 23m/s。 |
| 6. 切板或预测方向错误 | 红色未来选板、`last_id`、`w`、`debug/aim_status` | `comming_angle`、`leaving_angle`、选板锁定逻辑 | 红框是 Aimer 的未来瞄点板，不是 MPC 输出；前哨站角阈值固定 70/30 度。 |
| 7. 命令与实际云台不一致 | `debug/cmd_*_rad`、`debug/image_imu_*_rad`、CBoard `/project/feedback/*` | 当前路径没有云台 MPC 参数；检查 CBoard 发送和电控执行 | 命令与图像时刻 IMU 不同步，差值仅供趋势参考；CBoard 无实测角速度和执行确认。 |
| 8. 运动目标系统性偏前/偏后 | `debug/image_age_s`、`delay_s`、`fly_time_s`、`high_speed_branch` | `decision_speed`、`high_speed_delay_time`、`low_speed_delay_time` | Aimer 已预测到命令时刻并加入飞行时间，不能重复加处理延迟；分支判断用有符号 `w`。 |
| 9. 应发未发或误发 | `debug/command_valid`、`shoot_requested`、CBoard `/project/tx/*` | `auto_fire`、`judge_distance`、`first_tolerance`、`second_tolerance` | Shooter 仅比较 yaw、上一命令和图像时刻姿态；主机提交帧不等于电控执行或实际出弹。 |

显示颜色：青色=当前帧检测四角，绿色=当前帧 Tracker 目标模型的全部装甲板（含不可见板；暂丢时只预测、未被本帧观测更新），红色=与当前图像相近且未过期的 Aimer 预测选板；红色预测时刻为图像时间到命令生成时间、选定额外延迟和弹丸飞行时间的合成。所有投影在原图坐标完成，窗口最后缩小。检测板和模型板未可靠匹配时不输出像素误差。PlotJuggler 监听本机 UDP 9870、Influx Line Protocol，前缀 `/vision`；`/vision/debug/cmd_minus_image_imu_*` 是跨时刻比较，不代表精确执行误差。修改 YAML 后重启程序生效。

红框把未来目标位置用当前图像时刻的相机姿态投回当前画面，供观察预测方向；它不是未来真实相机画面或枪口弹道。`/vision/debug/aim_*` 是预测选板的视线角，`cmd_*` 是加入弹道与零偏后的命令角，`image_imu_*` 是图像时间减 1ms 的姿态角。`/project/tx/*` 只说明主机提交，不代表电控执行；没有 `fired` 或实测角速度字段。

固定项：Tracker 初始化半径为普通/平衡 0.2m、前哨站 0.2765m、基地 0.3205m；装甲板数依次为普通 4、平衡 2、前哨站/基地 3。交替半径差 `l` 与高度差 `h` 是 EKF 状态，初始为 0。Solver 灯条长度 56mm、大/小装甲宽 230/135mm；模型倾角普通 15°、前哨站 -15°。这些物理量需要实测或标定证据，未加入 YAML。`CommandGener` 固定 2ms 循环、只使用 0.2s 内最新输入；同一帧会重复生成命令。图像时间戳取海康取帧完成时刻，CBoard 插值的是图像时间减 1ms 的 IMU；Tracker 只预测到图像时间，Aimer 从图像时间预测到命令时刻，加选定延迟，再迭代加飞行时间。没有重复加入处理耗时。CBoard 仅有姿态、模式和弹速反馈，没有实测角速度、实际开火确认或电控执行确认。

## Star History

<a href="https://www.star-history.com/?repos=TongjiSuperPower%2Fsp_vision_25&type=date&legend=top-left">
 <picture>
   <source media="(prefers-color-scheme: dark)" srcset="https://api.star-history.com/chart?repos=TongjiSuperPower/sp_vision_25&type=date&theme=dark&legend=top-left&sealed_token=ifWGFqq_ElJpScxgAFKO8BboyOTUZ7UvmGX_FDb8M3EytZ2a3qOvkJARNr6wbbR79pN7ZrnfbrvQb6--vKpNWyd7zU9-cRyttkpGLJgRb34IRgg-hm7WiSvjBFqnQT07y2WkuGQbwbNO_Nc48xVMauzfDNriwu_Sy5BaifuBcxqr3SnFmj0w4meZIMfr" />
   <source media="(prefers-color-scheme: light)" srcset="https://api.star-history.com/chart?repos=TongjiSuperPower/sp_vision_25&type=date&legend=top-left&sealed_token=ifWGFqq_ElJpScxgAFKO8BboyOTUZ7UvmGX_FDb8M3EytZ2a3qOvkJARNr6wbbR79pN7ZrnfbrvQb6--vKpNWyd7zU9-cRyttkpGLJgRb34IRgg-hm7WiSvjBFqnQT07y2WkuGQbwbNO_Nc48xVMauzfDNriwu_Sy5BaifuBcxqr3SnFmj0w4meZIMfr" />
   <img alt="Star History Chart" src="https://api.star-history.com/chart?repos=TongjiSuperPower/sp_vision_25&type=date&legend=top-left&sealed_token=ifWGFqq_ElJpScxgAFKO8BboyOTUZ7UvmGX_FDb8M3EytZ2a3qOvkJARNr6wbbR79pN7ZrnfbrvQb6--vKpNWyd7zU9-cRyttkpGLJgRb34IRgg-hm7WiSvjBFqnQT07y2WkuGQbwbNO_Nc48xVMauzfDNriwu_Sy5BaifuBcxqr3SnFmj0w4meZIMfr" />
 </picture>
</a>

## standard4 纯视觉识别记录（2026-11-01）

> 2026-11-07 起 `mt_auto_aim_debug` 改用 [SESSION_RECORDING.md](SESSION_RECORDING.md)
> 的 Session 格式（`frames.csv`/`vision.jsonl`/`events.jsonl`/`config_snapshot.yaml`/
> `session_info.json`）。本节以下关于旧 `run.json`、`frames.jsonl`、
> `video_index.jsonl`、`raw_0000.avi` 和 `analyze_recognition.py` 的说明仅适用于
> 2026-11-01 的旧 Recorder，不再对应当前 `mt_auto_aim_debug` 输出。

本次默认入口是 `mt_auto_aim_debug`，默认 `configs/standard4.yaml`。
`mt_auto_aim_debug` 的原始视频/逐帧遥测 Session 格式、时间戳、坐标系、视频帧
关联和丢帧规则见 [SESSION_RECORDING.md](SESSION_RECORDING.md)（schema_version 1）。
每次运行生成 `records/<日期>_<序号>/`，包含 `raw_camera.avi`、`frames.csv`、
`vision.jsonl`、`events.jsonl`、`config_snapshot.yaml`、`session_info.json`；
可用 `python3 tools/check_session.py <session目录> --decode` 检查一致性。
standard4 中 `recognition_only: true` 在创建 CBoard、Tracker、Aimer 和命令线程前进入纯识别流程。
使用原有 YOLOV5 模型及后处理，按相机/检测顺序处理以便逐帧复现；这是同步识别流程，
原先的多线程控制流程保留供原有配置使用。两者的速度不可直接混作同一性能基线。

在小电脑工程根目录执行：

```bash
./build/mt_auto_aim_debug
./build/mt_auto_aim_debug configs/standard4.yaml --headless=true
./build/mt_auto_aim_debug configs/standard4.yaml --recognition-only=true --video=/absolute/path/input.avi --frames=300 --headless=true
python3 tools/analyze_recognition.py records/runs/RUN_ID --window=10 --verify-video --overlay
python3 tools/analyze_recognition.py records/runs/CANDIDATE --baseline=records/runs/BASELINE
```

运行期间按 q 或 Ctrl+C 正常收尾；`--frames=0` 为不限帧。
默认录像；同场景比较时分别使用 `--record-mode=off`、`log`、`video`。
off 仅保存运行快照/结束计数，不含逐帧识别日志，报告明确标为未记录完整数据。
headless 三组保持一致，初始化耗时与 processing_fps 分开，资源统计包含进程 CPU 时间和峰值 RSS；
启动、编码和后台保存可能影响短样本，建议重复多轮，不能仅凭一组 FPS 调参。
当前用户原进程不会因更新二进制自动切换配置，需退出后重新启动上述入口。

每次生成 records/runs/唯一ID/：

- run.json：启动时命令、环境、有效 YAML、显式默认值、代码/模型/运行二进制 SHA-256、可用 Git 信息、
  与同模型/同流程/同输入类型最近运行的参数差异。没有 .git 时版本号和未提交状态为 null，以源码哈希为依据。
- config.yaml：启动时冻结快照，识别和相机均从此文件构造；编辑原 YAML 不会悄悄改变本次运行。
- frames.jsonl：已处理图像的帧号、时间、保留检测/候选、淘汰原因、原始及修正角点、分阶段耗时、
  整图及装甲板/灯条 ROI 图像质量、SDK 设置变化事件。PnP/跟踪/IMU/控制在本模式均为 null。
- raw_0000.avi 等：无叠加、全画面、原分辨率 MJPG 分段录像，属于压缩图像，非传感器无损 RAW；
  video_index.jsonl 将每个已提交录像帧与运行帧号/相对主机时间关联。AVI 的标称 FPS 不代表真实采样间隔，
  真实时序看索引；离线源帧另存 source_video_frame/source_video_time_s。
- status.json：进行中/正常/异常、成功写出及丢弃计数、相机 SDK 失败/相机单槽队列丢弃、
  处理阶段 FPS/CPU/峰值内存；report.html 和 summary.json 为整段及固定窗口统计与曲线。
  analysis_status.json 另存自动报告是否成功，报告失败会返回非零。
  队列/磁盘/编码失败会标记不完整，不能将编码 API 返回视为已经解码核验。

日志和录像共用有界后台队列，默认 8 帧；入队复制图像，显示叠加不污染录像。
队列满丢弃本次记录，不阻塞识别；完整帧号和结束计数用于报告数据缺口。
默认每段 4500 帧，磁盘可用空间低于 256 MiB 时停止记录并报告错误，识别仍可继续。
正常退出排空队列，每秒后台 flush，强制终止可能丢失最后一段未刷出数据；
用分析命令恢复已落盘 JSONL，尾部截断、未完成状态和视频缺口都会保留，不伪报完整。

当前模型输出为 [1,25200,22]；YOLO 分数是第 8 列 logit 的 sigmoid 目标分数，
颜色与数字是独立 logits 的 argmax，未乘成组合概率。模型没有独立角点置信度，相关值始终 null。
“原始候选”仅指目标分数达到内部 0.7 阈值后、NMS 前的候选；
全部阶段数量准确记录，候选详情最多 512 条并标出截断数量。NMS IoU 为 0.3，
最后保留还受 min_confidence=0.8、类别和类型筛选；未修改识别阈值或角点矫正算法。

时间字段区分 host steady、wall 启动锚点和 SDK 原始时间。相机曝光时刻/SDK 时间单位/设备时钟对齐未验证，
相应字段为 null，不能把主机收到帧的时刻称为曝光时刻。
实际曝光/增益/自动模式从 SDK 回读，失败为 null；逐帧保留对应设置，约每秒检查回读变化。
相机等待超时不是相机取图失败率；SDK 失败率用完成请求（成功+失败）作分母。
原相机单槽队列为丢弃新帧策略，单独统计，不与录像队列丢弃混淆。

报告分数统计以所有保留检测框为对象，无检测帧不补零；空帧比例不是漏检率或准确率。
亮部 >=250、暗部 <=5 的灰度像素比例与 Laplacian 方差只描述图像；
不能单独诊断失焦、运动模糊或决定曝光。曝光/增益建议须有 ROI 数据、具体帧及同场景对照，
每次只改一个因素。缺少人工真值时不能宣称识别准确率提高。
本次不评估发射、弹道、命中、跟踪或完整自瞄回放。

离线自检：

```bash
./build/recognition_recorder_test
./build/recognition_diagnostics_test configs/standard4.yaml
python3 -m unittest discover -s tests -p test_recognition_analysis.py -v
```


本轮最终预设与证据：

- 用户最终选择只识别，暂停下位机通信/云台跟随分析；standard4 的 recognition_only=true、
  auto_fire=false、can_tx_enabled=false。默认显示 recognition 窗口，按 q 停止并保存报告。
- recognition_max_fps=30 与 record_fps=30 成组设置。无限速短测视频队列丢弃54/120；
  调整后同分辨率120个处理帧全部写出，120个录像帧已实际解码并与索引逐帧对齐。
  这是录像吞吐折中，不代表识别准确率提高。相机仍以约150Hz采集，未处理输入在单槽队列丢弃并单独统计。
- 本次三种模式各120帧、显示开启：关闭记录约27.37处理FPS，仅日志约27.35，日志+录像约27.46。
  这组FPS包含首次等待相机图像的时间；场景未人工标注且样本短，不能据此作普遍性能结论。
- 实际相机回读曝光2000us、增益约16.0114，自动曝光与自动增益关闭。曝光/gain/min_confidence未按空场画面调整。
  当前120帧均无保留装甲板，图像为室内空场；没有装甲板/灯条ROI或人工标签，不能把空帧比例当漏检率，
  也不能输出有效检测置信度中位数，相关分数为null。
- 先保留曝光2ms、gain16和min_confidence0.8，下一轮需固定装甲板、相同距离/灯光和相机运动条件：
  采集基线后每次只改一个成像参数，结合ROI截断/暗部/对比度与真实框/角点结果比较；条件不足不填建议数值。
- 编译与离线自检已通过：Recorder边界/排空/图像所有权、真实模型合成后处理、异步推理输入生命周期；
  Python识别分析14项、被动反馈工具12项（后者按用户要求暂不运行实机分析）。
  另完成16帧合成视频4段录像索引/解码/二进制与冻结配置哈希核验。
- 证据远端 logs/recognition_20261101/，本机 D:/RM/recognition_20261101_050848/。
  长期运行、目标存在时的准确率/角点稳定性、不同成像条件及硬件掉线恢复仍需进一步数据。
