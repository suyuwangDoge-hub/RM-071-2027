cmake_minimum_required(VERSION 3.16)

find_package(yaml-cpp REQUIRED)

add_subdirectory(serial)

# 创建目标 io
add_library(io STATIC 
    hikrobot/hikrobot.cpp    
    mindvision/mindvision.cpp  
    usbcamera/usbcamera.cpp  
    camera.cpp
    cboard.cpp
    damiao_usbcan.cpp
    dm_imu/dm_imu.cpp
    gimbal/gimbal.cpp
)

# hikrobot
# MVS SDK root: i uses /opt/MVS; the AX650 board keeps its vendor SDK under /root/GC/vendor/MVS.
set(MVS_ROOT /opt/MVS)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64" AND EXISTS "/root/GC/vendor/MVS/include/MvCameraControl.h")
  set(MVS_ROOT /root/GC/vendor/MVS)
endif()
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  set(HIKROBOT_SDK_LIB_DIR ${MVS_ROOT}/lib/64)
  set(HIKROBOT_BUNDLED_ARCH amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(HIKROBOT_SDK_LIB_DIR ${MVS_ROOT}/lib/aarch64)
  set(HIKROBOT_BUNDLED_ARCH arm64)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()
find_library(HIKROBOT_LIBRARY NAMES MvCameraControl PATHS ${HIKROBOT_SDK_LIB_DIR} NO_DEFAULT_PATH)
if(HIKROBOT_LIBRARY AND EXISTS "${MVS_ROOT}/include/MvCameraControl.h"
   AND EXISTS "${HIKROBOT_SDK_LIB_DIR}/libMvUsb3vTL.so")
  # Keep the installed SDK headers, control library and transport libraries together.
  target_include_directories(io PUBLIC ${MVS_ROOT}/include)
else()
  target_include_directories(io PUBLIC hikrobot/include)
  set(HIKROBOT_LIBRARY "${CMAKE_CURRENT_SOURCE_DIR}/hikrobot/lib/${HIKROBOT_BUNDLED_ARCH}/libMvCameraControl.so")
endif()
message(STATUS "Hikrobot SDK: ${HIKROBOT_LIBRARY}")

# mindvision
target_include_directories(io PUBLIC mindvision/include)
if(CMAKE_SYSTEM_PROCESSOR MATCHES "x86_64")
  target_link_directories(io PUBLIC mindvision/lib/amd64)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  target_link_directories(io PUBLIC mindvision/lib/arm64)
else()
  message(FATAL_ERROR "Unsupported architecture: ${CMAKE_HOST_SYSTEM_PROCESSOR}!")
endif()

target_link_libraries(io ${HIKROBOT_LIBRARY} MVSDK usb-1.0 yaml-cpp serial)

# The bundled MVS SDK dlopens its transport layer; keep the SDK RPATH transitive.
target_link_options(io INTERFACE "-Wl,--disable-new-dtags")

################## 检查 ROS 环境 ##################
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)
find_package(rosidl_typesupport_cpp QUIET)
find_package(sp_msgs QUIET)

# 如果找不到 ROS 环境，则跳过 ROS 相关的部分
if(NOT ament_cmake_FOUND OR NOT rclcpp_FOUND OR NOT std_msgs_FOUND OR NOT rosidl_typesupport_cpp_FOUND OR NOT sp_msgs_FOUND)
    message(WARNING "ROS2 not found, skipping ROS2 specific code.")
else()
    message(STATUS "ROS2 environment found, compiling ROS2-related code.")
    
    # 添加 ROS2 相关的文件
    target_sources(io PRIVATE ros2/publish2nav.cpp ros2/ros2.cpp ros2/subscribe2nav.cpp)

    # 设置 ROS2 依赖
    include_directories(${std_msgs_INCLUDE_DIRS})
    ament_target_dependencies(io rclcpp std_msgs sp_msgs)
endif()
