cmake_minimum_required(VERSION 3.16)

set(OpenVINO_DIR "/opt/intel/openvino_2024.6.0/runtime/cmake")

find_package(OpenVINO REQUIRED COMPONENTS Runtime)

add_subdirectory(planner/tinympc)

add_library(auto_aim OBJECT 
    mechanical_geometry.cpp
    armor.cpp
    classifier.cpp 
    detector.cpp
    solver.cpp
    aimer.cpp
    target.cpp
    tracker.cpp
    voter.cpp
    shooter.cpp
    yolo.cpp
    yolos/yolov5.cpp
    yolos/yolov8.cpp
    yolos/yolo11.cpp
    multithread/commandgener.cpp
    multithread/mt_detector.cpp
    planner/planner.cpp
)

target_link_libraries(auto_aim io openvino::runtime tinympcstatic)
find_path(T75_AX_INCLUDE ax_engine_api.h HINTS "${CMAKE_BINARY_DIR}/ax_include")
find_library(T75_ENGINE ax_engine HINTS /soc/lib)
find_library(T75_SYS ax_sys HINTS /soc/lib)
if(T75_AX_INCLUDE AND T75_ENGINE AND T75_SYS)
  set_source_files_properties(multithread/mt_detector.cpp PROPERTIES
    COMPILE_DEFINITIONS T75_AX650 INCLUDE_DIRECTORIES "${T75_AX_INCLUDE}")
  target_link_libraries(auto_aim ${T75_ENGINE} ${T75_SYS})
  add_executable(t75_ax_probe EXCLUDE_FROM_ALL multithread/ax_probe.cpp)
  target_include_directories(t75_ax_probe PRIVATE ${T75_AX_INCLUDE})
  target_link_libraries(t75_ax_probe PRIVATE ${T75_ENGINE} ${T75_SYS})
endif()
