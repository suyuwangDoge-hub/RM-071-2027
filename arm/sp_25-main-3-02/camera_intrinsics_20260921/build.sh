#!/bin/bash
cd /home/rm-071/Wangsuyu/sp_vision_25-main-3 || exit 1
{
  cmake --build build --target camera_test calibrate_camera -j2 &&
  g++ -std=c++17 -O2 tests/intrinsics_test.cpp -o build/intrinsics_test $(pkg-config --cflags --libs opencv4) -lfmt -lyaml-cpp
} > camera_intrinsics_20260921/build.log 2>&1
printf '%s\n' "$?" > camera_intrinsics_20260921/build.exit
