#!/bin/bash
set -u
cd /home/rm-071/Wangsuyu/sp_vision_25-main-3 || exit 1
cmake -S . -B build
configure_result=$?
if [ "$configure_result" = 0 ]; then
  cmake --build build -j2
  build_result=$?
else
  build_result=$configure_result
fi
printf '%s\n' "$build_result" > build_full_20260920_exit.txt
exit "$build_result"
