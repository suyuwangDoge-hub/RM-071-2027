#!/bin/bash
set -u
cd /home/rm-071/Wangsuyu/sp_vision_25-main-3 || exit 1
cmake --build build_can_monitor --target standard camera_test cboard_test communication_monitor_test -j2
result=$?
printf '%s\n' "$result" > protocol_feedback_build_20260920_exit.txt
exit "$result"
