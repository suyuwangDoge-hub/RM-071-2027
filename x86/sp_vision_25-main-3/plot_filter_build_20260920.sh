#!/bin/bash
cd /home/rm-071/Wangsuyu/sp_vision_25-main-3 || exit 1
cmake --build build --target standard cboard_test communication_monitor_test -j2
result=$?
printf '%s\n' "$result" > plot_filter_build_20260920_exit.txt
exit "$result"
