#!/bin/bash
set -u
project=/home/rm-071/Wangsuyu/sp_vision_25-main-3
diagnostics=/home/rm-071/Wangsuyu/communication_diagnostics
cd "$project" || exit 1
./build_can_monitor/communication_monitor_test > protocol_feedback_test_20260920.log 2>&1
cpp_result=$?
cd "$diagnostics" || exit 1
python3 test_communication.py > protocol_diagnostic_test_20260920.log 2>&1
python_result=$?
cd "$project" || exit 1
if pgrep -x 'communication_test.py|standard|camera_test|cboard_test' >/dev/null; then
  echo DEVICE_BUSY > protocol_standard_probe_20260920.log
  standard_result=3
else
  ulimit -c 0
  timeout --signal=INT --kill-after=3s 20s ./build_can_monitor/standard configs/standard3.yaml > protocol_standard_probe_20260920.log 2>&1
  standard_result=$?
fi
printf 'CPP=%s\nPYTHON=%s\nSTANDARD=%s\n' "$cpp_result" "$python_result" "$standard_result" > protocol_feedback_verify_20260920_exit.txt
test "$cpp_result" = 0 && test "$python_result" = 0 && test "$standard_result" = 124
