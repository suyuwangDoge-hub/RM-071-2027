#!/bin/bash
cd /home/rm-071/Wangsuyu/sp_vision_25-main-3 || exit 1
./build/intrinsics_test > camera_intrinsics_20260921/intrinsics_test.log 2>&1
printf '%s\n' "$?" > camera_intrinsics_20260921/intrinsics_test.exit
if pgrep -x 'standard|camera_test|capture' >/dev/null; then
  printf '%s\n' 'Camera busy; skipped hardware probe' > camera_intrinsics_20260921/camera_test.log
  exit 1
fi
DISPLAY=:0 XAUTHORITY=/run/user/1000/.mutter-Xwaylandauth.60XAW3 timeout --signal=INT --kill-after=3 15s ./build/camera_test -d > camera_intrinsics_20260921/camera_test.log 2>&1
printf '%s\n' "$?" > camera_intrinsics_20260921/camera_test.exit
