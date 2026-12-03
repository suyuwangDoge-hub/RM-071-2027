#!/bin/bash
cd /home/rm-071/Wangsuyu/sp_vision_25-main-3 || exit 1
build_and_test() {
  cmake --build build --target capture -j2 || return
  g++ -std=c++17 -O2 -I. $(pkg-config --cflags opencv4) -c tests/capture_chessboard_test.cpp -o build/capture_chessboard_test.o || return
  python3 - <<'PY'
import pathlib, shlex, subprocess
args = shlex.split(pathlib.Path("build/CMakeFiles/capture.dir/link.txt").read_text())
args[args.index("CMakeFiles/capture.dir/calibration/capture.cpp.o")] = "capture_chessboard_test.o"
args[args.index("-o") + 1] = "capture_chessboard_test"
raise SystemExit(subprocess.run(args, cwd="build").returncode)
PY
}
build_and_test > capture_chessboard_20260921/build.log 2>&1
status=$?
printf '%s\n' "$status" > capture_chessboard_20260921/build.exit
if [ "$status" -eq 0 ]; then
  ./build/capture_chessboard_test > capture_chessboard_20260921/test.log 2>&1
  printf '%s\n' "$?" > capture_chessboard_20260921/test.exit
fi
