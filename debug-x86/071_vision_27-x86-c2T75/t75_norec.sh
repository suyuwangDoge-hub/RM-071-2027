#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"
case "${T75_BACKEND:-AX650}" in
  AX650|NPU)
    test -s assets/t75_yolov5.axmodel || { echo "Missing assets/t75_yolov5.axmodel" >&2; exit 1; }
    exec ./build/mt_auto_aim_debug --headless configs/standard4_T75_ax.yaml "$@" ;;
  CPU)
    exec ./build/mt_auto_aim_debug_norec --headless configs/standard4_T75_norec.yaml "$@" ;;
  *) echo "T75_BACKEND must be AX650 or CPU" >&2; exit 2 ;;
esac
