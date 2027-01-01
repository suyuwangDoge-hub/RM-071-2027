#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
config=configs/standard4_T75_ax.yaml
build/tasks/auto_aim/t75_ax_probe --check assets/t75_yolov5.axmodel
build/recognition_async_test "$config" >build/async_ax.log 2>&1
grep 'accounting PASS' build/async_ax.log
for name in 1798578820148_a91397cf 1798587711687_05267215 1798588148829_6ef29081 1798586642314_2271fdee; do
  clip="logs/runs/$name/raw_0000.avi"
  echo "$clip"
  build/t75_replay configs/standard4_T75_norec.yaml "$clip" 30 >"build/cpu_$name.log"
  build/t75_replay "$config" "$clip" 30 >"build/ax_$name.log"
  python3 tools/t75_ax/compare.py "build/cpu_$name.log" "build/ax_$name.log"
done
