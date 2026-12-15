#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")"
exec ./build/mt_auto_aim_debug configs/standard4.yaml \
  --recognition-only --headless --disable-dt-gap-reset --infer-requests=2 "$@"
