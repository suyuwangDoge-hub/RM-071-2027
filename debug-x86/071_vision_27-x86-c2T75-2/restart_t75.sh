#!/usr/bin/env bash
# Restart mt_auto_aim_debug for this project. Refuses to interrupt an active
# recording unless --force is given.
set -euo pipefail

ROOT="$(cd -P -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
EXE="$ROOT/build/mt_auto_aim_debug"
CFG="$ROOT/configs/standard4_T75.yaml"
LOG="${T75_RESTART_LOG:-/tmp/mt_auto_aim_debug_restart.log}"
FORCE=0
LAUNCH_ARGS=()

usage() {
  echo "用法: $0 [--force]"
  echo "  默认检查 /sessions/ 录制占用；--force 可在录制中强制重启。"
}

case "${1:-}" in
  "") ;;
  --force) FORCE=1 ;;
  -h|--help)
    usage
    exit 0
    ;;
  *)
    usage >&2
    exit 2
    ;;
esac

if [[ ! -x "$EXE" ]]; then
  echo "找不到可执行文件: $EXE" >&2
  exit 1
fi
if ! command -v setsid >/dev/null 2>&1; then
  echo "缺少 setsid，无法可靠后台启动" >&2
  exit 1
fi

find_pids() {
  local dir pid exe cwd
  for dir in /proc/[0-9]*; do
    pid="${dir#/proc/}"
    [[ -r "$dir/cmdline" ]] || continue
    exe="$(readlink "$dir/exe" 2>/dev/null || true)"
    # A rebuilt executable is shown as "<path> (deleted)" while the old
    # process is still running; it must still be stopped to avoid duplicates.
    [[ "$exe" == "$EXE" || "$exe" == "$EXE (deleted)" ]] || continue
    cwd="$(readlink "$dir/cwd" 2>/dev/null || true)"
    [[ "$cwd" == "$ROOT" ]] || continue
    echo "$pid"
  done
}

shutdown_pids() {
  local sig="$1" pid
  shift
  for pid in "$@"; do
    kill "-$sig" "$pid" 2>/dev/null || true
  done
}

wait_until_stopped() {
  local attempt remaining
  for attempt in {1..40}; do
    mapfile -t remaining < <(find_pids)
    if ((${#remaining[@]} == 0)); then
      return 0
    fi
    sleep 0.2
  done
  mapfile -t remaining < <(find_pids)
  ((${#remaining[@]} == 0))
}

mapfile -t PIDS < <(find_pids)
ACTIVE=0
for pid in "${PIDS[@]}"; do
  for fd in /proc/"$pid"/fd/*; do
    target="$(readlink "$fd" 2>/dev/null || true)"
    if [[ "$target" == *"/sessions/"* ]]; then
      echo "检测到录制占用: PID $pid -> $target" >&2
      ACTIVE=1
    fi
  done
done
if ((ACTIVE)) && ((!FORCE)); then
  echo "录制进行中，已取消重启；确认可中断时使用 --force。" >&2
  exit 3
fi

if ((${#PIDS[@]})); then
echo "停止 T75: ${PIDS[*]}"
  shutdown_pids INT "${PIDS[@]}"
  if ! wait_until_stopped; then
    mapfile -t PIDS < <(find_pids)
    echo "SIGINT 超时，发送 SIGTERM: ${PIDS[*]}"
    shutdown_pids TERM "${PIDS[@]}"
    if ! wait_until_stopped; then
      mapfile -t PIDS < <(find_pids)
      echo "SIGTERM 仍超时，强制结束: ${PIDS[*]}"
      shutdown_pids KILL "${PIDS[@]}"
      sleep 0.5
    fi
  fi
else
  echo "未发现正在运行的 T75"
fi

# SSH 启动时通常没有 DISPLAY；默认找回 i 当前的 GNOME 桌面显示。
# 如果显示不可用，显式切到 --headless=true，避免 YOLOv5 的 cv::imshow
# 报 GTK 错误后整帧被丢弃（进程仍存活但实际看不到目标）。
if [[ -z "${DISPLAY:-}" ]]; then
  export DISPLAY="${T75_DISPLAY:-:0}"
fi
if [[ -z "${XAUTHORITY:-}" ]]; then
  for candidate in "${XDG_RUNTIME_DIR:-/run/user/$(id -u)}/gdm/Xauthority" \
                   "${HOME}/.Xauthority"; do
    if [[ -r "$candidate" ]]; then
      export XAUTHORITY="$candidate"
      break
    fi
  done
fi
if [[ "${T75_HEADLESS:-0}" != "1" ]] &&
   command -v xdpyinfo >/dev/null 2>&1 &&
   timeout 3 xdpyinfo >/dev/null 2>&1; then
  echo "显示: DISPLAY=$DISPLAY XAUTHORITY=${XAUTHORITY:-<unset>}（桌面显示）"
else
  LAUNCH_ARGS+=(--headless=true)
  echo "显示不可用，使用 --headless=true 启动（检测/跟踪继续，不显示调试窗口）"
fi

mkdir -p "$(dirname -- "$LOG")"
{
  printf '\n===== T75 restart %s =====\n' "$(date '+%F %T')"
} >> "$LOG"
start_line="$(wc -l < "$LOG")"

cd -- "$ROOT"
setsid "$EXE" "${LAUNCH_ARGS[@]}" >> "$LOG" 2>&1 < /dev/null &

mapfile -t NEW_PIDS < <(find_pids)
for _ in {1..40}; do
  if ((${#NEW_PIDS[@]})); then
    break
  fi
  sleep 0.2
  mapfile -t NEW_PIDS < <(find_pids)
done
if ((${#NEW_PIDS[@]} == 0)); then
  echo "T75 启动失败，日志尾部:" >&2
  tail -n 30 "$LOG" >&2 || true
  exit 1
fi

sleep 8
mapfile -t NEW_PIDS < <(find_pids)
if ((${#NEW_PIDS[@]} == 0)); then
  echo "T75 启动后立即退出，日志尾部:" >&2
  tail -n 30 "$LOG" >&2 || true
  exit 1
fi

echo "T75 已启动: ${NEW_PIDS[*]}"
echo "日志: $LOG"
echo "配置: $CFG"
echo "启动参数: ${LAUNCH_ARGS[*]:-<无>}"
grep -nE 'fixed_command:|^  enabled:|min_angular_speed:|min_fire_interval_s:|gimbal_tolerance_deg:|fire_pulse_ms:|ekf_p0_diag:' "$CFG" | head -16 || true
latest="$(ls -dt "$ROOT"/logs/runs/* 2>/dev/null | head -1 || true)"
if [[ -n "$latest" && -f "$latest/config.yaml" ]]; then
  echo "最新 run: $latest"
  grep -nE '^fixed_command:|^  enabled:|min_angular_speed:|min_fire_interval_s:|gimbal_tolerance_deg:|fire_pulse_ms:|ekf_p0_diag:' "$latest/config.yaml" | head -16 || true
fi
echo "--- 本次启动日志 ---"
tail -n "+$((start_line + 1))" "$LOG" | tail -n 20 || true
