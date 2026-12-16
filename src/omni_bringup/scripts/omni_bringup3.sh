#!/usr/bin/env bash
set -Eeuo pipefail

current_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
target_dir="$(dirname "$(dirname "$(dirname "$current_dir")")")"

# allow unset vars during setup.bash
set +u
source "$target_dir/install/setup.bash"
set -u

# --- the rest exactly as before ---
pids=()

start_bg() { setsid "$@" & pids+=("$!"); echo "Started: $* (pid=$!)"; }

cleanup_ran=0
cleanup() {
  (( cleanup_ran )) && return || cleanup_ran=1
  echo -e "\n>>> Stopping launched processes…"
  for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null && kill -INT "-$pid" 2>/dev/null || true; done
  sleep 3
  for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null && kill -TERM "-$pid" 2>/dev/null || true; done
  sleep 2
  for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null && kill -KILL "-$pid" 2>/dev/null || true; done
}
trap cleanup INT TERM EXIT

start_bg ros2 launch omni_bringup omni_motor.launch.py
sleep 2
start_bg ros2 launch omni_bringup joy_teleop.launch.py
sleep 2
start_bg ros2 launch omni_bringup twist_mux.launch.py

wait
echo "Done."
