#!/usr/bin/env bash
set -Eeuo pipefail

current_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
target_dir="$(dirname "$(dirname "$(dirname "$current_dir")")")"

echo "Target directory: $target_dir"
cd "$target_dir"

set +u
source "$target_dir/install/setup.bash"
set -u

cleanup() {
  echo -e "\n>>> Stopping robot_localization..."
}

trap cleanup INT TERM EXIT

ros2 launch omni_bringup robot_localization.launch.py

echo "Done."