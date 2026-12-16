#!/bin/bash
# My first script

# Get the current script directory
current_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Move two directories up
target_dir="$(dirname "$(dirname "$(dirname "$current_dir")")")"

# Print the target directory (optional)
echo "Target directory: $target_dir"

# Now you can use the target directory for further operations
# For example, change to that directory
cd "$target_dir"
source $target_dir/install/setup.bash

ros2 launch mavros apm.launch fcu_url:=/dev/fcu:921600 &
sleep 5s

ros2 launch omni_bringup imu_madgwik.launch.py &
echo "Done"