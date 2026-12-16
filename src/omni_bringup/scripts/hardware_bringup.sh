#!/usr/bin/env bash

set -Eeuo pipefail

SESSION="omni"

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
current_dir="$script_dir"
config_file="$script_dir/../config/hardware_config.yaml"

# ---------------------------------------------------
# Parse YAML booleans
# ---------------------------------------------------

get_yaml_bool() {
    local key="$1"
    grep "^${key}:" "$config_file" | awk '{print tolower($2)}'
}

HAVE_PENDULUM=$(get_yaml_bool "HAVE_PENDULUM")
HAVE_VELODYNE=$(get_yaml_bool "HAVE_VELODYNE")
HAVE_REALSENSE=$(get_yaml_bool "HAVE_REALSENSE")
HAVE_PIXHAWK=$(get_yaml_bool "HAVE_PIXHAWK")
HAVE_VICON=$(get_yaml_bool "HAVE_VICON")

echo "================================="
echo "Hardware configuration:"
echo "PENDULUM  : $HAVE_PENDULUM"
echo "VELODYNE  : $HAVE_VELODYNE"
echo "REALSENSE : $HAVE_REALSENSE"
echo "PIXHAWK   : $HAVE_PIXHAWK"
echo "vicon   : $HAVE_VICON"
echo "================================="

echo ""
echo "============= TMUX HELP ================="
echo "Detach session      : Ctrl+b then d"
echo "Move between panes  : Ctrl+b + arrow key"
echo "Zoom current pane   : Ctrl+b then z"
echo "Kill current pane   : Ctrl+b then x"
echo ""
echo "Reattach later      : tmux attach -t omni"
echo ""
echo "List tmux sessions  : tmux ls"
echo ""
echo "Kill everything     : tmux kill-session -t omni"
echo "========================================="
echo ""



# ---------------------------------------------------
# Kill existing session if already running
# ---------------------------------------------------

tmux has-session -t "$SESSION" 2>/dev/null && {
    echo "Killing existing tmux session: $SESSION"
    tmux kill-session -t "$SESSION"
}

# ---------------------------------------------------
# Create tmux session
# ---------------------------------------------------
core_pane=$(tmux new-session -d -s "$SESSION" -n bringup \
    -c "$script_dir" -P -F '#{pane_id}')
window="${SESSION}:bringup"

#gnome-terminal --maximize -- tmux attach-session -t "$SESSION" &
#sleep 2

launch_pane() {
    local script="$1"
    local pane

    pane=$(tmux split-window -d -f -v -l 3 -t "$core_pane" \
        -c "$script_dir" -P -F '#{pane_id}')
    tmux select-layout -t "$window" tiled >/dev/null
    tmux send-keys -t "$pane" "./$script" C-m
}

tmux send-keys -t "$core_pane" './omni_bringup3.sh' C-m
sleep 5

if [[ "$HAVE_PENDULUM" == true ]]; then
    launch_pane pendulum_bringup.sh
    sleep 15
fi

launch_pane omni_desc_bringup.sh
sleep 3

if [[ "$HAVE_PIXHAWK" == true ]]; then
    launch_pane highres_imu_bringup.sh
    sleep 3
fi

if [[ "$HAVE_VELODYNE" == true ]]; then
    launch_pane velodyne_bringup.sh
    sleep 3
fi

if [[ "$HAVE_REALSENSE" == true ]]; then
    launch_pane realsense_bringup.sh
    sleep 3
fi

if [[ "$HAVE_VICON" == true ]]; then
    launch_pane mocap_bringup.sh
    sleep 5
fi

launch_pane robot_localization.sh
sleep 3

echo "All enabled hardware launch commands sent."