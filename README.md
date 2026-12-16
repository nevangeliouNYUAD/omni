# omni
Code for controlling the hardware of custom NYUAD omnivehicle in ROS2. Tested on Ubuntu 22 with ROS2.

# [CAUTION] Prior to colcon build:
Make sure you modify hardware_config.yaml to include hardware changes

# Tmux
Must be installed.

# Post bulding
On a terminal run ./src/omni_bringup/scripts/hardware_bringup.sh 
This will NOT launch your mapping solution. Only motors, and any other hardware you might have configured in above file.
