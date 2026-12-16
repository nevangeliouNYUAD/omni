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

#current_date_time="`date +%Y-%m-%d_%H-%M-%S`"
#echo $current_date_time

#source $current_source_dir/devel/setup.bash
#mkdir -p $current_source_dir/logs/$current_date_time

#rm $current_source_dir/latest
#ln -s $current_source_dir/$current_date_time $current_source_dir/latest
rm $target_dir/lastRunProcIds

ros2 launch omni_bringup omni_motor.launch.py  &
echo -n $! >> $target_dir/lastRunProcIds
echo -n " " >> $target_dir/lastRunProcIds

sleep 2s

ros2 launch omni_bringup joy_teleop.launch.py  &
echo -n $! >> $target_dir/lastRunProcIds
echo -n " " >> $target_dir/lastRunProcIds

sleep 2s

ros2 launch omni_bringup twist_mux.launch.py  &
echo -n $! >> $target_dir/lastRunProcIds
echo -n " " >> $target_dir/lastRunProcIds

#roslaunch vrpn_client_ros sample.launch server:=192.168.1.2 &
#echo -n $! >> ~/lastRunProcIds
#echo -n " " >> ~/lastRunProcIds

#sleep 5s

#rosrun vrpn_relay vrpn_relay &
#echo -n $! >> ~/lastRunProcIds
#echo -n " " >> ~/lastRunProcIds

echo "Press any key to exit..." &
read varname

#for value in {1..5}
#	do 
#		echo "Stop attempt No." 
#		echo $value
#		rostopic pub /stop_execution std_msgs/Bool true
#done

#echo "Press any key to shutdown processes"
#read varname2

echo "EXITING!!!!!!"
#kill $(cat $target_dir/lastRunProcIds)
# List all nodes and kill each one
for node in $(ros2 node list); do
    # Extract the executable name (assuming node name matches executable name)
    exec_name=$(basename "$node")
    echo $exec_name

    # Kill the node process using killall
    killall "$exec_name"
done
sleep 1s

#mate-terminal -e "bash -c 'echo \"\" > ~/lastRunProcIds & \
#cd $current_source_dir & echo \" $(pwd) \" & source /devel/setup.bash' $SHELL "
#sleep 30s
#mate-terminal -e "bash -c 'rosrun gps_measurements gps_measurements' $SHELL"
#sleep 30s
#mate-terminal -e "bash -c 'rosrun flight_pkg staple_rectangle' $SHELL"
#sleep 30s
#mate-terminal -e "bash -c 'rosrun ' $SHELL"

echo "Done"