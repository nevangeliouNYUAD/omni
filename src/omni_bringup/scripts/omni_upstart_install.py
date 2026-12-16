import robot_upstart
j = robot_upstart.Job(name="omni_ros", user="omninuc", workspace_setup="source /home/omninuc/projects/omni/install/setup.bash")
j.symlink = True
j.add(package="omni_bringup", filename="launch/joy_teleop.launch.py")
j.add(package="omni_bringup", filename="launch/omni_motor.launch.py")
j.install()

#https://roboticsbackend.com/make-ros-launch-start-on-boot-with-robot_upstart/