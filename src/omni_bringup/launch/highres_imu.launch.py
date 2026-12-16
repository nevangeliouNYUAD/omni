from launch import LaunchDescription
import ament_index_python.packages
import launch_ros.actions
from launch.substitutions import EnvironmentVariable
from launch.actions import DeclareLaunchArgument
import os

def generate_launch_description():
    config_dir = ament_index_python.packages.get_package_share_directory('omni_bringup')
    return LaunchDescription([
        launch_ros.actions.Node(
            package='omni_bringup', executable='pixhawk_highres_imu', name='highres_imu_node', output='screen',
            arguments=["--ros-args", "--log-level", "warn"]) 
    ])