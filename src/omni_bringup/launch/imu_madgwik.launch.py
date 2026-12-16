from launch import LaunchDescription
import ament_index_python.packages
import launch_ros.actions
from launch.substitutions import EnvironmentVariable
from launch.actions import DeclareLaunchArgument
import os

def generate_launch_description():
    config_dir = ament_index_python.packages.get_package_share_directory('omni_bringup')
    config_file = os.path.join(config_dir, 'config', 'imu_filter.yaml')
    return LaunchDescription([
        launch_ros.actions.Node(
            package='imu_filter_madgwick', executable='imu_filter_madgwick_node', name='imu_filter', output='screen',
            parameters=[config_file],
            remappings=[('/imu/data_raw', '/omni/highres_imu'), 
                        ('/imu/data', '/omni/highres_imu_madgwick'),],
            arguments=["--ros-args", "--log-level", "warn"]) 
    ])