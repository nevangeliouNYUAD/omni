from launch import LaunchDescription
from launch_ros.actions import Node

import ament_index_python.packages
import os


def generate_launch_description():
    config_dir = ament_index_python.packages.get_package_share_directory('omni_bringup')
    config_file = os.path.join(config_dir, 'config', 'vrpn_mocap_client.yaml')

    return LaunchDescription([
        Node(
            package='vrpn_mocap',
            executable='client_node',
            namespace='vrpn_mocap',
            name='client_node',
            output='screen',
            parameters=[config_file],
            arguments=["--ros-args", "--log-level", "info"]
        )
    ])