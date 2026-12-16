from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions
from launch.substitutions import EnvironmentVariable
from launch.actions import DeclareLaunchArgument

def generate_launch_description():
    return LaunchDescription([
        launch_ros.actions.Node(
            package='omni_pendulum',
            executable='omni_pendulum_node_mid_calib',
            name='omni_pendulum_node',
            output='screen',
           ),
    ])