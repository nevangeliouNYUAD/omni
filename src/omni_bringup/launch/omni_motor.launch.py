from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
import launch_ros.actions
from launch.substitutions import EnvironmentVariable
from launch.actions import DeclareLaunchArgument

def generate_launch_description():
    return LaunchDescription([
        launch_ros.actions.Node(
            package='omni_motor_ctrl',
            executable='omni_motor_bulkctrl_torque', #change for torque control. TODO: Change the DXL motor firmware setup to torque ctrl
            #executable='omni_motor_bulkctrl_velocity',
            name='omni_motor_ctrl_node',
            output='screen',
           ),
    ])