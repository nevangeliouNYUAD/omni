import launch
import launch.event_handlers
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
import os


def generate_launch_description():
    # Get default path
    robot_name_in_model = "omni"
    urdf_tutorial_path = get_package_share_directory('omni_description')
    default_model_path = os.path.join(
        urdf_tutorial_path, 'urdf', 'omni_description.urdf')
    
    # Read URDF file content
    with open(default_model_path, 'r') as urdf_file:
        robot_description = urdf_file.read()

    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )

    # Create LaunchDescription and populate
    ld = launch.LaunchDescription()

    # Add joint_state_publisher_gui
    # ld.add_action(joint_state_publisher_gui)
    # Add robot_state_publisher
    ld.add_action(robot_state_publisher_node)

    return ld
    