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
    #default_model_path = os.path.join(
    #    urdf_tutorial_path, 'urdf', 'omni_description.urdf')

    # Read URDF file content
    with open(default_model_path, 'r') as urdf_file:
        robot_description = urdf_file.read()

    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )
    
    joint_state_publisher_gui = launch_ros.actions.Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        parameters=[{
                'joint_names': '$(find omni_description)/config/joint_names.yaml'
            }],
        output='screen'
    )

    # Spawn the robot into the simulation
    ignition_spawn_entity = launch_ros.actions.Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=[
            '-string', robot_description,
            '-name', robot_name_in_model,
            '-allow_renaming', 'true',  # Corrected typo
            '-z', '0.1'
        ]
    )

    # Load joint_state_broadcaster after spawning the robot
    load_joint_state_broadcaster_bak = launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active',
             'joint_state_broadcaster'],
        output='screen'
    )
    
    # Node to load joint_state_broadcaster (instead of load_controller)
    load_joint_state_broadcaster = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_broadcaster',
        output='screen'
    )

    # Load velocity_controller after joint_state_broadcaster is active
    load_joint_trajectory_controller = launch.actions.ExecuteProcess(
        cmd=['ros2', 'control', 'load_controller', '--set-state', 'active', 'velocity_controller'],
        output='screen'
    )

    # Include Ignition Gazebo Launch
    gazebo_launch = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('ros_ign_gazebo'),
                'launch',
                'ign_gazebo.launch.py'
            )
        ),
        launch_arguments={'gz_args': 'empty.sdf'}.items(),
    )

    # Create LaunchDescription and populate
    ld = launch.LaunchDescription()
    
    # Set the GAZEBO_MODEL_PATH environment variable
    gazebo_model_path = os.path.join('/home/omninuc/.gazebo/models')
    ld.add_action(launch.actions.SetEnvironmentVariable(name='IGN_GAZEBO_RESOURCE_PATH', value=gazebo_model_path))

    # Add Gazebo launch
    ld.add_action(gazebo_launch)
    # Add joint_state_publisher_gui
    # ld.add_action(joint_state_publisher_gui)
    # Add robot_state_publisher
    ld.add_action(robot_state_publisher_node)

    # Add spawn_entity
    ld.add_action(ignition_spawn_entity)


    # Add event handler to load joint_state_broadcaster after spawn_entity exits
    ld.add_action(
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=ignition_spawn_entity,
                on_exit=[load_joint_state_broadcaster],
            )
        )
    )

    # Add event handler to load velocity_controller after joint_state_broadcaster exits
    ld.add_action(
        launch.actions.RegisterEventHandler(
           event_handler=launch.event_handlers.OnProcessExit(
               target_action=load_joint_state_broadcaster,
               on_exit=[load_joint_trajectory_controller],
            )
        )
    )

    return ld
    