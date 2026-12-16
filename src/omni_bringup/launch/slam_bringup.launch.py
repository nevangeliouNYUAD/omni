from launch import LaunchDescription
from ament_index_python.packages import get_package_share_path, get_package_share_directory
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable, TimerAction
from pathlib import Path
from launch.substitutions import Command, EnvironmentVariable, LaunchConfiguration
from launch.actions import IncludeLaunchDescription, TimerAction, SetLaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.actions import ExecuteProcess
import ament_index_python.packages
import launch_ros.actions
import yaml
import os
import subprocess


def generate_launch_description():

    # Declare use_sim_time argument
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )
    
    #RGBD odometry from realsense d435i camera
    parameters_rgbd=[{
          'frame_id':'base_link',
          'subscribe_depth':True,
          'subscribe_odom_info':True,
          'approx_sync': False,
          'wait_for_transform': 0.2,
          'use_sim_time': LaunchConfiguration('use_sim_time'),
          'publish_tf': False,
          'wait_imu_to_init':True,
          'Odom/Strategy':'1', #0: F2M, 1: F2F
          'Vis/CorType':'1', #0: Feuters Matching, 1: Optical Flow (more matches but less robust)
          'GFTT/MinDistance':'15', #Default: 5
          #'Odom/ResetCountdown': '5',
          }]

    remappings_rgbd=[
          ('imu', '/imu/data'),
          ('rgb/image', '/camera/color/image_raw'),
          ('rgb/camera_info', '/camera/color/camera_info'),
          ('depth/image', '/camera/realigned_depth_to_color/image_raw'),
          ('/odom_rgbd_image','/rgbd_odom_rgbd_image'),
          ('/odom_last_frame','/rgbd_odom_last_frame'),
          ('/odom_local_map','/rgbd_odom_local_map'),
          ('/odom_info_lite','/rgbd_odom_info_lite'),
          ('/odom','/rgbd_odom'),
          ('/odom_info','/rgbd_odom_info'),
          ('/odom_local_scan_map','/rgbd_odom_local_scan_map')
    ]
    
    rtabmap_rgbd_odom = Node(
            package='rtabmap_odom', executable='rgbd_odometry', output='screen',
            parameters=parameters_rgbd,
            remappings=remappings_rgbd,
            arguments=["--ros-args", "--log-level", "warn"])
          
    #Icp odometry from LIDAR 
    parameters_icp=[{
          'frame_id':'base_footprint',
          'wait_for_transform': 0.2,
          'approx_sync': True,
          'deskewing': False,
          'use_sim_time': LaunchConfiguration('use_sim_time'),
          'scan_cloud_max_points': 0,
          #'scan_voxel_size': 0.1,
          'wait_imu_to_init': False,
          #'guess_frame_id': '/odometry/filtered',
          'publish_tf': True,
          'Icp/PointToPlaneK': '15',
          'Odom/ResetCountdown': '10',
          'Odom/ImageBufferSize': '30',
          'Icp/VoxelSize': '0.1', #done with 'scan_voxel_size' http://official-rtab-map-forum.206.s1.nabble.com/Gaining-understanding-in-the-many-different-filter-parameters-and-options-td9140.html
          'Icp/MaxTranslation': '0.2',
          'Icp/MaxRotation': '1.26',
          'Icp/Iterations': '15',
          'OdomF2M/ScanSubtractRadius': '0.1', #http://official-rtab-map-forum.206.s1.nabble.com/Gaining-understanding-in-the-many-different-filter-parameters-and-options-td9140.html
          'OdomF2M/ScanMaxSize': '2000'
          }]

    remappings_icp=[
          ('scan_topic', '/no_scan_topic'),
          ('scan_cloud', '/velodyne_points'),
          ('imu', '/omni/highres_imu_madgwick'),
          ('/odom_rgbd_image','/icp_odom_rgbd_image'),
          ('/odom_last_frame','/icp_odom_last_frame'),
          ('/odom_local_map','/icp_odom_local_map'),
          ('/odom_info_lite','/icp_odom_info_lite'),
          ('/odom','/icp_odom'),
          ('/odom_info','/icp_odom_info'),
          ('/odom_local_scan_map','/icp_odom_local_scan_map'),
          ('/odom_filtered_input_scan','/icp_odom_filtered_input_scan')
    ]
    
    rtabmap_icp_odom = Node(
            package='rtabmap_odom', executable='icp_odometry', output='screen',
            parameters=parameters_icp,
            remappings=remappings_icp,
            emulate_tty=True,
            arguments=["--ros-args", "--log-level", "warn"])  
   
    rtabmap_slam = Node(
            package='rtabmap_slam', executable='rtabmap', name='rtabmap', output='screen',
            parameters= [{
		        'frame_id': 'base_footprint',
          	        'approx_sync': True, #For external odom (odometry filtered) it should be true
                        'publish_tf':True,
                        'subscribe_odom_info': False, #external odom used
                        'wait_imu_to_init': False,
                        'wait_for_transform': 0.2,
                        'map_always_update': True,
                        'use_sim_time': LaunchConfiguration('use_sim_time'),
                        'subscribe_scan_cloud': True,
                        'subscribe_depth': True,
                        'subscribe_rgb': True,
                        #By default, rtabmap is in mapping mode. To set in localization mode with a previously created map (remember not to delete_db_in_start)
                        'Mem/IncrementalMemory': 'True',
                        #Configure database. Be cautious
                        #'database_path': "~/.ros/rtabmap_F1_209_noMarker_1350_localization.db",
                        'RGBD/MarkerDetection': 'False',
                        'Marker/CornerRefinementMethod': '1', #1: Subpixel
                        'Marker/Dictionary': '3', #DICT_ARUCO_4X4_1000=3
                        'Marker/Length': '0.15',
                        'Marker/MaxDepthError': '0.01',
                        'Marker/MaxRange': '10',
                        'Marker/MinRange': '0',
                        'Optimizer/Strategy': '1',
                        'Optimizer/Robust':'True',
	        	'Optimizer/Iterations':'10',
          	        'RGBD/OptimizeMaxError':'0',
                        #By setting to false (which is the default), on loop closures the graph will be optimized from the first pose in the map
                        #https://wiki.ros.org/rtabmap_ros/Tutorials/SetupOnYourRobot#:~:text=The%20%2D%2Ddelete_db_on_start%20argument%20will,you%20should%20remove%20%2D%2Ddelete_db_on_start
          	        #'RGBD/OptimizeFromGraphEnd':'true',
                        #'Rtabmap/StartNewMapOnLoopClosure':'true'
                        #Correct odometry using the input lidar topic using ICP.
                        'RGBD/NeighborLinkRefining': "true",
          	        'Rtabmap/DetectionRate':'1',
                        #For a planar 2D map
                        'Reg/Force3DoF': "true",
                        #If true, the occupancy grid is created from the cloud generated by the depth camera. If false, the occupancy grid is created from the laser scans.
                        'Grid/FromDepth': "false",
                        #Parameters for ground/obstacles detection
                        'Grid/GroundIsObstacle': "false",
                        'Grid/NormalsSegmentation': "false",
		        #'Grid/MinGroundHeight':"-0.25",
                        #'Grid/MaxGroundAngle': "20", #Only if NormalSegmentation = True
		        'Grid/MaxGroundHeight':"0.10", #should be set if normalSegmentation = False
		        'Grid/MaxObstacleHeight':"1.0",
                        'Grid/NoiseFilteringRadius':'0.1', #'cloud_noise_filtering_radius':'0.1',
                        'Grid/NoiseFilteringMinNeighbors':'10', #'cloud_noise_filtering_min_neighbors':'10',
                        #LIDAR RANGE
                        'Grid/RangeMax':'10',
                        'Grid/RayTracing': 'True',
		    }],
            remappings=[
                        ('imu', '/omni/highres_imu_madgwick'),
                        ('rgb/image', '/camera/color/image_raw'),
                        ('rgb/camera_info', '/camera/color/camera_info'),
                        ('depth/image', '/camera/realigned_depth_to_color/image_raw'),
                        ('scan_cloud', '/velodyne_points'),
                        #to use robot_localization
                        #('/odom','/odometry/filtered'),
                        #to use icp:
                        ('/odom','/icp_odom'),
            ],
            #arguments=["--ros-args", "--log-level", "info"])
            arguments=["--delete_db_on_start", "--ros-args", "--log-level", "info"])
            
    rtabmap_viz = Node(
            package='rtabmap_viz', executable='rtabmap_viz', output='screen',
            #parameters=parameters_rgbd,
            #remappings=remappings_rgbd
            parameters=parameters_icp,
            remappings=[
                        ('scan_cloud', '/velodyne_points'),
                        ('imu', '/omni/highres_imu_madgwick'),
                        ('rgb/image', '/camera/color/image_raw'),
                        ('rgb/camera_info', '/camera/color/camera_info'),
                        ('depth/image', '/camera/realigned_depth_to_color/image_raw'),
                        #('/odom','/odometry/filtered'),
                        #to use icp:
                        ('/odom','/icp_odom'),
                        ('/odom_info','/icp_odom_info'),
                        ('/odom_local_scan_map','/icp_odom_local_scan_map'),
                        ('/odom_filtered_input_scan','/icp_odom_filtered_input_scan'),
                        ('/odom_rgbd_image','/icp_odom_rgbd_image'),
                        ('/odom_last_frame','/icp_odom_last_frame'),
                        ('/odom_local_map','/icp_odom_local_map'),
                        ('/odom_info_lite','/icp_odom_info_lite')
            ],
            )
    
    #Enable only if using recorded data   
    depth_static_tf = Node(
            package='tf2_ros', executable='static_transform_publisher', output='screen',
            arguments=['0', '0', '0', '0', '0', '0', 'camera_link', 'camera_depth_frame'])
    
    depth_optical_static_tf = Node(
            package='tf2_ros', executable='static_transform_publisher', output='screen',
            arguments=['0', '0', '0', '-1.5707963', '0', '-1.5707963', 'camera_depth_frame', 'camera_depth_optical_frame']) 
            
    color_static_tf = Node(
            package='tf2_ros', executable='static_transform_publisher', output='screen',
            arguments=['-0.0', '0.015', '0', '-0.006', '0.000006', '0.002', 'camera_link', 'camera_color_frame'])
    
    color_optical_static_tf = Node(
            package='tf2_ros', executable='static_transform_publisher', output='screen',
            arguments=['0', '0.015', '0', '-1.5707963', '0', '-1.5707963', 'camera_color_frame', 'camera_color_optical_frame']) 
            
    accel_static_tf = Node(
            package='tf2_ros', executable='static_transform_publisher', output='screen',
            arguments=['-0.012', '-0.006', '0.005', '0', '0', '0', 'camera_link', 'camera_accel_frame'])
    
    accel_optical_static_tf = Node(
            package='tf2_ros', executable='static_transform_publisher', output='screen',
            arguments=['-0.012', '-0.006', '0.005', '-1.5707963', '0', '-1.5707963', 'camera_accel_frame', 'camera_accel_optical_frame'])             

    gyro_static_tf = Node(
            package='tf2_ros', executable='static_transform_publisher', output='screen',
            arguments=['-0.012', '-0.006', '0.005', '0', '0', '0', 'camera_link', 'camera_gyro_frame'])
    
    gyro_optical_static_tf = Node(
            package='tf2_ros', executable='static_transform_publisher', output='screen',
            arguments=['-0.012', '-0.006', '0.005', '-1.5707963', '0', '-1.5707963', 'camera_gyro_frame', 'camera_gyro_optical_frame']) 

    # The IMU frame is missing in TF tree, add it:
    imu_static_tf = Node(
            package='tf2_ros', executable='static_transform_publisher', output='screen',
            arguments=['0', '0', '0', '0', '0', '0', 'camera_gyro_optical_frame', 'camera_imu_optical_frame']) 
    
    return LaunchDescription([

        use_sim_time_arg,
        
        
        # ICP Odometry with a delay
        TimerAction(period=0.0, actions=[rtabmap_icp_odom]),

        # RTAB-Map RGBD odom with a delay
        #TimerAction(period=10.0, actions=[rtabmap_rgbd_odom]),

        #TimerAction for the 'robot_localization' ekf.launch.py
        #TimerAction(period=12.0, actions=[robot_localization_launch]),
        TimerAction(period=5.0, actions=[rtabmap_slam]),
        #TimerAction(period=5.0, actions=[rtabmap_viz]),

        #Enable the following only if using recorded data
        #depth_static_tf,
        #depth_optical_static_tf,
        #color_static_tf,
        #color_optical_static_tf,
        #accel_static_tf,
        #accel_optical_static_tf,
        #gyro_static_tf,
        #gyro_optical_static_tf,      
    ])