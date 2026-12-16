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
    
    # Static transform broadcaster for Realsense frame
    realsense_tf_node = Node(
        package='tf2_ros', executable='static_transform_publisher', name="realsense_tf_broadcaster",
        output='screen',
        arguments=['0.0', '0.0', '0.0', '0.0', '-1.5707963267949', '1.5707963267949', 'Realsense_Link', 'camera_link']
    )
            
    # Include realsense camera launch file
    realsense_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('realsense2_camera'),
            'launch',
            'rs_launch.py'
        )),
        #launch_arguments={
        #    'camera_namespace': 'NIKOLAOS',
        #    'enable_gyro': 'false',
        #    'enable_accel': 'false',
        #    'accel_fps': '250',
        #    'gyro_fps': '400',
        #    'unite_imu_method': '2',
        #    'publish_tf': 'true',
        #    'tf_publish_rate':'0.0',
        #    'initial_reset': 'true',
        #    'enable_color': 'true',
        #    'rgb_camera.color_profile': '1280,720,15',
        #    'rgb_camera.color_format': 'RGB8',
        #    'enable_depth': 'true',
        #    'depth_module.depth_profile': '1280,720,15',
        #    'enable_sync': 'true',
        #    'hold_back_imu_for_frames': 'false',
        #    'pointcloud.enable': 'true',
        #    'align_depth.enable':'true',
        #}.items()
    )
    
    # Include realsense camera launch file
    realsense_launch2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('realsense2_camera'),
            'launch',
            'rs_launch.py'
        )),
    )
    
    # Because of this issue: https://github.com/IntelRealSense/realsense-ros/issues/2564
    # Generate point cloud from not aligned depth            
    depth_to_pcd = Node(
            package='rtabmap_util', executable='point_cloud_xyz', name="depth_to_pcd_node", output='screen',
            parameters=[{'approx_sync':False}],
            remappings=[('depth/image',       '/camera/depth/image_rect_raw'),
                        ('depth/camera_info', '/camera/depth/camera_info'),
                        ('cloud',             '/camera/pcd')])
    
    # Generate aligned depth to color camera from the point cloud above       
    pcd_to_depthimage = Node(
            package='rtabmap_util', executable='pointcloud_to_depthimage', name="pcd_to_depth_node", output='screen',
            parameters=[{ 'decimation':2,
                          'fixed_frame_id':'camera_link',
                          'fill_holes_size':1}],
            remappings=[('camera_info', '/camera/color/camera_info'),
                        ('cloud',       '/camera/pcd'),
                        ('image_raw',   '/camera/realigned_depth_to_color/image_raw')]) 
    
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

        
        # Realsense TF
        TimerAction(period=1.0, actions=[realsense_tf_node]),

        # Launch realsense camera
        TimerAction(period=1.0, actions=[realsense_launch2]),
       
        # Launch other rgbd_odom requirements
        TimerAction(
            period=5.0,
            actions=[
                depth_to_pcd,
                pcd_to_depthimage,
                gyro_static_tf,
                gyro_optical_static_tf,
                imu_static_tf,
            ]
        ),   
    ])