#!/usr/bin/env python3
"""
Complete camera + robot bringup launch file
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import yaml


def generate_launch_description():
    # Launch arguments
    mode_arg = DeclareLaunchArgument(
        'mode',
        default_value='simulation',
        description='Operation mode: simulation (fake hardware) or real'
    )
    
    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Whether to start RViz'
    )
    
    # Get launch configs
    use_rviz = LaunchConfiguration('use_rviz')
    
    def launch_setup(context):
        mode_value = LaunchConfiguration('mode').perform(context)
        use_fake = 'true' if mode_value == 'simulation' else 'false'
        
        # Include robot bringup - bimanual (dual arm) from openarm_ros2
        robot_bringup = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('openarm_bringup'), 'launch'),
                '/openarm.bimanual.launch.py'
            ]),
            launch_arguments={
                'use_fake_hardware': use_fake
            }.items()
        )
    
        # Include RealSense camera
        # Set camera_namespace to empty so topics are /camera/... not /camera/camera/...
        camera_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                os.path.join(get_package_share_directory('realsense2_camera'), 'launch'),
                '/rs_launch.py'
            ]),
            launch_arguments={
                'camera_namespace': '',
                'config_file': os.path.join(
                    get_package_share_directory('vision_advanced'),
                    'config',
                    'camera_config.yaml'
                )
            }.items()
        )
        
        # Load calibration if exists
        calibration_file = os.path.join(
            get_package_share_directory('vision_advanced'),
            'config',
            'calibration_result.yaml'
        )
        
        if os.path.exists(calibration_file):
            with open(calibration_file, 'r') as f:
                calib = yaml.safe_load(f)
            trans = calib['calibration']['translation']
            rot = calib['calibration']['rotation']
            
            # Use calibrated TF
            # The RealSense driver's base frame is "camera_link" (default).
            # base_frame_id defaults to "link", and camera_name ("camera")
            # is prepended: camera + "_" + "link" = "camera_link".
            camera_tf = Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='camera_tf_publisher',
                arguments=[
                    '--frame-id', 'openarm_body_link0',
                    '--child-frame-id', 'camera_link',
                    '--x', str(trans['x']),
                    '--y', str(trans['y']),
                    '--z', str(trans['z']),
                    '--qx', str(rot['x']),
                    '--qy', str(rot['y']),
                    '--qz', str(rot['z']),
                    '--qw', str(rot['w']),
                ]
            )
        else:
            # Use default TF (placeholder) — parent must be openarm_body_link0
            # which is the bimanual robot base in the URDF TF tree.
            # Child is "camera_link": the RealSense base frame (camera_name + "_" + "link").
            camera_tf = Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name='camera_tf_publisher',
                arguments=[
                    '--frame-id', 'openarm_body_link0',
                    '--child-frame-id', 'camera_link',
                    '--x', '0.0', '--y', '0.0', '--z', '0.5',
                    '--qx', '0.0', '--qy', '0.0', '--qz', '0.0', '--qw', '1.0',
                ]
            )
        
        # RViz
        rviz_config = os.path.join(
            get_package_share_directory('vision_advanced'),
            'rviz',
            'vision_demo.rviz'
        )
        
        rviz = Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config],
            condition=IfCondition(use_rviz)
        )
        
        return [robot_bringup, camera_launch, camera_tf, rviz]
    
    return LaunchDescription([
        mode_arg,
        use_rviz_arg,
        OpaqueFunction(function=launch_setup)
    ])
