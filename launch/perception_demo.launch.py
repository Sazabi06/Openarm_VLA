#!/usr/bin/env python3
"""
Perception demo launch file
Launches camera, robot, and object detection
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # Arguments
    mode_arg = DeclareLaunchArgument('mode', default_value='simulation')
    
    mode = LaunchConfiguration('mode')
    
    # Include robot + camera bringup
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('vision_advanced'), 'launch'),
            '/camera_bringup.launch.py'
        ]),
        launch_arguments={
            'mode': mode,
            'use_rviz': 'true'
        }.items()
    )
    
    # Object detection node
    detector = Node(
        package='vision_advanced',
        executable='object_detector',
        name='object_detector',
        parameters=[{
            'model_path': 'yolov8n.pt',  # ultralytics auto-downloads if not found
            'confidence_threshold': 0.5,
            'target_classes': ['bottle', 'cup', 'bowl', 'apple', 'orange'],
            'use_depth': True,
            'debug_viz': True
        }],
        output='screen'
    )
    
    return LaunchDescription([
        mode_arg,
        bringup,
        detector
    ])
