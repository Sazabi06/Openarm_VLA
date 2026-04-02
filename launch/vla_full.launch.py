#!/usr/bin/env python3
"""
OpenArm VLA Full Stack Launch
Issue #13: End-to-end VLA pipeline

Launches the complete VLA inference pipeline:
1. Camera driver (RealSense)
2. Robot bringup (real or sim)
3. Observation builder
4. VLA mock/real inference server
5. Action executor

Usage:
    # With mock VLA:
    ros2 launch openarm_vla_control vla_full.launch.py mode:=simulation use_mock:=true
    
    # With real VLA (requires GPU server):
    ros2 launch openarm_vla_control vla_full.launch.py mode:=real use_mock:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    
    # --- Arguments ---
    mode_arg = DeclareLaunchArgument(
        'mode', default_value='simulation',
        description='Robot mode: simulation or real')
    
    mock_arg = DeclareLaunchArgument(
        'use_mock', default_value='true',
        description='Use mock VLA server instead of real model')
    
    camera_arg = DeclareLaunchArgument(
        'enable_camera', default_value='true',
        description='Enable RealSense camera')
    
    # --- Camera Bringup (RealSense) ---
    camera_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('openarm_vla_control'),
                'launch', 'camera_bringup.launch.py'
            ])
        ),
        condition=IfCondition(LaunchConfiguration('enable_camera'))
    )
    
    # --- Observation Builder ---
    obs_builder = Node(
        package='openarm_vla_control',
        executable='observation_builder',
        name='observation_builder',
        parameters=[{
            'image_width': 640,
            'image_height': 480,
            'sync_slop': 0.05,
        }]
    )
    
    # --- VLA Mock Server ---
    vla_mock = Node(
        package='openarm_vla_control',
        executable='vla_mock_server',
        name='vla_mock_server',
        parameters=[{
            'frequency': 10.0,
            'amplitude': 0.3,
            'action_mode': 'sine',
        }],
        condition=IfCondition(LaunchConfiguration('use_mock'))
    )
    
    # --- Bimanual Arm Controller ---
    arm_controller = Node(
        package='openarm_vla_control',
        executable='bimanual_arm_controller',
        name='bimanual_arm_controller',
        parameters=[{
            'mode': LaunchConfiguration('mode'),
            'trajectory_duration': 2.0,
            'safety_confirmation': True,
            'velocity_scaling': 0.5,
        }]
    )
    
    return LaunchDescription([
        mode_arg,
        mock_arg,
        camera_arg,
        camera_launch,
        obs_builder,
        vla_mock,
        arm_controller,
    ])
