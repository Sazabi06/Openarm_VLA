#!/usr/bin/env python3
"""
OpenArm Preview Bringup Launch
Issue #7: Standalone preview package

Extracted from bimanual_control.launch.py simulation mode.
Provides the ghost robot preview without requiring real hardware.

Usage:
    ros2 launch openarm_vla_control joint_preview.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    
    # --- Arguments ---
    urdf_arg = DeclareLaunchArgument(
        'urdf_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('openarm'), 'urdf', 'openarm_bimanual.urdf.xacro'
        ]),
        description='Path to robot URDF/Xacro file'
    )
    
    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value=PathJoinSubstitution([
            FindPackageShare('openarm_vla_control'), 'rviz', 'bimanual_control.rviz'
        ]),
        description='RViz config file'
    )
    
    # --- Robot Description ---
    robot_description = Command([
        'xacro ', LaunchConfiguration('urdf_file')
    ])
    
    # --- Preview Robot State Publisher ---
    # Uses frame_prefix 'preview/' to avoid TF conflicts with real robot
    preview_rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='preview_robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'frame_prefix': 'preview/',
        }],
        remappings=[
            ('joint_states', '/preview_joint_states'),
        ]
    )
    
    # --- Joint State Publisher GUI ---
    # Interactive sliders for previewing poses
    jsp_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='preview_jsp_gui',
        remappings=[
            ('joint_states', '/preview_joint_states'),
        ]
    )
    
    # --- Static TF: world -> preview/world ---
    # Bridge between real and preview TF trees
    tf_bridge = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='preview_tf_bridge',
        arguments=['0', '0', '0', '0', '0', '0', 'world', 'preview/world']
    )
    
    # --- RViz ---
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')]
    )
    
    return LaunchDescription([
        urdf_arg,
        rviz_config_arg,
        preview_rsp,
        jsp_gui,
        tf_bridge,
        rviz,
    ])
