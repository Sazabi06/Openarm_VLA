#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Bimanual Arm Control System Launch File

Usage:
1. Simulation Mode - RViz Preview only, drag sliders to see robot motion:
   ros2 launch bimanual_control bimanual_control.launch.py mode:=simulation

2. Preview + Execute Mode - Drag to preview, confirm to execute on real robot:
   ros2 launch bimanual_control bimanual_control.launch.py mode:=real

   Then run in another terminal:
   ros2 run bimanual_control capture_and_execute

Mode Description:
  simulation - joint_state_publisher_gui sliders + RViz, no hardware
  real       - joint_state_publisher_gui preview + bimanual_arm_controller execution
"""

import os
import subprocess
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, TimerAction, OpaqueFunction, LogInfo,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def _load_robot_description():
    """Load OpenArm Bimanual URDF"""
    try:
        description_pkg = get_package_share_directory('openarm_description')
        xacro_file = os.path.join(description_pkg, 'urdf', 'robot', 'v10.urdf.xacro')
        if not os.path.exists(xacro_file):
            xacro_file = os.path.expanduser(
                '~/ros2_ws/src/openarm_description/urdf/robot/v10.urdf.xacro')
        return subprocess.check_output(
            ['xacro', xacro_file, 'arm_type:=v10', 'bimanual:=true'],
            text=True,
        )
    except Exception as e:
        print(f'[WARN] Failed to load OpenArm URDF: {e}')
        return ('<?xml version="1.0"?>'
                '<robot name="openarm_bimanual"><link name="world"/></robot>')


def _launch_setup(context, *args, **kwargs):
    """OpaqueFunction: Generate different node sets based on mode parameter"""
    mode = LaunchConfiguration('mode').perform(context)
    start_rviz = LaunchConfiguration('start_rviz').perform(context)

    robot_description = _load_robot_description()
    nodes = []

    # ================================================================
    #  SIMULATION MODE - Pure RViz preview, no hardware
    #    We launch RSP + JSP GUI (publish to /joint_states) + RViz
    # ================================================================
    if mode == 'simulation':
        nodes.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'publish_frequency': 50.0,
            }],
        ))
        nodes.append(Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
        ))
        nodes.append(LogInfo(msg='\n'
            '============================================================\n'
            '  SIMULATION MODE - RViz Preview Only\n'
            '  Drag joint_state_publisher_gui sliders to control robot\n'
            '============================================================'))

    # ================================================================
    #  REAL MODE - Preview + Execute
    #    Hardware bringup already provides RSP + joint_state_broadcaster (/joint_states)
    #    We launch JSP GUI but REMAP to /preview_joint_states to avoid conflict
    #    capture_and_execute reads slider values from /preview_joint_states
    # ================================================================
    elif mode == 'real':
        # JSP GUI: remap output to /preview_joint_states to avoid conflict
        # with hardware's joint_state_broadcaster on /joint_states
        nodes.append(Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
            }],
            remappings=[
                ('joint_states', '/preview_joint_states'),
            ],
        ))

        # Preview robot_state_publisher: reads slider values from
        # /preview_joint_states and publishes TF with "preview/" frame prefix.
        # This creates a separate TF tree (preview/world, preview/openarm_left_link1, ...)
        # that RViz shows as a semi-transparent ghost robot for previewing.
        nodes.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='preview_robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'publish_frequency': 50.0,
                'frame_prefix': 'preview/',
            }],
            remappings=[
                ('joint_states', '/preview_joint_states'),
                ('robot_description', '/preview_robot_description'),
            ],
        ))

        # Static TF bridge: world → preview/world (identity transform)
        # so RViz can connect preview frames to the fixed frame "world"
        nodes.append(Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='preview_tf_bridge',
            arguments=['0', '0', '0', '0', '0', '0', 'world', 'preview/world'],
        ))

        nodes.append(LogInfo(msg='\n'
            '============================================================\n'
            '  REAL MODE - Preview + Execute\n'
            '\n'
            '  Prerequisite: Start OpenArm hardware first:\n'
            '    ros2 launch openarm_bringup openarm.bimanual.launch.py\n'
            '\n'
            '  Then run in another terminal:\n'
            '    ros2 run bimanual_control capture_and_execute\n'
            '\n'
            '  Workflow:\n'
            '    1) Drag sliders to set target pose (semi-transparent orange preview robot)\n'
            '    2) Press Enter in capture_and_execute terminal\n'
            '    3) Confirm to send to real robot\n'
            '\n'
            '  In RViz: Solid=Real Robot, Orange Ghost=Slider Preview\n'
            '============================================================'))

    # RViz (Start in both modes)
    if start_rviz.lower() == 'true':
        try:
            pkg_share = get_package_share_directory('bimanual_control')
            rviz_cfg = os.path.join(pkg_share, 'rviz', 'bimanual_control.rviz')
            rviz_args = ['-d', rviz_cfg] if os.path.exists(rviz_cfg) else []
        except Exception:
            rviz_args = []
        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=rviz_args,
        ))

    return nodes


def generate_launch_description():
    """Generate Launch Description"""
    return LaunchDescription([
        # ===== Parameter Declaration =====
        DeclareLaunchArgument('mode', default_value='simulation',
                              description='Operation mode: "simulation" or "real"'),
        DeclareLaunchArgument('start_rviz', default_value='true',
                              description='Whether to start RViz'),
        DeclareLaunchArgument('trajectory_duration', default_value='3.0',
                              description='Trajectory execution duration (seconds)'),
        DeclareLaunchArgument('velocity_scaling', default_value='0.5',
                              description='Velocity scaling factor (0.0-1.0)'),
        DeclareLaunchArgument('safety_confirmation', default_value='true',
                              description='Require confirmation before executing on real robot'),
        DeclareLaunchArgument('left_can_interface', default_value='can0',
                              description='CAN interface for left arm'),
        DeclareLaunchArgument('right_can_interface', default_value='can1',
                              description='CAN interface for right arm'),
        DeclareLaunchArgument('left_arm_namespace', default_value='left_arm',
                              description='Namespace for left arm'),
        DeclareLaunchArgument('right_arm_namespace', default_value='right_arm',
                              description='Namespace for right arm'),

        # ===== Generate nodes dynamically based on mode =====
        OpaqueFunction(function=_launch_setup),
    ])
