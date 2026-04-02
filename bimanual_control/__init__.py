#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Bimanual Arm Control Package

This package provides position control features for bimanual arms, including:
- Safe GUI interface
- RViz simulation validation
- Real robot arm control
- Complete safety mechanism
"""

__version__ = '1.0.0'
__author__ = 'ROS2 Control Expert'

from .bimanual_arm_controller import BimanualArmController, ArmMode, JointLimits, SafetyConfig

__all__ = [
    'BimanualArmController',
    'ArmMode', 
    'JointLimits',
    'SafetyConfig',
]
