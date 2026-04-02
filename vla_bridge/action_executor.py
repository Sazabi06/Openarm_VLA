#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
OpenArm VLA Bridge — Action Executor
Issue #12: VLA model output to robot control command conversion

Converts VLA model action outputs into robot-executable commands.
Supports both delta and absolute action modes.

Reuses logic from:
  - capture_and_execute.py (_make_trajectory, send_to_robot)
  - bimanual_arm_controller.py (clamp_joint_positions, validate)
"""

import numpy as np
from typing import Dict, Optional, Tuple
from enum import Enum


class ActionMode(Enum):
    """How VLA model outputs are interpreted."""
    ABSOLUTE = "absolute"   # Direct joint angles
    DELTA = "delta"         # Delta from current position
    EE_POSE = "ee_pose"     # End-effector pose (requires IK)


class ActionExecutor:
    """
    Converts VLA model outputs into robot commands.
    
    VLA models output actions in different formats:
    - Pi0/Pi0.5: absolute joint positions (14-dim for bimanual)
    - ACT: delta joint velocities
    - RT-2: end-effector pose deltas
    
    This class normalizes all formats and sends them through ArmInterface.
    
    Example:
        arm = ArmInterface()
        executor = ActionExecutor(arm)
        
        # Run inference loop
        action = my_vla_model.predict(observation)
        executor.execute(action, mode=ActionMode.ABSOLUTE)
    """
    
    def __init__(self, arm_interface, 
                 action_mode: ActionMode = ActionMode.ABSOLUTE,
                 max_delta: float = 0.1,
                 execution_duration: float = 0.1):
        """
        Args:
            arm_interface: ArmInterface instance
            action_mode: default interpretation of VLA outputs
            max_delta: maximum per-step delta (rad) for safety
            execution_duration: time to execute each action step (seconds)
        """
        self.arm = arm_interface
        self.action_mode = action_mode
        self.max_delta = max_delta
        self.execution_duration = execution_duration
        
        # Action space normalization parameters
        # VLA models often normalize actions to [-1, 1]
        # These map normalized actions back to joint ranges
        self.action_low = np.array(
            [-3.14, -2.0, -3.14, -2.0, -3.14, -2.0, -3.14])
        self.action_high = np.array(
            [3.14, 2.0, 3.14, 2.0, 3.14, 2.0, 3.14])
    
    def execute(self, action: np.ndarray, 
                mode: Optional[ActionMode] = None) -> Dict[str, bool]:
        """
        Execute a VLA action.
        
        Args:
            action: Raw VLA model output
                - ABSOLUTE: shape (16,) = [left_q(7), right_q(7), left_grip(1), right_grip(1)]
                - DELTA:    shape (16,) = deltas from current position
                - EE_POSE:  shape (14,) = [left_xyz(3), left_quat(4), right_xyz(3), right_quat(4)]
            mode: Override default action mode
        
        Returns:
            dict with 'left_success', 'right_success'
        """
        mode = mode or self.action_mode
        
        if not self.arm.is_safe():
            return {'left_success': False, 'right_success': False,
                    'message': 'E-stop active'}
        
        if mode == ActionMode.ABSOLUTE:
            return self._execute_absolute(action)
        elif mode == ActionMode.DELTA:
            return self._execute_delta(action)
        elif mode == ActionMode.EE_POSE:
            return self._execute_ee_pose(action)
        else:
            raise ValueError(f"Unknown action mode: {mode}")
    
    def _execute_absolute(self, action: np.ndarray) -> Dict:
        """Execute absolute joint position action."""
        left_q = action[0:7]
        right_q = action[7:14]
        left_grip = action[14] if len(action) > 14 else None
        right_grip = action[15] if len(action) > 15 else None
        
        # Safety: limit speed by checking delta from current
        current = self.arm.get_all_state()
        left_delta = np.abs(left_q - current['left_q'])
        right_delta = np.abs(right_q - current['right_q'])
        
        if np.max(left_delta) > self.max_delta * 50:  # 5 rad is clearly wrong
            return {'left_success': False, 'right_success': False,
                    'message': f'Left arm delta too large: {np.max(left_delta):.2f} rad'}
        
        # Execute
        left_ok = self.arm.set_joint_positions('left', left_q, self.execution_duration)
        right_ok = self.arm.set_joint_positions('right', right_q, self.execution_duration)
        
        # Grippers
        if left_grip is not None:
            self.arm.set_gripper('left', float(left_grip))
        if right_grip is not None:
            self.arm.set_gripper('right', float(right_grip))
        
        return {'left_success': left_ok, 'right_success': right_ok}
    
    def _execute_delta(self, action: np.ndarray) -> Dict:
        """Execute delta joint position action."""
        current = self.arm.get_all_state()
        
        left_delta = action[0:7]
        right_delta = action[7:14]
        
        # Clamp deltas for safety
        left_delta = np.clip(left_delta, -self.max_delta, self.max_delta)
        right_delta = np.clip(right_delta, -self.max_delta, self.max_delta)
        
        # Apply
        left_target = current['left_q'] + left_delta
        right_target = current['right_q'] + right_delta
        
        left_ok = self.arm.set_joint_positions('left', left_target, self.execution_duration)
        right_ok = self.arm.set_joint_positions('right', right_target, self.execution_duration)
        
        # Grippers
        if len(action) > 14:
            grip_pos = current['left_gripper'] + action[14]
            self.arm.set_gripper('left', float(grip_pos))
        if len(action) > 15:
            grip_pos = current['right_gripper'] + action[15]
            self.arm.set_gripper('right', float(grip_pos))
        
        return {'left_success': left_ok, 'right_success': right_ok}
    
    def _execute_ee_pose(self, action: np.ndarray) -> Dict:
        """Execute end-effector pose action (requires IK — not yet implemented)."""
        raise NotImplementedError(
            "EE_POSE mode requires IK solver (PyKDL or Pinocchio). "
            "See Issue #10 get_ee_pose() / set_ee_pose() TODO.")
    
    def denormalize_action(self, normalized_action: np.ndarray) -> np.ndarray:
        """
        Convert normalized [-1, 1] action to joint angle range.
        Many VLA models output normalized actions.
        
        Args:
            normalized_action: shape (14,) or (16,) with values in [-1, 1]
        
        Returns:
            Denormalized action in radians
        """
        result = normalized_action.copy()
        
        for arm_offset in [0, 7]:  # Left and right
            q_norm = result[arm_offset:arm_offset + 7]
            # Map [-1, 1] -> [action_low, action_high]
            result[arm_offset:arm_offset + 7] = (
                (q_norm + 1.0) / 2.0 * (self.action_high - self.action_low) 
                + self.action_low)
        
        # Gripper: map [-1, 1] -> [0.0, 0.044]
        if len(result) > 14:
            result[14] = (result[14] + 1.0) / 2.0 * 0.044
        if len(result) > 15:
            result[15] = (result[15] + 1.0) / 2.0 * 0.044
        
        return result
