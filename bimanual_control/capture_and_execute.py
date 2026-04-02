#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Capture & Execute — Preview then execute on real robot

Sends FollowJointTrajectory action goals directly to OpenArm ros2_control controllers,
equivalent to: ros2 action send_goal /left_joint_trajectory_controller/follow_joint_trajectory ...

Workflow:
  1. Drag sliders in joint_state_publisher_gui to set target pose
  2. Verify the pose looks correct in RViz
  3. Press Enter in this terminal to capture the current pose
  4. Confirm to send FollowJointTrajectory to the real robot

Prerequisite: Start OpenArm hardware first:
  ros2 launch openarm_bringup openarm.bimanual.launch.py

Usage:
  ros2 run bimanual_control capture_and_execute
"""

import sys
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from control_msgs.action import FollowJointTrajectory, GripperCommand
from builtin_interfaces.msg import Duration as DurationMsg
import threading
import time


# OpenArm v10 bimanual joint names (from openarm_v10_bimanual_controllers.yaml)
LEFT_ARM_JOINTS = [
    'openarm_left_joint1', 'openarm_left_joint2', 'openarm_left_joint3',
    'openarm_left_joint4', 'openarm_left_joint5', 'openarm_left_joint6',
    'openarm_left_joint7',
]
RIGHT_ARM_JOINTS = [
    'openarm_right_joint1', 'openarm_right_joint2', 'openarm_right_joint3',
    'openarm_right_joint4', 'openarm_right_joint5', 'openarm_right_joint6',
    'openarm_right_joint7',
]
LEFT_GRIPPER_JOINTS = ['openarm_left_finger_joint1']
RIGHT_GRIPPER_JOINTS = ['openarm_right_finger_joint1']

# Official OpenArm action server names (from openarm_v10_bimanual_controllers.yaml)
LEFT_ACTION = '/left_joint_trajectory_controller/follow_joint_trajectory'
RIGHT_ACTION = '/right_joint_trajectory_controller/follow_joint_trajectory'
LEFT_GRIPPER_ACTION = '/left_gripper_controller/gripper_command'
RIGHT_GRIPPER_ACTION = '/right_gripper_controller/gripper_command'


class CaptureAndExecute(Node):
    def __init__(self):
        super().__init__('capture_and_execute')

        # --- joint state storage ---
        # preview_joint_states = from JSP GUI sliders (remapped in real mode)
        # joint_states         = fallback for simulation mode
        self.preview_states = {}
        self.fallback_states = {}
        self.state_lock = threading.Lock()
        self.received_preview = False
        self.received_fallback = False

        # Subscribe to both topics — use preview if available, else fallback
        self.preview_sub = self.create_subscription(
            JointState, '/preview_joint_states',
            self._preview_callback, 10)
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states',
            self._joint_state_callback, 10)

        # --- action clients (direct to OpenArm ros2_control) ---
        self.left_action = ActionClient(
            self, FollowJointTrajectory, LEFT_ACTION)
        self.right_action = ActionClient(
            self, FollowJointTrajectory, RIGHT_ACTION)
        self.left_gripper_action = ActionClient(
            self, GripperCommand, LEFT_GRIPPER_ACTION)
        self.right_gripper_action = ActionClient(
            self, GripperCommand, RIGHT_GRIPPER_ACTION)

        self.get_logger().info('Capture & Execute node started')
        self.get_logger().info(
            'Listening on /preview_joint_states (real mode) '
            'and /joint_states (simulation fallback)')

    # ------------------------------------------------------------------ #
    def _preview_callback(self, msg: JointState):
        with self.state_lock:
            for name, pos in zip(msg.name, msg.position):
                self.preview_states[name] = pos
            self.received_preview = True

    def _joint_state_callback(self, msg: JointState):
        with self.state_lock:
            for name, pos in zip(msg.name, msg.position):
                self.fallback_states[name] = pos
            self.received_fallback = True

    def capture_current_pose(self):
        """Return (left_pos, right_pos, left_grip, right_grip) or Nones.
        Prefers /preview_joint_states (slider values) over /joint_states."""
        with self.state_lock:
            if not self.received_preview and not self.received_fallback:
                return None, None, None, None
            # Use preview (slider values) if available; fallback to /joint_states
            states = self.preview_states if self.received_preview else self.fallback_states
            left_pos = [states.get(j, 0.0) for j in LEFT_ARM_JOINTS]
            right_pos = [states.get(j, 0.0) for j in RIGHT_ARM_JOINTS]
            left_grip = states.get(LEFT_GRIPPER_JOINTS[0], 0.0)
            right_grip = states.get(RIGHT_GRIPPER_JOINTS[0], 0.0)
            return left_pos, right_pos, left_grip, right_grip

    @property
    def received_states(self):
        return self.received_preview or self.received_fallback

    # ------------------------------------------------------------------ #
    def send_to_robot(self, left_pos, right_pos, duration_sec=3.0,
                      left_grip=None, right_grip=None):
        """
        Send FollowJointTrajectory goals to both arms and
        GripperCommand goals to both grippers.
        """
        # Build trajectories
        left_traj = self._make_trajectory(LEFT_ARM_JOINTS, left_pos, duration_sec)
        right_traj = self._make_trajectory(RIGHT_ARM_JOINTS, right_pos, duration_sec)

        # Check action servers are available
        self.get_logger().info('Waiting for action servers...')
        left_ok = self.left_action.wait_for_server(timeout_sec=5.0)
        right_ok = self.right_action.wait_for_server(timeout_sec=5.0)
        left_grip_ok = self.left_gripper_action.wait_for_server(timeout_sec=5.0)
        right_grip_ok = self.right_gripper_action.wait_for_server(timeout_sec=5.0)

        if not left_ok:
            self.get_logger().error(
                f'Left action server NOT found: {LEFT_ACTION}\n'
                'Is OpenArm bringup running?  '
                'ros2 launch openarm_bringup openarm.bimanual.launch.py')
            return False
        if not right_ok:
            self.get_logger().error(
                f'Right action server NOT found: {RIGHT_ACTION}\n'
                'Is OpenArm bringup running?  '
                'ros2 launch openarm_bringup openarm.bimanual.launch.py')
            return False
        if not left_grip_ok:
            self.get_logger().warn(
                f'Left gripper action server NOT found: {LEFT_GRIPPER_ACTION}')
        if not right_grip_ok:
            self.get_logger().warn(
                f'Right gripper action server NOT found: {RIGHT_GRIPPER_ACTION}')

        # Send goals
        left_goal = FollowJointTrajectory.Goal()
        left_goal.trajectory = left_traj

        right_goal = FollowJointTrajectory.Goal()
        right_goal.trajectory = right_traj

        self.get_logger().info(
            f'Sending trajectories (duration={duration_sec}s) ...')

        left_future = self.left_action.send_goal_async(
            left_goal, feedback_callback=self._feedback_cb)
        right_future = self.right_action.send_goal_async(
            right_goal, feedback_callback=self._feedback_cb)

        # Wait for goal acceptance
        rclpy.spin_until_future_complete(self, left_future, timeout_sec=10.0)
        rclpy.spin_until_future_complete(self, right_future, timeout_sec=10.0)

        left_handle = left_future.result()
        right_handle = right_future.result()

        if left_handle is None or not left_handle.accepted:
            self.get_logger().error('Left arm goal REJECTED!')
            return False
        if right_handle is None or not right_handle.accepted:
            self.get_logger().error('Right arm goal REJECTED!')
            return False

        self.get_logger().info('Goals accepted — robot is moving...')

        # --- Send gripper commands (non-blocking, fire after arms) ---
        grip_futures = []
        if left_grip is not None and left_grip_ok:
            lg = GripperCommand.Goal()
            lg.command.position = max(0.0, min(0.044, left_grip))
            lg.command.max_effort = 10.0
            self.get_logger().info(
                f'Sending left gripper: {lg.command.position:.4f} m')
            grip_futures.append(
                self.left_gripper_action.send_goal_async(lg))
        if right_grip is not None and right_grip_ok:
            rg = GripperCommand.Goal()
            rg.command.position = max(0.0, min(0.044, right_grip))
            rg.command.max_effort = 10.0
            self.get_logger().info(
                f'Sending right gripper: {rg.command.position:.4f} m')
            grip_futures.append(
                self.right_gripper_action.send_goal_async(rg))

        # Wait for gripper goal acceptance
        for gf in grip_futures:
            rclpy.spin_until_future_complete(self, gf, timeout_sec=5.0)
            gh = gf.result()
            if gh is None or not gh.accepted:
                self.get_logger().warn('A gripper goal was rejected')

        # Wait for arm results
        left_result_future = left_handle.get_result_async()
        right_result_future = right_handle.get_result_async()

        rclpy.spin_until_future_complete(
            self, left_result_future, timeout_sec=duration_sec + 10.0)
        rclpy.spin_until_future_complete(
            self, right_result_future, timeout_sec=duration_sec + 10.0)

        left_result = left_result_future.result()
        right_result = right_result_future.result()

        left_ok = (left_result is not None
                   and left_result.result.error_code == 0)
        right_ok = (right_result is not None
                    and right_result.result.error_code == 0)

        if left_ok and right_ok:
            self.get_logger().info('Both arms reached target!')
        else:
            self.get_logger().warn(
                f'Left: {"OK" if left_ok else "FAILED"}, '
                f'Right: {"OK" if right_ok else "FAILED"}')

        return left_ok and right_ok

    # ------------------------------------------------------------------ #
    @staticmethod
    def _make_trajectory(joint_names, positions, duration_sec):
        """Build a JointTrajectory message (single waypoint)."""
        traj = JointTrajectory()
        traj.joint_names = list(joint_names)

        pt = JointTrajectoryPoint()
        pt.positions = list(positions)
        pt.velocities = [0.0] * len(positions)
        pt.accelerations = [0.0] * len(positions)
        pt.time_from_start = DurationMsg(
            sec=int(duration_sec),
            nanosec=int((duration_sec % 1) * 1e9))

        traj.points.append(pt)
        return traj

    def _feedback_cb(self, feedback_msg):
        pass  # could log progress here


# ====================================================================== #
def rad_to_deg(rad):
    return rad * 180.0 / math.pi


def print_pose(left_pos, right_pos, left_grip, right_grip):
    print()
    print('=' * 60)
    print('  CAPTURED TARGET POSE')
    print('=' * 60)
    print()
    print('  Left Arm:')
    for i, pos in enumerate(left_pos):
        print(f'    Joint {i+1}: {pos:+.4f} rad  ({rad_to_deg(pos):+.1f}\u00b0)')
    print(f'    Gripper: {left_grip:.4f} m')
    print()
    print('  Right Arm:')
    for i, pos in enumerate(right_pos):
        print(f'    Joint {i+1}: {pos:+.4f} rad  ({rad_to_deg(pos):+.1f}\u00b0)')
    print(f'    Gripper: {right_grip:.4f} m')
    print()
    print('=' * 60)


def main(args=None):
    rclpy.init(args=args)
    node = CaptureAndExecute()

    # Spin in background so callbacks work
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print()
    print('\u2554' + '\u2550' * 58 + '\u2557')
    print('\u2551       Capture & Execute - Preview then send to robot     \u2551')
    print('\u2560' + '\u2550' * 58 + '\u2563')
    print('\u2551                                                          \u2551')
    print('\u2551  1. Drag joint_state_publisher_gui sliders to pose       \u2551')
    print('\u2551  2. Verify target pose in RViz                           \u2551')
    print('\u2551  3. Press Enter to capture current pose                  \u2551')
    print('\u2551  4. Enter y to execute / n to cancel                     \u2551')
    print('\u2551  5. Enter q to quit                                      \u2551')
    print('\u2551                                                          \u2551')
    print('\u2551  Action servers:                                         \u2551')
    print('\u2551    /left_joint_trajectory_controller/follow_joint_...    \u2551')
    print('\u2551    /right_joint_trajectory_controller/follow_joint_...   \u2551')
    print('\u2551    /left_gripper_controller/gripper_command              \u2551')
    print('\u2551    /right_gripper_controller/gripper_command             \u2551')
    print('\u2551                                                          \u2551')
    print('\u255a' + '\u2550' * 58 + '\u255d')
    print()

    # Wait for joint states from slider GUI
    print('Waiting for slider data (/preview_joint_states or /joint_states)...')
    for _ in range(50):
        if node.received_states:
            break
        time.sleep(0.1)

    if not node.received_states:
        print('ERROR: No joint states received! '
              'Is joint_state_publisher_gui running?\n'
              '  ros2 launch bimanual_control bimanual_control.launch.py mode:=real')
        node.destroy_node()
        rclpy.shutdown()
        return

    with node.state_lock:
        source = '/preview_joint_states' if node.received_preview else '/joint_states'
    print(f'Connected! Reading slider values from {source}\n')

    try:
        while rclpy.ok():
            user_input = input(
                '>> Press Enter to capture current pose '
                '(q to quit): ').strip()

            if user_input.lower() == 'q':
                print('Exiting...')
                break

            # Capture current slider positions
            left_pos, right_pos, left_grip, right_grip = \
                node.capture_current_pose()

            if left_pos is None:
                print('No joint states available yet.')
                continue

            # Display captured pose
            print_pose(left_pos, right_pos, left_grip, right_grip)

            # Ask for duration
            dur_input = input(
                '>> Trajectory duration in seconds [3.0]: ').strip()
            try:
                duration = float(dur_input) if dur_input else 3.0
            except ValueError:
                duration = 3.0

            # Confirm
            confirm = input(
                '>> Execute this pose on REAL robot? (y/n): ').strip().lower()

            if confirm == 'y':
                print()
                confirm2 = input(
                    '>> \u26a0\ufe0f  FINAL CONFIRMATION \u2014 The robot arms WILL move! '
                    'Is the area clear? (yes/no): ').strip().lower()
                if confirm2 == 'yes':
                    ok = node.send_to_robot(
                        left_pos, right_pos, duration,
                        left_grip=left_grip, right_grip=right_grip)
                    if ok:
                        print('\u2713 Both arms reached target!\n')
                    else:
                        print('! Execution had errors. Check logs.\n')
                else:
                    print('Cancelled.\n')
            else:
                print('Cancelled. Adjust sliders and try again.\n')

    except (KeyboardInterrupt, EOFError):
        print('\nShutting down...')

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
