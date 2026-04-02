#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Bimanual Arm Control GUI

Features:
- Intuitive joint angle input interface
- Independent left/right arm control
- RViz preview and real execution safety workflow
- Emergency stop and status monitoring

Author: Weibo G
Date: 2026
"""

import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext
import numpy as np
import threading
import sys
import time
from typing import List, Optional

# ROS2 is optional — GUI can run standalone for testing
try:
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import Float64MultiArray, Bool
    from std_srvs.srv import SetBool, Trigger
    from sensor_msgs.msg import JointState
    HAS_ROS2 = True
except ImportError:
    HAS_ROS2 = False
    print("[WARN] rclpy not available — running in GUI-only mode (no ROS2 communication)")


class ArmControlGUI:
    """
    Bimanual Arm Control GUI
    
    Layout:
    - Top: Mode display and emergency stop
    - Middle: Left/right arm joint sliders
    - Bottom: Preview/execute buttons and status log
    """
    
    # Joint names and ranges
    JOINT_NAMES = [
        "Joint 1 (Base)",
        "Joint 2 (Shoulder)", 
        "Joint 3 (Upper Arm)",
        "Joint 4 (Elbow)",
        "Joint 5 (Forearm)",
        "Joint 6 (Wrist 1)",
        "Joint 7 (Wrist 2)"
    ]
    
    # Default joint limits (rad)
    JOINT_LIMITS = [
        (-3.14, 3.14),   # J1
        (-2.0, 2.0),     # J2
        (-3.14, 3.14),   # J3
        (-2.0, 2.0),     # J4
        (-3.14, 3.14),   # J5
        (-2.0, 2.0),     # J6
        (-3.14, 3.14),   # J7
    ]
    
    # Gripper limits (m)
    GRIPPER_LIMITS = (0.0, 0.044)
    
    def __init__(self, root: tk.Tk):
        self.root = root
        self.root.title("Bimanual Arm Control System")
        self.root.geometry("1200x900")
        self.root.minsize(1000, 800)
        
        # Setup styles
        self._setup_styles()
        
        # ROS2 node
        self.ros_node: Optional[Node] = None
        self.ros_thread: Optional[threading.Thread] = None
        
        # Publishers and subscribers
        self.command_pub = None
        self.mode_sub = None
        self.status_sub = None
        
        # Current mode
        self.is_real_mode = False
        self.emergency_stop = False
        
        # Target position storage
        self.left_positions = [0.0] * 7
        self.right_positions = [0.0] * 7
        self.left_gripper = 0.0
        self.right_gripper = 0.0
        
        # Slider references
        self.left_sliders = []
        self.right_sliders = []
        self.left_labels = []
        self.right_labels = []
        
        # Create widgets
        self._create_widgets()
        
        # Initialize ROS2
        self._init_ros()
        
        # Start status update
        self._start_status_update()
    
    def _setup_styles(self):
        """Setup GUI styles"""
        self.style = ttk.Style()
        self.style.configure('Header.TLabel', font=('Arial', 14, 'bold'))
        self.style.configure('Joint.TLabel', font=('Arial', 10))
        self.style.configure('Value.TLabel', font=('Arial', 10, 'bold'))
        self.style.configure('Mode.TLabel', font=('Arial', 12, 'bold'))
        self.style.configure('Emergency.TButton', font=('Arial', 12, 'bold'))
        self.style.configure('Action.TButton', font=('Arial', 11, 'bold'))
    
    def _create_widgets(self):
        """Create GUI widgets"""
        # Main frame
        main_frame = ttk.Frame(self.root, padding="10")
        main_frame.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        # Configure grid weights
        self.root.columnconfigure(0, weight=1)
        self.root.rowconfigure(0, weight=1)
        main_frame.columnconfigure(0, weight=1)
        main_frame.columnconfigure(1, weight=1)
        main_frame.rowconfigure(2, weight=1)
        
        # ===== Top status bar =====
        self._create_status_bar(main_frame)
        
        # ===== Joint control area =====
        self._create_joint_controls(main_frame)
        
        # ===== Bottom control area =====
        self._create_bottom_controls(main_frame)
    
    def _create_status_bar(self, parent):
        """Create top status bar"""
        status_frame = ttk.LabelFrame(parent, text="System Status", padding="10")
        status_frame.grid(row=0, column=0, columnspan=2, sticky=(tk.W, tk.E), pady=5)
        status_frame.columnconfigure(1, weight=1)
        
        # Mode display
        ttk.Label(status_frame, text="Current Mode:", style='Header.TLabel').grid(
            row=0, column=0, sticky=tk.W, padx=5)
        
        self.mode_label = ttk.Label(
            status_frame, text="[SIM] RViz Simulation", 
            style='Mode.TLabel', foreground='blue'
        )
        self.mode_label.grid(row=0, column=1, sticky=tk.W, padx=5)
        
        # Safety status
        ttk.Label(status_frame, text="Safety Status:", style='Header.TLabel').grid(
            row=0, column=2, sticky=tk.W, padx=5)
        
        self.safety_label = ttk.Label(
            status_frame, text="OK", 
            style='Mode.TLabel', foreground='green'
        )
        self.safety_label.grid(row=0, column=3, sticky=tk.W, padx=5)
        
        # Emergency stop button
        self.emergency_btn = tk.Button(
            status_frame, text="[!] EMERGENCY STOP", 
            bg='red', fg='white', font=('Arial', 12, 'bold'),
            command=self._emergency_stop,
            width=15, height=1
        )
        self.emergency_btn.grid(row=0, column=4, padx=20)
        
        # Reset button
        self.reset_btn = tk.Button(
            status_frame, text="Reset E-Stop", 
            bg='green', fg='white', font=('Arial', 12, 'bold'),
            command=self._reset_emergency,
            width=15, height=1,
            state=tk.DISABLED
        )
        self.reset_btn.grid(row=0, column=5, padx=5)
    
    def _create_joint_controls(self, parent):
        """Create joint control area"""
        # Left arm frame
        left_frame = ttk.LabelFrame(parent, text="Left Arm Control", padding="10")
        left_frame.grid(row=1, column=0, sticky=(tk.W, tk.E, tk.N, tk.S), padx=5, pady=5)
        left_frame.columnconfigure(1, weight=1)
        
        # Right arm frame
        right_frame = ttk.LabelFrame(parent, text="Right Arm Control", padding="10")
        right_frame.grid(row=1, column=1, sticky=(tk.W, tk.E, tk.N, tk.S), padx=5, pady=5)
        right_frame.columnconfigure(1, weight=1)
        
        # Create joint sliders
        self._create_arm_sliders(left_frame, 'left')
        self._create_arm_sliders(right_frame, 'right')
    
    def _create_arm_sliders(self, parent, side: str):
        """Create single arm joint sliders"""
        sliders = []
        labels = []
        
        for i, (name, (min_val, max_val)) in enumerate(zip(self.JOINT_NAMES, self.JOINT_LIMITS)):
            # Joint label
            label = ttk.Label(parent, text=f"{name}:", style='Joint.TLabel')
            label.grid(row=i, column=0, sticky=tk.W, pady=3)
            
            # Value label
            value_label = ttk.Label(parent, text="0.00 rad", style='Value.TLabel', width=12)
            value_label.grid(row=i, column=2, sticky=tk.E, padx=5)
            labels.append(value_label)
            
            # Slider
            slider = ttk.Scale(
                parent, from_=min_val, to=max_val, orient=tk.HORIZONTAL,
                length=300
            )
            slider.set(0.0)
            slider.grid(row=i, column=1, sticky=(tk.W, tk.E), padx=5, pady=3)
            
            # Bind update events
            slider.bind('<Motion>', lambda e, idx=i, s=side: self._on_slider_change(idx, s))
            slider.bind('<ButtonRelease-1>', lambda e, idx=i, s=side: self._on_slider_release(idx, s))
            
            sliders.append(slider)
        
        # Gripper control
        gripper_row = len(self.JOINT_NAMES)
        ttk.Label(parent, text="Gripper:", style='Joint.TLabel').grid(
            row=gripper_row, column=0, sticky=tk.W, pady=5)
        
        gripper_label = ttk.Label(parent, text="0.000 m", style='Value.TLabel', width=12)
        gripper_label.grid(row=gripper_row, column=2, sticky=tk.E, padx=5)
        
        gripper_slider = ttk.Scale(
            parent, from_=self.GRIPPER_LIMITS[0], to=self.GRIPPER_LIMITS[1],
            orient=tk.HORIZONTAL, length=300
        )
        gripper_slider.set(0.0)
        gripper_slider.grid(row=gripper_row, column=1, sticky=(tk.W, tk.E), padx=5, pady=5)
        gripper_slider.bind('<Motion>', lambda e, s=side: self._on_gripper_change(s))
        
        # Quick preset buttons
        preset_frame = ttk.Frame(parent)
        preset_frame.grid(row=gripper_row+1, column=0, columnspan=3, pady=10)
        
        ttk.Button(preset_frame, text="Zero", 
                   command=lambda s=side: self._set_preset('zero', s)).pack(side=tk.LEFT, padx=2)
        ttk.Button(preset_frame, text="Home", 
                   command=lambda s=side: self._set_preset('home', s)).pack(side=tk.LEFT, padx=2)
        ttk.Button(preset_frame, text="Extend", 
                   command=lambda s=side: self._set_preset('extend', s)).pack(side=tk.LEFT, padx=2)
        
        if side == 'left':
            self.left_sliders = sliders
            self.left_labels = labels
            self.left_gripper_slider = gripper_slider
            self.left_gripper_label = gripper_label
        else:
            self.right_sliders = sliders
            self.right_labels = labels
            self.right_gripper_slider = gripper_slider
            self.right_gripper_label = gripper_label
    
    def _create_bottom_controls(self, parent):
        """Create bottom control area"""
        bottom_frame = ttk.Frame(parent)
        bottom_frame.grid(row=2, column=0, columnspan=2, sticky=(tk.W, tk.E, tk.N, tk.S), pady=5)
        bottom_frame.columnconfigure(0, weight=1)
        bottom_frame.rowconfigure(1, weight=1)
        
        # Control button area
        btn_frame = ttk.LabelFrame(bottom_frame, text="Actions", padding="10")
        btn_frame.grid(row=0, column=0, sticky=(tk.W, tk.E), pady=5)
        
        # Preview button
        self.preview_btn = tk.Button(
            btn_frame, text="Preview in RViz", 
            bg='lightblue', fg='black', font=('Arial', 12, 'bold'),
            command=self._preview_in_rviz,
            width=20, height=2
        )
        self.preview_btn.pack(side=tk.LEFT, padx=10)
        
        # Execute button
        self.execute_btn = tk.Button(
            btn_frame, text="Execute on Robot", 
            bg='orange', fg='black', font=('Arial', 12, 'bold'),
            command=self._execute_on_robot,
            width=20, height=2
        )
        self.execute_btn.pack(side=tk.LEFT, padx=10)
        
        # Sync arms button
        self.sync_btn = tk.Button(
            btn_frame, text="Sync Arms", 
            bg='lightgray', fg='black', font=('Arial', 11),
            command=self._sync_arms,
            width=15, height=2
        )
        self.sync_btn.pack(side=tk.LEFT, padx=10)
        
        # Log area
        log_frame = ttk.LabelFrame(bottom_frame, text="Status Log", padding="5")
        log_frame.grid(row=1, column=0, sticky=(tk.W, tk.E, tk.N, tk.S), pady=5)
        log_frame.columnconfigure(0, weight=1)
        log_frame.rowconfigure(0, weight=1)
        
        self.log_text = scrolledtext.ScrolledText(
            log_frame, wrap=tk.WORD, width=80, height=10,
            font=('Consolas', 9)
        )
        self.log_text.grid(row=0, column=0, sticky=(tk.W, tk.E, tk.N, tk.S))
        
        # Clear log button
        ttk.Button(log_frame, text="Clear Log", command=self._clear_log).grid(
            row=1, column=0, sticky=tk.E, pady=2)
        
        # Initial log
        self._log("System started - Bimanual Arm Control GUI")
        self._log("Current mode: RViz Simulation (safe preview mode)")
        self._log("Tip: Preview in RViz first before executing on the real robot")
    
    def _init_ros(self):
        """Initialize ROS2 node"""
        if not HAS_ROS2:
            self._log("ROS2 unavailable - GUI-only mode (no robot communication)", level='WARN')
            return
        
        try:
            rclpy.init(args=None)
            self.ros_node = Node('arm_control_gui')
            
            # Create publishers
            self.command_pub = self.ros_node.create_publisher(
                Float64MultiArray, '/gui_joint_command', 10)
            
            # Create subscribers
            self.mode_sub = self.ros_node.create_subscription(
                Bool, '/real_mode_enabled', self._mode_callback, 10)
            self.status_sub = self.ros_node.create_subscription(
                JointState, '/left_arm_target', self._target_callback, 10)
            
            # Create service clients
            self.emergency_client = self.ros_node.create_client(SetBool, '/emergency_stop')
            self.mode_client = self.ros_node.create_client(SetBool, '/switch_mode')
            self.status_client = self.ros_node.create_client(Trigger, '/get_status')
            
            # Start ROS2 spin thread
            self.ros_thread = threading.Thread(target=self._ros_spin, daemon=True)
            self.ros_thread.start()
            
            self._log("ROS2 node initialized successfully")
        except Exception as e:
            self._log(f"ROS2 initialization failed: {e}", level='ERROR')
            self.ros_node = None
    
    def _ros_spin(self):
        """ROS2 spin loop"""
        if not HAS_ROS2 or self.ros_node is None:
            return
        try:
            while rclpy.ok():
                rclpy.spin_once(self.ros_node, timeout_sec=0.1)
        except Exception as e:
            print(f"ROS spin error: {e}")
    
    def _start_status_update(self):
        """Start status update timer"""
        self._update_status()
    
    def _update_status(self):
        """Update status display"""
        # Periodically call itself
        self.root.after(500, self._update_status)
    
    def _on_slider_change(self, joint_idx: int, side: str):
        """Slider value change callback"""
        if side == 'left':
            value = self.left_sliders[joint_idx].get()
            self.left_labels[joint_idx].config(text=f"{value:.2f} rad")
            self.left_positions[joint_idx] = value
        else:
            value = self.right_sliders[joint_idx].get()
            self.right_labels[joint_idx].config(text=f"{value:.2f} rad")
            self.right_positions[joint_idx] = value
    
    def _on_slider_release(self, joint_idx: int, side: str):
        """Slider release callback - trigger preview"""
        # Can add live preview here
        pass
    
    def _on_gripper_change(self, side: str):
        """Gripper slider change callback"""
        if side == 'left':
            value = self.left_gripper_slider.get()
            self.left_gripper_label.config(text=f"{value:.3f} m")
            self.left_gripper = value
        else:
            value = self.right_gripper_slider.get()
            self.right_gripper_label.config(text=f"{value:.3f} m")
            self.right_gripper = value
    
    def _set_preset(self, preset: str, side: str):
        """Set preset position"""
        presets = {
            'zero': [0.0] * 7,
            'home': [0.0, 0.5, 0.0, -1.0, 0.0, 0.5, 0.0],
            'extend': [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        }
        
        positions = presets.get(preset, [0.0] * 7)
        
        if side == 'left':
            sliders = self.left_sliders
            labels = self.left_labels
            self.left_positions = positions.copy()
        else:
            sliders = self.right_sliders
            labels = self.right_labels
            self.right_positions = positions.copy()
        
        for i, (slider, label, pos) in enumerate(zip(sliders, labels, positions)):
            slider.set(pos)
            label.config(text=f"{pos:.2f} rad")
        
        self._log(f"{side.capitalize()} arm set to {preset} position: {positions}")
    
    def _sync_arms(self):
        """Sync left/right arm positions"""
        # Copy right arm position to left arm
        for i, (slider, label, pos) in enumerate(
            zip(self.left_sliders, self.left_labels, self.right_positions)):
            slider.set(pos)
            label.config(text=f"{pos:.2f} rad")
            self.left_positions[i] = pos
        
        # Sync gripper
        self.left_gripper_slider.set(self.right_gripper)
        self.left_gripper_label.config(text=f"{self.right_gripper:.3f} m")
        self.left_gripper = self.right_gripper
        
        self._log("Left arm synchronized to right arm position")
    
    def _preview_in_rviz(self):
        """Preview in RViz"""
        if self.emergency_stop:
            messagebox.showwarning("Warning", "Emergency stop is active! Please reset first.")
            return
        
        # Build command message
        msg = Float64MultiArray()
        msg.data = (
            self.left_positions + 
            self.right_positions + 
            [self.left_gripper, self.right_gripper]
        )
        
        # Publish command
        if self.command_pub:
            self.command_pub.publish(msg)
        else:
            self._log("ROS2 not connected, cannot send command", level='WARN')
            return
        
        self._log(f"Preview command sent - Left: {[f'{p:.2f}' for p in self.left_positions]}, "
                  f"Right: {[f'{p:.2f}' for p in self.right_positions]}")
        self._log("Please verify the target position in RViz")
    
    def _execute_on_robot(self):
        """Execute on real robot"""
        if self.emergency_stop:
            messagebox.showwarning("Warning", "Emergency stop is active! Please reset first.")
            return
        
        # Safety confirmation
        if not self._safety_confirmation():
            return
        
        # Switch to real mode
        self._switch_mode(True)
        
        # Send command
        msg = Float64MultiArray()
        msg.data = (
            self.left_positions + 
            self.right_positions + 
            [self.left_gripper, self.right_gripper]
        )
        if self.command_pub:
            self.command_pub.publish(msg)
        else:
            self._log("ROS2 not connected, cannot send command", level='WARN')
            return
        
        self._log("=" * 50)
        self._log("[WARNING] Command sent to real robot!")
        self._log(f"Left arm: {[f'{p:.3f}' for p in self.left_positions]} rad")
        self._log(f"Right arm: {[f'{p:.3f}' for p in self.right_positions]} rad")
        self._log(f"Left gripper: {self.left_gripper:.3f} m, Right gripper: {self.right_gripper:.3f} m")
        self._log("=" * 50)
    
    def _safety_confirmation(self) -> bool:
        """Safety confirmation dialog"""
        # Build confirmation message
        msg = "[WARNING] About to execute on real robot!\n\n"
        msg += "Please confirm the following:\n"
        msg += f"Left arm: {[f'{p:.2f}' for p in self.left_positions]}\n"
        msg += f"Right arm: {[f'{p:.2f}' for p in self.right_positions]}\n"
        msg += f"Left gripper: {self.left_gripper:.3f}m, Right gripper: {self.right_gripper:.3f}m\n\n"
        msg += "Have you previewed in RViz and confirmed the position is correct?"
        
        result = messagebox.askyesno(
            "Safety Confirmation", 
            msg,
            icon='warning'
        )
        
        if result:
            # Secondary confirmation
            result2 = messagebox.askyesno(
                "Final Confirmation",
                "Please confirm again:\n"
                "Is the robot workspace clear of obstacles?\n"
                "Has all personnel moved away from the robot?",
                icon='warning'
            )
            return result2
        
        return False
    
    def _switch_mode(self, real_mode: bool):
        """Switch operation mode"""
        if self.mode_client and self.mode_client.wait_for_service(timeout_sec=1.0):
            req = SetBool.Request()
            req.data = real_mode
            future = self.mode_client.call_async(req)
            self._log(f"Switching to {'real' if real_mode else 'simulation'} mode...")
    
    def _emergency_stop(self):
        """Emergency stop"""
        self.emergency_stop = True
        self.safety_label.config(text="[!] STOPPED", foreground='red')
        self.emergency_btn.config(state=tk.DISABLED)
        self.reset_btn.config(state=tk.NORMAL)
        
        # Send emergency stop command
        if self.emergency_client and self.emergency_client.wait_for_service(timeout_sec=1.0):
            req = SetBool.Request()
            req.data = True
            self.emergency_client.call_async(req)
        
        self._log("[!] Emergency stop activated!")
        messagebox.showwarning("Emergency Stop", "Emergency stop activated! Robot will halt.")
    
    def _reset_emergency(self):
        """Reset emergency stop"""
        if messagebox.askyesno("Reset E-Stop", "Are you sure you want to reset the emergency stop?"):
            self.emergency_stop = False
            self.safety_label.config(text="OK", foreground='green')
            self.emergency_btn.config(state=tk.NORMAL)
            self.reset_btn.config(state=tk.DISABLED)
            
            # Send reset command
            if self.emergency_client and self.emergency_client.wait_for_service(timeout_sec=1.0):
                req = SetBool.Request()
                req.data = False
                self.emergency_client.call_async(req)
            
            self._log("Emergency stop reset")
    
    def _mode_callback(self, msg: Bool):
        """Mode status callback"""
        self.is_real_mode = msg.data
        if self.is_real_mode:
            self.mode_label.config(text="[REAL] Real Robot Mode", foreground='red')
        else:
            self.mode_label.config(text="[SIM] RViz Simulation", foreground='blue')
    
    def _target_callback(self, msg: JointState):
        """Target position callback"""
        pass  # Can update display here
    
    def _log(self, message: str, level: str = 'INFO'):
        """Add log entry"""
        timestamp = time.strftime('%H:%M:%S')
        log_entry = f"[{timestamp}] {level}: {message}\n"
        
        self.log_text.insert(tk.END, log_entry)
        self.log_text.see(tk.END)
        
        # Also print to console
        print(log_entry.strip())
    
    def _clear_log(self):
        """Clear log"""
        self.log_text.delete(1.0, tk.END)
        self._log("Log cleared")
    
    def on_closing(self):
        """Window close callback"""
        if messagebox.askokcancel("Exit", "Are you sure you want to exit?"):
            self._log("Shutting down...")
            
            # Shutdown ROS2
            if HAS_ROS2:
                if self.ros_node:
                    self.ros_node.destroy_node()
                try:
                    if rclpy.ok():
                        rclpy.shutdown()
                except Exception:
                    pass
            
            self.root.destroy()


def main():
    """Main function"""
    root = tk.Tk()
    app = ArmControlGUI(root)
    
    # Set close callback
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    
    # Run main loop
    root.mainloop()


if __name__ == '__main__':
    main()
