from setuptools import setup, find_packages
import os
from glob import glob

package_name = 'openarm_vla_control'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Launch files
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')),
        # Config files
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
        (os.path.join('share', package_name, 'config', 'arm', 'v10'),
            glob('config/arm/v10/*.yaml')),
        # URDF files
        (os.path.join('share', package_name, 'urdf'),
            glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'urdf', 'ee'),
            glob('urdf/ee/*.xacro')),
        # RViz configs
        (os.path.join('share', package_name, 'rviz'),
            glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Weibo G',
    maintainer_email='',
    description='OpenArm VLA Control — Bimanual arm control + vision + VLA bridge',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # --- Bimanual Control ---
            'bimanual_arm_controller = bimanual_control.bimanual_arm_controller:main',
            'arm_control_gui = bimanual_control.arm_control_gui:main',
            'capture_and_execute = bimanual_control.capture_and_execute:main',
            'test_controller = bimanual_control.test_controller:main',
            # --- Vision ---
            'object_detector = vision.object_detector:main',
            'hand_eye_calibration = vision.hand_eye_calibration:main',
            'grasp_planner = vision.grasp_planner:main',
            'pick_place_demo = vision.pick_place_demo:main',
            'test_calibration = vision.test_calibration:main',
            'pick_place_integrated = vision.pick_place_integrated:main',
            # --- VLA Bridge ---
            'arm_interface = vla_bridge.arm_interface:main',
            'observation_builder = vla_bridge.observation_builder:main',
            'vla_mock_server = vla_bridge.vla_mock_server:main',
        ],
    },
)
