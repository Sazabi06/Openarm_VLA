from setuptools import setup
import os

package_name = 'openarm_moveit_stress'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'moveit_py'],
    zip_safe=True,
    maintainer='OpenArm Team',
    maintainer_email='openarm@example.com',
    description='8-Hour Stress Test FSM and Trajectory orchestration',
    license='MIT',
    entry_points={
        'console_scripts': [
            'orchestrator = openarm_moveit_stress.stress_test_orchestrator:main'
        ],
    },
)
