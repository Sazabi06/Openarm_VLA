from setuptools import setup

package_name = 'openarm_vla_mock'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='OpenArm Team',
    maintainer_email='openarm@example.com',
    description='Mock VLA Inference Server',
    license='MIT',
    entry_points={
        'console_scripts': [
            'camera_tf = openarm_vla_mock.camera_tf_publisher:main',
            'vla_infer = openarm_vla_mock.vla_inference_node:main',
            'vla_pose_bridge = openarm_vla_mock.vla_pose_bridge:main'
        ],
    },
)
