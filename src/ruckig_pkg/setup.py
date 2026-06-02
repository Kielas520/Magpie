from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ruckig_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='oscar',
    maintainer_email='happydrones123@gmail.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'ruckig_pose_trajectory_node = ruckig_pkg.ruckig_pose_trajectory_node:main',
            'ur_init_pose_node = ruckig_pkg.ur_init_pose_node:main',
            'ee_velocity_publisher = ruckig_pkg.ee_tf:main',
            'execute_pose_action_node = ruckig_pkg.execute_pose_action_node:main',
            'ruckig_position_node = ruckig_pkg.ruckig_position_node:main',
            'execute_position_action_node = ruckig_pkg.execute_position_action_node:main',
            'ur5_ik_adapter_node = ruckig_pkg.ur5_ik_adapter_node:main',
        ],
    },
)
