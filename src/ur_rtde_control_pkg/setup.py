from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'ur_rtde_control_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='oscar',
    maintainer_email='happydrones123@gmail.com',
    description='UR5 RTDE real-time control node',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'ur_rtde_controller_node = ur_rtde_control_pkg.ur_rtde_controller_node:main',
            'workspace_visualizer = ur_rtde_control_pkg.workspace_visualizer:main',
        ],
    },
)
