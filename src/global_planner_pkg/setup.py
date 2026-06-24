import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'global_planner_pkg'

setup(
    name=package_name,
    version='0.1.0',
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
    maintainer_email='zhouxiaoming@tsingtec.com',
    description='Global Planner — Topic-driven real-time decision layer',
    license='MIT',
    entry_points={
        'console_scripts': [
            'global_planner_node = global_planner_pkg.global_planner_node:main',
            'tracking_test_node = global_planner_pkg.tracking_test_node:main',
        ],
    },
)
