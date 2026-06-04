import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'action_executor_pkg'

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
    maintainer_email='zhouxiaoming@tsingtec.com',
    description='Action Executor for VLM task execution',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'action_executor_node = action_executor_pkg.action_executor_node:main',
            'test_object_pose_manager = action_executor_pkg.test_object_pose_manager:main',
            'test_action_executor = action_executor_pkg.test_action_executor:main',
            'test_pose_action_client = action_executor_pkg.test_action_node:main',
        ],
    },
)
