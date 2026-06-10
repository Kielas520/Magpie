import os
from glob import glob
from setuptools import setup

package_name = 'tracking_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'pyzmq', 'torch', 'timm', 'easydict', 'tensorboardX'],
    zip_safe=True,
    maintainer='oscar',
    maintainer_email='happydrones123@gmail.com',
    description='Tracking ROS2 node with ZMQ remote tracker',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'local_tracking_node = tracking_pkg.local_tracking_node:main',
            'remote_tracking_node = tracking_pkg.remote_tracking_node:main',
        ],
    },
)
