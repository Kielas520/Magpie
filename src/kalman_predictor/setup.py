import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'kalman_predictor'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 安装 config 目录下的所有 yaml 配置文件
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # 核心补充：安装 launch 目录下的所有 launch 脚本文件
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='tsingtech',
    maintainer_email='zhouxiaoming@tsingtec.com',
    description='Kalman predictor package with forward delay compensation for Magpie project',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'kalman_predictor_node = kalman_predictor.kalman_predictor_node:main'
        ],
    },
)
