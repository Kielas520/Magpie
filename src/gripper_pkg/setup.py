from setuptools import find_packages, setup

package_name = 'gripper_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'minimalmodbus'],
    zip_safe=True,
    maintainer='oscar',
    maintainer_email='happydrones123@gmail.com',
    description='ChangingTek gripper control via Modbus RTU',
    license='MIT',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'gripper_node = gripper_pkg.gripper_node:main',
            'dexterous_hand_float64_gripper_node = gripper_pkg.dexterous_hand_float64_gripper_node:main',
            'robotiq_2f140_node = gripper_pkg.robotiq_2f140_node:main',
        ],
    },
)
