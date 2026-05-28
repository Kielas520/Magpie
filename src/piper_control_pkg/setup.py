from setuptools import find_packages, setup

package_name = 'piper_control_pkg'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/piper_control.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='user',
    maintainer_email='user@example.com',
    description='Piper arm control node for synapath multimodal system',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'piper_control_node = piper_control_pkg.piper_control_node:main',
            'sim_piper_node = piper_control_pkg.sim_piper_node:main',
        ],
    },
)
