import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'vlm_engine_pkg'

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
    install_requires=[
        'setuptools',
        'rich',
        'openai',
        'tiktoken',
        'python-dotenv',
        'Pillow',
        'looptick',
    ],
    zip_safe=True,
    maintainer='oscar',
    maintainer_email='happydrones123@gmail.com',
    description='VLM engine for perception and task planning',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'vlm_engine = vlm_engine_pkg.magpie_inference:main',
            'publisher_image = vlm_engine_pkg.publisher_image:main',
        ],
    },
)
