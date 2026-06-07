import os
from glob import glob
from setuptools import setup

package_name = "graspnet_pkg"

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name), glob(os.path.join(package_name, "checkpoint-*.tar"))),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="tsingtech",
    maintainer_email="zhouxiaoming@tsingtec.com",
    description="GraspNet-1Billion grasp detection ROS2 node.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "graspnet_node = graspnet_pkg.graspnet_node:main",
        ],
    },
)
