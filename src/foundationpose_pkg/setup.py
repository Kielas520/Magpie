import os
from glob import glob

from setuptools import setup

package_name = "foundationpose_pkg"

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            os.path.join("share", package_name, "meshes"),
            [
                p
                for p in glob(os.path.join("meshes", "*"))
                if os.path.isfile(p)
            ],
        ),
        (
            os.path.join("share", package_name, "launch"),
            glob(os.path.join("launch", "*.launch.py")),
        ),
        (
            os.path.join("share", package_name, "config"),
            glob(os.path.join("config", "*.yaml")),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="oscar",
    maintainer_email="happydrones123@gmail.com",
    description="ROS2 FoundationPose remote client node.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "foundation_pose_node = foundationpose_pkg.foundation_pose_node:main",
            "foundation_pose_coordinator = foundationpose_pkg.foundation_pose_coordinator:main",
        ],
    },
)
