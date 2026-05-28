import os
from setuptools import setup

package_name = "object_pose_pkg"

# Collect JSON calibration files
json_files = []
for dirpath, _dirnames, filenames in os.walk("json"):
    for f in filenames:
        json_files.append(os.path.join(dirpath, f))

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/calibration_check.launch.py", "launch/kinect_system.launch.py", "launch/full_pipeline.launch.py"]),
    ]
    + [(f"share/{package_name}/{os.path.dirname(j)}", [j]) for j in json_files],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="baige_user",
    maintainer_email="user@example.com",
    description="Object pose estimation node: convert 2D tracking results to 3D poses for manipulation.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "object_pose_node = object_pose_pkg.object_pose_node:main",
            "calibration_visualizer = object_pose_pkg.calibration_visualizer:main",
        ],
    },
)

