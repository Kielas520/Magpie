from setuptools import find_packages, setup

package_name = "moveit_ur_pkg"

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="oscar",
    maintainer_email="happydrones123@gmail.com",
    description="ExecutePose action server using MoveIt to control UR robot",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "execute_pose_moveit_node = moveit_ur_pkg.execute_pose_moveit_node:main",
        ],
    },
)

