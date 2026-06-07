#!/usr/bin/env bash
# 为 piper_ros + 手眼标定补齐 ROS Noetic 侧依赖（需 sudo 密码）。
# 用法：bash scripts/install_ros_handeye_deps.sh

set -euo pipefail

echo "==> 安装 ROS Noetic 与手眼/ArUco/Kinect 常用包（apt）"
sudo apt-get update
sudo apt-get install -y \
  ros-noetic-ros-base \
  ros-noetic-roslaunch \
  ros-noetic-rospy \
  ros-noetic-tf \
  ros-noetic-tf-conversions \
  ros-noetic-aruco-ros \
  ros-noetic-image-transport \
  ros-noetic-cv-bridge \
  ros-noetic-camera-info-manager \
  ros-noetic-rgbd-launch \
  ros-noetic-joint-state-publisher \
  ros-noetic-robot-state-publisher \
  ros-noetic-xacro \
  python3-empy \
  python3-yaml \
  python3-opencv \
  python3-numpy \
  python3-scipy

# Azure Kinect ROS 驱动：Ubuntu/Noetic 官方源通常无 deb，使用 Microsoft 源码放在本工作空间内编译。
WS="/home/bbncf305/graspnet-baseline/piper_ros"
DRIVER_SRC="${WS}/src/azure_kinect_ros_driver"
echo "==> Azure Kinect ROS Driver（源码）"
if [[ ! -d "${DRIVER_SRC}/.git" ]]; then
  rm -rf "${DRIVER_SRC}"
  git clone --depth 1 https://github.com/microsoft/Azure_Kinect_ROS_Driver.git "${DRIVER_SRC}"
else
  echo "    已存在 ${DRIVER_SRC}，跳过 clone"
fi

echo "==> 编译工作空间（含 azure_kinect_ros_driver，无需 sudo）"
conda deactivate 2>/dev/null || true
export PATH="/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"
cd "${WS}"
source /opt/ros/noetic/setup.bash
catkin_make -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE=/usr/bin/python3

echo "==> 完成。每次使用前："
echo "    source /opt/ros/noetic/setup.bash"
echo "    source ${WS}/devel/setup.bash"
echo ""
echo "说明：本仓库已在 piper_moveit/、piper_sim/ 下放置 CATKIN_IGNORE，"
echo "      默认只编译实机 + 手眼 + Kinect 驱动；需要 MoveIt/仿真时再删除对应 CATKIN_IGNORE。"
