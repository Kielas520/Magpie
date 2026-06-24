#!/bin/bash
# Magpie 工作空间 source 脚本
# Usage: source source_workspace.sh

source /opt/ros/humble/setup.bash
source ~/Magpie/install/setup.bash

echo "Magpie workspace sourced successfully!"
echo "Available packages:"
ros2 pkg list | grep -E "magpie|gripper|kalman|tracking|object_pose|global_planner|ur_rtde|vlm_engine|voice_command|foundationpose" || echo "  (workspace not yet built — run colcon build first)"
