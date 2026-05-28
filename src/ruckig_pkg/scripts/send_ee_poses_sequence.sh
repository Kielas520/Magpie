#!/usr/bin/env bash

# 简单脚本：按时间顺序向 /target_ee_pose 发送多个末端位姿
# 使用前请确保已经 source 对应的 ROS 2 与工作空间环境：
#   source /opt/ros/humble/setup.bash
#   source install/setup.bash


#直立姿态，

set -e



echo "[send_ee_poses_sequence] 等待 3s 后发送第一个目标位姿 (position1)..."
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: -0.632, y: 0.194 , z: 0.636}, \
          orientation: {x: 0.991, y: 0.005, z: -0.064, w: -0.116}}}"
sleep 3

# echo "[send_ee_poses_sequence] 发送 position1"
# ros2 topic pub --once /curr_ee_pose geometry_msgs/msg/PoseStamped \
#   "{header: {frame_id: 'base_link'}, \
#    pose: {position: {x: 0.759, y: -0.058, z: 0.551}, \
#           orientation: {x: -0.707, y: 0.001, z: 0.001, w: 0.707}}}"

# echo "[send_ee_poses_sequence] 间隔 0.5s..."
# sleep 0.5

echo "[send_ee_poses_sequence] 发送 position2"
# ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
#   "{header: {frame_id: 'base_link'}, \
#    pose: {position: {x: -0.91, y: 0.675, z: 0.651}, \
#           orientation: {x: -0.707, y: 0.001, z: 0.000, w: 0.707}}}"

# # echo "[send_ee_poses_sequence] 间隔 0.3s..."
# sleep 0.3

# echo "[send_ee_poses_sequence] 再次发送 position1"
# ros2 topic pub --once /curr_ee_pose geometry_msgs/msg/PoseStamped \
#   "{header: {frame_id: 'base_link'}, \
#    pose: {position: {x: 0.250, y: -0.008, z: 0.551}, \
#           orientation: {x: -0.707, y: 0.001, z: 0.001, w: 0.707}}}"

# echo "[send_ee_poses_sequence] 间隔 0.2s..."
# sleep 0.3

echo "[send_ee_poses_sequence] 发送 position3"
# ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
#   "{header: {frame_id: 'base_link'}, \
#    pose: {position: {x: 0.94, y: 0.70, z: 0.791}, \
#           orientation: {x: -0.707, y: 0.001, z: 0.001, w: 0.707}}}"


sleep 0.1

# ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
#   "{header: {frame_id: 'base_link'}, \
#    pose: {position: {x: 0.253, y: 0.326, z: 0.455}, \
#           orientation: {x: -0.707, y: 0.001, z: 0.001, w: 0.707}}}"

  sleep 0.1

# ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
#   "{header: {frame_id: 'base_link'}, \
#    pose: {position: {x: -0.553, y: -0.626, z: 0.455}, \
#           orientation: {x: -0.707, y: 0.001, z: 0.001, w: 0.707}}}"


echo "[send_ee_poses_sequence] 全部目标位姿发送完毕."

# #直立初始位姿(UR5)
# ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
#   "{header: {frame_id: 'base_link'}, \
#    pose: {position: {x: 0.001, y: 0.233, z: 1.079}, \
#           orientation: {x: -0.707, y: 0.001, z: 0.001, w: 0.707}}}"

# ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
#   "{header: {frame_id: 'base_link'}, \
#    pose: {position: {x: -0.253, y: 0.57768497, z: 0.455}, \
#           orientation: {x: -0.707, y: 0.001, z: 0.001, w: 0.707}}}"

#   sleep 0.5
# ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
#   "{header: {frame_id: 'base_link'}, \
#    pose: {position: {x: 0.310, y: 0.221 , z: 0.387}, \
#           orientation: {x: -0.035, y: 0.603, z: 0.603, w: 0.603}}}"


          
# At time 1768963771.629368707
# - Translation: [-0.286, 0.727, 0.449]
# - Rotation: in Quaternion (xyzw) [0.991, -0.102, -0.076, -0.028]
# - Rotation: in RPY (radian) [-3.101, 0.158, -0.201]
# - Rotation: in RPY (degree) [-177.664, 9.035, -11.527]
# - Matrix:
#   0.968 -0.206 -0.146 -0.286
#  -0.197 -0.978  0.071  0.727
#  -0.157 -0.040 -0.987  0.449
#   0.000  0.000  0.000  1.000

ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: -0.432, y: 0.734 , z: 0.636}, \
          orientation: {x: 0.991, y: 0.005, z: -0.064, w: -0.116}}}"

sleep 2
ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'base_link'}, \
   pose: {position: {x: 0.3, y: 0.264 , z: 0.636}, \
          orientation: {x: 0.991, y: 0.005, z: -0.064, w: -0.116}}}"

# ros2 topic pub --once /target_ee_pose geometry_msgs/msg/PoseStamped \
#   "{header: {frame_id: 'base_link'}, \
#    pose: {position: {x: 0.2, y: -0.3 , z: 0.4}, \
#           orientation: {x: 0.991, y: -0.102, z: -0.076, w: -0.028}}}"

