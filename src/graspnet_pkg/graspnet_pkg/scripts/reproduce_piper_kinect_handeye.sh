#!/usr/bin/env bash
# Piper + Kinect (Eye-to-Hand) 复现脚本（分步骤启动）
#
# 用法示例：
#   bash scripts/reproduce_piper_kinect_handeye.sh env
#   bash scripts/reproduce_piper_kinect_handeye.sh A
#   bash scripts/reproduce_piper_kinect_handeye.sh B
#   bash scripts/reproduce_piper_kinect_handeye.sh C1
#   bash scripts/reproduce_piper_kinect_handeye.sh C2
#   bash scripts/reproduce_piper_kinect_handeye.sh D
#   bash scripts/reproduce_piper_kinect_handeye.sh status
#   bash scripts/reproduce_piper_kinect_handeye.sh kill
#
# 说明：
# - 该脚本不会在一个终端里并行启动所有节点（那会占住当前 shell），
#   而是通过参数让你在不同终端按 A/B/C1/C2/D 顺序执行。
# - 默认参数已按当前项目实测可用组合设置（markerId=0, markerSize=0.10）。

set -euo pipefail

ROOT_DIR="/home/bbncf305/graspnet-baseline"
WS_DIR="${ROOT_DIR}/piper_ros"

SENSOR_SN="${SENSOR_SN:-000008613612}"
COLOR_RES="${COLOR_RES:-720P}"
FPS="${FPS:-30}"
DEPTH_MODE="${DEPTH_MODE:-NFOV_UNBINNED}"

MARKER_ID="${MARKER_ID:-0}"
MARKER_SIZE="${MARKER_SIZE:-0.10}"
DICT="${DICT:-DICT_4X4_1000}"

source_env() {
  # 避免 Conda 干扰 ROS Python 依赖
  conda deactivate 2>/dev/null || true
  source /opt/ros/noetic/setup.bash
  if [[ -f "${WS_DIR}/devel/setup.bash" ]]; then
    source "${WS_DIR}/devel/setup.bash"
  fi
}

cmd="${1:-help}"

case "${cmd}" in
  env)
    source_env
    echo "[OK] ROS env loaded."
    echo "ROS_DISTRO=${ROS_DISTRO:-}"
    echo "ROS_PACKAGE_PATH=${ROS_PACKAGE_PATH:-}"
    ;;

  A)
    source_env
    exec roscore
    ;;

  B)
    source_env
    cd "${WS_DIR}"
    exec roslaunch piper start_single_piper.launch
    ;;

  C1)
    source_env
    exec roslaunch azure_kinect_ros_driver driver.launch \
      sensor_sn:="${SENSOR_SN}" \
      color_resolution:="${COLOR_RES}" \
      fps:="${FPS}" \
      depth_mode:="${DEPTH_MODE}"
    ;;

  C2)
    source_env
    rosnode kill /aruco_single /rgb_bgra_to_rgb8_relay /opencv_aruco_pose_node 2>/dev/null || true
    exec roslaunch handeye_calibration_ros aruco_azure_kinect_opencv.launch \
      markerId:="${MARKER_ID}" \
      markerSize:="${MARKER_SIZE}" \
      dictionary:="${DICT}"
    ;;

  D)
    source_env
    cd "${WS_DIR}"
    exec roslaunch handeye_calibration_ros handeye_kinect_piper_eye_to_hand.launch
    ;;

  status)
    source_env
    echo "=== nodes ==="
    rosnode list || true
    echo
    echo "=== hz /end_pose (3s) ==="
    timeout 3 rostopic hz /end_pose 2>&1 || true
    echo
    echo "=== hz /aruco_single/pose (3s) ==="
    timeout 3 rostopic hz /aruco_single/pose 2>&1 || true
    ;;

  kill)
    source_env
    rosnode kill /azure_kinect_ros_driver /joint_state_publisher /robot_state_publisher \
      /aruco_single /opencv_aruco_pose_node /rgb_bgra_to_rgb8_relay 2>/dev/null || true
    pkill -f "roslaunch azure_kinect_ros_driver driver.launch" || true
    pkill -f "azure_kinect_ros_driver/node" || true
    pkill -f "aruco_azure_kinect_opencv.launch" || true
    echo "[OK] Requested stop for Kinect/Aruco related processes."
    ;;

  help|*)
    cat <<'EOF'
Piper + Kinect 手眼标定复现脚本

子命令：
  env     加载并打印环境
  A       启动 roscore
  B       启动 Piper 驱动
  C1      启动 Azure Kinect 驱动
  C2      启动 OpenCV ArUco 位姿节点（发布 /aruco_single/pose）
  D       启动 handeye 标定节点
  status  查看关键节点与两路 hz
  kill    停止 Kinect/Aruco 相关节点

可通过环境变量覆盖默认参数：
  SENSOR_SN, COLOR_RES, FPS, DEPTH_MODE, MARKER_ID, MARKER_SIZE, DICT
EOF
    ;;
esac

