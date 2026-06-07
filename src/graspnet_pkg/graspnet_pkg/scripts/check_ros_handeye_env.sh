#!/usr/bin/env bash
# 检查 piper_ros + 手眼标定环境（无需 sudo）。
# 用法：bash scripts/check_ros_handeye_env.sh

set -euo pipefail

WS="/home/bbncf305/graspnet-baseline/piper_ros"

echo "=== ROS 安装 ==="
test -f /opt/ros/noetic/setup.bash && echo "[OK] noetic setup.bash" || echo "[MISS] noetic setup.bash"
for c in roscore roslaunch rospack catkin_make; do
  command -v "$c" >/dev/null 2>&1 && echo "[OK] $c" || echo "[MISS] $c"
done

echo "=== 工作空间 ==="
test -d "$WS/devel" && echo "[OK] $WS/devel" || echo "[MISS] $WS/devel (需 catkin_make)"
test -f "$WS/devel/setup.bash" && echo "[OK] devel/setup.bash" || echo "[MISS] devel/setup.bash"

echo "=== ROS 包（需已 source 或 ROS_PACKAGE_PATH）==="
export ROS_PACKAGE_PATH="$WS/src:/opt/ros/noetic/share"
for p in piper handeye_calibration_ros aruco_ros; do
  if rospack find "$p" >/dev/null 2>&1; then
    echo "[OK] $p -> $(rospack find "$p")"
  else
    echo "[MISS] $p"
  fi
done
if rospack find azure_kinect_ros_driver >/dev/null 2>&1; then
  echo "[OK] azure_kinect_ros_driver -> $(rospack find azure_kinect_ros_driver)"
  if [[ -f "$WS/devel/lib/azure_kinect_ros_driver/node" ]]; then
    echo "[OK] azure_kinect_ros_driver 可执行文件已生成 (devel/lib/azure_kinect_ros_driver/node)"
  else
    echo "[WARN] 未找到 devel/lib/azure_kinect_ros_driver/node，请在 ${WS} 下 catkin_make"
  fi
else
  echo "[MISS] azure_kinect_ros_driver（请运行 scripts/install_ros_handeye_deps.sh 或手动 clone+编译）"
fi

echo "=== Python / rospy ==="
if /usr/bin/python3 -c "import rospy" 2>/dev/null; then
  echo "[OK] rospy on /usr/bin/python3"
else
  echo "[FAIL] rospy on /usr/bin/python3（请 apt 安装 ros-noetic-rospy）"
fi
PY3="$(command -v python3)"
echo "    default python3 -> $PY3 ($("$PY3" -c 'import sys; print(sys.version)' 2>/dev/null || echo '?'))"
if [[ "$PY3" == *conda* ]] || [[ "$PY3" == *miniconda* ]]; then
  echo "    [提示] 当前默认 python3 在 Conda 下，运行 ROS 前建议: conda deactivate"
fi

echo "=== Kinect SDK（系统）==="
dpkg -l 2>/dev/null | awk '/^ii[[:space:]]+(libk4a1\.4|libk4a1\.4-dev|k4a-tools)/{print "[OK] apt:", $2}' || true

echo "=== 完成 ==="
