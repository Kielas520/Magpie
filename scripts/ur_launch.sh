#!/usr/bin/env bash
set -eo pipefail

# 一定先 source
source /home/oscar/magpie_ws/install/setup.bash

UR_TYPE=${UR_TYPE:-ur5e}
ROBOT_IP=${ROBOT_IP:-192.168.58.100}

# 防止重复启动：如果之前的 ur_launch.sh 还没退出，就直接拒绝本次启动
LOCK_FILE=${LOCK_FILE:-/tmp/ur_launch.sh.lock}
if command -v flock >/dev/null 2>&1; then
  exec 9>"$LOCK_FILE"
  if ! flock -n 9; then
    echo "[ERROR] ur_launch.sh 已在运行中（${LOCK_FILE} 被占用）。请先停止旧实例或等待其退出。" >&2
    exit 1
  fi
fi

# 连接性预检查：如果机械臂 IP 不通，直接退出，避免一堆 ROS 节点启动后再报错
ROBOT_TEST_PORT=${ROBOT_TEST_PORT:-30001}
ROBOT_TEST_TIMEOUT_SEC=${ROBOT_TEST_TIMEOUT_SEC:-2}
if ! timeout "${ROBOT_TEST_TIMEOUT_SEC}s" bash -c "echo > /dev/tcp/${ROBOT_IP}/${ROBOT_TEST_PORT}" >/dev/null 2>&1; then
  echo "[ERROR] 无法与机械臂建立通讯：请确认 robot_ip=${ROBOT_IP} 是否正确（无法连通 ${ROBOT_IP}:${ROBOT_TEST_PORT}）。退出。" >&2
  exit 1
fi

# 记录后台进程 PID，确保脚本退出/中断时能彻底清理
UR_CONTROL_PID=""
UR_MOVEIT_PID=""

cleanup() {
  # 退出时的退出码不想被 set -e 影响，所以这里关闭 -e
  set +e

  # 尽量杀掉进程树：先杀子进程，再杀父进程
  if [ -n "${UR_MOVEIT_PID}" ] && kill -0 "${UR_MOVEIT_PID}" >/dev/null 2>&1; then
    pkill -TERM -P "${UR_MOVEIT_PID}" >/dev/null 2>&1 || true
    kill "${UR_MOVEIT_PID}" >/dev/null 2>&1 || true
    wait "${UR_MOVEIT_PID}" >/dev/null 2>&1 || true
  fi

  if [ -n "${UR_CONTROL_PID}" ] && kill -0 "${UR_CONTROL_PID}" >/dev/null 2>&1; then
    pkill -TERM -P "${UR_CONTROL_PID}" >/dev/null 2>&1 || true
    kill "${UR_CONTROL_PID}" >/dev/null 2>&1 || true
    wait "${UR_CONTROL_PID}" >/dev/null 2>&1 || true
  fi
}
trap cleanup EXIT INT TERM

# 1) 先启动驱动（只启动这一条，等控制器管理器就绪后再启动 moveit/servo）
ros2 launch ur_robot_driver ur_control.launch.py ur_type:=$UR_TYPE robot_ip:=$ROBOT_IP &
UR_CONTROL_PID=$!

# 2) 等一等控制器管理器/servo 节点起来（用更稳的 wait）
sleep 5
SWITCH_CONTROLLER_MAX_RETRIES=${SWITCH_CONTROLLER_MAX_RETRIES:-10}
SWITCH_CONTROLLER_WAIT_STEP_SEC=${SWITCH_CONTROLLER_WAIT_STEP_SEC:-1}

switch_controller_ready=0
for i in $(seq 1 "${SWITCH_CONTROLLER_MAX_RETRIES}"); do
  # 不使用 `ros2 service wait`，避免其在失败时不停打印 waiting 日志
  # 改为轮询 service list 是否已经出现目标 service
  service_found=0
  while IFS= read -r line; do
    # `ros2 service list` 每行通常是：`<service_name> <service_type>`
    # 只要行以我们目标 service_name 开头即可。
    case "${line}" in
      /controller_manager/switch_controller\ *)
        service_found=1
        break
        ;;
    esac
  done < <(ros2 service list 2>/dev/null || true)

  if [ "${service_found}" -eq 1 ]; then
    switch_controller_ready=1
    break
  fi
  echo "[WARN] (${i}/${SWITCH_CONTROLLER_MAX_RETRIES}) Could not contact service /controller_manager/switch_controller" >&2
  sleep "${SWITCH_CONTROLLER_WAIT_STEP_SEC}"
done

if [ "${switch_controller_ready}" -ne 1 ]; then
  echo "[ERROR] 无法与机械臂建立通讯：请确认 robot_ip=${ROBOT_IP} 是否正确，并检查机械臂网络/UR 驱动连接状态。退出。" >&2
  exit 1
fi

# 再保险起见：给 switch_controllers 本身也加超时，避免偶发卡住
SWITCH_CONTROLLERS_TIMEOUT=${SWITCH_CONTROLLERS_TIMEOUT:-20}
if ! timeout "${SWITCH_CONTROLLERS_TIMEOUT}s" ros2 control switch_controllers \
  --deactivate scaled_joint_trajectory_controller \
  --activate forward_position_controller; then
  echo "[ERROR] 切换控制器失败：很可能机械臂尚未建立通讯（请确认 robot_ip=${ROBOT_IP}）。" >&2
  exit 1
fi

# 3) 控制器就绪后再启动 moveit/servo，减少残留进程
ros2 launch ur_moveit_config ur_moveit.launch.py ur_type:=$UR_TYPE launch_servo:=true &
UR_MOVEIT_PID=$!

# 4) 等 /servo_node/start_servo 服务就绪（避免 ros2 service wait 刷日志）
SERVO_START_MAX_RETRIES=${SERVO_START_MAX_RETRIES:-10}
SERVO_START_WAIT_STEP_SEC=${SERVO_START_WAIT_STEP_SEC:-1}

servo_start_ready=0
for i in $(seq 1 "${SERVO_START_MAX_RETRIES}"); do
  service_found=0
  while IFS= read -r line; do
    case "${line}" in
      /servo_node/start_servo\ *)
        service_found=1
        break
        ;;
    esac
  done < <(ros2 service list 2>/dev/null || true)

  if [ "${service_found}" -eq 1 ]; then
    servo_start_ready=1
    break
  fi
  sleep "${SERVO_START_WAIT_STEP_SEC}"
done

if [ "${servo_start_ready}" -ne 1 ]; then
  echo "[ERROR] 无法与 servo 服务建立通讯：/servo_node/start_servo 超时。请检查 moveit/servo 是否已正确启动。" >&2
  exit 1
fi

# 5) 调用 start_servo（给调用再加个超时）
SERVO_START_CALL_TIMEOUT=${SERVO_START_CALL_TIMEOUT:-10}
if ! timeout "${SERVO_START_CALL_TIMEOUT}s" ros2 service call /servo_node/start_servo std_srvs/srv/Trigger "{}"; then
  echo "[ERROR] start_servo 调用失败。请检查 /servo_node 是否正常工作。" >&2
  exit 1
fi

echo "[INFO] ur_launch.sh 已完成启动。脚本将保持运行，使用 Ctrl+C 可彻底停止。" >&2

# 保持脚本在前台等待，避免多次启动导致残留/堆积
wait "${UR_CONTROL_PID}"