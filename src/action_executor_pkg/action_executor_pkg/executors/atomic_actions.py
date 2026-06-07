import math
import time

from rclpy.duration import Duration
from rclpy.time import Time
from magpie_interfaces.action import ExecutePose
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool


def _wait_future_done(*, future, timeout_sec: float, poll_interval_sec: float = 0.02) -> bool:
    """在不显式 spin 的情况下等待 future 完成。"""
    deadline = time.monotonic() + max(0.0, float(timeout_sec))
    while time.monotonic() < deadline:
        if future.done():
            return True
        time.sleep(poll_interval_sec)
    return future.done()


def _quat_multiply(q1, q2):
    x1, y1, z1, w1 = q1
    x2, y2, z2, w2 = q2
    return (
        w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
        w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
        w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
    )


def _quat_conjugate(q):
    x, y, z, w = q
    return (-x, -y, -z, w)


def _rotate_vector_by_quat(v, q):
    v_quat = (v[0], v[1], v[2], 0.0)
    qv = _quat_multiply(_quat_multiply(q, v_quat), _quat_conjugate(q))
    return (qv[0], qv[1], qv[2])


def _transform_pose(pose: PoseStamped, transform) -> PoseStamped:
    """将 pose 应用 TF transform，返回新 PoseStamped。"""
    out = PoseStamped()
    out.header.frame_id = transform.header.frame_id
    out.header.stamp = transform.header.stamp

    tx = float(transform.transform.translation.x)
    ty = float(transform.transform.translation.y)
    tz = float(transform.transform.translation.z)
    q_tf = (
        float(transform.transform.rotation.x),
        float(transform.transform.rotation.y),
        float(transform.transform.rotation.z),
        float(transform.transform.rotation.w),
    )

    px = float(pose.pose.position.x)
    py = float(pose.pose.position.y)
    pz = float(pose.pose.position.z)
    rx, ry, rz = _rotate_vector_by_quat((px, py, pz), q_tf)
    out.pose.position.x = rx + tx
    out.pose.position.y = ry + ty
    out.pose.position.z = rz + tz

    q_pose = (
        float(pose.pose.orientation.x),
        float(pose.pose.orientation.y),
        float(pose.pose.orientation.z),
        float(pose.pose.orientation.w),
    )
    q_out = _quat_multiply(q_tf, q_pose)
    out.pose.orientation.x = q_out[0]
    out.pose.orientation.y = q_out[1]
    out.pose.orientation.z = q_out[2]
    out.pose.orientation.w = q_out[3]
    return out


def _distance_xyz(p1, p2) -> float:
    dx = float(p1.x) - float(p2.x)
    dy = float(p1.y) - float(p2.y)
    dz = float(p1.z) - float(p2.z)
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def _distance_xy_xyz_vals(x1, y1, x2, y2) -> float:
    dx = float(x1) - float(x2)
    dy = float(y1) - float(y2)
    return math.sqrt(dx * dx + dy * dy)


def _get_object_pose_in_base(*, node, object_name: str) -> PoseStamped | None:
    """从 pose_manager 获取物体位姿并统一到 base_link。"""
    pose_stamped = node.pose_manager.wait_for_pose(
        object_name,
        timeout_sec=float(node.pose_wait_timeout_sec),
        poll_interval_sec=float(node.pose_wait_poll_sec),
    )
    if pose_stamped is None:
        node.get_logger().error(f"Pose for object '{object_name}' not available")
        return None

    src_frame = pose_stamped.header.frame_id or "base_link"
    if src_frame == "base_link":
        return pose_stamped

    try:
        tf_to_base = node.tf_buffer.lookup_transform(
            "base_link",
            src_frame,
            Time(),
            timeout=Duration(seconds=1.0),
        )
        # target_arm_flange_pose =
        # target
        return _transform_pose(pose_stamped, tf_to_base)
    except Exception as e:
        node.get_logger().error(
            f"Failed to transform object '{object_name}' pose from '{src_frame}' to 'base_link': {e}"
        )
        return None

#获取当前末端位姿
#TODO 后续需要更换为更快的方式获取末端位姿
def _get_current_ee_pose_in_base(*, node) -> PoseStamped | None:
    try:
        ee_tf = node.tf_buffer.lookup_transform(
            "base_link",
            "right_arm_flange_link",
            Time(),
            timeout=Duration(seconds=0.2),
        )
    except Exception as e:
        node.get_logger().error(
            f"Failed to lookup current EE pose base_link<-right_arm_flange_link: {e}"
        )
        return None

    pose = PoseStamped()
    pose.header.frame_id = "base_link"
    pose.header.stamp = ee_tf.header.stamp
    pose.pose.position.x = float(ee_tf.transform.translation.x)
    pose.pose.position.y = float(ee_tf.transform.translation.y)
    pose.pose.position.z = float(ee_tf.transform.translation.z)
    pose.pose.orientation.x = float(ee_tf.transform.rotation.x)
    pose.pose.orientation.y = float(ee_tf.transform.rotation.y)
    pose.pose.orientation.z = float(ee_tf.transform.rotation.z)
    pose.pose.orientation.w = float(ee_tf.transform.rotation.w)
    return pose


def _build_move_to_hover_pose(*, node, object_pose_in_base: PoseStamped) -> PoseStamped:
    target_pose = PoseStamped()
    target_pose.header.frame_id = "base_link"
    target_pose.header.stamp = node.get_clock().now().to_msg()
    target_pose.pose.position.x = float(object_pose_in_base.pose.position.x) + float(
        node.move_to_x_offset
    )
    target_pose.pose.position.y = float(object_pose_in_base.pose.position.y) + float(
        node.move_to_y_offset
    )
    target_pose.pose.position.z = float(object_pose_in_base.pose.position.z) + float(
        node.move_to_height_offset
    )

    z_min = float(getattr(node, 'move_to_z_min_clamp', 0.0))
    if z_min > 0.0 and target_pose.pose.position.z < z_min:
        target_pose.pose.position.z = z_min

    ox, oy, oz, ow = node.ee_down_orientation
    target_pose.pose.orientation.x = ox
    target_pose.pose.orientation.y = oy
    target_pose.pose.orientation.z = oz
    target_pose.pose.orientation.w = ow
    return target_pose


def _send_execute_pose_goal_nonblocking(*, node, target_pose: PoseStamped):
    if not node.action_client.wait_for_server(timeout_sec=5.0):
        node.get_logger().error("Action server '/execute_pose' not available.")
        return None

    goal_msg = ExecutePose.Goal()
    goal_msg.target_pose.header.frame_id = target_pose.header.frame_id or "base_link"
    goal_msg.target_pose.header.stamp.sec = 0
    goal_msg.target_pose.header.stamp.nanosec = 0
    goal_msg.target_pose.pose = target_pose.pose

    send_goal_future = node.action_client.send_goal_async(goal_msg)
    if not _wait_future_done(future=send_goal_future, timeout_sec=5.0):
        node.get_logger().error("Timeout waiting for goal acceptance")
        return None

    goal_handle = send_goal_future.result()
    if goal_handle is None or not goal_handle.accepted:
        node.get_logger().error("Goal rejected by action server")
        return None

    result_future = goal_handle.get_result_async()
    return {
        "goal_handle": goal_handle,
        "result_future": result_future,
        "target_pose": target_pose,
    }


def _cancel_active_goal(*, node, active_motion) -> bool:
    if active_motion is None:
        return True

    goal_handle = active_motion["goal_handle"]
    cancel_future = goal_handle.cancel_goal_async()
    ok = _wait_future_done(future=cancel_future, timeout_sec=1.0)
    if not ok:
        node.get_logger().warn("Timeout waiting cancel response")
        return False

    node.get_logger().info("Previous /execute_pose goal cancelled")
    return True


def call_execute_pose_action(
    *,
    node,
    action_client,
    target_pose: PoseStamped,
    action_timeout_sec: float,
) -> bool:
    """同步调用 /execute_pose action。"""
    if not action_client.wait_for_server(timeout_sec=5.0):
        node.get_logger().error(
            "Action server '/execute_pose' not available. Make sure servo_control_node is running."
        )
        return False

    goal_msg = ExecutePose.Goal()
    # 与手工 ros2 action send_goal 请求保持一致：
    # target_pose.header.frame_id='base_link'，stamp 置 0，由服务端按当前时刻处理。
    goal_msg.target_pose.header.frame_id = (
        target_pose.header.frame_id if target_pose.header.frame_id else "base_link"
    )
    goal_msg.target_pose.header.stamp.sec = 0
    goal_msg.target_pose.header.stamp.nanosec = 0
    goal_msg.target_pose.pose.position.x = float(target_pose.pose.position.x)
    goal_msg.target_pose.pose.position.y = float(target_pose.pose.position.y)
    goal_msg.target_pose.pose.position.z = float(target_pose.pose.position.z)
    goal_msg.target_pose.pose.orientation.x = float(target_pose.pose.orientation.x)
    goal_msg.target_pose.pose.orientation.y = float(target_pose.pose.orientation.y)
    goal_msg.target_pose.pose.orientation.z = float(target_pose.pose.orientation.z)
    goal_msg.target_pose.pose.orientation.w = float(target_pose.pose.orientation.w)

    node.get_logger().info("Sending goal to /execute_pose action server...")

    send_goal_future = action_client.send_goal_async(goal_msg)
    if not _wait_future_done(future=send_goal_future, timeout_sec=5.0):
        node.get_logger().error("Timeout waiting for goal acceptance")
        return False

    goal_handle = send_goal_future.result()
    if not goal_handle.accepted:
        node.get_logger().error("Goal rejected by action server")
        return False

    node.get_logger().info("Goal accepted, waiting for result...")

    result_future = goal_handle.get_result_async()
    if not _wait_future_done(future=result_future, timeout_sec=action_timeout_sec):
        node.get_logger().error(
            f"Timeout waiting for action result ({action_timeout_sec}s)"
        )
        goal_handle.cancel_goal_async()
        return False

    result = result_future.result().result
    if result.success:
        node.get_logger().info("Action completed successfully")
        return True

    node.get_logger().error(f"Action failed: {result.error_message}")
    return False


def _skip_if_already_at_hover(*, node, hover_pose: PoseStamped, ee_x: float, ee_y: float, ee_z: float) -> bool:
    """EE 已接近悬停位姿（<2cm）则跳过 moveL 直接返回成功。"""
    hx = float(hover_pose.pose.position.x)
    hy = float(hover_pose.pose.position.y)
    hz = float(hover_pose.pose.position.z)
    d = math.sqrt((ee_x - hx)**2 + (ee_y - hy)**2 + (ee_z - hz)**2)
    if d < 0.02:
        node.get_logger().info(
            f"EE already at hover (dist={d*1000:.0f}mm), skipping final moveL"
        )
        return True
    return False


"""old atomic_actions: execute_move_to."""
def execute_move_to(*, node, object_name: str) -> bool:
    """
    远场：持续视觉跟踪，目标偏差大则取消旧 goal 重发
    近场：锁定最后可信位姿，停止视觉跟踪，进入固定偏移悬停
    """
    deadline = time.monotonic() + float(node.move_to_tracking_timeout_sec)

    last_valid_pose: PoseStamped | None = None
    locked_pose: PoseStamped | None = None
    active_motion = None

    while time.monotonic() < deadline:
        latest_pose = _get_object_pose_in_base(node=node, object_name=object_name)
        if node.use_predicted_pose:
            if latest_pose is not None:
                last_valid_pose = latest_pose
        else:
            if latest_pose is not None:
                if last_valid_pose is None:
                    last_valid_pose = latest_pose
                else:
                    jump = _distance_xyz(
                        latest_pose.pose.position,
                        last_valid_pose.pose.position,
                    )
                    if jump <= float(node.move_to_pose_jump_reject):
                        last_valid_pose = latest_pose
                    else:
                        node.get_logger().warn(
                            f"Reject unstable pose jump for '{object_name}': {jump:.3f} m"
                        )

        if last_valid_pose is None:
            time.sleep(float(node.move_to_poll_sec))
            continue

        ee_pose = _get_current_ee_pose_in_base(node=node)
        if ee_pose is None:
            if active_motion is not None:
                _cancel_active_goal(node=node, active_motion=active_motion)
            return False

        obj_x = float(last_valid_pose.pose.position.x)
        obj_y = float(last_valid_pose.pose.position.y)
        obj_z = float(last_valid_pose.pose.position.z)
        ee_x = float(ee_pose.pose.position.x)
        ee_y = float(ee_pose.pose.position.y)
        ee_z = float(ee_pose.pose.position.z)
        xy_dist = _distance_xy_xyz_vals(ee_x, ee_y, obj_x, obj_y)
        near_z = ee_z <= (obj_z + float(node.move_to_lock_z_margin))

        if xy_dist < float(node.move_to_lock_xy_thresh) or near_z:
            locked_pose = last_valid_pose
            node._locked_object_poses[object_name] = locked_pose
            node.get_logger().info(
                f"Locked final pose for '{object_name}' "
                f"at ({obj_x:.3f}, {obj_y:.3f}, {obj_z:.3f}), "
                f"xy_dist={xy_dist:.3f}, near_z={near_z}"
            )

            if active_motion is not None:
                _cancel_active_goal(node=node, active_motion=active_motion)
                active_motion = None

            final_hover_pose = _build_move_to_hover_pose(
                node=node,
                object_pose_in_base=locked_pose,
            )
            if _skip_if_already_at_hover(node=node, hover_pose=final_hover_pose,
                                          ee_x=ee_x, ee_y=ee_y, ee_z=ee_z):
                return True
            return call_execute_pose_action(
                node=node,
                action_client=node.action_client,
                target_pose=final_hover_pose,
                action_timeout_sec=float(node.move_to_final_hover_timeout_sec),
            )

        desired_pose = _build_move_to_hover_pose(
            node=node,
            object_pose_in_base=last_valid_pose,
        )

        if active_motion is None:
            node.get_logger().info(
                f"moveTo tracking: send initial goal for '{object_name}'"
            )
            active_motion = _send_execute_pose_goal_nonblocking(
                node=node,
                target_pose=desired_pose,
            )
            if active_motion is None:
                return False
        else:
            old_target = active_motion["target_pose"]
            delta = _distance_xyz(
                desired_pose.pose.position,
                old_target.pose.position,
            )
            if delta > float(node.move_to_replan_pos_thresh):
                node.get_logger().info(
                    f"moveTo tracking: target updated by {delta:.3f} m, replan"
                )
                _cancel_active_goal(node=node, active_motion=active_motion)
                active_motion = _send_execute_pose_goal_nonblocking(
                    node=node,
                    target_pose=desired_pose,
                )
                if active_motion is None:
                    return False
            else:
                result_future = active_motion["result_future"]
                if result_future.done():
                    result_wrap = result_future.result()
                    if result_wrap is None or not result_wrap.result.success:
                        node.get_logger().error(
                            f"moveTo tracking: active goal failed for '{object_name}'"
                        )
                        return False
                    ee_pose2 = _get_current_ee_pose_in_base(node=node)
                    if ee_pose2 is not None:
                        ex2 = float(ee_pose2.pose.position.x)
                        ey2 = float(ee_pose2.pose.position.y)
                        ez2 = float(ee_pose2.pose.position.z)
                        xy2 = _distance_xy_xyz_vals(ex2, ey2, obj_x, obj_y)
                        nz2 = ez2 <= (obj_z + float(node.move_to_lock_z_margin))
                        if xy2 < float(node.move_to_lock_xy_thresh) or nz2:
                            locked_pose = last_valid_pose
                            node._locked_object_poses[object_name] = locked_pose
                            node.get_logger().info(
                                f"Locked final pose for '{object_name}' "
                                f"at ({obj_x:.3f}, {obj_y:.3f}, {obj_z:.3f}), "
                                f"xy_dist={xy2:.3f}, near_z={nz2}"
                            )
                            final_hover_pose = _build_move_to_hover_pose(
                                node=node,
                                object_pose_in_base=locked_pose,
                            )
                            if _skip_if_already_at_hover(node=node, hover_pose=final_hover_pose,
                                                          ee_x=ex2, ee_y=ey2, ee_z=ez2):
                                return True
                            return call_execute_pose_action(
                                node=node,
                                action_client=node.action_client,
                                target_pose=final_hover_pose,
                                action_timeout_sec=float(node.move_to_final_hover_timeout_sec),
                            )
                    active_motion = _send_execute_pose_goal_nonblocking(
                        node=node,
                        target_pose=desired_pose,
                    )
                    if active_motion is None:
                        return False

        time.sleep(float(node.move_to_poll_sec))

    if active_motion is not None:
        _cancel_active_goal(node=node, active_motion=active_motion)

    node.get_logger().error(
        f"moveTo tracking timeout for '{object_name}' after "
        f"{node.move_to_tracking_timeout_sec:.2f}s"
    )
    return False
# new atomic_actions->execute_move_to, 逻辑同上，细节略有调整。
def execute_move_to_new(*, node, object_name: str) -> bool:
    """
    远场：持续视觉跟踪，目标偏差大则取消旧 goal 重发
    近场：锁定最后可信位姿，停止视觉跟踪，进入固定偏移悬停
    """
    deadline = time.monotonic() + float(node.move_to_tracking_timeout_sec)

    last_valid_pose: PoseStamped | None = None
    locked_pose: PoseStamped | None = None
    active_motion = None

    while time.monotonic() < deadline:
        latest_pose = _get_object_pose_in_base(node=node, object_name=object_name)
        if node.use_predicted_pose:
            if latest_pose is not None:
                last_valid_pose = latest_pose
        else:
            if latest_pose is not None:
                if last_valid_pose is None:
                    last_valid_pose = latest_pose
                else:
                    jump = _distance_xyz(
                        latest_pose.pose.position,
                        last_valid_pose.pose.position,
                    )
                    if jump <= float(node.move_to_pose_jump_reject):
                        last_valid_pose = latest_pose
                    else:
                        node.get_logger().warn(
                            f"Reject unstable pose jump for '{object_name}': {jump:.3f} m"
                        )

        if last_valid_pose is None:
            time.sleep(float(node.move_to_poll_sec))
            continue

        ee_pose = _get_current_ee_pose_in_base(node=node)
        if ee_pose is None:
            if active_motion is not None:
                _cancel_active_goal(node=node, active_motion=active_motion)
            return False
        obj_x = float(last_valid_pose.pose.position.x)
        obj_y = float(last_valid_pose.pose.position.y)
        obj_z = float(last_valid_pose.pose.position.z)
        ee_x = float(ee_pose.pose.position.x)
        ee_y = float(ee_pose.pose.position.y)
        ee_z = float(ee_pose.pose.position.z)
        xy_dist = _distance_xy_xyz_vals(ee_x, ee_y, obj_x, obj_y)
        near_z = ee_z <= (obj_z + float(node.move_to_lock_z_margin))

        if xy_dist < float(node.move_to_lock_xy_thresh) or near_z:
            locked_pose = last_valid_pose
            node._locked_object_poses[object_name] = locked_pose
            #记录锁定物体位姿
            node.get_logger().info(
                f"Locked final pose for '{object_name}' "
                f"at ({obj_x:.3f}, {obj_y:.3f}, {obj_z:.3f}), "
                f"xy_dist={xy_dist:.3f}, near_z={near_z}"
            )

            if active_motion is not None:
                _cancel_active_goal(node=node, active_motion=active_motion)
                active_motion = None

            final_hover_pose = _build_move_to_hover_pose(
                node=node,
                object_pose_in_base=locked_pose,
            )
            if _skip_if_already_at_hover(node=node, hover_pose=final_hover_pose,
                                          ee_x=ee_x, ee_y=ee_y, ee_z=ee_z):
                return True
            return call_execute_pose_action(
                node=node,
                action_client=node.action_client,
                target_pose=final_hover_pose,
                action_timeout_sec=float(node.move_to_final_hover_timeout_sec),
            )

        desired_pose = _build_move_to_hover_pose(
            node=node,
            object_pose_in_base=last_valid_pose,
        )

        if active_motion is None:
            node.get_logger().info(
                f"moveTo tracking: send initial goal for '{object_name}'"
            )
            active_motion = _send_execute_pose_goal_nonblocking(
                node=node,
                target_pose=desired_pose,
            )
            if active_motion is None:
                return False
        else:
            old_target = active_motion["target_pose"]
            delta = _distance_xyz(
                desired_pose.pose.position,
                old_target.pose.position,
            )
            if delta > float(node.move_to_replan_pos_thresh):
                node.get_logger().info(
                    f"moveTo tracking: target updated by {delta:.3f} m, replan"
                )
                _cancel_active_goal(node=node, active_motion=active_motion)
                active_motion = _send_execute_pose_goal_nonblocking(
                    node=node,
                    target_pose=desired_pose,
                )
                if active_motion is None:
                    return False
            else:
                result_future = active_motion["result_future"]
                if result_future.done():
                    result_wrap = result_future.result()
                    if result_wrap is None or not result_wrap.result.success:
                        node.get_logger().error(
                            f"moveTo tracking: active goal failed for '{object_name}'"
                        )
                        return False
                    ee_pose2 = _get_current_ee_pose_in_base(node=node)
                    if ee_pose2 is not None:
                        ex2 = float(ee_pose2.pose.position.x)
                        ey2 = float(ee_pose2.pose.position.y)
                        ez2 = float(ee_pose2.pose.position.z)
                        xy2 = _distance_xy_xyz_vals(ex2, ey2, obj_x, obj_y)
                        nz2 = ez2 <= (obj_z + float(node.move_to_lock_z_margin))
                        if xy2 < float(node.move_to_lock_xy_thresh) or nz2:
                            locked_pose = last_valid_pose
                            node._locked_object_poses[object_name] = locked_pose
                            node.get_logger().info(
                                f"Locked final pose for '{object_name}' "
                                f"at ({obj_x:.3f}, {obj_y:.3f}, {obj_z:.3f}), "
                                f"xy_dist={xy2:.3f}, near_z={nz2}"
                            )
                            final_hover_pose = _build_move_to_hover_pose(
                                node=node,
                                object_pose_in_base=locked_pose,
                            )
                            if _skip_if_already_at_hover(node=node, hover_pose=final_hover_pose,
                                                          ee_x=ex2, ee_y=ey2, ee_z=ez2):
                                return True
                            return call_execute_pose_action(
                                node=node,
                                action_client=node.action_client,
                                target_pose=final_hover_pose,
                                action_timeout_sec=float(node.move_to_final_hover_timeout_sec),
                            )
                    active_motion = _send_execute_pose_goal_nonblocking(
                        node=node,
                        target_pose=desired_pose,
                    )
                    if active_motion is None:
                        return False

        time.sleep(float(node.move_to_poll_sec))

    if active_motion is not None:
        _cancel_active_goal(node=node, active_motion=active_motion)

    node.get_logger().error(
        f"moveTo tracking timeout for '{object_name}' after "
        f"{node.move_to_tracking_timeout_sec:.2f}s"
    )
    return False



def execute_release(*, node) -> bool:
    """release：张开夹爪 → 抬升。"""
    node.get_logger().info("Release: opening gripper (release)...")
    msg = Bool()
    msg.data = False
    node.gripper_pub.publish(msg)
    time.sleep(float(node.gripper_cmd_delay_sec))
    node.get_logger().info("Release completed.")

    lift_dist = float(node.move_to_height_offset)
    try:
        ee_tf = node.tf_buffer.lookup_transform(
            "base_link",
            "right_arm_flange_link",
            Time(),
            timeout=Duration(seconds=1.0),
        )
        lift_pose = PoseStamped()
        lift_pose.header.frame_id = "base_link"
        lift_pose.header.stamp = node.get_clock().now().to_msg()
        lift_pose.pose.position.x = float(ee_tf.transform.translation.x)
        lift_pose.pose.position.y = float(ee_tf.transform.translation.y)
        lift_pose.pose.position.z = float(ee_tf.transform.translation.z) + float(
            lift_dist
        )
        lift_pose.pose.orientation.x = float(ee_tf.transform.rotation.x)
        lift_pose.pose.orientation.y = float(ee_tf.transform.rotation.y)
        lift_pose.pose.orientation.z = float(ee_tf.transform.rotation.z)
        lift_pose.pose.orientation.w = float(ee_tf.transform.rotation.w)
    except Exception as e:
        node.get_logger().error(
            f"Release: failed to lookup TF (base_link->right_arm_flange_link) for lift: {e}"
        )
        return False

    node.get_logger().info(
        node._green(
            f"Release: lifting up by {lift_dist:.3f}m to z={lift_pose.pose.position.z:.3f}"
        )
    )
    if not call_execute_pose_action(
        node=node,
        action_client=node.action_client,
        target_pose=lift_pose,
        action_timeout_sec=float(node.action_timeout_sec),
    ):
        return False
    node.get_logger().info(
        node._green("Release done, arm stays at lifted position.")
    )
    return True


def execute_grip(*, node, object_name: str) -> bool:
    """
    grip：张开夹爪 → 下探到物体高度 → 闭合夹爪 → 抬升。
    """
    node.get_logger().info(node._green("Grip: first open the gripper..."))
    msg = Bool()
    msg.data = False
    node.gripper_pub.publish(msg)
    time.sleep(float(node.gripper_cmd_delay_sec))

    pose_stamped = node._locked_object_poses.pop(object_name, None)
    if pose_stamped is not None:
        node.get_logger().info(f"Grip: using locked pose for '{object_name}'")
    else:
        pose_stamped = _get_object_pose_in_base(node=node, object_name=object_name)
    if pose_stamped is None:
        return False

    target_pose = PoseStamped()
    target_pose.header.frame_id = "base_link"
    target_pose.header.stamp = node.get_clock().now().to_msg()
    target_pose.pose.position.x = float(pose_stamped.pose.position.x)
    target_pose.pose.position.y = float(pose_stamped.pose.position.y)
    target_pose.pose.position.z = float(pose_stamped.pose.position.z) - 0.16
    grip_z_min = float(getattr(node, 'grip_z_clamp', 0.14))
    if target_pose.pose.position.z < grip_z_min:
        target_pose.pose.position.z = grip_z_min
        node.get_logger().warn(
            f"Grip: object '{object_name}' is too low, clamping z to {grip_z_min:.3f}m"
        )

    try:
        ee_tf = node.tf_buffer.lookup_transform(
            "base_link",
            "right_arm_flange_link",
            Time(),
            timeout=Duration(seconds=1.0),
        )
        target_pose.pose.orientation.x = float(ee_tf.transform.rotation.x)
        target_pose.pose.orientation.y = float(ee_tf.transform.rotation.y)
        target_pose.pose.orientation.z = float(ee_tf.transform.rotation.z)
        target_pose.pose.orientation.w = float(ee_tf.transform.rotation.w)
    except Exception as e:
        node.get_logger().warn(
            f"Failed to lookup transform from 'base_link' to 'right_arm_flange_link' for orientation: {e}. "
            "Falling back to ee_down_orientation."
        )
        ox, oy, oz, ow = node.ee_down_orientation
        target_pose.pose.orientation.x = ox
        target_pose.pose.orientation.y = oy
        target_pose.pose.orientation.z = oz
        target_pose.pose.orientation.w = ow

    node.get_logger().info(
        "Grip: moving down to object height 0.10m "
        f"({target_pose.pose.position.x:.3f}, "
        f"{target_pose.pose.position.y:.3f}, {target_pose.pose.position.z:.3f})"
    )
    if not call_execute_pose_action(
        node=node,
        action_client=node.action_client,
        target_pose=target_pose,
        action_timeout_sec=float(node.action_timeout_sec),
    ):
        return False

    node.get_logger().info("Grip: closing gripper (grip)...")
    msg.data = True
    node.gripper_pub.publish(msg)
    time.sleep(float(node.gripper_cmd_delay_sec))
    node.get_logger().info("Grip completed.")

    lift_dist = float(node.move_to_height_offset)
    lift_pose = PoseStamped()
    lift_pose.header.frame_id = "base_link"
    lift_pose.header.stamp = node.get_clock().now().to_msg()
    lift_pose.pose.position.x = float(target_pose.pose.position.x)
    lift_pose.pose.position.y = float(target_pose.pose.position.y)
    lift_pose.pose.position.z = float(target_pose.pose.position.z) + float(lift_dist)
    lift_pose.pose.orientation = target_pose.pose.orientation

    node.get_logger().info(
        node._green(
            f"Grip: lifting up by {lift_dist:.3f}m to z={lift_pose.pose.position.z:.3f}"
        )
    )
    if not call_execute_pose_action(
        node=node,
        action_client=node.action_client,
        target_pose=lift_pose,
        action_timeout_sec=float(node.action_timeout_sec),
    ):
        return False

    return True


def execute_grasp(*, node, grasp_timeout_sec: float, min_score: float) -> bool:
    """
    grasp: 基于 GraspNet 抓取候选执行完整抓取流程。
    1. 等待有效的 GraspNet 抓取候选
    2. 移动到最佳抓取姿态上方（hover）
    3. 下探到抓取姿态
    4. 闭合夹爪
    5. 抬升
    """
    node.get_logger().info(
        node._green(
            f"Grasp: waiting for GraspNet candidate "
            f"(timeout={grasp_timeout_sec}s, min_score={min_score})"
        )
    )

    best = node.grasp_manager.wait_for_grasp(
        timeout_sec=grasp_timeout_sec,
        min_score=min_score,
    )
    if best is None:
        node.get_logger().error("Grasp: no valid grasp candidate found")
        return False

    node.get_logger().info(
        f"Grasp: using best candidate "
        f"score={best.score:.3f} "
        f"pos=({best.pose.position.x:.3f}, {best.pose.position.y:.3f}, {best.pose.position.z:.3f})"
    )

    grasp_pose = PoseStamped()
    grasp_pose.header.frame_id = best.header.frame_id or "base_link"
    grasp_pose.header.stamp = node.get_clock().now().to_msg()
    grasp_pose.pose = best.pose

    hover_z_offset = float(node.move_to_height_offset)
    hover_pose = PoseStamped()
    hover_pose.header.frame_id = grasp_pose.header.frame_id
    hover_pose.header.stamp = node.get_clock().now().to_msg()
    hover_pose.pose.position.x = float(grasp_pose.pose.position.x)
    hover_pose.pose.position.y = float(grasp_pose.pose.position.y)
    hover_pose.pose.position.z = float(grasp_pose.pose.position.z) + hover_z_offset
    try:
        ee_tf = node.tf_buffer.lookup_transform(
            "base_link",
            "right_arm_flange_link",
            Time(),
            timeout=Duration(seconds=1.0),
        )
        hover_pose.pose.orientation.x = float(ee_tf.transform.rotation.x)
        hover_pose.pose.orientation.y = float(ee_tf.transform.rotation.y)
        hover_pose.pose.orientation.z = float(ee_tf.transform.rotation.z)
        hover_pose.pose.orientation.w = float(ee_tf.transform.rotation.w)
    except Exception:
        ox, oy, oz, ow = node.ee_down_orientation
        hover_pose.pose.orientation.x = ox
        hover_pose.pose.orientation.y = oy
        hover_pose.pose.orientation.z = oz
        hover_pose.pose.orientation.w = ow

    node.get_logger().info(
        node._green(
            f"Grasp: moving to hover above grasp "
            f"({hover_pose.pose.position.x:.3f}, "
            f"{hover_pose.pose.position.y:.3f}, {hover_pose.pose.position.z:.3f})"
        )
    )
    if not call_execute_pose_action(
        node=node,
        action_client=node.action_client,
        target_pose=hover_pose,
        action_timeout_sec=float(node.action_timeout_sec),
    ):
        return False

    grasp_pose.pose.orientation = hover_pose.pose.orientation
    z_min = float(getattr(node, 'grip_z_clamp', 0.14))
    if grasp_pose.pose.position.z < z_min:
        grasp_pose.pose.position.z = z_min
        node.get_logger().warn(
            f"Grasp: grasp pose too low, clamping z to {z_min:.3f}m"
        )

    node.get_logger().info(
        node._green(
            f"Grasp: moving down to grasp pose "
            f"z={grasp_pose.pose.position.z:.3f}"
        )
    )
    if not call_execute_pose_action(
        node=node,
        action_client=node.action_client,
        target_pose=grasp_pose,
        action_timeout_sec=float(node.action_timeout_sec),
    ):
        return False

    node.get_logger().info("Grasp: closing gripper...")
    msg = Bool()
    msg.data = True
    node.gripper_pub.publish(msg)
    time.sleep(float(node.gripper_cmd_delay_sec))

    lift_pose = PoseStamped()
    lift_pose.header.frame_id = "base_link"
    lift_pose.header.stamp = node.get_clock().now().to_msg()
    lift_pose.pose.position.x = float(grasp_pose.pose.position.x)
    lift_pose.pose.position.y = float(grasp_pose.pose.position.y)
    lift_pose.pose.position.z = float(grasp_pose.pose.position.z) + float(hover_z_offset)
    lift_pose.pose.orientation = grasp_pose.pose.orientation

    node.get_logger().info(
        node._green(
            f"Grasp: lifting up to z={lift_pose.pose.position.z:.3f}"
        )
    )
    if not call_execute_pose_action(
        node=node,
        action_client=node.action_client,
        target_pose=lift_pose,
        action_timeout_sec=float(node.action_timeout_sec),
    ):
        return False

    node.get_logger().info(node._green("Grasp completed."))
    return True

