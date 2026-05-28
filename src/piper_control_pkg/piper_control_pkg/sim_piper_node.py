#!/usr/bin/env python3
"""
sim_piper_node: 仿真 Piper 控制节点

在 RViz 中显示 Piper 机械臂自动移动到目标位姿。
纯 Python 实现，无外部依赖（只用 math 标准库）。

用法:
  替换 full_pipeline 中的 piper_control_node 为这个节点，
  或在已有系统上单独运行。

  需要先启动 RViz + robot_state_publisher 来显示机械臂模型。
"""

import math
import time
import xml.etree.ElementTree as ET
from copy import deepcopy

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.duration import Duration

from geometry_msgs.msg import PoseStamped, TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from baige_interfaces.action import ExecutePose

# ── 工具函数 ───────────────────────────────────────────────────────────

def mat4_identity():
    return [
        [1, 0, 0, 0],
        [0, 1, 0, 0],
        [0, 0, 1, 0],
        [0, 0, 0, 1],
    ]

def mat4_multiply(a, b):
    """4x4 矩阵乘法"""
    result = [[0]*4 for _ in range(4)]
    for i in range(4):
        for k in range(4):
            aik = a[i][k]
            if aik == 0:
                continue
            for j in range(4):
                result[i][j] += aik * b[k][j]
    return result

def rpy_to_rot_mat(r, p, y):
    """RPY (rad) → 3x3 rotation matrix"""
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    return [
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp,   cp*sr,            cp*cr]
    ]

def rot_mat_to_mat4(rot, x=0, y=0, z=0):
    """3x3 rotation + translation → 4x4"""
    return [
        [rot[0][0], rot[0][1], rot[0][2], x],
        [rot[1][0], rot[1][1], rot[1][2], y],
        [rot[2][0], rot[2][1], rot[2][2], z],
        [0, 0, 0, 1],
    ]

def axis_angle_to_rot(axis, angle):
    """绕单位向量 axis 旋转 angle 弧度的 3x3 矩阵"""
    ux, uy, uz = axis
    c = math.cos(angle)
    s = math.sin(angle)
    v = 1 - c
    return [
        [c + ux*ux*v,    ux*uy*v - uz*s,  ux*uz*v + uy*s],
        [uy*ux*v + uz*s,  c + uy*uy*v,    uy*uz*v - ux*s],
        [uz*ux*v - uy*s,  uz*uy*v + ux*s,  c + uz*uz*v]
    ]

def quat_to_rot_mat(qx, qy, qz, qw):
    """四元数 → 3x3 旋转矩阵"""
    xx, xy, xz, xw = qx*qx, qx*qy, qx*qz, qx*qw
    yy, yz, yw = qy*qy, qy*qz, qy*qw
    zz, zw = qz*qz, qz*qw
    return [
        [1 - 2*(yy+zz),   2*(xy - zw),    2*(xz + yw)],
        [2*(xy + zw),     1 - 2*(xx+zz),  2*(yz - xw)],
        [2*(xz - yw),     2*(yz + xw),    1 - 2*(xx+yy)],
    ]

def mat3x3_to_euler(R):
    """3x3 旋转矩阵 → (roll, pitch, yaw)"""
    sy = math.sqrt(R[0][0]**2 + R[1][0]**2)
    singular = sy < 1e-6
    if not singular:
        return (math.atan2(R[2][1], R[2][2]),
                math.atan2(-R[2][0], sy),
                math.atan2(R[1][0], R[0][0]))
    else:
        return (math.atan2(-R[1][2], R[1][1]),
                math.atan2(-R[2][0], sy), 0.0)

def mat4_get_pos(m):
    return [m[0][3], m[1][3], m[2][3]]

def mat4_get_rot(m):
    return [[m[0][0], m[0][1], m[0][2]],
            [m[1][0], m[1][1], m[1][2]],
            [m[2][0], m[2][1], m[2][2]]]

# ── URDF 解析 ──────────────────────────────────────────────────────────

def parse_urdf_joints(urdf_path):
    """从 URDF 提取关节链，返回 joint 列表"""
    tree = ET.parse(urdf_path)
    root = tree.getroot()

    joints = []
    for joint in root.findall('joint'):
        if joint.get('type') == 'fixed':
            continue
        origin = joint.find('origin')
        xyz = [float(x) for x in origin.get('xyz', '0 0 0').split()]
        rpy = [float(x) for x in origin.get('rpy', '0 0 0').split()]
        axis_xyz = joint.find('axis').get('xyz', '0 0 1')
        axis = [float(x) for x in axis_xyz.split()]
        lim = joint.find('limit')
        joints.append({
            'name': joint.get('name'),
            'xyz': xyz,
            'rpy': rpy,
            'axis': axis,
            'lower': float(lim.get('lower')) if lim is not None else -math.pi,
            'upper': float(lim.get('upper')) if lim is not None else math.pi,
        })
    return joints


def forward_kinematics(joints, angles):
    """给定关节角 (rad)，返回末端 4x4 齐次变换矩阵"""
    T = mat4_identity()
    for j, q in zip(joints, angles):
        # 关节原点变换（父级中的位置）
        rot_origin = rpy_to_rot_mat(*j['rpy'])
        T_j = rot_mat_to_mat4(rot_origin, *j['xyz'])
        # 沿关节轴旋转
        rot_q = axis_angle_to_rot(j['axis'], q)
        T_q = rot_mat_to_mat4(rot_q)
        T = mat4_multiply(T, T_j)
        T = mat4_multiply(T, T_q)
    return T


def inverse_kinematics(joints, target_pose_mat, q_init=None,
                       max_iter=200, tol=1e-4, step=0.5, damping=1.0):
    """
    阻尼最小二乘法 IK。
    target_pose_mat: 4x4 目标位姿矩阵 (base_link 系)
    返回: 6 个关节角列表
    """
    n = len(joints)
    q = q_init if q_init is not None else [0.0] * n

    target_pos = mat4_get_pos(target_pose_mat)
    target_rot = mat4_get_rot(target_pose_mat)

    for iteration in range(max_iter):
        T_cur = forward_kinematics(joints, q)
        cur_pos = mat4_get_pos(T_cur)
        cur_rot = mat4_get_rot(T_cur)

        # 位置误差
        dx = [target_pos[i] - cur_pos[i] for i in range(3)]

        # 方向误差（轴角表示）
        R_err = mat4_multiply(target_rot, [
            [cur_rot[0][0], cur_rot[0][1], cur_rot[0][2], 0],
            [cur_rot[1][0], cur_rot[1][1], cur_rot[1][2], 0],
            [cur_rot[2][0], cur_rot[2][1], cur_rot[2][2], 0],
        ])
        # 等效轴角
        dr = [0.0, 0.0, 0.0]
        # 从旋转矩阵中提取旋转向量近似
        dr[0] = R_err[2][1] - R_err[1][2]
        dr[1] = R_err[0][2] - R_err[2][0]
        dr[2] = R_err[1][0] - R_err[0][1]

        # 总误差
        err = [dx[0], dx[1], dx[2], dr[0], dr[1], dr[2]]
        err_norm = math.sqrt(sum(e*e for e in err))

        # 计算雅可比矩阵 (6×n)
        eps = 1e-4
        J = [[0.0]*n for _ in range(6)]
        for i in range(n):
            q_plus = q.copy()
            q_plus[i] += eps
            T_plus = forward_kinematics(joints, q_plus)
            p_plus = mat4_get_pos(T_plus)
            r_plus = mat4_get_rot(T_plus)

            # 位置雅可比
            for j in range(3):
                J[j][i] = (p_plus[j] - cur_pos[j]) / eps

            # 方向雅可比
            R_plus = r_plus
            R_diff_mat = [
                [R_plus[0][0] - cur_rot[0][0], R_plus[0][1] - cur_rot[0][1], R_plus[0][2] - cur_rot[0][2]],
                [R_plus[1][0] - cur_rot[1][0], R_plus[1][1] - cur_rot[1][1], R_plus[1][2] - cur_rot[1][2]],
                [R_plus[2][0] - cur_rot[2][0], R_plus[2][1] - cur_rot[2][1], R_plus[2][2] - cur_rot[2][2]],
            ]
            J[3][i] = (R_diff_mat[2][1] - R_diff_mat[1][2]) / (2 * eps)
            J[4][i] = (R_diff_mat[0][2] - R_diff_mat[2][0]) / (2 * eps)
            J[5][i] = (R_diff_mat[1][0] - R_diff_mat[0][1]) / (2 * eps)

        # DLS: dq = J^T (J J^T + λ² I)⁻¹ e
        # 先计算 J J^T (6×6)
        JJT = [[0.0]*6 for _ in range(6)]
        for i in range(6):
            for j_ in range(6):
                s = 0.0
                for k in range(n):
                    s += J[i][k] * J[j_][k]
                JJT[i][j_] = s

        # 加阻尼
        for i in range(6):
            JJT[i][i] += damping * damping

        # 解线性方程 JJT * x = e
        # 高斯消元 (6x6 很简单)
        aug = [JJT[i] + [err[i]] for i in range(6)]
        for col in range(6):
            # 选主元
            max_row = max(range(col, 6), key=lambda r: abs(aug[r][col]))
            aug[col], aug[max_row] = aug[max_row], aug[col]
            pivot = aug[col][col]
            if abs(pivot) < 1e-12:
                continue
            for j in range(col, 7):
                aug[col][j] /= pivot
            for row in range(6):
                if row != col:
                    factor = aug[row][col]
                    for j in range(col, 7):
                        aug[row][j] -= factor * aug[col][j]

        x = [aug[i][6] for i in range(6)]

        # dq = J^T * x
        dq = [0.0]*n
        for i in range(n):
            s = 0.0
            for j in range(6):
                s += J[j][i] * x[j]
            dq[i] = s

        # 更新 q（带步长和限位）
        for i in range(n):
            dq_i = dq[i] * step
            # 幅度限幅
            max_dq = 0.5
            if abs(dq_i) > max_dq:
                dq_i = math.copysign(max_dq, dq_i)
            q[i] += dq_i
            # 关节限位
            if q[i] < joints[i]['lower']:
                q[i] = joints[i]['lower']
            elif q[i] > joints[i]['upper']:
                q[i] = joints[i]['upper']

        if err_norm < tol:
            break

    return q


# ── ROS 节点 ───────────────────────────────────────────────────────────

class SimPiperNode(Node):
    """仿真 Piper 节点。接收 /execute_pose 目标，在 RViz 中显示运动。"""

    def __init__(self):
        super().__init__('sim_piper_node')

        self.declare_parameter('urdf_path',
            '/home/tsingtech/piper_ros/src/piper_description/urdf/piper_description.urdf')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('ee_frame', 'right_arm_flange_link')
        self.declare_parameter('interp_steps', 50)   # 轨迹插值步数
        self.declare_parameter('interp_dt', 0.05)     # 每步间隔（秒）

        urdf_path = self.get_parameter('urdf_path').value
        self._base_frame = self.get_parameter('base_frame').value
        self._ee_frame = self.get_parameter('ee_frame').value
        self._steps = self.get_parameter('interp_steps').value
        self._dt = self.get_parameter('interp_dt').value

        # 解析 URDF
        self._joints = parse_urdf_joints(urdf_path)
        self._joint_names = [j['name'] for j in self._joints]
        self.get_logger().info(
            f'Loaded {len(self._joints)} joints: {self._joint_names}')

        # 当前关节角（初始为 0）
        self._q_current = [0.0] * len(self._joints)

        # TF 广播器
        self._tf_broadcaster = TransformBroadcaster(self)

        # Action server
        self._cb_group = ReentrantCallbackGroup()
        self._action_server = ActionServer(
            self, ExecutePose, '/execute_pose',
            execute_callback=self._execute_pose_cb,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.REJECT,
            callback_group=self._cb_group,
        )

        # 定时发布 joint_states（让 RViz 实时更新）
        self._js_pub = self.create_publisher(JointState, '/joint_states', 10)

        # 当前插值目标（用于定时器回调）
        self._interp_targets = []  # [(time, q_list), ...]
        self._interp_running = False
        self._js_timer = self.create_timer(self._dt, self._publish_joint_states)

        self.get_logger().info('SimPiperNode started')

    def _publish_joint_states(self):
        """发布 joint_states + TF。如果有插值目标则渐进移动。"""
        if self._interp_targets:
            next_t, next_q = self._interp_targets[0]
            now = self.get_clock().now()
            if now >= next_t:
                self._q_current = next_q
                self._interp_targets.pop(0)
                if not self._interp_targets:
                    self._interp_running = False

        # 发布 joint states
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = self._joint_names
        js.position = self._q_current
        self._js_pub.publish(js)

        # 发布 EE TF
        T_ee = forward_kinematics(self._joints, self._q_current)
        t = TransformStamped()
        t.header.stamp = js.header.stamp
        t.header.frame_id = self._base_frame
        t.child_frame_id = self._ee_frame
        t.transform.translation.x = T_ee[0][3]
        t.transform.translation.y = T_ee[1][3]
        t.transform.translation.z = T_ee[2][3]
        # 从旋转矩阵转四元数
        R = mat4_get_rot(T_ee)
        trace = R[0][0] + R[1][1] + R[2][2]
        if trace > 0:
            s = 0.5 / math.sqrt(trace + 1)
            t.transform.rotation.w = 0.25 / s
            t.transform.rotation.x = (R[2][1] - R[1][2]) * s
            t.transform.rotation.y = (R[0][2] - R[2][0]) * s
            t.transform.rotation.z = (R[1][0] - R[0][1]) * s
        else:
            if R[0][0] > R[1][1] and R[0][0] > R[2][2]:
                s = 2 * math.sqrt(1 + R[0][0] - R[1][1] - R[2][2])
                t.transform.rotation.w = (R[2][1] - R[1][2]) / s
                t.transform.rotation.x = 0.25 * s
                t.transform.rotation.y = (R[0][1] + R[1][0]) / s
                t.transform.rotation.z = (R[0][2] + R[2][0]) / s
            elif R[1][1] > R[2][2]:
                s = 2 * math.sqrt(1 + R[1][1] - R[0][0] - R[2][2])
                t.transform.rotation.w = (R[0][2] - R[2][0]) / s
                t.transform.rotation.x = (R[0][1] + R[1][0]) / s
                t.transform.rotation.y = 0.25 * s
                t.transform.rotation.z = (R[1][2] + R[2][1]) / s
            else:
                s = 2 * math.sqrt(1 + R[2][2] - R[0][0] - R[1][1])
                t.transform.rotation.w = (R[1][0] - R[0][1]) / s
                t.transform.rotation.x = (R[0][2] + R[2][0]) / s
                t.transform.rotation.y = (R[1][2] + R[2][1]) / s
                t.transform.rotation.z = 0.25 * s
        self._tf_broadcaster.sendTransform(t)

    async def _execute_pose_cb(self, goal_handle):
        """接收 PoseStamped 目标，解 IK，生成插值轨迹。"""
        target: PoseStamped = goal_handle.request.target_pose
        result = ExecutePose.Result()

        self.get_logger().info(
            f'IK target: ({target.pose.position.x:.3f}, '
            f'{target.pose.position.y:.3f}, {target.pose.position.z:.3f})')

        # 构建目标 4x4 矩阵
        q = target.pose.orientation
        R_target = quat_to_rot_mat(q.x, q.y, q.z, q.w)
        T_target = rot_mat_to_mat4(R_target, target.pose.position.x,
                                    target.pose.position.y, target.pose.position.z)

        # IK
        try:
            q_sol = inverse_kinematics(self._joints, T_target, self._q_current)
        except Exception as e:
            self.get_logger().error(f'IK failed: {e}')
            result.success = False
            result.error_message = str(e)
            goal_handle.succeed()
            return result

        # 生成插值轨迹
        n = len(self._q_current)
        targets = []
        for i in range(self._steps):
            t = (i + 1) / self._steps
            interp_q = [self._q_current[j] + (q_sol[j] - self._q_current[j]) * t
                       for j in range(n)]
            targets.append((self.get_clock().now() + Duration(
                seconds=self._dt * (i + 1)), interp_q))

        self._interp_targets = targets
        self._interp_running = True

        self.get_logger().info(f'IK solved, moving in {self._steps} steps')
        result.success = True
        result.error_message = ''
        goal_handle.succeed()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = SimPiperNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        executor.remove_node(node)
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
