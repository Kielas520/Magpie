#!/usr/bin/env python3
"""
VLM 检测 → RViz 可视化 测试脚本。

用法:
  # 激活 workspace 后直接运行（VLM 会调用远程 4090 上的模型）：
  python3 vlm_test_sim.py test_image.jpg "找到桌子上的物体" --calib ./calibration.json

流程:
  1. 读入本地图片 → 调用 VLM 获得 bbox
  2. bbox 中心 + 深度 → 相机坐标 (camera_link)
  3. 标定文件 → 相机坐标 → 基座坐标 (base_link)
  4. 发布 /object_pose/target → calibration_visualizer 在 RViz 中显示

依赖:
  - 在 workspace 根目录执行（确保 vlm_engine_pkg 可导入）
  - 标定 JSON 文件（手眼标定结果）
"""

import argparse
import json
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation as R

import rclpy
from rclpy.node import Node
from std_msgs.msg import Header
from geometry_msgs.msg import Point, Pose, Quaternion
from magpie_interfaces.msg import ObjectPose, ObjectPoseArray

# ── VLM ────────────────────────────────────────────────────────────────
from vlm_engine_pkg.vlm_core.chatbot import ChatBot
from vlm_engine_pkg.vlm_core.config import llm_configs
from vlm_engine_pkg.vlm_core.vis import draw_bbox


# ── 工具函数 ──────────────────────────────────────────────────────────

def pixel_to_camera(u, v, depth_m, fx, fy, cx, cy):
    """像素坐标 → 相机坐标系 3D 点。"""
    x = (u - cx) * depth_m / fx
    y = (v - cy) * depth_m / fy
    z = depth_m
    return np.array([x, y, z])


def camera_to_base(p_cam, calib):
    """相机坐标 → 基座坐标，使用标定矩阵。

    calib 中的 position/orientation 是 camera_link 在 base_link 下的位姿。
    即: P_base = R * P_cam + T
    """
    pos = np.array(calib['position'], dtype=float)
    q = calib['orientation']  # [x, y, z, w]
    R_mat = R.from_quat(q).as_matrix()
    return R_mat @ p_cam + pos


# ── 主节点 ────────────────────────────────────────────────────────────

class VlmTestNode(Node):
    """读入图片 → VLM 检测 → 发布 /object_pose/target (base_link 系)"""

    def __init__(self, *, img_path, prompt, calib,
                 depth_m, fx, fy, cx, cy, base_frame='base_link'):
        super().__init__('vlm_test_node')

        self._base_frame = base_frame
        self._calib = calib
        self._pub = self.create_publisher(ObjectPoseArray, '/object_pose/target', 10)

        # ── 读图 ─────────────────────────────────────────────────────
        self.get_logger().info(f'Reading image: {img_path}')
        img_bgr = cv2.imread(img_path)
        if img_bgr is None:
            self.get_logger().error(f'Cannot read image: {img_path}')
            return
        h, w = img_bgr.shape[:2]
        self.get_logger().info(f'Image size: {w}x{h}')

        # ── Step 1: VLM ──────────────────────────────────────────────
        self.get_logger().info(f'Calling VLM: "{prompt}"')
        bot = ChatBot(llm_configs['qwen3-vl-30b-instruct-4090'])

        _, buffer = cv2.imencode('.jpg', img_bgr)
        img_b64 = __import__('base64').b64encode(buffer).decode('utf-8')
        result_text = bot.chat(prompt, img_b64, json_mode=True)
        result = json.loads(result_text)

        self.get_logger().info(
            f'VLM result:\n{json.dumps(result, ensure_ascii=False, indent=2)}'
        )

        # 显示带 bbox 的图片
        debug_img = draw_bbox(img_bgr, result, prompt, None, 1000.0)
        cv2.imshow('VLM Detection', debug_img)
        cv2.waitKey(100)

        # ── Step 2: bbox → 3D (camera) → base ───────────────────────
        objs = result.get('objs', {})
        if not objs:
            self.get_logger().error('No objects detected by VLM')
            return

        pose_array = ObjectPoseArray()
        pose_array.header.frame_id = self._base_frame
        pose_array.header.stamp = self.get_clock().now().to_msg()

        for obj_name, bbox in objs.items():
            # bbox 解析
            x1_raw, y1_raw, x2_raw, y2_raw = bbox
            if max(bbox) <= 1000:
                x1 = int(x1_raw * w / 1000.0)
                y1 = int(y1_raw * h / 1000.0)
                x2 = int(x2_raw * w / 1000.0)
                y2 = int(y2_raw * h / 1000.0)
            else:
                x1, y1, x2, y2 = [int(v) for v in bbox]

            u = (x1 + x2) / 2.0
            v = (y1 + y2) / 2.0

            # camera_link 坐标
            p_cam = pixel_to_camera(u, v, depth_m, fx, fy, cx, cy)

            # base_link 坐标
            p_base = camera_to_base(p_cam, calib)

            self.get_logger().info(
                f'[{obj_name}] pixel=({u:.0f},{v:.0f}) '
                f'→ camera=({p_cam[0]:.3f},{p_cam[1]:.3f},{p_cam[2]:.3f}) '
                f'→ base=({p_base[0]:.3f},{p_base[1]:.3f},{p_base[2]:.3f})'
            )

            obj_pose = ObjectPose()
            obj_pose.header.stamp = self.get_clock().now().to_msg()
            obj_pose.header.frame_id = self._base_frame
            obj_pose.item = obj_name
            obj_pose.pose.position.x = float(p_base[0])
            obj_pose.pose.position.y = float(p_base[1])
            obj_pose.pose.position.z = float(p_base[2])
            obj_pose.pose.orientation.w = 1.0

            pose_array.objects.append(obj_pose)

        # 发布
        self._pub.publish(pose_array)
        self.get_logger().info(
            f'Published {len(pose_array.objects)} object(s) to '
            f'/object_pose/target in frame {self._base_frame}'
        )


# ── 入口 ──────────────────────────────────────────────────────────────

def main():
    parser = argparse.ArgumentParser(description='VLM detection → RViz test')
    parser.add_argument('image', help='Path to test image')
    parser.add_argument('prompt', nargs='?',
                        default='找到画面中的物体，输出名称和bbox',
                        help='VLM prompt')
    parser.add_argument('--calib', required=True,
                        help='Path to calibration JSON')
    parser.add_argument('--depth', type=float, default=0.5,
                        help='Manual depth in meters (no depth map)')
    parser.add_argument('--fx', type=float, default=600.0)
    parser.add_argument('--fy', type=float, default=600.0)
    parser.add_argument('--cx', type=float, default=640.0)
    parser.add_argument('--cy', type=float, default=360.0)
    args = parser.parse_args()

    with open(args.calib) as f:
        calib = json.load(f)

    rclpy.init()
    node = VlmTestNode(
        img_path=args.image,
        prompt=args.prompt,
        calib=calib,
        depth_m=args.depth,
        fx=args.fx, fy=args.fy,
        cx=args.cx, cy=args.cy,
    )
    rclpy.spin_once(node, timeout_sec=0.5)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
