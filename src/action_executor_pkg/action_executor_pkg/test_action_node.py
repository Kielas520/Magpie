
#!/usr/bin/env python3
"""Test action client: send two ExecutePose goals separated by a delay.

Usage: run this node after the action server is available.
Example: python3 test_action_node.py --delay 2.0
"""

import time
import argparse

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from magpie_interfaces.action import ExecutePose
from geometry_msgs.msg import PoseStamped, Point, Quaternion, Pose


class TestActionClient(Node):
	def __init__(self):
		super().__init__('test_action_client')
		self._action_client = ActionClient(self, ExecutePose, '/execute_pose')

	def send_goal_async(self, pose: PoseStamped):
		if not self._action_client.wait_for_server(timeout_sec=5.0):
			self.get_logger().error('Action server `/execute_pose` not available.')
			return

		goal_msg = ExecutePose.Goal()
		goal_msg.target_pose = pose

		self._action_client.send_goal_async(goal_msg)
		self.get_logger().info('Goal sent asynchronously')


def make_pose_stamped(x, y, z, qx=0.0, qy=0.0, qz=0.0, qw=1.0, frame_id='map'):
	ps = PoseStamped()
	ps.header.frame_id = frame_id
	# leave stamp zero; server may fill or ignore it
	ps.pose.position = Point(x=x, y=y, z=z)
	ps.pose.orientation = Quaternion(x=qx, y=qy, z=qz, w=qw)
	return ps


def main():
	parser = argparse.ArgumentParser()
	parser.add_argument('--delay', '-d', type=float, default=1.0, help='Seconds between sending pose1 and pose2')
	args = parser.parse_args()

	rclpy.init()
	client = TestActionClient()

	try:
		pose1 = make_pose_stamped(0.552, -0.027, 1.647,0.649, 0.009, 0.758, -0.064)
		pose2 = make_pose_stamped(0.633, -0.398, 1.080,0.649, 0.009, 0.758, -0.064)

		client.get_logger().info(f'Sending pose1: {pose1.pose.position.x}, {pose1.pose.position.y}, {pose1.pose.position.z}')
		client.send_goal_async(pose1)

		client.get_logger().info(f'Waiting {args.delay} seconds before sending pose2')
		time.sleep(args.delay)

		client.get_logger().info(f'Sending pose2: {pose2.pose.position.x}, {pose2.pose.position.y}, {pose2.pose.position.z}')
		client.send_goal_async(pose2)

		# Allow some time for actions to process
		time.sleep(2.0)

	finally:
		client.destroy_node()
		rclpy.shutdown()


if __name__ == '__main__':
	main()

