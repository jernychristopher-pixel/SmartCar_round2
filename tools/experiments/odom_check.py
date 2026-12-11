#!/usr/bin/env python3
"""Drive straight for a fixed time and compare wheel odometry with Gazebo truth."""
import json
import math
import time

import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Check(Node):
    def __init__(self):
        super().__init__('odom_check')
        self.odom = None
        self.truth = None
        self.pub = self.create_publisher(Twist, '/round2/cmd_vel', 1)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(ModelStates, '/model_states', self.on_models, 10)

    def on_odom(self, m):
        p = m.pose.pose
        self.odom = (p.position.x, p.position.y, yaw(p.orientation))

    def on_models(self, m):
        if 'smart_car' in m.name:
            i = m.name.index('smart_car')
            p = m.pose[i]
            self.truth = (p.position.x, p.position.y, yaw(p.orientation))


rclpy.init()
node = Check()
while (node.odom is None or node.truth is None) and rclpy.ok():
    rclpy.spin_once(node, timeout_sec=0.1)
start_odom, start_truth = node.odom, node.truth
command = Twist()
command.linear.x = 0.18
deadline = time.monotonic() + 8.0
while time.monotonic() < deadline:
    node.pub.publish(command)
    rclpy.spin_once(node, timeout_sec=0.05)
node.pub.publish(Twist())
for _ in range(30):
    rclpy.spin_once(node, timeout_sec=0.05)
result = {
    'start_odom': [round(v, 3) for v in start_odom],
    'start_truth': [round(v, 3) for v in start_truth],
    'end_odom': [round(v, 3) for v in node.odom],
    'end_truth': [round(v, 3) for v in node.truth],
    'odom_delta': [round(node.odom[0] - start_odom[0], 3), round(node.odom[1] - start_odom[1], 3)],
    'truth_delta': [round(node.truth[0] - start_truth[0], 3), round(node.truth[1] - start_truth[1], 3)],
}
result['odom_dist'] = round(math.hypot(*result['odom_delta']), 3)
result['truth_dist'] = round(math.hypot(*result['truth_delta']), 3)
result['scale'] = round(result['odom_dist'] / result['truth_dist'], 3) if result['truth_dist'] else None
print(json.dumps(result, indent=2))
node.destroy_node(); rclpy.shutdown()
