#!/usr/bin/env python3
"""Test-bench only: log Gazebo ground-truth pose to CSV for compliance checks.

The competition nodes never use this data; it exists so that after a mapping
run we can verify the vehicle never entered a no-go area (lawn / water /
football pitch).
"""
import argparse
import csv
import math

import rclpy
from gazebo_msgs.msg import ModelStates
from rclpy.node import Node


class TruthLogger(Node):
    def __init__(self, out):
        super().__init__('truth_logger')
        self.out = out
        self.file = open(out, 'w', newline='')
        self.csv = csv.writer(self.file)
        self.csv.writerow(['t', 'x', 'y', 'yaw'])
        self.create_subscription(ModelStates, '/model_states', self.on_models, 10)
        self.get_logger().info(f'logging ground truth to {out} (test bench only)')

    def on_models(self, msg):
        if 'smart_car' not in msg.name:
            return
        i = msg.name.index('smart_car')
        p = msg.pose[i]
        q = p.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        now = self.get_clock().now().nanoseconds * 1e-9
        self.csv.writerow([round(now, 3), round(p.position.x, 3),
                           round(p.position.y, 3), round(yaw, 3)])
        self.file.flush()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    rclpy.init()
    node = TruthLogger(args.out)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
