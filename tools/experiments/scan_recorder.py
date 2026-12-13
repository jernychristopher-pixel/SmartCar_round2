#!/usr/bin/env python3
"""Record raw /scan messages with odom poses for offline pose-graph mapping.

Saves a compressed npz: ranges (uint16, mm, 0 = invalid), odom poses (x, y, yaw)
at the scan timestamp and the fixed angle table. Offline mapping then rebuilds a
globally consistent map without relying on online SLAM drift.
"""

import math
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ScanRecorder(Node):
    def __init__(self):
        super().__init__('scan_recorder')
        self.declare_parameter('output', '/home/jerry/SmartCar/22round2-solution/maps/recordings/scans.npz')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.ranges = []
        self.poses = []
        self.stamps = []
        self.angles = None
        self.scans = 0
        self.dropped = 0
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_service(Trigger, '~/save', self.on_save)
        self.get_logger().info('scan recorder ready')

    def on_scan(self, msg):
        try:
            # Latest transform: odom->base is stamped slightly after the scan;
            # a scan-stamp lookup would extrapolate. The small lag is absorbed
            # by the offline pose graph.
            tf = self.buffer.lookup_transform(
                self.get_parameter('odom_frame').value,
                self.get_parameter('base_frame').value,
                Time(), timeout=Duration(seconds=0.1))
        except Exception:
            self.dropped += 1
            if self.dropped % 200 == 0:
                self.get_logger().warn(f'dropped {self.dropped} scans (no TF)')
            return
        r = np.asarray(msg.ranges, dtype=np.float64)
        mm = np.zeros(len(r), np.uint16)
        valid = np.isfinite(r) & (r > 0.0)
        mm[valid] = np.clip(r[valid] * 1000.0, 1, 65535).astype(np.uint16)
        if self.angles is None:
            self.angles = (msg.angle_min,
                           msg.angle_increment,
                           msg.range_min, msg.range_max)
        self.ranges.append(mm)
        t = tf.transform
        self.poses.append((t.translation.x, t.translation.y,
                           yaw(t.rotation)))
        self.stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
        self.scans += 1
        if self.scans % 500 == 0:
            self.get_logger().info(f'scans {self.scans}, dropped {self.dropped}')

    def on_save(self, request, response):
        if not self.ranges:
            response.success = False
            response.message = 'no scans'
            return response
        out = self.get_parameter('output').value
        np.savez_compressed(
            out, ranges=np.stack(self.ranges), poses=np.asarray(self.poses),
            stamps=np.asarray(self.stamps), angles=np.asarray(self.angles))
        response.success = True
        response.message = f'{len(self.ranges)} scans -> {out}'
        self.get_logger().info(response.message)
        return response


def main():
    rclpy.init()
    node = ScanRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
