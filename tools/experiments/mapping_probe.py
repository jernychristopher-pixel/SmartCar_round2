#!/usr/bin/env python3
"""Drive a short L-shaped mapping pass and log what the map learns.

This is a validation tool, not a competition node. It publishes to
/round2/cmd_vel (the adapter applies the official limits) and refuses to keep
driving when the laser sees something close in front.

Usage:
    python3 scripts/mapping_probe.py --csv outputs/mapping-selftest/drive.csv
"""

import argparse
import csv
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy)
from sensor_msgs.msg import LaserScan


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class MappingProbe(Node):
    def __init__(self, csv_path):
        super().__init__('mapping_probe')
        self.csv_path = csv_path
        self.scan = None
        self.odom = None
        self.map = None
        self.command = Twist()
        self.publisher = self.create_publisher(Twist, '/round2/cmd_vel', 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.timer = self.create_timer(0.1, self.tick)
        self.csv_file = open(csv_path, 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(['t', 'state', 'x', 'y', 'yaw', 'v', 'w',
                           'front_min', 'map_w', 'map_h', 'known', 'travel'])
        self.state = 'WAIT'
        self.state_since = None
        self.start_pose = None
        self.last_pose = None
        self.travel = 0.0
        self.yaw_accum = 0.0
        self.last_yaw = None
        self.last_log = 0.0
        self.result = {'result': 'timeout'}
        self.finished = False

    # -- subscriptions -----------------------------------------------------
    def on_scan(self, message):
        self.scan = message

    def on_odom(self, message):
        self.odom = message

    def on_map(self, message):
        self.map = message

    # -- helpers -----------------------------------------------------------
    def front_min(self):
        if self.scan is None:
            return math.inf
        message = self.scan
        count = len(message.ranges)
        best = math.inf
        for index, distance in enumerate(message.ranges):
            angle = message.angle_min + index * message.angle_increment
            angle = math.remainder(angle, 2.0 * math.pi)
            if abs(angle) <= math.radians(25.0) and math.isfinite(distance):
                best = min(best, distance)
        return best

    def pose(self):
        if self.odom is None:
            return None
        return (self.odom.pose.pose.position.x,
                self.odom.pose.pose.position.y,
                yaw_from_quaternion(self.odom.pose.pose.orientation))

    def map_stats(self):
        if self.map is None:
            return (0, 0, 0)
        data = self.map.data
        known = sum(1 for value in data if value >= 0)
        return (self.map.info.width, self.map.info.height, known)

    def publish(self, linear, angular):
        self.command.linear.x = linear
        self.command.angular.z = angular
        self.publisher.publish(self.command)

    def stop(self, result):
        self.publish(0.0, 0.0)
        self.result = {'result': result, 'travel': round(self.travel, 3)}
        pose = self.pose()
        if pose is not None:
            self.result.update({'x': round(pose[0], 3), 'y': round(pose[1], 3),
                                'yaw': round(pose[2], 3)})
        width, height, known = self.map_stats()
        self.result.update({'map_w': width, 'map_h': height, 'known': known})
        with open(self.csv_path + '.json', 'w') as handle:
            json.dump(self.result, handle)
        self.get_logger().info(f'probe finished: {self.result}')
        self.finished = True

    # -- control -----------------------------------------------------------
    def tick(self):
        if self.finished:
            self.publish(0.0, 0.0)
            return
        now = time.monotonic()
        pose = self.pose()
        if self.scan is None or pose is None:
            self.publish(0.0, 0.0)
            return
        if self.start_pose is None:
            self.start_pose = pose
            self.last_pose = pose
            self.state_since = now
            self.last_yaw = pose[2]

        # integrate travel and unwrapped heading
        dx = pose[0] - self.last_pose[0]
        dy = pose[1] - self.last_pose[1]
        self.travel += math.hypot(dx, dy)
        self.last_pose = pose
        self.yaw_accum += math.remainder(pose[2] - self.last_yaw, 2.0 * math.pi)
        self.last_yaw = pose[2]

        front = self.front_min()
        elapsed = now - self.state_since
        speed = 0.12
        yaw_rate = 0.18

        if self.state == 'WAIT':
            self.publish(0.0, 0.0)
            if elapsed > 2.0:
                self.go('FWD1', now)
        elif self.state == 'FWD1':
            if front < 0.75:
                return self.stop('blocked FWD1')
            self.publish(speed, 0.0)
            if self.travel >= 0.80:
                self.go('TURN_R', now)
        elif self.state == 'TURN_R':
            if front < 0.55:
                return self.stop('blocked TURN_R')
            self.publish(speed, -yaw_rate)
            if abs(self.yaw_accum - self.turn_start) >= math.radians(90.0):
                self.go('FWD2', now)
        elif self.state == 'FWD2':
            if front < 0.75:
                return self.stop('blocked FWD2')
            self.publish(speed, 0.0)
            if self.travel - self.leg_start >= 1.50:
                self.go('TURN_L', now)
        elif self.state == 'TURN_L':
            if front < 0.55:
                return self.stop('blocked TURN_L')
            self.publish(speed, yaw_rate)
            if self.yaw_accum - self.turn_start >= math.radians(90.0):
                self.go('FWD3', now)
        elif self.state == 'FWD3':
            if front < 0.75:
                return self.stop('blocked FWD3')
            self.publish(speed, 0.0)
            if self.travel - self.leg_start >= 1.00:
                self.stop('completed')
        elif self.state == 'DONE':
            self.publish(0.0, 0.0)

        if elapsed > 30.0 and self.state not in ('WAIT', 'DONE'):
            return self.stop(f'timeout in {self.state}')

        if now - self.last_log > 0.5:
            self.last_log = now
            width, height, known = self.map_stats()
            self.csv.writerow([round(now, 2), self.state, round(pose[0], 3),
                               round(pose[1], 3), round(pose[2], 3),
                               self.command.linear.x, self.command.angular.z,
                               round(front, 2), width, height, known,
                               round(self.travel, 2)])
            self.csv_file.flush()
            self.get_logger().info(
                f'{self.state} x={pose[0]:.2f} y={pose[1]:.2f} '
                f'yaw={math.degrees(pose[2]):.0f} front={front:.2f} '
                f'map={width}x{height} known={known}')

    def go(self, state, now):
        self.state = state
        self.state_since = now
        self.turn_start = self.yaw_accum
        self.leg_start = self.travel


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--csv', default='outputs/mapping-selftest/drive.csv')
    args = parser.parse_args()
    rclpy.init()
    node = MappingProbe(args.csv)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.publish(0.0, 0.0)
        node.csv_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
