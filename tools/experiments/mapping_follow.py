#!/usr/bin/env python3
"""Follow a precomputed route with pure pursuit and record map growth.

The route file is a two-column CSV in world coordinates (same frame as the
Gazebo spawn point). The node drives in the odometry frame, so pass the spawn
offset with --origin. This is a mapping validation tool, not a competition
node; it stops if the laser sees an obstacle inside the safety margin.

Usage:
    python3 scripts/mapping_follow.py --path outputs/mapping-route/loop.csv \
        --origin -6 -13 --csv outputs/mapping-selftest/loop_drive.csv
"""

import argparse
from pathlib import Path
import csv
import json
import math
import os
import signal
import threading
import time

import numpy as np
import rclpy
from PIL import Image
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
import tf2_ros
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class RouteFollower(Node):
    def __init__(self, path, origin, csv_path, speed, lookahead, guard=0.35,
                 timeout=420.0, truth=False, gates=None, start_nearest=False,
                 stuck_seconds=8.0, slam=False, spawn=(-6.0, -13.0),
                 lawn_guard=True):
        super().__init__('mapping_follow')
        raw = [(x - origin[0], y - origin[1]) for x, y in path]
        # Densify: pure pursuit needs points every ~10 cm, not just corners.
        self.path = [raw[0]]
        for (ax, ay), (bx, by) in zip(raw, raw[1:]):
            steps = max(1, int(math.hypot(bx - ax, by - ay) / 0.10))
            for k in range(1, steps + 1):
                self.path.append((ax + (bx - ax) * k / steps,
                                  ay + (by - ay) * k / steps))
        self.csv_path = csv_path
        self.speed = speed
        self.lookahead = lookahead
        self.guard = guard
        self.timeout = timeout
        self.gates = gates
        self.gate_index = 0
        self.in_gate = False
        self.truth = None
        self.use_truth = truth
        self.use_slam = slam
        self.spawn = spawn
        self.lawn_guard = lawn_guard
        self.lawn_hits = 0
        self.lawn_masks = self.load_lawn_masks() if lawn_guard else None
        if slam:
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.scan = None
        self.odom = None
        self.map = None
        self.publisher = self.create_publisher(Twist, '/round2/cmd_vel', 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        if truth:
            self.create_subscription(ModelStates, '/model_states', self.on_models, 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(
            OccupancyGrid, '/map', self.on_map,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.timer = self.create_timer(0.1, self.tick)
        self.csv_file = open(csv_path, 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(['t', 'x', 'y', 'yaw', 'v', 'w', 'front_min',
                           'map_w', 'map_h', 'known', 'travel', 'index', 'goal_dist'])
        self.travel = 0.0
        self.start_nearest = start_nearest
        self.stuck_seconds = stuck_seconds
        self.stuck_mark = None
        self.stuck_last = None
        self.escape_until = 0.0
        self.escapes = 0
        self.last_pose = None
        self.goal = self.path[-1]
        self.index = 0
        if start_nearest:
            best, at = math.inf, 0
            for i, (px, py) in enumerate(self.path):
                d = math.hypot(px - path[0][0], py - path[0][1])
                if d < best:
                    best, at = d, i
            # nearest to the first path point is not what we want; use truth pose
            # once available in tick (see below)
            self.pending_nearest = True
        else:
            self.pending_nearest = False
        self.last_log = 0.0
        self.finished = False
        self.started = None

    def on_scan(self, message):
        self.scan = message

    def on_odom(self, message):
        self.odom = message

    def on_map(self, message):
        self.map = message

    def on_models(self, message):
        if 'smart_car' in message.name:
            i = message.name.index('smart_car')
            pose = message.pose[i]
            self.truth = (pose.position.x, pose.position.y,
                          yaw_from_quaternion(pose.orientation))

    def load_lawn_masks(self):
        texture = Path('/home/jerry/SmartCar/22round2/src/gazebo/'
                       'smart_car_description/worlds/my_ground_plane/materials/'
                       'textures/campus_map.png')
        bits = np.asarray(Image.open(texture).convert('RGB')).astype(int)
        th, tw = bits.shape[:2]
        res, x0, y0 = 0.05, -30.0, -20.0
        w, h = 1200, 800
        xs = x0 + (np.arange(w) + 0.5) * res
        ys = y0 + (np.arange(h) + 0.5) * res
        u = ((xs + 30.0) / 60.0 * tw).astype(int).clip(0, tw - 1)
        v = ((1.0 - (ys + 20.0) / 40.0) * th).astype(int).clip(0, th - 1)
        rgb = bits[v[:, None], u[None, :]]
        r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
        green = (g > r + 15) & (g > b + 15) & (g > 60)
        water = (b > r + 30) & (b > g + 20) & (b > 90)
        from scipy.ndimage import binary_erosion
        # only trigger when clearly inside the no-go area (avoid boundary false positives)
        green = binary_erosion(green, iterations=3)
        water = binary_erosion(water, iterations=2)
        self.get_logger().info(
            f'lawn guard armed: green {int(green.sum())} water {int(water.sum())}')
        return green | water

    def on_lawn(self, x, y):
        if self.lawn_masks is None:
            return False
        i = int((x + 30.0) / 0.05)
        j = int((y + 20.0) / 0.05)
        if 0 <= j < self.lawn_masks.shape[0] and 0 <= i < self.lawn_masks.shape[1]:
            return bool(self.lawn_masks[j, i])
        return False

    def pose(self):
        if self.use_slam:
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time(),
                                                     timeout=Duration(seconds=0.1))
                t = tf.transform
                return (t.translation.x + self.spawn[0],
                        t.translation.y + self.spawn[1],
                        yaw_from_quaternion(t.rotation))
            except Exception:
                return None
        if self.use_truth:
            return self.truth
        if self.odom is None:
            return None
        return (self.odom.pose.pose.position.x, self.odom.pose.pose.position.y,
                yaw_from_quaternion(self.odom.pose.pose.orientation))

    def front_min(self):
        if self.scan is None:
            return math.inf
        best = math.inf
        for index, distance in enumerate(self.scan.ranges):
            angle = self.scan.angle_min + index * self.scan.angle_increment
            angle = math.remainder(angle, 2.0 * math.pi)
            if abs(angle) <= math.radians(25.0) and math.isfinite(distance):
                best = min(best, distance)
        return best

    def closest_index(self, x, y):
        # Only look a limited distance ahead. A loop returns to its own start,
        # so a global nearest-point search would jump to the last point.
        best, at = math.inf, self.index
        stop = min(len(self.path), self.index + 200)
        for i in range(self.index, stop):
            d = math.hypot(self.path[i][0] - x, self.path[i][1] - y)
            if d < best:
                best, at = d, i
        return at

    def carrot(self, x, y):
        i = self.closest_index(x, y)
        for j in range(i, len(self.path)):
            if math.hypot(self.path[j][0] - x, self.path[j][1] - y) >= self.lookahead:
                return self.path[j], j
        return self.path[-1], len(self.path) - 1

    def stop(self, result):
        self.publish(0.0, 0.0)
        pose = self.pose()
        width, height, known = (self.map.info.width, self.map.info.height,
                                sum(1 for v in self.map.data if v >= 0)) if self.map else (0, 0, 0)
        summary = {'result': result, 'travel': round(self.travel, 2),
                   'map_w': width, 'map_h': height, 'known': known}
        if pose:
            summary.update({'x': round(pose[0], 2), 'y': round(pose[1], 2)})
        with open(self.csv_path + '.json', 'w') as handle:
            json.dump(summary, handle)
        self.get_logger().info(f'route finished: {summary}')
        self.finished = True
        rclpy.shutdown()
        # make sure the process really exits even if rclpy keeps threads alive
        threading.Timer(1.0, lambda: os.kill(os.getpid(), signal.SIGTERM)).start()

    def publish(self, v, w):
        self.command = Twist()
        self.command.linear.x = v
        self.command.angular.z = w
        self.publisher.publish(self.command)

    def tick(self):
        if self.finished:
            self.publish(0.0, 0.0)
            return
        if self.scan is None or self.pose() is None:
            self.publish(0.0, 0.0)
            return
        x, y, yaw = self.pose()
        if self.pending_nearest:
            best, at = math.inf, 0
            for i, (px, py) in enumerate(self.path):
                d = math.hypot(px - x, py - y)
                if d < best:
                    best, at = d, i
            self.index = at
            self.pending_nearest = False
            self.get_logger().info(f'start nearest index {at} dist {best:.2f}')
        if self.started is None:
            self.started = time.monotonic()
            self.last_pose = (x, y)
        self.travel += math.hypot(x - self.last_pose[0], y - self.last_pose[1])
        self.last_pose = (x, y)
        now = time.monotonic()
        if self.escape_until > now:
            self.publish(-0.12, 0.0)
            return
        if self.stuck_mark is None:
            self.stuck_mark = now
            self.stuck_last = (x, y)
        elif now - self.stuck_mark > self.stuck_seconds:
            moved = math.hypot(x - self.stuck_last[0], y - self.stuck_last[1])
            if moved < 0.12:
                if self.escapes < 2:
                    self.escapes += 1
                    self.escape_until = now + 2.2
                    self.stuck_mark = now
                    self.stuck_last = (x, y)
                    self.get_logger().warn(
                        f'stuck: reverse escape {self.escapes} at ({x:.2f},{y:.2f})')
                    self.publish(-0.12, 0.0)
                    return
                return self.stop('stuck')
            self.stuck_mark = now
            self.stuck_last = (x, y)
        goal_dist = math.hypot(self.goal[0] - x, self.goal[1] - y)
        if self.index >= len(self.path) - 40 and goal_dist < 0.40:
            return self.stop('reached')
        if time.monotonic() - self.started > self.timeout:
            return self.stop('timeout')
        front = self.front_min()
        if front < self.guard:
            return self.stop(f'blocked front={front:.2f}')
        # Door gates: aim at a point beyond the door centre and creep through.
        if self.gate_index < len(self.gates):
            gx, gy, dx, dy = self.gates[self.gate_index]
            along = (x - gx) * dx + (y - gy) * dy
            dist = math.hypot(gx - x, gy - y)
            if along > 1.2 and dist > 1.2:
                self.gate_index += 1
                self.in_gate = False
        if self.gate_index < len(self.gates):
            gx, gy, dx, dy = self.gates[self.gate_index]
            dist = math.hypot(gx - x, gy - y)
            along = (x - gx) * dx + (y - gy) * dy
            if dist < 3.0 and along < 1.2:
                self.in_gate = True
                tx, ty = gx + dx * 1.5, gy + dy * 1.5
                alpha = math.remainder(math.atan2(ty - y, tx - x) - yaw, 2.0 * math.pi)
                speed = 0.08
                w = 2.0 * speed * math.sin(alpha) / max(0.6, dist)
                limit = speed / 0.60
                w = max(-limit, min(limit, w))
                self.publish(speed, w)
                if time.monotonic() - self.last_log > 0.5:
                    self.last_log = time.monotonic()
                    self.get_logger().info(
                        f'GATE {self.gate_index} dist={dist:.2f} along={along:.2f} '
                        f'alpha={math.degrees(alpha):.0f} w={w:.3f}')
                return
        (tx, ty), index = self.carrot(x, y)
        self.index = index
        alpha = math.atan2(ty - y, tx - x) - yaw
        alpha = math.remainder(alpha, 2.0 * math.pi)
        # Slow down when the carrot is far off the heading; pure pursuit yaw.
        speed = self.speed * max(0.55, 1.0 - 0.6 * abs(alpha) / math.pi)
        w = 2.0 * speed * math.sin(alpha) / max(self.lookahead, 0.3)
        limit = speed / 0.60
        w = max(-limit, min(limit, w))
        self.publish(speed, w)
        if time.monotonic() - self.last_log > 0.5:
            self.last_log = time.monotonic()
            width, height, known = (self.map.info.width, self.map.info.height,
                                    sum(1 for v in self.map.data if v >= 0)) if self.map else (0, 0, 0)
            self.csv.writerow([round(time.monotonic(), 1), round(x, 2), round(y, 2),
                               round(yaw, 3), round(speed, 2), round(w, 3),
                               round(front, 2), width, height, known,
                               round(self.travel, 2), index, round(goal_dist, 2)])
            self.csv_file.flush()
            self.get_logger().info(
                f'x={x:.2f} y={y:.2f} yaw={math.degrees(yaw):.0f} '
                f'front={front:.2f} goal={goal_dist:.2f} '
                f'map={width}x{height} known={known} travel={self.travel:.1f}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--path', required=True)
    parser.add_argument('--origin', nargs=2, type=float, default=[0.0, 0.0])
    parser.add_argument('--csv', default='outputs/mapping-selftest/loop_drive.csv')
    parser.add_argument('--speed', type=float, default=0.20)
    parser.add_argument('--lookahead', type=float, default=0.80)
    parser.add_argument('--guard', type=float, default=0.35)
    parser.add_argument('--timeout', type=float, default=420.0)
    parser.add_argument('--gate', action='append', default=[],
                        help='x,y,dx,dy door gate; dx,dy is the through direction')
    parser.add_argument('--start-nearest', action='store_true')
    parser.add_argument('--stuck-seconds', type=float, default=8.0)
    parser.add_argument('--slam', action='store_true', help='use SLAM map TF instead of ground truth')
    parser.add_argument('--no-lawn-guard', dest='lawn_guard', action='store_false',
                        help='disable no-go (lawn/water) guard')
    parser.add_argument('--spawn', nargs=2, type=float, default=[-6.0, -13.0])
    parser.add_argument('--truth', action='store_true',
                        help='track the Gazebo ground-truth pose (test harness only)')
    args = parser.parse_args()
    route = [tuple(map(float, line.split(',')))
             for line in open(args.path).read().splitlines()
             if line and not line.startswith('x,')]
    rclpy.init()
    gates = [tuple(float(v) for v in g.split(',')) for g in args.gate]
    node = RouteFollower(route, args.origin, args.csv, args.speed, args.lookahead,
                         guard=args.guard, timeout=args.timeout, truth=args.truth, gates=gates)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.publish(0.0, 0.0)
        node.csv_file.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
