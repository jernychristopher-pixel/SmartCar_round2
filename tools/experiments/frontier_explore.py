#!/usr/bin/env python3
"""Frontier-based autonomous exploration using only onboard sensors.

Localisation comes from the SLAM stack (`map -> base_footprint` TF), the
occupancy grid from `/map`; no Gazebo ground truth is used for control.
The vehicle drives slowly (0.18 m/s) for mapping quality, backs out when the
laser guard triggers, and keeps exploring until no reachable frontier is left
inside an optional region of interest.

Usage:
    python3 tools/experiments/frontier_explore.py \
        --csv outputs/explore_east.csv --time-budget 1500 \
        --region -6 30 -20 8
"""

import argparse
import csv
import heapq
import json
import math
import time

import numpy as np
import rclpy
import tf2_ros
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan

FREE_MAX = 20
OCC_MIN = 65


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class FrontierExplorer(Node):
    def __init__(self, csv_path, speed, lookahead, guard, time_budget,
                 region, robot_radius, debug):
        super().__init__('frontier_explorer')
        self.csv_path = csv_path
        self.speed = speed
        self.lookahead = lookahead
        self.guard = guard
        self.time_budget = time_budget
        self.region = region
        self.debug = debug
        self.robot_radius = robot_radius

        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.scan = None
        self.map_msg = None
        self.occupancy = None
        self.origin = None
        self.res = None
        self.width = 0
        self.height = 0
        self.traversable = None
        self.frontier_mask = None
        self.frontier_all = None
        self.blocked_cells = {}

        self.pose = None
        self.path = []
        self.path_index = 0
        self.target = None
        self.blacklist = {}
        self.visited = {}
        self.progress_ref = (0.0, 0.0, time.monotonic())
        self.last_pose = None
        self.started = time.monotonic()
        self.travel = 0.0
        self.finished = False
        self.escape_until = 0.0
        self.last_plan = 0.0
        self.fails = 0
        self.nudge_until = 0.0
        self.last_frontier_seen = time.monotonic()

        self.publisher = self.create_publisher(Twist, '/round2/cmd_vel', 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(
            OccupancyGrid, '/map', self.on_map,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.csv_file = open(csv_path, 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(['t', 'x', 'y', 'yaw', 'v', 'w', 'front',
                           'known_free', 'frontiers', 'travel'])
        self.timer = self.create_timer(0.2, self.tick)
        self.log = self.get_logger().info

    # ---- callbacks -----------------------------------------------------
    def on_scan(self, msg):
        self.scan = msg

    def on_map(self, msg):
        self.map_msg = msg

    def update_pose(self):
        try:
            tf = self.buffer.lookup_transform('map', 'base_footprint', Time(),
                                              timeout=Duration(seconds=0.1))
        except Exception:
            return None
        t = tf.transform
        return (t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation))

    def front_min(self):
        if self.scan is None:
            return math.inf
        best = math.inf
        for i, d in enumerate(self.scan.ranges):
            a = self.scan.angle_min + i * self.scan.angle_increment
            a = math.remainder(a, 2.0 * math.pi)
            if abs(a) <= math.radians(25.0) and math.isfinite(d):
                best = min(best, d)
        return best

    # ---- grid helpers --------------------------------------------------
    def refresh_grid(self):
        msg = self.map_msg
        if msg is None or msg.info.width == 0:
            return False
        info = msg.info
        self.origin = (info.origin.position.x, info.origin.position.y)
        self.res = info.resolution
        self.width, self.height = info.width, info.height
        data = np.asarray(msg.data, dtype=np.int16).reshape(self.height, self.width)
        free = (data >= 0) & (data < FREE_MAX)
        occ = data >= OCC_MIN
        unknown = data < 0
        radius = max(1, int(round(self.robot_radius / self.res)))
        yy, xx = np.mgrid[-radius:radius + 1, -radius:radius + 1]
        st = ((xx * xx + yy * yy) <= radius * radius)
        from scipy.ndimage import binary_dilation
        blocked = binary_dilation(occ | self.marked_blocked_mask(), structure=st)
        self.traversable = free & ~blocked
        near_unknown = binary_dilation(unknown, structure=np.ones((5, 5)))
        frontier = free & ~blocked & near_unknown
        self.frontier_all = frontier.copy()
        # apply blacklist / region
        if self.region:
            xmin, xmax, ymin, ymax = self.region
            xs = self.origin[0] + (np.arange(self.width) + 0.5) * self.res
            ys = self.origin[1] + (np.arange(self.height) + 0.5) * self.res
            gx = (xs[None, :] >= xmin) & (xs[None, :] <= xmax)
            gy = (ys[:, None] >= ymin) & (ys[:, None] <= ymax)
            frontier &= gx & gy
        self.frontier_mask = frontier
        return True

    def marked_blocked_mask(self):
        mask = np.zeros((self.height, self.width), bool)
        now = time.monotonic()
        for (i, j), until in list(self.blocked_cells.items()):
            if until < now:
                del self.blocked_cells[(i, j)]
                continue
            if 0 <= i < self.width and 0 <= j < self.height:
                mask[j, i] = True
        return mask

    def world_to_cell(self, x, y):
        return (int((x - self.origin[0]) / self.res),
                int((y - self.origin[1]) / self.res))

    def cell_to_world(self, i, j):
        return (self.origin[0] + (i + 0.5) * self.res,
                self.origin[1] + (j + 0.5) * self.res)

    # ---- planning ------------------------------------------------------
    def astar(self, start, goal, max_expand=120000):
        w, h = self.width, self.height
        tra = self.traversable
        if not (0 <= start[0] < w and 0 <= start[1] < h):
            return None
        if not tra[start[1], start[0]]:
            # snap start to nearest traversable cell
            best = None
            for r in range(1, 12):
                for dx in range(-r, r + 1):
                    for dy in range(-r, r + 1):
                        i, j = start[0] + dx, start[1] + dy
                        if 0 <= i < w and 0 <= j < h and tra[j, i]:
                            d = dx * dx + dy * dy
                            if best is None or d < best[0]:
                                best = (d, (i, j))
                if best:
                    start = best[1]
                    break
            if best is None:
                return None
        if not (0 <= goal[0] < w and 0 <= goal[1] < h) or not tra[goal[1], goal[0]]:
            return None
        open_heap = [(0.0, start)]
        cost = {start: 0.0}
        parent = {}
        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
        expanded = 0
        while open_heap and expanded < max_expand:
            _, cur = heapq.heappop(open_heap)
            expanded += 1
            if cur == goal:
                path = [cur]
                while cur in parent:
                    cur = parent[cur]
                    path.append(cur)
                return list(reversed(path))
            for dx, dy, s in moves:
                n = (cur[0] + dx, cur[1] + dy)
                if not (0 <= n[0] < w and 0 <= n[1] < h) or not tra[n[1], n[0]]:
                    continue
                if dx and dy:
                    if (not tra[cur[1], n[0]]) or (not tra[n[1], cur[0]]):
                        continue
                nc = cost[cur] + s
                if nc < cost.get(n, 1e18):
                    cost[n] = nc
                    parent[n] = cur
                    hh = math.hypot(n[0] - goal[0], n[1] - goal[1])
                    heapq.heappush(open_heap, (nc + hh, n))
        return None

    def choose_frontier(self):
        if self.frontier_mask is None or self.pose is None:
            return None
        mask = self.frontier_mask
        if not mask.any() and self.frontier_all is not None:
            mask = self.frontier_all
        from scipy.ndimage import label as nd_label
        lab, n = nd_label(mask, structure=np.ones((3, 3)))
        if n == 0:
            return None
        cx, cy = self.world_to_cell(self.pose[0], self.pose[1])
        x, y, yaw = self.pose
        clusters = []
        for k in range(1, n + 1):
            ys, xs = np.where(lab == k)
            if len(xs) < 1:
                continue
            gx = self.origin[0] + (xs.mean() + 0.5) * self.res
            gy = self.origin[1] + (ys.mean() + 0.5) * self.res
            dist = math.hypot(gx - x, gy - y)
            bearing = math.remainder(math.atan2(gy - y, gx - x) - yaw, 2 * math.pi)
            clusters.append((dist, abs(bearing), k, xs, ys))
        clusters.sort(key=lambda c: c[0])
        for front_only in (True, False):
            for dist, abearing, k, xs, ys in clusters[:30]:
                if front_only and abearing > 1.9:
                    continue
                order = np.argsort((xs - cx) ** 2 + (ys - cy) ** 2)
                for idx in order[:8]:
                    i, j = int(xs[idx]), int(ys[idx])
                    if self.blacklist.get((i, j), 0) > time.monotonic():
                        continue
                    if self.visited.get((i, j), 0) > time.monotonic():
                        continue
                    path = self.astar((cx, cy), (i, j))
                    if path and len(path) > 3:
                        return path
        return None

    # ---- motion --------------------------------------------------------
    def publish(self, v, w):
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.publisher.publish(cmd)

    def back_off(self, seconds=2.0):
        self.escape_until = time.monotonic() + seconds
        self.path = []
        self.path_index = 0

    def finish(self, reason):
        self.publish(0.0, 0.0)
        summary = {'reason': reason, 'travel': round(self.travel, 1),
                   'pose': [round(self.pose[0], 2), round(self.pose[1], 2)] if self.pose else None,
                   'known_free': int(self.traversable.sum()) if self.traversable is not None else 0}
        with open(self.csv_path + '.json', 'w') as f:
            json.dump(summary, f)
        self.log(f'explore finished: {summary}')
        self.finished = True

    def tick(self):
        if self.finished:
            self.publish(0.0, 0.0)
            return
        if self.scan is None:
            return
        pose = self.update_pose()
        if pose is None:
            return
        self.pose = pose
        x, y, yaw = pose
        now = time.monotonic()
        if self.last_pose is None:
            self.last_pose = (x, y, now)
            self.progress_ref = (x, y, now)
        else:
            self.travel += math.hypot(x - self.last_pose[0], y - self.last_pose[1])
            self.last_pose = (x, y, now)
        # remember where we have been so frontier targets do not repeat
        if self.origin is not None:
            vcx = int((x - self.origin[0]) / self.res)
            vcy = int((y - self.origin[1]) / self.res)
            for di in range(-8, 9):
                for dj in range(-8, 9):
                    if di * di + dj * dj <= 64:
                        self.visited[(vcx + di, vcy + dj)] = now + 45.0
        if now - self.started > self.time_budget:
            return self.finish('time budget')
        if now < self.escape_until:
            self.publish(-0.12, 0.0)
            return
        if now < self.nudge_until:
            self.publish(0.10, 0.0)
            return
        if not self.refresh_grid():
            return
        fmin = self.front_min()
        if fmin < self.guard:
            cx, cy = self.world_to_cell(x, y)
            fi, fj = self.world_to_cell(x + math.cos(yaw) * 0.35,
                                        y + math.sin(yaw) * 0.35)
            self.blocked_cells[(fi, fj)] = now + 20
            if self.path:
                ti, tj = self.path[-1]
                self.blacklist[(ti, tj)] = now + 90
            self.log(f'guard front={fmin:.2f}: back off')
            self.back_off(2.2)
            return
        if now - self.started < 2.0:
            return
        # replan only when there is no path (target reached / blocked / blacklisted)
        if self.path and self.path[-1] in self.blacklist and self.blacklist[self.path[-1]] > now:
            self.path = []
        if not self.path:
            self.last_plan = now
            path = self.choose_frontier()
            if path is None:
                if now - self.last_frontier_seen > 20.0:
                    return self.finish('no reachable frontier')
                # SLAM map only grows while moving: nudge forward briefly
                if now >= self.nudge_until:
                    self.nudge_until = now + 1.2
                self.publish(0.10, 0.0)
                return
            self.last_frontier_seen = now
            self.path = path
            self.path_index = 0
            self.log(f'new target {self.cell_to_world(*path[-1])} path {len(path)}')
        # follow path with pure pursuit
        i = self.path_index
        while i + 1 < len(self.path):
            px, py = self.cell_to_world(*self.path[i])
            if math.hypot(px - x, py - y) >= self.lookahead:
                break
            i += 1
        self.path_index = i
        tx, ty = self.cell_to_world(*self.path[i])
        dist_end = math.hypot(self.cell_to_world(*self.path[-1])[0] - x,
                              self.cell_to_world(*self.path[-1])[1] - y)
        if dist_end < 0.35:
            self.path = []
            self.last_plan = 0.0
            return
        alpha = math.atan2(ty - y, tx - x) - yaw
        alpha = math.remainder(alpha, 2.0 * math.pi)
        speed = self.speed * max(0.4, 1.0 - 0.8 * abs(alpha) / math.pi)
        w = 2.0 * speed * math.sin(alpha) / max(self.lookahead, 0.3)
        limit = speed / 0.55
        w = max(-limit, min(limit, w))
        self.publish(speed, w)
        if now - self.progress_ref[2] > 10.0:
            moved = math.hypot(x - self.progress_ref[0], y - self.progress_ref[1])
            cx, cy = self.world_to_cell(x, y)
            if moved < 0.1:
                self.blacklist[(cx, cy)] = now + 60
                self.back_off(1.8)
                self.fails += 1
                if self.fails > 40:
                    return self.finish('too many failures')
            self.progress_ref = (x, y, now)
        if self.debug and now - getattr(self, '_last_log', 0) > 2.0:
            self._last_log = now
            self.log(f'x={x:.2f} y={y:.2f} travel={self.travel:.1f} '
                     f'front={fmin:.2f} path={len(self.path)} idx={i}')
        try:
            self.csv.writerow([round(now - self.started, 1), round(x, 2), round(y, 2),
                               round(yaw, 3), round(speed, 2), round(w, 3),
                               round(fmin, 2), int(self.traversable.sum()),
                               int(self.frontier_mask.sum()), round(self.travel, 1)])
            self.csv_file.flush()
        except Exception:
            pass


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--csv', default='/home/jerry/SmartCar/22round2-lab/outputs/explore.csv')
    parser.add_argument('--speed', type=float, default=0.18)
    parser.add_argument('--lookahead', type=float, default=0.6)
    parser.add_argument('--guard', type=float, default=0.35)
    parser.add_argument('--time-budget', type=float, default=1500.0)
    parser.add_argument('--region', nargs=4, type=float, default=None,
                        metavar=('XMIN', 'XMAX', 'YMIN', 'YMAX'))
    parser.add_argument('--robot-radius', type=float, default=0.28)
    parser.add_argument('--debug', action='store_true')
    args = parser.parse_args()
    rclpy.init()
    node = FrontierExplorer(args.csv, args.speed, args.lookahead, args.guard,
                            args.time_budget, args.region, args.robot_radius,
                            args.debug)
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
