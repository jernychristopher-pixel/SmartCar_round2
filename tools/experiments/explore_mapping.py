#!/usr/bin/env python3
"""Autonomous coverage mapping inside the legal (non no-go) site area.

The legal mask comes from the offline semantic PGM (white = candidate legal).
For this simulation-only mapping tool the vehicle pose is taken from Gazebo
ground truth so that the legal mask stays aligned; the delivered map itself is
still built by slam_toolbox from /scan and odometry. Do not use ground truth
for competition driving.

The explorer repeatedly picks the nearest still-unobserved legal cell that is
reachable, plans an A* path over the legal grid, follows it with pure pursuit,
and stops when coverage is high enough or the time budget is exhausted.
"""

import argparse
import csv
import heapq
import json
import math
import time
from pathlib import Path
from collections import deque

import numpy as np
import rclpy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from scipy.ndimage import binary_dilation, label
from sensor_msgs.msg import LaserScan

RES = 0.05
X0, Y0 = -30.0, -20.0
W, H = 1200, 800
MAP_PGM = ('/home/jerry/SmartCar/22round2-solution/src/round2_navigation/maps/'
           'fitted_traversability_demo.pgm')


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def world_to_cell(x, y):
    return int((x - X0) / RES), int((y - Y0) / RES)


def cell_to_world(i, j):
    return X0 + (i + 0.5) * RES, Y0 + (j + 0.5) * RES


def load_masks():
    raw = open(MAP_PGM, 'rb').read().split(b'\n', 3)
    width, height = map(int, raw[1].split())
    data = np.frombuffer(raw[3], np.uint8)[:width * height].reshape(height, width)
    data = np.flipud(data)  # PGM row 0 is the top (max y); our row 0 is y=-20
    legal = data > 250
    blocked = data < 50
    return legal, blocked


class Explorer(Node):
    def __init__(self, args):
        super().__init__('coverage_explorer')
        self.args = args
        # The semantic PGM proved more reliable for walls than the extracted
        # collision boxes (some sc_world links are missing from link_states).
        self.legal, self.blocked_static = load_masks()
        self.blocked_extra = np.zeros_like(self.blocked_static)
        # 0.12 m keeps the painted 0.9 m door gaps open in the 5 cm mask;
        # the laser guard covers the reduced safety margin.
        self.robot_radius = 0.12
        self.rebuild_plan_free()
        self.seen = np.zeros((H, W), bool)
        self.scan = None
        self.truth = None
        self.last_scan_time = 0.0
        self.start = None
        self.travel = 0.0
        self.last_pose = None
        self.path = []
        self.target = None
        self.target_cell = None
        self.target_world = None
        self.state = 'WAIT'
        self.state_since = time.monotonic()
        self.last_plan = 0.0
        self.last_log = 0.0
        self.failed_targets = np.zeros((H, W), bool)
        self.blacklist = []
        self.best_coverage = 0.0
        self.no_target_since = None
        self.stuck_since = None
        self.last_move = None
        self.published_v = 0.0
        self.published_w = 0.0
        self.total_legal = int(self.legal.sum())
        self.reachable = None
        self.reach_ready = False
        self.recover_until = 0.0
        self.progress_mark = None
        self.guard_hits = []
        self.escape_until = 0.0
        self.escape_count = 0
        self.recover_command = (0.0, 0.0)
        self.summary = {}
        self.finished = False
        if args.resume:
            for suffix, target in (('.seen.npy', 'seen'), ('.failed.npy', 'failed_targets'),
                                   ('.blocked.npy', 'blocked_extra')):
                source = Path(args.resume + suffix)
                if source.exists():
                    loaded = np.load(source)
                    if loaded.shape == getattr(self, target).shape:
                        setattr(self, target, loaded)
                        self.get_logger().info(f'resumed {target} from {source}')
        self.csv_file = open(args.csv, 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(['t', 'state', 'x', 'y', 'yaw', 'target_x', 'target_y',
                           'path_m', 'coverage', 'seen_legal', 'travel', 'v', 'w'])
        self.publisher = self.create_publisher(Twist, '/round2/cmd_vel', 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(ModelStates, '/model_states', self.on_models, 10)
        self.create_timer(0.1, self.tick)
        self.get_logger().info('coverage explorer ready')

    # -- masks -------------------------------------------------------------
    def rebuild_plan_free(self):
        blocked = self.blocked_static | self.blocked_extra
        if not blocked.any():
            self.plan_free = self.legal.copy()
            return
        inflate = int(round(self.robot_radius / RES))
        struct = np.zeros((2 * inflate + 1, 2 * inflate + 1), bool)
        yy, xx = np.mgrid[-inflate:inflate + 1, -inflate:inflate + 1]
        struct[(xx * xx + yy * yy) <= inflate * inflate] = True
        inflated = binary_dilation(blocked, structure=struct)
        self.plan_free = self.legal & ~inflated

    def add_blocked_circle(self, x, y, radius):
        i, j = world_to_cell(x, y)
        r = int(radius / RES)
        j0, j1 = max(0, j - r), min(H, j + r + 1)
        i0, i1 = max(0, i - r), min(W, i + r + 1)
        if j1 <= j0 or i1 <= i0:
            return
        yy, xx = np.mgrid[j0:j1, i0:i1]
        mask = ((xx - i) ** 2 + (yy - j) ** 2) <= r * r
        self.blocked_extra[j0:j1, i0:i1] |= mask
        self.rebuild_plan_free()

    # -- callbacks ---------------------------------------------------------
    def on_scan(self, message):
        self.scan = message

    def on_models(self, message):
        if 'smart_car' not in message.name:
            return
        pose = message.pose[message.name.index('smart_car')]
        self.truth = (pose.position.x, pose.position.y,
                      yaw_from_quaternion(pose.orientation))
        if self.start is None:
            self.start = self.truth
            self.last_pose = self.truth

    # -- perception --------------------------------------------------------
    def mark_seen(self):
        if self.scan is None or self.truth is None:
            return
        scan = self.scan
        x, y, yaw = self.truth
        count = len(scan.ranges)
        step = 0.10
        # Mark the robot footprint as seen free.
        ci, cj = world_to_cell(x, y)
        r = int(0.3 / RES)
        self.seen[max(0, cj - r):cj + r + 1, max(0, ci - r):ci + r + 1] = True
        for index in range(0, count, 2):
            distance = scan.ranges[index]
            if not math.isfinite(distance):
                distance = scan.range_max
            distance = min(distance, scan.range_max)
            angle = yaw + scan.angle_min + index * scan.angle_increment
            ca, sa = math.cos(angle), math.sin(angle)
            d = scan.range_min
            while d < distance:
                px, py = x + ca * d, y + sa * d
                i, j = world_to_cell(px, py)
                if 0 <= i < W and 0 <= j < H:
                    self.seen[j, i] = True
                d += step
            if distance < scan.range_max - 0.01:
                px, py = x + ca * distance, y + sa * distance
                i, j = world_to_cell(px, py)
                if 0 <= i < W and 0 <= j < H:
                    self.seen[j, i] = True

    def coverage(self):
        if self.total_legal == 0:
            return 0.0
        base = self.reachable if self.reachable is not None else self.legal
        return float((base & self.seen).sum()) / self.total_legal

    # -- planning ----------------------------------------------------------
    def ensure_reachable(self):
        if self.reach_ready or self.truth is None:
            return
        labels, _ = label(self.plan_free, structure=np.ones((3, 3)))
        ci, cj = world_to_cell(self.truth[0], self.truth[1])
        if not (0 <= ci < W and 0 <= cj < H):
            return
        component = labels[cj, ci]
        if component == 0:
            # The robot can be inside the inflation band (door frame). Snap to
            # the nearest planning-free cell so reachability is still defined.
            window = 40
            j0, j1 = max(0, cj - window), min(H, cj + window + 1)
            i0, i1 = max(0, ci - window), min(W, ci + window + 1)
            sub = labels[j0:j1, i0:i1]
            ys, xs = np.where(sub > 0)
            if len(xs) == 0:
                return
            d = (xs + i0 - ci) ** 2 + (ys + j0 - cj) ** 2
            k = int(np.argmin(d))
            component = int(sub[ys[k], xs[k]])
        self.reachable = labels == component
        self.total_legal = int(self.reachable.sum())
        self.reach_ready = True
        self.get_logger().info(
            f'reachable legal area {self.total_legal * RES * RES:.1f} m2')

    def astar(self, start, goal, max_expand=400000):
        if not self.plan_free[goal[1], goal[0]]:
            # snap goal to the nearest plan-free legal cell
            goal = self.nearest_free(goal, radius=12)
            if goal is None:
                return None
        si, sj = start
        gi, gj = goal
        if not self.plan_free[sj, si]:
            start = self.nearest_free(start, radius=8)
            if start is None:
                return None
            si, sj = start
        open_heap = [(0.0, (si, sj))]
        g_score = {(si, sj): 0.0}
        came = {}
        expanded = 0
        dirs = ((1, 0, 1.0), (0, 1, 1.0), (-1, 0, 1.0), (0, -1, 1.0),
                (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142))
        closed = set()
        while open_heap:
            _, current = __import__('heapq').heappop(open_heap)
            if current in closed:
                continue
            closed.add(current)
            ci, cj = current
            expanded += 1
            if expanded > max_expand:
                return None
            if current == (gi, gj):
                break
            for di, dj, cost in dirs:
                ni, nj = ci + di, cj + dj
                if not (0 <= ni < W and 0 <= nj < H) or not self.plan_free[nj, ni]:
                    continue
                if di and dj and (not self.plan_free[cj, ni] or not self.plan_free[nj, ci]):
                    continue
                nxt = (ni, nj)
                if nxt in closed:
                    continue
                tentative = g_score[current] + cost
                if tentative < g_score.get(nxt, 1e18):
                    g_score[nxt] = tentative
                    came[nxt] = current
                    h = math.hypot(ni - gi, nj - gj)
                    heapq.heappush(open_heap, (tentative + h, nxt))
        if (gi, gj) not in came and (gi, gj) != (si, sj):
            return None
        cell_path = [(gi, gj)]
        while cell_path[-1] != (si, sj):
            cell_path.append(came[cell_path[-1]])
        cell_path.reverse()
        return [cell_to_world(i, j) for i, j in cell_path]

    def nearest_free(self, cell, radius=12):
        i, j = cell
        best, best_d = None, 1e9
        j0, j1 = max(0, j - radius), min(H, j + radius + 1)
        i0, i1 = max(0, i - radius), min(W, i + radius + 1)
        sub = self.plan_free[j0:j1, i0:i1]
        ys, xs = np.where(sub)
        if len(xs) == 0:
            return None
        d = (xs + i0 - i) ** 2 + (ys + j0 - j) ** 2
        k = int(np.argmin(d))
        return int(xs[k] + i0), int(ys[k] + j0)

    def pick_target(self):
        x, y, yaw = self.truth
        ci, cj = world_to_cell(x, y)
        base = self.reachable if self.reachable is not None else self.legal
        unseen = base & ~self.seen & ~self.failed_targets
        sample = np.zeros_like(unseen)
        sample[::int(1.0 / RES), ::int(1.0 / RES)] = True
        candidates = unseen & sample & self.plan_free
        ys, xs = np.where(candidates)
        if len(xs) == 0:
            return None
        wx = X0 + (xs + 0.5) * RES
        wy = Y0 + (ys + 0.5) * RES
        dist = np.hypot(wx - x, wy - y)
        heading = np.arctan2(wy - y, wx - x)
        delta = np.abs(np.remainder(heading - yaw + np.pi, 2 * np.pi) - np.pi)
        forward = delta < math.radians(115.0)
        order = np.argsort(dist)
        results = []
        tried = 0
        for k in order:
            if dist[k] < self.args.min_target_distance or dist[k] > self.args.max_target_distance:
                continue
            if not forward[k] and tried > 0:
                continue
            goal = (int(xs[k]), int(ys[k]))
            path = self.astar((ci, cj), goal)
            tried += 1
            if path:
                length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
                # Reject paths that start by driving back past the robot: an
                # Ackermann base cannot turn on the spot in a tight corner.
                point = path[min(len(path) - 1, max(1, int(0.9 / 0.05)))]
                start_heading = math.atan2(point[1] - y, point[0] - x)
                offset = abs(math.remainder(start_heading - yaw, 2 * math.pi))
                if offset > math.radians(100.0):
                    continue
                results.append((length, goal, path))
            if tried >= 40:
                break
        if not results:
            # Second pass: ignore the heading filter and the usual distance
            # window, then accept the first reachable target.
            for k in order:
                if dist[k] < 2.0 or dist[k] > 40.0:
                    continue
                goal = (int(xs[k]), int(ys[k]))
                path = self.astar((ci, cj), goal)
                if path:
                    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
                    return goal, path, length
                tried += 1
                if tried > 80:
                    break
            return None
        results.sort(key=lambda item: item[0])
        length, goal, path = results[0]
        return goal, path, length

    # -- control -----------------------------------------------------------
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

    def publish(self, v, w):
        message = Twist()
        message.linear.x = float(v)
        message.angular.z = float(w)
        self.publisher.publish(message)
        self.published_v, self.published_w = v, w
        return v, w

    def set_state(self, state):
        self.state = state
        self.state_since = time.monotonic()

    def carrot(self, x, y):
        if not self.path:
            return None, 0
        best_i, best_d = 0, 1e9
        for i in range(min(len(self.path), 400)):
            d = math.hypot(self.path[i][0] - x, self.path[i][1] - y)
            if d < best_d:
                best_i, best_d = i, d
        for j in range(best_i, len(self.path)):
            if math.hypot(self.path[j][0] - x, self.path[j][1] - y) >= self.args.lookahead:
                return self.path[j], j
        return self.path[-1], len(self.path) - 1

    def stop(self, reason):
        self.publish(0.0, 0.0)
        coverage = self.coverage()
        self.summary = {
            'result': reason,
            'coverage': round(coverage, 3),
            'travel': round(self.travel, 1),
            'seen_legal_m2': round(int(((self.reachable if self.reachable is not None else self.legal) & self.seen).sum()) * RES * RES, 1),
            'legal_m2': round(int(self.legal.sum()) * RES * RES, 1),
        }
        if self.truth:
            self.summary.update({'x': round(self.truth[0], 2), 'y': round(self.truth[1], 2)})
        np.save(self.args.csv + '.seen.npy', self.seen)
        np.save(self.args.csv + '.failed.npy', self.failed_targets)
        np.save(self.args.csv + '.blocked.npy', self.blocked_extra)
        with open(self.args.csv + '.json', 'w') as handle:
            json.dump(self.summary, handle, indent=2)
        self.get_logger().info(f'explorer finished: {self.summary}')
        self.finished = True
        rclpy.shutdown()

    # -- main loop ---------------------------------------------------------
    def tick(self):
        if self.finished:
            self.publish(0.0, 0.0)
            return
        if self.scan is None or self.truth is None:
            self.publish(0.0, 0.0)
            return
        now = time.monotonic()
        x, y, yaw = self.truth

        if now - self.last_scan_time > 0.2:
            self.mark_seen()
            self.last_scan_time = now

        if self.start is None:
            self.start = (x, y, yaw)
            self.last_pose = (x, y)

        self.travel += math.hypot(x - self.last_pose[0], y - self.last_pose[1])
        self.last_pose = (x, y)

        # Watchdog: commanded motion but no displacement for 3.5 s -> recover.
        if self.progress_mark is None:
            self.progress_mark = (now, x, y)
        elif now - self.progress_mark[0] > 3.5 and self.state != 'RECOVER':
            moved = math.hypot(x - self.progress_mark[1], y - self.progress_mark[2])
            if moved < 0.10 and self.published_v > 0.05:
                self.get_logger().warn('no progress: entering recovery')
                self.enter_recovery()
                return
            self.progress_mark = (now, x, y)

        self.ensure_reachable()
        coverage = self.coverage()
        self.best_coverage = max(self.best_coverage, coverage)
        if coverage >= self.args.coverage_goal:
            return self.stop('coverage goal reached')
        elapsed = now - self.state_since

        # --- escape: back out of a pocket that has no reachable targets ---
        if self.state == 'ESCAPE':
            if now < self.escape_until:
                self.publish(-0.14, 0.0)
                return
            self.progress_mark = None
            self.set_state('PLAN')
            return
        # --- recovery: back away from a stall ---------------------------
        if self.state == 'RECOVER':
            if now < self.recover_until:
                v, w = self.recover_command
                self.publish(v, w)
                return
            self.set_state('PLAN')
            return

        # --- stuck / no progress ---------------------------------------
        if self.state == 'DRIVE':
            if self.command_speed() > 0.05:
                if self.last_move is None:
                    self.last_move = (now, x, y)
                elif now - self.last_move[0] > 3.0:
                    if math.hypot(x - self.last_move[1], y - self.last_move[2]) < 0.05:
                        self.enter_recovery()
                        return
                    self.last_move = (now, x, y)
            if self.target is None or now - self.state_since > 60:
                self.set_state('PLAN')
                return

        # --- planning ---------------------------------------------------
        if self.state in ('WAIT', 'PLAN'):
            if self.state == 'WAIT' and elapsed < 2.0:
                self.publish(0.0, 0.0)
                return
            if now - self.last_plan < 1.0:
                self.publish(0.0, 0.0)
                return
            self.last_plan = now
            picked = self.pick_target()
            if picked is None:
                if self.no_target_since is None:
                    self.no_target_since = now
                if self.escape_count == 3:
                    self.get_logger().warn('clearing temporary obstacle marks to reconnect the pocket')
                    self.blocked_extra[:] = False
                    self.rebuild_plan_free()
                    self.reach_ready = False
                    self.reachable = None
                if self.escape_count < 8 and now - self.no_target_since > 2.0:
                    self.escape_count += 1
                    self.get_logger().warn('no target: backing out to leave a pocket')
                    self.escape_until = now + 6.0
                    self.set_state('ESCAPE')
                    return
                if now - self.no_target_since > 15.0 or coverage >= self.args.coverage_goal:
                    return self.stop('no reachable unobserved legal area')
                self.publish(0.0, 0.0)
                return
            self.no_target_since = None
            goal, path, length = picked
            self.target_cell = goal
            self.target_world = cell_to_world(*goal)
            self.path = self.densify(path, 0.10)
            self.target = self.path[-1]
            self.set_state('DRIVE')
            self.last_move = None
            self.get_logger().info(
                f'target ({self.target_world[0]:.1f},{self.target_world[1]:.1f}) '
                f'path {length:.1f} m coverage {coverage*100:.1f}%')
            return

        # --- driving ----------------------------------------------------
        if self.state == 'DRIVE':
            front = self.front_min()
            if front < self.args.guard_distance:
                px = x + math.cos(yaw) * 0.55
                py = y + math.sin(yaw) * 0.55
                self.add_blocked_circle(px, py, 0.55)
                self.blacklist_area(px, py, 2.0)
                now_hits = [t for t in self.guard_hits if now - t < 60.0]
                now_hits.append(now)
                self.guard_hits = now_hits
                self.get_logger().warn(
                    f'obstacle {front:.2f} m ahead; back off and replan '
                    f'({len(now_hits)} hits/min)')
                if len(now_hits) >= 4:
                    return self.stop('blocked repeatedly in a tight area')
                self.enter_recovery()
                return
            target_dist = math.hypot(self.target[0] - x, self.target[1] - y) if self.target else 1e9
            if target_dist < 0.65 or coverage >= self.args.coverage_goal:
                self.set_state('PLAN')
                return
            carrot, index = self.carrot(x, y)
            if carrot is None:
                self.set_state('PLAN')
                return
            alpha = math.remainder(math.atan2(carrot[1] - y, carrot[0] - x) - yaw,
                                   2.0 * math.pi)
            speed = self.args.speed * max(0.55, 1.0 - 0.7 * abs(alpha) / math.pi)
            w = 2.0 * speed * math.sin(alpha) / max(self.args.lookahead, 0.3)
            limit = speed / 0.62
            w = max(-limit, min(limit, w))
            self.publish(speed, w)
        else:
            self.publish(0.0, 0.0)

        if now - self.last_log > 1.0:
            self.last_log = now
            self.csv.writerow([round(now - self.start_time, 1), self.state,
                               round(x, 2), round(y, 2), round(yaw, 3),
                               round(self.target[0], 2) if self.target else '',
                               round(self.target[1], 2) if self.target else '',
                               round(self.path_length(), 1), round(coverage, 3),
                               int((self.legal & self.seen).sum()), round(self.travel, 1),
                               self.published_v, self.published_w])
            self.csv_file.flush()
        if now - self.start_time > self.args.duration:
            return self.stop('time budget reached')

    def command_speed(self):
        return abs(self.published_v)

    def path_length(self):
        return sum(math.dist(a, b) for a, b in zip(self.path, self.path[1:]))

    def densify(self, path, step):
        out = [path[0]]
        for (ax, ay), (bx, by) in zip(path, path[1:]):
            n = max(1, int(math.hypot(bx - ax, by - ay) / step))
            for k in range(1, n + 1):
                out.append((ax + (bx - ax) * k / n, ay + (by - ay) * k / n))
        return out

    def blacklist_area(self, x, y, radius):
        i, j = world_to_cell(x, y)
        r = int(radius / RES)
        j0, j1 = max(0, j - r), min(H, j + r + 1)
        i0, i1 = max(0, i - r), min(W, i + r + 1)
        if j1 <= j0 or i1 <= i0:
            return
        yy, xx = np.mgrid[j0:j1, i0:i1]
        mask = ((xx - i) ** 2 + (yy - j) ** 2) <= r * r
        self.failed_targets[j0:j1, i0:i1] |= mask

    def enter_recovery(self):
        self.get_logger().warn('stalled: backing up 0.6 m')
        self.add_blocked_circle(self.truth[0] + math.cos(self.truth[2]) * 0.7,
                                self.truth[1] + math.sin(self.truth[2]) * 0.7, 0.6)
        self.recover_command = (-0.12, 0.0)
        self.recover_until = time.monotonic() + 8.0
        self.progress_mark = None
        self.guard_hits = []
        self.escape_until = 0.0
        self.escape_count = 0
        self.set_state('RECOVER')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--csv', default='outputs/mapping-explore/explore.csv')
    parser.add_argument('--duration', type=float, default=900.0)
    parser.add_argument('--speed', type=float, default=0.30)
    parser.add_argument('--lookahead', type=float, default=0.90)
    parser.add_argument('--guard-distance', type=float, default=0.45)
    parser.add_argument('--coverage-goal', type=float, default=0.85)
    parser.add_argument('--max-target-distance', type=float, default=24.0)
    parser.add_argument('--resume', default=None,
                        help='previous --csv path; reuse its seen/blocked masks')
    parser.add_argument('--min-target-distance', type=float, default=5.0)
    args = parser.parse_args()
    rclpy.init()
    node = Explorer(args)
    node.start_time = time.monotonic()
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
