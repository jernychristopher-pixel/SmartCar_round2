"""Drive a list of map-frame waypoints through Nav2 A* + RPP.

The planner_server and controller_server started by nav_astar_rpp.launch.py are
called directly through their actions, so no behavior-tree navigator is needed
for these bench runs.
"""

import csv
import heapq
import math
import time

import numpy as np
import rclpy
import tf2_ros
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.time import Time
from PIL import Image
import numpy as np
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import ComputePathToPose, FollowPath
from rclpy.action import ActionClient
from rclpy.node import Node


def yaw_to_quaternion(yaw):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def read_route(path):
    points = []
    with open(path, newline='') as handle:
        reader = csv.DictReader(handle)
        for row in reader:
            if row.get('x') in (None, '', '#'):
                continue
            x = float(row['x'])
            y = float(row['y'])
            yaw = float(row['yaw_deg']) * math.pi / 180.0 if row.get('yaw_deg') else None
            points.append((x, y, yaw))
    # Fill in missing yaw from the direction of travel.
    filled = []
    for index, (x, y, yaw) in enumerate(points):
        if yaw is None:
            if index + 1 < len(points):
                nx, ny, _ = points[index + 1]
            elif index > 0:
                nx, ny = filled[index - 1][0], filled[index - 1][1]
            else:
                nx, ny = x + 1.0, y
            yaw = math.atan2(ny - y, nx - x)
        filled.append((x, y, yaw))
    return filled


class RouteClient(Node):
    def __init__(self):
        super().__init__('nav_route_client')
        self.declare_parameter('route_csv', '')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('stop_on_failure', True)
        self.declare_parameter('map_pgm', '')
        self.declare_parameter('obstacle_pgm', '')
        self.declare_parameter(
            'lawn_texture',
            '/home/jerry/SmartCar/22round2/src/gazebo/smart_car_description/worlds/'
            'my_ground_plane/materials/textures/campus_map.png')
        self.declare_parameter('lawn_check', True)
        self.declare_parameter('site_offset', [0.0, 0.0])
        self.declare_parameter('site_offset_x', 0.0)
        self.declare_parameter('indoor_rects', '')
        self.declare_parameter('site_offset_y', 0.0)
        self.declare_parameter('map_resolution', 0.05)
        self.declare_parameter('map_origin', [-30.0, -20.0])
        self.declare_parameter('clearance', 0.18)
        self.declare_parameter('block_unknown', True)
        self.declare_parameter('creep_mode', False)
        self.declare_parameter('creep_speed', 0.10)
        self.declare_parameter('creep_lookahead', 0.35)
        self.declare_parameter('door_mode', False)
        self.declare_parameter('door_x', 0.0)
        self.declare_parameter('door_y', 0.0)
        self.declare_parameter('door_heading_deg', 90.0)
        self.declare_parameter('door_entry', 2.0)
        self.declare_parameter('door_speed', 0.08)
        self.declare_parameter('door_timeout', 20.0)
        self.declare_parameter('start_reverse', 1.2)
        self.route_csv = self.get_parameter('route_csv').value
        self.frame_id = self.get_parameter('frame_id').value
        self.compute = ActionClient(self, ComputePathToPose, 'compute_path_to_pose')
        self.follow = ActionClient(self, FollowPath, 'follow_path')
        self.cmd_pub = self.create_publisher(Twist, '/round2/cmd_vel', 1)
        self.path_pub = self.create_publisher(Path, '/route_path', 1)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        off = self.get_parameter('site_offset').value
        try:
            self.offset = (float(off[0]), float(off[1]))
        except (TypeError, ValueError):
            self.offset = (0.0, 0.0)
        self.offset = (self.offset[0] + float(self.get_parameter('site_offset_x').value),
                       self.offset[1] + float(self.get_parameter('site_offset_y').value))
        self.get_logger().info(f'site frame offset {self.offset}')
        self.indoor_rects = []
        raw = str(self.get_parameter('indoor_rects').value)
        for part in raw.split(';'):
            vals = [v for v in part.replace(' ', '').split(',') if v]
            if len(vals) == 4:
                try:
                    self.indoor_rects.append(tuple(float(v) for v in vals))
                except ValueError:
                    pass
        self.get_logger().info(f'indoor rects {len(self.indoor_rects)}')
        self.grid = None
        self.lawn = None
        if bool(self.get_parameter('lawn_check').value):
            self.lawn = self.load_lawn(self.get_parameter('lawn_texture').value)
        pgm = self.get_parameter('map_pgm').value
        if pgm:
            self.grid = self.load_grid(pgm, self.get_parameter('obstacle_pgm').value)

    def wait_servers(self, timeout):
        deadline = time.monotonic() + timeout
        for client, name in ((self.compute, 'compute_path_to_pose'),
                             (self.follow, 'follow_path')):
            remaining = max(0.1, deadline - time.monotonic())
            if not client.wait_for_server(timeout_sec=remaining):
                raise RuntimeError(f'action server {name} not available')
        self.get_logger().info('planner and controller action servers ready')

    def pose(self, x, y, yaw):
        message = PoseStamped()
        message.header.frame_id = self.frame_id
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.position.x = x
        message.pose.position.y = y
        qx, qy, qz, qw = yaw_to_quaternion(yaw)
        message.pose.orientation.x = qx
        message.pose.orientation.y = qy
        message.pose.orientation.z = qz
        message.pose.orientation.w = qw
        return message

    def load_lawn(self, texture_path):
        bits = np.asarray(Image.open(texture_path).convert('RGB'))
        th, tw = bits.shape[:2]
        res = float(self.get_parameter('map_resolution').value)
        origin = self.get_parameter('map_origin').value
        width = int(round(60.0 / res))
        height = int(round(40.0 / res))
        xs = origin[0] + (np.arange(width) + 0.5) * res
        ys = origin[1] + (np.arange(height) + 0.5) * res
        u = ((xs + 30.0) / 60.0 * tw).astype(int).clip(0, tw - 1)
        v = ((1.0 - (ys + 20.0) / 40.0) * th).astype(int).clip(0, th - 1)
        rgb = bits[v[:, None], u[None, :]].astype(int)
        r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
        lawn = (g > r + 15) & (g > b + 15) & (g > 60)
        self.get_logger().info(f'lawn guard armed: {int(lawn.sum())} green cells')
        return lawn

    def in_indoor(self, x, y):
        for x0, x1, y0, y1 in self.indoor_rects:
            if x0 <= x <= x1 and y0 <= y <= y1:
                return True
        return False

    def on_lawn(self, x, y):
        if self.lawn is None or self.in_indoor(x, y):
            return False
        origin = self.get_parameter('map_origin').value
        res = float(self.get_parameter('map_resolution').value)
        i = int((x - origin[0]) / res)
        j = int((y - origin[1]) / res)
        if 0 <= j < self.lawn.shape[0] and 0 <= i < self.lawn.shape[1]:
            return bool(self.lawn[j, i])
        return False

    def check_path_lawn(self, path):
        for pose in path.poses:
            if self.on_lawn(pose.pose.position.x + self.offset[0],
                            pose.pose.position.y + self.offset[1]):
                self.get_logger().error(
                    f'planned path crosses lawn at ({pose.pose.position.x:.2f}, '
                    f'{pose.pose.position.y:.2f}); refusing to drive')
                return False
        return True

    def load_grid(self, pgm_path, obstacle_pgm=''):
        raw = open(pgm_path, 'rb').read().split(b'\n', 3)
        width, height = map(int, raw[1].split())
        pixels = np.frombuffer(raw[3], np.uint8)[:width * height].reshape(height, width)
        pixels = np.flipud(pixels)  # row 0 is the top of the image
        blocked = pixels < 50
        unknown = (pixels > 50) & (pixels < 250)
        if bool(self.get_parameter('block_unknown').value):
            blocked |= unknown
        if obstacle_pgm:
            raw2 = open(obstacle_pgm, 'rb').read().split(b'\n', 3)
            w2, h2 = map(int, raw2[1].split())
            obs = np.frombuffer(raw2[3], np.uint8)[:w2 * h2].reshape(h2, w2)
            obs = np.flipud(obs)
            if (w2, h2) != (width, height):
                obs = np.array(obs[:: max(1, h2 // height), :: max(1, w2 // width)])
            if obs.shape == (height, width):
                blocked |= obs < 50
                self.get_logger().info(f'obstacle map added: {int((obs < 50).sum())} cells')
        # Inflate obstacles by the requested clearance.
        res = float(self.get_parameter('map_resolution').value)
        radius = max(1, int(round(float(self.get_parameter('clearance').value) / res)))
        inflated = blocked.copy()
        for dj in range(-radius, radius + 1):
            for di in range(-radius, radius + 1):
                if di * di + dj * dj > radius * radius:
                    continue
                shifted = np.zeros_like(blocked)
                j0, j1 = max(0, dj), min(height, height + dj)
                i0, i1 = max(0, di), min(width, width + di)
                shifted[j0:j1, i0:i1] = blocked[j0 - dj:j1 - dj, i0 - di:i1 - di]
                inflated |= shifted
        self.get_logger().info(
            f'A* grid {width}x{height}, blocked {int(blocked.sum())}, inflated {int(inflated.sum())}')
        return inflated

    def nearest_free(self, cell, max_radius=20):
        grid = self.grid
        height, width = grid.shape
        cx, cy = cell
        if 0 <= cx < width and 0 <= cy < height and not grid[cy, cx]:
            return cell
        for radius in range(1, max_radius + 1):
            for dx in range(-radius, radius + 1):
                for dy in range(-radius, radius + 1):
                    if max(abs(dx), abs(dy)) != radius:
                        continue
                    nx, ny = cx + dx, cy + dy
                    if 0 <= nx < width and 0 <= ny < height and not grid[ny, nx]:
                        return nx, ny
        return None

    def astar(self, start, goal):
        grid = self.grid
        height, width = grid.shape
        start = self.nearest_free(start)
        goal = self.nearest_free(goal)
        if start is None or goal is None:
            return None
        sx, sy = start
        gx, gy = goal
        if grid[sy, sx] or grid[gy, gx]:
            return None
        open_heap = [(0.0, (sx, sy))]
        cost = {(sx, sy): 0.0}
        came = {}
        moves = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
                 (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
        while open_heap:
            _, current = heapq.heappop(open_heap)
            if current == (gx, gy):
                path = [current]
                while current in came:
                    current = came[current]
                    path.append(current)
                path.reverse()
                return path
            for dx, dy, step in moves:
                nx, ny = current[0] + dx, current[1] + dy
                if not (0 <= nx < width and 0 <= ny < height) or grid[ny, nx]:
                    continue
                if dx and dy and (grid[current[1], nx] or grid[ny, current[0]]):
                    continue
                new_cost = cost[current] + step
                if new_cost < cost.get((nx, ny), 1e18):
                    cost[(nx, ny)] = new_cost
                    came[(nx, ny)] = current
                    heuristic = math.hypot(nx - gx, ny - gy)
                    heapq.heappush(open_heap, (new_cost + heuristic, (nx, ny)))
        return None

    def current_cell(self):
        origin = self.get_parameter('map_origin').value
        res = float(self.get_parameter('map_resolution').value)
        deadline = time.monotonic() + 5.0
        while True:
            try:
                x, y, _ = self.pose_site()
                break
            except Exception:
                if time.monotonic() > deadline:
                    raise
                rclpy.spin_once(self, timeout_sec=0.05)
        return int((x - origin[0]) / res), int((y - origin[1]) / res)

    def astar_path(self, x, y):
        origin = self.get_parameter('map_origin').value
        res = float(self.get_parameter('map_resolution').value)
        start = self.current_cell()
        goal = (int((x - origin[0]) / res), int((y - origin[1]) / res))
        hs = self.grid.shape
        ok_start = 0 <= start[1] < hs[0] and 0 <= start[0] < hs[1]
        ok_goal = 0 <= goal[1] < hs[0] and 0 <= goal[0] < hs[1]
        self.get_logger().info(
            f'A* start {start} blocked_start {bool(self.grid[start[1], start[0]]) if ok_start else "oob"} '
            f'goal {goal} blocked_goal {bool(self.grid[goal[1], goal[0]]) if ok_goal else "oob"}')
        cells = self.astar(start, goal)
        if cells is None:
            return None
        path = Path()
        path.header.frame_id = self.frame_id
        path.header.stamp = self.get_clock().now().to_msg()
        points = [(origin[0] + (i + 0.5) * res, origin[1] + (j + 0.5) * res) for i, j in cells]
        for px, py in points:
            if self.on_lawn(px, py):
                self.get_logger().error(
                    f'planned path crosses lawn at ({px:.2f}, {py:.2f}); refusing to drive')
                return None
        for index, (px, py) in enumerate(points):
            if index + 1 < len(points):
                nx, ny = points[index + 1]
            elif index > 0:
                ox, oy = points[index - 1]
                nx, ny = 2 * px - ox, 2 * py - oy
            else:
                nx, ny = px + 1.0, py
            yaw = math.atan2(ny - py, nx - px)
            path.poses.append(self.pose(px - self.offset[0], py - self.offset[1], yaw))
        self.path_pub.publish(path)
        return path

    def plan(self, x, y, yaw):
        if self.grid is not None:
            return self.astar_path(x, y)
        goal = ComputePathToPose.Goal()
        goal.goal = self.pose(x, y, yaw)
        goal.planner_id = 'GridBased'
        goal.use_start = False
        send = self.compute.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if handle is None or not handle.accepted:
            return None
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result)
        response = result.result()
        if response is None or response.status != GoalStatus.STATUS_SUCCEEDED:
            return None
        if not response.result.path.poses:
            return None
        self.path_pub.publish(response.result.path)
        return response.result.path

    def drive(self, path):
        goal = FollowPath.Goal()
        goal.path = path
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'
        if not self.check_path_lawn(path):
            return False
        send = self.follow.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send)
        handle = send.result()
        if handle is None or not handle.accepted:
            return False
        result = handle.get_result_async()
        while not result.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                x, y, _ = self.pose_site()
            except Exception:
                continue
            if self.on_lawn(x, y):
                self.get_logger().error(
                    f'lawn detected under the car at ({x:.2f}, {y:.2f}); cancelling goal')
                handle.cancel_goal_async()
                rclpy.spin_once(self, timeout_sec=0.1)
                self.stop()
                return False
        response = result.result()
        return response is not None and response.status == GoalStatus.STATUS_SUCCEEDED

    def stop(self):
        self.cmd_pub.publish(Twist())

    def pose_map(self):
        transform = self.tf_buffer.lookup_transform(
            self.frame_id, 'base_footprint', Time(), timeout=Duration(seconds=0.2))
        t = transform.transform.translation
        q = transform.transform.rotation
        yaw = 2.0 * math.atan2(q.z, q.w)
        return t.x, t.y, yaw

    def creep_path(self, path):
        """Low-speed pure pursuit along a path, used for narrow corridors."""
        points = [(p.pose.position.x + self.offset[0],
                   p.pose.position.y + self.offset[1]) for p in path.poses]
        if len(points) < 2:
            return False
        speed = float(self.get_parameter('creep_speed').value)
        lookahead = float(self.get_parameter('creep_lookahead').value)
        command = Twist()
        start = time.monotonic()
        timeout = max(30.0, 20.0 * sum(
            math.dist(a, b) for a, b in zip(points, points[1:])) / max(speed, 0.01))
        index = 0
        while time.monotonic() - start < timeout:
            try:
                x, y, yaw = self.pose_site()
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.05)
                continue
            if self.on_lawn(x, y):
                self.stop()
                self.get_logger().error(f'lawn under car at ({x:.2f}, {y:.2f}); creep aborted')
                return False
            while index < len(points) and math.dist((x, y), points[index]) < lookahead:
                index += 1
            if index >= len(points):
                break
            tx, ty = points[index]
            err = math.atan2(ty - y, tx - x) - yaw
            err = math.atan2(math.sin(err), math.cos(err))
            command.linear.x = speed * max(0.35, math.cos(err))
            command.angular.z = max(-0.8, min(0.8, 1.6 * err))
            self.cmd_pub.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.stop()
        return True

    def start_reverse(self):
        """Back straight onto the road before planning, so the first turn does
        not sweep across the lawn strip next to the spawn point."""
        target = float(self.get_parameter('start_reverse').value)
        if target <= 0.0:
            return
        x0 = y0 = None
        wait_until = time.monotonic() + 3.0
        while time.monotonic() < wait_until:
            try:
                x0, y0, _ = self.pose_map()
                break
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.05)
        if x0 is None:
            self.get_logger().warn('start reverse skipped: no TF yet')
            return
        command = Twist()
        command.linear.x = -0.15
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            self.cmd_pub.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)
            try:
                x, y, _ = self.pose_map()
            except Exception:
                continue
            if math.hypot(x - x0, y - y0) >= target:
                break
        self.stop()
        self.get_logger().info(
            f'start reverse {target:.1f} m done at ({x:.2f}, {y:.2f})')

    def reverse_for(self, seconds, speed=-0.12):
        command = Twist()
        command.linear.x = speed
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.cmd_pub.publish(command)
            rclpy.spin_once(self, timeout_sec=0.05)
        self.stop()

    def pose_site(self):
        x, y, yaw = self.pose_map()
        return x + self.offset[0], y + self.offset[1], yaw

    def door_approach(self):
        """Creep through a 0.9 m door: hold the door centreline, low speed."""
        door = (float(self.get_parameter('door_x').value),
                float(self.get_parameter('door_y').value))
        heading = math.radians(float(self.get_parameter('door_heading_deg').value))
        entry = float(self.get_parameter('door_entry').value)
        speed = float(self.get_parameter('door_speed').value)
        timeout = float(self.get_parameter('door_timeout').value)
        axis = (math.cos(heading), math.sin(heading))
        lateral = (-math.sin(heading), math.cos(heading))
        self.get_logger().info(
            f'door mode: door {door}, heading {math.degrees(heading):.0f} deg, entry {entry} m')
        start = time.monotonic()
        command = Twist()
        while time.monotonic() - start < timeout:
            try:
                x, y, yaw = self.pose_site()
            except Exception:
                rclpy.spin_once(self, timeout_sec=0.05)
                continue
            if self.on_lawn(x, y):
                self.stop()
                self.get_logger().error(f'lawn under the car at ({x:.2f}, {y:.2f}); door approach aborted')
                return False
            dx, dy = x - door[0], y - door[1]
            along = dx * axis[0] + dy * axis[1]
            cross = dx * lateral[0] + dy * lateral[1]
            desired = heading - max(-0.6, min(0.6, 2.0 * cross))
            error = math.atan2(math.sin(desired - yaw), math.cos(desired - yaw))
            command.linear.x = speed
            command.angular.z = max(-0.8, min(0.8, 1.5 * error))
            self.cmd_pub.publish(command)
            self.get_logger().info(
                f'door: along {along:.2f} cross {cross:.2f} yaw_err {math.degrees(error):.0f}',
                throttle_duration_sec=1.0)
            if along >= entry - 0.15:
                self.stop()
                self.get_logger().info('door passed')
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        self.stop()
        self.get_logger().error('door approach timed out')
        return False

    def run(self):
        waypoints = read_route(self.route_csv)
        self.get_logger().info(f'route {self.route_csv}: {len(waypoints)} waypoints')
        self.wait_servers(30.0)
        self.start_reverse()
        # Let the TF buffer fill before the first plan.
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)
        for index, (x, y, yaw) in enumerate(waypoints):
            self.get_logger().info(f'waypoint {index + 1}/{len(waypoints)}: ({x:.2f}, {y:.2f})')
            ok = False
            for attempt in range(6):
                path = self.plan(x, y, yaw)
                if path is None:
                    self.get_logger().warn(
                        f'no path to waypoint {index + 1} (attempt {attempt + 1})')
                    continue
                self.get_logger().info(f'path has {len(path.poses)} poses')
                if bool(self.get_parameter('creep_mode').value):
                    done = self.creep_path(path)
                else:
                    done = self.drive(path)
                if done:
                    ok = True
                    break
                self.get_logger().warn(
                    f'follow failed at waypoint {index + 1} (attempt {attempt + 1}); backing up')
                self.reverse_for(1.2)
            if not ok:
                self.stop()
                return False
        self.get_logger().info('route complete')
        self.stop()
        if bool(self.get_parameter('door_mode').value):
            if not self.door_approach():
                return False
        return True


def main(args=None):
    rclpy.init(args=args)
    node = RouteClient()
    try:
        ok = node.run()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(0 if ok else 1)
