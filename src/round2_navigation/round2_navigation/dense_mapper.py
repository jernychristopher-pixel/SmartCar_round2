"""Dense occupancy mapper: lidar + slam_toolbox poses -> site-frame grid.

slam_toolbox only marks free cells along individual beams, leaving radial gaps
at range. This node interpolates between adjacent beams (0.5 deg) and
rasterises every 5 cm cell, producing a dense map for P1 submission.
"""

import math
import time
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger

RES = 0.05
X0, Y0, W, H = -30.0, -20.0, 1200, 800


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class DenseMapper(Node):
    def __init__(self):
        super().__init__('dense_mapper')
        self.declare_parameter('spawn_x', -6.0)
        self.declare_parameter('spawn_y', -13.0)
        self.declare_parameter('max_range', 6.0)
        self.declare_parameter('output_dir', '')
        self.declare_parameter('init_pgm', '')
        self.declare_parameter('save_counters', True)
        self.spawn = (self.get_parameter('spawn_x').value,
                      self.get_parameter('spawn_y').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.free = np.zeros((H, W), np.uint16)
        self.hit = np.zeros((H, W), np.uint16)
        self.steps = np.arange(1, int(self.max_range / RES) + 1) * RES
        init_pgm = self.get_parameter('init_pgm').value
        if init_pgm:
            raw = open(init_pgm, 'rb').read().split(b'\n', 3)
            iw, ih = map(int, raw[1].split())
            pixels = np.frombuffer(raw[3], np.uint8)[:iw * ih].reshape(ih, iw)
            pixels = np.flipud(pixels)
            if (iw, ih) == (W, H):
                self.free[pixels == 254] = 2
                self.hit[pixels == 0] = 2
                self.get_logger().info(
                    f'initialised from {init_pgm}: free {int((pixels == 254).sum())} '
                    f'occupied {int((pixels == 0).sum())}')
            else:
                self.get_logger().warn(f'init map size mismatch {iw}x{ih}, ignored')
        self.last_scan = 0.0
        self.scans = 0
        self.tf_fail = 0
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_service(Trigger, '~/save', self.on_save)
        self.get_logger().info('dense mapper ready')

    def on_scan(self, msg):
        now = time.monotonic()
        if now - self.last_scan < 0.2:
            return
        self.last_scan = now
        try:
            # Use the latest map->lidar transform: map->odom is produced after
            # the scan, so a scan-stamp lookup would extrapolate. At 10 Hz the
            # residual timing error is a few centimetres at driving speed.
            tf = self.buffer.lookup_transform('map', msg.header.frame_id, Time(),
                                              timeout=Duration(seconds=0.3))
        except Exception:
            self.tf_fail += 1
            return
        px = tf.transform.translation.x + self.spawn[0]
        py = tf.transform.translation.y + self.spawn[1]
        yaw = yaw_from_quaternion(tf.transform.rotation)
        count = len(msg.ranges)
        if count < 8:
            return
        angles = msg.angle_min + np.arange(count) * msg.angle_increment
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        ranges[~np.isfinite(ranges)] = self.max_range
        ranges = np.clip(ranges, msg.range_min, self.max_range)
        # interpolate to 0.5 deg beams to fill radial gaps
        n = int(round((angles[-1] - angles[0]) / math.radians(0.5))) + 1
        fine = np.linspace(angles[0], angles[-1], max(n, 8))
        idx = np.interp(fine, angles, np.arange(count))
        lo = np.floor(idx).astype(int)
        hi = np.minimum(lo + 1, count - 1)
        frac = idx - lo
        r = ranges[lo] * (1 - frac) + ranges[hi] * frac
        world_angles = yaw + fine
        dirs = np.stack([np.cos(world_angles), np.sin(world_angles)], axis=1)
        # free space: vectorised sample grid
        pts = dirs[None, :, :] * self.steps[:, None, None] + np.array([px, py])[None, None, :]
        valid = self.steps[:, None] < (r[None, :] - RES)
        i = np.floor((pts[..., 0] - X0) / RES).astype(np.int32)
        j = np.floor((pts[..., 1] - Y0) / RES).astype(np.int32)
        ok = valid & (i >= 0) & (i < W) & (j >= 0) & (j < H)
        flat = (j[ok].astype(np.int64) * W + i[ok].astype(np.int64))
        self.free += np.bincount(flat, minlength=W * H).reshape(H, W).astype(np.uint16)
        # endpoints
        ex = px + dirs[:, 0] * r
        ey = py + dirs[:, 1] * r
        ei = np.floor((ex - X0) / RES).astype(np.int32)
        ej = np.floor((ey - Y0) / RES).astype(np.int32)
        hit_ok = (r < self.max_range - 0.01) & (ei >= 0) & (ei < W) & (ej >= 0) & (ej < H)
        hit_flat = (ej[hit_ok].astype(np.int64) * W + ei[hit_ok].astype(np.int64))
        self.hit += np.bincount(hit_flat, minlength=W * H).reshape(H, W).astype(np.uint16)
        self.scans += 1
        if self.scans % 100 == 0:
            self.get_logger().info(f'scans {self.scans}, tf_fail {self.tf_fail}')

    def on_save(self, request, response):
        out = self.get_parameter('output_dir').value
        if not out:
            stamp = time.strftime('%Y%m%d-%H%M%S')
            out = f'/home/jerry/SmartCar/22round2-solution/maps/runs/dense-{stamp}'
        path = Path(out)
        path.mkdir(parents=True, exist_ok=True)
        total = self.free.astype(np.float64) + self.hit.astype(np.float64)
        ratio = np.divide(self.hit, total, out=np.zeros_like(total), where=total > 0)
        occupied = ((self.hit >= 2) & (ratio > 0.4)) | ((self.hit >= 1) & (self.free == 0))
        free = (self.free >= 1) & ~occupied
        image = np.full((H, W), 205, np.uint8)
        image[free] = 254
        image[occupied] = 0
        header = f'P5\n{W} {H}\n255\n'.encode()
        (path / 'campus.pgm').write_bytes(header + np.flipud(image).tobytes())
        (path / 'campus.yaml').write_text(
            'image: campus.pgm\nmode: trinary\nresolution: 0.05\n'
            f'origin: [{X0}, {Y0}, 0]\nnegate: 0\n'
            'occupied_thresh: 0.65\nfree_thresh: 0.18\n')
        if bool(self.get_parameter('save_counters').value):
            np.savez_compressed(path / 'counters.npz', free=self.free, hit=self.hit)
        response.success = True
        response.message = str(path)
        self.get_logger().info(f'saved dense map to {path}')
        return response


def main():
    rclpy.init()
    node = DenseMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
