#!/usr/bin/env python3
"""Offline 2D SLAM from recorded scans + odometry.

Pipeline:
  1. load recorded npz (ranges, odom poses, angle table)
  2. keyframes every N scans
  3. scan-to-submap correlative matching (sequential) -> refined poses
  4. loop closures by matching against previously seen map areas
  5. sparse pose-graph optimisation (scipy least_squares, soft_l1)
  6. render a site-frame occupancy grid (free/unknown/occupied) and PGM/YAML

No simulator ground truth is used: only lidar + wheel odometry.
"""

import argparse
import math
from pathlib import Path

import numpy as np
import yaml
from scipy.ndimage import gaussian_filter
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

RES = 0.05
SITE_X0, SITE_Y0, SITE_W, SITE_H = -30.0, -20.0, 1200, 800
SPAWN = (-6.0, -13.0)


# ----- SE(2) helpers -------------------------------------------------------
def pose_xytheta(p):
    return float(p[0]), float(p[1]), float(p[2])


def compose(a, b):
    ax, ay, at = a
    bx, by, bt = b
    c, s = math.cos(at), math.sin(at)
    return np.array([ax + c * bx - s * by, ay + s * bx + c * by,
                     math.atan2(math.sin(at + bt), math.cos(at + bt))])


def invert(a):
    x, y, t = a
    c, s = math.cos(t), math.sin(t)
    return np.array([-(c * x + s * y), -(-s * x + c * y), -t])


def relative(a, b):
    return compose(invert(a), b)


def log_se2(t):
    x, y, th = t[0], t[1], math.atan2(math.sin(t[2]), math.cos(t[2]))
    return np.array([x, y, th])


# ----- scan processing -----------------------------------------------------
def load_recording(path, max_range=8.0):
    data = np.load(path)
    raw = data['ranges']
    ranges = raw.astype(np.float32) / 1000.0
    ranges[raw == 0] = np.nan
    ranges[ranges > max_range] = np.nan
    odom = data['poses'].astype(np.float64)
    amin, ainc, _, _ = data['angles']
    angles = amin + np.arange(ranges.shape[1]) * ainc
    return ranges, angles, odom


def scan_points(ranges, angles):
    valid = np.isfinite(ranges)
    r = ranges[valid]
    a = angles[valid]
    return np.stack([r * np.cos(a), r * np.sin(a)], axis=1).astype(np.float32)


def transform_points(points, pose):
    x, y, t = pose
    c, s = math.cos(t), math.sin(t)
    out = np.empty_like(points)
    out[:, 0] = c * points[:, 0] - s * points[:, 1] + x
    out[:, 1] = s * points[:, 0] + c * points[:, 1] + y
    return out


class Submap:
    """Local occupancy field around a pose, used as CSM target."""

    def __init__(self, center, size=10.0, res=0.05):
        self.center = center
        self.size = size
        self.res = res
        n = int(round(size / res))
        self.n = n
        self.hits = np.zeros((n, n), np.float32)
        self.free = np.zeros((n, n), np.float32)

    def world_to_cell(self, xy):
        return ((xy[:, 0] - (self.center[0] - self.size / 2)) / self.res,
                (xy[:, 1] - (self.center[1] - self.size / 2)) / self.res)

    def add_scan(self, points, pose):
        world = transform_points(points, pose)
        i, j = self.world_to_cell(world)
        i = np.floor(i).astype(int)
        j = np.floor(j).astype(int)
        ok = (i >= 0) & (i < self.n) & (j >= 0) & (j < self.n)
        np.add.at(self.hits, (j[ok], i[ok]), 1.0)

    def finish(self):
        score = self.hits - 0.15 * self.free
        score = np.maximum(score, 0.0)
        self.score = gaussian_filter(score, sigma=1.0)
        return self.score

    def sample(self, world_xy):
        i = (world_xy[:, 0] - (self.center[0] - self.size / 2)) / self.res - 0.5
        j = (world_xy[:, 1] - (self.center[1] - self.size / 2)) / self.res - 0.5
        ok = (i >= 0) & (i < self.n - 1) & (j >= 0) & (j < self.n - 1)
        i0 = np.clip(np.floor(i).astype(int), 0, self.n - 2)
        j0 = np.clip(np.floor(j).astype(int), 0, self.n - 2)
        frac_i = i - i0
        frac_j = j - j0
        s = (self.score[j0, i0] * (1 - frac_i) * (1 - frac_j) +
             self.score[j0, i0 + 1] * frac_i * (1 - frac_j) +
             self.score[j0 + 1, i0] * (1 - frac_i) * frac_j +
             self.score[j0 + 1, i0 + 1] * frac_i * frac_j)
        s[~ok] = 0.0
        return s


def csm_match(points, submap, guess, linear=0.15, angular=0.05,
              coarse=(3, 3), fine=(2, 2)):
    """Correlative scan matching of a point cloud against a submap."""
    best = (None, -1e18)
    steps = coarse[0]
    for di in range(-steps, steps + 1):
        for dj in range(-steps, steps + 1):
            for dk in range(-steps, steps + 1):
                dx = di * linear / steps
                dy = dj * linear / steps
                dt = dk * angular / steps
                pose = np.array([guess[0] + dx, guess[1] + dy, guess[2] + dt])
                world = transform_points(points, pose)
                score = float(submap.sample(world).sum())
                if score > best[1]:
                    best = (pose, score)
    pose = best[0]
    for k in range(2):
        for di in range(-fine[0], fine[0] + 1):
            for dj in range(-fine[0], fine[0] + 1):
                for dk in range(-fine[1], fine[1] + 1):
                    cand = np.array([pose[0] + di * linear / (steps * 2.0 * 2 ** k),
                                     pose[1] + dj * linear / (steps * 2.0 * 2 ** k),
                                     pose[2] + dk * angular / (steps * 2.0 * 2 ** k)])
                    world = transform_points(points, cand)
                    score = float(submap.sample(world).sum())
                    if score > best[1]:
                        best = (cand, score)
        pose = best[0]
    return best[0], best[1]


# ----- pose graph ----------------------------------------------------------
def optimise(initial, edges, iterations=30):
    """Sparse pose-graph optimisation. initial: (N,3), edges: list of
    (i, j, measured relative pose, weight)."""
    n = len(initial)
    x0 = initial.reshape(-1).copy()
    if n < 2 or not edges:
        return initial.copy()
    edge_index = np.array([[i, j] for i, j, _, _ in edges])
    meas = np.array([m for _, _, m, _ in edges])
    weights = np.array([w for *_, w in edges])

    sparsity = lil_matrix((3 * len(edges), 3 * n), dtype=int)
    for k, (i, j, _, _) in enumerate(edges):
        sparsity[3 * k:3 * k + 3, 3 * i:3 * i + 3] = 1
        sparsity[3 * k:3 * k + 3, 3 * j:3 * j + 3] = 1

    def residual(x):
        poses = x.reshape(n, 3)
        res = np.zeros((len(edges), 3))
        for k, (i, j, m, _) in enumerate(edges):
            pred = relative(poses[i], poses[j])
            err = relative(m, pred)
            res[k] = log_se2(err) * math.sqrt(weights[k])
        return res.reshape(-1)

    sol = least_squares(residual, x0, jac_sparsity=sparsity.tocsr(),
                        method='trf', loss='soft_l1', f_scale=0.1,
                        max_nfev=iterations, verbose=0)
    return sol.x.reshape(n, 3)


# ----- rendering -----------------------------------------------------------
def render_map(ranges, angles, poses, out_dir, threshold=(2, 0.4)):
    hits = np.zeros((SITE_H, SITE_W), np.uint16)
    free = np.zeros((SITE_H, SITE_W), np.uint16)
    steps = np.arange(1, int(0.1 / 0.05) + 1) * 0.05  # unused placeholder
    max_steps = int(8.0 / 0.1)
    for k in range(len(ranges)):
        row = ranges[k]
        valid = np.isfinite(row)
        if not valid.any():
            continue
        pose = poses[k]
        x, y, t = pose[0] + SPAWN[0], pose[1] + SPAWN[1], pose[2]
        r = row[valid]
        a = angles[valid] + t
        # free sampling every 0.1 m
        step = 0.1
        n_steps = np.minimum((r / step).astype(int), max_steps)
        max_n = int(n_steps.max()) if len(n_steps) else 0
        if max_n > 0:
            idx = np.arange(1, max_n + 1)[None, :]
            mask = idx <= n_steps[:, None]
            rr = idx * step
            xs = x + np.cos(a)[:, None] * rr
            ys = y + np.sin(a)[:, None] * rr
            ii = np.floor((xs[mask] - SITE_X0) / RES).astype(np.int32)
            jj = np.floor((ys[mask] - SITE_Y0) / RES).astype(np.int32)
            ok = (ii >= 0) & (ii < SITE_W) & (jj >= 0) & (jj < SITE_H)
            np.add.at(free, (jj[ok], ii[ok]), 1)
        ex = x + np.cos(a) * r
        ey = y + np.sin(a) * r
        ii = np.floor((ex - SITE_X0) / RES).astype(np.int32)
        jj = np.floor((ey - SITE_Y0) / RES).astype(np.int32)
        ok = (ii >= 0) & (ii < SITE_W) & (jj >= 0) & (jj < SITE_H)
        np.add.at(hits, (jj[ok], ii[ok]), 1)

    min_hits, ratio = threshold
    total = free.astype(np.float32) + hits.astype(np.float32)
    occ_ratio = np.divide(hits, total, out=np.zeros_like(total), where=total > 0)
    occupied = ((hits >= min_hits) & (occ_ratio > ratio)) | ((hits >= 1) & (free == 0))
    is_free = (free >= 1) & ~occupied
    image = np.full((SITE_H, SITE_W), 205, np.uint8)
    image[is_free] = 254
    image[occupied] = 0
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    header = f'P5\n{SITE_W} {SITE_H}\n255\n'.encode()
    (out_dir / 'campus.pgm').write_bytes(header + np.flipud(image).tobytes())
    (out_dir / 'campus.yaml').write_text(
        'image: campus.pgm\nmode: trinary\nresolution: 0.05\n'
        f'origin: [{SITE_X0}, {SITE_Y0}, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.18\n')
    return image


# ----- main pipeline -------------------------------------------------------
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--npz', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--keyframe', type=int, default=10)
    parser.add_argument('--submap-keyframes', type=int, default=15)
    parser.add_argument('--loop-distance', type=float, default=2.5)
    parser.add_argument('--loop-gap', type=int, default=40)
    parser.add_argument('--no-loop', action='store_true')
    args = parser.parse_args()

    ranges, angles, odom = load_recording(args.npz)
    n = len(ranges)
    print(f'loaded {n} scans')
    kf_idx = list(range(0, n, args.keyframe))
    points = [scan_points(ranges[i], angles) for i in kf_idx]
    kf_odom = odom[kf_idx]
    print(f'keyframes {len(kf_idx)}')

    # Odom frame is anchored at the spawn pose (known site coordinate), so the
    # raw odom poses are already a valid map-frame initial guess.
    poses = kf_odom.copy()

    # sequential scan-to-submap refinement
    for k in range(1, len(kf_idx)):
        lo = max(0, k - args.submap_keyframes)
        recent = range(lo, k)
        submap = Submap((poses[k][0], poses[k][1]), size=10.0)
        for j in recent:
            submap.add_scan(points[j], poses[j])
        submap.finish()
        match, score = csm_match(points[k], submap, poses[k], linear=0.20, angular=0.06)
        poses[k] = match
        if k % 50 == 0:
            print(f'  matched {k}/{len(kf_idx)} score {score:.1f}')
    # rebuild submap each time because poses shifted; repeat one more pass
    for k in range(1, len(kf_idx)):
        lo = max(0, k - args.submap_keyframes)
        submap = Submap((poses[k][0], poses[k][1]), size=10.0)
        for j in range(lo, k):
            submap.add_scan(points[j], poses[j])
        submap.finish()
        match, score = csm_match(points[k], submap, poses[k], linear=0.10, angular=0.03)
        poses[k] = match

    edges = []
    for k in range(1, len(kf_idx)):
        m = relative(kf_odom[k - 1], kf_odom[k])
        edges.append((k - 1, k, m, 1.0))
    loops = 0
    if not args.no_loop:
        for k in range(args.loop_gap, len(kf_idx)):
            best = None
            for j in range(0, k - args.loop_gap):
                if np.hypot(poses[k][0] - poses[j][0], poses[k][1] - poses[j][1]) > args.loop_distance:
                    continue
                submap = Submap((poses[j][0], poses[j][1]), size=12.0)
                for jj in range(max(0, j - 10), min(len(kf_idx), j + 11)):
                    submap.add_scan(points[jj], poses[jj])
                submap.finish()
                match, score = csm_match(points[k], submap, poses[k],
                                         linear=0.40, angular=0.10)
                if best is None or score > best[1]:
                    best = (match, score, j)
            if best is not None:
                match, score, j = best
                shift = np.hypot(match[0] - poses[k][0], match[1] - poses[k][1])
                if shift < 0.5:
                    m = relative(invert(poses[j]), poses[k])
                    edges.append((j, k, m, 2.0))
                    loops += 1
    print(f'loop constraints {loops}')

    if loops:
        poses = optimise(poses, edges)
        print('pose graph optimised')

    # per-scan poses: interpolate between keyframes in odom space
    all_poses = np.zeros((n, 3))
    for s in range(n):
        k = min(len(kf_idx) - 1, s // args.keyframe)
        k0 = kf_idx[k]
        if k + 1 < len(kf_idx):
            k1 = kf_idx[k + 1]
            w = (s - k0) / max(1, (k1 - k0))
            base = poses[k]
            delta = relative(kf_odom[k], odom[s])
            all_poses[s] = compose(base, delta)
        else:
            delta = relative(kf_odom[k], odom[s])
            all_poses[s] = compose(poses[k], delta)

    render_map(ranges, angles, all_poses, args.out)
    print(f'wrote map to {args.out}')


if __name__ == '__main__':
    main()
