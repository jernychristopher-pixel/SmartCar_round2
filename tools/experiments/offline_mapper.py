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
        self.score = np.zeros((n, n), np.float32)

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




def icp_refine(points, submap, pose, iters=12, max_corr=0.5, res=0.05):
    """2-D point-to-point ICP refinement of `pose` against submap hits."""
    from scipy.spatial import cKDTree
    ys, xs = np.where(submap.hits > 0)
    if len(xs) < 30:
        return pose
    tx = submap.center[0] - submap.size / 2 + (xs + 0.5) * res
    ty = submap.center[1] - submap.size / 2 + (ys + 0.5) * res
    target = np.stack([tx, ty], axis=1)
    tree = cKDTree(target)
    cur = pose.copy()
    for _ in range(iters):
        world = transform_points(points, cur)
        dist, idx = tree.query(world, distance_upper_bound=max_corr)
        ok = np.isfinite(dist)
        if ok.sum() < 20:
            break
        src = points[ok]
        dst = target[idx[ok]]
        ms, md = src.mean(axis=0), dst.mean(axis=0)
        Hm = (src - ms).T @ (dst - md)
        U, S, Vt = np.linalg.svd(Hm)
        R = Vt.T @ U.T
        if np.linalg.det(R) < 0:
            Vt[-1] *= -1
            R = Vt.T @ U.T
        t = md - R @ ms
        th = math.atan2(R[1, 0], R[0, 0])
        cur = np.array([t[0], t[1], th])
        if np.hypot(t[0] - pose[0], t[1] - pose[1]) > 1.0:
            return pose
    return cur


# ----- global map scan matching --------------------------------------------
class GlobalMap:
    def __init__(self):
        self.origin = (SITE_X0 - 0.0, SITE_Y0 - 0.0)  # map-frame bounds reused
        self.w = SITE_W
        self.h = SITE_H
        self.hits = np.zeros((self.h, self.w), np.float32)
        self.free = np.zeros((self.h, self.w), np.float32)
        self.score = np.zeros((self.h, self.w), np.float32)
        self.count = 0

    def insert(self, points, pose):
        world = transform_points(points, pose)
        i = np.floor((world[:, 0] - self.origin[0]) / RES).astype(int)
        j = np.floor((world[:, 1] - self.origin[1]) / RES).astype(int)
        ok = (i >= 0) & (i < self.w) & (j >= 0) & (j < self.h)
        np.add.at(self.hits, (j[ok], i[ok]), 1.0)
        # free space along beams (subsampled, vectorised per scan)
        sx, sy, _ = pose
        for k in range(0, len(points), 2):
            dx = world[k, 0] - sx
            dy = world[k, 1] - sy
            steps = max(1, int(np.hypot(dx, dy) / 0.1))
            t = np.linspace(0.0, 0.9, steps)
            xs = sx + dx * t
            ys = sy + dy * t
            ii = np.floor((xs - self.origin[0]) / RES).astype(int)
            jj = np.floor((ys - self.origin[1]) / RES).astype(int)
            ok2 = (ii >= 0) & (ii < self.w) & (jj >= 0) & (jj < self.h)
            np.add.at(self.free, (jj[ok2], ii[ok2]), 1.0)
        self.count += 1

    def refresh(self):
        score = self.hits - 0.1 * self.free
        self.score = gaussian_filter(np.maximum(score, 0.0), sigma=1.0)

    def crop(self, center, size=14.0):
        sub = Submap(center, size=size)
        x0 = int((center[0] - size / 2 - self.origin[0]) / RES)
        y0 = int((center[1] - size / 2 - self.origin[1]) / RES)
        n = sub.n
        xs0, ys0 = max(0, x0), max(0, y0)
        xs1, ys1 = min(self.w, x0 + n), min(self.h, y0 + n)
        if xs1 > xs0 and ys1 > ys0:
            sub.score[ys0 - y0:ys1 - y0, xs0 - x0:xs1 - x0] = \
                self.score[ys0:ys1, xs0:xs1]
            sub.hits[ys0 - y0:ys1 - y0, xs0 - x0:xs1 - x0] = \
                self.hits[ys0:ys1, xs0:xs1]
        return sub


def run_global_mapping(points, poses, iterations=2):
    """Scan-to-map matching; wide re-localisation search where the map exists,
    odometry fallback in unexplored areas."""
    gmap = GlobalMap()
    for it in range(iterations):
        gmap.hits[:] = 0.0
        gmap.free[:] = 0.0
        gmap.count = 0
        gmap.insert(points[0], poses[0])
        gmap.refresh()
        lin = 0.60 if it == 0 else 0.25
        ang = 0.18 if it == 0 else 0.08
        matched = 0
        for k in range(1, len(points)):
            sub = gmap.crop((poses[k][0], poses[k][1]), size=14.0)
            local = float(sub.hits.sum())
            if local > 40.0:
                before = score_at(points[k], sub, poses[k])
                match, score = csm_match(points[k], sub, poses[k],
                                         linear=lin, angular=ang)
                if score > 1.25 * max(before, 1.0):
                    match = icp_refine(points[k], sub, match)
                    poses[k] = match
                    matched += 1
            gmap.insert(points[k], poses[k])
            if gmap.count % 8 == 0:
                gmap.refresh()
        gmap.refresh()
        print(f'global mapping iteration {it}: {matched} re-localisations')
    return poses



def run_graph_mapping(points, kf_odom, iterations=2, loop_distance=3.0,
                      loop_gap=40, submap_kfs=16):
    """Pose-graph pipeline: local scan-to-submap tracking, validated loop
    closures, sparse optimisation, then re-render."""
    poses = kf_odom.copy()
    # --- local tracking pass (drift reduction) ---
    for _ in range(iterations):
        for k in range(1, len(points)):
            lo = max(0, k - submap_kfs)
            sub = build_submap(points, poses, range(lo, k), poses[k], size=10.0)
            before = score_at(points[k], sub, poses[k])
            match, score = csm_match(points[k], sub, poses[k],
                                     linear=0.25, angular=0.08)
            if score > 1.15 * max(before, 1.0):
                poses[k] = match
    # --- loop closure detection with consistency validation ---
    edges = []
    for k in range(1, len(points)):
        edges.append((k - 1, k, relative(kf_odom[k - 1], kf_odom[k]), 1.0))
    loops = 0
    for k in range(loop_gap, len(points)):
        cands = []
        for j in range(0, k - loop_gap):
            d = math.hypot(poses[k][0] - poses[j][0], poses[k][1] - poses[j][1])
            if d < loop_distance:
                cands.append((d, j))
        cands.sort()
        for _, j in cands[:3]:
            lo, hi = max(0, j - submap_kfs // 2), min(len(points), j + submap_kfs // 2 + 1)
            sub = build_submap(points, poses, range(lo, hi), poses[j], size=14.0)
            before = score_at(points[k], sub, poses[k])
            match, score = csm_match(points[k], sub, poses[k],
                                     linear=0.8, angular=0.2)
            if score < 1.3 * max(before, 1.0) or score < 25.0:
                continue
            measured = relative(poses[j], match)
            predicted = relative(poses[j], poses[k])
            dt = math.hypot(measured[0] - predicted[0], measured[1] - predicted[1])
            dr = abs(math.atan2(math.sin(measured[2] - predicted[2]),
                                math.cos(measured[2] - predicted[2])))
            if dt > 0.6 or dr > 0.2:
                continue
            edges.append((j, k, measured, 3.0))
            loops += 1
            break
    print(f'graph mapping: {loops} loop closures, {len(edges)} edges')
    if len(edges) > len(points) - 1:
        poses = optimise(poses, edges)
        print('pose graph optimised')
    return poses


# ----- main pipeline -------------------------------------------------------
def score_at(points, submap, pose):
    world = transform_points(points, pose)
    return float(submap.sample(world).sum())


def build_submap(points, poses, indices, center, size=10.0):
    submap = Submap((center[0], center[1]), size=size)
    for j in indices:
        submap.add_scan(points[j], poses[j])
    submap.finish()
    return submap


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--npz', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--keyframe', type=int, default=10)
    parser.add_argument('--submap-keyframes', type=int, default=20)
    parser.add_argument('--loop-distance', type=float, default=3.0)
    parser.add_argument('--loop-gap', type=int, default=30)
    parser.add_argument('--iterations', type=int, default=3)
    parser.add_argument('--no-loop', action='store_true')
    parser.add_argument('--no-match', action='store_true')
    parser.add_argument('--mode', choices=['global', 'posegraph', 'graph2'], default='posegraph')
    args = parser.parse_args()

    ranges, angles, odom = load_recording(args.npz)
    n = len(ranges)
    kf_idx = list(range(0, n, args.keyframe))
    points = [scan_points(ranges[i], angles) for i in kf_idx]
    kf_odom = odom[kf_idx].copy()
    print(f'loaded {n} scans, {len(kf_idx)} keyframes')

    # odom frame is anchored at the spawn pose, so raw odom is a valid guess
    poses = kf_odom.copy()
    if args.mode == 'graph2' and not args.no_match:
        poses = run_graph_mapping(points, kf_odom, iterations=max(1, args.iterations))
        all_poses = np.zeros((n, 3))
        for s in range(n):
            k = min(len(kf_idx) - 1, s // args.keyframe)
            delta = relative(kf_odom[k], odom[s])
            all_poses[s] = compose(poses[k], delta)
        render_map(ranges, angles, all_poses, args.out)
        print(f'wrote map to {args.out}')
        return
    if args.mode == 'global' and not args.no_match:
        poses = run_global_mapping(points, poses, iterations=max(1, args.iterations))
        all_poses = np.zeros((n, 3))
        for s in range(n):
            k = min(len(kf_idx) - 1, s // args.keyframe)
            delta = relative(kf_odom[k], odom[s])
            all_poses[s] = compose(poses[k], delta)
        render_map(ranges, angles, all_poses, args.out)
        print(f'wrote map to {args.out}')
        return
    if args.no_match:
        args.iterations = 0

    scan_edges = []
    for iteration in range(max(1, args.iterations)):
        search_lin = 0.30 if iteration == 0 else 0.12
        search_ang = 0.10 if iteration == 0 else 0.04
        scan_edges = []
        for k in range(1, len(kf_idx)):
            lo = max(0, k - args.submap_keyframes)
            submap = build_submap(points, poses, range(lo, k), poses[k], size=10.0)
            before = score_at(points[k], submap, poses[k])
            match, score = csm_match(points[k], submap, poses[k],
                                     linear=search_lin, angular=search_ang)
            if score >= before:
                poses[k] = match
            scan_edges.append((k - 1, k, relative(poses[k - 1], poses[k]), 2.0))
        print(f'iteration {iteration}: sequential matching done')
    if args.no_match:
        scan_edges = [(k - 1, k, relative(kf_odom[k - 1], kf_odom[k]), 1.0)
                      for k in range(1, len(kf_idx))]

    edges = list(scan_edges)
    loops = 0
    if not args.no_loop and not args.no_match:
        from scipy.spatial import cKDTree
        tree = cKDTree(poses[:, :2])
        for k in range(args.loop_gap, len(kf_idx)):
            if k % 2:
                continue
            cand = tree.query_ball_point(poses[k, :2], args.loop_distance)
            cand = [j for j in cand if j < k - args.loop_gap]
            if not cand:
                continue
            cand = sorted(cand, key=lambda j: np.hypot(*(poses[k, :2] - poses[j, :2])))[:3]
            best = None
            for j in cand:
                lo = max(0, j - 8)
                hi = min(len(kf_idx), j + 9)
                submap = build_submap(points, poses, range(lo, hi), poses[j], size=14.0)
                before = score_at(points[k], submap, poses[k])
                match, score = csm_match(points[k], submap, poses[k],
                                         linear=0.70, angular=0.15)
                if score > 1.3 * max(before, 1.0) and score > 25.0:
                    if best is None or score > best[1]:
                        best = (match, score, j)
            if best is not None:
                match, score, j = best
                edges.append((j, k, relative(poses[j], match), 3.0))
                loops += 1
        print(f'loop constraints {loops}')

    if edges:
        poses = optimise(poses, edges)
        print('pose graph optimised')

    all_poses = np.zeros((n, 3))
    for s in range(n):
        k = min(len(kf_idx) - 1, s // args.keyframe)
        delta = relative(kf_odom[k], odom[s])
        all_poses[s] = compose(poses[k], delta)

    render_map(ranges, angles, all_poses, args.out)
    print(f'wrote map to {args.out}')


if __name__ == '__main__':
    main()
