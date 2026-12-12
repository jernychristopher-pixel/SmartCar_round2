#!/usr/bin/env python3
"""Stitch independently mapped short chunks into one globally consistent map.

Each chunk (a few minutes of driving) is mapped on its own with scan-to-map
matching, then anchored to the accumulated global map with a rigid transform
found by correlative relocalisation. Chunk-local drift stays small while the
global map keeps growing, avoiding the long-session smear of a single online
map.
"""

import argparse
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import gaussian_filter, binary_dilation

import offline_mapper as om
from offline_mapper import (RES, SITE_X0, SITE_Y0, SITE_W, SITE_H, SPAWN,
                            GlobalMap, Submap, compose, relative,
                            transform_points, scan_points, csm_match)


def build_chunk_map(ranges, angles, odom, keyframe=10, iterations=1):
    n = len(ranges)
    kf_idx = list(range(0, n, keyframe))
    points = [scan_points(ranges[i], angles) for i in kf_idx]
    poses = odom[kf_idx].copy()
    gmap = GlobalMap()
    for _ in range(iterations):
        gmap.hits[:] = 0.0
        gmap.free[:] = 0.0
        gmap.count = 0
        gmap.insert(points[0], poses[0])
        gmap.refresh()
        for k in range(1, len(points)):
            sub = gmap.crop((poses[k][0], poses[k][1]), size=14.0)
            before = float(sub.sample(transform_points(points[k], poses[k])).sum())
            match, score = csm_match(points[k], sub, poses[k],
                                     linear=0.30, angular=0.10)
            if score > 1.1 * max(before, 1.0):
                poses[k] = match
            gmap.insert(points[k], poses[k])
            if gmap.count % 8 == 0:
                gmap.refresh()
        gmap.refresh()
    return kf_idx, points, poses, gmap


def _score_candidates(points, poses, offsets, dth, score_map, origin):
    """Vectorised CSM score of a rigid transform family (dx,dy grid at fixed dth)."""
    h, w = score_map.shape
    c, s = math.cos(dth), math.sin(dth)
    pts = []
    for i in range(len(points)):
        p = poses[i]
        wp = transform_points(points[i], p)
        q = np.empty_like(wp)
        q[:, 0] = c * wp[:, 0] - s * wp[:, 1] + SPAWN[0]
        q[:, 1] = s * wp[:, 0] + c * wp[:, 1] + SPAWN[1]
        pts.append(q)
    total = np.zeros(len(offsets))
    for q in pts:
        xs = q[None, :, 0] + offsets[:, 0:1]
        ys = q[None, :, 1] + offsets[:, 1:2]
        ii = (xs - origin[0]) / RES - 0.5
        jj = (ys - origin[1]) / RES - 0.5
        ok = (ii >= 0) & (ii < w - 1) & (jj >= 0) & (jj < h - 1)
        ii0 = np.clip(np.floor(ii).astype(int), 0, w - 2)
        jj0 = np.clip(np.floor(jj).astype(int), 0, h - 2)
        fi = np.clip(ii - ii0, 0, 1)
        fj = np.clip(jj - jj0, 0, 1)
        sm = (score_map[jj0, ii0] * (1 - fi) * (1 - fj) +
              score_map[jj0, ii0 + 1] * fi * (1 - fj) +
              score_map[jj0 + 1, ii0] * (1 - fi) * fj +
              score_map[jj0 + 1, ii0 + 1] * fi * fj)
        sm[~ok] = 0.0
        total += sm.sum(axis=1)
    return total


def relocalise(points_kf, poses_kf, score_map, origin, search=(-0.8, 0.8, 0.05),
               dth_range=(-0.08, 0.08, 0.01)):
    score_map = gaussian_filter(score_map.astype(np.float32), sigma=1.0)
    keep = max(2, min(len(points_kf), 12))
    stride = max(1, len(points_kf) // keep)
    idx = list(range(0, len(points_kf), stride))[:keep]
    pts = [points_kf[i] for i in idx]
    pss = [poses_kf[i] for i in idx]
    dxs = np.arange(search[0], search[1] + 1e-9, search[2])
    dys = np.arange(search[0], search[1] + 1e-9, search[2])
    grid = np.stack(np.meshgrid(dxs, dys, indexing='ij'), axis=-1).reshape(-1, 2)
    dths = np.arange(dth_range[0], dth_range[1] + 1e-9, dth_range[2])
    best = (None, -1e18)
    zero_score = None
    for dth in dths:
        total = _score_candidates(pts, pss, grid, dth, score_map, origin)
        m = int(np.argmax(total))
        if total[m] > best[1]:
            best = ((grid[m, 0], grid[m, 1], dth), float(total[m]))
        if zero_score is None:
            zmask = (np.abs(grid[:, 0]) < 1e-6) & (np.abs(grid[:, 1]) < 1e-6)
            if zmask.any():
                zero_score = float(total[zmask][0])
    # fine refinement around the best candidate
    cdx, cdy, cth = best[0]
    fine = np.stack(np.meshgrid(np.arange(cdx - 0.06, cdx + 0.061, 0.01),
                                np.arange(cdy - 0.06, cdy + 0.061, 0.01),
                                indexing='ij'), axis=-1).reshape(-1, 2)
    for dth in np.arange(cth - 0.01, cth + 0.0101, 0.002):
        total = _score_candidates(pts, pss, fine, dth, score_map, origin)
        m = int(np.argmax(total))
        if total[m] > best[1]:
            best = ((fine[m, 0], fine[m, 1], dth), float(total[m]))
    return best[0], best[1], zero_score if zero_score is not None else 0.0


def insert_scans(acc_hits, acc_free, ranges, angles, odom, kf_idx, poses,
                 kf_odom, transform, max_range=8.0, free_step=0.1):
    dx, dy, dth = transform
    c, s = math.cos(dth), math.sin(dth)
    for i in range(len(ranges)):
        k = min(len(kf_idx) - 1, i // max(1, (kf_idx[1] - kf_idx[0]) if len(kf_idx) > 1 else 1))
        base = poses[k]
        delta = relative(kf_odom[k], odom[i])
        p = compose(base, delta)
        # odom -> site with rigid correction
        px = c * p[0] - s * p[1] + SPAWN[0] + dx
        py = s * p[0] + c * p[1] + SPAWN[1] + dy
        pyaw = p[2] + dth
        row = ranges[i]
        valid = np.isfinite(row) & (row > 0.05) & (row <= max_range)
        if not valid.any():
            continue
        r = row[valid]
        a = angles[valid] + pyaw
        # free samples along the rays
        step = free_step
        n_steps = np.minimum((r / step).astype(int), int(max_range / step))
        max_n = int(n_steps.max())
        if max_n > 0:
            idx = np.arange(1, max_n + 1)[None, :]
            mask = idx <= n_steps[:, None]
            rr = idx * step
            xs = px + np.cos(a)[:, None] * rr
            ys = py + np.sin(a)[:, None] * rr
            ii = np.floor((xs[mask] - SITE_X0) / RES).astype(np.int32)
            jj = np.floor((ys[mask] - SITE_Y0) / RES).astype(np.int32)
            ok = (ii >= 0) & (ii < SITE_W) & (jj >= 0) & (jj < SITE_H)
            np.add.at(acc_free, (jj[ok], ii[ok]), 1)
        ex = px + np.cos(a) * r
        ey = py + np.sin(a) * r
        ii = np.floor((ex - SITE_X0) / RES).astype(np.int32)
        jj = np.floor((ey - SITE_Y0) / RES).astype(np.int32)
        ok = (ii >= 0) & (ii < SITE_W) & (jj >= 0) & (jj < SITE_H)
        np.add.at(acc_hits, (jj[ok], ii[ok]), 1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--npz', nargs='+', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--chunk', type=int, default=2500)
    parser.add_argument('--keyframe', type=int, default=10)
    parser.add_argument('--min-score', type=float, default=6.0)
    args = parser.parse_args()

    acc_hits = np.zeros((SITE_H, SITE_W), np.float32)
    acc_free = np.zeros((SITE_H, SITE_W), np.float32)
    global_map = GlobalMap()
    first = True
    transform = (0.0, 0.0, 0.0)
    rows = []
    for path in args.npz:
        ranges_all, angles, odom_all = om.load_recording(path)
        n = len(ranges_all)
        for start in range(0, n, args.chunk):
            end = min(n, start + args.chunk)
            ranges = ranges_all[start:end]
            odom = odom_all[start:end]
            kf_idx, points, poses, gmap = build_chunk_map(
                ranges, angles, odom, keyframe=args.keyframe, iterations=1)
            if first:
                transform = (0.0, 0.0, 0.0)
                score = 1e9
            else:
                score_map = gaussian_filter(np.maximum(global_map.hits, 0.0), sigma=1.0)
                transform, score, zero_score = relocalise(
                    points, poses, score_map, (SITE_X0, SITE_Y0))
            ok = first or (score >= args.min_score and
                           (zero_score <= 0 or score > 1.15 * zero_score) and
                           abs(transform[0]) < 1.0 and abs(transform[1]) < 1.0)
            rows.append((path, start, end, transform, score, ok))
            print(f'{Path(path).name}[{start}:{end}] transform=({transform[0]:+.2f},{transform[1]:+.2f},{math.degrees(transform[2]):+.1f}deg) '
                  f'score={score:.1f} {"USE" if ok else "DROP"}')
            if not ok:
                first = False
                # still mark first-chunk flag as consumed
                continue
            # merge chunk-local map into global map (needed for later relocalisation)
            for j in range(len(points)):
                p = poses[j]
                px = math.cos(transform[2]) * p[0] - math.sin(transform[2]) * p[1] + SPAWN[0] + transform[0]
                py = math.sin(transform[2]) * p[0] + math.cos(transform[2]) * p[1] + SPAWN[1] + transform[1]
                global_map.insert(points[j], np.array([px, py, p[2] + transform[2]]))
            global_map.refresh()
            insert_scans(acc_hits, acc_free, ranges, angles, odom, kf_idx, poses,
                         odom[kf_idx], transform)
            first = False

    total = acc_hits + acc_free
    ratio = np.divide(acc_hits, total, out=np.zeros_like(total), where=total > 0)
    occupied = ((acc_hits >= 2) & (ratio > 0.4)) | ((acc_hits >= 1) & (acc_free == 0))
    is_free = (acc_free >= 2) & ~occupied
    image = np.full((SITE_H, SITE_W), 205, np.uint8)
    image[is_free] = 254
    image[occupied] = 0
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'campus.pgm').write_bytes(
        b'P5\n' + f'{SITE_W} {SITE_H}\n255\n'.encode() + np.flipud(image).tobytes())
    (out / 'campus.yaml').write_text(
        f'image: campus.pgm\nmode: trinary\nresolution: {RES}\n'
        f'origin: [{SITE_X0}, {SITE_Y0}, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.18\n')
    np.save(out / 'acc_hits.npy', acc_hits)
    np.save(out / 'acc_free.npy', acc_free)
    print('wrote', out)


if __name__ == '__main__':
    main()
