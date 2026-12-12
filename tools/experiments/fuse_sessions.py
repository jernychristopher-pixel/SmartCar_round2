#!/usr/bin/env python3
"""Fuse several spawn-anchored session maps with ICP refinement and voting.

Each session map is already expressed in the site frame (they all start at the
same spawn pose), but small per-session drift remains. Occupy-cell point sets
are registered with 2-D ICP (rotation+translation) against the reference
session before voting, so walls reinforce each other instead of smearing.
"""

import argparse
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_dilation
from scipy.spatial import cKDTree

RES = 0.05
X0, Y0, W, H = -30.0, -20.0, 1200, 800


def load_map(folder):
    raw = open(Path(folder) / 'campus.pgm', 'rb').read().split(b'\n', 3)
    w, h = map(int, raw[1].split())
    img = np.frombuffer(raw[3], np.uint8)[:w * h].reshape(h, w)
    img = np.flipud(img)
    occ = img < 50
    free = img > 250
    # maps may be larger than the site window; embed safely
    out_occ = np.zeros((H, W), bool)
    out_free = np.zeros((H, W), bool)
    hh, ww = min(H, h), min(W, w)
    out_occ[:hh, :ww] = occ[:hh, :ww]
    out_free[:hh, :ww] = free[:hh, :ww]
    return out_occ, out_free


def points_of(mask, max_n=8000):
    ys, xs = np.where(mask)
    if len(xs) > max_n:
        idx = np.linspace(0, len(xs) - 1, max_n).astype(int)
        xs, ys = xs[idx], ys[idx]
    return np.stack([X0 + (xs + 0.5) * RES, Y0 + (ys + 0.5) * RES], axis=1)


def icp(src, dst, iters=40, max_corr=1.0):
    """Return (R, t) mapping src points onto dst."""
    tree = cKDTree(dst)
    R = np.eye(2)
    t = np.zeros(2)
    cur = src.copy()
    for it in range(iters):
        d, idx = tree.query(cur, distance_upper_bound=max_corr)
        ok = np.isfinite(d)
        if ok.sum() < 30:
            break
        p = cur[ok]
        q = dst[idx[ok]]
        # weighted rigid fit (Umeyama without scale)
        mp, mq = p.mean(axis=0), q.mean(axis=0)
        P, Q = p - mp, q - mq
        Hm = P.T @ Q
        U, S, Vt = np.linalg.svd(Hm)
        Rk = Vt.T @ U.T
        if np.linalg.det(Rk) < 0:
            Vt[-1] *= -1
            Rk = Vt.T @ U.T
        tk = mq - Rk @ mp
        cur = (Rk @ cur.T).T + tk
        R = Rk @ R
        t = Rk @ t + tk
        if it > 3 and np.linalg.norm(tk) < 1e-4 and abs(math.atan2(Rk[1, 0], Rk[0, 0])) < 1e-5:
            break
    return R, t


def warp(mask, R, t):
    ys, xs = np.where(mask)
    if len(xs) == 0:
        return np.zeros((H, W), bool)
    px = X0 + (xs + 0.5) * RES
    py = Y0 + (ys + 0.5) * RES
    qx = R[0, 0] * px + R[0, 1] * py + t[0]
    qy = R[1, 0] * px + R[1, 1] * py + t[1]
    ii = np.floor((qx - X0) / RES).astype(int)
    jj = np.floor((qy - Y0) / RES).astype(int)
    ok = (ii >= 0) & (ii < W) & (jj >= 0) & (jj < H)
    out = np.zeros((H, W), bool)
    out[jj[ok], ii[ok]] = True
    return out


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--maps', nargs='+', required=True)
    parser.add_argument('--out', required=True)
    parser.add_argument('--reference', default='')
    parser.add_argument('--min-occ-votes', type=int, default=2)
    parser.add_argument('--min-free-votes', type=int, default=1)
    args = parser.parse_args()

    sessions = []
    for folder in args.maps:
        occ, free = load_map(folder)
        sessions.append({'name': Path(folder).name, 'occ': occ, 'free': free})
        print(f'loaded {folder}: occ {int(occ.sum())} free {int(free.sum())}')

    ref_idx = 0
    if args.reference:
        for i, s in enumerate(sessions):
            if s['name'] == args.reference:
                ref_idx = i
    ref = sessions[ref_idx]
    ref_pts = points_of(ref['occ'] | binary_dilation(ref['free'], iterations=1))

    occ_votes = np.zeros((H, W), np.int16)
    free_votes = np.zeros((H, W), np.int16)
    transforms = []
    for i, s in enumerate(sessions):
        if i == ref_idx:
            R, t = np.eye(2), np.zeros(2)
        else:
            src_pts = points_of(s['occ'] | binary_dilation(s['free'], iterations=1))
            R, t = icp(src_pts, ref_pts)
            ang = math.degrees(math.atan2(R[1, 0], R[0, 0]))
            print(f'{s["name"]}: ICP shift ({t[0]:+.2f},{t[1]:+.2f}) rot {ang:+.1f} deg')
        transforms.append((R, t))
        occ = warp(s['occ'], R, t)
        free = warp(s['free'], R, t)
        occ_votes += occ.astype(np.int16)
        free_votes += (free & ~occ).astype(np.int16)

    occupied = (occ_votes >= args.min_occ_votes) | ((occ_votes >= 1) & (free_votes == 0))
    is_free = (free_votes >= args.min_free_votes) & ~occupied
    image = np.full((H, W), 205, np.uint8)
    image[is_free] = 254
    image[occupied] = 0
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'campus.pgm').write_bytes(b'P5\n' + f'{W} {H}\n255\n'.encode() + np.flipud(image).tobytes())
    (out / 'campus.yaml').write_text(
        f'image: campus.pgm\nmode: trinary\nresolution: {RES}\n'
        f'origin: [{X0}, {Y0}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.18\n')
    np.save(out / 'occ_votes.npy', occ_votes)
    np.save(out / 'free_votes.npy', free_votes)
    print(f'wrote {out}: occ {int(occupied.sum())} free {int(is_free.sum())}')


if __name__ == '__main__':
    main()
