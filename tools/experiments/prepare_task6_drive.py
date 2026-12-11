#!/usr/bin/env python3
"""Prepare a drivable task-6 route: door-fixed mask, A*, smoothing, clearance check."""

import csv
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt

import explore_mapping as ex

SOLUTION = Path('/home/jerry/SmartCar/22round2-solution')
OUT = SOLUTION / 'maps/routes'
R = 0.12
DOORS = [(15.9, 16.9, -0.2, 0.8), (12.45, 13.35, 7.3, 8.3)]
WAYPOINTS = [(-6.0, -13.0), (14.0, -17.0), (16.4, 4.0), (16.4, 1.3),
             (16.4, -0.5), (18.0, 8.3), (12.9, 9.4), (12.9, 8.0), (12.9, 6.8)]


def astar(plan, start, goal, cap=900000):
    import heapq
    if not plan[goal[1], goal[0]] or not plan[start[1], start[0]]:
        return None
    pq = [(0.0, start)]
    came = {start: None}
    cost = {start: 0.0}
    dirs = [(1, 0, 1.0), (0, 1, 1.0), (-1, 0, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    expanded = 0
    while pq:
        _, cur = heapq.heappop(pq)
        if cur == goal:
            break
        expanded += 1
        if expanded > cap:
            return None
        ci, cj = cur
        for di, dj, step in dirs:
            ni, nj = ci + di, cj + dj
            if not (0 <= ni < ex.W and 0 <= nj < ex.H) or not plan[nj, ni]:
                continue
            if di and dj and (not plan[cj, ni] or not plan[nj, ci]):
                continue
            nxt = (ni, nj)
            tentative = cost[cur] + step
            if tentative < cost.get(nxt, 1e18):
                cost[nxt] = tentative
                came[nxt] = cur
                heapq.heappush(pq, (tentative + math.hypot(ni - goal[0], nj - goal[1]), nxt))
    if goal not in came:
        return None
    path = [goal]
    while path[-1] != start:
        path.append(came[path[-1]])
    path.reverse()
    return [ex.cell_to_world(*c) for c in path]


def chaikin(points, iterations=2):
    pts = points
    for _ in range(iterations):
        out = [pts[0]]
        for a, b in zip(pts, pts[1:]):
            out.append((0.75 * a[0] + 0.25 * b[0], 0.75 * a[1] + 0.25 * b[1]))
            out.append((0.25 * a[0] + 0.75 * b[0], 0.25 * a[1] + 0.75 * b[1]))
        out.append(pts[-1])
        pts = out
    return pts


def resample(points, step=0.05):
    out = [points[0]]
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
        for k in range(1, n + 1):
            out.append((a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n))
    return out


def main():
    legal, _ = ex.load_masks()
    blocked = np.load('/home/jerry/SmartCar/22round2-lab/outputs/mapping-explore/plan_combined.npy')
    fixed = blocked.copy()
    for x0, x1, y0, y1 in DOORS:
        i0, j0 = ex.world_to_cell(x0, y0)
        i1, j1 = ex.world_to_cell(x1, y1)
        fixed[j0:j1, i0:i1] = False
    infl = int(round(R / ex.RES))
    yy, xx = np.mgrid[-infl:infl + 1, -infl:infl + 1]
    plan = legal & ~binary_dilation(fixed, structure=(xx * xx + yy * yy) <= infl * infl)
    clearance = distance_transform_edt(~fixed) * ex.RES

    raw = []
    for a, b in zip(WAYPOINTS, WAYPOINTS[1:]):
        leg = astar(plan, ex.world_to_cell(*a), ex.world_to_cell(*b))
        if leg is None:
            raise SystemExit(f'leg {a} -> {b} failed')
        raw.extend(leg[1:] if raw else leg)
    smooth = resample(chaikin(raw, 2), 0.05)

    def inside(p):
        i, j = ex.world_to_cell(*p)
        return not (0 <= i < ex.W and 0 <= j < ex.H) or fixed[j, i]

    fallback = 0
    clean = []
    for p in smooth:
        if inside(p):
            fallback += 1
        else:
            clean.append(p)
    values = [clearance[ex.world_to_cell(*p)[1], ex.world_to_cell(*p)[0]] for p in clean]
    length = sum(math.dist(a, b) for a, b in zip(clean, clean[1:]))
    print(f'raw {len(raw)} pts, smoothed {len(clean)} pts, removed {fallback}')
    print(f'length {length:.1f} m, min clearance {min(values):.2f} m')
    if min(values) < R:
        print('WARNING: clearance below planning radius')

    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / 'task6_drive.csv', 'w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['x', 'y'])
        for x, y in clean:
            writer.writerow([round(x, 3), round(y, 3)])

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    image = np.zeros((ex.H, ex.W, 3), np.uint8)
    image[:, :] = (245, 245, 245)
    image[fixed] = (70, 70, 70)
    image[legal] = (255, 226, 190)
    fig, ax = plt.subplots(figsize=(13, 9))
    ax.imshow(image, origin='lower', extent=[ex.X0, ex.X0 + ex.W * ex.RES,
                                            ex.Y0, ex.Y0 + ex.H * ex.RES])
    ax.plot([p[0] for p in raw], [p[1] for p in raw], color='tab:blue', lw=1.0, label='A*')
    ax.plot([p[0] for p in clean], [p[1] for p in clean], color='crimson', lw=1.6,
            label=f'smoothed {length:.1f} m')
    ax.plot(18.0, 8.3, 'r*', ms=14)
    ax.set_xlim(-8, 26); ax.set_ylim(-4, 14); ax.set_aspect('equal')
    ax.grid(alpha=.25); ax.legend(loc='lower left', fontsize=8)
    ax.set_title(f'task-6 drivable route, min clearance {min(values):.2f} m')
    fig.savefig(OUT / 'task6_drive.png', dpi=150, bbox_inches='tight')
    print('saved', OUT / 'task6_drive.csv')


if __name__ == '__main__':
    main()
