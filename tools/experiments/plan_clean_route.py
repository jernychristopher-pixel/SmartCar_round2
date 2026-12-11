#!/usr/bin/env python3
"""Plan a smooth road-only loop on the semantic passable mask.

Waypoints are snapped to the nearest passable cell and connected with A*
(obstacle clearance), yielding a dense CSV in world coordinates for
mapping_follow.py --path.
"""

import argparse
import heapq
import math
from pathlib import Path

import numpy as np

RES, X0, Y0, W, H = 0.05, -30.0, -20.0, 1200, 800

LOOP = [
    (-6, -17), (0, -17), (8, -17), (14, -15), (19, -13), (23, -10),
    (26, -5), (27, 2), (26, 9), (23, 14), (19, 16), (13, 17.5),
    (6, 18), (0, 18), (-7, 18), (-14, 17), (-20, 15), (-24, 12),
    (-27, 7), (-28, 1), (-27, -6), (-25, -11), (-21, -15), (-16, -16.5),
    (-10, -17), (-6, -17),
]


INNER = [
    (-6, -7), (0, -8), (6, -8), (12, 0), (0, 6), (-9, 2), (-10, -3), (-6, -7),
]


def hazard_circles():
    import xml.etree.ElementTree as ET
    world = Path('/home/jerry/SmartCar/22round2/src/gazebo/'
                 'smart_car_description/worlds/map.world')
    root = ET.parse(world).getroot().find('world')
    out = []
    for m in root.findall('model'):
        if 'road_hazard' in (m.get('name') or '') or 'cone_block' in (m.get('name') or ''):
            pose = m.find('pose')
            if pose is not None:
                v = [float(x) for x in pose.text.split()]
                out.append((v[0], v[1]))
    for inc in root.findall('include'):
        name = inc.findtext('name') or inc.findtext('uri') or ''
        if 'road_hazard' in name or 'cone_block' in name:
            pose = inc.find('pose')
            if pose is not None:
                v = [float(x) for x in pose.text.split()]
                out.append((v[0], v[1]))
    return out


def load_mask():
    raw = open('src/round2_navigation/maps/fitted_traversability_demo.pgm', 'rb').read().split(b'\n', 3)
    w, h = map(int, raw[1].split())
    sem = np.flipud(np.frombuffer(raw[3], np.uint8)[:w * h].reshape(h, w))
    return sem > 250


def inflate(mask, cells):
    yy, xx = np.mgrid[-cells:cells + 1, -cells:cells + 1]
    st = (xx * xx + yy * yy) <= cells * cells
    from scipy.ndimage import binary_dilation
    return binary_dilation(mask, structure=st)


def snap(legal, x, y, max_r=260):
    ci, cj = int((x - X0) / RES), int((y - Y0) / RES)
    if 0 <= ci < W and 0 <= cj < H and legal[cj, ci]:
        return ci, cj
    for r in range(1, max_r):
        for di in range(-r, r + 1):
            for dj in range(-r, r + 1):
                if max(abs(di), abs(dj)) != r:
                    continue
                i, j = ci + di, cj + dj
                if 0 <= i < W and 0 <= j < H and legal[j, i]:
                    return i, j
    raise RuntimeError('no legal cell')


def astar(plan, start, goal):
    pq = [(0.0, start)]
    cost = {start: 0.0}
    came = {}
    moves = [(1, 0, 1), (-1, 0, 1), (0, 1, 1), (0, -1, 1),
             (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    while pq:
        _, cur = heapq.heappop(pq)
        if cur == goal:
            path = [cur]
            while cur in came:
                cur = came[cur]
                path.append(cur)
            return list(reversed(path))
        for dx, dy, s in moves:
            n = (cur[0] + dx, cur[1] + dy)
            if not (0 <= n[0] < W and 0 <= n[1] < H) or not plan[n[1], n[0]]:
                continue
            if dx and dy and (not plan[cur[1], n[0]] or not plan[n[1], cur[0]]):
                continue
            nc = cost[cur] + s
            if nc < cost.get(n, 1e18):
                cost[n] = nc
                came[n] = cur
                heapq.heappush(pq, (nc + math.hypot(n[0] - goal[0], n[1] - goal[1]), n))
    return None


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', default='maps/routes/clean_loop.csv')
    parser.add_argument('--preset', choices=['outer', 'inner'], default='outer')
    parser.add_argument('--clearance', type=float, default=0.20)
    args = parser.parse_args()
    legal = load_mask()
    from scipy.ndimage import label
    lab, _ = label(legal, structure=np.ones((3, 3)))
    sizes = np.bincount(lab.ravel())
    sizes[0] = 0
    legal = lab == int(np.argmax(sizes))
    for hx, hy in hazard_circles():
        ci, cj = int((hx - X0) / RES), int((hy - Y0) / RES)
        r = int(round(0.55 / RES))
        for dj in range(-r, r + 1):
            for di in range(-r, r + 1):
                if di * di + dj * dj > r * r:
                    continue
                i, j = ci + di, cj + dj
                if 0 <= i < W and 0 <= j < H and legal[j, i]:
                    print(f'  hazard at ({hx:.1f},{hy:.1f}) blocks ({X0 + (i + 0.5) * RES:.1f},{Y0 + (j + 0.5) * RES:.1f})')
                if 0 <= i < W and 0 <= j < H:
                    legal[j, i] = False
    plan = inflate(legal, max(1, int(round(args.clearance / RES))))
    plan &= legal | inflate(legal, 1)
    waypoints = LOOP if args.preset == 'outer' else INNER
    cells = []
    for x, y in waypoints:
        i, j = snap(plan, x, y)
        cells.append((i, j))
    path = []
    for a, b in zip(cells, cells[1:]):
        seg = astar(plan, a, b)
        if seg is None:
            raise SystemExit(f'no path {a} -> {b}')
        path.extend(seg if not path else seg[1:])
    pts = [(X0 + (i + 0.5) * RES, Y0 + (j + 0.5) * RES) for i, j in path]
    with open(args.out, 'w') as f:
        f.write('x,y\n')
        for x, y in pts:
            f.write(f'{x:.3f},{y:.3f}\n')
    length = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
    print(f'wrote {args.out}: {len(pts)} points, {length:.1f} m')


if __name__ == '__main__':
    main()
