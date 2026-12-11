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
    (-6, -17), (0, -17), (8, -17), (12.5, -16), (13.2, -13), (13.2, -8),
    (13.3, -4), (14.5, -2), (18, -2.5), (22, -2), (25, -1.5), (26.5, 0),
    (27, 3), (27, 7), (27, 11), (26.5, 14.5), (24, 16.5), (20, 17.5),
    (15, 17.5), (8, 18), (0, 18), (-8, 18), (-16, 17.5), (-22, 16.5),
    (-25.5, 14.5), (-27.5, 10), (-28, 5), (-28, 0), (-27.5, -5),
    (-27, -9), (-26, -13), (-24, -15.5), (-20, -16.5), (-16, -17),
    (-12, -17), (-8, -17), (-6, -17),
]


WAREHOUSE = [
    (-19.5, -14.5), (-13, -14), (-12.5, -11), (-12.5, -8), (-12.5, -5),
    (-12.5, -2), (-13.5, -1), (-15, -2.5), (-18, -3.5), (-21, -4.5),
    (-24, -5), (-24.5, -8), (-24.5, -11), (-24.5, -14), (-22, -14.5),
    (-19.5, -14.5),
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
    """Erode the free-space mask so the route keeps `cells` clearance."""
    yy, xx = np.mgrid[-cells:cells + 1, -cells:cells + 1]
    st = (xx * xx + yy * yy) <= cells * cells
    from scipy.ndimage import binary_dilation
    return mask & ~binary_dilation(~mask, structure=st)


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
    parser.add_argument('--preset', choices=['outer', 'inner', 'warehouse'], default='outer')
    parser.add_argument('--waypoints', default='')
    parser.add_argument('--clearance', type=float, default=0.20)
    parser.add_argument('--block-file', default='')
    parser.add_argument('--dense-pgm', default='')
    parser.add_argument('--block-rect', default='', help='x0,y0,x1,y1')
    args = parser.parse_args()
    legal = load_mask()
    from scipy.ndimage import label
    lab, _ = label(legal, structure=np.ones((3, 3)))
    sizes = np.bincount(lab.ravel())
    sizes[0] = 0
    legal = lab == int(np.argmax(sizes))
    blocked = 0
    for hx, hy in hazard_circles():
        ci, cj = int((hx - X0) / RES), int((hy - Y0) / RES)
        r = int(round(0.55 / RES))
        for dj in range(-r, r + 1):
            for di in range(-r, r + 1):
                if di * di + dj * dj > r * r:
                    continue
                i, j = ci + di, cj + dj
                if 0 <= i < W and 0 <= j < H and legal[j, i]:
                    legal[j, i] = False
                    blocked += 1
    print(f'  low obstacles block {blocked} cells')
    # additional blocked circles (stuck points, extra hazards)
    if args.block_file and Path(args.block_file).exists():
        for line in Path(args.block_file).read_text().splitlines():
            parts = [p for p in line.replace(',', ' ').split() if p]
            if len(parts) < 2:
                continue
            bx, by = float(parts[0]), float(parts[1])
            br = float(parts[2]) if len(parts) > 2 else 0.6
            ci, cj = int((bx - X0) / RES), int((by - Y0) / RES)
            r = int(round(br / RES))
            for dj in range(-r, r + 1):
                for di in range(-r, r + 1):
                    if di * di + dj * dj > r * r:
                        continue
                    i, j = ci + di, cj + dj
                    if 0 <= i < W and 0 <= j < H:
                        legal[j, i] = False
            print(f'  extra block at ({bx:.1f},{by:.1f}) r={br:.2f}')
    if args.block_rect:
        x0, y0, x1, y1 = [float(v) for v in args.block_rect.replace(';', ',').split(',')]
        i0 = max(0, int((x0 - X0) / RES))
        i1 = min(W, int((x1 - X0) / RES))
        j0 = max(0, int((y0 - Y0) / RES))
        j1 = min(H, int((y1 - Y0) / RES))
        legal[j0:j1, i0:i1] = False
        print(f'  blocked rect ({x0},{y0})-({x1},{y1})')
    # physical obstacles observed by dense_mapper (walls / curbs)
    if args.dense_pgm and Path(args.dense_pgm).exists():
        from PIL import Image
        img = np.asarray(Image.open(args.dense_pgm))
        img = np.flipud(img)
        occ = img < 50
        from scipy.ndimage import binary_dilation
        occ = binary_dilation(occ, iterations=2)
        h2, w2 = occ.shape
        legal = legal & ~occ[:H, :W]
        print(f'  dense obstacles blocked {int((~legal).sum())} cells')
    plan = inflate(legal, max(1, int(round(args.clearance / RES))))
    if args.waypoints:
        waypoints = []
        for pair in args.waypoints.split(';'):
            pair = pair.strip()
            if not pair:
                continue
            x, y = pair.split(',')
            waypoints.append((float(x), float(y)))
    elif args.preset == 'outer':
        waypoints = LOOP
    elif args.preset == 'inner':
        waypoints = INNER
    else:
        waypoints = WAREHOUSE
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
