#!/usr/bin/env python3
"""Build a deterministic full-site coverage tour over the legal planning mask."""
import csv
import heapq
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_dilation, label

import explore_mapping as ex

SOLUTION = Path('/home/jerry/SmartCar/22round2-solution')
OUT = SOLUTION / 'maps/routes'
R = 0.12
SPACING = 4.0
DOORS = [(15.9, 16.9, -0.2, 0.8), (12.4, 13.2, 7.0, 8.4)]
GATES = [(16.42, 0.3, 0, -1), (12.75, 7.6, 0, -1)]


def astar(plan, start, goal, cap=900000):
    if not plan[goal[1], goal[0]] or not plan[start[1], start[0]]:
        return None
    pq = [(0.0, start)]
    came = {start: None}
    cost = {start: 0.0}
    dirs = [(1, 0, 1.0), (0, 1, 1.0), (-1, 0, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    closed = set()
    expanded = 0
    while pq:
        _, cur = heapq.heappop(pq)
        if cur in closed:
            continue
        closed.add(cur)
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
            if (ni, nj) in closed:
                continue
            tentative = cost[cur] + step
            if tentative < cost.get((ni, nj), 1e18):
                cost[(ni, nj)] = tentative
                came[(ni, nj)] = cur
                heapq.heappush(pq, (tentative + math.hypot(ni - goal[0], nj - goal[1]), (ni, nj)))
    if goal not in came:
        return None
    path = [goal]
    while path[-1] != start:
        path.append(came[path[-1]])
    path.reverse()
    return path


def main():
    legal, _ = ex.load_masks()
    blocked = np.load('/home/jerry/SmartCar/22round2-lab/outputs/mapping-explore/plan_combined.npy').copy()
    for x0, x1, y0, y1 in DOORS:
        i0, j0 = ex.world_to_cell(x0, y0)
        i1, j1 = ex.world_to_cell(x1, y1)
        blocked[j0:j1, i0:i1] = False
    infl = int(round(R / ex.RES))
    yy, xx = np.mgrid[-infl:infl + 1, -infl:infl + 1]
    plan = legal & ~binary_dilation(blocked, structure=(xx * xx + yy * yy) <= infl * infl)
    labels, _ = label(plan, structure=np.ones((3, 3)))
    ci, cj = ex.world_to_cell(-6, -13)
    reachable = labels == labels[cj, ci]

    step = int(round(SPACING / ex.RES))
    points = []
    for j in range(step // 2, ex.H, step):
        for i in range(step // 2, ex.W, step):
            if reachable[j, i]:
                points.append((i, j))
    print('sampled', len(points))
    visited = [False] * len(points)
    start = (ci, cj)
    route_cells = [start]
    total = 0.0
    current = start
    while True:
        best = None
        for k, p in enumerate(points):
            if visited[k]:
                continue
            d = math.hypot(p[0] - current[0], p[1] - current[1])
            if best is None or d < best[0]:
                best = (d, k)
        if best is None:
            break
        _, k = best
        goal = points[k]
        path = astar(plan, current, goal)
        if path is None:
            visited[k] = True
            continue
        route_cells.extend(path[1:])
        total += sum(math.dist(a, b) * ex.RES for a, b in zip(path, path[1:]))
        # mark sampled points near the driven path as covered
        for m, p in enumerate(points):
            if visited[m]:
                continue
            if any(abs(p[0] - q[0]) <= 50 and abs(p[1] - q[1]) <= 50 for q in path[::25]):
                if min(math.hypot(p[0] - q[0], p[1] - q[1]) for q in path) * ex.RES < 2.5:
                    visited[m] = True
        current = goal
        if sum(visited) == len(visited):
            break
    route = [ex.cell_to_world(i, j) for i, j in route_cells]
    dense = [route[0]]
    for a, b in zip(route, route[1:]):
        n = max(1, int(math.dist(a, b) / 0.05))
        for t in range(1, n + 1):
            dense.append((a[0] + (b[0] - a[0]) * t / n, a[1] + (b[1] - a[1]) * t / n))
    print(f'route {total:.1f} m, points visited {sum(visited)}/{len(points)}')
    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / 'coverage_route.csv', 'w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['x', 'y'])
        for x, y in dense:
            writer.writerow([round(x, 3), round(y, 3)])
    print('saved', OUT / 'coverage_route.csv')


if __name__ == '__main__':
    main()
