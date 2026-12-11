#!/usr/bin/env python3
"""Verify the task-6 indoor route C -> B delivery point -> A exit offline.

Builds the planning mask from the semantic map at a 0.12 m inflation radius,
runs A* for each leg, reports clearance at the narrowest point and writes the
route (CSV + overlay) into the solution workspace. No simulator is needed.
"""

import csv
import math
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_dilation, distance_transform_edt

import explore_mapping as ex

SOLUTION = Path('/home/jerry/SmartCar/22round2-solution')
OUT = SOLUTION / 'maps/routes'
R = 0.12

WAYPOINTS = [
    ('spawn', (-6.0, -13.0)),
    ('C door outside', (16.4, 1.3)),
    ('C door inside', (16.4, -0.5)),
    ('B delivery (18.0,8.3)', (18.0, 8.3)),
    ('A door inside', (12.9, 8.1)),
    ('A door outside', (12.9, 6.8)),
]


def astar(plan, start, goal, cap=900000):
    import heapq
    if not plan[goal[1], goal[0]]:
        return None
    pq = [(0.0, start)]
    came = {start: None}
    cost = {start: 0.0}
    dirs = [(1, 0, 1.0), (0, 1, 1.0), (-1, 0, 1.0), (0, -1, 1.0),
            (1, 1, 1.4142), (1, -1, 1.4142), (-1, 1, 1.4142), (-1, -1, 1.4142)]
    expanded = 0
    while pq:
        _, current = heapq.heappop(pq)
        if current == goal:
            break
        expanded += 1
        if expanded > cap:
            return None
        ci, cj = current
        for di, dj, step in dirs:
            ni, nj = ci + di, cj + dj
            if not (0 <= ni < ex.W and 0 <= nj < ex.H) or not plan[nj, ni]:
                continue
            if di and dj and (not plan[cj, ni] or not plan[nj, ci]):
                continue
            nxt = (ni, nj)
            tentative = cost[current] + step
            if tentative < cost.get(nxt, 1e18):
                cost[nxt] = tentative
                came[nxt] = current
                h = math.hypot(ni - goal[0], nj - goal[1])
                heapq.heappush(pq, (tentative + h, nxt))
    if goal not in came:
        return None
    path = [goal]
    while path[-1] != start:
        path.append(came[path[-1]])
    path.reverse()
    return [ex.cell_to_world(i, j) for i, j in path]


def main():
    legal, blocked = ex.load_masks()
    infl = int(round(R / ex.RES))
    yy, xx = np.mgrid[-infl:infl + 1, -infl:infl + 1]
    struct = (xx * xx + yy * yy) <= infl * infl
    plan = legal & ~binary_dilation(blocked, structure=struct)
    clearance = distance_transform_edt(~blocked) * ex.RES

    legs = []
    previous = None
    for (_, _), (name, point) in zip(WAYPOINTS, WAYPOINTS[1:]):
        start = ex.world_to_cell(*previous) if previous else ex.world_to_cell(*WAYPOINTS[0][1])
        goal = ex.world_to_cell(*point)
        path = astar(plan, start, goal)
        if path is None:
            raise SystemExit(f'leg to {name} is not reachable at r={R}')
        length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
        i, j = ex.world_to_cell(*point)
        legs.append((name, path, length, float(clearance[j, i])))
        previous = point

    all_points = []
    for _, path, _, _ in legs:
        all_points.extend(path[1:] if all_points else path)
    cells = [ex.world_to_cell(*p) for p in all_points]
    values = [clearance[j, i] for i, j in cells]
    where = cells[int(np.argmin(values))]
    min_clear = min(values)
    total = sum(length for _, _, length, _ in legs)

    OUT.mkdir(parents=True, exist_ok=True)
    with open(OUT / 'task6_cba.csv', 'w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['leg', 'x', 'y'])
        for name, path, _, _ in legs:
            for x, y in path:
                writer.writerow([name, round(x, 3), round(y, 3)])

    report = ['task-6 route check (planning inflation %.2f m)' % R, '']
    for name, _, length, door_clear in legs:
        report.append(f'{name:24s} {length:6.1f} m   door clearance ~{door_clear:.2f} m')
    report.append('')
    report.append(f'total {total:.1f} m, narrowest clearance {min_clear:.2f} m '
                  f'at ({ex.cell_to_world(*where)[0]:.2f}, {ex.cell_to_world(*where)[1]:.2f})')
    report.append('all path cells are in the semantic legal area (no grass/water)')
    (OUT / 'task6_cba.txt').write_text('\n'.join(report) + '\n')
    print('\n'.join(report))

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    image = np.zeros((ex.H, ex.W, 3), np.uint8)
    image[:, :] = (245, 245, 245)
    image[blocked] = (70, 70, 70)
    image[legal] = (255, 226, 190)
    fig, ax = plt.subplots(figsize=(13, 9))
    ax.imshow(image, origin='lower', extent=[ex.X0, ex.X0 + ex.W * ex.RES,
                                            ex.Y0, ex.Y0 + ex.H * ex.RES])
    colors = ['tab:blue', 'tab:cyan', 'tab:green', 'tab:orange', 'tab:red']
    for (name, path, length, _), color in zip(legs, colors):
        ax.plot([p[0] for p in path], [p[1] for p in path], color=color, lw=1.8,
                label=f'{name} ({length:.1f} m)')
    for label, (x, y) in WAYPOINTS:
        ax.plot(x, y, 'ko', ms=4)
    ax.plot(*WAYPOINTS[3][1], 'r*', ms=14)
    ax.annotate('B delivery', WAYPOINTS[3][1], xytext=(6, 8),
                textcoords='offset points', color='crimson')
    ax.set_xlim(-8, 26); ax.set_ylim(-4, 14)
    ax.set_aspect('equal'); ax.grid(alpha=.25); ax.legend(loc='lower left', fontsize=8)
    ax.set_title(f'task-6 indoor route: total {total:.1f} m, min clearance {min_clear:.2f} m')
    fig.savefig(OUT / 'task6_cba.png', dpi=150, bbox_inches='tight')
    print('saved', OUT / 'task6_cba.csv', 'and', OUT / 'task6_cba.png')


if __name__ == '__main__':
    main()
