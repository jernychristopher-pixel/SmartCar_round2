#!/usr/bin/env python3
"""Assess the submitted PGM/YAML maps against the P1 map requirements.

Ground-truth obstacles are rebuilt from map.world (model + link + collision
poses, state applied), ground-truth passable area from the semantic PGM.
"""

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

RES, X0, Y0, W, H = 0.05, -30.0, -20.0, 1200, 800
SOLUTION = Path('/home/jerry/SmartCar/22round2-solution')
WORLD = Path('/home/jerry/SmartCar/22round2/src/gazebo/smart_car_description/worlds')


def world_obstacles():
    root = ET.parse(WORLD / 'map.world').getroot().find('world')
    states = {}
    for state in root.findall('state'):
        for model in state.findall('model'):
            pose = model.find('pose')
            if pose is not None:
                states[model.get('name')] = [float(v) for v in pose.text.split()]
    blocked = np.zeros((H, W), bool)
    boxes = 0
    for model in root.findall('model'):
        name = model.get('name')
        pose_node = model.find('pose')
        if pose_node is None:
            continue
        base = [float(v) for v in pose_node.text.split()]
        if name in states:
            base = list(states[name])
        for link in model.findall('link'):
            link_pose = link.find('pose')
            lp = [float(v) for v in link_pose.text.split()] if link_pose is not None else [0.0] * 6
            for collision in link.findall('collision'):
                geom = collision.find('geometry')
                if geom is None:
                    continue
                node = geom[0]
                cp = collision.find('pose')
                cpose = [float(v) for v in cp.text.split()] if cp is not None else [0.0] * 6
                if node.tag == 'box':
                    sx, sy, sz = [float(v) for v in node.find('size').text.split()]
                elif node.tag == 'cylinder':
                    sx = sy = 2 * float(node.find('radius').text)
                    sz = float(node.find('length').text)
                elif node.tag == 'sphere':
                    sx = sy = sz = 2 * float(node.find('radius').text)
                else:
                    continue
                byaw = base[5]
                lyaw = lp[5]
                cyaw = cpose[5]
                # base + R(byaw)*lp
                lx = base[0] + math.cos(byaw) * lp[0] - math.sin(byaw) * lp[1]
                ly = base[1] + math.sin(byaw) * lp[0] + math.cos(byaw) * lp[1]
                lz = base[2] + lp[2]
                yaw = byaw + lyaw
                # + R(yaw)*cpose
                cx = lx + math.cos(yaw) * cpose[0] - math.sin(yaw) * cpose[1]
                cy = ly + math.sin(yaw) * cpose[0] + math.cos(yaw) * cpose[1]
                cz = lz + cpose[2]
                if cz - sz / 2 > 1.2 or cz + sz / 2 < 0.05:
                    continue
                yaw += cyaw
                radius = math.hypot(sx, sy) / 2 + 0.05
                ci, cj = int((cx - X0) / RES), int((cy - Y0) / RES)
                span = int(radius / RES) + 2
                for j in range(max(0, cj - span), min(H, cj + span + 1)):
                    y = Y0 + (j + 0.5) * RES
                    for i in range(max(0, ci - span), min(W, ci + span + 1)):
                        x = X0 + (i + 0.5) * RES
                        dx, dy = x - cx, y - cy
                        if node.tag == 'box':
                            lxx = math.cos(-yaw) * dx - math.sin(-yaw) * dy
                            lyy = math.sin(-yaw) * dx + math.cos(-yaw) * dy
                            hit = abs(lxx) <= sx / 2 and abs(lyy) <= sy / 2
                        else:
                            hit = math.hypot(dx, dy) <= sx / 2
                        if hit:
                            blocked[j, i] = True
                boxes += 1
    return blocked, boxes


def legal_mask():
    raw = (SOLUTION / 'src/round2_navigation/maps/fitted_traversability_demo.pgm').read_bytes()
    parts = raw.split(b'\n', 3)
    width, height = map(int, parts[1].split())
    data = np.flipud(np.frombuffer(parts[3], np.uint8)[:width * height].reshape(height, width))
    return data > 250


def load_map(directory):
    directory = Path(directory)
    meta = yaml.safe_load((directory / 'campus.yaml').read_text())
    raw = (directory / 'campus.pgm').read_bytes()
    parts = raw.split(b'\n', 3)
    width, height = map(int, parts[1].split())
    data = np.frombuffer(parts[3], np.uint8)[:width * height].reshape(height, width)
    return data, meta, width, height


def world_arrays(data, meta):
    height, width = data.shape
    ox, oy, _ = meta['origin']
    ys, xs = np.mgrid[0:height, 0:width]
    mx = ox + (xs + 0.5) * meta['resolution']
    my = oy + ((height - 1 - ys) + 0.5) * meta['resolution']
    return mx, my


def raster(data, mx, my, dx, dy, value):
    mask = data == value
    i = np.floor((mx[mask] + dx - X0) / RES).astype(int)
    j = np.floor((my[mask] + dy - Y0) / RES).astype(int)
    ok = (i >= 0) & (i < W) & (j >= 0) & (j < H)
    out = np.zeros((H, W), bool)
    out[j[ok], i[ok]] = True
    return out


def evaluate_map(folder, gt, legal, shift=(0.0, 0.0)):
    data, meta, width, height = load_map(folder)
    mx, my = world_arrays(data, meta)
    free = raster(data, mx, my, shift[0], shift[1], 254)
    occ = raster(data, mx, my, shift[0], shift[1], 0)
    known = free | occ
    out = {
        'coverage': round(float((known & legal).sum() / legal.sum()), 4),
        'occ_cells': int(occ.sum()),
    }
    from scipy.ndimage import distance_transform_edt
    d_gt = distance_transform_edt(~gt) * RES
    d_p = distance_transform_edt(~occ) * RES
    for tol in (0.05, 0.1, 0.15, 0.2):
        tp = int((occ & (d_gt <= tol)).sum())
        fp = int(occ.sum()) - tp
        fn = int((gt & (d_p > tol)).sum())
        out[f'all_iou_tol{tol}'] = round(tp / max(tp + fp + fn, 1), 4)
    return out


def main():
    gt, boxes = world_obstacles()
    legal = legal_mask()
    report = {'gt_boxes': boxes, 'gt_obstacle_cells': int(gt.sum()),
              'legal_m2': round(int(legal.sum()) * RES * RES, 1), 'maps': {}}
    solution = SOLUTION
    submission = solution / 'maps' / 'submission'
    if (submission / 'campus.yaml').exists():
        report['maps']['submission'] = evaluate_map(submission, gt, legal)
    for folder in sorted((solution / 'maps' / 'runs').glob('*')):
        if (folder / 'campus.yaml').exists():
            try:
                report['maps'][folder.name] = evaluate_map(folder, gt, legal)
            except Exception as exc:
                report['maps'][folder.name] = {'error': str(exc)}
    print(json.dumps(report, indent=1))
    out = solution / 'docs' / 'p1_map_check_runs.json'
    out.write_text(json.dumps(report, indent=1))


if __name__ == '__main__':
    main()
