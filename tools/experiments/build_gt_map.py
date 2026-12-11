#!/usr/bin/env python3
"""Rebuild the ground-truth obstacle raster from map.world.

Handles inline models and <include> references (cargo, shelves, cones) so the
P1 obstacle-overlap check covers all static geometry, not just walls.
Offline evaluation helper only - never used by competition nodes.
"""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

RES, X0, Y0, W, H = 0.05, -30.0, -20.0, 1200, 800
WORLD_DIR = Path('/home/jerry/SmartCar/22round2/src/gazebo/'
                 'smart_car_description/worlds')


def compose(base, local):
    """Compose two planar poses [x, y, z, r, p, yaw]."""
    bx, by, bz, _, _, byaw = base
    lx, ly, lz, _, _, lyaw = local
    x = bx + math.cos(byaw) * lx - math.sin(byaw) * ly
    y = by + math.sin(byaw) * lx + math.cos(byaw) * ly
    return [x, y, bz + lz, 0.0, 0.0, byaw + lyaw]


def raster_box(blocked, cx, cy, sx, sy, yaw):
    radius = math.hypot(sx, sy) / 2
    ci, cj = int((cx - X0) / RES), int((cy - Y0) / RES)
    span = int(radius / RES) + 2
    for j in range(max(0, cj - span), min(H, cj + span + 1)):
        y = Y0 + (j + 0.5) * RES
        for i in range(max(0, ci - span), min(W, ci + span + 1)):
            x = X0 + (i + 0.5) * RES
            dx, dy = x - cx, y - cy
            lxx = math.cos(-yaw) * dx - math.sin(-yaw) * dy
            lyy = math.sin(-yaw) * dx + math.cos(-yaw) * dy
            if abs(lxx) <= sx / 2 and abs(lyy) <= sy / 2:
                blocked[j, i] = True


def raster_cylinder(blocked, cx, cy, diameter, yaw=0.0):
    radius = diameter / 2
    ci, cj = int((cx - X0) / RES), int((cy - Y0) / RES)
    span = int(radius / RES) + 2
    for j in range(max(0, cj - span), min(H, cj + span + 1)):
        y = Y0 + (j + 0.5) * RES
        for i in range(max(0, ci - span), min(W, ci + span + 1)):
            x = X0 + (i + 0.5) * RES
            if math.hypot(x - cx, y - cy) <= radius:
                blocked[j, i] = True


def add_model(blocked, root, base, zmin, zmax):
    for link in root.findall('link'):
        lp_node = link.find('pose')
        lp = [float(v) for v in lp_node.text.split()] if lp_node is not None else [0.0] * 6
        link_pose = compose(base, lp)
        for collision in link.findall('collision'):
            geom = collision.find('geometry')
            if geom is None or len(geom) == 0:
                continue
            node = geom[0]
            cp_node = collision.find('pose')
            cp = [float(v) for v in cp_node.text.split()] if cp_node is not None else [0.0] * 6
            pose = compose(link_pose, cp)
            cx, cy, cz, _, _, yaw = pose
            if node.tag == 'box':
                sx, sy, sz = [float(v) for v in node.find('size').text.split()]
                if cz - sz / 2 > zmax or cz + sz / 2 < zmin:
                    continue
                raster_box(blocked, cx, cy, sx, sy, yaw)
            elif node.tag == 'cylinder':
                d = 2 * float(node.find('radius').text)
                sz = float(node.find('length').text)
                if cz - sz / 2 > zmax or cz + sz / 2 < zmin:
                    continue
                raster_cylinder(blocked, cx, cy, d)


def build():
    tree = ET.parse(WORLD_DIR / 'map.world')
    world = tree.getroot().find('world')
    states = {}
    for state in world.findall('state'):
        for model in state.findall('model'):
            pose = model.find('pose')
            if pose is not None:
                states[model.get('name')] = [float(v) for v in pose.text.split()]
    blocked = np.zeros((H, W), bool)
    for model in world.findall('model'):
        name = model.get('name')
        pose_node = model.find('pose')
        if pose_node is None:
            continue
        base = [float(v) for v in pose_node.text.split()]
        if name in states:
            base = list(states[name])
        add_model(blocked, model, base, 0.01, 1.2)
    for include in world.findall('include'):
        uri = include.findtext('uri', '')
        if not uri.startswith('model://'):
            continue
        model_name = uri[len('model://'):].split('/')[0]
        model_dir = WORLD_DIR / model_name
        sdf = model_dir / 'model.sdf'
        if not sdf.exists():
            continue
        name_node = include.find('name')
        instance = name_node.text if name_node is not None else model_name
        pose_node = include.find('pose')
        base = [float(v) for v in pose_node.text.split()] if pose_node is not None else [0.0] * 6
        if instance in states:
            base = list(states[instance])
        root = ET.parse(sdf).getroot().find('model')
        model_pose = root.find('pose')
        if model_pose is not None:
            base = compose(base, [float(v) for v in model_pose.text.split()])
        add_model(blocked, root, base, 0.01, 1.2)
    return blocked


if __name__ == '__main__':
    blocked = build()
    out = Path('/home/jerry/SmartCar/22round2-solution/maps/gt_obstacles.npy')
    np.save(out, blocked)
    print('GT cells', int(blocked.sum()), 'saved', out)
