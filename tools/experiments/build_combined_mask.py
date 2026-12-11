#!/usr/bin/env python3
"""Semantic no-go + runtime collision geometry (box/cylinder/sphere) mask."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

import explore_mapping as ex

SOLUTION = Path('/home/jerry/SmartCar/22round2-solution')
ROOT = Path('/home/jerry/SmartCar/22round2-lab')
MODELS = Path('/home/jerry/SmartCar/22round2/src/gazebo/smart_car_description/worlds')
LINKS = ROOT / 'outputs/mapping-route/link_states.txt'


def collisions(sdf, model):
    root = ET.parse(sdf).getroot()
    out = {}
    for m in root.findall('.//model'):
        for link in m.findall('link'):
            key = f'{model}::{link.get("name")}'
            items = []
            for c in link.findall('collision'):
                geom = c.find('geometry')
                if geom is None:
                    continue
                pose = c.find('pose')
                off = [float(v) for v in pose.text.split()] if pose is not None else [0.0] * 6
                node = geom[0]
                if node.tag == 'box':
                    size = [float(v) for v in node.find('size').text.split()]
                    items.append(('box', size, off))
                elif node.tag == 'cylinder':
                    radius = float(node.find('radius').text)
                    length = float(node.find('length').text)
                    items.append(('cylinder', [radius, length], off))
                elif node.tag == 'sphere':
                    radius = float(node.find('radius').text)
                    items.append(('sphere', [radius], off))
            if items:
                out[key] = items
    return out


def main():
    poses = {n: p for n, p in zip(*(lambda d: (d['name'], d['pose']))(
        list(yaml.safe_load_all(open(LINKS)))[0]))}
    blocked_geom = np.zeros((ex.H, ex.W), bool)
    count = 0
    for key, pose in poses.items():
        model = key.split('::')[0]
        if model == 'my_ground_plane':
            continue
        sdf = (MODELS / 'map.world') if model == 'sc_world' else (MODELS / model / 'model.sdf')
        if not sdf.exists():
            continue
        for k, items in collisions(sdf, model).items():
            if k != key:
                continue
            yaw = 2 * math.atan2(pose['orientation']['z'], pose['orientation']['w'])
            for kind, dims, off in items:
                cy, sy = math.cos(yaw), math.sin(yaw)
                wx = pose['position']['x'] + cy * off[0] - sy * off[1]
                wy = pose['position']['y'] + sy * off[0] + cy * off[1]
                wz = pose['position']['z'] + off[2]
                if kind == 'box':
                    sx, sy_, sz = dims
                elif kind == 'cylinder':
                    sx = sy_ = 2 * dims[0]
                    sz = dims[1]
                else:
                    sx = sy_ = 2 * dims[0]
                    sz = 2 * dims[0]
                if wz - sz / 2 > 1.2 or wz + sz / 2 < 0.05:
                    continue
                radius = math.hypot(sx, sy_) / 2 + 0.05
                ci, cj = ex.world_to_cell(wx, wy)
                span = int(radius / ex.RES) + 2
                for j in range(max(0, cj - span), min(ex.H, cj + span + 1)):
                    y = ex.Y0 + (j + 0.5) * ex.RES
                    for i in range(max(0, ci - span), min(ex.W, ci + span + 1)):
                        x = ex.X0 + (i + 0.5) * ex.RES
                        dx, dy = x - wx, y - wy
                        if kind == 'box':
                            lx = math.cos(-yaw) * dx - math.sin(-yaw) * dy
                            ly = math.sin(-yaw) * dx + math.cos(-yaw) * dy
                            hit = abs(lx) <= sx / 2 and abs(ly) <= sy_ / 2
                        else:
                            hit = math.hypot(dx, dy) <= sx / 2
                        if hit:
                            blocked_geom[j, i] = True
                count += 1
    legal, semantic = ex.load_masks()
    blocked = semantic | blocked_geom
    np.save(ROOT / 'outputs/mapping-explore/plan_combined.npy', blocked)
    for name, (x, y) in {'old obstacle (1.5,-7.2)': (1.5, -7.2), 'C door': (16.4, 0.3),
                         'A door': (12.9, 7.85)}.items():
        i, j = ex.world_to_cell(x, y)
        print(name, 'blocked' if blocked[j, i] else 'free')
    print(f'shapes {count}, geom cells {int(blocked_geom.sum())}, combined {int(blocked.sum())}')


if __name__ == '__main__':
    main()
