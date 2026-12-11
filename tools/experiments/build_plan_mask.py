#!/usr/bin/env python3
"""Build a planning mask from exact collision geometry + semantic no-go.

Walls and props come from Gazebo link poses (captured by
scripts/link_states_survey.sh) and their SDF collision boxes. Grass, water and
the football field come from the semantic PGM. Door gaps stay open because
only real collision boxes block, not the rasterised wall pixels.
"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml
from scipy.ndimage import binary_dilation, binary_opening

RES, X0, Y0, W, H = 0.05, -30.0, -20.0, 1200, 800
SOLUTION = Path('/home/jerry/SmartCar/22round2-solution')
ROOT = Path('/home/jerry/SmartCar/22round2-lab')
MODELS = Path('/home/jerry/SmartCar/22round2/src/gazebo/smart_car_description/worlds')
TEXTURE = Path('/home/jerry/SmartCar/22round2/src/gazebo/smart_car_description/'
                'worlds/my_ground_plane/materials/textures/campus_map.png')
LINKS = ROOT / 'outputs/mapping-route/link_states.txt'


def box_collisions(sdf, model_name):
    root = ET.parse(sdf).getroot()
    out = {}
    for model in root.findall('.//model'):
        for link in model.findall('link'):
            key = f'{model_name}::{link.get("name")}'
            items = []
            for c in link.findall('collision'):
                size = c.find('geometry/box/size')
                if size is None:
                    continue
                pose = c.find('pose')
                off = [float(v) for v in pose.text.split()] if pose is not None else [0.0] * 6
                items.append(([float(v) for v in size.text.split()], off))
            if items:
                out[key] = items
    return out


def main():
    poses = {n: p for n, p in zip(*(lambda d: (d['name'], d['pose']))(
        list(yaml.safe_load_all(open(LINKS)))[0]))}
    boxes = []
    for key, pose in poses.items():
        model = key.split('::')[0]
        if model == 'my_ground_plane':
            continue
        sdf = (MODELS / 'map.world') if model == 'sc_world' else (MODELS / model / 'model.sdf')
        if not sdf.exists():
            continue
        for k, items in box_collisions(sdf, model).items():
            if k != key:
                continue
            yaw = 2 * math.atan2(pose['orientation']['z'], pose['orientation']['w'])
            cy, sy = math.cos(yaw), math.sin(yaw)
            for size, off in items:
                ox, oy = off[0], off[1]
                wx = pose['position']['x'] + cy * ox - sy * oy
                wy = pose['position']['y'] + sy * ox + cy * oy
                wz = pose['position']['z'] + off[2]
                if wz - size[2] / 2 > 1.2 or wz + size[2] / 2 < 0.05:
                    continue
                boxes.append((wx, wy, yaw + off[5], size[0], size[1]))

    walls = np.zeros((H, W), bool)
    for cx, cy, yaw, sx, sy in boxes:
        r = math.hypot(sx, sy) / 2 + 0.05
        i0 = max(0, int((cx - r - X0) / RES)); i1 = min(W, int((cx + r - X0) / RES) + 1)
        j0 = max(0, int((cy - r - Y0) / RES)); j1 = min(H, int((cy + r - Y0) / RES) + 1)
        c, s = math.cos(-yaw), math.sin(-yaw)
        for j in range(j0, j1):
            y = Y0 + (j + 0.5) * RES
            for i in range(i0, i1):
                x = X0 + (i + 0.5) * RES
                dx, dy = x - cx, y - cy
                lx = c * dx - s * dy
                ly = s * dx + c * dy
                if abs(lx) <= sx / 2 and abs(ly) <= sy / 2:
                    walls[j, i] = True

    from PIL import Image
    texture = Image.open(TEXTURE).convert('RGB').resize((W, H), Image.BILINEAR)
    rgb = np.asarray(texture).astype(int)
    red, green, blue = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    grass = (green > red + 15) & (green > blue + 15)
    water = (blue > red + 20) & (blue > green + 10)
    # PGM rows run top-down; the grid uses y increasing upwards.
    no_go = np.flipud(grass | water)
    blocked = walls | no_go
    np.save(ROOT / 'outputs/mapping-explore/plan_blocked.npy', blocked)
    np.save(ROOT / 'outputs/mapping-explore/plan_walls.npy', walls)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    img = np.zeros((H, W, 3), np.uint8)
    img[:, :] = (255, 255, 255)
    img[no_go] = (120, 200, 120)
    img[walls] = (0, 0, 0)
    fig, ax = plt.subplots(figsize=(15, 10))
    ax.imshow(img, origin='lower', extent=[X0, X0 + W * RES, Y0, Y0 + H * RES])
    ax.set_aspect('equal'); ax.grid(alpha=.3)
    ax.set_title('planning mask: black walls/props from exact geometry, green semantic no-go')
    fig.savefig(ROOT / 'outputs/mapping-explore/plan_mask.png', dpi=120, bbox_inches='tight')
    print('boxes', len(boxes), 'wall cells', int(walls.sum()), 'no_go cells', int(no_go.sum()))


if __name__ == '__main__':
    main()
