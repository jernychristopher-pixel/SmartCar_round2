#!/usr/bin/env python3
"""Post-run compliance check: did the vehicle enter a no-go semantic area?

Uses the logged ground-truth pose (test bench only) against the semantic
traversability raster and the ground texture (green = lawn/football pitch,
blue = water). Outputs a JSON summary with distance/time inside no-go areas.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

RES, X0, Y0, W, H = 0.05, -30.0, -20.0, 1200, 800
SEMANTIC = Path('/home/jerry/SmartCar/22round2-solution/src/round2_navigation/'
                'maps/fitted_traversability_demo.pgm')
TEXTURE = Path('/home/jerry/SmartCar/22round2/src/gazebo/smart_car_description/'
               'worlds/my_ground_plane/materials/textures/campus_map.png')


def load_semantic():
    raw = SEMANTIC.read_bytes().split(b'\n', 3)
    w, h = map(int, raw[1].split())
    sem = np.flipud(np.frombuffer(raw[3], np.uint8)[: w * h].reshape(h, w))
    return sem > 250


def load_texture_masks():
    bits = np.asarray(Image.open(TEXTURE).convert('RGB')).astype(int)
    th, tw = bits.shape[:2]
    xs = X0 + (np.arange(W) + 0.5) * RES
    ys = Y0 + (np.arange(H) + 0.5) * RES
    u = ((xs + 30.0) / 60.0 * tw).astype(int).clip(0, tw - 1)
    v = ((1.0 - (ys + 20.0) / 40.0) * th).astype(int).clip(0, th - 1)
    rgb = bits[v[:, None], u[None, :]]
    r, g, b = rgb[..., 0], rgb[..., 1], rgb[..., 2]
    green = (g > r + 15) & (g > b + 15) & (g > 60)
    water = (b > r + 30) & (b > g + 20) & (b > 90)
    return green, water


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--truth', required=True)
    parser.add_argument('--out', default='')
    parser.add_argument('--step', type=float, default=0.05)
    args = parser.parse_args()
    legal = load_semantic()
    green, water = load_texture_masks()
    rows = []
    with open(args.truth) as f:
        for row in csv_reader(f):
            rows.append(row)
    samples = 0
    green_hits = water_hits = illegal_hits = 0
    travel = 0.0
    bad_travel = 0.0
    segments = []
    current = None
    prev = None
    for t, x, y, yaw in rows:
        samples += 1
        i = int((x - X0) / RES)
        j = int((y - Y0) / RES)
        if not (0 <= i < W and 0 <= j < H):
            continue
        is_green = bool(green[j, i])
        is_water = bool(water[j, i])
        is_legal = bool(legal[j, i])
        bad = is_green or is_water or (not is_legal)
        green_hits += int(is_green)
        water_hits += int(is_water)
        illegal_hits += int(not is_legal)
        if prev is not None:
            d = math.hypot(x - prev[0], y - prev[1])
            travel += d
            if bad:
                bad_travel += d
        if bad and current is None:
            current = [t, t, x, y, x, y, 0]
        if bad:
            current[1] = t
            current[4] = x
            current[5] = y
            current[6] += 1
        elif current is not None:
            segments.append(current)
            current = None
        prev = (x, y)
    if current is not None:
        segments.append(current)
    result = {
        'samples': samples,
        'green_hits': green_hits,
        'water_hits': water_hits,
        'non_legal_hits': illegal_hits,
        'travel_m': round(travel, 2),
        'bad_travel_m': round(bad_travel, 2),
        'segments': [
            {'t0': round(s[0], 2), 't1': round(s[1], 2),
             'x0': round(s[2], 2), 'y0': round(s[3], 2),
             'x1': round(s[4], 2), 'y1': round(s[5], 2),
             'samples': s[6]}
            for s in segments
        ],
    }
    print(json.dumps(result, indent=1))
    if args.out:
        Path(args.out).write_text(json.dumps(result, indent=1))


def csv_reader(f):
    import csv
    reader = csv.reader(f)
    next(reader, None)
    for row in reader:
        if len(row) < 4:
            continue
        yield float(row[0]), float(row[1]), float(row[2]), float(row[3])


if __name__ == '__main__':
    main()
