#!/usr/bin/env python3
"""Render the legal-area coverage reached by explore_mapping.py."""

import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import yaml

from explore_mapping import load_masks, X0, Y0, RES  # noqa: E402


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--csv', required=True)
    parser.add_argument('--out', required=True)
    args = parser.parse_args()
    legal, blocked = load_masks()
    seen = np.load(args.csv + '.seen.npy')
    summary = {}
    if Path(args.csv + '.json').exists():
        summary = json.load(open(args.csv + '.json'))

    height, width = legal.shape
    image = np.zeros((height, width, 3), np.uint8)
    image[:, :] = (246, 246, 246)
    image[blocked] = (70, 70, 70)
    image[legal & ~seen] = (255, 196, 120)
    image[legal & seen] = (120, 200, 120)
    fig, ax = plt.subplots(figsize=(14, 9))
    ax.imshow(image, origin='lower', extent=[X0, X0 + width * RES, Y0, Y0 + height * RES])
    ax.set_aspect('equal')
    ax.grid(alpha=0.25)
    ax.set_xlabel('world x (m)')
    ax.set_ylabel('world y (m)')
    coverage = summary.get('coverage')
    title = 'legal-area coverage'
    if coverage is not None:
        title += f": {coverage * 100:.1f}% ({summary.get('seen_legal_m2')} m2 of legal)"
    ax.set_title(title)
    ax.plot(-6, -13, 'b*', markersize=12, label='start')
    if 'x' in summary:
        ax.plot(summary['x'], summary['y'], 'ro', markersize=8, label='finish')
    ax.legend(loc='upper right')
    fig.tight_layout()
    fig.savefig(args.out, dpi=150)
    print('saved', args.out)


if __name__ == '__main__':
    main()
