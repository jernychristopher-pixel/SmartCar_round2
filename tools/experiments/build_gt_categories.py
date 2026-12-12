#!/usr/bin/env python3
"""Build per-category GT obstacle masks (walls / shelves / cargo / cones / signs)."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import build_gt_map as bg


def category_for(name: str) -> str:
    if name.startswith('Wall'):
        return 'walls'
    if name.startswith('shelf'):
        return 'shelves'
    if name.startswith('cargo'):
        return 'cargo'
    if name.startswith('cone_block') or name.startswith('road_hazard'):
        return 'cones'
    if name.startswith('road_sign') or name == 'info_board':
        return 'signs'
    return 'other'


def main():
    import xml.etree.ElementTree as ET
    world_root = ET.parse(bg.WORLD_DIR / 'map.world').getroot().find('world')
    states = {}
    for state in world_root.findall('state'):
        for model in state.findall('model'):
            pose = model.find('pose')
            if pose is not None:
                states[model.get('name')] = [float(v) for v in pose.text.split()]
    masks = {}
    for model in world_root.findall('model'):
        name = model.get('name')
        pose_node = model.find('pose')
        if pose_node is None:
            continue
        base = [float(v) for v in pose_node.text.split()]
        if name in states:
            base = list(states[name])
        cat = category_for(name)
        masks.setdefault(cat, np.zeros((bg.H, bg.W), bool))
        bg.add_model(masks[cat], model, base, 0.01, 1.2)
    for include in world_root.findall('include'):
        uri = include.findtext('uri', '')
        if not uri.startswith('model://'):
            continue
        model_name = uri[len('model://'):].split('/')[0]
        sdf = bg.WORLD_DIR / model_name / 'model.sdf'
        if not sdf.exists():
            continue
        instance = include.findtext('name') or model_name
        pose_node = include.find('pose')
        base = [float(v) for v in pose_node.text.split()] if pose_node is not None else [0.0] * 6
        if instance in states:
            base = list(states[instance])
        root = ET.parse(sdf).getroot().find('model')
        model_pose = root.find('pose')
        if model_pose is not None:
            base = bg.compose(base, [float(v) for v in model_pose.text.split()])
        cat = category_for(instance)
        masks.setdefault(cat, np.zeros((bg.H, bg.W), bool))
        bg.add_model(masks[cat], root, base, 0.01, 1.2)
    out = Path('/tmp/gt_categories.npz')
    np.savez_compressed(out, **masks)
    for k, v in masks.items():
        print(k, int(v.sum()))
    print('saved', out)


if __name__ == '__main__':
    main()
