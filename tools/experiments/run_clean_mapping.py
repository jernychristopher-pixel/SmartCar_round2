#!/usr/bin/env python3
"""Drive clean mapping loops, iteratively avoiding stuck points.

Usage (after sourcing scripts/env.bash):
    python3 tools/experiments/run_clean_mapping.py --preset outer \
        --route maps/routes/clean_outer_run.csv \
        --csv outputs/clean_outer_run.csv \
        --block-file outputs/clean_blocks.txt
"""

import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path


def run(cmd, timeout):
    print('RUN', ' '.join(cmd), flush=True)
    try:
        proc = subprocess.run(cmd, timeout=timeout)
        return proc.returncode
    except subprocess.TimeoutExpired:
        print('TIMEOUT', flush=True)
        return -1


def run_follower(cmd, summary_file, timeout):
    """Run the follower, stop it once it has written its summary file."""
    print('RUN', ' '.join(cmd), flush=True)
    proc = subprocess.Popen(cmd)
    started = time.monotonic()
    try:
        while time.monotonic() - started < timeout:
            if summary_file.exists() and summary_file.stat().st_size > 0:
                break
            if proc.poll() is not None:
                break
            time.sleep(1.0)
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=5)
    return proc.returncode


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--preset', choices=['outer', 'inner'], default='outer')
    parser.add_argument('--route', default='maps/routes/clean_outer_run.csv')
    parser.add_argument('--csv', default='outputs/clean_outer_run.csv')
    parser.add_argument('--block-file', default='outputs/clean_blocks.txt')
    parser.add_argument('--dense-pgm', default='')
    parser.add_argument('--speed', type=float, default=0.26)
    parser.add_argument('--guard', type=float, default=0.30)
    parser.add_argument('--max-attempts', type=int, default=30)
    parser.add_argument('--waypoints', default='')
    parser.add_argument('--slam', action='store_true')
    parser.add_argument('--block-rect', default='')
    args = parser.parse_args()

    block = Path(args.block_file)
    block.parent.mkdir(parents=True, exist_ok=True)
    block.touch(exist_ok=True)

    for attempt in range(args.max_attempts):
        plan_cmd = [sys.executable, 'tools/experiments/plan_clean_route.py',
                    '--preset', args.preset, '--out', args.route,
                    '--block-file', str(block), '--clearance', '0.22']
        if args.waypoints:
            plan_cmd += ['--waypoints=' + args.waypoints]
        if args.block_rect:
            plan_cmd += ['--block-rect=' + args.block_rect]
        if args.dense_pgm and Path(args.dense_pgm).exists():
            plan_cmd += ['--dense-pgm', args.dense_pgm]
        if run(plan_cmd, timeout=120) != 0:
            print('planning with dense overlay failed; retry with semantic map only', flush=True)
            plan_cmd = [sys.executable, 'tools/experiments/plan_clean_route.py',
                        '--preset', args.preset, '--out', args.route,
                        '--block-file', str(block), '--clearance', '0.22']
            if args.waypoints:
                plan_cmd += ['--waypoints=' + args.waypoints]
            if args.block_rect:
                plan_cmd += ['--block-rect=' + args.block_rect]
            if run(plan_cmd, timeout=120) != 0:
                print('planning failed', flush=True)
                return 1

        csv_path = args.csv
        follow_cmd = [sys.executable, 'tools/experiments/mapping_follow.py',
                      '--path', args.route, '--origin', '0', '0',
                      '--csv', csv_path, '--speed', str(args.speed),
                      '--lookahead', '0.70', '--guard', str(args.guard),
                      '--timeout', '2400', '--start-nearest',
                      '--stuck-seconds', '8']
        follow_cmd += ['--slam'] if args.slam else ['--truth']
        if attempt > 0:
            # back away from the obstruction before replanning onwards
            back = [sys.executable, '-c',
                    'import subprocess,time\n'
                    'subprocess.run(["ros2","topic","pub","-r","10","--times","25",'
                    '"/round2/cmd_vel","geometry_msgs/msg/Twist",'
                    '"{linear: {x: -0.12}}"])\n'
                    'time.sleep(0.5)']
            run(back, timeout=30)
        summary_file = Path(csv_path + '.json')
        if summary_file.exists():
            summary_file.unlink()
        run_follower(follow_cmd, summary_file, timeout=2600)
        if not summary_file.exists():
            print('no summary; abort', flush=True)
            return 1
        summary = json.loads(summary_file.read_text())
        print('attempt', attempt, summary, flush=True)
        if summary.get('result') in ('reached',):
            print('segment complete', flush=True)
            return 0
        x, y = summary.get('x'), summary.get('y')
        if x is None:
            return 1
        radius = 0.9
        try:
            for line in block.read_text().splitlines():
                parts = [v for v in line.replace(',', ' ').split() if v]
                if len(parts) >= 2 and math.hypot(float(parts[0]) - x, float(parts[1]) - y) < 2.0:
                    radius = 1.6
                    break
        except Exception:
            pass
        with block.open('a') as f:
            f.write(f'{x:.2f},{y:.2f},{radius:.2f}\n')
        summary_file.unlink()
        time.sleep(2)
    print('attempt limit reached', flush=True)
    return 1


if __name__ == '__main__':
    sys.exit(main())
