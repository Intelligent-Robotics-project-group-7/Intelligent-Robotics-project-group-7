# Metrics for matched localisation logs: position and heading error vs ground truth
# Reads the CSV written by match_logs. Pure Python (no rclpy).

from __future__ import annotations

import argparse
import csv
import math
import sys

from localisation_mapping.odom_baseline import odom_to_start_frame

COLUMNS = {
    'pf': ('pf_x', 'pf_y', 'pf_yaw'),
    'odom': ('odom_x', 'odom_y', 'odom_yaw'),
    'gt': ('gt_x', 'gt_y', 'gt_yaw'),
}
ESTIMATORS = ('pf', 'odom')


def read_matched(path):
    # Return {'pf': [(x, y, yaw), ...], 'odom': [...], 'gt': [...]}, one entry per matched row
    poses = {name: [] for name in COLUMNS}
    with open(path, newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            for name, (cx, cy, cyaw) in COLUMNS.items():
                poses[name].append((float(row[cx]), float(row[cy]), float(row[cyaw])))
    return poses


def position_error(est, ref):
    return math.hypot(est[0] - ref[0], est[1] - ref[1])


def heading_error_deg(est, ref):
    diff = est[2] - ref[2]
    return abs(math.degrees(math.atan2(math.sin(diff), math.cos(diff))))


def paired_errors(estimates, references):
    # One (position_m, heading_deg) pair per matched row
    return [
        (position_error(e, r), heading_error_deg(e, r))
        for e, r in zip(estimates, references)
    ]


def summarise(errors):
    # Summary statistics over (position_m, heading_deg) pairs; None if there are no rows
    if not errors:
        return None
    n = len(errors)
    positions = [p for p, _ in errors]
    headings = [h for _, h in errors]
    return {
        'n': n,
        'pos_rmse_m': math.sqrt(sum(p * p for p in positions) / n),
        'pos_mean_m': sum(positions) / n,
        'pos_max_m': max(positions),
        'heading_rmse_deg': math.sqrt(sum(h * h for h in headings) / n),
    }


def align_to_start(estimates, reference):
    # Re-express an estimate so its first row sits on the reference's first row
    # Same maths as the odometry baseline: start = ground truth, origin = estimate
    if not estimates:
        return []
    start = reference[0]
    origin = estimates[0]
    return [odom_to_start_frame(start, origin, e) for e in estimates]


def format_table(title, summaries):
    lines = [
        title,
        f'  {"source":<8}{"n":>6}{"pos RMSE":>12}{"pos mean":>12}'
        f'{"pos max":>12}{"heading RMSE":>16}',
    ]
    for name in ESTIMATORS:
        s = summaries[name]
        lines.append(
            f'  {name:<8}{s["n"]:>6}{s["pos_rmse_m"]:>10.3f} m'
            f'{s["pos_mean_m"]:>10.3f} m{s["pos_max_m"]:>10.3f} m'
            f'{s["heading_rmse_deg"]:>12.2f} deg')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Position and heading error vs ground truth for matched logs')
    parser.add_argument('matched_csv', help='CSV written by match_logs')
    parser.add_argument(
        '--align-start', action='store_true',
        help='also report each estimate after aligning its first row to ground truth')
    args = parser.parse_args(argv)

    poses = read_matched(args.matched_csv)
    if not poses['gt']:
        print('No matched rows to score', file=sys.stderr)
        return 2

    raw = {
        name: summarise(paired_errors(poses[name], poses['gt']))
        for name in ESTIMATORS
    }
    print(format_table(
        f'Metrics vs ground truth, raw ({len(poses["gt"])} matched rows)', raw))

    if args.align_start:
        aligned = {
            name: summarise(paired_errors(
                align_to_start(poses[name], poses['gt']), poses['gt']))
            for name in ESTIMATORS
        }
        print()
        print(format_table('Metrics vs ground truth, start-aligned', aligned))
    return 0


if __name__ == '__main__':
    sys.exit(main())
