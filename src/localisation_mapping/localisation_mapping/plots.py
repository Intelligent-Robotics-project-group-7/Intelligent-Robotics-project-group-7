# Plots for matched localisation logs: trajectories and error over time (PNG output)
# Uses matplotlib Figure objects directly, so no display is needed.

from __future__ import annotations

import argparse
import csv
import os
import sys

from localisation_mapping.metrics import (
    align_to_start,
    ESTIMATORS,
    paired_errors,
    read_matched,
)
from matplotlib.figure import Figure

LABELS = {'pf': 'Particle filter', 'odom': 'Odometry only', 'gt': 'Ground truth'}
STYLES = {'pf': '-', 'odom': '--', 'gt': ':'}


def read_stamps(path):
    with open(path, newline='', encoding='utf-8') as f:
        return [float(row['stamp']) for row in csv.DictReader(f)]


def plot_trajectories(poses, path, title):
    fig = Figure(figsize=(7, 7))
    ax = fig.add_subplot()
    for name in ('gt', 'pf', 'odom'):
        xs = [p[0] for p in poses[name]]
        ys = [p[1] for p in poses[name]]
        ax.plot(xs, ys, STYLES[name], label=LABELS[name])
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_aspect('equal', adjustable='datalim')
    ax.set_title(title)
    ax.legend()
    ax.grid(True)
    fig.savefig(path, dpi=120)


def plot_errors(stamps, poses, path, title):
    # Top: position error over time. Bottom: heading error over time.
    t0 = stamps[0]
    times = [s - t0 for s in stamps]
    fig = Figure(figsize=(8, 7))
    pos_ax = fig.add_subplot(2, 1, 1)
    head_ax = fig.add_subplot(2, 1, 2)
    for name in ESTIMATORS:
        errors = paired_errors(poses[name], poses['gt'])
        pos_ax.plot(times, [p for p, _ in errors], label=LABELS[name])
        head_ax.plot(times, [h for _, h in errors], label=LABELS[name])
    pos_ax.set_ylabel('position error (m)')
    head_ax.set_ylabel('heading error (deg)')
    head_ax.set_xlabel('time since first matched row (s)')
    pos_ax.set_title(title)
    pos_ax.legend()
    pos_ax.grid(True)
    head_ax.grid(True)
    fig.tight_layout()
    fig.savefig(path, dpi=120)


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Trajectory and error plots for matched localisation logs')
    parser.add_argument('matched_csv', help='CSV written by match_logs')
    parser.add_argument(
        '--output-dir', default='.',
        help='folder for the PNG files (default: current folder)')
    parser.add_argument(
        '--align-start', action='store_true',
        help='plot each estimate after aligning its first row to ground truth')
    args = parser.parse_args(argv)

    poses = read_matched(args.matched_csv)
    if not poses['gt']:
        print('No matched rows to plot', file=sys.stderr)
        return 2
    stamps = read_stamps(args.matched_csv)

    if args.align_start:
        for name in ESTIMATORS:
            poses[name] = align_to_start(poses[name], poses['gt'])
        suffix = ' (start-aligned)'
    else:
        suffix = ' (raw)'

    os.makedirs(args.output_dir, exist_ok=True)
    tag = '_aligned' if args.align_start else '_raw'
    trajectories = os.path.join(args.output_dir, f'trajectories{tag}.png')
    errors = os.path.join(args.output_dir, f'error_over_time{tag}.png')
    plot_trajectories(poses, trajectories, 'Trajectories' + suffix)
    plot_errors(stamps, poses, errors, 'Error over time' + suffix)
    print(f'Wrote {trajectories}')
    print(f'Wrote {errors}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
