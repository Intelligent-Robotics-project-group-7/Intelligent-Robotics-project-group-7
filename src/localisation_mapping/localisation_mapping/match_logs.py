# Match raw localisation logs by timestamp: one matched row per PF estimate
# Pure Python (no rclpy), so it runs anywhere Python 3 is available

from __future__ import annotations

import argparse
import bisect
import csv
import sys

# Source labels written by localisation_logger.py
SOURCE_PF = 'pf'
SOURCE_ODOM = 'odom'
SOURCE_GROUND_TRUTH = 'ground_truth'

MATCHED_HEADER = [
    'stamp',
    'pf_x', 'pf_y', 'pf_yaw',
    'odom_x', 'odom_y', 'odom_yaw', 'odom_dt',
    'gt_x', 'gt_y', 'gt_yaw', 'gt_dt',
]


class SampleIndex:
    # Samples from one source, sorted by stamp, for nearest-time lookup

    def __init__(self, samples):
        self.samples = sorted(samples, key=lambda s: s[0])
        self.stamps = [s[0] for s in self.samples]

    def nearest(self, stamp, tolerance):
        # Return (dt, sample) for the closest sample within tolerance, else None
        i = bisect.bisect_left(self.stamps, stamp)
        best = None
        for j in (i - 1, i):
            if 0 <= j < len(self.samples):
                dt = abs(self.samples[j][0] - stamp)
                if dt <= tolerance and (best is None or dt < best[0]):
                    best = (dt, self.samples[j])
        return best


def read_raw_log(path):
    # Return {source: [(stamp, x, y, yaw), ...]} from a localisation_logger CSV
    samples = {}
    with open(path, newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            sample = (
                float(row['stamp']), float(row['x']),
                float(row['y']), float(row['yaw']),
            )
            samples.setdefault(row['source'], []).append(sample)
    return samples


def match_samples(raw, tolerance):
    # One row per PF estimate, paired with nearest odometry and ground-truth samples
    # Returns (rows, dropped_count); a PF row is dropped if either match is missing
    odom = SampleIndex(raw.get(SOURCE_ODOM, []))
    gt = SampleIndex(raw.get(SOURCE_GROUND_TRUTH, []))
    rows = []
    dropped = 0
    for stamp, px, py, pyaw in raw.get(SOURCE_PF, []):
        odom_match = odom.nearest(stamp, tolerance)
        gt_match = gt.nearest(stamp, tolerance)
        if odom_match is None or gt_match is None:
            dropped += 1
            continue
        odom_dt, (_, ox, oy, oyaw) = odom_match
        gt_dt, (_, gx, gy, gyaw) = gt_match
        rows.append([
            stamp, px, py, pyaw,
            ox, oy, oyaw, odom_dt,
            gx, gy, gyaw, gt_dt,
        ])
    return rows, dropped


def write_matched(path, rows):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(MATCHED_HEADER)
        for row in rows:
            writer.writerow([f'{value:.6f}' for value in row])


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Match localisation logs by timestamp')
    parser.add_argument('input_csv', help='raw CSV from localisation_logger')
    parser.add_argument('output_csv', help='matched CSV to write')
    parser.add_argument(
        '--tolerance', type=float, default=0.05,
        help='maximum time gap in seconds for a match (default 0.05)')
    args = parser.parse_args(argv)

    rows, dropped = match_samples(read_raw_log(args.input_csv), args.tolerance)
    write_matched(args.output_csv, rows)
    print(
        f'Matched {len(rows)} PF rows, dropped {dropped} '
        f'with no odometry or ground-truth match within {args.tolerance} s',
        file=sys.stderr)
    return 0


if __name__ == '__main__':
    sys.exit(main())
