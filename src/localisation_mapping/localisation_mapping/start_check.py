# Start-pose alignment check: do PF, odometry and ground truth start in the same place?
# Report only, no data is changed. Pure Python (no rclpy), exit codes: 0 pass, 1 fail, 2 missing

from __future__ import annotations

import argparse
import math
import sys

from localisation_mapping.match_logs import (
    read_raw_log,
    SOURCE_GROUND_TRUTH,
    SOURCE_ODOM,
    SOURCE_PF,
)

DEFAULT_WINDOW_S = 0.5
DEFAULT_MAX_POSITION_M = 0.10
DEFAULT_MAX_HEADING_DEG = 5.0

CHECKED_SOURCES = (SOURCE_PF, SOURCE_ODOM)


def first_sample_in_window(samples, t0, window):
    # Earliest (stamp, x, y, yaw) with t0 <= stamp <= t0 + window, or None
    in_window = [s for s in samples if t0 <= s[0] <= t0 + window]
    return min(in_window, key=lambda s: s[0]) if in_window else None


def position_error(a, b):
    return math.hypot(a[1] - b[1], a[2] - b[2])


def heading_error_deg(a, b):
    # Smallest angle between the two yaws, so -179 deg and 179 deg are 2 deg apart
    diff = a[3] - b[3]
    return abs(math.degrees(math.atan2(math.sin(diff), math.cos(diff))))


def check_start(raw, window=DEFAULT_WINDOW_S,
                max_position=DEFAULT_MAX_POSITION_M,
                max_heading_deg=DEFAULT_MAX_HEADING_DEG):
    # Returns (results, error). results: one dict per checked source.
    # status is PASS, FAIL or MISSING; error is a message if there is no reference.
    ground_truth = raw.get(SOURCE_GROUND_TRUTH, [])
    if not ground_truth:
        return [], 'no ground-truth samples in the log'

    reference = min(ground_truth, key=lambda s: s[0])
    t0 = reference[0]
    results = []
    for source in CHECKED_SOURCES:
        sample = first_sample_in_window(raw.get(source, []), t0, window)
        if sample is None:
            results.append({'source': source, 'status': 'MISSING'})
            continue
        pos = position_error(sample, reference)
        head = heading_error_deg(sample, reference)
        ok = pos <= max_position and head <= max_heading_deg
        results.append({
            'source': source,
            'status': 'PASS' if ok else 'FAIL',
            'position_m': pos,
            'heading_deg': head,
        })
    return results, None


def format_report(results, reference_time, window, max_position, max_heading_deg):
    lines = [
        f'Start-pose check (reference: ground truth at {reference_time:.6f} s, '
        f'window {window} s, limits {max_position} m / {max_heading_deg} deg)',
    ]
    for r in results:
        if r['status'] == 'MISSING':
            lines.append(f'  {r["source"]:<8} MISSING  no sample within {window} s of start')
        else:
            lines.append(
                f'  {r["source"]:<8} {r["status"]:<8} '
                f'position {r["position_m"]:.3f} m   heading {r["heading_deg"]:.2f} deg')
    return '\n'.join(lines)


def exit_code(results):
    # 0 if every source passed, 2 if any source is missing data, else 1
    if any(r['status'] == 'MISSING' for r in results):
        return 2
    if all(r['status'] == 'PASS' for r in results):
        return 0
    return 1


def main(argv=None):
    parser = argparse.ArgumentParser(
        description='Check that PF, odometry and ground truth start together')
    parser.add_argument('input_csv', help='raw CSV from localisation_logger')
    parser.add_argument(
        '--window', type=float, default=DEFAULT_WINDOW_S,
        help='seconds after the first ground-truth sample to look for a start')
    parser.add_argument(
        '--max-position', type=float, default=DEFAULT_MAX_POSITION_M,
        help='largest allowed start position error in metres')
    parser.add_argument(
        '--max-heading-deg', type=float, default=DEFAULT_MAX_HEADING_DEG,
        help='largest allowed start heading error in degrees')
    args = parser.parse_args(argv)

    raw = read_raw_log(args.input_csv)
    results, error = check_start(
        raw, window=args.window,
        max_position=args.max_position,
        max_heading_deg=args.max_heading_deg)
    if error:
        print(f'Start-pose check cannot run: {error}', file=sys.stderr)
        return 2

    reference_time = min(s[0] for s in raw[SOURCE_GROUND_TRUTH])
    print(format_report(
        results, reference_time, args.window,
        args.max_position, args.max_heading_deg))
    return exit_code(results)


if __name__ == '__main__':
    sys.exit(main())
