import csv
import os

from localisation_mapping.plots import main
import pytest

pytest.importorskip('matplotlib')

PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'
HEADER = [
    'stamp', 'pf_x', 'pf_y', 'pf_yaw',
    'odom_x', 'odom_y', 'odom_yaw', 'odom_dt',
    'gt_x', 'gt_y', 'gt_yaw', 'gt_dt',
]


def write_matched(path, rows):
    with open(path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        writer.writerows(rows)


def sample_rows():
    rows = []
    for i in range(5):
        x = float(i)
        rows.append([
            f'{i:.6f}', f'{x + 0.1:.6f}', '0.000000', '0.000000',
            f'{x + 0.3:.6f}', '0.000000', '0.000000', '0.000000',
            f'{x:.6f}', '0.000000', '0.000000', '0.000000',
        ])
    return rows


def assert_png(path):
    assert os.path.exists(path)
    with open(path, 'rb') as f:
        assert f.read(8) == PNG_SIGNATURE


def test_writes_both_plots(tmp_path):
    matched = tmp_path / 'matched.csv'
    out = tmp_path / 'plots'
    write_matched(matched, sample_rows())

    assert main([str(matched), '--output-dir', str(out)]) == 0

    assert_png(out / 'trajectories_raw.png')
    assert_png(out / 'error_over_time_raw.png')


def test_aligned_option_writes_aligned_files(tmp_path):
    matched = tmp_path / 'matched.csv'
    out = tmp_path / 'plots'
    write_matched(matched, sample_rows())

    assert main([str(matched), '--output-dir', str(out), '--align-start']) == 0

    assert_png(out / 'trajectories_aligned.png')
    assert_png(out / 'error_over_time_aligned.png')


def test_empty_log_returns_error(tmp_path):
    matched = tmp_path / 'empty.csv'
    write_matched(matched, [])

    assert main([str(matched), '--output-dir', str(tmp_path / 'plots')]) == 2
