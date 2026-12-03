import csv
import math

from localisation_mapping.metrics import (
    align_to_start,
    main,
    paired_errors,
    summarise,
)
import pytest


GT = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (2.0, 0.0, 0.0)]


def test_identical_estimate_has_zero_error():
    stats = summarise(paired_errors(GT, GT))
    assert stats['n'] == 3
    assert stats['pos_rmse_m'] == pytest.approx(0.0)
    assert stats['heading_rmse_deg'] == pytest.approx(0.0)


def test_constant_offset_gives_known_rmse():
    est = [(x + 0.1, y, yaw) for x, y, yaw in GT]
    stats = summarise(paired_errors(est, GT))
    assert stats['pos_rmse_m'] == pytest.approx(0.1)
    assert stats['pos_mean_m'] == pytest.approx(0.1)
    assert stats['pos_max_m'] == pytest.approx(0.1)


def test_heading_error_reported_in_degrees():
    est = [(x, y, yaw + 0.1) for x, y, yaw in GT]
    stats = summarise(paired_errors(est, GT))
    assert stats['heading_rmse_deg'] == pytest.approx(math.degrees(0.1))


def test_heading_wraps_around_pi():
    ref = [(0.0, 0.0, math.pi - 0.01)]
    est = [(0.0, 0.0, -math.pi + 0.01)]
    errors = paired_errors(est, ref)
    assert errors[0][1] == pytest.approx(math.degrees(0.02), abs=1e-6)


def test_summarise_empty_is_none():
    assert summarise([]) is None


def test_align_to_start_removes_constant_offset():
    est = [(x + 5.0, y + 5.0, yaw) for x, y, yaw in GT]
    aligned = align_to_start(est, GT)
    stats = summarise(paired_errors(aligned, GT))
    assert stats['pos_rmse_m'] == pytest.approx(0.0, abs=1e-9)


def test_align_to_start_removes_rotated_origin():
    # Estimate starts facing +90 deg but drives along its own +y, i.e. the same path as GT
    est = [(0.0, 0.0, math.pi / 2), (0.0, 1.0, math.pi / 2), (0.0, 2.0, math.pi / 2)]
    aligned = align_to_start(est, GT)
    stats = summarise(paired_errors(aligned, GT))
    assert stats['pos_rmse_m'] == pytest.approx(0.0, abs=1e-9)
    assert stats['heading_rmse_deg'] == pytest.approx(0.0, abs=1e-6)


def test_main_writes_table_and_exit_code(tmp_path, capsys):
    path = tmp_path / 'matched.csv'
    header = [
        'stamp', 'pf_x', 'pf_y', 'pf_yaw', 'odom_x', 'odom_y', 'odom_yaw', 'odom_dt',
        'gt_x', 'gt_y', 'gt_yaw', 'gt_dt',
    ]
    with open(path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for i, (x, y, yaw) in enumerate(GT):
            writer.writerow([
                f'{i:.6f}', f'{x + 0.1:.6f}', f'{y:.6f}', f'{yaw:.6f}',
                f'{x:.6f}', f'{y:.6f}', f'{yaw:.6f}', '0.000000',
                f'{x:.6f}', f'{y:.6f}', f'{yaw:.6f}', '0.000000',
            ])

    assert main([str(path), '--align-start']) == 0
    out = capsys.readouterr().out
    assert 'Metrics vs ground truth, raw (3 matched rows)' in out
    assert 'start-aligned' in out
    assert 'pf' in out and 'odom' in out


def test_main_empty_log_returns_error(tmp_path):
    path = tmp_path / 'empty.csv'
    with open(path, 'w', newline='', encoding='utf-8') as f:
        csv.writer(f).writerow([
            'stamp', 'pf_x', 'pf_y', 'pf_yaw', 'odom_x', 'odom_y', 'odom_yaw', 'odom_dt',
            'gt_x', 'gt_y', 'gt_yaw', 'gt_dt',
        ])
    assert main([str(path)]) == 2
