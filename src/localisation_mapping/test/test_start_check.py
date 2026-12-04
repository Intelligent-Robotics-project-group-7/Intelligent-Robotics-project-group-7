import csv
import math

from localisation_mapping.start_check import check_start, main


def statuses(results):
    return {r['source']: r['status'] for r in results}


def test_matching_starts_pass():
    raw = {
        'ground_truth': [(10.0, 0.0, 0.0, 0.0)],
        'pf': [(10.1, 0.01, 0.0, 0.01)],
        'odom': [(10.05, 0.0, 0.02, 0.0)],
    }
    results, error = check_start(raw)
    assert error is None
    assert statuses(results) == {'pf': 'PASS', 'odom': 'PASS'}


def test_offset_odometry_start_fails():
    raw = {
        'ground_truth': [(10.0, 0.0, 0.0, 0.0)],
        'pf': [(10.0, 0.0, 0.0, 0.0)],
        'odom': [(10.0, 0.25, 0.0, 0.0)],
    }
    results, _ = check_start(raw)
    odom = next(r for r in results if r['source'] == 'odom')
    assert odom['status'] == 'FAIL'
    assert math.isclose(odom['position_m'], 0.25)


def test_heading_offset_fails():
    raw = {
        'ground_truth': [(10.0, 0.0, 0.0, 0.0)],
        'pf': [(10.0, 0.0, 0.0, 0.2)],
        'odom': [(10.0, 0.0, 0.0, 0.0)],
    }
    results, _ = check_start(raw)
    assert statuses(results) == {'pf': 'FAIL', 'odom': 'PASS'}


def test_heading_wraps_around_pi():
    # -179.4 deg and 179.4 deg are only about 1.2 deg apart
    raw = {
        'ground_truth': [(10.0, 0.0, 0.0, math.pi - 0.01)],
        'pf': [(10.0, 0.0, 0.0, -math.pi + 0.01)],
        'odom': [(10.0, 0.0, 0.0, math.pi - 0.01)],
    }
    results, _ = check_start(raw)
    assert statuses(results) == {'pf': 'PASS', 'odom': 'PASS'}


def test_sample_outside_window_is_missing():
    raw = {
        'ground_truth': [(10.0, 0.0, 0.0, 0.0)],
        'pf': [(11.0, 0.0, 0.0, 0.0)],
        'odom': [(10.1, 0.0, 0.0, 0.0)],
    }
    results, _ = check_start(raw, window=0.5)
    assert statuses(results) == {'pf': 'MISSING', 'odom': 'PASS'}


def test_missing_ground_truth_is_an_error():
    results, error = check_start({'pf': [(10.0, 0.0, 0.0, 0.0)]})
    assert results == []
    assert error is not None


def test_exit_codes_from_file(tmp_path):
    def write_log(path, odom_x):
        with open(path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(['stamp', 'source', 'x', 'y', 'yaw'])
            writer.writerow(['10.000000', 'ground_truth', '0.0', '0.0', '0.0'])
            writer.writerow(['10.000000', 'pf', '0.0', '0.0', '0.0'])
            writer.writerow(['10.000000', 'odom', str(odom_x), '0.0', '0.0'])

    good = tmp_path / 'good.csv'
    bad = tmp_path / 'bad.csv'
    write_log(good, 0.0)
    write_log(bad, 0.5)

    no_gt = tmp_path / 'no_gt.csv'
    with open(no_gt, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['stamp', 'source', 'x', 'y', 'yaw'])
        writer.writerow(['10.000000', 'pf', '0.0', '0.0', '0.0'])

    assert main([str(good)]) == 0
    assert main([str(bad)]) == 1
    assert main([str(no_gt)]) == 2
