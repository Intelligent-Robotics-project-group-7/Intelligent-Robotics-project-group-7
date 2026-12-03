import csv

from localisation_mapping.match_logs import (
    main,
    match_samples,
    MATCHED_HEADER,
)


def test_exact_times_match():
    raw = {
        'pf': [(1.0, 1.0, 2.0, 0.5)],
        'odom': [(1.0, 1.1, 2.1, 0.6)],
        'ground_truth': [(1.0, 0.9, 1.9, 0.4)],
    }
    rows, dropped = match_samples(raw, tolerance=0.05)
    assert dropped == 0
    assert len(rows) == 1
    row = rows[0]
    assert (row[1], row[2], row[3]) == (1.0, 2.0, 0.5)
    assert (row[4], row[5], row[6]) == (1.1, 2.1, 0.6)
    assert (row[8], row[9], row[10]) == (0.9, 1.9, 0.4)
    assert row[7] == 0.0
    assert row[11] == 0.0


def test_picks_nearest_candidate():
    raw = {
        'pf': [(1.0, 0.0, 0.0, 0.0)],
        'odom': [
            (0.90, 9.0, 0.0, 0.0),
            (0.99, 1.0, 0.0, 0.0),
            (1.03, 2.0, 0.0, 0.0),
        ],
        'ground_truth': [(1.0, 0.0, 0.0, 0.0)],
    }
    rows, _ = match_samples(raw, tolerance=0.05)
    assert rows[0][4] == 1.0
    assert abs(rows[0][7] - 0.01) < 1e-9


def test_sample_outside_tolerance_is_dropped():
    raw = {
        'pf': [(1.0, 0.0, 0.0, 0.0)],
        'odom': [(1.0, 0.0, 0.0, 0.0)],
        'ground_truth': [(1.5, 0.0, 0.0, 0.0)],
    }
    rows, dropped = match_samples(raw, tolerance=0.05)
    assert rows == []
    assert dropped == 1


def test_missing_source_drops_every_pf_row():
    raw = {
        'pf': [(1.0, 0.0, 0.0, 0.0)],
        'odom': [(1.0, 0.0, 0.0, 0.0)],
    }
    rows, dropped = match_samples(raw, tolerance=0.05)
    assert rows == []
    assert dropped == 1


def test_file_round_trip(tmp_path):
    raw_path = tmp_path / 'raw.csv'
    out_path = tmp_path / 'matched.csv'
    with open(raw_path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['stamp', 'source', 'x', 'y', 'yaw'])
        writer.writerow(['1.000000', 'pf', '1.0', '2.0', '0.5'])
        writer.writerow(['1.000000', 'odom', '1.1', '2.1', '0.6'])
        writer.writerow(['1.010000', 'ground_truth', '0.9', '1.9', '0.4'])

    assert main([str(raw_path), str(out_path), '--tolerance', '0.05']) == 0

    with open(out_path, newline='', encoding='utf-8') as f:
        lines = list(csv.reader(f))
    assert lines[0] == MATCHED_HEADER
    assert len(lines) == 2
    assert lines[1][0] == '1.000000'
