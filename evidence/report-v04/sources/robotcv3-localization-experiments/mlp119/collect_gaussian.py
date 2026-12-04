"""Collect, transfer and verify the fixed 20,160-scene Gazebo experiment."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import re
import subprocess
import sys
import threading
import time
import uuid

import numpy as np

from prepare import ROOT, prepare, read_jsonl

SEED = 20261203
EDGE_SEED = 20261204
NEAR_SEED = 20261209
ROWS_PER_SHARD = 360
SHARDS = 56
MODEL = ROOT.parent.parent / 'treerobot-CV/downloads/phase2/models/yolo26x-pose.onnx'
HOST = 'billy@192.168.84.128'
REMOTE = '/home/billy/projects/treerobot-CVothers/robotcv3-localization-experiments'
NEAR_TMP = '/dev/shm/robotcv3-near-capture'
TRANSFER = ['-o', 'BatchMode=yes', '-o', 'ConnectTimeout=10']
POSTPROCESS = threading.Semaphore(2)


def transfer(run, log, near=False):
    source = f'{NEAR_TMP}/captures' if near else f'{REMOTE}/runs'
    subprocess.run(['scp', '-qr', *TRANSFER, f'{HOST}:{source}/{run}', str(ROOT / 'runs')],
                   stdout=log, stderr=log, check=True)


def remote_shard(index, direct, log, edge=False, near=False, spatial=False):
    distribution, seed = ('near', NEAR_SEED) if near else ('edge', EDGE_SEED) if edge else ('gaussian', SEED)
    if spatial:
        distribution='spatial'
    attempt = f'{distribution}-{index:03d}-{uuid.uuid4().hex[:10]}'
    state = f'{NEAR_TMP}/state/{attempt}' if near else f'{REMOTE}/runs/.capture-state/{attempt}'
    source = '--input-plan /experiment/mlp119/spatial_balance_v1/plan.jsonl' if spatial else f'--degree-{distribution}'
    args = (f'continuous --seed {seed} --start {index * ROWS_PER_SHARD} --limit {ROWS_PER_SHARD} '
            f'{source}' + (' --direct-gazebo' if direct else ''))
    # The guest capture and its exit marker survive an SSH connection loss.
    launcher = f'{NEAR_TMP}/run_near_tmpfs.sh {REMOTE}' if near else 'run_gazebo.sh'
    launch = (f'mkdir -p {state} && cd {REMOTE} || exit 1; '
              f'nohup bash -c \'CV3_POSE_MODEL=yolo26x-pose timeout 35m bash {launcher} {args}; '
              f'printf "%s\\n" "$?" > {state}/exit\' '
              f'</dev/null >{state}/capture.log 2>&1 & exit 0')
    subprocess.run(['ssh', '-n', *TRANSFER, HOST, launch], text=True, stdout=log,
                   stderr=log, check=True, timeout=30)
    probe = f'if [ -f {state}/exit ]; then cat {state}/exit; tail -40 {state}/capture.log; fi'
    end = time.monotonic() + 37 * 60
    while time.monotonic() < end:
        time.sleep(7)
        check = subprocess.run(['ssh', '-n', *TRANSFER, HOST, probe], text=True, capture_output=True,
                               timeout=30)
        if check.returncode != 0 or not check.stdout:
            continue
        exit_code, _, tail = check.stdout.partition('\n')
        log.write(tail)
        if exit_code.strip() != '0':
            raise RuntimeError(f'Guest capture reported status {exit_code.strip()}')
        locator = f'head -1 {state}/capture.log'
        path = subprocess.check_output(['ssh', '-n', *TRANSFER, HOST, locator], timeout=30, text=True).strip()
        run = path.rsplit('/', 1)[-1]
        if not re.fullmatch(r'lucas_[0-9]{8}T[0-9]{6}Z_[A-Za-z0-9]{6}', run):
            raise ValueError(f'Guest did not report a valid output directory: {path}')
        return run
    raise RuntimeError(f'No guest exit marker for {attempt}')


def check_batch(index, output, run, edge=False):
    source = ROOT / 'runs' / run / 'continuous'
    rows = read_jsonl(source / 'observations.jsonl')
    ids = {r['episode_id'] for r in rows}
    label, seed = ('edge', EDGE_SEED) if edge else ('gaussian', SEED)
    expected = {f'{label}-degree-{seed}-{i:07d}'
                for i in range(index * ROWS_PER_SHARD, (index + 1) * ROWS_PER_SHARD)}
    if len(rows) != ROWS_PER_SHARD or ids != expected or {r['body_yaw_deg'] for r in rows} != set(range(360)):
        raise ValueError(f'{run} is incomplete or has mismatched planned scene IDs')
    if edge and (sum(r['bearing_deg'] < 0 for r in rows) != 180 or
                 not all(r['split'] == 'train' and r['distance_m'] >= 3.7 and abs(r['bearing_deg']) >= 24
                         for r in rows)):
        raise ValueError(f'{run} is outside the intended balanced far-edge training population')
    stats = json.loads((source.parent / 'training_summary.json').read_text())
    if stats['geometry_qc_rejected'] or stats['captured'] != ROWS_PER_SHARD:
        raise ValueError(f'{run} contains geometry or capture errors')
    marker = output / f'{index:03d}.json'
    marker.with_suffix('.tmp').write_text(json.dumps(dict(batch=index, run=run, **stats), indent=2))
    marker.with_suffix('.tmp').replace(marker)
    return source


def capture(index, output, edge=False):
    marker = output / f'{index:03d}.json'
    if marker.is_file():
        return check_batch(index, output, json.loads(marker.read_text())['run'], edge)
    for attempt in range(1, 4):
        attempt_log = output / f'{index:03d}.attempt{attempt}.log'
        try:
            with attempt_log.open('w', encoding='utf-8', buffering=1) as log:
                run = remote_shard(index, attempt == 1, log, edge)
                print(f'Batch {index:03d}: {run}, capture complete', flush=True)
                with POSTPROCESS:
                    transfer(run, log)
                    infer = [sys.executable]
                    flags = []
                    gpu = output / 'dml_device.txt'
                    if gpu.is_file():
                        infer = [str(ROOT / '.venv-pose-gpu/Scripts/python.exe')]
                        flags = ['--dml-device', gpu.read_text(encoding='utf-8-sig').strip()]
                    inference = subprocess.run([*infer, str(ROOT / 'infer_training_frames.py'),
                                                str(ROOT / 'runs' / run), str(MODEL), *flags],
                                               stdout=log, stderr=log)
                    if inference.returncode != 0 and not flags:
                        inference.check_returncode()
                    elif inference.returncode != 0:
                        subprocess.run([sys.executable, str(ROOT / 'infer_training_frames.py'),
                                        str(ROOT / 'runs' / run), str(MODEL)],
                                       stdout=log, stderr=log, check=True)
                    subprocess.run([sys.executable, str(ROOT / 'package_continuous.py'),
                                    str(ROOT / 'runs' / run)], stdout=log, stderr=log, check=True)
                result = check_batch(index, output, run, edge)
                print(f'Batch {index:03d}: 360 yaw angles verified and copied', flush=True)
                return result
        except (OSError, RuntimeError, subprocess.SubprocessError, ValueError) as error:
            print(f'Batch {index:03d} attempt {attempt}: {error}', flush=True)
    raise RuntimeError(f'Batch {index:03d} failed verification on three attempts')


def collect(output, first_log, workers):
    first_line = first_log.read_text(encoding='utf-8').splitlines()[0]
    first = first_line.rsplit('/', 1)[-1]
    initial = ROOT / 'runs' / first / 'training_summary.json'
    if initial.is_file():
        check_batch(0, output, first)
    with ThreadPoolExecutor(max_workers=workers) as pool:
        submitted = {index: pool.submit(capture, index, output) for index in range(SHARDS)}
        sources = [submitted[index].result() for index in range(SHARDS)]
    dataset = output / 'dataset119_gaussian.npz'
    prepare(sources, dataset)
    combined_plan = [row for source in sources for row in read_jsonl(source / 'plan.jsonl')]
    expected_plan = read_jsonl(output / 'plan.jsonl')
    for row, expected in zip(combined_plan, expected_plan, strict=True):
        if row['episode_id'] != expected['episode_id'] or not np.allclose(
                row['person_pose_world'], expected['person_pose_world'], atol=1e-10, rtol=0):
            raise ValueError(f"Captured batch no longer matches the Gaussian plan for {row['episode_id']}")
    angles = np.array([r['body_yaw_deg'] for r in combined_plan], dtype=int)
    with np.load(dataset, allow_pickle=False) as data:
        assert data['features'].shape == (SHARDS * ROWS_PER_SHARD, 119)
        assert np.array_equal(np.bincount(angles, minlength=360), np.full(360, SHARDS))
        summary = dict(rows=len(angles), rows_per_degree=SHARDS,
                       matched=int(data['matched'].sum()), pose_usable=int(data['usable'].sum()),
                       shards=[source.parent.name for source in sources])
    (output / 'summary.json').write_text(json.dumps(summary, indent=2), encoding='utf-8')
    print(summary, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--workers', type=int, default=3)
    parser.add_argument('--shards', type=int, nargs='+',
                        help='Capture only the given batch indices and write their local manifests')
    parser.add_argument('--edge', action='store_true', help='Capture balanced far-edge batches listed by --shards')
    args = parser.parse_args()
    if args.workers <= 0:
        parser.error('workers must be positive')
    if args.edge and not args.shards:
        parser.error('--edge requires an explicit list of --shards')
    if args.shards:
        if any(index < 0 or index >= SHARDS for index in args.shards):
            parser.error('batch indices must be 0 through 55')
        with ThreadPoolExecutor(max_workers=args.workers) as pool:
            list(pool.map(lambda index: capture(index, args.output, args.edge), dict.fromkeys(args.shards)))
    else:
        collect(args.output, args.output / 'first.log', args.workers)
