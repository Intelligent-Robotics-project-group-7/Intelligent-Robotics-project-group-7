"""Verify the shared run conditions and collect the measured wall-clock rates."""

import hashlib
import json
from pathlib import Path


HERE = Path(__file__).resolve().parent
CAPTURE = HERE.parent / 'main_dual_oakd_person_20261204' / 'frames.jsonl'


def main():
    runs = []
    sequences = set()
    containers = set()
    for cap in (1, 3, 5):
        for mode in ('depth', 'mlp'):
            label = f'{mode}-{cap}'
            file = HERE / 'fps-sweep' / f'{label}.json'
            measurement = json.loads(file.read_text(encoding='utf-8'))
            assert (measurement['mode'], measurement['detector_cap_fps']) == (mode, cap)
            assert measurement['scoring_wall_seconds'] == 12.
            assert measurement['simulation_clock_seconds_per_wall_second'] == .4
            assert measurement['unique_source_frames'] == 12
            assert measurement['actual_published_frames'] == measurement['requested_input_slots'] == 144
            frames = measurement.pop('frames')
            assert len({frame['stamp_ns'] for frame in frames}) == 144
            sequences.add(tuple(frame['source_id'] for frame in frames))
            receipt = (file.parent / f'{label}.container.txt').read_text(encoding='utf-8').split()
            assert receipt[:2] == ['2000000000', '2147483648']
            containers.add(receipt[2])
            runs.append({**measurement, 'frame_log': f'fps-sweep/{label}.json'})
    assert len(sequences) == 1 and len(containers) == 1

    result = {
        'input': {'source': 'main_dual_oakd_person_20261204', 'camera': 'stock OAK-D',
                  'size_px': [320, 240], 'fresh_capture_frames': 12, 'input_fps_wall': 12,
                  'input_sequence': list(next(iter(sequences)))[:12], 'sequence_repetitions': 12,
                  'capture_manifest_sha256': hashlib.sha256(CAPTURE.read_bytes()).hexdigest()},
        'runtime': {'launch': 'ros2 launch group7_bringup vision.launch.py', 'ros_domain_id': 77,
                    'container_cpus': 2, 'inference_threads': 2, 'container_memory_bytes': 2147483648,
                    'docker_image_id': next(iter(containers)), 'seconds_per_run': 12,
                    'output_tail_drain_seconds': 1.5, 'simulated_clock_ratio': .4},
        'rates': 'Unique ROS stamps published and received during the timed interval, divided by wall seconds.',
        'coverage': 'Includes outputs received during the 1.5-second drain for input stamps published during the interval.',
        'runs': runs,
    }
    (HERE / 'summary.json').write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    for run in runs:
        print(run['mode'], run['detector_cap_fps'], run['detector_fps_wall'],
              run['valid_estimate_fps_wall'], run['base_xy_track_fps_wall'], run['detector_frames_including_drain'])


if __name__ == '__main__':
    main()
