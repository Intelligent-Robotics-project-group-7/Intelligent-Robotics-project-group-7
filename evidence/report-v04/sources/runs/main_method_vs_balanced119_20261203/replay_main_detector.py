"""Replay the main YOLO26n inference and person adapter on archived native RGB."""

import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path
import re
import time

import cv2
import numpy as np
import onnxruntime as ort


HERE = Path(__file__).resolve().parent
WORKSPACE = HERE.parents[2]
MAIN = WORKSPACE / 'treerobot-main-2026-12-03'
CONFIG = MAIN / 'src/robot-CV/config'
MODEL = WORKSPACE / 'treerobot-CV/downloads/phase2/models/yolo26n.onnx'
INPUT = HERE.parent / 'main_oakd_119_balanced360_640_20261203/training_seed44/balanced119_test_predictions.csv'
PIN = HERE / 'yolo_ros_main_pin.tar.gz'
TARGET = HERE / 'main_detections.jsonl'
PERSON = np.int64(0)


def digest(path):
    with path.open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def verified_config():
    lock = json.loads((CONFIG / 'phase2_assets.lock.json').read_text(encoding='utf-8'))
    assets = {item['path']: item for item in lock['files']}
    model_spec = assets['downloads/phase2/models/yolo26n.onnx']
    pin_spec = assets['downloads/phase2/source/yolo_ros.tar.gz']
    registry = json.loads((CONFIG / 'person_models.json').read_text(encoding='utf-8'))
    yaml_path = CONFIG / 'person_detection.yaml'
    params = yaml_path.read_text(encoding='utf-8')
    assert digest(MODEL) == model_spec['sha256'] == registry['models']['yolo26n']['sha256']
    assert digest(PIN) == pin_spec['sha256'] and registry['default_model'] == 'yolo26n'
    assert '    plugins: ["detection"]' in params and '      rgb_topic: /oakd/rgb/preview/image_raw' in params
    detection_block = params.split('\n    detection:\n', maxsplit=1)[1]
    detection = dict(provider='cpu', device='cpu', n_threads=2, threshold=.25, iou=.45, max_det=100)
    for field, expected in detection.items():
        value, = re.findall(fr'^      {field}: (\S+)[ \t]*$', detection_block, flags=re.M)
        assert type(expected)(value) == expected, f'Unexpected detector {field}: {value}'
    adapter = MAIN / 'src/robot-CV/scripts/person_detection_adapter.py'
    assert "declare_parameter('minimum_score', .25)" in adapter.read_text(encoding='utf-8')
    return detection, {'detector_sha256': model_spec['sha256'], 'onnx_model': str(MODEL),
                       'yolo_ros_source': pin_spec, 'main_adapter_sha256': digest(adapter),
                       'detector_config_sha256': digest(yaml_path),
                       'archived_frame_index_sha256': digest(INPUT)}


def session(provider):
    settings = ort.SessionOptions()
    settings.intra_op_num_threads = 2
    settings.inter_op_num_threads = 1
    settings.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
    if provider == 'DmlExecutionProvider':
        settings.enable_mem_pattern = False
        providers = [(provider, {'device_id': 0}), 'CPUExecutionProvider']
    else:
        providers = [provider]
    engine = ort.InferenceSession(str(MODEL), sess_options=settings, providers=providers)
    assert engine.get_providers()[0] == provider
    assert [(item.name, item.shape) for item in engine.get_inputs()] == [('images', [1, 3, 480, 640])]
    assert [(item.name, item.shape) for item in engine.get_outputs()] == [('output0', [1, 84, 6300])]
    meta = engine.get_modelmeta().custom_metadata_map
    assert meta['end2end'] == 'False' and meta['task'] == 'detect' and "0: 'person'" in meta['names']
    return engine


def tensor(path):
    image = cv2.imread(str(path), cv2.IMREAD_COLOR)
    if image is None or image.shape != (480, 640, 3):
        raise ValueError(f'Expected native 640×480 RGB: {path}')
    # The pinned model takes 640×480 exactly. The pinned ROS resize is an identity here.
    return cv2.dnn.blobFromImage(image, scalefactor=1. / 255., swapRB=True)


def decode(output, config):
    values = output[0].T
    classes = np.argmax(values[:, 4:], axis=1)
    scores = np.take_along_axis(values[:, 4:], classes[:, None], axis=1).ravel()
    order = np.flatnonzero(scores >= np.float32(config['threshold']))
    order = order[np.argsort(-scores[order], kind='stable')]
    boxes = values[order, :4]
    centre, half = boxes[:, :2], boxes[:, 2:] / np.float32(2)
    size = np.array([640, 480], dtype=np.float32)
    lo, hi = np.clip(centre - half, 0., size), np.clip(centre + half, 0., size)
    area = np.maximum(hi - lo, 0.).prod(axis=1)
    available, result = np.ones(len(order), dtype=bool), []
    kept = 0
    for i, anchor in enumerate(order):
        if not available[i]:
            continue
        group = classes[anchor]
        if group == PERSON and np.isfinite([*lo[i], *hi[i], scores[anchor]]).all() and (hi[i] > lo[i]).all():
            result.append({'box_xyxy': [*lo[i].tolist(), *hi[i].tolist()], 'score': float(scores[anchor])})
        kept += 1
        if kept >= config['max_det']:
            break
        candidates = np.flatnonzero(available[i + 1:] & (classes[order[i + 1:]] == group)) + i + 1
        inter = np.maximum(np.minimum(hi[i], hi[candidates]) - np.maximum(lo[i], lo[candidates]), 0.).prod(axis=1)
        union = area[i] + area[candidates] - inter
        overlap = np.divide(inter, union, out=np.zeros_like(inter), where=union > 0)
        available[candidates[overlap > np.float32(config['iou'])]] = False
    return result


def predict(engine, observation, config):
    return decode(engine.run(['output0'], {'images': observation})[0], config)


def provider_check(rows, gpu, cpu, config):
    samples = np.linspace(0, len(rows) - 1, 32, dtype=int)
    max_error = np.zeros(2)
    for i in samples:
        sample = tensor(rows[i]['rgb_640_path'])
        a, b = predict(gpu, sample, config), predict(cpu, sample, config)
        if len(a) != len(b):
            raise ValueError(f'CPU and DML returned different person counts for {rows[i]["episode_id"]}')
        for aa, bb in zip(a, b, strict=True):
            max_error = np.maximum(max_error, [max(abs(x - y) for x, y in zip(aa['box_xyxy'], bb['box_xyxy'], strict=True)),
                                               abs(aa['score'] - bb['score'])])
    if max_error[0] > .05 or max_error[1] > .0005:
        raise ValueError(f'CPU/DML parity tolerance exceeded: {max_error}')
    return {'samples': len(samples), 'maximum_box_coordinate_difference_px': max_error[0].item(),
            'maximum_score_difference': max_error[1].item()}


def run(accelerate):
    config, audit = verified_config()
    with INPUT.open(newline='', encoding='utf-8-sig') as stream:
        rows = list(csv.DictReader(stream))
    ids = {(row['dataset'], row['episode_id']) for row in rows}
    assert len(ids) == len(rows) == 3024
    assert Counter(row['dataset'] for row in rows) == {'original_144': 144, 'expanded_2880': 2880}
    assert len({row['rgb_640_path'] for row in rows}) == len(rows)
    cpu = session('CPUExecutionProvider')
    engine = cpu
    if accelerate:
        engine = session('DmlExecutionProvider')
        audit['cpu_dml_parity'] = provider_check(rows, engine, cpu, config)
        print('Provider check', audit['cpu_dml_parity'], flush=True)
    counts = Counter()
    start = time.perf_counter()
    pending = TARGET.with_suffix('.pending.jsonl')
    with pending.open('w', encoding='utf-8') as stream:
        for j, row in enumerate(rows, 1):
            detections = predict(engine, tensor(row['rgb_640_path']), config)
            counts[(row['dataset'], len(detections))] += 1
            observation = dict(dataset=row['dataset'], episode_id=row['episode_id'],
                               timestamp_ns=int(row['timestamp_ns']), detections=detections)
            stream.write(json.dumps(observation, allow_nan=False, separators=(',', ':')) + '\n')
            if j == 144 or j % 300 == 0:
                stream.flush()
                print(j, 'of', len(rows), f'{j / (time.perf_counter() - start):.1f} frames/s', flush=True)
    pending.replace(TARGET)
    audit.update(detector_config=config, onnxruntime=ort.__version__, providers=engine.get_providers(),
                 observations=len(rows), image_size=[640, 480], file_sha256=digest(TARGET),
                 elapsed_sec=time.perf_counter() - start, detections_by_dataset={
                     label: {str(n): value for (ds, n), value in counts.items() if ds == label}
                     for label in ('original_144', 'expanded_2880')})
    report = HERE / 'main_detector_replay_audit.json'
    report.write_text(json.dumps(audit, indent=2, allow_nan=False) + '\n', encoding='utf-8')
    print(audit['detections_by_dataset'], report, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dml', action='store_true', help='Use DirectML after a CPU parity check.')
    run(parser.parse_args().dml)
