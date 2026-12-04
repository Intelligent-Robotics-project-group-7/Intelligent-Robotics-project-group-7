"""Compare detectors on the same saved images through the ROS pipeline."""
import argparse
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

TOOLS_ROOT = Path(__file__).resolve().parents[1]
PROJECT_ROOT = Path(os.environ.get('TB4_PROJECT_DIR', TOOLS_ROOT.parent / 'treerobot-CV')).resolve()
sys.path.insert(0, str(PROJECT_ROOT / 'scripts'))
from detection_metrics import match_frame, summarize
from person_models import ROOT, model_catalog, model_spec, get_model_path


def load_dataset(root, source):
    settings = json.loads((root / 'config/person_scenarios.json').read_text())
    samples = []
    for case in settings['cases']:
        rows = json.loads((source / case['id'] / 'frames.json').read_text())
        if len(rows) < settings['sensor_hz'] * settings['case_duration_sim_s'] * .9:
            raise ValueError('Too few source frames: ' + case['id'])
        if case['actors'] and not any(row['ground_truth'] for row in rows):
            raise ValueError('No visible source annotations: ' + case['id'])
        for row in rows:
            path = (root / row['image']).resolve()
            if not path.is_relative_to((root / 'downloads/phase2/dataset').resolve()):
                raise ValueError('Replay image escapes dataset: ' + row['image'])
            if not path.is_file():
                raise FileNotFoundError('Replay image is missing: ' + row['image'])
            samples.append({'case': case['id'], 'stamp_ns': row['stamp_ns'], 'image': row['image'],
                            'ground_truth': row['ground_truth']})
    return settings, samples


def stop_process(process):
    if process is None:
        return
    # Each subprocess owns a new session; never signal other ROS processes.
    for sig, timeout in ((signal.SIGINT, 5), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
        except ProcessLookupError:
            break
        try:
            process.wait(timeout=timeout)
            break
        except subprocess.TimeoutExpired:
            continue


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('models', nargs='*', help='Default: all registered models')
    parser.add_argument('--source', type=Path, default=ROOT / 'evidence/phase2')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=5, help='Wall seconds per RGB/result pair')
    args = parser.parse_args()
    args.source = args.source.resolve()
    model_ids = args.models or list(model_catalog()['models'])
    if len(set(model_ids)) != len(model_ids) or args.timeout <= 0:
        parser.error('Models must be unique and timeout must be positive')
    for model_id in model_ids:
        get_model_path(model_id)
    settings, samples = load_dataset(ROOT, args.source)
    output = args.output.resolve()
    if not output.is_relative_to((TOOLS_ROOT / 'runs').resolve()):
        parser.error('Output must be a new directory under the tools runs/ directory')
    output.mkdir(parents=True, exist_ok=True)
    if any(p.name not in ('console.log', 'image.json') for p in output.iterdir()):
        parser.error('Output directory contains prior results; choose a new directory')

    import cv2
    import numpy as np
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.node import Node
    from sensor_msgs.msg import Image
    from vision_msgs.msg import Detection2DArray

    class Probe(Node):
        def __init__(self):
            super().__init__('person_model_comparison_probe')
            self.publisher = self.create_publisher(Image, '/oakd/rgb/preview/image_raw', 10)
            self.receipts = {}
            self.subscription = self.create_subscription(
                Detection2DArray, '/perception/people/detections2d', self.receive, 10)

        def receive(self, message):
            key = message.header.stamp.sec
            predictions = []
            for item in message.detections:
                if not item.results or item.results[0].hypothesis.class_id != 'person':
                    continue
                box = item.bbox
                cx, cy = box.center.position.x, box.center.position.y
                predictions.append({'box': [cx-box.size_x/2, cy-box.size_y/2,
                                            cx+box.size_x/2, cy+box.size_y/2],
                                    'score': float(item.results[0].hypothesis.score)})
            self.receipts[key] = (time.perf_counter(), predictions)

    images = [cv2.imread(str(ROOT / row['image'])) for row in samples]
    if any(image is None for image in images):
        raise RuntimeError('Source PNG decode failed')
    bridge = CvBridge()
    rclpy.init()
    node = Probe()
    adapter = None
    detector = None
    report = {'source': str(args.source.relative_to(ROOT)),
              'frames_per_model': len(samples), 'models': [],
              'settings': {'score_threshold': .25, 'evaluation_iou': settings['evaluation_iou'],
                           'onnx_threads': 2, 'provider': 'cpu', 'postprocess_iou': .45,
                           'max_detections': 100, 'max_fps': 0, 'warmup_samples': 5,
                           'startup_handshake_max_attempts': 3},
              'timing_scope': 'Sequential RGB publish to standard detection receipt; no rendering; excludes decode and message creation',
              'robot_motion_commands_sent': False, 'tracking_enabled': False,
              'limitations': ['One synthetic human mesh; no physical-camera validation',
                              'No sustained-throughput, identity, depth-localisation or following claim']}
    sequence = 100000

    def replay(image):
        nonlocal sequence
        sequence += 1
        message = bridge.cv2_to_imgmsg(image, encoding='bgr8')
        message.header.frame_id = 'oakd_rgb_camera_optical_frame'
        message.header.stamp.sec = sequence
        began = time.perf_counter()
        node.publisher.publish(message)
        while sequence not in node.receipts and time.perf_counter()-began < args.timeout:
            if detector.poll() is not None or adapter.poll() is not None:
                raise RuntimeError('Detector/adapter exited during replay; inspect logs')
            rclpy.spin_once(node, timeout_sec=.005)
        receipt = node.receipts.pop(sequence, None)
        return (receipt[1], (receipt[0]-began)*1000) if receipt else ([], None)

    try:
        with (output / 'adapter.log').open('w') as adapter_log:
            adapter = subprocess.Popen(['python3', str(ROOT / 'scripts/person_detection_adapter.py')],
                                       stdout=adapter_log, stderr=subprocess.STDOUT, start_new_session=True)
            for model_id in model_ids:
                directory = output / model_id
                directory.mkdir()
                result = {'model': model_id, 'model_file': model_spec(model_id)['file'],
                          'complete': False}
                rows, latencies = [], []
                print('Evaluating ' + model_id, flush=True)
                try:
                    # Refuse to run if another detector shares the input topic/domain.
                    deadline = time.monotonic()+10
                    while node.publisher.get_subscription_count() and time.monotonic() < deadline:
                        rclpy.spin_once(node, timeout_sec=.05)
                    if node.publisher.get_subscription_count():
                        raise RuntimeError('Another detector is subscribed; use an isolated ROS_DOMAIN_ID')
                    with (directory / 'detector.log').open('w') as detector_log:
                        detector = subprocess.Popen(
                            ['bash', str(ROOT / 'scripts/run_person_detector.sh'), model_id,
                             '-p', 'detection.max_fps:=0', '-p', 'detection.n_threads:=2',
                             '-p', 'detection.provider:=cpu', '-p', 'detection.device:=cpu',
                             '-p', 'detection.threshold:=0.25', '-p', 'detection.iou:=0.45',
                             '-p', 'detection.max_det:=100'], stdout=detector_log,
                            stderr=subprocess.STDOUT, start_new_session=True)
                        deadline = time.monotonic()+60
                        while (not node.publisher.get_subscription_count()
                               or not node.count_publishers('/perception/people/detections2d')
                               or not node.count_subscribers('/yolo/oakd/detections')):
                            if detector.poll() is not None or adapter.poll() is not None or time.monotonic() > deadline:
                                raise RuntimeError('Detector/adapter failed to become ready; inspect logs')
                            rclpy.spin_once(node, timeout_sec=.05)
                        # DDS graph discovery can precede end-to-end matching. Establish
                        # an actual round trip before the five warm-up samples; record
                        # startup losses separately and never retry scored frames.
                        startup_timeouts = 0
                        for _ in range(3):
                            if replay(images[0])[1] is not None:
                                break
                            startup_timeouts += 1
                        else:
                            raise RuntimeError('No complete ROS round trip during startup handshake')
                        warmup_timeouts = sum(replay(image)[1] is None for image in images[:5])
                        for index, (sample, image) in enumerate(zip(samples, images)):
                            predictions, latency = replay(image)
                            row = dict(sample, predictions=predictions, prediction_message_received=latency is not None,
                                       roundtrip_ms=latency,
                                       matching=match_frame(sample['ground_truth'], predictions, settings['evaluation_iou']))
                            rows.append(row)
                            if latency is not None:
                                latencies.append(latency)
                            if index % 60 == 0:
                                print(f'{model_id}: {index+1}/{len(samples)} frames', flush=True)
                            if index % 60 in (0, 20, 40, 59):
                                display = image.copy()
                                for item in sample['ground_truth']:
                                    x1,y1,x2,y2 = map(round, item['box'])
                                    cv2.rectangle(display, (x1,y1), (x2,y2), (255,180,0), 1)
                                for item in predictions:
                                    x1,y1,x2,y2 = map(round, item['box'])
                                    cv2.rectangle(display, (x1,y1), (x2,y2), (0,220,0), 1)
                                cv2.imwrite(str(directory / f"{sample['case']}_{index:03d}.png"), display)
                        result.update(overall=summarize(rows),
                                      cases={case['id']: summarize([r for r in rows if r['case'] == case['id']])
                                             for case in settings['cases']},
                                      startup_probe_timeouts=startup_timeouts,
                                      warmup_timeouts=warmup_timeouts,
                                      timeouts=sum(not row['prediction_message_received'] for row in rows),
                                      roundtrip={f'p{p}_ms': float(np.percentile(latencies,p)) for p in (50,95,99)} if latencies else None)
                        result['complete'] = result['timeouts'] == 0 and warmup_timeouts == 0
                except Exception as exc:
                    result['error'] = str(exc)
                    print(f'{model_id} failed: {exc}', flush=True)
                finally:
                    stop_process(detector)
                    detector = None
                log = (directory / 'detector.log').read_text() if (directory / 'detector.log').exists() else ''
                shape = re.search(r"input:.*shape=(\[[^\]]+\])", log)
                result['runtime_input_shape'] = shape.group(1) if shape else None
                (directory / 'frames.json').write_text(json.dumps(rows, indent=2)+'\n')
                (directory / 'summary.json').write_text(json.dumps(result, indent=2)+'\n')
                report['models'].append(result)
                (output / 'comparison.json').write_text(json.dumps(report, indent=2)+'\n')
                print(json.dumps(result), flush=True)
    finally:
        stop_process(detector)
        stop_process(adapter)
        node.destroy_node()
        rclpy.shutdown()
    report['complete'] = all(item['complete'] for item in report['models'])
    (output / 'comparison.json').write_text(json.dumps(report, indent=2)+'\n')
    print('Comparison report: ' + str(output / 'comparison.json'), flush=True)
    return 0 if report['complete'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
