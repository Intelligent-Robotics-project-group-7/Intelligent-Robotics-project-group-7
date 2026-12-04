"""Pair original centre ranging and pose ranging on a frozen unoccluded dataset."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image
from yolo_msgs.msg import DetectionArray

sys.path.insert(0, '/workspace/scripts')
from detection_metrics import match_frame, summarize
from keypoint_distance import measure_keypoints
from person_models import get_model_path
from compare_legacy_center import load_center
from compare_person_models import stop_process


def distribution(values, unit='m'):
    if not values:
        return {'samples':0}
    values = np.asarray(values)
    return {'samples':len(values),'mae_'+unit:float(np.abs(values).mean()),
            'rmse_'+unit:float(np.sqrt(np.square(values).mean())), 'bias_'+unit:float(values.mean()),
            'p95_absolute_'+unit:float(np.percentile(np.abs(values),95)), 'max_absolute_'+unit:float(np.abs(values).max())}


def method_report(rows, name):
    result = summarize(rows)
    measured = [row['estimates'][name] for row in rows if row['estimates'][name]['valid']]
    result.update(valid_distance_outputs=len(measured), valid_distance_fraction=len(measured)/len(rows),
                  invalid_or_missing=len(rows)-len(measured),
                  range_error=distribution([m['range_error_m'] for m in measured]),
                  position_error=distribution([m['position_error_m'] for m in measured]),
                  bearing_error_deg=distribution([m['bearing_error_deg'] for m in measured], 'deg'),
                  absolute_error_within_5cm=sum(abs(m['range_error_m']) <= .05 for m in measured),
                  absolute_error_over_10cm=sum(abs(m['range_error_m']) > .10 for m in measured))
    return result


def paired_report(rows):
    paired = [r for r in rows if r['estimates']['center']['valid'] and r['estimates']['pose']['valid']]
    old = distribution([r['estimates']['center']['range_error_m'] for r in paired])
    new = distribution([r['estimates']['pose']['range_error_m'] for r in paired])
    return {'paired_valid_configurations':len(paired),'center':old,'pose':new,
            'mae_reduction_fraction':1-new['mae_m']/old['mae_m'] if paired and old['mae_m'] else None,
            'pose_better_by_over_1mm':sum(abs(r['estimates']['center']['range_error_m'])-abs(r['estimates']['pose']['range_error_m']) > .001 for r in paired),
            'center_better_by_over_1mm':sum(abs(r['estimates']['pose']['range_error_m'])-abs(r['estimates']['center']['range_error_m']) > .001 for r in paired)}


class Probe(Node):
    def __init__(self):
        super().__init__('unoccluded_pair_replay')
        self.publisher = self.create_publisher(Image,'/oakd/rgb/preview/image_raw',10)
        self.receipts = {}
        self.subscriber = self.create_subscription(DetectionArray,'/yolo/oakd/detections',self.receive,10)
        self.bridge = CvBridge()
        self.sequence = 1000000

    def receive(self,message):
        items = []
        for item in message.detections:
            if item.class_id != 0 or item.class_name != 'person' or item.score < .25:
                continue
            b = item.bbox
            cx,cy,w,h = b.center.position.x,b.center.position.y,b.size.x,b.size.y
            if not all(math.isfinite(v) for v in (cx,cy,w,h,item.score)) or w <= 0 or h <= 0:
                continue
            items.append({'box':[cx-w/2,cy-h/2,cx+w/2,cy+h/2],'center':[cx,cy],'score':item.score,
                          'nodes':[(p.id,p.point.x,p.point.y,p.score) for p in item.keypoints.data]})
        self.receipts[message.header.stamp.sec] = (items,time.perf_counter())

    def replay(self,image,process,timeout=20):
        self.sequence += 1
        message = self.bridge.cv2_to_imgmsg(image,'bgr8')
        message.header.stamp.sec = self.sequence
        message.header.frame_id = 'accuracy_camera_optical_frame'
        began = time.perf_counter()
        self.publisher.publish(message)
        while self.sequence not in self.receipts and time.perf_counter()-began < timeout:
            if process.poll() is not None:
                raise RuntimeError('Detector stopped during replay')
            rclpy.spin_once(self,timeout_sec=.005)
        receipt = self.receipts.pop(self.sequence,None)
        if receipt is None:
            return [],None
        return receipt[0], (receipt[1]-began)*1000


def estimate(previous, row, depth, labels, k, center_function, mode):
    if previous is None:
        return {'valid':False,'reason':'no_person_match_at_iou_0.5'}
    try:
        if mode == 'center':
            value = center_function(depth,*previous['center'],k)
            value['valid'] = True
        else:
            value = measure_keypoints(depth,previous['nodes'],k)
        if not value['valid']:
            return value
        reference = row['reference_distance_m']
        vector = np.array([value['position_m'][axis] for axis in ('x','y','z')])
        target = np.array(row['reference_position_camera_flu_m'])
        value.update(range_error_m=value['distance_m']-reference,
                     position_error_m=float(np.linalg.norm(vector-target)),
                     bearing_error_deg=math.degrees(math.atan2(math.sin(value['turn_yaw_rad']-row['reference_yaw_rad']),
                                                             math.cos(value['turn_yaw_rad']-row['reference_yaw_rad']))))
        pixels = value.get('samples',[value])
        value['sampled_body_pixels'] = sum(labels[p['sample_pixel']['v'],p['sample_pixel']['u']] == 11 for p in pixels)
        value['sampled_pixels'] = len(pixels)
        value['sampled_body_pixels'] = int(value['sampled_body_pixels'])
        return value
    except ValueError as exc:
        return {'valid':False,'reason':str(exc)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    output = args.output
    dataset = json.loads((output/'dataset.json').read_text())
    if not dataset['complete'] or len(dataset['frames']) != 48:
        raise RuntimeError('Incomplete dataset')
    center, source_hash, old_ast = load_center(output/'legacy_person_distance.py')
    _, _, current_ast = load_center(Path('/workspace/scripts/person_distance.py'))
    rclpy.init()
    node = Probe()
    models = {}
    try:
        for model in ('yolo26m','yolo26x-pose'):
            records, process = [], None
            model_path = get_model_path(model)
            model_sha = hashlib.sha256(model_path.read_bytes()).hexdigest()
            with (output/(model+'_detector.log')).open('w') as log:
                try:
                    process = subprocess.Popen(['bash','/workspace/scripts/run_person_detector.sh',model,
                                                '-p','detection.max_fps:=0'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                    deadline = time.monotonic()+30
                    while node.publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
                        rclpy.spin_once(node,timeout_sec=.05)
                    if node.publisher.get_subscription_count() == 0:
                        raise RuntimeError('No detector RGB subscription')
                    first = np.load(output/dataset['frames'][0]['data'])['rgb']
                    for attempt in range(3):
                        _, latency = node.replay(first,process,timeout=5)
                        if latency is not None:
                            break
                    else:
                        raise RuntimeError('Detector readiness handshake failed')
                    # Five additional warm-up inputs, excluded from accuracy and timing.
                    for _ in range(5):
                        _, latency = node.replay(first,process)
                        if latency is None:
                            raise RuntimeError('Warm-up timeout')
                    for index,row in enumerate(dataset['frames']):
                        path = output/row['data']
                        if hashlib.sha256(path.read_bytes()).hexdigest() != row['data_sha256']:
                            raise RuntimeError('Dataset file changed: '+row['data'])
                        with np.load(path) as arrays:
                            rgb,depth,labels,k = [arrays[n] for n in ('rgb','depth','labels','k')]
                            predictions,latency = node.replay(rgb,process)
                            matching = match_frame(row['ground_truth'],predictions,.5)
                            match = matching['matches'][0]['prediction'] if matching['matches'] else None
                            previous = predictions[match] if match is not None else None
                            estimates = {'center':estimate(previous,row,depth,labels,k,center,'center')}
                            if model.endswith('-pose'):
                                estimates['pose'] = estimate(previous,row,depth,labels,k,center,'pose')
                            record = dict(row,predictions=predictions,matching=matching,estimates=estimates,
                                          replay_returned=latency is not None,roundtrip_ms=latency)
                            records.append(record)
                        (output/(model+'_frames.json')).write_text(json.dumps(records,indent=2)+'\n')
                        if (index+1) % 12 == 0:
                            print(json.dumps({'model':model,'evaluated':index+1,'expected':48}),flush=True)
                finally:
                    stop_process(process)
            models[model] = {'onnx_sha256':model_sha,'center':method_report(records,'center'),
                             'replay_timeouts':sum(not r['replay_returned'] for r in records),
                             'roundtrip_p50_ms':float(np.median([r['roundtrip_ms'] for r in records if r['roundtrip_ms'] is not None])),
                             'records':records}
            if model.endswith('-pose'):
                models[model]['pose'] = method_report(records,'pose')
                models[model]['same_boxes_paired'] = paired_report(records)
                models[model]['by_distance'] = {str(distance):paired_report([r for r in records if r['distance_setting_m']==distance]) for distance in (2.5,3.5,4.5,5.5)}
                models[model]['by_view'] = {view:paired_report([r for r in records if r['view']==view]) for view in ('front','left_side','back','right_side')}
            print(json.dumps({'model':model,**{k:v for k,v in models[model].items() if k!='records'}},indent=2),flush=True)
        old_records,new_records = models['yolo26m']['records'],models['yolo26x-pose']['records']
        paired_full = []
        for old,new in zip(old_records,new_records):
            if old['id'] != new['id'] or old['data_sha256'] != new['data_sha256']:
                raise RuntimeError('Full-pipeline inputs differ')
            paired_full.append(dict(new,estimates={'center':old['estimates']['center'],'pose':new['estimates']['pose']}))
        result = {'complete':True,'configurations':48,'external_occlusion':False,'dataset_protocol':dataset['protocol'],
                  'legacy_source_sha256':source_hash,'legacy_center_function_unchanged':old_ast==current_ast,
                  'reference':dataset['reference'],
                  'settings':{'person_confidence':.25,'node_confidence':.7,'minimum_nodes':3,'outlier_floor_m':.5,
                              'outlier_mad_scale':3.,'matching_iou':.5,'provider':'CPU','onnx_threads':2,
                              'one_image_in_flight':True,'warmup_frames_per_model':5},
                  'models':{name:{k:v for k,v in model.items() if k!='records'} for name,model in models.items()},
                  'full_pipeline_paired':paired_report(paired_full),
                  'limitations':[dataset['limitations'],
                      'Error distributions are conditional on valid outputs; counts of misses, invalid measurements and false positives are reported separately.',
                      'Same-box comparison isolates ranging. Full-pipeline comparison also changes YOLO26m to YOLO26x-pose.',
                      'Sequential replay roundtrip excludes rendering and acquisition; it is not live following FPS.',
                      'No tuning of confidence or outlier thresholds on this dataset. Centre-proxy target differs from mean node-surface range.']}
        (output/'comparison.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps({'comparison_complete':True,'configurations':48,'output':str(output/'comparison.json')}),flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
