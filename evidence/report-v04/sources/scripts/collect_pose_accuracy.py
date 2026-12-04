"""Measure pose/depth output against independent known-mesh ray intersections."""
import argparse
from collections import OrderedDict
import json
import math
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray
from gz.transport13 import Node as GZNode
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean

sys.path.insert(0, '/workspace/scripts')
from detection_metrics import match_frame, summarize
from pose_accuracy_geometry import CAMERA_ORIGIN, CASES, load_obj, ray_depth, transform


def stamp(message):
    return message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec


def statistics(errors):
    if not errors:
        return {'samples': 0}
    errors = np.asarray(errors)
    return {'samples': len(errors), 'mae_m': float(np.abs(errors).mean()),
            'rmse_m': float(np.sqrt(np.square(errors).mean())), 'bias_m': float(errors.mean()),
            'p95_absolute_m': float(np.percentile(np.abs(errors), 95)),
            'max_absolute_m': float(np.abs(errors).max())}


class Collector(Node):
    def __init__(self):
        super().__init__('pose_accuracy_observer')
        self.bridge, self.transport = CvBridge(), GZNode()
        self.caches = {name: OrderedDict() for name in ('rgb', 'depth', 'labels', 'info', 'boxes', 'ranges')}
        self.subs = []
        for name, topic in [('rgb', '/oakd/rgb/preview/image_raw'), ('depth', '/oakd/rgb/preview/depth'),
                            ('labels', '/evaluation/semantic/labels_map')]:
            self.subs.append(self.create_subscription(Image, topic, lambda m, n=name: self.image(n, m), qos_profile_sensor_data))
        self.subs.append(self.create_subscription(CameraInfo, '/oakd/rgb/preview/camera_info',
                                                  lambda m: self.keep('info', stamp(m), m), qos_profile_sensor_data))
        self.subs.append(self.create_subscription(Detection2DArray, '/perception/people/detections2d',
                                                  lambda m: self.keep('boxes', stamp(m), m), 10))
        self.subs.append(self.create_subscription(String, '/perception/people/distances', self.distances, 10))

    def keep(self, name, key, value):
        self.caches[name][key] = value
        while len(self.caches[name]) > 100:
            self.caches[name].popitem(last=False)

    def image(self, name, msg):
        self.keep(name, stamp(msg), self.bridge.imgmsg_to_cv2(msg, 'bgr8' if name == 'rgb' else 'passthrough'))

    def distances(self, msg):
        data = json.loads(msg.data)
        self.keep('ranges', data['stamp']['sec']*1_000_000_000+data['stamp']['nanosec'], data)

    def move(self, name, x, y, z, yaw=0.):
        pose = Pose()
        pose.name = name
        pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
        pose.orientation.z, pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        ok, response = self.transport.request('/world/pose_accuracy/set_pose', pose, Pose, Boolean, 2000)
        if not ok or not response.data:
            raise RuntimeError('Failed to set synthetic scene pose: ' + name)

    def settle(self, seconds):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            rclpy.spin_once(self, timeout_sec=.05)


def evaluate(node, key, case, vertices, triangles, output, number):
    rgb, depth, labels, info, boxes, ranges = [node.caches[n][key] for n in ('rgb','depth','labels','info','boxes','ranges')]
    if labels.ndim == 3:
        if not (np.array_equal(labels[:,:,0], labels[:,:,1]) and np.array_equal(labels[:,:,0], labels[:,:,2])):
            raise RuntimeError('Expected grayscale semantic labels')
        labels = labels[:,:,0]
    truth = []
    for i in range(len(case['people'])):
        ys, xs = np.where(labels == 11+i)
        if len(xs):
            truth.append({'label': 11+i, 'box': [float(xs.min()),float(ys.min()),float(xs.max()+1),float(ys.max()+1)]})
    predictions = []
    for box in boxes.detections:
        b = box.bbox
        x,y,w,h = b.center.position.x,b.center.position.y,b.size_x,b.size_y
        predictions.append({'box': [x-w/2,y-h/2,x+w/2,y+h/2], 'score': box.results[0].hypothesis.score})
    matching = match_frame(truth, predictions, .5)
    people = {p['detection_index']: p for p in ranges['people']}
    # A heavily occluded person may yield a head-only box with IoU < .5.
    # Keep that detection failure in the box metrics, but independently associate
    # a range using a unique majority of renderer-labelled retained body pixels.
    audit_matches = [dict(m, association='box_iou') for m in matching['matches']]
    used_predictions = {m['prediction'] for m in audit_matches}
    used_truth = {m['ground_truth'] for m in audit_matches}
    for index in sorted(people, key=lambda i: predictions[i]['score'], reverse=True):
        if index in used_predictions:
            continue
        samples = people[index].get('samples', [])
        for truth_index, target in enumerate(truth):
            if truth_index in used_truth:
                continue
            votes = sum(int(labels[p['sample_pixel']['v'],p['sample_pixel']['u']]) == target['label'] for p in samples)
            if votes >= 3 and votes > len(samples)/2:
                audit_matches.append({'prediction':index,'ground_truth':truth_index,'association':'semantic_node_majority'})
                used_truth.add(truth_index)
                break
    audits = []
    display = rgb.copy()
    for match in audit_matches:
        index, label = match['prediction'], truth[match['ground_truth']]['label']
        person = people[index]
        pose = case['people'][label-11]
        mesh = transform(triangles, pose)
        audits.append(audit := {'detection_index': index, 'label': label, 'valid': person['valid'],
                               'association': match['association'],
                               'selected_nodes': person.get('sample_count', 0),
                               'rejected_nodes': person.get('rejected_count', 0), 'node_references': []})
        for sample in person.get('samples', []):
            u,v = sample['sample_pixel']['u'],sample['sample_pixel']['v']
            fx,fy,cx,cy = info.k[0],info.k[4],info.k[2],info.k[5]
            direction = np.array([1., -(u-cx)/fx, -(v-cy)/fy])
            reference_depth = ray_depth(mesh, CAMERA_ORIGIN, direction)
            ref = {'id': sample['id'], 'pixel_on_person': int(labels[v,u]) == label,
                   'reference_depth_m': reference_depth}
            if reference_depth is not None:
                ref.update(reference_range_m=reference_depth*float(np.linalg.norm(direction)),
                           depth_error_m=sample['depth_m']-reference_depth,
                           range_error_m=sample['distance_m']-reference_depth*float(np.linalg.norm(direction)))
            audit['node_references'].append(ref)
            cv2.circle(display, (u,v), 2, (0,255,255) if ref['pixel_on_person'] else (0,0,255), -1)
        refs = audit['node_references']
        if person['valid'] and refs and all(r['reference_depth_m'] is not None for r in refs):
            reference = float(np.mean([r['reference_range_m'] for r in refs]))
            audit.update(reference_mean_range_m=reference, measured_mean_range_m=person['distance_m'],
                         mean_range_error_m=person['distance_m']-reference)
        # This centre is an operational proxy, not the same surface-node quantity.
        centre = transform((vertices.min(axis=0)+vertices.max(axis=0))/2, pose) - CAMERA_ORIGIN
        if person['valid']:
            audit['mesh_bbox_centre_range_m'] = float(np.linalg.norm(centre))
            audit['centre_proxy_range_error_m'] = person['distance_m']-float(np.linalg.norm(centre))
    for person in ranges['people']:
        for p in person.get('rejected_samples', []):
            cv2.drawMarker(display, (p['sample_pixel']['u'], p['sample_pixel']['v']), (0,0,255), cv2.MARKER_TILTED_CROSS, 8, 1)
    filename = f"{case['id']}_{number:02}"
    np.savez_compressed(output / (filename+'.npz'), rgb=rgb, depth=depth, labels=labels, k=np.array(info.k))
    if number == 0:
        cv2.imwrite(str(output / (filename+'.png')), cv2.resize(display, (960,720)))
    return {'stamp_ns': key, 'case': case['id'], 'ground_truth': truth, 'predictions': predictions,
            'matching': matching, 'measurements': ranges, 'audits': audits, 'data': filename+'.npz'}


def report(rows):
    audits = [a for row in rows for a in row['audits']]
    nodes = [p for a in audits if a['valid'] for p in a['node_references']]
    ranges = [a['mean_range_error_m'] for a in audits if 'mean_range_error_m' in a]
    result = summarize(rows)
    valid = sum(a['valid'] for a in audits)
    result.update(valid_associated_people=valid,
                  semantic_node_associations=sum(a['association']=='semantic_node_majority' for a in audits),
                  valid_output_fraction=valid/result['ground_truth_instances'] if result['ground_truth_instances'] else None,
                  fully_geometry_comparable_outputs=len(ranges),
                  selected_nodes=len(nodes), selected_nodes_on_person=sum(p['pixel_on_person'] for p in nodes),
                  selected_node_body_fraction=sum(p['pixel_on_person'] for p in nodes)/len(nodes) if nodes else None,
                  rejected_nodes=sum(a['rejected_nodes'] for a in audits),
                  mean_range_error=statistics(ranges),
                  node_depth_error=statistics([p['depth_error_m'] for p in nodes if 'depth_error_m' in p]),
                  centre_proxy_range_error=statistics([a['centre_proxy_range_error_m'] for a in audits if 'centre_proxy_range_error_m' in a]))
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--model', required=True)
    parser.add_argument('--frames', type=int, default=8)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    vertices, triangles = load_obj('/workspace/downloads/phase2/Scrubs/meshes/scrubs.obj')
    rclpy.init()
    node, rows = Collector(), []
    node.settle(8)
    try:
        for case in CASES:
            for i in range(2):
                x,y,yaw = case['people'][i] if i < len(case['people']) else [30.,3.,0.]
                node.move(f'person_{i+1}', x,y,0.,yaw)
            node.move('occluder', 2. if case.get('occluder') else 30., 0., .55)
            node.settle(2)
            minimum = max(node.caches['rgb'], default=-1)
            processed = set()
            began = time.monotonic()
            while len(processed) < args.frames and time.monotonic()-began < 70:
                rclpy.spin_once(node, timeout_sec=.05)
                common = set.intersection(*(set(cache) for cache in node.caches.values()))
                for key in sorted(common):
                    if key <= minimum or key in processed:
                        continue
                    rows.append(evaluate(node,key,case,vertices,triangles,args.output,len(processed)))
                    processed.add(key)
                    if len(processed) == args.frames:
                        break
            (args.output / 'frames.json').write_text(json.dumps(rows, indent=2)+'\n')
            if len(processed) != args.frames:
                raise RuntimeError(f"Incomplete case {case['id']}: {len(processed)} frames; caches: " + str({n:len(c) for n,c in node.caches.items()}))
            print(json.dumps({'case':case['id'], **report([r for r in rows if r['case']==case['id']])}), flush=True)
        result = {'model': args.model, 'complete': True, 'scene_configurations': CASES,
                  'camera_world_position_m': CAMERA_ORIGIN.tolist(),
                  'reference': 'Independent ray/triangle intersection with known visual OBJ; no depth pixels used to construct reference',
                  'ranging_association': 'Box IoU >= .5 or unique majority of at least 3 retained pixels with independent person semantic label; box detection metrics retain IoU failures',
                  'limitation': 'Six static synthetic configurations, repeated frames; selected-pixel geometric accuracy is not anatomical keypoint accuracy or physical-camera accuracy',
                  'overall': report(rows),
                  'cases': {case['id']:report([r for r in rows if r['case']==case['id']]) for case in CASES}}
        (args.output / 'accuracy.json').write_text(json.dumps(result, indent=2)+'\n')
        print(json.dumps({'model': args.model, 'complete': True, 'overall': result['overall']}), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
