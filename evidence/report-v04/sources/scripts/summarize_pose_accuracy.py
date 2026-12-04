"""Compare filters and stress-test recorded live depth samples without rerunning ROS."""
import argparse
from collections import Counter
import json
import math
import os
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(os.environ.get('TB4_PROJECT_DIR', Path(__file__).resolve().parents[2] / 'treerobot-CV')) / 'scripts'))
from keypoint_distance import measure_keypoints


def stats(errors):
    if not errors:
        return {'samples': 0}
    errors = np.array(errors)
    return {'samples': len(errors), 'mae_m': float(np.abs(errors).mean()),
            'max_absolute_m': float(np.abs(errors).max()), 'bias_m': float(errors.mean())}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    rows = json.loads((args.run / 'frames.json').read_text())
    groups = {name: [] for name in ('box_center', 'keypoints_without_outlier_filter', 'keypoints_with_outlier_filter')}
    candidates = body_candidates = rejected = rejected_body = 0
    injected, removed, invalid = 0, 0, 0
    filtered_errors, unfiltered_errors = [], []
    for row in rows:
        data = np.load(args.run / row['data'])
        depth, labels, k = data['depth'], data['labels'], data['k']
        if labels.ndim == 3:
            labels = labels[:,:,0]
        for audit in row['audits']:
            person = row['measurements']['people'][audit['detection_index']]
            all_nodes = person.get('samples', [])+person.get('rejected_samples', [])
            for sample in all_nodes:
                pixel = sample['sample_pixel']
                candidates += 1
                body_candidates += int(labels[pixel['v'],pixel['u']]) == audit['label']
            for sample in person.get('rejected_samples', []):
                pixel = sample['sample_pixel']
                rejected += 1
                rejected_body += int(labels[pixel['v'],pixel['u']]) == audit['label']
            if not person['valid']:
                continue
            reference = audit['mesh_bbox_centre_range_m']
            groups['keypoints_with_outlier_filter'].append(person['distance_m']-reference)
            groups['keypoints_without_outlier_filter'].append(np.mean([p['distance_m'] for p in all_nodes])-reference)
            u,v = person['center_px']['u'], person['center_px']['v']
            pu,pv = min(depth.shape[1]-1,int(u+.5)),min(depth.shape[0]-1,int(v+.5))
            value = float(depth[pv,pu])
            if math.isfinite(value) and value > 0:
                centre_range = value*math.sqrt(1+((u-k[2])/k[0])**2+((v-k[5])/k[4])**2)
                groups['box_center'].append(centre_range-reference)
            # Corrupt one unique, originally retained pixel; compare to the unchanged remaining nodes.
            samples = person['samples']
            counts = Counter((p['sample_pixel']['u'],p['sample_pixel']['v']) for p in samples)
            target = next((p for p in samples if counts[(p['sample_pixel']['u'],p['sample_pixel']['v'])] == 1), None)
            if target is None:
                continue
            nodes = [(p['id'],float(p['sample_pixel']['u']),float(p['sample_pixel']['v']),p['score']) for p in samples]
            expected = measure_keypoints(depth, [p for p in nodes if p[0] != target['id']], k)
            for bad_value in (.05, 20.):
                corrupted = depth.copy()
                pixel = target['sample_pixel']
                corrupted[pixel['v'],pixel['u']] = bad_value
                result = measure_keypoints(corrupted,nodes,k)
                injected += 1
                removed += target['id'] in {p['id'] for p in result['rejected_samples']}
                invalid += not result['valid']
                if result['valid'] and expected['valid']:
                    filtered_errors.append(result['distance_m']-expected['distance_m'])
                    raw_ranges = [float(corrupted[int(v),int(u)])*math.sqrt(1+((u-k[2])/k[0])**2+((v-k[5])/k[4])**2)
                                  for _,u,v,_ in nodes]
                    unfiltered_errors.append(np.mean(raw_ranges)-expected['distance_m'])
    result = {
        'centre_proxy_comparison': {name:stats(values) for name,values in groups.items()},
        'centre_proxy_limitation': 'All methods compared to known visual mesh bounding-box centre range; node-surface means are different targets. Comparison uses matched valid detections, not missed people.',
        'natural_candidates': candidates, 'natural_candidates_on_person': int(body_candidates),
        'natural_candidate_body_fraction': body_candidates/candidates if candidates else None,
        'natural_rejected': rejected, 'natural_rejected_on_person': int(rejected_body),
        'injected_outlier_test': {'trials': injected, 'corrupted_depths_m': [.05,20.],
            'rejected_corruptions': removed, 'rejection_fraction': removed/injected if injected else None,
            'invalid_after_rejection': invalid, 'filtered_remaining_nodes_error': stats(filtered_errors),
            'unfiltered_error': stats(unfiltered_errors),
            'limitation': 'Synthetic corruption applied to recorded depths; this tests filtering, not physical camera noise.'}}
    (args.run / 'filter_comparison.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2))


if __name__ == '__main__':
    main()
