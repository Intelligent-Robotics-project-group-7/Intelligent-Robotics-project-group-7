"""Replay the original box-centre function on the recorded pose/depth frames."""
import argparse
import ast
import hashlib
import json
import math
from pathlib import Path

import numpy as np


def load_center(source):
    data = source.read_bytes()
    tree = ast.parse(data.decode('utf-8-sig'))
    function = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'measure_center')
    namespace = {'math': math}
    # Execute the unchanged pure calculation, without importing its ROS node.
    module = ast.fix_missing_locations(ast.Module(body=[function], type_ignores=[]))
    exec(compile(module, str(source), 'exec'), namespace)
    return namespace['measure_center'], hashlib.sha256(data).hexdigest(), ast.dump(function)


def stats(errors):
    if not errors:
        return {'samples': 0}
    values = np.array(errors)
    return {'samples': len(errors), 'mae_m': float(np.abs(values).mean()),
            'max_absolute_m': float(np.abs(values).max()),
            'rmse_m': float(np.sqrt(np.square(values).mean())), 'bias_m': float(values.mean())}


def summarize(records):
    paired = [r for r in records if r['legacy_valid'] and r['pose_valid']]
    old = stats([r['legacy_error_m'] for r in paired])
    new = stats([r['pose_error_m'] for r in paired])
    return {'person_instances': len(records), 'paired_valid_outputs': len(paired),
            'legacy_valid_outputs': sum(r['legacy_valid'] for r in records),
            'pose_valid_outputs': sum(r['pose_valid'] for r in records),
            'legacy_center': old, 'filtered_pose_mean': new,
            'mae_reduction_fraction': 1-new['mae_m']/old['mae_m'] if paired and old['mae_m'] else None,
            'pose_lower_absolute_error': sum(abs(r['pose_error_m']) < abs(r['legacy_error_m']) for r in paired),
            'legacy_lower_absolute_error': sum(abs(r['legacy_error_m']) < abs(r['pose_error_m']) for r in paired)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--legacy-source', type=Path, required=True)
    args = parser.parse_args()
    center, source_hash, legacy_ast = load_center(args.legacy_source)
    current_source = Path(__file__).resolve().parents[2] / 'treerobot-CV/scripts/person_distance.py'
    _, _, current_ast = load_center(current_source)
    records = []
    frame_rows = json.loads((args.run / 'frames.json').read_text())
    for row in frame_rows:
        with np.load(args.run / row['data']) as data:
            people = {p['detection_index']: p for p in row['measurements']['people']}
            for audit in row['audits']:
                person = people[audit['detection_index']]
                reference = audit.get('mesh_bbox_centre_range_m')
                if reference is None:
                    raise ValueError('Missing independent centre-distance reference')
                record = {'case': row['case'], 'stamp_ns': row['stamp_ns'], 'label': audit['label'],
                          'detection_index': audit['detection_index'], 'reference_m': reference,
                          'legacy_valid': False, 'pose_valid': person['valid']}
                try:
                    previous = center(data['depth'], person['center_px']['u'], person['center_px']['v'], data['k'])
                    record.update(legacy_valid=True, legacy_measurement=previous,
                                  legacy_error_m=previous['distance_m']-reference)
                except ValueError as exc:
                    record['legacy_invalid_reason'] = str(exc)
                if person['valid']:
                    record.update(pose_range_m=person['distance_m'], pose_error_m=person['distance_m']-reference)
                records.append(record)
    result = {'source_run': str(args.run.resolve()), 'legacy_source': str(args.legacy_source.resolve()),
              'legacy_source_sha256': source_hash, 'legacy_and_current_center_function_identical': legacy_ast == current_ast,
              'frames': len(frame_rows), 'reference': 'Range to known visual mesh bounding-box centre from evaluation camera',
              'comparison_scope': 'Same recorded aligned depth, intrinsics and YOLO26x-pose detection boxes; only ranging algorithm changes. Original detector is not rerun.',
              'limitations': ['Six static configurations of one synthetic person mesh, repeated frames; not 48 independent scenes.',
                             'Body-centre range is a target proxy, different from node-surface mean range.',
                             'Scoring uses the recorded independent box/semantic associations; excludes unassociated detections.',
                             'This comparison establishes neither physical-camera accuracy nor full-pipeline speed.'],
              'overall': summarize(records),
              'cases': {case: summarize([r for r in records if r['case']==case]) for case in dict.fromkeys(r['case'] for r in records)},
              'records': records}
    output = args.run / 'legacy_center_comparison.json'
    output.write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
    print(json.dumps({k:v for k,v in result.items() if k!='records'}, indent=2))
    print(output)


if __name__ == '__main__':
    main()
