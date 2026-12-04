"""Compare measured and composited occlusion without fitting an MLP."""
from collections import Counter
import json
from pathlib import Path
import sys

import numpy as np

from generate import HERE, ROOT, read_jsonl, CameraMount
from mixed import BASE, OUT, LAYERS
sys.path.insert(0,str(ROOT/'mlp119'))
from compare_retrained import predict
from compare_body_center_distance import evaluate


def rerun(folder):
    saved=ROOT/'mlp119/edge_retrain_B/mlp_B.pt'
    with np.load(folder/'dataset119.npz',allow_pickle=False) as source:
        occluded=dict(source)
    with np.load(BASE/'dataset119_gaussian.npz',allow_pickle=False) as original:
        batch=occluded['source_index']
        clean={k:original[k][batch] for k in ('features','uv_valid','usable','episode_id')}
        np.testing.assert_array_equal(clean['episode_id'],occluded['source_id'])
    results={}
    positions={}
    for key,frames in (('clear',clean),('occluded',occluded)):
        positions[key]=predict(saved,frames['features'],frames['uv_valid'],frames['usable'])
    truth=occluded['ground_truth_xy']
    paired=np.isfinite(positions['clear']).all(1)&np.isfinite(positions['occluded']).all(1)
    for key in (*LAYERS,*np.unique(occluded['mode'])):
        mask=(occluded['severity']==key) | (occluded['mode']==key)
        results[key]=dict(all_frames={p:evaluate(xy,truth,mask) for p,xy in positions.items()},
                          paired={p:evaluate(xy,truth,mask&paired) for p,xy in positions.items()})
    (folder/'frozen_mlp_same_sources.json').write_text(json.dumps(results,indent=2,allow_nan=False))


def calibration_metrics(folder):
    def lookup(dataset):
        with np.load(dataset,allow_pickle=False) as p:
            data=dict(p)
        return data, {ep:i for i,ep in enumerate(data['episode_id'])}

    physical,pi=lookup(HERE/'results/dataset119.npz')
    rgbd,_=lookup(folder/'rgbd119.npz')
    nodes,_=lookup(folder/'node_dropout119.npz')
    p=np.array([pi[k] for k in rgbd['physical_peer']])
    subsets={'physical':{key:physical[key][p] for key in ('features','uv_valid','usable','matched')},
             'rgbd':rgbd,'nodes':nodes}
    saved=ROOT/'mlp119/edge_retrain_B/mlp_B.pt'
    pred={key:predict(saved,a['features'],a['uv_valid'],a['usable']) for key,a in subsets.items()}
    report={}
    truth=rgbd['ground_truth_xy']
    np.testing.assert_allclose(truth,physical['ground_truth_xy'][p],atol=1e-5,rtol=0)
    modes=rgbd['mode']
    same=np.logical_and.reduce([np.isfinite(x).all(1) for x in pred.values()])
    for key in ['all',*sorted(set(modes))]:
        select=np.ones(len(modes),bool) if key=='all' else modes==key
        report[key]=dict(all_frames={k:evaluate(xy,truth,select) for k,xy in pred.items()},
                         common_frames={k:evaluate(xy,truth,select&same) for k,xy in pred.items()})
    (folder/'frozen_mlp_calibration.json').write_text(json.dumps(report,indent=2,allow_nan=False))


if __name__=='__main__':
    if '--calibration' in sys.argv:
        calibration_metrics(HERE/'math_occlusion/results')
    else:
        rerun(OUT)

