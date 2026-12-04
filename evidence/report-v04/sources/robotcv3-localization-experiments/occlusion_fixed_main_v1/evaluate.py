"""Replay the unchanged clear-trained MLP-B and geometry on matched occlusion images."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0,str(ROOT/'mlp119'))
from compare_retrained import predict
from compare_body_center_distance import evaluate, load_box_method
from prepare import CameraMount, read_jsonl


def replay(folder):
    checkpoint=ROOT/'mlp119/edge_retrain_B/mlp_B.pt'
    with np.load(folder/'dataset119.npz',allow_pickle=False) as data:
        mlp=predict(checkpoint,data['features'],data['uv_valid'],data['usable'])
        truth=data['ground_truth_xy']
        modes=data['mode']
        leg,mean=data['leg_center_xy'],data['keypoint_mean_xy']
        ids=data['episode_id']
        fraction=data['visible_area_ratio']
    box_method=load_box_method(ROOT/'cv3/scripts/person_distance.py')
    boxes=[]
    rows=read_jsonl(folder/'frames.jsonl')
    for row,episode in zip(rows,ids,strict=True):
        assert row['episode_id']==episode
        box_xy=[np.nan]*2
        if row['selected_index'] is not None:
            bbox=row['detections'][row['selected_index']]['box_xyxy']
            xmin,ymin,xmax,ymax=bbox
            file=HERE/row['depth_packet']
            mount=CameraMount(json.loads((file.parents[2]/'experiment.json').read_text())['camera']['origin_base_m'])
            with np.load(file) as packet:
                try:
                    pt=box_method(packet['depth_m'],(xmin+xmax)/2,(ymin+ymax)/2,packet['k'])['position_m']
                    box_xy=mount.to_base([pt[k] for k in 'xyz'])[:2]
                except ValueError as exc:
                    if str(exc)!='invalid_center_depth':
                        raise
        boxes.append(box_xy)
    methods=dict(mlp_B=mlp,leg_center=leg,keypoint_mean=mean,box_center=np.asarray(boxes))
    valid={m:np.isfinite(xy).all(axis=1) for m,xy in methods.items()}
    report={}
    groups={m:modes==m for m in np.unique(modes)}
    groups['visible_occlusion']=(modes!='clear') & (fraction>0) & (fraction<.98)
    groups['visible_below_25pct']=(fraction>0)&(fraction<.25)
    for mode,mask in groups.items():
        pair=mask & valid['mlp_B'] & valid['leg_center']
        common=mask & np.logical_and.reduce(list(valid.values()))
        report[mode]=dict(frames=int(mask.sum()),
                          by_method={m:evaluate(xy,truth,mask) for m,xy in methods.items()},
                          mlp_vs_leg_same_frames={m:evaluate(methods[m],truth,pair) for m in ('mlp_B','leg_center')},
                          all_four_same_frames={m:evaluate(xy,truth,common) for m,xy in methods.items()})
    np.savez_compressed(folder/'predictions.npz',episode_id=ids,truth_xy=truth,**methods)
    (folder/'distance_errors.json').write_text(json.dumps(dict(checkpoint_sha256=hashlib.sha256(checkpoint.read_bytes()).hexdigest(),
            comparison='Absolute ground-plane range error to the full mesh bounds center in base_link, metres.',
            groups=report),indent=2,allow_nan=False))
    print(json.dumps(report['visible_occlusion']['mlp_vs_leg_same_frames']))


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('folder',type=Path)
    replay(parser.parse_args().folder)

