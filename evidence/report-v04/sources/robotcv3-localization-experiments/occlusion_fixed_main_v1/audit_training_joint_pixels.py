"""Check whether low-confidence YOLO positions survived training preprocessing and were accurate."""
from collections import defaultdict
from pathlib import Path
import json

import numpy as np

from render_laser import ROOT, project
from train import scaling_inputs

OUT=Path(__file__).resolve().parent/'mlp_occlusion_diagnosis'/'training_joint_pixels.json'
SOURCES={
    'edge_retrain_B':ROOT/'mlp119/edge_retrain_B/dataset119_edge_mix.npz',
    'first_simulation':ROOT/'mlp119/first_simulation/dataset119.npz',
}


def score(path):
    with np.load(path,allow_pickle=False) as p:
        selected=(p['split']=='train') & p['usable']
        images=p['image_path'][selected]
        ids=p['episode_id'][selected]
        features,uv_valid=p['features'][selected],p['uv_valid'][selected]
        nodes=features.reshape(-1,17,7)
    scaled=scaling_inputs(features,uv_valid).reshape(-1,17,5)
    cache={}
    samples=defaultdict(list)
    for i,relative in enumerate(images):
        folder=(ROOT/relative).parents[1]
        if folder not in cache:
            with (folder/'reference.jsonl').open(encoding='utf-8') as stream:
                records=[json.loads(x) for x in stream]
            cache[folder]={r['episode_id']:r for r in records}
        row=cache[folder][ids[i]]
        g=np.asarray(row['ground_truth_joints'],float)
        uv,d=project(g,row['camera_intrinsics'])
        known=np.isfinite(uv).all(1) & (d>0)
        uv_obs=nodes[i,:,:2]*[640,480]
        for j in np.flatnonzero(known & uv_valid[i]):
            label='visible' if row['ground_truth_visibility'][j] else 'hidden'
            confidence='low' if nodes[i,j,2]<.70 else 'high'
            error=np.linalg.norm(uv_obs[j]-uv[j])
            samples[(row['mode'],label,confidence)].append((error, np.isfinite(scaled[i,j,:2]).all(),nodes[i,j,6]==1))
    metrics={}
    for key,batch in samples.items():
        errors,input_uv,depth=np.asarray(batch).T
        metrics['/'.join(key)]=dict(n=len(batch),within_5px=int((errors<=5).sum()),
                          within_10px=int((errors<=10).sum()),median_error_px=float(np.median(errors)),
                          uv_passed_to_scaler=int(input_uv.sum()),depth_valid=int(depth.sum()))
    return dict(training_rows=int(selected.sum()),groups=metrics)


report={key:score(path) for key,path in SOURCES.items()}
OUT.parent.mkdir(exist_ok=True)
OUT.write_text(json.dumps(report,indent=2),encoding='utf-8')
print(json.dumps(report,indent=2))

