"""Run YOLO26x-Pose on the saved lossless Lucas images and build regression samples."""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import onnxruntime as ort

from scenes import ROOT
from report_run import read
sys.path.insert(0, str(ROOT/'cv3/scripts'))
from features import feature_vector


def model_session(model, dml_device=None):
    opts = ort.SessionOptions()
    opts.intra_op_num_threads = 4
    opts.inter_op_num_threads = 1
    providers = ['CPUExecutionProvider']
    if dml_device is not None:
        opts.enable_mem_pattern = False
        opts.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        providers.insert(0, ('DmlExecutionProvider', {'device_id': dml_device}))
    session = ort.InferenceSession(str(model), opts, providers=providers)
    if dml_device is not None and 'DmlExecutionProvider' not in session.get_providers():
        raise RuntimeError('ONNX Runtime could not enable DirectML')
    return session


def predict(session, image, threshold):
    if image.shape != (480,640,3):
        raise ValueError('Expected Lucas 640 by 480 BGR frame')
    padded = cv2.copyMakeBorder(image,80,80,0,0,cv2.BORDER_CONSTANT,value=(114,114,114))
    tensor = np.ascontiguousarray(padded[:,:,::-1].transpose(2,0,1)[None],dtype=np.float32)/255.
    outputs = session.run(None,{session.get_inputs()[0].name:tensor})[0]
    if outputs.shape != (1,56,8400):
        raise ValueError('Expected project single-class non-end-to-end pose export')
    anchors = outputs[0].T
    rows = anchors[anchors[:,4]>=threshold]
    if not len(rows):
        return []
    corners = np.column_stack((rows[:,0]-rows[:,2]/2, rows[:,1]-rows[:,3]/2-80,
                               rows[:,0]+rows[:,2]/2, rows[:,1]+rows[:,3]/2-80))
    corners = np.clip(corners,[0,0,0,0],[640,480,640,480])
    rects = corners.copy()
    rects[:,2:] -= rects[:,:2]
    keep = cv2.dnn.NMSBoxes(rects.tolist(),rows[:,4].tolist(),threshold,.45)
    detections = []
    for idx in np.asarray(keep,dtype=int).ravel()[:100]:
        points = rows[idx,5:].reshape(17,3).copy()
        points[:,1] -= 80
        points[:,:2] = np.clip(points[:,:2],[0,0],[640,480])
        detections.append((corners[idx],float(rows[idx,4]),points))
    return detections


def iou(a,b):
    inter = np.maximum(0,np.minimum(a[2:],b[2:])-np.maximum(a[:2],b[:2])).prod()
    return float(inter/((a[2:]-a[:2]).prod()+(b[2:]-b[:2]).prod()-inter))


def infer(run,model,group='continuous',dml_device=None):
    cfg=json.loads((run/'experiment.json').read_text())['camera']
    digest=hashlib.sha256(model.read_bytes()).hexdigest()
    if f'{digest}  /workspace/downloads/phase2/models/yolo26x-pose.onnx' not in (run/'input_hashes.txt').read_text():
        raise ValueError('Model hash differs from capture manifest')
    session=model_session(model,dml_device)
    folder=run/group
    refs=read(folder/'reference.jsonl')
    images={int(p.stem.rsplit('_',1)[1]):p for p in (folder/'examples').glob('*.png')}
    vectors,rows=[],[]
    for ref in refs:
        file=images[ref['timestamp_ns']]
        people=predict(session,cv2.imread(str(file)),cfg['yolo_confidence'])
        target=np.asarray(ref['target_box_xyxy'])
        candidates=[(iou(target,box),i) for i,(box,_,_) in enumerate(people)] if target.size==4 else []
        overlap,index=max(candidates,default=(0,None))
        matched=bool(overlap>=.25)
        vector=np.full(167,np.nan,np.float32)
        raw=mean=box=score=all_points=None
        valid=False
        present=depth_mask=np.zeros(17,bool)
        points=np.full((17,3),np.nan)
        if matched:
            box,score,observed=people[index]
            all_points=observed.tolist()
            points=observed.copy()
            points[points[:,2]<cfg['yolo_confidence']]=np.nan
            with np.load(file.with_suffix('.npz')) as packet:
                vector,raw,valid,mean,present,depth_mask=feature_vector(
                    packet['depth_m'],packet['k'],points,box,cfg['origin_base_m'],cfg['keypoint_threshold'])
        truth=np.array(ref['ground_truth_xy'])
        status = 'matched' if matched else 'unmatched_person_box' if people else 'no_person_box'
        predictions = [dict(box_xyxy=b.tolist(), score=s, keypoints_uvc=k.tolist()) for b,s,k in people]
        rows.append(dict(ref,rgb_path=file.relative_to(folder).as_posix(),
                         person_detections=len(people),prediction_status=status,predictions=predictions,
                         matched=matched,match_iou=overlap,
                         box_score=score,box_xyxy=box.tolist() if matched else None,
                         keypoints_uvc=np.where(np.isfinite(points),points,None).tolist(),
                         yolo_keypoints_all=all_points,detected_visibility=present.tolist(),depth_valid=depth_mask.tolist(),
                         raw_xy=raw,raw_valid=valid,raw_error_m=float(np.linalg.norm(truth-raw)) if valid else None,
                         keypoint_mean_xy=mean,keypoint_mean_error_m=float(np.linalg.norm(truth-mean)) if mean is not None else None))
        vectors.append(vector)
        if len(rows)%100==0: print(f'{len(rows)}/{len(refs)} images inferred',flush=True)
    with (folder/'observations.jsonl').open('w',encoding='utf-8') as stream:
        for row in rows: stream.write(json.dumps(row,allow_nan=False)+'\n')
    arrays={key:np.asarray([r[key] for r in rows],dtype=dtype)
            for key,dtype in [('ground_truth_xy',float),('ground_truth_joints',float),
                              ('ground_truth_visibility',float),('detected_visibility',bool),('depth_valid',bool),
                              ('raw_valid',bool),('matched',bool),('episode_id',str),('split',str),('timestamp_ns',np.int64)]}
    raw=np.array([r['raw_xy'] or [0.,0.] for r in rows])
    delta=arrays['ground_truth_xy']-raw
    delta[~arrays['matched']]=np.nan
    if group == 'leg_benchmark':
        arrays.update(mode=np.asarray([r['mode'] for r in rows]),
                      rgb_path=np.asarray([r['rgb_path'] for r in rows]),
                      prediction_status=np.asarray([r['prediction_status'] for r in rows]),
                      planned_pattern_matched=np.asarray([r['planned_pattern_matched'] for r in rows],dtype=bool))
    np.savez_compressed(folder/'dataset.npz',**arrays,features=np.asarray(vectors),raw_xy=raw,target_delta_xy=delta)
    (run/'inference.json').write_text(json.dumps(dict(model=model.name,sha256=digest,
        runtime=ort.__version__,providers=session.get_providers(),frames=len(rows)),indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('model',type=Path)
    parser.add_argument('--group',choices=('continuous','leg_benchmark'),default='continuous')
    parser.add_argument('--dml-device',type=int)
    args=parser.parse_args()
    infer(args.run,args.model,args.group,args.dml_device)
