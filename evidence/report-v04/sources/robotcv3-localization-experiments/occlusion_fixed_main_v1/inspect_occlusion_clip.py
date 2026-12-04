"""Inspect the 44-frame crossing and render the validated local comparison."""

import json
from pathlib import Path

import cv2
from matplotlib.figure import Figure
import numpy as np
from PIL import Image
import torch

from render_laser import HERE, ROOT, predict, project, read_jsonl, render
from compare_body_center_distance import evaluate
from replay_laser_masked import add_footer
from refine_occlusion import OUT, OLD, load

CLIP='dynamic-38-box-+1'


def diagnose(rows,data,select,truth,visible):
    uv=data['uv_valid'][select]
    usable=data['usable'][select]
    nodes=data['features'][select].reshape(-1,17,7)
    low=uv&(nodes[:,:,2]<.70)
    pred={}
    for label,remove_coords,remove_conf in [('original',False,False),('mask_uv_only',True,False),
                                           ('mask_score_only',False,True),('mask_both',True,True)]:
        variant=nodes.copy()
        if remove_coords:
            variant[:,:,:2][low]=0
        if remove_conf:
            variant[:,:,2][low]=0
        pred[label]=predict(OLD,variant.reshape(-1,119),uv & ~low if remove_coords else uv,usable)
    # Geo truth is inspected only here, after the original network predictions have been frozen.
    refs={r['episode_id']:r for r in read_jsonl(HERE/'cv3_occ_dynamic_3wjlp6/frames/reference.jsonl')}
    stats={}
    errors={}
    for i,row in enumerate(rows):
        ref=refs[row['episode_id']]
        attachment=row['selected_index']
        if attachment is None:
            continue
        measured=np.asarray(row['detections'][attachment]['keypoints_uvc'])
        pixels,depth=project(np.asarray(ref['ground_truth_joints'],float),ref['camera_intrinsics'])
        for j in np.flatnonzero(np.isfinite(pixels).all(1)&(depth>0)&uv[i]):
            phase='occluded' if visible[i]<.98 else 'clear_or_nearly_clear'
            key=(phase,'visible' if ref['ground_truth_visibility'][j] else 'hidden',
                 'low' if low[i,j] else 'high')
            errors.setdefault(key,[]).append(float(np.linalg.norm(pixels[j]-measured[j,:2])))
    stats['joint_accuracy_test_only']={"/".join(key):dict(points=len(err),within_10px=int((np.asarray(err)<=10).sum()),
         median_error_px=float(np.median(err))) for key,err in errors.items()}
    for phase,mask in [('occluded',visible<.98),('clear_or_nearly_clear',visible>=.98)]:
        stats[phase]=dict(count=int(mask.sum()),median_low_points=float(np.median(low[mask].sum(1))),
                          median_valid_depths=float(np.median((nodes[mask,:,6]==1).sum(1))),
                          replays={name:evaluate(x,truth,mask) for name,x in pred.items()})
    stats['peak_frame']=int(np.argmin(visible))
    OUT.mkdir(exist_ok=True)
    (OUT/'clip_diagnosis.json').write_text(json.dumps(stats,indent=2,allow_nan=False))
    return pred


def relabel(image,label,pred):
    cv2.rectangle(image,(0,0),(639,26),(24,29,30),-1)
    coords=(f'X {pred[0]:+.2f} m   Y {pred[1]:+.2f} m' if np.isfinite(pred).all() else 'No estimate')
    cv2.putText(image,f'{label}   |   {coords}',(9,18),cv2.FONT_HERSHEY_SIMPLEX,.52,
                (236,249,235),1,cv2.LINE_AA)


def visualize(rows,truth,visible,pred):
    t=np.array([r['elapsed_sim_s'] for r in rows])
    fig=Figure(figsize=(10.5,6.1),layout='constrained')
    ax,ay=fig.subplots(2,1,sharex=True)
    a,b=np.flatnonzero(visible<.98)[[0,-1]]
    for axis in (ax,ay):
        axis.axvspan(t[a]-.05,t[b]+.05,color='#e7ddc8',alpha=.52)
        axis.grid(alpha=.2)
    colors=['#b23a4f','#8e6aab','#168bac','#318165']
    for (label,xy),color in zip(pred.items(),colors,strict=True):
        dif=xy-truth
        r=np.linalg.norm(xy,axis=1)-np.linalg.norm(truth,axis=1)
        ax.plot(t,100*r,label=label,color=color,lw=1.65)
        ay.plot(t,100*np.linalg.norm(dif,axis=1),label=label,color=color,lw=1.65)
    ax.axhline(0,color='#454545',lw=.7)
    ax.set(ylabel='Signed ground-range error (cm)',title='Identical 44 frames with the box crossing')
    ax.legend(ncol=2)
    ay.set(ylabel='Planar XY error (cm)',xlabel='Simulated time (s)')
    fig.savefig(OUT/'box_crossing_errors.png',dpi=145)
    frames=[]
    for i,row in enumerate(rows):
        panels=[]
        for method in list(pred)[:3]:
            point=pred[method][i]
            fixture=(row['base_pose_world'],{}) if row['mode']=='clear' else None
            panel,_=render(row,point,fixture)
            relabel(panel,method,point)
            panels.append(add_footer(panel,'Box crossing',row,point,truth[i]))
        combined=np.hstack(panels)
        if i==np.argmin(visible):
            assert cv2.imwrite(str(OUT/'box_crossing_peak.jpg'),combined)
        small=cv2.resize(combined,(1440,360),interpolation=cv2.INTER_AREA)
        frames.append(Image.fromarray(cv2.cvtColor(small,cv2.COLOR_BGR2RGB)))
    gif=OUT/'box_crossing_comparison.gif'
    frames[0].save(gif,save_all=True,append_images=frames[1:],duration=100,loop=0,disposal=2)
    with Image.open(gif) as rendered:
        duration=0
        for i in range(rendered.n_frames):
            rendered.seek(i)
            duration+=rendered.info['duration']
        assert duration==len(rows)*100


def main():
    torch.set_num_threads(2)
    rows=read_jsonl(HERE/'dynamic_results/frames.jsonl')
    select=np.array([r['clip_id']==CLIP for r in rows])
    data=load(HERE/'dynamic_results/dataset119.npz')
    np.testing.assert_array_equal(data['episode_id'],[r['episode_id'] for r in rows])
    scene=[r for r in rows if r['clip_id']==CLIP]
    assert len(scene)==44
    truth=data['ground_truth_xy'][select]
    visible=data['visible_area_ratio'][select]
    assert int((visible<.98).sum())==19
    diagnostic=diagnose(scene,data,select,truth,visible)
    prediction=OUT/'dynamic_predictions.npz'
    if prediction.is_file():
        tested=load(prediction)
        np.testing.assert_array_equal(tested['episode_id'], data['episode_id'])
        for method,key in [('original','old_mlp'),('mask_both','old_mlp_masked')]:
            np.testing.assert_allclose(diagnostic[method],tested[key][select],rtol=0,atol=1e-6)
        comparison={'Original MLP-B':diagnostic['original'],'Hard mask at 0.70':diagnostic['mask_both'],
                    'New depth-anchored MLP':tested['anchored_mlp'][select],'Keypoint mean':tested['keypoint_mean'][select]}
        visualize(scene,truth,visible,comparison)


if __name__=='__main__':
    main()

