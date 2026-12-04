"""Generate balanced partial-body apertures on all 20,160 archived clear RGB-D scenes."""
import argparse
from collections import defaultdict,Counter
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

from generate import (HERE,ROOT,DIR,MODEL,EXPECTED,CameraMount,COCO,CHANNELS,bbox,extract,
                      model_session,overlay,predict,projected_mask,read_jsonl,rotation,select_target,
                      surface_distance,transform)
from scenes import camera_project
from infer_training_frames import iou

BASE=ROOT/'mlp119/gaussian_20160'
OUT=DIR/'extreme_20160'
MODES=('head_only','partial_head','one_wrist_hand','one_forearm',
       'one_lower_leg','one_ankle','two_ankles','torso_sliver')
CFG=json.loads((ROOT/'experiment.json').read_text())['camera']
OFFSET=np.asarray(CFG['origin_base_m'])
MOUNT=CameraMount(OFFSET)
SIZE=(480,640)


def freeze_templates():
    templates=[]
    for path in sorted(HERE.glob('cv3_occ_[03]*')):
        folder=path/'frames'
        plans={r['episode_id']:r for r in read_jsonl(folder/'plan.jsonl')}
        clean=None
        for i,r in enumerate(read_jsonl(folder/'reference.jsonl'),1):
            plan=plans[r['episode_id']]
            group=int(plan['split_group'].rsplit('-',1)[1])
            if group%30>=12 or r['split']!='train':
                continue
            stem=folder/'examples'/f"{i:05d}_{r['mode']}_{r['timestamp_ns']}"
            if r['mode']=='clear':
                clean=stem
            if r['mode']!='full_screen' or r['target_pixels']!=0:
                continue
            with np.load(clean.with_suffix('.npz')) as p:
                distance=float(surface_distance(p['depth_m'],p['labels']))
            with np.load(stem.with_suffix('.npz')) as p:
                footprint=projected_mask(r,plan,p['labels'],p['k'],OFFSET)
                x0,y0,x1,y1=bbox(footprint)
                x0,x1=x0+3,x1-3
                y0,y1=y0+3,y1-3
                if not footprint[y0:y1,x0:x1].all():
                    raise ValueError('Non-rectangular interior of calibration screen')
                templates.append(dict(id=r['episode_id'],split='train',image=stem.with_suffix('.png').relative_to(HERE).as_posix(),
                                      roi=[int(v) for v in (x0,y0,x1,y1)],depth_reference_m=distance))
    if len(templates)<3:
        raise ValueError('Too few physical training screens')
    return templates


def make_opening(mode,labels,joints,rng,side):
    x0,y0,x1,y1=bbox(labels==11)
    h=y1-y0
    hmask=np.zeros(SIZE,np.uint8)
    shoulder=int(round(np.mean(joints[5:7,1])-.025*h))
    if mode in ('head_only','partial_head'):
        top=(labels==11)
        top[max(0,shoulder):]=False
        hb=bbox(top)
        if hb is not None:
            x,y,xx,yy=hb
            if mode=='partial_head':
                mid=round(x+(xx-x)*rng.uniform(.30,.48)) if side==0 else round(xx-(xx-x)*rng.uniform(.30,.48))
                x,xx=(x,mid) if side==0 else (mid,xx)
                yy=round(y+(yy-y)*rng.uniform(.45,.80))
            cv2.rectangle(hmask,(int(x)-1,int(y)-1),(int(xx),int(yy)),1,-1)
    elif mode=='torso_sliver':
        center=(joints[5:7].mean(axis=0)+joints[11:13].mean(axis=0))/2
        w=max(2,round(.055*h))
        p=center.astype(int)
        cv2.ellipse(hmask,tuple(p),(w,max(1,round(.012*h))),0,0,360,1,-1)
    else:
        wrist,elbow,knee,ankle=9+side,7+side,13+side,15+side
        if mode in ('one_forearm','one_lower_leg'):
            a,b=(elbow,wrist) if mode=='one_forearm' else (knee,ankle)
            cv2.line(hmask,tuple(np.rint(joints[a]).astype(int)),tuple(np.rint(joints[b]).astype(int)),
                     1,max(3,round(h*.045)))
        else:
            indices=(15,16) if mode=='two_ankles' else (wrist,) if mode=='one_wrist_hand' else (ankle,)
            for node in indices:
                cv2.ellipse(hmask,tuple(np.rint(joints[node]).astype(int)),
                            (max(2,round(h*.026)),max(2,round(h*.036))),0,0,360,1,-1)
    return hmask.astype(bool)


def sample_screen(clean,z,labels,opening,template,rng):
    x,y,xx,yy=bbox(labels==11)
    # Margins vary independently so the panel center is not the person label.
    left=int(rng.integers(0,max(1,x-4)))
    top=int(rng.integers(0,max(1,y-4)))
    right=int(rng.integers(min(640,xx+4),641))
    bottom=int(rng.integers(min(480,yy+4),481))
    rect=np.s_[top:bottom,left:right]
    width,height=right-left,bottom-top
    local_mask=~opening[rect]
    mask=np.zeros(SIZE,np.uint8)
    mask[rect]=local_mask
    rgb=clean.copy()
    depth=z.copy()
    texture,donor_depth,reference=template
    rgb[rect][local_mask]=cv2.resize(texture,(width,height),interpolation=cv2.INTER_NEAREST)[local_mask]
    factor=float(surface_distance(z,labels)/reference)
    warped=cv2.resize(donor_depth,(width,height),interpolation=cv2.INTER_NEAREST)*factor
    warped[(warped<CFG['near_m'])|(warped>CFG['far_m'])]=np.nan
    depth[rect][local_mask]=warped[local_mask]
    rim=cv2.morphologyEx(mask,cv2.MORPH_GRADIENT,np.ones((3,3),np.uint8))
    depth[rim!=0]=np.nan
    semantic=labels.copy()
    semantic[mask!=0]=0
    return rgb,depth,semantic,mask,factor


def write_shard(index,run,templates,images,clean_data,session,mesh):
    folder=ROOT/'runs'/run/'continuous'
    dest=OUT/f'shard_{index:03}'
    dest.mkdir(exist_ok=True)
    marker=dest/'complete.json'
    if marker.is_file():
        return
    for name in ('frames','annotated'):
        (dest/name).mkdir(exist_ok=True)
    manifest=(folder.parent/'input_hashes.txt').read_text()
    if EXPECTED not in manifest or mesh['sha'] not in manifest:
        raise ValueError('Source model or mesh mismatch')
    plans=read_jsonl(folder/'plan.jsonl')
    refs=read_jsonl(folder/'reference.jsonl')
    arrays=defaultdict(list)
    counts=Counter()
    with (dest/'frames.jsonl').open('w',encoding='utf-8') as log:
        for local,(r,plan) in enumerate(zip(refs,plans,strict=True)):
            i=index*360+local
            assert r['episode_id']==plan['episode_id']==clean_data['episode_id'][i]
            assert r['split']==plan['split']==clean_data['split'][i]
            assert np.allclose(r['ground_truth_xy'],clean_data['ground_truth_xy'][i])
            angle=int(r['body_yaw_deg'])
            mode=MODES[(angle+index)%len(MODES)]
            rng=np.random.default_rng([20261207,index,angle])
            side=int(rng.integers(2))
            t=int(rng.integers(len(templates)))
            source=ROOT/str(clean_data['image_path'][i])
            clean=cv2.imread(str(source))
            with np.load(source.with_suffix('.npz')) as packet:
                z,labels,k=(packet[f] for f in ('depth_m','labels','k'))
            assert r['target_pixels']==int((labels==11).sum()) and r['fully_in_frame']
            joints=np.asarray(r['ground_truth_joints'],float)
            opening=make_opening(mode,labels,camera_project(joints-OFFSET,k),rng,side)
            rgb,depth,semantic,mask,factor=sample_screen(clean,z,labels,opening,images[t],rng)
            visible=semantic==11
            assert np.array_equal(visible,opening&(labels==11))
            n=int(visible.sum())
            fraction=n/r['target_pixels']
            reference=dict(mode=mode,target_pixels=n,target_box_xyxy=bbox(visible))
            people=predict(session,rgb,CFG['yolo_confidence'])
            selected,status=select_target(people,semantic,reference)
            pose=people[selected][2] if selected is not None else None
            feats,uv,present=extract(pose,depth,k,MOUNT,CFG['keypoint_threshold'],(CFG['near_m'],CFG['far_m']))
            base,body=r['base_pose_world'],plan['person_pose_world']
            axes=rotation(base[3])
            verts=(transform(mesh['vertices'],body)-base[:3])@axes
            center=(verts[:,:2].min(0)+verts[:,:2].max(0))/2
            hips=(transform(mesh['hips'],body)-base[:3])@axes
            np.testing.assert_allclose(hips.mean(0)[:2],r['ground_truth_xy'],atol=1e-6,rtol=0)
            ident=f'x-{i:05}-{mode}'
            frame=dest/'frames'/(ident+'.png')
            drawn=dest/'annotated'/(ident+'.jpg')
            if not cv2.imwrite(str(frame),rgb,[cv2.IMWRITE_PNG_COMPRESSION,2]) or not cv2.imwrite(str(drawn),overlay(rgb,reference,people,selected,status,fraction)):
                raise IOError(frame)
            np.savez_compressed(frame.with_suffix('.npz'),depth_m=depth,k=k,labels=semantic,occluder_mask=mask)
            noisy_full=max((iou(np.array(r['target_box_xyxy']),b) for b,_,_ in people),default=0.)
            fields=dict(episode_id=ident,source_id=r['episode_id'],source_index=i,body_yaw_deg=angle,
                        image_path=frame.relative_to(HERE).as_posix(),mode=mode,
                        split_group=clean_data['split_group'][i],split=plan['split'],donor_id=templates[t]['id'],
                        features=feats.ravel(),uv_valid=uv,usable=bool(present.any()),matched=selected is not None,
                        status=status,visible_area_ratio=fraction,visible_pixels=n,person_boxes=len(people),
                        ground_truth_xy=center,ground_truth_distance_m=float(np.linalg.norm(center)))
            for key,v in fields.items():
                arrays[key].append(v)
            counts[status]+=1
            log.write(json.dumps(dict(episode_id=ident,source_id=r['episode_id'],source_rgb=clean_data['image_path'][i],
                    image_path=fields['image_path'],annotated_path=drawn.relative_to(HERE).as_posix(),
                    mode=mode,projection_side=side,visible_pixels=n,clear_target_pixels=r['target_pixels'],
                    visible_area_ratio=fraction,donor_id=templates[t]['id'],depth_scale=factor,split=plan['split'],
                    source_yaw_deg=angle,status=status,selected_index=selected,max_full_body_iou=noisy_full,
                    ground_truth_xy=center.tolist(),ground_truth_distance_m=fields['ground_truth_distance_m'],
                    detections=[dict(box_xyxy=b.tolist(),score=s,keypoints_uvc=p.tolist()) for b,s,p in people]),
                    allow_nan=False)+'\n')
    if len(refs)!=360 or set(arrays['body_yaw_deg'])!=set(range(360)):
        raise ValueError('Incomplete source shard')
    np.savez_compressed(dest/'dataset119.npz',**arrays)
    marker.write_text(json.dumps(dict(frames=len(refs),source=run,status=counts)))
    print(f'{index+1:02}/56 {run}: {dict(counts)}',flush=True)


def main(device,indices):
    OUT.mkdir(exist_ok=True)
    manifest=OUT/'physical_templates.json'
    if not manifest.is_file():
        manifest.write_text(json.dumps(freeze_templates(),indent=2))
    templates=json.loads(manifest.read_text())
    images=[]
    for t in templates:
        assert t['split']=='train'
        path=HERE/t['image']
        x,y,xx,yy=t['roi']
        with np.load(path.with_suffix('.npz')) as p:
            images.append((cv2.imread(str(path))[y:yy,x:xx],p['depth_m'][y:yy,x:xx],t['depth_reference_m']))
    with np.load(BASE/'dataset119_gaussian.npz',allow_pickle=False) as data:
        clean={k:data[k] for k in ('episode_id','image_path','split_group','split','ground_truth_xy')}
        assert str(data['pose_model_sha256'])==EXPECTED
    assert hashlib.sha256(MODEL.read_bytes()).hexdigest()==EXPECTED
    shards=json.loads((BASE/'summary.json').read_text())['shards']
    assert len(shards)==56
    cv2.setNumThreads(2)
    session=model_session(MODEL,device)
    with np.load(ROOT/'assets/stand.npz') as data:
        mesh=dict(vertices=data['vertices'],hips=data['joints'][11:13],sha=hashlib.sha256((ROOT/'assets/stand.dae').read_bytes()).hexdigest())
    for idx in indices:
        write_shard(idx,shards[idx],templates,images,clean,session,mesh)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--dml',type=int)
    parser.add_argument('--start',type=int,default=0)
    parser.add_argument('--stop',type=int,default=56)
    args=parser.parse_args()
    main(args.dml,range(args.start,args.stop))

