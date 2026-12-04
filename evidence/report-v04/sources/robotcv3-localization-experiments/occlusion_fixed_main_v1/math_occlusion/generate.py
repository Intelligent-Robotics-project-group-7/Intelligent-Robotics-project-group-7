"""Transfer measured physical occluders and joint dropout patterns to clear recipient frames."""
from collections import defaultdict
from functools import lru_cache
from itertools import product
import argparse
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

DIR = Path(__file__).resolve().parent
HERE = DIR.parent
sys.path.insert(0,str(HERE))
from process import (MODEL, EXPECTED, ROOT, CHANNELS, COCO, CameraMount, extract, read_jsonl,
                     model_session, predict, select_target, overlay, feature_vector)
from scenes import BLOCKS, camera_project, rotation, transform

@lru_cache(maxsize=12)
def packet(stem):
    file=HERE/stem
    with np.load(file.with_suffix('.npz')) as data:
        depth,labels,k=(data[key] for key in ('depth_m','labels','k'))
    rgb=cv2.imread(str(file))
    if rgb is None:
        raise OSError(file)
    return rgb,depth,labels,k


def bbox(mask):
    ys,xs=np.where(mask)
    return None if not len(xs) else np.array([xs.min(),ys.min(),xs.max()+1,ys.max()+1])


def projected_mask(row,plan,labels,k,offset):
    name,pose=next(iter(plan['blockers_world'].items()))
    if name=='stand_scaled':
        return labels==12
    mask=np.zeros(labels.shape,np.uint8)
    base=row['base_pose_world']
    signs=np.array(list(product((-1.,1.),repeat=3)))
    for block in BLOCKS[name]:
        corners=signs*np.array(block[:3])/2+block[3:]
        world=transform(corners,pose)
        camera=(world-base[:3])@rotation(base[3])-offset
        if camera[:,0].min()<=0:
            raise ValueError('Fixture crosses image plane')
        uv=camera_project(camera,k)
        hull=cv2.convexHull(np.rint(uv*16).astype(np.int32))
        cv2.fillConvexPoly(mask,hull,1,shift=4)
    return (mask!=0)&(labels!=11)


def template_transform(donor_labels,recipient_labels):
    b1,b2=(bbox(a==11) for a in (donor_labels,recipient_labels))
    scale=(b2[3]-b2[1])/(b1[3]-b1[1])
    dc=(b1[:2]+b1[2:])/2
    rc=(b2[:2]+b2[2:])/2
    return np.column_stack((np.eye(2)*scale,rc-scale*dc))


def warp(src,matrix):
    # Nearest-neighbour sampling keeps RGB, surface depths and instance IDs on one footprint.
    return cv2.warpAffine(src,matrix,(640,480),flags=cv2.INTER_NEAREST)


def surface_distance(depth,labels):
    z=depth[(labels==11)&np.isfinite(depth)&(depth>0)]
    if len(z)<12:
        raise ValueError('Insufficient observed depth on clear target')
    return np.median(z)


def drop_nodes(original,donor_clear,donor_occ,matched):
    a,b=(v.reshape(17,7) for v in (donor_clear,donor_occ))
    lost=(a[:,2]>=.70)&(b[:,2]<.70)
    depth_lost=(a[:,6]==1)&(b[:,6]==0)
    if not matched:
        lost[:]=True
        depth_lost[:]=True
    nodes=original.reshape(17,7).copy()
    nodes[lost]=0
    nodes[depth_lost,3:]=0
    return nodes,lost,depth_lost


def main(source,out,device):
    out=out.resolve()
    cv2.setNumThreads(2)
    digest=hashlib.sha256(MODEL.read_bytes()).hexdigest()
    if digest!=EXPECTED:
        raise ValueError('Unexpected pose model')
    session=model_session(MODEL,device)
    rows=read_jsonl(source/'frames.jsonl')
    by_group=defaultdict(dict)
    plans={}
    with np.load(source/'dataset119.npz',allow_pickle=False) as data:
        original=dict(data)
    for i,r in enumerate(rows):
        assert original['episode_id'][i]==r['episode_id']
        r['index']=i
        by_group[r['split_group']][r['mode']]=r
    for capture in {(HERE/r['image_path']).parents[1] for r in rows}:
        for ep in read_jsonl(capture/'plan.jsonl'):
            plans[ep['episode_id']]=ep
    config=json.loads(((HERE/rows[0]['image_path']).parents[2]/'experiment.json').read_text())['camera']
    offset=config['origin_base_m']
    mount=CameraMount(offset)
    train=sorted(g for g,b in by_group.items() if b['clear']['split']=='train')
    if len(train)<2:
        raise ValueError('Need independent training templates')
    out.mkdir(exist_ok=True,parents=True)
    frames,ann=out/'frames',out/'annotated'
    frames.mkdir(exist_ok=True)
    ann.mkdir(exist_ok=True)
    composite,dropout=defaultdict(list),defaultdict(list)
    with (out/'pairs.jsonl').open('w',encoding='utf-8') as log:
        for gi,(g,conditions) in enumerate(by_group.items()):
            clear=conditions['clear']
            rgb,depth,labels,k=packet(clear['image_path'])
            candidates=[other for other in train if other!=g]
            for mi,(mode,physical) in enumerate(conditions.items()):
                if mode=='clear':
                    continue
                rng=np.random.default_rng([20261206,int(g.rsplit('-',1)[1]),mi])
                other=candidates[int(rng.integers(len(candidates)))]
                donor=by_group[other][mode]
                donor_clear=by_group[other]['clear']
                dc_rgb,dc_z,dc_labels,_=packet(donor_clear['image_path'])
                d_rgb,d_z,d_labels,d_k=packet(donor['image_path'])
                footprint=projected_mask(donor,plans[donor['episode_id']],d_labels,d_k,offset)
                silhouette=dc_labels==11
                actual=silhouette&(d_labels!=11)
                estimated=silhouette&footprint
                union=(actual|estimated).sum()
                shape_iou=float((actual&estimated).sum()/union) if union else 1.
                matrix=template_transform(dc_labels,labels)
                mask=warp(footprint.astype(np.uint8),matrix).astype(bool)
                target=labels==11
                visible=target&~mask
                fraction=float(visible.sum()/target.sum())
                image=rgb.copy()
                image[mask]=warp(d_rgb,matrix)[mask]
                z=depth.copy()
                ratio=float(surface_distance(depth,labels)/surface_distance(dc_z,dc_labels))
                transferred=warp(d_z,matrix)*ratio
                transferred[(transferred<config['near_m'])|(transferred>config['far_m'])]=np.nan
                z[mask]=transferred[mask]
                rim=cv2.morphologyEx(mask.astype(np.uint8),cv2.MORPH_GRADIENT,np.ones((3,3),np.uint8)).astype(bool)
                z[rim]=np.nan
                semantic=labels.copy()
                semantic[mask]=12 if mode.startswith('person_') else 0
                ref=dict(mode=mode,target_pixels=int(visible.sum()),target_box_xyxy=bbox(visible))
                people=predict(session,image,config['yolo_confidence'])
                selected,status=select_target(people,semantic,ref)
                points=people[selected][2] if selected is not None else None
                features,uv,present=extract(points,z,k,mount,config['keypoint_threshold'],(config['near_m'],config['far_m']))
                leg,mean=None,None
                if points is not None:
                    _,raw,valid,mean,_,_=feature_vector(z,k,points,people[selected][0],offset,config['keypoint_threshold'])
                    if valid:
                        leg=raw
                key='math-'+physical['episode_id']
                path=frames/(key+'.png')
                draw=ann/(key+'.jpg')
                if not(cv2.imwrite(str(path),image) and cv2.imwrite(str(draw),overlay(image,ref,people,selected,status,fraction))):
                    raise IOError(path)
                np.savez_compressed(path.with_suffix('.npz'),depth_m=z,k=k,labels=semantic,occluder_mask=mask)
                row_idx=clear['index']
                nodes,lost,no_z=drop_nodes(original['features'][row_idx],original['features'][donor_clear['index']],
                                           original['features'][donor['index']],donor['status']=='matched')
                sim_uv=original['uv_valid'][row_idx]&~lost
                for store,name,vec,valid_uv,usable,matched,img in (
                    (composite,key,features,uv,present.any(),selected is not None,path.relative_to(HERE).as_posix()),
                    (dropout,'nodes-'+physical['episode_id'],nodes,sim_uv,(nodes[:,2]>=.70).any(),
                     clear['status']=='matched' and donor['status']=='matched',clear['image_path'])):
                    fields=dict(episode_id=name,physical_peer=physical['episode_id'],donor_id=donor['episode_id'],
                                source_id=clear['episode_id'],split_group=g,split=clear['split'],mode=mode,
                                features=vec.ravel(),uv_valid=valid_uv,matched=matched,usable=usable,image_path=img,
                                ground_truth_xy=clear['ground_truth_xy'],ground_truth_distance_m=clear['ground_truth_distance_m'])
                    for k0,v in fields.items():
                        store[k0].append(v)
                composite['leg_center_xy'].append(leg if leg is not None else [np.nan]*2)
                composite['keypoint_mean_xy'].append(mean if mean is not None else [np.nan]*2)
                dropout['dropped_pose'].append(lost)
                dropout['dropped_depth'].append(no_z)
                log.write(json.dumps(dict(episode_id=key,mode=mode,split=clear['split'],split_group=g,
                    source_id=clear['episode_id'],donor_id=donor['episode_id'],donor_split=donor['split'],
                    physical_peer=physical['episode_id'],image_path=path.relative_to(HERE).as_posix(),
                    depth_packet=path.with_suffix('.npz').relative_to(HERE).as_posix(),
                    annotated_path=draw.relative_to(HERE).as_posix(),
                    original_rgb=clear['image_path'],physical_rgb=physical['image_path'],donor_rgb=donor['image_path'],
                    visible_fraction=fraction,physical_visible_fraction=physical['visible_area_ratio'],
                    donor_shape_iou=shape_iou,affine=matrix.tolist(),depth_scale=ratio,status=status,
                    selected_index=selected,physical_status=physical['status'],ground_truth_xy=clear['ground_truth_xy'],
                    ground_truth_distance_m=clear['ground_truth_distance_m'],dropped_nodes=np.flatnonzero(lost).tolist(),
                    lost_depth=np.flatnonzero(no_z).tolist(),
                    detections=[dict(box_xyxy=b.tolist(),score=s,keypoints_uvc=p.tolist()) for b,s,p in people]),
                    allow_nan=False)+'\n')
            if (gi+1)%10==0:
                print(f'{gi+1}/{len(by_group)} physical pose groups transferred',flush=True)
    for name,store in [('rgbd119',composite),('node_dropout119',dropout)]:
        assert len(store['features'])==len(rows)-len(by_group)
        assert np.isfinite(store['features']).all()
        np.savez_compressed(out/(name+'.npz'),**store,coco_order=COCO,channels=CHANNELS,
                            pose_model_sha256=digest,position_reference='full_mesh_base_link_xy_bounds_center')


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--source',type=Path,default=HERE/'results')
    parser.add_argument('--output',type=Path,default=DIR/'results')
    parser.add_argument('--dml',type=int)
    args=parser.parse_args()
    main(args.source,args.output,args.dml)

