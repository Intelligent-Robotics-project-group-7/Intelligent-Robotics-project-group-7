"""Apply varied physical-derived synthetic occlusion to every archived clear RGB-D scene."""
import argparse
from collections import Counter, defaultdict
from functools import lru_cache
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

from extreme import (BASE, CFG, DIR, HERE, MODEL, EXPECTED, MODES, MOUNT, OFFSET, OUT as EXTREME,
                     ROOT, camera_project, make_opening, sample_screen)
from generate import (bbox, extract, model_session, overlay, packet, predict, projected_mask,
                      read_jsonl, rotation, select_target, surface_distance, transform)

OUT = DIR/'mixed_20160_grounded'
LAYERS = ('light', 'moderate', 'severe', 'extreme')
LIMITS = ((.70,.95),(.40,.70),(.10,.40))
ALLOCATIONS = (108,117,90,45)
BANNED = {'clear','full_screen','person_center'}
ELEVATED = {'head_screen','torso_band','legs_only'}
SEED = 20261208


def freeze_bank():
    lookup = defaultdict(dict)
    rows = read_jsonl(HERE/'results/frames.jsonl')
    for r in rows:
        if r['split']=='train':
            lookup[r['split_group']][r['mode']]=r
    plans = {}
    for source in {(HERE/r['image_path']).parents[1] for r in rows}:
        plans.update({r['episode_id']:r for r in read_jsonl(source/'plan.jsonl')})
    catalog=[]
    for group, frames in sorted(lookup.items()):
        for mode,row in frames.items():
            if mode not in BANNED:
                catalog.append(dict(mode=mode,id=row['episode_id'],row=row,
                                    plan=plans[row['episode_id']],clear_path=frames['clear']['image_path']))
    return catalog


@lru_cache(maxsize=24)
def fixture(index):
    entry = BANK[index]
    row=entry['row']
    rgb,z,labels,k=packet(row['image_path'])
    _,cz,cl,_=packet(entry['clear_path'])
    mask=projected_mask(row,entry['plan'],labels,k,OFFSET)
    # Gazebo's occluders sit in front of the human. The silhouette itself is kept
    # when the physical render misses a few analytical edge pixels.
    if mask.sum()==0:
        raise ValueError(f"Empty fixture {entry['id']}")
    return rgb,z,mask,bbox(cl==11),float(surface_distance(cz,cl))


def warp(array,matrix,size):
    return cv2.warpAffine(array,matrix,size,flags=cv2.INTER_NEAREST)


def apply_fixture(rgb,z,labels,band,rng):
    x,y,xx,yy=bbox(labels==11)
    width,height=xx-x,yy-y
    center=np.array([(x+xx)/2,(y+yy)/2])
    target=labels[y:yy,x:xx]==11
    n=target.sum()
    lo,hi=LIMITS[band]
    desired=rng.uniform(lo+.012,hi-.012)
    best=None
    for _ in range(3):
        ti=int(rng.integers(len(BANK)))
        d_rgb,d_z,d_mask,db,anchor=fixture(ti)
        d_center=(db[:2]+db[2:])/2
        scale=height/(db[3]-db[1])
        scale*=rng.uniform(.82,1.60)
        base=center-d_center*scale
        elevated=BANK[ti]['mode'] in ELEVATED
        if not elevated:
            # Ground-plane pixels scale about the principal point with optical depth.
            base[1]=240*(1-scale)
        binary=d_mask.astype(np.uint8)
        for _ in range(16):
            shift=rng.normal(0, [.71*width,.27*height])
            if not elevated:
                shift[1]=0
            matrix=np.column_stack((np.eye(2)*scale,base+shift))
            local=matrix.copy()
            local[:,2]-=[x,y]
            visible=1-np.count_nonzero(warp(binary,local,(width,height))&target)/n
            error=abs(visible-desired)
            if lo <= visible < hi and (best is None or error<best[0]):
                best=(error,ti,matrix)
                if error < .055:
                    break
        if best is not None and best[0]<.07:
            break
    if best is None:
        # A physical panel with a random diagonal edge gives a bounded fallback.
        theta=rng.uniform(0,2*np.pi)
        py,px=np.indices(labels.shape)
        line=(px-x)*np.cos(theta)+(py-y)*np.sin(theta)
        cut=np.quantile(line[labels==11],1-desired)
        opening=line>cut
        t=int(rng.integers(len(SCREENS)))
        rgb,z,semantic,mask,factor=sample_screen(rgb,z,labels,opening,SCREEN_PIXELS[t],rng)
        return rgb,z,semantic,mask,dict(type='angled_panel',donor_id=SCREENS[t]['id'],depth_scale=factor)
    _,ti,matrix=best
    d_rgb,d_z,d_mask,_,anchor=fixture(ti)
    mask=warp(d_mask.astype(np.uint8),matrix,(640,480)).astype(bool)
    changed_rgb=rgb.copy()
    changed_rgb[mask]=warp(d_rgb,matrix,(640,480))[mask]
    changed_z=z.copy()
    scale=(float(surface_distance(z,labels)/anchor) if BANK[ti]['mode'] in ELEVATED
           else float(1/matrix[0,0]))
    proposal=warp(d_z,matrix,(640,480))*scale
    proposal[(proposal<CFG['near_m'])|(proposal>CFG['far_m'])]=np.nan
    changed_z[mask]=proposal[mask]
    rim=cv2.morphologyEx(mask.astype(np.uint8),cv2.MORPH_GRADIENT,np.ones((3,3),np.uint8))
    changed_z[rim!=0]=np.nan
    semantic=labels.copy()
    template=BANK[ti]
    semantic[mask]=12 if template['mode'].startswith('person_') else 0
    return changed_rgb,changed_z,semantic,mask,dict(type=template['mode'],donor_id=template['id'],
                                                     depth_scale=scale,affine=matrix.tolist())


def reused(shard):
    folder=EXTREME/f'shard_{shard:03}'
    if not (folder/'complete.json').is_file():
        return None, {}
    with np.load(folder/'dataset119.npz',allow_pickle=False) as p:
        data=dict(p)
    rows=read_jsonl(folder/'frames.jsonl')
    return data,{r['source_id']:(i,r) for i,r in enumerate(rows)}


def create_shard(shard,run,clean,session,mesh):
    dest=OUT/f'shard_{shard:03}'
    dest.mkdir(exist_ok=True)
    if (dest/'complete.json').is_file():
        return
    for name in ('frames','annotated'):
        (dest/name).mkdir(exist_ok=True)
    source=ROOT/'runs'/run/'continuous'
    references=read_jsonl(source/'reference.jsonl')
    plan=read_jsonl(source/'plan.jsonl')
    assert EXPECTED in (source.parent/'input_hashes.txt').read_text()
    rng=np.random.default_rng([SEED,shard])
    by_angle=rng.permutation(np.repeat(np.arange(4),ALLOCATIONS))
    cached,old=reused(shard)
    arrays=defaultdict(list)
    with (dest/'frames.jsonl').open('w',encoding='utf-8') as log:
        for j,(r,p) in enumerate(zip(references,plan,strict=True)):
            idx=shard*360+j
            assert r['episode_id']==p['episode_id']==clean['episode_id'][idx]
            angle=int(r['body_yaw_deg'])
            band=int(by_angle[angle])
            severity=LAYERS[band]
            local_rng=np.random.default_rng([SEED,shard,angle])
            ident=f'mix-{idx:05}'
            frame=dest/'frames'/(ident+'.png')
            drawn=dest/'annotated'/(ident+'.jpg')
            depth_path=frame.with_suffix('.npz')
            if band==3 and r['episode_id'] in old:
                oi,detail=old[r['episode_id']]
                fields={key:cached[key][oi] for key in ('features','uv_valid','matched','usable','status',
                        'visible_area_ratio','visible_pixels','ground_truth_xy','ground_truth_distance_m')}
                typ=str(cached['mode'][oi])
                rgb_path=detail['image_path']
                drawn_path=detail['annotated_path']
                packet_path=(HERE/rgb_path).with_suffix('.npz').relative_to(HERE).as_posix()
                extras=dict(type=typ,donor_id=detail['donor_id'],depth_scale=detail['depth_scale'],reused=True)
                detections=detail['detections']
                selected=detail['selected_index']
            else:
                clear_path=ROOT/str(clean['image_path'][idx])
                rgb=cv2.imread(str(clear_path))
                with np.load(clear_path.with_suffix('.npz')) as read:
                    z,labels,k=(read[key] for key in ('depth_m','labels','k'))
                assert r['target_pixels']==int((labels==11).sum()) and r['fully_in_frame']
                if band==3:
                    # Random category and left/right side. No requirement that the chosen limb be visible.
                    typ=MODES[int(local_rng.integers(len(MODES)))]
                    uv= camera_project(np.asarray(r['ground_truth_joints'],float)-OFFSET,k)
                    opening=make_opening(typ,labels,uv,local_rng,int(local_rng.integers(2)))
                    t=int(local_rng.integers(len(SCREENS)))
                    rgb,z,semantic,mask,factor=sample_screen(rgb,z,labels,opening,SCREEN_PIXELS[t],local_rng)
                    extras=dict(type=typ,donor_id=SCREENS[t]['id'],depth_scale=factor,reused=False)
                else:
                    rgb,z,semantic,mask,extras=apply_fixture(rgb,z,labels,band,local_rng)
                    typ=extras['type']
                visible=semantic==11
                n=int(visible.sum())
                fraction=n/r['target_pixels']
                if band!=3:
                    lo,hi=LIMITS[band]
                    if not lo-.005<=fraction<=hi+.005:
                        raise ValueError(f'{severity} target visibility drifted to {fraction}')
                ref=dict(mode=typ,target_pixels=n,target_box_xyxy=bbox(visible))
                people=predict(session,rgb,CFG['yolo_confidence'])
                selected,status=select_target(people,semantic,ref)
                pose=people[selected][2] if selected is not None else None
                feats,uv,present=extract(pose,z,k,MOUNT,CFG['keypoint_threshold'],(CFG['near_m'],CFG['far_m']))
                base=r['base_pose_world']
                body=p['person_pose_world']
                axes=rotation(base[3])
                verts=(transform(mesh['vertices'],body)-base[:3])@axes
                center=(verts[:,:2].min(0)+verts[:,:2].max(0))/2
                hips=(transform(mesh['hips'],body)-base[:3])@axes
                np.testing.assert_allclose(hips.mean(0)[:2],r['ground_truth_xy'],atol=1e-6,rtol=0)
                if not cv2.imwrite(str(frame),rgb,[cv2.IMWRITE_PNG_COMPRESSION,1]):
                    raise IOError(frame)
                if not cv2.imwrite(str(drawn),overlay(rgb,ref,people,selected,status,fraction)):
                    raise IOError(drawn)
                np.savez_compressed(depth_path,depth_m=z,k=k,labels=semantic,occluder_mask=mask)
                rgb_path=frame.relative_to(HERE).as_posix()
                drawn_path=drawn.relative_to(HERE).as_posix()
                packet_path=depth_path.relative_to(HERE).as_posix()
                fields=dict(features=feats.ravel(),uv_valid=uv,matched=selected is not None,usable=bool(present.any()),
                            status=status,visible_area_ratio=fraction,visible_pixels=n,ground_truth_xy=center,
                            ground_truth_distance_m=float(np.linalg.norm(center)))
                detections=[dict(box_xyxy=b.tolist(),score=s,keypoints_uvc=pts.tolist()) for b,s,pts in people]
            fields.update(episode_id=ident,source_id=r['episode_id'],source_index=idx,body_yaw_deg=angle,
                          image_path=rgb_path,mode=typ,severity=severity,split_group=clean['split_group'][idx],
                          split=p['split'],donor_id=extras['donor_id'],person_boxes=len(detections))
            for key,value in fields.items():
                arrays[key].append(value)
            summary=dict(episode_id=ident,source_id=r['episode_id'],source_rgb=clean['image_path'][idx],
                         source_yaw_deg=angle,split=p['split'],split_group=clean['split_group'][idx],severity=severity,
                         image_path=rgb_path,annotated_path=drawn_path,depth_packet=packet_path,
                         selected_index=selected,visible_pixels=int(fields['visible_pixels']),
                         visible_area_ratio=float(fields['visible_area_ratio']),status=str(fields['status']),
                         ground_truth_xy=np.asarray(fields['ground_truth_xy']).tolist(),
                         ground_truth_distance_m=float(fields['ground_truth_distance_m']),detections=detections,**extras)
            log.write(json.dumps(summary,allow_nan=False)+'\n')
    assert len(arrays['features'])==360 and set(arrays['body_yaw_deg'])==set(range(360))
    assert tuple(Counter(arrays['severity'])[k] for k in LAYERS)==ALLOCATIONS
    np.savez_compressed(dest/'dataset119.npz',**arrays)
    marker=dest/'complete.tmp'
    marker.write_text(json.dumps(dict(source=run,count=360,matched=int(sum(arrays['matched'])))))
    marker.replace(dest/'complete.json')
    print(f'{shard+1:02}/56 {run}: {sum(arrays["matched"])}/360 confirmed',flush=True)


def main(device,start,stop):
    global BANK,SCREENS,SCREEN_PIXELS
    OUT.mkdir(exist_ok=True)
    BANK=freeze_bank()
    SCREENS=json.loads((EXTREME/'physical_templates.json').read_text())
    SCREEN_PIXELS=[]
    for row in SCREENS:
        x,y,xx,yy=row['roi']
        im,z,_,_=packet(row['image'])
        SCREEN_PIXELS.append((im[y:yy,x:xx],z[y:yy,x:xx],row['depth_reference_m']))
    bank_path=OUT/'fixture_sources.json'
    if not bank_path.exists():
        bank_path.write_text(json.dumps([dict(id=t['id'],mode=t['mode'],source=t['row']['image_path']) for t in BANK],indent=2))
    assert hashlib.sha256(MODEL.read_bytes()).hexdigest()==EXPECTED
    with np.load(BASE/'dataset119_gaussian.npz',allow_pickle=False) as p:
        clean={k:p[k] for k in ('episode_id','image_path','split_group','split')}
        assert str(p['pose_model_sha256'])==EXPECTED
    with np.load(ROOT/'assets/stand.npz') as p:
        mesh=dict(vertices=p['vertices'],hips=p['joints'][11:13])
    runs=json.loads((BASE/'summary.json').read_text())['shards']
    cv2.setNumThreads(2)
    session=model_session(MODEL,device)
    for shard in range(start,stop):
        create_shard(shard,runs[shard],clean,session,mesh)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--dml',type=int,default=0)
    parser.add_argument('--start',type=int,default=0)
    parser.add_argument('--stop',type=int,default=56)
    options=parser.parse_args()
    main(options.dml,options.start,options.stop)

