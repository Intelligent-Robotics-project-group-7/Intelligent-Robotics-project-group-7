"""Verify paired captures, associate YOLO poses, retain every frame and its true mesh center."""
import argparse
from collections import Counter, defaultdict
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path[:0] = [str(ROOT), str(ROOT/'cv3/scripts'), str(ROOT/'mlp119')]
from collect import MODES
from features import feature_vector
from infer_training_frames import model_session, predict, iou
from prepare import CHANNELS, COCO, CameraMount, extract, read_jsonl
from scenes import rotation, transform

MODEL = ROOT.parent.parent/'treerobot-CV/downloads/phase2/models/yolo26x-pose.onnx'
BONES = [(5,6),(5,7),(7,9),(6,8),(8,10),(5,11),(6,12),(11,12),(11,13),(12,14),(13,15),(14,16)]
EXPECTED = '29d044a63d4d6dd4742e67b4467168fad3a5ad66a36dad3ab14b6d512ea88a1d'


def select_target(people, labels, ref):
    if not ref['target_pixels']:
        return None, 'target_invisible'
    if not people:
        return None, 'no_person_box'
    y,x = np.where(labels == 12)
    other = np.array([x.min(),y.min(),x.max()+1,y.max()+1]) if x.size else None
    candidates = []
    for index, (box, score, points) in enumerate(people):
        overlap = iou(np.asarray(ref['target_box_xyxy']), box)
        if overlap < .25:
            continue
        if other is not None:
            votes = Counter()
            for u,v,c in points:
                if c >= .70 and 0 <= u < labels.shape[1] and 0 <= v < labels.shape[0]:
                    votes[int(labels[int(v),int(u)])] += 1
            if overlap <= iou(other,box) or votes[11] < 2 or votes[11] <= votes[12]:
                continue
        candidates.append((overlap, score, index))
    if not candidates:
        return None, 'unconfirmed_target' if other is not None else 'unmatched_person_box'
    return max(candidates)[2], 'matched'


def overlay(rgb, ref, people, selected, status, fraction):
    out = rgb.copy()
    for index,(box,score,points) in enumerate(people):
        color = (80,210,110) if index == selected else (55,150,245)
        p = np.rint(box).astype(int)
        cv2.rectangle(out,tuple(p[:2]),tuple(p[2:]),color,1)
        for a,b in BONES:
            if min(points[a,2],points[b,2]) >= .70:
                cv2.line(out,tuple(points[a,:2].astype(int)),tuple(points[b,:2].astype(int)),color,2)
        for u,v,c in points:
            if c >= .70:
                cv2.circle(out,(int(u),int(v)),2,color,-1)
    cv2.rectangle(out,(0,0),(639,26),(27,31,36),-1)
    cv2.putText(out,f"{ref['mode']}   {status}   visible area {fraction:.0%}",(7,18),
                cv2.FONT_HERSHEY_SIMPLEX,.52,(250,250,250),1,cv2.LINE_AA)
    return out


def run(dirs, output, device, expected_groups, first_groups=None, dynamic=False):
    digest = hashlib.sha256(MODEL.read_bytes()).hexdigest()
    mesh_hash = hashlib.sha256((ROOT/'assets/stand.dae').read_bytes()).hexdigest()
    if digest != EXPECTED:
        raise ValueError('YOLO checkpoint differs from previous experiment')
    session = model_session(MODEL,device)
    mesh = np.load(ROOT/'assets/stand.npz')
    output.mkdir(exist_ok=True)
    ann = output/'annotated'
    ann.mkdir(exist_ok=True)
    al = defaultdict(list)
    cover = defaultdict(Counter)
    ids, groups = set(), defaultdict(list)
    clips = defaultdict(list)
    tiles = {}
    with (output/'frames.jsonl').open('w',encoding='utf-8') as log:
        for directory in dirs:
            manifest = (directory/'input_hashes.txt').read_text()
            if digest not in manifest or mesh_hash not in manifest:
                raise ValueError('Rendered source hashes differ')
            folder = directory/'frames'
            camera = json.loads((directory/'experiment.json').read_text())['camera']
            mount = CameraMount(camera['origin_base_m'])
            plans = {r['episode_id']:r for r in read_jsonl(folder/'plan.jsonl')}
            refs = read_jsonl(folder/'reference.jsonl')
            if first_groups is not None:
                refs = refs[:first_groups*len(MODES)]
            for i, ref in enumerate(refs,1):
                episode = ref['episode_id']
                if episode in ids:
                    raise ValueError(f'Duplicate episode {episode}')
                ids.add(episode)
                plan = plans[episode]
                mode,group = ref['mode'],plan['split_group']
                name = f"{i:05d}_{mode}_{ref['timestamp_ns']}"
                path = folder/'examples'/(name+'.png')
                rgb = cv2.imread(str(path))
                with np.load(path.with_suffix('.npz')) as packet:
                    depth,labels,k = (packet[field] for field in ('depth_m','labels','k'))
                assert rgb.shape == (480,640,3) and depth.shape == labels.shape == (480,640)
                assert np.array_equal(k,ref['camera_intrinsics']) and ref['semantic_offset_ns']==0
                assert abs(ref['odom_offset_ns']) <= 20_000_000 and ref['fully_in_frame']
                pixels = int((labels==11).sum())
                assert pixels == ref['target_pixels']
                if mode == 'clear':
                    assert pixels > 0
                    control = (group,pixels,plan['person_pose_world'])
                assert (control[0],control[2]) == (group,plan['person_pose_world'])
                fraction = pixels / control[1]
                if fraction > 1.03:
                    raise ValueError(f'Unexpected target silhouette area {fraction:.3f} in {episode}')
                people = predict(session,rgb,camera['yolo_confidence'])
                selected,status = select_target(people,labels,ref)
                pose = people[selected][2] if selected is not None else None
                features,uv_valid,pose_valid = extract(pose,depth,k,mount,camera['keypoint_threshold'],
                                                       (camera['near_m'],camera['far_m']))
                leg,mean = None,None
                if pose is not None:
                    _, raw, valid, mean, _, _ = feature_vector(depth,k,pose,people[selected][0],
                                                               camera['origin_base_m'],camera['keypoint_threshold'])
                    if valid:
                        leg = raw
                base = ref['base_pose_world']
                axes = rotation(base[3])
                body = plan['person_pose_world']
                vertices = (transform(mesh['vertices'],body)-base[:3]) @ axes
                hips = (transform(mesh['joints'][11:13],body)-base[:3]) @ axes
                np.testing.assert_allclose(hips.mean(0)[:2],ref['ground_truth_xy'],atol=1e-6,rtol=0)
                low,high = vertices[:,:2].min(0),vertices[:,:2].max(0)
                xy = (low+high)/2
                distance = float(np.linalg.norm(xy))
                image_path = path.relative_to(HERE).as_posix()
                annotated = ann/(episode+'.jpg')
                view = overlay(rgb,ref,people,selected,status,min(1.,fraction))
                if not cv2.imwrite(str(annotated),view):
                    raise OSError(annotated)
                if mode not in tiles:
                    tiles[mode] = cv2.resize(view,(320,240),interpolation=cv2.INTER_AREA)
                row = dict(episode_id=episode,split_group=group,split=ref['split'],mode=mode,
                           image_path=image_path,depth_packet=path.with_suffix('.npz').relative_to(HERE).as_posix(),
                           annotated_path=annotated.relative_to(HERE).as_posix(),timestamp_ns=ref['timestamp_ns'],
                           body_yaw_deg=ref['body_yaw_deg'],bearing_deg=ref['bearing_deg'],
                           camera_forward_m=ref['distance_m'],status=status,selected_index=selected,
                           detections=[dict(box_xyxy=b.tolist(),score=s,keypoints_uvc=p.tolist()) for b,s,p in people],
                           ground_truth_xy=xy.tolist(),ground_truth_distance_m=distance,
                           pelvis_xy=ref['ground_truth_xy'],mesh_bounds_xy=[low.tolist(),high.tolist()],
                           target_pixels=pixels,control_pixels=control[1],visible_area_ratio=fraction,
                           ground_truth_visibility=ref['ground_truth_visibility'],base_pose_world=base)
                if dynamic:
                    row.update({key:ref[key] for key in ('clip_id','sequence_frame','elapsed_sim_s','blocker_speed_base_y_m_s')})
                    clips[row['clip_id']].append(row)
                log.write(json.dumps(row,allow_nan=False)+'\n')
                for field, val in dict(episode_id=episode,split_group=group,split=ref['split'],mode=mode,
                                       features=features.ravel(),uv_valid=uv_valid,usable=bool(pose_valid.any()),
                                       matched=selected is not None,ground_truth_xy=xy,ground_truth_distance_m=distance,
                                       image_path=image_path,status=status,visible_area_ratio=fraction,
                                       leg_center_xy=leg if leg is not None else [np.nan]*2,
                                       keypoint_mean_xy=mean if mean is not None else [np.nan]*2).items():
                    al[field].append(val)
                groups[group].append(mode)
                cover[mode].update(frames=1, visible=pixels>0, person_box=bool(people),
                                   confirmed=selected is not None,usable=bool(pose_valid.any()),
                                   depth=bool(features[:,6].any()),full_hide=pixels==0)
                if i%100==0:
                    print(directory.name,i,flush=True)
    modes = ('clear','moving_box','moving_person') if dynamic else MODES
    if dynamic:
        if len(clips)!=expected_groups:
            raise ValueError('Missing crossing sequences')
        for clip, sequence in clips.items():
            fractions = np.array([r['visible_area_ratio'] for r in sequence])
            stamps = np.array([r['timestamp_ns'] for r in sequence])
            if (fractions.min()>.80 or fractions[-1]<.98 or np.any(np.diff(stamps)<=0)
                    or sequence[-1]['elapsed_sim_s']<4.3):
                raise ValueError(f'Incomplete crossing or recovery in {clip}')
        with (output/'clips.json').open('w') as stream:
            json.dump({clip:dict(frames=len(seq),minimum_visible_fraction=min(r['visible_area_ratio'] for r in seq),
                                 final_visible_fraction=seq[-1]['visible_area_ratio'],
                                 max_frame_interval_s=max(np.diff([r['timestamp_ns'] for r in seq]))/1e9)
                       for clip,seq in clips.items()},stream,indent=2)
    else:
        if len(groups)!=expected_groups or not all(tuple(m)==MODES for m in groups.values()):
            raise ValueError('Missing scene groups or conditions')
        assert len(ids) == expected_groups*len(MODES)
    np.savez_compressed(output/'dataset119.npz',**al,coco_order=COCO,channels=CHANNELS,
                        pose_model_sha256=digest,position_reference='full_mesh_base_link_xy_bounds_center')
    for mode in modes:
        fractions = np.array(al['visible_area_ratio'])[np.array(al['mode'])==mode]
        cover[mode]['median_visible_fraction']=float(np.median(fractions))
    report = dict(groups=len(groups),frames=len(ids),model_sha256=digest,conditions=cover,
                  status_counts=dict(Counter(al['status'])),association='Box IoU >= .25. With a visible second person also require target IoU > distractor IoU and at least two confident points on target, more than on distractor.')
    (output/'summary.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    if dynamic:
        examples = []
        for seq in clips.values():
            middle = int(np.argmin([r['visible_area_ratio'] for r in seq]))
            examples.append(np.hstack([cv2.resize(cv2.imread(str(HERE/seq[i]['annotated_path'])),(320,240))
                                       for i in (0,middle,len(seq)-1)]))
        contact = np.vstack(examples)
    else:
        contact = np.vstack([np.hstack([tiles[m] for m in MODES[i:i+4]]) for i in range(0,len(MODES),4)])
    if not cv2.imwrite(str(output/'preview.jpg'),contact):
        raise IOError('Preview write failed')
    print(json.dumps(report),flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('dirs',nargs='+',type=Path)
    parser.add_argument('--output',type=Path,default=HERE/'results')
    parser.add_argument('--dml',type=int)
    parser.add_argument('--groups',type=int,default=60)
    parser.add_argument('--first-groups',type=int)
    parser.add_argument('--dynamic',action='store_true')
    args = parser.parse_args()
    run([d.resolve() for d in args.dirs],args.output.resolve(),args.dml,args.groups,args.first_groups,args.dynamic)

