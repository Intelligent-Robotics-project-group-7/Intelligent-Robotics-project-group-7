"""Verify the archived augmentations and render paired previews of the captured frames."""
import argparse
from collections import Counter
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from matplotlib.figure import Figure

from mixed import ALLOCATIONS, BASE, HERE, LAYERS, LIMITS, OUT, ROOT
from generate import read_jsonl, COCO, CHANNELS, EXPECTED
sys.path.insert(0,str(HERE))
from review import focus

NAMES={
    'head_only':'Head only', 'partial_head':'Partial head', 'one_wrist_hand':'One wrist / hand',
    'one_forearm':'One forearm', 'one_lower_leg':'One lower leg', 'one_ankle':'One ankle',
    'two_ankles':'Both ankles', 'torso_sliver':'Small torso strip',
}


def stat(mask, data):
    valid = data['visible_pixels']>0
    size=int(mask.sum())
    area=data['visible_area_ratio'][mask]*100
    return dict(frames=size,visible=int((valid&mask).sum()),
                person_box=int(((data['person_boxes']>0)&mask).sum()),
                matched=int((data['matched']&mask).sum()),pose_usable=int((data['usable']&mask).sum()),
                any_depth=int((data['features'][:,6::7].any(1)&mask).sum()),
                visible_percent_points=np.quantile(area,[0,.10,.50,.90,1.]).tolist(),
                statuses=dict(Counter(data['status'][mask].tolist())))


def plot(report,path):
    fig=Figure(figsize=(9,4.8),layout='constrained')
    ax=fig.subplots()
    entries=list(report['severity'].items())
    names=[k.capitalize() for k,_ in entries]
    size=np.arange(len(names))
    ax.bar(size-.23,[100*r['person_box']/r['frames'] for _,r in entries],width=.23, label='Any person box',color='#718db3')
    ax.bar(size,[100*r['matched']/r['frames'] for _,r in entries],width=.23,label='Target matched',color='#34516d')
    ax.bar(size+.23,[100*r['any_depth']/r['frames'] for _,r in entries],width=.23,label='At least one valid joint depth',color='#9db88d')
    ax.set(xticks=size,xticklabels=names,ylim=(0,106),ylabel='Frames (%)',title='YOLO26x-Pose across synthetic occlusion severities')
    ax.legend(loc='lower left')
    ax.grid(axis='y',alpha=.20)
    ax.set_axisbelow(True)
    fig.savefig(path,dpi=155)


def render_preview(rows,data,output):
    sample=[]
    for layer in LAYERS[:3]:
        for typ in ('box','door_left','person_left'):
            ids=np.flatnonzero((data['severity']==layer)&(data['mode']==typ)&data['matched'])
            if len(ids)==0:
                continue
            sample.append(rows[ids[len(ids)//2]])
    for mode in NAMES:
        ids=np.flatnonzero((data['mode']==mode)&(data['visible_pixels']>0))
        fraction=data['visible_area_ratio'][ids]
        if len(fraction):
            sample.append(rows[ids[np.argsort(fraction)[len(ids)//2]]])
    tiles=[]
    for row in sample:
        source=ROOT/row['source_rgb']
        with np.load(source.with_suffix('.npz')) as p:
            y,x=np.where(p['labels']==11)
        box=(x.min(),y.min(),x.max()+1,y.max()+1)
        panel={**row,'mode':NAMES.get(row['type'],row['severity']+' / '+row['type'])}
        occluded=focus(panel,box,width=284,height=212)
        clear=dict(panel,annotated_path=str(source),mode='Clear control',visible_area_ratio=1.,status='original')
        pristine=focus(clear,box,width=284,height=212)
        tiles.append(np.hstack((pristine,occluded)))
    while len(tiles)%2:
        tiles.append(np.zeros_like(tiles[0]))
    if not cv2.imwrite(str(output),np.vstack([np.hstack(tiles[i:i+2]) for i in range(0,len(tiles),2)])):
        raise OSError(output)


def compare_calibration():
    ini=HERE/'results'
    dest=HERE/'math_occlusion/results'
    rows=read_jsonl(dest/'pairs.jsonl')
    donors={r['episode_id']:r for r in read_jsonl(ini/'frames.jsonl')}
    report={}
    for mode in sorted({r['mode'] for r in rows}):
        subset=[r for r in rows if r['mode']==mode]
        for r in subset:
            original=donors[r['physical_peer']]
            donor=donors[r['donor_id']]
            assert donors[r['source_id']]['split_group']!=donor['split_group'] and donor['split']=='train'
            assert np.allclose(r['ground_truth_xy'],original['ground_truth_xy'],atol=1e-5)
            for k in ('image_path','depth_packet','annotated_path'):
                assert (HERE/r[k]).exists()
        report[mode]=dict(pairs=len(subset),physical_matched=sum(r['physical_status']=='matched' for r in subset),
                          synthetic_matched=sum(r['status']=='matched' for r in subset),
                          agreement=sum((r['physical_status']=='matched')==(r['status']=='matched') for r in subset),
                          median_template_shape_iou=float(np.median([r['donor_shape_iou'] for r in subset])),
                          median_visibility_difference_pct=float(np.median([abs(r['visible_fraction']-r['physical_visible_fraction'])*100
                                                                            for r in subset])))
    (dest/'calibration_report.json').write_text(json.dumps(report,indent=2))


def finish(partial=False):
    directories=sorted(path.parent for path in OUT.glob('shard_*/complete.json'))
    if not partial and len(directories)!=56:
        raise ValueError(f'{len(directories)} of 56 shards completed')
    arrays=[]
    rows=[]
    src=BASE/'dataset119_gaussian.npz'
    with np.load(src,allow_pickle=False) as raw:
        source_ids,source_splits,source_images=(raw[k] for k in ('episode_id','split','image_path'))
    for folder in directories:
        with np.load(folder/'dataset119.npz',allow_pickle=False) as p:
            arrays.append(dict(p))
        rows.extend(read_jsonl(folder/'frames.jsonl'))
    data={k:np.concatenate([a[k] for a in arrays]) for k in arrays[0]}
    n=len(rows)
    assert n==len(directories)*360 and len(np.unique(data['source_id']))==n
    assert data['features'].shape==(n,119) and np.isfinite(data['features']).all()
    np.testing.assert_array_equal(np.bincount(data['body_yaw_deg']),np.full(360,len(directories)))
    np.testing.assert_array_equal(source_ids[data['source_index']],data['source_id'])
    np.testing.assert_array_equal(source_splits[data['source_index']],data['split'])
    np.testing.assert_allclose(np.linalg.norm(data['ground_truth_xy'],axis=1),data['ground_truth_distance_m'])
    assert np.all(~data['usable'] | data['matched']) and np.all(data['features'][~data['matched']]==0)
    bank=read_json(OUT/'fixture_sources.json')+read_json(OUT.parent/'extreme_20160/physical_templates.json')
    donor_records={r['episode_id']:r for r in read_jsonl(HERE/'results/frames.jsonl')}
    bank_ids={r['id'] for r in bank}
    for i,row in enumerate(rows):
        assert row['episode_id']==data['episode_id'][i] and row['source_rgb']==source_images[data['source_index'][i]]
        assert all((HERE/row[k]).exists() for k in ('image_path','depth_packet','annotated_path'))
        assert row['donor_id'] in bank_ids and donor_records[row['donor_id']]['split']=='train'
        if row['type'] not in NAMES and row['type'] not in ('head_screen','torso_band','legs_only','angled_panel'):
            affine=row['affine']
            assert np.isclose(affine[1][2],240*(1-affine[1][1]))
            assert np.isclose(row['depth_scale'],1/affine[1][1])
    summary=dict(shards=len(directories),frames=n,angle_count=360,per_angle=len(directories),
                 reused_extreme_frames=sum(r.get('reused',False) for r in rows),
                 splits=dict(Counter(data['split'].tolist())),severity={},types={})
    for index,layer in enumerate(LAYERS):
        mask=data['severity']==layer
        assert mask.sum()==ALLOCATIONS[index]*len(directories)
        if index<3:
            lo,hi=LIMITS[index]
            area=data['visible_area_ratio'][mask]
            assert np.all((lo-.005<=area)&(area<=hi+.005))
        summary['severity'][layer]=stat(mask,data)
    for mode in np.unique(data['mode']):
        mask=data['mode']==mode
        summary['types'][mode]=stat(mask,data)
    summary['distinct_physical_templates']=len(np.unique(data['donor_id']))
    summary['visible_frames_without_target_match']=int(((data['visible_pixels']>0)&~data['matched']).sum())
    summary['no_usable_pose']=int((~data['usable']).sum())
    summary['zero_visible_pixels']=int((data['visible_pixels']==0).sum())
    suffix='_partial' if partial else ''
    if not partial:
        np.savez_compressed(OUT/'dataset119.npz',**data,coco_order=COCO,channels=CHANNELS,
                            pose_model_sha256=EXPECTED,position_reference='full_mesh_base_link_xy_bounds_center')
    (OUT/f'summary{suffix}.json').write_text(json.dumps(summary,indent=2))
    plot(summary,OUT/f'detection_by_severity{suffix}.png')
    render_preview(rows,data,OUT/f'original_and_occluded{suffix}.jpg')
    print(json.dumps(summary['severity']))


def read_json(path):
    return json.loads(path.read_text())


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--partial',action='store_true')
    parser.add_argument('--calibration',action='store_true')
    args=parser.parse_args()
    if args.calibration:
        compare_calibration()
    else:
        finish(args.partial)

