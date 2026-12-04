"""Fit controlled MLP-B comparisons with and without additional unobstructed near scenes."""

import argparse
import json
import sys

import numpy as np
import torch

from collect_near import OUT
from compare_retrained import predict
from prepare import ROOT, COCO, CHANNELS, read_jsonl
from train import ARCHITECTURES, fit_scaler, standardize, train_one

sys.path.insert(0,str(ROOT/'occlusion_fixed_main_v1'))
from compare_body_center_distance import evaluate
from scenes import rotation, transform

BASE=ROOT/'mlp119/edge_retrain_B'
NEAR_MULTIPLIER=3
NAMES=('wide_control','wide_near')


def load(path):
    with np.load(path,allow_pickle=False) as archive:
        return dict(archive)


def wide_center_labels():
    source=load(BASE/'dataset119_edge_mix.npz')
    synthetic=load(ROOT/'occlusion_fixed_main_v1/math_occlusion/mixed_20160_grounded/dataset119.npz')
    ymap={episode:label for episode,label in zip(synthetic['source_id'],synthetic['ground_truth_xy'],strict=True)}
    pending=[i for i,key in enumerate(source['episode_id']) if key not in ymap]
    assert len(pending)==3600
    static={}
    with np.load(ROOT/'assets/stand.npz',allow_pickle=False) as mesh:
        verts,hips=mesh['vertices'],mesh['joints'][11:13]
    for i in pending:
        source_folder=(ROOT/source['image_path'][i]).parents[1]
        if source_folder not in static:
            refs=read_jsonl(source_folder/'reference.jsonl')
            plans=read_jsonl(source_folder/'plan.jsonl')
            static[source_folder]=({r['episode_id']:r for r in refs},
                                   {r['episode_id']:r for r in plans})
        key=source['episode_id'][i]
        refs,plans=static[source_folder]
        base=refs[key]['base_pose_world']
        body=plans[key]['person_pose_world']
        orientation=rotation(base[3])
        np.testing.assert_allclose(((transform(hips,body)-base[:3])@orientation).mean(0)[:2],
                                   source['ground_truth_xy'][i],atol=1e-6,rtol=0)
        world=(transform(verts,body)-base[:3])@orientation
        ymap[key]=(world[:,:2].max(0)+world[:,:2].min(0))/2
    source['ground_truth_xy']=np.array([ymap[k] for k in source['episode_id']])
    assert np.isfinite(source['ground_truth_xy']).all()
    source['position_reference']='full_mesh_base_link_xy_bounds_center'
    np.savez_compressed(OUT/'wide_reference.npz',**source)
    print('Established full-body-center labels for all wide control scenes',flush=True)


def split_rows(table,part):
    return np.flatnonzero((table['split']==part)&table['usable'])


def sample(tables,part):
    columns=('features','uv_valid','ground_truth_xy')
    rows=[np.tile(split_rows(table,part),repeat) for table,repeat in tables]
    return tuple(np.concatenate([table[key][pick] for (table,_),pick in zip(tables,rows,strict=True)])
                 for key in columns)


def fit(name,epochs):
    torch.set_num_threads(2)
    wide=load(OUT/'wide_reference.npz')
    near=load(OUT/'dataset119.npz')
    training=[(wide,1)]
    if name=='wide_near':
        training.append((near,NEAR_MULTIPLIER))
    validation=[(wide,1),(near,NEAR_MULTIPLIER)]
    x,uv,y=sample(training,'train')
    vx,vuv,vy=sample(validation,'validation')
    stats=fit_scaler(x,uv)
    x=standardize(x,uv,*stats)
    vx=standardize(vx,vuv,*stats)
    model,curve,best=train_one('B',(torch.from_numpy(x),torch.tensor(y,dtype=torch.float32)),
                                (torch.from_numpy(vx),torch.tensor(vy,dtype=torch.float32)),epochs,42)
    scaler={key:torch.from_numpy(a) for key,a in zip(('mean','scale','available'),stats,strict=True)}
    torch.save(dict(widths=ARCHITECTURES['B'],state_dict=model.state_dict(),scaler=scaler,
                    coco_order=COCO,channels=CHANNELS),OUT/(name+'.pt'))
    row=dict(train_draws=len(y),validation_draws=len(vy),best_epoch=best,curve=curve)
    (OUT/(name+'_fit.json')).write_text(json.dumps(row,indent=2),encoding='utf-8')
    print(name,len(y),best,flush=True)


def comparison():
    torch.set_num_threads(2)
    near=load(OUT/'dataset119.npz')
    wide=load(OUT/'wide_reference.npz')
    methods=dict(old_edge_mlp=BASE/'mlp_B.pt',**{name:OUT/(name+'.pt') for name in NAMES})
    metrics={}
    for kind,table in [('near',near),('wide',wide)]:
        truth=table['ground_truth_xy']
        test=table['split']=='test'
        predictions={name:predict(weights,table['features'],table['uv_valid'],table['usable'])
                     for name,weights in methods.items()}
        predictions['keypoint_mean']=table['keypoint_mean_xy']
        predictions['leg_center']=np.where(table['raw_valid'][:,None],table['raw_xy'],np.nan)
        subsets={kind+'_test':test}
        if kind=='near':
            camera=table['distance_m']
            for lo,hi in [(.85,1.20),(1.20,1.65),(1.65,2.15)]:
                subsets[f'camera_forward_{lo:.2f}_{hi:.2f}']=test&(camera>=lo)&(camera<hi)
            subsets['natural_crop']=test&~table['fully_in_frame']
            subsets['full_body']=test&table['fully_in_frame']
        for group,mask in subsets.items():
            paired=mask&np.isfinite(predictions['wide_near']).all(1)&np.isfinite(predictions['keypoint_mean']).all(1)
            metrics[group]=dict(all={n:evaluate(x,truth,mask) for n,x in predictions.items()},
                                keypoint_mean_paired={n:evaluate(x,truth,paired) for n,x in predictions.items()},
                                matched_target=int((mask&table['matched']).sum()))
        np.savez_compressed(OUT/(kind+'_test_predictions.npz'),episode_id=table['episode_id'][test],
                            image_path=table['image_path'][test],truth_xy=truth[test],
                            **{key:value[test] for key,value in predictions.items()})
    report=dict(near_training_sampling_multiplier=NEAR_MULTIPLIER,
                choice='Same MLP-B, loss, seed and validation scenes. Near data added only to wide_near.',
                metrics=metrics)
    (OUT/'comparison.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    for group,v in metrics.items():
        print(group,{key:(row['predicted'],row['frames'],round(100*row.get('distance_mae_m',0),2))
                     for key,row in v['all'].items()},flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step',choices=('prepare','compare',*NAMES))
    parser.add_argument('--epochs',type=int,default=100)
    args=parser.parse_args()
    if args.step=='prepare':
        wide_center_labels()
    elif args.step=='compare':
        comparison()
    else:
        fit(args.step,args.epochs)

