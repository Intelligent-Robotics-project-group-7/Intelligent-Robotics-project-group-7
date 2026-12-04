"""Fit and compare pose-only localization models without simulator visibility inputs."""

import argparse
import json

import numpy as np
import torch

from render_laser import HERE, ROOT, predict
from compare_body_center_distance import evaluate
from train import ARCHITECTURES, COCO, CHANNELS, fit_scaler, standardize, train_one

OUT = HERE/'occlusion_refinement'
OLD = ROOT/'mlp119/edge_retrain_B/mlp_B.pt'
SYN = HERE/'math_occlusion/mixed_20160_grounded/dataset119.npz'
BASE = ROOT/'mlp119/gaussian_20160/dataset119_gaussian.npz'
COLS = ('features','uv_valid','usable','ground_truth_xy','split','split_group')
FITS = ('mixed_retained','mixed_masked','depth_residual')


def load(path,columns=None):
    with np.load(path,allow_pickle=False) as data:
        return {key:data[key] for key in (data.files if columns is None else columns)}


def tables():
    clear=load(BASE,(*COLS,'episode_id'))
    synth=load(SYN,(*COLS,'source_index','source_id','donor_id'))
    static=load(HERE/'results/dataset119.npz',(*COLS,'episode_id','mode','visible_area_ratio',
                                               'leg_center_xy','keypoint_mean_xy'))
    dynamic=load(HERE/'dynamic_results/dataset119.npz',(*COLS,'episode_id','mode','visible_area_ratio',
                                                        'leg_center_xy','keypoint_mean_xy'))
    take=synth['source_index']
    np.testing.assert_array_equal(clear['episode_id'][take],synth['source_id'])
    for key in ('split','split_group'):
        np.testing.assert_array_equal(clear[key][take],synth[key])
    clear['ground_truth_xy'][take]=synth['ground_truth_xy']
    excluded=np.unique(dynamic['split_group'])
    held_static=static['split']=='test'
    # Exclude every physical pose used in a crossing and all donor templates from
    # those poses. Real test scenes are never used for fitting, scaling or selection.
    donor_group=np.array(['-'.join(x.split('-',3)[:3]) for x in synth['donor_id']])
    assert all(key.count('-')==2 for key in excluded)
    train_masks=[clear['split']=='train', (synth['split']=='train')&~np.isin(donor_group,excluded),
                 (static['split']=='train')&~np.isin(static['split_group'],excluded)]
    train={c:np.concatenate([table[c][mask] for table,mask in zip((clear,synth,static),train_masks,strict=True)])
           for c in COLS}
    val=static['split']=='validation'
    val &= ~np.isin(static['split_group'],excluded)
    return train,static,dynamic,clear,val,held_static,[int(m.sum()) for m in train_masks]


def inputs(table,mode):
    x,uv=table['features'],table['uv_valid']
    if mode=='mixed_masked':
        nodes=x.reshape(-1,17,7)
        uv=uv & (nodes[:,:,2]>=.70)
        x=np.where(uv[...,None],nodes,0).reshape(-1,119)
    return x,uv


def depth_anchor(table):
    """Find the best-supported group of observed joint depths, then take its XY median."""
    points=table['features'].reshape(-1,17,7)
    anchors=np.full((len(points),2),np.nan,dtype=np.float32)
    count=np.zeros(len(points),dtype=int)
    for i,nodes in enumerate(points):
        supported=nodes[nodes[:,6]==1]
        if len(supported)<2:
            continue
        depth=supported[:,3]
        tolerance=np.maximum(.17,.05*depth)
        neighbors=abs(depth[:,None]-depth[None,:])<=tolerance[:,None]
        scores=neighbors @ supported[:,2]
        chosen=neighbors[np.argmax(scores)]
        if chosen.sum()>=2:
            count[i]=chosen.sum()
            anchors[i]=np.median(supported[chosen,4:6],axis=0)
    return anchors,count


def fit(name, epochs):
    torch.set_num_threads(2)
    train,static,_,_,val,_,counts=tables()
    a=depth_anchor(train)[0] if name=='depth_residual' else np.zeros((len(train['features']),2))
    b=depth_anchor(static)[0] if name=='depth_residual' else np.zeros((len(static['features']),2))
    mask=train['usable'] & np.isfinite(a).all(1)
    val=val & static['usable'] & np.isfinite(b).all(1)
    x,xv=inputs(train,name)
    z,zv=inputs(static,name)
    mean,scale,available=fit_scaler(x[mask],xv[mask])
    xt=standardize(x[mask],xv[mask],mean,scale,available)
    xv=standardize(z[val],zv[val],mean,scale,available)
    yt=(train['ground_truth_xy'][mask]-a[mask]).astype(np.float32)
    yv=(static['ground_truth_xy'][val]-b[val]).astype(np.float32)
    model,history,best=train_one('B',(torch.from_numpy(xt),torch.from_numpy(yt)),
                                  (torch.from_numpy(xv),torch.from_numpy(yv)),epochs,42)
    OUT.mkdir(exist_ok=True)
    torch.save(dict(state_dict=model.state_dict(),widths=list(ARCHITECTURES['B']),coco_order=list(COCO),
                    channels=list(CHANNELS),scaler=dict(mean=torch.from_numpy(mean),scale=torch.from_numpy(scale),
                    available=torch.from_numpy(available))),OUT/(name+'.pt'))
    (OUT/(name+'_fit.json')).write_text(json.dumps(dict(mode=name,training_frames=int(mask.sum()),
        collected_train_by_source=counts,validation_frames=int(val.sum()),best_epoch=best,history=history),indent=2))
    print(name,'train',int(mask.sum()),'validation',int(val.sum()),'epoch',best,flush=True)


def forecasts(table):
    outputs={}
    oldx,olduv=inputs(table,'mixed_retained')
    outputs['old_mlp']=predict(OLD,oldx,olduv,table['usable'])
    x,uv=inputs(table,'mixed_masked')
    outputs['old_mlp_masked']=predict(OLD,x,uv,table['usable'])
    for name in FITS[:2]:
        inputs_x,inputs_uv=inputs(table,name)
        outputs[name]=predict(OUT/(name+'.pt'),inputs_x,inputs_uv,table['usable'])
    anchors,count=depth_anchor(table)
    outputs['depth_anchor']=anchors
    predicted=predict(OUT/'depth_residual.pt',oldx,olduv,np.isfinite(anchors).all(1)&table['usable'])
    outputs['leg_center']=table.get('leg_center_xy',np.full_like(anchors,np.nan))
    outputs['keypoint_mean']=table.get('keypoint_mean_xy',np.full_like(anchors,np.nan))
    return outputs,predicted,count


def blend_anchor(outputs,correction,alpha,limit,fallback,anchor_type='depth_anchor'):
    anchor=outputs[anchor_type]
    distance=np.linalg.norm(correction,axis=1)
    factors=np.minimum(1,limit/np.maximum(distance,1e-9))*alpha
    final=anchor+correction*factors[:,None]
    if alpha==0:
        final=anchor.copy()
    valid=np.isfinite(final).all(1)
    final[~valid]=outputs[fallback][~valid]
    return final


def agree_with_original(candidate,old,support,tolerance,minimum):
    eligible=(support>=minimum)&(np.linalg.norm(candidate-old,axis=1)<=tolerance)
    return np.where(eligible[:,None],old,candidate)


def rank_score(position,truth,cohorts):
    # Measure range and XY on the same usable frames, with clear/occluded families equally weighted.
    result=[]
    for frames in cohorts:
        obs=evaluate(position,truth,frames)
        if obs['predicted']!=frames.sum():
            return float('inf')
        result.append((obs['mean_planar_error_m']+obs['distance_mae_m'])*.5)
    return float(np.mean(result))


def compare():
    torch.set_num_threads(2)
    train,static,dynamic,clear,validation,static_test,counts=tables()
    rows=[]
    with (HERE/'dynamic_results/frames.jsonl').open(encoding='utf-8') as stream:
        rows=[json.loads(line) for line in stream]
    np.testing.assert_array_equal(dynamic['episode_id'],[r['episode_id'] for r in rows])
    v,p,n=forecasts(static)
    trainable=validation&static['usable']
    cohorts=[trainable&(static['mode']=='clear'),trainable&(static['mode']!='clear')]
    assert all(mask.any() for mask in cohorts)
    # All parameters and the fallback are selected on static validation scenes only.
    winner=min(FITS[:2],key=lambda key:rank_score(v[key],static['ground_truth_xy'],cohorts))
    config=[]
    for alpha in (0.,.5,1.):
        for limit in (.05,.10,.20,.35,1.0):
            result=blend_anchor(v,p,alpha,limit,winner)
            for tolerance,minimum in [(0.,18),(.10,12),(.15,12),(.20,14)]:
                selected=agree_with_original(result,v['old_mlp'],n,tolerance,minimum)
                config.append((rank_score(selected,static['ground_truth_xy'],cohorts),alpha,limit,tolerance,minimum))
    val_score,alpha,limit,tolerance,minimum=min(config)
    choice=dict(alpha=alpha,limit_m=limit,agree_tolerance_m=tolerance,agree_minimum=minimum,
                fallback=winner,validation_score=val_score,
                comparison_score={key:rank_score(v[key],static['ground_truth_xy'],cohorts) for key in FITS[:2]})
    summary=dict(selection=choice,train_archive_frames=counts,groups={})
    for name,table,split in [('static',static,static_test),('dynamic',dynamic,np.ones(len(rows),bool)),
                              ('clear_corpus',clear,clear['split']=='test')]:
        o,p,n=forecasts(table)
        o['anchored_mlp']=blend_anchor(o,p,alpha,limit,winner)
        o['anchored_mlp']=agree_with_original(o['anchored_mlp'],o['old_mlp'],n,tolerance,minimum)
        o['selected_mixed_mlp']=o[winner]
        cohorts={name:split}
        if name!='clear_corpus':
            visible=table['visible_area_ratio']
            if name=='static':
                cohorts.update(static_clear=split&(table['mode']=='clear'),
                               static_occluded=split&(visible>0)&(visible<.98))
            if name=='dynamic':
                clips=np.asarray([r['clip_id'] for r in rows])
                clip=clips=='dynamic-38-box-+1'
                cohorts.update(clip44=clip,clip19=clip&(visible<.98),clip25=clip&(visible>=.98),
                               dynamic_box_occluded=(visible<.98)&np.array(['-box-' in c for c in clips]),
                               dynamic_person_occluded=(visible<.98)&np.array(['-stand_scaled-' in c for c in clips]))
        for group,mask in cohorts.items():
            paired=mask & np.isfinite(o['anchored_mlp']).all(1) & np.isfinite(o['keypoint_mean']).all(1)
            summary['groups'][group]=dict(all_frames={k:evaluate(x,table['ground_truth_xy'],mask) for k,x in o.items()},
                                         geometry_paired={k:evaluate(x,table['ground_truth_xy'],paired) for k,x in o.items()})
        np.savez_compressed(OUT/(name+'_predictions.npz'),episode_id=table['episode_id'],
                            ground_truth_xy=table['ground_truth_xy'],anchor_support=n,**o)
    (OUT/'metrics.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
    for group in ('static_occluded','clip19','clip25','dynamic_person_occluded'):
        print(group,{k:(s.get('distance_mae_m'),s.get('mean_planar_error_m'),s['predicted']) for k,s in
                    summary['groups'][group]['all_frames'].items()},flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('step',choices=(*FITS,'compare'))
    parser.add_argument('--epochs',type=int,default=85)
    args=parser.parse_args()
    if args.step=='compare':
        compare()
    else:
        fit(args.step,args.epochs)

