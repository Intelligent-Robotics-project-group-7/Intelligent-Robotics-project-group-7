"""Compare pose-mean thresholds and stereo consensus without range correction."""

from itertools import product
import json

from matplotlib.figure import Figure
import numpy as np

from render_laser import CAMERA, CONFIG, HERE, ROOT
from refine_occlusion import OUT, load
from compare_body_center_distance import evaluate
from prepare import extract, read_jsonl
from keypoint_distance import measure_keypoints, measure_leg_center
from scenes import rotation, transform

DEST=OUT/'mean_depth_geometry'
BASELINE='keypoint_mean_070'
RATIOS=(.65,.85,1.0)
FLOORS=(.20,.35,.50)
BANDS=(.15,.23)
BASELINE_METRES=.12
MAX_XY_ERROR=.25


def pack(row,person,packet):
    """Generate all candidate depths once, independently of the threshold policy."""
    depth,k=packet['depth_m'],packet['k']
    points=person['keypoints_uvc']
    nodes,_,_=extract(points,depth,k,CAMERA,.05,(CONFIG['near_m'],CONFIG['far_m']))
    keys=[(i+1,*p) for i,p in enumerate(points)]
    mean=float(np.mean(np.asarray(points)[:,2]))
    methods={}
    for name,threshold in [(BASELINE,.70),('keypoint_mean_060',.60),('mean_only',mean)]:
        result=measure_keypoints(depth,keys,k,threshold=threshold)
        if result['valid']:
            methods[name]=CAMERA.to_base([result['position_m'][axis] for axis in 'xyz'])[:2]
    x0,y0,x1,y1=person['box_xyxy']
    leg=measure_leg_center(depth,keys,k,(x0+x1)/2,(y0+y1)/2,camera=CAMERA)
    if leg['valid']:
        methods['leg_center']=[leg['position_m'][axis] for axis in 'xy']
    return nodes,mean,float(k[0])*BASELINE_METRES,methods


def collect(folder):
    rows=read_jsonl(HERE/folder/'frames.jsonl')
    old=load(HERE/folder/'dataset119.npz',('episode_id','ground_truth_xy','keypoint_mean_xy','leg_center_xy'))
    np.testing.assert_array_equal(old['episode_id'],[r['episode_id'] for r in rows])
    packets=[]
    for i,row in enumerate(rows):
        row=dict(row,position=old['ground_truth_xy'][i])
        person=row['detections'][row['selected_index']] if row['selected_index'] is not None else None
        packet=None
        if person is not None:
            with np.load(HERE/row['depth_packet'],allow_pickle=False) as depth:
                packet=pack(row,person,depth)
            for key,expected in [(BASELINE,old['keypoint_mean_xy'][i]),('leg_center',old['leg_center_xy'][i])]:
                np.testing.assert_allclose(packet[-1].get(key,[np.nan,np.nan]),expected,atol=1e-7,rtol=0,equal_nan=True)
        packets.append((row,packet))
    return packets


def collect_legs():
    folder=ROOT/'runs/lucas_20261130T224216Z_8oT8NH/leg_benchmark'
    plans={r['episode_id']:r for r in read_jsonl(folder/'plan.jsonl')}
    with np.load(ROOT/'assets/stand.npz') as mesh:
        vertices=mesh['vertices']
    packed=[]
    for row in read_jsonl(folder/'observations.jsonl'):
        ep=row['episode_id']
        body=plans[ep]['person_pose_world']
        base=row['base_pose_world']
        full=(transform(vertices,body)-base[:3])@rotation(base[3])
        center=(full[:,:2].min(0)+full[:,:2].max(0))/2
        row=dict(row,split_group=plans[ep]['split_group'],position=center)
        packet=None
        if row['matched']:
            person=dict(keypoints_uvc=row['yolo_keypoints_all'],box_xyxy=row['box_xyxy'])
            with np.load((folder/row['rgb_path']).with_suffix('.npz')) as depth:
                packet=pack(row,person,depth)
        packed.append((row,packet))
    return packed


def consensus(nodes,threshold,focal_baseline,body_band,ambiguity):
    detected=nodes[(nodes[:,6]==1)&(nodes[:,2]>=threshold)]
    if len(detected)<3:
        return [np.nan,np.nan],0
    confidence=detected[:,2]
    depth=detected[:,3]
    # Half a disparity pixel mapped to depth, limited by a plausible body-depth band.
    bands=np.clip(.5*depth**2/focal_baseline,body_band,.38)
    close=np.abs(depth[:,None]-depth[None,:])<=np.minimum(bands[:,None],bands[None,:])
    strength=close@confidence
    strength[close.sum(1)<3]=0
    top=int(np.argmax(strength))
    if strength[top]==0:
        return [np.nan,np.nan],0
    best=close[top]
    if ambiguity:
        disjoint=~(close@best.astype(int)).astype(bool)
        if np.any(strength[disjoint]>=.80*strength[top]):
            return [np.nan,np.nan],0
    return np.average(detected[best,4:6],axis=0,weights=confidence[best]),int(best.sum())


def predict(packets,alpha,floor,band,ambiguity):
    estimate=np.full((len(packets),2),np.nan)
    support=np.zeros(len(packets),int)
    for i,(_,packet) in enumerate(packets):
        if packet is None:
            continue
        nodes,mean,fb,_=packet
        threshold=.70 if alpha is None else np.clip(alpha*mean,floor,.70)
        estimate[i],support[i]=consensus(nodes,threshold,fb,band,ambiguity)
    return estimate,support


def result(xy,truth,mask):
    data=evaluate(xy,truth,mask)
    success=(np.linalg.norm(xy-truth,axis=1)<=MAX_XY_ERROR)&mask
    data['within_25cm']=int(success.sum())
    return data


def score(xy,truth,cohorts):
    results=[result(xy,truth,c) for c in cohorts]
    success=np.mean([r['within_25cm']/r['frames'] for r in results])
    error=np.mean([(r.get('mean_planar_error_m',99)+r.get('distance_mae_m',99))/2 for r in results])
    return (-float(success),float(error))


def choose(packets,truth,cohorts,fixed=False):
    configs=product((None,) if fixed else RATIOS,(.70,) if fixed else FLOORS,BANDS,(False,True))
    ranked=[]
    for alpha,floor,band,ambiguity in configs:
        geometry,_=predict(packets,alpha,floor,band,ambiguity)
        rank=score(geometry,truth,cohorts)
        ranked.append((rank,dict(alpha=alpha,floor=floor,band=band,ambiguity=ambiguity)))
    return min(ranked,key=lambda row:row[0])


def estimate(packets,fixed,combined):
    outputs={}
    for name in (BASELINE,'keypoint_mean_060','mean_only','leg_center'):
        outputs[name]=np.asarray([p[-1].get(name,[np.nan,np.nan]) if p else [np.nan,np.nan]
                                  for _,p in packets])
    supports={}
    for name,config in [('fixed_plus_depth',fixed),('mean_plus_depth',combined)]:
        outputs[name],supports[name]=predict(packets,**config)
        if name=='mean_plus_depth':
            same_rules=dict(config,alpha=None)
            outputs['same_rules_fixed_070'],_=predict(packets,**same_rules)
    return outputs,supports


def paired_uncertainty(a,b,truth,groups,mask):
    ok=mask&np.isfinite(a).all(1)&np.isfinite(b).all(1)
    errors=lambda xy: np.abs(np.linalg.norm(xy[ok],axis=1)-np.linalg.norm(truth[ok],axis=1))
    unique=np.unique(groups[ok])
    if len(unique)<4:
        return dict(frames=int(ok.sum()),independent_pose_groups=len(unique))
    diff=errors(a)-errors(b)
    packed=[diff[groups[ok]==g] for g in unique]
    totals=np.array([x.sum() for x in packed])
    n=np.array([len(x) for x in packed])
    rng=np.random.default_rng(42)
    drawn=rng.integers(len(unique),size=(5000,len(unique)))
    boot=totals[drawn].sum(1)/n[drawn].sum(1)
    return dict(frames=int(ok.sum()),independent_pose_groups=len(unique),paired_delta_mae_m=float(diff.mean()),
                exploratory_cluster_interval95_m=np.quantile(boot,[.025,.975]).tolist())


def reports(packets,outputs,subsets):
    labels=[r for r,_ in packets]
    truth=np.asarray([r['position'] for r in labels])
    groups=np.asarray([r['split_group'] for r in labels])
    fresh=outputs['mean_plus_depth']
    stats={}
    for key,mask in subsets.items():
        paired=mask&np.isfinite(fresh).all(1)&np.isfinite(outputs[BASELINE]).all(1)
        stats[key]=dict(all_frames={k:result(v,truth,mask) for k,v in outputs.items()},
                        baseline_paired={k:result(v,truth,paired) for k,v in outputs.items()},
                        paired_uncertainty=paired_uncertainty(fresh,outputs[BASELINE],truth,groups,mask))
    return stats


def chart(stats):
    x=np.arange(4)
    cohorts=('static_occluded','crossing_box_occluded','crossing_person_occluded','clip19')
    labels=('Static holdout','Box crossings','People crossing','Original clip')
    fig=Figure(figsize=(11,4.8),layout='constrained')
    ax=fig.subplots()
    methods=((BASELINE,'Fixed 0.70','#71899c'),('mean_only','Pose mean only','#c78c48'),
             ('fixed_plus_depth','Fixed 0.70 + depth','#5876b3'),('mean_plus_depth','Pose mean + depth','#248573'))
    for i,(k,method,color) in enumerate(methods):
        values=[stats[g]['baseline_paired'][k].get('distance_mae_m',np.nan)*100 for g in cohorts]
        ax.bar(x+(i-1.5)*.18,values,.17,label=method,color=color)
    ax.set(xticks=x,xticklabels=labels,ylabel='Distance MAE (cm)',
           title='Matched frames with output from both baseline and combined geometry')
    ax.grid(axis='y',alpha=.25)
    ax.set_axisbelow(True)
    ax.legend(fontsize=9)
    fig.savefig(DEST/'comparison.png',dpi=145)


def main():
    DEST.mkdir(exist_ok=True,parents=True)
    static=collect('results')
    dynamic=collect('dynamic_results')
    legs=collect_legs()
    static_rows=[r for r,_ in static]
    dyn_rows=[r for r,_ in dynamic]
    dynamic_groups=np.unique([r['split_group'] for r in dyn_rows])
    split=np.array([r['split'] for r in static_rows])
    eligible=~np.isin([r['split_group'] for r in static_rows],dynamic_groups)
    visible=np.array([r['visible_area_ratio'] for r in static_rows])
    clear=np.array([r['mode']=='clear' for r in static_rows])
    occlusion=(visible>0)&(visible<.98)
    val=(split=='validation')&eligible
    held=(split=='test')&eligible
    truth=np.asarray([r['position'] for r in static_rows])
    val_sets=(val&clear,val&occlusion)
    fixed_score,fixed=choose(static,truth,val_sets,fixed=True)
    combined_score,combined=choose(static,truth,val_sets)
    print('validation selected',fixed,combined,flush=True)

    sx,ss=estimate(static,fixed,combined)
    dx,ds=estimate(dynamic,fixed,combined)
    lx,ls=estimate(legs,fixed,combined)
    cover=np.array([r['visible_area_ratio'] for r in dyn_rows])
    clip=np.array([r['clip_id']=='dynamic-38-box-+1' for r in dyn_rows])
    box=np.array(['-box-' in r['clip_id'] for r in dyn_rows])
    study=reports(static,sx,dict(static_occluded=held&occlusion,static_clear=held&clear))
    study.update(reports(dynamic,dx,dict(clip19=clip&(cover<.98),clip25=clip&(cover>=.98),
                 crossing_box_occluded=box&(cover<.98),crossing_person_occluded=~box&(cover<.98),
                 all_crossings=np.ones(len(dynamic),bool))))
    leg_subsets={mode:np.array([r['mode']==mode for r,_ in legs]) for mode in
                 ('both_legs','knees_and_ankles','both_ankles_only')}
    study.update(reports(legs,lx,leg_subsets))
    summary=dict(fixed=fixed,combined=combined,validation_scores=dict(fixed=fixed_score,combined=combined_score),
                 validation_frames=[int(m.sum()) for m in val_sets],
                 dynamic_pose_groups_excluded_from_validation=dynamic_groups.tolist(),
                 groups=study)
    (DEST/'metrics.json').write_text(json.dumps(summary,indent=2,allow_nan=False),encoding='utf-8')
    chart(study)
    for name,packets,output,support in [('static',static,sx,ss),('dynamic',dynamic,dx,ds),('legs',legs,lx,ls)]:
        np.savez_compressed(DEST/(name+'_predictions.npz'),episode_id=[r['episode_id'] for r,_ in packets],
                            true_xy=[r['position'] for r,_ in packets],confidence_mean=[p[1] if p else np.nan
                            for _,p in packets],**output,**{k+'_support':v for k,v in support.items()})
    for group,entry in study.items():
        print(group,{k:(v['predicted'],v['frames'],round(v.get('distance_mae_m',0)*100,2),v['within_25cm'])
                         for k,v in entry['all_frames'].items()},flush=True)


if __name__=='__main__':
    main()

