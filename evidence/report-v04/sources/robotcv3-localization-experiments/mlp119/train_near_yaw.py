"""Balance yaw exposure using the unchanged wide and near training partitions."""

import json

from matplotlib.figure import Figure
import numpy as np
import torch

from train_near import OUT, ROOT, NEAR_MULTIPLIER, load, sample, split_rows
from compare_retrained import predict
from prepare import CHANNELS, COCO, read_jsonl
from train import ARCHITECTURES, fit_scaler, standardize, train_one
from compare_body_center_distance import evaluate

CHECKPOINT=OUT/'wide_near_yaw_balanced.pt'


def headings(wide,near):
    yaw={}
    for name in ('gaussian_20160','edge_retrain_B'):
        for row in read_jsonl(ROOT/'mlp119'/name/'plan.jsonl'):
            yaw[row['episode_id']]=int(row['body_yaw_deg'])
    return np.array([yaw[key] for key in wide['episode_id']]),near['body_yaw_deg']


class YawSampler:
    """Use balanced one-degree quotas within each distance group."""

    def __init__(self,wide,near,seed=42):
        self.rng=np.random.default_rng(seed)
        self.wide=[np.flatnonzero(wide==yaw) for yaw in range(360)]
        self.near=[len(wide)+np.flatnonzero(near==yaw) for yaw in range(360)]
        if any(len(group)==0 for group in (*self.wide,*self.near)):
            raise ValueError('Every angle needs representative training input in both distance groups')
        self.counts=(len(wide),len(near)*NEAR_MULTIPLIER)

    def __len__(self):
        return sum(self.counts)

    def __iter__(self):
        wide_floor,wide_extra=divmod(self.counts[0],360)
        near_floor,near_extra=divmod(self.counts[1],360)
        order=self.rng.permutation(360)
        # Give the first near extras to angles that received no wide extra.
        wide_add=order[:wide_extra]
        near_add=np.roll(order,-wide_extra)[:near_extra]
        wide_quota=np.full(360,wide_floor)
        near_quota=np.full(360,near_floor)
        wide_quota[wide_add]+=1
        near_quota[near_add]+=1
        assert np.ptp(wide_quota+near_quota)<=1
        chunks=[]
        for pool,quotas in [(self.wide,wide_quota),(self.near,near_quota)]:
            for group,quota in zip(pool,quotas,strict=True):
                complete,extra=divmod(int(quota),len(group))
                chunks.extend([group]*complete)
                if extra:
                    chunks.append(self.rng.choice(group,size=extra,replace=False))
        indices=np.concatenate(chunks)
        self.rng.shuffle(indices)
        return iter(indices.tolist())


def outcome(table,yaw):
    truth=table['ground_truth_xy']
    test=table['split']=='test'
    output={}
    for name,path in [('unbalanced',OUT/'wide_near.pt'),('balanced',CHECKPOINT)]:
        output[name]=predict(path,table['features'],table['uv_valid'],table['usable'])
    subsets=dict(all=test,yaw_225_239=test&(yaw>=225)&(yaw<240))
    return {group:{key:evaluate(x,truth,mask) for key,x in output.items()} for group,mask in subsets.items()}


def chart(unique,old,corrected):
    fig=Figure(figsize=(10.7,5.1),layout='constrained')
    ax=fig.subplots()
    yaw=np.arange(360)
    ax.axvspan(225,239,color='#e1c9b2',alpha=.40,label='Sparse sector, 225–239 degrees')
    ax.step(yaw,unique,where='mid',color='#9cabb4',lw=1.1,label='Distinct training poses')
    ax.step(yaw,old,where='mid',color='#b96331',lw=1.5,label='Previous per-epoch draws')
    ax.step(yaw,corrected,where='mid',color='#247f73',lw=1.65,label='Balanced per-epoch draws')
    ax.set(xlim=(0,359),xticks=[0,90,180,270,359],xlabel='Body yaw (degrees)',ylabel='Training samples',
           title='Equalized training exposure with validation and test poses held fixed')
    ax.grid(alpha=.22)
    ax.legend(loc='lower left',ncol=2)
    fig.savefig(OUT/'yaw_training_balance.png',dpi=160)


def main():
    torch.set_num_threads(2)
    wide,near=load(OUT/'wide_reference.npz'),load(OUT/'dataset119.npz')
    wy,ny=headings(wide,near)
    wt,nt=wy[split_rows(wide,'train')],ny[split_rows(near,'train')]
    sampler=YawSampler(wt,nt)
    combined=np.r_[wt,nt]
    draw=np.array(list(YawSampler(wt,nt)))
    corrected=np.bincount(combined[draw],minlength=360)
    assert len(draw)==len(sampler)==18462 and np.ptp(corrected)==1
    assert (draw<len(wt)).sum()==len(wt)
    all_yaw=np.bincount(np.r_[wy,ny],minlength=360)
    assert np.all(all_yaw==62)
    original=np.bincount(wt,minlength=360)+NEAR_MULTIPLIER*np.bincount(nt,minlength=360)
    distinct=np.bincount(combined,minlength=360)

    # Hold normalization, the validation images and all optimizer settings fixed.
    original_train,original_uv,_=sample([(wide,1),(near,NEAR_MULTIPLIER)],'train')
    scaler=fit_scaler(original_train,original_uv)
    train,train_uv,truth=sample([(wide,1),(near,1)],'train')
    valid,valid_uv,valid_truth=sample([(wide,1),(near,NEAR_MULTIPLIER)],'validation')
    x=standardize(train,train_uv,*scaler)
    v=standardize(valid,valid_uv,*scaler)
    model,history,epoch=train_one('B',(torch.from_numpy(x),torch.tensor(truth,dtype=torch.float32)),
                                  (torch.from_numpy(v),torch.tensor(valid_truth,dtype=torch.float32)),
                                  100,42,sampler=sampler)
    torch.save(dict(widths=ARCHITECTURES['B'],state_dict=model.state_dict(),coco_order=COCO,channels=CHANNELS,
                    scaler={name:torch.from_numpy(value)
                            for name,value in zip(('mean','scale','available'),scaler,strict=True)}),CHECKPOINT)
    summary=dict(best_epoch=epoch,history=history,wide=outcome(wide,wy),near=outcome(near,ny),
                 complete_per_degree=all_yaw.tolist(),distinct_per_degree=distinct.tolist(),
                 original_draws_per_degree=original.tolist(),balanced_draws_per_degree=corrected.tolist())
    (OUT/'yaw_training_balance.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
    chart(distinct,original,corrected)
    print('epoch',epoch)
    for cohort in ('wide','near'):
        for group,methods in summary[cohort].items():
            print(cohort,group,{name:(value['frames'],round(value['distance_mae_m']*100,2),
                                      round(value['mean_planar_error_m']*100,2))
                               for name,value in methods.items()})


if __name__=='__main__':
    main()

