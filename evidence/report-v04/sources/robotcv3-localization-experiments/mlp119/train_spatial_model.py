"""Train MLP-B on the original and spatially supplemented unobstructed data."""

import argparse
import json

import numpy as np
import torch

from train_near import OUT as PRIOR, ROOT, NEAR_MULTIPLIER, load, sample
from prepare import CHANNELS, COCO
from train import ARCHITECTURES, fit_scaler, standardize, train_one

OUT=ROOT/'mlp119/spatial_balance_v1'


def subsets():
    wide=load(PRIOR/'wide_reference.npz')
    near=load(PRIOR/'dataset119.npz')
    extra=load(OUT/'dataset119.npz')
    for source in (near,extra):
        for key in ('coco_order','channels','pose_model_sha256','position_reference'):
            np.testing.assert_array_equal(wide[key],source[key])
    assert np.all(extra['split']=='train') and np.all(extra['usable'])
    assert set(wide['episode_id']).isdisjoint(extra['episode_id'])
    assert set(near['episode_id']).isdisjoint(extra['episode_id'])
    membership={}
    for archive in (wide,near):
        for group,split in zip(archive['split_group'],archive['split'],strict=True):
            key=group.rsplit('/',1)[-1]
            assert membership.setdefault(key,split)==split
    assert all(membership[key.rsplit('/',1)[-1]]=='train' for key in extra['split_group'])
    assert set(extra['mode'])=={'clear','near_clear'}

    extra_parts=[]
    for mode,weight in [('clear',1),('near_clear',NEAR_MULTIPLIER)]:
        rows=extra['mode']==mode
        extra_parts.append(({key:extra[key][rows] for key in ('split','usable','features',
                            'uv_valid','ground_truth_xy')},weight))
    return [(wide,1),(near,NEAR_MULTIPLIER)],extra_parts


def fit(kind,seed):
    torch.set_num_threads(2)
    base,added=subsets()
    x,uv,y=sample(base+added if kind=='spatial' else base,'train')
    vx,vuv,vy=sample(base,'validation')
    scaler=fit_scaler(x,uv)
    x=standardize(x,uv,*scaler)
    vx=standardize(vx,vuv,*scaler)
    model,curve,best=train_one('B',(torch.from_numpy(x),torch.tensor(y,dtype=torch.float32)),
                                (torch.from_numpy(vx),torch.tensor(vy,dtype=torch.float32)),100,seed)
    path=OUT/f'{kind}_{seed}'
    torch.save(dict(widths=ARCHITECTURES['B'],state_dict=model.state_dict(),coco_order=COCO,channels=CHANNELS,
                    scaler={key:torch.from_numpy(val) for key,val in
                            zip(('mean','scale','available'),scaler,strict=True)}),path.with_suffix('.pt'))
    path.with_name(path.name+'_fit.json').write_text(json.dumps(dict(seed=seed,train_draws=len(y),
        validation_draws=len(vy),best_epoch=best,curve=curve),indent=2))
    print(kind,seed,'training draws',len(y),'best epoch',best,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('kind',choices=('baseline','spatial'))
    p.add_argument('seed',type=int)
    args=p.parse_args()
    fit(args.kind,args.seed)

