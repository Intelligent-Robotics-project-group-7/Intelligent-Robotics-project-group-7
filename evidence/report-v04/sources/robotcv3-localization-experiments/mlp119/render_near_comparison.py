"""Render same-frame near-field localization before and after adding training data."""

import sys

import cv2
from matplotlib.figure import Figure
import numpy as np

from collect_near import OUT
from prepare import ROOT

sys.path.insert(0,str(ROOT/'occlusion_fixed_main_v1'))
from inspect_occlusion_clip import relabel
from render_laser import render


def run():
    with np.load(OUT/'near_test_predictions.npz',allow_pickle=False) as replay:
        test=dict(replay)
    with np.load(OUT/'dataset119.npz',allow_pickle=False) as data:
        split=data['split']=='test'
        np.testing.assert_array_equal(test['episode_id'],data['episode_id'][split])
        zs=data['distance_m'][split]
        clipped=~data['fully_in_frame'][split]
    true=test['truth_xy']
    valid=np.isfinite(test['wide_near']).all(1)
    panels=[]
    for lo,hi in ((.85,1.20),(1.20,1.65),(1.65,2.15)):
        choose=np.flatnonzero((zs>=lo)&(zs<hi)&valid)
        rank=choose[np.argsort(zs[choose])]
        i=int(rank[len(rank)//2])
        frame=ROOT/test['image_path'][i]
        row=dict(image_path=frame,depth_packet=frame.with_suffix('.npz'),episode_id=test['episode_id'][i],mode='near_clear')
        pair=[]
        for key,label in [('wide_control','Wide only'),('wide_near','Wide + near training')]:
            xy=test[key][i]
            im,_=render(row,xy)
            relabel(im,label,xy)
            true_d=np.linalg.norm(true[i])
            radius=np.linalg.norm(xy)
            caption=f"True {true_d:.2f} m | estimate {radius:.2f} m | range error {100*abs(radius-true_d):.1f} cm"
            cv2.rectangle(im,(0,434),(639,479),(24,29,30),-1)
            cv2.putText(im,caption,(9,452),cv2.FONT_HERSHEY_SIMPLEX,.46,(225,244,234),1,cv2.LINE_AA)
            cv2.putText(im,'Natural camera crop' if clipped[i] else 'Full body in the image',(9,472),
                        cv2.FONT_HERSHEY_SIMPLEX,.43,(162,183,198),1,cv2.LINE_AA)
            pair.append(cv2.resize(im,(512,384),interpolation=cv2.INTER_AREA))
        panels.append(np.hstack(pair))
    if not cv2.imwrite(str(OUT/'near_examples.png'),np.vstack(panels)):
        raise OSError('Could not save preview')

    fig=Figure(figsize=(9,4.5),layout='constrained')
    ax=fig.subplots()
    for key,label,color in [('old_edge_mlp','Previous MLP-B','#b47058'),('wide_control','Wide-only control','#577ca5'),
                             ('wide_near','Wide + near data','#218477')]:
        errors=abs(np.linalg.norm(test[key],axis=1)-np.linalg.norm(true,axis=1))*100
        vals=[]
        for lo,hi in ((.85,1.20),(1.20,1.65),(1.65,2.15)):
            selected=(zs>=lo)&(zs<hi)&np.isfinite(errors)
            vals.append(errors[selected].mean())
        ax.plot(np.arange(3),vals,'o-',color=color,label=label)
    ax.set(xticks=np.arange(3),xticklabels=['0.85–1.20','1.20–1.65','1.65–2.15'],
           xlabel='Camera-forward distance bands (m)',ylabel='Ground range MAE (cm)',
           title='Unobstructed near-field holdout')
    ax.grid(alpha=.25)
    ax.legend()
    fig.savefig(OUT/'near_distance_error.png',dpi=145)


if __name__=='__main__':
    run()

