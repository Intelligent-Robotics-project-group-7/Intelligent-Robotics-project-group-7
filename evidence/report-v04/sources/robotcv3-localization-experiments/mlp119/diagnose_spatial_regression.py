"""Locate geometry regressions on the exact original wide test frames."""

import json

import cv2
from matplotlib.figure import Figure
import numpy as np
import torch

from train_near import OUT as PRIOR, ROOT, load
from eval_spatial_model import OUT, SEEDS
from compare_retrained import predict
from prepare import read_jsonl
from render_laser import render, project
from inspect_occlusion_clip import relabel

DEST=OUT/'regression_diagnosis'
R_EDGES=np.array([2.5,3.,3.5,4.,4.5,5.,5.5,6.,6.6])
U_EDGES=np.array([0,128,256,384,512,640])


def pixels(table,select):
    """Use frozen person-box centers from the original YOLO replay."""
    cache={}
    u=[]
    for ep,name in zip(table['episode_id'][select],table['image_path'][select],strict=True):
        folder=(ROOT/name).parents[1]
        if folder not in cache:
            cache[folder]={x['episode_id']:x['box_xyxy'] for x in read_jsonl(folder/'observations.jsonl')}
        box=cache[folder][ep]
        assert box is not None
        u.append((box[0]+box[2])*.5)
    return np.asarray(u)


def histogram(radius,u):
    return np.histogram2d(radius,u,bins=(R_EDGES,U_EDGES))[0].astype(int)


def model_replay(wide,test):
    kwargs={k:wide[k][test] for k in ('features','uv_valid','usable')}
    old=[]
    new=[]
    for seed in SEEDS:
        baseline=PRIOR/'wide_near.pt' if seed==42 else OUT/f'baseline_{seed}.pt'
        old.append(predict(baseline,**kwargs))
        new.append(predict(OUT/f'spatial_{seed}.pt',**kwargs))
    old,new=np.asarray(old),np.asarray(new)
    assert old.shape==new.shape==(len(SEEDS),2898,2)
    assert np.isfinite(old).all() and np.isfinite(new).all()
    return old,new


def metrics(mask,a,b,xy0,xy1,truth):
    if not mask.any():
        return dict(n=0)
    old=a[:,mask]
    new=b[:,mask]
    planar=lambda xy: np.linalg.norm(xy[:,mask]-truth[mask],axis=-1).mean(axis=1)
    absolute0=np.abs(old).mean(1)
    absolute1=np.abs(new).mean(1)
    return dict(n=int(mask.sum()),old_mae_cm=100*absolute0.mean(),new_mae_cm=100*absolute1.mean(),
                delta_cm=100*(absolute1-absolute0).mean(),
                seed_delta_cm=(100*(absolute1-absolute0)).tolist(),
                old_bias_cm=100*old.mean(),new_bias_cm=100*new.mean(),
                signed_seeds_old_cm=(100*old.mean(1)).tolist(),
                signed_seeds_new_cm=(100*new.mean(1)).tolist(),
                old_xy_cm=100*planar(xy0).mean(),new_xy_cm=100*planar(xy1).mean(),
                fraction_worse=float((np.abs(new)>np.abs(old)).mean()))


def plot(cells,train):
    fig=Figure(figsize=(13.1,6.6),layout='constrained')
    ax,ax2=fig.subplots(1,2)
    shape=(len(R_EDGES)-1,len(U_EDGES)-1)
    err=np.full(shape,np.nan)
    values=np.full(shape,np.nan)
    for i,j in np.ndindex(shape):
        row=cells[i][j]
        if row['n']>=15:
            err[i,j]=row['delta_cm']
        if train['before'][i,j]+train['added'][i,j]>0:
            values[i,j]=train['share_change_pp'][i,j]
    lim=max(1.,float(np.nanmax(abs(err))))
    im=ax.imshow(err,cmap='RdBu_r',vmin=-lim,vmax=lim,aspect='auto')
    f=fig.colorbar(im,ax=ax,fraction=.07,pad=.04)
    f.set_label('Change in range MAE (cm)')
    extent=max(.2,float(np.nanmax(abs(values))))
    im2=ax2.imshow(values,cmap='PiYG',vmin=-extent,vmax=extent,aspect='auto')
    k=fig.colorbar(im2,ax=ax2,fraction=.07,pad=.04)
    k.set_label('Share change (percentage points)')
    for i,j in np.ndindex(shape):
        n=cells[i][j]['n']
        if n>=15:
            color='white' if abs(err[i,j])>.67*lim else '#213244'
            ax.text(j,i,f'{err[i,j]:+.2f}\nn={n}',ha='center',va='center',fontsize=8,color=color)
        elif n>0:
            ax.text(j,i,f'n={n}',ha='center',va='center',fontsize=7,color='#798892')
        if np.isfinite(values[i,j]):
            color='white' if abs(values[i,j])>.68*extent else '#263040'
            ax2.text(j,i,f'{values[i,j]:+.2f}\n+{train["added"][i,j]}',ha='center',va='center',fontsize=8,color=color)
    for axis in (ax,ax2):
        axis.set_xticks(range(shape[1]),[f'{int(a)}–{int(b)}' for a,b in zip(U_EDGES[:-1],U_EDGES[1:])])
        axis.set_yticks(range(shape[0]),[f'{a:g}–{b:g}' for a,b in zip(R_EDGES[:-1],R_EDGES[1:])])
        axis.set_xlabel('YOLO person-box center u (px): image left → right')
        axis.set_ylabel('True ground range from robot (m)')
    ax.set_title('Paired change on the same 2,898 test frames')
    ax2.set_title('Share of all training draws · +new cases in each bin')
    fig.suptitle('Where the new spatial data changed wide-range accuracy',fontsize=15)
    fig.savefig(DEST/'distance_position_heatmap.png',dpi=159)


def render_pair(row,old,new,truth,frame_mean,k,dest):
    panels=[]
    gt=np.linalg.norm(truth)
    truthuv,_=project(np.array([[*truth,0.]]),k)
    uu,vv=np.rint(truthuv[0]).astype(int)
    for name,xy in [('Original training / seed 42',old),('With 1,440 additions / seed 42',new)]:
        img,_=render(row,xy,fixture=([0,0,0,0],{}))
        relabel(img,name,xy)
        if 0<=uu<640 and 0<=vv<480:
            cv2.drawMarker(img,(uu,vv),(76,213,255),cv2.MARKER_CROSS,15,2,cv2.LINE_AA)
        r=np.linalg.norm(xy)
        cv2.rectangle(img,(0,418),(639,479),(24,29,30),-1)
        cv2.putText(img,f'True {gt:.2f} m   |   Pred {r:.2f} m   |   Signed error {(r-gt)*100:+.1f} cm',
                    (8,435),cv2.FONT_HERSHEY_SIMPLEX,.52,(246,247,242),1,cv2.LINE_AA)
        cv2.putText(img,f'YOLO box center u={row["u"]:.0f} px   |   Yellow cross = true ground XY',
                    (8,452),cv2.FONT_HERSHEY_SIMPLEX,.44,(185,202,210),1,cv2.LINE_AA)
        cv2.putText(img,f'3-seed change in absolute distance error on this image: {frame_mean:+.1f} cm',
                    (8,469),cv2.FONT_HERSHEY_SIMPLEX,.44,(185,202,210),1,cv2.LINE_AA)
        panels.append(img)
    if not cv2.imwrite(str(dest),np.hstack(panels)):
        raise OSError(dest)


def main():
    DEST.mkdir(exist_ok=True,parents=True)
    torch.set_num_threads(2)
    wide,near,extra=[load(path) for path in (PRIOR/'wide_reference.npz',PRIOR/'dataset119.npz',OUT/'dataset119.npz')]
    test=wide['split']=='test'
    training=(wide['split']=='train')&wide['usable']
    adding=(extra['mode']=='clear')&extra['usable']
    assert (test.sum(),training.sum(),adding.sum())==(2898,13926,1123)
    u=pixels(wide,test)
    tr_u=pixels(wide,training)
    new_u=pixels(extra,adding)
    xy=wide['ground_truth_xy'][test]
    ids=wide['episode_id'][test]
    radius=np.linalg.norm(xy,axis=1)
    old,new=model_replay(wide,test)
    a,b=(np.linalg.norm(item,axis=-1)-radius for item in (old,new))
    assert histogram(radius,u).sum()==2898
    before=histogram(np.linalg.norm(wide['ground_truth_xy'][training],axis=1),tr_u)
    added=histogram(np.linalg.norm(extra['ground_truth_xy'][adding],axis=1),new_u)
    assert before.sum()==13926 and added.sum()==1123
    n_near=int(((near['split']=='train')&near['usable']).sum())
    n_added_near=int(((extra['mode']=='near_clear')&extra['usable']).sum())
    total0=int(before.sum()+3*n_near)
    total1=int((before+added).sum()+3*(n_near+n_added_near))
    train=dict(before=before,added=added,share_change_pp=100*((before+added)/total1-before/total0))
    old_px=(u>=U_EDGES[:-1,None])&(u<U_EDGES[1:,None])
    old_r=(radius>=R_EDGES[:-1,None])&(radius<R_EDGES[1:,None])
    calc=lambda mask: metrics(mask,a,b,old,new,xy)
    cells=[[calc(row&column) for column in old_px] for row in old_r]
    report=dict(overall=calc(np.ones(int(test.sum()),bool)),r_edges_m=R_EDGES.tolist(),u_edges_px=U_EDGES.tolist(),
                range_only=[calc(x) for x in old_r],screen_only=[calc(x) for x in old_px],cells=cells,
                training={k:v.tolist() for k,v in train.items()},train_draws_before=total0,train_draws_after=total1,
                close_draw_share_before=3*n_near/total0,close_draw_share_after=3*(n_near+n_added_near)/total1)
    deltas=(abs(b)-abs(a)).mean(axis=0)
    ranked=sorted([(cells[i][j]['delta_cm'],i,j) for i,j in np.ndindex(before.shape) if cells[i][j]['n']>=15],
                  reverse=True)
    gallery=[]
    for _,i,j in ranked[:2]:
        members=np.flatnonzero(old_r[i]&old_px[j])
        good=members[deltas[members]>0]
        highest=np.sort(good) if len(good) else members
        frame=int(highest[np.argsort(deltas[highest])[len(highest)//2]])
        gallery.append(frame)
    gallery.append(int(np.argmax(deltas)))
    report['rendered_examples']=[]
    for index,i in enumerate(gallery,1):
        path=ROOT/wide['image_path'][test][i]
        row=dict(episode_id=ids[i],image_path=path,depth_packet=path.with_suffix('.npz'),u=float(u[i]),mode='clear')
        with np.load(row['depth_packet'],allow_pickle=False) as packet:
            k=packet['k']
        file=f'example_{index}.png'
        render_pair(row,old[0,i],new[0,i],xy[i],100*deltas[i],k,DEST/file)
        report['rendered_examples'].append(dict(episode_id=ids[i],file=file,test_rgb=path.relative_to(ROOT).as_posix(),
            range_m=float(radius[i]),bbox_u_px=float(u[i]),mean_absolute_delta_cm=100*float(deltas[i]),
            seed42_signed_errors_cm=[100*float(a[0,i]),100*float(b[0,i])]))
    (DEST/'metrics.json').write_text(json.dumps(report,indent=2,allow_nan=False))
    np.savez_compressed(DEST/'paired_tests.npz',episode_id=ids,truth_xy=xy,old_xy=old,new_xy=new,
                        truth_range_m=radius,box_center_u_px=u,seeds=SEEDS)
    plot(cells,train)
    print('overall',report['overall'])
    for delta,i,j in ranked[:9]:
        print(f'R {R_EDGES[i]}–{R_EDGES[i+1]}, u {U_EDGES[j]}–{U_EDGES[j+1]}',
              'n',cells[i][j]['n'],'delta',round(delta,3),'draws',before[i,j],'+',added[i,j],
              'share delta',round(train['share_change_pp'][i,j],3))
    print('examples',report['rendered_examples'])


if __name__=='__main__':
    main()

