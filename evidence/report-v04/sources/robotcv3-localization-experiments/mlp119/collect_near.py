"""Capture and package six clear near-field batches on the existing fixed Lucas rig."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import subprocess
import sys

import numpy as np

from collect_gaussian import MODEL, NEAR_SEED, ROWS_PER_SHARD, ROOT, remote_shard, transfer
from prepare import prepare, read_jsonl

sys.path.insert(0,str(ROOT))
from scenes import rotation, transform

OUT=ROOT/'mlp119/near_clear_2160'
BATCHES=6


def batch(index):
    marker=OUT/f'{index:02}.json'
    if marker.is_file():
        return ROOT/'runs'/json.loads(marker.read_text())['run']/'continuous'
    for attempt in range(1,3):
        with (OUT/f'{index:02}.attempt{attempt}.log').open('w',encoding='utf-8',buffering=1) as log:
            try:
                run=remote_shard(index,attempt==1,log,near=True)
                transfer(run,log,near=True)
                folder=ROOT/'runs'/run
                dml=ROOT/'.venv-pose-gpu/Scripts/python.exe'
                command=[str(dml),str(ROOT/'infer_training_frames.py'),str(folder),str(MODEL),'--dml-device','0']
                inference=subprocess.run(command,stdout=log,stderr=log)
                if inference.returncode:
                    subprocess.run([sys.executable,str(ROOT/'infer_training_frames.py'),str(folder),str(MODEL)],
                                   stdout=log,stderr=log,check=True)
                source=folder/'continuous'
                rows=read_jsonl(source/'observations.jsonl')
                planned=read_jsonl(source/'plan.jsonl')
                assert len(rows)==len(planned)==ROWS_PER_SHARD
                assert {r['body_yaw_deg'] for r in rows}==set(range(360))
                expected={f'near-clear-{NEAR_SEED}-{i:07d}' for i in
                          range(index*ROWS_PER_SHARD,(index+1)*ROWS_PER_SHARD)}
                assert {r['episode_id'] for r in rows}==expected
                assert all(r['target_pixels']>0 and r['semantic_offset_ns']==0 and r['mode']=='near_clear'
                           for r in rows)
                markers=dict(run=run,frames=len(rows),matched=sum(r['matched'] for r in rows),
                             full_body=sum(r['fully_in_frame'] for r in rows))
                tmp=marker.with_suffix('.tmp')
                tmp.write_text(json.dumps(markers,indent=2))
                tmp.replace(marker)
                print(f'Batch {index+1}/{BATCHES}: {markers}',flush=True)
                return source
            except (subprocess.SubprocessError,RuntimeError,OSError,ValueError,AssertionError) as error:
                print(f'Batch {index} attempt {attempt}: {error}',flush=True)
    raise RuntimeError(f'Unable to complete near batch {index}')


def package(sources):
    intermediate=OUT/'dataset119_pelvis_archive.npz'
    prepare(sources,intermediate)
    with np.load(intermediate,allow_pickle=False) as source:
        table=dict(source)
    rows=[]
    plans={}
    for path in sources:
        rows.extend(read_jsonl(path/'observations.jsonl'))
        plans.update({r['episode_id']:r for r in read_jsonl(path/'plan.jsonl')})
    np.testing.assert_array_equal(table['episode_id'],[r['episode_id'] for r in rows])
    assert len(rows)==BATCHES*ROWS_PER_SHARD
    assert len({tuple(p['person_pose_world']) for p in plans.values()})==len(rows)
    ground=[]
    with np.load(ROOT/'assets/stand.npz',allow_pickle=False) as mesh:
        vertices=mesh['vertices']
        hips=mesh['joints'][11:13]
    for i,row in enumerate(rows):
        pose=plans[row['episode_id']]['person_pose_world']
        base=row['base_pose_world']
        axes=rotation(base[3])
        verts=(transform(vertices,pose)-base[:3])@axes
        np.testing.assert_allclose(((transform(hips,pose)-base[:3])@axes).mean(0)[:2],
                                   table['ground_truth_xy'][i],atol=1e-6,rtol=0)
        ground.append((verts[:,:2].min(0)+verts[:,:2].max(0))/2)
    table['ground_truth_xy']=np.asarray(ground)
    for key in ('distance_m','bearing_deg','body_yaw_deg','fully_in_frame'):
        table[key]=np.array([r[key] for r in rows])
    table['position_reference']='full_mesh_base_link_xy_bounds_center'
    np.savez_compressed(OUT/'dataset119.npz',**table)
    audit=dict(frames=len(rows),camera_forward_m=[float(table['distance_m'].min()),float(table['distance_m'].max())],
               runs=[s.parent.name for s in sources],
               split={key:dict(frames=int((table['split']==key).sum()),
                               matched=int(((table['split']==key)&table['matched']).sum()),
                               usable=int(((table['split']==key)&table['usable']).sum()))
                      for key in ('train','validation','test')},
               full_body=int(table['fully_in_frame'].sum()))
    (OUT/'collection.json').write_text(json.dumps(audit,indent=2))
    print(json.dumps(audit,indent=2),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers',type=int,default=2)
    args=parser.parse_args()
    OUT.mkdir(exist_ok=True)
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        sources=list(pool.map(batch,range(BATCHES)))
    package(sources)

