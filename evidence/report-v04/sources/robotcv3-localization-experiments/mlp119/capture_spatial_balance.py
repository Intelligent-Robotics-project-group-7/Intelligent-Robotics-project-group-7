"""Run the frozen density supplement through Gazebo and YOLO26x-Pose."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import subprocess
import sys

from collect_gaussian import MODEL, POSTPROCESS, ROOT, ROWS_PER_SHARD, remote_shard, transfer
from prepare import read_jsonl

OUT=ROOT/'mlp119/spatial_balance_v1'
BATCHES=4


def capture(index,plan):
    selected=plan[index*ROWS_PER_SHARD:(index+1)*ROWS_PER_SHARD]
    marker=OUT/f'{index:02}.json'
    if marker.exists():
        run=json.loads(marker.read_text())['run']
        path=ROOT/'runs'/run/'continuous'/'observations.jsonl'
        if [r['episode_id'] for r in read_jsonl(path)]==[r['episode_id'] for r in selected]:
            return run
        raise ValueError(f'Capture marker {marker} refers to a different plan')
    for attempt in range(1,3):
        with (OUT/f'{index:02}.attempt{attempt}.log').open('w',encoding='utf-8',buffering=1) as log:
            try:
                run=remote_shard(index,attempt==1,log,spatial=True)
                print(f'Gazebo finished batch {index+1}/{BATCHES} ({run})',flush=True)
                folder=ROOT/'runs'/run
                with POSTPROCESS:
                    transfer(run,log)
                    args=[str(ROOT/'infer_training_frames.py'),str(folder),str(MODEL)]
                    gpu=ROOT/'.venv-pose-gpu/Scripts/python.exe'
                    setup=subprocess.run([str(gpu),*args,'--dml-device','0'],stdout=log,stderr=log)
                    if setup.returncode:
                        subprocess.run([sys.executable,*args],stdout=log,stderr=log,check=True)
                path=folder/'continuous'
                captured_plan=read_jsonl(path/'plan.jsonl')
                if selected!=captured_plan:
                    raise ValueError('Captured pose coordinates differ from the frozen plan')
                rows=read_jsonl(path/'observations.jsonl')
                if [r['episode_id'] for r in rows]!=[r['episode_id'] for r in selected]:
                    raise ValueError('Incorrect or incomplete set of actual observations')
                if not all(r['target_pixels']>0 and r['semantic_offset_ns']==0 and r['split']=='train' for r in rows):
                    raise ValueError('A scene has missing target pixels, a timestamp mismatch or a non-training split')
                info=dict(batch=index,run=run,frames=len(rows),matched=sum(r['matched'] for r in rows),
                          full_body=sum(r['fully_in_frame'] for r in rows))
                tmp=marker.with_suffix('.tmp')
                tmp.write_text(json.dumps(info,indent=2),encoding='utf-8')
                tmp.replace(marker)
                print(info,flush=True)
                return run
            except (OSError,ValueError,RuntimeError,subprocess.SubprocessError) as error:
                print(f'Batch {index+1}, attempt {attempt}: {error}',flush=True)
    raise RuntimeError(f'Could not complete spatial batch {index+1}')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workers',type=int,default=4)
    args=parser.parse_args()
    planned=read_jsonl(OUT/'plan.jsonl')
    if len(planned)!=BATCHES*ROWS_PER_SHARD:
        raise ValueError('Unexpected spatial capture plan size')
    if len({r['episode_id'] for r in planned})!=len(planned):
        raise ValueError('Nonunique episode IDs')
    with ThreadPoolExecutor(max_workers=args.workers) as pool:
        completed=list(pool.map(lambda i:capture(i,planned),range(BATCHES)))
    print('All Gazebo batches saved and inferred:',completed,flush=True)

