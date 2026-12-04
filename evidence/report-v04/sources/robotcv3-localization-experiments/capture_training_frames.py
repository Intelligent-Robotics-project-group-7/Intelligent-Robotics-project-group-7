"""Freeze one aligned RGB-D observation per planned stationary scene for offline Pose."""
import json
import cv2
import numpy as np
import rclpy
from dataset_collector import Collector, score
from scenes import transform


def capture(args, config, plan, place_entities=None):
    directory = args.output / 'examples'
    directory.mkdir()
    data = dict(np.load(args.assets / 'stand.npz'))
    rclpy.init()
    fast = getattr(args, 'fast_stationary', False)
    if getattr(args, 'direct_gazebo', False):
        from capture_direct import DirectCollector
        collector = DirectCollector()
        fast = True
    else:
        collector = Collector(mask_tolerance_ns=0 if fast else 250_000_000, triggered=True)
    settle_ns = 100_000_000 if fast else 250_000_000
    fields = ('episode_id','timestamp_ns','odom_offset_ns','semantic_offset_ns','group','mode','split',
              'distance_m','bearing_deg','body_yaw_deg','asset','base_pose_world','camera_intrinsics',
              'fully_in_frame','ground_truth_xy','ground_truth_joints','ground_truth_in_frame',
              'ground_truth_visibility','ankle_midpoint_xy','ankle_midpoint_visible','fixture_blocked',
              'planned_pattern_matched','target_pixels','target_box_xyxy')
    try:
        collector.wait(lambda: True if all(v for k,v in collector.data.items() if k!='pose') else None, 60)
        with (args.output/'reference.jsonl').open('x',buffering=1) as refs, (
                args.output/'episodes.jsonl').open('x',buffering=1) as episodes:
            for number, ep in enumerate(plan,1):
                pose = ep['person_pose_world']
                vertices, joints = (transform(data[k],pose) for k in ('vertices','joints'))
                entities = {'stand': pose} if place_entities is None else place_entities(ep, joints, config)
                first = collector.place(entities) + settle_ns
                key, odom, mask = collector.wait(lambda: collector.synchronized(first, float('inf'), first), 60)
                values = collector.decode(key,odom,mask,sensors_only=True)
                audit, _, _ = score(ep,key,odom,mask,values,vertices,joints,entities,config)
                record = {k:audit[k] for k in fields}
                name = f"{number:05d}_{ep['mode']}_{key}"
                if not cv2.imwrite(str(directory/(name+'.png')),values[0]):
                    raise IOError('Could not save selected RGB frame')
                np.savez_compressed(directory/(name+'.npz'),depth_m=values[1],labels=values[2],k=values[3])
                refs.write(json.dumps(record,allow_nan=False)+'\n')
                episodes.write(json.dumps({**ep,'captured_frames':1,'requested_frames':1})+'\n')
                if number % 30 == 0:
                    print(f'{number}/{len(plan)} RGB-D frames saved',flush=True)
    finally:
        collector.destroy_node()
        rclpy.shutdown()
