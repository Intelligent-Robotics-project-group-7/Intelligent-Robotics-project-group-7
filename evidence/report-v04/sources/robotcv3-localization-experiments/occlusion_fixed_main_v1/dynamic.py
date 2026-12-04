"""Capture time-ordered frames while a second mesh or a box moves in Gazebo physics."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

import cv2
import numpy as np

from collect import ROOT, plan
from scenes import PARK, transform


def world(path):
    tree = ET.parse(path)
    for name in ('box','stand_scaled'):
        model = tree.find(f".//world/model[@name='{name}']")
        model.find('static').text = 'false'
        ET.SubElement(model.find('link'),'gravity').text = 'false'
        plugin = ET.SubElement(model,'plugin',filename='gz-sim-velocity-control-system',
                               name='gz::sim::systems::VelocityControl')
        ET.SubElement(plugin,'topic').text = '/experiment/velocity/'+name
    tree.write(path,encoding='utf-8',xml_declaration=True)


def move(name, pose):
    x,y,z,yaw = pose
    request = (f'name:"{name}", position:{{x:{x},y:{y},z:{z}}}, '
               f'orientation:{{z:{np.sin(yaw/2)},w:{np.cos(yaw/2)}}}')
    result = subprocess.check_output(['gz','service','-s','/world/car_world/set_pose','--reqtype',
                                      'gz.msgs.Pose','--reptype','gz.msgs.Boolean','--timeout','5000',
                                      '--req',request],text=True)
    if 'data: true' not in result:
        raise RuntimeError(f'Unacknowledged pose of {name}: {result}')


def capture(path):
    from gz.msgs10.twist_pb2 import Twist
    from capture_direct import DirectCollector
    from dataset_collector import score

    config = json.loads((ROOT/'experiment.json').read_text())
    robot = config['robot_spawn_world_xyz_yaw']
    offset = config['camera']['origin_base_m']
    mesh = np.load(ROOT/'assets/stand.npz')
    path.mkdir()
    examples = path/'examples'
    examples.mkdir()
    sensor = DirectCollector()
    zero = Twist()
    publishers = {name:sensor.node.advertise('/experiment/velocity/'+name,Twist)
                  for name in ('box','stand_scaled')}
    try:
        sensor.wait(lambda:True if all(sensor.data.values()) else None,60)
        number = 0
        with (path/'plan.jsonl').open('x',buffering=1) as plans, (path/'reference.jsonl').open('x',buffering=1) as refs:
            for index in (7,38):
                base_ep = next(plan(config,mesh,index,1))
                pose = base_ep['person_pose_world']
                d,bearing = base_ep['distance_m'],np.deg2rad(base_ep['bearing_deg'])
                vertices,joints = (transform(mesh[k],pose) for k in ('vertices','joints'))
                for obj in ('box','stand_scaled'):
                    for direction in (-1,1):
                        clip = f"dynamic-{index:02}-{obj}-{direction:+d}"
                        group = base_ep['split_group']
                        publisher = publishers[obj]
                        publisher.publish(zero)
                        start_position = transform([offset[0]+.66*d,offset[1]+.66*d*np.tan(bearing)-direction*.98,0],robot)
                        # Keep the moving model aligned with world axes, so its local Y velocity is world Y.
                        move(obj,(*start_position,0.))
                        after = sensor.place({'stand':pose}) + 300_000_000
                        key,odom,mask = sensor.wait(lambda:sensor.synchronized(after,float('inf'),after),60)
                        t0 = key
                        previous = key
                        for frame in range(80):
                            if frame:
                                key,odom,mask = sensor.wait(
                                    lambda:sensor.synchronized(previous+1,float('inf'),previous+1),60)
                            values = sensor.decode(key,odom,mask,sensors_only=True)
                            mode = 'clear' if frame==0 else 'moving_box' if obj=='box' else 'moving_person'
                            ep = dict(base_ep,episode_id=f'{clip}-{frame:03}',mode=mode,group='dynamic',
                                      clip_id=clip,split_group=group,sequence_frame=frame,
                                      elapsed_sim_s=(key-t0)/1e9,blocker_speed_base_y_m_s=.55*direction)
                            audit,_,_ = score(ep,key,odom,mask,values,vertices,joints,{'stand':pose},config)
                            # For moving fixtures the semantic sensor, rather than a static box ray test,
                            # supplies per-joint visibility. Preserve unknown face joints.
                            audit.pop('fixture_blocked')
                            audit['visibility_source']='target semantic label near projected joint'
                            for field in ('clip_id','sequence_frame','elapsed_sim_s','blocker_speed_base_y_m_s'):
                                audit[field]=ep[field]
                            number+=1
                            image = examples/f'{number:05d}_{mode}_{key}.png'
                            if not cv2.imwrite(str(image),values[0]):
                                raise IOError(image)
                            np.savez_compressed(image.with_suffix('.npz'),depth_m=values[1],labels=values[2],k=values[3])
                            plans.write(json.dumps(ep,allow_nan=False)+'\n')
                            refs.write(json.dumps(audit,allow_nan=False)+'\n')
                            if frame==0:
                                command=Twist()
                                command.linear.y=float(.55*direction*np.cos(robot[3]))
                                publisher.publish(command)
                            previous=key
                            if key-t0 >= 4_300_000_000:
                                break
                        publisher.publish(zero)
                        move(obj,PARK)
                        print(clip,frame+1,'frames',flush=True)
    finally:
        for publisher in publishers.values():
            publisher.publish(zero)
        sensor.destroy_node()


if __name__=='__main__':
    action,path=sys.argv[1:]
    if action=='world':
        world(Path(path))
    elif action=='capture':
        capture(Path(path))

