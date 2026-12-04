"""Freeze one aligned RGB-D/label frame per distinct unoccluded configuration."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy

from collect_pose_accuracy import Collector
from pose_accuracy_geometry import load_obj, transform


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--camera-height',type=float,default=.9)
    parser.add_argument('--camera-x',type=float,default=0.)
    parser.add_argument('--allow-clipping',action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    vertices, _ = load_obj('/workspace/downloads/phase2/Scrubs/meshes/scrubs.obj')
    local_centre = (vertices.min(axis=0)+vertices.max(axis=0))/2
    camera_origin = np.array([args.camera_x,0.,args.camera_height])
    rows = []
    rclpy.init()
    node = Collector()
    try:
        node.settle(5)
        node.move('person_2', 150., 30., 0.)
        node.move('occluder', 150., 0., .55)
        grid = itertools.product([2.5,3.5,4.5,5.5], [-.6,0.,.6],
                                 [('front',math.pi),('left_side',math.pi/2),('back',0.),('right_side',-math.pi/2)])
        for index, (distance,lateral,(view,yaw)) in enumerate(grid):
            node.move('person_1', distance,lateral,0.,yaw)
            # Wait beyond the acknowledged pose change, then require a later source stamp.
            node.settle(.7)
            minimum = max(node.caches['rgb'], default=-1)
            began = time.monotonic()
            key = None
            while time.monotonic()-began < 10:
                rclpy.spin_once(node,timeout_sec=.05)
                common = set.intersection(*(set(node.caches[n]) for n in ('rgb','depth','labels','info')))
                candidates = [k for k in common if k > minimum]
                if candidates:
                    key = min(candidates)
                    break
            if key is None:
                raise RuntimeError('Missing exact-stamp RGB/depth/labels/info at configuration ' + str(index))
            rgb, depth, labels, info = [node.caches[n][key] for n in ('rgb','depth','labels','info')]
            if labels.ndim == 3:
                if not (np.array_equal(labels[:,:,0],labels[:,:,1]) and np.array_equal(labels[:,:,0],labels[:,:,2])):
                    raise RuntimeError('Semantic channels disagree')
                labels = labels[:,:,0]
            ys,xs = np.where(labels == 11)
            if not len(xs):
                raise RuntimeError('Person absent: '+str(index))
            border = int(min(xs.min(),ys.min(),rgb.shape[1]-1-xs.max(),rgb.shape[0]-1-ys.max()))
            if border < 3 and not args.allow_clipping:
                raise RuntimeError('Person clipped or near image edge: '+str(index))
            if np.any(labels == 12):
                raise RuntimeError('Unexpected second person in unoccluded dataset')
            filename = f'frame_{index:03}.npz'
            np.savez_compressed(args.output/filename,rgb=rgb,depth=depth,labels=labels,k=np.array(info.k))
            pose = [distance,lateral,yaw]
            world_vertices = transform(vertices,pose)-camera_origin
            projected_u = info.k[2]-info.k[0]*world_vertices[:,1]/world_vertices[:,0]
            projected_v = info.k[5]-info.k[4]*world_vertices[:,2]/world_vertices[:,0]
            projected_bounds = [float(projected_u.min()),float(projected_v.min()),
                                float(projected_u.max()),float(projected_v.max())]
            mask_bounds = [float(xs.min()),float(ys.min()),float(xs.max()+1),float(ys.max()+1)]
            clipped = bool(projected_bounds[0]<0 or projected_bounds[1]<0 or projected_bounds[2]>rgb.shape[1] or projected_bounds[3]>rgb.shape[0])
            expected_bounds = np.clip(projected_bounds,[0,0,0,0],[rgb.shape[1],rgb.shape[0],rgb.shape[1],rgb.shape[0]])
            if np.max(np.abs(expected_bounds-mask_bounds)) > 2:
                raise RuntimeError('Rendered mask disagrees with known pose projection; possible stale frame')
            if clipped and not args.allow_clipping:
                raise RuntimeError('Projected geometry is outside image')
            centre = transform(local_centre,pose)-camera_origin
            row = {'id':index,'stamp_ns':key,'data':filename,'distance_setting_m':distance,'lateral_setting_m':lateral,
                   'view':view,'person_pose_world':pose,'external_occlusion':False,
                   'reference_position_camera_flu_m':centre.tolist(),
                   'reference_distance_m':float(np.linalg.norm(centre)),
                   'reference_yaw_rad':math.atan2(centre[1],centre[0]),
                   'ground_truth':[{'label':11,'box':[float(xs.min()),float(ys.min()),float(xs.max()+1),float(ys.max()+1)]}],
                   'projected_mesh_bounds':projected_bounds,
                   'image_clipped':clipped,'minimum_border_margin_px':border,'fully_in_view':not clipped and border>=3,
                   'rgb_sha256':hashlib.sha256(rgb.tobytes()).hexdigest(),
                   'data_sha256':hashlib.sha256((args.output/filename).read_bytes()).hexdigest(),
                   'visible_person_pixels':len(xs)}
            rows.append(row)
            (args.output/'dataset.json').write_text(json.dumps({'complete':False,'frames':rows},indent=2)+'\n')
            if index % 4 == 0:
                cv2.imwrite(str(args.output/f'example_{index:03}.png'),rgb)
            if (index+1) % 12 == 0:
                print(json.dumps({'captured_unique_configurations':index+1,'expected':48}),flush=True)
        result = {'complete':True,'frames':rows,'distinct_configurations':len(rows),
                  'camera_world_position_m':camera_origin.tolist(),
                  'horizontal_fov_rad':float(2*math.atan(rgb.shape[1]/(2*info.k[0]))),
                  'image_clipped_configurations':sum(r['image_clipped'] for r in rows),
                  'fully_in_view_configurations':sum(r['fully_in_view'] for r in rows),
                  'protocol':'4 distances x 3 lateral positions x 4 orientations, one exact-stamp aligned frame each. One visible person, no external occluder. '+('Image-edge cases retained and flagged.' if args.allow_clipping else 'No image clipping; minimum 3-pixel margin.'),
                  'reference':'Known visual mesh bounding-box centre relative to fixed camera; independent of predicted boxes, keypoints and sampled depths.',
                  'limitations':'One static human mesh, fixed camera and ideal simulation; orientations include natural self-occlusion. No physical-camera or anatomical-keypoint ground truth.'}
        (args.output/'dataset.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps({'capture_complete':True,'configurations':len(rows)}),flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
