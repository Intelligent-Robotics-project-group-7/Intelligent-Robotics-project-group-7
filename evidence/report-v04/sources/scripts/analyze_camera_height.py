"""Compare two matched camera heights, with retired preference only as offline control."""
import argparse
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

TOOLS = Path(__file__).resolve().parents[1]
METHODS = ('legacy_yolo26m_center','pose_same_box_center','pose_all_valid','retired_head_offline')


def distribution(values):
    values = np.asarray(values)
    return {'samples':len(values),'mae_cm':float(np.abs(values).mean()*100),
            'max_absolute_cm':float(np.abs(values).max()*100),'p95_absolute_cm':float(np.percentile(np.abs(values),95)*100)} if len(values) else {'samples':0,'mae_cm':None,'max_absolute_cm':None,'p95_absolute_cm':None}


def summarize(rows,method):
    valid = [r for r in rows if r['methods'][method]['valid']]
    return {'configurations':len(rows),'valid':len(valid),'valid_rate':len(valid)/len(rows) if rows else None,
            'range_error':distribution([r['methods'][method]['range_error_m'] for r in valid]),
            'ground_error':distribution([r['methods'][method]['ground_error_m'] for r in valid]),
            'position_error':distribution([r['methods'][method]['position_error_m'] for r in valid]),
            'selected_regions':dict(__import__('collections').Counter(r['methods'][method].get('selected_region','center') for r in valid))}


def measure_entry(value,source):
    if not value['valid']:
        return value
    reference = source['reference_position_camera_flu_m']
    vector = [value['position_m'][a] for a in ('x','y','z')]
    return dict(value,range_error_m=value['distance_m']-source['reference_distance_m'],
                ground_error_m=value['ground_distance_m']-math.hypot(reference[0],reference[1]),
                position_error_m=float(np.linalg.norm(np.array(vector)-reference)))


def load_run(path,retired):
    dataset = json.loads((path/'dataset.json').read_text())
    comparison = json.loads((path/'comparison.json').read_text())
    old = json.loads((path/'yolo26m_frames.json').read_text())
    pose = json.loads((path/'yolo26x-pose_frames.json').read_text())
    if not dataset['complete'] or not comparison['complete'] or len(dataset['frames'])!=48 or len(old)!=48 or len(pose)!=48:
        raise ValueError('Incomplete camera run')
    old = {r['id']:r for r in old}
    pose = {r['id']:r for r in pose}
    rows = []
    for source in dataset['frames']:
        a,b = old[source['id']],pose[source['id']]
        digest = hashlib.sha256((path/source['data']).read_bytes()).hexdigest()
        if digest!=source['data_sha256'] or digest!=a['data_sha256'] or digest!=b['data_sha256']:
            raise ValueError('Frozen image/depth replay mismatch')
        retired_value = {'valid':False,'reason':'no_person_match_at_iou_0.5'}
        if b['matching']['matches']:
            prediction = b['predictions'][b['matching']['matches'][0]['prediction']]
            with np.load(path/source['data']) as data:
                check = retired.measure_keypoints(data['depth'],prediction['nodes'],data['k'],selection_policy='all_valid')
                current = b['estimates']['pose']
                for field in ('valid','samples','rejected_samples','sample_count','candidate_count'):
                    if current[field]!=check[field]:
                        raise ValueError('Archived all-valid control differs from active neutral calculation')
                retired_value = retired.measure_keypoints(data['depth'],prediction['nodes'],data['k'],selection_policy='region_priority')
        row = dict(source,methods={
            'legacy_yolo26m_center':measure_entry(a['estimates']['center'],source),
            'pose_same_box_center':measure_entry(b['estimates']['center'],source),
            'pose_all_valid':measure_entry(b['estimates']['pose'],source),
            'retired_head_offline':measure_entry(retired_value,source)})
        rows.append(row)
    camera = ET.parse(path/'world.sdf').getroot().find("world/model[@name='reference_camera']")
    camera_pose = [float(v) for v in camera.findtext('pose').split()]
    expected = dataset['camera_world_position_m']
    if not np.allclose(camera_pose[:3],expected,atol=1e-12):
        raise ValueError('Reference camera pose does not match rendered world')
    sensors = camera.findall('link/sensor/camera')
    fovs = [float(s.findtext('horizontal_fov')) for s in sensors]
    if not all(math.isclose(f,dataset['horizontal_fov_rad'],abs_tol=1e-9) for f in fovs):
        raise ValueError('Camera/label FOV mismatch')
    return {'path':str(path),'camera_world_position_m':expected,'hfov_rad':fovs[0],
            'clip_near_m':float(sensors[0].findtext('clip/near')),'clip_far_m':float(sensors[0].findtext('clip/far')),
            'image_clipped':sum(r['image_clipped'] for r in rows),
            'fully_in_view':sum(r['fully_in_view'] for r in rows),
            'models':{k:{'tp':v['center']['tp'],'fp':v['center']['fp'],'fn':v['center']['fn'],
                         'onnx_sha256':v['onnx_sha256'],
                         'replay_timeouts':v['replay_timeouts']} for k,v in comparison['models'].items()},
            'overall':{m:summarize(rows,m) for m in METHODS},
            'by_view':{view:{m:summarize([r for r in rows if r['view']==view],m) for m in METHODS}
                       for view in ('front','left_side','back','right_side')},
            'full_visibility_subset':{m:summarize([r for r in rows if r['fully_in_view']],m) for m in METHODS},
            'rows':rows}


def plot(report,path,language):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    zh = language=='zh'
    plt.rcParams['font.family'] = FontProperties(fname='C:/Windows/Fonts/msyh.ttc').get_name() if zh else 'DejaVu Sans'
    plt.rcParams['axes.unicode_minus'] = False
    fig,axes = plt.subplots(1,2,figsize=(13,6.2))
    fig.subplots_adjust(left=.065,right=.985,bottom=.23,top=.86,wspace=.22)
    labels = ['原 YOLO26m 正中心','相同 Pose 框正中心','现用全部合格点均值','已删头优先（离线对照）'] if zh else ['Old YOLO26m centre','Same Pose box centre','Active all-valid mean','Removed head-first (offline)']
    colors = ['#7b8a9c','#9eb6cf','#23877b','#d3a361']
    for ax,metric,title in zip(axes,['range_error','ground_error'],
                               ['三维斜距误差','水平距离误差'] if zh else ['3D scalar range error','Horizontal distance error']):
        for i,method in enumerate(METHODS):
            values = [report[k]['overall'][method][metric]['mae_cm'] for k in ('low','control')]
            bars = ax.bar(np.arange(2)+(i-1.5)*.18,values,width=.18,label=labels[i],color=colors[i])
            ax.bar_label(bars,fmt='%.2f',padding=3,fontsize=9)
        ax.set_xticks([0,1],['25.353 厘米','90 厘米'] if zh else ['25.353 cm','90 cm'])
        ax.set_title(title)
        ax.set_ylabel('平均绝对误差（厘米）' if zh else 'Mean absolute error (cm)')
        ax.grid(axis='y',alpha=.2)
        ax.set_ylim(0,ax.get_ylim()[1]*1.2)
    axes[0].legend(fontsize=8,loc='upper left')
    fig.suptitle('相同 71.6° 视场角、各 48 个配置：相机高度对照' if zh else 'Matched 71.6 degree FOV, 48 configurations per height',fontsize=14)
    counts = []
    for height in ('low','control'):
        values = report[height]['overall']
        counts.append('/'.join(str(values[m]['valid']) for m in METHODS))
    note = (f'有效输出（按图例顺序）：25.353 cm = {counts[0]}；90 cm = {counts[1]}，各自分母 48。\n'
            '误差均值仅统计有效输出；漏检未记为零。参考值为已知人体网格包围盒中心距离。\n'
            '约 25 cm 组保留 3 个图像裁切配置；完整可见及相同有效配置对照见 JSON / README。') if zh else (
            f'Valid outputs (legend order): 25.353 cm = {counts[0]}; 90 cm = {counts[1]}; denominator 48 each.\n'
            'Errors are conditional on valid outputs; misses are not zero. Reference: known mesh bounding-box centre.\n'
            'Three image-clipped configurations retained at 25 cm. Fully visible and paired-valid results: JSON / README.')
    fig.text(.065,.045,note,fontsize=9,linespacing=1.6,color='#435064')
    fig.savefig(path,dpi=170)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--low',type=Path,required=True)
    parser.add_argument('--control',type=Path,required=True)
    parser.add_argument('--profile',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    frozen = TOOLS/'evidence/retired_region_policy_20261112/keypoint_distance.py'
    spec = importlib.util.spec_from_file_location('removed_head_priority',frozen)
    retired = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(retired)
    low,control = load_run(args.low,retired),load_run(args.control,retired)
    profile = json.loads(args.profile.read_text())
    if not np.allclose(low['camera_world_position_m'],profile['nominal_camera_world_position_m'],atol=1e-9):
        raise ValueError('Low test does not match nominal robot mount')
    for k in ('hfov_rad','clip_near_m','clip_far_m'):
        if low[k]!=control[k]:
            raise ValueError('Height comparison changed camera optics')
    if not math.isclose(low['hfov_rad'],profile['horizontal_fov_rad'],abs_tol=1e-12):
        raise ValueError('FOV does not match robot')
    if not np.allclose(low['camera_world_position_m'][:2],control['camera_world_position_m'][:2],atol=1e-12):
        raise ValueError('Height comparison changed camera horizontal position')
    if any(low[k]!=profile[k] for k in ('clip_near_m','clip_far_m')):
        raise ValueError('Clipping planes do not match robot sensor')
    if any(low['models'][m]['onnx_sha256']!=control['models'][m]['onnx_sha256'] for m in low['models']):
        raise ValueError('Height comparison changed model weights')
    for a,b in zip(low['rows'],control['rows']):
        if a['id']!=b['id'] or a['person_pose_world']!=b['person_pose_world']:
            raise ValueError('Height runs use different person configurations')
        if not np.allclose(np.array(a['reference_position_camera_flu_m'])+low['camera_world_position_m'],
                           np.array(b['reference_position_camera_flu_m'])+control['camera_world_position_m'],atol=1e-12):
            raise ValueError('The reference world point changed between heights')
    paired = {}
    visible_paired = {}
    for method in METHODS:
        shared = [(a,b) for a,b in zip(low['rows'],control['rows']) if a['methods'][method]['valid'] and b['methods'][method]['valid']]
        full = [(a,b) for a,b in shared if a['fully_in_view'] and b['fully_in_view']]
        for target,pairs in ((paired,shared),(visible_paired,full)):
            target[method] = {'shared_configurations':[a['id'] for a,b in pairs],
                              'low':summarize([a for a,b in pairs],method),
                              'control':summarize([b for a,b in pairs],method)}
    report = {'complete':True,'mount_profile':profile,'low':low,'control':control,
              'paired_valid_by_method':paired,'paired_fully_visible_by_method':visible_paired,
              'retired_policy_source_sha256':hashlib.sha256(frozen.read_bytes()).hexdigest(),
              'limitations':['Two static calibrated test rigs at nominal mount geometry, not settled robot/chassis simulation.',
                             'One mesh, no external occluder; image-edge cases are retained and separately reported.',
                             'Errors use the known mesh bounding-box centre, not true anatomical joints or physical sensor accuracy.',
                             'Removed head-first preference evaluated from frozen code offline only; it is unavailable in the running app.',
                             'Conditional error metrics must be interpreted with detection and valid-output counts.']}
    (args.output/'camera_height_comparison.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    for language in ('en','zh'):
        plot(report,args.output/f'camera_height_comparison_{language}.png',language)
    print(json.dumps({height:{k:v for k,v in report[height].items() if k not in ('rows','by_view')} for height in ('low','control')},indent=2))


if __name__=='__main__':
    main()
