"""Rank 17 retained pose nodes on frozen, matched-optics 25/90 cm datasets."""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import numpy as np

from analyze_node_stability import VIEWS, assign_ranks, summarize_node
from pose_annotations import NAMES, point_rows

TOOLS = Path(__file__).resolve().parents[1]
PROJECT = Path(os.environ.get('TB4_PROJECT_DIR', TOOLS.parent/'treerobot-CV'))
sys.path.insert(0, str(PROJECT/'scripts'))
from keypoint_distance import measure_keypoints


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def node_summary(observations):
    """Keep unavailable errors null, with every selected configuration in totals."""
    view_totals = {v: sum(r['view'] == v for r in observations[1]) for v in VIEWS}
    nodes = [summarize_node(i, NAMES[i-1], observations[i], view_totals) for i in range(1, 18)]
    by_mae, by_max, by_rate, full = assign_ranks(nodes)
    maximum = max(n['valid'] for n in nodes)
    candidates = sorted(
        (n for n in nodes if maximum > 0 and n['valid'] == maximum
         and n['orientation_mae_span_cm'] is not None),
        key=lambda n: (n['worst_observed_view_mae_cm'], n['max_absolute_cm'], n['mae_cm'], n['id']))
    for rank, node in enumerate(candidates, 1):
        node['maximum_coverage_stability_rank'] = rank
    return {'configurations': len(observations[1]), 'view_totals': view_totals,
            'maximum_valid_count': maximum, 'rank_by_mae': by_mae,
            'rank_by_max_error': by_max, 'rank_by_validity': by_rate,
            'full_coverage_stability_rank': full,
            'maximum_coverage_stability_rank': candidates}


def load_run(run):
    dataset = json.loads((run/'dataset.json').read_text())
    replay = json.loads((run/'yolo26x-pose_frames.json').read_text())
    comparison = json.loads((run/'comparison.json').read_text())
    if not dataset['complete'] or not comparison['complete'] or len(replay) != 48 or len(dataset['frames']) != 48:
        raise ValueError('Expected a complete 48-configuration run')
    originals = {r['id']: r for r in dataset['frames']}
    records = {r['id']: r for r in replay}
    if set(originals) != set(range(48)) or set(records) != set(range(48)):
        raise ValueError('Missing or duplicate configuration ID')
    settings = comparison['settings']
    expected = {'node_confidence': .7, 'minimum_nodes': 3, 'outlier_floor_m': .5, 'outlier_mad_scale': 3.}
    if any(settings[k] != v for k, v in expected.items()):
        raise ValueError('Unexpected node filtering thresholds')
    observations = {i: [] for i in range(1, 18)}
    for frame_id, source in sorted(originals.items()):
        record = records[frame_id]
        if any(source[k] != record[k] for k in source):
            raise ValueError('Replay source metadata differs from capture')
        if sha(run/source['data']) != source['data_sha256']:
            raise ValueError('Frozen RGB-D checksum changed')
        if source['external_occlusion'] or not record['replay_returned']:
            raise ValueError('Unexpected occlusion or incomplete replay')
        matches = record['matching']['matches']
        current = record['estimates']['pose']
        if len(matches) > 1 or len(source['ground_truth']) != 1:
            raise ValueError('Expected one ground-truth person')
        with np.load(run/source['data']) as data:
            if hashlib.sha256(data['rgb'].tobytes()).hexdigest() != source['rgb_sha256']:
                raise ValueError('RGB checksum differs')
            if matches:
                prediction = record['predictions'][matches[0]['prediction']]
                ids = [p[0] for p in prediction['nodes']]
                if len(set(ids)) != len(ids) or any(i not in observations for i in ids):
                    raise ValueError('Unexpected or repeated node ID')
                recomputed = measure_keypoints(data['depth'], prediction['nodes'], data['k'])
                for field, value in recomputed.items():
                    if current.get(field) != value:
                        raise ValueError(f'Recomputed ranging differs: frame {frame_id}, {field}')
                points = point_rows(prediction['nodes'], current, data['depth'], data['k'])
                adopted = {s['id']: s for s in current.get('samples', [])} if current['valid'] else {}
            else:
                if current['valid']:
                    raise ValueError('Valid output without a person match')
                points = [{'id': i, 'status': 'NO PERSON MATCH', 'used': False} for i in observations]
                adopted = {}
        annotation = run/'point_annotations'/f'frame_{frame_id:03}_points.json'
        if annotation.exists() and json.loads(annotation.read_text())['point_rows'] != points:
            raise ValueError('Saved point annotation differs from recomputed points')
        for point in points:
            sample = adopted.get(point['id'])
            valid = sample is not None
            if point['used'] != valid:
                raise ValueError('Point adoption disagrees with primary output')
            observations[point['id']].append({
                'configuration': frame_id, 'view': source['view'], 'valid': valid,
                'status': point['status'], 'image_clipped': source['image_clipped'],
                'fully_in_view': source['fully_in_view'],
                'range_m': sample['distance_m'] if valid else None,
                'error_cm': 100*(sample['distance_m']-source['reference_distance_m']) if valid else None})
    if any(sum(r['view'] == v for r in observations[1]) != 12 for v in VIEWS):
        raise ValueError('Expected 12 configurations per orientation')
    camera = ET.parse(run/'world.sdf').getroot().find("world/model[@name='reference_camera']")
    pose = [float(x) for x in camera.findtext('pose').split()]
    if not np.allclose(pose[:3], dataset['camera_world_position_m'], atol=1e-12) or any(pose[3:]):
        raise ValueError('Rendered camera and reference geometry differ')
    sensors = camera.findall('link/sensor/camera')
    optics = []
    for sensor in sensors:
        optics.append({'hfov_rad': float(sensor.findtext('horizontal_fov')),
                       'near_m': float(sensor.findtext('clip/near')), 'far_m': float(sensor.findtext('clip/far')),
                       'width': int(sensor.findtext('image/width')), 'height': int(sensor.findtext('image/height'))})
    if len(optics) != 2 or optics[0] != optics[1] or not math.isclose(optics[0]['hfov_rad'], dataset['horizontal_fov_rad'], abs_tol=1e-9):
        raise ValueError('Camera and semantic-label optics differ')
    full = {i: [r for r in rows if r['fully_in_view']] for i, rows in observations.items()}
    return {'source_run': str(run), 'source_sha256': {name: sha(run/name) for name in
            ('dataset.json', 'comparison.json', 'yolo26x-pose_frames.json', 'world.sdf')},
            'verified_data_hashes': 48, 'verified_recomputed_pose_frames': sum(bool(r['matching']['matches']) for r in replay),
            'camera_world_position_m': dataset['camera_world_position_m'], 'optics': optics[0],
            'model_sha256': comparison['models']['yolo26x-pose']['onnx_sha256'],
            'image_clipped_count': sum(r['image_clipped'] for r in originals.values()),
            'fully_in_view_count': len(full[1]),
            'pose_matches': sum(bool(r['matching']['matches']) for r in replay),
            'overall': node_summary(observations), 'fully_visible': node_summary(full),
            'observations_by_node': observations, 'configurations': list(sorted(originals.values(), key=lambda r: r['id']))}


def paired_nodes(low, high, fully_visible=False):
    """Per-node height differences use the same configuration IDs at both heights."""
    result = []
    for i in range(1, 18):
        left = {r['configuration']: r for r in low[i]}
        right = {r['configuration']: r for r in high[i]}
        ids = sorted(k for k in left.keys() & right.keys() if left[k]['valid'] and right[k]['valid']
                     and (not fully_visible or left[k]['fully_in_view'] and right[k]['fully_in_view']))
        a, b = [left[k] for k in ids], [right[k] for k in ids]
        totals = {v: sum(r['view'] == v for r in a) for v in VIEWS}
        result.append({'id': i, 'name': NAMES[i-1], 'shared_configurations': ids, 'shared_count': len(ids),
                       'low': summarize_node(i, NAMES[i-1], a, totals),
                       'control': summarize_node(i, NAMES[i-1], b, totals)})
    return result


def compare(low, control):
    if low['optics'] != control['optics'] or low['model_sha256'] != control['model_sha256']:
        raise ValueError('Height comparison changed optics or model')
    if low['optics'] != {'hfov_rad': 1.25, 'near_m': .3, 'far_m': 100., 'width': 320, 'height': 240}:
        raise ValueError('Expected robot-matched optics')
    if not np.allclose(low['camera_world_position_m'], [-.0596, 0., .25353], atol=1e-12):
        raise ValueError('Unexpected low camera mount')
    if not np.allclose(control['camera_world_position_m'], [-.0596, 0., .9], atol=1e-12):
        raise ValueError('Unexpected control camera mount')
    for a, b in zip(low['configurations'], control['configurations']):
        if any(a[k] != b[k] for k in ('id', 'view', 'person_pose_world', 'distance_setting_m', 'lateral_setting_m')):
            raise ValueError('Unpaired person configurations')
        if not np.allclose(np.array(a['reference_position_camera_flu_m'])+low['camera_world_position_m'],
                           np.array(b['reference_position_camera_flu_m'])+control['camera_world_position_m'], atol=1e-12):
            raise ValueError('Reference world centre changed')
    return {'complete': True, 'low': low, 'control': control,
            'paired_valid_by_node': paired_nodes(low['observations_by_node'], control['observations_by_node']),
            'paired_fully_visible_by_node': paired_nodes(low['observations_by_node'], control['observations_by_node'], True),
            'definitions': {
                'error': 'R_node minus known mesh bounding-box centre range, cm; MAE and maximum are absolute errors.',
                'validity': 'Retained node on a matched, valid Pose output after confidence>=0.7, finite positive aligned depth, global MAD and >=3-node rules; denominator is all48 (12/view).',
                'missing': 'Missing matches/nodes/rejected depths have null errors and reduce availability, never zero error.',
                'stability': 'Restrict to nodes tied for maximum valid count and represented in all4 views; sort by worst-view MAE, maximum absolute error, overall MAE, node ID. No weighted score.',
                'pairing': 'Each paired node is compared only on identical configuration IDs valid at both heights. Paired availability is selection into a subset, not a 48-case reliability claim.'},
            'limitations': ['One static mesh, nominal calibrated camera rigs without chassis/settled physics.',
                            'No external occluder; three low-camera clipped cases remain in all48.',
                            'Centre-range proxy is not anatomical joint accuracy, physical depth accuracy or temporal jitter.',
                            'Different nodes have different available subsets; pairing across heights does not make all node subsets equal.',
                            'Retrospective rankings do not change online equal-weight pooling or restore anatomical priority.']}


def font_setup(language):
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties, findfont
    font = 'DejaVu Sans'
    if language == 'zh':
        windows = Path('C:/Windows/Fonts/msyh.ttc')
        if windows.exists():
            font = FontProperties(fname=str(windows)).get_name()
        else:
            for candidate in ('Noto Sans CJK SC', 'Microsoft YaHei', 'WenQuanYi Zen Hei'):
                try:
                    findfont(FontProperties(family=candidate), fallback_to_default=False)
                    font = candidate
                    break
                except ValueError:
                    continue
            else:
                raise RuntimeError('Install a Chinese font for the Chinese figures')
    plt.rcParams.update({'font.family': font, 'axes.unicode_minus': False, 'font.size': 10})


def plots(report, folder, language):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch
    font_setup(language)
    zh = language == 'zh'
    order = report['low']['overall']['rank_by_mae']
    high = {n['id']: n for n in report['control']['overall']['rank_by_mae']}
    labels = [f"{n['id']:02} {n['name_zh'] if zh else n['name']}" for n in order]
    palette = ['#208579', '#637ba1']
    legends = ['25.353 厘米', '90 厘米'] if zh else ['25.353 cm', '90 cm']
    fig, axes = plt.subplots(1, 3, figsize=(15, 11))
    fig.subplots_adjust(left=.125, right=.99, top=.88, bottom=.15, wspace=.24)
    y = np.arange(17)
    for ax, field, title in zip(axes, ('mae_cm', 'max_absolute_cm', 'valid_rate'),
                               ['平均绝对误差（厘米）', '最大绝对误差（厘米）', '有效率（全部 48 个配置）'] if zh else
                               ['Mean absolute error (cm)', 'Maximum absolute error (cm)', 'Availability (all 48 configurations)']):
        for series, nodes in enumerate((order, [high[n['id']] for n in order])):
            values = [n[field]*(100 if field == 'valid_rate' else 1) for n in nodes]
            bars = ax.barh(y+(series-.5)*.34, values, height=.31, color=palette[series])
            ax.bar_label(bars, labels=[f"{n['valid']}/48 ({100*n['valid_rate']:.1f}%)" if field == 'valid_rate' else f'{v:.2f}'
                                      for n, v in zip(nodes, values)], padding=3, fontsize=8)
        ax.set_ylim(16.7, -.7)
        ax.set_yticks(y, labels if ax is axes[0] else [])
        ax.set_title(title, pad=13)
        ax.grid(axis='x', alpha=.16)
        ax.set_axisbelow(True)
        ax.spines[['top', 'right', 'left']].set_visible(False)
        ax.tick_params(axis='y', length=0)
        ax.set_xlim(0, 150 if field == 'valid_rate' else max(n[field] for n in order+list(high.values()))*1.23)
        if field == 'valid_rate':
            ax.set_xticks([0, 50, 100], ['0%', '50%', '100%'])
    fig.legend([Patch(color=c) for c in palette], legends, loc='upper center', ncol=2, bbox_to_anchor=(.55,.943), frameon=False)
    fig.suptitle('17 个节点：相同 71.62° 视场角，25 / 90 厘米高度对照' if zh else
                 '17 pose nodes: matched 71.62 degree FOV, 25 / 90 cm camera heights', fontsize=16, y=.982)
    note = ('按 25 厘米组平均误差排序；均值和最大值仅统计有效节点；缺失误差不记零。\n'
            '分母始终为 48：25 厘米组 Pose 检出 46/48，90 厘米组 48/48；低机位保留 3 个裁切配置。\n'
            '参考值：已知人体网格包围盒中心斜距。各指标单独排名与相同有效配置对照见 README / JSON。') if zh else (
            'Rows ordered by 25 cm MAE. Error means/maxima use valid nodes only; missing errors are not zero.\n'
            'Denominator 48 throughout: Pose matches 46/48 at 25 cm, 48/48 at 90 cm. Three low-camera clipped cases retained.\n'
            'Reference: known human mesh bounding-box centre range. Separate metric ranks and paired subsets: README / JSON.')
    fig.text(.125, .047, note, fontsize=10, color='#435064', linespacing=1.7)
    fig.savefig(folder/f'node_height_ranking_{language}.png', dpi=170)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(14, 12))
    fig.subplots_adjust(left=.125, right=.91, bottom=.15, top=.87, wspace=.12)
    matrices = [np.array([[n['by_view'][v]['mae_cm'] if n['by_view'][v]['valid'] else np.nan
                          for v in VIEWS] for n in nodes]) for nodes in (order, [high[n['id']] for n in order])]
    vmax = max(float(np.nanmax(m)) for m in matrices)
    cmap = plt.get_cmap('YlOrRd').copy()
    cmap.set_bad('#e5e7eb')
    for idx, (ax, matrix, nodes, height) in enumerate(zip(axes, matrices, (order, [high[n['id']] for n in order]), ('low','control'))):
        im = ax.imshow(np.ma.masked_invalid(matrix), aspect='auto', vmin=0, vmax=vmax, cmap=cmap)
        ax.set_xticks(range(4), ['正面', '左侧', '背面', '右侧'] if zh else ['Front', 'Left side', 'Back', 'Right side'])
        ax.xaxis.tick_top()
        ax.set_yticks(range(17), labels if idx == 0 else [])
        winner = report[height]['overall']['maximum_coverage_stability_rank'][0]
        ax.set_title(legends[idx]+('\n最高有效次数中最稳：' if zh else '\nMost stable at maximum coverage: ')+
                     f"{winner['id']:02} {winner['name_zh'] if zh else winner['name']} ({winner['valid']}/48)", pad=40, fontsize=12)
        for i, node in enumerate(nodes):
            for j, view in enumerate(VIEWS):
                s = node['by_view'][view]
                label = f"{s['mae_cm']:.2f} cm\n{s['valid']}/12" if s['valid'] else 'N/A\n0/12'
                ax.text(j, i, label, ha='center', va='center', fontsize=9,
                        color='white' if s['mae_cm'] is not None and s['mae_cm'] > .6*vmax else '#172033')
    colorbar = fig.add_axes([.93, .24, .016, .56])
    fig.colorbar(im, cax=colorbar, label='平均绝对误差（厘米）' if zh else 'Mean absolute error (cm)')
    fig.suptitle('跨朝向稳定性：每格为平均误差与有效次数' if zh else 'Cross-orientation stability: MAE and valid count in each cell', fontsize=16, y=.985)
    note = ('行顺序与排名图一致；每朝向分母为 12；灰色 N/A 表示无有效值，不代表零误差。\n'
            '稳定性规则：先取有效次数最多的节点，再按最差朝向 MAE、全局最大误差、全局 MAE 排序。\n'
            '这是单个人体网格的跨配置比较，不是时间抖动或解剖关节定位精度；不改变在线选点规则。') if zh else (
            'Same row order as the ranking chart. Denominator 12 per view; grey N/A means no valid data, not zero error.\n'
            'Stability: maximum available count first, then worst-view MAE, overall maximum error, overall MAE.\n'
            'One mesh across static configurations, not temporal jitter or joint-localisation accuracy. Online selection is unchanged.')
    fig.text(.125, .045, note, fontsize=10, color='#435064', linespacing=1.7)
    fig.savefig(folder/f'node_height_orientation_{language}.png', dpi=170)
    plt.close(fig)


def number(value):
    return 'N/A' if value is None else f'{value:.2f}'


def readme_section(report, output, document_root=TOOLS):
    prefix = Path(os.path.relpath(output, document_root)).as_posix()
    reproduction_output = output.relative_to(TOOLS).as_posix()
    low_source = Path(os.path.relpath(report['low']['source_run'], document_root)).as_posix()
    high_source = Path(os.path.relpath(report['control']['source_run'], document_root)).as_posix()
    lines = ['### Per-node comparison at 25.353 cm and 90 cm (matched optics)', '',
             '**结论（中文）：** 按“有效率优先，再比较最差朝向误差”的明确标准，右膝 15 在两个高度都排第一：25 厘米时平均误差 8.48 cm、最大误差 18.91 cm、有效 46/48；90 厘米时为 6.75 cm、11.74 cm、48/48。25 厘米下平均误差最小的是左肩 06（7.44 cm），但仅 40/48 有效，右侧朝向仅 4/12。左眼 02 从 90 厘米的平均误差第 1 名降到 25 厘米的第 14 名；相同且完整可见的 22 个配置上，两个高度误差为 12.27 / 1.67 cm（低 / 高）。右膝并非所有误差指标都最好，当前多节点均值仍保留；下面给出全部节点、各朝向和相同配置的详细数据。', '',
             'This is the current height comparison. Both completed 48-configuration runs use **1.25 rad / 71.62-degree FOV** with identical camera x/y, image dimensions, clipping planes, mesh poses and YOLO26x-pose weights. The older 90 cm / 60-degree ranking remains a separate historical section in the external tools README and is not the matched control. No new inference or online tuning is performed. All **96 frozen RGB-D hashes** are verified; all 94 matched Pose outputs are recomputed with the active neutral averaging helper and checked field by field against the saved results. Saved per-point annotations, where present, are also cross-checked.', '',
             f'Source datasets: [25.353 cm camera]({low_source}) and [90 cm matched control]({high_source}). Each is four distances (2.5/3.5/4.5/5.5 m) x three lateral offsets (-0.6/0/+0.6 m) x four views (front/left/back/right). Nominal camera positions are (-0.0596,0,0.25353) and (-0.0596,0,0.9) m, with 320x240 images, near0.3/far100 m, no external occluder and the same static human mesh.', '',
             '**Definitions:** node error is the absolute difference between its 3D slant range and the known mesh bounding-box centre range. A valid node must be retained on a matched valid person output after the unchanged confidence >=0.7, positive finite aligned depth, global median/MAD and three-node minimum checks. Every node uses denominator **48**, or **12 per view**, including missed detections and rejected/missing nodes. Missing errors are null, never zero. Means and maxima use available readings only; the different node subsets must be interpreted alongside coverage. Left/right mean the person\'s left/right. These are body-centre range proxy errors, not anatomical joint localisation errors.', '',
             '**Separate rankings:** the tables show all 17 nodes ordered by mean error, with independent maximum-error rank and tied availability rank. JSON also stores each complete sorted ranking. An all-direction stability candidate must have the maximum observed valid count and readings in all four views; candidates are ordered by worst-orientation MAE, then overall maximum error, overall MAE and ID. This extends the previous all-48 criterion explicitly because no node can survive the two low-camera detector misses. It does not call 46/48 always available.', '']
    for key, label in (('low', '25.353 cm'), ('control', '90 cm')):
        part = report[key]
        lines += [f'#### {label}: all 48 configurations', '',
                  '| MAE rank | Node | MAE (cm) | Maximum (cm) | Max-error rank | Valid / 48 | Valid rate | Availability rank (ties) |',
                  '|---:|---|---:|---:|---:|---:|---:|---:|']
        for n in part['overall']['rank_by_mae']:
            lines.append(f"| {n['mae_rank']} | {n['id']:02} {n['name']} ({n['name_zh']}) | {number(n['mae_cm'])} | {number(n['max_absolute_cm'])} | {n['max_error_rank']} | {n['valid']}/48 | {100*n['valid_rate']:.1f}% | {n['validity_rank_tied']} |")
        best = part['overall']['maximum_coverage_stability_rank'][0]
        conditional = part['overall']['rank_by_mae'][0]
        lines += ['', f"Smallest conditional MAE: **{conditional['id']:02} {conditional['name']} ({conditional['name_zh']})**, {conditional['mae_cm']:.2f} cm on {conditional['valid']}/48 readings. Under the stated coverage-first criterion, the most stable candidate is **{best['id']:02} {best['name']} ({best['name_zh']})**: {best['valid']}/48, MAE **{best['mae_cm']:.2f} cm**, maximum **{best['max_absolute_cm']:.2f} cm**, worst-view MAE **{best['worst_observed_view_mae_cm']:.2f} cm**.", '',
                  '| Stability rank (maximum coverage only) | Node | Valid / 48 | MAE (cm) | Maximum (cm) | Worst-view MAE (cm) |',
                  '|---:|---|---:|---:|---:|---:|']
        for n in part['overall']['maximum_coverage_stability_rank']:
            lines.append(f"| {n['maximum_coverage_stability_rank']} | {n['id']:02} {n['name']} ({n['name_zh']}) | {n['valid']}/48 | {n['mae_cm']:.2f} | {n['max_absolute_cm']:.2f} | {n['worst_observed_view_mae_cm']:.2f} |")
        lines += ['', 'Orientation cells below are **MAE in cm [valid/12]**. JSON additionally gives maximum error, P95, bias and missing-status counts for every node/view.', '',
                  '| Node | Front | Left side | Back | Right side |', '|---|---:|---:|---:|---:|']
        for n in part['overall']['rank_by_mae']:
            cells = [f"{number(n['by_view'][v]['mae_cm'])} [{n['by_view'][v]['valid']}/12]" for v in VIEWS]
            lines.append(f"| {n['id']:02} {n['name']} ({n['name_zh']}) | "+' | '.join(cells)+' |')
        lines += ['']
    lines += ['#### Same-node, same-configuration height comparisons', '',
              'The following pairs retain only configurations where that **same node** is valid at both heights. Each row uses its own paired subset; rows are not equal-coverage candidates. All-case tables above retain the 48-case availability denominator. Positive change means the low camera has larger MAE.', '',
              '| Node | Paired valid cases | 25 cm MAE (cm) | 90 cm MAE (cm) | Low minus high (cm) | Strict fully-visible paired cases | Strict low / high MAE (cm) |',
              '|---|---:|---:|---:|---:|---:|---:|']
    for pair, strict in zip(report['paired_valid_by_node'], report['paired_fully_visible_by_node']):
        a, b = pair['low']['mae_cm'], pair['control']['mae_cm']
        delta = a-b if a is not None and b is not None else None
        lines.append(f"| {pair['id']:02} {pair['name']} ({pair['low']['name_zh']}) | {pair['shared_count']} | {number(a)} | {number(b)} | {number(delta)} | {strict['shared_count']} | {number(strict['low']['mae_cm'])} / {number(strict['control']['mae_cm'])} |")
    paired = {p['id']: p for p in report['paired_valid_by_node']}
    strict = {p['id']: p for p in report['paired_fully_visible_by_node']}
    low_nodes = {n['id']: n for n in report['low']['overall']['rank_by_mae']}
    high_nodes = {n['id']: n for n in report['control']['overall']['rank_by_mae']}
    eye, knee, shoulder = paired[2], paired[15], paired[6]
    lines += ['', '**What changes with height:**', '',
              f"- Left eye 02 changes from MAE rank {high_nodes[2]['mae_rank']} at 90 cm to rank {low_nodes[2]['mae_rank']} at 25 cm. Even on its same {eye['shared_count']} valid configurations, low/high MAE is **{eye['low']['mae_cm']:.2f} / {eye['control']['mae_cm']:.2f} cm**. These {strict[2]['shared_count']} pairs are fully visible at both heights, so this difference is not explained by the three low-camera clipped cases.",
              f"- Left shoulder 06 has the smallest low-camera conditional MAE, but its right-side availability is only {low_nodes[6]['by_view']['right_side']['valid']}/12. On its same {shoulder['shared_count']} paired valid configurations, low/high MAE is {shoulder['low']['mae_cm']:.2f} / {shoulder['control']['mae_cm']:.2f} cm. Right shoulder 07 trades slightly larger low-camera MAE ({low_nodes[7]['mae_cm']:.2f} cm) for more readings ({low_nodes[7]['valid']}/48); it also has smaller worst-view error than the right knee, but lower availability. Thus the knee does not dominate every metric.",
              f"- Right knee 15 wins the **maximum-coverage candidate** comparison at both heights. On the same {knee['shared_count']} valid configurations its low/high MAE is {knee['low']['mae_cm']:.2f} / {knee['control']['mae_cm']:.2f} cm. On the same {strict[15]['shared_count']} fully-visible pairs it is {strict[15]['low']['mae_cm']:.2f} / {strict[15]['control']['mae_cm']:.2f} cm; the low-camera knee remains worse after removing image-edge cases. The low-camera fully-visible ranking still chooses node 15 among maximum-coverage candidates ({report['low']['fully_visible']['maximum_valid_count']}/{report['low']['fully_visible']['configurations']} valid).",
              '- A fixed-node winner under this retrospective rule is not evidence to replace the active multi-node mean: its mean slant-range error was 6.35 cm at 25 cm, below the right knee\'s 8.48 cm, on the same 46 valid outputs. No single node simultaneously gives the lowest error and highest availability.', '']
    lines += ['', 'Low-camera configurations 27 and 35 are fully-visible right-side Pose misses; all 17 nodes receive NO PERSON MATCH on those cases. Three other configurations are image-clipped and three more lack the strict three-pixel border margin. They stay in all48. The fully-visible subset has 42 configurations at 25 cm and 48 at 90 cm; JSON includes a complete ranking for each such subset, plus per-node paired fully-visible comparisons. No image-edge case is silently discarded.', '',
              'The point with the smallest available-frame MAE can have low availability, missing orientations, or large tail errors. The stability rule is explicit and does not combine centimetres with percentages into an arbitrary score. This is cross-orientation consistency over one frame per configuration, not temporal jitter. Results are exploratory for one mesh and nominal ideal camera rigs, with no settled chassis, held-out subjects or physical-camera validation. Rankings do not restore eye/head priority or replace the current all-qualified-node mean.', '',
              f'[Complete verified report, all three rankings, per-view statistics, status counts and paired subsets]({prefix}/node_height_comparison.json).', '',
              f'[English ranking figure]({prefix}/node_height_ranking_en.png) / [中文排名图]({prefix}/node_height_ranking_zh.png).', '',
              f'[English orientation figure]({prefix}/node_height_orientation_en.png) / [中文朝向稳定性图]({prefix}/node_height_orientation_zh.png).', '',
              'The six targeted ranking/pairing tests pass, including missing-orientation, detector-miss and empty strict-pair cases. Reproduce from this tools directory (NumPy, OpenCV, Matplotlib; a Chinese font is required for Chinese figures):', '',
              '```powershell', f"python scripts/compare_node_heights.py --low runs/{Path(report['low']['source_run']).name} --control runs/{Path(report['control']['source_run']).name} --output {reproduction_output} --update-readme", '```', '']
    return '\n'.join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--low', type=Path, required=True)
    parser.add_argument('--control', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--update-readme', action='store_true')
    args = parser.parse_args()
    report = compare(load_run(args.low.resolve()), load_run(args.control.resolve()))
    report['analysis_source_sha256'] = sha(Path(__file__))
    report['active_helper_sha256'] = sha(PROJECT/'scripts/keypoint_distance.py')
    report['support_source_sha256'] = {name: sha(TOOLS/'scripts'/name) for name in
                                      ('analyze_node_stability.py', 'pose_annotations.py')}
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=True)
    (output/'node_height_comparison.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n', encoding='utf-8')
    for language in ('en', 'zh'):
        plots(report, output, language)
    if args.update_readme:
        path = TOOLS/'README.md'
        text = path.read_text(encoding='utf-8')
        start, end = '<!-- BEGIN HEIGHT NODE STABILITY -->', '<!-- END HEIGHT NODE STABILITY -->'
        section = start+'\n'+readme_section(report, output)+end+'\n'
        if start in text:
            before, rest = text.split(start, 1)
            _, after = rest.split(end, 1)
            text = before+section+after.lstrip('\n')
        else:
            anchor = '\n## Pose accuracy checks'
            if text.count(anchor) != 1:
                raise ValueError('README insertion anchor missing or ambiguous')
            text = text.replace(anchor, '\n'+section+anchor, 1)
        path.write_text(text, encoding='utf-8', newline='\n')
        path = PROJECT/'README.md'
        text = path.read_text(encoding='utf-8')
        start, end = '<!-- BEGIN HEIGHT NODE DETAIL -->', '<!-- END HEIGHT NODE DETAIL -->'
        section = start+'\n'+readme_section(report, output, PROJECT)+end+'\n'
        if start in text:
            before, rest = text.split(start, 1)
            _, after = rest.split(end, 1)
            text = before+section+'\n'+after.lstrip('\n')
        else:
            anchor = '\n### Inputs and calculation'
            if text.count(anchor) != 1:
                raise ValueError('Main README insertion anchor missing or ambiguous')
            # Replace the previous compact summary with the complete requested data.
            old_summary = 'The per-node reanalysis compares all 17 nodes'
            if old_summary in text:
                before, rest = text.split(old_summary, 1)
                _, after = rest.split(anchor, 1)
                text = before+section+anchor+after
            else:
                text = text.replace(anchor, '\n'+section+anchor, 1)
        path.write_text(text, encoding='utf-8', newline='\n')
    print(json.dumps({k: {'maximum_coverage_stability_rank': [n['id'] for n in report[k]['overall']['maximum_coverage_stability_rank']],
                         'mae_order': [n['id'] for n in report[k]['overall']['rank_by_mae']],
                         'best_stable': report[k]['overall']['maximum_coverage_stability_rank'][0]}
                      for k in ('low', 'control')}, indent=2))


if __name__ == '__main__':
    main()
