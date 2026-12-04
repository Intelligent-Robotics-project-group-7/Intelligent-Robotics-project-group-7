"""Verify frozen-pair records and plot conditional ranging errors by method."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np


def error_stats(values):
    values = np.asarray(values)
    return {'samples':len(values),'mae_cm':float(np.abs(values).mean()*100),
            'p95_absolute_cm':float(np.percentile(np.abs(values),95)*100),
            'max_absolute_cm':float(np.abs(values).max()*100)} if len(values) else {'samples':0}


def comparison(pairs):
    pairs = [p for p in pairs if p[0]['valid'] and p[1]['valid']]
    old = error_stats([a['range_error_m'] for a,b in pairs])
    new = error_stats([b['range_error_m'] for a,b in pairs])
    return {'paired_configurations':len(pairs),'old':old,'new':new,
            'mae_reduction_percent':(1-new['mae_cm']/old['mae_cm'])*100 if pairs and old['mae_cm'] else None}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    args = parser.parse_args()
    root = args.run
    report = json.loads((root/'comparison.json').read_text())
    dataset = json.loads((root/'dataset.json').read_text())
    old_rows = json.loads((root/'yolo26m_frames.json').read_text())
    new_rows = json.loads((root/'yolo26x-pose_frames.json').read_text())
    assert report['complete'] and dataset['complete']
    assert len(dataset['frames']) == len(old_rows) == len(new_rows) == 48
    assert len({(r['distance_setting_m'],r['lateral_setting_m'],r['view']) for r in dataset['frames']}) == 48
    same_box_pairs, full_pairs = [], []
    for source,old,new in zip(dataset['frames'],old_rows,new_rows):
        assert source['id'] == old['id'] == new['id']
        digest = hashlib.sha256((root/source['data']).read_bytes()).hexdigest()
        assert digest == source['data_sha256'] == old['data_sha256'] == new['data_sha256']
        assert source['external_occlusion'] is False
        assert old['replay_returned'] and new['replay_returned']
        same_box_pairs.append((new['estimates']['center'],new['estimates']['pose']))
        full_pairs.append((old['estimates']['center'],new['estimates']['pose']))
    audits = {}
    for name,rows,key in [('legacy_full_pipeline',old_rows,'center'),('same_pose_boxes_center',new_rows,'center'),
                          ('pose_filtered_mean',new_rows,'pose')]:
        estimates = [r['estimates'][key] for r in rows if r['estimates'][key]['valid']]
        total_pixels = sum(p['sampled_pixels'] for p in estimates)
        body_pixels = sum(p['sampled_body_pixels'] for p in estimates)
        audits[name] = {'valid_outputs':len(estimates),'total_configurations':48,
                        'sampled_body_pixels':body_pixels,'total_sampled_pixels':total_pixels,
                        'body_pixel_fraction':body_pixels/total_pixels if total_pixels else None,
                        'range_error':error_stats([p['range_error_m'] for p in estimates]),
                        'position_mae_cm':100*float(np.mean([p['position_error_m'] for p in estimates])) if estimates else None}
    result = {'verified_dataset_hashes':48,'distinct_configurations':48,
              'distinct_rgb_hashes':len({r['rgb_sha256'] for r in dataset['frames']}),
              'same_boxes':comparison(same_box_pairs),'full_pipelines':comparison(full_pairs),'methods':audits,
              'by_distance':{},'by_view':{}}
    for label,field,values in [('by_distance','distance_setting_m',[2.5,3.5,4.5,5.5]),
                              ('by_view','view',['front','left_side','back','right_side'])]:
        for value in values:
            indices = [i for i,r in enumerate(dataset['frames']) if r[field]==value]
            result[label][str(value)] = {'same_boxes':comparison([same_box_pairs[i] for i in indices]),
                                        'full_pipelines':comparison([full_pairs[i] for i in indices])}
    (root/'paired_analysis.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf-8')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    font_file = Path('C:/Windows/Fonts/msyh.ttc')
    chinese = font_file.is_file()
    if chinese:
        plt.rcParams['font.family'] = FontProperties(fname=str(font_file)).get_name()
    plt.rcParams['axes.unicode_minus'] = False
    fig,axes = plt.subplots(1,2,figsize=(12,5.5),layout='constrained')
    colors = {'front':'#1f77b4','left_side':'#e58b20','back':'#24955b','right_side':'#c64b6b'}
    labels = {'front':'正面','left_side':'左侧','back':'背面','right_side':'右侧'} if chinese else {k:k for k in colors}
    for ax,pairs,title in zip(axes,[same_box_pairs,full_pairs],
                              ['相同 Pose 检测框：仅比较测距','原 YOLO26m 与新 Pose 流程'] if chinese else ['Same Pose boxes: ranging only','Old YOLO26m vs new Pose pipeline']):
        limit = .1
        for view in colors:
            selected = [p for r,p in zip(dataset['frames'],pairs) if r['view']==view and p[0]['valid'] and p[1]['valid']]
            x = np.array([abs(a['range_error_m'])*100 for a,b in selected])
            y = np.array([abs(b['range_error_m'])*100 for a,b in selected])
            if len(x):
                limit = max(limit,float(x.max()),float(y.max()))
            ax.scatter(x,y,label=labels[view],color=colors[view],s=38,alpha=.8,edgecolors='white',linewidths=.4)
        limit *= 1.08
        ax.plot([0,limit],[0,limit],'--',color='#888888',linewidth=1)
        ax.set(xlim=(0,limit),ylim=(0,limit),title=title,
               xlabel='旧正中心绝对误差（厘米）' if chinese else 'Old centre absolute error (cm)',
               ylabel='新骨架均值绝对误差（厘米）' if chinese else 'Pose mean absolute error (cm)')
        ax.set_aspect('equal')
        ax.grid(alpha=.2)
        ax.legend(fontsize=9)
    fig.suptitle('无遮挡测距对比：48 个配置；虚线下方表示新方法误差更小' if chinese else 'Unoccluded comparison: 48 configurations; below diagonal favours pose',fontsize=13)
    fig.savefig(root/'unoccluded_error_comparison.png',dpi=180)
    plt.close(fig)
    print(json.dumps(result,indent=2))


if __name__ == '__main__':
    main()
