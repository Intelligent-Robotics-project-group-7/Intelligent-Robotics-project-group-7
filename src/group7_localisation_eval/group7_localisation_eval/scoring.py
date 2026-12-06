"""ZH: 统一时间、参考系与真值距离评分，保留失败和无输出时段。
EN: Common time/frame/ground-truth-distance scoring that retains failures and missing output.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics as st
import yaml
from .core import interpolate_truth, gap_statistics, wrap
from .temporal_coverage import supported_coverage, VERSION as COVERAGE_VERSION


def distribution(values):
    """ZH: 无数据时保持缺失，不填零。 EN: Preserve missing metrics rather than filling zeros."""
    values=[float(v) for v in values if v is not None and math.isfinite(v)]
    return {'n':len(values),'mean':st.mean(values) if values else None,
            'sample_sd':st.stdev(values) if len(values)>1 else None,'median':st.median(values) if values else None}


def read_jsonlines(path):
    """ZH: 只允许末行截断，其他损坏行须显式报错。
    EN: Tolerate only an incomplete final line; flag corruption elsewhere.
    """
    if not path.exists():return []
    lines=path.read_text().splitlines();rows=[]
    for i,line in enumerate(lines):
        if not line.strip():continue
        try:rows.append(json.loads(line))
        except ValueError:
            if i!=len(lines)-1:raise
    return rows


def score_trial(directory, config, route):
    """ZH: 当前组导航 TF 对齐到真值；不对轨迹做额外最佳拟合。
    EN: Score the navigation TF against truth without best-fit trajectory realignment.
    """
    directory=Path(directory)
    status=json.loads((directory/'route_status.json').read_text())
    result={'trial_id':status['trial_id'],'group':status['group'],'state':status['state'],
            'route_complete':bool(status['route_complete']),'completed_waypoints':status['completed_waypoints'],
            'expected_waypoints':status['expected_waypoints'],'failure_reason':status.get('failure_reason'),
            'initialisation_invalid':status['state']=='INITIALISATION_INVALID',
            'navigation_sim_s':None,'navigation_wall_s':None,'failed_elapsed_sim_s':None,'failed_elapsed_wall_s':None,
            'rmse_xy_m':None,'rmse_yaw_deg':None,'mean_position_error_m':None,'max_position_error_m':None,
            'distance_gt_m':None,'distance_gt_partial_m':None,'return_position_error_m':None,'return_heading_error_deg':None,
            'return_true_success':None,'bumper_contact_episodes':None,'manual_intervention':'not_independently_measured',
            'paired_count':0,'discarded_estimate_count':0,'effective_pose_coverage':0.,'valid_for_comparison':False,
            'alignment':'fixed preparation-time SE2; initial absolute registration error excluded',
            'comparison_invalid_reasons':[]}
    start,end=status.get('navigation_start_sim_s'),status.get('navigation_end_sim_s')
    health=read_jsonlines(directory/'health.jsonl');events=read_jsonlines(directory/'waypoint_events.jsonl')
    result['raw_estimator_source']={'A':'slam_raw','B':'pf_raw','C':'odom_map_raw'}[status['group']]
    if health:
        last=health[-1]
        result['tf_authority']=last.get('authority')
        result['bumper_contact_episodes']=last.get('bumper_contact_episodes') if last.get('hazard_messages',0) else None
        result['collision_scope']='Bumper hazard messages only; not exhaustive body contacts.'
        if last.get('clock_resets'):result['comparison_invalid_reasons'].append('clock_reset')
        if not last.get('authority',{}).get('valid'):result['comparison_invalid_reasons'].append('tf_authority_conflict_or_missing')
        if last.get('truth_wrong_child') or last.get('truth_wrong_frame'):result['comparison_invalid_reasons'].append('truth_reference_mismatch')
    else:result['comparison_invalid_reasons'].append('no_health_records')
    if start is None or end is None or end<=start:
        result['comparison_invalid_reasons'].append('no_navigation_window')
        (directory/'metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False))
        return result
    elapsed_sim=end-start;elapsed_wall=status['navigation_end_wall_s']-status['navigation_start_wall_s']
    if result['route_complete']:result.update(navigation_sim_s=elapsed_sim,navigation_wall_s=elapsed_wall)
    else:result.update(failed_elapsed_sim_s=elapsed_sim,failed_elapsed_wall_s=elapsed_wall)
    result['effective_sim_wall_ratio']=elapsed_sim/elapsed_wall if elapsed_wall>0 else None
    with (directory/'poses.csv').open(newline='') as file:raw=list(csv.DictReader(file))
    for row in raw:
        for key in ('source_stamp','x','y','yaw_rad'):row[key]=float(row[key])
    truth=sorted({r['source_stamp']:(r['source_stamp'],r['x'],r['y'],r['yaw_rad']) for r in raw if r['source']=='ground_truth_map' and r['valid']=='1' and r['reference_frame']=='map' and r['body_frame']=='base_link'}.values())
    truth_window=[r for r in truth if start<=r[0]<=end]
    estimates=[r for r in raw if r['source']=='estimate_nav_tf' and start<=r['source_stamp']<=end]
    raw_method=[r['source_stamp'] for r in raw if r['source']==result['raw_estimator_source'] and start<=r['source_stamp']<=end]
    result['raw_estimator_gaps']=gap_statistics(raw_method,start,end)
    if not raw_method:result['comparison_invalid_reasons'].append('no_raw_output_from_selected_estimator')
    result['estimate_total_count']=len(estimates);result['truth_samples_in_window']=len(truth_window)
    tolerance=config['timing']['match_tolerance_s'];period=config['timing']['evaluation_period_s']
    paired=[];discard={};seen=set()
    for row in estimates:
        reason=None;t=row['source_stamp']
        if row['reference_frame']!='map' or row['body_frame']!='base_link':reason='estimate_reference_mismatch'
        elif row['valid']!='1':reason=row['invalid_reason'] or 'invalid_estimate'
        elif t in seen:reason='duplicate_source_stamp'
        else:
            association=interpolate_truth(truth,t,tolerance)
            if association is None:reason='no_truth_within_tolerance'
        seen.add(t)
        if reason:discard[reason]=discard.get(reason,0)+1;continue
        gt,dt=association
        error=math.hypot(row['x']-gt[0],row['y']-gt[1]);angle=math.degrees(wrap(row['yaw_rad']-gt[2]))
        paired.append({'source_stamp':t,'elapsed_sim_s':t-start,'est_x':row['x'],'est_y':row['y'],'est_yaw_rad':row['yaw_rad'],
                       'gt_x':gt[0],'gt_y':gt[1],'gt_yaw_rad':gt[2],'position_error_m':error,'heading_error_deg':angle,'max_bracket_dt_s':dt})
    result.update(paired_count=len(paired),discarded_estimate_count=sum(discard.values()),discard_reasons=discard)
    expected_bins=max(1,int(math.ceil(elapsed_sim/period)))
    occupied_bins={min(expected_bins-1,int((r['source_stamp']-start)/period)) for r in paired}
    result['expected_pose_bins']=expected_bins;result['legacy_binned_pose_coverage']=len(occupied_bins)/expected_bins
    result['coverage_method']=COVERAGE_VERSION
    result['effective_pose_coverage']=supported_coverage([r['source_stamp'] for r in paired],start,end,period)
    result['paired_gaps']=gap_statistics([r['source_stamp'] for r in paired],start,end)
    result['estimate_gaps']=gap_statistics([r['source_stamp'] for r in estimates if r['valid']=='1'],start,end)
    if paired:
        errors=[r['position_error_m'] for r in paired];angles=[r['heading_error_deg'] for r in paired]
        result.update(rmse_xy_m=math.sqrt(st.mean(v*v for v in errors)),rmse_yaw_deg=math.sqrt(st.mean(v*v for v in angles)),
                      mean_position_error_m=st.mean(errors),max_position_error_m=max(errors),
                      mean_bracket_dt_s=st.mean(r['max_bracket_dt_s'] for r in paired),max_bracket_dt_s=max(r['max_bracket_dt_s'] for r in paired))
    else:result['comparison_invalid_reasons'].append('no_timestamp_pairs')
    # ZH: 在统一 0.1 s 网格上累计真值；有缺口时完整距离保持缺失，只报告部分值。
    # EN: Accumulate truth on the common 0.1 s grid; gaps yield only a labelled partial distance.
    sample_times=[start+i*period for i in range(int(math.floor(elapsed_sim/period))+1)]
    if not sample_times or end-sample_times[-1]>1e-8:sample_times.append(end)
    previous=None;distance=0.;missing=0;jumps=0;valid_points=0
    for t in sample_times:
        point=interpolate_truth(truth,t,tolerance)
        if point is None:missing+=1;previous=None;continue
        xyz=point[0];valid_points+=1
        if previous:
            d=math.hypot(xyz[0]-previous[1][0],xyz[1]-previous[1][1])
            if d>config['timing']['truth_speed_guard_mps']*(t-previous[0])+1e-4:jumps+=1
            else:distance+=d
        previous=(t,xyz)
    result.update(distance_gt_partial_m=distance,distance_gt_grid_coverage=valid_points/len(sample_times),truth_discontinuities=jumps)
    if missing==0 and jumps==0:result['distance_gt_m']=distance
    if jumps:result['comparison_invalid_reasons'].append('truth_discontinuity')
    final_stamp=status.get('final_stopped_sim_s')
    final=interpolate_truth(truth,final_stamp,tolerance) if final_stamp is not None else None
    target=route[-1]
    if final:
        p=final[0];position=math.hypot(p[0]-target['x'],p[1]-target['y']);heading=abs(math.degrees(wrap(p[2]-target['yaw'])))
        result.update(return_position_error_m=position,return_heading_error_deg=heading,
                      return_reference='Final stopped true pose versus fixed final waypoint; no per-trial reset alignment',
                      return_true_success=bool(result['route_complete'] and position<=config['return_limits']['position_m'] and heading<=config['return_limits']['heading_deg']))
    elif not result['route_complete']:result['return_true_success']=False
    result['recovery_count']=sum(max([e.get('number_of_recoveries',0) for e in events if e['event'] in ('feedback','goal_finished') and e.get('waypoint_id')==p['id']],default=0) for p in route)
    result['goal_retry_count']=0
    result['waypoint_outcomes']=[e for e in events if e['event'] in ('goal_finished','goal_rejected')]
    # ZH: 碰撞观测只覆盖导航窗口；没有连续 hazard 心跳时保持“未测量”。
    # EN: Restrict contact observations to the navigation window; missing hazard coverage remains unmeasured.
    nav_health=[h for h in health if start<=h.get('sim_s',-1)<=end]
    hazard_covered=bool(nav_health) and all(h['sim_s']-h.get('last_sources',{}).get('hazard',-1e9)<=1. for h in nav_health)
    result['bumper_contact_episodes']=None
    result['collision_measurement_coverage']='available' if hazard_covered else 'not_measured_or_incomplete'
    if hazard_covered:
        contacts=[h['sim_s'] for h in read_jsonlines(directory/'hazards.jsonl') if start<=h['sim_s']<=end and 1 in h['types']]
        result['bumper_contact_episodes']=sum(1 for i,t in enumerate(contacts) if i==0 or t-contacts[i-1]>.5)
    result['valid_for_comparison']=not result['comparison_invalid_reasons'] and result['effective_pose_coverage']>=config['timing']['minimum_coverage']
    if result['effective_pose_coverage']<config['timing']['minimum_coverage']:result['comparison_invalid_reasons'].append('low_pose_coverage')
    if paired:
        with (directory/'matched_trajectory.csv').open('w',newline='') as file:
            writer=csv.DictWriter(file,fieldnames=list(paired[0]));writer.writeheader();writer.writerows(paired)
    (directory/'metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False))
    return result


def score_or_record_error(directory,config,route):
    """ZH: 损坏或不完整记录仍保留在尝试次数中，不用编造数值补齐。
    EN: Corrupt/incomplete records remain attempted trials without fabricated numeric replacements.
    """
    try:return score_trial(directory,config,route)
    except Exception as exc:
        directory=Path(directory)
        try:state=json.loads((directory/'route_status.json').read_text())
        except Exception:state={}
        try:manifest=json.loads((directory/'trial_manifest.json').read_text())
        except Exception:manifest={}
        result={'trial_id':state.get('trial_id',directory.name),'group':state.get('group',manifest.get('group','UNKNOWN')),
                'state':state.get('state','INCOMPLETE_RECORD'),'route_complete':bool(state.get('route_complete',False)),
                'completed_waypoints':state.get('completed_waypoints',0),'expected_waypoints':state.get('expected_waypoints'),
                'failure_reason':state.get('failure_reason'),'initialisation_invalid':state.get('state')=='INITIALISATION_INVALID',
                'valid_for_comparison':False,'comparison_invalid_reasons':['scoring_error'],'scoring_error':repr(exc),
                'rmse_xy_m':None,'rmse_yaw_deg':None,'navigation_sim_s':None,'navigation_wall_s':None,'distance_gt_m':None,
                'return_position_error_m':None,'return_heading_error_deg':None,'effective_pose_coverage':0.}
        (directory/'metrics.json').write_text(json.dumps(result,indent=2,allow_nan=False))
        return result


def summarise(results):
    """ZH: 各轮为统计单位，失败时间不混入成功完成耗时。
    EN: Use trials as statistical units; exclude failure elapsed times from successful completion times.
    """
    output={}
    metrics=['rmse_xy_m','rmse_yaw_deg','navigation_sim_s','navigation_wall_s','distance_gt_m','return_position_error_m','return_heading_error_deg','effective_pose_coverage']
    for group in ('A','B','C'):
        rows=[r for r in results if r['group']==group]
        valid=[r for r in rows if r['valid_for_comparison']]
        succeeded=[r for r in rows if r['route_complete']]
        output[group]={'attempted_trials':len(rows),'completed_trials':sum(r['route_complete'] for r in rows),
                       'completion_rate':sum(r['route_complete'] for r in rows)/len(rows) if rows else None,
                       'initialisation_invalid':sum(r['initialisation_invalid'] for r in rows),
                       'valid_localisation_trials':len(valid),'all_trials_metrics':{k:distribution(r.get(k) for r in rows) for k in metrics},
                       'successful_route_metrics':{k:distribution(r.get(k) for r in succeeded) for k in metrics},
                       'valid_localisation_metrics':{k:distribution(r.get(k) for r in valid) for k in ['rmse_xy_m','rmse_yaw_deg']}}
    return output


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',required=True)
    args=parser.parse_args();root=Path(args.root);config=yaml.safe_load((root/'config/experiment.yaml').read_text());route=yaml.safe_load((root/'config/waypoints.yaml').read_text())['waypoints']
    rows=[]
    for directory in sorted((root/'results').glob('*')):
        if directory.is_dir() and (directory/'route_status.json').exists():rows.append(score_or_record_error(directory,config,route))
    (root/'results/summary.json').write_text(json.dumps({'data_origin':'Actual runs only; tests and map preparation are excluded.','trials':rows,'groups':summarise(rows)},indent=2,allow_nan=False))
    print(json.dumps(summarise(rows),indent=2))


if __name__=='__main__':main()
