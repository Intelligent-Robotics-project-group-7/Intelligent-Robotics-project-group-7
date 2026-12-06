"""ZH: 软件单元测试使用解析夹具，不能计为实测导航试验。
EN: Analytical software-test fixtures are never counted as measured navigation trials.
"""
import csv
import json
import math
from pathlib import Path
import pytest
from group7_localisation_eval.core import compose,inverse,wrap,interpolate_truth,gap_statistics,freshness,seeded_order
from group7_localisation_eval.scoring import score_trial,summarise,distribution


@pytest.mark.parametrize('pose',[(2.,-3.,.7),(-10.,4.,-2.9),(0.,0.,math.pi)])
def test_fixed_registration_inverse(pose):
    """ZH: 任意固定平移与旋转应可逆，不能假设 world=map。
    EN: Nonidentity fixed world/map registration must be invertible.
    """
    assert compose(pose,inverse(pose))==pytest.approx((0,0,0),abs=1e-12)


def test_heading_wrap_at_pi():
    assert math.degrees(wrap(math.radians(-179)-math.radians(179)))==pytest.approx(2)


def test_truth_interpolation_wraps_heading():
    truth=[(1.,0.,0.,math.radians(179)),(1.2,2.,0.,math.radians(-179))]
    result=interpolate_truth(truth,1.1,.101)
    assert result[0][0]==pytest.approx(1.)
    assert abs(result[0][2])==pytest.approx(math.pi)


@pytest.mark.parametrize('stamp',[0.,3.,1.5])
def test_no_extrapolation_or_long_gap(stamp):
    assert interpolate_truth([(1.,0.,0.,0.),(2.,1.,0.,0.)],stamp,.1) is None


def test_empty_estimate_has_full_missing_interval():
    assert gap_statistics([],10,25)=={'sample_count':0,'longest_gap_sim_s':15}


def test_gap_includes_initial_and_final_boundaries():
    assert gap_statistics([3,4],0,10)['longest_gap_sim_s']==6


@pytest.mark.parametrize('source,expected',[(None,False),(8.,False),(10.2,False),(9.8,True)])
def test_stale_future_or_missing_corrections(source,expected):
    assert freshness(10.,source,.6,.1)==expected


def test_rotating_schedule_balances_position():
    orders=[seeded_order(i) for i in range(3)]
    assert all(set(order)=={'A','B','C'} for order in orders)
    assert all({order[i] for order in orders}=={'A','B','C'} for i in range(3))


def fixture(directory,group='A',success=True,missing=False,truth_gap=False):
    """ZH: 明确为测试夹具，写入 pytest 临时目录而非真实 results。
    EN: Explicit fixture data go only to pytest temporary directories, never measured results.
    """
    directory.mkdir(exist_ok=True)
    state={'trial_id':'SOFTWARE_TEST_NOT_MEASURED','group':group,'state':'SUCCEEDED' if success else 'FAILED',
           'completed_waypoints':1 if success else 0,'expected_waypoints':1,'route_complete':success,
           'failure_reason':None if success else 'ABORTED','navigation_start_sim_s':0.,'navigation_end_sim_s':.4,
           'navigation_start_wall_s':10.,'navigation_end_wall_s':11.,'final_stopped_sim_s':.4}
    (directory/'route_status.json').write_text(json.dumps(state))
    provider={'A':'slam_toolbox','B':'particle_filter_node','C':'pose_odom_node'}[group]
    (directory/'health.jsonl').write_text(json.dumps({'sim_s':.4,'authority':{'valid':True,'publishers':[provider]},'clock_resets':0,'hazard_messages':0})+'\n')
    (directory/'waypoint_events.jsonl').write_text(json.dumps({'event':'goal_finished','waypoint_id':'home','status':'SUCCEEDED' if success else 'ABORTED'})+'\n')
    headers=['source_stamp','x','y','yaw_rad','source','valid','reference_frame','body_frame','invalid_reason']
    method={'A':'slam_raw','B':'pf_raw','C':'odom_map_raw'}[group]
    with (directory/'poses.csv').open('w',newline='') as file:
        writer=csv.DictWriter(file,fieldnames=headers);writer.writeheader()
        for i in range(5):
            t=i*.1
            if not (truth_gap and i in (1,2,3)):
                writer.writerow(dict(zip(headers,[t,1.,0.,math.radians(179),'ground_truth_map',1,'map','base_link',''])))
            if not missing:
                for name in ('estimate_nav_tf',method):writer.writerow(dict(zip(headers,[t,0.,0.,math.radians(-179),name,1,'map','base_link',''])))
    config={'timing':{'match_tolerance_s':.051,'evaluation_period_s':.1,'truth_speed_guard_mps':1.,'minimum_coverage':.9},
            'return_limits':{'position_m':.2,'heading_deg':15.}}
    route=[{'id':'home','x':0.,'y':0.,'yaw':math.pi}]
    return config,route


@pytest.mark.parametrize('group',['A','B','C'])
def test_all_arms_use_same_rmse_and_true_return(tmp_path,group):
    config,route=fixture(tmp_path,group)
    result=score_trial(tmp_path,config,route)
    assert result['rmse_xy_m']==pytest.approx(1.)
    assert result['rmse_yaw_deg']==pytest.approx(2.)
    assert result['paired_count']==5
    assert result['route_complete'] is True
    assert result['return_true_success'] is False
    assert result['return_position_error_m']==pytest.approx(1.)
    assert result['bumper_contact_episodes'] is None


def test_failure_time_does_not_become_completion_time(tmp_path):
    config,route=fixture(tmp_path,success=False)
    result=score_trial(tmp_path,config,route)
    assert result['navigation_sim_s'] is None
    assert result['failed_elapsed_sim_s']==pytest.approx(.4)
    summary=summarise([result])['A']
    assert summary['attempted_trials']==1 and summary['completion_rate']==0
    assert summary['successful_route_metrics']['navigation_sim_s']['n']==0


def test_pf_silence_is_not_omitted(tmp_path):
    config,route=fixture(tmp_path,group='B',missing=True)
    result=score_trial(tmp_path,config,route)
    assert result['paired_count']==0 and result['rmse_xy_m'] is None
    assert result['effective_pose_coverage']==0
    assert result['raw_estimator_gaps']['longest_gap_sim_s']==pytest.approx(.4)
    assert result['valid_for_comparison'] is False


def test_truth_gap_does_not_produce_fictitious_complete_distance(tmp_path):
    config,route=fixture(tmp_path,truth_gap=True)
    result=score_trial(tmp_path,config,route)
    assert result['distance_gt_m'] is None
    assert result['distance_gt_grid_coverage']<1
    assert result['discarded_estimate_count']==3


def test_initialisation_failure_remains_in_denominator(tmp_path):
    (tmp_path/'route_status.json').write_text(json.dumps({'trial_id':'SOFTWARE_TEST_NOT_MEASURED','group':'C','state':'INITIALISATION_INVALID','route_complete':False,'completed_waypoints':0,'expected_waypoints':4,'failure_reason':'start_check_failed'}))
    result=score_trial(tmp_path,{'timing':{}},[])
    summary=summarise([result])['C']
    assert summary['attempted_trials']==1 and summary['initialisation_invalid']==1
    assert summary['completion_rate']==0 and result['rmse_xy_m'] is None


def test_frames_cannot_be_silently_compared(tmp_path):
    config,route=fixture(tmp_path)
    text=(tmp_path/'poses.csv').read_text();(tmp_path/'poses.csv').write_text(text.replace('estimate_nav_tf,1,map','estimate_nav_tf,1,odom'))
    result=score_trial(tmp_path,config,route)
    assert result['paired_count']==0
    assert result['discard_reasons']['estimate_reference_mismatch']==5


def test_single_trial_sd_is_missing_not_zero():
    assert distribution([None,2.])=={'n':1,'mean':2.,'sample_sd':None,'median':2.}
