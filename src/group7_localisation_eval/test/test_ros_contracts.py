"""ZH: 隔离 DDS 域内的假动作服务器测试，仅验证软件契约，不是 Nav2 实测。
EN: Fake action-server tests in an isolated DDS domain validate software contracts, not measured Nav2 navigation.
"""
import json
import os
from pathlib import Path
import threading
import time
import subprocess
import signal
from types import SimpleNamespace
import pytest
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer,GoalResponse,CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from nav2_msgs.action import NavigateToPose
from group7_localisation_eval.waypoints import FixedWaypointRunner


class FakeRunner(FixedWaypointRunner):
    """ZH: 只隔离初始化依赖，沿用真实的目标发送、等待和状态处理代码。
    EN: Stub initialisation dependencies only; retain actual goal sequencing and status handling.
    """
    def __init__(self,args):
        self.test_start=time.monotonic()
        super().__init__(args)

    def now(self):return time.monotonic()-self.test_start

    def ready(self):return self.nav.wait_for_server(timeout_sec=5),''

    def start_check(self):return True

    def snapshot_parameters(self):pass

    def undock_uniformly(self):return True,''

    def wait_stopped(self,*args,**kwargs):return True


@pytest.mark.parametrize('behaviour,expected_count,expected_complete',[
    ('success',3,True),('abort_second',2,False),('reject_second',2,False),('timeout_second',2,False)])
def test_wait_for_result_and_never_skip_failed_goal(tmp_path,behaviour,expected_count,expected_complete):
    assert os.environ.get('ROS_DOMAIN_ID')=='44','ROS software tests must use isolated domain 44'
    rclpy.init(args=[]);trace=[]
    server_node=Node('eval_FAKE_action_server_NOT_MEASURED')
    def goal_callback(goal):
        x=goal.pose.pose.position.x;trace.append(('received',x,time.monotonic()))
        return GoalResponse.REJECT if behaviour=='reject_second' and x==2 else GoalResponse.ACCEPT
    def execute(handle):
        x=handle.request.pose.pose.position.x
        duration=.4 if behaviour=='timeout_second' and x==2 else .02
        started=time.monotonic()
        while time.monotonic()-started<duration:
            if handle.is_cancel_requested:
                handle.canceled();trace.append(('canceled',x,time.monotonic()));return NavigateToPose.Result()
            time.sleep(.005)
        if behaviour=='abort_second' and x==2:handle.abort()
        else:handle.succeed()
        trace.append(('done',x,time.monotonic()))
        return NavigateToPose.Result()
    action=ActionServer(server_node,NavigateToPose,'/navigate_to_pose',execute_callback=execute,
                        goal_callback=goal_callback,cancel_callback=lambda _:CancelResponse.ACCEPT,
                        callback_group=ReentrantCallbackGroup())
    executor=MultiThreadedExecutor(num_threads=3);executor.add_node(server_node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    config={'timeouts':{'acceptance_wall_s':5.,'goal_sim_s':10.,'goal_wall_s':.08 if behaviour=='timeout_second' else 5.,'route_sim_s':20.,'route_wall_s':20.},'timing':{'localisation_gap_abort_s':2.}}
    (tmp_path/'config.yaml').write_text(yaml.safe_dump(config))
    (tmp_path/'route.yaml').write_text(yaml.safe_dump({'waypoints':[{'id':str(i),'x':float(i),'y':0.,'yaw':0.} for i in (1,2,3)]}))
    (tmp_path/'health.json').write_text(json.dumps({'authority':{'valid':True}}))
    runner=FakeRunner(SimpleNamespace(config=str(tmp_path/'config.yaml'),waypoints=str(tmp_path/'route.yaml'),output=str(tmp_path),group='A',trial='SOFTWARE_TEST_NOT_MEASURED'))
    try:
        runner.run()
        assert runner.state['route_complete']==expected_complete
        received=[t for t in trace if t[0]=='received']
        assert len(received)==expected_count
        assert [r[1] for r in received]==[float(i) for i in range(1,expected_count+1)]
        for i in range(1,len(received)):
            previous_done=next(t[2] for t in trace if t[0]=='done' and t[1]==received[i-1][1])
            assert received[i][2]>=previous_done
        if behaviour=='abort_second':assert runner.state['failure_reason']=='ABORTED'
        if behaviour=='reject_second':assert runner.state['failure_reason']=='goal_rejected'
        if behaviour=='timeout_second':assert runner.state['failure_reason']=='goal_wall_watchdog'
    finally:
        runner.events.close();runner.destroy_node();action.destroy();executor.shutdown(timeout_sec=3);thread.join(timeout=3);server_node.destroy_node();rclpy.try_shutdown()


@pytest.mark.parametrize('second_name',['unexpected_localiser','pose_odom_node'])
def test_tf_source_audit_detects_two_broadcasters(tmp_path,second_name):
    """ZH: 验证消息 GID 来源识别，不把 tf2_echo 有数据当成无冲突证明。
    EN: Verify per-message GID attribution, not merely the presence of a TF result.
    """
    from geometry_msgs.msg import TransformStamped
    from tf2_msgs.msg import TFMessage
    from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
    from group7_localisation_eval.logger import EvaluationLogger
    assert os.environ.get('ROS_DOMAIN_ID')=='44'
    config={'ground_truth':{'topic':'/unit_truth','child_frame':'turtlebot4','message_frame':'unit_world','model_to_base_se2':[0.,0.,0.]},'world_to_map_se2':[0.,0.,0.],'timing':{'estimate_max_age_s':.6}}
    (tmp_path/'config.yaml').write_text(yaml.safe_dump(config))
    audit=subprocess.Popen(['ros2','run','group7_tf_audit','tf_authority_audit'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL,start_new_session=True)
    rclpy.init(args=[])
    logger=EvaluationLogger(SimpleNamespace(config=str(tmp_path/'config.yaml'),output=str(tmp_path),group='C',trial='SOFTWARE_TEST_NOT_MEASURED'))
    good=Node('pose_odom_node');bad=Node(second_name)
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher=good.create_publisher(TFMessage,'/tf_static',qos)
    unexpected=bad.create_publisher(TFMessage,'/tf_static',qos)
    transform=TransformStamped();transform.header.frame_id='map';transform.child_frame_id='odom';transform.transform.rotation.w=1.
    executor=MultiThreadedExecutor(num_threads=2)
    for node in (logger,good,bad):executor.add_node(node)
    try:
        publisher.publish(TFMessage(transforms=[transform]))
        deadline=time.monotonic()+4
        while time.monotonic()<deadline and not logger.authority()['valid']:
            executor.spin_once(timeout_sec=.05)
        logger.refresh_graph();assert logger.authority()['valid'],(logger.authority(),logger.provider_records[-2:])
        unexpected.publish(TFMessage(transforms=[transform]))
        deadline=time.monotonic()+4
        while time.monotonic()<deadline and len(logger.provider_gids)<2:
            executor.spin_once(timeout_sec=.05)
        logger.refresh_graph();assert not logger.authority()['valid']
        assert set(logger.authority()['publishers'])=={'pose_odom_node',second_name}
    finally:
        executor.shutdown(timeout_sec=3);logger.destroy_node();good.destroy_node();bad.destroy_node();rclpy.try_shutdown()
        os.killpg(audit.pid,signal.SIGINT);audit.wait(timeout=5)


def test_pf_stale_correction_cannot_publish_fresh_tf():
    """ZH: 真实 ROS 广播回调在源修正过期时必须不发送。
    EN: The actual ROS broadcast callback must send nothing for an expired source correction.
    """
    from rclpy.parameter import Parameter
    from group7_localisation_eval.pf_authority import TimedParticleFilter
    assert os.environ.get('ROS_DOMAIN_ID')=='44'
    rclpy.init(args=['--ros-args','-p','publish_map_to_odom:=true'])
    node=TimedParticleFilter();sent=[]
    node.tf_broadcaster.sendTransform=lambda msg:sent.append(msg)
    try:
        now=node.get_clock().now().nanoseconds*1e-9
        node.last_odom_stamp_s=now;node.correction=((0.,0.,0.),now-2.)
        node._publish_map_to_odom();assert not sent
        node.correction=((0.,0.,0.),now);node._publish_map_to_odom();assert len(sent)==1
        node.correction=((0.,0.,0.),now-2.);node._publish_map_to_odom();assert len(sent)==1
        node.correction=((0.,0.,0.),now);node.last_odom_stamp_s=now-2.;node._publish_map_to_odom();assert len(sent)==1
    finally:node.destroy_node();rclpy.try_shutdown()


def test_snapshot_records_actual_running_parameters(tmp_path):
    """ZH: 通过真实 ROS 参数服务读取运行值，不照抄 YAML 文件。
    EN: Read running values through real ROS parameter services instead of copying YAML.
    """
    assert os.environ.get('ROS_DOMAIN_ID')=='44'
    rclpy.init(args=[])
    names=['map_server','controller_server','planner_server','bt_navigator','velocity_smoother',
           'collision_monitor','local_costmap/local_costmap','global_costmap/global_costmap','slam_toolbox']
    nodes=[];executor=MultiThreadedExecutor(num_threads=4)
    for qualified in names:
        parent,_,name=qualified.rpartition('/')
        node=Node(name,namespace='/'+parent);node.declare_parameter('software_probe',123)
        nodes.append(node);executor.add_node(node)
    thread=threading.Thread(target=executor.spin,daemon=True);thread.start()
    (tmp_path/'config.yaml').write_text('{}')
    (tmp_path/'route.yaml').write_text('waypoints: []')
    runner=FakeRunner(SimpleNamespace(config=str(tmp_path/'config.yaml'),waypoints=str(tmp_path/'route.yaml'),
                                     output=str(tmp_path),group='A',trial='SOFTWARE_TEST_NOT_MEASURED'))
    try:
        FixedWaypointRunner.snapshot_parameters(runner)
        recorded=json.loads((tmp_path/'runtime_parameters.json').read_text())
        assert set(recorded)==set(names)
        assert all(recorded[name]['parameters']['software_probe']==123 for name in names)
    finally:
        executor.shutdown(timeout_sec=3);thread.join(timeout=3)
        runner.events.close();runner.destroy_node()
        for node in nodes:node.destroy_node()
        rclpy.try_shutdown()
