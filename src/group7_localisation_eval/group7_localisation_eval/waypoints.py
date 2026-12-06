"""ZH: 顺序等待 NavigateToPose 结果，统一初始化、离座、超时与失败策略。
EN: Sequential NavigateToPose execution with uniform initial checks, undocking, timeouts and failure rules.
"""
import argparse
import json
import math
from pathlib import Path
import time
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav2_msgs.action import NavigateToPose
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus
from nav_msgs.msg import Odometry
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import ListParameters, GetParameters
from rclpy.parameter import parameter_value_to_python
from .core import seconds, wrap

STATUS = {0:'UNKNOWN',1:'ACCEPTED',2:'EXECUTING',3:'CANCELING',4:'SUCCEEDED',5:'CANCELED',6:'ABORTED'}


class FixedWaypointRunner(Node):
    """ZH: 真值仅用于预先声明的初始检查，不参与运行中的导航决策。
    EN: Truth is used only for declared initial validation, never online navigation control.
    """
    def __init__(self,args):
        super().__init__('fixed_waypoints',parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.args=args;self.config=yaml.safe_load(Path(args.config).read_text())
        self.route=yaml.safe_load(Path(args.waypoints).read_text())['waypoints']
        self.directory=Path(args.output);self.directory.mkdir(parents=True,exist_ok=True)
        self.events=(self.directory/'waypoint_events.jsonl').open('w',encoding='utf-8')
        self.nav=ActionClient(self,NavigateToPose,'/navigate_to_pose')
        self.undock=ActionClient(self,Undock,'/undock')
        self.create_subscription(DockStatus,'/dock_status',self.on_dock,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.docked=None;self.last_odom=None;self.goal_handle=None
        self.start_sim=None;self.start_wall=None;self.last_feedback_sim=-1e9
        self.recovery_max=0
        self.state={'trial_id':args.trial,'group':args.group,'state':'WAIT_READY','completed_waypoints':0,
                    'expected_waypoints':len(self.route),'route_complete':False,'retries_allowed':0,
                    'manual_intervention':'not_independently_observed','failure_reason':None,
                    'initialisation_wall_started':time.monotonic()}
        self.emit('initialisation_started')

    def now(self):return self.get_clock().now().nanoseconds*1e-9

    def on_dock(self,msg):self.docked=msg.is_docked

    def on_odom(self,msg):
        self.last_odom={'stamp':seconds(msg.header.stamp),'v':msg.twist.twist.linear.x,'w':msg.twist.twist.angular.z}

    def emit(self,event,**data):
        value={'trial_id':self.args.trial,'group':self.args.group,'event':event,'sim_s':self.now(),
               'wall_monotonic_s':time.monotonic(),'wall_unix_s':time.time(),**data}
        self.events.write(json.dumps(value,allow_nan=False)+'\n');self.events.flush()
        return value

    def save(self,**updates):
        self.state.update(updates)
        temp=self.directory/'route_status.tmp';temp.write_text(json.dumps(self.state,indent=2,allow_nan=False));temp.replace(self.directory/'route_status.json')

    def wait_future(self,future,wall_limit,sim_limit=None):
        wall=time.monotonic();sim=self.now()
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self,timeout_sec=.05)
            if time.monotonic()-wall>wall_limit:return False
            if sim_limit is not None and self.now()-sim>sim_limit:return False
        return future.done()

    def read_health(self):
        try:return json.loads((self.directory/'health.json').read_text())
        except (FileNotFoundError,ValueError):return None

    def ready(self):
        wall=time.monotonic();clients={name:self.create_client(GetState,'/'+name+'/get_state') for name in ['bt_navigator','controller_server','planner_server']}
        pending={};active=set()
        while rclpy.ok() and time.monotonic()-wall<self.config['timeouts']['initialisation_wall_s']:
            rclpy.spin_once(self,timeout_sec=.1)
            for name,client in clients.items():
                if name in pending and pending[name].done():
                    try:
                        if pending[name].result().current_state.id==3:active.add(name)
                    except Exception:pass
                    del pending[name]
                if name not in active and name not in pending and client.service_is_ready():pending[name]=client.call_async(GetState.Request())
            h=self.read_health()
            if not h or h.get('trial_id')!=self.args.trial or not h.get('authority',{}).get('valid'):continue
            if not h.get('estimate') or not h['estimate']['valid'] or not h.get('truth') or not h.get('scan'):continue
            if self.now()-h['sim_s']>.6 or self.now()-h['estimate']['stamp']>.6 or self.now()-h['truth']['stamp']>.6 or self.now()-h['scan']['stamp']>.6:continue
            if h.get('clock_resets') or h.get('truth_wrong_child') or h.get('truth_wrong_frame'):return False,'invalid_clock_or_truth_reference'
            inputs=h.get('input_publishers',{})
            if any(len(inputs.get(topic,[]))!=1 for topic in ['/clock','/scan','/odom',self.config['ground_truth']['topic']]):continue
            if inputs[self.config['ground_truth']['topic']][0]['type']!='nav_msgs/msg/Odometry':return False,'ground_truth_type_mismatch'
            bad=[name for name in h.get('nodes',[]) if name in ['meg_rescue_mission','dwa_node','auto_rescue_target'] or 'frontier' in name.lower()]
            if bad:return False,'interfering_nodes:'+','.join(bad)
            # ZH: 原生 Gazebo→ROS 速度桥会一直登记发布端；它是桥接端，不是第二个导航控制器。
            # EN: The native Gazebo-to-ROS velocity relay advertises a publisher; it is a bridge, not another navigator.
            wrong=set(h.get('cmd_vel_publishers',[]))-{'collision_monitor','cmd_vel_bridge'}
            if wrong:return False,'unexpected_cmd_vel_publishers:'+','.join(sorted(wrong))
            if len(active)==3 and self.docked is not None and self.nav.server_is_ready():
                self.emit('ready',authority=h['authority'],nav2_active=sorted(active),docked=self.docked)
                return True,''
        return False,'initialisation_readiness_timeout'

    def start_check(self):
        samples=[];wall=time.monotonic();first=None;last_stamp=None
        while time.monotonic()-wall<90:
            rclpy.spin_once(self,timeout_sec=.1)
            h=self.read_health()
            if not h or not h.get('estimate') or not h.get('truth'):continue
            e,g=h['estimate'],h['truth'];stamp=e['stamp']
            if stamp==last_stamp or abs(stamp-g['stamp'])>self.config['timing']['match_tolerance_s']:continue
            if not h['authority']['valid'] or not e['valid']:continue
            if not self.last_odom or abs(self.last_odom['v'])>.01 or abs(self.last_odom['w'])>.02:continue
            last_stamp=stamp
            if first is None:first=stamp
            expected=self.config['spawn_world_pose'];actual=g['world_base']
            samples.append({'stamp':stamp,'position_error_m':math.hypot(e['pose'][0]-g['map_base'][0],e['pose'][1]-g['map_base'][1]),
                            'heading_error_deg':abs(math.degrees(wrap(e['pose'][2]-g['map_base'][2]))),
                            'spawn_error_m':math.hypot(actual[0]-expected[0],actual[1]-expected[1]),
                            'spawn_heading_error_deg':abs(math.degrees(wrap(actual[2]-expected[2]))),'source_dt_s':abs(stamp-g['stamp'])})
            if len(samples)>=5 and stamp-first>=.5:break
        enough=len(samples)>=5 and samples[-1]['stamp']-samples[0]['stamp']>=.5
        values={'enough_samples':enough,'n':len(samples),'limits':self.config['start_check'],'alignment':'fixed preparation-time world/map calibration; no per-trial re-alignment','samples':samples}
        if enough:
            values.update(mean_position_error_m=sum(v['position_error_m'] for v in samples)/len(samples),
                          mean_heading_error_deg=sum(v['heading_error_deg'] for v in samples)/len(samples),
                          max_spawn_error_m=max(v['spawn_error_m'] for v in samples),
                          max_spawn_heading_error_deg=max(v['spawn_heading_error_deg'] for v in samples))
            limits=self.config['start_check']
            passed=(values['mean_position_error_m']<=limits['position_m'] and values['mean_heading_error_deg']<=limits['heading_deg']
                    and values['max_spawn_error_m']<=limits['spawn_position_m'] and values['max_spawn_heading_error_deg']<=limits['spawn_heading_deg'])
        else:passed=False
        values['passed']=passed;(self.directory/'start_check.json').write_text(json.dumps(values,indent=2))
        self.emit('start_check',passed=passed,n=len(samples))
        return passed

    def snapshot_parameters(self):
        """ZH: 首个目标前保存实际节点参数，参数服务缺失也明确记录。
        EN: Snapshot actual node parameters before the first goal, retaining unavailable services.
        """
        names=['map_server','controller_server','planner_server','bt_navigator','velocity_smoother',
               'collision_monitor','local_costmap/local_costmap','global_costmap/global_costmap',
               {'A':'slam_toolbox','B':'particle_filter_node','C':'pose_odom_node'}[self.args.group]]
        records={};pending={};clients=[]
        for name in names:
            listing=self.create_client(ListParameters,'/'+name+'/list_parameters')
            getting=self.create_client(GetParameters,'/'+name+'/get_parameters')
            clients.extend([listing,getting])
            pending[name]=('list',listing.call_async(ListParameters.Request(depth=100)),getting)
        deadline=time.monotonic()+15
        while pending and time.monotonic()<deadline:
            rclpy.spin_once(self,timeout_sec=.05)
            for name,(stage,future,client) in list(pending.items()):
                if not future.done():continue
                try:
                    value=future.result()
                    if stage=='list':
                        keys=value.result.names
                        records[name]={'names':keys}
                        pending[name]=('get',client.call_async(GetParameters.Request(names=keys)),client)
                    else:
                        keys=records[name].pop('names')
                        records[name]={'parameters':dict(zip(keys,[parameter_value_to_python(v) for v in value.values]))}
                        del pending[name]
                except Exception as exc:
                    records[name]={'error':repr(exc)};del pending[name]
        for name,(_,future,_) in pending.items():
            records[name]={'error':'parameter_service_timeout'};future.cancel()
        (self.directory/'runtime_parameters.json').write_text(json.dumps(records,indent=2,default=list))
        for client in clients:self.destroy_client(client)
        self.emit('runtime_parameters_saved',incomplete=[n for n,r in records.items() if 'error' in r])

    def wait_stopped(self,sim_limit=10,wall_limit=40):
        start=self.now();wall=time.monotonic();stationary=None
        while time.monotonic()-wall<wall_limit and self.now()-start<sim_limit:
            rclpy.spin_once(self,timeout_sec=.05)
            odom=self.last_odom
            if odom and self.now()-odom['stamp']<.5 and abs(odom['v'])<.02 and abs(odom['w'])<.03:
                if stationary is None:stationary=self.now()
                if self.now()-stationary>=.5:return True
            else:stationary=None
        return False

    def undock_uniformly(self):
        self.save(state='UNDOCKING');started=time.monotonic();sim=self.now()
        self.emit('undock_stage_started',docked=self.docked)
        if self.docked:
            if not self.undock.wait_for_server(timeout_sec=10):return False,'undock_server_unavailable'
            for attempt in range(1,self.config['undock']['max_attempts']+1):
                self.emit('undock_sent',attempt=attempt)
                future=self.undock.send_goal_async(Undock.Goal())
                if not self.wait_future(future,15):return False,'undock_acceptance_timeout'
                handle=future.result()
                if not handle.accepted:return False,'undock_rejected'
                result=handle.get_result_async()
                if not self.wait_future(result,180,45):
                    handle.cancel_goal_async();return False,'undock_timeout'
                response=result.result();self.emit('undock_finished',attempt=attempt,status=STATUS.get(response.status,str(response.status)))
                if response.status==4:
                    if not self.wait_stopped():return False,'undock_stop_unconfirmed'
                    break
                if attempt==self.config['undock']['max_attempts']:return False,'undock_aborted'
        if not self.wait_stopped():return False,'pre_navigation_stop_unconfirmed'
        self.state.update(undock_wall_s=time.monotonic()-started,undock_sim_s=self.now()-sim)
        self.emit('undock_stage_finished',wall_s=self.state['undock_wall_s'],sim_duration_s=self.state['undock_sim_s'])
        return True,''

    def feedback(self,msg):
        self.recovery_max=max(self.recovery_max,int(msg.feedback.number_of_recoveries))
        if self.now()-self.last_feedback_sim<1:return
        self.last_feedback_sim=self.now();f=msg.feedback
        self.emit('feedback',waypoint_id=self.current_id,distance_remaining=float(f.distance_remaining),number_of_recoveries=int(f.number_of_recoveries))

    def cancel(self,reason):
        if self.goal_handle is None:return
        self.emit('cancel_requested',waypoint_id=self.current_id,reason=reason)
        future=self.goal_handle.cancel_goal_async()
        acknowledged=self.wait_future(future,15)
        self.emit('cancel_response',waypoint_id=self.current_id,response_received=acknowledged)
        # ZH: 等待动作真正结束，取消请求应答不等于动作已结束。
        # EN: Await a terminal result; cancel acknowledgement alone is not completion.
        terminal=self.goal_handle.get_result_async()
        finished=self.wait_future(terminal,5)
        self.emit('cancel_terminal_result',waypoint_id=self.current_id,result_received=finished,
                  action_status=int(terminal.result().status) if finished else None)
        self.wait_stopped()

    def execute_goal(self,point):
        self.current_id=point['id'];self.last_feedback_sim=-1e9
        self.recovery_max=0
        if self.start_sim is not None and self.now()-self.start_sim>self.config['timeouts']['route_sim_s']:return False,'route_timeout'
        h=self.read_health()
        if not h or not h['authority']['valid']:return False,'tf_authority_conflict_or_missing'
        goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=self.get_clock().now().to_msg()
        goal.pose.pose.position.x=float(point['x']);goal.pose.pose.position.y=float(point['y'])
        goal.pose.pose.orientation.z=math.sin(point['yaw']/2);goal.pose.pose.orientation.w=math.cos(point['yaw']/2)
        sent=self.emit('goal_sent',waypoint_id=point['id'],target=point,retry=0)
        future=self.nav.send_goal_async(goal,feedback_callback=self.feedback)
        if not self.wait_future(future,self.config['timeouts']['acceptance_wall_s']):
            future.add_done_callback(lambda f:f.result().cancel_goal_async() if f.result() and f.result().accepted else None)
            self.emit('goal_finished',waypoint_id=point['id'],status='ACCEPTANCE_TIMEOUT',target=point)
            return False,'acceptance_timeout'
        handle=future.result();self.goal_handle=handle
        if not handle.accepted:
            self.emit('goal_rejected',waypoint_id=point['id'],target=point)
            return False,'goal_rejected'
        self.emit('goal_accepted',waypoint_id=point['id'],goal_uuid=bytes(handle.goal_id.uuid).hex())
        result=handle.get_result_async();reason=None;last_clock=self.now();last_clock_wall=time.monotonic()
        while rclpy.ok() and not result.done():
            rclpy.spin_once(self,timeout_sec=.05)
            if self.now()!=last_clock:last_clock=self.now();last_clock_wall=time.monotonic()
            if time.monotonic()-last_clock_wall>30:reason='clock_stall'
            if self.now()-sent['sim_s']>self.config['timeouts']['goal_sim_s']:reason='goal_sim_timeout'
            if time.monotonic()-sent['wall_monotonic_s']>self.config['timeouts']['goal_wall_s']:reason='goal_wall_watchdog'
            if self.now()-self.start_sim>self.config['timeouts']['route_sim_s']:reason='route_sim_timeout'
            if time.monotonic()-self.start_wall>self.config['timeouts']['route_wall_s']:reason='route_wall_watchdog'
            h=self.read_health()
            if h and not h['authority']['valid']:reason='tf_authority_conflict'
            if h and self.now()-h.get('last_sources',{}).get('estimate_nav_tf',self.now())>self.config['timing'].get('localisation_gap_abort_s',2.):reason='localisation_gap_abort'
            if reason:
                self.cancel(reason)
                self.emit('goal_finished',waypoint_id=point['id'],status='TIMED_OUT' if 'timeout' in reason or 'watchdog' in reason else 'INVALIDATED',reason=reason,target=point)
                return False,reason
        if not result.done():return False,'ros_shutdown'
        response=result.result();self.goal_handle=None
        value=response.result
        self.emit('goal_finished',waypoint_id=point['id'],status=STATUS.get(response.status,str(response.status)),
                  action_status=int(response.status),error_code=int(getattr(value,'error_code',0)),error_msg=str(getattr(value,'error_msg','')),number_of_recoveries=self.recovery_max,target=point)
        return response.status==4,'' if response.status==4 else STATUS.get(response.status,'unknown_action_failure')

    def run(self):
        ok,reason=self.ready()
        if not ok:self.end('INITIALISATION_INVALID',reason);return
        if not self.start_check():self.end('INITIALISATION_INVALID','start_check_failed');return
        self.snapshot_parameters()
        ok,reason=self.undock_uniformly()
        if not ok:self.end('INITIALISATION_INVALID',reason);return
        self.state['initialisation_wall_s']=time.monotonic()-self.state['initialisation_wall_started']
        self.start_sim,self.start_wall=self.now(),time.monotonic()
        self.emit('navigation_started')
        self.save(state='NAVIGATING',navigation_start_sim_s=self.start_sim,navigation_start_wall_s=self.start_wall)
        for point in self.route:
            self.save(current_waypoint_id=point['id'])
            ok,reason=self.execute_goal(point)
            if not ok:self.end('FAILED',reason);return
            self.state['completed_waypoints']+=1;self.save()
        self.end('SUCCEEDED',None)

    def end(self,state,reason):
        end=self.emit('navigation_finished' if self.start_sim is not None else 'initialisation_finished',status=state,reason=reason)
        self.save(state=state,failure_reason=reason,route_complete=state=='SUCCEEDED',
                  navigation_end_sim_s=end['sim_s'] if self.start_sim is not None else None,
                  navigation_end_wall_s=end['wall_monotonic_s'] if self.start_wall is not None else None,
                  termination_sim_s=end['sim_s'],termination_wall_s=end['wall_monotonic_s'])


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--config',required=True);parser.add_argument('--waypoints',required=True)
    parser.add_argument('--output',required=True);parser.add_argument('--group',choices=['A','B','C'],required=True);parser.add_argument('--trial',required=True)
    args,rosargs=parser.parse_known_args();rclpy.init(args=rosargs);node=FixedWaypointRunner(args)
    try:node.run()
    except KeyboardInterrupt:
        node.cancel('operator_interruption');node.end('FAILED','manual_interruption')
    except Exception as exc:
        node.cancel('runner_exception');node.end('FAILED','runner_exception:'+repr(exc));raise
    finally:
        if node.start_sim is not None:
            stopped=node.wait_stopped()
            stop_event=node.emit('final_stop_confirmed' if stopped else 'final_stop_unconfirmed')
            node.save(final_stop_confirmed=stopped,final_stopped_sim_s=stop_event['sim_s'] if stopped else None)
        node.events.close();node.destroy_node();rclpy.try_shutdown()
    raise SystemExit(0 if node.state['route_complete'] else 1)


if __name__=='__main__':main()
