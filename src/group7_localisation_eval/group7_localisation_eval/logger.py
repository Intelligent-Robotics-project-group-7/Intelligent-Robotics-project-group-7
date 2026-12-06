"""ZH: 记录三组实际导航 TF、原始定位、真值及广播来源；不发布导航定位。
EN: Record navigation TF, raw estimates, truth and broadcaster provenance for all arms; never publish localisation.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener, TransformException
from irobot_create_msgs.msg import HazardDetectionVector
import yaml
from .core import compose, pose2, seconds, tf_pose

FIELDS = ['trial_id','group','source_stamp','receive_sim_s','receive_wall_s','reference_frame','body_frame','x','y','yaw_rad','source','valid','invalid_reason']


class EvaluationLogger(Node):
    """ZH: 按源时间戳保留缺口，TF 来源按 DDS GID 而非仅话题发布者数核验。
    EN: Preserve source-time gaps; attribute each map-to-odom message using its DDS publisher GID.
    """
    def __init__(self, args):
        super().__init__('eval_logger', parameter_overrides=[Parameter('use_sim_time',value=True)])
        self.args = args
        self.config = yaml.safe_load(Path(args.config).read_text())
        self.directory = Path(args.output)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.pose_file = (self.directory/'poses.csv').open('w',newline='',encoding='utf-8')
        self.csv = csv.DictWriter(self.pose_file,fieldnames=FIELDS);self.csv.writeheader()
        self.audit_file = (self.directory/'tf_authority.jsonl').open('w',encoding='utf-8')
        self.health_file = (self.directory/'health.jsonl').open('w',encoding='utf-8')
        self.hazard_file = (self.directory/'hazards.jsonl').open('w',encoding='utf-8')
        self.tf_buffer = Buffer(cache_time=Duration(seconds=30))
        self.listener = TransformListener(self.tf_buffer,self)
        self.counts = {}
        self.last_sources = {}
        self.provider_gids = set()
        self.unresolved_sources = set()
        self.provider_records = []
        self.gid_names = {}
        self.expected_provider = {'A':'slam_toolbox','B':'particle_filter_node','C':'pose_odom_node'}[args.group]
        self.pf_health = None
        self.latest_scan = None
        self.last_tf_stamp = None
        self.last_odom = None
        self.last_gt = None
        self.last_clock = None
        self.clock_resets = 0
        self.hazard_count = 0
        self.bump_episodes = 0
        self.last_bump_sim = None
        self.first_gt = None
        self.latest_pose = None
        self.command_publishers = []
        self.input_publishers = {}
        self.truth_wrong_child = 0
        self.truth_wrong_frame = 0
        self.create_subscription(Clock,'/clock',self.on_clock,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/odom',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(Odometry,self.config['ground_truth']['topic'],self.on_truth,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/scan',self.on_scan,qos_profile_sensor_data)
        self.create_subscription(HazardDetectionVector,'/hazard_detection',self.on_hazard,qos_profile_sensor_data)
        for topic,name in [('/pose','slam_raw'),('/pose_pf','pf_raw'),('/pose_odom','odom_map_raw')]:
            self.create_subscription(PoseWithCovarianceStamped,topic,lambda msg,key=name:self.on_pose(msg,key),qos_profile_sensor_data)
        self.create_subscription(String,'/localisation_eval/pf_health',self.on_pf_health,10)
        static_qos=QoSProfile(depth=100,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String,'/localisation_eval/tf_authority',self.on_authority,static_qos)
        self.create_timer(.1,self.sample_tf)
        self.create_timer(.5,self.write_health)
        self.create_timer(1.,self.refresh_graph)

    def now(self):
        return self.get_clock().now().nanoseconds*1e-9

    def count(self, name, stamp=None):
        self.counts[name]=self.counts.get(name,0)+1
        if stamp is not None:self.last_sources[name]=stamp

    def write_pose(self, source, stamp, reference, body, pose, valid=True, reason=''):
        self.csv.writerow(dict(zip(FIELDS,[self.args.trial,self.args.group,'%.9f'%stamp,'%.9f'%self.now(),'%.9f'%time.monotonic(),reference,body,*('%.9f'%v for v in pose),source,int(valid),reason])))
        self.count(source,stamp)

    def on_clock(self,msg):
        now=seconds(msg.clock)
        if self.last_clock is not None and now < self.last_clock-1e-6:self.clock_resets+=1
        self.last_clock=now
        self.count('clock',now)

    def on_odom(self,msg):
        t=seconds(msg.header.stamp)
        self.last_odom={'stamp':t,'pose':pose2(msg.pose.pose),'v':msg.twist.twist.linear.x,'w':msg.twist.twist.angular.z,'frame':msg.header.frame_id,'child':msg.child_frame_id}
        if t-self.last_sources.get('odom_native',-1e9)>=.09:
            self.write_pose('odom_native',t,msg.header.frame_id,msg.child_frame_id,self.last_odom['pose'])

    def on_truth(self,msg):
        gt=self.config['ground_truth']
        if msg.child_frame_id.lstrip('/')!=gt['child_frame']:
            self.truth_wrong_child+=1;return
        if msg.header.frame_id.lstrip('/')!=gt['message_frame']:
            self.truth_wrong_frame+=1;return
        t=seconds(msg.header.stamp)
        world_model=pose2(msg.pose.pose)
        world_base=compose(world_model,gt['model_to_base_se2'])
        map_base=compose(self.config['world_to_map_se2'],world_base)
        self.last_gt={'stamp':t,'world_base':world_base,'map_base':map_base}
        if self.first_gt is None:self.first_gt=self.last_gt.copy()
        if t-self.last_sources.get('ground_truth_map',-1e9)>=.09:
            self.write_pose('ground_truth_world',t,'gazebo_world','base_link',world_base)
            self.write_pose('ground_truth_map',t,'map','base_link',map_base)

    def on_scan(self,msg):
        self.latest_scan={'stamp':seconds(msg.header.stamp),'frame':msg.header.frame_id,'n':len(msg.ranges)}
        self.count('scan',self.latest_scan['stamp'])

    def on_pose(self,msg,name):
        self.write_pose(name,seconds(msg.header.stamp),msg.header.frame_id,'base_link',pose2(msg.pose.pose))

    def on_pf_health(self,msg):
        try:self.pf_health=json.loads(msg.data)
        except ValueError:self.pf_health={'valid':False,'reason':'invalid_health_json'}

    def on_hazard(self,msg):
        now=self.now();self.hazard_count+=1
        types=[int(d.type) for d in msg.detections]
        if 1 in types:
            if self.last_bump_sim is None or now-self.last_bump_sim>.5:self.bump_episodes+=1
            self.last_bump_sim=now
        if types:
            self.hazard_file.write(json.dumps({'sim_s':now,'types':types,'frames':[d.header.frame_id for d in msg.detections]})+'\n')
        self.count('hazard',now)

    def on_authority(self,msg):
        # ZH: Jazzy 的 Python MessageInfo 不含 GID，使用原生只读审计节点的 RMW 元数据。
        # EN: Jazzy Python MessageInfo lacks GID; consume native read-only RMW provenance.
        record=json.loads(msg.data)
        if record['parent']=='map' and record['child']=='odom':
            raw=record.get('raw_gid',record['gid'])
            if not record.get('resolved',True):
                self.unresolved_sources.add(raw)
                self.audit_file.write(json.dumps(record)+'\n')
                return
            self.unresolved_sources.discard(raw)
            self.provider_gids.add(record['gid'])
            if record.get('owner') not in (None,'UNKNOWN'):self.gid_names[record['gid']]=record['owner']
            self.provider_records.append(record)
        self.audit_file.write(json.dumps(record)+'\n')

    def refresh_graph(self):
        for topic in ('/tf','/tf_static'):
            for endpoint in self.get_publishers_info_by_topic(topic):
                self.gid_names[bytes(endpoint.endpoint_gid).hex()]=endpoint.node_name
        self.command_publishers=[p.node_name for p in self.get_publishers_info_by_topic('/cmd_vel')]
        for topic in ('/clock','/scan','/odom',self.config['ground_truth']['topic']):
            self.input_publishers[topic]=[{'node':p.node_name,'type':p.topic_type,'gid':bytes(p.endpoint_gid).hex()} for p in self.get_publishers_info_by_topic(topic)]
        self.nodes=self.get_node_names()

    def authority(self):
        owners={self.gid_names.get(gid,'UNKNOWN:'+gid) for gid in self.provider_gids}
        return {'expected':self.expected_provider,'publishers':sorted(owners),'gids':sorted(self.provider_gids),'unresolved':sorted(self.unresolved_sources),'valid':owners=={self.expected_provider} and len(self.provider_gids)==1 and not self.unresolved_sources}

    def sample_tf(self):
        now=self.now();reason=''
        if self.args.group=='B' and (not self.pf_health or not self.pf_health.get('valid') or now-self.pf_health.get('sim_s',-1e9)>.5):
            return
        try:transform=self.tf_buffer.lookup_transform('map','base_link',Time())
        except TransformException:return
        t=seconds(transform.header.stamp)
        valid=-self.config['timing'].get('future_tolerance_s',.05)<=now-t<=self.config['timing']['estimate_max_age_s']
        if not valid:reason='stale_or_future_nav_tf'
        if t!=self.last_tf_stamp:
            self.last_tf_stamp=t
            pose=tf_pose(transform)
            self.write_pose('estimate_nav_tf',t,'map','base_link',pose,valid,reason)
            self.latest_pose={'stamp':t,'pose':pose,'valid':valid}

    def write_health(self):
        now=self.now()
        value={'trial_id':self.args.trial,'group':self.args.group,'sim_s':now,'wall_monotonic_s':time.monotonic(),
               'counts':self.counts,'last_sources':self.last_sources,'authority':self.authority(),
               'scan':self.latest_scan,'odom':self.last_odom,'truth':self.last_gt,'initial_truth':self.first_gt,
               'estimate':self.latest_pose,'pf_health':self.pf_health,'clock_resets':self.clock_resets,
               'hazard_messages':self.hazard_count,'bumper_contact_episodes':self.bump_episodes if self.hazard_count else None,
               'collision_scope':'Bumper hazard episodes only; not exhaustive body collision measurement.',
               'truth_wrong_child':self.truth_wrong_child,'truth_wrong_frame':self.truth_wrong_frame,
               'cmd_vel_publishers':self.command_publishers,'input_publishers':self.input_publishers,'nodes':getattr(self,'nodes',[])}
        self.health_file.write(json.dumps(value,allow_nan=False)+'\n')
        temp=self.directory/'health.tmp';temp.write_text(json.dumps(value,indent=2,allow_nan=False));temp.replace(self.directory/'health.json')
        for file in (self.pose_file,self.audit_file,self.health_file,self.hazard_file):file.flush()

    def destroy_node(self):
        self.write_health()
        for file in (self.pose_file,self.audit_file,self.health_file,self.hazard_file):file.close()
        return super().destroy_node()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--config',required=True);parser.add_argument('--output',required=True)
    parser.add_argument('--group',choices=['A','B','C'],required=True);parser.add_argument('--trial',required=True)
    args,rosargs=parser.parse_known_args();rclpy.init(args=rosargs);node=EvaluationLogger(args)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
