"""Drive the virtual mesh and measure live Nav2 following and target loss."""
from collections import deque
import json
import math
from pathlib import Path
from time import monotonic

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default, qos_profile_sensor_data
from ros_gz_interfaces.msg import Entity
from ros_gz_interfaces.srv import SetEntityPose
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from std_srvs.srv import SetBool

from prepare_follow_sim import ANGULAR_LIMIT, LINEAR_LIMIT, STANDOFF_M


class Trial(Node):
    def __init__(self):
        super().__init__('phase6_follow_trial')
        self.sim_time = 0.
        self.odom = None
        self.robot_pose = None
        self.tracks = None
        self.status = None
        self.plan_count = 0
        self.action_statuses = set()
        self.commands = deque(maxlen=12000)
        self.path = []
        self.trace = Path('/workspace/downloads/phase6/observations.jsonl').open('w', encoding='utf-8')
        self.person_x = 2.
        self.gazebo_pose = self.create_client(SetEntityPose, '/world/person_eval/set_pose')
        self.create_subscription(PoseStamped, '/phase6/robot_truth',
                                 self.record_pose, qos_profile_sensor_data)
        self.selection = self.create_publisher(String, '/perception/people/select_target', 10)
        self.arm = self.create_client(SetBool, '/phase6/arm')
        self.create_subscription(Clock, '/clock', self.record_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.record_odom, qos_profile_sensor_data)
        self.create_subscription(String, '/perception/people/tracks', self.record_tracks, 10)
        self.create_subscription(String, '/perception/people/depth_estimates', self.record_depth, 10)
        self.create_subscription(String, '/phase6/status', self.record_status, 10)
        self.create_subscription(Twist, '/phase6/sim_cmd_vel', self.record_command, 10)
        self.create_subscription(NavPath, '/plan', self.record_plan, 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.record_action, qos_profile_action_status_default)

    def record_pose(self, msg):
        self.robot_pose = msg.pose.position.x, msg.pose.position.y

    def record_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def record_odom(self, msg):
        self.odom = msg

    def record_tracks(self, msg):
        self.tracks = json.loads(msg.data)
        self.trace.write(json.dumps({'wall_s': monotonic(), 'sim_s': self.sim_time, 'kind': 'tracks',
                                     'frame': self.tracks}) + '\n')
        self.trace.flush()

    def record_depth(self, msg):
        self.trace.write(json.dumps({'wall_s': monotonic(), 'sim_s': self.sim_time, 'kind': 'depth',
                                     'frame': json.loads(msg.data)}) + '\n')
        self.trace.flush()

    def record_status(self, msg):
        self.status = json.loads(msg.data)
        print('Follow state:', self.status, flush=True)

    def record_command(self, msg):
        self.commands.append((monotonic(), msg.linear.x, msg.angular.z))

    def record_plan(self, msg):
        self.plan_count += bool(msg.poses)

    def record_action(self, msg):
        self.action_statuses.update(entry.status for entry in msg.status_list)

    def wait(self, predicate, timeout, description):
        deadline = monotonic() + timeout
        while not predicate():
            if monotonic() >= deadline:
                raise RuntimeError(f'{description}: sim={self.sim_time:.2f}, '
                                   f'base={self.robot_pose}, tracks={self.tracks}, state={self.status}')
            rclpy.spin_once(self, timeout_sec=.025)

    def place_person(self, x, y=0.):
        request = SetEntityPose.Request()
        request.entity.name = 'person_1'
        request.entity.type = Entity.MODEL
        request.pose.position.x, request.pose.position.y = x, y
        request.pose.orientation.z, request.pose.orientation.w = 1., 0.
        future = self.gazebo_pose.call_async(request)
        self.wait(future.done, 6, 'Gazebo pose service timed out')
        if not future.result().success:
            raise RuntimeError('Gazebo rejected the virtual person pose')
        self.person_x = x

    def select_and_arm(self):
        def confirmed():
            if self.tracks is not None:
                return next((item['track_id'] for item in self.tracks['tracks'] if item['confirmed']), None)
            return None

        self.wait(lambda: self.robot_pose is not None and self.odom is not None and confirmed() is not None
                  and self.commands and self.arm.service_is_ready() and self.gazebo_pose.service_is_ready(),
                  100, 'Simulation did not become ready')
        assert all(abs(x) < .001 and abs(yaw) < .001 for _, x, yaw in self.commands)
        self.selection.publish(String(data=json.dumps({
            'session_id': self.tracks['session_id'], 'track_id': confirmed(),
        })))
        self.wait(lambda: self.tracks and self.tracks['state'] == 'LOCKED' and
                  self.tracks['target'] and self.tracks['target']['base_xyz_m'], 12, 'No locked 3D target')
        deadline = monotonic() + 12.
        while monotonic() < deadline:
            request = SetBool.Request(data=True)
            future = self.arm.call_async(request)
            self.wait(future.done, 3, 'Arm service did not reply')
            result = future.result()
            if result.success:
                return
            print('Waiting to arm:', result.message, flush=True)
            until = monotonic() + .5
            self.wait(lambda: monotonic() >= until, 1, 'Arm retry wait')
        raise RuntimeError('Follower did not arm')

    def run(self):
        self.select_and_arm()
        start = self.robot_pose
        start_sim = self.sim_time
        start_wall = monotonic()
        last_placement = 0.
        def moving_now():
            return (self.commands and self.commands[-1][1] > .02 and self.odom
                    and self.odom.twist.twist.linear.x > .02)

        while self.sim_time - start_sim < 15. or not moving_now():
            if monotonic() - start_wall > 115.:
                raise TimeoutError('The moving-person segment did not reach the live loss condition')
            rclpy.spin_once(self, timeout_sec=.02)
            elapsed = self.sim_time - start_sim
            if elapsed - last_placement >= .4:
                self.place_person(2. + .055 * elapsed)
                last_placement = elapsed
                x, y = self.robot_pose
                self.path.append([self.sim_time, x, y, self.person_x])
            if self.status is not None and not self.status['armed']:
                raise AssertionError(f'Follow stopped during visible motion: {self.status}; '
                                     f'sim={self.sim_time - start_sim:.2f}, base={self.robot_pose}')
        end = self.robot_pose
        assert end[0] - start[0] >= .50, (start, end)
        assert self.plan_count > 0 and GoalStatus.STATUS_EXECUTING in self.action_statuses
        assert self.commands and max(x for _, x, _ in self.commands) <= LINEAR_LIMIT + 1e-8
        assert max(abs(yaw) for _, _, yaw in self.commands) <= ANGULAR_LIMIT + 1e-8
        assert max(abs(y - start[1]) for _, _, y, _ in self.path) < .20
        assert abs(math.hypot(self.person_x - end[0], end[1]) - STANDOFF_M) < .35
        self.place_person(-1.2, 1.8)
        lost_wall = monotonic()
        self.wait(lambda: self.status and not self.status['armed'], 4, 'No target-loss stop')
        assert self.status['reason'] in ('target_lost', 'target_timeout'), self.status
        self.wait(lambda: GoalStatus.STATUS_CANCELED in self.action_statuses, 4, 'Nav2 goal was not canceled')
        self.wait(lambda: self.odom and abs(self.odom.twist.twist.linear.x) < .006
                  and abs(self.odom.twist.twist.angular.z) < .025, 3, 'Robot did not stop')
        stopped_wall = monotonic()
        deadline = monotonic() + 1.5
        self.wait(lambda: monotonic() >= deadline, 2, 'Hold interval')
        stopped_pose = self.robot_pose
        assert math.dist(end, stopped_pose) < .12, (end, stopped_pose)
        after = [(t, x, yaw) for t, x, yaw in self.commands if t >= self.status['monotonic_s']]
        assert after and all(abs(x) < .001 and abs(yaw) < .001 for _, x, yaw in after)
        latency = after[0][0] - self.status['monotonic_s']
        assert latency <= .2, latency
        distances = [math.hypot(person - x, y) for _, x, y, person in self.path]
        return {
            'pass': True, 'linear_limit_m_s': LINEAR_LIMIT, 'stand_off_m': STANDOFF_M,
            'moving_person_displacement_m': self.path[-1][3] - 2.,
            'robot_displacement_m': math.dist(start, end),
            'stand_off_at_loss_m': distances[-1],
            'stand_off_rmse_m': math.sqrt(sum((gap - STANDOFF_M)**2 for gap in distances) / len(distances)),
            'nav2_plans': self.plan_count, 'peak_command_m_s': max(x for _, x, _ in self.commands),
            'stop_reason': self.status['reason'], 'stop_after_injection_wall_s': stopped_wall - lost_wall,
            'stop_after_invalid_status_wall_s': latency, 'post_loss_displacement_m': math.dist(end, stopped_pose),
            'nav2_goal_canceled': True,
        }


def main():
    rclpy.init()
    node = Trial()
    try:
        report = node.run()
        path = Path('/workspace/downloads/phase6/follow_report.json')
        path.write_text(json.dumps(report, indent=2) + '\n', encoding='utf-8')
        print(json.dumps(report, indent=2), flush=True)
    finally:
        node.trace.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
