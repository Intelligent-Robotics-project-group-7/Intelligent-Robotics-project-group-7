"""Follow an explicitly selected person inside the isolated Phase 6 simulation."""
import json
import math
import time

import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped, Twist, TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from prepare_follow_sim import ANGULAR_LIMIT, LINEAR_LIMIT, OUTPUT


TARGET_TIMEOUT = 1.25
TARGET_CANCEL_GRACE = 1.0
SOURCE_TIMEOUT = .5
SCAN_TIMEOUT = .5
COMMAND_TIMEOUT = .3
OBSTACLE_M = .42


class PersonFollowSimulation(Node):
    def __init__(self):
        super().__init__('person_follow_sim')
        if not self.get_parameter('use_sim_time').value:
            raise RuntimeError('Phase 6 requires simulated time')
        self.target_timeout = float(self.declare_parameter('target_timeout_s', TARGET_TIMEOUT).value)
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.nav_state = self.create_client(GetState, '/bt_navigator/get_state')
        self.nav_state_request = None
        self.nav_active = False
        self.output = self.create_publisher(Twist, '/phase6/sim_cmd_vel', 10)
        self.goal_updates = self.create_publisher(PoseStamped, '/goal_update', 10)
        self.status = self.create_publisher(String, '/phase6/status', 10)
        self.create_subscription(String, '/perception/people/tracks', self.receive_tracks, 10)
        self.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/phase6/nav_cmd_vel', self.receive_command, 10)
        self.create_service(SetBool, '/phase6/arm', self.arm)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.025, self.update, clock=steady)
        self.create_timer(.25, self.check_navigation, clock=steady)
        self.identity = None
        self.source_stamp = 0
        self.target = None
        self.target_usable = False
        self.target_at = -math.inf
        self.scan_at = -math.inf
        self.clearance = 0.
        self.command_at = -math.inf
        self.command = Twist()
        self.armed = False
        self.request_pending = False
        self.goal_handle = None

    def publish_status(self, reason):
        self.status.publish(String(data=json.dumps({
            'armed': self.armed, 'reason': reason, 'monotonic_s': time.monotonic(),
            'target_age_s': time.monotonic() - self.target_at if self.target is not None else None,
        })))

    def stop(self, reason):
        self.output.publish(Twist())
        if not self.armed:
            return
        self.armed = False
        self.command_at = -math.inf
        self.publish_status(reason)
        if self.goal_handle:
            self.goal_handle.cancel_goal_async()

    def invalidate_target(self, reason):
        self.stop(reason)
        self.target = None
        self.target_usable = False

    def hold_for_geometry(self):
        # Retain the identity and the last freshness deadline. While geometry
        # is missing, publish zero even if Nav2 is still tracking its old path.
        self.target_usable = False
        self.command_at = -math.inf
        self.output.publish(Twist())

    def receive_tracks(self, msg):
        try:
            frame = json.loads(msg.data)
            target = frame['target']
            if frame['state'] != 'LOCKED' or target is None:
                self.invalidate_target('target_lost')
                return
            key = frame['session_id'], target['track_id']
            stamp_ns = int(frame['stamp_ns'])
            xyz = target['base_xyz_m']
            if target['base_frame_id'] != 'base_link' or stamp_ns <= 0:
                self.invalidate_target('invalid_target_geometry')
                return
        except (KeyError, TypeError, ValueError):
            self.invalidate_target('invalid_target_geometry')
            return
        if key != self.identity:
            self.invalidate_target('selection_changed')
            self.identity, self.source_stamp = key, 0
        if stamp_ns == self.source_stamp:
            return
        if stamp_ns < self.source_stamp:
            self.invalidate_target('out_of_order_target')
            return
        self.source_stamp = stamp_ns
        if not isinstance(xyz, list) or len(xyz) != 3 or not all(
                isinstance(v, (float, int)) and math.isfinite(v) for v in xyz):
            self.hold_for_geometry()
            return
        x, y, z = xyz
        age = (self.get_clock().now().nanoseconds - stamp_ns) * 1e-9
        if age < -.10 or age > SOURCE_TIMEOUT:
            self.hold_for_geometry()
            return
        if math.hypot(x, y) < 1.15:
            self.invalidate_target('target_too_close')
            return

        stamp = Time(nanoseconds=stamp_ns, clock_type=ClockType.ROS_TIME)
        point = PointStamped()
        point.header.frame_id = 'base_link'
        point.header.stamp = stamp.to_msg()
        point.point.x, point.point.y, point.point.z = float(x), float(y), float(z)
        try:
            transform = self.tf.lookup_transform('map', 'base_link', stamp)
        except TransformException:
            self.hold_for_geometry()
            return
        mapped = do_transform_point(point, transform).point
        base = transform.transform.translation
        yaw = math.atan2(mapped.y - base.y, mapped.x - base.x)
        pose = PoseStamped()
        pose.header.frame_id, pose.header.stamp = 'map', point.header.stamp
        pose.pose.position.x, pose.pose.position.y = mapped.x, mapped.y
        pose.pose.orientation.w = math.cos(yaw / 2)
        pose.pose.orientation.z = math.sin(yaw / 2)
        self.target, self.target_at = pose, time.monotonic()
        self.target_usable = True
        if self.armed:
            self.goal_updates.publish(pose)

    def receive_scan(self, msg):
        self.scan_at = time.monotonic()
        returns = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max]
        self.clearance = min(returns, default=math.inf) if returns or any(
            r == math.inf for r in msg.ranges) else 0.
        if self.clearance < OBSTACLE_M:
            self.stop('lidar_clearance')

    def receive_command(self, msg):
        linear, angular = msg.twist.linear.x, msg.twist.angular.z
        if not self.armed or not all(math.isfinite(v) for v in (linear, angular)):
            return
        self.command = Twist()
        self.command.linear.x = max(0., min(LINEAR_LIMIT, linear))
        self.command.angular.z = max(-ANGULAR_LIMIT, min(ANGULAR_LIMIT, angular))
        self.command_at = time.monotonic()

    def blocked_reason(self, now, target_timeout):
        if self.target is None or now - self.target_at > target_timeout:
            return 'target_timeout'
        if now - self.scan_at > SCAN_TIMEOUT:
            return 'lidar_timeout'
        if self.clearance < OBSTACLE_M:
            return 'lidar_clearance'
        return None

    def check_navigation(self):
        if self.nav_state_request is None and self.nav_state.service_is_ready():
            self.nav_state_request = self.nav_state.call_async(GetState.Request())
        if self.nav_state_request is not None and self.nav_state_request.done():
            response = self.nav_state_request.result()
            self.nav_state_request = None
            self.nav_active = response.current_state.id == State.PRIMARY_STATE_ACTIVE

    def arm(self, request, response):
        if not request.data:
            self.stop('operator_stop')
            response.success = True
            return response
        if self.armed or self.goal_handle is not None or self.request_pending:
            response.message = 'A navigation request is still active'
            return response
        reason = self.blocked_reason(time.monotonic(), self.target_timeout)
        if not self.target_usable:
            reason = reason or 'target_geometry_unavailable'
        if (reason or not self.nav_active or not self.navigator.server_is_ready()
                or not self.goal_updates.get_subscription_count()):
            response.message = reason or 'navigation_unavailable'
            return response
        self.armed, self.request_pending = True, True
        goal = NavigateToPose.Goal()
        goal.pose, goal.behavior_tree = self.target, str(OUTPUT / 'follow_point.xml')
        self.navigator.send_goal_async(goal).add_done_callback(self.accept_goal)
        self.publish_status('armed')
        response.success = True
        return response

    def accept_goal(self, future):
        self.request_pending = False
        handle = future.result()
        if not handle.accepted:
            self.stop('navigation_rejected')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.finish_goal)
        if not self.armed:
            handle.cancel_goal_async()

    def finish_goal(self, _future):
        self.goal_handle = None
        self.stop('navigation_finished')

    def update(self):
        now = time.monotonic()
        if self.armed:
            reason = self.blocked_reason(now, self.target_timeout + TARGET_CANCEL_GRACE)
            if reason:
                self.stop(reason)
        active = (self.armed and self.target_usable and now - self.target_at <= self.target_timeout
                  and self.goal_handle is not None
                  and now - self.command_at < COMMAND_TIMEOUT)
        self.output.publish(self.command if active else Twist())


def main():
    rclpy.init()
    node = PersonFollowSimulation()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop('shutdown')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
