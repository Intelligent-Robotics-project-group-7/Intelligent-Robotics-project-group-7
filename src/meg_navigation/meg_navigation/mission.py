"""ZH: 探索时收到目标立即取消导航，确认停车后告警等待，再按指令接近或返航。
EN: Cancel exploration on target receipt, confirm a stop, alert and wait for commands.

ZH: Nav2 负责路径跟踪和停车；本节点不发布速度，不保存相机照片。
EN: Nav2 owns path following and stopping; this node publishes no velocity or camera files.
"""

import copy
import json
import math
import time
import uuid

from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PointStamped, PoseStamped
from irobot_create_msgs.action import Undock
from irobot_create_msgs.msg import DockStatus
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from meg_navigation.grid import Grid, choose_approach_goal, choose_frontier_goal


def yaw_from_quaternion(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y),
                      1 - 2 * (q.y * q.y + q.z * q.z))


def make_pose(clock, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = clock.now().to_msg()
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.orientation.z = math.sin(yaw / 2)
    pose.pose.orientation.w = math.cos(yaw / 2)
    return pose


class RescueMission(Node):
    def __init__(self):
        super().__init__('meg_rescue_mission')
        self.declare_parameter('goal_timeout_s', 120.0)
        self.declare_parameter('mission_timeout_s', 900.0)
        self.declare_parameter('stop_distance_m', 0.8)
        self.declare_parameter('clearance_m', 0.20)
        self.declare_parameter('max_goal_retries', 2)
        self.declare_parameter('require_recording_ack', True)
        self.declare_parameter('recording_timeout_s', 60.0)
        self.declare_parameter('require_dock_status', True)
        self.declare_parameter('map_ready_timeout_s', 120.0)
        self.declare_parameter('frontier_wait_s', 60.0)
        self.declare_parameter('approach_map_wait_s', 180.0)
        # ZH: 默认等待操作指令；approach 模式保留自动接近、记录、返航流程。
        # EN: Hold by default; approach mode retains automatic approach, recording and return.
        self.target_response = self.declare_parameter('target_response', 'hold').value
        if self.target_response not in ('hold', 'approach'):
            raise ValueError('target_response must be hold or approach')
        for name, default in (
                ('cancel_timeout_s', 30.0), ('stop_timeout_s', 60.0),
                ('stop_linear_threshold_mps', 0.02), ('stop_angular_threshold_rps', 0.05),
                ('stop_settle_s', 0.3), ('stop_odom_max_age_s', 2.0)):
            value = self.declare_parameter(name, default).value
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')

        map_qos = QoSProfile(depth=1)
        map_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        map_qos.reliability = ReliabilityPolicy.RELIABLE
        dock_qos = QoSProfile(depth=10)
        dock_qos.reliability = ReliabilityPolicy.BEST_EFFORT

        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(PointStamped, '/rescue_target', self.on_target, 10)
        self.create_subscription(Bool, '/rescue_recorded', self.on_recorded, 10)
        self.create_subscription(DockStatus, '/dock_status', self.on_dock, dock_qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.status_pub = self.create_publisher(String, '/meg_navigation/status', 10)
        # ZH: 后加入的界面可以收到最新告警；节点退出后此内存记录不再保留。
        # EN: Late subscribers receive the latest alert while this node remains alive.
        alert_qos = QoSProfile(depth=1)
        alert_qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        alert_qos.reliability = ReliabilityPolicy.RELIABLE
        self.alert_pub = self.create_publisher(String, '/meg_navigation/alert', alert_qos)
        self.create_service(Trigger, '/meg_navigation/approach_target', self.on_approach_request)
        self.create_service(Trigger, '/meg_navigation/return_to_base', self.on_return_request)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.nav_state_client = self.create_client(GetState, '/bt_navigator/get_state')
        self.nav_state_future = None
        self.nav_active = False
        self.undock_client = ActionClient(self, Undock, 'undock')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.grid = None
        self.map_revision = 0
        self.approach_checked_revision = -1
        self.target = None
        self.target_message = None
        self.target_received_at = None
        self.mission_id = uuid.uuid4().hex
        self.recorded = False
        self.approach_completed = False
        self.docked = None
        self.base_pose = None
        self.exclusions = []
        self.goal_handle = None
        self.goal_send_pending = False
        self.goal_kind = None
        self.goal_xy = None
        self.goal_started = None
        self.cancel_requested = False
        self.stop_started = None
        self.stop_odom_started = None
        self.stopped_first_stamp_ns = None
        self.stopped_last_stamp_ns = None
        self.hold_entered = None
        self.hold_duration = 0.0
        self.retries = {'approach': 0, 'return': 0}
        self.started = time.monotonic()
        self.state = 'WAIT_READY'

        # ZH: 分别记录搜索开始的仿真时间和真实时间。
        # EN: Record simulation and wall-clock search start times separately.
        self.search_start_sim_ns = None
        self.search_start_wall_s = None

        self.state_since = self.started
        self.last_status = None
        self.timer = self.create_timer(0.5, self.tick)
        self.publish_status('Waiting for a usable map and Nav2')

    def publish_status(self, detail):
        status = f'{self.state}: {detail}'
        if status != self.last_status:
            self.status_pub.publish(String(data=status))
            self.get_logger().info(status)
            self.last_status = status

    def set_state(self, state, detail):
        # ZH: 人工等待不消耗任务执行时间，但告警等待不代表任务成功。
        # EN: Operator hold is excluded from mission time and does not mean mission success.
        now = time.monotonic()
        if self.state == 'TARGET_HOLD' and state != self.state:
            self.hold_duration += now - self.hold_entered
            self.hold_entered = None
        if state == 'TARGET_HOLD' and self.state != state:
            self.hold_entered = now
        self.state = state
        self.state_since = now
        self.publish_status(detail)
        self.publish_alert(detail)

    def publish_alert(self, detail):
        """ZH: 发布已确认目标和任务状态；不冒充图片保存或人工确认。
        EN: Report the confirmed target and mission state without claiming image recording.
        """
        if self.target_message is None:
            return
        target = self.target_message
        stamp = target.header.stamp
        report = {
            'schema_version': 1, 'mission_id': self.mission_id,
            'state': self.state, 'detail': detail,
            'reported_stamp_ns': self.get_clock().now().nanoseconds,
            'target': {'frame_id': target.header.frame_id,
                       'stamp_ns': stamp.sec * 1_000_000_000 + stamp.nanosec,
                       'x': target.point.x, 'y': target.point.y, 'z': target.point.z},
            'stop_confirmed': self.stop_is_confirmed(),
            'recording_acknowledged': self.recorded,
            'approach_complete': self.approach_completed,
            'return_complete': self.state == 'DONE',
        }
        self.alert_pub.publish(String(data=json.dumps(report, allow_nan=False)))

    def mission_elapsed(self):
        """ZH: 使用真实秒计执行超时，扣除人工等待。
        EN: Use wall seconds for execution timeouts, excluding operator hold.
        """
        now = time.monotonic()
        waiting = now - self.hold_entered if self.hold_entered is not None else 0.0
        return now - self.started - self.hold_duration - waiting

    def on_map(self, message):
        q = message.info.origin.orientation
        try:
            self.grid = Grid(
                width=message.info.width,
                height=message.info.height,
                resolution=message.info.resolution,
                origin_x=message.info.origin.position.x,
                origin_y=message.info.origin.position.y,
                origin_yaw=yaw_from_quaternion(q),
                data=tuple(message.data),
            )
            self.map_revision += 1
        except ValueError as error:
            self.get_logger().warn(f'Ignoring invalid map: {error}')

    def on_target(self, message):
        if self.target is not None or self.state in ('DONE', 'FAILED'):
            return
        if message.header.frame_id != 'map':
            self.get_logger().warn('Ignoring /rescue_target outside the map frame')
            return
        if not all(math.isfinite(value) for value in
                   (message.point.x, message.point.y, message.point.z)):
            self.get_logger().warn('Ignoring non-finite rescue target')
            return
        self.target = (message.point.x, message.point.y)
        self.target_message = copy.deepcopy(message)
        self.target_received_at = time.monotonic()

        # ZH: 首次接受有效目标时结束搜索计时。
        # EN: Finish search timing when the first valid target is accepted.
        found_sim_ns = self.get_clock().now().nanoseconds
        if (
            self.search_start_sim_ns is not None
            and self.search_start_sim_ns > 0
            and found_sim_ns >= self.search_start_sim_ns
        ):
            search_sim_s = (
                found_sim_ns - self.search_start_sim_ns
            ) / 1_000_000_000

            search_wall_s = (
                self.target_received_at - self.search_start_wall_s
            )

            self.get_logger().info(
                f'SEARCH_RESULT: '
                f'search_sim_s={search_sim_s:.3f}, '
                f'search_wall_s={search_wall_s:.3f}, '
                f'target_x={message.point.x:.3f}, '
                f'target_y={message.point.y:.3f}'
            )
        else:
            # ZH: 未开始探索或仿真时钟异常时，不生成有效耗时。
            # EN: Do not report valid timing before exploration or after an invalid clock.
            self.get_logger().warn(
                'SEARCH_RESULT: timing unavailable; '
                'check exploration start and simulation clock'
            )
            
        self.approach_checked_revision = -1
        self.get_logger().info(f'Rescue target received at {self.target}')
        if self.state == 'EXPLORING':
            self.begin_target_stop()
        else:
            # ZH: 初始化或脱离充电座时先保留目标，记录基地后不会再发探索目标。
            # EN: Queue an early target until initialization/undocking and base capture finish.
            self.publish_alert('Target received; finishing initialization before stop confirmation')

    def reset_stop_samples(self):
        self.stopped_first_stamp_ns = None
        self.stopped_last_stamp_ns = None

    def on_odom(self, message):
        """ZH: 导航结束后，用多个新里程计样本确认低速持续时间。
        EN: Confirm sustained low speed using fresh odometry samples after navigation ends.
        """
        if (self.state not in ('TARGET_STOPPING', 'TARGET_HOLD') or
                self.goal_handle is not None or self.goal_send_pending):
            self.reset_stop_samples()
            return
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        now = self.get_clock().now().nanoseconds
        max_age_ns = self.get_parameter('stop_odom_max_age_s').value * 1e9
        twist = message.twist.twist
        velocities = (twist.linear.x, twist.linear.y, twist.angular.z)
        if (not all(math.isfinite(v) for v in velocities) or
                not 0 <= now - stamp <= max_age_ns or
                math.hypot(*velocities[:2]) >
                self.get_parameter('stop_linear_threshold_mps').value or
                abs(twist.angular.z) > self.get_parameter('stop_angular_threshold_rps').value):
            self.reset_stop_samples()
            return
        previous = self.stopped_last_stamp_ns
        if previous is not None and stamp == previous:
            return
        if previous is None or stamp < previous or stamp - previous > max_age_ns:
            self.stopped_first_stamp_ns = stamp
        self.stopped_last_stamp_ns = stamp

    def stop_is_confirmed(self):
        if (self.state not in ('TARGET_STOPPING', 'TARGET_HOLD') or
                self.goal_handle is not None or self.goal_send_pending or
                self.stopped_first_stamp_ns is None or self.stopped_last_stamp_ns is None):
            return False
        age_ns = self.get_clock().now().nanoseconds - self.stopped_last_stamp_ns
        return (0 <= age_ns <= self.get_parameter('stop_odom_max_age_s').value * 1e9 and
                self.stopped_last_stamp_ns - self.stopped_first_stamp_ns >=
                self.get_parameter('stop_settle_s').value * 1e9)

    def begin_target_stop(self):
        self.stop_started = time.monotonic()
        self.stop_odom_started = None
        self.reset_stop_samples()
        self.set_state('TARGET_STOPPING', 'Target confirmed; cancelling exploration and checking stop')
        self.request_nav_cancel()

    def request_nav_cancel(self):
        """ZH: 只取消本任务持有的导航目标；接受取消不等于导航已终止。
        EN: Cancel only this mission's goal; cancellation acceptance is not a terminal result.
        """
        handle = self.goal_handle
        if handle is None or self.cancel_requested:
            return
        self.cancel_requested = True
        try:
            future = handle.cancel_goal_async()
            future.add_done_callback(lambda result: self.on_nav_cancelled(result, handle))
        except Exception as error:
            self.fail(f'Could not request navigation cancellation: {error}')

    def on_nav_cancelled(self, future, handle):
        if self.goal_handle is not handle:
            return
        try:
            result = future.result()
            if (not result.goals_canceling and
                    result.return_code != CancelGoal.Response.ERROR_GOAL_TERMINATED):
                self.fail('Nav2 did not accept cancellation; stop is not confirmed')
        except Exception as error:
            self.fail(f'Navigation cancellation failed: {error}')

    def on_approach_request(self, request, response):
        """ZH: 只有告警停车后才接受接近指令。
        EN: Accept an approach command only after the alert stop has been confirmed.
        """
        del request
        if self.state != 'TARGET_HOLD' or not self.stop_is_confirmed():
            response.success = False
            response.message = 'Requires TARGET_HOLD and fresh stopped odometry'
            return response
        self.target_received_at = time.monotonic()
        self.approach_checked_revision = -1
        self.set_state('APPROACH_PENDING', 'Operator requested a safe target approach')
        response.success = True
        response.message = 'Approach requested; completion is reported on /meg_navigation/status'
        return response

    def on_return_request(self, request, response):
        """ZH: 可从告警等待或记录等待状态直接返航，不要求先接近目标。
        EN: Return from alert hold or recording wait without requiring a target approach.
        """
        del request
        allowed = self.state in ('TARGET_HOLD', 'WAIT_RECORDING')
        if (not allowed or self.base_pose is None or self.goal_handle is not None or
                self.goal_send_pending or
                (self.state == 'TARGET_HOLD' and not self.stop_is_confirmed())):
            response.success = False
            response.message = 'Requires an idle TARGET_HOLD/WAIT_RECORDING and a captured base pose'
            return response
        self.set_state('RETURN_PENDING', 'Operator requested return to the captured base pose')
        response.success = True
        response.message = 'Return requested; completion is reported on /meg_navigation/status'
        return response

    def on_dock(self, message):
        self.docked = message.is_docked

    def on_recorded(self, message):
        if message.data and self.target is not None:
            self.recorded = True
            self.publish_alert('External recorder acknowledged saving target position and image')

    def robot_xy(self):
        try:
            transform = self.tf_buffer.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        return (transform.transform.translation.x,
                transform.transform.translation.y)

    def nav2_is_active(self):
        if self.nav_active:
            return True
        if self.nav_state_future is not None:
            if not self.nav_state_future.done():
                return False
            try:
                result = self.nav_state_future.result()
                self.nav_active = (result.current_state.id ==
                                   State.PRIMARY_STATE_ACTIVE)
            except Exception as error:
                self.get_logger().warn(f'Nav2 lifecycle check failed: {error}')
            self.nav_state_future = None
            return self.nav_active
        if self.nav_state_client.service_is_ready():
            self.nav_state_future = self.nav_state_client.call_async(GetState.Request())
        return False

    def fail(self, reason):
        self.set_state('FAILED', reason)
        self.request_nav_cancel()

    def start_undock(self):
        if not self.undock_client.server_is_ready():
            self.fail('Robot is docked but the undock action is unavailable')
            return
        future = self.undock_client.send_goal_async(Undock.Goal())
        future.add_done_callback(self.on_undock_accepted)
        self.set_state('UNDOCKING', 'Undocking before navigation')

    def on_undock_accepted(self, future):
        try:
            handle = future.result()
        except Exception as error:
            self.fail(f'Undock request failed: {error}')
            return
        if not handle.accepted:
            self.fail('Undock goal was rejected')
            return
        handle.get_result_async().add_done_callback(self.on_undock_result)

    def on_undock_result(self, future):
        try:
            status = future.result().status
        except Exception as error:
            self.fail(f'Undock result failed: {error}')
            return
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.set_state('CAPTURE_BASE', 'Recording a reachable return pose')
        else:
            self.fail(f'Undock ended with status {status}')

    def send_nav_goal(self, kind, pose):
        if (self.goal_send_pending or self.goal_handle is not None or
                self.state in ('TARGET_STOPPING', 'TARGET_HOLD', 'DONE', 'FAILED')):
            return
        request = NavigateToPose.Goal()
        request.pose = pose
        self.goal_kind = kind
        self.goal_xy = (pose.pose.position.x, pose.pose.position.y)
        self.goal_started = time.monotonic()
        self.goal_send_pending = True
        future = self.nav_client.send_goal_async(request)
        future.add_done_callback(self.on_nav_accepted)
        self.publish_status(f'Sending {kind} goal at {self.goal_xy}')

    def on_nav_accepted(self, future):
        self.goal_send_pending = False
        try:
            handle = future.result()
        except Exception as error:
            self.fail(f'Goal request failed; acceptance is unknown: {error}')
            return
        if not handle.accepted:
            self.finish_nav(False, 'Nav2 rejected the goal')
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(self.on_nav_result)
        if self.state in ('TARGET_STOPPING', 'TARGET_HOLD', 'DONE', 'FAILED'):
            # ZH: 目标先到、导航稍后被接受时，也必须取消，不能恢复探索。
            # EN: Cancel a late acceptance after detection rather than resuming exploration.
            self.request_nav_cancel()

    def on_nav_result(self, future):
        try:
            result = future.result()
            self.finish_nav(result.status == GoalStatus.STATUS_SUCCEEDED,
                            f'Nav2 status {result.status}')
        except Exception as error:
            self.fail(f'Nav2 result unavailable; stop is not confirmed: {error}')

    def finish_nav(self, success, detail):
        kind, xy = self.goal_kind, self.goal_xy
        self.goal_handle = None
        self.goal_send_pending = False
        self.goal_kind = None
        self.goal_xy = None
        self.goal_started = None
        self.cancel_requested = False
        if self.state == 'FAILED':
            return
        if self.state == 'TARGET_STOPPING':
            self.reset_stop_samples()
            self.publish_status(f'Navigation ended ({detail}); checking fresh odometry for a stop')
            return
        if kind == 'explore':
            if xy is not None and (success or detail.startswith('Nav2 status ')):
                self.exclusions.append(xy)
            if self.target is not None:
                self.set_state('EXPLORING',
                               f'Target sighted; mapping a safe approach: {detail}')
            else:
                self.set_state('EXPLORING', f'Exploration goal finished: {detail}')
        elif kind == 'approach':
            if success:
                self.approach_completed = True
                if self.get_parameter('require_recording_ack').value:
                    self.set_state('WAIT_RECORDING',
                                   'Target approached; waiting for saved position and image')
                else:
                    self.set_state('RETURN_PENDING', 'Target approached; returning to base')
            elif self.retries['approach'] < self.get_parameter('max_goal_retries').value:
                self.retries['approach'] += 1
                self.set_state('APPROACH_PENDING', f'Retrying approach: {detail}')
            else:
                self.fail(f'Approach failed: {detail}')
        elif kind == 'return':
            if success:
                self.set_state('DONE', 'Returned to base pose')
            elif self.retries['return'] < self.get_parameter('max_goal_retries').value:
                self.retries['return'] += 1
                self.set_state('RETURN_PENDING', f'Retrying return: {detail}')
            else:
                self.fail(f'Return failed: {detail}')

    def tick(self):
        if self.state in ('DONE', 'FAILED'):
            return
        if self.mission_elapsed() > self.get_parameter('mission_timeout_s').value:
            self.fail('Mission timed out')
            return
        if self.state == 'TARGET_STOPPING':
            if self.goal_handle is not None or self.goal_send_pending:
                self.request_nav_cancel()
                if time.monotonic() - self.stop_started > self.get_parameter('cancel_timeout_s').value:
                    self.fail('Navigation did not terminate within cancel_timeout_s; stop unconfirmed')
                return
            if self.stop_odom_started is None:
                self.stop_odom_started = time.monotonic()
            if self.stop_is_confirmed():
                self.set_state('TARGET_HOLD', 'Target reported; robot stopped; waiting for operator command')
                if self.target_response == 'approach':
                    self.target_received_at = time.monotonic()
                    self.set_state('APPROACH_PENDING', 'Automatic safe approach enabled by target_response')
            elif time.monotonic() - self.stop_odom_started > self.get_parameter('stop_timeout_s').value:
                self.fail('Fresh stopped odometry not confirmed within stop_timeout_s')
            return
        if self.state == 'TARGET_HOLD':
            return
        if (self.goal_started is not None and self.goal_handle is not None
                and not self.cancel_requested
                and time.monotonic() - self.goal_started >
                self.get_parameter('goal_timeout_s').value):
            self.get_logger().warn('Navigation goal timed out; cancelling')
            self.request_nav_cancel()

        if self.state == 'WAIT_READY':
            if (self.grid is None or
                    not any(0 <= value <= self.grid.free_threshold
                            for value in self.grid.data)):
                if (time.monotonic() - self.state_since >
                        self.get_parameter('map_ready_timeout_s').value):
                    self.fail('Map has no known free cells; check SLAM and /scan')
                return
            if (not self.nav_client.server_is_ready() or
                    not self.nav2_is_active()):
                return
            if not self.get_parameter('require_dock_status').value:
                self.set_state('CAPTURE_BASE', 'Recording a reachable return pose')
                return
            if self.docked is None:
                return
            if self.docked:
                self.start_undock()
            else:
                self.set_state('CAPTURE_BASE', 'Recording a reachable return pose')
            return

        if self.state == 'CAPTURE_BASE':
            xy = self.robot_xy()
            if xy is None:
                return
            self.base_pose = make_pose(self.get_clock(), xy[0], xy[1], 0.0)
            if self.target is not None:
                self.begin_target_stop()
            else:
                # ZH: 完成初始化，开始探索时启动搜索计时。
                # EN: Start search timing after initialization, when exploration begins.
                self.search_start_sim_ns = self.get_clock().now().nanoseconds
                self.search_start_wall_s = time.monotonic()

                self.set_state('EXPLORING', 'Starting frontier exploration')
            return

        if self.state == 'EXPLORING':
            if self.goal_handle is not None or self.goal_send_pending:
                return
            xy = self.robot_xy()
            if xy is None:
                return
            if self.target is not None:
                if (time.monotonic() - self.target_received_at >
                        self.get_parameter('approach_map_wait_s').value):
                    self.fail('Target sighted but no mapped approach route was found')
                    return
                if self.map_revision != self.approach_checked_revision:
                    approach = choose_approach_goal(
                        self.grid, self.grid.world_to_cell(*xy), *self.target,
                        stop_distance_m=self.get_parameter('stop_distance_m').value,
                        clearance_m=self.get_parameter('clearance_m').value)
                    self.approach_checked_revision = self.map_revision
                    if approach is not None:
                        self.set_state('APPROACH_PENDING',
                                       'Target located; mapped approach route is ready')
                        return
            goal = choose_frontier_goal(
                self.grid, self.grid.world_to_cell(*xy), self.exclusions,
                clearance_m=self.get_parameter('clearance_m').value,
                min_travel_m=0.2 if self.target is not None else 0.5,
                preferred_target=self.target)
            if goal is None:
                # The map may still be growing after an earlier arrival.
                if (time.monotonic() - self.state_since >
                        self.get_parameter('frontier_wait_s').value):
                    self.fail('No reachable frontier or mapped approach route')
                return
            self.send_nav_goal('explore', make_pose(self.get_clock(), goal.x, goal.y, goal.yaw))
            return

        if self.state == 'APPROACH_PENDING':
            if self.grid is None or self.target is None:
                return
            xy = self.robot_xy()
            if xy is None:
                return
            goal = choose_approach_goal(
                self.grid, self.grid.world_to_cell(*xy), *self.target,
                stop_distance_m=self.get_parameter('stop_distance_m').value,
                clearance_m=self.get_parameter('clearance_m').value)
            if goal is None:
                if self.target_response == 'hold':
                    self.set_state('TARGET_HOLD',
                                   'No mapped safe approach route; remaining stopped for operator decision')
                    return
                if (time.monotonic() - self.target_received_at <
                        self.get_parameter('approach_map_wait_s').value):
                    self.set_state('EXPLORING',
                                   'Target sighted; exploring for a mapped approach')
                    return
                self.fail('No reachable pose at the requested marker stopping distance')
                return
            self.set_state('APPROACHING', 'Moving to a safe marker standoff pose')
            self.send_nav_goal('approach', make_pose(self.get_clock(), goal.x, goal.y, goal.yaw))
            return

        if self.state == 'RETURN_PENDING':
            if self.base_pose is None:
                self.fail('Base pose was not recorded')
                return
            self.base_pose.header.stamp = self.get_clock().now().to_msg()
            self.set_state('RETURNING', 'Navigating back to base')
            self.send_nav_goal('return', self.base_pose)

        if self.state == 'WAIT_RECORDING':
            if self.recorded:
                self.set_state('RETURN_PENDING', 'Recording confirmed; returning to base')
            elif (time.monotonic() - self.state_since >
                  self.get_parameter('recording_timeout_s').value):
                self.fail('Timed out waiting for /rescue_recorded')


def main(args=None):
    rclpy.init(args=args)
    node = RescueMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
