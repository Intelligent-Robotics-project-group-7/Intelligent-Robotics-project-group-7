"""ZH: 检查实际传感器、地图、TF、视觉和 Nav2，成功后才允许启动任务。
EN: Gate mission startup on actual sensors, map, TF, vision and active Nav2.
"""

import argparse
import json
import math
import subprocess
import time

from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from group7_bringup.policy import Readiness, boolean, fallback_needed, positive


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class ReadyNode(Node):
    def __init__(self, mode, require_vision):
        super().__init__('group7_ready_' + mode)
        self.mode = mode
        self.require_vision = require_vision
        self.state = Readiness()
        self.create_subscription(Clock, '/clock', self.on_clock, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.lifecycle_clients, self.lifecycle_pending = {}, {}
        if mode == 'mission':
            map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.action = ActionClient(self, NavigateToPose, '/navigate_to_pose')
            for name in ('controller_server', 'planner_server', 'bt_navigator'):
                self.lifecycle_clients[name] = self.create_client(GetState, '/' + name + '/get_state')
            if require_vision:
                self.create_subscription(Image, '/oakd/rgb/preview/image_raw',
                                         lambda msg: self.on_image('rgb', msg), qos_profile_sensor_data)
                self.create_subscription(Image, '/oakd/rgb/preview/depth',
                                         lambda msg: self.on_image('depth', msg), qos_profile_sensor_data)
                self.create_subscription(CameraInfo, '/oakd/rgb/preview/camera_info',
                                         self.on_camera_info, qos_profile_sensor_data)
                self.create_subscription(String, '/perception/people/tracks', self.on_tracks, 10)

    def on_clock(self, message):
        self.state.clock(stamp_ns(message.clock), time.monotonic())

    def record(self, name, message):
        self.state.record(name, stamp_ns(message.header.stamp), time.monotonic())

    def on_odom(self, message):
        twist = message.twist.twist
        if message.child_frame_id and all(math.isfinite(v) for v in
                                          (twist.linear.x, twist.linear.y, twist.angular.z)):
            self.record('odom', message)

    def on_scan(self, message):
        if message.header.frame_id and len(message.ranges) > 0:
            self.record('scan', message)

    def on_map(self, message):
        self.state.has_map = (message.header.frame_id == 'map' and
                              message.info.width > 0 and message.info.height > 0 and
                              message.info.resolution > 0 and
                              any(0 <= value <= 50 for value in message.data))

    def on_image(self, name, message):
        if message.header.frame_id and message.width > 0 and message.height > 0 and message.data:
            self.record(name, message)

    def on_camera_info(self, message):
        if message.width > 0 and message.height > 0 and message.k[0] > 0 and message.k[4] > 0:
            self.record('camera_info', message)

    def on_tracks(self, message):
        try:
            frame = json.loads(message.data)
        except (ValueError, TypeError):
            return
        # ZH: 空检测也是合法帧；不能要求先看到人物才允许探索。
        # EN: Empty detections are valid; exploring must not require a person already in view.
        if (isinstance(frame, dict) and frame.get('event') == 'frame' and
                type(frame.get('stamp_ns')) is int and frame.get('image_frame_id') and
                frame.get('use_depth') is True and isinstance(frame.get('tracks'), list)):
            self.state.record('tracks', frame['stamp_ns'], time.monotonic())

    def update_mission_interfaces(self):
        if self.mode != 'mission':
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            p, q = tf.transform.translation, tf.transform.rotation
            self.state.pose_available = all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w))
        except TransformException:
            self.state.pose_available = False
        self.state.navigation_action_ready = self.action.server_is_ready()
        for name, client in self.lifecycle_clients.items():
            future = self.lifecycle_pending.get(name)
            if future is not None and future.done():
                try:
                    if future.result().current_state.id == 3:
                        self.state.nav_active.add(name)
                    else:
                        self.state.nav_active.discard(name)
                except Exception:
                    self.state.nav_active.discard(name)
                self.lifecycle_pending.pop(name)
            if name not in self.lifecycle_pending and client.service_is_ready():
                self.lifecycle_pending[name] = client.call_async(GetState.Request())
        if self.require_vision:
            publishers = self.get_publishers_info_by_topic('/rescue_target')
            subscribers = self.get_subscriptions_info_by_topic('/perception/people/tracks')
            self.state.auto_target_connected = (
                any(p.node_name == 'auto_rescue_target' for p in publishers) and
                any(p.node_name == 'auto_rescue_target' for p in subscribers))


def gz_lidar_exists(topic):
    try:
        result = subprocess.run(['gz', 'topic', '-l'], capture_output=True,
                                text=True, timeout=5, check=False)
        return result.returncode == 0 and topic in result.stdout.splitlines()
    except (OSError, subprocess.TimeoutExpired):
        return False


def run_gate(node, timeout, allow_fallback, gz_topic):
    started = time.monotonic()
    base_ready_since = None
    last_report, last_interfaces, last_gz_check = -math.inf, -math.inf, -math.inf
    gz_has_lidar = False
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.2)
        now = time.monotonic()
        if now - last_interfaces > 1.:
            node.update_mission_interfaces()
            last_interfaces = now
        missing = node.state.missing(node.mode, now, node.require_vision)
        if not missing:
            node.get_logger().info('ZH: 所需数据已就绪。 EN: Ready: ' + node.mode)
            return 0
        if node.mode == 'scan_probe' and allow_fallback:
            base_missing = [item for item in missing if item != '/scan']
            if not base_missing:
                if base_ready_since is None:
                    base_ready_since = now
                if now - base_ready_since > 20 and now - last_gz_check > 5:
                    gz_has_lidar = gz_lidar_exists(gz_topic)
                    last_gz_check = now
                if fallback_needed(node.state, now, base_ready_since,
                                   node.count_publishers('/scan'), gz_has_lidar):
                    node.get_logger().warn('ZH: 需补充雷达桥。 EN: No ROS scan publisher; requesting lidar bridge.')
                    return 10
            else:
                base_ready_since = None
        if now - last_report > 5.:
            node.get_logger().info('ZH: 等待就绪。 EN: Waiting for: ' + ', '.join(missing))
            last_report = now
        if now - started > timeout:
            node.get_logger().error('ZH: 就绪检查超时，未启动任务。 EN: Readiness timeout: ' + ', '.join(missing))
            return 1
    return 130


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('scan_probe', 'sim', 'mission'), required=True)
    parser.add_argument('--timeout', type=positive, default=600.)
    parser.add_argument('--require-vision', type=boolean, default=True)
    parser.add_argument('--allow-fallback', type=boolean, default=False)
    parser.add_argument('--gz-topic', default='')
    options, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = ReadyNode(options.mode, options.require_vision)
    try:
        code = run_gate(node, options.timeout, options.allow_fallback, options.gz_topic)
    except (KeyboardInterrupt, ExternalShutdownException):
        code = 130
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code
