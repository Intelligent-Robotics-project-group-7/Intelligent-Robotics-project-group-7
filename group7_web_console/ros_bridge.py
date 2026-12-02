"""ZH: 只读 ROS 2 适配器；不发布速度、目标或导航指令。
EN: Read-only ROS 2 adapter; publishes no velocity, goals or navigation commands.
"""
import json
import math
import threading
import time

from core import finite, png_grid, stamp_of, yaw_of


class RosBridge:
    """ZH: 延迟导入 ROS，让 Windows 能运行演示模式。
    EN: Import ROS lazily so Windows can run demonstration mode.
    """
    def __init__(self, state, args):
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener, TransformException
        from nav_msgs.msg import OccupancyGrid, Odometry, Path
        from geometry_msgs.msg import PointStamped
        from std_msgs.msg import String

        self.rclpy, self.state = rclpy, state
        rclpy.init(args=[])
        self.node = Node('group7_web_monitor', parameter_overrides=[Parameter('use_sim_time', value=args.use_sim_time)])
        self.buffer = Buffer(node=self.node)
        self.listener = TransformListener(self.buffer, self.node)
        self.stop_requested = threading.Event()
        self.subscriptions = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)

        def on_map(msg):
            try:
                if msg.header.frame_id != state.frame:
                    raise ValueError(f'Expected map frame {state.frame}, got {msg.header.frame_id}')
                info = msg.info
                if not finite(info.resolution, info.origin.position.x, info.origin.position.y) or info.resolution <= 0:
                    raise ValueError('Invalid map geometry')
                metadata = {'frame_id': msg.header.frame_id, 'width': info.width, 'height': info.height,
                            'resolution': info.resolution, 'stamp': stamp_of(msg.header.stamp),
                            'origin': {'x': info.origin.position.x, 'y': info.origin.position.y,
                                       'yaw': yaw_of(info.origin.orientation)}}
                state.update_map(metadata, png_grid(info.width, info.height, msg.data))
            except ValueError as exc:
                state.event('MAP_ERROR', str(exc))

        def on_target(msg):
            state.set_target({'frame_id': msg.header.frame_id, 'stamp': stamp_of(msg.header.stamp),
                              'x': msg.point.x, 'y': msg.point.y, 'z': msg.point.z}, args.target_topic)

        def on_alert(msg):
            try:
                def reject_constant(value):
                    raise ValueError('Non-finite JSON constant: ' + value)
                payload = json.loads(msg.data, parse_constant=reject_constant)
                if not isinstance(payload, dict) or payload.get('schema_version') != 1:
                    raise ValueError('Unsupported alert schema')
                with state.lock:
                    state.alert = payload
                    state.mission = {'state': str(payload.get('state', 'UNKNOWN')), 'detail': str(payload.get('detail', ''))}
                # ZH: 晚加入页面时，由持久化告警恢复已发现目标。
                # EN: Recover a found target from the latched alert for late viewers.
                target = payload.get('target')
                if isinstance(target, dict):
                    stamp = int(target.get('stamp_ns', 0))
                    sec, nanosec = divmod(stamp, 1_000_000_000)
                    state.set_target({'frame_id': target.get('frame_id'), 'stamp': {'sec': sec, 'nanosec': nanosec},
                                      'x': target.get('x'), 'y': target.get('y'), 'z': target.get('z')}, args.alert_topic)
                state.event('MISSION', state.mission['state'] + ': ' + state.mission['detail'])
            except (ValueError, TypeError, OverflowError) as exc:
                state.event('ALERT_ERROR', str(exc))

        def on_status(msg):
            name, _, detail = msg.data.partition(':')
            with state.lock:
                state.mission = {'state': name.strip(), 'detail': detail.strip()}
            state.event('MISSION', msg.data)

        def on_odom(msg):
            v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
            if finite(v, w):
                with state.lock:
                    state.odom = {'v': v, 'w': w, 'stamp': stamp_of(msg.header.stamp), 'received': time.monotonic()}

        def on_path(msg):
            if msg.header.frame_id != state.frame:
                return
            points = msg.poses
            # ZH: 限制浏览器负担，保留终点。 EN: Bound browser work while retaining the endpoint.
            step = max(1, math.ceil(len(points) / 1500))
            sampled = list(points[::step])
            if len(points) and sampled[-1] is not points[-1]:
                sampled.append(points[-1])
            xy = [[p.pose.position.x, p.pose.position.y] for p in sampled if finite(p.pose.position.x, p.pose.position.y)]
            with state.lock:
                state.path = {'points': xy, 'stamp': stamp_of(msg.header.stamp), 'received': time.monotonic()}

        map_qos = latched if args.map_durability == 'transient_local' else QoSProfile(depth=1)
        for msg_type, topic, callback, qos in (
            (OccupancyGrid, args.map_topic, on_map, map_qos),
            (PointStamped, args.target_topic, on_target, 10),
            (String, args.alert_topic, on_alert, latched),
            (String, args.status_topic, on_status, 10),
            (Odometry, args.odom_topic, on_odom, qos_profile_sensor_data),
            (Path, args.path_topic, on_path, qos_profile_sensor_data),
        ):
            self.subscriptions.append(self.node.create_subscription(msg_type, topic, callback, qos))

        def tick():
            now_s = self.node.get_clock().now().nanoseconds / 1e9
            state.tick(now_s)
            try:
                tr = self.buffer.lookup_transform(state.frame, state.base, Time())
                p, q = tr.transform.translation, tr.transform.rotation
                if not finite(p.x, p.y, p.z):
                    raise ValueError('Invalid robot position')
                state.update_robot({'x': p.x, 'y': p.y, 'z': p.z, 'yaw': yaw_of(q),
                                    'stamp': stamp_of(tr.header.stamp), 'frame_id': state.frame})
            except (TransformException, ValueError) as exc:
                with state.lock:
                    state.tf_error = str(exc)[:300]

        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.node.create_timer(.2, tick, clock=self.steady)
        self.thread = threading.Thread(target=self.run, name='ros-monitor', daemon=True)
        self.thread.start()

    def run(self):
        """ZH: 异常会显示在网页上，不冒充正常在线。 EN: Surface worker failures instead of claiming live data."""
        try:
            while self.rclpy.ok() and not self.stop_requested.is_set():
                self.rclpy.spin_once(self.node, timeout_sec=.2)
        except Exception as exc:
            with self.state.lock:
                self.state.error = f'ROS worker stopped: {exc}'

    def stop(self):
        """ZH: 有序结束后台线程。 EN: Stop the background thread cleanly."""
        self.stop_requested.set()
        self.thread.join(timeout=3)
        if not self.thread.is_alive():
            self.node.destroy_node()
            if self.rclpy.ok():
                self.rclpy.shutdown()
