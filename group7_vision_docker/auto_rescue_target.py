"""ZH: 无需人工选人，将单个人员的稳定观测转换为 map 位置并可交接搜救任务。
EN: Automatically confirm one person, transform observations into map, and optionally hand off to the mission.
"""

from collections import OrderedDict
import json
import math
import time

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_geometry_msgs import do_transform_point
from tf2_ros import Buffer, TransformException, TransformListener

from auto_target_policy import ConfirmationGate, observation_is_fresh, select_candidate


class AutoRescueTarget(Node):
    def __init__(self):
        super().__init__("auto_rescue_target")
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.minimum_score = self.declare_parameter("minimum_score", 0.6).value
        self.maximum_age = self.declare_parameter("maximum_age_s", 1.0).value
        self.publish_to_mission = self.declare_parameter("publish_to_mission", False).value
        self.repeat_period = self.declare_parameter("repeat_period_s", 1.0).value
        if (not self.map_frame or not math.isfinite(self.minimum_score)
                or not 0 <= self.minimum_score <= 1 or not math.isfinite(self.maximum_age)
                or self.maximum_age <= 0 or not math.isfinite(self.repeat_period)
                or self.repeat_period <= 0):
            raise ValueError("Invalid automatic target parameters")
        self.gate = ConfirmationGate(
            minimum_frames=self.declare_parameter("minimum_frames", 5).value,
            minimum_span_s=self.declare_parameter("minimum_span_s", 0.5).value,
            maximum_gap_s=self.declare_parameter("maximum_gap_s", 1.0).value,
            maximum_shift_m=self.declare_parameter("maximum_shift_m", 0.35).value,
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.map_pub = self.create_publisher(PointStamped, "/perception/people/target_map", 10)
        self.status_pub = self.create_publisher(String, "/perception/people/auto_target_status", 10)
        self.mission_pub = (self.create_publisher(PointStamped, "/rescue_target", 10)
                            if self.publish_to_mission else None)
        self.create_subscription(String, "/perception/people/tracks", self.receive, 10)
        self.pending = OrderedDict()
        self.last_input_stamp = -1
        self.last_processed_stamp = -1
        self.latched = None
        self.last_publish_ns = None
        self.last_clock_ns = None
        self.last_status = None
        self.last_status_wall = 0.0
        self.create_timer(0.05, self.tick)
        self.status("WAITING", "waiting_for_confirmed_tracks", force=True)

    def status(self, state, reason, force=False):
        """ZH: 限制状态日志频率；状态本身不参与确认计时。
        EN: Throttle status logging without using wall time for confirmation.
        """
        now = time.monotonic()
        key = (state, reason, len(self.gate.samples))
        if not force and (key == self.last_status or now - self.last_status_wall < 1.0):
            return
        report = {"state": state, "reason": reason, "candidate_frames": len(self.gate.samples),
                  "map_frame": self.map_frame, "publish_to_mission": self.publish_to_mission}
        if self.latched is not None:
            report.update(stamp_ns=self.gate.target.stamp_ns,
                          map_xyz=list(self.gate.target.xyz),
                          track_id=self.gate.target.key[1])
        text = json.dumps(report)
        self.status_pub.publish(String(data=text))
        self.get_logger().info(text)
        self.last_status, self.last_status_wall = key, now

    def receive(self, message):
        if self.latched is not None:
            return
        try:
            frame = json.loads(message.data)
        except (TypeError, ValueError):
            return
        if not isinstance(frame, dict):
            return
        if frame.get("event") == "watchdog":
            self.pending.clear()
            self.gate.reset()
            self.status("WAITING", "tracker_input_timeout")
            return
        if frame.get("event") != "frame":
            return
        stamp = frame.get("stamp_ns")
        if type(stamp) is not int or stamp <= self.last_input_stamp:
            return
        self.last_input_stamp = stamp
        if not observation_is_fresh(stamp, self.get_clock().now().nanoseconds, self.maximum_age):
            self.pending.clear()
            self.gate.reset()
            self.status("WAITING", "stale_or_future_observation")
            return
        candidate, reason = select_candidate(frame, self.minimum_score)
        source_frame = frame.get("image_frame_id")
        if candidate is None or not isinstance(source_frame, str) or not source_frame:
            self.pending.clear()
            self.gate.reset()
            self.status("WAITING", reason if candidate is None else "missing_source_frame")
            return
        self.pending[stamp] = (source_frame, candidate)
        while len(self.pending) > 10:
            self.pending.popitem(last=False)
        self.process_pending()

    def process_pending(self):
        """ZH: 精确查询图像时刻的 TF，暂时缺失时短暂排队重试。
        EN: Query TF at the image timestamp and briefly queue observations while TF is pending.
        """
        for stamp in list(self.pending):
            if stamp <= self.last_processed_stamp:
                self.pending.pop(stamp)
                continue
            if not observation_is_fresh(stamp, self.get_clock().now().nanoseconds, self.maximum_age):
                self.pending.pop(stamp)
                self.gate.reset()
                continue
            frame_id, candidate = self.pending[stamp]
            point = PointStamped()
            point.header.frame_id = frame_id
            point.header.stamp.sec, point.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
            point.point.x, point.point.y, point.point.z = candidate["xyz"]
            try:
                transform = self.tf_buffer.lookup_transform(
                    self.map_frame, frame_id, Time.from_msg(point.header.stamp))
                mapped = do_transform_point(point, transform)
            except TransformException:
                self.status("WAITING_TF", "source_image_time_transform_unavailable")
                continue
            self.pending.pop(stamp)
            self.last_processed_stamp = stamp
            position = (mapped.point.x, mapped.point.y, mapped.point.z)
            target = self.gate.observe(candidate["key"], stamp, position)
            if target is None:
                self.status("CANDIDATE", "accumulating_stable_map_observations")
                continue
            self.latched = PointStamped()
            self.latched.header.frame_id = self.map_frame
            self.latched.header.stamp.sec, self.latched.header.stamp.nanosec = divmod(
                target.stamp_ns, 1_000_000_000)
            self.latched.point.x, self.latched.point.y, self.latched.point.z = target.xyz
            self.pending.clear()
            self.publish_record()
            self.status("FOUND", "stationary_target_confirmed", force=True)
            break

    def publish_record(self):
        """ZH: 重发已确认的位置记录，保留原确认时间戳，不伪装成新观测。
        EN: Repeat the confirmed location record with its original timestamp, not a new observation time.
        """
        self.map_pub.publish(self.latched)
        if self.mission_pub is not None:
            self.mission_pub.publish(self.latched)
        self.last_publish_ns = self.get_clock().now().nanoseconds

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if self.last_clock_ns is not None and now < self.last_clock_ns:
            # ZH: 世界重置时清除旧位置；SLAM 和任务节点也应随世界一起重启。
            # EN: Clear old locations on clock reset; restart SLAM/mission with the world too.
            self.pending.clear()
            self.gate.target = None
            self.gate.reset()
            self.latched = None
            self.last_input_stamp = self.last_processed_stamp = -1
            self.last_publish_ns = None
            self.status("WAITING", "simulation_clock_reset", force=True)
        self.last_clock_ns = now
        if self.latched is None:
            self.process_pending()
        elif self.last_publish_ns is None or (now - self.last_publish_ns) / 1e9 >= self.repeat_period:
            self.publish_record()


def main():
    rclpy.init()
    node = None
    try:
        node = AutoRescueTarget()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
