"""ZH: 保留团队 PF 算法，修正扫描/里程计时间对齐并限制旧 TF 修正寿命。
EN: Retain the team's PF algorithm while synchronising scan-time odometry and bounding TF correction age.
"""
import json
import math
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.time import Time
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import String
from tf2_ros import TransformException
from localisation_mapping.particle_filter_node import ParticleFilterNode
from localisation_mapping.pf_ros_utils import odometry_delta, scan_to_ranges_angles, quaternion_from_yaw
from localisation_mapping.odom_baseline import map_to_odom
from .core import seconds, tf_pose, freshness


class TimedParticleFilter(ParticleFilterNode):
    """ZH: 新工作区专用闭环包装，不修改原搜救节点。
    EN: Closed-loop wrapper in the isolated workspace; existing rescue nodes remain untouched.
    """
    def __init__(self):
        self.correction = None
        self.scan_odom = None
        self.last_odom_stamp_s = None
        self.last_scan_stamp_s = None
        self.last_processed_scan_s = None
        self.dropped_stale_scans = 0
        self.dropped_tf_scans = 0
        super().__init__()
        self.declare_parameter('max_correction_age_s', .6)
        self.declare_parameter('max_input_age_s', .6)
        self.declare_parameter('transform_future_tolerance_s', .1)
        self.max_correction_age = float(self.get_parameter('max_correction_age_s').value)
        self.max_input_age = float(self.get_parameter('max_input_age_s').value)
        self.future_tolerance = float(self.get_parameter('transform_future_tolerance_s').value)
        self.health_pub = self.create_publisher(String, '/localisation_eval/pf_health', 10)
        self.create_timer(.1, self.publish_health)

    def _set_field(self, field):
        super()._set_field(field)
        self.scan_odom = None
        self.correction = None

    def odom_callback(self, msg):
        # ZH: 不提前把当前里程计积分到旧扫描；使用扫描时刻的同一 odom TF。
        # EN: Do not predict ahead of an old scan; use the same odometry TF at scan time.
        self.last_odom_stamp_s = seconds(msg.header.stamp)

    def scan_callback(self, msg):
        if self.filter is None:
            return
        stamp_s = seconds(msg.header.stamp)
        self.last_scan_stamp_s = stamp_s
        now = self.get_clock().now().nanoseconds*1e-9
        if not freshness(now, stamp_s, self.max_input_age):
            self.dropped_stale_scans += 1
            return
        if self.last_processed_scan_s is not None and stamp_s <= self.last_processed_scan_s:
            return
        sensor = self._lookup_sensor_in_base(msg)
        if sensor is None:
            self.dropped_tf_scans += 1
            return
        try:
            transform = self.tf_buffer.lookup_transform(self.odom_frame, self.base_frame,
                                                        Time.from_msg(msg.header.stamp), timeout=self.tf_timeout)
        except TransformException:
            self.dropped_tf_scans += 1
            return
        odom_pose = tf_pose(transform)
        ranges, angles = scan_to_ranges_angles(msg, max_range=self.max_range)
        if not np.any(np.isfinite(ranges)):
            return
        if self.scan_odom is not None:
            ds, dtheta = odometry_delta(self.scan_odom, odom_pose)
            # ZH: 静止时不添加运动噪声，微小累计运动在下一帧预测。
            # EN: Do not inject motion noise at standstill; accumulate subthreshold motion.
            if abs(ds) >= self.min_motion_ds or abs(dtheta) >= self.min_motion_dtheta:
                self.filter.predict(ds, dtheta)
                self.scan_odom = odom_pose
        else:
            self.scan_odom = odom_pose
        self.filter.update(ranges, angles, sensor_x=sensor[0], sensor_y=sensor[1], sensor_yaw=sensor[2])
        mean, cov = self.filter.estimate()
        self._publish_pose(mean, cov, msg.header.stamp)
        if self.publish_particles:
            self._publish_particles(msg.header.stamp)
        self.last_processed_scan_s = stamp_s
        self.correction = (map_to_odom(mean, odom_pose), stamp_s)

    def valid(self, now):
        return (self.correction is not None
                and freshness(now, self.correction[1], self.max_correction_age)
                and freshness(now, self.last_odom_stamp_s, self.max_input_age))

    def _publish_map_to_odom(self):
        # ZH: 只在源扫描及里程计仍新鲜时短期广播，超时停止，不无限重盖时间戳。
        # EN: Broadcast briefly only while scan correction and odometry are fresh; stop on expiry.
        if not hasattr(self, 'max_correction_age'):
            return
        now = self.get_clock().now()
        if not self.valid(now.nanoseconds*1e-9):
            return
        x,y,theta = self.correction[0]
        msg = TransformStamped()
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.odom_frame
        msg.header.stamp = (now+Duration(seconds=self.future_tolerance)).to_msg()
        msg.transform.translation.x, msg.transform.translation.y = float(x), float(y)
        q = quaternion_from_yaw(theta)
        msg.transform.rotation.x, msg.transform.rotation.y, msg.transform.rotation.z, msg.transform.rotation.w = q
        self.tf_broadcaster.sendTransform(msg)

    def publish_health(self):
        now = self.get_clock().now().nanoseconds*1e-9
        data = {'provider':'particle_filter_node','sim_s':now,'valid':bool(self.valid(now)),
                'correction_source_sim_s': self.correction[1] if self.correction else None,
                'last_scan_sim_s':self.last_processed_scan_s,'last_odom_sim_s':self.last_odom_stamp_s,
                'max_correction_age_s':self.max_correction_age,'dropped_stale_scans':self.dropped_stale_scans,
                'dropped_tf_scans':self.dropped_tf_scans}
        self.health_pub.publish(String(data=json.dumps(data, allow_nan=False)))


def main(args=None):
    rclpy.init(args=args)
    node = TimedParticleFilter()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
