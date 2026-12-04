# ROS 2 logger for localisation evaluation: /pose_pf, /odom, ground truth -> CSV
# Commit 1 skeleton: one raw row per incoming message, no timestamp matching yet

from __future__ import annotations

import csv
import datetime
import os

from geometry_msgs.msg import PoseWithCovarianceStamped
from localisation_mapping.pf_ros_utils import (
    planar_pose_from_transform,
    yaw_from_quaternion,
)
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage

CSV_HEADER = ['stamp', 'source', 'x', 'y', 'yaw']

SOURCE_PF = 'pf'
SOURCE_ODOM = 'odom'
SOURCE_GROUND_TRUTH = 'ground_truth'


def stamp_to_seconds(stamp):
    # builtin_interfaces/Time -> float seconds (sim time when the sim publishes it)
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def pose_from_stamped(msg):
    # geometry_msgs/PoseWithCovarianceStamped -> (x, y, yaw)
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    return p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)


def default_output_path():
    # One timestamped file per run under ~/group7_logs
    folder = os.path.expanduser('~/group7_logs')
    name = datetime.datetime.now().strftime('localisation_%Y%m%d_%H%M%S.csv')
    return os.path.join(folder, name)


class LocalisationLogger(Node):

    def __init__(self):
        super().__init__('localisation_logger')

        def declare(name, default):
            self.declare_parameter(
                name, default, ParameterDescriptor(dynamic_typing=True))

        declare('pf_topic', '/pose_pf')
        declare('odom_topic', '/pose_odom')
        declare('ground_truth_topic', '/sim_ground_truth_pose')
        # Name of the entity inside the TFMessage (child_frame_id); confirm on live sim
        declare('ground_truth_child_frame', 'turtlebot4')
        declare('output_csv', '')

        self.ground_truth_child = str(
            self.get_parameter('ground_truth_child_frame').value)

        output_csv = str(self.get_parameter('output_csv').value) or default_output_path()
        folder = os.path.dirname(output_csv)
        if folder:
            os.makedirs(folder, exist_ok=True)
        self.output_csv = output_csv
        self.csv_file = open(output_csv, 'w', newline='', encoding='utf-8')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(CSV_HEADER)
        self.csv_file.flush()

        self.create_subscription(
            PoseWithCovarianceStamped,
            str(self.get_parameter('pf_topic').value),
            self.pf_callback,
            qos_profile_sensor_data)
        self.create_subscription(
            PoseWithCovarianceStamped,
            str(self.get_parameter('odom_topic').value),
            self.odom_callback,
            qos_profile_sensor_data)
        self.create_subscription(
            TFMessage,
            str(self.get_parameter('ground_truth_topic').value),
            self.ground_truth_callback,
            qos_profile_sensor_data)

        self.get_logger().info(f'Logging localisation data to {output_csv}')

    def _write_row(self, stamp, source, pose):
        x, y, yaw = pose
        self.writer.writerow([
            f'{stamp_to_seconds(stamp):.6f}', source,
            f'{x:.6f}', f'{y:.6f}', f'{yaw:.6f}',
        ])
        self.csv_file.flush()

    def pf_callback(self, msg):
        self._write_row(msg.header.stamp, SOURCE_PF, pose_from_stamped(msg))

    def odom_callback(self, msg):
        self._write_row(msg.header.stamp, SOURCE_ODOM, pose_from_stamped(msg))

    def ground_truth_callback(self, msg):
        names = [t.child_frame_id for t in msg.transforms]
        for transform in msg.transforms:
            if transform.child_frame_id == self.ground_truth_child:
                self._write_row(
                    transform.header.stamp,
                    SOURCE_GROUND_TRUTH,
                    planar_pose_from_transform(transform))
                return
        self.get_logger().warn(
            f'No ground-truth entry named {self.ground_truth_child!r}; '
            f'names received: {names}',
            throttle_duration_sec=5.0)

    def destroy_node(self):
        self.csv_file.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LocalisationLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
