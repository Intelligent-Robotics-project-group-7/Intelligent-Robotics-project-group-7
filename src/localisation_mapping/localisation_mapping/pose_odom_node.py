# ROS 2 node: wheel-odometry-only baseline -> /pose_odom (map frame, no LiDAR)

from __future__ import annotations

from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from localisation_mapping.odom_baseline import map_to_odom, odom_to_start_frame
from localisation_mapping.pf_ros_utils import (
    pose_from_odometry_msg,
    quaternion_from_yaw,
)
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster


class PoseOdomNode(Node):

    def __init__(self):
        super().__init__('pose_odom_node')

        def declare(name, default):
            self.declare_parameter(
                name, default, ParameterDescriptor(dynamic_typing=True))

        declare('odom_topic', '/odom')
        declare('pose_topic', '/pose_odom')
        declare('map_frame', 'map')
        # Where the robot starts in the map; (0, 0, 0) is the Gazebo spawn point
        declare('initial_pose_x', 0.0)
        declare('initial_pose_y', 0.0)
        declare('initial_pose_yaw', 0.0)
        # Odometry-only closed-loop arm: publish a fixed map -> odom at the start pose
        # Only one node may publish map -> odom, so SLAM Toolbox and the PF must be off
        declare('publish_map_to_odom', False)
        declare('odom_frame', 'odom')

        self.map_frame = str(self.get_parameter('map_frame').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.publish_map_to_odom = bool(
            self.get_parameter('publish_map_to_odom').value)
        self.static_broadcaster = (
            StaticTransformBroadcaster(self) if self.publish_map_to_odom else None)
        self.start = (
            float(self.get_parameter('initial_pose_x').value),
            float(self.get_parameter('initial_pose_y').value),
            float(self.get_parameter('initial_pose_yaw').value),
        )
        self.odom_origin = None

        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped,
            str(self.get_parameter('pose_topic').value), 10)
        self.create_subscription(
            Odometry,
            str(self.get_parameter('odom_topic').value),
            self.odom_callback,
            qos_profile_sensor_data)

        self.get_logger().info(
            f'Publishing odometry-only pose from start {self.start}')

    def odom_callback(self, msg):
        odom_pose = pose_from_odometry_msg(msg)
        if self.odom_origin is None:
            self.odom_origin = odom_pose
            self.get_logger().info(f'Odometry origin set to {odom_pose}')
            if self.publish_map_to_odom:
                self._publish_static_map_to_odom(odom_pose)

        x, y, yaw = odom_to_start_frame(self.start, self.odom_origin, odom_pose)
        qx, qy, qz, qw = quaternion_from_yaw(yaw)

        out = PoseWithCovarianceStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.map_frame
        out.pose.pose.position.x = x
        out.pose.pose.position.y = y
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation.x = qx
        out.pose.pose.orientation.y = qy
        out.pose.pose.orientation.z = qz
        out.pose.pose.orientation.w = qw
        out.pose.covariance = list(msg.pose.covariance)
        self.pose_pub.publish(out)

    def _publish_static_map_to_odom(self, odom_origin):
        # The robot starts at self.start in the map and at odom_origin in odom,
        # and a fixed map -> odom keeps that relation, so the map pose is pure odometry
        x, y, yaw = map_to_odom(self.start, odom_origin)
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        out = TransformStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self.map_frame
        out.child_frame_id = self.odom_frame
        out.transform.translation.x = x
        out.transform.translation.y = y
        out.transform.translation.z = 0.0
        out.transform.rotation.x = qx
        out.transform.rotation.y = qy
        out.transform.rotation.z = qz
        out.transform.rotation.w = qw
        self.static_broadcaster.sendTransform(out)
        self.get_logger().info(
            f'Published static {self.map_frame} -> {self.odom_frame}: '
            f'({x:.3f}, {y:.3f}, {yaw:.3f})')


def main(args=None):
    rclpy.init(args=args)
    node = PoseOdomNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
