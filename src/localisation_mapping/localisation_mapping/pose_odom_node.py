# ROS 2 node: wheel-odometry-only baseline -> /pose_odom (map frame, no LiDAR)

from __future__ import annotations

from geometry_msgs.msg import PoseWithCovarianceStamped
from localisation_mapping.odom_baseline import odom_to_start_frame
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

        self.map_frame = str(self.get_parameter('map_frame').value)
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
