#ROS 2 node wrapping ParticleFilter: /odom + /scan + /map -> /pose_pf

from __future__ import annotations

from geometry_msgs.msg import (
    Pose, PoseArray, PoseWithCovarianceStamped, TransformStamped)
from localisation_mapping.odom_baseline import map_to_odom
from localisation_mapping.pf_core import (
    create_particles,
    create_uniform_particles,
    LikelihoodField,
    make_box_occupancy,
    ParticleFilter,
)
from localisation_mapping.pf_ros_utils import (
    accumulate_odometry,
    likelihood_field_from_grid_msg,
    motion_above_threshold,
    odometry_delta,
    planar_pose_from_transform,
    pose_from_odometry_msg,
    quaternion_from_yaw,
    scan_to_ranges_angles,
)
from nav_msgs.msg import OccupancyGrid, Odometry
import numpy as np
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener


class ParticleFilterNode(Node):

    def __init__(self):
        super().__init__('particle_filter_node')

        def declare(name, default):
            self.declare_parameter(
                name, default, ParameterDescriptor(dynamic_typing=True))

        declare('scan_topic', '/scan')
        declare('odom_topic', '/odom')
        declare('map_topic', '/map')
        declare('pose_topic', '/pose_pf')
        declare('particle_topic', '/particle_cloud')
        declare('map_frame', 'map')
        declare('base_frame', 'base_link')
        declare('tf_timeout', 0.2)

        declare('num_particles', 500)
        declare('beam_stride', 4)
        declare('sigma_s', 0.02)
        declare('sigma_theta', 0.01)
        declare('sigma_z', 0.2)
        declare('z_hit', 0.95)
        declare('z_rand', 0.05)
        declare('max_range', 12.0)
        declare('resample_ess_ratio', 0.5)
        declare('occupied_threshold', 50)
        declare('min_motion_ds', 0.01)
        declare('min_motion_dtheta', 0.01)

        #Initialisation: known pose (local) or uniform over map bounds
        declare('init_mode', 'pose')  # 'pose' | 'uniform'
        declare('initial_pose_x', 0.0)
        declare('initial_pose_y', 0.0)
        declare('initial_pose_yaw', 0.0)
        declare('initial_std_x', 0.3)
        declare('initial_std_y', 0.3)
        declare('initial_std_yaw', 0.2)

        #Synthetic box map when no /map is available (Phase 2 bring-up)
        declare('use_synthetic_map', False)
        declare('synthetic_width_m', 8.0)
        declare('synthetic_height_m', 8.0)
        declare('synthetic_resolution', 0.1)
        declare('synthetic_origin_x', 0.0)
        declare('synthetic_origin_y', 0.0)

        declare('publish_particles', True)
        declare('rng_seed', -1)

        # Closed-loop mode: publish map -> odom from the PF pose so Nav2 uses it
        # Only one node may publish map -> odom, so SLAM Toolbox must be off
        declare('publish_map_to_odom', False)
        declare('odom_frame', 'odom')
        declare('map_to_odom_rate_hz', 20.0)

        def param(name):
            return self.get_parameter(name).value

        self.map_frame = str(param('map_frame'))
        self.base_frame = str(param('base_frame'))
        self.tf_timeout = Duration(seconds=float(param('tf_timeout')))
        self.num_particles = max(1, int(param('num_particles')))
        self.beam_stride = max(1, int(param('beam_stride')))
        self.sigma_s = float(param('sigma_s'))
        self.sigma_theta = float(param('sigma_theta'))
        self.sigma_z = float(param('sigma_z'))
        self.z_hit = float(param('z_hit'))
        self.z_rand = float(param('z_rand'))
        self.max_range = float(param('max_range'))
        self.resample_ess_ratio = float(param('resample_ess_ratio'))
        self.occupied_threshold = int(param('occupied_threshold'))
        self.min_motion_ds = float(param('min_motion_ds'))
        self.min_motion_dtheta = float(param('min_motion_dtheta'))
        self.init_mode = str(param('init_mode')).lower()
        self.initial_pose = (
            float(param('initial_pose_x')),
            float(param('initial_pose_y')),
            float(param('initial_pose_yaw')),
        )
        self.initial_std = (
            float(param('initial_std_x')),
            float(param('initial_std_y')),
            float(param('initial_std_yaw')),
        )
        self.use_synthetic_map = bool(param('use_synthetic_map'))
        self.publish_particles = bool(param('publish_particles'))
        self.publish_map_to_odom = bool(param('publish_map_to_odom'))
        self.odom_frame = str(param('odom_frame'))
        seed = int(param('rng_seed'))
        self.rng = np.random.default_rng(None if seed < 0 else seed)

        self.field = None
        self.filter = None
        self.last_odom_pose = None
        self.pending_ds = 0.0
        self.pending_dtheta = 0.0
        self.map_stamp = None

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, str(param('pose_topic')), 10)
        self.particle_pub = self.create_publisher(
            PoseArray, str(param('particle_topic')), 10)

        self.create_subscription(
            Odometry, str(param('odom_topic')), self.odom_callback,
            qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, str(param('scan_topic')), self.scan_callback,
            qos_profile_sensor_data)
        self.create_subscription(
            OccupancyGrid, str(param('map_topic')), self.map_callback, map_qos)

        # Latest map -> odom as (x, y, yaw); republished by a timer for Nav2
        self.map_to_odom_pose = None
        if self.publish_map_to_odom:
            rate = max(1.0, float(param('map_to_odom_rate_hz')))
            self.tf_broadcaster = TransformBroadcaster(self)
            self.map_to_odom_group = MutuallyExclusiveCallbackGroup()
            self.create_timer(
                1.0 / rate, self._publish_map_to_odom,
                callback_group=self.map_to_odom_group)
            self.get_logger().info(
                f'Publishing {self.map_frame} -> {self.odom_frame} from the '
                'particle filter; SLAM Toolbox must not publish it')

        if self.use_synthetic_map:
            self._init_synthetic_map(
                width_m=float(param('synthetic_width_m')),
                height_m=float(param('synthetic_height_m')),
                resolution=float(param('synthetic_resolution')),
                origin_x=float(param('synthetic_origin_x')),
                origin_y=float(param('synthetic_origin_y')),
            )
            self.get_logger().info(
                'Using synthetic box map '
                f'({param("synthetic_width_m")}x{param("synthetic_height_m")} m)')
        else:
            self.get_logger().info('Waiting for OccupancyGrid on map topic')

    def _init_synthetic_map(self, width_m, height_m, resolution, origin_x, origin_y):
        grid = make_box_occupancy(width_m, height_m, resolution)
        field = LikelihoodField(
            grid, resolution, origin_x=origin_x, origin_y=origin_y,
            occupied_threshold=self.occupied_threshold)
        self._set_field(field)

    def _set_field(self, field):
        self.field = field
        poses, weights = self._initial_particles(field)
        self.filter = ParticleFilter(
            poses, weights, field,
            sigma_s=self.sigma_s,
            sigma_theta=self.sigma_theta,
            sigma_z=self.sigma_z,
            z_hit=self.z_hit,
            z_rand=self.z_rand,
            max_range=self.max_range,
            beam_stride=self.beam_stride,
            resample_ess_ratio=self.resample_ess_ratio,
            rng=self.rng,
        )
        self.last_odom_pose = None
        self.pending_ds = 0.0
        self.pending_dtheta = 0.0
        self.get_logger().info(
            f'Particle filter ready with {self.filter.n} particles')

    def _initial_particles(self, field):
        if self.init_mode == 'uniform':
            x_range = (
                field.origin_x,
                field.origin_x + field.width * field.resolution,
            )
            y_range = (
                field.origin_y,
                field.origin_y + field.height * field.resolution,
            )
            return create_uniform_particles(
                self.num_particles, x_range, y_range, rng=self.rng)

        return create_particles(
            self.num_particles,
            x=self.initial_pose[0],
            y=self.initial_pose[1],
            theta=self.initial_pose[2],
            std=self.initial_std,
            rng=self.rng,
        )

    def map_callback(self, msg):
        if self.use_synthetic_map:
            return
        try:
            field = likelihood_field_from_grid_msg(
                msg, occupied_threshold=self.occupied_threshold)
        except ValueError as exc:
            self.get_logger().warn(f'Ignoring invalid map: {exc}')
            return

        #Rebuild filter when map geometry changes (size / resolution / origin)
        changed = (
            self.field is None
            or self.field.width != field.width
            or self.field.height != field.height
            or abs(self.field.resolution - field.resolution) > 1e-9
            or abs(self.field.origin_x - field.origin_x) > 1e-9
            or abs(self.field.origin_y - field.origin_y) > 1e-9
        )
        if changed:
            self._set_field(field)
        else:
            #Same footprint: refresh distances only, keep particle cloud
            self.field = field
            if self.filter is not None:
                self.filter.field = field
        self.map_stamp = msg.header.stamp

    def odom_callback(self, msg):
        if self.filter is None:
            return

        pose = pose_from_odometry_msg(msg)
        if self.last_odom_pose is None:
            self.last_odom_pose = pose
            return

        ds, dtheta = odometry_delta(self.last_odom_pose, pose)
        self.last_odom_pose = pose
        self.pending_ds, self.pending_dtheta = accumulate_odometry(
            self.pending_ds, self.pending_dtheta, ds, dtheta)

        if not motion_above_threshold(
                self.pending_ds, self.pending_dtheta,
                self.min_motion_ds, self.min_motion_dtheta):
            return

        self.filter.predict(self.pending_ds, self.pending_dtheta)
        self.pending_ds = 0.0
        self.pending_dtheta = 0.0

    def _lookup_sensor_in_base(self, scan):
        frame_id = scan.header.frame_id.lstrip('/')
        if not frame_id:
            self.get_logger().warn(
                'Ignoring LaserScan without a frame_id', throttle_duration_sec=5.0)
            return None
        base_frame = self.base_frame.lstrip('/')
        if frame_id == base_frame:
            return 0.0, 0.0, 0.0

        stamp = Time.from_msg(scan.header.stamp)
        try:
            transform = self.tf_buffer.lookup_transform(
                base_frame,
                frame_id,
                stamp,
                timeout=self.tf_timeout,
            )
        except TransformException as exc:
            self.get_logger().warn(
                f'No TF {base_frame} <- {frame_id} at scan time: {exc}',
                throttle_duration_sec=5.0,
            )
            return None
        return planar_pose_from_transform(transform)

    def scan_callback(self, msg):
        if self.filter is None:
            return

        sensor_pose = self._lookup_sensor_in_base(msg)
        if sensor_pose is None:
            return
        sensor_x, sensor_y, sensor_yaw = sensor_pose

        ranges, angles = scan_to_ranges_angles(msg, max_range=self.max_range)
        self.filter.update(
            ranges, angles,
            sensor_x=sensor_x, sensor_y=sensor_y, sensor_yaw=sensor_yaw)
        mean, cov = self.filter.estimate()
        stamp = msg.header.stamp
        self._publish_pose(mean, cov, stamp)
        if self.publish_map_to_odom:
            self._update_map_to_odom(mean, stamp)
        if self.publish_particles:
            self._publish_particles(stamp)

    def _update_map_to_odom(self, mean, stamp):
        # map -> odom = (PF pose of base_link in map) * inverse(base_link in odom)
        # Both poses are taken at the scan time so they describe the same instant
        base_frame = self.base_frame.lstrip('/')
        odom_frame = self.odom_frame.lstrip('/')
        try:
            transform = self.tf_buffer.lookup_transform(
                odom_frame, base_frame, Time.from_msg(stamp),
                timeout=self.tf_timeout)
        except TransformException as exc:
            self.get_logger().warn(
                f'No TF {odom_frame} <- {base_frame} at scan time: {exc}',
                throttle_duration_sec=5.0)
            return
        odom_base = planar_pose_from_transform(transform)
        self.map_to_odom_pose = map_to_odom(
            (float(mean[0]), float(mean[1]), float(mean[2])), odom_base)

    def _publish_map_to_odom(self):
        # Timer: keep the transform flowing between PF updates so Nav2 never starves
        if self.map_to_odom_pose is None:
            return
        x, y, yaw = self.map_to_odom_pose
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
        self.tf_broadcaster.sendTransform(out)

    def _publish_pose(self, mean, cov, stamp):
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        msg.pose.pose.position.x = float(mean[0])
        msg.pose.pose.position.y = float(mean[1])
        msg.pose.pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_yaw(mean[2])
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        #Row-major 6x6; fill planar x, y, yaw block
        covariance = [0.0] * 36
        covariance[0] = float(cov[0, 0])
        covariance[1] = float(cov[0, 1])
        covariance[5] = float(cov[0, 2])
        covariance[6] = float(cov[1, 0])
        covariance[7] = float(cov[1, 1])
        covariance[11] = float(cov[1, 2])
        covariance[30] = float(cov[2, 0])
        covariance[31] = float(cov[2, 1])
        covariance[35] = float(cov[2, 2])
        msg.pose.covariance = covariance
        self.pose_pub.publish(msg)

    def _publish_particles(self, stamp):
        msg = PoseArray()
        msg.header.stamp = stamp
        msg.header.frame_id = self.map_frame
        for x, y, yaw in self.filter.poses:
            pose = Pose()
            pose.position.x = float(x)
            pose.position.y = float(y)
            qx, qy, qz, qw = quaternion_from_yaw(yaw)
            pose.orientation.x = qx
            pose.orientation.y = qy
            pose.orientation.z = qz
            pose.orientation.w = qw
            msg.poses.append(pose)
        self.particle_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ParticleFilterNode()
    # TF subscriptions have their own callback group. Keep filter callbacks
    # serial while TF can still arrive during a scan's bounded lookup.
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
