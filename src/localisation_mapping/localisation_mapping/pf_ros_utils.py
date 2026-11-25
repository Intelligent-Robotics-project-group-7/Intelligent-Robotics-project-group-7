#Helpers for the particle-filter ROS node (no rclpy imports)

from __future__ import annotations

import math

import numpy as np

from localisation_mapping.pf_core import LikelihoodField, wrap_angle


def yaw_from_quaternion(x, y, z, w):
    #Yaw about Z from a geometry_msgs quaternion
    siny_cosp = 2.0 * (float(w) * float(z) + float(x) * float(y))
    cosy_cosp = 1.0 - 2.0 * (float(y) * float(y) + float(z) * float(z))
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw):
    #geometry_msgs quaternion (x, y, z, w) for a planar yaw
    half = 0.5 * float(yaw)
    return (0.0, 0.0, math.sin(half), math.cos(half))


def pose_from_odometry_msg(msg):
    #Return (x, y, yaw) from nav_msgs/Odometry
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    return float(p.x), float(p.y), yaw_from_quaternion(q.x, q.y, q.z, q.w)


def odometry_delta(prev_pose, curr_pose):
    #Signed forward travel and heading change between two (x, y, yaw) poses
    x0, y0, yaw0 = prev_pose
    x1, y1, yaw1 = curr_pose
    dx = float(x1) - float(x0)
    dy = float(y1) - float(y0)
    ds = dx * math.cos(float(yaw0)) + dy * math.sin(float(yaw0))
    dtheta = float(wrap_angle(float(yaw1) - float(yaw0)))
    return ds, dtheta


def accumulate_odometry(pending_ds, pending_dtheta, ds, dtheta):
    #Add one odom step into a pending motion that may be below the threshold
    return (
        float(pending_ds) + float(ds),
        float(wrap_angle(float(pending_dtheta) + float(dtheta))),
    )


def motion_above_threshold(ds, dtheta, min_ds, min_dtheta):
    return abs(float(ds)) >= float(min_ds) or abs(float(dtheta)) >= float(min_dtheta)


def planar_pose_from_transform(transform):
    #Extract (x, y, yaw) from a geometry_msgs/TransformStamped
    t = transform.transform.translation
    q = transform.transform.rotation
    return (
        float(t.x),
        float(t.y),
        yaw_from_quaternion(q.x, q.y, q.z, q.w),
    )


def occupancy_from_grid_msg(msg, unknown_as_free=True):
    #nav_msgs/OccupancyGrid -> (2D int8 grid, resolution, origin_x, origin_y)
    width = int(msg.info.width)
    height = int(msg.info.height)
    if width <= 0 or height <= 0:
        raise ValueError('OccupancyGrid width/height must be positive')

    data = np.asarray(msg.data, dtype=np.int16).reshape((height, width))
    grid = data.astype(np.int8, copy=True)
    if unknown_as_free:
        grid[data < 0] = 0

    origin_x = float(msg.info.origin.position.x)
    origin_y = float(msg.info.origin.position.y)
    resolution = float(msg.info.resolution)
    if resolution <= 0.0:
        raise ValueError('OccupancyGrid resolution must be positive')
    return grid, resolution, origin_x, origin_y


def likelihood_field_from_grid_msg(msg, occupied_threshold=50, unknown_as_free=True):
    grid, resolution, origin_x, origin_y = occupancy_from_grid_msg(
        msg, unknown_as_free=unknown_as_free)
    return LikelihoodField(
        grid, resolution, origin_x=origin_x, origin_y=origin_y,
        occupied_threshold=occupied_threshold)


def scan_to_ranges_angles(msg, max_range=None):
    #LaserScan -> (ranges, angles) arrays; invalid returns become NaN
    #Angles remain in the scan frame; apply sensor_yaw separately in update()
    ranges = np.asarray(msg.ranges, dtype=float)
    n = ranges.size
    if n == 0:
        return ranges, np.zeros(0, dtype=float)

    angles = msg.angle_min + np.arange(n, dtype=float) * msg.angle_increment
    invalid = ~np.isfinite(ranges)
    if msg.range_min is not None:
        invalid |= ranges < float(msg.range_min)
    limit = float(msg.range_max)
    if max_range is not None:
        limit = min(limit, float(max_range))
    invalid |= ranges > limit
    ranges = ranges.copy()
    ranges[invalid] = np.nan
    return ranges, angles
