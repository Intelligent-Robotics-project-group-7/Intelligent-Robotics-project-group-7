# Odometry-only baseline pose: place odometry on a known start pose (no rclpy)

from __future__ import annotations

import math

from localisation_mapping.pf_core import wrap_angle


def odom_to_start_frame(start, odom_origin, odom):
    # start, odom_origin and odom are (x, y, yaw) tuples
    # odom_origin is the odometry pose when tracking began; start is where that is in the map
    # Returns the odometry pose expressed in the map frame as (x, y, yaw)
    x0, y0, th0 = (float(v) for v in odom_origin)
    x, y, th = (float(v) for v in odom)
    sx, sy, sth = (float(v) for v in start)

    # Motion since the origin, expressed in the origin's own frame
    dx = x - x0
    dy = y - y0
    c0 = math.cos(th0)
    s0 = math.sin(th0)
    rel_x = c0 * dx + s0 * dy
    rel_y = -s0 * dx + c0 * dy
    rel_yaw = wrap_angle(th - th0)

    # Place that motion on the start pose
    cs = math.cos(sth)
    ss = math.sin(sth)
    map_x = sx + cs * rel_x - ss * rel_y
    map_y = sy + ss * rel_x + cs * rel_y
    map_yaw = wrap_angle(sth + rel_yaw)
    return map_x, map_y, map_yaw


def map_to_odom(map_base, odom_base):
    # map_base: base_link pose in the map frame, odom_base: base_link pose in the odom frame
    # Returns the odom frame's pose in the map frame as (x, y, yaw), which is the
    # map -> odom transform that makes the robot appear at map_base in the map
    mx, my, mth = (float(v) for v in map_base)
    ox, oy, oth = (float(v) for v in odom_base)

    yaw = float(wrap_angle(mth - oth))
    c = math.cos(yaw)
    s = math.sin(yaw)
    x = mx - (c * ox - s * oy)
    y = my - (s * ox + c * oy)
    return x, y, yaw
