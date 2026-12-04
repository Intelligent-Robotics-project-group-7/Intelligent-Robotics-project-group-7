"""ZH: 不依赖 ROS 的路径、参数和就绪判定。 EN: ROS-independent paths, options and readiness policy."""

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise ValueError(f'Expected a positive finite value: {value}')
    return number


def boolean(value):
    if str(value).lower() not in ('true', 'false'):
        raise ValueError(f'Expected true or false: {value}')
    return str(value).lower() == 'true'


def workspace_path(value):
    if not value:
        raise ValueError('Source group7_env.sh or supply workspace:=/absolute/project/path')
    root = Path(value).expanduser().resolve()
    if not (root / 'src').is_dir() or not (root / 'cyclonedds_group7.xml').is_file():
        raise ValueError(f'Expected the project root containing src/ and cyclonedds_group7.xml: {root}')
    return root


def world_path(root, supplied=''):
    path = Path(supplied).expanduser() if supplied else root / 'src/turtlebot4_scene/group7_test.sdf'
    path = path.resolve()
    element = ET.parse(path).getroot().find('world')
    if element is None or not element.get('name'):
        raise ValueError(f'Expected an SDF with a named world: {path}')
    return path, element.get('name')


@dataclass
class Sample:
    stamp_ns: int
    received_wall: float


class Readiness:
    """ZH: 依据新数据判定就绪，不以发布者数量替代传感器消息。
    EN: Require fresh data rather than treating publisher counts as sensor readiness.
    """
    def __init__(self):
        self.clock_ns = None
        self.clock_advances = 0
        self.clock_wall = None
        self.samples = {}
        self.has_map = False
        self.nav_active = set()
        self.pose_available = False
        self.auto_target_connected = False
        self.navigation_action_ready = False

    def clock(self, stamp_ns, wall):
        if self.clock_ns is not None and stamp_ns < self.clock_ns:
            self.samples.clear()
            self.has_map = False
            self.clock_advances = 0
        if self.clock_ns is None or stamp_ns > self.clock_ns:
            self.clock_advances += 1
            self.clock_wall = wall
        self.clock_ns = stamp_ns

    def record(self, name, stamp_ns, wall):
        self.samples[name] = Sample(stamp_ns, wall)

    def fresh(self, name, wall):
        sample = self.samples.get(name)
        return (sample is not None and self.clock_ns is not None and
                0 <= self.clock_ns - sample.stamp_ns <= 3_000_000_000 and
                0 <= wall - sample.received_wall <= 15.0)

    def missing(self, mode, wall, require_vision=True):
        result = []
        if (self.clock_advances < 2 or self.clock_wall is None or wall - self.clock_wall > 15.):
            result.append('advancing /clock')
        for name in ('odom', 'scan'):
            if not self.fresh(name, wall):
                result.append('/' + name)
        if mode == 'mission':
            if not self.has_map:
                result.append('/map with known free cells')
            if not self.pose_available:
                result.append('TF map -> base_link')
            if not self.navigation_action_ready:
                result.append('/navigate_to_pose action')
            for name in ('controller_server', 'planner_server', 'bt_navigator'):
                if name not in self.nav_active:
                    result.append(name + ' active')
            if require_vision:
                for name in ('rgb', 'depth', 'camera_info', 'tracks'):
                    if not self.fresh(name, wall):
                        result.append('vision ' + name)
                if not self.auto_target_connected:
                    result.append('auto_rescue_target handoff')
        return result


def fallback_needed(state, wall, since, scan_publishers, gz_has_lidar, grace=20.):
    """ZH: 仅在底盘已就绪、宽限期已过且没有 ROS 雷达发布者时补桥。
    EN: Add a bridge only after base readiness/grace and with no ROS scan publisher.
    """
    return (since is not None and wall - since >= grace and scan_publishers == 0 and
            gz_has_lidar and state.fresh('odom', wall) and state.clock_advances >= 2)
