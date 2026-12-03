"""ZH: 与 ROS 无关的地图编码和线程安全快照。
EN: ROS-independent map encoding and thread-safe snapshots.
"""
from collections import deque
import copy
import math
import struct
import threading
import time
import uuid
import zlib


def finite(*values):
    """ZH: 拒绝 NaN 和无穷值。 EN: Reject NaN and infinities."""
    return all(isinstance(v, (int, float)) and math.isfinite(v) for v in values)


def yaw_of(q):
    """ZH: 归一化四元数后提取偏航角。 EN: Normalize a quaternion before extracting yaw."""
    values = (q.x, q.y, q.z, q.w)
    if not finite(*values):
        raise ValueError('Non-finite quaternion')
    length = math.sqrt(sum(v * v for v in values))
    if length < 1e-12:
        raise ValueError('Zero quaternion')
    x, y, z, w = (v / length for v in values)
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def stamp_of(stamp):
    """ZH: 保留 ROS 测量时间。 EN: Preserve the ROS measurement time."""
    return {'sec': int(stamp.sec), 'nanosec': int(stamp.nanosec)}


def png_grid(width, height, data):
    """ZH: 将栅格转为 PNG；翻转行，让北方朝上，不依赖 Pillow。
    EN: Encode a north-up PNG by flipping grid rows, without Pillow.
    """
    if width < 1 or height < 1 or width * height > 4_000_000 or len(data) != width * height:
        raise ValueError('Invalid map dimensions (maximum 4,000,000 cells)')
    palette = bytes([130] + [round(244 - i * 213 / 100) for i in range(101)])
    rows = []
    for y in range(height - 1, -1, -1):
        row = data[y * width:(y + 1) * width]
        if any(v < -1 or v > 100 for v in row):
            raise ValueError('Occupancy outside [-1, 100]')
        rows.append(b'\0' + bytes(palette[v + 1] for v in row))

    def chunk(kind, payload):
        return struct.pack('!I', len(payload)) + kind + payload + struct.pack('!I', zlib.crc32(kind + payload))
    return (b'\x89PNG\r\n\x1a\n' +
            chunk(b'IHDR', struct.pack('!IIBBBBB', width, height, 8, 0, 0, 0, 0)) +
            chunk(b'IDAT', zlib.compress(b''.join(rows), 3)) + chunk(b'IEND', b''))


class MonitorState:
    """ZH: HTTP 线程只读副本；ROS 回调更新状态。
    EN: HTTP threads read copies while ROS callbacks update state.
    """
    def __init__(self, frame='map', base='base_link', mode='ros', topics=None):
        self.lock = threading.RLock()
        self.frame, self.base, self.mode = frame, base, mode
        self.topics = topics or {}
        self.started = time.monotonic()
        self.clock = None
        self.clock_advanced = None
        self.map = self.robot = self.target = self.odom = self.path = None
        self.alert = None
        self.mission = {'state': 'UNKNOWN', 'detail': ''}
        self.events = deque(maxlen=40)
        self.image = b''
        self.revision = 0
        self.session = 0
        self.instance = uuid.uuid4().hex
        self.error = None
        self.tf_error = 'Waiting for map → base_link'
        self.heartbeat = None
        self.last_pose_stamp = None

    def event(self, kind, detail):
        """ZH: 仅保留有限事件，不写入实验日志。 EN: Keep bounded events, not an experiment log."""
        with self.lock:
            if self.events and self.events[-1]['kind'] == kind and self.events[-1]['detail'] == detail:
                return
            self.events.appendleft({'kind': kind, 'detail': str(detail)[:1000], 'received_unix': time.time()})

    def tick(self, ros_s):
        """ZH: 回退的仿真时间会清空旧地图与目标。 EN: Clear old data on simulation clock rewind."""
        with self.lock:
            now = time.monotonic()
            if self.clock is not None and ros_s < self.clock - .05:
                self.map = self.robot = self.target = self.path = self.odom = self.alert = None
                self.image = b''
                self.last_pose_stamp = None
                self.mission = {'state': 'UNKNOWN', 'detail': ''}
                self.session += 1
                self.revision += 1
                self.events.clear()
                self.event('RESET', 'Simulation clock reset / 仿真时钟重置')
            if self.clock is None or ros_s != self.clock:
                self.clock_advanced = now
            self.clock = ros_s
            self.heartbeat = now

    def update_map(self, metadata, image):
        """ZH: 图像和元数据原子更新。 EN: Replace image and metadata atomically."""
        with self.lock:
            self.revision += 1
            self.map = dict(metadata, revision=self.revision, received=time.monotonic())
            self.image = image

    def update_robot(self, pose):
        """ZH: 重复查询同一旧 TF 不刷新其接收时间。
        EN: Re-querying the same old TF does not refresh its reception time.
        """
        with self.lock:
            key = (pose['stamp']['sec'], pose['stamp']['nanosec'])
            received = self.robot['received'] if self.robot and key == self.last_pose_stamp else time.monotonic()
            self.robot = dict(pose, received=received)
            self.last_pose_stamp = key
            self.tf_error = None

    def set_target(self, target, source):
        """ZH: 目标必须属于当前显示坐标系；保留确认时间而非重发时间。
        EN: Targets must match the display frame; preserve confirmation, not repeat time.
        """
        if target.get('frame_id') != self.frame or not finite(target.get('x'), target.get('y'), target.get('z')):
            self.event('REJECTED', 'Target frame/coordinates invalid / 目标坐标或坐标系无效')
            return False
        with self.lock:
            key = (target.get('stamp'), target['x'], target['y'], target['z'])
            previous = None if self.target is None else (self.target.get('stamp'), self.target['x'], self.target['y'], self.target['z'])
            self.target = dict(target, source=source, received=time.monotonic())
            if key != previous:
                self.event('TARGET', f"{self.frame}: ({target['x']:.3f}, {target['y']:.3f}, {target['z']:.3f}) m")
        return True

    def snapshot(self):
        """ZH: 年龄均注明真实秒或 ROS 秒。 EN: Distinguish wall-time and ROS-time ages."""
        with self.lock:
            now = time.monotonic()
            def timed(value):
                if value is None:
                    return None
                result = copy.deepcopy(value)
                result['receipt_age_wall_s'] = round(max(0, now - result.pop('received', now)), 3)
                stamp = result.get('stamp')
                if stamp and self.clock is not None:
                    result['measurement_age_ros_s'] = round(self.clock - stamp['sec'] - stamp['nanosec'] / 1e9, 3)
                return result
            robot = timed(self.robot)
            if robot:
                robot['available'] = (self.tf_error is None and self.error is None and
                                      -0.2 <= robot['measurement_age_ros_s'] <= 2.0)
            return {
                'schema_version': 1, 'mode': self.mode, 'session': self.session, 'instance': self.instance,
                'frame_id': self.frame, 'base_frame': self.base, 'topics': self.topics,
                'server_unix': time.time(), 'uptime_wall_s': round(now - self.started, 1),
                'ros_time_s': self.clock,
                'clock_advancing': self.clock_advanced is not None and now - self.clock_advanced < 5,
                'ros_alive': self.heartbeat is not None and now - self.heartbeat < 3 and self.error is None,
                'error': self.error, 'tf_error': self.tf_error,
                'map': timed(self.map), 'robot': robot, 'target': timed(self.target),
                'odometry': timed(self.odom), 'path': timed(self.path),
                'mission': copy.deepcopy(self.mission), 'alert': copy.deepcopy(self.alert),
                'events': list(copy.deepcopy(self.events)),
            }
