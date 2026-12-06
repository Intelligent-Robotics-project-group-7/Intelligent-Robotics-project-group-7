"""ZH: 不依赖 ROS 的几何、匹配和试验规则。
EN: ROS-independent geometry, timestamp association and trial rules.
"""
import bisect
import hashlib
import math
from pathlib import Path


def wrap(angle):
    """ZH: 航向差环绕到主值。 EN: Wrap heading differences."""
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a, b):
    """ZH: 平面刚体变换相乘。 EN: Compose planar rigid transforms."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c*b[0] - s*b[1], a[1] + s*b[0] + c*b[1], wrap(a[2] + b[2]))


def inverse(p):
    """ZH: 平面变换求逆。 EN: Invert a planar transform."""
    c, s = math.cos(p[2]), math.sin(p[2])
    return (-c*p[0] - s*p[1], s*p[0] - c*p[1], wrap(-p[2]))


def yaw(q):
    """ZH: 从消息四元数取偏航。 EN: Extract yaw from a message quaternion."""
    return math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))


def pose2(p):
    """ZH: 读取 Pose。 EN: Read a geometry Pose."""
    return (float(p.position.x), float(p.position.y), yaw(p.orientation))


def tf_pose(t):
    """ZH: 读取 TransformStamped。 EN: Read a stamped transform."""
    return (float(t.transform.translation.x), float(t.transform.translation.y), yaw(t.transform.rotation))


def seconds(stamp):
    """ZH: 保留源时间戳秒数。 EN: Convert a source timestamp to seconds."""
    return stamp.sec + stamp.nanosec*1e-9


def sha256(path):
    """ZH: 固定资产版本。 EN: Fingerprint an immutable asset."""
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def interpolate_truth(truth, t, tolerance):
    """ZH: 仅在统一容差内插值，禁止跨长缺口或外推。
    EN: Interpolate only within tolerance; never extrapolate across long gaps.
    """
    if not truth:
        return None
    times = [v[0] for v in truth]
    i = bisect.bisect_left(times, t)
    if i < len(truth) and abs(times[i]-t) < 1e-8:
        return tuple(truth[i][1:4]), 0.0
    if i == 0 or i == len(truth):
        return None
    a, b = truth[i-1], truth[i]
    dt = max(t-a[0], b[0]-t)
    if dt > tolerance or b[0] <= a[0]:
        return None
    u = (t-a[0])/(b[0]-a[0])
    return (a[1]+u*(b[1]-a[1]), a[2]+u*(b[2]-a[2]), wrap(a[3]+u*wrap(b[3]-a[3]))), dt


def gap_statistics(samples, start, end):
    """ZH: 将边界和无输出时段纳入最长缺口。 EN: Include boundary and no-output gaps."""
    stamps = sorted(set(t for t in samples if start <= t <= end))
    bounds = [start] + stamps + [end]
    return {'sample_count': len(stamps), 'longest_gap_sim_s': max((b-a for a,b in zip(bounds,bounds[1:])), default=0.0)}


def seeded_order(block):
    """ZH: 三组轮换顺序；每个区组独立重启。 EN: Rotate arms across independently reset blocks."""
    return [('A','B','C'), ('B','C','A'), ('C','A','B')][block % 3]


def freshness(now, source, maximum, future_tolerance=0.15):
    """ZH: 过期或超前修正不可重新盖新时间戳。 EN: Reject stale or future-dated corrections."""
    return source is not None and -future_tolerance <= now-source <= maximum
