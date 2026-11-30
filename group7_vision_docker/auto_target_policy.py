"""ZH: 单目标自动确认的纯逻辑，不依赖 ROS。
EN: ROS-independent confirmation policy for a single stationary target.
"""

from dataclasses import dataclass
import math
from statistics import median


def select_candidate(frame, minimum_score=0.6):
    """ZH: 仅接受一个有有效深度的已确认轨迹。
    EN: Accept exactly one confirmed track with valid optical depth.
    """
    session = frame.get("session_id")
    if not isinstance(session, str) or not session:
        return None, "invalid_session"
    tracks = frame.get("tracks")
    if not isinstance(tracks, list):
        return None, "invalid_tracks"
    valid = []
    for track in tracks:
        if not isinstance(track, dict) or track.get("confirmed") is not True:
            continue
        if type(track.get("track_id")) is not int:
            continue
        try:
            score = float(track.get("score"))
            xyz = tuple(float(value) for value in track["optical_xyz_m"])
        except (TypeError, ValueError, KeyError):
            continue
        if (not math.isfinite(score) or score < minimum_score or score > 1.0
                or len(xyz) != 3 or not all(map(math.isfinite, xyz)) or xyz[2] <= 0):
            continue
        valid.append({"key": (session, track["track_id"]), "xyz": xyz, "score": score})
    if len(valid) != 1:
        return None, "ambiguous_candidates" if len(valid) > 1 else "no_valid_candidate"
    return valid[0], "candidate"


def observation_is_fresh(stamp_ns, now_ns, maximum_age_s=1.0, future_tolerance_s=0.1):
    """ZH: 使用 ROS 时间检查观测年龄，避免慢仿真与真实时间混用。
    EN: Validate observation age in ROS time rather than mixing slow simulation with wall time.
    """
    return (type(stamp_ns) is int and stamp_ns > 0 and now_ns > 0
            and -future_tolerance_s <= (now_ns - stamp_ns) / 1e9 <= maximum_age_s)


@dataclass(frozen=True)
class ConfirmedTarget:
    key: tuple
    stamp_ns: int
    xyz: tuple
    observations: int


class ConfirmationGate:
    def __init__(self, minimum_frames=5, minimum_span_s=0.5,
                 maximum_gap_s=1.0, maximum_shift_m=0.35):
        if (type(minimum_frames) is not int or minimum_frames < 2
                or not all(math.isfinite(float(value)) for value in
                           (minimum_span_s, maximum_gap_s, maximum_shift_m))
                or minimum_span_s < 0 or maximum_gap_s <= 0 or maximum_shift_m <= 0):
            raise ValueError("Invalid confirmation parameters")
        self.minimum_frames = minimum_frames
        self.minimum_span_s = minimum_span_s
        self.maximum_gap_s = maximum_gap_s
        self.maximum_shift_m = maximum_shift_m
        self.target = None
        self.reset()

    def reset(self):
        """ZH: 清空未完成的候选窗口；已确认的静止目标记录保持不变。
        EN: Clear an incomplete candidate window; retain an already confirmed stationary record.
        """
        self.key = None
        self.samples = []

    def observe(self, key, stamp_ns, xyz):
        """ZH: 不同时间戳才计为新帧，使用 map 平面位置验证稳定性。
        EN: Count distinct timestamps and validate stability in the map plane.
        """
        if self.target is not None:
            return self.target
        xyz = tuple(float(value) for value in xyz)
        if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
            self.reset()
            return None
        if self.samples and stamp_ns <= self.samples[-1][0]:
            return None
        restart = self.key != key
        if self.samples:
            first = self.samples[0][1]
            restart |= (stamp_ns - self.samples[-1][0]) / 1e9 > self.maximum_gap_s
            restart |= math.hypot(xyz[0] - first[0], xyz[1] - first[1]) > self.maximum_shift_m
        if restart:
            self.reset()
            self.key = key
        self.samples.append((stamp_ns, xyz))
        span = (stamp_ns - self.samples[0][0]) / 1e9
        if len(self.samples) >= self.minimum_frames and span >= self.minimum_span_s:
            # ZH: 对静止目标的有效 map 位置取中位数，以窗口末帧标记确认时间。
            # EN: Median-filter valid map positions for the stationary target, timestamped at window end.
            position = tuple(median(sample[1][axis] for sample in self.samples) for axis in range(3))
            self.target = ConfirmedTarget(key, stamp_ns, position, len(self.samples))
        return self.target
