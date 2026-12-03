"""ZH: 明确标记的合成预览，不是 Gazebo 或实验结果。
EN: Explicitly labelled synthetic preview, not Gazebo or experimental results.
"""
import math
import threading
import time
from core import png_grid


class DemoBridge:
    """ZH: 提供离线界面预览。 EN: Supply an offline interface preview."""
    def __init__(self, state):
        self.state = state
        self.stopping = threading.Event()
        w = h = 240
        data = [-1] * (w * h)
        for y in range(15, 225):
            for x in range(15, 225):
                occupied = (x < 18 or x > 221 or y < 18 or y > 221 or
                            (72 <= x <= 76 and (y < 88 or y > 122)) or
                            (154 <= x <= 158 and (y < 64 or y > 113)) or
                            (74 < x < 155 and 163 <= y <= 166) or
                            (24 < x < 71 and 107 <= y <= 110))
                data[y*w+x] = 100 if occupied else 0
        state.update_map({'frame_id': state.frame, 'width': w, 'height': h, 'resolution': .1,
                          'origin': {'x': -12, 'y': -12, 'yaw': 0.0},
                          'stamp': {'sec': 245, 'nanosec': 0}}, png_grid(w, h, data))
        state.set_target({'frame_id': state.frame, 'x': 7.65, 'y': 6.08, 'z': .91,
                          'stamp': {'sec': 245, 'nanosec': 0}}, 'synthetic demo')
        state.mission = {'state': 'TARGET_HOLD', 'detail': 'Synthetic preview: target reported, robot held / 合成预览：目标已报告，停车等待'}
        state.alert = {'schema_version': 1, 'state': 'TARGET_HOLD', 'mission_id': 'DEMO-ONLY',
                       'stop_confirmed': True, 'recording_acknowledged': False,
                       'approach_complete': False, 'return_complete': False}
        state.event('MISSION', 'DEMO ONLY / 仅演示')
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def run(self):
        """ZH: 模拟时钟持续更新，机器人保持停车。 EN: Advance a synthetic clock while the robot holds."""
        start = time.monotonic()
        while not self.stopping.wait(.2):
            now = 250 + time.monotonic() - start
            stamp = {'sec': int(now), 'nanosec': int(now % 1 * 1e9)}
            self.state.tick(now)
            self.state.update_robot({'x': 5.1, 'y': 3.3, 'z': 0.0, 'yaw': .72,
                                     'stamp': stamp, 'frame_id': self.state.frame})
            with self.state.lock:
                self.state.odom = {'v': 0.0, 'w': 0.0, 'received': time.monotonic(), 'stamp': stamp}
                self.state.path = {'points': [[0, 0], [1, 0], [2.5, .5], [3, 1.5], [4.6, 2], [5.1, 3.3]],
                                   'stamp': stamp, 'received': time.monotonic()}

    def stop(self):
        """ZH: 结束合成时钟。 EN: Stop the synthetic clock."""
        self.stopping.set()
        self.thread.join(timeout=2)
