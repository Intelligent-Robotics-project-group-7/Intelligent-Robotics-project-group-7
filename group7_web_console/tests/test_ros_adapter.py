"""ZH: 用测试替身核对项目消息到网页状态的交接，不验证实际 DDS。
EN: Verify project-message handoff with test doubles, not a real DDS network.
"""
import json
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch
from types import SimpleNamespace as NS

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from core import MonitorState
from ros_bridge import RosBridge


def module(name, **attributes):
    """ZH: 构造最小模块替身。 EN: Construct a minimal module double."""
    value = types.ModuleType(name)
    value.__dict__.update(attributes)
    return value


class Node:
    def __init__(self, *args, **kwargs):
        self.subscriptions = {}

    def create_subscription(self, msg_type, topic, callback, qos):
        self.subscriptions[topic] = (callback, qos)
        return NS()

    def create_timer(self, period, callback, **kwargs):
        self.timer = callback
        return NS()

    def get_clock(self):
        return NS(now=lambda: NS(nanoseconds=12_000_000_000))

    def destroy_node(self):
        pass


class QoS:
    def __init__(self, **kwargs):
        self.__dict__.update(kwargs)


class Buffer:
    def __init__(self, **kwargs):
        pass

    def lookup_transform(self, target, source, stamp):
        return NS(transform=NS(translation=NS(x=1., y=2., z=0.),
                               rotation=NS(x=0., y=0., z=0., w=1.)),
                  header=NS(stamp=NS(sec=12, nanosec=0)))


class AdapterTests(unittest.TestCase):
    def setUp(self):
        modules = {
            'rclpy': module('rclpy', init=lambda **kw: None, ok=lambda: True),
            'rclpy.node': module('rclpy.node', Node=Node),
            'rclpy.parameter': module('rclpy.parameter', Parameter=lambda *a, **kw: NS()),
            'rclpy.clock': module('rclpy.clock', Clock=lambda **kw: NS(), ClockType=NS(STEADY_TIME='steady')),
            'rclpy.qos': module('rclpy.qos', QoSProfile=QoS, DurabilityPolicy=NS(TRANSIENT_LOCAL='latched'),
                                ReliabilityPolicy=NS(RELIABLE='reliable'), qos_profile_sensor_data='sensor'),
            'rclpy.time': module('rclpy.time', Time=lambda: NS()),
            'tf2_ros': module('tf2_ros', Buffer=Buffer, TransformListener=lambda *a: NS(), TransformException=LookupError),
            'nav_msgs.msg': module('nav_msgs.msg', OccupancyGrid=object, Odometry=object, Path=object),
            'geometry_msgs.msg': module('geometry_msgs.msg', PointStamped=object),
            'std_msgs.msg': module('std_msgs.msg', String=object),
        }
        self.state = MonitorState()
        self.args = NS(use_sim_time=True, map_durability='transient_local', map_topic='/map',
                       target_topic='/rescue_target', alert_topic='/meg_navigation/alert',
                       status_topic='/meg_navigation/status', odom_topic='/odom', path_topic='/plan')
        with patch.dict(sys.modules, modules), patch('threading.Thread.start'):
            self.bridge = RosBridge(self.state, self.args)

    def emit(self, topic, msg):
        self.bridge.node.subscriptions[topic][0](msg)

    def test_interfaces_qos_and_tf(self):
        self.assertEqual(set(self.bridge.node.subscriptions), {'/map','/rescue_target','/meg_navigation/alert','/meg_navigation/status','/odom','/plan'})
        for topic in ('/map', '/meg_navigation/alert'):
            self.assertEqual(self.bridge.node.subscriptions[topic][1].durability, 'latched')
        self.bridge.node.timer()
        snap = self.state.snapshot()
        self.assertEqual((snap['robot']['x'], snap['robot']['y']), (1., 2.))
        self.assertTrue(snap['robot']['available'])

    def test_late_alert_recovers_target_and_acknowledgements(self):
        alert = {'schema_version': 1, 'mission_id': 'test', 'state': 'TARGET_HOLD', 'detail': 'Waiting',
                 'stop_confirmed': True, 'recording_acknowledged': False,
                 'target': {'frame_id': 'map', 'stamp_ns': 10_200_000_000, 'x': 7.65, 'y': 6.08, 'z': .91}}
        self.emit('/meg_navigation/alert', NS(data=json.dumps(alert)))
        snap = self.state.snapshot()
        self.assertEqual(snap['mission']['state'], 'TARGET_HOLD')
        self.assertEqual(snap['target']['stamp'], {'sec':10, 'nanosec':200_000_000})
        self.assertEqual(snap['target']['x'], 7.65)
        self.assertTrue(snap['alert']['stop_confirmed'])

    def test_map_rotation_and_frame_rejection(self):
        msg = NS(header=NS(frame_id='map', stamp=NS(sec=10, nanosec=0)),
                 info=NS(width=2, height=1, resolution=.05,
                         origin=NS(position=NS(x=3., y=4.), orientation=NS(x=0., y=0., z=1., w=1.))), data=[0,100])
        self.emit('/map', msg)
        self.assertAlmostEqual(self.state.map['origin']['yaw'], 1.5707963267948966)
        revision = self.state.revision
        msg.header.frame_id = 'odom'
        self.emit('/map', msg)
        self.assertEqual(self.state.revision, revision)

    def test_nonfinite_or_bad_alert_does_not_break_json_api(self):
        for value in ('[]', '{"schema_version":1,"bad":NaN}', 'invalid'):
            self.emit('/meg_navigation/alert', NS(data=value))
        json.dumps(self.state.snapshot(), allow_nan=False)
        self.assertIsNone(self.state.alert)


if __name__ == '__main__':
    unittest.main()
