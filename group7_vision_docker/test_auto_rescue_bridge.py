"""ZH: 使用 ROS 测试替身检查交接节点的数据流；不验证真实 DDS/TF 运行环境。
EN: Check bridge data flow with ROS test doubles, not a live DDS/TF environment.
"""

from collections import OrderedDict
import copy
import importlib
import json
import sys
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

from auto_target_policy import ConfirmationGate


class Point:
    def __init__(self):
        self.header = SimpleNamespace(frame_id="", stamp=SimpleNamespace(sec=0, nanosec=0))
        self.point = SimpleNamespace(x=0.0, y=0.0, z=0.0)


class TransformError(Exception):
    pass


def module(name, **attributes):
    result = ModuleType(name)
    result.__dict__.update(attributes)
    return result


def transform_point(point, transform):
    # ZH: 已知的 90 度平面旋转和位移，仅用于检查节点是否调用转换。
    # EN: Known 90-degree rotation/translation used to check that conversion is invoked.
    result = Point()
    result.point.x = 10.0 - point.point.y
    result.point.y = 20.0 + point.point.x
    result.point.z = point.point.z
    return result


stubs = {
    "geometry_msgs": module("geometry_msgs"),
    "geometry_msgs.msg": module("geometry_msgs.msg", PointStamped=Point),
    "rclpy": module("rclpy"),
    "rclpy.node": module("rclpy.node", Node=object),
    "rclpy.time": module("rclpy.time", Time=SimpleNamespace(
        from_msg=lambda stamp: (stamp.sec, stamp.nanosec))),
    "std_msgs": module("std_msgs"),
    "std_msgs.msg": module("std_msgs.msg", String=SimpleNamespace),
    "tf2_geometry_msgs": module("tf2_geometry_msgs", do_transform_point=transform_point),
    "tf2_ros": module("tf2_ros", Buffer=object, TransformListener=object,
                      TransformException=TransformError),
}
with patch.dict(sys.modules, stubs):
    bridge = importlib.import_module("auto_rescue_target")


class Publisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(copy.deepcopy(message))


def make_node(send_to_mission):
    node = bridge.AutoRescueTarget.__new__(bridge.AutoRescueTarget)
    node.map_frame = "map"
    node.minimum_score = 0.6
    node.maximum_age = 1.0
    node.gate = ConfirmationGate()
    node.pending = OrderedDict()
    node.last_input_stamp = node.last_processed_stamp = -1
    node.latched = None
    node.last_publish_ns = None
    node.map_pub = Publisher()
    node.mission_pub = Publisher() if send_to_mission else None
    node.clock = SimpleNamespace(value=0)
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=node.clock.value))
    node.status = lambda *args, **kwargs: None
    node.lookups = []
    node.fail_tf = False

    def lookup(target, source, stamp):
        node.lookups.append((target, source, stamp))
        if node.fail_tf:
            raise TransformError()
        return object()

    node.tf_buffer = SimpleNamespace(lookup_transform=lookup)
    return node


def deliver(node, stamp):
    node.clock.value = stamp + 100_000_000
    node.receive(SimpleNamespace(data=json.dumps({
        "event": "frame", "stamp_ns": stamp, "image_frame_id": "camera_optical",
        "session_id": "session", "state": "IDLE", "selected_id": None, "target": None,
        "tracks": [{"track_id": 29, "confirmed": True, "score": 0.89,
                    "optical_xyz_m": [1.0, 0.0, 0.9]}],
    })))


class BridgeTests(unittest.TestCase):
    def test_automatic_map_output_and_handoff_without_manual_selection(self):
        node = make_node(True)
        for index in range(5):
            deliver(node, 1_000_000_000 + index * 200_000_000)
        self.assertEqual(len(node.map_pub.messages), 1)
        self.assertEqual(len(node.mission_pub.messages), 1)
        result = node.map_pub.messages[0]
        self.assertEqual(result.header.frame_id, "map")
        self.assertEqual((result.point.x, result.point.y, result.point.z), (10, 21, 0.9))
        self.assertEqual(node.lookups[-1], ("map", "camera_optical", (1, 800_000_000)))
        node.clock.value += 9_000_000_000
        node.publish_record()
        repeated = node.mission_pub.messages[-1]
        self.assertEqual((repeated.header.stamp.sec, repeated.header.stamp.nanosec),
                         (1, 800_000_000))

    def test_position_only_mode_has_no_mission_publisher(self):
        node = make_node(False)
        for index in range(5):
            deliver(node, 1_000_000_000 + index * 200_000_000)
        self.assertEqual(len(node.map_pub.messages), 1)
        self.assertIsNone(node.mission_pub)

    def test_missing_tf_is_retried_and_not_counted_twice(self):
        node = make_node(False)
        node.fail_tf = True
        deliver(node, 1_000_000_000)
        self.assertEqual(len(node.pending), 1)
        self.assertEqual(len(node.gate.samples), 0)
        node.fail_tf = False
        node.process_pending()
        node.process_pending()
        self.assertEqual(len(node.gate.samples), 1)
        self.assertEqual(len(node.pending), 0)


if __name__ == "__main__":
    unittest.main()
