"""Replay recorded Phase 6 control messages and check the stop sequence."""
import argparse
import json
import math
from pathlib import Path

from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rosidl_runtime_py.utilities import get_message

from prepare_follow_sim import ANGULAR_LIMIT, LINEAR_LIMIT


def replay(path):
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(path), storage_id='mcap'), ConverterOptions('', ''))
    messages = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    active_status = False
    stop_stamp = None
    stop_reason = None
    moving_commands = 0
    stopped_commands = 0
    target_updates = set()
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        if topic not in ('/phase6/sim_cmd_vel', '/phase6/status', '/goal_update'):
            continue
        msg = deserialize_message(data, messages[topic])
        if topic == '/goal_update':
            target_updates.add((msg.header.stamp.sec, msg.header.stamp.nanosec))
        elif topic == '/phase6/status':
            state = json.loads(msg.data)
            if state['armed']:
                active_status = True
            elif active_status and stop_stamp is None:
                stop_stamp, stop_reason = stamp, state['reason']
        else:
            assert all(math.isfinite(v) for v in (msg.linear.x, msg.angular.z))
            assert 0 <= msg.linear.x <= LINEAR_LIMIT + 1e-8
            assert abs(msg.angular.z) <= ANGULAR_LIMIT + 1e-8
            moving = abs(msg.linear.x) > .001 or abs(msg.angular.z) > .001
            if stop_stamp is None:
                moving_commands += moving
            elif stamp > stop_stamp + 50_000_000:
                assert not moving, 'Motion was published after target-loss stop'
                stopped_commands += 1
    assert stop_reason in ('target_lost', 'target_timeout')
    assert moving_commands >= 5 and stopped_commands >= 5 and len(target_updates) >= 3
    return {'pass': True, 'stop_reason': stop_reason, 'moving_commands': moving_commands,
            'zero_commands_after_stop': stopped_commands, 'distinct_target_updates': len(target_updates)}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', type=Path)
    args = parser.parse_args()
    result = json.dumps(replay(args.bag), indent=2) + '\n'
    (args.bag.parent / 'replay_report.json').write_text(result, encoding='utf-8')
    print(result, end='')
