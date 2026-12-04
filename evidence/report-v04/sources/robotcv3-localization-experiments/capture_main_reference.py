"""Render the original Main actor next to the baked experiment mesh."""

import argparse
import copy
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np

from scenes import transform


def arrange(world_file, actor_file, original_asset, config):
    world = ET.parse(world_file)
    raw = copy.deepcopy(ET.parse(actor_file).getroot())
    origin = config['camera']['origin_base_m']
    robot = config['robot_spawn_world_xyz_yaw']
    source = json.loads((original_asset.parent / 'provenance.json').read_text())
    for element, side, facing_correction in ((raw, -1, source['original_facing_yaw']),
                                             (world.find(".//model[@name='stand']"), 1, 0.)):
        distance, lateral = 2.1, side * .44
        base = np.array([origin[0] + distance, origin[1] + lateral, 0.])
        x, y, z = transform(base, robot)
        yaw = robot[3] + math.atan2(-lateral, -distance) - facing_correction
        element.find('pose').text = f'{x} {y} {z} 0 0 {yaw}'
    for filename in raw.findall('.//filename'):
        filename.text = str(original_asset)
    world.find('world').append(raw)
    world.write(world_file, encoding='utf-8', xml_declaration=True)


def capture(output):
    import cv2
    from cv_bridge import CvBridge
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    rclpy.init()
    controller = Node('cv3_main_actor_reference')
    bridge = CvBridge()
    received = []

    def on_image(image):
        if image.header.stamp.sec >= 2 and not received:
            received.append(bridge.imgmsg_to_cv2(image, 'bgr8'))

    controller.create_subscription(Image, '/stereo/left/image_raw', on_image, qos_profile_sensor_data)
    try:
        end = time.monotonic() + 45
        while not received and time.monotonic() < end:
            rclpy.spin_once(controller, timeout_sec=.1)
        if not received:
            raise TimeoutError('No Lucas left image received for the actor comparison')
        frame = received[0]
        cv2.imwrite(str(output / 'main_actor_and_baked_raw.png'), frame)
        frame = cv2.copyMakeBorder(frame, 30, 0, 0, 0, cv2.BORDER_CONSTANT, value=(33, 31, 27))
        for x, label in ((67, 'Experiment: baked stand.dae'), (352, 'Main: original Gazebo actor')):
            cv2.putText(frame, label, (x, 20), cv2.FONT_HERSHEY_SIMPLEX, .49, (242, 242, 240), 1, cv2.LINE_AA)
        cv2.imwrite(str(output / 'main_actor_and_baked.jpg'), frame)
    finally:
        controller.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    subs = parser.add_subparsers(dest='command', required=True)
    world = subs.add_parser('world')
    for argument in ('world_file', 'actor_file', 'original_asset', 'config'):
        world.add_argument(argument, type=Path)
    subs.add_parser('capture').add_argument('output', type=Path)
    args = parser.parse_args()
    if args.command == 'world':
        arrange(args.world_file, args.actor_file, args.original_asset, json.loads(args.config.read_text()))
    else:
        capture(args.output)
