"""Build a mobile version of the repeatable single-person Gazebo scene."""
from pathlib import Path
import copy
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from prepare_person_world import ROOT, add_box, generate


OUTPUT = ROOT / 'downloads/phase6/generated'
RESOLUTION = .05
XMIN, YMIN = -2., -2.5
WIDTH, HEIGHT = 200, 100
STANDOFF_M = 1.5
LINEAR_LIMIT = .10
ANGULAR_LIMIT = .45
WALLS = [
    (-1.9, 0., .10, 5.),
    (7.9, 0., .10, 5.),
    (3., -2.4, 10., .10),
    (3., 2.4, 10., .10),
]


def prepare():
    dest = generate('person_2m', 3, dest=OUTPUT, semantic_truth=False)
    urdf = ET.parse(dest / 'robot.urdf')
    robot = urdf.getroot()
    for control in robot.findall('ros2_control'):
        robot.remove(control)
    for gazebo in robot.findall('gazebo'):
        for plugin in gazebo.findall('plugin'):
            if plugin.get('filename') == 'libgz_ros2_control-system.so':
                gazebo.remove(plugin)
        # The test floor has no drop-offs. Keep the navigation LiDAR and omit
        # the auxiliary IR/cliff rendering passes from this CPU-only fixture.
        for sensor in gazebo.findall('sensor'):
            if sensor.get('type') == 'gpu_lidar' and sensor.get('name') != 'rplidar':
                gazebo.remove(sensor)
    gazebo = ET.SubElement(robot, 'gazebo')
    drive = ET.SubElement(gazebo, 'plugin', filename='gz-sim-diff-drive-system',
                          name='gz::sim::systems::DiffDrive')
    for tag, value in {
        'left_joint': 'left_wheel_joint', 'right_joint': 'right_wheel_joint',
        'wheel_radius': .03575, 'wheel_separation': .235,
        'topic': '/phase6/gz_cmd_vel', 'odom_topic': '/phase6/gz_odom',
        'tf_topic': '/phase6/gz_odom_tf', 'frame_id': 'odom',
        'child_frame_id': 'base_link', 'odom_publish_frequency': 30,
        'min_linear_velocity': 0, 'max_linear_velocity': LINEAR_LIMIT,
        'min_angular_velocity': -ANGULAR_LIMIT, 'max_angular_velocity': ANGULAR_LIMIT,
    }.items():
        ET.SubElement(drive, tag).text = str(value)
    # Publish independent model pose for the motion validation probe.
    pose = ET.SubElement(gazebo, 'plugin', filename='gz-sim-pose-publisher-system',
                         name='gz::sim::systems::PosePublisher')
    ET.SubElement(pose, 'publish_model_pose').text = 'true'
    ET.SubElement(pose, 'publish_link_pose').text = 'false'
    ET.SubElement(pose, 'update_frequency').text = '15'
    urdf.write(dest / 'robot.urdf', encoding='unicode', xml_declaration=True)

    sdf = ET.parse(dest / 'world.sdf')
    world = sdf.find('world')
    world.find('physics/max_step_size').text = '0.0025'
    for index, (x, y, sx, sy) in enumerate(WALLS):
        wall = add_box(world, f'follow_wall_{index}', f'{x} {y} .45 0 0 0',
                       f'{sx} {sy} .9', '.55 .62 .7 1')
        link = wall.find('link')
        collision = ET.SubElement(link, 'collision', name='wall_collision')
        collision.append(copy.deepcopy(link.find('visual/geometry')))
    sdf.write(dest / 'world.sdf', encoding='unicode', xml_declaration=True)

    pixels = bytearray()
    for j in range(HEIGHT - 1, -1, -1):
        y = YMIN + (j + .5) * RESOLUTION
        for i in range(WIDTH):
            x = XMIN + (i + .5) * RESOLUTION
            occupied = any(abs(x - cx) <= sx / 2 + 1e-8 and abs(y - cy) <= sy / 2 + 1e-8
                           for cx, cy, sx, sy in WALLS)
            pixels.append(0 if occupied else 254)
    (dest / 'map.pgm').write_bytes(f'P5\n{WIDTH} {HEIGHT}\n255\n'.encode() + pixels)
    (dest / 'map.yaml').write_text(
        f'image: map.pgm\nresolution: {RESOLUTION}\norigin: [{XMIN}, {YMIN}, 0.0]\n'
        'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\nmode: trinary\n',
        encoding='utf-8')

    stock_tree = Path(get_package_share_directory('nav2_bt_navigator')) / 'behavior_trees/follow_point.xml'
    tree = ET.parse(stock_tree)
    tree.find('.//TruncatePath').set('distance', str(STANDOFF_M))
    tree.write(dest / 'follow_point.xml', encoding='unicode', xml_declaration=True)


if __name__ == '__main__':
    prepare()
