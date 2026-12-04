"""Capture a resumable native OAK-D training corpus on flat ground."""
import collections
import hashlib
import json
import math
import multiprocessing as mp
import os
import subprocess
from pathlib import Path
import sys
import tarfile
from threading import Lock
import time
import xml.etree.ElementTree as ET

import numpy as np

from near_schedule import WALL_SIZE, PARK_WALL
from generate_plan import read_vertices

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get("OAKD_CAPTURE_DIR", ".")).resolve()
ASSETS = Path(os.environ.get("OAKD_ACTOR_DIR", "actor")).resolve()
WORLD = "camera_smoke"
CAMERA_OFFSET = np.array([-0.0596, 0, .24353])
STOCK_K = np.array([[221.76500407999384, 0., 160.],
                    [0., 221.76500407999382, 120.],
                    [0., 0., 1.]])
BATCH_SIZE = 96


def sub(parent, tag, text=None, **attrs):
    item = ET.SubElement(parent, tag, attrs)
    item.text = text
    return item


def xyz(seq):
    return " ".join(f"{x:.9g}" for x in seq)


def prepare():
    doc = ET.parse(HERE / "base_world.sdf")
    world = doc.find("world")
    assert world.get("name") == WORLD
    for model in world.findall("model"):
        if model.get("name") != "ground":
            world.remove(model)
    model = sub(world, "model", name="stand")
    sub(model, "static", "true")
    sub(model, "pose", "0 10 0 0 0 0")
    link = sub(model, "link", name="body")
    view = sub(link, "visual", name="geometry")
    sub(sub(sub(view, "geometry"), "mesh"), "uri", (ASSETS / "stand.dae").resolve().as_uri())
    if read_plan()[0].get("variant") == "wall":
        wall = sub(world, "model", name="rear_wall")
        sub(wall, "static", "true")
        sub(wall, "pose", xyz((*PARK_WALL[:3],0.,0.,0.)))
        wall_visual = sub(sub(wall, "link", name="body"), "visual", name="wall")
        sub(wall_visual, "cast_shadows", "false")
        sub(sub(sub(wall_visual, "geometry"), "box"), "size", xyz(WALL_SIZE))
        material = sub(wall_visual, "material")
        sub(material, "ambient", "0.51 0.51 0.51 1")
        sub(material, "diffuse", "0.61 0.61 0.61 1")
    doc.write(ROOT / "blank_stock_world.sdf", encoding="utf-8", xml_declaration=True)


def write_atomic(path, content):
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(content, encoding="utf-8")
    tmp.replace(path)


def read_plan():
    with (ROOT / "plan.jsonl").open(encoding="utf-8") as stream:
        plan = [json.loads(line) for line in stream]
    if not plan or len({r["episode_id"] for r in plan}) != len(plan):
        raise ValueError("The generated capture plan must contain distinct episode IDs")
    if len({r.get("variant") for r in plan}) != 1:
        raise ValueError("Each capture directory uses one world configuration")
    return plan


def resume_at_start(plan):
    completed = []
    archives = sorted((ROOT / "batches").glob("batch_*.tar"))
    for index, archive in enumerate(archives):
        if archive.name != f"batch_{index:06d}.tar":
            raise RuntimeError(f"Missing earlier capture batch before {archive}")
        with tarfile.open(archive, "r:") as batch:
            listing = batch.extractfile(f"batches/{archive.stem}.jsonl")
            if listing is None:
                raise RuntimeError(f"Batch has no capture manifest: {archive}")
            rows = [json.loads(line) for line in listing]
        for row in rows:
            if row["episode_id"] != plan[len(completed)]["episode_id"]:
                raise RuntimeError("Archived capture IDs do not match the scheduled prefix")
            completed.append(row)
    write_atomic(ROOT / "frames.jsonl", "".join(json.dumps(row, allow_nan=False) + "\n" for row in completed))
    segment = 1 + max((row["capture_segment"] for row in completed), default=-1)
    return len(completed), len(archives), segment


def pack_batch(index, records):
    batch_dir = ROOT / "batches"
    batch_dir.mkdir(exist_ok=True)
    tag = f"batch_{index:06d}"
    relative = Path("batches") / f"{tag}.jsonl"
    (ROOT / relative).write_text("".join(json.dumps(r, allow_nan=False)+"\n" for r in records), encoding="utf-8")
    tmp = batch_dir / f"{tag}.tmp"
    with tarfile.open(tmp, "w") as out:
        out.add(ROOT / relative, arcname=relative.as_posix())
        for row in records:
            for key in ("image_path", "depth_packet"):
                out.add(ROOT / row[key], arcname=row[key])
    tmp.replace(batch_dir / f"{tag}.tar")


def serve_pose_requests(pipe):
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.pose_pb2 import Pose
    from gz.transport13 import Node as GazeboNode

    transport = GazeboNode()
    service = f"/world/{WORLD}/set_pose"
    while True:
        request = pipe.recv()
        if request is None:
            return
        name, placement = request
        req = Pose(name=name)
        req.position.x, req.position.y, req.position.z = placement[:3]
        req.orientation.z, req.orientation.w = math.sin(placement[3]/2), math.cos(placement[3]/2)
        report = None
        for _ in range(2):
            ok, reply = transport.request(service, req, Pose, Boolean, 2500)
            report = f"request_ok={ok}, response={reply}"
            if ok and reply.data:
                pipe.send((True, ""))
                break
        else:
            request_text = (f'name:"{name}", position:{{x:{req.position.x}, y:{req.position.y}, z:{req.position.z}}}, '
                            f'orientation:{{z:{req.orientation.z}, w:{req.orientation.w}}}')
            result = subprocess.run(["gz", "service", "-s", service, "--reqtype", "gz.msgs.Pose",
                                     "--reptype", "gz.msgs.Boolean", "--timeout", "3500", "--req", request_text],
                                    capture_output=True, text=True, timeout=9)
            pipe.send(("data: true" in result.stdout, f"{report}; cli={result.stdout} {result.stderr}".strip()))


def main():
    import cv2
    import rclpy
    from builtin_interfaces.msg import Time as RosTime
    from cv_bridge import CvBridge
    from gz.msgs10.pose_v_pb2 import Pose_V
    from gz.transport13 import Node as GazeboNode
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, Image
    from tf2_ros import Buffer, TransformException, TransformListener
    from scipy.spatial.transform import Rotation

    cv2.setNumThreads(2)
    vertices = read_vertices(ASSETS)
    plan = read_plan()
    start, batch_index, segment = resume_at_start(plan)
    print(f"Plan {len(plan)} frames; resuming at {start}; capture segment {segment}", flush=True)
    if start == len(plan):
        return

    rclpy.init()
    node = rclpy.create_node("stock_oakd_training_capture")
    buffer = Buffer()
    tf = TransformListener(buffer, node)
    spawn = mp.get_context("spawn")
    parent_pipe, child_pipe = spawn.Pipe()
    placement_process = spawn.Process(target=serve_pose_requests, args=(child_pipe,), daemon=True)
    placement_process.start()
    child_pipe.close()
    transport = GazeboNode()
    bridge = CvBridge()
    frame_cache = {}
    latest_base = latest_actor = latest_wall = None
    latest_pose_stamp = 0
    lock = Lock()
    counts = collections.Counter()

    def poses(message):
        nonlocal latest_base, latest_actor, latest_wall, latest_pose_stamp
        with lock:
            latest_pose_stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nsec
            for p in message.pose:
                if p.name == "turtlebot4":
                    latest_base = p
                if p.name == "stand":
                    latest_actor = p
                if p.name == "rear_wall":
                    latest_wall = p

    pose_topic = f"/world/{WORLD}/pose/info"
    transport.subscribe(Pose_V, pose_topic, poses)

    def ns(stamp):
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def receive(name, message):
        counts[name] += 1
        stamp = ns(message.header.stamp)
        frame_cache.setdefault(stamp, {})[name] = message
        while len(frame_cache) > 27:
            del frame_cache[min(frame_cache)]

    topic = "/oakd/high/rgb/preview/"
    for name, typ, suffix in (("rgb", Image, "image_raw"), ("depth", Image, "depth"),
                              ("info", CameraInfo, "camera_info")):
        node.create_subscription(typ, topic + suffix,
                                 lambda msg, key=name: receive(key, msg), qos_profile_sensor_data)

    def await_frame(minimum, seconds):
        stop = time.monotonic() + seconds
        while time.monotonic() < stop:
            rclpy.spin_once(node, timeout_sec=.075)
            complete = [stamp for stamp, frame in frame_cache.items() if stamp >= minimum and len(frame) == 3]
            if complete:
                ts = min(complete)
                return ts, frame_cache[ts]
        raise TimeoutError(f"No timestamp-matched native RGB-D packet at {minimum}. Got {counts}")

    def move(name, placement):
        parent_pipe.send((name, placement))
        if not parent_pipe.poll(17):
            raise RuntimeError(f"No Gazebo pose worker response for {name}: {placement}")
        ok, report = parent_pipe.recv()
        if not ok:
            raise RuntimeError(f"Gazebo did not confirm pose of {name}: {placement}. {report}")

    def pose_xyz(p):
        return np.array([p.position.x,p.position.y,p.position.z])
    def pose_q(p):
        return [p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]

    def calibration(info, width, height, origin, rotation):
        k = np.asarray(info.k)
        assert (info.width, info.height) == (width, height)
        normalized_k = k.reshape(3, 3) / np.array([width / 320., height / 240., 1.])[:, None]
        np.testing.assert_allclose(normalized_k, STOCK_K, rtol=0., atol=1e-6)
        assert max(abs(x) for x in info.d) == 0
        return dict(camera_offset_m=origin.tolist(), camera_rotation=rotation.tolist(), k=k.tolist(),
                    camera_frame=info.header.frame_id, depth_encoding="32FC1", width=width, height=height,
                    normalized_k_320x240=normalized_k.ravel().tolist())

    def write_pair(packet, stamp, prefix, config, directory, episode):
        rgb, depth, info = (packet[prefix + name] for name in ("rgb", "depth", "info"))
        assert rgb.header.frame_id == depth.header.frame_id == info.header.frame_id == config["camera_frame"]
        assert depth.encoding == "32FC1"
        assert all(ns(msg.header.stamp) == stamp for msg in (rgb, depth, info))
        arr = bridge.imgmsg_to_cv2(depth, "passthrough")
        bgr = bridge.imgmsg_to_cv2(rgb, "bgr8")
        assert arr.dtype == np.float32 and arr.shape == bgr.shape[:2] == (config["height"], config["width"])
        assert np.isfinite(arr).any()
        k = np.asarray(info.k)
        np.testing.assert_array_equal(k, config["k"])
        rgb_path, depth_path = directory / (episode + ".png"), directory / (episode + ".npz")
        if not cv2.imwrite(str(rgb_path), bgr, [cv2.IMWRITE_PNG_COMPRESSION, 1]):
            raise OSError(rgb_path)
        np.savez_compressed(depth_path, depth_m=arr, k=k, camera_offset_m=config["camera_offset_m"],
                            camera_rotation=config["camera_rotation"], timestamp_ns=stamp)
        return {prefix + "image_path": rgb_path.relative_to(ROOT).as_posix(),
                prefix + "depth_packet": depth_path.relative_to(ROOT).as_posix(),
                prefix + "finite_positive_depth_pixels": int((np.isfinite(arr) & (arr > 0)).sum())}

    i = 0
    records = []
    try:
        stamp, packet = await_frame(2_500_000_000, 55)
        info = packet["info"]
        transform = None
        tf_deadline = time.monotonic() + 35
        while time.monotonic() < tf_deadline:
            try:
                transform = buffer.lookup_transform("base_link", info.header.frame_id, Time()).transform
                break
            except TransformException:
                rclpy.spin_once(node, timeout_sec=.1)
        assert transform is not None, "No camera-to-base transform"
        origin = np.array([transform.translation.x, transform.translation.y, transform.translation.z])
        q = transform.rotation
        optical_rotation = Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
        canonical = np.array([[0,0,1],[-1,0,0],[0,-1,0]])
        camera_rotation = optical_rotation @ canonical.T
        np.testing.assert_allclose(camera_rotation, np.eye(3), atol=1e-9)
        np.testing.assert_allclose(origin, CAMERA_OFFSET, atol=1e-9)
        width = int(os.environ.get("OAKD_NATIVE_WIDTH", "640"))
        height = width * 3 // 4
        high_calibration = calibration(info, width, height, origin, camera_rotation)
        for _ in range(30):
            if latest_base is not None:
                break
            time.sleep(.1)
        assert latest_base is not None, "No robot pose truth"
        setup = dict(**high_calibration, exact_rgbd_stamp=True,
                     spawn_xyz_yaw=[0,0,0,0], model="stock TurtleBot4 Standard",
                     depth_source="registered native Gazebo RGBD sensor, untouched float32",
                     mesh_source_sha256=hashlib.sha256((ASSETS/"stand.dae").read_bytes()).hexdigest())
        config_path = ROOT / "capture_config.json"
        if config_path.exists() and json.loads(config_path.read_text(encoding="utf-8")) != setup:
            raise RuntimeError("OAK-D calibration or actor asset differs from the archived capture")
        write_atomic(config_path, json.dumps(setup, indent=2) + "\n")
        print(f"Native {width}x{height} RGB, depth and intrinsics match stamp, optics and base pose", flush=True)
        outdir = ROOT / "frames"
        outdir.mkdir(exist_ok=True)
        sim_settle = int(os.getenv("OAKD_SETTLE_MS", "135")) * 1_000_000
        with (ROOT / "frames.jsonl").open("a", encoding="utf-8", buffering=1) as manifest:
            for i in range(start, len(plan)):
                ep = plan[i]
                move("stand", ep["person_pose_world"])
                wall_position = ep.get("wall_pose_world")
                if wall_position is not None:
                    move("rear_wall", wall_position)
                # Wait until the actual scene pose confirms the target.
                # The image must be newer than that measured pose, not just than the previous frame.
                expected = [0, 0, math.sin(ep["person_pose_world"][3]/2), math.cos(ep["person_pose_world"][3]/2)]
                deadline = time.monotonic() + 12
                while time.monotonic() < deadline:
                    with lock:
                        base, actor, wall, pose_stamp = latest_base, latest_actor, latest_wall, latest_pose_stamp
                    actor_ready = (actor is not None and np.linalg.norm(pose_xyz(actor)-ep["person_pose_world"][:3]) < .004
                                   and np.abs(np.dot(pose_q(actor), expected)) > .99999)
                    wall_ready = wall_position is None or (wall is not None and
                                  np.linalg.norm(pose_xyz(wall)-wall_position[:3]) < .004)
                    if actor_ready and wall_ready and pose_stamp >= stamp:
                        break
                    rclpy.spin_once(node, timeout_sec=.04)
                else:
                    raise RuntimeError(f"Gazebo pose truth did not reach {ep['episode_id']}")
                stamp, packet = await_frame(pose_stamp + sim_settle, 12)
                base_xyz, base_rot = pose_xyz(base), Rotation.from_quat(pose_q(base)).as_matrix()
                roll, pitch, yaw = Rotation.from_matrix(base_rot).as_euler("xyz", degrees=True)
                if np.linalg.norm(base_xyz[:2]) > .02 or abs(yaw) > 1 or max(abs(roll), abs(pitch)) > 12:
                    raise RuntimeError(f"Fixed origin robot pose moved: {base_xyz}, {pose_q(base)}")
                actor_rot = Rotation.from_quat(pose_q(actor)).as_matrix()
                in_base = (vertices @ actor_rot.T + pose_xyz(actor) - base_xyz) @ base_rot
                low, high = in_base.min(0), in_base.max(0)
                mesh_center = (low+high)/2
                name = ep["episode_id"]
                row = dict(ep, timestamp_ns=stamp, capture_segment=segment,
                           measured_actor_world_xyz=pose_xyz(actor).tolist(), measured_actor_quaternion_xyzw=pose_q(actor),
                           pose_confirmation_stamp_ns=pose_stamp,
                           **write_pair(packet, stamp, "", high_calibration, outdir, name),
                           ground_truth_xy=mesh_center[:2].tolist(), ground_truth_distance_m=float(np.linalg.norm(mesh_center[:2])),
                           mesh_bounds_base_m=[low.tolist(),high.tolist()],
                           base_pose_world_xyz=base_xyz.tolist(), base_pose_world_quaternion_xyzw=pose_q(base))
                if wall_position is not None:
                    row["measured_wall_world_xyz"] = pose_xyz(wall).tolist()
                manifest.write(json.dumps(row,allow_nan=False)+"\n")
                records.append(row)
                if len(records) >= BATCH_SIZE or i + 1 == len(plan):
                    pack_batch(batch_index, records)
                    batch_index += 1
                    records.clear()
                    print(f"Captured {i+1}/{len(plan)} at t={stamp/1e9:.2f} s", flush=True)
    finally:
        if records:
            pack_batch(batch_index, records)
        transport.unsubscribe(pose_topic)
        del transport
        if placement_process.is_alive():
            parent_pipe.send(None)
            placement_process.join(2)
            if placement_process.is_alive():
                placement_process.terminate()
                placement_process.join()
        parent_pipe.close()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=["prepare", "capture"])
    if parser.parse_args().mode == "prepare":
        prepare()
    else:
        main()
