"""Generate a seeded full-body scene plan for a fixed, level Gazebo camera.

用固定随机种子为 Gazebo 的水平相机生成全身可见的场景计划。"""

import argparse
import json
from pathlib import Path

import numpy as np

from geometry import person_pose_world, sample_camera_position, yaw_rotation


def plan(verts, base_pose, camera_offset, intrinsics, image_size, repeats, seed):
    rng = np.random.default_rng(seed)
    base_axes = yaw_rotation(base_pose[3])
    camera_world = np.asarray(camera_offset) @ base_axes.T + base_pose[:3]
    fx, fy, cx, cy = intrinsics
    for repeat in range(repeats):
        for yaw in rng.permutation(360):
            for _ in range(200):
                xy, bearing = sample_camera_position(rng)
                pose = person_pose_world(xy, yaw, camera_offset[:2], base_pose)
                world_vertices = verts @ yaw_rotation(pose[3]).T + pose[:3]
                forward, left, up = ((world_vertices - camera_world) @ base_axes).T
                if (forward <= .05).any():
                    continue
                pixels = np.column_stack((cx - fx * left / forward, cy - fy * up / forward))
                if (pixels < 2).any() or (pixels >= np.asarray(image_size) - 2).any():
                    continue
                yield dict(episode_id=f"clear-{seed}-{repeat:03}-{yaw:03}", distance_m=float(xy[0]),
                           bearing_deg=bearing, body_yaw_deg=int(yaw), person_pose_world=pose.tolist(),
                           base_pose_world=list(base_pose))
                break
            else:
                raise ValueError(f"No fully visible scene for heading {yaw}. 朝向 {yaw}° 未找到全身可见的场景。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mesh", type=Path, help="NPZ containing a vertices array / 包含 vertices 数组的 NPZ")
    parser.add_argument("output", type=Path, help="Output JSONL scene plan / 输出的 JSONL 场景计划")
    parser.add_argument("--repeats", type=int, default=1, help="One scene per degree per repetition / 每轮每度一个场景")
    parser.add_argument("--seed", type=int, default=42, help="Random seed / 随机种子")
    parser.add_argument("--base-pose", nargs=4, type=float, default=(0., -9., 0., np.pi),
                        help="Base world pose x y z yaw (m, rad) / 小车世界位姿（米、弧度）")
    parser.add_argument("--camera-offset", nargs=3, type=float, default=(.421, .06, .32),
                        help="Camera offset in base_link (m) / 相机相对底盘的偏移（米）")
    parser.add_argument("--intrinsics", nargs=4, type=float, default=(320., 320., 320., 240.),
                        help="fx fy cx cy in pixels / 焦距和主点（像素）")
    parser.add_argument("--image-size", nargs=2, type=int, default=(640, 480), help="Width and height in pixels / 图像宽高（像素）")
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("--repeats must be positive. --repeats 必须为正整数。")
    with np.load(args.mesh, allow_pickle=False) as mesh:
        rows = list(plan(mesh["vertices"], args.base_pose, args.camera_offset, args.intrinsics,
                         args.image_size, args.repeats, args.seed))
    with args.output.open("x", encoding="utf-8") as output:
        for row in rows:
            output.write(json.dumps(row) + "\n")
    print(f"Generated {len(rows)} scene specifications / 已生成 {len(rows)} 条场景配置")
