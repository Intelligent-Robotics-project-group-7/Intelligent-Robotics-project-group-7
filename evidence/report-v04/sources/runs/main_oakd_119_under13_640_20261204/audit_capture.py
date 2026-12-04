"""Verify every sealed RGB-D packet, training zone, measured label and rear-wall placement."""
from collections import Counter
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np

RUN = Path(__file__).resolve().parent
CAP = RUN / "capture"
REFERENCE = RUN.parent / "main_oakd_119_balanced360_640_20261203"
ASSETS = RUN.parent.parent / "robotcv3-localization-experiments/assets"


def json_lines(path):
    with path.open(encoding="utf-8-sig") as stream:
        return [json.loads(line) for line in stream]


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def rotation(quaternion):
    x,y,z,w = quaternion
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def audit():
    manifest = json_lines(CAP/"frames.jsonl")
    plan = json_lines(CAP/"plan.jsonl")
    assert len(plan) == 2160 and len(manifest) == 973
    assert manifest == json_lines(CAP/"frames_capped.jsonl")
    planned_prefix = plan[:960]
    missing = sorted(set(range(360)) - {r["body_yaw_deg"] for r in planned_prefix})
    selected = planned_prefix + [next(r for r in plan[960:] if r["body_yaw_deg"] == yaw) for yaw in missing]
    assert [r["episode_id"] for r in manifest] == [r["episode_id"] for r in selected]
    assert len({r["episode_id"] for r in manifest}) == len(manifest)
    yaw_counts = Counter(r["body_yaw_deg"] for r in manifest)
    assert {r["body_yaw_deg"] for r in manifest} == set(range(360))
    assert len({tuple(r["ground_truth_xy"]) for r in manifest}) == len(manifest)
    assert {r["split"] for r in manifest} == {"train"}
    frozen_zones = {r["split_neighborhood"]:r["split"] for r in json_lines(CAP/"prior_plan.jsonl")}
    old = json_lines(REFERENCE/"balanced360_targets.jsonl")
    assert not {r["split_group"] for r in old}.intersection(r["split_group"] for r in manifest)
    assert not {tuple(r["requested_center_xy"]) for r in old}.intersection(tuple(r["requested_center_xy"]) for r in manifest)
    camera = json.loads((CAP/"capture_config.json").read_text())
    assert camera == json.loads((REFERENCE/"capture/capture_config.json").read_text())
    assert camera["mesh_source_sha256"] == sha256(ASSETS/"stand.dae")
    assert len(list((CAP/"frames").glob("*.png"))) == len(list((CAP/"frames").glob("*.npz"))) == len(manifest)
    with np.load(ASSETS/"stand.npz", allow_pickle=False) as model:
        vertices = model["vertices"]
    truelabels = []
    gaps, depths, bearings, basexy, wall_depth_diffs = [], [], [], [], []
    rgb_hashes = set()
    wall_support = []
    grid_u, grid_v = np.meshgrid(np.arange(8,640,12), np.arange(6,225,12))
    grid_u, grid_v = grid_u.ravel(), grid_v.ravel()
    k = camera["k"]
    rays = np.stack((np.ones(len(grid_u)),(k[2]-grid_u)/k[0],(k[5]-grid_v)/k[4]))
    prior_stamp = {}
    target_errors, clearance = [], []
    for r in manifest:
        assert r["timestamp_ns"] > prior_stamp.get(r["capture_segment"],-1)
        prior_stamp[r["capture_segment"]] = r["timestamp_ns"]
        assert r["timestamp_ns"] >= r["pose_confirmation_stamp_ns"] + 45_000_000
        depth_path = CAP/r["depth_packet"]
        image_path = CAP/r["image_path"]
        img = cv2.imread(str(image_path))
        assert img.shape == (480,640,3)
        rgb_hashes.add(sha256(image_path))
        with np.load(depth_path,allow_pickle=False) as packet:
            assert packet["timestamp_ns"] == r["timestamp_ns"]
            assert np.array_equal(packet["k"],camera["k"])
            assert np.array_equal(packet["camera_offset_m"],camera["camera_offset_m"])
            d = packet["depth_m"]
            assert d.shape == (480,640) and d.dtype == np.float32
            assert np.sum(np.isfinite(d) & (d>0)) == r["finite_positive_depth_pixels"]
            top = np.median(d[:10],axis=0)
        in_world = vertices @ rotation(r["measured_actor_quaternion_xyzw"]).T + r["measured_actor_world_xyz"]
        base = np.array(r["base_pose_world_xyz"])
        base_rotation = rotation(r["base_pose_world_quaternion_xyzw"])
        in_base = (in_world - base) @ base_rotation
        low, high = in_base.min(0), in_base.max(0)
        np.testing.assert_allclose([low,high],r["mesh_bounds_base_m"],atol=1e-8,rtol=0)
        truth = (low+high)[:2]/2
        truelabels.append(truth)
        np.testing.assert_allclose(truth,r["ground_truth_xy"],atol=1e-8,rtol=0)
        depth = truth[0]-camera["camera_offset_m"][0]
        bearing = np.degrees(np.arctan2(truth[1],depth))
        half = np.interp(depth,[.84,1.43,2.75,5.53],[18.,22.,27.,31.])
        zone = f"n0-{int(np.floor((bearing/half+1)*4))}"
        assert zone == r["split_neighborhood"] and frozen_zones[zone] == "train"
        assert .65 < depth < 1.3 and np.linalg.norm(truth)<1.3
        front = r["measured_wall_world_xyz"][0] - .06
        gap = front-in_world[:,0].max()
        assert 1. <= gap <= 40. and abs(gap-r["wall_gap_m"])<1e-6
        assert r["wall_height_m"] == 100. and r["wall_width_m"] == 90.
        # Evaluate side-of-image rays above the exact actor silhouette against the wall plane.
        k = camera["k"]
        xpixel = np.r_[np.arange(12,44),np.arange(596,628)]
        uv = np.stack((np.ones_like(xpixel),(k[2]-xpixel)/k[0],np.repeat((k[5]-4.5)/k[4],len(xpixel))))
        origin = base+base_rotation @ np.array(camera["camera_offset_m"])
        expected = (front-origin[0])/(base_rotation @ uv)[0]
        expected_grid = (front-origin[0])/(base_rotation @ rays)[0]
        support = (np.abs(d[grid_v,grid_u]-expected_grid)<.01).mean()
        assert support > .02
        wall_support.append(float(support))
        ok = np.isfinite(top[xpixel])
        if ok.any():
            residual = np.abs(expected[ok]-top[xpixel][ok])
            wall_depth_diffs.append(float(np.median(residual)))
        gaps.append(gap)
        depths.append(depth)
        clearance.append(low[0])
        bearings.append(bearing)
        basexy.append(np.linalg.norm(base[:2]))
        target_errors.append(np.linalg.norm(truth-r["requested_center_xy"]))
    archive_checksums = {p.name:sha256(p) for p in sorted((CAP/"batches").glob("batch_*.tar"))}
    archives = sorted((CAP/"batches").glob("batch_*.jsonl"))
    assert len(archive_checksums) == len(archives)
    assert [row for path in archives for row in json_lines(path)] == manifest
    prior_owned = ["base_world.sdf","trim_sensors.py","prior_plan.jsonl"]
    assert all(sha256(CAP/p)==sha256(REFERENCE/"capture"/p) for p in prior_owned)
    def extent(values):
        return list(map(float,[min(values),max(values)]))
    return {
        "frames":len(manifest),"unique_positions":len(set(map(tuple,truelabels))),
        "unique_angles":len(yaw_counts),"angle_repeat_histogram":dict(Counter(yaw_counts.values())),
        "gap_filling_headings":missing,"observation_count_by_segment":dict(Counter(r["capture_segment"] for r in manifest)),
        "sealed_batch_sizes":[len(json_lines(p)) for p in archives],"unique_png_hashes":len(rgb_hashes),
        "target_definition":"XY of centre of the transformed visual mesh AABB in measured base_link.",
        "labels_recomputed_from_measured_poses":len(manifest),
        "fixed_robot_base_origin_horizontal_max_m":max(basexy),
        "target_center_realized_minus_requested_max_m":max(target_errors),
        "actor_front_base_x_min_m":min(clearance),"camera_forward_measured_m":extent(depths),
        "bearing_measured_deg":extent(bearings),"base_ground_distance_m":extent(np.linalg.norm(truelabels,axis=1)),
        "measured_wall_gap_m":extent(gaps),"wall_dimensions_xyz_m":[.12,90.,100.],
        "per_frame_wall_pixel_depth_check_count":len(wall_depth_diffs),
        "min_fraction_top_grid_pixels_matching_current_wall_within_1cm":min(wall_support),
        "median_absolute_error_m_for_sampled_side_wall_rays_p50_p95_max":
            np.percentile(wall_depth_diffs,[50,95,100]).tolist(),
        "frames_per_train_neighborhood":dict(Counter(r["split_neighborhood"] for r in manifest)),
        "unique_batch_archive_sha256":archive_checksums,
        "core_files_sha256":{p:sha256(CAP/p) for p in prior_owned+["capture_stock_oakd.py","dense_schedule.py",
                "run.sh","capture_config.json","frames.jsonl","frames_capped.jsonl","plan.jsonl","blank_stock_world.sdf","turtlebot4_standard.urdf"]},
        "source_asset_sha256":camera["mesh_source_sha256"],
    }


if __name__ == "__main__":
    stats = audit()
    (RUN/"capture_audit.json").write_text(json.dumps(stats,indent=2),encoding="utf-8")
    print(json.dumps({k:v for k,v in stats.items() if 'sha256' not in k},indent=2))
