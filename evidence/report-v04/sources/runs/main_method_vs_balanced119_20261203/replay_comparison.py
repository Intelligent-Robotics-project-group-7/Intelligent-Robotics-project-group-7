"""Replay main's unchanged framewise depth estimator on both CV4 holdouts."""
import argparse
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
RUNS = HERE.parent
BALANCED = RUNS / "main_oakd_119_balanced360_640_20261203"
PREDICTIONS = BALANCED / "training_seed44/balanced119_test_predictions.csv"
MAIN_SOURCE = RUNS.parent.parent / "treerobot-main-2026-12-03/src/robot-CV/scripts"
POSE_SOURCES = {
    "original_clean_replay": RUNS / "main_oakd_119_rear_wall_1to40m_20261203/pose_observations.jsonl",
    "existing_exact": RUNS / "main_oakd_119_uniform_exact640_20261203/uniform_exact_640_pose_observations.jsonl",
    "fresh_capture": BALANCED / "balanced360_new_pose_observations.jsonl",
}
MLP_METHODS = ("balanced_uniform", "balanced_near_weighted")
OPTICAL_TO_FLU = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])

sys.path.insert(0, str(MAIN_SOURCE))
from depth_estimation import estimate_depth


def read_pose_observations(rows):
    expected = {
        source: {pose_id(row) for row in rows if row["source_capture"] == source}
        for source in POSE_SOURCES
    }
    result = {}
    for source, path in POSE_SOURCES.items():
        result[source] = {}
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                reading = json.loads(line)
                identity = reading["episode_id"]
                if identity in expected[source]:
                    if identity in result[source]:
                        raise ValueError(f"Duplicate pose record {identity}")
                    result[source][identity] = reading
        if set(result[source]) != expected[source]:
            raise ValueError(f"Missing pose records for {source}")
    return result


def pose_id(row):
    return row["episode_id"] if row["dataset"] == "original_144" else row["source_episode_id"]


def frame_id(row):
    return row["dataset"], row["episode_id"]


def read_main_detections(path, rows):
    result = {}
    with path.open(encoding="utf-8-sig") as stream:
        for line in stream:
            reading = json.loads(line)
            identity = frame_id(reading)
            if identity in result:
                raise ValueError(f"Duplicate main detector record {identity}")
            result[identity] = reading
    if set(result) != {frame_id(row) for row in rows}:
        raise ValueError("Main detector outputs do not cover exactly the frozen holdouts")
    return result


def run_estimator(boxes, depth, intrinsics, optical_to_base, offset):
    statuses = []
    valid = []
    for detection in boxes:
        box = detection["box_xyxy"]
        estimate = estimate_depth(depth, box, intrinsics)
        statuses.append(estimate["status"])
        if estimate["status"] == "valid":
            xy = (offset + optical_to_base @ np.asarray(estimate["xyz_m"]))[:2]
            valid.append((xy, estimate, box, detection.get("score")))
    if not boxes:
        return None, "no_person_box", statuses
    if len(valid) > 1:
        return None, "ambiguous_valid_people", statuses
    if not valid:
        status = statuses[0] if len(statuses) == 1 else "no_valid_depth"
        return None, status, statuses
    return valid[0], "valid", statuses


def write_estimate(row, method, boxes, depth, intrinsics, optical_to_base, offset):
    estimate, status, statuses = run_estimator(boxes, depth, intrinsics, optical_to_base, offset)
    row[f"{method}_status"] = status
    row[f"{method}_detected_boxes"] = len(boxes)
    row[f"{method}_depth_statuses"] = "|".join(statuses)
    diagnostics = ("roi", "pixel", "score", "box_xyxy", "depth_z_m", "valid_fraction", "support_fraction")
    values = dict.fromkeys(diagnostics, "")
    xy = (float("nan"), float("nan"))
    if estimate is not None:
        xy, source, box, score = estimate
        values.update({key: source[key] for key in diagnostics if key in source})
        values.update(box_xyxy=box, score=score)
    for name, value in values.items():
        row[f"{method}_{name}"] = value
    row[f"{method}_x_m"], row[f"{method}_y_m"] = xy


def replay(rows, frozen_pose, main_detections):
    for row in rows:
        archived = frozen_pose[row["source_capture"]][pose_id(row)]
        if int(archived["timestamp_ns"]) != int(row["timestamp_ns"]) or archived["status"] != row["pose_status"]:
            raise ValueError(f"Pose provenance mismatch {frame_id(row)}")
        for path_key, prediction_key in (("image_path", "rgb_640_path"), ("depth_packet", "depth_640_path")):
            if Path(archived[path_key]).name != Path(row[prediction_key]).name:
                raise ValueError(f"Sensor path mismatch {frame_id(row)} for {path_key}")
        with np.load(row["depth_640_path"], allow_pickle=False) as raw:
            depth = raw["depth_m"]
            if depth.shape != (480, 640) or depth.dtype != np.float32:
                raise ValueError(f"Unexpected native depth format {frame_id(row)}")
            if raw["timestamp_ns"].item() != int(row["timestamp_ns"]):
                raise ValueError(f"Depth synchronization mismatch {frame_id(row)}")
            intrinsics = raw["k"][[0, 4, 2, 5]]
            optical_to_base = raw["camera_rotation"] @ OPTICAL_TO_FLU
            offset = raw["camera_offset_m"]
            # Preserve the pose pipeline's ambiguity rule in the shared-box condition.
            pose_boxes = archived["detections"] if archived["status"] == "matched" else []
            if archived["status"] == "matched" and len(pose_boxes) != 1:
                raise ValueError(f"Matched pose has {len(pose_boxes)} boxes {frame_id(row)}")
            write_estimate(row, "main_shared_pose_box", pose_boxes, depth, intrinsics, optical_to_base, offset)
            if archived["status"] != "matched":
                row["main_shared_pose_box_status"] = archived["status"]
            if main_detections is not None:
                detection = main_detections[frame_id(row)]
                if int(detection["timestamp_ns"]) != int(row["timestamp_ns"]):
                    raise ValueError(f"Main detector timestamp mismatch {frame_id(row)}")
                if "rgb_640_path" in detection and Path(detection["rgb_640_path"]).name != Path(row["rgb_640_path"]).name:
                    raise ValueError(f"Main detector RGB path mismatch {frame_id(row)}")
                write_estimate(row, "main_yolo26n", detection["detections"], depth, intrinsics, optical_to_base, offset)


def values(rows, method):
    return np.array([
        [float(row[f"{method}_{axis}_m"] or "nan") for axis in ("x", "y")]
        for row in rows
    ])


def error_summary(prediction, truth):
    delta = (prediction - truth) * 100
    xy_error = np.linalg.norm(delta, axis=1)
    x_bias, y_bias = delta.mean(axis=0)
    x_mae, y_mae = np.abs(delta).mean(axis=0)
    range_error = (np.linalg.norm(prediction, axis=1) - np.linalg.norm(truth, axis=1)) * 100
    return {
        "x_mae_cm": float(x_mae),
        "y_mae_cm": float(y_mae),
        "xy_mean_cm": float(xy_error.mean()),
        "xy_p95_cm": float(np.quantile(xy_error, 0.95)),
        "x_bias_cm": float(x_bias),
        "y_bias_cm": float(y_bias),
        "ground_range_mae_cm": float(np.abs(range_error).mean()),
    }


def compare(rows, main_method, mlp_method):
    n = len(rows)
    if not n:
        return {"total": 0, "paired": 0}
    truth = values(rows, "truth")
    main = values(rows, main_method)
    mlp = values(rows, mlp_method)
    main_valid = np.isfinite(main).all(axis=1)
    mlp_valid = np.isfinite(mlp).all(axis=1)
    paired = main_valid & mlp_valid
    statuses = Counter(row[f"{main_method}_status"] for row in rows)
    result = dict(total=n, paired=int(paired.sum()), main_valid=int(main_valid.sum()),
                  mlp_valid=int(mlp_valid.sum()), main_statuses=dict(statuses))
    for name, prediction, valid in (("main", main, main_valid), ("mlp", mlp, mlp_valid)):
        errors = 100 * np.linalg.norm(prediction[valid] - truth[valid], axis=1)
        result[f"{name}_within_10cm"] = int((errors <= 10).sum())
        result[f"{name}_within_20cm"] = int((errors <= 20).sum())
    if paired.any():
        paired_truth = truth[paired]
        result.update(main=error_summary(main[paired], paired_truth), mlp=error_summary(mlp[paired], paired_truth))
        main_errors = np.linalg.norm(main[paired] - paired_truth, axis=1)
        mlp_errors = np.linalg.norm(mlp[paired] - paired_truth, axis=1)
        result["mlp_lower_xy_error_frames"] = int((mlp_errors < main_errors).sum())
    return result


def groups(rows):
    forward = np.array([float(row["camera_forward_m"]) for row in rows])
    bearing = np.array([float(row["bearing_deg"]) for row in rows])
    masks = {
        "overall": np.ones(len(rows), dtype=bool),
        "near_lt_1_3": forward < 1.3,
        "near_1_3_to_2_15": (forward >= 1.3) & (forward < 2.15),
        "centre_2_15_to_4_8": (forward >= 2.15) & (forward < 4.8) & (np.abs(bearing) < 20),
        "far_ge_4_8": forward >= 4.8,
        "far_right_ge_4_8": (forward >= 4.8) & (bearing <= -20),
        "far_left_ge_4_8": (forward >= 4.8) & (bearing >= 20),
        "right_edge": bearing <= -20,
        "left_edge": bearing >= 20,
    }
    return {name: [row for row, include in zip(rows, mask) if include] for name, mask in masks.items()}


def add_main_errors(rows, methods):
    for method in methods:
        truth = values(rows, "truth")
        prediction = values(rows, method)
        delta = 100 * (prediction - truth)
        xy_error = np.linalg.norm(delta, axis=1)
        for row, (x, y), xy in zip(rows, delta, xy_error):
            row[f"{method}_x_error_cm"] = x
            row[f"{method}_y_error_cm"] = y
            row[f"{method}_xy_error_cm"] = xy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--actual-detector", type=Path, help="Replay of pinned main YOLO26n")
    args = parser.parse_args()
    with PREDICTIONS.open(encoding="utf-8-sig", newline="") as stream:
        rows = list(csv.DictReader(stream))
    expected = {"original_144": 144, "expanded_2880": 2880}
    if Counter(row["dataset"] for row in rows) != expected or len({frame_id(row) for row in rows}) != sum(expected.values()):
        raise ValueError("Frozen holdout manifest changed")
    if not all(np.array_equal(np.isfinite(values(rows, name)).all(axis=1),
                              [row["usable"] == "1" for row in rows]) for name in MLP_METHODS):
        raise ValueError("CV4 prediction availability changed")
    detector = read_main_detections(args.actual_detector, rows) if args.actual_detector else None
    replay(rows, read_pose_observations(rows), detector)
    main_methods = ["main_shared_pose_box"]
    if detector is not None:
        main_methods.append("main_yolo26n")
    add_main_errors(rows, main_methods)
    metrics = {
        "reference": "Gazebo full-human mesh AABB midpoint in base_link XY",
        "camera": "archived aligned native 640x480 Gazebo OAK-D in both methods",
        "main_depth_source": str(MAIN_SOURCE / "depth_estimation.py"),
        "main_depth_sha256": hashlib.sha256((MAIN_SOURCE / "depth_estimation.py").read_bytes()).hexdigest(),
        "cv4_source": str(PREDICTIONS),
        "main_detector_source": str(args.actual_detector) if args.actual_detector else None,
        "unit": "cm",
        "scope": "single-frame localization before ROS tracking and navigation",
        "multiple_boxes": "Main computes depth for every detection; frames with multiple valid estimates have no unique target.",
        "metrics": {},
    }
    for method in main_methods:
        metrics["metrics"][method] = {
            dataset: {
                group: {mlp: compare(selected, method, mlp) for mlp in MLP_METHODS}
                for group, selected in groups([row for row in rows if row["dataset"] == dataset]).items()
            }
            for dataset in expected
        }
    suffix = "" if detector is not None else "_same_pose"
    with (HERE / f"comparison_frames{suffix}.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (HERE / f"comparison_metrics{suffix}.json").write_text(json.dumps(metrics, indent=2, allow_nan=False) + "\n",
                                                           encoding="utf-8")
    for method in main_methods:
        print(method)
        for dataset, subsets in metrics["metrics"][method].items():
            for group, mlps in subsets.items():
                result = mlps["balanced_near_weighted"]
                if not result["paired"]:
                    print(dataset, group, "n", result["total"], "paired", result["paired"])
                    continue
                def summary(model):
                    m = result[model]
                    return "/".join(f"{m[key]:.2f}" for key in ("x_mae_cm", "y_mae_cm", "xy_mean_cm", "xy_p95_cm", "x_bias_cm"))
                print(dataset, group, "n", result["total"], "valid", result["main_valid"], result["mlp_valid"],
                      "paired", result["paired"], "main", summary("main"), "MLP", summary("mlp"))


if __name__ == "__main__":
    main()

