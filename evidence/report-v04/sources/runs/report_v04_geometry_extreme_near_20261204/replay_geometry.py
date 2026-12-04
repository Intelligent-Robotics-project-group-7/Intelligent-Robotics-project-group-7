"""Replay existing OAK-D captures using the released MLP and prior geometry."""
import ast
from collections import Counter
import json
from pathlib import Path
import sys

import cv2
import numpy as np
import onnxruntime as ort

OUT = Path(__file__).resolve().parent
ROOT = OUT.parents[1]
sys.path[:0] = [str(ROOT / "runs/pose26n_vs_pose26x_oakd96_20261204"),
                str(ROOT.parent / "treerobot-CV/team-main/src/robotcv3/scripts")]
from benchmark_paired import fixtures, digest, HASHES, WEIGHTS, WEIGHTS_SHA256, OakdMlp
from benchmark_paired import packet, predict_pose, localize, box_overlap
from keypoint_distance import CameraMount, measure_leg_center
from score_live_oakd_person import OPTICAL_TO_FLU

NEAR = ROOT / "runs/main_oakd_119_under13_640_20261204"
MODEL = ROOT.parent / "treerobot-CV/downloads/phase2/models/yolo26n-pose.onnx"
CENTER_SOURCE = ROOT.parent / "treerobot-CV/scripts/person_distance.py"
# Load the unchanged historical pure function without importing ROS.
node, = [node for node in ast.parse(CENTER_SOURCE.read_text()).body
         if isinstance(node, ast.FunctionDef) and node.name == "measure_center"]
import math
exec(compile(ast.Module(body=[node], type_ignores=[]), str(CENTER_SOURCE), "exec"))


def read_rows(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8-sig").splitlines()]


def near_items():
    capture = NEAR / "capture"
    observed = {r["episode_id"]: r for r in read_rows(NEAR / "near_pose_observations.jsonl")}
    manifest = read_rows(capture / "frames.jsonl")
    assert len(manifest) == len(observed) == 973
    with np.load(NEAR / "near_features_640.npz", allow_pickle=False) as data:
        lookup = dict(zip(data["episode_id"].tolist(), range(len(manifest)), strict=True))
        truth = data["ground_truth_xy"]
    for row in manifest:
        previous = observed[row["episode_id"]]
        assert previous["timestamp_ns"] == row["timestamp_ns"]
        assert previous["image_path"] == row["image_path"] and previous["depth_packet"] == row["depth_packet"]
        np.testing.assert_allclose(row["ground_truth_xy"], truth[lookup[row["episode_id"]]], atol=1e-10)
        sample = packet(capture, row, 640)
        # The audit uses the measured centre of the full visual mesh.
        centroid = np.asarray(row["mesh_bounds_base_m"]).mean(axis=0)
        np.testing.assert_allclose(centroid[:2], row["ground_truth_xy"], atol=1e-8)
        forward = float((sample[4].T @ (centroid - sample[5]))[2])
        yield row, sample, previous, forward


def old_center_and_leg(detection, depth, intrinsics, rotation, offset):
    fx, fy, cx, cy = intrinsics
    calibration = (fx, 0, cx, 0, fy, cy, 0, 0, 1)
    camera = CameraMount(offset)
    camera.rotation = rotation @ OPTICAL_TO_FLU.T
    u, v = np.asarray(detection["bbox_xyxy"]).reshape(2, 2).mean(axis=0)
    keypoints = [(i, *row) for i, row in enumerate(detection["keypoints_uvc"], 1)]
    result = {}
    try:
        box = measure_center(depth, u, v, calibration)
        xy = camera.to_base(tuple(box["position_m"][axis] for axis in ("x", "y", "z")))[:2]
        result["box_center"] = ("valid", xy, None)
    except ValueError as error:
        result["box_center"] = (str(error), None, None)
    try:
        leg = measure_leg_center(depth, keypoints, calibration, u, v, camera=camera)
        result["leg_center"] = ("valid", [leg["position_m"][k] for k in ("x", "y")], leg["range_source"]) if leg["valid"] else (leg["reason"], None, None)
    except ValueError as error:
        result["leg_center"] = (str(error), None, None)
    return result


def score(detection, sample, truth, mlp, no_detection):
    names = ("box_center", "leg_center", "mlp")
    if detection is None:
        return {name: dict(status=no_detection, xy=None, error_cm=None, source=None) for name in names}
    results = old_center_and_leg(detection, *sample[2:])
    learned = localize(mlp, detection, *sample[2:])
    results["mlp"] = (learned["status"], learned.get("xy_m"), None)
    return {name: dict(status=status, xy=xy, source=source,
                       error_cm=float(100 * np.linalg.norm(np.asarray(xy) - truth)) if xy is not None else None)
            for name, (status, xy, source) in results.items()}


def matched(detections, truth_box):
    if not detections:
        return None
    ious = [box_overlap(np.asarray(truth_box), np.asarray(d["bbox_xyxy"])) for d in detections]
    best = int(np.argmax(ious))
    return detections[best] if ious[best] >= .25 else None


def single(detections):
    return (detections[0], "valid") if len(detections) == 1 else (
        None, "no_person_detection" if not detections else "ambiguous_person_detection")


def main():
    assert digest(MODEL) == HASHES["n"] and digest(WEIGHTS) == WEIGHTS_SHA256
    cv2.setNumThreads(1)
    opts = ort.SessionOptions()
    opts.intra_op_num_threads, opts.inter_op_num_threads = 2, 1
    n_pose = ort.InferenceSession(str(MODEL), sess_options=opts, providers=["CPUExecutionProvider"])
    mlp = OakdMlp(WEIGHTS)
    replay = {label: {(r["case"], r["timestamp_ns"], r["width"]): r for r in
                      read_rows(ROOT / f"runs/pose26n_vs_pose26x_oakd96_20261204/pose26{label}_frames.jsonl")}
              for label in ("x", "n")}
    with (OUT / "standing.jsonl").open("w", encoding="utf-8", buffering=1) as log:
        for case, directory, row, archived in fixtures():
            for width in (320, 640):
                sample = packet(directory, row, width)
                ref = archived["methods"][f"mlp_{width}"]
                for label, detections in (("x", ref["detections"]), ("n", predict_pose(n_pose, sample[1]))):
                    detection = matched(detections, ref["asset_projected_bbox_px"])
                    truth = np.asarray(archived["base_link_mesh_center_m"][:2])
                    result = score(detection, sample, truth, mlp, "no_matching_person_detection")
                    historic = replay[label][case, row["timestamp_ns"], width]
                    assert result["mlp"]["status"] == historic["status"]
                    np.testing.assert_allclose(result["mlp"]["xy"], historic["xy_m"], atol=5e-5, rtol=0)
                    log.write(json.dumps(dict(case=case, label=label, width=width, episode=row["episode_id"],
                                              timestamp_ns=row["timestamp_ns"], result=result), allow_nan=False) + "\n")
    print("Standing replay: all 384 MLP predictions reproduced.", flush=True)
    with (OUT / "near.jsonl").open("w", encoding="utf-8", buffering=1) as log:
        for i, (row, sample, previous, forward) in enumerate(near_items(), 1):
            x_detections = [dict(detection, bbox_xyxy=detection["box_xyxy"]) for detection in previous["detections"]]
            for label, dets in (("x", x_detections), ("n", predict_pose(n_pose, sample[1]))):
                detection, status = single(dets)
                if label == "x" and previous["status"] == "matched":
                    assert detection is not None
                truth = np.asarray(row["ground_truth_xy"])
                result = score(detection, sample, truth, mlp, status)
                log.write(json.dumps(dict(label=label, episode=row["episode_id"], width=640,
                                          timestamp_ns=row["timestamp_ns"], forward_m=forward,
                                          range_m=float(np.linalg.norm(truth)), detector=status, result=result),
                                     allow_nan=False) + "\n")
            if i % 200 == 0:
                print(f"Extreme-near replay: {i}/973 RGB-D frames.", flush=True)
    print("Extreme-near replay: all 973 RGB-D frames evaluated.", flush=True)


if __name__ == "__main__":
    main()

