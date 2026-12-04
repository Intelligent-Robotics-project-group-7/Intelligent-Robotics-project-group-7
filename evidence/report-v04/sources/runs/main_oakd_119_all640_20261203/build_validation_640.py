"""Extract the unchanged CV4 features from the frozen native-640 validation retake."""
from collections import Counter
import json
from pathlib import Path
import sys
import time
import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "main_oakd_119_dense20160_20261203"))
from build_dense_dataset import (
    CHANNELS, COCO, DEPTH_LIMITS_M, DEPTH_SOURCE, MODEL, MODEL_SHA256, POSITION_REFERENCE,
    check_captured, digest, frame_identity, infer_frame, json_rows, load_calibration, model_session,
)

capture = ROOT / "capture"
manifest = capture / "frames.jsonl"
wait_until = time.monotonic() + 240
while not manifest.is_file():
    if time.monotonic() >= wait_until:
        raise TimeoutError("Native 640 validation manifests are not complete")
    time.sleep(2)

captured = json_rows(manifest)
expected = json_rows(capture / "plan.jsonl")
prior = json_rows(ROOT.parent / "main_oakd_102_seed44_20261203/capture/plan.jsonl")
prior_data = ROOT.parent / "main_oakd_102_seed44_20261203/training_data.npz"
assert len(prior) == 1008
frozen = [row for row in prior if row["split"] == "validation"]
assert len(captured) == len(expected) == len(frozen) == 144
assert len({r["episode_id"] for r in expected}) == 144 and len({r["split_neighborhood"] for r in expected}) == 8
assert expected == frozen, "Captured plan does not match original validation semantics"
assert not set(r["episode_id"] for r in expected) & {r["episode_id"] for r in prior if r["split"] != "validation"}
assert all(r["mode"] == "clear" for r in captured)
assert digest(MODEL) == MODEL_SHA256

high, stock = load_calibration(capture)
assert high[:2] == (640, 480) and stock[:2] == (320, 240)
width, height, intrinsics, offset, rotation = high
device = int(sys.argv[1]) if len(sys.argv) > 1 else None
cv2.setNumThreads(1)
session = model_session(MODEL, device)

log_path = ROOT / "validation_640_pose_observations.jsonl"
features, observed, statuses, detections_total = [], [], [], []
with log_path.with_suffix(".pending.jsonl").open("w", encoding="utf-8") as log:
    for i, (row, plan) in enumerate(zip(captured, expected, strict=True), 1):
        check_captured(row, plan)
        assert all(row[field] == plan[field] for field in plan)
        result = infer_frame(session, row, capture, frame_identity(row, capture), (high, stock))
        features.append(result["features"])
        observed.append(result["uv_valid"])
        statuses.append(result["status"])
        detections_total.append(len(result["detections"]))
        log.write(json.dumps(dict(episode_id=row["episode_id"], timestamp_ns=row["timestamp_ns"],
                                  status=result["status"], detections=result["detections"]), allow_nan=False) + "\n")
        if i % 48 == 0:
            print(f"{i}/144 native-640 YOLO observations", flush=True)
log_path.with_suffix(".pending.jsonl").replace(log_path)

features = np.asarray(features, dtype=np.float32)
observed = np.asarray(observed, dtype=bool)
valid_depth = (features[:, 6::7] == 1.).sum(axis=1)
truth = np.asarray([row["ground_truth_xy"] for row in captured], dtype=float)
assert features.shape == (144, 119) and observed.shape == (144, 17)
assert np.isfinite(features).all() and np.array_equal(features[:, 3::7] > 0, features[:, 6::7] == 1.)
assert np.all((features[:, 6::7] != 1) | observed)
with np.load(prior_data, allow_pickle=False) as old:
    old_val = old["split"] == "validation"
    previous_by_id = dict(zip(old["episode_id"][old_val], old["ground_truth_xy"][old_val], strict=True))
    frozen_truth = np.stack([previous_by_id[r["episode_id"]] for r in captured])
max_truth_difference = np.max(np.abs(truth - frozen_truth))
assert max_truth_difference <= 1e-8, max_truth_difference

arrays = {field: np.asarray([row[field] for row in captured]) for field in (
    "episode_id", "split", "split_group", "split_neighborhood", "mode", "camera_forward_m", "bearing_deg",
    "body_yaw_deg", "timestamp_ns", "image_path", "depth_packet",
)}
arrays.update(
    source_episode_id=arrays["episode_id"].copy(), features=features, uv_valid=observed,
    usable=observed.any(axis=1), status=np.asarray(statuses), people_count=np.asarray(detections_total),
    matched=np.asarray(detections_total)==1, valid_depth_count=valid_depth, has_valid_depth=valid_depth > 0,
    ground_truth_xy=truth, camera_intrinsics=intrinsics, camera_offset_m=offset, camera_rotation=rotation,
    native_camera_width=np.asarray(width), native_camera_height=np.asarray(height),
    depth_source=np.asarray(DEPTH_SOURCE), position_reference=np.asarray(POSITION_REFERENCE),
    channels=np.asarray(CHANNELS), coco_order=np.asarray(COCO), pose_model_sha256=np.asarray(MODEL_SHA256),
    depth_limits_m=np.asarray(DEPTH_LIMITS_M),
)
pending=ROOT / "validation_640.pending.npz"
np.savez_compressed(pending, **arrays)
pending.replace(ROOT / "validation_640.npz")
summary=dict(
    frames=len(captured), shape=list(features.shape), native_resolution=[width,height],
    statuses=dict(Counter(statuses)), usable=int(arrays["usable"].sum()), has_valid_depth=int(arrays["has_valid_depth"].sum()),
    heldout_neighborhoods=sorted(set(arrays["split_neighborhood"])),
    ground_truth_xy_max_change_m=float(max_truth_difference), providers=session.get_providers(),
    yolo_sha256=MODEL_SHA256, manifest_sha256=digest(manifest),
)
(ROOT / "validation_640_summary.json").write_text(json.dumps(summary,indent=2)+"\n", encoding="utf-8")
print(json.dumps(summary,indent=2),flush=True)
